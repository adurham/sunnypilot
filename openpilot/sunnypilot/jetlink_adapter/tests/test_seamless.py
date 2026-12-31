"""The drive moves between the comma's model and the phone's while it goes on, both ways (FORK.md row 228).

Both run every frame, one is published. What is pinned here, on modeld's loop as it is (run, then the action read):
- until the phone's model takes over, and from the frame it is let go or lost, what modeld publishes is a small-only run's, bit for
  bit: the small model never misses a frame, never runs one twice and is never reset;
- it takes over only after it has kept up and the two have agreed, whatever is in control and however fast the car goes;
- at either handover the published action does not step, and a brake is not late for it.

Pure Python and loopback sockets, but for the fork's own action function.
"""
import itertools
import math
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np

from jetlink.comma import gadget
from jetlink.openpilot import events, interface, joining
from jetlink.openpilot.model_state import JetlinkModelState

from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter.tests import test_shadow as shadow

Adapter = jetlink_adapter._adapter_class()
DT = 0.05
T_IDXS = 10.0 * (np.arange(33) / 32) ** 2
FLOOR2 = joining.SPEED_FLOOR ** 2


def plan(v=10.0, aside=0.0, end=None):
  """A plan as modeld parses one, (1, 33, 15): this fast all along, this far to the side, its path this long after 10 s."""
  p = np.zeros((1, 33, 15), dtype=np.float32)
  p[0, :, 0] = v * T_IDXS if end is None else end * T_IDXS / 10.0
  p[0, :, 1], p[0, :, 3] = aside, v
  return p


def act(steer=0.0, accel=0.0, stop=False, v=10.0):
  """An action by the lateral acceleration (m/s^2) it steers for at this speed."""
  return SimpleNamespace(desiredCurvature=steer / v ** 2, desiredAcceleration=accel, shouldStop=stop)


def read(output, prev_action, lat_action_t, long_action_t, v_ego, blendful=None):
  a = output['action']
  a = act(*a) if isinstance(a, np.ndarray) else a
  extra = blendful(0.0) if blendful else 0.0
  return SimpleNamespace(desiredCurvature=a.desiredCurvature + extra, desiredAcceleration=a.desiredAcceleration, shouldStop=a.shouldStop)


class Small(shadow.Small):
  """test_shadow's small model, whose history shows every run skipped, doubled or fed something else; cold for 4 frames from a reset."""

  def __init__(self):
    super().__init__()
    self.says = lambda: (act(), plan())
    self.fails = False
    self.since = 100

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    if self.fails:
      raise RuntimeError('the small model failed')
    out = super().run(bufs, transforms, inputs, after_enqueue)
    self.since += 1
    action, ahead = self.says() if self.since > 4 else (act(2.0), plan(15.7))
    return {'action': action, 'plan': ahead, 'history': out['plan'], 'n': out['n']}

  def reset(self):
    super().reset()
    self.since = 0

  get_action_from_model = staticmethod(read)


class Big(shadow.Big):
  """test_shadow's large model (its `mode` misbehaves)."""
  io_wait = None
  telemetry_mode = 'drive'

  def __init__(self, clock, says):
    super().__init__(clock)
    self.says, self.last = says, None

  def send(self, want_telemetry=False):
    super().send()

  def end(self, after_enqueue=None):
    out = super().end()
    if not self.held:   # a late answer is the last one again, as JetlinkModelState has it
      action, ahead = self.says()
      self.last = {**out, 'action': action, 'plan': ahead}
    return self.last

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    out = super().run(bufs, transforms, inputs, after_enqueue)
    action, ahead = self.says()
    return {**out, 'action': action, 'plan': ahead}

  get_action_from_model = staticmethod(read)


class Rig:
  """A joining model on the test's clock and modeld's loop around it. The test hands links over as the join thread would."""

  def __init__(self, test, gate=None, reads_action=True):
    self.test, self.clock, self.gate, self.reads_action = test, shadow.Clock(), gate, reads_action
    tmp = Path(tempfile.mkdtemp())
    for target, name, value in ((joining, 'time', shadow.TimeProxy(self.clock)), (joining, 'SMALL_WARMUP_FRAMES', 0), (gadget, 'RECORD_PERIOD', 3600.0),
                                (gadget, 'MODELD', tmp / 'modeld.json'), (gadget, 'STATUS', tmp / 'status.json')):
      p = mock.patch.object(target, name, value)
      p.start()
      test.addCleanup(p.stop)
    self.small, self.ref, self.log, self.bigs = Small(), Small(), shadow.Log(), []
    self.big_says = lambda: (act(), plan())
    self.rng = np.random.default_rng(11)
    self.tracker = events.SwapEvents(DT)
    self.v, self.desire, self.n, self.prev, self.published = 10.0, 0, 0, act(), []
    self.s = joining.JoiningModelState(self.small, shadow.blocked, self.build, reset_small=self.small.reset, progress=mock.MagicMock(), log=self.log,
                                       warm_handback=True)
    test.addCleanup(self.close)
    self.offer()

  def build(self, client, spec):
    self.bigs.append(Big(self.clock, lambda: self.big_says()))
    return self.bigs[-1]

  def close(self):
    self.s.close()
    self.s._thread.join(5)

  def offer(self):
    with self.s._lock:
      self.s._available, self.s._shadow_why = self.gate is None, self.gate
      self.s._joined = (SimpleNamespace(dead=False, link=None, close=lambda: None), 'spec')

  def frame(self, in_control=True, whole=True):
    """One of modeld's frames, and whether it was the large model's. Every frame of the small model's is a small-only run's
    (`whole`: nothing the test did broke its history)."""
    self.s.in_control = in_control
    x, t, data = self.rng.standard_normal(4), self.rng.standard_normal(3), self.rng.bytes(8)
    desire = np.zeros(8, np.float32)
    desire[self.desire] = 1.0
    self.ref.says = self.small.says
    want = self.ref.run({'road': SimpleNamespace(data=bytearray(data))}, {'t': t.copy()}, {'x': x.copy()})
    out = self.s.run({'road': SimpleNamespace(data=bytearray(data))}, {'t': t}, {'x': x, 'desire_pulse': desire})
    big = out.get('from') == 'big'
    self.test.assertEqual(big, self.s.chestnut)
    if whole:
      self.test.assertEqual(self.small.h.tobytes(), self.ref.h.tobytes(), f'frame {self.n}: the small model missed a frame, or ran one twice')
      self.test.assertEqual(self.small.resets, 0)
      if not big:
        self.test.assertEqual((out['n'], out['history'].tobytes()), (want['n'], want['history'].tobytes()), f'frame {self.n}: not a small-only run\'s')
    # stock modeld calls its own function and not the model's
    self.prev = self.s.get_action_from_model(out, self.prev, 0.3, 0.3, self.v) if self.reads_action else read(out, self.prev, 0.3, 0.3, self.v)
    self.published.append((self.prev.desiredCurvature * max(self.v, joining.SPEED_FLOOR) ** 2, self.prev.desiredAcceleration))
    self.flags = self.tracker.update(True, self.s.chestnut, in_control, self.s.big_model_state)
    self.clock.advance(DT)
    self.n += 1
    return big

  def until_it_drives(self, most=joining.PROOF_FRAMES + 60, **kw):
    """Frames run until the large model drives one, or None. Until then nothing selfdrived or the driver reads moves."""
    handovers = self.s.handovers
    for i in range(most):
      if self.frame(**kw):
        return i
      self.test.assertEqual(self.s.handovers, handovers)
      self.test.assertNotEqual(self.s.big_model_state, 'running')
      self.test.assertFalse(self.flags.no_entry or self.flags.chime, f'frame {i}')
    return None

  def driving(self, frames=30):
    """The large model drives, and has for a while."""
    self.test.assertIsNotNone(self.until_it_drives())
    for _ in range(frames):
      self.test.assertTrue(self.frame())

  @property
  def big(self):
    return self.bigs[-1]

  def steps(self, since=0):
    p = np.array(self.published[since:])
    return np.abs(np.diff(p, axis=0)).max(axis=0)


def _mode(value):
  return lambda rig: setattr(rig.big, 'mode', value)


class TestToThePhone(unittest.TestCase):
  def test_its_bounds(self):
    self.assertEqual((joining.PROOF_FRAMES, joining.AGREE_FRAMES), (100, 20))   # after a hand-back: test_fallback_gate.py
    self.assertEqual((joining.AGREE_LATERAL, joining.AGREE_ACCEL, joining.AGREE_POINTS), (0.25, 0.3, 15))
    self.assertEqual((joining.AGREE_SPEED, joining.AGREE_ASIDE, joining.AGREE_APART), ((0.5, 0.03), 0.5, (10.0, 3.0)))
    self.assertEqual((joining.FADE_FRAMES, joining.FADE_LATERAL, joining.WARM_FRAME_BUDGET, joining.WARM_REST), (10, 2.0, 0.046, 10.0))

  def test_it_takes_over_engaged_and_moving_once_proven(self):
    rig = Rig(self)
    self.assertEqual(rig.until_it_drives(), joining.PROOF_FRAMES)   # it ran beside the small model for exactly these
    self.assertEqual((rig.s.big_model_state, rig.s.chestnut, rig.big.io_wait, rig.big.telemetry_mode), ('running', True, None, 'drive'))
    self.assertEqual(rig.s.handovers, 1)
    # selfdrived is told of a switch whose frames it should forgive, and refuses nothing: a MADS the brake paused comes back at once
    self.assertTrue(rig.flags.settling)
    self.assertFalse(rig.flags.no_entry or rig.flags.chime)
    self.assertTrue(all(rig.frame() for _ in range(200)))

  def test_beside_the_small_model_it_is_bounded_and_says_it_does_not_drive(self):
    rig = Rig(self)
    rig.frame()
    self.assertEqual((rig.big.io_wait, rig.big.telemetry_mode, rig.s.big_model_state), (joining.SHADOW_IO_WAIT, 'shadow', 'joining'))
    record = rig.s._runtime(0, {}, {}, False)
    # `shadow` is the panel's word for one that may never drive
    self.assertEqual((record['active'], record['shadow'], record['beside'], record['shadow_frames']), (False, None, True, 1))
    order, run = [], rig.small.run
    rig.small.run = lambda *a: (order.append(list(rig.big.calls)), run(*a))[1]
    rig.frame()
    self.assertEqual(order[0][-2:], [('prepare', 2), ('send', 2)])   # on the link before the small model's run, read after
    self.assertEqual(rig.big.calls[-1], ('end', 2))

  # what the large model says against a small one at 10 m/s that goes straight on
  APART = {'steering': lambda: (act(0.26), plan()), 'accelerating': lambda: (act(0.0, 0.31), plan()), 'braking': lambda: (act(0.0, -0.31), plan()),
           'a stop': lambda: (act(stop=True), plan()), 'a cold plan': lambda: (act(), plan(15.7)), 'to the side': lambda: (act(), plan(aside=0.51)),
           'a red light ahead': lambda: (act(), plan(end=59.0)), 'no plan': lambda: (act(), None), 'nan': lambda: (act(math.nan), plan())}

  def test_not_while_the_two_are_apart_and_a_second_after(self):
    for what, says in self.APART.items():
      with self.subTest(what):
        rig = Rig(self)
        near, rig.big_says = rig.big_says, says
        self.assertIsNone(rig.until_it_drives(300))
        self.assertTrue(rig.s._may_drive, 'it stays beside the small model, whole')
        self.assertEqual(len(rig.bigs), 1)
        rig.big_says = near
        self.assertEqual(rig.until_it_drives(), joining.AGREE_FRAMES)
        # one frame apart starts the second over
        rig = Rig(self)
        apart, rig.big_says = joining.PROOF_FRAMES - 5, lambda rig=rig, says=says, near=near: says() if rig.n == joining.PROOF_FRAMES - 5 else near()
        self.assertEqual(rig.until_it_drives(), apart + 1 + joining.AGREE_FRAMES)

  def test_just_inside_every_limit_it_takes_over(self):
    for says in (lambda: (act(0.24, 0.29), plan(10.7, 0.49)), lambda: (act(-0.24, -0.29), plan(9.3, -0.49)), lambda: (act(), plan(end=61.0))):
      rig = Rig(self)
      rig.big_says = says
      self.assertIsNotNone(rig.until_it_drives())

  def test_a_stop_openpilot_holds_is_as_good_as_any(self):
    rig = Rig(self)
    rig.v, rig.small.says = 0.0, lambda: (act(0, -1.0, True), plan(0.0))
    rig.big_says = lambda: (act(0, -1.0, True), plan(0.6))
    self.assertIsNone(rig.until_it_drives(300), 'one that is about to go')
    rig.big_says = lambda: (act(0, -1.0, True), plan(0.2, end=11.0))
    self.assertIsNone(rig.until_it_drives(300), 'or goes later')
    rig.big_says = rig.small.says
    self.assertIsNotNone(rig.until_it_drives())

  def test_not_in_a_lane_change_or_a_turn(self):
    rig = Rig(self)
    rig.desire = 3
    self.assertIsNone(rig.until_it_drives(300))
    rig.desire = 0
    self.assertEqual(rig.until_it_drives(), joining.AGREE_FRAMES)

  def test_a_late_answer_starts_the_proof_over(self):
    rig = Rig(self)
    for _ in range(joining.PROOF_FRAMES - 1):
      rig.frame()
    rig.big.mode = 'held'
    rig.frame()
    rig.big.mode = None
    self.assertEqual(rig.until_it_drives(), joining.PROOF_FRAMES)

  def test_with_nothing_in_control_keeping_up_is_enough(self):
    rig = Rig(self)
    rig.big_says = self.APART['a cold plan']
    self.assertEqual(rig.until_it_drives(in_control=False), joining.PROOF_FRAMES)
    self.assertTrue(rig.flags.no_entry)   # and nothing engages on it for a second, as before
    # and one in control a moment before it takes over needs the agreement
    rig = Rig(self)
    rig.big_says = self.APART['a cold plan']
    for _ in range(joining.PROOF_FRAMES):
      rig.frame(in_control=False)
    self.assertIsNone(rig.until_it_drives(200))

  def test_one_that_may_not_drive_never_does(self):
    rig = Rig(self, gate='not the pinned phone')
    self.assertIsNone(rig.until_it_drives(50))
    self.assertEqual(rig.bigs, [], 'a shadow waits for nothing in control')
    self.assertFalse(any(rig.frame(in_control=n > 600) for n in range(1200)))
    self.assertEqual(rig.s._shadowing, 'not the pinned phone')
    self.assertEqual(rig.s._runtime(0, {}, {}, False)['shadow'], 'not the pinned phone')

  def test_a_modeld_that_does_not_read_the_action_off_the_model_waits_for_nothing_in_control(self):
    # stock modeld: there would be nothing to compare and nothing to fade
    rig = Rig(self, reads_action=False)
    self.assertIsNone(rig.until_it_drives(400))
    self.assertEqual(rig.until_it_drives(in_control=False), 0)

  def test_let_go_beside_the_small_model_nobody_notices(self):
    for mode in ('prepare', 'send', 'end', 'nan', 'mutate', 'behind'):
      with self.subTest(mode):
        rig = Rig(self)
        for _ in range(50):
          rig.frame()
        rig.big.mode = mode
        self.assertFalse(rig.frame())
        self.assertEqual((rig.s._big, rig.s._may_drive, rig.s.handovers, rig.s._drops, rig.s._lags, rig.s._failures), (None, False, 0, 0, 0, 0))
        self.assertFalse(any(rig.flags))
        rig.offer()
        self.assertEqual(rig.until_it_drives(), joining.PROOF_FRAMES)

  def test_one_that_never_keeps_up_is_tried_less_and_less_and_for_ever(self):
    rig, waits = Rig(self), []
    for _ in range(12):
      rig.offer()
      rig.frame()
      rig.big.mode = 'behind'
      rig.frame()
      waits.append(rig.s._rejoin_at - rig.clock() + DT)
    self.assertEqual([round(w) for w in waits], [1, 1, 1, 5, 10, 10, 10, 10, 10, 10, 10, 10])
    self.assertIsNone(rig.s._shadow_off)

  def test_modeld_dropping_frames_lets_it_go_and_keeps_it_out(self):
    rig = Rig(self)
    rig.frame()
    rig.s.frame_drop_ratio = joining.DROP_LIMIT * 1.01
    rig.frame()
    self.assertIsNone(rig.s._big)
    rig.offer()
    rig.s.frame_drop_ratio = joining.SHADOW_SWAP_DROP_RATIO * 1.01
    rig.frame()
    self.assertIsNone(rig.s._big)
    rig.s.frame_drop_ratio = 0.0
    rig.frame()
    self.assertIsNotNone(rig.s._big)


class TestToTheComma(unittest.TestCase):
  # how the large model goes, and whether the small model drives the very frame it goes on
  GOES = {'prepare': True, 'send': True, 'end': True, 'nan': True, 'behind': False}

  def test_on_any_frame_the_small_model_drives_on_as_if_it_had_all_along(self):
    # Rig.frame() holds every frame to a small-only run's, those beside the large model included
    for (mode, at_once), at in itertools.product(self.GOES.items(), (0, 1, 7, 60)):
      with self.subTest(mode=mode, at=at):
        rig = Rig(self)
        rig.small.says = lambda: (act(0.0), plan())
        rig.big_says = lambda: (act(0.2, 0.2), plan(10.3))
        rig.driving(at)
        since = rig.n - 1
        rig.big.mode = mode
        self.assertEqual(rig.frame(), not at_once)
        for _ in range(30):
          self.assertFalse(rig.frame())
        self.assertLess(rig.steps(since)[0], 0.021, 'the steering stepped')
        self.assertEqual(rig.published[-1], (0.0, 0.0))
        self.assertTrue(any('the small model was warm' in line for line in rig.log.said()))
        self.assertFalse(rig.flags.no_entry)

  def test_modeld_behind_it_is_one_too(self):
    rig = Rig(self)
    rig.driving()
    rig.s.frame_drop_ratio = 0.01
    self.assertFalse(rig.frame())
    self.assertEqual(rig.s._lags, 1)

  def test_it_comes_back_after_25_s_however_often(self):
    rig = Rig(self)
    for frames in (100, 500, 500, 500):
      self.assertEqual(rig.until_it_drives(1300), frames)
      rig.big.mode = 'end'
      rig.frame()
      rig.offer()

  def test_1f9(self):
    # the hand-back at 250.26 s: 3.65 m/s, the phone's last curvature 0.0050 1/m and +1.23 m/s2; the small model reset there asked for
    # 0.0575 for four frames. A small model that ran along asks for about what it asked for once it was itself again
    rig = Rig(self)
    rig.v = 3.65
    rig.small.says = lambda: (SimpleNamespace(desiredCurvature=0.0105, desiredAcceleration=0.8, shouldStop=False), plan(4.0))
    rig.big_says = lambda: (SimpleNamespace(desiredCurvature=0.0050, desiredAcceleration=1.0, shouldStop=False), plan(4.2))
    rig.driving()
    rig.big_says = lambda: (SimpleNamespace(desiredCurvature=0.0050, desiredAcceleration=1.23, shouldStop=False), plan(4.2))
    rig.frame()
    since = rig.n - 1
    rig.big.mode = 'behind'
    for _ in range(20):
      rig.frame()
    self.assertLess(rig.steps(since)[0], 0.015)


class TestTheFade(unittest.TestCase):
  def hand_back(self, before, after, frames=12, v=10.0):
    """(published, the small model's own) accelerations and steering from the hand-back frame on."""
    rig = Rig(self)
    rig.v = v
    rig.driving()
    rig.big_says = lambda: (before, plan())
    rig.frame()
    since = rig.n
    rig.small.says = lambda: (after(rig.n - since), plan())
    rig.big.mode = 'end'
    for _ in range(frames):
      self.assertFalse(rig.frame())
    return np.array(rig.published[since:])

  def test_it_is_gone_evenly_in_half_a_second(self):
    self.assertEqual(joining.FADE_FRAMES * DT, 0.5)
    got = self.hand_back(act(0.5), lambda n: act())
    np.testing.assert_allclose(got[:, 0], 0.5 * np.maximum(1 - np.arange(1, 13) / 10, 0), atol=1e-9)

  def test_it_follows_the_new_model_into_a_curve(self):
    # 2 m/s3: only the difference fades, the new model's own steering is all there
    got = self.hand_back(act(-0.2), lambda n: act(0.1 * n))
    np.testing.assert_allclose(got[:, 0] - 0.1 * np.arange(12), -0.2 * np.maximum(1 - np.arange(1, 13) / 10, 0), atol=1e-9)

  def test_it_never_steers_where_neither_did(self):
    rng = np.random.default_rng(5)
    for _ in range(200):
      asks, last = np.cumsum(rng.normal(0, 0.3, 12)) + rng.normal(0, 1), float(rng.normal(0, 1))
      if rng.random() < 0.5:
        asks[:rng.integers(1, 6)] += rng.normal(0, 3)   # first frames that are wrong, as a cold model's
      s, prev = SimpleNamespace(_fade=joining.FADE_FRAMES, _offset=None, _log=shadow.Log()), act(last)
      for n, ask in enumerate(asks):
        a = act(float(ask))
        if s._fade > 0:
          joining.JoiningModelState._faded(s, a, prev, 10.0)
        lo, hi = sorted((prev.desiredCurvature, ask / 100))
        self.assertTrue(lo - 1e-12 <= a.desiredCurvature <= hi + 1e-12)
        if n >= joining.FADE_FRAMES - 1:
          self.assertAlmostEqual(a.desiredCurvature, ask / 100, places=12)
        prev = a

  def test_the_acceleration_is_the_new_models_own_from_the_first_frame(self):
    asks = [-3.0, 0.2, 0.2, -0.1, 0.2, 1.0, -0.1, 0.2, 0.2, 0.2, 0.2, 0.2]
    for before in (1.0, -2.0):
      np.testing.assert_allclose(self.hand_back(act(0, before), lambda n: act(0, asks[n]))[:, 1], asks)

  def test_an_absurd_last_action_does_not_linger(self):
    self.assertAlmostEqual(self.hand_back(act(30.0), lambda n: act())[0, 0], 0.9 * joining.FADE_LATERAL)
    for bad in (math.nan, math.inf):
      got = self.hand_back(SimpleNamespace(desiredCurvature=bad, desiredAcceleration=0.0, shouldStop=False), lambda n: act(0.1, 0.1))
      np.testing.assert_allclose(got, 0.1)

  def test_blendful_is_asked_once_a_frame(self):
    # it keeps state: the comparison must not run it again
    rig = Rig(self)
    rig.frame()
    blendful, out = mock.Mock(return_value=0.01), {'action': act(), 'plan': plan()}
    rig.s._other = (rig.big, out)
    got = rig.s.get_action_from_model(out, act(), 0.3, 0.3, 10.0, blendful)
    blendful.assert_called_once()
    self.assertAlmostEqual(got.desiredCurvature, 0.01)
    self.assertGreater(rig.s._agreed, 1)

  def test_an_error_in_either_costs_neither_the_action_nor_the_frame(self):
    for broken in ('_compare', '_faded'):
      rig = Rig(self)
      rig.driving(0)
      with mock.patch.object(rig.s, broken, side_effect=ValueError('?')):
        self.assertTrue(all(rig.frame() for _ in range(20)))
      self.assertEqual(sum('could not be compared or faded' in line for line in rig.log.said()), 1)


class TestTheSmallModelBeside(unittest.TestCase):
  def test_one_that_fails_rests_and_starts_over(self):
    rig = Rig(self)
    rig.driving()
    rig.small.fails = True
    self.assertTrue(rig.frame(whole=False), 'its failure is not the drive\'s')
    rig.small.fails = False
    calls = rig.small.calls
    for _ in range(round(joining.WARM_REST / DT) - 2):
      self.assertTrue(rig.frame(whole=False))
    self.assertEqual((rig.small.calls, rig.small.resets), (calls, 0))
    for _ in range(60):
      self.assertTrue(rig.frame(whole=False))
    self.assertEqual(rig.small.resets, 1)
    self.assertGreater(rig.small.calls, calls + 40)
    rig.big.mode = 'end'
    self.assertFalse(rig.frame(whole=False))
    self.assertEqual(rig.small.resets, 1, 'warm again: no reset at the hand-back')

  def test_lost_meanwhile_the_hand_back_is_cold_and_faded(self):
    rig = Rig(self)
    rig.driving()
    rig.small.fails = True
    rig.frame(whole=False)
    rig.small.fails, rig.big.mode, since = False, 'prepare', rig.n
    for _ in range(12):
      self.assertFalse(rig.frame(whole=False))
    self.assertEqual(rig.small.resets, 1)
    # its first four frames ask for 2 m/s2 to the side, the rest for none: less of it shows, and none of it to the other side
    steered = np.array(rig.published[since:])[:, 0]
    self.assertAlmostEqual(steered[0], 2.0 - 0.9 * joining.FADE_LATERAL)
    self.assertGreaterEqual(steered.min(), 0.0)
    np.testing.assert_allclose(steered[4:], 0.0, atol=1e-9)

  def test_it_rests_when_it_keeps_ending_too_late_and_not_for_once(self):
    rig = Rig(self)
    rig.driving(100)
    run, late = rig.small.run, [0.0]
    rig.small.run = lambda *a: (rig.clock.advance(late[0]), run(*a))[1]
    for took, rests in ((0.047, False), (0.0, False), (0.047, False), (0.047, False), (0.0, False), (0.047, False), (0.047, False), (0.047, True)):
      late[0] = took
      rig.frame(whole=False)
      self.assertEqual(rig.s._warm_off is not None, rests)
    self.assertTrue(rig.s.chestnut)


class TestBackAndForth(unittest.TestCase):
  def test_whatever_the_phone_does(self):
    """An hour of a drive that curves, brakes and changes lanes, with a phone that is late, lost and wrong at random. Rig.frame()
    holds every frame to a small-only run's; here also: no step in what is published past what either model asks for."""
    rig, rng = Rig(self), np.random.default_rng(3)
    drove = swaps = 0
    was = False
    own = 0.0
    for n in range(72000):
      t = n * DT
      road = (0.8 * math.sin(t / 7), 0.6 * math.sin(t / 11))
      off = (0.2 * math.sin(t / 3), 0.2 * math.sin(t / 5))
      rig.small.says = lambda road=road: (act(*road), plan())
      rig.big_says = lambda road=road, off=off: (act(road[0] + off[0], road[1] + off[1]), plan())
      rig.desire = 3 if int(t) % 60 < 4 else 0
      if rig.s._big is not None:
        rig.big.mode = rng.choice(['held', 'prepare', 'send', 'end', 'nan', 'behind']) if rng.random() < 0.0004 else None
      elif rig.clock() >= rig.s._rejoin_at and rig.s._joined is None:
        rig.offer()
      if big := rig.frame(in_control=int(t) % 300 > 5):
        drove += 1
      swaps += big != was
      was = big
      own = max(own, 0.8 / 7 * DT + 0.2 / 3 * DT)
    self.assertGreater(drove, 20000)
    self.assertGreater(swaps, 20)
    steer, accel = rig.steps()
    print(f'\n  an hour, a phone that goes wrong every 2 min: {swaps} handovers, the large model drove {drove / 720:.0f} % of it;',
          f'largest step in one frame {steer:.3f} m/s2 of steering, {accel:.3f} of acceleration', end='')
    self.assertLess(steer, own + (0.2 + own) / joining.FADE_FRAMES + 1e-6)


class TestSelfdrived(unittest.TestCase):
  def test_a_switch_refuses_engaging_only_when_nothing_was_in_control(self):
    for in_control in (True, False):
      t = events.SwapEvents(DT)
      t.update(True, False, in_control, 'joining')
      flags = [t.update(True, True, in_control, 'running') for _ in range(40)]
      self.assertEqual(any(f.no_entry for f in flags), not in_control)
      self.assertEqual(any(f.chime for f in flags), not in_control)
      self.assertEqual(sum(f.settling for f in flags), 20)


class TestTheFork(unittest.TestCase):
  def test_one_opt_in_and_no_window(self):
    self.assertIs(Adapter().warm_handback(), True)
    self.assertFalse(hasattr(Adapter, 'mid_drive_window'))
    self.assertNotIn('mid_drive_window', interface.members(interface.ModelSide))
    self.assertEqual(interface.conformance(Adapter(), interface.Openpilot), [])

  def test_without_the_opt_in_nothing_changes(self):
    s = joining.JoiningModelState(Small(), shadow.blocked, None, reset_small=lambda: None, progress=mock.MagicMock(), log=shadow.Log())
    self.addCleanup(lambda: (s.close(), s._thread.join(5)))
    self.assertIs(s.get_action_from_model, read)

  def test_through_the_forks_own_action_function(self):
    from openpilot.cereal import log
    fn, rig = jetlink_adapter._fork_action_function(), Rig(self)
    rig.small.get_action_from_model = fn
    big = Big(rig.clock, None)
    big.get_action_from_model = fn
    out = {name: {'plan': plan(20.0), 'action': np.array([[steer, accel]], dtype=np.float32)} for name, steer, accel in
           (('small', 0.1, 0.1), ('large', 0.3, 0.3))}
    rig.s._other = (big, out['large'])
    prev = log.ModelDataV2.Action(desiredCurvature=0.0, desiredAcceleration=0.0)
    prev = rig.s.get_action_from_model(out['small'], prev, 0.3, 0.3, 20.0)
    self.assertAlmostEqual(prev.desiredCurvature * 400, 0.1, places=5)
    self.assertEqual(rig.s._agreed, 1)
    # the handover to the large one: its steering comes in over the fade, its acceleration as its own action function has it
    rig.s._active, rig.s._fade, rig.s._offset, alone = big, joining.FADE_FRAMES, None, prev
    for n in range(1, 13):
      prev, alone = (f(out['large'], p, 0.3, 0.3, 20.0) for f, p in ((rig.s.get_action_from_model, prev), (fn, alone)))
      self.assertAlmostEqual(prev.desiredCurvature * 400, 0.1 + 0.2 * min(n / joining.FADE_FRAMES, 1), places=5)
      self.assertEqual(prev.desiredAcceleration, alone.desiredAcceleration)

  def test_a_large_difference_is_faded_whatever_kind_of_number_it_is(self):
    from openpilot.cereal import log
    fn, rig = jetlink_adapter._fork_action_function(), Rig(self)
    rig.small.get_action_from_model = fn
    for v in (20.0, np.float64(20.0), np.float32(20.0)):
      for last in (-1.5, -5.0):   # under the cap and over it
        rig.s._fade, rig.s._offset = joining.FADE_FRAMES, None
        prev = log.ModelDataV2.Action(desiredCurvature=last / 400, desiredAcceleration=0.0)
        got = rig.s.get_action_from_model({'plan': plan(20.0), 'action': np.zeros((1, 2), dtype=np.float32)}, prev, 0.3, 0.3, v)
        self.assertAlmostEqual(got.desiredCurvature * 400, 0.9 * max(last, -joining.FADE_LATERAL), places=5)
    self.assertFalse(any('could not be' in line for line in rig.log.said()))

  def test_their_smoothing_hides_no_disagreement(self):
    # 1 m/s2 apart, and 0.15 off one published action after 0.3 s of smoothing: each is compared as it would have gone by itself
    fn, rig = jetlink_adapter._fork_action_function(), Rig(self)
    rig.small.get_action_from_model = fn
    big = Big(rig.clock, None)
    big.get_action_from_model = fn
    for apart, agree in ((1.0, False), (0.35, False), (0.25, True)):
      rig.s._own.clear()
      rig.s._agreed, prev = 0, SimpleNamespace(desiredCurvature=0.0, desiredAcceleration=0.0)
      for _ in range(60):
        rig.s._other = (big, {'plan': plan(20.0), 'action': np.array([[0.0, apart]], dtype=np.float32)})
        prev = rig.s.get_action_from_model({'plan': plan(20.0), 'action': np.zeros((1, 2), dtype=np.float32)}, prev, 0.3, 0.3, 20.0)
      self.assertEqual(rig.s._agreed >= joining.AGREE_FRAMES, agree, apart)
    # and one answer that is not a number does not stay in it for good
    for accel, agree in ((math.nan, False), (0.0, True)):
      for _ in range(1 if math.isnan(accel) else joining.AGREE_FRAMES):
        rig.s._other = (big, {'plan': plan(20.0), 'action': np.array([[0.0, accel]], dtype=np.float32)})
        rig.s.get_action_from_model({'plan': plan(20.0), 'action': np.zeros((1, 2), dtype=np.float32)}, prev, 0.3, 0.3, 20.0)
      self.assertEqual(rig.s._agreed >= joining.AGREE_FRAMES, agree)


class Phone(shadow.Phone):
  """test_shadow's phone, for a dial after its first link was lost."""


class TestOverASocket(unittest.TestCase):
  """The production model state, client and join thread against a phone over loopback, modeld's loop in real time, MADS on throughout."""

  def test_there_and_back_and_there_again(self):
    phone = Phone(shadow._spec())
    self.addCleanup(phone.close)
    tmp, log = Path(tempfile.mkdtemp()), shadow.Log()
    for target, name, value in ((joining, 'KEEPALIVE_PERIOD', 30.0), (joining, 'PROOF_FRAMES', 40), (joining, 'PROOF_WINDOW', 80), (joining, 'PROOF_LATE', 40),
                                (joining, 'SHADOW_COST_BUDGET', 10.0), (joining, 'SHADOW_STEP_BUDGET', 10.0), (joining, 'WARM_FRAME_BUDGET', 10.0),
                                (gadget, 'RECORD_PERIOD', 3600.0),
                                (gadget, 'MODELD', tmp / 'modeld.json'), (gadget, 'STATUS', tmp / 's.json')):
      p = mock.patch.object(target, name, value)
      p.start()
      self.addCleanup(p.stop)

    class Parser:
      def parse_outputs(self, outputs):
        return {'plan': plan(), 'action': np.array([0.2, 0.0]), 'from': np.array(1.0)}

    face = interface.ModelFace(parser=Parser, frame_size=lambda w, h: 0, desire_len=8, constants=None, lat_smooth_seconds=0.0, long_smooth_seconds=0.0,
                               get_action_from_model=read)
    warp = SimpleNamespace(output=bytes(phone.spec.warped_nbytes), start=lambda *a: None, wait=lambda: None)
    small, ref = Small(), Small()
    s = joining.JoiningModelState(small, phone.dial, lambda client, spec: JetlinkModelState(client, spec, warp, face=face, log=log, event=lambda *a, **k: None),
                                  reset_small=small.reset, progress=mock.MagicMock(), log=log, in_control=lambda: True, warm_handback=True)
    self.addCleanup(lambda: (s.close(), s._thread.join(5)))
    prev, steered, took, buf = act(), [], [], np.arange(16, dtype=np.uint8)

    def frame():
      nonlocal prev
      t0 = time.monotonic()
      inputs = {'desire_pulse': np.zeros(8, np.float32), 'traffic_convention': np.zeros(2), 'action_t': np.zeros(2, np.float32)}
      out = s.run({'img': SimpleNamespace(data=memoryview(buf)), 'big_img': SimpleNamespace(data=memoryview(buf))},
                  {'img': np.eye(3, dtype=np.float32), 'big_img': np.eye(3, dtype=np.float32)}, inputs)
      ref.run({'img': SimpleNamespace(data=buf)}, {}, {})
      self.assertEqual((small.calls, small.resets), (ref.calls, 0))
      prev = s.get_action_from_model(out, prev, 0.3, 0.3, 10.0)
      steered.append(prev.desiredCurvature * 100)
      took.append(time.monotonic() - t0)
      time.sleep(max(0.0, 0.02 - took[-1]))
      return 'from' in out

    def until(drives, most):
      return next((i for i in range(most) if frame() is drives), None)

    self.assertIsNotNone(until(True, 500), log.said())
    self.assertTrue(all(frame() for _ in range(40)))
    phone.quiet = 0.6            # it stops reading: abandoned after the client's 0.2 s
    self.assertIsNotNone(until(False, 60), log.said())
    self.assertEqual((s._drops, s._lags), (1, 0))
    self.assertFalse(any(frame() for _ in range(30)))
    self.assertIsNotNone(until(True, 1000), log.said())
    self.assertEqual(phone.dials, 2)
    self.assertLess(np.abs(np.diff(steered)).max(), 0.025, 'the steering stepped')
    self.assertLess(max(took), 0.12, 'a frame waited on the silent phone')
    # what it hears of that (FORK.md row 231): over the lost link nothing, over the next one why, before its first frame
    (dial, frames, said), = phone.left
    self.assertEqual((dial, frames, said['cause'], said['driving'], said['drops'], said['lags']), (2, 0, 'lost', True, 1, 0))
    self.assertRegex(said['reason'], r'^lost link while driving, [1-9] s ago \(LinkError: no answer to \d frames in 0\.2s; link abandoned\)$')
    self.assertGreater(said['frames'], 80)
    # and answers late: the link stays, and says whose the fault was
    phone.late = 0.052
    self.assertIsNotNone(until(False, 60), log.said())
    phone.late = 0.0
    self.assertIsNotNone(until(False, 1), log.said())
    end = time.monotonic() + 2.0
    while len(phone.left) < 2 and time.monotonic() < end:
      time.sleep(0.01)
    self.assertEqual((s._drops, s._lags, phone.dials), (1, 1, 2))
    dial, _, said = phone.left[1]
    self.assertEqual((dial, said['cause'], said['driving'], said['lags']), (2, 'late', True, 1))
    self.assertRegex(said['reason'], r'^late answers while driving \(held \d+ frames in ')


if __name__ == '__main__':
  unittest.main()

"""The phone's model comes back at a stop, with MADS still on (FORK.md row 227).

Three things from three places have to hold on one frame: the stop (carState and carControl, off the adapter), the link (jetlink's
join thread) and both models' plans (modeld's frame thread). So what is pinned here is less the happy path than the order they come
true in, each of them going away part way, and each of them being old:
- until it takes over, what modeld publishes is a small-only run's, bit for bit, and nothing selfdrived reads moves;
- it takes over only on answers that agreed with the small model's plan of their own frame, a second of them running;
- a stop openpilot holds is never one, whatever else is true.

Pure Python and loopback sockets, but for TestMadsResumes (this fork's MADS, which reads a param).
"""
import inspect
import itertools
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np

from jetlink import protocol as P
from jetlink.comma import gadget
from jetlink.openpilot import events, interface, joining
from jetlink.openpilot.model_state import PROVING_FRAMES, JetlinkModelState
from jetlink.transport.base import LinkError, LinkTimeout

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter.tests import test_shadow as shadow
from openpilot.sunnypilot.jetlink_adapter.tests.test_default_off import DefaultOff

Adapter = jetlink_adapter._adapter_class()
DT = 0.05
T_IDXS = 10.0 * (np.arange(33) / 32) ** 2
# frames from the window's first yes to the take-over, for a large model that agrees from its first answer
SOONEST = joining.REJOIN_FRAMES + joining.REJOIN_AGREE - 1


def plan(v=0.0, aside=0.0, end=None):
  """A plan as modeld parses one, (1, 33, 15): this fast all along, this far to the side, its path this long after 10 s."""
  p = np.zeros((1, 33, 15), dtype=np.float32)
  p[0, :, 0] = v * T_IDXS if end is None else end * T_IDXS / 10.0
  p[0, :, 1], p[0, :, 3] = aside, v
  return p


STAYS, SETS_OFF = plan(), plan(3.0)


class Small(shadow.Small):
  """test_shadow's small model, whose history shows every run skipped, doubled or fed something else, with a plan beside it."""

  def __init__(self):
    super().__init__()
    self.plan = STAYS

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    out = super().run(bufs, transforms, inputs, after_enqueue)
    return {'plan': self.plan, 'history': out['plan'], 'n': out['n']}


class Big(shadow.Big):
  """test_shadow's large model (its `mode` misbehaves), answering the plan of its nth frame."""
  io_wait = None
  telemetry_mode = 'drive'

  def __init__(self, clock, plan_for):
    super().__init__(clock)
    self.plan_for = plan_for
    self.last = None

  def end(self):
    out = super().end()
    if not self.held:   # a late answer is the last one again, as JetlinkModelState has it
      self.last = {**out, 'plan': self.plan_for(self.n)}
    return self.last

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    out = super().run(bufs, transforms, inputs, after_enqueue)
    return {**out, 'plan': self.plan_for(self.n)}


class Rig:
  """A joining model on the test's clock, 20 frames a second, with a mid-drive window. The test hands links over as the join
  thread would and answers their keepalives once a second; TestTheJoinThread and TestOverASocket have the real one."""

  def __init__(self, test, plan_for=lambda n: STAYS, warm=True, rejoin=None, in_control=None):
    self.test, self.clock, self.plan_for = test, shadow.Clock(), plan_for
    tmp = Path(tempfile.mkdtemp())
    for target, name, value in ((joining, 'time', shadow.TimeProxy(self.clock)), (joining, 'SMALL_WARMUP_FRAMES', 0),
                                (gadget, 'RECORD_PERIOD', 3600.0), (gadget, 'MODELD', tmp / 'modeld.json'),
                                (gadget, 'STATUS', tmp / 'status.json')):
      p = mock.patch.object(target, name, value)
      p.start()
      test.addCleanup(p.stop)
    self.small, self.ref, self.log, self.bigs = Small(), Small(), shadow.Log(), []
    self.stop = True               # what the adapter's window answers
    self.window = mock.Mock(side_effect=lambda: self.stop)
    self.rng = np.random.default_rng(11)
    self.tracker = events.SwapEvents(DT)
    self.pings, self.next_ping = True, 0.0
    self.n = 0
    self.s = joining.JoiningModelState(self.small, shadow.blocked, self.build, reset_small=self.small.reset, progress=mock.MagicMock(),
                                       log=self.log, warm_handback=warm, rejoin=rejoin or self.window, in_control=in_control)
    test.addCleanup(self.close)

  def build(self, client, spec):
    self.bigs.append(Big(self.clock, self.plan_for))
    return self.bigs[-1]

  def close(self):
    self.s.close()
    self.s._thread.join(5)

  def offer(self, shadow_why=None):
    with self.s._lock:
      self.s._available, self.s._shadow_why = shadow_why is None, shadow_why
      self.s._pings = 0
      self.s._joined = (SimpleNamespace(dead=False, link=None, close=lambda: None), 'spec')
    self.next_ping = self.clock() + 1.0

  def frame(self, in_control=True):
    """One of modeld's frames. Whatever the small model publishes is checked against one that ran alone."""
    if self.pings and self.s._joined is not None and self.clock() >= self.next_ping:
      self.s._pinged_at, self.s._pings, self.next_ping = self.clock(), self.s._pings + 1, self.clock() + 1.0
    if self.s._ask_in_control is None:
      self.s.in_control = in_control
    x, t, data = self.rng.standard_normal(4), self.rng.standard_normal(3), self.rng.bytes(8)
    self.ref.plan = self.small.plan
    want = self.ref.run({'road': SimpleNamespace(data=bytearray(data))}, {'t': t.copy()}, {'x': x.copy()})
    out = self.s.run({'road': SimpleNamespace(data=bytearray(data))}, {'t': t}, {'x': x})
    if out.get('from') != 'big':
      self.test.assertEqual((out['n'], out['history'].tobytes()), (want['n'], want['history'].tobytes()), f'frame {self.n}: not the small-only run')
    self.flags = self.tracker.update(True, self.s.chestnut, in_control, self.s.big_model_state)
    self.clock.advance(DT)
    self.n += 1
    return out.get('from') == 'big'

  def until_it_drives(self, most):
    """The frame the large model takes over on, or None. Until then nothing selfdrived reads moves."""
    for i in range(most):
      if self.frame():
        return i
      self.test.assertFalse(self.s.chestnut)
      self.test.assertNotEqual(self.s.big_model_state, 'running')
      self.test.assertFalse(self.flags.no_entry or self.flags.link_lost or self.flags.settling, f'frame {i}')
      self.test.assertEqual(self.small.resets, 0)
    return None

  def prove(self):
    """A link that has waited long enough, the car moving until now."""
    self.offer()
    self.stop = False
    for _ in range(60):
      self.test.assertFalse(self.frame())
    self.stop = True

  def hold(self, frames):
    """To the end of a hold's nth frame."""
    self.prove()
    for _ in range(joining.REJOIN_FRAMES - 1 + frames):
      self.test.assertFalse(self.frame())
    self.test.assertTrue(self.s._holding)
    self.test.assertEqual(self.s._hold_frames, frames)

  @property
  def big(self):
    return self.bigs[-1]


class TestItComesBack(unittest.TestCase):
  def test_at_a_held_stop_after_a_second_of_agreement(self):
    rig = Rig(self)
    rig.prove()
    self.assertEqual(rig.until_it_drives(100), SOONEST - 1)
    self.assertEqual((rig.s.big_model_state, rig.s.chestnut, len(rig.bigs)), ('running', True, 1))
    self.assertEqual(rig.s.client, rig.big.client)
    # it waits on the link as a driving one does, and its telemetry lines say so
    self.assertIsNone(rig.big.io_wait)
    self.assertEqual(rig.big.telemetry_mode, 'drive')
    self.assertEqual(rig.s.handovers, 2)   # the hold's start and the take-over
    # selfdrived's second of no engaging starts here, and not before
    self.assertTrue(rig.flags.no_entry and rig.flags.settling)

  def test_beside_the_small_model_it_is_bounded_and_says_it_does_not_drive(self):
    rig = Rig(self)
    rig.hold(1)
    self.assertEqual((rig.big.io_wait, rig.big.telemetry_mode), (joining.SHADOW_IO_WAIT, 'shadow'))
    self.assertEqual(rig.big.calls, [('prepare', 1), ('send', 1), ('end', 1)])
    # its frame is on the link before the small model runs and is read after, so the phone works through that run
    run = rig.small.run
    rig.small.run = lambda *a: (rig.big.calls.append('small'), run(*a))[1]
    rig.frame()
    self.assertEqual(rig.big.calls[3:], [('prepare', 2), ('send', 2), 'small', ('end', 2)])
    self.assertEqual(rig.s.big_model_state, 'joining')
    self.assertFalse(rig.s.big_model_available)
    self.assertFalse(rig.s._runtime(0, {}, {}, False)['active'])

  def test_its_bounds(self):
    self.assertEqual((joining.REJOIN_FRAMES, joining.REJOIN_AGREE, joining.REJOIN_HOLD_FRAMES, joining.REJOIN_PINGS), (20, 20, 100, 2))
    self.assertEqual((joining.REJOIN_REST, joining.REJOIN_PING_FRESH, joining.REJOIN_HANDBACKS), (30.0, 2.5, 3))
    # model_state hands back on one late frame of the first PROVING_FRAMES: that must happen before it drives, not after
    self.assertGreaterEqual(joining.REJOIN_AGREE, PROVING_FRAMES)

  def test_it_hands_back_later_as_any_large_model_does_and_comes_back_again(self):
    rig = Rig(self)
    rig.prove()
    rig.until_it_drives(100)
    for _ in range(40):
      self.assertTrue(rig.frame())
    rig.big.mode = 'run'
    rig.ref, rig.small.h = Small(), np.zeros(4)   # reset at the hand-back, as before: a new history from here
    rig.s.run({}, {}, {'x': np.zeros(4)})
    self.assertFalse(rig.s.chestnut)
    self.assertEqual((rig.small.resets, rig.s._drops), (1, 1))
    for _ in range(4):
      rig.s.run({}, {}, {'x': np.zeros(4)})
      rig.clock.advance(DT)
    # and again at a stop, a rest after its last try
    tried = rig.s._tried_at
    rig.ref.h, rig.ref.calls = rig.small.h.copy(), rig.small.calls
    rig.offer()
    while len(rig.bigs) < 2:
      rig.frame()
      self.assertLess(rig.clock() - tried, 60)
    self.assertGreaterEqual(rig.s._tried_at - tried, joining.REJOIN_REST)


class TestTheOrder(unittest.TestCase):
  """The stop, the link, the small model's plan and the large model's agreement come true in every order, two seconds apart."""

  def test_every_order(self):
    for order in itertools.permutations(('stop', 'link', 'small', 'large')):
      with self.subTest(order=order):
        agrees = [False]
        rig = Rig(self, plan_for=lambda n, agrees=agrees: STAYS if agrees[0] else plan(5.0))
        rig.stop, rig.small.plan = False, SETS_OFF
        since = {}
        for name in order:
          since[name] = rig.n
          if name == 'stop':
            rig.stop = True
          elif name == 'link':
            rig.offer()
          elif name == 'small':
            rig.small.plan = STAYS
          else:
            agrees[0] = True
          if name != order[-1]:
            self.assertIsNone(rig.until_it_drives(40), f'it drove without {order[-1]}')
        drove = None
        while drove is None and rig.n < 1500:
          if rig.s._big is None and rig.s._joined is None:
            rig.offer()              # let go for want of agreement: the join thread has it ready again
          before = rig.n
          drove = before if rig.until_it_drives(1) is not None else None
        self.assertIsNotNone(drove, 'it never came back')
        # never sooner than each condition's own wait
        self.assertGreaterEqual(drove - since['stop'], SOONEST - 1)
        self.assertGreaterEqual(drove - since['link'], 2.0 / DT + joining.REJOIN_AGREE - 1)   # two keepalives, a second apart
        for plans in ('small', 'large'):
          self.assertGreaterEqual(drove - since[plans], joining.REJOIN_AGREE - 1)
        rig.close()


def _set(name, value):
  return lambda rig: setattr(rig, name, value)


def _mode(value):
  return lambda rig: setattr(rig.big, 'mode', value)


class TestDroppedPartWay(unittest.TestCase):
  """Each condition goes away on a frame of the hold: the large model goes with it, unpublished."""

  # what goes, how it is brought back, why it was let go
  DROPS = {
    'the stop': (_set('stop', False), _set('stop', True), joining.NOT_AGREED),
    'the window raises': (lambda rig: setattr(rig.window, 'side_effect', RuntimeError('gone')),
                          lambda rig: setattr(rig.window, 'side_effect', lambda: rig.stop), joining.NOT_AGREED),
    'the small model sets off': (lambda rig: setattr(rig.small, 'plan', SETS_OFF), lambda rig: setattr(rig.small, 'plan', STAYS), joining.NOT_AGREED),
    'the small model has no plan': (lambda rig: setattr(rig.small, 'plan', None), lambda rig: setattr(rig.small, 'plan', STAYS), joining.NOT_AGREED),
    'prepare fails': (_mode('prepare'), None, joining.LOST),
    'the send fails': (_mode('send'), None, joining.LOST),
    'the answer never comes': (_mode('end'), None, joining.LOST),
    'the answer is not finite': (_mode('nan'), None, joining.BAD_OUTPUT),
    'it writes to what it was handed': (_mode('mutate'), None, joining.LOST),
    'it falls behind': (_mode('behind'), None, joining.BEHIND),
    'modeld drops frames': (lambda rig: setattr(rig.s, 'frame_drop_ratio', 0.01), lambda rig: setattr(rig.s, 'frame_drop_ratio', 0.0), joining.BEHIND),
  }

  def test_each_on_any_frame_lets_it_go_and_the_next_try_waits(self):
    for (what, (drop, back, why)), at in itertools.product(self.DROPS.items(), (1, 4, joining.REJOIN_AGREE - 1)):
      with self.subTest(what=what, at=at):
        rig = Rig(self)
        rig.hold(at)
        tried = rig.s._tried_at
        drop(rig)
        self.assertFalse(rig.frame(), 'the frame it was dropped on is the small model\'s')
        if what.startswith('the small model'):
          self.assertFalse(rig.frame())   # its plan is read off the frame before
        self.assertFalse(rig.s._holding)
        self.assertIsNone(rig.s._big)
        self.assertEqual((rig.s.handovers, rig.small.resets), (2, 0))
        self.assertEqual(rig.s._retired, (rig.big, why))   # for the join thread to say goodbye to and keep or close
        # a stop that ended is no failure of the link's: in stop and go it would be backed off for a minute by the eighth
        self.assertEqual(rig.s._failures, 0 if why == joining.NOT_AGREED else 1)
        self.assertLessEqual(rig.s._rejoin_at - rig.clock(), joining.REJOIN_DELAY_QUICK)
        if back is not None:
          back(rig)
        # ready again at once, at the same stop: nothing for a rest, then another go, which lands
        rig.offer()
        while rig.clock() - tried < joining.REJOIN_REST - DT:
          self.assertFalse(rig.frame())
          self.assertEqual(len(rig.bigs), 1, 'a second try too soon')
        self.assertIsNotNone(rig.until_it_drives(joining.REJOIN_FRAMES + joining.REJOIN_AGREE + 2))
        rig.close()

  def test_one_answer_that_does_not_agree_starts_the_count_over(self):
    for odd in (plan(0.6), plan(aside=0.6), plan(end=11.0), None):
      with self.subTest(odd=None if odd is None else odd[0, -1, :4].tolist()):
        rig = Rig(self, plan_for=lambda n, odd=odd: odd if n == 10 else STAYS)
        rig.prove()
        self.assertEqual(rig.until_it_drives(100), joining.REJOIN_FRAMES - 1 + 10 + joining.REJOIN_AGREE - 1)
        rig.close()

  def test_a_late_answer_starts_it_over_too_and_is_never_compared(self):
    rig = Rig(self)
    rig.hold(10)
    rig.big.mode = 'held'
    self.assertFalse(rig.frame())
    self.assertEqual(rig.s._agreed, 0)
    rig.big.mode = None
    self.assertEqual(rig.until_it_drives(100), joining.REJOIN_AGREE - 1)

  def test_the_driver_engages_while_the_deciding_frame_runs(self):
    # the stop is read before the small model's run, and he presses resume during it: openpilot is on, holding the car
    a = adapter_on(standstill=False)
    rig = Rig(self, rejoin=a.mid_drive_window(), in_control=a.in_control)
    rig.offer()
    self.assertIsNone(rig.until_it_drives(60))
    a._sm.say()
    self.assertIsNone(rig.until_it_drives(SOONEST - 1))
    self.assertEqual(rig.s._agreed, joining.REJOIN_AGREE - 1)
    run = rig.small.run
    rig.small.run = lambda *args: (a._sm.say(enabled=True, longActive=True), run(*args))[1]
    self.assertFalse(rig.frame(), 'published with longitudinal control acting on it')
    self.assertFalse(rig.s._holding)

  def test_a_comparison_that_raises_costs_the_hold_and_not_the_frame(self):
    rig = Rig(self)
    rig.hold(3)
    with mock.patch.object(joining, 'disagreement', side_effect=ValueError('?')):
      self.assertFalse(rig.frame())
    self.assertFalse(rig.s._holding)

  def test_a_drive_that_ends_in_the_hold_closes_it(self):
    rig = Rig(self)
    rig.hold(3)
    rig.s.close()
    self.assertTrue(rig.big.closed)
    self.assertFalse(rig.s._holding)


class TestThePlans(unittest.TestCase):
  def test_what_agrees(self):
    for small, large, agrees in (
      (STAYS, STAYS, True), (STAYS, plan(0.49), True), (STAYS, plan(0.51), False), (plan(0.51), plan(0.51), False), (plan(0.51), STAYS, False),
      (STAYS, plan(aside=0.49), True), (STAYS, plan(aside=-0.51), False),
      # ~195 m apart, moving, is why a swap waits for a stop; at one the whole paths have to end together too
      (STAYS, plan(end=9.9), True), (STAYS, plan(end=10.1), False), (STAYS, plan(end=195.0), False),
      (None, STAYS, False), (STAYS, None, False),
    ):
      with self.subTest(small=None if small is None else small[0, -1, :4].tolist(), large=None if large is None else large[0, -1, :4].tolist()):
        self.assertEqual(joining.disagreement(joining.plan_of({'plan': small}), joining.plan_of({'plan': large})) is None, agrees)

  def test_a_plan_modeld_would_not_parse_is_none(self):
    nan = plan()
    nan[0, 20, 7] = np.nan
    for outputs in (None, {}, {'plan': None}, {'plan': nan}, {'plan': plan()[0]}, {'plan': plan()[:, :32]}, {'plan': plan()[:, :, :3]}):
      self.assertIsNone(joining.plan_of(outputs))
    kept = {'plan': plan()}
    got = joining.plan_of(kept)
    kept['plan'][:] = 9.0
    self.assertEqual(float(np.abs(got).max()), 0.0, 'not a copy')

  def test_the_speed_is_read_over_the_first_two_seconds(self):
    self.assertAlmostEqual(T_IDXS[joining.REJOIN_POINTS - 1], 1.914, places=3)
    for i, stays in ((joining.REJOIN_POINTS - 1, False), (joining.REJOIN_POINTS, True)):
      p = plan()
      p[0, i, 3] = 3.0
      self.assertEqual(joining.stays(joining.plan_of({'plan': p})), stays)

  # the phone's first answers at two real stops: (peak speed over 1.9 s, travel after 10 s)
  FAST = [(5.36, 60.2), (5.33, 60.0), (5.37, 60.1), (5.33, 60.0)] + [(0.2, 6.0)] * 8 + [(0.26, 5.0)] * 8 + [(0.05, 1.0)] * 60   # 1f9, 37.45 s
  SLOW = [(3.5, 40.0)] * 4 + [(0.63, 6.0), (0.62, 6.0), (0.55, 5.0), (0.49, 5.0)] + \
         [(0.68 + 0.6 * i / 28, 8.0) for i in range(29)] + [(1.2 - 0.7 * i / 19, 6.0) for i in range(19)] + [(0.3, 3.0)] * 60          # 2026-11-21, 140.0 s
  NEVER = SLOW[:56] * 2

  def test_the_phones_real_warm_ups(self):
    # each drives on the 20th answer running that agrees. The slow one agreed once before it had settled, by 0.01 m/s, on its
    # eighth, and was 1.3 m/s off a second and a half later. One that does not settle is let go, and nothing of it was published
    for name, answers, drives in (('fast', self.FAST, 4 + joining.REJOIN_AGREE), ('slow', self.SLOW, 56 + joining.REJOIN_AGREE), ('never', self.NEVER, None)):
      with self.subTest(name):
        rig = Rig(self, plan_for=lambda n, a=answers: plan(a[n - 1][0], end=a[n - 1][1]))
        rig.prove()
        got = rig.until_it_drives(joining.REJOIN_FRAMES + joining.REJOIN_HOLD_FRAMES + 20)
        self.assertEqual(got, None if drives is None else joining.REJOIN_FRAMES - 1 + drives - 1)
        self.assertEqual(rig.big.n, drives or joining.REJOIN_HOLD_FRAMES)
        rig.close()


class TestTheLinkIsProven(unittest.TestCase):
  def test_not_before_it_has_answered_twice(self):
    rig = Rig(self)
    rig.offer()
    # the second keepalive is 2 s after it was ready, to the frame each lands on
    self.assertIn(rig.until_it_drives(200) - (joining.REJOIN_AGREE - 1), range(40, 43))

  def test_one_that_does_not_answer_or_no_longer_does_is_not_tried(self):
    rig = Rig(self)
    rig.pings = False
    rig.offer()
    self.assertIsNone(rig.until_it_drives(200))
    self.assertEqual(rig.bigs, [], 'never answered')
    rig.s._pings, rig.s._pinged_at = 5, rig.clock() - joining.REJOIN_PING_FRESH - DT
    self.assertIsNone(rig.until_it_drives(50))
    self.assertEqual(rig.bigs, [], 'its newest answer is old')
    rig.pings = True
    self.assertIsNotNone(rig.until_it_drives(100))

  def test_a_phone_that_keeps_leaving_waits_for_everything_off(self):
    for ways in (('behind',) * 3, ('end',) * 3, ('behind', 'end', 'nan')):   # late, lost, and not finite
      with self.subTest(ways=ways):
        rig = Rig(self)
        for way in ways:
          rig.offer()
          while not rig.s._holding:
            rig.frame()
            self.assertLess(rig.n, 5000)
          rig.big.mode = way
          rig.frame()
        self.assertEqual(rig.s._lags + rig.s._drops, joining.REJOIN_HANDBACKS)
        rig.offer()
        self.assertIsNone(rig.until_it_drives(1500))
        self.assertEqual(len(rig.bigs), joining.REJOIN_HANDBACKS)
        self.assertTrue(rig.frame(in_control=False), 'the window it always had is still there')
        rig.close()

  def test_a_link_that_may_not_drive_is_never_tried_with_something_in_control(self):
    rig = Rig(self)
    rig.offer(shadow_why='an adapter that is not the phone')
    self.assertIsNone(rig.until_it_drives(300))
    self.assertEqual(rig.bigs, [])
    # nor when the gate's answer lands between the window's and the lock
    rig.s._rejoin_run = 100
    self.assertFalse(rig.s._window_open())


class TestTheWindowsAnswer(unittest.TestCase):
  def test_a_car_about_to_go_is_not_tried(self):
    # not even begun: a try costs the next one 30 s
    for going in (SETS_OFF, None):
      rig = Rig(self)
      rig.small.plan = going
      rig.prove()
      self.assertIsNone(rig.until_it_drives(100))
      self.assertEqual(rig.bigs, [])
      rig.small.plan = STAYS
      self.assertEqual(rig.until_it_drives(100), SOONEST)   # a second of it first, read off the frame before
      rig.close()

  def test_only_true_opens_it(self):
    for answer in (False, None, 1, 'yes', np.bool_(True), mock.Mock()):
      with self.subTest(answer=answer):
        rig = Rig(self)
        rig.offer()
        rig.stop = answer
        self.assertIsNone(rig.until_it_drives(150))
        self.assertEqual(rig.bigs, [])
        rig.close()

  def test_a_flicker_starts_the_second_over(self):
    rig = Rig(self)
    rig.prove()
    for _ in range(joining.REJOIN_FRAMES - 1):
      rig.frame()
    rig.stop = False
    rig.frame()
    rig.stop = True
    self.assertEqual(rig.until_it_drives(100), SOONEST - 1)

  def test_one_that_raises_is_said_once(self):
    rig = Rig(self)
    rig.offer()
    rig.window.side_effect = RuntimeError('no')
    self.assertIsNone(rig.until_it_drives(100))
    self.assertEqual(sum('mid-drive window failed' in line for line in rig.log.said()), 1)

  def test_it_is_asked_only_while_it_can_matter(self):
    rig = Rig(self)
    for _ in range(20):
      rig.frame()
    rig.window.assert_not_called()          # no link
    rig.offer()
    self.assertTrue(rig.frame(in_control=False), 'nothing in control: it lands at once, unheld, as before')
    self.assertEqual((rig.s.handovers, rig.big.io_wait), (1, None))
    for _ in range(20):
      rig.frame()
    rig.window.assert_not_called()          # nor while the large model drives

  def test_nothing_in_control_in_the_hold_changes_nothing(self):
    rig = Rig(self)
    rig.hold(5)
    drove = next(i for i in range(60) if rig.frame(in_control=False))
    self.assertEqual(drove, joining.REJOIN_AGREE - 5 - 1)

  def test_a_shut_window_is_no_window(self):
    # frame for frame and line for line what a joining model without one does
    def lines(rejoin):
      rig = Rig(self)
      rig.s._ask_rejoin = rejoin
      rig.offer()
      drove = [rig.frame(in_control=i < 150) for i in range(200)]
      said = rig.log.frame()
      rig.close()
      return drove, said, rig.s.handovers, rig.small.calls
    self.assertEqual(lines(None), lines(lambda: False))


# -- the fork's half: what counts as a stop ------------------------------------------------------------------------------

STOP = {'standstill': True, 'brakePressed': True, 'gasPressed': False, 'steeringPressed': False,
        'enabled': False, 'latActive': False, 'longActive': False, 'torque': 0.0, 'accel': 0.0}


class SM(dict):
  """The adapter's SubMaster, with this fork's own messages in it: what is said is read at the next update()."""
  alive = valid = True
  fails = False
  said: dict = {}

  def update(self, timeout):
    if self.fails:
      raise RuntimeError('the socket is gone')
    super().update(self.said)

  def all_alive(self, services):
    return self.alive

  def all_valid(self, services):
    return self.valid

  def say(self, mads=True, **over):
    from openpilot.cereal import log
    v = {**STOP, **over}
    said = {}
    said['carState'] = log.Event.new_message(carState={k: v[k] for k in ('standstill', 'brakePressed', 'gasPressed', 'steeringPressed')}).carState
    said['carControl'] = log.Event.new_message(carControl={'enabled': v['enabled'], 'latActive': v['latActive'], 'longActive': v['longActive'],
                                                              'actuators': {'torque': v['torque'], 'accel': v['accel']}}).carControl
    said['carControlSP'] = log.Event.new_message(carControlSP={'mads': {'enabled': mads}}).carControlSP
    self.said = said
    return self


def adapter_on(**over):
  a = Adapter()
  a._sm = SM().say(**over)
  a._sm.update(0)
  return a


class TestTheForksStop(unittest.TestCase):
  def test_every_condition_is_needed(self):
    opens = []
    for values in itertools.product((False, True), repeat=7):
      said = dict(zip(list(STOP)[:7], values, strict=True))
      a = adapter_on(**said)
      self.assertTrue(a.in_control())        # MADS is on throughout
      if a.mid_drive_window()() is True:
        opens.append(said)
    self.assertEqual(opens, [{k: STOP[k] for k in list(STOP)[:7]}])
    for commanded in ({'torque': 0.01}, {'accel': -0.5}, {'accel': 0.5}):
      self.assertIs(adapter_on(**commanded).mid_drive_window()(), False)

  def test_what_it_read_has_to_be_fresh_valid_and_this_frames(self):
    a = Adapter()
    self.assertIs(a.mid_drive_window()(), False, 'nothing read yet')
    for old in ('alive', 'valid'):
      a = adapter_on()
      setattr(a._sm, old, False)
      a.in_control()
      self.assertIs(a.mid_drive_window()(), False, old)
    # in_control() failed on this frame: the last stop still stands in the SubMaster, alive as it was
    a = adapter_on()
    a.in_control()
    self.assertIs(a.mid_drive_window()(), True)
    a._sm.fails = True
    self.assertTrue(a.in_control())
    self.assertTrue(a._sm.all_alive(()) and a._sm['carState'].standstill)
    self.assertIs(a.mid_drive_window()(), False)
    a._sm.fails = False
    a.in_control()
    self.assertIs(a.mid_drive_window()(), True)

  def test_through_the_joining_model_the_drivers_stop_and_never_openpilots(self):
    a = adapter_on()
    rig = Rig(self, rejoin=a.mid_drive_window(), in_control=a.in_control)
    rig.offer()
    # route 1f9's 20 stops: openpilot on and holding the car, the driver's foot off the brake. An hour of them
    for held in ({'enabled': True, 'longActive': True, 'brakePressed': False, 'accel': -2.0}, {'enabled': True, 'longActive': True, 'brakePressed': False},
                 {'enabled': True}, {'brakePressed': False}, {'standstill': False}):
      a._sm.say(**held)
      self.assertIsNone(rig.until_it_drives(100), held)
      self.assertEqual(rig.bigs, [])
    # he presses the brake: openpilot goes off, MADS stays on
    a._sm.say()
    self.assertEqual(rig.until_it_drives(100), SOONEST - 1)
    # and off he goes, MADS steering on the phone's model
    a._sm.say(standstill=False, brakePressed=False, latActive=True, torque=0.2)
    self.assertTrue(all(rig.frame() for _ in range(100)))

  def test_jetlink_has_it_takes_it_and_asks_once(self):
    self.assertIn('mid_drive_window', interface.optional(interface.ModelSide))
    self.assertEqual(interface.conformance(Adapter(), interface.Openpilot), [])
    self.assertIn('rejoin=mid_drive_window(op, parts.log)', inspect.getsource(joining.join))
    log, a = mock.MagicMock(), Adapter()
    self.assertEqual(joining.mid_drive_window(a, log), a._driver_holds_the_stop)
    log.exception.assert_not_called()
    log.error.assert_not_called()

  def test_a_broken_one_is_none_and_the_link_lives(self):
    log = mock.MagicMock()
    self.assertIsNone(joining.mid_drive_window(object(), log))
    self.assertIsNone(joining.mid_drive_window(SimpleNamespace(mid_drive_window=lambda: None), log))
    log.exception.assert_not_called()
    self.assertIsNone(joining.mid_drive_window(SimpleNamespace(mid_drive_window=mock.Mock(side_effect=RuntimeError('no'))), log))
    log.exception.assert_called_once()
    self.assertIsNone(joining.mid_drive_window(SimpleNamespace(mid_drive_window=lambda: True), log))
    log.error.assert_called_once()


class TestMadsResumes(OpenpilotTestCase):
  """selfdrived refuses to engage for the second after a swap (bigModelLoading), and MADS is paused while the brake is down. It
  asks to resume on every tick, so the refusal can only delay the steering, never leave it off."""

  def test_the_no_entry_second_only_delays_it(self):
    from openpilot.cereal import log
    from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake
    from openpilot.sunnypilot.mads.state import State
    from openpilot.sunnypilot.mads.tests.test_mads_steering_mode import make_car_state, make_mads
    mads, sd = make_mads(self._fixture('mocker'), MadsSteeringModeOnBrake.PAUSE)
    mads.enabled, mads.state_machine.state = True, State.paused

    def tick(brake, no_entry):
      sd.events.clear()
      sd.events_sp.clear()
      if no_entry:
        sd.events.add(log.OnroadEvent.EventName.bigModelLoading)
      cs = make_car_state(brake_pressed=brake, standstill=brake)
      mads.update(cs)
      sd.CS_prev = cs
      return mads.state_machine.state

    self.assertEqual({tick(True, True) for _ in range(50)}, {State.paused})
    self.assertEqual({tick(False, True) for _ in range(50)}, {State.paused})   # his foot is off inside that second
    self.assertEqual(tick(False, False), State.enabled)


# -- the real join thread, client and model state ------------------------------------------------------------------------

class TestTheJoinThread(unittest.TestCase):
  """What Rig does by hand: the join thread counts a link's keepalives from when it was ready."""

  def test_it_proves_each_link_afresh(self):
    clients = []

    def connect(should_stop=None):
      clients.append(SimpleNamespace(dead=False, link=None, state_rx=None, close=lambda: None, fails=False))
      client = clients[-1]

      def ping(**kwargs):
        if client.fails:
          raise LinkTimeout('no answer')
      client.ping = ping
      return client, 'spec'

    progress = mock.MagicMock()
    with mock.patch.object(joining, 'KEEPALIVE_PERIOD', 0.02), mock.patch.object(joining, 'REJOIN_DELAY_QUICK', 0.05), \
         mock.patch.object(gadget, 'RECORD_PERIOD', 3600.0), mock.patch.object(gadget, 'MODELD', Path(tempfile.mkdtemp()) / 'm.json'):
      s = joining.JoiningModelState(Small(), connect, lambda c, sp: None, progress=progress, log=shadow.Log(), rejoin=lambda: False)
      try:
        self.wait(lambda: s._pings >= 3)
        self.assertLess(time.monotonic() - s._pinged_at, 1.0)
        clients[0].fails = True
        self.wait(lambda: len(clients) == 2 and s._joined is not None)
        self.assertLess(s._pings, 3, 'the last link\'s answers were counted for this one')
        self.assertTrue(any(c.args[2] == joining.READY_AT_A_STOP for c in progress.report.call_args_list))
      finally:
        s.close()
        s._thread.join(5)

  def wait(self, what, most=5.0):
    end = time.monotonic() + most
    while not what():
      self.assertLess(time.monotonic(), end, 'timed out')
      time.sleep(0.002)


class Phone(shadow.Phone):
  """test_shadow's phone, that answers a keepalive too."""

  def _serve(self, t):
    try:
      while not self._stop.is_set():
        try:
          msg = t.recv(timeout=0.2)
        except LinkTimeout:
          continue
        if msg.msg_type == P.Msg.PING:
          t.send(P.Msg.PONG, msg.seq)
        elif msg.msg_type == P.Msg.INFER_REQ:
          frame_id = P.unpack_infer_req(msg.payload)[0]
          t.send(P.Msg.INFER_RESP, msg.seq, (P.pack_infer_resp(frame_id, P.Status.OK, 0, 0, 0) +
                                             np.full(self.spec.reply_nelem, frame_id, np.float32).tobytes(),))
    except (TimeoutError, LinkError, OSError):
      pass
    finally:
      t.close()


class TestOverASocket(unittest.TestCase):
  """The production model state, client and join thread against a phone over loopback, modeld's loop in real time."""

  def test_refused_at_one_stop_it_keeps_its_link_and_comes_back_at_the_next(self):
    phone = Phone(shadow._spec())
    self.addCleanup(phone.close)
    tmp, log = Path(tempfile.mkdtemp()), shadow.Log()
    for target, name, value in ((joining, 'KEEPALIVE_PERIOD', 0.05), (joining, 'REJOIN_REST', 1.0),
                                (joining, 'REJOIN_DELAY_QUICK', 0.05), (gadget, 'RECORD_PERIOD', 3600.0),
                                (gadget, 'MODELD', tmp / 'modeld.json'), (gadget, 'STATUS', tmp / 's.json')):
      p = mock.patch.object(target, name, value)
      p.start()
      self.addCleanup(p.stop)

    agrees, links = [False], []

    class Parser:
      def parse_outputs(self, outputs):
        return {'plan': plan() if agrees[0] else plan(5.0), 'from': np.array(1.0)}

    def connect(should_stop=None):
      # link.Link.open: the client it has while that is alive
      if not links or links[-1][0].dead:
        links.append(phone.dial())
      return links[-1]

    face = interface.ModelFace(parser=Parser, frame_size=lambda w, h: 0, desire_len=8, constants=None, lat_smooth_seconds=0.0, long_smooth_seconds=0.0,
                               get_action_from_model=lambda *a: None)
    warp = SimpleNamespace(output=bytes(phone.spec.warped_nbytes), start=lambda *a: None, wait=lambda: None)
    small, ref, a = Small(), Small(), adapter_on(standstill=False, brakePressed=False)
    s = joining.JoiningModelState(small, connect, lambda client, spec: JetlinkModelState(client, spec, warp, face=face, log=log, event=lambda *a, **k: None),
                                  reset_small=small.reset, progress=mock.MagicMock(), log=log, in_control=a.in_control, warm_handback=True,
                                  rejoin=a.mid_drive_window())
    self.addCleanup(lambda: (s.close(), s._thread.join(5)))

    def frame():
      buf = np.arange(16, dtype=np.uint8)
      transforms = {'img': np.eye(3, dtype=np.float32), 'big_img': np.eye(3, dtype=np.float32)}
      inputs = {'desire_pulse': np.zeros(8, np.float32), 'traffic_convention': np.zeros(2), 'action_t': np.zeros(2, np.float32)}
      want = ref.run({'img': SimpleNamespace(data=buf)}, {}, {})
      out = s.run({'img': SimpleNamespace(data=memoryview(buf)), 'big_img': SimpleNamespace(data=memoryview(buf))}, transforms, inputs)
      time.sleep(0.005)
      if 'from' not in out:
        self.assertEqual(out['n'], want['n'])
      return 'from' in out

    self.assertFalse(any(frame() for _ in range(120)), 'it drove with the car moving')
    self.assertTrue(s.big_model_available, log.said())
    a._sm.say()
    self.assertFalse(any(frame() for _ in range(joining.REJOIN_FRAMES + joining.REJOIN_HOLD_FRAMES)), 'it drove, planning 5 m/s at a stop')
    self.assertFalse(s._holding)
    self.assertEqual(sum('let go at this stop after 100 frames, unpublished' in line for line in log.said()), 1, log.said())
    agrees[0] = True
    drove = next((i for i in range(1000) if frame()), None)
    self.assertIsNotNone(drove, log.said())
    self.assertIsNone(s._big.io_wait)
    self.assertTrue(s._thread.is_alive())
    self.assertEqual((s._drops, s._lags), (0, 0))
    self.assertEqual((s.big_model_state, s.chestnut, small.resets, phone.dials), ('running', True, 0, 1))
    self.assertTrue(all(frame() for _ in range(50)))


class TestLinkOffIsUnchanged(DefaultOff, unittest.TestCase):
  """With the link off (the default) nothing asks the fork about a stop."""

  def setUp(self):
    super().setUp()
    spy = mock.patch.object(Adapter, 'mid_drive_window', autospec=True)
    self.asked = spy.start()
    self.addCleanup(spy.stop)

  def test_no_setting_is_off(self):
    super().test_no_setting_is_off()
    self.asked.assert_not_called()

  def test_zero_is_off(self):
    super().test_zero_is_off()
    self.asked.assert_not_called()


if __name__ == '__main__':
  unittest.main()

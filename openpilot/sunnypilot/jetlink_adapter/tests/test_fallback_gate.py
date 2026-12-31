"""When the phone may drive again, how soon it is tried, whose time a late answer is, and what the phone is told (FORK.md row 231).

On route 20c (2026-12-30) the phone answered 3 % of its frames late, in bursts, and drove 5 % of 54 minutes: after two hand-backs it had to go a minute
without a late answer, the waits between tries grew to a minute, its lateness was counted as the comma being slow, and its own log said "modeld fell
behind the large model" of all of it. Pinned here:
- once it has handed back it drives again on 95 % of its last 25 s in time, however often it did; the first time on 5 s without a late one, as before;
- after late answers a try is never more than 10 s away; after anything else (a comma too slow for it, dropped camera frames, an answer that is no number,
  a frame or a load that failed, a lost link, a phone that may not drive) the wait grows to a minute, as before;
- what a frame waited for the answer is not the comma's cost; the comma's own time still is;
- the phone is told whose the fault was, whether it drove, and by what rule; a lost link first thing on the next one;
- nothing that goes wrong with telling it ends the join thread, the only one that opens a link;
- the file /data/jetlink_fallback_gate_off puts the first three back to what they were, and nothing else does;
- 20c's own late answers through all of it, with that file and without.

Pure Python: the joining model and the large model state are production code on the test's clock, the two models and the link are stand-ins.
"""
import functools
import inspect
import queue
import tempfile
import time
import unittest
from collections import Counter
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np

from jetlink import protocol as P
from jetlink.comma import gadget
from jetlink.openpilot import interface, joining, model_state

from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter.tests import test_seamless as seamless
from openpilot.sunnypilot.jetlink_adapter.tests import test_shadow as shadow

Adapter = jetlink_adapter._adapter_class()
DT = 0.05
WINDOW, LATE, SECOND = 500, 25, 20    # 25 s of frames, 5 % of them, a second


class Link:
  """A large model's link that keeps what is said over it, or, `dies`, goes with it: JetlinkClient.leave leaves a link whose send failed dead, and does not
  raise."""

  def __init__(self, dead=False, dies=False):
    self.dead, self.dies, self.closed, self.link, self.told = dead, dies, False, dict(shadow.ETH), []

  def leave(self, reason, **more):
    if self.dead:   # JetlinkClient's says nothing over a dead one
      return
    if self.dies:
      self.dead = True
    else:
      self.told.append({'reason': reason, **more})

  def close(self):
    self.dead = self.closed = True


class Rig(seamless.Rig):
  """test_seamless's, its links keeping what is said over them."""

  def build(self, client, spec):
    big = super().build(client, spec)
    big.client = Link()
    return big

  def hand_back(self, how='behind'):
    """The large model drives, and hands back; the next link is ready."""
    self.test.assertIsNotNone(self.until_it_drives(1300))
    self.fail(how)
    self.offer()

  def fail(self, how, dead=False):
    """It goes wrong from the next frame on, and is let go or hands back. What the join thread is left to say of it."""
    self.big.mode, self.big.client.dead = how, dead
    self.s.frame_drop_ratio = 0.012 if how == 'dropped' else 0.0
    for _ in range(joining.SHADOW_SETTLING_FRAMES + joining.SHADOW_OVER_IN_A_ROW):   # the longest any takes: one that costs the comma too much
      if self.s._big is not None:
        self.frame()
    self.s.frame_drop_ratio = 0.0
    self.test.assertIsNone(self.s._big)
    return self.s._retired

  def late(self, *at, frames=WINDOW, **kw):
    """So many frames, the answers to these late; none of them the large model's to drive."""
    for i in range(frames):
      self.big_mode('held' if i in at else None)
      self.test.assertFalse(self.frame(**kw), f'it drove frame {i}')
    self.big_mode(None)

  def big_mode(self, mode):
    if self.s._big is not None:
      self.big.mode = mode
    elif mode is not None:
      raise AssertionError('no large model runs yet')


class Joined(Rig):
  """The same with the production join thread doing its own work: each try of its finds the next link the test has for it."""

  def __init__(self, test):
    self.found, self.tried = queue.SimpleQueue(), []
    # what it waits for in real time, which none of this is about; the back-off itself is on the test's clock
    for name, value in (('REPLUG_POLL', 0.002), ('KEEPALIVE_PERIOD', 60.0), ('REJOIN_DELAY', 0.002)):
      p = mock.patch.object(joining, name, value)
      p.start()
      test.addCleanup(p.stop)
    with mock.patch.object(shadow, 'blocked', self.connect):
      super().__init__(test)

  def connect(self, should_stop=None):
    while not should_stop():
      try:
        self.tried.append(self.found.get(timeout=0.002))
      except queue.Empty:
        continue
      return self.tried[-1], 'spec'
    raise RuntimeError('closed')

  def offer(self):
    pass   # the join thread's to do here

  def build(self, client, spec):
    big = super().build(client, spec)
    big.client = client
    return big

  def wait(self, until):
    """Until the join thread has got that far."""
    end = time.monotonic() + 5.0
    while not until() and self.s._thread.is_alive() and time.monotonic() < end:
      time.sleep(0.001)
    self.test.assertTrue(self.s._thread.is_alive(), 'the join thread is dead: no phone for the rest of the drive')
    self.test.assertTrue(until())

  def find(self, *links):
    """The join thread finds these, one a try, and the large model runs beside the small one over the last."""
    for link in links:
      self.found.put(link)
    self.clock.t = max(self.clock.t, self.s._rejoin_at)
    self.wait(lambda: self.s._joined is not None)
    self.frame()
    self.test.assertIs(self.s._big, self.big)
    self.test.assertIs(self.big.client, links[-1])


class TestTheGate(unittest.TestCase):
  def back(self, times=1):
    rig = Rig(self)
    for _ in range(times):
      rig.hand_back()
    rig.frame()   # the next one runs beside from here
    return rig

  def test_its_bounds(self):
    self.assertEqual((joining.PROOF_WINDOW, joining.PROOF_LATE, joining.AGREE_FRAMES), (WINDOW, LATE, SECOND))
    self.assertEqual((WINDOW * DT, 1 - LATE / WINDOW), (25.0, 0.95))
    # half the share of late answers that hands it back
    self.assertEqual(LATE / WINDOW, model_state.HOLDS_ALLOWED / (model_state.HOLD_WINDOW / DT) / 2)

  def test_95_percent_in_time_over_25_s_is_enough_and_less_is_not(self):
    spread = [10 + 18 * i for i in range(LATE)]                # the last of them 56 frames before the end of the 25 s
    rig = self.back()
    rig.late(*spread, frames=WINDOW - 1)                       # with the frame that joined, 500
    self.assertEqual(rig.until_it_drives(), 0)
    rig = self.back()
    rig.late(*spread, 465, frames=WINDOW - 1)                  # one more: until the first of the 26, its 12th frame, is 25 s old
    self.assertEqual(rig.until_it_drives(), 12)

  def test_not_before_25_s_however_good_it_is(self):
    rig = self.back()
    rig.late(frames=WINDOW - 1)
    self.assertEqual(rig.until_it_drives(), 0)

  def test_a_new_try_starts_a_new_25_s(self):
    rig = self.back()
    rig.late(frames=WINDOW - 1)
    rig.fail('end')
    rig.offer()
    rig.frame()
    rig.late(3, frames=WINDOW - 1)
    self.assertEqual(rig.until_it_drives(), 0)

  def test_not_within_a_second_of_a_late_answer(self):
    for in_control in (True, False):
      with self.subTest(in_control=in_control):
        rig = self.back()
        rig.late(WINDOW - 2, frames=WINDOW - 1, in_control=in_control)
        self.assertEqual(rig.until_it_drives(in_control=in_control), SECOND)

  def test_the_two_still_have_to_agree(self):
    rig = self.back()
    near, rig.big_says = rig.big_says, seamless.TestToThePhone.APART['braking']
    rig.late(frames=WINDOW + 100)
    rig.big_says = near
    self.assertEqual(rig.until_it_drives(), SECOND)

  def test_however_often_it_handed_back(self):
    for times in (2, 3, 7):
      for how in ('behind', 'end'):
        with self.subTest(times=times, how=how):
          rig = Rig(self)
          for _ in range(times):
            rig.hand_back(how)
          self.assertEqual(rig.s._lags + rig.s._drops, times)
          self.assertEqual(rig.until_it_drives(1300), WINDOW)

  def test_the_first_time_is_as_it_was(self):
    rig = Rig(self)
    rig.frame()
    rig.late(50, frames=51)
    self.assertEqual(rig.until_it_drives(), joining.PROOF_FRAMES)
    # and a let-go is no hand-back
    rig = Rig(self)
    rig.frame()
    rig.fail('behind')
    rig.offer()
    self.assertEqual(rig.until_it_drives(), joining.PROOF_FRAMES)

  def test_the_count_is_the_windows_whatever_comes(self):
    rng, s = np.random.default_rng(4), SimpleNamespace(_lately=joining.deque(maxlen=WINDOW), _late=0, _on_time=0)
    said = []
    for p in (0.02, 0.5, 0.0, 1.0, 0.05):
      for late in rng.random(900) < p:
        joining.JoiningModelState._answered(s, bool(late))
        said.append(bool(late))
        self.assertEqual(s._late, sum(said[-WINDOW:]))
        self.assertEqual(s._on_time, len(said) if not any(said) else said[::-1].index(True))

  def test_it_says_what_it_took_over_on(self):
    rig = self.back()
    rig.late(5, 6, 300, frames=WINDOW - 1)
    rig.frame()
    line = next(line for line in reversed(rig.log.said()) if 'takes over' in line)
    self.assertIn('the large model takes over: its last 198 answers were in time, 3 of the last 500 late, and the last 198 agreed', line)


class TestTheRetry(unittest.TestCase):
  def waits(self, rig, tries, how='behind', dead=False):
    out = []
    for _ in range(tries):
      rig.offer()
      rig.frame()
      rig.fail(how, dead)
      out.append(round(rig.s._rejoin_at - rig.clock() + DT))
    return out

  def test_after_late_answers_10_s_at_most(self):
    self.assertEqual((joining.REJOIN_DELAY_UP, joining.REJOIN_DELAY_MAX), (10.0, 60.0))
    self.assertEqual(self.waits(Rig(self), 10), [1, 1, 1, 5, 10, 10, 10, 10, 10, 10])

  # how it goes, whether its link is dead by then, and what the comma calls it: all but late answers over a link that is up. Route 20c had none of these, so
  # nothing says that trying sooner is any good, and the old minute was all that kept a comma too slow for it from trying again and again
  ELSE = (('slow', False, joining.COSTLY), ('dropped', False, joining.DROPPED), ('nan', False, joining.BAD_OUTPUT), ('end', False, joining.LOST),
          ('end', True, joining.LOST), ('behind', True, joining.BEHIND))

  def test_after_anything_else_a_minute_as_before(self):
    for how, dead, why in self.ELSE:
      with self.subTest(how=how, dead=dead):
        rig = Rig(self)
        self.assertEqual(self.waits(rig, 10, how, dead), [1, 1, 1, 5, 10, 20, 40, 60, 60, 60])
        self.assertEqual(rig.s._retired.why, why)

  def test_it_is_the_last_failure_that_counts(self):
    rig = Rig(self)
    self.waits(rig, 7)
    for how, dead, _ in self.ELSE:
      with self.subTest(how=how, dead=dead):
        self.assertEqual(self.waits(rig, 1, how, dead), [60])
        self.assertEqual(self.waits(rig, 1), [10])

  def test_after_a_hand_back_too(self):
    for how, dead, why in (('behind', False, joining.BEHIND), *self.ELSE[1:]):   # one that drives is never let go for its cost
      with self.subTest(how=how, dead=dead):
        rig, got = Rig(self), []
        for _ in range(7):
          self.assertIsNotNone(rig.until_it_drives(1300))
          self.assertEqual((rig.fail(how, dead).why, rig.s._retired.drove), (why, True))
          got.append(round(rig.s._rejoin_at - rig.clock() + DT))
          rig.offer()
        self.assertEqual(got, [1, 1, 1, 5, 10, 10, 10] if (how, dead) == ('behind', False) else [1, 1, 1, 5, 10, 20, 40])

  def test_a_load_that_fails_keeps_the_minute(self):
    rig, got = Rig(self), []
    with mock.patch.object(rig.s, '_build', side_effect=RuntimeError('no prepared warp')):
      for _ in range(9):
        rig.offer()
        rig.frame()
        got.append(round(rig.s._rejoin_at - rig.clock() + DT))
    self.assertEqual(got, [1, 1, 1, 5, 10, 20, 40, 60, 60])

  def test_a_phone_that_may_not_drive_keeps_it_too(self):
    rig = Rig(self, gate='not the pinned phone')
    with mock.patch.object(joining, 'SHADOW_LET_GO_MAX', 100), mock.patch.object(joining, 'SHADOW_LET_GO_BUDGET', 100):
      got = []
      for _ in range(9):
        rig.offer()
        rig.frame(in_control=False)
        rig.fail('behind')
        got.append(round(rig.s._rejoin_at - rig.clock() + DT))
    self.assertEqual(got, [1, 1, 1, 5, 10, 20, 40, 60, 60])

  def test_and_a_fork_that_swaps_it_straight_in(self):
    # without warm_handback every try is a swap and a hand-back the driver sees, late answers or not
    rig, got = shadow.Rig(self), []
    for _ in range(9):
      rig.offer(None)
      self.assertEqual(rig.frame(False)['from'], 'big')
      rig.big.mode = 'behind'
      self.assertEqual([rig.frame(False).get('from') for _ in range(2)], ['big', None])   # its last frame, and the hand-back
      self.assertEqual(rig.s._retired.why, joining.BEHIND)
      got.append(round(rig.s._rejoin_at - rig.clock() + DT))
    self.assertEqual(got, [1, 1, 1, 5, 10, 20, 40, 60, 60])

  def test_a_drive_of_nothing_but_failures(self):
    # 10 s apart a drive has the thousand that 2.0 ** n cannot hold, and the wait is worked out on the frame thread
    for most in (10.0, 60.0):
      waits = [joining.rejoin_delay(n, most) for n in range(1, 5000)]
      self.assertEqual((waits[:4], set(waits[8:])), ([1.0, 1.0, 1.0, 5.0], {most}))
    rig = Rig(self)
    rig.s._shadow_failures = rig.s._failures = 5000
    self.assertEqual(self.waits(rig, 1), [10])
    self.assertIsNotNone(rig.until_it_drives() if rig.offer() is None else None)
    rig.fail('end', dead=True)
    self.assertEqual(round(rig.s._rejoin_at - rig.clock() + DT), 60)


# -- the production large model state on the test's clock ------------------------------------------------------------------------------------------------

class SimTime(shadow.TimeProxy):
  """Both clocks of the module it stands in for."""

  def __init__(self, clock):
    super().__init__(clock)
    self.perf_counter = clock


class Answers(Link):
  """JetlinkClient as JetlinkModelState calls it: an answer comes `wait` s after it is waited for, or, `late` or past the hold, not in time."""
  last_state, state_rx, nonce, frames_lost, last_timings = None, 0, 'test', 0, (0, 0, 20000)

  def __init__(self, clock):
    super().__init__()
    self.clock, self.seq, self.last_output, self.t = clock, 0, None, SimpleNamespace(datagrams=True)
    self.late, self.wait, self.overslept, self.busy = False, 0.0, 0.0, False

  def drain(self):
    return 0

  def infer_begin(self, *args, **kwargs):
    self.clock.advance(0.001)
    self.seq += 1
    return None if self.busy else self.seq

  def infer_end(self, seq, hold=None):
    if hold is not None and (self.late or self.wait > max(hold, 0.0)):
      self.clock.advance(max(hold, 0.0) + self.overslept)
      return None
    self.clock.advance(self.wait)
    self.last_output = np.zeros(1, np.float32)
    return self.last_output

  def waiting_for(self):
    return 0.0


class Drive:
  """modeld's loop at 20 Hz, a frame's parts taking as long as on 20c: the warp and its wait 3.9 ms, the send 1.0, the small model `own`, the parse 0.5.
  The two models agree."""

  def __init__(self, test, own=0.0352, warping=0.0039):
    self.clock, self.own, self.log = shadow.Clock(), own, shadow.Log()
    tmp, times = Path(tempfile.mkdtemp()), SimTime(self.clock)
    for target, name, value in ((joining, 'time', times), (model_state, 'time', times), (joining, 'SMALL_WARMUP_FRAMES', 0), (gadget, 'RECORD_PERIOD', 3600.0),
                                (gadget, 'MODELD', tmp / 'modeld.json'), (gadget, 'STATUS', tmp / 'status.json')):
      p = mock.patch.object(target, name, value)
      p.start()
      test.addCleanup(p.stop)
    outputs = {'plan': seamless.plan(), 'action': np.zeros(2)}

    def small(*args):
      self.clock.advance(self.own)
      return outputs

    parser = SimpleNamespace(parse_outputs=lambda raw: (self.clock.advance(0.0005), dict(outputs))[1])
    face = interface.ModelFace(parser=lambda: parser, frame_size=lambda w, h: 0, desire_len=8, constants=None, lat_smooth_seconds=0.0,
                               long_smooth_seconds=0.0, get_action_from_model=seamless.read)
    spec = SimpleNamespace(input_shapes={}, output_slices={'raw': slice(0, 1)}, frame_skip=4, sha256='s', checkpoint=None, packed_nelem=12,
                           packed_layout={'desire': (slice(0, 8), (8,)), 'traffic_convention': (slice(8, 10), (2,)), 'action_t': (slice(10, 12), (2,))})
    warp = SimpleNamespace(output=b'', start=lambda *a: None, wait=lambda: self.clock.advance(warping))
    self.s = joining.JoiningModelState(SimpleNamespace(run=small, lat_delay=0.0, get_action_from_model=seamless.read), shadow.blocked,
                                       lambda client, _: model_state.JetlinkModelState(client, spec, warp, face=face, log=self.log, event=lambda *a, **k: None),
                                       reset_small=lambda: None, progress=mock.MagicMock(), log=self.log, warm_handback=True)
    test.addCleanup(lambda: (self.s.close(), self.s._thread.join(5)))
    self.prev = seamless.act()
    self.inputs = {'desire_pulse': np.zeros(8, np.float32), 'traffic_convention': np.zeros(2), 'action_t': np.zeros(2)}
    self.bufs = {name: SimpleNamespace(data=bytearray(4)) for name in ('img', 'big_img')}
    self.offer()

  def offer(self):
    self.link = Answers(self.clock)
    with self.s._lock:
      self.s._available, self.s._shadow_why, self.s._joined = True, None, (self.link, 'spec')

  def frame(self, late=False, wait=0.0):
    """Whether the large model drove it."""
    began, self.link.late, self.link.wait, self.s.in_control = self.clock(), late, wait, True
    out = self.s.run(self.bufs, {'img': np.eye(3), 'big_img': np.eye(3)}, self.inputs)
    self.prev = self.s.get_action_from_model(out, self.prev, 0.3, 0.3, 10.0)
    self.took = self.clock() - began
    self.clock.t = max(self.clock.t, began + DT)
    return self.s.chestnut


class TestWhoseTimeItIs(unittest.TestCase):
  def test_a_frame_says_what_it_waited_for_its_answer(self):
    d = Drive(self)
    for _ in range(25):   # past the first 20, where one late answer lets it go
      d.frame()
    big = d.s._big
    for what, frame, waited in (('there already', {}, 0.0), ('in time', {'wait': 0.003}, 0.003), ('late', {'late': True}, joining.SHADOW_IO_WAIT)):
      d.frame(**frame)
      self.assertAlmostEqual(big.waited, waited, places=9, msg=what)
    d.link.overslept = 0.002
    d.frame(late=True)
    self.assertAlmostEqual(big.waited, joining.SHADOW_IO_WAIT, places=9, msg='a wake-up past the hold is the comma\'s')
    d.own = 0.044         # past the hold before it could wait
    d.frame(late=True)
    self.assertEqual(big.waited, 0.0)
    d.link.busy, d.own = True, 0.0352
    d.frame()
    self.assertEqual((big.held, big.waited), (True, 0.0), 'a frame that was not sent waited for nothing')
    self.assertIs(d.s._big, big)

  def test_one_that_drives_too(self):
    d = Drive(self)
    while not d.frame():
      pass
    d.frame(late=True)
    self.assertAlmostEqual(d.s._big.waited, model_state.HOLD_FRAME - 0.0039 - 0.001 - d.own, places=9)
    d.link.last_output = None      # nothing to publish again: it waits as long as it takes
    d.frame(wait=0.09)
    self.assertAlmostEqual(d.s._big.waited, 0.09, places=9)

  def test_late_answers_are_not_the_commas_cost(self):
    d = Drive(self)
    for i in range(600):
      d.link.overslept = 0.0015
      late = i > 20 and i % 16 == 5   # 6 in 100, as six late answers in 5 s: over the budget's p95 if they counted
      d.frame(late=late)
      self.assertEqual(d.took > joining.SHADOW_STEP_BUDGET, late, 'the frame itself does go past it')
    self.assertEqual((d.s._shadow_let_gos_run, d.s._big.client), (0, d.link))
    self.assertLess(d.s._shadow_step.p95_ms(), 43.0)

  def test_nor_are_answers_in_time_that_were_waited_for(self):
    d = Drive(self, own=0.0375)
    for _ in range(200):
      d.frame(wait=0.0035)    # 0.1 ms before the hold is over, and the parse after it
      self.assertIs(getattr(d.s._big, 'held', None), False)
      self.assertGreater(d.took, joining.SHADOW_STEP_BUDGET)
    self.assertEqual(d.s._shadow_let_gos_run, 0)

  def test_the_commas_own_time_still_is(self):
    for what, late in (('every answer in time', False), ('and with a phone that is late as well', True)):
      with self.subTest(what):
        d = Drive(self)
        for _ in range(90):   # enough that three slow ones do not make its p95
          d.frame()
        d.own = 0.0415
        for i in range(3):
          self.assertIsNotNone(d.s._big, f'let go after {i}')
          d.link.overslept = 0.0
          d.frame(late=late)
        self.assertIsNone(d.s._big)
        self.assertEqual((d.s._retired.why, d.s._retired.drove), (joining.COSTLY, False))
        self.assertIn('past 46 ms 3 frames in a row', d.s._retired.rule)

  def test_waking_up_late_from_the_wait_is_the_commas_too(self):
    d = Drive(self)
    for _ in range(90):
      d.frame()
    d.own, d.link.overslept = 0.040, 0.002   # 1.1 ms left to wait, and asleep for 2 more
    for _ in range(3):
      d.frame(late=True)
    self.assertEqual((d.s._retired.why, d.s._retired.rule), (joining.COSTLY, 'the frame less its wait 46.9 ms, past 46 ms 3 frames in a row'))

  def test_and_one_frame_in_ten_is_enough(self):
    d = Drive(self)
    frames = 0
    while d.s._big is not None or not frames:
      d.own = 0.0415 if frames % 10 == 9 else 0.0352
      self.assertFalse(d.frame())
      frames += 1
    self.assertEqual(d.s._retired.why, joining.COSTLY)
    self.assertIn('p95', d.s._retired.rule)


# -- what the phone is told ---------------------------------------------------------------------------------------------------------------------------

def app_logs(said):
  """The line of it in the phone's log (JetlinkServer's Session.onLeave): the four reasons it knows in its own words, any other as it came."""
  known = {'behind': 'modeld fell behind the large model', 'lost': 'the comma lost the link', 'stopped': 'modeld stopped',
           'provisioned': 'the provisioning run finished'}
  return f"modeld is leaving: {known.get(said['reason'], said['reason'])}"


class TestWhatThePhoneIsTold(unittest.TestCase):
  def told(self, rig, gone, link):
    """What the join thread says of it over its own link, all of it."""
    rig.s._close_retired(gone)
    self.assertEqual(len(link.told), 1)
    return link.told[0]

  def test_whose_fault_it_was_and_whether_it_drove(self):
    cases = (('behind', 'late', 'late answers while {} (fell behind)'),
             ('end', 'failed', 'failed frame while {} (RuntimeError: the large model failed in end)'),
             ('nan', 'not_finite', 'answer not finite while {} (NotFinite: the output has a NaN in it)'))
    for drives in (False, True):
      for how, cause, words in cases:
        with self.subTest(how=how, drives=drives):
          rig = Rig(self)
          rig.driving(1) if drives else rig.frame()
          link = rig.big.client
          said = self.told(rig, rig.fail(how), link)
          self.assertFalse(rig.big.closed, 'a live link is kept for the next try')
          role = 'driving' if drives else 'not driving'
          self.assertEqual(app_logs(said), 'modeld is leaving: ' + words.format(role))
          self.assertEqual((said['cause'], said['driving']), (cause, drives))
          self.assertNotIn('ago_s', said)
          self.assertEqual((said['drops'], said['lags']), (int(drives and how == 'end'), int(drives and how != 'end')))

  def test_dropped_camera_frames_are_the_commas(self):
    for drives in (False, True):
      rig = Rig(self)
      rig.driving(1) if drives else rig.frame()
      link, rig.s.frame_drop_ratio = rig.big.client, 0.012
      rig.frame()
      said = self.told(rig, rig.s._retired, link)
      self.assertEqual(app_logs(said), f"modeld is leaving: car cost while {'' if drives else 'not '}driving (modeld dropped camera frames, 1.20 %)")
      self.assertEqual((said['cause'], rig.s._lags, rig.s._drops), ('cost', int(drives), 0), 'a lag, as before, and never the cable\'s')

  def test_so_is_a_frame_that_took_too_long(self):
    d = Drive(self, own=0.0415)
    for _ in range(6):
      d.frame()
    said = self.told(d, d.s._retired, d.link)
    self.assertEqual(app_logs(said), 'modeld is leaving: car cost while not driving (the frame less its wait 46.9 ms, past 46 ms 3 frames in a row)')
    self.assertEqual((said['cause'], said['frames'], said['held']), ('cost', 6, 0))   # with what the comma measured, as before

  def test_and_by_which_of_its_budgets_or_both(self):
    link, frame = 'its link work 13.0 ms, past 10 ms 3 frames in a row', 'the frame less its wait 48.7 ms, past 46 ms 3 frames in a row'
    for own, rule in ((0.030, link), (0.0352, f'{link} and {frame}')):
      d = Drive(self, own=own, warping=0.012)
      for _ in range(6):
        d.frame()
      self.assertEqual((d.s._retired.why, d.s._retired.rule), (joining.COSTLY, rule))

  def test_and_late_answers_by_the_rule_that_ended_it(self):
    d = Drive(self)
    for i in range(40):
      d.frame(late=i >= 30)
    said = self.told(d, d.s._retired, d.link)
    self.assertEqual(app_logs(said), 'modeld is leaving: late answers while not driving (held 10 frames in a row)')
    self.assertEqual((said['cause'], said['rule'], said['held']), ('late', 'held 10 frames in a row', 10))

  def test_a_load_that_failed_is_said(self):
    rig, client = Rig(self), Link()
    rig.s._joined = (client, 'spec')
    with mock.patch.object(rig.s, '_build', side_effect=RuntimeError('no prepared warp')):
      rig.frame()
    self.assertEqual(app_logs(self.told(rig, rig.s._retired, client)), 'modeld is leaving: failed load while not driving (RuntimeError: no prepared warp)')

  def test_a_lost_link_is_said_over_the_next_one_once(self):
    for drives in (False, True):
      rig = Rig(self)
      rig.driving(1) if drives else rig.frame()
      link = rig.big.client
      rig.s._close_retired(rig.fail('end', dead=True))
      self.assertEqual(link.told, [])
      self.assertTrue(rig.big.closed, 'a dead link is closed, as before')
      rig.clock.advance(87)
      dead, new, later = Link(dead=True), Link(), Link()
      for client in (dead, new, later):
        self.assertTrue(rig.s._say_lost(client), 'none of them died of it')
      self.assertEqual((dead.told, later.told, len(new.told)), ([], [], 1), 'kept until a link takes it, and no longer')
      said, role = new.told[0], 'driving' if drives else 'not driving'
      self.assertEqual(app_logs(said), f'modeld is leaving: lost link while {role}, 87 s ago (RuntimeError: the large model failed in end)')
      self.assertEqual((said['cause'], said['driving'], said['ago_s'], said['drops']), ('lost', drives, 87.0, int(drives)))

  def test_a_goodbye_that_goes_wrong_does_not_end_the_join_thread(self):
    def broken():
      raise ValueError('nothing measured')

    # what was measured cannot be read, and has one of the goodbye's own names; over a live link, and a dead one, said over the next
    for what, trips in (('it raises', broken), ('a name twice', lambda: {'cause': 1})):
      for dead in (False, True):
        with self.subTest(what, dead=dead):
          rig, first, second, third = Joined(self), Link(), Link(), Link()
          rig.find(first)
          rig.big.trips = SimpleNamespace(summary=trips)
          rig.fail('end', dead)
          rig.find(second)
          self.assertEqual((first.told, second.told), ([], []))
          self.assertEqual(rig.bigs[0].closed, dead, 'the link is kept, or closed, all the same')
          self.assertEqual(sum('could not say why the link is left' in line for line in rig.log.said()), 1)
          rig.fail('end')                         # and the next one is said as ever, of itself
          rig.find(third)
          self.assertEqual([said['cause'] for said in second.told], ['failed'])

  def test_nor_does_a_reason_without_words(self):
    rig, first, second = Joined(self), Link(), Link()
    rig.find(first)
    rig.s._let_go('something new', 'a rule')
    rig.find(second)
    self.assertEqual([said['reason'] for said in first.told], ['something new while not driving (a rule)'])

  def test_a_link_that_dies_of_the_goodbye_is_closed_and_the_next_one_told(self):
    rig, first, second = Joined(self), Link(dies=True), Link()
    rig.find(first)
    rig.fail('behind')
    rig.wait(lambda: rig.bigs[0].closed)
    rig.clock.advance(3)
    rig.find(second)
    said, = second.told
    self.assertEqual(app_logs(said), 'modeld is leaving: late answers while not driving, 3 s ago (fell behind)')
    self.assertEqual((said['cause'], said['driving']), ('late', False))

  def test_a_new_link_that_dies_of_it_is_never_handed_over(self):
    rig, first, second, third = Joined(self), Link(), Link(dies=True), Link()
    rig.find(first)
    rig.fail('end', dead=True)
    rig.find(second, third)
    self.assertEqual((rig.tried, [big.client for big in rig.bigs]), ([first, second, third], [first, third]), 'a frame found it dead')
    self.assertEqual((second.closed, len(third.told), third.told[0]['cause']), (True, 1, 'lost'))

  def test_the_comma_says_which_it_was_too(self):
    rig = Rig(self)
    for why, words in ((joining.BEHIND, 'fell behind, reconnecting'), (joining.DROPPED, 'dropped camera frames, reconnecting')):
      rig.s._note_link_loss(why)
      self.assertEqual(rig.s._progress.report.call_args.args[2], words)

  def test_every_way_out_has_words_the_app_logs_as_they_are(self):
    whys = {joining.LOST, joining.BEHIND, joining.DROPPED, joining.COSTLY, joining.BAD_OUTPUT, joining.NOT_UP}
    self.assertEqual((set(joining.LEAVING), set(joining.RECONNECTING)), (whys, whys))
    causes = {}
    for why in whys:
      for up in (True, False):
        said = joining.leaving(joining.Retired(None, why, 'x' * 1000, True), up)
        self.assertNotIn(said['reason'], P.LEAVE_REASONS)
        self.assertLess(len(said['reason']), 260)
        causes[why, up] = said['cause']
    self.assertEqual({why for (why, _), cause in causes.items() if cause == 'cost'}, {joining.DROPPED, joining.COSTLY})
    self.assertEqual({key for key, cause in causes.items() if cause == 'late'}, {(joining.BEHIND, True), (joining.BEHIND, False)})
    self.assertEqual({key for key, cause in causes.items() if cause == 'lost'}, {(joining.LOST, False)})
    # the app's own list is pinned to this one: a new word there needs a new app
    self.assertEqual(P.LEAVE_REASONS, ('behind', 'lost', 'stopped', 'provisioned'))
    # and one added later without words is said all the same, whatever its rule is made of
    self.assertEqual(joining.leaving(joining.Retired(None, 'something new', 21), True)['reason'], 'something new while not driving (21)')


# -- the switch ----------------------------------------------------------------------------------------------------------------------------------------

def off(make, *args, **kw):
  """What `make` makes, its joining model with the fallback gate off."""
  with mock.patch.object(joining, 'JoiningModelState', functools.partial(joining.JoiningModelState, fallback_gate=False)):
    return make(*args, **kw)


class TestTheSwitch(unittest.TestCase):
  def test_on_unless_the_file_is_there(self):
    self.assertEqual(jetlink_adapter.FALLBACK_GATE_OFF, '/data/jetlink_fallback_gate_off')
    at = Path(tempfile.mkdtemp()) / 'jetlink_fallback_gate_off'
    with mock.patch.object(jetlink_adapter, 'FALLBACK_GATE_OFF', str(at)):
      self.assertIs(Adapter().fallback_gate(), True)
      at.touch()
      self.assertIs(Adapter().fallback_gate(), False)
      at.write_text('0\n')
      self.assertIs(Adapter().fallback_gate(), False, 'that it is there counts, not what is in it')
      with mock.patch('os.stat', side_effect=PermissionError('no')):
        self.assertIs(Adapter().fallback_gate(), True, 'a file that cannot be asked for')
      at.unlink()
      self.assertIs(Adapter().fallback_gate(), True)

  def test_jetlink_asks_once_any_doubt_is_on_and_the_log_says_which(self):
    def broken():
      raise RuntimeError('adapter broke')

    for says, on, doubt in ((lambda: True, True, []), (lambda: False, False, []), (lambda: None, True, ['answered None']), (lambda: 0, True, ['answered 0']),
                            (broken, True, ['failed'])):
      with self.subTest(on=on, doubt=doubt):
        log, op = shadow.Log(), SimpleNamespace(fallback_gate=mock.Mock(side_effect=says))
        self.assertIs(joining.fallback_gate(op, log), on)
        self.assertEqual(op.fallback_gate.call_count, 1)
        *said, last = log.said()
        self.assertEqual(last, 'jetlink: the fallback gate is ' + ('on' if on else 'off, as before 2026-12-31'))
        self.assertEqual([any(words in line for line in said) for words in doubt], [True] * len(said))
    self.assertIs(joining.fallback_gate(object(), shadow.Log()), True, 'a fork without the member')
    self.assertIn('fallback_gate', interface.optional(interface.ModelSide))
    self.assertEqual(interface.conformance(Adapter(), interface.Openpilot), [])

  def test_from_the_file_to_the_model_modeld_gets(self):
    self.assertIs(inspect.signature(joining.JoiningModelState).parameters['fallback_gate'].default, True)
    at = Path(tempfile.mkdtemp()) / 'jetlink_fallback_gate_off'
    for on in (True, False):
      parts = SimpleNamespace(op=Adapter(), log=shadow.Log(), marks=None, progress=None, models=SimpleNamespace(name_for=None))
      with mock.patch.object(jetlink_adapter, 'FALLBACK_GATE_OFF', str(at)), mock.patch.object(Adapter, 'model_face', lambda op: None), \
           mock.patch.object(joining, 'JoiningModelState') as made:
        joining.join(parts, 1928, 1208, None)     # what modeld's attach() returns
      self.assertEqual([made.call_args.kwargs[name] for name in ('fallback_gate', 'warm_handback')], [on, True])
      self.assertIn('jetlink: the fallback gate is ' + ('on' if on else 'off, as before 2026-12-31'), parts.log.said())
      at.touch()

  def test_off_it_is_25_s_then_60_without_a_late_answer(self):
    rig = off(Rig, self)
    for frames in (100, 500, 1200, 1200):
      self.assertEqual(rig.until_it_drives(1300), frames)
      rig.fail('behind')
      rig.offer()
    # one late answer 10 s into the 25: on, it drives after them; off, 25 s after that one
    for make, more in ((Rig, 0), (functools.partial(off, Rig), 202)):
      rig = make(self)
      rig.hand_back()
      rig.frame()
      rig.late(200, frames=WINDOW - 1)
      self.assertEqual(rig.until_it_drives(1300), more)

  def test_off_late_answers_wait_for_a_minute_too(self):
    self.assertEqual(TestTheRetry.waits(self, off(Rig, self), 10), [1, 1, 1, 5, 10, 20, 40, 60, 60, 60])
    # after hand-backs it hardly waited: the 60 s beside the small model before most of them are a join that held
    rig, got = off(Rig, self), []
    for _ in range(7):
      self.assertIsNotNone(rig.until_it_drives(1300))
      rig.fail('behind')
      got.append(round(rig.s._rejoin_at - rig.clock() + DT))
      rig.offer()
    self.assertEqual(got, [1] * 7)
    # but for one with a streak behind it, as ready links that die leave
    for make, wait in ((Rig, 10), (functools.partial(off, Rig), 40)):
      rig = make(self)
      self.assertIsNotNone(rig.until_it_drives())
      rig.s._failures = 6
      self.assertTrue(rig.fail('behind').drove)
      self.assertEqual(round(rig.s._rejoin_at - rig.clock() + DT), wait)

  def test_off_late_answers_are_in_the_commas_cost(self):
    for make, why in ((Drive, None), (functools.partial(off, Drive), joining.COSTLY)):
      d = make(self)
      for i in range(200):
        d.link.overslept = 0.0015
        d.frame(late=i > 20 and i % 16 == 5)   # 6 in 100, as test_late_answers_are_not_the_commas_cost has them
        if d.s._big is None:
          break
      self.assertEqual(getattr(d.s._retired, 'why', None), why)
    self.assertRegex(d.s._retired.rule, r'^the frame with its wait p95 4[67]\.\d ms over \d+ frames, past 46 ms$')
    said = ' '.join(d.log.said())
    self.assertIn('in shadow, not driving', said)
    self.assertNotIn('less its wait', said, 'the log calls it what it is')


# -- route 20c ----------------------------------------------------------------------------------------------------------------------------------------
# Its 32,899 frames with the phone running, 1,017 answered late: the frames in time before each late run, x how many were late if more than one
# (wsSTOP/drive-2026-12-30/phone-jetlink, from the car's once-a-second counts and the phone log's totals)
FRAMES = 32899
RUNS = """
0x4 293 230 135 602 168 91 18 333 49 487 2 11 24 36 139 327 22x2 1 1x2 1 1 2x5 1x7 1x2 1x6 8x2 13x2 58 84 22 4 3 11 18x2 1 8 5x2 12x2 182 3x2 18 4 240
13 2 12 4x2 14 5 121 64 4 6 2 9x3 12 1 12x2 1 3 12 1 9 7 5 76 28 30 36 1 3x2 3 3 2 1 6x2 2 5 9 124 55x3 2 22 74 38 36 18 12 17 119 53 20 202 31 144
79x2 3x4 1 10x3 277 8 25x2 14 125 34 10x2 7 22x2 99 78 7x3 13x2 1x2 2 7x3 137x3 2 15x4 2x2 2 3 5 1 6x2 1x2 1 3 4x2 153 1x2 1x2 3 6 1 14 15 88 26 52
33x3 8x2 2 3x2 48 20 39 3 4 5x4 5x4 3 10 4 5x3 164x2 17 40x2 15 2 153 4 2x2 1 3x6 2 3 53 2 23x2 494 19 2 7 6x2 1x4 1 2x3 2 4x7 372 170 24 7 2 24x2 2x2
2x2 4 1 1x3 1x2 2x2 2x3 260 74 194 19 10 3x2 10 2x2 4 1 3 7 1 2x4 8x2 2x3 133 356 49 4 2 2 8x5 610 1 19 2x3 14 1 16 2 2 14 159x5 2x2 3x2 1 6x6 1x3 1x2
169 7x2 3x2 1 1 4 14x3 9 4x3 42 380 32x3 1 1x2 1x3 1 1x10 121 379 74 79 4 39 104 49 39 4 29 13x2 223 164 54 14 39 309 10 28 7 12 111 734 33 11 2 3x2 2
1x2 2 4 2x2 2x3 516 77 214 10x2 11 203 41 45 9 21 3x2 317 26 32 24 459 34x2 3 3 19 15x3 116 9 254 74 364 14 9 17 24 10 8 15 15 36 62 4 24 49 9 13 15 3
2x2 26 230 56 110 99 152 9 6 21 10 3 9 92 39 50 5 9x2 14x3 138 494 73 18 8 1 10 11 25 3 3 87 22 7 14 4 60x2 75 13 225 40 264 49 33 12x2 1 5 2 5 5 6 4
1x2 15 3 1 46 9 59 18 10 17x2 2x2 4x2 244 147 359 1x2 4x2 3x2 3 3 5 1x2 1 2x3 13 9 19 181 16 23 19 1 1x4 8x2 7x2 2 3 171 20 3 6x3 6 2x3 3 13x2 22x2 6
35 151 5 15x3 2 14 4 20 9 29 160 18x2 223x2 16x4 19 8 38 5 2 26 74 3 30 57x2 11 30 2 9 2 4x4 158 22 2 193 19 3 10 4x2 11 1x2 2 210x4 118 1x3 6 19x7 81
146 3x2 1 1x2 4 2x3 2x4 2x2 1x5 62x3 1 3 12x2 128 4 14 14 2 3x2 4 8x2 720x2 3 11 2x3 261 29 298 60 30x2 2 19 5x2 26 478 276 1 30x2 16 4 11 7 9x2 699
185 26 11 4 74 104 47x2 8 86 23 60 88 2 16 4 25x3 189x2 14x3 10 9 1x4 17x2 59 91 73 9 6 22x2 32 9 74 51 41 3x2 18 10 11x2 10 1x2 141 5x2 2x2 13x3 2 12
10x2 179x2 6 6 44 152 9x2 3 4 4 5 15 5x2 13 3 2 2 25 6x4 1x2 188 10x3 37x2 182 25x2 23x2 10 1 168 10 32 22x2 4 10x2 16 6x2 193x2 10 9 6 15 1 19 217 1
12 9x5 15x3 2 11x3 3 10x4 7 80 10x3 1x3 3x2 7 1x2 14x2 3x4 5 45 81 23x2 37x2 11x2 5 3x4 17x2 5 3 174 34x2 18 5 196x2 1 34 40x2 148 10 10 19 26 19 9
129 87x2 27x2 3 1x2 13 6x2 4x2 135 2 5 2 19 2x4 6x3 4 1 6x3 6x4 95 5 1x10 316x2 1 1x3 3 2x2 2x10
"""


class TestRoute20c(unittest.TestCase):
  def drive(self, make):
    """All of them through it. The phone's share of the time, its fall-backs and how many an hour, why it was let go (and whether it drove), the waits."""
    late = []
    for run in RUNS.split():
      gap, _, n = run.partition('x')
      late += [False] * int(gap) + [True] * int(n or 1)
    late += [False] * (FRAMES - len(late))
    self.assertEqual((len(late), sum(late)), (FRAMES, 1017))

    d, waits, why, was, falls, drove, wall = make(self), [], Counter(), False, 0, 0, 0.0
    lates = 0
    for one in late:
      if d.s._big is None and d.s._joined is None:   # let go: none of the recording passes until the next try
        gone = d.s._retired
        why[joining.LEAVING[gone.why][0], gone.drove] += 1
        waits.append(d.s._rejoin_at - d.clock())
        wall += max(waits[-1], 0.0)
        d.clock.t = max(d.clock.t, d.s._rejoin_at)
        d.offer()
      lates += one
      d.link.overslept = 0.0015 if lates % 5 < 2 else 0.0005   # two in five of its late frames went past 46 ms (42 %)
      drives = d.frame(late=one)
      falls += was and not drives
      drove, wall, was = drove + drives, wall + DT, drives
    share, per_hour = drove * DT / wall, 3600 * falls / wall
    print(f'\n  20c: the phone drives {100 * share:.0f} % of {wall / 60:.1f} min and falls back {falls} times, {per_hour:.0f} an hour;',
          f'let go {dict(why)}', end='')
    return share, falls, per_hour, why, waits

  def test_its_late_answers(self):
    share, falls, per_hour, why, waits = self.drive(Drive)
    self.assertGreater(share, 0.65)
    self.assertLess(per_hour, 30)
    self.assertEqual({cause for cause, _ in why}, {'late'}, 'its lateness is not the comma\'s cost')
    self.assertEqual(why['late', True], falls)
    self.assertLess(why['late', False], 25)
    self.assertLessEqual(max(waits), joining.REJOIN_DELAY_UP)

  def test_and_with_the_gate_off_the_drive_as_it_was(self):
    # the car: 5 %, two fall-backs, 49 let-gos of which 31 for the comma's cost, waits to a minute
    share, falls, _, why, waits = self.drive(functools.partial(off, Drive))
    self.assertLess(share, 0.10)
    self.assertEqual((falls, why['late', True]), (2, 2))
    self.assertGreater(why['cost', False], 20)
    self.assertGreater(max(waits), 59)


if __name__ == '__main__':
  unittest.main()

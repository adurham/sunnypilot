"""
Lane G1 (2026-12-04, route 000001c9 mark #3): no automatic launch from a held stop while a turn blinker is on.

c9 seg 9: held stop from 9:35.08 (FCA11 level 40, no lead). 9:36.91 LEFT blinker on -> turn desire -> the e2e model planned
"go"; its go run was sustained, so the shipped 10-frame debounce released the stop at 9:38.22 and the car launched until the
owner braked at 9:39.56. The fix (fork/standstill_launch.py StandstillBlinkerHold) is the shipped class, unchanged, followed
by an output filter that keeps such a stop held until gas / resume / blinker off. The "Turning Left" alert had also displaced the
"stop complete - hold brake pedal" banner (equal LOW priority, later start wins): the turn alerts are LOWER now and the hold
banner says "Blinker on: press gas to go".

Follow-up 2 (sign-off 8): SF2 - the go-ahead survives the planner reset that its own gas press causes and lasts until the car
has left / the blinker goes off / the driver brakes (a light tap that did not move the car was undone by the next stop frame,
probe P1b). The SF2 regression tests below fail on 5d8b8c3 by assertion and pass here.

2026-12-29 (row 225): the class is what LongitudinalPlannerSP builds as upstream's StopHold; the off switch /data/blinker_hold_off is
retired, so the tests that switched the guard off with it now pin that the file changes nothing.

FAIL-BEFORE: on B4 (50e1626246) this file does not import (no StandstillBlinkerHold); with the import removed, the planner
test publishes the go on the 10th frame and the alert test shows "Turning Left".
"""
import os
import random
import unittest
from unittest import mock

from openpilot.sunnypilot.fork.standstill_launch import (StandstillLaunchDebounce, StandstillBlinkerHold, LAUNCH_CONFIRM_FRAMES,
                                                          ROLLIN_V_MPS)

CONSENT_LEAVE_FRAMES = 10  # = standstill_launch.CONSENT_LEAVE_FRAMES (a literal, so this file still runs against 5d8b8c3)


def mk():
  return StandstillBlinkerHold()


def step(d, stop, a, standstill, active=True, v=None, travel=None, **driver):
  """One plan frame: the stop to publish and the ask that goes with it. ``driver`` (blinker / driver_go / gas / brake) is the guard's
  only: the class under it takes no driver input."""
  return d.update(stop, standstill, active, v, travel, **(driver if isinstance(d, StandstillBlinkerHold) else {})), d.ask(a)


def held(d, frames=20):
  for _ in range(frames):
    assert step(d, True, -0.4, True, True, 0.0, 0.0) == (True, -0.4)


def go(d, n, a=0.3, blinker=True, driver_go=False, standstill=True, v=0.0, travel=30.0):
  return [step(d, False, a, standstill, True, v, travel, blinker=blinker, driver_go=driver_go) for _ in range(n)]


def random_frames(rng, n):
  """Stateful random planner inputs: stops, holds, go runs, creeps, roll-ins, resets, flickers."""
  st = True
  for _ in range(n):
    if rng.random() < 0.05:
      st = not st
    v = 0.0 if st else rng.choice([0.03, 0.08, 0.15, 0.25, 0.29, 0.31, 0.6, 3.0, None])
    yield (rng.random() < (0.55 if rng.random() < 0.5 else 0.15), rng.uniform(-2.0, 1.5), st, rng.random() < 0.98, v,
           rng.choice([0.0, 3.0, 19.9, 20.0, 45.0, None, float("nan")]))


class TestBlinkerHoldClass(unittest.TestCase):
  def test_c9_mark3_sustained_go_with_blinker_is_never_released(self):
    # c9: model go 9:37.76 -> owner brake 9:39.56 = 36 plan frames, every one a go; B4 released on the 10th
    d = mk()
    held(d)
    outs = go(d, 36)
    self.assertTrue(all(s for s, _ in outs))
    self.assertTrue(all(a <= 0. for _, a in outs))
    self.assertTrue(d.blinker_holding)

  def test_same_sequence_without_blinker_keeps_the_shipped_ten_frame_release(self):
    d = mk()
    held(d)
    outs = go(d, 12, blinker=False)
    self.assertEqual([s for s, _ in outs], [True] * (LAUNCH_CONFIRM_FRAMES - 1) + [False] * 3)

  def test_blinker_off_releases_on_that_frame_once_the_go_was_sustained(self):
    d = mk()
    held(d)
    go(d, 25)
    self.assertEqual(step(d, False, 0.3, True, True, 0.0, 30.0, blinker=False), (False, 0.3))

  def test_blinker_off_before_the_go_is_sustained_keeps_the_ten_frame_rule(self):
    d = mk()
    held(d)
    go(d, 4)
    outs = go(d, 8, blinker=False)
    self.assertEqual([s for s, _ in outs], [True] * (LAUNCH_CONFIRM_FRAMES - 5) + [False] * 3)

  def test_gas_press_releases_on_that_frame(self):
    d = mk()
    held(d)
    go(d, 15)
    self.assertEqual(step(d, False, 0.3, True, True, 0.0, 30.0, blinker=True, driver_go=True), (False, 0.3))

  def test_gas_press_reset_path_passes_through(self):
    # on the car a gas press also turns long control off -> planner reset -> active False: pass-through
    d = mk()
    held(d)
    go(d, 15)
    self.assertEqual(step(d, False, 0.3, True, False, 0.0, 30.0, blinker=True), (False, 0.3))
    self.assertFalse(d.held)
    self.assertFalse(d.stop_held)

  def test_one_frame_resume_press_is_consent_for_the_rest_of_this_hold(self):
    d = mk()
    held(d)
    go(d, 3)
    step(d, True, -0.1, True, True, 0.0, 0.0, blinker=True, driver_go=True)   # RES pressed while the plan says stop
    outs = go(d, 12)                                                            # consent: the plain ten-frame rule
    self.assertEqual([s for s, _ in outs], [True] * (LAUNCH_CONFIRM_FRAMES - 1) + [False] * 3)

  def test_consent_does_not_carry_into_the_next_hold(self):
    d = mk()
    held(d)
    go(d, 12, driver_go=True)          # released by consent, car leaves
    go(d, CONSENT_LEAVE_FRAMES, standstill=False, v=2.0)  # ... and has left (moving >= 0.30 m/s for 0.5 s)
    held(d)                            # next stop
    self.assertTrue(all(s for s, _ in go(d, 30)))

  def test_lead_departure_with_blinker_does_not_release(self):
    # the lead pulls away: ask +0.8, no stop candidate - still held while the blinker is on (a gas tap is the price)
    d = mk()
    held(d)
    self.assertTrue(all(s and a <= 0. for s, a in go(d, 60, a=0.8, travel=40.0)))

  def test_without_the_guard_the_same_go_is_released(self):
    d = StandstillLaunchDebounce()                                              # the control: the class under the guard
    held(d)
    outs = go(d, 12)
    self.assertEqual([s for s, _ in outs], [True] * (LAUNCH_CONFIRM_FRAMES - 1) + [False] * 3)

  def test_upstreams_own_call_never_guards(self):
    # upstream's setter hands over the stop alone: no standstill, no blinker, so upstream's 0.1 s rule and nothing of the guard's
    d = mk()
    held(d)
    go(d, 12)
    self.assertTrue(d.blinker_holding)
    self.assertEqual([(d.update(False), d.ask(0.3)) for _ in range(3)], [(True, 0.3), (False, 0.3), (False, 0.3)])
    self.assertFalse(d.blinker_holding)

  def test_creep_under_the_hold_stays_held_and_a_moving_car_is_released(self):
    d = mk()
    held(d)
    go(d, 12)
    self.assertTrue(go(d, 5, standstill=False, v=0.08)[-1][0])                 # creep with standstill off: still held
    self.assertFalse(go(d, 1, standstill=False, v=ROLLIN_V_MPS + 0.05)[0][0])  # > 0.30 m/s: not a hold any more

  def test_a_stop_frame_during_the_creep_keeps_the_blinker_hold(self):
    d = mk()
    held(d)
    go(d, 12)
    go(d, 2, standstill=False, v=0.08)
    self.assertEqual(step(d, True, -0.2, False, True, 0.08, 0.0, blinker=True), (True, -0.2))
    self.assertTrue(all(s for s, _ in go(d, 10, standstill=False, v=0.08)))

  def test_blinker_off_after_a_creep_falls_back_to_the_shipped_roll_in_debounce(self):
    # the 79-frame case of the first build: creep under the hold, blinker off, a stop frame, a go -> wherever the shipped
    # class holds (its roll-in rule) the guard publishes exactly that, never an earlier go
    d, ref = mk(), StandstillLaunchDebounce()
    seq = ([(True, -0.4, True, 0.0, True)] * 20 + [(False, 0.3, True, 0.0, True)] * 12 +
           [(False, 0.3, False, 0.15, True)] * 2 + [(True, -0.5, False, 0.08, False)] + [(False, 0.3, False, 0.08, False)] * 20)
    n_ref_hold = 0
    for ss, a, st, v, blk in seq:
      ob = step(ref, ss, a, st, True, v, 0.0)
      og = step(d, ss, a, st, True, v, 0.0, blinker=blk)
      if ob[0]:
        n_ref_hold += 1
        self.assertEqual(og, ob)
    self.assertGreater(n_ref_hold, 20)

  def test_blinker_does_not_arm_in_the_roll_in(self):
    # before carState.standstill the roll-in rule decides, with or without a blinker
    seq = [(True, -0.5, False, 0.2)] * 5 + [(False, 0.3, False, 0.15)] * 20
    a, b = mk(), mk()
    oa = [step(a, s, x, st, True, v, 30.0, blinker=True) for s, x, st, v in seq]
    ob = [step(b, s, x, st, True, v, 30.0, blinker=False) for s, x, st, v in seq]
    self.assertEqual(oa, ob)

  def test_without_a_blinker_it_is_the_shipped_class_fuzz(self):
    rng = random.Random(1204)
    fields = ("held", "go_frames", "holding", "held_rollin", "run_rollin", "intent_frames")
    for _ in range(200):
      ref, g = StandstillLaunchDebounce(), mk()
      for ss, a, st, act, v, tr in random_frames(rng, 300):
        gas, brake = rng.random() < 0.05, rng.random() < 0.03
        self.assertEqual(step(g, ss, a, st, act, v, tr, blinker=False, driver_go=rng.random() < 0.05, gas=gas, brake=brake),
                         step(ref, ss, a, st, act, v, tr))
        self.assertEqual([getattr(g, f) for f in fields], [getattr(ref, f) for f in fields])

  def test_strict_superset_of_the_shipped_hold_fuzz(self):
    """REGRESSION: on every frame of any input history, where the shipped class publishes a hold / stop the guard
    publishes exactly the same, and where they differ the guard publishes a hold and the shipped class a go."""
    rng = random.Random(4)
    extra = 0
    for _ in range(200):
      ref, g = StandstillLaunchDebounce(), mk()
      for ss, a, st, act, v, tr in random_frames(rng, 300):
        gas = rng.random() < 0.04
        brake = rng.random() < 0.02
        ob = step(ref, ss, a, st, act, v, tr)
        og = step(g, ss, a, st, act, v, tr, blinker=rng.random() < 0.8, driver_go=gas or rng.random() < 0.01, gas=gas, brake=brake)
        if ob[0]:
          self.assertEqual(og, ob)
        elif og != ob:
          self.assertEqual(og, (True, min(a, 0.)))
          extra += 1
    self.assertGreater(extra, 0)

  def test_the_retired_kill_file_does_not_turn_the_guard_off(self):
    with KillFile() as kf:
      d = mk()
      held(d)
      self.assertTrue(all(s for s, _ in go(d, 40)))
    self.assertEqual(kf.asked, [])

  def test_the_guard_reads_no_file_at_all(self):
    with mock.patch("os.stat", side_effect=AssertionError), mock.patch("os.path.exists", side_effect=AssertionError):
      d = mk()
      held(d)
      outs = go(d, 40)
      outs += go(d, 1, blinker=False)
    self.assertEqual([s for s, _ in outs], [True] * 40 + [False])


class KillFile:
  """/data/blinker_hold_off as if it were there, for os.stat and os.path.exists; ``asked`` collects every question about it."""

  def __enter__(self):
    self.asked = []
    stat, exists = os.stat, os.path.exists

    def fake_stat(p, *a, **k):
      if str(p) == "/data/blinker_hold_off":
        self.asked.append("stat")
        return stat("/")
      return stat(p, *a, **k)

    def fake_exists(p):
      if str(p) == "/data/blinker_hold_off":
        self.asked.append("exists")
        return True
      return exists(p)
    self._p = [mock.patch("os.stat", fake_stat), mock.patch("os.path.exists", fake_exists)]
    for p in self._p:
      p.start()
    return self

  def __exit__(self, *_):
    for p in self._p:
      p.stop()


class Pair:
  """The shipped class and the guard on the same frames."""

  def __init__(self):
    self.ref = StandstillLaunchDebounce()
    self.g = mk()

  def step(self, ss, a, st=True, act=True, v=0.0, tr=30.0, blinker=True, driver_go=False, gas=False, brake=False):
    ob = step(self.ref, ss, a, st, act, v, tr)
    og = step(self.g, ss, a, st, act, v, tr, blinker=blinker, driver_go=driver_go, gas=gas, brake=brake)
    return og, ob

  def hold(self, n=20):
    return [self.step(True, -0.4, tr=0.0) for _ in range(n)]

  def go(self, n, **kw):
    return [self.step(False, 0.3, **kw) for _ in range(n)]


def light_tap(p, first_gas_frame_active=True):
  """A blinker hold the guard is holding (the shipped class released 20 frames ago), then a light gas tap: long override ->
  the planner resets for a few frames -> pedal up. The car never moves (sign-off 8 probe P1b)."""
  p.hold()
  holding = p.go(30)
  assert all(g[0] for g, _ in holding) and not all(b[0] for _, b in holding)
  if first_gas_frame_active:
    p.go(1, driver_go=True, gas=True)        # plannerd saw the gas before controlsd turned long off
  p.go(5, act=False, driver_go=True, gas=True)
  p.go(1, act=False)                         # pedal up, long still off for one more frame


class TestGoAheadSurvivesTheGasReset(unittest.TestCase):
  def test_p1b_light_tap_then_one_stop_frame_publishes_the_shipped_decision(self):
    """FAIL on 5d8b8c3: the reset wiped the go-ahead, the stop frame re-armed the hold, 41 of 41 frames held."""
    p = Pair()
    light_tap(p)
    post = [p.step(True, -0.1, tr=0.0)] + p.go(40)
    self.assertEqual([g for g, _ in post], [b for _, b in post])
    self.assertEqual([g[0] for g, _ in post], [True] * LAUNCH_CONFIRM_FRAMES + [False] * 31)

  def test_gas_seen_only_in_the_reset_frames_is_the_go_ahead(self):
    """FAIL on 5d8b8c3. The usual timing on the car: plannerd sees the gas only once long control is already off."""
    p = Pair()
    light_tap(p, first_gas_frame_active=False)
    post = [p.step(True, -0.1, tr=0.0)] + p.go(40)
    self.assertEqual([g for g, _ in post], [b for _, b in post])

  def test_a_short_lurch_keeps_the_go_ahead(self):
    """FAIL on 5d8b8c3. The tap moved the car for less than CONSENT_LEAVE_FRAMES: it has not left."""
    p = Pair()
    light_tap(p)
    p.go(CONSENT_LEAVE_FRAMES - 1, st=False, v=0.5)
    post = p.hold(3) + p.go(30)
    self.assertEqual([g for g, _ in post], [b for _, b in post])

  def test_go_ahead_ends_when_the_car_has_left(self):
    p = Pair()
    light_tap(p)
    p.go(CONSENT_LEAVE_FRAMES, st=False, v=1.0)    # drives off
    p.hold()                                         # next stop, blinker still on
    outs = p.go(30)
    self.assertTrue(all(g[0] for g, _ in outs))
    self.assertFalse(all(b[0] for _, b in outs))

  def test_brake_or_blinker_off_takes_the_go_ahead_back(self):
    for how in ("brake", "blinker_off"):
      p = Pair()
      light_tap(p)
      if how == "brake":
        p.go(3, act=False, brake=True)               # the driver brakes (long disengages)
      else:
        p.step(True, -0.1, tr=0.0, blinker=False)    # blinker off for a frame, then back on
      post = [p.step(True, -0.1, tr=0.0)] + p.go(40)
      self.assertTrue(all(g[0] for g, _ in post), how)
      self.assertFalse(all(b[0] for _, b in post), how)

  def test_gas_during_a_reset_that_did_not_begin_at_a_held_stop_is_not_a_go_ahead(self):
    p = Pair()
    p.go(5, act=False, gas=True, driver_go=True)     # long inactive, gas at a stop with the blinker on
    p.hold()
    outs = p.go(30)
    self.assertTrue(all(g[0] for g, _ in outs))

  def test_a_resume_press_while_the_planner_is_reset_is_not_a_go_ahead(self):
    p = Pair()
    p.hold()
    p.go(30)                                         # guard holding
    p.go(3, act=False, brake=True)                   # brake: long off
    p.go(1, act=False, driver_go=True)               # RES to re-engage (long still off): not gas
    post = [p.step(True, -0.1, tr=0.0)] + p.go(30)
    self.assertTrue(all(g[0] for g, _ in post))

  def test_leave_constant_matches_the_module(self):
    from openpilot.sunnypilot.fork import standstill_launch as sl
    self.assertEqual(getattr(sl, "CONSENT_LEAVE_FRAMES", None), CONSENT_LEAVE_FRAMES)


class TestEveryStopIsGuarded(unittest.TestCase):
  def _stops(self, d, n=3):
    for _ in range(n):                                      # every blinker stop is guarded, from the first
      held(d)
      self.assertTrue(all(s for s, _ in go(d, 12)))
      self.assertFalse(go(d, 1, blinker=False)[0][0])       # blinker off: the shipped go is published, the stop ends
      go(d, CONSENT_LEAVE_FRAMES, standstill=False, v=3.0)  # drives away (long stays active: no planner reset)

  def test_one_stop_after_another(self):
    self._stops(mk())

  def test_a_kill_file_made_or_removed_between_stops_changes_nothing(self):
    d = mk()
    self._stops(d, 1)
    with KillFile() as kf:
      self._stops(d)
    self._stops(d)
    self.assertEqual(kf.asked, [])


class TestBlinkerHoldPlanner(unittest.TestCase):
  """The REAL LongitudinalPlanner.update (needs the compiled acados solver, like test_standstill_leadloss)."""

  def _run(self, frames_go, blinker=True, gas_at=None, blinker_off_at=None):
    from openpilot.sunnypilot.fork.tests import test_standstill_leadloss as LL
    p = LL.make_planner()
    outs = []
    with LL.mpc_as_logged():
      LL.held_stop(p)
      for i in range(frames_go):
        sm = LL.planner_sm(0., 0.15, should_stop=False, standstill=True)
        sm['carState'].leftBlinker = bool(blinker) and not (blinker_off_at is not None and i >= blinker_off_at)
        sm['carState'].gasPressed = gas_at is not None and i >= gas_at
        p.update(sm)
        outs.append((bool(p.output_should_stop), float(p.output_a_target)))
    return outs

  def test_c9_mark3_left_blinker_held_stop_is_not_released_by_the_planner(self):
    outs = self._run(36)
    self.assertEqual([s for s, _ in outs], [True] * len(outs))
    self.assertTrue(all(a <= 0. for _, a in outs))

  def test_no_blinker_still_releases_on_the_tenth_frame(self):
    outs = self._run(12, blinker=False)
    self.assertEqual([s for s, _ in outs], [True] * (LAUNCH_CONFIRM_FRAMES - 1) + [False] * 3)

  def test_gas_and_blinker_off_release(self):
    self.assertEqual([s for s, _ in self._run(14, gas_at=12)][11:], [True, False, False])
    self.assertEqual([s for s, _ in self._run(14, blinker_off_at=12)][11:], [True, False, False])


  def test_sf2_gas_tap_during_a_blinker_hold_is_not_undone_by_a_stop_frame(self):
    """FAIL on 5d8b8c3: the real planner re-holds the stop after a light gas tap (reset) and one stop frame."""
    from openpilot.sunnypilot.fork.tests import test_standstill_leadloss as LL
    p = LL.make_planner()

    def frame(stop, gas=False, long_off=False):
      sm = LL.planner_sm(0., -0.1 if stop else 0.15, should_stop=stop, standstill=True, long_off=long_off)
      sm['carState'].leftBlinker = True
      sm['carState'].gasPressed = gas
      p.update(sm)
      return bool(p.output_should_stop)
    with LL.mpc_as_logged():
      LL.held_stop(p)
      holding = [frame(False) for _ in range(30)]
      for _ in range(4):
        frame(False, gas=True, long_off=True)    # light tap: long override -> planner reset; the car does not move
      frame(False, long_off=True)                # pedal up, long still off for one more frame
      post = [frame(True)] + [frame(False) for _ in range(40)]
    self.assertTrue(all(holding))
    self.assertTrue(post[0])
    self.assertFalse(post[-1])                   # the shipped debounce releases it; it is not held again

  def test_a_brake_press_takes_the_go_ahead_back(self):
    """through the planner: RES gives the go-ahead at a held blinker stop; with the brake pressed after it the stop is held again"""
    from openpilot.sunnypilot.fork.tests import test_standstill_leadloss as LL
    from opendbc.car.structs import car

    def run(brake):
      p = LL.make_planner()

      def frame(stop, res=False, brake=False):
        sm = LL.planner_sm(0., -0.4 if stop else 0.15, should_stop=stop, standstill=True)
        sm['carState'].leftBlinker = True
        sm['carState'].brakePressed = brake
        if res:
          sm['carState'].buttonEvents = [car.CarState.ButtonEvent(pressed=True, type=car.CarState.ButtonEvent.Type.resumeCruise)]
        p.update(sm)
        return bool(p.output_should_stop)
      with LL.mpc_as_logged():
        LL.held_stop(p)
        frame(True, res=True)
        frame(True, brake=brake)
        return [frame(False) for _ in range(30)]
    self.assertFalse(run(brake=False)[-1])
    self.assertTrue(all(run(brake=True)))

  def test_a_planner_reset_ends_the_hold(self):
    """through the planner: longitudinal off for one frame in the middle of a hold, and the go after it is published at once"""
    from openpilot.sunnypilot.fork.tests import test_standstill_leadloss as LL

    def run(off_at):
      p, out = LL.make_planner(), []
      with LL.mpc_as_logged():
        LL.held_stop(p)
        for i in range(LAUNCH_CONFIRM_FRAMES - 1):
          p.update(LL.planner_sm(0., 0.15, should_stop=False, standstill=True, long_off=i == off_at))
          out.append(bool(p.output_should_stop))
          if i == off_at:
            self.assertFalse(p.stop_hold.held or p.stop_hold.holding or p.stop_hold.go_frames)
      return out
    self.assertEqual(run(off_at=None), [True] * (LAUNCH_CONFIRM_FRAMES - 1))
    self.assertEqual(run(off_at=3), [True] * 4 + [False] * (LAUNCH_CONFIRM_FRAMES - 5))   # the stop on frame 3 is the reset planner's own


class TestHoldBannerWins(unittest.TestCase):
  def _current(self, blinker_on_frame=100, frame=150, right=False):
    from opendbc.car.structs import car
    from openpilot.cereal import custom
    from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
    from openpilot.selfdrive.selfdrived.events import ET
    from openpilot.sunnypilot.selfdrive.selfdrived import events as ev
    am = AlertManager()
    for f in range(frame + 1):
      CS = car.CarState.new_message()
      CS.standstill = True
      CS.leftBlinker = f >= blinker_on_frame and not right
      CS.rightBlinker = f >= blinker_on_frame and right
      e = ev.EventsSP()
      e.add(custom.OnroadEventSP.EventName.fca11StopComplete)
      if f >= blinker_on_frame:
        e.add(custom.OnroadEventSP.EventName.laneTurnRight if right else custom.OnroadEventSP.EventName.laneTurnLeft)
      am.add_many(f, e.create_alerts([ET.WARNING], [None, CS, None, False, 0, None]))
      am.process_alerts(f, set())
    return am.current_alert.alert_text_1

  def test_turn_alert_does_not_displace_the_hold_banner(self):
    self.assertNotEqual(self._current(), "Turning Left")

  def test_hold_banner_says_how_to_go_with_the_blinker_on(self):
    self.assertEqual(self._current(), "Blinker on: press gas to go")
    self.assertEqual(self._current(right=True), "Blinker on: press gas to go")

  def test_hold_banner_text_is_unchanged_without_blinker_and_the_retired_kill_file_does_not_change_it(self):
    self.assertEqual(self._current(blinker_on_frame=10 ** 6), "stop complete - hold brake pedal")
    with KillFile() as kf:
      self.assertEqual(self._current(), "Blinker on: press gas to go")
    self.assertEqual(kf.asked, [])


if __name__ == "__main__":
  unittest.main()

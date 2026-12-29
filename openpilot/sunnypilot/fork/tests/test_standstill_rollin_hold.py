"""
Stop-creep lane (owner drive 000001c4, 2026-11-29): the standstill hold also arms in the ROLL-IN (published stop at v < 0.30 m/s
before carState.standstill comes on).

The sequences below are the LOGGED published plan frames (20 Hz, longitudinalPlan.shouldStop / aTarget with the car's vEgo and
carState.standstill), cut from out/test_frames.json of the lane (scripts/sc_make_test_frames.py): a model-flag flicker published as
shouldStop 1 -> 0 while the car was still rolling in at 0.10-0.18 m/s. Deployed behaviour (v_ego not passed = the shipped class):
every go frame is published, LongControl leaves `stopping`, the FCA11 level 7 -> 0 and the 0056 clamp disarms; the car rolled 0.24 m.

Every test drives the REAL StandstillLaunchDebounce; the planner wiring (v_ego / model travel handed in) is pinned by an AST test
because importing the planner needs the acados solver build. The class is upstream's StopHold with the fork's release rules (row 225):
``step`` below is one plan frame of it, the stop to publish and the ask that goes with it.
"""
import ast
import math
import os
import random
import unittest
from unittest import mock

from openpilot.sunnypilot.fork import standstill_launch as sl
from openpilot.sunnypilot.fork.standstill_launch import StandstillLaunchDebounce, finite_or_none
from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import RELEASE_DEBOUNCE_FRAMES, StopHold

# (published shouldStop, aTarget, vEgo, carState.standstill), 20 Hz. The first go frame is index 20 in each.
# drive 000001c4 t=270.643: a 10-frame go run at v 0.18 -> 0.09 m/s, standstill comes on mid-run (index 24); no lead
DRIVE_270_6 = [(0, -0.825, 1.007, 0), (0, -0.793, 0.968, 0), (0, -0.765, 0.916, 0), (0, -0.732, 0.867, 0), (0, -0.704, 0.835, 0),
               (0, -0.672, 0.785, 0), (0, -0.64, 0.741, 0), (0, -0.603, 0.693, 0), (0, -0.566, 0.65, 0), (0, -0.531, 0.616, 0),
               (0, -0.494, 0.564, 0), (0, -0.458, 0.518, 0), (0, -0.426, 0.48, 0), (0, -0.39, 0.433, 0), (0, -0.354, 0.383, 0),
               (0, -0.314, 0.343, 0), (0, -0.274, 0.314, 0), (0, -0.235, 0.268, 0), (1, -0.197, 0.235, 0), (1, -0.154, 0.205, 0),
               (0, -0.113, 0.181, 0), (0, -0.073, 0.163, 0), (0, -0.034, 0.138, 0), (0, -0.0, 0.114, 0), (0, 0.025, 0.092, 1),
               (0, 0.045, 0.078, 1), (0, 0.058, 0.067, 1), (0, 0.067, 0.064, 1), (0, 0.075, 0.056, 1), (0, 0.081, 0.053, 1),
               (1, 0.082, 0.051, 1), (1, 0.083, 0.049, 1), (1, 0.08, 0.045, 1), (1, 0.078, 0.041, 1), (1, 0.075, 0.037, 1),
               (1, 0.069, 0.033, 1), (1, 0.058, 0.032, 1), (1, 0.051, 0.032, 1), (1, 0.041, 0.033, 1), (1, 0.029, 0.034, 1)]
# drive 000001c4 t=932.621: a 3-frame go run at v 0.10 -> 0.07 m/s (standstill on from the first go frame); no lead
DRIVE_932_6 = [(0, -0.465, 0.593, 0), (0, -0.446, 0.559, 0), (0, -0.422, 0.524, 0), (0, -0.398, 0.498, 0), (0, -0.379, 0.469, 0),
               (0, -0.361, 0.437, 0), (0, -0.34, 0.404, 0), (0, -0.318, 0.376, 0), (0, -0.297, 0.361, 0), (0, -0.277, 0.338, 0),
               (0, -0.256, 0.319, 0), (0, -0.231, 0.297, 0), (1, -0.211, 0.271, 0), (1, -0.188, 0.254, 0), (1, -0.163, 0.226, 0),
               (1, -0.136, 0.214, 0), (1, -0.109, 0.186, 0), (1, -0.082, 0.17, 0), (1, -0.058, 0.151, 0), (1, -0.034, 0.127, 0),
               (0, -0.011, 0.103, 1), (0, 0.007, 0.086, 1), (0, 0.024, 0.07, 1), (1, 0.034, 0.065, 1), (1, 0.042, 0.058, 1),
               (1, 0.049, 0.053, 1), (1, 0.051, 0.051, 1), (1, 0.05, 0.048, 1)]
# 000001ba t=1232.2 (2026-11-24 drive, same planner family): an 11-frame go run, v 0.167 -> 0.05 m/s; no lead
DRIVE_1BA_1232 = [(0, -0.686, 0.99, 0), (0, -0.66, 0.937, 0), (0, -0.634, 0.895, 0), (0, -0.608, 0.851, 0), (0, -0.581, 0.816, 0),
                  (0, -0.556, 0.761, 0), (0, -0.53, 0.711, 0), (0, -0.499, 0.665, 0), (0, -0.472, 0.614, 0), (0, -0.448, 0.564, 0),
                  (0, -0.425, 0.515, 0), (0, -0.395, 0.47, 0), (0, -0.364, 0.422, 0), (0, -0.328, 0.378, 0), (0, -0.288, 0.338, 0),
                  (0, -0.256, 0.301, 0), (0, -0.217, 0.265, 0), (1, -0.176, 0.229, 0), (1, -0.138, 0.196, 0), (0, -0.099, 0.167, 0),
                  (0, -0.059, 0.143, 0), (0, -0.025, 0.127, 0), (0, 0.004, 0.114, 0), (0, 0.024, 0.102, 0), (0, 0.04, 0.09, 1),
                  (0, 0.052, 0.079, 1), (0, 0.064, 0.07, 1), (0, 0.071, 0.063, 1), (0, 0.076, 0.055, 1), (0, 0.081, 0.052, 1),
                  (1, 0.084, 0.049, 1), (1, 0.085, 0.046, 1)]

PLAN_NO_TRAVEL = 0.4      # modelV2.position.x[-1] on the logged dithers: -0.4 .. +1.1 m (one outlier 7 m)
PLAN_DRIVE_OFF = 55.0     # on the logged real launches: 21 .. 70 m on the first go frame


def step(d, stop, a, standstill, active=True, v=None, travel=None):
  return d.update(stop, standstill, active, v, travel), d.ask(a)


def run(frames, plan_travel=PLAN_NO_TRAVEL, v_ego_passed=True):
  d = StandstillLaunchDebounce()
  out = []
  for stop, a, v, sst in frames:
    out.append(step(d, bool(stop), a, bool(sst), True, v if v_ego_passed else None, plan_travel))
  return d, out


class TestLoggedDithersAreHeld(unittest.TestCase):
  def _check(self, frames, first_go, go_len):
    _, shipped = run(frames, v_ego_passed=False)
    _, held = run(frames)
    go = range(first_go, first_go + go_len)
    # FAIL-BEFORE: the shipped class publishes every one of these go frames
    self.assertTrue(all(not shipped[i][0] for i in go), "the shipped debounce was expected to publish the logged go frames")
    # the roll-in hold publishes none of them, and never a positive ask on a frame it converted
    for i in go:
      self.assertTrue(held[i][0], f"frame {i - first_go + 1} of the go run was published as a go")
      self.assertLessEqual(held[i][1], 0.0)
    # outside the go run the output is the input, byte for byte
    for i, (stop, a, _, _) in enumerate(frames):
      if i not in go:
        self.assertEqual(held[i], (bool(stop), a), f"frame {i} changed outside the go run")

  def test_drive_270_6_ten_frame_go_run_in_the_roll_in(self):
    self._check(DRIVE_270_6, first_go=20, go_len=10)

  def test_drive_932_6_three_frame_go_run_in_the_roll_in(self):
    # standstill was ALREADY on at this run's first frame: the held flag came from the stop frames published at v < 0.30 (index 12..19),
    # so only the roll-in arming holds it (the shipped rule needs the stop to have been published AT standstill)
    self._check(DRIVE_932_6, first_go=20, go_len=3)

  def test_1ba_1232_eleven_frame_go_run(self):
    self._check(DRIVE_1BA_1232, first_go=19, go_len=11)

  def test_a_run_that_begins_in_the_roll_in_keeps_the_roll_in_rule_when_standstill_comes_on_mid_run(self):
    # 270.6: standstill on from go frame 5; the run began in the roll-in -> still the 16-frame rule, not the shipped 10
    d, held = run(DRIVE_270_6)
    self.assertTrue(d.run_rollin)
    self.assertEqual(sum(1 for i in range(20, 30) if not held[i][0]), 0)


class TestLaunchIsNotBlocked(unittest.TestCase):
  def _launch(self, plan_travel, v=0.12, n=30, sst=False, held_frames=8):
    d = StandstillLaunchDebounce()
    for _ in range(held_frames):                                   # published stop, rolling in at v
      step(d, True, -0.3, sst, True, v, plan_travel)
    pub = []
    for _ in range(n):
      pub.append(step(d, False, 0.4, sst, True, v, plan_travel))
    return [s for s, _ in pub]

  def test_roll_in_launch_with_planned_travel_passes_on_the_second_go_frame(self):
    pub = self._launch(PLAN_DRIVE_OFF)
    self.assertEqual(pub.index(False), sl.ROLLIN_INTENT_FRAMES - 1)          # 1 held frame = 50 ms
    self.assertFalse(any(pub[sl.ROLLIN_INTENT_FRAMES - 1:]))                 # and it stays released

  def test_roll_in_launch_with_no_planned_travel_passes_on_the_confirm_frame(self):
    pub = self._launch(PLAN_NO_TRAVEL)
    self.assertEqual(pub.index(False), sl.ROLLIN_CONFIRM_FRAMES - 1)
    self.assertEqual(sl.ROLLIN_CONFIRM_FRAMES, 16)

  def test_one_frame_of_travel_is_not_intent(self):
    d = StandstillLaunchDebounce()
    for _ in range(5):
      step(d, True, -0.3, False, True, 0.12, 0.0)
    a = step(d, False, 0.4, False, True, 0.12, 40.0)       # one frame of travel
    b = step(d, False, 0.4, False, True, 0.12, 0.0)        # then none: the counter restarts
    c = step(d, False, 0.4, False, True, 0.12, 40.0)
    self.assertEqual((a[0], b[0], c[0]), (True, True, True))

  def test_travel_none_or_nan_is_no_intent(self):
    for travel in (None, float('nan')):
      d = StandstillLaunchDebounce()
      for _ in range(5):
        step(d, True, -0.3, False, True, 0.12, None)
      pub = [step(d, False, 0.4, False, True, 0.12, finite_or_none(travel) if travel is not None else None)[0] for _ in range(20)]
      self.assertEqual(pub.index(False), sl.ROLLIN_CONFIRM_FRAMES - 1)

  def test_a_run_at_a_held_standstill_keeps_the_shipped_ten_frame_rule_even_with_travel(self):
    d = StandstillLaunchDebounce()
    for _ in range(40):
      step(d, True, 0.0, True, True, 0.0, PLAN_DRIVE_OFF)  # held at standstill since long
    pub = [step(d, False, 0.5, True, True, 0.0, PLAN_DRIVE_OFF)[0] for _ in range(14)]
    self.assertEqual(pub.index(False), sl.LAUNCH_CONFIRM_FRAMES - 1)        # byte-identical to the shipped class
    d2 = StandstillLaunchDebounce()
    for _ in range(40):
      step(d2, True, 0.0, True, True)
    pub2 = [step(d2, False, 0.5, True, True)[0] for _ in range(14)]
    self.assertEqual(pub, pub2)

  def test_a_standstill_run_ends_the_moment_the_flag_drops_exactly_like_the_shipped_class(self):
    # drive 000001ba t=2768.6 (a real launch): held at standstill, the run began at standstill, the car starts to move at
    # v = 0.107 and carState.standstill drops mid-run -> the SHIPPED class publishes the go on that frame. The candidate must too
    # (the first version of this change kept holding for 3 more frames = a 150 ms slower launch; found by the corpus lockstep)
    old, new = [], []

    class Shipped:
      held, go = False, 0

      def update(self, ss, a, st, act):
        if self.held and st and not ss:
          self.go += 1
          if self.go < sl.LAUNCH_CONFIRM_FRAMES:
            return True, min(a, 0.)
        elif ss:
          self.go = 0
        self.held = bool(st and ss)
        if not st:
          self.go = 0
        return ss, a
    s, d = Shipped(), StandstillLaunchDebounce()
    seq = [(True, -0.3, True, 0.0)] * 30 + [(False, 0.3, True, 0.0)] * 5 + [(False, 0.3, False, 0.107)] * 6 + [(False, 0.3, False, 0.15)] * 5
    for ss, a, st, v in seq:
      old.append(s.update(ss, a, st, True))
      new.append(step(d, ss, a, st, True, v, 0.4))
    self.assertEqual(old, new)
    self.assertFalse(new[35][0])                              # the go passes the frame the flag drops, held run or not

  def test_the_logged_go_runs_all_pass_through_a_real_launch_afterwards(self):
    # the dither is held; when the planner then really goes (sustained, planned travel) the hold lets it through
    d, held = run(DRIVE_270_6)
    outs = [step(d, False, 0.5, True, True, 0.03, PLAN_DRIVE_OFF) for _ in range(25)]
    self.assertFalse(outs[-1][0])
    self.assertEqual(outs[-1][1], 0.5)                     # the launch ask itself is untouched


class TestSafetyShape(unittest.TestCase):
  def test_shipped_class_when_v_ego_is_not_passed(self):
    # randomised lockstep: update(.., v_ego=None) == the shipped class, on every frame
    rnd = random.Random(7)

    class Shipped:
      def __init__(self):
        self.held = False
        self.go = 0

      def update(self, ss, a, st, act):
        if not act:
          self.held = False
          self.go = 0
          return ss, a
        if self.held and st and not ss:
          self.go += 1
          if self.go < sl.LAUNCH_CONFIRM_FRAMES:
            return True, min(a, 0.)
        elif ss:
          self.go = 0
        self.held = bool(st and ss)
        if not st:
          self.go = 0
        return ss, a
    for _ in range(300):
      a, b = StandstillLaunchDebounce(), Shipped()
      for _ in range(400):
        ss, ask, st, act = rnd.random() < 0.6, rnd.uniform(-1, 1), rnd.random() < 0.7, rnd.random() < 0.97
        self.assertEqual(step(a, ss, ask, st, act), b.update(ss, ask, st, act))

  def test_upstreams_own_call_is_upstreams_stop_hold(self):
    # the class goes where upstream builds StopHold: called the way upstream calls it (the stop alone) it is upstream's 0.1 s rule,
    # and the ask is left alone
    self.assertIsInstance(StandstillLaunchDebounce(), StopHold)
    rnd = random.Random(219)
    held = 0
    for _ in range(200):
      d, up = StandstillLaunchDebounce(), StopHold()
      for _ in range(300):
        stop = rnd.random() < 0.5
        self.assertEqual(d.update(stop), up.update(stop))
        self.assertEqual((d.should_stop, d.release_frames, d.ask(0.7)), (up.should_stop, up.release_frames, 0.7))
        held += up.should_stop and not stop
    self.assertGreater(held, 1000)
    self.assertLess(RELEASE_DEBOUNCE_FRAMES, sl.LAUNCH_CONFIRM_FRAMES)       # why the fork's rules exist: 2 frames against 10 / 16

  def test_upstreams_own_call_in_the_middle_of_a_hold_leaves_the_ask_alone(self):
    d = StandstillLaunchDebounce()
    for _ in range(5):
      step(d, True, -0.4, True, True, 0.0)
    self.assertEqual(step(d, False, 0.3, True, True, 0.0), (True, 0.0))      # held: a stop, and no ask to move
    self.assertEqual((d.update(False), d.ask(0.3)), (True, 0.3))             # upstream's debounce still says stop; its ask is untouched

  def test_the_published_stop_is_kept_where_upstream_keeps_it(self):
    # LongitudinalPlannerSP.output_should_stop reads stop_hold.should_stop: it has to be the stop this frame publishes, on every frame
    rnd = random.Random(5)
    d = StandstillLaunchDebounce()
    for _ in range(3000):
      out, _ = step(d, rnd.random() < 0.6, 0.3, rnd.random() < 0.7, rnd.random() < 0.97, rnd.choice([0.0, 0.1, 0.4, None]), None)
      self.assertEqual(d.should_stop, out)

  def test_never_adds_a_go_and_never_raises_the_ask(self):
    rnd = random.Random(11)
    for _ in range(200):
      d = StandstillLaunchDebounce()
      for _ in range(400):
        ss, ask = rnd.random() < 0.6, rnd.uniform(-1, 1)
        st, v, tr = rnd.random() < 0.5, rnd.choice([0.0, 0.05, 0.12, 0.29, 0.31, 1.0, 5.0]), rnd.choice([None, -1.0, 0.0, 25.0, 80.0])
        out_ss, out_a = step(d, ss, ask, st, rnd.random() < 0.97, v, tr)
        self.assertTrue(out_ss or not ss)                      # a stop is never turned into a go
        self.assertLessEqual(out_a, ask if ss else max(ask, 0.0) if d.holding else ask)  # the ask is never raised

  def test_a_moving_car_is_untouched(self):
    d = StandstillLaunchDebounce()
    for v in (0.31, 0.5, 1.0, 5.0):
      for _ in range(30):
        self.assertEqual(step(d, True, -0.5, False, True, v, 0.0), (True, -0.5))
      for _ in range(30):
        self.assertEqual(step(d, False, 0.5, False, True, v, 0.0), (False, 0.5))
        self.assertFalse(d.holding)

  def test_inactive_planner_resets(self):
    d = StandstillLaunchDebounce()
    for _ in range(5):
      step(d, True, -0.3, False, True, 0.12, 0.0)
    self.assertEqual(step(d, False, 0.4, False, True, 0.12, 0.0), (True, 0.0))      # held
    self.assertEqual(step(d, False, 0.4, False, False, 0.12, 0.0), (False, 0.4))    # long inactive: passes, resets
    self.assertEqual(step(d, False, 0.4, False, True, 0.12, 0.0), (False, 0.4))     # nothing held since the reset

  def test_nan_speed_is_not_a_roll_in(self):
    d = StandstillLaunchDebounce()
    for _ in range(5):
      step(d, True, -0.3, False, True, finite_or_none(float('nan')), 0.0)
    self.assertEqual(step(d, False, 0.4, False, True, finite_or_none(float('nan')), 0.0), (False, 0.4))

  def test_longest_logged_dither_is_inside_the_confirm_count(self):
    self.assertGreater(sl.ROLLIN_CONFIRM_FRAMES, 14)   # 11 frames this planner family, 14 the previous one (corpus census)

  def test_a_go_run_after_the_dither_that_the_planner_really_keeps_releases(self):
    # 20 consecutive go frames at a roll-in with no planned travel: the count releases it (never held forever)
    d = StandstillLaunchDebounce()
    for _ in range(6):
      step(d, True, -0.3, False, True, 0.2, 0.0)
    pub = [step(d, False, 0.2, False, True, 0.2, 0.0)[0] for _ in range(20)]
    self.assertFalse(pub[-1])
    self.assertEqual(pub.index(False), sl.ROLLIN_CONFIRM_FRAMES - 1)


class TestRealLongControl(unittest.TestCase):
  """END TO END to the brake law's input with the REAL LongControl (the car layer reads actuators.accel and longControlState from it):
  fed the planner's published (shouldStop, aTarget) at 100 Hz, 5 control steps per 20 Hz plan frame, on the logged owner-drive sequences.
  FAIL-BEFORE: the shipped class publishes the go frames, LongControl leaves `stopping` for `pid`, and its output jumps to the PID's
  (+0.0..+0.08 here), above the brake law's release threshold - the FCA11 level walks 7 -> 0 and the 0056 clamp disarms (measured on the car)."""

  def _drive(self, frames, v_ego_passed):
    from types import SimpleNamespace
    from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
    from opendbc.car.honda.interface import CarInterface
    from opendbc.car.honda.values import CAR
    CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
    CP.openpilotLongitudinalControl = True
    CP.stopAccel = -2.0                                                  # the Hyundai value (the `stopping` ramp floor)
    loc = LongControl(CP, SimpleNamespace(enableGasInterceptor=True))
    d = StandstillLaunchDebounce()
    states, outs = [], []
    for stop, a, v, sst in frames:
      pub_stop, pub_a = step(d, bool(stop), a, bool(sst), True, v if v_ego_passed else None, PLAN_NO_TRAVEL)
      cs = SimpleNamespace(aEgo=0., vEgo=v, brakePressed=False, cruiseState=SimpleNamespace(standstill=False))
      for _ in range(5):
        outs.append(float(loc.update(True, cs, float(pub_a), bool(pub_stop), (-3.5, 2.0))))
        states.append(loc.long_control_state)
    return LongCtrlState, states, outs

  def test_270_6_candidate_stays_in_stopping_and_the_ask_keeps_falling(self):
    LCS, st, out = self._drive(DRIVE_270_6, True)
    go = range(20 * 5, 30 * 5)                                           # the 10 dither frames
    self.assertTrue(all(st[i] == LCS.stopping for i in go), "LongControl left `stopping` during the dither")
    tail = out[18 * 5:32 * 5]                                            # from the last stop frame before the dither to 1 frame after
    self.assertTrue(all(b <= a + 1e-9 for a, b in zip(tail, tail[1:])), "the stopping ramp must never rise")
    self.assertLess(out[30 * 5 - 1], -0.2)

  def test_270_6_shipped_leaves_stopping_on_the_first_go_frame(self):
    LCS, st, out = self._drive(DRIVE_270_6, False)
    self.assertEqual(st[20 * 5], LCS.pid)                                # FAIL-BEFORE: the deployed behaviour
    self.assertGreater(max(out[20 * 5:30 * 5]), -0.2)                    # the ask the brake law sees is no longer a stop ask

  def test_932_6_and_1ba_1232_candidate_stays_in_stopping(self):
    for frames, first, n in ((DRIVE_932_6, 20, 3), (DRIVE_1BA_1232, 19, 11)):
      LCS, st, _ = self._drive(frames, True)
      self.assertTrue(all(st[i] == LCS.stopping for i in range(first * 5, (first + n) * 5)))


class TestPlannerWiring(unittest.TestCase):
  """The planner hands v_ego and the model's planned travel to the debounce (AST, no acados needed)."""

  def _src(self):
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.abspath(os.path.join(here, '..', '..', '..'))
    with open(os.path.join(root, 'selfdrive', 'controls', 'lib', 'longitudinal_planner.py')) as f:
      return f.read()

  def test_update_call_passes_v_ego_and_the_model_plan_travel(self):
    tree = ast.parse(self._src())
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == 'update' and
             isinstance(n.func.value, ast.Attribute) and n.func.value.attr == 'stop_hold']
    self.assertEqual(len(calls), 1)
    args = calls[0].args
    self.assertEqual(len(args), 5)
    self.assertEqual(ast.unparse(args[0]), 'should_stop_ask')                # the candidates' stop, never the published one
    self.assertIn('standstill', ast.dump(args[1]))
    self.assertIn('finite_or_none', ast.dump(args[3]))
    self.assertIn('model_plan_travel', ast.dump(args[4]))
    self.assertIn("position", ast.dump(args[4]))
    self.assertEqual({k.arg for k in calls[0].keywords}, {'blinker', 'driver_go', 'gas', 'brake'})

  def test_model_plan_travel_helper(self):
    ns: dict = {'math': math}
    tree = ast.parse(self._src())
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'model_plan_travel')
    exec(compile(ast.Module(body=[fn], type_ignores=[]), 'planner', 'exec'), ns)
    f = ns['model_plan_travel']
    self.assertEqual(f([0.0, 5.0, 61.5]), 61.5)
    self.assertIsNone(f([]))
    self.assertIsNone(f([1.0, float('nan')]))
    self.assertIsNone(f(None))


if __name__ == '__main__':
  unittest.main()


class TestKillFileAndEventsAndCap(unittest.TestCase):
  """Guards added at review: one event per hold, an unconditional 16-frame cap. The kill file it also had is retired (row 225)."""

  def _with_kill_file(self, seen):
    """/data/rollin_hold_off as if it were there, for every way of asking; ``seen`` collects the questions."""
    real = os.path.exists

    def exists(p):
      seen.append(str(p))
      return str(p) == "/data/rollin_hold_off" or real(p)
    return mock.patch("os.path.exists", exists)

  def test_the_retired_kill_file_changes_nothing(self):
    seen: list = []
    _, held = run(DRIVE_270_6)
    with self._with_kill_file(seen):
      _, out = run(DRIVE_270_6)
    self.assertEqual(out, held)                       # the roll-in hold, frame for frame
    self.assertNotEqual(out, run(DRIVE_270_6, v_ego_passed=False)[1])
    self.assertEqual(seen, [])                        # nothing even asks for it

  def test_a_kill_file_made_during_the_drive_changes_nothing(self):
    seen: list = []
    d, out = StandstillLaunchDebounce(), []
    for st, a, v, ss in DRIVE_270_6[:10]:
      out.append(step(d, bool(st), a, bool(ss), True, v, PLAN_NO_TRAVEL))
    with self._with_kill_file(seen):
      for st, a, v, ss in DRIVE_270_6[10:]:
        out.append(step(d, bool(st), a, bool(ss), True, v, PLAN_NO_TRAVEL))
    self.assertEqual((out, seen), (run(DRIVE_270_6)[1], []))

  def test_hold_is_capped_at_sixteen_frames_with_no_plan_evidence(self):
    for travel in (None, float("nan"), -5.0, 0.0):
      dbc = StandstillLaunchDebounce()
      for _ in range(5):
        step(dbc, True, -0.2, False, True, 0.2, None)           # stop published while rolling in
      held = 0
      for i in range(40):                                        # then the model says go and never changes its mind
        stop, a = step(dbc, False, 0.3, False, True, 0.2, travel)
        if stop:
          held += 1
      self.assertEqual(held, sl.ROLLIN_CONFIRM_FRAMES - 1, f"travel={travel}")

  def test_repeated_flicker_does_not_chain_a_hold_onto_a_genuine_go(self):
    dbc = StandstillLaunchDebounce()
    for _ in range(5):
      step(dbc, True, -0.2, False, True, 0.2, None)
    pubs = []
    for _ in range(60):                                          # go for 60 frames: released once at the cap, then stays released
      pubs.append(step(dbc, False, 0.3, False, True, 0.2, 0.0)[0])
    first_release = pubs.index(False)
    self.assertEqual(first_release, sl.ROLLIN_CONFIRM_FRAMES - 1)
    self.assertFalse(any(pubs[first_release:]))

  def test_an_event_is_logged_on_arm_and_on_release_only(self):
    calls = []
    with mock.patch.object(sl, "_log_event", side_effect=lambda name, **kw: calls.append((name, kw))):
      dbc = StandstillLaunchDebounce()
      for st, a, v, ss in DRIVE_270_6:                           # a dither that ends on its own: armed, never released
        step(dbc, bool(st), a, bool(ss), True, v, PLAN_NO_TRAVEL)
      self.assertEqual([c[0] for c in calls], ["rollin_hold_arm"])
      calls.clear()
      d2 = StandstillLaunchDebounce()              # a real launch with planned travel: armed, then released by intent
      for _ in range(5):
        step(d2, True, -0.2, False, True, 0.2, None)
      for _ in range(3):
        step(d2, False, 0.3, False, True, 0.2, PLAN_DRIVE_OFF)
    self.assertEqual([c[0] for c in calls], ["rollin_hold_arm", "rollin_hold_release"])
    self.assertEqual(calls[1][1]["reason"], "intent")
    calls.clear()
    with mock.patch.object(sl, "_log_event", side_effect=lambda name, **kw: calls.append((name, kw))):
      d3 = StandstillLaunchDebounce()              # no plan evidence: released by the count
      for _ in range(5):
        step(d3, True, -0.2, False, True, 0.2, None)
      for _ in range(20):
        step(d3, False, 0.3, False, True, 0.2, None)
    self.assertEqual([c[0] for c in calls], ["rollin_hold_arm", "rollin_hold_release"])
    self.assertEqual(calls[1][1]["reason"], "count")
    self.assertEqual(calls[1][1]["go_frames"], sl.ROLLIN_CONFIRM_FRAMES)

  def test_logging_failure_never_reaches_the_planner(self):
    with mock.patch.dict("sys.modules", {"openpilot.common.swaglog": None}):
      sl._log_event("rollin_hold_arm", v_ego=0.2)                # import fails -> swallowed

  def test_inactive_planner_ends_the_hold_immediately(self):
    dbc = StandstillLaunchDebounce()
    for _ in range(5):
      step(dbc, True, -0.2, False, True, 0.2, None)
    self.assertTrue(step(dbc, False, 0.3, False, True, 0.2, None)[0])      # held
    self.assertEqual(step(dbc, False, 0.9, False, False, 0.2, None), (False, 0.9))   # driver override / long inactive -> pass through
    self.assertFalse(dbc.held)

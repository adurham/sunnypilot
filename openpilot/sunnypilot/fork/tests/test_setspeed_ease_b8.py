"""
Tests for FORK.md row 182: SetSpeedEase on B8's cruise law (``setspeed_ease.law_reference_speed`` and its call in
``LongitudinalPlannerSP.update_targets``).

B8's ``get_cruise_accel`` measures its request from the planner's PREDICTED speed ``v_desired_filter.x`` (upstream #39589 /
#39127); the ease's rules are written against carState.vEgo. Every test here gives the plan a speed that differs from the car's
(``v_desired_filter.x != vEgo``), which is the situation lane S5A measured on the 12-06 routes (|x - vEgo| up to 0.4 m/s): with
the two frames mixed, one DOWN press no longer coasts and the leash can be exceeded. Self-contained (own message fixtures with
``modelV2.position.t`` set, so upstream's AccelBoost runs); does not import or change the older test_setspeed_ease.py.
"""
import math
from unittest import mock

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib import longitudinal_planner as upstream_lp
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.fork import setspeed_ease as se
from openpilot.sunnypilot.selfdrive.controls.lib import longitudinal_planner as sp_lp

P = log.LongitudinalPersonality
PERSONALITIES = (P.relaxed, P.standard, P.aggressive)
MPH = 0.44704
KPH = 1.609344  # kph per mph


class EasedTestCase(OpenpilotTestCase):
  """the owner's car, on which the easing runs (row 225): Custom ACC Speed Increments on, 5 mph per short press"""

  def setUp(self):
    Params().put_bool("CustomAccIncrementsEnabled", True, block=True)
    Params().put("CustomAccShortPressIncrement", 5, block=True)


def law_request(v_cruise, v_law):
  """the B8 law's UNCLIPPED-by-jerk request for a speed handed to it (big dt: the jerk bound does not bind; a_prev = 0)"""
  return upstream_lp.get_cruise_accel(v_cruise, v_law, 0., 0., 100.)


def planner_sm(v_ego, v_cruise_kph, personality=P.standard, lcs=LongCtrlState.pid, override=False, enabled=True,
               road_type=None, car_limit=0.):
  N = len(ModelConstants.T_IDXS)
  md = messaging.new_message('modelV2').modelV2
  md.position.x = [v_ego * t for t in ModelConstants.T_IDXS]
  md.position.t = list(ModelConstants.T_IDXS)       # upstream's AccelBoost divides by position.t[-1]
  md.velocity.x = [v_ego] * N
  md.orientationRate.z = [0.] * N                   # straight road: SCC-V reads |orientationRate.z| * velocity.x
  md.action.desiredAcceleration = 2.0               # the e2e candidate never binds below the cruise candidate here
  md.meta.disengagePredictions.gasPressProbs = [1.] * 6
  cs = messaging.new_message('carState').carState
  cs.vEgo = v_ego
  cs.vCruise = v_cruise_kph
  cs.vCruiseCluster = v_cruise_kph
  cc = messaging.new_message('carControl').carControl
  cc.enabled = enabled
  cc.cruiseControl.override = override
  cc.orientationNED = [0., 0., 0.]
  ctl = messaging.new_message('controlsState').controlsState
  ctl.longControlState = lcs
  ctl.curvature = 0.
  sd = messaging.new_message('selfdriveState').selfdriveState
  sd.enabled = enabled
  sd.personality = personality
  rs = messaging.new_message('radarState').radarState
  sm = {'modelV2': md, 'carState': cs, 'carControl': cc, 'controlsState': ctl, 'selfdriveState': sd, 'radarState': rs}
  for w in ('liveMapDataSP', 'vehicleParameters', 'carStateSP', 'gpsLocation', 'gpsLocationExternal', 'selfdriveStateSP'):
    sm[w] = getattr(messaging.new_message(w), w)
  if road_type is not None:
    sm['liveMapDataSP'].roadType = road_type
  sm['carStateSP'].speedLimit = car_limit
  return sm


def make_planner(init_v):
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.values import CAR
  CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HONDA_CIVIC)
  return upstream_lp.LongitudinalPlanner(CP, CP_SP, init_v=init_v, init_a=0.)


def identity(v_ease, v_target, v_ego, v_law):
  return v_ease


class Recorder:
  """records, per planner frame, what get_cruise_accel received: (v_cruise handed over, the law's speed x)"""

  def __init__(self, test):
    self.calls = []
    orig = upstream_lp.get_cruise_accel

    def rec(*a, **k):
      self.calls.append((float(a[0]), float(a[1])))
      return orig(*a, **k)
    p = mock.patch.object(upstream_lp, 'get_cruise_accel', side_effect=rec)
    p.start()
    test.addCleanup(p.stop)


def settle(planner, v, kph, n=40, **kw):
  for _ in range(n):
    planner.update(planner_sm(v, kph, **kw))


class TestLawReferenceSpeed(OpenpilotTestCase):
  """the pure translation (the algebra of FORK.md row 182)"""

  def test_pass_through_is_the_target_itself(self):
    rng = np.random.default_rng(1)
    for _ in range(2000):
      t, v, x = (float(rng.uniform(0., 40.)) for _ in range(3))
      out = se.law_reference_speed(t, t, v, x)
      self.assertIs(out, t)                         # not a recomputed float: bit-identical by construction

  def test_coast_request_is_exactly_zero(self):
    rng = np.random.default_rng(2)
    for _ in range(2000):
      v = float(rng.uniform(5., 40.))
      t = v - float(rng.uniform(0.01, se.DOWN_COAST_DROP))
      x = v + float(rng.uniform(-1.5, 1.5))       # the plan's speed may sit on either side of the car's
      out = se.law_reference_speed(v, t, v, x)      # the coast holds v_ease AT the car's speed
      self.assertEqual(out, x)
      self.assertEqual(law_request(out, x), 0.0)   # exactly, no rounding
      self.assertNotEqual(law_request(v, x) if abs(v - x) > 1e-9 else 1.0, 0.0)  # the untranslated speed is not a coast

  def test_up_request_is_the_eases_request(self):
    rng = np.random.default_rng(3)
    for _ in range(2000):
      v = float(rng.uniform(5., 38.))
      t = v + float(rng.uniform(0.3, 5.))
      e = v + float(rng.uniform(0., t - v - 1e-3))  # an UP-branch ease output: v <= v_ease < v_target
      x = v - float(rng.uniform(0., 1.))            # plan behind the car: the clamp cannot bind
      out = se.law_reference_speed(e, t, v, x)
      self.assertAlmostEqual(out - x, e - v, delta=1e-12)
      self.assertLessEqual(out, t)

  def test_up_never_above_upstreams_own_request(self):
    rng = np.random.default_rng(4)
    for _ in range(2000):
      v = float(rng.uniform(5., 38.))
      t = v + float(rng.uniform(0.3, 5.))
      e = v + float(rng.uniform(0., t - v - 1e-3))
      x = v + float(rng.uniform(0., 1.5))           # plan ahead of the car
      out = se.law_reference_speed(e, t, v, x)
      self.assertLessEqual(out, t)
      self.assertLessEqual(law_request(out, x), law_request(t, x) + 1e-12)
      self.assertGreaterEqual(law_request(out, x), min(0., law_request(t, x)) - 1e-12)
      self.assertLessEqual(law_request(out, x), e - v + 1e-12)

  def test_non_finite_inputs_return_the_ease_output(self):
    good = (30., 31., 29.5, 29.7)                   # an UP frame
    for k in range(4):
      for bad in (float('nan'), float('inf'), float('-inf')):
        args = list(good)
        args[k] = bad
        out = se.law_reference_speed(*args)
        if k == 0:
          self.assertTrue(out is args[0] or (math.isnan(out) and math.isnan(bad)), (k, bad))
        else:
          self.assertEqual(out, args[0], (k, bad))  # v_ease unchanged = the B8 behaviour before row 182; never NaN
    coast = (30., 28., 30., 30.3)
    for k in range(1, 4):
      args = list(coast)
      args[k] = float('nan')
      self.assertEqual(se.law_reference_speed(*args), 30.)

  def test_rules_hold_in_the_laws_frame(self):
    # random ease histories (as test_setspeed_ease.TestCruiseAccelBounds) + a random plan speed x: the request the B8 law
    # computes from the translated speed obeys the ease's rules, now written against the law's own frame
    rng = np.random.default_rng(5)
    n_coast = n_up = n_pass = 0
    for _ in range(4000):
      p = PERSONALITIES[rng.integers(3)]
      e = se.SetSpeedEase()
      v0 = float(rng.uniform(3.5, 38.))
      e.step(v0, v0, p, True, 0.)
      for _ in range(int(rng.integers(0, 60))):
        e.step(float(rng.uniform(0., 40.)), float(rng.uniform(3.5, 38.)), p, True, float(rng.uniform(-1, 1)),
               v_set=float(rng.uniform(5., 40.)))
      v_ego, v_target = float(rng.uniform(3.5, 38.)), float(rng.uniform(0., 40.))
      if rng.random() < 0.3:                        # a one-press drop from a set speed the car sits at
        e.step(v_ego, v_ego, p, True, 0., v_set=v_ego)
        v_target = v_ego - float(rng.uniform(0.05, se.DOWN_COAST_DROP))
      v_ease = e.step(v_target, v_ego, p, True, 0., v_set=v_target)
      x = v_ego + float(rng.uniform(-1., 1.))
      out = se.law_reference_speed(v_ease, v_target, v_ego, x)
      r8, up8 = law_request(out, x), law_request(v_target, x)
      if v_ease == v_target:
        n_pass += 1
        self.assertEqual(r8, up8)                   # upstream's law, untouched
      elif v_ease > v_target:
        n_coast += 1
        self.assertIsNotNone(e._down_target)
        self.assertEqual(r8, 0.0)                   # the coast: exactly 0
      else:
        n_up += 1
        leash = se.get_rate(p, v_ego) * se.bump_rate_scale(e._bump) * se.LEASH_S
        self.assertLessEqual(r8, leash + 1e-9)      # the leash, B6's bound
        self.assertLessEqual(r8, up8 + 1e-9)        # never above upstream's own request
        self.assertGreaterEqual(r8, min(0., up8) - 1e-9)  # never a slowdown upstream would not ask for
    self.assertGreater(min(n_coast, n_up, n_pass), 100)


class TestOnePressThroughPlanner(EasedTestCase):
  """the owner's one 5 mph DOWN press through the REAL planner, with the plan's speed off the car's by delta"""

  def test_one_press_coasts_at_exactly_zero(self):
    v = 60 * MPH
    for delta in (-0.3, -0.1, 0.05, 0.3):
      planner = make_planner(v)
      settle(planner, v, 60 * KPH)
      planner.v_desired_filter.x = v + delta        # the plan's speed departs from the car's (S5A: up to +-0.4 m/s)
      rec = Recorder(self)
      zero_from = None
      n_cruise = 0
      for i in range(60):
        planner.update(planner_sm(v, 55 * KPH))
        self.assertIsNotNone(planner.setspeed_ease._down_target, (delta, i))   # the coast is latched for the whole run
        passed, x = rec.calls[-1]
        self.assertEqual(passed - x, 0.0, (delta, i))                          # the law is handed exactly a zero request
        if planner.a_cruise == 0.0 and zero_from is None:
          zero_from = i
        if zero_from is not None:
          self.assertEqual(planner.a_cruise, 0.0, (delta, i))                  # and once there it stays exactly 0
          if int(planner.mpc.source) == int(upstream_lp.LongitudinalPlanSource.cruise):   # B8: an int enum, str() is '0'
            n_cruise += 1
            self.assertEqual(float(planner.output_a_target), 0.0, (delta, i))  # the published ask: a coast
      self.assertIsNotNone(zero_from, delta)
      self.assertLessEqual(zero_from, 5, delta)     # the jerk-limited hand-over from the pre-press request is short
      self.assertGreater(n_cruise, 30, delta)       # the coast really is the published plan

  def test_two_presses_pass_through_like_b8(self):
    # 10 mph is past the coast budget: the ease passes the target through, so row 182 must not touch it (= the B8 law)
    v = 60 * MPH
    for delta in (-0.3, 0.3):
      eased, ref = make_planner(v), make_planner(v)
      for p in (eased, ref):
        settle(p, v, 60 * KPH)                      # at the set speed: no window, the two are the same planner here
        p.v_desired_filter.x = v + delta
      for i in range(60):
        sm = planner_sm(v, 50 * KPH)
        eased.update(sm)
        with mock.patch.object(sp_lp, 'law_reference_speed', identity):
          ref.update(planner_sm(v, 50 * KPH))
        self.assertIsNone(eased.setspeed_ease._down_target)
        self.assertEqual(eased.setspeed_ease.v_ease, eased.output_v_target)
        self.assertEqual(eased.a_cruise, ref.a_cruise, (delta, i))
        self.assertEqual(float(eased.output_a_target), float(ref.output_a_target), (delta, i))
        self.assertEqual(eased.v_desired_filter.x, ref.v_desired_filter.x, (delta, i))
      self.assertAlmostEqual(eased.a_cruise, float(upstream_lp.A_CRUISE_MIN), places=6)  # a real decel, as upstream


class TestLeashThroughPlanner(EasedTestCase):
  """the UP leash through the REAL planner: never above B6's bound rate(vEgo) * bump scale * LEASH_S"""

  def _run_up(self, v, set_from_kph, set_to_kph, delta, n=80, personality=P.standard):
    planner = make_planner(v)
    settle(planner, v, set_from_kph, personality=personality)
    planner.v_desired_filter.x = v + delta
    rec = Recorder(self)
    out = []
    for _ in range(n):
      sm = planner_sm(v, set_to_kph, personality=personality)   # the car does not move (worst case)
      planner.update(sm)
      v_car = sm['carState'].vEgo                    # what the planner read (Float32 on the wire)
      e = planner.setspeed_ease
      leash = se.get_rate(personality, v_car) * se.bump_rate_scale(e._bump) * se.LEASH_S
      passed, x = rec.calls[-1]
      out.append((planner.a_cruise, leash, passed, x, e.v_ease, planner.output_v_target, v_car))
    return out

  def test_up_press_never_above_the_leash(self):
    v = 60 * MPH
    for bump in (5, 10):
      for delta in (-0.4, -0.2, 0.0, 0.2):
        for a_cruise, leash, passed, x, v_ease, v_target, v_car in self._run_up(v, 60 * KPH, (60 + bump) * KPH, delta):
          self.assertLess(v_ease, v_target)                                   # inside the UP window all along
          self.assertLessEqual(a_cruise, leash + 1e-9, (bump, delta))
          self.assertAlmostEqual(passed - x, min(v_ease - v_car, v_target - x), delta=1e-9)

  def test_reacceleration_without_a_press_is_leashed(self):
    # the car held 2 m/s below the set speed (a lead / curve just went away): no press, the leash still bounds the request
    v = 25.
    for delta in (-0.4, 0.0, 0.4):
      for a_cruise, leash, passed, x, v_ease, v_target, v_car in self._run_up(v, (v + 2.) * 3.6, (v + 2.) * 3.6, delta):
        self.assertLessEqual(a_cruise, leash + 1e-9, delta)

  def test_leash_end_hands_over_to_the_b8_law(self):
    # the car catches up with the raised target: from the first frame the ease passes the target through, the law gets the
    # target itself (upstream B8), and inside the window it got the ease's request
    planner = make_planner(60 * MPH)
    settle(planner, 60 * MPH, 60 * KPH)
    rec = Recorder(self)
    tgt = 65 * MPH
    seen_window = seen_after = False
    for i in range(200):
      sm = planner_sm(min(60 * MPH + 0.03 * i, tgt + 0.2), 65 * KPH)   # the car accelerates through the target
      planner.update(sm)
      v = sm['carState'].vEgo
      passed, x = rec.calls[-1]
      e = planner.setspeed_ease
      if e.v_ease == planner.output_v_target:
        seen_after = seen_window or seen_after
        self.assertEqual(passed, planner.output_v_target)                      # outside: upstream's law, untouched
      else:
        seen_window = True
        ve = e.v_ease
        assert ve is not None
        self.assertLess(ve, planner.output_v_target)
        self.assertAlmostEqual(passed - x, min(ve - v, planner.output_v_target - x), delta=1e-9)
    self.assertTrue(seen_window and seen_after)


class TestUntouchedOutsideWindows(EasedTestCase):
  """no recent press => the planner is the B8 planner bit for bit (set speed hold, above it, inactive, override, launch, merge)"""

  def _pair(self, seq, init_v):
    eased, ref = make_planner(init_v), make_planner(init_v)
    for i, kw in enumerate(seq):
      eased.update(planner_sm(**kw))
      with mock.patch.object(sp_lp, 'law_reference_speed', identity):
        ref.update(planner_sm(**kw))
      self.assertEqual(eased.setspeed_ease.v_ease, ref.setspeed_ease.v_ease, i)
      self.assertEqual(eased.a_cruise, ref.a_cruise, (i, kw))
      self.assertEqual(float(eased.output_a_target), float(ref.output_a_target), (i, kw))
      self.assertEqual(eased.v_desired_filter.x, ref.v_desired_filter.x, (i, kw))
    return eased

  def test_hold_at_and_above_the_set_speed(self):
    # within 0.25 m/s below the set speed the leash (>= 0.33 m/s at 60 mph, standard) never binds: no window at all. The
    # first frames sit a little ABOVE the set speed: the ease arms its ramp at min(vEgo, target), and a vEgo a hair below the
    # target (vEgo and vCruise are Float32 on the wire) would open a real, if tiny, window on the very first frame
    rng = np.random.default_rng(6)
    v0 = 60 * MPH
    seq = [dict(v_ego=v0 + 0.05, v_cruise_kph=60 * KPH) for _ in range(10)]
    seq += [dict(v_ego=v0 + float(rng.uniform(-0.25, 0.6)), v_cruise_kph=60 * KPH) for _ in range(300)]
    seq += [dict(v_ego=v0 + 2.0 + float(rng.uniform(-0.1, 0.1)), v_cruise_kph=60 * KPH) for _ in range(100)]  # above it
    e = self._pair(seq, v0)
    self.assertIsNone(e.setspeed_ease._down_target)

  def test_inactive_override_launch_merge_pass_through(self):
    seq = [dict(v_ego=20., v_cruise_kph=100., lcs=LongCtrlState.off) for _ in range(30)]
    seq += [dict(v_ego=20., v_cruise_kph=100., override=True) for _ in range(30)]
    seq += [dict(v_ego=1.0 + 0.05 * i, v_cruise_kph=60.) for i in range(40)]                    # a launch from a crawl
    seq += [dict(v_ego=13., v_cruise_kph=120., car_limit=70 * MPH) for _ in range(40)]          # on-ramp merge window
    self._pair(seq, 20.)


class TestWindowBoundaries(EasedTestCase):
  def test_coast_window_edges(self):
    # set 60 -> 55 mph, the car coasts down through 55: the window opens on the press frame and closes the frame the car
    # reaches the latched target; outside it the law gets the target itself
    v0 = 60 * MPH
    planner = make_planner(v0)
    settle(planner, v0, 60 * KPH)
    planner.v_desired_filter.x = v0 + 0.3
    rec = Recorder(self)
    states = []
    floor = 55 * MPH - 0.2                          # settles 0.2 m/s under the new set speed: inside the leash, no UP window
    for i in range(200):
      sm = planner_sm(max(v0 - 0.02 * i, floor), 55 * KPH)   # an engine-brake coast at 0.4 m/s^2
      planner.update(sm)
      v = sm['carState'].vEgo                       # what the planner read (Float32 on the wire)
      passed, x = rec.calls[-1]
      e = planner.setspeed_ease
      coasting = e._down_target is not None
      states.append(coasting)
      if coasting:
        self.assertGreater(v, e._down_target)
        self.assertTrue(e.v_ease is not None and e.v_ease > planner.output_v_target, i)
        self.assertEqual(passed - x, 0.0, i)
      else:
        self.assertLessEqual(v, planner.output_v_target, i)
        self.assertEqual(e.v_ease, planner.output_v_target, i)
        self.assertEqual(passed, planner.output_v_target, i)
    self.assertTrue(states[0])                      # opened on the press frame
    self.assertFalse(states[-1])                    # closed once the car reached the new set speed
    first_off = states.index(False)
    self.assertTrue(all(states[:first_off]) and not any(states[first_off:]))


class TestHazardDuringTheCoast(EasedTestCase):
  """2026-12-29 (review finding H2), closed loop through the REAL planner: 70 mph, one DOWN press, and 0.5 s later something
  needs the car slower. The coast used to hold the cruise request at 0 until the car had reached the pressed speed by itself:
  first ask <= -0.5 after 7.65 s instead of 0.65 s, and never on a descent the car does not slow on at zero pedal."""
  COAST = -0.30                                      # m/s^2 at zero pedal, flat road (the module's measured coast)
  DESCENT = +0.02                                    # a grade that holds the speed

  def _drive(self, sets, hazard=None, coast=COAST, seconds=12., curve=45 * MPH):
    """sets = [(time, set speed mph)]; hazard at 0.5 s: 'force' (driver monitoring) or 'curve' (SCC-Map's target)"""
    v = 70 * MPH
    planner = make_planner(v)
    settle(planner, v, 70 * KPH)
    out = []
    for i in range(int(round(seconds / DT_MDL))):
      t = i * DT_MDL
      sm = planner_sm(v, [mph for at, mph in sets if t >= at - 1e-6][-1] * KPH)
      on = hazard is not None and t >= 0.5 - 1e-6
      if on and hazard == 'force':
        sm['controlsState'].forceDecel = True
      if on and hazard == 'curve':
        scc_update = planner.scc.update

        def with_curve(*a, _update=scc_update, **k):
          _update(*a, **k)
          planner.scc.map.output_v_target = curve
        with mock.patch.object(planner.scc, 'update', side_effect=with_curve):
          planner.update(sm)
      else:
        planner.update(sm)
      a = float(planner.output_a_target)
      out.append((t, v, a))
      v = max(0., v + (coast if a == 0. else min(a, coast) if a < 0. else a) * DT_MDL)   # the car follows the ask
    return out

  @staticmethod
  def _first_brake(run, ask=-0.45):
    return next((t for t, _, a in run if a <= ask), None)

  def test_control_one_press_still_coasts(self):
    run = self._drive([(0., 65)], seconds=6.)
    self.assertTrue(all(a == 0. for t, _, a in run if t >= 0.5), "no hazard: nothing but the coast")

  def test_a_forced_stop_or_a_curve_brakes_as_if_nobody_had_pressed(self):
    for hazard in ('force', 'curve'):
      for coast in (self.COAST, self.DESCENT):
        with self.subTest(hazard=hazard, coast=coast):
          ref = self._first_brake(self._drive([(0., 70)], hazard, coast))
          got = self._first_brake(self._drive([(0., 65)], hazard, coast))
          self.assertIsNotNone(ref)
          self.assertIsNotNone(got, "the coast hid the hazard for the whole run")
          self.assertLessEqual(abs(got - ref), 0.1 + 1e-6, (got, ref))
          self.assertLess(got, 1.5)

  def test_a_forced_stop_stops_the_car_on_a_descent(self):
    pressed = self._drive([(0., 65)], 'force', self.DESCENT, seconds=40.)
    self.assertLess(pressed[-1][1], 1.0)                                       # was still doing 71 mph

  def test_presses_one_after_the_other_are_obeyed(self):
    # 5 mph taps 0.4 s apart: the second one ends the coast of the first, and no later one (the odd ones!) starts another
    for n in (2, 3, 4, 5):
      for coast in (self.COAST, self.DESCENT):
        with self.subTest(taps=n, coast=coast):
          run = self._drive([(0.4 * k, 65 - 5 * k) for k in range(n)], coast=coast, seconds=25.)
          first = self._first_brake(run, -0.3)
          self.assertIsNotNone(first)
          self.assertLess(first, 1.0)
          until = next((t for t, v, _ in run if v <= (70 - 5 * n + 1.5) * MPH), run[-1][0])
          self.assertTrue(all(a <= -0.3 for t, _, a in run if first <= t < until), "braking all the way, no coast in between")
          self.assertLess(run[-1][1], max(70 - 5 * n + 1.5, 47.) * MPH)


def leash_bound(planner, personality, v):
  e = planner.setspeed_ease
  return se.get_rate(personality, v) * se.bump_rate_scale(e._bump) * se.LEASH_S


class TestS5TReferenceCases(EasedTestCase):
  """Lane S5T's extra reference cases (PM note 2026-12-08 02:40; s5t/out/t3_setspeed_{b6,c2}.txt, re-measured by lane S1D on one
  harness): with the planner built at the car's speed, B6's eased cruise candidate sits ON its leash bound after a held UP press
  and is 0.0 while the car outruns the ramp; S1B (the request taken from x) asked less in the first (0.31 / 0.155 / 0.31 /
  0.2242) and up to 0.66 in the second. Row 182 must give B6's values."""

  def test_held_up_press_sits_on_b6s_leash_bound(self):
    # B6 a_cruise after 40 frames: 45 mph relaxed +10: 0.6727; 60 mph standard +5: 0.3363; +10: 0.6726 (= the bound each time)
    for v_mph, personality, bump in ((45, P.relaxed, 10), (60, P.standard, 5), (60, P.standard, 10)):
      with self.subTest(v_mph=v_mph, bump=bump):
        v = v_mph * MPH
        planner = make_planner(v)
        settle(planner, v, v_mph * KPH, n=5, personality=personality)
        settle(planner, v, (v_mph + bump) * KPH, n=40, personality=personality)
        bound = leash_bound(planner, personality, v)
        self.assertGreater(planner.v_desired_filter.x - v, 0.15)   # the plan's speed has run ahead of the car's
        self.assertAlmostEqual(planner.a_cruise, bound, delta=1e-3)
        self.assertLessEqual(planner.a_cruise, bound + 1e-6)

  def test_eased_control_input_sits_on_the_bound(self):
    # test_setspeed_ease.py's control input WITH the ease (45 -> 55 mph relaxed, 300 frames): B6 0.6727 = the bound, S1B 0.2242
    v = 45 * MPH
    planner = make_planner(v)
    settle(planner, v, 45 * KPH, n=5, personality=P.relaxed)
    settle(planner, v, 55 * KPH, n=300, personality=P.relaxed)
    self.assertAlmostEqual(planner.a_cruise, leash_bound(planner, P.relaxed, v), delta=1e-3)

  def test_car_outrunning_the_ramp_is_not_pushed(self):
    # +10 mph at 45 mph, then the car accelerates at 1.0 m/s^2 for 3 s (faster than the ramp): the ease's request is 0 (its
    # ramp is floored at the car), so B6's candidate is 0.0 from frame 10 on; S1B's rose to 0.66 (the plan lags the car)
    v = 45 * MPH
    planner = make_planner(v)
    settle(planner, v, 45 * KPH, n=5)
    worst = 0.
    for i in range(60):
      planner.update(planner_sm(v, 55 * KPH))
      if i >= 10:
        worst = max(worst, abs(float(planner.a_cruise)))
      v += 1.0 * DT_MDL
    self.assertLess(planner.v_desired_filter.x, v - 0.3)            # the plan's speed lags the car's
    self.assertLessEqual(worst, 1e-6)

"""
Tests for the fork's soft speed cap (sunnypilot/fork/soft_speed_cap.py, param SpeedLimitSoftCap): the rule alone, then through the real
SpeedLimitResolver and LongitudinalPlanner with the settings and messages the car has, up to the messages the planner publishes.

Owner, 2026-12-30: the set speed is the hard cap; under it, the posted limit plus his offset (10 mph), for all aspects of the drive:
every source of a speed, everything that asks for an acceleration, every mode, no way around it.
"""
import math
from unittest import mock

import numpy as np

from openpilot.cereal import custom, log, messaging
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.fork.soft_speed_cap import PARAM, SoftSpeedCap
from openpilot.sunnypilot.fork.tests.test_lead_closing import make_planner, planner_sm
from openpilot.sunnypilot.fork.tests.test_planner_log_fields import FakePM, FakeSM
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode, OffsetType, Policy

MPH = 0.44704
DT = 0.05
Source = custom.LongitudinalPlanSP.LongitudinalPlanSource
Personality = log.LongitudinalPersonality


class FakeParams:
  def __init__(self, enabled=True, unknown=False):
    self.enabled, self.unknown = enabled, unknown

  def get_bool(self, key):
    assert key == PARAM           # its own switch and nothing else
    if self.unknown:
      raise UnknownKeyName(key)
    return self.enabled


class TestSoftSpeedCap(OpenpilotTestCase):
  def test_the_lower_of_the_two(self):
    c = SoftSpeedCap(FakeParams())
    self.assertEqual(c.update(30., 20., True), 20.)
    self.assertEqual(c.update(15., 20., True), 15.)
    self.assertEqual(c.update(0., 20., True), 0.)       # a forced stop zeroes the set speed first

  def test_without_a_limit_the_set_speed(self):
    c = SoftSpeedCap(FakeParams())
    self.assertEqual(c.update(30., 20., False), 30.)    # none posted now; 20 is the last one known
    for limit in (0., -4.5, math.nan):                  # 30 mph with an offset of -30 or more, or no number
      with self.subTest(limit=limit):
        self.assertEqual(c.update(30., limit, True), 30.)

  def test_off(self):
    for params in (FakeParams(enabled=False), FakeParams(unknown=True)):
      with self.subTest(**vars(params)):
        self.assertEqual(SoftSpeedCap(params).update(30., 20., True), 30.)

  def test_a_read_that_fails_on_the_way_does_not_open_it(self):
    params = FakeParams()
    c = SoftSpeedCap(params)
    c.update(30., 20., True)
    params.unknown = True
    self.assertEqual({c.update(30., 20., True) for _ in range(200)}, {20.})

  def test_can_only_lower(self):
    """The hard cap: whatever comes in, never above the set speed."""
    rng = np.random.default_rng(1)
    c = SoftSpeedCap(FakeParams())
    for _ in range(2000):
      v_set, limit = float(rng.uniform(0., 40.)), float(rng.choice([rng.uniform(-10., 60.), math.nan, math.inf]))
      self.assertLessEqual(c.update(v_set, limit, bool(rng.random() < .8)), v_set)


def step(p, sm) -> tuple[float, float]:
  """One planner frame as the car gets it: (longitudinalPlanSP.vTarget in mph, longitudinalPlan.aTarget)"""
  sm, pm = FakeSM(sm), FakePM()
  p.update(sm)
  p.publish(sm, pm)
  sent = {name: messaging.log_from_bytes(msg) for name, msg in pm.sent.items()}
  return sent['longitudinalPlanSP'].longitudinalPlanSP.vTarget / MPH, sent['longitudinalPlan'].longitudinalPlan.aTarget


class TestDefaults(OpenpilotTestCase):
  def test_on_and_ten_over(self):
    """No speed limit setting ever touched: on, and 10 mph over the limit, or 10 km/h where the car shows km/h."""
    params = Params()
    self.assertIs(params.get_default_value(PARAM), True)
    params.put_bool(PARAM, True, block=True)            # as the manager does at boot with every default that is not stored yet
    for metric, want in ((False, 45.), (True, 35. + 10 / 1.609344)):
      with self.subTest(metric=metric):
        params.put_bool('IsMetric', metric, block=True)
        self.assertAlmostEqual(step(make_planner(), TestInThePlanner._sm(70, 35))[0], want, places=2)


class TestInThePlanner(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.params = Params()
    for key, value in (('SpeedLimitMode', Mode.warning), ('SpeedLimitPolicy', Policy.car_state_priority),
                       ('SpeedLimitOffsetType', OffsetType.fixed), ('SpeedLimitValueOffset', 10), ('CustomAccShortPressIncrement', 5)):
      self.params.put(key, int(value), block=True)
    for key in (PARAM, 'CustomAccIncrementsEnabled'):   # the second: the set-speed ease runs, as on the owner's car
      self.params.put_bool(key, True, block=True)

  @staticmethod
  def _sm(set_mph, limit_mph, v_mph=38., desired=1.0, lead=None, personality=Personality.standard, drive_mode=1, road='urban'):
    """lead: (distance m, vRel m/s)"""
    sm = planner_sm(v_mph * MPH, desired, *(lead or (0., 0.)), v_cruise_kph=set_mph * 1.609344, lead_present=lead is not None)
    sm['carStateSP'].speedLimit = limit_mph * MPH
    sm['carStateSP'].driveMode = drive_mode
    sm['selfdriveState'].personality = personality
    sm['liveMapDataSP'].roadType = road
    return sm

  def _target(self, set_mph, limit_mph) -> float:
    return step(make_planner(), self._sm(set_mph, limit_mph))[0]

  def test_set_speed_or_limit_plus_ten(self):
    for set_mph, limit_mph, want in ((70, 35, 45), (70, 55, 65), (46, 35, 45), (45, 35, 45), (44, 35, 44), (30, 35, 30), (80, 70, 80), (70, 0, 70)):
      with self.subTest(set=set_mph, limit=limit_mph):
        self.assertAlmostEqual(self._target(set_mph, limit_mph), want, places=2)

  def test_the_offset_is_the_speed_limit_pages(self):
    for kind, value, metric, want in ((OffsetType.off, 10, False, 35.), (OffsetType.fixed, 5, False, 40.), (OffsetType.fixed, -5, False, 30.),
                                      (OffsetType.percentage, 20, False, 42.), (OffsetType.fixed, 10, True, 35. + 10 / 1.609344)):
      with self.subTest(kind=kind.name, value=value, metric=metric):
        self.params.put('SpeedLimitOffsetType', int(kind), block=True)
        self.params.put('SpeedLimitValueOffset', value, block=True)
        self.params.put_bool('IsMetric', metric, block=True)
        self.assertAlmostEqual(self._target(70, 35), want, places=2)

  def test_its_own_switch_is_the_only_one(self):
    for on, want in ((True, 45), (False, 70)):
      self.params.put_bool(PARAM, on, block=True)
      for mode in (Mode.off, Mode.information, Mode.warning):   # Assist (where it is a speed of its own): test_every_source, test_every_mode
        with self.subTest(on=on, mode=mode.name):
          self.params.put('SpeedLimitMode', int(mode), block=True)
          self.assertAlmostEqual(self._target(70, 35), want, places=2)

  def test_a_limit_that_is_gone_does_not_hold_the_car_back(self):
    p = make_planner()
    for _ in range(20):
      v, _ = step(p, self._sm(70, 35))
    self.assertAlmostEqual(v, 45, places=2)
    v, _ = step(p, self._sm(70, 0))
    self.assertAlmostEqual(p.resolver.speed_limit_last / MPH, 35, places=2)   # still remembered, for Speed Limit Assist
    self.assertAlmostEqual(v, 70, places=2)

  def test_every_source_of_a_speed(self):
    """Curves (vision, map) and Speed Limit Assist: one that wants more than the cap gets the cap, one that wants less still wins."""
    for name, source in (('vision', Source.sccVision), ('map', Source.sccMap), ('assist', Source.speedLimitAssist)):
      for wants, want, by in ((60, 45, Source.cruise), (40, 40, source)):
        with self.subTest(name=name, wants=wants):
          p = make_planner()
          with mock.patch.object(p.scc, 'update'), mock.patch.object(p.sla, 'update'):
            (p.sla if name == 'assist' else getattr(p.scc, name)).output_v_target = wants * MPH
            v, _ = step(p, self._sm(70, 35))
          self.assertAlmostEqual(v, want, places=2)
          self.assertEqual(p.source, by)

  def test_a_curve_is_weighed_against_it(self):
    """A map curve for 50 mph slows nothing down at a cap of 45: it does not say it does."""
    self.params.put_bool('SmartCruiseControlMap', True, block=True)
    for curve_mph, active in ((50, False), (40, True)):
      with self.subTest(curve=curve_mph):
        p = make_planner()
        with mock.patch.object(p.scc.map, 'update_calculations'):
          p.scc.map.v_target = curve_mph * MPH
          for _ in range(3):
            v, _ = step(p, self._sm(70, 35))
        self.assertEqual(p.scc.map.is_active, active)
        self.assertAlmostEqual(v, min(curve_mph, 45), places=2)

  def test_a_forced_stop_wins(self):
    p = make_planner()
    sm = self._sm(70, 35)
    sm['controlsState'].forceDecel = True
    self.assertEqual(step(p, sm)[0], 0.)

  def test_everything_that_asks_for_an_acceleration(self):
    """The driving model, the lead MPC behind a car that pulls away, and closing a wide gap have no speed target: 1 mph above the cap
    none of them gets any throttle, 1 mph below it all of them do."""
    for who, desired, lead, asks_for_it in (('model', 2., None, lambda p: p._log_e2e_final), ('lead', 2., (60., 10.), lambda p: p.launch_style.log_mpc),
                                            ('gap', 2., (70., 0.), lambda p: p.no_close.gap_accel)):
      for v_mph in (44., 46.):
        with self.subTest(who=who, v_mph=v_mph):
          p = make_planner(v0=v_mph * MPH)
          for _ in range(60):
            _, ask = step(p, self._sm(70, 35, v_mph, desired, lead))
          self.assertGreater(asks_for_it(p), 0.3)       # premise: it does ask
          (self.assertGreater if v_mph < 45 else self.assertLess)(ask, 0.)
          if v_mph > 45:
            self.assertEqual(p.mpc.source, log.LongitudinalPlan.LongitudinalPlanSource.cruise)   # and the log says what held it

  def test_no_later_stage_can_lift_the_ask(self):
    """Whatever comes behind the min() over the asks, now or after a later change."""
    for owner, name, lifted in (('no_close', 'update', 2.), ('min_gap_floor', 'apply', 2.), ('stop_hold', 'ask', 2.),
                                (None, '_nolead_stop_hold_step', (False, 2.))):
      with self.subTest(stage=f'{owner}.{name}'):
        p = make_planner(v0=46. * MPH)
        p.nolead_stop_hold.enabled = owner is None
        with mock.patch.object(getattr(p, owner) if owner else p, name, return_value=lifted):
          for _ in range(60):
            _, ask = step(p, self._sm(70, 35, 46.))
        self.assertLess(ask, 0.)
        self.assertAlmostEqual(ask, p.a_cruise, places=6)

  def test_the_switch_works_mid_drive(self):
    p = make_planner()
    self.assertAlmostEqual(step(p, self._sm(70, 35))[0], 45, places=2)
    self.params.put_bool(PARAM, False, block=True)
    for _ in range(61):       # read every 3 s
      v, _ = step(p, self._sm(70, 35))
    self.assertAlmostEqual(v, 70, places=2)

  def _drive(self, speeds, v_mph, **kw):
    """A car that does what it is asked. speeds: (set speed, posted limit) of every frame -> its speed (mph) and the ask, frame by frame"""
    p = make_planner(v0=v_mph * MPH)
    v, out, asks = v_mph, [], []
    for set_mph, limit_mph in speeds:
      asks.append(step(p, self._sm(set_mph, limit_mph, v, **kw))[1])
      v = max(0., v + asks[-1] * DT / MPH)
      out.append(v)
    return np.array(out), np.array(asks)

  def test_every_mode(self):
    """From a standstill, the model asking for 2 m/s^2: up to the cap and never past it, for every personality with every Speed Limit
    setting, spread over the drive modes and a town road or a highway (where the merge gate passes the target on without the ease)."""
    cases = [(personality, mode) for personality in (Personality.aggressive, Personality.standard, Personality.relaxed) for mode in Mode]
    for i, (personality, mode) in enumerate(cases):
      drive_mode, road = (1, 2, 3, 6, 7, 0)[i % 6], ('urban', 'highway')[i // 6]
      with self.subTest(personality=str(personality), speed_limit=mode.name, drive_mode=drive_mode, road=road):
        self.params.put('SpeedLimitMode', int(mode), block=True)
        speeds, _ = self._drive([(80, 25)] * 400, 0., desired=2., personality=personality, drive_mode=drive_mode, road=road)
        self.assertLess(speeds.max(), 35.3)
        self.assertGreater(speeds[-1], 34.)

  def test_it_drives_like_a_set_speed_of_that_value(self):
    """Not only as fast, also as hard. On a highway-class road too, where the merge gate drops the ease for the speed the car is to reach."""
    for road in ('urban', 'highway'):
      for personality in (Personality.aggressive, Personality.standard, Personality.relaxed):
        with self.subTest(road=road, personality=str(personality)):
          by_cap, by_set_speed = (self._drive([(set_mph, 35)] * 300, 20., desired=2., personality=personality, road=road)[1] for set_mph in (80, 45))
          np.testing.assert_allclose(by_cap, by_set_speed, atol=1e-4)

  def test_the_hard_cap_holds_as_before(self):
    self.assertLess(self._drive([(50, 55)] * 800, 40.)[0].max(), 50.3)
    self.assertGreater(self._drive([(70, 0)] * 800, 40.)[0].max(), 60.)   # no limit posted: on to the set speed

  def test_a_faster_car_ahead_does_not_pull_it_past(self):
    """Limit 50, a car 3 s ahead doing 63.5 mph: the car speeds up behind it, to 60."""
    p = make_planner(v0=55. * MPH)
    v, d, speeds = 55., 3. * 55. * MPH, []
    for _ in range(600):
      v += step(p, self._sm(80, 50, v, desired=2., lead=(d, (63.5 - v) * MPH)))[1] * DT / MPH
      d += (63.5 - v) * MPH * DT
      speeds.append(v)
    self.assertLess(max(speeds), 60.3)
    self.assertGreater(speeds[-1], 59.)

  def test_a_limit_that_drops_is_a_set_speed_that_drops(self):
    """The same asks, frame for frame. So the throttle goes at the cruise law's jerk limit and the braking is gentle."""
    speeds, asks = self._drive([(70, 65)] * 60 + [(70, 35)] * 600, 55., desired=2.)
    _, by_set_speed = self._drive([(70, 65)] * 60 + [(45, 65)] * 600, 55., desired=2.)
    np.testing.assert_allclose(asks, by_set_speed, atol=1e-5)      # float32: 35 mph + 10 mph is not quite 45 mph
    self.assertGreater(asks[59], 0.3)                              # it was speeding up when the limit dropped
    self.assertLess(np.flatnonzero(asks[60:] > 0.).max() * DT, 1.)
    self.assertGreaterEqual(asks.min(), -0.5 - 1e-6)
    self.assertAlmostEqual(speeds[-1], 45., delta=.5)
    self.assertGreater(speeds.min(), 44.)

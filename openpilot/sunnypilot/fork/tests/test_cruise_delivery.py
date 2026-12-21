"""
Fork (0063, switch file /data/cruise_delivery_map, default OFF): the planner half of the cruise delivery lane.

With the lane ON (read once, from CarParamsSP.cruiseDeliveryMap - the flag the car layer set from the file) the planner builds
GasTrim forced off and caps a positive ask at what the refitted pedal map delivers at the 0.35 pedal cap
(cruise_delivery_ceiling, NORMAL drive mode only). Exercised through the REAL LongitudinalPlanner.update path (MPC,
cruise, e2e gate, turn limit, AccelBoost, min(), no_close, the trim) in lock-step OFF vs ON on identical inputs.
"""
from unittest import mock

import numpy as np

from openpilot.cereal import custom, log
import openpilot.cereal.messaging as messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.modeld.constants import ModelConstants
import openpilot.selfdrive.controls.lib.longitudinal_planner as lp
from openpilot.sunnypilot.fork import gas_trim as gt
from openpilot.sunnypilot.fork import no_close as nc
from opendbc.sunnypilot.car.hyundai.cruise_delivery import cruise_delivery_ceiling

T = np.array(ModelConstants.T_IDXS)


class FakeParams:
  def __init__(self, vals):
    self.vals = vals

  def get_bool(self, key):
    if key not in self.vals:
      raise KeyError(key)
    return self.vals[key]


def make_planner(cruise, no_close=True, cp_sp_capnp=False, field=True):
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.values import CAR
  CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  CP.openpilotLongitudinalControl = True
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HONDA_CIVIC)
  if field:
    CP_SP.cruiseDeliveryMap = bool(cruise)
  if cp_sp_capnp:
    CP_SP = convert_to_capnp(CP_SP).as_reader()      # the plannerd path: CarParamsSP read back from its capnp bytes
  p = lp.LongitudinalPlanner(CP, CP_SP, init_v=20.)
  # the deployed trim (DEFAULT_ON + A/B) with a params double, so the OFF arm really trims and the ON arm must not
  p.gas_trim = gt.GasTrim(params=FakeParams({gt.PARAM: False, gt.PARAM_AB: False}), kill_file=None, ab_start_bit=0,
                          forced_off=p.cruise_delivery)
  p.no_close = nc.NoCloseCap(params=FakeParams({nc.PARAM: no_close}))
  return p


def planner_sm(v_ego, desired_accel, v_cruise_kph=200., lead=None, drive_mode=1, a_ego=0.):
  N = len(T)
  msgs = {k: messaging.new_message(k) for k in ('modelV2', 'carState', 'carControl', 'controlsState', 'selfdriveState',
                                                'radarState', 'liveMapDataSP', 'vehicleParameters', 'carStateSP',
                                                'gpsLocation', 'gpsLocationExternal', 'selfdriveStateSP')}
  md = msgs['modelV2'].modelV2
  plan_v = np.full(N, float(v_ego)) + float(desired_accel) * T
  md.position.x = [float(x) for x in np.cumsum(plan_v) * 0.1]
  md.position.t = [float(t) for t in T]
  md.velocity.x = [float(v) for v in plan_v]
  md.orientationRate.z = [0.] * N
  md.action.desiredAcceleration = float(desired_accel)
  md.meta.disengagePredictions.gasPressProbs = [1.] * 6
  cs = msgs['carState'].carState
  cs.vEgo = float(v_ego)
  cs.aEgo = float(a_ego)
  cs.vCruise = float(v_cruise_kph)
  cs.vCruiseCluster = float(v_cruise_kph)
  msgs['carControl'].carControl.enabled = True
  msgs['carControl'].carControl.orientationNED = [0., 0., 0.]
  msgs['controlsState'].controlsState.longControlState = LongCtrlState.pid
  sd = msgs['selfdriveState'].selfdriveState
  sd.enabled = True
  sd.personality = log.LongitudinalPersonality.standard
  msgs['carStateSP'].carStateSP.driveMode = int(drive_mode)
  if lead is not None:
    d_rel, v_lead = lead
    l1 = msgs['radarState'].radarState.leadOne
    l1.present = True
    l1.dRel = float(d_rel)
    l1.vLead = float(v_lead)
    l1.vRel = float(v_lead - v_ego)
    l1.vLeadK = float(v_lead)
    l1.aLeadTau = 1.5
    l1.modelProb = 1.0
  return {k: getattr(m, k) for k, m in msgs.items()}


def lockstep(frames, **kw):
  on, off = make_planner(True, **kw), make_planner(False, **kw)
  rec = {"on": [], "off": [], "nc_on": [], "nc_off": [], "trim_on": [], "trim_off": [], "pre_on": [], "pre_off": []}
  for f in frames:
    sm = planner_sm(**f)
    on.update(sm)
    off.update(sm)
    rec["on"].append(float(on.output_a_target))
    rec["off"].append(float(off.output_a_target))
    rec["nc_on"].append((float(on.no_close.factor), bool(on.no_close.applies), bool(on.no_close.closing)))
    rec["nc_off"].append((float(off.no_close.factor), bool(off.no_close.applies), bool(off.no_close.closing)))
    rec["trim_on"].append(float(on.gas_trim.applied))
    rec["trim_off"].append(float(off.gas_trim.applied))
    rec["pre_on"].append(float(on._log_pre_cap))
    rec["pre_off"].append(float(off._log_pre_cap))
  return {k: (np.array(v) if k[:2] != "nc" else v) for k, v in rec.items()}


class _RngNeutral(OpenpilotTestCase):
  """Every LongitudinalPlanner draws GasTrim's random A/B start bit from numpy's GLOBAL generator. Restore that state
  after each test here, so adding this file cannot reorder the arms other planner tests draw later in the same process
  (test_planner_earlier's lock-step pair compares two planners whose trims must land on the same arm)."""

  def setUp(self):
    super().setUp()
    self._np_rng_state = np.random.get_state()  # noqa: NPY002  (GasTrim draws from the LEGACY global generator)

  def tearDown(self):
    np.random.set_state(self._np_rng_state)  # noqa: NPY002
    super().tearDown()


class TestCruiseDeliveryFlag(_RngNeutral):
  def test_flag_read_from_carparamssp(self):
    from opendbc.car.honda.interface import CarInterface
    from opendbc.car.honda.values import CAR
    for capnp in (False, True):
      for flag in (True, False):
        CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
        CP.openpilotLongitudinalControl = True
        CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HONDA_CIVIC)
        CP_SP.cruiseDeliveryMap = flag
        if capnp:
          CP_SP = convert_to_capnp(CP_SP).as_reader()
        p = lp.LongitudinalPlanner(CP, CP_SP, init_v=20.)
        self.assertIs(p.cruise_delivery, flag)
        self.assertIs(p.gas_trim._forced_off, flag)   # the planner's OWN trim is built forced off with the flag
    # the capnp field exists and round-trips (the plannerd path reads CarParamsSP from its bytes)
    for flag in (True, False):
      cp_sp = custom.CarParamsSP.new_message()
      cp_sp.cruiseDeliveryMap = flag
      self.assertIs(messaging.log_from_bytes(cp_sp.to_bytes(), custom.CarParamsSP).cruiseDeliveryMap, flag)
    self.assertFalse(custom.CarParamsSP.new_message().cruiseDeliveryMap)   # the schema default is OFF

  def test_old_carparamssp_without_the_field_is_off(self):
    class OldCPSP:   # a CarParamsSP from before the field: getattr must fall back to OFF, never raise
      pass
    from opendbc.car.honda.interface import CarInterface
    from opendbc.car.honda.values import CAR
    CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
    CP.openpilotLongitudinalControl = True
    p = lp.LongitudinalPlanner(CP, CarInterface.get_non_essential_params_sp(CP, CAR.HONDA_CIVIC), init_v=20.)
    self.assertFalse(p.cruise_delivery)
    self.assertFalse(bool(getattr(OldCPSP(), 'cruiseDeliveryMap', False)))


class TestGasTrimForcedOff(_RngNeutral):
  def test_forced_off_beats_the_param_and_the_default(self):
    t = gt.GasTrim(params=FakeParams({gt.PARAM: True, gt.PARAM_AB: True}), kill_file=None, forced_off=True)
    t.update_params()
    self.assertFalse(t.enabled)
    self.assertFalse(t.ab_enabled)
    for _ in range(400):
      self.assertEqual(t.update(0.5, 0.0, 25.0, False, True), 0.5)
    self.assertEqual(t.trim, 0.0)
    self.assertEqual(t.applied, 0.0)

  def test_not_forced_is_the_deployed_trim(self):
    t = gt.GasTrim(params=FakeParams({gt.PARAM: False, gt.PARAM_AB: False}), kill_file=None, ab_start_bit=0)
    t.update_params()
    self.assertTrue(t.enabled)                       # DEFAULT_ON, as deployed
    out = 0.0
    for _ in range(400):
      out = t.update(0.5, 0.0, 25.0, False, True)
    self.assertGreater(out, 0.5)


class TestPlannerCeiling(_RngNeutral):
  def test_trim_runs_off_and_never_on(self):
    r = lockstep([{'v_ego': 25., 'desired_accel': 0.3, 'v_cruise_kph': 95.}] * 200)
    self.assertGreater(r["trim_off"].max(), 0.05)     # the deployed trim does wind in on this input
    self.assertEqual(r["trim_on"].max(), 0.0)

  def test_positive_ask_capped_above_20_mps(self):
    for v in (21., 25., 29., 33.):
      on, off = make_planner(True), make_planner(False)
      off.gas_trim = gt.GasTrim(forced_off=True)       # isolate the ceiling: neither arm trims
      a_on, a_off = [], []
      for _ in range(120):
        sm = planner_sm(v, 1.5, v_cruise_kph=200.)
        on.update(sm)
        off.update(sm)
        a_on.append(float(on.output_a_target))
        a_off.append(float(off.output_a_target))
      a_on, a_off, cap = np.array(a_on), np.array(a_off), cruise_delivery_ceiling(v)
      self.assertLessEqual(a_on.max(), cap + 1e-9)
      self.assertTrue(np.all(a_on <= a_off + 1e-9))   # the ceiling only ever lowers the ask
      self.assertGreater(a_off.max(), cap + 0.05)      # ...and here it binds: the deployed planner asks more than the
      #                                                  map can deliver at the 0.35 cap
      self.assertGreater(a_on.max(), cap - 0.05)       # ...without cutting below it

  def test_no_change_below_19_mps_on_a_trim_free_ask(self):
    # below 19 m/s the ceiling is ACCEL_MAX and the trim never runs below V_MIN (10 m/s): byte-identical
    for v in (3., 8., 9.5):
      r = lockstep([{'v_ego': v, 'desired_accel': 1.2, 'v_cruise_kph': 200.}] * 80)
      np.testing.assert_array_equal(r["on"], r["off"])

  def test_negative_asks_identical(self):
    frames = [{'v_ego': 25., 'desired_accel': -1.0, 'v_cruise_kph': 60.}] * 100
    r = lockstep(frames)
    np.testing.assert_array_equal(r["on"], r["off"])

  def test_other_drive_modes_have_no_ceiling(self):
    for mode in (0, 2, 3, 7):
      on, off = make_planner(True), make_planner(False)
      off.gas_trim = gt.GasTrim(forced_off=True)       # isolate the ceiling: neither arm trims
      for _ in range(100):
        sm = planner_sm(25., 1.5, drive_mode=mode)
        on.update(sm)
        off.update(sm)
        self.assertEqual(float(on.output_a_target), float(off.output_a_target))

  def test_no_close_frame_set_identical(self):
    # a lead that closes, holds, pulls away and drops out: the cap's factor / gate are decided from the lead alone,
    # so they are identical on every frame with the ceiling on
    frames = []
    for k in range(400):
      v = 26.
      if k < 100:
        lead = (60. - 0.1 * k, 25.)          # closing
      elif k < 200:
        lead = (50., 26.)                     # holding
      elif k < 300:
        lead = (50. + 0.1 * (k - 200), 27.5)  # pulling away
      else:
        lead = None
      frames.append({'v_ego': v, 'desired_accel': 0.8, 'v_cruise_kph': 200., 'lead': lead})
    r = lockstep(frames)
    self.assertEqual(r["nc_on"], r["nc_off"])
    self.assertTrue(any(f < 1. for f, _, _ in r["nc_on"]) and any(f == 1. for f, _, _ in r["nc_on"]))
    self.assertTrue(any(a for _, a, _ in r["nc_on"]))


def bind_frames(n_bound, n_free, v=29.):
  """n_bound ticks the cruise candidate asks far above the ceiling (set speed 200 km/h, the model wants 1.5), then n_free
  ticks at the set speed with the model asking nothing."""
  return [(v, 1.5, 200.)] * n_bound + [(v, 0.0, v * 3.6)] * n_free


class TestCeilingBindLog(_RngNeutral):
  """review D2: the ceiling's binding is counted and logged (cloudlog 'cruise_delivery_ceiling', one event per ended
  episode, rate-limited), and the logging never changes the ask - with the lane OFF it is not even evaluated."""

  def _drive(self, frames, logger_raises=False):
    events = []

    def event(name, **kw):
      if logger_raises:
        raise RuntimeError("logger down")
      events.append((name, kw))
    on, off = make_planner(True), make_planner(False)
    off.gas_trim = gt.GasTrim(forced_off=True)
    out_on = []
    with mock.patch.object(lp, "cloudlog") as cl:
      cl.event.side_effect = event
      for v, a, vc in frames:
        sm = planner_sm(v, a, v_cruise_kph=vc)
        on.update(sm)
        off.update(sm)
        out_on.append(float(on.output_a_target))
    return on, off, events, np.array(out_on)

  def test_one_episode_is_counted_and_logged_once(self):
    on, off, events, _ = self._drive(bind_frames(100, 40))
    self.assertGreater(on.cruise_ceiling_bound_ticks, 50)
    self.assertEqual(on.cruise_ceiling_episodes, 1)
    self.assertEqual(len(events), 1)
    name, kw = events[0]
    self.assertEqual(name, "cruise_delivery_ceiling")
    self.assertAlmostEqual(kw["bound_s"], on.cruise_ceiling_bound_ticks * 0.05, places=6)
    self.assertGreaterEqual(kw["span_s"], kw["bound_s"])
    self.assertAlmostEqual(kw["v0"], 29., places=2)
    self.assertGreater(kw["cut_max"], 0.)
    self.assertEqual((kw["episodes"], kw["suppressed"]), (1, 0))
    self.assertEqual((off.cruise_ceiling_bound_ticks, off.cruise_ceiling_episodes), (0, 0))   # OFF: never evaluated

  def test_episode_stays_open_until_a_second_unbound(self):
    on, _, events, _ = self._drive(bind_frames(100, 19))
    self.assertEqual((on.cruise_ceiling_episodes, len(events)), (0, 0))

  def test_rate_limited(self):
    # ~100 s of 1.5 s binds 1.25 s apart: every episode is counted, at most one event per 10 s is written, and the
    # suppressed ones are carried into the next event
    on, _, events, _ = self._drive(bind_frames(30, 25) * 36)
    self.assertGreaterEqual(on.cruise_ceiling_episodes, 30)
    self.assertLessEqual(len(events), 11)
    self.assertGreaterEqual(len(events), 5)
    self.assertEqual(len(events) + sum(kw["suppressed"] for _, kw in events) + on._ceil_suppressed,
                     on.cruise_ceiling_episodes)

  def test_logging_never_changes_the_ask(self):
    frames = bind_frames(60, 30) * 3
    _, _, _, ok = self._drive(frames)
    _, _, _, broken = self._drive(frames, logger_raises=True)
    np.testing.assert_array_equal(ok, broken)

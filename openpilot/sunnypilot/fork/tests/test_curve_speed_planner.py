"""
Fork (lane L1): CurveSpeedPreview through the REAL LongitudinalPlanner.update path (MPC, cruise, e2e gate, turn limit,
AccelBoost, min(), no_close, the later stages) on real capnp messages. OFF vs a planner whose curve stage is removed, in
lock-step: byte-identical. ON: the published ask is lowered on a curve ahead, never into the (-0.40, -0.30) gap by this
stage, the alert event is raised when the curve is too close, and SCC-V is forced off.
"""
import math

import numpy as np

from openpilot.cereal import custom, log
import openpilot.cereal.messaging as messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.modeld.constants import ModelConstants
import openpilot.selfdrive.controls.lib.longitudinal_planner as lp
from openpilot.sunnypilot.fork import curve_speed as cs

T = np.array(ModelConstants.T_IDXS)
EventNameSP = custom.OnroadEventSP.EventName


class Removed(cs.CurveSpeedPreview):
  """the base tree: no curve stage at all (the hook returns the ask object untouched and steps nothing)."""
  def __init__(self):
    super().__init__(stage=0)

  def apply(self, sm, a_target, v_ego, active, events_sp=None):
    return a_target


class NoCloseOn:
  """NoCloseOnLead = 1 (as on the car), without touching the test HOME's params."""
  def get_bool(self, key):
    return True


def make_planner(stage, no_close_on=False):
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.values import CAR
  CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  CP.openpilotLongitudinalControl = True
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HONDA_CIVIC)
  p = lp.LongitudinalPlanner(CP, CP_SP, init_v=27.)
  if no_close_on:
    from openpilot.sunnypilot.fork.no_close import NoCloseCap
    p.no_close = NoCloseCap(params=NoCloseOn())
  if stage is None:
    p.curve_preview = Removed()
  else:
    p.curve_preview = cs.CurveSpeedPreview(stage=stage, scc_vision=p.scc.vision)
  return p


def planner_sm(v_ego, curve_at, kappa, length=150., desired_accel=0.0, lead=False, closing=0.0):
  N = len(T)
  msgs = {k: messaging.new_message(k) for k in ('modelV2', 'carState', 'carControl', 'controlsState', 'selfdriveState',
                                                'radarState', 'liveMapDataSP', 'vehicleParameters', 'carStateSP',
                                                'gpsLocation', 'gpsLocationExternal', 'selfdriveStateSP')}
  md = msgs['modelV2'].modelV2
  px = v_ego * T
  k = np.where((px >= curve_at) & (px <= curve_at + length), kappa, 0.0)
  md.position.x = [float(x) for x in px]
  md.position.t = [float(t) for t in T]
  md.velocity.x = [float(v_ego)] * N
  md.orientationRate.z = [float(x) for x in k * v_ego]
  md.action.desiredAcceleration = float(desired_accel)
  md.meta.disengagePredictions.gasPressProbs = [1.] * 6
  c = msgs['carState'].carState
  c.vEgo = float(v_ego)
  c.vCruise = 120.
  c.vCruiseCluster = 120.
  cc = msgs['carControl'].carControl
  cc.enabled = True
  cc.orientationNED = [0., 0., 0.]
  msgs['controlsState'].controlsState.longControlState = LongCtrlState.pid
  sd = msgs['selfdriveState'].selfdriveState
  sd.enabled = True
  sd.personality = log.LongitudinalPersonality.standard
  l1 = msgs['radarState'].radarState.leadOne
  l1.present = lead
  if lead:
    l1.dRel = 60.
    l1.vLead = float(v_ego - closing)
    l1.vLeadK = float(v_ego - closing)
    l1.vRel = float(-closing)
    l1.aLeadTau = 1.5
    l1.modelProb = 1.0
  return {k: getattr(m, k) for k, m in msgs.items()}


def lockstep(frames, stage_a, stage_b):
  a, b = make_planner(stage_a), make_planner(stage_b)
  out_a, out_b, ev_b = [], [], []
  for kw in frames:
    sm = planner_sm(**kw)
    a.update(sm)
    b.update(sm)
    out_a.append(float(a.output_a_target))
    out_b.append(float(b.output_a_target))
    ev_b.append(list(b.events_sp.events))
  return np.array(out_a), np.array(out_b), ev_b, a, b


def approach(v, d0, kappa, n, desired_accel=0.0, lead=False):
  """distance-indexed frames: the curve comes closer by v*dt each frame (open loop on speed)."""
  return [{'v_ego': v, 'curve_at': d0 - v * 0.05 * i, 'kappa': kappa, 'desired_accel': desired_accel, 'lead': lead}
          for i in range(n)]


class TestCurveSpeedThroughPlanner(OpenpilotTestCase):
  def test_off_is_byte_identical_to_no_stage(self):
    frames = approach(27., 260., 1. / 128., 120) + approach(20., 300., 0., 40) + approach(25., 200., 1. / 200., 60, lead=True)
    a_off, a_base, _, off, _ = lockstep(frames, 0, None)
    np.testing.assert_array_equal(a_off, a_base)
    self.assertFalse(off.curve_preview.enabled)
    self.assertEqual(off.curve_preview.state, cs.IDLE)        # OFF never steps the state machine

  def test_on_lowers_the_ask_and_never_into_the_gap(self):
    frames = approach(27., 230., 1. / 128., 100)
    a_base, a_on, _, _, on = lockstep(frames, None, 2)
    self.assertTrue(np.all(a_on <= a_base + 1e-9))          # min(): only ever lower
    self.assertLess(a_on.min(), -1.0)                        # real braking authority, not the -0.5 cruise floor
    self.assertGreaterEqual(a_on.min(), -1.5 - 1e-6)         # the stage-2 cap
    lowered = a_on < a_base - 1e-9
    gap = (a_on > cs.GAP_LO) & (a_on < cs.GAP_HI)
    self.assertFalse(np.any(lowered & gap))                  # every frame this stage set is outside the gap
    self.assertIn(on.curve_preview.state, (cs.BRAKING, cs.RELEASING, cs.ARMED))

  def test_stage_sits_after_the_no_close_cap(self):
    """with a lead the no_close cap acts on (a positive model ask held at 0): its decision state (factor, applies -- lead
    inputs only) is identical ON vs no stage on every frame; the stage never enters the cap's input (preCap is the plain
    min of MPC / cruise / e2e: on every frame the stage binds, preCap stays above the stage's value and the binding is
    measured against the cap's OUTPUT); the published ask never exceeds the cap's output (the cap survives). Across frames
    the planner's own feedback (MPC start accel = the previous published ask) does carry a lowered ask forward -- the same
    for every stage after the min()."""
    frames = [{**f, 'desired_accel': 0.6, 'closing': 1.0} for f in approach(25., 220., 1. / 140., 120, lead=True)]
    a, b = make_planner(None, no_close_on=True), make_planner(2, no_close_on=True)
    fac_a, fac_b, app_a, app_b, out_a, out_b, bind = ([] for _ in range(7))
    for kw in frames:
      sm = planner_sm(**kw)
      a.update(sm)
      b.update(sm)
      fac_a.append(float(a.no_close.factor))
      fac_b.append(float(b.no_close.factor))
      app_a.append(bool(a.no_close.applies))
      app_b.append(bool(b.no_close.applies))
      out_a.append(float(a.output_a_target))
      out_b.append(float(b.output_a_target))
      cap = b.curve_preview.output
      self.assertLessEqual(float(b.output_a_target), b._log_post_cap + 1e-9)   # never above the cap's output
      if cap < b._log_post_cap - 1e-9:
        bind.append(True)
        self.assertGreater(b._log_pre_cap, cap)              # the stage's value is not in the cap's input
        self.assertAlmostEqual(float(b.output_a_target), max(cap, -3.5), places=6)
    np.testing.assert_array_equal(fac_a, fac_b)
    self.assertEqual(app_a, app_b)
    self.assertTrue(any(app_a) and min(fac_a) < 1.0)         # the cap really acted in this scenario
    self.assertGreater(len(bind), 10)                         # and the stage really bound after it
    self.assertLess(min(out_b), min(out_a) - 0.3)

  def test_alert_event_when_the_curve_is_too_close(self):
    frames = approach(30., 110., 1. / 100., 30)
    _, _, ev, _, on = lockstep(frames, None, 1)
    self.assertTrue(any(EventNameSP.curveSpeedTooFast in e for e in ev))
    frames = approach(25., 250., 1. / 400., 60)              # a gentle curve: no alert
    _, _, ev, _, _ = lockstep(frames, None, 1)
    self.assertFalse(any(EventNameSP.curveSpeedTooFast in e for e in ev))

  def test_scc_vision_runs_below_the_entry_floor_and_yields_only_to_an_episode(self):
    """review D3, the real planner and the real SCC-V (its param forced on): at 12 m/s, below the stage's 15 m/s entry
    floor, SCC-V runs exactly as without the stage (same states incl. ENTERING, bit-identical ask); at 25 m/s it is
    disabled while the stage holds the curve and enabled again after the episode (never both, never neither)."""
    class ParamsOn:
      def get_bool(self, key):
        return True

    off, on = make_planner(0), make_planner(1)
    for p in (off, on):
      p.scc.vision.params = ParamsOn()
    states_off, states_on = [], []
    for kw in approach(12., 120., 1. / 40., 60):
      sm = planner_sm(**kw)
      off.update(sm)
      on.update(sm)
      states_off.append(int(off.scc.vision.state))
      states_on.append(int(on.scc.vision.state))
      self.assertEqual(float(off.output_a_target), float(on.output_a_target))
    self.assertEqual(states_off, states_on)
    VS = custom.LongitudinalPlanSP.SmartCruiseControl.VisionState
    self.assertIn(int(VS.entering), states_on)
    self.assertEqual(on.curve_preview.state, cs.IDLE)

    p = make_planner(1)
    p.scc.vision.params = ParamsOn()
    seen = []
    for kw in approach(25., 230., 1. / 128., 80) + approach(25., 400., 0., 260):
      p.update(planner_sm(**kw))
      seen.append((p.curve_preview.state, bool(p.scc.vision.enabled), p.curve_preview.sccv_suppress))
    held = [i for i, (st, _, _) in enumerate(seen) if st in (cs.ARMED, cs.BRAKING, cs.RELEASING, cs.RISE)]
    self.assertTrue(held)
    self.assertTrue(all(not seen[i][1] for i in held if i > held[0]))   # disabled from the frame after the arming
    self.assertEqual(p.curve_preview.state, cs.IDLE)
    self.assertTrue(seen[-1][1] and not seen[-1][2])                     # back after the episode
    # SCC-V is disabled only by the gate (its read lags the stage's decision by one frame) -- after its first param read
    self.assertTrue(all(en or sup or seen[i - 1][2] for i, (_, en, sup) in enumerate(seen) if i >= 2))
    # and the gate suppresses only while the stage holds the curve (never neither)
    for st, _, sup in seen:
      if sup:
        self.assertIn(st, (cs.ARMED, cs.BRAKING, cs.RELEASING, cs.RISE))

  def test_reset_planner_passes_through(self):
    frames = approach(27., 230., 1. / 128., 40)
    on = make_planner(2)
    for kw in frames:
      on.update(planner_sm(**kw))
    sm = planner_sm(27., 100., 1. / 128.)
    msg = messaging.new_message('controlsState')
    msg.controlsState.longControlState = LongCtrlState.off
    sm['controlsState'] = msg.controlsState
    on.update(sm)
    self.assertTrue(math.isinf(on.curve_preview.output))

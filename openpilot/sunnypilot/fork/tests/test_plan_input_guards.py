"""
S5T proposal (B8 sync): upstream's AccelBoost.update and the fork's model_plan_travel on degenerate / non-finite modelV2
plans. Every message is a real capnp Event decoded from its bytes, the way plannerd's SubMaster hands it over.

Unguarded (the B8 merge as-is): x filled with t empty raises (pycapnp: ZeroDivisionError on [-1] of an empty list), t[-1] == 0
raises (float division), and ONE non-finite plan value latches NaN into both AccelBoost filters until the planner resets: the
e2e candidate is NaN, min() drops it and a model-commanded brake turns into the MPC / cruise candidate (measured: -0.96 ->
+1.29 m/s^2). model_plan_travel raises on an empty capnp position.x, which upstream's own Maneuver harness sends.
"""
import math

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib import accel_boost as ab
from openpilot.selfdrive.controls.lib.longitudinal_planner import model_plan_travel
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.modeld_v2.fill_model_msg import fill_xyzt

T = [float(t) for t in ModelConstants.T_IDXS]
P = log.LongitudinalPersonality
PERSONALITIES = (P.relaxed, P.standard, P.aggressive)


def received(evt):
  return messaging.log_from_bytes(evt.to_bytes())


def model(x=None, t=None, prod_v=None, last=None):
  """prod_v: modeld_v2's own fill_xyzt with a float32 constant-speed plan (33 points, t = T_IDXS); last overrides x[-1]"""
  m = messaging.new_message('modelV2')
  if prod_v is not None:
    xs = (np.float32(prod_v) * np.array(T, dtype=np.float32)).astype(np.float32)
    if last is not None:
      xs[-1] = last
    z = np.zeros(len(T), dtype=np.float32)
    fill_xyzt(m.modelV2.position, ModelConstants.T_IDXS, xs, z, z)
  else:
    if x is not None:
      m.modelV2.position.x = [float(v) for v in x]
    if t is not None:
      m.modelV2.position.t = [float(v) for v in t]
  return received(m).modelV2


def sm_for(md, v_ego=15., personality=P.standard):
  cs = messaging.new_message('carState')
  cs.carState.vEgo = float(v_ego)
  sd = messaging.new_message('selfdriveState')
  sd.selfdriveState.personality = personality
  return {'modelV2': md, 'carState': cs.carState, 'selfdriveState': sd.selfdriveState}


class UnguardedAccelBoost(ab.AccelBoost):
  """upstream's update as merged into B8 (before the S5T guard): the reference for the bit-identity check"""
  def update(self, sm, output_a_target_e2e, curve_offset):
    bias, gain = ab.get_accel_boost(sm['selfdriveState'].personality)
    pos = sm['modelV2'].position
    plan_ahead = pos.x[-1] / pos.t[-1] - max(sm['carState'].vEgo, 1.0) if len(pos.x) else ab.PLAN_GATE[0]
    self.plan_ahead_filter.update(plan_ahead)
    gate = np.interp(self.plan_ahead_filter.x, ab.PLAN_GATE, [0.0, 1.0]) if curve_offset == 0.0 else 0.0
    self.bias_filter.x = min(self.bias_filter.x, bias * gate)
    self.bias_filter.update(bias * gate)
    gas_boost = gate * gain * max(output_a_target_e2e, 0.0)
    return output_a_target_e2e + gas_boost + self.bias_filter.x


class TestAccelBoostGuard(OpenpilotTestCase):
  def test_production_plans_are_bit_identical(self):
    rng = np.random.default_rng(20261208)
    g, u = ab.AccelBoost(), UnguardedAccelBoost()
    for i in range(3000):
      if i % 400 == 0:
        g.reset()
        u.reset()
      md = model(prod_v=float(rng.uniform(0., 40.)))
      sm = sm_for(md, v_ego=float(rng.uniform(0., 40.)), personality=PERSONALITIES[int(rng.integers(0, 3))])
      e2e = float(rng.uniform(-3., 2.))
      co = 0.0 if rng.random() < 0.8 else -0.1
      self.assertEqual(g.update(sm, e2e, co), u.update(sm, e2e, co), i)

  def test_degenerate_plans_do_not_raise(self):
    x33 = [15. * t for t in T]
    for label, md in (("x filled, t empty", model(x=x33)), ("t all zero", model(x=x33, t=[0.] * len(T))),
                      ("t[-1] zero", model(x=x33, t=T[:-1] + [0.])), ("t[-1] negative", model(x=x33, t=T[:-1] + [-1.])),
                      ("x empty", model(t=T)), ("nothing filled", model())):
      out = ab.AccelBoost().update(sm_for(md), 0.5, 0.0)
      self.assertTrue(math.isfinite(out), label)

  def test_one_non_finite_plan_does_not_latch(self):
    for bad in (model(prod_v=15., last=np.nan), model(prod_v=15., last=np.inf), model(x=[15. * t for t in T], t=T[:-1] + [float('nan')])):
      b = ab.AccelBoost()
      outs = [b.update(sm_for(model(prod_v=15.)), 0.5, 0.0) for _ in range(20)]
      outs.append(b.update(sm_for(bad), 0.5, 0.0))
      outs += [b.update(sm_for(model(prod_v=15.)), 0.5, 0.0) for _ in range(40)]
      self.assertTrue(all(math.isfinite(o) for o in outs))
      bias, gain = ab.get_accel_boost(P.standard)
      self.assertTrue(all(0.5 - 1e-9 <= o <= 0.5 + gain * 0.5 + bias + 1e-9 for o in outs))

  def test_planner_keeps_the_model_brake_after_a_non_finite_plan_frame(self):
    from opendbc.car.honda.interface import CarInterface
    from opendbc.car.honda.values import CAR
    import openpilot.selfdrive.controls.lib.longitudinal_planner as lp
    from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState

    def run(nan_frame):
      CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
      CP.openpilotLongitudinalControl = True
      CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HONDA_CIVIC)
      p = lp.LongitudinalPlanner(CP, CP_SP, init_v=17.)
      asks = []
      for i in range(91):
        msgs = {k: messaging.new_message(k) for k in ('modelV2', 'carState', 'carControl', 'controlsState', 'selfdriveState',
                                                      'radarState', 'liveMapDataSP', 'vehicleParameters', 'carStateSP',
                                                      'gpsLocation', 'gpsLocationExternal', 'selfdriveStateSP')}
        md = msgs['modelV2'].modelV2
        x = (np.float32(17.) * np.array(T, dtype=np.float32)).astype(np.float32)
        if i == nan_frame:
          x[-1] = np.nan
        md.position.x = x.tolist()
        md.position.t = T
        md.velocity.x = [17.] * len(T)
        md.orientationRate.z = [0.] * len(T)
        md.action.desiredAcceleration = -1.0  # the model brakes; no lead; set speed above vEgo
        md.meta.disengagePredictions.gasPressProbs = [1.] * 6
        cs = msgs['carState'].carState
        cs.vEgo = 17.
        cs.vCruise = 100.
        cs.vCruiseCluster = 100.
        msgs['carControl'].carControl.enabled = True
        msgs['carControl'].carControl.orientationNED = [0., 0., 0.]
        msgs['controlsState'].controlsState.longControlState = LongCtrlState.pid
        msgs['selfdriveState'].selfdriveState.enabled = True
        msgs['selfdriveState'].selfdriveState.personality = P.standard
        p.update({k: getattr(received(m), k) for k, m in msgs.items()})
        asks.append(float(p.output_a_target))
      return np.array(asks)

    control, nan_run = run(-1), run(30)
    self.assertTrue(np.all(control < -0.9))
    self.assertTrue(np.all(nan_run < -0.9))  # unguarded: +1.29 m/s^2 on frame 30 and positive for the next 60 frames
    self.assertLess(float(np.max(np.abs(nan_run - control))), 0.06)


def broken_frames():
  """(label, modelV2 as received, vEgo): every plan the guard must read as "no plan ahead" (an empty plan): the degenerate
  time grids and the non-finite results from x[-1], t[-1] or vEgo"""
  x33 = [15. * t for t in T]
  return (("x filled, t empty", model(x=x33), 15.), ("t all zero", model(x=x33, t=[0.] * len(T)), 15.),
          ("t[-1] zero", model(x=x33, t=T[:-1] + [0.]), 15.), ("t[-1] negative", model(x=x33, t=T[:-1] + [-1.]), 15.),
          ("x empty", model(t=T), 15.), ("nothing filled", model(), 15.),
          ("x[-1] NaN", model(prod_v=15., last=np.nan), 15.), ("x[-1] +inf", model(prod_v=15., last=np.inf), 15.),
          ("x[-1] -inf", model(prod_v=15., last=-np.inf), 15.), ("t[-1] NaN", model(x=x33, t=T[:-1] + [float('nan')]), 15.),
          ("vEgo NaN", model(prod_v=15.), float('nan')), ("vEgo +inf", model(prod_v=15.), float('inf')))


class TestWhatABrokenPlanReadsAs(OpenpilotTestCase):
  """Sign-off 18 SF3: "finite and bounded" (the tests above) let three wrong readings of a broken plan survive: a non-finite
  result read as FULL boost (PLAN_GATE[1]), a degenerate grid read as 0.0 instead of PLAN_GATE[0], and isfinite -> isnan
  (+inf then pins the plan filter, and with it the gate, at full boost until the planner resets). These pin WHAT a broken
  plan reads as: the plan filter is fed exactly PLAN_GATE[0], the frame is the same as upstream's own empty-plan frame, and
  the bias never grows while the plan is broken."""

  def test_a_broken_first_frame_feeds_the_filter_no_plan_ahead(self):
    for label, md, v in broken_frames():
      for e2e in (0.5, -1.0):
        b = ab.AccelBoost()
        out = b.update(sm_for(md, v_ego=v), e2e, 0.0)
        self.assertEqual(b.plan_ahead_filter.x, ab.PLAN_GATE[0], label)  # an unset filter takes its first input as is
        self.assertEqual(b.bias_filter.x, 0.0, label)
        self.assertEqual(out, e2e, label)  # gate 0: no gain, no bias

  def test_a_broken_frame_mid_drive_is_upstreams_empty_plan_frame(self):
    # reference: upstream's unguarded update fed an EMPTY plan on the broken frames (its own `else PLAN_GATE[0]` path);
    # outputs AND both filter states must be equal on every frame, before, during and after the broken frames
    empty = model()
    for label, md, v in broken_frames():
      for warm_v, n_bad in ((25., 1), (25., 5), (8., 1), (8., 5)):  # plan 10 m/s ahead (full boost) / 7 m/s behind
        good = model(prod_v=warm_v)
        frames = [(good, good, 15.)] * 40 + [(md, empty, v)] * n_bad + [(good, good, 15.)] * 40
        g, ref = ab.AccelBoost(), UnguardedAccelBoost()
        for i, (md_g, md_ref, v_i) in enumerate(frames):
          e2e = 0.5 if i % 3 else -0.3
          out_g, out_ref = g.update(sm_for(md_g, v_ego=v_i), e2e, 0.0), ref.update(sm_for(md_ref, v_ego=v_i), e2e, 0.0)
          ctx = (label, warm_v, n_bad, i)
          self.assertEqual(g.plan_ahead_filter.x, ref.plan_ahead_filter.x, ctx)
          self.assertEqual(g.bias_filter.x, ref.bias_filter.x, ctx)
          self.assertEqual(out_g, out_ref, ctx)

  def test_broken_frames_never_grow_the_bias(self):
    for label, md, v in broken_frames():
      b = ab.AccelBoost()
      for _ in range(40):
        b.update(sm_for(model(prod_v=8.)), 0.5, 0.0)  # the plan runs 7 m/s behind: gate 0, no bias
      self.assertEqual(b.bias_filter.x, 0.0, label)
      for i in range(100):
        out = b.update(sm_for(md, v_ego=v), 0.5, 0.0)
        self.assertLessEqual(b.bias_filter.x, 1e-12, (label, i))
        self.assertLessEqual(out, 0.5 + 1e-12, (label, i))  # no boost of any kind while the plan is broken


class TestModelPlanTravelGuard(OpenpilotTestCase):
  def test_empty_capnp_plan_is_none(self):
    self.assertIsNone(model_plan_travel(messaging.new_message('modelV2').modelV2.position.x))   # builder
    self.assertIsNone(model_plan_travel(model().position.x))                                     # reader (wire)
    self.assertIsNone(model_plan_travel([]))
    self.assertAlmostEqual(model_plan_travel(model(prod_v=15.).position.x), 150., places=3)

  def test_fork_planner_runs_upstreams_maneuver_harness(self):
    # upstream's longitudinal maneuver harness sends a modelV2 with an EMPTY position plan (log.ModelDataV2())
    from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver
    man = Maneuver("s5t empty plan", 3., initial_speed=10., lead_relevancy=True, initial_distance_lead=50.,
                   speed_lead_values=[10., 10.], breakpoints=[0., 3.])
    valid, logs = man.evaluate()
    self.assertTrue(valid)
    self.assertEqual(len(logs), len(man.t))

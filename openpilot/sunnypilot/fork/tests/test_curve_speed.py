"""fork/curve_speed.py -- CurveSpeedPreview (lane L1 stage 1).

What must hold, whatever the tuning: OFF is inert and reads nothing; the candidate never publishes an ask inside the
(-0.40, -0.30) gap and crosses it only by a step; it brakes no deeper than the stage cap; its ramps respect the jerk
limits; it holds a brake >= 1.0 s and releases only after a_req < 0.3 for 0.5 s; one application per curve; the
entry floor, the debounces, the lane-change and blinker rules, the gas inhibit and the hand-back guard behave as
specified; the demand is v_ego^2 * kappa (never the model's speed); the alert fires when braking at the cap is not
enough; any exception passes the ask through and latches the feature off.
"""
import math
import random

import numpy as np
import pytest

from openpilot.sunnypilot.fork import curve_speed as cs
from openpilot.sunnypilot.fork.curve_speed import CurveSpeedPreview

DT = 0.05
T = cs.T_IDXS


def plan(v_plan, curve_at, kappa, length=150.0, lc=False):
  """a constant-speed model plan with a curve of curvature `kappa` (+ = right) from `curve_at` m for `length` m."""
  px = v_plan * T
  k = np.where((px >= curve_at) & (px <= curve_at + length), kappa, 0.0)
  return px, k * v_plan, np.full(len(T), float(v_plan)), lc


def core(stage=2):
  return CurveSpeedPreview(stage=stage)


def drive(c, n, v, a_pred=0.0, a_req=0.0, v_target=math.inf, k_bind=0.01, peak=0.0, active=True, gas=False,
          left=False, right=False, cur_lat=0.0, s_bind=math.nan):
  """step the state machine n frames on FIXED evaluate() outputs (white-box). s_bind NaN (the default) = no binding
  point: the phantom rule's arrival check never starts."""
  outs = []
  for _ in range(n):
    c.a_pred, c.a_req, c.v_target, c.k_bind, c.peak_proj, c.s_bind = a_pred, a_req, v_target, k_bind, peak, s_bind
    outs.append(c.step(v, active, gas, left, right, cur_lat))
  return outs


def in_gap(x):
  return cs.GAP_LO < x < cs.GAP_HI


# --- switch and containment -------------------------------------------------------------------------------------------
@pytest.mark.parametrize("txt,stage", [("1", 1), ("2", 2), ("2\n", 2), (" 1 ", 1), ("0", 0), ("3", 0), ("", 0), ("on", 0),
                                       ("1.0", 0)])
def test_switch_file_stage(tmp_path, txt, stage):
  f = tmp_path / "sw"
  f.write_text(txt)
  c = CurveSpeedPreview(switch_file=str(f))
  assert c.stage == stage
  assert c.enabled == (stage in (1, 2))
  assert c.cap == {1: 1.0, 2: 1.5}.get(stage, 0.0)


def test_switch_absent_is_off(tmp_path):
  c = CurveSpeedPreview(switch_file=str(tmp_path / "nope"))
  assert not c.enabled and c.stage == 0


class Exploding:
  """an sm that raises on ANY access: OFF must not touch it."""
  def __getitem__(self, k):
    raise AssertionError(f"OFF read sm[{k!r}]")


def test_off_returns_the_same_object_and_reads_nothing():
  c = CurveSpeedPreview(stage=0)
  for a in (np.float64(0.37), -1.2, 0.0, np.float64(-0.35)):
    assert c.apply(Exploding(), a, 25.0, True, events_sp=None) is a


def test_exception_passes_through_and_latches_off():
  c = CurveSpeedPreview(stage=2)
  a = np.float64(0.2)

  class Bad:
    def __getitem__(self, k):
      raise KeyError(k)
  assert c.apply(Bad(), a, 25.0, True) is a
  assert c.failed
  assert c.apply(Exploding(), a, 25.0, True) is a      # latched: nothing read any more


class FakeVision:
  """upstream SmartCruiseControlVision's contract: update() calls _update_params() every frame, which re-reads the
  enable param every `period` frames (PARAMS_UPDATE_PERIOD)."""
  def __init__(self, param=True, period=50):
    self.param, self.period, self.frame, self.reads = param, period, 0, 0
    self.enabled = param

  def _update_params(self):
    if self.frame % self.period == 0:
      self.enabled = self.param
      self.reads += 1
    self.frame += 1


def run_with_vision(c, v, n, speed, **kw):
  """n planner frames: the stage steps, then (next frame) SCC-V's update reads its enable through the gate."""
  seen = []
  for _ in range(n):
    drive(c, 1, speed, **kw)
    v._update_params()
    seen.append((c.state, v.enabled))
  return seen


def test_scc_vision_untouched_when_off_and_below_the_entry_floor():
  """review D3: the switch no longer turns SCC-V off at every speed: OFF never wraps it; ON leaves it as the param says
  while the stage holds no curve, e.g. a town curve below the 15 m/s entry floor that SCC-V (>= 9 m/s) handles."""
  v_off, v_on = FakeVision(), FakeVision()
  CurveSpeedPreview(stage=0, scc_vision=v_off)
  c = CurveSpeedPreview(stage=1, scc_vision=v_on)
  seen = run_with_vision(c, v_on, 100, 12.0, a_pred=4.0, a_req=1.0)
  for _ in range(100):
    v_off._update_params()
  assert all(en is True for _, en in seen) and c.state == cs.IDLE
  assert v_off.enabled is True and getattr(v_off._update_params, '__func__', None) is FakeVision._update_params
  assert v_on.reads == 2                                   # the param is still read on its own period


def test_scc_vision_suppressed_only_while_the_stage_holds_the_curve():
  v = FakeVision()
  c = CurveSpeedPreview(stage=1, scc_vision=v)
  seen = run_with_vision(c, v, 8, 27.0, a_pred=4.0, a_req=1.0)          # not armed yet (0.5 s debounce)
  assert all(en for _, en in seen) and c.state == cs.IDLE
  seen = run_with_vision(c, v, 60, 27.0, a_pred=4.0, a_req=1.0)         # armed at 0.5 s, then braking
  assert c.state == cs.BRAKING
  assert all(not en for st, en in seen if st in (cs.ARMED, cs.BRAKING, cs.RELEASING, cs.RISE))
  seen = run_with_vision(c, v, 300, 27.0, a_pred=0.0, a_req=0.0)        # the curve is passed: release, rise, idle
  assert c.state == cs.IDLE
  assert all(not en for st, en in seen if st in (cs.ARMED, cs.BRAKING, cs.RELEASING, cs.RISE))
  first_idle = next(i for i, (st, _) in enumerate(seen) if st == cs.IDLE)
  back = next(i for i, (_, en) in enumerate(seen) if en)
  assert back == first_idle                                # back on the frame the episode ends: never neither
  assert all(en for _, en in seen[back:])                  # and stays (no chatter)


def test_scc_vision_follows_its_param_while_and_after_suppression():
  v = FakeVision(param=True, period=10)
  c = CurveSpeedPreview(stage=1, scc_vision=v)
  run_with_vision(c, v, 30, 27.0, a_pred=4.0, a_req=1.0)
  v.param = False                                          # the owner switches SCC-V off mid-episode
  run_with_vision(c, v, 300, 27.0, a_pred=0.0, a_req=0.0)
  assert c.state == cs.IDLE and v.enabled is False          # after the episode: the param's value, not a forced True
  v.param = True
  run_with_vision(c, v, 20, 27.0)
  assert v.enabled is True


def test_scc_vision_back_on_gas_below_v_off_reset_and_on_failure():
  for how in ("gas", "slow", "reset", "failed"):
    v = FakeVision()
    c = CurveSpeedPreview(stage=1, scc_vision=v)
    run_with_vision(c, v, 20, 27.0, a_pred=4.0, a_req=1.0)
    assert v.enabled is False and c.state in cs.EPISODE
    if how == "gas":
      seen = run_with_vision(c, v, 25, 27.0, a_pred=4.0, a_req=1.0, gas=True)
    elif how == "slow":
      seen = run_with_vision(c, v, 25, cs.V_OFF - 0.5, a_pred=4.0, a_req=1.0)
    elif how == "reset":                                    # the planner reset (long not active): no effect, SCC-V back
      seen = run_with_vision(c, v, 25, 27.0, a_pred=4.0, a_req=1.0, active=False)
    else:
      c.failed = True
      seen = run_with_vision(c, v, 1, 27.0, a_pred=4.0, a_req=1.0)
    assert seen[0][1] is True and seen[-1][1] is True, how  # back at once and for good: never neither, no chatter
    if how != "failed":
      assert c.state in cs.EPISODE and all(en for _, en in seen)


def test_an_exception_while_suppressing_hands_the_curve_back_to_scc_vision():
  """an exception inside apply() latches the stage off (the ask passes through) AND gives SCC-V back on the very next
  frame: a failed stage never leaves a curve with neither controller."""
  v = FakeVision()
  c = CurveSpeedPreview(stage=1, scc_vision=v)
  run_with_vision(c, v, 20, 27.0, a_pred=4.0, a_req=1.0)
  assert v.enabled is False and c.sccv_suppress

  class Bad:
    def __getitem__(self, k):
      raise KeyError(k)
  a = np.float64(0.2)
  assert c.apply(Bad(), a, 27.0, True) is a and c.failed
  v._update_params()
  assert v.enabled is True


# --- geometry ---------------------------------------------------------------------------------------------------------
def test_demand_uses_ego_speed_not_the_model_speed():
  c = core()
  # the model plans to slow to 17 m/s through the curve (its own lateral 2.3); the demand must still be v_ego^2 * kappa
  px, wz, vx, lc = plan(17.0, 100.0, 0.008)
  c.evaluate(27.0, px, wz, vx, lc)
  assert c.a_pred == pytest.approx(27.0 ** 2 * 0.008, rel=1e-6)


def test_a_req_formula_worst_point():
  c = core()
  v, k = 27.0, 1.0 / 128.0
  px, wz, vx, lc = plan(27.0, 150.0, k)
  c.evaluate(v, px, wz, vx, lc)
  vt = math.sqrt(2.5 / k)
  ok = (px >= 150.0) & (px <= 300.0)
  d = np.maximum(px[ok] - v * cs.T_ACT - vt * cs.T_LEAD - cs.S_PAD, cs.S_MIN)
  assert c.a_req == pytest.approx(float(np.max((v * v - vt * vt) / (2 * d))), rel=1e-9)
  assert c.v_target == pytest.approx(vt)
  assert c.k_bind > 0                                     # + = right


def test_budget_tapers_to_2p3_at_low_speed():
  c = core()
  k = 1.0 / 40.0                                         # sqrt(2.5*40) = 10 m/s -> the 2.3 band
  px, wz, vx, lc = plan(20.0, 60.0, k, length=40.0)
  c.evaluate(20.0, px, wz, vx, lc)
  assert c.v_target == pytest.approx(math.sqrt(2.3 / k))


def test_no_slowing_needed_when_already_slow():
  c = core()
  px, wz, vx, lc = plan(20.0, 100.0, 1.0 / 180.0)        # sqrt(2.5*180) = 21.2 > 20
  c.evaluate(20.0, px, wz, vx, lc)
  assert c.a_req == 0.0
  assert c.a_pred == pytest.approx(400.0 / 180.0)


def test_a_curve_the_model_already_plans_to_take_slowly_is_left_to_e2e():
  """b8 9:35 shape: the model plans to slow from 15 to ~7 m/s for an R 45 m turn (its own lateral ~1.2): ignored. The
  same geometry planned at road speed (its lateral >= 2.0) is a curve."""
  c = core()
  px = 15.4 * T
  vx = np.interp(T, [0.0, 5.0, 7.7, 10.0], [15.2, 9.0, 7.2, 7.2])
  kap = np.where(px > 80.0, 1.0 / 45.0, 0.0)
  c.evaluate(15.4, px, kap * vx, vx, False)
  assert c.a_pred == 0.0 and c.a_req == 0.0
  vx2 = np.full(len(T), 15.2)
  c.evaluate(15.4, px, kap * vx2, vx2, False)
  assert c.a_pred == pytest.approx(15.4 ** 2 / 45.0)
  assert c.a_req > 0.0


def test_lane_change_ignores_the_first_3_s_of_plan():
  c = core()
  px, wz, vx, _ = plan(25.0, 20.0, 0.01, length=40.0)    # curvature only in the first ~2.4 s of plan
  c.evaluate(25.0, px, wz, vx, False)
  assert c.a_pred > 5.0
  c.evaluate(25.0, px, wz, vx, True)
  assert c.a_pred == 0.0 and c.a_req == 0.0
  px, wz, vx, _ = plan(25.0, 100.0, 0.01, length=100.0)  # a curve 4+ s out is still seen during the lane change
  c.evaluate(25.0, px, wz, vx, True)
  assert c.a_pred > 5.0


def test_stops_and_intersection_turns_are_not_curves():
  c = core()
  px = 25.0 * T
  vx = np.full(len(T), 25.0)
  vx[10:] = 2.0                                          # the model plans a stop / walking pace from point 10 on
  wz = np.where(np.arange(len(T)) >= 10, 0.02 * vx, 0.0)  # ...and turns there (kappa 0.02, R 50 m)
  c.evaluate(25.0, px, wz, vx, False)
  assert c.a_pred == 0.0 and c.a_req == 0.0
  vx[:] = 25.0                                           # the same turn at road speed IS a curve
  c.evaluate(25.0, px, np.where(np.arange(len(T)) >= 10, 0.02 * vx, 0.0), vx, False)
  assert c.a_pred == pytest.approx(25.0 ** 2 * 0.02)
  px, wz, vx, lc = plan(25.0, 50.0, 1.0 / 15.0)           # R 15 m at speed: an intersection, ignored
  c.evaluate(25.0, px, wz, vx, lc)
  assert c.a_pred == 0.0


def test_a_garbage_plan_with_negative_speeds_is_not_a_curve():
  """a sane plan has vx >= 0 (there V_PLAN_MIN is implied by KAPPA_MAX and A_MODEL_LAT_MIN: vx < 5 and |kappa| <= 0.04
  give < 1.0 m/s^2). On a garbage frame with vx < 0, kappa = wz / max(vx, 1) is wz itself and vx^2*kappa passes the
  model-lateral filter: V_PLAN_MIN is what drops it."""
  c = core()
  c.evaluate(25.0, 25.0 * T, np.full(len(T), 0.02), np.full(len(T), -20.0), False)
  assert c.a_pred == 0.0 and c.a_req == 0.0


def test_peak_projection_uses_the_cap():
  c1, c2 = core(1), core(2)
  px, wz, vx, lc = plan(27.0, 120.0, 1.0 / 128.0)
  c1.evaluate(27.0, px, wz, vx, lc)
  c2.evaluate(27.0, px, wz, vx, lc)
  assert c1.peak_proj > c2.peak_proj > 0.0


# --- arming -----------------------------------------------------------------------------------------------------------
def test_arming_debounce_fast_and_slow():
  for v, need in ((25.0, cs.ARM_S), (17.0, cs.ARM_S_SLOW)):
    c = core()
    n = int(round(need / DT))
    drive(c, n - 1, v, a_pred=2.2)
    assert c.state == cs.IDLE
    drive(c, 1, v, a_pred=2.2)
    assert c.state == cs.ARMED


def test_entry_only_from_15_mps():
  c = core()
  drive(c, 100, 14.9, a_pred=4.0)
  assert c.state == cs.IDLE
  drive(c, 21, 15.0, a_pred=4.0)
  assert c.state == cs.ARMED


def test_blinker_toward_the_curve_halves_the_debounce():
  n = int(round(cs.ARM_S * cs.BLINKER_ARM_FACTOR / DT))
  c = core()
  drive(c, n, 25.0, a_pred=2.2, k_bind=+0.005, right=True)       # right blinker, right curve
  assert c.state == cs.ARMED
  c = core()
  drive(c, n, 25.0, a_pred=2.2, k_bind=+0.005, left=True)        # left blinker, right curve: no shortcut
  assert c.state == cs.IDLE
  c = core()
  drive(c, n, 25.0, a_pred=2.2, k_bind=-0.005, left=True)        # left blinker, left curve
  assert c.state == cs.ARMED


def test_below_the_arm_threshold_nothing_happens():
  c = core()
  outs = drive(c, 400, 30.0, a_pred=1.99)
  assert c.state == cs.IDLE and all(o == math.inf for o in outs)


# --- coast first, braking, the gap -------------------------------------------------------------------------------------
def armed(stage=2, v=27.0):
  c = core(stage)
  drive(c, 10, v, a_pred=3.0, a_req=0.1)
  assert c.state == cs.ARMED
  return c


def test_coast_while_a_req_below_0p8():
  c = armed()
  outs = drive(c, 40, 27.0, a_pred=3.0, a_req=0.79)
  assert all(o == cs.A_COAST for o in outs)


def test_brake_entry_steps_across_the_gap_then_ramps():
  c = armed()
  drive(c, 5, 27.0, a_pred=3.0, a_req=0.5)
  assert c.output == cs.A_COAST
  outs = drive(c, 40, 27.0, a_pred=4.0, a_req=1.0)
  assert outs[0] == cs.A_BRAKE_MIN                       # -0.30 -> -0.45 in one step
  steps = -np.diff(np.array(outs))
  assert np.max(steps) <= cs.J_ONSET * DT + 1e-9          # then ramped at the onset jerk
  assert outs[-1] == pytest.approx(-1.0)


def test_hard_onset_jerk_when_a_req_starts_high():
  c = armed()
  outs = drive(c, 30, 27.0, a_pred=5.0, a_req=1.4)
  assert outs[0] == cs.A_BRAKE_MIN
  assert np.max(-np.diff(np.array(outs))) == pytest.approx(cs.J_ONSET_HARD * DT)


@pytest.mark.parametrize("stage,cap", [(1, 1.0), (2, 1.5)])
def test_never_deeper_than_the_stage_cap(stage, cap):
  c = armed(stage)
  outs = drive(c, 100, 27.0, a_pred=6.0, a_req=3.0)
  assert min(outs) == pytest.approx(-cap)


def test_brake_dwell_and_release_hysteresis():
  c = armed()
  drive(c, 8, 27.0, a_pred=4.0, a_req=1.0)               # 0.35 s: past the confirm-or-abort window
  assert c.state == cs.BRAKING
  drive(c, 12, 27.0, a_pred=2.0, a_req=0.0)              # a_req gone, but < 1.0 s of brake: still braking
  assert c.state == cs.BRAKING
  c = armed()
  drive(c, 30, 27.0, a_pred=4.0, a_req=1.0)              # 1.5 s of brake
  drive(c, 9, 27.0, a_pred=2.0, a_req=0.29)              # 0.45 s below 0.3: not yet
  assert c.state == cs.BRAKING
  drive(c, 1, 27.0, a_pred=2.0, a_req=0.29)
  assert c.state in (cs.RELEASING, cs.ARMED)


def test_release_ramps_then_steps_across_the_gap():
  c = armed()
  drive(c, 40, 27.0, a_pred=4.0, a_req=1.0)
  outs = drive(c, 60, 27.0, a_pred=2.5, a_req=0.1)
  arr = np.array(outs)
  assert not any(in_gap(o) for o in outs)
  i = outs.index(cs.A_COAST)
  assert outs[i - 1] <= cs.A_BRAKE_MIN + 1e-9             # the last brake value, then one step to -0.30
  assert outs[i - 1] > cs.A_BRAKE_MIN - cs.J_RELEASE * DT - 1e-9
  assert np.max(np.diff(arr[:i])) <= cs.J_RELEASE * DT + 1e-9   # ramped up to there at the release jerk
  assert np.min(np.diff(arr[:i])) >= 0.0


def test_one_brake_application_per_curve():
  c = armed()
  drive(c, 40, 27.0, a_pred=4.0, a_req=1.0)
  drive(c, 60, 27.0, a_pred=3.0, a_req=0.1)
  assert c.state == cs.ARMED and c.applied
  drive(c, 40, 27.0, a_pred=3.5, a_req=1.0)              # the same curve asks again at 1.0: no second application
  assert c.state == cs.ARMED and c.output == cs.A_COAST
  drive(c, 1, 27.0, a_pred=4.5, a_req=1.3)               # a new demand >= 1.2: a second one is allowed
  assert c.state == cs.BRAKING


def test_falling_a_req_is_followed_slowly():
  c = armed()
  drive(c, 30, 27.0, a_pred=5.0, a_req=1.4)              # at -1.4
  outs = drive(c, 20, 27.0, a_pred=4.0, a_req=0.9)       # the model's demand dips for 1 s
  assert outs[-1] < -1.2                                  # the brake target decays with TAU_REQ_DOWN, not at once


def braking_frames(outs):
  return sum(1 for o in outs if o <= cs.A_BRAKE_MIN + 1e-9)


def test_confirm_or_abort_a_spike_that_is_gone_again():
  """review D2: a one-frame demand that starts a brake and is gone again inside 0.3 s (a_req < 0.3 on 2 frames) is
  aborted through the release ramp -- no 1.0 s dwell. It still counts as the curve's one application (review D-C):
  a later 0.9 demand in the same curve only coasts; a new one >= 1.2 (A_REBRAKE) brakes."""
  c = armed()
  outs = drive(c, 1, 27.0, a_pred=4.0, a_req=1.6)
  assert c.state == cs.BRAKING
  outs += drive(c, 2, 27.0, a_pred=3.0, a_req=0.1)
  assert c.state in (cs.RELEASING, cs.ARMED) and c.applied and c.aborted
  outs += drive(c, 20, 27.0, a_pred=3.0, a_req=0.1)
  assert c.state == cs.ARMED and outs[-1] == cs.A_COAST
  assert braking_frames(outs) * DT <= 0.25                # 0.2 s, deepest -0.55 (the old rule: >= 1.0 s)
  assert min(outs) > -0.6
  outs = drive(c, 10, 27.0, a_pred=4.0, a_req=0.9)        # the same curve, a demand below A_REBRAKE: coast only
  assert c.state == cs.ARMED and all(o == cs.A_COAST for o in outs)
  drive(c, 1, 27.0, a_pred=4.0, a_req=1.3)                # a new demand >= 1.2 brakes
  assert c.state == cs.BRAKING


@pytest.mark.parametrize("reentry", [True, False])
def test_a_curve_gets_one_abort_and_its_next_brake_dwells(reentry):
  """review D-C: after its one abort, a curve's next brake -- a re-entry while the abort's release still ramps, or a
  new demand >= 1.2 after it -- cannot abort again: it brakes through the dwell (>= 0.9 s: a re-entry continues the
  aborted application's 0.1 s; a new application dwells 1.0 s). Short pulses never repeat inside one curve."""
  c = armed()
  drive(c, 1, 27.0, a_pred=4.0, a_req=1.6)
  drive(c, 2, 27.0, a_pred=3.0, a_req=0.1)                # the abort
  assert c.state == cs.RELEASING and c.aborted
  if not reentry:
    drive(c, 20, 27.0, a_pred=3.0, a_req=0.1)
    assert c.state == cs.ARMED
  states = []
  for n in range(31):                                     # back (a re-entry) / a new demand >= 1.2, then gone again
    drive(c, 1, 27.0, a_pred=4.0 if n == 0 else 3.0, a_req=1.6 if n == 0 else 0.1)
    states.append(c.state)
  assert states[0] == cs.BRAKING
  assert states.count(cs.BRAKING) == (18 if reentry else 20)   # gone inside 0.3 s, yet no second abort: the dwell
  assert states[-1] in (cs.RELEASING, cs.ARMED)


def brake_starts(outs):
  """outputs stepping to a brake value (<= -0.45) from a non-brake one."""
  return sum(1 for p, o in zip([math.inf] + outs, outs, strict=False)
             if o <= cs.A_BRAKE_MIN + 1e-9 and not p <= cs.A_BRAKE_MIN + 1e-9)


@pytest.mark.parametrize("off_frames", [2, 16])
def test_a_flickering_demand_starts_at_most_two_brakes_in_a_curve(off_frames):
  """review D-C (000001ac 67:14.96: one application became two aborted pulses 0.85 s apart, then a re-brake): a 1.0
  demand (< A_REBRAKE) on for 1 frame and off for 2 (re-entries inside the confirm window) or for 16 (each pulse
  aborted and released, as at 000001ac), for 7-8 s in one curve, starts at most 2 brakes (the C5 rule, an abort
  un-counting the application: one start per pulse, 8 with 16 off frames); the next curve gets its own abort."""
  c = armed()
  outs = []
  for _ in range(8 if off_frames == 16 else 50):
    outs += drive(c, 1, 27.0, a_pred=4.0, a_req=1.0)
    outs += drive(c, off_frames, 27.0, a_pred=3.0, a_req=0.1)
  assert brake_starts(outs) <= 2
  drive(c, 60, 27.0)                                      # the curve is passed: the episode ends
  assert c.state in (cs.IDLE, cs.RISE) and not c.aborted and not c.applied
  drive(c, 10, 27.0, a_pred=3.0, a_req=0.1)               # the next curve
  assert c.state == cs.ARMED
  drive(c, 1, 27.0, a_pred=4.0, a_req=1.6)
  drive(c, 2, 27.0, a_pred=3.0, a_req=0.1)
  assert c.aborted and c.state == cs.RELEASING


def test_confirm_or_abort_keeps_a_demand_that_stays():
  """a demand that falls to 0.3-0.8 (the coast band) inside the window is not 'gone': the application holds (hysteresis
  0.8 on / 0.3 off), as does one that is gone only after the window."""
  c = armed()
  drive(c, 1, 27.0, a_pred=4.0, a_req=1.6)
  outs = drive(c, 30, 27.0, a_pred=3.0, a_req=0.5)
  assert c.state == cs.BRAKING and c.applied and braking_frames(outs) == 30
  c = armed()
  drive(c, 7, 27.0, a_pred=4.0, a_req=1.6)                 # 0.35 s of demand: past the confirm window
  drive(c, 4, 27.0, a_pred=3.0, a_req=0.1)
  assert c.state == cs.BRAKING and c.applied               # the 1.0 s dwell rules again


def test_confirm_or_abort_on_a_re_entry():
  """RELEASING -> BRAKING on a one-frame return of the demand is confirmed the same way (review D2, :311-315); the
  application stays the curve's one."""
  c = armed()
  drive(c, 40, 27.0, a_pred=4.0, a_req=1.0)
  drive(c, 11, 27.0, a_pred=3.0, a_req=0.1)
  assert c.state == cs.RELEASING
  drive(c, 1, 27.0, a_pred=4.0, a_req=1.0)
  assert c.state == cs.BRAKING
  drive(c, 2, 27.0, a_pred=3.0, a_req=0.1)
  assert c.state in (cs.RELEASING, cs.ARMED) and c.applied


def test_a_re_entry_after_an_abort_counts_as_the_curves_application():
  """an aborted spike counts as the curve's application (review D-C); if the demand comes back while that release is
  still ramping, the re-entry continues it: once it has been released, the same curve's 1.0 demand only coasts."""
  c = armed()
  drive(c, 1, 27.0, a_pred=4.0, a_req=1.6)
  drive(c, 2, 27.0, a_pred=3.0, a_req=0.1)
  assert c.state == cs.RELEASING and c.applied
  drive(c, 40, 27.0, a_pred=4.0, a_req=1.0)
  assert c.state == cs.BRAKING and c.applied
  drive(c, 60, 27.0, a_pred=3.0, a_req=0.1)
  assert c.state == cs.ARMED and c.applied
  drive(c, 20, 27.0, a_pred=3.5, a_req=1.0)
  assert c.state == cs.ARMED and c.output == cs.A_COAST


def test_confirm_or_abort_ignores_a_one_frame_dip():
  """the abort needs the demand gone on 2 consecutive frames: one frame of a_req < 0.3 inside the window (a model
  flicker on a real curve) neither releases nor coasts."""
  c = armed()
  outs = drive(c, 1, 27.0, a_pred=4.0, a_req=1.6)
  outs += drive(c, 1, 27.0, a_pred=4.0, a_req=0.1)
  outs += drive(c, 10, 27.0, a_pred=4.0, a_req=1.6)
  assert c.state == cs.BRAKING and c.applied
  assert all(o <= cs.A_BRAKE_MIN + 1e-9 for o in outs)


def phantom_run(stage, receding=True, lateral=False, v0=30.0, R=150.0, x0=120.0, secs=20.0, pre_lat_s=0.0):
  """closed loop on speed (no actuator lag) on a model plan with a curve x0 ahead: receding = it stays x0 ahead (the
  review's D4 phantom), else it comes closer like a real one; lateral = the car turns once it reaches it; pre_lat_s =
  the car is still turning (3.0 m/s^2, a previous curve) for that long at the start. Returns the stage, the speed shed,
  the outputs and a per-frame trace of (stopping, alert)."""
  c = core(stage)
  v, s = v0, 0.0
  start = s + x0
  outs, trace = [], []
  for i in range(int(secs / DT)):
    d = x0 if receding else start - s
    px = v * T
    kap = np.where((px >= d) & (px <= d + 200.0), 1.0 / R, 0.0)
    c.evaluate(v, px, kap * v, np.full(len(T), v), False)
    in_curve = (not receding) and 0.0 <= s - start <= 200.0
    lat = v * v / R if (lateral and in_curve) else 0.0
    if i * DT < pre_lat_s:
      lat = 3.0
    out = c.step(v, True, False, False, False, lat)
    outs.append(out)
    trace.append((c.stopping, c.alert))
    v = max(v + min(0.0, out) * DT, 0.0)
    s += v * DT
  return c, v0 - v, outs, trace


@pytest.mark.parametrize("stage", [1, 2])
def test_receding_phantom_is_released_and_bounded(stage):
  """review D4: a false curve that stays 120 m ahead used to brake until the driver intervened (~10 m/s in 10 s at
  stage 1). Now, once the car has driven past where it was (+1 s) with no lateral, the application is released, the
  episode gets no further effect and no alert (none from the verdict on, also during the release ramp)."""
  c, shed, outs, trace = phantom_run(stage)
  assert c.stopping == "phantom" and c.inhibit and not c.alert
  assert shed < (6.5 if stage == 1 else 10.0)              # 6.0 / 9.6 m/s (no lag) to drive 145 m, then nothing more
  assert all(o == math.inf for o in outs[-100:])           # the last 5 s: no effect at all
  first = next(i for i, (st, _) in enumerate(trace) if st == "phantom")
  assert any(al for _, al in trace[:first])                # it had alerted before (a too-fast curve ahead) ...
  assert not any(al for _, al in trace[first:])            # ... and never once the curve is judged not there


def test_lateral_from_a_previous_curve_does_not_confirm_a_phantom():
  """only lateral realised near the binding point counts: still turning out of a previous curve when the brake starts
  (an S-bend's first half) is no evidence that the curve ahead is there."""
  c, _, _, _ = phantom_run(1, pre_lat_s=2.0)
  assert c.stopping == "phantom"


def test_real_curve_with_lateral_is_not_a_phantom():
  c, shed, _, _ = phantom_run(1, receding=False, lateral=True, v0=27.0, R=128.0, x0=180.0, secs=14.0)
  assert c.stopping == "" and shed > 3.0


def test_imminent_phantom_released_after_the_grace():
  """a curve that stays just ahead (< 1.5 s) without the car ever turning: released T_GRACE after arrival; its alert
  (still projecting > 2.8 at the verdict) goes off on the verdict frame, not after the release ramp."""
  c, shed, _, trace = phantom_run(1, receding=True, x0=25.0, R=120.0, secs=12.0)
  assert c.stopping == "phantom" and shed < 6.0
  first = next(i for i, (st, _) in enumerate(trace) if st == "phantom")
  assert trace[first - 1][1]                               # alerting up to the verdict ...
  assert not any(al for _, al in trace[first:])            # ... and not from it on


def test_a_turning_car_confirms_a_curve_that_stays_ahead():
  """a long loop ramp: the plan keeps showing the curve ahead (the phantom's receding signature) but the car IS turning
  like it (realised lateral >= LAT_REAL_FRAC of the prediction): that is a real curve, never released as a phantom."""
  c = armed(stage=1)
  R, v, k = 150.0, 27.0, 1.0 / 150.0
  drive(c, 200, v, a_pred=v * v * k, a_req=1.0, k_bind=k, s_bind=100.0, cur_lat=v * v / R)
  assert c.stopping == "" and c.state == cs.BRAKING


def test_a_re_entry_keeps_the_phantom_clock():
  """the demand dips (released) and comes back before the brake is off: the re-entry is the SAME application, so the
  phantom rule keeps counting from where braking began -- a flickering phantom cannot restart its own clock."""
  c = armed(stage=1)
  kw = {"a_pred": 4.0, "k_bind": 0.01, "s_bind": 100.0}
  drive(c, 24, 27.0, a_req=1.0, **kw)                      # 1.2 s of brake (past the dwell)
  drive(c, 10, 27.0, a_req=0.1, **kw)                      # 0.5 s below 0.3: released
  assert c.state == cs.RELEASING
  drive(c, 2, 27.0, a_req=0.1, **kw)
  drive(c, 1, 27.0, a_req=1.0, **kw)                       # back during the release ramp: a re-entry
  assert c.state == cs.BRAKING
  drive(c, 63, 27.0, a_req=1.0, **kw)                      # 5.0 s after braking began: arrival was at 4.7 s
  assert c.stopping == "phantom"


def test_lateral_lag_at_the_binding_point_is_not_a_phantom():
  """the arrival margin T_ARRIVE: the car reaches the point it braked for, the model now reads the curve's tight part
  further ahead (>= 1.5 s), and the car's lateral builds up 0.6 s after the point (vehicle response). Judging at the
  point itself would release a real, tightening curve; one second of travel later the lateral is there."""
  c = armed(stage=1)
  v, k = 27.0, 1.0 / 150.0
  kw = {"a_pred": v * v * k, "a_req": 1.2, "k_bind": k, "s_bind": 60.0}
  n_at_point = int(60.0 / (v * DT)) + 1                    # the car reaches s0 = 60 m
  drive(c, n_at_point + int(0.6 / DT), v, **kw)
  assert c.stopping == ""
  drive(c, 40, v, cur_lat=2.5, **kw)                       # turning now: 2.5 >= 0.35 * v^2 * k = 1.70
  assert c.stopping == "" and c.state == cs.BRAKING


# --- the new rules' clocks and constants, pinned with literal inputs (review D-D: the delta reviewer's N01-N25) ---------
def test_the_confirm_window_is_0p3_s():
  """the demand gone on 2 frames whose second frame is at 0.25 s aborts; at 0.30 s it is too late (the brake may bite
  through the 0.33 s dead time), the application holds (kills a window of 0.35 s or 0.25 s)."""
  c = armed()
  drive(c, 4, 27.0, a_pred=4.0, a_req=1.6)                # the start + 3 frames
  drive(c, 2, 27.0, a_pred=3.0, a_req=0.1)                # gone at 0.20 and 0.25 s
  assert c.state in (cs.RELEASING, cs.ARMED)
  c = armed()
  drive(c, 5, 27.0, a_pred=4.0, a_req=1.6)                # the start + 4 frames
  drive(c, 2, 27.0, a_pred=3.0, a_req=0.1)                # gone at 0.25 and 0.30 s
  assert c.state == cs.BRAKING and c.applied


def reentry_chain(c, s_bind=math.nan, cycles=20, cur_lat=0.0):
  """a demand that keeps coming back: brake 1.2 s, gone 0.5 s (released), 10 frames into the release ramp it is back
  (a re-entry), 1.2 s of brake, ... Returns per frame (state, stopping)."""
  kw = {"a_pred": 4.0, "k_bind": 0.01, "s_bind": s_bind, "cur_lat": cur_lat}
  seen = []

  def run(n, a_req):
    for _ in range(n):
      drive(c, 1, 27.0, a_req=a_req, **kw)
      seen.append((c.state, c.stopping))
  run(25, 1.0)                                            # the start + 24 frames of brake
  for _ in range(cycles):
    if c.stopping:
      break
    run(10, 0.1)                                          # released at the 10th frame below 0.3
    run(3, 0.1)                                           # 3 frames into the release ramp (from about -0.84)
    assert c.state == cs.RELEASING or c.stopping
    run(1, 1.0)                                           # back: a re-entry
    run(23, 1.0)
  return seen


def test_the_time_cap_counts_braking_across_re_entries_but_not_the_release():
  """an unconfirmed demand that keeps re-entering (no lateral, no binding point) is capped after exactly 240 frames in
  BRAKING (12.0 s): a re-entry does not restart the clock (the delta reviewer's N07 braked 30.7 s with no cap) and the
  release ramps between are not counted (N06 capped after 12.3 s of elapsed time instead of 14.3 s)."""
  c = armed()
  seen = reentry_chain(c)
  i = next(k for k, (_, st) in enumerate(seen) if st == "time_cap")
  assert sum(1 for st, _ in seen[:i] if st == cs.BRAKING) == 240
  assert sum(1 for st, _ in seen[:i] if st == cs.RELEASING) > 0       # ramps were in between, not counted


def test_the_phantom_clock_runs_through_the_release_ramp():
  """a phantom 100 m ahead that keeps receding, its demand dipping so the application releases and re-enters: arrival
  is s0 + 1 s of travel = 127 m at 27 m/s = 1.35 m per frame, i.e. the 95th frame after the start whatever the state
  (BRAKING or RELEASING; the delta reviewer's N12 stopped counting in RELEASING: verdict 7.05 s instead of 5.10 s)."""
  c = armed()
  seen = reentry_chain(c, s_bind=100.0)
  i = next(k for k, (_, st) in enumerate(seen) if st == "phantom")
  assert i == 95                                          # seen[0] is the start frame


def test_a_re_entry_restarts_the_off_count():
  """after a re-entry, one frame of low demand neither aborts nor releases: the off count restarts at the re-entry (the
  delta reviewer's N25 kept the release's count and let go a frame later... earlier)."""
  c = armed()
  drive(c, 40, 27.0, a_pred=4.0, a_req=1.0)
  drive(c, 11, 27.0, a_pred=3.0, a_req=0.1)
  assert c.state == cs.RELEASING
  drive(c, 1, 27.0, a_pred=4.0, a_req=1.0)
  assert c.state == cs.BRAKING
  drive(c, 1, 27.0, a_pred=3.0, a_req=0.1)
  assert c.state == cs.BRAKING


@pytest.mark.parametrize("share,verdict", [(0.40, ""), (0.30, "phantom")])
def test_the_lateral_share_that_confirms_a_curve_is_35_percent(share, verdict):
  """a binding point that stays 100 m ahead: the car realising 40 % of the predicted v^2*k near it (0.40 * 27^2 * 0.01 =
  2.92 m/s^2) is in a real curve -- no verdict in 8 s; 30 % (2.19) is not enough -- a phantom (kills 0.45 / 0.25)."""
  c = armed()
  v, k = 27.0, 0.01
  for n in range(160):
    lat = share * v * v * k if n * v * DT > 100.0 - v * 0.5 else 0.0
    drive(c, 1, v, a_pred=4.0, a_req=1.0, k_bind=k, s_bind=100.0, cur_lat=lat)
  assert c.stopping == verdict


def test_an_imminent_phantom_is_released_2_s_after_arrival():
  """a curve that stays 36 m (1.33 s, < 1.5 s) ahead and never brings any lateral: arrival at 36 + 27 = 63 m, the 47th
  frame after the start (1.35 m each); the verdict exactly 40 frames (2.0 s) later, the 87th (kills a grace of 2.5 s,
  an imminence of 1.2 s and an arrival margin of 0.8 s: verdicts at the 97th, 47th and 83rd frames)."""
  c = armed()
  seen = []
  for _ in range(120):
    drive(c, 1, 27.0, a_pred=4.0, a_req=1.0, k_bind=0.01, s_bind=36.0)
    seen.append(c.stopping)
  assert seen.index("phantom") == 87                      # seen[0] is the start frame (frame 0)


def test_the_v_off_band_is_1_m_per_s():
  """after the car dropped below 8.0 m/s the stage stays without effect at 8.6 m/s and takes the curve back at 9.0 m/s
  (literal speeds: the delta reviewer's N24, a 0.5 m/s band, re-took it at 8.6)."""
  c = armed(stage=1)
  drive(c, 5, 27.0, a_pred=4.0, a_req=1.6)
  drive(c, 5, 7.9, a_pred=4.0, a_req=1.6)
  assert drive(c, 3, 8.6, a_pred=4.0, a_req=1.6)[-1] == math.inf
  assert drive(c, 3, 9.0, a_pred=4.0, a_req=1.6)[-1] < 0.0


def test_a_phantom_verdict_keeps_a_running_alert_while_the_car_turns():
  """review D-A: the warning is never dropped while the car is visibly turning -- a verdict releases the brake, but a
  running alert stays until the projection drops below 2.6 (its own hysteresis); a gas press still ends it at once."""
  for gas_after in (False, True):
    c = armed(stage=1)
    kw = {"a_pred": 4.0, "a_req": 1.0, "k_bind": 0.01, "s_bind": 100.0, "peak": 3.0}
    drive(c, 90, 27.0, cur_lat=1.6, **kw)                 # alert on; 1.6 < 35 % of 27^2 * 0.01 near the point
    assert c.alert
    drive(c, 30, 27.0, cur_lat=1.6, **kw)                 # past arrival: the phantom verdict, the release, inhibited
    assert c.stopping == "phantom" and c.inhibit
    assert c.alert                                        # still turning (1.6 >= 1.5): the warning stays
    if gas_after:
      drive(c, 1, 27.0, cur_lat=1.6, gas=True, **kw)
      assert not c.alert
    else:
      drive(c, 5, 27.0, cur_lat=1.0, **kw)                # the car stops turning: the warning ends
      assert not c.alert


def to_phantom_verdict(c, cur_lat, **kw):
  for _ in range(60):
    if c.stopping:
      break
    drive(c, 1, 27.0, cur_lat=cur_lat, **kw)
  assert c.stopping == "phantom"


@pytest.mark.parametrize("how", ["stops_turning_in_the_ramp", "inactive", "below_v_off"])
def test_a_kept_warning_ends_once_the_car_stops_turning_or_the_stage_is_off(how):
  """the warning kept after a verdict (review D-A) ends at once -- still inside the release ramp -- when the car stops
  turning (< 1.5 m/s^2), when longitudinal control is off, or below V_OFF (8 m/s)."""
  c = armed(stage=1)
  kw = {"a_pred": 4.0, "a_req": 1.0, "k_bind": 0.01, "s_bind": 100.0, "peak": 3.0}
  drive(c, 90, 27.0, cur_lat=1.6, **kw)
  assert c.alert
  to_phantom_verdict(c, 1.6, **kw)
  assert c.state == cs.RELEASING and c.alert
  if how == "stops_turning_in_the_ramp":
    drive(c, 1, 27.0, cur_lat=1.0, **kw)
    assert c.state == cs.RELEASING
  elif how == "inactive":
    drive(c, 1, 27.0, cur_lat=1.6, active=False, **kw)
  else:
    drive(c, 1, 7.5, cur_lat=1.6, **kw)
  assert not c.alert


def test_after_a_verdict_no_new_warning_and_the_next_curve_keeps_its_own():
  """after a phantom verdict no NEW warning is raised for that curve, even when the projection climbs to 3.0 while the
  car turns (only a running one is kept); a gas press in that curve does not take the kept warning from the next one."""
  c = armed(stage=1)
  kw = {"a_pred": 4.0, "a_req": 1.0, "k_bind": 0.01, "s_bind": 100.0}
  drive(c, 90, 27.0, cur_lat=1.6, peak=2.0, **kw)         # no warning: the projection 2.0 < 2.8
  to_phantom_verdict(c, 1.6, peak=2.0, **kw)
  alerts = []
  for _ in range(60):
    drive(c, 1, 27.0, cur_lat=1.6, peak=3.0, **kw)
    alerts.append(c.alert)
  assert c.inhibit and not any(alerts)
  drive(c, 1, 27.0, cur_lat=1.6, peak=3.0, gas=True, **kw)
  drive(c, 60, 27.0)                                      # the curve is passed
  assert c.state in (cs.IDLE, cs.RISE)
  drive(c, 10, 27.0, a_pred=3.0, a_req=0.1)               # the next curve
  assert c.state == cs.ARMED
  drive(c, 90, 27.0, cur_lat=1.6, peak=3.0, **kw)
  assert c.alert
  to_phantom_verdict(c, 1.6, peak=3.0, **kw)
  drive(c, 30, 27.0, cur_lat=1.6, peak=3.0, **kw)
  assert c.inhibit and c.alert                            # kept while turning: the last curve's gas press is gone


def test_without_a_binding_curvature_there_is_no_lateral_evidence():
  """a brake whose binding point has no curvature and no position (k = 0: nothing to compare the realised lateral
  with) is never 'confirmed' (0 >= 0.35 * v^2 * 0 must not count): after 2.0 m/s^2 and then 1.0 the 12 s cap releases it."""
  c = armed()
  kw = {"a_pred": 4.0, "a_req": 1.0, "k_bind": 0.0}
  drive(c, 20, 27.0, cur_lat=2.0, **kw)
  drive(c, 280, 27.0, cur_lat=1.0, **kw)
  assert c.stopping == "time_cap"


def test_a_stopped_application_does_not_rebrake_after_a_planner_reset():
  """after the time cap (or the phantom rule) has stopped an application, a planner reset on the way out (active False,
  which ends a brake without the release ramp) must not clear that verdict: the same curve's demand, however large,
  never brakes again."""
  c = armed()
  drive(c, int(cs.BRAKE_MAX_S / DT) + 2, 27.0, a_pred=4.0, a_req=1.6)    # no lateral evidence: the cap fires
  assert c.stopping == "time_cap" and c.state == cs.RELEASING
  drive(c, 1, 27.0, a_pred=4.0, a_req=1.6, active=False)
  assert c.state == cs.ARMED
  outs = drive(c, 40, 27.0, a_pred=4.0, a_req=1.6)
  assert all(o == math.inf for o in outs) and c.inhibit


def braking_states_until(c, n, v, stop_on="time_cap", **kw):
  """drive frame by frame; returns (BRAKING-state frames before the verdict, total frames until it) -- or (frames, None)
  when no verdict came within n frames."""
  k_brake = 0
  for i in range(n):
    drive(c, 1, v, **kw)
    if c.stopping == stop_on:
      return k_brake, i + 1
    if c.state == cs.BRAKING:
      k_brake += 1
  return k_brake, None


def test_one_application_without_lateral_evidence_is_capped_at_12_s():
  """backstop (review D-A): an application with NO lateral evidence -- the car not turning (< 1.5 m/s^2) and nothing
  realised near the binding point -- brakes at most 12.0 s (240 frames, a literal: the cap is the constant under test),
  so it never sheds more than cap * 12 s; then no effect and no alert until that curve is passed."""
  c = armed()
  k_brake, at = braking_states_until(c, 300, 27.0, a_pred=4.0, a_req=1.0, peak=3.0)
  assert at is not None and k_brake == 240                # 240 frames in BRAKING, then the verdict
  outs = drive(c, 40, 27.0, a_pred=4.0, a_req=1.0, peak=3.0)
  assert c.inhibit and not c.alert and all(o == math.inf for o in outs[-20:])


def test_the_time_cap_never_releases_a_turning_car():
  """review D-A: 20 s of braking in a curve the car is visibly turning through (3.0 m/s^2): never capped, still braking,
  and the alert (projection 3.0 > 2.8) stays on throughout -- the curve-end / release logic governs, not a clock."""
  c = armed()
  alerts = []
  for _ in range(400):
    drive(c, 1, 27.0, a_pred=4.0, a_req=1.0, peak=3.0, cur_lat=3.0)
    alerts.append(c.alert)
  assert c.stopping == "" and c.state == cs.BRAKING and not c.inhibit
  assert all(alerts[cs.ALERT_ON_FRAMES:])


def test_the_time_cap_respects_lateral_realised_near_the_binding_point():
  """lateral evidence is also what the car realised near the binding point (>= 35 % of the predicted v^2*k): a car that
  turned 2.0 m/s^2 there (0.35 * 27^2 * 0.005 = 1.28) and turns only 1.0 now is in a confirmed curve -- 15 s of braking,
  no cap, no phantom. Without that evidence the same application is released (here by the phantom rule first: the
  point stayed imminent 2 s after the car reached it); with no binding point at all, by the cap at 12 s."""
  kw = {"a_pred": 4.0, "a_req": 1.0, "k_bind": 0.005, "s_bind": 20.0}
  for lat_near, verdict in ((2.0, ""), (1.0, "phantom")):
    c = armed()
    drive(c, 20, 27.0, cur_lat=lat_near, **kw)            # passing the binding point
    drive(c, 280, 27.0, cur_lat=1.0, **kw)
    assert c.stopping == verdict, lat_near
  c = armed()
  drive(c, 20, 27.0, a_pred=4.0, a_req=1.0, k_bind=0.005, cur_lat=2.0)   # turning, but no binding point to confirm
  drive(c, 280, 27.0, a_pred=4.0, a_req=1.0, k_bind=0.005, cur_lat=1.0)
  assert c.stopping == "time_cap"


def ramp_run(stage, v0, R, x_curve, length, secs=60.0):
  """the review's long-ramp probe as a test (review-delta-scripts/probe_timecap.py): closed loop on speed with the
  measured actuator lag (0.33 s dead time, then a 0.09 s first-order lag), a straight approach at v0, then a constant
  radius R from x_curve for `length` metres; the model plan shows it exactly; in the curve the car turns at v^2/R.
  Returns per-frame (v, in_curve, state, stopping, alert, peak_proj, brake_t)."""
  c = core(stage)
  buf = [0.0] * int(round(0.33 / DT))
  alpha = 1.0 - math.exp(-DT / 0.09)
  y, v, s = 0.0, v0, 0.0
  rows = []
  for _ in range(int(secs / DT)):
    px = v * T
    wz = np.where((px >= x_curve - s) & (px <= x_curve + length - s), v / R, 0.0)
    in_curve = x_curve <= s <= x_curve + length
    c.evaluate(v, px, wz, np.full(len(T), v), False)
    out = c.step(v, True, False, False, False, v * v / R if in_curve else 0.0)
    buf.append(min(0.0, out) if math.isfinite(out) else 0.0)
    y += alpha * (buf.pop(0) - y)
    rows.append((v, in_curve, c.state, c.stopping, c.alert, c.peak_proj, c.brake_t))
    v = max(v + y * DT, 0.0)
    s += v * DT
    if s > x_curve + length + 50.0:
      break
  return rows


# the review's four long ramps (probe_timecap.txt: the old cap fired IN all four at stage 1, at 2.6-5.1 m/s^2), and the
# d9 geometry (000001d9 20:08-20:18: braking from 30 m/s for a right-hander of R 124 m seen 5.8 s ahead; closed loop
# that application braked 10.30 s at stage 1 -- here a 400 m curve makes it brake past 12 s)
RAMPS = [(33.0, 120.0, 300.0, 700.0), (33.0, 90.0, 300.0, 500.0), (30.0, 130.0, 250.0, 600.0), (36.0, 150.0, 330.0, 800.0),
         (30.0, 124.0, 174.0, 400.0)]


@pytest.mark.parametrize("stage", [1, 2])
@pytest.mark.parametrize("v0,R,x_curve,length", RAMPS)
def test_a_long_real_ramp_is_braked_through_without_a_verdict(stage, v0, R, x_curve, length):
  """review D-A: in a real curve the car turns through, no time cap and no phantom verdict ever fires; the stage keeps
  braking until the car is at the curve's target speed (sqrt(2.5 R)); once on, the alert is never dropped while the
  projection stays >= 2.6 (it ends only through its own off-hysteresis)."""
  rows = ramp_run(stage, v0, R, x_curve, length)
  assert not any(r[3] for r in rows)                        # no verdict, ever
  v_t = math.sqrt(2.5 * R)
  assert min(r[0] for r in rows if r[1]) <= v_t + 0.5        # braked down to the curve's target speed, in the curve
  for prev, cur in zip(rows, rows[1:], strict=False):
    if prev[4] and not cur[4]:
      assert prev[5] < cs.A_ALERT_OFF                        # an alert_off only after the projection dropped
  if stage == 1:
    assert max(r[6] for r in rows) > 12.0                    # these ramps brake past the old 12 s cap at stage 1
    assert any(r[4] for r in rows if r[1])                   # ... and warn in the curve (too fast even at the cap)


def test_brake_release_rate_bounded_even_with_a_fast_a_req_filter(monkeypatch):
  """in BRAKING the J_RELEASE limit backs up the slow a_req filter: with the filter made instant, a demand that falls
  from 1.4 to 0.5 (still a brake demand) is released at <= J_RELEASE per frame, never in one step."""
  monkeypatch.setattr(cs, "TAU_REQ_DOWN", 1e-3)
  c = armed()
  drive(c, 40, 27.0, a_pred=5.0, a_req=1.4)
  assert c.output == pytest.approx(-1.4)
  outs = drive(c, 30, 27.0, a_pred=4.0, a_req=0.5)
  assert c.state == cs.BRAKING
  d = np.diff([-1.4] + outs)
  assert np.max(d) <= cs.J_RELEASE * DT + 1e-9
  assert outs[-1] == pytest.approx(-0.5)                  # it did release, at the bounded rate


# --- episode end, hand-back guard ---------------------------------------------------------------------------------------
def test_hold_cap_never_accelerates_past_the_target():
  c = armed()
  outs = drive(c, 20, 20.0, a_pred=2.2, a_req=0.0, v_target=20.0)
  assert all(o == 0.0 for o in outs)
  outs = drive(c, 20, 18.0, a_pred=2.2, a_req=0.0, v_target=20.0)
  assert all(o == pytest.approx(min(cs.HOLD_GAIN * 2.0, cs.HOLD_CAP_MAX)) for o in outs)


def test_episode_holds_while_lateral_and_ends_then_rises():
  c = armed()
  drive(c, 100, 22.0, a_pred=1.0, a_req=0.0, cur_lat=1.6)    # in the curve: lateral 1.6 > 1.5
  assert c.state == cs.ARMED
  drive(c, 19, 22.0, a_pred=1.0, a_req=0.0, cur_lat=1.0)
  assert c.state == cs.ARMED
  outs = drive(c, 200, 22.0, a_pred=1.0, a_req=0.0, cur_lat=1.0)
  assert outs[0] < cs.RISE_END
  fin = [o for o in outs if math.isfinite(o)]
  d = np.diff(fin)
  assert np.all(d <= cs.J_RISE * DT + 1e-9) and np.all(d >= 0)
  # the rise takes (RISE_END - start) / J_RISE seconds, frame by frame -- never a step out of the curve
  assert len(fin) >= int((cs.RISE_END - fin[0]) / (cs.J_RISE * DT)) - 1
  assert c.state == cs.IDLE and outs[-1] == math.inf


def test_gas_inhibits_until_the_curve_is_passed():
  c = armed()
  drive(c, 20, 27.0, a_pred=4.0, a_req=1.0)
  assert c.state == cs.BRAKING
  outs = drive(c, 1, 27.0, a_pred=4.0, a_req=1.0, gas=True, active=False)   # the car: a gas press resets the planner
  assert outs[-1] == math.inf and c.inhibit
  outs = drive(c, 60, 27.0, a_pred=4.0, a_req=1.5)            # gas released, same curve: still no effect, no alert
  assert all(o == math.inf for o in outs) and not c.alert
  drive(c, 21, 27.0, a_pred=1.0, a_req=0.0)                   # the curve passes
  assert not c.inhibit and c.state == cs.IDLE
  drive(c, 10, 27.0, a_pred=3.0, a_req=1.0)                   # the next curve arms normally
  assert c.state in (cs.ARMED, cs.BRAKING)


def test_planner_reset_ends_the_brake_without_a_ramp():
  c = armed()
  drive(c, 20, 27.0, a_pred=4.0, a_req=1.0)
  outs = drive(c, 3, 27.0, a_pred=4.0, a_req=1.0, active=False)
  assert all(o == math.inf for o in outs) and c.state == cs.ARMED


def test_below_v_off_no_effect():
  c = armed(v=27.0)
  outs = drive(c, 5, cs.V_OFF - 0.1, a_pred=4.0, a_req=1.0)
  assert all(o == math.inf for o in outs)


def test_v_off_band_no_toggling():
  """below V_OFF the stage lets go of the curve and takes it back only at >= V_OFF + V_OFF_BAND: a speed hovering
  around 8 m/s in a tight curve does not switch the stage (nor SCC-V) on and off every frame."""
  v = FakeVision()
  c = CurveSpeedPreview(stage=1, scc_vision=v)
  run_with_vision(c, v, 20, 27.0, a_pred=4.0, a_req=1.0)
  assert c.state == cs.BRAKING and not v.enabled
  outs, seen = [], []
  for i in range(40):
    sp = cs.V_OFF - 0.1 if i % 2 == 0 else cs.V_OFF + 0.9 * cs.V_OFF_BAND
    outs += drive(c, 1, sp, a_pred=4.0, a_req=1.0)
    v._update_params()
    seen.append(v.enabled)
  assert all(o == math.inf for o in outs) and all(seen)     # let go once, no toggling inside the band
  outs = drive(c, 1, cs.V_OFF + cs.V_OFF_BAND, a_pred=4.0, a_req=1.0)
  v._update_params()
  assert outs[-1] < math.inf and not v.enabled              # back at the top of the band: the stage has the curve


# --- the alert ------------------------------------------------------------------------------------------------------
def test_alert_on_off_with_hysteresis():
  c = armed()
  drive(c, cs.ALERT_ON_FRAMES - 1, 27.0, a_pred=5.0, a_req=1.5, peak=3.0)
  assert not c.alert
  drive(c, 1, 27.0, a_pred=5.0, a_req=1.5, peak=3.0)
  assert c.alert
  drive(c, 40, 27.0, a_pred=5.0, a_req=1.5, peak=2.7)          # between 2.6 and 2.8: holds
  assert c.alert
  drive(c, cs.ALERT_OFF_FRAMES, 27.0, a_pred=5.0, a_req=1.5, peak=2.5)
  assert not c.alert


def test_no_alert_when_the_cap_is_enough_or_idle():
  c = armed()
  drive(c, 100, 27.0, a_pred=5.0, a_req=1.0, peak=2.79)
  assert not c.alert
  c = core()
  drive(c, 100, 10.0, a_pred=5.0, a_req=1.0, peak=9.0)         # below the entry floor: never armed, never alerts
  assert not c.alert


def test_apply_adds_the_event_only_while_alerting():
  class Ev:
    def __init__(self):
      self.names = []

    def add(self, n):
      self.names.append(n)

  class Obj:
    def __init__(self, **kw):
      self.__dict__.update(kw)

  px, wz, vx, _ = plan(30.0, 60.0, 1.0 / 100.0)
  sm = {'modelV2': Obj(position=Obj(x=list(px)), orientationRate=Obj(z=list(wz)), velocity=Obj(x=list(vx)),
                       meta=Obj(laneChangeState=0)),
        'carState': Obj(gasPressed=False, leftBlinker=False, rightBlinker=False),
        'controlsState': Obj(curvature=0.0)}
  c = CurveSpeedPreview(stage=1)
  ev = Ev()
  out = 0.5
  for _ in range(40):
    out = c.apply(sm, 0.5, 30.0, True, events_sp=ev)
  assert out < 0 and c.alert
  assert len(ev.names) >= 1
  assert not c.failed


def test_alert_timing_written_out():
  """the alert's on/off timing in frames of the 20 Hz planner, as literals (review mutant R13 changed the constant the
  hysteresis test reads): on at the 5th frame (0.25 s) of a projected peak > 2.8, off at the 10th frame (0.5 s) below
  2.6, held in between."""
  c = armed()
  drive(c, 4, 27.0, a_pred=5.0, a_req=1.5, peak=3.0)
  assert not c.alert
  drive(c, 1, 27.0, a_pred=5.0, a_req=1.5, peak=3.0)
  assert c.alert
  drive(c, 9, 27.0, a_pred=5.0, a_req=1.5, peak=2.5)
  assert c.alert
  drive(c, 1, 27.0, a_pred=5.0, a_req=1.5, peak=2.5)
  assert not c.alert


def _curve_alert():
  from openpilot.cereal import custom
  from openpilot.sunnypilot.selfdrive.selfdrived import events as evsp
  return evsp, evsp.EVENTS_SP[custom.OnroadEventSP.EventName.curveSpeedTooFast]


def test_alert_contract_priority_text_and_sound():
  """the user-facing contract (review D1 / D10; mutants R04 priority, R05 silent and textless): LOWEST priority, the
  texts, one prompt chime, a mid userPrompt banner, no HUD icon, raised as a WARNING (engaged) only."""
  from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET, Priority
  evsp, ev = _curve_alert()
  assert set(ev) == {ET.WARNING}
  a = ev[ET.WARNING]
  assert a.priority == Priority.LOWEST
  assert a.alert_text_1 == "Too Fast for the Curve Ahead"
  assert a.alert_text_2 == "Slow down if needed"
  assert a.audible_alert == evsp.AudibleAlert.prompt
  assert a.alert_status == evsp.AlertStatus.userPrompt
  assert a.alert_size == evsp.AlertSize.mid
  assert a.visual_alert == evsp.VisualAlert.none


def _shown(other, other_is_sp, curve_first):
  """the REAL selfdrived alert path (Events / EventsSP.create_alerts -> AlertManager.add_many / process_alerts, as
  selfdrived.update_alerts): the alert the driver sees 1 s after the second of the two alerts started."""
  from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
  from openpilot.selfdrive.selfdrived.events import Events, ET
  from openpilot.cereal import custom
  evsp, _ = _curve_alert()
  types = [ET.PERMANENT, ET.WARNING]
  am = AlertManager()
  for frame in range(1, 160):
    ev, evs = Events(), evsp.EventsSP()
    if frame >= (1 if curve_first else 40):
      evs.add(custom.OnroadEventSP.EventName.curveSpeedTooFast)
    if other is not None and frame >= (40 if curve_first else 1):
      (evs if other_is_sp else ev).add(other)
    am.add_many(frame, ev.create_alerts(types, [None] * 6) + evs.create_alerts(types, [None] * 6))
    am.process_alerts(frame, set())
  return am.current_alert


def test_curve_alert_alone_is_shown_with_its_chime():
  a = _shown(None, False, True)
  evsp, _ = _curve_alert()
  assert a.alert_text_1 == "Too Fast for the Curve Ahead" and a.audible_alert == evsp.AudibleAlert.prompt


SAFETY_ALERTS = [("steerSaturated", False), ("fca11CameraBraking", True), ("fca11Unavailable", True),
                 ("fca11Divergence", True), ("driverDistracted1", False), ("driverUnresponsive1", False),
                 ("driverDistracted2", False), ("fcw", False)]


@pytest.mark.parametrize("curve_first", [True, False])
@pytest.mark.parametrize("name,is_sp", SAFETY_ALERTS)
def test_safety_alerts_win_over_the_curve_alert(name, is_sp, curve_first):
  """Take Control, camera braking, FCA11 Braking Unavailable / Safety Mismatch, DM levels 1-2 and FCW are shown, not
  the curve alert, whichever started first (a priority tie goes to the newer alert: the curve alert must be strictly
  lower than all of them)."""
  from openpilot.cereal import log, custom
  enum = custom.OnroadEventSP.EventName if is_sp else log.OnroadEvent.EventName
  a = _shown(getattr(enum, name), is_sp, curve_first)
  assert a.alert_text_1 != "Too Fast for the Curve Ahead"
  assert a.alert_text_1 or a.alert_text_2


# --- properties ------------------------------------------------------------------------------------------------------
def test_property_never_in_the_gap_and_jerk_bounded():
  rng = random.Random(12)
  for _ in range(60):
    c = core(rng.choice((1, 2)))
    prev = None
    for _ in range(400):
      v = rng.choice((9.0, 16.0, 22.0, 30.0))
      a_req = rng.choice((0.0, 0.1, 0.29, 0.31, 0.79, 0.81, 1.19, 1.21, 2.0))
      a_pred = rng.choice((0.0, 1.4, 1.6, 2.1, 3.5))
      o = drive(c, rng.randint(1, 15), v, a_pred=a_pred, a_req=a_req, v_target=rng.choice((15.0, 25.0, math.inf)),
                peak=rng.choice((0.0, 2.7, 3.2)), active=rng.random() > 0.05, gas=rng.random() < 0.01,
                cur_lat=rng.choice((0.0, 1.6)))
      for x in o:
        assert not in_gap(x), x
        assert x == math.inf or x >= -c.cap - 1e-9
        if prev is not None and math.isfinite(prev) and math.isfinite(x) and prev <= cs.A_BRAKE_MIN and x <= cs.A_BRAKE_MIN:
          assert -(cs.J_ONSET_HARD * DT) - 1e-9 <= x - prev <= cs.J_RELEASE * DT + 1e-9, (prev, x)
        prev = x


def test_closed_loop_curve_is_slowed_to_the_budget():
  """kinematic closed loop (no lag): a 128 m right-hander 180 m out at 27 m/s needs ~1.4 m/s^2 -- stage 2 (cap 1.5)
  makes it under 2.8 without an alert, stage 1 (cap 1.0) cannot and alerts."""
  for stage, ok in ((2, True), (1, False)):
    c = core(stage)
    v, s, k = 27.0, 0.0, 1.0 / 128.0
    curve_at, length = 180.0, 150.0
    peak = 0.0
    alerted = False
    while s < curve_at + length:
      d = curve_at - s
      px = v * T
      kap = np.where((px >= d) & (px <= d + length), k, 0.0)
      c.evaluate(v, px, kap * v, np.full(len(T), v), False)
      in_curve = 0 <= -d <= length
      out = c.step(v, True, False, False, False, v * v * k if in_curve else 0.0)
      alerted |= c.alert
      a = min(0.0, out)
      v = max(v + a * DT, 0.0)
      s += v * DT
      if in_curve:
        peak = max(peak, v * v * k)
    assert (peak <= 2.8) == ok, (stage, peak)
    assert alerted == (not ok)

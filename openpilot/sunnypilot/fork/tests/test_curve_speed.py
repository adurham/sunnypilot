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
          left=False, right=False, cur_lat=0.0):
  """step the state machine n frames on FIXED evaluate() outputs (white-box)."""
  outs = []
  for _ in range(n):
    c.a_pred, c.a_req, c.v_target, c.k_bind, c.peak_proj = a_pred, a_req, v_target, k_bind, peak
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


def test_scc_vision_forced_off_only_when_on():
  class Vision:
    def __init__(self):
      self.enabled = True
      self.reads = 0

    def _update_params(self):
      self.reads += 1
      self.enabled = True              # the param says ON

  v_off, v_on = Vision(), Vision()
  CurveSpeedPreview(stage=0, scc_vision=v_off)
  CurveSpeedPreview(stage=1, scc_vision=v_on)
  v_off._update_params()
  v_on._update_params()
  assert v_off.enabled is True
  assert v_on.enabled is False and v_on.reads == 1     # the param is still read, then overridden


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
  drive(c, 4, 27.0, a_pred=4.0, a_req=1.0)
  assert c.state == cs.BRAKING
  drive(c, 14, 27.0, a_pred=2.0, a_req=0.0)              # a_req gone, but < 1.0 s of brake: still braking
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

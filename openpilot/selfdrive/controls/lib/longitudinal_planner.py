#!/usr/bin/env python3
import functools
import math
import numpy as np

from openpilot.cereal import custom
import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.fork.stop_commit import StopCommit
from openpilot.sunnypilot.fork.no_close import NoCloseCap
from openpilot.sunnypilot.fork.min_gap_floor import MinGapFloor
from openpilot.sunnypilot.fork.standstill_launch import StandstillBlinkerHold, finite_or_none, LAUNCH_CONFIRM_FRAMES
from opendbc.sunnypilot.car.hyundai.cruise_delivery import CRUISE_MAP_DRIVE_MODES, cruise_delivery_ceiling
from openpilot.sunnypilot.fork.curve_speed import CurveSpeedPreview
from openpilot.sunnypilot.fork.launch_style import LaunchStyle, LaunchInputs, nearest_lead_d, plan_speed_at, PLAN_T4, \
  EXIT_REASONS, IDLE as LS_IDLE
from openpilot.sunnypilot.fork.lead_forecast import lead_forecast_enabled
from openpilot.sunnypilot.fork.nolead_stop_hold import NoLeadStopHold

DRIVER_GO_BUTTONS = ('resumeCruise', 'accelCruise')  # fork (lane G1): RES / SET+ = "go" (selfdrive/car/cruise.py:220)
# fork (0063, review D2): LOG-ONLY telemetry of the cruise-delivery ceiling binding (cloudlog, no message field). An
# episode ends after CEIL_EPISODE_END unbound planner ticks in a row (1 s at 20 Hz) and is logged once when it ends, at
# most one event per CEIL_LOG_MIN_GAP ticks (10 s); suppressed episodes are counted into the next event.
CEIL_EPISODE_END = 20
CEIL_LOG_MIN_GAP = 200

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


# fork (G4): lookup table for the turn (lateral) accel budget. Upstream dropped it together with the chill/ACC cruise
# path (#39097); the fork still needs it to turn-limit the e2e launch candidate below.
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20., 40.]

# fork (cycle 1): far-lead e2e gate thresholds (see LongitudinalPlanner.update_e2e_gate). Enter is strict, stay is
# looser (hysteresis); gap factors multiply the MPC's desired distance STOP_DISTANCE + t_follow * v_ego.
E2E_GATE_MIN_SPEED = 3.0      # m/s, gate only above
E2E_GATE_ENTER_GAP = 1.2
E2E_GATE_ENTER_TTC = 12.0     # s
E2E_GATE_ENTER_VREL = -3.0    # m/s
E2E_GATE_ENTER_MPC = -0.1     # m/s^2
E2E_GATE_STAY_GAP = 1.1
E2E_GATE_STAY_TTC = 8.0
E2E_GATE_STAY_VREL = -3.5
E2E_GATE_STAY_MPC = -0.2
E2E_GATE_ENTER_FRAMES = 10    # 0.5 s at 20 Hz
# lead-decel veto (cycle 1 audit, 168 17:14:55): the gate may not enter, and drops at once, while the lead is braking.
# leadOne.aLeadK is the lead's ABSOLUTE accel (m/s^2, negative = lead decelerating): radard's Kalman accel state for a
# radar track, or modelV2.leadsV3[0].a[0] for a vision-only lead (get_RadarState_from_vision; on the Elantra N every
# lead is vision-only). It is the same value the MPC extrapolates the lead with (long_mpc.process_lead).
E2E_GATE_ENTER_ALEAD = -0.5   # m/s^2, enter only while aLeadK > this
E2E_GATE_STAY_ALEAD = -0.8    # m/s^2, exit the first frame aLeadK <= this
# ENTER tests the 0.3 s median of aLeadK (a 1-2 frame vision spike must not block entry) AND the raw aLeadK against the
# stay threshold, so a lagging median can never admit a frame the raw stay test would drop: ENTER stays a subset of STAY.
# STAY is unfiltered (raw aLeadK, first-frame release).
E2E_GATE_ENTER_ALEAD_MEDIAN_FRAMES = 6  # 0.3 s at 20 Hz
# closing-rate veto (cycle 2, route 169 16b cut-in at t=1647.0): the gate must never hold speed up toward a lead that is
# still closing fast. The gap and TTC floors above are TTC-scaled, so the further the lead the LARGER the closing rate
# they tolerate (at 1.96x d_des, TTC 12 s allows -7 m/s of closure), and vRel > -3.0 alone let a lead cut in at 116 m
# and still closing -2.0 m/s be gated: the model's wish -0.06 was raised to +0.67 and the car kept accelerating toward
# it until the driver braked. Veto = never enter and drop at once while, inside E2E_GATE_VREL_CLOSE_GAP x d_des (the
# region where the gate actually acts: every intended-case entry on the owner's drives was 1.27-1.86x), the lead is
# closing faster than E2E_GATE_STAY_VREL_CLOSE; ENTER additionally tests the 0.3 s median against the tighter
# E2E_GATE_ENTER_VREL_CLOSE (vRel is a noisy derivative of a noisy vision range: on 16a, raw -1.5 alone cut a 131-frame
# legitimate follow, the median cut 17) and the raw floor, so ENTER stays a subset of STAY.
E2E_GATE_ENTER_VREL_CLOSE = -1.5  # m/s, enter needs median_0.3s(vRel) > this
E2E_GATE_STAY_VREL_CLOSE = -2.0   # m/s, stay needs raw vRel > this (first-frame exit)
E2E_GATE_VREL_CLOSE_GAP = 3.0     # x d_des, the closing veto applies only inside this ratio (0.5x margin on the
#                                  incident frame at 1.96x under the replay's t_follow, 2.49x under stock 1.45 s)
# rebound latch: the gate turned ON at 1647.015 only because vRel crossed back above its -3.0 enter floor after peaking
# at -7.2. vRel crossing back is not "the approach ended" - it is noise on a lead that cut in 2 s earlier. Once a raw
# vRel <= E2E_GATE_ENTER_VREL (the gate's own idea of a fast closure, never present in the 168 trace it was built for:
# min -2.65) has been seen, no entry for E2E_GATE_REBOUND_FRAMES, and the latch only counts down on frames whose raw
# vRel is clear of the veto band (a frame inside the band freezes it: ambiguous -> fail toward OFF, stock behaviour).
E2E_GATE_REBOUND_FRAMES = 80      # 4.0 s at 20 Hz
E2E_GATE_ENTER_VREL_MEDIAN_FRAMES = 6  # 0.3 s at 20 Hz, same window as the aLeadK median
# comfort cap (cycle 3, routes 16d/16f 2026-10-26): the gate's job is to stop the model braking for a lead it can see
# far ahead -- NOT to hand the car the MPC's gap-chasing ask. Measured on the deployed gate (replayed frame-by-frame
# from the rlogs, gate decision from this very function): the gate is on for 25-32 % of long-active time and, uncapped,
# the plan asks > 0.3 m/s^2 for 3.7x as long as it would without the gate (16d 64.7 s vs 17.5 s) and > 0.8 m/s^2 for
# 30x as long (3.1 s vs 0.1 s); 11 of 18 gate episodes were followed by a brake within 8 s. The owner's words: "we
# haven't hit the max yet, let me race to it, oh but now we're too close, I need to brake". So the raise target is
# min(mpc, E2E_GATE_MAX_RAISE): the model still may not BRAKE for a far, slow-closing lead, but the gate can never
# command more than a comfortable acceleration on its own. 0.4 m/s^2 removes every gate-caused frame above 0.8 (the
# hard-accel tail falls back to the pre-gate baseline) while keeping the anti-lag behaviour the gate was built for
# (the lagging case measured +0.04 model vs +0.81 MPC -> the car now accelerates at 0.4 instead of sticking at 0.04).
E2E_GATE_MAX_RAISE = 0.4      # m/s^2, ceiling on the accel the gate itself may add
# stop-plan veto (lane C, routes 193 #3 / 194 #6): the gate exists to stop the model braking EARLY for a far lead; it must
# never overrule the model braking for a STOP of its own (a red light / stop sign with the lead driving away through it).
# On 193 t=229 and 194 t=681 the lead was pulling away (vRel +1.4..+6.6) at 28-30 m, the model asked -1.04 / -1.41 with its
# own plan falling to 0.82 / 1.23 m/s, and the gate published +0.40: the car accelerated into the stop until the driver
# braked. Archive census (2,381 segments, 21 with a gate raise of a braking wish): model plan v_min <= 2.0 m/s in 4
# segments, the driver braked within 0.69-1.36 s in all 4; v_min >= 5.25 m/s in the other 17 (the follow cases the gate
# was built for). So: no entry and same-frame exit while min(modelV2.velocity.x) <= this (model_plans_stop, fed to the gate
# through its existing should_stop_e2e input).
E2E_GATE_STOP_PLAN_V = 2.0    # m/s


class _NoLaunchStyleField(Exception):
  """fork (lane launch-style): the cereal in use predates longitudinalPlanSP.launchStyle - skip its fill silently."""


def model_plans_stop(plan_v) -> bool:
  """lane C stop-plan veto: True while the model's own velocity plan falls to <= E2E_GATE_STOP_PLAN_V somewhere in its
  horizon. An empty or non-finite plan is NOT a stop (the gate keeps its old behaviour)."""
  v = [float(x) for x in plan_v]
  if not v or not all(math.isfinite(x) for x in v):
    return False
  return min(v) <= E2E_GATE_STOP_PLAN_V


def model_plan_travel(plan_x) -> float | None:
  """fork (stop-creep, 2026-11-29): how far the model plans to drive over its 10 s horizon (modelV2.position.x[-1], m). The
  intent test of the standstill roll-in hold (fork/standstill_launch.py): a launch plans 21-70 m, a model-flag flicker -0.4..+7.
  An empty or non-finite plan is None = no evidence of intent (the hold then falls back to its frame count)."""
  try:
    if len(plan_x) == 0:  # fork (row 184): an EMPTY capnp list raises ZeroDivisionError on [-1], not IndexError
      return None
    x = float(plan_x[-1])
  except (TypeError, ValueError, IndexError):
    return None
  return x if math.isfinite(x) else None


def turn_accel_limit(v_ego, angle_steers, CP):
  """Longitudinal accel budget left over after the lateral (turn) demand, from the a_total_max(v) ellipse
  (formerly also used by the ACC cruise candidate). Returns sqrt(a_total_max^2 - a_y^2) >= 0.
  angle_steers is the effective (offset-removed) road-wheel angle in degrees; abs() so a
  left/right turn both limit."""
  a_total_max = np.interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
  a_y = abs(v_ego ** 2 * angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase))
  return math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


@functools.cache
def _precap_source_values() -> frozenset[int]:
  """fork (2026-11-20): the values the log field noClose.preCapSource can NAME -- the enumerants of the field's OWN enum
  (custom.capnp NoClose.Candidate), not of the LongitudinalPlanSource it mirrors. pycapnp accepts any int in 0..65535
  on an enum WRITE and only raises outside it, and a value that is not an enumerant then makes every reader's
  str()/to_dict() raise, so the fill checks against this before it writes. Resolved on first use, inside the fill's
  guard, so a cereal build without the appended struct cannot break this module's import."""
  return frozenset(int(v) for v in custom.LongitudinalPlanSP.NoClose.Candidate.schema.enumerants.values())


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()  # upstream's personality boost (#39248); sunnypilot's AccelBoostSP is gone (#2124)
    self.curve_speed = CurveSpeed(dt)  # upstream; LongitudinalPlannerSP swaps in NoCurveSpeed while SCC-V is on
    # fork (FORK.md row 180): upstream's model-lead-forecast MPC path is OPT-IN, read once here. OFF (default) = the MPC gets
    # modelV2=None = the radar-only lead estimate the car has always had (fork/lead_forecast.py)
    self.lead_forecast = lead_forecast_enabled()
    cloudlog.info(f"fork: lead forecast MPC path {'ON (/data/lead_forecast_on)' if self.lead_forecast else 'OFF (default)'}")
    self.stop_commit = StopCommit()  # fork (17c): no-lead stop-approach commitment, param-gated (default OFF)
    # fork: never accelerate toward a lead (fork/no_close.py, param NoCloseOnLead). Owner 2026-11-01: the car must
    # not speed up to reach the follow gap on a car it can already see.
    self.no_close = NoCloseCap()
    # fork: low-speed minimum-gap brake floor (fork/min_gap_floor.py, param MinGapBrakeFloor, default OFF). Keys on the
    # GAP alone, so a vision lead-speed failure cannot disarm it. CP_SP goes in for its dependency gate: the floor arms
    # only while the car layer runs the continuous FCA11 law its zero-pedal / zero-brake hold is defined on. The
    # constructor never raises.
    self.min_gap_floor = MinGapFloor(cp_sp=CP_SP)
    # fork (lane C, route 194 #8): a held standstill releases only on a sustained go (fork/standstill_launch.py)
    self.standstill_launch = StandstillBlinkerHold()  # fork (lane G1): + the blinker hold (output filter, see the file)
    # fork (lane L1, 2026-12-12): slow down before a curve the model can see (fork/curve_speed.py; file switch
    # /data/curve_speed_preview = 1|2, read once here, default OFF). SCC-V yields only while the stage holds a curve.
    # (named curve_preview since the 7875c7bb3a sync: self.curve_speed is upstream's own CurveSpeed, set above)
    self.curve_preview = CurveSpeedPreview(scc_vision=self.scc.vision)
    # fork (lane launch-style, 2026-12-21): the owner's no-lead take-off as a floor on the e2e candidate after a released
    # held stop (fork/launch_style.py; FILE switch /data/launch_style_on, read once here, default OFF). OFF: no message
    # field is read for it and the e2e candidate is passed through as the same object.
    self.launch_style = LaunchStyle()
    self._ls_err_logged = False
    self._ls_fill_err_logged = False
    self._ls_eng_open = False   # an engagement at standstill is being confirmed (10 go frames, consult amendment 4)
    self._ls_eng_go = 0
    # fork (lane fault2, 2026-12-27): a stop with no car ahead is given up only when the model's own ask says go, not when its stop
    # flag flickers (fork/nolead_stop_hold.py; FILE switch /data/nolead_stop_hold_on, read once here, default OFF)
    self.nolead_stop_hold = NoLeadStopHold()
    # fork (2026-11-19): LOG-ONLY planner telemetry, published on longitudinalPlanSP.noClose (custom.capnp) every frame.
    # Written in update() and read only by publish_fork_plan_log(); no control path reads them, so they cannot change
    # the ask. The offline reviews had to rebuild these from longitudinalPlan.speeds/accels + modelV2.
    self._log_pre_cap = 0.          # min(MPC, cruise, e2e) before the cap
    self._log_pre_cap_src = 0       # log.LongitudinalPlan.LongitudinalPlanSource of the winner
    self._log_post_cap = 0.         # the ask after the cap
    self._log_e2e_gated = 0.        # e2e after the far-lead gate + turn limit
    self._log_e2e_final = 0.        # e2e after AccelBoost + stop commitment = the e2e candidate
    self._log_e2e_gate = False      # the gate's state this frame
    self._log_lead_present = False  # radarState.leadOne.present
    self._log_fill_failed = False   # the publish guard already logged its one error (see publish_fork_plan_log)
    # fork (0063, switch /data/cruise_delivery_map, default OFF; read once, from CarParamsSP, the flag the car layer set):
    # the refitted pedal map runs in the car layer and the positive ask gets the map's 0.35-cap ceiling below.
    self.cruise_delivery = bool(getattr(CP_SP, 'cruiseDeliveryMap', False))
    # fork (0063, review D2): LOG-ONLY ceiling-bind counters (see _note_cruise_ceiling); never read by the ask
    self.cruise_ceiling_bound_ticks = 0    # planner ticks on which the ceiling lowered the ask (lane ON, NORMAL)
    self.cruise_ceiling_episodes = 0       # bind episodes that ended
    self._ceil_ep = None                   # the open episode: [first tick, bound ticks, unbound run, v at start, max cut]
    self._ceil_tick = 0
    self._ceil_last_log = -CEIL_LOG_MIN_GAP
    self._ceil_suppressed = 0

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

    self.e2e_gate = False
    self.e2e_gate_cnt = 0
    self.e2e_gate_alead = []  # last E2E_GATE_ENTER_ALEAD_MEDIAN_FRAMES aLeadK values of the present lead
    self.e2e_gate_vrel = []   # last E2E_GATE_ENTER_VREL_MEDIAN_FRAMES vRel values of the present lead
    self.e2e_gate_latch = 0   # frames of rebound latch left (set by a fast closure, see E2E_GATE_REBOUND_FRAMES)

  def update_e2e_gate(self, lead, v_ego, e2e_raw, output_a_target_mpc, should_stop_e2e, t_follow):
    """fork (cycle 1): far-lead e2e gate. While a lead is present, far (> 1.2x the MPC's desired gap), slow-closing
    (TTC > 12 s) and the MPC candidate is not braking, the vision model's accel wish may not undercut the MPC: e2e is
    raised to the MPC value. RAISE ONLY. Enters after 10 consecutive qualifying frames (0.5 s at 20 Hz), exits on the
    first frame the looser stay test fails (gap < 1.1x, TTC < 8 s, vRel < -3.5, MPC < -0.2: a cut-in drops it at once).
    Lead-decel veto: enter needs median_0.3s(aLeadK) > -0.5 AND raw aLeadK > -0.8, stay needs raw aLeadK > -0.8, so the
    gate is never active while the lead is braking (a far but braking lead is exactly when the model's early ask must be
    kept). The median buffer holds the present lead's last 6 values and is cleared while no lead is present.

    Closing-rate veto (cycle 2, the 16b cut-in): the gap/TTC floors are TTC-scaled, so a far lead may close fast and
    still pass them; the gate may then hold speed toward a car that just cut in. Inside E2E_GATE_VREL_CLOSE_GAP x d_des
    the gate never enters and drops at once unless the lead's closing rate is benign: enter needs median_0.3s(vRel) >
    E2E_GATE_ENTER_VREL_CLOSE AND raw vRel > E2E_GATE_STAY_VREL_CLOSE, stay needs raw vRel > E2E_GATE_STAY_VREL_CLOSE
    (unfiltered, same-frame release). A raw vRel <= E2E_GATE_ENTER_VREL (fast closure) additionally arms
    E2E_GATE_REBOUND_FRAMES of latch during which the gate never enters, so a vRel that merely oscillates back above
    -3.0 on a lead that is still being caught up with cannot open the gate. The latch only counts down on frames clear
    of the veto band; a non-finite vRel or a frame inside the band holds it (ambiguous -> fail toward OFF). Both
    buffers and the latch are cleared while no lead is present. Every term is an AND on the existing tests, so the
    veto can only keep the gate OFF: it never raises the ask itself.

    should_stop_e2e is "the model is stopping": its action.shouldStop OR its own plan stopping (model_plans_stop, the lane-C
    stop-plan veto). Either one keeps the gate off and drops it on the same frame.

    d_des matches the MPC's steady follow distance: get_safe_obstacle_distance(v_ego, t_follow) minus the lead's
    stopped-equivalence term is STOP_DISTANCE + t_follow * v_ego at equal speeds, with the same t_follow the MPC got."""
    d_des = STOP_DISTANCE + t_follow * v_ego
    ttc = lead.dRel / max(-lead.vRel, 0.1)
    base = lead.present and v_ego > E2E_GATE_MIN_SPEED and not should_stop_e2e
    if lead.present:
      self.e2e_gate_alead.append(lead.aLeadK)
      del self.e2e_gate_alead[:-E2E_GATE_ENTER_ALEAD_MEDIAN_FRAMES]
      if math.isfinite(lead.vRel):
        self.e2e_gate_vrel.append(lead.vRel)
        del self.e2e_gate_vrel[:-E2E_GATE_ENTER_VREL_MEDIAN_FRAMES]
        vrel_med_ = float(np.median(self.e2e_gate_vrel))
        if vrel_med_ <= E2E_GATE_ENTER_VREL:
          self.e2e_gate_latch = E2E_GATE_REBOUND_FRAMES  # sustained fast closure: no entry until it has clearly ended
        elif self.e2e_gate_latch and lead.vRel > E2E_GATE_STAY_VREL_CLOSE:
          self.e2e_gate_latch -= 1  # inside the band (or ambiguous): the latch holds instead of counting down
    else:
      self.e2e_gate_alead.clear()
      self.e2e_gate_vrel.clear()
      self.e2e_gate_latch = 0
    alead_med = float(np.median(self.e2e_gate_alead)) if self.e2e_gate_alead else lead.aLeadK
    vrel_med = float(np.median(self.e2e_gate_vrel)) if self.e2e_gate_vrel else lead.vRel
    # closing-rate veto: only inside the gap band where the gate acts, only ever an AND on the existing tests
    gap_close = lead.dRel < E2E_GATE_VREL_CLOSE_GAP * d_des
    vrel_ok_enter = (not gap_close or (vrel_med > E2E_GATE_ENTER_VREL_CLOSE and lead.vRel > E2E_GATE_STAY_VREL_CLOSE))
    vrel_ok_stay = not gap_close or lead.vRel > E2E_GATE_STAY_VREL_CLOSE
    enter = (base and lead.dRel > E2E_GATE_ENTER_GAP * d_des and ttc > E2E_GATE_ENTER_TTC and
             lead.vRel > E2E_GATE_ENTER_VREL and output_a_target_mpc >= E2E_GATE_ENTER_MPC and
             alead_med > E2E_GATE_ENTER_ALEAD and lead.aLeadK > E2E_GATE_STAY_ALEAD and
             vrel_ok_enter and not self.e2e_gate_latch)
    stay = (base and lead.dRel > E2E_GATE_STAY_GAP * d_des and ttc > E2E_GATE_STAY_TTC and
            lead.vRel > E2E_GATE_STAY_VREL and output_a_target_mpc >= E2E_GATE_STAY_MPC and
            lead.aLeadK > E2E_GATE_STAY_ALEAD and
            vrel_ok_stay and not self.e2e_gate_latch)
    if self.e2e_gate:
      self.e2e_gate = bool(stay)  # exit is immediate
      self.e2e_gate_cnt = 0
    else:
      self.e2e_gate_cnt = self.e2e_gate_cnt + 1 if enter else 0
      self.e2e_gate = self.e2e_gate_cnt >= E2E_GATE_ENTER_FRAMES
    if self.e2e_gate:
      # RAISE ONLY, never lower; capped at a comfortable acceleration so the gate cannot turn the model's wish into the
      # MPC's gap-chasing ask (see E2E_GATE_MAX_RAISE).
      e2e_raw = max(e2e_raw, min(output_a_target_mpc, E2E_GATE_MAX_RAISE))
    return e2e_raw

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    steer_angle_without_offset = sm['carState'].steeringAngleDeg - sm['vehicleParameters'].angleOffsetDeg  # fork: G4

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
    t_follow = LongitudinalPlannerSP.get_effective_t_follow(self, sm, v_ego)  # fork: adaptive follow + optional earlier braking
    # upstream's MPC takes modelV2 for the lead forecast (#39445). Fork default: None = the radar-only lead estimate;
    # modelV2 only with the opt-in switch AND openpilot longitudinal (upstream passes None without it). t_follow
    # (AdaptiveFollowDistance + PlannerEarlierBraking) is the MPC's lead_t_follow on both paths.
    mpc_model = sm['modelV2'] if (self.lead_forecast and self.CP.openpilotLongitudinalControl) else None
    self.mpc.update(mpc_model, sm['radarState'], personality=personality, t_follow=t_follow)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    # upstream: CurveSpeed offset (-0.5 m/s^2 before a sharp bend); 0.0 while SCC-V is on (NoCurveSpeed, the car's setting)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    self.launch_style.log_raw = output_a_target_e2e  # fork (lane launch-style): log-only, the raw model ask read above
    # fork (cycle 1): far-lead e2e gate. Applied to the RAW e2e value, before the turn limit (raising e2e after the
    # turn limit would delete curve braking). Raise-only: never lowers e2e, never touches the MPC/cruise candidates.
    output_a_target_e2e = self.update_e2e_gate(sm['radarState'].leadOne, v_ego, output_a_target_e2e,
                                               output_a_target_mpc,
                                               # lane C: "the model is stopping" = its flag OR its own plan stopping
                                               bool(sm['modelV2'].action.shouldStop) or
                                               model_plans_stop(sm['modelV2'].velocity.x),
                                               t_follow if t_follow is not None else
                                               get_T_FOLLOW(sm['selfdriveState'].personality))
    self._log_e2e_gate = bool(self.e2e_gate)  # fork (2026-11-19): log-only
    # sync: upstream adds the curve offset to the model's wish; here it goes AFTER the raise-only gate (and before the
    # turn limit), so the gate can never raise curve braking away - the same rule the fork already applies to the turn limit
    output_a_target_e2e = output_a_target_e2e + curve_offset
    # G4: the e2e candidate owns the launch and was never turn-limited (get_cruise_accel's
    # limit_accel_in_turns only clips the cruise candidate). Limit its positive accel to the
    # leftover longitudinal budget of the same a_total_max(v) ellipse, floored at 0.3 m/s^2 so a
    # stopped car with the wheel turned can still pull away. min() never raises accel, so the
    # MPC/lead candidate's braking is untouched.
    output_a_target_e2e = min(output_a_target_e2e,
                              max(turn_accel_limit(v_ego, steer_angle_without_offset, self.CP), 0.3))
    self._log_e2e_gated = float(output_a_target_e2e)  # fork (2026-11-19): log-only, after gate + curve offset + turn limit
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, prev_output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    # upstream's boost. It comes AFTER the turn limit above and is not cut in curves while SCC-V is on (curve_offset is 0.0
    # then), so in a turn the ask can pass that limit by the boost's own size (FORK.md row 208)
    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)
    # fork (lane launch-style, 2026-12-21): the launch floor on the e2e candidate - after the far-lead gate, the turn limit
    # and AccelBoost, BEFORE the stop commitment, the min() and NoClose (so the MPC, a stop commitment and the cap still
    # bind). OFF (no /data/launch_style_on at plannerd start): not evaluated, no message field read, same object.
    if self.launch_style.enabled:
      output_a_target_e2e = self._launch_style_floor(sm, output_a_target_e2e, v_ego, steer_angle_without_offset,
                                                     output_a_target_mpc, self.a_cruise, not reset_state)
    else:
      self.launch_style.log_e2e_in = self.launch_style.log_e2e_out = output_a_target_e2e   # log-only
    _ls_e2e_pre_commit = output_a_target_e2e
    # fork (17c): no-lead stop-approach commitment (sunnypilot/fork/stop_commit.py, param StopApproachCommit, default
    # OFF = identity). Applied to the FINAL e2e candidate (after gate / turn limit / boost, so nothing downstream can
    # raise it back); only ever deepens it, never touches the MPC or cruise candidates.
    output_a_target_e2e = self.stop_commit.update(output_a_target_e2e, not reset_state, sm['carState'].gasPressed, v_ego,
                                                  sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present,
                                                  sm['modelV2'].position.x, sm['modelV2'].velocity.x,
                                                  sm['modelV2'].position.t)
    self._log_e2e_final = float(output_a_target_e2e)  # fork (2026-11-19): log-only, the e2e candidate in the min()

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self._log_pre_cap = float(output_a_target)        # fork (2026-11-19): log-only, pre-cap candidate
    self._log_pre_cap_src = int(self.mpc.source)      # fork (2026-11-19): log-only, which candidate won
    # fork: last-stage cap - no positive ask while the gap to the lead is not growing (fork/no_close.py). After the min()
    # so no candidate can raise it back; dRel/vRel feed its closing-speed filter (fork/lead_closing.py).
    _lead = sm['radarState'].leadOne
    output_a_target = self.no_close.update(output_a_target, v_ego, bool(_lead.present), float(_lead.vLead),
                                           float(_lead.dRel), float(_lead.vRel))
    self._log_lead_present = bool(_lead.present)      # fork (2026-11-19): log-only
    # fork (2026-11-19): log-only, the ask the cap returned (custom.capnp postCapAccel) -- taken BEFORE every later stage
    # (any optional post-cap stage, the standstill-launch hold, the ACCEL_MIN/MAX clip), so it is NOT
    # longitudinalPlan.aTarget on a frame where one of those changes the ask
    self._log_post_cap = float(output_a_target)
    # fork (lane L1): the curve-speed candidate joins by min() AFTER the no_close cap (a min() only lowers the ask, so the
    # cap's input and frame set are untouched). OFF: returns the ask object itself and reads no message field.
    output_a_target = self.curve_preview.apply(sm, output_a_target, v_ego, not reset_state, self.events_sp)
    # fork: low-speed minimum-gap brake floor (fork/min_gap_floor.py, param MinGapBrakeFloor, default OFF). The last
    # resort for when every lead-SPEED rule is blinded (2026-11-19: vision read a trailer as pulling away while the gap
    # shrank): keys on the 0.5 s median GAP alone and only ever deepens the ask. CONTAINED: with the param OFF it reads
    # no message field and returns the ask object itself; with it ON any exception passes the ask through unmodified and
    # latches the floor off for the drive. (v1 evaluated sm['radarState'].modelProb - not a RadarState field - here on
    # EVERY frame, param OFF included, which raises AttributeError on the first planner frame.)
    output_a_target = self.min_gap_floor.apply(sm, output_a_target, v_ego, not reset_state)
    # sync (7875c7bb3a): the stop the candidates ask for stays LOCAL until the hold below has decided. Upstream made
    # self.output_should_stop a property whose setter is a stateful 0.1 s release debounce (#2178, StopHold), written once a
    # frame. This planner wrote it twice a frame and read it in between: through that setter the hold would be handed its own
    # held stop back on every frame, and a held car would never launch.
    should_stop_ask = any(should_stop for _, _, should_stop in candidates)
    # fork (lane C): a model shouldStop flicker must not release a held standstill (route 194 #8). Hold-only: never adds a
    # go, never raises the ask; a moving car and a reset planner pass through unchanged. fork (stop-creep, 2026-11-29): the
    # same hold also arms while the stop is published at v < 0.30 m/s BEFORE carState.standstill comes on (the roll-in),
    # where the same flicker released the brake on the owner's drive (fork/standstill_launch.py, "Roll-in extension"); the
    # model's planned travel is the intent test that lets a real launch through on its second frame.
    # fork (lane G1, 2026-12-04, c9 mark #3): ...and while a turn blinker is on a held standstill is not released at all until
    # gas / resume / blinker off (fork/standstill_launch.py "Blinker hold"; ON unless /data/blinker_hold_off exists).
    # driver_go is only computed with a blinker on (short-circuit): no extra work on any other frame.
    _cs = sm['carState']
    _blinker = bool(_cs.leftBlinker or _cs.rightBlinker)
    _gas = _blinker and bool(_cs.gasPressed)
    _driver_go = _gas or (_blinker and any(be.pressed and str(be.type) in DRIVER_GO_BUTTONS for be in _cs.buttonEvents))
    self.standstill_launch.in_blinker = _blinker      # read by StandstillBlinkerHold.update (attributes: the update()
    self.standstill_launch.in_driver_go = _driver_go  # call below keeps the shipped 6 positional args). gas / brake: the
    self.standstill_launch.in_gas = _gas              # go-ahead survives the reset its own gas press causes, a brake
    self.standstill_launch.in_brake = _blinker and bool(_cs.brakePressed)  # takes it back (sign-off 8 SF2)
    # fork (lane launch-style): the debounce's state before this frame; (lane fault2) a stop the filter below held past the
    # debounce was held too, so its release can arm the launch floor like the debounce's own (always False with the switch OFF)
    _ls_held_before = self.standstill_launch.held or self.nolead_stop_hold.holding
    held_stop, output_a_target = self.standstill_launch.update(should_stop_ask, output_a_target,
                                                               sm['carState'].standstill, not reset_state,
                                                               finite_or_none(v_ego),
                                                               model_plan_travel(sm['modelV2'].position.x))
    # fork (lane fault2): the no-lead stop hold, an output filter behind both holds above: it only ever turns a published go into the
    # same hold. OFF (no /data/nolead_stop_hold_on at plannerd start): not evaluated, no message field read, same objects.
    if self.nolead_stop_hold.enabled:
      held_stop, output_a_target = self._nolead_stop_hold_step(sm, should_stop_ask, held_stop, output_a_target, v_ego, not reset_state)
    # published as the hold decided it, PAST upstream's StopHold and not through it. All three candidates can only ask for a stop
    # below 0.3 m/s (drive_helpers.should_stop, the model's own flag), and there this hold already confirms a release for
    # longer (10 / 16 frames against 2). Behind it, StopHold would only publish every confirmed launch one frame (50 ms) later, and
    # launch style would never see the release frame it arms on.
    self.stop_hold.should_stop = held_stop
    # fork (lane launch-style): arm on the debounce's release of a held stop, or abort on what the stages after the floor
    # did this frame (a published stop, NoClose capping, the stop commitment deepening). Never changes this frame's ask.
    if self.launch_style.enabled:
      self._launch_style_post(_ls_held_before, sm['carState'].standstill,
                              output_a_target_e2e < _ls_e2e_pre_commit, not reset_state)
    self.launch_style.log_mpc = output_a_target_mpc     # log-only (longitudinalPlanSP.launchStyle), values computed above
    self.launch_style.log_cruise = self.a_cruise
    # fork (0063, cruise delivery lane ON, NORMAL drive mode only): a positive ask never exceeds what the pedal map can
    # deliver at the 0.35 pedal cap (cruise_delivery_ceiling: no bound up to 19 m/s, then the map's cap row minus a
    # margin). min() with a positive ceiling only ever LOWERS a positive ask, so a brake / coast frame, the no_close
    # factor (decided upstream from the lead alone) and every launch (< 19 m/s) are untouched. OFF: not evaluated.
    if self.cruise_delivery and int(getattr(sm['carStateSP'], 'driveMode', 0)) in CRUISE_MAP_DRIVE_MODES:
      ceiling = cruise_delivery_ceiling(v_ego)
      self._note_cruise_ceiling(output_a_target, ceiling, v_ego)   # log-only (review D2): counts / logs a bind
      output_a_target = min(output_a_target, ceiling)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)

  def _nolead_stop_hold_step(self, sm, stop_ask, out_stop, out_a, v_ego, active):
    """fork (lane fault2): read this frame's inputs and step the no-lead stop hold (fork/nolead_stop_hold.py). Called only with the
    feature ON. Any exception publishes what the shipped holds decided and turns the feature OFF for the drive."""
    try:
      cs, md, rs = sm['carState'], sm['modelV2'], sm['radarState']
      return self.nolead_stop_hold.update(bool(stop_ask), out_stop, out_a, bool(active), finite_or_none(v_ego),
                                          finite_or_none(md.action.desiredAcceleration), model_plan_travel(md.position.x),
                                          nearest_lead_d(rs.leadOne, rs.leadTwo), bool(cs.gasPressed), bool(cs.brakePressed),
                                          bool(self.standstill_launch.go_consent))
    except Exception as e:
      self.nolead_stop_hold.fail()
      try:
        cloudlog.error("fork: no-lead stop hold switched OFF for this drive after an error (%s); the plan is unaffected",
                       type(e).__name__, exc_info=e)
      except Exception:
        pass
      return out_stop, out_a

  def _launch_style_floor(self, sm, e2e, v_ego, steer_deg, mpc, cruise, active):
    """fork (lane launch-style): read this frame's inputs and step the latch's floor (fork/launch_style.py). Called only
    with the feature ON. Any exception passes the e2e candidate through unmodified and turns the feature OFF for the drive."""
    ls = self.launch_style
    prev = ls.state
    try:
      cs = sm['carState']
      md = sm['modelV2']
      rs = sm['radarState']
      vx = md.velocity.x
      v_end = float(vx[-1]) if len(vx) else None
      v_end = v_end if v_end is not None and math.isfinite(v_end) else None
      v4 = plan_speed_at(vx, md.velocity.t, PLAN_T4)
      pers = sm['selfdriveState'].personality
      inp = LaunchInputs(active=bool(active), v_ego=float(v_ego), standstill=bool(cs.standstill),
                         raw=float(md.action.desiredAcceleration), model_stop=bool(md.action.shouldStop),
                         v4=v4, v_end=v_end, curv=float(md.action.desiredCurvature), steer=float(steer_deg),
                         blinker=bool(cs.leftBlinker or cs.rightBlinker), gas=bool(cs.gasPressed),
                         brake=bool(cs.brakePressed), gear_drive=(str(cs.gearShifter) == 'drive'),
                         personality=int(getattr(pers, 'raw', pers)), drive_mode=int(sm['carStateSP'].driveMode),
                         lead_d=nearest_lead_d(rs.leadOne, rs.leadTwo), esp=bool(cs.espActive),
                         mpc=float(mpc), cruise=float(cruise),
                         steer_ratio=float(self.CP.steerRatio), wheelbase=float(self.CP.wheelbase))
      ls.log_v4 = v4 if v4 is not None else float('nan')
      ls.log_vend = v_end if v_end is not None else float('nan')
      out = ls.step_floor(e2e, inp)
      if prev != LS_IDLE and ls.state == LS_IDLE:
        self._launch_style_event('launch_style_end', inp)
      return out
    except Exception as e:
      self._launch_style_failed(e)
      return e2e

  def _launch_style_post(self, held_before, standstill, stop_commit_deepened, active) -> None:
    """fork (lane launch-style): arm on the standstill debounce's release of a held stop (its STANDSTILL rule: never the
    roll-in rule, never a moving car), or - for an engagement AT a standstill, which the debounce never sees (the planner
    was reset, so nothing is held) - on the SAME 10-frame confirm: 10 consecutive published go frames since the engagement
    with the car still at standstill (consult amendment 4). Or abort on what the stages after the floor did this frame.
    Never changes this frame's ask."""
    ls = self.launch_style
    prev = ls.state
    try:
      sl = self.standstill_launch
      release = bool(held_before and not self.output_should_stop and not sl.holding and not sl.run_rollin
                     and sl.go_frames >= LAUNCH_CONFIRM_FRAMES and standstill)
      if not active:
        self._ls_eng_open, self._ls_eng_go = True, 0     # reset: the next engagement starts a confirm window
      elif self._ls_eng_open:
        if not standstill or self.output_should_stop:
          self._ls_eng_open = False                      # moved, or a stop was published (the debounce owns it now)
        else:
          self._ls_eng_go += 1
          if self._ls_eng_go >= LAUNCH_CONFIRM_FRAMES:
            release = True
            self._ls_eng_open = False                    # one try per engagement
      ls.step_post(release, bool(self.output_should_stop), float(self.no_close.factor) < 1., bool(stop_commit_deepened))
      if prev == LS_IDLE and ls.state != LS_IDLE:
        self._launch_style_event('launch_style_arm', ls.inp)
      elif prev != LS_IDLE and ls.state == LS_IDLE:
        self._launch_style_event('launch_style_end', ls.inp)
    except Exception as e:
      self._launch_style_failed(e)

  def _launch_style_event(self, name, inp) -> None:
    """One cloudlog event per arm / end (rare: at most two per launch). Never raises."""
    try:
      ls = self.launch_style
      cloudlog.event(name, reason=EXIT_REASONS[ls.exit_reason], arms=int(ls.arms), tau=round(float(ls.tau), 2),
                     v=round(float(inp.v_ego), 2) if inp is not None else None,
                     raw=round(float(inp.raw), 3) if inp is not None else None, raw_peak=round(float(ls.raw_peak), 3),
                     v4=round(float(ls.log_v4), 2), mpc=round(float(ls.log_mpc), 3))
    except Exception:
      pass

  def _launch_style_failed(self, e) -> None:
    self.launch_style.fail()
    if not self._ls_err_logged:
      self._ls_err_logged = True
      try:
        cloudlog.error("fork: launch style latched OFF for this drive after an error (%s); the plan is unaffected",
                       type(e).__name__, exc_info=e)
      except Exception:
        pass

  def _note_cruise_ceiling(self, ask: float, ceiling: float, v_ego: float) -> None:
    """fork (0063, review D2): LOG-ONLY telemetry of the cruise-delivery ceiling (lane ON, NORMAL). Counts the planner
    ticks on which the ceiling lowers the ask; a bind EPISODE runs from the first bound tick until CEIL_EPISODE_END
    unbound ticks in a row and is logged once when it ends (cloudlog event 'cruise_delivery_ceiling': bound and span
    seconds, speed at its start, the largest cut, running totals), at most one event per CEIL_LOG_MIN_GAP ticks. Reads
    nothing but its arguments, writes nothing the ask uses, and never raises."""
    try:
      self._ceil_tick += 1
      ep = self._ceil_ep
      if ask > ceiling:
        self.cruise_ceiling_bound_ticks += 1
        if ep is None:
          ep = self._ceil_ep = [self._ceil_tick, 0, 0, float(v_ego), 0.]
        ep[1] += 1
        ep[2] = 0
        ep[4] = max(ep[4], float(ask - ceiling))
      elif ep is not None:
        ep[2] += 1
        if ep[2] >= CEIL_EPISODE_END:
          self._ceil_ep = None
          self.cruise_ceiling_episodes += 1
          if self._ceil_tick - self._ceil_last_log >= CEIL_LOG_MIN_GAP:
            self._ceil_last_log = self._ceil_tick
            cloudlog.event('cruise_delivery_ceiling', bound_s=round(ep[1] * self.dt, 2),
                           span_s=round((self._ceil_tick - ep[2] - ep[0] + 1) * self.dt, 2), v0=round(ep[3], 2),
                           cut_max=round(ep[4], 3), total_bound_s=round(self.cruise_ceiling_bound_ticks * self.dt, 2),
                           episodes=self.cruise_ceiling_episodes, suppressed=self._ceil_suppressed)
            self._ceil_suppressed = 0
          else:
            self._ceil_suppressed += 1
    except Exception:
      pass   # telemetry only: nothing in here may touch the plan

  def publish_fork_plan_log(self, plan_sp) -> None:
    """fork (2026-11-19): LOG-ONLY planner telemetry on longitudinalPlanSP.noClose (custom.capnp). Pure writes from
    values the planner already computed this frame; nothing here feeds back into the ask. Ordered so an offline
    reviewer reads the chain the cap actually applied: preCapAccel (min of MPC/cruise/e2e) -> factor -> postCapAccel.

    No failure in here may ever take the plan publish (and with it longitudinal control) down, and the struct is either
    FULLY filled or left at its schema defaults (factor/rawFactor = 1 = "no cap", the rest 0/False) -- never half-filled,
    which would read as this frame's values next to defaults that look real. Three layers: (1) every value is coerced
    and checked against its field's range (the two UInt8s) or enum (preCapSource) BEFORE the first write; (2) if a
    write still fails part-way, the struct is re-initialised to its defaults before the error is handled (only a failure
    of that reset itself -- a broken message builder -- could leave it partial, and that is still contained); (3) the
    WHOLE body is guarded, including the error log itself. The caller then publishes the plan it already built. The
    first failure is logged once per planner, with its traceback (20 Hz would flood the swaglog); a transient still
    recovers on the next frame."""
    try:
      cap = self.no_close
      lead_filter = cap.lead_filter
      # phase 1 - every conversion that can raise (float()/int() on a bad value, `bias`/`valid` are properties,
      # pycapnp rejects a numpy scalar on a write) plus every range/enum check pycapnp would otherwise only hit on the
      # WRITE, in phase 2, after some fields had been set. Nothing is written to the message yet.
      values = {
        'enabled': bool(cap.enabled),
        'leadPresent': bool(self._log_lead_present),
        'leadUsable': bool(cap.lead_usable),
        'tracked': bool(cap.tracked),
        'applies': bool(cap.applies),
        'preCapAccel': float(self._log_pre_cap),
        'preCapSource': int(self._log_pre_cap_src),
        'postCapAccel': float(self._log_post_cap),
        'factor': float(cap.factor),
        'rawFactor': float(cap.raw_factor),
        'dwellFrames': int(cap.dwell_frames),
        'closingSpeed': float(cap.closing_speed),
        'filteredClosing': float(cap.filtered_closing),
        'rawMeanClosing': float(cap.raw_mean),
        'vRelBias': float(lead_filter.bias),
        'filterValid': bool(lead_filter.valid),
        'filterCoasting': bool(lead_filter.coasting),
        'filterRejects': int(lead_filter.rejects),
        'gateReject': bool(lead_filter.gate_reject),
        'reinit': bool(lead_filter.reinit),
        'e2eGate': bool(self._log_e2e_gate),
        'e2eGated': float(self._log_e2e_gated),
        'e2eFinal': float(self._log_e2e_final),
      }
      for key in ('dwellFrames', 'filterRejects'):
        if not 0 <= values[key] <= 255:
          raise ValueError(f'{key} out of UInt8 range: {values[key]}')
      # an enum field: pycapnp raises on a WRITE outside 0..65535, and inside it a value that is no enumerant writes
      # fine but leaves a log no reader can decode (str()/to_dict() raise)
      if values['preCapSource'] not in _precap_source_values():
        raise ValueError(f"preCapSource is not a NoClose.Candidate enumerant: {values['preCapSource']}")
      # phase 2 - only now touch the message. `noClose` itself is missing on a cereal build that predates the appended
      # field; that raises here, still before a single field is written.
      nc = plan_sp.noClose
      try:
        for key, value in values.items():
          setattr(nc, key, value)
      except Exception:
        # a write failed part-way (a schema out of step with this file, a pycapnp error): back to the schema defaults,
        # never a half-filled struct, then let the guard below handle the error
        plan_sp.init('noClose')
        raise
    except Exception as e:
      if not self._log_fill_failed:
        self._log_fill_failed = True     # first, so a logger that itself fails is not retried every frame either
        try:
          # constant text, the type name and the traceback; no str(e) in this code -- it can raise too, outside any
          # guard (logging's own traceback formatter survives a failing str())
          cloudlog.error("fork: planner log fields not filled (%s); the plan publish is unaffected, further fill errors "
                         "are not logged", type(e).__name__, exc_info=e)
        except Exception:
          pass   # the log line is best-effort: nothing in this function may raise
    # fork (lane launch-style 2026-12-21): LOG-ONLY launch-floor state (custom.capnp LongitudinalPlanSP.launchStyle). Same
    # three layers as the noClose fill above: convert + range-check first, write with a reset-on-failure, the whole body
    # (log call included) guarded. `latched` is ALSO what controlsd relays to the car layer (carControlSP.launchStyle): a
    # failed fill leaves the schema default False there, which is the safe side (the car layer then does nothing).
    try:
      lsf = plan_sp.launchStyle
    except Exception:
      lsf = None   # a cereal build that predates the field: nothing to fill, nothing to log
    try:
      if lsf is None:
        raise _NoLaunchStyleField
      ls = self.launch_style
      lv = {
        'enabled': bool(ls.enabled),
        'state': int(ls.state),
        'latched': bool(ls.latched),
        'tau': float(ls.tau),
        'rawAccel': float(ls.log_raw),
        'rawPeak': float(ls.raw_peak),
        'e2ePreFloor': float(ls.log_e2e_in),
        'floor': float(ls.floor),
        'e2eOut': float(ls.log_e2e_out),
        'mpcAccel': float(ls.log_mpc),
        'cruiseAccel': float(ls.log_cruise),
        'planV4': float(ls.log_v4),
        'planVEnd': float(ls.log_vend),
        'exitReason': int(ls.exit_reason),
        'arms': int(ls.arms),
        'failed': bool(ls.failed),
      }
      for key, hi in (('state', 255), ('exitReason', 255), ('arms', 65535)):
        if not 0 <= lv[key] <= hi:
          raise ValueError(f'{key} out of range: {lv[key]}')
      try:
        for key, value in lv.items():
          setattr(lsf, key, value)
      except Exception:
        plan_sp.init('launchStyle')
        raise
    except _NoLaunchStyleField:
      pass
    except Exception as e:
      if not self._ls_fill_err_logged:
        self._ls_fill_err_logged = True
        try:
          cloudlog.error("fork: launchStyle log fields not filled (%s); the plan publish is unaffected", type(e).__name__,
                         exc_info=e)
        except Exception:
          pass

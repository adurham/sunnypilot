"""
Fork: CurveSpeedPreview -- slow down BEFORE a curve the driving model can see, with real braking authority, and say so
when the curve is still too fast (adurham/sunnypilot, lane L1 stage 1).

Why this exists
---------------
Route 000001d9 20:13 (US-41 exit ramp, a RIGHT-hander, R ~128-150 m): the model saw the curve 5.8 s ahead and SCC-V
asked for -0.95 m/s^2 from 5.3 s ahead, but the planner delivered -0.59 on average. Every SCC target is a SPEED target
that reaches the brake only through the cruise candidate, floored at A_CRUISE_MIN = -0.5 (longitudinal_planner.py), and
through the MPC's start accel, which the MPC relaxes. The car met the ramp at 26.8 m/s, the lateral clip (3.0 + roll*g)
was pinned for 2.3 s, and the driver took over. No lateral change can make that ramp at 27 m/s; only entry speed can.

What it does
------------
A distance-indexed accel candidate built from the model's own plan, composed by min() into the planner's ask AFTER the
no_close cap (a min() can only lower the ask, so the cap's frame set and its output survive unchanged):

    kappa_i  = orientationRate.z_i / max(velocity.x_i, 1)          plan curvature, + = right (calibrated frame)
    a_pred   = max_i v_ego^2 * |kappa_i|                           demand at the CURRENT speed (never the model's speed)
    v_t,i    = sqrt(budget(v_t,i) / |kappa_i|)                     budget 2.5 m/s^2 (2.3 at <= 11 m/s), no roll credit
    a_req    = max_i (v_ego^2 - v_t,i^2) / (2 (x_i - v_ego*T_ACT - v_t,i*T_LEAD - S_PAD))   the worst point ahead

States (one episode per curve):
    IDLE     -> ARMED     a_pred >= 2.0 m/s^2 for 0.5 s (1.0 s below 20 m/s; halved with a blinker toward the curve
                          side: right blinker pairs with POSITIVE curvature); entry only at >= 15 m/s
    ARMED    coast ask -0.30 while 0 < a_req < 0.8; with nothing to shed, the hand-back guard: accel capped at
             clip(0.3*(v_t - v), 0, 0.3) -- never accelerate past the curve's own target speed
    BRAKING  a_req >= 0.8: the ask tracks -a_req inside [-cap, -0.45] (stage 1 cap 1.0, stage 2 cap 1.5); onset
             -1.5 m/s^3 (-2.0 when a_req at the brake start >= 1.2), release +0.8 m/s^3; the 0.30-0.40 gap is STEPPED
             across (-0.30 <-> -0.45), never ramped through; >= 1.0 s dwell; brake -> coast only after a_req < 0.3 for
             0.5 s; one brake application per curve (a second only for a new demand >= 1.2)
    RISE     after the curve (a_pred and the current lateral < 1.5, nothing to shed, for 1 s) the accel cap rises at
             0.5 m/s^3 from where it was until it no longer binds -> IDLE
A lane change ignores the first 3 s of the plan; a gas press ends the episode's effect until that curve is passed.
PREDICTIVE ALERT "Too fast for the curve ahead": the projected peak lateral, braking at the cap after T_ACT, > 2.8.

Switch (no Params key, no libparams rebuild): the file SWITCH_FILE holds "1" (stage 1: cap 1.0 + alert) or "2" (stage 2:
cap 1.5 + alert); absent, unreadable or anything else = OFF. Read ONCE when the planner starts. While this feature is on,
SCC-V is forced off (two curve controllers fight): its param read is replaced by a constant False on that one instance.

Containment: OFF reads no message field and returns the ask object itself (the planner is bit-identical). ON: any
exception passes the ask through unmodified and latches the feature off for the drive (one log line). Telemetry is
cloudlog 'curve_speed' events on state changes (no cereal field). Lateral control, the clip, the FCA11 brake map,
no_close, creep, panda and the steering ramp are untouched.
"""
import math

import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog

SWITCH_FILE = "/data/curve_speed_preview"
STAGE_CAP = {1: 1.0, 2: 1.5}           # m/s^2 decel cap per stage

# plan geometry: ModelConstants.T_IDXS (33 points, 0..10 s) without importing modeld here
T_IDXS = np.array([10.0 * (i / 32) ** 2 for i in range(33)])

T_ACT = 0.5            # s: brake actuation lag used for planning. Measured on the corpus (prereq a): first ask <= -0.50
                       # -> aEgo <= -0.40 median 0.40 s, p75 0.47, p90 0.70 (107 onsets); 0.5 is the conservative pick
BUDGET_BP = [11., 14.]
BUDGET_V = [2.3, 2.5]  # m/s^2 lateral budget (prereq d: 2.5 at >= 14 m/s; 2.3 below 11, where full command meets the clip)
A_ALERT = 2.8          # m/s^2 projected peak lateral (braking at the cap) that raises the alert
A_ALERT_OFF = 2.6      # hysteresis
ALERT_ON_FRAMES = 5    # 0.25 s
ALERT_OFF_FRAMES = 10  # 0.5 s
A_ARM = 2.0            # m/s^2 predicted lateral demand at the current speed that arms
A_HOLD_LAT = 1.5       # m/s^2: the episode holds while a_pred or the current lateral exceeds this
A_REQ_EPS = 0.05       # m/s^2: "nothing to shed"
DISARM_S = 1.0
ARM_S = 0.5
ARM_S_SLOW = 1.0       # below V_SLOW: two ~15 m/s model over-predictions in the corpus
V_SLOW = 20.0
BLINKER_ARM_FACTOR = 0.5
V_ENTER = 15.0         # m/s: arm only at or above
V_OFF = 8.0            # m/s: below, the candidate has no effect (e2e and the MPC own low speed)
LC_IGNORE_T = 3.0      # s of plan ignored while a lane change is in progress
LC_STATES = (2, 3)     # LaneChangeState laneChangeStarting / laneChangeFinishing
V_PLAN_MIN = 5.0       # m/s: plan points the model itself plans below this are a stop/turn the e2e owns
A_MODEL_LAT_MIN = 2.0  # m/s^2: a point counts only where the model's OWN plan takes it at >= this lateral (vx_i^2*kappa_i).
                       # Below it the model already plans to slow for it and its e2e ask (never floored) does the job. The
                       # demand itself stays v_ego^2*kappa. Corpus: the three >1 m/s false brake entries (b5 8:55, b8 9:35,
                       # 15e 12:55, all ~15 m/s) were intersection-like turns the model planned at 1.1-1.8 m/s^2; the ramps
                       # it planned too fast at 2.7-3.2 (d9 20:08, ba 36:10)
KAPPA_MAX = 1.0 / 25.  # 1/m: tighter than R 25 m at these speeds is an intersection, not a road curve
T_LEAD = 1.0           # s of travel at v_t: be at the target speed this far BEFORE the point (the model places curves
                       # 15-50 m too far: d9 20:08-20:13, L1-ramp FINDINGS sec. 3)
S_PAD = 5.0            # m before the binding point
S_MIN = 5.0            # m floor on the braking distance
A_COAST = -0.30        # coast: engine braking, pedal released
A_BRAKE_MIN = -0.45    # shallowest brake ask: (-0.40, -0.30) is never published by this candidate
GAP_LO, GAP_HI = -0.40, -0.30
A_BRAKE_ON = 0.8       # m/s^2 a_req that turns coast into braking
A_BRAKE_OFF = 0.3
BRAKE_OFF_S = 0.5
BRAKE_DWELL_S = 1.0
A_REBRAKE = 1.2        # a second application inside one curve needs a new demand this large
TAU_REQ_DOWN = 2.5     # s: the brake target follows a rising a_req at once and a falling one with this time constant
                       # (the model under-reads the far curve and tightens it as it gets closer: d9 20:10-20:11 a_req fell
                       # 1.36 -> 0.72 and came back at 1.7-2.4; following it down cost the ramp ~1.5 m/s at the onset)
J_ONSET = 1.5          # m/s^3
J_ONSET_HARD = 2.0     # m/s^3 when a_req at the brake start >= A_HARD
A_HARD = 1.2
J_RELEASE = 0.8        # m/s^3
HOLD_GAIN = 0.3        # 1/s
HOLD_CAP_MAX = 0.3     # m/s^2
J_RISE = 0.5           # m/s^3
RISE_END = 2.0         # m/s^2 (= ACCEL_MAX): the rising cap stops binding

IDLE, ARMED, BRAKING, RELEASING, RISE = "idle", "armed", "braking", "releasing", "rise"
EPISODE = (ARMED, BRAKING, RELEASING)
EPS = 1e-9


def read_stage(path: str = SWITCH_FILE) -> int:
  """The switch file's stage: 1 or 2; anything else (absent, unreadable, other text) is 0 = OFF."""
  try:
    with open(path) as fh:
      txt = fh.read(16).strip()
  except Exception:
    return 0
  return int(txt) if txt in ("1", "2") else 0


def disable_scc_vision(vision) -> None:
  """SCC-V off on THIS instance while CurveSpeedPreview runs: upstream SmartCruiseControlVision re-reads its enable param
  in _update_params() every few seconds; the instance's method is wrapped so the read still happens and is then
  overridden by False (its state machine goes `disabled` and its v_target is V_CRUISE_UNSET)."""
  orig = vision._update_params

  def _forced_off():
    orig()
    vision.enabled = False

  vision._update_params = _forced_off
  vision.enabled = False


class CurveSpeedPreview:
  """Owned by LongitudinalPlanner; apply() returns the (possibly lowered) ask. evaluate() + step() are the pure core."""

  def __init__(self, stage: int | None = None, switch_file: str = SWITCH_FILE, scc_vision=None, dt: float = DT_MDL):
    self.dt = dt
    st = read_stage(switch_file) if stage is None else int(stage)
    self.stage = st if st in STAGE_CAP else 0
    self.enabled = self.stage in STAGE_CAP
    self.cap = STAGE_CAP.get(self.stage, 0.0)
    self.failed = False
    self.reset()
    if self.enabled and scc_vision is not None:
      disable_scc_vision(scc_vision)
    if self.enabled:
      cloudlog.event("curve_speed", ev="start", stage=self.stage, cap=self.cap, scc_vision_forced_off=scc_vision is not None)

  def reset(self) -> None:
    self.state = IDLE
    self.output = math.inf        # the candidate, an accel CAP: +inf = no effect
    self.arm_cnt = 0
    self.end_cnt = 0
    self.off_cnt = 0
    self.brake_t = 0.0
    self.applied = False          # one brake application per curve
    self.inhibit = False          # a gas press: no effect until this curve is passed
    self.j_onset = J_ONSET
    self.a_req_f = 0.0            # the brake target's a_req: fast up, slow down (TAU_REQ_DOWN)
    self.alert = False
    self.alert_cnt = 0
    self.a_pred = 0.0
    self.a_req = 0.0
    self.v_target = math.inf
    self.s_bind = math.nan
    self.k_bind = 0.0
    self.peak_proj = 0.0
    self.cur_lat = 0.0

  def _log(self, ev: str, v_ego: float) -> None:
    try:
      cloudlog.event("curve_speed", ev=ev, stage=self.stage, state=self.state, v=round(float(v_ego), 2),
                     a_req=round(float(self.a_req), 2), a_pred=round(float(self.a_pred), 2),
                     v_target=round(float(min(self.v_target, 99.)), 2),
                     s_bind=round(float(self.s_bind), 1) if math.isfinite(self.s_bind) else -1.,
                     side=1 if self.k_bind > 0 else (-1 if self.k_bind < 0 else 0),
                     out=round(float(min(self.output, 9.)), 3), alert=bool(self.alert), inhibit=bool(self.inhibit),
                     applied=bool(self.applied))
    except Exception:
      pass

  def _to(self, new: str, v_ego: float) -> None:
    if new != self.state:
      self.state = new
      self._log(new, v_ego)

  # --- geometry ----------------------------------------------------------------------------------------------------
  def evaluate(self, v_ego: float, px, wz, vx, lane_change: bool) -> None:
    """a_pred, a_req, the binding point and the alert projection from one model plan."""
    px = np.asarray(px, dtype=float)
    wz = np.asarray(wz, dtype=float)
    vx = np.asarray(vx, dtype=float)
    n = min(len(px), len(wz), len(vx), len(T_IDXS))
    px, wz, vx, t = px[:n], wz[:n], vx[:n], T_IDXS[:n]
    kap = wz / np.maximum(vx, 1.0)
    ok = (np.isfinite(px) & np.isfinite(kap) & np.isfinite(vx) & (px > 0.0) & (vx >= V_PLAN_MIN) &
          (np.abs(kap) <= KAPPA_MAX) & (np.abs(kap) > 1e-6) & (vx * vx * np.abs(kap) >= A_MODEL_LAT_MIN))
    if lane_change:
      ok &= t >= LC_IGNORE_T
    self.a_pred, self.a_req, self.v_target, self.s_bind, self.k_bind, self.peak_proj = 0.0, 0.0, math.inf, math.nan, 0.0, 0.0
    if not ok.any():
      return
    k = kap[ok]
    ak = np.abs(k)
    x = px[ok]
    demand = v_ego * v_ego * ak
    i_pred = int(np.argmax(demand))
    self.a_pred = float(demand[i_pred])
    budget = np.interp(np.sqrt(BUDGET_V[-1] / ak), BUDGET_BP, BUDGET_V)
    vt = np.sqrt(budget / ak)
    d = np.maximum(x - v_ego * T_ACT - vt * T_LEAD - S_PAD, S_MIN)
    need = np.where(v_ego > vt, (v_ego * v_ego - vt * vt) / (2.0 * d), 0.0)
    i_req = int(np.argmax(need))
    self.a_req = float(need[i_req])
    i_b = i_req if self.a_req > 0.0 else i_pred
    self.v_target = float(np.min(vt))
    self.s_bind = float(x[i_b])
    self.k_bind = float(k[i_b])
    if self.cap > 0.0:
      v2 = np.maximum(v_ego * v_ego - 2.0 * self.cap * np.maximum(x - v_ego * T_ACT, 0.0), 0.0)
      self.peak_proj = float(np.max(v2 * ak))

  # --- control -----------------------------------------------------------------------------------------------------
  def _brake_target(self) -> float:
    return -float(np.clip(self.a_req_f, -A_BRAKE_MIN, self.cap))

  def step(self, v_ego: float, active: bool, gas: bool, left_blinker: bool, right_blinker: bool, cur_lat: float) -> float:
    """Advance one planner frame on the values evaluate() left. Returns the accel cap (+inf = no effect)."""
    self.cur_lat = cur_lat
    in_curve = self.a_pred >= A_HOLD_LAT or cur_lat >= A_HOLD_LAT or self.a_req > A_REQ_EPS

    # 1. a gas press during an episode: the driver's call, for the rest of this curve; a rising cap just ends
    if gas and self.state in EPISODE and not self.inhibit:
      self.inhibit = True
      self._log("gas_inhibit", v_ego)
    elif gas and self.state == RISE:
      self.output = math.inf
      self._to(IDLE, v_ego)

    # 2. no effect while the planner is reset, below V_OFF, or inhibited: a running brake application ends (no ramp: a
    #    reset planner re-seeds its own ask), the episode itself keeps being tracked so its end test still works
    if not active or v_ego < V_OFF or self.inhibit:
      if self.state in (BRAKING, RELEASING):
        self._to(ARMED, v_ego)
      elif self.state == RISE:
        self._to(IDLE, v_ego)
      self.output = math.inf
      self.alert = False
      self.alert_cnt = 0
      self.arm_cnt = 0
      self._episode_end(in_curve, v_ego)
      return self.output

    # 3. arming (also from a rising cap: a new curve while the last one's cap is still rising)
    if self.state in (IDLE, RISE):
      if v_ego >= V_ENTER and self.a_pred >= A_ARM:
        need_s = ARM_S_SLOW if v_ego < V_SLOW else ARM_S
        if (right_blinker and self.k_bind > 0) or (left_blinker and self.k_bind < 0):
          need_s *= BLINKER_ARM_FACTOR
        self.arm_cnt += 1
        if self.arm_cnt * self.dt >= need_s - EPS:
          self.arm_cnt = 0
          self.end_cnt = 0
          self._to(ARMED, v_ego)
      else:
        self.arm_cnt = 0
      if self.state == RISE:
        self.output += J_RISE * self.dt
        if self.output >= RISE_END:
          self.output = math.inf
          self._to(IDLE, v_ego)
      elif self.state == IDLE:
        self.output = math.inf

    # 4. the episode. The brake target follows a rising a_req at once and a falling one slowly (TAU_REQ_DOWN)
    if self.state in (BRAKING, RELEASING) and self.a_req < self.a_req_f:
      self.a_req_f += (self.a_req - self.a_req_f) * min(self.dt / TAU_REQ_DOWN, 1.0)
    else:
      self.a_req_f = self.a_req
    if self.state == ARMED:
      if self.a_req >= A_BRAKE_ON and (not self.applied or self.a_req >= A_REBRAKE):
        self.j_onset = J_ONSET_HARD if self.a_req >= A_HARD else J_ONSET
        self.brake_t = 0.0
        self.off_cnt = 0
        self.applied = True
        self._to(BRAKING, v_ego)
        # step ACROSS the gap to the shallowest brake ask; the ramp toward the target starts on the next frame
        self.output = A_BRAKE_MIN
      elif self.a_req > 0.0:
        self.output = A_COAST
      elif math.isfinite(self.v_target):
        self.output = float(np.clip(HOLD_GAIN * (self.v_target - v_ego), 0.0, HOLD_CAP_MAX))
      else:
        self.output = HOLD_CAP_MAX
    elif self.state == BRAKING:
      self.brake_t += self.dt
      self.off_cnt = self.off_cnt + 1 if self.a_req < A_BRAKE_OFF else 0
      if self.brake_t >= BRAKE_DWELL_S - EPS and self.off_cnt * self.dt >= BRAKE_OFF_S - EPS:
        self._to(RELEASING, v_ego)
        self._release_step(v_ego)
      else:
        lo = self.output - self.j_onset * self.dt
        hi = self.output + J_RELEASE * self.dt
        self.output = float(min(max(self._brake_target(), lo), hi, A_BRAKE_MIN))
    elif self.state == RELEASING:
      if self.a_req >= A_BRAKE_ON:
        self._to(BRAKING, v_ego)          # the same application: the demand came back before the brake was off
        self.off_cnt = 0
        self.output = float(min(max(self._brake_target(), self.output - self.j_onset * self.dt), A_BRAKE_MIN))
      else:
        self._release_step(v_ego)

    # 5. the predictive alert: even braking at the cap, the curve ahead is too fast
    if self.alert:
      if self.state in EPISODE and self.peak_proj >= A_ALERT_OFF:
        self.alert_cnt = 0
      else:
        self.alert_cnt += 1
        if self.alert_cnt >= ALERT_OFF_FRAMES or self.state not in EPISODE:
          self.alert, self.alert_cnt = False, 0
          self._log("alert_off", v_ego)
    elif self.state in EPISODE and self.peak_proj > A_ALERT:
      self.alert_cnt += 1
      if self.alert_cnt >= ALERT_ON_FRAMES:
        self.alert, self.alert_cnt = True, 0
        self._log("alert_on", v_ego)
    else:
      self.alert_cnt = 0

    self._episode_end(in_curve, v_ego)
    # never published inside the gap (by construction it cannot be; this is the backstop)
    if GAP_LO < self.output < GAP_HI:
      self.output = A_BRAKE_MIN if self.state in (BRAKING, RELEASING) else A_COAST
    return self.output

  def _release_step(self, v_ego: float) -> None:
    nxt = self.output + J_RELEASE * self.dt
    if nxt >= A_BRAKE_MIN - EPS:
      self.output = A_COAST               # step ACROSS the gap, never ramp through it
      self._to(ARMED, v_ego)
    else:
      self.output = nxt

  def _episode_end(self, in_curve: bool, v_ego: float) -> None:
    """The curve is behind (or never was): only from ARMED (a brake is always released through the gap step first)."""
    if self.state != ARMED:
      self.end_cnt = 0
      return
    self.end_cnt = 0 if in_curve else self.end_cnt + 1
    if self.end_cnt * self.dt >= DISARM_S - EPS:
      self.end_cnt = 0
      self.applied = False
      self.inhibit = False
      self.alert = False
      if math.isfinite(self.output) and self.output < RISE_END:
        self._to(RISE, v_ego)
      else:
        self.output = math.inf
        self._to(IDLE, v_ego)

  # --- planner hook ------------------------------------------------------------------------------------------------
  def apply(self, sm, a_target, v_ego: float, active: bool, events_sp=None):
    """LongitudinalPlanner hook, after the no_close cap. OFF: returns a_target itself and reads nothing."""
    if not self.enabled or self.failed:
      return a_target
    try:
      md = sm['modelV2']
      cs = sm['carState']
      lcs = md.meta.laneChangeState
      lane_change = int(getattr(lcs, 'raw', lcs)) in LC_STATES
      self.evaluate(v_ego, md.position.x, md.orientationRate.z, md.velocity.x, lane_change)
      cur_lat = v_ego * v_ego * abs(float(sm['controlsState'].curvature))
      cap = self.step(v_ego, active, bool(cs.gasPressed), bool(cs.leftBlinker), bool(cs.rightBlinker), cur_lat)
      if self.alert and events_sp is not None:
        from openpilot.cereal import custom
        events_sp.add(custom.OnroadEventSP.EventName.curveSpeedTooFast)
      if cap < a_target:
        return float(cap)
      return a_target
    except Exception as e:
      self.failed = True
      try:
        cloudlog.error("fork: curve_speed failed (%s); latched OFF for this drive, the ask passes through", type(e).__name__,
                       exc_info=e)
      except Exception:
        pass
      return a_target

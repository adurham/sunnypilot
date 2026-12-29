"""
Fork (lane launch-style, 2026-12-21): the take-off from a held stop by LongitudinalPersonality, as a PLANNER LAUNCH FLOOR.

Owner, after route 000001e6: "adopt my take off from stop style. Current one is too slow." Design:
wsSTOP/drive-2026-12-21/F-LAUNCH-STYLE-2026-12-21.md, amended by the consult F-CONSULT-launch-style-2026-12-21.md (the
amendments win where they differ). Build record: F-LAUNCH-STYLE-BUILD-2026-12-21.md.

Setting
-------
Upstream's LongitudinalPersonality and nothing else (2026-12-29, FORK.md row 225; before, the file ``/data/launch_style_on``, which
nothing looks for any more). ``get_launch_curve`` is for the take-off what upstream's ``get_accel_boost``, ``get_jerk_factor`` and
``get_T_FOLLOW`` are for the rest of the drive: one answer per personality. Standard has the owner's curve; relaxed and aggressive have
none, i.e. upstream's launch (the model's ask + AccelBoost). On this car the drive mode picks the personality
(DriveModePersonality), and only NORMAL (= standard) arms it. A car whose drive mode is not decoded reads 0 and never arms.
The car layer keys its side of a launch on the same personality (opendbc .../hyundai/launch_style.py).

What it does
------------
After the standstill debounce (fork/standstill_launch.py, 10 go frames at a HELD standstill) releases a stop, and only when
that launch is the owner's no-lead, straight-ahead, NORMAL/standard case (the ARM gates below), the e2e candidate gets a
floor: e2e = max(e2e, floor(tau)), tau = seconds since the release frame. The floor is his own NO-LEAD median felt-accel
curve (39 manual launches, launch-style/scan_all.json) placed on the release clock: the system's first motion comes ~0.38 s
after the release (ESC, median of 100 releases) and an ask reaches the wheels ~0.3 s later, so the ask at tau has to be his
curve at tau - 0.08 s - i.e. his curve almost un-shifted. (The design table was ~0.35 s further ahead; with the release dead
time it would have asked his 1 s value before the car moved.) Capped at ACCEL_MAX 2.0 and by the turn-accel ellipse with the
e2e budget lifted 1.7 -> 2.0 for the floor only; the rise is slewed at <= 5 m/s^3.
It sits on the e2e candidate AFTER the far-lead gate, the turn limit and AccelBoost and BEFORE the stop commitment, the
min(MPC, cruise, e2e) and NoClose, so a close/slow lead (MPC) and NoClose still bind exactly as deployed, and a stop
commitment can still deepen it.

Ends
----
Scheduled (the 1 m/s^3 fade applies to these only): tau >= 4.0 s or vEgo >= 8 m/s -> the floor fades to 0 at <= 1 m/s^3 and
the latch ends once the floor is 0 or below the e2e it is applied to.
Aborts (the floor drops to 0 on the SAME frame; every test reads PRE-floor values - the raw model output, the other
candidates, driver inputs - never the post-floor ask, which the floor itself masks):
  raw model ask (modelV2.action.desiredAcceleration) < 0.2 m/s^2, or < 0.5 x its peak since the arm;
  the model's own shouldStop, or a published stop (any candidate's stop flag / the standstill hold);
  planned intent gone: the model's planned speed at 4 s < 3 m/s (arm needs 4: hysteresis), or at its horizon end < 2 m/s;
  MPC candidate <= 0 or cruise candidate <= 0 (a lead / stop / set speed the other planners see);
  NoClose capping, or the stop commitment deepening the e2e;
  a lead within 20 m (leadOne / leadTwo), any blinker / hazard, |steering| > 30 deg;
  driver gas or brake, long control off, gear not D, personality not standard, drive mode not NORMAL;
  ABS/ESC active (carState.espActive); a non-finite input; any exception (the feature then stays OFF for the drive).
Wheel slip is handled in the CAR layer (carState.wheelSpeeds is not populated on this car; the car layer reads WHL_SPD11).

ARM (all on the release frame, after the hold decided it): the previous published frame was a stop held at standstill, this
frame is the debounce's release by its STANDSTILL rule (10 go frames; never the roll-in rule, never a moving car, never a
plain engage-at-standstill that had no held stop to release), vEgo <= 0.10, standstill, gear D, standard personality, NORMAL
drive mode, no blinker, |steer| <= 15 deg, |desiredCurvature| <= 0.02 1/m, no lead within 20 m, model shouldStop False, raw
ask >= 0.2, planned v(4 s) >= 4 and v(end) >= 3 m/s, MPC and cruise candidates > 0, no pedal, ABS/ESC inactive.
One arm per held stop.
"""
import math

from openpilot.common.realtime import DT_MDL

# ---- the floor -----------------------------------------------------------------------------------------------------------
# his NO-LEAD median felt accel H(t_m), t_m = s since HIS first motion (N=39, launch-style-build/out/style_table.json):
#   0:0.20 .25:0.58 .5:1.59 .75:2.06 1:2.37 1.25:2.47 1.5:2.42 2:2.26 2.5:1.84 3:1.36 3.5:1.22 4:1.27
# table = min(2.0, H(tau - 0.08)), tau = s since the release frame (see the module docstring for the 0.08)
STYLE_TAU = [0.0, 0.25, 0.5, 0.75, 1.0, 2.0, 2.5, 3.0, 3.5, 4.0]
STYLE_A = [0.0, 0.45, 1.25, 1.90, 2.0, 2.0, 1.95, 1.45, 1.25, 1.25]
STYLE_A_MAX = 2.0          # ACCEL_MAX; also the e2e turn budget the floor is held to (the deployed e2e budget is 1.7)
STYLE_T_END = 4.0          # s after the arm: the scheduled end
STYLE_V_END = 8.0          # m/s: the scheduled end
STYLE_RISE_JERK = 5.0      # m/s^3: the floor never rises faster (his p50 peak jerk 4.98)
STYLE_FADE_JERK = 1.0      # m/s^3: the scheduled tail's fade
# turn ellipse for the floor's cap: the planner's own a_total_max(v) table with the 1.7 node lifted to the floor's budget
STYLE_TURN_BP = [20., 40.]
STYLE_TURN_V = [STYLE_A_MAX, 3.2]
STYLE_TURN_MIN = 0.3       # the planner's own floor on the turn limit (a stopped car with the wheel turned can pull away)

# ---- arm gates (release frame) ----------------------------------------------------------------------------------------------
ARM_V_MAX = 0.10           # m/s
ARM_RAW_MIN = 0.20         # m/s^2, raw model ask
ARM_STEER_MAX_DEG = 15.0   # |steeringAngleDeg - angleOffsetDeg|
ARM_CURV_MAX = 0.02        # 1/m, |modelV2.action.desiredCurvature|
ARM_V4_MIN = 4.0           # m/s, the model's planned speed at 4 s
ARM_VEND_MIN = 3.0         # m/s, ... at its horizon end
LEAD_D_MAX = 20.0          # m: a lead (leadOne or leadTwo) at or inside this = not the no-lead case
# ---- aborts (every active frame) ----------------------------------------------------------------------------------------------
ABORT_RAW_MIN = 0.20       # m/s^2
ABORT_RAW_FRAC = 0.5       # x the raw ask's peak since the arm
# m/s: the intent ABORT sits 1 m/s below the arm's 4.0 (hysteresis). On the real-planner replay of the 6 census-armable
# launches the model's planned v(4 s) wandered 3.76-5.75 frame to frame while it kept planning a launch; at 4.0 that noise
# aborted 2 of the 6 (19f, tau 0.55 / 0.65 s). Below 3.0 the model plans a creep, not a launch.
ABORT_V4_MIN = 3.0
ABORT_VEND_MIN = 2.0       # m/s
ABORT_STEER_DEG = 30.0
PLAN_T4 = 4.0              # s

DRIVE_MODE_NORMAL = 1
PERSONALITY_STANDARD = 1   # log.LongitudinalPersonality.standard
LAUNCH_CONFIRM_FRAMES = 10  # fork/standstill_launch.py (the debounce this arms behind); checked against it in the tests

# states and reasons (log codes: longitudinalPlanSP.launchStyle.state / exitReason)
IDLE, ACTIVE, TAIL = 0, 1, 2
EXIT_NONE = 0
EXIT_REASONS = ("none", "t_end", "v_end", "tail_done", "raw_low", "raw_frac", "model_stop", "published_stop", "intent",
                "mpc_le0", "cruise_le0", "noclose", "stop_commit", "lead", "blinker", "steer", "gas", "brake", "long_off",
                "gear", "mode", "esp", "bad_input", "error")
EXIT = {n: i for i, n in enumerate(EXIT_REASONS)}


def get_launch_curve(personality=PERSONALITY_STANDARD):
  """The take-off of one LongitudinalPersonality (raw value): the floor's (s after the release, m/s^2) table, or None = upstream's
  launch. An unknown value has none."""
  return (STYLE_TAU, STYLE_A) if personality == PERSONALITY_STANDARD else None


def _finite(*xs) -> bool:
  try:
    return all(math.isfinite(float(x)) for x in xs)
  except (TypeError, ValueError):
    return False


def _interp(x: float, xp, fp) -> float:
  if x <= xp[0]:
    return float(fp[0])
  for i in range(1, len(xp)):
    if x <= xp[i]:
      w = (x - xp[i - 1]) / (xp[i] - xp[i - 1])
      return float(fp[i - 1] + w * (fp[i] - fp[i - 1]))
  return float(fp[-1])


def style_target(tau: float, personality=PERSONALITY_STANDARD) -> float:
  """The floor's schedule at tau s after the arm (before caps and slew). Only for a personality that has a curve."""
  return _interp(tau, *get_launch_curve(personality))


def style_turn_cap(v_ego: float, steer_deg: float, steer_ratio: float, wheelbase: float) -> float:
  """The planner's turn ellipse (longitudinal_planner.turn_accel_limit) with the 1.7 m/s^2 budget lifted to STYLE_A_MAX,
  floored at STYLE_TURN_MIN like the planner's own use of it."""
  a_total_max = _interp(v_ego, STYLE_TURN_BP, STYLE_TURN_V)
  a_y = abs(v_ego ** 2 * math.radians(steer_deg) / (steer_ratio * wheelbase))
  return max(math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.)), STYLE_TURN_MIN)


def plan_speed_at(v_plan, t_plan, t: float) -> float | None:
  """The model's planned speed at t s (linear interpolation over its own time axis). None if the plan is empty/non-finite."""
  try:
    v = [float(x) for x in v_plan]
    tt = [float(x) for x in t_plan]
  except (TypeError, ValueError):
    return None
  if len(v) < 2 or len(tt) != len(v) or not all(math.isfinite(x) for x in v + tt):
    return None
  return _interp(t, tt, v)


class LaunchInputs:
  """Everything the latch reads on one planner frame, as plain values (the planner fills it from its SubMaster; tests fill it
  directly)."""
  __slots__ = ("active", "v_ego", "standstill", "raw", "model_stop", "v4", "v_end", "curv", "steer", "blinker", "gas",
               "brake", "gear_drive", "personality", "drive_mode", "lead_d", "esp", "mpc", "cruise", "steer_ratio",
               "wheelbase")

  def __init__(self, **kw):
    for k in self.__slots__:
      setattr(self, k, kw.get(k))


class LaunchStyle:
  """Owned by LongitudinalPlanner, stepped on every frame whatever the personality (a change mid-launch has to end the latch).
  ``enabled`` goes False only on an error (``fail``); a replay or test can build it off."""

  def __init__(self, enabled: bool = True, dt: float = DT_MDL):
    self.enabled = enabled
    self.dt = dt
    self.failed = False        # an exception latched the feature off for this planner (the drive)
    self.state = IDLE
    self.tau = 0.
    self.floor = 0.
    self.raw_peak = 0.
    self.exit_reason = EXIT_NONE
    self.arms = 0
    self.inp: LaunchInputs | None = None   # this frame's inputs (read in apply_floor, reused by post)
    # log-only values of this frame (longitudinalPlanSP.launchStyle), written by the planner and here
    self.log_raw = 0.
    self.log_e2e_in = 0.
    self.log_e2e_out = 0.
    self.log_mpc = 0.
    self.log_cruise = 0.
    self.log_v4 = 0.
    self.log_vend = 0.

  @property
  def latched(self) -> bool:
    """Relayed to the car layer (carControlSP.launchStyle): the floor is live or fading."""
    return self.state != IDLE

  def _end(self, reason: str) -> None:
    self.state = IDLE
    self.floor = 0.
    self.tau = 0.
    self.exit_reason = EXIT[reason]

  def fail(self) -> None:
    """Any exception: the feature is OFF for the rest of the drive (today's planner, byte for byte)."""
    self.failed = True
    self.enabled = False
    if self.state != IDLE:
      self._end("error")
    else:
      self.exit_reason = EXIT["error"]

  # ---- frame step 1: on the e2e candidate, BEFORE the stop commitment / min() / NoClose -------------------------------------
  def step_floor(self, e2e: float, inp: LaunchInputs) -> float:
    """Returns the e2e candidate (the floor applied while latched). Evaluates every abort on PRE-floor values."""
    self.inp = inp
    self.log_e2e_in = float(e2e)
    self.log_e2e_out = float(e2e)
    if self.state == IDLE:
      return e2e
    reason = self._abort_reason(inp)
    if reason is not None:
      self._end(reason)
      return e2e
    self.raw_peak = max(self.raw_peak, float(inp.raw))
    if self.state == ACTIVE:
      self.tau += self.dt
      if self.tau >= STYLE_T_END - 1e-9:
        self.state, self.exit_reason = TAIL, EXIT["t_end"]
      elif inp.v_ego >= STYLE_V_END:
        self.state, self.exit_reason = TAIL, EXIT["v_end"]
    if self.state == ACTIVE:
      target = min(style_target(self.tau, inp.personality), STYLE_A_MAX,
                   style_turn_cap(inp.v_ego, inp.steer, inp.steer_ratio, inp.wheelbase))
      # rise slewed; a falling target (the table's own decline, a tighter turn cap) is followed at once
      self.floor = min(target, self.floor + STYLE_RISE_JERK * self.dt) if target > self.floor else target
    else:  # TAIL: fade at <= STYLE_FADE_JERK, end once it is 0 or no longer above the e2e it is applied to
      self.floor = max(0., self.floor - STYLE_FADE_JERK * self.dt)
      if self.floor <= 0. or self.floor <= e2e:
        self._end("tail_done")
        return e2e
    if self.floor > e2e:
      self.log_e2e_out = float(self.floor)
      return self.floor
    return e2e

  def _abort_reason(self, i: LaunchInputs) -> str | None:
    if not _finite(i.v_ego, i.raw, i.steer, i.curv, i.mpc, i.cruise, i.steer_ratio, i.wheelbase):
      return "bad_input"
    if not i.active:
      return "long_off"
    if i.gas:
      return "gas"
    if i.brake:
      return "brake"
    if not i.gear_drive:
      return "gear"
    if get_launch_curve(i.personality) is None or i.drive_mode != DRIVE_MODE_NORMAL:
      return "mode"
    if i.esp:
      return "esp"
    if i.blinker:
      return "blinker"
    if abs(i.steer) > ABORT_STEER_DEG:
      return "steer"
    if i.lead_d is not None and i.lead_d <= LEAD_D_MAX:
      return "lead"
    if i.model_stop:
      return "model_stop"
    if i.raw < ABORT_RAW_MIN:
      return "raw_low"
    if i.raw < ABORT_RAW_FRAC * max(self.raw_peak, float(i.raw)):
      return "raw_frac"
    if i.v4 is None or i.v_end is None or i.v4 < ABORT_V4_MIN or i.v_end < ABORT_VEND_MIN:
      return "intent"
    if i.mpc <= 0.:
      return "mpc_le0"
    if i.cruise <= 0.:
      return "cruise_le0"
    return None

  # ---- frame step 2: AFTER the standstill hold decided the published frame ----------------------------------------------------
  def step_post(self, release: bool, published_stop: bool, noclose_capping: bool, stop_commit_deepened: bool) -> None:
    """release: this frame is the standstill debounce's release by its standstill rule (the planner decides it from the
    debounce's own state). Aborts on what the downstream stages did this frame; arms on a release that passes every gate."""
    if self.state != IDLE:
      if published_stop:
        self._end("published_stop")
      elif noclose_capping:
        self._end("noclose")
      elif stop_commit_deepened:
        self._end("stop_commit")
      return
    if release and self.inp is not None and not published_stop and self._arm_ok(self.inp):
      self.state = ACTIVE
      self.tau = 0.
      self.floor = 0.
      self.raw_peak = float(self.inp.raw)
      self.exit_reason = EXIT_NONE
      self.arms += 1

  def _arm_ok(self, i: LaunchInputs) -> bool:
    if not _finite(i.v_ego, i.raw, i.steer, i.curv, i.mpc, i.cruise, i.steer_ratio, i.wheelbase):
      return False
    return bool(i.active and i.standstill and i.v_ego <= ARM_V_MAX and not i.gas and not i.brake and i.gear_drive
                and get_launch_curve(i.personality) is not None and i.drive_mode == DRIVE_MODE_NORMAL and not i.esp
                and not i.blinker and abs(i.steer) <= ARM_STEER_MAX_DEG and abs(i.curv) <= ARM_CURV_MAX
                and (i.lead_d is None or i.lead_d > LEAD_D_MAX) and not i.model_stop and i.raw >= ARM_RAW_MIN
                and i.v4 is not None and i.v_end is not None and i.v4 >= ARM_V4_MIN and i.v_end >= ARM_VEND_MIN
                and i.mpc > 0. and i.cruise > 0.)


def nearest_lead_d(*leads) -> float | None:
  """The nearest present lead's dRel (radarState LeadData: leadOne, leadTwo); None if none is present. A present lead
  with a non-finite range counts as at 0 m (untrusted = a lead)."""
  best = None
  for ld in leads:
    if bool(ld.present):
      d = float(ld.dRel)
      d = d if math.isfinite(d) else 0.
      best = d if best is None else min(best, d)
  return best


def relay_launch_style(sm) -> bool:
  """controlsd side (carControlSP.launchStyle): the planner's latch, only while longitudinalPlanSP is alive and valid.
  Anything else - never seen, stale, invalid, a cereal without the field - is False. Never raises."""
  try:
    if not (sm.seen['longitudinalPlanSP'] and sm.alive['longitudinalPlanSP'] and sm.valid['longitudinalPlanSP']):
      return False
    return bool(sm['longitudinalPlanSP'].launchStyle.latched)
  except Exception:
    return False

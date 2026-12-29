"""
Fork: Smart Cruise Control (SCC-V vision) fixes + throttle-only guard (adurham/sunnypilot). SCC-M is upstream.

Why this exists (car-features/drive-12e-12f-report.md §B; routes 0000012e / 0000012f)
-----------------------------------------------------------------------------------------
On the owner's throttle-only car (comma pedal, no brake actuator) a negative SCC target is a coast: the pedal goes to 0
and the car sheds ~0.3-0.5 m/s^2. Two SCC defects turned into "openpilot won't accelerate":

1. Vision, launch into an intersection turn (12e @215.75, 12f @1575.0): the moment v crossed MIN_V (5.56 m/s) mid-turn,
   SCC-V went ENTERING (predicted lat accel 2.1-2.5 for the rest of the 90 deg turn) and output
   ``max(v_turn, MIN_V) + a_target * 4 s`` = 2.5-3.2 m/s, i.e. BELOW its own MIN_V floor (the negative term is added
   after the floor). The plan went to -1.2 and the pedal to 0 until the driver overrode.
2. Nothing bounds how long either controller can hold a coast on a car that can only coast.

SCC-M is upstream's ``SmartCruiseControlMap``, unchanged: the fork's map gate was retired because
``SmartCruiseControlMap`` is OFF on this car (default param 0; the map path is never used).

What this module does (all inert for a non-throttle-only car except the vision bug fix, which is generic)
--------------------------------------------------------------------------------------------------------
* ``ForkSCCVision`` (subclass of upstream ``SmartCruiseControlVision``):
  - output floor: the active v target is ``max(upstream, MIN_V)`` (bug fix 1);
  - ENTERING is not entered below ``VISION_MIN_ENTER_V`` = 9 m/s (20 mph). Intersection turns from a stop are taken at
    4-7 m/s; every non-launch ENTERING on 12e/12f was at >= 10 m/s (12e 337, 12f 141, 689, 696);
  - if the car is already turning when ENTERING first fires (current lat accel >= ``VISION_ALREADY_TURNING_LAT_ACC``
    = 1.0 m/s^2), go straight to TURNING (gentle +0.5..0 m/s^2) instead of ENTERING (decel);
  - ENTERING gate (drive 149): upstream enters on the model's PREDICTED lateral accel alone (>= 1.3). A predicted-only
    curvature with almost no CURRENT lateral (a pull-away, an on-ramp merge) got a decel/accel cap it did not need (149:
    676.8, 685.9-689, 1247-1251 held at ~16 m/s for ~4 s while merging). ENTERING now requires current-lateral
    evidence (``current_lat_acc >= VISION_ENTER_CUR_LAT_ACC`` = 0.9) OR a SUSTAINED high prediction
    (``max_pred_lat_acc >= VISION_ENTER_PRED_LAT_ACC`` = 1.8 for ``VISION_ENTER_PRED_HOLD_S`` = 0.4 s; a genuine curve
    holds pred >= 1.8 well before current lateral arrives -- 149's legit 1938 case held >= 1.9 for ~1.2 s first -- while
    noise spikes at 1.3-1.6 never reach it). Feature stays ON.
  - merge-gate exclusion: while a setspeed-ease merge window is open and the current lateral is below
    ``VISION_ENTER_CUR_LAT_ACC``, SCC-V's output is released (``V_CRUISE_UNSET``) so it cannot bind the arbitrated
    target (``ForkSmartCruiseControl`` passes the merge state in). A real curve inside the window (current lateral
    corroborated) is untouched, so legit curve slowdowns stay exactly as upstream.
* ``ForkSmartCruiseControl`` (subclass of upstream ``SmartCruiseControl``) replaces the vision controller and adds the
  throttle-only guard: when an SCC output is asking to slow (below vEgo - 0.5 m/s) and the previous plan accel is a coast
  (< -0.05 m/s^2) WITHOUT lateral corroboration (current lat accel < 1.0 and model-predicted lat accel < 1.3, i.e.
  no sign of a curve now or within the model horizon), time accumulates. After ``GUARD_UNCORROBORATED_S`` = 2 s the
  guard latches and the SCC outputs are released (V_CRUISE_UNSET) until lateral evidence appears, the raw SCC targets
  no longer ask to slow (raw >= vEgo + 1 m/s, hysteresis on the RAW outputs so the release cannot sawtooth), or
  longitudinal disengages. Sized on 12e/12f (an12ef/scc_uncorr.py): the only uncorroborated SCC coast > 0.7 s on both
  routes is the 12f @699 phantom (5.4 s); every legit curve slowdown, incl. the 9.5 s 12f @1349 highway curve, had
  predicted lat >= 1.3 from its start. Why release instead of "hold speed": the controller's own premise (a curve) has
  no evidence for 2 s; holding 20 m/s on a merge into 30 m/s traffic is still the failure; a real curve becomes visible
  to the model and re-arms SCC (corroboration resets the guard). Why not a blind timer on all SCC decel: it would cap
  legit slowdowns (12f @1349 needed 9.5 s) on a car whose only decel is a coast.

Placement: upstream SCC files are untouched (subclass + override), so upstream SCC changes merge cleanly. The single
hook is in ``LongitudinalPlannerSP.__init__`` (``self.scc = ForkSmartCruiseControl(...)``). The overridden upstream
members are pinned by ``fork/tests/test_scc.py::TestUpstreamHooks`` so a rename upstream fails a test instead of
silently dropping the fix.
"""
import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import MIN_V
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.vision_controller import (
  ACTIVE_STATES as VISION_ACTIVE_STATES, ENABLED_STATES as VISION_ENABLED_STATES, SmartCruiseControlVision, VisionState)

# --- vision ---
VISION_MIN_ENTER_V = 9.0               # m/s; no ENTERING below 20 mph (intersection turns from a stop: 4-7 m/s)
VISION_ALREADY_TURNING_LAT_ACC = 1.0   # m/s^2; already in the turn when ENTERING first fires -> TURNING
# ENTERING gate: a curve must be corroborated. Upstream enters on the model's PREDICTED lateral accel alone
# (>= 1.3 m/s^2), so a pull-away or an on-ramp merge with predicted curvature and almost no current lateral
# gets a decel/accel-cap it does not need (drive 149: 676.8, 685.9-689, 1247-1251 the on-ramp merge held at
# ~16 m/s for ~4 s). Enter only with CURRENT-lateral evidence, or a SUSTAINED high prediction.
VISION_ENTER_CUR_LAT_ACC = 0.9         # m/s^2; current lateral accel at/above this corroborates a curve now
VISION_ENTER_PRED_LAT_ACC = 1.8        # m/s^2; ... or the prediction has been at/above this for HOLD_S (a genuine
                                       # curve not yet felt; noise spikes at 1.3-1.6 never reach it, and 1.3-1.6
                                       # bursts die before HOLD_S). 1.8 = the top of the drive-149 touchy band.
VISION_ENTER_PRED_HOLD_S = 0.4         # s; sustained-prediction hold. A real curve holds pred >= 1.8 for its whole
                                       # approach (the legit 1938 case: pred >= 1.9 from 1937.4, ~1.2 s before current
                                       # lateral arrives), so a short hold cannot lose a genuine slowdown.

# --- throttle-only guard ---
GUARD_UNCORROBORATED_S = 2.0           # s of uncorroborated SCC coast before the SCC targets are released
GUARD_SLOW_MARGIN = 0.5                # m/s; SCC output below vEgo - this = "asking to slow"
GUARD_RESET_MARGIN = 1.0               # m/s; raw SCC output above vEgo + this = no longer asking to slow (hysteresis)
GUARD_COAST_ACCEL = -0.05              # m/s^2; previous plan accel below this = coasting
GUARD_LAT_ACC_TH = 1.0                 # m/s^2; current lat accel at/above = in a curve (corroborated)
GUARD_PRED_LAT_ACC_TH = 1.3            # m/s^2; predicted lat accel at/above = curve ahead (= SCC-V entry threshold)


class ForkSCCVision(SmartCruiseControlVision):
  def __init__(self):
    super().__init__()
    self._enter_pred_t = 0.       # s; how long max_pred_lat_acc has been >= VISION_ENTER_PRED_LAT_ACC while enabled
    self.merge_excluded = False   # set each cycle by ForkSmartCruiseControl: the merge gate asked SCC-V out

  def _entering_corroborated(self) -> bool:
    """ENTERING needs current-lateral evidence, or a sustained high prediction (see the constants)."""
    if self.current_lat_acc >= VISION_ENTER_CUR_LAT_ACC:
      return True
    return self._enter_pred_t >= VISION_ENTER_PRED_HOLD_S

  def get_v_target_from_control(self) -> float:
    v_target = super().get_v_target_from_control()
    if self.is_active:
      # upstream adds a_target * horizon AFTER its own MIN_V floor, so the output can go below it (2.5-3.2 m/s on 12e/12f)
      return max(v_target, MIN_V)
    return v_target

  def _update_state_machine(self) -> tuple[bool, bool]:
    prev_state = self.state
    # accumulate the sustained-prediction timer off the state BEFORE the transition (a genuine curve holds pred high
    # through the enabled phase, so the timer is full when the pred threshold is reached)
    if prev_state == VisionState.enabled and self.max_pred_lat_acc >= VISION_ENTER_PRED_LAT_ACC:
      self._enter_pred_t += DT_MDL
    else:
      self._enter_pred_t = 0.
    super()._update_state_machine()
    if prev_state == VisionState.enabled and self.state == VisionState.entering:
      if self.v_ego < VISION_MIN_ENTER_V:
        self.state = VisionState.enabled
      elif self.current_lat_acc >= VISION_ALREADY_TURNING_LAT_ACC:
        self.state = VisionState.turning
      elif not self._entering_corroborated():
        self.state = VisionState.enabled
    return self.state in VISION_ENABLED_STATES, self.state in VISION_ACTIVE_STATES


class ThrottleOnlySCCGuard:
  """Releases SCC targets that hold a coast without lateral evidence of a curve (see module docstring)."""

  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.uncorroborated_t = 0.
    self.latched = False

  def reset(self) -> None:
    self.uncorroborated_t = 0.
    self.latched = False

  def update(self, long_enabled: bool, v_ego: float, a_prev: float, raw_v_targets: tuple[float, ...],
             current_lat_acc: float, max_pred_lat_acc: float) -> bool:
    """-> True while the SCC targets must be released."""
    raw_min = min(raw_v_targets)
    corroborated = current_lat_acc >= GUARD_LAT_ACC_TH or max_pred_lat_acc >= GUARD_PRED_LAT_ACC_TH
    if not long_enabled or corroborated or raw_min >= v_ego + GUARD_RESET_MARGIN:
      self.reset()
      return False
    if raw_min < v_ego - GUARD_SLOW_MARGIN and a_prev < GUARD_COAST_ACCEL:
      self.uncorroborated_t += self.dt
    if self.uncorroborated_t >= GUARD_UNCORROBORATED_S:
      self.latched = True
    return self.latched


class ForkSmartCruiseControl(SmartCruiseControl):
  def __init__(self, throttle_only: bool = False):
    # upstream builds the plain vision controller; replace it with the fork subclass (same constructor contract)
    super().__init__()
    self.vision = ForkSCCVision()
    self.throttle_only = throttle_only
    self.guard = ThrottleOnlySCCGuard()
    self.guard_active = False
    self._last_supersede_key = None

  def _log_supersede(self, merging: bool, excluded: bool, v_ego: float) -> None:
    """Route data: a state change of the merge-gate exclusion (no capnp change)."""
    key = (merging, excluded)
    if key == self._last_supersede_key:
      return
    self._last_supersede_key = key
    cloudlog.event("scc_vision_supersede", merging=merging, excluded=excluded, v_ego=round(float(v_ego), 2),
                   vision_state=str(self.vision.state), vision_v=round(float(self.vision.output_v_target), 2))

  def update(self, sm: messaging.SubMaster, long_enabled: bool, long_override: bool, v_ego: float, a_ego: float,
             v_cruise: float, merging: bool = False) -> None:
    super().update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise)

    # merge-gate exclusion: while a setspeed-ease merge window is open, SCC-V must not bind the arbitrated target
    # unless it carries CURRENT-lateral evidence of a real curve (drive 149: the 1247-1251 on-ramp merge was a
    # predicted-only cap; the legit 1222 curve inside the 1213.9-1229.5 window must still bind). No capnp change.
    excluded = bool(merging and long_enabled and self.vision.current_lat_acc < VISION_ENTER_CUR_LAT_ACC)
    self.vision.merge_excluded = excluded
    if excluded:
      self.vision.output_v_target = V_CRUISE_UNSET
    self._log_supersede(bool(merging), excluded, v_ego)

    was_active = self.guard_active
    self.guard_active = False
    if self.throttle_only:
      # a_ego here is the planner's previous output accel (LongitudinalPlanner passes self.output_a_target)
      raw = (self.vision.output_v_target, self.map.output_v_target)
      self.guard_active = self.guard.update(long_enabled, v_ego, a_ego, raw,
                                            self.vision.current_lat_acc, self.vision.max_pred_lat_acc)
      if self.guard_active != was_active:
        cloudlog.event("scc_throttle_only_guard", released=self.guard_active, v_ego=round(float(v_ego), 2),
                       a_prev=round(float(a_ego), 2), vision_v=round(float(raw[0]), 2), map_v=round(float(raw[1]), 2),
                       vision_state=str(self.vision.state), map_state=str(self.map.state),
                       cur_lat=round(float(self.vision.current_lat_acc), 2), pred_lat=round(float(self.vision.max_pred_lat_acc), 2))
      if self.guard_active:
        self.vision.output_v_target = V_CRUISE_UNSET
        self.map.output_v_target = V_CRUISE_UNSET

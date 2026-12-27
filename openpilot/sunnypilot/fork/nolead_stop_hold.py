"""
Fork (lane fault2, 2026-12-27): a stop openpilot is making with NO CAR AHEAD is not given up again until the model really
asks to go. Default OFF.

Why this exists (route 000001f3, 2026-12-26, "fault 2")
-------------------------------------------------------
With no lead the driving model is the only one that asks for the stop: the MPC and cruise candidates want to reach the set
speed all along. Its stop flag is one test, ``v < 0.3 m/s and ask < 0.1 m/s^2`` (selfdrive/controls/lib/drive_helpers.py),
with no hysteresis in either term, and near a standstill the model sits right on both edges:

  * 22:37:55 - at the standstill the model's ask hovered at 0.10-0.11. The stop was published and given up again four times in
    5 s; each time the brake level fell from 7-27 to 0-2 within 0.3 s, twice with our own pedal behind it, and the car rolled.
    The roll-in rule of fork/standstill_launch.py let go on the second frame because the plan "travels" 41-53 m (it does that
    while the model is still stopping: a stop-and-go plan), its standstill rule because the flicker lasted 16 frames, not 9.
  * 22:42:38 - the model's own plan ended 0.2 m ahead, but its ask faded to +0.01 at 0.36 m/s: the brake law lets go at an
    ask of 0, so the level was 0 before any stop had been published. The stop flag then came on for one frame at 0.29 m/s,
    the car read 0.31 and the hold no longer applied (its limit is 0.30). The driver finished the stop.

What tells a real launch from a flicker is the ask itself, not how long the flag stays off and not the planned travel. On 63
real no-lead launches from a standstill the model's ask passed 0.2 m/s^2 after 0.40 s (median; 57 of 63 within 0.60 s), and
the shipped debounce waits 0.45 s anyway. With the car's present model the 9 flickers of route 1f3 stayed at or below 0.13 and
its 7 launches reached 0.36 or more (wsSTOP/drive-2026-12-26/F-FAULT2-STOP-HOLD-2026-12-27.md).

What it does
------------
An OUTPUT FILTER behind the standstill debounce / blinker hold (fork/standstill_launch.py), whose state and decisions it never
touches. It applies only while no lead (leadOne / leadTwo) is within LEAD_D_MAX.

  LATCH    a stop is published (no lead for LEAD_CLEAR_FRAMES before it), or
  FINISH   no stop is published yet, but the car is below FINISH_V, the model's 10 s plan ends within FINISH_TRAVEL_M and the
           published ask has faded above FINISH_ASK, FINISH_FRAMES in a row: the brake is about to be let go in a stop the
           model still plans. The stop is published now, while the brake is still on.
  HOLD     while latched, a frame the chain publishes as a GO is published as the hold the debounce itself uses:
           (shouldStop True, accel min(ask, 0)).
  RELEASE  on the first frame where the chain says go AND the model means it: its own ask (modelV2.action
           .desiredAcceleration, before AccelBoost) at GO_ASK or more on GO_FRAMES go frames in a row and not falling, or
           SUSTAIN_FRAMES go frames in a row with a planned travel of SUSTAIN_TRAVEL_M or more. That frame passes through
           unchanged. It runs IN PARALLEL with the debounce, so a launch whose ask is there by the time the debounce lets go
           starts exactly when it starts today.
  DROPPED  at once by gas, brake, longitudinal off, the blinker hold's go-ahead, a lead within LEAD_D_MAX on a go frame, the
           car at KEEP_V or faster, or any exception (the planner then switches the feature off for the drive).

It never turns a stop into a go, never raises an ask, never adds gas. With a lead within 20 m the planner is today's.

Switch
------
A FILE, not a Params key: ``/data/nolead_stop_hold_on``. Read ONCE when the planner is built (plannerd starts with the drive),
never re-read. Absent, unreadable or any stat error = OFF. OFF = the planner reads no message field for this feature and calls
nothing in here.
"""
import math
import os

from openpilot.sunnypilot.fork.launch_style import LEAD_D_MAX

NOLEAD_STOP_HOLD_ON_FILE = "/data/nolead_stop_hold_on"

LEAD_CLEAR_FRAMES = 20      # 1.0 s at 20 Hz without a lead within LEAD_D_MAX (20 m) before a stop may latch
KEEP_V = 1.0                # m/s: a held stop is handed back at this speed (the flag's own 0.30 is where the hold used to be lost)
# ---- release: the model means it -----------------------------------------------------------------------------------------
GO_ASK = 0.20               # m/s^2, the model's own ask; also what the launch floor needs to arm (launch_style.ARM_RAW_MIN)
GO_FRAMES = 2               # go frames in a row at GO_ASK or more, the last one not below the first
SUSTAIN_FRAMES = 30         # 1.5 s: a weak go releases after this many go frames in a row ...
SUSTAIN_TRAVEL_M = 10.0     # m: ... with at least this much planned travel (the longest weak flicker like that on record: 24 frames)
# ---- finish: the plan ends here, the ask has faded -------------------------------------------------------------------------
FINISH_V = 0.60             # m/s
FINISH_TRAVEL_M = 2.0       # m, modelV2.position.x[-1]
FINISH_ASK = -0.10          # m/s^2, the published ask (the brake law lets go at 0)
FINISH_FRAMES = 2


def nolead_stop_hold_file_on(path: str | None = NOLEAD_STOP_HOLD_ON_FILE) -> bool:
  """True only if the switch file positively exists. Missing path / no /data / any error -> False (OFF)."""
  if not path:
    return False
  try:
    return os.path.exists(path)
  except Exception:
    return False


def _log_event(name: str, **kw) -> None:
  """One cloudlog event per call; at most three per held stop, never per frame. Never raises into the planner."""
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.event(name, **kw)
  except Exception:
    pass


def _r(x, n: int = 2) -> float | None:
  return round(float(x), n) if x is not None and math.isfinite(x) else None


class NoLeadStopHold:
  """Owned by LongitudinalPlanner. ``enabled`` is decided once, at construction (the file, or ``enabled`` in tests)."""

  def __init__(self, on_file: str | None = None, enabled: bool | None = None):
    # on_file None = the module's NOLEAD_STOP_HOLD_ON_FILE resolved NOW (a replay / test can redirect the module constant)
    path = NOLEAD_STOP_HOLD_ON_FILE if on_file is None else on_file
    self.enabled = nolead_stop_hold_file_on(path) if enabled is None else bool(enabled)
    self.failed = False        # an exception switched the feature off for this planner (the drive)
    self.latched = False       # a no-lead stop is being made or held: a go needs the release rule
    self.holding = False       # this frame was converted from a go to a hold (False for good while the feature is OFF)
    self.held_frames = 0       # frames converted since the latch
    self.end_reason = ""       # why the last latch ended (tests / replays)
    self.lead_clear = 0        # frames in a row without a lead within LEAD_D_MAX, up to LEAD_CLEAR_FRAMES
    self.sustain_frames = 0    # go frames (no candidate asks for a stop) in a row with a planned travel of SUSTAIN_TRAVEL_M or more
    self.asks: list[float] = []   # the model's ask on the last GO_FRAMES go frames in a row
    self.finish_frames = 0
    if self.enabled:
      _log_event("nolead_stop_hold_on")

  def _drop(self, reason: str, v_ego: float | None = None, ask: float | None = None, travel: float | None = None) -> None:
    if self.latched and self.held_frames:
      _log_event("nolead_stop_hold_end", reason=reason, held_frames=int(self.held_frames), v_ego=_r(v_ego), ask=_r(ask),
                 plan_travel=_r(travel, 1))
    if self.latched:
      self.end_reason = reason
    self.latched = False
    self.held_frames = 0
    self.finish_frames = 0

  def fail(self) -> None:
    """Any exception: the feature is OFF for the rest of the drive (today's planner)."""
    self._drop("error")
    self.failed = True
    self.enabled = False
    self.holding = False

  def _launch_confirmed(self) -> str | None:
    a = self.asks
    if len(a) == GO_FRAMES and min(a) >= GO_ASK and a[-1] >= a[0]:
      return "ask"
    if self.sustain_frames >= SUSTAIN_FRAMES:
      return "sustain"
    return None

  def update(self, stop_ask: bool, out_stop: bool, out_a: float, active: bool, v_ego: float | None, model_ask: float | None,
             plan_travel: float | None, lead_d: float | None, gas: bool, brake: bool, go_ahead: bool) -> tuple[bool, float]:
    """stop_ask: any candidate asks for a stop this frame (before the holds). out_stop / out_a: what the shipped chain would
    publish. model_ask: modelV2.action.desiredAcceleration. plan_travel: modelV2.position.x[-1]. lead_d: the nearest present
    lead's distance or None. go_ahead: the blinker hold's driver consent. v_ego / model_ask / plan_travel None = not finite.
    Returns the pair to publish."""
    self.holding = False
    near = lead_d is not None and lead_d <= LEAD_D_MAX
    self.lead_clear = 0 if near else min(self.lead_clear + 1, LEAD_CLEAR_FRAMES)
    clear = self.lead_clear >= LEAD_CLEAR_FRAMES

    # evidence for a launch: only the model's own go frames count, a stop frame starts it again
    if stop_ask or not active:
      self.sustain_frames = 0
      self.asks = []
    else:
      self.sustain_frames = self.sustain_frames + 1 if plan_travel is not None and plan_travel >= SUSTAIN_TRAVEL_M else 0
      self.asks = (self.asks + [model_ask if model_ask is not None else -math.inf])[-GO_FRAMES:]

    if not active or gas or brake or go_ahead or v_ego is None:
      self._drop("gas" if gas else "brake" if brake else "long_off" if not active else "go_ahead" if go_ahead else "bad_input",
                 v_ego, model_ask, plan_travel)
      return out_stop, out_a

    if out_stop:
      # the chain publishes the stop itself: nothing to convert, but from here on a go has to be a real one
      self.latched = self.latched or clear
      self.finish_frames = 0
      return out_stop, out_a

    if not self.latched:
      fading = bool(clear and v_ego < FINISH_V and plan_travel is not None and plan_travel <= FINISH_TRAVEL_M and out_a > FINISH_ASK)
      self.finish_frames = self.finish_frames + 1 if fading else 0
      if self.finish_frames < FINISH_FRAMES:
        return out_stop, out_a
      self.latched = True
      self.finish_frames = 0
      _log_event("nolead_stop_hold_finish", v_ego=_r(v_ego), ask=_r(out_a, 3), plan_travel=_r(plan_travel, 1))

    # latched, and the chain would publish a go
    reason = "lead" if near else "speed" if v_ego >= KEEP_V else self._launch_confirmed()
    if reason is not None:
      self._drop(reason, v_ego, model_ask, plan_travel)
      return out_stop, out_a
    if self.held_frames == 0:
      _log_event("nolead_stop_hold_arm", v_ego=_r(v_ego), ask=_r(model_ask), plan_travel=_r(plan_travel, 1))
    self.held_frames += 1
    self.holding = True
    return True, min(out_a, 0.)

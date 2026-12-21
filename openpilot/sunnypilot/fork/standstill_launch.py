"""
Fork: a held standstill is released only by a SUSTAINED launch decision (adurham/sunnypilot, route 194 bookmark 8).

Why this exists
---------------
Route 194 at t_route 820.1 s: the car had been held at a no-lead stop for 9.7 s (longcontrol ``stopping``, FCA11 hold at
20 LSB, plan.shouldStop True). Then the vision model's ``action.shouldStop`` FLICKERED - planner go-runs of 4, 1, 2 and 3
frames (0.05 s each) inside 1.5 s, with ``desiredAcceleration`` +0.02 ... +0.29 - and every go frame was published
straight through: plan.shouldStop False takes ``long_control_state_trans`` from ``stopping`` to ``pid`` on the same frame,
the PID's output (+0.02 ... +0.29) is above the brake law's -0.30 release threshold, so the 20 LSB hold dropped to 0 LSB
within 0.1 s. The flicker then went back to ``stopping``, whose ramp starts from the last (positive) output and descends at
only 1 m/s^2/s, so no new brake episode could open (onset needs <= -0.5) for ~0.8 s - the DCT's creep torque (+22..26 Nm at
our holds, see lane-C STATE) rolled the car to 0.71 m/s with no pedal and the driver braked. No lead, no driver input, no
launch: one model flag that never stayed False for more than 4 frames.

Archive census (2,381 segments, every held stop that the planner released while long-active, release_all.py): 81
releases; every real launch has a go-run of >= 10 frames inside its first 4 s (74/74 launches), while both releases that
ended in a driver brake never did on their own before it (194#8: 4, 1, 2, 3; 159 s51: 2, 2, 1 then 36 frames later).

What it does
------------
While the car is at a standstill that the plan was holding (the previous published shouldStop was True and
carState.standstill), a frame whose candidates say "go" is published as a HOLD (shouldStop True, accel min(ask, 0)) until
the go decision has been seen on LAUNCH_CONFIRM_FRAMES consecutive frames. The first frame that reaches the count is passed
through unchanged, and so is every frame after it until the car is held stopped again. It never adds a go, never raises an
ask, never touches a moving car, and resets (pass-through) whenever the planner itself resets (long inactive / override).
Cost: a genuine launch from a held stop starts 0.5 s later.

Roll-in extension (stop-creep lane, 2026-11-29, owner drive 000001c4)
---------------------------------------------------------------------
The rule above arms only once the stop has been PUBLISHED at ``carState.standstill``. ``standstill`` comes on at
vEgo ~0.09 m/s, 0.3-0.6 s after the planner has already published ``shouldStop`` (the car is still rolling in, 0.3 -> 0.1
m/s), and the SAME model-flag flicker happens in that window, where nothing guards it. On the owner's drive two of the
three creeps were exactly that: ``shouldStop`` 1 -> 0 for 10 and 3 plan frames at v 0.18 / 0.10 m/s, ask crossing
+0.02..+0.08 (no lead: the published flag IS the model's ``action.shouldStop``, the MPC and cruise candidates never say
stop), ``longControlState`` stopping -> pid, the FCA11 level 7 -> 0 within 0.2 s (the 0056 clamp disarms on the same
frame: ``standstill and bn <= 0``), the car rolled 0.24 m to 0.31 m/s, then the law re-ramped 1 -> 26 LSB at 4 per send into
a moving car (jerk 4.6 m/s^3, grab -1.4 m/s^2). Measured over the 2026-11-21..11-29 drives (the current planner family, 98
engaged held stops): 14 roll-in / near-standstill go runs of 1-11 frames that were not launches; 7 of them released the brake and
all 7 then rolled 0.04-0.24 m (median 0.20 m); the 7 where the level happened to stay up rolled 0-0.10 m. The released
events also have the longer go runs, so that comparison is suggestive, not clean (see the lane report).

So the same hold now ALSO arms while the stop is published below ROLLIN_V_MPS (0.30 m/s - the speed under which the
planner's own ``should_stop`` calls a go a stop) before standstill. A go run that begins there (the last published stop
frame, or the first go frame, was rolling in) is confirmed by either of

  * ROLLIN_CONFIRM_FRAMES (16 = 0.8 s: the longest roll-in dither in the corpus was 11 frames in this planner family and
    14 in the previous one), or
  * INTENT: the model's planned travel (modelV2.position.x[-1], its 10 s horizon) >= ROLLIN_INTENT_TRAVEL_M (20 m) on
    ROLLIN_INTENT_FRAMES (2) consecutive go frames. Nine of nine logged real roll-in launches plan 21-70 m on their first
    frame, so a launch that shows intent is delayed by one frame (50 ms), not by the count; this family's dithers plan
    -0.4..+7 m. A dither that DID show intent is released exactly as it is today, so the test can only ever cost latency
    on a launch with no planned travel, never add a go.

A go run that begins at a held standstill keeps the shipped rule byte for byte (LAUNCH_CONFIRM_FRAMES, no intent test).
With ``v_ego`` not passed, or ROLLIN_HOLD_ENABLED False, the whole class is the shipped class. It never adds a go, never
raises an ask, never touches a car at v >= ROLLIN_V_MPS that is not at standstill, and resets with the planner.
"""
import math
import os

LAUNCH_CONFIRM_FRAMES = 10   # 0.5 s at 20 Hz: consecutive go frames before a held standstill may release

ROLLIN_HOLD_ENABLED = True       # code switch (no param, no libparams rebuild): False = the shipped debounce exactly
ROLLIN_V_MPS = 0.30              # m/s: the planner's own should_stop speed (drive_helpers.should_stop)
ROLLIN_CONFIRM_FRAMES = 16       # 0.8 s at 20 Hz: a roll-in go run with no planned travel releases only after this many frames
ROLLIN_INTENT_TRAVEL_M = 20.0    # m: modelV2.position.x[-1] (10 s horizon) at or above this = the model plans to drive off
ROLLIN_INTENT_FRAMES = 2         # consecutive go frames that must show it
ROLLIN_KILL_FILE = "/data/rollin_hold_off"   # `touch` = the roll-in extension is OFF (the shipped debounce exactly), no rebuild/reboot
ROLLIN_KILL_CHECK_FRAMES = 20    # the kill file is re-read once a second, not every frame


def finite_or_none(x) -> float | None:
  """The planner's inputs are floats from a capnp reader; anything non-finite (or not a number) is passed on as None."""
  try:
    f = float(x)
  except (TypeError, ValueError):
    return None
  return f if math.isfinite(f) else None


def _log_event(name: str, **kw) -> None:
  """One cloudlog event per roll-in hold (arm / release), so a drive can be scored from its rlog without a control arm.
  Only ever called for a run that began in the roll-in (rare), never per frame. Never raises into the planner."""
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.event(name, **kw)
  except Exception:
    pass


class StandstillLaunchDebounce:
  """Owned by LongitudinalPlanner. ``update`` returns the (possibly held) (should_stop, a_target) pair."""

  def __init__(self, kill_file: str | None = ROLLIN_KILL_FILE):
    self._kill_file = kill_file
    self._kill_on = False
    self._kill_tick = 0
    self.held = False         # the previous PUBLISHED frame was a hold: at standstill, or rolling in below ROLLIN_V_MPS
    self.go_frames = 0        # consecutive frames whose raw candidates said go, while held
    self.holding = False      # this frame was converted from go to hold (diagnostics / tests)
    self.held_rollin = False  # the last published stop frame was still rolling in (not yet at standstill)
    self.run_rollin = False   # the current go run began in the roll-in (decided on its first frame)
    self.intent_frames = 0    # consecutive go frames of the current roll-in run whose plan travels >= ROLLIN_INTENT_TRAVEL_M

  def reset(self) -> None:
    self.held = False
    self.go_frames = 0
    self.holding = False
    self.held_rollin = False
    self.run_rollin = False
    self.intent_frames = 0

  def update(self, should_stop: bool, a_target: float, standstill: bool, active: bool,
             v_ego: float | None = None, plan_travel: float | None = None) -> tuple[bool, float]:
    self.holding = False
    if not active:
      self.reset()
      return should_stop, a_target
    if self._kill_file:
      if self._kill_tick % ROLLIN_KILL_CHECK_FRAMES == 0:
        self._kill_on = os.path.exists(self._kill_file)
      self._kill_tick += 1
    # rolling in = below the planner's own stop speed but carState.standstill has not come on yet. None / NaN -> not a roll-in.
    rollin = bool(ROLLIN_HOLD_ENABLED and not self._kill_on and not standstill and v_ego is not None and v_ego < ROLLIN_V_MPS)
    # a go run that began AT a held standstill is the shipped rule's, to its end: it stops being held the moment the flag drops
    # (the car started to move), exactly as the shipped class does - the roll-in only ever adds runs that began before standstill
    in_standstill_run = self.go_frames > 0 and not self.run_rollin
    near_stop = bool(standstill) or (rollin and not in_standstill_run)
    if self.held and near_stop and not should_stop:
      if self.go_frames == 0:
        # first go frame of a run: where did it begin? (a run that began in the roll-in keeps the roll-in rule to its end,
        # even when standstill comes on mid-run: the shipped rule was never armed for it)
        self.run_rollin = bool(ROLLIN_HOLD_ENABLED and not self._kill_on and (self.held_rollin or rollin))
        self.intent_frames = 0
      self.go_frames += 1
      if self.run_rollin:
        self.intent_frames = self.intent_frames + 1 if (plan_travel is not None and plan_travel >= ROLLIN_INTENT_TRAVEL_M) else 0
        by_intent = self.intent_frames >= ROLLIN_INTENT_FRAMES
        release = self.go_frames >= ROLLIN_CONFIRM_FRAMES or by_intent
        if self.go_frames == 1 and not release:
          _log_event("rollin_hold_arm", v_ego=float(v_ego) if v_ego is not None else None,
                     plan_travel=float(plan_travel) if plan_travel is not None else None)
        if release:
          _log_event("rollin_hold_release", reason="intent" if by_intent else "count", go_frames=int(self.go_frames),
                     plan_travel=float(plan_travel) if plan_travel is not None else None)
      else:
        release = self.go_frames >= LAUNCH_CONFIRM_FRAMES
      if not release:
        self.holding = True
        return True, min(a_target, 0.)
    elif should_stop:
      self.go_frames = 0
      self.intent_frames = 0
    # published this frame: held iff the car is stopped (or rolling in) and the output is a stop
    self.held = bool(near_stop and should_stop)
    if should_stop:
      self.held_rollin = bool(rollin)
    if not near_stop:
      self.go_frames = 0
      self.intent_frames = 0
      self.run_rollin = False
      self.held_rollin = False
    return should_stop, a_target


# ---------------------------------------------------------------------------------------------------------------------
# Blinker hold (lane G1, 2026-12-04, route 000001c9 mark #3)
# ---------------------------------------------------------------------------------------------------------------------
# On 000001c9 at 9:36.91 the owner put the LEFT blinker on at a held stop (FCA11 hold, no lead). The turn desire made the
# e2e model plan "go"; the go run was sustained, so the class above released the stop (9:38.22) and the car launched
# toward the intersection until the owner braked (9:39.56). A go run is not consent to turn.
#
# StandstillBlinkerHold = the class above, UNCHANGED (it still runs on every frame with the same inputs and keeps its own
# state, so its decision is exactly the shipped one), followed by an OUTPUT FILTER: while a turn blinker is on and the
# published stop is held with the car stopped, a frame the class above publishes as a GO is published as the same hold it
# uses itself, (shouldStop True, accel min(ask, 0)), unless the driver has given the go-ahead. Every frame the class
# above publishes as a hold or a stop is passed through untouched, so the result holds on a SUPERSET of the shipped hold
# frames, on every frame and for any input history, and with no blinker it IS the shipped output. The blinker hold ends:
#   * on blinker off: the shipped decision for that frame is published - a go it has already confirmed releases at once,
#     a run it is still debouncing (its 10-frame rule, or its roll-in rule after a creep) keeps its own count;
#   * on the driver's GO-AHEAD (``go_consent``): gas / RES / SET+ while the stop is held, or gas seen during the planner
#     reset that the gas press itself causes (long override) when that reset began at a held stop. From then on the
#     shipped decision is published (after a reset the class above re-debounces a held stop itself: 10 frames) until the
#     car has LEFT (moving at >= ROLLIN_V_MPS on CONSENT_LEAVE_FRAMES frames in a row), the blinker goes off, or the
#     driver brakes. So a light gas tap that does not move the car is not undone by the next stop frame (sign-off 8 SF2),
#     and the next stop after the car has driven off is guarded again. A RES press while the planner is reset (the engage
#     press) is not a go-ahead;
#   * the planner resetting (long inactive: brake, disengage, override) passes everything through, as the class above does.
# A lead that moves away while the blinker is on does NOT release it: the driver taps the gas (the accepted price).
# It arms only once a stop has been published with the car at carState.standstill (never in the roll-in), and keeps a
# creep under its own hold (standstill off, v < ROLLIN_V_MPS) held. It never adds braking and never raises an ask.
# Off switch: `touch /data/blinker_hold_off`. No Params key on purpose: a new key needs a libparams rebuild, which the
# Python-only overlay deploy does not do. The file is stat()ed only on frames where the hold would act: on the first such
# frame of every held stop (the cached answer is dropped whenever the published stop ends, so removing the file re-enables
# the guard at the next stop - sign-off 8 N1), then at most once per BLINKER_HOLD_CHECK_FRAMES acting frames. Anything but
# a positive stat keeps the hold ON.
BLINKER_HOLD_KILL_FILE = "/data/blinker_hold_off"
BLINKER_HOLD_CHECK_FRAMES = 20   # 1 s at 20 Hz
CONSENT_LEAVE_FRAMES = 10        # 0.5 s at 20 Hz: moving at >= ROLLIN_V_MPS this many frames in a row = the car has left


def blinker_hold_killed(kill_file: str | None = BLINKER_HOLD_KILL_FILE) -> bool:
  """True only when the kill file positively exists. Missing / unreadable / any stat error -> False (the hold stays ON)."""
  if not kill_file:
    return False
  try:
    os.stat(kill_file)
    return True
  except Exception:
    return False


class StandstillBlinkerHold(StandstillLaunchDebounce):
  """The shipped StandstillLaunchDebounce plus the blinker hold, an output filter (see the block comment above).
  The planner writes ``in_blinker`` / ``in_driver_go`` / ``in_gas`` / ``in_brake`` before every update(): attributes, not
  arguments, so update() keeps the shipped positional signature (pinned by test_standstill_rollin_hold's wiring test) and
  a plain StandstillLaunchDebounce put in its place simply ignores them."""

  def __init__(self, kill_file: str | None = ROLLIN_KILL_FILE, blinker_hold: bool | None = None,
               blinker_kill_file: str | None = BLINKER_HOLD_KILL_FILE):
    super().__init__(kill_file)
    self._blinker_fixed = blinker_hold        # None = the kill file decides; True / False = fixed (tests)
    self._blinker_kill_file = blinker_kill_file
    self._blinker_on = True                   # last value read; ON until read (the safe default)
    self._blinker_age = None                  # frames since the last stat, counted only on frames where the hold acts
    self.in_blinker = False                   # carState.leftBlinker or rightBlinker (written by the planner)
    self.in_driver_go = False                 # gas / RES / SET+ with a blinker on (written by the planner)
    self.in_gas = False                       # gas with a blinker on (written by the planner)
    self.in_brake = False                     # brake with a blinker on (written by the planner)
    self.stop_held = False                    # the previous PUBLISHED frame was a stop with the car stopped (or creeping here)
    self.blinker_episode = False              # a blinker hold is in progress (a go was converted, the stop has not ended)
    self.go_consent = False                   # the driver's go-ahead: the shipped decision is published (see above)
    self.leave_frames = 0                     # frames in a row moving at >= ROLLIN_V_MPS (counted in every planner state)
    self.in_reset = False                     # the planner is resetting (long inactive)
    self.reset_from_hold = False              # ... and that reset began at a held stop: a gas press in it is the go-ahead
    self.blinker_holding = False              # this frame was converted from the shipped go to a hold (diagnostics / tests)

  def blinker_hold_enabled(self) -> bool:
    if self._blinker_fixed is not None:
      return bool(self._blinker_fixed)
    if self._blinker_age is None or self._blinker_age >= BLINKER_HOLD_CHECK_FRAMES:
      self._blinker_age = 0
      self._blinker_on = not blinker_hold_killed(self._blinker_kill_file)
    self._blinker_age += 1
    return self._blinker_on

  def update(self, should_stop: bool, a_target: float, standstill: bool, active: bool,
             v_ego: float | None = None, plan_travel: float | None = None,
             blinker: bool | None = None, driver_go: bool | None = None,
             gas: bool | None = None, brake: bool | None = None) -> tuple[bool, float]:
    # the shipped class, unchanged, on the same inputs: its state and its decision are exactly the shipped ones
    out_stop, out_a = super().update(should_stop, a_target, standstill, active, v_ego, plan_travel)
    self.blinker_holding = False
    was_episode = self.blinker_episode
    blinker = self.in_blinker if blinker is None else bool(blinker)
    driver_go = self.in_driver_go if driver_go is None else bool(driver_go)
    gas = self.in_gas if gas is None else bool(gas)
    brake = self.in_brake if brake is None else bool(brake)
    # the driver's go-ahead. It only ever lets the shipped decision through (it never adds a go), so none of this
    # bookkeeping can break the superset property. It is kept through the reset its own gas press causes (sign-off 8 SF2).
    moving = bool(not standstill and v_ego is not None and v_ego >= ROLLIN_V_MPS)
    at_stop = bool(standstill) or (v_ego is not None and v_ego < ROLLIN_V_MPS)
    self.leave_frames = self.leave_frames + 1 if moving else 0
    if not active:
      if not self.in_reset:
        self.in_reset = True
        self.reset_from_hold = bool(self.stop_held or self.blinker_episode or self.go_consent)
      if blinker and gas and at_stop and self.reset_from_hold:
        self.go_consent = True
    else:
      self.in_reset = self.reset_from_hold = False
      if blinker and driver_go and self.stop_held:
        self.go_consent = True
    if brake:
      self.go_consent = False
    if not blinker or self.leave_frames >= CONSENT_LEAVE_FRAMES:
      self.go_consent = self.reset_from_hold = False
    if not active:
      self.stop_held = self.blinker_episode = False
      self._blinker_age = None
      return out_stop, out_a
    creep = bool(was_episode and not standstill and v_ego is not None and v_ego < ROLLIN_V_MPS)
    stopped = bool(standstill) or creep
    if blinker and not out_stop and self.stop_held and stopped and not self.go_consent and self.blinker_hold_enabled():
      out_stop, out_a = True, min(a_target, 0.)
      self.blinker_holding = True
      if not was_episode:
        _log_event("blinker_hold_arm", go_frames=int(self.go_frames),
                   v_ego=float(v_ego) if v_ego is not None else None)
    # bookkeeping on what is PUBLISHED (never fed back into the shipped class)
    self.stop_held = bool(out_stop and stopped)
    self.blinker_episode = bool(self.blinker_holding or (was_episode and blinker and self.stop_held))
    if not self.stop_held or (was_episode and not self.blinker_episode):
      self._blinker_age = None   # every new held stop / episode stats the kill file on its first acting frame (N1)
    return out_stop, out_a

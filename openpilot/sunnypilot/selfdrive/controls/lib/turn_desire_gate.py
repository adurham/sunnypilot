"""
Turn assist, done right (lane TA, 2026-12-05; replaces the lane V2 suppress-only gate). Pure Python, stdlib only, so the
offline model replay runs this exact file.

Why. The small model takes the turn desire as a one-frame rising-edge pulse (modeld: desire - prev_desire > .99), keeps it in
its newest policy window for exactly 100 model frames (5.00 s) and in its desire queue for 132 frames (6.6 s); when it leaves
the window the turn unwinds (F-VIDEO-REPLAY-2026-12-04, mark #2). A turn pulse fed at standstill, or while the model plans a
stop, makes it "go" (7 of 7 replays, mark #3). The blinker goes on a median 14.7 s before a turn from a stop, so the one B5
pulse (sent when the blinker goes on) has aged out by the time the car turns.

What, per B5 turn episode (a run of one non-none Lane Turn Desire direction; B5 sends ONE pulse on its first frame):
  * OPEN when: not standstill, vEgo >= 1.0 m/s, and the latest model plan's forward speed is >= 1.0 m/s at 3.9 s AND at every
    point of its 10-s horizon (the stricter rule: no stop anywhere in the plan; F-TURNASSIST-2026-12-05 §2).
  * STABLE OPEN: open on each of the last OPEN_CONFIRM_FRAMES model frames (0.5 s), tracked on every frame while the feature
    is on. The plan flickers frame to frame on an approach (c9 571.31-571.51: min plan 1.62, 1.24, 0.94, 0.89, 1.25), so a
    single open frame is not enough.
  * onset, stable open: the desire reaches the model on B5's frame: the B5 pulse, unchanged.
  * onset, not stable open: the desire is DEFERRED (latched; the model gets none for now).
  * RE-ARM (once per blinker episode): a desire that has reached the model is re-armed (DEFERRED again) when the car comes to a
    standstill during the episode AND that stop begins less than REARM_WINDOW_FRAMES (30 s) after the pulse: the turn from a
    stop (a pulse while approaching, then a stop for a crosswalk or traffic, then the turn). A stop that begins later does not
    re-arm, so a forgotten blinker cannot send a second turn pulse at a launch minutes later (sign-off 10 SF2, probe P1). The
    model input is zero after a pulse frame either way, so the re-arm changes nothing at the stop; it only allows one later
    pulse at the launch.
  * a DEFERRED desire reaches the model ONCE, on the first frame that is stably open (the car is under way: after the launch
    guard released on gas, or after a slowdown the model no longer plans to stop) and the previous turn pulse is at least
    ISOLATION_FRAMES old (it has left the model's 132-frame desire queue, so the model never holds two turn pulses: one
    in-distribution pulse, a fresh 5 s). It then stays on for the rest of the episode, so no further rising edge.
  * a DEFERRED desire is dropped when the episode ends (blinker off, >= LaneTurnValue, blindspot, direction change) or after
    DEFER_TIMEOUT_FRAMES model frames of MOVING time (not standstill) since the deferral began: waiting at a red light does
    not age it, driving on does.
  So per blinker episode the model gets at most B5's onset pulses (each on B5's frame or deferred) plus ONE re-armed pulse,
  never at standstill, never while the model plans a stop, never two in its desire queue unless B5 itself sends them.
  * kill switch: the file /data/turn_gate_off, stat()ed once at each episode start (cached for the episode). Present => B5
    behaviour for that episode; absent or any error => gate ON.
Only the model's desire input changes (and the published laneTurnDirection, which reports the turn direction the model has).

TurnAssistWarning (selfdrived side): age since the turn desire reached the model (the published laneTurnDirection onset);
from WARN_AGE_FRAMES (4.0 s, 1 s before the 5-s age-out) with the blinker still on and the wheel still turned toward the turn
by >= WARN_ANGLE_DEG, it latches a warning ("Turn assist ending: steer") until WARN_END_FRAMES or the episode/blinker ends.
It never touches the model. The age is wall-clock (the message's logMonoTime) in 50-ms units, on purpose (sign-off 10 N6):
when modeld drops runs, the desire queue advances per run, so the pulse stays in the model's window longer than 5 s of
wall-clock and a wall-clock age fires early (the safe side); a count of received messages would lag whenever selfdrived
stalls and fire late.
"""
import os

V_EGO_MIN = 1.0       # m/s
PLAN_V_MIN = 1.0      # m/s: the latest plan's forward speed at T_IDXS[PLAN_IDX] and its minimum over the whole horizon
PLAN_IDX = 20         # T_IDXS[20] = 10 * (20 / 32) ** 2 = 3.906 s
OPEN_CONFIRM_FRAMES = 10     # 0.5 s of model frames (20 Hz): the open condition must hold this long (onset and deferred)
ISOLATION_FRAMES = 132       # the model's desire queue length: a deferred pulse never shares the queue with an older one
DEFER_TIMEOUT_FRAMES = 500   # 25 s of MOVING time (standstill frames do not count) after the deferral began
REARM_WINDOW_FRAMES = 600    # 30 s: a re-arm needs the stop to begin less than 30 s after the pulse (sign-off 10 SF2)
KILL_FILE = "/data/turn_gate_off"

WARN_AGE_FRAMES = 80    # 4.0 s after the turn desire reached the model (it leaves the model's window at 100)
WARN_END_FRAMES = 160   # the warning shows until 8.0 s (or the episode / blinker ends)
WARN_ANGLE_DEG = 20.0   # "still turning": steering wheel angle toward the turn side (left positive)
MODEL_DT_NS = 50_000_000

IDLE, PASSED, DEFERRED, DROPPED, BYPASS = range(5)


def plan_speeds(model_output, velocity_start: int):
  """(plan v at 3.9 s, min plan v over the horizon) from a parsed model output dict; None if unavailable (gate closed)."""
  try:
    vx = [float(row[velocity_start]) for row in model_output['plan'][0]]
    v_near = vx[PLAN_IDX]
  except (KeyError, IndexError, TypeError, ValueError):
    return None
  if any(x != x for x in vx):  # a NaN anywhere (Python's min() would skip it)
    return None
  return v_near, min(vx)


def gate_open(standstill: bool, v_ego: float, plan_v) -> bool:
  """plan_v: (plan v at 3.9 s, min plan v over the horizon) or None."""
  if standstill or not v_ego >= V_EGO_MIN or plan_v is None:
    return False
  v_near, v_min = plan_v
  return v_near >= PLAN_V_MIN and v_min >= PLAN_V_MIN


def turn_gate_killed(path: str = KILL_FILE) -> bool:
  """True only if the kill file can be stat()ed; a missing file or any error keeps the gate ON."""
  try:
    os.stat(path)
    return True
  except Exception:
    return False


class TurnDesireGate:
  def __init__(self, none_direction=0, killed_fn=turn_gate_killed):
    self.none_direction = none_direction
    self.killed_fn = killed_fn
    self.prev_direction = none_direction
    self.prev_out = none_direction
    self.state = IDLE
    self.rearm_left = True       # one re-armed pulse per blinker episode (reset when the blinker is off)
    self.deferred_frames = 0     # moving frames since the current deferral began
    self.open_frames = 0         # consecutive frames the open condition has held (every frame)
    self.since_pulse = ISOLATION_FRAMES  # frames since a turn pulse last reached the model
    self.passed_frames = 0       # frames since this episode's desire reached the model (saturates at the re-arm window)

  def reset(self):
    """The feature is off: forget everything (the next enabled frame starts with no open history, i.e. closed)."""
    self.__init__(self.none_direction, self.killed_fn)

  def update(self, turn_direction, standstill: bool, v_ego: float, plan_v, blinker: bool = True):
    """Call once per model frame with the ungated Lane Turn Desire direction (get_turn_direction()) and whether a turn
    blinker is on. Returns the direction the model may have this frame (turn_direction or none)."""
    self.open_frames = self.open_frames + 1 if gate_open(standstill, v_ego, plan_v) else 0
    stable_open = self.open_frames >= OPEN_CONFIRM_FRAMES
    if not blinker:
      self.rearm_left = True
    if turn_direction == self.none_direction:
      self.state = IDLE
    elif turn_direction != self.prev_direction:  # a B5 episode starts: B5 sends its pulse on this frame
      self.deferred_frames = 0
      if self.killed_fn():
        self.state = BYPASS
      elif stable_open:
        self.state, self.passed_frames = PASSED, 0
      else:
        self.state = DEFERRED
    elif self.state == PASSED:
      if self.passed_frames < REARM_WINDOW_FRAMES:
        self.passed_frames += 1
      # a turn from a stop: re-arm once, fire at the launch; only if the stop begins within the window after the pulse
      if standstill and self.rearm_left and self.passed_frames < REARM_WINDOW_FRAMES:
        self.state, self.rearm_left = DEFERRED, False
        self.deferred_frames = 0
    elif self.state == DEFERRED:
      if not standstill:
        self.deferred_frames += 1
      if self.deferred_frames > DEFER_TIMEOUT_FRAMES:
        self.state = DROPPED
      elif stable_open and self.since_pulse >= ISOLATION_FRAMES:
        self.state, self.passed_frames = PASSED, 0  # the one deferred pulse
    self.prev_direction = turn_direction
    out = turn_direction if self.state in (PASSED, BYPASS) else self.none_direction
    if out != self.none_direction and out != self.prev_out:
      self.since_pulse = 0
    elif self.since_pulse < ISOLATION_FRAMES:
      self.since_pulse += 1
    self.prev_out = out
    return out


class TurnAssistWarning:
  def __init__(self, none_direction=0, left_direction=1):
    self.none_direction = none_direction
    self.left_direction = left_direction
    self.direction = none_direction
    self.onset_ns = 0
    self.fired = False
    self.active = False
    self.age = 0

  def update(self, turn_direction, mono_ns: int, steering_angle_deg: float, left_blinker: bool, right_blinker: bool) -> bool:
    """turn_direction: the published laneTurnDirection (the direction the model has); mono_ns: its logMonoTime."""
    if turn_direction == self.none_direction:
      self.direction, self.fired, self.active, self.age = self.none_direction, False, False, 0
      return False
    if turn_direction != self.direction:
      self.direction, self.onset_ns, self.fired = turn_direction, mono_ns, False
    self.age = int(round((mono_ns - self.onset_ns) / MODEL_DT_NS))
    left = turn_direction == self.left_direction
    blinker = left_blinker if left else right_blinker
    toward = steering_angle_deg if left else -steering_angle_deg
    if not self.fired and WARN_AGE_FRAMES <= self.age < WARN_END_FRAMES and blinker and toward >= WARN_ANGLE_DEG:
      self.fired = True
    self.active = self.fired and self.age < WARN_END_FRAMES and blinker
    return self.active

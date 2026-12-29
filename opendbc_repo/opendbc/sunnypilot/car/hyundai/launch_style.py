"""
Fork: the CAR side of a launch, by LongitudinalPersonality (0100; FORK.md rows 44, 65, 158, 173, 203, 225).

Upstream's personality setting is the only setting (CarControlSP.personality carries it; on this car the drive mode picks it).
LAUNCH_BY_PERSONALITY below has one row per personality: how fast the pedal opens (0039), how fast the FCA11 hold lets go (0058) and
the pedal ceiling inside the planner's launch latch (0076), which also arms the rise-lag bypass (0075). The switch files
/data/launch_style_on and /data/launch_lag_bypass_on and 0058's code switch are retired: nothing looks for them.

The launch latch (lane launch-style, 2026-12-21)
------------------------------------------------
The planner (openpilot/sunnypilot/fork/launch_style.py) floors the e2e ask on a qualifying no-lead launch from a held stop.
Today's pedal launch ceiling (gas_interceptor LOW_SPEED_MAX_GAS_V, standard 0.12 -> 0.20 over 0-5 m/s) sits 100-160 raw
counts below the owner's own pedal at every speed 0-5 m/s (F-LAUNCH-STYLE-2026-12-21.md §2), so even a perfect ask cannot
reproduce his launch. Inside the latch the STANDARD-tier ceiling becomes max(shipped, his pedal envelope):
    interp(v, [0, 0.5, 1.5, 3, 6, 8], [0.15, 0.20, 0.22, 0.23, 0.23, shipped(8 m/s)])
never above MAX_INTERCEPTOR_GAS (0.35; the panda's raw ceiling is unchanged). (0059's own opening: retired, 0078.)

Latch ownership (planner and car layer are separate processes)
-------------------------------------------------------------
* Both sides read the same personality, so they cannot disagree about whether this launch is one (they could while each sampled
  a file of its own, review S2). Without a ceiling in its row the class returns weight 0 and the pedal law is the deployed one
  byte for byte.
* The planner's latch reaches the car layer as carControlSP.launchStyle (relayed by controlsd only while
  longitudinalPlanSP is alive and valid). The car latch ARMS only on a RISING edge of that flag, with long control active,
  a personality that has a ceiling, NORMAL drive mode, vEgo <= CAR_ARM_V_MAX, no pedal, ESC (TCS11 ABS_ACT) not active and both
  wheel-speed extremes available. It ENDS on the flag dropping, its OWN hard timeout (CAR_TIMEOUT_S after its own arm,
  counted in its own 100 Hz frames, whatever the flag says), vEgo >= CAR_V_END, a tier / mode change, long control off, a
  driver pedal, ESC active, or wheel slip. A stuck-True flag therefore cannot hold the ceiling up for more than
  CAR_TIMEOUT_S, and cannot re-arm without first going False.
* Ceiling weight w: 1 while latched. After a SOFT end (the flag dropping at/after CAR_FLAG_HARD_S, timeout, v end, mode
  change) it BLENDS down to 0 over CAR_BLEND_S (a 4 s exit at ~4 m/s would otherwise step the ceiling 0.23 -> 0.184, ~90
  raw, in one frame). After a HARD end it is 0 at once: the pedal falls to the shipped ceiling on that frame (falls are
  never delayed by the pedal limiter). HARD = long off, driver pedal, ESC active, wheel slip, a missing wheel speed, and
  the flag dropping while the car latch is YOUNGER than CAR_FLAG_HARD_S ("flag_abort", review S1). The relay is one Bool,
  so the car cannot tell a planner ABORT from the scheduled end by the flag alone; but the planner's scheduled end cannot
  drop the flag before 4.0 s after its arm (it enters its tail at tau >= 4.0 and the flag falls one planner frame later at
  the earliest), so an earlier drop is an abort (or a dead / stale planner) and takes the raise away on the same frame. The
  one early non-abort drop is the planner's v >= 8 m/s tail, where the raise is exactly 0 anyway (style_ceiling).
Traction: carState.wheelSpeeds is not populated on this car, so the planner cannot see slip; this side reads the four
WHL_SPD11 wheels (CS.fca11_wheel_min_kph / _max_kph) and ends the latch HARD when max - min > CAR_SLIP_MPS (dry manual
launches never exceeded 0.742 m/s front-minus-rear over 38 launches; launch-style-build/analysis/GATES-AND-CENSUS.md G6).
"""
from typing import NamedTuple

from opendbc.car import DT_CTRL

# cereal log.LongitudinalPersonality, raw
PERSONALITY_AGGRESSIVE = 0
PERSONALITY_STANDARD = 1
PERSONALITY_RELAXED = 2
DRIVE_MODE_NORMAL = 1

LAUNCH_RAMP_RATE_UP = 0.6                            # pedal fraction per second; 0 -> the 0.12 rest ceiling in 0.2 s (0039)
STYLE_CEIL_BP = [0., 0.5, 1.5, 3., 6., 8.]          # vEgo, m/s
STYLE_CEIL_V = [0.15, 0.20, 0.22, 0.23, 0.23]        # pedal fraction; the 8 m/s node is the shipped ceiling there


class Launch(NamedTuple):
  ramp_rate: float               # pedal fraction per second below gas_interceptor.LAUNCH_RAMP_V_MAX while pulling away
  fast_release: bool             # a standstill hold comes off at the panda's 4 LSB per sent frame on a positive ask (fca11_long)
  ceiling: list[float] | None    # pedal ceiling over STYLE_CEIL_BP while the launch latch holds; None = this personality never latches


LAUNCH_BY_PERSONALITY = {
  PERSONALITY_AGGRESSIVE: Launch(LAUNCH_RAMP_RATE_UP, True, None),
  PERSONALITY_STANDARD: Launch(LAUNCH_RAMP_RATE_UP, True, STYLE_CEIL_V),   # the owner's take-off
  PERSONALITY_RELAXED: Launch(LAUNCH_RAMP_RATE_UP, True, None),
}


def get_launch(personality=PERSONALITY_STANDARD) -> Launch:
  """The launch of one LongitudinalPersonality. Unknown / missing -> standard's, but never its latch."""
  try:
    return LAUNCH_BY_PERSONALITY[int(getattr(personality, 'raw', personality))]
  except (KeyError, TypeError, ValueError):
    return LAUNCH_BY_PERSONALITY[PERSONALITY_STANDARD]._replace(ceiling=None)


CAR_ARM_V_MAX = 0.5      # m/s: the planner arms at a standstill; the relayed flag arrives within a few car frames
CAR_TIMEOUT_S = 5.0      # s: the car latch's own hard limit (planner: 4.0 s schedule + <= ~1.3 s fade)
CAR_BLEND_S = 1.0        # s: soft-end blend of the ceiling weight 1 -> 0
CAR_FLAG_HARD_S = 3.9    # s: a flag drop on a car latch younger than this is a planner abort -> HARD (review S1). The
#                          planner's scheduled end cannot drop the flag before 4.0 s (+ one planner frame); 0.1 s margin
#                          for the relay's arm-vs-end jitter, so the scheduled end keeps the consult's timeout blend.
CAR_V_END = 8.0          # m/s: the raised ceiling equals the shipped one from here anyway
CAR_SLIP_MPS = 1.5       # m/s: max - min of the four wheel speeds
CAR_EXIT_REASONS = ("none", "flag_off", "timeout", "v_end", "mode", "long_off", "gas", "brake", "slip", "no_wheels",
                    "flag_abort", "esp")
_HARD = {"long_off", "gas", "brake", "slip", "no_wheels", "flag_abort", "esp"}


def style_ceiling(v_ego: float, shipped: float, launch_ceiling: list[float], shipped_at_v_end: float, w: float, cap: float) -> float:
  """The launch ceiling at weight w in [0, 1]: shipped + w * max(0, envelope(v) - shipped), never above cap."""
  v = float(v_ego)
  xs = STYLE_CEIL_BP
  ys = launch_ceiling + [shipped_at_v_end]
  if v <= xs[0]:
    env = ys[0]
  elif v >= xs[-1]:
    env = ys[-1]
  else:
    env = ys[-1]
    for i in range(1, len(xs)):
      if v <= xs[i]:
        f = (v - xs[i - 1]) / (xs[i] - xs[i - 1])
        env = ys[i - 1] + f * (ys[i] - ys[i - 1])
        break
  return min(cap, shipped + w * max(0., env - shipped))


class LaunchStyleCar:
  """Owned by GasInterceptorCarController. update() once per controller frame; returns the ceiling weight w. ``on`` goes False only
  when a step raised (the controller then keeps the shipped ceiling); a replay or test can build it off."""

  def __init__(self, on: bool = True):
    self.on = on
    self.latch = False
    self.w = 0.
    self.frames = 0
    self.flag_prev = True       # a flag already True when the controller starts is not a rising edge
    self.exit_reason = "none"
    self.arms = 0
    self.events: list[tuple] = []   # (frame, what, reason, v) for the controller's event log; drained by the caller

  def _event(self, ev: tuple) -> None:
    self.events.append(ev)
    del self.events[:-16]       # bounded even if nobody drains it

  def update(self, frame: int, flag: bool, active: bool, personality: int, drive_mode: int, v_ego: float,
             gas: bool, brake: bool, wheel_min_kph, wheel_max_kph, esp: bool = False) -> float:
    """esp: CS.out.espActive (TCS11 ABS_ACT). The controller always passes it (test_on_esp_active_ends_the_latch_hard pins
    that through the real create_gas_command); the default only keeps older offline callers working."""
    if not self.on:
      return 0.
    flag = bool(flag)
    esp = bool(esp)
    rising = flag and not self.flag_prev
    self.flag_prev = flag
    try:
      slip = (float(wheel_max_kph) - float(wheel_min_kph)) / 3.6
      wheels_ok = slip == slip   # not NaN
    except (TypeError, ValueError):
      slip, wheels_ok = 0., False
    if self.latch:
      self.frames += 1
      end = None
      if not active:
        end = "long_off"
      elif gas:
        end = "gas"
      elif brake:
        end = "brake"
      elif not wheels_ok:
        end = "no_wheels"
      elif slip > CAR_SLIP_MPS:
        end = "slip"
      elif esp:
        end = "esp"
      elif not flag:
        end = "flag_abort" if self.frames * DT_CTRL < CAR_FLAG_HARD_S - 1e-9 else "flag_off"
      elif self.frames * DT_CTRL >= CAR_TIMEOUT_S - 1e-9:
        end = "timeout"
      elif get_launch(personality).ceiling is None or int(drive_mode or 0) != DRIVE_MODE_NORMAL:
        end = "mode"
      elif v_ego >= CAR_V_END:
        end = "v_end"
      if end is not None:
        self.latch = False
        self.exit_reason = end
        if end in _HARD:
          self.w = 0.
        self._event((frame, "end", end, float(v_ego)))
    elif (rising and active and get_launch(personality).ceiling is not None and int(drive_mode or 0) == DRIVE_MODE_NORMAL
          and v_ego <= CAR_ARM_V_MAX and not gas and not brake and not esp and wheels_ok and slip <= CAR_SLIP_MPS):
      self.latch = True
      self.frames = 0
      self.arms += 1
      self.exit_reason = "none"
      self._event((frame, "arm", None, float(v_ego)))
    if self.latch:
      self.w = 1.
    elif self.w > 0.:
      self.w = max(0., self.w - DT_CTRL / CAR_BLEND_S)
    return self.w

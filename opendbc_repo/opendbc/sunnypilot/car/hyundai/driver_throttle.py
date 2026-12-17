"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Fork (opendbc 0074, FORK row 202): the DRIVER's light throttle owns the FCA11 brake (finding F3, ROOTCAUSE-2026-12-12).

THE DEFECT. `gasPressed` on this car is the comma pedal's driver ADC above 420 counts (carstate_ext.py and the panda's
hyundai.h, pinned equal). The ECU's own accelerator-active flag, EMS16 CF_Ems_AclAct, is already set at ADC 400-419
(28 % of frames at 400-409, 83 % at 410-419; 23 routes, 15.7 h) and the throttle is open there (TPS ~2 %). Between the
two lines the FCA11 law kept braking and could even START a brake: route 1dc 4:59.55, level 0 -> 7 in 0.35 s at
0.66 m/s with AclAct 1 and TPS 1.9 %. The owner's rule is that brake and throttle are never on together; this was the
driver's throttle, below our line.

THE FIX, car layer only (no panda / safety change, no Params key). v2 (REVIEW-f3-driver-throttle.md D1 / D2): the
FCA11 law keeps a brake from STARTING under the ECU's own flag - for at most 0.3 s of brake demand per foot press (the
0.5 s hold-off after the flag clears included), never cutting an episode already open, never below 0.3 m/s, never while
a stop is needed (latched for that brake episode) - ONLY while every one of these holds:
  * the flag is TRUSTED this tick (Ems16AclAct): every EMS16 frame of the tick passed the panda's own checksum and
    alive-counter rules (hyundai.h hyundai_compute_checksum / hyundai_get_counter, address 0x260) and carried a defined
    value, and the newest one reads exactly 1. A tick without a frame, a bad checksum, a counter break or a value 2/3
    reads as NOT pressed - today's behaviour, the brake keeps working;
  * v2 (review D4): the DRIVER's own pedal sensor agrees - the interceptor ADC (the reading gasPressed compares to 420)
    is at or above 395 - and flag AND reading have held for 3 consecutive frames (isolated 1-2 frame flag blips, 280 of
    them below ADC 395 in 23.7 h of corpus, never count);
  * OUR pedal command has been ENABLE=0 for >= 0.2 s. The pedal drives the ECU with max(driver, our command), so while
    we throttle the flag is ours; the car layer knows every pedal frame it sent (note_pedal). An instance that never
    saw a pedal frame never acts;
  * no stop is NEEDED (owner: fail toward braking when a stop is genuinely needed): a planner ask <= -1.2 m/s^2
    (FCA11_ONSET_BYPASS_ACCEL, the law's own "genuine hard demand"), a lead closing with a TTC <= 4.0 s, or v2 (review
    B2) a stopped or slower lead that needs >= 0.5 m/s^2 to stop 4 m short of it (inside 4 m any closing lead) keeps
    today's braking - latched for the whole brake episode it starts (v2, review D2: no chatter at the boundary), and
    the flag's hold-off does not apply then either;
  * the car moves (>= 0.3 m/s; v2: a hold is never released, nor a new one withheld, by a light foot) with no CarState
    standstill and no stop-hold layer engaged / latched (review A1; the hold layers never read the gate), the law has
    no episode open (v2: braking in progress is never cut), and the press has grace left (v2: <= 0.3 s of brake
    demand per press, counted in demand frames - the approach total and the wall time are not capped);
  * the mode switch allows it (below).
gasPressed itself, openpilot's override line, the panda's 420 line and every other fca11_ok rule are untouched. The
panda needs nothing: withholding a brake frame is always legal.

THE PANDA'S 100 ms RULE, the right way round (review D3): hyundai.h (HYUNDAI_FCA11_LONG_BRAKE_THROTTLE_EXCL_US,
hyundai.h:1408-1417) refuses OUR non-zero GAS_COMMAND within 100 ms AFTER an actuating 0x38D. It never refuses a brake
frame because of our throttle: the 0x38D accept rule (hyundai.h:1185-1284) has no term on our gas at all. So every brake
frame this gate withholds is one the panda would have ACCEPTED - nothing it withholds was "refused anyway".

THE SWITCH: the FILE /data/fca11_driver_throttle, read ONCE when the controller is built (a card start; a Params key
would change libparams_c.so, which must stay byte-identical). No file: OFF (the default - today's law; review: no mode
is switched on before its closed-loop bar is met). "1" or "broad": every speed. "2" or "narrow": only below 2.0 m/s.
"0", "off", an empty file (`touch`), any other content, an over-long or unreadable file: OFF - today's law byte for
byte.
"""
import math
import os

from opendbc.can import CANPacker
from opendbc.car.carlog import carlog

# ---- the switch ----
FCA11_DT_MODE_FILE = "/data/fca11_driver_throttle"
FCA11_DT_OFF = 0
FCA11_DT_BROAD = 1
FCA11_DT_NARROW = 2
FCA11_DT_MODE_DEFAULT = FCA11_DT_OFF            # no file: OFF = today's law (review: default OFF until the bar is met)
FCA11_DT_MODE_NAMES = {FCA11_DT_OFF: "off", FCA11_DT_BROAD: "broad", FCA11_DT_NARROW: "narrow"}
_FCA11_DT_WORDS = {"0": FCA11_DT_OFF, "off": FCA11_DT_OFF, "1": FCA11_DT_BROAD, "broad": FCA11_DT_BROAD,
                   "2": FCA11_DT_NARROW, "narrow": FCA11_DT_NARROW}
FCA11_DT_MODE_MAX_BYTES = 16                    # more than this is not a mode word: OFF

# ---- the gate ----
FCA11_DT_NARROW_V = 2.0          # m/s: the narrow variant acts only below this (the root-cause replay's V3)
FCA11_DT_MOVING_V = 0.3          # m/s: v2 - below this the gate never acts (no hold released, none withheld)
FCA11_DT_HARD_ASK = -1.2         # m/s^2: planner ask at/below this while moving = a hard request (= FCA11_ONSET_BYPASS_ACCEL)
FCA11_DT_HARD_TTC_S = 4.0        # s: a lead closing with a time-to-collision at/below this while moving = a hard request
FCA11_DT_CLOSING_MPS = 0.05      # m/s: a lead is closing when vRel is below minus this
FCA11_DT_PEDAL_OFF_FRAMES = 20   # 100 Hz controller frames our pedal must have been ENABLE=0 (0.2 s)
FCA11_DT_PEDAL_ENABLE = 0.001    # create_gas_interceptor_command sets ENABLE for gas_amount above this
FCA11_DT_HOLDOFF_FRAMES = 50     # 0.5 s after the flag clears (= fca11_long.GAS_HOLDOFF_FRAMES, pinned by a test)
# v2 (review D4): the flag is plausible only with the DRIVER's own pedal reading behind it, and only once it persists.
# 23.7 h of corpus had 280 trusted flag frames with the driver's interceptor ADC below 395 (78 < 380, 86 at 380-390,
# 116 at 390-395), in 269 runs of at most 2 frames, none within 0.85 s of our own pedal: blips. Each one closed an open
# brake episode for at least the 0.5 s hold-off.
FCA11_DT_ADC_MIN = 395           # driver ADC counts (the same reading gasPressed compares to 420): the flag counts at/above
FCA11_DT_PERSIST_FRAMES = 3      # consecutive 100 Hz frames of (trusted flag AND ADC >= 395) before the foot counts
# v2 (review D1 / D2 / B1 / B2): fail toward braking when a stop is needed.
# GRACE: brake-demand frames one foot press may withhold (0.3 s, the hold-off included); then the brake wins under the
# foot. Below the law's own 0.5 s gas hold-off; the review's bar is first-brake lateness p95 <= 0.5 s with a foot
# resting through a real stop.
FCA11_DT_GRACE_FRAMES = 30
FCA11_DT_STOP_GAP_M = 4.0        # m: the gap a stop defends (= fca11_long.FCA11_AEB_GAP_M, pinned by a test)
FCA11_DT_STOP_DECEL = 0.5        # m/s^2: a stopped/slower lead needing this to stop STOP_GAP short of it = needed (B2)
# 0.1 s after OUR last ENABLE frame: the length of the panda's 100 ms exclusion, which refuses OUR throttle after a brake
# frame - never a brake frame after our throttle (review D3)
FCA11_DT_EXCL_FRAMES = 10
FCA11_DT_LOG_MAX = 30            # carlog lines per controller (the build line is extra)
FCA11_DT_CUE_FRAMES = 50         # v2 (D5): the driver cue stays up 0.5 s after the last withheld frame
# review A1 (REVIEW-f3v2-2026-12-16 item 7): the law's stop-hold flags under which the gate never acts - the 0056 clamp
# and the 0057 strong hold ENGAGED, the 0070 floor engaged, LATCHED or walking down (Fca11LongBrake attributes)
FCA11_DT_HOLD_FLAGS = ("_ss_engaged", "_sh_engaged", "_eh_engaged", "_eh_latched", "_eh_decay")

# ---- EMS16 (hyundai_kia_generic BO_ 608, Intel): the production decode, re-checked the panda's way ----
EMS16_MSG = "EMS16"
EMS16_ACL = "CF_Ems_AclAct"      # 62|2
EMS16_COUNTER = "AliveCounter"   # 60|2
EMS16_CHECKSUM = "Checksum"      # 56|4


def fca11_dt_read_mode(path: str | None = None) -> int:
  """The switch FILE, read once per controller build. Absent -> FCA11_DT_MODE_DEFAULT; a known word -> its mode;
  anything else (empty, unknown, too long, not ASCII, unreadable, not stat-able) -> OFF. Never raises. The path is
  looked up at call time, so a test can point FCA11_DT_MODE_FILE at a temp file."""
  path = FCA11_DT_MODE_FILE if path is None else path
  try:
    os.stat(path)
  except FileNotFoundError:
    return FCA11_DT_MODE_DEFAULT
  except Exception:  # a path that cannot even be stat'ed is not "absent": fail to today's law
    return FCA11_DT_OFF
  try:
    with open(path, "rb") as fh:
      raw = fh.read(FCA11_DT_MODE_MAX_BYTES + 1)
    if len(raw) > FCA11_DT_MODE_MAX_BYTES:
      return FCA11_DT_OFF
    return _FCA11_DT_WORDS.get(raw.decode("ascii").strip().lower(), FCA11_DT_OFF)
  except Exception:  # unreadable / not ASCII: today's law
    return FCA11_DT_OFF


def ems16_checksum(dat: bytes) -> int:
  """The panda's EMS16 checksum (safety/modes/hyundai.h hyundai_compute_checksum, address 0x260): the sum of the
  nibbles of all 8 bytes with byte 7's checksum nibble masked off, then (16 - sum % 16) % 16."""
  s = 0
  for i in range(8):
    b = dat[i] & 0xF0 if i == 7 else dat[i]
    s += (b & 0x0F) + (b >> 4)
  return (16 - (s % 16)) % 16


class Ems16AclAct:
  """CarState side: this tick's TRUSTED verdict on EMS16 CF_Ems_AclAct.

  Reads the parser's own decode of every EMS16 frame of the tick (`vl_all`), rebuilds each frame's 8 bytes from its
  decoded signals with the production packer (every one of the 64 bits is a DBC signal, and the factors are exact binary
  fractions, so decode -> pack is the identity; a test pins it on real frames), and applies the panda's rules: the
  nibble checksum, the 2-bit alive counter advancing by exactly 1 from the previous frame (the very first frame cannot
  be checked and is not trusted), and a defined flag value (0 or 1). The hyundai_kia_generic parser checks neither
  checksum nor counter, so without this a corrupted frame would be taken as a pedal.

  `active` is True only when the tick had at least one frame, EVERY frame passed, and the newest reads exactly 1.
  `status` names the verdict ("on", "off", "missing", "checksum", "counter", "value", "error"); never raises.
  """

  def __init__(self, dbc_name: str):
    self._packer = CANPacker(dbc_name)
    msg = self._packer.dbc.name_to_msg.get(EMS16_MSG)
    self._sig_names = frozenset(msg.sigs) if msg is not None else frozenset()
    self._counter: int | None = None
    self.active = False
    self.status = "none"
    self.frames = 0          # EMS16 frames this tick
    self.untrusted = 0       # cumulative frames that failed a rule (diagnostic)

  def update(self, cp) -> bool:
    self.active = False
    try:
      sigs = cp.vl_all.get(EMS16_MSG)
      acl = sigs.get(EMS16_ACL, []) if sigs is not None else []
      n = len(acl)
      self.frames = n
      if n == 0:
        self.status = "missing"
        return False
      if not self._sig_names or set(sigs) != self._sig_names or any(len(sigs[k]) != n for k in self._sig_names):
        self.status = "error"
        self.untrusted += n
        return False
      status = "off"
      for i in range(n):
        values = {k: float(sigs[k][i]) for k in self._sig_names}
        dat = self._packer.make_can_msg(EMS16_MSG, 0, values)[1]
        cnt = int(values[EMS16_COUNTER])
        counter_ok = self._counter is not None and cnt == ((self._counter + 1) & 0x3)
        self._counter = cnt
        if len(dat) != 8 or int(values[EMS16_CHECKSUM]) != ems16_checksum(dat):
          status = "checksum"
        elif not counter_ok:
          status = "counter"
        elif values[EMS16_ACL] not in (0.0, 1.0):
          status = "value"
        else:
          if status in ("on", "off"):
            status = "on" if values[EMS16_ACL] == 1.0 else "off"
          continue
        self.untrusted += 1
      self.status = status
      self.active = status == "on"
      return self.active
    except Exception:  # an unreadable tick is untrusted: not pressed
      self.status = "error"
      self.active = False
      return False


def fca11_dt_gate(armed: bool, path: str | None = None) -> "DriverThrottleGate":
  """Fca11LongBrake's constructor hook: reads the mode file ONCE when `armed` (the actuating law instance), logs one
  line, and returns the gate. Not armed (FCA11 braking off, a Shadow core) = OFF without touching the file."""
  if not armed:
    return DriverThrottleGate(FCA11_DT_OFF)
  mode = fca11_dt_read_mode(path)
  try:
    where = FCA11_DT_MODE_FILE if path is None else path
    carlog.info(f"fca11 0074 driver-throttle gate: mode {FCA11_DT_MODE_NAMES.get(mode, mode)} (file {where})")
  except Exception:  # a log failure never changes a frame
    pass
  return DriverThrottleGate(mode)


class DriverThrottleGate:
  """Controller side (Fca11LongBrake.dt). Three calls per controller frame, all from the existing call sites:

    note_pedal(frame, gas)        - gas_interceptor.create_gas_command, after each pedal frame it SENT (what it carried)
    step(CS, frame, ask, brake)   - Fca11LongBrake._update_law, beside the 0038 gas release tracker (before fca11_ok);
                                    `brake` is the law itself: its open episode and its own closing-lead demand
    veto(CS, frame, ask)          - Fca11LongBrake.fca11_ok, right after the gas rules: '' or the reason it refuses

  v2 (REVIEW-f3-driver-throttle.md D1 / D2; owner: never brake and throttle together, BUT fail toward braking when a
  real stop is needed). The gate may only keep a brake from STARTING under the driver's light foot, briefly, while the
  car moves and nothing says a stop is needed - everywhere else it is today's law:
    * never below FCA11_DT_MOVING_V (0.3 m/s): no hold is released and no new hold withheld by a light foot; review A1:
      never at a CarState standstill nor while a hold layer is engaged, latched or walking down (_hold_applies), and no
      hold layer (0056 / 0057 / 0070) ever reads `pressed` - they disarm on the real gasPressed only;
    * never while the law has an episode OPEN (braking, or ramping a release): braking in progress is never cut;
    * never while a stop is NEEDED (see `needed`), and that verdict is LATCHED for the brake episode it starts: it is
      released only after the law has been idle with nothing needed for FCA11_DT_HOLDOFF_FRAMES (0.5 s). A hard ask or a
      TTC jittering across its line can no longer toggle the brake (the review's 38 passive closes in 4 s);
    * at most FCA11_DT_GRACE_FRAMES (0.3 s) of brake DEMAND (the law's own fca11_cont_brake_need > 0) per foot press,
      the hold-off included: if the foot stays, braking wins and overlaps the foot (owner rule 2 over rule 1). A press
      ends once the foot has been gone for the hold-off (0.5 s); the next press gets a new grace. The car layer cannot
      tell the start of a real stop from a gap trim (the review's 165 real stops: at OFF's first final-run brake 139 of
      143 had a closing lead at TTC 7-40 s and needed p50 0.07 m/s^2 - the same as 61 of v1's 89 corpus firings), so the
      withholding is bounded in TIME instead, below the law's own 0.5 s gas hold-off.

  The hold-off is armed only when the light throttle clears while the gate was ACTING on it (it was holding the brake
  off), and any needed / latched request cancels it. A running hold-off does not run out while OUR pedal is throttling
  (it lasts until 0.1 s after our last ENABLE frame - the length of the panda's 100 ms exclusion, which refuses OUR
  throttle after a brake frame and never a brake frame after our throttle, so a brake frame there would have been
  accepted): our own launch throttle can never end an episode the driver started. OFF (mode FCA11_DT_OFF) answers ''
  on every frame and never changes a decision, so the law is today's byte for byte.

  `pressed` is THE predicate (set by step, every frame): the gate acts on the driver's light throttle this frame - the
  trusted flag backed by the driver's ADC >= 395 for 3 frames, with our pedal off, moving in the mode's range, nothing
  needed or latched, no episode open, grace left, no hold applies. fca11_ok refuses on exactly these frames
  ("driver_light_gas"). Review A1: NO hold layer reads it (0056, 0057 and the 0070 floor disarm on the real gasPressed
  only, their pre-0074 text; Fca11LongBrake._driver_gas has no hold-layer reader); `pressed` is never True at a
  CarState standstill or on an engaged / latched hold.
  `withheld` (set by veto): this frame refused a frame with a brake demand. `cue_at(frame)` (v2, D5): a withheld frame
  within the last FCA11_DT_CUE_FRAMES - the controller publishes it as CarStateSP.fca11DriverThrottle, which raises the
  existing fca11CameraBraking event with its own text ("foot on throttle" / "openpilot braking paused"). OFF: never.
  """

  def __init__(self, mode: int):
    self.mode = mode if mode in FCA11_DT_MODE_NAMES else FCA11_DT_OFF
    self._pedal_wired = False                 # note_pedal has been called at least once
    self._pedal_on_frame: int | None = None   # last frame a pedal frame with ENABLE went out
    self._light_prev = False
    self._acting_prev = False
    self._acting = False                      # v2: this frame the gate may refuse (computed in step, used by veto)
    self._demand = False                      # v2: this frame the law's own brake need is > 0 (the grace counts these)
    self._run = 0                             # v2 (D4): consecutive frames of (trusted flag AND driver ADC >= 395)
    self._release_frame: int | None = None    # frame the light throttle last cleared while acting (the hold-off clock)
    self._latched = False                     # v2 (D2): a stop was needed - out of the way until the episode is over
    self._latch_idle = 0                      # v2: frames the law has been idle with nothing needed, while latched
    self._press = False                       # v2: a foot press is in progress (the foot, or its hold-off running)
    self._last_light: int | None = None       # v2: the last frame the foot counted (a new grace needs > 0.5 s since)
    self._grace_used = 0                      # v2: brake-demand frames refused in this press
    self._spent_logged = False
    self._veto_prev = False
    self._log_n = 0
    self.light = False                        # this frame: the driver's light throttle, trusted, our pedal off
    self.pressed = False                      # this frame: the gate ACTS on it - THE predicate
    self.withheld = False                     # this frame: a frame with a brake demand was refused (the driver cue)
    self._cue_until: int | None = None        # v2 (D5): the cue is up before this frame (last withheld + CUE)
    self.vetoes = 0                           # frames refused (diagnostic)
    self.episodes = 0                         # refusals that started on a light-throttle frame (diagnostic, logged)
    self.spent = 0                            # presses whose grace ran out with the foot still there (diagnostic)

  def note_pedal(self, frame: int, gas: float) -> None:
    """The pedal frame we just sent carried `gas` (pedal fraction). ENABLE is set above FCA11_DT_PEDAL_ENABLE; a value
    that cannot be judged (NaN) counts as ENABLE - the flag may then be ours."""
    self._pedal_wired = True
    try:
      off = float(gas) <= FCA11_DT_PEDAL_ENABLE
    except Exception:  # a value that cannot be judged counts as ENABLE
      off = False
    if not off:
      self._pedal_on_frame = int(frame)

  def pedal_off(self, frame: int) -> bool:
    return bool(self._pedal_wired and (self._pedal_on_frame is None or
                                       (frame - self._pedal_on_frame) >= FCA11_DT_PEDAL_OFF_FRAMES))

  def step(self, CS, frame: int, ask: float, brake=None) -> bool:
    """The driver's light throttle this frame, the needed latch, the press and its grace, and the hold-off clock.
    Mirrors 0038's gas tracker: runs on every enabled frame, longActive or not, before fca11_ok. `brake` is the law
    (Fca11LongBrake) or None. Never raises: anything it cannot judge reads as no light throttle and a needed stop
    (today's law)."""
    self.withheld = False
    try:
      self._run = self._run + 1 if self._foot_plausible(CS) else 0
      light = bool(self.mode != FCA11_DT_OFF and self._run >= FCA11_DT_PERSIST_FRAMES and self.pedal_off(frame))
      if light and not self._press:
        # a new press. Its grace is new only if the foot has been off for more than FCA11_DT_HOLDOFF_FRAMES: a foot
        # that flickers back sooner is the SAME press, so touching the pedal again never renews the 0.3 s
        if self._last_light is None or (frame - self._last_light) > FCA11_DT_HOLDOFF_FRAMES:
          self._grace_used, self._spent_logged = 0, False
        self._press = True
      if light:
        self._last_light = int(frame)
      accel = self._law_accel(CS, ask, brake)
      needed = self._needed_safe(CS, ask)
      open_ep = bool(brake is not None and getattr(brake, "_actuating", False))
      self._latch_step(needed, open_ep)
      demand = self._demand_of(CS, accel)
      acting = bool(self.mode != FCA11_DT_OFF and self._in_range(CS) and not self._hold_applies(CS, brake) and
                    not needed and not self._latched and not open_ep and self._grace_used < FCA11_DT_GRACE_FRAMES)
    except Exception:  # cannot judge: no light throttle, a needed stop (today's law)
      self._run = 0
      light, needed, acting, demand = False, True, False, False
      self._latched, self._latch_idle = True, 0
    if self._light_prev and not light and self._acting_prev:
      self._release_frame = int(frame)
    if (self._release_frame is not None and (frame - self._release_frame) < FCA11_DT_HOLDOFF_FRAMES and
        self._pedal_on_frame is not None and (frame - self._pedal_on_frame) < FCA11_DT_EXCL_FRAMES):
      # our own pedal is throttling inside a running hold-off (a launch the driver's light foot was part of): the
      # episode the DRIVER started does not run out under our throttle - it lasts at least until 0.1 s after our last
      # ENABLE frame (the length of the panda's own brake/throttle exclusion; the panda would ACCEPT a brake frame
      # there - its rule refuses OUR throttle after a brake frame, never the reverse - so this is a comfort rule: no
      # brake re-applied in the tail of our own throttle under the foot). Never shortened, never longer than that; our
      # pedal still never STARTS an episode (light needs it off). v2: the press's grace still bounds what it withholds.
      self._release_frame = max(int(self._release_frame),
                                int(self._pedal_on_frame) + FCA11_DT_EXCL_FRAMES - FCA11_DT_HOLDOFF_FRAMES)
    if needed or self._latched:
      self._release_frame = None
    holdoff = self._release_frame is not None and (frame - self._release_frame) < FCA11_DT_HOLDOFF_FRAMES
    if not light and not holdoff:
      self._press = False                     # the press is over once the foot is gone and no hold-off runs
    self._light_prev = light
    self._acting_prev = acting
    self._acting = acting
    self._demand = demand
    self.light = light
    self.pressed = bool(light and acting)
    return light

  @staticmethod
  def _foot_plausible(CS) -> bool:
    """v2 (review D4): this frame's ECU flag is the DRIVER's foot only if it is TRUSTED (exactly True: Ems16AclAct) AND
    the driver's own pedal sensor agrees - the interceptor ADC (CS.fca11_driver_adc, the reading gasPressed compares to
    420) at or above FCA11_DT_ADC_MIN. A missing, non-finite or unreadable reading is not a foot."""
    if getattr(CS, "fca11_acl_act", False) is not True:
      return False
    adc = getattr(CS, "fca11_driver_adc", None)
    if adc is None or isinstance(adc, bool):
      return False
    adc = float(adc)
    return bool(math.isfinite(adc) and adc >= FCA11_DT_ADC_MIN)

  @staticmethod
  def _hold_applies(CS, brake) -> bool:
    """Review A1 (REVIEW-f3v2-2026-12-16 item 7): a stop hold owns this frame, so the gate never acts - CarState reports a
    standstill (where the 0056 clamp, the 0057 strong hold and the 0070 floor check their arming, latch and engage), or
    a hold layer holds or is committed to hold (FCA11_DT_HOLD_FLAGS: engaged, latched, walking down). `pressed` is then
    never True where a hold layer may act (the review's H2), and the gate's veto never delays or retires a hold. The
    hold layers themselves never read the gate: they disarm on the real gasPressed only (their pre-0074 text)."""
    if bool(getattr(CS.out, "standstill", False)):
      return True
    return bool(brake is not None and any(bool(getattr(brake, n, False)) for n in FCA11_DT_HOLD_FLAGS))

  def _in_range(self, CS) -> bool:
    """v2: MOVING (>= FCA11_DT_MOVING_V) and in the mode's range - every speed (broad), below FCA11_DT_NARROW_V
    (narrow). Below 0.3 m/s the gate never acts: a hold is never released toward a lead by a light foot (review B2).
    Unreadable or non-finite speed: no."""
    try:
      v = float(CS.out.vEgo)
      return bool(math.isfinite(v) and v >= FCA11_DT_MOVING_V and (self.mode == FCA11_DT_BROAD or v < FCA11_DT_NARROW_V))
    except Exception:  # an unreadable speed is outside every range
      return False

  @staticmethod
  def _law_accel(CS, ask: float, brake) -> float:
    """The demand the law brakes to: the planner ask, deepened by the law's OWN closing-lead demand where that is live
    (Fca11LongBrake._closing_demand - the `accel` of _update_law)."""
    a = float(ask)
    if brake is not None and hasattr(brake, "_closing_demand"):
      a = min(a, float(brake._closing_demand(CS, a)))
    return a

  @staticmethod
  def _demand_of(CS, accel: float) -> bool:
    """The law's own definition of a brake demand: the friction brake must add something beyond engine braking
    (fca11_cont_brake_need > 0). Frames without one withhold nothing, so they never spend a press's grace."""
    from opendbc.sunnypilot.car.hyundai.fca11_long import fca11_cont_brake_need   # imported at call time: no cycle
    v = float(CS.out.vEgo)
    a = float(accel)
    if not (math.isfinite(v) and math.isfinite(a)):
      return True
    return bool(fca11_cont_brake_need(max(0.0, -a), max(0.0, v)) > 0.0)

  def _latch_step(self, needed: bool, open_ep: bool) -> None:
    """v2 (review D2 / B1): a needed stop latches the gate out for its whole brake episode; the latch clears only after
    the law has been idle (no episode open) with nothing needed for FCA11_DT_HOLDOFF_FRAMES."""
    if needed:
      self._latched, self._latch_idle = True, 0
    elif self._latched:
      if open_ep:
        self._latch_idle = 0
      else:
        self._latch_idle += 1
        if self._latch_idle >= FCA11_DT_HOLDOFF_FRAMES:
          self._latched, self._latch_idle = False, 0

  def _needed_safe(self, CS, ask: float) -> bool:
    try:
      return self.needed(CS, ask)
    except Exception:  # cannot judge: a needed stop (keep today's braking)
      return True

  def needed(self, CS, ask: float) -> bool:
    """v2 (review B2): a stop is NEEDED - the gate must not touch it. A hard request (`hard`), or a stopped or slower
    lead inside the stopping distance: closing (vRel below -FCA11_DT_CLOSING_MPS) and needing at least
    FCA11_DT_STOP_DECEL to stop FCA11_DT_STOP_GAP_M short of it (closing^2 / 2 (dRel - gap)); at or inside that gap any
    closing lead. This also covers the law's own closing-lead demand (D6.1): wherever that demand reaches -1.2 m/s^2
    the required decel here is >= 0.5 (pinned by a test over the law's own _closing_demand). Non-finite inputs: needed."""
    if self.hard(CS, ask):
      return True
    v = float(CS.out.vEgo)
    if v < FCA11_DT_MOVING_V:
      return False
    d = getattr(CS, "fca11_lead_drel_m", None)
    vr = getattr(CS, "fca11_lead_vrel_mps", None)
    if d is None or vr is None:
      return False
    d, vr = float(d), float(vr)
    if not (math.isfinite(d) and math.isfinite(vr)):
      return True
    closing = -vr
    if closing <= FCA11_DT_CLOSING_MPS:
      return False
    room = d - FCA11_DT_STOP_GAP_M
    if room <= 0.0:
      return True
    return bool(closing * closing / (2.0 * room) >= FCA11_DT_STOP_DECEL)

  def hard(self, CS, ask: float) -> bool:
    """A HARD brake request while moving: the planner ask <= -1.2 m/s^2 or a closing lead at TTC <= 4.0 s. Non-finite
    inputs read as hard."""
    v = float(CS.out.vEgo)
    a = float(ask)
    if not (math.isfinite(v) and math.isfinite(a)):
      return True
    if v < FCA11_DT_MOVING_V:
      return False
    if a <= FCA11_DT_HARD_ASK:
      return True
    d = getattr(CS, "fca11_lead_drel_m", None)
    vr = getattr(CS, "fca11_lead_vrel_mps", None)
    if d is None or vr is None:
      return False
    d, vr = float(d), float(vr)
    if not (math.isfinite(d) and math.isfinite(vr)):
      return True
    return bool(vr < -FCA11_DT_CLOSING_MPS and d / -vr <= FCA11_DT_HARD_TTC_S)

  def veto(self, CS, frame: int, ask: float) -> str:
    """'' or the fca11_ok reason: "driver_light_gas" while the light throttle is on, "driver_light_gas_holdoff" for
    FCA11_DT_HOLDOFF_FRAMES after it clears - only on frames step() found the gate ACTING (moving, in range, nothing
    needed or latched, no episode open, grace left). A refused frame with a brake demand spends one grace frame and is
    `withheld` (the driver cue). Any exception answers '' (today's law)."""
    why = ""
    try:
      if self._acting and self.mode != FCA11_DT_OFF:
        if self.light:
          why = "driver_light_gas"
        elif self._release_frame is not None and (frame - self._release_frame) < FCA11_DT_HOLDOFF_FRAMES:
          why = "driver_light_gas_holdoff"
    except Exception:  # today's law
      why = ""
    if why:
      self.vetoes += 1
      if self._demand:
        self._grace_used += 1
        self.withheld = True
        self._cue_until = int(frame) + FCA11_DT_CUE_FRAMES
        if self._grace_used >= FCA11_DT_GRACE_FRAMES and not self._spent_logged:
          self._spent_logged = True
          self.spent += 1
          self._log(CS, frame, ask, "grace used, braking resumes under the foot")
      if why == "driver_light_gas" and not self._veto_prev:
        self.episodes += 1
        self._log(CS, frame, ask, "brake withheld (driver throttle, ECU AclAct)")
    self._veto_prev = bool(why)
    return why

  def cue_at(self, frame: int) -> bool:
    """v2 (D5): the driver cue - braking was withheld (a refused frame with a brake demand) within the last
    FCA11_DT_CUE_FRAMES frames. Read-only; a frame number that cannot be judged answers False."""
    try:
      return bool(self.mode != FCA11_DT_OFF and self._cue_until is not None and
                  0 < self._cue_until - int(frame) <= FCA11_DT_CUE_FRAMES)
    except Exception:  # no cue rather than a raise in the publisher
      return False

  def _log(self, CS, frame: int, ask: float, what: str) -> None:
    """At most FCA11_DT_LOG_MAX carlog lines per controller: one per refusal that starts on a light-throttle frame, and
    one per press whose grace runs out."""
    try:
      self._log_n += 1
      if self._log_n <= FCA11_DT_LOG_MAX:
        d = getattr(CS, "fca11_lead_drel_m", None)
        vr = getattr(CS, "fca11_lead_vrel_mps", None)
        lead = "none" if d is None or vr is None else f"{float(d):.1f} m / {float(vr):+.2f} m/s"
        info = f"v {float(CS.out.vEgo):.2f} ask {float(ask):+.2f} lead {lead} mode {FCA11_DT_MODE_NAMES[self.mode]}"
        carlog.info(f"fca11 0074 driver-throttle: {what} frame {frame} {info}")
      elif self._log_n == FCA11_DT_LOG_MAX + 1:
        carlog.info("fca11 0074 driver-throttle: further lines suppressed for this controller")
    except Exception:  # a log failure never changes a frame
      pass

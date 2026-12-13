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

THE FIX, car layer only (no panda / safety change, no Params key, no schema). The FCA11 law treats the ECU's own flag
like gasPressed - no new episode, an open one closes with its passive frame, and the same 0.5 s hold-off after the flag
clears - ONLY while every one of these holds:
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
  * it is not a HARD brake request while moving (owner: fail toward braking when a stop is genuinely needed): at
    >= 0.3 m/s a planner ask <= -1.2 m/s^2 (FCA11_ONSET_BYPASS_ACCEL, the law's own "genuine hard demand"), or a lead
    closing with a TTC <= 4.0 s, keeps today's braking - and the flag's hold-off does not apply then either;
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
FCA11_DT_MOVING_V = 0.3          # m/s: "moving" for the hard-request carve-out (below it a hold is not a hard brake)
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
# 0.1 s after OUR last ENABLE frame: the length of the panda's 100 ms exclusion, which refuses OUR throttle after a brake
# frame - never a brake frame after our throttle (review D3)
FCA11_DT_EXCL_FRAMES = 10
FCA11_DT_LOG_MAX = 30            # carlog lines per controller (the build line is extra)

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

    note_pedal(frame, gas)    - gas_interceptor.create_gas_command, after each pedal frame it SENT (what it carried)
    step(CS, frame, ask)      - Fca11LongBrake.update, beside the 0038 gas release tracker (before fca11_ok)
    veto(CS, frame, ask)      - Fca11LongBrake.fca11_ok, right after the gas rules: '' or the reason it refuses

  The hold-off is armed only when the light throttle clears while the gate was ACTING on it (it was holding the brake
  off), and any hard request cancels it: the brake a hard request puts on is not a brake/gas fight to debounce, so a
  hard -> soft ask change never drops it. A running hold-off does not run out while OUR pedal is throttling (it lasts
  until 0.1 s after our last ENABLE frame - the length of the panda's 100 ms exclusion, which refuses OUR throttle
  after a brake frame and never a brake frame after our throttle, so a brake frame there would have been accepted):
  our own launch throttle can never end an episode the driver started. OFF (mode FCA11_DT_OFF) answers '' on every
  frame and never changes a decision, so the law is today's byte for byte.

  `pressed` is THE predicate (set by step, every frame): the gate acts on the driver's light throttle this frame - the
  trusted flag backed by the driver's ADC >= 395 for 3 frames, with our pedal off, the mode's range, not a hard
  request. fca11_ok refuses on exactly these frames
  ("driver_light_gas"), and every hold layer that disarms on gasPressed disarms on it too, through
  Fca11LongBrake._driver_gas: the 0056 standstill clamp, the 0057 strong hold - and the 0070 engage-hold floor on a tree
  that has it - so none of them can come back at the panda's +4 per sent frame after the hold-off while the foot is
  still there (they stay disarmed for the stop, exactly as after gasPressed).
  """

  def __init__(self, mode: int):
    self.mode = mode if mode in FCA11_DT_MODE_NAMES else FCA11_DT_OFF
    self._pedal_wired = False                 # note_pedal has been called at least once
    self._pedal_on_frame: int | None = None   # last frame a pedal frame with ENABLE went out
    self._light_prev = False
    self._acting_prev = False
    self._run = 0                             # v2 (D4): consecutive frames of (trusted flag AND driver ADC >= 395)
    self._release_frame: int | None = None    # frame the light throttle last cleared while acting (the hold-off clock)
    self._veto_prev = False
    self._log_n = 0
    self.light = False                        # this frame: the driver's light throttle, trusted, our pedal off
    self.pressed = False                      # this frame: the gate ACTS on it (light, in range, not hard) - THE predicate
    self.vetoes = 0                           # frames refused (diagnostic)
    self.episodes = 0                         # refusals that started on a light-throttle frame (diagnostic, logged)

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

  def step(self, CS, frame: int, ask: float) -> bool:
    """The driver's light throttle this frame and the hold-off clock. Mirrors 0038's gas tracker: runs on every enabled
    frame, longActive or not, before fca11_ok. Never raises: anything it cannot judge reads as no light throttle and a
    hard request (today's law)."""
    try:
      self._run = self._run + 1 if self._foot_plausible(CS) else 0
      light = bool(self.mode != FCA11_DT_OFF and self._run >= FCA11_DT_PERSIST_FRAMES and self.pedal_off(frame))
      hard = self._hard_safe(CS, ask)
      acting = bool(self.mode != FCA11_DT_OFF and self._in_range(CS) and not hard)
    except Exception:  # cannot judge: no light throttle, a hard request (today's law)
      self._run = 0
      light, hard, acting = False, True, False
    if self._light_prev and not light and self._acting_prev:
      self._release_frame = int(frame)
    if (self._release_frame is not None and (frame - self._release_frame) < FCA11_DT_HOLDOFF_FRAMES and
        self._pedal_on_frame is not None and (frame - self._pedal_on_frame) < FCA11_DT_EXCL_FRAMES):
      # our own pedal is throttling inside a running hold-off (a launch the driver's light foot was part of): the
      # episode the DRIVER started does not run out under our throttle - it lasts at least until 0.1 s after our last
      # ENABLE frame (the length of the panda's own brake/throttle exclusion; the panda would ACCEPT a brake frame
      # there - its rule refuses OUR throttle after a brake frame, never the reverse - so this is a comfort rule: no
      # brake re-applied in the tail of our own throttle under the foot). Never shortened, never longer than that; our
      # pedal still never STARTS an episode (light needs it off).
      self._release_frame = max(int(self._release_frame),
                                int(self._pedal_on_frame) + FCA11_DT_EXCL_FRAMES - FCA11_DT_HOLDOFF_FRAMES)
    if hard:
      self._release_frame = None
    self._light_prev = light
    self._acting_prev = acting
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

  def _in_range(self, CS) -> bool:
    """The mode's speed range: every speed (broad), below FCA11_DT_NARROW_V (narrow). Unreadable speed: no."""
    try:
      return bool(self.mode == FCA11_DT_BROAD or float(CS.out.vEgo) < FCA11_DT_NARROW_V)
    except Exception:  # an unreadable speed is outside the narrow range
      return False

  def _hard_safe(self, CS, ask: float) -> bool:
    try:
      return self.hard(CS, ask)
    except Exception:  # cannot judge: treat as hard (keep today's braking)
      return True

  def hard(self, CS, ask: float) -> bool:
    """A HARD brake request while moving: the gate must not touch it. Non-finite inputs read as hard."""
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
    FCA11_DT_HOLDOFF_FRAMES after it clears. Never in mode OFF, outside the narrow variant's speed range, or on a hard
    request (then neither the flag nor its hold-off counts). Any exception answers '' (today's law)."""
    why = ""
    try:
      if self.mode != FCA11_DT_OFF and self._in_range(CS) and not self._hard_safe(CS, ask):
        if self.light:
          why = "driver_light_gas"
        elif self._release_frame is not None and (frame - self._release_frame) < FCA11_DT_HOLDOFF_FRAMES:
          why = "driver_light_gas_holdoff"
    except Exception:  # today's law
      why = ""
    if why:
      self.vetoes += 1
      if why == "driver_light_gas" and not self._veto_prev:
        self.episodes += 1
        self._log(CS, frame, ask)
    self._veto_prev = bool(why)
    return why

  def _log(self, CS, frame: int, ask: float) -> None:
    """One carlog line per refusal that starts on a light-throttle frame, at most FCA11_DT_LOG_MAX per controller."""
    try:
      self._log_n += 1
      if self._log_n <= FCA11_DT_LOG_MAX:
        d = getattr(CS, "fca11_lead_drel_m", None)
        vr = getattr(CS, "fca11_lead_vrel_mps", None)
        lead = "none" if d is None or vr is None else f"{float(d):.1f} m / {float(vr):+.2f} m/s"
        what = f"v {float(CS.out.vEgo):.2f} ask {float(ask):+.2f} lead {lead} mode {FCA11_DT_MODE_NAMES[self.mode]}"
        carlog.info(f"fca11 0074 driver-throttle: brake withheld (driver throttle, ECU AclAct) frame {frame} {what}")
      elif self._log_n == FCA11_DT_LOG_MAX + 1:
        carlog.info("fca11 0074 driver-throttle: further lines suppressed for this controller")
    except Exception:  # a log failure never changes a frame
      pass

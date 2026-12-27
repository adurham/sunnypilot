"""0082: the STOP FIRM-UP (default OFF; switch FILE /data/fca11_stop_firmup, read once per controller build).

THE DEFECT ("creeps at a stop, then brakes hard"). The car comes to rest with the law's 7-step creep floor on the wire
(about 0.9 m/s^2). The ESC freezes the hold it has at that instant: the 30 that follows 0.3 s later, and the 40 after it, add
next to nothing. The gearbox then winds its creep in under a hold it cannot see - 20 Nm about 2.5 s after the stop, 26 Nm about
9 s after it - and at the point where the creep beats the frozen hold the car rolls 0.1-0.6 m until the ESC catches it with a
jolt. Measured on 170 held stops (25 routes, 2026-11 .. 2026-12): made at under 0.8 m/s^2 49 of 64 rolled, mostly within 3 s;
at 0.8-1.2 38 of 88, some only after 4-8 s; at 1.2 and more none of 18 (none of 42 with the older builds), however long they
stood. No hold that had stood 9 s ever rolled afterwards (45 holds, 1,079 s of standing): the hold does not decay, the creep is
just slow. So the one thing that decides a hold is how firmly the car is braked AS THE WHEELS STOP.

WHAT THIS DOES. In the last half meter of a stop the planner is already making, it raises the wire from the creep floor to a
firm level (16 by default) over 0.12 s, so that level is in the brakes when the wheels stop. It fires at most once per
approach, only when for 3 consecutive controller frames
  * the law is braking (its own level >= 4 on the wire) and the planner asks for it (<= -0.17 m/s^2 behind a lead that is
    nearer than 40 m and slower than 0.8 m/s, <= -0.30 without a lead);
  * the car is at 0.30-0.80 m/s and will stand within 0.70 s at the rate it is slowing (so that rate is >= 0.43 m/s^2);
  * the driver's foot is off both pedals (gasPressed, brakePressed and the ECU's own accelerator flag), lever in D.
A car that is already slowing firmly gets less: half a step less per 0.07 m/s^2 beyond 0.95 (never below 11).

IT IS A FLOOR ON THE WIRE, OUTSIDE THE LAW. `level` wraps `Fca11LongBrake._cont_level` (the law, the 0056 clamp, the 0057
strong hold, the 0070 engage floor) and returns max(theirs, ours): never less brake than today. While our level is on the wire
those layers are computed against the level THEY put out last sent frame (the 0056 / 0070 rule), so none of them sees it, and
from the frame it ends the wire is theirs again, frame for frame. After the stop their own rise to 30 / 40 passes it.

HAND-BACK, the same frame, never a ramp of ours: the driver's gas, brake or accelerator flag, the lever, the planner asking
to go (ask >= -0.03, or the law's own brake demand gone), any veto (camera, pedal fault, ...), a refused frame, the car
speeding up by 0.2 m/s, 2 s of time. It does not come back on the same approach: the next one needs the law's brake episode to
have closed, or the car to have been at 1.0 m/s, and then 0.5 m/s again. Throttle cannot overlap it: it only ever acts while the law itself holds >= 4 steps,
and the pedal is held at 0 on those frames already. Never above 18 steps and never more than +2 per sent frame (the
panda allows 46 and +4), so one lost frame cannot make the next one a refusal. Any exception latches it off for the
ignition and returns the law's own level.

THE SWITCH: a number 12-18 is the level; "1" or "on" is the default 16; no file, an empty file or anything else is OFF. OFF
builds no object at all: the law's call is today's. (A Params key would change libparams_c.so, which must stay as it is.)
"""
import math

from opendbc.car import structs
from opendbc.car.carlog import carlog

# ---- the switch ----
FCA11_FU_FILE = "/data/fca11_stop_firmup"
FCA11_FU_OFF = 0
FCA11_FU_LEVEL_DEFAULT = 16      # LSB: arrival decel p50 1.50 m/s^2 on the corpus, final-stop jerk p50 5.7 m/s^3
FCA11_FU_LEVEL_MIN = 12          # LSB: the lowest / highest level the file may ask for
FCA11_FU_LEVEL_MAX = 18
FCA11_FU_MAX_BYTES = 16          # more than this is not a level: OFF

# ---- when it fires (vEgo in m/s, decel and ask in m/s^2) ----
FCA11_FU_ARM_V = 0.5             # the car must have been this fast under openpilot (= FCA11_EH_REARM_V_MPS)
FCA11_FU_NEW_V = 1.0             # a new approach without the law's brake episode having closed: the car was this fast again
FCA11_FU_V_MAX = 0.80            # the last half meter only
FCA11_FU_V_MIN = 0.30            # below this a rise (0.12 s, and 0.13 s until the brake answers) comes after the wheels stop
FCA11_FU_TTS = 0.70              # s: vEgo / decel at or below this
FCA11_FU_ASK_LEAD = -0.17        # the planner still wants the stop, behind a lead ...
FCA11_FU_ASK_NO_LEAD = -0.30     # ... and without one (the model's guess: 5 of 42 went on, at asks down to -0.52)
FCA11_FU_LEAD_M = 40.0           # a lead counts within this distance
FCA11_FU_LEAD_V = 0.80           # and must be this slow (a faster one is pulling away)
FCA11_FU_LAW_MIN = 4             # LSB: the law itself must hold this much (= FCA11_FEEL_FIRST_LSB, the pedal is at 0 then)
FCA11_FU_PERSIST = 3             # consecutive 100 Hz frames

# ---- the level ----
FCA11_FU_RAMP_SENT = 6           # sent frames from the law's level to ours (0.12 s)
FCA11_FU_STEP_MAX = 2            # LSB per sent frame at most (+2: one lost frame still leaves the next inside the panda's +4)
FCA11_FU_FIRM_A = 0.95           # m/s^2: a car slowing harder than this gets less ...
FCA11_FU_FIRM_LSB_PER_A = 7.0    # ... LSB per m/s^2 beyond it (half of the 0.07 m/s^2 a step delivers)
FCA11_FU_FIRM_MIN = 11           # LSB: never less than this

# ---- when it ends ----
FCA11_FU_GO_ASK = -0.03          # the planner asks to go (or no longer to stop)
FCA11_FU_RISE_V = 0.20           # m/s above the firing speed: the car is not stopping, hand back
FCA11_FU_MAX_FRAMES = 200        # 2 s
FCA11_FU_SEND_EVERY = 2          # controller frames per 0x38D slot (= fca11_long.FCA11_SEND_EVERY, pinned by a test)
FCA11_FU_LOG_MAX = 60            # carlog lines per controller (the build line is extra)


def fca11_fu_read_level(path: str | None = None) -> int:
  """The switch file -> a level 12-18, or FCA11_FU_OFF. Never raises. The path is looked up at call time (tests)."""
  path = FCA11_FU_FILE if path is None else path
  try:
    with open(path, "rb") as fh:
      raw = fh.read(FCA11_FU_MAX_BYTES + 1)
    if len(raw) > FCA11_FU_MAX_BYTES:
      return FCA11_FU_OFF
    word = raw.decode("ascii").strip().lower()
    if word in ("1", "on"):
      return FCA11_FU_LEVEL_DEFAULT
    if not (word.isdigit() and len(word) == 2):
      return FCA11_FU_OFF
    lvl = int(word)
    return lvl if FCA11_FU_LEVEL_MIN <= lvl <= FCA11_FU_LEVEL_MAX else FCA11_FU_OFF
  except Exception:  # absent, unreadable, not ASCII: today's law
    return FCA11_FU_OFF


def fca11_stop_firmup(armed: bool, brake_need, path: str | None = None) -> "StopFirmup | None":
  """Fca11LongBrake's constructor hook. `armed`: this is the continuous-law instance the car runs. Reads the file once.
  Returns None when OFF. `brake_need` is the law's own fca11_cont_brake_need (its brake demand for an ask at a speed)."""
  if not armed:
    return None
  lvl = fca11_fu_read_level(path)
  try:
    carlog.info(f"fca11 0082 stop firm-up {'level ' + str(lvl) if lvl else 'OFF'} (file {FCA11_FU_FILE if path is None else path})")
  except Exception:  # a log line can never affect the brake
    pass
  return StopFirmup(lvl, brake_need) if lvl else None


class StopFirmup:
  """One per controller, only built when the switch is on. The law calls, in this order on a controller frame:
    watch(law, CS, accel, frame)   every longActive frame, before any veto or send-slot gate (the 0056 / 0070 watchers' twin)
    level(law, accel, ...)         in place of law._cont_level(accel, ...), on the frames where no veto stands
    veto()                         on the frames where one does (fca11_ok refused): ends it; 0, the level of such a frame
    reset()                        with the law's own _shape_reset: longActive off, a disable, a scripted-test edge"""

  def __init__(self, level: int, brake_need):
    self.level_lsb = int(level)
    self._need = brake_need
    self.armed = False           # the car has been >= FCA11_FU_ARM_V on this approach
    self.spent = False           # this approach had its one (cleared by a closed brake episode or FCA11_FU_NEW_V)
    self.active = False          # fired and not ended
    self.engaged = False         # the level last sent was ours, above the inner layers'
    self.wire = 0                # ... that level
    self.off_sent = 0            # ... and what the inner layers put out under it (their wire reference next frame)
    self.fault = False           # an exception: off for this ignition
    self._run = 0                # consecutive frames on which every firing condition held
    self._lvl = 0.0
    self._target = 0.0
    self._step_lsb = 0.0
    self._fire: dict = {}
    self._log_n = 0
    self.fired = 0               # diagnostics only
    self.frames = 0
    self.faults = 0

  # ---- state edges ----

  def reset(self) -> None:
    self._end("long off")
    self.armed = self.spent = False
    self.engaged = False
    self.wire = 0
    self._run = 0

  def veto(self) -> int:
    self._end("veto")
    self.armed = False
    self._run = 0
    return 0

  def _end(self, why: str) -> None:
    if not self.active:
      return
    self.active = False
    try:
      self._log_n += 1
      if self._log_n <= FCA11_FU_LOG_MAX:
        f = self._fire
        lead = "no lead" if f["d"] is None else f"lead {f['d']:.1f} m at {f['vl']:.2f} m/s"
        carlog.info(f"fca11 0082 stop firm-up: fired at {f['v']:.2f} m/s, decel {f['a']:.2f}, ask {f['ask']:.2f}, {lead}; " +
                    f"level {f['law']} -> {f['top']} of {self._target:.1f} in {f['n']} sent frames; ended: {why}")
    except Exception:  # a log line can never affect the brake
      pass

  def _on_fault(self, err) -> None:
    first = not self.fault
    self.fault = True
    self.faults += 1
    self.active = self.armed = False     # `engaged` stays: `level` still owes the law its own reference on the hand-back frame
    if first:
      try:
        carlog.error(f"fca11 0082 stop firm-up FAULTED off for this ignition: {type(err).__name__}: {err}")
      except Exception:  # a log line can never affect the brake
        pass

  # ---- every longActive controller frame ----

  def watch(self, law, CS, accel: float, frame: int) -> None:
    if self.fault:
      return
    try:
      self._watch(law, CS, float(accel), int(frame))
    except Exception as e:  # it may only ever fall back to today's law
      self._on_fault(e)

  def _watch(self, law, CS, accel: float, frame: int) -> None:
    out = CS.out
    v, a, ask = float(out.vEgo), -float(out.aEgo), float(law._planner_ask)
    if self.spent and (not law._actuating or v >= FCA11_FU_NEW_V):
      self.spent = False
    driver = bool(out.gasPressed) or bool(out.brakePressed) or bool(getattr(CS, "fca11_acl_act", False))
    if driver or out.gearShifter != structs.CarState.GearShifter.drive or not math.isfinite(v + a + ask + accel):
      self._end("driver" if driver else "lever or signal")
      self.armed = False
      self._run = 0
      return
    if ask >= FCA11_FU_GO_ASK or not self._need(max(0.0, -accel), max(0.0, v)) > 0.0:
      if self.active:
        self._end("go")
        self.armed = False
      self._run = 0
      return
    if self.active:
      if v > self._fire["v"] + FCA11_FU_RISE_V:
        self._end("speeding up")
        self.armed = False
      elif frame - self._fire["frame"] > FCA11_FU_MAX_FRAMES:
        self._end("time")
        self.armed = False
      return
    if v >= FCA11_FU_ARM_V:
      self.armed = not self.spent
    elif v < FCA11_FU_V_MIN:
      self.armed = False         # too late for this approach
    if not self.armed or bool(getattr(out, "standstill", False)):
      self._run = 0
      return
    d = getattr(CS, "fca11_lead_drel_m", None)
    vr = getattr(CS, "fca11_lead_vrel_mps", None)
    lead = d is not None and vr is not None and 0.0 < float(d) < FCA11_FU_LEAD_M
    v_lead = v + float(vr) if lead else 0.0
    law_lsb = int(law._dec_last_sent)
    due = (bool(law._actuating) and law_lsb >= FCA11_FU_LAW_MIN and not law._refused_streak and not law._refused_cut and
           FCA11_FU_V_MIN <= v <= FCA11_FU_V_MAX and v <= FCA11_FU_TTS * a and
           ask <= (FCA11_FU_ASK_LEAD if lead else FCA11_FU_ASK_NO_LEAD) and v_lead <= FCA11_FU_LEAD_V)
    self._run = self._run + 1 if due else 0
    if self._run < FCA11_FU_PERSIST:
      return
    target = float(self.level_lsb) - FCA11_FU_FIRM_LSB_PER_A * max(0.0, a - FCA11_FU_FIRM_A)
    target = max(target, float(min(FCA11_FU_FIRM_MIN, self.level_lsb)))
    if target <= law_lsb:
      return                     # the law already brakes this hard (it may ease before the stop: keep looking)
    self._run = 0
    self.armed = False           # once per approach, whatever comes of it
    self.spent = True
    self.active = True
    self.fired += 1
    self._target = target
    self._lvl = float(law_lsb)
    self._step_lsb = min(float(FCA11_FU_STEP_MAX), max((target - law_lsb) / FCA11_FU_RAMP_SENT, 0.25))
    self._fire = dict(frame=frame, v=v, a=a, ask=ask, d=float(d) if lead else None, vl=v_lead, law=law_lsb, top=law_lsb, n=0)

  # ---- the level of one frame ----

  def level(self, law, accel: float, v_kph: float, CS, frame: int, personality) -> int:
    """max(the law's level, ours) on a sent frame; between sent frames the level last sent, as every layer answers."""
    wire = law._dec_last_sent
    on_wire = bool(self.engaged and int(wire) == int(self.wire))
    if on_wire:
      law._dec_last_sent = int(self.off_sent)
    try:
      dec = int(law._cont_level(accel, v_kph, CS, frame, personality))
    finally:
      if on_wire:
        law._dec_last_sent = wire
    if frame % FCA11_FU_SEND_EVERY != 0:
      return max(dec, int(self.wire)) if (on_wire and self.active) else dec
    if self.fault:
      self.engaged = False
      return dec
    if not (self.active or self.engaged):
      return dec
    try:
      return self._level_sent(dec, on_wire, law, CS)
    except Exception as e:  # it may only ever fall back to today's law
      self._on_fault(e)
      self.engaged = False
      return dec

  def _level_sent(self, dec: int, on_wire: bool, law, CS) -> int:
    if self.engaged and not on_wire:
      self._end("wire")          # a veto's close, an owed passive frame or a refused echo rewrote the wire since
      self.armed = False
    if self.active and (law._refused_streak or law._refused_cut):
      self._end("refused")
      self.armed = False
    self.engaged = False
    self.wire = 0
    if not self.active:
      return dec                 # handed back: the law's own level, from this frame on
    self._lvl = min(self._target, self._lvl + self._step_lsb)
    out = min(int(math.floor(self._lvl + 0.5)), int(law._dec_last_sent) + FCA11_FU_STEP_MAX, FCA11_FU_LEVEL_MAX)
    self._fire["n"] += 1
    if out <= dec:
      if bool(getattr(CS.out, "standstill", False)) and self._lvl >= self._target:
        self._end("law")         # stopped, and the law's own hold has passed it
      return dec
    self._fire["top"] = max(self._fire["top"], out)
    self.engaged = True
    self.wire = out
    self.off_sent = dec
    self.frames += 1
    return out

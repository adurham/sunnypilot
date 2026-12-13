"""0070: the ENGAGE-AT-STANDSTILL HOLD FLOOR (default ON; kill file /data/fca11_engage_hold_off; FCA11_EH_* block).

When openpilot longitudinal engages at a standstill - or stays engaged into a stop it never drove into - the wire reaches
the law's own 30-step standstill hold at the panda's +4 per sent frame once the panda can accept it, and a creep that
drops the per-frame standstill flag can no longer walk it down to the 7-step creep floor (route 1d9 21:21.14: level 30
came 2.48 s after the engage and the car rolled ~0.4 m toward a stopped SUV). Every assertion is stated in INPUT terms
(what the car, the planner and the driver did) against the same law with the floor KILLED (the shipped OFF switch, the
kill file), and the property test runs against deliberately broken variants that must FAIL it (positive controls). Wire
levels are compared per 50 Hz send slot, a slot on which nothing of ours was sent reading 0 (the floor OPENS episodes, so
ON sends on slots where the law alone does not yet).

Round 2 (REVIEW-engage-hold.md): the panda refuses every actuating 0x38D until pandad's 10 Hz heartbeat says engaged
(p50 45 / max 89 ms after the engage on the car), so the floor sends nothing until CC.enabled is 11 frames old and then
rises from the level on the wire: 30 at +26 frames (0.26 s; the bar is re-registered at 0.30 s).
Round 3 (REVIEW-engage-hold-delta.md D8): the floor's first frame also waits for pandad's echo of one of OUR OWN
actuating frames, ACCEPTED, since the CC.enabled edge, and every step is +4 over a level the panda is proven to hold
(`_eh_ref`). Every drive here has a PANDA in the loop (`_Panda`, D10: the heartbeat, the +4 onset / rate gate from the
last accepted frame with its 100 ms stale rule, echoes 1-3 frames late, one queue per arm) - without its echo the floor
never acts (`echo=False`).
Round 4 (REVIEW-engage-hold-delta2.md): the test panda and the controller run on the card's WALL time (card stalls, D12:
the reference ages in time, a gap in our own stream caps the next frame at the panda's +4 from 0); `top` caps rises only
(D13: lost echoes hold the level); X3 / X4 / X7 pinned behaviourally (D14); a no-echo engagement logs once (D15).

  (a) wiring: ON by default on the continuous-law instance only; the kill file and the build switch turn it off; the
      kill file is read once, when the controller is built
  (b) OFF (kill file) is byte-identical to the law without the floor, and no floor state moves
  (c) ON at an engage at a standstill: nothing of the floor's for 11 frames, then from the law's own level +4 per sent
      frame: 5 9 13 17 21 25 29 30 (30 at +26 frames, the bar is 30); never above 30, never above the last sent + 4,
      never below the law; retires without a step when the law arrives
  (c2) D1 the heartbeat: a simulated panda refusing actuating frames until its heartbeat (0-100 ms) never refuses a floor
      frame, never sets fca11_unavailable, and the accepted 30 comes at <= +26 frames; already engaged (CC.enabled) when
      longActive rises, the floor needs no wait (only the proof); a refusal while it is on the wire ends it for that
      engagement; D8: no echo, no floor; a forwarded camera frame proves nothing; nothing while a refusal cut stands
      (the 0053 probation, streak 0)
  (c3) D8 / D10 the review's sweep: heartbeat 0-250 ms, CC.enabled with longActive or 5 / 10 / 12 frames ahead, both send
      phases, echoes 1-3 frames late: no refused floor frame, no wall OFF does not have; the D8a / D8b / prob@20 cases
  (d) the "never" table: gas, brake, gear, the planner asking to move, a zero ask, rolling without the flag, the flag at
      0.09 m/s, a non-finite speed, a camera dropout, and every stop openpilot DROVE into (Firm Hold and the clamp on, as
      the car runs them: byte-identical)
  (e) the planner asking to move hands the wire back on the SAME frame: the launch (and its fast release) is
      byte-identical from the go frame on, and the floor stays off for the rest of that stop
  (e2) D2: a stop demand missing for 1-4 frames does not undo the hold (at a standstill or mid-creep); 5 frames do; a go
      inside the gap is immediate
  (f) the standstill flag flickering / a creep below 0.5 m/s never lowers the hold; no rise above 0.08 m/s, and a flag
      flicker at a crawl (<= 0.08 m/s) does not stall the rise
  (g) real motion (>= 0.5 m/s) disarms; D3: an engaged floor walks down to the law at the law's own down-slew (<= 3 per
      sent frame) instead of stepping off a rolling car; a go or a pedal ends that at once; the next stop belongs to the
      clamp and the strong hold
  (h) fail-safe: an exception latches the floor off and returns the law's own level; D6: logged, once
  (h2) the law under the floor never sees it: its own reference, accumulator and wire level at every entry are the
      killed run's, frame for frame (synthetic engages, an early launch, the logged 1d9 inputs)
  (h3) D6 the log: one line at construction (mode + kill file), one per ended engagement (numbers + reason), rate
      limited; D11: a stop's first line at once, then at most one a minute and 10 per stop (the rest folded in), so
      one flickering stop cannot spend the budget; a log failure never changes a frame
  (i) through the REAL gas path: the pedal frames are identical ON vs OFF and exactly 0 while held (decoded with the
      parser's own GAS_COMMAND decode), and no pedal frame carries throttle within 100 ms of an actuating 0x38D (the
      panda's own overlap rule) on an early launch or a driver override
  (j) the car's own LOGGED inputs (route 1d9 21:20.90-21:23.90): OFF reproduces the car's 0x38D levels exactly; ON
      reaches 30 at +0.26 s and holds it through the logged creep, the pedal held at 0 on every frame it is on the wire;
      closed loop with the panda's heartbeat gate at 0-100 ms
  (k) the 2:00 hold countdown under the floor: every tier still lands on its armed-frame count after the stop
  (k2) D7: a creep past 2 km/h under a held floor raises BRAKE NOW (hold lost) - intended, pinned; nothing below it
  (l) randomised two-mode lockstep property test (with stop-demand gaps, roll-aways and a late heartbeat) + broken
      variants that must fail it

Run from the opendbc root:  PYTHONPATH=. python -m pytest -q opendbc/sunnypilot/car/hyundai/tests/test_fca11_engage_standstill_hold.py
"""
import contextlib
import inspect
import math
import os
import random
import re
import struct
import tempfile
import unittest
import unittest.mock
from types import SimpleNamespace

from opendbc.car import structs
import opendbc.sunnypilot.car.hyundai.fca11_long as fl
from opendbc.sunnypilot.car.hyundai.tests import fca11_eh_d9_vectors as V
from opendbc.sunnypilot.car.hyundai.tests.test_fca11_long import _CS, _real_camera_frame

STD = fl.PERSONALITY_STANDARD
D = structs.CarState.GearShifter.drive
P = structs.CarState.GearShifter.park
# the rule as LITERALS, so a positive control that moves a module constant is still judged against the design
HOLD = 30            # the law's own standstill hold (FCA11_CONT_CEIL_LSB / fca11_standstill_hold_lsb)
STEP = 4             # the panda's onset gate per sent frame (HYUNDAI_FCA11_LONG_RATE_STEP)
REARM_V = 0.5        # m/s: really moving (the 0056 / 0057 arming speed)
RISE_V = 0.08        # m/s: the floor rises only at/below this (the standstill flag is needed to LATCH, not to rise)
E = 20               # the engage frame of the scripts below (even: a send slot)
HB_WAIT = 11         # D1: frames CC.enabled must be true before the floor's first frame (FCA11_EH_HB_WAIT_FRAMES)
BAR = 30             # D1: the re-registered acceptance bar, 0.30 s = 30 frames from the engage to 30 on the wire
T30 = 26             # frames from an engage at a standstill to 30 under the ramp below (the law's 1 at +8/+10, then +4)
GAP = 5              # D2: frames without a stop demand before the latch lets go (FCA11_EH_GAP_FRAMES)
DOWN = 3             # D3: the most one sent frame of the motion walk-down may fall (FCA11_CONT_DOWN_STEP_LSB)
RISE = [0, 0, 0, 0, 1, 1, 5, 9, 13, 17, 21, 25, 29, 30]   # the wire per send slot from an engage at a standstill (ON)


@contextlib.contextmanager
def _killed():
  """The shipped OFF switch: the kill file exists when the controller is built."""
  with tempfile.TemporaryDirectory() as d:
    path = os.path.join(d, "fca11_engage_hold_off")
    with open(path, "w"):
      pass
    with unittest.mock.patch.object(fl, "FCA11_EH_KILL_FILE", path):
      yield


def _cp_sp(clamp=True, sh=1, aff=True, dyn=True, brake=True):
  """The car's own settings (route 1d9 initData): Brake, AffineGain, DynamicBrakes, StandstillClamp, StrongHold 1."""
  return structs.CarParamsSP(fca11Brake=brake, enableGasInterceptor=True, fca11AffineGain=aff, fca11DynamicBrakes=dyn,
                             fca11StandstillClamp=clamp, fca11StrongHold=sh, fca11PedalGuard=1)


def _brake(eh=True, cls=fl.Fca11LongBrake, **kw):
  if eh:
    return cls(structs.CarParams(), _cp_sp(**kw))
  with _killed():
    return cls(structs.CarParams(), _cp_sp(**kw))


def _cc(accel, long_active=True, enabled=True):
  cc = structs.CarControl()
  cc.enabled = cc.latActive = enabled
  cc.longActive = long_active
  cc.actuators.accel = accel
  return cc


def _ramp(k):
  """the planner's stopping ramp after an engage at a standstill (route 1d9: -0.01 per frame toward -2.0)"""
  return max(-2.0, -0.01 * (k + 1))


def _actuating(dat):
  """the panda's own test for an ACTUATING 0x38D (DecCmd, CmdAct, DecCmdAct or Prefill set) - the frames its heartbeat
  gate refuses (hyundai.h l.1252); a passive frame is never refused by it"""
  return bool(dat[1] != 0 or (dat[2] >> 4) & 1 or (dat[3] >> 7) & 1 or dat[0] & 1)


class _Panda:
  """D10 (the delta review's model, hyundai.h hyundai_tx_hook, 0x38D, FCA11-long branch): one per arm, with its own echo
  queue. Every frame we send is judged when it leaves and echoed back `lat` frames later (pandad's echo: 1 frame 69 %, 2
  frames 31 %, 3 frames 0.0014 % of the car's sends), src 128 accepted / 192 refused. It refuses an ACTUATING frame
    * sent before its heartbeat says engaged: `hb_ms` after the CC.enabled edge (a frame leaves 3.7 ms after its card
      frame: route 1d9's first send);
    * above its onset / rate gate: +4 over the last frame it ACCEPTED, the reference 0 when there is none yet, the last
      one was passive (level 0) or the stream is stale (> 100 ms since it accepted one) - l.1263-1276;
    * on a frame in `refuse` (an injected refusal);
  and accepts everything else (a passive frame too: it refreshes the stream at level 0). The echo of a frame in `lose` never
  arrives (a dropped echo). All of it in the card's WALL time `t` (ms; delta-2 D12: a card stall is wall time the frame
  counter does not see). `conf`: the newest frame of ours whose ACCEPTED echo has been delivered (frame, level, t)."""

  def __init__(self, hb_ms=0.0, lat=1, refuse=(), lose=()):
    self.hb_ms, self.lat, self.refuse, self.lose = float(hb_ms), int(lat), set(refuse), set(lose)
    self.q = []             # (frame due, [(src, dat)], frame sent, t sent): the echoes in flight
    self.last = -1          # the rate reference: the last ACCEPTED level (-1: none yet)
    self.ts = None          # ... and when it was accepted (ms)
    self.conf = None

  def due(self, frame):
    out = []
    for item in self.q:
      if item[0] <= frame:
        out += item[1]
        for src, dat in item[1]:
          if src == 128:
            self.conf = (item[2], int(dat[1]), item[3])
    self.q = [x for x in self.q if x[0] > frame]
    return out

  def judge(self, frame, t_card, t_en, dat):
    t = t_card + 3.7
    lvl = int(dat[1])
    ok = lvl <= 46
    if ok and _actuating(dat):
      late = t_en is None or t - t_en < self.hb_ms
      stale = self.ts is None or t - self.ts > 100.0
      ref = 0 if (self.last < 0 or stale) else self.last
      ok = not (late or lvl > ref + STEP or frame in self.refuse)
    if ok:
      self.last, self.ts = lvl, t
    return ok

  def send(self, frame, echoes, t_card=None):
    if echoes and frame not in self.lose:
      self.q.append((frame + self.lat, echoes, frame, frame * 10.0 if t_card is None else t_card))


class _Drive:
  """Feeds one input frame at a time; records every SENT 0x38D level and the pedal-side gas_hold per frame.

  CC.enabled follows longActive unless given (an engage raises both, as openpilot does - the panda's heartbeat clock).
  The PANDA in the loop (`_Panda`, this drive's own, D10): hb_ms its heartbeat after the CC.enabled edge (0: at once),
  lat the echo latency in frames (1-3), refuse the frames on which it refuses whatever actuating frame we send. Its echo
  reaches observe_echo every frame, before update(), as on the car (create_gas_command). echo=False: no panda at all (no
  echo is ever fed - the floor then has no proof of an accepted frame and must stay off, D8). Card frames are 10 ms apart
  in wall time (CS.fca11_now_nanos, the camera frame's stamp), plus `stall` = {frame: ms} of card stall before a frame."""

  def __init__(self, eh=True, cls=fl.Fca11LongBrake, hb_ms=0.0, lat=1, refuse=(), echo=True, lose=(), stall=None, **kw):
    self.b = _brake(eh, cls, **kw)
    self.f = 0
    self.t = 0.0            # the card's wall time of the next frame (ms)
    self.stall = dict(stall or {})
    self.conf_at = {}       # frame -> the panda's `conf` the controller had seen on that frame (D12 / D13 / X7)
    self.t_at = {}          # frame -> its card wall time (ms)
    self.wire = []          # (frame, level) for every SENT 0x38D
    self.at = {}            # frame -> level SENT on it
    self.gh = []            # (frame, level on the wire, gas_hold) for every controller frame
    self.p = _Panda(0.0 if hb_ms is None else hb_ms, lat, refuse, lose) if echo else None
    self.en_since = None    # the CC.enabled edge frame
    self.t_en = None        # ... and its wall time (ms)
    self.refused = []       # (frame, level) of every actuating frame the simulated panda refused
    self.floor_refused = []   # ... of those, the floor's own (engaged, and the level on the wire its own)
    self.accepted = {}      # frame -> level of every frame the simulated panda accepted
    self.unavailable = []   # frames with fca11_unavailable set (the refusal wall surfaced)

  def step(self, accel, v, a_ego=0.0, standstill=False, gas=False, brake=False, gear=D, long_active=True, cam_ok=True,
           ack=True, enabled=None, lead=None):
    enabled = long_active if enabled is None else enabled
    self.t += self.stall.get(self.f, 0.0)
    t = self.t_at[self.f] = self.t
    if enabled and self.en_since is None:
      self.en_since, self.t_en = self.f, t
    elif not enabled:
      self.en_since = self.t_en = None
    # the camera's own 0x38D with its alive counter running at its 50 Hz (one step per send slot), as on the car: our
    # mirror frames carry alive + 1 and a fresh checksum, so no two of them in flight are byte-identical (D8's echo match)
    now = int(round(t * 1e6))
    cam = (now, _real_camera_frame(alive=(self.f // fl.FCA11_SEND_EVERY) % 16)) if cam_ok else None
    cs = _CS(v_ego=v, cam=cam, now=now, a_ego=a_ego, gear=gear, brake=brake, gas=gas)
    cs.out.standstill = standstill
    cs.fca11_lead_drel_m = cs.fca11_lead_vrel_mps = cs.fca11_lead_one = None
    if lead is not None:
      cs.fca11_lead_drel_m, cs.fca11_lead_vrel_mps = lead      # (dRel m, vRel m/s): what _closing_demand reads
    cs.fca11_esc_ack = ack
    cs.fca11_esc_standstill = standstill
    cs.fca11_wheel_max_kph = v * 3.6           # the hold countdown's dead-stop rule reads it (the replay harness's value)
    if self.p is not None:
      self.b.observe_echo(self.p.due(self.f))
      self.conf_at[self.f] = self.p.conf
    out = None
    echoes = []
    for s in self.b.update(_cc(accel, long_active, enabled), cs, self.f, STD):
      dat = bytes(s.dat)
      out = fl._get_bits(s.dat, 8, 8)
      self.wire.append((self.f, out))
      self.at[self.f] = out
      if self.p is not None:
        ok = self.p.judge(self.f, t, self.t_en, dat)
        echoes.append((128 if ok else 192, dat))
        if ok:
          self.accepted[self.f] = out
        elif _actuating(dat):
          self.refused.append((self.f, out))
          if getattr(self.b, "_eh_engaged", False) and out == getattr(self.b, "_eh_wire", -1) and out > 0:
            self.floor_refused.append((self.f, out))
    if self.p is not None:
      self.p.send(self.f, echoes, t)
    if self.b.fca11_unavailable:
      self.unavailable.append(self.f)
    last = self.wire[-1] if self.wire else (-10, 0)
    self.gh.append((self.f, last[1] if self.f - last[0] < fl.FCA11_SEND_EVERY else 0, bool(self.b.gas_hold)))
    self.f += 1
    self.t += 10.0
    return out

  def run(self, n, accel, v, **kw):
    for _ in range(n):
      self.step(accel, v, **kw)
    return self

  def engage(self, n=300, v=0.0):
    """longActive off at a standstill for E frames, then engaged at the standstill under the planner's stopping ramp"""
    self.run(E, 0.0, v, standstill=True, long_active=False)
    for k in range(n):
      self.step(_ramp(k), v, standstill=True)
    return self

  def approach(self):
    """2 s braking at 3 m/s (the car moves under openpilot: arms 0056/0057, disarms the floor), then down the creep
    floor to v = 0.09 m/s (flag still False)."""
    self.run(100, -1.0, 3.0, a_ego=-0.9)
    for v in (2.0, 1.5, 1.0, 0.6, 0.3, 0.15, 0.09):
      self.run(10, -0.6, v, a_ego=-0.8)
    return self

  def seq(self, since=0, until=None):
    """the level on the wire per SEND SLOT in [since, until): what we sent, 0 where nothing of ours went out"""
    since += since % 2
    return [self.at.get(f, 0) for f in range(since, self.f if until is None else until, fl.FCA11_SEND_EVERY)]


def _pair(script, **kw):
  """Run the same input script through the floor KILLED (OFF) and the default (ON); return both drives."""
  off, on = _Drive(eh=False, **kw), _Drive(eh=True, **kw)
  for d in (off, on):
    script(d)
  return off, on


def _first(d, level, since=0):
  return next((f for f, lv in d.wire if f >= since and lv >= level), None)


# ---------------------------------------------------------------------------------------------------------------------
class TestWiring(unittest.TestCase):
  """(a) who may switch it on."""

  def test_default_on_and_only_on_the_continuous_law(self):
    self.assertTrue(_brake().eh_on)                                   # the car's settings
    self.assertTrue(_brake(clamp=False, sh=0).eh_on)                  # not tied to the clamp or the strong hold
    self.assertFalse(_brake(aff=False).eh_on)                         # no shaping -> feel/old law -> inert
    self.assertFalse(_brake(dyn=False).eh_on)                         # no DynamicBrakes -> no continuous law -> inert
    self.assertFalse(_brake(brake=False).eh_on)                       # FCA11 braking off -> inert
    self.assertFalse(fl.Fca11LongBrake(structs.CarParams(), fl._shadow_core_params(), core=True).eh_on)

  def test_the_kill_file_and_the_build_switch(self):
    self.assertFalse(_brake(eh=False).eh_on)
    with unittest.mock.patch.object(fl, "FCA11_EH_ENABLED", False):
      self.assertFalse(_brake().eh_on)
    self.assertEqual(fl.FCA11_EH_KILL_FILE, "/data/fca11_engage_hold_off")
    self.assertTrue(fl.FCA11_EH_ENABLED)

  def test_kill_file_reader_fails_to_on(self):
    with tempfile.TemporaryDirectory() as d:
      path = os.path.join(d, "off")
      self.assertFalse(fl.fca11_engage_hold_killed(path))             # absent -> not killed
      with open(path, "w"):
        pass
      self.assertTrue(fl.fca11_engage_hold_killed(path))              # present -> killed
      self.assertFalse(fl.fca11_engage_hold_killed(os.path.join(path, "x")))   # a stat error (ENOTDIR) -> not killed
    self.assertFalse(fl.fca11_engage_hold_killed(""))
    self.assertFalse(fl.fca11_engage_hold_killed(None))

  def test_read_once_when_the_controller_is_built(self):
    with tempfile.TemporaryDirectory() as d:
      path = os.path.join(d, "off")
      with unittest.mock.patch.object(fl, "FCA11_EH_KILL_FILE", path):
        on = _Drive()
        with open(path, "w"):
          pass
        on.engage(40)
        self.assertTrue(on.b.eh_on)                                   # a file created later changes nothing ...
        self.assertEqual(_first(on, HOLD) - E, T30)
        self.assertFalse(_brake().eh_on)                              # ... until the next controller (card start)


# ---------------------------------------------------------------------------------------------------------------------
class TestOffIdentity(unittest.TestCase):
  """(b) the kill file: the law without the floor, and no floor state ever moves."""

  def test_killed_equals_the_build_switch_off_and_nothing_moves(self):
    calls = []

    class Spy(fl.Fca11LongBrake):
      def _eh_watch(self, *x):
        calls.append("watch")

      def _eh_step(self, *x):
        calls.append("step")
    a = _Drive(eh=False)
    with unittest.mock.patch.object(fl, "FCA11_EH_ENABLED", False):
      b = _Drive()
    c = _Drive(eh=False, cls=Spy)
    for d in (a, b, c):
      d.engage(200)
      d.run(60, -0.5, 0.2, standstill=False)
      d.run(100, -2.0, 0.0, standstill=True)
      d.run(60, 0.5, 0.0, standstill=True)
    self.assertGreater(len(a.wire), 150)                              # activity: the law did brake
    self.assertEqual(a.wire, b.wire)
    self.assertEqual(a.wire, c.wire)
    self.assertEqual(calls, [])                                       # OFF never even calls into the floor
    for d in (a, b):
      self.assertEqual((d.b._eh_armed, d.b._eh_latched, d.b._eh_engaged, d.b._eh_wire, d.b._eh_off_sent),
                       (False, False, False, 0, 0))
      self.assertEqual((d.b.eh_engagements, d.b.eh_frames, d.b.eh_faults), (0, 0, 0))
      self.assertEqual((d.b._eh_enabled_since, d.b._eh_gap, d.b._eh_decay, d.b._eh_log_n), (None, 0, False, 0))
      self.assertEqual((d.b._eh_tx, d.b._eh_ack, d.b._eh_proof_at, d.b._eh_log_stop_n), ([], None, None, 0))


# ---------------------------------------------------------------------------------------------------------------------
class TestEngageAtStandstill(unittest.TestCase):
  """(c) the floor at an engage at a standstill."""

  def test_thirty_at_plus_26_frames_and_nothing_before_the_heartbeat(self):
    off, on = _pair(lambda d: d.engage(300))
    self.assertEqual(on.seq(E)[:len(RISE)], RISE)
    self.assertEqual(on.seq(0, E + HB_WAIT), off.seq(0, E + HB_WAIT))  # D1: nothing of the floor's for 11 frames: the
    self.assertEqual(off.seq(E, E + 12), [0, 0, 0, 0, 1, 1])           # law's own first frames (1 at +8, +10) only
    first_floor = min(f for f, lv in on.wire if lv != off.at.get(f, 0))
    self.assertEqual(first_floor, E + 12)                              # the first send slot >= 11 frames old
    self.assertEqual(_first(on, HOLD, since=E) - E, T30)
    self.assertLessEqual(_first(on, HOLD, since=E) - E, BAR)           # the re-registered bar: 0.30 s
    self.assertGreater(_first(off, HOLD, since=E) - E, 50)             # today's law: its 2 m/s^3 slew, > 0.5 s
    self.assertEqual(on.b.eh_engagements, 1)

  def test_bounds_on_every_slot_and_no_step_at_the_retirement(self):
    off, on = _pair(lambda d: d.engage(400))
    prev = 0
    for lv, lo in zip(on.seq(), off.seq(), strict=True):
      self.assertLessEqual(lv, HOLD)
      self.assertGreaterEqual(lv, lo)                                 # never below the law
      self.assertLessEqual(lv, prev + STEP)                           # never faster than the panda's onset gate
      self.assertGreaterEqual(lv, prev)                               # a held stop never steps down
      prev = lv
    t_law = _first(off, HOLD, since=E)
    self.assertEqual(on.seq(t_law), off.seq(t_law))                   # retired the moment the law arrived
    self.assertFalse(on.b._eh_engaged)

  def test_a_fresh_controller_is_armed(self):
    # no motion has been seen since the controller was built: engaged at a standstill from its first frame, it serves it
    off, on = _pair(lambda d: [d.step(_ramp(k), 0.0, standstill=True) for k in range(60)])
    self.assertEqual(on.seq(0)[:len(RISE)], RISE)
    self.assertNotEqual(on.seq(), off.seq())

  def test_longactive_off_ends_the_floor_and_arms_it_for_the_next_engage(self):
    def script(d):
      d.engage(40)
      d.step(0.0, 0.0, standstill=True, long_active=False)
      d.run(10, -2.0, 0.0, standstill=True, long_active=False)
      for k in range(40):
        d.step(_ramp(k), 0.0, standstill=True)                        # the next engage at the standstill (E + 51)
    d = _Drive().engage(40)
    self.assertTrue(d.b._eh_engaged and d.b._eh_latched and d.b._eh_armed)
    d.step(0.0, 0.0, standstill=True, long_active=False)
    self.assertEqual((d.b._eh_engaged, d.b._eh_latched, d.b._eh_armed, d.b._eh_wire), (False, False, True, 0))
    off, on = _pair(script)
    t_re = E + 51                                                      # an odd frame: the first send slot is E + 52
    # the episode the longActive drop interrupted owes its passive close (R7-D) on the first send slot back; the floor
    # then waits out the heartbeat (11 frames from the re-engage) and climbs from the law's own level at the panda's +4
    self.assertEqual(on.seq(t_re, t_re + HB_WAIT), off.seq(t_re, t_re + HB_WAIT))
    self.assertEqual(on.seq(t_re + HB_WAIT)[:8], [5, 9, 13, 17, 21, 25, 29, 30])
    self.assertLessEqual(_first(on, HOLD, since=t_re) - t_re, BAR)
    self.assertEqual(on.b.eh_engagements, 2)

  def test_the_pedal_is_held_at_zero_on_every_floor_frame(self):
    _off, on = _pair(lambda d: d.engage(300))
    on_wire = [(f, lv, gh) for f, lv, gh in on.gh if lv >= fl.FCA11_FEEL_FIRST_LSB]
    self.assertEqual(len(on_wire), 300 - 12)                          # every engaged frame from E + 12 carries >= 4
    self.assertEqual([x for x in on_wire if not x[2]], [])

  def test_a_closing_lead_is_a_stop_demand_even_with_a_zero_raw_ask(self):
    # review M6: the stop demand is the law's own (the MERGED ask: the planner's ask with the closing-lead demand), not
    # the raw planner ask. A lead closing on the stopped car (6 m, -1 m/s) with a raw ask of exactly 0.0: the law itself
    # brakes for it, and the floor must hold 30 under it
    def script(d):
      d.run(E, 0.0, 0.0, standstill=True, long_active=False)
      d.run(100, 0.0, 0.0, standstill=True, lead=(6.0, -1.0))
    off, on = _pair(script)
    self.assertGreater(max(off.seq(E)), 4)                            # the law brakes for the closing lead itself
    self.assertEqual(on.seq(E)[:len(RISE)], RISE)
    self.assertEqual(set(on.seq(E + T30, E + 100)), {HOLD})
    self.assertTrue(on.b._eh_latched)


# ---------------------------------------------------------------------------------------------------------------------
class TestNever(unittest.TestCase):
  """(d) the floor must not act in any of these; each case is the whole run, frame for frame, against OFF."""

  def _case(self, script, **kw):
    off, on = _pair(script, **kw)
    self.assertEqual(off.wire, on.wire)
    self.assertEqual(on.b.eh_engagements, 0)
    return off, on

  @staticmethod
  def _engage_with(accel=None, v=0.0, standstill=True, **kw):
    def script(d):
      d.run(E, 0.0, v, standstill=True, long_active=False)
      for k in range(200):
        d.step(_ramp(k) if accel is None else accel, v, standstill=standstill, **kw)
    return script

  def test_gas(self):
    self._case(self._engage_with(gas=True))

  def test_brake(self):
    self._case(self._engage_with(brake=True))

  def test_gear(self):
    self._case(self._engage_with(gear=P))

  def test_planner_asking_to_move(self):
    self._case(self._engage_with(accel=0.3))

  def test_zero_ask_is_no_stop_demand(self):
    self._case(self._engage_with(accel=0.0))

  def test_rolling_without_the_standstill_flag(self):
    off, _on = self._case(self._engage_with(accel=-1.0, v=0.05, standstill=False))
    self.assertTrue(off.wire)                                         # activity: the law did brake

  def test_the_flag_at_0p09_m_s_never_rises(self):
    off, _on = self._case(self._engage_with(v=0.09))
    self.assertTrue(off.wire)

  def test_rolling_without_the_flag_follows_the_law_down(self):
    # engaged while still rolling (the flag never set): no latch, so when the planner eases its ask the wire walks down
    # with the law instead of being held where it was
    def script(d):
      d.run(E, 0.0, 0.05, long_active=False)
      d.run(150, -2.0, 0.05)
      d.run(150, -0.1, 0.05)
    off, _on = self._case(script)
    lv = off.seq(E + 150)
    self.assertGreater(lv[0] - lv[-1], 3)                             # activity: the law really walked down

  def test_non_finite_speed(self):
    self._case(self._engage_with(v=float("nan")))

  def test_non_finite_speed_mid_hold_hands_back(self):
    def script(d):
      d.engage(40)
      d.run(30, -1.0, float("nan"), standstill=True)                  # a speed we cannot read is not a stop
    off, on = _pair(script)
    self.assertEqual(on.seq(E, E + 40)[-3:], [30, 30, 30])
    self.assertEqual(on.seq(E + 40), off.seq(E + 40))                 # today's law from the first unreadable frame

  def test_camera_dropout(self):
    self._case(self._engage_with(accel=-1.0, cam_ok=False))

  def test_a_veto_mid_hold_hands_back_and_the_floor_resumes_after_it(self):
    # review M5: a veto that rewrites the wire mid-hold (a camera dropout: our passive close goes out) is not the end of
    # the stop - nothing of the floor's while it lasts, and when the camera is back the floor resumes from the level on
    # the wire at the panda's +4 (the law re-opens at its own slew), not disarmed for the rest of the engagement
    def script(d):
      d.engage(40)
      for k in range(40, 50):
        d.step(_ramp(k), 0.0, standstill=True, cam_ok=False)
      for k in range(50, 160):
        d.step(_ramp(k), 0.0, standstill=True)
    off, on = _pair(script)
    self.assertEqual(on.seq(E + 36, E + 40), [HOLD, HOLD])
    self.assertEqual(on.seq(E + 40, E + 52), off.seq(E + 40, E + 52))      # the veto: the law's own (closed) wire
    self.assertEqual(set(on.seq(E + 40, E + 52)), {0})
    self.assertEqual(on.seq(E + 52, E + 66), [4, 8, 12, 16, 20, 24, 28])   # resumed at +4 from the passive close
    self.assertEqual(set(on.seq(E + 66, E + 160)), {HOLD})
    self.assertLess(off.seq(E + 66)[0], HOLD)                              # the law alone is still far below
    self.assertTrue(on.b._eh_armed and on.b._eh_latched)

  def test_a_brake_press_under_longactive_is_the_drivers_until_the_resume(self):
    # the driver's brake under longActive latches the driver cut (fca11_long `_driver_cut`, the mirror of the panda's
    # hyundai_fca11_long_driver_cut): no FCA11 level of ours until the resume edge, floor or not. The floor's own disarm on
    # the brake is that rule one layer in (defense in depth: it cannot change a frame while the cut latches). openpilot
    # disengages on the press; the disable runs the reset (cut cleared, floor armed) and the re-engage is served again.
    def script(d):
      d.engage(40)                                               # the floor at 30
      d.run(4, -1.0, 0.0, standstill=True, brake=True)           # the driver's brake, longActive still on
      d.run(100, -1.0, 0.0, standstill=True)                     # released: still engaged, still stopped
      d.run(10, 0.0, 0.0, standstill=True, long_active=False, enabled=False)   # disengaged; the re-engage is the resume
      for k in range(60):
        d.step(_ramp(k), 0.0, standstill=True)
    off, on = _pair(script)
    t_res = E + 40 + 4 + 100 + 10
    self.assertEqual(on.seq(E, E + 40)[-3:], [30, 30, 30])
    self.assertEqual(on.seq(E + 40, t_res), off.seq(E + 40, t_res))   # the driver's stop: ON == OFF
    self.assertEqual(set(off.seq(E + 46, t_res)), {0})                 # the driver cut: nothing of ours at all
    self.assertEqual(_first(on, HOLD, since=t_res) - t_res, T30)      # served again after the resume (heartbeat wait)
    self.assertEqual(on.b.eh_engagements, 2)

  def test_every_stop_openpilot_drove_into_is_byte_identical(self):
    def script(d):
      d.run(E, 0.0, 3.0, long_active=False)
      d.approach()
      d.run(300, -2.0, 0.0, standstill=True)                     # 3 s held: the clamp and Firm Hold (40) run
      d.run(40, -0.85, 0.15, a_ego=0.3, standstill=False)        # a slip after the stop
      d.run(200, -2.0, 0.0, standstill=True)
      d.run(150, 0.4, 0.0, standstill=True)                      # the planner asks to move
      d.run(100, 0.6, 1.0, a_ego=0.8)
    for kw in (dict(clamp=True, sh=1), dict(clamp=True, sh=0), dict(clamp=False, sh=0), dict(clamp=True, sh=2)):
      off, on = self._case(script, **kw)
      if kw["sh"] == 1:
        self.assertIn(40, [lv for _f, lv in off.wire])           # Firm Hold really ran (and is untouched)
      if kw["clamp"]:
        self.assertGreaterEqual(on.b.ss_clamp_engagements, 1)    # the clamp really ran (and is untouched)


# ---------------------------------------------------------------------------------------------------------------------
class TestHandBack(unittest.TestCase):
  """(e) the planner asking to move."""

  def test_go_inside_the_floor_is_byte_identical_from_the_go_frame_and_never_relatches(self):
    def script(d):
      d.run(E, 0.0, 0.0, standstill=True, long_active=False)
      for k in range(20):
        d.step(_ramp(k), 0.0, standstill=True)                   # floor at 17, the law still at 0-2
      d.run(150, 0.4, 0.0, standstill=True)                      # the planner asks to move
      d.run(100, -2.0, 0.0, standstill=True)                     # and to stop again while still stopped
    off, on = _pair(script)
    t_go = E + 20
    self.assertEqual(on.seq(E, t_go), RISE[:10])
    self.assertLessEqual(max(off.seq(E, t_go)), 2)               # the law itself was still at 0-2
    self.assertEqual(on.seq(t_go), off.seq(t_go))                # byte-identical from the go frame on
    self.assertEqual(on.b.eh_engagements, 1)
    self.assertFalse(on.b._eh_armed)

  def test_a_go_before_the_heartbeat_wait_never_meets_the_floor(self):
    # D1/D4: the planner asks to move 8 frames after the engage - before the floor may send anything - so the whole run,
    # the launch included, is the law's own
    def script(d):
      d.run(E, 0.0, 0.0, standstill=True, long_active=False)
      for k in range(8):
        d.step(_ramp(k), 0.0, standstill=True)
      d.run(150, 0.4, 0.0, standstill=True)
    off, on = _pair(script)
    self.assertEqual(on.wire, off.wire)
    self.assertEqual(on.b.eh_engagements, 0)

  def test_a_go_with_a_closing_lead_still_hands_back(self):
    # delta N1: the go is the planner's RAW ask, not the merged stop demand. A positive ask while a lead is reported
    # closing (6 m at -1 m/s: the law's own closing-lead demand keeps braking under it) disarms the floor on that frame
    # like any go - the wire is the law's own from the go on
    def script(d):
      d.engage(40)                                                    # the floor at 30
      d.run(60, 0.4, 0.0, standstill=True, lead=(6.0, -1.0))
    off, on = _pair(script)
    t_go = E + 40
    self.assertEqual(on.seq(E + T30, t_go), [HOLD] * len(on.seq(E + T30, t_go)))
    self.assertGreater(max(off.seq(t_go)), 0)                         # the law still brakes for the closing lead ...
    self.assertLess(max(off.seq(t_go)), HOLD)
    self.assertEqual(on.seq(t_go), off.seq(t_go))                     # ... and that is all that is on the wire
    self.assertFalse(on.b._eh_armed)

  def test_fast_launch_release_after_an_engaged_hold_is_unchanged(self):
    def script(d):
      d.engage(400)
      d.run(100, 0.4, 0.0, standstill=True)
    off, on = _pair(script)
    t_go = E + 400
    self.assertEqual(on.seq(t_go - 2), off.seq(t_go - 2))
    self.assertEqual(on.seq(t_go - 2)[:8], [30, 26, 22, 18, 14, 10, 6, 2])   # FCA11_FAST_LAUNCH_RELEASE


# ---------------------------------------------------------------------------------------------------------------------
class TestFlicker(unittest.TestCase):
  """(f) the standstill flag dropping / flickering below 0.5 m/s under a stop demand."""

  def test_flicker_never_lowers_the_hold(self):
    def script(d):
      d.run(E, 0.0, 0.0, standstill=True, long_active=False)
      for k in range(30):
        d.step(_ramp(k), 0.0, standstill=True)                   # the floor reaches 30 at +26
      for k in range(150):                                       # 1.5 s: flag 3 frames down, 2 up; 0.11-0.41 m/s
        down = (k % 5) < 3
        d.step(-0.5, 0.11 + 0.002 * k if down else 0.05, standstill=not down)
      d.run(300, -2.0, 0.0, standstill=True)
    off, on = _pair(script)
    t0, t1 = E + 30, E + 180
    self.assertEqual(min(on.seq(t0, t1)), HOLD)
    self.assertLessEqual(min(off.seq(t0, t1)), 12)                   # today's law walks toward the 7-step floor
    self.assertEqual(min(on.seq(E + T30)), HOLD)                     # never below 30 from +26 to the end
    self.assertEqual(on.seq()[-50:], off.seq()[-50:])                # the law caught up: retired without a step
    self.assertEqual(on.b.eh_engagements, 1)

  def test_a_creep_before_the_hold_freezes_the_level(self):
    def script(d):
      d.run(E, 0.0, 0.0, standstill=True, long_active=False)
      for k in range(16):
        d.step(_ramp(k), 0.0, standstill=True)                   # the law's 1 at +8/+10, the floor's 5 9
      d.run(40, -0.3, 0.2, a_ego=0.2, standstill=False)          # the flag drops: 0.2 m/s for 0.4 s
      d.run(60, -1.0, 0.0, standstill=True)
    off, on = _pair(script)
    self.assertEqual(on.seq(E, E + 16), RISE[:8])
    self.assertEqual(set(on.seq(E + 16, E + 56)), {9})              # no rise on a moving car, never lowered
    self.assertEqual(on.seq(E + 56)[:6], [13, 17, 21, 25, 29, 30])   # the rise resumes at the stop
    self.assertLess(max(off.seq(E + 16, E + 56)), 9)

  def test_a_flag_flicker_at_a_crawl_does_not_stall_the_rise(self):
    # latched on the engage frame; then the flag is DOWN on every other SEND slot (and every non-send frame) while the car
    # sits at a crawl, at the 0.08 m/s edge itself on those slots (wheel ticks): the rise is the plain one, 30 at +26
    def script(d):
      d.run(E, 0.0, 0.0, standstill=True, long_active=False)
      d.step(_ramp(0), 0.0, standstill=True)
      for k in range(1, 60):
        d.step(_ramp(k), (0.0, 0.03, 0.08, 0.05)[k % 4], standstill=k % 4 == 0)
    off, on = _pair(script)
    self.assertEqual([k for k in range(12, 28, 2) if k % 4 == 2], [14, 18, 22, 26])   # half the rise's slots: flag down
    self.assertEqual(on.seq(E)[:len(RISE)], RISE)
    self.assertLess(max(off.seq(E, E + 60)), HOLD)                    # today's law is still far below

  def test_no_rise_above_the_crawl_speed_flag_or_not(self):
    # latched, then 0.09 m/s with the flag still set on every other frame: the level is held, never raised
    def script(d):
      d.run(E, 0.0, 0.0, standstill=True, long_active=False)
      for k in range(14):
        d.step(_ramp(k), 0.0, standstill=True)                   # the floor's first frame: 5 at +12
      for k in range(14, 50):
        d.step(_ramp(k), 0.09, standstill=k % 2 == 0)
    off, on = _pair(script)
    self.assertEqual(on.seq(E + 12, E + 14), [5])
    self.assertEqual(on.seq(E + 14, E + 50), [max(5, lo) for lo in off.seq(E + 14, E + 50)])
    self.assertLess(min(off.seq(E + 14, E + 50)), 5)                  # the hold really held something

  def test_a_sub_bite_level_is_kept_too(self):
    # review M7: "never lowered while latched" has no sub-bite exception. Creeping (keep mode) with the law at 3 LSB, the
    # stop demand drops out on every send slot and is back on the frames between (never 5 frames in a row: still
    # latched); the law walks 3 -> 0, the floor keeps the 3 on the wire (found by a randomised search, probe_subbite.py)
    def script(d):
      d.run(E, 0.0, 0.0, standstill=True, long_active=False)
      for k in range(12):
        d.step(_ramp(k), 0.0, standstill=True)
      for k in range(16):
        d.step(-1.37, 0.107 + 0.093 * k / 16)
      for k in range(16):
        d.step(0.0 if k % 2 == 0 else -1.37, 0.2)
      d.run(20, -1.37, 0.2)
    off, on = _pair(script)
    t = E + 28
    self.assertEqual(off.seq(t - 4, t + 16), [3, 3, 3, 3, 2, 2, 1, 0, 0, 0])   # the law walks down to 0
    self.assertEqual(set(on.seq(t - 4, t + 30)), {3})                         # the floor keeps the sub-bite 3
    self.assertTrue(on.b._eh_latched)

  def test_random_flicker_injection(self):
    """Random flag dropouts (1-30 frames, 0.105-0.49 m/s) on a held engage: never below 30 once reached, never above."""
    for seed in range(20):
      rng = random.Random(seed)
      inputs = [(_ramp(k), 0.0, True) for k in range(28)]
      k = 28
      while k < 800:
        if rng.random() < 0.15:
          for _ in range(rng.randint(1, 30)):
            inputs.append((_ramp(k), rng.uniform(0.105, 0.49), False))
            k += 1
        else:
          inputs.append((_ramp(k), rng.choice((0.0, 0.01, 0.05)), True))
          k += 1

      def script(d, inputs=inputs):
        d.run(E, 0.0, 0.0, standstill=True, long_active=False)
        for a, v, ss in inputs:
          d.step(a, v, standstill=ss)
      off, on = _pair(script)
      self.assertEqual(min(on.seq(E + T30)), HOLD, seed)
      self.assertEqual(max(on.seq(E + T30)), HOLD, seed)
      self.assertLess(min(off.seq(E + T30)), HOLD, seed)            # the defect is really exercised


# ---------------------------------------------------------------------------------------------------------------------
def _walk_down(test, on, off, t0):
  """D3: from t0 (the first slot at >= 0.5 m/s) the floor walks down to the law - non-increasing, at most DOWN per sent
  frame, never below the law - and once it meets the law the wire is the law's for good. Returns the joining slot."""
  wd, lo = on.seq(t0), off.seq(t0)
  join = next(n for n, (x, y) in enumerate(zip(wd, lo, strict=True)) if x == y)
  prev = HOLD
  for x, y in zip(wd[:join], lo[:join], strict=True):
    test.assertGreater(x, y)
    test.assertLessEqual(x, prev)
    test.assertLessEqual(prev - x, DOWN)
    prev = x
  test.assertLessEqual(prev - wd[join], DOWN)                     # the join itself is no step either
  test.assertEqual(wd[join:], lo[join:])
  return join


class TestMotion(unittest.TestCase):
  """(g) the car really moving disarms the floor for that engagement; D3: an engaged floor walks down to the law at the
  law's own down-slew instead of stepping off a rolling car in one sent frame."""

  def test_real_motion_walks_down_and_the_next_stop_is_the_clamps(self):
    def script(d):
      d.run(E, 0.0, 0.0, standstill=True, long_active=False)
      for k in range(30):
        d.step(_ramp(k), 0.0, standstill=True)                   # floor at 30
      for k in range(30):
        d.step(-0.3, 0.1 + 0.02 * k, a_ego=0.5, standstill=False)  # creeps up to 0.68 m/s
      d.approach()
      d.run(300, -2.0, 0.0, standstill=True)
      d.run(100, 0.5, 0.0, standstill=True)
    off, on = _pair(script)
    t_fast = E + 30 + 20                                         # first frame with v >= 0.5
    self.assertEqual(min(on.seq(E + T30, t_fast)), HOLD)         # held until then
    self.assertFalse(on.b._eh_armed)
    join = _walk_down(self, on, off, t_fast)
    self.assertGreater(join, 3)                                  # a walk, not a step
    self.assertEqual(on.b.eh_engagements, 1)
    self.assertEqual(on.b.ss_clamp_engagements, off.b.ss_clamp_engagements)
    self.assertGreaterEqual(on.b.ss_clamp_engagements, 1)

  @staticmethod
  def _roll(d, at=None, **kw):
    """held at 30, then the car rolls 0.1 -> 0.7 m/s under a stop demand (0.5 m/s at E + 80); `kw` from frame `at` on"""
    d.run(E, 0.0, 0.0, standstill=True, long_active=False)
    for k in range(40):
      d.step(_ramp(k), 0.0, standstill=True)
    for k in range(60):
      f = E + 40 + k
      if at is not None and f >= at:
        d.step(kw.get("accel", -1.0), 0.1 + 0.01 * k, a_ego=0.3, gas=kw.get("gas", False), brake=kw.get("brake", False))
      else:
        d.step(-1.0, 0.1 + 0.01 * k, a_ego=0.3)
    d.run(40, -1.0, 0.7, a_ego=0.2)

  def test_the_hand_back_on_a_rolling_car_is_the_laws_down_slew(self):
    off, on = _pair(self._roll)
    t_fast = E + 80
    self.assertEqual(set(on.seq(E + T30, t_fast)), {HOLD})
    self.assertLess(off.seq(t_fast)[0], 15)                      # what the law alone puts on that wire: 30 -> ~10 in
    join = _walk_down(self, on, off, t_fast)                     # one frame was the round-1 hand-back
    self.assertGreater(join, 5)

  def test_the_walk_down_is_the_laws_down_slew_rounded_to_nearest(self):
    # delta N5: the D3 sequence itself, not only its bounds. From the floor's 30 every sent frame takes the law's own
    # down-slew (its jerk-limited step, <= FCA11_CONT_DOWN_STEP_LSB) off a FLOAT level and puts it on the wire rounded to
    # the NEAREST integer, until the law under it reaches it
    off, on = _pair(self._roll)
    t_fast = E + 80
    lvl, want, floats = float(HOLD), [], []
    for lo in off.seq(t_fast):
      lvl -= min(float(STEP), fl.FCA11_CONT_JERK_DOWN_MULT * fl.FCA11_CONT_JERK * fl.FCA11_SHAPE_SENT_DT /
                 fl.fca11_cont_slope(lvl), float(DOWN))
      out = int(math.floor(lvl + 0.5))
      if out <= lo:
        break
      want.append(out)
      floats.append(lvl)
    self.assertGreater(len(want), 5)
    self.assertTrue(any(math.ceil(x) != math.floor(x + 0.5) for x in floats))   # the rounding really matters here
    self.assertEqual(on.seq(t_fast)[:len(want)], want)
    t_join = t_fast + 2 * len(want)
    self.assertEqual(on.seq(t_join), off.seq(t_join))

  def test_a_go_a_gas_or_a_brake_during_the_walk_down_hands_back_at_once(self):
    t = E + 86                                                   # 3 send slots into the walk-down
    for kw in (dict(accel=0.4), dict(gas=True), dict(brake=True)):
      off, on = _pair(lambda d, kw=kw: self._roll(d, at=t, **kw))
      self.assertGreater(on.seq(t - 2)[0], off.seq(t - 2)[0], kw)   # still walking down the slot before
      self.assertEqual(on.seq(t), off.seq(t), kw)                    # the law's own from that frame on
      self.assertFalse(on.b._eh_decay, kw)

  def test_positive_control_no_walk_down_steps_off_the_rolling_car(self):
    Broken = _broken("_eh_watch", "self._eh_decay = bool(self._eh_engaged)", "self._eh_decay = False")
    off, on = _Drive(eh=False), _Drive(cls=Broken)
    for d in (off, on):
      self._roll(d)
    t_fast = E + 80
    self.assertEqual(on.seq(t_fast), off.seq(t_fast))            # the round-1 one-frame hand-back ...
    self.assertGreater(on.seq(t_fast - 2)[0] - on.seq(t_fast)[0], DOWN)   # ... a step the walk-down test rejects


# ---------------------------------------------------------------------------------------------------------------------
class TestFailSafe(unittest.TestCase):
  """(h)"""

  def test_exception_in_the_step_returns_the_law_on_that_frame_and_latches_off(self):
    class Faulty(fl.Fca11LongBrake):
      n = 0

      def _eh_step_checked(self, *a, **k):
        if self._eh_engaged:
          Faulty.n += 1
          if Faulty.n > 2:
            raise RuntimeError("injected")
        return super()._eh_step_checked(*a, **k)
    off, on = _Drive(eh=False), _Drive(cls=Faulty)
    with unittest.mock.patch.object(fl.carlog, "error") as err:
      for d in (off, on):
        d.engage(300)
    self.assertEqual((on.b.eh_faults, on.b._eh_fault, on.b.eh_engagements), (1, True, 1))
    self.assertEqual(on.seq(E, E + 12), off.seq(E, E + 12))      # the heartbeat wait ...
    self.assertEqual(on.seq(E + 12, E + 18), [5, 9, 13])         # ... the floor's first 3 sends ...
    self.assertEqual(on.seq(E + 18), off.seq(E + 18))            # ... then the law's own level, for the ignition
    self.assertEqual(err.call_count, 1)                          # D6: the fault is logged, once
    self.assertIn("FAULTED", err.call_args.args[0])
    self.assertIn("injected", err.call_args.args[0])

  def test_every_later_fault_is_counted_but_logged_once(self):
    class AlwaysFaulty(fl.Fca11LongBrake):
      def _eh_step_checked(self, *a, **k):
        raise RuntimeError("always")
    with unittest.mock.patch.object(fl.carlog, "error") as err:
      d = _Drive(cls=AlwaysFaulty).engage(100)
    self.assertGreater(d.b.eh_faults, 10)
    self.assertEqual(err.call_count, 1)

  def test_exception_in_the_watch_latches_off(self):
    class FaultyWatch(fl.Fca11LongBrake):
      def _eh_watch(self, CS, accel):
        if self._eh_engaged:
          CS = None                                              # any attribute access now raises inside the guard
        return super()._eh_watch(CS, accel)
    off, on = _Drive(eh=False), _Drive(cls=FaultyWatch)
    for d in (off, on):
      d.engage(300)
    self.assertEqual((on.b._eh_fault, on.b.eh_faults), (True, 1))
    self.assertEqual(on.seq(E, E + 12), off.seq(E, E + 12))
    self.assertEqual(on.seq(E + 12, E + 14), [5])                # only the floor's first frame ...
    self.assertEqual(on.seq(E + 14), off.seq(E + 14))            # ... then today's law


# ---------------------------------------------------------------------------------------------------------------------
def _law_spy():
  """A Fca11LongBrake whose `_cont_level_law` (the law + 0056 clamp + 0057 strong hold, UNDER the floor) logs, at every
  entry, the panda-gate reference it is handed and its own state, and on exit its level and accumulator."""
  log = []

  class Spy(fl.Fca11LongBrake):
    def _cont_level_law(self, accel_ask, v_kph, CS, frame, personality):
      seen = (frame, int(self._dec_last_sent), float(self._shape_acc), int(self._cont_q_last), int(self._cont_q_bus),
              float(self._track_trim))
      out = super()._cont_level_law(accel_ask, v_kph, CS, frame, personality)
      log.append(seen + (int(out), float(self._shape_acc)))
      return out
  return Spy, log


class TestLawUntouched(unittest.TestCase):
  """(h2) the floor is the OUTERMOST layer: whatever it puts on the wire, the law + clamp + strong hold under it are
  computed exactly as with the floor killed - same reference, same accumulator, same level, entry for entry."""

  def _check(self, script, **kw):
    spy_off, log_off = _law_spy()
    spy_on, log_on = _law_spy()
    off, on = _Drive(eh=False, cls=spy_off, **kw), _Drive(cls=spy_on, **kw)
    for d in (off, on):
      script(d)
    self.assertGreater(on.b.eh_frames, 5)                        # the floor really held the wire above the law
    self.assertNotEqual(on.seq(), off.seq())
    self.assertGreater(len(log_off), 100)
    self.assertEqual(log_on, log_off)
    return off, on

  def test_engage_creep_flicker_and_hold(self):
    def script(d):
      d.engage(40)                                               # the floor at 30, the law climbing under it
      for k in range(40):
        d.step(-0.6, 0.15, standstill=k % 3 == 0)                # a creep with a flickering flag
      d.run(300, -2.0, 0.0, standstill=True)                     # stopped again until the law reaches 30 itself
    self._check(script)

  def test_an_early_launch_with_the_floor_above_the_law(self):
    def script(d):
      d.engage(40)                                               # the floor at 30, the law still low
      d.run(100, 0.5, 0.0, standstill=True)                      # the planner asks to go: hand-back on that frame
      d.run(100, 0.6, 1.0, a_ego=0.8)
    off, on = self._check(script)
    t_go = E + 40
    self.assertEqual(on.seq(t_go), off.seq(t_go))                # the release is the law's own, frame for frame
    self.assertLess(max(off.seq(t_go - 2, t_go)), HOLD)          # ... and the law was below the floor at the go

  def test_both_configs(self):
    def script(d):
      d.engage(30)
      d.run(30, -0.8, 0.2, standstill=False)
      d.run(200, -2.0, 0.0, standstill=True)
    for kw in CONFIGS:
      self._check(script, **kw)


# ---------------------------------------------------------------------------------------------------------------------
class TestRealGasPath(unittest.TestCase):
  """(i) the pedal: through GasInterceptorCarController.create_gas_command on the car's own CarInterface."""

  def _ci(self, eh):
    from opendbc.car.car_helpers import interfaces
    from opendbc.car.hyundai.values import CAR
    from opendbc.sunnypilot.car.interfaces import setup_interfaces
    from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import BASE_FINGERPRINT, STD as PEDAL
    car = CAR.HYUNDAI_ELANTRA_2022_NON_SCC
    fp = {i: {} for i in range(8)}
    fp[0] = {**BASE_FINGERPRINT, **PEDAL}
    CarInterface = interfaces[car]
    CP = CarInterface.get_params(car, fp, [], alpha_long=False, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, car, fp, [], alpha_long=False, is_release_sp=False, docs=False)
    setup_interfaces(CarInterface, CP, CP_SP, [{"HyundaiGasInterceptor": True}, {"HyundaiFca11Brake": True},
                                               {"HyundaiFca11AffineGain": True}, {"HyundaiFca11DynamicBrakes": True},
                                               {"HyundaiFca11StandstillClamp": True}, {"HyundaiFca11StrongHold": 1}])
    if eh:
      return CarInterface(CP, CP_SP)
    with _killed():
      return CarInterface(CP, CP_SP)

  def _run(self, eh, script):
    """Step the car's CarInterface gas path over `script` [(accel, v, standstill, longActive[, gas])]; CC.enabled follows
    longActive. Returns (pedal frames [(frame, bytes)], 0x38D level per frame, overlap frames by the PANDA's own rule:
    a pedal frame with any non-zero GAS byte (0-3) within 100 ms of an actuating 0x38D - hyundai.h l.1412-1416). The
    previous frame's 0x38D frames come back as pandad's echo, accepted (CS.fca11_echoes, what CarInterface.update
    collects on the car): the floor needs that proof (D8)."""
    from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _Fca11CS, _fca11_cam_frame
    CI = self._ci(eh)
    self.assertEqual(CI.CC.fca11_brake.eh_on, eh)
    pedal, lv, overlap, last_act, echo = [], {}, [], -10 ** 9, []
    for f, st in enumerate(script):
      accel, v, ss, la = st[:4]
      cs = _Fca11CS(v_ego=v, cam=(0, _fca11_cam_frame(alive=f % 16)), gas=bool(st[4]) if len(st) > 4 else False)
      cs.out.standstill = ss
      cs.out.aEgo = 0.0
      cs.fca11_echoes = echo
      sends = CI.CC.create_gas_command(_cc(accel, la, la), cs, f, STD)
      echo = [(128, bytes(d)) for a, d, _s in sends if a == 0x38D]
      for a, d, _s in sends:
        if a == 0x38D:
          lv[f] = d[1]
          if _actuating(bytes(d)):
            last_act = f
      for a, d, _s in sends:
        if a in (0x200, 0x700):
          pedal.append((f, bytes(d)))
          if any(d[0:4]) and (f - last_act) * 10 <= 100:
            overlap.append(f)
    return pedal, lv, overlap

  def test_pedal_frames_identical_and_zero_while_held(self):
    from opendbc.sunnypilot.car.hyundai.tests.test_fca11_continuous import _gas_word
    self.assertEqual(_gas_word(bytes.fromhex("01eb00fd86a2")), 491)   # the decoder can read a real gas value (D5)
    script = [(0.0, 0.0, True, False)] * E + [(_ramp(k), 0.0, True, True) for k in range(300)]
    script += [(0.5, 0.0, True, True)] * 200 + [(0.6, 1.0, False, True)] * 100
    out = {eh: self._run(eh, script) for eh in (False, True)}
    self.assertEqual(out[False][0], out[True][0])                 # every pedal frame byte-identical
    self.assertNotEqual(out[False][1], out[True][1])              # while the brake stream did change (the floor ran)
    self.assertEqual([out[True][1].get(f, 0) for f in range(E, E + 28, 2)], RISE)
    held = [d for f, d in out[True][0] if E <= f < E + 300]
    self.assertTrue(held)
    self.assertEqual({_gas_word(d) for d in held}, {0})
    self.assertGreater(max(_gas_word(d) for f, d in out[True][0] if f >= E + 300), 0)   # ... and it does read the launch

  def test_no_throttle_within_100_ms_of_a_brake_frame_by_the_pandas_rule(self):
    # review M1 / Q2: judged on the RAW pedal bytes with the panda's own rule, so a gas path that ignored the brake's
    # throttle window (gas_hold) would show here, ON or OFF; early launches around the floor's first frames and a driver
    # override over the floor
    cases = {}
    for go in (8, 12, 14, 16, 20, 26, 40, 300):
      s = [(0.0, 0.0, True, False)] * E + [(_ramp(k), 0.0, True, True) for k in range(go)]
      s += [(0.5, 0.0, True, True)] * 80 + [(0.6, 0.3 + 0.02 * k, False, True) for k in range(80)]
      cases[f"go at +{go}"] = s
    s = [(0.0, 0.0, True, False)] * E + [(_ramp(k), 0.0, True, True) for k in range(40)]
    s += [(_ramp(40), 0.0, True, True, True)] * 30 + [(_ramp(40), 0.0, True, True)] * 60 + [(0.5, 0.0, True, True)] * 80
    cases["driver gas over the floor"] = s
    for name, s in cases.items():
      for eh in (False, True):
        pedal, _lv, overlap = self._run(eh, s)
        self.assertEqual(overlap, [], (name, eh))
        self.assertGreater(sum(1 for _f, d in pedal if any(d[0:4])), 20, (name, eh))   # the check had throttle to judge

  def test_early_launch_pedal_timing_is_unchanged(self):
    # D4: with the heartbeat wait the floor's first frame is at +12, and the pedal's own launch ramp starts later than
    # the brake's 110 ms throttle window after it: the first throttle frame of a go at +8 ... +40 is the same frame ON
    # and OFF (round 1: a go at +8 lost 100 ms to the floor's frames)
    for go in (8, 10, 12, 14, 16, 18, 20, 24, 30, 40):
      s = [(0.0, 0.0, True, False)] * E + [(_ramp(k), 0.0, True, True) for k in range(go)]
      s += [(0.5, 0.0, True, True)] * 80 + [(0.6, 0.3 + 0.02 * k, False, True) for k in range(80)]
      first = {eh: next(f for f, d in self._run(eh, s)[0] if any(d[0:4])) for eh in (False, True)}
      self.assertEqual(first[True], first[False], go)


# ---------------------------------------------------------------------------------------------------------------------
def _f32(x):
  return struct.unpack("f", struct.pack("f", float(x)))[0]


def _unrle(pairs):
  out = []
  for val, n in pairs:
    out += [val] * n
  return out


class TestLoggedD9(unittest.TestCase):
  """(j) the car's own inputs at the defect: route 000001d9 21:20.90 .. 21:23.90 (fca11_eh_d9_vectors.py), stepped
  through the real class exactly as the frozen L4 replay harness does (one update per logged carState row, a fresh
  passive camera frame every frame, the previous frame's own sends echoed back as accepted, the route's CarParamsSP)."""

  ENGAGE = 24                                                     # the longActive rising edge, 21:21.14

  @classmethod
  def setUpClass(cls):
    cls.cols = {k: [_f32(x) for x in getattr(V, k.upper())] for k in ("v", "a", "ask", "dRel", "vRel")}
    for k in ("sst", "gasP", "brakeP", "gear", "en", "longact", "tcsAck", "tcsSst", "lead"):
      cls.cols[k] = _unrle(getattr(V, k.upper() + "_RLE"))
    cls.sent_next = _unrle(V.SENT_NEXT_RLE)
    assert all(len(c) == V.N for c in cls.cols.values()) and len(cls.sent_next) == V.N and V.ROW0 % 2 == 0
    assert cls.cols["longact"][cls.ENGAGE] and not cls.cols["longact"][cls.ENGAGE - 1]

  def _replay(self, eh, cls=fl.Fca11LongBrake, hb_ms=None, stats=None, lat=1):
    """The panda in the loop (`_Panda`, D10): hb_ms (D1) its heartbeat after the CC.enabled edge (row 24 = the engage,
    its frame sent 3.7 ms after its row, every row 10 ms later; None = at once), lat its echo latency, its +4 rate gate
    from the last accepted frame; `stats` (a dict) collects the refused rows (and the floor's own among them) and the
    rows with fca11_unavailable set."""
    b = _brake(eh, cls)
    c = self.cols
    sent, gh = {}, []
    p, en_since = _Panda(0.0 if hb_ms is None else hb_ms, lat), None
    if stats is not None:
      stats.update(refused=[], floor_refused=[], unavailable=[])
    for i in range(V.N):
      frame = V.ROW0 + i
      out = structs.CarState()
      out.vEgo, out.aEgo = c["v"][i], c["a"][i]
      out.standstill = c["sst"][i] > 0
      out.gasPressed, out.brakePressed = c["gasP"][i] > 0, c["brakeP"][i] > 0
      out.gearShifter = D if c["gear"][i] == 2 else P
      cs = SimpleNamespace(out=out, interceptor_state=0, interceptor_fault_seen=False, interceptor_fault_run=0,
                           fca11_lead_closing=False, fca11_echoes=[], fca11_esc_ack=c["tcsAck"][i] > 0,
                           fca11_esc_standstill=c["tcsSst"][i] > 0)
      now = frame * 10_000_000
      cs.fca11_cam_frame = (now, bytes(_real_camera_frame(alive=frame % 16)))
      cs.fca11_now_nanos = now
      cs.fca11_wheel_min_kph = cs.fca11_wheel_max_kph = c["v"][i] * 3.6
      if c["lead"][i] > 0:
        cs.fca11_lead_drel_m, cs.fca11_lead_vrel_mps = c["dRel"][i], c["vRel"][i]
        cs.fca11_lead_one = SimpleNamespace(status=True, dRel=c["dRel"][i], vRel=c["vRel"][i], vLead=c["v"][i] + c["vRel"][i],
                                            aLeadK=0.0, modelProb=0.0, radar=False)
      else:
        cs.fca11_lead_drel_m = cs.fca11_lead_vrel_mps = cs.fca11_lead_one = None
      cc = structs.CarControl()
      cc.enabled = cc.latActive = c["en"][i] > 0
      cc.longActive = c["longact"][i] > 0
      cc.actuators.accel = c["ask"][i]
      en_since = (i if en_since is None else en_since) if cc.enabled else None
      b.ingest_camera(cs, frame)
      b.observe_echo(p.due(i))
      sends = b.update(cc, cs, frame, STD)
      echoes = []
      for s in sends:
        if s.address == fl.FCA11_ADDR:
          dat = bytes(s.dat)
          sent[i] = int(dat[1])
          ok = p.judge(i, i * 10.0, None if en_since is None else en_since * 10.0, dat)
          echoes.append((128 if ok else 192, dat))
          if stats is not None and not ok and _actuating(dat):
            stats["refused"].append((i, sent[i]))
            if b._eh_engaged and sent[i] == b._eh_wire:
              stats["floor_refused"].append((i, sent[i]))
      p.send(i, echoes)
      if stats is not None and b.fca11_unavailable:
        stats["unavailable"].append(i)
      last = max((k for k in sent if k <= i), default=-10)
      gh.append((i, sent[last] if i - last < fl.FCA11_SEND_EVERY else 0, bool(b.gas_hold)))
    return sent, gh, b

  def test_off_reproduces_the_cars_own_levels(self):
    sent, _gh, _b = self._replay(eh=False)
    self.assertGreater(len(sent), 120)
    self.assertEqual(sent, {i: self.sent_next[i] for i in sent})    # every sent level, exactly

  def test_on_reaches_30_in_0p26_s_and_holds_it_through_the_logged_creep(self):
    off, _g, _b = self._replay(eh=False)
    on, gh, b = self._replay(eh=True)
    first = min(i for i, lv in on.items() if lv >= HOLD)
    self.assertEqual(first - self.ENGAGE, T30)                      # 0.26 s (the re-registered bar: 0.30 s)
    self.assertEqual({i: lv for i, lv in on.items() if i < self.ENGAGE + HB_WAIT},
                     {i: lv for i, lv in off.items() if i < self.ENGAGE + HB_WAIT})   # nothing of the floor's before
    law30 = min(i for i, lv in off.items() if i > self.ENGAGE and lv >= HOLD)
    self.assertGreater(law30 - self.ENGAGE, 240)                    # the car's own: 2.48 s
    creep = [i for i in range(self.ENGAGE, V.N) if not self.cols["sst"][i]]
    self.assertGreater(len(creep), 100)
    self.assertGreater(max(self.cols["v"][i] for i in creep), 0.4)  # the logged creep, up to 0.41 m/s
    self.assertEqual({lv for i, lv in on.items() if i >= first}, {HOLD})   # 30 through the creep, to the end
    self.assertTrue(all(lv >= off.get(i, 0) for i, lv in on.items()))
    self.assertEqual({i: lv for i, lv in on.items() if i >= law30}, {i: lv for i, lv in off.items() if i >= law30})
    self.assertEqual([x for x in gh if x[1] >= fl.FCA11_FEEL_FIRST_LSB and not x[2]], [])
    self.assertEqual(b.eh_engagements, 1)

  def test_the_law_under_the_floor_never_sees_it(self):
    spy_off, log_off = _law_spy()
    spy_on, log_on = _law_spy()
    off, _g, _b = self._replay(eh=False, cls=spy_off)
    on, _g2, b = self._replay(eh=True, cls=spy_on)
    self.assertNotEqual(on, off)
    self.assertGreater(b.eh_frames, 100)
    self.assertGreater(len(log_off), 200)
    self.assertEqual(log_on, log_off)                               # (h2) on the car's own logged inputs

  def test_closed_loop_with_the_pandas_heartbeat_gate(self):
    # D1: the panda refuses every actuating 0x38D until pandad's heartbeat says engaged (measured on the car after this
    # very engage: 57.8 ms; over 34 engages p50 45 / max 89 ms). Swept 0 ... 100 ms: no floor frame is ever refused (the
    # refused rows are the law's own, exactly as with the floor killed), fca11_unavailable never sets, and the ACCEPTED
    # 30 comes at <= +26 rows - against the car's own 2.48 s
    for hb in [float(x) for x in range(0, 101, 4)] + [57.8, 89.0]:
      s_off, s_on = {}, {}
      off, _g, _b = self._replay(eh=False, hb_ms=hb, stats=s_off)
      on, _g2, b = self._replay(eh=True, hb_ms=hb, stats=s_on)
      self.assertEqual(s_on["refused"], s_off["refused"], hb)
      self.assertEqual((s_on["unavailable"], s_off["unavailable"]), ([], []), hb)
      refused = {i for i, _lv in s_on["refused"]}
      acc30 = min(i for i, lv in on.items() if lv >= HOLD and i not in refused)
      self.assertLessEqual(acc30 - self.ENGAGE, T30, hb)
      self.assertEqual(b.eh_engagements, 1, hb)

  def test_positive_control_round_one_timing_is_refused(self):
    # the closed-loop test above can see D1: without the heartbeat wait and the proof (a 4 on the engage frame) the
    # floor's first frame IS refused at the measured 57.8 ms (and the refusal back-off then ends it: 1 refused frame) ...
    s_off, s_on = {}, {}
    NoGates = _broken("_eh_step_checked", "if since is None or (frame - since) < FCA11_EH_HB_WAIT_FRAMES:",
                      "if since is None:", more=(("if proof is None or proof < since:", "if False:"),))
    self._replay(eh=False, hb_ms=57.8, stats=s_off)
    self._replay(eh=True, cls=NoGates, hb_ms=57.8, stats=s_on)
    self.assertEqual(s_off["refused"], [])
    self.assertEqual(s_on["refused"], [(self.ENGAGE, 4)])
    self.assertEqual(s_on["floor_refused"], [(self.ENGAGE, 4)])
    # ... and without the back-off too (the round-1 floor) it re-opens at 4 after every refusal: >= 2 refused at
    # 57.8 ms, and at a late (89 ms) heartbeat the third refusal is the wall - fca11_unavailable, which the law alone
    # never reaches on this engage
    Round1 = _round1()
    s_r1 = {}
    self._replay(eh=True, cls=Round1, hb_ms=57.8, stats=s_r1)
    self.assertGreaterEqual(len(s_r1["refused"]), 2)
    s_off, s_r1 = {}, {}
    self._replay(eh=False, hb_ms=89.0, stats=s_off)
    self._replay(eh=True, cls=Round1, hb_ms=89.0, stats=s_r1)
    self.assertEqual(s_off["unavailable"], [])
    self.assertGreater(len(s_r1["unavailable"]), 0)


# ---------------------------------------------------------------------------------------------------------------------
class TestCountdownUnderTheFloor(unittest.TestCase):
  """(k) the 2:00 hold countdown counts SENT frames >= 20 at a standstill: with the floor every tier still lands on its
  armed-frame count after the stop, only earlier (the floor reaches 20 at the 5th sent frame instead of the law's)."""

  @staticmethod
  def _tiers(eh):
    d = _Drive(eh=eh)
    tiers, armed = {}, 0
    d.run(E, 0.0, 0.0, standstill=True, long_active=False)
    for k in range(12600):
      lv = d.step(_ramp(k), 0.0, standstill=True)
      armed += lv is not None and lv >= fl.FCA11_HOLD_NAG_MIN_LSB
      tiers.setdefault(int(d.b.hold_nag), (armed, d.f))
    return tiers

  def test_tiers_land_on_their_armed_frame_counts(self):
    off, on = self._tiers(False), self._tiers(True)
    for tier, want in ((fl.FCA11_HOLD_NAG_SOFT, 3000), (fl.FCA11_HOLD_NAG_LOUD, 4500), (fl.FCA11_HOLD_NAG_FINAL, 5500),
                       (fl.FCA11_HOLD_NAG_EXPIRED, 6000)):
      self.assertEqual(on[tier][0], want, tier)
      self.assertEqual(off[tier][0], want, tier)
      lead = off[tier][1] - on[tier][1]
      self.assertTrue(0 < lead <= 100, (tier, lead))               # earlier by the floor's faster arming, < 1 s


# ---------------------------------------------------------------------------------------------------------------------
class TestHeartbeatGate(unittest.TestCase):
  """(c2) D1: the panda refuses every actuating 0x38D until pandad's 10 Hz heartbeat says engaged; a refused frame zeroes
  our wire reference and three in a row are the refusal wall (fca11_unavailable). The floor waits 11 frames from the
  CC.enabled edge, never sends while the panda is refusing us, and ends for the engagement if a frame of its own is
  refused."""

  def test_a_simulated_panda_refusing_until_its_heartbeat(self):
    for hb in (0.0, 9.0, 11.0, 40.0, 45.0, 50.0, 57.8, 72.0, 80.0, 89.0, 100.0):
      off, on = _pair(lambda d: d.engage(120), hb_ms=hb)
      self.assertEqual(on.refused, off.refused, hb)                  # the floor adds or changes no refused frame
      self.assertEqual((on.unavailable, off.unavailable), ([], []), hb)
      acc30 = min(f for f, lv in on.accepted.items() if lv >= HOLD)
      self.assertLessEqual(acc30 - E, T30, hb)                       # the ACCEPTED 30
      self.assertEqual(on.b.eh_engagements, 1, hb)

  def test_positive_control_no_wait_is_refused(self):
    # D8: the two gates are independent. Without the 11-frame wait the PROOF alone still holds the floor until the law's
    # own first frame (+8) has come back accepted: nothing refused, the floor starts at +10 ...
    with unittest.mock.patch.object(fl, "FCA11_EH_HB_WAIT_FRAMES", 0):
      off, on = _pair(lambda d: d.engage(120), hb_ms=57.8)
    self.assertEqual((off.refused, on.refused), ([], []))
    self.assertEqual(on.seq(E)[:7], [0, 0, 0, 0, 1, 5, 9])
    # ... and without the proof as well, the 4 on the engage frame is refused (the round-1 timing), and the back-off ends
    # the floor there
    NoGates = _broken("_eh_step_checked", "if since is None or (frame - since) < FCA11_EH_HB_WAIT_FRAMES:",
                      "if since is None:", more=(("if proof is None or proof < since:", "if False:"),))
    off, on = _Drive(eh=False, hb_ms=57.8), _Drive(cls=NoGates, hb_ms=57.8)
    for d in (off, on):
      d.engage(120)
    self.assertEqual(off.refused, [])
    self.assertEqual(on.refused, [(E, 4)])                           # the 4 on the engage frame: refused
    self.assertEqual(on.floor_refused, [(E, 4)])
    self.assertEqual(on.b.eh_engagements, 1)
    self.assertFalse(on.b._eh_armed)                                 # ... and the back-off ended the floor there

  def test_positive_control_round_one_floor_feeds_the_refusal_wall(self):
    # neither the wait, the proof nor the back-off (the round-1 floor): it re-opens at 4 after every refusal, and at a
    # late (89 ms) heartbeat the third consecutive refusal is the wall (fca11_unavailable) - the law alone never gets there
    Round1 = _round1()
    off, on = _Drive(eh=False, hb_ms=89.0), _Drive(cls=Round1, hb_ms=89.0)
    for d in (off, on):
      d.engage(120)
    self.assertGreaterEqual(len(on.refused), 3)
    self.assertGreater(len(on.unavailable), 0)
    self.assertEqual(off.unavailable, [])

  def test_already_engaged_when_longactive_rises_needs_no_wait(self):
    # CC.enabled (the heartbeat's `engaged`) true for E frames with longActive off - an override, or engaged before the
    # long half - then longActive rises at the standstill: the 11-frame wait has long run, so the floor starts on the
    # first send slot after the panda has accepted a frame of ours (D8: the law's own first one, +8, echoed at +9)
    def script(d):
      d.run(E, 0.0, 0.0, standstill=True, long_active=False, enabled=True)
      for k in range(60):
        d.step(_ramp(k), 0.0, standstill=True)
    off, on = _pair(script, hb_ms=89.0)
    self.assertEqual(off.seq(E)[:6], [0, 0, 0, 0, 1, 1])
    self.assertEqual(on.seq(E)[:13], [0, 0, 0, 0, 1, 5, 9, 13, 17, 21, 25, 29, 30])
    self.assertEqual(on.refused, [])

  def test_a_proof_from_the_previous_engagement_does_not_count(self):
    # D8: the proof belongs to THIS CC.enabled period, and a PASSIVE frame proves nothing (the panda takes it without the
    # heartbeat). Disengaged mid-hold (the interrupted episode owes its passive close), re-enabled 10 frames before
    # longActive returns (the 11-frame wait has nearly run), the heartbeat 130 ms late: the owed close goes out on the
    # longActive edge and is accepted at once, the law's own first frame (+8, 183.7 ms) is accepted too - and nothing of
    # the floor's goes out before that one is echoed back (a proof from the old engagement, or from the passive close,
    # would put a floor frame on +2, sent 123.7 ms after the edge: refused)
    def script(d):
      d.run(5, 0.0, 0.0, standstill=True, long_active=False, enabled=False)
      d.run(E - 5, 0.0, 0.0, standstill=True, long_active=False, enabled=True)   # the first heartbeat lands before E
      for k in range(60):
        d.step(_ramp(k), 0.0, standstill=True)                        # engaged at E: the floor at 30 (accepted, proven)
      d.run(10, 0.0, 0.0, standstill=True, long_active=False)         # disengaged (CC.enabled with it)
      d.run(10, 0.0, 0.0, standstill=True, long_active=False, enabled=True)
      for k in range(80):
        d.step(_ramp(k), 0.0, standstill=True)
    off, on = _pair(script, hb_ms=130.0)
    t_re = E + 80                                                     # longActive back (CC.enabled since E + 70)
    self.assertEqual(off.at.get(t_re), 0)                             # the owed passive close, on the longActive edge
    self.assertEqual((on.refused, off.refused, on.floor_refused), ([], [], []))
    self.assertEqual(min(f for f, lv in on.wire if f > t_re and lv > off.at.get(f, 0)), t_re + 10)   # after +8's echo
    self.assertEqual(on.b.eh_engagements, 2)                         # ... and the new engagement is served

  def test_no_echo_no_floor(self):
    # D8: without pandad's echo there is no proof the panda ever accepted a frame of ours: the floor never acts (today's
    # law, frame for frame) - it fails toward the law, never toward a guess
    off, on = _pair(lambda d: d.engage(300), echo=False)
    self.assertEqual(on.wire, off.wire)
    self.assertEqual(on.b.eh_engagements, 0)
    self.assertTrue(on.b._eh_latched)                                # latched, waiting for the proof

  def test_a_forwarded_camera_frame_proves_nothing(self):
    # D8: the panda FORWARDING the camera's own 0x38D comes back as src 128 too. An actuating one, at our own first level,
    # ahead of every echo while our first two frames are still refused (CC.enabled 5 frames ahead of longActive, the
    # heartbeat 160 ms late: the law's +8 and +10 refused, no wall) must not start the floor: only an echo that matches
    # one of OUR frames byte for byte is proof (a floor started on it would go out on +10 and be refused)
    foreign = bytearray(_real_camera_frame(alive=7))
    foreign[1] = 1                                                    # an actuating camera frame at our own first level
    off, on = _Drive(eh=False, hb_ms=160.0), _Drive(hb_ms=160.0)
    for d in (off, on):
      due = d.p.due
      d.p.due = lambda f, due=due: [(128, bytes(foreign))] + due(f)
      TestPandaSweep._script(5, 0)(d)
    self.assertEqual(off.refused, [(E + 8, 1), (E + 10, 1)])           # our own first two frames, refused
    self.assertEqual((on.refused, on.floor_refused, on.unavailable), (off.refused, [], []))
    # served from the first ACCEPTED frame of ours (the law's +12, sent 173.7 ms after the edge): the floor from +14
    self.assertEqual(min(f for f, lv in on.wire if lv > off.at.get(f, 0)), E + 14)

  def test_a_refusal_of_its_own_frame_ends_the_floor_for_the_engagement(self):
    # a frame of the floor's refused mid-hold (E + 40): it never sends again in this engagement, so it can never be the
    # 2nd or 3rd refusal of the wall; the next engage serves again
    def script(d):
      d.engage(80)
      d.run(10, 0.0, 0.0, standstill=True, long_active=False)
      for k in range(60):
        d.step(_ramp(k), 0.0, standstill=True)
    off, on = _pair(script, refuse=(E + 40,))
    self.assertEqual(on.refused, [(E + 40, HOLD)])
    self.assertEqual(on.unavailable, [])
    eng_frames = [f for f in range(E + 41, E + 80) if on.at.get(f, 0) > off.at.get(f, 0)]
    self.assertEqual(eng_frames, [])                                 # nothing of the floor's after its refused frame
    self.assertEqual(on.b.eh_engagements, 2)                         # ... and the next engage is served again
    t_re = E + 90
    self.assertEqual(_first(on, HOLD, since=t_re) - t_re, T30)

  def test_nothing_while_the_panda_is_refusing_the_law(self):
    # the law's own frames refused (a heartbeat later than the law's first frame): the floor waits for an accepted echo
    # before it adds anything, so a late heartbeat can only ever cost the law's own refusals (exactly OFF's)
    for hb in (90.0, 100.0, 105.0, 110.0):
      off, on = _pair(lambda d: d.engage(120), hb_ms=hb)
      self.assertEqual(on.refused, off.refused, hb)
      self.assertGreaterEqual(len(off.refused), 1, hb)              # the law's first frame (+8, 83.7 ms) is refused

  def test_no_floor_frame_while_a_refusal_cut_stands(self):
    # delta N2 / N9: the 0053 probation (5 refusals within the first 50 echoes of an engage) keeps `_refused_cut` set
    # while accepted echoes zero the streak. A heartbeat 170 ms late refuses the law's first five frames, so the floor -
    # latched, its heartbeat proven by the sixth, not yet on the wire - would be free to climb; it must add nothing
    # while the cut stands (here the law itself reaches 30 just as the cut clears, +0.9 s later)
    off, on = _Drive(eh=False, hb_ms=170.0), _Drive(hb_ms=170.0)
    for d in (off, on):
      d.run(E, 0.0, 0.0, standstill=True, long_active=False)
    cut = []
    for k in range(260):
      for d in (off, on):
        d.step(_ramp(k), 0.0, standstill=True)
      if on.b._refused_cut and not on.b._refused_streak and on.b._eh_proof_at is not None and on.b._eh_latched:
        cut.append(on.f - 1)
    self.assertEqual([f for f, _lv in off.refused[:6]], [E + 8, E + 10, E + 12, E + 14, E + 16])
    self.assertGreater(len(cut), 50)                                 # the cut stood, streak 0, latched and proven
    self.assertLess(off.at.get(cut[0] + cut[0] % 2, 0), HOLD - 20)    # with the law far below the hold
    self.assertEqual([f for f in cut if on.at.get(f, 0) != off.at.get(f, 0)], [])   # ... and the floor added nothing
    self.assertEqual(on.refused, off.refused)
    self.assertEqual(on.wire, off.wire)


# ---------------------------------------------------------------------------------------------------------------------
class TestPandaSweep(unittest.TestCase):
  """D8 / D10: the delta review's closed-loop sweep (its cl_synth.py) on this suite's panda (`_Panda`): an engage at a
  standstill under the planner's stopping ramp, CC.enabled rising with longActive or LEADING it by k = 5 / 10 / 12 frames
  (the D8a tail), both send phases, echoes 1 / 2 / 3 frames late, and the heartbeat at every distinct point from 0 to
  250 ms after the CC.enabled edge (a frame leaves 3.7 + 10 j ms after it, so one lag per 10 ms band is every outcome;
  plus 90.2 ms, the corpus max). Floor ON vs KILLED, each with its own panda and echo queue. The review's bar: no
  refusal wall the floor adds, at any heartbeat; no refused floor frame at <= 90.2 ms. Measured here, stronger: no
  refused floor frame at any heartbeat, and with 1-2 frame echoes (99.9986 % of the car's) the accepted 30 within the
  re-registered 0.30 s whenever the heartbeat is <= 90.2 ms."""

  LAGS = [0.0] + [5.0 + 10.0 * j for j in range(25)] + [90.2, 250.0]

  @staticmethod
  def _script(k, phase):
    def script(d):
      d.run(E + phase - k, 0.0, 0.0, standstill=True, long_active=False, enabled=False)
      d.run(k, 0.0, 0.0, standstill=True, long_active=False, enabled=True)
      for j in range(110):
        d.step(_ramp(j), 0.0, standstill=True)
    return script

  def test_sweep(self):
    runs = measured = 0
    for k in (0, 5, 10, 12):
      for phase in (0, 1):
        for lat in (1, 2, 3):
          for hb in self.LAGS:
            key = (k, phase, lat, hb)
            off, on = _pair(self._script(k, phase), hb_ms=hb, lat=lat)
            self.assertEqual(on.floor_refused, [], key)
            self.assertTrue(bool(off.unavailable) or not on.unavailable, key)       # no wall OFF does not have
            self.assertTrue(set(on.unavailable) <= set(off.unavailable), key)
            if hb <= 90.2:
              self.assertEqual(on.refused, off.refused, key)
              self.assertEqual(on.b.eh_engagements, 1, key)                         # ... and it served every one
              t_la = E + phase
              acc30 = min((f for f, lv in on.accepted.items() if lv >= HOLD and f >= t_la), default=None)
              self.assertIsNotNone(acc30, key)
              if lat <= 2:
                self.assertLessEqual(acc30 - t_la, BAR, key)
              measured += 1
            runs += 1
    self.assertEqual((runs, measured), (4 * 2 * 3 * len(self.LAGS), 4 * 2 * 3 * 11))

  def test_positive_control_the_round_two_step_is_refused(self):
    # this suite can see D8 (b): with the round-2 step rule (+4 over the car layer's belief of the wire, no proven
    # reference) the prob@20 case with 3-frame echoes steps over its own refused frame and the rate gate refuses that
    Round2 = _broken("_eh_step_checked", "top = self._eh_ref(now) + int(FCA11_EH_STEP_LSB)", "top = 99")
    refuse = {E + 20 + 4 * j + o for j in range(5) for o in (0, 1)}
    off, on = _Drive(eh=False, lat=3, refuse=refuse), _Drive(cls=Round2, lat=3, refuse=refuse)
    for d in (off, on):
      self._script(0, 0)(d)
    self.assertNotEqual([x for x in on.floor_refused if x[0] not in refuse], [])

  def test_every_echo_three_frames_late_holds_a_slot_per_step(self):
    # with a 3-frame echo the verdict on the last step is still out at the next send slot: the floor re-sends that level
    # and steps on the slot after (+4 over the level then confirmed). 1 and 2 frames (99.9986 % of the car's echoes):
    # the plain climb
    for lat, want in ((1, RISE), (2, RISE), (3, [0, 0, 0, 0, 1, 1, 5, 5, 9, 9, 13, 13, 17, 17, 21, 21, 25, 25, 29, 29, 30])):
      off, on = _pair(self._script(0, 0), lat=lat)
      self.assertEqual(on.seq(E)[:len(want)], want, lat)
      self.assertEqual((on.refused, off.refused), ([], []), lat)

  def test_a_lost_echo_costs_at_most_a_held_slot(self):
    # an echo that never arrives (the floor's 5 at +12): its frame stays without a verdict only until the next one of ours
    # comes back - that echo settles both (the older one is dropped with it), so the climb loses one send slot at most and
    # is the plain one after it; nothing refused
    off, on = _pair(self._script(0, 0), lose=(E + 12,))
    self.assertEqual(on.seq(E)[:16], [0, 0, 0, 0, 1, 1, 5, 5, 9, 13, 17, 21, 25, 29, 30, 30])
    self.assertEqual((on.refused, on.floor_refused), ([], []))
    for lat in (2, 3):
      off, on = _pair(self._script(0, 0), lat=lat, lose=(E + 12,))
      self.assertEqual((on.refused, on.floor_refused), ([], []), lat)
      self.assertLessEqual(_first(on, HOLD, since=E) - E, T30 + (16 if lat == 3 else 2), lat)

  def test_the_proven_reference_ages_out_with_the_pandas_stale_rule(self):
    # _eh_ref (delta-2 D12): the newest ACCEPTED level is the reference while it was sent less than 80 ms of CARD TIME ago
    # (the panda drops its own to 0 once our stream is 100 ms stale), lowered to any frame whose verdict is still out
    b, ms = _brake(), 1_000_000
    b._eh_ack, b._eh_tx = (100, 20, 1000 * ms), []
    self.assertEqual([b._eh_ref((1000 + dt) * ms) for dt in (0, 60, 79, 80, 200)], [20, 20, 20, 0, 0])
    b._eh_tx = [(102, b"x" * 8, 24, 1020 * ms), (104, b"y" * 8, 12, 1040 * ms)]
    self.assertEqual(b._eh_ref(1050 * ms), 12)
    b._eh_ack = None
    self.assertEqual(b._eh_ref(1050 * ms), 0)

  def _floor_rises_confirmed(self, off, on, key):
    """delta-2 D14 (X7): every RISE of the floor (ON above OFF and above its own previous slot) is at most +4 over the
    newest level of ours the panda had confirmed (an accepted echo delivered before that frame) if that one was sent less
    than 80 ms of card time before it - else at most +4 over 0 (the panda's reference after its 100 ms stale rule)"""
    prev = 0
    for f in range(0, on.f, fl.FCA11_SEND_EVERY):
      lv = on.at.get(f, 0)
      if lv > off.at.get(f, 0) and lv > prev:
        c = on.conf_at.get(f)
        ref = c[1] if c is not None and on.t_at[f] - c[2] < 80.0 else 0
        self.assertLessEqual(lv, ref + STEP, (key, f, lv, c, on.t_at[f]))
      prev = lv

  def test_a_card_stall_never_puts_a_refused_floor_frame_where_the_law_is_accepted(self):
    # delta-2 D12: a card stall of 85-150 ms while the floor climbs (engage +10..+34 frames) - the frame counter advances
    # by one, the panda's 100 ms stale rule runs in time and resets its reference to 0. The panda never refuses a frame of
    # ours on a frame where it does not refuse the law's (OFF), there is no wall OFF does not have, every rise is over a
    # level confirmed < 80 ms before, and the floor climbs to the hold again after it (round 3: its next frame was
    # refused and the floor was lost for the stop)
    n = 0
    for ms in (85.0, 100.0, 120.0, 150.0):
      for at in range(10, 36, 2):
        for lat in (1, 2, 3):
          key = (ms, at, lat)
          off, on = _pair(self._script(0, 0), lat=lat, stall={E + at: ms})
          self.assertEqual(sorted({f for f, _ in on.refused} - {f for f, _ in off.refused}), [], key)
          self.assertEqual(on.floor_refused, [], key)
          self.assertTrue(set(on.unavailable) <= set(off.unavailable), key)
          self.assertEqual(max(on.seq(E + at + 2)), HOLD, key)
          self._floor_rises_confirmed(off, on, key)
          n += 1
    self.assertEqual(n, 4 * 13 * 3)

  def test_positive_control_frame_aged_reference_is_refused_after_a_stall(self):
    # the stall test can see D12: with the reference aged in frames (a stall advances the counter by one) and no gap rule,
    # the floor steps over a level the stale panda no longer holds and is refused where the law is not
    Frames = _broken("_eh_step_checked", "    now = self._eh_now(CS, frame)\n",
                     "    now = int(frame) * 10_000_000\n",
                     more=(("if self._eh_last_tx is not None and now - self._eh_last_tx <= FCA11_EH_ACK_MAX_AGE_NS:",
                            "if True:"),))
    hits = 0
    for at in range(10, 36, 2):
      off, on = _Drive(eh=False, stall={E + at: 100.0}), _Drive(cls=Frames, stall={E + at: 100.0})
      for d in (off, on):
        self._script(0, 0)(d)
      hits += bool({f for f, _ in on.refused} - {f for f, _ in off.refused})
    self.assertGreater(hits, 0)

  @staticmethod
  def _lost_run(lat, n, v):
    """held at 30 (engaged at E), then the echoes of n consecutive send slots from E + 60 are lost - at the standstill
    (v 0) or in a creep (v > 0.08, the flag down)"""
    d = _Drive(lat=lat)
    d.run(E, 0.0, 0.0, standstill=True, long_active=False)
    for k in range(60):
      d.step(_ramp(k), 0.0, standstill=True)
    d.p.lose = {E + 60 + 2 * j for j in range(n)}
    for k in range(60):
      d.step(_ramp(60 + k), v, standstill=v == 0.0)
    return d

  def test_lost_echo_runs_never_release_the_hold(self):
    # delta-2 D13 (and X4): `top` caps a RISE only. A run of 2 / 3 / 5 lost echoes, with 1- and 3-frame echoes, at the
    # standstill or in a creep at 0.15 m/s: the hold stays 30 on every slot (round 3: 30 -> 4 for a slot at a standstill,
    # 30 -> 9 -> 7 in a creep - the 1d9 creep defect back for that creep) and nothing is refused
    for lat in (1, 3):
      for n in (2, 3, 5):
        for v in (0.0, 0.15):
          d = self._lost_run(lat, n, v)
          self.assertEqual(set(d.seq(E + 50, E + 120)), {HOLD}, (lat, n, v))
          self.assertEqual(d.refused, [], (lat, n, v))

  def test_positive_control_round_three_releases_on_lost_echoes(self):
    Round3 = _broken("_eh_step_checked", "      top = max(top, wire)\n", "      pass\n")
    released = []
    for lat, n, v in ((1, 3, 0.0), (3, 2, 0.0), (1, 5, 0.15)):
      d = _Drive(cls=Round3, lat=lat)
      d.run(E, 0.0, 0.0, standstill=True, long_active=False)
      for k in range(60):
        d.step(_ramp(k), 0.0, standstill=True)
      d.p.lose = {E + 60 + 2 * j for j in range(n)}
      for k in range(60):
        d.step(_ramp(60 + k), v, standstill=v == 0.0)
      released.append(min(d.seq(E + 50, E + 120)))
    self.assertTrue(all(lv < HOLD for lv in released), released)

  def test_a_rise_needs_a_level_confirmed_less_than_80_ms_ago(self):
    # delta-2 D14 (X7): the age rule, behaviourally. The floor holds 9 through a creep (no rise while moving), the echoes
    # of the creep's last n send slots are lost, then the car stops: its first rise waits for a confirmation sent < 80 ms
    # before (n = 3: the newest one is exactly 80 ms old at the stop - the floor holds one more slot)
    for lat in (1, 2, 3):
      for n in range(1, 7):
        def script(d, n=n):
          d.run(E, 0.0, 0.0, standstill=True, long_active=False)
          for k in range(16):
            d.step(_ramp(k), 0.0, standstill=True)
          if d.p is not None:
            d.p.lose = {E + 54 - 2 * j for j in range(n)}
          d.run(40, -0.3, 0.2, a_ego=0.2, standstill=False)
          d.run(60, -1.0, 0.0, standstill=True)
        off, on = _pair(script, lat=lat)
        self.assertEqual(min(on.seq(E + 16, E + 56)), on.seq(E + 14)[0], (lat, n))   # held through the creep
        self._floor_rises_confirmed(off, on, (lat, n))
        self.assertEqual((on.refused, max(on.seq(E + 56))), ([], HOLD), (lat, n))
    d = _Drive(lat=1)
    d.run(E, 0.0, 0.0, standstill=True, long_active=False)
    for k in range(16):
      d.step(_ramp(k), 0.0, standstill=True)
    d.p.lose = {E + 54 - 2 * j for j in range(3)}
    d.run(40, -0.3, 0.2, a_ego=0.2, standstill=False)
    d.run(60, -1.0, 0.0, standstill=True)
    self.assertEqual(d.seq(E + 56)[:3], [9, 13, 17])                   # n = 3, 1-frame echo: one held slot at the stop

  def test_a_one_frame_enabled_flicker_never_puts_a_refused_floor_frame_on_the_wire(self):
    # delta-2 D14 (X3, the reviewer's probe): CC.enabled drops for ONE frame mid-hold and comes back k frames before
    # longActive, pandad's heartbeat after the new edge 150 ms late: a proof from before the new edge must not count -
    # nothing of the floor's goes out before the panda has accepted an actuating frame of the NEW engagement (a proof
    # 1-3 frames old let the floor's 4 out at +2, refused, and the floor was lost for the stop)
    for k in (4, 6):
      for pre in (80, 81):
        d = _Drive()
        d.run(E, 0.0, 0.0, standstill=True, long_active=False)
        for j in range(pre):
          d.step(_ramp(j), 0.0, standstill=True)
        d.run(1, _ramp(80), 0.0, standstill=True, long_active=False, enabled=False)
        d.p.hb_ms = 150.0
        e2 = d.f
        d.run(k, _ramp(80), 0.0, standstill=True, long_active=False, enabled=True)
        for j in range(60):
          d.step(_ramp(81 + j), 0.0, standstill=True)
        self.assertEqual([x for x in d.floor_refused if x[0] >= e2], [], (k, pre))
        self.assertEqual(d.unavailable, [], (k, pre))
        self.assertEqual(max(d.seq(e2)), HOLD, (k, pre))

  def test_d8a_a_leading_enable_and_a_late_heartbeat(self):
    # the review's D8a case: CC.enabled 5 frames ahead of longActive, the heartbeat 160 ms late, echoes 2 frames late:
    # round 2 put its first frame on +6 - the first of three refusals, the wall OFF never reaches. Now: OFF's refusals,
    # no wall
    off, on = _pair(self._script(5, 0), hb_ms=160.0, lat=2)
    self.assertEqual(off.refused, [(E + 8, 1), (E + 10, 1)])
    self.assertEqual(on.refused, off.refused)
    self.assertEqual((off.unavailable, on.unavailable), ([], []))

  def test_d8b_a_late_echo_never_carries_a_step(self):
    # the review's D8b case: echoes 3 frames late with the heartbeat refusing the law's +8 frame (89-110 ms): round 2
    # stepped +4 over that refused frame before its echo came back and was refused too. Now nothing of the floor's is
    # ever refused, and it still serves
    for hb in (89.0, 95.0, 100.0, 105.0, 110.0):
      for phase in (0, 1):
        off, on = _pair(self._script(0, phase), hb_ms=hb, lat=3)
        self.assertEqual((on.floor_refused, on.refused), ([], off.refused), (hb, phase))
        self.assertEqual(max(on.seq(E + phase)), HOLD, (hb, phase))

  def test_a_refused_floor_frame_is_never_stepped_over(self):
    # the review's prob@20 (echo 3 frames late): the panda refuses the frames of every 4th send slot from E + 20. Round 2
    # sent +4 over its own refused frame before that refusal came back (and the rate gate refused that too): every
    # floor frame refused now is one of the injected ones
    refuse = {E + 20 + 4 * j + o for j in range(5) for o in (0, 1)}
    for lat in (1, 2, 3):
      off, on = _pair(self._script(0, 0), lat=lat, refuse=refuse)
      self.assertEqual([x for x in on.floor_refused if x[0] not in refuse], [], lat)
      self.assertLessEqual(len(on.floor_refused), 1, lat)            # ... and only the first: the back-off ends it


# ---------------------------------------------------------------------------------------------------------------------
class TestStopDemandGap(unittest.TestCase):
  """(e2) D2: a stop demand missing for fewer than 5 frames (raw ask <= 0) does not undo the hold; 5 frames do; a go,
  a pedal and every veto stay immediate."""

  @staticmethod
  def _standstill_gap(n, ask=0.0):
    def script(d):
      d.engage(40)                                                  # the floor at 30
      d.run(n, ask, 0.0, standstill=True)                           # n frames without a stop demand at the standstill
      for k in range(40, 100):
        d.step(_ramp(k), 0.0, standstill=True)
    return script

  @staticmethod
  def _creep_gap(n):
    def script(d):
      d.engage(40)
      d.run(10, -0.6, 0.2)                                          # creeping, flag down: the floor keeps 30
      d.run(n, 0.0, 0.2)                                            # n frames without a stop demand mid-creep
      d.run(40, -0.6, 0.2)
    return script

  def test_one_to_four_frames_keep_the_hold(self):
    for n in (1, 2, 3, 4):
      off, on = _pair(self._standstill_gap(n))
      self.assertEqual(set(on.seq(E + T30, E + 40 + n + 40)), {HOLD}, n)    # round 1: 30 30 5 9 ... (a sawtooth)
      off, on = _pair(self._creep_gap(n))
      self.assertEqual(set(on.seq(E + T30, E + 50 + n + 40)), {HOLD}, n)    # round 1: 30 -> 3, then the law's creep
      self.assertLess(min(off.seq(E + 40)), 8, n)                           # the law alone walks down there

  def test_five_frames_let_go(self):
    off, on = _pair(self._creep_gap(GAP))
    t = E + 50 + GAP - 1                                            # the 5th frame without a stop demand (a send slot)
    self.assertEqual(on.seq(E + T30, t), [HOLD] * len(on.seq(E + T30, t)))
    self.assertEqual(on.seq(t), off.seq(t))                         # the law's own from that frame on (no flag: no
    self.assertFalse(on.b._eh_latched)                              # re-latch while creeping)

  def test_a_go_inside_the_gap_is_immediate(self):
    def script(d):
      d.engage(40)
      d.run(2, 0.0, 0.0, standstill=True)
      d.run(100, 0.4, 0.0, standstill=True)
    off, on = _pair(script)
    t_go = E + 42
    self.assertEqual(on.seq(t_go), off.seq(t_go))
    self.assertFalse(on.b._eh_armed)

  def test_positive_control_no_debounce_drops_the_hold(self):
    Broken = _broken("_eh_watch", "if self._eh_gap >= FCA11_EH_GAP_FRAMES:", "if True:")
    off, on = _Drive(eh=False), _Drive(cls=Broken)
    for d in (off, on):
      self._creep_gap(1)(d)
    self.assertLess(min(on.seq(E + 50)), HOLD)                      # the round-1 drop: this suite can see D2


# ---------------------------------------------------------------------------------------------------------------------
def _floor_lines(info):
  """the floor's own carlog lines (the shared carlog also carries other layers' lines, e.g. 0074's build line)"""
  return [c.args[0] for c in info.call_args_list if c.args and "fca11 0070 " in c.args[0]]


class TestLog(unittest.TestCase):
  """(h3) D6: log only (carlog -> cloudlog on the car), rate limited; a failing log never changes a frame."""

  def test_construction_logs_the_mode_once(self):
    with unittest.mock.patch.object(fl.carlog, "info") as info:
      _brake()
    lines = _floor_lines(info)
    self.assertEqual(len(lines), 1)
    self.assertIn("engage-hold floor ON", lines[0])
    self.assertIn("absent", lines[0])
    with unittest.mock.patch.object(fl.carlog, "info") as info:
      _brake(eh=False)
    self.assertIn("engage-hold floor OFF", _floor_lines(info)[-1])
    self.assertIn("present", _floor_lines(info)[-1])
    with unittest.mock.patch.object(fl.carlog, "info") as info, unittest.mock.patch.object(fl, "FCA11_EH_ENABLED", False):
      _brake()
    self.assertIn("OFF: build switch False", _floor_lines(info)[-1])
    with unittest.mock.patch.object(fl.carlog, "info") as info:
      fl.Fca11LongBrake(structs.CarParams(), fl._shadow_core_params(), core=True)
      _brake(aff=False)
    self.assertEqual(_floor_lines(info), [])                        # no floor on those instances: no line

  def test_each_ended_engagement_is_logged_with_its_numbers(self):
    with unittest.mock.patch.object(fl.carlog, "info") as info:
      d = _Drive()
      d.engage(60)
      d.run(3, 0.0, 0.0, standstill=True, long_active=False)
    lines = _floor_lines(info)
    self.assertEqual(len(lines), 2)
    want = "fca11 0070 engage-hold floor engagement: 24 sent frames, max level 30, "
    want += "first frame 120 ms and 30 260 ms after the engage, ended: reset"
    self.assertEqual(lines[1], want)

  def test_rate_limited(self):
    with unittest.mock.patch.object(fl.carlog, "info") as info, unittest.mock.patch.object(fl, "FCA11_EH_LOG_MAX", 2):
      d = _Drive()
      d.run(E, 0.0, 0.0, standstill=True, long_active=False)
      for _ in range(4):
        for k in range(40):
          d.step(_ramp(k), 0.0, standstill=True)
        d.run(4, 0.0, 0.0, standstill=True, long_active=False)
    lines = _floor_lines(info)[1:]
    self.assertEqual(d.b.eh_engagements, 4)
    self.assertEqual(len(lines), 3)
    self.assertIn("suppressed", lines[2])

  @staticmethod
  def _red_light(d, frames, seed=7):
    """the delta review's probe_log.py: an engage, then `frames` at the red light with the standstill flag flickering
    at random (v 0 .. 0.08 m/s while it is down), the planner's mild stop ask throughout, then the stop ends"""
    rng = random.Random(seed)
    d.engage(40)
    f = 0
    while f < frames:
      n = rng.randint(1, 200)
      flag = rng.random() < 0.7
      d.run(n, -0.5, 0.0 if flag else rng.uniform(0.0, 0.08), standstill=flag)
      f += n
    d.run(3, 0.0, 0.0, standstill=True, long_active=False)

  @staticmethod
  def _folded(lines):
    return sum(int(m.group(1)) for m in (re.search(r"; (\d+) earlier engagements folded in", x) for x in lines) if m)

  def test_one_flickering_stop_cannot_spend_the_budget(self):
    # delta D11: 10 minutes at a red light after one engage, the flag flickering (the review measured 108 engagements
    # and the whole 60-line budget): the stop's first line at once, then at most one a minute; every engagement is in a
    # line or folded into one (or still pending at the end)
    d = _Drive()
    stamps = []
    with unittest.mock.patch.object(fl.carlog, "info", side_effect=lambda m, *a, **k: stamps.append((d.f, m))) as info:
      self._red_light(d, 60000)
    lines = [m for _f, m in stamps if "0070 engage-hold floor engagement:" in m]
    at = [f for f, m in stamps if "0070 engage-hold floor engagement:" in m]
    self.assertGreater(d.b.eh_engagements, 50)
    self.assertLessEqual(len(lines), 1 + 600 // 60)
    self.assertGreaterEqual(len(lines), 5)
    self.assertTrue(all(b - a >= 6000 for a, b in zip(at, at[1:], strict=False)), at)   # at most one a minute
    self.assertFalse(any("suppressed" in c.args[0] for c in info.call_args_list))
    self.assertIn("first frame 120 ms and 30 260 ms after the engage", lines[0])   # the engage's own numbers, at once
    self.assertEqual(len(lines) + self._folded(lines) + d.b._eh_log_fold["n"], d.b.eh_engagements)
    self.assertLess(d.b._eh_log_n, fl.FCA11_EH_LOG_MAX)

  def test_at_most_ten_lines_per_stop_and_the_next_stop_is_logged_again(self):
    # the per-stop cap (a 1-minute gap squeezed to 1 s here, so one simulated stop spans dozens of gaps), and the next
    # engage's first line is written at once again
    with unittest.mock.patch.object(fl.carlog, "info") as info, \
         unittest.mock.patch.object(fl, "FCA11_EH_LOG_GAP_FRAMES", 100):
      d = _Drive()
      self._red_light(d, 30000)
      n_first = len([c for c in info.call_args_list if "engagement:" in c.args[0]])
      d.engage(60)
      d.run(3, 0.0, 0.0, standstill=True, long_active=False)
    lines = [c.args[0] for c in info.call_args_list if "engagement:" in c.args[0]]
    self.assertEqual(n_first, fl.FCA11_EH_LOG_STOP_MAX)
    self.assertEqual(len(lines), fl.FCA11_EH_LOG_STOP_MAX + 1)
    self.assertIn("first frame 120 ms and 30 260 ms after the engage, ended: reset; ", lines[-1])   # + the fold

  def test_an_engagement_without_any_echo_logs_one_warning(self):
    # delta-2 D15: pandad not echoing our 0x38D - no proof ever, the floor waits and never acts (today's law), silently in
    # round 3. The end of an engagement in which the floor waited at its proof gate logs ONE warning per controller; with
    # echoes, none
    with unittest.mock.patch.object(fl.carlog, "warning") as warn:
      d = _Drive(echo=False)
      for _ in range(2):
        d.engage(60)
        d.run(3, 0.0, 0.0, standstill=True, long_active=False)
    self.assertEqual((d.b.eh_engagements, warn.call_count), (0, 1))
    self.assertIn("no echo of our 0x38D frames ever observed", warn.call_args.args[0])
    with unittest.mock.patch.object(fl.carlog, "warning") as warn:
      d = _Drive()
      d.engage(60)
      d.run(3, 0.0, 0.0, standstill=True, long_active=False)
    self.assertEqual((d.b.eh_engagements, warn.call_count), (1, 0))

  def test_echoes_that_come_after_the_floor_waited_for_them_log_no_warning(self):
    # D15, the other side: CC.enabled led longActive by E frames (the wait was over at the engage), so the floor waited at
    # its proof gate before ANY echo of ours had come (the law's first actuating frame, echoed 1-3 frames later); then the
    # echoes came and it served the stop. Echoes were observed: no warning at this engagement's end, nor at a later one's
    for lat in (1, 3):
      with unittest.mock.patch.object(fl.carlog, "warning") as warn:
        d = _Drive(lat=lat)
        for _ in range(2):
          d.run(E, 0.0, 0.0, standstill=True, long_active=False, enabled=True)
          for k in range(60):
            d.step(_ramp(k), 0.0, standstill=True)
          d.run(3, 0.0, 0.0, standstill=True, long_active=False)
      self.assertEqual((d.b.eh_engagements, max(d.seq(E, E + 60)), warn.call_count), (2, HOLD, 0), lat)

  def test_a_failing_log_never_changes_a_frame(self):
    def script(d):
      d.engage(60)
      d.run(10, 0.0, 0.0, standstill=True, long_active=False)
      for k in range(60):
        d.step(_ramp(k), 0.0, standstill=True)
    ref = _Drive()
    script(ref)
    with unittest.mock.patch.object(fl.carlog, "info", side_effect=RuntimeError("log down")):
      d = _Drive()
      script(d)
    self.assertEqual(d.wire, ref.wire)
    self.assertEqual((d.b.eh_faults, d.b.eh_engagements), (0, 2))


# ---------------------------------------------------------------------------------------------------------------------
class TestBrakeNowHoldLost(unittest.TestCase):
  """(k2) D7, intended: the floor keeps >= 8 LSB through a creep, so a car it holds that still rolls past 2 km/h with no
  driver input raises the red BRAKE NOW ("hold lost") - the alert's own definition. The law alone walked below 8 first
  and stayed silent. Nothing fires below 2 km/h."""

  @staticmethod
  def _creep(eh, vmax):
    d = _Drive(eh=eh)
    d.run(E, 0.0, 0.0, standstill=True, long_active=False)
    for k in range(30):
      d.step(_ramp(k), 0.0, standstill=True)
    n, why = 0, set()
    for k in range(80):
      d.step(-1.0, min(vmax, 0.1 + 0.01 * k), a_ego=0.3)
      n += bool(d.b.brake_now)
      if d.b.brake_now:
        why.add(d.b.brake_now_reason)
    return n, why

  def test_a_creep_past_2_kph_under_the_floor_raises_brake_now(self):
    for vmax in (0.6, 0.8):
      self.assertEqual(self._creep(False, vmax), (0, set()), vmax)
      n, why = self._creep(True, vmax)
      self.assertGreater(n, 0, vmax)
      self.assertEqual(why, {"hold_lost"}, vmax)

  def test_nothing_below_2_kph(self):
    for vmax in (0.45, 0.55):
      self.assertEqual(self._creep(True, vmax), (0, set()), vmax)


# ---------------------------------------------------------------------------------------------------------------------
# (l) randomised two-mode lockstep property test, stated in INPUT terms, with positive controls
def _gen_inputs(rng, n=6000):
  """A random but car-shaped stream: engages at a standstill (stopping ramps, mild asks, the planner going, an ask
  dithering through zero), flag flicker and creeps, creeps that become a drive and stop again, approaches from speed,
  longActive drops; a share of the episodes is NOISY (driver gas / brake taps, gear, camera dropouts)."""
  seq = []
  while len(seq) < n:
    ep = []
    kind = rng.random()
    if kind < 0.45:                                       # engage at a standstill, then hold / flicker / go
      for _ in range(rng.randint(3, 30)):
        ep.append(dict(accel=0.0, v=0.0, ss=True, la=False))
      go_at = rng.choice((None, None, rng.randint(5, 400)))
      ramp = rng.random() < 0.7
      flat = rng.uniform(-2.0, -0.05)
      gap_left = 0
      for k in range(rng.randint(30, 600)):
        a = _ramp(k) if ramp else flat
        if go_at is not None and k >= go_at:
          a = rng.uniform(0.05, 0.8)
        if rng.random() < 0.01:
          a = rng.choice((0.0, rng.uniform(-0.05, 0.05)))
        if gap_left == 0 and rng.random() < 0.008:
          gap_left = rng.randint(1, 7)                    # D2: a stop-demand gap of 1-7 frames (ask exactly 0.0)
        if gap_left and (go_at is None or k < go_at):
          a = 0.0
          gap_left -= 1
        if rng.random() < 0.06:
          ep.append(dict(accel=a, v=rng.uniform(0.105, 0.49), ss=False, la=True))
        else:
          vv = rng.choice((0.0, 0.0, 0.01, rng.uniform(0.0, 0.1)))
          ep.append(dict(accel=a, v=vv, ss=vv < 0.104 and rng.random() < 0.97, la=True))
      if rng.random() < 0.25:                             # D3: the held car then rolls away under the stop demand
        v = 0.1
        for _ in range(rng.randint(30, 90)):
          v = min(1.2, v + rng.uniform(0.0, 0.03))
          ep.append(dict(accel=rng.uniform(-1.5, -0.4), v=v, ss=False, la=True))
    elif kind < 0.6:                                      # a creep that becomes a drive, then a stop under openpilot
      v = rng.uniform(0.0, 0.3)
      for _ in range(rng.randint(20, 120)):
        v = min(3.0, v + rng.uniform(0.0, 0.05))
        ep.append(dict(accel=rng.uniform(-0.6, 0.6), v=v, ss=v < 0.104, la=True))
      while v > 0.0:
        v = max(0.0, v - rng.uniform(0.005, 0.03))
        ep.append(dict(accel=rng.uniform(-1.5, -0.3), v=v, ss=v < 0.104 and rng.random() < 0.9, la=True))
      for _ in range(rng.randint(20, 300)):
        slip = rng.random() < 0.03
        vv = rng.uniform(0.105, 0.3) if slip else 0.0
        ep.append(dict(accel=rng.choice((-2.0, -2.0, -0.85, rng.uniform(-2.0, 0.2))), v=vv, ss=not slip, la=True))
    elif kind < 0.8:                                      # an approach from speed (a normal stop), hold, launch
      v = rng.uniform(1.0, 6.0)
      while v > 0.0:
        v = max(0.0, v - rng.uniform(0.005, 0.03))
        ep.append(dict(accel=rng.uniform(-1.5, -0.3), v=v, ss=v < 0.104 and rng.random() < 0.9, la=True))
      for _ in range(rng.randint(20, 400)):
        slip = rng.random() < 0.02
        ep.append(dict(accel=-2.0, v=rng.uniform(0.105, 0.3) if slip else 0.0, ss=not slip, la=True))
      for _ in range(rng.randint(5, 100)):
        v = min(8.0, v + rng.uniform(0.0, 0.05))
        ep.append(dict(accel=rng.uniform(0.05, 1.0), v=v, ss=v < 0.104, la=True))
    else:                                                 # rolling at any speed with any ask, longActive drops
      for _ in range(rng.randint(5, 100)):
        v = rng.uniform(0.0, 3.0)
        ep.append(dict(accel=rng.uniform(-2.0, 1.0), v=v, ss=v < 0.104 and rng.random() < 0.8,
                       la=rng.random() > 0.05))
    noisy = rng.random() < 0.35
    for s in ep:
      s["gas"] = noisy and rng.random() < 0.01
      s["brake"] = noisy and rng.random() < 0.005
      s["gear"] = P if (noisy and rng.random() < 0.003) else D
      s["cam"] = not (noisy and rng.random() < 0.005)
    seq += ep
  return seq[:n]


def _check(seq, cls=fl.Fca11LongBrake, hb_ms=None, lat=1, **cp):
  """Run seq through OFF (killed) and ON (cls) in lockstep; return (violations, engagements). Per 50 Hz send slot (0 =
  nothing of ours sent), in INPUT terms:
    I1 ON >= OFF, except the one slot that carries the passive close frame (0) of an episode the floor had open when a
       veto or an unlatch event since the previous slot ended it (the law alone had none open, so it owes none)
    I2 ON <= 30 whenever ON != OFF          I3 ON <= the previous ON + 4 (panda gate)
    I4 ON == OFF once, since longActive was last off, the planner asked to move (> 0) or the driver pressed a pedal
    I5 once, since then, the car moved >= 0.5 m/s under longActive (a stop openpilot drove into: the clamp's and Firm
       Hold's, untouched), ON != OFF only as the D3 walk-down: continuing a floor that was on the wire the slot before,
       never rising, at most 3 down per slot, ending within 100 slots
    I6 ON == OFF on a slot with driver input, gear != D, no camera or longActive off, or once the stop demand has been
       missing (bn <= 0) for 5 frames in a row (D2) - the walk-down excepted for the missing demand only
    I7 ON != OFF and above the previous ON only on a slot with v <= 0.08 (no rise while moving; the flag is not needed)
    I8 once the floor has held 30 it stays >= 30 on every slot until an unlatch event (a 5-frame missing stop demand, a
       positive ask, a pedal, >= 0.5 m/s, longActive off, gear, a camera dropout): a flag flicker, a creep or a 1-4 frame
       gap in the stop demand never lowers it
    I9 (D1) ON never above OFF in the first 11 frames after longActive (= CC.enabled here) rose
    R  (the panda in the loop, `_Panda`: a heartbeat hb_ms late at every engage, echoes lat frames late, its +4 rate
       gate) the panda refuses exactly OFF's frames - never one of the floor's - and the refusal wall
       (fca11_unavailable) sets on no frame OFF's does not"""
  off, on = _Drive(eh=False, hb_ms=hb_ms, lat=lat, **cp), _Drive(cls=cls, hb_ms=hb_ms, lat=lat, **cp)
  bad = []
  prev_on = 0
  stopped_by = None        # since longActive was last off: "go" (a positive ask / a pedal) or "motion" (>= 0.5 m/s)
  held30 = False
  event = False            # an unlatch / veto event since the previous send slot (I1's one excused slot)
  gap = 0                  # consecutive frames without a stop demand
  en_since = None          # the longActive (= CC.enabled) rising edge
  prev_diff = False        # ON != OFF on the previous send slot
  walk = 0                 # send slots of the current walk-down
  for i, s in enumerate(seq):
    kw = dict(standstill=s["ss"], gas=s["gas"], brake=s["brake"], gear=s["gear"], long_active=s["la"], cam_ok=s["cam"])
    a = off.step(s["accel"], s["v"], **kw)
    b = on.step(s["accel"], s["v"], **kw)
    bn = fl.fca11_cont_brake_need(max(0.0, -s["accel"]), max(0.0, s["v"]))
    if not s["la"]:
      stopped_by, gap, en_since = None, 0, None
    else:
      en_since = i if en_since is None else en_since
      if s["accel"] > 0.0 or s["gas"] or s["brake"]:
        stopped_by = "go"
      elif s["v"] >= REARM_V and stopped_by is None:
        stopped_by = "motion"
      gap = gap + 1 if bn <= 0.0 else 0
    hard = (not s["la"]) or s["accel"] > 0.0 or s["gas"] or s["brake"] or s["gear"] != D or not s["cam"]
    if hard or gap >= GAP or s["v"] >= REARM_V:
      held30 = False
      event = True
    if i % fl.FCA11_SEND_EVERY:
      if a is not None or b is not None:
        bad.append((i, "a send off the 50 Hz slot", a, b))
      continue
    a, b = a or 0, b or 0
    walking = stopped_by == "motion" and not hard and prev_diff and b <= prev_on and prev_on - b <= DOWN
    walk = walk + 1 if (walking and b != a) else 0
    if b < a and not (event and b == 0):
      bad.append((i, "I1 ON below OFF", a, b))
    event = False
    if b != a and b > HOLD:
      bad.append((i, "I2 above the hold", a, b))
    if b > prev_on + STEP:
      bad.append((i, "I3 faster than +4", prev_on, b))
    if b != a and stopped_by == "go":
      bad.append((i, "I4 acted after a go or a pedal since the engage", a, b))
    if b != a and stopped_by == "motion" and not walking:
      bad.append((i, "I5 acted after motion (not a walk-down)", a, b))
    if walk > 100:
      bad.append((i, "I5 a walk-down longer than 100 slots", a, b))
    if b != a and (hard or (gap >= GAP and not walking)):
      bad.append((i, "I6 acted on an unlatch frame", a, b))
    if b != a and b > prev_on and not s["v"] <= RISE_V:
      bad.append((i, "I7 rose without the standstill trigger", prev_on, b))
    if held30 and b < HOLD:
      bad.append((i, "I8 the hold dropped under the floor", prev_on, b))
    if b > a and en_since is not None and i - en_since < HB_WAIT:
      bad.append((i, "I9 a floor frame before the heartbeat wait", a, b))
    if b == HOLD and b != a:
      held30 = True
    prev_on = b
    prev_diff = b != a
  if on.refused != off.refused:
    bad.append((None, "R the floor changed the refused frames", off.refused[:5], on.refused[:5]))
  if on.floor_refused:
    bad.append((None, "R a floor frame was refused", on.floor_refused[:5]))
  if not set(on.unavailable) <= set(off.unavailable):
    bad.append((None, "R the refusal wall set where OFF's did not", off.unavailable[:5], on.unavailable[:5]))
  return bad, on.b.eh_engagements


def _round1():
  """the round-1 floor (positive control): no heartbeat wait, no proof of an accepted frame, no refusal back-off, every
  step +4 over the car layer's belief of the wire"""
  return _broken("_eh_step_checked", "if self._refused_streak or self._refused_cut:", "if False:",
                 more=(("if since is None or (frame - since) < FCA11_EH_HB_WAIT_FRAMES:", "if since is None:"),
                       ("if proof is None or proof < since:", "if False:"),
                       ("top = self._eh_ref(now) + int(FCA11_EH_STEP_LSB)", "top = 99")))


def _broken(method, old, new, more=()):
  """A copy of one floor method with one piece changed - or several: `more` = further (old, new) pairs (the positive
  controls). The copy runs in a snapshot of the module's globals, so patch module constants through `old`/`new`."""
  src = inspect.getsource(getattr(fl.Fca11LongBrake, method))
  for o, n in ((old, new), *more):
    assert src.count(o) == 1, o
    src = src.replace(o, n)
  src = "\n".join(line[2:] if line.startswith("  ") else line for line in src.splitlines())
  ns = dict(fl.__dict__)
  exec(compile(src, "<broken>", "exec"), ns)

  class Broken(fl.Fca11LongBrake):
    pass
  setattr(Broken, method, ns[method])
  return Broken


# the car's settings, and the bare law (no clamp, no strong hold): a normal stop then has nothing that already does +4
CONFIGS = (dict(clamp=True, sh=1), dict(clamp=False, sh=0))


class TestPropertyTwoMode(unittest.TestCase):

  def test_random_streams(self):
    total = 0
    for seed in range(30):
      bad, n = _check(_gen_inputs(random.Random(seed)), **CONFIGS[seed % 2])
      self.assertEqual(bad[:5], [], seed)
      total += n
    self.assertGreater(total, 30, "the generator must actually exercise the floor")

  def test_random_streams_with_a_late_heartbeat(self):
    # D1: the panda refusing every actuating frame for hb ms after every engage (the measured p50 / the max / beyond)
    total = 0
    for seed, hb in zip(range(30, 39), (45.0, 89.0, 100.0) * 3, strict=True):
      bad, n = _check(_gen_inputs(random.Random(seed)), hb_ms=hb, **CONFIGS[seed % 2])
      self.assertEqual(bad[:5], [], (seed, hb))
      total += n
    self.assertGreater(total, 5)

  def _hits(self, Broken, tag, seeds=20, hb_ms=None, lat=1):
    hits = [b for s in range(seeds)
            for b in _check(_gen_inputs(random.Random(s)), cls=Broken, hb_ms=hb_ms, lat=lat, **CONFIGS[s % 2])[0]]
    self.assertTrue(any(tag in b[1] for b in hits), hits[:5])

  def test_positive_control_acts_after_a_normal_approach(self):
    self._hits(_broken("_eh_watch", "      elif v >= FCA11_EH_REARM_V_MPS:\n", "      elif False:\n"), "I5")

  def test_positive_control_rises_on_a_moving_car(self):
    self._hits(_broken("_eh_step_checked",
                       "if float(CS.out.vEgo) <= FCA11_EH_V_MPS:", "if True:"), "I7")

  def test_positive_control_ignores_the_stop_demand(self):
    self._hits(_broken("_eh_watch", "      elif fca11_cont_brake_need(max(0.0, -float(accel)), v) > 0.0:\n",
                       "      elif True:\n"), "I6")

  def test_positive_control_latch_keyed_on_the_per_frame_flag(self):
    # the 1d9 defect: the hold follows the per-frame standstill flag, so a flicker lowers it
    self._hits(_broken("_eh_watch", 'if bool(getattr(CS.out, "standstill", False)):\n          self._eh_latched = True',
                       'self._eh_latched = bool(getattr(CS.out, "standstill", False))'), "I8")

  def test_positive_control_above_the_hold(self):
    self._hits(_broken("_eh_step_checked", "hold = min(int(FCA11_CONT_CEIL_LSB), int(fca11_standstill_hold_lsb()))",
                       "hold = 40"), "I2")

  def test_positive_control_no_heartbeat_wait(self):
    self._hits(_broken("_eh_step_checked", "if since is None or (frame - since) < FCA11_EH_HB_WAIT_FRAMES:",
                       "if False:"), "I9", seeds=6)

  def test_positive_control_no_debounce(self):
    self._hits(_broken("_eh_watch", "if self._eh_gap >= FCA11_EH_GAP_FRAMES:", "if True:"), "I8")

  def test_positive_control_floor_frames_while_refused(self):
    self._hits(_broken("_eh_step_checked", "if since is None or (frame - since) < FCA11_EH_HB_WAIT_FRAMES:",
                       "if since is None:", more=(("if proof is None or proof < since:", "if False:"),)),
               "R a floor frame was refused", seeds=6, hb_ms=89.0)


if __name__ == "__main__":
  unittest.main()

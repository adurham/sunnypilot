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
rises from the level on the wire: 30 at +26 frames (0.26 s; the bar is re-registered at 0.30 s). The harness models that
panda (`_Drive(hb_ms=...)`, `TestLoggedD9._replay(hb_ms=...)`): a refused frame is echoed back as refused, which is what
the round-1 suite never did.

  (a) wiring: ON by default on the continuous-law instance only; the kill file and the build switch turn it off; the
      kill file is read once, when the controller is built
  (b) OFF (kill file) is byte-identical to the law without the floor, and no floor state moves
  (c) ON at an engage at a standstill: nothing of the floor's for 11 frames, then from the law's own level +4 per sent
      frame: 5 9 13 17 21 25 29 30 (30 at +26 frames, the bar is 30); never above 30, never above the last sent + 4,
      never below the law; retires without a step when the law arrives
  (c2) D1 the heartbeat: a simulated panda refusing actuating frames until its heartbeat (0-100 ms) never refuses a floor
      frame, never sets fca11_unavailable, and the accepted 30 comes at <= +26 frames; already engaged (CC.enabled) when
      longActive rises, the floor needs no wait; a refusal while it is on the wire ends it for that engagement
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
      limited; a log failure never changes a frame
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
import os
import random
import struct
import tempfile
import unittest
import unittest.mock
from types import SimpleNamespace

from opendbc.car import structs
import opendbc.sunnypilot.car.hyundai.fca11_long as fl
from opendbc.sunnypilot.car.hyundai.tests import fca11_eh_d9_vectors as V
from opendbc.sunnypilot.car.hyundai.tests.test_fca11_long import _CS, _cam, _real_camera_frame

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


class _Drive:
  """Feeds one input frame at a time; records every SENT 0x38D level and the pedal-side gas_hold per frame.

  CC.enabled follows longActive unless given (an engage raises both, as openpilot does - the panda's heartbeat clock).
  hb_ms (D1): None = no echo is fed (the original harness); a number = a simulated PANDA that echoes every frame back
  through observe_echo, REFUSING (src 192) an actuating one sent before its heartbeat says engaged - `hb_ms` after the
  CC.enabled edge, a frame sent at (frame - edge) * 10 + 3.7 ms (the reviewer's timing: route 1d9's first send left
  3.7 ms after its longActive frame) - and accepting (src 128) everything else. `refuse` = frames on which that panda
  refuses whatever actuating frame we send (an injected refusal; it implies the echo model, with hb_ms 0 if unset)."""

  def __init__(self, eh=True, cls=fl.Fca11LongBrake, hb_ms=None, refuse=(), **kw):
    self.b = _brake(eh, cls, **kw)
    self.f = 0
    self.wire = []          # (frame, level) for every SENT 0x38D
    self.at = {}            # frame -> level SENT on it
    self.gh = []            # (frame, level on the wire, gas_hold) for every controller frame
    self.refuse = set(refuse)
    self.hb_ms = 0.0 if (hb_ms is None and self.refuse) else hb_ms
    self.prev = []          # last frame's sends as the panda echoed them
    self.en_since = None    # the CC.enabled edge frame
    self.refused = []       # (frame, level) of every actuating frame the simulated panda refused
    self.accepted = {}      # frame -> level of every frame the simulated panda accepted
    self.unavailable = []   # frames with fca11_unavailable set (the refusal wall surfaced)

  def step(self, accel, v, a_ego=0.0, standstill=False, gas=False, brake=False, gear=D, long_active=True, cam_ok=True,
           ack=True, enabled=None, lead=None):
    enabled = long_active if enabled is None else enabled
    if enabled and self.en_since is None:
      self.en_since = self.f
    elif not enabled:
      self.en_since = None
    cs = _CS(v_ego=v, cam=_cam() if cam_ok else None, a_ego=a_ego, gear=gear, brake=brake, gas=gas)
    cs.out.standstill = standstill
    cs.fca11_lead_drel_m = cs.fca11_lead_vrel_mps = cs.fca11_lead_one = None
    if lead is not None:
      cs.fca11_lead_drel_m, cs.fca11_lead_vrel_mps = lead      # (dRel m, vRel m/s): what _closing_demand reads
    cs.fca11_esc_ack = ack
    cs.fca11_esc_standstill = standstill
    cs.fca11_wheel_max_kph = v * 3.6           # the hold countdown's dead-stop rule reads it (the replay harness's value)
    if self.hb_ms is not None:
      self.b.observe_echo(self.prev)
    out = None
    prev = []
    for s in self.b.update(_cc(accel, long_active, enabled), cs, self.f, STD):
      dat = bytes(s.dat)
      out = fl._get_bits(s.dat, 8, 8)
      self.wire.append((self.f, out))
      self.at[self.f] = out
      if self.hb_ms is not None:
        late = self.en_since is None or (self.f - self.en_since) * 10.0 + 3.7 < self.hb_ms
        refused = _actuating(dat) and (late or self.f in self.refuse)
        prev.append((192 if refused else 128, dat))
        if refused:
          self.refused.append((self.f, out))
        else:
          self.accepted[self.f] = out
    self.prev = prev
    if self.b.fca11_unavailable:
      self.unavailable.append(self.f)
    last = self.wire[-1] if self.wire else (-10, 0)
    self.gh.append((self.f, last[1] if self.f - last[0] < fl.FCA11_SEND_EVERY else 0, bool(self.b.gas_hold)))
    self.f += 1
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
    a pedal frame with any non-zero GAS byte (0-3) within 100 ms of an actuating 0x38D - hyundai.h l.1412-1416)."""
    from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _Fca11CS, _fca11_cam_frame
    CI = self._ci(eh)
    self.assertEqual(CI.CC.fca11_brake.eh_on, eh)
    pedal, lv, overlap, last_act = [], {}, [], -10 ** 9
    for f, st in enumerate(script):
      accel, v, ss, la = st[:4]
      cs = _Fca11CS(v_ego=v, cam=(0, _fca11_cam_frame(alive=f % 16)), gas=bool(st[4]) if len(st) > 4 else False)
      cs.out.standstill = ss
      cs.out.aEgo = 0.0
      sends = CI.CC.create_gas_command(_cc(accel, la, la), cs, f, STD)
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

  def _replay(self, eh, cls=fl.Fca11LongBrake, hb_ms=None, stats=None):
    """hb_ms (D1): the panda's heartbeat gate - an actuating frame sent before it lands (row 24 = the engage is sent
    3.7 ms after its longActive frame, every row 10 ms later) is echoed REFUSED (src 192); `stats` (a dict) collects the
    refused rows and the rows with fca11_unavailable set."""
    b = _brake(eh, cls)
    c = self.cols
    sent, gh, prev = {}, [], []
    if stats is not None:
      stats.update(refused=[], unavailable=[])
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
      b.ingest_camera(cs, frame)
      b.observe_echo(prev)
      sends = b.update(cc, cs, frame, STD)
      late = hb_ms is not None and i >= self.ENGAGE and (i - self.ENGAGE) * 10.0 + 3.7 < hb_ms
      prev = [(192 if late and _actuating(bytes(s.dat)) else 128, bytes(s.dat)) for s in sends]
      for s in sends:
        if s.address == fl.FCA11_ADDR:
          sent[i] = int(s.dat[1])
          if stats is not None and late and _actuating(bytes(s.dat)):
            stats["refused"].append((i, sent[i]))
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
    # the closed-loop test above can see D1: without the heartbeat wait (a 4 on the engage frame) the floor's first
    # frame IS refused at the measured 57.8 ms (and the refusal back-off then ends it: 1 refused frame) ...
    s_off, s_on = {}, {}
    with unittest.mock.patch.object(fl, "FCA11_EH_HB_WAIT_FRAMES", 0):
      self._replay(eh=False, hb_ms=57.8, stats=s_off)
      self._replay(eh=True, hb_ms=57.8, stats=s_on)
    self.assertEqual(s_off["refused"], [])
    self.assertEqual(s_on["refused"], [(self.ENGAGE, 4)])
    # ... and without the back-off too (the round-1 floor) it re-opens at 4 after every refusal: >= 2 refused at
    # 57.8 ms, and at a late (89 ms) heartbeat the third refusal is the wall - fca11_unavailable, which the law alone
    # never reaches on this engage
    Round1 = _broken("_eh_step_checked", "if self._refused_streak or self._refused_cut:", "if False:",
                     more=(("if since is None or (frame - since) < FCA11_EH_HB_WAIT_FRAMES:", "if False:"),))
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
    with unittest.mock.patch.object(fl, "FCA11_EH_HB_WAIT_FRAMES", 0):
      off, on = _pair(lambda d: d.engage(120), hb_ms=57.8)
    self.assertEqual(off.refused, [])
    self.assertEqual(on.refused, [(E, 4)])                           # the 4 on the engage frame: refused
    self.assertEqual(on.b.eh_engagements, 1)
    self.assertFalse(on.b._eh_armed)                                 # ... and the back-off ended the floor there

  def test_positive_control_round_one_floor_feeds_the_refusal_wall(self):
    # neither the wait nor the back-off (the round-1 floor): it re-opens at 4 after every refusal, and at a late (89 ms)
    # heartbeat the third consecutive refusal is the wall (fca11_unavailable) - the law alone never gets there
    Round1 = _broken("_eh_step_checked", "if self._refused_streak or self._refused_cut:", "if False:",
                     more=(("if since is None or (frame - since) < FCA11_EH_HB_WAIT_FRAMES:", "if False:"),))
    off, on = _Drive(eh=False, hb_ms=89.0), _Drive(cls=Round1, hb_ms=89.0)
    for d in (off, on):
      d.engage(120)
    self.assertGreaterEqual(len(on.refused), 3)
    self.assertGreater(len(on.unavailable), 0)
    self.assertEqual(off.unavailable, [])

  def test_already_engaged_when_longactive_rises_needs_no_wait(self):
    # CC.enabled (the heartbeat's `engaged`) true for E frames with longActive off - an override, or engaged before the
    # long half - then longActive rises at the standstill: the panda already accepts, so the floor starts at once
    def script(d):
      d.run(E, 0.0, 0.0, standstill=True, long_active=False, enabled=True)
      for k in range(60):
        d.step(_ramp(k), 0.0, standstill=True)
    off, on = _pair(script, hb_ms=89.0)
    self.assertEqual(on.seq(E)[:8], [4, 8, 12, 16, 20, 24, 28, 30])
    self.assertEqual(on.refused, [])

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
class TestLog(unittest.TestCase):
  """(h3) D6: log only (carlog -> cloudlog on the car), rate limited; a failing log never changes a frame."""

  def test_construction_logs_the_mode_once(self):
    with unittest.mock.patch.object(fl.carlog, "info") as info:
      _brake()
    self.assertEqual(info.call_count, 1)
    self.assertIn("engage-hold floor ON", info.call_args.args[0])
    self.assertIn("absent", info.call_args.args[0])
    with unittest.mock.patch.object(fl.carlog, "info") as info:
      _brake(eh=False)
    self.assertIn("engage-hold floor OFF", info.call_args.args[0])
    self.assertIn("present", info.call_args.args[0])
    with unittest.mock.patch.object(fl.carlog, "info") as info, unittest.mock.patch.object(fl, "FCA11_EH_ENABLED", False):
      _brake()
    self.assertIn("OFF: build switch False", info.call_args.args[0])
    with unittest.mock.patch.object(fl.carlog, "info") as info:
      fl.Fca11LongBrake(structs.CarParams(), fl._shadow_core_params(), core=True)
      _brake(aff=False)
    self.assertEqual(info.call_count, 0)                            # no floor on those instances: no line

  def test_each_ended_engagement_is_logged_with_its_numbers(self):
    with unittest.mock.patch.object(fl.carlog, "info") as info:
      d = _Drive()
      d.engage(60)
      d.run(3, 0.0, 0.0, standstill=True, long_active=False)
    lines = [c.args[0] for c in info.call_args_list]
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
    lines = [c.args[0] for c in info.call_args_list][1:]
    self.assertEqual(d.b.eh_engagements, 4)
    self.assertEqual(len(lines), 3)
    self.assertIn("suppressed", lines[2])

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


def _check(seq, cls=fl.Fca11LongBrake, hb_ms=None, **cp):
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
    R  (with hb_ms, a late heartbeat at every engage) the panda refuses exactly OFF's frames, and the refusal wall
       (fca11_unavailable) sets on no frame OFF's does not"""
  off, on = _Drive(eh=False, hb_ms=hb_ms, **cp), _Drive(cls=cls, hb_ms=hb_ms, **cp)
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
  if hb_ms is not None:
    if on.refused != off.refused:
      bad.append((None, "R the floor changed the refused frames", off.refused[:5], on.refused[:5]))
    if not set(on.unavailable) <= set(off.unavailable):
      bad.append((None, "R the refusal wall set where OFF's did not", off.unavailable[:5], on.unavailable[:5]))
  return bad, on.b.eh_engagements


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

  def _hits(self, Broken, tag, seeds=20, hb_ms=None):
    hits = [b for s in range(seeds)
            for b in _check(_gen_inputs(random.Random(s)), cls=Broken, hb_ms=hb_ms, **CONFIGS[s % 2])[0]]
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
                       "if False:"), "R the floor changed the refused frames", seeds=6, hb_ms=89.0)


if __name__ == "__main__":
  unittest.main()

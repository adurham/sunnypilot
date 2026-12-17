"""0074 (F3): the DRIVER's light throttle owns the FCA11 brake (driver_throttle.py; FORK row 202).

Route 1dc 4:59.55 (build a618cf7b2c): the FCA11 brake rose 0 -> 7 in 0.35 s at 0.66 m/s while the ECU's own accelerator
flag (EMS16 CF_Ems_AclAct) was on and the throttle open at 1.9 % - the driver's foot, below our 420-count gasPressed
line. The law now treats that flag like gasPressed (with the same 0.5 s hold-off) while the flag is TRUSTED, our pedal
has been off for 0.2 s and the request is not a hard one while moving; the mode is the FILE /data/fca11_driver_throttle.

Discipline (the lane brief): every CAN value is decoded by the PRODUCTION parser and DBC (no hand decoder that could read
a real pedal as 0); EMS16 checksums are judged against the panda's own RX hook (libsafety); in the gas-path tests every
frame the host sends is offered to the panda's own TX hook and a refused frame is counted; each property is also run
against a deliberately broken variant that must FAIL it.

  (a) the switch file: absent -> OFF (the default); the words; everything else -> off; read once per controller
      build; a disabled law / a Shadow core never reads it; the build line is logged
  (b) the EMS16 verdict on the production decode: the car's real frames round-trip decode -> pack byte for byte; the
      panda's RX hook accepts them and rejects every corrupted copy exactly where our checksum disagrees; on / off /
      missing / checksum / counter / value / first frame; end to end through the real CarInterface
  (c) the gate on the real law (v2, review D1 / D2): a crawl into a stopped queue (the 1dc shape) is held off for the
      0.3 s grace only, then brakes under the foot; an open episode is never cut; the hold-off is bounded by the grace;
      the hard-ask / TTC / stop-aware carve-outs, latched for the episode (no chatter at a jittering line) and with no
      hold-off around them; a hold at a standstill is never released; our own pedal (0.2 s) and an unwired instance
      never act; the narrow variant; OFF and non-finite inputs are today's law; gasPressed keeps its reason; fail-safe
  (d) the real gas path into the real panda TX hook: the pedal-frame wiring, no refused frame, no throttle within
      100 ms of an actuating 0x38D (production GAS_COMMAND decode and the raw bytes) - and a broken variant shows both
  (e) the car's own logged inputs (route 1dc 4:57.00-5:01.00): today's law rises 0 -> 7 at 4:59.55; with the gate
      (broad and narrow) nothing actuating goes out while the trusted flag is on, and the 4:57.8 run ends at 4:58.25
  (f) pins: the hold-off and the hard ask equal the law's own constants and the panda's; the ENABLE threshold
  (g) randomised lockstep property test (gate vs an independent model of the rule, OFF vs today's law) + broken
      variants that must fail it

Run from the opendbc root:  PYTHONPATH=. python -m pytest -q opendbc/sunnypilot/car/hyundai/tests/test_fca11_driver_throttle.py
"""
import contextlib
import math
import os
import random
import re
import stat
import tempfile
import unittest
import unittest.mock
from types import SimpleNamespace

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai.values import CAR, DBC
import opendbc.sunnypilot.car.hyundai.driver_throttle as dt
import opendbc.sunnypilot.car.hyundai.fca11_long as fl
import opendbc.sunnypilot.car.hyundai.gas_interceptor as gi
from opendbc.sunnypilot.car.hyundai.tests import fca11_dt_dc_vectors as V
from opendbc.sunnypilot.car.hyundai.tests.test_fca11_long import _CS, _cam

STD = fl.PERSONALITY_STANDARD
D = structs.CarState.GearShifter.drive
P = structs.CarState.GearShifter.park
PT_DBC = DBC[CAR.HYUNDAI_ELANTRA_2022_NON_SCC][Bus.pt]
# the rule as LITERALS, so a positive control that moves a module constant is still judged against the design
HOLDOFF = 50          # frames of hold-off after the light throttle clears (0.5 s, = the 0038 gas hold-off)
PEDAL_OFF = 20        # frames our pedal must have been ENABLE=0 (0.2 s)
EXCL = 10             # frames: the panda's brake/throttle exclusion after our throttle frame (100 ms)
HARD_ASK = -1.2       # m/s^2: a planner ask at/below this while moving is a hard request
HARD_TTC = 4.0        # s: a closing lead at/below this TTC while moving is a hard request
MOVING_V = 0.3        # m/s
NARROW_V = 2.0        # m/s
ADC_MIN = 395         # v2 (D4): the driver's own ADC at/above which the ECU flag counts
PERSIST = 3           # v2 (D4): consecutive frames of flag AND ADC before the foot counts
ADC_LIGHT = 405.0     # a light foot (the ECU flag is set from ~400; gasPressed waits for 420)
GRACE = 30            # v2 (D1): brake-demand frames one foot press may withhold (0.3 s, the hold-off included)
STOP_GAP = 4.0        # v2 (B2): m - the gap a stop defends (fca11_long.FCA11_AEB_GAP_M)
STOP_DECEL = 0.5      # v2 (B2): m/s^2 - a closing lead needing this to stop STOP_GAP short of it is a needed stop
CUE = 50              # v2 (D5): frames the driver cue stays up after the last withheld frame (0.5 s)
COUNTS = PERSIST - 1  # the frame (from the foot's first) on which the foot counts
CRAWL = dict(v=0.66, accel=-0.30, lead=(6.7, -0.56))   # route 1dc 4:59.55
# review A1: the law's stop-hold flags under which the gate never acts (0056 / 0057 engaged, 0070 engaged / latched /
# walking down), as literals
HOLDING_FLAGS = ("_ss_engaged", "_sh_engaged", "_eh_engaged", "_eh_latched", "_eh_decay")


@contextlib.contextmanager
def _mode_file(content):
  """The switch file at a private path: None = absent, str/bytes = its content."""
  with tempfile.TemporaryDirectory() as d:
    path = os.path.join(d, "fca11_driver_throttle")
    if content is not None:
      with open(path, "wb") as fh:
        fh.write(content if isinstance(content, bytes) else content.encode())
    with unittest.mock.patch.object(dt, "FCA11_DT_MODE_FILE", path):
      yield path


def _cp_sp(brake=True):
  """The car's own settings (route 1dc initData): Brake, AffineGain, DynamicBrakes, StandstillClamp, StrongHold 1."""
  return structs.CarParamsSP(fca11Brake=brake, enableGasInterceptor=True, fca11AffineGain=True, fca11DynamicBrakes=True,
                             fca11StandstillClamp=True, fca11StrongHold=1, fca11PedalGuard=1)


def _brake(mode="1", brake=True, core=False):
  with _mode_file(mode):
    return fl.Fca11LongBrake(structs.CarParams(), _cp_sp(brake), core=core)


def _cc(accel, long_active=True, enabled=None):
  cc = structs.CarControl()
  cc.enabled = cc.latActive = long_active if enabled is None else enabled
  cc.longActive = long_active
  cc.actuators.accel = accel
  return cc


def _actuating(dat):
  """the panda's own test for an ACTUATING 0x38D (DecCmd, CmdAct, DecCmdAct or Prefill set)"""
  return bool(dat[1] != 0 or (dat[2] >> 4) & 1 or (dat[3] >> 7) & 1 or dat[0] & 1)


class _Drive:
  """The real Fca11LongBrake, one input frame at a time, wired like the real path: the simulated panda echoes every
  frame back ACCEPTED (observe_echo), then update(), then - on a send slot - the pedal frame the gas path sent is
  reported to the gate (gas_interceptor.create_gas_command's order). `wired=False` never reports a pedal frame."""

  def __init__(self, mode="1", wired=True, brake=None):
    self.b = brake if brake is not None else _brake(mode)
    self.wired = wired
    self.f = 0
    self.at = {}            # frame -> level SENT on it (0 = a passive frame)
    self.act = {}           # frame -> True if the frame sent on it is actuating
    self.why = {}           # frame -> fca11_ok reason of the frame (the law's _last_why on longActive frames)
    self.prev = []

  def step(self, accel, v, acl=False, gas=False, brake=False, standstill=None, lead=None, pedal=0.0, long_active=True,
           a_ego=0.0, gear=D, adc=ADC_LIGHT):
    cs = _CS(v_ego=v, cam=_cam(), a_ego=a_ego, gear=gear, brake=brake, gas=gas,
             standstill=(v < 0.05) if standstill is None else standstill)
    cs.fca11_lead_drel_m = cs.fca11_lead_vrel_mps = cs.fca11_lead_one = None
    if lead is not None:
      cs.fca11_lead_drel_m, cs.fca11_lead_vrel_mps = lead
      cs.fca11_lead_one = SimpleNamespace(status=True, dRel=lead[0], vRel=lead[1], vLead=v + lead[1], aLeadK=0.0,
                                          modelProb=1.0, radar=False)
    cs.fca11_acl_act = acl
    cs.fca11_driver_adc = adc
    cs.fca11_esc_ack = True
    cs.fca11_esc_standstill = bool(cs.out.standstill)
    cs.fca11_wheel_max_kph = v * 3.6
    self.b.observe_echo(self.prev)
    self.prev = []
    self.b._last_why = ""
    for s in self.b.update(_cc(accel, long_active), cs, self.f, STD):
      dat = bytes(s.dat)
      self.prev.append((128, dat))
      self.at[self.f] = fl._get_bits(s.dat, 8, 8)
      self.act[self.f] = _actuating(dat)
    self.why[self.f] = self.b._last_why
    if self.wired and self.f % fl.FCA11_SEND_EVERY == 0:
      self.b.dt.note_pedal(self.f, pedal)
    self.f += 1
    return self

  def run(self, n, accel, v, **kw):
    for _ in range(n):
      self.step(accel, v, **kw)
    return self

  def actuating(self, since=0, until=None):
    return [f for f, a in sorted(self.act.items()) if a and since <= f < (self.f if until is None else until)]

  def wire(self, since=0, until=None):
    """the level per SEND SLOT in [since, until): what we sent, 0 where nothing actuating of ours went out"""
    since += since % 2
    return [self.at.get(f, 0) if self.act.get(f) else 0
            for f in range(since, self.f if until is None else until, fl.FCA11_SEND_EVERY)]


def _twin(script, modes=("0", "1"), **kw):
  """Run the same input script through one _Drive per mode; script(d) drives it."""
  out = {}
  for m in modes:
    d = _Drive(m, **kw)
    script(d)
    out[m] = d
  return out


# ---------------------------------------------------------------------------------------------------------------- (a)
class TestSwitchFile(unittest.TestCase):
  def test_absent_is_off_the_default(self):
    """review (F3, 2026-12-13): no mode is on until its closed-loop bar is met - no file is today's law"""
    with _mode_file(None):
      self.assertEqual(dt.FCA11_DT_OFF, dt.fca11_dt_read_mode())
      self.assertEqual(dt.FCA11_DT_OFF, fl.Fca11LongBrake(structs.CarParams(), _cp_sp()).dt.mode)
    self.assertEqual(dt.FCA11_DT_OFF, dt.FCA11_DT_MODE_DEFAULT)
    r = _twin(lambda d: d.run(150, **CRAWL, acl=True), modes=("0", None))
    self.assertTrue(r["0"].actuating(), "activity: today's law brakes here")
    self.assertEqual((r["0"].at, r["0"].act), (r[None].at, r[None].act), "no file: frame for frame today's law")

  def test_the_words(self):
    for content, want in (("1", dt.FCA11_DT_BROAD), ("broad", dt.FCA11_DT_BROAD), ("BROAD\n", dt.FCA11_DT_BROAD),
                          ("2", dt.FCA11_DT_NARROW), (" narrow \n", dt.FCA11_DT_NARROW), ("Narrow", dt.FCA11_DT_NARROW),
                          ("0", dt.FCA11_DT_OFF), ("off\n", dt.FCA11_DT_OFF)):
      with self.subTest(content=content), _mode_file(content):
        self.assertEqual(want, dt.fca11_dt_read_mode())

  def test_everything_else_is_off(self):
    for content in ("", "\n", "3", "on", "yes", "true", "1 2", "broadx", "-1", "１", b"\xff\xfe", b"1\x00",
                    "1" + " " * 20, "x" * 17):
      with self.subTest(content=content), _mode_file(content):
        self.assertEqual(dt.FCA11_DT_OFF, dt.fca11_dt_read_mode())

  def test_unreadable_or_not_a_file_is_off(self):
    with tempfile.TemporaryDirectory() as d:
      self.assertEqual(dt.FCA11_DT_OFF, dt.fca11_dt_read_mode(d))                       # a directory
      f = os.path.join(d, "f")
      with open(f, "w") as fh:
        fh.write("1")
      self.assertEqual(dt.FCA11_DT_OFF, dt.fca11_dt_read_mode(os.path.join(f, "sub")))  # stat fails, not "absent"
      if os.geteuid() != 0:
        os.chmod(f, 0)
        try:
          self.assertEqual(dt.FCA11_DT_OFF, dt.fca11_dt_read_mode(f))
        finally:
          os.chmod(f, stat.S_IRUSR | stat.S_IWUSR)

  def test_read_once_per_controller_build(self):
    with _mode_file("2") as path:
      b = fl.Fca11LongBrake(structs.CarParams(), _cp_sp())
      self.assertEqual(dt.FCA11_DT_NARROW, b.dt.mode)
      with open(path, "w") as fh:
        fh.write("0")
      self.assertEqual(dt.FCA11_DT_NARROW, b.dt.mode, "a running controller must not re-read the file")
      self.assertEqual(dt.FCA11_DT_OFF, fl.Fca11LongBrake(structs.CarParams(), _cp_sp()).dt.mode)
    with unittest.mock.patch.object(dt, "fca11_dt_read_mode", wraps=dt.fca11_dt_read_mode) as spy, _mode_file("1"):
      d = _Drive("1", brake=fl.Fca11LongBrake(structs.CarParams(), _cp_sp()))
      d.run(120, -0.3, 0.66, acl=True)
      self.assertEqual(1, spy.call_count, "the file is read once, at the build, never per frame")

  def test_a_disabled_law_or_a_shadow_core_never_reads_it(self):
    with unittest.mock.patch.object(dt, "fca11_dt_read_mode", side_effect=AssertionError("read")), _mode_file("1"):
      self.assertEqual(dt.FCA11_DT_OFF, fl.Fca11LongBrake(structs.CarParams(), _cp_sp(brake=False)).dt.mode)
      self.assertEqual(dt.FCA11_DT_OFF, fl.Fca11LongBrake(structs.CarParams(), _cp_sp(), core=True).dt.mode)

  def test_the_build_line_is_logged_once(self):
    with unittest.mock.patch.object(dt.carlog, "info") as info, _mode_file("2"):
      fl.Fca11LongBrake(structs.CarParams(), _cp_sp())
    lines = [c.args[0] for c in info.call_args_list if "driver-throttle gate" in c.args[0]]
    self.assertEqual(1, len(lines))
    self.assertIn("mode narrow", lines[0])

  def test_an_unknown_mode_value_is_off(self):
    self.assertEqual(dt.FCA11_DT_OFF, dt.DriverThrottleGate(7).mode)


# ---------------------------------------------------------------------------------------------------------------- (b)
def _dc_ems16_frames():
  return [bytes.fromhex(h) for r in V.ROWS for h in r[11]]


def _ems16(acl, counter, tqi=10, checksum_fix=0):
  """An EMS16 frame packed by the PRODUCTION packer, with the panda's checksum (+ checksum_fix to corrupt it)."""
  p = CANPacker(PT_DBC)
  dat = bytearray(p.make_can_msg("EMS16", 0, {"TQI": tqi, "CF_Ems_AclAct": acl, "AliveCounter": counter & 3})[1])
  dat[7] = (dat[7] & 0xF0) | ((dt.ems16_checksum(bytes(dat)) + checksum_fix) & 0xF)
  return bytes(dat)


class _Reader:
  """The production parser (EMS16 registered on first vl access, exactly as carstate.py does) + the lane's reader."""

  def __init__(self):
    self.cp = CANParser(PT_DBC, [], 0)
    _ = self.cp.vl["EMS16"]
    self.r = dt.Ems16AclAct(PT_DBC)
    self.t = 0

  def tick(self, *frames):
    self.t += 10_000_000
    self.cp.update([(self.t, [(0x260, f, 0) for f in frames])])
    return self.r.update(self.cp)


class TestEms16Verdict(unittest.TestCase):
  def test_real_frames_round_trip_the_production_decode(self):
    frames = _dc_ems16_frames()
    self.assertGreater(len(frames), 300)
    cp = CANParser(PT_DBC, [], 0)
    _ = cp.vl["EMS16"]
    pk = CANPacker(PT_DBC)
    names = set(pk.dbc.name_to_msg["EMS16"].sigs)
    covered = sum(s.size for s in pk.dbc.name_to_msg["EMS16"].sigs.values())
    self.assertEqual(64, covered, "every bit of EMS16 is a DBC signal, so its bytes can be rebuilt from the decode")
    acl_on = 0
    for i, f in enumerate(frames):
      cp.update([(i + 1, [(0x260, f, 0)])])
      vals = {k: cp.vl_all["EMS16"][k][-1] for k in names}
      self.assertEqual(f, pk.make_can_msg("EMS16", 0, vals)[1], f"frame {f.hex()} does not round-trip")
      self.assertEqual(f[7] & 0xF, dt.ems16_checksum(f), f"the car's own frame {f.hex()} fails the panda checksum")
      acl_on += int(vals["CF_Ems_AclAct"] == 1)
    self.assertGreater(acl_on, 50, "activity: the window must carry the ECU's flag on many frames")

  def test_the_panda_rx_hook_agrees_with_our_checksum(self):
    from opendbc.safety.tests.libsafety import libsafety_py
    import opendbc.safety.tests.test_hyundai as th
    tc = th.TestHyundaiFca11LongSafety_0("test_needs_controls_and_heartbeat")
    tc.setUp()
    rng = random.Random(7)
    agree = bad = 0
    for f in _dc_ems16_frames()[:200]:
      self.assertTrue(tc._rx(libsafety_py.make_CANPacket(0x260, 0, f)), f"the panda refused the car's frame {f.hex()}")
      g = bytearray(f)
      g[rng.randrange(7)] ^= 1 << rng.randrange(8)
      ours = dt.ems16_checksum(bytes(g)) == (g[7] & 0xF)
      panda = bool(tc._rx(libsafety_py.make_CANPacket(0x260, 0, bytes(g))))
      self.assertEqual(panda, ours, f"panda {panda} vs ours {ours} on {bytes(g).hex()}")
      agree += 1
      bad += int(not ours)
      tc._rx(libsafety_py.make_CANPacket(0x260, 0, f))   # resync the panda's counter
    self.assertEqual(200, agree)
    self.assertEqual(200, bad, "a single flipped bit outside the checksum always breaks the nibble sum")

  def test_verdicts(self):
    r = _Reader()
    self.assertFalse(r.tick(_ems16(1, 0)), "the very first frame cannot be counter-checked")
    self.assertEqual("counter", r.r.status)
    self.assertTrue(r.tick(_ems16(1, 1)))
    self.assertEqual("on", r.r.status)
    self.assertFalse(r.tick(_ems16(0, 2)))
    self.assertEqual("off", r.r.status)
    self.assertTrue(r.tick(_ems16(1, 3)))
    self.assertFalse(r.tick())                                   # no frame this tick
    self.assertEqual("missing", r.r.status)
    self.assertTrue(r.tick(_ems16(1, 0)))                        # the counter carries across an empty tick
    self.assertFalse(r.tick(_ems16(1, 1, checksum_fix=1)))
    self.assertEqual("checksum", r.r.status)
    self.assertTrue(r.tick(_ems16(1, 2)))
    self.assertFalse(r.tick(_ems16(1, 0)))                       # skipped a counter value
    self.assertEqual("counter", r.r.status)
    self.assertTrue(r.tick(_ems16(1, 1)))
    for v in (2, 3):
      self.assertFalse(r.tick(_ems16(v, r.r._counter + 1)))
      self.assertEqual("value", r.r.status)
    self.assertTrue(r.tick(_ems16(0, r.r._counter + 1), _ems16(1, r.r._counter + 2)), "the newest frame decides")
    self.assertFalse(r.tick(_ems16(1, r.r._counter + 1), _ems16(0, r.r._counter + 2)))
    self.assertFalse(r.tick(_ems16(1, r.r._counter + 1, checksum_fix=3), _ems16(1, r.r._counter + 2)),
                     "one bad frame in the tick distrusts the tick")
    self.assertGreater(r.r.untrusted, 0)

  def test_an_unreadable_parser_is_not_pressed(self):
    r = dt.Ems16AclAct(PT_DBC)
    self.assertFalse(r.update(SimpleNamespace(vl_all={})))
    self.assertEqual("missing", r.status)
    self.assertFalse(r.update(SimpleNamespace(vl_all={"EMS16": {"CF_Ems_AclAct": [1.0]}})))
    self.assertEqual("error", r.status)
    self.assertFalse(r.update(None))
    self.assertEqual("error", r.status)
    # a parser whose EMS16 is not the DBC we rebuild with (an extra signal) is not trusted, even with good frames
    good = _Reader()
    good.tick(_ems16(1, 0))
    self.assertTrue(good.tick(_ems16(1, 1)), "activity: the frames themselves are good")
    sigs = {k: list(v) for k, v in good.cp.vl_all["EMS16"].items()}
    good.r._counter = 1
    sigs["AliveCounter"] = [2.0]
    sigs["Checksum"] = [float(_ems16(1, 2)[7] & 0xF)]
    self.assertTrue(good.r.update(SimpleNamespace(vl_all={"EMS16": sigs})), "activity: the hand-built tick is good")
    good.r._counter = 1
    sigs["BOGUS"] = [0.0]
    self.assertFalse(good.r.update(SimpleNamespace(vl_all={"EMS16": sigs})))
    self.assertEqual("error", good.r.status)

  def test_end_to_end_through_the_real_car_interface(self):
    from opendbc.car.car_helpers import interfaces
    from opendbc.sunnypilot.car.interfaces import setup_interfaces
    from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import BASE_FINGERPRINT, STD as STD_PEDAL

    def ci(params):
      fp = {i: {} for i in range(8)}
      fp[0] = {**BASE_FINGERPRINT, **STD_PEDAL}
      CarInterface = interfaces[CAR.HYUNDAI_ELANTRA_2022_NON_SCC]
      CP = CarInterface.get_params(CAR.HYUNDAI_ELANTRA_2022_NON_SCC, fp, [], alpha_long=False, is_release=False, docs=False)
      CP_SP = CarInterface.get_params_sp(CP, CAR.HYUNDAI_ELANTRA_2022_NON_SCC, fp, [], alpha_long=False,
                                         is_release_sp=False, docs=False)
      setup_interfaces(CarInterface, CP, CP_SP, [{"HyundaiGasInterceptor": True}, *[{k: v} for k, v in params.items()]])
      return CarInterface(CP, CP_SP)
    bad = set(range(30, 34))          # the ECU flag set, but the frame's checksum is wrong: not trusted
    for name, params, want_reader in (("brake", {"HyundaiFca11Brake": "1"}, True), ("off", {"HyundaiFca11Brake": "0"}, False),
                                      ("shadow", {"HyundaiFca11Brake": "0", "HyundaiFca11Shadow": "1"}, False)):
      with self.subTest(case=name):
        CI = ci(params)
        self.assertEqual(name == "shadow", bool(CI.CP_SP.fca11Shadow), "the configuration under test")
        seen = []
        t = 0
        for i in range(40):
          t += 10_000_000
          acl = 1 if (10 <= i < 25 or i in bad) else 0
          CI.update([(t, [(0x260, _ems16(acl, i, checksum_fix=5 if i in bad else 0), 0)])])
          seen.append(bool(CI.CS.fca11_acl_act))
        if want_reader:
          self.assertEqual([10 <= i < 25 for i in range(40)][2:], seen[2:], "the CarState flag follows the TRUSTED frames")
          self.assertIsNotNone(CI.CS._fca11_acl_reader)
        else:
          self.assertFalse(any(seen))
          self.assertIsNone(CI.CS._fca11_acl_reader, "FCA11 braking off (or Shadow): no reader is built")


# ---------------------------------------------------------------------------------------------------------------- (c)
def _first(d, since=0):
  a = d.actuating(since)
  return a[0] if a else None


class TestGateOnTheLaw(unittest.TestCase):
  def test_crawl_into_a_stopped_queue_waits_for_the_grace_only(self):
    """the 1dc shape with the foot resting from the first frame: no brake frame for the GRACE frames of brake demand
    after the foot counts, then the law brakes UNDER the foot exactly as it would from rest (owner rule 2: braking wins
    once the foot stays) - and the episode is never cut again while the foot stays"""
    r = _twin(lambda d: d.run(150, **CRAWL, acl=True))
    off_first = _first(r["0"])
    self.assertIsNotNone(off_first, "activity: today's law must brake in this scenario")
    self.assertGreaterEqual(max(r["0"].wire()), 4)
    first = _first(r["1"])
    self.assertIsNotNone(first, "the brake must come back under a resting foot")
    self.assertGreaterEqual(first, COUNTS + GRACE, "nothing actuating inside the grace")
    self.assertLessEqual(first, COUNTS + GRACE + off_first + 1, "and no later than the law from rest after it")
    self.assertEqual(["driver_light_gas"] * GRACE, [r["1"].why[f] for f in range(COUNTS, COUNTS + GRACE)])
    self.assertEqual(list(range(first, 150, 2)), r["1"].actuating(first), "once braking it stays braking")
    self.assertTrue(r["1"].b.dt.light, "activity: the foot is still on")
    self.assertEqual(1, r["1"].b.dt.spent, "the press ran out of grace once")

  def test_an_open_episode_is_never_cut(self):
    """v2 (D1): the foot arriving while the law brakes never closes the episode - the wire is today's frame for frame"""
    def script(d):
      d.run(150, **CRAWL)
      d.run(100, **CRAWL, acl=True)
    r = _twin(script)
    self.assertTrue(r["0"].actuating(100, 150), "activity: the episode must be open before the flag")
    self.assertEqual((r["0"].at, r["0"].act), (r["1"].at, r["1"].act))
    self.assertFalse(any(w.startswith("driver_light_gas") for w in r["1"].why.values()))
    self.assertTrue(r["1"].b.dt.light, "activity: the foot counts")

    # a release RAMP is an open episode too: the foot arriving mid-ramp lets the law finish it as today
    def ramp(d):
      d.run(150, **CRAWL)
      d.run(1, 0.5, 0.66)          # the planner releases: the law ramps down
      d.run(40, 0.5, 0.66, acl=True)
    r = _twin(ramp)
    self.assertEqual((r["0"].at, r["0"].act), (r["1"].at, r["1"].act))

  def test_the_hold_off_after_the_flag_clears(self):
    """the hold-off after the foot clears withholds brake demand only for what is left of the press's grace"""
    used = 10
    d = _Drive("1").run(COUNTS + used, **CRAWL, acl=True)     # the foot counts on COUNTS; `used` demand frames refused
    clear = d.f
    self.assertEqual(used, d.b.dt._grace_used)
    d.run(200, **CRAWL)
    self.assertEqual(["driver_light_gas_holdoff"] * (GRACE - used), [d.why[f] for f in range(clear, clear + GRACE - used)])
    self.assertNotIn(d.why[clear + GRACE - used], ("driver_light_gas", "driver_light_gas_holdoff"))
    self.assertGreaterEqual(_first(d), clear + GRACE - used, "no actuating frame inside what is left of the grace")
    # a foot that rested with NO brake demand spends nothing: after it clears the hold-off withholds the full grace
    # (bounded below the 0.5 s hold-off)
    d2 = _Drive("1").run(80, 0.0, 0.66, acl=True)
    clear2 = d2.f
    self.assertEqual(0, d2.b.dt._grace_used, "no demand while the foot rested: nothing spent")
    d2.run(200, **CRAWL)
    held = [f for f in range(clear2, d2.f) if d2.why[f] == "driver_light_gas_holdoff"]
    self.assertEqual(list(range(clear2, clear2 + GRACE)), held)
    self.assertGreaterEqual(_first(d2, clear2), clear2 + GRACE)
    self.assertLess(GRACE, HOLDOFF, "the grace, not the hold-off, is what bounds the withholding")
    # a flicker that persists (PERSIST frames) inside the hold-off restarts its clock but NOT the grace (one press);
    # a shorter blip is not a foot (v2, D4)
    d3 = _Drive("1").run(COUNTS + 5, **CRAWL, acl=True).run(10, **CRAWL).run(PERSIST, **CRAWL, acl=True).run(200, **CRAWL)
    self.assertEqual(GRACE, sum(1 for f in range(d3.f) if d3.why[f].startswith("driver_light_gas")),
                     "one press, one grace: the flicker does not refill it")
    ref = _Drive("1").run(COUNTS + 5, **CRAWL, acl=True).run(10 + PERSIST - 1, **CRAWL).run(200, **CRAWL)
    d4 = _Drive("1").run(COUNTS + 5, **CRAWL, acl=True).run(10, **CRAWL).run(PERSIST - 1, **CRAWL, acl=True)
    d4.run(200, **CRAWL)
    self.assertEqual(ref.at, d4.at, "a blip changes nothing")

  def test_a_new_press_gets_a_new_grace(self):
    """a press ends once the foot has been gone for the hold-off; the next press withholds again (episode closed)"""
    d = _Drive("1").run(COUNTS + GRACE + 20, **CRAWL, acl=True)   # press 1: grace spent, braking under the foot
    self.assertTrue(d.actuating(COUNTS + GRACE), "activity: braking under the foot")
    d.run(120, 0.0, 0.66)                                         # foot off, the planner stops asking: episode closes
    self.assertEqual([], d.actuating(d.f - 40), "activity: the episode is closed")
    start = d.f
    d.run(COUNTS + GRACE + 20, **CRAWL, acl=True)                 # press 2
    self.assertEqual(["driver_light_gas"] * GRACE, [d.why[f] for f in range(start + COUNTS, start + COUNTS + GRACE)])
    self.assertGreaterEqual(_first(d, start), start + COUNTS + GRACE)
    self.assertEqual(2, d.b.dt.spent, "two presses ran out of grace")

  def test_a_flickering_foot_is_one_press(self):
    """the reviewer's F_FLICK pattern (0.3 s on, 0.3 s off): a foot that counts again within 0.5 s of last counting is
    the SAME press - its grace is never renewed by touching the pedal again, so a flicker withholds at most the one
    0.3 s (a 2-frame-off flicker and the exact 0.5 s boundary included); off longer and the next press has a new grace
    (closed loop main_c11 before this rule: F_FLICK BROAD idx 150 / 159, 5 / 4 graces, first sustained brake 1.04 /
    1.62 s late)"""
    for on, off in ((30, 30), (30, 2), (10, HOLDOFF - COUNTS - 1)):   # the last: exactly HOLDOFF frames between counts
      with self.subTest(on=on, off=off):
        d = _Drive("1")
        for _ in range(8):
          d.run(on, **CRAWL, acl=True).run(off, **CRAWL)
        self.assertEqual(GRACE, d.b.dt._grace_used, "one grace for the whole flicker")
        self.assertLessEqual(sum(1 for w in d.why.values() if w.startswith("driver_light_gas")), GRACE,
                             "at most the one grace of brake-demand frames refused")
    for off, renewed in ((HOLDOFF - COUNTS - 1, False), (HOLDOFF - COUNTS, True)):
      with self.subTest(off=off):
        d = _Drive("1").run(COUNTS + GRACE + 10, **CRAWL, acl=True).run(off, 0.5, 0.66)
        start = d.f
        d.run(COUNTS + 10, 0.5, 0.66, acl=True)          # the foot back, no demand yet: nothing to refuse or spend
        self.assertEqual(0 if renewed else GRACE, d.b.dt._grace_used, "a new grace only after > 0.5 s off")
        self.assertTrue(d.b.dt.light, f"activity: the foot counts again (frame {start})")

  def test_a_hard_ask_while_moving_is_never_touched(self):
    for v in (MOVING_V, 3.0, 15.0):
      for ask in (HARD_ASK, -1.5, -2.5):
        with self.subTest(v=v, ask=ask):
          r = _twin(lambda d, v=v, ask=ask: d.run(120, ask, v, acl=True))
          self.assertTrue(r["0"].actuating(), "activity")
          self.assertEqual(r["0"].wire(), r["1"].wire(), "a hard request must brake exactly as today")
          self.assertFalse(any(w.startswith("driver_light_gas") for w in r["1"].why.values()))
    r = _twin(lambda d: d.run(120, HARD_ASK + 0.01, 3.0, acl=True))
    self.assertTrue(r["0"].actuating(), "activity")
    self.assertGreaterEqual(_first(r["1"]), COUNTS + GRACE, "just above the hard ask the foot gets its grace")

  def test_the_hard_boundaries_are_inclusive(self):
    """the gate's own contract at the exact boundaries (on the law path CarControl / CarState carry float32, where
    -1.2 and 0.3 themselves never occur; this pins the comparisons the constants are documented with)"""
    g = dt.DriverThrottleGate(dt.FCA11_DT_BROAD)

    def cs(v, lead=None):
      c = SimpleNamespace(out=SimpleNamespace(vEgo=v))
      if lead is not None:
        c.fca11_lead_drel_m, c.fca11_lead_vrel_mps = lead
      return c
    self.assertTrue(g.hard(cs(MOVING_V), HARD_ASK), "at the hard ask and at the moving speed: hard")
    self.assertFalse(g.hard(cs(MOVING_V), HARD_ASK + 1e-9), "just above the hard ask: not hard")
    self.assertFalse(g.hard(cs(MOVING_V - 1e-9), HARD_ASK), "just below the moving speed: not moving, not hard")
    self.assertTrue(g._in_range(cs(MOVING_V)), "at the moving speed: in range (the gate may act)")
    self.assertFalse(g._in_range(cs(MOVING_V - 1e-9)), "just below it: never")
    n = dt.DriverThrottleGate(dt.FCA11_DT_NARROW)
    self.assertTrue(n._in_range(cs(NARROW_V - 1e-9)), "narrow: just below 2.0 m/s")
    self.assertFalse(n._in_range(cs(NARROW_V)), "narrow: not at 2.0 m/s")
    self.assertTrue(g.hard(cs(3.0, (8.0, -2.0)), -0.3), "TTC exactly 4.0 s: hard")
    self.assertFalse(g.hard(cs(3.0, (8.0 + 1e-6, -2.0)), -0.3), "TTC just above 4.0 s: not hard")

  def test_the_stop_aware_boundaries_are_inclusive(self):
    """v2 (review B2): `needed` = `hard`, or a closing lead needing >= STOP_DECEL to stop STOP_GAP short of it (at or
    inside STOP_GAP any closing lead); only while moving; a non-finite lead is needed"""
    g = dt.DriverThrottleGate(dt.FCA11_DT_BROAD)

    def cs(v, lead=None):
      c = SimpleNamespace(out=SimpleNamespace(vEgo=v))
      if lead is not None:
        c.fca11_lead_drel_m, c.fca11_lead_vrel_mps = lead
      return c
    c = 2.0
    d_line = STOP_GAP + c * c / (2 * STOP_DECEL)      # 8.0 m: exactly STOP_DECEL needed
    self.assertTrue(g.needed(cs(3.0, (d_line, -c)), -0.3), "exactly the stop decel: needed")
    self.assertFalse(g.needed(cs(3.0, (d_line + 1e-6, -c)), -0.3), "just beyond it: not needed")
    self.assertFalse(g.hard(cs(3.0, (d_line + 0.4, -c)), -0.3), "activity: 8.4 m / 2 m/s is TTC 4.2 s, not hard")
    self.assertTrue(g.needed(cs(3.0, (STOP_GAP, -0.06)), -0.3), "at the gap any closing lead is needed")
    self.assertTrue(g.needed(cs(3.0, (STOP_GAP - 1.0, -0.06)), -0.3), "inside the gap too")
    self.assertFalse(g.needed(cs(3.0, (STOP_GAP - 1.0, -0.05)), -0.3), "not closing (vRel -0.05): not needed")
    self.assertFalse(g.needed(cs(3.0, (STOP_GAP - 1.0, 0.5)), -0.3), "an opening lead: not needed")
    self.assertFalse(g.needed(cs(MOVING_V - 1e-9, (STOP_GAP - 1.0, -0.2)), -0.3), "below the moving speed: never")
    self.assertTrue(g.needed(cs(MOVING_V, (STOP_GAP - 1.0, -0.2)), -0.3), "at it: needed")
    self.assertFalse(g.needed(cs(3.0), -0.3), "no lead, a soft ask: not needed")
    self.assertTrue(g.needed(cs(3.0), HARD_ASK), "a hard ask is needed")
    self.assertTrue(g.needed(cs(3.0, (float("nan"), -1.0)), -0.3), "a lead that cannot be read: needed")
    self.assertTrue(g.needed(cs(3.0, (8.0, -2.0)), -0.3), "TTC 4.0 s (hard) is needed")

  def test_the_laws_own_closing_demand_is_covered(self):
    """review D6.1: wherever the law's OWN closing-lead demand (the `accel` it brakes to) reaches the hard ask while the
    planner's ask does not, `needed` already holds - swept over the law's own _closing_demand on the car's instance"""
    b = _brake("1")
    self.assertTrue(b.shape_track or b.dynamic_brakes, "activity: the closing demand is live on this instance")
    hits = 0
    for v in (0.5, 2.0, 5.0, 10.0, 20.0, 30.0):
      for d in (0.5, 2.0, 4.0, 4.5, 5.0, 6.0, 8.0, 12.0, 20.0, 30.0, 39.9, 40.0):
        for closing in (0.06, 0.5, 1.0, 1.5, 2.0, 3.0, 5.0, 8.0, 12.0):
          cs = SimpleNamespace(out=SimpleNamespace(vEgo=v), fca11_lead_drel_m=d, fca11_lead_vrel_mps=-closing)
          for ask in (-0.3, -1.0, -1.19):
            if min(ask, b._closing_demand(cs, ask)) <= HARD_ASK:
              hits += 1
              self.assertTrue(b.dt.needed(cs, ask), f"v {v} d {d} closing {closing} ask {ask}")
    self.assertGreater(hits, 50, "activity: the sweep reaches the law's demand")

  def test_a_needed_stop_is_never_touched(self):
    """hard (TTC <= 4 s) and stop-aware (B2) leads brake exactly as today under the foot; the others get the grace"""
    for lead, needed in (((12.0, -3.0), True), ((11.0, -3.0), True), ((12.3, -3.0), True), ((13.0, -3.0), True),
                         ((3.9, -0.1), True), ((20.0, -3.0), False), ((13.5, -3.0), False), ((12.0, -0.04), False),
                         ((12.0, 0.03), False), ((12.0, 3.0), False), (None, False)):
      with self.subTest(lead=lead):
        r = _twin(lambda d, lead=lead: d.run(120, -0.8, 3.0, acl=True, lead=lead))
        self.assertTrue(r["0"].actuating(), "activity")
        if needed:
          self.assertEqual((r["0"].at, r["0"].act), (r["1"].at, r["1"].act))
          self.assertFalse(any(w.startswith("driver_light_gas") for w in r["1"].why.values()))
        else:
          self.assertGreaterEqual(_first(r["1"]), COUNTS + GRACE, "not needed: the foot's grace")

  def test_a_jittering_line_never_chatters(self):
    """review D2: the needed verdict is latched for the brake episode, so a TTC jittering across 4 s (one 20 Hz model
    frame each way) or an ask hovering across -1.2 brakes exactly as today - and a variant without the latch chatters
    (the test can see it)"""
    def chatter(d):
      w = [1 if x else 0 for x in d.wire()]
      return sum(1 for i in range(1, len(w) - 1) if w[i] == 0 and w[i - 1] == 1 and 1 in w[i + 1:i + 51])

    def ttc(d):        # TTC 3.8 s (hard) / 4.2 s (not hard, not stop-aware: 0.45 m/s^2) every 50 ms, from the hard side
      for k in range(400):
        d.step(-0.8, 3.0, acl=True, lead=(7.6, -2.0) if (k // 5) % 2 == 0 else (8.4, -2.0))

    def ask(d):        # the ask hovering -1.25 / -1.15 every 0.15 s at 12 m/s, no lead, from the hard side
      for k in range(300):
        d.step(-1.25 if (k // 15) % 2 == 0 else -1.15, 12.0, acl=True)

    class V1(dt.DriverThrottleGate):    # v1's shape: no latch AND an open episode may be cut
      def _latch_step(self, needed, open_ep):
        self._latched = False

      def step(self, CS, frame, ask, brake=None):
        return super().step(CS, frame, ask, None)

    for name, script in (("ttc", ttc), ("ask", ask)):
      with self.subTest(case=name):
        r = _twin(script)
        self.assertTrue(r["0"].actuating(), "activity")
        self.assertEqual(0, chatter(r["0"]), "activity: today's law does not chatter here")
        self.assertEqual((r["0"].at, r["0"].act), (r["1"].at, r["1"].act), "latched: exactly today's law")
        broken = _Drive("1")
        broken.b.dt.__class__ = V1
        script(broken)
        self.assertGreater(chatter(broken), 0, "the v1-shaped variant chatters at the line")

  def test_the_latch_releases_only_after_the_episode(self):
    """the needed latch outlives the brake episode by HOLDOFF idle frames: a soft demand under the foot inside them
    brakes as today; after them the foot's grace applies again"""
    def script(d, gap):
      d.run(60, HARD_ASK - 0.3, 3.0, acl=True)       # a needed (hard) stop under the foot: braking, latched
      d.run(30, 0.5, 3.0, acl=True)                  # the planner lets go: the law releases, the episode closes
      d.run(gap, 0.0, 3.0, acl=True)                 # idle with nothing needed
      d.run(80, -0.8, 3.0, acl=True)                 # a soft demand under the foot
    for gap, today in ((0, True), (HOLDOFF + 20, False)):
      with self.subTest(gap=gap):
        r = _twin(lambda d, gap=gap: script(d, gap))
        soft = 90 + gap
        last = r["0"].actuating(0, soft)[-1]
        self.assertLess(last, soft - 4, "activity: the first episode closes before the soft demand")
        self.assertTrue(r["0"].actuating(soft), "activity")
        if today:
          self.assertLess(soft - last, HOLDOFF, "activity: the soft demand comes inside the latch's idle window")
          self.assertEqual((r["0"].at, r["0"].act), (r["1"].at, r["1"].act), "still latched: today's law")
        else:
          self.assertGreaterEqual(_first(r["1"], soft), soft + GRACE, "latch released: the foot's grace again")

  def test_no_hold_off_from_a_foot_the_gate_did_not_act_on(self):
    """the hold-off is armed only if the gate was ACTING when the foot cleared: a foot that lifts below 0.3 m/s (or
    while an episode is open) leaves nothing behind for the car rolling on into a soft demand"""
    def script(d):
      d.run(40, 0.0, 0.2, acl=True, standstill=False)   # creeping below the moving speed with the foot on
      d.run(5, 0.0, 0.2, standstill=False)              # the foot lifts there
      d.run(60, -0.8, 1.0, standstill=False)            # rolling on into a soft demand
    r = _twin(script)
    self.assertTrue(r["0"].actuating(45), "activity")
    self.assertEqual((r["0"].at, r["0"].act), (r["1"].at, r["1"].act), "no hold-off follows the car")

  def test_no_hold_off_around_a_hard_request(self):
    # light throttle on a soft ask (withheld, inside the grace), then a hard ask with the foot still there: braking at
    # once (bypass)
    fresh = _Drive("1").run(40, 0.0, 3.0).run(30, -1.5, 3.0, acl=True).actuating(40)
    self.assertTrue(fresh, "activity: a hard request from a quiet start brakes")
    soft = COUNTS + GRACE // 2
    d = _Drive("1").run(soft, -0.6, 3.0, acl=True)
    self.assertEqual([], d.actuating())
    hard_at = d.f
    d.run(30, -1.5, 3.0, acl=True)
    first = d.actuating(hard_at)
    self.assertTrue(first, "a hard request under the light throttle must brake")
    self.assertLessEqual(first[0] - hard_at, fresh[0] - 40, "no hold-off or debounce may delay a hard request")
    # the foot leaves DURING the hard request, then the ask softens: no hold-off may drop the brake it put on
    d.run(10, -1.5, 3.0)
    soft_at = d.f
    d.run(40, -0.6, 3.0)
    self.assertEqual(list(range(soft_at + soft_at % 2, d.f, 2)), d.actuating(soft_at), "the brake was dropped")
    self.assertFalse(any(d.why[f].startswith("driver_light_gas") for f in range(hard_at, d.f)))
    # and a hard request cancels a running hold-off
    d2 = _Drive("1").run(COUNTS + 10, -0.6, 3.0, acl=True).run(5, -0.6, 3.0)
    self.assertEqual("driver_light_gas_holdoff", d2.why[COUNTS + 14], "activity: the hold-off is running")
    d2.run(20, -1.5, 3.0)
    back = d2.f
    self.assertTrue(d2.actuating(back - 4), "activity: the hard request is braking")
    d2.run(30, -0.6, 3.0)
    self.assertEqual(list(range(back + back % 2, d2.f, 2)), d2.actuating(back))

  def test_a_hold_at_a_standstill_is_never_released_and_moving_starts_at_0_3(self):
    """review B2: below 0.3 m/s the gate never acts - a light foot neither releases an existing hold (toward a lead or
    not) nor withholds a new one; at 0.3 m/s a soft demand gets the grace"""
    def held(d):
      d.run(150, -2.0, 0.0, standstill=True, lead=(5.0, 0.0))
      d.run(200, -2.0, 0.0, standstill=True, lead=(5.0, 0.0), acl=True)
    r = _twin(held)
    self.assertGreaterEqual(max(r["0"].wire(100)), 30, "activity: today's standstill hold")
    self.assertEqual((r["0"].at, r["0"].act), (r["1"].at, r["1"].act), "the hold is kept under the foot")
    self.assertFalse(any(w.startswith("driver_light_gas") for w in r["1"].why.values()))
    self.assertTrue(r["1"].b.dt.light and not r["1"].b.dt.pressed, "activity: the foot counts, the gate does not act")
    r = _twin(lambda d: d.run(150, -2.0, 0.0, standstill=True, acl=True))        # a NEW hold under the foot, no lead
    self.assertEqual((r["0"].at, r["0"].act), (r["1"].at, r["1"].act), "a new hold is never withheld")
    for v, acts in ((MOVING_V - 0.01, False), (MOVING_V, True)):
      with self.subTest(v=v):
        r = _twin(lambda d, v=v: d.run(120, -0.6, v, acl=True, standstill=False))
        self.assertTrue(r["0"].actuating(), "activity")
        if acts:
          self.assertGreaterEqual(_first(r["1"]), COUNTS + GRACE)
          self.assertGreater(_first(r["1"]), _first(r["0"]), "at 0.3 m/s the first brake is later than today's")
          self.assertTrue(any(w.startswith("driver_light_gas") for w in r["1"].why.values()), "the gate acted")
        else:
          self.assertEqual((r["0"].at, r["0"].act), (r["1"].at, r["1"].act))

  def test_an_expired_hold_off_is_never_revived_by_our_throttle(self):
    """the hold-off after the light foot runs 0.5 s from the foot's release and is extended by our own throttle only
    while it is still running; once expired, our later throttle never brings it back (the reviewer's mutant R3)"""
    d = _Drive("1").run(20, 0.5, 3.0, acl=True)                    # the foot, acting, no demand (nothing withheld)
    d.run(HOLDOFF + 20, 0.5, 3.0)                                   # it lifts; its hold-off runs out
    d.run(10, 0.5, 3.0, pedal=0.05)                                 # our own throttle, well after
    at = d.f
    d.run(40, -0.8, 3.0)                                            # a soft demand right after our last ENABLE
    self.assertFalse(any(d.why[f].startswith("driver_light_gas") for f in range(at, d.f)), "no revived hold-off")
    self.assertTrue(d.actuating(at), "activity: the law brakes")

  def test_a_needed_stop_ends_the_hold_off_for_good(self):
    """a needed stop clears a running hold-off (and our throttle after it never keeps it alive): after the stop's latch
    clears, a soft demand right after our own relaunch throttle is today's law, not the old press's hold-off"""
    def script(d):
      d.run(20, 0.5, 3.0, acl=True)                                 # the foot, acting, nothing withheld
      d.run(3, 0.5, 3.0)                                            # it lifts: the hold-off starts
      d.run(20, -2.0, 3.0, pedal=0.05)                              # a needed (hard) stop; our pedal noted throughout
      d.run(90, 0.5, 3.0, pedal=0.05)                               # released; the latch idles out under our throttle
      d.run(40, -0.8, 3.0)                                          # a soft demand right after our last ENABLE
    r = _twin(script)
    at = 133
    self.assertTrue(r["1"].actuating(20, 43), "activity: the needed stop braked")
    self.assertFalse(r["1"].b.dt._latched, "activity: the latch has cleared")
    self.assertTrue(r["0"].actuating(at), "activity: today's law brakes the soft demand")
    self.assertFalse(any(r["1"].why[f].startswith("driver_light_gas") for f in range(at, r["1"].f)), "no stale hold-off")
    self.assertEqual(r["0"].wire(at), r["1"].wire(at), "today's law")

  def test_the_grace_counts_the_laws_own_closing_demand(self):
    """a brake demand is the law's OWN demand - the planner ask deepened by its closing-lead demand (_closing_demand,
    live on the car's DynamicBrakes / shaped-law instance), not the ask alone: a coasting ask that the law deepens to
    -0.33 m/s^2 spends the grace (and runs it out); the same ask without that demand spends nothing"""
    law = SimpleNamespace(_actuating=False, _closing_demand=lambda CS, a: min(a, -0.33))
    idle = SimpleNamespace(_actuating=False, _closing_demand=lambda CS, a: a)
    for name, brake, spent, refused_want in (("law", law, GRACE, GRACE), ("idle", idle, 0, GRACE + 20)):
      with self.subTest(brake=name):
        g = dt.DriverThrottleGate(dt.FCA11_DT_BROAD)
        g.note_pedal(0, 0.0)
        cs = _CS(v_ego=3.0, cam=_cam())
        cs.fca11_acl_act, cs.fca11_driver_adc = True, ADC_LIGHT
        cs.fca11_lead_drel_m = cs.fca11_lead_vrel_mps = None
        refused = 0
        for f in range(COUNTS + GRACE + 20):          # the foot counts from frame COUNTS on
          g.step(cs, f, 0.0, brake)
          refused += bool(g.veto(cs, f, 0.0))
        self.assertEqual(refused_want, refused, "the law's demand runs the grace out; no demand refuses on")
        self.assertEqual(spent, g._grace_used)

  def test_our_own_pedal_never_counts(self):
    on = 40
    d = _Drive("1")
    for k in range(on + 1):
      d.step(0.0, 0.66, pedal=0.05 if k == on else 0.0)
    self.assertEqual(on, d.b.dt._pedal_on_frame)
    seen = []
    for _ in range(PEDAL_OFF):
      d.step(0.0, 0.66, acl=True)
      seen.append(d.b.dt.light)
    self.assertEqual([False] * (PEDAL_OFF - 1) + [True], seen, "0.2 s after our last ENABLE frame it is the driver")
    d.step(**CRAWL, acl=True)
    self.assertEqual("driver_light_gas", d.why[d.f - 1], "activity: and the gate acts on it")
    g = dt.DriverThrottleGate(dt.FCA11_DT_BROAD)
    for gas, on_ in ((0.001, False), (0.0011, True), (float("nan"), True), ("x", True), (-1.0, False)):
      with self.subTest(gas=gas):
        g._pedal_on_frame = None
        g.note_pedal(10, gas)
        self.assertEqual(on_, g._pedal_on_frame == 10)

  def test_an_unwired_instance_never_acts(self):
    r = _twin(lambda d: d.run(150, **CRAWL, acl=True), wired=False)
    self.assertTrue(r["0"].actuating(), "activity")
    self.assertEqual(r["0"].wire(), r["1"].wire())

  def test_the_narrow_variant(self):
    for v, acts in ((MOVING_V - 0.01, False), (MOVING_V, True), (NARROW_V - 0.1, True), (NARROW_V, False), (2.5, False)):
      with self.subTest(v=v):
        r = _twin(lambda d, v=v: d.run(120, -0.8, v, acl=True), modes=("0", "2"))
        self.assertTrue(r["0"].actuating(), "activity")
        if acts:
          self.assertGreaterEqual(_first(r["2"]), COUNTS + GRACE)
        else:
          self.assertEqual(r["0"].wire(), r["2"].wire())
    # the flag clears above the range: no hold-off follows the car back below it
    d = _Drive("2").run(40, -0.8, 2.5, acl=True).run(5, -0.8, 2.5)
    below = d.f
    d.run(40, -0.8, 1.5)
    self.assertTrue(d.actuating(below) and d.actuating(below)[0] < below + HOLDOFF)

  def test_off_is_todays_law(self):
    rng = random.Random(3)
    acl = [rng.random() < 0.4 for _ in range(900)]

    def script(d, flags):
      for k in range(900):
        d.step(-0.3 if (k // 150) % 2 == 0 else -1.0, 0.66 if k < 450 else 5.0, acl=flags[k],
               lead=(6.7, -0.56) if k % 300 < 200 else None)
    ref = _Drive("0")
    script(ref, [False] * 900)
    off = _Drive("0")
    script(off, acl)
    self.assertTrue(ref.actuating(), "activity")
    self.assertEqual(ref.at, off.at)
    self.assertEqual(ref.act, off.act)

  def test_non_finite_inputs_are_todays_law(self):
    g = dt.DriverThrottleGate(dt.FCA11_DT_BROAD)
    g.note_pedal(0, 0.0)
    cs = _CS(v_ego=1.0)
    cs.fca11_acl_act = True
    cs.fca11_driver_adc = ADC_LIGHT
    for f in range(100 - PERSIST + 1, 101):
      g.step(cs, f, -0.3)
    self.assertEqual("driver_light_gas", g.veto(cs, 100, -0.3), "activity")
    for v, ask, lead in ((float("nan"), -0.3, None), (1.0, float("nan"), None), (1.0, -0.3, (float("nan"), -1.0)),
                         (1.0, -0.3, (5.0, float("inf"))), (float("inf"), -0.3, None)):
      with self.subTest(v=v, ask=ask, lead=lead):
        cs = _CS(v_ego=v)
        cs.fca11_acl_act = True
        cs.fca11_driver_adc = ADC_LIGHT
        cs.fca11_lead_drel_m, cs.fca11_lead_vrel_mps = lead if lead else (None, None)
        g.step(cs, 101, ask)
        self.assertTrue(g._run >= PERSIST, "activity: the foot itself still counts")
        self.assertEqual("", g.veto(cs, 101, ask))

  def test_gas_pressed_keeps_its_own_reason(self):
    d = _Drive("1").run(20, **CRAWL, gas=True, acl=True)
    self.assertEqual("gas_pressed", d.why[19])
    d.run(20, **CRAWL, acl=True)
    self.assertEqual("gas_holdoff", d.why[39])
    d.run(40, **CRAWL, acl=True)
    self.assertEqual("driver_light_gas", d.why[79])

  def test_fail_safe(self):
    with unittest.mock.patch.object(dt.DriverThrottleGate, "hard", side_effect=RuntimeError("boom")):
      r = _twin(lambda d: d.run(150, **CRAWL, acl=True))
    self.assertTrue(r["0"].actuating(), "activity")
    self.assertEqual(r["0"].wire(), r["1"].wire(), "an exception in the gate must leave today's law")
    with unittest.mock.patch.object(dt.DriverThrottleGate, "_in_range", side_effect=RuntimeError("boom")):
      r = _twin(lambda d: d.run(150, **CRAWL, acl=True))
    self.assertEqual(r["0"].wire(), r["1"].wire())

  def test_pressed_is_the_veto_predicate(self):
    """THE predicate: on every frame, `dt.pressed` is True exactly where fca11_ok refuses as "driver_light_gas" - except
    where an earlier rule (the driver's real gas) answered first"""
    earlier = ("gas_pressed", "gas_holdoff")
    for mode in ("0", "1", "2"):
      seen = 0
      for seed in range(6):
        with self.subTest(mode=mode, seed=seed):
          d = _Drive(mode)
          for v, ask, acl, gas, lead, pedal, adc in _scenario(seed):
            d.step(ask, v, acl=acl, gas=gas, lead=lead, pedal=pedal, adc=adc)
            f = d.f - 1
            pressed = d.b.dt.pressed
            seen += pressed
            if d.why[f] == "driver_light_gas":
              self.assertTrue(pressed, f"frame {f}")
            if pressed:
              self.assertIn(d.why[f], ("driver_light_gas", *earlier), f"frame {f}")
      if mode != "0":
        self.assertGreater(seen, 0, f"activity (mode {mode})")
      else:
        self.assertEqual(0, seen, "OFF: never pressed")

  def test_the_hold_layers_ignore_the_predicate(self):
    """review A1 (REVIEW-f3v2-2026-12-16 item 7) inverts D9: the 0056 (clamp) / 0057 (strong hold) watchers disarm at a
    standstill on the driver's REAL gasPressed only (their pre-0074 text) - the gate acting (`dt.pressed`) leaves them armed
    exactly as switch OFF does. On 889c9c71ce it disarmed them: a light foot at 0.3-0.5 m/s with the standstill flag
    then cost the next stop its clamp and strong hold."""
    b = _brake("1")
    for layer, armed in (("_ss_watch", "_ss_armed"), ("_sh_watch", "_sh_armed")):
      for pressed, gas, want in ((False, False, True), (True, False, True), (False, True, False)):
        with self.subTest(layer=layer, pressed=pressed, gas=gas):
          setattr(b, armed, True)
          b.dt.pressed = pressed
          b._planner_ask = -1.0
          getattr(b, layer)(_CS(v_ego=0.0, standstill=True, gas=gas), -1.0)
          self.assertEqual(want, getattr(b, armed))
    b.dt.pressed = True
    self.assertTrue(b._driver_gas(_CS(v_ego=0.0, standstill=True)), "the gate's own view counts it; no hold layer reads it")
    b.dt.pressed = False
    self.assertFalse(b._driver_gas(_CS(v_ego=0.0, standstill=True)))

  def test_no_hold_layer_yields_to_the_light_throttle(self):
    """Merge tripwire, INVERTED by review A1 (REVIEW-f3v2-2026-12-16 item 7; it replaces L4(ii) D9's): a hold-layer
    watcher (Fca11LongBrake._<x>_watch) that lets the driver's gas disarm it reads the REAL gasPressed (its pre-0074
    text) and never the light-throttle gate (`_driver_gas`, `dt.pressed`): through the v2 predicate
    a light foot at 0.3-0.5 m/s disarmed the 0070 floor, and with the standstill flag the 0056 / 0057 holds, that OFF
    keeps - the next stop then held with the law alone. A lane merged onto this one whose watcher reads the gate's
    predicate fails here."""
    import inspect
    watchers = {n: inspect.getsource(f) for n, f in inspect.getmembers(fl.Fca11LongBrake, inspect.isfunction)
                if re.fullmatch(r"_[a-z0-9]+_watch", n)}
    self.assertLessEqual({"_ss_watch", "_sh_watch", "_eh_watch"}, set(watchers),
                         "activity: the 0056 / 0057 / 0070 watchers are found")
    for name, src in sorted(watchers.items()):
      with self.subTest(watcher=name):
        self.assertNotIn("_driver_gas", src, f"{name} reads the light-throttle predicate (review A1)")
        self.assertNotIn("dt.pressed", src, f"{name} reads the light-throttle gate (review A1)")
        if name in ("_ss_watch", "_sh_watch", "_eh_watch"):
          self.assertIn("bool(CS.out.gasPressed)", src, f"{name}: the driver's real gas still disarms it")

  def test_a_light_press_at_a_stop_never_releases_the_hold(self):
    """review B2: a stop reached with the driver's light foot on: the hold layers (0056 clamp, 0057 strong hold) stay
    armed and the law holds exactly as with no foot at all - whereas a real gasPressed press of the same length
    disarms them (today's rule for the driver's gas: the test can see the layers react)"""
    def script(d, foot):
      d.run(100, -1.0, 3.0)                                                       # moving: the clamp arms
      d.run(40, -1.0, 0.0, standstill=True, **({foot: True} if foot else {}))     # the stop, the foot on
      d.run(300, -1.0, 0.0, standstill=True, **({foot: True} if foot == "acl" else {}))   # the light foot stays
      return d
    none, light, gas = script(_Drive("1"), None), script(_Drive("1"), "acl"), script(_Drive("1"), "gas")
    self.assertGreater(none.b.ss_clamp_engagements, 0, "activity: the clamp engages at this stop")
    self.assertEqual((none.at, none.act), (light.at, light.act), "the light foot changes nothing at a stop")
    self.assertEqual((none.b.ss_clamp_engagements, none.b.sh_engagements),
                     (light.b.ss_clamp_engagements, light.b.sh_engagements))
    self.assertTrue(light.b.dt.light and not light.b.dt.pressed, "activity: the foot counts, the gate never acts")
    self.assertNotEqual(none.wire(100), gas.wire(100), "activity: a real gasPressed press does release here")

  def test_our_pedal_never_ends_a_driver_episode(self):
    """the extension rule, moving: the driver's light foot holds a soft demand off, the foot clears (hold-off running),
    then OUR pedal throttles (a launch; the flag, ours, on). The hold-off does not run out under our throttle - it lasts
    to 0.1 s after our last ENABLE frame (the length of the panda's 100 ms exclusion; the panda would ACCEPT a brake
    frame there: its exclusion refuses OUR throttle after a brake frame, never the reverse - a comfort rule), no longer,
    and the press's grace still bounds what it withholds"""
    d = _Drive("1").run(COUNTS + 5, -0.6, 1.0, acl=True)             # the driver's light foot: 5 demand frames held off
    d.run(3, -0.6, 1.0)                                              # the foot clears: the hold-off runs
    start = d.f
    d.run(60, 0.6, 1.0, acl=True, pedal=0.05)                        # our launch: our pedal on, the flag (ours) on
    self.assertEqual({"driver_light_gas_holdoff"}, {d.why[f] for f in range(start, d.f)}, "held off under our pedal")
    last_on = d.b.dt._pedal_on_frame                                 # our last ENABLE frame
    off = d.f
    d.run(120, -0.6, 1.0)                                            # our pedal off, the flag gone, a soft demand
    end = last_on + EXCL
    held = [f for f in range(off, d.f) if d.why[f] == "driver_light_gas_holdoff"]
    self.assertEqual(list(range(off, end)), held, "to 0.1 s after our last throttle frame, not before, not after")
    self.assertEqual([], d.actuating(start, end), "no brake frame under our throttle or its tail")
    self.assertTrue(d.actuating(end), "activity: the soft demand brakes after it")
    self.assertLess(d.b.dt._grace_used, GRACE, "activity: the grace was not what ended it")

  def test_a_later_launch_is_not_vetoed(self):
    """an episode that has run out is over: a later launch of ours (our pedal on, the flag ours) is today's law"""
    d = _Drive("1").run(150, -2.0, 0.0, standstill=True)
    d.run(30, -0.5, 0.0, standstill=True, acl=True)                    # an episode...
    d.run(200, -2.0, 0.0, standstill=True)                             # ...that runs out; the stop is held again
    self.assertTrue(d.actuating(300, 380), "activity: held again")
    later = d.f
    d.run(4, 0.6, 0.5, standstill=False, pedal=0.05)                   # our launch: our pedal frame first...
    d.run(56, 0.6, 0.5, standstill=False, acl=True, pedal=0.05)        # ...then the ECU's flag follows it (ours)
    d.run(150, -0.5, 1.0, standstill=False)                            # a soft stop after it
    self.assertTrue(d.actuating(later + 60 + PEDAL_OFF + 10), "activity: the soft stop brakes")
    self.assertFalse(any(d.why[f].startswith("driver_light_gas") for f in range(later, d.f)), "nothing of the gate's")

  def test_the_reason_order(self):
    """the driver's inputs are judged before the car's own vetoes (a stale camera here), like gasPressed: the episode's
    end reason names the driver"""
    b = _brake("1")
    b.dt.note_pedal(0, 0.0)
    cs = _CS(v_ego=0.66, cam=None)
    cs.fca11_acl_act = True
    cs.fca11_driver_adc = ADC_LIGHT
    for f in range(10 - PERSIST + 1, 11):
      b.dt.step(cs, f, -0.3)
    b._planner_ask = -0.3
    self.assertEqual((False, "driver_light_gas"), b.fca11_ok(cs, 10))
    cs.fca11_acl_act = False
    b.dt.step(cs, 11, -0.3)
    self.assertEqual((False, "driver_light_gas_holdoff"), b.fca11_ok(cs, 11))

  def test_unreadable_inputs_inside_the_gate(self):
    narrow = dt.DriverThrottleGate(dt.FCA11_DT_NARROW)
    self.assertTrue(narrow._in_range(_CS(v_ego=1.0)), "activity")
    self.assertFalse(narrow._in_range(SimpleNamespace(out=SimpleNamespace())), "a speed that cannot be read is out of range")
    self.assertFalse(narrow._in_range(_CS(v_ego=float("nan"))), "a non-finite speed is out of range")
    g = dt.DriverThrottleGate(dt.FCA11_DT_BROAD)
    g.note_pedal(0, 0.0)

    class Raising:
      out = SimpleNamespace(vEgo=1.0)

      @property
      def fca11_acl_act(self):
        raise RuntimeError("bus")
    self.assertFalse(g.step(Raising(), 50, -0.3), "a flag that cannot be read is not pressed")
    self.assertFalse(g.light)
    self.assertTrue(g._latched, "and cannot judge = a needed stop: latched out")
    off = dt.DriverThrottleGate(dt.FCA11_DT_OFF)
    off.light, off._release_frame, off._acting = True, 0, True       # OFF answers nothing whatever its state
    cs = _CS(v_ego=1.0)
    self.assertEqual("", off.veto(cs, 10, -0.3))

  def test_a_truthy_non_bool_flag_is_not_pressed(self):
    for flag in (1, "1", object(), SimpleNamespace()):
      with self.subTest(flag=type(flag).__name__):
        r = _twin(lambda d, flag=flag: d.run(150, **CRAWL, acl=flag))
        self.assertEqual(r["0"].wire(), r["1"].wire())

  def test_the_log_lines(self):
    short = COUNTS + GRACE // 2                    # presses shorter than the grace: one "withheld" line each
    with unittest.mock.patch.object(dt.carlog, "info") as info:
      d = _Drive("1")
      for _ in range(dt.FCA11_DT_LOG_MAX + 3):
        d.run(short, **CRAWL, acl=True).run(HOLDOFF + 30, 0.0, 0.66)
    lines = [c.args[0] for c in info.call_args_list if "brake withheld" in c.args[0]]
    self.assertEqual(dt.FCA11_DT_LOG_MAX, len(lines))
    self.assertEqual(dt.FCA11_DT_LOG_MAX + 3, d.b.dt.episodes)
    self.assertEqual(0, d.b.dt.spent)
    self.assertIn("lead 6.7 m / -0.56 m/s", lines[0])
    self.assertIn("ask -0.30", lines[0], "the line carries the planner's ask")
    self.assertEqual(1, sum("suppressed" in c.args[0] for c in info.call_args_list))
    with unittest.mock.patch.object(dt.carlog, "info") as info:
      _Drive("1").run(COUNTS + GRACE + 10, **CRAWL, acl=True)
    spent = [c.args[0] for c in info.call_args_list if "grace used, braking resumes under the foot" in c.args[0]]
    self.assertEqual(1, len(spent), "a press that runs out of grace logs it once")
    ref = _twin(lambda d: d.run(150, **CRAWL, acl=True))
    with unittest.mock.patch.object(dt.carlog, "info", side_effect=RuntimeError("log down")):
      r = _twin(lambda d: d.run(150, **CRAWL, acl=True))
    self.assertEqual((ref["1"].at, ref["1"].act), (r["1"].at, r["1"].act), "a log failure never changes a frame")
    self.assertNotEqual(ref["0"].at, ref["1"].at, "activity: the gate acted")

def _real_ci(params):
  """The REAL CarInterface of the car's configuration (gas interceptor, standard sensor dialect) with these params."""
  from opendbc.car.car_helpers import interfaces
  from opendbc.sunnypilot.car.interfaces import setup_interfaces
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import BASE_FINGERPRINT, STD as STD_PEDAL
  fp = {i: {} for i in range(8)}
  fp[0] = {**BASE_FINGERPRINT, **STD_PEDAL}
  CarInterface = interfaces[CAR.HYUNDAI_ELANTRA_2022_NON_SCC]
  CP = CarInterface.get_params(CAR.HYUNDAI_ELANTRA_2022_NON_SCC, fp, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR.HYUNDAI_ELANTRA_2022_NON_SCC, fp, [], alpha_long=False, is_release_sp=False,
                                     docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, [{"HyundaiGasInterceptor": True}, *[{k: v} for k, v in params.items()]])
  return CarInterface(CP, CP_SP)


class TestFootPlausibility(unittest.TestCase):
  """v2 (review D4): the ECU's flag counts only with the DRIVER's own pedal reading behind it (interceptor ADC >= 395,
  the reading gasPressed compares to 420) and only once flag AND reading have held for PERSIST frames. The review's
  corpus had 280 trusted flag frames below ADC 395 in 23.7 h, in runs of at most 2 frames; each closed a brake episode
  for >= 0.5 s."""

  def test_the_drivers_reading_must_back_the_flag(self):
    for adc, acts in ((None, False), (360.0, False), (ADC_MIN - 1.0, False), (ADC_MIN - 0.01, False),
                      (float(ADC_MIN), True), (ADC_LIGHT, True), (419.0, True), (float("nan"), False),
                      (float("inf"), False), (True, False), ("x", False)):
      with self.subTest(adc=adc):
        r = _twin(lambda d, adc=adc: d.run(150, **CRAWL, acl=True, adc=adc))
        self.assertTrue(r["0"].actuating(), "activity: today's law brakes here")
        if acts:
          self.assertGreaterEqual(_first(r["1"]), COUNTS + GRACE, "a backed, persisting flag is the driver's foot")
        else:
          self.assertEqual((r["0"].at, r["0"].act), (r["1"].at, r["1"].act), "no reading behind it: today's law")
          self.assertFalse(any(w.startswith("driver_light_gas") for w in r["1"].why.values()))

  def test_a_blip_is_not_a_foot(self):
    """isolated 1-2 frame flag runs (the corpus shape; there below ADC 395) never withhold a frame, at a light reading
    or below it; PERSIST frames below the reading neither. PERSIST frames at a light reading do (the test can see it)."""
    def script(d, n_on, adc):
      for k in range(400):
        d.step(**CRAWL, acl=(k % 25) < n_on, adc=adc)
    for n_on, adc in ((1, ADC_LIGHT), (PERSIST - 1, ADC_LIGHT), (1, 380.0), (PERSIST - 1, 390.0), (PERSIST, 394.0),
                      (25, 380.0)):
      with self.subTest(n_on=n_on, adc=adc):
        r = _twin(lambda d, n_on=n_on, adc=adc: script(d, n_on, adc))
        self.assertTrue(r["0"].actuating(), "activity")
        self.assertEqual((r["0"].at, r["0"].act), (r["1"].at, r["1"].act), "a blip must not withhold a frame")
        self.assertFalse(any(w.startswith("driver_light_gas") for w in r["1"].why.values()))
    r = _twin(lambda d: script(d, PERSIST, ADC_LIGHT))
    self.assertNotEqual(r["0"].at, r["1"].at, "positive control: a persisting, backed flag is a foot")

  def test_the_reading_end_to_end_through_the_real_car_interface(self):
    """carstate_ext publishes the gasPressed reading itself (get_interceptor_gas off the sensor frame) as
    CS.fca11_driver_adc, every tick"""
    from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _sensor_frame
    CI = _real_ci({"HyundaiFca11Brake": "1"})
    self.assertIsNone(CI.CS.fca11_driver_adc, "no reading before the first tick")
    t = 0
    for i, adc in enumerate((350, 394, 395, 405, 419, 420, 421, 380)):
      t += 10_000_000
      ret = CI.update([(t, [(*_sensor_frame(gi.STANDARD_IDS, adc, i), 0), (0x260, _ems16(1, i), 0)])])[0]
      self.assertEqual(float(adc), CI.CS.fca11_driver_adc)
      self.assertEqual(adc > 420, bool(ret.gasPressed), "the same reading as gasPressed")

  def test_the_cue_reaches_carstatesp(self):
    """review D5: carstate_ext copies the controller's CS.fca11_driver_throttle into CarStateSP.fca11DriverThrottle on
    every tick - only with FCA11 braking armed"""
    for armed, params in ((True, {"HyundaiFca11Brake": "1"}), (False, {})):
      with self.subTest(armed=armed):
        CI = _real_ci(params)
        self.assertEqual(armed, bool(CI.CP_SP.fca11Brake), "activity: the arming the test means")
        t = 0
        for i, cue in enumerate((False, True, True, False, True)):
          t += 10_000_000
          CI.CS.fca11_driver_throttle = cue
          ret_sp = CI.update([(t, [(0x260, _ems16(0, i), 0)])])[1]
          self.assertEqual(cue and armed, bool(ret_sp.fca11DriverThrottle))

  def test_a_reader_that_cannot_be_built_never_raises(self):
    """review D6.2: the EMS16 reader is built inside the CarState update; if it ever raised, every update would raise"""
    import opendbc.sunnypilot.car.hyundai.carstate_ext as cse
    with unittest.mock.patch.object(cse, "Ems16AclAct", side_effect=RuntimeError("dbc")) as ctor:
      CI = _real_ci({"HyundaiFca11Brake": "1"})
      t = 0
      for i in range(5):
        t += 10_000_000
        CI.update([(t, [(0x260, _ems16(1, i), 0)])])
        self.assertFalse(CI.CS.fca11_acl_act)
    self.assertEqual(1, ctor.call_count, "built once, never retried per tick")
    self.assertIsNone(CI.CS._fca11_acl_reader)


# ---------------------------------------------------------------------------------------------------------------- (d)
class _GasPath:
  """The REAL GasInterceptorCarController (+ its Fca11LongBrake) of the car's configuration, frame by frame into the REAL
  panda TX hook (libsafety, the TestHyundaiFca11LongSafety fixture), the pedal frame offered first (the host's append
  order). Every frame is kept; the pedal frames are decoded with the PRODUCTION pedal DBC parser."""

  def __init__(self, mode="1"):
    from opendbc.sunnypilot.car.hyundai.tests.test_fca11_sub_bite_exclusion import _ci
    from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _Fca11CS, _fca11_cam_frame
    import opendbc.safety.tests.test_hyundai as th
    with _mode_file(mode):
      self.ci = _ci()
    self.tc = th.TestHyundaiFca11LongSafety_0("test_needs_controls_and_heartbeat")
    self.tc.setUp()
    self.tc._open_window()
    self.cs = _Fca11CS(v_ego=3.0, cam=(0, _fca11_cam_frame(alive=5)))
    self.cmd = int(self.ci.CC.interceptor_ids.command_addr)
    self.pedal_parser = CANParser(gi.GAS_INTERCEPTOR_DBC, [(self.cmd, 0)], 0)
    self.rows = []
    self.t = 0

  def step(self, ask, v=3.0, acl=False, lead=None):
    from opendbc.safety.tests.libsafety import libsafety_py
    f = len(self.rows)
    self.cs.out.vEgo = v
    self.cs.fca11_acl_act = acl
    self.cs.fca11_driver_adc = ADC_LIGHT if acl else 360.0   # v2 (D4): the driver's reading behind the flag
    self.cs.fca11_lead_drel_m, self.cs.fca11_lead_vrel_mps = lead if lead else (None, None)
    self.cs.fca11_lead_one = object() if lead else None
    self.cs.fca11_now_nanos = f * 10_000_000
    self.cs.interceptor_state = 0
    c = structs.CarControl()
    c.enabled = c.latActive = c.longActive = True
    c.actuators.accel = ask
    sends = self.ci.CC.create_gas_command(c, self.cs, f, 0)     # camera frame at t 0, "now" 0: always fresh
    gas = next((bytes(d) for a, d, _s in sends if a == self.cmd), None)
    brake = [bytes(d) for a, d, _s in sends if a == fl.FCA11_ADDR]
    self.t += 10_000
    self.tc.safety.set_timer(2_000_000 + self.t)
    for m in (self.tc._user_brake_msg(False), self.tc._user_gas_msg(0), self.tc._interceptor_user_gas(0),
              self.tc._gear_msg(5), self.tc._wheel_msg(self.tc.IN_WINDOW_RAW)):
      self.tc._rx(m)
    gas_cmd = enable = None
    if gas is not None:
      # the pedal DBC's own decode: GAS_COMMAND carries an offset (raw 0 = -55.126, "no command"), so "throttle" is the
      # decoded ENABLE bit; the panda judges the raw GAS_COMMAND bytes 0-3 (both are checked to agree below)
      self.pedal_parser.update([(f + 1, [(self.cmd, gas, 0)])])
      gas_cmd = float(self.pedal_parser.vl[self.cmd]["GAS_COMMAND"])
      enable = bool(self.pedal_parser.vl[self.cmd]["ENABLE"])
    self.rows.append(dict(f=f, gas=gas, gas_cmd=gas_cmd, enable=enable,
                          gas_ok=None if gas is None else bool(self.tc._tx(libsafety_py.make_CANPacket(self.cmd, 0, gas))),
                          brake=brake, brake_ok=[bool(self.tc._tx(libsafety_py.make_CANPacket(fl.FCA11_ADDR, 0, d)))
                                                 for d in brake]))
    return self

  def run(self, n, ask, **kw):
    for _ in range(n):
      self.step(ask, **kw)
    return self

  def refused(self):
    return [r["f"] for r in self.rows if r["gas_ok"] is False or not all(r["brake_ok"])]

  def overlap(self):
    """the panda's rule on raw bytes: a pedal frame with GAS_COMMAND bytes 0-3 non-zero within 100 ms (10 frames,
    this frame included) after an actuating 0x38D frame"""
    last_act, out = None, []
    for r in self.rows:
      if any(_actuating(d) for d in r["brake"]):
        last_act = r["f"]
      if r["gas"] is not None and any(r["gas"][:4]) and last_act is not None and r["f"] - last_act <= 10:
        out.append(r["f"])
    return out


class TestRealGasPathAndPanda(unittest.TestCase):
  def test_the_decoder_reads_real_throttle(self):
    g = _GasPath("1").run(30, 0.8).run(30, -0.3, v=0.66)
    sent = [r for r in g.rows if r["gas"] is not None]
    self.assertTrue(any(r["enable"] for r in sent), "activity: openpilot throttle")
    self.assertTrue(any(not r["enable"] for r in sent), "activity: zero frames")
    for r in sent:
      self.assertEqual(bool(any(r["gas"][:4])), r["enable"], "the decoded ENABLE must match the panda's raw-byte rule")
      if r["enable"]:
        self.assertGreater(r["gas_cmd"], -55.126 + 1.0, "a live command decodes above the DBC's zero offset")

  def test_the_pedal_frames_reach_the_gate(self):
    g = _GasPath("1").run(30, 0.8)
    gate = g.ci.CC.fca11_brake.dt
    last_on = max(r["f"] for r in g.rows if r["gas"] is not None and r["gas"][4] >> 7)
    self.assertEqual(last_on, gate._pedal_on_frame)
    self.assertFalse(gate.pedal_off(last_on + PEDAL_OFF - 1))
    self.assertTrue(gate.pedal_off(last_on + PEDAL_OFF))

  def test_the_crawl_through_the_real_gas_path_and_panda(self):
    for mode, withheld in (("0", False), ("1", True), ("2", True)):
      with self.subTest(mode=mode):
        g = _GasPath(mode).run(150, -0.3, v=0.66, acl=True, lead=(6.7, -0.56))
        act = [r["f"] for r in g.rows if any(_actuating(d) for d in r["brake"])]
        self.assertTrue(act, "the law brakes (v2: after the grace under a resting foot)")
        self.assertEqual(withheld, act[0] >= COUNTS + GRACE, f"first brake frame {act[0]}")
        self.assertEqual([], g.refused(), "the panda refused a frame")
        self.assertFalse(any(r["enable"] for r in g.rows if r["gas"] is not None), "openpilot throttled")

  def test_the_driver_cue_through_the_real_controller(self):
    """review D5: the controller publishes CS.fca11_driver_throttle (-> CarStateSP.fca11DriverThrottle -> the existing
    fca11CameraBraking event, worded for the foot) from the first withheld frame to CUE frames after the last; OFF
    never; nothing before the foot withholds anything"""
    for mode in ("0", "1", "2"):
      with self.subTest(mode=mode):
        g = _GasPath(mode)
        cue, held = [], []
        for _ in range(150):
          g.step(-0.3, v=0.66, acl=True, lead=(6.7, -0.56))
          cue.append(bool(g.cs.fca11_driver_throttle))
          held.append(bool(g.ci.CC.fca11_brake.dt.withheld))
        w = [f for f, h in enumerate(held) if h]
        if mode == "0":
          self.assertEqual(([], []), (w, [f for f, c in enumerate(cue) if c]), "OFF: nothing withheld, no cue")
          continue
        self.assertEqual(GRACE, len(w), "activity: the grace was withheld, then braking resumed")
        self.assertEqual(list(range(w[0], min(150, w[-1] + CUE))), [f for f, c in enumerate(cue) if c])

  def test_the_cue_window(self):
    g = dt.DriverThrottleGate(dt.FCA11_DT_BROAD)
    self.assertFalse(g.cue_at(0), "no withheld frame yet")
    g._cue_until = 100 + CUE
    self.assertEqual([False, True, True, False], [g.cue_at(f) for f in (99, 100, 100 + CUE - 1, 100 + CUE)])
    self.assertFalse(g.cue_at("x"), "a frame that cannot be judged: no cue, no raise")
    self.assertEqual(CUE, dt.FCA11_DT_CUE_FRAMES)
    off = dt.DriverThrottleGate(dt.FCA11_DT_OFF)
    off._cue_until = 100 + CUE
    self.assertFalse(off.cue_at(100), "OFF never cues")

  def _mixed(self, g):
    rng = random.Random(11)
    for k in range(40):
      ask = (0.6, -1.0, -0.4, -2.0)[k % 4]
      g.run(rng.randrange(15, 60), ask, v=3.0, acl=rng.random() < 0.5, lead=(9.0, -1.0) if k % 3 == 0 else None)
    return g

  def test_no_throttle_within_100_ms_of_a_brake_frame(self):
    for mode in ("0", "1", "2"):
      with self.subTest(mode=mode):
        g = self._mixed(_GasPath(mode))
        self.assertTrue(any(any(_actuating(d) for d in r["brake"]) for r in g.rows), "activity: brake frames")
        self.assertTrue(any(r["enable"] for r in g.rows if r["gas"] is not None), "activity: throttle frames")
        self.assertEqual([], g.overlap())
        self.assertEqual([], g.refused())

  def test_a_broken_variant_shows_the_overlap(self):
    with unittest.mock.patch.object(fl.Fca11LongBrake, "gas_hold", new_callable=unittest.mock.PropertyMock,
                                    return_value=False):
      g = self._mixed(_GasPath("1"))
    self.assertTrue(g.overlap(), "the checker must see throttle under the brake when the gas hold is broken")
    self.assertTrue(any(r["gas_ok"] is False for r in g.rows), "and the panda must refuse those pedal frames")


# ---------------------------------------------------------------------------------------------------------------- (e)
def _replay_dc(mode):
  """The car's own logged inputs (V.ROWS) through the real law: the PRODUCTION parser + the lane's reader on the logged
  EMS16 bytes, the logged camera frames, the logged pedal frames (production pedal decode) reported to the gate in the
  real order (after the decision of the frame they belong to); v2 (D4): the driver's ADC off the logged GAS_SENSOR_R
  frames through the production pedal decode (get_interceptor_gas, the gasPressed reading). Returns per row (tr, level
  sent or None, actuating, trusted flag, reason, the gate's foot (light), driver ADC)."""
  b = _brake(mode)
  ems = CANParser(PT_DBC, [], 0)
  _ = ems.vl["EMS16"]
  reader = dt.Ems16AclAct(PT_DBC)
  ped = CANParser(gi.GAS_INTERCEPTOR_DBC, [("GAS_COMMAND_R", 0)], 0)
  sens = CANParser(gi.GAS_INTERCEPTOR_DBC, [("GAS_SENSOR_R", 0)], 0)
  cam = None
  prev, out = [], []
  for i, r in enumerate(V.ROWS):
    (tr, v, a, sst, gasp, brk, gear, en, la, ask, lead, e16, gs, camf, p700, _b38) = r
    t = int(round((tr + 1000.0) * 1e9))
    ems.update([(t, [(0x260, bytes.fromhex(h), 0) for h in e16])])
    acl = reader.update(ems)
    if gs:
      sens.update([(t, [(0x701, bytes.fromhex(h), 0) for h in gs])])
    adc = float(gi.get_interceptor_gas(sens, "GAS_SENSOR_R"))
    if camf:
      cam = (t, bytes.fromhex(camf[-1]))
    cs = _CS(v_ego=v, a_ego=a, gas=bool(gasp), brake=bool(brk), standstill=bool(sst), gear=D if gear == 2 else P,
             cam=cam, now=t)
    cs.fca11_cam_frames = [(t, bytes.fromhex(h)) for h in camf]
    cs.fca11_lead_drel_m, cs.fca11_lead_vrel_mps = lead if lead else (None, None)
    cs.fca11_lead_one = SimpleNamespace(status=True, dRel=lead[0], vRel=lead[1], vLead=v + lead[1], aLeadK=0.0,
                                        modelProb=1.0, radar=False) if lead else None
    cs.fca11_acl_act = acl
    cs.fca11_driver_adc = adc
    cs.fca11_esc_ack = True
    cs.fca11_esc_standstill = bool(sst)
    cs.fca11_wheel_max_kph = v * 3.6
    b.observe_echo(prev)
    b._last_why = ""
    sends = b.update(_cc(ask, bool(la), bool(en)), cs, i, STD)
    prev = [(128, bytes(s.dat)) for s in sends]
    lvl = act = None
    for s in sends:
      lvl, act = fl._get_bits(s.dat, 8, 8), _actuating(bytes(s.dat))
    for h in p700:                                   # the pedal frames this row's decision was followed by
      ped.update([(t, [(0x700, bytes.fromhex(h), 0)])])
      g = ped.vl["GAS_COMMAND_R"]
      b.dt.note_pedal(i, g["GAS_COMMAND"] / 255.0 if g["ENABLE"] else 0.0)
    out.append((tr, lvl, act, acl, b._last_why, b.dt.light, adc))
  return out


class TestLoggedDc(unittest.TestCase):
  def _rows(self, out, lo, hi):
    return [x for x in out if lo <= x[0] < hi]

  def test_the_trusted_flag_on_the_real_frames(self):
    out = _replay_dc("1")
    on = self._rows(out, 299.41, 300.03)
    self.assertGreater(sum(x[3] for x in on) / len(on), 0.95, "the ECU flag was on through 4:59.41-5:00.03")
    self.assertFalse(any(x[3] for x in self._rows(out, 297.0, 297.75)), "and off at 4:57.0-4:57.75 (ADC < 400)")

  def test_todays_law_rises_at_4_59_55(self):
    w = self._rows(_replay_dc("0"), 299.40, 300.04)
    act = [x for x in w if x[2]]
    self.assertTrue(act, "activity: today's law must brake under the driver's light throttle at 4:59.55")
    self.assertGreaterEqual(max(x[1] for x in act), 5)

  def test_the_gate_holds_the_rise_off_for_the_grace_only(self):
    """v2 (D1): at 4:59.4-5:00.0 the driver's light foot rested ~0.6 s while today's law rose 0 -> 7 under it. The gate
    holds the brake off for the press's 0.3 s of demand after the foot counts, then the law brakes under the foot (the
    foot stayed: owner rule 2) - later and lower than today's rise. The foot counts only with the driver's reading."""
    base = self._rows(_replay_dc("0"), 299.40, 300.04)
    base_act = [x for x in base if x[2]]
    self.assertTrue(base_act, "activity")
    for mode in ("1", "2"):
      with self.subTest(mode=mode):
        out = _replay_dc(mode)
        w = self._rows(out, 299.40, 300.04)
        vetoed = [x[0] for x in w if x[4] in ("driver_light_gas", "driver_light_gas_holdoff")]
        self.assertTrue(vetoed, "activity: the gate held the brake off")
        self.assertLessEqual(len(vetoed), GRACE, "never more than the press's grace")
        act = [x for x in w if x[2]]
        self.assertEqual([], [x[0] for x in act if x[0] <= vetoed[-1]], "no brake frame while it held off")
        self.assertGreater(act[0][0] if act else 1e9, base_act[0][0], "the rise starts later than today's")
        self.assertLess(max((x[1] for x in act), default=0), max(x[1] for x in base_act), "and ends lower")
        # v2 (D4): the foot counts on the PERSIST-th consecutive trusted-flag row with the driver's ADC >= 395
        self.assertTrue(all(x[6] >= ADC_MIN for x in out if x[5]), "the foot counted without the driver's reading")

  def test_the_4_57_8_run_is_never_cut(self):
    """v2 (D1): the 4:57.8 run was already braking when the flag came at 4:58.25 - an open episode is never cut, so the
    wire is today's (the overlap there stays, as the owner's fail-toward-braking rule decides)"""
    off, on = _replay_dc("0"), _replay_dc("1")
    first_flag = min(x[0] for x in on if x[3] and x[0] > 297.5)
    self.assertAlmostEqual(298.25, first_flag, delta=0.02)
    self.assertTrue([x for x in self._rows(off, first_flag, 298.34) if x[2]], "activity: today's law still brakes")
    self.assertEqual([x[1:3] for x in self._rows(off, 297.0, 298.34)], [x[1:3] for x in self._rows(on, 297.0, 298.34)])
    self.assertTrue(any(x[5] for x in self._rows(on, first_flag, 298.34)), "activity: the foot counted there")


# ---------------------------------------------------------------------------------------------------------------- (f)
class TestPins(unittest.TestCase):
  def test_constants(self):
    self.assertEqual(HOLDOFF, dt.FCA11_DT_HOLDOFF_FRAMES)
    self.assertEqual(fl.GAS_HOLDOFF_FRAMES, dt.FCA11_DT_HOLDOFF_FRAMES, "the same hold-off as gasPressed (0038)")
    self.assertEqual(fl.FCA11_ONSET_BYPASS_ACCEL, dt.FCA11_DT_HARD_ASK, "'hard' = the law's own genuine hard demand")
    self.assertEqual(fl.FCA11_AEB_GAP_M, dt.FCA11_DT_STOP_GAP_M, "the gap a stop defends = the law's own")
    self.assertEqual((PEDAL_OFF, HARD_ASK, HARD_TTC, MOVING_V, NARROW_V),
                     (dt.FCA11_DT_PEDAL_OFF_FRAMES, dt.FCA11_DT_HARD_ASK, dt.FCA11_DT_HARD_TTC_S, dt.FCA11_DT_MOVING_V,
                      dt.FCA11_DT_NARROW_V))
    self.assertEqual((ADC_MIN, PERSIST, GRACE, STOP_GAP, STOP_DECEL),
                     (dt.FCA11_DT_ADC_MIN, dt.FCA11_DT_PERSIST_FRAMES, dt.FCA11_DT_GRACE_FRAMES, dt.FCA11_DT_STOP_GAP_M,
                      dt.FCA11_DT_STOP_DECEL))
    self.assertLess(GRACE, HOLDOFF, "the grace stays below the law's own 0.5 s gas hold-off")
    self.assertEqual("/data/fca11_driver_throttle", dt.FCA11_DT_MODE_FILE)

  def test_the_panda_hold_off_and_the_enable_threshold(self):
    here = os.path.dirname(__file__)
    with open(os.path.join(here, "../../../../safety/modes/hyundai.h")) as fh:
      src = fh.read()
    m = re.search(r"#define HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US (\d+)U", src)
    x = re.search(r"#define HYUNDAI_FCA11_LONG_BRAKE_THROTTLE_EXCL_US (\d+)U", src)
    assert m is not None and x is not None
    self.assertEqual(HOLDOFF * 10_000, int(m.group(1)))
    self.assertEqual((EXCL * 10_000, EXCL), (int(x.group(1)), dt.FCA11_DT_EXCL_FRAMES), "the panda's 100 ms exclusion")
    from opendbc.sunnypilot.car import create_gas_interceptor_command
    pk = CANPacker(gi.GAS_INTERCEPTOR_DBC)
    for gas in (0.0, dt.FCA11_DT_PEDAL_ENABLE, dt.FCA11_DT_PEDAL_ENABLE * 1.5, 0.05):
      enable = create_gas_interceptor_command(pk, gas, 0)[1][4] >> 7
      self.assertEqual(bool(enable), gas > dt.FCA11_DT_PEDAL_ENABLE, f"ENABLE at gas {gas}")

  def test_the_wiring_sites(self):
    import inspect
    self.assertIn("self.dt.veto(CS, frame", inspect.getsource(fl.Fca11LongBrake.fca11_ok))
    self.assertIn("self.dt.step(CS, frame, CC.actuators.accel, self)", inspect.getsource(fl.Fca11LongBrake._update_law))
    self.assertIn("self.fca11_brake.dt.note_pedal(frame, 0. if clear else self.gas)",
                  inspect.getsource(gi.GasInterceptorCarController.create_gas_command))

# ---------------------------------------------------------------------------------------------------------------- (g)
class _Model:
  """An independent statement of the rule (literals only): what the gate must answer on each frame. v2: the driver's
  reading and persistence (D4), moving only, never with the law's episode open, the needed verdict (hard, stop-aware)
  latched until the law has been idle HOLDOFF frames, and GRACE brake-demand frames per press (D1 / D2 / B1 / B2)."""

  def __init__(self, mode):
    self.mode, self.on_frame, self.light_prev, self.acting_prev, self.release = mode, None, False, False, None
    self.wired = False
    self.run = 0                 # v2 (D4): consecutive frames of (flag AND driver ADC >= ADC_MIN)
    self.latched, self.idle = False, 0
    self.press, self.used, self.gone = False, 0, None
    self.gas_prev, self.gas_release = False, None

  @staticmethod
  def law_accel(ask, lead):
    """the law's own closing-lead demand (fca11_long._closing_demand on the car's instance), from literals"""
    if lead is None:
      return ask
    d, closing = lead[0], -lead[1]
    if not (0.0 < d <= 40.0) or closing < 1.0:
      return ask
    return min(ask, max(-(closing * closing) / (2.0 * max(d - 4.0, 1.0)), -3.4))

  @staticmethod
  def needed(v, ask, lead):
    if v < MOVING_V:
      return False
    if ask <= HARD_ASK:
      return True
    if lead is None:
      return False
    d, closing = lead[0], -lead[1]
    if closing <= 0.05:
      return False
    if d / closing <= HARD_TTC:
      return True
    room = d - STOP_GAP
    return room <= 0.0 or closing * closing / (2.0 * room) >= STOP_DECEL

  def frame(self, f, v, ask, acl, lead, adc, gas, open_ep, hold=False):
    """(the gate's answer, whether an earlier fca11_ok rule - the driver's real gas or its 0.5 s hold-off - answers
    first). `open_ep` is the law's episode state the gate sees (the previous frame's); `hold` (review A1) the law's
    stop-hold layers holding or latched as the gate sees them (the previous frame's), or a CarState standstill."""
    if self.gas_prev and not gas:
      self.gas_release = f
    self.gas_prev = gas
    earlier = gas or (self.gas_release is not None and f - self.gas_release < HOLDOFF)
    pedal_off = self.wired and (self.on_frame is None or f - self.on_frame >= PEDAL_OFF)
    self.run = self.run + 1 if (acl is True and adc is not None and adc >= ADC_MIN) else 0
    light = self.mode != "0" and self.run >= PERSIST and pedal_off
    if light and not self.press:              # a new press: a new grace only after the foot was off > 0.5 s
      if self.gone is None or f - self.gone > HOLDOFF:
        self.used = 0
      self.press = True
    if light:
      self.gone = f                           # the last frame the foot counted
    accel = self.law_accel(ask, lead)
    needed = self.needed(v, ask, lead)
    if needed:
      self.latched, self.idle = True, 0
    elif self.latched:
      if open_ep:
        self.idle = 0
      else:
        self.idle += 1
        if self.idle >= HOLDOFF:
          self.latched, self.idle = False, 0
    demand = (-accel) - 0.365 * (1.0 - math.exp(-max(0.0, v) / 6.4)) > 0.0
    in_range = v >= MOVING_V and (self.mode == "1" or v < NARROW_V)
    acting = (self.mode != "0" and in_range and not hold and not needed and not self.latched and not open_ep and
              self.used < GRACE)
    if self.light_prev and not light and self.acting_prev:
      self.release = f
    if self.release is not None and f - self.release < HOLDOFF and self.on_frame is not None and f - self.on_frame < EXCL:
      self.release = max(self.release, self.on_frame + EXCL - HOLDOFF)   # it lasts to 0.1 s after our last ENABLE
    if needed or self.latched:
      self.release = None
    holdoff = self.release is not None and f - self.release < HOLDOFF
    if not light and not holdoff:
      self.press = False
    self.light_prev, self.acting_prev = light, acting
    why = ""
    if acting:
      why = "driver_light_gas" if light else ("driver_light_gas_holdoff" if holdoff else "")
    if why and not earlier and demand:
      self.used += 1
    return why, earlier

  def pedal(self, f, gas):
    self.wired = True
    if gas > 0.001:
      self.on_frame = f


def _scenario(seed, n_seg=40):
  rng = random.Random(seed)
  out = []
  for _ in range(n_seg):
    v = rng.choice((0.0, 0.0, 0.2, 0.3, 0.66, 1.5, 1.99, 2.0, 3.0, 8.0, 20.0))
    # v2: more soft demand and more let-go than hard asks, so presses reach the grace and latches clear
    ask = rng.choice((-2.0, -1.5, -1.2, -1.19, -0.8, -0.8, -0.6, -0.3, -0.3, 0.0, 0.5, 0.5))
    lead = rng.choice((None, None, None, (6.7, -0.56), (30.0, -2.0), (5.0, 1.0), (12.0, -3.0), (12.5, -3.0),
                       (4.5, -1.0), (3.5, -0.3)))   # v2: the last three are needed by the stop-aware rule only
    adc = rng.choice((None, 360.0, ADC_MIN - 1.0, float(ADC_MIN), ADC_LIGHT, ADC_LIGHT, 419.0))   # v2 (D4)
    foot = rng.choice(("rest", "rest", "flicker", "rare", "off"))    # v2: resting presses long enough for the grace
    ours = rng.random() < 0.4                                         # our pedal throttles in this segment
    gasy = rng.random() < 0.15                                        # the driver's real gas in this segment (its
    for _ in range(rng.randrange(5, 70)):                             # 0.5 s hold-off answers before the gate)
      p = rng.random()
      acl = {"rest": True, "off": False}.get(foot, p < (0.85 if foot == "flicker" else 0.15))
      gas = gasy and rng.random() < 0.05
      pedal = 0.05 if (ours and rng.random() < 0.05) else 0.0
      out.append((v, ask, acl, gas, lead, pedal, adc))
  return out


def _lockstep(seed, mode, gate_cls=None, law_patch=None):
  """Drive the real law with the scenario; return the list of frames where it disagrees with the model or sends an
  actuating frame while the model says the gate holds the brake off."""
  sc = _scenario(seed)
  ctx = law_patch() if law_patch else contextlib.nullcontext()
  bad = []
  with ctx:
    d = _Drive(mode)
    if gate_cls is not None:
      d.b.dt.__class__ = gate_cls
    m = _Model(mode)
    for f, (v, ask, acl, gas, lead, pedal, adc) in enumerate(sc):
      hold = v < 0.05 or any(bool(getattr(d.b, n, False)) for n in HOLDING_FLAGS)   # _Drive: standstill = v < 0.05
      want, earlier = m.frame(f, v, ask, acl, lead, adc, gas, bool(d.b._actuating), hold)
      d.step(ask, v, acl=acl, gas=gas, lead=lead, pedal=pedal, adc=adc)
      if f % 2 == 0:
        m.pedal(f, pedal)
      got = d.why[f]
      if not earlier:
        got_dt = got if got.startswith("driver_light_gas") else ""
        if got_dt != want:
          bad.append((f, "reason", want, got))
        if want and d.act.get(f):
          bad.append((f, "actuating", want, d.at.get(f)))
  return bad


class TestLockstep(unittest.TestCase):
  SEEDS = range(20)

  def test_the_gate_is_the_rule(self):
    for mode in ("1", "2"):
      for seed in self.SEEDS:
        with self.subTest(mode=mode, seed=seed):
          self.assertEqual([], _lockstep(seed, mode)[:5])

  def test_off_never_acts(self):
    for seed in self.SEEDS:
      with self.subTest(seed=seed):
        self.assertEqual([], _lockstep(seed, "0")[:5])

  def test_broken_variants_fail_it(self):
    class NoHard(dt.DriverThrottleGate):
      def hard(self, CS, ask):
        return False

    class NoPedal(dt.DriverThrottleGate):
      def pedal_off(self, frame):
        return True

    class NoHoldoff(dt.DriverThrottleGate):
      def step(self, CS, frame, ask, brake=None):
        r = super().step(CS, frame, ask, brake)
        self._release_frame = None
        return r

    class NoRange(dt.DriverThrottleGate):
      def _in_range(self, CS):
        return True

    class HoldoffAlways(dt.DriverThrottleGate):
      def step(self, CS, frame, ask, brake=None):
        light_prev = self._light_prev
        r = super().step(CS, frame, ask, brake)
        if light_prev and not r:
          self._release_frame = frame
        return r

    class NoAdc(dt.DriverThrottleGate):   # v2 (D4): the flag alone, the driver's reading ignored
      @staticmethod
      def _foot_plausible(CS):
        return getattr(CS, "fca11_acl_act", False) is True

    class NoLatch(dt.DriverThrottleGate):   # v2 (D2): the needed verdict re-checked every frame
      def _latch_step(self, needed, open_ep):
        self._latched = False

    class CutsOpen(dt.DriverThrottleGate):  # v2 (D1): blind to the law's open episode
      def step(self, CS, frame, ask, brake=None):
        return super().step(CS, frame, ask, SimpleNamespace(_actuating=False,
                                                            _closing_demand=lambda CS_, a: brake._closing_demand(CS_, a)))

    class Standstill(dt.DriverThrottleGate):   # v2 (B2): acts below the moving speed
      def _in_range(self, CS):
        return bool(self.mode == dt.FCA11_DT_BROAD or float(CS.out.vEgo) < dt.FCA11_DT_NARROW_V)

    class NoStopAware(dt.DriverThrottleGate):   # v2 (B2): `needed` = `hard` only
      def needed(self, CS, ask):
        return self.hard(CS, ask)

    class NoHold(dt.DriverThrottleGate):   # review A1: blind to an engaged / latched stop hold
      @staticmethod
      def _hold_applies(CS, brake):
        return False

    class AllDemand(dt.DriverThrottleGate):   # v2: every refused frame spends grace, demand or not
      @staticmethod
      def _demand_of(CS, accel):
        return True

    def no_veto():
      return unittest.mock.patch.object(dt.DriverThrottleGate, "veto", lambda self, CS, frame, ask: "")

    def no_persist():                     # v2 (D4): a single flag frame counts
      return unittest.mock.patch.object(dt, "FCA11_DT_PERSIST_FRAMES", 1)

    def no_grace():                       # v2 (D1): the foot may hold the brake off for ever
      return unittest.mock.patch.object(dt, "FCA11_DT_GRACE_FRAMES", 10 ** 6)

    for name, mode, cls, patch in (("hard", "1", NoHard, None), ("pedal", "1", NoPedal, None),
                                   ("holdoff", "1", NoHoldoff, None), ("range", "2", NoRange, None),
                                   ("holdoff_always", "1", HoldoffAlways, None), ("no_veto", "1", None, no_veto),
                                   ("adc", "1", NoAdc, None), ("persist", "1", None, no_persist),
                                   ("latch", "1", NoLatch, None), ("cuts_open", "1", CutsOpen, None),
                                   ("standstill", "1", Standstill, None), ("stop_aware", "1", NoStopAware, None),
                                   ("all_demand", "1", AllDemand, None), ("grace", "1", None, no_grace),
                                   ("hold", "1", NoHold, None)):
      with self.subTest(broken=name):
        self.assertTrue(any(_lockstep(seed, mode, cls, patch) for seed in self.SEEDS), f"{name}: the property held")


if __name__ == "__main__":
  unittest.main()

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
  (c) the gate on the real law: a crawl into a stopped queue (the 1dc shape) opens nothing under a light throttle; an
      open episode closes with its passive frame on the next slot; the 0.5 s hold-off; the hard-ask and TTC carve-outs
      (and no hold-off around them); a hold at a standstill releases; our own pedal (0.2 s) and an unwired instance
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
CRAWL = dict(v=0.66, accel=-0.30, lead=(6.7, -0.56))   # route 1dc 4:59.55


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


def _blind_predicate():
  """the deliberately broken variant of round 2: the gate still vetoes, but its predicate (`pressed`) never fires - every
  hold layer that should disarm on it (0056, 0057, and 0070 where present) is blind to the light throttle"""
  step = dt.DriverThrottleGate.step

  def blind(self, CS, frame, ask):
    r = step(self, CS, frame, ask)
    self.pressed = False
    return r
  return unittest.mock.patch.object(dt.DriverThrottleGate, "step", blind)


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
class TestGateOnTheLaw(unittest.TestCase):
  def test_crawl_into_a_stopped_queue_opens_nothing_under_a_light_throttle(self):
    def script(d):
      d.run(150, **CRAWL, acl=True)
    r = _twin(script)
    self.assertTrue(r["0"].actuating(), "activity: today's law must brake in this scenario")
    self.assertGreaterEqual(max(r["0"].wire()), 4)
    self.assertEqual([], r["1"].actuating(), "a light driver throttle must open no brake episode")
    self.assertEqual("driver_light_gas", r["1"].why[149])

  def test_an_open_episode_closes_with_its_passive_frame_on_the_next_slot(self):
    d = _Drive("1").run(150, **CRAWL)
    self.assertTrue(d.actuating(100), "activity: the episode must be open before the flag")
    n = d.f
    for _ in range(PERSIST + 1):
      d.step(**CRAWL, acl=True)
    counts = n + PERSIST - 1                 # v2 (D4): the foot counts on its PERSIST-th frame
    slot = counts + (counts % 2)
    self.assertIn(slot, d.at, "the next send slot must carry the close frame")
    self.assertFalse(d.act[slot], "the close frame is PASSIVE")
    d.run(60, **CRAWL, acl=True)
    self.assertEqual([], d.actuating(slot), "nothing actuating while the foot counts")

  def test_the_hold_off_after_the_flag_clears(self):
    d = _Drive("1").run(40, **CRAWL, acl=True)
    clear = d.f
    d.run(200, **CRAWL)
    first = d.actuating(clear)
    self.assertTrue(first, "braking must resume after the hold-off")
    self.assertGreaterEqual(first[0], clear + HOLDOFF, "no actuating frame inside the hold-off")
    self.assertEqual("driver_light_gas_holdoff", d.why[clear])
    self.assertEqual("driver_light_gas_holdoff", d.why[clear + HOLDOFF - 1])
    self.assertNotIn(d.why[clear + HOLDOFF], ("driver_light_gas", "driver_light_gas_holdoff"))
    # a flicker that persists (PERSIST frames) restarts the clock; a shorter blip is not a foot (v2, D4) and does not
    d2 = _Drive("1").run(40, **CRAWL, acl=True).run(30, **CRAWL).run(PERSIST, **CRAWL, acl=True)
    again = d2.f
    d2.run(120, **CRAWL)
    self.assertGreaterEqual(d2.actuating(again)[0], again + HOLDOFF)
    ref = _Drive("1").run(40, **CRAWL, acl=True).run(30 + PERSIST - 1, **CRAWL).run(120, **CRAWL)
    d3 = _Drive("1").run(40, **CRAWL, acl=True).run(30, **CRAWL).run(PERSIST - 1, **CRAWL, acl=True)
    d3.run(120, **CRAWL)
    self.assertEqual(ref.at, d3.at, "a blip must not restart the hold-off (the wire is the no-blip wire)")
    self.assertLess(d3.actuating(40)[0], 70 + HOLDOFF, "activity: braking resumed from the FIRST clear")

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
    self.assertEqual([], r["1"].actuating(), "just above the hard ask the light throttle owns the brake")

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
    self.assertTrue(g.hard(cs(3.0, (8.0, -2.0)), -0.3), "TTC exactly 4.0 s: hard")
    self.assertFalse(g.hard(cs(3.0, (8.0 + 1e-6, -2.0)), -0.3), "TTC just above 4.0 s: not hard")

  def test_a_closing_lead_at_a_short_ttc_is_never_touched(self):
    for lead, hard in (((12.0, -3.0), True), ((11.0, -3.0), True), ((12.3, -3.0), False), ((12.0, -0.04), False),
                       ((12.0, 0.03), False), ((12.0, 3.0), False), (None, False)):
      with self.subTest(lead=lead):
        r = _twin(lambda d, lead=lead: d.run(120, -0.8, 3.0, acl=True, lead=lead))
        self.assertTrue(r["0"].actuating(), "activity")
        if hard:
          self.assertEqual(r["0"].wire(), r["1"].wire())
        else:
          self.assertEqual([], r["1"].actuating())

  def test_no_hold_off_around_a_hard_request(self):
    # light throttle on a soft ask (withheld), then a hard ask with the foot still there: braking at once (bypass)
    fresh = _Drive("1").run(40, 0.0, 3.0).run(30, -1.5, 3.0, acl=True).actuating(40)
    self.assertTrue(fresh, "activity: a hard request from a quiet start brakes")
    d = _Drive("1").run(40, -0.6, 3.0, acl=True)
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
    d2 = _Drive("1").run(40, -0.6, 3.0, acl=True).run(5, -0.6, 3.0)
    self.assertEqual("driver_light_gas_holdoff", d2.why[44], "activity: the hold-off is running")
    d2.run(20, -1.5, 3.0)
    back = d2.f
    self.assertTrue(d2.actuating(back - 4), "activity: the hard request is braking")
    d2.run(30, -0.6, 3.0)
    self.assertEqual(list(range(back + back % 2, d2.f, 2)), d2.actuating(back))

  def test_a_hold_at_a_standstill_releases_and_moving_starts_at_0_3(self):
    d = _Drive("1").run(150, -2.0, 0.0, standstill=True)
    self.assertGreaterEqual(max(d.wire(100)), 30, "activity: today's standstill hold")
    n = d.f
    d.run(40, -2.0, 0.0, standstill=True, acl=True)
    self.assertEqual([], d.actuating(n + PERSIST - 1),
                     "owner: the carve-out is for MOVING; a hold the driver presses out of releases")
    for v, kept in ((MOVING_V - 0.01, False), (MOVING_V, True)):
      with self.subTest(v=v):
        r = _twin(lambda d, v=v: d.run(120, -1.5, v, acl=True, standstill=False))
        self.assertTrue(r["0"].actuating(), "activity")
        self.assertEqual(kept, bool(r["1"].actuating()))

  def test_our_own_pedal_never_counts(self):
    on = 40
    d = _Drive("1")
    for k in range(on + 1):
      d.step(**CRAWL, pedal=0.05 if k == on else 0.0)
    self.assertEqual(on, d.b.dt._pedal_on_frame)
    d.run(PEDAL_OFF - 1, **CRAWL, acl=True)
    self.assertFalse(any(d.why[f].startswith("driver_light_gas") for f in range(on + 1, on + PEDAL_OFF)))
    d.step(**CRAWL, acl=True)
    self.assertEqual("driver_light_gas", d.why[on + PEDAL_OFF], "0.2 s after our last ENABLE frame it is the driver")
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
    for v, acts in ((NARROW_V - 0.1, True), (NARROW_V, False), (2.5, False)):
      with self.subTest(v=v):
        r = _twin(lambda d, v=v: d.run(120, -0.8, v, acl=True), modes=("0", "2"))
        self.assertTrue(r["0"].actuating(), "activity")
        if acts:
          self.assertEqual([], r["2"].actuating())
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
      for seed in range(6):
        with self.subTest(mode=mode, seed=seed):
          d = _Drive(mode)
          seen = 0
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
            self.assertGreater(seen, 0, "activity")
          else:
            self.assertEqual(0, seen, "OFF: never pressed")

  def test_the_hold_layers_disarm_on_the_predicate(self):
    """0056 (clamp) / 0057 (strong hold) watchers: at a standstill the predicate disarms them exactly like gasPressed"""
    b = _brake("1")
    for layer, armed in (("_ss_watch", "_ss_armed"), ("_sh_watch", "_sh_armed")):
      for pressed, gas, want in ((False, False, True), (True, False, False), (False, True, False)):
        with self.subTest(layer=layer, pressed=pressed, gas=gas):
          setattr(b, armed, True)
          b.dt.pressed = pressed
          b._planner_ask = -1.0
          getattr(b, layer)(_CS(v_ego=0.0, standstill=True, gas=gas), -1.0)
          self.assertEqual(want, getattr(b, armed))
    b.dt.pressed = False
    self.assertFalse(b._driver_gas(_CS(v_ego=0.0, standstill=True)))
    self.assertTrue(b._driver_gas(_CS(v_ego=0.0, standstill=True, gas=True)))

  def test_every_hold_layer_that_yields_to_gas_yields_to_the_light_throttle(self):
    """Merge tripwire (L4(ii) delta review D9): a hold-layer watcher (Fca11LongBrake._<x>_watch) that lets the driver's
    gas disarm it must consult the light-throttle predicate too, or it re-applies its brake at +4 per frame after the
    0.5 s hold-off while the driver's foot rests below 420. A lane merged onto this one with such a watcher (the 0070
    floor's _eh_watch reads gasPressed only) fails here until it reads self._driver_gas(CS) - a clean textual merge can
    never ship the overlap silently. On this lane alone: the 0056 / 0057 watchers."""
    import inspect
    watchers = {n: inspect.getsource(f) for n, f in inspect.getmembers(fl.Fca11LongBrake, inspect.isfunction)
                if re.fullmatch(r"_[a-z0-9]+_watch", n)}
    self.assertLessEqual({"_ss_watch", "_sh_watch"}, set(watchers), "activity: the 0056 / 0057 watchers are found")
    for name, src in sorted(watchers.items()):
      with self.subTest(watcher=name):
        if "CS.out.gasPressed" in src or "_driver_gas" in src:
          self.assertTrue("self._driver_gas(CS)" in src or "self.dt.pressed" in src,
                          f"{name} yields to gasPressed but not to the driver's light throttle (FORK 202 / D9)")

  def test_a_light_press_at_a_stop_is_gas_for_the_hold_layers(self):
    """A stop reached with the driver's light throttle on: after the flag clears and the 0.5 s hold-off ends, the planner
    still asks to stop. The standstill clamp must stay disarmed for the stop - exactly as after a gasPressed press of the
    same length (frame for frame the same wire) - so it cannot come back at +4 per sent frame under the foot. A variant
    whose hold layers ignore the predicate shows the clamp coming back (the test can see it)."""
    def script(d, foot):
      d.run(100, -1.0, 3.0)                                       # moving: the clamp arms for the next stop
      if foot == "gas":                                           # v2 (D4): the light foot counts on its PERSIST-th
        d.run(PERSIST - 1, -1.0, 0.0, standstill=True)            # frame, so the gas twin presses from that frame
      d.run(40 - (PERSIST - 1 if foot == "gas" else 0), -1.0, 0.0, standstill=True, **{foot: True})   # the stop
      d.run(300, -1.0, 0.0, standstill=True)                      # foot gone, the planner still asks to stop
      return d

    light = script(_Drive("1"), "acl")
    gas = script(_Drive("1"), "gas")
    self.assertTrue(light.actuating(200), "activity: the law brakes again after the hold-off")
    self.assertLessEqual(light.b.ss_clamp_engagements, 1, "at most the stop's first frames, before the foot counts")
    self.assertEqual((gas.b.ss_clamp_engagements, gas.b.sh_engagements), (light.b.ss_clamp_engagements, light.b.sh_engagements))
    self.assertEqual(gas.wire(140), light.wire(140), "a light press is gas for the brake: the same wire after it")
    with _blind_predicate():
      broken = script(_Drive("1"), "acl")
    self.assertGreaterEqual(broken.b.ss_clamp_engagements, 1, "the unwired variant: the clamp holds through the foot")
    self.assertNotEqual(light.wire(140), broken.wire(140), "and the hold layers put the brake back under the foot")

  def test_our_pedal_never_ends_a_driver_episode(self):
    """the stacked replay's 1ba 19:36.84 case: the driver's light foot at a held stop, then OUR launch (our pedal ENABLE,
    the flag now ours). The episode the driver started must not run out under our throttle - the hold-off lasts to
    0.1 s after our last ENABLE frame (the length of the panda's 100 ms exclusion), no longer - so no brake frame is
    offered under our own throttle or the foot (the panda would ACCEPT such a frame: its exclusion refuses OUR throttle
    after a brake frame, never the reverse - this is a comfort rule), and none is delayed past that"""
    d = _Drive("1").run(150, -2.0, 0.0, standstill=True)
    self.assertGreaterEqual(max(d.wire()), 30, "activity: the stop is held")
    d.run(30, -0.5, 0.0, standstill=True, acl=True)                  # the driver's light foot: released
    start = d.f
    d.run(120, 0.6, 0.5, standstill=False, acl=True, pedal=0.05)       # our launch: our pedal on, the flag (ours) on
    self.assertEqual({"driver_light_gas_holdoff"}, {d.why[f] for f in range(start + 1, d.f)}, "held off under our pedal")
    last_on = d.b.dt._pedal_on_frame                                   # our last ENABLE frame
    off = d.f
    d.run(120, -0.5, 1.0, standstill=False)                            # our pedal off, the flag gone, a soft stop ask
    end = last_on + EXCL                                               # the panda's 100 ms after our last ENABLE frame
    held = [f for f in range(off, d.f) if d.why[f] == "driver_light_gas_holdoff"]
    self.assertEqual(list(range(off, end)), held, "to 0.1 s after our last throttle frame, not before, not after")
    self.assertEqual([], d.actuating(start, end), "no brake frame under our throttle or its tail")
    self.assertTrue(d.actuating(end), "activity: the soft stop brakes after it")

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
    g = dt.DriverThrottleGate(dt.FCA11_DT_BROAD)
    g.note_pedal(0, 0.0)

    class Raising:
      out = SimpleNamespace(vEgo=1.0)

      @property
      def fca11_acl_act(self):
        raise RuntimeError("bus")
    self.assertFalse(g.step(Raising(), 50, -0.3), "a flag that cannot be read is not pressed")
    self.assertFalse(g.light)
    off = dt.DriverThrottleGate(dt.FCA11_DT_OFF)
    off.light, off._release_frame = True, 0       # OFF answers nothing whatever its state
    cs = _CS(v_ego=1.0)
    self.assertEqual("", off.veto(cs, 10, -0.3))

  def test_a_truthy_non_bool_flag_is_not_pressed(self):
    for flag in (1, "1", object(), SimpleNamespace()):
      with self.subTest(flag=type(flag).__name__):
        r = _twin(lambda d, flag=flag: d.run(150, **CRAWL, acl=flag))
        self.assertEqual(r["0"].wire(), r["1"].wire())

  def test_the_log_lines(self):
    with unittest.mock.patch.object(dt.carlog, "info") as info:
      d = _Drive("1")
      for _ in range(dt.FCA11_DT_LOG_MAX + 3):
        d.run(60, **CRAWL, acl=True).run(60, **CRAWL)
    lines = [c.args[0] for c in info.call_args_list if "brake withheld" in c.args[0]]
    self.assertEqual(dt.FCA11_DT_LOG_MAX, len(lines))
    self.assertEqual(dt.FCA11_DT_LOG_MAX + 3, d.b.dt.episodes)
    self.assertIn("lead 6.7 m / -0.56 m/s", lines[0])
    self.assertEqual(1, sum("suppressed" in c.args[0] for c in info.call_args_list))
    with unittest.mock.patch.object(dt.carlog, "info", side_effect=RuntimeError("log down")):
      r = _twin(lambda d: d.run(150, **CRAWL, acl=True))
    self.assertEqual([], r["1"].actuating(), "a log failure never changes a frame")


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
          self.assertEqual([], r["1"].actuating(), "a backed, persisting flag is the driver's foot")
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
    for mode, brakes in (("0", True), ("1", False), ("2", False)):
      with self.subTest(mode=mode):
        g = _GasPath(mode).run(150, -0.3, v=0.66, acl=True, lead=(6.7, -0.56))
        act = [r["f"] for r in g.rows if any(_actuating(d) for d in r["brake"])]
        self.assertEqual(brakes, bool(act))
        self.assertEqual([], g.refused(), "the panda refused a frame")
        self.assertFalse(any(r["enable"] for r in g.rows if r["gas"] is not None), "openpilot throttled")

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

  def test_the_gate_removes_the_rise(self):
    for mode in ("1", "2"):
      with self.subTest(mode=mode):
        out = _replay_dc(mode)
        self.assertEqual([], [x[0] for x in self._rows(out, 299.40, 300.04) if x[2]], "a brake frame under the flag")
        self.assertEqual([], [x[0] for x in out if x[5] and x[2]], "an actuating frame on a row the foot counts")
        # v2 (D4): the foot counts on the PERSIST-th consecutive trusted-flag row with the driver's ADC >= 395
        self.assertTrue(all(x[6] >= ADC_MIN for x in out if x[5]), "the foot counted without the driver's reading")
        reasons = {x[4] for x in self._rows(out, 299.41, 300.03)}
        self.assertIn("driver_light_gas", reasons)

  def test_the_4_57_8_run_is_cut_when_the_flag_comes(self):
    off, on = _replay_dc("0"), _replay_dc("1")
    first_flag = min(x[0] for x in on if x[3] and x[0] > 297.5)
    self.assertAlmostEqual(298.25, first_flag, delta=0.02)
    self.assertTrue([x for x in self._rows(off, first_flag, 298.34) if x[2]], "activity: today's law still brakes")
    self.assertEqual([], [x[0] for x in self._rows(on, first_flag + 0.011, 298.34) if x[2]])


# ---------------------------------------------------------------------------------------------------------------- (f)
class TestPins(unittest.TestCase):
  def test_constants(self):
    self.assertEqual(HOLDOFF, dt.FCA11_DT_HOLDOFF_FRAMES)
    self.assertEqual(fl.GAS_HOLDOFF_FRAMES, dt.FCA11_DT_HOLDOFF_FRAMES, "the same hold-off as gasPressed (0038)")
    self.assertEqual(fl.FCA11_ONSET_BYPASS_ACCEL, dt.FCA11_DT_HARD_ASK, "'hard' = the law's own genuine hard demand")
    self.assertEqual((PEDAL_OFF, HARD_ASK, HARD_TTC, MOVING_V, NARROW_V),
                     (dt.FCA11_DT_PEDAL_OFF_FRAMES, dt.FCA11_DT_HARD_ASK, dt.FCA11_DT_HARD_TTC_S, dt.FCA11_DT_MOVING_V,
                      dt.FCA11_DT_NARROW_V))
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
    self.assertIn("self.dt.step(CS, frame, CC.actuators.accel)", inspect.getsource(fl.Fca11LongBrake._update_law))
    self.assertIn("self.fca11_brake.dt.note_pedal(frame, 0. if clear else self.gas)",
                  inspect.getsource(gi.GasInterceptorCarController.create_gas_command))


# ---------------------------------------------------------------------------------------------------------------- (g)
class _Model:
  """An independent statement of the rule (literals only): what the gate must answer on each frame."""

  def __init__(self, mode):
    self.mode, self.on_frame, self.light_prev, self.acting_prev, self.release = mode, None, False, False, None
    self.wired = False
    self.run = 0                 # v2 (D4): consecutive frames of (flag AND driver ADC >= ADC_MIN)

  def hard(self, v, ask, lead):
    if v < MOVING_V:
      return False
    if ask <= HARD_ASK:
      return True
    return bool(lead is not None and lead[1] < -0.05 and lead[0] / -lead[1] <= HARD_TTC)

  def frame(self, f, v, ask, acl, lead, adc):
    pedal_off = self.wired and (self.on_frame is None or f - self.on_frame >= PEDAL_OFF)
    self.run = self.run + 1 if (acl is True and adc is not None and adc >= ADC_MIN) else 0
    light = self.mode != "0" and self.run >= PERSIST and pedal_off
    hard = self.hard(v, ask, lead)
    in_range = self.mode == "1" or v < NARROW_V
    acting = self.mode != "0" and in_range and not hard
    if self.light_prev and not light and self.acting_prev:
      self.release = f
    if self.release is not None and f - self.release < HOLDOFF and self.on_frame is not None and f - self.on_frame < EXCL:
      self.release = max(self.release, self.on_frame + EXCL - HOLDOFF)   # it lasts to 0.1 s after our last ENABLE
    if hard:
      self.release = None
    self.light_prev, self.acting_prev = light, acting
    if not acting:
      return ""
    if light:
      return "driver_light_gas"
    return "driver_light_gas_holdoff" if self.release is not None and f - self.release < HOLDOFF else ""

  def pedal(self, f, gas):
    self.wired = True
    if gas > 0.001:
      self.on_frame = f


def _scenario(seed, n_seg=40):
  rng = random.Random(seed)
  out = []
  for _ in range(n_seg):
    v = rng.choice((0.0, 0.0, 0.2, 0.3, 0.66, 1.5, 1.99, 2.0, 3.0, 8.0, 20.0))
    ask = rng.choice((-2.0, -1.5, -1.2, -1.19, -0.8, -0.3, 0.0, 0.5))
    lead = rng.choice((None, None, (6.7, -0.56), (12.0, -3.0), (30.0, -2.0), (5.0, 1.0)))
    adc = rng.choice((None, 360.0, ADC_MIN - 1.0, float(ADC_MIN), ADC_LIGHT, ADC_LIGHT, 419.0))   # v2 (D4)
    for _ in range(rng.randrange(5, 70)):
      acl = rng.random() < (0.85 if rng.random() < 0.5 else 0.15)
      gas = rng.random() < 0.02
      pedal = 0.05 if rng.random() < 0.03 else 0.0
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
      want = m.frame(f, v, ask, acl, lead, adc)
      d.step(ask, v, acl=acl, gas=gas, lead=lead, pedal=pedal, adc=adc)
      if f % 2 == 0:
        m.pedal(f, pedal)
      got = d.why[f]
      if not gas and d.b.dt is not None:
        got_dt = got if got.startswith("driver_light_gas") else ""
        if got_dt and got_dt != want:
          bad.append((f, "reason", want, got))
        if want and got not in (want, "gas_holdoff") and not got.startswith("driver_light_gas"):
          bad.append((f, "missing", want, got))
      if want and d.act.get(f):
        bad.append((f, "actuating", want, d.at.get(f)))
  return bad


class TestLockstep(unittest.TestCase):
  SEEDS = range(12)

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
      def step(self, CS, frame, ask):
        r = super().step(CS, frame, ask)
        self._release_frame = None
        return r

    class NoRange(dt.DriverThrottleGate):
      def _in_range(self, CS):
        return True

    class HoldoffAlways(dt.DriverThrottleGate):
      def step(self, CS, frame, ask):
        light_prev = self._light_prev
        r = super().step(CS, frame, ask)
        if light_prev and not r:
          self._release_frame = frame
        return r

    class NoAdc(dt.DriverThrottleGate):   # v2 (D4): the flag alone, the driver's reading ignored
      @staticmethod
      def _foot_plausible(CS):
        return getattr(CS, "fca11_acl_act", False) is True

    def no_veto():
      return unittest.mock.patch.object(dt.DriverThrottleGate, "veto", lambda self, CS, frame, ask: "")

    def no_persist():                     # v2 (D4): a single flag frame counts
      return unittest.mock.patch.object(dt, "FCA11_DT_PERSIST_FRAMES", 1)

    for name, mode, cls, patch in (("hard", "1", NoHard, None), ("pedal", "1", NoPedal, None),
                                   ("holdoff", "1", NoHoldoff, None), ("range", "2", NoRange, None),
                                   ("holdoff_always", "1", HoldoffAlways, None), ("no_veto", "1", None, no_veto),
                                   ("adc", "1", NoAdc, None), ("persist", "1", None, no_persist)):
      with self.subTest(broken=name):
        self.assertTrue(any(_lockstep(seed, mode, cls, patch) for seed in self.SEEDS), f"{name}: the property held")


if __name__ == "__main__":
  unittest.main()

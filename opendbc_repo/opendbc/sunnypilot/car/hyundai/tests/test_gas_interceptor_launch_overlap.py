"""Launch scenarios for the pedal + FCA11 brake path, and two rules every launch must keep.

Restored for patch 0058: test_fca11_fast_launch_release.py builds its drives from the helpers here. The original file
(2026-11-25) also tested a "launch overlap" (pedal while the brake is still releasing). That code was never shipped and is
ruled out as a design, so its tests are not here.

Everything runs through the REAL gas path, GasInterceptorCarController.create_gas_command on the car's own CarInterface
(Elantra 2022 non-SCC, pedal + FCA11 with the car's switches: StandstillClamp, GasRiseLag,
PedalHoldFit, PedalDeliveryLaw), and is judged by the CAN frames that come out:

  (a) with 0058's fast release OFF, every frame of eleven scenarios is the one the car's tree sent before 0058 (GOLDEN)
  (b) no pedal within 11 frames of a braking 0x38D (the panda refuses it there), with the fast release ON and OFF
"""
import hashlib
import random
import unittest
from unittest import mock

from opendbc.car import structs
import opendbc.sunnypilot.car.hyundai.fca11_long as fl
from opendbc.sunnypilot.car.hyundai.launch_style import LAUNCH_BY_PERSONALITY
from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _Fca11CS, _fca11_cam_frame, BASE_FINGERPRINT
from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import STD as PEDAL_STD
from opendbc.sunnypilot.car.hyundai.tests.test_fca11_standstill_clamp import _gen_inputs

STD = fl.PERSONALITY_STANDARD
D = structs.CarState.GearShifter.drive
PEDAL_ADDRS = (0x200, 0x700)

# the car's own switches (drive initData, 2026-11-24): the configuration the deployed law runs in
CAR_PARAMS = [{"HyundaiGasInterceptor": True}, {"HyundaiFca11Brake": True}, {"HyundaiFca11StandstillClamp": True},
              {"HyundaiGasRiseLag": True}, {"HyundaiPedalHoldFit": True}, {"HyundaiPedalDeliveryLaw": True}]


def _ci():
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.hyundai.values import CAR
  from opendbc.sunnypilot.car.interfaces import setup_interfaces
  car = CAR.HYUNDAI_ELANTRA_2022_NON_SCC
  fp = {i: {} for i in range(8)}
  fp[0] = {**BASE_FINGERPRINT, **PEDAL_STD}
  CarInterface = interfaces[car]
  CP = CarInterface.get_params(car, fp, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, car, fp, [], alpha_long=False, is_release_sp=False, docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, list(CAR_PARAMS))
  CI = CarInterface(CP, CP_SP)
  b = CI.CC.fca11_brake
  assert b.enabled and b.ss_clamp and CI.CC.gas_rise_lag and CI.CC.hold_fit, "not the car's configuration"
  return CI


def _cc(accel, long_active=True):
  cc = structs.CarControl()
  cc.enabled = cc.latActive = True
  cc.longActive = long_active
  cc.actuators.accel = accel
  return cc


def _cam_braking_frame(alive):
  b = bytearray(_fca11_cam_frame(alive=alive))
  b[1] = 12                                                   # CR_VSM_DecCmd: the CAMERA itself is braking
  from opendbc.car.hyundai.hyundaican import hyundai_checksum
  b[7] = hyundai_checksum(bytes(b[:7]))
  return bytes(b)


def _frame(**kw):
  s = dict(accel=0.0, v=0.0, ss=False, gas=False, brake=False, gear=D, la=True, cam="ok")
  s.update(kw)
  return s


def _seg(n, accel, v, ss=False, **kw):
  return [_frame(accel=accel, v=v, ss=ss, **kw) for _ in range(n)]


def _approach():
  out = _seg(150, 0.3, 4.0) + _seg(100, -1.0, 3.0)
  for v in (2.0, 1.5, 1.0, 0.6, 0.3, 0.15, 0.09):
    out += _seg(10, -0.6, v)
  return out


def _hold(n=300):
  return _seg(n, -2.0, 0.0, ss=True)


def _scenarios():
  """name -> per-frame input list. Deterministic (seeded); identical on every tree this file runs on."""
  sc = {}
  sc["hold_launch"] = _approach() + _hold() + _seg(200, 0.5, 0.0, ss=True) + _seg(100, 0.6, 1.0)
  sc["hold_launch_big"] = _approach() + _hold() + _seg(120, 1.6, 0.0, ss=True) + _seg(100, 1.6, 2.0)
  # the planner changes its mind in the tail: the ask goes negative (the level re-applies), then positive again
  sc["hold_reapply"] = (_approach() + _hold() + _seg(30, 0.5, 0.0, ss=True) + _seg(25, -1.5, 0.0, ss=True) +
                        _seg(60, 0.5, 0.0, ss=True) + _seg(60, 0.6, 1.0))
  # an ask that drops to exactly 0 for two frames in every 6 through the whole release (too short for the law to
  # re-apply, so the level keeps falling; two frames so that one of them is always a 50 Hz pedal send)
  dither = []
  for i in range(160):
    dither.append(_frame(accel=(0.0 if i % 6 in (4, 5) else 0.4), v=0.0, ss=True))
  sc["hold_dither"] = _approach() + _hold() + dither + _seg(60, 0.6, 1.0)
  # the 1ba seg-3 shape: a creep stop whose level falls at 0.13 m/s, a 0.1 s +0.09 ask blip, then the stop and a hold
  creep = _seg(100, -0.8, 1.5) + _seg(60, -0.5, 0.6)
  for v in (0.4, 0.3, 0.2, 0.15, 0.13):
    creep += _seg(10, -0.25, v)
  creep += _seg(10, 0.09, 0.12) + _seg(40, -0.4, 0.08) + _hold(200) + _seg(150, 0.5, 0.0, ss=True)
  sc["creep_blip"] = _approach() + creep
  # the camera starts braking in the middle of the release tail (and stops again)
  sc["cam_tail"] = (_approach() + _hold() + _seg(30, 0.5, 0.0, ss=True) + _seg(30, 0.5, 0.0, ss=True, cam="brk") +
                    _seg(100, 0.5, 0.0, ss=True) + _seg(50, 0.6, 1.0))
  # a driver brake tap and a longActive drop in the tail
  sc["driver_tail"] = (_approach() + _hold() + _seg(30, 0.5, 0.0, ss=True) + _seg(3, 0.5, 0.0, ss=True, brake=True) +
                       _seg(40, 0.5, 0.0, ss=True) + _hold(150) + _seg(30, 0.5, 0.0, ss=True) +
                       _seg(5, 0.5, 0.0, ss=True, la=False) + _seg(80, 0.5, 0.0, ss=True))
  # coasting and braking at speed with releases onto a positive ask (v > the launch band)
  coast = []
  for v in (20.0, 15.0, 10.0, 6.0):
    coast += _seg(80, -0.4, v) + _seg(80, -1.5, v) + _seg(60, 0.5, v) + _seg(40, -0.05, v)
  sc["coast_speed"] = coast
  # a stop and a long hold with no launch (dithering negative asks)
  sc["hold_only"] = _approach() + _hold(400) + [_frame(accel=-0.1 - 0.05 * (i % 3), v=0.0, ss=True) for i in range(300)]
  rng = random.Random(20261125)
  sc["random_clamp_gen"] = [dict(accel=s["accel"], v=s["v"], ss=s["ss"], gas=s["gas"], brake=s["brake"],
                                 gear=s["gear"], la=s["la"], cam="ok" if s["cam"] else "none")
                            for s in _gen_inputs(rng, n=4000)]
  sc["random_launch"] = _gen_launch(random.Random(1124), n=6000)
  return sc


def _gen_launch(rng, n):
  """Launch-focused random drive: approach, stop, hold of random length, then a launch whose release tail is attacked in
  about two launches out of three - ONE attack per launch, starting anywhere in its first 70 frames: a flinch (a coast /
  brake ask burst), an exact-0 ask blip, a driver brake or gas tap, a longActive drop, camera braking, a camera dropout,
  a slip (rolling at 0.05-0.3 m/s), or a dither (every 2nd-5th frame 0). About 40 % of launches are clean."""
  seq = []
  while len(seq) < n:
    v = rng.uniform(1.0, 5.0)
    while v > 0.0:
      v = max(0.0, v - rng.uniform(0.01, 0.04))
      seq.append(_frame(accel=rng.uniform(-1.5, -0.3), v=v, ss=v < 0.104))
    seq += _seg(rng.randint(60, 400), rng.choice((-2.0, -2.0, -1.2)), 0.0, ss=True)
    ask = rng.choice((0.2, 0.5, 1.0, 1.8))
    kind = rng.choice(("clean",) * 6 + ("flinch", "zero", "brake", "gas", "la", "cam_brk", "cam_none", "slip",
                                         "dither"))
    at, dur = rng.randint(0, 70), rng.randint(1, 12)
    every = rng.randint(2, 5)
    for i in range(rng.randint(60, 160)):
      kw = dict(accel=ask, v=0.0, ss=True)
      hit = at <= i < at + dur
      if kind == "flinch" and hit:
        kw["accel"] = rng.uniform(-1.5, -0.01)
      elif kind == "zero" and i == at:
        kw["accel"] = 0.0
      elif kind == "brake" and hit:
        kw["brake"] = True
      elif kind == "gas" and hit:
        kw["gas"] = True
      elif kind == "la" and hit:
        kw["la"] = False
      elif kind == "cam_brk" and hit:
        kw["cam"] = "brk"
      elif kind == "cam_none" and hit:
        kw["cam"] = "none"
      elif kind == "slip" and hit:
        kw["v"] = rng.uniform(0.05, 0.3)
        kw["ss"] = False
      elif kind == "dither" and i >= at and i % every == 0:
        kw["accel"] = 0.0
      seq.append(_frame(**kw))
    v = 0.0
    for _ in range(rng.randint(20, 120)):
      v = min(6.0, v + rng.uniform(0.0, 0.06))
      seq.append(_frame(accel=rng.uniform(0.0, 1.5), v=v, ss=v < 0.104))
  return seq[:n]


def fast_release_is(on):
  """0058's rule on or off, for every personality (it is a value per personality since 0100, on for all three)."""
  return mock.patch.dict(LAUNCH_BY_PERSONALITY, {p: row._replace(fast_release=bool(on)) for p, row in LAUNCH_BY_PERSONALITY.items()})


# the pedal gate as it was before 0083: it did not follow the driver cut (see _run's driver_cut_gate)
_GATE_BEFORE_0083 = property(lambda brake: brake.fca11_unavailable)


def _run(seq, fast_release, ci=None, driver_cut_gate=True):
  """Feed seq through create_gas_command with 0058's rule at fast_release; return per-frame records and the digest of
  every CAN frame sent. driver_cut_gate=False takes 0083's part of the pedal gate out: the recordings are older. (Three
  scenarios brake or shift and stay engaged, which selfdrived never does, so their driver cut lasts to the end.)"""
  CI = ci or _ci()
  h = hashlib.blake2b(digest_size=16)
  rec = []
  gate = fl.Fca11LongBrake.no_brakes if driver_cut_gate else _GATE_BEFORE_0083
  with fast_release_is(fast_release), mock.patch.object(fl.Fca11LongBrake, "no_brakes", gate):
    for f, s in enumerate(seq):
      if s["cam"] == "ok":
        cam = (0, _fca11_cam_frame(alive=f % 16))
      elif s["cam"] == "brk":
        cam = (0, _cam_braking_frame(alive=f % 16))
      else:
        cam = None
      cs = _Fca11CS(v_ego=s["v"], cam=cam, gear=s["gear"], brake=s["brake"], gas=s["gas"])
      cs.out.standstill = s["ss"]
      cs.out.aEgo = 0.0
      sends = CI.CC.create_gas_command(_cc(s["accel"], s["la"]), cs, f, now_nanos=0, personality=STD)
      ped = None
      b38 = None
      for a, d, bus in sends:
        h.update(f.to_bytes(4, "little") + int(a).to_bytes(4, "little") + int(bus).to_bytes(1, "little") + bytes(d) + b"|")
        if a in PEDAL_ADDRS:
          ped = bytes(d)
        elif a == 0x38D:
          b38 = bytes(d)
      rec.append(dict(f=f, s=s, ped=ped, b38=b38, cut=CI.CC.fca11_brake.blocked_until_resume))
  return rec, h.hexdigest()


def _word(d):
  return (d[0] << 8) | d[1]


def _actuating(d):
  return d is not None and (d[1] != 0 or (d[0] & 1) or ((d[2] >> 4) & 1) or ((d[3] >> 7) & 1))


def _violations_off(rec):
  """Frames that carry pedal within 11 frames (the panda's 100 ms window) of a braking host 0x38D."""
  last_act, bad = -10 ** 9, []
  for r in rec:
    if _actuating(r["b38"]):
      last_act = r["f"]
    if r["ped"] is not None and _word(r["ped"]) > 0 and r["f"] - last_act <= 11:
      bad.append(r["f"])
  return bad


# Recorded on the car's untouched opendbc before 0058 (dev e68ea5eb), 2026-11-25. Do not regenerate on a tree that has 0058.
GOLDEN = {
  "hold_launch": "7574e4854bbd4e1599abdc86c9ccaecb",
  "hold_launch_big": "7effe1560f3a79c40e5e4553c05c28fd",
  "hold_reapply": "1e6f4e7de031bcbd550957464fe3164d",
  "hold_dither": "723ef0ece85feab8d8158d730c78931c",
  "creep_blip": "4d86897b2254ff2db251fc9296b3f693",
  "cam_tail": "4527091232cd36f6fd00af8c83595843",
  "driver_tail": "fdca1969e4989538d33b37e5b57ecf6b",
  "coast_speed": "53139d67a0819bd6f7c36ad38b37837f",
  "hold_only": "e5397603512ecd0275bd6a808706574f",
  "random_clamp_gen": "345d54ea2f171d9a2ddbf1a85e860207",
  "random_launch": "eeff888552cba173f2b51e68e1c1d84a",
}


class TestBeforeTheFastRelease(unittest.TestCase):
  """(a)"""

  def test_golden_digests_with_the_fast_release_off(self):
    sc = _scenarios()
    self.assertEqual(set(sc), set(GOLDEN))
    for name, seq in sc.items():
      with self.subTest(name):
        self.assertEqual(_run(seq, fast_release=False, driver_cut_gate=False)[1], GOLDEN[name])

  def test_0083_changes_the_recorded_frames_only_to_a_zero_pedal_while_the_driver_cut_holds(self):
    """what the comparison above leaves out: the same scenarios with 0083's gate in, frame by frame"""
    zeroed = {}
    for name, seq in _scenarios().items():
      with self.subTest(name):
        for old, new in zip(_run(seq, fast_release=False, driver_cut_gate=False)[0], _run(seq, fast_release=False)[0], strict=True):
          self.assertEqual((old["b38"], old["cut"]), (new["b38"], new["cut"]), f"frame {new['f']}: braking is not touched")
          if new["cut"] and new["ped"] is not None:
            self.assertEqual(0, _word(new["ped"]), f"frame {new['f']}: pedal with the brakes cut")
          if old["ped"] != new["ped"]:
            self.assertTrue(new["cut"], f"frame {new['f']}")
            zeroed[name] = zeroed.get(name, 0) + 1
    self.assertEqual({"driver_tail", "random_clamp_gen", "random_launch"}, set(zeroed))
    self.assertGreater(min(zeroed.values()), 20)

  def test_the_digests_see_the_switch(self):
    """ON changes the launches and nothing else, so the comparison above can fail."""
    sc = _scenarios()
    for name, changes in (("hold_launch", True), ("hold_reapply", True), ("coast_speed", False), ("hold_only", False)):
      with self.subTest(name):
        self.assertEqual(_run(sc[name], fast_release=True)[1] != GOLDEN[name], changes)


class TestNoPedalWhileBraking(unittest.TestCase):
  """(b)"""

  def test_every_scenario_both_switch_states(self):
    for name, seq in _scenarios().items():
      for fast in (False, True):
        with self.subTest(name, fast_release=fast):
          rec, _ = _run(seq, fast_release=fast)
          self.assertTrue(any(_actuating(r["b38"]) for r in rec), "no braking frame: the rule was not exercised")
          self.assertTrue(any(r["ped"] is not None and _word(r["ped"]) > 0 for r in rec), "no pedal frame")
          self.assertEqual(_violations_off(rec), [])

  def test_positive_control(self):
    """without the host's own window (gas_hold) the same launch does put pedal next to a braking frame"""
    with mock.patch.object(fl.Fca11LongBrake, "gas_hold", new_callable=mock.PropertyMock, return_value=False):
      rec, _ = _run(_scenarios()["hold_launch"], fast_release=True)
    self.assertNotEqual(_violations_off(rec), [])


if __name__ == "__main__":
  unittest.main()

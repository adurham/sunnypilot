"""0063 cruise delivery map (switch file /data/cruise_delivery_map, default OFF): tables, the law, the wiring and the
invariants.

Pure-function tests on cruise_delivery.py and gas_interceptor.get_cruise_delivery_command, then the REAL controller
(CarInterface built through opendbc setup_interfaces with the car's as-found pedal keys, the lane's switch file in a
private temp dir) stepped frame by frame: OFF is the deployed controller bit for bit, launches (< 8 m/s) are untouched,
a negative ask is untouched, brake and throttle never overlap and the pedal is exactly 0 at a standstill, with the lane
ON as well as OFF.
"""
import collections
import os
import shutil
import tempfile

import numpy as np
import pytest

from opendbc.car import DT_CTRL, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from opendbc.sunnypilot.car.hyundai import cruise_delivery as cd
from opendbc.sunnypilot.car.hyundai import gas_interceptor as gi
from opendbc.sunnypilot.car.hyundai.carstate_ext import CarStateExt
from opendbc.sunnypilot.car.interfaces import setup_interfaces

CAR_UNDER_TEST = CAR.HYUNDAI_ELANTRA_2022_NON_SCC
BASE_FINGERPRINT = {0x260: 8, 0x371: 8, 0x386: 8, 0x394: 8, 0x251: 8, 0x4F1: 4, 0x340: 8}
REM = {0x701: 6}
# the car's as-found pedal-path keys (drive 2026-12-11 initData: FCA11 brake + continuous law, delivery law, rise lag,
# hold fit, pedal guard 1)
DEPLOYED = {"HyundaiGasInterceptor": True, "HyundaiPedalDeliveryLaw": True, "HyundaiGasRiseLag": True,
            "HyundaiFca11Brake": True, "HyundaiFca11AffineGain": True, "HyundaiFca11DynamicBrakes": True,
            "HyundaiFca11PedalGuard": 1, "HyundaiPedalHoldFit": True}
RATIOS = (None, 30., 56., 72., 88., 104., 132., 176., 258., 420., 700.)


def _hold(v, fit=True):
  return gi.get_hold_command(v, hold_fit=fit)


# ---------------------------------------------------------------- tables and the pure law (cruise_delivery.py)

class TestTables:
  def test_shapes_finite_and_ranges(self):
    V, A, P = cd.CRUISE_MAP_V, cd.CRUISE_MAP_ASK, cd.CRUISE_MAP_PEDAL
    assert len(P) == len(V) and all(len(row) == len(A) for row in P)
    assert all(b > a for a, b in zip(V, V[1:], strict=False)) and all(b > a for a, b in zip(A, A[1:], strict=False))
    assert all(np.isfinite(x) and 0. <= x <= gi.MAX_INTERCEPTOR_GAS for row in P for x in row)
    assert all(all(b >= a for a, b in zip(row, row[1:], strict=False)) for row in P), "the inverse must be monotone in the ask"
    R, RP = cd.CRUISE_GEAR_RBAR, cd.CRUISE_GEAR_RBAR_PEDAL
    assert len(R) == len(V) and all(len(row) == len(RP) for row in R)
    assert all(np.isfinite(x) and 40. < x < 450. for row in R for x in row)
    assert 0. < cd.CRUISE_GEAR_BETA <= 1. and 0.5 <= cd.CRUISE_GEAR_G_MIN < 1.
    assert len(cd.CRUISE_CEIL_V) == len(cd.CRUISE_CEIL_A)
    assert all(b > a for a, b in zip(cd.CRUISE_CEIL_V, cd.CRUISE_CEIL_V[1:], strict=False))

  def test_map_reaches_the_cap_only_at_the_top(self):
    # the cap is reached somewhere in every row (the top asks), never at the smallest ask node
    for row in cd.CRUISE_MAP_PEDAL:
      assert row[-1] == pytest.approx(gi.MAX_INTERCEPTOR_GAS)
      assert row[cd.CRUISE_MAP_ASK.index(0.1)] < 0.3


class TestLaw:
  @pytest.mark.parametrize("fit", [True, False])
  def test_monotone_in_ask_at_every_speed_and_gear(self, fit):
    asks = np.arange(0., 3.0, 0.005)
    for v in np.arange(8., 40.01, 0.5):
      h = _hold(v, fit)
      for r in RATIOS:
        rpm = None if r is None else r * v
        p = [cd.cruise_map_pedal(a, v, h, rpm) for a in asks]
        assert all(b >= a - 1e-12 for a, b in zip(p, p[1:], strict=False)), (v, r)

  @pytest.mark.parametrize("fit", [True, False])
  def test_ask_zero_is_exactly_the_hold_and_the_ramp_is_continuous(self, fit):
    for v in np.arange(8., 40.01, 0.25):
      h = _hold(v, fit)
      for r in RATIOS:
        rpm = None if r is None else r * v
        assert cd.cruise_map_pedal(0., v, h, rpm) == h
        assert cd.cruise_map_pedal(-1.0, v, h, rpm) == h         # a negative ask is never this law's (clamped to 0)
        lo = cd.cruise_map_pedal(cd.CRUISE_MAP_ASK_RAMP - 1e-9, v, h, rpm)
        hi = cd.cruise_map_pedal(cd.CRUISE_MAP_ASK_RAMP + 1e-9, v, h, rpm)
        assert abs(hi - lo) < 1e-6, (v, r)

  def test_continuous_in_speed(self):
    for a in (0.0, 0.05, 0.1, 0.3, 0.6, 1.0, 1.6, 2.2):
      for r in (None, 72., 176., 258.):
        prev = None
        for v in np.arange(8., 40.0, 0.02):
          p = cd.cruise_map_pedal(a, v, _hold(v), None if r is None else r * v)
          if prev is not None:
            assert abs(p - prev) < 0.004, (a, r, v)
          prev = p

  def test_never_below_the_hold(self):
    for v in np.arange(8., 40.01, 0.5):
      for a in np.arange(0., 2.6, 0.05):
        for r in RATIOS:
          assert cd.cruise_map_pedal(a, v, _hold(v), None if r is None else r * v) >= _hold(v) - 1e-12

  def test_gear_factor_is_reduction_only_and_bounded(self):
    for v in np.arange(0., 40.01, 0.5):
      for p0 in np.arange(0., 0.36, 0.02):
        for r in RATIOS:
          g = cd.gear_factor(v, p0, None if r is None else r * v)
          assert cd.CRUISE_GEAR_G_MIN <= g <= 1.
    # no / implausible / crawl-speed rpm -> no gear term
    for rpm in (None, float("nan"), float("inf"), "x", -5.0, 0.0):
      assert cd.gear_factor(20., 0.2, rpm) == 1.
    assert cd.gear_factor(4.9, 0.2, 258. * 4.9) == 1.          # below CRUISE_GEAR_V_MIN
    assert cd.gear_factor(20., 0.2, 1000. * 20.) == 1.         # 1000 rpm per m/s: not a gear
    # the mix's own gear or a higher one: exactly 1 (never adds pedal)
    for v, p0 in ((11., 0.3), (22., 0.3), (30., 0.25)):
      rbar = cd._bilinear(v, p0, cd.CRUISE_MAP_V, cd.CRUISE_GEAR_RBAR_PEDAL, cd.CRUISE_GEAR_RBAR)
      assert cd.gear_factor(v, p0, rbar * v) == 1.
      assert cd.gear_factor(v, p0, 0.8 * rbar * v) == 1.
      assert cd.gear_factor(v, p0, 1.3 * rbar * v) < 1.

  def test_second_gear_pull_away_band_gets_less_pedal(self):
    # L2: the five d9 peaks were 2nd gear (~258 rpm per m/s) at 10.1-11.6 m/s, asks 1.56-1.69, pedal 0.31-0.33,
    # delivering 2.00-2.29. The table's own high-pedal cells at 9-11 m/s are already mostly 2nd gear (rbar 238-258),
    # so the gear term bites more where the mix holds more 3rd gear (11-12 m/s); either way the pedal is well below the
    # deployed law's, and never above the map's mix value.
    cut = 0.
    for v, a in ((10.1, 1.64), (11.6, 1.66), (11.3, 1.69), (10.8, 1.56), (11.3, 1.68)):
      h = _hold(v)
      p_mix = cd.cruise_map_pedal(a, v, h, None)
      p_2nd = cd.cruise_map_pedal(a, v, h, 258. * v)
      assert p_2nd <= p_mix, (v, a, p_mix, p_2nd)
      assert p_2nd < gi.get_pedal_command(a, v, hold_fit=True) - 0.02, "clearly less pedal than the deployed law"
      cut += p_mix - p_2nd
    assert cut > 0.02, "the gear term must actually bite in the 2nd-gear band"

  def test_ceiling(self):
    assert cd.cruise_delivery_ceiling(0.) == cd.cruise_delivery_ceiling(19.) == 2.0   # no bound up to 19 m/s
    for v in np.arange(0., 60., 0.25):
      c = cd.cruise_delivery_ceiling(v)
      assert 0.3 <= c <= 2.0
    # the findings' cap row: ~0.87 at 25 m/s, ~0.6 at 29-33 m/s, minus the 0.05 margin
    assert 0.75 <= cd.cruise_delivery_ceiling(25.) <= 0.90
    for v in (29., 31., 33.):
      assert 0.45 <= cd.cruise_delivery_ceiling(v) <= 0.62
    # the ceiling is deliverable inside the 0.35 cap by the map's own table (no gear term)
    for v in np.arange(21., 35.01, 0.5):
      assert cd.map_pedal(cd.cruise_delivery_ceiling(v), v) <= gi.MAX_INTERCEPTOR_GAS + 1e-12


class TestBlendedCommand:
  @pytest.mark.parametrize("pers", [0, 1, 2])
  @pytest.mark.parametrize("fit", [True, False])
  def test_deployed_law_at_or_below_8_mps(self, pers, fit):
    for v in np.arange(0., 8.0001, 0.25):
      for a in np.arange(0., 2.6, 0.05):
        for r in (None, 258., 420.):
          assert gi.get_cruise_delivery_command(a, v, pers, fit, None if r is None else r * v) == \
            gi.get_pedal_command(a, v, pers, fit)

  def test_mapped_and_clipped_at_or_above_10_mps(self):
    for v in np.arange(10., 40.01, 0.5):
      for a in np.arange(0., 2.6, 0.1):
        want = min(max(cd.cruise_map_pedal(a, v, _hold(v), None), 0.), gi.get_personality_ceiling(v))
        assert gi.get_cruise_delivery_command(a, v, 1, True, None) == pytest.approx(want, abs=1e-12)
        assert gi.get_cruise_delivery_command(a, v, 1, True, None) <= gi.MAX_INTERCEPTOR_GAS

  def test_negative_ask_branches_unchanged(self):
    # get_law_pedal with the flag on and off must agree for every NEGATIVE ask, both negative branches
    for v in np.arange(0., 40.01, 1.0):
      for a in np.arange(-2.5, 0., 0.05):
        for cont in (True, False):
          for dl in (True, False):
            kw = dict(gas_last=0.12, hold_fit=True, cont_branch=cont, accel=a, accel_raw=a, v_ego=v, personality=1,
                      delivery_on=dl, delivery_ask=a, hand_over=False, launching=False, small_falls=False)
            assert gi.get_law_pedal(**kw, cruise_map=True, engine_rpm=258. * v) == gi.get_law_pedal(**kw)


# ---------------------------------------------------------------- the real controller

def _switch_bytes(switch):
  """the switch file's bytes for a test shorthand: True = "1\\n", False = "0\\n", None = no file, str/bytes verbatim."""
  if switch is None:
    return None
  if isinstance(switch, bool):
    return b"1\n" if switch else b"0\n"
  return switch if isinstance(switch, bytes) else str(switch).encode()


def with_switch(switch, fn):
  """fn() with the lane's switch file (cruise_delivery.CRUISE_DELIVERY_FILE) pointed at a private temp file holding
  `switch` (see _switch_bytes; a callable prepares the path itself), restored afterwards. The file is read ONCE, inside
  fn, by setup_interfaces."""
  d = tempfile.mkdtemp(prefix="l3cd-switch-")
  path = os.path.join(d, "cruise_delivery_map")
  if callable(switch):
    switch(path)
  else:
    data = _switch_bytes(switch)
    if data is not None:
      with open(path, "wb") as fh:
        fh.write(data)
  saved = cd.CRUISE_DELIVERY_FILE
  cd.CRUISE_DELIVERY_FILE = path
  try:
    return fn()
  finally:
    cd.CRUISE_DELIVERY_FILE = saved
    if os.path.exists(path) and not os.path.isdir(path):
      os.chmod(path, 0o600)
    shutil.rmtree(d, ignore_errors=True)


def _get_ci(switch, overrides=None):
  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = {**BASE_FINGERPRINT, **REM}
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  keys = {**DEPLOYED, **(overrides or {})}
  plist = [{k: v} for k, v in keys.items()]

  def build():
    setup_interfaces(CarInterface, CP, CP_SP, plist)
    return CarInterface(CP, CP_SP)
  return with_switch(switch, build)


def _cam_frame(alive=5):
  from opendbc.car.hyundai.hyundaican import hyundai_checksum
  b = bytearray(8)

  def setb(start, length, val):
    for i in range(length):
      pos = start + i
      b[pos // 8] |= ((int(val) >> i) & 1) << (pos % 8)
  setb(18, 2, 2)
  setb(22, 3, 1)
  setb(35, 4, alive)
  setb(39, 9, 255)
  setb(48, 8, 254)
  b[4] |= 0x80
  b[7] = hyundai_checksum(bytes(b[:7]))
  return bytes(b)


class _CS:
  """the CarState double the controller reads (same fields as test_gas_interceptor's _Fca11CS) + engine_rpm."""
  def __init__(self):
    self.out = structs.CarState()
    self.out.gearShifter = structs.CarState.GearShifter.drive
    self.interceptor_state = 0
    self.fca11_cam_frame = (0, _cam_frame())
    self.fca11_now_nanos = 0
    self.fca11_lead_closing = False
    self.fca11_lead_drel_m = None
    self.fca11_lead_vrel_mps = None
    self.fca11_lead_one = None
    self.pedal_long_engaged = True
    self.pedal_fault_monitor = gi.PedalFaultMonitor()
    self.engine_rpm = None

  def __getattr__(self, name):
    if name == "is_metric":
      return False
    raise AttributeError(name)


class _Arm:
  def __init__(self, cruise, overrides=None):
    self.CI = _get_ci(cruise, overrides)
    self.cs = _CS()
    self._cam = _cam_frame()
    self.frame = 0

  def step(self, ask, v, vc=255., rpm=None, active=True, drive_mode=1, personality=1, gas=False, brake=False):
    cs = self.cs
    cs.out.vEgo = float(v)
    cs.out.vCruise = float(vc)
    cs.out.standstill = v < 0.01
    cs.out.gasPressed, cs.out.brakePressed = bool(gas), bool(brake)
    cs.engine_rpm = rpm
    cc = structs.CarControl()
    cc.enabled = cc.latActive = True
    cc.longActive = bool(active)
    cc.actuators.accel = float(ask)
    now = int(self.frame * DT_CTRL * 1e9)
    cs.fca11_cam_frame = (now, self._cam)          # a fresh camera frame every tick (the brake law mirrors it)
    sends = self.CI.CC.create_gas_command(cc.as_reader(), cs, self.frame, now, int(personality), int(drive_mode))
    self.frame += 1
    ped = [bytes(d) for a, d, _ in sends if a == gi.REMAPPED_IDS.command_addr]
    brk = [bytes(d) for a, d, _ in sends if a == 0x38D]
    return dict(gas=float(self.CI.CC.gas), law=float(self.CI.CC._gas_law), ped=ped[0] if ped else None,
                brk=brk[0] if brk else None, gas_hold=bool(self.CI.CC.fca11_brake.gas_hold),
                sends=sorted((int(a), bytes(d), int(b)) for a, d, b in sends))


def _brake_level(dat):
  return None if dat is None else int(dat[1])


def _actuating(dat):
  """an FCA11 0x38D frame that asks the ESC for braking (FCA_CmdAct = byte2 bit4, level byte 1 > 0)."""
  return dat is not None and (dat[2] & 0x10) != 0 and dat[1] > 0


def _ped_live(dat):
  return dat is not None and (((dat[0] << 8) | dat[1]) > 0) and (dat[4] >> 7) == 1


def _random_sequence(rng, n):
  """asks / speeds / rpm a car can produce: cruise hover, pull-aways, kickdowns, brake asks, stops, launches."""
  out = []
  v = float(rng.uniform(0., 33.))
  i = 0
  while i < n:
    kind = rng.choice(["hover", "pull", "brake", "stop_go", "dither", "kick"])
    L = int(rng.randint(40, 400))
    for _ in range(L):
      if kind == "hover":
        a = float(rng.normal(0.0, 0.12))
      elif kind == "pull":
        a = float(rng.uniform(0.3, 1.95))
      elif kind == "brake":
        a = float(rng.uniform(-3.0, -0.3))
      elif kind == "dither":
        a = float(rng.choice([-0.4, -0.1, 0.0, 0.05, 0.3]))
      elif kind == "kick":
        a = float(rng.uniform(0.6, 1.2))
      else:
        a = -2.0 if v > 0.5 else float(rng.choice([-1.0, 0.0, 1.2]))
      v = float(np.clip(v + 0.6 * a * DT_CTRL + rng.normal(0., 0.01), 0., 38.))
      gear = 258. if (kind == "pull" and v < 12.) else (132. if kind == "kick" else
                                                         (420. if v < 4. else 3000. / max(v, 1.)))
      rpm = None if v < 1. else float(gear * v) if rng.rand() > 0.05 else None
      out.append((a, v if v > 0.02 else 0., rpm))
      i += 1
  return out


class TestController:
  def test_switch_wiring(self):
    assert _get_ci(True).CC.cruise_map is True
    assert _get_ci(True).CP_SP.cruiseDeliveryMap is True
    for off in (None, False, "0", 0, "junk", b"0"):
      ci = _get_ci(off)
      assert ci.CC.cruise_map is False and ci.CP_SP.cruiseDeliveryMap is False, off
    assert _get_ci("1").CC.cruise_map is True and _get_ci(b"1").CC.cruise_map is True

  def test_off_is_the_deployed_controller_bit_for_bit(self):
    # no switch file (the default) and a file holding "0" build the same controller, frame for frame
    rng = np.random.RandomState(7)
    seq = _random_sequence(rng, 4000)
    a, b = _Arm(None), _Arm(False)
    for ask, v, rpm in seq:
      ra, rb = a.step(ask, v, rpm=rpm), b.step(ask, v, rpm=rpm)
      assert ra["sends"] == rb["sends"] and ra["gas"] == rb["gas"]

  @pytest.mark.parametrize("seed", [1, 2, 3])
  def test_launch_and_low_speed_identical(self, seed):
    # every frame below the blend band (<= 8 m/s): ON == OFF on the wire, launches included
    rng = np.random.RandomState(seed)
    off, on = _Arm(False), _Arm(True)
    v = 0.
    for k in range(3000):
      if k % 600 < 150:
        a = -2.0 if v > 0 else 0.0           # stop and hold
      else:
        a = float(rng.uniform(0.2, 1.95))   # pull away
      v = float(np.clip(v + a * DT_CTRL, 0., 7.99))
      rpm = 420. * v if v < 4. else 258. * v
      ro, rn = off.step(a, v, rpm=rpm), on.step(a, v, rpm=rpm)
      assert ro["sends"] == rn["sends"], (k, v, a)

  def test_negative_asks_identical_when_the_carried_pedal_agrees(self):
    # from a common state (both arms at a held 0 pedal after a brake), a run of negative asks is identical at any speed
    off, on = _Arm(False), _Arm(True)
    for v in (12., 22., 31.):
      for _ in range(50):
        off.step(-2.0, v, rpm=72. * v), on.step(-2.0, v, rpm=72. * v)
      for a in np.linspace(-1.5, -0.01, 120):
        ro, rn = off.step(a, v, rpm=72. * v), on.step(a, v, rpm=72. * v)
        assert ro["sends"] == rn["sends"]

  @pytest.mark.parametrize("v", [9.5, 12., 15., 19., 23., 27., 31., 35.])
  def test_controller_continuous_through_ask_zero(self, v):
    # the published pedal just below ask 0 (the unchanged continuous negative branch) and just above it (the map) meet:
    # the map is anchored on the SAME hold the negative branch uses (HOLD_FIT on the car), so a cruise hover that
    # dithers across 0 sees no step. Settled at each ask so the rate limits are out of the comparison.
    on = _Arm(True)
    rpm = 72. * v
    for _ in range(400):
      on.step(-0.002, v, rpm=rpm)
    below = on.step(-0.002, v, rpm=rpm)["gas"]
    for _ in range(400):
      on.step(0.002, v, rpm=rpm)
    above = on.step(0.002, v, rpm=rpm)["gas"]
    assert abs(above - below) * 255. < 0.5, (v, below, above)
    assert abs(below - _hold(v)) * 255. < 0.5

  @pytest.mark.parametrize("mode", [0, 2, 3, 6, 7])
  def test_other_drive_modes_identical(self, mode):
    rng = np.random.RandomState(11 + mode)
    off, on = _Arm(False), _Arm(True)
    for ask, v, rpm in _random_sequence(rng, 2000):
      assert off.step(ask, v, rpm=rpm, drive_mode=mode)["sends"] == on.step(ask, v, rpm=rpm, drive_mode=mode)["sends"]

  def test_on_changes_the_cruise_pedal(self):
    # the lane must actually do something: at 25 m/s an ask of 0.5 commands less pedal than the deployed law
    off, on = _Arm(False), _Arm(True)
    for _ in range(300):
      ro, rn = off.step(0.5, 25., rpm=56. * 25.), on.step(0.5, 25., rpm=56. * 25.)
    assert rn["gas"] < ro["gas"] - 0.02
    # ...and at 15 m/s an ask of 0.3 more (the deployed law under-delivers there)
    off, on = _Arm(False), _Arm(True)
    for _ in range(300):
      ro, rn = off.step(0.3, 15., rpm=104. * 15.), on.step(0.3, 15., rpm=104. * 15.)
    assert rn["gas"] > ro["gas"] + 0.01

  def test_gear_term_reaches_the_published_pedal(self):
    # the controller passes CarStateExt's engine_rpm into BOTH law evaluations: a 2nd-gear pull-away at 11.6 m/s commands
    # less pedal than the same ask in the table's mix (no rpm), and the OFF controller never reads the rpm at all
    a, v = 1.66, 11.6
    no_rpm, second, off_2nd, off_none = _Arm(True), _Arm(True), _Arm(False), _Arm(False)
    for _ in range(400):
      r0, r2 = no_rpm.step(a, v, rpm=None), second.step(a, v, rpm=258. * v)
      o2, o0 = off_2nd.step(a, v, rpm=258. * v), off_none.step(a, v, rpm=None)
    assert r2["gas"] < r0["gas"] - 0.002, (r0["gas"], r2["gas"])
    assert o2["sends"] == o0["sends"], "the OFF controller must not depend on the rpm"

  @pytest.mark.parametrize("cruise", [False, True])
  @pytest.mark.parametrize("seed", [21, 22, 23, 24])
  def test_property_no_overlap_and_zero_at_standstill(self, cruise, seed):
    """Every frame of random sequences through the REAL controller (FCA11 brake law live on a fresh camera frame):
    (1) never a live pedal command and an actuating 0x38D in the same frame; (2) the pedal is exactly 0 on every frame
    the brake law holds the throttle off; (3) exactly 0 at a standstill on a non-positive ask; (4) never above 0.35."""
    rng = np.random.RandomState(seed)
    arm = _Arm(cruise)
    n_act = n_live = 0
    for ask, v, rpm in _random_sequence(rng, 6000):
      r = arm.step(ask, v, rpm=rpm)
      act = _actuating(r["brk"])
      n_act += act
      n_live += _ped_live(r["ped"])
      assert not (act and _ped_live(r["ped"])), "brake and throttle in one frame"
      if r["gas_hold"]:
        assert r["gas"] == 0.
      if v == 0. and ask <= 0.:
        assert r["gas"] == 0.
      assert r["gas"] <= gi.MAX_INTERCEPTOR_GAS
    assert n_act > 100 and n_live > 100, "the sequence must exercise both actuators"


class _FakeParser:
  def __init__(self):
    self.vl_all = {"TCU_DCT13": {"Cluster_Engine_RPM": []}}


class TestCarStateRpm:
  def _ext(self):
    cp_sp = structs.CarParamsSP()
    cp_sp.cruiseDeliveryMap = True
    return CarStateExt(structs.CarParams(), cp_sp)

  def test_newest_frame_and_staleness(self):
    ext, cp = self._ext(), _FakeParser()
    cp.vl_all["TCU_DCT13"]["Cluster_Engine_RPM"] = [1500., 1510.]
    assert ext.update_engine_rpm(cp) == 1510.
    cp.vl_all["TCU_DCT13"]["Cluster_Engine_RPM"] = []
    for _ in range(cd.ENGINE_RPM_HOLD_TICKS):
      assert ext.update_engine_rpm(cp) == 1510.
    assert ext.update_engine_rpm(cp) is None
    cp.vl_all["TCU_DCT13"]["Cluster_Engine_RPM"] = [0.]          # silent bus: raw 0 is not a reading
    assert ext.update_engine_rpm(cp) is None
    cp.vl_all["TCU_DCT13"]["Cluster_Engine_RPM"] = [2200.]
    assert ext.update_engine_rpm(cp) == 2200.

  def test_missing_message(self):
    ext = self._ext()
    cp = _FakeParser()
    cp.vl_all = {}
    for _ in range(cd.ENGINE_RPM_HOLD_TICKS + 1):
      ext.update_engine_rpm(cp)
    assert ext.engine_rpm is None

  def test_default_off(self):
    assert CarStateExt(structs.CarParams(), structs.CarParamsSP()).engine_rpm is None

  @pytest.mark.parametrize("flag", [False, True])
  def test_update_reads_rpm_only_with_the_lane_on(self, flag):
    # through CarStateExt.update_ext itself (the per-frame entry): a valid TCU_DCT13 rpm on the bus is read with the lane's
    # flag ON and never with it OFF (the OFF car layer must not even parse the gear term's input)
    cp_sp = structs.CarParamsSP()
    cp_sp.enableGasInterceptor = True
    cp_sp.cruiseDeliveryMap = flag
    ext = CarStateExt(structs.CarParams(), cp_sp)
    p = _AnyParser({"TCU_DCT13": {"Cluster_Engine_RPM": [2000.]}})
    ext.update_ext(structs.CarState(), structs.CarStateSP(), collections.defaultdict(lambda: p), 1.0)
    assert ext.engine_rpm == (2000. if flag else None)


# ---------------------------------------------------------------- the switch file (/data/cruise_delivery_map)

SWITCH_ON = (b"1", b"1\n", b" 1 \n", b"\t1\r\n", b"1" + b" " * 63)            # the last one: exactly 64 characters
SWITCH_OFF = (b"", b"\n", b"0", b"0\n", b"2", b"11", b"1 1", b"01", b"1.0", b"true", b"on", b"yes", b"garbage\n",
              b"\x001", b"1\x00", b"\xff1", b"1\xa0\n", b"1" + b" " * 64, b"\n" * 70 + b"1")


def _unreadable(path):
  with open(path, "w") as fh:
    fh.write("1\n")
  os.chmod(path, 0)


def _directory(path):
  os.makedirs(path)


def _dangling(path):
  os.symlink(path + ".missing", path)


ROOT = hasattr(os, "geteuid") and os.geteuid() == 0   # root reads a chmod-000 file: that case is skipped there


class TestSwitchFile:
  def test_the_switch_is_the_data_file(self):
    assert cd.CRUISE_DELIVERY_FILE == "/data/cruise_delivery_map"
    assert cd.CRUISE_DELIVERY_FILE_MAX == 64

  @pytest.mark.parametrize("data", SWITCH_ON)
  def test_on_contents(self, tmp_path, data):
    p = tmp_path / "cruise_delivery_map"
    p.write_bytes(data)
    assert cd.cruise_delivery_switch(str(p)) is True

  @pytest.mark.parametrize("data", SWITCH_OFF)
  def test_malformed_contents_are_off(self, tmp_path, data):
    p = tmp_path / "cruise_delivery_map"
    p.write_bytes(data)
    assert cd.cruise_delivery_switch(str(p)) is False

  @pytest.mark.parametrize("prep", [None, _directory, _dangling] + ([] if ROOT else [_unreadable]))
  def test_absent_or_unreadable_is_off_and_never_raises(self, tmp_path, prep):
    p = str(tmp_path / "cruise_delivery_map")
    if prep is not None:
      prep(p)
    assert cd.cruise_delivery_switch(p) is False
    assert cd.cruise_delivery_switch(str(tmp_path / "no_such_dir" / "cruise_delivery_map")) is False

  def test_default_path_is_looked_up_at_call_time(self, tmp_path, monkeypatch):
    p = tmp_path / "cruise_delivery_map"
    p.write_text("1\n")
    monkeypatch.setattr(cd, "CRUISE_DELIVERY_FILE", str(p))
    assert cd.cruise_delivery_switch() is True
    p.write_text("0\n")
    assert cd.cruise_delivery_switch() is False

  @pytest.mark.parametrize("switch", [None, False, "garbage\n", b"\xff1", b"1" + b" " * 64, _directory, _dangling] +
                           ([] if ROOT else [_unreadable]))
  def test_every_off_state_builds_the_off_controller(self, switch):
    ci = _get_ci(switch)
    assert ci.CP_SP.cruiseDeliveryMap is False and ci.CC.cruise_map is False

  @pytest.mark.parametrize("switch", ["0\n", "garbage\n", b"1\xa0\n"] + ([] if ROOT else [_unreadable]))
  def test_off_states_are_today_frame_for_frame(self, switch):
    # every OFF file state sends exactly what NO file sends (= the deployed controller), every frame
    rng = np.random.RandomState(11)
    seq = _random_sequence(rng, 1500)
    ref, arm = _Arm(None), _Arm(switch)
    for ask, v, rpm in seq:
      r0, r1 = ref.step(ask, v, rpm=rpm), arm.step(ask, v, rpm=rpm)
      assert r0["sends"] == r1["sends"] and r0["gas"] == r1["gas"]

  def test_the_switch_is_read_once_per_build(self, monkeypatch):
    # setup_interfaces reads the file exactly once; with_switch removes the file right after the build, so a controller
    # that re-read it at run time would fall back to OFF - the built controller must keep the lane ON
    import opendbc.sunnypilot.car.interfaces as odbc_interfaces
    calls = []
    real = odbc_interfaces.cruise_delivery_switch

    def counting(*a, **k):
      calls.append(a)
      return real(*a, **k)
    monkeypatch.setattr(odbc_interfaces, "cruise_delivery_switch", counting)
    on = _Arm(True)
    assert len(calls) == 1
    off = _Arm(None)
    assert len(calls) == 2
    for _ in range(300):
      ro, rn = off.step(0.5, 25., rpm=56. * 25.), on.step(0.5, 25., rpm=56. * 25.)
    assert rn["gas"] < ro["gas"] - 0.01, (ro["gas"], rn["gas"])
    assert len(calls) == 2


class _AnyParser:
  """Every signal reads 0 / no frames, except the all-frames values given (enough for CarStateExt.update's reads)."""
  def __init__(self, vl_all):
    self.vl = collections.defaultdict(lambda: collections.defaultdict(float))
    self.vl_all = collections.defaultdict(lambda: collections.defaultdict(list))
    for msg, sigs in vl_all.items():
      self.vl_all[msg].update(sigs)
    self.captured = {}
    self.captured_all = {}
    self.ts_nanos = collections.defaultdict(lambda: collections.defaultdict(int))


# ---------------------------------------------------------------- review D4: what the lane's first tests left unpinned
# Expectations here are LITERALS (or come from a different function than the one under test), never the constant under
# test itself, so changing a constant has to change a number written in this file.

AGGRESSIVE_SCALE, RELAXED_SCALE = 0.35 / 0.30, 0.85    # personality_scale: aggressive 1.2 capped at 0.35 / 0.30


class TestReviewGaps:
  @pytest.mark.parametrize("v", [15., 25., 31.])
  @pytest.mark.parametrize("ask", [0.2, 0.3])
  def test_personality_scales_the_map_ask(self, v, ask):
    # relaxed / aggressive ask the map for 0.85 / 1.1667 x the standard ask above the blend (0060's convention)
    std = gi.get_cruise_delivery_command(ask, v, 1, True, None)
    agg = gi.get_cruise_delivery_command(ask, v, 0, True, None)
    rel = gi.get_cruise_delivery_command(ask, v, 2, True, None)
    assert agg == pytest.approx(gi.get_cruise_delivery_command(ask * AGGRESSIVE_SCALE, v, 1, True, None), abs=1e-9)
    assert rel == pytest.approx(gi.get_cruise_delivery_command(ask * RELAXED_SCALE, v, 1, True, None), abs=1e-9)
    assert rel < std < agg

  def test_personality_ceiling_clips_the_map_below_11_mps(self):
    # 8-11.2 m/s: the launch ceilings differ by personality; a maxed ask publishes THAT personality's ceiling
    # (aggressive 0.3329 / standard 0.3214 / relaxed 0.3157 at 10 m/s), never the standard one for everybody
    for pers, want in ((0, 0.3329), (1, 0.3214), (2, 0.3157)):
      got = gi.get_cruise_delivery_command(2.0 if pers != 2 else 2.5, 10.0, pers, True, None)
      assert got == pytest.approx(want, abs=1e-4), (pers, got)
      assert got == pytest.approx(gi.get_personality_ceiling(10.0, pers), abs=1e-12)

  @pytest.mark.parametrize("v, w", [(8.5, 0.15625), (9.0, 0.5), (9.5, 0.84375)])
  def test_blend_is_a_smoothstep(self, v, w):
    # inside 8-10 m/s the command is (1 - w) * deployed + w * map with w = smoothstep((v - 8) / 2): 0.15625 at 8.5 m/s
    # (a linear blend would be 0.25), 0.5 at 9, 0.84375 at 9.5
    for ask in (0.2, 0.5, 0.9):
      dep = gi.get_pedal_command(ask, v, 1, True)
      mapped = min(max(cd.cruise_map_pedal(ask, v, gi.get_hold_command(v, 1, True), None), 0.), gi.get_personality_ceiling(v, 1))
      assert gi.get_cruise_delivery_command(ask, v, 1, True, None) == pytest.approx((1. - w) * dep + w * mapped, abs=1e-9)

  def test_ceiling_floor_clears_the_overspeed_exit(self):
    # the largest positive ask the lane lets the planner publish must still break the car layer's latched over-speed
    # release (exit at an ask >= OVERSPEED_EXIT_ACCEL): asserted on the REAL constants, margin today 0.512 - 0.5 = 0.012
    assert gi.OVERSPEED_EXIT_ACCEL == 0.5
    assert min(cd.CRUISE_CEIL_A) - gi.OVERSPEED_EXIT_ACCEL >= 0.01
    for v in np.arange(0., 45.01, 0.25):
      assert cd.cruise_delivery_ceiling(v) >= gi.OVERSPEED_EXIT_ACCEL + 0.01, v

  @pytest.mark.parametrize("v", [29., 31., 33., 35., 40.])
  def test_the_capped_ask_still_breaks_the_overspeed_latch(self, v):
    # through the REAL controller: latch the over-speed release (2 m/s above the set speed, ask <= 0), then ask exactly
    # what the lane's planner ceiling allows at this speed - the latch must let go
    on = _Arm(True)
    vc = (v - 2.) * 3.6
    for _ in range(20):
      on.step(-0.1, v, vc=vc, rpm=56. * v)
    assert on.CI.CC.overspeed_released
    on.step(cd.cruise_delivery_ceiling(v), v, vc=vc, rpm=56. * v)
    assert not on.CI.CC.overspeed_released

  def test_gear_factor_values(self):
    # literal: one gear ratio 1.5x the mix delivers (1/1.5)^0.372 -> g = 0.860; 3x the mix is floored at 0.80
    for v, p0 in ((25.0, 0.25), (15.0, 0.20)):
      rbar = cd._bilinear(v, p0, cd.CRUISE_MAP_V, cd.CRUISE_GEAR_RBAR_PEDAL, cd.CRUISE_GEAR_RBAR)
      assert cd.gear_factor(v, p0, 1.5 * rbar * v) == pytest.approx(0.8600, abs=5e-4)
      assert cd.gear_factor(v, p0, 3.0 * rbar * v) == pytest.approx(0.80, abs=1e-9)
      assert cd.gear_factor(v, p0, 4.0 * rbar * v) == pytest.approx(0.80, abs=1e-9)
      assert cd.gear_factor(v, p0, 0.5 * rbar * v) == pytest.approx(1.0, abs=1e-12)    # a higher gear never adds

  @pytest.mark.parametrize("v", [15., 25.])
  def test_ask_ramp_ends_at_0_1(self, v):
    # literal 0.1 m/s^2: half way up the ramp at ask 0.05, the plain map from ask 0.15 on
    h = gi.get_hold_command(v, 1, True)
    top = max(h, cd.map_pedal(0.1, v))
    assert cd.cruise_map_pedal(0.05, v, h) == pytest.approx(h + 0.5 * (top - h), abs=1e-12)
    assert cd.cruise_map_pedal(0.15, v, h) == pytest.approx(max(h, cd.map_pedal(0.15, v)), abs=1e-12)
    assert cd.cruise_map_pedal(0.0, v, h) == pytest.approx(h, abs=1e-12)

  def test_stale_rpm_is_held_exactly_ten_ticks(self):
    cp_sp = structs.CarParamsSP()
    cp_sp.cruiseDeliveryMap = True
    ext, cp = CarStateExt(structs.CarParams(), cp_sp), _FakeParser()
    cp.vl_all["TCU_DCT13"]["Cluster_Engine_RPM"] = [1800.]
    assert ext.update_engine_rpm(cp) == 1800.
    cp.vl_all["TCU_DCT13"]["Cluster_Engine_RPM"] = []
    for _ in range(10):
      assert ext.update_engine_rpm(cp) == 1800.
    assert ext.update_engine_rpm(cp) is None

  @pytest.mark.parametrize("rpm, ok", [(299., False), (300., True), (7999., True), (8000., True), (8001., False),
                                       (9000., False), (1e9, False)])
  def test_rpm_range_is_300_to_8000(self, rpm, ok):
    cp_sp = structs.CarParamsSP()
    cp_sp.cruiseDeliveryMap = True
    ext, cp = CarStateExt(structs.CarParams(), cp_sp), _FakeParser()
    cp.vl_all["TCU_DCT13"]["Cluster_Engine_RPM"] = [rpm]
    assert ext.update_engine_rpm(cp) == (rpm if ok else None)

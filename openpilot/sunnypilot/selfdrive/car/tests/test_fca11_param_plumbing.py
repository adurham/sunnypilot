"""
fork: FCA11-long param plumbing, END TO END through the REAL path card.py takes.

card.py:113 does `sunnypilot_interfaces.initialize_params(self.params)` and hands the result to
opendbc's `get_car(...)` -> `setup_interfaces(...)`, which is the ONLY place `CP_SP.fca11Brake` and
panda safety bit 256 (`FCA11_LONG`) are set. The pre-existing car-layer tests inject
{'HyundaiFca11Brake': ...} straight into `params_list`, so they never exercise `initialize_params()`
and missed the bug where the key was simply not read there (feature came up OFF on route 149
even though the UI/param said ON).

These tests drive a real `Params` object, the real `initialize_params()`, and the real
`setup_interfaces()`, and assert:
  * the key reaches opendbc exactly when the stored value is 1 (and, defensively, at all);
  * CP_SP.fca11Brake AND the safetyParam FCA11_LONG bit are set for '1', and clear for '0'/absent;
  * a raw string '1' (libparams form) still arms it (the bool/str type tolerance);
  * nothing else about the pedal-only baseline changes when the toggle is off.
TestRetiredLawSwitchesE2E: the keys that used to pick the brake law change nothing on the same real path (opendbc patch 0090).
"""
import itertools
import os
import tempfile
import unittest

# Isolated params store. PARAMS_ROOT is honored by libparams at Params() construction, so this must
# be set before any Params() is built in this process (openpilot's common/params fallback does not).
os.environ["PARAMS_ROOT"] = tempfile.mkdtemp(prefix="fca11-plumbing-test-")

from types import SimpleNamespace

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car import interfaces as sp_interfaces
from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from opendbc.sunnypilot.car.hyundai import fca11_long as fl
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP
from opendbc.sunnypilot.car.interfaces import setup_interfaces

CAR_UNDER_TEST = CAR.HYUNDAI_ELANTRA_2022_NON_SCC
# standard pedal sensor 0x201 present so the gas-interceptor capability flag is set (FCA11 rides on it)
BASE_FINGERPRINT = {0x260: 8, 0x371: 8, 0x386: 8, 0x394: 8, 0x251: 8, 0x4F1: 4, 0x340: 8}
STD = {0x201: 6}
FCA11_BIT = HyundaiSafetyFlagsSP.FCA11_LONG
GAS_BIT = HyundaiSafetyFlagsSP.GAS_INTERCEPTOR


RETIRED_LAW_KEYS = ("HyundaiFca11Shaping", "HyundaiFca11AffineGain", "HyundaiFca11DynamicBrakes")


def _run_real_path(fca11, laws=(None, None, None), pedal=True):
  """Real Params -> initialize_params() -> setup_interfaces(). fca11 and each stored RETIRED_LAW_KEYS value are True / False / None (absent)."""
  params = Params()
  # the mode is migrated from the pair below once and outranks it from then on (0046): start every run without it
  stored = {"HyundaiLongitudinalMode": None, "HyundaiGasInterceptor": pedal, "HyundaiFca11Brake": fca11,
            **dict(zip(RETIRED_LAW_KEYS, laws, strict=True))}
  for k, v in stored.items():
    params.remove(k)
    if v is not None:
      params.put_bool(k, v, block=True)

  init_params_list_sp = sp_interfaces.initialize_params(params)

  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = {**BASE_FINGERPRINT, **STD}
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, init_params_list_sp)
  return CP, CP_SP, init_params_list_sp


def _soft_ask_dec_series(CP, CP_SP, accel=-0.8, kph=50.0, frames=200):
  """BEHAVIOUR probe: an Fca11LongBrake built from the production CP/CP_SP, fed a fixed soft ask while moving.
  Returns [sent CR_VSM_DecCmd...]."""
  CS = SimpleNamespace(out=structs.CarState(), interceptor_state=0, interceptor_fault_seen=False,
                       fca11_cam_frame=(0, bytes(8)), fca11_now_nanos=0, fca11_wheel_min_kph=None)
  CS.out.gearShifter = structs.CarState.GearShifter.drive
  CS.out.vEgo = kph / 3.6
  CC = structs.CarControl()
  CC.enabled = CC.longActive = True
  CC.actuators.accel = accel
  b = fl.Fca11LongBrake(CP, CP_SP)
  decs = []
  for f in range(frames):
    CS.fca11_cam_frame = (f * 10_000_000, bytes(8))
    CS.fca11_now_nanos = f * 10_000_000
    decs += [fl._get_bits(s.dat, 8, 8) for s in b.update(CC, CS, f)]
  return decs


class TestRetiredLawSwitchesE2E(OpenpilotTestCase):
  """2026-12-29, opendbc patch 0090: FCA11 braking has ONE law. The three keys that used to pick it stay registered for one release (a
  rollback must find the stored 1), and nothing reads them: whatever they hold, the car layer is built the same and sends the same."""

  def test_whatever_they_hold_the_car_layer_does_the_same(self):
    seen = []
    for laws in itertools.product((None, False, True), repeat=3):
      CP, CP_SP, plist = _run_real_path(True, laws)
      self.assertFalse([k for d in plist for k in d if k in RETIRED_LAW_KEYS], laws)
      seen.append((CP_SP, _soft_ask_dec_series(CP, CP_SP)))
      self.assertEqual(seen[0], seen[-1], laws)
    CP_SP, decs = seen[0]
    self.assertTrue(CP_SP.fca11Brake)
    self.assertIn(decs[0], (1, 2, 3), "the continuous law climbs from 0; every law before it opened at 4 or more")

  def test_braking_needs_the_pedal_and_the_brake_key(self):
    for pedal, brake in itertools.product((True, False), repeat=2):
      CP, CP_SP, _ = _run_real_path(brake, (True, True, True), pedal=pedal)
      armed = pedal and brake
      self.assertEqual(armed, CP_SP.fca11Brake, (pedal, brake))
      self.assertEqual(armed, bool(CP_SP.safetyParam & FCA11_BIT), (pedal, brake))
      self.assertEqual(armed, bool(_soft_ask_dec_series(CP, CP_SP)), (pedal, brake))

  def test_the_keys_stay_registered_default_off(self):
    """in the compiled registry: an unregistered key's stored value is deleted at the next start, and the old build's default is 0"""
    params = Params()
    for k in RETIRED_LAW_KEYS:
      params.check_key(k)
      params.remove(k)
      self.assertFalse(params.get(k, return_default=True), k)


class TestFca11ParamPlumbingE2E(OpenpilotTestCase):

  def test_initialize_params_reads_the_key(self):
    # the plumbing bug: initialize_params() must emit the key at all (it did not before this fix)
    for setting in (True, False, None):
      _, _, plist = _run_real_path(setting)
      self.assertTrue(any("HyundaiFca11Brake" in d for d in plist),
                      f"initialize_params() did not read HyundaiFca11Brake (setting={setting})")

  def test_toggle_on_arms_through_the_real_path(self):
    _, CP_SP, _ = _run_real_path(True)
    self.assertTrue(CP_SP.fca11Brake, "CP_SP.fca11Brake must be True when the stored param is 1")
    self.assertTrue(CP_SP.safetyParam & FCA11_BIT, "safetyParam FCA11_LONG bit (256) must be set")
    # the pedal it rides on is armed too
    self.assertTrue(CP_SP.safetyParam & GAS_BIT)

  def test_toggle_off_is_inert_through_the_real_path(self):
    _, CP_SP, _ = _run_real_path(False)
    self.assertFalse(CP_SP.fca11Brake)
    self.assertFalse(CP_SP.safetyParam & FCA11_BIT)

  def test_key_absent_is_inert_through_the_real_path(self):
    # stale libparams / fresh device: the key is unreadable -> default False -> feature off, no raise
    _, CP_SP, _ = _run_real_path(None)
    self.assertFalse(CP_SP.fca11Brake)
    self.assertFalse(CP_SP.safetyParam & FCA11_BIT)

  def test_on_matches_pedal_only_baseline_plus_bit256(self):
    _, CP_SP_off, _ = _run_real_path(False)
    _, CP_SP_on, _ = _run_real_path(True)
    # turning it on changes exactly fca11Brake + bit 256, nothing else in safetyParam
    self.assertEqual(CP_SP_off.safetyParam | FCA11_BIT, CP_SP_on.safetyParam)
    self.assertEqual(CP_SP_off.safetyParam & FCA11_BIT, 0)

  def test_raw_string_one_still_arms(self):
    # guards the str(...) == "1" clause independently of the bool path (libparams C-string form)
    fingerprint = {i: {} for i in range(8)}
    fingerprint[0] = {**BASE_FINGERPRINT, **STD}
    CarInterface = interfaces[CAR_UNDER_TEST]
    CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
    setup_interfaces(CarInterface, CP, CP_SP, [{"HyundaiGasInterceptor": True}, {"HyundaiFca11Brake": "1"}])
    self.assertTrue(CP_SP.fca11Brake)
    self.assertTrue(CP_SP.safetyParam & FCA11_BIT)


def _run_fca11_path():
  """Real Params -> initialize_params() -> get_params/get_params_sp -> setup_interfaces(), FCA11 braking ON and the gas
  interceptor pedal ON. 0044: the stop-hold clutch key is GONE from the registry, so there is no third switch any more."""
  params = Params()
  for k in ("HyundaiGasInterceptor", "HyundaiFca11Brake"):
    params.remove(k)
  params.put_bool("HyundaiGasInterceptor", True, block=True)
  params.put_bool("HyundaiFca11Brake", True, block=True)
  plist = sp_interfaces.initialize_params(params)
  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = {**BASE_FINGERPRINT, **STD}
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, plist)
  return CP, CP_SP, plist


def _stop_and_hold_frames(CP, CP_SP, frames=1200):
  """Drive the REAL law from that CP/CP_SP through a full stop and a 6 s hold at the ROUTE 195 logged condition, and
  return [(frame, level, hba, stopreq)] for every 0x38D it sends.

  The scenario's hold publishes exactly what carstate.py published on drive 195 (vEgo 0.015..0.066 m/s, standstill True,
  fastest wheel 0.00..0.31 km/h, TCS13 FCA_ACK = 1, TCS13 StandStill = 1) - the frames the retired pair used to ride."""
  os.environ["FCA11_LOG_DIR"] = "0"
  try:
    b = fl.Fca11LongBrake(CP, CP_SP)
    CS = SimpleNamespace(out=structs.CarState(), interceptor_state=0, interceptor_fault_seen=False,
                         fca11_cam_frame=(0, bytes(8)), fca11_now_nanos=0, fca11_wheel_min_kph=0.0,
                         fca11_wheel_max_kph=0.0, fca11_esc_ack=True, fca11_esc_standstill=True)
    CS.out.gearShifter = structs.CarState.GearShifter.drive
    CC = structs.CarControl()
    CC.enabled = CC.longActive = True
    out = []
    for f in range(frames):
      if f < 50:
        ask, v, ss = -0.2, 20.0 / 3.6, False
      elif f < 350:
        v = max(0.0, 20.0 / 3.6 * (1.0 - (f - 50) / 300.0))
        ask, ss = -2.0, v == 0.0
      elif f < 950:
        ask, v, ss = -2.0, 0.03, True
      else:
        ask, v, ss = 0.5, min(3.0, (f - 950) * 0.02), False
      CS.out.vEgo = v
      CS.out.standstill = ss
      CS.out.aEgo = -1.5 if ask < 0 else 0.3
      CS.fca11_wheel_max_kph = 0.1 if ss else v * 3.6
      CS.fca11_wheel_min_kph = 0.03 if ss else v * 3.6
      CS.fca11_cam_frame = (f * 10_000_000, bytes(8))
      CS.fca11_now_nanos = f * 10_000_000
      CC.actuators.accel = ask
      for s in b.update(CC, CS, f):
        if s.address == fl.FCA11_ADDR:
          d = bytes(s.dat)
          out.append((f, fl._get_bits(d, 8, 8), fl._get_bits(d, 1, 2), fl._get_bits(d, 21, 1)))
    return out
  finally:
    os.environ.pop("FCA11_LOG_DIR", None)


class TestFca11StopHoldRetired(OpenpilotTestCase):
  """0044 (2026-11-10): the 0034 stop-hold PAIR lane is RETIRED, not switched off.

  WHY (measured, FORK.md row 143): the lane existed only to ask the ESC for its own hold so the DCT would open its
  clutch. The TCU opens that clutch on the DRIVER's brake pedal, never on 0x38D - 6/6 owner stops open it
  (Clutch_Driving_Tq 0x162 -20 Nm), 14/14 openpilot-held stops keep it closed (+18..26 Nm) while our ESC braking leaves
  0.0 bar at the master-cylinder sensor - and the pair could only ever reach the wire as a 2-3 frame burst (the ESC
  drops FCA_ACK ~20 ms after the first pair frame in 13/13 bursts, and the panda's window closes with it). The FCA11
  decel hold alone holds the car: 30 LSB flat for 103.1 s at a measured standstill (2026-10-15).

  These tests are the guard against the key, the row, the reader or the wire bits coming back without that reasoning."""

  def test_the_param_key_is_gone_from_the_registry(self):
    """The registry ENTRY is deleted. Asserted on params_keys.h rather than through the compiled libparams: the .so is a
    build artifact, and CI rebuilds it on PARAMS_CHANGED (sync-upstream.yaml), so a stale local .so must not turn this
    retirement guard red."""
    keys_src = open(os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "common", "params_keys.h")).read()
    self.assertNotIn("HyundaiFca11StopHoldClutch", keys_src)
    from openpilot.common.params import UnknownKeyName  # noqa: F401  (the class must still exist for the other keys)
    params = Params()
    params.check_key("HyundaiFca11Brake")   # control: the registry itself is alive

  def test_initialize_params_no_longer_feeds_it(self):
    _, _, plist = _run_fca11_path()
    self.assertFalse([d for d in plist if "HyundaiFca11StopHoldClutch" in d],
                     "the retired key must not be fed to setup_interfaces")

  def test_the_carparams_field_is_gone(self):
    self.assertFalse(hasattr(structs.CarParamsSP(), "fca11StopHoldClutch"),
                     "the opendbc CarParamsSP dataclass must not carry the retired field")

  def test_no_frame_ever_carries_the_pair(self):
    """The whole stop-and-hold through the REAL law: FCA_StopReq 21|1 and CF_VSM_HBACmd 1|2 always equal the camera's
    value (the camera here is idle, so 0/0), at every level including the >= 7 LSB standstill hold."""
    CP, CP_SP, _ = _run_fca11_path()
    self.assertTrue(CP_SP.fca11Brake, "precondition: FCA11 braking is armed")
    sent = _stop_and_hold_frames(CP, CP_SP)
    self.assertGreater(len(sent), 400, "precondition: the law is braking and holding")
    self.assertTrue([1 for _f, lvl, _h, _s in sent if lvl >= fl.FCA11_CRAWL_MIN_LSB], "precondition: a hold at level")
    self.assertFalse([x for x in sent if x[2:] != (0, 0)], "no sent frame may carry the retired pair")


if __name__ == "__main__":
    unittest.main()

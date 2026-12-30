#!/usr/bin/env python3
from opendbc.testing import parameterized_class
import functools
import os
import random
import re
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
import opendbc.safety.tests.hyundai_common as hyundai_common
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.gas_interceptor_common import GasInterceptorSafetyTest
from opendbc.safety.tests.hyundai_common import Buttons

import numpy as np

from opendbc.can import CANPacker
from opendbc.can.packer import set_value
from opendbc.sunnypilot.car import crc8_pedal, create_gas_interceptor_command
from opendbc.sunnypilot.car.hyundai.gas_interceptor import GAS_INTERCEPTOR_DBC, HYUNDAI_GAS_INTERCEPTOR_THRESHOLD, \
                                                         MAX_INTERCEPTOR_GAS, REMAPPED_IDS, STANDARD_IDS

from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP, HYUNDAI_FCA11_LONG_MAX_DEC, HYUNDAI_FCA11_LONG_RATE_STEP
from opendbc.sunnypilot.car.hyundai.pause_resume import PAUSE_RELEASE_SAMPLES as HYUNDAI_PAUSE_RELEASE_SAMPLES
from opendbc.sunnypilot.car.hyundai.values import HYUNDAI_FCA11_CAM_BRAKE_MASK, HYUNDAI_FCA11_CAM_WARN_MASK, \
  HYUNDAI_FCA11_CAM_QUIET_FRAMES, HYUNDAI_FCA11_PEDAL_FAULT_GRACE_US, HYUNDAI_FCA11_PEDAL_FAULT_FRAMES
from opendbc.sunnypilot.car.hyundai.tests import fca11_cam_vectors as cam_vectors

# a nonzero pedal command inside openpilot's cap (fraction of travel), for tests about *whether* gas may be sent
GAS_ON = 0.1

HYUNDAI_COMMON_H = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "modes", "hyundai_common.h")
HYUNDAI_H = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "modes", "hyundai.h")

# C-only FCA11-long constants (seconds), read straight from the header so the safety tests pin them
HYUNDAI_FCA11_LONG_TX_STALE_US = 100000


def _c_define(path: str, name: str) -> int:
  with open(path) as f:
    m = re.search(rf"#define\s+{name}\s+(0x[0-9A-Fa-f]+|\d+)U?\b", f.read())
  assert m is not None, f"{name} not found in {path}"
  return int(m.group(1), 0)


# 0038: the gas hold-off and the host-liveness watchdog, pinned to the header values
HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US = _c_define(HYUNDAI_H, "HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US")
HYUNDAI_FCA11_LONG_HOST_HB_TIMEOUT_US = _c_define(HYUNDAI_H, "HYUNDAI_FCA11_LONG_HOST_HB_TIMEOUT_US")
HYUNDAI_FCA11_LONG_BRAKE_THROTTLE_EXCL_US = _c_define(HYUNDAI_H, "HYUNDAI_FCA11_LONG_BRAKE_THROTTLE_EXCL_US")


def fc_cancel_episode(safety, rx, ems16, clu_raw, brake_msg, period_us=19800, n=150):
  """Engaged long (panda grant + heartbeat), then the factory cruise comes on and stays on for n cluster frames.
  Returns the number of CLU11 frames panda transmitted by itself. Used by the non-pedal inertness test."""
  safety.set_timer(1_000_000)
  rx(brake_msg(False))
  safety.set_controls_allowed(True)
  safety.safety_heartbeat(True)
  safety.clear_self_tx()
  for k in range(n):
    t = 2_000_000 + k * period_us
    safety.set_timer(t)
    rx(ems16(True, True))
    safety.set_timer(t + 10_000)
    rx(clu_raw(k & 0xF))
  return safety.get_self_tx_count()

# LDA button availability
LDA_BUTTON = [
  {"SAFETY_PARAM_SP": HyundaiSafetyFlagsSP.DEFAULT},
  {"SAFETY_PARAM_SP": HyundaiSafetyFlagsSP.HAS_LDA_BUTTON},
]

# All combinations of non-SCC HEV/PHEV/EV cars
_ALL_NON_SCC_HEV_EV_COMBOS = [
  # Hybrid
  {"PCM_STATUS_MSG": ("E_CRUISE_CONTROL", "CRUISE_LAMP_S"),
   "ACC_STATE_MSG": ("E_CRUISE_CONTROL", "CRUISE_LAMP_M"),
   "GAS_MSG": ("E_EMS11", "CR_Vcu_AccPedDep_Pos"),
   "SAFETY_PARAM": HyundaiSafetyFlags.HYBRID_GAS},
  # EV
  {"PCM_STATUS_MSG": ("LABEL11", "CC_ACT"),
   "ACC_STATE_MSG": ("LABEL11", "CC_React"),
   "GAS_MSG": ("E_EMS11", "Accel_Pedal_Pos"),
   "SAFETY_PARAM": HyundaiSafetyFlags.EV_GAS},
]
ALL_NON_SCC_HEV_EV_COMBOS = [{**p, **lda} for lda in LDA_BUTTON for p in _ALL_NON_SCC_HEV_EV_COMBOS]

@parameterized_class(LDA_BUTTON)
class TestHyundaiSafety(hyundai_common.HyundaiButtonBase, common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):
  DBC = "hyundai_can_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundai

  TX_MSGS = [[0x340, 0], [0x4F1, 0], [0x485, 0]]
  STANDSTILL_THRESHOLD = 12  # 0.375 kph
  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485)}  # LKAS11
  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485]}

  MAX_RATE_UP = 3
  MAX_RATE_DOWN = 7
  MAX_TORQUE_LOOKUP = [0], [384]
  MAX_RT_DELTA = 112
  DRIVER_TORQUE_ALLOWANCE = 50
  DRIVER_TORQUE_FACTOR = 2

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 89
  MAX_INVALID_STEERING_FRAMES = 2

  cnt_gas = 0

  SAFETY_PARAM_SP: int = 0

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiSafety":
      raise unittest.SkipTest

  def setUp(self):
    self._safety_param_sp = self.SAFETY_PARAM_SP
    super().setUp()
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)

  def _button_msg(self, buttons, main_button=0, bus=0):
    values = {"CF_Clu_CruiseSwState": buttons, "CF_Clu_CruiseSwMain": main_button}
    return self.packer.make_can_msg_safety("CLU11", bus, values)

  def test_fc_cancel_never_outside_pedal_mode(self):
    # the timed factory-cruise CANCEL exists only in gas-interceptor mode: every other Hyundai mode (stock, SCC long,
    # camera SCC, legacy, non-SCC without pedal, the FCA11 brake test) never transmits a CLU11 by itself
    # (init_tests() resets current_safety_param_sp, so the mode is identified by the test class)
    if isinstance(self, GasInterceptorSafetyTest):
      raise unittest.SkipTest("pedal mode: covered by the test_fc_cancel_* tests")

    def ems16(main, active):
      values = {"CRUISE_LAMP_M": main, "CRUISE_LAMP_S": active, "AliveCounter": self.cnt_gas % 4}
      self.__class__.cnt_gas += 1
      return self.packer.make_can_msg_safety("EMS16", 0, values)

    def clu_raw(counter):
      par = bin(counter).count("1") & 1
      return libsafety_py.make_CANPacket(0x4F1, 0, bytes([par << 5, 0x7A, 0x00, (counter << 4) | 1]))

    self.assertEqual(0, fc_cancel_episode(self.safety, self._rx, ems16, clu_raw, self._user_brake_msg))

  def _user_gas_msg(self, gas):
    values = {"CF_Ems_AclAct": gas}
    return self.packer.make_can_msg_safety("EMS16", 0, values)

  def _user_brake_msg(self, brake):
    values = {"DriverOverride": 2 if brake else random.choice((0, 1, 3))}
    return self.packer.make_can_msg_safety("TCS13", 0, values)

  def _speed_msg(self, speed):
    # safety doesn't scale, so undo the scaling. It only reads two wheels
    values = {"WHL_SPD_%s" % s: speed * 0.03125 for s in ("FL", "RR")}
    return self.packer.make_can_msg_safety("WHL_SPD11", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"ACCMode": enable}
    return self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, values)

  def _torque_driver_msg(self, torque):
    values = {"CR_Mdps_StrColTq": torque}
    return self.packer.make_can_msg_safety("MDPS12", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"CR_Lkas_StrToqReq": torque, "CF_Lkas_ActToi": steer_req}
    return self.packer.make_can_msg_safety("LKAS11", 0, values)

  def _acc_state_msg(self, enable):
    values = {"MainMode_ACC": enable}
    return self.packer.make_can_msg_safety("SCC11", self.SCC_BUS, values)

  def test_scc11_acc_main_on(self):
    longitudinal = bool(self.safety.get_current_safety_param() & HyundaiSafetyFlags.LONG)
    non_scc = bool(self._safety_param_sp & HyundaiSafetyFlagsSP.NON_SCC)
    self._rx(self.packer.make_can_msg_safety("SCC11", self.SCC_BUS, {"MainMode_ACC": 1}))
    self.assertEqual(not (longitudinal or non_scc), self.safety.get_acc_main_on())

  def test_other_gas_msgs_ignored(self):
    # E_EMS11 shares the gas RX slot, but is only parsed with the EV or hybrid gas flags
    if self.SAFETY_PARAM & (HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.HYBRID_GAS):
      raise unittest.SkipTest
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("E_EMS11", 0, {"Accel_Pedal_Pos": 1, "CR_Vcu_AccPedDep_Pos": 1})))
    self.assertFalse(self.safety.get_gas_pressed_prev())

  def _lkas_button_msg(self, enabled):
    if self.SAFETY_PARAM_SP & HyundaiSafetyFlagsSP.HAS_LDA_BUTTON:
      values = {"LDA_BTN": enabled}
      return self.packer.make_can_msg_safety("BCM_PO_11", 0, values)
    else:
      raise NotImplementedError

  def _main_cruise_button_msg(self, enabled):
    return self._button_msg(0, enabled)

  def test_pcm_main_cruise_state_availability(self):
    """Test that ACC main state is correctly set when receiving SCC11 (0x420), toggling HYUNDAI_LONG flag.

    Only applicable to SCC-based cars. Non-SCC cars use different messages for ACC state
    and their rx_checks don't include SCC11 after mode reconfiguration.
    """
    if any('NonSCC' in cls.__name__ for cls in type(self).__mro__):
      raise unittest.SkipTest("Non-SCC cars use different ACC state messages, not SCC11")

    prior_safety_mode = self.safety.get_current_safety_mode()
    prior_safety_param = self.safety.get_current_safety_param()
    safety_param_sp = self.SAFETY_PARAM_SP

    for hyundai_longitudinal in (True, False):
      with self.subTest("hyundai_longitudinal", hyundai_longitudinal=hyundai_longitudinal):
        self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)
        self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0 if hyundai_longitudinal else HyundaiSafetyFlags.LONG)
        for should_turn_acc_main_on in (True, False):
          with self.subTest("acc_main_on", should_turn_acc_main_on=should_turn_acc_main_on):
            self.safety.set_acc_main_on(False)
            self._rx(self._acc_state_msg(should_turn_acc_main_on))
            expected_acc_main = should_turn_acc_main_on and hyundai_longitudinal
            self.assertEqual(expected_acc_main, self.safety.get_acc_main_on())
    self.safety.set_current_safety_param_sp(safety_param_sp)
    self.safety.set_safety_hooks(prior_safety_mode, prior_safety_param)
    self.safety.init_tests()

  def test_enable_control_allowed_with_mads_button(self):
    """Toggle MADS with MADS button, testing HAS_LDA_BUTTON param gating."""
    default_safety_mode = self.safety.get_current_safety_mode()
    default_safety_param = self.safety.get_current_safety_param()
    default_safety_param_sp = self.SAFETY_PARAM_SP

    try:
      self._lkas_button_msg(False)
    except NotImplementedError as err:
      raise unittest.SkipTest("Skipping test because LDA button is not supported") from err

    # CameraSCC rx_checks always include BCM_PO_11 regardless of HAS_LDA_BUTTON param,
    # so we can only test the has_lda_button=True case for CameraSCC.
    camera_scc = bool(default_safety_param & HyundaiSafetyFlags.CAMERA_SCC)
    lda_button_variants = [True] if camera_scc else [True, False]

    try:
      for enable_mads in (True, False):
        with self.subTest("enable_mads", mads_enabled=enable_mads):
          for has_lda_button_param in lda_button_variants:
            with self.subTest("has_lda_button", has_lda_button_param=has_lda_button_param):
              has_lda_button = HyundaiSafetyFlagsSP.HAS_LDA_BUTTON if has_lda_button_param else 0
              sp = (default_safety_param_sp & ~HyundaiSafetyFlagsSP.HAS_LDA_BUTTON) | has_lda_button
              self.safety.set_current_safety_param_sp(sp)
              self.safety.set_safety_hooks(default_safety_mode, default_safety_param)
              self.safety.init_tests()

              self.safety.set_controls_allowed(False)
              self.safety.set_acc_main_on(False)
              self.safety.set_controls_allowed_lateral(False)
              self.safety.set_mads_params(enable_mads, False, False)
              self.assertEqual(enable_mads, self.safety.get_enable_mads())

              self._rx(self._lkas_button_msg(True))
              self._rx(self._lkas_button_msg(False))
              self.assertEqual(enable_mads and has_lda_button_param, self.safety.get_controls_allowed_lateral())
    finally:
      self.safety.set_current_safety_param_sp(default_safety_param_sp)
@parameterized_class(LDA_BUTTON)
class TestHyundaiSafetyAltLimits(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.ALT_LIMITS

  MAX_RATE_UP = 2
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [270]

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiSafetyAltLimits":
      raise unittest.SkipTest

  def setUp(self):
    super().setUp()
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)
@parameterized_class(LDA_BUTTON)
class TestHyundaiSafetyAltLimits2(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.ALT_LIMITS_2

  MAX_RATE_UP = 2
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [170]

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiSafetyAltLimits2":
      raise unittest.SkipTest

  def setUp(self):
    super().setUp()
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)
@parameterized_class(LDA_BUTTON)
class TestHyundaiSafetyCameraSCC(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.CAMERA_SCC

  BUTTONS_TX_BUS = 2  # tx on 2, rx on 0
  SCC_BUS = 2  # rx on 2

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiSafetyCameraSCC":
      raise unittest.SkipTest

  def setUp(self):
    super().setUp()
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)

  def test_pcm_main_cruise_state_availability(self):
    """
    Test that ACC main state is correctly set when receiving 0x420 message.
    For camera SCC, ACC main should always be on when receiving 0x420 message
    """

    for should_turn_acc_main_on in (True, False):
      with self.subTest("acc_main_on", should_turn_acc_main_on=should_turn_acc_main_on):
        self._rx(self._acc_state_msg(should_turn_acc_main_on))
        self.assertEqual(should_turn_acc_main_on, self.safety.get_acc_main_on())
@parameterized_class(LDA_BUTTON)
class TestHyundaiSafetyFCEV(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.FCEV_GAS

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiSafetyFCEV":
      raise unittest.SkipTest

  def setUp(self):
    super().setUp()
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)

  def _user_gas_msg(self, gas):
    values = {"ACCELERATOR_PEDAL": gas}
    return self.packer.make_can_msg_safety("FCEV_ACCELERATOR", 0, values)
class TestHyundaiLegacySafety(TestHyundaiSafety):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiLegacy

class TestHyundaiLegacySafetyEV(TestHyundaiSafety):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiLegacy
  SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS

  def _user_gas_msg(self, gas):
    values = {"Accel_Pedal_Pos": gas}
    return self.packer.make_can_msg_safety("E_EMS11", 0, values)


class TestHyundaiLegacySafetyHEV(TestHyundaiSafety):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiLegacy
  SAFETY_PARAM = HyundaiSafetyFlags.HYBRID_GAS

  def _user_gas_msg(self, gas):
    values = {"CR_Vcu_AccPedDep_Pos": gas}
    return self.packer.make_can_msg_safety("E_EMS11", 0, values)


@parameterized_class(LDA_BUTTON)
class TestHyundaiLongitudinalSafety(hyundai_common.HyundaiLongitudinalBase, TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.LONG

  TX_MSGS = [[0x340, 0], [0x4F1, 0], [0x485, 0], [0x420, 0], [0x421, 0], [0x50A, 0], [0x389, 0], [0x4A2, 0], [0x38D, 0], [0x483, 0], [0x7D0, 0]]

  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485, 0x421, 0x420, 0x50A, 0x389]}

  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485, 0x421, 0x420, 0x50A, 0x389)}  # LKAS11, LFAHDA_MFC, SCC12, SCC11, SCC13, SCC14

  DISABLED_ECU_UDS_MSG = (0x7D0, 0)

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiLongitudinalSafety":
      raise unittest.SkipTest

  def setUp(self):
    super().setUp()
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)

  def test_button_sends(self):
    # buttons aren't restricted with openpilot longitudinal
    for btn in range(8):
      self.assertTrue(self._tx(self._button_msg(btn)))

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, aeb_stop_req=False, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
      "AEB_CmdAct": int(aeb_req),
      "AEB_StopReq": int(aeb_stop_req),
      "CR_VSM_DecCmd": aeb_decel,
    }
    return self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, values)

  def _fca11_msg(self, idx=0, vsm_aeb_req=False, fca_aeb_req=False, aeb_decel=0):
    values = {
      "CR_FCA_Alive": idx % 0xF,
      "FCA_Status": 2,
      "CR_VSM_DecCmd": aeb_decel,
      "CF_VSM_DecCmdAct": int(vsm_aeb_req),
      "FCA_CmdAct": int(fca_aeb_req),
    }
    return self.packer.make_can_msg_safety("FCA11", 0, values)

  def _tx_acc_state_msg(self, enable):
    values = {"MainMode_ACC": enable}
    return self.packer.make_can_msg_safety("SCC11", 0, values)

  def test_no_aeb_fca11(self):
    self.assertTrue(self._tx(self._fca11_msg()))
    self.assertFalse(self._tx(self._fca11_msg(vsm_aeb_req=True)))
    self.assertFalse(self._tx(self._fca11_msg(fca_aeb_req=True)))
    self.assertFalse(self._tx(self._fca11_msg(aeb_decel=1.0)))

  def test_no_aeb_scc12(self):
    self.assertTrue(self._tx(self._accel_msg(0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_req=True)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_decel=1.0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_stop_req=True)))

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))

  def test_fca11_rule_pinned(self):
    # Pins TODAY's FCA11 rule outside FCA11 long: only CR_VSM_DecCmd / FCA_CmdAct / CF_VSM_DecCmdAct are blocked; prefill,
    # HBA and StopReq alone pass. FCA11_LONG must not change any of it here: it is ignored whenever hyundai_longitudinal
    # is set (and so are the remapped pedal's old bit 32 and the retired test bits 128 / 512).
    for extra_sp in (0, HyundaiSafetyFlagsSP.NON_SCC, HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.GAS_INTERCEPTOR | HyundaiSafetyFlagsSP.FCA11_LONG,
                     32 | 128 | 512 | HyundaiSafetyFlagsSP.NON_SCC):
      with self.subTest(extra_sp=extra_sp):
        self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP | extra_sp)
        self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, HyundaiSafetyFlags.LONG)
        for sig in ("CF_VSM_Prefill", "CF_VSM_HBACmd", "FCA_StopReq"):
          self.assertTrue(self._tx(self.packer.make_can_msg_safety("FCA11", 0, {sig: 1})), sig)
        self.assertTrue(self._tx(self._fca11_msg()))
        self.assertFalse(self._tx(self._fca11_msg(aeb_decel=0.01)))
        self.assertFalse(self._tx(self._fca11_msg(vsm_aeb_req=True)))
        self.assertFalse(self._tx(self._fca11_msg(fca_aeb_req=True)))


class TestHyundaiLongitudinalSafetyCameraSCC(hyundai_common.HyundaiLongitudinalBase, TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CAMERA_SCC

  TX_MSGS = [[0x340, 0], [0x4F1, 2], [0x485, 0], [0x420, 0], [0x421, 0], [0x50A, 0], [0x389, 0], [0x4A2, 0]]

  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485, 0x420, 0x421, 0x50A, 0x389]}
  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485, 0x421, 0x420, 0x50A, 0x389)}  # LKAS11, LFAHDA_MFC, SCC12, SCC11, SCC13, SCC14

  def setUp(self):
    self._safety_param_sp = HyundaiSafetyFlagsSP.HAS_LDA_BUTTON
    super().setUp()

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, aeb_stop_req=False, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
      "AEB_CmdAct": int(aeb_req),
      "AEB_StopReq": int(aeb_stop_req),
      "CR_VSM_DecCmd": aeb_decel,
    }
    return self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, values)

  def _tx_acc_state_msg(self, enable):
    values = {"MainMode_ACC": enable}
    return self.packer.make_can_msg_safety("SCC11", self.SCC_BUS, values)

  def test_no_aeb_scc12(self):
    self.assertTrue(self._tx(self._accel_msg(0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_req=True)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_decel=1.0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_stop_req=True)))

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))

  def test_tester_present_allowed(self):
    pass
@parameterized_class(LDA_BUTTON)
class TestHyundaiSafetyFCEVLong(TestHyundaiLongitudinalSafety, TestHyundaiSafetyFCEV):
  SAFETY_PARAM = HyundaiSafetyFlags.FCEV_GAS | HyundaiSafetyFlags.LONG

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiSafetyFCEVLong":
      raise unittest.SkipTest

  def setUp(self):
    super().setUp()
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)
@parameterized_class(LDA_BUTTON)
class TestHyundaiLongitudinalESCCSafety(hyundai_common.HyundaiLongitudinalBase, TestHyundaiSafety):
  TX_MSGS = [[0x340, 0], [0x4F1, 0], [0x485, 0], [0x420, 0], [0x421, 0], [0x50A, 0], [0x389, 0]]

  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485, 0x420, 0x421, 0x50A, 0x389]}
  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485, 0x420, 0x421, 0x50A, 0x389)}  # LKAS11, LFAHDA_MFC, SCC12, SCC11, SCC13, SCC14

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiLongitudinalESCCSafety":
      raise unittest.SkipTest

  def setUp(self):
    self.packer = CANPackerSafety("hyundai_can_generated")
    self.safety = libsafety_py.libsafety
    self._safety_param_sp = HyundaiSafetyFlagsSP.ESCC | self.SAFETY_PARAM_SP
    self.safety.set_current_safety_param_sp(self._safety_param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, HyundaiSafetyFlags.LONG)
    self.safety.init_tests()

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel,
    }
    return self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, values)

  def _tx_acc_state_msg(self, enable):
    values = {"MainMode_ACC": enable}
    return self.packer.make_can_msg_safety("SCC11", 0, values)

  def test_tester_present_allowed(self):
    pass
@parameterized_class(LDA_BUTTON)
class TestHyundaiNonSCCSafety(TestHyundaiSafety):

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiNonSCCSafety":
      raise unittest.SkipTest

  def setUp(self):
    self.packer = CANPackerSafety("hyundai_can_generated")
    self.safety = libsafety_py.libsafety
    self._safety_param_sp = HyundaiSafetyFlagsSP.NON_SCC | self.SAFETY_PARAM_SP
    self.safety.set_current_safety_param_sp(self._safety_param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0)
    self.safety.init_tests()

  def _pcm_status_msg(self, enable):
    values = {"CRUISE_LAMP_S": enable, "AliveCounter": self.cnt_gas % 4}
    self.__class__.cnt_gas += 1
    return self.packer.make_can_msg_safety("EMS16", 0, values)

  def _acc_state_msg(self, enable):
    values = {"CRUISE_LAMP_M": enable, "AliveCounter": self.cnt_gas % 4}
    self.__class__.cnt_gas += 1
    return self.packer.make_can_msg_safety("EMS16", 0, values)

  def _user_gas_msg(self, gas: float, controls_allowed: bool = True):
    values = {"CF_Ems_AclAct": gas, "CRUISE_LAMP_M": 1, "CRUISE_LAMP_S": controls_allowed, "AliveCounter": self.cnt_gas % 4}
    self.__class__.cnt_gas += 1
    return self.packer.make_can_msg_safety("EMS16", 0, values)

  def test_allow_engage_with_gas_pressed(self):
    self._rx(self._user_gas_msg(1, self.safety.get_controls_allowed()))
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(1, self.safety.get_controls_allowed()))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_gas_msg(1, self.safety.get_controls_allowed()))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_no_disengage_on_gas(self):
    self._rx(self._user_gas_msg(0, self.safety.get_controls_allowed()))
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(self.GAS_PRESSED_THRESHOLD + 1, self.safety.get_controls_allowed()))
    # Test we allow lateral, but not longitudinal
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_longitudinal_allowed())
    # Make sure we can re-gain longitudinal actuation
    self._rx(self._user_gas_msg(0, self.safety.get_controls_allowed()))
    self.assertTrue(self.safety.get_longitudinal_allowed())


# Both pedal CAN ID dialects: standard comma pedal (0x200/0x201) and remapped custom firmware (0x700/0x701).
# OTHER_IDS is the inactive dialect, which must be neither transmittable nor parsed.
PEDAL_DIALECTS = [
  {"PEDAL_IDS": STANDARD_IDS, "OTHER_IDS": REMAPPED_IDS, "DIALECT_SP": 0,
   "TX_MSGS": [[0x340, 0], [0x4F1, 0], [0x485, 0], [STANDARD_IDS.command_addr, 0]]},
  {"PEDAL_IDS": REMAPPED_IDS, "OTHER_IDS": STANDARD_IDS, "DIALECT_SP": HyundaiSafetyFlagsSP.GAS_INTERCEPTOR_REMAPPED,
   "TX_MSGS": [[0x340, 0], [0x4F1, 0], [0x485, 0], [REMAPPED_IDS.command_addr, 0]]},
]


@parameterized_class([{**lda, **d} for d in PEDAL_DIALECTS for lda in LDA_BUTTON])
class TestHyundaiNonSCCGasInterceptorSafety(GasInterceptorSafetyTest, TestHyundaiNonSCCSafety):
  """
    Non-SCC ICE + comma pedal: pause/resume button engagement only (no SCC; up/down never engage), TX = base + the active dialect's GAS_COMMAND only
    (0x200, or 0x700 when remapped), gas from the active dialect's GAS_SENSOR (0x201, or 0x701 when remapped)
  """
  PEDAL_IDS = STANDARD_IDS
  OTHER_IDS = REMAPPED_IDS
  DIALECT_SP = 0
  TX_MSGS = [[0x340, 0], [0x4F1, 0], [0x485, 0], [0x200, 0]]
  # Single source of truth for the panda/openpilot threshold: the boundary test below
  # (test_no_disengage_on_gas_interceptor) fails unless the C constant equals the Python one. Bench-measured value.
  INTERCEPTOR_THRESHOLD = HYUNDAI_GAS_INTERCEPTOR_THRESHOLD

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiNonSCCGasInterceptorSafety":
      raise unittest.SkipTest

  def setUp(self):
    self.packer = CANPackerSafety("hyundai_can_generated")
    self.pedal_packer = CANPackerSafety(GAS_INTERCEPTOR_DBC)
    self.safety = libsafety_py.libsafety
    # upstream's _reset_safety_hooks() re-applies self._safety_param_sp (c9f9841e); at B6 the fork bits survived it
    self._safety_param_sp = self._pedal_sp()
    self.safety.set_current_safety_param_sp(self._safety_param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0)
    self.safety.init_tests()

  def _pedal_sp(self) -> int:
    return HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.GAS_INTERCEPTOR | self.DIALECT_SP | self.SAFETY_PARAM_SP

  # *** gas command magnitude: panda enforces openpilot's cap (MAX_INTERCEPTOR_GAS) in raw counts per track ***

  def _interceptor_gas_cmd_raw(self, a: int, b: int, enable: bool = True):
    # raw tracks straight into the frame (the packer scales physical values, which could hide an off-by-one)
    self.__class__.cnt_gas_cmd += 1
    dat = bytes([a >> 8, a & 0xFF, b >> 8, b & 0xFF, (int(enable) << 7) | (self.__class__.cnt_gas_cmd & 0xF), 0])
    return libsafety_py.make_CANPacket(self.PEDAL_IDS.command_addr, 0, dat)

  def test_gas_interceptor_safety_check(self):
    # replaces the generic sweep (which assumed no magnitude limit): within the cap -> needs controls; above -> never
    for gas in np.linspace(0., 1., 41):
      for controls_allowed in (True, False):
        self.safety.set_controls_allowed(controls_allowed)
        within_cap = gas <= MAX_INTERCEPTOR_GAS + 1e-9
        send = (gas == 0.) or (controls_allowed and within_cap)
        self.assertEqual(send, self._tx(self._interceptor_gas_cmd(float(gas))), (gas, controls_allowed))

  def test_gas_ceiling_matches_openpilot_cap(self):
    # the car's own frame at MAX_INTERCEPTOR_GAS is exactly at the ceiling and passes; one count more on either track
    # is blocked. Pins HYUNDAI_GAS_INTERCEPTOR_MAX_GAS_A/_B to the packer output (DBC scaling + cap).
    _, dat, _ = create_gas_interceptor_command(CANPacker(GAS_INTERCEPTOR_DBC), MAX_INTERCEPTOR_GAS, 0,
                                               self.PEDAL_IDS.command_msg)
    a, b = (dat[0] << 8) | dat[1], (dat[2] << 8) | dat[3]
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._interceptor_gas_cmd_raw(a, b)))
    self.assertFalse(self._tx(self._interceptor_gas_cmd_raw(a + 1, b)))
    self.assertFalse(self._tx(self._interceptor_gas_cmd_raw(a, b + 1)))
    self.assertFalse(self._tx(self._interceptor_gas_cmd_raw(0xFFFF, 0xFFFF)))
    # the ceiling applies regardless of ENABLE (a disabled frame carrying a large value is malformed, never needed)
    self.assertFalse(self._tx(self._interceptor_gas_cmd_raw(a + 1, b, enable=False)))
    # the clear / zero frame is always allowed
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._interceptor_gas_cmd_raw(0, 0, enable=False)))

  def test_either_gas_track_needs_permission(self):
    """0097 (review L8). FAIL-BEFORE: only track A was tied to the longitudinal permission, so with controls off a frame with
    A = 0 and any B up to its ceiling (612) was accepted. Nothing sends one; the two tracks always move together."""
    def set_state(controls_allowed, driver_gas):
      self._rx(self._interceptor_user_gas(0x1000 if driver_gas else 0))
      self.safety.set_controls_allowed(controls_allowed)
    for controls_allowed, driver_gas in ((False, False), (True, True), (False, True)):
      with self.subTest(controls_allowed=controls_allowed, driver_gas=driver_gas):
        set_state(controls_allowed, driver_gas)
        for a, b in ((0, 1), (0, 255), (0, 256), (0, 612), (1, 0), (256, 0), (1218, 612)):
          for enable in (True, False):
            self.assertFalse(self._tx(self._interceptor_gas_cmd_raw(a, b, enable=enable)), (a, b, enable))
        for enable in (True, False):
          self.assertTrue(self._tx(self._interceptor_gas_cmd_raw(0, 0, enable=enable)))
    set_state(True, False)
    for a, b in ((0, 612), (1218, 0), (1218, 612)):
      self.assertTrue(self._tx(self._interceptor_gas_cmd_raw(a, b)), (a, b))

  # *** pedal messages (pedal DBC; checksum and counter are enforced by the RX check) ***

  def _interceptor_gas_cmd(self, gas: int, ids=None):
    ids = ids or self.PEDAL_IDS
    values: dict[str, float | int] = {"PEDAL_COUNTER": self.__class__.cnt_gas_cmd & 0xF}
    if gas > 0:
      values["GAS_COMMAND"] = gas * 255.
      values["GAS_COMMAND2"] = gas * 255.
    self.__class__.cnt_gas_cmd += 1
    return self.pedal_packer.make_can_msg_safety(ids.command_msg, 0, values)

  def _interceptor_user_gas(self, gas: int, state: int = 0, counter: int | None = None, bad_checksum: bool = False,
                            ids=None):
    ids = ids or self.PEDAL_IDS
    if counter is None:
      counter = self.__class__.cnt_user_gas & 0xF
      self.__class__.cnt_user_gas += 1
    values = {"INTERCEPTOR_GAS": gas, "INTERCEPTOR_GAS2": gas, "STATE": state, "PEDAL_COUNTER": counter}

    def fix_checksum(msg):
      addr, dat, bus = msg
      dat = bytearray(dat)
      dat[5] = crc8_pedal(dat[:5]) ^ (0xFF if bad_checksum else 0)
      return addr, dat, bus
    # upstream removed make_can_msg_safety(fix_checksum=) (#3828): pack, set the pedal CRC8 byte, wrap
    addr, dat, bus = fix_checksum(self.pedal_packer.make_can_msg(ids.sensor_msg, 0, values))
    return libsafety_py.make_CANPacket(addr, bus, dat)

  # *** EMS16 in pedal mode: factory cruise MAIN (CRUISE_LAMP_M) is a lockout, not openpilot's main switch ***

  def _ems16(self, main=False, active=False, gas=0):
    values = {"CF_Ems_AclAct": gas, "CRUISE_LAMP_M": main, "CRUISE_LAMP_S": active, "AliveCounter": self.cnt_gas % 4}
    self.__class__.cnt_gas += 1
    return self.packer.make_can_msg_safety("EMS16", 0, values)

  def _user_gas_msg(self, gas: float, controls_allowed: bool = True):
    # factory cruise MAIN off (the normal pedal-long state); EMS16 gas is ignored in this mode anyway
    return self._ems16(gas=gas)

  def _pcm_status_msg(self, enable):
    # factory cruise active implies its MAIN is armed
    return self._ems16(main=enable, active=enable)

  def _acc_state_msg(self, enable):
    # factory cruise MAIN armed: in pedal mode a longitudinal lockout only, never openpilot's main switch
    return self._ems16(main=enable)

  def test_enable_control_allowed_with_mads_button_and_disable_with_main_cruise(self):
    # pedal-long: arming / disarming the factory MAIN never touches lateral (MADS), only longitudinal (lockout)
    try:
      self._lkas_button_msg(False)
    except NotImplementedError as err:
      raise unittest.SkipTest("no LDA button on this variant") from err
    for enable_mads in (True, False):
      with self.subTest(enable_mads=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)
        self._rx(self._lkas_button_msg(True))
        self._rx(self._lkas_button_msg(False))
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())
        for main in (True, False, True):
          self._rx(self._acc_state_msg(main))
          self.assertFalse(self.safety.get_acc_main_on())
          self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

  def test_enable_control_allowed_with_manual_acc_main_on_state(self):
    # pedal-long: the factory MAIN lamp is no steering request either (0097), whatever it does
    for enable_mads in (True, False):
      with self.subTest(enable_mads=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)
        for main in (False, True, False, True):
          self._rx(self._acc_state_msg(main))
          self.assertFalse(self.safety.get_controls_allowed_lateral())

  def _start_car(self):
    """what pandad does at a start: 0xdf (MADS on, the SP param), then the car mode"""
    self.safety.set_current_safety_param_sp(self._pedal_sp())
    self.safety.set_mads_params(True, False, False)
    self.assertEqual(0, self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0))

  def test_no_steering_permission_at_boot(self):
    """0097 (review L8). FAIL-BEFORE: every EMS16 forced acc_main_on true in this mode, so the first one after a start was an
    'ACC main on' edge: LKAS torque was accepted for up to 3 s (three heartbeat checks) with nobody having touched anything."""
    self._start_car()
    t = 1_000_000
    for k in range(500):                                               # 5 s of ordinary traffic, no button
      t += 10_000
      self.safety.set_timer(t)
      for m in (self._ems16(main=k % 50 == 7), self._user_brake_msg(k % 100 > 90), self._speed_msg(0), self._interceptor_user_gas(0),
                self._button_msg(Buttons.NONE)):
        self.assertTrue(self._rx(m))
      if k % 100 == 99:
        self.safety.safety_heartbeat_check()
        self.safety.safety_tick()
      self.assertFalse(self.safety.get_controls_allowed_lateral(), k)
      self.assertFalse(self._tx(self._torque_cmd_msg(1)), k)

  def test_steering_permission_comes_from_the_driver(self):
    # the two ways openpilot turns steering on in this mode, and nothing else: the LKAS button, and engaging with pause/resume
    has_lkas = bool(self.SAFETY_PARAM_SP & HyundaiSafetyFlagsSP.HAS_LDA_BUTTON)
    for how in ("lkas", "pause"):
      with self.subTest(how=how):
        self._start_car()
        for m in (self._ems16(), self._user_brake_msg(False), self._speed_msg(500), self._interceptor_user_gas(0)):
          self.assertTrue(self._rx(m))
        self._release()
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        if how == "lkas":
          # a car without the button bit does not read the button at all
          for pressed in (1, 0):
            self._rx(self.packer.make_can_msg_safety("BCM_PO_11", 0, {"LDA_BTN": pressed}))
          self.assertEqual(has_lkas, self.safety.get_controls_allowed_lateral())
        else:
          self._press(Buttons.CANCEL)
          self.assertFalse(self.safety.get_controls_allowed_lateral())
          self._release(HYUNDAI_PAUSE_RELEASE_SAMPLES)
          self.assertTrue(self.safety.get_controls_allowed_lateral())
          self._rx(self._user_brake_msg(True))                          # the brake takes the pedal away, not the steering
          self.assertFalse(self.safety.get_controls_allowed())
          self.assertTrue(self.safety.get_controls_allowed_lateral())

  # *** CAN ID dialect: exactly one of standard (0x200/0x201) / remapped (0x700/0x701) is active ***

  def test_pedal_messages_use_dialect_addrs(self):
    # guards the helpers themselves: the DBC message names must resolve to the dialect's addresses
    self.assertEqual(self.PEDAL_IDS.command_addr, self._interceptor_gas_cmd(0)[0].addr)
    self.assertEqual(self.PEDAL_IDS.sensor_addr, self._interceptor_user_gas(0)[0].addr)
    self.assertEqual(self.OTHER_IDS.command_addr, self._interceptor_gas_cmd(0, ids=self.OTHER_IDS)[0].addr)

  def test_other_dialect_command_blocked(self):
    self._rx(self._interceptor_user_gas(0))
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._interceptor_gas_cmd(0)))
      self.assertEqual(controls_allowed, self._tx(self._interceptor_gas_cmd(GAS_ON)))
      # the inactive dialect's command id is not in the TX allowlist at all, not even a zero command
      self.assertFalse(self._tx(self._interceptor_gas_cmd(0, ids=self.OTHER_IDS)))
      self.assertFalse(self._tx(self._interceptor_gas_cmd(GAS_ON, ids=self.OTHER_IDS)))

  def test_other_dialect_sensor_ignored(self):
    # the inactive dialect's sensor neither satisfies the pedal RX check nor sets gas_pressed
    for _ in range(3):
      self._rx_all_but_pedal()
      self._rx(self._interceptor_user_gas(0x1000, ids=self.OTHER_IDS))
    self.assertFalse(self.safety.safety_config_valid())
    self.assertFalse(self.safety.get_gas_pressed_prev())
    self.assertEqual(0, self.safety.get_gas_interceptor_prev())
    self._rx(self._interceptor_user_gas(0))
    self.assertTrue(self.safety.safety_config_valid())

  def test_gas_override_active_dialect(self):
    self._rx(self._interceptor_user_gas(0))
    self.safety.set_controls_allowed(True)
    self._rx(self._interceptor_user_gas(0x1000))
    self.assertTrue(self.safety.get_gas_pressed_prev())
    self.assertFalse(self.safety.get_longitudinal_allowed())
    self.assertFalse(self._tx(self._interceptor_gas_cmd(GAS_ON)))
    self._rx(self._interceptor_user_gas(0))
    self.assertTrue(self._tx(self._interceptor_gas_cmd(GAS_ON)))

  def test_remapped_bit_alone_is_inert(self):
    # GAS_INTERCEPTOR_REMAPPED without GAS_INTERCEPTOR selects nothing: no pedal command of either dialect
    self.safety.set_current_safety_param_sp(HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.GAS_INTERCEPTOR_REMAPPED |
                                            self.SAFETY_PARAM_SP)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0)
    self.safety.set_controls_allowed(True)
    for ids in (STANDARD_IDS, REMAPPED_IDS):
      self.assertFalse(self._tx(self._interceptor_gas_cmd(0, ids=ids)))
      self.assertFalse(self._tx(self._interceptor_gas_cmd(GAS_ON, ids=ids)))

  # *** engagement is button based (like hyundai_longitudinal), not from the factory cruise state ***

  def test_disable_control_allowed_from_cruise(self):
    pass

  def test_enable_control_allowed_from_cruise(self):
    pass

  def test_sampling_cruise_buttons(self):
    pass

  def test_factory_cruise_never_grants_controls(self):
    for _ in range(3):
      self._rx(self._button_msg(Buttons.NONE))
    self._rx(self._button_msg(Buttons.SET))
    self._rx(self._pcm_status_msg(False))
    self._rx(self._pcm_status_msg(True))
    # SET is still held: no falling edge yet, and the factory cruise rising edge must not grant
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._button_msg(Buttons.NONE))
    # SET falling edge while the factory cruise is on (MAIN armed): locked out
    self.assertFalse(self.safety.get_controls_allowed())

  def test_factory_cruise_off_keeps_controls(self):
    self.safety.set_controls_allowed(True)
    self._rx(self._pcm_status_msg(False))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_button_sends(self):
    # root-cause fix for the pedal SCE faults (routes 11c/123): openpilot may NEVER send CLU11 (0x4F1) in pedal mode,
    # in any state: it collides with the cluster's own CLU11 on the same ID
    for controls_allowed in (False, True):
      for cruise_on in (False, True):
        self.safety.set_controls_allowed(controls_allowed)
        self._rx(self._pcm_status_msg(cruise_on))
        self.safety.set_controls_allowed(controls_allowed)
        for btn in range(8):
          self.assertFalse(self._tx(self._button_msg(btn)), f"{btn=} {controls_allowed=} {cruise_on=}")

  def test_factory_main_lockout(self):
    # factory cruise MAIN armed: pedal-long disengages and pause/resume can't engage (up/down never can)
    self.safety.set_controls_allowed(True)
    self._rx(self._acc_state_msg(True))  # MAIN armed
    self.assertFalse(self.safety.get_controls_allowed())
    for btn in (Buttons.SET, Buttons.RESUME, Buttons.CANCEL):
      self._press(btn)
      self._release()
      self.assertFalse(self.safety.get_controls_allowed(), btn)
    # MAIN off again: pause/resume works
    self._rx(self._acc_state_msg(False))
    self._press(Buttons.CANCEL)
    self._release(HYUNDAI_PAUSE_RELEASE_SAMPLES)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_set_resume_buttons(self):
    # buttons-v3: replaces HyundaiLongitudinalBase.test_set_resume_buttons. In pedal mode NO single button transition
    # grants controls: the up/down falling edges (RES/ACCEL 1, SET/DECEL 2) never do, and a pause/resume (4) release
    # needs HYUNDAI_PAUSE_RELEASE_SAMPLES released samples (one sample is never enough)
    for btn_prev in range(8):
      for btn_cur in range(8):
        for _ in range(5):
          self._rx(self._button_msg(Buttons.NONE))
        self.safety.set_controls_allowed(0)
        for _ in range(10):
          self._rx(self._button_msg(btn_prev))
          self.assertFalse(self.safety.get_controls_allowed())
        self._rx(self._button_msg(btn_cur))
        self.assertFalse(self.safety.get_controls_allowed(), f"{btn_prev=} {btn_cur=}")

  def test_up_down_never_grant(self):
    # buttons-v3: the up/down arrows only change openpilot's set speed. Whatever the brake / gas / speed / press length /
    # release length, an up or down press never grants controls in pedal mode (only the pause/resume release does)
    for btn in (Buttons.RESUME, Buttons.SET):
      for speed in (0, 100, 500, 1500):
        for gas in (0, 0x1000):
          for held, released in ((1, 1), (5, 1), (5, 20), (40, 40)):
            self.safety.set_controls_allowed(False)
            self._rx(self._user_brake_msg(False))
            self._rx(self._speed_msg(speed))
            self._rx(self._interceptor_user_gas(gas))
            self._release()
            self._press(btn, held)
            self._release(released)
            self.assertFalse(self.safety.get_controls_allowed(), (btn, speed, gas, held, released))
      self._rx(self._interceptor_user_gas(0))

  def test_up_down_never_disengage(self):
    # buttons-v3: and while engaged an up/down press keeps controls (it is a set-speed change, not an on/off)
    for btn in (Buttons.RESUME, Buttons.SET):
      self.safety.set_controls_allowed(True)
      self._release()
      self._press(btn, 40)
      self.assertTrue(self.safety.get_controls_allowed(), btn)
      self._release(20)
      self.assertTrue(self.safety.get_controls_allowed(), btn)

  # *** pause/resume button (CF_Clu_CruiseSwState 4) and NO auto-resume ***

  def _press(self, btn, n=5):
    for _ in range(n):
      self._rx(self._button_msg(btn))

  def _release(self, n=5):
    for _ in range(n):
      self._rx(self._button_msg(Buttons.NONE))

  def _engage_then_brake(self):
    # engage the only way pedal mode allows: a pause/resume press + debounced release, then brake
    self._rx(self._user_brake_msg(False))
    self._rx(self._speed_msg(500))
    self._release()
    self._press(Buttons.CANCEL)
    self._release(HYUNDAI_PAUSE_RELEASE_SAMPLES)
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_brake_then_no_auto_resume(self):
    # brake disengages, and NOTHING but a driver button press re-engages: not releasing the brake, not time,
    # not speed recovering, not the button samples that keep streaming
    self._engage_then_brake()
    self._rx(self._user_brake_msg(False))
    for i in range(1000):  # 20 s of CLU11 at 50 Hz with brake/speed traffic, no button
      self._rx(self._button_msg(Buttons.NONE))
      if i % 2 == 0:
        self._rx(self._user_brake_msg(False))
        self._rx(self._speed_msg(500 + i))
        self._rx(self._interceptor_user_gas(0))
      self.assertFalse(self.safety.get_controls_allowed(), i)

  def test_pause_button_resumes_after_brake(self):
    self._engage_then_brake()
    self._rx(self._user_brake_msg(False))
    self._release()
    self._press(Buttons.CANCEL)
    self.assertFalse(self.safety.get_controls_allowed())  # nothing while held
    self._release(2)
    self.assertFalse(self.safety.get_controls_allowed())  # debounce: not yet
    self._release(1)
    self.assertTrue(self.safety.get_controls_allowed())  # exactly on the 3rd released sample

  def test_pause_button_disengages_when_engaged(self):
    # held: controls cleared immediately (the disengage). 0096: and the release of that press grants nothing, however long the
    # button stays up. Only the next press, made with openpilot disengaged, does.
    self.safety.set_controls_allowed(True)
    self.safety.safety_heartbeat(True)
    self._release()
    self._press(Buttons.CANCEL, 1)
    self.assertFalse(self.safety.get_controls_allowed())
    self._press(Buttons.CANCEL)
    self.assertFalse(self.safety.get_controls_allowed())
    for _ in range(50):
      self._release(1)
      self.assertFalse(self.safety.get_controls_allowed())
    self.safety.safety_heartbeat(False)
    self._press(Buttons.CANCEL)
    self._release(HYUNDAI_PAUSE_RELEASE_SAMPLES)
    self.assertTrue(self.safety.get_controls_allowed())

  # *** 0096 (review M10): a press that starts while openpilot is engaged is OFF, and stays off until the next resume ***

  CLU11_US = 20_000   # 50 Hz

  def _clu(self, btn, n=1):
    """n CLU11 samples at the cluster's real rate"""
    for _ in range(n):
      self._t += self.CLU11_US
      self.safety.set_timer(self._t)
      self._rx(self._button_msg(btn))

  def _engaged_at(self, t=5_000_000):
    """openpilot engaged on both sides, some seconds into an arm"""
    self._t = t
    self.safety.set_timer(t)
    self._rx(self._user_brake_msg(False))
    self._rx(self._speed_msg(500))
    self._rx(self._interceptor_user_gas(0))
    self.safety.set_controls_allowed(True)
    self.safety.safety_heartbeat(True)
    self._clu(Buttons.NONE, 5)
    self.assertTrue(self._tx(self._interceptor_gas_cmd(GAS_ON)))

  def test_off_press_stays_off_when_openpilot_misses_it(self):
    """FAIL-BEFORE: openpilot misses the press (heartbeat still engaged, it keeps sending throttle). The panda refused it
    only while the button was held and allowed full throttle again 60 ms after the release."""
    self._engaged_at()
    for held in (1, 5, 50):
      self.safety.set_controls_allowed(True)
      self._clu(Buttons.NONE, 5)
      self._clu(Buttons.CANCEL, held)
      for k in range(500):                                   # 10 s
        self._clu(Buttons.NONE)
        self.assertFalse(self.safety.get_controls_allowed(), (held, k))
        self.assertFalse(self._tx(self._interceptor_gas_cmd(GAS_ON)), (held, k))
        self.assertTrue(self._tx(self._interceptor_gas_cmd(0)), (held, k))

  def test_pressing_again_does_not_switch_it_back_on(self):
    # the driver sees openpilot still engaged and presses again, and again: every press is an OFF while the heartbeat says engaged
    self._engaged_at()
    for n in range(6):
      self._clu(Buttons.CANCEL, 6)
      self._clu(Buttons.NONE, 25)
      self.assertFalse(self.safety.get_controls_allowed(), n)
    self.safety.safety_heartbeat(False)                      # openpilot is off at last: the next press resumes
    self._clu(Buttons.CANCEL, 6)
    self._clu(Buttons.NONE, HYUNDAI_PAUSE_RELEASE_SAMPLES)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_off_press_after_the_panda_dropped_controls_itself(self):
    # a bad frame made the panda drop controls while openpilot still thinks it is engaged (it notices after up to 2 s): the
    # driver's press in between is an OFF, not a grant
    self._engaged_at()
    self.safety.set_controls_allowed(False)
    self._clu(Buttons.NONE, 25)                              # 0.5 s
    self._clu(Buttons.CANCEL, 5)
    self._clu(Buttons.NONE, 50)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_quick_off_on_double_press_resumes(self):
    # the heartbeat runs at 10 Hz: right after the OFF press it still says engaged. A second press within that lag is a
    # resume in openpilot (it knows it is disengaged) and must be one here
    for gap in (3, 4, 5):                                    # NONE samples between the presses (3 = the debounce)
      with self.subTest(gap=gap):
        self._engaged_at()
        self._clu(Buttons.CANCEL, 3)
        self._clu(Buttons.NONE, gap)
        self.assertFalse(self.safety.get_controls_allowed())
        self._clu(Buttons.CANCEL, 3)                         # starts 120-160 ms after the first one
        self.safety.safety_heartbeat(False)                  # the disengagement arrives during the second press
        self._clu(Buttons.NONE, HYUNDAI_PAUSE_RELEASE_SAMPLES)
        self.assertTrue(self.safety.get_controls_allowed())

  def test_heartbeat_lag_boundary(self):
    lag = _c_define(HYUNDAI_COMMON_H, "HYUNDAI_PAUSE_HEARTBEAT_LAG_US")
    self.assertEqual(200_000, lag)
    for since, grants in ((1_000, True), (lag, True), (lag + 1, False), (10 * lag, False)):
      with self.subTest(us_since_controls=since):
        self._engaged_at()
        self._rx(self._speed_msg(500))                       # the last message with controls allowed is at self._t
        self.safety.set_controls_allowed(False)
        self._t += since - self.CLU11_US
        self._clu(Buttons.CANCEL)                            # this sample arrives `since` after it
        self._clu(Buttons.CANCEL, 4)
        self._clu(Buttons.NONE, HYUNDAI_PAUSE_RELEASE_SAMPLES)
        self.assertEqual(grants, self.safety.get_controls_allowed())

  def test_brake_tap_then_resume_within_the_heartbeat_lag(self):
    # the brake took controls away 60 ms ago, the heartbeat has not caught up: the press is a resume
    self._engaged_at()
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._t += 40_000
    self.safety.set_timer(self._t)
    self._rx(self._user_brake_msg(False))
    self._clu(Buttons.CANCEL, 5)
    self._clu(Buttons.NONE, HYUNDAI_PAUSE_RELEASE_SAMPLES)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_off_press_verdict_is_taken_at_the_press_start(self):
    # openpilot's disengagement arriving during the OFF press (the normal case) does not turn its release into a resume, and
    # a heartbeat that says engaged only after a resume press began does not cancel the resume
    self._engaged_at()
    self._clu(Buttons.CANCEL, 1)
    self.safety.safety_heartbeat(False)
    self._clu(Buttons.CANCEL, 20)
    self._clu(Buttons.NONE, 20)
    self.assertFalse(self.safety.get_controls_allowed())
    self._clu(Buttons.CANCEL, 1)
    self.safety.safety_heartbeat(True)
    self._clu(Buttons.CANCEL, 4)
    self._clu(Buttons.NONE, HYUNDAI_PAUSE_RELEASE_SAMPLES)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_pause_button_bounce_grants_once(self):
    # a press with 1-2 sample bounces inside it is ONE press: nothing granted until the final debounced release
    for bounce in (1, 2):
      self.safety.set_controls_allowed(True)
      self._release()
      self._press(Buttons.CANCEL, 3)
      self._release(bounce)
      self.assertFalse(self.safety.get_controls_allowed(), bounce)
      self._press(Buttons.CANCEL, 3)
      self.assertFalse(self.safety.get_controls_allowed(), bounce)
      self._release(HYUNDAI_PAUSE_RELEASE_SAMPLES)
      self.assertTrue(self.safety.get_controls_allowed(), bounce)

  def test_pause_button_after_stale_grant(self):
    # route 00000128 @138.3-139.4 s: a stale panda grant (then: a SET openpilot refused) made the old rule treat the next
    # pause/resume press as a DISENGAGE while openpilot treated it as a resume. Up/down can no longer leave a grant, but
    # the release still grants regardless of controls_allowed (any stale permission, e.g. after a disengage press)
    self._rx(self._user_brake_msg(False))
    self._release()
    self._press(Buttons.SET)
    self._release(1)
    self.assertFalse(self.safety.get_controls_allowed())  # buttons-v3: up/down leave no grant
    self.safety.set_controls_allowed(True)  # stale permission openpilot did not take
    self._release(40)
    self._press(Buttons.CANCEL)
    self.assertFalse(self.safety.get_controls_allowed())
    self._release(HYUNDAI_PAUSE_RELEASE_SAMPLES)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_pause_button_main_armed_during_press(self):
    # MAIN armed mid-press (or still armed at the release): no grant
    self._engage_then_brake()
    self._rx(self._user_brake_msg(False))
    self._release()
    self._press(Buttons.CANCEL)
    self._rx(self._acc_state_msg(True))
    self._release(20)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_pause_button_while_brake_held(self):
    self._engage_then_brake()
    self._release()
    self._press(Buttons.CANCEL)
    self._release()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_pause_button_held_across_brake_release(self):
    self._engage_then_brake()
    self._release()
    self._press(Buttons.CANCEL)       # press starts with the brake down
    self._rx(self._user_brake_msg(False))
    self._press(Buttons.CANCEL)       # still held after the brake release
    self._release(20)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_pause_button_brake_during_press(self):
    self._engage_then_brake()
    self._rx(self._user_brake_msg(False))
    self._release()
    self._press(Buttons.CANCEL)
    self._rx(self._user_brake_msg(True))
    self._rx(self._user_brake_msg(False))
    self._release(20)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_pause_button_gas_pressed(self):
    # gas held does NOT block a resume (route 00000128 @2152.9/2154.2/2155.7: three presses refused with the foot on the
    # gas). It engages into override, exactly like SET with gas; longitudinal_allowed stays False while gas is pressed.
    for phase in ("start", "during", "throughout"):
      self._engage_then_brake()
      self._rx(self._user_brake_msg(False))
      self._rx(self._interceptor_user_gas(0x1000 if phase in ("start", "throughout") else 0))
      self._release()
      self._press(Buttons.CANCEL)
      if phase == "during":
        self._rx(self._interceptor_user_gas(0x1000))
      if phase != "throughout":
        self._rx(self._interceptor_user_gas(0))
      self._release(HYUNDAI_PAUSE_RELEASE_SAMPLES)
      self.assertTrue(self.safety.get_controls_allowed(), phase)
      self.assertEqual(phase != "throughout", self.safety.get_longitudinal_allowed(), phase)
      self._rx(self._interceptor_user_gas(0))

  def test_pause_button_resumes_at_standstill(self):
    # green-light resume: panda has no speed floor for the deliberate pause/resume press (brake released)
    self._rx(self._user_brake_msg(False))
    self._rx(self._speed_msg(0))
    self._release()
    self._press(Buttons.CANCEL)
    self._release(HYUNDAI_PAUSE_RELEASE_SAMPLES)
    self.assertTrue(self.safety.get_controls_allowed())
    # and brake still takes it away instantly, at standstill too (rising edge)
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_pause_button_engages_at_any_speed(self):
    # buttons-v3: no engage floor at all: 0, ~3, ~15, ~24, ~26 and ~70 mph (WHL_SPD raw 0.03125 km/h)
    for kph in (0., 5., 24., 38., 42., 113.):
      self.safety.set_controls_allowed(False)
      self._rx(self._user_brake_msg(False))
      self._rx(self._speed_msg(kph / 0.03125))
      self._release()
      self._press(Buttons.CANCEL)
      self._release(HYUNDAI_PAUSE_RELEASE_SAMPLES)
      self.assertTrue(self.safety.get_controls_allowed(), kph)

  def test_up_down_after_brake_no_grant(self):
    # buttons-v3: after a brake disengage, up/down presses (held across the brake release or not) never re-grant; only
    # pause/resume does
    for btn in (Buttons.SET, Buttons.RESUME):
      self._engage_then_brake()
      self._release()
      self._press(btn)                  # pressed while braking
      self._rx(self._user_brake_msg(False))
      self._press(btn)
      self._release(20)
      self.assertFalse(self.safety.get_controls_allowed(), btn)
      self._press(btn)                  # a fresh press with the brake released
      self._release(20)
      self.assertFalse(self.safety.get_controls_allowed(), btn)
      self._press(Buttons.CANCEL)
      self._release(HYUNDAI_PAUSE_RELEASE_SAMPLES)
      self.assertTrue(self.safety.get_controls_allowed(), btn)

  def test_cancel_button(self):
    hyundai_common.HyundaiLongitudinalBase.test_cancel_button(self)

  # *** gas source ***

  def test_ems16_gas_ignored(self):
    # EMS16 (ECU's view of the pedal) includes openpilot's own command: must not set gas_pressed in pedal mode
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(1, True))
    self._rx(self._user_gas_msg(1, True))
    self.assertFalse(self.safety.get_gas_pressed_prev())
    self.assertTrue(self.safety.get_longitudinal_allowed())

  def test_gas_threshold_boundary(self):
    self.safety.set_controls_allowed(True)
    for gas, pressed in ((HYUNDAI_GAS_INTERCEPTOR_THRESHOLD, False), (HYUNDAI_GAS_INTERCEPTOR_THRESHOLD + 1, True)):
      self._rx(self._interceptor_user_gas(gas))
      self.assertEqual(pressed, self.safety.get_gas_pressed_prev())
      self.assertEqual(not pressed, self.safety.get_longitudinal_allowed())
      self.assertEqual(not pressed, self._tx(self._interceptor_gas_cmd(GAS_ON)))
    self._rx(self._interceptor_user_gas(0))

  # *** pedal health: the RX check must invalidate control for a missing / frozen / corrupt pedal ***

  def _rx_all_but_pedal(self):
    self._rx(self._user_gas_msg(0, True))
    self._rx(self._speed_msg(0))
    self._rx(self._user_brake_msg(False))
    self._rx(self._torque_driver_msg(0))
    self._rx(self._button_msg(Buttons.NONE))
    if self.SAFETY_PARAM_SP & HyundaiSafetyFlagsSP.HAS_LDA_BUTTON:
      self._rx(self._lkas_button_msg(False))

  def test_pedal_is_required_rx_check(self):
    for _ in range(3):
      self._rx_all_but_pedal()
    self.assertFalse(self.safety.safety_config_valid())
    self._rx(self._interceptor_user_gas(0))
    self.assertTrue(self.safety.safety_config_valid())

  def test_dead_pedal_invalidates(self):
    for _ in range(3):
      self._rx_all_but_pedal()
      self._rx(self._interceptor_user_gas(0))
    self.assertTrue(self.safety.safety_config_valid())

    # pedal stops transmitting, everything else keeps going
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(int(1.5e6))
    self._rx_all_but_pedal()
    self.safety.safety_tick_current_safety_config()
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.safety_config_valid())

  def test_frozen_pedal_counter(self):
    self._rx(self._interceptor_user_gas(0))
    self.safety.set_controls_allowed(True)
    for _ in range(6):
      self._rx(self._interceptor_user_gas(0, counter=3))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_pedal_bad_checksum(self):
    self._rx(self._interceptor_user_gas(0))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._rx(self._interceptor_user_gas(0x1000, bad_checksum=True)))
    self.assertFalse(self.safety.get_controls_allowed())
    # a corrupt frame is not parsed
    self.assertEqual(0, self.safety.get_gas_interceptor_prev())

  # *** upstream's generic RX-check tests (common.py test_rx_checksum / _counter / _quality_flag / _reads_only_signal_bits,
  # new at c9f9841e) build every RX-checked msg from self.packer = hyundai_can_generated. The pedal GAS_SENSOR check
  # (HYUNDAI_GAS_INTERCEPTOR_ADDR_CHECK in modes/hyundai.h) is a msg of the PEDAL DBC, and its checksum is the pedal CRC8
  # (hyundai_interceptor_crc8 == crc8_pedal), which the packer does not compute. So the generic tests run over every
  # other RX check of this mode (_rx_check_builders below), and the pedal check gets the same properties from the pedal
  # DBC (test_pedal_rx_*). S2B-4 (R2 S-3): harness fix, test code only. ***

  def _pedal_rx_check(self):
    """(index, msg check) of the pedal sensor RX check: exactly one per mode, the active dialect's sensor, no alternative"""
    cfg = self.safety.safety_a.setup.current_safety_config
    pedal_addrs = (STANDARD_IDS.sensor_addr, REMAPPED_IDS.sensor_addr)
    found = [(i, m) for i in range(cfg.rx_checks_len) for m in cfg.rx_checks[i].msg if m.addr in pedal_addrs]
    self.assertEqual(1, len(found), [(i, hex(m.addr)) for i, m in found])
    i, m = found[0]
    self.assertEqual(self.PEDAL_IDS.sensor_addr, m.addr)
    self.assertEqual([m.addr], [x.addr for x in cfg.rx_checks[i].msg if x.addr != 0])
    return i, m

  def _rx_check_builders(self):
    # upstream's builder (common.py CarSafetyTest._rx_check_builders), minus the pedal check (pedal DBC, see above)
    pedal_i, _ = self._pedal_rx_check()
    cfg = self.safety.safety_a.setup.current_safety_config
    builders = []
    for i in range(cfg.rx_checks_len):
      if i == pedal_i:
        continue
      msgs = [m for m in cfg.rx_checks[i].msg if m.addr in self.packer.dbc.addr_to_msg]
      self.assertTrue(msgs, f"RX check {i}: none of its msgs are in {self.DBC}")
      builders += [(i, m, functools.partial(self._rx_check_msg, m.addr, m.bus)) for m in msgs]
    return builders

  def test_rx_check_builders_cover_all_but_the_pedal(self):
    # guards the override: every RX check of the mode is exercised by the generic tests except exactly the pedal one
    pedal_i, _ = self._pedal_rx_check()
    covered = {i for i, _, _ in self._rx_check_builders()}
    self.assertEqual(set(range(self.safety.get_rx_checks_len())) - {pedal_i}, covered)

  def _pedal_frame(self, dat) -> bytearray:
    """dat with the pedal CRC8 in byte 5 (the pedal DBC's PEDAL_CHECKSUM)"""
    out = bytearray(dat)
    out[5] = crc8_pedal(out[:5])
    return out

  def test_pedal_rx_checksum(self):
    # test_rx_checksum for the pedal check: the C CRC8 agrees with crc8_pedal on every bit flip of a random frame and of
    # its complement, and a frame failing it fails RX (disengages, changes nothing but the RX status and the MADS edges)
    i, m = self._pedal_rx_check()
    self.assertFalse(m.ignore_checksum)
    rand = random.Random(m.addr).randbytes(m.len)
    for dat in (self._pedal_frame(rand), self._pedal_frame(bytes(b ^ 0xFF for b in rand))):
      self._reset_safety_hooks()
      self.assertTrue(self._rx(libsafety_py.make_CANPacket(m.addr, m.bus, bytes(dat))))
      self.assertTrue(self.safety.safety_a.state.rx_status[i].valid_checksum)
      for byte in range(m.len):
        for bit in range(8):
          err_msg = f"{m.addr=:#x} {m.bus=} {byte=} {bit=}"
          flipped = bytearray(dat)
          flipped[byte] ^= 1 << bit
          valid = crc8_pedal(flipped[:5]) == flipped[5]
          msg = libsafety_py.make_CANPacket(m.addr, m.bus, bytes(flipped))
          self._reset_safety_hooks()
          if valid:
            self._rx(msg)
          else:
            self.assertTrue(self._rx_invalid(msg, err_msg), err_msg)
          self.assertEqual(valid, self.safety.safety_a.state.rx_status[i].valid_checksum, err_msg)

  def test_pedal_rx_counter(self):
    # test_rx_counter for the pedal check: a PEDAL_COUNTER sequence with rollover is valid; replayed or skipped counters
    # fail RX from the MAX_WRONG_COUNTERS'th on, and valid frames recover
    i, m = self._pedal_rx_check()
    self.assertFalse(m.ignore_counter)
    self.assertEqual(15, m.max_counter)
    build = functools.partial(self._interceptor_user_gas, 0)
    self._reset_safety_hooks()
    for n in range(m.max_counter + 2):
      msg = build()
      self.assertTrue(self._rx(msg), f"frame {n}")
      if n > 0:  # the first frame's counter has nothing to follow
        self.assertEqual(0, self.safety.safety_a.state.rx_status[i].wrong_counters, f"frame {n}")
    for name in ("replay", "skip"):
      for n in range(common.MAX_WRONG_COUNTERS + 1):
        if name == "skip":
          build()
          msg = build()
        err_msg = f"{name} {n}"
        if n < common.MAX_WRONG_COUNTERS - 1:
          self.assertTrue(self._rx(msg), err_msg)
        else:
          self.assertTrue(self._rx_invalid(msg, err_msg), err_msg)
      for n in range(common.MAX_WRONG_COUNTERS):
        self.assertTrue(self._rx(build()), f"{name} recovery {n}")

  def test_pedal_rx_reads_only_signal_bits(self):
    # test_rx_reads_only_signal_bits for the pedal check (pedal DBC): the bits outside its signals, in the frame and past
    # its length, change nothing, whatever they hold
    i, m = self._pedal_rx_check()
    msg = self._interceptor_user_gas(0)  # keep the packet alive while reading its data
    dat = bytes(msg[0].data)[:m.len]
    sigs = self.pedal_packer.dbc.addr_to_msg[m.addr].sigs.values()
    signal_bits = bytearray(m.len)
    for sig in sigs:
      set_value(signal_bits, sig, (1 << sig.size) - 1)
    noisy_dat = self._pedal_frame(bytearray(byte | (~mask & 0xFF) for byte, mask in zip(dat, signal_bits, strict=True)))
    states = []
    for frame, fill in ((dat, 0x00), (bytes(noisy_dat), 0xFF)):
      self._reset_safety_hooks()
      self.assertTrue(self._rx(libsafety_py.make_CANPacket(m.addr, m.bus, frame, fill)), f"{fill=:#x}")
      states.append(common.state_buffer("safety_a")[:])
    self.assertEqual(states[0], states[1])

  def test_pedal_rx_quality_flag(self):
    # test_rx_quality_flag skips RX checks with ignore_quality_flag: the pedal check is one (GAS_SENSOR carries no
    # quality-flag signal), so the generic test has nothing to vary for it
    _, m = self._pedal_rx_check()
    self.assertTrue(m.ignore_quality_flag)
    self.assertNotIn(self.pedal_packer.dbc.addr_to_msg[m.addr].name, self.RX_QUALITY_FLAGS)

  # *** mode gating ***

  def test_pedal_blocked_without_sp_flag(self):
    for sp in (HyundaiSafetyFlagsSP.NON_SCC | self.DIALECT_SP, HyundaiSafetyFlagsSP.GAS_INTERCEPTOR | self.DIALECT_SP):
      with self.subTest(sp=sp):
        self.safety.set_current_safety_param_sp(sp | self.SAFETY_PARAM_SP)
        self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0)
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(self._interceptor_gas_cmd(0)))
        self.assertFalse(self._tx(self._interceptor_gas_cmd(GAS_ON)))

  def test_pedal_blocked_on_unsupported_cars(self):
    sp = self._pedal_sp()
    for param in (HyundaiSafetyFlags.EV_GAS, HyundaiSafetyFlags.HYBRID_GAS, HyundaiSafetyFlags.FCEV_GAS,
                  HyundaiSafetyFlags.CAMERA_SCC):
      with self.subTest(param=param):
        self.safety.set_current_safety_param_sp(sp)
        self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, param)
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(self._interceptor_gas_cmd(GAS_ON)))

    # stock HKG (SCC-replacement) longitudinal and the pedal are mutually exclusive. The LONG param is only honored in
    # ALLOW_DEBUG builds; a release panda ignores it (hyundai_longitudinal=false), in which case pedal-long applies.
    with self.subTest(param=HyundaiSafetyFlags.LONG):
      self.safety.set_current_safety_param_sp(sp)
      self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, HyundaiSafetyFlags.LONG)
      self.safety.set_controls_allowed(True)
      stock_long_active = self._tx(common.make_msg(0, 0x50A, 8))  # SCC13: only in the SCC-replacement TX allowlist
      self.assertEqual(not stock_long_active, self._tx(self._interceptor_gas_cmd(GAS_ON)))
    for mode in (CarParams.SafetyModel.hyundaiLegacy, CarParams.SafetyModel.hyundaiCanfd):
      with self.subTest(mode=mode):
        self.safety.set_current_safety_param_sp(sp)
        self.safety.set_safety_hooks(mode, 0)
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(self._interceptor_gas_cmd(GAS_ON)))

  def test_no_scc_actuation_allowed(self):
    # pedal-long must not unlock the SCC-replacement TX set (SCC11/12/13/14, FRT_RADAR11, FCA11/12, radar UDS)
    self.safety.set_controls_allowed(True)
    for addr in (0x420, 0x421, 0x50A, 0x389, 0x4A2, 0x38D, 0x483, 0x7D0):
      self.assertFalse(self._tx(common.make_msg(0, addr, 8)), f"{addr=:#x}")

  # *** timed factory-cruise CANCEL: panda's own CLU11, only right after a cluster CLU11, only while factory cruise is
  # active under an engaged openpilot longitudinal (hyundai_common.h hyundai_fc_cancel_*) ***

  FC_PERIOD_US = 19800  # cluster CLU11 period on routes 11c/123/127/128

  def _clu_raw(self, button=0, main=0, counter=None, b0_hi=0x00, b1=0x7A, b2=0x00, b3_lo=0x1, good_parity=True):
    """A CLUSTER CLU11 with the real byte layout (route 128: e.g. 00 00 7a 01): CruiseSwState bits 0-2, CruiseSwMain bit 3,
    ParityBit1 bit 5 (parity over bits 0-3 + AliveCnt1), VanzDecimal bits 6-7, Vanz bytes 1-2, AliveCnt1 byte 3 hi."""
    if counter is None:
      # the packer's CLU11 counter sequence, shared with _button_msg (upstream #3828 dropped cnt_button)
      counter = self.packer.counters.get(0x4F1, 0)
      self.packer.counters[0x4F1] = (counter + 1) % 16
    b0 = (b0_hi & 0xC0) | (button & 7) | ((main & 1) << 3)
    par = (bin(b0 & 0xF).count("1") + bin(counter).count("1")) & 1
    b0 |= (par ^ (0 if good_parity else 1)) << 5
    return libsafety_py.make_CANPacket(0x4F1, 0, bytes([b0, b1, b2, (counter << 4) | b3_lo]))

  def _self_tx(self):
    out = []
    for i in range(self.safety.get_self_tx_count()):
      pkt = libsafety_py.ffi.new("CANPacket_t *")
      bus = libsafety_py.ffi.new("int *")
      skip = libsafety_py.ffi.new("bool *")
      ts = self.safety.get_self_tx(i, pkt, bus, skip)
      out.append({"ts": ts, "addr": pkt[0].addr, "bus": bus[0], "skip_hook": skip[0], "len": pkt[0].data_len_code,
                  "dat": bytes(pkt[0].data[0:4]), "pkt_bus": pkt[0].bus, "extended": pkt[0].extended, "fd": pkt[0].fd})
    return out

  def _fc_drive(self, n_frames, t0, active=True, engaged=True, main=None, brake=False, button=0, cl_main=0,
                stop_after=None, every_ems=True):
    """Simulate the bus: cluster CLU11 every 19.8 ms, EMS16 (factory cruise lamp) every 10 ms. Returns the cluster frames
    sent (raw bytes, time). active: bool or callable(t_us) -> bool."""
    sent = []
    main = active if main is None else main
    for k in range(n_frames):
      t = t0 + k * self.FC_PERIOD_US
      is_active = active(t) if callable(active) else active
      if every_ems:
        self.safety.set_timer(t)
        self._rx(self._ems16(main=main or is_active, active=is_active))
      self.safety.set_timer(t + 5000)
      if brake:
        self._rx(self._user_brake_msg(True))
      self.safety.set_timer(t + 9900)
      if every_ems:
        self._rx(self._ems16(main=main or is_active, active=is_active))
      self.safety.set_timer(t + 10000)
      msg = self._clu_raw(button=button, main=cl_main)
      sent.append((t + 10000, bytes(msg[0].data[0:4])))
      self._rx(msg)
      if stop_after is not None and self.safety.get_self_tx_count() >= stop_after:
        break
    return sent

  def _fc_engage(self, t=1_000_000):
    """openpilot longitudinal engaged (panda grant + heartbeat), factory cruise off, brake released"""
    self.safety.set_timer(t)
    self._rx(self._user_brake_msg(False))
    self._rx(self._ems16())
    self.safety.set_controls_allowed(True)
    self.safety.safety_heartbeat(True)
    self.safety.clear_self_tx()

  def test_fc_cancel_parity_matches_real_cluster_frames(self):
    # guards the test helper AND documents the rule: these are real cluster CLU11 payloads from routes 128/123/11c
    for hexs in ("00007a01", "e12e7a01", "22007a01", "24327a01", "c12e7a11", "012f7a21", "c1327a41", "84347a41",
                 "e1327a51", "e4347a51", "22387a61", "24407e61", "682e7a61", "c44c7e71", "882e7a71", "684d7a91",
                 "04377ab1", "c84c7eb1", "e84c7ec1"):
      d = bytes.fromhex(hexs)
      msg = self._clu_raw(button=d[0] & 7, main=(d[0] >> 3) & 1, counter=d[3] >> 4, b0_hi=d[0] & 0xC0, b1=d[1], b2=d[2],
                          b3_lo=d[3] & 0xF)
      self.assertEqual(hexs, bytes(msg[0].data[0:4]).hex())

  def test_fc_cancel_trigger_and_payload(self):
    self._fc_engage()
    sent = self._fc_drive(3, 2_000_000)
    tx = self._self_tx()
    self.assertEqual(3, len(tx))  # one 3-frame attempt
    for f, (t_cl, cl) in zip(tx, sent, strict=True):
      # timing: queued synchronously with the reception of a cluster frame, never at any other time
      self.assertEqual(t_cl, f["ts"])
      self.assertEqual((0x4F1, 0, 0, 0, 0), (f["addr"], f["bus"], f["pkt_bus"], f["extended"], f["fd"]))
      self.assertEqual(4, f["len"])  # DLC 4
      self.assertTrue(f["skip_hook"])
      d = f["dat"]
      self.assertEqual(4, d[0] & 0x7)                       # CF_Clu_CruiseSwState = CANCEL
      self.assertEqual(0, (d[0] >> 3) & 0x3)                # CruiseSwMain, SldMainSW = 0
      self.assertEqual(cl[0] & 0xC0, d[0] & 0xC0)           # VanzDecimal copied
      self.assertEqual(cl[1:3], d[1:3])                     # Vanz / unit / detent / rheostat copied
      self.assertEqual(cl[3] & 0xF, d[3] & 0xF)             # CluInfo / AmpInfo copied
      self.assertEqual(((cl[3] >> 4) + 1) & 0xF, d[3] >> 4)  # AliveCnt1 = cluster + 1
      par = (bin(d[0] & 0xF).count("1") + bin(d[3] >> 4).count("1")) & 1
      self.assertEqual(par, (d[0] >> 5) & 1)                # parity recomputed over the FINAL payload
    # the lockout is unchanged: openpilot longitudinal is dropped on the same EMS16 frame
    self.assertFalse(self.safety.get_controls_allowed())

  def test_fc_cancel_parity_all_counters(self):
    # counter wrap 15 -> 0 and the parity of every counter value, with both VanzDecimal patterns
    for b0_hi in (0x00, 0xC0):
      for c in range(16):
        self.setUp()
        self._fc_engage()
        self._rx(self._ems16(main=True, active=True))
        self.safety.set_timer(1_010_000)
        self._rx(self._clu_raw(counter=c, b0_hi=b0_hi))
        tx = self._self_tx()
        self.assertEqual(1, len(tx), c)
        d = tx[0]["dat"]
        self.assertEqual((c + 1) & 0xF, d[3] >> 4)
        self.assertEqual((bin(d[0] & 0xF).count("1") + bin(d[3] >> 4).count("1")) & 1, (d[0] >> 5) & 1, c)

  def test_fc_cancel_needs_engaged_long(self):
    # never transmits unless openpilot longitudinal is engaged when the factory cruise comes on
    for controls_allowed, heartbeat in ((False, False), (False, True), (True, False)):
      self.setUp()
      self._fc_engage()
      self.safety.set_controls_allowed(controls_allowed)
      self.safety.safety_heartbeat(heartbeat)
      self._fc_drive(150, 2_000_000)
      self.assertEqual(0, self.safety.get_self_tx_count(), (controls_allowed, heartbeat))

  def test_fc_cancel_main_armed_first_never_triggers(self):
    # MAIN armed while engaged -> lockout drops long -> a later factory engagement (driver's own SET) is NOT fought
    self._fc_engage()
    self.safety.set_timer(1_500_000)
    self._rx(self._ems16(main=True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._fc_drive(150, 2_000_000, active=True, main=True)
    self.assertEqual(0, self.safety.get_self_tx_count())

  def test_fc_cancel_no_tx_without_cluster_frame(self):
    # the timing gate: EMS16 / brake / pedal traffic alone never produces a CLU11, however long the factory cruise is on
    self._fc_engage()
    for k in range(150):  # 1.5 s of factory cruise, inside the 2 s window
      self.safety.set_timer(2_000_000 + k * 10_000)
      self._rx(self._ems16(main=True, active=True))
      self._rx(self._interceptor_user_gas(0))
      self._rx(self._user_brake_msg(False))
      self._rx(self._speed_msg(500))
    self.assertEqual(0, self.safety.get_self_tx_count())
    # a cluster frame within the window: exactly one frame, at that frame's time
    self.safety.set_timer(3_505_000)
    self._rx(self._clu_raw())
    self.assertEqual([3_505_000], [f["ts"] for f in self._self_tx()])

  def test_fc_cancel_one_frame_per_cluster_frame_and_rate_cap(self):
    self._fc_engage()
    self._rx(self._ems16(main=True, active=True))
    # a burst of cluster frames 1 ms apart (not a real cluster; e.g. a replayed/duplicated frame): rate cap 15 ms
    for k in range(40):
      self.safety.set_timer(1_100_000 + k * 1000)
      if k % 10 == 0:
        self._rx(self._ems16(main=True, active=True))  # EMS16 every 10 ms: the lamp stays fresh
      self._rx(self._clu_raw())
    ts = [f["ts"] for f in self._self_tx()]
    self.assertGreater(len(ts), 1)
    self.assertTrue(all(b - a >= 15000 for a, b in zip(ts, ts[1:], strict=False)), ts)
    # and never more than one frame per received cluster frame
    self.assertEqual(len(ts), len(set(ts)))

  def test_fc_cancel_schedule_and_give_up(self):
    # factory cruise never goes off: 4 attempts x 3 frames, >= 400 ms apart, nothing after 2 s, no re-trigger
    self._fc_engage()
    self._fc_drive(300, 2_000_000)  # ~6 s
    tx = self._self_tx()
    self.assertEqual(12, len(tx))
    ts = [f["ts"] - tx[0]["ts"] for f in tx]
    self.assertLess(ts[-1], 2_000_000)
    groups = [ts[i:i + 3] for i in range(0, 12, 3)]
    for g in groups:
      self.assertEqual([self.FC_PERIOD_US, self.FC_PERIOD_US], [b - a for a, b in zip(g, g[1:], strict=False)], g)
    for a, b in zip(groups, groups[1:], strict=False):
      self.assertGreaterEqual(b[0] - a[-1], 400_000)
    # re-engaging openpilot while the same factory episode is still on does not restart it (bounded per episode)
    self.safety.set_controls_allowed(True)
    self.safety.safety_heartbeat(True)
    self._fc_drive(100, 9_000_000)
    self.assertEqual(12, self.safety.get_self_tx_count())

  def test_fc_cancel_window_closes_at_2s(self):
    # long gaps between cluster frames (cluster offline): nothing is sent once 2 s have passed since the trigger
    self._fc_engage()
    self.safety.set_timer(2_000_000)
    self._rx(self._ems16(main=True, active=True))
    self.safety.set_timer(2_000_000 + 1_999_990)
    self._rx(self._ems16(main=True, active=True))  # fresh lamp (EMS16 is 100 Hz; only the cluster is offline)
    self.safety.set_timer(2_000_000 + 1_999_999)
    self._rx(self._clu_raw())
    self.assertEqual(1, self.safety.get_self_tx_count())
    for t in (2_000_000, 2_400_000):
      self.safety.set_timer(2_000_000 + t - 5)
      self._rx(self._ems16(main=True, active=True))
      self.safety.set_timer(2_000_000 + t)
      self._rx(self._clu_raw())
    self.assertEqual(1, self.safety.get_self_tx_count())

  def test_fc_cancel_stops_when_factory_cruise_off(self):
    # success: CRUISE_LAMP_S falls after the first frame -> no further frame, ever (4 is a toggle: never send it again)
    self._fc_engage()
    t_off = 2_000_000 + 15_000  # the EMS16 frames before the 2nd cluster frame report CRUISE_LAMP_S = 0
    self._fc_drive(200, 2_000_000, active=lambda t: t < t_off, main=True)
    self.assertEqual(1, self.safety.get_self_tx_count())

  def test_fc_cancel_rearms_for_a_new_episode(self):
    self._fc_engage()
    self._fc_drive(2, 2_000_000, active=True, main=True)
    n1 = self.safety.get_self_tx_count()
    self.assertEqual(2, n1)
    # the factory cruise goes off (episode over), openpilot is engaged again (driver), then the factory cruise comes on
    # again: a new episode with a fresh 3-frame attempt
    self.safety.set_timer(2_100_000)
    self._rx(self._ems16(main=True, active=False))
    self.safety.set_controls_allowed(True)
    self.safety.safety_heartbeat(True)
    self._fc_drive(3, 3_000_000, active=True, main=True)
    self.assertEqual(n1 + 3, self.safety.get_self_tx_count())

  def test_fc_cancel_driver_button_aborts(self):
    # the driver presses SET/RES/pause (CruiseSwState != 0): he is operating the factory cruise himself -> stop for good
    for btn in (Buttons.RESUME, Buttons.SET, Buttons.CANCEL):
      self.setUp()
      self._fc_engage()
      self._rx(self._ems16(main=True, active=True))
      self.safety.set_timer(1_010_000)
      self._rx(self._clu_raw(button=btn))
      self._fc_drive(150, 2_000_000)
      self.assertEqual(0, self.safety.get_self_tx_count(), btn)

  def test_fc_cancel_main_held_frames_skipped(self):
    # cluster frames with MAIN held are never copied (no TX on them); a released frame afterwards is used
    self._fc_engage()
    self._rx(self._ems16(main=True, active=True))
    for k in range(3):
      self.safety.set_timer(1_010_000 + k * self.FC_PERIOD_US)
      self._rx(self._clu_raw(main=1))
    self.assertEqual(0, self.safety.get_self_tx_count())
    self.safety.set_timer(1_195_000)
    self._rx(self._ems16(main=True, active=True))
    self.safety.set_timer(1_200_000)
    self._rx(self._clu_raw())
    tx = self._self_tx()
    self.assertEqual(1, len(tx))
    self.assertEqual(0, (tx[0]["dat"][0] >> 3) & 1)

  def test_fc_cancel_bad_parity_cluster_frame_not_copied(self):
    self._fc_engage()
    self._rx(self._ems16(main=True, active=True))
    self.safety.set_timer(1_010_000)
    self._rx(self._clu_raw(good_parity=False))
    self.assertEqual(0, self.safety.get_self_tx_count())

  def test_fc_cancel_not_while_braking(self):
    self._fc_engage()
    self._rx(self._ems16(main=True, active=True))
    self._fc_drive(20, 2_000_000, brake=True)
    self.assertEqual(0, self.safety.get_self_tx_count())

  def test_fc_cancel_not_on_other_bus(self):
    self._fc_engage()
    self._rx(self._ems16(main=True, active=True))
    for bus in (1, 2):
      self.safety.set_timer(1_010_000 + bus * self.FC_PERIOD_US)
      msg = self._clu_raw()
      msg[0].bus = bus
      self._rx(msg)
    self.assertEqual(0, self.safety.get_self_tx_count())

  def test_fc_cancel_usb_clu11_still_rejected(self):
    # the firmware path does not open CLU11 to openpilot: every USB CLU11 is still blocked, in every state, incl. while
    # a cancel episode is running and with a perfectly formed CANCEL copied from the firmware's own frame
    self._fc_engage()
    self._fc_drive(3, 2_000_000)
    own = self._self_tx()[0]["dat"]
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x4F1, 0, own)))
    for btn in range(8):
      for controls_allowed in (False, True):
        self.safety.set_controls_allowed(controls_allowed)
        self.assertFalse(self._tx(self._button_msg(btn)), btn)
        self.assertFalse(self._tx(self._button_msg(btn, bus=2)), btn)

  def test_fc_cancel_inert_without_factory_cruise(self):
    # normal pedal-long driving with buttons, brake, gas: zero CLU11 frames
    self._fc_engage()
    for k in range(500):
      self.safety.set_timer(2_000_000 + k * 10_000)
      self._rx(self._ems16())
      if k % 2 == 0:
        self._rx(self._clu_raw(button=(Buttons.SET if k % 100 < 6 else 0)))
      self._rx(self._interceptor_user_gas(0x1000 if k % 70 < 5 else 0))
    self.assertEqual(0, self.safety.get_self_tx_count())

  def test_fc_cancel_tx_echo_never_triggers(self):
    # review change #1: a CLU11 with returned = 1 (panda's own TX echo) is never treated as a cluster frame, whatever its
    # payload: neither a plain cluster-like frame (would be copied -> TX) nor a CANCEL like the firmware's own (would
    # otherwise abort the episode as a "driver press"). The next real frame (returned = 0) does trigger: positive
    # control, so the zero is the guard, not a dead stimulus. Counters stay consecutive so the RX counter check passes.
    self._fc_engage()
    self._fc_drive(1, 2_000_000)
    self.assertEqual(1, self.safety.get_self_tx_count())
    own = self._self_tx()[0]["dat"]
    c = (own[3] >> 4) & 0xF  # the firmware frame's counter: the cluster's next frame repeats it
    for k in range(30):  # 30 x 39.6 ms ~ 1.2 s: covers the 400 ms attempt gap + lamp confirmation, echoes only
      t = 2_100_000 + k * 2 * self.FC_PERIOD_US
      for j, button in enumerate((0, Buttons.CANCEL)):
        self.safety.set_timer(t + j * self.FC_PERIOD_US)
        self._rx(self._ems16(main=True, active=True))
        echo = self._clu_raw(button=button, counter=c)
        echo[0].returned = 1
        self.assertTrue(self._rx(echo))  # a valid frame for the RX checks: only the guard keeps it out
        c = (c + 1) & 0xF
    self.assertEqual(1, self.safety.get_self_tx_count())
    self.safety.set_timer(2_100_000 + 60 * self.FC_PERIOD_US)
    self._rx(self._ems16(main=True, active=True))
    self._rx(self._clu_raw(counter=c))
    self.assertEqual(2, self.safety.get_self_tx_count())

  def test_fc_cancel_tx_flood_keeps_order_and_rate(self):
    # review change #2 (what libsafety can model): openpilot floods the TX path (pedal command + LKAS11 + CLU11 attempts
    # over USB, 10 per cluster frame) during a whole cancel episode. The firmware's frames are byte-identical, in the
    # same order and at the same times as without the flood, >= 15 ms apart, 4 x 3, and no USB frame is ever recorded
    # as a self-TX (they go through safety_tx_hook, never can_send). The board's TX ring/FIFO is NOT modelled here:
    # see the call-path comment on hyundai_fc_cancel_cluster_frame and the road checklist.
    def episode(flood):
      self.setUp()
      self._fc_engage()
      for k in range(150):
        t = 2_000_000 + k * self.FC_PERIOD_US
        for sub in (0, 9900):
          self.safety.set_timer(t + sub)
          self._rx(self._ems16(main=True, active=True))
          if flood:
            for _ in range(5):
              self._tx(self._interceptor_gas_cmd(0))
              self._tx(self._torque_cmd_msg(0, 0))
              self._tx(self._button_msg(Buttons.CANCEL))
        self.safety.set_timer(t + 10000)
        self._rx(self._clu_raw(counter=k & 0xF))
      return [(f["ts"], f["dat"]) for f in self._self_tx()]

    quiet, flooded = episode(False), episode(True)
    self.assertEqual(12, len(quiet))
    self.assertEqual(quiet, flooded)
    ts = [t for t, _ in flooded]
    self.assertEqual(sorted(ts), ts)
    self.assertTrue(all(b - a >= 15000 for a, b in zip(ts, ts[1:], strict=False)))
    self.assertEqual([((d[3] >> 4) - 1) & 0xF for _, d in flooded], [((t - 2_010_000) // self.FC_PERIOD_US) & 0xF for t in ts])

  def test_fc_cancel_stale_lamp_no_frame(self):
    # every frame needs a fresh CRUISE_LAMP_S = 1: an EMS16 at most 30 ms old (EMS16 is 10 ms; worst log gap 36 ms is
    # rlog USB batching, not bus time). A stale lamp skips the cluster frame; the next fresh one is used.
    for age, sent in ((30_000, 1), (30_001, 0), (100_000, 0)):
      self.setUp()
      self._fc_engage()
      self.safety.set_timer(2_000_000)
      self._rx(self._ems16(main=True, active=True))
      self.safety.set_timer(2_000_000 + age)
      self._rx(self._clu_raw())
      self.assertEqual(sent, self.safety.get_self_tx_count(), age)
    self.safety.set_timer(2_200_000)
    self._rx(self._ems16(main=True, active=True))
    self.safety.set_timer(2_210_000)
    self._rx(self._clu_raw())
    self.assertEqual(1, self.safety.get_self_tx_count())

  def test_fc_cancel_next_attempt_needs_lamp_confirmation(self):
    # toggle-back guard: a further attempt only after >= 2 EMS16 with CRUISE_LAMP_S = 1 received >= 250 ms after the
    # previous attempt's last frame (worst lamp lag on the logs: 150.5 ms). Samples inside the 250 ms do not count, and
    # confirmations from before an attempt never carry over to the next one (checked for attempts 2 and 3).
    self._fc_engage()
    self._fc_drive(3, 2_000_000)
    self.assertEqual(3, self.safety.get_self_tx_count())
    for n in (3, 6):
      lt = self._self_tx()[-1]["ts"]
      for k in range(1, 25):  # lamp still on, every 10 ms, but only up to 240 ms after the attempt
        self.safety.set_timer(lt + k * 10_000)
        self._rx(self._ems16(main=True, active=True))
      for t, ems in ((420_000, True), (425_000, False), (430_000, True), (435_000, False)):
        self.safety.set_timer(lt + t)
        self._rx(self._ems16(main=True, active=True) if ems else self._clu_raw())
        if t == 425_000:
          self.assertEqual(n, self.safety.get_self_tx_count())  # 1 confirmation only
      self.assertEqual(n + 1, self.safety.get_self_tx_count())   # 2 confirmations: the next attempt starts
      self.assertEqual(lt + 435_000, self._self_tx()[-1]["ts"])
      for k in (1, 2):  # finish this attempt (3 frames), lamp fresh
        self.safety.set_timer(lt + 435_000 + k * self.FC_PERIOD_US - 5000)
        self._rx(self._ems16(main=True, active=True))
        self.safety.set_timer(lt + 435_000 + k * self.FC_PERIOD_US)
        self._rx(self._clu_raw())
      self.assertEqual(n + 3, self.safety.get_self_tx_count())

  def test_fc_cancel_late_lamp_fall_never_retried(self):
    # the ECM acted on attempt 1 but the lamp only says so late: up to the worst lag on the logs (150.5 ms) and well
    # beyond, up to just before attempt 2 would go. With the real bus (EMS16 10 ms, cluster 19.8 ms) not one frame
    # follows the lamp fall, and no 2nd attempt is ever started.
    for lag_us in (10_000, 150_500, 260_000, 395_000):
      self.setUp()
      self._fc_engage()
      self._fc_drive(3, 2_000_000)
      lt = self._self_tx()[-1]["ts"]
      self._fc_drive(100, lt + 10_000, active=lambda t, lt=lt, lag_us=lag_us: t < lt + lag_us, main=True)
      self.assertEqual(3, self.safety.get_self_tx_count(), lag_us)

  def test_fc_cancel_timing_constants(self):
    # pinned: 2 s give-up window, 15 ms rate cap (< the 19.8 ms cluster period, so one frame per cluster frame),
    # 400 ms between attempts (> the 352 ms worst ECM reaction seen to a driver pause press), 4 x 3 frames
    hc = open(HYUNDAI_COMMON_H).read()
    for name, val in (("HYUNDAI_FC_CANCEL_WINDOW_US", 2000000), ("HYUNDAI_FC_CANCEL_MIN_GAP_US", 15000),
                      ("HYUNDAI_FC_CANCEL_ATTEMPT_GAP_US", 400000), ("HYUNDAI_FC_CANCEL_ATTEMPTS", 4),
                      ("HYUNDAI_FC_CANCEL_MAX_FRAMES", 12), ("HYUNDAI_FC_CANCEL_BUTTON", 4),
                      ("HYUNDAI_FC_CANCEL_FRAMES_PER_ATTEMPT", 3), ("HYUNDAI_FC_CANCEL_LAMP_LAG_US", 250000),
                      ("HYUNDAI_FC_CANCEL_LAMP_CONFIRM", 2), ("HYUNDAI_FC_CANCEL_LAMP_FRESH_US", 30000)):
      m = re.search(rf"#define\s+{name}\s+(\d+)U", hc)
      self.assertIsNotNone(m, name)
      self.assertEqual(val, int(m.group(1)), name)


# The panda's bench test modes (parked FCA11 braking 64, rolling FCA11 braking 64|128, parked steering sweep 512) are gone
# (0092). They made the panda accept brake or steering frames WITHOUT controls_allowed, so their bits must now do nothing.
# 64/128/512 stay retired bench bits; the remapped pedal is 16384 (fork-private high bit), and the bit
# that flag left, 32, must do nothing either: upstream owns it.
@parameterized_class([{**lda, "RETIRED_BITS": bits} for bits in (32, 128, 512) for lda in LDA_BUTTON])
class TestHyundaiRetiredTestModeBits(TestHyundaiNonSCCSafety):
  """
    The whole non-SCC suite with the bits of one retired test mode set (it must not notice them), and the proof that
    the bits change no state, no config and no verdict in ANY Hyundai mode, the car's own pedal + FCA11 mode included.
  """
  RETIRED_BITS = 0
  FCA11_CAR_SP = HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.GAS_INTERCEPTOR | HyundaiSafetyFlagsSP.GAS_INTERCEPTOR_REMAPPED | \
                 HyundaiSafetyFlagsSP.FCA11_LONG | HyundaiSafetyFlagsSP.CN7_STEER_RAMP | HyundaiSafetyFlagsSP.PEDAL_FAULT_GRACE

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiRetiredTestModeBits":
      raise unittest.SkipTest

  def setUp(self):
    super().setUp()
    self._safety_param_sp |= self.RETIRED_BITS
    self.safety.set_current_safety_param_sp(self._safety_param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0)
    self.safety.init_tests()

  def _arm(self, sp, mode=CarParams.SafetyModel.hyundai, param=0):
    self.safety.init_tests()
    self.safety.set_timer(1_000_000)
    self.safety.set_current_safety_param_sp(sp)
    self.safety.set_safety_hooks(mode, param)

  def _state(self):
    """both copies' bytes, with the raw param (the one field that has to differ) blanked"""
    off = libsafety_py.ffi.offsetof("SafetyCopy", "setup") + libsafety_py.ffi.offsetof("SafetySetup", "current_safety_param_sp")
    out = []
    for copy in ("safety_a", "safety_b"):
      b = bytearray(common.state_buffer(copy)[:])
      b[off:off + 2] = b"\x00\x00"
      out.append(bytes(b))
    return out

  def _fca11(self, **values):
    return self.packer.make_can_msg_safety("FCA11", 0, {"FCA_Status": 2, **values})

  def test_names_are_gone(self):
    for name in ("FCA11_BRAKE_TEST", "FCA11_ROLLING_TEST", "LKAS_PARK_TEST"):
      self.assertFalse(hasattr(HyundaiSafetyFlagsSP, name), name)
      for path in (HYUNDAI_COMMON_H, HYUNDAI_H):
        with open(path) as f:
          self.assertNotIn(name, f.read(), path)

  def test_bits_change_no_state_and_no_config(self):
    hkg = HyundaiSafetyFlags
    sps = [HyundaiSafetyFlagsSP.DEFAULT, HyundaiSafetyFlagsSP.NON_SCC, HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.GAS_INTERCEPTOR,
           HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.GAS_INTERCEPTOR | HyundaiSafetyFlagsSP.FCA11_LONG, self.FCA11_CAR_SP]
    params = (0, hkg.EV_GAS, hkg.HYBRID_GAS, hkg.FCEV_GAS, hkg.CAMERA_SCC, hkg.LONG)
    for mode in (CarParams.SafetyModel.hyundai, CarParams.SafetyModel.hyundaiLegacy, CarParams.SafetyModel.hyundaiCanfd):
      for param in params:
        for sp in sps:
          with self.subTest(mode=mode, param=param, sp=sp):
            self._arm(sp | self.SAFETY_PARAM_SP, mode, param)
            want = self._state()
            self._arm(sp | self.SAFETY_PARAM_SP | self.RETIRED_BITS, mode, param)
            # (the first offsets that differ, not a diff of two whole states)
            diff = [(copy, i) for copy, (a, b) in enumerate(zip(want, self._state(), strict=True)) for i in range(len(a)) if a[i] != b[i]]
            self.assertEqual([], diff[:8])

  def test_no_brakes_and_no_steering_without_controls(self):
    """what each mode used to accept with openpilot stopped: parked in P (64, 512) and rolling in D (64|128)"""
    for sp in (HyundaiSafetyFlagsSP.NON_SCC, self.FCA11_CAR_SP):
      for speed_raw, gear in ((0, 0), (20 * 32, 5)):
        with self.subTest(sp=sp, speed_raw=speed_raw, gear=gear):
          self._arm(sp | self.SAFETY_PARAM_SP | self.RETIRED_BITS)
          for m in (self._user_brake_msg(False), self._user_gas_msg(0), self._speed_msg(speed_raw),
                    self.packer.make_can_msg_safety("LVR12", 0, {"CF_Lvr_Gear": gear})):
            self.assertTrue(self._rx(m))
          self.assertFalse(self.safety.get_controls_allowed())
          for dec in (1, 10, 30):
            for warn in (0, 3):
              self.assertFalse(self._tx(self._fca11(CR_VSM_DecCmd=(dec + 0.25) * 0.01, CF_VSM_Prefill=1, FCA_CmdAct=1, CF_VSM_Warn=warn)))
              self.assertFalse(self._tx(self._fca11(CR_VSM_DecCmd=(dec + 0.25) * 0.01, CF_VSM_Prefill=1, FCA_CmdAct=1, CF_VSM_DecCmdAct=1,
                                                    CF_VSM_Warn=warn)))
          for torque in (1, 3, -3):
            self.assertFalse(self._tx(self._torque_cmd_msg(torque)))
          # the stock camera keeps the ESC
          self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x38D))

  def test_same_verdicts_on_random_traffic(self):
    """the same 3,000 random frames with and without the bits: every rx, tx and forwarding verdict and the state after
    every frame agree, on the plain non-SCC mode and on the car's own"""
    pedal = CANPackerSafety(GAS_INTERCEPTOR_DBC)

    def pedal_msg(gas, cnt):
      addr, dat, bus = pedal.make_can_msg(REMAPPED_IDS.sensor_msg, 0, {"INTERCEPTOR_GAS": gas, "INTERCEPTOR_GAS2": gas, "PEDAL_COUNTER": cnt & 0xF})
      dat = bytearray(dat)
      dat[5] = crc8_pedal(dat[:5])
      return libsafety_py.make_CANPacket(addr, bus, bytes(dat))

    def brake_msg(dec):
      on = int(dec > 0)
      return self._fca11(CR_VSM_DecCmd=(dec + 0.25) * 0.01 if dec else 0, CF_VSM_Prefill=on, FCA_CmdAct=on, CF_VSM_Warn=3 * on)

    def run(sp, seed):
      rng = random.Random(seed)
      self.packer = CANPackerSafety("hyundai_can_generated")
      self.__class__.cnt_gas = 0
      self._arm(sp)
      self.safety.set_mads_params(True, False, False)
      out, t, cnt = [], 1_000_000, 0
      for _ in range(3000):
        t += rng.randint(200, 12_000)
        self.safety.set_timer(t)
        k = rng.random()
        if k < 0.7:
          cnt += 1
          make, *args = rng.choice(((self._user_brake_msg, rng.random() < 0.05), (self._speed_msg, rng.choice((0, 0, 10, 20 * 32, 40 * 32))),
                                    (self._acc_state_msg, rng.random() < 0.02), (pedal_msg, rng.choice((0, 0, 0, 0x1000)), cnt),
                                    (self._button_msg, rng.choice((0, 0, 0, 0, 4))),
                                    (self.packer.make_can_msg_safety, "LVR12", 0, {"CF_Lvr_Gear": rng.choice((5, 5, 5, 0))}),
                                    (self.packer.make_can_msg_safety, "FCA11", 2, {"CR_VSM_DecCmd": rng.choice((0, 0, 0, 0.1))})))
          out.append(self._rx(make(*args)))
        elif k < 0.97:
          make, *args = rng.choice(((brake_msg, rng.choice((0, 1, 4, 8, 12))), (self._torque_cmd_msg, rng.randint(-12, 12)),
                                    (common.make_msg, 0, 0x700, 6, bytes([0, rng.choice((0, 200)), 0, 0, 0x80, 0]))))
          out.append(self._tx(make(*args)))
        else:
          self.safety.safety_heartbeat(rng.random() < 0.9)
          self.safety.safety_heartbeat_mads(rng.random() < 0.9)
          self.safety.safety_tick()
        out.append(self.safety.safety_fwd_hook(2, rng.choice((0x38D, 0x340))))
        out.append(hash(tuple(self._state())))
      return out

    for seed, sp in enumerate((HyundaiSafetyFlagsSP.NON_SCC, self.FCA11_CAR_SP, self.FCA11_CAR_SP)):
      with self.subTest(sp=sp, seed=seed):
        want = run(sp | self.SAFETY_PARAM_SP, seed)
        got = run(sp | self.SAFETY_PARAM_SP | self.RETIRED_BITS, seed)
        self.assertEqual(len(want), len(got))
        self.assertIsNone(next((i for i in range(len(want)) if want[i] != got[i]), None), "the first differing step")
        self.assertGreater(len(set(want)), 100)     # the traffic did move the state


@parameterized_class(LDA_BUTTON)
class TestHyundaiFca11LongSafety(TestHyundaiNonSCCGasInterceptorSafety):
  """
    PRODUCTION FCA11 long braking (bit 256, HyundaiFca11Brake). Rides ON TOP of the comma pedal with openpilot
    ENGAGED (controls_allowed AND heartbeat_engaged): TX = the pedal list + FCA11 (dynamic camera blocking), the
    pedal path stays fully active. Actuating FCA11 is legal only inside the window (gear D, no pedal, every wheel
    above 9 km/h raw 288, fresh inputs, no cut), capped at 0.30 g, rate-limited (+4 LSB per accepted frame, the
    reference restarting from 0 after a passive frame or a stale stream), with NO duration budget and NO cooldown
    (0035), camera request hands back the same frame. A DRIVER-INPUT cut (brake / gas / gear != D) re-arms on the next
    openpilot RESUME edge (controls_allowed rising, mirroring the car layer's blocked_until_resume) but CLEARS only
    on the first CLEAN frame after that grant (G9b): an input merely HELD at the grant (the drive-14 engage-with-foot-
    on-gas) keeps the latch for that frame and stops barring actuation the moment it is actually released. A pedal
    fault and a camera request LATCH until the next init.
  """
  # pedal list + FCA11 (check_relay, dynamic blocking via hyundai_fwd_hook). NO CLU11: the pedal TX list has none.
  TX_MSGS = [[0x340, 0], [0x485, 0], [0x200, 0], [0x38D, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485, 0x38D)}
  # openpilot steers in this production mode (LKAS11/LFAHDA in the TX list), so the camera's copies stay blocked.
  # 0x38D is NOT listed: its blocking is dynamic (hyundai_fwd_hook) and tested explicitly below.
  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485]}
  DEC_CAP = HYUNDAI_FCA11_LONG_MAX_DEC
  RAW_PER_KPH = 32
  IN_WINDOW_RAW = 20 * 32  # 20 km/h
  cnt_lvr = 0

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiFca11LongSafety":
      raise unittest.SkipTest

  def setUp(self):
    super().setUp()

  def _pedal_sp(self) -> int:
    return super()._pedal_sp() | HyundaiSafetyFlagsSP.FCA11_LONG

  def _engage(self, controls=True, heartbeat=True):
    self.safety.set_controls_allowed(controls)
    self.safety.safety_heartbeat(heartbeat)

  # TCS13 FCA_ACK (18) / StandStill (47) on every TCS13 this class sends: (0, 0) by default. The retired stop-hold tests set
  # (1, 1) = the ESC executing our brake at its standstill, the state in which the old window accepted the pair.
  esc_hold = (0, 0)

  def _user_brake_msg(self, brake):
    values = {"DriverOverride": 2 if brake else random.choice((0, 1, 3)),
              "FCA_ACK": self.esc_hold[0], "StandStill": self.esc_hold[1]}
    return self.packer.make_can_msg_safety("TCS13", 0, values)

  def _gear_msg(self, gear):
    return self.packer.make_can_msg_safety("LVR12", 0, {"CF_Lvr_Gear": gear})

  def _wheel_msg(self, fl, fr=None, rl=None, rr=None):
    vals = {"FL": fl, "FR": fl if fr is None else fr, "RL": fl if rl is None else rl, "RR": fl if rr is None else rr}
    values = {"WHL_SPD_%s" % k: v * 0.03125 for k, v in vals.items()}
    return self.packer.make_can_msg_safety("WHL_SPD11", 0, values)

  def _open_window(self, speed_raw=None):
    # a complete window implies the production gate: openpilot engaged (controls_allowed + heartbeat)
    self._win_raw = speed_raw
    self._engage(True, True)
    self.assertTrue(self._rx(self._user_brake_msg(False)))
    # the C window needs both fresh: the pedal sensor (0x201 / 0x701, the driver's gas) and EMS16 (the factory-cruise lamps)
    self.assertTrue(self._rx(self._user_gas_msg(0)))
    self.assertTrue(self._rx(self._interceptor_user_gas(0)))
    self.assertTrue(self._rx(self._gear_msg(5)))
    self.assertTrue(self._rx(self._wheel_msg(self.IN_WINDOW_RAW if speed_raw is None else speed_raw)))

  def _rearm(self, sp=None):
    self.safety.set_current_safety_param_sp(self._pedal_sp() if sp is None else sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0)
    self.safety.set_timer(1000000)
    self._engage(True, True)

  def _fca11(self, dec=0, prefill=0, hba=0, cmd_act=0, dec_cmd_act=0, stop_req=0, warn=0, bus=0, belt=0):
    values = {"CR_VSM_DecCmd": (dec + 0.25) * 0.01 if dec else 0, "CF_VSM_Prefill": prefill, "CF_VSM_HBACmd": hba,
              "FCA_CmdAct": cmd_act, "CF_VSM_DecCmdAct": dec_cmd_act, "FCA_StopReq": stop_req, "FCA_Status": 2,
              "CF_VSM_Warn": warn, "CF_VSM_BeltCmd": belt}
    return self.packer.make_can_msg_safety("FCA11", bus, values)

  def _brake_cmd(self, dec):
    # variant B: Prefill + Warn 3 + CmdAct, DecCmdAct 0
    return self._fca11(dec=dec, prefill=1, warn=3, cmd_act=1, dec_cmd_act=0)

  def _cam_fca11(self, **kw):
    values = {"FCA_Status": 2}
    values.update(kw)
    return self.packer.make_can_msg_safety("FCA11", 2, values)

  def _rx_all_but_pedal(self):
    # FCA11_LONG adds the gear (LVR12) and camera (0x38D bus 2) RX checks; feed them so the pedal stays the only
    # missing required stream the inherited pedal-health tests probe.
    super()._rx_all_but_pedal()
    self._rx(self._gear_msg(5))
    self._rx(self._cam_fca11())

  def _now(self):
    return self.safety.microsecond_timer_get()             # timer_step is 0 here: reading the clock does not move it

  def _tx_brake(self, target):
    """A decel ramp at the host's real rate (+RATE_STEP per 20 ms, the inputs kept fresh), ending exactly on `target`;
    returns the last verdict. It moves the clock: use _now() afterwards."""
    dec, t, last = 0, self._now(), True
    while dec < target:
      dec = min(target, dec + HYUNDAI_FCA11_LONG_RATE_STEP)
      t += self.PERIOD_MS * 1000
      self.safety.set_timer(t)
      self._feed_inputs(self._win_raw)
      last = self._tx(self._brake_cmd(dec))
    return last

  # *** window: controls_allowed AND heartbeat_engaged ***

  def test_no_scc_actuation_allowed(self):
    # 0030: FCA11_LONG deliberately allows the 0x38D mirror (that IS the feature), so the inherited pedal-long
    # sweep is overridden to drop 0x38D and keep every OTHER SCC-replacement address blocked.
    self.safety.set_controls_allowed(True)
    for addr in (0x420, 0x421, 0x50A, 0x389, 0x4A2, 0x483, 0x7D0):
      self.assertFalse(self._tx(common.make_msg(0, addr, 8)), f"{addr=:#x}")

  def test_needs_controls_and_heartbeat(self):
    for controls, heartbeat in ((False, False), (True, False), (False, True)):
      with self.subTest(controls=controls, heartbeat=heartbeat):
        self._rearm()
        self._open_window()
        self._engage(controls, heartbeat)
        self.assertFalse(self._tx(self._brake_cmd(1)))
        # 0030 (D2-i): a PASSIVE frame is NOT engagement-gated any more. It is the camera's own idle shape (all
        # brake fields 0, Warn 0) and accepting it can only CLOSE the panda episode, never actuate - so it is
        # accepted even while disengaged / with a stale heartbeat. FALSIFIABLE CONTRAST: on the 29-patch tree this
        # asserted False (the close frame was refused at an engage/disengage edge -> the episode never closed).
        self.assertTrue(self._tx(self._fca11()))
    self._rearm()
    self._open_window()
    self._engage(True, True)
    self.assertTrue(self._tx(self._brake_cmd(1)))
    self.assertTrue(self._tx(self._fca11()))

  def test_passive_close_accepted_while_disengaged_or_heartbeat_stale(self):
    """0030 (D2-i) regression, the 860-frame stale act_active defect (drives 14f): the passive close frame the car
    layer sends on an engage/disengage edge must be ACCEPTED even with !controls_allowed / !heartbeat_engaged, so
    the panda episode CLOSES and the NEXT brake starts fresh (0035: from the onset step, with no cooldown). ACTUATING
    frames stay gated exactly as before. FALSIFIABLE CONTRAST: every assertTrue on a passive frame below fails on
    the deployed 29-patch tree (the passive frame was refused, so the episode never closed)."""
    # (a) passive close at a DISENGAGE edge (!controls_allowed): must be accepted -> episode ends
    self._rearm()
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))               # episode open
    self._engage(False, False)                                 # disengaged: !controls_allowed
    self.assertTrue(self._tx(self._fca11()), "passive close must be accepted on a disengage edge")
    # the accepted passive frame ENDED the episode; the next brake is a NEW episode, accepted at once (0035: no cooldown)
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))
    # (b) passive close at an ENGAGE edge with the heartbeat still stale (!heartbeat_engaged): accepted
    self._rearm()
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))
    self._engage(True, False)                                  # engaged but heartbeat not yet (pandad 10 Hz step)
    self.assertTrue(self._tx(self._fca11()), "passive close must be accepted with a stale heartbeat")
    # an ACTUATING frame is still refused while the heartbeat is stale (actuation gate unchanged)
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self._engage(True, True)
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))             # 0035: fresh episode at once, no cooldown

  def test_floor_and_no_ceiling(self):
    # 0040: the speed floor is DELETED. Actuation is ACCEPTED at the old 9 km/h boundary, below it, at a crawl and at
    # a full stop; there is still NO ceiling (200 km/h accepted). FALSIFIABLE CONTRAST: on the 39-patch tree `lo` and
    # `lo - 1` are REFUSED (that was the floor); here everything is accepted.
    lo = 9 * self.RAW_PER_KPH
    for raw, ok in ((lo, True), (lo - 1, True), (1, True), (0, True), (raw_hi := 200 * self.RAW_PER_KPH, True)):
      with self.subTest(raw=raw):
        self._rearm()
        self._open_window(raw)
        self.assertEqual(ok, self._tx(self._brake_cmd(1)))

  def test_each_wheel_policed(self):
    # 0040: there is no per-wheel speed floor any more. Each wheel independently may read ANY speed (including 0) and
    # actuation is still accepted; freshness of the WHL_SPD11 stream is the only speed-related requirement (tested
    # separately by test_stale_input_blocks). FALSIFIABLE CONTRAST: on the 39-patch tree every case below refuses.
    lo = 9 * self.RAW_PER_KPH
    for i in range(4):
      for raw in (0, 1, lo, lo - 1):
        with self.subTest(wheel=i, raw=raw):
          self._rearm()
          self._open_window()
          w = [self.IN_WINDOW_RAW] * 4
          w[i] = raw
          self._rx(self._wheel_msg(*w))
          self.assertTrue(self._tx(self._brake_cmd(1)), f"wheel {i} raw {raw}")

  # *** 0040: the speed FLOOR is removed; a full stop + hold is legal, and the ramp/cap are the only bounds ***

  def test_floor_removed_now_sends_through_zero(self):
    """0040 REQUIREMENT: an actuating frame at v_slowest == 0 is ACCEPTED (it was REFUSED before), and the whole
    sub-9-km/h band is accepted. FALSIFIABLE CONTRAST: on the 39-patch tree every case here is refused (the floor);
    the clean tree + this test file FAILS. The ramp and the 0.30 g cap still bound the frame; the HOST_HB watchdog,
    the camera-owns / pedal-fault / brake / gear latches are all re-checked at v == 0 too."""
    # raw 0 (a full stop) is now accepted, at every level up the ramp
    self._rearm()
    self._open_window(0)
    self.assertTrue(self._tx(self._brake_cmd(1)), "raw 0: first ramp step accepted")
    self.assertTrue(self._tx(self._brake_cmd(1 + HYUNDAI_FCA11_LONG_RATE_STEP)), "raw 0: ramp step accepted")
    # the cap still bounds it even at a standstill: 31 refused, exactly RATE_STEP over the last accepted is fine
    self.assertFalse(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_MAX_DEC + 1)), "the 0.30 g cap still bounds at v=0")
    # a fresh arm holding at raw 0, held long: still accepted (no self-imposed stop termination / hold cap)
    self._rearm()
    self._open_window(0)
    t, last, refusals = self._stream(1000000, 5000)
    self.assertEqual((HYUNDAI_FCA11_LONG_MAX_DEC, []), (last, refusals), "a 5 s standstill hold is unimpeded")
    # the whole sub-floor band (slowest wheel 0 .. 9 km/h) is accepted
    for raw in (0, 1, 50, 9 * self.RAW_PER_KPH - 1, 9 * self.RAW_PER_KPH):
      with self.subTest(raw=raw):
        self._rearm()
        self._open_window(raw)
        self.assertTrue(self._tx(self._brake_cmd(1)), f"raw {raw} must be accepted (no floor)")

  def test_floor_removed_still_refuses_on_watchdog_and_latches_at_zero(self):
    """0040: removing the floor must NOT weaken the OTHER gates. At a full stop (raw 0) a stale host is still refused
    by the HOST_HB watchdog, and the camera-owns / pedal-fault / gear != D / driver-brake latches still refuse."""
    # stale host at raw 0: the liveness watchdog still refuses (the floor's replacement bound). Seed the host clock
    # first (a benign host frame) so the watchdog measures a real gap.
    self._rearm()
    self._open_window(0)
    self.assertTrue(self._tx(self._interceptor_gas_cmd(0)), "benign host frame seeds the liveness clock")
    self.safety.set_timer(1000000 + HYUNDAI_FCA11_LONG_HOST_HB_TIMEOUT_US + 100000)
    self._feed_inputs(speed_raw=0)
    self.assertFalse(self._tx(self._brake_cmd(1)), "raw 0 + stale host: still refused")
    # driver brake at raw 0
    self._rearm()
    self._open_window(0)
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self._tx(self._brake_cmd(1)), "raw 0 + driver brake: still refused")
    # gear != D at raw 0
    self._rearm()
    self._open_window(0)
    self._rx(self._gear_msg(4))
    self.assertFalse(self._tx(self._brake_cmd(1)), "raw 0 + gear != D: still refused")
    # pedal fault at raw 0
    self._rearm()
    self._open_window(0)
    self._rx(self._interceptor_user_gas(0, state=1))
    self.assertFalse(self._tx(self._brake_cmd(1)), "raw 0 + pedal fault: still refused")
    # camera owns at raw 0
    self._rearm()
    self._open_window(0)
    self._rx(self._cam_fca11(CR_VSM_DecCmd=0.10))     # 0053: a camera BRAKE (a warning no longer refuses)
    self.assertFalse(self._tx(self._brake_cmd(1)), "raw 0 + camera braking: still refused")

  def test_floor_constant_absent_from_the_header(self):
    """0040: the floor MACRO is DELETED from safety/modes/hyundai.h (not merely unused). FALSIFIABLE CONTRAST: it is
    present on the 39-patch tree, so this test fails there."""
    h = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "modes", "hyundai.h")
    with open(h) as f:
      lines = f.readlines()
    self.assertFalse(any(ln.strip().startswith("#define HYUNDAI_FCA11_LONG_MIN_SPEED") for ln in lines),
                     "the floor macro must be gone from the header")
    # ...and it is used in no CODE line (a comment referencing the deleted macro is fine and deliberate)
    code = [ln.split("//", 1)[0] for ln in lines]
    self.assertFalse(any("HYUNDAI_FCA11_LONG_MIN_SPEED" in ln for ln in code),
                     "no live use of the deleted floor identifier")

  def _window_feeds(self):
    """one valid frame of each input the window needs fresh, by name"""
    return {"brake": lambda: self._rx(self._user_brake_msg(False)), "ems16": lambda: self._rx(self._user_gas_msg(0)),
            "pedal": lambda: self._rx(self._interceptor_user_gas(0)), "gear": lambda: self._rx(self._gear_msg(5)),
            "speed": lambda: self._rx(self._wheel_msg(self.IN_WINDOW_RAW))}

  def test_needs_every_input_seen(self):
    feeds = self._window_feeds()
    for missing in feeds:
      with self.subTest(missing=missing):
        self._rearm()
        self.safety.set_timer(50000)
        for name, f in feeds.items():
          if name != missing:
            f()
        self.assertFalse(self._tx(self._brake_cmd(1)))
        self.assertTrue(self._tx(self._fca11()))
        feeds[missing]()                       # the one that was missing is what opens the window
        self.assertTrue(self._tx(self._brake_cmd(1)))

  def test_stale_input_blocks(self):
    feeds = self._window_feeds()
    for stale in feeds:
      with self.subTest(stale=stale):
        self._rearm()
        self._open_window()
        self.assertTrue(self._tx(self._brake_cmd(1)))
        self.safety.set_timer(1000000 + 100001)  # just past 100 ms
        for name, f in feeds.items():
          if name != stale:
            f()
        self.assertFalse(self._tx(self._brake_cmd(1)))
        feeds[stale]()
        self.assertTrue(self._tx(self._brake_cmd(1)))
    self._rearm()
    self._open_window()
    self.safety.set_timer(1000000 + 100000)  # exactly 100 ms is fresh
    self.assertTrue(self._tx(self._brake_cmd(1)))

  # *** 0095 (review M9): the gas freshness check watches the pedal sensor, the frame gas_pressed is read from ***

  def _brake_with_silent_sensor(self, frames=100, sensor=None):
    """openpilot brakes at a constant 20 LSB every 20 ms; from the last good sensor frame on, every other input stays fresh
    and the driver floors the pedal (EMS16 says so, the sensor cannot). `sensor(k)` runs before frame k (fault injection).
    Returns [(ms since the last good sensor frame, accepted)]"""
    self._rearm()
    self._open_window()
    t, _, refusals = self._stream(1000000, 2000, target=20)      # the last sensor frame arrives at t
    self.assertEqual([], refusals)
    out = []
    for k in range(1, frames + 1):
      self.safety.set_timer(t + k * self.PERIOD_MS * 1000)
      for m in (self._user_brake_msg(False), self._user_gas_msg(1), self._gear_msg(5), self._wheel_msg(self.IN_WINDOW_RAW)):
        self.assertTrue(self._rx(m))
      if sensor is not None:
        sensor(k)
      out.append((k * self.PERIOD_MS, self._tx(self._brake_cmd(20))))
    return out

  def test_silent_pedal_sensor_stops_braking_within_100_ms(self):
    """FAIL-BEFORE: the freshness stamp came from EMS16, so with the sensor off the bus and the driver on the gas the panda
    accepted all 100 frames (2 s; on the car until the 1 Hz lag check, up to 1.95 s)."""
    got = self._brake_with_silent_sensor()
    self.assertEqual([(ms, ms <= 100) for ms, _ in got], got)
    self.assertTrue(self._tx(self._fca11()), "the passive frame still passes: braking can always be released")

  def test_silent_pedal_sensor_comes_back(self):
    # it comes back with the pedal down: still refused, by gas_pressed itself. It comes back with the pedal up: braking is
    # served again at once, from the onset step (our stream went stale meanwhile)
    self._brake_with_silent_sensor(20)
    self._rx(self._interceptor_user_gas(0x1000))
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self._brake_with_silent_sensor(20)
    self._rx(self._interceptor_user_gas(0))
    self.assertFalse(self._tx(self._brake_cmd(20)))
    self.assertTrue(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_RATE_STEP)))

  def test_bad_or_foreign_sensor_frames_do_not_count_as_fresh(self):
    # a frame with a bad checksum says nothing about the pedal (it also drops controls: engaged again here, so that the
    # refusal can only come from the freshness check). Nor does the sensor of the other pedal dialect
    def corrupt(k):
      msg = self._interceptor_user_gas(0)
      msg[0].data[5] ^= 0xFF
      self.assertFalse(self._rx(msg))
      self._engage(True, True)
      self._rx(self._wheel_msg(self.IN_WINDOW_RAW))

    def foreign(k):
      self._rx(self._interceptor_user_gas(0, ids=self.OTHER_IDS))

    for name, sensor in (("corrupt", corrupt), ("other dialect", foreign)):
      with self.subTest(name):
        got = self._brake_with_silent_sensor(15, sensor)
        self.assertEqual([(ms, ms <= 100) for ms, _ in got], got)

  def test_ems16_is_still_checked(self):
    # the pedal sensor alone is not enough: EMS16 carries the factory-cruise lamps the MAIN lockout reads
    self._rearm()
    self._open_window()
    t, _, _ = self._stream(1000000, 1000, target=20)
    for k in range(1, 11):
      self.safety.set_timer(t + k * self.PERIOD_MS * 1000)
      for name, f in self._window_feeds().items():
        if name != "ems16":
          f()
      self.assertEqual(k * self.PERIOD_MS <= 100, self._tx(self._brake_cmd(20)), k)

  def test_gear_gate(self):
    for gear in (0, 4, 6, 7, 8, 12):
      with self.subTest(gear=gear):
        self._rearm()
        self._open_window()
        self._rx(self._gear_msg(gear))
        self.assertFalse(self._tx(self._brake_cmd(1)))

  # *** cap / shapes ***

  def test_c_python_cap_match(self):
    self._open_window()
    self.assertTrue(self._tx_brake(self.DEC_CAP))
    self.assertFalse(self._tx(self._brake_cmd(self.DEC_CAP + 1)))

  def test_cap_python_mirror(self):
    # the C constant must equal the Python one (values.py is the C mirror's source of truth)
    self.assertEqual(self.DEC_CAP, HYUNDAI_FCA11_LONG_MAX_DEC)

  def test_hba_stopreq_dec_cmd_act_blocked(self):
    # every HBA / StopReq combination is refused, and DecCmdAct is refused everywhere (variant B)
    self._open_window()
    for hba in (1, 2, 3):
      self.assertFalse(self._tx(self._fca11(dec=1, prefill=1, warn=3, hba=hba, cmd_act=1)))
    self.assertFalse(self._tx(self._fca11(dec=1, prefill=1, warn=3, cmd_act=1, stop_req=1)))
    self.assertFalse(self._tx(self._fca11(dec=1, prefill=1, warn=3, cmd_act=1, hba=1, stop_req=1)))
    self.assertFalse(self._tx(self._fca11(dec=1, prefill=1, warn=3, cmd_act=1, dec_cmd_act=1)))  # variant B: DecCmdAct stays 0

  # *** 0093: the ESC stop-hold window (0033 / 0036) is gone: only the camera may set HBACmd, BeltCmd or StopReq ***

  STOP_HOLD_MIN_DEC = 7     # the old window's hold level
  STOP_RAW = 32             # the old window's fastest-wheel bound, 1.0 km/h

  def _hold_cmd(self, dec, hba=1, stop_req=1, belt=0):
    return self._fca11(dec=dec, prefill=1, warn=3, cmd_act=1, hba=hba, stop_req=stop_req, belt=belt)

  def _hold_ready(self, speed_raw=0, dec=8, esc=(1, 1)):
    """Fresh arm, window open at `speed_raw` with TCS13 reporting `esc` = (FCA_ACK, StandStill), a legal plain variant-B
    ramp up to `dec` (so the rise gate allows `dec`)."""
    self.esc_hold = esc
    self._rearm()
    self._open_window(speed_raw)
    self.assertTrue(self._tx_brake(dec), "precondition: the plain ramp is accepted")

  def test_stop_hold_window_is_gone_from_the_header(self):
    with open(HYUNDAI_H) as f:
      src = f.read()
    for name in ("STOP_HOLD", "stop_hold", "esc_ack", "esc_standstill", "speed_max"):
      self.assertNotIn(name, src)

  def test_stop_hold_pair_refused_where_the_old_window_accepted_it(self):
    """the exact state 0033 / 0036 allowed: engaged, a true standstill, the ESC acknowledging our brake, at a hold level.
    The pair is refused, and the plain hold frame at the same level goes through."""
    for raw in (0, 1, self.STOP_RAW):
      for dec in (self.STOP_HOLD_MIN_DEC, 8, 30, self.DEC_CAP):
        with self.subTest(raw=raw, dec=dec):
          self._hold_ready(raw, dec=dec)
          self.assertFalse(self._tx(self._hold_cmd(dec)))
          self.assertTrue(self._tx(self._brake_cmd(dec)))

  def test_camera_only_bits_refused_in_every_state(self):
    """every HBACmd / StopReq / BeltCmd value, on actuating and passive frames, at a stop and rolling, whatever the ESC
    says. A refused frame does not move the rate reference or our ownership of FCA11."""
    bits = [(hba, stop, belt) for hba in range(4) for stop in (0, 1) for belt in range(8) if hba or stop or belt]
    for raw in (0, self.STOP_RAW, self.STOP_RAW + 1, self.IN_WINDOW_RAW):
      for esc in ((0, 0), (1, 1)):
        with self.subTest(raw=raw, esc=esc):
          self._hold_ready(raw, dec=8, esc=esc)
          for hba, stop, belt in bits:
            self.assertFalse(self._tx(self._hold_cmd(8, hba=hba, stop_req=stop, belt=belt)), (hba, stop, belt))
            self.assertFalse(self._tx(self._fca11(hba=hba, stop_req=stop, belt=belt)), ("passive", hba, stop, belt))
          self.assertTrue(self._tx(self._brake_cmd(8)))
          self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x38D))

  def test_camera_only_bits_still_hand_over_from_the_camera(self):
    # the same bits on the CAMERA's frame keep their meaning: it is braking, so it gets the ESC back at once
    for cam in ({"FCA_StopReq": 1}, {"CF_VSM_HBACmd": 1}, {"CF_VSM_BeltCmd": 1}):
      with self.subTest(cam=cam):
        self._hold_ready(0, dec=8)
        self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x38D))
        self._rx(self._cam_fca11(**cam))
        self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x38D))
        self.assertFalse(self._tx(self._brake_cmd(8)))

  def test_long_standstill_hold_without_the_pair(self):
    # what the car really sends at a stop: the plain frame at a constant level, for as long as it wants
    self._hold_ready(0, dec=30)
    t0 = self._now()
    for i in range(500):
      self.safety.set_timer(t0 + (i + 1) * self.PERIOD_MS * 1000)
      self._feed_inputs(speed_raw=0)
      self.assertTrue(self._tx(self._brake_cmd(30)), f"hold frame {i}")
    self.assertTrue(self._tx(self._fca11()))

  def test_logged_route_195_hold_frame_accepted_and_its_pair_variant_refused(self):
    """The camera's own 0x38D on bus 2 at t=9851.314 was `00 00 08 00 d0 7f fe 94`; the production builder turns it into the
    host frame the car sent 8 ms later, `19 1e 18 00 d8 7f fe d7` (Prefill 1, DecCmd 30, Warn 3, CmdAct 1). Those raw bytes
    are accepted at the logged hold inputs; the same bytes with HBACmd 1 + StopReq 1 are refused."""
    from opendbc.sunnypilot.car.hyundai import fca11_long as fl
    cam = bytes.fromhex("00000800d07ffe94")
    logged = bytes.fromhex("191e1800d87ffed7")
    base = fl.Fca11MirrorFrame(dec_cmd=30, prefill=True, warn=3, cmd_act=True, dec_cmd_act=False)
    self.assertEqual(logged, fl.build_fca11_frame(cam, 11, base), "the builder must reproduce the logged host frame")
    pair = bytearray(logged)
    pair[0] |= 0x02                                          # CF_VSM_HBACmd = 1 (bits 1-2)
    pair[2] |= 0x20                                          # FCA_StopReq (bit 21)
    pair[7] = fl.hyundai_checksum(bytes(pair[:7]))
    for raw in (0, 1, 10):                                   # logged fastest wheel 0.00-0.31 km/h
      with self.subTest(raw=raw):
        self._hold_ready(raw, dec=30)
        self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x38D, 0, logged)))
        self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x38D, 0, bytes(pair))))

  def test_warn_shape_policed(self):
    self._open_window()
    # actuating frames must carry Warn 3; passive frames must carry Warn 0
    self.assertFalse(self._tx(self._fca11(dec=1, prefill=1, warn=0, cmd_act=1)))
    self.assertFalse(self._tx(self._fca11(dec=1, prefill=1, warn=1, cmd_act=1)))
    self.assertTrue(self._tx(self._fca11(prefill=1, warn=3)))          # prefill-only: an actuation bit, Warn 3
    self.assertFalse(self._tx(self._fca11(warn=3)))                    # Warn 3 with no actuation at all: rejected

  # *** rate limit ***

  def test_rate_ramp(self):
    self._open_window()
    step = HYUNDAI_FCA11_LONG_RATE_STEP
    # first frame of an episode is capped at RATE_STEP from zero
    self.assertFalse(self._tx(self._brake_cmd(step + 1)))
    self.assertTrue(self._tx(self._brake_cmd(step)))
    # growth above last accepted + step is rejected, and does not move the reference
    self.assertFalse(self._tx(self._brake_cmd(step * 2 + 1)))
    self.assertTrue(self._tx(self._brake_cmd(step * 2)))
    # release is immediate and resets the reference down
    self.assertTrue(self._tx(self._brake_cmd(1)))
    self.assertTrue(self._tx(self._brake_cmd(1 + step)))
    self.assertFalse(self._tx(self._brake_cmd(1 + step * 2 + 1)))

  # *** 0097 (review L8): the ramp limit holds in time, not only per frame ***

  RAMP_PERIOD_US = 20_000   # == HYUNDAI_FCA11_LONG_RAMP_PERIOD_US, one camera period
  RAMP_AHEAD_US = 120_000   # == HYUNDAI_FCA11_LONG_RAMP_AHEAD_US: the longest stall our stream survives, plus one period
  RAMP_BURST = 6            # so many raises can come at once
  # the three real ramps that came closest to the limit, of 14,433 raises on 30 h of drives: (us, level) of consecutive accepted
  # frames (route 1d9 by the panda's echoes, 1f8 and 1c4 by openpilot's send times). Two raises are 9-14 ms apart in each
  REAL_RAMPS = {
    "1d9": ((0, 30), (50040, 32), (59364, 34), (79847, 36), (89887, 38), (119843, 40), (130152, 40), (149654, 40)),
    "1f8": ((0, 30), (34600, 32), (48606, 34), (64998, 36), (84056, 38), (101621, 40), (121015, 40), (141779, 40)),
    "1c4": ((0, 8), (22123, 8), (43933, 9), (65618, 9), (88971, 11), (111515, 11), (127354, 11), (152162, 11), (174477, 13), (183742, 13),
            (213007, 13), (229125, 15), (251629, 17), (273970, 19), (282910, 20), (311061, 20)),
  }

  def test_ramp_clock_constants(self):
    self.assertEqual(self.RAMP_PERIOD_US, _c_define(HYUNDAI_H, "HYUNDAI_FCA11_LONG_RAMP_PERIOD_US"))
    self.assertEqual(self.RAMP_AHEAD_US, _c_define(HYUNDAI_H, "HYUNDAI_FCA11_LONG_RAMP_AHEAD_US"))
    self.assertEqual(self.RAMP_AHEAD_US, _c_define(HYUNDAI_H, "HYUNDAI_FCA11_LONG_TX_STALE_US") + self.RAMP_PERIOD_US)
    self.assertEqual(self.RAMP_PERIOD_US, self.PERIOD_MS * 1000)
    self.assertEqual(self.RAMP_AHEAD_US, self.RAMP_BURST * self.RAMP_PERIOD_US)

  def _climb(self, every_us, t0=1_000_000, dur_us=400_000):
    """a host that asks for +RATE_STEP more on every frame, one frame per `every_us`: [(us since the first, accepted level)]"""
    out, dec, fed = [], 0, None
    for dt in range(0, dur_us, every_us):
      t = (t0 + dt) & 0xFFFFFFFF
      self.safety.set_timer(t)
      if fed is None or dt - fed >= 20_000:
        self._feed_inputs()
        fed = dt
      want = min(self.DEC_CAP, dec + HYUNDAI_FCA11_LONG_RATE_STEP)
      if self._tx(self._brake_cmd(want)):
        dec = want
      else:
        self.assertTrue(self._tx(self._brake_cmd(dec) if dec else self._fca11()), "holding the level is always accepted")
      out.append((dt, dec))
    return out

  def test_ramp_clock_stops_a_burst(self):
    """FAIL-BEFORE: twelve frames 250 us apart went 0 -> 46 in 3 ms."""
    self._rearm()
    self._open_window()
    got = []
    for k in range(12):
      self.safety.set_timer(1_000_000 + 250 * k)
      got.append(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_RATE_STEP * (min(k, self.RAMP_BURST) + 1))))
    self.assertEqual([True] * 6 + [False] * 6, got, "six raises, then nothing more until time has passed")
    self.assertTrue(self._tx(self._brake_cmd(24)), "the level reached is kept")

  def test_ramp_clock_bounds_every_host(self):
    # however fast the frames come: never above 6 raises + one per 20 ms, the cap not before 120 ms, and then it is reached
    for every_us in (250, 1_000, 5_000, 10_000):
      with self.subTest(every_us=every_us):
        self._rearm()
        self._open_window()
        got = self._climb(every_us)
        for dt, dec in got:
          self.assertLessEqual(dec, HYUNDAI_FCA11_LONG_RATE_STEP * (self.RAMP_BURST + dt // self.RAMP_PERIOD_US), dt)
        first = next(dt for dt, dec in got if dec == self.DEC_CAP)
        self.assertGreaterEqual(first, 120_000)
        self.assertLessEqual(first, 140_000)

  def test_ramp_clock_leaves_the_real_rate_alone(self):
    # at the host's own rate the ramp is what it was: 0 -> 46 in 12 frames, 220 ms, no refusal, from a cold start or repeated
    self._rearm()
    self._open_window()
    t = 1_000_000
    for _ in range(5):
      t, last, refusals = self._stream(t + 20_000, 300)
      self.assertEqual((self.DEC_CAP, []), (last, refusals))
      t += 20_000
      self.safety.set_timer(t)
      self.assertTrue(self._tx(self._fca11()))

  def test_ramp_clock_accepts_the_worst_real_ramps(self):
    for name, frames in self.REAL_RAMPS.items():
      with self.subTest(route=name):
        self._rearm()
        self._open_window()
        self.assertTrue(self._tx_brake(frames[0][1]))
        t0 = self._now() + 20_000
        for dt, dec in frames:
          self.safety.set_timer(t0 + dt)
          self._feed_inputs()
          self.assertTrue(self._tx(self._brake_cmd(dec)), (dt, dec))

  def test_ramp_clock_accepts_jitter(self):
    # a full ramp with every frame up to 20 ms early or late against the 20 ms grid (two can land together): never refused.
    # A minimum gap between raises would refuse these
    rng = random.Random(97)
    for trial in range(200):
      self._rearm()
      self._open_window()
      dec = 0
      for t in sorted(1_100_000 + 20_000 * k + rng.randint(-20_000, 20_000) for k in range(14)):
        self.safety.set_timer(t)
        self._feed_inputs()
        dec = min(self.DEC_CAP, dec + HYUNDAI_FCA11_LONG_RATE_STEP)
        self.assertTrue(self._tx(self._brake_cmd(dec)), (trial, t, dec))

  def _deliver_ramp(self, arrivals, start=0):
    """a +RATE_STEP ramp, one frame per arrival time (us), the inputs fresh all along: the refused (index, us, level)"""
    self._rearm()
    self._open_window()
    dec, refused, fed = start, [], 1_000_000
    for i, t in enumerate(arrivals):
      while fed + 20_000 < t:                                 # the car's own traffic goes on while the host stalls
        fed += 20_000
        self.safety.set_timer(fed)
        self._feed_inputs()
      self.safety.set_timer(t)
      self._feed_inputs()
      dec = min(self.DEC_CAP, dec + HYUNDAI_FCA11_LONG_RATE_STEP)
      if not self._tx(self._brake_cmd(dec)):
        refused.append((i, t, dec))
    return refused

  def test_ramp_clock_accepts_every_stall_the_stream_survives(self):
    """The host's send thread hangs in the middle of a full ramp and its queue then arrives back to back. As long as the stream
    still counts as one (no gap over TX_STALE), no frame may be refused: the car layer would start its ramp over at 4, in the
    middle of a hard stop. Every frame of the ramp x every stall length; the frame before the stall up to one period late."""
    for late in (0, 10_000, 19_000):
      for j in range(1, 11):                                  # the frame the stall follows
        for gap in (40_000, 60_000, 80_000, 89_000, 99_000, 100_000):
          grid = [1_100_000 + 20_000 * k for k in range(14)]
          t_j = grid[j] + late
          arrivals = grid[:j] + [t_j]
          for g in grid[j + 1:]:
            arrivals.append(max(g, t_j + gap, arrivals[-1] + 150))
          self.assertEqual([], self._deliver_ramp(arrivals), (late, j, gap))

  def test_ramp_clock_accepts_any_delivery_without_a_stale_gap(self):
    # the general form: frames made on the 20 ms grid, delivered in order with random delays and no gap over 100 ms
    rng = random.Random(970)
    checked = 0
    for trial in range(400):
      arrivals = []
      free = 0                                                # until when the send thread hangs
      for k in range(16):
        made = 1_100_000 + 20_000 * k
        if made >= free and rng.random() < 0.3:
          free = made + rng.randint(0, 100_000)
        t = max(made + rng.randint(0, 3_000), free, arrivals[-1] + 100 if arrivals else 0)
        if arrivals:
          t = max(min(t, arrivals[-1] + 100_000), made)       # a longer gap makes the stream stale: not this test's subject
        arrivals.append(t)
      if any(b - a > 100_000 for a, b in zip(arrivals, arrivals[1:], strict=False)):
        continue
      checked += 1
      self.assertEqual([], self._deliver_ramp(arrivals), (trial, arrivals))
    self.assertGreater(checked, 300)

  def test_ramp_clock_release_hold_and_passive_are_free(self):
    self._rearm()
    self._open_window()
    self.assertTrue(self._tx_brake(30))
    for _ in range(50):                                       # all in the same microsecond
      for dec in (30, 29, 29):
        self.assertTrue(self._tx(self._brake_cmd(dec)))
      self.assertTrue(self._tx(self._brake_cmd(29)))
      self.safety.set_timer(self._now() + self.RAMP_PERIOD_US)  # the one raise back to 30 pays its period
      self._feed_inputs()
      self.assertTrue(self._tx(self._brake_cmd(30)))
    for _ in range(50):
      self.assertTrue(self._tx(self._fca11()))

  def test_ramp_clock_counts_reopened_episodes_too(self):
    # passive - 4 - passive - 4 ... as fast as it goes: every reopening is a raise at the ESC and pays like one
    self._rearm()
    self._open_window()
    n = 0
    for k in range(400):                                      # 100 ms at 4 kHz
      self.safety.set_timer(1_000_000 + 250 * k)
      if k % 80 == 0:
        self._feed_inputs()
      n += self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_RATE_STEP))
      self.assertTrue(self._tx(self._fca11()))
    self.assertEqual(self.RAMP_BURST + 99_750 // self.RAMP_PERIOD_US, n)

  def test_ramp_clock_refused_raises_cost_nothing(self):
    # a wedged host hammering refused raises does not push the next legal one further away
    self._rearm()
    self._open_window()
    for dec in (4, 8, 12, 16, 20, 24):
      self.assertTrue(self._tx(self._brake_cmd(dec)))
    for k in range(1, 20):
      self.safety.set_timer(1_000_000 + 1_000 * k)
      self.assertFalse(self._tx(self._brake_cmd(28)), k)
    self.safety.set_timer(1_000_000 + self.RAMP_PERIOD_US)
    self.assertTrue(self._tx(self._brake_cmd(28)))
    self.assertFalse(self._tx(self._brake_cmd(32)))

  def test_ramp_clock_across_the_timer_wrap(self):
    # the microsecond timer wraps every 71.6 min: the ramp is the same through it
    want = None
    for t0 in (1_000_000, 2**32 - 100_000, 2**32 - 1):
      with self.subTest(t0=t0):
        self._rearm()
        self.safety.set_timer(t0)
        self._open_window()
        got = self._climb(1_000, t0=t0)
        want = got if want is None else want
        self.assertEqual(want, got)

  # *** 0035: NO duration budget, NO cooldown; the onset rule bounds every (re)open ***
  # All durations below are WALL-CLOCK MILLISECONDS on the panda's microsecond timer, never frame counts: the car
  # layer sends every 20 ms (the camera period) and the panda polices per accepted frame, so a frame-count test with
  # the wrong period assumption could hide a clip. PERIOD_MS is the real host send period.
  PERIOD_MS = 20

  def _feed_inputs(self, speed_raw=None):
    """One fresh sample of every window input (brake/gas/pedal/gear/wheels) WITHOUT touching controls_allowed."""
    self._rx(self._user_brake_msg(False))
    self._rx(self._user_gas_msg(0))
    self._rx(self._interceptor_user_gas(0))
    self._rx(self._gear_msg(5))
    self._rx(self._wheel_msg(self.IN_WINDOW_RAW if speed_raw is None else speed_raw))

  def _stream(self, t0_us, dur_ms, target=HYUNDAI_FCA11_LONG_MAX_DEC, start_dec=0, feed=True, hook=None):
    """A legal-slew actuating stream: every PERIOD_MS the inputs are refreshed and one variant-B frame goes out,
    ramping +RATE_STEP from `start_dec` to `target` and then holding it. Returns (t_end_us, last_dec, refusals) where
    refusals is the list of (t_ms_since_t0, dec) of every refused frame. `hook(t_ms)` runs before each frame (fault
    injection)."""
    dec = start_dec
    refusals = []
    t = t0_us
    for i in range(dur_ms // self.PERIOD_MS + 1):
      t = t0_us + i * self.PERIOD_MS * 1000
      self.safety.set_timer(t)
      if feed:
        self._feed_inputs()
      if hook is not None:
        hook(i * self.PERIOD_MS)
      dec = min(target, dec + HYUNDAI_FCA11_LONG_RATE_STEP)
      if not self._tx(self._brake_cmd(dec)):
        refusals.append((i * self.PERIOD_MS, dec))
    return t, dec, refusals

  def _host_alive(self, t0_us, gap_ms):
    """Advance wall-clock `gap_ms` while the HOST keeps streaming benign zero-throttle frames, exactly as the real
    host does between brake episodes. Returns the new timer value. 0038: without fresh host frames the liveness
    watchdog would (correctly) refuse the next actuating frame, so a gap test that intends to measure the RATE law
    must keep the host alive."""
    t = t0_us
    for i in range(max(1, gap_ms // self.PERIOD_MS)):
      t = t0_us + i * self.PERIOD_MS * 1000
      self.safety.set_timer(t)
      self._tx(self._interceptor_gas_cmd(0))
    return t0_us + gap_ms * 1000

  def test_f1_no_truncation_30s_continuous(self):
    """F1: gates held, a legal-slew actuating stream for 30 000 ms wall clock -> ZERO refusals. RED on the 0034 tree:
    the 2.5 s budget refuses the frame after 2500 ms and the cooldown refuses everything for the next 3000 ms."""
    self._rearm()
    self._open_window()
    _, last, refusals = self._stream(1000000, 30000)
    self.assertEqual(last, HYUNDAI_FCA11_LONG_MAX_DEC)
    self.assertEqual([], refusals, f"{len(refusals)} refusals, first at {refusals[:1]} ms")

  def test_f1_no_truncation_at_every_level(self):
    """F1 (each level): a 10 000 ms hold at a constant mid level is never cut (a cut would show at ~2500 ms)."""
    for level in (4, 12, 20):
      with self.subTest(level=level):
        self._rearm()
        self._open_window()
        _, _, refusals = self._stream(1000000, 10000, target=level)
        self.assertEqual([], refusals)

  def test_f2_reactuation_right_after_close_is_accepted(self):
    """F2: close an episode, then re-actuate on the very next camera period -> accepted (no cooldown). RED on 0034."""
    self._rearm()
    self._open_window()
    t, _, refusals = self._stream(1000000, 1000)
    self.assertEqual([], refusals)
    t += self.PERIOD_MS * 1000
    self.safety.set_timer(t)
    self.assertTrue(self._tx(self._fca11()))                       # passive close
    t += self.PERIOD_MS * 1000
    self.safety.set_timer(t)
    self._feed_inputs()
    self.assertTrue(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_RATE_STEP)), "re-actuation 20 ms after close")

  def test_f2_back_to_back_episodes_both_fully_actuate(self):
    """F2: back-to-back episodes separated by gaps well under the old 3 s cooldown, each held LONGER than the old
    2.5 s budget, all fully actuate (zero refusals across the whole profile). RED on 0034. 0038: the gaps are spent
    with the HOST still streaming (the real host does), so the liveness watchdog is not the thing under test here."""
    self._rearm()
    self._open_window()
    t = 1000000
    for gap_ms in (20, 500, 1500, 2980):
      t, _, refusals = self._stream(t, 4000)
      self.assertEqual([], refusals, f"episode before gap {gap_ms} ms refused at {refusals[:1]}")
      t += self.PERIOD_MS * 1000
      self.safety.set_timer(t)
      self.assertTrue(self._tx(self._fca11()))                     # passive close
      t = self._host_alive(t, gap_ms)
    _, _, refusals = self._stream(t, 4000)
    self.assertEqual([], refusals)

  # 0064 (test drift since 0023 raised HYUNDAI_FCA11_LONG_MAX_DEC 30 -> 46; failed identically on B6): F3-F6 assert
  # the cap by name. 30 stays where it is only a level (a release from the cap, or any level a gate must refuse).
  def test_f3_churn_reopen_after_passive_restarts_the_onset(self):
    """F3 (the companion rule): actuate at 30 -> accepted passive -> a reopen requesting 30 is REFUSED, and so is
    anything above RATE_STEP; a reopen at RATE_STEP (4) is accepted, then the legal +4/20 ms slew climbs back to 30.
    The onset cap is RATE_STEP = 4 LSB, i.e. the panda's EXISTING reference reset (an accepted passive frame stores
    dec_last = 0), which is <= the ruling's 8 LSB first-frame cap. RED on 0034: the reopen at 4 is refused by the
    cooldown."""
    self._rearm()
    self._open_window()
    t, last, refusals = self._stream(1000000, 500)
    self.assertEqual((HYUNDAI_FCA11_LONG_MAX_DEC, []), (last, refusals))
    t += self.PERIOD_MS * 1000
    self.safety.set_timer(t)
    self.assertTrue(self._tx(self._fca11()))                       # accepted passive
    t += self.PERIOD_MS * 1000
    self.safety.set_timer(t)
    self._feed_inputs()
    for dec in (30, 8, HYUNDAI_FCA11_LONG_RATE_STEP + 1):
      self.assertFalse(self._tx(self._brake_cmd(dec)), f"reopen at {dec} after a passive frame must be refused")
    self.assertTrue(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_RATE_STEP)))
    _, last, refusals = self._stream(t + self.PERIOD_MS * 1000, 200, start_dec=HYUNDAI_FCA11_LONG_RATE_STEP)
    self.assertEqual((HYUNDAI_FCA11_LONG_MAX_DEC, []), (last, refusals))

  def test_f3_churn_alternating_passive_never_exceeds_onset(self):
    """F3: alternating passive / actuating frames can never climb: each reopen is capped at RATE_STEP again."""
    self._rearm()
    self._open_window()
    t = 1000000
    for _ in range(20):
      t += self.PERIOD_MS * 1000
      self.safety.set_timer(t)
      self._feed_inputs()
      self.assertFalse(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_RATE_STEP + 1)))
      self.assertTrue(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_RATE_STEP)))
      self.assertTrue(self._tx(self._fca11()))

  def test_f3_stale_stream_restarts_the_onset(self):
    """F3 (stale variant, 0035): brake at 30, then the host goes SILENT past TX_STALE. hyundai_fwd_hook has handed
    FCA11 back to the camera (the ESC sees the camera's idle frame = 0), so a reopen at 30 would be a 0 -> 30 step at
    the ESC: it is REFUSED and the reopen restarts at RATE_STEP. At exactly TX_STALE the stream is still ours (the
    fwd hook still blocks the camera), so the reference is kept and holding 30 is accepted."""
    for gap_us, held_ok in ((HYUNDAI_FCA11_LONG_TX_STALE_US, True), (HYUNDAI_FCA11_LONG_TX_STALE_US + 1, False),
                            (2000000, False)):
      with self.subTest(gap_us=gap_us):
        self._rearm()
        self._open_window()
        t, last, refusals = self._stream(1000000, 500)
        self.assertEqual((HYUNDAI_FCA11_LONG_MAX_DEC, []), (last, refusals))
        self.safety.set_timer(t + gap_us)
        self._feed_inputs()
        self.assertEqual(not held_ok, self.safety.safety_fwd_hook(2, 0x38D) == 0)   # camera forwarded iff stale
        self.assertEqual(held_ok, self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_MAX_DEC)))
        if not held_ok:
          self.assertFalse(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_RATE_STEP + 1)))
          self.assertTrue(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_RATE_STEP)))

  def test_f4_overrides_still_fire_10s_into_a_continuous_episode(self):
    """F4: at t = 10 000 ms into a continuous, accepted stream every independent gate still refuses on the SAME
    frame: brake press, cruise-cancel, heartbeat loss, stale inputs, gear != D, gas press. None of them is keyed to
    episode state (the old budget was the only thing that 'did something' at 2.5 s). 0040: the wheel-speed floor is
    GONE, so a low wheel speed is NO LONGER one of these gates (see test_floor_and_no_ceiling)."""
    faults = {
      "brake_press": lambda: self._rx(self._user_brake_msg(True)),
      "cruise_cancel": lambda: self._rx(self._button_msg(Buttons.CANCEL)),
      "heartbeat_loss": lambda: self.safety.safety_heartbeat(False),
      "controls_lost": lambda: self.safety.set_controls_allowed(False),
      "gear_n": lambda: self._rx(self._gear_msg(6)),
      "gear_r": lambda: self._rx(self._gear_msg(7)),
      "gas_press": lambda: self._rx(self._interceptor_user_gas(0x1000)),
    }
    for name, fault in faults.items():
      with self.subTest(fault=name):
        self._rearm()
        self._open_window()
        t, last, refusals = self._stream(1000000, 10000)
        self.assertEqual((HYUNDAI_FCA11_LONG_MAX_DEC, []), (last, refusals), "the stream must be live and accepted at 10 s")
        t += self.PERIOD_MS * 1000
        self.safety.set_timer(t)
        self._feed_inputs()
        fault()
        self.assertFalse(self._tx(self._brake_cmd(30)), f"{name} must refuse at 10 s")
        self.assertFalse(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_RATE_STEP)), f"{name}: any level refused")
    # stale inputs at 10 s: each input individually stops arriving for > 100 ms
    feeds = self._window_feeds()
    for stale in feeds:
      with self.subTest(stale=stale):
        self._rearm()
        self._open_window()
        t, last, refusals = self._stream(1000000, 10000)
        self.assertEqual((HYUNDAI_FCA11_LONG_MAX_DEC, []), (last, refusals))
        for k in range(1, 7):                                   # 6 more host frames (120 ms) with `stale` withheld
          self.safety.set_timer(t + k * self.PERIOD_MS * 1000)
          for name, f in feeds.items():
            if name != stale:
              f()
          ok = self._tx(self._brake_cmd(30))
          if k * self.PERIOD_MS > 100:
            self.assertFalse(ok, f"stale {stale} at +{k * self.PERIOD_MS} ms must refuse")
          else:
            self.assertTrue(ok, f"{stale} still fresh at +{k * self.PERIOD_MS} ms")

  def test_f4_stop_termination_at_the_speed_floor(self):
    """0040: THE FLIP. RENAMED from "termination at the speed floor" - a long episode decelerating THROUGH the old
    9 km/h boundary and all the way to a full stop is now ACCEPTED at EVERY frame (raw 289, 288, ... 0), and it stays
    accepted at a standstill. FALSIFIABLE CONTRAST: on the 39-patch tree the first frame whose slowest wheel is <= 288
    is REFUSED, and everything below it too (that was the floor)."""
    self._rearm()
    self._open_window()
    t, _, refusals = self._stream(1000000, 15000)
    self.assertEqual([], refusals)
    speed = 9 * self.RAW_PER_KPH + 10
    n_ok = 0
    while speed >= 0:
      t += self.PERIOD_MS * 1000
      self.safety.set_timer(t)
      self._feed_inputs(speed_raw=speed)
      ok = self._tx(self._brake_cmd(30))
      self.assertTrue(ok, f"speed raw {speed} must be ACCEPTED (no floor)")
      n_ok += 1
      speed -= 1
    self.assertGreater(n_ok, 9 * self.RAW_PER_KPH)   # we did drive the whole range down to zero
    # and at a full stop it is STILL accepted (no self-imposed stop termination), however long we hold
    for _ in range(200):
      t += self.PERIOD_MS * 1000
      self.safety.set_timer(t)
      self._feed_inputs(speed_raw=0)
      self.assertTrue(self._tx(self._brake_cmd(30)), "a standstill hold must stay accepted")

  def test_f5_regression_cap_slew_release_passive(self):
    """F5: 31 refused; +4 per frame enforced (+5 refused); immediate release accepted; passive frames are always
    accepted (mid-episode, after a refusal, while disengaged, at any time)."""
    self._rearm()
    self._open_window()
    t, last, _ = self._stream(1000000, 300)
    self.assertEqual(HYUNDAI_FCA11_LONG_MAX_DEC, last)
    self.assertFalse(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_MAX_DEC + 1)))
    self.assertTrue(self._tx(self._brake_cmd(2)))                 # immediate release
    self.assertFalse(self._tx(self._brake_cmd(2 + HYUNDAI_FCA11_LONG_RATE_STEP + 1)))
    self.assertTrue(self._tx(self._brake_cmd(2 + HYUNDAI_FCA11_LONG_RATE_STEP)))
    self.assertTrue(self._tx(self._fca11()))                       # passive mid-stream
    self.assertFalse(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_MAX_DEC + 1)))
    self.assertTrue(self._tx(self._fca11()))                       # passive after a refusal
    self._engage(False, False)
    self.assertTrue(self._tx(self._fca11()))                       # passive while disengaged
    self.safety.set_timer(t + 60000000)
    self.assertTrue(self._tx(self._fca11()))                       # passive 60 s later, inputs stale

  def test_f6_camera_owns_mid_episode_with_a_wedged_host(self):
    """F6 (starvation gate): a host that looks WEDGED (keeps streaming 30 LSB every 20 ms, heartbeat fine, controls
    allowed, inputs fresh) is cut the moment the stock camera requests FCA11 mid-episode (10 s in): every host frame
    (actuating AND passive) is refused, and the camera's own 0x38D is forwarded to the ESC from that frame on."""
    # 0053: braking-class fields only; Warn / Prefill alone no longer hand back (pinned in TestHyundaiFca11CamHandback)
    for field, val in (("CR_VSM_DecCmd", 0.10), ("FCA_CmdAct", 1), ("CF_VSM_DecCmdAct", 1), ("FCA_StopReq", 1),
                       ("CF_VSM_HBACmd", 1), ("CF_VSM_BeltCmd", 1)):
      with self.subTest(field=field):
        self._rearm()
        self._open_window()
        self._rx(self._cam_fca11())
        t, last, refusals = self._stream(1000000, 10000)
        self.assertEqual((HYUNDAI_FCA11_LONG_MAX_DEC, []), (last, refusals))
        self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x38D))   # our stream owns the ESC
        self._rx(self._cam_fca11(**{field: val}))                    # the camera's own request
        self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x38D))
        for k in range(1, 251):                                      # 5 s more of the wedged host
          self.safety.set_timer(t + k * self.PERIOD_MS * 1000)
          self._feed_inputs()
          self._rx(self._cam_fca11(**{field: val}))                  # 0053: the camera KEEPS braking (non-latching)
          self.assertFalse(self._tx(self._brake_cmd(30)))
          self.assertFalse(self._tx(self._fca11()))
          self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x38D))

  def test_f0_no_budget_or_cooldown_in_the_header(self):
    """F0: the budget/cooldown mechanism is gone from the safety header, not merely raised."""
    with open(HYUNDAI_H) as f:
      src = f.read()
    for name in ("HYUNDAI_FCA11_LONG_MAX_ACT_US", "HYUNDAI_FCA11_LONG_COOLDOWN_US", "hyundai_fca11_long_act_active",
                 "hyundai_fca11_long_ts_act"):
      self.assertNotIn(name, src)

  # *** latched cut ***

  def _assert_cut_latched(self):
    # after a cut, actuation is refused until re-arm; the passive 0x38D verdict depends on the cut type (a driver
    # brake drops controls_allowed -> everything refused; a pedal fault does not), so only the brake is asserted here.
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self._open_window()
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self._rearm()
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))

  def test_cut_on_driver_brake(self):
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))
    self._rx(self._user_brake_msg(True))
    self._assert_cut_latched()

  def test_cut_on_driver_gas_does_not_latch(self):
    """0038 (owner requirement): a gas press SUPPRESSES braking per-frame but must NOT latch. Braking is refused
    while the pedal is down, refused for GAS_HOLDOFF_US after it releases (a plain elapsed-time hold-off, not a
    latch), and ACCEPTED again after the hold-off - with NO disengage / re-engage. Contrast the old rule (asserted
    below): today a single gas tap killed braking for the rest of the engagement. FALSIFIABLE: the final
    assertTrue (re-arm without a resume edge) fails on the pre-0038 tree."""
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))
    # above HYUNDAI_GAS_INTERCEPTOR_THRESHOLD: the pedal sensor sets gas_pressed -> the live window refuses
    self._rx(self._interceptor_user_gas(0x1000))
    self.assertFalse(self._tx(self._brake_cmd(1)))
    # release the gas: still refused inside the hold-off (brake/gas fight suppression)
    self._rx(self._interceptor_user_gas(0))
    self._feed_inputs()
    self.assertFalse(self._tx(self._brake_cmd(1)))
    # past the hold-off, with NO new resume edge and the same engagement: braking is served again
    self.safety.set_timer(1000000 + HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US)
    self._feed_inputs()
    self.assertTrue(self._tx(self._brake_cmd(1)), "gas must not lock out future braking (no resume edge)")

  def test_gas_press_never_sets_the_driver_latch(self):
    """0038: gas is removed from the driver-input latch entirely. A gas press must not set the latch that survives
    on brake / gear-out, so once the live window is clean (post hold-off) actuation is served with no re-arm."""
    self._open_window()
    self._rx(self._interceptor_user_gas(0x1000))
    self._rx(self._interceptor_user_gas(0))
    self._feed_inputs()
    self.safety.set_timer(1000000 + HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US)
    self._feed_inputs()
    self.assertTrue(self._tx(self._brake_cmd(1)))

  # *** 0038: the owner's exact scenario - gas escape must not lock out the NEXT braking event ***

  def test_owner_scenario_gas_escape_then_a_new_brake_event_is_served(self):
    """ENGAGE -> brake -> driver presses gas (override) -> release -> keep driving -> a NEW brake request seconds
    later, with NO disengage/re-engage, must be APPLIED. This is the exact bug the owner reported (gas to escape an
    over-brake, then the next stop is unbraked). FALSIFIABLE: on the pre-0038 tree the final assertTrue fails (the
    gas latch never clears without a resume edge)."""
    self._rearm()
    self._open_window()
    # (1) an episode is running and accepted
    self.assertTrue(self._tx_brake(self.DEC_CAP))
    # (2) the driver escapes with the gas: braking is refused while the pedal is down
    self._rx(self._interceptor_user_gas(0x1000))
    self.assertFalse(self._tx(self._brake_cmd(1)))
    # (3) the driver lifts off and CRUISES for several seconds (the host keeps streaming); the hold-off expires
    self._rx(self._interceptor_user_gas(0))
    t = self._now()
    for _ in range(50):                       # 1 s of benign host traffic, gas released
      t += self.PERIOD_MS * 1000
      self.safety.set_timer(t)
      self._feed_inputs()
      self._tx(self._interceptor_gas_cmd(0))
    # (4) a NEW, distinct brake request arrives (approaching a slowing car) - NO re-engage happened
    t += self.PERIOD_MS * 1000
    self.safety.set_timer(t)
    self._feed_inputs()
    self.assertTrue(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_RATE_STEP)),
                    "a new brake event after a gas escape must be served (no lockout)")

  def test_first_frame_after_the_holdoff_restarts_at_the_onset_floor(self):
    """0038 (criterion c): the first ACCEPTED frame after the hold-off restarts at the onset floor (RATE_STEP from 0,
    the stream having gone stale past TX_STALE during the suppression), so there is no jump back to the pre-gas
    level. A reopen at RATE_STEP+1 is refused; at RATE_STEP it is accepted and then ramps."""
    self._rearm()
    self._open_window()
    self.assertTrue(self._tx_brake(HYUNDAI_FCA11_LONG_MAX_DEC))     # running at the cap
    self._rx(self._interceptor_user_gas(0x1000))                    # gas: episode suppressed
    self.assertFalse(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_MAX_DEC)))
    self._rx(self._interceptor_user_gas(0))
    self.safety.set_timer(self._now() + HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US)
    self._feed_inputs()
    # no jump: the pre-gas level is refused, the onset step is accepted
    self.assertFalse(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_MAX_DEC)))
    self.assertFalse(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_RATE_STEP + 1)))
    self.assertTrue(self._tx(self._brake_cmd(HYUNDAI_FCA11_LONG_RATE_STEP)))

  # *** 0038: host-liveness (heartbeat) watchdog ***

  def test_host_liveness_watchdog_stale_refuses_then_fresh_resumes(self):
    """0038 (criterion e): if the host stops streaming for > HOST_HB_TIMEOUT_US, its next actuating frame is refused
    (the controls loop was gone); the following frame - a few ms later - is fresh again and accepted, so the clause
    cannot wedge. The passive release frame is never gated by the watchdog."""
    self._rearm()
    self._open_window()
    # seed the host clock with a benign frame at t0
    self.assertTrue(self._tx(self._interceptor_gas_cmd(0)))
    # the host went silent for 600 ms, then a fresh window + an actuating frame
    self.safety.set_timer(1000000 + HYUNDAI_FCA11_LONG_HOST_HB_TIMEOUT_US + 100000)
    self._feed_inputs()
    self.assertFalse(self._tx(self._brake_cmd(1)), "stale host: actuation refused")
    # the passive close frame is NOT gated by the watchdog (the release path)
    self.assertTrue(self._tx(self._fca11()))
    # a few ms later the host is fresh again -> accepted
    self.safety.set_timer(1000000 + HYUNDAI_FCA11_LONG_HOST_HB_TIMEOUT_US + 100000 + self.PERIOD_MS * 1000)
    self._feed_inputs()
    self.assertTrue(self._tx(self._brake_cmd(1)), "fresh host: actuation resumes")

  def test_host_liveness_watchdog_never_refuses_the_first_frame_of_an_arm(self):
    """0038: with no host frame yet this arm (host_hb_ts unset) the watchdog reads as fresh, so the very first brake
    of an engagement is never refused by it - however long the arm has been idle."""
    self._rearm()
    self.safety.set_timer(1000000)
    self._open_window()
    self.safety.set_timer(1000000 + 10 * HYUNDAI_FCA11_LONG_HOST_HB_TIMEOUT_US)   # long after the arm
    self._feed_inputs()
    self.assertTrue(self._tx(self._brake_cmd(1)))

  # *** 0038: throttle exclusivity ***

  def test_throttle_stripped_while_the_host_commands_brake(self):
    """0038 (criterion f): while an actuating brake frame is on the wire, a NON-ZERO GAS_COMMAND is refused (a
    wedged host can never brake AND throttle); the ZERO/clear frame is always accepted, and after the brake window
    the throttle passes again. This can only ever remove throttle - braking authority is untouched."""
    self._rearm()
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))                     # actuating brake frame accepted
    self.assertFalse(self._tx(self._interceptor_gas_cmd(GAS_ON)), "no throttle alongside a brake command")
    self.assertTrue(self._tx(self._interceptor_gas_cmd(0)))          # the clear frame always passes
    # after the brake window elapses with no brake frame, throttle passes again
    self.safety.set_timer(1000000 + HYUNDAI_FCA11_LONG_BRAKE_THROTTLE_EXCL_US + 1)
    self.assertTrue(self._tx(self._interceptor_gas_cmd(GAS_ON)))

  # *** 0084: no throttle while a latch holds the brakes off ***

  def _after_a_clean_grant(self):
    """The inherited pedal tests set controls_allowed by hand, without a frame: no grant the panda has seen, so its driver
    cut is still up (it starts set). One clean grant first; then their own controls_allowed sweep is what is tested."""
    self._open_window()
    self._engage(False, False)

  def test_gas_interceptor_safety_check(self):
    self._after_a_clean_grant()
    super().test_gas_interceptor_safety_check()

  def test_gas_ceiling_matches_openpilot_cap(self):
    self._after_a_clean_grant()
    super().test_gas_ceiling_matches_openpilot_cap()

  def test_gas_interceptor_low_byte_only(self):
    self._after_a_clean_grant()
    super().test_gas_interceptor_low_byte_only()

  def test_other_dialect_command_blocked(self):
    self._after_a_clean_grant()
    super().test_other_dialect_command_blocked()

  def _assert_throttle(self, allowed, msg):
    self.assertEqual(allowed, self._tx(self._interceptor_gas_cmd(GAS_ON)), msg)
    self.assertTrue(self._tx(self._interceptor_gas_cmd(0)), f"{msg}: the zero / clear frame always passes")

  def test_no_throttle_while_the_lever_is_or_was_out_of_d(self):
    for gear in (0, 4, 6, 7, 8, 12):
      with self.subTest(gear=gear):
        self._rearm()
        self._open_window()
        self._assert_throttle(True, "control: D")
        self._rx(self._gear_msg(gear))
        self._assert_throttle(False, "out of D")
        for _ in range(5):
          self._feed_inputs()
        self._assert_throttle(False, "back in D, same engagement: the brakes are still cut")
        self.assertFalse(self._tx(self._brake_cmd(1)))
        self.safety.set_timer(1000000 + 2 * HYUNDAI_FCA11_LONG_BRAKE_THROTTLE_EXCL_US)   # that try armed the 0038 window
        self._engage(False, False)
        self._feed_inputs()
        self._engage(True, True)
        self._rx(self._gear_msg(5))
        self._assert_throttle(True, "the first frame after the next grant")
        self.assertTrue(self._tx(self._brake_cmd(1)))

  def test_no_throttle_after_a_pedal_fault_until_the_next_init(self):
    self._rearm()
    self._open_window()
    self._rx(self._interceptor_user_gas(0, state=3))
    self._engage(False, False)
    self._feed_inputs()
    self._open_window()
    self._assert_throttle(False, "a new grant does not clear the pedal-fault cut")
    self._rearm()
    self._open_window()
    self._assert_throttle(True, "a new init does")

  def test_the_first_grant_of_an_arm_has_its_throttle_at_once(self):
    self.safety.set_current_safety_param_sp(self._pedal_sp())
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0)
    self._feed_inputs()
    self._engage(True, True)
    self._assert_throttle(False, "no frame since the grant yet")
    self._rx(self._user_gas_msg(0))                                  # any clean frame
    self._assert_throttle(True, "one clean frame later")

  def test_throttle_not_stripped_by_a_passive_frame(self):
    """0038: only an ACTUATING mirror frame (non-zero brake fields) arms the throttle strip; a passive close frame
    must not, so ordinary throttle passes whenever openpilot is not braking."""
    self._rearm()
    self._open_window()
    self.assertTrue(self._tx(self._fca11()))                         # passive frame
    self.assertTrue(self._tx(self._interceptor_gas_cmd(GAS_ON)), "throttle passes without an actuating brake")

  def test_cut_on_gear_not_d(self):
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))
    self._rx(self._gear_msg(4))
    self._assert_cut_latched()

  def test_cut_on_pedal_fault(self):
    # STATE 1 BAD_CHECKSUM / 3 SCE / 6 INVALID latch; 4 STARTUP / 5 TIMEOUT (boot states) do not
    for fault in (1, 3, 6):
      with self.subTest(fault=fault):
        self._rearm()
        self._open_window()
        self.assertTrue(self._tx(self._brake_cmd(1)))
        self._rx(self._interceptor_user_gas(0, state=fault))
        self._assert_cut_latched()
    for boot in (4, 5):
      with self.subTest(boot=boot):
        self._rearm()
        self._open_window()
        self._rx(self._interceptor_user_gas(0, state=boot))
        # boot states do not latch and do not block the window by themselves
        self.assertTrue(self._tx(self._brake_cmd(1)))

  # *** G9 (R7-B): the driver-input cut re-arms on the openpilot RESUME edge ***

  def _disengage_frame(self):
    """Make the ca=false state OBSERVABLE at the frame level: engage=False, then feed one frame. `_engage()`
    writes controls_allowed directly, but hyundai_fca11_long_rx only samples it on an RX frame, so the
    controls_rising tracker needs a frame to have seen ca=false before the next ca=true frame is a rising edge."""
    self._engage(False, False)
    self._rx(self._user_brake_msg(False))

  def _feed_clean_window_inputs(self):
    """Feed the window inputs and freshness WITHOUT touching controls_allowed (no engage); used to set up a
    window while still disengaged so the next `_engage(True, True)` + a single frame is the resume edge."""
    self._rx(self._user_brake_msg(False))
    self._rx(self._user_gas_msg(0))
    self._rx(self._interceptor_user_gas(0))
    self._rx(self._gear_msg(5))
    self._rx(self._wheel_msg(self.IN_WINDOW_RAW))

  def test_driver_cut_before_engage_clears_on_resume(self):
    """T1 (R7-B regression): a driver-input cut latched while openpilot is NOT engaged (gear P / a brake tap
    before the first engage — the route-149 Park->D shuttle) must clear on the next controls_allowed
    rising edge, i.e. the first real engagement / resume. Fails on the shipped rule (the cut never clears until
    hyundai_init)."""
    self._rearm()
    self._disengage_frame()                 # observable ca=false frame
    self._rx(self._gear_msg(0))             # Park while disengaged: driver-input cut latches
    self.assertFalse(self._tx(self._brake_cmd(1)))    # blocked now
    self._feed_clean_window_inputs()        # live inputs clean, but no rising edge yet -> still latched
    self.assertFalse(self._tx(self._brake_cmd(1)))    # still blocked
    self._engage(True, True)                # resume; the NEXT frame carries the rising edge
    self._rx(self._wheel_msg(self.IN_WINDOW_RAW))
    self.assertTrue(self._tx(self._brake_cmd(1)))     # G9: re-armed

  def test_gas_release_within_the_engagement_does_not_lock_out(self):
    """0038: a gas press while ENGAGED no longer latches anything. After the pedal releases and the short hold-off
    elapses (still the same engagement, controls_allowed never dropping), braking is served again - the exact
    scenario the owner described (gas to escape an over-brake, then the NEXT stop must still brake). FALSIFIABLE:
    on the pre-0038 tree the final assertTrue fails (the latch never clears without a resume edge)."""
    self._rearm()
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))
    self._rx(self._interceptor_user_gas(0x1000))      # driver gas while ENGAGED (ca stays true)
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self._rx(self._interceptor_user_gas(0))           # release the gas, same engagement, no re-engage
    self._feed_clean_window_inputs()
    self.assertFalse(self._tx(self._brake_cmd(1)))    # still inside the hold-off
    self.safety.set_timer(1000000 + HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US)
    self._feed_clean_window_inputs()
    self.assertTrue(self._tx(self._brake_cmd(1)))     # 0038: served again, no auto-resume needed

  def test_pedal_fault_survives_resume(self):
    """T3: the pedal-FAULT cut is deliberately hard-latched for the whole arm (the pedal sensor is
    untrustworthy under a fault, so a resume must not paper over it). It must survive a resume edge."""
    self._rearm()
    self._disengage_frame()
    self._rx(self._interceptor_user_gas(0, state=3))  # SCE fault -> hyundai_fca11_long_cut (not the driver latch)
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self._feed_clean_window_inputs()
    self._engage(True, True)
    self._rx(self._wheel_msg(self.IN_WINDOW_RAW))
    self.assertFalse(self._tx(self._brake_cmd(1)))    # still latched

  def test_camera_owns_survives_resume(self):
    """T4 -> 0053: a camera BRAKE keeps the hand-back across a resume edge (an openpilot pause/resume does not re-arm
    it) - only quiet CAMERA frames release it."""
    self._rearm()
    self._disengage_frame()
    self._rx(self._cam_fca11(CR_VSM_DecCmd=0.10))     # camera brake -> hand-back
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self._feed_clean_window_inputs()
    self._engage(True, True)
    self._rx(self._wheel_msg(self.IN_WINDOW_RAW))
    self.assertFalse(self._tx(self._brake_cmd(1)))    # a resume edge does not release it

  # *** 0045 (PROPOSAL, OWNER DECISION): the two pedal-fault guards ***
  # Route 1a0 (2026-11-09) proved the deployed rule's STARTUP RACE: ONE STATE=3 (SCE) frame 12-19 ms after hyundai_init
  # was the first 0x701 frame after the mode switch, so it latched hyundai_fca11_long_cut for the whole ignition
  # (187/187 actuating frames refused at 666.33-670.07 s; FCA11 braking off 20.7 min). Each guard is one safetyParam bit
  # (4096 = grace, 8192 = N consecutive); with BOTH CLEAR every rule above keeps its deployed meaning, which the first
  # test below re-asserts. The car layer mirrors both (fca11_long.Fca11LongBrake.pedal_guard).

  def _sp_with(self, *bits) -> int:
    sp = self._pedal_sp()
    for b in bits:
      sp |= b
    return sp

  def _rearm_guarded(self, *bits):
    # the grace window is anchored to hyundai_init's OWN timer stamp, and _rearm sets the timer AFTER set_safety_hooks -
    # so stamp the arm clock FIRST, then re-arm (the guard tests are the only ones that read the init time).
    self.safety.set_timer(1000000)
    self._rearm(self._sp_with(*bits))

  def _tx_refused(self) -> bool:
    return not self._tx(self._brake_cmd(1))

  def _fault_at(self, dt_us: int, state: int = 3, refresh: bool = False):
    """One pedal fault frame dt_us after the arm's hyundai_init. The frame's OWN stamp is what the grace guard reads.
    refresh=True re-feeds the OTHER window inputs at the same instant (they go stale after ~100 ms, and a stale window
    refuses an actuating frame for a reason that has nothing to do with the cut - the 0x701 itself is NOT re-fed clean,
    which would reset the consecutive run)."""
    self.safety.set_timer(1000000 + dt_us)
    if refresh:
      self.assertTrue(self._rx(self._user_brake_msg(False)))
      self.assertTrue(self._rx(self._user_gas_msg(0)))
      self.assertTrue(self._rx(self._gear_msg(5)))
      self.assertTrue(self._rx(self._wheel_msg(self.IN_WINDOW_RAW)))
    self.assertTrue(self._rx(self._interceptor_user_gas(0, state=state)))

  def test_guard_off_is_the_deployed_rule(self):
    # both bits clear (the shipped default): a SINGLE fault frame latches, whatever its timing after the arm
    self._rearm()
    self._open_window()
    self._fault_at(12000)
    self.assertTrue(self._tx_refused())

  def test_guard_grace_suppresses_the_startup_frame(self):
    # the 1a0 timeline exactly: ONE SCE frame 19 ms after hyundai_init must NOT latch under the grace window ...
    self._rearm_guarded(HyundaiSafetyFlagsSP.PEDAL_FAULT_GRACE)
    self._open_window()
    self._fault_at(19000)
    self.assertTrue(self._tx(self._brake_cmd(1)), "the 1a0 startup frame must not latch under the grace guard")
    # ... and a fault observed OUTSIDE the window still latches (fresh window, so the refusal IS the cut)
    self._fault_at(HYUNDAI_FCA11_PEDAL_FAULT_GRACE_US + 100000, refresh=True)
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self.assertTrue(self._tx(self._fca11()))                     # the passive carrier stream still flows
    self._fault_at(HYUNDAI_FCA11_PEDAL_FAULT_GRACE_US + 200000, refresh=True)
    self.assertFalse(self._tx(self._brake_cmd(1)), "still cut until the next init")

  def test_guard_grace_still_fails_closed_on_a_stuck_pedal(self):
    # a pedal STUCK in SCE keeps sending frames: the latch fires on the first observation outside the window
    self._rearm_guarded(HyundaiSafetyFlagsSP.PEDAL_FAULT_GRACE)
    self._open_window()
    for dt in (10000, 20000, 30000):
      self._fault_at(dt)
      self.assertTrue(self._tx(self._brake_cmd(1)), dt)   # every observation is still inside the window
    self._fault_at(HYUNDAI_FCA11_PEDAL_FAULT_GRACE_US + 10000, refresh=True)
    self.assertFalse(self._tx(self._brake_cmd(1)), "a persisting fault must latch once past the window")

  def test_guard_frames_requires_n_consecutive_faults(self):
    self._rearm(self._sp_with(HyundaiSafetyFlagsSP.PEDAL_FAULT_FRAMES))
    self._open_window()
    for i in range(HYUNDAI_FCA11_PEDAL_FAULT_FRAMES - 1):
      self._fault_at(20000 + 10000 * i)
      self.assertTrue(self._tx(self._brake_cmd(1)), i)    # fewer than N consecutive frames: not a wall yet
    self._fault_at(20000 + 10000 * (HYUNDAI_FCA11_PEDAL_FAULT_FRAMES - 1))
    self.assertTrue(self._tx_refused(), "the Nth consecutive fault frame must latch")

  def test_guard_frames_resets_on_an_accepted_frame(self):
    self._rearm(self._sp_with(HyundaiSafetyFlagsSP.PEDAL_FAULT_FRAMES))
    self._open_window()
    self._fault_at(20000)
    self._fault_at(30000)
    self.assertTrue(self._rx(self._interceptor_user_gas(0, state=0)))   # accepted state -> the run resets
    self._fault_at(40000)
    self._fault_at(50000)
    self.assertTrue(self._tx(self._brake_cmd(1)), "two faults either side of a clean frame are not N consecutive")
    self._fault_at(60000)
    self.assertTrue(self._tx_refused())

  def test_guards_compose(self):
    # both bits: a frame inside the grace AND short of the run must not latch; past the grace with N consecutive must
    self._rearm_guarded(HyundaiSafetyFlagsSP.PEDAL_FAULT_GRACE, HyundaiSafetyFlagsSP.PEDAL_FAULT_FRAMES)
    self._open_window()
    self._fault_at(19000)
    self.assertTrue(self._tx(self._brake_cmd(1)), "inside grace: suppressed even though the run is short")
    base = HYUNDAI_FCA11_PEDAL_FAULT_GRACE_US
    self._fault_at(base + 10000, refresh=True)                    # past grace, run = 2 < N
    self.assertTrue(self._tx(self._brake_cmd(1)), "past grace, but still fewer than N consecutive")
    self._fault_at(base + 20000, refresh=True)                    # run = 3 = N
    self.assertFalse(self._tx(self._brake_cmd(1)), "past the grace with N consecutive frames must latch")

  def test_driver_input_on_the_grant_frame_still_cuts_then_rearms_on_release(self):
    """T5 (G9b, drive-14): the SET runs BEFORE the clear, so a driver input ON the grant frame re-latches (driver
    wins that frame). The frame AFTER the input is released is CLEAN and — because the resume edge already armed
    the re-arm — it is ACCEPTED: an input merely HELD at the grant must not bar FCA11 for the whole engagement
    (the drive-14 bug: 117 refused frames). On the shipped rule AND on plain G9 the frame after the release stays
    refused, so this is the falsifiable contrast for the clear-on-first-clean-frame behaviour.
    """
    self._rearm()
    self._disengage_frame()
    self._rx(self._user_brake_msg(True))               # brake held while disengaged -> driver cut
    self._engage(True, True)                          # grant
    self._rx(self._user_brake_msg(True))              # grant frame CARRYING the brake: driver wins THIS frame
    self.assertFalse(self._tx(self._brake_cmd(1)))    # refused while the brake is actually held
    self._feed_clean_window_inputs()                  # release it, no new edge
    self.assertTrue(self._tx(self._brake_cmd(1)))     # G9b: first CLEAN frame after the grant -> re-armed

  def test_gas_held_at_grant_does_not_lock_out_braking(self):
    """0038: engaging with the foot still on the gas no longer latches anything. The gas press refuses per-frame
    while it is held, and once it releases (plus the short hold-off) braking is served - NOT barred for the whole
    engagement (the drive-14 bug: 117 refused frames under the old gas latch)."""
    self._rearm()
    self._disengage_frame()
    self._rx(self._interceptor_user_gas(0x1000))      # driver gas over threshold while disengaged
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self._engage(True, True)                          # grant with the foot STILL on the gas
    self._rx(self._interceptor_user_gas(0x1000))      # grant frame CARRYING the held gas -> refused this frame
    self.assertFalse(self._tx(self._brake_cmd(1)))     # refused while the gas is actually held
    # the gas falls below threshold (still inside the same engagement, no new rising edge) and the window is clean
    self._feed_clean_window_inputs()
    self.assertFalse(self._tx(self._brake_cmd(1)))     # inside the hold-off
    self.safety.set_timer(1000000 + HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US)
    self._feed_clean_window_inputs()
    self.assertTrue(self._tx(self._brake_cmd(1)))      # 0038: first frame past the hold-off -> accepted

  def test_engage_with_gas_still_held_is_refused(self):
    """0038 required regression: engage with the gas STILL over threshold and KEEP it held -> every actuating frame
    stays refused. The refusal is per-frame on the live pedal, so a pedal that never falls below the threshold never
    lets a brake through (no auto-resume from a re-arm that was never earned)."""
    self._rearm()
    self._disengage_frame()
    self._rx(self._interceptor_user_gas(0x1000))      # gas held while disengaged
    self._engage(True, True)                          # grant with gas held
    self._rx(self._interceptor_user_gas(0x1000))      # grant frame, gas still held
    self.assertFalse(self._tx(self._brake_cmd(0)))
    # window inputs clean EXCEPT the gas (still held): the live !gas_pressed window refuses
    self._rx(self._user_brake_msg(False))
    self._rx(self._user_gas_msg(0))
    self._rx(self._gear_msg(5))
    self._rx(self._wheel_msg(self.IN_WINDOW_RAW))
    self._rx(self._interceptor_user_gas(0x1000))      # still held
    self.assertFalse(self._tx(self._brake_cmd(1)))    # still refused (live gas blocks the window every frame)

  def test_engage_with_brake_held_is_refused(self):
    """G9b required regression: engage with the brake still held -> refused, and refused for as long as it is
    held (the live window also carries !brake_pressed, so this holds with or without the latch)."""
    self._rearm()
    self._disengage_frame()
    self._rx(self._user_brake_msg(True))              # brake held while disengaged
    self._engage(True, True)
    self._rx(self._user_brake_msg(True))              # grant frame, brake still held -> refused
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self._rx(self._user_brake_msg(True))              # keep holding: still refused
    self.assertFalse(self._tx(self._brake_cmd(1)))

  def test_engage_with_gear_not_d_is_refused(self):
    """G9b required regression: engage with the gear out of D -> refused; the gear cut re-arms only once the gear
    is actually in D on a clean frame, and re-latches the moment it leaves D again."""
    self._rearm()
    self._disengage_frame()
    self._rx(self._gear_msg(0))                       # Park while disengaged -> gear cut
    self._engage(True, True)
    self._rx(self._gear_msg(0))                       # grant frame, gear still P
    self._feed_clean_window_inputs()                  # gear now D, everything clean -> first clean frame
    self.assertTrue(self._tx(self._brake_cmd(1)))     # G9b: gear in D on a clean frame -> re-armed
    self._rx(self._gear_msg(0))                       # shift back out of D: cut re-latches immediately
    self.assertFalse(self._tx(self._brake_cmd(1)))

  def test_camera_owns_hard_latched_across_gas_release(self):
    """G9b required: the camera hand-back is HARD-latched (separate state from the driver latch), so a clean frame
    after a camera request must NOT re-arm it (rule 4 of the G9b review)."""
    self._rearm()
    self._disengage_frame()
    self._rx(self._cam_fca11(CR_VSM_DecCmd=0.10))     # 0053: camera brake -> cam_brake (separate from the driver latch)
    self._engage(True, True)
    self._feed_clean_window_inputs()                  # a fully clean frame, post-grant
    self.assertFalse(self._tx(self._brake_cmd(1)))    # still refused: the camera hand-back is not the driver latch

  def test_grant_within_one_period_of_reinit_with_brake_held(self):
    """T6 (post-init race, recommended by second-opinion review): a mid-drive re-init while the driver is
    physically holding the brake clears the parsed brake_pressed; the driver-input latch must still start SET
    so that a grant landing before the next brake frame cannot accept an actuating frame. With the latch
    starting false this test accepts (the race the `driver_cut = true` init closes)."""
    self._rearm()
    self._rx(self._user_brake_msg(True))               # driver physically holds the brake
    self._rearm()                                     # mid-drive reinit: brake_pressed/gas_pressed cleared
    self._engage(False, False)
    self._feed_clean_window_inputs()                  # window inputs set while DISENGAGED (no rising edge yet)
    self._engage(True, True)                          # grant, with no further RX frame
    self.assertFalse(self._tx(self._brake_cmd(1)))    # must stay refused (latch starts set)

  # *** item 3: override -> resume -> ACCEPTED, per override source, and the item-2 discriminator ***

  def test_driver_brake_before_engage_clears_on_resume(self):
    """Item-3: the brake override, latched while NOT engaged (the brake-to-leave-Park tap), must re-arm on the
    next controls_allowed rising edge so the first real engagement can actuate. Sibling of T1 (which pins the
    gear override) and of the gas variant below; together they cover brake / gas / gear separately."""
    self._rearm()
    self._disengage_frame()                            # observable ca=false frame
    self._rx(self._user_brake_msg(True))               # brake tap while disengaged -> driver cut latches
    self._rx(self._user_brake_msg(False))              # release: no rising edge -> still latched
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self._feed_clean_window_inputs()                  # clean window inputs, still disengaged -> still latched
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self._engage(True, True)                          # resume; the NEXT frame carries the rising edge
    self._rx(self._wheel_msg(self.IN_WINDOW_RAW))
    self.assertTrue(self._tx(self._brake_cmd(1)))     # G9: re-armed

  def test_driver_gas_before_engage_does_not_latch(self):
    """0038: a gas tap before the first engage no longer latches anything (gas is out of the driver latch), so the
    first engagement actuates freely once the pedal is released and the hold-off elapses - no resume edge needed.
    Sibling of T1 (gear) and of the brake variant above; covers that gas was removed from THIS latch."""
    self._rearm()
    self._disengage_frame()
    self._rx(self._interceptor_user_gas(0x1000))      # driver gas while disengaged (no longer latches)
    self._rx(self._interceptor_user_gas(0))           # release
    self._feed_clean_window_inputs()
    self.assertFalse(self._tx(self._brake_cmd(1)))    # inside the hold-off
    self._engage(True, True)
    self.safety.set_timer(1000000 + HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US)
    self._feed_clean_window_inputs()
    self.assertTrue(self._tx(self._brake_cmd(1)))     # 0038: served with no re-arm

  def test_reinit_with_a_latched_cut_refuses_until_a_genuine_resume_edge(self):
    """Item-2 discriminator (paired with the `controls_prev = controls_allowed` seed). After a mid-drive
    re-init the driver-input latch must NOT clear on its own: actuation stays REFUSED across the clean frames
    that follow, because the post-init state carries no genuine resume edge. Only a real disengage -> re-engage
    cycle (a controls_allowed rising edge a frame actually observes) restores actuation. Fails if the
    `driver_cut = true` seed is dropped: the pre-re-init latch would be lost and the grant below would be
    accepted with no edge. Also pins that the seed is not weakened by a synthetic edge from a stale
    controls_prev (the reviewer's finding): the seed is controls_allowed, and no frame has observed a rise."""
    self._rearm()
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))
    self._rx(self._user_brake_msg(True))              # driver cut latched while ENGAGED
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self._rearm()                                    # mid-drive re-init: controls_allowed forced false
    self._engage(False, False)
    # clean frames while DISENGAGED: no rising edge anywhere, latch must survive every one of them
    for _ in range(3):
      self._feed_clean_window_inputs()
      self.assertFalse(self._tx(self._brake_cmd(1)))
    self._engage(True, True)                         # grant ... but no RX frame has observed the edge yet
    self.assertFalse(self._tx(self._brake_cmd(1)))    # still REFUSED: the seed has not seen a genuine edge
    self._rx(self._wheel_msg(self.IN_WINDOW_RAW))    # the first frame observes the grant = the genuine edge
    self.assertTrue(self._tx(self._brake_cmd(1)))     # accepted

  # *** camera hand-back ***

  def test_camera_request_blocks_and_unblocks_fwd(self):
    self._rx(self._cam_fca11())  # camera idle
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x38D))
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))
    # panda transmitted -> the camera's copy is blocked while our stream is fresh
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x38D))
    # 0053: a camera WARNING changes nothing (our stream keeps the ESC) ...
    self._rx(self._cam_fca11(CF_VSM_Warn=2))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x38D))
    # ... a camera BRAKE hands FCA11 back the same frame, un-blocks the camera, and blocks our TX
    self._rx(self._cam_fca11(CR_VSM_DecCmd=0.10))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x38D))
    self._open_window()
    self.assertFalse(self._tx(self._brake_cmd(1)))

  def test_camera_handback_on_stale_tx(self):
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x38D))
    # panda TX stream goes stale -> the camera forwards again
    self.safety.set_timer(1000000 + HYUNDAI_FCA11_LONG_TX_STALE_US + 1)
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x38D))

  # *** not armed: byte-for-byte pedal behavior ***

  def test_without_bit_is_pedal_only(self):
    self.safety.set_current_safety_param_sp(HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.GAS_INTERCEPTOR | self.DIALECT_SP |
                                            self.SAFETY_PARAM_SP)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0)
    self._engage(True, True)
    self._open_window()
    # no FCA11 of any kind, camera forwarded untouched, pedal command still transmittable
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self.assertFalse(self._tx(self._fca11()))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x38D))
    self.assertTrue(self._tx(self._interceptor_gas_cmd(0.1)))
    # G9/T5: with bit 256 unset there is NO FCA11-long latch to set — a gear-P frame while disengaged,
    # then a resume, still transmits no FCA11 of any kind (the whole path is unreachable, pedal unchanged).
    self._engage(False, False)
    self._rx(self._gear_msg(0))
    self._open_window()
    self.assertFalse(self._tx(self._brake_cmd(1)))
    self.assertFalse(self._tx(self._fca11()))

  def test_ignored_on_canfd_and_legacy(self):
    for mode in (CarParams.SafetyModel.hyundaiLegacy, CarParams.SafetyModel.hyundaiCanfd):
      with self.subTest(mode=mode):
        self.safety.set_current_safety_param_sp(self._pedal_sp())
        self.safety.set_safety_hooks(mode, 0)
        self._engage(True, True)
        self.assertFalse(self._tx(self._brake_cmd(1)))

  # *** 0053: NON-LATCHING camera hand-back (owner policy 2026-10-21), driven by the SHARED vector table ***

  def _cam_raw(self, dat):
    return common.make_msg(2, 0x38D, 8, dat)

  def _cam_idle(self, n=1):
    for _ in range(n):
      self._rx(self._cam_raw(cam_vectors.frame()))

  def _cam_brake_frame(self):
    return self._cam_raw(cam_vectors.frame(CR_VSM_DecCmd=10))

  def test_0053_masks_pinned_to_header_values_and_dbc(self):
    """ONE definition of each class, pinned three ways: hyundai.h == values.py == the DBC signal layout by name."""
    self.assertEqual(_c_define(HYUNDAI_H, "HYUNDAI_FCA11_CAM_BRAKE_MASK"), HYUNDAI_FCA11_CAM_BRAKE_MASK)
    self.assertEqual(_c_define(HYUNDAI_H, "HYUNDAI_FCA11_CAM_WARN_MASK"), HYUNDAI_FCA11_CAM_WARN_MASK)
    self.assertEqual(_c_define(HYUNDAI_H, "HYUNDAI_FCA11_CAM_QUIET_FRAMES"), HYUNDAI_FCA11_CAM_QUIET_FRAMES)
    self.assertEqual(cam_vectors.field_mask(cam_vectors.BRAKING_FIELDS), HYUNDAI_FCA11_CAM_BRAKE_MASK)
    self.assertEqual(cam_vectors.field_mask(cam_vectors.WARNING_FIELDS), HYUNDAI_FCA11_CAM_WARN_MASK)
    self.assertEqual(0, HYUNDAI_FCA11_CAM_BRAKE_MASK & HYUNDAI_FCA11_CAM_WARN_MASK)
    self.assertEqual(75, HYUNDAI_FCA11_CAM_QUIET_FRAMES)
    # the old hard-coded camera predicate and the latch it fed are gone from the header
    with open(HYUNDAI_H) as f:
      src = f.read()
    self.assertNotIn("hyundai_fca11_long_camera_owns", src)
    long_rx = src[src.index("static void hyundai_fca11_long_rx("):src.index("static bool hyundai_fca11_long_fresh(")]
    self.assertNotIn("0x1FU", long_rx)                               # no hand-written bit test in the long RX path
    self.assertIn("hyundai_fca11_long_cam_step(msg)", long_rx)

  def test_0053_vector_table_tx_fwd_and_pedal(self):
    """Every shared vector: a BRAKING-class camera frame alone blocks our 0x38D (actuating AND passive), forwards the
    camera's own 0x38D and blocks non-zero pedal gas; a WARNING-only / PREFILL-only / neutral frame does none of it."""
    vecs = cam_vectors.vectors()
    self.assertGreater(len(vecs), 40)
    for name, dat, braking, _warning in vecs:
      with self.subTest(vector=name):
        self._rearm()
        self._open_window()
        self.assertTrue(self._tx(self._brake_cmd(1)))               # our stream owns the ESC
        self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x38D))
        self._rx(self._cam_raw(dat))
        self.assertEqual(braking, self.safety.get_hyundai_fca11_cam_brake())
        self._open_window()
        self.assertEqual(not braking, self._tx(self._brake_cmd(1)))
        self.assertEqual(not braking, self._tx(self._fca11()))      # passive too
        self.assertEqual(0 if braking else -1, self.safety.safety_fwd_hook(2, 0x38D))
        # pedal: separate arm (no brake frame -> no 0038 throttle exclusivity in play)
        self._rearm()
        self._open_window()
        self._rx(self._cam_raw(dat))
        self.assertEqual(not braking, self._tx(self._interceptor_gas_cmd(0.1)))
        self.assertTrue(self._tx(self._interceptor_gas_cmd(0)))      # a zero / clear frame always passes

  def test_0053_quiet_boundary_blocked_at_n_minus_1_allowed_at_n(self):
    self._rearm()
    self._open_window()
    self._rx(self._cam_brake_frame())
    self._cam_idle(HYUNDAI_FCA11_CAM_QUIET_FRAMES - 1)
    self.assertEqual(HYUNDAI_FCA11_CAM_QUIET_FRAMES - 1, self.safety.get_hyundai_fca11_cam_quiet())
    self._open_window()
    self.assertFalse(self._tx(self._brake_cmd(1)), "blocked at N_QUIET - 1")
    self.assertFalse(self._tx(self._fca11()))
    self._cam_idle(1)
    self.assertFalse(self.safety.get_hyundai_fca11_cam_brake())
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)), "allowed at N_QUIET")
    # saturating: further quiet frames never wrap
    self._cam_idle(1000)
    self.assertEqual(HYUNDAI_FCA11_CAM_QUIET_FRAMES, self.safety.get_hyundai_fca11_cam_quiet())

  def test_0053_braking_frame_mid_count_resets(self):
    self._rearm()
    self._open_window()
    self._rx(self._cam_brake_frame())
    self._cam_idle(50)
    self._rx(self._cam_raw(cam_vectors.frame(FCA_StopReq=1)))       # braking again, mid-count
    self.assertEqual(0, self.safety.get_hyundai_fca11_cam_quiet())
    self._cam_idle(HYUNDAI_FCA11_CAM_QUIET_FRAMES - 1)
    self._open_window()
    self.assertFalse(self._tx(self._brake_cmd(1)), "the count restarted at the second braking frame")
    self._cam_idle(1)
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))

  def test_0053_warning_frames_advance_the_quiet_count(self):
    """A warning is NOT braking: a warn/prefill tail after an AEB pulse counts toward the release like an idle frame."""
    self._rearm()
    self._open_window()
    self._rx(self._cam_brake_frame())
    for _ in range(HYUNDAI_FCA11_CAM_QUIET_FRAMES):
      self._rx(self._cam_raw(cam_vectors.frame(CF_VSM_Warn=3, CF_VSM_Prefill=1)))
    self.assertFalse(self.safety.get_hyundai_fca11_cam_brake())

  def test_0053_fwd_flips_with_state(self):
    self._rearm()
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x38D))
    self._rx(self._cam_brake_frame())
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x38D))      # camera forwarded while it brakes
    self._cam_idle(HYUNDAI_FCA11_CAM_QUIET_FRAMES - 1)
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x38D))
    self._cam_idle(1)
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x38D))     # released: our (fresh) stream owns it again
    self.safety.set_timer(1000000 + HYUNDAI_FCA11_LONG_TX_STALE_US + 1)
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x38D))      # and the stale-TX hand-back is unchanged

  def test_0053_works_with_controls_allowed_false(self):
    """The 14d condition: openpilot DISENGAGED. The hand-back must step anyway (never gated on engagement)."""
    self._rearm()
    self._engage(False, False)
    self._feed_clean_window_inputs()
    self.assertTrue(self._tx(self._fca11()))                         # passive accepted while disengaged ...
    self._rx(self._cam_brake_frame())
    self.assertTrue(self.safety.get_hyundai_fca11_cam_brake())
    self.assertFalse(self._tx(self._fca11()))                        # ... until the camera brakes
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x38D))
    self.assertFalse(self._tx(self._interceptor_gas_cmd(0.1)))
    self._cam_idle(HYUNDAI_FCA11_CAM_QUIET_FRAMES)
    self.assertFalse(self.safety.get_hyundai_fca11_cam_brake())
    self.assertTrue(self._tx(self._fca11()))
    # warning-only while disengaged: nothing at all
    self._rx(self._cam_raw(cam_vectors.frame(CF_VSM_Warn=1, CF_VSM_Prefill=1)))
    self.assertFalse(self.safety.get_hyundai_fca11_cam_brake())
    self.assertTrue(self._tx(self._fca11()))

  def test_0053_silent_camera_stays_handed_back(self):
    """Counted in CAMERA FRAMES, not time: a camera that goes silent mid-hand-back leaves it set (fail toward the
    camera); the 0x38D RX frequency check owns a dead camera."""
    self._rearm()
    self._open_window()
    self._rx(self._cam_brake_frame())
    for k in range(1, 6):
      self.safety.set_timer(1000000 + k * 2000000)                   # 10 s of wall time, no camera frame
      self._feed_inputs()
      self._engage(True, True)
      self.assertFalse(self._tx(self._brake_cmd(1)))
    self.assertTrue(self.safety.get_hyundai_fca11_cam_brake())

  def test_0053_hand_back_is_not_a_cut_and_init_clears_it(self):
    """The camera no longer sets hyundai_fca11_long_cut: after the release a NEW episode is accepted in the same arm
    (on the pre-0053 header this stayed refused until init). hyundai_init clears a held hand-back."""
    self._rearm()
    self._open_window()
    self._rx(self._cam_brake_frame())
    self._cam_idle(HYUNDAI_FCA11_CAM_QUIET_FRAMES)
    self._open_window()
    self.assertTrue(self._tx(self._brake_cmd(1)))
    self._rx(self._cam_brake_frame())
    self.assertTrue(self.safety.get_hyundai_fca11_cam_brake())
    self._rearm()
    self.assertFalse(self.safety.get_hyundai_fca11_cam_brake())
    self.assertEqual(HYUNDAI_FCA11_CAM_QUIET_FRAMES, self.safety.get_hyundai_fca11_cam_quiet())

  def test_0053_passive_refused_only_by_cam_brake(self):
    """The divergence guard's premise (fca11_long.py FCA11_DIVERGENCE_*): a well-formed PASSIVE 0x38D is refused by
    NOTHING but cam_brake - not disengaged, not a stale heartbeat, not a pedal fault, not gas held, not gear != D, not
    a driver brake, not stale inputs."""
    def scenarios():
      yield "disengaged", lambda: self._engage(False, False)
      yield "heartbeat stale", lambda: self._engage(True, False)
      yield "pedal fault", lambda: self._rx(self._interceptor_user_gas(0, state=3))
      yield "gas held", lambda: self._rx(self._interceptor_user_gas(HYUNDAI_GAS_INTERCEPTOR_THRESHOLD + 100))
      yield "gear P", lambda: self._rx(self._gear_msg(0))
      yield "driver brake", lambda: self._rx(self._user_brake_msg(True))
      yield "inputs stale", lambda: self.safety.set_timer(1000000 + 5000000)
    for name, fault in scenarios():
      with self.subTest(scenario=name):
        self._rearm()
        self._open_window()
        fault()
        self.assertFalse(self._tx(self._brake_cmd(1)), "the actuating frame IS refused")
        self.assertTrue(self._tx(self._fca11()), "the passive frame is NOT")
        self._rx(self._cam_brake_frame())
        self.assertFalse(self._tx(self._fca11()), "... except while the camera brakes")

  # *** 0053: LOCKSTEP - one synthetic CAN sequence through the car layer AND libsafety ***

  def _lockstep(self, script, engaged=True, py_lag=0, accel=-2.0):
    """Step `script` (one camera frame per 20 ms slot = 2 controller frames) through fca11_long.Fca11LongBrake.update
    AND libsafety, Python's own 0x38D sends going through the panda TX hook (echoes fed back the next tick, exactly as
    pandad does). `py_lag` delays what Python sees of the camera by that many slots (USB/host latency). Returns per-slot
    records (slot, panda_cam_brake, py_cam_brake, n_sent, n_refused)."""
    from opendbc.car import structs
    from opendbc.sunnypilot.car.hyundai import fca11_long as fl

    cp_sp = structs.CarParamsSP()
    cp_sp.fca11Brake = True
    cp_sp.enableGasInterceptor = True
    py = fl.Fca11LongBrake(structs.CarParams(), cp_sp)

    class _CS:
      pass
    cs = _CS()
    cs.out = structs.CarState()
    cs.out.vEgo = 20.0
    cs.out.gearShifter = structs.CarState.GearShifter.drive
    cs.interceptor_state = 0
    cs.interceptor_fault_seen = False
    cs.fca11_wheel_min_kph = None

    cc = structs.CarControl()
    cc.enabled = engaged
    cc.longActive = engaged
    cc.actuators.accel = accel

    self._rearm()
    self._engage(engaged, engaged)
    seen = []
    echoes = []
    out = []
    t0 = 2000000
    for slot, dat in enumerate(script):
      t_us = t0 + slot * 20000
      self.safety.set_timer(t_us)
      self._feed_inputs()
      self._engage(engaged, engaged)
      self._rx(self._cam_raw(dat))                                   # the panda sees the camera first (it is ON the bus)
      seen.append((t_us * 1000, dat))
      py_frames = [seen[slot - py_lag]] if slot - py_lag >= 0 else []
      n_sent = n_ref = 0
      for sub in (0, 1):                                             # two 100 Hz controller frames per camera period
        frame = 2 * slot + sub
        cs.fca11_cam_frames = py_frames if sub == 0 else []
        cs.fca11_cam_frame = py_frames[-1] if py_frames else (seen[0] if seen else None)
        cs.fca11_now_nanos = cs.fca11_cam_frame[0] if cs.fca11_cam_frame else 0
        cs.fca11_echoes = echoes
        py.ingest_camera(cs, frame)
        py.observe_echo(echoes)
        echoes = []
        for s in py.update(cc, cs, frame):
          ok = self._tx(libsafety_py.make_CANPacket(s.address, 0, bytes(s.dat)))
          n_sent += 1
          n_ref += 0 if ok else 1
          echoes.append((128 if ok else 192, bytes(s.dat)))
      out.append((slot, bool(self.safety.get_hyundai_fca11_cam_brake()), bool(py.cam_brake or py._div_latched),
                  n_sent, n_ref))
    return py, out

  def _lockstep_scripts(self):
    idle = cam_vectors.frame()
    warn = cam_vectors.frame(CF_VSM_Warn=1, CF_VSM_Prefill=1)
    brk = cam_vectors.frame(CR_VSM_DecCmd=12, FCA_CmdAct=1, CF_VSM_Warn=3, CF_VSM_Prefill=1)
    hba = cam_vectors.frame(CF_VSM_HBACmd=2)
    scripts = {
      # 15b-like: a ~1 s warning burst (50 frames), nothing else
      "warn_burst": [idle] * 100 + [warn] * 50 + [idle] * 200,
      # an AEB: braking pulses separated by gaps SHORTER than N_QUIET (one hand-back), then quiet -> resume
      "aeb_pulses": [idle] * 60 + ([brk] * 10 + [idle] * 40) * 3 + [idle] * 200,
      # braking frame landing exactly at N_QUIET - 1 of the count
      "mid_count": [idle] * 60 + [brk] + [idle] * (HYUNDAI_FCA11_CAM_QUIET_FRAMES - 1) + [hba] + [idle] * 200,
      # repeated hand-backs each fully released
      "repeat": [idle] * 40 + ([brk] * 5 + [idle] * 120) * 4,
    }
    rng = random.Random(53)
    for k in range(4):
      seq = []
      while len(seq) < 600:
        seq += [rng.choice((idle, idle, idle, warn, brk, hba))] * rng.randint(1, 90)
      scripts[f"random_{k}"] = seq
    return scripts

  def test_0053_lockstep_never_disagrees_in_the_dangerous_direction(self):
    """Per 20 ms slot: whenever the PANDA holds the hand-back, the car layer holds it too (never Python-allows /
    panda-denies), and every 0x38D Python sends is ACCEPTED (it never commands into a refusal). The only allowed
    disagreement is Python withholding: exactly FCA11_CAM_QUIET_MARGIN slots per release."""
    from opendbc.sunnypilot.car.hyundai import fca11_long as fl
    for engaged in (True, False):
      for name, script in self._lockstep_scripts().items():
        with self.subTest(script=name, engaged=engaged):
          py, recs = self._lockstep(script, engaged=engaged)
          dangerous = [r for r in recs if r[1] and not r[2]]
          self.assertEqual([], dangerous, "Python allowed while the panda handed back")
          self.assertEqual(0, sum(r[4] for r in recs), "a Python 0x38D was refused")
          withheld = sum(1 for r in recs if r[2] and not r[1])
          releases = sum(1 for a, b in zip(recs, recs[1:], strict=False) if a[1] and not b[1])
          self.assertEqual(withheld, releases * fl.FCA11_CAM_QUIET_MARGIN, (withheld, releases))
          if name != "warn_burst":
            self.assertGreater(releases, 0, "the script must exercise at least one hand-back + release")
            if engaged:
              last_rel = max(i for i, (a, b) in enumerate(zip(recs, recs[1:], strict=False)) if a[1] and not b[1])
              self.assertGreater(sum(r[3] for r in recs[last_rel + 1:]), 0, "openpilot RESUMES sending after release")
          self.assertFalse(py.fca11_unavailable or py.fca11_divergence or py._refused_cut)
          if engaged and name == "warn_burst":
            self.assertGreater(sum(r[3] for r in recs[150:]), 50, "openpilot kept braking through the warning burst")
            self.assertFalse(any(r[1] or r[2] for r in recs))

  def test_0053_lockstep_with_host_lag_only_in_flight_refusals(self):
    """With Python seeing the camera ONE slot late (host latency), the panda refuses at most the frames already in
    flight at each hand-back onset; those refusals must NOT read as a refusal wall nor as a divergence."""
    for name, script in self._lockstep_scripts().items():
      with self.subTest(script=name):
        py, recs = self._lockstep(script, engaged=True, py_lag=1)
        onsets = sum(1 for a, b in zip(recs, recs[1:], strict=False) if b[1] and not a[1])
        self.assertLessEqual(sum(r[4] for r in recs), 2 * onsets)
        self.assertFalse(py.fca11_unavailable, "in-flight refusals are not a wall")
        self.assertFalse(py.fca11_divergence, "in-flight refusals are not a divergence")


@parameterized_class(LDA_BUTTON)
class TestHyundaiFca11LongSafetyRemapped(TestHyundaiFca11LongSafety):
  """The same rules on the REMAPPED pedal ids (0x700/0x701), the ones this fork's car has. They select RX and TX lists of
  their own in hyundai_init, so a check missing from those (the camera's 0x38D, the relay check) is invisible to the class above."""
  PEDAL_IDS = REMAPPED_IDS
  OTHER_IDS = STANDARD_IDS
  DIALECT_SP = HyundaiSafetyFlagsSP.GAS_INTERCEPTOR_REMAPPED
  TX_MSGS = [[0x340, 0], [0x485, 0], [REMAPPED_IDS.command_addr, 0], [0x38D, 0]]


@parameterized_class(LDA_BUTTON)
class TestHyundaiNonSCCCN7SteerRampSafety(TestHyundaiNonSCCSafety):
  """Elantra N (CN7 non-SCC) CN7_STEER_RAMP bit: the full inherited torque/driver/rt/steer-req suite runs with rate-up 4;
  max torque (384), rate-down (7), rt delta (112) and the driver allowance are unchanged."""
  MAX_RATE_UP = 4

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiNonSCCCN7SteerRampSafety":
      raise unittest.SkipTest

  def setUp(self):
    self.packer = CANPackerSafety("hyundai_can_generated")
    self.safety = libsafety_py.libsafety
    # upstream's _reset_safety_hooks() re-applies self._safety_param_sp (c9f9841e); at B6 the fork bits survived it
    self._safety_param_sp = HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.CN7_STEER_RAMP | self.SAFETY_PARAM_SP
    self.safety.set_current_safety_param_sp(self._safety_param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0)
    self.safety.init_tests()

  def _hooks(self, sp, param=0):
    self.safety.set_current_safety_param_sp(sp | self.SAFETY_PARAM_SP)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, param)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self._reset_torque_driver_measurement(0)

  def _step_ok(self, prev, val):
    self._set_prev_torque(prev)
    return self._tx(self._torque_cmd_msg(val))

  def test_cn7_rate_up_boundaries(self):
    for sign in (1, -1):
      for prev in (0, 100, 380):
        self._hooks(HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.CN7_STEER_RAMP)
        self.assertTrue(self._step_ok(sign * prev, sign * (prev + 4)), (sign, prev))
        self.assertFalse(self._step_ok(sign * prev, sign * (prev + 5)), (sign, prev))

  def test_cn7_max_torque_unchanged(self):
    self._hooks(HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.CN7_STEER_RAMP)
    for sign in (1, -1):
      self.assertTrue(self._step_ok(sign * 381, sign * 384))
      self.assertFalse(self._step_ok(sign * 381, sign * 385))
      self.assertFalse(self._step_ok(sign * 384, sign * 385))

  def test_cn7_rate_down_unchanged(self):
    self._hooks(HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.CN7_STEER_RAMP)
    for sign in (1, -1):
      self.assertTrue(self._step_ok(sign * 384, sign * (384 - 7)))
      # dropping faster than 7 is allowed (toward 0); what must hold is that the down-rate did not change for the
      # driver-limit path: with the driver opposing at max, the command must fall by at least 7 per frame
      self._reset_torque_driver_measurement(-sign * 500)
      self._set_prev_torque(sign * 384)
      self.assertFalse(self._tx(self._torque_cmd_msg(sign * (384 - 7 + 1))))
      self._reset_torque_driver_measurement(0)

  def test_cn7_rt_delta_unchanged(self):
    # 4/frame for a whole 250 ms window = 100 < 112, so a continuous max-rate ramp never trips the rt check
    self._hooks(HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.CN7_STEER_RAMP)
    self._set_prev_torque(0)
    for i in range(1, 29):
      self.assertTrue(self._tx(self._torque_cmd_msg(4 * i)), i)
    # but the rt bound itself is still 112: 113 above the rt reference is rejected even if the frame rate is legal
    self.safety.set_rt_torque_last(0)
    self.safety.set_desired_torque_last(110)
    self.assertFalse(self._tx(self._torque_cmd_msg(113)))

  def test_cn7_bit_requires_non_scc(self):
    # bit without NON_SCC: default HKG limits (rate-up 3)
    self._hooks(HyundaiSafetyFlagsSP.CN7_STEER_RAMP)
    self.assertTrue(self._step_ok(0, 3))
    self.assertFalse(self._step_ok(0, 4))

  def test_non_scc_without_bit_unchanged(self):
    self._hooks(HyundaiSafetyFlagsSP.NON_SCC)
    for sign in (1, -1):
      self.assertTrue(self._step_ok(0, sign * 3))
      self.assertFalse(self._step_ok(0, sign * 4))
      self.assertFalse(self._step_ok(sign * 381, sign * 385))

  def test_alt_limits_win_over_cn7_bit(self):
    for param, max_t, up in ((HyundaiSafetyFlags.ALT_LIMITS, 270, 2), (HyundaiSafetyFlags.ALT_LIMITS_2, 170, 2)):
      self._hooks(HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.CN7_STEER_RAMP, param)
      self.assertTrue(self._step_ok(0, up), param)
      self.assertFalse(self._step_ok(0, up + 1), param)
      self.assertTrue(self._step_ok(max_t - 1, max_t), param)
      self.assertFalse(self._step_ok(max_t - 1, max_t + 1), param)

  def test_cn7_bit_reset_on_reinit(self):
    self._hooks(HyundaiSafetyFlagsSP.NON_SCC | HyundaiSafetyFlagsSP.CN7_STEER_RAMP)
    self.assertTrue(self._step_ok(0, 4))
    self._hooks(HyundaiSafetyFlagsSP.NON_SCC)
    self.assertFalse(self._step_ok(0, 4))

  def test_c_and_python_bit_match(self):
    h = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "modes", "hyundai_common.h")
    with open(h) as f:
      m = re.search(r"HYUNDAI_PARAM_SP_CN7_STEER_RAMP\s*=\s*(\d+)", f.read())
    self.assertIsNotNone(m)
    self.assertEqual(int(m.group(1)), HyundaiSafetyFlagsSP.CN7_STEER_RAMP)
    bit = HyundaiSafetyFlagsSP.CN7_STEER_RAMP
    self.assertEqual(bit & (bit - 1), 0)  # single bit
    self.assertEqual(bit, 1024)
    others = [v for k, v in vars(HyundaiSafetyFlagsSP).items() if k.isupper() and k != "CN7_STEER_RAMP"]
    self.assertNotIn(bit, others)
    self.assertLess(bit, 1 << 15)  # Int16 safetyParam


@parameterized_class(ALL_NON_SCC_HEV_EV_COMBOS)
class TestHyundaiNonSCCSafety_HEV_EV(TestHyundaiSafety):

  PCM_STATUS_MSG = ("", "")
  ACC_STATE_MSG = ("", "")
  GAS_MSG = ("", "")
  SAFETY_PARAM = 0

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiNonSCCSafety_HEV_EV":
      raise unittest.SkipTest

  def setUp(self):
    self.packer = CANPackerSafety("hyundai_can_generated")
    self.safety = libsafety_py.libsafety
    self._safety_param_sp = HyundaiSafetyFlagsSP.NON_SCC | self.SAFETY_PARAM_SP
    self.safety.set_current_safety_param_sp(self._safety_param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, self.SAFETY_PARAM)
    self.safety.init_tests()

  def _pcm_status_msg(self, enable):
    values = {self.PCM_STATUS_MSG[1]: enable}
    return self.packer.make_can_msg_safety(self.PCM_STATUS_MSG[0], 0, values)

  def _acc_state_msg(self, enable):
    values = {self.ACC_STATE_MSG[1]: enable}
    return self.packer.make_can_msg_safety(self.ACC_STATE_MSG[0], 0, values)

  def _user_gas_msg(self, gas):
    values = {self.GAS_MSG[1]: gas}
    return self.packer.make_can_msg_safety(self.GAS_MSG[0], 0, values)


if __name__ == "__main__":
  unittest.main()

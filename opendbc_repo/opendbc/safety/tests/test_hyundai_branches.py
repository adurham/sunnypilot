#!/usr/bin/env python3
"""The branches of the fork's Hyundai safety rules that no other test takes (test.sh asks for 100 % line and branch coverage).

TestHyundaiUntestedRules: reachable from the car's buses or from the host, just never tried before.

TestHyundaiSecondChecks: checks that sit behind another one. The engine's RX whitelist, a latch set by the same frame or the
code that builds the frame already refuses everything they refuse, so no frame sequence gets there. Each is tried with the
state a memory upset or a later code change could leave behind (forced in BOTH copies: one copy alone is a redundancy fault,
test_hyundai_dual.py), or by calling the rule directly (libsafety/safety.c, *_direct).

Next to each refusal stands the same frame accepted without the one thing that is wrong, so the refusal is that check's.
"""
import re
import unittest
from pathlib import Path

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.safety.tests import test_hyundai_dual as dual
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP as SP, HYUNDAI_FCA11_CAM_QUIET_FRAMES

ffi = libsafety_py.ffi
make_CANPacket = libsafety_py.make_CANPacket

HYUNDAI_COMMON_H = Path(__file__).parents[1] / "modes" / "hyundai_common.h"
THROTTLE_EXCL_US = 100_000   # HYUNDAI_FCA11_LONG_BRAKE_THROTTLE_EXCL_US


class HyundaiBranchesBase(dual.HyundaiDualBase):
  def setUp(self):
    super().setUp()
    self._gas_cnt = 0

  def force(self, **fields):
    """the same SafetyState values written into both copies"""
    for copy in (self.safety.safety_a, self.safety.safety_b):
      for name, value in fields.items():
        setattr(copy.state, name, value)

  def arm_param(self, param, sp):
    """a mode init with a safety param (dual.arm is for param 0)"""
    self.safety.init_tests()
    self.safety.set_current_safety_param_sp(int(sp))
    self.assertEqual(0, self.safety.set_safety_hooks(dual.HYUNDAI, param))

  def ready_to_brake(self):
    """FCA11 long armed, openpilot engaged, every window input fresh: a brake frame at the returned time is accepted"""
    self.arm(dual.PEDAL_LONG)
    self.engage()
    return self.feed_window(1_200_000)

  def gas_cmd(self, a=600, b=300, addr=0x700):
    self._gas_cnt = (self._gas_cnt + 1) & 0xF
    return make_CANPacket(addr, 0, bytes([a >> 8, a & 0xFF, b >> 8, b & 0xFF, 0x80 | self._gas_cnt, 0]))

  def slot_pending(self):
    return self.both("pending_tx.pending") if False else self.safety.safety_a.state.pending_tx.pending


class TestHyundaiUntestedRules(HyundaiBranchesBase):
  # *** the remapped pedal's flag: 16384, was 32 ***

  def test_old_remapped_bit_fails_closed(self):
    """an openpilot that still sends 32 for the remapped pedal gets the standard pedal ids: on this car no throttle, no brake"""
    for bit, works in ((SP.GAS_INTERCEPTOR_REMAPPED, True), (32, False)):
      with self.subTest(bit=bit):
        self.arm(SP.NON_SCC | SP.GAS_INTERCEPTOR | SP.FCA11_LONG | bit)
        self.engage()
        t = self.feed_window(1_200_000)
        self.assertEqual(works, self.tx(t, self.gas_cmd()))
        self.assertEqual(works, self.tx(t + 1000, self.fca11(dec=4)))

  def test_bit_64_opens_nothing_of_the_old_brake_test(self):
    """64 (and 64 | 128) let the panda brake a parked / rolling car without openpilot engaged until 0092"""
    for sp in (SP.NON_SCC | 64, SP.NON_SCC | 64 | 128, dual.PEDAL_LONG, dual.PEDAL_LONG | 128):
      for gear, raw in ((0, 0), (5, dual.WINDOW_RAW)):
        with self.subTest(sp=sp, gear=gear):
          self.arm(sp)
          t = self.feed_window(1_200_000, raw=raw, gear=gear)
          self.assertFalse(self.safety.get_controls_allowed())
          for dec in (1, 10, 30):
            for warn in (0, 3):
              self.assertFalse(self.tx(t, self.fca11(dec=dec, CF_VSM_Warn=warn)))
              self.assertFalse(self.tx(t, self.fca11(dec=dec, CF_VSM_Warn=warn, CF_VSM_DecCmdAct=1)))
          for torque in (1, 3, -3):
            self.assertFalse(self.tx(t, self.lkas11(torque)))
          for addr in (0x200, 0x700):
            self.assertFalse(self.tx(t, self.gas_cmd(addr=addr)))
          self.assertEqual(0, self.fwd(t, 2, 0x38D))   # the stock camera keeps the ESC

  # *** FCA11 long: what the host may send ***

  def test_dec_cmd_act_alone_is_a_brake_request(self):
    """CF_VSM_DecCmdAct with no level and no FCA_CmdAct: refused, and like any brake request it holds the throttle off"""
    t = self.ready_to_brake()
    self.assertTrue(self.tx(t, self.gas_cmd()))
    self.assertFalse(self.tx(t + 1000, self.fca11(CF_VSM_DecCmdAct=1)))
    self.assertFalse(self.tx(t + 1000 + THROTTLE_EXCL_US, self.gas_cmd()))
    self.assertTrue(self.tx(t + 1001 + THROTTLE_EXCL_US, self.gas_cmd()))

  def test_brake_holds_off_each_pedal_track(self):
    """no throttle while we brake, on track A, on track B or on both"""
    t = self.ready_to_brake()
    self.assertTrue(self.tx(t, self.fca11(dec=4)))
    for a, b in ((600, 300), (600, 0), (0, 300)):
      with self.subTest(a=a, b=b):
        self.assertFalse(self.tx(t + THROTTLE_EXCL_US, self.gas_cmd(a, b)))
        self.assertTrue(self.tx(t + THROTTLE_EXCL_US + 1, self.gas_cmd(a, b)))
    self.assertTrue(self.tx(t + THROTTLE_EXCL_US, self.gas_cmd(0, 0)))

  # *** the factory cruise ***

  def test_cruise_active_lamp_alone_is_a_lockout(self):
    """EMS16 CRUISE_LAMP_S without CRUISE_LAMP_M ends openpilot longitudinal too"""
    self.arm(dual.PEDAL)
    self.engage()
    self.rx(1_100_000, self.ems16(main=0, active=0))
    self.assertTrue(self.safety.get_controls_allowed())
    self.rx(1_110_000, self.ems16(main=0, active=1))
    self.both("hyundai_factory_main_on", False)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cruise_lamp_leaves_button_engagement_alone(self):
    """openpilot longitudinal without the pedal on a non-SCC car: the buttons own the controls, the factory cruise lamp
    neither grants nor drops them (without openpilot longitudinal it does both)"""
    for param, grants in ((HyundaiSafetyFlags.LONG, False), (0, True)):
      with self.subTest(param=param):
        self.arm_param(param, SP.NON_SCC)
        self.rx(1_000_000, self.clu11(main=1))            # a driver button just now: a lamp edge may grant
        self.rx(1_010_000, self.ems16(main=1, active=1))
        self.assertEqual(grants, self.safety.get_controls_allowed())
        self.assertEqual(grants, self.safety.get_cruise_engaged_prev())
        self.safety.set_controls_allowed(True)
        self.rx(1_020_000, self.ems16(main=1, active=0))
        self.assertEqual(not grants, self.safety.get_controls_allowed())

  def test_main_button_is_the_factory_cruises_in_pedal_mode(self):
    """0097: with the pedal a MAIN press never toggles acc_main_on, not even with the toggleable flag set"""
    for param, sp, toggles in ((0, dual.PEDAL, False), (HyundaiSafetyFlags.LONG, SP.DEFAULT, True)):
      with self.subTest(param=param):
        self.arm_param(param, sp | SP.LONG_MAIN_CRUISE_TOGGLEABLE)
        self.rx(1_000_000, self.clu11(main=0))
        self.assertFalse(self.safety.get_acc_main_on())
        self.rx(1_020_000, self.clu11(main=1))
        self.assertEqual(toggles, self.safety.get_acc_main_on())

  def test_no_cancel_behind_a_malfunctioning_relay(self):
    """the panda's own CANCEL obeys the relay check like every host frame: not sent and not counted"""
    for relay_fault in (True, False):
      with self.subTest(relay_fault=relay_fault):
        t = self.fc_episode_start()
        if relay_fault:
          # no RX-checked id is in the pedal TX list (0x340 / 0x485 are relay-checked, neither is read), so no frame can trip
          # the relay check in this mode: set the latch the relay check would set
          self.safety.set_relay_malfunction(True)
        self.assertEqual(relay_fault, self.safety.get_relay_malfunction())
        self.rx(t + 19_800, self.clu11_cluster())
        self.assertEqual(0 if relay_fault else 1, self.safety.get_self_tx_count())
        self.both("hyundai_fc_cancel_frames", 0 if relay_fault else 1)

  # *** radar UDS ***

  def test_tester_present_exact_frame_only(self):
    """the tester-present frame that keeps the radar quiet passes, with anything in its last four bytes it does not"""
    self.arm_param(HyundaiSafetyFlags.LONG, SP.DEFAULT)
    good = b"\x02\x3E\x80\x00\x00\x00\x00\x00"
    self.assertTrue(self.tx(1_000_000, make_CANPacket(0x7D0, 0, good)))
    for i in range(8):
      bad = bytearray(good)
      bad[i] ^= 0x01
      self.assertFalse(self.tx(1_000_000, make_CANPacket(0x7D0, 0, bad)), i)


class TestHyundaiSecondChecks(HyundaiBranchesBase):
  CLUSTER = bytes([0x40, 0x7A, 0x03, 0x21])   # a cluster CLU11: VanzDecimal 1, counter 2 (parity bit clear: one bit set would need it)

  @staticmethod
  def with_parity(dat):
    """CF_Clu_ParityBit1 over the button, MAIN and the counter"""
    dat = bytearray(dat)
    par = bin((dat[0] & 0x0F) | (dat[3] & 0xF0)).count("1") & 1
    dat[0] = (dat[0] & ~0x20) | (par << 5)
    return bytes(dat)

  def empty_slots(self):
    for copy in (self.safety.safety_a, self.safety.safety_b):
      self.assertEqual(bytes(12), bytes(ffi.buffer(ffi.addressof(copy.state, "pending_tx"))))

  def take(self):
    out = ffi.new("CANPacket_t *")
    return self.safety.safety_take_pending_tx(out), out

  # *** behind a latch the same frame sets ***

  def test_brake_window_rereads_gear_and_brake(self):
    """gear and brake pedal are read again for every brake frame, not only through the driver latch"""
    for name, bad in (("hyundai_fca11_long_gear_d", False), ("brake_pressed", True)):
      with self.subTest(name):
        t = self.ready_to_brake()
        self.force(**{name: bad})
        self.both("hyundai_fca11_long_driver_cut", False)
        self.assertFalse(self.tx(t, self.fca11(dec=4)))
        self.force(**{name: not bad})
        self.assertTrue(self.tx(t + 1000, self.fca11(dec=4)))

  def test_resume_release_rereads_the_brake(self):
    """an armed resume grants nothing at its debounced release while the brake is down"""
    for brake in (True, False):
      with self.subTest(brake=brake):
        self.arm(dual.PEDAL)
        # an old press on a standing car: the engine's own brake rule has nothing left to do
        self.force(hyundai_pause_armed=True, hyundai_pause_released_cnt=2, brake_pressed=brake, brake_pressed_prev=brake)
        self.rx(1_100_000, self.clu11(btn=0))
        self.assertEqual(not brake, self.safety.get_controls_allowed())
        self.both("hyundai_pause_armed", False)

  def test_pedal_fault_run_saturates(self):
    """the consecutive-fault count stops at 0xFFFF (11 minutes of faults), it never wraps to a short run"""
    self.arm(dual.PEDAL_LONG)
    self.force(hyundai_interceptor_pedal_fault_run=0xFFFE)
    for k in range(3):
      self.rx(1_100_000 + k * 10_000, self.pedal(state=3))
      self.both("hyundai_interceptor_pedal_fault_run", 0xFFFF)

  # *** behind the engine's RX whitelist ***

  def test_only_the_cameras_fca11_hands_back(self):
    """bus 2: only 0x38D is the camera's brake request, whatever another frame carries"""
    self.ready_to_brake()
    for addr, brakes in ((0x340, False), (0x38D, True)):
      self.safety.mode_rx_hook_direct(make_CANPacket(addr, 2, b"\xff" * 8))
      self.both("hyundai_fca11_long_cam_brake", brakes)
      self.both("hyundai_fca11_long_cam_quiet", 0 if brakes else HYUNDAI_FCA11_CAM_QUIET_FRAMES)

  def test_scc_frames_count_on_their_own_bus_only(self):
    """SCC11 / SCC12: bus 2 on camera-SCC cars, bus 0 on all others"""
    for param, own_bus in ((0, 0), (HyundaiSafetyFlags.CAMERA_SCC, 2)):
      for bus in (0, 1, 2):
        with self.subTest(param=param, bus=bus):
          self.arm_param(param, SP.DEFAULT)
          self.force(hyundai_last_button_interaction=0)     # a driver button just now: a cruise edge may grant
          self.safety.mode_rx_hook_direct(self.packer.make_can_msg_safety("SCC12", bus, {"ACCMode": 1}))
          self.assertEqual(bus == own_bus, self.safety.get_controls_allowed())
          self.safety.mode_rx_hook_direct(self.packer.make_can_msg_safety("SCC11", bus, {"MainMode_ACC": 1}))
          self.assertEqual(bus == own_bus, self.safety.get_acc_main_on())

  def test_ids_without_a_rule_have_no_counter_or_checksum(self):
    self.arm(dual.PEDAL)
    for addr, cnt, chksum in ((0x251, 0, 0), (0x701, 0xF, 0xFF)):
      msg = make_CANPacket(addr, 0, b"\xff" * 6)
      self.assertEqual((cnt, chksum), (self.safety.mode_get_counter_direct(msg), self.safety.mode_get_checksum_direct(msg)))

  # *** the panda's own CANCEL (hyundai_fc_cancel_*) ***

  def test_cancel_only_answers_a_cluster_clu11(self):
    """bus 0, 0x4F1, 4 bytes"""
    self.fc_episode_start()
    dat = self.with_parity(self.CLUSTER)
    for addr, bus, extra, answers in ((0x4F0, 0, b"", 0), (0x4F1, 2, b"", 0), (0x4F1, 0, bytes(4), 0), (0x4F1, 0, b"", 1)):
      with self.subTest(addr=addr, bus=bus, extra=len(extra)):
        self.safety.hyundai_fc_cancel_cluster_frame_direct(make_CANPacket(addr, bus, dat + extra))
        self.both("hyundai_fc_cancel_frames", answers)
        self.assertEqual(bool(answers), self.safety.safety_a.state.pending_tx.pending)
    self.assertTrue(self.take()[0])

  def test_cancel_ends_when_the_lamp_is_off(self):
    """an episode still armed with the cruise lamp off (one EMS16 clears both) ends at the next cluster frame, unsent"""
    t = self.fc_episode_start()
    self.force(hyundai_fc_active=False)
    self.rx(t + 19_800, self.clu11_cluster())
    self.both("hyundai_fc_cancel_armed", False)
    self.both("hyundai_fc_cancel_done", False)
    self.assertEqual(0, self.safety.get_self_tx_count())

  def test_cancel_frame_cap_holds_without_the_attempt_cap(self):
    """12 frames per episode, even if the attempt count (4 of 3 frames) were lost"""
    for frames, sent in ((12, 0), (11, 1)):
      with self.subTest(frames=frames):
        t = self.fc_episode_start()
        self.force(hyundai_fc_cancel_frames=frames)
        self.rx(t + 19_800, self.clu11_cluster())
        self.assertEqual(sent, self.safety.get_self_tx_count())
        self.both("hyundai_fc_cancel_frames", 12)

  def test_cancel_policy_checks_the_finished_frame(self):
    """the policy on the built frame: one property off, in the frame or in the state, and it is refused"""
    cl = self.with_parity(self.CLUSTER)
    good = self.with_parity([(cl[0] & 0xC0) | 4, cl[1], cl[2], cl[3] + 0x10])

    def allowed(dat=good, addr=0x4F1, bus=0, **header):
      pkt = make_CANPacket(addr, bus, dat)
      for name, value in header.items():
        setattr(pkt[0], name, value)
      return self.safety.hyundai_fc_cancel_tx_allowed_direct(pkt, make_CANPacket(0x4F1, 0, cl))

    def flip(i, mask):
      return bytes(b ^ (mask if j == i else 0) for j, b in enumerate(good))

    self.fc_episode_start()
    self.assertTrue(allowed())
    for name, kw in (("id", {"addr": 0x4F0}), ("bus", {"bus": 1}), ("29-bit id", {"extended": 1}), ("CAN FD", {"fd": 1}),
                     ("3 bytes", {"dat": good[:3]}), ("8 bytes", {"dat": good + bytes(4)}),
                     ("SET", {"dat": self.with_parity(flip(0, 0x06))}), ("MAIN", {"dat": self.with_parity(flip(0, 0x08))}),
                     ("SldMainSW", {"dat": flip(0, 0x10)}), ("parity", {"dat": flip(0, 0x20)}),
                     ("the cluster's own counter", {"dat": self.with_parity(flip(3, 0x10))}),
                     ("VanzDecimal", {"dat": flip(0, 0x40)}), ("byte 1", {"dat": flip(1, 0x01)}), ("byte 2", {"dat": flip(2, 0x01)}),
                     ("byte 3, low half", {"dat": flip(3, 0x01)})):
      with self.subTest(name):
        self.assertFalse(allowed(**kw))

    for struct, name, bad in (("setup", "hyundai_gas_interceptor", False), ("state", "hyundai_fc_cancel_armed", False),
                              ("state", "hyundai_fc_active", False), ("state", "relay_malfunction", True)):
      with self.subTest(name):
        # the policy runs once per copy, here on copy A (current after every hook)
        setattr(getattr(self.safety.safety_a, struct), name, bad)
        self.assertFalse(allowed())
        setattr(getattr(self.safety.safety_a, struct), name, not bad)
        self.assertTrue(allowed())

  def test_cancel_queue_refuses_what_the_slot_cannot_hold(self):
    """a slot holds a classic frame with an 11-bit id and at most 4 bytes"""
    self.arm(dual.PEDAL)
    for name, dat, header in (("29-bit id", 4, {"extended": 1}), ("CAN FD", 4, {"fd": 1}), ("id above 0x7FF", 4, {"addr": 0x800}),
                              ("5 bytes", 5, {})):
      with self.subTest(name):
        pkt = make_CANPacket(0x4F1, 0, b"\x24\x7a\x00\x11\x55"[:dat])
        for k, v in header.items():
          setattr(pkt[0], k, v)
        self.assertFalse(self.safety.hyundai_fc_cancel_queue_direct(pkt))
        self.empty_slots()

  def test_cancel_queue_never_copies_past_the_frame(self):
    """a frame shorter than the slot: the rest is zero, not what the packet buffer happens to hold"""
    self.arm(dual.PEDAL)
    for n in range(5):
      with self.subTest(n=n):
        dat = b"\x24\x7a\x03\x11"[:n]
        self.assertTrue(self.safety.hyundai_fc_cancel_queue_direct(make_CANPacket(0x4F1, 0, dat, fill=0xA5)))
        sent, out = self.take()
        self.assertTrue(sent)
        self.assertEqual((n, dat.ljust(8, b"\x00")), (out.data_len_code, bytes(out.data[0:8])))
        self.empty_slots()

  # *** the engine (safety.h) ***

  def test_take_sends_the_frame_type_it_compared(self):
    """nothing queues a CAN FD or 29-bit frame today; the take still hands over exactly what both slots hold"""
    self.arm(dual.PEDAL)
    for fd in (0, 1):
      for extended in (0, 1):
        with self.subTest(fd=fd, extended=extended):
          for copy in (self.safety.safety_a, self.safety.safety_b):
            slot = copy.state.pending_tx
            slot.pending, slot.addr, slot.data_len_code, slot.fd, slot.extended = True, 0x4F1, 4, fd, extended
          sent, out = self.take()
          self.assertTrue(sent)
          self.assertEqual((0x4F1, fd, extended), (out.addr, out.fd, out.extended))
          self.empty_slots()

  def test_fault_raised_while_the_copies_decide(self):
    """both copies allow the frame but the redundancy fault came up meanwhile: not sent, and nothing after it"""
    self.arm(dual.PEDAL)
    self.assertTrue(self.tx(1_100_000, self.lkas11(0)))
    self.safety.set_tx_rule_raises_fault()
    self.assertFalse(self.safety.safety_tx_hook(self.lkas11(0)))
    self.assertTrue(self.safety.safety_redundancy_fault)
    self.assertFalse(self.safety.safety_tx_hook(self.lkas11(0)))
    self.arm(dual.PEDAL)                                     # the mode's own rule and a clear fault again
    self.assertTrue(self.tx(1_100_000, self.lkas11(0)))


class TestHyundaiSafetyFlagsSP(unittest.TestCase):
  UPSTREAM_ADAS_DRV_INTERCEPTOR = 32   # sunnypilot/opendbc #607 / #608

  def setUp(self):
    self.py = {k: v for k, v in vars(SP).items() if k.isupper() and k != "DEFAULT"}
    enum = re.findall(r"^\s*HYUNDAI_PARAM_SP_(\w+) = (\d+),", HYUNDAI_COMMON_H.read_text(), re.MULTILINE)
    self.c = {k.replace("LONGITUDINAL_MAIN", "LONG_MAIN"): int(v) for k, v in enum}

  def test_c_and_python_agree(self):
    self.assertEqual(self.py, self.c)

  def test_one_bit_each_and_none_shared(self):
    for name, v in self.py.items():
      self.assertTrue(0 < v < 2 ** 16 and v & (v - 1) == 0, name)   # current_safety_param_sp is uint16_t
    self.assertEqual(len(self.py), len(set(self.py.values())))

  def test_upstreams_adas_interceptor_bit_is_not_the_forks(self):
    self.assertEqual([], [k for k, v in self.py.items() if v == self.UPSTREAM_ADAS_DRV_INTERCEPTOR and k != "ADAS_DRV_INTERCEPTOR"])
    self.assertEqual(16384, SP.GAS_INTERCEPTOR_REMAPPED)


if __name__ == "__main__":
  unittest.main()

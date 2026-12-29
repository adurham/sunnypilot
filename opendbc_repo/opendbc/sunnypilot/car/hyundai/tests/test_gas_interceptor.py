"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Hyundai comma pedal (gas interceptor): DBC/packer lock, threshold trio, and the detect + opt-in enablement contract.
"""
import copy
import os
import re

import numpy as np
import pytest

from opendbc.can import CANDefine, CANPacker
from opendbc.can.dbc import DBC
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR
from opendbc.sunnypilot.car import crc8_pedal, create_gas_interceptor_command
from opendbc.sunnypilot.car.hyundai import gas_interceptor as gi
from opendbc.sunnypilot.car.hyundai import pause_resume as pr
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, HyundaiSafetyFlagsSP
from opendbc.sunnypilot.car.interfaces import setup_interfaces

CAR_UNDER_TEST = CAR.HYUNDAI_ELANTRA_2022_NON_SCC
HYUNDAI_H = os.path.join(os.path.dirname(__file__), "../../../../safety/modes/hyundai.h")
HYUNDAI_COMMON_H = os.path.join(os.path.dirname(__file__), "../../../../safety/modes/hyundai_common.h")

# A frame set roughly like the real car's bus 0, enough for the NON_SCC platform; pedal adds 0x201
BASE_FINGERPRINT = {0x260: 8, 0x371: 8, 0x386: 8, 0x394: 8, 0x251: 8, 0x4F1: 4, 0x340: 8}
# pedal sensor frames as seen in the fingerprint: standard comma pedal / remapped custom firmware (+0x500)
STD = {0x201: 6}
REM = {0x701: 6}
DETECT_FLAGS = HyundaiFlagsSP.GAS_INTERCEPTOR_DETECTED.value | HyundaiFlagsSP.GAS_INTERCEPTOR_REMAPPED_DETECTED.value
PEDAL_SP = HyundaiSafetyFlagsSP.GAS_INTERCEPTOR | HyundaiSafetyFlagsSP.GAS_INTERCEPTOR_REMAPPED


def _c_define(path: str, name: str) -> int:
  with open(path) as f:
    m = re.search(rf"#define\s+{name}\s+(\d+)", f.read())
  assert m is not None, f"{name} not found in {path}"
  return int(m.group(1))


def _sig_layout(msg):
  return {n: (s.start_bit, s.size, s.is_signed, s.factor, s.offset, s.is_little_endian) for n, s in msg.sigs.items()}


class TestDBC:
  def test_pedal_dbc_addresses(self):
    dbc = DBC(gi.GAS_INTERCEPTOR_DBC)
    assert dbc.addr_to_msg[gi.GAS_COMMAND_ADDR].name == "GAS_COMMAND"
    assert dbc.addr_to_msg[gi.GAS_SENSOR_ADDR].name == "GAS_SENSOR"
    # remapped pedal firmware IDs (+0x500)
    assert dbc.addr_to_msg[1792].name == "GAS_COMMAND_R" and dbc.addr_to_msg[1793].name == "GAS_SENSOR_R"
    assert set(dbc.name_to_msg) == {"GAS_COMMAND", "GAS_SENSOR", "GAS_COMMAND_R", "GAS_SENSOR_R"}
    for ids in (gi.STANDARD_IDS, gi.REMAPPED_IDS):
      assert dbc.name_to_msg[ids.command_msg].address == ids.command_addr
      assert dbc.name_to_msg[ids.sensor_msg].address == ids.sensor_addr

  def test_remapped_signals_identical(self):
    # the remapped messages must be byte-for-byte the same layout as the standard ones
    dbc = DBC(gi.GAS_INTERCEPTOR_DBC)
    for std, rem in (("GAS_COMMAND", "GAS_COMMAND_R"), ("GAS_SENSOR", "GAS_SENSOR_R")):
      a, b = dbc.name_to_msg[std], dbc.name_to_msg[rem]
      assert a.size == b.size == 6
      assert _sig_layout(a) == _sig_layout(b)
    assert CANDefine(gi.GAS_INTERCEPTOR_DBC).dv["GAS_SENSOR_R"]["STATE"] == CANDefine(gi.GAS_INTERCEPTOR_DBC).dv["GAS_SENSOR"]["STATE"]

  def test_hyundai_can_dbc_has_no_remapped_ids(self):
    # 0x700/0x701 must stay free in the main Hyundai DBC (otherwise the separate-DBC rationale would apply again)
    dbc = DBC("hyundai_can_generated")
    assert 0x700 not in dbc.addr_to_msg and 0x701 not in dbc.addr_to_msg

  def test_hyundai_can_dbc_untouched(self):
    # the pedal messages must NOT be in hyundai_can: BO_ 512 is EMS20 there, and CANDefine binds VAL_ lines by address,
    # so a second BO_ 512 would silently break FCEV gear parsing (dv["EMS20"]) and/or the pedal packer
    dbc = DBC("hyundai_can_generated")
    assert dbc.addr_to_msg[0x200].name == "EMS20"
    assert "GAS_COMMAND" not in dbc.name_to_msg and "GAS_SENSOR" not in dbc.name_to_msg
    assert "HYDROGEN_GEAR_SHIFTER" in CANDefine("hyundai_can_generated").dv["EMS20"]

  def test_gas_command_packs(self):
    packer = CANPacker(gi.GAS_INTERCEPTOR_DBC)
    addr, dat, bus = create_gas_interceptor_command(packer, 0.1, 5)
    assert (addr, bus) == (0x200, 0)
    assert len(dat) == 6 and any(dat)
    assert dat[4] & 0xF == 5 and dat[4] >> 7 == 1  # counter, ENABLE
    assert dat[5] == crc8_pedal(dat[:5])           # pedal accepts only crc8(0xD5) frames

  def test_remapped_gas_command_packs(self):
    packer = CANPacker(gi.GAS_INTERCEPTOR_DBC)
    addr, dat, bus = create_gas_interceptor_command(packer, 0.1, 5, gi.REMAPPED_IDS.command_msg)
    assert (addr, bus) == (0x700, 0)
    assert len(dat) == 6 and any(dat)
    assert dat[4] & 0xF == 5 and dat[4] >> 7 == 1
    assert dat[5] == crc8_pedal(dat[:5])
    # identical payload to the standard dialect
    assert dat == create_gas_interceptor_command(packer, 0.1, 5)[1]

  def test_zero_command_disables(self):
    addr, dat, _ = create_gas_interceptor_command(CANPacker(gi.GAS_INTERCEPTOR_DBC), 0., 0)
    assert dat[:4] == b"\x00\x00\x00\x00" and dat[4] >> 7 == 0


def _sensor_frame(ids, gas: int, counter: int):
  dat = bytearray(6)
  dat[0:2] = gas.to_bytes(2, "big")
  dat[2:4] = gas.to_bytes(2, "big")
  dat[4] = counter & 0xF  # STATE 0
  dat[5] = crc8_pedal(dat[:5])
  return ids.sensor_addr, bytes(dat)


class TestCarStateDialect:
  @pytest.mark.parametrize("pedal, ids", [(STD, gi.STANDARD_IDS), (REM, gi.REMAPPED_IDS)], ids=["standard", "remapped"])
  def test_gas_pressed_from_active_sensor(self, pedal, ids):
    # end to end through CarInterface.update -> CarState -> CarStateExt (the real gasPressed path)
    CarInterface, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, **pedal}, True)
    CI = CarInterface(CP, CP_SP)
    other = gi.REMAPPED_IDS if ids is gi.STANDARD_IDS else gi.STANDARD_IDS

    t = 0

    def feed(frames):
      nonlocal t
      t += int(0.02e9)
      return CI.update([(t, [(addr, dat, 0) for addr, dat in frames])])[0]

    # the other dialect's sensor reporting "pressed" is ignored; the active one says released
    for i in range(10):
      ret = feed([_sensor_frame(other, 0x1000, i), _sensor_frame(ids, 0, i)])
    assert not ret.gasPressed
    for i in range(10):
      ret = feed([_sensor_frame(ids, 0x1000, i)])
    assert ret.gasPressed
    # and the reverse: active released, other pressed -> released
    for i in range(10):
      ret = feed([_sensor_frame(ids, 0, i), _sensor_frame(other, 0x1000, i)])
    assert not ret.gasPressed


class TestPedalFaultAnyFrame:
  """0042 v3: the panda faults on the pedal STATE of EVERY 0x701 frame (hyundai.h:962-963), but CarState's CANParser
  `vl` view holds only the LAST value of a parse window, so a single fault frame sandwiched between accepted states
  (route 156's boot handshake, STATE [5, 3, 5]) is invisible to `interceptor_state`. CarStateExt publishes the
  all-frames verdict from `vl_all` as `interceptor_fault_seen`, which Fca11LongBrake latches on. This drives the
  REAL CarInterface.update -> CarState -> CarStateExt path with three 0x701 frames in ONE tick."""

  def test_sandwich_window_sets_the_flag_but_not_the_sampled_state(self):
    CarInterface, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, **REM}, True)
    CI = CarInterface(CP, CP_SP)
    t = 0
    for i in range(6):                                   # a few clean single-frame windows first
      t += int(0.02e9)
      CI.update([(t, [(*_sensor_frame_state(gi.REMAPPED_IDS, 0, i, 0), 0)])])
    assert CI.CS.interceptor_state == 0 and CI.CS.interceptor_fault_seen is False
    # ONE tick with THREE 0x701 frames: STATE [5, 3, 5] (the route-156 boot handshake)
    t += int(0.02e9)
    CI.update([(t, [(*_sensor_frame_state(gi.REMAPPED_IDS, 0, i, s), 0) for i, s in enumerate((5, 3, 5))])])
    assert CI.CS.interceptor_state == 5            # `vl` = the LAST value, an ACCEPTED state (blind to the fault)
    assert CI.CS.interceptor_fault_seen is True    # `vl_all` = ANY frame: the panda's per-frame verdict
    # the flag is per-window (NOT sticky): the next clean window clears it. The LATCH it feeds is what is sticky.
    t += int(0.02e9)
    CI.update([(t, [(*_sensor_frame_state(gi.REMAPPED_IDS, 0, 0, 0), 0)])])
    assert CI.CS.interceptor_fault_seen is False
    assert CI.CS.interceptor_state == 0

  def test_sandwich_across_several_pandad_packets_in_one_card_step(self):
    """card.py (state_update) drains EVERY pandad packet queued since the last 100 Hz step with
    drain_sock_raw(wait_for_one=True) and hands them ALL to one CarInterface.update call. CANParser `vl` keeps only the
    last value of that whole call; `vl_all` accumulates every frame of every packet. So the fault must be seen when the
    three 0x701 frames of [5, 3, 5] arrive as THREE separate packets of ONE step (not just three frames in one packet)."""
    CarInterface, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, **REM}, True)
    CI = CarInterface(CP, CP_SP)
    t, n = 0, 0
    for _ in range(6):
      t += int(0.02e9)
      CI.update([(t, [(*_sensor_frame_state(gi.REMAPPED_IDS, 0, n, 0), 0)])])
      n += 1
    assert CI.CS.interceptor_fault_seen is False
    packets = []
    for s in (5, 3, 5):                                   # three packets, 5 ms apart, ONE update call
      t += int(0.005e9)
      packets.append((t, [(*_sensor_frame_state(gi.REMAPPED_IDS, 0, n, s), 0)]))
      n += 1
    CI.update(packets)
    assert CI.CS.interceptor_state == 5                   # last value of the whole call: accepted
    assert CI.CS.interceptor_fault_seen is True           # every frame of every packet: the fault is seen
    # the very next single-packet step is clean again (the flag is per-call, not sticky)
    t += int(0.02e9)
    CI.update([(t, [(*_sensor_frame_state(gi.REMAPPED_IDS, 0, n, 0), 0)])])
    assert CI.CS.interceptor_fault_seen is False

  def test_no_pedal_frames_window_keeps_the_flag_false(self):
    # a window that carries no 0x701 frame at all must not fault (empty list -> any([]) == False)
    CarInterface, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, **REM}, True)
    CI = CarInterface(CP, CP_SP)
    t = 0
    for i in range(4):
      t += int(0.02e9)
      CI.update([(t, [(*_sensor_frame_state(gi.REMAPPED_IDS, 0, i, 3), 0)])])   # one fault frame latches the source
    assert CI.CS.interceptor_fault_seen is True
    t += int(0.02e9)
    CI.update([(t, [])])                                 # no frames this window
    assert CI.CS.interceptor_fault_seen is False


class TestThresholds:
  def test_c_and_python_threshold_match(self):
    assert _c_define(HYUNDAI_H, "HYUNDAI_GAS_INTERCEPTOR_THRESHOLD") == gi.HYUNDAI_GAS_INTERCEPTOR_THRESHOLD

  def test_c_and_python_safety_bit_match(self):
    with open(HYUNDAI_COMMON_H) as f:
      m = re.search(r"HYUNDAI_PARAM_SP_GAS_INTERCEPTOR\s*=\s*(\d+)", f.read())
    assert m is not None and int(m.group(1)) == HyundaiSafetyFlagsSP.GAS_INTERCEPTOR
    with open(HYUNDAI_COMMON_H) as f:
      m = re.search(r"HYUNDAI_PARAM_SP_GAS_INTERCEPTOR_REMAPPED\s*=\s*(\d+)", f.read())
    assert m is not None and int(m.group(1)) == HyundaiSafetyFlagsSP.GAS_INTERCEPTOR_REMAPPED
    # free in the SP space (and a power of two), and within the Int16 safetyParam field
    for name in ("GAS_INTERCEPTOR", "GAS_INTERCEPTOR_REMAPPED"):
      bit = getattr(HyundaiSafetyFlagsSP, name)
      others = [v for k, v in vars(HyundaiSafetyFlagsSP).items() if k.isupper() and k != name]
      assert bit not in others and bin(bit).count("1") == 1 and bit < 2 ** 15

  def test_capability_flags_unique(self):
    vals = [f.value for f in HyundaiFlagsSP]
    assert len(vals) == len(set(vals))
    assert HyundaiFlagsSP.GAS_INTERCEPTOR_REMAPPED_DETECTED.value == 2 ** 12

  def test_max_gas_raw_ceiling(self):
    # Pins the command scaling in raw DAC counts at the cap so it can't drift silently through a DBC/scale change.
    # Bench-measured scaling: 0.35 -> track A 1218, track B 612 (0.30 was A 1110 / B 559, 0.15 was A 788 / B 400).
    _, dat, _ = create_gas_interceptor_command(CANPacker(gi.GAS_INTERCEPTOR_DBC), gi.MAX_INTERCEPTOR_GAS, 0)
    track1, track2 = (dat[0] << 8) | dat[1], (dat[2] << 8) | dat[3]
    assert abs(track1 - 1218) <= 2 and abs(track2 - 612) <= 3
    assert abs(track2 - (0.49413 * track1 + 10.45)) <= 3  # the cap pair sits on the car's measured A/B track line
    assert abs((track1 - 465) / (2616 - 465) - 0.35) < 0.005  # 35 % of pedal travel on track A
    assert 0. < gi.MAX_INTERCEPTOR_GAS <= 0.35

  @pytest.mark.parametrize("pedal_ids", [gi.STANDARD_IDS, gi.REMAPPED_IDS], ids=["standard", "remapped"])
  def test_c_max_gas_matches_python_cap(self, pedal_ids):
    # panda's raw ceiling must be exactly the packed command at openpilot's cap: lower would cut throttle exactly when
    # it is pinned at the cap (e.g. on a climb), higher would let panda pass more than openpilot ever sends
    _, dat, _ = create_gas_interceptor_command(CANPacker(gi.GAS_INTERCEPTOR_DBC), gi.MAX_INTERCEPTOR_GAS, 0,
                                               pedal_ids.command_msg)
    assert _c_define(HYUNDAI_H, "HYUNDAI_GAS_INTERCEPTOR_MAX_GAS_A") == (dat[0] << 8) | dat[1]
    assert _c_define(HYUNDAI_H, "HYUNDAI_GAS_INTERCEPTOR_MAX_GAS_B") == (dat[2] << 8) | dat[3]

  @pytest.mark.parametrize("pedal_ids", [gi.STANDARD_IDS, gi.REMAPPED_IDS], ids=["standard", "remapped"])
  def test_dbc_mapping_matches_bench_measurement(self, pedal_ids):
    # Bench-measured on the owner's car (2026-10-03): track B = 0.49413 * track A + 10.45 (fit over 342,290 driving pairs);
    # foot-off rest A=465 B=241, full press A=2616 B=1284. Physical 0..255 = pedal travel fraction. Every commanded pair must
    # sit on the car's own curve or the ECU can flag an APS correlation fault. This is the test that catches a wrong
    # (e.g. Toyota-copied, B = A + 475) per-track scaling.
    packer = CANPacker(gi.GAS_INTERCEPTOR_DBC)

    def raw(frac: float) -> tuple[int, int]:
      # pack directly: create_gas_interceptor_command zeroes both tracks when frac <= 0.001 (ENABLE off)
      dat = packer.make_can_msg(pedal_ids.command_msg, 0, {"GAS_COMMAND": frac * 255., "GAS_COMMAND2": frac * 255.})[1]
      return (dat[0] << 8) | dat[1], (dat[2] << 8) | dat[3]

    a0, b0 = raw(0.)
    assert abs(a0 - 465) <= 2 and abs(b0 - 240) <= 3  # rest
    a1, b1 = raw(1.)
    assert abs(a1 - 2616) <= 2 and abs(b1 - 1303) <= 3  # full press (B from the fitted relation; measured 1284)
    expected_a = {0.05: 573, 0.15: 788, 0.25: 1003}  # linear rest..full on track A
    for frac, a_exp in expected_a.items():
      assert abs(raw(frac)[0] - a_exp) <= 2, frac
    prev_a = prev_b = -1
    for frac in np.linspace(0., 1., 41):
      a, b = raw(float(frac))
      assert abs(b - (0.49413 * a + 10.45)) <= 3, (frac, a, b)
      assert a > prev_a and b > prev_b  # monotonic in both tracks
      prev_a, prev_b = a, b
    # the real sender agrees with the direct pack whenever it enables (and goes to the active dialect's address)
    for frac in (0.05, 0.15, 0.25, 1.0):
      addr, dat, _ = create_gas_interceptor_command(packer, frac, 0, pedal_ids.command_msg)
      assert addr == pedal_ids.command_addr
      assert ((dat[0] << 8) | dat[1], (dat[2] << 8) | dat[3]) == raw(frac)

  def test_hold_speed_matches_road_fit(self):
    # routes 00000127+00000128 steady hold (1 s mean |aEgo| < 0.06, pedal state 0, no pedals), speed axis vEgo*1.0125:
    # measured median hold command 0.089 / 0.118 / 0.155 / 0.177 / 0.192 at 15 / 20 / 25 / 30 / 33 m/s
    # (drive-128 planner report §1.4; independent refit in the drive-128 buttons report §6)
    for v_ego, measured_hold in ((15., 0.089), (20., 0.118), (25., 0.155), (30., 0.177), (33., 0.192)):
      assert gi.get_pedal_command(0., v_ego) == pytest.approx(measured_hold, abs=0.012), v_ego

  def test_hold_table_pinned(self):
    # 0 m/s anchors at 0 (no uncommanded motion at a standstill; gas-only authority); from 20 m/s: 0.36 x the
    # route-127/128 m/s^2 table (unchanged law)
    assert gi.HOLD_CMD_BP == [0., 5., 10., 15., 20., 25., 30., 35.]
    assert gi.HOLD_CMD_V == pytest.approx([0., 0.08, 0.085, 0.095, 0.1224, 0.1548, 0.1764, 0.2016])
    for v in (25., 28., 31., 34.):
      assert gi.get_pedal_command(0., v) < 0.36 * (0.55 if v < 26 else 0.70), v  # well below the old v^2 table's hold
    # 12e/12f steady-hold fit (drive-12e-12f report §A.3), within +/-0.02 pedal, from 4.5 m/s up (0-5 ramps off the 0 anchor)
    for v, hold in ((4.5, 0.08), (7.5, 0.09), (10.5, 0.08), (13.5, 0.09), (17.5, 0.115), (22.5, 0.12)):
      assert gi.get_pedal_command(0., v) == pytest.approx(hold, abs=0.02), v

  def test_standstill_hold_is_zero(self):
    # The car has gas-only authority: with no brake actuator, any throttle at a standstill against a zero/negative
    # request is uncommanded motion. The zero/negative-request command at 0 m/s must be EXACTLY 0 pedal, so the send
    # path emits the ENABLE=0 all-zero frame (create_gas_interceptor_command enables only above 0.001).
    assert gi.HOLD_CMD_V[0] == 0.
    assert gi.get_hold_command(0.) == 0.
    for accel in (-4., -1., -0.5, 0.):
      assert gi.get_pedal_command(accel, 0.) == 0., accel
    # and the law stays 0 through the ramp until the request is positive (the 0-5 m/s hold ramps 0 -> 0.08)
    assert gi.get_hold_command(2.5) == pytest.approx(0.04)
    # pull-away path untouched: a positive request at 0 m/s still uses the 0.10 gain (ceiling 0.12 binds above ~1.2 m/s^2)
    assert gi.get_pedal_command(0.5, 0.) == pytest.approx(0.05)
    assert gi.get_pedal_command(1.0, 0.) == pytest.approx(0.10)

  def test_pedal_scale_table_pinned(self):
    assert gi.PEDAL_SCALE_BP == [0., 3., 6., 9., 12., 15., 18., 22.]
    assert gi.PEDAL_SCALE_V == [0.10, 0.10, 0.12, 0.14, 0.165, 0.20, 0.25, 0.36]
    assert all(b > a for a, b in zip(gi.PEDAL_SCALE_V[1:], gi.PEDAL_SCALE_V[2:], strict=False))  # monotonic rising

  @staticmethod
  def _old_law(a, v):
    # the law shipped up to buttons-v3 (0010): scalar 0.36 gain + m/s^2 hold table, same ceiling
    off = float(np.interp(v, [0., 10., 15., 20., 25., 30., 35.], [0., 0.10, 0.24, 0.34, 0.43, 0.49, 0.56]))
    ceil = min(gi.MAX_INTERCEPTOR_GAS, float(np.interp(v, gi.LOW_SPEED_MAX_GAS_BP, gi.LOW_SPEED_MAX_GAS_V)))
    return float(np.clip(0.36 * (a + off), 0., ceil))

  def test_highway_law_unchanged_from_22_mps(self):
    # following / set-speed hold / highway merges must not change: identical to the previous law at >= 22 m/s
    for v in np.linspace(22., 40., 37):
      for a in np.linspace(-1.5, 2.0, 15):
        assert gi.get_pedal_command(float(a), float(v)) == pytest.approx(self._old_law(float(a), float(v)), abs=1e-9), (a, v)

  # 12e/12f gain fit (aEgo(t+0.5 s) per unit pedal, steady pedal; driver <15 m/s, openpilot >=15 m/s), report §A.3
  FIT_V = [2., 4.5, 7.5, 10.5, 13.5, 17.5, 22.5, 27.5, 33.]
  FIT_G = [13.0, 9.7, 7.5, 6.0, 5.3, 3.9, 3.2, 2.9, 2.1]

  def test_launch_no_surge_on_fitted_plant(self):
    # 12e/12f surge band: a 1.15-1.3 m/s^2 request at 8-12 m/s gave 2.1-2.5 m/s^2. On the fitted gain the new law must
    # deliver no more than the request (+0.2 m/s^2 slack) wherever the launch ceiling no longer binds, 3-22 m/s ...
    #
    # Why the ceiling check below: at ~3 m/s a >= 1.2 m/s^2 request drives cmd straight into the launch ceiling
    # (ceiling ~0.168 at 3 m/s, reached by ~1.2 m/s^2 * 0.14/unit + hold), and it sits exactly on that ceiling under
    # BOTH the old and the new law, so the fitted plant would deliver request + ~0.20 m/s^2 from the ceiling's own
    # headroom regardless of which gain scaled the request. The surge bound is only meaningful where the law, not the
    # ceiling, sets the command, so the low-speed/ceiling-bound samples (approx v <= 4 m/s for a >= 1.2) are skipped.
    for v in np.linspace(3., 22., 39):
      g = float(np.interp(v, self.FIT_V, self.FIT_G))
      ceiling = min(gi.MAX_INTERCEPTOR_GAS, float(np.interp(v, gi.LOW_SPEED_MAX_GAS_BP, gi.LOW_SPEED_MAX_GAS_V)))
      for a in (0.5, 0.8, 1.0, 1.2, 1.5):
        cmd = gi.get_pedal_command(a, float(v))
        delivered = g * (cmd - gi.get_hold_command(float(v)))
        if cmd < ceiling - 1e-6:  # the law, not the launch ceiling, sets the command
          assert delivered <= a + 0.2, (v, a, delivered)
          # ... and still delivers most of it (an on-ramp keeps its pull) wherever the unchanged 0.35 cap does not bind
          if v >= 6. and cmd < gi.MAX_INTERCEPTOR_GAS - 1e-6:
            assert delivered >= 0.7 * a, (v, a, delivered)
    # the old law on the same (linear, steady-state) plant over-delivers a 1.2 request at 10-12 m/s by >= +0.2 m/s^2
    # (the road showed +0.8..+1.2; the linear fit under-predicts it, drive-12e-12f report §A.4), the new one does not
    for v in (10., 11., 12.):
      g = float(np.interp(v, self.FIT_V, self.FIT_G))
      old = g * (self._old_law(1.2, v) - gi.get_hold_command(v))
      new = g * (gi.get_pedal_command(1.2, v) - gi.get_hold_command(v))
      assert old - 1.2 > 0.2 and new - 1.2 < 0.0, (v, old, new)

  def test_onramp_authority_kept(self):
    # on-ramps (route 128 at 12-20 m/s, 12f first ramp to 33 m/s): the cap is still reachable when the planner asks
    # for it, at every speed from 20 mph up, and a +1.0 request on a 4 % climb at 18-20 m/s still exceeds the old
    # 0.15 cap (route 123 hill)
    for v in (12., 15., 18., 20., 25., 30.):
      assert gi.get_pedal_command(2.0, v) == pytest.approx(gi.MAX_INTERCEPTOR_GAS), v  # ACCEL_MAX reaches the cap
    for v in (17.5, 18.9, 19.9):
      assert gi.get_pedal_command(1.0, v) > 0.30, v  # route 123 climb: needed ~0.37, old cap 0.15

  def test_low_speed_launch_ceiling(self):
    # pause/resume may engage from a standstill: the launch is limited (pedal ~4-5x stronger per unit at <6 m/s).
    assert gi.get_pedal_command(5., 0.) == pytest.approx(0.12)
    assert gi.get_pedal_command(5., 5.) == pytest.approx(0.20)
    assert gi.get_pedal_command(5., 11.2) == pytest.approx(gi.MAX_INTERCEPTOR_GAS)
    # the ramp reaches the full cap by 25 mph and never exceeds it
    assert gi.LOW_SPEED_MAX_GAS_BP[-1] <= 25. * CV.MPH_TO_MS
    assert gi.LOW_SPEED_MAX_GAS_V[-1] == gi.MAX_INTERCEPTOR_GAS
    assert gi.get_pedal_command(5., 25. * CV.MPH_TO_MS) == pytest.approx(gi.MAX_INTERCEPTOR_GAS)
    assert all(gi.get_pedal_command(5., v) <= gi.MAX_INTERCEPTOR_GAS for v in np.linspace(0., 40., 81))
    assert gi.get_pedal_command(0.3, 0.) > 0.  # it does move off from a stop when the planner asks

  def test_cap_has_authority_for_route_123_hill(self):
    # route 00000123 t=362-382 s: ~3.5-4% climb at 17-20 m/s, planner asked +0.93..1.01 m/s^2, the command sat pinned
    # at the old 0.15 cap for the whole climb and speed fell 19.9 -> 17.1 m/s (EMS16 TQI flat at 15 %)
    for a_target, v_ego in ((0.94, 19.9), (0.96, 18.9), (1.0, 17.5)):
      assert gi.get_pedal_command(a_target, v_ego) > 0.15  # the old cap would clip here
    # fitted plant (aEgo = 2.76*cmd + 0.032 - 0.000935 v^2 - g*grade): at the cap the car must at least hold speed on
    # that hill's grade at its speed, and on a 2.5 % grade at 25 m/s (fit data 14-24 m/s; 25 m/s mildly extrapolated)

    def a_at_cap(v_ego, grade):
      return 2.76 * gi.MAX_INTERCEPTOR_GAS + 0.032 - 0.000935 * v_ego ** 2 - 9.81 * grade
    for v_ego, grade in ((15., 0.04), (20., 0.04), (25., 0.025)):
      assert a_at_cap(v_ego, grade) > 0., (v_ego, grade)

  def test_rate_limit(self):
    # jerk-based: rate_up(v) = 2.0 m/s^3 * pedal_scale(v) pedal/s
    assert gi.PEDAL_JERK_UP == 2.0
    for v, rate in ((0., 0.20), (12., 0.33), (18., 0.50), (22., 0.72), (35., 0.72)):
      assert gi.get_pedal_rate_up(v) == pytest.approx(rate), v
    for v in (0., 6., 12., 20., 30.):
      step = gi.get_pedal_rate_up(v) * DT_CTRL
      assert gi.rate_limit_pedal_command(0.3, 0., v) == pytest.approx(step)  # rise limited
      assert gi.rate_limit_pedal_command(0.1, 0.09, v) == pytest.approx(min(0.1, 0.09 + step))
      assert gi.rate_limit_pedal_command(0.1, 0.1 - step / 2, v) == 0.1      # within one step: exact
      assert gi.rate_limit_pedal_command(0., 0.3, v) == 0.                   # lift is immediate
    # equivalent accel jerk is 2.0 m/s^3 at every speed (the old fixed 0.75/s was 7.5 m/s^3 at a standstill)
    for v in np.linspace(0., 40., 41):
      assert gi.get_pedal_rate_up(float(v)) / gi.get_pedal_scale(float(v)) == pytest.approx(2.0)

  def test_launch_ramp_rate_gated_by_speed_and_flag(self):
    # 0039: the launch branch is a flat rate, only below LAUNCH_RAMP_V_MAX and only when `launching`.
    assert gi.LAUNCH_RAMP_V_MAX == 3.0 and gi.LAUNCH_RAMP_RATE_UP == 0.6
    # it is faster than the old standstill jerk rate, and gentler than the removed 0.75/s fixed ramp
    assert gi.get_pedal_rate_up(0., launching=False) < gi.LAUNCH_RAMP_RATE_UP < 0.75
    for v in np.linspace(0., gi.LAUNCH_RAMP_V_MAX, 7):
      assert gi.get_pedal_rate_up(float(v), launching=True) == gi.LAUNCH_RAMP_RATE_UP, v
    # the boundary is INCLUSIVE: at exactly LAUNCH_RAMP_V_MAX a launch still uses the fast rate
    assert gi.get_pedal_rate_up(gi.LAUNCH_RAMP_V_MAX, launching=True) == gi.LAUNCH_RAMP_RATE_UP
    # above the launch speed cap the launching flag is inert: the jerk rate is returned unchanged
    for v in np.linspace(gi.LAUNCH_RAMP_V_MAX + 0.1, 40., 40):
      assert gi.get_pedal_rate_up(float(v), launching=True) == pytest.approx(gi.get_pedal_rate_up(float(v))), v
      assert gi.get_pedal_rate_up(float(v), launching=True) == pytest.approx(2.0 * gi.get_pedal_scale(float(v))), v
    # the limiter honours the flag, the lift is still immediate even while launching, and no step exceeds the rate
    assert gi.rate_limit_pedal_command(0.3, 0., 0., launching=True) == pytest.approx(gi.LAUNCH_RAMP_RATE_UP * DT_CTRL)
    assert gi.rate_limit_pedal_command(0., 0.3, 0., launching=True) == 0.
    assert gi.rate_limit_pedal_command(0.1, 0.1 - gi.LAUNCH_RAMP_RATE_UP * DT_CTRL, 0., launching=True) == 0.1
    # default (no flag) is byte-identical to the pre-0039 limiter at every speed
    for v in np.linspace(0., 40., 81):
      assert gi.get_pedal_rate_up(float(v)) == pytest.approx(2.0 * gi.get_pedal_scale(float(v)))
      assert gi.rate_limit_pedal_command(0.3, 0.1, float(v)) == gi.rate_limit_pedal_command(0.3, 0.1, float(v), launching=False)

  def test_launch_reaches_rest_ceiling_quickly(self):
    # Owner complaint: a green-light launch sits at "2 %, then slowly ramps to 10, then 15, then 20". Closed-loop on
    # the fork's own fitted steady-pedal gain (drive-12e/12f FIT_V/FIT_G, see test_launch_no_surge_on_fitted_plant):
    # aEgo = G(v) * (cmd - hold(v)), integrated at 100 Hz. The real law + rate limiter drive it.
    fit_v = self.FIT_V
    fit_g = self.FIT_G

    def trajectory(launching):
      v, g = 0., 0.
      t10 = t12 = None
      for k in range(int(6.0 / DT_CTRL)):
        t = k * DT_CTRL
        target = gi.get_pedal_command(1.2, v)
        g = gi.rate_limit_pedal_command(target, g, v, launching and v <= gi.LAUNCH_RAMP_V_MAX)
        v = max(0., v + float(np.interp(v, fit_v, fit_g)) * (g - gi.get_hold_command(v)) * DT_CTRL)
        if t10 is None and g >= 0.10:
          t10 = t
        if t12 is None and g >= 0.12:
          t12 = t
      return t10, t12

    t10_before, t12_before = trajectory(False)
    t10_after, t12_after = trajectory(True)
    # after: 0 -> 0.10 in ~0.17 s, 0 -> the 0.12 rest ceiling in ~0.20 s
    assert t10_after <= 0.25 and t12_after <= 0.30, (t10_after, t12_after)
    # before was ~0.49 s / ~0.6 s: the launch is at least 2x quicker to real pedal authority
    assert t10_before > 0.4 and t10_after < t10_before / 2.0, (t10_before, t10_after)
    assert t12_after < t12_before / 2.0, (t12_before, t12_after)

  def test_rolling_engage_ramp_time(self):
    # 12e @112 / 12f @137 / @686: rolling engages at 11-19 m/s jumped 0 -> 0.35 in 0.47 s (+1.0 m/s^2 in ~0.5 s).
    # Now 0 -> cap takes >= 1.0 s at 12 m/s, ~0.7 s at 18 m/s, and ~0.49 s on the highway (about as before)
    def ramp_s(v, launching=False):
      g, n = 0., 0
      while g < gi.MAX_INTERCEPTOR_GAS:
        g = gi.rate_limit_pedal_command(gi.MAX_INTERCEPTOR_GAS, g, v, launching)
        n += 1
      return n * DT_CTRL
    assert ramp_s(12.) == pytest.approx(gi.MAX_INTERCEPTOR_GAS / 0.33, abs=2 * DT_CTRL)
    assert ramp_s(12.) > 1.0
    assert ramp_s(18.) == pytest.approx(0.70, abs=0.02)
    assert ramp_s(30.) == pytest.approx(gi.MAX_INTERCEPTOR_GAS / 0.72, abs=2 * DT_CTRL)
    # 0039 regression: even if the launch latch were somehow still set at rolling speed, the ramp is UNCHANGED - the
    # fast branch cannot fire above LAUNCH_RAMP_V_MAX, so the 11-19 m/s "jump to max" surge cannot come back. Exact
    # equality with the pre-0039 ramp (the strongest form of "no faster"), and no rolling ramp is shorter than 0.6 s.
    for v in (11., 12., 15., 18., 19.):
      assert ramp_s(v, launching=True) == ramp_s(v, False), v
      assert ramp_s(v, launching=True) > 0.6, v

  @pytest.mark.parametrize("v_ego", [0., 5., 11.2, 20., 35.])
  def test_pedal_command_accel_only(self, v_ego):
    for accel in (-4., -1., -0.5, 0., 0.5, 2., 10.):
      cmd = gi.get_pedal_command(accel, v_ego)
      assert 0. <= cmd <= gi.MAX_INTERCEPTOR_GAS
    # a hard decel request is always a full lift (never a negative/brake command)
    assert gi.get_pedal_command(-2., v_ego) == 0.


def _cp_bytes(CP) -> bytes:
  # CarParams is a capnp builder (no ==); compare the serialized message, i.e. literally byte-identical
  return CP.to_bytes()


def _get_ci(fingerprint_bus0: dict, param: bool | None, id_set: str | None = None):
  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = dict(fingerprint_bus0)
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  params_list: list = [] if param is None else [{"HyundaiGasInterceptor": param}]
  if id_set is not None:
    params_list.append({"HyundaiGasInterceptorIDSet": id_set})
  setup_interfaces(CarInterface, CP, CP_SP, params_list)
  return CarInterface, CP, CP_SP


class TestEnablement:
  def test_no_pedal_is_identical(self):
    _, CP_ref, CP_SP_ref = _get_ci(BASE_FINGERPRINT, None)
    # param alone (incl. any ID-set override) must not change anything when no pedal is on the bus
    for id_set in (None, "auto", "standard", "remapped"):
      _, CP, CP_SP = _get_ci(BASE_FINGERPRINT, True, id_set)
      assert _cp_bytes(CP) == _cp_bytes(CP_ref) and CP_SP == CP_SP_ref, id_set
    assert not CP_SP.enableGasInterceptor and not CP.openpilotLongitudinalControl and CP.pcmCruise
    assert not CP_SP.safetyParam & HyundaiSafetyFlagsSP.GAS_INTERCEPTOR

  @pytest.mark.parametrize("pedal", [STD, REM, {**STD, **REM}], ids=["standard", "remapped", "both"])
  @pytest.mark.parametrize("id_set", [None, "auto", "remapped"])
  @pytest.mark.parametrize("param", [None, False])
  def test_pedal_without_opt_in_is_inert(self, param, id_set, pedal):
    _, CP_ref, CP_SP_ref = _get_ci(BASE_FINGERPRINT, None)
    _, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, **pedal}, param, id_set)
    # only the capability flag(s) differ
    assert bool(CP_SP.flags & HyundaiFlagsSP.GAS_INTERCEPTOR_DETECTED) == (0x201 in pedal)
    assert bool(CP_SP.flags & HyundaiFlagsSP.GAS_INTERCEPTOR_REMAPPED_DETECTED) == (0x701 in pedal)
    CP_SP_cmp = copy.deepcopy(CP_SP)
    CP_SP_cmp.flags &= ~DETECT_FLAGS
    assert _cp_bytes(CP) == _cp_bytes(CP_ref) and CP_SP_cmp == CP_SP_ref
    assert not CP_SP.enableGasInterceptor and not CP_SP.safetyParam & PEDAL_SP

  @pytest.mark.parametrize("pedal, id_set, expected", [
    (STD, None, gi.STANDARD_IDS),
    (STD, "auto", gi.STANDARD_IDS),
    (REM, None, gi.REMAPPED_IDS),
    (REM, "auto", gi.REMAPPED_IDS),
    (REM, b"auto", gi.REMAPPED_IDS),
    (REM, "bogus", gi.REMAPPED_IDS),
    ({**STD, **REM}, "auto", gi.STANDARD_IDS),  # both seen: prefer standard
    ({**STD, **REM}, "standard", gi.STANDARD_IDS),
    ({**STD, **REM}, "remapped", gi.REMAPPED_IDS),
    (STD, "standard", gi.STANDARD_IDS),
    (REM, "remapped", gi.REMAPPED_IDS),
    (STD, "remapped", None),  # forced dialect not seen on the bus: stay off
    (REM, "standard", None),
  ])
  def test_dialect_selection(self, pedal, id_set, expected):
    _, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, **pedal}, True, id_set)
    if expected is None:
      _, CP_ref, _ = _get_ci(BASE_FINGERPRINT, None)
      assert not CP_SP.enableGasInterceptor and not CP_SP.safetyParam & PEDAL_SP
      assert _cp_bytes(CP) == _cp_bytes(CP_ref)
      return
    assert CP_SP.enableGasInterceptor and CP.openpilotLongitudinalControl and not CP.pcmCruise
    assert CP_SP.safetyParam & HyundaiSafetyFlagsSP.GAS_INTERCEPTOR
    assert bool(CP_SP.safetyParam & HyundaiSafetyFlagsSP.GAS_INTERCEPTOR_REMAPPED) == (expected is gi.REMAPPED_IDS)
    assert gi.get_interceptor_ids(CP_SP) is expected

  def test_pedal_and_opt_in_enables(self):
    _, CP_ref, _ = _get_ci(BASE_FINGERPRINT, None)
    _, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, 0x201: 6}, True)
    assert CP_SP.enableGasInterceptor
    assert CP.openpilotLongitudinalControl and not CP.pcmCruise
    assert CP_SP.safetyParam & HyundaiSafetyFlagsSP.GAS_INTERCEPTOR and CP_SP.safetyParam & HyundaiSafetyFlagsSP.NON_SCC
    # buttons-v3: no engage floor (as upstream Toyota with an interceptor); the launch limit is a throttle limit only
    assert CP.minEnableSpeed == -1.
    assert CP.autoResumeSng == CP_ref.autoResumeSng  # untouched
    assert not CP.alphaLongitudinalAvailable
    # stock HKG long flag must stay off: it would select the SCC TX allowlist in panda
    assert CP.safetyConfigs[0].safetyParam == CP_ref.safetyConfigs[0].safetyParam

  @pytest.mark.parametrize("pedal, ids", [(STD, gi.STANDARD_IDS), (REM, gi.REMAPPED_IDS)], ids=["standard", "remapped"])
  def test_runs_and_sends_only_pedal_long(self, pedal, ids):
    CarInterface, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, **pedal}, True)
    CI = CarInterface(CP, CP_SP)
    assert Bus.alt in CI.can_parsers and CI.can_parsers[Bus.alt].dbc_name == gi.GAS_INTERCEPTOR_DBC
    other = gi.REMAPPED_IDS if ids is gi.STANDARD_IDS else gi.STANDARD_IDS

    CC = structs.CarControl()
    CC.enabled = CC.latActive = CC.longActive = True
    CC.actuators.accel = 1.0
    CC_SP = structs.CarControlSP()
    sent = set()
    now = 0
    for _ in range(20):
      CI.update([])
      CI.CS.out.vEgo = 25.
      _, sends = CI.apply(CC.as_reader(), CC_SP, now)
      sent |= {addr for addr, _, _ in sends}
      now += int(DT_CTRL * 1e9)
    assert ids.command_addr in sent and other.command_addr not in sent
    # no SCC replacement / radar disable traffic
    assert not sent & {0x420, 0x421, 0x50A, 0x389, 0x4A2, 0x38D, 0x483, 0x7D0}


# *** pedal fault latch recovery: clear frame + escalation (FORK.md #14, route 11c) ***

def _sensor_frame_state(ids, gas: int, counter: int, state: int):
  dat = bytearray(_sensor_frame(ids, gas, counter)[1])
  dat[4] = ((state & 0xF) << 4) | (counter & 0xF)
  dat[5] = crc8_pedal(dat[:5])
  return ids.sensor_addr, bytes(dat)


def _cmd_fields(dat: bytes) -> tuple[int, int, int, int]:
  """-> (track A, track B, ENABLE, counter)"""
  return (dat[0] << 8) | dat[1], (dat[2] << 8) | dat[3], dat[4] >> 7, dat[4] & 0xF


class TestPedalFaultMonitor:
  """Policy unit: 100 Hz frames, send slot on even frames, gas > 0 while active."""
  def _run(self, states, active=True, gas=0.1):
    mon = gi.PedalFaultMonitor()
    clears, escalated = [], []
    for frame, st in enumerate(states):
      if mon.update(frame, active, st, frame % 2 == 0, gas):
        clears.append(frame)
      escalated.append(mon.escalated)
    return clears, escalated

  def test_no_fault_no_clear(self):
    clears, esc = self._run([0] * 1000)
    assert clears == [] and not any(esc)

  def test_fault_clears_rate_limited(self):
    # fault visible for 40 frames (state stale/sticky): clears only on send slots, >= holdoff apart
    clears, _ = self._run([0] * 10 + [3] * 40 + [0] * 50)
    assert clears == [10, 16, 22, 28, 34, 40, 46]
    assert all(c % 2 == 0 for c in clears)
    assert all(b - a >= gi.PEDAL_CLEAR_HOLDOFF_FRAMES for a, b in zip(clears, clears[1:], strict=False))
    # exactly one clear per 60 ms window
    for start in range(100):
      assert sum(start <= c < start + gi.PEDAL_CLEAR_HOLDOFF_FRAMES for c in clears) <= 1

  def test_fault_on_odd_frame_waits_for_send_slot(self):
    clears, _ = self._run([0] * 11 + [3] + [0] * 10)
    assert clears == []  # one-tick blip on a non-send frame, gone before the slot: nothing to clear
    clears, _ = self._run([0] * 11 + [3, 3] + [0] * 10)
    assert clears == [12]

  @pytest.mark.parametrize("state", [1, 2, 3, 4, 5, 6])
  def test_any_fault_state_is_cleared(self, state):
    clears, _ = self._run([0] * 4 + [state] + [0] * 10)
    assert clears == [4]

  def test_inactive_never_clears_or_escalates(self):
    clears, esc = self._run([3] * 500, active=False)
    assert clears == [] and not any(esc)

  def test_zero_gas_never_clears(self):
    # commanding gas 0 already sends the (clearing) zero frame; no substitution needed
    clears, _ = self._run([3] * 30, gas=0.)
    assert clears == []

  def test_escalates_on_persistent_fault_timeout(self):
    # time path in isolation: gas 0 -> no clear substitutions (the stream is already zero), fault stays anyway
    clears, esc = self._run([0] * 10 + [3] * 100, gas=0.)
    assert clears == []
    first = esc.index(True)
    assert first == 10 + gi.PEDAL_FAULT_TIMEOUT_FRAMES + 1  # strictly more than 0.5 s of continuous fault
    assert all(esc[first:])
    # 0.5 s exactly does not escalate
    _, esc = self._run([0] * 10 + [3] * (gi.PEDAL_FAULT_TIMEOUT_FRAMES + 1) + [0] * 100, gas=0.)
    assert not any(esc)

  def test_escalates_on_persistent_fault_while_clearing(self):
    # a fault the clears can't recover: one clear per 60 ms, the 9th lands 480 ms in -> count path fires (<= 0.5 s)
    clears, esc = self._run([0] * 10 + [3] * 100)
    first = esc.index(True)
    assert first == clears[gi.PEDAL_MAX_CLEARS] == 10 + gi.PEDAL_MAX_CLEARS * gi.PEDAL_CLEAR_HOLDOFF_FRAMES
    assert first - 10 <= gi.PEDAL_FAULT_TIMEOUT_FRAMES and all(esc[first:])

  def test_escalates_on_too_many_clears(self):
    # short blips (each cleared, never 0.5 s long) every 200 ms: 10 clears in 2 s -> 9th clear escalates
    states = ([3, 3] + [0] * 18) * 15
    clears, esc = self._run(states)
    first = esc.index(True)
    assert first == clears[gi.PEDAL_MAX_CLEARS]  # the (MAX+1)th clear
    assert len([c for c in clears if c <= first]) == gi.PEDAL_MAX_CLEARS + 1
    assert clears[gi.PEDAL_MAX_CLEARS] - clears[0] < gi.PEDAL_CLEAR_WINDOW_FRAMES

  def test_slow_blips_do_not_escalate(self):
    # 8 clears per 2 s is tolerated indefinitely (blip every 250 ms)
    clears, esc = self._run(([3, 3] + [0] * 23) * 40)
    assert len(clears) == 40 and not any(esc)

  def test_escalation_held_until_disengage_then_rearms(self):
    mon = gi.PedalFaultMonitor()
    for f in range(100):
      mon.update(f, True, 3, f % 2 == 0, 0.1)
    assert mon.escalated
    mon.update(100, True, 0, True, 0.1)
    assert mon.escalated  # recovery while still engaged doesn't silently re-arm
    mon.update(101, False, 0, False, 0.)
    assert not mon.escalated and mon.fault_start_frame is None and not mon.clear_frames


class TestPedalFaultClearEndToEnd:
  """Through the real call path: CarInterface.update (CarState parses 0x701 STATE) -> CarInterface.apply
  (CarController.create_gas_command) -> the 0x700 frames on the wire, and accFaulted back out of CarState."""
  def _setup(self, ids=gi.REMAPPED_IDS, pedal=REM):
    CarInterface, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, **pedal}, True)
    CI = CarInterface(CP, CP_SP)
    CC = structs.CarControl()
    CC.enabled = CC.latActive = CC.longActive = True
    CC.actuators.accel = 1.0
    return CI, CC.as_reader(), structs.CarControlSP(), ids

  def _drive(self, CI, CC, CC_SP, ids, states, v_ego=25.):
    t = 0
    out = []
    for i, st in enumerate(states):
      t += int(DT_CTRL * 1e9)
      ret, _ = CI.update([(t, [(*_sensor_frame_state(ids, 0, i, st), 0)])])
      CI.CS.out.vEgo = v_ego
      _, sends = CI.apply(CC, CC_SP, t)
      cmd = [dat for addr, dat, _ in sends if addr == ids.command_addr]
      out.append((cmd[0] if cmd else None, ret.accFaulted))
    return out

  @pytest.mark.parametrize("v_ego", [0., 2., 6.])
  def test_low_speed_commands_through_real_path(self, v_ego):
    # pause/resume may engage at a standstill: the CarController must command throttle there (no low-speed cut), but
    # never above the launch ceiling. Through CarInterface.apply -> 0x700 on the wire.
    CI, CC, CC_SP, ids = self._setup()
    out = self._drive(CI, CC, CC_SP, ids, [0] * 200, v_ego=v_ego)
    a = [_cmd_fields(d) for d, _ in out if d is not None]
    ceiling = float(np.interp(v_ego, gi.LOW_SPEED_MAX_GAS_BP, gi.LOW_SPEED_MAX_GAS_V))
    # accel 1.0 at 0-6 m/s: the speed-scheduled law (0.10-0.12 gain + hold) stays below the launch ceiling at every
    # speed here (with the 0 m/s hold anchor at 0), so a +1.0 request commands throttle and only stronger requests bind
    target = min(ceiling, gi.get_pedal_scale(v_ego) * 1.0 + gi.get_hold_command(v_ego))
    assert target < ceiling
    _, dc, _ = create_gas_interceptor_command(CANPacker(gi.GAS_INTERCEPTOR_DBC), target, 0)
    assert a[-1][2] == 1 and abs(a[-1][0] - ((dc[0] << 8) | dc[1])) <= 2, (v_ego, a[-1])
    assert all(x[0] <= ((dc[0] << 8) | dc[1]) + 2 for x in a)

  @pytest.mark.parametrize("accel", [0., -1., -2.])
  def test_standstill_zero_request_sends_zero_frame(self, accel):
    # Gas-only authority (no brake actuator): engaged at 0 m/s with a zero/negative request, the wire must carry the
    # all-zero ENABLE=0 frame, never the old 0.04 hold (which would be uncommanded motion at a standstill).
    CI, _, CC_SP, ids = self._setup()
    CC = structs.CarControl()
    CC.enabled = CC.latActive = CC.longActive = True
    CC.actuators.accel = accel
    out = self._drive(CI, CC.as_reader(), CC_SP, ids, [0] * 60, v_ego=0.)
    cmds = [_cmd_fields(d) for d, _ in out if d is not None]
    assert cmds and all(c[:3] == (0, 0, 0) for c in cmds)

  @pytest.mark.parametrize("pedal, ids", [(STD, gi.STANDARD_IDS), (REM, gi.REMAPPED_IDS)], ids=["standard", "remapped"])
  def test_clear_frame_on_fault(self, pedal, ids):
    CI, CC, CC_SP, ids = self._setup(ids, pedal)
    # 60 frames healthy (the engage ramp reaches the cap after 49 at 25 m/s), 20 faulted, 20 healthy
    out = self._drive(CI, CC, CC_SP, ids, [0] * 60 + [3] * 20 + [0] * 20)
    cmds = [(f, _cmd_fields(d)) for f, (d, _) in enumerate(out) if d is not None]
    assert all(f % 2 == 0 for f, _ in cmds) and len(cmds) == 50
    # counter continuous across clear frames
    assert all((b[1][3] - a[1][3]) % 16 == 1 for a, b in zip(cmds, cmds[1:], strict=False))
    zero = [f for f, c in cmds if c[2] == 0]
    assert zero == [60, 66, 72, 78]
    for f, (a, b, en, _) in cmds:
      if f in zero:
        assert (a, b, en) == (0, 0, 0)  # the firmware's clear frame: ENABLE=0, both tracks 0
      elif f >= 48:
        # commanding at the cap, also right after each clear frame (a clear doesn't restart the engage ramp)
        assert en == 1 and abs(a - 1218) <= 2
    assert not any(acc for _, acc in out)
    # every frame (incl. clears) has a valid pedal checksum
    assert all(d[5] == crc8_pedal(d[:5]) for d, _ in out if d is not None)

  def test_engage_ramps_then_lift_is_immediate(self):
    CI, CC, CC_SP, ids = self._setup()
    out = self._drive(CI, CC, CC_SP, ids, [0] * 60)
    a = [_cmd_fields(d)[0] for d, _ in out if d is not None]
    # 185 HAND-OVER: the engagement now starts at hold_cmd(25 m/s) instead of 0 (the seed; pre-185 the first slot was
    # one rate step above rest, which is what closed the throttle at the hand-over), and the jerk limit carries it on to
    # the cap - it is still a ramp, never a step to the cap in one frame (the old 12e/12f behaviour).
    # v_ego 25 m/s (from _drive): jerk limit 2.0 m/s^3 * 0.36 = 0.72/s.
    target = gi.get_pedal_command(1.0, 25.)
    g = min(target, gi.get_hold_command(25.), gi.get_personality_ceiling(25.))
    assert 0. < g < target                          # seeded at the hold: not 0, and not the cap either
    expect = []
    for k in range(60):
      g = min(target, g + gi.get_pedal_rate_up(25.) * DT_CTRL)
      if k % 2 == 0:
        _, d, _ = create_gas_interceptor_command(CANPacker(gi.GAS_INTERCEPTOR_DBC), g, 0)
        expect.append((d[0] << 8) | d[1])
    assert a == expect
    assert abs(a[-1] - 1218) <= 2
    # accel request drops to coast -> the very next frame is the zero frame
    CC2 = structs.CarControl()
    CC2.enabled = CC2.latActive = CC2.longActive = True
    CC2.actuators.accel = -2.0
    out = self._drive(CI, CC2.as_reader(), CC_SP, ids, [0] * 4)
    assert all(_cmd_fields(d)[:3] == (0, 0, 0) for d, _ in out if d is not None)

  def test_no_fault_unchanged(self):
    CI, CC, CC_SP, ids = self._setup()
    out = self._drive(CI, CC, CC_SP, ids, [0] * 300)
    cmds = [_cmd_fields(d) for d, _ in out if d is not None]
    assert len(cmds) == 150 and all(en == 1 for _, _, en, _ in cmds)
    assert not any(acc for _, acc in out)

  def test_persistent_fault_sets_acc_faulted(self):
    CI, CC, CC_SP, ids = self._setup()
    out = self._drive(CI, CC, CC_SP, ids, [0] * 10 + [3] * 80)
    acc = [a for _, a in out]
    first = acc.index(True)
    # the 9th clear (frame 10 + 8*6) latches escalation in the controller; the next CarState update reports it
    assert first == 10 + gi.PEDAL_MAX_CLEARS * gi.PEDAL_CLEAR_HOLDOFF_FRAMES + 1
    assert first - 10 <= gi.PEDAL_FAULT_TIMEOUT_FRAMES + 1
    assert all(acc[first:])

  def test_disengaged_never_clears(self):
    CI, _, CC_SP, ids = self._setup()
    CC = structs.CarControl()
    CC.enabled = CC.latActive = True  # lateral only
    out = self._drive(CI, CC.as_reader(), CC_SP, ids, [3] * 200)
    assert all(_cmd_fields(d)[:3] == (0, 0, 0) for d, _ in out if d is not None)
    assert not any(a for _, a in out)

  def test_no_interceptor_car_inert(self):
    CarInterface, CP, CP_SP = _get_ci(BASE_FINGERPRINT, None)
    CI = CarInterface(CP, CP_SP)
    assert not CP_SP.enableGasInterceptor
    CC = structs.CarControl()
    CC.enabled = CC.latActive = CC.longActive = True
    for i in range(50):
      CI.update([])
      CI.CS.interceptor_state = 3  # even a bogus state can't produce anything
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), i)
      assert not {a for a, _, _ in sends} & {0x200, 0x700}
    assert not CI.CS.pedal_fault_monitor.escalated and not CI.CS.pedal_fault_monitor.clear_frames


class TestLaunchRampIntegration:
  """0039: through the real CarInterface.apply path, the launch latch selects the fast ramp only from (near) rest."""
  def _make(self, accel=1.2):
    CarInterface, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, **REM}, True)
    CI = CarInterface(CP, CP_SP)
    CC = structs.CarControl()
    CC.enabled = CC.latActive = CC.longActive = True
    CC.actuators.accel = accel
    return CI, CC.as_reader(), structs.CarControlSP()

  def test_latch_sets_from_rest_and_clears_above_launch_speed(self):
    assert gi.LAUNCH_RAMP_V_MAX == 3.0
    CI, CC, CC_SP = self._make()
    t = 0
    seen = []
    for v in [0., 0., 1., 2., 3., 3.01, 5., 12., 18., 25., 2.9, 0.]:
      for _ in range(3):
        t += int(DT_CTRL * 1e9)
        CI.update([])
        CI.CS.out.vEgo = v
        CI.apply(CC, CC_SP, t)
        seen.append((v, CI.CC.gas_launching))
    # a positive request at v <= 3 m/s latches; above it (rolling re-engagement) it never does
    assert all(l for v, l in seen if v <= gi.LAUNCH_RAMP_V_MAX), seen
    assert not any(l for v, l in seen if v > gi.LAUNCH_RAMP_V_MAX), seen

  def test_latch_clears_on_non_positive_request(self):
    CI, CC, CC_SP = self._make()
    t = 0
    for _ in range(6):                       # positive at rest -> latched
      t += int(DT_CTRL * 1e9)
      CI.update([]); CI.CS.out.vEgo = 0.; CI.apply(CC, CC_SP, t)
    assert CI.CC.gas_launching
    cc_coast = structs.CarControl()
    cc_coast.enabled = cc_coast.latActive = cc_coast.longActive = True
    cc_coast.actuators.accel = -2.0
    t += int(DT_CTRL * 1e9)
    CI.update([]); CI.CS.out.vEgo = 0.; CI.apply(cc_coast.as_reader(), CC_SP, t)
    assert not CI.CC.gas_launching

  def test_standstill_launch_reaches_authority_fast(self):
    # real path at v=0: the command must reach 0.05 pedal within the first 5 send slots and 0.10 within 9, and never
    # exceed the unchanged 0.12 rest ceiling. Pre-0039 the same law needed 3x as long (0.05 @ 0.26 s, 0.10 @ 0.52 s);
    # here 0.05 @ ~0.10 s, 0.10 @ ~0.18 s. Raw mapping (DBC, bench-pinned): raw = 465 + frac * 2151.
    CI, CC, CC_SP = self._make(accel=1.2)
    t, slots = 0, []
    for i in range(80):
      t += int(DT_CTRL * 1e9)
      CI.update([])
      CI.CS.out.vEgo = 0.
      _, sends = CI.apply(CC, CC_SP, t)
      cmd = [d for a, d, _ in sends if a == gi.REMAPPED_IDS.command_addr]
      if cmd:
        slots.append((cmd[0][0] << 8) | cmd[0][1])
    assert len(slots) >= 11
    assert slots[4] >= 573 - 6, slots[:6]       # 0.05 pedal by the 5th send slot (~0.10 s)
    assert slots[8] >= 680 - 6, slots[:10]      # 0.10 pedal by the 9th send slot (~0.18 s)
    assert max(slots) <= 465 + 0.12 * 2151 + 3, max(slots)  # never above the 0.12 rest ceiling


class TestNoClu11InPedalMode:
  """Root-cause fix for the pedal SCE faults: openpilot never transmits CLU11 (0x4F1) in gas-interceptor mode. Our CLU11
  shares the ID with the cluster's own 50 Hz CLU11; on routes 11c and 123 every commanded SCE onset followed one of our
  CLU11 frames by 3-17 ms. The factory cruise is locked out through its MAIN lamp instead (TestFactoryMainLockout)."""
  def _sends(self, pedal: dict | None, n: int = 400) -> list[tuple[int, list]]:
    fp = BASE_FINGERPRINT if pedal is None else {**BASE_FINGERPRINT, **pedal}
    CarInterface, CP, CP_SP = _get_ci(fp, None if pedal is None else True)
    CI = CarInterface(CP, CP_SP)
    out = []
    for i in range(n):
      CC = structs.CarControl()
      # every combination openpilot could ask for, incl. cancel + resume requests and both engagement states
      CC.cruiseControl.cancel = (i // 50) % 2 == 0
      CC.cruiseControl.resume = (i // 25) % 2 == 0
      CC.enabled = CC.latActive = CC.longActive = (i // 100) % 2 == 0
      CI.update([])
      CI.CS.out.vEgo = 25.
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), i * int(DT_CTRL * 1e9))
      out.append((i, sends))
    return out

  @pytest.mark.parametrize("pedal", [STD, REM], ids=["standard", "remapped"])
  def test_zero_clu11_frames(self, pedal):
    sent = [i for i, sends in self._sends(pedal) if any(a == 0x4F1 for a, _, _ in sends)]
    assert sent == []

  def test_non_interceptor_cancel_unchanged(self):
    # stock (pcmCruise) cars keep sending CANCEL after the 10-frame delay
    CarInterface, CP, CP_SP = _get_ci(BASE_FINGERPRINT, None)
    CI = CarInterface(CP, CP_SP)
    CC = structs.CarControl()
    CC.cruiseControl.cancel = True
    frames = []
    for i in range(100):
      CI.update([])
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), i)
      if any(a == 0x4F1 for a, _, _ in sends):
        frames.append(i)
    assert frames == list(range(10, 100))


# *** CarState through the real CarInterface.update path: factory-cruise lockout + pause/resume button ***

PK = CANPacker("hyundai_can_generated")


class _Car:
  """Drives CarInterface.update with EMS16 / TCS13 / CLU11 / pedal sensor frames. One step = one 50 Hz CLU11 sample
  = two 100 Hz CarState updates (CLU11 rides on the first)."""
  def __init__(self):
    CarInterface, self.CP, self.CP_SP = _get_ci({**BASE_FINGERPRINT, **REM}, True)
    self.CI = CarInterface(self.CP, self.CP_SP)
    self.t = 0
    self.i = 0
    self.engaged = False

  def step(self, btn=0, brake=False, gas=False, main=False, active=False):
    rets = []
    for sub in range(2):
      self.t += int(DT_CTRL * 1e9)
      frames = [PK.make_can_msg("EMS16", 0, {"CRUISE_LAMP_M": main, "CRUISE_LAMP_S": active, "AliveCounter": self.i % 4}),
                PK.make_can_msg("TCS13", 0, {"DriverOverride": 2 if brake else 0, "AliveCounterTCS": self.i % 8}),
                _sensor_frame(gi.REMAPPED_IDS, 2000 if gas else 0, self.i) + (0,)]
      if sub == 0:
        frames.append(PK.make_can_msg("CLU11", 0, {"CF_Clu_CruiseSwState": btn}))
      self.i += 1
      # what the CarController stored on the previous frame (CarControl.enabled): the state before this sample
      self.CI.CS.pedal_long_engaged = self.engaged
      ret, _ = self.CI.update([(self.t, [(a, d, b) for a, d, b in frames])])
      rets.append(ret)
    return rets

  def run(self, n, **kw):
    out = []
    for _ in range(n):
      out += self.step(**kw)
    return out


def _types(rets, attr="buttonEvents"):
  return [(str(b.type), b.pressed) for r in rets for b in getattr(r, attr)]


def _enables(rets):
  return sum(r.buttonEnable for r in rets)


class TestFactoryMainLockout:
  def test_main_armed_is_non_adaptive_lockout(self):
    # available stays True (MADS lateral never follows the factory MAIN); MAIN armed -> nonAdaptive -> wrongCruiseMode
    car = _Car()
    rets = car.run(5)[2:]
    assert all(r.cruiseState.available and not r.cruiseState.nonAdaptive for r in rets)
    rets = car.run(5, main=True)[1:]
    assert all(r.cruiseState.available and r.cruiseState.nonAdaptive for r in rets)
    rets = car.run(5, main=True, active=True)[1:]
    assert all(r.cruiseState.nonAdaptive and r.cruiseState.enabled for r in rets)
    rets = car.run(5)[1:]
    assert all(r.cruiseState.available and not r.cruiseState.nonAdaptive for r in rets)

  def test_no_engage_while_main_armed(self):
    car = _Car()
    car.run(5, main=True)
    for btn in (1, 2, 4):
      rets = car.run(5, btn=btn, main=True) + car.run(10, main=True)
      assert _enables(rets) == 0, btn

  def test_no_pedal_car_keeps_main_semantics(self):
    # feature off: cruiseState.available stays = CRUISE_LAMP_M (stock non-SCC behaviour)
    CarInterface, CP, CP_SP = _get_ci(BASE_FINGERPRINT, None)
    CI = CarInterface(CP, CP_SP)
    t = 0
    for main in (True, False, True):
      for _ in range(3):
        t += 10_000_000
        ret, _ = CI.update([(t, [PK.make_can_msg("EMS16", 0, {"CRUISE_LAMP_M": main})])])
      assert ret.cruiseState.available == main


class TestFactoryCancelGiveUp:
  """openpilot side of panda's timed factory-cruise CANCEL: if CRUISE_LAMP_S rose while long was engaged and is still on
  after panda's 2 s window (+0.5 s), CarState.accFaulted -> audible immediate disable; never otherwise."""
  def test_window_matches_panda(self):
    from opendbc.sunnypilot.car.hyundai.carstate_ext import FACTORY_CANCEL_GIVE_UP_FRAMES
    window_us = _c_define(HYUNDAI_COMMON_H, "HYUNDAI_FC_CANCEL_WINDOW_US")
    assert FACTORY_CANCEL_GIVE_UP_FRAMES * DT_CTRL * 1e6 > window_us
    assert FACTORY_CANCEL_GIVE_UP_FRAMES * DT_CTRL * 1e6 <= window_us + 1e6  # alert within 1 s of panda giving up

  def _rise_while_engaged(self):
    car = _Car()
    car.run(10)
    car.engaged = True
    return car

  def test_cancel_lands_no_fault(self):
    car = self._rise_while_engaged()
    rets = car.run(50, main=True, active=True)   # 1 s on, then the cancel lands
    car.engaged = False
    rets += car.run(200, main=True)
    assert not any(r.accFaulted for r in rets)

  def test_cancel_fails_faults_after_window(self):
    car = self._rise_while_engaged()
    rets = car.run(120, main=True, active=True)  # 2.4 s
    assert not any(r.accFaulted for r in rets)
    car.engaged = False                          # (the lockout disengaged openpilot right away)
    rets = car.run(20, main=True, active=True)   # -> 2.8 s
    assert rets[-1].accFaulted
    # held while the factory cruise stays on, cleared once it is off
    assert all(r.accFaulted for r in car.run(50, main=True, active=True))
    rets = car.run(5, main=True)
    assert not rets[-1].accFaulted

  def test_not_engaged_never_faults(self):
    # the driver using the factory cruise himself (openpilot long off): panda doesn't cancel, openpilot never faults
    car = _Car()
    rets = car.run(10) + car.run(300, main=True, active=True)
    assert not any(r.accFaulted for r in rets)

  def test_main_only_never_faults(self):
    car = self._rise_while_engaged()
    rets = car.run(300, main=True)
    assert not any(r.accFaulted for r in rets)


class TestPauseResumeButton:
  def _disengaged_after_brake(self):
    car = _Car()
    car.run(10)
    car.engaged = True
    car.run(5, brake=True)  # brake: openpilot disengages (pedalPressed); panda clears controls_allowed
    car.engaged = False
    return car

  def test_constant_matches_panda(self):
    assert pr.PAUSE_RELEASE_SAMPLES == _c_define(HYUNDAI_COMMON_H, "HYUNDAI_PAUSE_RELEASE_SAMPLES")

  def test_no_auto_resume_after_brake(self):
    # brake released, then 20 s of normal driving without a button press: never an engage request
    car = self._disengaged_after_brake()
    rets = car.run(1000)
    assert _enables(rets) == 0
    assert not any(t[0] == "resumeCruise" for t in _types(rets))

  def test_resume_after_brake(self):
    car = self._disengaged_after_brake()
    car.run(5)
    held = car.run(5, btn=4)
    assert _enables(held) == 0 and _types(held) == []  # no cancel, nothing while held
    rel = car.run(5)
    # exactly one engage request, on the 3rd released CLU11 sample, carried by resumeCruise
    assert _enables(rel) == 1 and rel[2 * (pr.PAUSE_RELEASE_SAMPLES - 1)].buttonEnable
    assert _types(rel) == [("resumeCruise", True), ("resumeCruise", False)]

  def test_press_while_engaged_disengages(self):
    car = _Car()
    car.run(10)
    car.engaged = True
    rets = car.run(5, btn=4)
    assert _types(rets) == [("cancel", True)]
    car.engaged = False  # openpilot disengaged on buttonCancel
    rets = car.run(10)
    assert _types(rets) == [("cancel", False)] and _enables(rets) == 0

  @pytest.mark.parametrize("bounce", [1, 2])
  def test_bounce_in_disengage_press_never_resumes(self, bounce):
    car = _Car()
    car.run(10)
    car.engaged = True
    rets = car.run(3, btn=4)
    car.engaged = False
    rets += car.run(bounce) + car.run(3, btn=4) + car.run(20)
    assert _enables(rets) == 0 and not any(t[0] == "resumeCruise" for t in _types(rets))

  def test_press_while_brake_held(self):
    car = self._disengaged_after_brake()
    rets = car.run(5, btn=4, brake=True) + car.run(20, brake=True)
    assert _enables(rets) == 0

  def test_press_held_across_brake_release(self):
    car = self._disengaged_after_brake()
    rets = car.run(5, btn=4, brake=True) + car.run(5, btn=4) + car.run(20)
    assert _enables(rets) == 0

  def test_brake_tap_during_press(self):
    car = self._disengaged_after_brake()
    car.run(5)
    rets = car.run(3, btn=4) + car.run(1, btn=4, brake=True) + car.run(3, btn=4) + car.run(20)
    assert _enables(rets) == 0

  def test_gas_pressed(self):
    # route 00000128 @2152.9 / 2154.2 / 2155.7: three pause/resume presses with the foot on the gas, all refused.
    # Gas no longer blocks the resume: it engages into override (same as SET with gas)
    car = self._disengaged_after_brake()
    car.run(5)
    rets = car.run(5, btn=4, gas=True) + car.run(5, gas=True)
    assert _enables(rets) == 1
    car = self._disengaged_after_brake()
    car.run(5)
    rets = car.run(3, btn=4) + car.run(1, btn=4, gas=True) + car.run(5)
    assert _enables(rets) == 1

  def test_resume_after_down_press(self):
    # route 00000128 @138.3 / 139.2 shape: a down (SET) press, then pause/resume. The down press no longer engages (nor
    # leaves a panda grant); the pause press is a resume and engages (panda grants it too: lockstep test)
    car = _Car()
    car.run(10)
    rets = car.run(5, btn=2) + car.run(40)
    assert _enables(rets) == 0
    rets = car.run(5, btn=4) + car.run(5)
    assert _enables(rets) == 1

  @pytest.mark.parametrize("btn", [1, 2], ids=["RES", "SET"])
  def test_up_down_never_engage(self, btn):
    # buttons-v3: the up/down arrows only change the set speed. No press of them ever produces buttonEnable: short, long
    # (> 0.5 s), held across a brake release, with gas, before or after a set speed exists
    car = self._disengaged_after_brake()
    rets = car.run(5, btn=btn, brake=True) + car.run(5, btn=btn) + car.run(20)
    rets += car.run(5, btn=btn) + car.run(10)            # short
    rets += car.run(60, btn=btn) + car.run(10)           # long (1.2 s)
    rets += car.run(5, btn=btn, gas=True) + car.run(10, gas=True)
    assert _enables(rets) == 0
    # they still produce their set-speed button events
    assert ("accelCruise" if btn == 1 else "decelCruise") in {t for t, _ in _types(rets)}
    # pause/resume afterwards engages
    rets = car.run(5, btn=4) + car.run(5)
    assert _enables(rets) == 1

  @pytest.mark.parametrize("btn", [1, 2], ids=["RES", "SET"])
  def test_up_down_while_engaged_no_cancel(self, btn):
    car = _Car()
    car.run(10)
    car.engaged = True
    rets = car.run(60, btn=btn) + car.run(10)
    assert not any(t == "cancel" for t, _ in _types(rets))

  def test_inert_without_interceptor(self):
    # feature off: CF_Clu_CruiseSwState 4 stays a plain cancel, never resumeCruise
    CarInterface, CP, CP_SP = _get_ci(BASE_FINGERPRINT, None)
    CI = CarInterface(CP, CP_SP)
    t, types = 0, []
    for btn in [0] * 5 + [4] * 5 + [0] * 10:
      t += 10_000_000
      ret, _ = CI.update([(t, [PK.make_can_msg("CLU11", 0, {"CF_Clu_CruiseSwState": btn})])])
      types += [str(b.type) for b in ret.buttonEvents]
      assert not ret.buttonEnable
    assert types == ["cancel", "cancel"]


class TestPandaLockstep:
  """Randomized: the car-side tracker (CarState buttonEnable) and panda safety (controls_allowed grants) must agree on
  every engagement, sample for sample. Either one granting alone would be a divergence. buttons-v3: up/down (1/2) are in
  the stimulus and must never produce a grant on either side; every grant is a pause/resume (4) release. 0096: the panda
  gets openpilot's engagement from the heartbeat, at pandad's real 10 Hz, and a press that starts while it says engaged
  must never grant."""
  @pytest.mark.parametrize("seed", range(6))
  def test_grants_agree(self, seed):
    from opendbc.car.structs import CarParams
    from opendbc.safety.tests.libsafety import libsafety_py
    from opendbc.safety.tests.common import CANPackerSafety
    rng = np.random.default_rng(seed)
    safety = libsafety_py.libsafety
    safety.set_current_safety_param_sp(int(HyundaiSafetyFlagsSP.NON_SCC | PEDAL_SP))
    safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0)
    safety.init_tests()
    spk = CANPackerSafety("hyundai_can_generated")
    ppk = CANPackerSafety(gi.GAS_INTERCEPTOR_DBC)

    def prx(name, vals, packer=spk, fix=None):
      # upstream removed make_can_msg_safety(fix_checksum=) (#3828): pack, apply the same fix, wrap
      addr, dat, bus = packer.make_can_msg(name, 0, vals)
      if fix is not None:
        addr, dat, bus = fix((addr, dat, bus))
      assert safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))

    car = _Car()
    btn, brake, gas, main = 0, False, False, False
    grants_panda, grants_car, trace = [], [], []
    pause_rel, pause_started_engaged = pr.PAUSE_RELEASE_SAMPLES, False  # shadow of the press boundaries
    pause_started_hb, off_presses, hb = False, 0, False
    safety.safety_heartbeat(False)
    for k in range(9000):
      # one pass = one CLU11 sample (20 ms); pandad's heartbeat every 5th, so it trails openpilot by up to 100 ms
      safety.set_timer(1_000_000 + k * 20_000)
      if k % 5 == 0:
        hb = car.engaged
        safety.safety_heartbeat(hb)
      if rng.random() < 0.15:
        btn = int(rng.choice([0, 0, 0, 1, 2, 4, 4, 4]))
      brake = bool(rng.random() < 0.06) if rng.random() < 0.3 else brake
      gas = bool(rng.random() < 0.04) if rng.random() < 0.3 else gas
      main = bool(rng.random() < 0.3) if rng.random() < 0.01 else main
      # panda: same signals, pedal/brake/EMS16 before the CLU11 sample (as CarState sees them in the same update)
      before = safety.get_controls_allowed()
      safety.set_controls_allowed(car.engaged)
      prx("WHL_SPD11", {"WHL_SPD_FL": 15., "WHL_SPD_RR": 15., "WHL_SPD_AliveCounter_LSB": k % 4,
                        "WHL_SPD_AliveCounter_MSB": (k % 16) >> 2}, fix=_hyundai_checksum)
      prx("TCS13", {"DriverOverride": 2 if brake else 0, "AliveCounterTCS": k % 8}, fix=_hyundai_checksum)
      prx("EMS16", {"CRUISE_LAMP_M": main, "AliveCounter": k % 4}, fix=_hyundai_checksum)
      prx(gi.REMAPPED_IDS.sensor_msg, {"INTERCEPTOR_GAS": 2000 if gas else 0, "INTERCEPTOR_GAS2": 2000 if gas else 0,
                                       "PEDAL_COUNTER": k & 0xF}, packer=ppk, fix=_pedal_crc)
      mid = safety.get_controls_allowed()
      safety.safety_rx_hook(spk.make_can_msg_safety("CLU11", 0, {"CF_Clu_CruiseSwState": btn, "CF_Clu_AliveCnt1": k % 16}))
      after = safety.get_controls_allowed()
      if btn == 4:
        if pause_rel >= pr.PAUSE_RELEASE_SAMPLES:
          pause_started_engaged = car.engaged
          pause_started_hb = car.engaged and hb
          off_presses += pause_started_hb
        pause_rel = 0
      elif btn != 0:
        pause_rel = pr.PAUSE_RELEASE_SAMPLES
      elif pause_rel < pr.PAUSE_RELEASE_SAMPLES:
        pause_rel += 1
      if after and not mid:
        # a panda-only grant is allowed ONLY on the debounced release of a press that began in the first 100 ms of an
        # engagement, before the heartbeat could say so (openpilot stays off, the heartbeat clears the unused permission)
        grants_panda.append((k, btn == 0 and pause_rel == pr.PAUSE_RELEASE_SAMPLES and pause_started_engaged))
        # every panda grant, taken or not, is a pause/resume release (never an up/down edge) ...
        assert btn == 0 and pause_rel == pr.PAUSE_RELEASE_SAMPLES, trace[-25:]
        # ... and never the release of an OFF press the panda could know about (0096)
        assert not pause_started_hb, trace[-25:]
      was_engaged = car.engaged
      rets = car.step(btn=btn, brake=brake, gas=gas, main=main)
      # an engage request only counts while disengaged (re-pressing SET while engaged is a set-speed change)
      if any(r.buttonEnable for r in rets) and not was_engaged:
        grants_car.append(k)
        # every openpilot engage request is carried by resumeCruise (never accelCruise / decelCruise)
        assert any(t == "resumeCruise" for t, _ in _types(rets)), trace[-25:]
      trace.append((k, btn, brake, gas, main, was_engaged, mid, after))
      # openpilot follows its own engage requests; brake disengages (pedalPressed), cancel/MAIN disengage
      if any(r.buttonEnable for r in rets) and not brake and not main:
        car.engaged = True
      if brake or main or any(str(b.type) == "cancel" and b.pressed for r in rets for b in r.buttonEvents):
        car.engaged = False
      del before
    assert len(grants_car) > 10, "fuzz never exercised an engagement"
    panda_k = {k for k, _ in grants_panda}
    benign = {k for k, ok in grants_panda if ok}
    # 1. every openpilot engagement coincides with a panda grant on the same sample (never engaged-but-refused)
    # 2. every panda grant openpilot didn't take is the release of a disengage press the heartbeat had not reported yet
    bad = sorted((set(grants_car) - panda_k) | (panda_k - set(grants_car) - benign))
    first = bad[0] if bad else None
    assert not bad, "\n".join(str(t) for t in trace if first - 25 <= t[0] <= first)
    assert off_presses > 10, "fuzz never exercised an OFF press"

  @pytest.mark.parametrize("seed", range(6))
  def test_never_engaged_while_the_panda_refuses(self, seed):
    """0096, closer to the car: the panda keeps its own controls_allowed (1 Hz heartbeat check included), heartbeats come 80-140 ms
    apart, and openpilot also switches ITSELF off (controls mismatch, soft disable, door: nothing the panda sees), often right before
    a press. Whatever the timing: an openpilot that engaged on a press has the panda's permission.
    FAIL-BEFORE: a press that starts within 0.1 s after openpilot switched itself off is an OFF for the panda (its last heartbeat said
    engaged); the tracker took it for a resume and engaged alone: gas and brakes refused until the mismatch check 2 s later."""
    from opendbc.car.structs import CarParams
    from opendbc.safety.tests.libsafety import libsafety_py
    from opendbc.safety.tests.common import CANPackerSafety
    rng = np.random.default_rng(1000 + seed)
    safety = libsafety_py.libsafety
    safety.set_current_safety_param_sp(int(HyundaiSafetyFlagsSP.NON_SCC | PEDAL_SP))
    safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0)
    safety.init_tests()
    spk = CANPackerSafety("hyundai_can_generated")
    ppk = CANPackerSafety(gi.GAS_INTERCEPTOR_DBC)
    car = _Car()
    btn, left, brake, next_hb = 0, 25, False, 0
    engages = self_off = race = 0
    off_at = -1000
    trace = []
    safety.safety_heartbeat(False)
    for k in range(12000):                                   # one pass = one CLU11 sample (20 ms), 4 min
      safety.set_timer(1_000_000 + k * 20_000)
      if k >= next_hb:
        safety.safety_heartbeat(car.engaged)
        next_hb = k + int(rng.integers(4, 8))
      if k % 50 == 0:
        safety.safety_heartbeat_check()
      if car.engaged and rng.random() < 0.03:                # openpilot switches itself off
        car.engaged, off_at = False, k
        self_off += 1
        if btn == 0 and rng.random() < 0.7:
          left = int(rng.integers(0, 12))                    # ... and the next press starts within 0.24 s
      if left <= 0:                                          # press (40-240 ms), then a pause of 60 ms to 2 s
        btn = 4 if btn == 0 else 0
        left = int(rng.integers(2, 13)) if btn == 4 else int(rng.choice([3, 4, 5, 8, 12, 30, 100]))
        race += btn == 4 and k - off_at < 7
      left -= 1
      brake = rng.random() < 0.5 if brake else rng.random() < 0.01
      for name, vals in (("WHL_SPD11", {"WHL_SPD_FL": 15., "WHL_SPD_RR": 15., "WHL_SPD_AliveCounter_LSB": k % 4, "WHL_SPD_AliveCounter_MSB": (k % 16) >> 2}),
                         ("TCS13", {"DriverOverride": 2 if brake else 0, "AliveCounterTCS": k % 8}), ("EMS16", {"AliveCounter": k % 4})):
        addr, dat, bus = spk.make_can_msg(name, 0, vals)
        assert safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
      addr, dat, bus = _pedal_crc(ppk.make_can_msg(gi.REMAPPED_IDS.sensor_msg, 0, {"PEDAL_COUNTER": k & 0xF}))
      assert safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
      safety.safety_rx_hook(spk.make_can_msg_safety("CLU11", 0, {"CF_Clu_CruiseSwState": btn, "CF_Clu_AliveCnt1": k % 16}))
      was_engaged = car.engaged
      rets = car.step(btn=btn, brake=brake)
      if any(r.buttonEnable for r in rets) and not was_engaged and not brake:
        car.engaged = True
        engages += 1
      if brake or any(str(b.type) == "cancel" and b.pressed for r in rets for b in r.buttonEvents):
        car.engaged = False
      trace.append((k, btn, brake, was_engaged, car.engaged, safety.get_controls_allowed(), k - off_at))
      assert safety.get_controls_allowed() or not car.engaged, "\n".join(str(t) for t in trace[-30:])
    assert engages > 50 and self_off > 30 and race > 10, (engages, self_off, race)


class TestPressAfterSelfDisengage:
  """the tracker's half of 0096: a press right after openpilot switched itself off does nothing, any other press is what it was"""
  NO, PRESS = [pr.NO_BUTTON], [pr.PAUSE_BUTTON]

  @staticmethod
  def _run(tracker, frames, samples, engaged=False, brake=False, main=False):
    """`frames` 100 Hz frames with a CLU11 sample on every other one; the event types"""
    out = []
    for i in range(frames):
      out += [str(e.type) for e in tracker.update(samples if i % 2 == 0 else [], engaged, brake, False, main) if e.pressed]
    return out

  def _press(self, tracker, **kw):
    return self._run(tracker, 8, self.PRESS, **kw) + self._run(tracker, 8, self.NO, **kw)

  def test_constants(self):
    lag_us = _c_define(HYUNDAI_COMMON_H, "HYUNDAI_PAUSE_HEARTBEAT_LAG_US")
    assert pr.SHARED_CUT_FRAMES * DT_CTRL * 1e6 == pytest.approx(lag_us)
    assert pr.HEARTBEAT_LAG_FRAMES * DT_CTRL * 1e6 < lag_us     # so a disengagement the panda saw never has to wait

  def test_first_press_ever_resumes(self):
    assert self._press(pr.PauseResumeTracker()) == ["resumeCruise"]

  @pytest.mark.parametrize("wait", [1, 2, 6, 10, 13, 14, 15, 16, 30])
  def test_press_after_openpilot_switched_itself_off(self, wait):
    t = pr.PauseResumeTracker()
    assert self._run(t, 200, self.NO, engaged=True) == []
    assert self._run(t, wait, self.NO) == []                  # `wait` frames disengaged, then the press
    assert self._press(t) == (["resumeCruise"] if wait + 1 >= pr.HEARTBEAT_LAG_FRAMES else [])
    if wait + 1 >= pr.HEARTBEAT_LAG_FRAMES:
      assert self._press(t) == [], "a press right after the resume grant, with no engaged heartbeat yet, waits"
    assert self._press(t) == ["resumeCruise"], "a later press resumes"

  @pytest.mark.parametrize("wait", [1, 6, 14, 30])
  def test_press_right_after_a_brake_tap_or_main(self, wait):
    for cut in ("brake", "main"):
      t = pr.PauseResumeTracker()
      self._run(t, 200, self.NO, engaged=True)
      self._run(t, 2, self.NO, engaged=True, **{cut: True})   # openpilot follows two frames later
      self._run(t, 1, self.NO, **{cut: True})
      self._run(t, wait, self.NO)
      assert self._press(t) == ["resumeCruise"], (cut, wait)

  @pytest.mark.parametrize("gap", [6, 8, 12, 20, 60])
  def test_quick_off_on_double_press(self, gap):
    t = pr.PauseResumeTracker()
    self._run(t, 200, self.NO, engaged=True)
    assert self._run(t, 2, self.PRESS, engaged=True) == ["cancel"]
    self._run(t, 2, self.PRESS)
    self._run(t, gap, self.NO)
    assert self._press(t) == ["resumeCruise"]

  def test_old_brake_tap_is_no_excuse(self):
    # the brake 0.5 s before, openpilot engaged again since, then off by itself: the panda knows nothing of that
    t = pr.PauseResumeTracker()
    self._run(t, 10, self.NO, brake=True)
    self._run(t, 50, self.NO, engaged=True)
    self._run(t, 4, self.NO)
    assert self._press(t) == []

  def test_engaged_a_moment_ago_then_off_by_itself(self):
    # the resume press itself is no "cut the panda saw": it granted
    t = pr.PauseResumeTracker()
    self._run(t, 50, self.NO)
    assert self._press(t) == ["resumeCruise"]
    self._run(t, 4, self.NO, engaged=True)
    self._run(t, 4, self.NO)
    assert self._press(t) == []


def _hyundai_checksum(msg):
  # 0064: upstream c9f9841e deleted test_hyundai.checksum (#3828): its CANPacker now fills the WHL_SPD11 / TCS13 /
  # EMS16 checksums itself (upstream's own Hyundai safety tests rely on it), after any explicit counter value
  return msg


def _pedal_crc(msg):
  addr, dat, bus = msg
  dat = bytearray(dat)
  dat[5] = crc8_pedal(dat[:5])
  return addr, dat, bus


# *** fork: FCA11 long braking (HyundaiFca11Brake) through the real CarController path ***

def _get_ci_fca11(fca11: str | None, pedal=STD):
  """CarInterface with the pedal armed and the FCA11 toggle as given (str or None)."""
  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = {**BASE_FINGERPRINT, **pedal}
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  params_list: list = [{"HyundaiGasInterceptor": True}]
  if fca11 is not None:
    params_list.append({"HyundaiFca11Brake": fca11})
  setup_interfaces(CarInterface, CP, CP_SP, params_list)
  return CarInterface, CP, CP_SP


def _fca11_cam_frame(alive=5, warn=0):
  from opendbc.sunnypilot.car.hyundai.fca11_long import build_fca11_frame, Fca11MirrorFrame  # noqa: F401
  from opendbc.car.hyundai.hyundaican import hyundai_checksum
  b = bytearray(8)
  def setb(start, length, val):
    for i in range(length):
      pos = start + i
      b[pos // 8] |= ((int(val) >> i) & 1) << (pos % 8)
  setb(3, 2, warn)
  setb(18, 2, 2)      # FCA_Status
  setb(22, 3, 1)      # FCA_DrvSetStatus
  setb(35, 4, alive)
  setb(39, 9, 255)
  setb(48, 8, 254)
  b[4] |= 0x80        # undefined byte4 bit7 (always 1 on this car)
  b[7] = hyundai_checksum(bytes(b[:7]))
  return bytes(b)


class _Fca11CS:
  """Minimal CarState double for GasInterceptorCarController.create_gas_command."""
  def __init__(self, v_ego=20., cam=None, now=0, state=0, gear=None, brake=False, gas=False):
    self.out = structs.CarState()
    self.out.vEgo = v_ego
    self.out.gearShifter = structs.CarState.GearShifter.drive if gear is None else gear
    self.out.brakePressed = brake
    self.out.gasPressed = gas
    self.interceptor_state = state
    self.fca11_cam_frame = cam
    self.fca11_now_nanos = now
    self.fca11_lead_closing = False
    self.pedal_long_engaged = True
    self.pedal_fault_monitor = gi.PedalFaultMonitor()

  def __getattr__(self, name):
    # anything the controller reads that isn't set above (is_metric, etc.)
    if name == "is_metric":
      return False
    raise AttributeError(name)


class TestFca11LongControllerIntegration:
  """Hard-zeroed gas while braking + the 0x38D mirror frame on the wire, through create_gas_command."""

  def _cc(self, accel, long_active=True):
    cc = structs.CarControl()
    cc.enabled = cc.latActive = cc.longActive = long_active
    cc.actuators.accel = accel
    return cc.as_reader()

  def _ccr(self):
    CarInterface, CP, CP_SP = _get_ci_fca11("1")
    return CarInterface(CP, CP_SP), CP_SP

  def test_toggle_off_never_sends_fca11_and_keeps_pedal(self):
    CarInterface, CP, CP_SP = _get_ci_fca11("0")
    CI = CarInterface(CP, CP_SP)
    cs = _Fca11CS(cam=(0, _fca11_cam_frame()))
    sends = CI.CC.create_gas_command(self._cc(-2.0), cs, 0, 0)
    assert not any(addr == 0x38D for addr, _dat, _src in sends)
    # pedal still commanded at a positive accel (even frame = a send slot)
    sends = CI.CC.create_gas_command(self._cc(1.0), cs, 2, 0)
    assert any(addr == 0x200 for addr, _dat, _src in sends)

  def test_braking_zeroes_gas_and_sends_mirror(self):
    CI, CP_SP = self._ccr()
    cs = _Fca11CS(cam=(0, _fca11_cam_frame(alive=5)))
    # first get the pedal commanding
    for f in range(2, 120, 2):
      CI.CC.create_gas_command(self._cc(1.5), cs, f, 0)
    assert CI.CC.gas > 0.
    # now brake: gas must be exactly zero from THIS frame on, and the 0x38D stream must follow (the law climbs from 0)
    fca = []
    for f in range(120, 200, 2):
      sends = CI.CC.create_gas_command(self._cc(-2.0), cs, f, 0)
      assert CI.CC.gas == 0.
      n = [d for a, d, _ in sends if a == 0x38D]
      assert len(n) == (1 if fca or n else 0)                 # once it brakes: one 0x38D on every send slot, never two
      assert sum(1 for a, _, _ in sends if a == 0x200) == 1   # pedal stream keeps flowing (a zero frame)
      fca += n
    assert len(fca) > 30

  def test_no_mirror_without_fresh_camera(self):
    def fca(cam, now):
      CI, _ = self._ccr()
      out = []
      for f in range(0, 80, 2):
        out += [d for a, d, _ in CI.CC.create_gas_command(self._cc(-2.0), _Fca11CS(cam=cam), f, now) if a == 0x38D]
      return out
    assert not fca(None, 0)
    # fresh-at-capture frame but the controller's "now" is >100 ms later -> stale (now_nanos is the freshness reference)
    assert not fca((0, _fca11_cam_frame()), int(0.3 * 1e9))
    # right at the freshness edge (100 ms) it still sends
    assert fca((0, _fca11_cam_frame()), int(0.100 * 1e9))

  def test_camera_request_cuts_and_handback(self):
    """0053: a camera BRAKE hands back (no 0x38D, pedal forced to 0, transient alert); a WARNING does neither."""
    from opendbc.sunnypilot.car.hyundai.fca11_long import camera_braking
    CI, CP_SP = self._ccr()
    brk = bytearray(_fca11_cam_frame())
    brk[1] = 12                                    # CR_VSM_DecCmd: the camera itself is braking
    assert camera_braking(bytes(brk))
    cs = _Fca11CS(cam=(0, bytes(brk)))
    sends = CI.CC.create_gas_command(self._cc(0.5), cs, 0, 0)
    assert not any(addr == 0x38D for addr, _dat, _src in sends)
    assert CI.CC.fca11_brake.cam_brake and cs.fca11_camera_braking and not cs.fca11_unavailable
    assert CI.CC.gas == 0., "no throttle against a braking camera"
    assert not CI.CC.fca11_brake.blocked_until_resume
    CI, CP_SP = self._ccr()
    cs = _Fca11CS(cam=(0, _fca11_cam_frame(warn=2)))  # a camera WARNING only
    sends = [s for f in range(0, 40, 2) for s in CI.CC.create_gas_command(self._cc(-2.0), cs, f, 0)]
    assert any(addr == 0x38D for addr, _dat, _src in sends), "a warning must not stop openpilot braking"
    assert not CI.CC.fca11_brake.cam_brake

  def test_mirror_frame_bytes(self):
    CI, CP_SP = self._ccr()
    cam = _fca11_cam_frame(alive=7)
    cs = _Fca11CS(cam=(0, cam))
    # drive send slots; the law climbs from 0
    dats = []
    for f in range(0, 80, 2):
      sends = CI.CC.create_gas_command(self._cc(-2.0), cs, f, 0)
      dats += [d for a, d, _ in sends if a == 0x38D]
    dat = dats[-1]
    from opendbc.sunnypilot.car.hyundai.fca11_long import _get_bits
    from opendbc.car.hyundai.hyundaican import hyundai_checksum
    assert _get_bits(dat, 0, 1) == 1          # Prefill
    assert _get_bits(dat, 3, 2) == 3          # Warn 3
    assert _get_bits(dat, 20, 1) == 1         # CmdAct
    assert _get_bits(dat, 31, 1) == 0         # DecCmdAct stays 0
    assert _get_bits(dat, 35, 4) == (7 + 1) & 0xF  # alive + 1, byte4 bits 3-6
    assert dat[7] == hyundai_checksum(dat[:7])
    assert _get_bits(dat, 8, 8) == CI.CC.fca11_brake.brake_level > 8   # the law's own level, on the wire
    assert 1 <= _get_bits(dats[0], 8, 8) <= 4                          # an episode opens inside the panda's +4 onset gate
    assert dat[4] & 0x80                       # undefined byte4 bit7 preserved

  def test_personality_reaches_gas_command(self, monkeypatch):
    # the create_gas_command personality arg must reach Fca11LongBrake: it scales the demand (fca11_cont_gain). The feedback trim is off
    # here because the double's measured decel never answers it
    from opendbc.sunnypilot.car.hyundai import fca11_long as fl
    monkeypatch.setattr(fl, "FCA11_CONT_TRIM_ENABLED", False)
    levels = []
    for p, gain in ((2, 0.85), (1, 1.00), (0, 1.20)):
      CI, CP_SP = self._ccr()
      cs = _Fca11CS(cam=(0, _fca11_cam_frame()))
      dats = []
      for f in range(0, 200, 2):
        sends = CI.CC.create_gas_command(self._cc(-2.0), cs, f, 0, p)
        dats += [d for a, d, _ in sends if a == 0x38D]
      levels.append(fl._get_bits(dats[-1], 8, 8))
      assert abs(levels[-1] - fl.fca11_cont_lsb(gain * fl.fca11_cont_brake_need(2.0, 20.))) <= 1., (p, levels)
    assert levels == sorted(set(levels)), levels                       # relaxed < standard < aggressive


# *** over-speed gas release (route 16a): engaged + real set speed + vEgo > set + 0.5 m/s + plan ask <= 0 -> the gas
# amount is forced to EXACTLY 0.0 so the wire carries the all-zero ENABLE=0 frame (pass-through) and the car coasts
# on engine braking instead of holding speed on hold_cmd. Route 16a measured: set speed lowered 88->80->72 km/h at
# 80.6 km/h, plan aTarget ~0 for 20 s, ~13.5 % pedal -> ~8 % TPS -> held 78 km/h; any live command collapses the
# car's own ~-1.33 m/s^2 coast to ~-0.05, so only an exactly-zero command releases. ***
class TestOverSpeedRelease:
  """Through the real path (CarInterface.apply -> create_gas_command -> wire) plus the helper's boundary directly."""
  KMH_SET = 72.        # route 16a final set speed
  KMH_ABOVE = 78.      # what the car was doing when the old law held it there

  def _ci(self):
    CarInterface, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, **REM}, True)
    return CarInterface(CP, CP_SP)

  def _step(self, CI, accel, v_ego, v_cruise, t, long_active=True):
    CC = structs.CarControl()
    CC.enabled = CC.latActive = CC.longActive = long_active
    CC.actuators.accel = accel
    CI.update([])
    CI.CS.out.vEgo = v_ego
    CI.CS.out.vCruise = v_cruise  # km/h; card.py assigns out.vCruise (v_cruise_helper.v_cruise_kph) before apply
    _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), t)
    cmd = [d for a, d, _ in sends if a == gi.REMAPPED_IDS.command_addr]
    return _cmd_fields(cmd[0]) if cmd else None

  def _drive(self, CI, accel, v_ego, v_cruise, n=200, long_active=True):
    out = []
    for i in range(n):
      t = i * int(DT_CTRL * 1e9)
      out.append(self._step(CI, accel, v_ego, v_cruise, t, long_active))
    cmds = [c for c in out if c is not None]
    assert cmds, "no pedal send slots in the drive"
    return cmds

  def _expected_raw(self, accel, v_ego):
    """The unchanged law's steady-state raw track A (packed exactly like the controller packs it)."""
    _, d, _ = create_gas_interceptor_command(CANPacker(gi.GAS_INTERCEPTOR_DBC), gi.get_pedal_command(accel, v_ego), 0)
    return (d[0] << 8) | d[1]

  def test_plan_zero_above_set_releases_to_exact_zero(self):
    # (a) set 72, actual 78 km/h, plan ask 0.0 -> the car would have held 78 (route 16a); now every slot is the
    # all-zero ENABLE=0 pass-through frame and the stored command is EXACTLY 0.0.
    CI = self._ci()
    v = self.KMH_ABOVE * CV.KPH_TO_MS
    cmds = self._drive(CI, 0.0, v, self.KMH_SET)
    assert cmds[0][:3] == (0, 0, 0) and all(c[:3] == (0, 0, 0) for c in cmds), cmds[:6]
    assert CI.CC.gas == 0.0  # exact: a small offset would still collapse the coast (measured: -1.33 -> ~-0.05)

  def test_negative_ask_above_set_releases_to_exact_zero(self):
    # (b) same, plan ask -0.3 -> release, all-zero / pass-through
    CI = self._ci()
    cmds = self._drive(CI, -0.3, self.KMH_ABOVE * CV.KPH_TO_MS, self.KMH_SET)
    assert all(c[:3] == (0, 0, 0) for c in cmds), cmds[:6]
    assert CI.CC.gas == 0.0

  def test_at_set_speed_unchanged(self):
    # (c) at the set speed with ask 0.0 the release must NOT fire: hold feedforward output identical to the old law
    CI = self._ci()
    v = self.KMH_SET * CV.KPH_TO_MS
    cmds = self._drive(CI, 0.0, v, self.KMH_SET)
    expect = self._expected_raw(0.0, v)
    assert cmds[-1][2] == 1 and abs(cmds[-1][0] - expect) <= 2, (cmds[-1], expect)
    assert all(c[2] == 1 for c in cmds)  # ENABLE held the whole drive

  def test_positive_ask_unchanged_even_overspeed(self):
    # (d) 2 km/h above the set speed (past the 0.5 m/s margin) with ask +0.4 -> positive ask, law untouched
    CI = self._ci()
    v = (self.KMH_SET + 2.) * CV.KPH_TO_MS
    assert v > self.KMH_SET * CV.KPH_TO_MS + gi.OVERSPEED_RELEASE_MARGIN  # genuinely past the margin
    cmds = self._drive(CI, 0.4, v, self.KMH_SET)
    expect = self._expected_raw(0.4, v)
    assert cmds[-1][2] == 1 and abs(cmds[-1][0] - expect) <= 2, (cmds[-1], expect)
    assert all(c[2] == 1 for c in cmds)

  def test_disengaged_unchanged(self):
    # (e) disengaged (longActive False, both enabled+lateral-only and fully off) at 78 km/h over a real 72 km/h set
    # speed: the release never fires and the pass-through zero frames are exactly the old behaviour
    for enabled in (True, False):
      CI = self._ci()
      v = self.KMH_ABOVE * CV.KPH_TO_MS
      CC = structs.CarControl()
      CC.enabled = CC.latActive = enabled  # longActive stays False: longitudinal not engaged
      assert not CC.longActive
      out = []
      for i in range(30):
        t = i * int(DT_CTRL * 1e9)
        CI.update([])
        CI.CS.out.vEgo = v
        CI.CS.out.vCruise = self.KMH_SET
        _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), t)
        cmd = [d for a, d, _ in sends if a == gi.REMAPPED_IDS.command_addr]
        if cmd:
          out.append(_cmd_fields(cmd[0]))
      assert out and all(c[:3] == (0, 0, 0) for c in out), (enabled, out[:4])
      assert CI.CC.gas == 0.0

  def test_unset_vcruise_unchanged(self):
    # (e) vCruise unset (255 = V_CRUISE_UNSET, or 0 = unset capnp default) at 78 km/h with ask 0.0: no real set
    # speed is known, so the release never fires and the old hold law output is byte-identical to before
    for vc in (gi.V_CRUISE_UNSET_KPH, 0.):
      CI = self._ci()
      cmds = self._drive(CI, 0.0, self.KMH_ABOVE * CV.KPH_TO_MS, vc)
      expect = self._expected_raw(0.0, self.KMH_ABOVE * CV.KPH_TO_MS)
      assert gi.over_speed_release(True, 0.0, self.KMH_ABOVE * CV.KPH_TO_MS, vc) is False
      assert cmds[-1][2] == 1 and abs(cmds[-1][0] - expect) <= 2, (vc, cmds[-1], expect)
      assert all(c[2] == 1 for c in cmds)
      assert CI.CC.gas > 0.  # the old hold law was still in force

  def test_standstill_launch_unchanged(self):
    # standstill launch with a positive ask: the release can't fire (not above any set speed) and the launch is
    # byte-identical to the pre-change ramp
    CI = self._ci()
    CC = structs.CarControl()
    CC.enabled = CC.latActive = CC.longActive = True
    CC.actuators.accel = 1.2
    slots = []
    for i in range(80):
      t = i * int(DT_CTRL * 1e9)
      CI.update([])
      CI.CS.out.vEgo = 0.
      CI.CS.out.vCruise = self.KMH_SET
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), t)
      cmd = [d for a, d, _ in sends if a == gi.REMAPPED_IDS.command_addr]
      if cmd:
        slots.append((cmd[0][0] << 8) | cmd[0][1])
    # same pinning as TestLaunchRampIntegration.test_standstill_launch_reaches_authority_fast
    assert len(slots) >= 11
    assert slots[4] >= 573 - 6, slots[:6]
    assert slots[8] >= 680 - 6, slots[:10]
    assert max(slots) <= 465 + 0.12 * 2151 + 3, max(slots)

  def test_helper_boundary(self):
    # the 0.5 m/s margin is the boundary: strictly above releases, exactly at it does not (ENTRY is strict; the latch
    # and its hysteresis govern the CONTINUATION, see over_speed_release_held)
    assert gi.OVERSPEED_RELEASE_MARGIN == 0.5
    base = self.KMH_SET * CV.KPH_TO_MS
    above = self.KMH_ABOVE * CV.KPH_TO_MS
    assert gi.over_speed_release(True, 0.0, above, self.KMH_SET)
    assert gi.over_speed_release(True, -0.3, above, self.KMH_SET)
    assert not gi.over_speed_release(True, 0.4, above, self.KMH_SET)          # positive ask
    assert not gi.over_speed_release(False, 0.0, above, self.KMH_SET)         # not active
    assert not gi.over_speed_release(True, 0.0, base, self.KMH_SET)           # at the set speed
    assert not gi.over_speed_release(True, 0.0, base - 1., self.KMH_SET)      # below it
    for over in (0.0, 0.499):                                                 # ...and for any set speed
      assert not gi.over_speed_release(True, 0.0, self.KMH_SET * CV.KPH_TO_MS + gi.OVERSPEED_RELEASE_MARGIN - over,
                                       self.KMH_SET)
    assert gi.over_speed_release(True, 0.0, self.KMH_SET * CV.KPH_TO_MS + gi.OVERSPEED_RELEASE_MARGIN + 1e-3,
                                 self.KMH_SET)
    for vc in (gi.V_CRUISE_UNSET_KPH, 0., -1.):
      assert not gi.over_speed_release(True, 0.0, above, vc)


# *** 17c blip smoothing (route 17c, 2026-10-28): over-speed release hysteresis + soft recovery up to the hold ***
# Measured: 87 upward throttle pulses in 825 s at/near the set speed; the release fired strictly above set + 0.5 m/s with
# no hysteresis (19:57:51-54: ENABLE 0/1/0/1 every ~100 ms while hovering at set + 0.45..0.51), and every dip below the
# hold came back at the full 0.72 pedal/s jerk rate (19:40:17: 0 -> 0.223 in 0.3 s, TPS 2.8 -> 29.6 %).
# These tests drive the REAL path (CarInterface.apply -> GasInterceptorCarController.create_gas_command -> 0x700 wire)
# and assert in raw wire units, so they do not depend on any constant introduced by the fix.
def _frac(raw: int) -> float:
  """0x700 raw track A -> pedal fraction (bench-pinned DBC mapping: raw = 465 + frac * 2151)."""
  return (raw - 465) / 2151. if raw else 0.


class TestBlipSmoothing17c:
  SET_KPH = 108.                     # 30.0 m/s, the 17c highway set speed band (vCruise 104-112 km/h)
  REENTRY_S = 1.0                    # chosen 0 -> hold time (see gas_interceptor.PEDAL_REENTRY_TIME_S)
  RAW_TOL = 2                        # DBC quantization / rounding of one send slot, raw counts

  def _ci(self):
    CarInterface, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, **REM}, True)
    return CarInterface(CP, CP_SP)

  def _run(self, CI, series, long_active=True):
    """series: iterable of (accel, v_ego, v_cruise_kph) per 100 Hz frame -> [(raw, enable)] per 50 Hz send slot."""
    out = []
    for i, (accel, v, vc) in enumerate(series):
      CC = structs.CarControl()
      CC.enabled = CC.latActive = CC.longActive = long_active
      CC.actuators.accel = float(accel)
      CI.update([])
      CI.CS.out.vEgo = float(v)
      CI.CS.out.vCruise = float(vc)
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), i * int(DT_CTRL * 1e9))
      cmd = [d for a, d, _ in sends if a == gi.REMAPPED_IDS.command_addr]
      if cmd:
        raw, _, en, _ = _cmd_fields(cmd[0])
        out.append((raw, en))
    return out

  def _dither_minute(self, v_amp, v_mid_over_set, ask_amp=0.3):
    """60 s: ask = ask_amp * sin(2 pi 1 Hz t) (plan micro-ask dither), vEgo = set + v_mid + v_amp * sin(2 pi 0.2 t)."""
    vs = self.SET_KPH * CV.KPH_TO_MS
    n = int(60. / DT_CTRL)
    return [(ask_amp * np.sin(2 * np.pi * 1.0 * k * DT_CTRL),
             vs + v_mid_over_set + v_amp * np.sin(2 * np.pi * 0.2 * k * DT_CTRL), self.SET_KPH) for k in range(n)]

  @staticmethod
  def _per_10s(slots):
    """[(enable transitions, max upward raw step)] per 10 s window (500 send slots)."""
    out = []
    for w in range(0, len(slots), 500):
      s = slots[max(0, w - 1):w + 500]
      out.append((sum(a[1] != b[1] for a, b in zip(s, s[1:], strict=False)),
                  max([b[0] - a[0] for a, b in zip(s, s[1:], strict=False) if b[1] and a[1]] + [0])))
    return out

  def test_chatter_at_release_boundary(self):
    # the brief's core case: ask dithering +-0.3 at ~1 Hz, vEgo +-0.3 m/s through the release boundary (set + 0.5) at
    # highway speed. Pre-fix: every ask zero-crossing while above set + 0.5 toggles exact-zero coast <-> hold (dozens of
    # ENABLE transitions per 10 s, each re-entry a 0 -> hold ramp). With the fix: the release latches once fired and
    # holds the coast (the car is above its set speed and the plan never asks deliberately), so <= 1 transition/minute.
    CI = self._ci()
    slots = self._run(CI, self._dither_minute(v_amp=0.3, v_mid_over_set=0.5))
    trans = sum(a[1] != b[1] for a, b in zip(slots, slots[1:], strict=False))
    assert trans <= 2, trans
    assert all(t <= 2 for t, _ in self._per_10s(slots)), self._per_10s(slots)

  def test_chatter_through_set_and_boundary_bounded(self):
    # wider dither that also crosses the set speed itself (vEgo set - 0.1 .. set + 0.9): the latch re-arms at the set
    # speed and fires again above set + 0.5, i.e. at most ONE coast <-> hold cycle per 5 s speed oscillation (<= 2
    # ENABLE transitions per 5 s), never the per-ask-zero-crossing toggling; every rise from 0 back toward the hold is the
    # soft recovery (no upward step above hold(v) * DT_slot / REENTRY_S while below the hold).
    CI = self._ci()
    series = self._dither_minute(v_amp=0.5, v_mid_over_set=0.4)
    slots = self._run(CI, series)
    per = self._per_10s(slots)
    assert all(t <= 4 for t, _ in per), per
    hold_raw = 2151 * gi.get_hold_command(self.SET_KPH * CV.KPH_TO_MS + 0.9)
    # one slot may straddle the hold as the command crosses it: the first frame still soft, the second at the normal
    # rate (review #1 removed the `hold` cap, so the crossing no longer parks at the hold)
    soft_step = (hold_raw * 2 * DT_CTRL / self.REENTRY_S + self.RAW_TOL
                 + 2151 * gi.get_pedal_rate_up(self.SET_KPH * CV.KPH_TO_MS + 0.9) * DT_CTRL)
    for (r0, e0), (r1, e1) in zip(slots, slots[1:], strict=False):
      if e1 and (not e0 or r0 - 465 < hold_raw - self.RAW_TOL) and r1 > r0:
        assert r1 - (r0 if e0 else 465) <= soft_step, (r0, r1, soft_step)

  def test_reentry_from_release_is_soft_and_monotonic(self):
    # released (above set, ask 0) -> the car coasts down to the set speed -> the plan asks a small +0.2: the command
    # returns from exact zero to the hold MONOTONICALLY, no slot-to-slot jump above hold/REENTRY_S, reaching the hold
    # within REENTRY_S (+ one slot) - not the old 0.25 s snap. Above the hold the unchanged jerk rate takes it on to the
    # law's target.
    CI = self._ci()
    vs = self.SET_KPH * CV.KPH_TO_MS
    pre = [(0.0, vs + 1.0 - k * 0.01, self.SET_KPH) for k in range(100)]          # coast 31.0 -> 30.0 m/s, ask 0
    assert all(en == 0 for _, en in self._run(CI, pre)[2:])                         # released the whole descent
    post = self._run(CI, [(0.2, vs - 0.05, self.SET_KPH)] * 200)                    # at set, ask +0.2
    raws = [r if en else 465 for r, en in post]
    hold_raw = 465 + 2151 * gi.get_hold_command(vs - 0.05)
    soft_step = (hold_raw - 465) * 2 * DT_CTRL / self.REENTRY_S + self.RAW_TOL
    assert all(b >= a for a, b in zip(raws, raws[1:], strict=False)), raws[:60]
    below = [(a, b) for a, b in zip(raws, raws[1:], strict=False) if a < hold_raw - self.RAW_TOL]
    assert below and max(b - a for a, b in below) <= soft_step, (max(b - a for a, b in below), soft_step)
    t_hold = next(i for i, r in enumerate(raws) if r >= hold_raw - self.RAW_TOL) * 2 * DT_CTRL
    assert 0.9 * self.REENTRY_S <= t_hold <= self.REENTRY_S + 0.05, t_hold
    target_raw = 465 + 2151 * gi.get_pedal_command(0.2, vs - 0.05)
    assert abs(raws[-1] - target_raw) <= self.RAW_TOL, (raws[-1], target_raw)

  def test_reentry_reaches_target_while_speed_rising(self):
    # REVIEW #1 (BLOCKING, 2026-10-29): the soft rise must not be capped at the MOVING hold value. Pre-fix the
    # `min(..., hold)` cap re-engaged every frame once gas reached hold(v) with vEgo rising (hold(v_now) > gas_last by
    # ~1e-5), so the command rode the hold instead of climbing to the law target (scale*ask + hold): any sub-0.5 ask
    # during a speed rise lagged indefinitely (the lane's own closed loop: 308 s vs 7.1 s of gas-below-target over
    # 729 s). Fixed: soft 0 -> hold in REENTRY_S, then the normal rate above the hold.
    # Bound: REENTRY_S + (target - hold)/rate_up + 1 slot.
    for v0 in (20., 12.):
      for ask in (0.3, 0.45):
        CI = self._ci()
        raws = [r if en else 465 for r, en in
                self._run(CI, [(ask, v0 + 0.1 * k * DT_CTRL, self.SET_KPH) for k in range(600)])]   # 6 s, v +0.6 m/s
        target = gi.get_pedal_command(ask, v0)
        hold = gi.get_hold_command(v0)
        target_raw = 465 + 2151 * target
        assert target_raw > 465 + 2151 * hold + 4 * self.RAW_TOL                                  # non-vacuous
        t_bound = self.REENTRY_S + (target - hold) / gi.get_pedal_rate_up(v0) + 0.1
        reached = next((i for i, r in enumerate(raws) if r >= target_raw - self.RAW_TOL), None)
        assert reached is not None, (v0, ask, raws[40:130])          # pre-fix: pinned at hold(v), never reached
        assert reached * 2 * DT_CTRL <= t_bound + 0.02, (v0, ask, reached * 2 * DT_CTRL, t_bound)

  def test_reentry_after_law_clip_is_soft(self):
    # the other source of 0 -> hold snaps: an ask below -hold/scale clips the law to exactly 0 (planner-asked coast),
    # then the ask returns to ~0. Below the set speed (no release involved) the rise back to the hold is the soft one.
    CI = self._ci()
    v = self.SET_KPH * CV.KPH_TO_MS - 0.5
    self._run(CI, [(0.0, v, self.SET_KPH)] * 150)                                   # settled on the hold
    clip = self._run(CI, [(-0.8, v, self.SET_KPH)] * 50)
    assert clip[-1] == (0, 0)                                                       # lift is still immediate
    back = [r if en else 465 for r, en in self._run(CI, [(0.0, v, self.SET_KPH)] * 150)]
    hold_raw = 465 + 2151 * gi.get_hold_command(v)
    soft_step = (hold_raw - 465) * 2 * DT_CTRL / self.REENTRY_S + self.RAW_TOL
    assert max(b - a for a, b in zip(back, back[1:], strict=False)) <= soft_step
    t_hold = next(i for i, r in enumerate(back) if r >= hold_raw - self.RAW_TOL) * 2 * DT_CTRL
    assert t_hold >= 0.9 * self.REENTRY_S, t_hold                                   # pre-fix: ~0.25 s

  def test_deliberate_ask_keeps_jerk_rate(self):
    # a deliberate ask (>= 0.5 m/s^2: lead pulling away, merge) from the hand-over keeps the UNCHANGED jerk-rate rise
    # ABOVE the 185 seed, byte-for-byte the pre-17c limiter: smoothing must not cost real pull authority. (Pre-185 this
    # started at 0; the engagement now starts at the seed - see gas_interceptor's 185 HAND-OVER note.)
    CI = self._ci()
    v = 25.
    slots = self._run(CI, [(1.0, v, self.SET_KPH)] * 60)
    g = min(gi.get_pedal_command(1.0, v), gi.get_hold_command(v), gi.get_personality_ceiling(v))
    expect = []
    for k in range(60):
      g = min(gi.get_pedal_command(1.0, v), g + gi.get_pedal_rate_up(v) * DT_CTRL)
      if k % 2 == 0:
        _, d, _ = create_gas_interceptor_command(CANPacker(gi.GAS_INTERCEPTOR_DBC), g, 0)
        expect.append((d[0] << 8) | d[1])
    assert [r for r, _ in slots] == expect

  def test_route_16a_setdown_still_releases_promptly_and_coasts_to_set(self):
    # route 16a: holding 78 km/h on hold_cmd, the owner lowers the set speed to 72 -> the release fires on the FIRST frame
    # (unchanged entry), and with the hysteresis it now holds the exact-zero coast all the way down to the set speed
    # (pre-fix it re-applied hold_cmd at 72 km/h + 0.5 m/s and the car hovered/chattered there, as at 17c 19:57:51).
    CI = self._ci()
    v0 = 78. * CV.KPH_TO_MS
    held = self._run(CI, [(0.0, v0, 80.)] * 100)
    assert held[-1][1] == 1                                                         # on the hold below set 80
    n = 400                                                                         # 78 -> 71.3 km/h in 4 s, ask ~0
    coast = self._run(CI, [(0.0, v0 - k * (v0 - 71.3 * CV.KPH_TO_MS) / n, 72.) for k in range(n)])
    v_at = [v0 - 2 * i * (v0 - 71.3 * CV.KPH_TO_MS) / n for i in range(len(coast))]
    assert coast[0] == (0, 0)                                                       # first slot after the set-down
    assert all(c == (0, 0) for c, v in zip(coast, v_at, strict=False) if v > 72. * CV.KPH_TO_MS), coast[:5]
    assert CI.CC.gas < gi.get_hold_command(71.3 * CV.KPH_TO_MS)                     # re-armed, ramping softly at set

  def test_latch_inert_on_positive_deliberate_ask_and_disengage(self):
    vs = self.SET_KPH * CV.KPH_TO_MS
    CI = self._ci()
    self._run(CI, [(0.0, vs + 1.0, self.SET_KPH)] * 20)
    assert CI.CC.overspeed_released
    self._run(CI, [(0.6, vs + 1.0, self.SET_KPH)] * 2)                              # deliberate ask breaks the latch
    assert not CI.CC.overspeed_released and CI.CC.gas > 0.
    CI = self._ci()
    self._run(CI, [(0.0, vs + 1.0, self.SET_KPH)] * 20)
    self._run(CI, [(0.0, vs + 1.0, self.SET_KPH)] * 2, long_active=False)           # disengage clears it
    assert not CI.CC.overspeed_released
    for vc in (gi.V_CRUISE_UNSET_KPH, 0.):                                          # unset set speed never latches
      CI = self._ci()
      self._run(CI, [(0.0, vs + 1.0, vc)] * 20)
      assert not CI.CC.overspeed_released and CI.CC.gas > 0.

  def test_launch_and_low_speed_unchanged(self):
    # the soft recovery is gated off below 25 mph and while launching: the standstill launch is byte-identical to the
    # pre-17c limiter and a 6-10 m/s rolling recovery keeps its (unchanged, jerk-rate) rise. 185 HAND-OVER: above
    # LAUNCH_RAMP_V_MAX the first active frame is seeded at the hold, so the rolling cases start there instead of at 0
    # (a launch, below the ramp speed, is unchanged and still starts the launch ramp from 0).
    for v, accel in ((0., 1.2), (2., 0.3), (6., 0.0), (10., 0.2)):
      CI = self._ci()
      slots = self._run(CI, [(accel, v, 72.)] * 80)
      launching = accel > 0. and v <= gi.LAUNCH_RAMP_V_MAX
      g, expect = (0. if launching else
                   min(gi.get_pedal_command(accel, v), gi.get_hold_command(v), gi.get_personality_ceiling(v))), []
      for k in range(80):
        launching = accel > 0. and v <= gi.LAUNCH_RAMP_V_MAX
        g = min(gi.get_pedal_command(accel, v), g + gi.get_pedal_rate_up(v, launching) * DT_CTRL)
        if k % 2 == 0:
          _, d, _ = create_gas_interceptor_command(CANPacker(gi.GAS_INTERCEPTOR_DBC), g, 0)
          expect.append((d[0] << 8) | d[1])
      assert [r for r, _ in slots] == expect, (v, accel)


def _get_ci_delivery(delivery: bool, pedal=REM, id_set: str | None = None):
  """CarInterface with the pedal armed and the 17c delivery law (HyundaiPedalDeliveryLaw) on/off."""
  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = {**BASE_FINGERPRINT, **pedal}
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  params_list: list = [{"HyundaiGasInterceptor": True}]
  if delivery:
    params_list.append({"HyundaiPedalDeliveryLaw": True})
  if id_set is not None:
    params_list.append({"HyundaiGasInterceptorIDSet": id_set})
  setup_interfaces(CarInterface, CP, CP_SP, params_list)
  return CarInterface, CP, CP_SP


class TestPedalDelivery17c:
  """17c delivery: measured-inverse negative branch + pedal-path ask filter (HyundaiPedalDeliveryLaw, default OFF)."""
  SET_KPH = 108.      # 30 m/s, the 17c highway band
  RAW_TOL = 2         # one send slot of DBC quantization, raw counts

  def _ci(self, delivery=True):
    CarInterface, CP, CP_SP = _get_ci_delivery(delivery)
    assert CP_SP.pedalDeliveryLaw is delivery
    return CarInterface(CP, CP_SP)

  @staticmethod
  def _sp(mode=1):
    """CarControlSP with the drive mode the delivery law gates on (1 = NORMAL, the mode the table was measured in)."""
    sp = structs.CarControlSP()
    sp.driveMode = int(mode)
    return sp

  def _run(self, CI, series, mode=1):
    """[(accel, v_ego, v_cruise_kph)] per 100 Hz frame -> [(raw, enable)] per 50 Hz send slot."""
    out = []
    for i, (accel, v, vc) in enumerate(series):
      CC = structs.CarControl()
      CC.enabled = CC.latActive = CC.longActive = True
      CC.actuators.accel = float(accel)
      CI.update([])
      CI.CS.out.vEgo = float(v)
      CI.CS.out.vCruise = float(vc)
      _, sends = CI.apply(CC.as_reader(), self._sp(mode), i * int(DT_CTRL * 1e9))
      cmd = [d for a, d, _ in sends if a == gi.REMAPPED_IDS.command_addr]
      if cmd:
        raw, _, en, _ = _cmd_fields(cmd[0])
        out.append((raw, en))
    return out

  def _run_gas(self, CI, series, mode=1):
    """[(accel, v_ego, v_cruise_kph)] per 100 Hz frame -> the controller's per-frame pedal command (before packing)."""
    out = []
    for i, (accel, v, vc) in enumerate(series):
      CC = structs.CarControl()
      CC.enabled = CC.latActive = CC.longActive = True
      CC.actuators.accel = float(accel)
      CI.update([])
      CI.CS.out.vEgo = float(v)
      CI.CS.out.vCruise = float(vc)
      CI.apply(CC.as_reader(), self._sp(mode), i * int(DT_CTRL * 1e9))
      out.append(CI.CC.gas)
    return out

  # ---- the switch ---------------------------------------------------------------------------------------------------
  def test_param_defaults_off_and_reads_the_key(self):
    _, _, off = _get_ci_delivery(False)
    assert off.pedalDeliveryLaw is False
    assert off.enableGasInterceptor is True                  # the delivery key never gates the pedal feature
    # True / "1" / b"1" arm it (the 0018 truthy contract); junk, "0", absent stay OFF
    for val, want in ((True, True), ("1", True), (b"1", True), (False, False), ("0", False), ("true", False), (2, False)):
      fingerprint = {i: {} for i in range(8)}
      fingerprint[0] = {**BASE_FINGERPRINT, **REM}
      CarInterface = interfaces[CAR_UNDER_TEST]
      CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
      CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
      setup_interfaces(CarInterface, CP, CP_SP,
                       [{"HyundaiGasInterceptor": True}, {"HyundaiPedalDeliveryLaw": val}])
      assert CP_SP.pedalDeliveryLaw is want, (val, CP_SP.pedalDeliveryLaw)
    # absent key -> OFF, and every other CarParamsSP field is untouched
    _, _, ref = _get_ci_delivery(False)
    _, _, absent = _get_ci_delivery(False)
    assert ref == absent and absent.pedalDeliveryLaw is False

  def test_off_is_the_deployed_law_bit_for_bit(self):
    # exercises the whole pipeline: launch ramp, hold, shallow ask dither, deep clip, recovery
    CI = self._ci(delivery=False)
    vs = self.SET_KPH * CV.KPH_TO_MS
    series = ([(1.2, 1.0, self.SET_KPH)] * 40 +
              [(0.0, 18.0, self.SET_KPH)] * 60 +
              [(-0.05 if k % 4 else -0.20, 25.0, self.SET_KPH) for k in range(400)] +
              [(-0.9, vs, self.SET_KPH)] * 40 +
              [(0.2, vs, self.SET_KPH)] * 100)
    got = self._run(CI, series)
    g, expect = 0., []
    for k, (accel, v, _) in enumerate(series):
      launching = accel > 0. and v <= gi.LAUNCH_RAMP_V_MAX
      g = gi.rate_limit_pedal_command(gi.get_pedal_command(accel, v), g, v, launching,
                                      reentry=accel < gi.OVERSPEED_EXIT_ACCEL)
      if k % 2 == 0:
        _, d, _ = create_gas_interceptor_command(CANPacker(gi.GAS_INTERCEPTOR_DBC), g, 0)
        expect.append((d[0] << 8 | d[1], d[4] >> 7))
    assert got == expect
    # the filter is never advanced and the controller never enters the new branch
    assert CI.CC.delivery_law is False and CI.CC.delivery_ask == 0.

  def test_measured_law_is_gated_to_normal_mode(self):
    """The inverse is a property of the ACCELERATOR MAP, which Hyundai changes with the drive mode (ECO dulls it, SPORT
    sharpens it). The table was fit on route 17c, which ran in NORMAL, so ECO / SPORT / N / N-custom and an undecoded
    mode (0) must keep the deployed linear law - the identical stream as the param being OFF."""
    vs = self.SET_KPH * CV.KPH_TO_MS
    series = ([(-0.05 if k % 3 else -0.30, vs, self.SET_KPH) for k in range(300)] +
              [(-0.9, vs, self.SET_KPH)] * 40 + [(0.2, vs, self.SET_KPH)] * 60)
    deployed = self._run_gas(self._ci(delivery=False), series)
    for mode in (0, 2, 3, 6, 7):
      assert self._run_gas(self._ci(delivery=True), series, mode=mode) == deployed, f"mode {mode} must keep the deployed law"
    # and NORMAL really is the new law (otherwise the gate would be silently doing nothing)
    assert self._run_gas(self._ci(delivery=True), series, mode=1) != deployed

  # ---- the law ------------------------------------------------------------------------------------------------------
  def test_drop_table_is_monotone_and_anchored(self):
    assert list(gi.DELIVERY_ACCEL_BP) == sorted(gi.DELIVERY_ACCEL_BP)
    assert list(gi.DELIVERY_PEDAL_DROP) == sorted(gi.DELIVERY_PEDAL_DROP)          # monotone in |ask|
    assert len(gi.DELIVERY_ACCEL_BP) == len(gi.DELIVERY_PEDAL_DROP)
    drops = [gi.get_delivery_pedal_drop(-a, 22.) for a in np.arange(0., 0.6, 0.002)]
    assert all(b >= a - 1e-12 for a, b in zip(drops, drops[1:], strict=False))     # monotone in |ask|
    assert gi.get_delivery_pedal_drop(0., 22.) == 0.                               # anchor: a = 0 -> no drop
    # ... and steeper than the linear law's 0.36 pedal/(m/s^2) over the measured plateau
    lin = gi.PEDAL_SCALE_HIGHWAY * 0.20
    assert gi.get_delivery_pedal_drop(-0.20, 22.) > 1.2 * lin
    # the low-speed part is the law's existing speed schedule, never MORE pedal drop than the highway table
    assert gi.get_delivery_pedal_drop(-0.20, 12.) < gi.get_delivery_pedal_drop(-0.20, 22.)
    assert gi.get_delivery_pedal_drop(-0.20, 0.) < gi.get_delivery_pedal_drop(-0.20, 12.)

  def test_zero_ask_is_exactly_the_hold_at_every_speed(self):
    for v in np.arange(0., 36., 0.5):
      for p in (gi.PERSONALITY_AGGRESSIVE, gi.PERSONALITY_STANDARD, gi.PERSONALITY_RELAXED):
        assert gi.get_delivery_pedal_command(0., v, p) == gi.get_pedal_command(0., v, p)
        assert gi.get_delivery_pedal_command(0., v, p) == gi.get_hold_command(v, p)

  def test_positive_asks_are_the_unchanged_linear_law(self):
    for v in (0., 5., 12., 22., 30., 35.):
      for p in (gi.PERSONALITY_AGGRESSIVE, gi.PERSONALITY_STANDARD, gi.PERSONALITY_RELAXED):
        for ask in (0.01, 0.1, 0.35, 0.8, 1.5):
          assert gi.get_delivery_pedal_command(ask, v, p) == gi.get_pedal_command(ask, v, p)

  def test_negative_branch_is_monotone_in_the_ask(self):
    asks = np.arange(-0.55, 0.001, 0.005)
    for v in (0., 6., 12., 18., 22., 25., 30., 35.):
      cmds = [gi.get_delivery_pedal_command(a, v) for a in asks]
      assert all(b >= a - 1e-12 for a, b in zip(cmds, cmds[1:], strict=False)), v     # deeper ask -> less pedal
      assert all(0. <= c <= gi.MAX_INTERCEPTOR_GAS for c in cmds), v

  def test_shallow_ask_lifts_more_than_the_linear_law(self):
    # the point of the fix: over the shallow-negative band the pedal must sit LOWER than the linear law's (the linear
    # law under-lifted by +0.10..+0.13 m/s^2 there, see FINDINGS-delivery.md), and the gap must grow with |ask| over
    # the plateau and then hand back to an exact zero at the cliff.
    for v in (22., 25., 30.):
      gaps = []
      for ask in (-0.05, -0.08, -0.11, -0.14, -0.18, -0.22, -0.25):
        new = gi.get_delivery_pedal_command(ask, v)
        old = gi.get_pedal_command(ask, v)
        assert new < old, (v, ask, new, old)
        gaps.append(old - new)
      assert max(gaps) >= 0.04, (v, gaps)                    # at least 4 points of pedal more lift somewhere
      assert gi.get_delivery_pedal_command(-0.52, v) == 0.   # ... and the deep end is still the coast
      assert gi.get_pedal_command(-0.52, v) == 0.
      # Past the DEPLOYED law's own zero crossing the new law deliberately holds the measured plateau floor (a live
      # ~1 % command) where the deployed law already coasts. That is the nearer of the two accelerations the plant can
      # produce there (-0.29 live vs -0.79 pass-through; the cliff's midpoint is -0.54), and it is what stops the
      # -0.35..-0.25 band from over-delivering.
      cross = -gi.get_hold_command(v) / gi.get_pedal_scale(v)
      assert abs(cross) < gi.DELIVERY_COAST_ACCEL - 0.02, (v, cross)
      assert gi.get_pedal_command(cross - 0.02, v) == 0.
      assert abs(gi.get_delivery_pedal_command(cross - 0.02, v) - gi.DELIVERY_PEDAL_FLOOR) < 1e-9

  def test_floor_is_the_plateau_not_one_dbc_count(self):
    # 0.27 < |ask| < 0.52 holds the measured plateau floor (a live ~1 % command) instead of creeping to 1 count
    for v in (22., 25., 30.):
      for ask in (-0.31, -0.35, -0.45, -0.51):
        cmd = gi.get_delivery_pedal_command(ask, v)
        assert abs(cmd - gi.DELIVERY_PEDAL_FLOOR) < 1e-9, (v, ask, cmd)

  def test_deep_ask_is_exactly_zero_and_the_wire_frame_is_all_zero(self):
    # at/above the measured band the coast gate is an exact zero ...
    for v in (0., 18., 22., 30.):
      for ask in (-0.52, -0.6, -1.0, -2.0):
        assert gi.get_delivery_pedal_command(ask, v) == 0.
    # ... and below the blend band the coast is exactly the DEPLOYED law's own zero (at 12 m/s the deployed crossing is
    # -0.539; the delivery table is not consulted there at all, review C2)
    assert gi.get_delivery_pedal_command(-0.52, 12.) == gi.get_pedal_command(-0.52, 12.) > 0.
    assert gi.get_delivery_pedal_command(-0.54, 12.) == gi.get_pedal_command(-0.54, 12.) == 0.
    CI = self._ci()
    slots = self._run(CI, [(-1.0, 30., self.SET_KPH)] * 40)
    assert all(s == (0, 0) for s in slots)                   # all-zero ENABLE=0 frame = pass-through coast
    # the FCA11 brake law owns asks <= -0.5, and at/above the coast threshold the pedal is the same exact zero
    for ask in (-0.52, -0.55, -0.7, -1.5):
      assert gi.get_delivery_pedal_command(ask, 30.) == gi.get_pedal_command(ask, 30.) == 0.

  def test_standstill_negative_ask_commands_exactly_zero(self):
    # no floor below the measured band: any <= 0 ask at a standstill/dead slow is EXACTLY 0 (no uncommanded motion)
    for ask in (-0.01, -0.05, -0.15, -0.3, -0.51):
      assert gi.get_delivery_pedal_command(ask, 0.) == 0., ask       # hold(0) = 0 and no floor below the band
    for v in (0.5, 3., 5., 10., 17.9):
      for ask in (-0.01, -0.05, -0.15, -0.3, -0.51):
        cmd = gi.get_delivery_pedal_command(ask, v)
        assert 0. <= cmd <= gi.get_pedal_command(ask, v) + 1e-12, (v, ask, cmd)

  def test_ceiling_and_cap_hold_at_every_speed(self):
    for v in np.arange(0., 36., 0.25):
      for p in (gi.PERSONALITY_AGGRESSIVE, gi.PERSONALITY_STANDARD, gi.PERSONALITY_RELAXED):
        ceil = gi.get_personality_ceiling(v, p)
        assert ceil <= gi.MAX_INTERCEPTOR_GAS
        for ask in np.arange(-0.6, 0.001, 0.01):
          cmd = gi.get_delivery_pedal_command(ask, v, p)
          assert 0. <= cmd <= ceil, (v, p, ask, cmd, ceil)

  def test_personality_does_not_scale_the_negative_branch(self):
    # the drop table is plant physics like the hold: aggressive and relaxed must not change a <= 0 command
    for ask in (-0.05, -0.12, -0.25, -0.40):
      s = gi.get_delivery_pedal_command(ask, 25., gi.PERSONALITY_STANDARD)
      assert gi.get_delivery_pedal_command(ask, 25., gi.PERSONALITY_AGGRESSIVE) == s
      assert gi.get_delivery_pedal_command(ask, 25., gi.PERSONALITY_RELAXED) == s
    # the positive branch keeps its personality spread (unchanged)
    assert (gi.get_delivery_pedal_command(0.5, 25., gi.PERSONALITY_AGGRESSIVE) >
            gi.get_delivery_pedal_command(0.5, 25., gi.PERSONALITY_RELAXED))

  # ---- the ask filter -----------------------------------------------------------------------------------------------
  def test_filter_shape(self):
    # deeper ask: applied on the SAME frame (a lift is never delayed)
    assert gi.filter_delivery_ask(-0.20, 0.) == -0.20
    assert gi.filter_delivery_ask(-0.50, -0.20) == -0.50
    # shallower ask: approached with the 0.8 s time constant, so one 100 Hz frame is ~1.2 % of the step
    step = gi.filter_delivery_ask(-0.10, -0.30) - (-0.30)
    assert abs(step - 0.20 * (1. - np.exp(-DT_CTRL / gi.DELIVERY_ASK_TAU_S))) < 1e-12
    assert step < 0.003
    # after 0.8 s about 63 % of the step is taken, after 3 s ~95 %
    a = -0.30
    for _ in range(80):
      a = gi.filter_delivery_ask(-0.10, a)
    assert 0.60 * 0.20 <= (a + 0.30) <= 0.66 * 0.20, a
    # a positive ask is approached with the same time constant, never adopted: the state is a running
    # minimum-with-decay, so an ask that dithers across zero cannot re-seed it (review C4.1)
    st = gi.filter_delivery_ask(0.2, -0.4)
    assert -0.4 < st < -0.39, st
    assert gi.filter_delivery_ask(-0.4, st) == -0.4

  def test_filter_attenuates_a_2hz_dither_through_the_controller(self):
    vs = self.SET_KPH * CV.KPH_TO_MS
    series = []
    for k in range(1000):                                    # 10 s, 2 Hz: 0.25 s at -0.20, 0.25 s at -0.05
      series.append((-0.20 if (k // 25) % 2 == 0 else -0.05, vs, self.SET_KPH))
    out = {}
    for delivery in (False, True):
      CI = self._ci(delivery)
      out[delivery] = [r for r, en in self._run(CI, series) if en]
    p2p = {k: max(v) - min(v) for k, v in out.items()}
    up = {k: sum(max(0, b - a) for a, b in zip(v, v[1:], strict=False)) for k, v in out.items()}
    assert p2p[True] < 0.5 * p2p[False], p2p
    assert up[True] < 0.5 * up[False], (up, p2p)

  def test_filter_is_reset_on_disengage_only_and_survives_a_coast(self):
    # review C4.2: the filter used to be re-armed on every frame whose command was exactly 0 - i.e. after every
    # over-speed release, FCA11 episode and deep-ask coast - so the hand-back applied the raw ask at once.
    # It must advance through those zero states and be cleared ONLY by a disengage.
    vs = self.SET_KPH * CV.KPH_TO_MS
    CI = self._ci()
    # 1 s at a shallow ask with the set speed BELOW vEgo: the over-speed release fires, the pedal is exactly 0, and the
    # filter must still be tracking the ask behind it.
    gas = self._run_gas(CI, [(-0.45, vs, 100.)] * 100)
    assert gas[-1] == 0. and CI.CC.overspeed_released
    assert abs(CI.CC.delivery_ask - (-0.45)) < 1e-6, CI.CC.delivery_ask     # CC.actuators.accel is float32
    # hand back (set speed raised): the command returns through the filter, not straight to the raw ask's command
    raw_cmd = gi.get_delivery_pedal_command(-0.02, vs)
    back = self._run_gas(CI, [(-0.02, vs, 200.)] * 100)
    assert CI.CC.overspeed_released is False
    assert back[0] < 0.02 and back[50] < 0.5 * raw_cmd, (back[0], back[50], raw_cmd)
    assert back[-1] <= raw_cmd + 1e-9
    # an FCA11 braking episode: the pedal is hard-zeroed while it brakes, the deep ask behind it is remembered (so it
    # cannot be re-applied at the hand-back either), and the re-entry is gradual
    CI = self._ci()
    CI.CC.fca11_brake.update = lambda *a, **k: []                 # the brake law itself is not under test here
    self._run_gas(CI, [(-0.10, vs, self.SET_KPH)] * 20)
    CI.CC.fca11_brake._actuating = True   # 18x: `braking` is a read-only property now (= _actuating OR the 100 ms gas
                                          # guard), so the episode is simulated on the flag the property derives from
    gas = self._run_gas(CI, [(-1.5, vs, self.SET_KPH)] * 100)
    assert all(g == 0. for g in gas) and abs(CI.CC.delivery_ask - (-1.5)) < 1e-6
    CI.CC.fca11_brake._actuating = False
    back = self._run_gas(CI, [(-0.05, vs, self.SET_KPH)] * 100)
    assert back[0] == 0., back[0]                     # the coast gate is still closed by the episode's deep ask
    assert back[-1] < 0.5 * gi.get_delivery_pedal_command(-0.05, vs), (back[-1],)
    # a disengage DOES clear it (new episode -> no stale ask)
    CC = structs.CarControl()
    CC.enabled = CC.latActive = CC.longActive = False
    CI.update([])
    CI.CS.out.vEgo, CI.CS.out.vCruise = vs, self.SET_KPH
    CI.apply(CC.as_reader(), structs.CarControlSP(), 300 * int(DT_CTRL * 1e9))
    assert CI.CC.delivery_ask == 0. and CI.CC.gas == 0.
    # re-engaging at a shallow ask responds from a clean state (no stale deep ask)
    self._run_gas(CI, [(-0.10, vs, self.SET_KPH)] * 2)
    assert abs(CI.CC.delivery_ask - (-0.10)) < 1e-6

  def test_rate_limiter_and_launch_are_unchanged_with_the_law_on(self):
    # the new branch only replaces the LAW for a < 0: every positive-ask series (launch, hold, pull) is bit-identical
    for series in ([(1.2, 0.5, self.SET_KPH)] * 40 + [(0.6, 6.0, self.SET_KPH)] * 40,
                   [(0.3, 6.0, self.SET_KPH)] * 60,
                   [(0.0, 6.0, self.SET_KPH)] * 50 + [(0.9, 25.0, self.SET_KPH)] * 50,
                   [(1.5, 0.0, 72.)] * 80):
      assert self._run(self._ci(), series) == self._run(self._ci(delivery=False), series)
    # a FALL is still immediate with the law on: the ask filter never delays a lift
    CI = self._ci()
    self._run(CI, [(0.2, 30., self.SET_KPH)] * 200)
    assert CI.CC.gas > 0.15
    self._run(CI, [(-0.6, 30., self.SET_KPH)] * 2)
    assert CI.CC.gas == 0.

  # ---- review C2: the extrapolated table must not reach the pedal below the measured band --------------------------
  def test_below_the_blend_band_is_the_deployed_law_exactly(self):
    # review C2: below the measured band the delivered law IS the deployed law - the same function call, not a min()
    # and not an extrapolated table. The table's flat top used to map ask -0.30 to EXACTLY 0 pedal at every speed below
    # 18 m/s: a hard 40-65 km/h coast where the deployed law only coasts at -0.45..-0.54.
    asks = np.arange(-3., 0.0001, 0.0025)
    for v in (0., 0.5, 3., 5., 11.18, 12., 15., 15.99):
      for p in (gi.PERSONALITY_AGGRESSIVE, gi.PERSONALITY_STANDARD, gi.PERSONALITY_RELAXED):
        for a in asks:
          assert gi.get_delivery_pedal_command(float(a), v, p) == gi.get_pedal_command(float(a), v, p), (v, p, a)
    # the C2 regression itself: -0.291..-0.30 at 11-18 m/s stays a live command, well above the 0.001 ENABLE threshold
    # (the extrapolation put 0..0.4 % on the wire there, i.e. a coast or an ENABLE dither at a common ask)
    for v in (11.18, 12., 15., 17.9):
      for ask in (-0.291, -0.295, -0.2995, -0.30):
        cmd = gi.get_delivery_pedal_command(ask, v)
        assert cmd > 0.009, (v, ask, cmd)

  def test_no_coast_is_added_below_18_m_s(self):
    # review C2: the floor only exists above 18 m/s, so the delivered command is live wherever the deployed one is -
    # neither an exact-zero coast nor extra pedal can appear below 18 m/s (the fade contributes only non-negative
    # terms in that band).
    for v in np.arange(0., 18., 0.05):
      for a in np.arange(-3., 0.0001, 0.005):
        cmd = gi.get_delivery_pedal_command(float(a), float(v))
        dep = gi.get_pedal_command(float(a), float(v))
        assert cmd <= dep + 1e-12, (v, a, cmd, dep)
        if cmd == 0.:
          assert dep == 0., (v, a)

  # ---- review C3: no branch step in speed ---------------------------------------------------------------
  def test_set_speed_hover_at_18_m_s_does_not_chatter(self):
    # review C3's own scenario (dyn.py case B): ask -0.40 with the speed dithering +-0.15 m/s around 18 m/s for 10 s.
    # The pre-fix branch turned the command 0 -> 1.0 % at exactly 18.0 m/s: 108 ENABLE edges in 10 s (the deployed law
    # produces 0). The blend must not add one, and the command must stay comfortably live.
    vs = gi.DELIVERY_FLOOR_V
    series = [(-0.40, vs + 0.15 * np.sin(2 * np.pi * 0.5 * k * DT_CTRL), self.SET_KPH) for k in range(1000)]

    def edges(delivery):
      en = [e for _, e in self._run(self._ci(delivery), series)]
      return sum(1 for a, b in zip(en, en[1:], strict=False) if b and not a)

    assert edges(False) == 0                                # the deployed law: the control
    assert edges(True) == 0
    tail = self._run_gas(self._ci(), series)[200:]
    assert min(tail) > 0.002                                # 2x the 0.001 ENABLE threshold: no bit dither
    assert max(tail) - min(tail) < 0.004                    # and the speed dither barely moves the pedal

  def test_blend_is_continuous_in_speed_through_18_m_s(self):
    # review C3: the pre-fix branch switched at exactly 18.0 m/s where the floor turned 0 -> 1.0 % pedal (at ask -0.40:
    # 0 % at 17.99 m/s, 1.0 % at 18.0 m/s = 108 ENABLE edges in 10 s with the speed hovering there). Across the whole
    # blend no 0.01 m/s step may exceed one frame's worth of the rate limiter - for ANY ask.
    for a in np.arange(-1.2, 0.6001, 0.005):
      prev = gi.get_delivery_pedal_command(float(a), 15.)
      for v in np.arange(15., 21.001, 0.01):
        cmd = gi.get_delivery_pedal_command(float(a), float(v))
        assert abs(cmd - prev) <= gi.get_pedal_rate_up(float(v)) * DT_CTRL + 1e-12, (a, v, prev, cmd)
        prev = cmd
    # the exact pair the review measured, at ask -0.40: both sides live, and the step is gone
    lo, hi = gi.get_delivery_pedal_command(-0.40, 17.99), gi.get_delivery_pedal_command(-0.40, 18.01)
    assert lo > 0.004 and hi > 0.004, (lo, hi)                                   # both live: no 1 % -> 0 step
    assert abs(hi - lo) < 0.1 * gi.get_pedal_rate_up(18.) * DT_CTRL, (lo, hi)  # ... and the residual step is tiny
    # the fade is the only thing between the two laws: outside it they are the same function
    assert gi.get_delivery_pedal_command(-0.40, 16.) == gi.get_pedal_command(-0.40, 16.)
    assert gi.get_delivery_pedal_command(-0.40, 20.) == gi.get_delivery_pedal_command_highway(-0.40, 20.)
    # and the weight itself is monotone and pinned at both ends
    ws = [gi.get_delivery_blend_weight(float(v)) for v in np.arange(0., 36., 0.1)]
    assert all(b >= a for a, b in zip(ws, ws[1:], strict=False)) and ws[0] == 0. and ws[-1] == 1.

  # ---- review C4.1: a zero crossing must not re-seed the ask filter -------------------------------------
  def test_a_zero_crossing_dither_does_not_reseed_the_ask_filter(self):
    # review C4.1: any ask >= 0 used to be passed through AND stored, so a dither across zero (-0.25 <-> +0.02, the
    # common set-speed hover) re-seeded the filter on every positive frame and the next negative frame applied at full
    # depth. The state is a running minimum-with-decay: it may drift toward the positive ask, never jump to it.
    st, states = 0., []
    for k in range(400):                                    # 4 s, 2 Hz
      st = gi.filter_delivery_ask(-0.25 if (k // 25) % 2 == 0 else 0.02, st)
      states.append(st)
    assert min(states) == -0.25                            # the deep half still applies on its own frame
    assert max(states) < -0.15                            # ... and 0.25 s at +0.02 cannot undo it
    assert max(states) - min(states) < 0.35 * 0.27         # the state swing is a fraction of the ask swing (was 1.0x)

  def test_zero_crossing_dither_through_the_controller_keeps_the_filter_state(self):
    # the positive half of a zero-crossing dither still runs the deployed (raw) branch by contract, so the pedal does
    # move there; what must NOT happen is the filter being re-seeded, which would make the next negative frame apply
    # the raw deep ask at full depth instead of the smoothed one.
    vs = self.SET_KPH * CV.KPH_TO_MS
    series = [(-0.25 if (k // 25) % 2 == 0 else 0.02, vs, self.SET_KPH) for k in range(400)]
    CI = self._ci()
    states, gas = [], []
    for i, (accel, v, vc) in enumerate(series):
      CC = structs.CarControl()
      CC.enabled = CC.latActive = CC.longActive = True
      CC.actuators.accel = float(accel)
      CI.update([])
      CI.CS.out.vEgo, CI.CS.out.vCruise = v, vc
      CI.apply(CC.as_reader(), self._sp(), i * int(DT_CTRL * 1e9))
      states.append(CI.CC.delivery_ask)
      gas.append(CI.CC.gas)
    assert max(states) < -0.15, max(states)                  # never re-seeded by the +0.02 frames (was 0.02)
    deep = gi.get_delivery_pedal_command(-0.25, vs)
    for k in (24, 74, 124, 174, 224, 274, 324, 374):          # end of each deep half: back at the deep command
      assert abs(gas[k] - deep) < 0.01, (k, gas[k], deep)

  def test_shallow_band_falls_are_rate_limited_but_a_coast_still_lifts_immediately(self):
    # review C5: the inverse is 3.5-4.7x steeper than the linear law near ask -0.09, so the 17c dither arrived as
    # downward pedal steps (423 -> 670 steps > 0.01 per slot over the whole drive, +58 %). A fall inside the shallow
    # band is bounded to the mirror of the rise limit; an exact-zero target still falls on its own frame.
    vs = self.SET_KPH * CV.KPH_TO_MS
    limit = gi.get_pedal_rate_down(vs) * DT_CTRL
    # one-frame dips from a settled -0.05 down to -0.15: the deployed law steps 0.036 in that frame, the inverse's own
    # target step is 0.104 (0.05 -> 0.15 is +0.104, ~2.9x the deployed law's, the C5 local gain)
    step_on = gi.get_delivery_pedal_command(-0.05, vs) - gi.get_delivery_pedal_command(-0.15, vs)
    step_dep = gi.get_pedal_command(-0.05, vs) - gi.get_pedal_command(-0.15, vs)
    assert step_on > 2.5 * step_dep, (step_on, step_dep)
    series = [(-0.05, vs, self.SET_KPH)] * 100 + \
             [(-0.15 if k % 50 == 0 else -0.05, vs, self.SET_KPH) for k in range(200)]
    on, dep = self._run_gas(self._ci(), series), self._run_gas(self._ci(False), series)
    d_on = max(-min(0., b - a) for a, b in zip(on, on[1:], strict=False))
    d_dep = max(-min(0., b - a) for a, b in zip(dep, dep[1:], strict=False))
    assert d_dep > 3. * limit, (d_dep, limit)             # the deployed law's own step for this dip, for scale
    assert d_on <= limit + 1e-12, (d_on, limit)           # the delivery law may not step down faster in this band
    # it is a rate limit, not a hold: a sustained deeper ask still reaches the inverse's own command
    CI = self._ci()
    self._run_gas(CI, [(-0.05, vs, self.SET_KPH)] * 100)
    tail = self._run_gas(CI, [(-0.15, vs, self.SET_KPH)] * 30)
    assert abs(tail[-1] - gi.get_delivery_pedal_command(-0.15, vs)) < 1e-6
    assert tail[3] > gi.get_delivery_pedal_command(-0.15, vs) + 0.02     # ... i.e. it took several frames
    # ... and the exact-zero transition is untouched: ask -0.9 lifts the pedal on the very next frame
    CI = self._ci()
    self._run_gas(CI, [(-0.09, vs, self.SET_KPH)] * 100)
    assert self._run_gas(CI, [(-0.9, vs, self.SET_KPH)])[0] == 0.

  # ---- review C6: the documented +1 % floor excess ------------------------------------------------------
  def test_excess_over_the_deployed_law_is_only_the_floor_above_18_m_s(self):
    # review C6: "never more pedal than deployed" holds below 18 m/s; above it the 1 % floor is a live command where the
    # deployed law already coasts (deliberately LESS decel than today), and +1.0 % is the absolute maximum.
    for v in np.arange(0., 36.001, 0.25):
      for a in np.arange(-1.0, 0.0001, 0.005):
        new = gi.get_delivery_pedal_command(float(a), float(v))
        old = gi.get_pedal_command(float(a), float(v))
        if v <= gi.DELIVERY_FLOOR_V:
          assert new <= old + 1e-12, (v, a, new, old)
          continue
        assert new - old <= gi.DELIVERY_PEDAL_FLOOR + 1e-12, (v, a, new, old)
        if new > old:
          assert old < gi.DELIVERY_PEDAL_FLOOR, (v, a, new, old)   # only where deployed is already at/below the floor
    # the documented band: above the deployed law's own crossing the new law holds exactly the floor
    assert gi.get_pedal_command(-0.45, 20.) == 0.
    assert abs(gi.get_delivery_pedal_command(-0.45, 20.) - gi.DELIVERY_PEDAL_FLOOR) < 1e-12


# *** 185 HAND-OVER (route 185, measured): the first engaged frame is seeded at the hold, not 0 ***
# Measured on the deployed build (the brief's table): the command starts at 0 on the first engaged frame and climbs at
# the jerk rate, so the first frame commanded gas 0.0-1.9 % while the driver's foot held 6.6 / 9.4 / 12.2 % TPS. The
# pedal outputs max(driver, command), so the engine throttle physically CLOSED to 0.0 % at t=9.4 / 31.2 / 76.5 s and
# took 0.4-0.8 s to recover (aEgo +0.16 -> -0.29, +0.02 -> -0.18, +0.58 -> -0.36): the owner's "throttle blip style
# surges towards the beginning of the drive". hold_cmd(v) is the physically correct feedforward and the car was already
# at that pedal level under his foot, so the first active frame of an episode is now seeded at hold_cmd(v), min()'d with
# that frame's own law target and the launch ceiling. Everything below drives the REAL path
# (CarInterface.update -> CarInterface.apply -> create_gas_command -> the 0x700 wire).
class TestHandover185:
  def _ci(self):
    CarInterface, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, **REM}, True)
    return CarInterface(CP, CP_SP)

  def _run(self, CI, series, long_active=True, v_cruise=0.):
    """[(accel, v_ego)] per 100 Hz frame -> (per-frame controller command, [(raw, enable)] per 50 Hz send slot).

    v_cruise defaults to 0 (unset set speed) so the 16a over-speed release can never fire and the law is the only thing
    being measured.
    """
    gas, slots = [], []
    for i, (accel, v) in enumerate(series):
      CC = structs.CarControl()
      CC.enabled = CC.latActive = CC.longActive = long_active
      CC.actuators.accel = float(accel)
      CI.update([])
      CI.CS.out.vEgo = float(v)
      CI.CS.out.vCruise = float(v_cruise)
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), i * int(DT_CTRL * 1e9))
      gas.append(CI.CC.gas)
      cmd = [d for a, d, _ in sends if a == gi.REMAPPED_IDS.command_addr]
      if cmd:
        raw, _, en, _ = _cmd_fields(cmd[0])
        slots.append((raw, en))
    return gas, slots

  @staticmethod
  def _seed(law: float, v: float) -> float:
    """min(law target, hold, launch ceiling) - the seed the first active frame is pinned to."""
    return min(law, gi.get_hold_command(v), gi.get_personality_ceiling(v))

  def test_handover_seeds_at_hold_9ms(self):
    # route-185 band (20.9 km/h = 5.8 m/s, driven here at 9 m/s), ask +0.4: the law wants 0.14 pedal, the hold is
    # 0.084, the ceiling 0.297. The first active frame must start AT the hold - pre-fix it was one rate step from 0
    # (0.0028 pedal = 6 raw counts), which is what closed the throttle.
    CI = self._ci()
    v, ask = 9., 0.4
    law = gi.get_pedal_command(ask, v)
    hold, ceiling = gi.get_hold_command(v), gi.get_personality_ceiling(v)
    assert hold < law < ceiling                       # non-vacuous: every term of the min() is distinct
    seed = self._seed(law, v)
    assert seed == hold
    gas, slots = self._run(CI, [(ask, v)] * 3)
    step = gi.get_pedal_rate_up(v) * DT_CTRL
    # the seed itself, then one rate step of the unchanged rise limiter on top of it (the seed feeds the limiter, it
    # does not bypass it - see STATE-handover.md "brief vs code")
    assert seed <= gas[0] <= seed + step + 1e-12, (gas[0], seed, step)
    assert gas[0] > 10 * step, (gas[0], step)         # NOT the 0-start: one rate step from 0 is 0.0028
    assert gas[1] <= gas[0] + step + 1e-12
    # on the wire: ENABLE=1 and the command is live in the first send slot (pre-fix: ~6 raw counts above rest)
    raw0, en0 = slots[0]
    assert en0 == 1 and raw0 >= 465 + 2151 * seed - 2, (raw0, 465 + 2151 * seed)

  def test_handover_negative_ask_not_seeded(self):
    # a LIFT is never delayed: with ask -1.0 the law's own target at 9 m/s is exactly 0 (below the hold), so the seed's
    # min() makes it a no-op and the first frame is still the all-zero ENABLE=0 pass-through frame.
    CI = self._ci()
    v = 9.
    assert gi.get_pedal_command(-1.0, v) == 0.
    gas, slots = self._run(CI, [(-1.0, v)] * 2)
    assert gas[0] == 0., gas[0]
    assert slots[0] == (0, 0), slots[0]              # (raw, ENABLE) = the all-zero pass-through frame
    assert all(s == (0, 0) for s in slots), slots

  def test_handover_launch_unchanged(self):
    # launches are unchanged: at v=0.5 m/s with ask +1.2 the launch latch is set, the seed is skipped and the first
    # frame is today's launch-rate step from 0 (LAUNCH_RAMP_RATE_UP * DT_CTRL), not hold_cmd(0.5) + one jerk step.
    CI = self._ci()
    v, ask = 0.5, 1.2
    gas, slots = self._run(CI, [(ask, v)] * 3)
    target = gi.get_pedal_command(ask, v)
    assert CI.CC.gas_launching
    assert gas[0] == pytest.approx(min(target, gi.LAUNCH_RAMP_RATE_UP * DT_CTRL))
    seeded = min(target, gi.get_hold_command(v), gi.get_personality_ceiling(v))   # what the seed WOULD have done
    assert gas[0] < seeded + 1e-12, (gas[0], seeded)
    assert slots[0][1] == 1 and slots[0][0] > 465

  def test_handover_after_disengage(self):
    # an episode boundary is a disengage, not just a fresh controller: active -> 0 frames -> active again re-seeds
    # (route 185's hand-overs are re-engagements mid-drive, not only the first engage of the drive).
    CI = self._ci()
    v, ask = 12., 0.3
    self._run(CI, [(ask, v)] * 20)                                   # engaged and settled
    off_gas, off_slots = self._run(CI, [(ask, v)] * 3, long_active=False)
    assert off_gas == [0., 0., 0.] and all(s == (0, 0) for s in off_slots)
    gas, slots = self._run(CI, [(ask, v)] * 2)                       # re-engaged
    seed = self._seed(gi.get_pedal_command(ask, v), v)
    assert seed == gi.get_hold_command(v)
    step = gi.get_pedal_rate_up(v) * DT_CTRL
    assert seed <= gas[0] <= seed + step + 1e-12, (gas[0], seed, step)
    assert gas[0] > 10 * step, (gas[0], step)                        # pre-fix: an anonymous rate step from 0
    assert slots[0][1] == 1

  def test_inactive_still_sends_zero(self):
    # every inactive frame is unchanged: the all-zero ENABLE=0 frame (pedal pass-through + fault-clear), command 0.
    CI = self._ci()
    gas, slots = self._run(CI, [(0.4, 9.)] * 6, long_active=False)
    assert gas == [0.] * 6
    assert all(s == (0, 0) for s in slots), slots      # (raw, ENABLE): all-zero, pedal pass-through
    assert len(slots) == 3


class TestSmallFallSmoothed:
  """2026-11-01: the measured remaining blips were single-frame falls of 5-8 LSB that the rise limit then had to walk
  back (14 in 45.5 engaged minutes). A SMALL fall is walked down at the mirror rate; big lifts and exact zeros stay
  immediate so the safety direction is unchanged."""

  def test_small_fall_is_walked_down_not_instant(self):
    v = 30.
    step = gi.get_pedal_rate_down(v) * gi.DT_CTRL
    out = gi.rate_limit_pedal_command(0.05, 0.07, v)      # 0.02 = ~5 LSB
    assert out == pytest.approx(0.07 - step, abs=1e-9)

  def test_fall_at_the_lsb_boundary_is_still_smoothed(self):
    v = 25.
    step = gi.get_pedal_rate_down(v) * gi.DT_CTRL
    out = gi.rate_limit_pedal_command(0.10, 0.10 + gi.PEDAL_FALL_BLIP_LSB / 255., v)
    assert out == pytest.approx(0.10 + gi.PEDAL_FALL_BLIP_LSB / 255. - step, abs=1e-9)

  def test_large_lift_is_immediate(self):
    out = gi.rate_limit_pedal_command(0.02, 0.20, 30.)    # 0.18 = ~46 LSB, a real lift
    assert out == pytest.approx(0.02, abs=1e-9)

  def test_zero_still_falls_in_one_frame(self):
    assert gi.rate_limit_pedal_command(0., 0.05, 30.) == 0.

  def test_rise_limit_is_untouched(self):
    out = gi.rate_limit_pedal_command(0.30, 0.10, 30.)
    assert out == pytest.approx(0.10 + gi.get_pedal_rate_up(30.) * gi.DT_CTRL, abs=1e-9)


def _get_ci_rise_combo(rise: bool, delivery: bool = False, cont: bool = False):
  """CarInterface with the pedal armed, the 0042 lag on/off, and optionally the delivery law / FCA11 braking (the continuous
  negative branch of the pedal law), which are the two configs the re-review (N1) showed the lag could go above OFF."""
  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = {**BASE_FINGERPRINT, **REM}
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  params_list: list = [{"HyundaiGasInterceptor": True}]
  if delivery:
    params_list.append({"HyundaiPedalDeliveryLaw": True})
  if rise:
    params_list.append({"HyundaiGasRiseLag": True})
  if cont:
    params_list.append({"HyundaiFca11Brake": True})
  setup_interfaces(CarInterface, CP, CP_SP, params_list)
  assert CP_SP.enableGasInterceptor and CP_SP.fca11Brake is cont
  # NO assert on CP_SP.gasRiseLag here: on the 0040 tree the field does not exist, and the pin must then fail on the
  # BEHAVIOUR it protects (the two arms come out equal / the walk walks), not on a precondition.
  if delivery:
    assert CP_SP.pedalDeliveryLaw is True
  return CarInterface(CP, CP_SP)


def _get_ci_rise(rise: bool, pedal=REM):
  """CarInterface with the pedal armed and the 0042 ask lag (HyundaiGasRiseLag) on/off."""
  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = {**BASE_FINGERPRINT, **pedal}
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  params_list: list = [{"HyundaiGasInterceptor": True}]
  if rise:
    params_list.append({"HyundaiGasRiseLag": True})
  setup_interfaces(CarInterface, CP, CP_SP, params_list)
  return CarInterface, CP, CP_SP


class TestGasRiseLag42:
  """0042-Z: rise-only first-order lag on the accel ask (HyundaiGasRiseLag, default OFF).

  The lag lives BEFORE the pedal law, in the ASK domain, so these tests drive the real
  GasInterceptorCarController through CarInterface.apply (the same path the car runs) and read the state the law
  consumes. The wire-level OFF identity is checked against a filter pinned to identity (the deployed path).
  """
  V = 20.0
  SET_KPH = 108.

  def _ci(self, rise=True):
    CarInterface, CP, CP_SP = _get_ci_rise(rise)
    # the 0040 tree has no such field (and no filter): the ON arm there IS the OFF arm, so a test that pins the lag's
    # behaviour fails on it by VALUE - which is the point of a fail-before pin - not by AttributeError.
    assert getattr(CP_SP, "gasRiseLag", rise) is rise
    return CarInterface(CP, CP_SP)

  @staticmethod
  def _sp(mode=1):
    sp = structs.CarControlSP()
    sp.driveMode = int(mode)
    return sp

  def _run(self, CI, series):
    """[(accel, v_ego, long_active, brake, gas, v_cruise_kph)] per 100 Hz frame -> (gas_ask, gas) per frame."""
    out = []
    for i, (accel, v, active, brake, gas, vc) in enumerate(series):
      CC = structs.CarControl()
      CC.enabled = CC.latActive = True
      CC.longActive = bool(active)
      CC.actuators.accel = float(accel)
      CI.update([])
      CI.CS.out.vEgo = float(v)
      CI.CS.out.vCruise = float(vc)
      CI.CS.out.gearShifter = structs.CarState.GearShifter.drive
      CI.CS.out.brakePressed = bool(brake)
      CI.CS.out.gasPressed = bool(gas)
      CI.apply(CC.as_reader(), self._sp(1), i * int(DT_CTRL * 1e9))
      out.append((getattr(CI.CC, "gas_ask", float(accel)), CI.CC.gas))
    return out

  def _wire(self, CI, series):
    """The 0x700 command bytes per SEND SLOT (even frames) - what the pedal actually receives."""
    out = []
    for i, accel in enumerate(series):
      CC = structs.CarControl()
      CC.enabled = CC.latActive = CC.longActive = True
      CC.actuators.accel = float(accel)
      CI.update([])
      CI.CS.out.vEgo = 25.0
      CI.CS.out.vCruise = 108.
      CI.CS.out.brakePressed = False
      CI.CS.out.gasPressed = False
      _, sends = CI.apply(CC.as_reader(), self._sp(1), i * int(DT_CTRL * 1e9))
      for a, d, _ in sends:
        if a == gi.REMAPPED_IDS.command_addr:
          out.append((i, bytes(d)))
    return out

  # ---- the switch ---------------------------------------------------------------------------------------------------
  def test_param_defaults_off_and_reads_the_key(self):
    _, _, off = _get_ci_rise(False)
    # `getattr`: on the 0040 tree the field does not exist at all, and the pin must fail BY VALUE there, not by
    # AttributeError (Opus re-review: 4 of the fail-before failures were AttributeErrors).
    assert getattr(off, "gasRiseLag", None) is False
    assert off.enableGasInterceptor is True
    for val, want in ((True, True), ("1", True), (b"1", True), (False, False), ("0", False), ("true", False), (2, False)):
      fingerprint = {i: {} for i in range(8)}
      fingerprint[0] = {**BASE_FINGERPRINT, **REM}
      CarInterface = interfaces[CAR_UNDER_TEST]
      CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
      CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
      setup_interfaces(CarInterface, CP, CP_SP,
                       [{"HyundaiGasInterceptor": True}, {"HyundaiGasRiseLag": val}])
      assert CP_SP.gasRiseLag is want, (val, CP_SP.gasRiseLag)

  # ---- the behaviours the brief names --------------------------------------------------------------------------------
  def test_rise_is_lagged_and_bounded_by_the_ask(self):
    CI, CI_off = self._ci(True), self._ci(False)
    series = [(0.0, self.V, True, False, False, self.SET_KPH)] * 2 + \
             [(1.0, self.V, True, False, False, self.SET_KPH)] * 60
    out = self._run(CI, series)
    ref = self._run(CI_off, series)
    # PEDAL domain first, so this fails on the 0040 tree by VALUE (equal arms), not by AttributeError:
    d = [o[1] - f[1] for o, f in zip(out, ref)]
    assert max(d) <= 0. and min(d) < -1e-3      # the lag holds the pedal back, and NEVER above the unlagged one
    asks = [o[0] for o in out]
    # first rise frame: one dt of a first-order response at the shipped tau, NOT the ask
    assert asks[2] == pytest.approx(1.0 - np.exp(-DT_CTRL / gi.GAS_RISE_LAG_TAU_S), abs=1e-9)
    assert asks[2] < 0.03
    # monotone, strictly below the ask, and exactly the closed form at 0.60 s (60 frames at 100 Hz)
    for prev, cur in zip(asks[2:], asks[3:]):
      assert prev <= cur < 1.0
    assert asks[-1] == pytest.approx(1.0 - np.exp(-0.60 / gi.GAS_RISE_LAG_TAU_S), abs=2e-3)
    assert gi.GAS_RISE_LAG_TAU_S == pytest.approx(0.45)     # the swept winner, not lane Y's 0.6

  def test_fall_passes_through_on_the_same_frame(self):
    CI, CI_off = self._ci(True), self._ci(False)
    up = [(0.0, self.V, True, False, False, self.SET_KPH)] * 2 + \
         [(1.0, self.V, True, False, False, self.SET_KPH)] * 100
    out = self._run(CI, up)
    ref = self._run(CI_off, up)
    d = [o[1] - f[1] for o, f in zip(out, ref)]
    assert max(d) <= 0. and min(d) < -1e-3            # still lagging upward (PEDAL domain, by value)
    for ask, want in ((0.2, 0.2), (0.0, 0.0), (-1.0, -1.0), (-2.0, -2.0)):
      CI.update([])
      CC = structs.CarControl()
      CC.enabled = CC.latActive = CC.longActive = True
      CC.actuators.accel = ask
      CI.CS.out.vEgo = self.V
      CI.CS.out.vCruise = self.SET_KPH
      CI.apply(CC.as_reader(), self._sp(1), 0)
      assert CI.CC.gas_ask == pytest.approx(want, abs=2e-6), (ask, CI.CC.gas_ask)   # the FALL frame IS the ask

  def test_reset_on_takeover_standstill_and_inactive(self):
    for name, frame in (("driver brake", (1.0, self.V, True, True, False, self.SET_KPH)),
                        ("driver gas", (1.0, self.V, True, False, True, self.SET_KPH)),
                        ("standstill", (1.0, 0.0, True, False, False, self.SET_KPH)),
                        ("inactive", (0.0, self.V, False, False, False, self.SET_KPH))):
      CI = self._ci(True)
      warm = [(0.0, self.V, True, False, False, self.SET_KPH)] * 2 + \
             [(0.6, self.V, True, False, False, self.SET_KPH)] * 10
      warm_out = self._run(CI, warm)
      assert warm_out[-1][0] < 0.6                                   # lagging before the reset (a value, not an attr)
      ask = self._run(CI, [frame])[0][0]
      assert ask == pytest.approx(frame[0], abs=2e-6), (name, ask)   # re-seeded to the current ask

  def test_rolling_reengage_starts_at_its_own_ask(self):
    """Opus defect 3 / probe P2: on the car LongControl outputs 0 while inactive, so the old reset re-seeded the
    state to 0 on every inactive frame and the first active frame was a rise FROM 0 (20 m/s, raw 0.5 -> 0.0083).
    Realistic asks here: 0 on the inactive frames, and the re-engagement must land on its own ask."""
    CI = self._ci(True)
    out = self._run(CI, [(0.0, 20.0, False, False, False, 255.)] * 50 +
                        [(0.5, 20.0, True, False, False, 255.)] * 5)
    assert out[50][0] == pytest.approx(0.5, abs=2e-6)     # NOT 0.0083
    assert out[50][1] == pytest.approx(self._run(self._ci(False), [(0.0, 20.0, False, False, False, 255.)] * 50 +
                                                              [(0.5, 20.0, True, False, False, 255.)] * 1)[50][1],
                                        abs=1e-9)
    # a stale value is still never carried in: the state re-seeds to whatever the first active frame asks
    CI = self._ci(True)
    out = self._run(CI, [(0.0, 20.0, True, False, False, 255.)] * 30 +
                        [(0.9, 20.0, True, False, False, 255.)] * 20 +
                        [(0.0, 20.0, False, False, False, 255.)] * 3 +
                        [(0.4, 20.0, True, False, False, 255.)])
    assert out[-1][0] == pytest.approx(0.4, abs=2e-6)

  def test_pedal_never_exceeds_the_unlagged_pedal(self):
    """Opus defect 1 / probe P1: the small-fall walk started from the LOWER lagged level and held the pedal above the
    unlagged law (+7.4 LSB, 13 frames at v=15, ask 0 -> +0.2 for 0.2 s -> -0.1). The lag may only hold a rise back, so
    on every frame of the whole grid the lagged pedal must be <= the pedal the unlagged law commands."""
    worst = -1e9
    below = 0
    for v in (8., 15., 25.):
      for a1 in (0.2, 0.3, 1.0):
        for n1 in (20, 50):
          for a2 in (0.1, 0.0, -0.1, -0.6):
            series = [(0.0, v, True, False, False, 255.)] * 60 + [(a1, v, True, False, False, 255.)] * n1 + \
                     [(a2, v, True, False, False, 255.)] * 40
            on = self._run(self._ci(True), series)
            off = self._run(self._ci(False), series)
            d = [o[1] - f[1] for o, f in zip(on, off)]
            worst = max(worst, max(d))
            below += sum(1 for x in d if x < -1e-6)
    assert worst <= 0., worst            # NEVER above the unlagged pedal, on any frame
    assert below > 100                   # ... and the lag really is in play (the check is not vacuous)

  def test_pedal_never_exceeds_with_the_cont_law_on(self):
    """Opus re-review N1a: the continuous branch's `accel < 0.` read the LAGGED ask, so on a sign crossing (raw >= 0, lagged still
    < 0) ON took the continuous negative branch and OFF the positive one; that branch carries no soft re-entry, so ON
    came back onto the gas FASTER than OFF (+21.7 LSB for ~100 frames at 22 m/s). The selector must read the RAW ask.
    Mutation pin: `accel_raw` -> `accel` on that line fails here by value."""
    series = [(0.3, 22.0, True, False, False, 255.)] * 40 + \
             [(-0.3, 22.0, True, False, False, 255.)] * 150 + \
             [(0.3, 22.0, True, False, False, 255.)] * 100
    on = self._run(_get_ci_rise_combo(True, cont=True), series)
    off = self._run(_get_ci_rise_combo(False, cont=True), series)
    d = [o[1] - f[1] for o, f in zip(on, off)]
    assert max(d) <= 0., max(d)          # NEVER above the OFF pedal on the config the car runs (FCA11 braking on)
    assert min(d) < -1e-3                # ... and the lag is in play (not vacuous)
    # the crossing frame is a real crossing: the lagged ask is still negative while the raw ask is +0.3
    assert on[190][0] < 0.

  def test_pedal_never_exceeds_with_the_delivery_law_on(self):
    """Opus re-review N1b: the delivery law's shallow-band fall bound (`if accel < 0. and weight > 0. ...`) read the
    LAGGED ask, so on a lagging frame whose raw ask had crossed back to +0.02 ON walked the lift from 0.343 while OFF
    dropped at once (0.346 -> 0.129): +54.6 LSB for ~0.5 s, a delayed lift. Mutation pin for that line."""
    series = [(0.8, 20.0, True, False, False, 255.)] * 300 + \
             [(-0.003, 20.0, True, False, False, 255.)] * 10 + \
             [(0.02, 20.0, True, False, False, 255.)] * 60
    on = self._run(_get_ci_rise_combo(True, delivery=True), series)
    off = self._run(_get_ci_rise_combo(False, delivery=True), series)
    d = [o[1] - f[1] for o, f in zip(on, off)]
    assert max(d) <= 0., max(d)
    assert min(d) < -1e-3
    assert on[310][0] < 0.               # the lagged ask is still negative on the crossing frame

  def test_cont_branch_small_fall_is_not_walked_with_the_lag_on(self):
    """Mutation pin for the cont-branch `small_falls=` argument (it was unpinned: mutating only that site passed).
    With the feature ON the walk is off on EVERY frame, not only on the transparent ones (N2), so a fall inside the 8 LSB
    blip band lands on the law target in one frame instead of being walked down from the LAGGED pedal."""
    v = 22.0
    coast, hold = gi.fca11_cont_coast(v), gi.get_hold_command(v)
    a1 = -0.02
    a2 = -(abs(a1) + (4.0 / 255.) * coast / hold)      # a 4 LSB fall from the first ask's own target
    CI = _get_ci_rise_combo(True, cont=True)
    self._run(CI, [(a1, v, True, False, False, 255.)] * 40)
    prev = CI.CC.gas
    pedal = self._run(CI, [(a2, v, True, False, False, 255.)])[0][1]
    target = hold * max(0., 1. - abs(a2) / coast)
    assert 0. < prev - target <= gi.PEDAL_FALL_BLIP_LSB / 255.     # inside the walk band: the pin is not vacuous
    assert pedal == pytest.approx(target, abs=1e-9)                # ... and it is NOT walked (mutant: walked)

  def test_launch_latch_clear_reads_the_raw_ask(self):
    """The launch-latch CLEAR (`elif accel_raw <= 0.`). Under a RISE-ONLY filter this read is provably equivalent to
    the lagged one - the filter can never output a positive ask on a frame whose raw ask is <= 0 (invariant below), so
    no reachable state, and no mutation to `accel`, can be distinguished here. The pin is therefore the invariant plus
    the reachable clear; if the filter ever gains an overshoot or a hold, this fails and the raw read becomes load
    bearing. (Stated in lane-Z3/STATE.md: the brief's "mutate the CLEAR and a test fails" is not satisfiable.)"""
    CI = self._ci(True)
    self._run(CI, [(0.6, 2.0, True, False, False, 108.)] * 20)
    assert CI.CC.gas_launching is True
    out = self._run(CI, [(0.0, 2.0, True, False, False, 108.)])
    assert out[0][0] == pytest.approx(0.0, abs=1e-9)     # the fall reaches the ask on the same frame ...
    assert CI.CC.gas_launching is False                  # ... and clears the latch
    filt = getattr(gi, "filter_gas_rise", None)
    assert filt is not None                              # value failure on a tree without the filter
    rng = np.random.default_rng(7)
    state, bad = 0.0, 0
    for raw in np.clip(np.cumsum(rng.normal(0., 0.2, 20000)), -2., 2.):
      state = filt(float(raw), state)
      bad += int(raw <= 0. and state > 0.)
    assert bad == 0                                      # the raw and lagged reads agree in sign

  def test_never_exceeds_max_ask_prev_on_a_rise_and_equals_the_ask_on_a_fall(self):
    """Through the real controller (Opus defect 6): the pure function was pinned, the path the car runs was not."""
    rng = np.random.default_rng(42)
    ask = 0.0
    series = []
    for _ in range(1200):
      ask = float(np.clip(ask + rng.normal(0., 0.15) * (1. if rng.random() < 0.05 else 0.05), -2.0, 2.0))
      series.append((ask, 20.0, True, False, False, 255.))
    CI, CI_off = self._ci(True), self._ci(False)
    out = self._run(CI, series)
    ref = self._run(CI_off, series)
    rises = falls = 0
    prev_state = 0.0
    for (want, _v, _a, _b, _g, _c), (got, pedal), (_x, pedal_off) in zip(series, out, ref):
      if want <= prev_state + 1e-9:                          # transparent frame: the ask IS the state
        assert got == pytest.approx(want, abs=2e-6), (want, got)
        falls += 1
      else:
        assert prev_state <= got <= want + 2e-6, (prev_state, got, want)   # never ABOVE the ask
        rises += 1
      assert got <= want + 2e-6                        # never ABOVE the ask, never a new accel
      assert pedal <= pedal_off + 1e-9, (want, pedal, pedal_off)
      prev_state = got
    assert rises > 100 and falls > 100
    # the pure function keeps its own exact bound too
    filt = getattr(gi, "filter_gas_rise", None)
    assert filt is not None, "the rise filter must exist"     # a VALUE failure on a tree without it, not AttributeError
    prev = 0.0
    for a in (0.3, 0.9, 0.2, -1.0, 0.4):
      o = filt(a, prev)
      assert (o == a) if a <= prev else (prev <= o <= a)
      prev = o

  def test_overspeed_latch_uses_the_raw_ask(self):
    """Opus defect 2 / probe P3: 21 m/s over a 72 km/h set, raw ask -0.4 -> +0.2. With the LAGGED ask in the release
    pair the latch held for 150 frames (ON) where OFF released on 0; both arms must now agree."""
    series = [(0.3, 21.0, True, False, False, 255.)] * 40 + \
             [(-0.4, 21.0, True, False, False, 255.)] * 80 + \
             [(0.2, 21.0, True, False, False, 72.)] * 150
    CI, CI_off = self._ci(True), self._ci(False)
    on, off = self._run(CI, series), self._run(CI_off, series)
    tail = slice(120, None)
    rel_on = sum(1 for o in on[tail] if o[1] == 0.)
    rel_off = sum(1 for o in off[tail] if o[1] == 0.)
    assert rel_on == rel_off == 0, (rel_on, rel_off)
    # the lagged ask is still below the exit threshold on those frames - the decision came from the RAW one
    assert on[-1][0] < gi.OVERSPEED_EXIT_ACCEL
    assert on[-1][1] > 0. and off[-1][1] > 0.

  def test_launch_latch_uses_the_raw_ask(self):
    """Mutation pin for l.829-831: replace `accel_raw` with the lagged `accel` there and this fails by VALUE.
    Negative ask -> +0.6 at 2 m/s: the raw ask is a launch request while the lagged ask is still negative."""
    CI = self._ci(True)
    out = self._run(CI, [(-0.5, 2.0, True, False, False, 108.)] * 20 + [(0.6, 2.0, True, False, False, 108.)] * 20)
    assert out[20][0] < 0.                     # the lagged ask has not crossed zero yet ...
    assert CI.CC.gas_launching is True         # ... but the launch latch is on: it reads the RAW ask

  def test_reentry_latch_uses_the_raw_ask(self):
    """Mutation pin for l.869: replace `accel_raw` with the lagged `accel` in `reentry=` and this fails by VALUE -
    the rise would be limited to the soft-reentry rate (hold/1.0 s) instead of the jerk rate."""
    CI = self._ci(True)
    out = self._run(CI, [(0.0, 30.0, True, False, False, 100.)] * 20 + [(0.8, 30.0, True, False, False, 100.)] * 20)
    assert out[25][0] < gi.OVERSPEED_EXIT_ACCEL          # lagged ask below the deliberate threshold ...
    steps = 5                                            # ... five frames after the step
    jerk = gi.get_pedal_rate_up(30.) * DT_CTRL           # per frame
    soft = gi.get_pedal_reentry_rate(30.) * DT_CTRL      # per frame
    assert jerk > 3. * soft                              # the two paths are separable
    assert out[20 + steps][1] == pytest.approx((steps + 1) * jerk, abs=1e-4)

  # ---- Fable follow-ups: the two named corners and the locality of the lagged ask ----------------------------------
  def test_partial_fall_below_the_previous_ask_keeps_rising_at_tau(self):
    """Fable follow-up 1: the raw ask FALLS but stays ABOVE the lagged state (raw 0.8 -> 0.6 while the lagged ask is
    0.4). The filter compares the ask with its own previous OUTPUT, never with the previous ask, so that frame is a
    RISE and the answer is (c) - the ask KEEPS RISING at tau toward 0.6. It does not jump to the raw ask (a) and does
    not hold at the old state (b). Pinned through the real controller, then the pure function with the brief's exact
    numbers. The cost is a delay on a reduction only: the output never goes above the ask (counted in lane-Z4/STATE.md
    over 197 and 198)."""
    tau = getattr(gi, "GAS_RISE_LAG_TAU_S", 0.45)          # no AttributeError on a tree without the feature
    alpha = 1. - np.exp(-DT_CTRL / tau)
    CI = self._ci(True)
    # state through the controller: 0.8 (lag settles) -> one 0.4 frame (a FALL passes through: state IS 0.4)
    # -> one 0.8 frame (state 0.4088: the "0.4" of the brief) -> then the partial fall to 0.6.
    self._run(CI, [(0.8, 20.0, True, False, False, 255.)] * 200)
    lead = self._run(CI, [(0.4, 20.0, True, False, False, 255.)] +
                         [(0.8, 20.0, True, False, False, 255.)])
    prev = lead[-1][0]
    assert prev == pytest.approx(0.4 + 0.4 * alpha, abs=2e-6)      # the lagged state, just under the brief's 0.4
    tail = self._run(CI, [(0.6, 20.0, True, False, False, 255.)] * 200)
    assert tail[0][0] != pytest.approx(0.6, abs=1e-6)              # NOT (a): no jump to the raw ask
    assert tail[0][0] != pytest.approx(prev, abs=1e-9)             # NOT (b): no hold
    assert tail[0][0] == pytest.approx(prev + (0.6 - prev) * alpha, abs=2e-6)   # (c): one tau step toward 0.6
    asks = [prev] + [t[0] for t in tail]
    assert all(b > a for a, b in zip(asks[:-1], asks[1:]))         # keeps rising, monotonically ...
    assert max(asks) <= 0.6 + 2e-6                                 # ... never above the new ask (no overshoot) ...
    assert tail[-1][0] > 0.99 * 0.6                                # ... and it does converge to it
    # the pedal follows the ask, so it keeps rising after the raw ask has fallen: this IS the cost of case (c)
    assert sum(1 for a, b in zip(tail[:-1], tail[1:]) if b[1] > a[1] + 1e-12) > 20
    filt = getattr(gi, "filter_gas_rise", None)
    assert filt is not None, "the rise filter must exist"          # value failure, not AttributeError, on 0040
    assert filt(0.6, 0.4) == pytest.approx(0.4 + 0.2 * alpha, abs=2e-6)   # (c) from exactly the brief's numbers

  def test_negative_input_corner_clamps_the_pedal_and_never_exceeds_off(self):
    """Fable follow-up 2: raw -0.5 -> +0.5 at 20 m/s while the lagged ask is still NEGATIVE for a few hundred ms
    (measured: 31 frames = 0.31 s). Through the real controller, in the configs the car runs: in the deployed and
    cont_law arms the pedal law's negative branch commands EXACTLY zero pedal for that lagged ask, and on no frame is
    ON above OFF. With the delivery law the negative branch IS the plateau floor by design (that law commands the
    floor for any negative ask - OFF does the same when its own ask is negative), so ON sits on the floor, 2.55 LSB,
    and is still never above OFF. That is the one place where "clamps to zero" is the switch's config, not the law."""
    series = [(-0.5, 20.0, True, False, False, 255.)] * 100 + [(0.5, 20.0, True, False, False, 255.)] * 120
    v = 20.0
    # the deployed law's OWN zero crossing for a decel ask (pedal = scale*ask + hold, clipped at 0): at/below this the
    # law commands exactly nothing, so that is the stretch where "the +0.5 raw ask has not leaked" is checkable.
    zero_ask = -gi.get_hold_command(v) / gi.get_pedal_scale(v)
    for name, kw in (("deployed", {}), ("cont_law", {"cont": True}), ("delivery", {"delivery": True})):
      on = self._run(_get_ci_rise_combo(True, **kw), series)
      off = self._run(_get_ci_rise_combo(False, **kw), series)
      neg = sum(1 for o in on[100:] if o[0] < 0.)
      assert neg > 20, (name, neg)                       # the corner is real: a few hundred ms of negative lagged ask
      d = [o[1] - f[1] for o, f in zip(on, off)]
      assert max(d) <= 0., (name, max(d))                # NEVER above the OFF pedal, on any frame
      assert min(d) < -1e-3, name                        # ... and the lag is really in play (not vacuous)
      if name == "delivery":
        # this law's negative branch is the plateau floor by DESIGN (OFF commands the same floor for the same negative
        # ask), so ON sits on the floor instead of 0 - and still under OFF, checked above.
        assert 0. < max(o[1] for o in on[100:100 + neg]) < max(f[1] for f in off[100:100 + neg])
      else:
        deep = [o for o in on[100:100 + neg] if o[0] <= zero_ask]
        assert len(deep) > 2, (name, len(deep))            # real deep-decel frames AFTER the raw ask went positive
        assert all(o[1] == 0. for o in deep), (name, [o[1] for o in deep])   # ... and the pedal is EXACTLY 0 there
      assert on[-1][1] > 0.                              # the pedal does come back once the ask is really positive

  def test_lagged_ask_never_reaches_the_actuators_output_or_the_logged_accel(self):
    """Fable follow-up 3: the lagged ask is LOCAL to the pedal law. The plan ask (`CC.actuators.accel`) is only read -
    it is not rewritten - and the Actuators the car publishes/logs carries the RAW ask's own path (here the SCC
    jerk-limited `actual_accel`, fed from CC.actuators.accel), never the lagged value. Checked field by field against
    the OFF arm on a lagging series, so a drive can compare raw-ask variance ON vs OFF and see exactly zero
    difference. (There is no log field for the lagged ask, and adding one is a cereal schema change - see
    lane-Z4/STATE.md.)"""
    series = [(0.0, 20.0, True, False, False, 255.)] * 20 + \
             [(0.6, 20.0, True, False, False, 255.)] * 40 + \
             [(-0.1, 20.0, True, False, False, 255.)] * 20 + \
             [(0.9, 20.0, True, False, False, 255.)] * 40
    on_ci, off_ci = self._ci(True), self._ci(False)
    sp = self._sp(1)
    lagging = 0
    for i, (accel, v, active, brake, gas, vc) in enumerate(series):
      rows = []
      for CI in (on_ci, off_ci):
        CC = structs.CarControl()
        CC.enabled = CC.latActive = True
        CC.longActive = bool(active)
        CC.actuators.accel = float(accel)
        CI.update([])
        CI.CS.out.vEgo = float(v)
        CI.CS.out.vCruise = float(vc)
        CI.CS.out.brakePressed = bool(brake)
        CI.CS.out.gasPressed = bool(gas)
        acts, _ = CI.apply(CC.as_reader(), sp, i * int(DT_CTRL * 1e9))
        assert float(CC.actuators.accel) == pytest.approx(accel, abs=1e-6)   # the plan ask is not rewritten (Float32)
        lagged = getattr(CI.CC, "gas_ask", accel)                            # None on 0040 -> the raw ask
        rows.append((acts, lagged))
      on_acts, on_lagged = rows[0]
      off_acts = rows[1][0]
      for fld in ("accel", "gas", "brake", "torque", "torqueOutputCan", "speed"):
        a, b = float(getattr(on_acts, fld)), float(getattr(off_acts, fld))
        assert a == b, (fld, i, a, b)                                     # ON == OFF in every logged field
      if on_lagged < accel - 1e-3:                                        # a frame the lag really is holding back
        lagging += 1
        assert float(on_acts.accel) != pytest.approx(float(on_lagged), abs=1e-6)   # the lagged ask is NOT logged
    assert lagging > 20                                                  # not vacuous: the series does lag

  # ---- the switch, and OFF = the deployed path ----------------------------------------------------------------------

  def test_off_is_the_deployed_path_and_bypassing_the_lag_reproduces_it(self):
    series = ([(1.2, 1.0)] * 40 + [(0.0, 18.0)] * 60 +
              [(0.3 if k % 7 else 0.06, 25.0) for k in range(400)] +
              [(-0.05 if k % 4 else -0.20, 25.0) for k in range(100)] + [(0.9, 25.0)] * 60)
    rows = [(a, v, True, False, False, 108.) for a, v in series]
    off = self._wire(self._ci(False), [a for a, _ in series])
    # the OFF controller's ask state IS the raw ask on every frame
    CI_off = self._ci(False)
    asks = self._run(CI_off, rows)
    assert all(o[0] == pytest.approx(a, abs=2e-6) for o, (a, _v) in zip(asks, series))
    assert len(off) == len([1 for i, _ in enumerate(series) if i % 2 == 0])
    # the real filter DOES change the wire on that same series (the test is not vacuous). FIRST, so that on a tree
    # without the feature this fails by VALUE (ON wire == OFF wire) instead of at the state attribute below.
    assert self._wire(self._ci(True), [a for a, _ in series]) != off
    assert getattr(CI_off.CC, "_gas_lagging", None) is False      # the lag never marks an OFF frame
    # bypassing the flag on an ON controller IS the deployed path, byte for byte: nothing of 0042 runs outside its block
    CI_bypass = self._ci(True)
    CI_bypass.CC.gas_rise_lag = False
    assert self._wire(CI_bypass, [a for a, _ in series]) == off


# ---- 0047: the MEASURED low/mid-speed hold table (HyundaiPedalHoldFit, default OFF) --------------------------------

def _get_ci_hold(fit: bool, pedal=REM):
  """CarInterface with the pedal armed and the 0047 hold-fit switch on/off."""
  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = {**BASE_FINGERPRINT, **pedal}
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  params_list: list = [{"HyundaiGasInterceptor": True}]
  if fit:
    params_list.append({"HyundaiPedalHoldFit": True})
  setup_interfaces(CarInterface, CP, CP_SP, params_list)
  assert CP_SP.enableGasInterceptor
  return CarInterface, CP, CP_SP


# the car's as-found pedal-path keys (BRIEF-fix-2026-11-19.md), the same list sim/hold-fix2/lawsim.py uses
DEPLOYED_KEYS_47 = {"HyundaiGasInterceptor": True, "HyundaiPedalDeliveryLaw": True, "HyundaiGasRiseLag": True,
                    "HyundaiFca11Brake": True, "HyundaiFca11PedalGuard": 1}


def _get_ci_hold47(fit: bool, overrides=None):
  """CarInterface with the car's as-found pedal keys and the 0047 hold-fit switch on/off."""
  fingerprint = {i: {} for i in range(8)}
  fingerprint[0] = {**BASE_FINGERPRINT, **REM}
  CarInterface = interfaces[CAR_UNDER_TEST]
  CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False,
                                     docs=False)
  keys = {**DEPLOYED_KEYS_47, **(overrides or {})}
  setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in keys.items()] + [{"HyundaiPedalHoldFit": bool(fit)}])
  return CarInterface, CP, CP_SP


def _wire_pedal(w):
  """0x700/0x200 command bytes -> the commanded pedal fraction (the encoding replay_real/lawsim decode)."""
  if w is None:
    return np.nan
  raw = (w[0] << 8) | w[1]
  return (raw * 0.11855 - 55.126) / 255. if raw > 0 else 0.


class _Hold47Arm:
  """One controller of the 0047 two-mode comparison, stepped through the REAL create_gas_command with a fresh camera
  frame, so the FCA11 brake law really brakes (the same _Fca11CS / _fca11_cam_frame doubles the integration tests use).

  Per frame it records the published pedal `gas`, the DEPLOYED law's pedal `_gas_law` (None on a pre-0047 tree, so the
  pins fail BY VALUE there instead of by AttributeError), the four latches, the 0x700/0x200 command bytes and the 0x38D
  brake bytes.
  """

  def __init__(self, fit: bool, overrides=None):
    CarInterface, CP, CP_SP = _get_ci_hold47(fit, overrides)
    self.CI = CarInterface(CP, CP_SP)
    assert self.CI.CC.hold_fit is bool(fit)
    self.cs = _Fca11CS(v_ego=10., cam=(0, _fca11_cam_frame(alive=5)))
    self.cs.fca11_lead_drel_m = None
    self.cs.fca11_lead_vrel_mps = None
    self.frame = 0

  def step(self, ask, v, vc=255.0, lead=None, active=True, fault=0, gas_pressed=False, brake_pressed=False,
           personality=1, drive_mode=1):
    cs = self.cs
    cs.out.vEgo = float(v)
    cs.out.vCruise = float(vc)
    cs.out.gasPressed = bool(gas_pressed)
    cs.out.brakePressed = bool(brake_pressed)
    cs.interceptor_state = int(fault)
    if lead is None:
      cs.fca11_lead_drel_m = cs.fca11_lead_vrel_mps = None
      cs.fca11_lead_closing = False
    else:
      cs.fca11_lead_drel_m, cs.fca11_lead_vrel_mps = float(lead[0]), float(lead[1])
      cs.fca11_lead_closing = float(lead[1]) < -0.5
    cc = structs.CarControl()
    cc.enabled = cc.latActive = True
    cc.longActive = bool(active)
    cc.actuators.accel = float(ask)
    sends = self.CI.CC.create_gas_command(cc.as_reader(), cs, self.frame, 0, int(personality), int(drive_mode))
    self.frame += 1
    C = self.CI.CC
    has_law = hasattr(C, "_gas_law")
    brk = [bytes(d) for a, d, _ in sends if a == 0x38D]
    ped = [bytes(d) for a, d, _ in sends if a == gi.REMAPPED_IDS.command_addr]
    return dict(gas=float(C.gas), law=(float(C._gas_law) if has_law else None),
                wire=(ped[0] if ped else None), brake=(brk[0] if brk else None),
                latches=(bool(C.overspeed_released), bool(C.coast_zero_latched), bool(C.gas_launching),
                         bool(C.fca11_brake.gas_hold)))


def _two_mode_scan(off, on, tol_lsb=0.5):
  """Every frame: the deployed pedal inside the ON controller is OFF's pedal BITWISE, ON's published pedal is <= it,
  the four latches are equal, the 0x38D frames are byte-identical and the pedal wire is never above OFF's. Returns the
  numbers instead of asserting, so a RED run prints the defect's size."""
  res = dict(frames=len(off), worst_lsb=-1e9, first_pos=None, n_pos=0, n_law=0, n_latch=0, n_brake=0, n_wire=0,
             n_above_law=0, n_clear=0, worst_wire_lsb=-1e9)
  for i, (a, b) in enumerate(zip(off, on)):
    d = (b["gas"] - a["gas"]) * 255.
    res["worst_lsb"] = max(res["worst_lsb"], d)
    if d > tol_lsb:
      res["n_pos"] += 1
      if res["first_pos"] is None:
        res["first_pos"] = i
    if a["law"] is not None and b["law"] is not None:
      if b["law"] != a["gas"]:          # bitwise: same code, same carried state
        res["n_law"] += 1
      if not b["gas"] <= b["law"]:
        res["n_above_law"] += 1
    if b["latches"] != a["latches"]:
      res["n_latch"] += 1
    if b["brake"] != a["brake"]:
      res["n_brake"] += 1
    wa, wb = _wire_pedal(a["wire"]), _wire_pedal(b["wire"])
    if a["gas"] > 0. and a["wire"] is not None and wa == 0.:
      res["n_clear"] += 1                     # a fault CLEAR frame: the slot carried zero while the pedal was live
    if not (np.isnan(wa) and np.isnan(wb)):
      dw = (wb - wa) * 255. if (np.isfinite(wa) and np.isfinite(wb)) else 0.
      res["worst_wire_lsb"] = max(res["worst_wire_lsb"], dw)
      if dw > tol_lsb:
        res["n_wire"] += 1
  return res


class TestPedalHoldFit47:
  """0047: the pedal law's hold feedforward (the pedal fraction it commands at accel = 0) re-measured from the car's logs.

  The deployed table's 5-15 m/s leg came from a driver STEADY-PEDAL fit that over-reads (it pools accelerating
  frames), so at ask 0 the car accelerated instead of holding: median +0.19 m/s^2 over 25 routes / 390 segments /
  298,341 foot-off frames, peaking at +0.29 at 4-7 m/s, and +0.07..+0.10 at 12-20 m/s
  (F-SIM-PEDAL-FF-2026-11-20.md). HOLD_FIT_* is the pedal that measured ZERO net accel in each band. It meets the
  deployed table exactly at 0 m/s and at 20 m/s and up, so the highway law and cruise hold are untouched.
  """

  # The REAL 2026-11-19 route 000001ac window 59:36.5-59:40.6 (10 Hz, engaged): vEgo 3.85 -> 5.30 m/s at ask 0.00 with
  # the pedal commanded 605-637 raw (0.071-0.080 pedal) - the creep behind the RV. ask is 0.00 for the whole window
  # apart from two one-frame dithers (0.058, 0.012) and the closing -0.07/-0.17.
  WIN_V = [3.852, 3.905, 3.981, 4.021, 4.067, 4.11, 4.157, 4.188, 4.238, 4.284, 4.324, 4.376, 4.4, 4.429,
           4.466, 4.535, 4.593, 4.627, 4.656, 4.68, 4.731, 4.779, 4.817, 4.85, 4.888, 4.928, 4.969, 5.017,
           5.077, 5.104, 5.145, 5.206, 5.26, 5.299]
  WIN_ASK = [0.542, 0.538, 0.131, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
             0.0, 0.058, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.012, 0.0, 0.0, 0.0, 0.0, 0.0,
             0.0, 0.0, 0.0, 0.0, -0.073, -0.165]

  def _ci(self, fit=True):
    CarInterface, CP, CP_SP = _get_ci_hold(fit)
    # getattr: on a pre-0047 tree the field does not exist at all and the pin must fail BY VALUE, not by AttributeError
    assert getattr(CP_SP, "pedalHoldFit", fit) is fit
    return CarInterface(CP, CP_SP)

  @staticmethod
  def _sp(mode=1):
    sp = structs.CarControlSP()
    sp.driveMode = int(mode)
    return sp

  def _gas(self, CI, series):
    """[(accel, v_ego)] per 100 Hz frame -> the controller's pedal command (fraction) per frame."""
    out = []
    for i, (accel, v) in enumerate(series):
      CC = structs.CarControl()
      CC.enabled = CC.latActive = CC.longActive = True
      CC.actuators.accel = float(accel)
      CI.update([])
      CI.CS.out.vEgo = float(v)
      CI.CS.out.vCruise = 255.
      CI.CS.out.brakePressed = False
      CI.CS.out.gasPressed = False
      CI.apply(CC.as_reader(), self._sp(1), i * int(DT_CTRL * 1e9))
      out.append(float(CI.CC.gas))
    return out

  def _gas_active(self, CI, frames):
    """[(accel, v_ego, long_active)] per 100 Hz frame -> the pedal command per frame; longActive varies, so an
    inactive frame commands 0 and closes the episode exactly as a real disengage does."""
    out = []
    for i, (accel, v, active) in enumerate(frames):
      CC = structs.CarControl()
      CC.enabled = CC.latActive = True
      CC.longActive = bool(active)
      CC.actuators.accel = float(accel)
      CI.update([])
      CI.CS.out.vEgo = float(v)
      CI.CS.out.vCruise = 255.
      CI.CS.out.brakePressed = False
      CI.CS.out.gasPressed = False
      CI.apply(CC.as_reader(), self._sp(1), i * int(DT_CTRL * 1e9))
      out.append(float(CI.CC.gas))
    return out

  def _wire(self, CI, series):
    """The 0x700 command bytes per SEND SLOT (even frames) - what the pedal actually receives."""
    out = []
    for i, (accel, v) in enumerate(series):
      CC = structs.CarControl()
      CC.enabled = CC.latActive = CC.longActive = True
      CC.actuators.accel = float(accel)
      CI.update([])
      CI.CS.out.vEgo = float(v)
      CI.CS.out.vCruise = 255.
      CI.CS.out.brakePressed = False
      CI.CS.out.gasPressed = False
      _, sends = CI.apply(CC.as_reader(), self._sp(1), i * int(DT_CTRL * 1e9))
      for a, d, _ in sends:
        if a == gi.REMAPPED_IDS.command_addr:
          out.append((i, bytes(d)))
    return out

  # ---- the switch ---------------------------------------------------------------------------------------------------
  def test_param_defaults_off_and_reads_the_key(self):
    _, _, off = _get_ci_hold(False)
    assert getattr(off, "pedalHoldFit", None) is False
    assert off.enableGasInterceptor is True
    for val, want in ((True, True), ("1", True), (b"1", True), (False, False), ("0", False), ("true", False), (2, False)):
      fingerprint = {i: {} for i in range(8)}
      fingerprint[0] = {**BASE_FINGERPRINT, **REM}
      CarInterface = interfaces[CAR_UNDER_TEST]
      CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
      CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False,
                                         docs=False)
      setup_interfaces(CarInterface, CP, CP_SP, [{"HyundaiGasInterceptor": True}, {"HyundaiPedalHoldFit": val}])
      assert CP_SP.pedalHoldFit is want, (val, CP_SP.pedalHoldFit)
    # a stale libparams (key absent -> None) is OFF, never an exception
    fingerprint = {i: {} for i in range(8)}
    fingerprint[0] = {**BASE_FINGERPRINT, **REM}
    CarInterface = interfaces[CAR_UNDER_TEST]
    CP = CarInterface.get_params(CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, CAR_UNDER_TEST, fingerprint, [], alpha_long=False, is_release_sp=False,
                                       docs=False)
    setup_interfaces(CarInterface, CP, CP_SP, [{"HyundaiGasInterceptor": True}])
    assert CP_SP.pedalHoldFit is False

  def test_table_shape_matches_the_measurement(self):
    """The fitted table is the measured zero-net-accel pedal per band, meets the deployed one at 0 and >= 20 m/s,
    and is strictly lower in between (that is the defect it corrects)."""
    assert gi.HOLD_FIT_BP[0] == 0. and gi.HOLD_FIT_V[0] == 0.          # any pedal at a standstill is uncommanded motion
    assert len(gi.HOLD_FIT_BP) == len(gi.HOLD_FIT_V)
    assert gi.HOLD_FIT_BP == sorted(gi.HOLD_FIT_BP)
    for v in (0., 20., 22., 25., 27., 30., 35., 40.):
      assert gi.get_hold_command(v, hold_fit=True) == pytest.approx(gi.get_hold_command(v), abs=1e-12), v
    for v in (2., 3., 4., 5., 6., 7., 8., 9., 10., 11., 12., 13., 14., 15., 16., 17., 18.):
      h_on, h_off = gi.get_hold_command(v, hold_fit=True), gi.get_hold_command(v)
      assert 0. < h_on < h_off, (v, h_on, h_off)
    # monotone non-decreasing below the highway junction (a hold table that dips would command a lift while speeding up)
    xs = [gi.get_hold_command(v, hold_fit=True) for v in (2., 4., 6., 8., 10., 12., 14., 16., 18., 20.)]
    assert xs == sorted(xs), xs
    # the measured zero-net-accel values at the breakpoints. UPDATED for 0047 REVISION 2 (F-HOLD-DERIVE-2026-11-20):
    # the table is now the DERIVED value AT each node (3/4/5/6/8 m/s moved from 0.044/0.049/0.057/0.060/0.060), so the
    # pins are the node values themselves rather than the first fit read at band midpoints.
    for v, want in ((2., 0.014), (3., 0.032), (4., 0.038), (5., 0.044), (6., 0.050), (8., 0.052), (10., 0.063),
                    (12., 0.066), (16., 0.070)):
      assert gi.get_hold_command(v, hold_fit=True) == pytest.approx(want, abs=1e-9), v
    # ... and each of the revised bands still lands on its DERIVED band hold within 0.005 pedal (the derivation's bins
    # are 1 cm wide and its route-clustered CI90 is 0.006-0.016, so 0.005 is the tight end of what a node can be held to)
    for v, want in ((3.5, 0.038), (4.5, 0.038), (5.5, 0.050), (7.5, 0.047), (9.0, 0.057)):
      assert gi.get_hold_command(v, hold_fit=True) == pytest.approx(want, abs=0.005), v
    # the DEPLOYED table is untouched by this patch (no global redefinition)
    assert gi.HOLD_CMD_V == [pytest.approx(x) for x in (0., 0.08, 0.085, 0.095, 0.1224, 0.1548, 0.1764, 0.2016)]

  # ---- OFF = the deployed law, byte for byte ------------------------------------------------------------------------
  def test_off_path_is_the_deployed_table_and_bypass_reproduces_it(self):
    series = ([(1.0, 2.0)] * 40 + [(0.0, 4.5)] * 60 + [(-0.2, 6.0)] * 40 + [(0.25, 8.0)] * 40 +
              [(0.0, 15.0)] * 60 + [(-0.4, 22.0)] * 40 + [(0.0, 26.0)] * 60 + [(0.6, 30.0)] * 40)
    off = self._wire(self._ci(False), series)
    # the ON controller with the flag bypassed IS the OFF controller, byte for byte
    ci_bypass = self._ci(True)
    ci_bypass.CC.hold_fit = False
    assert self._wire(ci_bypass, series) == off
    # ... and the real switch DOES move the wire on that same series (the test is not vacuous)
    assert self._wire(self._ci(True), series) != off
    # OFF's pedal command is the deployed law's, evaluated directly
    for accel, v in ((0.0, 4.5), (0.0, 10.0), (0.3, 6.0), (-0.15, 8.0)):
      assert gi.get_pedal_command(accel, v, gi.PERSONALITY_STANDARD, False) == pytest.approx(
        gi.get_pedal_command(accel, v), abs=1e-12)
      assert gi.get_hold_command(v, hold_fit=False) == pytest.approx(float(np.interp(v, gi.HOLD_CMD_BP, gi.HOLD_CMD_V)))

  def test_highway_is_bit_identical_20_ms_and_up(self):
    """20 m/s and up is the frozen highway law: ON must be identical to OFF on EVERY send slot, not approximately."""
    series = [(0.0, 20.0)] * 120 + [(0.4, 22.5)] * 80 + [(-0.3, 26.0)] * 80 + [(0.0, 30.0)] * 80 + [(0.8, 34.0)] * 80
    assert self._wire(self._ci(True), series) == self._wire(self._ci(False), series)

  @pytest.mark.parametrize("riselag", [True, False])
  def test_highway_rise_from_a_steady_pedal_is_bit_identical(self, riselag):
    """The highway law is identical DYNAMICALLY too, not only in the steady state the test above checks: from a steady
    pedal at a constant 20-36 m/s, through mild rises (< 0.5 m/s^2, the soft re-entry band), a deliberate rise and a dip,
    the switch-ON controller publishes OFF's pedal bit for bit and the same 0x700 bytes. RED on e04f25ed89, whose 20 m/s
    node was the literal 0.1224, one float ulp below the deployed 0.36 * 0.34: at 20-25 m/s ON's steady pedal then sat
    1 ulp under the deployed hold and only ON climbed on the soft re-entry cap (up to 1.49 LSB less for ~0.2 s)."""
    ov = {} if riselag else {"HyundaiGasRiseLag": False}
    for v in (20.0, 20.5, 21.0, 22.0, 22.5, 24.0, 25.0, 27.5, 30.0, 34.0, 36.0):
      rows = ([dict(ask=0.0, v=v)] * 300 + [dict(ask=0.3, v=v)] * 60 + [dict(ask=0.0, v=v)] * 200 +
              [dict(ask=0.45, v=v)] * 60 + [dict(ask=-0.2, v=v)] * 60 + [dict(ask=0.8, v=v)] * 60)
      off, on = self._pair(rows, ov)
      bad = [i for i, (a, b) in enumerate(zip(off, on)) if a["gas"] != b["gas"] or a["wire"] != b["wire"]]
      worst = max((a["gas"] - b["gas"]) * 255. for a, b in zip(off, on))
      assert not bad, (v, riselag, bad[0], len(bad), worst)
    # the fitted 20-35 m/s nodes ARE the deployed nodes (not retyped literals)
    assert list(gi.HOLD_FIT_BP[-4:]) == list(gi.HOLD_CMD_BP[-4:]) and list(gi.HOLD_FIT_V[-4:]) == list(gi.HOLD_CMD_V[-4:])

  def test_standstill_commands_exactly_zero(self):
    on = self._gas(self._ci(True), [(0.0, 0.0)] * 200 + [(-0.5, 0.0)] * 100)
    assert max(on) == 0.

  # ---- what it does to the incident window --------------------------------------------------------------------------
  def test_incident_window_creep_is_removed(self):
    """The 2026-11-19 59:37-59:40 fixture: the deployed law commands the hold that produced +0.23..+0.44 m/s^2; the
    fitted one commands the pedal that measured ~0 net accel there (11-20 m/s^2 per unit pedal at 4-6 m/s)."""
    rows = [(a, v) for a, v in zip(self.WIN_ASK, self.WIN_V) for _ in range(10)]   # 10 Hz fixture -> 100 Hz frames
    on = self._gas(self._ci(True), rows)
    off = self._gas(self._ci(False), rows)
    k0 = 30                                                          # the window opens on the +0.54 closing ask
    d = [o - n for o, n in zip(off[k0:], on[k0:])]
    assert min(d) > 0., min(d)                                       # ON is strictly less pedal on every creep frame
    assert 0.026 < float(np.median(d)) < 0.042, float(np.median(d))   # deployed 0.064-0.085 vs fitted 0.038-0.046 pedal
    # the measured plant gain at 4-6 m/s is 11.5-20 m/s^2 per unit pedal, so this is 0.17-0.44 m/s^2 of thrust the
    # deployed law was adding at ask 0 - the window measured +0.34 m/s^2 (aEgo) with a grade term of only +0.03
    assert 11.5 * float(np.median(d)) > 0.15, 11.5 * float(np.median(d))
    # ... and once the rate limiter has walked down, ON sits exactly on the fitted table (no artefact in the fixture)
    checked = settle = 0
    for i in range(50, len(rows) - 1):
      if rows[i][0] != 0.:                                           # the two one-frame ask dithers reset the settle
        settle = 0
        continue
      settle += 1
      if settle < 8:                                                 # a fall of <= 8 LSB is walked down over ~6 frames
        continue
      assert on[i] == pytest.approx(float(np.interp(rows[i][1], gi.HOLD_FIT_BP, gi.HOLD_FIT_V)), abs=0.002), (i, on[i])
      checked += 1
    assert checked > 200                                             # not vacuous: most of the window is ask 0.00

  # ---- the dip-then-rise direction invariant ------------------------------------------------------------------------
  def test_rise_out_of_a_dip_never_commands_more_than_the_deployed_law(self):
    """0047 FIX (dip-then-rise): ON must NEVER command more pedal than the deployed (OFF) law from the same state.

    The one path that broke this was the 17c soft re-entry cap. It was proportional to each arm's OWN hold, and a rise
    whose starting pedal sits BELOW both holds is the state where that is not monotone: the ON arm (lower hold) reaches
    its own hold FIRST, switches to the full jerk rate while the OFF arm is still on its slower cap, and overtakes it.
    Measured on the 0047 REVISION 1 code at 18 m/s, dip ask -0.02 for 10 frames, then ask +0.45: ON +12.137 LSB
    (= 0.0476 pedal, ~+0.17 m/s^2 for 0.24 s) ABOVE the deployed law - a state the pack's 1,088-point grid never built.
    RED on that code (the max assertion below fires at every combo); GREEN now for two independent reasons: the re-entry
    cap and its "reached the hold -> full rate" test use the DEPLOYED hold in both modes, and since REVISION 3 the
    published pedal is also min(fitted law, deployed law), so no cap behaviour can put it above the deployed law.
    """
    # the soft cap itself: the DEPLOYED hold / PEDAL_REENTRY_TIME_S in BOTH modes (this is the fix, at unit level)
    for v in (12., 15., 18., 19.):
      want = min(float(np.interp(v, gi.HOLD_CMD_BP, gi.HOLD_CMD_V)) / gi.PEDAL_REENTRY_TIME_S, gi.get_pedal_rate_up(v))
      assert gi.get_pedal_reentry_rate(v) == pytest.approx(want, abs=1e-12), v
      assert gi.rate_limit_pedal_command(0.20, 0.05, v, reentry=True) == pytest.approx(
        min(0.05 + want * DT_CTRL, 0.20), abs=1e-12), v
    # the trajectory, DRIVEN through the real controller (0047 REVISION 3: a poke of `CC.gas` no longer sets the
    # deployed state `_gas_law`, so the common state has to be reached the way a drive reaches it): settle at ask 0,
    # a short 0.10 m/s^2 dip that walks BOTH pedals down through the re-entry band, then the deliberate rise. The
    # assertion is the invariant, on every frame: ON never above the deployed law, and ON settles materially below it.
    worst = 9.
    for v, ask in ((18., 0.45), (17., 0.30), (16., 0.60), (14., 0.20)):
      rows = ([dict(ask=0.0, v=v)] * 300 + [dict(ask=-0.10, v=v)] * 6 + [dict(ask=ask, v=v)] * 250)
      off, on = self._pair(rows)
      d = [(a["gas"] - b["gas"]) * 255. for a, b in zip(off, on)]           # positive = ON commands LESS pedal
      assert min(d) >= -0.5, (v, ask, min(d))                                # never above the deployed command
      worst = min(worst, min(d))
      # ... and the two arms are not the same run: ON settles materially BELOW the deployed command
      assert d[-1] > 1.0, (v, d[-1])
    assert worst >= -0.5

  def test_negative_branch_stays_continuous_through_zero(self):
    """No step at ask 0: the continuous negative branch and the positive/hold branch meet on the SAME hold, so a
    dithering ask across zero cannot command a step (the 16a / review-C3 class of defect)."""
    ci = self._ci(True)
    out = []
    for a in [0.0, -0.02, 0.0, -0.05, 0.02, -0.10, 0.0] * 20:
      out.extend(self._gas(ci, [(a, 4.0)]))
    h = gi.get_hold_command(4.0, hold_fit=True)
    assert all(abs(x - h) < 0.01 or x == 0. for x in out[-40:]), (h, out[-40:])

  # ---- R1-R4: the four measured ways ON used to command MORE pedal than the deployed law --------------------------
  def _pair(self, rows, overrides=None):
    """Drive OFF and ON through the REAL controller on ONE identical input sequence; return (off_trace, on_trace)."""
    off, on = _Hold47Arm(False, overrides), _Hold47Arm(True, overrides)
    return [off.step(**r) for r in rows], [on.step(**r) for r in rows]

  def test_r1_one_frame_into_the_coast_zero_band(self):
    """R1 (Opus review of 946df3b989): the over-speed release latch was only re-evaluated on frames the coast-zero latch
    let through, and ON's coast-zero latch (decided with the LOWER fitted hold) was a strict superset of OFF's. ONE
    frame of an ask inside ON's-only band (v 18 m/s, set 62 km/h, ask +0.20 either side) let OFF latch the exact-zero
    release while ON skipped it; ON then climbed back to its hold - +32.203 LSB, 148 frames above +0.5 LSB, still
    rising. RED on 946df3b989 and 35f90eedad; GREEN here because the latch is decided with the deployed hold."""
    v, vcs = 18.0, 62.0
    coast = gi.fca11_cont_coast(v)
    h_on, h_off = gi.get_hold_command(v, hold_fit=True), gi.get_hold_command(v)
    enter_on = coast * (1 - gi.COAST_ZERO_ENTER_PEDAL / h_on)
    enter_off = coast * (1 - gi.COAST_ZERO_ENTER_PEDAL / h_off)
    need_mid = 0.5 * (enter_on + enter_off)      # ON (old code) enters coast-zero, OFF does not
    assert enter_on != enter_off
    rows = ([dict(ask=0.2, v=v, vc=vcs)] * 200 + [dict(ask=-need_mid, v=v, vc=vcs)] +
            [dict(ask=0.2, v=v, vc=vcs)] * 150)
    off, on = self._pair(rows)
    r = _two_mode_scan(off, on)
    assert r["worst_lsb"] <= 0.5 and r["n_pos"] == 0 and r["n_latch"] == 0 and r["n_law"] == 0, r
    # the release latches in BOTH modes on the one-frame dip, and the pedal stays at exactly 0 afterwards
    assert all(t["latches"][0] for t in off[201:])
    assert all(t["latches"][0] for t in on[201:])
    assert max(t["gas"] for t in on[201:]) == 0.
    assert max(t["gas"] for t in off[201:]) == 0.

  def test_r2_hysteresis_band_latches_the_release_in_both_modes(self):
    """R2: the same defect entered without an ask jump. Set 62 km/h, ask -0.40 at 0.3 m/s over the set speed (both
    coast-zeroed), then an ask between the two EXIT thresholds (OFF leaves coast-zero, ON stays), then 0.6 m/s over the
    set speed (OFF sets the release), back inside the band, then ask -0.20: OFF held exactly 0, ON held 0.032 pedal on
    the continuous branch for 199 frames (+8.182 LSB). RED on 946df3b989 and 35f90eedad; GREEN here."""
    v = 18.0
    vc_kph = 62.0
    coast = gi.fca11_cont_coast(v)
    h_on, h_off = gi.get_hold_command(v, hold_fit=True), gi.get_hold_command(v)
    exit_on = coast * (1 - gi.COAST_ZERO_EXIT_PEDAL / h_on)
    exit_off = coast * (1 - gi.COAST_ZERO_EXIT_PEDAL / h_off)
    vcm = vc_kph / 3.6
    assert exit_on != exit_off
    mid = -(exit_off + exit_on) / 2
    rows = ([dict(ask=-0.40, v=vcm + 0.3, vc=vc_kph)] * 60 +
            [dict(ask=mid, v=vcm + 0.3, vc=vc_kph)] * 20 +
            [dict(ask=mid, v=vcm + 0.6, vc=vc_kph)] * 20 +
            [dict(ask=mid, v=vcm + 0.3, vc=vc_kph)] * 20 +
            [dict(ask=-0.20, v=vcm + 0.3, vc=vc_kph)] * 200)
    off, on = self._pair(rows)
    r = _two_mode_scan(off, on)
    assert r["worst_lsb"] <= 0.5 and r["n_pos"] == 0 and r["n_latch"] == 0 and r["n_law"] == 0, r
    assert all(t["latches"][0] for t in off[100:]) and all(t["latches"][0] for t in on[100:])
    assert max(t["gas"] for t in on[140:]) == 0.

  @pytest.mark.parametrize("f", [0.38, 0.55])
  def test_r3_small_fall_walk_is_never_above_the_deployed_law(self, f):
    """R3 (review Finding 2): with HyundaiGasRiseLag OFF the small-fall walk applies only to falls <= 8 LSB, so it is not
    monotone across modes once the two pedals differ: OFF's fall can be > 8 LSB (applied at once) while ON's, from a
    lower pedal, is <= 8 (walked at PEDAL_JERK_DOWN) and ON ends ABOVE OFF. 6.3 m/s, settle at ask 0, then one step of
    ask = -(1-f)·coast(v): f = 0.38 gives +4.575 LSB on 946df3b989 for 11 frames. RED on 946/35f; GREEN here because the
    published pedal is min(fitted law, deployed law) - the deployed law's own (untouched) walk cannot be overtaken."""
    ov = {"HyundaiGasRiseLag": False}
    v = 6.3
    ask = -(1.0 - f) * gi.fca11_cont_coast(v)
    rows = [dict(ask=0.0, v=v)] * 300 + [dict(ask=ask, v=v)] * 60
    off, on = self._pair(rows, ov)
    r = _two_mode_scan(off, on)
    assert r["worst_lsb"] <= 0.5 and r["n_pos"] == 0 and r["n_latch"] == 0 and r["n_law"] == 0, (f, r)
    # the two arms are not the same run: ON settles materially below the deployed law at ask 0
    assert (off[299]["gas"] - on[299]["gas"]) * 255. > 5.

  def _r4(self, lead_pre=4, v=5.0, dip=-1.5, lead=(15.0, -6.0), push=3, tail=400, lead_after=0):
    """The adaptive R4 sequence from sim/hold-fix2/mine/repro_window.py, ported: settle at ask 0 inside the 0.5 m/s band,
    a 3-frame dip (the rise lag keeps ON's target clipped to 0 while OFF's is live), a phantom closing lead turned on
    `lead_pre` frames before the predicted ON-zero/OFF-live window (the brake slew needs ~12 frames to reach 1 LSB),
    then the set speed pulled down for `push` frames (v > set + 0.5) and restored. ONE input sequence, identical in both
    modes: only the lead's onset is placed from the predicted frame, never from the arms' own outputs."""
    import math
    vc_band = (v - 0.3) * CV.MS_TO_KPH
    vc_push = (v - 0.6) * CV.MS_TO_KPH
    off, on = _Hold47Arm(False), _Hold47Arm(True)
    off_tr, on_tr = [], []

    def step(r):
      off_tr.append(off.step(**r))
      on_tr.append(on.step(**r))

    for _ in range(300):
      step(dict(ask=0.0, v=v, vc=vc_band))
    for _ in range(3):
      step(dict(ask=dip, v=v, vc=vc_band))
    h_off, scale = gi.get_hold_command(v), gi.get_pedal_scale(v)
    lead_on_at = max(0, int(gi.GAS_RISE_LAG_TAU_S * math.log(dip / (-h_off / scale)) * 100) - lead_pre)
    diverged_at = None
    n = 0
    while n < 200:
      step(dict(ask=0.0, v=v, vc=vc_band, lead=(lead if n >= lead_on_at else None)))
      n += 1
      if on_tr[-1]["latches"][3] and not off_tr[-1]["latches"][3]:     # ON's throttle window only
        diverged_at = len(off_tr) - 1
        break
    for _ in range(push):
      step(dict(ask=0.0, v=v, vc=vc_push, lead=lead))
    for k in range(tail):
      step(dict(ask=0.0, v=v, vc=vc_band, lead=(lead if k < lead_after else None)))
    return off_tr, on_tr, diverged_at

  @pytest.mark.parametrize("lead_pre", [4, 8])
  def test_r4_sub_bite_brake_window_is_the_deployed_window(self, lead_pre):
    """R4: the sub-bite gate (and the 110 ms throttle window a SENT 1-3 LSB frame arms) was keyed on each mode's OWN
    pedal. ON's pedal reaches exactly 0 first (the fitted hold clips to 0 at a negative LAGGED ask), so ON alone sent a
    1-LSB phantom-lead brake frame and opened its window; while it is open the over-speed release is NOT evaluated, OFF
    latched it, and when ON's window closed the entry test was already false -> ON climbed to its hold while OFF held 0.
    +11.218 LSB for 379 frames, 1 brake frame differing (946df3b989 AND the review's prototype). RED on 946/35f; GREEN
    here because the gate and the fault-clear schedule are keyed on the DEPLOYED pedal, so ON never opens an ON-only
    window and the 0x38D frames are byte-identical."""
    off, on, diverged_at = self._r4(lead_pre=lead_pre)
    r = _two_mode_scan(off, on)
    assert diverged_at is None, diverged_at            # no ON-only throttle window exists
    assert r["worst_lsb"] <= 0.5 and r["n_pos"] == 0 and r["n_latch"] == 0 and r["n_law"] == 0, (lead_pre, r)
    assert r["n_brake"] == 0, (lead_pre, r["n_brake"])
    # the phantom lead really exercised the brake law (otherwise this pin would be vacuous)
    assert any(t["latches"][3] for t in off)

  # ---- the permanent randomised two-mode property test (the reviewer's prop_law.py, fast subset) --------------------
  @staticmethod
  def _random_stream(seed):
    """One seeded adversarial input stream: speeds at every table node with ramps and steps, dips and rises, dithers,
    hovering at the engine-braking cliff, cliff/positive zero-crossing trains, engagement drop-outs, gas/brake presses,
    set speed unset or tracking vEgo, personality and drive-mode changes, and one of five pedal-parameter configs."""
    rng = np.random.RandomState(seed)
    n = int(rng.randint(50, 131))
    nodes = [0., 2., 3., 4., 5., 6., 8., 10., 12., 14., 16., 18., 19., 20., 22., 25., 30., 35.]
    v = np.zeros(n)
    i = 0
    cur = max(0., float(rng.choice(nodes) + rng.uniform(-0.6, 0.6)))
    while i < n:
      L = int(rng.randint(8, 60))
      j = min(n, i + L)
      kind = rng.choice(["hold", "ramp", "step"])
      if kind == "hold":
        v[i:j] = cur
      elif kind == "ramp":
        tgt = max(0., float(rng.choice(nodes) + rng.uniform(-0.6, 0.6)))
        v[i:j] = cur + np.linspace(0, np.clip(tgt - cur, -0.03 * (j - i), 0.03 * (j - i)), j - i)
        cur = float(v[j - 1])
      else:
        cur = max(0., float(rng.choice(nodes) + rng.uniform(-0.6, 0.6)))
        v[i:j] = cur
      i = j
    a = np.zeros(n)
    i = 0
    while i < n:
      kind = rng.choice(["hold", "dip_rise", "dither", "cliff", "zero_cross"], p=[0.2, 0.3, 0.15, 0.2, 0.15])
      if kind == "hold":
        L = int(rng.randint(8, 60))
        seq = np.full(L, float(rng.choice([0., rng.uniform(-0.05, 0.05), rng.uniform(-0.6, 0.6),
                                           rng.uniform(-2., -0.6), rng.uniform(0.6, 1.5)])))
      elif kind == "dip_rise":
        L = int(rng.randint(2, 31)) + int(rng.randint(15, 60))
        seq = np.r_[np.full(int(rng.randint(2, 31)), float(rng.uniform(-0.6, -0.02))),
                    np.full(int(rng.randint(15, 60)), float(rng.uniform(0.05, 1.0)))]
      elif kind == "dither":
        L = int(rng.randint(20, 60))
        c, amp, f = float(rng.uniform(-0.6, 0.4)), float(rng.uniform(0.02, 0.4)), float(rng.uniform(2., 4.))
        t = np.arange(L) * 0.01
        seq = c + amp * (np.sign(np.sin(2 * np.pi * f * t)) if rng.rand() < 0.5 else np.sin(2 * np.pi * f * t))
      elif kind == "cliff":
        L = int(rng.randint(5, 50))
        u = rng.uniform(-0.12, 0.05, L)
        vv = [v[min(i + q, n - 1)] for q in range(L)]
        seq = -np.array([0.365 * (1. - np.exp(-max(0., x) / 6.4)) for x in vv]) * (1. + u)
      else:
        L = int(rng.randint(8, 40))
        lo = -0.365 * (1. - np.exp(-max(0., v[min(i, n - 1)]) / 6.4)) * float(rng.uniform(0.85, 1.05))
        hi = float(rng.uniform(0., 0.45))
        kk = int(rng.randint(1, 8))
        seq = np.array([lo if (q // kk) % 2 == 0 else hi for q in range(L)])
      L = min(len(seq), n - i)
      a[i:i + L] = seq[:L]
      i += max(L, 1)
    active = np.ones(n, bool)
    for _ in range(int(rng.poisson(0.8))):
      s = int(rng.randint(0, n))
      active[s:min(n, s + int(rng.randint(5, 40)))] = False
    gas_p, brake_p = np.zeros(n, bool), np.zeros(n, bool)
    for arr in (gas_p, brake_p):
      for _ in range(int(rng.poisson(0.6))):
        s = int(rng.randint(0, n))
        arr[s:min(n, s + int(rng.randint(5, 40)))] = True
    if rng.rand() < 0.35:
      vc = np.full(n, 255.)
    else:
      base = float(v[0] * 3.6 + rng.uniform(-11, 7))
      vc = np.clip(np.where(rng.rand() < 0.5, v * 3.6 + rng.uniform(-3.5, 1.0), base), 1., 254.)
    pers = np.full(n, int(rng.randint(0, 3)), np.int8)
    if rng.rand() < 0.2:
      pers[int(rng.randint(0, n)):] = int(rng.randint(0, 3))
    dm = np.full(n, 1 if rng.rand() < 0.8 else int(rng.choice([0, 2, 3, 7])), np.int8)
    # pedal-reported fault windows (CS.interceptor_state != 0): these drive the fault-CLEAR schedule, which is keyed on
    # the deployed pedal in both modes - the schedule's frames must be identical too
    fault = np.zeros(n, np.int8)
    for _ in range(int(rng.poisson(0.5))):
      s = int(rng.randint(0, n))
      fault[s:min(n, s + int(rng.randint(5, 60)))] = 1
    cfgs = ({}, {"HyundaiGasRiseLag": False}, {"HyundaiPedalDeliveryLaw": False}, {"HyundaiFca11Brake": False},
            {"HyundaiPedalDeliveryLaw": False, "HyundaiGasRiseLag": False, "HyundaiFca11Brake": False})
    return dict(n=n, v=v, ask=a, active=active, gas=gas_p, brake=brake_p, vc=vc, pers=pers, dm=dm, fault=fault,
                cfg=cfgs[int(rng.choice(len(cfgs)))], tog_at=int(rng.randint(1, n)), tog_dir=int(rng.randint(0, 2)))

  def test_two_mode_property_random_sequences(self):
    """The permanent randomised two-mode test (the reviewer's prop_law.py, 300-sequence fast subset). Per sequence the
    SAME input stream drives OFF, ON and TOG (ON, with `hold_fit` flipped mid-sequence in either direction - the car
    reads the key once at start, so TOG is a test-only mode). Asserted on EVERY frame: the deployed pedal inside the ON
    controller equals OFF's pedal BITWISE, ON's published pedal is <= it (exactly - no tolerance), all four latches are
    equal, every 0x38D frame is byte-identical, and the pedal wire is never above OFF's. The long run (4,000 sequences
    over 4.66 M frames) is sim/hold-fix2/prop_law.py; this subset is what regression-tests the rule in CI."""
    total = checked = 0
    clears = 0
    for seed in range(300):
      S = self._random_stream(seed)
      off, on = _Hold47Arm(False, S["cfg"]), _Hold47Arm(True, S["cfg"])
      tog = _Hold47Arm(S["tog_dir"] == 0, S["cfg"])
      off_tr, on_tr, tog_tr = [], [], []
      for i in range(S["n"]):
        if i == S["tog_at"]:
          tog.CI.CC.hold_fit = (S["tog_dir"] == 1)
        kw = dict(ask=S["ask"][i], v=S["v"][i], vc=S["vc"][i], active=bool(S["active"][i]),
                  gas_pressed=bool(S["gas"][i]), brake_pressed=bool(S["brake"][i]), fault=int(S["fault"][i]),
                  personality=int(S["pers"][i]), drive_mode=int(S["dm"][i]))
        off_tr.append(off.step(**kw))
        on_tr.append(on.step(**kw))
        tog_tr.append(tog.step(**kw))
      for name, tr in (("on", on_tr), ("tog", tog_tr)):
        r = _two_mode_scan(off_tr, tr)
        assert r["worst_lsb"] <= 0.5 and r["n_law"] == 0 and r["n_latch"] == 0 and r["n_brake"] == 0 \
            and r["n_wire"] == 0 and r["n_above_law"] == 0, (seed, S["cfg"], name, r)
        clears += r["n_clear"]
      total += len(off_tr)
      checked += 1
    assert checked == 300 and total > 20000, (checked, total)
    assert clears > 100, clears        # not vacuous: the fault-clear schedule really fired on both modes' runs

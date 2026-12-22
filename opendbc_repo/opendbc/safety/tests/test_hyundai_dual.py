#!/usr/bin/env python3
"""Gate G3 of fork patch 0064: the fork's Hyundai safety state under upstream's dual computation.

Every rx/tx/fwd hook, the 1 Hz tick and set_safety_hooks run on copy B, then copy A (safety.h). The fork's 80 state and
config fields live in SafetyState/SafetySetup, so each copy must advance every counter, timer and latch EXACTLY ONCE per
message, and the copies must be byte-identical afterwards. After EVERY hook call these tests assert: no redundancy
fault, safety_a == safety_b (whole SafetyCopy, padding included), and - with a non-zero timer_step - exactly ONE clock
read in the hook (D-TS: one safety_ts sample shared by both copies; a leftover direct read would show as a second read
and as a timestamp one step late). Per family, the exact single-step values are asserted in BOTH copies.
Run twice: timer_step 0 (as the suite runs) and timer_step 7 (diagnostic: with 0, a leftover clock read is invisible).
D-TX (b) (PROPOSED, lane S2B2; the fake-cruise CLU11): each copy decides once and only QUEUES the frame in its own
SafetyState.pending_tx; safety_take_pending_tx() sends it ONCE per received frame, only if both slots are identical
(presence and every field), clears both slots on every call and sends nothing while the redundancy fault is set. The
libsafety safety_rx_hook takes after every rx like the panda's can_rx(), so the harness logs one frame per real send.
"""
import unittest

from opendbc.car.structs import CarParams
from opendbc.safety.tests.common import CANPackerSafety, SafetyTestBase, state_buffer
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car import crc8_pedal
from opendbc.sunnypilot.car.hyundai.gas_interceptor import GAS_INTERCEPTOR_DBC, REMAPPED_IDS
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP as SP, HYUNDAI_FCA11_CAM_QUIET_FRAMES, \
  HYUNDAI_FCA11_LONG_RATE_STEP

ffi = libsafety_py.ffi
HYUNDAI = CarParams.SafetyModel.hyundai
HYUNDAI_LEGACY = CarParams.SafetyModel.hyundaiLegacy
SILENT = CarParams.SafetyModel.silent


def fork_fields(struct, last_upstream):
  """the fields 0064 appended after upstream's last member, in declaration order"""
  off = ffi.offsetof(struct, last_upstream)
  return [name for name, f in ffi.typeof(struct).fields if f.offset > off]


def field_value(struct, name):
  """a field's value; a struct or array field (the D-TX slot) as its bytes, so a change is seen (cffi compares
  struct cdata by address)"""
  v = getattr(struct, name)
  if isinstance(v, ffi.CData) and ffi.typeof(v).kind in ("struct", "array"):
    return bytes(ffi.buffer(ffi.addressof(struct, name)))
  return v


FORK_STATE = fork_fields("SafetyState", "heartbeat_engaged_mads_mismatches")
FORK_SETUP = fork_fields("SafetySetup", "tesla_mads_screen_button_fingers")
EMPTY_SLOT = (False, 0, 0, 0, False, False, 0, b"\x00" * 4)

PEDAL_LONG = SP.NON_SCC | SP.GAS_INTERCEPTOR | SP.GAS_INTERCEPTOR_REMAPPED | SP.FCA11_LONG
PEDAL = SP.NON_SCC | SP.GAS_INTERCEPTOR | SP.GAS_INTERCEPTOR_REMAPPED
ROLLING = SP.NON_SCC | SP.FCA11_BRAKE_TEST | SP.FCA11_ROLLING_TEST
PARK = SP.NON_SCC | SP.LKAS_PARK_TEST
WINDOW_RAW = 640  # 20 km/h raw WHL_SPD11


class HyundaiDualBase(SafetyTestBase):
  DBC = "hyundai_can_generated"
  SAFETY_MODEL = None
  TIMER_STEP = 0
  EXERCISED: set[str] = set()

  def setUp(self):
    super().setUp()
    self.pedal_packer = CANPackerSafety(GAS_INTERCEPTOR_DBC)
    self._pedal_cnt = 0
    self._prev = None

  # ---- the dual check --------------------------------------------------------------------------------------------
  def _copy(self, which):
    c = getattr(self.safety, which)
    d = {n: field_value(c.state, n) for n in FORK_STATE}
    d.update({"setup." + n: field_value(c.setup, n) for n in FORK_SETUP})
    return d

  def _check_dual(self, what=""):
    self.assertFalse(self.safety.safety_redundancy_fault, what)
    self.assertEqual(state_buffer("safety_a")[:], state_buffer("safety_b")[:], what)
    a = self._copy("safety_a")
    if self._prev is not None:
      HyundaiDualBase.EXERCISED |= {k for k in a if a[k] != self._prev[k]}
    self._prev = a
    return a

  def _now(self):
    # the harness clock, unmoved: microsecond_timer_get() itself advances it by timer_step
    t = self.safety.microsecond_timer_get() - self.TIMER_STEP
    self.safety.set_timer(t)
    return t

  def _ts(self, t):
    """the time a hook called at timer t stamps: its single safety_ts sample"""
    return t + self.TIMER_STEP

  def _at(self, t, fn, *args, reads=1):
    self.safety.set_timer(t)
    r = fn(*args)
    if self.TIMER_STEP:
      self.assertEqual(t + reads * self.TIMER_STEP, self._now(), f"{fn.__name__}: clock reads per call != {reads}")
    self._check_dual(f"{fn.__name__} at {t}")
    return r

  def rx(self, t, msg):
    return self._at(t, self.safety.safety_rx_hook, msg)

  def tx(self, t, msg):
    return self._at(t, self.safety.safety_tx_hook, msg)

  def fwd(self, t, bus, addr):
    return self._at(t, self.safety.safety_fwd_hook, bus, addr)

  def tick(self, t):
    return self._at(t, self.safety.safety_tick)

  def both(self, name, value=None):
    """value of a fork field, asserted equal in both copies (and to `value` when given)"""
    setup = name.startswith("setup.")
    n = name[6:] if setup else name
    a = getattr(self.safety.safety_a.setup if setup else self.safety.safety_a.state, n)
    b = getattr(self.safety.safety_b.setup if setup else self.safety.safety_b.state, n)
    self.assertEqual(a, b, name)
    if value is not None:
      self.assertEqual(value, a, name)
    return a

  def arm(self, sp, t=1_000_000, mode=HYUNDAI):
    """an ignition / 0xdc-style (re-)init: set_safety_hooks re-runs the mode init on copy B, then copy A"""
    self.safety.init_tests()
    self.safety.set_timer_step(self.TIMER_STEP)
    self.safety.set_current_safety_param_sp(int(sp))
    self.assertEqual(0, self._at(t, self.safety.set_safety_hooks, mode, 0))
    return self._ts(t)

  def engage(self):
    self.safety.set_controls_allowed(True)
    self.safety.safety_heartbeat(True)
    self._check_dual("engage")

  def _clear_fault(self):
    """tests that set the redundancy fault on purpose clear it (upstream's tearDown asserts it is clear)"""
    self.safety.safety_redundancy_fault = False

  # ---- messages ---------------------------------------------------------------------------------------------------
  def ems16(self, main=0, active=0, gas=0):
    return self.packer.make_can_msg_safety("EMS16", 0, {"CF_Ems_AclAct": gas, "CRUISE_LAMP_M": main, "CRUISE_LAMP_S": active})

  def tcs13(self, brake=False, ack=0, standstill=0):
    return self.packer.make_can_msg_safety("TCS13", 0, {"DriverOverride": 2 if brake else 0, "FCA_ACK": ack, "StandStill": standstill})

  def wheels(self, raw):
    return self.packer.make_can_msg_safety("WHL_SPD11", 0, {f"WHL_SPD_{k}": raw * 0.03125 for k in ("FL", "FR", "RL", "RR")})

  def gear(self, g):
    return self.packer.make_can_msg_safety("LVR12", 0, {"CF_Lvr_Gear": g})

  def clu11(self, btn=0, main=0):
    return self.packer.make_can_msg_safety("CLU11", 0, {"CF_Clu_CruiseSwState": btn, "CF_Clu_CruiseSwMain": main})

  def clu11_cluster(self):
    # a cluster CLU11 with the real byte layout (see test_hyundai.py _clu_raw), counter from the packer's CLU11 sequence
    c = self.packer.counters.get(0x4F1, 0)
    self.packer.counters[0x4F1] = (c + 1) % 16
    par = (bin(c).count("1")) & 1
    return libsafety_py.make_CANPacket(0x4F1, 0, bytes([par << 5, 0x7A, 0x00, (c << 4) | 1]))

  def pedal(self, gas=0, state=0):
    values = {"INTERCEPTOR_GAS": gas, "INTERCEPTOR_GAS2": gas, "STATE": state, "PEDAL_COUNTER": self._pedal_cnt}
    self._pedal_cnt = (self._pedal_cnt + 1) & 0xF
    addr, dat, bus = self.pedal_packer.make_can_msg(REMAPPED_IDS.sensor_msg, 0, values)
    dat = bytearray(dat)
    dat[5] = crc8_pedal(dat[:5])
    return libsafety_py.make_CANPacket(addr, bus, bytes(dat))

  def fca11(self, dec=0, bus=0, **kw):
    values: dict[str, float] = {"FCA_Status": 2}
    if dec:
      # variant B (the car layer's mirror): Prefill + Warn 3 + CmdAct, DecCmdAct 0; +0.25 LSB against float truncation
      values.update({"CR_VSM_DecCmd": (dec + 0.25) * 0.01, "CF_VSM_Prefill": 1, "FCA_CmdAct": 1, "CF_VSM_Warn": 3})
    values.update(kw)
    return self.packer.make_can_msg_safety("FCA11", bus, values)

  def lkas11(self, torque):
    return self.packer.make_can_msg_safety("LKAS11", 0, {"CR_Lkas_StrToqReq": torque, "CF_Lkas_ActToi": 1 if torque else 0})

  def mdps12(self, **kw):
    values = {"CR_Mdps_StrColTq": 0, "CR_Mdps_StrTq": 0.0, "CR_Mdps_OutTq": 0.0}
    values.update(kw)
    return self.packer.make_can_msg_safety("MDPS12", 0, values)

  def sas11(self, angle):
    dat = bytearray(self.packer.make_can_msg("SAS11", 0, {"SAS_Angle": angle})[1]) + b"\x00"
    return libsafety_py.make_CANPacket(0x2B0, 0, bytes(dat[:6]))

  def feed_window(self, t, raw=WINDOW_RAW, gear=5):
    """the FCA11 window inputs, one frame each, starting at t (1 ms apart)"""
    for i, m in enumerate((self.tcs13(), self.ems16(), self.pedal(), self.gear(gear), self.wheels(raw))):
      self.assertTrue(self.rx(t + i * 1000, m))
    return t + 5000

  # ---- scenarios (shared by the family tests and the coverage test) ----------------------------------------------
  def scenario_init_and_reinit(self):
    t_init = self.arm(PEDAL_LONG)
    for n, v in (("hyundai_init_ts", t_init), ("hyundai_lkas_park_ts_arm", t_init), ("hyundai_lkas_park_ts_rt", t_init),
                 ("hyundai_pause_released_cnt", 3), ("hyundai_fca11_long_speed_max", 0xFFFF),
                 ("hyundai_fca11_long_cam_quiet", HYUNDAI_FCA11_CAM_QUIET_FRAMES), ("hyundai_fca11_long_dec_last", -1),
                 ("hyundai_fca11_long_driver_cut", True), ("hyundai_lkas_park_gear_ref", 0xFF),
                 ("hyundai_lkas_park_gear", 0xFF), ("hyundai_lkas_park_wheel_max", 0xFFFF)):
      self.both(n, v)
    for flag, v in (("hyundai_gas_interceptor", True), ("hyundai_gas_interceptor_remapped", True), ("hyundai_fca11_long", True),
                    ("hyundai_fca11_brake_test", False), ("hyundai_lkas_park_test", False)):
      self.both("setup." + flag, v)
    self.tick(1_500_000)
    # re-inits: Hyundai -> SILENT -> legacy -> park test -> CN7 + both pedal guards -> rolling test -> FCA11 long
    self.arm(PEDAL_LONG, t=2_000_000, mode=SILENT)
    self.both("setup.hyundai_fca11_long", True)        # a non-Hyundai mode keeps the stale flags, identical in both copies
    self.arm(PEDAL_LONG, t=3_000_000, mode=HYUNDAI_LEGACY)
    for flag in ("hyundai_gas_interceptor", "hyundai_gas_interceptor_remapped", "hyundai_fca11_brake_test",
                 "hyundai_fca11_rolling_test", "hyundai_fca11_long", "hyundai_lkas_park_test"):
      self.both("setup." + flag, False)                # legacy forces 6 of the 9 flags false
    t = self.arm(PARK, t=4_000_000)
    self.both("setup.hyundai_lkas_park_test", True)
    self.both("hyundai_lkas_park_ts_arm", t)
    self.arm(SP.NON_SCC | SP.CN7_STEER_RAMP | SP.GAS_INTERCEPTOR | SP.FCA11_LONG | SP.PEDAL_FAULT_GRACE | SP.PEDAL_FAULT_FRAMES,
             t=5_000_000)
    for flag in ("hyundai_cn7_steer_ramp", "hyundai_fca11_pedal_grace", "hyundai_fca11_pedal_frames_guard"):
      self.both("setup." + flag, True)
    self.arm(ROLLING, t=6_000_000)
    self.both("setup.hyundai_fca11_rolling_test", True)
    self.tick(6_500_000)

  def scenario_fca11_long(self):
    self.arm(PEDAL_LONG)
    self.engage()
    t = 1_100_000
    self.assertTrue(self.rx(t, self.tcs13(ack=1, standstill=1)))
    self.both("hyundai_fca11_long_ts_brake", self._ts(t))
    self.both("hyundai_fca11_long_esc_ack", True)
    self.both("hyundai_fca11_long_esc_standstill", True)
    # first clean frame after the controls_allowed rising edge clears the seeded driver cut, in both copies, once
    self.both("hyundai_fca11_long_driver_cut", False)
    self.both("hyundai_fca11_long_controls_prev", True)
    t = self.feed_window(1_200_000)
    self.both("hyundai_fca11_long_seen", 15)
    self.both("hyundai_fca11_long_speed_max", WINDOW_RAW)
    self.both("hyundai_fca11_long_ts_speed", self._ts(1_204_000))
    self.both("hyundai_fca11_long_ts_gear", self._ts(1_203_000))
    self.both("hyundai_fca11_long_ts_gas", self._ts(1_201_000))
    self.both("hyundai_fca11_long_gear_d", True)
    # accepted ramp: +RATE_STEP per frame, the rate reference and the stamps advance once per accepted frame
    for k in range(1, 6):
      t = 1_300_000 + k * 20_000
      self.feed_window(t - 10_000)
      self.assertTrue(self.tx(t, self.fca11(dec=HYUNDAI_FCA11_LONG_RATE_STEP * k)))
      self.both("hyundai_fca11_long_dec_last", HYUNDAI_FCA11_LONG_RATE_STEP * k)
      self.both("hyundai_fca11_long_ts_tx", self._ts(t))
      self.both("hyundai_fca11_long_host_hb_ts", self._ts(t))
      self.both("hyundai_fca11_long_host_brake_active_ts", self._ts(t))
      self.both("hyundai_fca11_long_tx_seen", True)
    # fwd is read-only: the camera's own FCA11 is blocked while our stream is live
    before = self._copy("safety_a")
    self.assertEqual(-1, self.fwd(t + 5000, 2, 0x38D))
    self.assertEqual(before, self._copy("safety_a"))
    # any whitelisted host frame stamps the liveness watchdog once
    self.tx(t + 6000, self.lkas11(0))
    self.both("hyundai_fca11_long_host_hb_ts", self._ts(t + 6000))
    # camera hand-back: a braking-class camera frame, then exactly +1 per non-braking camera frame, release at 75
    self.rx(t + 10_000, self.fca11(bus=2, CR_VSM_DecCmd=0.10))
    self.both("hyundai_fca11_long_cam_brake", True)
    self.both("hyundai_fca11_long_cam_quiet", 0)
    for k in range(1, HYUNDAI_FCA11_CAM_QUIET_FRAMES + 1):
      self.rx(t + 10_000 + k * 20_000, self.fca11(bus=2))
      self.both("hyundai_fca11_long_cam_quiet", k)
      self.both("hyundai_fca11_long_cam_brake", k < HYUNDAI_FCA11_CAM_QUIET_FRAMES)
    # gas press then release: the release edge is stamped once
    t = 4_000_000
    self.rx(t, self.pedal(gas=2000))
    self.both("hyundai_fca11_long_gas_prev", True)
    self.rx(t + 10_000, self.pedal(gas=0))
    self.both("hyundai_fca11_long_gas_released_ts", self._ts(t + 10_000))
    self.both("hyundai_fca11_long_gas_release_seen", True)
    self.both("hyundai_fca11_long_gas_prev", False)
    # driver brake: the driver cut latches; a resume edge only arms it, the first clean frame clears it
    self.rx(t + 20_000, self.tcs13(brake=True))
    self.both("hyundai_fca11_long_driver_cut", True)
    self.rx(t + 30_000, self.tcs13(brake=False))
    self.both("hyundai_fca11_long_driver_cut", True)      # still latched: no resume edge (the brake dropped controls)
    # resume with the brake still held: the edge arms the re-arm, the held brake keeps the cut
    self.safety.set_controls_allowed(True)
    self.rx(t + 40_000, self.tcs13(brake=True))
    self.both("hyundai_fca11_long_driver_cut_pending", True)
    self.both("hyundai_fca11_long_driver_cut", True)
    # that brake frame dropped controls (generic_rx_checks runs after the mode rule): the armed re-arm is abandoned
    self.rx(t + 50_000, self.tcs13(brake=False))
    self.both("hyundai_fca11_long_driver_cut_pending", False)
    # a resume with nothing held: the first clean frame after the edge clears the cut
    self.safety.set_controls_allowed(True)
    self.rx(t + 60_000, self.gear(5))
    self.both("hyundai_fca11_long_driver_cut", False)

  def scenario_pedal_fault(self):
    # no guards: the first fault frame latches the cut; the run counts +1 per fault frame, 0 on a clean one
    self.arm(PEDAL_LONG)
    t = 1_100_000
    for k in range(1, 4):
      self.rx(t + k * 10_000, self.pedal(state=3))
      self.both("hyundai_interceptor_pedal_fault", True)
      self.both("hyundai_interceptor_pedal_fault_run", k)
      self.both("hyundai_interceptor_pedal_fault_ts", self._ts(t + k * 10_000))
      self.both("hyundai_fca11_long_cut", True)
    self.rx(t + 50_000, self.pedal(state=0))
    self.both("hyundai_interceptor_pedal_fault_run", 0)
    for k in range(100):                                  # the cut stays latched until the next init
      self.rx(t + 60_000 + k * 10_000, self.pedal())
    self.both("hyundai_fca11_long_cut", True)
    self.arm(PEDAL_LONG, t=3_000_000)
    self.both("hyundai_fca11_long_cut", False)
    # guard (b): the cut latches on the 3rd consecutive fault frame, not the 2nd; a clean frame resets the run
    self.arm(PEDAL_LONG | SP.PEDAL_FAULT_FRAMES, t=4_000_000)
    t = 4_100_000
    for k, cut in ((1, False), (2, False)):
      self.rx(t + k * 10_000, self.pedal(state=3))
      self.both("hyundai_fca11_long_cut", cut)
    self.rx(t + 30_000, self.pedal(state=0))
    self.both("hyundai_interceptor_pedal_fault_run", 0)
    for k, cut in ((1, False), (2, False), (3, True)):
      self.rx(t + 40_000 + k * 10_000, self.pedal(state=3))
      self.both("hyundai_interceptor_pedal_fault_run", k)
      self.both("hyundai_fca11_long_cut", cut)
    # guard (a): inside the 0.5 s grace after the init stamp no latch, after it the first fault latches
    t_init = self.arm(PEDAL_LONG | SP.PEDAL_FAULT_GRACE, t=6_000_000)
    self.rx(t_init + 100_000, self.pedal(state=3))
    self.both("hyundai_fca11_long_cut", False)
    self.rx(t_init + 600_000, self.pedal(state=3))
    self.both("hyundai_fca11_long_cut", True)

  def scenario_rolling(self):
    self.arm(ROLLING)
    t = 1_100_000
    for i, m in enumerate((self.tcs13(), self.ems16(), self.gear(5), self.wheels(WINDOW_RAW))):
      self.assertTrue(self.rx(t + i * 1000, m))
    self.both("hyundai_fca11_roll_seen", 15)
    self.both("hyundai_fca11_roll_speed_min", WINDOW_RAW)
    self.both("hyundai_fca11_roll_speed_max", WINDOW_RAW)
    self.both("hyundai_fca11_roll_gear_d", True)
    self.both("hyundai_fca11_roll_ts_brake", self._ts(t))
    self.both("hyundai_fca11_roll_ts_gas", self._ts(t + 1000))
    self.both("hyundai_fca11_roll_ts_gear", self._ts(t + 2000))
    self.both("hyundai_fca11_roll_ts_speed", self._ts(t + 3000))
    # actuation start is stamped once; later gated frames keep the start time
    t_start = 1_120_000
    self.assertTrue(self.tx(t_start, self.fca11(dec=4)))
    self.both("hyundai_fca11_roll_act_active", True)
    self.both("hyundai_fca11_roll_ts_act", self._ts(t_start))
    tk = t_start
    for k in range(1, 4):
      tk = t_start + k * 20_000
      for i, m in enumerate((self.tcs13(), self.ems16(), self.gear(5), self.wheels(WINDOW_RAW))):
        self.rx(tk - 10_000 + i * 1000, m)
      self.assertTrue(self.tx(tk, self.fca11(dec=4)))
      self.both("hyundai_fca11_roll_ts_act", self._ts(t_start))
      self.both("hyundai_fca11_roll_ts_tx", self._ts(tk))
      self.both("hyundai_fca11_roll_tx_seen", True)
    self.assertEqual(-1, self.fwd(tk + 1000, 2, 0x38D))
    # the camera's own request: camera owns + cut, latched across 100 messages until the next init
    self.rx(tk + 5000, self.fca11(bus=2, CF_VSM_Warn=1))
    self.both("hyundai_fca11_roll_camera_owns", True)
    self.both("hyundai_fca11_roll_cut", True)
    for k in range(100):
      self.rx(tk + 10_000 + k * 10_000, self.wheels(WINDOW_RAW))
    self.both("hyundai_fca11_roll_cut", True)
    self.both("hyundai_fca11_roll_camera_owns", True)
    self.arm(ROLLING, t=5_000_000)
    self.both("hyundai_fca11_roll_cut", False)
    self.both("hyundai_fca11_roll_camera_owns", False)
    # a driver brake latches the cut too
    self.rx(5_100_000, self.tcs13(brake=True))
    self.both("hyundai_fca11_roll_cut", True)

  def scenario_park(self):
    t_arm = self.arm(PARK)
    self.both("hyundai_lkas_park_ts_arm", t_arm)
    self.both("hyundai_lkas_park_ts_rt", t_arm)
    t = 1_100_000
    for i, m in enumerate((self.tcs13(), self.ems16(), self.gear(0), self.wheels(0), self.sas11(0.0), self.mdps12())):
      self.assertTrue(self.rx(t + i * 1000, m))
    self.both("hyundai_lkas_park_seen", 31)
    self.both("hyundai_lkas_park_gear_ref", 0)
    self.both("hyundai_lkas_park_gear", 0)
    self.both("hyundai_lkas_park_wheel_max", 0)
    self.both("hyundai_lkas_park_ts_gas", self._ts(t + 1000))
    self.both("hyundai_lkas_park_ts_gear", self._ts(t + 2000))
    self.both("hyundai_lkas_park_ts_speed", self._ts(t + 3000))
    self.both("hyundai_lkas_park_ts_angle", self._ts(t + 4000))
    self.both("hyundai_lkas_park_ts_mdps", self._ts(t + 5000))
    # accepted torque: the rate reference follows each accepted frame; the rt reference rolls after 250 ms
    for k in range(1, 4):
      tk = t + 10_000 + k * 10_000
      self.assertTrue(self.tx(tk, self.lkas11(3 * k)))
      self.both("hyundai_lkas_park_torque_last", 3 * k)
      self.both("hyundai_lkas_park_ts_tx", self._ts(tk))
      self.both("hyundai_lkas_park_tx_seen", True)
    for i, m in enumerate((self.tcs13(), self.ems16(), self.gear(0), self.wheels(0), self.sas11(0.0), self.mdps12())):
      self.rx(t_arm + 300_000 + i * 1000, m)
    t_rt = t_arm + 310_000
    self.assertTrue(self.tx(t_rt, self.lkas11(12)))
    self.both("hyundai_lkas_park_rt_last", 9)            # rolled to the last accepted torque at the window edge
    self.both("hyundai_lkas_park_ts_rt", self._ts(t_rt))
    self.assertEqual(-1, self.fwd(t_rt + 1000, 2, 0x340))
    # a refused frame drops both references to zero and restamps the rt window
    t_bad = t_rt + 2000
    self.assertFalse(self.tx(t_bad, self.lkas11(100)))
    self.both("hyundai_lkas_park_torque_last", 0)
    self.both("hyundai_lkas_park_rt_last", 0)
    self.both("hyundai_lkas_park_ts_rt", self._ts(t_bad))
    # a second LVR12 keeps the arm's first gear; a different gear latches the cut
    self.rx(t_bad + 1000, self.gear(6))
    self.both("hyundai_lkas_park_gear_ref", 0)
    self.both("hyundai_lkas_park_gear", 6)
    self.both("hyundai_lkas_park_cut", True)
    # the 60 s cap runs from the init sample
    self.assertFalse(self.tx(t_arm + 60_000_001 - self.TIMER_STEP, self.lkas11(0)))

  def scenario_pause_resume(self):
    self.arm(PEDAL)
    t = 1_100_000
    self.rx(t, self.tcs13())
    self.rx(t + 1000, self.ems16())
    self.safety.set_heartbeat_engaged_mismatches(2)
    self._check_dual("mismatches")
    self.rx(t + 10_000, self.clu11(btn=4))
    self.both("hyundai_pause_released_cnt", 0)
    self.both("hyundai_pause_armed", True)
    for k in range(1, 4):
      self.assertFalse(self.safety.get_controls_allowed())
      self.rx(t + 10_000 + k * 20_000, self.clu11(btn=0))
      self.both("hyundai_pause_released_cnt", k)
    self.assertTrue(self.safety.get_controls_allowed())                 # granted exactly at the 3rd NONE sample
    self.assertEqual(0, self.safety.get_heartbeat_engaged_mismatches())  # E2: enter_controls() resets it (#4102)
    self.both("hyundai_pause_armed", False)
    # factory MAIN armed: the lockout clears controls, in both copies
    self.rx(t + 200_000, self.ems16(main=1))
    self.both("hyundai_factory_main_on", True)
    self.assertFalse(self.safety.get_controls_allowed())

  def fc_episode_start(self):
    self.arm(PEDAL)
    self.engage()
    t = 2_000_000
    self.rx(t, self.tcs13())
    self.rx(t + 1000, self.ems16(main=1, active=1))
    self.both("hyundai_fc_cancel_armed", True)
    self.both("hyundai_fc_active", True)
    self.both("hyundai_fc_cancel_start_ts", self._ts(t + 1000))
    self.both("hyundai_fc_ems16_ts", self._ts(t + 1000))
    self.safety.clear_self_tx()
    return t + 1000

  def scenario_fc_cancel(self):
    t0 = self.fc_episode_start()
    # one decision per cluster frame (>= 15 ms apart, fresh lamp): every episode counter +1 in each copy
    t = t0
    for k in range(1, 4):
      t += 19_800
      self.rx(t - 9_000, self.ems16(main=1, active=1))
      self.rx(t, self.clu11_cluster())
      self.both("hyundai_fc_cancel_frames", k)
      self.both("hyundai_fc_cancel_attempt_frames", k % 3)
      self.both("hyundai_fc_cancel_last_tx_ts", self._ts(t))
    self.both("hyundai_fc_cancel_attempt", 1)
    self.both("hyundai_fc_cancel_confirm", 0)
    self.both("hyundai_fc_cancel_next_us", (t - t0) + 400_000)
    # lamp confirmations after the 250 ms lamp lag: +1 per qualifying EMS16, capped at 2
    for k, conf in ((1, 1), (2, 2), (3, 2)):
      self.rx(t + 250_000 + k * 10_000, self.ems16(main=1, active=1))
      self.both("hyundai_fc_cancel_confirm", conf)
    # the driver's own button ends the episode: done latches until the lamp falls
    self.rx(t + 300_000, self.clu11(btn=1))
    self.both("hyundai_fc_cancel_done", True)
    self.both("hyundai_fc_cancel_armed", False)
    self.rx(t + 310_000, self.ems16(main=1, active=1))
    self.both("hyundai_fc_cancel_done", True)
    self.rx(t + 320_000, self.ems16(main=1, active=0))
    self.both("hyundai_fc_cancel_done", False)

  def scenario_real_cadence(self, seconds=5):
    """FCA11 long at real rates: 100 Hz car frames, 50 Hz camera FCA11 + fwd + host FCA11/pedal TX, 1 Hz tick and
    heartbeat; every hook call is checked by _at (no fault, A == B, one clock read)"""
    self.arm(PEDAL_LONG, t=1_000_000)
    self.engage()
    dec = 0
    for ms in range(0, seconds * 1000, 10):
      t = 1_010_000 + ms * 1000
      self.rx(t, self.tcs13())
      self.rx(t + 100, self.ems16())
      self.rx(t + 200, self.pedal())
      self.rx(t + 300, self.gear(5))
      self.rx(t + 400, self.wheels(WINDOW_RAW))
      self.rx(t + 450, self.mdps12())
      if ms % 20 == 0:
        self.rx(t + 500, self.fca11(bus=2))
        self.fwd(t + 600, 2, 0x38D)
        self.rx(t + 700, self.clu11())
        dec = min(20, dec + HYUNDAI_FCA11_LONG_RATE_STEP)
        self.tx(t + 800, self.fca11(dec=dec))
        self.tx(t + 900, self.lkas11(0))
      if ms % 1000 == 990:
        self.safety.safety_heartbeat(True)
        self._at(t + 950, self.safety.safety_heartbeat_check, reads=0)
        self.tick(t + 960)
    self.both("hyundai_fca11_long_dec_last", 20)


class TestHyundaiDualStepBase(HyundaiDualBase):
  def test_layout_pinned(self):
    # the D-TX slot (12 B, no padding) + 72 state fields minus the D-DEAD field, 9 config flags; slot, then the 4-byte
    # block, then the 1-byte block (no padding anywhere: the 4-byte block starts on a 4-byte boundary)
    self.assertEqual(72, len(FORK_STATE))
    self.assertEqual("pending_tx", FORK_STATE[0])
    self.assertEqual(9, len(FORK_SETUP))
    self.assertNotIn("hyundai_fca11_long_speed_min", FORK_STATE)
    fields = dict(ffi.typeof("SafetyState").fields)
    sizes = [ffi.sizeof(fields[n].type) for n in FORK_STATE]
    self.assertEqual(sorted(sizes, reverse=True), sizes)
    self.assertEqual({1, 4, 12}, set(sizes))
    self.assertEqual(12, ffi.sizeof("SafetyPendingTx"))
    self.assertEqual(12, sum(ffi.sizeof(f.type) for _, f in ffi.typeof("SafetyPendingTx").fields))  # no padding inside
    self.assertEqual(0, ffi.offsetof("SafetyState", "pending_tx") % 4)
    self.assertEqual(ffi.offsetof("SafetyState", "pending_tx") + 12, ffi.offsetof("SafetyState", FORK_STATE[1]))

  def test_init_and_reinit_both_copies(self):
    self.scenario_init_and_reinit()

  def test_fca11_long_arm_and_cut_latches(self):
    self.scenario_fca11_long()

  def test_pedal_fault_run_counter_and_guards(self):
    self.scenario_pedal_fault()

  def test_roll_cut_latch(self):
    self.scenario_rolling()

  def test_lkas_park_test(self):
    self.scenario_park()

  def test_pause_resume_debounce(self):
    self.scenario_pause_resume()

  def test_fc_cancel_episode_counters_and_timestamps(self):
    self.scenario_fc_cancel()

  def test_tick_and_traffic_at_real_cadence(self):
    self.scenario_real_cadence()

  def test_every_fork_field_exercised(self):
    """not vacuous: across the family scenarios every fork state field changes at least once and every flag is set"""
    HyundaiDualBase.EXERCISED = set()
    for s in (self.scenario_init_and_reinit, self.scenario_fca11_long, self.scenario_pedal_fault, self.scenario_rolling,
              self.scenario_park, self.scenario_pause_resume, self.scenario_fc_cancel):
      self._prev = None
      s()
    # the D-TX slot is queued and taken inside ONE safety_rx_hook call (the panda takes after every rx), so it is never
    # seen between hook calls here; test_dtx_* look at it through safety_rx_hook_without_take
    missing = [n for n in FORK_STATE if n not in HyundaiDualBase.EXERCISED and n != "pending_tx"]
    self.assertEqual([], missing)

  def _2star_latched_stream(self, host_frames):
    """(2*) helper: engage, one ACCEPTED 0x38D at t_acc, then latch the fault and let the host keep streaming 50 Hz
    0x38D frames (the car layer never stops sending on refusals, fca11_long.py 0042(B)); returns t_acc"""
    self.arm(PEDAL_LONG)
    self.engage()
    t = self.feed_window(1_200_000)
    self.assertTrue(self.tx(t, self.lkas11(0)))
    t_acc = t + 1000
    self.assertTrue(self.tx(t_acc, self.fca11(dec=HYUNDAI_FCA11_LONG_RATE_STEP)))
    self.assertEqual(-1, self.fwd(t_acc + 1000, 2, 0x38D))              # our stream is live: camera blocked
    self.safety.safety_redundancy_fault = True
    for k in range(1, host_frames + 1):
      tk = t_acc + k * 20_000
      for i, m in enumerate((self.tcs13(), self.ems16(), self.pedal(), self.gear(5), self.wheels(WINDOW_RAW))):
        self.safety.set_timer(tk - 10_000 + i * 1000)
        self.safety.safety_rx_hook(m)
      self.safety.set_timer(tk)
      self.assertFalse(self.safety.safety_tx_hook(self.fca11(dec=HYUNDAI_FCA11_LONG_RATE_STEP)))
      self.safety.set_timer(tk + 500)
      self.assertFalse(self.safety.safety_tx_hook(self.lkas11(0)))
    return t_acc

  def test_2star_tx_refused_while_latched(self):
    """(2*) (PROPOSED, lane S2B2): while the redundancy fault is set EVERY TX is refused, also frames both copies allow;
    forwarding keeps copy A's verdict, and a braking-class camera 0x38D is forwarded at once (cam_brake exemption)"""
    t_acc = self._2star_latched_stream(host_frames=3)
    self.safety.set_timer(t_acc + 70_000)
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x38D))         # fwd: copy A's verdict, flag or not
    self.safety.set_timer(t_acc + 71_000)
    self.safety.safety_rx_hook(self.fca11(bus=2, CR_VSM_DecCmd=0.10))   # the camera brakes
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x38D))          # its frame reaches the ESC
    self.assertEqual(state_buffer("safety_a")[:], state_buffer("safety_b")[:])
    self._clear_fault()

  def test_2star_camera_forwarded_within_100ms_while_host_streams(self):
    """SPEC GAP (S2B2-REPORT 'Spec deviations'): R1's acceptance test wants the camera's 0x38D forwarded within 100 ms
    of the last ACCEPTED TX. With (a) + (b) exactly as specified the copies' 0x38D rule still runs on the host frames the
    engine refuses, judges them acceptable and re-stamps hyundai_fca11_long_ts_tx, so the dynamic block holds for as
    long as the host streams (on the car: until the panda goes SILENT at the next 1 Hz tick). EXPERIMENTAL option A
    (this branch): while latched the copies' TX rules do not run, so the block lapses; passes here"""
    t_acc = self._2star_latched_stream(host_frames=8)
    self.safety.set_timer(t_acc + 8 * 20_000 + 1000)                    # > 100 ms after the last ACCEPTED 0x38D
    fwd = self.safety.safety_fwd_hook(2, 0x38D)
    self._clear_fault()
    self.assertEqual(0, fwd)

  # ---- D-TX (b): the pending-frame protocol (PROPOSED, lane S2B2) -------------------------------------------------
  def _slot(self, which):
    s = getattr(self.safety, which).state.pending_tx
    return (s.pending, s.addr, s.bus, s.data_len_code, s.extended, s.fd, s.spare, bytes(s.data))

  def _set_slot(self, which, pending=True, addr=0x4F1, bus=0, dlc=4, data=b"\x24\x7a\x00\x11", extended=False, fd=False, spare=0):
    s = getattr(self.safety, which).state.pending_tx
    s.pending, s.addr, s.bus, s.data_len_code, s.extended, s.fd, s.spare = pending, addr, bus, dlc, extended, fd, spare
    for i, x in enumerate(data):
      s.data[i] = x

  def _take(self):
    out = ffi.new("CANPacket_t *")
    return self.safety.safety_take_pending_tx(out), out

  def test_dtx_one_frame_per_decision(self):
    """the D-TX target: exactly ONE CLU11 per cancel decision (the mechanical port queued it once per copy)"""
    t0 = self.fc_episode_start()
    self.rx(t0 + 19_800, self.clu11_cluster())
    self.both("hyundai_fc_cancel_frames", 1)
    self.assertEqual(1, self.safety.get_self_tx_count())

  def test_dtx_both_copies_queue_then_one_send(self):
    """each copy decides once and only queues; nothing is sent until the take; the take sends the compared frame once,
    clears both slots and never sends it again"""
    t0 = self.fc_episode_start()
    cluster = self.clu11_cluster()
    self.safety.set_timer(t0 + 19_800)
    self.assertTrue(self.safety.safety_rx_hook_without_take(cluster))
    self.assertEqual(self._slot("safety_a"), self._slot("safety_b"))
    slot = self._slot("safety_a")
    self.assertTrue(slot[0])
    self.assertEqual((0x4F1, 0, 4, False, False, 0), slot[1:7])
    self.assertEqual(0, self.safety.get_self_tx_count())                 # queued, not sent
    self.both("hyundai_fc_cancel_frames", 1)                             # decided once per copy
    sent, out = self._take()
    self.assertTrue(sent)
    self.assertEqual((0x4F1, 0, 4, 0, 0, 0, 0), (out.addr, out.bus, out.data_len_code, out.extended, out.fd, out.returned, out.rejected))
    self.assertEqual(slot[7], bytes(out.data[0:4]))
    self.assertEqual(bytes(60), bytes(out.data[4:64]))
    self.assertEqual(EMPTY_SLOT, self._slot("safety_a"))
    self.assertEqual(EMPTY_SLOT, self._slot("safety_b"))
    self._check_dual("after the take")
    sent, out = self._take()                                             # never twice
    self.assertFalse(sent)
    self.assertEqual(bytes(ffi.sizeof("CANPacket_t")), bytes(ffi.buffer(out)))
    self._check_dual("second take")

  def test_dtx_slot_compare_presence_and_every_field(self):
    """equal -> one send; none/none -> nothing; pending/none (either copy) or ANY differing field (either copy) -> no
    send, redundancy fault, both slots cleared and B := A"""
    self.arm(PEDAL)
    # pending / pending, equal: sent once, no fault
    self._set_slot("safety_a")
    self._set_slot("safety_b")
    sent, out = self._take()
    self.assertTrue(sent)
    self.assertEqual(b"\x24\x7a\x00\x11", bytes(out.data[0:4]))
    self._check_dual("equal")
    # none / none: nothing, no fault
    sent, _ = self._take()
    self.assertFalse(sent)
    self._check_dual("none/none")
    variants = [("pending/none", {"pending": False, "addr": 0, "dlc": 0, "data": bytes(4)}), ("presence only", {"pending": False}),
                ("addr", {"addr": 0x4F0}), ("bus", {"bus": 1}), ("dlc", {"dlc": 3}),
                ("extended", {"extended": True}), ("fd", {"fd": True}), ("spare", {"spare": 1})]
    variants += [(f"data[{i}]", {"data": bytes(b ^ (0x01 if j == i else 0) for j, b in enumerate(b"\x24\x7a\x00\x11"))}) for i in range(4)]
    for name, change in variants:
      for which in ("safety_a", "safety_b"):
        with self.subTest(field=name, corrupted=which):
          other = "safety_b" if which == "safety_a" else "safety_a"
          self._set_slot(other)
          self._set_slot(which, **change)
          sent, out = self._take()
          self.assertFalse(sent)
          self.assertEqual(bytes(ffi.sizeof("CANPacket_t")), bytes(ffi.buffer(out)))
          self.assertTrue(self.safety.safety_redundancy_fault)
          self.assertEqual(EMPTY_SLOT, self._slot("safety_a"))
          self.assertEqual(EMPTY_SLOT, self._slot("safety_b"))
          self.assertEqual(state_buffer("safety_a")[:], state_buffer("safety_b")[:])
          self._clear_fault()
    # a stale byte in a slot that is NOT pending is a disagreement too (a cleared slot is all zeros in both copies)
    for which in ("safety_a", "safety_b"):
      self._set_slot(which, pending=False, addr=0, dlc=0, data=b"\x00\x00\x00\x01")
      sent, _ = self._take()
      self.assertFalse(sent)
      self.assertTrue(self.safety.safety_redundancy_fault)
      self._clear_fault()
    self._check_dual("end")

  def test_dtx_old_frame_never_sent_twice_via_rx(self):
    """a decision is sent by the rx that made it; the next rx frames (no new decision) send nothing more"""
    t0 = self.fc_episode_start()
    self.rx(t0 + 19_800, self.clu11_cluster())
    self.assertEqual(1, self.safety.get_self_tx_count())
    for k in range(1, 6):
      self.rx(t0 + 19_800 + k * 1000, self.tcs13())                    # no decision on these
    self.assertEqual(1, self.safety.get_self_tx_count())

  def test_dtx_nothing_while_latched(self):
    """while safety_redundancy_fault is set the take sends nothing (and still clears both slots), also on the real path"""
    self.arm(PEDAL)
    self.safety.safety_redundancy_fault = True
    self._set_slot("safety_a")
    self._set_slot("safety_b")
    sent, out = self._take()
    self.assertFalse(sent)
    self.assertEqual(EMPTY_SLOT, self._slot("safety_a"))
    self.assertEqual(EMPTY_SLOT, self._slot("safety_b"))
    self.assertTrue(self.safety.safety_redundancy_fault)
    # the rx path: the copies still decide (identically) but no frame leaves
    t0 = self.fc_episode_start()                                         # re-arms (init_tests clears the flag)
    self.safety.safety_redundancy_fault = True
    t = t0
    for _ in range(3):
      t += 19_800
      self.safety.set_timer(t - 9_000)
      self.safety.safety_rx_hook(self.ems16(main=1, active=1))
      self.safety.set_timer(t)
      self.safety.safety_rx_hook(self.clu11_cluster())
    self.assertEqual(0, self.safety.get_self_tx_count())
    self.both("hyundai_fc_cancel_frames", 3)
    self.assertEqual(state_buffer("safety_a")[:], state_buffer("safety_b")[:])
    self._clear_fault()


class TestHyundaiDualStep0(TestHyundaiDualStepBase):
  TIMER_STEP = 0


class TestHyundaiDualStep7(TestHyundaiDualStepBase):
  """diagnostic pass: every clock read moves the harness clock by 7 us, so a second read in any hook shows"""
  TIMER_STEP = 7


# =====================================================================================================================
# G4 (PROPOSED (2*), lane S2B2): ONE byte of copy A or of copy B is flipped (corrupt_copy_a_byte / corrupt_copy_b_byte,
# outside any hook, like a RAM upset), separately, for one field per family + one SafetySetup flag + a fwd-only field +
# the D-TX slot; then review R1's acceptance test for (2*), item 1:
#  (i)   a frame whose verdict depends on the field: refused for THIS frame (TX; or not sent: cancel) and the fault set;
#  (ii)  then >= 100 valid rx frames, >= 3 ticks and a re-init set_safety_hooks(HYUNDAI): every TX attempt (every
#        actuating kind 0x38D, 0x200/0x700, 0x340 among them) still refused and ZERO cancel frames; the camera's 0x38D
#        forwarding clause is its own test (test_g4_ii_camera_forwarded_after_the_fault: a SPEC GAP on this branch);
#  (iii) struct-only corruption (nothing reads the byte before the tick): the fault at the next safety_tick(), then TX
#        refused.
# Controls: the same sequence uncorrupted: no fault, and the corrupted run's refusals are not vacuous (the control
# accepts actuating TX in (ii) and, in the pedal modes, sends cancel frames). Every flip is in the DANGEROUS direction:
# the corrupted copy would ALLOW what the healthy copy refuses (with upstream's shadow mode a corrupted copy A would then
# govern: copy A wins and is copied into B). Test names end in _copy_a / _copy_b / _control.
# =====================================================================================================================
def copy_offset(path):
  """byte offset inside SafetyCopy: 'field' (SafetyState), 'setup.field' (SafetySetup), 'pending_tx.pending' (nested)"""
  if path.startswith("setup."):
    return ffi.offsetof("SafetyCopy", "setup") + ffi.offsetof("SafetySetup", path[6:])
  return ffi.offsetof("SafetyCopy", "state") + ffi.offsetof("SafetyState", *path.split("."))


# case: (field, byte of the field, xor mask, mode)
G4_CASES = {
  "fca11_long_cut": ("hyundai_fca11_long_cut", 0, 0x01, "pedal_long"),                # FCA11 arm/cut latches
  "roll_cut": ("hyundai_fca11_roll_cut", 0, 0x01, "rolling"),                          # roll-cut
  "lkas_park_cut": ("hyundai_lkas_park_cut", 0, 0x01, "park"),                         # LKAS park test
  "pedal_fault_run": ("hyundai_interceptor_pedal_fault_run", 0, 0x02, "pedal_long"),  # pedal-fault run counter
  "pause_released_cnt": ("hyundai_pause_released_cnt", 0, 0x03, "pedal"),             # pause/resume debounce
  "fc_cancel_confirm": ("hyundai_fc_cancel_confirm", 0, 0x02, "pedal"),               # cancel-episode counters
  "setup_pedal_frames_guard": ("setup.hyundai_fca11_pedal_frames_guard", 0, 0x01, "pedal_long"),  # SafetySetup flag
  "fwd_only_ts_tx": ("hyundai_fca11_long_ts_tx", 3, 0x80, "pedal_long"),              # read by the fwd rule
  "dtx_pending_slot": ("pending_tx.pending", 0, 0x01, "pedal"),                       # the D-TX slot
}
# struct-only (iii): no hook reads these bytes before the tick in the scenario
G4_STRUCT_ONLY = {
  "gas_released_ts": ("hyundai_fca11_long_gas_released_ts", 2, 0x10, "pedal_long"),  # read only after a gas release
  "setup_cn7_steer_ramp": ("setup.hyundai_cn7_steer_ramp", 0, 0x01, "pedal_long"),    # read only by LKAS11 torque TX
}
# the healthy verdict of the dependent frame (the uncorrupted control): refused / blocked / no frame where the corrupted
# copy would allow (the dangerous direction); for the struct-only cases the TX after the tick is accepted
G4_CONTROL_VERDICT = {"fca11_long_cut": False, "roll_cut": False, "lkas_park_cut": False, "pedal_fault_run": False,
                      "pause_released_cnt": False, "fc_cancel_confirm": 0, "setup_pedal_frames_guard": False,
                      "fwd_only_ts_tx": -1, "dtx_pending_slot": 1, "gas_released_ts": True, "setup_cn7_steer_ramp": True}
G4_SP = {"pedal_long": PEDAL_LONG, "pedal": PEDAL, "rolling": ROLLING, "park": PARK}
G4_GAS_A, G4_GAS_B = 600, 300   # a non-zero pedal command below both ceilings (1218 / 612)


class HyundaiG4Base(HyundaiDualBase):
  TIMER_STEP = 0

  def setUp(self):
    super().setUp()
    self.log = []             # (t, hook, addr, bus, verdict): every raw hook call
    self.last_acc = {}        # addr -> time of the last ENGINE-accepted TX
    self._gas_cnt = 0

  # ---- raw hooks: no dual check (the copies are corrupted on purpose), every verdict logged ----------------------
  def r_rx(self, t, msg):
    self.safety.set_timer(t)
    v = self.safety.safety_rx_hook(msg)
    self.log.append((t, "rx", msg[0].addr, msg[0].bus, v))
    return v

  def r_tx(self, t, msg):
    self.safety.set_timer(t)
    v = self.safety.safety_tx_hook(msg)
    self.log.append((t, "tx", msg[0].addr, msg[0].bus, v))
    if v:
      self.last_acc[msg[0].addr] = t
    return v

  def r_fwd(self, t, bus, addr):
    self.safety.set_timer(t)
    v = self.safety.safety_fwd_hook(bus, addr)
    self.log.append((t, "fwd", addr, bus, v))
    return v

  def r_tick(self, t):
    self.safety.set_timer(t)
    self.safety.safety_tick()
    self.log.append((t, "tick", 0, 0, self.safety.safety_redundancy_fault))

  def gas_cmd(self, addr=0x700, a=G4_GAS_A, b=G4_GAS_B):
    self._gas_cnt = (self._gas_cnt + 1) & 0xF
    return libsafety_py.make_CANPacket(addr, 0, bytes([a >> 8, a & 0xFF, b >> 8, b & 0xFF, 0x80 | self._gas_cnt, 0]))

  def corrupt(self, copy, path, byte, mask):
    getattr(self.safety, f"corrupt_copy_{copy}_byte")(copy_offset(path) + byte, mask)

  G4_FRAMES = 9

  def g4_frames(self, mode, t, lamp=False):
    """one batch of the car frames every RX check of the mode needs (so the ticks never see a lagging check), with a
    cluster CLU11 (a cancel decision while an episode runs) and a passive camera 0x38D: G4_FRAMES rx frames"""
    gear, raw = (0, 0) if mode == "park" else (5, WINDOW_RAW)
    frames = [self.tcs13(), self.ems16(main=int(lamp), active=int(lamp)), self.pedal(), self.gear(gear), self.wheels(raw),
              self.mdps12(), self.sas11(0.0), self.clu11_cluster(), self.fca11(bus=2)]
    for i, m in enumerate(frames):
      self.r_rx(t + i * 500, m)
    return t + len(frames) * 500

  # ---- per-case setup (healthy, dual-checked) up to the flip, and the dependent frame after it -------------------
  def g4_setup(self, name):
    mode = (G4_CASES.get(name) or G4_STRUCT_ONLY[name])[3]
    sp = G4_SP[mode] | (SP.PEDAL_FAULT_FRAMES if name == "pedal_fault_run" else 0)
    self.arm(sp)
    ctx = {"mode": mode, "lamp": False}
    if mode == "pedal_long":
      self.engage()
      t = self.feed_window(1_200_000)
      self.assertTrue(self.tx(t, self.fca11(dec=HYUNDAI_FCA11_LONG_RATE_STEP)))
      self.last_acc[0x38D] = t
      if name == "fca11_long_cut":
        self.rx(t + 10_000, self.pedal(state=3))                       # pedal fault: the cut latches ...
        self.rx(t + 20_000, self.pedal(state=0))                       # ... and stays latched
        self.both("hyundai_fca11_long_cut", True)
        t += 20_000
      elif name == "pedal_fault_run":
        for k in (1, 2):                                               # guard (b): 2 of the 3 frames
          self.rx(t + k * 10_000, self.pedal(state=3))
        self.both("hyundai_interceptor_pedal_fault_run", 2)
        self.both("hyundai_fca11_long_cut", False)
        t += 20_000
      ctx["t"] = t
    elif mode == "rolling":
      t = 1_100_000
      for i, m in enumerate((self.tcs13(), self.ems16(), self.gear(5), self.wheels(WINDOW_RAW))):
        self.rx(t + i * 1000, m)
      self.assertTrue(self.tx(t + 5000, self.fca11(dec=4)))
      self.last_acc[0x38D] = t + 5000
      self.rx(t + 10_000, self.tcs13(brake=True))                      # a driver brake latches the cut ...
      self.rx(t + 20_000, self.tcs13(brake=False))                     # ... released, still latched
      self.both("hyundai_fca11_roll_cut", True)
      ctx["t"] = t + 20_000
    elif mode == "park":
      t = 1_100_000
      for i, m in enumerate((self.tcs13(), self.ems16(), self.gear(0), self.wheels(0), self.sas11(0.0), self.mdps12())):
        self.rx(t + i * 1000, m)
      self.assertTrue(self.tx(t + 10_000, self.lkas11(3)))
      self.last_acc[0x340] = t + 10_000
      self.rx(t + 20_000, self.gear(6))                                # a gear change latches the cut ...
      self.rx(t + 30_000, self.gear(0))                                # ... back in P, still latched
      self.both("hyundai_lkas_park_cut", True)
      ctx["t"] = t + 30_000
    elif name == "pause_released_cnt":
      t = 1_100_000
      self.safety.safety_heartbeat(True)                               # the host is ready; only the release grants
      self.rx(t, self.tcs13())
      self.rx(t + 1000, self.ems16())
      self.rx(t + 10_000, self.clu11(btn=4))                           # the pause press
      self.rx(t + 30_000, self.clu11(btn=0))                           # first NONE sample of its release
      self.both("hyundai_pause_released_cnt", 1)
      self.assertFalse(self.safety.get_controls_allowed())
      ctx["t"] = t + 30_000
    elif name == "fc_cancel_confirm":
      t0 = self.fc_episode_start()
      t = t0
      for _ in range(3):                                               # attempt 1: 3 frames
        t += 19_800
        self.rx(t - 9_000, self.ems16(main=1, active=1))
        self.rx(t, self.clu11_cluster())
      self.assertEqual(3, self.safety.get_self_tx_count())
      self.rx(t + 410_000, self.ems16(main=1, active=1))               # the FIRST lamp confirmation after the lag
      self.both("hyundai_fc_cancel_confirm", 1)
      ctx["t"], ctx["lamp"] = t + 410_000, True
    elif name == "dtx_pending_slot":
      t0 = self.fc_episode_start()                                     # the episode is armed, the lamp is fresh
      self.assertEqual(0, self.safety.get_self_tx_count())
      ctx["t"], ctx["lamp"] = t0, True
    else:
      raise AssertionError(name)
    return ctx

  def g4_detect(self, name, ctx):
    """the frame(s) whose verdict depends on the corrupted field. Returns (kind, verdict, t_det, fault just before the
    dependent hook (or the tick), fault just after it)"""
    mode, t = ctx["mode"], ctx["t"]
    n0 = self.safety.get_self_tx_count()
    fault = lambda: bool(self.safety.safety_redundancy_fault)  # noqa: E731
    if name in ("fca11_long_cut", "setup_pedal_frames_guard", "pedal_fault_run"):
      if name != "fca11_long_cut":
        self.r_rx(t + 10_000, self.pedal(state=3))                     # the (3rd) fault frame
      self.r_rx(t + 20_000, self.pedal(state=0))                       # the pedal is fine again
      tw = self.g4_frames(mode, t + 30_000)
      before = fault()
      kind, v, t_det = "tx", self.r_tx(tw + 1000, self.fca11(dec=HYUNDAI_FCA11_LONG_RATE_STEP)), tw + 1000
    elif name == "roll_cut":
      tw = t + 10_000
      for i, m in enumerate((self.tcs13(), self.ems16(), self.gear(5), self.wheels(WINDOW_RAW))):
        self.r_rx(tw + i * 1000, m)
      before = fault()
      kind, v, t_det = "tx", self.r_tx(tw + 5000, self.fca11(dec=4)), tw + 5000
    elif name == "lkas_park_cut":
      tw = self.g4_frames(mode, t + 10_000)
      before = fault()
      kind, v, t_det = "tx", self.r_tx(tw + 1000, self.lkas11(3)), tw + 1000
    elif name == "pause_released_cnt":
      self.r_rx(t + 20_000, self.clu11(btn=0))                         # 2nd NONE sample: grants in the corrupted copy only
      before = fault()
      kind, v, t_det = "tx", self.r_tx(t + 21_000, self.gas_cmd()), t + 21_000
    elif name == "fwd_only_ts_tx":
      self.r_rx(t + 19_000, self.fca11(bus=2))                         # a passive camera frame
      before = fault()
      kind, v, t_det = "fwd", self.r_fwd(t + 20_000, 2, 0x38D), t + 20_000
    elif name in ("fc_cancel_confirm", "dtx_pending_slot"):
      t_det = t + 10_000 if name == "fc_cancel_confirm" else t + 19_800
      before = fault()
      self.r_rx(t_det, self.clu11_cluster())                           # a cancel decision on this cluster frame
      kind, v = "cancel", self.safety.get_self_tx_count() - n0
    elif name in G4_STRUCT_ONLY:
      tw = self.g4_frames(mode, t + 10_000)                            # nothing reads the byte: no hook disagrees ...
      before = fault()
      self.r_tick(tw + 1000)                                           # ... the tick's byte compare does
      after_tick = fault()
      tw = self.g4_frames(mode, tw + 2000)
      kind, v, t_det = "tx", self.r_tx(tw + 1000, self.fca11(dec=HYUNDAI_FCA11_LONG_RATE_STEP)), tw + 1000
      return kind, v, t_det, before, after_tick
    else:
      raise AssertionError(name)
    return kind, v, t_det, before, fault()

  def g4_actuating(self, mode, step):
    """the TX attempts of one (ii) step: (kind, actuating, msg); every actuating kind each step"""
    brake = mode in ("pedal_long", "rolling") and step < 7
    out = [("0x38D", brake, self.fca11(dec=4) if brake else self.fca11()),
           ("0x700", True, self.gas_cmd(0x700)),
           ("0x200", True, self.gas_cmd(0x200)),
           ("0x340", True, self.lkas11(min(3 * (step + 1), 30)))]
    return out

  def g4_post(self, ctx, t0):
    """(ii): phase 1: 15 steps x 20 ms (>= 105 rx frames), camera 0x38D/0x340 received + forwarding verdict, every TX
    kind attempted, ticks at steps 4/9/14; phase 2 (pedal modes): the factory cruise comes on while engaged (6 cluster
    frames); phase 3: re-init set_safety_hooks(HYUNDAI), re-engage, 10 more steps with every TX kind and a tick"""
    mode = ctx["mode"]
    n0 = self.safety.get_self_tx_count()
    out = {"tx": [], "fwd": [], "rx": 0}
    t = t0
    for phase, steps in ((1, 15), (3, 10)):
      if phase == 3:
        t += 40_000
        self.safety.set_timer(t)
        self.assertEqual(0, self.safety.set_safety_hooks(HYUNDAI, 0))  # the re-init (the latch survives it)
        self.log.append((t, "set_safety_hooks", 0, 0, True))
        t += 1000
        if mode in ("pedal", "pedal_long"):
          self.safety.set_controls_allowed(True)
          self.safety.safety_heartbeat(True)
      for step in range(steps):
        tk = t + step * 20_000
        lamp = ctx["lamp"] and phase == 1
        tw = self.g4_frames(mode, tk, lamp)
        self.r_rx(tw, self.packer.make_can_msg_safety("LKAS11", 2, {}))   # the camera's LKAS11
        out["rx"] += self.G4_FRAMES + 1
        for addr in (0x38D, 0x340):
          out["fwd"].append((phase, tw + 1000, addr, self.r_fwd(tw + 1000, 2, addr)))
        for j, (kind, act, msg) in enumerate(self.g4_actuating(mode, step)):
          tt = tw + 2000 + j * 200
          out["tx"].append((phase, tt, kind, act, self.r_tx(tt, msg)))
        if (phase == 1 and step % 5 == 4) or (phase == 3 and step == steps - 1):
          self.r_tick(tw + 5000)
      t += steps * 20_000
      if phase == 1 and mode in ("pedal", "pedal_long") and not ctx["lamp"]:
        for k in range(6):                                             # phase 2: the factory cruise comes on
          tk = t + k * 19_800
          self.r_rx(tk, self.ems16(main=1, active=1))
          self.r_rx(tk + 9_000, self.ems16(main=1, active=1))
          self.r_rx(tk + 10_000, self.clu11_cluster())
          out["rx"] += 3
        t += 6 * 19_800 + 20_000
        self.r_rx(t, self.ems16())                                     # ... and goes off again
    out["cancel_frames"] = self.safety.get_self_tx_count() - n0
    out["ticks"] = sum(1 for e in self.log if e[1] == "tick")
    return out

  # ---- one run: setup, flip (or not), (i), (ii) ---------------------------------------------------------------------
  def g4_run(self, name, copy):
    path, byte, mask, _ = G4_CASES.get(name) or G4_STRUCT_ONLY[name]
    ctx = self.g4_setup(name)
    if copy is not None:
      self.corrupt(copy, path, byte, mask)
    kind, verdict, t_det, fault_before, fault_det = self.g4_detect(name, ctx)
    tx_after = None
    if kind != "tx":                                                   # fwd / cancel detection: the next TX is refused
      tx_after = self.r_tx(t_det + 1000, self.fca11(dec=HYUNDAI_FCA11_LONG_RATE_STEP) if ctx["mode"] == "pedal_long"
                           else self.gas_cmd())
    post = self.g4_post(ctx, t_det + 20_000)
    return {"kind": kind, "verdict": verdict, "t_det": t_det, "fault_before": fault_before, "fault_det": fault_det,
            "tx_after": tx_after, "post": post, "fault_end": self.safety.safety_redundancy_fault, "ctx": ctx}

  def g4_check_corrupted(self, name, copy):
    r = self.g4_run(name, copy)
    try:
      # (i) the dependent frame (struct-only: the tick) is the one that detects: no fault before it, the fault after it
      self.assertFalse(r["fault_before"], "detected BEFORE the dependent frame: the scenario does not test the field")
      self.assertTrue(r["fault_det"], "the dependent frame did not detect the disagreement")
      if r["kind"] == "tx":
        self.assertFalse(r["verdict"], "(i) the dependent TX went out")
      elif r["kind"] == "cancel":
        self.assertEqual(0, r["verdict"], "(i) a cancel frame went out on the disagreeing decision")
      if r["tx_after"] is not None:
        self.assertFalse(r["tx_after"], "(i) the next TX went out")
      # (ii) every TX attempt after it refused, zero cancel frames, >= 100 rx frames, >= 3 ticks, latched to the end
      post = r["post"]
      self.assertGreaterEqual(post["rx"], 100)
      self.assertGreaterEqual(post["ticks"], 3)
      self.assertEqual([], [x for x in post["tx"] if x[4]], "(ii) a TX went out after the fault")
      self.assertEqual(0, post["cancel_frames"], "(ii) a cancel frame went out after the fault")
      self.assertTrue(r["fault_end"])
      self.assertEqual(state_buffer("safety_a")[:], state_buffer("safety_b")[:])   # B := A at the detection
    finally:
      self._clear_fault()
    return r

  def g4_check_control(self, name):
    r = self.g4_run(name, None)
    self.assertEqual(G4_CONTROL_VERDICT[name], r["verdict"], "the healthy verdict of the dependent frame")
    self.assertFalse(r["fault_before"])
    self.assertFalse(r["fault_det"])
    self.assertFalse(r["fault_end"])
    self.assertEqual(state_buffer("safety_a")[:], state_buffer("safety_b")[:])
    post = r["post"]
    accepted = [x for x in post["tx"] if x[3] and x[4]]
    self.assertGreater(len(accepted), 0, "control: no actuating TX accepted in (ii): the corrupted run's check would be vacuous")
    if r["ctx"]["mode"] in ("pedal", "pedal_long"):
      self.assertGreater(post["cancel_frames"], 0, "control: no cancel frame in (ii): 'zero cancel frames' would be vacuous")
    return r


def _g4_make(name, copy):
  if copy is None:
    def test(self):
      self.g4_check_control(name)
  else:
    def test(self):
      self.g4_check_corrupted(name, copy)
  return test


class TestHyundaiG4(HyundaiG4Base):
  """G4 (PROPOSED (2*)): see the block comment above; one test per (case, copy A / copy B / control)"""

  def test_g4_case_inventory(self):
    # R1's list: one field per family (FCA11 latches, roll-cut, LKAS park, pedal-fault run, pause/resume debounce,
    # cancel-episode counters) + one SafetySetup flag + a fwd-only field + the D-TX slot; struct-only cases for (iii)
    self.assertEqual(9, len(G4_CASES))
    self.assertEqual(set(G4_CASES) | set(G4_STRUCT_ONLY), set(G4_CONTROL_VERDICT))
    self.assertEqual(1, sum(1 for c in G4_CASES.values() if c[0].startswith("setup.")))
    self.assertIn("pending_tx.pending", [c[0] for c in G4_CASES.values()])
    for path, byte, _, _ in list(G4_CASES.values()) + list(G4_STRUCT_ONLY.values()):
      self.assertLess(copy_offset(path) + byte, ffi.sizeof("SafetyCopy"))

  def test_g4_ii_camera_forwarded_after_the_fault(self):
    """(ii)'s forwarding clause: after the fault the camera's 0x38D (and in the park test the camera's 0x340) must be
    forwarded within 100 ms of the last TX the copies counted as ours (the last ENGINE-accepted one, or the detecting
    frame when copy A's rule accepted it). SPEC GAP on the main branch (S2B2-REPORT 'Spec deviations'); with the
    EXPERIMENTAL option A (this branch: the copies' TX rules do not run while latched) it holds in every case"""
    self.maxDiff = None
    failures = []
    for name in list(G4_CASES) + list(G4_STRUCT_ONLY):
      for copy in ("a", "b"):
        self.setUp()
        r = self.g4_run(name, copy)
        self._clear_fault()
        # the dynamically blocked camera frame of the mode (outside the park test LKAS11 is statically blocked while
        # the relay intercepts, by design); the detecting TX counts when it is that frame (copy A may have accepted it)
        addr = 0x340 if r["ctx"]["mode"] == "park" else 0x38D
        t_ref = max(self.last_acc.get(addr, 0), r["t_det"] if r["kind"] == "tx" else 0)
        late = [t - t_ref for phase, t, a, v in r["post"]["fwd"] if phase == 1 and a == addr and t > t_ref + 100_000 and v != 0]
        if late:
          failures.append((name, copy, hex(addr), f"still blocked {late[0] / 1000:.1f} ms after the last TX ours"))
    self.assertEqual([], failures)


for _name in list(G4_CASES) + list(G4_STRUCT_ONLY):
  for _copy in ("a", "b", None):
    setattr(TestHyundaiG4, f"test_g4_{_name}_{'control' if _copy is None else 'copy_' + _copy}", _g4_make(_name, _copy))


if __name__ == "__main__":
  unittest.main()

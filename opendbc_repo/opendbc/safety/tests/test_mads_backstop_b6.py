#!/usr/bin/env python3
"""The MADS steering permission in the panda: the heartbeat backstop and what a safety-mode set does to it, on the dual engine.

UPSTREAM semantics (fork patch 0094). Until then fork patch 0068 kept the rules of the car's old B6 engine, for every brand:
a request edge did not restart the backstop's count and a safety-mode set kept the whole MADS state. This file pinned those
rules; the scenarios are the same, the expected values are upstream's now (sunnypilot/mads.h, safety.h set_hooks_copy):

  * the backstop: while lateral is allowed and the host's heartbeat says MADS is NOT engaged, every 1 Hz check counts a
    mismatch and the THIRD drops lateral. The count restarts when the heartbeat agrees at a check, when lateral is off at a
    check, and at every lateral REQUEST (rising edge of the MADS button, ACC main or controls_allowed), i.e. at a driver action.
  * a safety-mode set drops lateral and forgets the MADS history (edges, count, button sample, disengage reasons). Only the
    three flags the host sends with 0xdf and the heartbeat's own input survive. A new request is needed afterwards.

Every hook runs through HyundaiDualBase._at: after EVERY call no redundancy fault and copy A == copy B byte for byte;
the MADS values below are read from BOTH copies. LKAS11 probes (torque 3, steer request) are accepted exactly while
lateral is allowed (controls_allowed stays off: MADS lateral only). Run at timer_step 0 and 7 (one clock read per hook).
start() engages with the MADS button, as the driver does; the ACC-main cases run on the plain non-SCC mode, where the lamp is real.
"""
import unittest

from opendbc.car.structs import CarParams
from opendbc.safety.tests.common import state_buffer
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_hyundai_dual import HyundaiDualBase, HYUNDAI, SILENT
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP as SP

ffi = libsafety_py.ffi
NOOUTPUT = CarParams.SafetyModel.noOutput
# the car's carParamsSP.safetyParam on its routes (lane G56: cb/cc/cd): non-SCC, pedal longitudinal on the remapped IDs,
# LDA (MADS) button, FCA11 longitudinal, ... (2|4|8|16|16384|256|1024|4096; the remapped pedal is 16384, fork-private)
CAR_SP = SP.LONG_MAIN_CRUISE_TOGGLEABLE | SP.HAS_LDA_BUTTON | SP.NON_SCC | SP.GAS_INTERCEPTOR | SP.GAS_INTERCEPTOR_REMAPPED | \
         SP.FCA11_LONG | SP.CN7_STEER_RAMP | SP.PEDAL_FAULT_GRACE
MAIN_SP = SP.NON_SCC | SP.HAS_LDA_BUTTON   # no pedal: ACC main = the EMS16 CRUISE_LAMP_M lamp
STOCK_SCC = 0          # plain Hyundai with the factory SCC (PCM cruise): the op_controls_allowed re-init case
TQ = 3                 # one rate step: accepted from rest whenever lateral is allowed
CANCEL, NONE = 4, 0    # CLU11 CF_Clu_CruiseSwState
PAUSE_RELEASE = 3      # opendbc/sunnypilot/car/hyundai/pause_resume.py PAUSE_RELEASE_SAMPLES
REASON_LAG, REASON_HB = 2, 32
# (request edge, safety param it is real on)
EDGES = (("button", CAR_SP), ("controls", CAR_SP), ("button", MAIN_SP), ("acc_main", MAIN_SP), ("controls", MAIN_SP))
FLAGS = ("system_enabled", "disengage_lateral_on_brake", "pause_lateral_on_brake")


class MadsBackstopB6Base(HyundaiDualBase):
  TIMER_STEP = 0

  def setUp(self):
    super().setUp()
    self.t = 1_000_000
    self.sp = CAR_SP
    pedal = SP.HAS_LDA_BUTTON | SP.NON_SCC | SP.GAS_INTERCEPTOR | SP.GAS_INTERCEPTOR_REMAPPED
    self.assertEqual(pedal, CAR_SP & pedal)

  # ---- both copies --------------------------------------------------------------------------------------------------
  def _both(self, get):
    a, b = get(self.safety.safety_a.state), get(self.safety.safety_b.state)
    self.assertEqual(a, b)
    return a

  def lat(self):
    return bool(self._both(lambda s: s.controls_allowed_lateral))

  def count(self):
    return int(self._both(lambda s: s.heartbeat_engaged_mads_mismatches))

  def reason(self):
    return int(self._both(lambda s: s.m_mads_state.current_disengage.active_reason))

  # ---- events (time advances; every hook is dual-checked) -----------------------------------------------------------
  def step(self, dt=10_000):
    self.t += dt
    return self.t

  def start(self, sp=CAR_SP, flags=(True, False, False)):
    self.sp = sp
    self.arm(sp, t=self.step())
    # 0xdf: the host sends the alternative experience (MADS flags) in a non-car mode before the car mode
    self.safety.set_mads_params(*flags)
    self.hb(False)
    self.rx(self.step(), self.ems16(main=int(sp == MAIN_SP)))
    if sp != STOCK_SCC:
      self.edge("button")
      self.assertTrue(self.lat())
      self.assertEqual(0, self.count())

  def hb(self, engaged_mads):
    self.safety.safety_heartbeat_mads(engaged_mads)

  def reinit(self, mode=HYUNDAI):
    self.assertEqual(0, self._at(self.step(), self.safety.set_safety_hooks, mode, 0))

  def check(self, t=None):
    """the panda's 1 Hz block (main.c): heartbeat checks, then safety_tick, with every RX check fresh and valid"""
    t = self.step() if t is None else t
    self.safety.set_timer(t)
    self.safety.set_rx_checks_received(-1, 0)
    self._at(t, self.safety.safety_heartbeat_check, reads=0)
    self.tick(t)

  def lkas(self):
    return bool(self.tx(self.step(1_000), self.lkas11(TQ)))

  def button(self, pressed, t=None):
    self.rx(self.step() if t is None else t, self.packer.make_can_msg_safety("BCM_PO_11", 0, {"LDA_BTN": int(pressed)}))

  def mads_controls(self, controls):
    """controls_allowed as MADS reads it, straight into both copies (mads_state_update)"""
    self.safety.tick_mads_state(False, self.safety.get_acc_main_on(), controls, False, False)
    self._check_dual("tick_mads_state")

  def edge(self, kind):
    """one lateral-request rising edge of the given source; the inputs end where they started"""
    if kind == "button":
      self.button(True)
      self.button(False)
    elif kind == "acc_main":
      self.assertEqual(MAIN_SP, self.sp)
      self.rx(self.step(), self.ems16(main=0))   # a falling edge first (it exits lateral: ACC_MAIN_OFF) ...
      self.rx(self.step(), self.ems16(main=1))   # ... then the rising one
    else:                                        # a controls grant (the op_controls_allowed rising edge MADS reads)
      self.mads_controls(True)
      self.mads_controls(False)

  def pause_resume(self):
    """the fork's pedal pause/resume: a CANCEL press, then PAUSE_RELEASE released samples grant controls"""
    for _ in range(5):
      self.rx(self.step(20_000), self.clu11(btn=CANCEL))
    for _ in range(PAUSE_RELEASE):
      self.rx(self.step(20_000), self.clu11(btn=NONE))

  def expect(self, lat, count=None, msg=""):
    self.assertEqual(lat, self.lat(), msg)
    self.assertEqual(lat, self.lkas(), msg)
    if count is not None:
      self.assertEqual(count, self.count(), msg)

  def drop(self):
    """three mismatching checks drop lateral, the fourth (lateral off) resets the count"""
    for k in (1, 2, 3):
      self.check()
      self.expect(k < 3, k)
    self.check()
    self.expect(False, 0)


class TestMadsBackstopB6(MadsBackstopB6Base):

  # ---- the threshold ------------------------------------------------------------------------------------------------
  def test_drop_exactly_at_the_third_mismatching_check(self):
    self.start()
    self.expect(True, 0, "the MADS button engaged lateral")
    for k in (1, 2):
      self.check()
      self.expect(True, k, f"after check {k}")
    self.check()
    self.expect(False, 3, "the third check drops lateral")
    self.assertEqual(REASON_HB, self.reason())
    self.check()
    self.expect(False, 0, "lateral off at the next check: the count resets")

  # ---- a request edge restarts the count (upstream #562) ------------------------------------------------------------
  def test_request_edge_restarts_the_count(self):
    # one edge of each source at every position: before check 1, between 1-2, between 2-3. The count is 0 after it, and
    # lateral drops at the third check counted from the EDGE
    for kind, sp in EDGES:
      for pos in range(3):
        with self.subTest(kind=kind, sp=sp, pos=pos):
          self.start(sp)
          for k in range(1, pos + 1):
            self.check()
            self.expect(True, k, f"check {k}")
          self.edge(kind)
          self.expect(True, 0, "after the edge lateral is on and the count is 0")
          self.drop()

  def test_edge_after_the_drop_grants_three_more_checks(self):
    for kind, sp in EDGES:
      with self.subTest(kind=kind, sp=sp):
        self.start(sp)
        for _ in range(3):
          self.check()
        self.expect(False, 3)
        self.edge(kind)
        self.expect(True, 0, "re-granted after the drop, with a fresh count")
        self.drop()

  def test_repeated_edges_keep_lateral_only_while_they_come(self):
    # a driver action before every check keeps the permission; three checks after the last one it is gone
    for sp in (CAR_SP, MAIN_SP):
      with self.subTest(sp=sp):
        self.start(sp)
        for k in range(1, 7):
          for kind, on in EDGES:
            if on == sp:
              self.edge(kind)
          self.expect(True, 0)
          self.check()
          self.expect(True, 1, k)
        self.check()
        self.expect(True, 2)
        self.check()
        self.expect(False, 3)

  def test_edge_and_check_at_the_same_time(self):
    # a button press in the same microsecond as the check, before it and after it (rx and the 1 Hz tick never interleave)
    for before in (True, False):
      with self.subTest(edge_before_check=before):
        self.start()
        for k in range(1, 4):
          t = self.step()
          if before:
            self.button(True, t)
          self.check(t)
          self.assertEqual(1, self.count(), f"check {k}")
          if not before:
            self.button(True, t)
            self.assertEqual(0, self.count(), f"edge right after check {k}")
          self.assertTrue(self.lat(), f"check {k}")
          self.button(False)
        self.expect(True, 1 if before else 0)

  def test_pedal_pause_resume_grant_restarts_the_count(self):
    # the pedal pause/resume grant is an op_controls_allowed rising edge, a request edge like any other
    self.start()
    for k in (1, 2):
      self.check()
      self.expect(True, k)
    self.pause_resume()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(False)          # lateral only from here, the LKAS probe reads MADS lateral alone
    self.expect(True, 0, "the grant edge restarted the count")
    self.drop()

  # ---- the heartbeat clears it (non-regression of legitimate engagement) ---------------------------------------------
  def test_agreeing_heartbeat_clears_the_count(self):
    self.start()
    for k in (1, 2):
      self.check()
      self.expect(True, k)
    self.hb(True)
    self.check()
    self.expect(True, 0, "an agreeing check clears the count")
    self.hb(False)
    for k in (1, 2):
      self.check()
      self.expect(True, k)
    self.check()
    self.expect(False, 3)

  def test_agreement_between_checks_is_not_a_check(self):
    # only the value AT the check counts: an agreeing heartbeat that is gone again before the check clears nothing
    self.start()
    for k in (1, 2):
      self.check()
      self.hb(True)
      self.rx(self.step(), self.wheels(0))           # traffic while the heartbeat agrees
      self.hb(False)
      self.expect(True, k)
    self.check()
    self.expect(False, 3)

  def test_genuine_disengage_and_reengage(self):
    # the host follows the panda with up to 2 checks of heartbeat lag: lateral is never dropped by the backstop; with 3
    # checks of lag it is. Engagement here is the MADS button after a backstop drop
    for lag in range(4):
      with self.subTest(heartbeat_lag_checks=lag):
        self.start()
        self.hb(True)
        for _ in range(3):
          self.check()
          self.expect(True, 0)
        self.hb(False)                               # the host disengages MADS; the panda follows within 3 checks
        self.drop()
        self.edge("button")                          # the driver engages again
        self.expect(True, 0)
        for k in range(1, lag + 1):
          self.check()
          self.expect(k < 3, k)
        self.hb(True)                                # the host's heartbeat catches up
        for _ in range(3):
          self.check()
          self.expect(lag < 3, 0)

  def test_stuck_not_engaged_cycles(self):
    # a host that never reports MADS engaged: every engagement is dropped at its third check, never later
    self.start()
    for _ in range(4):
      self.drop()
      self.edge("button")
      self.expect(True, 0)

  def test_missing_heartbeat(self):
    # a stale 'engaged' heartbeat keeps lateral; on heartbeat loss main.c clears both heartbeat flags and sets SILENT:
    # that mode set drops lateral at once, and nothing brings it back
    self.start()
    self.hb(True)
    for _ in range(5):
      self.check()
      self.expect(True, 0)
    self.safety.safety_heartbeat(False)
    self.hb(False)
    self.reinit(SILENT)
    for _ in range(4):
      self.expect(False, 0, "SILENT: no permission and no TX")
      self.check()

  # ---- the MADS state across a safety-mode set ----------------------------------------------------------------------
  def _lag_exit(self):
    self.safety.set_timer(self.t)
    self.safety.set_rx_checks_received(-1, 0)
    self.tick(self.step(2_000_000))                   # every RX check lags: LAG exit
    self.expect(False)
    self.assertEqual(REASON_LAG, self.reason())

  def test_reinit_drops_lateral_and_count(self):
    # lateral on with 2 mismatches, then a same-mode re-init: off, count 0, and car traffic alone does not bring it back.
    # Only a new request does, with a fresh count
    for kind in ("button", "controls"):
      with self.subTest(edge_after_reinit=kind):
        self.start()
        for _ in (1, 2):
          self.check()
        self.reinit()
        self.expect(False, 0, "dropped by the mode set")
        self.assertEqual(0, self.reason())
        for m in (self.wheels(0), self.tcs13(), self.pedal(), self.gear(5), self.clu11()):
          self.rx(self.step(), m)
          self.expect(False, 0)
        self.edge(kind)
        self.expect(True, 0)
        self.drop()

  def test_reinit_with_acc_main_held(self):
    # plain non-SCC mode, the ACC-main lamp on throughout: the re-init forgets it, so the first EMS16 that shows it is a new
    # edge (upstream), after a LAG exit and with lateral still on alike
    for lag_first in (True, False):
      with self.subTest(lag_first=lag_first):
        self.start(MAIN_SP)
        if lag_first:
          self._lag_exit()
        self.reinit()
        self.rx(self.step(), self.wheels(0))
        self.expect(False, 0)
        self.rx(self.step(), self.ems16(main=1))
        self.expect(True, 0)

  def test_reinit_with_acc_main_off_stays_off(self):
    self.start(MAIN_SP)
    self.rx(self.step(), self.ems16(main=0))
    self.expect(False)
    self.reinit()
    for _ in range(5):
      self.rx(self.step(), self.ems16(main=0))
      self.expect(False, 0)

  def test_different_mode_and_back(self):
    # car mode -> NO_OUTPUT / SILENT -> car mode: lateral is gone from the first set on, with or without a 0xdf in between
    # (the host sends one before every car mode it sets). MADS itself stays enabled: the driver's button grants again
    for via in (NOOUTPUT, SILENT):
      for with_0xdf in (False, True):
        with self.subTest(via=via, with_0xdf=with_0xdf):
          self.start()
          self.hb(True)
          self.reinit(via)
          self.expect(False, 0)
          if with_0xdf:
            self.safety.set_mads_params(True, False, False)
          self.reinit(HYUNDAI)
          self.expect(False, 0)
          self.edge("button")
          self.expect(True, 0)

  def test_held_button_across_reinit(self):
    # the button history goes back to UNAVAILABLE, so a MADS button still held after the re-init reads as a press (upstream)
    self.start()
    self.button(True)                                 # held from here
    self.drop()                                       # lateral off by the backstop
    self.button(True)                                 # still held: no edge
    self.expect(False, 0)
    self.reinit()
    self.rx(self.step(), self.wheels(0))
    self.expect(False, 0)
    self.button(True)
    self.expect(True, 0)

  def test_held_controls_across_reinit(self):
    # the op_controls_allowed history is forgotten too: the first grant MADS sees after the re-init is a new edge. (The mode
    # set also zeroes controls_allowed itself, so on the car that grant needs a driver press.)
    self.start()
    self.mads_controls(True)
    self.drop()                                       # lateral off by the backstop, controls still held in MADS's history
    self.mads_controls(True)
    self.expect(False, 0, "a held grant is not a new edge")
    self.reinit()
    self.assertFalse(self.safety.get_controls_allowed())
    self.mads_controls(True)
    self.expect(True, 0)

  def test_reinit_held_cruise_needs_a_button(self):
    # factory SCC (PCM cruise), real frames: after a re-init the cruise that stayed on grants nothing by itself; the PCM
    # grant needs a recent button press, and that grant is a new lateral request
    self.start(sp=STOCK_SCC)
    self.safety.safety_heartbeat(True)                # openpilot engaged: controls_allowed survives the checks
    scc12 = self.packer.make_can_msg_safety("SCC12", 0, {"ACCMode": 1})
    for phase in ("engage", "after re-init"):
      self.rx(self.step(), scc12)
      self.assertFalse(self.safety.get_controls_allowed(), phase)
      self.assertFalse(self.lat(), phase)
      self.rx(self.step(), self.packer.make_can_msg_safety("SCC12", 0, {"ACCMode": 0}))
      self.rx(self.step(), self.clu11(btn=1))         # a recent user button press: the PCM grant needs one
      self.rx(self.step(), self.clu11(btn=0))
      self.rx(self.step(), scc12)
      self.assertTrue(self.safety.get_controls_allowed(), phase)
      self.assertTrue(self.lat(), phase)
      if phase == "engage":
        for k in (1, 2, 3):                           # (controls_allowed is on: LKAS is no probe of lateral here)
          self.check()
          self.assertEqual(k < 3, self.lat())
        self.reinit()

  @staticmethod
  def _leaves():
    """[(path, field)] of every scalar member of MADSState"""
    out = []

    def walk(ctype, path):
      for name, f in ctype.fields:
        if f.type.kind == "struct":
          walk(f.type, path + (name,))
        else:
          out.append((path + (name,), f))
    walk(ffi.typeof("MADSState"), ())
    return out

  def _leaf(self, copy, path):
    obj = copy.state.m_mads_state
    for p in path[:-1]:
      obj = getattr(obj, p)
    return obj, path[-1]

  def test_every_mads_member_is_reset_by_a_mode_set(self):
    # completeness: every leaf of MADSState, the button sample, lateral and the count go back to their boot values through
    # set_safety_hooks, whatever they were. Kept: the three flags of 0xdf and the heartbeat's input
    copies = (self.safety.safety_a, self.safety.safety_b)
    self.arm(CAR_SP, t=self.step())
    self.safety.set_mads_params(True, False, False)
    leaves = self._leaves()
    self.assertGreaterEqual(len(leaves), 22)
    boot = {path: getattr(*self._leaf(copies[0], path)) for path, _ in leaves}
    for mode in (HYUNDAI, SILENT, NOOUTPUT, HYUNDAI):
      with self.subTest(mode=mode):
        poked = {}
        for path, f in leaves:
          v = 1 if f.bitsize == 1 or path[-1] in FLAGS else (1 if boot[path] != 1 else 2)
          poked[path] = v
          for c in copies:
            obj, name = self._leaf(c, path)
            setattr(obj, name, v)
        for c in copies:
          c.state.controls_allowed_lateral = True
          c.state.heartbeat_engaged_mads = True
          c.state.heartbeat_engaged_mads_mismatches = 2
          c.state.mads_button_press = 1
        self.reinit(mode)
        for c in copies:
          for path, _ in leaves:
            want = poked[path] if path[-1] in FLAGS else boot[path]
            self.assertEqual(want, getattr(*self._leaf(c, path)), ".".join(path))
          self.assertFalse(c.state.controls_allowed_lateral)
          self.assertTrue(c.state.heartbeat_engaged_mads)
          self.assertEqual(0, c.state.heartbeat_engaged_mads_mismatches)
          self.assertEqual(255, c.state.mads_button_press)   # MADS_BUTTON_UNAVAILABLE (-1), a packed 1-byte enum
        self.assertEqual(state_buffer("safety_a")[:], state_buffer("safety_b")[:])

  def test_alternative_experience_reinitialises_mads(self):
    # 0xdf: lateral, request, ACC-main and button history are reset
    self.start(MAIN_SP)
    self.safety.set_mads_params(True, False, False)
    self.assertFalse(self.lat())
    self.assertFalse(self.safety.get_controls_requested_lateral())
    self.assertFalse(self._both(lambda s: s.m_mads_state.acc_main.previous))
    self.assertEqual(0xFF, self._both(lambda s: s.m_mads_state.mads_button.last))  # MADS_BUTTON_UNAVAILABLE (-1)

  def test_static_boot_state_of_both_copies(self):
    # a FRESH libsafety image (never touched by init_tests): both copies equal, and the MADS button sample is UNAVAILABLE
    # from the first safety-mode set on (the panda sets one before it receives anything)
    lib = ffi.dlopen(libsafety_py._build_libsafety())

    def copies():
      return [bytes(ffi.buffer(ffi.addressof(lib, n))) for n in ("safety_a", "safety_b")]
    a, b = copies()
    self.assertEqual(a, b)
    self.assertEqual(0, lib.set_safety_hooks(SILENT, 0))
    a, b = copies()
    self.assertEqual(a, b)
    self.assertEqual(255, lib.safety_a.state.mads_button_press)   # ButtonState is a packed 1-byte enum: -1 reads as 255
    self.assertEqual(255, lib.safety_b.state.mads_button_press)
    self.assertFalse(lib.safety_a.state.controls_allowed_lateral)


class TestMadsBackstopB6Step7(TestMadsBackstopB6):
  TIMER_STEP = 7


if __name__ == "__main__":
  unittest.main()

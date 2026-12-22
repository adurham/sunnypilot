#!/usr/bin/env python3
"""Fork patch 0068: the MADS lateral heartbeat backstop and the MADS state across a safety-mode set, with the semantics
of the car's B6 engine (sunnypilot 2497f7954e opendbc_repo: sunnypilot/mads.h:136-145, safety.h:226-229/339-348/434-475).

The backstop: while MADS lateral is allowed and the host's 1 Hz heartbeat says MADS is NOT engaged, every heartbeat check
counts a mismatch, and the THIRD drops lateral. B6 resets that count only inside the check (heartbeat agrees, or lateral
is off at the check). Two upstream mechanisms the B8 sync carries made the port keep lateral longer (lane G56, MEASURED:
LKAS torque up to 384 accepted for up to 5 checks after B6 dropped lateral):
  E2M  upstream #562 (opendbc 878f2a6f9): every lateral-request RISING edge (MADS button, ACC main, controls_allowed - the
       fork's pedal pause/resume grant is one) zeroed the count.
  E0   upstream's engine zero-fills the whole per-copy state on every safety-mode set: the MADS edge history then reads a
       held ACC main / MADS button / controls grant as a new rising edge (lateral re-granted after a LAG exit), and the
       count / lateral start over. B6's set_safety_hooks never touched MADS (only 0xdf re-initialises it).
0068 removes the edge reset and keeps the whole MADS state across a mode set (member by member, padding stays zero).

Every hook runs through HyundaiDualBase._at: after EVERY call no redundancy fault and copy A == copy B byte for byte;
the MADS values below are read from BOTH copies. LKAS11 probes (torque 3, steer request) are accepted exactly while
lateral is allowed (controls_allowed stays off: MADS lateral only). Run at timer_step 0 and 7 (one clock read per hook).
The expected values are B6's (cross-checked against the B6 engine itself by lane S2B-6's twin harness).
In pedal mode every EMS16 says ACC main on (modes/hyundai.h), so lateral engages at the first EMS16 after 0xdf.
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
# LDA (MADS) button, FCA11 longitudinal, ... (2|4|8|16|32|256|1024|4096)
CAR_SP = 5438
STOCK_SCC = 0          # plain Hyundai with the factory SCC (PCM cruise): the op_controls_allowed re-init case
TQ = 3                 # one rate step: accepted from rest whenever lateral is allowed
CANCEL, NONE = 4, 0    # CLU11 CF_Clu_CruiseSwState
PAUSE_RELEASE = 3      # opendbc/sunnypilot/car/hyundai/pause_resume.py PAUSE_RELEASE_SAMPLES
REASON_LAG, REASON_HB = 2, 32
EDGES = ("button", "acc_main", "controls")


class MadsBackstopB6Base(HyundaiDualBase):
  TIMER_STEP = 0

  def setUp(self):
    super().setUp()
    self.t = 1_000_000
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
    self.arm(sp, t=self.step())
    # 0xdf: the host sends the alternative experience (MADS flags) in a non-car mode before the car mode
    self.safety.set_mads_params(*flags)
    self.hb(False)
    self.rx(self.step(), self.ems16())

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

  def mads_inputs(self, acc_main=True, controls=False):
    """MADS inputs straight into both copies (mads_state_update), consistent with the pedal-mode safety state"""
    self.safety.tick_mads_state(False, acc_main, controls, False, False)
    self._check_dual("tick_mads_state")

  def edge(self, kind):
    """one lateral-request rising edge of the given source; the inputs end where they started"""
    if kind == "button":
      self.button(True)
      self.button(False)
    elif kind == "acc_main":
      self.mads_inputs(acc_main=False)     # a falling edge first (it exits lateral: ACC_MAIN_OFF) ...
      self.rx(self.step(), self.ems16())   # ... then the rising one from a real EMS16
    else:                                  # a controls grant (the op_controls_allowed rising edge MADS reads)
      self.mads_inputs(controls=True)
      self.mads_inputs(controls=False)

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
    self.expect(True, 0, "ACC main (first EMS16) engaged lateral")
    for k in (1, 2):
      self.check()
      self.expect(True, k, f"after check {k}")
    self.check()
    self.expect(False, 3, "the third check drops lateral")
    self.assertEqual(REASON_HB, self.reason())
    self.check()
    self.expect(False, 0, "lateral off at the next check: the count resets")

  # ---- request edges never extend the backstop (E2M) ------------------------------------------------------------------
  def test_request_edge_before_after_each_check(self):
    # one edge of each source at every position: before check 1, between 1-2, between 2-3. B6 drops at check 3 counted
    # from the engagement, whatever the edge
    for kind in EDGES:
      for pos in range(3):
        with self.subTest(kind=kind, pos=pos):
          self.start()
          for k in range(1, 4):
            if k - 1 == pos:
              self.edge(kind)
              self.expect(True, k - 1, "after the edge lateral is on and the count unchanged")
            self.check()
            self.expect(k < 3, k, f"check {k}")

  def test_edge_after_the_drop_lasts_until_the_next_check(self):
    # B6: the count stays at 3 until the next check, so lateral re-granted by an edge right after the drop is dropped
    # again at that check (count 4); one check later the count is 0 (lateral off) and an edge starts a fresh 3
    for kind in EDGES:
      with self.subTest(kind=kind):
        self.start()
        for _ in range(3):
          self.check()
        self.expect(False, 3)
        self.edge(kind)
        self.expect(True, 3, "re-granted after the drop")
        self.check()
        self.expect(False, 4, "dropped again at the next check")
        self.check()
        self.expect(False, 0)
        self.edge(kind)
        for k in (1, 2, 3):
          self.check()
          self.expect(k < 3, k)

  def test_repeated_edges(self):
    # edges of every source between every check (several per gap): still the third check
    self.start()
    for k in range(1, 4):
      for kind in EDGES + EDGES:
        self.edge(kind)
      self.expect(True, k - 1)
      self.check()
      self.expect(k < 3, k)

  def test_edge_and_check_at_the_same_time(self):
    # a button press in the same microsecond as the check, before it and after it (rx and the 1 Hz tick never
    # interleave). Before: no effect on the count. After the dropping check: re-granted until the next check (count 4)
    for before in (True, False):
      with self.subTest(edge_before_check=before):
        self.start()
        for k in range(1, 4):
          t = self.step()
          if before:
            self.button(True, t)
          self.check(t)
          self.assertEqual(k, self.count(), f"check {k}")
          self.assertEqual(k < 3, self.lat(), f"check {k}")
          if not before:
            self.button(True, t)
            self.assertEqual(True, self.lat(), f"edge right after check {k}")
          self.button(False)
        self.expect(not before, 3)
        self.check()
        self.expect(False, 0 if before else 4)

  def test_pedal_pause_resume_grant_does_not_extend(self):
    # the G56 reproducer's path (out/finding_e2m_min.json): the pedal pause/resume grant is an op_controls_allowed rising
    # edge; on the S2C tip it zeroed the count and the port kept lateral (torque accepted) after B6's third check
    self.start()
    self.pause_resume()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(False)          # lateral only from here, the LKAS probe reads MADS lateral alone
    for k in (1, 2):
      self.check()
      self.expect(True, k)
    self.pause_resume()                              # a second grant edge between checks 2 and 3
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(False)
    self.expect(True, 2, "the grant edge keeps the count")
    self.check()
    self.expect(False, 3, "B6 drops at the third check; the S2C tip kept lateral (count 1)")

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
      self.edge("button")
      self.hb(False)
      self.expect(True, k)
    self.check()
    self.expect(False, 3)

  def test_genuine_disengage_and_reengage(self):
    # the host follows the panda with up to 2 checks of heartbeat lag: lateral is never dropped by the backstop; with 3
    # checks of lag it is (B6, and the #562 race the lane assesses). Engagement here is the MADS button after a
    # backstop drop (pedal mode: ACC main is always on, the button is the driver's engage)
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
    # a stale 'engaged' heartbeat keeps lateral (B6 and B8 alike); on heartbeat loss B8's main.c clears both heartbeat
    # flags and sets SILENT: the MADS state survives the mode set (B6), SILENT refuses every TX, the checks drop lateral
    self.start()
    self.hb(True)
    for _ in range(5):
      self.check()
      self.expect(True, 0)
    self.safety.safety_heartbeat(False)
    self.hb(False)
    self.reinit(SILENT)
    self.assertTrue(self.lat())
    self.assertFalse(self.lkas(), "SILENT transmits nothing")
    for k in (1, 2, 3):
      self.check()
      self.assertEqual(k < 3, self.lat())
      self.assertFalse(self.lkas())

  # ---- the MADS state across a safety-mode set (E0) -----------------------------------------------------------------
  def _lag_exit(self):
    self.safety.set_timer(self.t)
    self.safety.set_rx_checks_received(-1, 0)
    self.tick(self.step(2_000_000))                   # every RX check lags: LAG exit
    self.expect(False)
    self.assertEqual(REASON_LAG, self.reason())

  def test_reinit_with_acc_main_held_after_lag(self):
    # the G56 E0 cause (g53, clock episode 142): ACC main held, lateral exited for LAG, then a SAME-mode re-init whose
    # first frame is the ACC-main frame (EMS16): no edge in B6 (previous stays 1), lateral stays off
    self.start()
    self._lag_exit()
    self.reinit()
    for _ in range(5):
      self.rx(self.step(), self.ems16())
      self.expect(False, msg="a held ACC main is not a new edge after a re-init (the S2C tip re-granted here)")

  def test_reinit_then_other_frame_first_regrants_like_b6(self):
    # B6 semantics, stated honestly: the re-init zeroes acc_main_on (B6's reset list), so a frame without ACC main
    # before the first EMS16 is a FALLING edge and the next EMS16 a RISING one: B6 re-grants there too
    self.start()
    self._lag_exit()
    self.reinit()
    self.rx(self.step(), self.wheels(0))
    self.expect(False)
    self.rx(self.step(), self.ems16())
    self.expect(True, 0)

  def test_reinit_keeps_lateral_and_count(self):
    # lateral on with 2 mismatches, then a same-mode re-init (its first frame the EMS16), with or without a new request
    # edge after it: B6 keeps lateral AND the count across the mode set and drops at the next check
    for edge in (None,) + EDGES:
      with self.subTest(edge_after_reinit=edge):
        self.start()
        for _ in (1, 2):
          self.check()
        self.reinit()
        self.rx(self.step(), self.ems16())
        self.expect(True, 2, "kept across the mode set")
        if edge is not None:
          self.edge(edge)
          self.expect(True, 2)
        self.check()
        self.expect(False, 3)

  def test_reinit_check_then_edge(self):
    # the count-divergence case: lateral on with 2 mismatches, a re-init, a check, THEN a new edge. B6 drops at that
    # check (count 3) and the edge's re-grant lasts until the next one (count 4). Clearing lateral at the re-init instead
    # (count reset by the lateral-off check, re-granted with a fresh count) would keep lateral 2 checks past B6
    self.start()
    for _ in (1, 2):
      self.check()
    self.reinit()
    self.rx(self.step(), self.ems16())
    self.check()
    self.expect(False, 3)
    self.edge("button")
    self.expect(True, 3)
    self.check()
    self.expect(False, 4)

  def test_different_mode_and_back(self):
    # car mode -> NO_OUTPUT / SILENT -> car mode: B6 keeps MADS across both sets (no TX outside the car mode); only 0xdf
    # (the host sends it before every car mode it sets) re-initialises MADS
    for via in (NOOUTPUT, SILENT):
      for with_0xdf in (False, True):
        with self.subTest(via=via, with_0xdf=with_0xdf):
          self.start()
          self.hb(True)
          self.reinit(via)
          self.assertTrue(self.lat())
          self.assertFalse(self.lkas())
          if with_0xdf:
            self.safety.set_mads_params(True, False, False)
          self.reinit(HYUNDAI)
          # without 0xdf lateral survives both sets; 0xdf cleared it (and the ACC-main history: the EMS16 is a new edge)
          self.assertEqual(not with_0xdf, self.lat())
          self.rx(self.step(), self.ems16())
          self.expect(True, 0)

  def test_held_button_across_reinit(self):
    # the MADS button held through a same-mode re-init is not a new press (the S2C tip read it as one: its re-init set
    # the button sample and its history to UNAVAILABLE)
    self.start()
    self.button(True)                                 # held from here
    self.drop()                                       # lateral off by the backstop, ACC main still on
    self.reinit()
    self.rx(self.step(), self.ems16())
    self.button(True)                                 # still held: no edge
    self.expect(False)
    self.button(False)
    self.button(True)                                 # a new press
    self.expect(True, 0)

  def test_held_controls_across_reinit(self):
    # op_controls_allowed history: controls held through a re-init. A held grant that is the FIRST MADS update after the
    # re-init is no edge in B6 (previous kept at 1); the S2C tip saw a rising edge and re-granted lateral. With any update
    # in between it is a falling then a rising edge (the re-init zeroes controls_allowed): re-granted in B6 too
    self.start()
    self.mads_inputs(controls=True)                   # controls held (lateral already on from ACC main)
    self.drop()                                       # lateral off by the backstop, controls still held in MADS's history
    self.reinit()
    self.mads_inputs(controls=True)
    self.expect(False, 0, "a held grant is not a new edge after a re-init")
    self.mads_inputs(controls=False)
    self.mads_inputs(controls=True)
    self.expect(True, 0)

  def test_reinit_held_cruise_regrants_like_b6(self):
    # factory SCC (PCM cruise), real frames: the PCM grant needs a button press first, whose frame already reads the
    # zeroed controls_allowed (falling edge), so the grant after a re-init IS a new edge in B6 as well: lateral re-granted
    self.start(sp=STOCK_SCC)
    self.safety.safety_heartbeat(True)                # openpilot engaged: controls_allowed survives the checks
    scc12 = self.packer.make_can_msg_safety("SCC12", 0, {"ACCMode": 1})
    for phase in ("engage", "after re-init"):
      self.rx(self.step(), self.clu11(btn=1))         # a recent user button press: the PCM grant needs one
      self.rx(self.step(), self.clu11(btn=0))
      self.rx(self.step(), scc12)
      self.assertTrue(self.safety.get_controls_allowed(), phase)
      self.assertTrue(self.lat(), phase)
      if phase == "engage":
        self.drop_with_controls()                     # (controls_allowed is on: LKAS is no probe of lateral here)
        self.reinit()

  def drop_with_controls(self):
    for k in (1, 2, 3):
      self.check()
      self.assertEqual(k < 3, self.lat())
    self.check()
    self.assertFalse(self.lat())
    self.assertEqual(0, self.count())

  def test_every_mads_member_survives_a_mode_set(self):
    # completeness of mads_keep_state(): every leaf of MADSState, the button sample, lateral and both heartbeat fields
    # keep their values through set_safety_hooks; padding stays zero and the copies stay equal (tearDown + _at)
    self.start()
    leaves = []

    def walk(ctype, path):
      for name, f in ctype.fields:
        if f.type.kind == "struct":
          walk(f.type, path + (name,))
        else:
          leaves.append((path + (name,), f))
    walk(ffi.typeof("MADSState"), ())
    self.assertGreaterEqual(len(leaves), 22)
    values = {}
    for k, (path, f) in enumerate(leaves):
      v = 1 if f.bitsize == 1 else (k % 2) + 1
      values[path] = v
      for c in (self.safety.safety_a, self.safety.safety_b):
        obj = c.state.m_mads_state
        for p in path[:-1]:
          obj = getattr(obj, p)
        setattr(obj, path[-1], v)
    for c in (self.safety.safety_a, self.safety.safety_b):
      c.state.controls_allowed_lateral = True
      c.state.heartbeat_engaged_mads = True
      c.state.heartbeat_engaged_mads_mismatches = 2
      c.state.mads_button_press = 1
    for mode in (HYUNDAI, SILENT, NOOUTPUT, HYUNDAI):
      self.reinit(mode)
      for c in (self.safety.safety_a, self.safety.safety_b):
        for path, v in values.items():
          obj = c.state.m_mads_state
          for p in path[:-1]:
            obj = getattr(obj, p)
          self.assertEqual(v, getattr(obj, path[-1]), ".".join(path))
        self.assertTrue(c.state.controls_allowed_lateral)
        self.assertTrue(c.state.heartbeat_engaged_mads)
        self.assertEqual(2, c.state.heartbeat_engaged_mads_mismatches)
        self.assertEqual(1, c.state.mads_button_press)
    self.assertEqual(state_buffer("safety_a")[:], state_buffer("safety_b")[:])

  def test_alternative_experience_reinitialises_mads(self):
    # 0xdf is unchanged (B6 mads.h:43-64 / :152-165): lateral, request, ACC-main and button history are reset
    self.start()
    self.edge("button")
    self.safety.set_mads_params(True, False, False)
    self.assertFalse(self.lat())
    self.assertFalse(self.safety.get_controls_requested_lateral())
    self.assertFalse(self._both(lambda s: s.m_mads_state.acc_main.previous))
    self.assertEqual(0xFF, self._both(lambda s: s.m_mads_state.mads_button.last))  # MADS_BUTTON_UNAVAILABLE (-1)

  def test_static_boot_state_of_both_copies(self):
    # a FRESH libsafety image (never touched by init_tests): both copies equal and the MADS button sample UNAVAILABLE, as B6's boot value
    lib = ffi.dlopen(libsafety_py._build_libsafety())
    a = bytes(ffi.buffer(ffi.addressof(lib, "safety_a")))
    b = bytes(ffi.buffer(ffi.addressof(lib, "safety_b")))
    self.assertEqual(a, b)
    self.assertEqual(255, lib.safety_a.state.mads_button_press)   # ButtonState is a packed 1-byte enum: -1 reads as 255
    self.assertEqual(255, lib.safety_b.state.mads_button_press)


class TestMadsBackstopB6Step7(TestMadsBackstopB6):
  TIMER_STEP = 7


if __name__ == "__main__":
  unittest.main()

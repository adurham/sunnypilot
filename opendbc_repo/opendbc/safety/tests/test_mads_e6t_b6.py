#!/usr/bin/env python3
"""Fork patch 0069: an RX check that is INVALID but not lagging (bad checksum / counter, or never seen within a second of the
timer's zero) at the 1 Hz tick does not drop MADS lateral, as in the car's B6 engine (sunnypilot 2497f7954e opendbc_repo
safety.h:339-348: `controls_allowed = false; mads_exit_controls(LAG)` only when the check is LAGGING; an invalid check clears
controls_allowed only).

Upstream's tick_copy also drops MADS lateral on an invalid check. That drop makes the next heartbeat check see lateral off and
reset heartbeat_engaged_mads_mismatches, which B6 keeps counting, and a later request edge re-grants lateral with a fresh count
(lane S2B-6 section 8, residual R1; lane S2B-7 twin: 2 more heartbeat checks, about 2 s, of lateral and LKAS torque up to +-384
after B6's cutoff, with or without 0068).

This file stands alone (it does not import 0068's test file). Every hook runs through HyundaiDualBase._at: after EVERY call no
redundancy fault and copy A == copy B byte for byte; the MADS values are read from BOTH copies. LKAS11 probes (torque 3, steer
request) are accepted exactly while MADS lateral is allowed (controls_allowed stays off). Run at timer_step 0 and 7.
The expected values are B6's (cross-checked against the B6 engine itself by lane S2B-7's twin harness). The last class is a
model-based test: a few lines of Python that ARE B6's backstop (mads.h:136-145 + the tick) drive random event sequences.
"""
import random
import unittest

from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_hyundai_dual import HyundaiDualBase, HYUNDAI
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP as SP

ffi = libsafety_py.ffi
CAR_SP = 5438          # the car's carParamsSP.safetyParam (lane G56 routes cb/cc/cd): pedal longitudinal, LDA button, ...
TQ = 3                 # one rate step: accepted from rest whenever lateral is allowed
CANCEL, NONE = 4, 0
PAUSE_RELEASE = 3
REASON_BRAKE = 1
REASON_LAG, REASON_HB = 2, 32
EDGES = ("button", "acc_main", "controls")
FRAMES = ("wheels", "tcs13", "ems16")      # RX checks of the pedal-mode car that carry a checksum (not ignored)


class MadsE6tBase(HyundaiDualBase):
  TIMER_STEP = 0

  def setUp(self):
    super().setUp()
    self.t = 1_000_000
    pedal = SP.HAS_LDA_BUTTON | SP.NON_SCC | SP.GAS_INTERCEPTOR | SP.GAS_INTERCEPTOR_REMAPPED
    self.assertEqual(pedal, CAR_SP & pedal)

  # ---- both copies -----------------------------------------------------------------------------------------------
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

  def pending(self):
    return int(self._both(lambda s: s.m_mads_state.current_disengage.pending_reasons))

  def invalid_flag(self):
    return bool(self._both(lambda s: s.safety_rx_checks_invalid))

  # ---- events (time advances; every hook is dual-checked) --------------------------------------------------------
  def step(self, dt=10_000):
    self.t += dt
    return self.t

  def start(self, t0=None):
    if t0 is not None:
      self.t = t0
    self.arm(CAR_SP, t=self.step())
    self.safety.set_mads_params(True, False, False)     # 0xdf in the non-car mode, before the car mode
    self.hb(False)                                      # the host's heartbeat says: MADS not engaged
    self.rx(self.step(), self.ems16())                  # pedal mode: every EMS16 says ACC main on -> lateral is granted

  def hb(self, engaged_mads):
    self.safety.safety_heartbeat_mads(engaged_mads)

  def bad_frame(self, which, kind="checksum"):
    """a frame of one RX check that is INVALID: a flipped data bit (checksum mismatch), or 5 wrong counters in a row"""
    make = getattr(self, which)
    if kind == "checksum":
      msg = make(0) if which == "wheels" else make()
      msg[0].data[0] ^= 0x01
      self.rx(self.step(1_000), msg)
    else:
      addr = {"wheels": 0x386, "tcs13": 0x394, "ems16": 0x260}[which]
      for _ in range(5):
        self.packer.counters[addr] = (self.packer.counters.get(addr, 0) + 2) % 16
        self.rx(self.step(1_000), make(0) if which == "wheels" else make())

  def check(self, invalid=None, kind="checksum", stale=None):
    """the panda's 1 Hz block (main.c): heartbeat checks, then safety_tick. Every RX check is fresh and valid, except:
    invalid = the name of a frame whose last copy was bad (an invalid check, NOT lagging); stale = index of a check whose last
    frame is 1.000001 s old (a LAGGING check)"""
    t = self.step()
    self.safety.set_timer(t)
    self.safety.set_rx_checks_received(-1 if stale is None else stale, 0 if stale is None else 1_000_001)
    if invalid is not None:
      self.bad_frame(invalid, kind)
      t = self.t                                        # the block runs after the bad frame (the clock never runs back)
    self._at(t, self.safety.safety_heartbeat_check, reads=0)
    self.tick(t)

  def lkas(self):
    return bool(self.tx(self.step(1_000), self.lkas11(TQ)))

  def button(self, pressed):
    self.rx(self.step(), self.packer.make_can_msg_safety("BCM_PO_11", 0, {"LDA_BTN": int(pressed)}))

  def mads_inputs(self, acc_main=True, controls=False):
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


class TestMadsE6tB6(MadsE6tBase):

  # ---- the invalid check itself -----------------------------------------------------------------------------------
  def test_invalid_check_keeps_mads_lateral(self):
    # B6: the tick clears controls_allowed on an invalid check, not MADS lateral. Upstream also dropped lateral here
    for which in FRAMES:
      for kind in ("checksum", "counter"):
        with self.subTest(frame=which, kind=kind):
          self.start()
          self.expect(True, 0, "ACC main (first EMS16) engaged lateral")
          self.check(invalid=which, kind=kind)
          self.assertTrue(self.invalid_flag(), "the tick saw an invalid check")
          self.expect(True, 1, "lateral and its count survive the invalid check")
          self.assertEqual(0, self.reason(), "no disengage reason: lateral was not dropped")

  def test_invalid_check_still_clears_controls_allowed(self):
    # the generic permission is dropped on any invalid check, in B6 and in the port (this is not what 0069 changes)
    self.start()
    self.safety.set_controls_allowed(True)
    self.check(invalid="wheels")
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.lat())

  def test_lagging_check_still_drops_lateral(self):
    # B6 drops MADS lateral for LAG (non-regression: must hold on the upstream tick and on 0069)
    self.start()
    n = self.safety.get_rx_checks_len()
    self.assertGreater(n, 0)
    for stale in range(n):
      with self.subTest(stale=stale):
        self.start()
        self.assertTrue(self.lat())
        self.check(stale=stale)
        self.assertFalse(self.lat(), "a lagging check drops MADS lateral")
        self.assertEqual(REASON_LAG, self.reason())
        self.assertFalse(self.lkas())

  def test_never_seen_check_within_a_second_of_timer_zero(self):
    # a check never seen has last_timestamp 0: elapsed = the timer. Within 1 s of the timer's zero it is invalid but NOT
    # lagging, so B6 keeps lateral (upstream dropped it); after 1 s it is lagging in both and lateral is dropped (LAG)
    self.start(t0=100_000)
    self.assertTrue(self.lat())
    t = 400_000
    self._at(t, self.safety.safety_heartbeat_check, reads=0)
    self.tick(t)
    self.assertTrue(self.invalid_flag())
    self.expect(True, 1, "never-seen checks, timer < 1 s: B6 keeps lateral")
    self.assertEqual(0, self.reason())
    t = 1_600_000
    self._at(t, self.safety.safety_heartbeat_check, reads=0)
    self.tick(t)
    self.assertFalse(self.lat(), "after 1 s a never-seen check is lagging in B6 too")
    self.assertEqual(REASON_LAG, self.reason())

  # ---- R1: the invalid check never shortens or restarts the backstop ----------------------------------------------
  def test_r1_edge_after_invalid_check_does_not_extend(self):
    # R1 (lane S2B-6 report section 8): invalid check at check 1, press after check 2. B6: count 1, 2, then 3 at check 3
    # drops lateral. The upstream tick dropped lateral at check 1, the count restarted at check 2 and the press re-granted:
    # lateral until check 5
    for kind in EDGES:
      with self.subTest(edge=kind):
        self.start()
        self.check(invalid="wheels")
        self.expect(True, 1, "check 1 (invalid RX)")
        self.check()
        self.expect(True, 2, "check 2: count kept")
        self.edge(kind)
        self.expect(True, 2, "the edge changes nothing while lateral is on")
        self.check()
        self.expect(False, 3, "check 3: B6's cutoff")
        self.assertEqual(REASON_HB, self.reason())
        self.check()
        self.expect(False, 0, "lateral off at the next check: the count resets")

  def test_invalid_check_at_every_position_and_edge_after_every_check(self):
    # invalid check at check p (1..3), one edge after check q (0..4) of every source: lateral and count follow B6 exactly
    # (B6 model: the third mismatching check drops, an edge re-grants only while lateral is off)
    for p in (1, 2, 3):
      for q in range(5):
        for kind in EDGES:
          with self.subTest(invalid_at=p, edge_after=q, edge=kind):
            self.start()
            lat, count = True, 0
            for k in range(1, 7):
              self.check(invalid="wheels" if k == p else None)
              if lat:
                count += 1
                if count >= 3:
                  lat = False
              else:
                count = 0
              self.expect(lat, count, f"check {k}")
              if k == q:
                self.edge(kind)
                lat = True
                self.expect(lat, count, f"edge after check {k}")

  def test_repeated_invalid_checks_drop_at_the_third(self):
    # three invalid checks in a row: the third mismatching check drops lateral (reason HB, not LAG)
    self.start()
    for k in (1, 2):
      self.check(invalid="wheels")
      self.expect(True, k, f"check {k}")
    self.check(invalid="wheels")
    self.expect(False, 3)
    self.assertEqual(REASON_HB, self.reason())

  def test_repeated_triggers_with_the_reset_then_regrant_pattern(self):
    # a trigger, the check after it, a press, repeated: every cycle the third mismatching check since the last re-grant
    # drops lateral; the press after a drop starts a fresh three
    self.start()
    for cycle in range(3):
      self.check(invalid="wheels")
      self.expect(True, 1, f"cycle {cycle}: trigger check")
      self.check()
      self.expect(True, 2, f"cycle {cycle}: next check")
      self.check()
      self.expect(False, 3, f"cycle {cycle}: B6 drops at the third")
      self.check()
      self.expect(False, 0, f"cycle {cycle}: reset by the check that sees lateral off")
      self.edge("button")
      self.expect(True, 0, f"cycle {cycle}: the press starts a fresh count")

  def test_pedal_pause_grant_after_invalid_check(self):
    # the fork's pedal pause/resume grant (an op_controls_allowed rising edge) is a lateral request edge too
    self.start()
    self.check(invalid="ems16")
    self.check()
    self.pause_resume()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(False)          # lateral only from here, the LKAS probe reads MADS lateral alone
    self.expect(True, 2, "the grant edge keeps the count")
    self.check()
    self.expect(False, 3, "B6's third check")

  def test_lagging_check_during_brake_pause_records_lag_and_blocks_release(self):
    # review R5, required change 2 (survivor T14): with lateral already off for a brake pause, a LAGGING check at the
    # 1 Hz tick must still record LAG, so the brake RELEASE (which re-grants only when pending == BRAKE) does not
    # re-grant. The guard "lag drop only while lateral is on" passes every other test in this file and re-grants here.
    self.start()
    self.safety.set_mads_params(True, False, True)     # the fork's pause_lateral_on_brake mode (the release can re-grant)
    self.assertFalse(self.lat())
    self.edge("button")                                # a request edge re-grants after the params re-init
    self.assertTrue(self.lat())
    self.rx(self.step(), self.tcs13(brake=True))       # the brake pause: lateral off, pending = BRAKE
    self.assertFalse(self.lat())
    self.assertEqual(REASON_BRAKE, self.reason())
    self.assertEqual(REASON_BRAKE, self.pending())
    self.check(stale=0)                                # a LAGGING check at the tick, lateral ALREADY off
    self.assertFalse(self.lat())
    # active_reason is only written while lateral is on, so it stays BRAKE here; the LAG call records pending LAG,
    # which is what the release gate reads
    self.assertEqual(REASON_BRAKE, self.reason())
    self.assertEqual(REASON_BRAKE | REASON_LAG, self.pending())
    self.assertFalse(self.lkas())
    self.rx(self.step(), self.tcs13(brake=False))      # the brake RELEASE: pending != BRAKE -> must not re-grant
    self.assertFalse(self.lat())
    self.assertFalse(self.lkas())

    # the same LAG call with lateral on is the active reason (review R5's assertEqual(REASON_LAG, self.reason()));
    # the invalid-but-not-lagging check before it is 0069's other half: it must not drop lateral (0068 does)
    self.edge("button")
    self.assertTrue(self.lat())
    self.check(invalid="wheels")
    self.assertTrue(self.lat())
    self.assertEqual(0, self.reason())
    self.check(stale=0)
    self.assertFalse(self.lat())
    self.assertEqual(REASON_LAG, self.reason())
    self.assertFalse(self.lkas())

  def test_live_host_keeps_sending_torque_while_heartbeat_says_not_engaged(self):
    # a LIVE host: an LKAS frame every 10 ms for the whole time, heartbeat stuck on 'not engaged'. Accepted frames per
    # one-second gap must follow B6: the gap before check 3 is the last one with lateral, however the invalid check and the
    # press are placed
    for press_after in (None, 2):
      with self.subTest(press_after=press_after):
        self.start()
        gaps = []
        for k in range(1, 7):
          acc = 0
          for _ in range(98):
            acc += int(self.lkas())
            self.step(9_000)
          gaps.append(acc)
          self.check(invalid="wheels" if k == 1 else None)
          if k == press_after:
            self.edge("button")
        # gaps before check 1, 2, 3 have lateral; the drop happens AT check 3; a press after check 2 changes nothing;
        # a press never re-grants before check 3
        self.assertEqual([98, 98, 98, 0, 0, 0], gaps)

  def test_agreeing_heartbeat_then_invalid_check_then_disagreement(self):
    # the host agrees (engaged) while an invalid check ticks; then it stops agreeing: the count starts from 0 at that check
    self.start()
    self.hb(True)
    self.check(invalid="wheels")
    self.expect(True, 0, "agreeing heartbeat: count 0, lateral kept")
    self.hb(False)
    for k in (1, 2):
      self.check()
      self.expect(True, k)
    self.check()
    self.expect(False, 3)


class TestMadsE6tB6Step7(TestMadsE6tB6):
  """the same at timer_step 7: one clock read per hook (a leftover direct read would show as a second read)"""
  TIMER_STEP = 7


class TestMadsE6tModel(MadsE6tBase):
  """B6's backstop as a few lines of Python (mads.h:136-145 and safety.h:339-348), against the engine under random event
  sequences: heartbeat checks (invalid check / lagging check / plain), request presses, heartbeat changes"""
  TIMER_STEP = 0

  class B6Model:
    def __init__(self):
      self.lat, self.count, self.hb = True, 0, False      # ACC main engaged lateral at the start

    def check(self, lagging):
      if self.lat and not self.hb:
        self.count += 1
        if self.count >= 3:
          self.lat = False
      else:
        self.count = 0
      if lagging:
        self.lat = False

    def press(self):
      if not self.lat:
        self.lat = True

  def run_sequence(self, rng, n=14):
    self.start()
    m = self.B6Model()
    log = []
    for i in range(n):
      op = rng.choice(("check", "check", "invalid", "invalid", "lagging", "press", "press", "hb_on", "hb_off", "pause"))
      log.append(op)
      if op in ("check", "invalid", "lagging"):
        self.check(invalid="wheels" if op == "invalid" else None, stale=rng.randrange(self.safety.get_rx_checks_len()) if op == "lagging" else None)
        m.check(op == "lagging")
      elif op == "press":
        self.edge("button")
        m.press()
      elif op == "pause":
        self.edge("controls")
        m.press()
      elif op == "hb_on":
        self.hb(True)
        m.hb = True
      else:
        self.hb(False)
        m.hb = False
      self.assertEqual(m.lat, self.lat(), f"lateral after {log}")
      self.assertEqual(m.count, self.count(), f"count after {log}")
      self.assertEqual(m.lat, self.lkas(), f"LKAS accepted exactly while lateral is allowed after {log}")

  def test_random_sequences_follow_b6(self):
    rng = random.Random(20261208)
    for trial in range(60):
      with self.subTest(trial=trial):
        self.run_sequence(rng)


if __name__ == "__main__":
  unittest.main()

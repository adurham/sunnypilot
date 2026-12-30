#!/usr/bin/env python3
"""An RX check that is INVALID at the 1 Hz tick (bad checksum / counter, or never seen) drops the MADS steering permission,
exactly like a lagging one: UPSTREAM semantics (safety.h tick_copy; fork patch 0094).

Until 0094, fork patch 0069 kept the rule of the car's old B6 engine for every brand: only LAG dropped MADS lateral, so with
bad checksums on wheel, TCS13 and EMS16 frames the panda kept accepting steering. This file pinned that rule; the scenarios are
the same, the expected values are upstream's now: lateral goes at the tick that sees the invalid check (reason LAG), the next
heartbeat check starts the count over, and only a new request (a driver action) brings lateral back.

This file stands alone (it does not import test_mads_backstop_b6.py). Every hook runs through HyundaiDualBase._at: after EVERY
call no redundancy fault and copy A == copy B byte for byte; the MADS values are read from BOTH copies. LKAS11 probes (torque
3, steer request) are accepted exactly while MADS lateral is allowed (controls_allowed stays off). Run at timer_step 0 and 7.
The last class is a model-based test: a few lines of Python that ARE upstream's rule drive random event sequences.
"""
import random
import unittest

from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_hyundai_dual import HyundaiDualBase, HYUNDAI
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP as SP

ffi = libsafety_py.ffi
CAR_SP = SP.LONG_MAIN_CRUISE_TOGGLEABLE | SP.HAS_LDA_BUTTON | SP.NON_SCC | SP.GAS_INTERCEPTOR | SP.GAS_INTERCEPTOR_REMAPPED | \
         SP.FCA11_LONG | SP.CN7_STEER_RAMP | SP.PEDAL_FAULT_GRACE  # the car's carParamsSP.safetyParam (lane G56 routes cb/cc/cd)
TQ = 3                 # one rate step: accepted from rest whenever lateral is allowed
CANCEL, NONE = 4, 0
PAUSE_RELEASE = 3
REASON_BRAKE = 1
REASON_LAG, REASON_HB = 2, 32
EDGES = ("button", "controls")
FRAMES = ("wheels", "tcs13", "ems16", "pedal")      # RX checks of the pedal-mode car that carry a checksum (not ignored)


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
    self.rx(self.step(), self.ems16())
    self.edge("button")                                 # the driver's MADS button grants lateral
    self.assertTrue(self.lat())
    self.assertEqual(0, self.count())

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
      addr = {"wheels": 0x386, "tcs13": 0x394, "ems16": 0x260}.get(which)
      for _ in range(5):
        if addr is None:
          self._pedal_cnt = (self._pedal_cnt + 1) & 0xF
        else:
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

  def mads_controls(self, controls):
    self.safety.tick_mads_state(False, self.safety.get_acc_main_on(), controls, False, False)
    self._check_dual("tick_mads_state")

  def edge(self, kind):
    """one lateral-request rising edge of the given source; the inputs end where they started"""
    if kind == "button":
      self.button(True)
      self.button(False)
    else:                                  # a controls grant (the op_controls_allowed rising edge MADS reads)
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


class TestMadsE6tB6(MadsE6tBase):

  # ---- the invalid check itself -----------------------------------------------------------------------------------
  def test_invalid_check_drops_mads_lateral(self):
    # one bad frame is enough, if it is the last one before the tick: lateral is off, whatever the heartbeat says
    for which in FRAMES:
      for kind in ("checksum", "counter"):
        for hb in (False, True):
          with self.subTest(frame=which, kind=kind, heartbeat=hb):
            self.start()
            self.hb(hb)
            self.expect(True, 0)
            self.check(invalid=which, kind=kind)
            self.assertTrue(self.invalid_flag(), "the tick saw an invalid check")
            self.expect(False, 0 if hb else 1)
            self.assertEqual(REASON_LAG, self.reason())

  def test_invalid_check_clears_controls_allowed_too(self):
    self.start()
    self.safety.set_controls_allowed(True)
    self.check(invalid="wheels")
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.lat())

  def test_five_seconds_of_bad_checksums_leave_no_steering(self):
    # the review's case (finding 8): bad checksums on wheel, TCS13 and EMS16 frames for 5 s, MADS engaged on both sides.
    # The panda stops accepting steering at the first tick and stays that way; good frames alone do not bring it back
    self.start()
    self.hb(True)
    self.expect(True, 0)
    for k in range(5):
      for _ in range(20):
        for which in ("wheels", "tcs13", "ems16"):
          self.bad_frame(which)
      self.check(invalid="wheels")
      self.expect(False, 0, f"tick {k + 1}")
    for _ in range(3):
      self.check()
      self.expect(False, 0, "good frames again, no new request")
    self.edge("button")
    self.expect(True, 0)

  def test_lagging_check_drops_lateral(self):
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
    # lagging: lateral is dropped all the same
    self.start(t0=100_000)
    self.assertTrue(self.lat())
    t = 400_000
    self._at(t, self.safety.safety_heartbeat_check, reads=0)
    self.tick(t)
    self.assertTrue(self.invalid_flag())
    self.assertFalse(any(self.safety.safety_a.state.rx_status[i].lagging for i in range(self.safety.get_rx_checks_len())))
    self.expect(False, 1)
    self.assertEqual(REASON_LAG, self.reason())

  # ---- requests after an invalid check ----------------------------------------------------------------------------
  def test_r1_edge_after_invalid_check_grants_a_fresh_count(self):
    # invalid check at check 1, press after check 2: off from check 1 on, the count restarted at check 2, the press re-grants
    # and the third check after it drops lateral again
    for kind in EDGES:
      with self.subTest(edge=kind):
        self.start()
        self.check(invalid="wheels")
        self.expect(False, 1, "check 1 (invalid RX)")
        self.check()
        self.expect(False, 0, "check 2: lateral is off, the count restarts")
        self.edge(kind)
        self.expect(True, 0)
        for k in (1, 2, 3):
          self.check()
          self.expect(k < 3, k)
        self.assertEqual(REASON_HB, self.reason())
        self.check()
        self.expect(False, 0)

  def test_invalid_check_at_every_position_and_edge_after_every_check(self):
    # invalid check at check p (1..3), one edge after check q (0..4) of every source, against the rule written out below
    for p in (1, 2, 3):
      for q in range(5):
        for kind in EDGES:
          with self.subTest(invalid_at=p, edge_after=q, edge=kind):
            self.start()
            lat, count = True, 0
            if q == 0:
              self.edge(kind)
            for k in range(1, 8):
              self.check(invalid="wheels" if k == p else None)
              count = count + 1 if lat else 0
              if count >= 3 or k == p:
                lat = False
              self.expect(lat, count, f"check {k}")
              if k == q:
                self.edge(kind)
                lat, count = True, 0
                self.expect(lat, count, f"edge after check {k}")

  def test_repeated_invalid_checks_keep_lateral_off(self):
    self.start()
    self.check(invalid="wheels")
    self.expect(False, 1)
    for k in (2, 3, 4):
      self.check(invalid="wheels")
      self.expect(False, 0, f"check {k}")
    self.assertEqual(REASON_LAG, self.reason())

  def test_repeated_triggers_need_a_press_each_time(self):
    self.start()
    for cycle in range(3):
      self.check(invalid="wheels")
      self.expect(False, 1, f"cycle {cycle}: trigger check")
      self.check()
      self.expect(False, 0, f"cycle {cycle}: next check")
      self.edge("button")
      self.expect(True, 0, f"cycle {cycle}: the press grants again")

  def test_pedal_pause_grant_after_invalid_check(self):
    # the fork's pedal pause/resume grant (an op_controls_allowed rising edge) is a lateral request edge too
    self.start()
    self.check(invalid="ems16")
    self.check()
    self.expect(False, 0)
    self.pause_resume()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(False)          # lateral only from here, the LKAS probe reads MADS lateral alone
    self.expect(True, 0)
    for k in (1, 2, 3):
      self.check()
      self.expect(k < 3, k)

  def test_bad_check_during_brake_pause_blocks_the_release(self):
    # review R5, required change 2 (survivor T14): with lateral already off for a brake pause, a bad check at the 1 Hz tick
    # must still record LAG, so the brake RELEASE (which re-grants only when pending == BRAKE) does not re-grant
    for bad in ({"stale": 0}, {"invalid": "wheels"}):
      with self.subTest(**bad):
        self.start()
        self.safety.set_mads_params(True, False, True)     # the fork's pause_lateral_on_brake mode (the release can re-grant)
        self.assertFalse(self.lat())
        self.edge("button")                                # a request edge re-grants after the params re-init
        self.assertTrue(self.lat())
        self.rx(self.step(), self.tcs13(brake=True))       # the brake pause: lateral off, pending = BRAKE
        self.assertFalse(self.lat())
        self.assertEqual(REASON_BRAKE, self.reason())
        self.assertEqual(REASON_BRAKE, self.pending())
        self.check(**bad)                                  # lateral ALREADY off
        self.assertFalse(self.lat())
        # active_reason is only written while lateral is on, so it stays BRAKE here; the LAG call records pending LAG,
        # which is what the release gate reads
        self.assertEqual(REASON_BRAKE, self.reason())
        self.assertEqual(REASON_BRAKE | REASON_LAG, self.pending())
        self.assertFalse(self.lkas())
        self.rx(self.step(), self.tcs13(brake=False))      # the brake RELEASE: pending != BRAKE -> must not re-grant
        self.assertFalse(self.lat())
        self.assertFalse(self.lkas())
        # the same call with lateral on is the active reason
        self.edge("button")
        self.assertTrue(self.lat())
        self.check(**bad)
        self.assertFalse(self.lat())
        self.assertEqual(REASON_LAG, self.reason())
        self.assertFalse(self.lkas())

  def test_live_host_keeps_sending_torque_while_heartbeat_says_not_engaged(self):
    # a LIVE host: an LKAS frame every 10 ms for the whole time, heartbeat stuck on 'not engaged'. Accepted frames per
    # one-second gap: the invalid check at check 1 ends them; a press after check 2 buys three more gaps
    for press_after, want in ((None, [98, 0, 0, 0, 0, 0]), (2, [98, 0, 98, 98, 98, 0])):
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
        self.assertEqual(want, gaps)


class TestMadsE6tB6Step7(TestMadsE6tB6):
  """the same at timer_step 7: one clock read per hook (a leftover direct read would show as a second read)"""
  TIMER_STEP = 7


class TestMadsE6tModel(MadsE6tBase):
  """upstream's rule as a few lines of Python (mads.h, safety.h tick_copy), against the engine under random event sequences:
  heartbeat checks (invalid check / lagging check / plain), request presses, heartbeat changes, mode re-inits"""
  TIMER_STEP = 0

  class UpstreamModel:
    def __init__(self):
      self.lat, self.count, self.hb = True, 0, False      # the MADS button engaged lateral at the start

    def check(self, bad):
      if self.lat and not self.hb:
        self.count += 1
        if self.count >= 3:
          self.lat = False
      else:
        self.count = 0
      if bad:
        self.lat = False

    def press(self):
      self.lat, self.count = True, 0

    def reinit(self):
      self.lat, self.count = False, 0

  def run_sequence(self, rng, n=14):
    self.start()
    m = self.UpstreamModel()
    log = []
    for _ in range(n):
      op = rng.choice(("check", "check", "check", "invalid", "lagging", "press", "press", "hb_on", "hb_off", "pause", "reinit"))
      log.append(op)
      if op in ("check", "invalid", "lagging"):
        self.check(invalid=rng.choice(FRAMES) if op == "invalid" else None,
                   stale=rng.randrange(self.safety.get_rx_checks_len()) if op == "lagging" else None)
        m.check(op != "check")
      elif op == "press":
        self.edge("button")
        m.press()
      elif op == "pause":
        self.edge("controls")
        m.press()
      elif op == "reinit":
        self.assertEqual(0, self._at(self.step(), self.safety.set_safety_hooks, HYUNDAI, 0))
        m.reinit()
      else:
        m.hb = op == "hb_on"
        self.hb(m.hb)
      self.assertEqual(m.lat, self.lat(), f"lateral after {log}")
      self.assertEqual(m.count, self.count(), f"count after {log}")
      self.assertEqual(m.lat, self.lkas(), f"LKAS accepted exactly while lateral is allowed after {log}")

  def test_random_sequences_follow_upstream(self):
    rng = random.Random(20261229)
    for trial in range(120):
      with self.subTest(trial=trial):
        self.run_sequence(rng)


if __name__ == "__main__":
  unittest.main()

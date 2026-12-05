"""
Lane G1 (2026-12-04, route 000001c9 mark #3): no automatic launch from a held stop while a turn blinker is on.

c9 seg 9: held stop from 9:35.08 (FCA11 level 40, no lead). 9:36.91 LEFT blinker on -> turn desire -> the e2e model planned
"go"; its go run was sustained, so the shipped 10-frame debounce released the stop at 9:38.22 and the car launched until the
owner braked at 9:39.56. The fix (fork/standstill_launch.py "Blinker hold") keeps such a stop held until gas / resume /
blinker off. The "Turning Left" alert had also displaced the "stop complete - hold brake pedal" banner (equal LOW priority,
later start wins): the turn alerts are LOWER now and the hold banner says "Blinker on: press gas to go".

FAIL-BEFORE: on B4 (50e1626246) the planner test publishes the go on the 10th frame, the alert test shows "Turning Left",
and the class tests error (B4's update() has no blinker input).
"""
import os
import random
import tempfile
import unittest
from unittest import mock

from openpilot.sunnypilot.fork.standstill_launch import (StandstillLaunchDebounce, LAUNCH_CONFIRM_FRAMES, ROLLIN_V_MPS,
                                                          read_blinker_hold)


def mk(on=True):
  return StandstillLaunchDebounce(kill_file=None, blinker_hold=on, blinker_kill_file=None)


def held(d, frames=20):
  for _ in range(frames):
    assert d.update(True, -0.4, True, True, 0.0, 0.0) == (True, -0.4)


def go(d, n, a=0.3, blinker=True, driver_go=False, standstill=True, v=0.0, travel=30.0):
  return [d.update(False, a, standstill, True, v, travel, blinker=blinker, driver_go=driver_go) for _ in range(n)]


class TestBlinkerHoldClass(unittest.TestCase):
  def test_c9_mark3_sustained_go_with_blinker_is_never_released(self):
    # c9: model go 9:37.76 -> owner brake 9:39.56 = 36 plan frames, every one a go; B4 released on the 10th
    d = mk()
    held(d)
    outs = go(d, 36)
    self.assertTrue(all(s for s, _ in outs))
    self.assertTrue(all(a <= 0. for _, a in outs))
    self.assertTrue(d.blinker_holding)
    self.assertEqual(d.go_frames, 36)

  def test_same_sequence_without_blinker_keeps_the_shipped_ten_frame_release(self):
    d = mk()
    held(d)
    outs = go(d, 12, blinker=False)
    self.assertEqual([s for s, _ in outs], [True] * (LAUNCH_CONFIRM_FRAMES - 1) + [False] * 3)

  def test_blinker_off_releases_on_that_frame_once_the_go_was_sustained(self):
    d = mk()
    held(d)
    go(d, 25)
    s, a = d.update(False, 0.3, True, True, 0.0, 30.0, blinker=False)
    self.assertEqual((s, a), (False, 0.3))

  def test_blinker_off_before_the_go_is_sustained_keeps_the_ten_frame_rule(self):
    d = mk()
    held(d)
    go(d, 4)
    outs = go(d, 8, blinker=False)
    self.assertEqual([s for s, _ in outs], [True] * (LAUNCH_CONFIRM_FRAMES - 5) + [False] * 3)

  def test_gas_press_releases_on_that_frame(self):
    d = mk()
    held(d)
    go(d, 15)
    self.assertEqual(d.update(False, 0.3, True, True, 0.0, 30.0, blinker=True, driver_go=True), (False, 0.3))

  def test_gas_press_reset_path_passes_through(self):
    # on the car a gas press also turns long control off -> planner reset -> active False: pass-through
    d = mk()
    held(d)
    go(d, 15)
    self.assertEqual(d.update(False, 0.3, True, False, 0.0, 30.0, blinker=True), (False, 0.3))
    self.assertFalse(d.held)

  def test_one_frame_resume_press_is_consent_for_the_rest_of_this_hold(self):
    d = mk()
    held(d)
    go(d, 3)
    d.update(True, -0.1, True, True, 0.0, 0.0, blinker=True, driver_go=True)   # RES pressed while the plan says stop
    outs = go(d, 12)                                                            # consent: the plain ten-frame rule
    self.assertEqual([s for s, _ in outs], [True] * (LAUNCH_CONFIRM_FRAMES - 1) + [False] * 3)

  def test_consent_does_not_carry_into_the_next_hold(self):
    d = mk()
    held(d)
    go(d, 12, driver_go=True)          # released by consent, car leaves
    go(d, 5, standstill=False, v=2.0)
    held(d)                            # next stop
    outs = go(d, 30)
    self.assertTrue(all(s for s, _ in outs))

  def test_lead_departure_with_blinker_does_not_release(self):
    # the lead pulls away: MPC/e2e ask +0.8, no stop candidate - still held while the blinker is on (a gas tap is the price)
    d = mk()
    held(d)
    outs = go(d, 60, a=0.8, travel=40.0)
    self.assertTrue(all(s and a <= 0. for s, a in outs))

  def test_param_off_is_the_class_without_the_hold(self):
    d = mk(on=False)
    held(d)
    outs = go(d, 12)
    self.assertEqual([s for s, _ in outs], [True] * (LAUNCH_CONFIRM_FRAMES - 1) + [False] * 3)

  def test_creep_under_the_hold_stays_held_and_a_moving_car_is_released(self):
    d = mk()
    held(d)
    go(d, 12)
    self.assertTrue(go(d, 5, standstill=False, v=0.08)[-1][0])            # creep with standstill off: still held
    self.assertFalse(go(d, 1, standstill=False, v=ROLLIN_V_MPS + 0.05)[0][0])  # > 0.30 m/s: not a hold any more

  def test_a_stop_frame_during_the_creep_keeps_the_blinker_hold(self):
    d = mk()
    held(d)
    go(d, 12)
    go(d, 2, standstill=False, v=0.08)
    self.assertEqual(d.update(True, -0.2, False, True, 0.08, 0.0, blinker=True), (True, -0.2))
    self.assertTrue(all(s for s, _ in go(d, 10, standstill=False, v=0.08)))

  def test_blinker_does_not_arm_in_the_roll_in(self):
    # before carState.standstill the roll-in rule decides, with or without a blinker
    seq = [(True, -0.5, False, 0.2)] * 5 + [(False, 0.3, False, 0.15)] * 20
    a, b = mk(), mk()
    oa = [a.update(s, x, st, True, v, 30.0, blinker=True) for s, x, st, v in seq]
    ob = [b.update(s, x, st, True, v, 30.0, blinker=False) for s, x, st, v in seq]
    self.assertEqual(oa, ob)

  def test_without_a_blinker_the_param_never_matters_fuzz(self):
    rng = random.Random(1204)
    for _ in range(200):
      on, off = mk(True), mk(False)
      for _ in range(300):
        ss = rng.random() < 0.6
        st = rng.random() < 0.7
        act = rng.random() < 0.97
        v = rng.choice([0., 0.05, 0.2, 0.29, 0.31, 1.0, None])
        tr = rng.choice([0., 5., 25., None])
        x = rng.uniform(-1., 1.)
        dg = rng.random() < 0.05
        self.assertEqual(on.update(ss, x, st, act, v, tr, blinker=False, driver_go=dg),
                         off.update(ss, x, st, act, v, tr, blinker=rng.random() < 0.5, driver_go=dg))

  def test_read_blinker_hold_default_is_on(self):
    class P:
      def __init__(self, v=None, exc=False):
        self.v, self.exc = v, exc

      def get(self, k):
        if self.exc:
          raise RuntimeError("UnknownKeyName")
        return self.v
    self.assertTrue(read_blinker_hold(P(None), None))
    self.assertTrue(read_blinker_hold(P(exc=True), None))
    self.assertTrue(read_blinker_hold(P(True), None))
    self.assertTrue(read_blinker_hold(P(b"1"), None))
    self.assertFalse(read_blinker_hold(P(False), None))
    self.assertFalse(read_blinker_hold(P(b"0"), None))
    with tempfile.TemporaryDirectory() as td:
      kf = os.path.join(td, "blinker_hold_off")
      open(kf, "w").close()
      self.assertFalse(read_blinker_hold(P(True), kf))


class TestBlinkerHoldPlanner(unittest.TestCase):
  """The REAL LongitudinalPlanner.update (needs the compiled acados solver, like test_standstill_leadloss)."""

  def _run(self, frames_go, blinker=True, gas_at=None, blinker_off_at=None):
    from openpilot.sunnypilot.fork.tests import test_standstill_leadloss as LL
    p = LL.make_planner()
    p.standstill_launch._blinker_fixed = True if hasattr(p.standstill_launch, '_blinker_fixed') else None
    outs = []
    with LL.mpc_as_logged():
      LL.held_stop(p)
      for i in range(frames_go):
        sm = LL.planner_sm(0., 0.15, should_stop=False, standstill=True)
        sm['carState'].leftBlinker = bool(blinker) and not (blinker_off_at is not None and i >= blinker_off_at)
        sm['carState'].gasPressed = gas_at is not None and i >= gas_at
        p.update(sm)
        outs.append((bool(p.output_should_stop), float(p.output_a_target)))
    return outs

  def test_c9_mark3_left_blinker_held_stop_is_not_released_by_the_planner(self):
    outs = self._run(36)
    self.assertEqual([s for s, _ in outs], [True] * len(outs))
    self.assertTrue(all(a <= 0. for _, a in outs))

  def test_no_blinker_still_releases_on_the_tenth_frame(self):
    outs = self._run(12, blinker=False)
    self.assertEqual([s for s, _ in outs], [True] * (LAUNCH_CONFIRM_FRAMES - 1) + [False] * 3)

  def test_gas_and_blinker_off_release(self):
    self.assertEqual([s for s, _ in self._run(14, gas_at=12)][11:], [True, False, False])
    self.assertEqual([s for s, _ in self._run(14, blinker_off_at=12)][11:], [True, False, False])


class TestHoldBannerWins(unittest.TestCase):
  def _current(self, blinker_on_frame=100, frame=150, banner_on=True):
    from opendbc.car.structs import car
    from openpilot.cereal import custom
    from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
    from openpilot.selfdrive.selfdrived.events import ET
    from openpilot.sunnypilot.selfdrive.selfdrived import events as ev
    am = AlertManager()
    with mock.patch.object(ev, 'blinker_hold_banner_enabled', lambda: banner_on, create=True):
      for f in range(frame + 1):
        CS = car.CarState.new_message()
        CS.standstill = True
        CS.leftBlinker = f >= blinker_on_frame
        e = ev.EventsSP()
        e.add(custom.OnroadEventSP.EventName.fca11StopComplete)
        if f >= blinker_on_frame:
          e.add(custom.OnroadEventSP.EventName.laneTurnLeft)
        am.add_many(f, e.create_alerts([ET.WARNING], [None, CS, None, False, 0, None]))
        am.process_alerts(f, set())
    return am.current_alert.alert_text_1

  def test_turn_alert_does_not_displace_the_hold_banner(self):
    self.assertNotEqual(self._current(), "Turning Left")

  def test_hold_banner_says_how_to_go_with_the_blinker_on(self):
    self.assertEqual(self._current(), "Blinker on: press gas to go")

  def test_hold_banner_text_is_unchanged_without_blinker_or_with_the_param_off(self):
    self.assertEqual(self._current(blinker_on_frame=10 ** 6), "stop complete - hold brake pedal")
    self.assertEqual(self._current(banner_on=False), "stop complete - hold brake pedal")


if __name__ == "__main__":
  unittest.main()

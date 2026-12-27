"""
Lane fault2 (route 000001f3, 2026-12-26): a stop made with no car ahead is given up only when the model's own ask says go
(fork/nolead_stop_hold.py). The class alone; the planner wiring is in test_nolead_stop_hold_planner.py.

The sequences are LOGGED plan frames (20 Hz): what the shipped chain published (shouldStop, aTarget), whether any candidate asked
for a stop, vEgo, carState.standstill, the model's own ask (modelV2.action.desiredAcceleration), its planned travel over 10 s
(modelV2.position.x[-1]), gasPressed, brakePressed. No lead on any of them.
"""
import inspect
import os
import random
import tempfile
import unittest
from unittest import mock

from openpilot.sunnypilot.fork import nolead_stop_hold as nh
from openpilot.sunnypilot.fork.nolead_stop_hold import NoLeadStopHold

# 1f3 22:37:55: published, given up and published again until the driver's gas (last frame)
EVENT_A = [
  (0, -0.093, 0, 0.44, 0, -0.234, 53.1, 0, 0), (0, -0.090, 0, 0.41, 0, -0.232, 53.1, 0, 0),
  (0, -0.085, 0, 0.37, 0, -0.227, 52.8, 0, 0), (0, -0.072, 0, 0.34, 0, -0.215, 52.7, 0, 0),
  (0, -0.061, 0, 0.31, 0, -0.204, 51.3, 0, 0), (0, -0.052, 0, 0.28, 0, -0.195, 50.4, 0, 0),
  (1, -0.036, 1, 0.25, 0, -0.180, 50.1, 0, 0), (1, -0.016, 1, 0.22, 0, -0.160, 48.3, 0, 0),
  (1, 0.003, 1, 0.20, 0, -0.141, 46.8, 0, 0), (1, 0.024, 1, 0.18, 0, -0.121, 45.6, 0, 0),
  (1, 0.053, 1, 0.15, 0, -0.092, 47.0, 0, 0), (1, 0.000, 0, 0.13, 0, -0.056, 46.2, 0, 0),
  (0, 0.124, 0, 0.11, 0, -0.021, 41.5, 0, 0), (0, 0.149, 0, 0.10, 0, 0.003, 50.0, 0, 0),
  (0, 0.171, 0, 0.09, 0, 0.022, 52.6, 0, 0), (0, 0.187, 0, 0.07, 1, 0.037, 51.0, 0, 0),
  (0, 0.203, 0, 0.07, 1, 0.051, 48.0, 0, 0), (0, 0.221, 0, 0.06, 1, 0.068, 43.6, 0, 0),
  (0, 0.236, 0, 0.05, 1, 0.081, 38.5, 0, 0), (0, 0.248, 0, 0.05, 1, 0.092, 38.7, 0, 0),
  (0, 0.254, 0, 0.05, 1, 0.098, 49.1, 0, 0), (0, 0.257, 0, 0.05, 1, 0.100, 50.3, 0, 0),
  (0, 0.262, 0, 0.04, 1, 0.104, 45.3, 0, 0), (0, 0.264, 0, 0.04, 1, 0.106, 39.4, 0, 0),
  (0, 0.267, 0, 0.04, 1, 0.109, 38.7, 0, 0), (0, 0.266, 0, 0.03, 1, 0.107, 39.7, 0, 0),
  (0, 0.266, 0, 0.03, 1, 0.108, 49.5, 0, 0), (0, 0.266, 0, 0.03, 1, 0.107, 52.4, 0, 0),
  (1, 0.263, 1, 0.03, 1, 0.105, 54.5, 0, 0), (1, 0.261, 1, 0.03, 1, 0.103, 59.2, 0, 0),
  (1, 0.000, 0, 0.04, 1, 0.103, 60.1, 0, 0), (1, 0.261, 1, 0.04, 1, 0.103, 56.1, 0, 0),
  (1, 0.259, 1, 0.03, 1, 0.101, 56.8, 0, 0), (1, 0.249, 1, 0.03, 1, 0.091, 57.9, 0, 0),
  (1, 0.235, 1, 0.03, 1, 0.078, 59.0, 0, 0), (1, 0.220, 1, 0.04, 1, 0.065, 62.5, 0, 0),
  (1, 0.201, 1, 0.06, 1, 0.048, 60.7, 0, 0), (1, 0.180, 1, 0.08, 1, 0.029, 57.8, 0, 0),
  (1, 0.164, 1, 0.11, 0, 0.014, 55.2, 0, 0), (1, 0.145, 1, 0.13, 0, -0.004, 54.3, 0, 0),
  (1, 0.124, 1, 0.16, 0, -0.025, 52.3, 0, 0), (1, 0.107, 1, 0.18, 0, -0.042, 52.4, 0, 0),
  (1, 0.088, 1, 0.21, 0, -0.061, 54.7, 0, 0), (1, 0.072, 1, 0.23, 0, -0.077, 55.7, 0, 0),
  (1, 0.052, 1, 0.25, 0, -0.097, 56.0, 0, 0), (1, 0.035, 1, 0.27, 0, -0.114, 54.8, 0, 0),
  (1, 0.022, 1, 0.28, 0, -0.127, 54.5, 0, 0), (1, 0.010, 1, 0.30, 0, -0.139, 52.5, 0, 0),
  (0, 0.003, 0, 0.31, 0, -0.146, 53.8, 0, 0), (0, -0.004, 0, 0.32, 0, -0.154, 50.5, 0, 0),
  (0, -0.015, 0, 0.33, 0, -0.164, 50.2, 0, 0), (0, -0.023, 0, 0.32, 0, -0.173, 48.0, 0, 0),
  (0, -0.030, 0, 0.32, 0, -0.180, 46.3, 0, 0), (0, -0.039, 0, 0.30, 0, -0.188, 45.2, 0, 0),
  (0, -0.040, 0, 0.29, 0, -0.189, 45.4, 0, 0), (1, -0.036, 1, 0.27, 0, -0.185, 45.1, 0, 0),
  (1, -0.032, 1, 0.26, 0, -0.181, 46.9, 0, 0), (1, -0.025, 1, 0.24, 0, -0.175, 43.2, 0, 0),
  (1, -0.021, 1, 0.23, 0, -0.170, 40.1, 0, 0), (1, -0.014, 1, 0.22, 0, -0.163, 39.8, 0, 0),
  (1, -0.008, 1, 0.21, 0, -0.157, 40.2, 0, 0), (1, 0.002, 1, 0.19, 0, -0.147, 39.7, 0, 0),
  (1, 0.020, 1, 0.17, 0, -0.130, 39.4, 0, 0), (1, 0.050, 1, 0.15, 0, -0.100, 36.4, 0, 0),
  (1, 0.079, 1, 0.13, 0, -0.070, 36.4, 0, 0), (1, 0.000, 0, 0.11, 0, -0.036, 36.0, 0, 0),
  (1, 0.134, 1, 0.09, 0, -0.016, 46.3, 0, 0), (1, 0.150, 1, 0.08, 1, 0.000, 46.2, 0, 0),
  (1, 0.000, 0, 0.07, 1, 0.018, 41.8, 0, 0), (1, 0.000, 0, 0.06, 1, 0.035, 30.7, 0, 0),
  (1, 0.000, 0, 0.06, 1, 0.045, 36.6, 0, 0), (1, 0.000, 0, 0.05, 1, 0.056, 34.4, 0, 0),
  (1, 0.000, 0, 0.05, 1, 0.066, 39.3, 0, 0), (1, 0.000, 0, 0.05, 1, 0.073, 35.1, 0, 0),
  (1, 0.000, 0, 0.04, 1, 0.081, 32.4, 0, 0), (1, 0.000, 0, 0.04, 1, 0.085, 34.1, 0, 0),
  (1, 0.000, 0, 0.04, 1, 0.090, 33.8, 0, 0), (0, 0.253, 0, 0.03, 1, 0.094, 33.4, 0, 0),
  (0, 0.256, 0, 0.03, 1, 0.096, 32.7, 0, 0), (0, 0.257, 0, 0.03, 1, 0.097, 30.8, 0, 0),
  (0, 0.258, 0, 0.03, 1, 0.098, 32.2, 0, 0), (0, 0.259, 0, 0.03, 1, 0.099, 30.8, 0, 0),
  (0, 0.261, 0, 0.03, 1, 0.101, 33.7, 0, 0), (0, 0.261, 0, 0.02, 1, 0.101, 28.8, 0, 0),
  (1, 0.261, 1, 0.02, 1, 0.101, 30.5, 0, 0), (1, 0.000, 0, 0.02, 1, 0.101, 31.4, 0, 0),
  (1, 0.000, 0, 0.02, 1, 0.101, 32.6, 0, 0), (1, 0.000, 0, 0.02, 1, 0.106, 57.5, 0, 0),
  (1, 0.265, 1, 0.02, 1, 0.104, 64.9, 0, 0), (1, 0.248, 1, 0.02, 1, 0.089, 65.8, 0, 0),
  (1, 0.231, 1, 0.02, 1, 0.074, 68.4, 0, 0), (1, 0.211, 1, 0.02, 1, 0.056, 68.1, 0, 0),
  (1, 0.201, 1, 0.03, 1, 0.047, 67.2, 0, 0), (1, 0.195, 1, 0.08, 0, 0.041, 65.9, 0, 0),
  (1, 0.191, 1, 0.16, 0, 0.037, 66.7, 0, 0), (1, 0.179, 1, 0.27, 0, 0.026, 65.7, 0, 0),
  (1, 0.182, 1, 0.35, 0, 0.029, 67.6, 0, 0), (0, 0.177, 0, 0.40, 0, 0.025, 65.4, 0, 0),
  (0, 0.166, 0, 0.43, 0, 0.015, 63.8, 0, 0), (0, 0.156, 0, 0.45, 0, 0.006, 62.6, 0, 0),
  (0, 0.152, 0, 0.45, 0, 0.002, 62.1, 0, 0), (0, 0.139, 0, 0.45, 0, -0.011, 59.7, 0, 0),
  (0, 0.121, 0, 0.44, 0, -0.029, 56.1, 0, 0), (0, 0.095, 0, 0.43, 0, -0.055, 55.5, 0, 0),
  (0, 0.082, 0, 0.43, 0, -0.068, 54.9, 0, 0), (0, 0.073, 0, 0.43, 0, -0.077, 58.2, 0, 0),
  (0, 0.087, 0, 0.45, 0, -0.063, 64.2, 0, 0), (0, 0.103, 0, 0.48, 0, -0.047, 65.1, 0, 0),
  (0, 0.127, 0, 0.52, 0, -0.023, 64.7, 0, 0), (0, 0.135, 0, 0.56, 0, -0.015, 60.6, 0, 0),
  (0, -0.006, 0, 0.62, 0, -0.013, 59.8, 1, 0)]
A_FIRST_STOP, A_GAS = 6, len(EVENT_A) - 1
# 1f3 22:42:38: the plan ends here, the ask fades through 0 before any stop is published; the driver's brake is the last frame
EVENT_B = [
  (0, -0.187, 0, 0.68, 0, -0.187, 0.6, 0, 0), (0, -0.176, 0, 0.65, 0, -0.176, 0.4, 0, 0),
  (0, -0.158, 0, 0.61, 0, -0.158, 0.4, 0, 0), (0, -0.133, 0, 0.58, 0, -0.133, 0.3, 0, 0),
  (0, -0.104, 0, 0.55, 0, -0.104, 0.2, 0, 0), (0, -0.082, 0, 0.52, 0, -0.082, 0.2, 0, 0),
  (0, -0.056, 0, 0.49, 0, -0.056, -0.0, 0, 0), (0, -0.053, 0, 0.46, 0, -0.053, 0.1, 0, 0),
  (0, -0.024, 0, 0.44, 0, -0.024, -0.3, 0, 0), (0, -0.005, 0, 0.41, 0, -0.005, -0.4, 0, 0),
  (0, -0.000, 0, 0.39, 0, -0.000, -0.2, 0, 0), (0, 0.011, 0, 0.36, 0, 0.011, -0.1, 0, 0),
  (0, -0.001, 0, 0.35, 0, -0.001, 0.2, 0, 0), (0, -0.010, 0, 0.32, 0, -0.010, 0.2, 0, 0),
  (0, -0.013, 0, 0.30, 0, -0.013, 0.2, 0, 0), (1, -0.015, 1, 0.29, 0, -0.015, 0.3, 0, 0),
  (1, 0.000, 0, 0.28, 0, 0.003, 0.4, 0, 0), (1, 0.000, 0, 0.29, 0, 0.031, 1.4, 0, 0), (0, 0.056, 0, 0.31, 0, 0.056, 3.1, 0, 0),
  (0, 0.076, 0, 0.34, 0, 0.076, 3.1, 0, 1)]
B_FINISH, B_MODEL_STOP, B_BRAKE = 6, 15, len(EVENT_B) - 1
# 1f3 38:22 (green light, the car's present model): the shipped debounce releases on the 10th go frame, index 12
LAUNCH_38 = [
  (1, -0.517, 1, 0.00, 1, -0.517, 0.2, 0, 0), (1, -0.517, 1, 0.00, 1, -0.517, 0.2, 0, 0),
  (1, -0.518, 1, 0.00, 1, -0.518, 0.3, 0, 0), (1, -0.336, 0, -0.00, 1, -0.339, 66.9, 0, 0),
  (1, -0.164, 0, -0.00, 1, -0.173, 66.3, 0, 0), (1, -0.016, 0, -0.00, 1, -0.031, 66.8, 0, 0),
  (1, 0.000, 0, -0.00, 1, 0.090, 66.3, 0, 0), (1, 0.000, 0, -0.00, 1, 0.242, 72.2, 0, 0),
  (1, 0.000, 0, -0.00, 1, 0.364, 71.7, 0, 0), (1, 0.000, 0, 0.00, 1, 0.472, 72.4, 0, 0),
  (1, 0.000, 0, 0.00, 1, 0.560, 71.8, 0, 0), (1, 0.000, 0, 0.00, 1, 0.666, 73.0, 0, 0),
  (0, 0.878, 0, 0.00, 1, 0.749, 72.0, 0, 0), (0, 0.957, 0, 0.00, 1, 0.817, 72.0, 0, 0)]
# 1f3 62:26 (the go comes while the car is still rolling in): the shipped roll-in rule releases on the 2nd go frame, index 7
LAUNCH_62 = [
  (1, -0.878, 1, 0.20, 0, -0.878, 7.8, 0, 0), (1, -0.851, 1, 0.17, 0, -0.851, 5.6, 0, 0),
  (1, -0.817, 1, 0.15, 0, -0.817, 4.6, 0, 0), (1, -0.775, 1, 0.13, 0, -0.775, 5.7, 0, 0),
  (1, -0.725, 1, 0.12, 0, -0.725, 5.8, 0, 0), (1, -0.684, 1, 0.10, 0, -0.689, 77.0, 0, 0),
  (1, -0.483, 0, 0.09, 1, -0.495, 77.5, 0, 0), (0, -0.239, 0, 0.08, 1, -0.257, 77.3, 0, 0),
  (0, -0.011, 0, 0.07, 1, -0.036, 76.8, 0, 0), (0, 0.232, 0, 0.07, 1, 0.183, 83.1, 0, 0),
  (0, 0.424, 0, 0.06, 1, 0.352, 80.7, 0, 0), (0, 0.585, 0, 0.06, 1, 0.494, 80.8, 0, 0),
  (0, 0.734, 0, 0.05, 1, 0.625, 82.5, 0, 0), (0, 0.885, 0, 0.05, 1, 0.758, 84.4, 0, 0)]
# 197 1:14.8 (older model): the ask FALLS from 0.53 on every frame; the shipped debounce lets go on the 10th (index 10), 1 frame long
FALLING_197 = [
  (1, 0.635, 1, 0.00, 1, 0.530, 4.0, 0, 0), (1, 0.000, 0, 0.00, 1, 0.527, 25.7, 0, 0), (1, 0.000, 0, 0.00, 1, 0.471, 20.3, 0, 0),
  (1, 0.000, 0, 0.00, 1, 0.444, 23.1, 0, 0), (1, 0.000, 0, 0.00, 1, 0.397, 18.7, 0, 0), (1, 0.000, 0, 0.00, 1, 0.369, 21.2, 0, 0),
  (1, 0.000, 0, 0.00, 1, 0.335, 18.6, 0, 0), (1, 0.000, 0, 0.00, 1, 0.301, 17.6, 0, 0), (1, 0.000, 0, 0.00, 1, 0.286, 21.3, 0, 0),
  (1, 0.000, 0, 0.00, 1, 0.273, 19.9, 0, 0), (0, 0.370, 0, 0.00, 1, 0.255, 17.7, 0, 0), (1, 0.341, 1, 0.00, 1, 0.227, 15.4, 0, 0)]


def step(d, stop=False, a=0.3, ask_stop=None, v=0.0, ask=0.12, travel=40., lead=None, gas=False, brake=False, go_ahead=False, active=True):
  """One frame in the planner's terms; the shipped chain's stop is also the raw stop ask unless given."""
  return d.update(stop if ask_stop is None else ask_stop, stop, a, active, v, ask, travel, lead, gas, brake, go_ahead)


def driving(d=None, frames=nh.LEAD_CLEAR_FRAMES, **kw):
  """1 s of driving with no lead in front of the stop."""
  d = d or NoLeadStopHold(enabled=True)
  for _ in range(frames):
    step(d, **{"stop": False, "a": -0.6, "v": 4.0, "ask": -0.6, "travel": 8., **kw})
  return d


def held(d=None, frames=5, v=0.0):
  d = driving(d)
  for _ in range(frames):
    assert step(d, stop=True, a=-0.2, v=v, ask=-0.2, travel=1.) == (True, -0.2)
  assert d.latched
  return d


def replay(frames, d=None):
  d = d or driving()
  return d, [d.update(bool(ss), bool(s), a, True, v, ask, x, None, bool(g), bool(b), False) for s, a, ss, v, _, ask, x, g, b in frames]


class TestLoggedEvents(unittest.TestCase):
  def test_event_a_is_held_from_the_first_stop_to_the_drivers_gas(self):
    span = range(A_FIRST_STOP, A_GAS)
    logged_go = [i for i in span if not EVENT_A[i][0]]
    self.assertEqual(len(logged_go), 43)                             # FAIL-BEFORE: 2.15 s of published go in this stop ...
    self.assertEqual(sum(1 for i in span if EVENT_A[i][0] and not EVENT_A[i + 1][0]), 4)    # ... in four separate give-ups
    d, out = replay(EVENT_A)
    self.assertTrue(all(out[i][0] for i in span), "the stop was given up")
    for i in logged_go:
      self.assertLessEqual(out[i][1], 0.)                            # a converted frame never carries a positive ask
    for i, f in enumerate(EVENT_A):
      if i not in logged_go:
        self.assertEqual(out[i], (bool(f[0]), f[1]), i)              # every other frame is the shipped one
    self.assertEqual(out[A_GAS], (False, EVENT_A[A_GAS][1]))         # the driver's gas ends it on the same frame
    self.assertEqual((d.latched, d.end_reason), (False, "gas"))

  def test_event_b_the_stop_is_published_while_the_ask_is_still_negative(self):
    d, out = replay(EVENT_B)
    first = next(i for i, (s, _) in enumerate(out) if s)
    self.assertEqual(first, B_FINISH)                                # v 0.49, ask -0.056: the brake is still on
    self.assertLess(EVENT_B[first][1], 0.)
    self.assertLess(first, next(i for i, f in enumerate(EVENT_B) if f[1] > 0.))
    self.assertTrue(all(s for s, _ in out[first:B_BRAKE]))           # ... and it stays, past 0.31 m/s, to the driver's brake
    self.assertTrue(all(a <= 0. for _, a in out[first:B_BRAKE]))
    self.assertEqual(out[B_BRAKE], (False, EVENT_B[B_BRAKE][1]))
    self.assertEqual(d.end_reason, "brake")

  def test_event_b_without_the_finish_rule_the_stop_comes_too_late_but_is_not_lost_at_031(self):
    with mock.patch.object(nh, "FINISH_V", 0.):
      _, out = replay(EVENT_B)
    self.assertEqual([i for i, (s, _) in enumerate(out) if s], list(range(B_MODEL_STOP, B_BRAKE)))
    self.assertGreater(EVENT_B[B_BRAKE - 1][3], 0.30)

  def test_a_falling_ask_is_not_a_launch(self):
    self.assertFalse(FALLING_197[10][0])                             # FAIL-BEFORE: published as a go, taken back on the next frame
    self.assertGreaterEqual(FALLING_197[10][5], nh.GO_ASK)
    _, out = replay(FALLING_197)
    self.assertTrue(all(s for s, _ in out))


class TestLaunches(unittest.TestCase):
  def test_green_light_launch_starts_on_the_shipped_frame(self):
    d, out = replay(LAUNCH_38)
    self.assertEqual(out, [(bool(f[0]), f[1]) for f in LAUNCH_38])   # not one frame differs
    self.assertEqual(d.end_reason, "ask")

  def test_a_go_in_the_roll_in_waits_for_the_ask(self):
    _, out = replay(LAUNCH_62)
    self.assertEqual([i for i, f in enumerate(LAUNCH_62) if not f[0]][0], 7)
    self.assertEqual([i for i, (s, _) in enumerate(out) if not s][0], 11)   # 0.2 s later: 0.352 and 0.494 are the first two in a row
    self.assertEqual(out[11:], [(False, f[1]) for f in LAUNCH_62[11:]])

  def test_the_ask_has_to_be_there_on_two_frames_in_a_row(self):
    d = held()
    outs = [step(d, ask=a)[0] for a in (0.19, 0.25, 0.19, 0.25, 0.19, 0.20, 0.20)]
    self.assertEqual(outs, [True] * 6 + [False])

  def test_a_stop_frame_starts_the_evidence_again(self):
    d = held()
    self.assertTrue(step(d, ask=0.5)[0])
    self.assertTrue(step(d, stop=True, ask=0.5)[0])
    self.assertTrue(step(d, ask=0.5)[0])                             # the frame before was a stop: this is the first of two
    self.assertFalse(step(d, ask=0.5)[0])

  def test_evidence_counts_while_the_shipped_hold_is_still_holding(self):
    # go frames 1-9 are converted by the shipped debounce (stop published, no candidate asks for it): the ask is judged on them too
    d = held()
    for _ in range(9):
      self.assertEqual(step(d, stop=True, ask_stop=False, a=0., ask=0.4), (True, 0.))
    self.assertEqual(step(d, a=0.55, ask=0.4), (False, 0.55))

  def test_an_ask_that_faded_again_before_the_shipped_release_does_not_count(self):
    d = held()
    for ask in (0.3, 0.4, 0.4, 0.3, 0.2, 0.15, 0.12, 0.12, 0.12):
      step(d, stop=True, ask_stop=False, a=0., ask=ask)
    self.assertTrue(step(d, ask=0.12)[0])

  def test_a_weak_go_releases_after_a_second_and_a_half(self):
    d = held()
    outs = [step(d, ask=0.12, travel=nh.SUSTAIN_TRAVEL_M)[0] for _ in range(nh.SUSTAIN_FRAMES + 3)]
    self.assertEqual(outs.index(False), nh.SUSTAIN_FRAMES - 1)
    self.assertFalse(any(outs[nh.SUSTAIN_FRAMES - 1:]))
    self.assertEqual((nh.SUSTAIN_FRAMES, d.end_reason), (30, "sustain"))

  def test_a_weak_go_that_plans_no_travel_does_not(self):
    d = held()
    self.assertTrue(all(step(d, ask=0.12, travel=9.99)[0] for _ in range(200)))
    self.assertTrue(all(step(d, ask=0.12, travel=None)[0] for _ in range(50)))

  def test_the_constants_that_carry_the_design(self):
    from openpilot.sunnypilot.fork import launch_style, standstill_launch
    self.assertEqual(nh.GO_ASK, launch_style.ARM_RAW_MIN)            # a released launch can always arm the launch floor
    self.assertEqual(nh.LEAD_D_MAX, 20.)
    self.assertGreater(nh.KEEP_V, 2 * standstill_launch.ROLLIN_V_MPS)
    self.assertGreater(nh.FINISH_V, standstill_launch.ROLLIN_V_MPS)
    self.assertLess(nh.FINISH_ASK, 0.)                               # the stop is published before the brake law lets go (ask 0)
    self.assertLess(max(f[5] for f in EVENT_A[A_FIRST_STOP:A_GAS]), 0.6 * nh.GO_ASK)


class TestDriverAndResets(unittest.TestCase):
  def _ends(self, reason, **kw):
    d = held()
    self.assertEqual(step(d, a=0.25), (True, 0.))                    # holding a go
    self.assertEqual(step(d, a=0.25, **kw), (False, 0.25))           # same frame
    self.assertEqual((d.latched, d.holding, d.end_reason), (False, False, reason))
    self.assertEqual(step(d, a=0.25), (False, 0.25))                 # and nothing is held after it

  def test_gas(self):
    self._ends("gas", gas=True)

  def test_brake(self):
    self._ends("brake", brake=True)

  def test_longitudinal_off(self):
    self._ends("long_off", active=False)

  def test_blinker_go_ahead(self):
    self._ends("go_ahead", go_ahead=True)

  def test_speed(self):
    d = held()
    self.assertEqual(step(d, v=nh.KEEP_V - 0.01)[0], True)
    self._ends("speed", v=nh.KEEP_V)

  def test_unknown_speed(self):
    self._ends("bad_input", v=None)

  def test_a_pedal_on_a_stop_frame_does_not_leave_a_latch(self):
    for kw in ({"gas": True}, {"brake": True}, {"go_ahead": True}, {"active": False}):
      d = held()
      self.assertEqual(step(d, stop=True, a=-0.2, **kw), (True, -0.2))
      self.assertFalse(d.latched)
      self.assertEqual(step(d, a=0.2), (False, 0.2))

  def test_the_next_stop_is_held_again(self):
    d = held()
    step(d, gas=True)
    step(d, stop=True, a=-0.1)
    self.assertEqual(step(d, a=0.2), (True, 0.))

  def test_missing_model_ask_is_no_evidence(self):
    d = held()
    self.assertTrue(all(step(d, ask=None, travel=5.)[0] for _ in range(60)))


class TestLead(unittest.TestCase):
  def test_a_lead_within_20_m_hands_a_go_back_at_once(self):
    d = held()
    self.assertTrue(step(d)[0])
    self.assertEqual(step(d, a=0.3, lead=20.0), (False, 0.3))
    self.assertEqual(d.end_reason, "lead")

  def test_a_lead_further_away_is_no_lead(self):
    d = held()
    self.assertTrue(all(step(d, lead=20.1, travel=5.)[0] for _ in range(40)))

  def test_a_stop_behind_a_lead_is_todays(self):
    d = driving(lead=12.)
    for _ in range(30):
      self.assertEqual(step(d, stop=True, a=-0.1, lead=5.), (True, -0.1))
    self.assertFalse(d.latched)
    self.assertEqual(step(d, a=0.3, lead=5.), (False, 0.3))

  def test_the_lead_has_to_be_gone_for_a_second(self):
    d = driving(lead=5.)
    for i in range(nh.LEAD_CLEAR_FRAMES):
      self.assertFalse(d.latched, i)
      step(d, stop=True, a=-0.1)
    self.assertTrue(d.latched)

  def test_a_phantom_lead_on_a_stop_frame_does_not_lose_the_stop(self):
    d = held()
    step(d, stop=True, a=-0.1, lead=8.)
    self.assertEqual(step(d, a=0.2), (True, 0.))


class TestFinish(unittest.TestCase):
  FADE = {"a": -0.05, "v": 0.45, "ask": -0.05, "travel": 0.5}

  def test_two_frames_of_a_faded_ask_in_a_stop_the_model_plans(self):
    d = driving()
    self.assertEqual(step(d, **self.FADE), (False, -0.05))
    self.assertEqual(step(d, **self.FADE), (True, -0.05))
    self.assertTrue(d.latched and d.holding)

  def test_every_condition_is_needed(self):
    for name, kw in (("faster", {"v": nh.FINISH_V}), ("plan goes on", {"travel": 2.1}), ("no plan", {"travel": None}),
                     ("still braking", {"a": nh.FINISH_ASK}), ("lead", {"lead": 15.}), ("gas", {"gas": True}),
                     ("brake", {"brake": True}), ("off", {"active": False}), ("go-ahead", {"go_ahead": True})):
      d = driving()
      for _ in range(30):
        self.assertEqual(step(d, **{**self.FADE, **kw}), (False, kw.get("a", -0.05)), name)
      self.assertFalse(d.latched, name)
      if name != "lead":                                             # (after a lead, 1 s has to pass first)
        self.assertEqual([step(d, **self.FADE)[0] for _ in range(2)], [False, True], name)

  def test_its_limits_in_numbers(self):
    # literals on purpose: a changed constant has to show up here
    for kw, fires in (({"v": 0.599}, True), ({"v": 0.60}, False), ({"travel": 2.0}, True), ({"travel": 2.01}, False),
                      ({"a": -0.099}, True), ({"a": -0.10}, False)):
      d = driving()
      self.assertEqual([step(d, **{**self.FADE, **kw})[0] for _ in range(2)], [False, fires], kw)

  def test_the_two_frames_are_in_a_row(self):
    d = driving()
    for _ in range(10):
      self.assertFalse(step(d, **self.FADE)[0])
      self.assertFalse(step(d, **{**self.FADE, "travel": 6.})[0])

  def test_it_needs_a_second_without_a_lead(self):
    d = driving(lead=10.)
    outs = [step(d, **self.FADE)[0] for _ in range(nh.LEAD_CLEAR_FRAMES + 2)]
    self.assertEqual(outs.index(True), nh.LEAD_CLEAR_FRAMES)          # clear on the 20th frame, two frames of fade from there

  def test_a_real_go_ends_it_like_any_other_stop(self):
    d = driving()
    for _ in range(4):
      step(d, **self.FADE)
    self.assertTrue(step(d, a=0.4, v=0.3, ask=0.3, travel=30.)[0])
    self.assertEqual(step(d, a=0.5, v=0.3, ask=0.4, travel=30.), (False, 0.5))


class TestSwitch(unittest.TestCase):
  def test_the_file_is_read_once_and_only_a_present_file_is_on(self):
    self.assertEqual(nh.NOLEAD_STOP_HOLD_ON_FILE, "/data/nolead_stop_hold_on")
    with tempfile.TemporaryDirectory() as t:
      f = os.path.join(t, "nolead_stop_hold_on")
      off = NoLeadStopHold(on_file=f)
      open(f, "w").close()
      on = NoLeadStopHold(on_file=f)
      self.assertEqual((off.enabled, on.enabled), (False, True))     # created after the start: this drive stays OFF
      os.unlink(f)
      self.assertTrue(on.enabled)                                    # removed after the start: this drive stays ON
      self.assertFalse(NoLeadStopHold(on_file=os.path.join(t, "no", "dir")).enabled)
    self.assertFalse(NoLeadStopHold(on_file="").enabled)

  def test_a_failing_stat_is_off(self):
    with mock.patch.object(nh.os.path, "exists", side_effect=PermissionError):
      self.assertFalse(NoLeadStopHold(on_file="/data/x").enabled)

  def test_the_default_path_is_resolved_at_construction(self):
    with tempfile.NamedTemporaryFile() as t, mock.patch.object(nh, "NOLEAD_STOP_HOLD_ON_FILE", t.name):
      self.assertTrue(NoLeadStopHold().enabled)

  def test_fail_switches_it_off_for_good(self):
    d = held()
    step(d)
    self.assertTrue(d.holding)
    d.fail()
    self.assertEqual((d.enabled, d.failed, d.holding, d.latched), (False, True, False, False))


class TestLog(unittest.TestCase):
  def _events(self, fn):
    calls = []
    with mock.patch.object(nh, "_log_event", side_effect=lambda name, **kw: calls.append((name, kw))):
      fn()
    return calls

  def test_at_most_one_arm_and_one_end_per_held_stop(self):
    ev = self._events(lambda: replay(EVENT_A))
    self.assertEqual([n for n, _ in ev], ["nolead_stop_hold_on", "nolead_stop_hold_arm", "nolead_stop_hold_end"])
    self.assertEqual((ev[-1][1]["reason"], ev[-1][1]["held_frames"]), ("gas", 43))
    ev = self._events(lambda: replay(EVENT_B))
    self.assertEqual([n for n, _ in ev], ["nolead_stop_hold_on", "nolead_stop_hold_finish", "nolead_stop_hold_arm", "nolead_stop_hold_end"])

  def test_the_next_held_stop_logs_and_counts_for_itself(self):
    def two_stops():
      d = held()
      for _ in range(3):
        step(d)
      step(d, gas=True)
      step(d, stop=True, a=-0.1)
      step(d)
      step(d, brake=True)
    ev = self._events(two_stops)
    self.assertEqual([n for n, _ in ev], ["nolead_stop_hold_on"] + ["nolead_stop_hold_arm", "nolead_stop_hold_end"] * 2)
    self.assertEqual([(kw["reason"], kw["held_frames"]) for _, kw in ev[2::2]], [("gas", 3), ("brake", 1)])

  def test_a_stop_it_did_not_have_to_hold_logs_nothing(self):
    self.assertEqual([n for n, _ in self._events(lambda: replay(LAUNCH_38))], ["nolead_stop_hold_on"])

  def test_off_logs_nothing(self):
    self.assertEqual(self._events(lambda: NoLeadStopHold(enabled=False)), [])

  def test_a_broken_logger_never_reaches_the_planner(self):
    with mock.patch.dict("sys.modules", {"openpilot.common.swaglog": None}):
      nh._log_event("nolead_stop_hold_arm", v_ego=0.2)

  def test_events_carry_plain_numbers(self):
    ev = self._events(lambda: (step(held(), ask=None, travel=None),))
    self.assertEqual(ev[-1], ("nolead_stop_hold_arm", {"v_ego": 0.0, "ask": None, "plan_travel": None}))


# --- the rules once more, written from the inputs' history instead of a state machine, and random drives against it ---------------
def spec(frames):
  """frames: dicts of update()'s arguments. What has to be published, derived from the history alone (literals on purpose)."""
  n = len(frames)
  near = [f["lead"] is not None and f["lead"] <= 20. for f in frames]
  hard = [not f["active"] or f["gas"] or f["brake"] or f["go_ahead"] or f["v"] is None for f in frames]
  go = [f["active"] and not f["ask_stop"] for f in frames]
  ask = [-1e9 if f["ask"] is None else f["ask"] for f in frames]
  far = [go[i] and frames[i]["travel"] is not None and frames[i]["travel"] >= 10. for i in range(n)]
  clear = [i >= 19 and not any(near[i - 19:i + 1]) for i in range(n)]
  means_it = [(i >= 1 and go[i] and go[i - 1] and ask[i - 1] >= 0.2 and ask[i] >= ask[i - 1]) or (i >= 29 and all(far[i - 29:i + 1])) for i in range(n)]
  fades = [clear[i] and not hard[i] and not f["stop"] and f["v"] < 0.6 and f["travel"] is not None and f["travel"] <= 2. and f["a"] > -0.1
           for i, f in enumerate(frames)]
  out, mine = [], []        # mine[i]: after frame i a no-lead stop is ours to keep
  fresh = []                # fresh[i]: a fading frame on which no stop was ours yet and none became ours
  for i, f in enumerate(frames):
    was = i > 0 and mine[i - 1]
    finish = fades[i] and not was and i > 0 and fresh[i - 1]
    fresh.append(fades[i] and not was and not finish)
    if hard[i]:
      out.append((f["stop"], f["a"]))
      mine.append(False)
    elif f["stop"]:
      out.append((True, f["a"]))
      mine.append(was or clear[i])
    else:
      if (was or finish) and not near[i] and f["v"] < 1.0 and not means_it[i]:
        out.append((True, min(f["a"], 0.)))
        mine.append(True)
      else:
        out.append((f["stop"], f["a"]))
        mine.append(False)
  return out


def random_drive(rng, n=260):
  """Stateful random inputs: approaches, flickers, weak and strong gos, fades, leads that come and go, pedals, resets."""
  frames, mode, left = [], "drive", 25
  lead, ask, stop_ask = None, -0.5, False
  for _i in range(n):
    if left <= 0:
      mode = rng.choice(["stop", "stop", "flicker", "flicker", "weak", "strong", "fade", "drive"])
      left = rng.choice([1, 2, 3, 5, 9, 12, 20, 34])
      lead = rng.choice([None, None, None, None, 5., 19.9, 20.0, 20.1, 60.])
    left -= 1
    v = rng.choice([0., 0.02, 0.1, 0.2, 0.29, 0.31, 0.45, 0.59, 0.6, 0.61, 0.99, 1.0, 1.01]) if mode != "drive" else 4.
    travel = rng.choice([0., 0.5, 1.9, 2.0, 2.1, 9.9, 10., 40., None])
    if mode == "stop":
      stop_ask, ask = True, rng.uniform(-0.4, 0.3)
    elif mode == "flicker":
      stop_ask, ask = rng.random() < 0.3, rng.choice([0.1, 0.12, 0.19, 0.2, 0.21, 0.4, None])
    elif mode == "weak":
      stop_ask, ask, travel, v = False, 0.15, rng.choice([10., 25.]) if rng.random() < 0.99 else 9.9, 0.02
    elif mode == "strong":
      stop_ask, ask = False, (ask if ask is not None and ask > 0.1 else 0.1) + rng.choice([0.03, 0.0, 0.05, -0.02])
    elif mode == "fade":
      stop_ask, ask, v, travel = False, rng.choice([-0.12, -0.1, -0.09, 0.02]), rng.choice([0.55, 0.4, 0.35]), rng.choice([0.2, 0.2, 0.2, 2.0, 2.1])
    else:
      stop_ask, ask = False, -0.5
    a = (ask if ask is not None else 0.1) + rng.choice([0., 0.15])
    # the shipped chain sometimes still publishes a stop on a go frame (its own debounce)
    shipped_hold = mode in ("weak", "strong", "flicker") and rng.random() < 0.4
    frames.append({"ask_stop": stop_ask, "stop": stop_ask or shipped_hold, "a": a, "active": rng.random() > 0.004,
                   "v": v if rng.random() > 0.003 else None, "ask": ask, "travel": travel, "lead": lead,
                   "gas": rng.random() < 0.004, "brake": rng.random() < 0.004, "go_ahead": rng.random() < 0.004})
  return frames


def run_class(cls, frames):
  d = cls(enabled=True)
  return [d.update(f["ask_stop"], f["stop"], f["a"], f["active"], f["v"], f["ask"], f["travel"], f["lead"], f["gas"], f["brake"],
                   f["go_ahead"]) for f in frames]


def mismatches(cls, drives, seed=1):
  rng = random.Random(seed)
  bad = 0
  for _ in range(drives):
    fr = random_drive(rng)
    bad += run_class(cls, fr) != spec(fr)
  return bad


def broken(*edits):
  """The module with source edits, for the positive controls (each pattern must be there exactly once)."""
  src = inspect.getsource(nh)
  for old, new in edits:
    assert src.count(old) == 1, old
    src = src.replace(old, new)
  ns: dict = {"__name__": "broken_nolead_stop_hold"}
  exec(compile(src, "broken_nolead_stop_hold", "exec"), ns)
  ns["_log_event"] = lambda *a, **k: None
  return ns["NoLeadStopHold"]


BROKEN = {
  "one_frame_of_ask": [("GO_FRAMES = 2 ", "GO_FRAMES = 1 ")],
  "falling_ask_counts": [("and a[-1] >= a[0]:", ":")],
  "ask_threshold": [("GO_ASK = 0.20 ", "GO_ASK = 0.21 ")],
  "sustain_one_short": [("SUSTAIN_FRAMES = 30 ", "SUSTAIN_FRAMES = 29 ")],
  "sustain_without_travel": [("if plan_travel is not None and plan_travel >= SUSTAIN_TRAVEL_M else 0", "if plan_travel is not None else 0")],
  "positive_ask_while_held": [("return True, min(out_a, 0.)", "return True, out_a")],
  "lead_ignored_on_a_go": [('"lead" if near else "speed"', '"speed"')],
  "latches_behind_a_lead": [("self.latched = self.latched or clear", "self.latched = True")],
  "speed_limit_gone": [('"speed" if v_ego >= KEEP_V else', "")],
  "gas_ignored": [("if not active or gas or brake", "if not active or brake")],
  "brake_ignored": [("gas or brake or go_ahead", "gas or go_ahead")],
  "go_ahead_ignored": [("or go_ahead or v_ego is None", "or v_ego is None")],
  "finish_on_one_frame": [("FINISH_FRAMES = 2", "FINISH_FRAMES = 1")],
  "finish_never": [("if self.finish_frames < FINISH_FRAMES:", "if True:")],
  "finish_while_still_braking": [("and out_a > FINISH_ASK)", ")")],
  "evidence_survives_a_stop_frame": [("if stop_ask or not active:", "if not active:")],
  "lead_clear_is_never_reset": [("self.lead_clear = 0 if near else ", "self.lead_clear = ")],
}


class TestAgainstTheSpec(unittest.TestCase):
  def test_random_drives_match_the_rules_written_from_the_history(self):
    rng = random.Random(7)
    held_frames = released = finished = 0
    for _ in range(1500):
      fr = random_drive(rng)
      out, want = run_class(NoLeadStopHold, fr), spec(fr)
      self.assertEqual(out, want)
      for f, (s, a) in zip(fr, out, strict=True):
        self.assertTrue(s or not f["stop"])                          # a stop is never turned into a go
        self.assertLessEqual(a, f["a"])                              # an ask is never raised
        if s == f["stop"]:
          self.assertIs(a, f["a"])                                   # nothing converted: the very object that came in
        held_frames += s and not f["stop"]
        finished += s and not f["stop"] and f["travel"] is not None and f["travel"] <= 2.
        released += not s and not f["ask_stop"] and f["v"] is not None and f["v"] < 0.3
    self.assertGreater(min(held_frames, released, finished), 3000)   # every path was taken

  def test_the_comparison_catches_each_broken_variant(self):
    for name, edits in BROKEN.items():
      with self.subTest(name):
        self.assertGreater(mismatches(broken(*edits), 400), 0)

  def test_the_unbroken_copy_passes_the_same_comparison(self):
    self.assertEqual(mismatches(broken(), 400), 0)

if __name__ == "__main__":
  unittest.main()

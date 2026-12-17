"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Fork (opendbc 0074 v2 on 0070, FORK rows 202 + 196): the 0070 engage-at-standstill hold floor under the F3 review's
v2 rules and review A1 (REVIEW-f3v2-2026-12-16 item 7). The floor's disarm reads the SAME predicate as the 0056 clamp
and the 0057 strong hold - the driver's REAL gasPressed only, their pre-0074 text - so the driver's light
throttle never disarms, clears or alters any hold layer (the D9 glue that had them read DriverThrottleGate.pressed
disarmed them at 0.3-0.5 m/s, where they still arm). A light foot leaves the floor exactly as no foot does while
gasPressed still disarms it. This file exists only where both lanes are present.

Run from the opendbc root:  PYTHONPATH=. python -m pytest -q opendbc/sunnypilot/car/hyundai/tests/test_fca11_driver_throttle_floor.py
"""
import contextlib
import unittest
import unittest.mock

import opendbc.sunnypilot.car.hyundai.fca11_long as fl
from opendbc.sunnypilot.car.hyundai.tests.test_fca11_driver_throttle import _Drive, _mode_file

HOLD = 30            # the law's own standstill hold (the floor's ceiling)


def _held(d):
  """an engage at a standstill under the planner's stopping ramp (route 1d9's -0.01 per frame): the floor climbs to 30"""
  d.run(20, 0.0, 0.0, standstill=True, long_active=False)
  for k in range(60):
    d.step(max(-2.0, -0.01 * (k + 1)), 0.0, standstill=True)
  return d


def _foot(d, foot, pulses):
  """the driver's foot at the stop: `pulses` of (frames on, frames off) of the light flag (foot="acl"), of gasPressed
  (foot="gas") or of nothing (foot=None), the planner still asking to stop; returns the frame of the first press"""
  first = d.f
  for on, off in pulses:
    d.run(on, -2.0, 0.0, standstill=True, **({foot: True} if foot else {}))
    d.run(off, -2.0, 0.0, standstill=True)
  return first


class TestOnTheEngageHoldFloor(unittest.TestCase):
  PULSES = (((30, 200),), ((30, 60), (30, 60), (30, 200)), ((15, 55),) * 4)

  def _run(self, foot, pulses, mode="1", predicate=None):
    patch = (unittest.mock.patch.object(fl.Fca11LongBrake, "_driver_gas", predicate) if predicate is not None
             else contextlib.nullcontext())
    with patch:
      with _mode_file(mode):
        d = _Drive(mode)
      _held(d)
      self.assertGreaterEqual(max(d.wire()), HOLD, "activity: the stop is held at 30")
      self.assertGreaterEqual(d.b.eh_engagements, 1, "activity: by the floor")
      frames0 = d.b.eh_frames
      first = _foot(d, foot, pulses)
    return d, first, frames0

  def test_a_light_press_at_a_standstill_leaves_the_floor_as_no_foot(self):
    """v2 (review B2): the gate never acts below 0.3 m/s, so the floor holds through a light press exactly as with no
    foot at all; a real gasPressed press of the same length does disarm it (the floor still yields to the driver)"""
    for pulses in self.PULSES:
      with self.subTest(pulses=pulses):
        light, first, _ = self._run("acl", pulses)
        none, _, _ = self._run(None, pulses)
        gas, _, _ = self._run("gas", pulses)
        self.assertEqual(none.wire(first), light.wire(first), "the light foot changes nothing on the wire")
        self.assertEqual((none.b.eh_engagements, none.b.eh_frames, none.b._eh_armed, none.b._eh_latched),
                         (light.b.eh_engagements, light.b.eh_frames, light.b._eh_armed, light.b._eh_latched))
        self.assertTrue(any(light.wire(first)), "activity: the stop stays held under the light foot")
        self.assertNotEqual(gas.wire(first), light.wire(first), "activity: gasPressed does release the floor here")
        self.assertFalse(gas.b._eh_armed or gas.b._eh_latched, "gasPressed disarms the floor for the stop")

  def test_the_floor_never_reads_the_light_throttle(self):
    """review A1 (REVIEW-f3v2-2026-12-16 item 7) replaces the D9 glue: _eh_watch disarms on the driver's REAL gasPressed
    only (its pre-0074 text). Even a `_driver_gas` that answers True on every light-flag frame leaves the floor
    exactly as no foot does. On 889c9c71ce (the glue) this predicate disarmed the floor for the stop: through the gate's
    `pressed` a light foot at 0.3-0.5 m/s cost the next stop its floor."""
    for pulses in self.PULSES:
      with self.subTest(pulses=pulses):
        wired, first, _frames0 = self._run(
          "acl", pulses, predicate=lambda self, CS: bool(CS.out.gasPressed) or getattr(CS, "fca11_acl_act", False) is True)
        none, _, _ = self._run(None, pulses)
        self.assertEqual(none.wire(first), wired.wire(first), "the predicate changes nothing on the wire")
        self.assertEqual((none.b.eh_engagements, none.b.eh_frames, none.b._eh_armed, none.b._eh_latched),
                         (wired.b.eh_engagements, wired.b.eh_frames, wired.b._eh_armed, wired.b._eh_latched))
        self.assertTrue(any(wired.wire(first)), "activity: the stop stays held")

  def test_off_leaves_the_floor_as_today(self):
    pulses = ((30, 60), (30, 200))
    light, _first, frames0 = self._run("acl", pulses, mode="0")
    none, _, _ = self._run(None, pulses, mode="0")
    self.assertEqual(none.wire(), light.wire(), "mode off: the flag is nothing")
    self.assertGreater(light.b.eh_frames, frames0, "the floor holds on as today")


if __name__ == "__main__":
  unittest.main()

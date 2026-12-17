"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Fork (opendbc 0074 v2, FORK row 202) - review A1 (REVIEW-f3v2-2026-12-16 item 7): the driver's LIGHT throttle may
never disarm, clear or alter a stop-hold layer (0056 standstill clamp, 0057 strong hold, 0070 engage floor) that the
switch-OFF law keeps, at any speed; and the gate itself never acts where a hold layer may act (a CarState standstill)
or holds (engaged, latched, walking down).

On 889c9c71ce a light foot at 0.3 <= v < 0.5 m/s made DriverThrottleGate.pressed True, and the hold layers - which
read it through Fca11LongBrake._driver_gas / dt.pressed - disarmed although they still arm there (their own re-arm
speed is 0.5 m/s): CASE1 (v 0.4, the 0070 floor armed) left the next stop to the law alone; CASE2 (0056 / 0057 armed
in motion, the standstill flag at 0.4 m/s) never clamped and never raised the strong hold. Every test here runs the
real law as OFF (no switch file), BROAD ("1") and NARROW ("2") in LOCKSTEP on identical per-frame inputs with a frame
clock, and compares every frame each arm SENT (address, bytes, bus) and every hold layer's state flags.

Run from the opendbc root:
  PYTHONPATH=. python -m pytest -q opendbc/sunnypilot/car/hyundai/tests/test_fca11_driver_throttle_hold_layers.py
"""
import inspect
import textwrap
import unittest
import unittest.mock
from types import SimpleNamespace

import opendbc.sunnypilot.car.hyundai.driver_throttle as dt
import opendbc.sunnypilot.car.hyundai.fca11_long as fl
from opendbc.sunnypilot.car.hyundai.tests.test_fca11_driver_throttle import _Drive, _brake
from opendbc.sunnypilot.car.hyundai.tests.test_fca11_long import _CS

ARMS = (("off", None), ("broad", "1"), ("narrow", "2"))
# every flag of the three hold layers' state machines (0056 / 0057 / 0070)
HOLD_STATE = ("_ss_armed", "_ss_engaged", "_ss_handback", "_sh_armed", "_sh_engaged", "_sh_handback",
              "_eh_armed", "_eh_latched", "_eh_decay", "_eh_engaged")
ARMED = ("_ss_armed", "_sh_armed", "_eh_armed", "_eh_latched")              # H2's set (the review's harness)
HOLDING = ("_ss_engaged", "_sh_engaged", "_eh_engaged", "_eh_latched", "_eh_decay")
# literals, so a positive control that moves a module constant is still judged against the design
MOVING_V = 0.3        # m/s: the gate never acts below this
REARM_V = 0.5         # m/s: the hold layers' own re-arm speed (FCA11_SS_CLAMP_REARM_V_MPS = _SH_ = _EH_)
SWEEP = tuple(round(0.05 * k, 2) for k in range(17))   # 0.00 .. 0.80 m/s


class _Clock:
  """fca11_long's `time` module: frame time, identical for every arm on a frame (lockstep)."""

  def __init__(self):
    self.frame = 0

  def monotonic(self):
    return 1000.0 + self.frame * 0.01

  def monotonic_ns(self):
    return int(round(self.monotonic() * 1e9))

  def perf_counter(self):
    return self.monotonic()

  def time(self):
    return 1_700_000_000.0 + self.frame * 0.01

  def sleep(self, _s):
    pass


def _seq(*parts):
  """(n, step kwargs) parts -> one kwargs dict per frame"""
  out = []
  for n, kw in parts:
    out += [dict(kw) for _ in range(n)]
  return out


def _band(v, ask, foot, standstill):
  return dict(accel=ask, v=v, acl=foot, adc=405.0 if foot else 0.0, standstill=standstill)


STOP = dict(accel=-2.0, v=0.0, acl=False, adc=0.0, standstill=True)
MOVE = dict(accel=0.0, v=1.0, acl=False, adc=0.0, standstill=False)


def case1(v, foot=True):
  """the review's band_trace CASE1: the 0070 floor armed (a fresh controller), a light foot at `v` with no ask, then a
  stop asking -2 (CASE3 = foot=False, the control)"""
  return _seq((50, _band(v, 0.0, foot, False)), (160, STOP))


def case2(v, foot=True):
  """the review's band_trace CASE2: moving at 1 m/s arms the 0056 clamp and the 0057 strong hold, then a light foot at
  `v` with the standstill flag up and a -0.7 ask, then a stop asking -2"""
  return _seq((16, MOVE), (50, _band(v, -0.7, foot, True)), (220, STOP))


def case4(v):
  """the gate's own band (no standstill flag, nothing holding): 0056 / 0057 armed, a light foot at `v` and a -0.7 ask -
  the gate keeps the brake from STARTING here by design (v >= 0.3)"""
  return _seq((16, MOVE), (50, _band(v, -0.7, True, False)), (220, STOP))


def lockstep(inputs, arms=ARMS):
  """Every arm on the same per-frame inputs, one frame at a time, frame clock shared. Returns {arm: record}."""
  clk = _Clock()
  recs = {}
  with unittest.mock.patch.object(fl, "time", clk):
    for name, mode in arms:
      d = _Drive(mode)
      rec = SimpleNamespace(d=d, sent=[], hold=[], pressed=[], light=[], withheld=[], standstill=[])
      upd = d.b.update

      def wrapped(*a, _upd=upd, _rec=rec, **k):
        sends = list(_upd(*a, **k))
        _rec.sent.append(tuple((int(s.address), bytes(s.dat), int(s.src)) for s in sends))
        return sends
      d.b.update = wrapped
      recs[name] = rec
    for f, kw in enumerate(inputs):
      clk.frame = f
      for rec in recs.values():
        rec.d.step(**kw)
        b = rec.d.b
        rec.hold.append(tuple(bool(getattr(b, n, False)) for n in HOLD_STATE))
        rec.pressed.append(bool(b.dt.pressed))
        rec.light.append(bool(b.dt.light))
        rec.withheld.append(bool(b.dt.withheld))
        rec.standstill.append(bool(kw["standstill"]))
  return recs


def differing(recs, key, until=None):
  """{arm: [frames where `key` differs from OFF's]}"""
  off = getattr(recs["off"], key)
  end = len(off) if until is None else until
  return {n: [f for f in range(end) if getattr(r, key)[f] != off[f]] for n, r in recs.items() if n != "off"}


def h2(recs):
  """(arm, frame) where the gate acts (`pressed`) at a standstill with a hold layer armed or latched (longActive)"""
  out = []
  for n, r in recs.items():
    for f, p in enumerate(r.pressed):
      st = dict(zip(HOLD_STATE, r.hold[f], strict=True))
      if p and r.standstill[f] and any(st[k] for k in ARMED):
        out.append((n, f))
  return out


def pressed_while_holding(recs):
  out = []
  for n, r in recs.items():
    for f, p in enumerate(r.pressed):
      st = dict(zip(HOLD_STATE, r.hold[f], strict=True))
      if p and (r.standstill[f] or any(st[k] for k in HOLDING)):
        out.append((n, f))
  return out


def broken(owner, name, old, new):
  """A copy of `owner.name` with ONE line replaced (asserted to occur exactly once), exec'd in its module's namespace."""
  src = textwrap.dedent(inspect.getsource(getattr(owner, name)))
  if src.count(old) != 1:
    raise AssertionError(f"{name}: {old!r} occurs {src.count(old)} times")
  mod = inspect.getmodule(owner)
  g = dict(vars(mod))
  exec(compile(src.replace(old, new), f"<broken {name}>", "exec"), g)
  return g[name]


class TestHoldLayersIgnoreTheLightThrottle(unittest.TestCase):
  def _equal(self, recs, what):
    self.assertEqual({"broad": [], "narrow": []}, differing(recs, "sent"), f"{what}: sent frames differ from OFF")
    self.assertEqual({"broad": [], "narrow": []}, differing(recs, "hold"), f"{what}: hold-layer state differs from OFF")
    self.assertEqual([], h2(recs), f"{what}: H2")
    self.assertEqual([], pressed_while_holding(recs), f"{what}: the gate acted where a hold layer may act or holds")

  def test_case1_the_floor_engages_at_the_stop_exactly_like_off(self):
    recs = lockstep(case1(0.4))
    off, broad = recs["off"], recs["broad"]
    self.assertTrue(any(broad.light[:50]), "activity: the light foot counts in the band")
    self.assertTrue(off.hold[49][HOLD_STATE.index("_eh_armed")], "activity: OFF keeps the 0070 floor armed")
    self.assertGreaterEqual(off.d.b.eh_engagements, 1, "activity: OFF's floor engages at the stop")
    self.assertGreaterEqual(max(off.d.wire(50)), 30, "activity: the stop is held at 30")
    self._equal(recs, "CASE1")

  def test_case2_the_clamp_and_the_strong_hold_engage_like_off(self):
    recs = lockstep(case2(0.4))
    off, broad = recs["off"], recs["broad"]
    self.assertTrue(any(broad.light[16:66]), "activity: the light foot counts in the band")
    self.assertGreaterEqual(off.d.b.ss_clamp_engagements, 1, "activity: OFF's clamp engages at the stop")
    self.assertGreaterEqual(off.d.b.sh_engagements, 1, "activity: OFF's strong hold engages at the stop")
    self.assertGreater(max(off.d.wire(66)), 30, "activity: the strong hold raises the stop above 30")
    self._equal(recs, "CASE2")

  def test_case3_no_foot_control(self):
    self._equal(lockstep(case1(0.4, foot=False)), "CASE3")

  def test_speed_sweep(self):
    """0.00 .. 0.80 m/s in 0.05 steps, CASE1 / CASE2 / CASE3: every arm sends what OFF sends, every hold layer's state is
    OFF's on every frame, and the gate never acts where a hold layer may act or holds"""
    for v in SWEEP:
      for name, inputs in (("case1", case1(v)), ("case2", case2(v)), ("case3", case1(v, foot=False))):
        with self.subTest(case=name, v=v):
          self._equal(lockstep(inputs), f"{name} v={v}")

  def test_the_gate_still_acts_in_its_own_band(self):
    """no over-fix: moving at >= 0.3 m/s with no standstill flag and nothing holding (0056 / 0057 merely ARMED), the gate
    still keeps a brake from starting under the light foot - and even there every hold layer's state stays OFF's"""
    for v in (0.3, 0.4, 0.45, 1.0):
      with self.subTest(v=v):
        recs = lockstep(case4(v))
        for arm in ("broad", "narrow"):
          self.assertGreater(sum(recs[arm].withheld), 0, f"{arm}: the gate withheld brake demand at {v} m/s")
        self.assertTrue(differing(recs, "sent")["broad"], "activity: the wire differs where the gate acted")
        self.assertEqual({"broad": [], "narrow": []}, differing(recs, "hold", until=66),
                         "the light foot never alters a hold layer's state in the band")
        self.assertEqual([], h2(recs))
        self.assertEqual([], pressed_while_holding(recs))

  def test_below_the_moving_speed_the_gate_never_acts(self):
    for v in (0.0, 0.1, 0.25, 0.29):
      with self.subTest(v=v):
        recs = lockstep(case4(v))
        self.assertFalse(any(recs["broad"].pressed) or any(recs["narrow"].pressed))
        self.assertEqual({"broad": [], "narrow": []}, differing(recs, "sent"))


class TestTheRule(unittest.TestCase):
  def test_no_hold_layer_reads_the_light_throttle(self):
    """source: each hold-layer watcher disarms on the driver's REAL gasPressed (its pre-0074 text) and never reads the
    gate"""
    for name in ("_ss_watch", "_sh_watch", "_eh_watch"):
      with self.subTest(watcher=name):
        src = inspect.getsource(getattr(fl.Fca11LongBrake, name))
        self.assertIn("bool(CS.out.gasPressed)", src)
        for gate in ("_driver_gas", "dt.pressed", "self.dt"):
          self.assertNotIn(gate, src, f"{name} reads the light-throttle gate ({gate})")

  def test_the_watchers_keep_their_layer_armed_while_the_gate_acts(self):
    """behaviour: with the gate acting (`pressed`) and the standstill flag up, each watcher keeps its layer armed (the
    0070 floor latches on the stop demand) exactly as with no foot; the driver's real gas still disarms each one"""
    for name, flags in (("_ss_watch", ("_ss_armed",)), ("_sh_watch", ("_sh_armed",)),
                        ("_eh_watch", ("_eh_armed", "_eh_latched"))):
      for pressed, gas, want in ((False, False, True), (True, False, True), (True, True, False), (False, True, False)):
        with self.subTest(watcher=name, pressed=pressed, gas=gas):
          b = _brake("1")
          setattr(b, flags[0], True)
          b.dt.pressed = pressed
          b._planner_ask = -1.0
          getattr(b, name)(_CS(v_ego=0.0, standstill=True, gas=gas), -1.0)
          self.assertEqual([want] * len(flags), [getattr(b, n) for n in flags])

  def test_hold_applies(self):
    cs = SimpleNamespace(out=SimpleNamespace(standstill=False, vEgo=0.4))
    law = SimpleNamespace(**{n: False for n in HOLDING})
    self.assertFalse(dt.DriverThrottleGate._hold_applies(cs, law))
    self.assertFalse(dt.DriverThrottleGate._hold_applies(cs, None))
    cs.out.standstill = True
    self.assertTrue(dt.DriverThrottleGate._hold_applies(cs, law), "a CarState standstill")
    self.assertTrue(dt.DriverThrottleGate._hold_applies(cs, None))
    cs.out.standstill = False
    for n in HOLDING:
      with self.subTest(flag=n):
        setattr(law, n, True)
        self.assertTrue(dt.DriverThrottleGate._hold_applies(cs, law))
        setattr(law, n, False)


class TestPositiveControls(unittest.TestCase):
  """The lockstep checks must go RED on the defect: each control re-introduces one half of it in a broken copy."""

  def test_the_v2_predicate_in_the_hold_layers_is_caught(self):
    """the fix reverted in the 0070 floor's watcher: it reads the v2 predicate again (889c9c71ce's line)"""
    bad = broken(fl.Fca11LongBrake, "_eh_watch", "if go or bool(CS.out.gasPressed) or bool(CS.out.brakePressed):",
                 "if go or self._driver_gas(CS) or bool(CS.out.brakePressed):")
    with unittest.mock.patch.object(fl.Fca11LongBrake, "_eh_watch", bad):
      recs = lockstep(case1(0.4))
    self.assertTrue(differing(recs, "sent")["broad"], "CASE1 must differ from OFF with the v2 predicate")
    self.assertTrue(differing(recs, "hold")["broad"], "the floor must be disarmed by the v2 predicate")

  def test_the_gate_acting_at_a_standstill_is_caught(self):
    """the gate's standstill rule dropped (the watchers fixed): the gate acts at the standstill flag again"""
    bad = broken(dt.DriverThrottleGate, "_hold_applies", 'if bool(getattr(CS.out, "standstill", False)):', "if False:")
    with unittest.mock.patch.object(dt.DriverThrottleGate, "_hold_applies", bad):
      recs = lockstep(case2(0.4))
    self.assertTrue(differing(recs, "sent")["broad"], "CASE2 must differ from OFF when the gate acts at a standstill")
    self.assertTrue(h2(recs), "H2 must fire when the gate acts at a standstill with a hold layer armed")

  def test_the_gate_acting_on_a_latched_hold_is_caught(self):
    bad = broken(dt.DriverThrottleGate, "_hold_applies", "for n in FCA11_DT_HOLD_FLAGS", "for n in ()")
    law = SimpleNamespace(_eh_latched=True)
    cs = SimpleNamespace(out=SimpleNamespace(standstill=False))
    self.assertTrue(dt.DriverThrottleGate._hold_applies(cs, law))
    self.assertFalse(bad.__func__(cs, law) if isinstance(bad, staticmethod) else bad(cs, law))


if __name__ == "__main__":
  unittest.main()

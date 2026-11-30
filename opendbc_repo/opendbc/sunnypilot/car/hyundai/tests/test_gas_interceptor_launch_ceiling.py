"""
LAUNCH CEILING OPENING (gas_interceptor.LAUNCH_CEILING_OPEN_ENABLED, code switch; F-LAUNCH-2026-11-29).

The shipped launch ceiling (0.12 -> 0.20 over 0-5 m/s, 0.35 only by 11.2 m/s) lets the fitted pedal law express an ask of about
1.36-1.45 m/s^2 between 3 and 6 m/s, while the planner asks up to 1.7 (its e2e launch budget) + 0.25 (AccelBoostSP). On the owner's
logs (31 system launches + 49 foot launches, all STANDARD personality) the pedal sat on the ceiling for a median 76 % of the 3-6 m/s
frames and the car delivered 0.88 of what was asked there. The candidate opens the STANDARD ceiling between 2.5 and 3.5 m/s to
min(KNEE 0.23, hold_fit(v) + scale(v) * 1.7) and never lowers it; relaxed / aggressive are untouched.

These tests pin: (1) switch OFF is bit-identical to the ceiling that shipped, for every tier, on a dense grid; (2) the opened
table; (3) the bounds (never lowered, never above the knee or the 0.35 panda cap, no step, relaxed <= standard <= aggressive);
(4) that a pedal word below the old ceiling is unchanged; (5) the same on the wire, through the real CarController.apply path.
"""
import numpy as np
import pytest

from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, structs
from opendbc.sunnypilot.car import crc8_pedal, create_gas_interceptor_command
from opendbc.sunnypilot.car.hyundai import gas_interceptor as gi
from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor_personality import (
  BASE_FINGERPRINT, STD, STD_ADDR, _cmd_fields, _get_ci)

AG, ST, RE = gi.PERSONALITY_AGGRESSIVE, gi.PERSONALITY_STANDARD, gi.PERSONALITY_RELAXED
TIERS = {"relaxed": RE, "standard": ST, "aggressive": AG}
V_GRID = np.linspace(-1.0, 45.0, 4601)          # 0.01 m/s steps, past the 25 mph full-cap speed and below zero


def shipped(v: float, p: int) -> float:
  """The ceiling as it shipped, re-derived from the three anchor tables (not through get_personality_ceiling)."""
  off = gi.LOW_SPEED_MAX_GAS_V_OFFSET.get(int(p), gi.LOW_SPEED_MAX_GAS_V_OFFSET[ST])
  vals = [gi.LOW_SPEED_MAX_GAS_V[0] + off[0], gi.LOW_SPEED_MAX_GAS_V[1] + off[1], gi.LOW_SPEED_MAX_GAS_V[2]]
  return min(gi.MAX_INTERCEPTOR_GAS, float(np.interp(v, gi.LOW_SPEED_MAX_GAS_BP, vals)))


def opened(v: float) -> float:
  """What the opening aims for at v (STANDARD): the pedal that expresses the ask budget on the fitted hold, capped at the knee."""
  return min(gi.LAUNCH_CEILING_KNEE, gi.MAX_INTERCEPTOR_GAS,
             gi.get_hold_command(v, ST, hold_fit=True) + gi.get_pedal_scale(v, ST) * gi.LAUNCH_CEILING_ASK_BUDGET)


@pytest.fixture
def on(monkeypatch):
  monkeypatch.setattr(gi, "LAUNCH_CEILING_OPEN_ENABLED", True)


@pytest.fixture
def off(monkeypatch):
  monkeypatch.setattr(gi, "LAUNCH_CEILING_OPEN_ENABLED", False)


class TestConstants:
  def test_pinned(self):
    assert gi.LAUNCH_CEILING_OPEN_ENABLED is False           # shipped OFF: bit-identical to the old ceiling until enabled
    assert gi.LAUNCH_CEILING_ASK_BUDGET == 1.7               # the planner's own e2e launch cap (openpilot _A_TOTAL_MAX_V[0])
    assert gi.LAUNCH_CEILING_KNEE == 0.23
    assert (gi.LAUNCH_CEILING_V_LO, gi.LAUNCH_CEILING_V_FULL) == (2.5, 3.5)
    assert 0. < gi.LAUNCH_CEILING_KNEE < gi.MAX_INTERCEPTOR_GAS == 0.35
    assert gi.LAUNCH_CEILING_V_LO < gi.LAUNCH_CEILING_V_FULL

  def test_scope_constants_untouched(self):
    # the opening moves the PEDAL CEILING only: the rise limit, the launch ramp, the cap and the shipped anchors are the shipped ones
    assert gi.PEDAL_JERK_UP == 2.0 and gi.LAUNCH_RAMP_RATE_UP == 0.6 and gi.LAUNCH_RAMP_V_MAX == 3.0
    assert gi.LOW_SPEED_MAX_GAS_V[:2] == [0.12, 0.20] and gi.LOW_SPEED_MAX_GAS_V[2] == gi.MAX_INTERCEPTOR_GAS
    assert gi.LOW_SPEED_MAX_GAS_V_OFFSET == {RE: [-0.02, -0.03], ST: [0.00, 0.00], AG: [0.04, 0.06]}


class TestSwitchOffIsTheShippedCeiling:
  @pytest.mark.parametrize("name", sorted(TIERS))
  def test_bit_identical_every_tier(self, off, name):
    p = TIERS[name]
    for v in V_GRID:
      assert gi.get_personality_ceiling(float(v), p) == shipped(float(v), p), (name, v)

  @pytest.mark.parametrize("bad", [7, -1, 99])
  def test_unknown_personality_value_is_the_standard_row(self, off, bad):
    for v in V_GRID[::7]:
      assert gi.get_personality_ceiling(float(v), bad) == shipped(float(v), ST), (bad, v)

  def test_pedal_command_identical(self, off):
    for v in np.linspace(0., 40., 161):
      for a in np.linspace(-2., 3., 21):
        for hold_fit in (False, True):
          law = gi.get_pedal_scale(float(v), ST) * a + gi.get_hold_command(float(v), ST, hold_fit)
          assert gi.get_pedal_command(float(a), float(v), ST, hold_fit) == pytest.approx(
            float(np.clip(law, 0., shipped(float(v), ST))), abs=1e-12)


class TestOpenedTable:
  @pytest.mark.parametrize("name", ["relaxed", "aggressive"])
  def test_only_standard_is_opened(self, on, name):
    p = TIERS[name]
    for v in V_GRID:
      assert gi.get_personality_ceiling(float(v), p) == shipped(float(v), p), (name, v)

  def test_standard_pinned_values(self, on):
    # shipped below/at 2.5 m/s and from ~6.3 m/s; in between the blend to min(knee, hold_fit + scale * 1.7)
    for v, want in ((0., 0.12), (1., 0.136), (2., 0.152), (2.5, 0.16), (3.0, 0.1850), (3.5, 0.2107), (4.0, 0.2193), (4.5, 0.2280),
                    (5.0, 0.2300), (6.0, 0.2300), (6.5, 0.2364), (8., 0.2729), (11.176, 0.35)):
      assert gi.get_personality_ceiling(v, ST) == pytest.approx(want, abs=5e-4), v

  def test_acts_only_where_intended(self, on):
    changed = [float(v) for v in V_GRID if gi.get_personality_ceiling(float(v), ST) != shipped(float(v), ST)]
    assert changed and min(changed) > gi.LAUNCH_CEILING_V_LO and max(changed) < 6.3, (min(changed), max(changed))
    for v in (3.0, 3.5, 4.0, 4.5, 5.0):
      assert gi.get_personality_ceiling(v, ST) > shipped(v, ST) + 5e-3, v

  def test_expresses_the_planner_cap_and_no_more(self, on):
    # fully opened (>= V_FULL) and below where the knee binds the pedal law expresses exactly the budget on the fitted hold
    for v in np.linspace(gi.LAUNCH_CEILING_V_FULL, 4.6, 12):
      implied = (gi.get_personality_ceiling(float(v), ST) - gi.get_hold_command(float(v), ST, True)) / gi.get_pedal_scale(float(v), ST)
      assert implied == pytest.approx(gi.LAUNCH_CEILING_ASK_BUDGET, abs=1e-9), v
    # a stronger ask (1.95 = e2e cap + AccelBoost) is still clipped there, not expressed
    for v in (3.5, 4.0, 4.5):
      unclipped = gi.get_pedal_scale(v, ST) * 1.95 + gi.get_hold_command(v, ST, True)
      assert unclipped > gi.get_personality_ceiling(v, ST) + 5e-3, v                  # non-vacuous: 1.95 really is above the opened ceiling
      assert gi.get_pedal_command(1.95, v, ST, True) == pytest.approx(gi.get_personality_ceiling(v, ST), abs=1e-12)
    # from ~4.6 m/s the knee is the bound
    for v in (5.0, 5.5, 6.0):
      assert gi.get_personality_ceiling(v, ST) == pytest.approx(gi.LAUNCH_CEILING_KNEE, abs=1e-12)

  def test_blend_endpoints_exact(self, on):
    assert gi.get_personality_ceiling(gi.LAUNCH_CEILING_V_LO, ST) == shipped(gi.LAUNCH_CEILING_V_LO, ST)
    assert gi.get_personality_ceiling(gi.LAUNCH_CEILING_V_FULL, ST) == pytest.approx(opened(gi.LAUNCH_CEILING_V_FULL), abs=1e-12)


class TestBounds:
  def test_never_lowered_never_above_knee_or_cap(self, on):
    for name, p in TIERS.items():
      for v in V_GRID:
        c = gi.get_personality_ceiling(float(v), p)
        s = shipped(float(v), p)
        assert c >= s, (name, v)                                                     # never lowered
        assert c <= max(s, gi.LAUNCH_CEILING_KNEE) + 1e-12, (name, v)               # the opening never goes above the knee
        assert c <= gi.MAX_INTERCEPTOR_GAS + 1e-12, (name, v)                        # nor above the panda's 0.35 cap

  def test_continuous_and_monotone(self, on):
    vs = np.linspace(0., 25., 25001)
    c = np.array([gi.get_personality_ceiling(float(v), ST) for v in vs])
    assert np.all(np.diff(c) >= -1e-12)                                              # non-decreasing in speed
    assert np.max(np.abs(np.diff(c))) < 3e-4                                         # no step (max slope ~0.04/m/s * 0.001 m/s)

  def test_personality_order_kept(self, on):
    for v in V_GRID:
      c = [gi.get_personality_ceiling(float(v), p) for p in (RE, ST, AG)]
      assert c[0] <= c[1] + 1e-12 and c[1] <= c[2] + 1e-12, v

  def test_full_cap_by_25mph_every_personality(self, on):
    for p in (RE, ST, AG):
      assert gi.get_personality_ceiling(25. * 0.44704, p) == pytest.approx(gi.MAX_INTERCEPTOR_GAS)


class TestLawBelowTheOldCeilingIsUnchanged:
  def test_command_identical_where_the_law_not_the_ceiling_sets_it(self, monkeypatch):
    # an ask the shipped ceiling already let through gives the identical pedal command ON and OFF (fitted hold)
    n_checked = 0
    for v in np.linspace(2.0, 7.0, 51):
      for a in np.linspace(0., 2.0, 41):
        law = gi.get_pedal_scale(float(v), ST) * a + gi.get_hold_command(float(v), ST, True)
        if law <= shipped(float(v), ST):
          monkeypatch.setattr(gi, "LAUNCH_CEILING_OPEN_ENABLED", True)
          c_on = gi.get_pedal_command(float(a), float(v), ST, True)
          monkeypatch.setattr(gi, "LAUNCH_CEILING_OPEN_ENABLED", False)
          c_off = gi.get_pedal_command(float(a), float(v), ST, True)
          assert c_on == c_off, (v, a)
          n_checked += 1
    assert n_checked > 800     # non-vacuous

  def test_clipped_asks_gain_at_most_the_opening(self, monkeypatch):
    for v in (3.0, 3.5, 4.0, 4.5, 5.0, 6.0):
      monkeypatch.setattr(gi, "LAUNCH_CEILING_OPEN_ENABLED", False)
      off = gi.get_pedal_command(1.95, v, ST, True)
      monkeypatch.setattr(gi, "LAUNCH_CEILING_OPEN_ENABLED", True)
      on_ = gi.get_pedal_command(1.95, v, ST, True)
      assert off == shipped(v, ST) and on_ > off and on_ - off <= 0.037 and on_ <= gi.LAUNCH_CEILING_KNEE + 1e-12, (v, off, on_)


def _wire_word(personality: int, v_ego: float, accel: float, n: int = 400) -> int:
  """Track-A word the real CarController -> CarInterface.apply path puts on the wire after n frames of a steady request."""
  CarInterface, CP, CP_SP = _get_ci({**BASE_FINGERPRINT, **STD})
  CI = CarInterface(CP, CP_SP)
  CC = structs.CarControl()
  CC.enabled = CC.latActive = CC.longActive = True
  CC.actuators.accel = accel
  CC_SP = structs.CarControlSP()
  CC_SP.personality = personality
  t, last = 0, None
  for i in range(n):
    t += int(DT_CTRL * 1e9)
    dat = bytearray(6)
    dat[4] = i & 0xF
    dat[5] = crc8_pedal(dat[:5])
    CI.update([(t, [(STD_ADDR, bytes(dat), 0)])])
    CI.CS.out.vEgo = v_ego
    _, sends = CI.apply(CC.as_reader(), CC_SP, t)
    cmds = [d for a, d, _ in sends if a == gi.STANDARD_IDS.command_addr]
    if cmds:
      last = _cmd_fields(cmds[-1])[0]
  assert last is not None, "no pedal command frame was sent"
  return last


def _raw(frac: float) -> int:
  _, dc, _ = create_gas_interceptor_command(CANPacker(gi.GAS_INTERCEPTOR_DBC), frac, 0)
  return (dc[0] << 8) | dc[1]


class TestOnTheWire:
  """Through the real CarController: the pedal word the panda sees."""

  def test_standard_launch_word_moves_by_the_opening_and_stays_under_the_cap(self, monkeypatch):
    v = 4.0
    monkeypatch.setattr(gi, "LAUNCH_CEILING_OPEN_ENABLED", False)
    w_off = _wire_word(ST, v, 1.95)
    monkeypatch.setattr(gi, "LAUNCH_CEILING_OPEN_ENABLED", True)
    w_on = _wire_word(ST, v, 1.95)
    assert abs(w_off - _raw(shipped(v, ST))) <= 2, (w_off, _raw(shipped(v, ST)))                         # OFF = the shipped ceiling's word
    assert abs(w_on - _raw(gi.get_personality_ceiling(v, ST))) <= 2, (w_on, _raw(gi.get_personality_ceiling(v, ST)))
    assert 70 <= w_on - w_off <= 82, (w_off, w_on)                 # 0.0353 pedal = ~76 counts (the replay's max rise is 78)
    assert w_on <= _raw(gi.LAUNCH_CEILING_KNEE) + 2 and w_on < 1218                                         # under the knee, far under the panda's cap

  def test_a_request_the_old_ceiling_allowed_is_the_same_word(self, monkeypatch):
    for v, a in ((4.0, 0.8), (4.0, 1.0), (5.0, 0.6), (3.0, 1.0)):
      monkeypatch.setattr(gi, "LAUNCH_CEILING_OPEN_ENABLED", False)
      w_off = _wire_word(ST, v, a)
      monkeypatch.setattr(gi, "LAUNCH_CEILING_OPEN_ENABLED", True)
      w_on = _wire_word(ST, v, a)
      assert w_on == w_off, (v, a, w_off, w_on)

  @pytest.mark.parametrize("p", [RE, AG])
  def test_relaxed_and_aggressive_words_unchanged(self, monkeypatch, p):
    for v in (3.0, 4.0, 5.0):
      monkeypatch.setattr(gi, "LAUNCH_CEILING_OPEN_ENABLED", False)
      w_off = _wire_word(p, v, 1.95)
      monkeypatch.setattr(gi, "LAUNCH_CEILING_OPEN_ENABLED", True)
      w_on = _wire_word(p, v, 1.95)
      assert w_on == w_off, (p, v)

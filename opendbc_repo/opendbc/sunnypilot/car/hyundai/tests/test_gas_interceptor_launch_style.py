"""The car side of a launch by LongitudinalPersonality (0100), and lane launch-style (2026-12-21): the launch pedal ceiling behind the
relayed planner latch.

Pins: one row per personality (LAUNCH_BY_PERSONALITY: the ramp 0039, the fast brake release 0058, the latch's ceiling 0076) that says
what the car did before the switches went, each value really read from the row; no switch file; style weight 0 = the shipped get_personality_ceiling / pedal law bit for bit; the envelope (0.15 .. 0.23, then the
shipped value at 8 m/s), never below shipped, never above MAX_INTERCEPTOR_GAS, STANDARD tier only; the car latch (arm only on a
RISING planner flag at rest with standard / NORMAL / no pedal / wheel speeds present, its own hard
timeout, soft ends blend the ceiling down over CAR_BLEND_S, hard ends drop it at once, wheel slip ends it, no re-arm without
a falling edge); through the real controller: a personality without a ceiling == the shipped controller frame for frame whatever the
flag says, ON never lowers the pedal, never changes a 0x38D frame, and arms the row-173 rise-lag bypass while it holds.
"""
import os
import random
from unittest import mock

import pytest

from opendbc.car import structs
from opendbc.sunnypilot.car.hyundai import gas_interceptor as gi
from opendbc.sunnypilot.car.hyundai import launch_style as lsc

STD, AGG, REL = gi.PERSONALITY_STANDARD, gi.PERSONALITY_AGGRESSIVE, gi.PERSONALITY_RELAXED


# --- a launch by personality (0100) ----------------------------------------------------------------------------------------------
def test_the_launch_table_is_what_the_car_did_before():
  """0039's rate and 0058's release were the same for every personality, 0076's ceiling standard's alone"""
  assert lsc.LAUNCH_BY_PERSONALITY == {AGG: (0.6, True, None), STD: (0.6, True, [0.15, 0.20, 0.22, 0.23, 0.23]), REL: (0.6, True, None)}
  assert [lsc.get_launch(p) for p in (AGG, STD, REL)] == list(lsc.LAUNCH_BY_PERSONALITY.values())
  for unknown in (3, 7, -1, None, "x"):
    assert lsc.get_launch(unknown) == (0.6, True, None)           # standard's ramp and release, never its latch


def _row(p, **kw):
  return mock.patch.dict(lsc.LAUNCH_BY_PERSONALITY, {p: lsc.LAUNCH_BY_PERSONALITY[p]._replace(**kw)})


@pytest.mark.parametrize("tuned", [AGG, STD, REL])
def test_the_ramp_rate_is_read_from_the_personalitys_row(tuned):
  """from rest, asked for more than the ceiling: 40 frames (0.4 s) at the row's rate, and only that personality changes"""
  def climb(p):
    g = 0.
    for _ in range(5):
      g = gi.get_law_pedal(g, False, False, 1.5, 1.5, 0.0, p, False, 0., False, True, True)
    return g
  before = {p: climb(p) for p in (AGG, STD, REL)}
  assert before == {p: pytest.approx(5 * 0.6 * 0.01) for p in before}
  with _row(tuned, ramp_rate=0.3):
    after = {p: climb(p) for p in before}
  assert after == {p: pytest.approx(5 * (0.3 if p == tuned else 0.6) * 0.01) for p in before}


@pytest.mark.parametrize("tuned", [AGG, STD, REL])
def test_a_ceiling_in_the_row_is_what_makes_a_personality_latch(tuned):
  with _row(STD, ceiling=None), _row(tuned, ceiling=[0.2, 0.21, 0.22, 0.23, 0.24]):
    for p in (AGG, STD, REL):
      c = lsc.LaunchStyleCar()
      _step(c, 0, flag=False)
      assert _step(c, 1, flag=True, p=p) == float(p == tuned)
      raised = gi.get_personality_ceiling(0.0, p, 1.)
      assert raised == (pytest.approx(max(0.2, gi._personality_ceiling(0.0, p))) if p == tuned else gi._personality_ceiling(0.0, p))
      assert gi.get_personality_ceiling(8.0, p, 1.) == gi._personality_ceiling(8.0, p)      # each tier ends on its own shipped ceiling


def test_the_retired_switch_files_change_nothing(tmp_path, monkeypatch):
  s = _launch()
  want = _drive(_controller(tmp_path, True), s)
  assert any(x[3] == 1. for x in want) and any(x[4] for x in want)      # the ceiling and the bypass
  real, asked = os.path.exists, []
  for there in (False, True):
    monkeypatch.setattr(os.path, "exists", lambda p, there=there: asked.append(str(p)) or (there and str(p).startswith("/data/launch_")) or real(p))
    assert _drive(_controller(tmp_path, None), s) == want                # the controller as the car builds it
  assert not [p for p in asked if p.startswith("/data/launch_")]


# --- the ceiling ---------------------------------------------------------------------------------------------------------------
def test_constants_are_pinned():
  assert lsc.STYLE_CEIL_BP == [0., 0.5, 1.5, 3., 6., 8.]
  assert lsc.STYLE_CEIL_V == [0.15, 0.20, 0.22, 0.23, 0.23]
  assert lsc.CAR_TIMEOUT_S == 5.0 and lsc.CAR_BLEND_S == 1.0 and lsc.CAR_V_END == 8.0 and lsc.CAR_SLIP_MPS == 1.5
  assert lsc.CAR_FLAG_HARD_S == 3.9                      # review S1: younger flag drops are planner aborts (HARD)
  assert {"flag_abort", "esp"} <= lsc._HARD and "flag_off" not in lsc._HARD
  assert gi.get_personality_ceiling(lsc.CAR_V_END, STD, 1.) == gi._personality_ceiling(8.0, STD)


def test_weight_zero_is_the_shipped_ceiling_bit_for_bit():
  for p in (AGG, STD, REL, 3, 7):
    for k in range(0, 4001):
      v = k * 0.01
      assert gi.get_personality_ceiling(v, p) == gi.get_personality_ceiling(v, p, 0.) == gi._personality_ceiling(v, p)


@pytest.mark.parametrize("v,want", [(0.0, 0.15), (0.5, 0.20), (1.5, 0.22), (3.0, 0.23), (6.0, 0.23)])
def test_envelope_nodes_at_full_weight(v, want):
  assert gi.get_personality_ceiling(v, STD, 1.) == pytest.approx(max(want, gi._personality_ceiling(v, STD)))


def test_raised_ceiling_bounds():
  for k in range(0, 4001):
    v = k * 0.01
    s = gi._personality_ceiling(v, STD)
    for w in (0.25, 0.5, 1.0):
      c = gi.get_personality_ceiling(v, STD, w)
      assert s <= c <= gi.MAX_INTERCEPTOR_GAS
      if v >= 8.0:
        assert c == s                                       # identical from 8 m/s up
    if v < 8.0:
      assert gi.get_personality_ceiling(v, STD, 1.) <= 0.2729   # below 8 m/s the envelope tops out at shipped(8 m/s)
  # the raise at ~4 m/s (the consult's '0.23 -> shipped, ~90 raw' step) is what the soft-end blend walks down
  assert gi.get_personality_ceiling(4.0, STD, 1.) - gi._personality_ceiling(4.0, STD) == pytest.approx(0.23 - 0.184, abs=1e-6)


@pytest.mark.parametrize("p", [AGG, REL, 3])
def test_other_tiers_are_never_raised(p):
  for k in range(0, 1000):
    v = k * 0.01
    assert gi.get_personality_ceiling(v, p, 1.) == gi._personality_ceiling(v, p)


def test_pedal_law_weight_zero_is_shipped_bit_for_bit():
  rng = random.Random(5)
  for _ in range(20000):
    a, v = rng.uniform(-3, 3), rng.uniform(0, 35)
    for hf in (False, True):
      assert gi.get_pedal_command(a, v, STD, hf) == gi.get_pedal_command(a, v, STD, hf, 0.)
      assert gi.get_delivery_pedal_command(a, v, STD, hf) == gi.get_delivery_pedal_command(a, v, STD, hf, 0.)


# --- the car latch (pure) ---------------------------------------------------------------------------------------------------------
def _latch(on=True):
  return lsc.LaunchStyleCar(on=on)


def _step(c, f, flag=True, active=True, p=STD, mode=1, v=0.0, gas=False, brake=False, wmin=None, wmax=None, esp=False):
  wmin = v * 3.6 if wmin is None else wmin
  wmax = v * 3.6 if wmax is None else wmax
  return c.update(f, flag, active, p, mode, v, gas, brake, wmin, wmax, esp=esp)


def test_built_off_is_off():
  c = lsc.LaunchStyleCar(on=False)
  for f in range(50):
    assert c.update(f, f > 2, True, STD, 1, 0.0, False, False, 0.0, 0.0) == 0.
  assert c.latch is False and c.arms == 0


def test_the_car_builds_it_on():
  assert lsc.LaunchStyleCar().on is True


def test_arms_on_a_rising_flag_only():
  c = _latch()
  assert _step(c, 0, flag=True) == 0.          # True at controller start is not a rising edge
  assert _step(c, 1, flag=False) == 0.
  assert _step(c, 2, flag=True) == 1. and c.latch and c.arms == 1


@pytest.mark.parametrize("kw", [dict(active=False), dict(p=AGG), dict(p=REL), dict(mode=0), dict(mode=3), dict(v=0.51),
                                dict(gas=True), dict(brake=True), dict(wmin=None, wmax=float("nan")),
                                dict(wmin=0.0, wmax=6.0), dict(esp=True)])
def test_each_car_gate_blocks_the_arm(kw):
  c = _latch()
  _step(c, 0, flag=False)
  if "wmax" in kw and kw["wmax"] != kw["wmax"]:
    w = c.update(1, True, True, STD, 1, 0.0, False, False, None, None)
  else:
    w = _step(c, 1, flag=True, **kw)
  assert w == 0. and not c.latch, kw


def test_hard_timeout_with_a_stuck_flag_and_no_rearm_without_a_falling_edge():
  c = _latch()
  _step(c, 0, flag=False)
  ws = [_step(c, f, flag=True, v=min(7.0, 0.01 * f)) for f in range(1, 1200)]
  n_full = sum(1 for w in ws if w == 1.)
  assert n_full == int(lsc.CAR_TIMEOUT_S / 0.01)          # 5.0 s of full weight, then the blend
  assert c.exit_reason == "timeout" and c.arms == 1
  assert ws[-1] == 0.


def test_soft_end_blends_down_over_one_second():
  # the planner's SCHEDULED end: its flag falls one planner frame after tau 4.0 s at the earliest (car age ~4.05 s)
  c = _latch()
  _step(c, 0, flag=False)
  assert _step(c, 1, flag=True, v=0.0) == 1.                # armed at rest (car age 0 on frame 1)
  for f in range(2, 406):
    assert _step(c, f, flag=True, v=2.0) == 1.
  ws = [_step(c, f, flag=False, v=2.0) for f in range(406, 565)]
  assert c.exit_reason == "flag_off"
  assert all(0 <= ws[k - 1] - ws[k] <= 0.01 + 1e-12 for k in range(1, len(ws)))
  assert ws[0] == pytest.approx(0.99) and ws[99] == 0.


@pytest.mark.parametrize("age_frames,hard", [(1, True), (100, True), (245, True), (389, True), (390, False), (405, False),
                                             (480, False)])
def test_flag_drop_on_a_young_latch_is_a_hard_end(age_frames, hard):
  """review S1: the relay is one Bool, but the planner's scheduled end cannot drop the flag before 4.0 s, so a drop on a
  car latch younger than CAR_FLAG_HARD_S (3.9 s) is a planner ABORT: the raise goes on the same frame. Older = the
  scheduled end: the consult's 1 s blend is kept."""
  c = _latch()
  _step(c, 0, flag=False)
  assert _step(c, 1, flag=True, v=0.0) == 1.
  for f in range(2, 1 + age_frames):
    assert _step(c, f, flag=True, v=3.0) == 1.
  w = _step(c, 1 + age_frames, flag=False, v=3.0)            # car age = age_frames * 10 ms on this frame
  assert not c.latch
  if hard:
    assert w == 0. and c.exit_reason == "flag_abort"
  else:
    assert w == pytest.approx(0.99) and c.exit_reason == "flag_off"


def test_young_flag_drop_then_a_new_rising_edge_rearms_only_at_rest():
  c = _latch()
  _step(c, 0, flag=False)
  _step(c, 1, flag=True, v=0.0)
  assert _step(c, 2, flag=False, v=0.3) == 0. and c.exit_reason == "flag_abort"
  assert _step(c, 3, flag=True, v=0.3) == 1. and c.arms == 2    # a flicker at rest may re-arm (inside the 0.20 envelope)
  assert _step(c, 4, flag=False, v=0.6) == 0.
  assert _step(c, 5, flag=True, v=0.6) == 0. and c.arms == 2    # not while moving


@pytest.mark.parametrize("kw,reason", [(dict(active=False), "long_off"), (dict(gas=True), "gas"), (dict(brake=True), "brake"),
                                       (dict(wmin=10.0, wmax=16.0), "slip"), (dict(esp=True), "esp"),
                                       (dict(flag=False), "flag_abort")])
def test_hard_ends_drop_the_weight_at_once(kw, reason):
  c = _latch()
  _step(c, 0, flag=False)
  assert _step(c, 1, flag=True, v=0.0) == 1.                # armed at rest
  for f in range(2, 50):
    assert _step(c, f, flag=True, v=3.0) == 1.
  assert _step(c, 50, **{**dict(flag=True, v=3.0), **kw}) == 0.
  assert c.exit_reason == reason and not c.latch


def test_slip_threshold():
  c = _latch()
  _step(c, 0, flag=False)
  _step(c, 1, flag=True, v=0.0)
  assert _step(c, 2, flag=True, v=3.0, wmin=10.8, wmax=10.8 + 1.5 * 3.6 - 0.01) == 1.   # just under 1.5 m/s
  assert _step(c, 3, flag=True, v=3.0, wmin=10.8, wmax=10.8 + 1.5 * 3.6 + 0.05) == 0.   # just over


def test_speed_and_mode_ends_are_soft():
  for kw, reason in ((dict(v=8.0), "v_end"), (dict(mode=3), "mode"), (dict(p=AGG), "mode")):
    c = _latch()
    _step(c, 0, flag=False)
    _step(c, 1, flag=True, v=0.0)
    w = _step(c, 2, flag=True, **{**dict(v=4.0), **kw})
    assert c.exit_reason == reason and w == pytest.approx(0.99)


def test_events_are_bounded():
  c = _latch()
  for f in range(2000):
    _step(c, f, flag=(f // 3) % 2 == 0, v=0.0)
  assert len(c.events) <= 16


# --- through the real controller ---------------------------------------------------------------------------------------------------
def _controller(tmp_path, on, fca11="0"):
  """on: True / False = the launch latch built so, None = as the controller builds it"""
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _get_ci_fca11
  CarInterface, CP, CP_SP = _get_ci_fca11(fca11)
  CI = CarInterface(CP, CP_SP)
  CI.CC.gas_rise_lag = True                                     # the car runs HyundaiGasRiseLag = 1
  CI.CC.hold_fit = True                                         # ... and HyundaiPedalHoldFit = 1
  if on is not None:
    CI.CC.launch_style = lsc.LaunchStyleCar(on=on)
  assert CI.CC.launch_style.on is (on is not False)
  return CI


def _drive(CI, seq, personality=STD, mode=1, esp_at=None):
  """seq: (accel, vEgo, gas, brake, flag). Returns per frame: pedal word, 0x38D payloads, published gas, style w, lag latch.
  esp_at: CS.out.espActive is True from that frame on."""
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _Fca11CS, _fca11_cam_frame
  cs = _Fca11CS(cam=(0, _fca11_cam_frame()))
  out = []
  for f, (accel, v, gas, brake, flag) in enumerate(seq):
    cc = structs.CarControl()
    cc.enabled = cc.latActive = cc.longActive = True
    cc.actuators.accel = accel
    cs.out.vEgo = v
    cs.out.gasPressed = gas
    cs.out.brakePressed = brake
    cs.out.espActive = esp_at is not None and f >= esp_at
    cs.fca11_wheel_min_kph = cs.fca11_wheel_max_kph = v * 3.6
    sends = CI.CC.create_gas_command(cc.as_reader(), cs, f, 0, personality, mode, flag)
    d = [bytes(dat) for addr, dat, _ in sends if addr in (0x200, 0x700)]
    b = tuple(bytes(dat) for addr, dat, _ in sends if addr == 0x38D)
    out.append(((d[0][0] << 8) | d[0][1] if d else None, b, float(CI.CC.gas), float(CI.CC.launch_style.w),
                bool(CI.CC._lag_launch)))
  return out


def _launch(n=600, a_veh=2.0, ask_max=2.0, hold=40, flag_at=5, flag_off_at=None):
  seq, v = [], 0.0
  for k in range(n):
    ask = min(ask_max, 0.25 + 3.0 * k * 0.01)
    if k >= hold:
      v += a_veh * 0.01
    flag = flag_at <= k and (flag_off_at is None or k < flag_off_at)
    seq.append((ask, v, False, False, flag))
  return seq


def test_built_off_is_the_shipped_controller_whatever_the_flag_says(tmp_path):
  rng = random.Random(11)
  seqs = [_launch(), _launch(flag_off_at=300)]
  for _ in range(4):
    v, s = 0.0, []
    for _k in range(800):
      v = max(0.0, v + rng.uniform(-0.03, 0.05))
      s.append((rng.uniform(-0.6, 2.0), v, rng.random() < 0.01, rng.random() < 0.005, rng.random() < 0.5))
    seqs.append(s)
  for s in seqs:
    a = _drive(_controller(tmp_path, False), s)
    b = _drive(_controller(tmp_path, False), [x[:4] + (False,) for x in s])
    assert [x[:3] for x in a] == [x[:3] for x in b]
    assert all(x[3] == 0. for x in a)


def test_on_raises_the_launch_pedal_never_lowers_it_and_never_touches_0x38d(tmp_path):
  s = _launch()
  off = _drive(_controller(tmp_path, False), s)
  on = _drive(_controller(tmp_path, True), s)
  assert [x[1] for x in on] == [x[1] for x in off]                 # brake frames identical
  assert all(x[2] >= y[2] - 1e-12 for x, y in zip(on, off))       # pedal never below OFF
  assert any(x[2] > y[2] + 0.01 for x, y in zip(on, off))         # and higher somewhere in the launch
  for (pw, _b, g, w, _l), (accel, v, *_r) in zip(on, s):
    # the controller's CarState carries vEgo as float32: compare at 1e-6
    assert g <= gi.get_personality_ceiling(v, STD, w) + 1e-6 and g <= gi.MAX_INTERCEPTOR_GAS


def test_on_but_flag_never_rises_is_off(tmp_path):
  s = [x[:4] + (False,) for x in _launch()]
  off = _drive(_controller(tmp_path, False), s)
  on = _drive(_controller(tmp_path, True), s)
  assert [x[:3] for x in on] == [x[:3] for x in off]


@pytest.mark.parametrize("p,mode", [(AGG, 1), (REL, 1), (STD, 3), (STD, 2), (STD, 0)])
def test_on_other_tiers_and_modes_are_unchanged(tmp_path, p, mode):
  s = _launch()
  off = _drive(_controller(tmp_path, False), s, p, mode)
  on = _drive(_controller(tmp_path, True), s, p, mode)
  assert [x[:3] for x in on] == [x[:3] for x in off]


def test_on_the_style_latch_arms_the_rise_lag_bypass(tmp_path):
  s = _launch()
  on = _drive(_controller(tmp_path, True), s)
  off = _drive(_controller(tmp_path, False), s)
  assert any(x[4] for x in on)                       # the bypass latched during the style latch
  assert not any(x[4] for x in off)                  # no style latch, no bypass


def test_on_flag_drop_blends_the_ceiling(tmp_path):
  # the scheduled end: the car arms on frame 5, the flag falls at car age 4.05 s (the earliest the planner's tail allows)
  s = _launch(n=700, flag_off_at=410)
  on = _drive(_controller(tmp_path, True), s)
  ws = [x[3] for x in on]
  k = 410
  assert ws[k - 1] == 1. and 0.98 < ws[k] < 1.
  assert all(0 <= ws[i - 1] - ws[i] <= 0.01 + 1e-12 for i in range(k, k + 120))


def _shipped_ok(rows, seq, k0, k1):
  """published gas <= the SHIPPED standard ceiling (style weight 0) on frames k0..k1-1 (float32 vEgo: 1e-6)."""
  return all(rows[k][2] <= gi.get_personality_ceiling(seq[k][1], STD) + 1e-6 for k in range(k0, k1))


def test_on_early_flag_drop_takes_the_raise_away_on_the_same_frame(tmp_path):
  """review S1: a planner ABORT (flag drop at car age 2.45 s) is a HARD end - no 1 s blend above the shipped ceiling."""
  s = _launch(n=700, flag_off_at=250)
  CI = _controller(tmp_path, True)
  on = _drive(CI, s)
  ws = [x[3] for x in on]
  assert ws[249] == 1. and ws[250] == 0. and all(w == 0. for w in ws[250:])
  assert CI.CC.launch_style.exit_reason == "flag_abort"
  assert any(on[k][2] > gi.get_personality_ceiling(s[k][1], STD) + 0.005 for k in range(100, 250))   # it was raised
  assert _shipped_ok(on, s, 250, 700)                                                                # and is not now


def test_on_esp_active_ends_the_latch_hard(tmp_path):
  """review S1: CS.out.espActive (TCS11 ABS_ACT) is a HARD car end, read by the real create_gas_command."""
  s = _launch(n=500)
  CI = _controller(tmp_path, True)
  on = _drive(CI, s, esp_at=200)
  ws = [x[3] for x in on]
  assert ws[199] == 1. and ws[200] == 0. and all(w == 0. for w in ws[200:])
  assert CI.CC.launch_style.exit_reason == "esp"
  assert _shipped_ok(on, s, 200, 500)
  # ESC already active at the rising edge: never arms
  CI2 = _controller(tmp_path, True)
  on2 = _drive(CI2, s, esp_at=0)
  assert all(x[3] == 0. for x in on2) and CI2.CC.launch_style.arms == 0

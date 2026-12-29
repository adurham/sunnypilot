"""lane LAUNCH (2026-12-07): the launch rise-lag bypass (0100: armed by the launch-style latch only).

With HyundaiGasRiseLag on, the rise-only lag (0042-Z, tau 0.45 s) holds the pedal-path ask under the planner's ask from the moment
the car rolls (it is re-seeded only at v <= GAS_RISE_LAG_RESET_V). The bypass keeps it re-seeded (no lag) from a launch at rest
until LAUNCH_LAG_BYPASS_V_MAX, the ask is <= 0, the ask FALLS by more than LAUNCH_LAG_BYPASS_FALL_EPS in one frame (a slower, smooth
ease does not end it), a driver pedal, or longitudinal off. These tests pin:
  * the latch (pure function): arms only at rest with a positive ask, holds below V_MAX through a rising ask, clears on every exit
    (including a one-frame fall > FALL_EPS once rolling), never arms rolling;
  * through the real controller: latch down == the shipped controller frame for frame (pedal AND brake words), row 173's old
    switch file is ignored; ON never commands
    less pedal than OFF, never more than the unlagged law of the same ask, never touches a 0x38D frame, and changes nothing on a
    rolling re-engagement, a fall, or a pedal frame;
  * lane FU2 (sign-off 16 SF1): a SLOW ease through 0 (every fall < FALL_EPS) ends the latch exactly at ask <= 0 and it never
    re-arms while rolling - the ask <= 0 exit on its own, through the latch and through the controller;
  * lane FU2 (sign-off 16 SF2): the LIVE latch through the controller's own wiring: the latch dropping mid-launch ends the bypass
    on that frame with the pedal between OFF and ON and no step; the latch rising while rolling never arms it;
  * lane FU2 (sign-off 16 SF3): the event log (carlog INFO lines): one start line, one line per latch change, one arm and
    one end line (with the latch's own exit reason) per bypass window, at most one arm/end line per LAUNCH_LAG_BYPASS_LOG_MIN_FRAMES
    under any input, silent with the latch down, and a raising logger changes no output frame.
"""
import logging
import os
import random
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.sunnypilot.car.hyundai import gas_interceptor as gi

L = gi.launch_lag_bypass_latch
VMAX = gi.LAUNCH_LAG_BYPASS_V_MAX
VR = gi.GAS_RISE_LAG_RESET_V


# --- constants -------------------------------------------------------------------------------------------------------------
def test_constants_are_pinned():
  assert VMAX == 6.0
  assert VR == 0.2
  assert gi.LAUNCH_LAG_BYPASS_FALL_EPS == 0.005
  assert gi.GAS_RISE_LAG_TAU_S == 0.45          # the lag the bypass removes is the shipped one


# --- the latch: L(prev, enabled, active, ask, ask_prev, v, gas, brake) ---------------------------------------------------------
def test_latch_switch_off_is_always_false():
  rng = random.Random(1)
  for _ in range(20000):
    assert L(rng.random() < 0.5, False, rng.random() < 0.9, rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-1, 40),
             rng.random() < 0.1, rng.random() < 0.1) is False


def test_latch_arms_only_at_rest_with_a_positive_ask():
  assert L(False, True, True, 0.5, 0.4, 0.0, False, False) is True
  assert L(False, True, True, 0.01, 0.0, VR, False, False) is True          # at the re-seed speed itself
  assert L(False, True, True, 0.5, 0.4, VR + 0.01, False, False) is False  # rolling: never arms
  assert L(False, True, True, 0.0, 0.0, 0.0, False, False) is False        # zero ask is not a launch
  assert L(False, True, True, -0.3, -0.3, 0.0, False, False) is False      # a hold is not a launch
  assert L(False, True, True, 0.3, 0.9, 0.0, False, False) is True         # a dip AT REST re-arms (the lag is re-seeded there anyway)


def test_latch_holds_through_a_rising_or_flat_ask_below_vmax_and_ends_at_vmax():
  assert L(True, True, True, 1.2, 1.1, 3.0, False, False) is True
  assert L(True, True, True, 1.2, 1.2, 3.0, False, False) is True          # flat (between plan frames)
  assert L(True, True, True, 1.2, 1.2 + 0.0049, 3.0, False, False) is True # inside the fall tolerance
  assert L(True, True, True, 1.2, 1.1, VMAX - 1e-6, False, False) is True
  assert L(True, True, True, 1.2, 1.1, VMAX, False, False) is False
  assert L(True, True, True, 1.2, 1.1, 30.0, False, False) is False


def test_latch_a_falling_ask_ends_it_once_rolling():
  assert L(True, True, True, 1.0, 1.2, 2.0, False, False) is False         # eased (NoClose / MPC / model): ended
  assert L(True, True, True, 1.2, 1.2 + 0.0051, 2.0, False, False) is False


@pytest.mark.parametrize("kw", [dict(active=False), dict(gas=True), dict(brake=True), dict(ask=0.0), dict(ask=-0.5),
                                dict(enabled=False)])
def test_latch_clears_on_every_exit(kw):
  assert L(True, bool(kw.get("enabled", True)), bool(kw.get("active", True)), float(kw.get("ask", 1.0)), 0.9, 2.0,
           bool(kw.get("gas", False)), bool(kw.get("brake", False))) is False


def test_latch_rolling_reengagement_never_arms():
  prev = False
  v = 2.0
  ask_prev = 0.2
  for k in range(500):
    v += 0.012
    ask = 0.2 + 0.004 * k
    prev = L(prev, True, True, ask, ask_prev, v, False, False)
    ask_prev = ask
    assert prev is False


def test_latch_after_an_exit_needs_rest_again():
  assert L(True, True, True, -0.1, 0.5, 2.0, False, False) is False        # the ask went to a lift: cleared
  assert L(False, True, True, 1.0, -0.1, 2.0, False, False) is False       # positive again while rolling: stays off
  assert L(True, True, True, 0.8, 0.9, 2.0, False, False) is False         # eased while rolling: cleared
  assert L(False, True, True, 1.5, 0.8, 2.5, False, False) is False        # rising again while rolling: stays off


@pytest.mark.parametrize("ask,ask_prev,v", [(float("nan"), 0.0, 0.0), (1.0, 0.5, float("nan")), (None, 0.0, 0.0), (1.0, 0.5, None),
                                            ("x", 0.0, 0.0), (1.0, "x", 0.0)])
def test_latch_non_finite_or_bad_inputs_are_false(ask, ask_prev, v):
  assert L(True, True, True, ask, ask_prev, v, False, False) is False


def test_latch_non_finite_previous_ask_is_no_fall():
  assert L(True, True, True, 1.0, float("nan"), 2.0, False, False) is True


# --- the switch (0100): the launch-style car latch, nothing else ------------------------------------------------------------------
def _style(latch):
  """A launch-style latch in a given state. on=False: its own step and its ceiling raise never run, only the bypass sees it."""
  return SimpleNamespace(on=False, latch=bool(latch), w=0.)


def test_the_retired_switch_file_is_ignored(monkeypatch):
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _get_ci_fca11
  real, asked = os.path.exists, []
  monkeypatch.setattr(os.path, "exists", lambda p: asked.append(str(p)) or str(p) == "/data/launch_lag_bypass_on" or real(p))
  CarInterface, CP, CP_SP = _get_ci_fca11("0")
  CI = CarInterface(CP, CP_SP)
  CI.CC.gas_rise_lag = True
  assert not any(x[3] for x in _drive(CI, _launch()))     # a launch the planner's latch is not in: the deployed lag
  assert "/data/launch_lag_bypass_on" not in asked        # nothing even looks for it


def _bypass(CI, frames, v=0.0, ask=0.5, active=True, flag=None, wheels=0.0):
  """The bypass latch per frame at a constant speed and ask; flag(f) = the planner's relayed launch flag."""
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _Fca11CS, _fca11_cam_frame
  cs, out = _Fca11CS(cam=(0, _fca11_cam_frame())), []
  cs.out.vEgo, cs.fca11_wheel_min_kph, cs.fca11_wheel_max_kph = v, wheels, wheels
  for f in range(frames):
    cc = structs.CarControl()
    cc.enabled = cc.latActive = True
    cc.longActive = active
    cc.actuators.accel = ask
    CI.CC.create_gas_command(cc.as_reader(), cs, f, 0, gi.PERSONALITY_STANDARD, 1, bool(flag and flag(f)))
    out.append(bool(CI.CC._lag_launch))
  return out


def test_flag_never_up_is_off(tmp_path):
  CI = _controller(tmp_path, "off")
  assert not any(_bypass(CI, 400)) and CI.CC.launch_style.arms == 0


def test_flag_up_at_rest_arms_it(tmp_path):
  CI = _controller(tmp_path, "off")                                       # the controller's own latch, armed by the planner's flag
  assert _bypass(CI, 50, flag=lambda f: f >= 5) == [False] * 5 + [True] * 45


def test_flag_is_read_on_every_frame(tmp_path):
  CI = _controller(tmp_path, "off")                                       # no 2 s cadence as the file had: up and down on that frame
  assert _bypass(CI, 40, flag=lambda f: 5 <= f < 17 or f >= 30) == [False] * 5 + [True] * 12 + [False] * 13 + [True] * 10


def test_flag_vetoed_latch_is_inert(tmp_path):
  for kw in (dict(active=False), dict(wheels=None)):                      # long off / no wheel speeds: the car latch refuses the flag
    CI = _controller(tmp_path, "off")
    assert not any(_bypass(CI, 50, flag=lambda f: f >= 5, **kw)) and CI.CC.launch_style.arms == 0


def test_flag_never_raises(tmp_path, monkeypatch):
  """an error in the car latch: no exception, no launch, the shipped ceiling and lag for the rest of the drive"""
  CI, ref = _controller(tmp_path, "off"), _controller(tmp_path, "off")
  monkeypatch.setattr(CI.CC.launch_style, "update", lambda *a, **k: 1 / 0)
  assert not any(_bypass(CI, 100, flag=lambda f: f >= 5))
  assert (CI.CC.launch_style.on, CI.CC.launch_style.latch, CI.CC.launch_style.w) == (False, False, 0.)
  _bypass(ref, 100)
  assert CI.CC.gas == ref.CC.gas > 0.


def test_the_latch_read_is_the_controllers_own(tmp_path):
  a, b = _controller(tmp_path, "off"), _controller(tmp_path, "off")
  assert a.CC.launch_style is not b.CC.launch_style
  a.CC.launch_style = _style(True)
  assert all(_bypass(a, 20)) and not any(_bypass(b, 20))


# --- through the real controller -----------------------------------------------------------------------------------------------
def _controller(tmp_path, mode, fca11="0"):
  """mode: 'off' = the launch-style latch down (the shipped law), 'on' = the latch up, 'nolag' = HyundaiGasRiseLag off (the
  unlagged law of the same ask)."""
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _get_ci_fca11
  CarInterface, CP, CP_SP = _get_ci_fca11(fca11)
  CI = CarInterface(CP, CP_SP)
  CI.CC.gas_rise_lag = mode != "nolag"
  CI.CC.hold_fit = True                                         # the car runs HyundaiPedalHoldFit = 1
  if mode == "on":
    CI.CC.launch_style = _style(True)
  return CI


def _drive(CI, seq):
  """seq: (accel, vEgo, gas, brake). Returns per frame: pedal word (None on non-send frames), 0x38D payloads, gas_ask, latch."""
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _Fca11CS, _fca11_cam_frame
  cs = _Fca11CS(cam=(0, _fca11_cam_frame()))
  out = []
  for f, (accel, v, gas, brake) in enumerate(seq):
    cc = structs.CarControl()
    cc.enabled = cc.latActive = cc.longActive = True
    cc.actuators.accel = accel
    cs.out.vEgo = v
    cs.out.gasPressed = gas
    cs.out.brakePressed = brake
    sends = CI.CC.create_gas_command(cc.as_reader(), cs, f, 0)
    d = [bytes(dat) for addr, dat, _ in sends if addr in (0x200, 0x700)]
    b = tuple(bytes(dat) for addr, dat, _ in sends if addr == 0x38D)
    out.append(((d[0][0] << 8) | d[0][1] if d else None, b, float(CI.CC.gas_ask), bool(getattr(CI.CC, "_lag_launch", False)),
                float(CI.CC.gas)))
  return out


def _launch(v0=0.0, n=500, a_veh=1.3, ask_rate=1.0, ask_max=1.9, hold_frames=40):
  """A pull-away from rest: the ask ramps like the logged ones (model ~1 m/s^3), the car starts after hold_frames."""
  seq = []
  v = v0
  for k in range(n):
    t = k * 0.01
    ask = min(ask_max, 0.25 + ask_rate * t)
    if k >= hold_frames:
      v += a_veh * 0.01
    seq.append((ask, v, False, False))
  return seq


def _words(o):
  return [x[0] for x in o]


def test_latch_down_is_the_shipped_controller_frame_for_frame(tmp_path):
  rng = random.Random(7)
  seqs = [_launch(), _launch(v0=2.0), _launch(ask_rate=3.0)]
  for _ in range(6):
    v, s = 0.0, []
    for _k in range(800):
      v = max(0.0, v + rng.uniform(-0.03, 0.05))
      s.append((rng.uniform(-0.6, 2.0), v, rng.random() < 0.01, rng.random() < 0.005))
    seqs.append(s)
  for s in seqs:
    a = _drive(_controller(tmp_path, "off"), s)           # the controller's own launch-style object, the planner's flag down
    ci = _controller(tmp_path, "off")
    ci.CC.launch_style = _style(False)
    b = _drive(ci, s)
    assert not any(x[3] for x in a)
    assert [(x[0], x[1], x[2]) for x in a] == [(x[0], x[1], x[2]) for x in b]


def test_on_removes_the_lag_during_a_launch_from_rest(tmp_path):
  s = _launch()
  on = _drive(_controller(tmp_path, "on"), s)
  off = _drive(_controller(tmp_path, "off"), s)
  lagged = 0
  for (accel, v, _, _), o, f in zip(s, on, off):
    if v < VMAX:
      assert o[3] is True and o[2] == pytest.approx(accel, abs=1e-6)      # no lag while latched (capnp accel is float32)
    if f[2] < accel - 1e-6:
      lagged += 1
  assert lagged > 50                                                     # OFF really lags this launch
  assert any(x[0] is not None and y[0] is not None and x[0] > y[0] for x, y in zip(on, off))


def test_on_is_bounded_by_off_below_and_by_the_unlagged_law_above(tmp_path):
  rng = random.Random(11)
  seqs = [_launch(), _launch(ask_rate=3.0), _launch(a_veh=2.5)]
  for _ in range(8):
    v, s = 0.0, []
    for _k in range(700):
      v = max(0.0, min(12.0, v + rng.uniform(-0.02, 0.06)))
      s.append((rng.uniform(-0.4, 2.0), v, rng.random() < 0.01, rng.random() < 0.005))
    seqs.append(s)
  for s in seqs:
    on = _drive(_controller(tmp_path, "on"), s)
    off = _drive(_controller(tmp_path, "off"), s)
    nolag = _drive(_controller(tmp_path, "nolag"), s)
    for o, f, u in zip(on, off, nolag):
      assert o[4] >= f[4] - 1e-12                        # never less pedal than OFF
      assert o[4] <= u[4] + 1e-12                        # never more than the unlagged law of the same ask
      assert o[1] == f[1]                                # 0x38D untouched


def test_on_brake_frames_are_untouched_with_fca11_braking(tmp_path):
  rng = random.Random(3)
  v, s = 0.0, []
  for _k in range(1500):
    v = max(0.0, min(8.0, v + rng.uniform(-0.03, 0.04)))
    s.append((rng.uniform(-2.0, 1.8), v, False, False))
  on = _drive(_controller(tmp_path, "on", fca11="1"), s)
  off = _drive(_controller(tmp_path, "off", fca11="1"), s)
  assert [x[1] for x in on] == [x[1] for x in off]
  assert any(len(x[1]) for x in on)                      # the brake path really ran


def test_on_lag_resumes_above_vmax_without_a_step(tmp_path):
  s = _launch(n=900, a_veh=1.6, ask_rate=0.4, ask_max=2.0)
  on = _drive(_controller(tmp_path, "on"), s)
  k = next(i for i, x in enumerate(s) if x[1] >= VMAX)
  assert on[k - 1][3] is True and on[k][3] is False
  assert abs(on[k][2] - on[k - 1][2]) <= abs(s[k][0] - s[k - 1][0]) + 1e-9   # no step at the hand-back
  assert on[k + 5][2] < s[k + 5][0]                       # and the deployed lag is back above V_MAX


def test_on_rolling_reengagement_is_unchanged(tmp_path):
  s = _launch(v0=1.5, hold_frames=0)
  assert _words(_drive(_controller(tmp_path, "on"), s)) == _words(_drive(_controller(tmp_path, "off"), s))


def test_on_a_fall_ends_it_and_falls_are_identical(tmp_path):
  s = _launch(n=300)
  s += [(-0.2, s[-1][1], False, False)] * 30            # the planner lifts (e.g. NoClose capped to 0, or a coast)
  vv = s[-1][1]
  s += [(min(1.5, 0.1 + 0.01 * k), vv + 0.01 * k, False, False) for k in range(150)]   # re-rise while rolling
  on = _drive(_controller(tmp_path, "on"), s)
  off = _drive(_controller(tmp_path, "off"), s)
  for i in range(300, len(s)):
    if s[i][0] <= 0:
      assert on[i][0] == off[i][0] and on[i][3] is False
  assert [x[0] for x in on[330:]] == [x[0] for x in off[330:]]   # no re-arm while rolling: the deployed lag again


def test_on_an_eased_ask_hands_the_rest_of_the_launch_back_to_the_lag(tmp_path):
  """A partial ease of the ask while rolling that is FAST (a one-frame drop of 0.3, far above FALL_EPS; still positive: e.g. the
  NoClose cap tightening, the lead MPC easing) ends the bypass for the rest of that launch: the latch drops on the ease frame, the
  lag is live again on the next rise, and it never re-arms. (A slow ease does not end it - see the FU2 tests below.)"""
  s = _launch(n=200)                                      # rising launch, the car rolls from frame 40
  v_now = s[-1][1]
  top = s[-1][0]
  s += [(top - 0.3, v_now + 0.002 * k, False, False) for k in range(20)]                  # eased, still positive
  s += [(min(1.9, top - 0.3 + 0.01 * k), v_now + 0.04 + 0.012 * k, False, False) for k in range(150)]   # rising again
  on = _drive(_controller(tmp_path, "on"), s)
  k_ease = 200
  assert on[k_ease - 1][3] is True and on[k_ease][3] is False
  assert not any(x[3] for x in on[k_ease:])               # never re-armed while rolling
  lagging = sum(1 for (a, _, _, _), x in zip(s[k_ease + 20:], on[k_ease + 20:]) if x[2] < a - 1e-6)
  assert lagging > 50                                     # the deployed lag is live again on the re-rise


def test_on_driver_pedal_frames_are_identical(tmp_path):
  s = [(a, v, True, False) for a, v, _, _ in _launch(n=200)]
  assert _words(_drive(_controller(tmp_path, "on"), s)) == _words(_drive(_controller(tmp_path, "off"), s))


def test_rise_lag_off_means_the_bypass_never_runs(tmp_path):
  s = _launch()
  ci = _controller(tmp_path, "on")
  ci.CC.gas_rise_lag = False
  o = _drive(ci, s)
  assert not any(x[3] for x in o)
  assert _words(o) == _words(_drive(_controller(tmp_path, "nolag"), s))


# --- lane FU2 (sign-off 16 SF1): the ask <= 0 exit on its own - a SLOW ease never trips the falling-ask rule -------------------
# Every test above reaches ask <= 0 through a one-frame fall larger than LAUNCH_LAG_BYPASS_FALL_EPS, which the falling-ask rule
# catches first, so dropping the "ask <= 0 ends it" rule (sign-off 16 mutant M2) survived them. Here the ask eases by LESS than
# FALL_EPS per frame (sign-off 16's slow-decline family S, made deterministic): only the ask <= 0 exit can end the bypass.
def _slow_decline(d, a0=0.15, rise=0.01, peak=0.8, low=-0.2, low_frames=40, top=1.0, rerise=0.01, tail=100, rest=100):
  """[(ask, v)] at 100 Hz: a held stop (ask -0.5, v 0); a launch from rest (the ask rises by `rise` per frame to `peak`, the car
  rolls); the ask then DECLINES by `d` per frame (d < FALL_EPS) through 0 to `low`; holds `low_frames`; and RISES again by `rerise`
  per frame to `top` while the car is still rolling (v kept within 0.3 .. 5.5 m/s once it has rolled, as in family S)."""
  out = [(-0.5, 0.0)] * rest
  v, ask = 0.0, a0
  while ask < peak:                                      # the launch from rest
    out.append((ask, v))
    v = min(5.5, v + 0.01 * ask)
    ask += rise
  asks = []
  while ask > low:                                       # the slow ease, through 0
    asks.append(ask)
    ask -= d
  asks += [ask] * low_frames                             # below 0 for a while
  while ask < top:                                       # the re-rise, still rolling
    asks.append(ask)
    ask += rerise
  asks += [ask] * tail
  for a in asks:
    out.append((a, v))
    v = min(5.5, max(0.3, v + 0.01 * a))
  return out


def _latch_trace(seq):
  prev, ask_prev, out = False, 0.0, []
  for ask, v in seq:
    prev = L(prev, True, True, ask, ask_prev, v, False, False)
    out.append(prev)
    ask_prev = ask
  return out


@pytest.mark.parametrize("d", [0.001, 0.0025, 0.0045, 0.00499])
def test_slow_ease_through_zero_ends_exactly_at_ask_le_0_and_never_rearms_rolling(d):
  seq = _slow_decline(d)
  lat = _latch_trace(seq)
  i_arm = next(i for i, x in enumerate(lat) if x)
  assert seq[i_arm][0] > 0 and seq[i_arm][1] <= VR                       # armed at rest
  i_end = next((i for i in range(i_arm, len(lat)) if not lat[i]), None)
  assert i_end is not None, "the latch never ended: the ask <= 0 exit is missing"
  # the slow ease kept it: it really eased inside the latch, every frame-to-frame fall <= FALL_EPS (no fall rule) ...
  assert max(a for a, _ in seq[i_arm:i_end]) - seq[i_end - 1][0] > 0.5
  assert all(seq[i - 1][0] - seq[i][0] <= gi.LAUNCH_LAG_BYPASS_FALL_EPS for i in range(i_arm + 1, i_end + 1))
  # ... and it ends on exactly the first frame whose ask is <= 0, with the car rolling
  assert seq[i_end][0] <= 0 < seq[i_end - 1][0]
  assert VR < seq[i_end][1] < VMAX
  # no re-arm without a stop: still rolling, the ask positive again (re-rise) - the latch stays off to the end
  assert all(v > VR for _, v in seq[i_end:])
  assert max(a for a, _ in seq[i_end:]) > 0.5
  assert not any(lat[i_end:])


@pytest.mark.parametrize("d", [0.001, 0.003, 0.0045])
def test_slow_ease_through_zero_through_the_controller(tmp_path, d):
  """The same scenario through the real controller: the latch ends on the first ask <= 0 frame, never re-arms while rolling, and
  from that frame on ON is the deployed (B6) controller frame for frame - the lag is live again on the re-rise."""
  s = [(a, v, False, False) for a, v in _slow_decline(d)]
  on = _drive(_controller(tmp_path, "on"), s)
  off = _drive(_controller(tmp_path, "off"), s)
  lat = [x[3] for x in on]
  i_arm = next(i for i, x in enumerate(lat) if x)
  i_end = next((i for i in range(i_arm, len(lat)) if not lat[i]), None)
  assert i_end is not None, "the latch never ended: the ask <= 0 exit is missing"
  assert s[i_end][0] <= 0 < s[i_end - 1][0] and s[i_end][1] > VR
  assert not any(lat[i_end:])                                             # no re-arm while rolling
  for k in range(i_arm, i_end):                                           # latched through the slow ease: no lag, >= OFF
    assert on[k][2] == pytest.approx(s[k][0], abs=1e-6) and on[k][4] >= off[k][4] - 1e-12
  assert [(x[0], x[1]) for x in on[i_end:]] == [(x[0], x[1]) for x in off[i_end:]]   # B6 from the end on
  rerise = [k for k in range(i_end, len(s)) if s[k][0] > s[k - 1][0] + 1e-9]
  assert sum(1 for k in rerise if on[k][2] < s[k][0] - 1e-6) > 50          # the deployed lag acts on the re-rise


# --- lane FU2 (sign-off 16 SF2): the LIVE flag through the controller's own wiring ----------------------------------------------
# These step the latch between frames on the controller the module itself builds, so the read in create_gas_command is under test.
def _wired_controller(tmp_path, monkeypatch, name, present):
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _get_ci_fca11
  CarInterface, CP, CP_SP = _get_ci_fca11("0")
  CI = CarInterface(CP, CP_SP)
  CI.CC.gas_rise_lag = True
  CI.CC.hold_fit = True
  CI.CC.launch_style = _style(present)
  return CI, CI.CC.launch_style


def _drive_files(CI, latch, seq, schedule, cap=None):
  """_drive, with the launch-style latch raised (True) or dropped (False) right before the frames in `schedule`. A seq item may
  carry a 5th element, longActive (default True). Per frame: (word, 0x38D payloads, gas_ask, latch, gas, style latch). `cap` (the
  event-log capture) is told the frame being driven."""
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _Fca11CS, _fca11_cam_frame
  cs = _Fca11CS(cam=(0, _fca11_cam_frame()))
  out = []
  for f, x in enumerate(seq):
    accel, v, gas, brake = x[:4]
    if f in schedule:
      latch.latch = bool(schedule[f])
    if cap is not None:
      cap.now = f
    cc = structs.CarControl()
    cc.enabled = cc.latActive = True
    cc.longActive = bool(x[4]) if len(x) > 4 else True
    cc.actuators.accel = accel
    cs.out.vEgo = v
    cs.out.gasPressed = gas
    cs.out.brakePressed = brake
    sends = CI.CC.create_gas_command(cc.as_reader(), cs, f, 0)
    d = [bytes(dat) for addr, dat, _ in sends if addr in (0x200, 0x700)]
    b = tuple(bytes(dat) for addr, dat, _ in sends if addr == 0x38D)
    out.append(((d[0][0] << 8) | d[0][1] if d else None, b, float(CI.CC.gas_ask), bool(CI.CC._lag_launch), float(CI.CC.gas),
                bool(CI.CC.launch_style.latch)))
  return out


@pytest.mark.parametrize("k_rm", [150, 200, 201, 333, 399])
def test_the_latch_dropping_mid_launch_ends_it_on_that_frame_through_the_controller(tmp_path, monkeypatch, k_rm):
  s = _launch(n=700, a_veh=0.9, ask_rate=0.25)       # rolls from frame 40, still rising and below 6 m/s at the end
  on = _drive_files(*_wired_controller(tmp_path, monkeypatch, "on", True), s, {})
  off = _drive_files(*_wired_controller(tmp_path, monkeypatch, "off", False), s, {})
  ci, path = _wired_controller(tmp_path, monkeypatch, "tog", True)
  tog = _drive_files(ci, path, s, {k_rm: False})
  assert all(x[3] for x in on)                                            # ON: latched for the whole launch
  assert tog[k_rm - 1][3] is True and s[k_rm][1] > VR                     # mid-launch, rolling, when the latch drops
  k_drop = next((k for k in range(k_rm, len(s)) if not tog[k][3]), None)
  assert k_drop == k_rm                                                   # off on that very frame
  assert not any(x[3] for x in tog[k_drop:])                              # and stays off: no re-arm while rolling
  assert ci.CC.launch_style.latch is False
  assert [x[0] for x in tog[:k_drop]] == [x[0] for x in on[:k_drop]]      # ON until the drop
  for t, o, f in zip(tog, on, off):                                       # never above ON, never below OFF (= B6)
    assert f[4] - 1e-12 <= t[4] <= o[4] + 1e-12
    assert t[1] == f[1]                                                   # 0x38D untouched
  # no step at the hand-back: the lag resumes from the ask, the pedal moves no more than ON's or OFF's own step on that frame
  assert abs(tog[k_drop][2] - tog[k_drop - 1][2]) <= abs(on[k_drop][2] - on[k_drop - 1][2]) + 1e-9
  assert abs(tog[k_drop][4] - tog[k_drop - 1][4]) <= max(abs(on[k_drop][4] - on[k_drop - 1][4]),
                                                         abs(off[k_drop][4] - off[k_drop - 1][4])) + 1e-12
  assert sum(1 for t, o in zip(tog[k_drop:], on[k_drop:]) if t[2] < o[2] - 1e-6) > 50   # the deployed lag is back


def test_a_latch_rising_while_rolling_never_arms_until_the_next_stop(tmp_path, monkeypatch):
  s1 = _launch(n=400, a_veh=0.9, ask_rate=0.25)                           # latch down at build; rolling from frame 40
  v = s1[-1][1]
  stop = []
  while v > 0.0:                                                          # brake to a stop, then hold
    v = max(0.0, v - 0.02)
    stop.append((-1.0, v, False, False))
  stop += [(-0.5, 0.0, False, False)] * 100
  s = s1 + stop + _launch(n=300, a_veh=0.9, ask_rate=0.25)
  i_stop, i_l2 = len(s1), len(s1) + len(stop)
  on = _drive_files(*_wired_controller(tmp_path, monkeypatch, "on", True), s, {})
  off = _drive_files(*_wired_controller(tmp_path, monkeypatch, "off", False), s, {})
  ci, path = _wired_controller(tmp_path, monkeypatch, "tog", False)
  assert s[150][1] > VR
  tog = _drive_files(ci, path, s, {150: True})                            # raised while rolling (~1 m/s)
  assert ci.CC.launch_style.latch is True
  assert not any(x[3] for x in tog[:i_l2])                                # no arm while rolling, nor while stopping
  assert [x[0] for x in tog[:i_l2]] == [x[0] for x in off[:i_l2]]         # OFF (= B6) frame for frame until the next launch
  assert any(x[3] for x in on[:i_stop])                                   # (ON did arm on that first launch)
  assert tog[i_l2][3] is True                                             # the next launch from rest arms it
  for t, o, f in zip(tog, on, off):
    assert f[4] - 1e-12 <= t[4] <= o[4] + 1e-12


# --- lane FU2 (sign-off 16 SF3): the event log -------------------------------------------------------------------------------------
# One INFO line on carlog (forwarded to cloudlog -> rlog logMessage on the car) at build, per change of the launch-style latch, and per
# latch arm / end (+ why), coalesced to at most one arm/end line per LAUNCH_LAG_BYPASS_LOG_MIN_FRAMES; never per frame; a logging
# failure never changes a frame.
class _LogCap(logging.Handler):
  def __init__(self):
    super().__init__(level=logging.DEBUG)
    self.recs = []
    self.now = None                                                       # the frame being driven = the frame a line is WRITTEN on

  def emit(self, record):
    m = record.msg
    if isinstance(m, dict) and m.get("event") == gi.LAUNCH_LAG_BYPASS_LOG_EVENT:
      self.recs.append(dict(m, _level=record.levelno, _at=self.now))


@pytest.fixture
def bylog():
  h = _LogCap()
  lvl = gi.carlog.level
  gi.carlog.addHandler(h)
  gi.carlog.setLevel(logging.DEBUG)                                       # independent of LOGPRINT; the level is asserted per line
  yield h
  gi.carlog.removeHandler(h)
  gi.carlog.setLevel(lvl)


def _scenario(kind):
  """(seq, file schedule, the end reason) of one launch from rest (armed at frame 0, v 0) whose bypass ends by `kind`."""
  if kind == "v>=6":
    return _launch(n=900, a_veh=1.6, ask_rate=0.4, ask_max=2.0), {}, "v>=6"
  if kind == "fall":                                                      # a one-frame ease of 0.3 while rolling
    s = _launch(n=200)
    s += [(s[-1][0] - 0.3, s[-1][1] + 0.002 * k, False, False) for k in range(20)]
    return s + [(min(1.9, s[-1][0] + 0.01 * k), s[-1][1] + 0.012 * k, False, False) for k in range(150)], {}, "fall"
  if kind == "ask<=0":                                                    # a slow ease through 0 (SF1)
    return [(a, v, False, False) for a, v in _slow_decline(0.003)], {}, "ask<=0"
  s = _launch(n=400, a_veh=0.9, ask_rate=0.25)
  if kind == "pedal_gas":
    return [(a, v, 200 <= k < 230, False) for k, (a, v, _, _) in enumerate(s)], {}, "pedal_gas"
  if kind == "pedal_brake":
    return [(a, v, False, 200 <= k < 230) for k, (a, v, _, _) in enumerate(s)], {}, "pedal_brake"
  if kind == "long_off":
    return [(a, v, False, False, not (200 <= k < 230)) for k, (a, v, _, _) in enumerate(s)], {}, "long_off"
  if kind == "flag_off":                                                  # the launch-style latch ends mid-launch
    return s, {150: False}, "flag_off"
  raise ValueError(kind)


def test_log_one_start_line_per_controller_says_whether_there_is_a_lag(tmp_path, monkeypatch, bylog):
  for k in range(2):
    _wired_controller(tmp_path, monkeypatch, str(k), False)
  assert [r["what"] for r in bylog.recs] == ["start", "start"]
  assert all(r["_level"] == logging.INFO and isinstance(r["rise_lag"], bool) and "on" not in r for r in bylog.recs)


def test_log_is_silent_with_the_latch_down_except_the_start_line(tmp_path, monkeypatch, bylog):
  rng = random.Random(5)
  seqs = [_launch(), _launch(v0=2.0), [(a, v, False, False) for a, v in _slow_decline(0.003)]]
  for _ in range(4):
    v, s = 0.0, []
    for _k in range(800):
      v = max(0.0, v + rng.uniform(-0.03, 0.05))
      s.append((rng.uniform(-0.6, 2.0), v, rng.random() < 0.01, rng.random() < 0.005, rng.random() > 0.01))
    seqs.append(s)
  for s in seqs:
    bylog.recs.clear()
    ci, path = _wired_controller(tmp_path, monkeypatch, "absent", False)
    _drive_files(ci, path, s, {}, bylog)
    assert [r["what"] for r in bylog.recs] == ["start"]


@pytest.mark.parametrize("kind", ["v>=6", "fall", "ask<=0", "pedal_gas", "pedal_brake", "long_off", "flag_off"])
def test_log_one_arm_and_one_end_per_launch_with_its_reason(tmp_path, monkeypatch, bylog, kind):
  s, sched, reason = _scenario(kind)
  ci, path = _wired_controller(tmp_path, monkeypatch, "f", True)
  out = _drive_files(ci, path, s, sched, bylog)
  lat = [x[3] for x in out]
  k_arm = lat.index(True)
  k_end = next(k for k in range(k_arm, len(lat)) if not lat[k])
  assert not any(lat[k_end:])
  recs = bylog.recs
  assert [r["what"] for r in recs] == (["start", "flag", "arm", "flag", "end"] if kind == "flag_off" else ["start", "flag", "arm", "end"])
  assert (recs[1]["frame"], recs[1]["on"]) == (0, True)                 # the latch rising
  arm, end = recs[2], recs[-1]
  assert (arm["frame"], arm["_at"], arm["edges"]) == (k_arm, k_arm, 1) and arm["v"] <= VR and arm["ask"] > 0
  assert (end["frame"], end["_at"], end["edges"], end["reason"]) == (k_end, k_end, 1, reason)
  assert end["v"] == pytest.approx(s[k_end][1], abs=1e-3) and end["ask"] == pytest.approx(s[k_end][0], abs=2e-4)
  assert all(r["_level"] == logging.INFO for r in recs)                  # INFO: a logMessage, never an errorLogMessage
  if kind == "flag_off":
    assert (recs[3]["frame"], recs[3]["on"]) == (k_end, False)            # the flag line first, on the same frame


def test_log_a_short_latch_still_gets_its_end_line_with_its_own_frame(tmp_path, monkeypatch, bylog):
  """An end closer than LAUNCH_LAG_BYPASS_LOG_MIN_FRAMES to its arm line is written when the bound allows it, carrying the frame,
  v, ask and reason of the frame the latch actually ended on."""
  s = [(0.4, 0.0, k >= 30, False) for k in range(300)]                    # armed at rest, the driver's gas 0.3 s later
  ci, path = _wired_controller(tmp_path, monkeypatch, "f", True)
  _drive_files(ci, path, s, {}, bylog)
  arm, end = bylog.recs[2:]                                               # after the start line and the latch rising
  assert (arm["what"], arm["frame"], arm["_at"]) == ("arm", 0, 0)
  assert (end["what"], end["frame"], end["reason"], end["edges"]) == ("end", 30, "pedal_gas", 1)
  assert end["_at"] == gi.LAUNCH_LAG_BYPASS_LOG_MIN_FRAMES


def test_log_flag_changes_once_per_latch_change(tmp_path, monkeypatch, bylog):
  s = [(-0.5, 0.0, False, False)] * 1010                         # held at a stop: no launch, only the flag moves
  ci, path = _wired_controller(tmp_path, monkeypatch, "f", False)
  out = _drive_files(ci, path, s, {50: True, 250: False, 450: True, 470: False, 480: True, 900: False}, bylog)
  flags = [False] + [x[5] for x in out]
  changes = [(k, flags[k + 1]) for k in range(len(out)) if flags[k + 1] != flags[k]]
  assert len(changes) == 6
  assert [r["what"] for r in bylog.recs] == ["start"] + ["flag"] * len(changes)
  assert [(r["frame"], r["on"]) for r in bylog.recs[1:]] == changes


def _expected_lines(out):
  """The documented log rule, replayed from a run's own latch / style-latch trace: (what, frame, on|edges)."""
  exp, logged, last, pend, edge = [], False, -10 ** 9, 0, None
  lat, flags = [False] + [x[3] for x in out], [False] + [x[5] for x in out]
  for k in range(len(out)):
    if flags[k + 1] != flags[k]:
      exp.append(("flag", k, flags[k + 1]))
    if lat[k + 1] != lat[k]:
      pend, edge = pend + 1, k
    if lat[k + 1] != logged and k - last >= gi.LAUNCH_LAG_BYPASS_LOG_MIN_FRAMES:
      logged, last = lat[k + 1], k
      exp.append(("arm" if logged else "end", edge, pend))
      pend = 0
  return exp


def test_log_lines_follow_the_latch_and_the_flag_on_random_drives(tmp_path, monkeypatch, bylog):
  rng = random.Random(23)
  n_latch, n_flag, n_coalesced = 0, 0, 0
  for run in range(8):
    s, v = [], 0.0
    for _c in range(rng.randint(2, 4)):
      s += [(-rng.uniform(0.2, 1.0), 0.0, False, False)] * rng.randint(20, 150)                   # held stop
      ask, v = rng.uniform(0.05, 0.4), 0.0
      for k in range(rng.randint(100, 700)):                                                       # launch, jitter, events
        ask = max(-0.5, min(2.0, ask + rng.uniform(-0.012, 0.02)))
        v = min(8.0, v + 0.01 * max(ask, 0.0) * rng.uniform(0.8, 1.2)) if k > 20 else 0.0
        s.append((ask, v, rng.random() < 0.004, rng.random() < 0.003, rng.random() > 0.003))
      while v > 0:
        v = max(0.0, v - 0.03)
        s.append((-1.0, v, False, False))
    sched = {k: rng.random() < 0.6 for k in rng.sample(range(len(s)), 10)}
    bylog.recs.clear()
    present = rng.random() < 0.6
    ci, path = _wired_controller(tmp_path, monkeypatch, "r%d" % run, present)
    out = _drive_files(ci, path, s, sched, bylog)
    got = [(r["what"], r["frame"], r["on"] if r["what"] == "flag" else r["edges"]) for r in bylog.recs[1:]]
    assert got == _expected_lines(out)
    ats = [r["_at"] for r in bylog.recs[1:] if r["what"] in ("arm", "end")]
    assert all(b - a >= gi.LAUNCH_LAG_BYPASS_LOG_MIN_FRAMES for a, b in zip(ats, ats[1:]))
    n_latch += len(ats)
    n_flag += sum(1 for x in got if x[0] == "flag")
    n_coalesced += sum(1 for x in got if x[0] != "flag" and x[2] > 1)
  assert n_latch >= 10 and n_flag >= 10 and n_coalesced >= 1             # the drives really exercised every kind of line


def test_log_is_rate_bounded_under_a_toggling_input(tmp_path, monkeypatch, bylog):
  """The latch can flip every frame (here: at rest with a positive ask and a flickering gas flag); the log cannot."""
  n_frames = 1000
  s = [(0.5, 0.0, k % 2 == 1, False) for k in range(n_frames)]
  ci, path = _wired_controller(tmp_path, monkeypatch, "f", True)
  out = _drive_files(ci, path, s, {}, bylog)
  flips = sum(1 for k in range(1, n_frames) if out[k][3] != out[k - 1][3])
  assert flips >= n_frames - 2                                            # the latch really toggled every frame
  lines = [r for r in bylog.recs if r["what"] in ("arm", "end")]
  assert len(lines) <= n_frames // gi.LAUNCH_LAG_BYPASS_LOG_MIN_FRAMES + 1
  assert all(b["_at"] - a["_at"] >= gi.LAUNCH_LAG_BYPASS_LOG_MIN_FRAMES for a, b in zip(lines, lines[1:]))
  assert max(r["edges"] for r in lines) > 1                               # coalesced, and counted


class _Boom:
  """A logger whose every method raises."""
  def __getattr__(self, name):
    def f(*a, **k):
      raise RuntimeError("injected logging failure")
    return f


@pytest.mark.parametrize("target", ["carlog", "end_reason"])
def test_log_failure_never_changes_a_frame_and_never_raises(tmp_path, monkeypatch, target):
  s = []
  for kind in ("fall", "pedal_gas", "flag_off"):                          # arms, ends of three kinds, a flag change
    seq, _, _ = _scenario(kind)
    s += [(-0.5, 0.0, False, False)] * 50 + list(seq) + [(-1.0, max(0.0, seq[-1][1] - 0.03 * k), False, False) for k in range(300)]
  sched = {len(s) - 500: False, len(s) - 200: True}
  ref = _drive_files(*_wired_controller(tmp_path, monkeypatch, "ref", True), s, sched)
  if target == "carlog":
    monkeypatch.setattr(gi, "carlog", _Boom())                            # the start line raises inside the constructor too
  else:
    monkeypatch.setattr(gi, "launch_lag_bypass_end_reason", lambda *a, **k: 1 / 0)
  got = _drive_files(*_wired_controller(tmp_path, monkeypatch, "boom", True), s, sched)
  assert got == ref
  assert sum(1 for k in range(1, len(ref)) if ref[k][3] != ref[k - 1][3]) >= 6   # the events really happened


def test_end_reason_names_the_latch_exit():
  """For every input where the latch drops from True, the logged reason is the latch's FIRST failing condition."""
  rng = random.Random(9)
  odd = [float("nan"), float("inf"), -float("inf"), None, "x"]
  n = 0
  for _ in range(40000):
    en, act, gas, brk = rng.random() < 0.9, rng.random() < 0.9, rng.random() < 0.1, rng.random() < 0.1
    a = rng.choice(odd) if rng.random() < 0.02 else rng.uniform(-1.0, 2.0)
    ap = rng.choice(odd) if rng.random() < 0.02 else (a if isinstance(a, float) else 0.5) + rng.uniform(-0.02, 0.02)
    v = rng.choice(odd) if rng.random() < 0.02 else rng.uniform(0.0, 8.0)
    if L(True, en, act, a, ap, v, gas, brk):
      continue
    n += 1
    r = gi.launch_lag_bypass_end_reason(en, act, a, ap, v, gas, brk)
    try:
      fa, fv = float(a), float(v)
      float(ap)
    except (TypeError, ValueError):
      assert r == "bad_input"
      continue
    assert r == ("flag_off" if not en else "long_off" if not act else "pedal_gas" if gas else "pedal_brake" if brk else
                 "ask<=0" if not fa > 0 else "v>=6" if not fv < VMAX else "fall")
  assert n > 5000

"""lane LAUNCH (2026-12-07): the launch rise-lag bypass (runtime file /data/launch_lag_bypass_on, default OFF).

With HyundaiGasRiseLag on, the rise-only lag (0042-Z, tau 0.45 s) holds the pedal-path ask under the planner's ask from the moment
the car rolls (it is re-seeded only at v <= GAS_RISE_LAG_RESET_V). The bypass keeps it re-seeded (no lag) from a launch at rest
until LAUNCH_LAG_BYPASS_V_MAX, the ask is <= 0, the ask FALLS, a driver pedal, or longitudinal off. These tests pin:
  * the latch (pure function): arms only at rest with a positive ask, holds below V_MAX through a rising ask, clears on every exit
    (including any falling ask once rolling), never arms rolling;
  * the runtime flag: absent file = off, re-read at the slow cadence, never raises, no build constant can arm it;
  * through the real controller: absent file == the shipped controller frame for frame (pedal AND brake words); ON never commands
    less pedal than OFF, never more than the unlagged law of the same ask, never touches a 0x38D frame, and changes nothing on a
    rolling re-engagement, a fall, or a pedal frame.
"""
import random

import pytest

from opendbc.car import structs
from opendbc.sunnypilot.car.hyundai import gas_interceptor as gi

L = gi.launch_lag_bypass_latch
VMAX = gi.LAUNCH_LAG_BYPASS_V_MAX
VR = gi.GAS_RISE_LAG_RESET_V


# --- constants -------------------------------------------------------------------------------------------------------------
def test_constants_are_pinned():
  assert gi.LAUNCH_LAG_BYPASS_ON_FILE == "/data/launch_lag_bypass_on"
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


# --- the runtime flag --------------------------------------------------------------------------------------------------------
def _flag(tmp_path, name="launch_lag_bypass_on", **kw):
  return gi.LaunchLagBypassEnable(path=str(tmp_path / name), **kw)


def test_flag_absent_file_is_off(tmp_path):
  f = _flag(tmp_path)
  assert f.on() is False
  for frame in range(0, 3000, 7):
    assert f.update(frame) is False


def test_flag_file_arms_it(tmp_path):
  (tmp_path / "launch_lag_bypass_on").write_text("")
  f = _flag(tmp_path)
  assert f.on() is True and f.update(0) is True


def test_flag_is_re_read_at_the_slow_cadence(tmp_path):
  f = _flag(tmp_path)
  assert f.update(0) is False
  (tmp_path / "launch_lag_bypass_on").write_text("")
  n = gi.PEDAL_MAP_FILE_CHECK_FRAMES
  assert f.update(n - 1) is False
  assert f.update(n) is True
  (tmp_path / "launch_lag_bypass_on").unlink()
  assert f.update(2 * n - 1) is True
  assert f.update(2 * n) is False


def test_flag_no_build_constant_can_arm_it(tmp_path, monkeypatch):
  monkeypatch.setattr(gi, "PEDAL_MAP_FIT_ENABLED", True)        # the sibling flag's build constant must not leak in
  f = _flag(tmp_path)
  assert f.on() is False and f.update(0) is False


def test_flag_vetoed_file_is_inert(tmp_path):
  (tmp_path / "launch_lag_bypass_on").write_text("")
  f = _flag(tmp_path, arms=False)
  assert f.on() is False and f.update(10 * gi.PEDAL_MAP_FILE_CHECK_FRAMES) is False


def test_flag_never_raises():
  f = gi.LaunchLagBypassEnable(path="\0bad path")
  assert f.on() is False and f.update(0) is False and f.update(10 ** 6) is False


def test_default_path_is_resolved_at_construction(tmp_path, monkeypatch):
  (tmp_path / "x").write_text("")
  monkeypatch.setattr(gi, "LAUNCH_LAG_BYPASS_ON_FILE", str(tmp_path / "x"))
  assert gi.LaunchLagBypassEnable().on() is True


# --- through the real controller -----------------------------------------------------------------------------------------------
def _controller(tmp_path, mode, fca11="0"):
  """mode: 'off' = the file absent, 'veto' = the file present but vetoed (the shipped law), 'on' = the file present,
  'nolag' = HyundaiGasRiseLag off (the unlagged law of the same ask)."""
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _get_ci_fca11
  CarInterface, CP, CP_SP = _get_ci_fca11(fca11)
  CI = CarInterface(CP, CP_SP)
  CI.CC.gas_rise_lag = mode != "nolag"
  CI.CC.hold_fit = True                                         # the car runs HyundaiPedalHoldFit = 1
  d = tmp_path / mode
  d.mkdir(exist_ok=True)
  if mode in ("on", "veto"):
    (d / "launch_lag_bypass_on").write_text("")
  CI.CC.launch_lag_bypass_enable = gi.LaunchLagBypassEnable(path=str(d / "launch_lag_bypass_on"), arms=(mode != "veto"))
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


def test_absent_file_is_the_shipped_controller_frame_for_frame(tmp_path):
  rng = random.Random(7)
  seqs = [_launch(), _launch(v0=2.0), _launch(ask_rate=3.0)]
  for _ in range(6):
    v, s = 0.0, []
    for _k in range(800):
      v = max(0.0, v + rng.uniform(-0.03, 0.05))
      s.append((rng.uniform(-0.6, 2.0), v, rng.random() < 0.01, rng.random() < 0.005))
    seqs.append(s)
  for s in seqs:
    a = _drive(_controller(tmp_path, "off"), s)
    b = _drive(_controller(tmp_path, "veto"), s)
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
  """A partial ease of the ask while rolling (still positive: the NoClose cap tightening, the lead MPC easing) ends the bypass for
  the rest of that launch: the latch drops on the ease frame, the lag is live again on the next rise, and it never re-arms."""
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

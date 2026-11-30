"""0060 positive-ask pedal map: table sanity, monotonicity, ceiling, and known-bad variants.

Pure-function tests: no car interface, no params, no CAN. The replay in
wsSTOP/pedalmap/replay_pedalmap.py is what proves the OFF path bit-identical on logged data.
"""
import numpy as np
import pytest
from unittest import mock

from opendbc.sunnypilot.car.hyundai import gas_interceptor as gi


def _map_at(v, a, h, k0, k1):
  a = max(a, 0.)
  d = (-k0 + np.sqrt(k0 * k0 + 2. * k1 * a)) / k1 if k1 > 1e-9 else a / k0
  return min(h + d, gi.get_personality_ceiling(v))


def _check(v, hold, k0, k1):
  assert len(v) == len(hold) == len(k0) == len(k1)
  assert all(b > a for a, b in zip(v, v[1:])), "speed nodes must be strictly increasing"
  assert all(np.isfinite(q) for q in list(hold) + list(k0) + list(k1))
  assert all(h >= 0. for h in hold), "hold must be non-negative"
  assert all(h < 0.35 for h in hold), "hold must be below the pedal cap"
  assert all(b >= a - 1e-9 for a, b in zip(hold, hold[1:])), "hold must not fall as speed rises"
  assert all(k >= 0. for k in k0) and all(k >= 0. for k in k1)
  # the gain must stay positive over the whole usable pedal range (monotone plant)
  assert all(k0[i] + k1[i] * max(0., 0.35 - hold[i]) > 0. for i in range(len(v)))
  # monotone in ask at every speed node
  for i in range(len(v)):
    prev = -1.
    for a in np.arange(0., 1.5, 0.01):
      p = _map_at(v[i], a, hold[i], k0[i], k1[i])
      assert p >= prev - 1e-12, "map must be monotone in ask at v=%s" % v[i]
      prev = p


def test_tables_are_sane():
  _check(gi.PEDAL_MAP_V, gi.PEDAL_MAP_HOLD_V, gi.PEDAL_MAP_K0_V, gi.PEDAL_MAP_K1_V)


def test_known_bad_hold_goes_red():
  hold = list(gi.PEDAL_MAP_HOLD_V)
  hold[6] = hold[5] - 0.05          # hold falls with speed: a car that coasts faster the faster it goes
  with pytest.raises(AssertionError):
    _check(gi.PEDAL_MAP_V, hold, gi.PEDAL_MAP_K0_V, gi.PEDAL_MAP_K1_V)


def test_known_bad_gain_goes_red():
  k0 = list(gi.PEDAL_MAP_K0_V)
  k0[3] = -1.0                     # negative plant gain: pedal raises the pedal but lowers the accel
  with pytest.raises(AssertionError):
    _check(gi.PEDAL_MAP_V, gi.PEDAL_MAP_HOLD_V, k0, gi.PEDAL_MAP_K1_V)


def test_known_bad_duplicate_node_goes_red():
  v = list(gi.PEDAL_MAP_V)
  v[4] = v[3]
  with pytest.raises(AssertionError):
    _check(v, gi.PEDAL_MAP_HOLD_V, gi.PEDAL_MAP_K0_V, gi.PEDAL_MAP_K1_V)


def test_switch_default_off():
  assert gi.PEDAL_MAP_FIT_ENABLED is False


def test_zero_ask_is_the_hold():
  for v, h in ((10., 0.085), (16., 0.112), (20., 0.128), (30., 0.187)):
    assert abs(gi.get_pedal_map_command(0., v) - h) < 1e-9


def test_map_is_exactly_deployed_below_the_blend():
  for v in (0., 3., 5., 8.):
    for a in (-0.5, 0., 0.2, 0.6, 1.2):
      assert gi.get_pedal_map_command(a, v) == gi.get_pedal_command(a, v)


def test_map_never_exceeds_the_ceiling():
  for v in np.arange(0., 40.1, 1.0):
    for a in np.arange(0., 1.6, 0.05):
      assert gi.get_pedal_map_command(a, v) <= gi.get_personality_ceiling(v) + 1e-12


def test_map_at_the_measured_knee():
  # v=16 m/s: hold 0.112, k0 3.441, k1 7.269. ask 0.3 -> d = (-3.441 + sqrt(3.441^2 + 2*7.269*0.3))/7.269
  d = (-3.441 + np.sqrt(3.441 ** 2 + 2 * 7.269 * 0.3)) / 7.269
  assert abs(gi.get_pedal_map_command(0.3, 16.) - (0.112 + d)) < 1e-9
  # the old linear law asked 0.165 there: the map adds +19 % pedal at this point
  assert gi.get_pedal_map_command(0.3, 16.) > gi.get_pedal_command(0.3, 16.)


# *** 0060 runtime enable: /data/pedal_map_on (no libparams rebuild, no reboot) ***
def _flag(tmp_path, name="pedal_map_on", **kw):
  return gi.PedalMapRuntimeEnable(path=str(tmp_path / name), **kw)


def test_runtime_flag_absent_file_is_off(tmp_path):
  f = _flag(tmp_path, build_on=False)
  assert f.on() is False
  for frame in range(0, 2000, 7):
    assert f.update(frame) is False


def test_runtime_flag_file_arms_without_a_rebuild(tmp_path):
  (tmp_path / "pedal_map_on").write_text("")
  f = _flag(tmp_path, build_on=False)
  assert f.on() is True
  assert f.update(0) is True


def test_runtime_flag_is_re_read_at_the_slow_cadence_not_every_frame(tmp_path):
  f = _flag(tmp_path, build_on=False)
  assert f.update(0) is False
  (tmp_path / "pedal_map_on").write_text("")
  n = gi.PEDAL_MAP_FILE_CHECK_FRAMES
  assert f.update(n - 1) is False          # never on the very next frame
  assert f.update(n) is True               # first read after the cadence elapses
  (tmp_path / "pedal_map_on").unlink()
  assert f.update(2 * n - 1) is True
  assert f.update(2 * n) is False


def test_runtime_flag_file_cannot_arm_when_the_build_vetoes_it(tmp_path):
  (tmp_path / "pedal_map_on").write_text("")
  f = _flag(tmp_path, build_on=False, arms=False)
  assert f.on() is False
  assert f.update(10 * gi.PEDAL_MAP_FILE_CHECK_FRAMES) is False


def test_runtime_flag_build_switch_still_arms_it(tmp_path):
  # the review/replay arm: the constant alone turns it on with no file at all
  f = _flag(tmp_path, build_on=True)
  assert f.on() is True and f.update(0) is True


def test_runtime_flag_never_raises(tmp_path):
  assert gi.pedal_map_file_on("\0bad path") is False
  f = gi.PedalMapRuntimeEnable(path="\0bad path", build_on=False)
  assert f.on() is False and f.update(0) is False
  assert f.update(10 ** 6) is False


# --- through the real controller: absent file == the shipped law, bit for bit ---------------
def _drive(CI, seq):
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _Fca11CS, _fca11_cam_frame
  from opendbc.car import structs
  cs = _Fca11CS(cam=(0, _fca11_cam_frame()))
  words = []
  for f, (accel, v) in enumerate(seq):
    cc = structs.CarControl()
    cc.enabled = cc.latActive = cc.longActive = True
    cc.actuators.accel = accel
    cs.out.vEgo = v
    sends = CI.CC.create_gas_command(cc.as_reader(), cs, f, 0)
    d = [bytes(dat) for addr, dat, _ in sends if addr in (0x200, 0x700)]
    words.append(None if not d else (d[0][0] << 8) | d[0][1])
  return words


SEQ = [(0.3, 11.0), (0.5, 14.0), (0.2, 18.0), (0.6, 22.0), (0.1, 26.0)] * 8


def test_absent_file_is_bit_identical_off(tmp_path):
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _get_ci_fca11
  CarInterface, CP, CP_SP = _get_ci_fca11("0")
  CI = CarInterface(CP, CP_SP)
  CI.CC.pedal_map_enable = _flag(tmp_path, build_on=False)          # absent file
  with mock.patch.object(gi, "PEDAL_MAP_FIT_ENABLED", False):
    a = _drive(CI, SEQ)
  CI2 = CarInterface(CP, CP_SP)
  CI2.CC.pedal_map_enable = _flag(tmp_path, build_on=False, arms=False)   # hard veto: the shipped law
  with mock.patch.object(gi, "PEDAL_MAP_FIT_ENABLED", False):
    b = _drive(CI2, SEQ)
  assert a == b and any(w is not None for w in a)


def test_file_arms_the_map_through_the_controller(tmp_path):
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _get_ci_fca11
  CarInterface, CP, CP_SP = _get_ci_fca11("0")
  CI = CarInterface(CP, CP_SP)
  CI.CC.pedal_map_enable = _flag(tmp_path, build_on=False)
  with mock.patch.object(gi, "PEDAL_MAP_FIT_ENABLED", False):
    off = _drive(CI, SEQ)
  (tmp_path / "pedal_map_on").write_text("")
  CI2 = CarInterface(CP, CP_SP)
  CI2.CC.pedal_map_enable = _flag(tmp_path, build_on=False)
  with mock.patch.object(gi, "PEDAL_MAP_FIT_ENABLED", False):
    on = _drive(CI2, SEQ)
  diffs = [abs(x - y) for x, y in zip(on, off) if x is not None and y is not None]
  assert max(diffs) >= 2, max(diffs)          # >1 wire count: the map really ran


def test_hold_fit_clamp_still_applies_below_the_blend_when_the_map_is_on(tmp_path):
  """P2 review finding: with HyundaiPedalHoldFit=1 the map being ON must not drop the fitted-hold clamp below the blend
  (v < PEDAL_MAP_BLEND_HI_V): 0-8 m/s must stay the shipped OFF law; the map may only differ at/above 8 m/s."""
  from opendbc.sunnypilot.car.hyundai.tests.test_gas_interceptor import _get_ci_fca11
  low = [(0.3, 2.0), (0.5, 4.0), (0.2, 5.5), (0.6, 7.0), (0.1, 3.0)] * 8
  CarInterface, CP, CP_SP = _get_ci_fca11("0")
  (tmp_path / "pedal_map_on").write_text("")
  res = {}
  for name, arms in (("off", False), ("on", True)):          # off arm = the build veto: the file is ignored
    CI = CarInterface(CP, CP_SP)
    CI.CC.hold_fit = True
    CI.CC.pedal_map_enable = _flag(tmp_path, build_on=False, arms=arms)
    with mock.patch.object(gi, "PEDAL_MAP_FIT_ENABLED", False):
      res[name] = _drive(CI, low)
  assert res["on"] == res["off"] and any(w is not None for w in res["on"])

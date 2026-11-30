"""0060 positive-ask pedal map: table sanity, monotonicity, ceiling, and known-bad variants.

Pure-function tests: no car interface, no params, no CAN. The replay in
wsSTOP/pedalmap/replay_pedalmap.py is what proves the OFF path bit-identical on logged data.
"""
import numpy as np
import pytest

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

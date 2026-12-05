"""Lane TA (2026-12-05): the deferred-pulse turn-desire gate and the "Turn assist ending: steer" warning.
See sunnypilot/selfdrive/controls/lib/turn_desire_gate.py and F-TURNASSIST-2026-12-05."""
import random

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib import turn_desire_gate as tdg
from openpilot.sunnypilot.selfdrive.controls.lib.turn_desire_gate import TurnDesireGate, TurnAssistWarning, gate_open, plan_speeds

L, R, N = 1, 2, 0
GO = (5.0, 4.0)        # plan v(3.9 s), min plan v
STOP_PLAN = (0.5, 0.0)
FAR_STOP = (3.0, 0.4)  # moving at 3.9 s, a stop later in the 10-s plan
WARM = [(N, False, 3.0, GO, False)] * 12  # driving, no blinker: the open history the onset check needs


def alive():
  return False


def run(g, frames):
  """frames: list of (direction, standstill, v, plan, blinker)."""
  return [g.update(*f) for f in frames]


def edges(out):
  return [i for i, d in enumerate(out) if d != N and (i == 0 or out[i - 1] != d)]


def test_open_rule():
  assert gate_open(False, 2.0, GO)
  assert not gate_open(True, 2.0, GO)            # standstill
  assert not gate_open(False, 0.99, GO)          # rolling under 1 m/s
  assert gate_open(False, 1.0, (1.0, 1.0))       # thresholds inclusive
  assert not gate_open(False, 2.0, (0.99, 3.0))  # plan v(3.9 s)
  assert not gate_open(False, 2.0, FAR_STOP)     # the stricter rule: a stop anywhere in the 10-s plan
  assert not gate_open(False, 2.0, None)
  assert not gate_open(False, float('nan'), GO)


def test_plan_speeds_parser():
  import numpy as np
  plan = np.zeros((1, 33, 15), np.float32)
  plan[0, :, 3] = np.linspace(5, 2, 33)
  ps = plan_speeds({'plan': plan}, 3)
  assert ps is not None and ps[0] == pytest.approx(plan[0, 20, 3]) and ps[1] == pytest.approx(2.0)
  plan[0, 5, 3] = np.nan
  assert plan_speeds({'plan': plan}, 3) is None
  assert plan_speeds({}, 3) is None


def test_moving_onset_passes_on_b5_frame():
  g = TurnDesireGate(N, killed_fn=alive)
  out = run(g, WARM + [(L, False, 3.0, GO, True)] * 50)
  assert edges(out) == [12] and all(d == L for d in out[12:])


def test_onset_needs_a_stable_open():
  g = TurnDesireGate(N, killed_fn=alive)
  flicker = [(N, False, 1.8, (1.6, 1.6), False), (N, False, 1.8, (1.0, 0.9), False)] * 6  # c9 571.3-571.5 style plan flicker
  out = run(g, flicker + [(L, False, 1.8, (1.3, 1.2), True)] + [(L, False, 1.8, (0.6, 0.5), True)] * 30)
  assert edges(out) == []


def test_standstill_onset_is_deferred_then_fires_once_when_moving():
  g = TurnDesireGate(N, killed_fn=alive)
  frames = [(L, True, 0.0, STOP_PLAN, True)] * 300                      # blinker on at a red light: 15 s
  frames += [(L, False, 0.5, (0.8, 0.0), True)] * 10                     # creeping: closed
  frames += [(L, False, 2.0, GO, True)] * 40                             # under way
  out = run(g, frames)
  e = edges(out)
  assert e == [310 + tdg.OPEN_CONFIRM_FRAMES - 1]                       # after 10 open frames in a row
  assert all(d == N for d in out[:e[0]]) and all(d == L for d in out[e[0]:])


def test_plan_stop_defers_even_when_rolling():
  g = TurnDesireGate(N, killed_fn=alive)
  out = run(g, WARM + [(L, False, 1.8, (1.28, 0.2), True)] * 40)        # the c9 571.51 case: v 1.84, the plan stops
  assert edges(out) == []
  out = run(g, [(L, False, 1.8, FAR_STOP, True)] * 40)
  assert edges(out) == []


def test_dropped_when_the_blinker_goes_off():
  g = TurnDesireGate(N, killed_fn=alive)
  out = run(g, [(L, True, 0.0, STOP_PLAN, True)] * 50 + [(N, False, 3.0, GO, False)] * 100)
  assert edges(out) == []


def test_timeout_counts_moving_time_only():
  g = TurnDesireGate(N, killed_fn=alive)
  long_red = [(L, True, 0.0, STOP_PLAN, True)] * (tdg.DEFER_TIMEOUT_FRAMES + 400)  # standstill does not age it
  out = run(g, long_red + [(L, False, 3.0, GO, True)] * 20)
  assert len(edges(out)) == 1
  g = TurnDesireGate(N, killed_fn=alive)
  slow_roll = [(L, False, 3.0, STOP_PLAN, True)] * (tdg.DEFER_TIMEOUT_FRAMES + 2)  # moving but closed: ages out
  out = run(g, [(L, True, 0.0, STOP_PLAN, True)] + slow_roll + [(L, False, 3.0, GO, True)] * 40)
  assert edges(out) == [] and g.state == tdg.DROPPED


def test_rearm_once_at_a_stop_after_a_passed_onset():
  g = TurnDesireGate(N, killed_fn=alive)
  frames = WARM + [(L, False, 4.0, GO, True)] * 40                       # 12..51: the onset passes while rolling
  frames += [(L, True, 0.0, STOP_PLAN, True)] * 200                      # 52..251: stops, waits
  frames += [(L, False, 2.0, GO, True)] * 60                             # 252..311: launch: one fresh pulse
  frames += [(L, True, 0.0, STOP_PLAN, True)] * 200                      # stops again, same blinker: no second re-arm
  frames += [(L, False, 2.0, GO, True)] * 60
  out = run(g, frames)
  e = edges(out)
  assert e == [12, 252 + tdg.OPEN_CONFIRM_FRAMES - 1]
  assert all(out[k] == N for k in range(52, 252))                        # nothing reaches the model at the stop


def test_rearmed_pulse_waits_for_the_old_one_to_leave_the_queue():
  g = TurnDesireGate(N, killed_fn=alive)
  frames = WARM + [(L, False, 4.0, GO, True)] * 20 + [(L, True, 0.0, STOP_PLAN, True)] * 10 + [(L, False, 2.0, GO, True)] * 200
  e = edges(run(g, frames))
  assert len(e) == 2 and e[0] == 12 and tdg.ISOLATION_FRAMES <= e[1] - e[0] <= tdg.ISOLATION_FRAMES + 1


def test_direction_change_is_a_new_b5_episode():
  g = TurnDesireGate(N, killed_fn=alive)
  out = run(g, WARM + [(L, False, 3.0, GO, True)] * 10 + [(R, False, 3.0, GO, True)] * 10)
  assert edges(out) == [12, 22] and out[-1] == R


def test_kill_file_gives_b5_behaviour(tmp_path):
  f = tmp_path / "turn_gate_off"
  f.write_text("")
  assert tdg.turn_gate_killed(str(f)) and not tdg.turn_gate_killed(str(tmp_path / "absent"))
  g = TurnDesireGate(N, killed_fn=lambda: tdg.turn_gate_killed(str(f)))
  out = run(g, [(L, True, 0.0, STOP_PLAN, True)] * 30)
  assert edges(out) == [0]                                               # B5: the pulse at standstill


def test_kill_file_stat_once_per_episode():
  calls = []
  g = TurnDesireGate(N, killed_fn=lambda: calls.append(1) or False)
  run(g, [(L, True, 0.0, STOP_PLAN, True)] * 100 + [(N, False, 3.0, GO, False)] * 5 + [(R, False, 3.0, GO, True)] * 100)
  assert len(calls) == 2


def _b5_edges(dirs):
  return [i for i, d in enumerate(dirs) if d != N and (i == 0 or dirs[i - 1] != d)]


@pytest.mark.parametrize("seed", range(30))
def test_fuzz_never_more_than_b5_plus_one_per_blinker_episode(seed):
  rnd = random.Random(seed)
  g = TurnDesireGate(N, killed_fn=alive)
  dirs, outs, ss, vs, blk = [], [], [], [], []
  d, s, v, b = N, False, 3.0, False
  for _ in range(4000):
    r = rnd.random()
    if r < 0.01:
      b = not b
    if r < 0.02:
      d = rnd.choice([L, R]) if b else N
    if rnd.random() < 0.01:
      s = not s
    v = 0.0 if s else max(0.0, min(9.0, v + rnd.uniform(-0.5, 0.5)))
    plan = rnd.choice([GO, GO, STOP_PLAN, FAR_STOP, (1.0, 1.0), None])
    dd = d if b else N
    outs.append(g.update(dd, s, v, plan, b))
    dirs.append(dd); ss.append(s); vs.append(v); blk.append(b)
  b5 = set(_b5_edges(dirs))
  ta = _b5_edges(outs)
  assert all(o in (N, x) for o, x in zip(outs, dirs))                    # the B5 direction or none, nothing else
  extra = [i for i in ta if i not in b5]
  assert all(not ss[i] and vs[i] >= 1.0 for i in extra)                 # never at standstill / under 1 m/s
  ep, ep_of = 0, []
  for i, bb in enumerate(blk):
    if bb and (i == 0 or not blk[i - 1]):
      ep += 1
    ep_of.append(ep)
  for e_id in {ep_of[i] for i in extra}:                                 # per blinker episode: <= B5 pulses + 1
    assert sum(1 for i in ta if ep_of[i] == e_id) <= sum(1 for i in b5 if ep_of[i] == e_id) + 1
  for a, c in zip(ta, ta[1:]):                                           # a non-B5 pulse is isolated from the previous one
    if c not in b5:
      assert c - a >= tdg.ISOLATION_FRAMES


def test_param_off_is_b5():
  """LaneTurnDesire = 0: get_turn_direction() is none every frame, so the gate outputs none (and the kill file is never read)."""
  def boom():
    raise AssertionError("kill file read with the param off")
  g = TurnDesireGate(N, killed_fn=boom)
  assert all(g.update(N, s, v, p, b) == N for s, v, p, b in [(True, 0.0, None, True), (False, 3.0, GO, True)] * 500)


# ---- the warning
def _warn_run(w, n, ang=45.0, direction=L, blinker=True, t0=0):
  return [w.update(direction, t0 + k * tdg.MODEL_DT_NS, ang, blinker and direction == L, blinker and direction == R) for k in range(n)]


def test_warning_fires_at_age_80_while_turning():
  w = TurnAssistWarning(N, L)
  out = _warn_run(w, 200)
  first = out.index(True)
  assert first == tdg.WARN_AGE_FRAMES
  assert all(out[first:tdg.WARN_END_FRAMES]) and not any(out[tdg.WARN_END_FRAMES:])


def test_warning_needs_the_wheel_turned_toward_the_turn():
  assert not any(_warn_run(TurnAssistWarning(N, L), 200, ang=10.0))
  assert not any(_warn_run(TurnAssistWarning(N, L), 200, ang=-45.0))   # a left turn with the wheel turned right
  assert any(_warn_run(TurnAssistWarning(N, L), 200, ang=-45.0, direction=R))  # right turn: negative angle is toward it


def test_warning_clears_on_blinker_off_and_resets_per_episode():
  w = TurnAssistWarning(N, L)
  _warn_run(w, 90)
  assert w.active
  assert not w.update(L, 90 * tdg.MODEL_DT_NS, 45.0, False, False)
  assert not w.update(N, 91 * tdg.MODEL_DT_NS, 45.0, False, False)
  out = _warn_run(w, 100, t0=200 * tdg.MODEL_DT_NS)
  assert out.index(True) == tdg.WARN_AGE_FRAMES


def test_warning_needs_age_80():
  w = TurnAssistWarning(N, L)
  assert not any(_warn_run(w, tdg.WARN_AGE_FRAMES))

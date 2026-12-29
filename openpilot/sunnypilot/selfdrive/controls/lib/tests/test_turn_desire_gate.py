"""Lane TA (2026-12-05): Lane Turn Desire's lower speed bound (the deferred-pulse gate) and the "Turn assist ending: steer" warning.
See sunnypilot/selfdrive/controls/lib/turn_desire_gate.py and F-TURNASSIST-2026-12-05. Since 2026-12-29 (row 225) LaneTurnController runs
the gate inside update_lane_turn, so DesireHelper.desire / lane_turn_direction are what the model gets, as upstream; LaneTurnDesire and
LaneTurnValue are its only settings and the kill file /data/turn_gate_off is retired."""
import os
import random

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib import turn_desire_gate as tdg
from openpilot.sunnypilot.selfdrive.controls.lib.turn_desire_gate import TurnDesireGate, TurnAssistWarning, gate_open, plan_speeds

L, R, N = 1, 2, 0
GO = (5.0, 4.0)        # plan v(3.9 s), min plan v
STOP_PLAN = (0.5, 0.0)
FAR_STOP = (3.0, 0.4)  # moving at 3.9 s, a stop later in the 10-s plan
WARM = [(N, False, 3.0, GO, False)] * 12  # driving, no blinker: the open history the onset check needs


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
  g = TurnDesireGate(N)
  out = run(g, WARM + [(L, False, 3.0, GO, True)] * 50)
  assert edges(out) == [12] and all(d == L for d in out[12:])


def test_onset_needs_a_stable_open():
  g = TurnDesireGate(N)
  flicker = [(N, False, 1.8, (1.6, 1.6), False), (N, False, 1.8, (1.0, 0.9), False)] * 6  # c9 571.3-571.5 style plan flicker
  out = run(g, flicker + [(L, False, 1.8, (1.3, 1.2), True)] + [(L, False, 1.8, (0.6, 0.5), True)] * 30)
  assert edges(out) == []


def test_standstill_onset_is_deferred_then_fires_once_when_moving():
  g = TurnDesireGate(N)
  frames = [(L, True, 0.0, STOP_PLAN, True)] * 300                      # blinker on at a red light: 15 s
  frames += [(L, False, 0.5, (0.8, 0.0), True)] * 10                     # creeping: closed
  frames += [(L, False, 2.0, GO, True)] * 40                             # under way
  out = run(g, frames)
  e = edges(out)
  assert e == [310 + tdg.OPEN_CONFIRM_FRAMES - 1]                       # after 10 open frames in a row
  assert all(d == N for d in out[:e[0]]) and all(d == L for d in out[e[0]:])


def test_plan_stop_defers_even_when_rolling():
  g = TurnDesireGate(N)
  out = run(g, WARM + [(L, False, 1.8, (1.28, 0.2), True)] * 40)        # the c9 571.51 case: v 1.84, the plan stops
  assert edges(out) == []
  out = run(g, [(L, False, 1.8, FAR_STOP, True)] * 40)
  assert edges(out) == []


def test_dropped_when_the_blinker_goes_off():
  g = TurnDesireGate(N)
  out = run(g, [(L, True, 0.0, STOP_PLAN, True)] * 50 + [(N, False, 3.0, GO, False)] * 100)
  assert edges(out) == []


def test_timeout_counts_moving_time_only():
  g = TurnDesireGate(N)
  long_red = [(L, True, 0.0, STOP_PLAN, True)] * (tdg.DEFER_TIMEOUT_FRAMES + 400)  # standstill does not age it
  out = run(g, long_red + [(L, False, 3.0, GO, True)] * 20)
  assert len(edges(out)) == 1
  g = TurnDesireGate(N)
  slow_roll = [(L, False, 3.0, STOP_PLAN, True)] * (tdg.DEFER_TIMEOUT_FRAMES + 2)  # moving but closed: ages out
  out = run(g, [(L, True, 0.0, STOP_PLAN, True)] + slow_roll + [(L, False, 3.0, GO, True)] * 40)
  assert edges(out) == [] and g.state == tdg.DROPPED


def test_rearm_once_at_a_stop_after_a_passed_onset():
  g = TurnDesireGate(N)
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
  g = TurnDesireGate(N)
  frames = WARM + [(L, False, 4.0, GO, True)] * 20 + [(L, True, 0.0, STOP_PLAN, True)] * 10 + [(L, False, 2.0, GO, True)] * 200
  e = edges(run(g, frames))
  assert len(e) == 2 and e[0] == 12 and tdg.ISOLATION_FRAMES <= e[1] - e[0] <= tdg.ISOLATION_FRAMES + 1


def test_direction_change_is_a_new_b5_episode():
  g = TurnDesireGate(N)
  out = run(g, WARM + [(L, False, 3.0, GO, True)] * 10 + [(R, False, 3.0, GO, True)] * 10)
  assert edges(out) == [12, 22] and out[-1] == R


def test_the_retired_kill_file_changes_nothing(monkeypatch):
  asked = []
  stat, exists = os.stat, os.path.exists
  monkeypatch.setattr(os, "stat", lambda p, *a, **k: (asked.append(str(p)), stat("/" if str(p) == "/data/turn_gate_off" else p, *a, **k))[1])
  monkeypatch.setattr(os.path, "exists", lambda p: (asked.append(str(p)), str(p) == "/data/turn_gate_off" or exists(p))[1])
  out = run(TurnDesireGate(N), [(L, True, 0.0, STOP_PLAN, True)] * 30)
  dh = _dh()
  dh_out = _dh_run(dh, [(0.0, True, True, STOP_PLAN)] * 30)
  monkeypatch.undo()
  assert edges(out) == [] and not any(d for _, d, _ in dh_out)           # no pulse at the standstill: B5 sent one on the first frame
  assert "/data/turn_gate_off" not in asked                               # nothing even asks for it


def test_no_file_is_read_per_episode_or_frame(monkeypatch):
  def boom(*_a, **_k):
    raise AssertionError("the gate reads no file")
  g = TurnDesireGate(N)
  with monkeypatch.context() as m:       # undone before pytest reports: it asks os.path itself
    m.setattr(os, "stat", boom)
    m.setattr(os.path, "exists", boom)
    run(g, [(L, True, 0.0, STOP_PLAN, True)] * 100 + [(N, False, 3.0, GO, False)] * 5 + [(R, False, 3.0, GO, True)] * 100)


def _b5_edges(dirs):
  return [i for i, d in enumerate(dirs) if d != N and (i == 0 or dirs[i - 1] != d)]


@pytest.mark.parametrize("seed", range(30))
def test_fuzz_never_more_than_b5_plus_one_per_blinker_episode(seed):
  rnd = random.Random(seed)
  g = TurnDesireGate(N)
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
  """LaneTurnDesire = 0: no turn is asked for, so the gate outputs none."""
  g = TurnDesireGate(N)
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


# ---- sign-off 10 follow-up: SF2 (re-arm window), N3 (pinned values), SF3 (DesireHelper / modeld wiring)
def test_forgotten_blinker_no_second_pulse_minutes_later():
  """Probe P1: a pulse passes, 3 minutes of driving with the blinker left on, then a stop and a launch: no second turn pulse
  (93c18120e3 re-armed at the first stop of the episode however late it came)."""
  g = TurnDesireGate(N)
  fr = WARM + [(L, False, 5.0, GO, True)] * (20 * 180) + [(L, True, 0.0, STOP_PLAN, True)] * 200 + [(L, False, 2.0, GO, True)] * 60
  assert edges(run(g, fr)) == [12]


def test_rearm_needs_the_stop_to_begin_within_30_s_of_the_pulse():
  assert tdg.REARM_WINDOW_FRAMES == 600  # 30 s at 20 Hz; the corpus re-arms begin their stop 3.0-9.5 s after the pulse
  for moving, n_pulses in ((599, 2), (600, 1)):  # the stop begins 29.95 s / 30.0 s after the pulse frame
    g = TurnDesireGate(N)
    fr = WARM + [(L, False, 5.0, GO, True)] * moving + [(L, True, 0.0, STOP_PLAN, True)] * 50 + [(L, False, 2.0, GO, True)] * 200
    assert len(edges(run(g, fr))) == n_pulses, moving


def test_rearm_is_reset_per_blinker_episode():
  g = TurnDesireGate(N)
  ep = [(L, False, 4.0, GO, True)] * 40 + [(L, True, 0.0, STOP_PLAN, True)] * 100 + [(L, False, 2.0, GO, True)] * 200
  off = [(N, False, 4.0, GO, False)] * 20
  e = edges(run(g, WARM + ep + off + ep))
  assert e == [12, 161, 372, 521]  # onset, re-armed at the launch, then the same again in the next blinker episode


def test_constants_pinned():
  assert (tdg.V_EGO_MIN, tdg.PLAN_V_MIN, tdg.PLAN_IDX) == (1.0, 1.0, 20)
  assert (tdg.OPEN_CONFIRM_FRAMES, tdg.ISOLATION_FRAMES, tdg.DEFER_TIMEOUT_FRAMES, tdg.REARM_WINDOW_FRAMES) == (10, 132, 500, 600)
  assert (tdg.WARN_AGE_FRAMES, tdg.WARN_END_FRAMES, tdg.WARN_ANGLE_DEG, tdg.MODEL_DT_NS) == (80, 160, 20.0, 50_000_000)


def test_warning_fires_4_0_s_after_the_desire_reached_the_model():
  w = TurnAssistWarning(N, L)
  first = next(k for k in range(200) if w.update(L, k * 50_000_000, 45.0, True, False))
  assert first * 50_000_000 == 4_000_000_000  # 1 s before the pulse leaves the model's 100-frame window


def _dh(enabled=True, value=None):
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LANE_CHANGE_SPEED_MIN
  dh = DesireHelper()
  ltc = dh.lane_turn_controller
  ltc.read_params = lambda: None
  ltc.enabled, ltc.lane_turn_value = enabled, LANE_CHANGE_SPEED_MIN if value is None else value
  return dh


def _cs(v, ss, left, right=False, **kw):
  from types import SimpleNamespace
  return SimpleNamespace(**{**dict(vEgo=v, standstill=ss, leftBlinker=left, rightBlinker=right, leftBlindspot=False, rightBlindspot=False,
                                   steeringPressed=False, steeringTorque=0.0, brakePressed=False), **kw})


def _dh_run(dh, frames):
  """per frame: does the driver ask for a turn, the model's desire input, the published laneTurnDirection"""
  out = []
  for v, ss, left, plan in frames:
    dh.update(_cs(v, ss, left), True, 0.0, plan_v=plan)
    out.append((dh.turn_asked, int(dh.desire), int(dh.lane_turn_direction)))
  return out


def _rising(xs, val):
  return [i for i, x in enumerate(xs) if x == val and (i == 0 or xs[i - 1] != val)]


def test_desire_helper_feeds_the_model_the_gated_desire():
  """SF3 / mutant M14: at a standstill with the blinker on the driver asks for a turn but the model gets none; at the launch the
  model gets exactly one turnLeft rising edge."""
  from openpilot.cereal import log
  TL, NONE = int(log.Desire.turnLeft), int(log.Desire.none)
  dh = _dh()
  fr = [(3.0, False, False, GO)] * 12 + [(0.0, True, False, STOP_PLAN)] * 20 + [(0.0, True, True, STOP_PLAN)] * 100
  fr += [(2.0, False, True, GO)] * 40
  out = _dh_run(dh, fr)
  stop = out[32:132]
  # turn_asked (Blendful lets go on it) keeps the one-frame gap upstream's desire has every turn_repulse (98) frames
  assert [i for i, (asked, _, _) in enumerate(stop) if not asked] == [dh.turn_repulse - 1]
  assert all(d == NONE and t == N for _, d, t in stop)       # the model and laneTurnDirection get nothing at the stop
  assert _rising([d for _, d, _ in out], TL) == [132 + tdg.OPEN_CONFIRM_FRAMES - 1]
  assert _rising([t for _, _, t in out], L) == [132 + tdg.OPEN_CONFIRM_FRAMES - 1]


def test_desire_helper_tells_the_gate_the_car_is_stopped():
  """SF3 / mutant M15: the re-arm needs DesireHelper to pass carState.standstill to the gate."""
  from openpilot.cereal import log
  TL = int(log.Desire.turnLeft)
  dh = _dh()
  fr = [(4.0, False, False, GO)] * 12 + [(4.0, False, True, GO)] * 40 + [(0.0, True, True, STOP_PLAN)] * 100
  fr += [(2.0, False, True, GO)] * 200
  model = [d for _, d, _ in _dh_run(dh, fr)]
  assert _rising(model, TL) == [12, 152 + tdg.OPEN_CONFIRM_FRAMES - 1]


def test_desire_helper_param_off_is_b5():
  dh = _dh(enabled=False)
  calls = []
  dh.lane_turn_controller.turn_gate.update = lambda *a, **k: calls.append(1)
  dh.lane_turn_controller.turn_gate.reset = lambda: None
  fr = [(0.0, True, True, STOP_PLAN)] * 50 + [(3.0, False, True, GO)] * 50 + [(3.0, False, False, GO)] * 10
  out = _dh_run(dh, fr)
  assert not any(asked or d or t for asked, d, t in out) and calls == []


def test_a_held_turn_gets_one_pulse_and_no_repulse():
  """upstream sends a held turn desire again every turn_repulse frames; the fork's model gets one pulse per turn (rows 168, 225)"""
  from openpilot.cereal import log
  dh = _dh()
  out = _dh_run(dh, [(3.0, False, False, GO)] * 12 + [(3.0, False, True, GO)] * 400)
  assert _rising([d for _, d, _ in out], int(log.Desire.turnLeft)) == [12] and all(d for _, d, _ in out[12:])


def test_lane_turn_value_is_the_upper_bound_and_the_gate_the_lower():
  """one window, two edges: LaneTurnValue (the setting) above, the gate's 1 m/s and no-stop-in-the-plan below"""
  from openpilot.cereal import log
  TL = int(log.Desire.turnLeft)
  for value in (4.0, 8.0):
    dh = _dh(value=value)
    out = {}
    for v in (0.5, 0.99, 1.0, 3.99, 4.0, 7.99, 8.0):
      for _ in range(20):
        dh.update(_cs(v, False, False), True, 0.0, plan_v=GO)
      for _ in range(20):
        dh.update(_cs(v, False, True), True, 0.0, plan_v=GO)
      out[v] = int(dh.desire) == TL
    assert out == {v: 1.0 <= v < value for v in out}, value


def test_upstreams_own_call_is_upstreams_rule():
  """update_lane_turn as upstream calls it (no standstill flag): LaneTurnValue alone, the gate is not stepped. DesireHelper without
  a standstill flag on the car state (upstream's own tests) is the same."""
  from openpilot.cereal import log
  dh = _dh()
  ltc = dh.lane_turn_controller
  ltc.turn_gate.update = lambda *a, **k: 1 / 0
  ltc.update_lane_turn(False, False, True, False, 0.0)
  assert int(ltc.get_turn_direction()) == L
  cs = _cs(0.0, True, True)
  del cs.standstill
  dh.update(cs, True, 0.0)
  assert int(dh.desire) == int(log.Desire.turnLeft)


def _same_as_before_the_fold(seed):
  from openpilot.cereal import log
  from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_SPEED_MIN
  rnd = random.Random(seed)
  dh, gate = _dh(), TurnDesireGate(N)
  ltc = dh.lane_turn_controller
  names = {N: log.Desire.none, L: log.Desire.turnLeft, R: log.Desire.turnRight}
  v, ss, b, frames, seen, goal = 3.0, False, N, 0, set(), 12.0
  for k in range(6000):
    if k % 50 == 0 and rnd.random() < 0.05:
      ltc.enabled = not ltc.enabled
    if rnd.random() < 0.01:
      b = rnd.choice([N, N, L, R])
    if rnd.random() < 0.01:
      goal = rnd.choice([0.0, 0.8, 3.0, 7.0, 12.0, 15.0])
    v += max(-0.3, min(0.3, goal - v))
    ss = v < 0.1
    blind = rnd.random() < 0.005
    plan = rnd.choice([GO] * 12 + [STOP_PLAN, FAR_STOP, None])
    cs = _cs(v, ss, b == L, b == R, leftBlindspot=blind, steeringPressed=rnd.random() < 0.1, steeringTorque=rnd.choice([1.0, -1.0]))
    dh.update(cs, rnd.random() < 0.998, 0.0 if rnd.random() < 0.01 else 1.0, plan_v=plan)
    asked = N if not ltc.enabled or v >= LANE_CHANGE_SPEED_MIN or (b == L and blind) else b
    if not ltc.enabled:
      gate = TurnDesireGate(N)
    given = gate.update(asked, ss, v, plan, b != N) if ltc.enabled else N
    lane_change = log.Desire.none
    if dh.lane_change_state == log.LaneChangeState.laneChangeStarting:
      lane_change = {log.LaneChangeDirection.left: log.Desire.laneChangeLeft,
                     log.LaneChangeDirection.right: log.Desire.laneChangeRight}[dh.lane_change_direction]
    frames = frames + 1 if asked != N else 0
    old_desire = (names[asked] if frames % dh.turn_repulse else log.Desire.none) if asked != N else lane_change
    old_model_desire = names[given] if asked != N else lane_change
    assert (int(dh.desire), int(dh.lane_turn_direction)) == (int(old_model_desire), given), k
    off = dh.lane_change_state == log.LaneChangeState.off
    assert (not dh.turn_asked and off) == (old_desire == log.Desire.none and off), k     # modeld_v2's blendful_active, new and old
    seen |= {what for what, now in (("held back", asked != N and given == N), ("given", given != N),
                                    ("lane change", lane_change != log.Desire.none),
                                    ("held back in a lane change", asked != N and given == N and lane_change != log.Desire.none),
                                    ("upstream's re-pulse frame", frames > 0 and frames % dh.turn_repulse == 0)) if now}
  return seen


def test_fuzz_same_model_input_as_before_the_fold():
  """what the model, laneTurnDirection and Blendful got on 355b5f0069, written out: upstream's own desire (with its re-pulse) for
  Blendful, and for the model the gate's direction while a turn is asked for, else the lane-change desire"""
  seen = set().union(*(_same_as_before_the_fold(seed) for seed in range(12)))
  assert seen == {"held back", "given", "lane change", "held back in a lane change", "upstream's re-pulse frame"}


def test_modeld_feeds_and_publishes_the_gated_desire():
  """SF3: both modeld variants build the model input and publish the turn from DesireHelper as upstream does, and give it the plan."""
  from pathlib import Path
  op = Path(__file__).resolve().parents[5]
  for f in ("sunnypilot/modeld_v2/modeld.py", "selfdrive/modeld/modeld.py"):
    src = (op / f).read_text()
    assert src.count("DH.desire") == 1 and "    desire = DH.desire\n" in src and "vec_desire[desire] = 1" in src, f
    assert "plan_v=plan_speeds(model_output, Plan.VELOCITY.start)" in src, f
    assert "laneTurnDirection = DH.lane_turn_direction\n" in src, f
    assert "clear_turn_desire()  #" not in src and "turn_model.clear_turn_desire()" not in src, f
  src = (op / "sunnypilot/modeld_v2/modeld.py").read_text()
  assert "blendful_active = not DH.turn_asked and DH.lane_change_state == log.LaneChangeState.off\n" in src

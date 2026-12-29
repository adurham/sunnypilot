"""lane launch-style (2026-12-21): the planner launch floor (openpilot/sunnypilot/fork/launch_style.py), unit level.

Pins, against plain inputs (no SubMaster): LongitudinalPersonality is the only setting (row 225: standard has the owner's curve,
relaxed / aggressive upstream's launch; the switch file /data/launch_style_on is retired); ARM only on the standstill
debounce's release with every gate (each gate alone blocks it); the floor = the table on the release clock, capped at 2.0
and by the lifted turn ellipse, rise <= 5 m/s^3; EVERY abort drops the floor to 0 on the same frame and reads PRE-floor
values (the raw model ask, not the post-floor e2e); the scheduled ends (4 s, 8 m/s) fade at <= 1 m/s^3 and end once the
floor is inert; one arm per release; any exception = OFF for the drive; the controlsd relay. Real-planner wiring is in
test_launch_style_planner.py.
"""
import math
import os
import random

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.accel_boost import get_accel_boost

from openpilot.sunnypilot.fork import launch_style as ls
from openpilot.sunnypilot.fork import standstill_launch

DT = 0.05


def good(**kw):
  """A release-frame input that passes every arm gate (a no-lead straight launch, NORMAL / standard, model says go)."""
  base = dict(active=True, v_ego=0.0, standstill=True, raw=0.4, model_stop=False, v4=6.5, v_end=14.0, curv=0.001,
              steer=1.0, blinker=False, gas=False, brake=False, gear_drive=True, personality=1, drive_mode=1, lead_d=None,
              esp=False, mpc=0.6, cruise=2.0, steer_ratio=13.7, wheelbase=2.72)
  base.update(kw)
  return ls.LaunchInputs(**base)


def armed(**kw):
  s = ls.LaunchStyle(enabled=True)
  s.step_floor(0.4, good(**kw))
  s.step_post(True, False, False, False)
  assert s.state == ls.ACTIVE
  return s


def run(s, n, e2e=0.4, **kw):
  """n frames of a launch that keeps every gate passing; returns the e2e candidates the floor produced."""
  out = []
  for k in range(n):
    out.append(s.step_floor(e2e, good(v_ego=min(7.9, 0.2 * k), standstill=False, **kw)))
    s.step_post(False, False, False, False)
  return out


# --- constants and origin --------------------------------------------------------------------------------------------------
def test_constants_are_pinned():
  assert ls.STYLE_A_MAX == 2.0 and ls.STYLE_T_END == 4.0 and ls.STYLE_V_END == 8.0
  assert ls.STYLE_RISE_JERK == 5.0 and ls.STYLE_FADE_JERK == 1.0
  assert ls.ABORT_RAW_MIN == 0.2 and ls.ABORT_RAW_FRAC == 0.5
  assert ls.LEAD_D_MAX == 20.0
  assert ls.LAUNCH_CONFIRM_FRAMES == standstill_launch.LAUNCH_CONFIRM_FRAMES == 10


def test_table_is_his_curve_on_the_release_clock():
  # his NO-LEAD median felt accel (N=39, launch-style-build/out/style_table.json) at t_m = tau - 0.08, capped at 2.0
  h_t = [0.0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5, 2.75, 3.0, 3.25, 3.5, 3.75, 4.0]
  h = [0.20, 0.58, 1.59, 2.06, 2.37, 2.47, 2.42, 2.41, 2.26, 2.23, 1.84, 1.59, 1.36, 1.33, 1.22, 1.21, 1.27]
  for tau, a in zip(ls.STYLE_TAU, ls.STYLE_A):
    want = 0.0 if tau < 0.08 else min(2.0, ls._interp(tau - 0.08, h_t, h))
    assert abs(a - want) <= 0.06, (tau, a, want)
  assert max(ls.STYLE_A) <= ls.STYLE_A_MAX
  assert ls.STYLE_A[0] == 0.0   # the floor starts inert: the release frame's own (>= 0.2) ask leads


# --- the setting: LongitudinalPersonality, nothing else --------------------------------------------------------------------------
P = log.LongitudinalPersonality


def test_the_curve_by_upstreams_personality():
  """the same three values, in the same order of meaning, as upstream's own per-personality functions take"""
  assert ls.get_launch_curve(P.standard) == (ls.STYLE_TAU, ls.STYLE_A) == ls.get_launch_curve()
  assert ls.get_launch_curve(P.relaxed) is None and ls.get_launch_curve(P.aggressive) is None
  assert sorted(P.schema.enumerants.values()) == [0, 1, 2] and ls.PERSONALITY_STANDARD == P.standard
  for p in P.schema.enumerants.values():
    get_accel_boost(p)                 # raises on a value upstream does not know


@pytest.mark.parametrize("p,arms", [(P.aggressive, 0), (P.standard, 1), (P.relaxed, 0)])
def test_the_personality_decides(p, arms):
  s = ls.LaunchStyle()                 # as the planner builds it
  assert s.enabled is True
  s.step_floor(0.4, good(personality=p))
  s.step_post(True, False, False, False)
  assert s.arms == arms and s.latched is bool(arms)


def test_a_change_of_personality_ends_the_launch_on_that_frame():
  for p in (P.aggressive, P.relaxed):
    s = armed()
    run(s, 30, e2e=0.5)
    assert s.floor > 1.9
    assert s.step_floor(0.5, good(v_ego=4.0, standstill=False, personality=p)) == 0.5 and s.state == ls.IDLE


def test_the_retired_switch_file_changes_nothing(monkeypatch):
  asked, exists = [], os.path.exists
  for there in (False, True):
    monkeypatch.setattr(os.path, "exists", lambda f, there=there: (asked.append(str(f)), there if str(f) == "/data/launch_style_on" else exists(f))[1])
    s = ls.LaunchStyle()
    s.step_floor(0.4, good())
    s.step_post(True, False, False, False)
    assert s.enabled is True and s.arms == 1
  monkeypatch.undo()
  assert "/data/launch_style_on" not in asked


@pytest.mark.parametrize("p", [None, 3, -1])
def test_an_unknown_personality_has_no_curve(p):
  assert ls.get_launch_curve(p) is None
  s = ls.LaunchStyle()
  s.step_floor(0.4, good(personality=p))
  s.step_post(True, False, False, False)
  assert s.state == ls.IDLE


# --- arming ---------------------------------------------------------------------------------------------------------------------
def test_arms_on_a_release_with_every_gate_passing():
  s = ls.LaunchStyle(enabled=True)
  assert s.step_floor(0.4, good()) == 0.4
  s.step_post(True, False, False, False)
  assert s.state == ls.ACTIVE and s.latched and s.arms == 1 and s.tau == 0.0


def test_no_release_no_arm():
  s = ls.LaunchStyle(enabled=True)
  for _ in range(100):
    s.step_floor(0.4, good())
    s.step_post(False, False, False, False)
  assert s.state == ls.IDLE and s.arms == 0


@pytest.mark.parametrize("kw", [
  dict(active=False), dict(standstill=False), dict(v_ego=0.11), dict(gas=True), dict(brake=True), dict(gear_drive=False),
  dict(personality=0), dict(personality=2), dict(drive_mode=0), dict(drive_mode=3), dict(drive_mode=2), dict(esp=True),
  dict(blinker=True), dict(steer=15.1), dict(steer=-15.1), dict(curv=0.021), dict(curv=-0.021), dict(lead_d=20.0),
  dict(lead_d=5.0), dict(lead_d=0.0), dict(model_stop=True), dict(raw=0.19), dict(v4=3.99), dict(v4=None),
  dict(v_end=2.99), dict(v_end=None), dict(mpc=0.0), dict(mpc=-0.3), dict(cruise=0.0), dict(raw=float("nan")),
  dict(steer=float("inf")), dict(mpc=float("nan")),
])
def test_each_gate_alone_blocks_the_arm(kw):
  s = ls.LaunchStyle(enabled=True)
  s.step_floor(0.4, good(**kw))
  s.step_post(True, False, False, False)
  assert s.state == ls.IDLE and s.arms == 0, kw


def test_a_far_lead_does_not_block_the_arm():
  s = ls.LaunchStyle(enabled=True)
  s.step_floor(0.4, good(lead_d=20.01))
  s.step_post(True, False, False, False)
  assert s.state == ls.ACTIVE


def test_a_published_stop_on_the_release_frame_blocks_the_arm():
  s = ls.LaunchStyle(enabled=True)
  s.step_floor(0.4, good())
  s.step_post(True, True, False, False)
  assert s.state == ls.IDLE


def test_built_off_stays_off():
  s = ls.LaunchStyle(enabled=False)    # a replay's control arm; the planner reads `enabled` and never steps it
  assert s.enabled is False and s.state == ls.IDLE


# --- the floor ----------------------------------------------------------------------------------------------------------------
def test_floor_follows_the_table_with_rise_slew_and_cap():
  s = armed()
  out = run(s, 79, e2e=0.3)
  fl = [max(0.0, o - 0.3) + 0.3 if o > 0.3 else 0.3 for o in out]
  assert max(out) <= ls.STYLE_A_MAX + 1e-9
  for k in range(1, len(out)):
    assert out[k] - out[k - 1] <= ls.STYLE_RISE_JERK * DT + 1e-9
  # tau 1.0 .. 2.0 s: the floor sits at 2.0 (the cap; the inputs carry 1 deg of steer: the ellipse trims < 1e-3)
  assert all(abs(o - 2.0) < 1e-3 for o in out[20:40])
  assert fl[0] == 0.3                      # first frame after the arm: tau 0.05, table 0.09 < e2e: inert


def test_rise_slew_is_a_working_backstop(monkeypatch):
  # the shipped table's steepest rise is 3.2 m/s^3, so the 5 m/s^3 slew never binds on it; a step table must still be slewed
  monkeypatch.setattr(ls, "STYLE_A", [2.0] * len(ls.STYLE_TAU))
  s = armed()
  out = run(s, 12, e2e=0.0)
  steps = [out[0]] + [out[k] - out[k - 1] for k in range(1, len(out))]
  assert max(steps) <= ls.STYLE_RISE_JERK * DT + 1e-9
  assert out[7] == pytest.approx(2.0, abs=1e-3) and out[6] < 2.0 - 0.2   # 8 frames of 0.25 to reach the step


def test_floor_never_lowers_the_e2e():
  rng = random.Random(3)
  s = armed()
  for k in range(70):
    e = rng.uniform(0.3, 2.5)
    out = s.step_floor(e, good(v_ego=min(7.9, 0.2 * k), standstill=False, raw=max(0.3, 0.6 * s.raw_peak + 0.01)))
    s.step_post(False, False, False, False)
    assert out >= e


def test_floor_capped_by_the_lifted_turn_ellipse():
  # 7 m/s with 30 deg at the wheel: a_y = 49 * 0.5236 / (13.7 * 2.72) = 0.69 -> cap sqrt(4 - 0.47) = 1.88
  cap = ls.style_turn_cap(7.0, 30.0, 13.7, 2.72)
  assert 1.85 < cap < 1.9
  assert ls.style_turn_cap(0.0, 400.0, 13.7, 2.72) == 2.0       # at rest the ellipse is the full budget
  assert ls.style_turn_cap(20.0, 400.0, 13.7, 2.72) == ls.STYLE_TURN_MIN


# --- aborts: same frame, pre-floor inputs ----------------------------------------------------------------------------------------
ABORTS = [
  (dict(active=False), "long_off"), (dict(gas=True), "gas"), (dict(brake=True), "brake"), (dict(gear_drive=False), "gear"),
  (dict(personality=0), "mode"), (dict(drive_mode=2), "mode"), (dict(esp=True), "esp"), (dict(blinker=True), "blinker"),
  (dict(steer=30.5), "steer"), (dict(lead_d=19.0), "lead"), (dict(model_stop=True), "model_stop"),
  (dict(raw=0.19), "raw_low"), (dict(v4=2.9), "intent"), (dict(v_end=1.9), "intent"), (dict(v4=None), "intent"),
  (dict(mpc=0.0), "mpc_le0"), (dict(cruise=-0.1), "cruise_le0"), (dict(raw=float("nan")), "bad_input"),
]


@pytest.mark.parametrize("kw,reason", ABORTS)
def test_every_abort_drops_the_floor_on_the_same_frame(kw, reason):
  s = armed()
  run(s, 30, e2e=0.5)                       # tau 1.5 s: floor at 2.0 (less the 1-deg turn-ellipse trim, < 1e-3)
  assert s.floor == pytest.approx(2.0, abs=1e-3)
  out = s.step_floor(0.5, good(v_ego=4.0, standstill=False, **kw))
  assert out == 0.5 and s.state == ls.IDLE and s.floor == 0.0
  assert ls.EXIT_REASONS[s.exit_reason] == reason


def test_intent_hysteresis_arm_4_abort_3():
  assert ls.ARM_V4_MIN == 4.0 and ls.ABORT_V4_MIN == 3.0
  s = armed()
  for k, v4 in enumerate([3.78, 3.5, 3.01, 5.0, 3.76]):   # the model's own wander on real launches (19f): keeps the latch
    s.step_floor(0.4, good(v_ego=0.1 * k, standstill=False, v4=v4))
    s.step_post(False, False, False, False)
    assert s.state == ls.ACTIVE, v4
  s.step_floor(0.4, good(v_ego=0.5, standstill=False, v4=2.99))
  assert s.state == ls.IDLE and ls.EXIT_REASONS[s.exit_reason] == "intent"
  s2 = ls.LaunchStyle(enabled=True)
  s2.step_floor(0.4, good(v4=3.99))
  s2.step_post(True, False, False, False)
  assert s2.state == ls.IDLE                               # the ARM still needs 4.0


def test_raw_frac_abort_uses_the_raw_peak_not_the_post_floor_ask():
  s = armed(raw=0.4)
  for k in range(20):
    s.step_floor(0.5, good(v_ego=0.2 * k, standstill=False, raw=1.6))
    s.step_post(False, False, False, False)
  assert s.raw_peak == pytest.approx(1.6)
  # the post-floor ask is 2.0 and the e2e handed in is high, but the RAW model ask fell below half its peak: abort
  out = s.step_floor(1.9, good(v_ego=4.0, standstill=False, raw=0.79))
  assert out == 1.9 and s.state == ls.IDLE and ls.EXIT_REASONS[s.exit_reason] == "raw_frac"


def test_raw_low_abort_ignores_a_high_e2e_input():
  s = armed()
  run(s, 10)
  out = s.step_floor(1.7, good(v_ego=1.0, standstill=False, raw=0.1))   # e2e (gate/boost) high, raw model low
  assert out == 1.7 and ls.EXIT_REASONS[s.exit_reason] == "raw_low"


@pytest.mark.parametrize("post,reason", [((True, False, False), "published_stop"), ((False, True, False), "noclose"),
                                         ((False, False, True), "stop_commit")])
def test_post_aborts(post, reason):
  s = armed()
  run(s, 25)
  s.step_floor(0.5, good(v_ego=3.0, standstill=False))
  s.step_post(False, *post)
  assert s.state == ls.IDLE and s.floor == 0.0 and ls.EXIT_REASONS[s.exit_reason] == reason
  assert s.step_floor(0.5, good(v_ego=3.0, standstill=False)) == 0.5   # and stays off (no re-arm without a release)


# --- scheduled ends: fade <= 1 m/s^3, end once inert ------------------------------------------------------------------------------
def test_time_end_fades_at_most_1_m_s3_and_ends_when_inert():
  s = armed()
  out = run(s, 79, e2e=0.3)
  assert s.state == ls.ACTIVE
  out += run(s, 1, e2e=0.3)                 # tau 4.0: the schedule ends, the tail begins
  assert s.state == ls.TAIL and ls.EXIT_REASONS[s.exit_reason] == "t_end"
  tail = run(s, 40, e2e=0.3)
  steps = [tail[k - 1] - tail[k] for k in range(1, len(tail)) if tail[k - 1] > 0.3]
  assert steps and max(steps) <= ls.STYLE_FADE_JERK * DT + 1e-9
  assert s.state == ls.IDLE and ls.EXIT_REASONS[s.exit_reason] == "tail_done"


def test_speed_end_starts_the_tail():
  s = armed()
  run(s, 20)
  s.step_floor(0.5, good(v_ego=8.0, standstill=False))
  assert s.state == ls.TAIL and ls.EXIT_REASONS[s.exit_reason] == "v_end"


def test_tail_ends_at_once_when_the_e2e_is_above_the_floor():
  s = armed()
  run(s, 80, e2e=0.3)
  assert s.state == ls.TAIL
  assert s.step_floor(1.8, good(v_ego=7.0, standstill=False)) == 1.8
  assert s.state == ls.IDLE


def test_the_whole_episode_is_bounded():
  s = armed()
  n = 0
  while s.state != ls.IDLE and n < 400:
    s.step_floor(0.25, good(v_ego=3.0, standstill=False, raw=0.5))
    s.step_post(False, False, False, False)
    n += 1
  # 4.0 s schedule + the fade of <= 2.0 m/s^2 at 1 m/s^3
  assert s.state == ls.IDLE and n * DT <= ls.STYLE_T_END + ls.STYLE_A_MAX / ls.STYLE_FADE_JERK + 2 * DT


def test_one_arm_per_release():
  s = armed()
  for _ in range(200):
    s.step_floor(0.5, good(v_ego=3.0, standstill=False))
    s.step_post(False, False, False, False)
  assert s.arms == 1 and s.state == ls.IDLE


# --- errors ---------------------------------------------------------------------------------------------------------------------
def test_fail_turns_it_off_for_the_drive():
  s = armed()
  run(s, 20)
  s.fail()
  assert s.enabled is False and s.failed is True and s.state == ls.IDLE and s.floor == 0.0
  assert ls.EXIT_REASONS[s.exit_reason] == "error"


# --- helpers ------------------------------------------------------------------------------------------------------------------------
class _Lead:
  def __init__(self, present, d):
    self.present, self.dRel = present, d


def test_nearest_lead():
  assert ls.nearest_lead_d(_Lead(False, 5.0), _Lead(False, 3.0)) is None
  assert ls.nearest_lead_d(_Lead(True, 25.0), _Lead(True, 12.0)) == 12.0
  assert ls.nearest_lead_d(_Lead(True, float("nan")), _Lead(False, 0.0)) == 0.0   # untrusted range = a lead


def test_plan_speed_at():
  t = [10 * (i / 32) ** 2 for i in range(33)]
  v = [0.5 * x for x in t]
  assert ls.plan_speed_at(v, t, 4.0) == pytest.approx(2.0)
  assert ls.plan_speed_at([], [], 4.0) is None
  assert ls.plan_speed_at([1.0, float("nan")], [0.0, 1.0], 0.5) is None


class _SM(dict):
  def __init__(self, latched=True, seen=True, alive=True, valid=True):
    super().__init__()
    self.seen = {'longitudinalPlanSP': seen}
    self.alive = {'longitudinalPlanSP': alive}
    self.valid = {'longitudinalPlanSP': valid}

    class _LS:
      pass

    class _P:
      pass
    p = _P()
    p.launchStyle = _LS()
    p.launchStyle.latched = latched
    self['longitudinalPlanSP'] = p


@pytest.mark.parametrize("kw,want", [(dict(), True), (dict(latched=False), False), (dict(seen=False), False),
                                     (dict(alive=False), False), (dict(valid=False), False)])
def test_relay(kw, want):
  assert ls.relay_launch_style(_SM(**kw)) is want


def test_relay_never_raises():
  assert ls.relay_launch_style(object()) is False


def test_inputs_have_no_nan_tolerance_in_arm():
  for k in ("v_ego", "raw", "steer", "curv", "mpc", "cruise"):
    assert not ls.LaunchStyle(enabled=True)._arm_ok(good(**{k: math.nan}))

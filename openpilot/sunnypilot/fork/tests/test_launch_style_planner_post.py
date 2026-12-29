"""lane launch-style (2026-12-21), review S3: the PLANNER INTEGRATION of the launch-style latch.

`LongitudinalPlanner._launch_style_post` decides when the latch may arm - on the standstill debounce's release of a held stop
(its STANDSTILL rule only: held before the frame, LAUNCH_CONFIRM_FRAMES go frames, never the roll-in rule, never a moving
car), or, for an engagement AT a standstill (the planner was reset, nothing is held), after the SAME 10-frame confirm with
the car still stopped, one try per engagement - and forwards the post-stage aborts. The method is taken from the REAL
planner file (ast; no MPC build needed, so this runs in a bare worktree) and bound to a stub planner, then checked against
an input-terms predicate written here independently (the reviewer's adv_engage.py, F-OPUS-REVIEW-launch-style §4).
The harness carries its own positive controls: the four known-bad variants (confirm at 9, no standstill close, retry per
engagement, roll-in release) must each be caught. The two hooks in update() are pinned by source order.
"""
import ast
import os
import random
import textwrap
import types

import pytest

from openpilot.sunnypilot.fork import launch_style as ls
from openpilot.sunnypilot.fork import standstill_launch

LP_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "selfdrive", "controls", "lib",
                       "longitudinal_planner.py")
LP_SRC = open(LP_FILE).read()
_TREE = ast.parse(LP_SRC)


def _method_src(name: str) -> str:
  nodes = [n for n in ast.walk(_TREE) if isinstance(n, ast.FunctionDef) and n.name == name]
  assert len(nodes) == 1, name
  seg = ast.get_source_segment(LP_SRC, nodes[0])
  assert seg is not None, name
  return textwrap.dedent(seg)


POST_SRC = _method_src("_launch_style_post")
UPDATE_SRC = _method_src("update")
CONFIRM = standstill_launch.LAUNCH_CONFIRM_FRAMES


def _build(src: str = POST_SRC):
  # the two module-level names the method reads, bound exactly as the planner file imports them (pinned below)
  ns = {"LAUNCH_CONFIRM_FRAMES": standstill_launch.LAUNCH_CONFIRM_FRAMES, "LS_IDLE": ls.IDLE}
  exec(compile(src, LP_FILE + ":_launch_style_post", "exec"), ns)
  return ns["_launch_style_post"]


class _LS:
  """Stub latch: records what step_post was handed; goes ACTIVE on a release (so the arm event fires once)."""
  def __init__(self, raise_on_post=False):
    self.state = ls.IDLE
    self.inp = None
    self.calls = []
    self.raise_on_post = raise_on_post

  def step_post(self, release, published_stop, no_close_capping, stop_commit_deepened):
    if self.raise_on_post:
      raise RuntimeError("planted")
    self.calls.append((bool(release), published_stop, no_close_capping, stop_commit_deepened))
    if release:
      self.state = ls.ACTIVE


class _Planner:
  def __init__(self, raise_on_post=False):
    self.launch_style = _LS(raise_on_post)
    self._ls_eng_open = False
    self._ls_eng_go = 0
    self.stop_hold = types.SimpleNamespace(holding=False, run_rollin=False, go_frames=0)
    self.output_should_stop = False
    self.no_close = types.SimpleNamespace(factor=1.0)
    self.events = []
    self.failed = []

  def _launch_style_event(self, name, inp):
    self.events.append(name)

  def _launch_style_failed(self, e):
    self.failed.append(type(e).__name__)


def _frame(fn, p, *, active=True, standstill=True, should_stop=False, held_before=False, holding=False, rollin=False,
           go_frames=0, nc=1.0, deepened=False):
  sl = p.stop_hold
  sl.holding, sl.run_rollin, sl.go_frames = holding, rollin, go_frames
  p.output_should_stop = should_stop
  p.no_close.factor = nc
  fn(p, held_before, standstill, deepened, active)
  return p.launch_style.calls[-1][0]


# --- the debounce release (held stop) ---------------------------------------------------------------------------------------
def test_planner_binds_the_names_this_harness_uses():
  assert "from openpilot.sunnypilot.fork.standstill_launch import" in LP_SRC and "LAUNCH_CONFIRM_FRAMES" in LP_SRC
  assert "IDLE as LS_IDLE" in LP_SRC
  assert CONFIRM == ls.LAUNCH_CONFIRM_FRAMES == 10


def test_debounce_release_needs_every_condition():
  fn = _build()
  base = dict(held_before=True, should_stop=False, holding=False, rollin=False, go_frames=CONFIRM, standstill=True)
  assert _frame(fn, _Planner(), **base) is True
  assert _frame(fn, _Planner(), **{**base, "go_frames": CONFIRM + 1}) is True
  for kw in (dict(held_before=False), dict(should_stop=True), dict(holding=True), dict(rollin=True),
             dict(go_frames=CONFIRM - 1), dict(standstill=False)):
    assert _frame(fn, _Planner(), **{**base, **kw}) is False, kw


# --- engage at standstill ---------------------------------------------------------------------------------------------------
def test_engage_at_standstill_releases_on_the_tenth_go_frame_once():
  fn, p = _build(), _Planner()
  for _ in range(3):
    assert _frame(fn, p, active=False) is False
  rel = [_frame(fn, p) for _ in range(60)]
  assert [k for k, r in enumerate(rel) if r] == [CONFIRM - 1]          # the 10th active frame, and only that one
  assert p.events == ["launch_style_arm"]                              # one arm event on the IDLE -> ACTIVE edge


@pytest.mark.parametrize("closer", [dict(standstill=False), dict(should_stop=True)])
def test_engage_window_closes_on_motion_or_a_published_stop(closer):
  fn, p = _build(), _Planner()
  _frame(fn, p, active=False)
  rel = [_frame(fn, p) for _ in range(5)] + [_frame(fn, p, **closer)] + [_frame(fn, p) for _ in range(40)]
  assert not any(rel)


def test_each_engagement_gets_one_try():
  fn, p = _build(), _Planner()
  n = 0
  for _eng in range(3):
    _frame(fn, p, active=False)
    n += sum(_frame(fn, p) for _ in range(30))
  assert n == 3


# --- what is forwarded, and failure containment ------------------------------------------------------------------------------
def test_post_stage_aborts_are_forwarded():
  fn, p = _build(), _Planner()
  _frame(fn, p, should_stop=True, nc=0.5, deepened=True)
  assert p.launch_style.calls[-1] == (False, True, True, True)
  _frame(fn, p, should_stop=False, nc=1.0, deepened=False)
  assert p.launch_style.calls[-1] == (False, False, False, False)


def test_an_exception_is_contained_and_turns_the_feature_off():
  fn, p = _build(), _Planner(raise_on_post=True)
  fn(p, True, True, False, True)                                     # must not raise
  assert p.failed == ["RuntimeError"]


# --- input-terms predicate (independent) + built-in positive controls ---------------------------------------------------------
def _fuzz(fn, n_ep, seed=3):
  rng = random.Random(seed)
  mismatches, releases = 0, {"engage": 0, "debounce": 0}
  for _ep in range(n_ep):
    p = _Planner()
    opened, cnt = False, 0
    p_flick = rng.choice([0.0, 0.02, 0.1, 0.3])
    for k in range(rng.randint(5, 80)):
      active = rng.random() > (0.15 if k < 5 else 0.03)
      standstill = rng.random() > p_flick
      should_stop = rng.random() < p_flick
      held_before = rng.random() < 0.3
      holding, rollin = rng.random() < 0.2, rng.random() < 0.2
      go_frames = rng.choice([0, 3, CONFIRM - 1, CONFIRM, CONFIRM + 1])
      got = _frame(fn, p, active=active, standstill=standstill, should_stop=should_stop, held_before=held_before,
                   holding=holding, rollin=rollin, go_frames=go_frames)
      # the rule, in input terms: a held stop released by the debounce's STANDSTILL rule ...
      deb = held_before and not should_stop and not holding and not rollin and go_frames >= 10 and standstill
      # ... or an engagement at standstill: 10 consecutive active, stopped, no-published-stop frames; one try
      eng = False
      if not active:
        opened, cnt = True, 0
      elif opened:
        if not standstill or should_stop:
          opened = False
        else:
          cnt += 1
          if cnt >= 10:
            eng, opened = True, False
      releases["engage"] += eng
      releases["debounce"] += deb
      mismatches += got != (deb or eng)
  return mismatches, releases


def test_matches_the_input_terms_rule_on_random_and_flicker_sequences():
  mismatches, releases = _fuzz(_build(), 2000)
  assert mismatches == 0
  assert releases["engage"] > 300 and releases["debounce"] > 2000      # both paths exercised


KNOWN_BAD = {
  "confirm_at_9": ("if self._ls_eng_go >= LAUNCH_CONFIRM_FRAMES:", "if self._ls_eng_go >= LAUNCH_CONFIRM_FRAMES - 1:"),
  "no_standstill_close": ("if not standstill or self.output_should_stop:", "if self.output_should_stop:"),
  "retry_per_engagement": ("self._ls_eng_open = False                    # one try per engagement", "self._ls_eng_go = 0"),
  "rollin_release": ("and not sl.holding and not sl.run_rollin", "and not sl.holding"),
}


@pytest.mark.parametrize("name", sorted(KNOWN_BAD))
def test_the_harness_catches_known_bad_variants(name):
  old, new = KNOWN_BAD[name]
  assert POST_SRC.count(old) == 1, name
  mismatches, _ = _fuzz(_build(POST_SRC.replace(old, new)), 600)
  assert mismatches > 0, name


# --- the two hooks in update() -------------------------------------------------------------------------------------------------
def _at(s: str) -> int:
  assert UPDATE_SRC.count(s) == 1, s
  return UPDATE_SRC.index(s)


def test_floor_hook_sits_after_boost_and_before_the_stop_commitment():
  boost = _at("output_a_target_e2e = self.accel_boost.update(")
  gate = _at("if self.launch_style.enabled:\n      output_a_target_e2e = self._launch_style_floor(")
  pre = _at("_ls_e2e_pre_commit = output_a_target_e2e")
  commit = _at("output_a_target_e2e = self.stop_commit.update(")
  assert boost < gate < pre < commit


def test_post_hook_reads_the_debounce_state_before_its_update_and_runs_after_it():
  held = _at("_ls_held_before = self.stop_hold.held")
  upd = _at("self.stop_hold.update(should_stop_ask, ")     # leaves stop_hold.should_stop, what step_post reads back as output_should_stop
  nolead = _at("self.stop_hold.should_stop, output_a_target = self._nolead_stop_hold_step(")     # the one later writer of it
  post = _at("if self.launch_style.enabled:\n      self._launch_style_post(_ls_held_before, sm['carState'].standstill,")
  deep = _at("output_a_target_e2e < _ls_e2e_pre_commit, not reset_state)")
  assert held < upd < nolead < post < deep

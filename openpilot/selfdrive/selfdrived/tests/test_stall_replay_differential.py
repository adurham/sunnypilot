"""Real differential test: run the actual selfdrived process replay on recorded rlogs against the
base tree and the candidate tree, then require the emitted events and alert timestamps to match.

This is the C2 test from the 2026-12-02 review: it does not copy selfdrived logic. Each arm runs
`openpilot.selfdrive.test.process_replay` in a separate interpreter whose `openpilot` package is the
tree under test; only the base/candidate selfdrived code differs (both arms use the candidate
worktree's opendbc submodule, which the branch does not touch).

Skipped unless both env vars are set, because the recorded rlogs are not in the repo:
  STALL_REPLAY_BASE_TREE=/path/to/worktree-at-5ce577c5
  STALL_REPLAY_RLOGS=/path/a/rlog.zst:/path/b/rlog.zst

Known limit, asserted in the test: process replay sets REPLAY=1, and selfdrived intentionally does
not raise `selfdrivedLagging` in replay (`if not REPLAY and self.rk.lagging`). That alert is driven
by wall-clock lateness, which an offline replay running as fast as it can does not reproduce. The
replay therefore proves equivalence for the `modeldLagging` path (route 85) and every other event,
and says nothing about `selfdrivedLagging`; test_stall_hardening.py covers that path through the
real update_events with the recorded 15:05 edge timing.
"""
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest


BASE_TREE = os.environ.get("STALL_REPLAY_BASE_TREE")
RLOGS = os.environ.get("STALL_REPLAY_RLOGS")

pytestmark = pytest.mark.skipif(
  not BASE_TREE or not RLOGS,
  reason="set STALL_REPLAY_BASE_TREE and STALL_REPLAY_RLOGS to run the recorded process-replay differential",
)


def _dump(tree: Path, rlog: str, out: Path) -> list:
  helper = Path(__file__).with_name("replay_selfdrived_dump.py")
  env = dict(os.environ)
  opendbc = Path(__file__).resolve().parents[4] / "opendbc_repo"
  env["PYTHONPATH"] = f"{opendbc}:{tree}"
  subprocess.run([sys.executable, str(helper), "--tree", str(tree), "--rlog", rlog, "--out", str(out)],
                 cwd=tree, env=env, check=True, capture_output=True, text=True, timeout=600)
  return json.loads(out.read_text())


def test_selfdrived_process_replay_matches_base_tree(tmp_path):
  candidate = Path(__file__).resolve().parents[4]
  base = Path(BASE_TREE)
  assert (base / "openpilot/selfdrive/selfdrived/selfdrived.py").is_file(), base

  rlogs = [p for p in RLOGS.split(os.pathsep) if p]
  assert len(rlogs) >= 2, "expected the route-85 and route-15 rlogs"

  for index, rlog in enumerate(rlogs):
    base_rows = _dump(base, rlog, tmp_path / f"base-{index}.json")
    cand_rows = _dump(candidate, rlog, tmp_path / f"candidate-{index}.json")
    assert base_rows == cand_rows, f"selfdrived replay differs for {rlog}"

    # the recorded modeldLagging episode must actually be in the replay, or the comparison is void
    if rlog.endswith("--85/rlog.zst"):
      assert any(r["type"] == "onroadEvents" and "modeldLagging" in r["names"] for r in cand_rows), \
        "route 85 replay did not reach the modeldLagging alert"
      alerts = [r for r in cand_rows if r["type"] == "selfdriveState" and r["alertType"].startswith("modeldLagging")]
      assert alerts, "route 85 replay did not emit the modeldLagging alert"

#!/usr/bin/env python3
"""Dump the emitted selfdrived events for one rlog, using the tree given on the command line.

Helper for test_stall_replay_differential.py. Runs the repo's real process replay; no simulation of
selfdrived logic. Local-only evidence tooling for the 2026-12-02 stall branch.
"""
import argparse
import json
import os
import sys


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--tree", required=True)
  ap.add_argument("--rlog", required=True)
  ap.add_argument("--out", required=True)
  args = ap.parse_args()

  tree = os.path.abspath(args.tree)
  os.chdir(tree)
  sys.path.insert(0, tree)
  opendbc_repo = os.path.join(tree, "opendbc_repo")
  if os.path.isdir(opendbc_repo):
    sys.path.insert(0, opendbc_repo)

  from openpilot.tools.lib.logreader import LogReader
  from openpilot.selfdrive.test.process_replay.process_replay import replay_process_with_name

  logs = replay_process_with_name("selfdrived", list(LogReader(args.rlog)), disable_progress=True)

  rows = []
  for m in logs:
    which = m.which()
    if which == "onroadEvents":
      rows.append({"type": which, "logMonoTime": int(m.logMonoTime),
                   "names": [str(e.name) for e in m.onroadEvents]})
    elif which == "onroadEventsSP":
      rows.append({"type": which, "logMonoTime": int(m.logMonoTime),
                   "names": [str(e.name) for e in m.onroadEventsSP]})
    elif which == "selfdriveState":
      s = m.selfdriveState
      rows.append({
        "type": which,
        "logMonoTime": int(m.logMonoTime),
        "enabled": bool(s.enabled),
        "active": bool(s.active),
        "state": str(s.state),
        "alertText1": str(s.alertText1),
        "alertText2": str(s.alertText2),
        "alertStatus": str(s.alertStatus),
        "alertSize": str(s.alertSize),
        "alertType": str(s.alertType),
      })

  with open(args.out, "w") as f:
    json.dump(rows, f, indent=1)
  print(f"wrote {len(rows)} rows to {args.out}")


if __name__ == "__main__":
  main()

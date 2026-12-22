"""
Fork (sync-cons S3, FORK.md row 209): upstream's own PID for the torque extension is OPT-IN, default OFF.

Upstream (sunnypilot #2125, in the 7875c7bb3a sync) gave the jerk-aware / NNLC steering extension a PID of its own with fixed
gains (kp 1.0, ki 0.3). Until then the extension shared the main torque controller's PID, whose gain rises steeply at low
speed (11.5 at 5 m/s, 65 at 2 m/s). This car runs the jerk-aware extension on every frame, so upstream's version changes the
steering torque on 87 % of replayed frames: a calmer wheel, and much weaker corrections in town. Which one tracks better is
not known (the replay is open loop). The default therefore stays what the car does today, bit for bit.

Switch: ``touch /data/lateral_own_pid_on`` (presence = ON), read ONCE when the lateral controller is built (controlsd start,
i.e. the next drive). Never live: the two PIDs hold different integrators, so a flip while steering would step the torque.
No Params key on purpose: a new key needs a libparams rebuild (same idiom as fork/lead_forecast.py). Absent, unreadable or
any error = OFF.
"""
import os

SWITCH_FILE = "/data/lateral_own_pid_on"   # presence = the torque extension steers with its own fixed-gain PID (opt-in)


def lateral_own_pid_enabled(switch_file: str | None = None) -> bool:
  """True only if the switch file exists. Never raises: any error reads as OFF (the shared PID)."""
  try:
    return os.path.exists(SWITCH_FILE if switch_file is None else switch_file)
  except Exception:
    return False

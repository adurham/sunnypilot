"""
Fork (B8 sync, FORK.md row 180): upstream's model-lead-forecast MPC path is OPT-IN, default OFF.

Upstream (commaai/openpilot #39445, in the 2026-12-08 sync target) changed ``LongitudinalMpc.update`` to take ``modelV2`` and
to build each lead's trajectory from the driving model's predicted lead acceleration (fused with the radar residual),
falling back to the radar-only estimate when the radar requires hard braking. Passing ``modelV2=None`` keeps the
radar-only lead estimate, which is mathematically the same as B6's ``extrapolate_lead`` (same exponential decay of the
lead's Kalman accel, same integration), and the fork's time gap (AdaptiveFollowDistance + PlannerEarlierBraking) is
passed to the MPC on both paths.

Owner / plan decision (sync-b8/PLAN-ADDENDUM-FABLE.md, "new behaviour must be opt-in"): the DEFAULT stays B6's radar-only
estimate; the forecast is enabled only by an explicit file switch, so a drive can be A/B'd like GasTrim.

Switch: ``touch /data/lead_forecast_on`` (presence = ON), read ONCE when the planner is constructed (plannerd start, i.e.
the next onroad transition after the file appears). No Params key on purpose: a new key needs a libparams rebuild, and the
file idiom matches the other B6 switches (``/data/gas_trim_off``, ``/data/blinker_hold_off``, ``/data/turn_gate_off``).
Absent, unreadable or any error = OFF. The forecast also needs openpilot longitudinal control (upstream passes ``None``
without it), so the planner ANDs this with ``CP.openpilotLongitudinalControl``.
"""
import os

SWITCH_FILE = "/data/lead_forecast_on"   # presence = the model-lead-forecast MPC path is ON (opt-in)


def lead_forecast_enabled(switch_file: str = SWITCH_FILE) -> bool:
  """True only if the switch file exists. Never raises: any error reads as OFF (the B6 radar-only path)."""
  try:
    return bool(switch_file) and os.path.exists(switch_file)
  except Exception:
    return False

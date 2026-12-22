"""Lane TA (2026-12-05): the "Turn assist ending: steer" alert reuses the laneTurnLeft/Right events (no .capnp change), keeps
their LOWER priority (never displaces the hold banner or a safety alert) and is driven by TURN_ASSIST_WARNING, which
selfdrived updates from the published laneTurnDirection (the turn direction the model has)."""
from openpilot.cereal import log, custom
from openpilot.sunnypilot.selfdrive.selfdrived import events as ev
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import Priority, ET
from openpilot.sunnypilot.selfdrive.controls.lib import turn_desire_gate as tdg

EventNameSP = custom.OnroadEventSP.EventName
AudibleAlert = ev.AudibleAlert


def _alert(name):
  a = ev.EVENTS_SP[name][ET.WARNING]
  return a(None, None, None, False, 0, None) if callable(a) else a


def _drive_warning(frames, ang=45.0, left=True):
  w = ev.TURN_ASSIST_WARNING
  w.update(0, 0, 0.0, False, False)
  d = 1 if left else 2
  for k in range(frames):
    w.update(d, k * tdg.MODEL_DT_NS, ang if left else -ang, left, not left)
  return w


def test_turn_alerts_unchanged_without_the_warning():
  ev.TURN_ASSIST_WARNING.update(0, 0, 0.0, False, False)
  for name, text in ((EventNameSP.laneTurnLeft, "Turning Left"), (EventNameSP.laneTurnRight, "Turning Right")):
    a = _alert(name)
    assert a.alert_text_1 == text and a.priority == Priority.LOWER and a.audible_alert == AudibleAlert.none
    assert a.alert_size == log.SelfdriveState.AlertSize.small and a.duration == 100  # 1 s / DT_CTRL (events_base stores frames)


def test_warning_text_priority_and_one_soft_chime():
  for left, name in ((True, EventNameSP.laneTurnLeft), (False, EventNameSP.laneTurnRight)):
    _drive_warning(tdg.WARN_AGE_FRAMES + 1, left=left)
    a = _alert(name)
    assert a.alert_text_1 == "Turn assist ending: steer"
    assert a.priority == Priority.LOWER
    assert a.audible_alert == custom.SelfdriveStateSP.AudibleAlert.promptSingleLow   # one-shot sound (soundd: 1 loop)
    assert a.visual_alert == ev.VisualAlert.none
  ev.TURN_ASSIST_WARNING.update(0, 0, 0.0, False, False)


def test_warning_never_outranks_the_hold_banner():
  _drive_warning(tdg.WARN_AGE_FRAMES + 1)
  warn = _alert(EventNameSP.laneTurnLeft)
  hold = ev.EVENTS_SP[EventNameSP.fca11StopComplete][ET.WARNING]
  hold = hold(None, type("CS", (), {"leftBlinker": True, "rightBlinker": False})(), None, False, 0, None) if callable(hold) else hold
  assert warn.priority < hold.priority
  ev.TURN_ASSIST_WARNING.update(0, 0, 0.0, False, False)


def test_no_warning_before_age_80_or_when_not_turning():
  _drive_warning(tdg.WARN_AGE_FRAMES - 1)
  assert _alert(EventNameSP.laneTurnLeft).alert_text_1 == "Turning Left"
  _drive_warning(tdg.WARN_AGE_FRAMES + 20, ang=5.0)
  assert _alert(EventNameSP.laneTurnLeft).alert_text_1 == "Turning Left"
  ev.TURN_ASSIST_WARNING.update(0, 0, 0.0, False, False)

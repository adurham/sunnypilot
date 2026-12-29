"""
L5 transitions (2026-12-12): "FCA11 Braking Unavailable" is never silent at an edge.

  * engaged -> dropped: pcmDisable is stripped by MADS before selfdrived builds its alerts, so with lateral still steering
    the interlock's drop would be SILENT and read as "still engaged". A loud long-only takeover (fca11LongDropped) is
    raised on the drop frame; its text says plainly that braking failed and speed control is off (or, without MADS,
    that openpilot is off) - never that steering stays on (L5 Y2: the toggle is not live lateral);
  * a refused engage (RES while latched) gets fca11EngageRefused: the reason and the remedy, with the refuse sound;
  * leaving Park re-announces the banner with a chime (fca11UnavailableReminder);
  * every text names the remedy: stop in P, turn the car off and on (L5 X6: an ignition cycle is enough).

All three are PERMANENT-type alerts, so neither state machine acts on them (MADS reads events_sp): lateral is untouched.
Driven through the hold-countdown rig (the REAL CarSpecificEventsSP, StateMachine and mads.update) and the REAL
events_sp.create_alerts with the main state machine's alert types - the exact call selfdrived.update_alerts makes.
"""
from types import SimpleNamespace

import pytest
from PIL import ImageFont

from opendbc.car import structs
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.cereal import log
from openpilot.sunnypilot.selfdrive.car.tests.test_fca11_hold_countdown import FakeParams, Rig, _engage_both
from openpilot.sunnypilot.selfdrive.car.tests.test_fca11_unavailable_interlock import L5Rig
from openpilot.common.basedir import BASEDIR
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP, EventNameSP, ET, FCA11_REMEDY_TEXT, \
  FCA11_LONG_DROPPED_ALL_ALERT, FCA11_LONG_DROPPED_LATERAL_ALERT, FCA11_LEVER_DROPPED_ALL_ALERT, FCA11_LEVER_DROPPED_LATERAL_ALERT, \
  FCA11_LEVER_REFUSED_ALERT
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import Alert, Priority
from openpilot.sunnypilot.mads import mads as mads_module

GearShifter = structs.CarState.GearShifter
AudibleAlert = log.SelfdriveState.AudibleAlert
AlertStatus = log.SelfdriveState.AlertStatus


class GearRig(L5Rig):
  gear = GearShifter.drive

  def _cs(self, **kw):
    c = Rig._cs(**kw)
    c.gearShifter = self.gear
    return c

  def alerts(self, mads=True):
    CP = SimpleNamespace(alternativeExperience=ALTERNATIVE_EXPERIENCE.ENABLE_MADS if mads else 0)
    return self.events_sp.create_alerts(self.state_machine.current_alert_types, [CP, None, {}, False, 0, None])


@pytest.fixture
def rig(monkeypatch):
  def make(overrides=None):
    p = FakeParams(overrides)
    monkeypatch.setattr(mads_module, "Params", lambda: p)
    return GearRig(overrides)
  return make


@pytest.mark.parametrize("mads,text1", [(True, "TAKE CONTROL OF SPEED"), (False, "TAKE CONTROL IMMEDIATELY")])
def test_the_takeover_is_audible_and_held_4s_after_a_one_frame_raise(mads, text1):
  """fca11LongDropped is raised on the ONE drop frame. The REAL AlertManager (the one selfdrived.update_alerts feeds)
  must keep the takeover on top, with warningImmediate, for its full 4 s while the banner (lower priority) is raised on
  every frame underneath, then hand the screen back to the banner. The independent review's mutants R4 (the no-MADS
  takeover made silent) and R6 (the takeover lasting 0.1 s) survived: nothing pinned the sound or the duration."""
  from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
  from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
  CP = SimpleNamespace(alternativeExperience=ALTERNATIVE_EXPERIENCE.ENABLE_MADS if mads else 0)

  def raised(*names):
    ev = EventsSP()
    for n in names:
      ev.add(n)
    return ev.create_alerts([ET.PERMANENT], [CP, None, {}, False, 0, None])

  am = AlertManager()
  am.add_many(0, raised(EventNameSP.fca11Unavailable, EventNameSP.fca11LongDropped))
  am.process_alerts(0, set())
  assert am.current_alert.alert_text_1 == text1, "the drop frame shows the takeover"
  shown = []
  for f in range(1, 460):
    am.add_many(f, raised(EventNameSP.fca11Unavailable))   # the banner only: the drop edge has passed
    am.process_alerts(f, set())
    shown.append((f, am.current_alert.alert_text_1, am.current_alert.audible_alert))
  take = [f for f, t, _ in shown if t == text1]
  assert take[0] == 1 and take[-1] >= 399 and take == list(range(1, take[-1] + 1)), \
    f"the takeover must stay up without a gap for 4 s: frames {take[:3]}..{take[-3:]}"
  assert {s for f, t, s in shown if t == text1} == {AudibleAlert.warningImmediateUser}, "and keep the sound they had (dm_critical.wav)"
  assert shown[-1][1] == "FCA11 Braking Unavailable", "then the banner owns the screen again"


def _texts(alerts):
  return [(a.alert_text_1, a.alert_text_2) for a in alerts]


def test_the_drop_frame_raises_the_long_only_takeover(rig):
  r = rig()
  _engage_both(r)
  r.step_u(True)                               # the latch rises while engaged; selfdrived saw longActive last frame
  assert r.main_state() == 'disabled' and r.mads_state() == 'enabled'
  assert r.events_sp.has(EventNameSP.fca11LongDropped)
  got = [a for a in r.alerts() if a.alert_type.startswith("fca11LongDropped")]
  assert got, "the takeover alert is actually built on the drop frame"
  a = got[0]
  assert a.alert_status == AlertStatus.critical and a.priority == Priority.HIGHEST
  assert a.audible_alert == AudibleAlert.warningImmediateUser
  # L5 Y2: neutral about steering (the variant follows the Mads toggle, not live lateral - delta review defect 3)
  assert (a.alert_text_1, a.alert_text_2) == ("TAKE CONTROL OF SPEED", "FCA11 braking failed: speed control is off")
  assert "steering" not in a.alert_text_2.lower()


def test_without_mads_the_takeover_does_not_promise_steering(rig):
  r = rig({"Mads": False})
  _engage_both(r)
  r.step_u(True)
  got = [a for a in r.alerts(mads=False) if a.alert_type.startswith("fca11LongDropped")]
  assert got and "steering" not in got[0].alert_text_2.lower() and "openpilot is off" in got[0].alert_text_2.lower()


def test_a_latch_while_disengaged_raises_no_takeover(rig):
  r = rig()
  out = r.step_u(True)                         # parked, never engaged (route d7)
  assert out["main"] == 'disabled'
  assert not r.events_sp.has(EventNameSP.fca11LongDropped)
  assert r.events_sp.has(EventNameSP.fca11Unavailable)


def test_a_refused_engage_says_why(rig):
  r = rig()
  r.step_u(True)
  r.step_u(True, engage=True)
  assert r.events_sp.has(EventNameSP.fca11EngageRefused), "the RES press is answered, not swallowed"
  got = [a for a in r.alerts() if a.alert_type.startswith("fca11EngageRefused")]
  assert got and got[0].audible_alert == AudibleAlert.refuse
  banner = EVENTS_SP[EventNameSP.fca11Unavailable][ET.PERMANENT]
  assert isinstance(banner, Alert)
  assert got[0].priority > banner.priority, "shows over the banner"
  r.step_u(True)                               # no press: nothing
  assert not r.events_sp.has(EventNameSP.fca11EngageRefused)


def test_leaving_park_reannounces_once(rig):
  r = rig()
  r.gear = GearShifter.park
  r.step_u(True)
  r.step_u(True)
  assert not r.events_sp.has(EventNameSP.fca11UnavailableReminder), "not while parked"
  r.gear = GearShifter.drive
  r.step_u(True)
  assert r.events_sp.has(EventNameSP.fca11UnavailableReminder), "the P -> D edge re-announces"
  got = [a for a in r.alerts() if a.alert_type.startswith("fca11UnavailableReminder")]
  assert got and got[0].audible_alert == AudibleAlert.prompt and got[0].duration >= 3.
  for _ in range(5):
    r.step_u(True)
    assert not r.events_sp.has(EventNameSP.fca11UnavailableReminder), "once per edge, not every frame in D"
  r.gear = GearShifter.reverse                 # D -> R is not leaving Park
  r.step_u(True)
  assert not r.events_sp.has(EventNameSP.fca11UnavailableReminder)


def test_no_stale_park_edge_after_an_unlatched_shift(rig):
  """Park is tracked on EVERY frame: a P -> D shift made while unlatched is not re-announced by a later latch in D."""
  r = rig()
  r.gear = GearShifter.park
  r.step_u(True)          # latched in P
  r.step_u(False)         # cleared on proof, still in P
  r.gear = GearShifter.drive
  r.step_u(False)         # P -> D while unlatched
  r.step_u(True)          # latched again, in D: no Park edge on this frame
  assert not r.events_sp.has(EventNameSP.fca11UnavailableReminder)


def test_leaving_park_unlatched_says_nothing(rig):
  r = rig()
  r.gear = GearShifter.park
  r.step_u(False)
  r.gear = GearShifter.drive
  r.step_u(False)
  assert not r.events_sp.has(EventNameSP.fca11UnavailableReminder)


def _alert(event, CS=None, sm=None):
  """the alert selfdrived would build (2026-12-29: the refusal is worded by its cause, so it is a function now)"""
  a = EVENTS_SP[event][ET.PERMANENT]
  return a if isinstance(a, Alert) else a(SimpleNamespace(alternativeExperience=0), CS, sm or {}, False, 0, None)


def test_the_banner_the_refusal_and_the_reminder_name_the_remedy():
  """L5 X6: the remedy is the ignition cycle the logs prove is enough (grace/REPORT.md section d), not the Settings
  Reboot, which answers "Disengage to Reboot" while MADS is paused in Park; the P -> D reminder carries it too."""
  for e in (EventNameSP.fca11Unavailable, EventNameSP.fca11EngageRefused, EventNameSP.fca11UnavailableReminder):
    a = _alert(e)
    assert isinstance(a, Alert), e
    assert a.alert_text_2 == FCA11_REMEDY_TEXT, e
  assert FCA11_REMEDY_TEXT == "To restore: stop in P, turn the car off and on"
  assert "reboot" not in FCA11_REMEDY_TEXT.lower()
  reminder = EVENTS_SP[EventNameSP.fca11UnavailableReminder][ET.PERMANENT]
  assert "unavailable" in reminder.alert_text_1.lower(), "the reminder still says what is missing on the road"


# alert_renderer.py: mid alerts draw text1 Inter-Bold 88 and text2 Inter-Regular 66 with _draw_centered, which does NOT
# wrap; the text rect is 2160 - 2*40 - 2*60 = 1960 px on the 3X, 1660 px with a 300 px sidebar. Full alerts: text1
# Inter-Bold 132 when longer than 15 characters, text2 a wrapping Label at 88 (kept to one line here anyway).
MID_LIMIT_PX = 1660
FULL_LIMIT_PX = 2040


def _width(weight, size, text):
  path = f"{BASEDIR}/openpilot/selfdrive/assets/fonts/Inter-{weight}.ttf"
  return ImageFont.truetype(path, size).getlength(text)


def test_every_l5_text_fits_the_onroad_renderer():
  mids = [_alert(e) for e in (EventNameSP.fca11Unavailable, EventNameSP.fca11EngageRefused, EventNameSP.fca11UnavailableReminder)]
  for a in mids + [FCA11_LEVER_REFUSED_ALERT]:
    assert isinstance(a, Alert)
    assert a.alert_size == log.SelfdriveState.AlertSize.mid
    assert _width("Bold", 88, a.alert_text_1) <= MID_LIMIT_PX, a.alert_text_1
    assert _width("Regular", 66, a.alert_text_2) <= MID_LIMIT_PX, a.alert_text_2
  for a in (FCA11_LONG_DROPPED_LATERAL_ALERT, FCA11_LONG_DROPPED_ALL_ALERT, FCA11_LEVER_DROPPED_LATERAL_ALERT, FCA11_LEVER_DROPPED_ALL_ALERT):
    assert a.alert_size == log.SelfdriveState.AlertSize.full
    assert _width("Bold", 132 if len(a.alert_text_1) > 15 else 177, a.alert_text_1) <= FULL_LIMIT_PX, a.alert_text_1
    assert _width("Regular", 88, a.alert_text_2) <= FULL_LIMIT_PX, a.alert_text_2


@pytest.mark.parametrize("gear", [GearShifter.sport, GearShifter.manumatic, GearShifter.neutral, GearShifter.unknown])
def test_the_lever_words_the_drop_and_the_refusal(gear):
  """2026-12-29 (review H1): the same two events, raised by the lever alone, name the lever and NOT the ignition cycle; the
  latch keeps its own words, whatever the lever does. Same look and sound (test_fca11_selfdrived_wiring.py: when)."""
  CS, clear, latched = (SimpleNamespace(gearShifter=gear), {"carStateSP": SimpleNamespace(fca11Unavailable=False)},
                        {"carStateSP": SimpleNamespace(fca11Unavailable=True)})
  for e, by_lever in ((EventNameSP.fca11LongDropped, FCA11_LEVER_DROPPED_ALL_ALERT), (EventNameSP.fca11EngageRefused, FCA11_LEVER_REFUSED_ALERT)):
    by_latch = _alert(e, CS, latched)
    assert _alert(e, CS, clear) is by_lever
    assert " D" in by_lever.alert_text_2 and FCA11_REMEDY_TEXT not in by_lever.alert_text_2
    assert by_latch is not by_lever and by_latch is _alert(e, SimpleNamespace(gearShifter=GearShifter.drive), latched)
    assert by_latch is _alert(e), "unreadable inputs: the latch's words"
    for k in ("alert_text_1", "alert_status", "alert_size", "priority", "visual_alert", "audible_alert", "duration"):
      assert getattr(by_lever, k) == getattr(by_latch, k), k


def test_the_new_events_carry_no_state_machine_type():
  for e in (EventNameSP.fca11LongDropped, EventNameSP.fca11EngageRefused, EventNameSP.fca11UnavailableReminder):
    assert set(EVENTS_SP[e]) == {ET.PERMANENT}, e

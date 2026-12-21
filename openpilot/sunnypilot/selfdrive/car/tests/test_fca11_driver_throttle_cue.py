"""0074 v2 (review D5): the driver cue for braking withheld under the driver's light throttle. The car layer publishes
CarStateSP.fca11DriverThrottle (custom.capnp @25 - the only schema change; no new event ordinal, so nothing collides
with L5's @42-@44 or L1's @45); car_specific.py raises the EXISTING fca11CameraBraking event for it after the divergence
and camera causes; events.py words that event for the foot when the foot alone raised it, with the same status, size,
priority, sound and duration as the camera's pause."""
from types import SimpleNamespace

from opendbc.car import structs
from openpilot.cereal import custom
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from openpilot.sunnypilot.selfdrive.selfdrived import events as ev

EventNameSP = custom.OnroadEventSP.EventName


def _events(foot=False, camera=False, divergence=False, armed=True):
  CP = SimpleNamespace(brand='hyundai', carFingerprint='HYUNDAI_ELANTRA_2021', minEnableSpeed=-1.,
                       openpilotLongitudinalControl=True)
  CP_SP = SimpleNamespace(enableGasInterceptor=True, fca11Brake=armed)
  CS_SP = SimpleNamespace(brakeNow=False, stopComplete=False, fca11Unavailable=False, fca11CameraBraking=camera,
                          fca11Divergence=divergence, fca11DriverThrottle=foot)
  CS = SimpleNamespace(vEgo=5., buttonEvents=[], cruiseState=SimpleNamespace(nonAdaptive=False))
  return CarSpecificEventsSP(CP, CP_SP).update(CS, CS_SP, Events(), True)


def _alert(sm):
  a = ev.EVENTS_SP[EventNameSP.fca11CameraBraking][ET.WARNING]
  return a(None, None, sm, False, 0, None)


def _sm(foot, camera):
  return {'carStateSP': SimpleNamespace(fca11DriverThrottle=foot, fca11CameraBraking=camera)}


def test_the_foot_raises_the_existing_pause_event():
  assert _events(foot=True).has(EventNameSP.fca11CameraBraking)
  assert not _events(foot=False).has(EventNameSP.fca11CameraBraking)
  assert not _events(foot=True, armed=False).has(EventNameSP.fca11CameraBraking)


def test_divergence_still_wins_over_the_foot():
  e = _events(foot=True, divergence=True)
  assert e.has(EventNameSP.fca11Divergence) and not e.has(EventNameSP.fca11CameraBraking)


def test_worded_for_the_foot_only_when_the_foot_alone_raised_it():
  foot, cam = _alert(_sm(True, False)), _alert(_sm(False, True))
  assert (foot.alert_text_1, foot.alert_text_2) == ("foot on throttle", "openpilot braking paused")
  assert (cam.alert_text_1, cam.alert_text_2) == ("camera braking", "openpilot braking paused")
  assert _alert(_sm(True, True)).alert_text_1 == "camera braking"     # the camera's cause wins when both are set
  for k in ("alert_status", "alert_size", "priority", "visual_alert", "audible_alert", "duration"):
    assert getattr(foot, k) == getattr(cam, k), k


def test_unreadable_inputs_word_it_as_the_camera():
  for sm in (None, {}, {'carStateSP': None}):
    assert _alert(sm).alert_text_1 == "camera braking", sm


def test_the_schema_field_and_the_struct_carry_it():
  fields = custom.CarStateSP.schema.fields
  assert fields['fca11DriverThrottle'].proto.ordinal.explicit == 25
  assert max(f.proto.ordinal.explicit for f in fields.values()) == 25       # sequential: it is the last ordinal
  assert custom.CarStateSP.new_message().fca11DriverThrottle is False
  s = structs.CarStateSP()
  assert s.fca11DriverThrottle is False
  s.fca11DriverThrottle = True
  assert convert_to_capnp(s).fca11DriverThrottle is True

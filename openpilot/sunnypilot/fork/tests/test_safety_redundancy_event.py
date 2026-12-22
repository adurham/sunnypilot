"""
fork (2026-12-08, lane S2B-5, FORK.md row 186): the host-side safety-redundancy event.

The panda runs two copies of the safety code and latches `safety_redundancy_fault` when they disagree; from its next 1 Hz tick
the bit shows up in `pandaStates[].faults` as `safetyRedundancy` (@30) and stays until the panda is reset. selfdrived raises
`EventName.safetyRedundancyFault` (IMMEDIATE_DISABLE + NO_ENTRY + PERMANENT) on every frame whose latest pandaStates sample
carries it - from the first such sample, before the initialization gate, never behind upstream's 10 s safety-mismatch mute -
and, while it is up, removes the generic controlsMismatch so the driver always reads this reason.

Every test drives the REAL `SelfdriveD.step()` (data_sample -> update_events -> the real openpilot state machine -> the real
MADS `mads.update` -> the real AlertManager -> publish), with only the IO doubled: the carState socket, a SubMaster stand-in
fed with real capnp pandaStates samples at 10 Hz (pandad's rate) while selfdrived steps at 100 Hz, Params, the camera stream
probe, the car-event builders (to inject an engage request) and the publisher (to read what the driver sees).
The tests are written so they import on a tree WITHOUT the patch (the event name is looked up with getattr) and fail there for
their behavioral reason.
"""
from collections import defaultdict
from types import SimpleNamespace

import pytest

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log, custom
from opendbc.car.structs import car
import openpilot.selfdrive.selfdrived.selfdrived as sd_mod
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Events
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.button_state_tracker import ButtonStateTracker
from openpilot.sunnypilot.selfdrive.selfdrived.stall_hardening import ChestnutCache, LaggingLog, SelfReport
from openpilot.sunnypilot.mads import mads as mads_module
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem

EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
FaultType = log.PandaState.FaultType
SafetyModel = car.CarParams.SafetyModel
OpState = log.SelfdriveState.OpenpilotState
MadsState = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
AudibleAlert = log.SelfdriveState.AudibleAlert
AlertStatus = log.SelfdriveState.AlertStatus

SRF = getattr(EventName, "safetyRedundancyFault", None)  # None on a tree without the patch
REDUNDANCY = FaultType.safetyRedundancy
FAULT_NAME = {v: k for k, v in FaultType.schema.enumerants.items()}
SAFETY_PARAM = 17
TEXT_2 = "Safety check disagreement: reboot device"
BANNER_1 = "Safety Check Disagreement"
BANNER_2 = "openpilot off until you reboot the device"
PANDA_PERIOD = 10  # selfdrived frames per pandaStates sample (pandad publishes at 10 Hz, selfdrived runs at 100 Hz)

# params_keys.h defaults (the car's): MADS on, main-cruise engage allowed, unified engagement on, steering mode REMAIN
PARAM_DEFAULTS = {"Mads": True, "MadsMainCruiseAllowed": True, "MadsUnifiedEngagementMode": True, "MadsSteeringMode": 0,
                  "DisengageOnAccelerator": False}


class FakeParams:
  def __init__(self, overrides=None):
    self.d = dict(PARAM_DEFAULTS, **(overrides or {}))

  def get_bool(self, key, *a, **kw):
    return bool(self.d.get(key, False))

  def get(self, key, *a, **kw):
    return self.d.get(key, None if key in ("ChestnutActive", "CarParams") else 0)

  def put(self, key, value, *a, **kw):
    self.d[key] = value

  def put_bool(self, key, value, *a, **kw):
    self.d[key] = bool(value)

  def remove(self, key, *a, **kw):
    self.d.pop(key, None)


def panda_states(faults=(), safety_model=None, n=1, set_faults=True, extra=None):
  """A real pandaStates sample (reader, as SubMaster holds it). `extra`: {index: (safety_model, faults)} for other pandas."""
  msg = messaging.new_message('pandaStates', n)
  for i, ps in enumerate(msg.pandaStates):
    model, fl = (safety_model if safety_model is not None else SafetyModel.hyundai), faults
    if i > 0:
      model, fl = (extra or {}).get(i, (SafetyModel.noOutput, ()))
    ps.safetyModel = model
    ps.safetyParam = SAFETY_PARAM
    ps.alternativeExperience = 0
    ps.controlsAllowed = True
    ps.controlsAllowedLateral = True
    if set_faults and len(fl):
      ps.faults = [FAULT_NAME[int(f)] for f in fl]  # pycapnp sets enum lists by enumerant name
  return messaging.log_from_bytes(msg.to_bytes()).pandaStates


class RaisingFaults:
  """A faults container whose membership test raises for the redundancy bit only (upstream's relayMalfunction test passes)."""

  def __contains__(self, item):
    if int(item) == int(REDUNDANCY):
      raise RuntimeError("injected: faults unreadable")
    return False

  def __iter__(self):
    return iter(())


class FakeSubMaster:
  """The members selfdrived touches, with benign capnp defaults; pandaStates is fed at 10 Hz by the rig."""

  def __init__(self):
    self.m = {}
    self.m["deviceState"] = log.DeviceState.new_message()
    self.m["deviceState"].chestnutPresent = True
    self.m["deviceState"].thermalStatus = log.DeviceState.ThermalStatus.ok
    self.m["deviceState"].freeSpacePercent = 50
    self.m["deviceState"].memoryUsagePercent = 20
    self.m["pandaStates"] = panda_states()
    self.m["managerState"] = log.ManagerState.new_message()
    self.m["peripheralState"] = log.PeripheralState.new_message()
    self.m["peripheralState"].pandaType = log.PandaState.PandaType.unknown
    model = log.ModelDataV2.new_message()
    model.frameId = 1
    model.modelExecutionTime = 0.03
    self.m["modelV2"] = model
    self.m["extrinsicsCalibration"] = log.ExtrinsicsCalibration.new_message()
    self.m["extrinsicsCalibration"].calStatus = log.ExtrinsicsCalibration.Status.calibrated
    self.m["carOutput"] = car.CarOutput.new_message()
    self.m["driverMonitoringState"] = log.DriverMonitoringState.new_message()
    self.m["longitudinalPlan"] = log.LongitudinalPlan.new_message()
    self.m["deviceMotion"] = log.DeviceMotion.new_message()
    self.m["lateralDelay"] = log.LateralDelay.new_message()
    self.m["vehicleParameters"] = log.VehicleParameters.new_message()
    self.m["radarState"] = log.RadarState.new_message()
    self.m["lateralTorqueParameters"] = log.LateralTorqueParameters.new_message()
    self.m["controlsState"] = log.ControlsState.new_message()
    self.m["carControl"] = car.CarControl.new_message()
    self.m["driverAssistance"] = log.DriverAssistance.new_message()
    self.m["alertDebug"] = log.DebugAlert.new_message()
    self.m["userBookmark"] = log.UserBookmark.new_message()
    self.m["lateralManeuverPlan"] = log.LateralManeuverPlan.new_message()
    self.m["carStateSP"] = custom.CarStateSP.new_message()
    self.m["modelDataV2SP"] = custom.ModelDataV2SP.new_message()
    self.m["longitudinalPlanSP"] = custom.LongitudinalPlanSP.new_message()
    self.updated = defaultdict(bool)
    self.seen = defaultdict(bool)
    self.alive = defaultdict(lambda: True)
    self.valid = defaultdict(lambda: True)
    self.freq_ok = defaultdict(lambda: True)
    self.recv_frame = defaultdict(int)
    self.logMonoTime = defaultdict(int)
    self.ignore_alive = []
    self.ignore_valid = []
    self.frame = 0
    self.checks_ok = True
    self.pending = None  # the next pandaStates sample, delivered by update()

  def update(self, timeout=0):
    self.frame += 1
    self.updated = defaultdict(bool)
    for s in ("accelerometer", "gyroscope"):  # live sensors: no sensorDataInvalid
      self.recv_frame[s] = self.frame
    if self.pending is not None:
      self.m["pandaStates"] = self.pending
      self.updated["pandaStates"] = True
      self.seen["pandaStates"] = True
      self.recv_frame["pandaStates"] = self.frame
      self.pending = None

  def __getitem__(self, key):
    return self.m[key]

  def all_checks(self, services=None):
    return self.checks_ok

  def all_alive(self, services=None):
    return True

  def all_freq_ok(self, services=None):
    return True


class InjectedEvents:
  """Stands in for CarEvents / CarSpecificEventsSP: returns the events the test injects for the NEXT step only."""

  def __init__(self, msg_type):
    self.msg_type = msg_type
    self.next = []

  def update(self, *args, **kwargs):
    return self

  def to_msg(self):
    out = [self.msg_type.new_message(name=e) for e in self.next]
    self.next = []
    return out


class FakePM:
  def __init__(self):
    self.frame = 0  # the selfdrived frame being published (set by the rig before each step)
    self.ss = None
    self.ss_sp = None
    self.onroad_events = []  # (frame, names) of every onroadEvents message sent

  def send(self, name, msg):
    if name == 'selfdriveState':
      self.ss = msg.selfdriveState
    elif name == 'selfdriveStateSP':
      self.ss_sp = msg.selfdriveStateSP
    elif name == 'onroadEvents':
      self.onroad_events.append((self.frame, [e.name.raw for e in msg.onroadEvents],
                                 {e.name.raw: (e.noEntry, e.immediateDisable, e.permanent) for e in msg.onroadEvents}))


class Recorder:
  def __init__(self, raise_on=None):
    self.calls = []
    self.raise_on = raise_on

  def event(self, name, *a, **kw):
    self.calls.append((name, kw))
    if self.raise_on is not None and name == self.raise_on:
      raise RuntimeError("injected: logger raises")

  def exception(self, *a, **kw):
    self.calls.append(("exception", kw))

  def info(self, *a, **kw):
    pass

  def warning(self, *a, **kw):
    pass

  def error(self, *a, **kw):
    pass


class Rig:
  """The real SelfdriveD wired exactly as `SelfdriveD.step()` runs it; only the IO is doubled (see the module docstring)."""

  def __init__(self, monkeypatch, initialized=True, logger=None):
    self.params = FakeParams()
    monkeypatch.setattr(mads_module, "Params", lambda *a, **kw: self.params)
    monkeypatch.setattr(messaging, "recv_one", lambda sock: sock.current)
    monkeypatch.setattr(sd_mod, "VisionIpcClient", SimpleNamespace(available_streams=lambda *a, **kw: {
      sd_mod.VisionStreamType.VISION_STREAM_NARROW_ROAD, sd_mod.VisionStreamType.VISION_STREAM_WIDE_ROAD}))
    self.log = logger or Recorder()
    monkeypatch.setattr(sd_mod, "cloudlog", self.log)

    d = object.__new__(SelfdriveD)
    d.params = self.params
    CP = car.CarParams.new_message()
    CP.brand = "hyundai"
    CP.pcmCruise = False
    CP.openpilotLongitudinalControl = True
    CP.alternativeExperience = 0
    cfg = CP.init("safetyConfigs", 1)
    cfg[0].safetyModel = SafetyModel.hyundai
    cfg[0].safetyParam = SAFETY_PARAM
    d.CP = CP
    d.CP_SP = custom.CarParamsSP.new_message()
    d.sm = FakeSubMaster()
    d.pm = FakePM()
    d.car_state_sock = SimpleNamespace(current=None)
    d.events = Events()
    d.events_sp = EventsSP()
    d.events_prev = []
    d.events_sp_prev = []
    d.state_machine = StateMachine()
    d.AM = AlertManager()
    d.initialized = initialized
    d.enabled = False
    d.active = False
    d.startup_event = None
    d.startup_cruise_checked = True
    d.is_metric = False
    d.is_ldw_enabled = False
    d.disengage_on_accelerator = False
    d.personality = 1
    d.drive_mode_personality = False
    d.dm_lockout_set = False
    d.dm_uncertain_alerted = False
    d.recalibrating_seen = False
    d.logged_comm_issue = None
    d.not_running_prev = None
    d.mismatch_counter = 0
    d.cruise_mismatch_counter = 0
    d.last_steering_pressed_frame = 0
    d.last_functional_fan_frame = 0
    d.distance_traveled = 0
    d.calibrated_pose = None
    d.excessive_actuation = False
    d.big_model_loading = False
    d.big_model_active = False
    d.big_model_failed = False
    d.big_model_ready_t = -1e9
    d.jetlink_swaps = None
    d.chestnut = ChestnutCache(self.params)
    d.car_events = InjectedEvents(log.OnroadEvent)
    d.car_events_sp = InjectedEvents(custom.OnroadEventSP.Event)
    d.icbm = SimpleNamespace(run=lambda *a, **kw: None, state=0, cruise_button=0, v_target=0.)
    d.button_state_tracker = ButtonStateTracker()
    d.gps_location_service = "gpsLocationExternal"
    d.camera_packets = ["narrowRoadCameraState", "cabinCameraState", "wideRoadCameraState"]
    d.sensor_packets = ["accelerometer", "gyroscope"]
    d.ignored_processes = set()
    d.rk = SimpleNamespace(lagging=False, remaining=0.0, avg_dt=SimpleNamespace(get_average=lambda: 0.01))
    d.io_wait = SimpleNamespace(fraction=0.0, valid=False, sample=lambda: None)
    d.self_report = SelfReport()
    d.self_report_errors = 0
    d.params_ms = 0.0
    d.lagging_log = LaggingLog(context=d.stall_context, log_fn=lambda *a, **kw: None)
    d.CS_prev = self.make_cs()
    d.mads = ModularAssistiveDrivingSystem(d)
    self.d = d
    self.sample = panda_states()
    self.rows = []

  @staticmethod
  def make_cs(cruise_available=True):
    cs = car.CarState.new_message()
    cs.canValid = True
    cs.vEgo = 15.0
    cs.cruiseState.available = cruise_available
    return cs

  def step(self, sample=None, engage=False, cruise_available=True, sp_events=()):
    """One selfdrived frame. `sample`: a new pandaStates sample delivered at THIS frame (else the last one stays current)."""
    d = self.d
    if sample is not None:
      d.sm.pending = sample
    if engage:
      d.car_events.next = [EventName.pcmEnable]
    d.car_events_sp.next = list(sp_events)
    d.car_state_sock.current = SimpleNamespace(carState=self.make_cs(cruise_available))
    d.pm.frame = d.sm.frame + 1
    d.step()
    ss = d.pm.ss
    row = SimpleNamespace(frame=d.sm.frame, events=list(d.events.names), events_sp=list(d.events_sp.names),
                          enabled=d.enabled, state=int(d.state_machine.state), mads_enabled=d.mads.enabled,
                          mads_state=int(d.mads.state_machine.state), engageable=ss.engageable,
                          text1=ss.alertText1, text2=ss.alertText2, sound=ss.alertSound.raw, status=ss.alertStatus.raw,
                          alert_type=ss.alertType, ss_enabled=ss.enabled, mads_pub=d.pm.ss_sp.mads.enabled)
    self.rows.append(row)
    return row

  def run(self, n, sample_fn=None, **kw):
    """n frames; every PANDA_PERIOD-th frame delivers sample_fn(sample_index)."""
    out = []
    for _ in range(n):
      f = self.d.sm.frame + 1
      s = sample_fn(f // PANDA_PERIOD) if (sample_fn is not None and f % PANDA_PERIOD == 0) else None
      out.append(self.step(sample=s, **kw))
    return out

  def advance_to(self, frame, sample_fn=None):
    while self.d.sm.frame + 1 < frame:
      self.run(1, sample_fn)

  def engage(self, sample_fn=None):
    r = self.step(engage=True)
    self.run(5, sample_fn)
    return r


def has_srf(row):
  return SRF is not None and SRF in row.events


def healthy(i):
  return panda_states()


# ---------------------------------------------------------------------------------------------------------------- the event
def test_event_definition_is_immediate_disable_no_entry_and_permanent():
  assert SRF is not None, "OnroadEvent.EventName.safetyRedundancyFault missing"
  assert SRF == 108, "appended after the fork's driveModePersonalityBlock @107 (append only)"
  types = EVENTS[SRF]
  assert set(types) == {ET.IMMEDIATE_DISABLE, ET.NO_ENTRY, ET.PERMANENT}
  imm, no_entry, perm = types[ET.IMMEDIATE_DISABLE], types[ET.NO_ENTRY], types[ET.PERMANENT]
  assert (imm.alert_text_1, imm.alert_text_2) == ("TAKE CONTROL IMMEDIATELY", TEXT_2)
  assert imm.audible_alert == AudibleAlert.warningImmediateSystem and imm.alert_status == AlertStatus.critical
  assert (no_entry.alert_text_1, no_entry.alert_text_2) == ("openpilot Unavailable", TEXT_2)
  assert no_entry.audible_alert == AudibleAlert.refuse
  assert no_entry.priority > EVENTS[EventName.controlsMismatch][ET.NO_ENTRY].priority
  assert (perm.alert_text_1, perm.alert_text_2) == (BANNER_1, BANNER_2)
  assert perm.audible_alert == AudibleAlert.prompt and perm.alert_status == AlertStatus.userPrompt


def test_fault_at_sample_n_raises_the_event_on_that_very_frame(monkeypatch):
  """Fault in sample N -> the event on the first selfdrived frame that sees sample N (not N+k), published that frame."""
  rig = Rig(monkeypatch)
  n_fault = 130  # sample 130 = frame 1300, past the 10 s mute
  rows = rig.run(1400, lambda i: panda_states((REDUNDANCY,)) if i >= n_fault else panda_states())
  first = next((r.frame for r in rows if has_srf(r)), None)
  assert first == n_fault * PANDA_PERIOD, first
  assert all(not has_srf(r) for r in rows if r.frame < first)
  assert all(has_srf(r) for r in rows if r.frame >= first)
  pub = [(f, names) for f, names, _ in rig.d.pm.onroad_events if SRF in names]
  assert pub and pub[0][0] == first
  flags = next(fl for f, names, fl in rig.d.pm.onroad_events if SRF in names)[SRF]
  assert flags == (True, True, True)  # noEntry, immediateDisable, permanent on the published event


@pytest.mark.parametrize("n_fault", [3, 25, 61, 99])
def test_raised_inside_the_10s_mismatch_mute(monkeypatch, n_fault):
  """Samples 3 / 25 / 61 / 99 (0.03 .. 0.99 of the mute): the event is up on that frame; a SILENT panda is not needed."""
  rig = Rig(monkeypatch)
  rows = rig.run(1000, lambda i: panda_states((REDUNDANCY,), SafetyModel.silent) if i >= n_fault else panda_states())
  hit = [r for r in rows if r.frame == n_fault * PANDA_PERIOD][0]
  assert has_srf(hit) and not hit.engageable
  assert EventName.controlsMismatch not in hit.events  # upstream's alert is still muted at this point (and superseded)


def test_raised_before_initialization_with_the_banner(monkeypatch):
  """selfdrived not initialized yet (state machines not running): the event and its banner are up from the first sample."""
  rig = Rig(monkeypatch, initialized=False)
  rig.d.sm.checks_ok = False
  rows = rig.run(300, lambda i: panda_states((REDUNDANCY,)))
  assert not rig.d.initialized
  r = rows[PANDA_PERIOD - 1]
  assert has_srf(r) and EventName.selfdriveInitializing in r.events
  assert (r.text1, r.text2, r.sound, r.status) == (BANNER_1, BANNER_2, AudibleAlert.prompt, AlertStatus.userPrompt)
  assert not r.engageable


def test_stays_while_reported_and_clears_when_the_bit_is_gone(monkeypatch):
  rig = Rig(monkeypatch)
  rig.run(1100, healthy)
  rig.engage(healthy)
  fault = range(120, 180)
  rows = rig.run(1100, lambda i: panda_states((REDUNDANCY,)) if i in fault else panda_states())
  before = [r for r in rows if r.frame < fault.start * PANDA_PERIOD]
  on = [r for r in rows if fault.start * PANDA_PERIOD <= r.frame < fault.stop * PANDA_PERIOD]
  after = [r for r in rows if r.frame >= fault.stop * PANDA_PERIOD]
  assert before and all(r.enabled and r.mads_enabled for r in before)
  assert on and all(has_srf(r) and not r.engageable and not r.enabled and not r.mads_enabled for r in on)
  assert after and all(not has_srf(r) for r in after)
  assert after[0].engageable  # NO_ENTRY gone with the bit (panda reset): engagement possible again
  assert all(r.state == OpState.disabled and not r.mads_enabled for r in after)  # ... but nothing re-engages by itself


@pytest.mark.parametrize("case", ["no_fault", "field_never_set", "empty_list", "other_faults", "relay_only", "no_panda",
                                  "silent_no_fault"])
def test_no_event_without_the_redundancy_bit(monkeypatch, case):
  samples = {
    "no_fault": lambda i: panda_states(),
    "field_never_set": lambda i: panda_states(set_faults=False),
    "empty_list": lambda i: panda_states(()),
    "other_faults": lambda i: panda_states((FaultType.heartbeatLoopWatchdog, FaultType.interruptRateTick, FaultType.timer,
                                            FaultType.registerDivergent, FaultType.mpu)),
    "relay_only": lambda i: panda_states((FaultType.relayMalfunction,)),
    "no_panda": lambda i: panda_states(n=0),
    "silent_no_fault": lambda i: panda_states(safety_model=SafetyModel.silent) if i >= 110 else panda_states(),
  }[case]
  rig = Rig(monkeypatch)
  rows = rig.run(1300, samples)
  assert all(not has_srf(r) for r in rows)
  assert not getattr(rig.d, "safety_redundancy_fault", False)
  if case == "relay_only":  # upstream's relay event unchanged
    assert all(EventName.relayMalfunction in r.events for r in rows if r.frame >= PANDA_PERIOD)
  elif case == "silent_no_fault":  # upstream's generic mismatch unchanged: after the 10 s mute, on a SILENT panda
    assert all((EventName.controlsMismatch in r.events) == (r.frame > 1000) for r in rows if r.frame >= 1100)
    assert not any(EventName.controlsMismatch in r.events for r in rows if r.frame <= 1000)
  else:
    assert all(r.engageable for r in rows if r.frame >= PANDA_PERIOD)


def test_long_and_mads_lateral_disengage_in_the_fault_frame(monkeypatch):
  rig = Rig(monkeypatch)
  rig.run(1200, healthy)
  rig.engage(healthy)
  before = rig.run(1, healthy)[-1]
  assert before.enabled and before.state == OpState.enabled and before.mads_enabled and before.mads_state == MadsState.enabled
  rig.advance_to(1300, healthy)
  hit = rig.step(sample=panda_states((REDUNDANCY,)))
  assert hit.frame == 1300 and has_srf(hit)
  assert not hit.enabled and hit.state == OpState.disabled and not hit.ss_enabled
  assert not hit.mads_enabled and hit.mads_state == MadsState.disabled and not hit.mads_pub
  assert (hit.text1, hit.text2) == ("TAKE CONTROL IMMEDIATELY", TEXT_2)
  assert hit.sound == AudibleAlert.warningImmediateSystem and hit.alert_type == "safetyRedundancyFault/immediateDisable"


def test_mads_lateral_only_disengages(monkeypatch):
  rig = Rig(monkeypatch)
  rig.run(1200, healthy, cruise_available=False)
  rig.step(cruise_available=True)  # main cruise on: MADS lateral engages by itself (MadsMainCruiseAllowed)
  rig.run(5, healthy)
  r = rig.run(1, healthy)[-1]
  assert r.mads_enabled and not r.enabled
  rig.advance_to(1300, healthy)
  hit = rig.step(sample=panda_states((REDUNDANCY,)))
  assert not hit.mads_enabled and hit.mads_state == MadsState.disabled and not hit.mads_pub
  assert (hit.text1, hit.text2, hit.sound) == ("TAKE CONTROL IMMEDIATELY", TEXT_2, AudibleAlert.warningImmediateSystem)


@pytest.mark.parametrize("panda_mode", ["report_only_hyundai", "2star_silent"])
def test_engage_attempt_refused_while_reported(monkeypatch, panda_mode):
  model = SafetyModel.hyundai if panda_mode == "report_only_hyundai" else SafetyModel.silent
  rig = Rig(monkeypatch)
  rig.run(1300, lambda i: panda_states((REDUNDANCY,), model) if i >= 50 else panda_states())
  attempt = rig.step(engage=True)
  after = rig.run(20)
  assert not attempt.enabled and not attempt.mads_enabled and not attempt.engageable
  assert all(not r.enabled and not r.mads_enabled for r in after)
  assert (attempt.text1, attempt.text2, attempt.sound) == ("openpilot Unavailable", TEXT_2, AudibleAlert.refuse)
  assert EventName.controlsMismatch not in attempt.events  # the specific reason, not "Controls Mismatch"


def test_fault_and_silent_in_one_sample_shows_this_reason_not_controls_mismatch(monkeypatch):
  """(2*): the panda sets the bit and goes SILENT in the same 1 Hz tick -> one pandaStates sample carries both. Even with a
  controlsMismatch alert entry created earlier in the process (the AlertManager breaks equal-priority ties by first insertion),
  the driver reads this event's text, because the generic event is superseded while the fault is up."""
  rig = Rig(monkeypatch)
  rig.run(1100, healthy)
  # earlier in the drive: a short safety-param mismatch while engaged -> upstream's controlsMismatch fires (its alert entry exists)
  rig.engage(healthy)
  bad_param = messaging.new_message('pandaStates', 1)
  bad_param.pandaStates[0].safetyModel = SafetyModel.hyundai
  bad_param.pandaStates[0].safetyParam = SAFETY_PARAM + 1
  bad_param.pandaStates[0].controlsAllowed = True
  r = rig.step(sample=messaging.log_from_bytes(bad_param.to_bytes()).pandaStates)
  assert EventName.controlsMismatch in r.events and r.alert_type == "controlsMismatch/immediateDisable" and not r.enabled
  rig.run(600, healthy)  # 6 s: that alert is long gone
  rig.engage(healthy)
  assert rig.rows[-1].enabled and rig.rows[-1].mads_enabled
  rig.run(40, healthy)
  hit = rig.step(sample=panda_states((REDUNDANCY,), SafetyModel.silent))
  assert has_srf(hit) and EventName.controlsMismatch not in hit.events
  assert not hit.enabled and not hit.mads_enabled
  assert (hit.text1, hit.text2) == ("TAKE CONTROL IMMEDIATELY", TEXT_2), (hit.text1, hit.text2, hit.alert_type)
  later = rig.run(500)  # the panda stays SILENT + faulted: the persistent banner, never "Controls Mismatch"
  assert all(EventName.controlsMismatch not in r.events for r in later)
  assert later[-1].text1 == BANNER_1 and later[-1].text2 == BANNER_2


def test_report_only_path_disengages_and_holds(monkeypatch):
  """Option (3): the panda keeps the Hyundai mode and only reports; this event is the whole host reaction."""
  rig = Rig(monkeypatch)
  rig.run(1100, healthy)
  rig.engage(healthy)
  rig.advance_to(1500, healthy)
  hit = rig.step(sample=panda_states((REDUNDANCY,)))
  rows = rig.run(800, lambda i: panda_states((REDUNDANCY,)))
  assert not hit.enabled and not hit.mads_enabled and has_srf(hit)
  assert all(has_srf(r) and not r.enabled and not r.mads_enabled and not r.engageable for r in rows)
  assert EventName.controlsMismatch not in hit.events and all(EventName.controlsMismatch not in r.events for r in rows)


def test_later_drive_without_reboot_cannot_engage_in_the_mute_window(monkeypatch):
  """R3 S-1: a new onroad session, the panda still latched: it reports the bit from its first sample (Hyundai mode accepted,
  SILENT within <= 1 s on (2*)). Upstream mutes its mismatch for 10 s, so B8 alone accepted an engagement here."""
  rig = Rig(monkeypatch, initialized=False)
  rig.d.sm.checks_ok = False

  def sample(i):
    return panda_states((REDUNDANCY,), SafetyModel.hyundai if i < 7 else SafetyModel.silent)

  rows = rig.run(150, sample)
  assert all(has_srf(r) and not r.engageable for r in rows if r.frame >= PANDA_PERIOD)
  rig.d.sm.checks_ok = True  # all services valid: selfdrived initializes (~1.5 s after its start)
  rig.run(150, sample)
  assert rig.d.initialized
  attempt = rig.step(engage=True)  # ~3 s after start, well inside upstream's 10 s mute
  rig.run(50, sample)
  assert not attempt.enabled and not attempt.mads_enabled and not attempt.engageable
  assert not any(r.enabled or r.mads_enabled for r in rig.rows)
  assert attempt.text2 == TEXT_2


def test_fault_on_any_panda(monkeypatch):
  rig = Rig(monkeypatch)
  rows = rig.run(400, lambda i: panda_states(n=2, extra={1: (SafetyModel.noOutput, (REDUNDANCY,))}))
  assert all(has_srf(r) for r in rows if r.frame >= PANDA_PERIOD)


# ---------------------------------------------------------------------------------------------------------------- fail-safe
def test_a_raise_inside_the_check_does_not_escape_and_reads_as_a_fault(monkeypatch):
  rig = Rig(monkeypatch)
  rig.run(1100, healthy)
  rig.engage(healthy)
  rig.advance_to(1200, healthy)
  boom = [SimpleNamespace(faults=RaisingFaults(), safetyModel=SafetyModel.hyundai, safetyParam=SAFETY_PARAM,
                          alternativeExperience=0, safetyRxChecksInvalid=False, controlsAllowed=True,
                          controlsAllowedLateral=True)]
  hit = rig.step(sample=boom)  # must not raise
  rows = rig.run(30)
  assert has_srf(hit) and not hit.enabled and not hit.mads_enabled  # fail-closed: disengage + no entry
  assert all(has_srf(r) for r in rows)
  assert rig.d.safety_redundancy_errors == 31
  assert sum(1 for name, _ in rig.log.calls if name == "selfdrived.safety_redundancy") <= sd_mod.SAFETY_REDUNDANCY_MAX_LOGS
  rig.step(sample=panda_states())
  assert not has_srf(rig.rows[-1])  # a readable sample again: the check recovers by itself


def test_a_raising_logger_does_not_escape(monkeypatch):
  rig = Rig(monkeypatch, logger=Recorder(raise_on="selfdrived.safety_redundancy"))
  rig.run(1100, healthy)
  rig.engage(healthy)
  rig.advance_to(1200, healthy)
  hit = rig.step(sample=panda_states((REDUNDANCY,)))  # the edge log raises: must not escape, the event must stand
  assert has_srf(hit) and not hit.enabled and not hit.mads_enabled
  boom = [SimpleNamespace(faults=RaisingFaults(), safetyModel=SafetyModel.hyundai, safetyParam=SAFETY_PARAM,
                          alternativeExperience=0, safetyRxChecksInvalid=False, controlsAllowed=True,
                          controlsAllowedLateral=True)]
  hit2 = rig.step(sample=boom)  # check raises AND its log raises
  assert has_srf(hit2)


def test_a_schema_without_the_fault_is_inert_and_says_so_once(monkeypatch):
  rig = Rig(monkeypatch)
  monkeypatch.setattr(sd_mod, "SAFETY_REDUNDANCY_FAULT", None)
  rows = rig.run(300, lambda i: panda_states((REDUNDANCY,)))
  assert all(not has_srf(r) for r in rows)
  inert = [kw for name, kw in rig.log.calls if name == "selfdrived.safety_redundancy"]
  assert len(inert) == 1 and inert[0]["schema_inert"] is True


def test_edge_logging_is_bounded(monkeypatch):
  rig = Rig(monkeypatch)
  rig.run(2000, lambda i: panda_states((REDUNDANCY,)) if i % 2 else panda_states())  # an edge on every sample
  lines = [kw for name, kw in rig.log.calls if name == "selfdrived.safety_redundancy"]
  assert len(lines) == sd_mod.SAFETY_REDUNDANCY_MAX_LOGS
  assert lines[0]["present"] is True and lines[1]["present"] is False

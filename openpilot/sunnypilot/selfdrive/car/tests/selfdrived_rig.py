"""A real SelfdriveD without its process: `object.__new__(SelfdriveD)` plus the attributes `update_events` / `step` touch, on a fake
SubMaster with benign capnp defaults. No sockets, no Params files. The caller replaces the parts its test is about."""
from collections import defaultdict

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.selfdrive.selfdrived.selfdrived as selfdrived_mod
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP


class FakeSubMaster:
  """Only the members `SelfdriveD.update_events` touches, with benign capnp defaults."""

  def __init__(self):
    self.m = {}
    self.m["deviceState"] = log.DeviceState.new_message()
    self.m["deviceState"].chestnutPresent = True
    self.m["deviceState"].thermalStatus = log.DeviceState.ThermalStatus.ok
    self.m["deviceState"].freeSpacePercent = 50
    self.m["deviceState"].memoryUsagePercent = 20
    self.m["deviceState"].fanSpeedPercentDesired = 0

    self.m["pandaStates"] = []
    self.m["managerState"] = log.ManagerState.new_message()
    self.m["peripheralState"] = log.PeripheralState.new_message()
    self.m["peripheralState"].pandaType = log.PandaState.PandaType.unknown

    model = log.ModelDataV2.new_message()
    model.frameDropPerc = 0.0
    model.frameId = 1
    model.modelExecutionTime = 0.03
    model.meta.hardBrakePredicted = False
    model.action.desiredCurvature = 0.0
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
    self.m["carStateSP"] = selfdrived_mod.custom.CarStateSP.new_message()
    self.m["modelDataV2SP"] = selfdrived_mod.custom.ModelDataV2SP.new_message()
    self.m["longitudinalPlanSP"] = selfdrived_mod.custom.LongitudinalPlanSP.new_message()

    self.updated = defaultdict(bool)
    self.seen = defaultdict(bool)
    self.alive = defaultdict(lambda: True)
    self.valid = defaultdict(lambda: True)
    self.freq_ok = defaultdict(lambda: True)
    self.recv_frame = defaultdict(int)
    self.logMonoTime = defaultdict(int)
    self.frame = 0

  def __getitem__(self, key):
    return self.m[key]

  def all_checks(self):
    return True

  def all_alive(self, services=None):
    return True

  def all_freq_ok(self, services=None):
    return True


class _StubEvents:
  def update(self, *args, **kwargs):
    return self

  def to_msg(self):
    return []


class _StubRk:
  lagging = False   # a healthy 100 Hz loop


def make_selfdrived(params, initialized=True):
  d = object.__new__(SelfdriveD)
  d.params = params
  d.CP = car.CarParams.new_message()
  d.CP.brand = "hyundai"
  d.CP.pcmCruise = True
  d.CP.notCar = False
  d.CP.passive = False
  d.CP.openpilotLongitudinalControl = False
  d.CP.alternativeExperience = 0
  d.CP_SP = selfdrived_mod.custom.CarParamsSP.new_message()
  d.sm = FakeSubMaster()
  d.events = Events()
  d.events_sp = EventsSP()
  d.chestnut_loading = False
  d.chestnut_active = None
  d.big_model_loading = False
  d.big_model_active = False
  d.big_model_failed = False
  d.big_model_ready_t = -1e9
  d.jetlink_swaps = None
  d.initialized = initialized
  d.startup_event = None
  d.enabled = False
  d.is_metric = False
  d.is_ldw_enabled = False
  d.disengage_on_accelerator = False
  d.personality = 0
  d._personality_param = 0   # upstream: only a CHANGE of the param overrides the live personality
  d.startup_cruise_checked = True   # upstream: the one-shot "cruise was already on at startup" check is behind us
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
  d.CS_prev = car.CarState.new_message()
  d.car_events = _StubEvents()
  d.car_events_sp = _StubEvents()
  d.mads = type("Mads", (), {"enabled": False, "read_params": lambda self: None})()
  d.icbm = type("Icbm", (), {"run": lambda *args, **kwargs: None})()
  d.gps_location_service = "gpsLocationExternal"
  d.camera_packets = ["narrowRoadCameraState", "cabinCameraState", "wideRoadCameraState"]
  d.sensor_packets = ["accelerometer", "gyroscope"]
  d.ignored_processes = set()
  d.rk = _StubRk()
  return d


def event_names(d):
  return [str(d.events.get_event_name(e)) for e in d.events.events] + \
         [str(d.events_sp.get_event_name(e)) for e in d.events_sp.events]

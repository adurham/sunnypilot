"""Tests for the two 2026-12-02 stall changes in front of selfdrived.

`test_modeld_*` covers the logging path: one cloudlog event per episode (not per 100 Hz cycle), a
5 s per-kind floor, the trigger payload, and C1 - cereal `logMonoTime` is nanoseconds, so a 200 ms
gap must log as 200.0 ms.

`test_chestnut_*` and `test_selfdrived_lagging_*` drive the real `SelfdriveD.update_events` with a
fake SubMaster. The "before" arm for the Chestnut reads is an attribute shim that runs the exact
pre-change expressions (`params.get_bool("ChestnutLoading")`, `params.get("ChestnutActive")`) on
every access, so the comparison is between the old and new read strategies inside the same method,
not between two hand-written copies of the logic. The 15:05 `selfdrivedLagging` schedule is taken
from the recorded onroadEvents publishes of route 000001c5--02044d1a09--15.

The real process-replay base-vs-candidate comparison lives in
`test_stall_replay_differential.py` (skipped unless its env vars are set).
"""
import time
from collections import defaultdict

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.selfdrive.selfdrived.selfdrived as selfdrived_mod
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.stall_hardening import ChestnutCache, IOWaitSampler, LaggingLog

# modeld.py: frame_dropped_filter = FirstOrderFilter(0., 10., 1/20); one 3-frame skip -> 1.4706 %
ALPHA = 0.05 / 10.05

# a realistic cereal logMonoTime: 2026-12-01 in integer nanoseconds
T0_NS = 1_796_200_000_000_000_000


class Recorder:
  def __init__(self):
    self.calls = []

  def __call__(self, name, **kwargs):
    self.calls.append((name, kwargs))


class FakeClock:
  def __init__(self, t=0.0):
    self.t = t

  def __call__(self):
    return self.t


class CountingParams:
  def __init__(self, loading=False, active=None):
    self.loading = loading
    self.active = active
    self.reads = 0

  def get_bool(self, key):
    assert key == "ChestnutLoading"
    self.reads += 1
    return self.loading

  def get(self, key):
    assert key == "ChestnutActive"
    self.reads += 1
    return self.active


def _modeld_series(n_warm=20, n_decay=77):
  """The measured shape of seg 85: zeros, one iteration that skipped 3 frames, then the 10 s filter decay."""
  out = []
  fid = 1000
  for _ in range(n_warm):
    out.append((0.0, fid))
    fid += 1
  p = 3 * ALPHA
  for k in range(n_decay):
    if k == 0:
      fid += 3  # previous publish 1019 -> 1023: delta 4, 3 frames skipped
    out.append((100.0 * p / (1.0 + p), fid))
    fid += 1
  for _ in range(20):
    out.append((0.0, fid))
    fid += 1
  return out


def test_modeld_logs_once_per_episode_with_trigger_inputs():
  rec = Recorder()
  clock = FakeClock()
  log = LaggingLog(log_fn=rec, clock=clock)
  for i, (perc, fid) in enumerate(_modeld_series()):
    clock.t = i * 0.05
    log.modeld(perc > 1.0, perc, fid, 33.6, False, T0_NS + int(round(clock.t * 1e9)))

  assert len(rec.calls) == 1, "one event per episode, not one per 100 Hz cycle"
  name, kw = rec.calls[0]
  assert name == "selfdrived stall trigger"
  assert kw["kind"] == "modeldLagging"
  assert kw["framesSkipped"] == 3
  assert kw["frameDropPerc"] == 1.471
  assert kw["modelExecMs"] == 33.6
  assert kw["bigModelSettling"] is False
  assert kw["modelGapMs"] == 50.0, "the trigger iteration is one 20 Hz publish after the previous one"


def test_modeld_gap_uses_cereal_nanoseconds():
  """C1: feed an integer nanosecond pair exactly as `SubMaster.logMonoTime` carries it."""
  rec = Recorder()
  log = LaggingLog(log_fn=rec, clock=FakeClock())
  t0 = 1_796_200_000_123_456_789
  log.modeld(False, 0.0, 100, 33.0, False, t0)
  log.modeld(True, 1.471, 104, 33.0, False, t0 + 200_000_000)

  assert len(rec.calls) == 1
  kw = rec.calls[0][1]
  assert kw["modelGapMs"] == 200.0, f"200 ms of cereal nanoseconds must log as 200 ms, not {kw['modelGapMs']!r}"
  assert kw["framesSkipped"] == 3


def test_modeld_episodes_are_rate_limited_per_kind():
  rec = Recorder()
  clock = FakeClock()
  log = LaggingLog(log_fn=rec, clock=clock)

  def modeld_episode(t0):
    clock.t = t0
    log.modeld(True, 1.471, 10, 33.0, False, T0_NS + int(t0 * 1e9))

  def clear(t0):
    clock.t = t0
    log.modeld(False, 0.0, 11, 33.0, False, T0_NS + int(t0 * 1e9))

  modeld_episode(1.0)
  clear(1.5)
  modeld_episode(2.0)        # second episode 1 s later: suppressed by the 5 s floor
  assert len(rec.calls) == 1
  clear(2.5)
  modeld_episode(7.0)        # > 5 s after the first
  assert len(rec.calls) == 2

  # a selfdrivedLagging storm does not consume the modeld budget
  for i in range(40):
    clock.t = 8.0 + i * 0.05
    log.selfdrived(i % 2 == 0, 12.0, 13.4)
  assert len(rec.calls) == 3
  assert [c[1]["kind"] for c in rec.calls] == ["modeldLagging", "modeldLagging", "selfdrivedLagging"]


def test_selfdrived_flapping_logs_once_per_episode():
  rec = Recorder()
  clock = FakeClock()
  log = LaggingLog(log_fn=rec, clock=clock)
  # 14 edges inside one second (the 2026-11-29 pattern) must collapse to one event
  for i in range(140):
    clock.t = i * 0.01
    log.selfdrived(i % 6 < 3, 12.5, 13.0)
  assert len(rec.calls) == 1
  kw = rec.calls[0][1]
  assert kw["kind"] == "selfdrivedLagging"
  assert kw["avgLoopMs"] == 13.0


class FakeParams:
  def __init__(self):
    self.values = {}
    self.reads = defaultdict(int)

  def get_bool(self, key):
    self.reads[key] += 1
    return bool(self.values.get(key, False))

  def get(self, key):
    self.reads[key] += 1
    return self.values.get(key)

  def put_bool(self, key, value):
    self.values[key] = bool(value)

  def put(self, key, value):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


class DirectChestnut:
  """The exact pre-change expressions, read at every hot-loop access."""

  def __init__(self, params):
    self._params = params

  @property
  def loading(self):
    return self._params.get_bool("ChestnutLoading")

  @property
  def active(self):
    return self._params.get("ChestnutActive")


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
  def __init__(self, lagging=True, remaining=-0.35):
    self.lagging = lagging
    self.remaining = remaining
    self.avg_dt = type("AvgDt", (), {"get_average": lambda self: 0.011})()


def _make_selfdrived(params, cached=True, initialized=True, log_fn=None):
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
  d.chestnut = ChestnutCache(params) if cached else DirectChestnut(params)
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
  d.mads = type("Mads", (), {"enabled": False})()
  d.icbm = type("Icbm", (), {"run": lambda *args, **kwargs: None})()
  d.gps_location_service = "gpsLocationExternal"
  d.camera_packets = ["narrowRoadCameraState", "cabinCameraState", "wideRoadCameraState"]
  d.sensor_packets = ["accelerometer", "gyroscope"]
  d.ignored_processes = set()
  d.rk = _StubRk()
  d.io_wait = type("IOWait", (), {"fraction": 0.0, "valid": False})()
  d.params_ms = 0.0
  d.lagging_log = LaggingLog(log_fn=log_fn or (lambda *args, **kwargs: None))
  return d


def _event_names(d):
  return [str(d.events.get_event_name(e)) for e in d.events.events] + \
         [str(d.events_sp.get_event_name(e)) for e in d.events_sp.events]


def _run_chestnut_cycles(cached, n=1200, dt=0.01):
  params = FakeParams()
  d = _make_selfdrived(params, cached=cached, initialized=False)
  cs = car.CarState.new_message()
  cs.canValid = True
  rows = []
  for i in range(n):
    t = i * dt
    # transitions land just after a refresh boundary so the cached arm sees the worst case (~0.1 s)
    params.values["ChestnutLoading"] = 1.003 <= t < 6.007
    params.values["ChestnutActive"] = None if t < 6.503 else False
    if cached and i % 10 == 0:
      d.chestnut.refresh()
    d.sm.frame = i
    d.update_events(cs)
    rows.append((t, _event_names(d)))
  return rows


def _rise_edges(rows, names):
  seen = set()
  edges = []
  for t, events in rows:
    for name in names:
      if name in events and name not in seen:
        edges.append((name, t))
        seen.add(name)
      elif name not in events:
        seen.discard(name)
  return edges


def test_chestnut_edges_through_real_update_events_within_one_refresh():
  """The real method, old read strategy vs ChestnutCache: same ordered edges, each <= 0.1 s later."""
  watch = ("bigModelLoading", "bigModelReady", "bigModelFailed")
  direct = _rise_edges(_run_chestnut_cycles(cached=False), watch)
  cached = _rise_edges(_run_chestnut_cycles(cached=True), watch)

  assert [n for n, _ in direct] == ["bigModelLoading", "bigModelReady", "bigModelFailed"], direct
  assert [n for n, _ in cached] == [n for n, _ in direct], (direct, cached)
  shifts = []
  for (name_a, ta), (name_b, tb) in zip(direct, cached, strict=True):
    assert name_a == name_b
    assert 0.0 <= tb - ta <= 0.1 + 1e-9, (name_a, ta, tb)
    shifts.append(tb - ta)
  assert max(shifts) >= 0.08, f"test must exercise the worst case, got {shifts}"


def test_selfdrived_lagging_real_update_events_is_unchanged_by_the_observer(monkeypatch):
  """The 15:05 alert path, driven through the real update_events with the recorded edge timing.

  Route 000001c5--02044d1a09 seg 15 published `selfdrivedLagging` at boot-ns 926809912778,
  926936941724 and 927251012903 - one 0.44 s episode, three publishes. The logging observer must
  not add, remove or reorder a single event on this path.
  """
  monkeypatch.setattr(selfdrived_mod, "REPLAY", False)  # the alert is intentionally off in REPLAY
  recorded = (0.0, 0.127029, 0.441100)

  rec = Recorder()
  with_log = _make_selfdrived(FakeParams(), log_fn=rec)
  without_log = _make_selfdrived(FakeParams())
  cs = car.CarState.new_message()
  cs.canValid = True

  emitted_cycles = []
  for i in range(100):
    t = i * 0.01
    lagging = recorded[0] <= t <= recorded[-1]
    for d in (with_log, without_log):
      d.rk.lagging = lagging
      d.sm.frame = i
      d.sm.logMonoTime["modelV2"] = T0_NS + i * 10_000_000
      d.update_events(cs)
    assert _event_names(with_log) == _event_names(without_log), f"observer changed the events at t={t}"
    if "selfdrivedLagging" in _event_names(with_log):
      emitted_cycles.append(i)

  assert emitted_cycles == list(range(45)), "selfdrivedLagging for exactly the recorded 0.44 s episode"
  assert len(rec.calls) == 1, "one log line per episode"
  assert rec.calls[0][1]["kind"] == "selfdrivedLagging"
  assert rec.calls[0][1]["lateMs"] == 350.0
  assert rec.calls[0][1]["avgLoopMs"] == 11.0


def test_chestnut_cache_reads_once_at_construction_and_then_per_refresh():
  params = CountingParams(loading=True, active=False)
  cache = ChestnutCache(params)
  assert cache.loading is True and cache.active is False
  assert params.reads == 2, "the first cycle must see real values, as the old inline read did"
  for _ in range(1000):
    _ = cache.loading, cache.active
  assert params.reads == 2, "the 100 Hz loop must not touch /data"
  params.loading, params.active = False, True
  cache.refresh()
  assert (cache.loading, cache.active) == (False, True)
  assert params.reads == 4


def test_iowait_sampler_never_raises():
  s = IOWaitSampler()
  s.sample()
  time.sleep(0.01)
  s.sample()
  assert s.fraction >= 0.0

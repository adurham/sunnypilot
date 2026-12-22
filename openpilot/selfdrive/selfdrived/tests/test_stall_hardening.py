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
import json
import os
import sys
import threading
import time
from collections import defaultdict

from openpilot.cereal import log, messaging
from opendbc.car.structs import car
import openpilot.selfdrive.selfdrived.selfdrived as selfdrived_mod
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.stall_hardening import ChestnutCache, IOWaitSampler, LaggingLog, SelfReport, UsbKernelWatch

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

  def get(self, key, **kwargs):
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
  d.io_wait = type("IOWait", (), {"fraction": 0.0, "valid": False, "sample": lambda self: None})()
  d.self_report = SelfReport()
  d.self_report_errors = 0
  d.params_ms = 0.0
  d.lagging_log = LaggingLog(context=d.stall_context, log_fn=log_fn or (lambda *args, **kwargs: None))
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
  for key in ("selfWindowS", "runDelayMs", "blkioDelayMs", "volCtxSw", "nonvolCtxSw",
              "psiIo", "psiCpu", "psiMem", "jbd2",
              "sysIrqMs", "sysIrqMaxCpuMs", "sysSoftirqMs", "sysSoftirqMaxCpuMs",
              "softirqTop", "irqTop", "irqUsb",
              "usbKernelMonoS", "usbKernelAgeS", "usbKernelText"):
    assert key in rec.calls[0][1], f"the episode line must carry {key}"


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


# --- SelfReport -------------------------------------------------------------------------------

def _stat_line(blkio_ticks: int) -> str:
  """A /proc/<pid>/stat with field 42 (delayacct_blkio_ticks) set and everything else zero."""
  fields = dict.fromkeys(range(4, 53), 0)
  fields[42] = blkio_ticks
  return "4242 (selfdrived) S " + " ".join(str(fields[f]) for f in range(4, 53)) + "\n"


def _proc_fixture(root, run_delay_ns: int, blkio_ticks: int, vol: int, nonvol: int) -> None:
  (root / "self").mkdir(parents=True, exist_ok=True)
  (root / "pressure").mkdir(parents=True, exist_ok=True)
  (root / "fs" / "jbd2" / "sda12-8").mkdir(parents=True, exist_ok=True)
  (root / "self" / "schedstat").write_text(f"{run_delay_ns} 2000000 42\n")
  (root / "self" / "stat").write_text(_stat_line(blkio_ticks))
  (root / "self" / "status").write_text(
      f"Name:\tselfdrived\nvoluntary_ctxt_switches:\t{vol}\nnonvoluntary_ctxt_switches:\t{nonvol}\n")
  (root / "pressure" / "io").write_text(
      "some avg10=1.25 avg60=0.50 avg300=0.10 total=1234\nfull avg10=0.00 avg60=0.00 avg300=0.00 total=0\n")
  (root / "pressure" / "cpu").write_text("some avg10=7.50 avg60=1.00 avg300=0.20 total=99\n")
  (root / "pressure" / "memory").write_text("some avg10=0.00 avg60=0.00 avg300=0.00 total=0\n")
  (root / "fs" / "jbd2" / "sda12-8" / "info").write_text("1 journal head: 2 transactions (7 commits)\n")


def test_self_report_reads_deltas_and_gauges_from_a_synthetic_proc(tmp_path):
  """schedstat/delayacct/ctxt deltas, PSI avg10 and the jbd2 summary, all from files we control."""
  ticks = os.sysconf("SC_CLK_TCK")
  clock = FakeClock(0.0)
  _proc_fixture(tmp_path, 1_000_000, 10, 100, 20)
  s = SelfReport(proc=str(tmp_path), clock=clock)

  clock.t = 0.1
  _proc_fixture(tmp_path, 2_000_000, 10 + ticks, 103, 22)
  s.sample()
  snap = s.snapshot()

  assert snap["selfWindowS"] == 0.1
  assert snap["runDelayMs"] == 1.0, snap            # 1e6 ns of runnable-but-not-running
  assert snap["blkioDelayMs"] == 1000.0, snap       # exactly one second of delayacct ticks
  assert snap["volCtxSw"] == 3 and snap["nonvolCtxSw"] == 2, snap
  assert (snap["psiIo"], snap["psiCpu"], snap["psiMem"]) == (1.25, 7.5, 0.0), snap
  assert snap["jbd2"] == {"sda12-8": "1 journal head: 2 transactions (7 commits)"}, snap


def test_self_report_absent_or_broken_sources_degrade_to_none(tmp_path):
  """A kernel without these procfs files, or a half-written one, must not cost the log line."""
  empty = tmp_path / "empty"
  empty.mkdir()
  s = SelfReport(proc=str(empty), clock=FakeClock(0.0))
  s.sample()
  snap = s.snapshot()
  assert snap == {"selfWindowS": 0.0, "runDelayMs": None, "blkioDelayMs": None, "volCtxSw": None,
                  "nonvolCtxSw": None, "psiIo": None, "psiCpu": None, "psiMem": None, "jbd2": None,
                  "sysIrqMs": None, "sysIrqMaxCpuMs": None, "sysSoftirqMs": None,
                  "sysSoftirqMaxCpuMs": None, "softirqTop": None, "irqTop": None, "irqUsb": None,
                  "usbKernelMonoS": None, "usbKernelAgeS": None, "usbKernelText": None}, snap

  # a stat line with no ')' is truncated: blkio stays None; schedstat is still read
  bad = tmp_path / "bad"
  (bad / "self").mkdir(parents=True)
  (bad / "self" / "schedstat").write_text("500 0 0\n")
  (bad / "self" / "stat").write_text("4242 (selfdrived) S 0 0\n")
  (bad / "self" / "status").write_text("voluntary_ctxt_switches:\tnot-a-number\n")
  clock = FakeClock(0.0)
  s = SelfReport(proc=str(bad), clock=clock)
  clock.t = 0.1
  s.sample()
  snap = s.snapshot()
  assert snap["runDelayMs"] == 0.0 and snap["blkioDelayMs"] is None and snap["volCtxSw"] is None, snap


def test_self_report_window_keeps_only_the_last_second(tmp_path):
  ticks = os.sysconf("SC_CLK_TCK")
  clock = FakeClock(0.0)
  _proc_fixture(tmp_path, 0, 0, 0, 0)
  s = SelfReport(proc=str(tmp_path), clock=clock)
  for i in range(1, 13):                      # 12 x 0.1 s, +100 us of run_delay each
    clock.t = i * 0.1
    _proc_fixture(tmp_path, i * 100_000, i * ticks // 10, i, i)
    s.sample()
  snap = s.snapshot()
  assert snap["selfWindowS"] == 1.0, snap            # WINDOW = 10 samples
  assert snap["runDelayMs"] == 1.0, snap            # the last 10 x 0.1 ms, not all 12
  assert snap["volCtxSw"] == 10, snap               # one per sample, last 10 samples


# --- system IRQ / softirq sources and the kernel USB watch (bundle3) -------------------------

def _write_system(root, irq, soft, timer, rcu, net_rx, acpi, xhci, dwc3) -> None:
  """The four /proc files the extension reads; every argument is a (cpu0, cpu1) pair."""
  (root / "stat").write_text("\n".join([
    "cpu  0 0 0 0 0 0 0 0 0 0",
    f"cpu0 0 0 0 0 0 {irq[0]} {soft[0]} 0 0 0",
    f"cpu1 0 0 0 0 0 {irq[1]} {soft[1]} 0 0 0",
  ]) + "\n")
  (root / "softirqs").write_text("\n".join([
    "                    CPU0       CPU1",
    "          HI:          1          2",
    f"       TIMER: {timer[0]:10d} {timer[1]:10d}",
    f"      NET_RX: {net_rx[0]:10d} {net_rx[1]:10d}",
    "       BLOCK:          3          5",
    "       SCHED:         10         20",
    f"         RCU: {rcu[0]:10d} {rcu[1]:10d}",
  ]) + "\n")
  (root / "interrupts").write_text("\n".join([
    "            CPU0       CPU1",
    f"  9: {acpi[0]:10d} {acpi[1]:10d}   GIC  9-level   acpi",
    f" 992: {xhci[0]:10d} {xhci[1]:10d}   GIC 992-level   xhci-hcd:usb1",
    f" 993: {dwc3[0]:10d} {dwc3[1]:10d}   GIC 993-level   dwc3",
  ]) + "\n")


def test_self_report_reads_system_irq_softirq_deltas_from_a_synthetic_proc(tmp_path):
  """Per-CPU and total irq/softirq time, top-3 softirqs, top-3 IRQs and the USB IRQ lines."""
  clock = FakeClock(0.0)
  _proc_fixture(tmp_path, 0, 0, 0, 0)
  _write_system(tmp_path, (10, 30), (20, 40), (100, 200), (500, 600), (50, 70), (10, 20), (100, 200), (5, 6))
  s = SelfReport(proc=str(tmp_path), clock=clock)

  clock.t = 0.1
  _write_system(tmp_path, (20, 60), (40, 80), (200, 400), (600, 700), (100, 170), (15, 25), (110, 220), (6, 7))
  s.sample()
  snap = s.snapshot()

  assert snap["sysIrqMs"] == 400.0, snap              # +10 +30 ticks at 100 Hz
  assert snap["sysIrqMaxCpuMs"] == 300.0, snap        # cpu1 +30
  assert snap["sysSoftirqMs"] == 600.0, snap         # +20 +40
  assert snap["sysSoftirqMaxCpuMs"] == 400.0, snap   # cpu1 +40
  assert snap["softirqTop"] == ["TIMER=300", "RCU=200", "NET_RX=150"], snap
  assert snap["irqTop"] == ["992:xhci-hcd:usb1=30", "9:acpi=10", "993:dwc3=2"], snap
  assert snap["irqUsb"] == ["992:xhci-hcd:usb1=30", "993:dwc3=2"], snap


def test_self_report_system_sources_degrade_to_none(tmp_path):
  """A truncated /proc/stat or IRQ table costs only its own fields; nothing raises."""
  clock = FakeClock(0.0)
  _proc_fixture(tmp_path, 0, 0, 0, 0)
  (tmp_path / "stat").write_text("cpu  0 0 0 0\ncpu0 0 0\n")
  (tmp_path / "softirqs").write_text("CPU0 CPU1\n  TIMER: nope\n")
  (tmp_path / "interrupts").write_text("CPU0 CPU1\n 992: x y z\n")
  s = SelfReport(proc=str(tmp_path), clock=clock)
  clock.t = 0.1
  s.sample()
  snap = s.snapshot()
  assert snap["sysIrqMs"] is None and snap["sysSoftirqMs"] is None, snap
  assert snap["softirqTop"] is None and snap["irqTop"] is None and snap["irqUsb"] is None, snap


class _FakeSock:
  def __init__(self, raws):
    self.raws = list(raws)

  def receive(self, non_blocking=False):
    return self.raws.pop(0) if self.raws else None


def _oslog(mapping, tag="kernel") -> bytes:
  m = messaging.new_message("operatingSystemLog")
  m.operatingSystemLog.ts = 1_796_200_000_000_000
  m.operatingSystemLog.tag = tag
  m.operatingSystemLog.message = json.dumps(mapping)
  return m.to_bytes()


def test_usb_kernel_watch_keeps_the_latest_kernel_usb_line_and_age():
  clock = FakeClock(1000.0)
  first = _oslog({"SYSLOG_IDENTIFIER": "kernel", "__MONOTONIC_TIMESTAMP": "900000000",
                  "MESSAGE": "usb usb4-port1: cannot reset (err = -108)"})
  second = _oslog({"SYSLOG_IDENTIFIER": "kernel", "__MONOTONIC_TIMESTAMP": "900500000",
                   "MESSAGE": "xhci-hcd xhci-hcd.1.auto: Host not halted after 16000 microseconds."})
  userline = _oslog({"SYSLOG_IDENTIFIER": "systemd", "__MONOTONIC_TIMESTAMP": "900600000",
                     "MESSAGE": "usb unit stopped"}, tag="systemd")
  other = _oslog({"SYSLOG_IDENTIFIER": "kernel", "__MONOTONIC_TIMESTAMP": "900700000",
                  "MESSAGE": "random kernel line"})
  huge = _oslog({"SYSLOG_IDENTIFIER": "kernel", "__MONOTONIC_TIMESTAMP": "901000000",
                 "MESSAGE": "usb " + "x" * 70000})
  broken = b"not a log event"
  w = UsbKernelWatch(sock=_FakeSock([first, second, userline, other, huge, broken]), clock=clock)
  w.poll()

  snap = w.snapshot()
  assert snap["usbKernelMonoS"] == 900.5, snap
  assert snap["usbKernelAgeS"] == 99.5, snap
  assert snap["usbKernelText"].startswith("xhci-hcd"), snap
  assert w.seen == 2, "only the two kernel USB lines count"

  empty = UsbKernelWatch(sock=_FakeSock([]), clock=clock)
  empty.poll()
  assert empty.snapshot() == {"usbKernelMonoS": None, "usbKernelAgeS": None, "usbKernelText": None}


def test_self_report_merges_the_usb_watch(tmp_path):
  clock = FakeClock(500.0)
  _proc_fixture(tmp_path, 0, 0, 0, 0)
  w = UsbKernelWatch(sock=_FakeSock([_oslog({"SYSLOG_IDENTIFIER": "kernel",
                                             "__MONOTONIC_TIMESTAMP": "499000000",
                                             "MESSAGE": "usbpd usbpd0: USB Type-C disconnect"})]),
                     clock=clock)
  s = SelfReport(proc=str(tmp_path), clock=clock, usb_watch=w)
  clock.t = 500.1
  s.sample()
  snap = s.snapshot()
  assert snap["usbKernelMonoS"] == 499.0, snap
  assert snap["usbKernelAgeS"] == 1.1, snap
  assert snap["usbKernelText"] == "usbpd usbpd0: USB Type-C disconnect", snap


# --- C1: snapshot() against the appending params thread ---------------------------------------

class _AppendOnRead(dict):
  """A window sample that appends to the window when read.

  Deterministic stand-in for a GIL switch between two `next()` calls of the old
  `for w in self._window`: with a list() copy the append is harmless; iterating the deque raises
  RuntimeError: deque mutated during iteration.
  """

  source = None

  def get(self, key, default=None):
    if self.source is not None:
      self.source.append({"dt": 0.1})
    return super().get(key, default)


def test_snapshot_iterates_a_copy_so_a_mutation_mid_iteration_cannot_raise(tmp_path):
  """C1: the exact mechanism of the 13-221 raises/6 s, made deterministic (no timing, no threads)."""
  clock = FakeClock(0.0)
  _proc_fixture(tmp_path, 1_000_000, 10, 100, 20)
  s = SelfReport(proc=str(tmp_path), clock=clock)
  sample = _AppendOnRead({"dt": 0.1, "run_delay_ns": 1_000_000})
  sample.source = s._window
  s._window.append(sample)

  snap = s.snapshot()          # old code: RuntimeError: deque mutated during iteration
  assert snap["runDelayMs"] == 1.0, snap
  assert snap["selfWindowS"] == 0.1, snap
  assert set(snap) == set(SelfReport.EMPTY_SNAPSHOT)


def test_snapshot_never_raises_while_a_thread_appends_to_the_window(tmp_path):
  """C1: the real race - a thread sampling (appending) while snapshot() is called repeatedly."""
  clock = FakeClock(0.0)
  _proc_fixture(tmp_path, 0, 0, 0, 0)
  s = SelfReport(proc=str(tmp_path), clock=clock)
  stop = threading.Event()

  def appender():
    while not stop.is_set():
      clock.t += 0.1
      s.sample()               # real sampler: appends to the maxlen-10 deque

  old_switch = sys.getswitchinterval()
  sys.setswitchinterval(1e-4)   # force frequent GIL switches inside the iteration
  t = threading.Thread(target=appender, daemon=True)
  t.start()
  calls = 0
  try:
    deadline = time.monotonic() + 1.5
    while time.monotonic() < deadline:
      snap = s.snapshot()       # old code: raises within a few thousand calls
      assert set(snap) == set(SelfReport.EMPTY_SNAPSHOT)
      calls += 1
  finally:
    stop.set()
    t.join(5)
    sys.setswitchinterval(old_switch)
  assert not t.is_alive()
  assert calls > 1000, f"the budget did not actually run ({calls} snapshot calls)"


class _RaisingWatch:
  def poll(self):
    pass

  def snapshot(self):
    raise RuntimeError("usb watch exploded")


def test_snapshot_degrades_to_the_all_none_dict_when_a_source_raises(tmp_path):
  """C1: a failing source costs all None fields, never the whole context (and never a raise)."""
  clock = FakeClock(0.0)
  _proc_fixture(tmp_path, 1_000_000, 10, 100, 20)
  s = SelfReport(proc=str(tmp_path), clock=clock, usb_watch=_RaisingWatch())
  clock.t = 0.1
  s.sample()
  snap = s.snapshot()          # old code: RuntimeError out of snapshot()
  assert snap == SelfReport.EMPTY_SNAPSHOT, snap
  assert snap is not SelfReport.EMPTY_SNAPSHOT, "must be a copy: a caller may not poison the default"


# --- C2: params_thread must survive a failing sampler -----------------------------------------

class _RaisingSampler:
  """A SelfReport stand-in whose sample() always raises, like a non-OSError procfs read."""

  def __init__(self):
    self.calls = 0

  def sample(self):
    self.calls += 1
    raise RuntimeError("sampler read exploded")

  def snapshot(self):
    return dict(SelfReport.EMPTY_SNAPSHOT)


def _run_params_thread(d, seconds=0.4):
  """Run the real SelfdriveD.params_thread; return (thread, uncaught exceptions it died with)."""
  caught = []
  old_hook = threading.excepthook
  threading.excepthook = lambda args: caught.append(args.exc_value)
  evt = threading.Event()
  t = threading.Thread(target=d.params_thread, args=(evt,), daemon=True)
  try:
    t.start()
    time.sleep(seconds)      # 3-4 real 0.1 s batches
  finally:
    evt.set()
    t.join(5)
    threading.excepthook = old_hook
  return t, caught


def test_params_thread_survives_a_sampler_that_raises():
  """C2: the real thread body, real Params reads, a sampler that always raises.

  Before the guard the thread died on the first batch (threading.excepthook saw the exception and
  every later Params refresh stopped); now it keeps stepping and counts the failures.
  """
  params = FakeParams()
  d = _make_selfdrived(params)
  d.self_report = _RaisingSampler()
  t, caught = _run_params_thread(d)

  assert not caught, f"params_thread died: {caught}"
  assert not t.is_alive()
  assert d.self_report.calls >= 2, d.self_report.calls
  assert d.self_report_errors == d.self_report.calls, (d.self_report_errors, d.self_report.calls)
  # the other refreshes kept happening after every failure
  assert params.reads["IsMetric"] >= 2 and params.reads["IsLdwEnabled"] >= 2, dict(params.reads)
  assert params.reads["ChestnutLoading"] >= 2, dict(params.reads)
  assert params.reads["DriveModePersonality"] >= 2, dict(params.reads)


def test_params_thread_survives_invalid_utf8_in_proc(tmp_path):
  """C2: a non-UTF-8 byte in /proc/interrupts is a ValueError, not an OSError.

  Proven against the real thread: the old code killed params_thread here (Opus's q4 probe), so
  IsMetric/MADS/Chestnut stopped refreshing. Now the table degrades to null and the batch continues.
  """
  _proc_fixture(tmp_path, 1_000_000, 10, 100, 20)
  (tmp_path / "stat").write_text("cpu  0 0 0 0 0 0 0 0 0 0\ncpu0 0 0 0 0 0 7 9 0 0 0\n")
  (tmp_path / "softirqs").write_text("CPU0\n       TIMER: 10\n")
  (tmp_path / "interrupts").write_bytes(b"           CPU0\n  9: 1 GIC acpi\n 992: \xff\xfe xhci-hcd:usb1\n")

  params = FakeParams()
  d = _make_selfdrived(params)
  d.self_report = SelfReport(proc=str(tmp_path))
  t, caught = _run_params_thread(d)

  assert not caught, f"params_thread died on invalid UTF-8: {caught}"
  assert not t.is_alive()
  assert d.self_report_errors == 0, "the read itself degrades to null; the guard is not even needed"
  assert params.reads["IsMetric"] >= 2 and params.reads["ChestnutLoading"] >= 2, dict(params.reads)
  snap = d.self_report.snapshot()
  assert snap["irqTop"] is None and snap["irqUsb"] is None, snap
  assert snap["sysIrqMs"] is not None, snap    # the rest of /proc/stat still parsed



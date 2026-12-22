"""hardwared must keep publishing deviceState while /data is stalled (routes 189/18b/193: 3.8-8.0 s silences), and while a
thermal-zone / PMIC fuel-gauge / INA231 / USB-C sysfs read is stalled (route 000001d9: 1.6-5.9 s silences)."""
import builtins
import errno
import io
import queue
import threading
import time
import types
from pathlib import Path
from typing import Any, cast

import openpilot.cereal.messaging as messaging
from openpilot.common.hardware import usb as hw_usb
from openpilot.common.hardware.base import ThermalConfig
from openpilot.common.hardware.comma import hardware as comma_hardware
from openpilot.common.hardware.comma.hardware import HardwareComma
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.hardware import hardwared
from openpilot.system.hardware.params_worker import ParamsWorker


class FakeSubMaster:
  """Stands in for SubMaster(poll="pandaStates"): ~20 Hz updates; hardwared's gate (frame % 10) then publishes at ~2 Hz."""
  PERIOD = 0.05

  def __init__(self, services, poll=None):
    self.frame = -1
    self.services = services
    self.updated = dict.fromkeys(services, False)
    self.recv_time = dict.fromkeys(services, time.monotonic())
    self.alive = dict.fromkeys(services, False)
    self.valid = dict.fromkeys(services, True)
    self.data = {s: getattr(messaging.new_message(s), s) for s in services if s != "pandaStates"}
    self.data["pandaStates"] = []

  def update(self, timeout=100):
    time.sleep(self.PERIOD)
    self.frame += 1
    self.recv_time["pandaStates"] = time.monotonic()

  def __getitem__(self, s):
    return self.data[s]


class FakeSubMasterInCar(FakeSubMaster):
  """A panda that reports the car battery (12 V), so PowerMonitoring integrates the device's draw offroad."""
  def __init__(self, services, poll=None):
    super().__init__(services, poll)
    self.data["peripheralState"].pandaType = "tres"
    self.data["peripheralState"].voltage = 12000


class FakeSubMasterIgnition(FakeSubMasterInCar):
  """The ignition is on (the panda reports its ignition line): onroad conditions run and the temperature alert shows.
  Startup stays blocked here (terms not accepted), so hardwared publishes on every pandaStates frame (its ign_edge)."""
  def __init__(self, services, poll=None):
    super().__init__(services, poll)
    self._panda_msg = messaging.new_message("pandaStates", 1)
    ps = self._panda_msg.pandaStates
    ps[0].pandaType = "tres"
    ps[0].ignitionLine = True
    ps[0].harnessStatus = "normal"
    self.data["pandaStates"] = ps

  def update(self, timeout=100):
    super().update(timeout)
    self.updated["pandaStates"] = True


class FakePubMaster:
  sends: list[float] = []
  states: list[dict] = []   # what each sent deviceState said about the sensor-derived fields

  def __init__(self, services):
    pass

  def send(self, s, msg):
    t = time.monotonic()
    ds = msg.deviceState
    FakePubMaster.states.append({"t": t, "cpu": list(ds.cpuTempC), "gpu": list(ds.gpuTempC), "pmic": list(ds.pmicTempC),
                                 "mem": ds.memoryTempC, "max_temp": ds.maxTempC, "status": str(ds.thermalStatus),
                                 "fan": ds.fanSpeedPercentDesired, "power": ds.powerDrawW, "som": ds.somPowerDrawW,
                                 "usb": ds.usbState.connected, "energy": ds.offroadPowerUsageUwh})
    FakePubMaster.sends.append(t)


HELD = {"cpu": [50.] * 8, "gpu": [50.] * 2, "pmic": [50.] * 2, "mem": 50.}   # every temperature field at FakeCommaSysfs' 50 C


def held_temperatures(s: dict) -> bool:
  """Every published temperature is the last real reading (50 C), the filtered maximum included: nothing invented."""
  return all(s[k] == v for k, v in HELD.items()) and abs(s["max_temp"] - 50.) < 1e-6


class _SlowStores(dict):
  """A SensorSampler cache dict whose stores of the `slow` keys take `delay` s AFTER the entry is in place: the moment
  between the two halves of a value + stamp update, widened from nanoseconds to a window a concurrent get() lands in."""
  def __init__(self, base, slow, delay, storing):
    super().__init__(base)
    self.slow, self.delay, self.storing = slow, delay, storing

  def __setitem__(self, key, value):
    super().__setitem__(key, value)
    if key in self.slow:
      self.storing.set()
      time.sleep(self.delay)
      self.storing.clear()


class _AuditedLock:
  """SensorSampler's lock with an audit at every release. get() reads under this lock, so a release is the only moment
  another thread can look at the cache: the audit checks the cache is whole there."""
  def __init__(self, inner, audit):
    self.inner, self.audit = inner, audit

  def __enter__(self):
    self.inner.acquire()
    return self

  def __exit__(self, *exc):
    try:
      self.audit()
    finally:
      self.inner.release()

  def acquire(self, *a, **kw):
    return self.inner.acquire(*a, **kw)

  def release(self):
    try:
      self.audit()
    finally:
      self.inner.release()

  def locked(self):
    return self.inner.locked()


class DataStall:
  """Makes every Params file op block (like a /data ext4 journal stall) while `stalled` is set."""

  def __init__(self, mocker):
    self.stalled = threading.Event()
    self.release = threading.Event()
    self.blocked_calls = 0
    for name in ("get", "get_bool", "put", "put_bool", "remove"):
      orig = getattr(Params, name)
      mocker.patch.object(Params, name, self._wrap(orig))

  def _wrap(self, orig):
    stall = self

    def wrapper(*args, **kwargs):
      if stall.stalled.is_set():
        stall.blocked_calls += 1
        stall.release.wait(10)
      return orig(*args, **kwargs)
    return wrapper


class NoChestnutStatus:
  """ChestnutStatus isn't under test; stubbed because a locally built libparams_c can predate its alert keys."""
  def update(self, *args, **kwargs):
    pass


THERMAL_ZONE = "/sys/devices/virtual/thermal/thermal_zone{}/temp"
BMS_VOLTAGE = "/sys/class/power_supply/bms/voltage_now"
BMS_CURRENT = "/sys/class/power_supply/bms/current_now"
INA231 = "/sys/class/hwmon/hwmon1/power1_input"
TYPEC = "/sys/class/power_supply/usb/typec_cc_orientation"
STALL_S = 6.0   # route 000001d9's longest: 5.84 s in bms/{voltage,current}_now
PUBLISH_THREAD = "deviceState-publish"


class _HookedPath:
  """usb.read_int(TYPEC_CC_ORIENTATION_PATH) only calls .read_text(): served by the fake sysfs."""
  def __init__(self, sysfs, path):
    self.sysfs, self.path = sysfs, path

  def read_text(self):
    return self.sysfs.read(self.path)


class FakeCommaSysfs:
  """The comma's sysfs files behind deviceState's temperatures, power and USB-C cable, served from memory to the REAL comma
  read code - ThermalZone.read, HardwareComma.get_som_power_draw / get_current_power_draw, usb.cable_connected - with a
  per-file stall: a read of a stalled file blocks the calling thread (GIL released, like a read syscall) until the stall
  ends, then returns the file's content as it is then. Every read is recorded with the thread that made it."""

  def __init__(self, mocker):
    self.files: dict[str, str] = {}
    self.block_until: dict[str, float] = {}
    self.delay_next: dict[str, float] = {}   # the next read of this file takes this long (one read only)
    self.fail: dict[str, Exception] = {}
    self.reads: list[tuple[str, str, float]] = []   # (thread name, path, monotonic time the read began)
    self.release = threading.Event()
    self._lock = threading.Lock()
    self.config = HardwareComma.get_thermal_config(cast(HardwareComma, hardwared.HARDWARE))   # the comma's 14 zones (not mici)
    self.zones = [*self.config.cpu, *self.config.gpu, self.config.dsp, self.config.memory, *self.config.pmic]
    for n, zone in enumerate(self.zones):
      zone.zone_number = n   # no /sys/devices/virtual/thermal scan
    self.set_temps(50.)
    self.set_power(ina_w=3.0, som_w=4.0)
    self.set_cable(True)

    real_open = builtins.open

    def fake_open(file, *args, **kwargs):
      if isinstance(file, str) and file in self.files:
        return io.StringIO(self.read(file))
      return real_open(file, *args, **kwargs)
    hw = hardwared.HARDWARE
    mocker.patch.object(builtins, "open", fake_open)
    mocker.patch.object(hw_usb, "TYPEC_CC_ORIENTATION_PATH", _HookedPath(self, TYPEC))
    mocker.patch.object(hw, "get_thermal_config", lambda: self.config)
    mocker.patch.object(hw, "get_som_power_draw", types.MethodType(HardwareComma.get_som_power_draw, hw))
    mocker.patch.object(hw, "get_current_power_draw", types.MethodType(HardwareComma.get_current_power_draw, hw))
    # since the 7875c7bb3a sync the INA231's directory is looked up by its driver's name (hwmon numbers depend on probe order)
    mocker.patch.object(comma_hardware, "hwmon", lambda name: Path(INA231).parent if name == "ina231" else None)

  def set_temps(self, c: float) -> None:
    with self._lock:
      for n in range(len(self.zones)):
        self.files[THERMAL_ZONE.format(n)] = str(int(c * 1000))

  def set_power(self, ina_w: float, som_w: float) -> None:
    with self._lock:
      self.files[INA231] = str(int(ina_w * 1e6))                    # uW
      self.files[BMS_VOLTAGE] = "4000000"                            # uV
      self.files[BMS_CURRENT] = str(int(som_w * 1e12 / 4000000))     # uA

  def set_cable(self, connected: bool) -> None:
    with self._lock:
      self.files[TYPEC] = "1" if connected else "0"

  def stall(self, path: str, seconds: float = STALL_S) -> tuple[float, float]:
    """Stall `path` for `seconds` from now; returns (now, when the first stalled read began)."""
    t = time.monotonic()
    with self._lock:
      self.block_until[path] = t + seconds
    return t, self.wait_read(path, t)

  def wait_read(self, path: str, since: float, timeout: float = 2.0) -> float:
    """When the first read of `path` that began at or after `since` began (the sampler reads each file at 2 Hz)."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
      with self._lock:
        hit = next((t for _, p, t in self.reads if p == path and t >= since), None)
      if hit is not None:
        return hit
      time.sleep(0.01)
    raise AssertionError(f"no read of {path} within {timeout} s")

  def read(self, path: str) -> str:
    t = time.monotonic()
    with self._lock:
      self.reads.append((threading.current_thread().name, path, t))
      err, until = self.fail.get(path), max(self.block_until.get(path, 0.), t + self.delay_next.pop(path, 0.))
    if err is not None:
      raise err
    if until > t:
      self.release.wait(until - t)
    with self._lock:
      return self.files[path]


class TestHardwaredStall(OpenpilotTestCase):
  def setup_method(self):
    mocker = self._fixture("mocker")
    mocker.patch.object(hardwared, "ChestnutStatus", NoChestnutStatus)
    mocker.patch.object(hardwared.messaging, "SubMaster", FakeSubMaster)
    mocker.patch.object(hardwared.messaging, "PubMaster", FakePubMaster)
    FakePubMaster.sends = []
    FakePubMaster.states = []
    self.mocker = mocker
    self.end_event = threading.Event()
    self.thread = None
    self.sysfs = None

  def teardown_method(self):
    self.end_event.set()
    if self.sysfs is not None:
      self.sysfs.release.set()   # nothing may stay blocked in a fake read after the test
    if self.thread is not None:
      self.thread.join(15)

  def _start(self):
    self.thread = threading.Thread(target=hardwared.hardware_thread, args=(self.end_event, queue.Queue(maxsize=1)),
                                   name=PUBLISH_THREAD, daemon=True)
    self.thread.start()
    t0 = time.monotonic()
    while len(FakePubMaster.sends) < 3:
      assert time.monotonic() - t0 < 20, "hardware_thread never published"
      time.sleep(0.05)

  def test_blocked_data_does_not_delay_device_state(self):
    stall = DataStall(self.mocker)
    self._start()

    # /data stops answering for 3 s (193 was 8 s)
    n0 = len(FakePubMaster.sends)
    stall.stalled.set()
    t_stall = time.monotonic()
    time.sleep(3.0)
    during = [t for t in FakePubMaster.sends[n0:] if t >= t_stall]
    stall.stalled.clear()
    stall.release.set()

    assert stall.blocked_calls > 0, "the stall never hit a params op - test is not exercising anything"
    # 2 Hz -> ~6 sends in 3 s; on the base code this is 0-1 (the loop sits in the blocked params op)
    assert len(during) >= 4, f"only {len(during)} deviceState sends during a 3 s /data stall"
    gaps = [b - a for a, b in zip([t_stall] + during, during, strict=False)]
    assert max(gaps) < 1.0, f"deviceState gap {max(gaps):.2f} s while /data was stalled"

  def test_slow_iteration_names_slowest_step(self):
    events = []
    real_event = hardwared.cloudlog.event
    self.mocker.patch.object(hardwared.cloudlog, "event", lambda name, **kw: (events.append((name, kw)), real_event(name, **kw)))
    slow = threading.Event()
    # a call that stays on the publish thread (the power draw this test used to slow down is SensorSampler's since
    # 2026-12-12, and a slow sensor read no longer makes a slow iteration - see TestSensorStall)
    real_device_type = hardwared.HARDWARE.get_device_type

    def device_type():
      if slow.is_set():
        slow.clear()
        time.sleep(0.5)
      return real_device_type()
    self.mocker.patch.object(hardwared.HARDWARE, "get_device_type", device_type)
    self._start()
    slow.set()
    t0 = time.monotonic()
    while not any(e[0] == "hardwared slow iteration" for e in events):
      assert time.monotonic() - t0 < 5, "no slow-iteration cloudlog"
      time.sleep(0.05)
    kw = next(e[1] for e in events if e[0] == "hardwared slow iteration")
    assert kw["slowest_step"] == "thermal"
    assert kw["duration"] >= 0.5 and kw["slowest_duration"] >= 0.5

  def test_values_still_persisted(self):
    self._start()
    params = Params()
    t0 = time.monotonic()
    while params.get("UptimeOffroad") is None:   # written at count 0, persisted by the worker
      assert time.monotonic() - t0 < 5, "UptimeOffroad never persisted"
      time.sleep(0.05)
    assert params.get_bool("IsEngaged") is False
    params.put_bool("OnroadCycleRequested", True, block=True)
    t0 = time.monotonic()
    while params.get_bool("OnroadCycleRequested"):  # picked up by the cached read, cleared through the worker
      assert time.monotonic() - t0 < 5, "OnroadCycleRequested was not consumed"
      time.sleep(0.05)

  # ---------------- 2026-12-12: the sysfs reads route 000001d9 stalled in, off the publish thread ----------------

  def _record_logs(self):
    events, exceptions = [], []
    real_event, real_exception = hardwared.cloudlog.event, hardwared.cloudlog.exception
    self.mocker.patch.object(hardwared.cloudlog, "event", lambda name, **kw: (events.append((name, kw)), real_event(name, **kw)))
    self.mocker.patch.object(hardwared.cloudlog, "exception",
                             lambda msg, *a, **kw: (exceptions.append(msg), real_exception(msg, *a, **kw)))
    return events, exceptions

  def _record_iterations(self):
    durations: list[tuple[float, float]] = []   # (end, duration) of every publish-loop iteration
    real_finish = hardwared.StepTimer.finish

    def finish(timer, count):
      total = real_finish(timer, count)
      durations.append((time.monotonic(), total))
      return total
    self.mocker.patch.object(hardwared.StepTimer, "finish", finish)
    return durations

  def _assert_on_schedule(self, durations, t0, t1):
    """Every iteration that ended in [t0, t1] took < 0.6 s, and deviceState went out at 2 Hz: no gap of 1 s or more."""
    slow = [round(d, 2) for end, d in durations if t0 <= end <= t1 and d >= 0.6]
    assert not slow, f"deviceState iterations took {slow} s while a sensor read was stalled"
    sends = [t for t in FakePubMaster.sends if t0 <= t <= t1]
    assert len(sends) >= 2 * (t1 - t0) - 2, f"only {len(sends)} deviceState sends in {t1 - t0:.1f} s"
    gaps = [b - a for a, b in zip([t0, *sends], [*sends, t1], strict=True)]
    assert max(gaps) < 1.0, f"deviceState gap {max(gaps):.2f} s while a sensor read was stalled"

  def _states(self, t0, t1):
    return [s for s in FakePubMaster.states if t0 <= s["t"] <= t1]

  def _record_temperature_alert(self) -> dict[int, tuple[bool, str | None]]:
    """(show, extra_text) of the Offroad_TemperatureTooHigh alert per published frame, keyed by the frame's index in
    FakePubMaster.states (the loop sets the alert once per iteration, before that iteration's send)."""
    alerts: dict[int, tuple[bool, str | None]] = {}
    real_set_alert = hardwared.ParamsWorker.set_alert

    def set_alert(worker, alert, show, extra_text=None):
      if alert == "Offroad_TemperatureTooHigh":
        alerts[len(FakePubMaster.states)] = (show, extra_text)
      return real_set_alert(worker, alert, show, extra_text)
    self.mocker.patch.object(hardwared.ParamsWorker, "set_alert", set_alert)
    return alerts

  def _indexed(self, t0, t1):
    return [(i, s) for i, s in enumerate(FakePubMaster.states) if t0 <= s["t"] <= t1]

  def _check_sensor_stall(self, path, field, group, old, new, change):
    """`path` blocks for STALL_S (its values change meanwhile); deviceState must keep 2 Hz, publish the held `old` value of
    `field` throughout, run the fan at 100 % once the temperatures are stale, then publish `new` once the read returns."""
    self.mocker.patch.object(hardwared.messaging, "SubMaster", FakeSubMasterInCar)   # PowerMonitoring integrates too
    events, _ = self._record_logs()
    durations = self._record_iterations()
    self.sysfs = sysfs = FakeCommaSysfs(self.mocker)
    self._start()
    first_send = FakePubMaster.sends[0]
    assert self._states(0, time.monotonic())[-1][field] == old

    t_stall, t_block = sysfs.stall(path)   # t_block: the stalled read began (by then the temperatures were last read)
    change(sysfs)                          # new values, visible once the stalled read returns
    t_end = t_stall + STALL_S
    time.sleep(max(0., t_end + 1.5 - time.monotonic()))

    self._assert_on_schedule(durations, t_stall, t_end)
    publish_reads = sorted({p for name, p, t in sysfs.reads if name == PUBLISH_THREAD and t > first_send})
    assert not publish_reads, f"the deviceState thread read {publish_reads} itself"
    during = self._states(t_stall, t_end - 0.1)
    assert during and all(s[field] == old for s in during), f"{field} during the stall: {[s[field] for s in during]}"
    assert all(s["status"] == "ok" for s in during)
    stale = self._states(t_block + hardwared.SENSOR_STALE_S + 0.3, t_end - 0.1)
    assert stale and all(s["fan"] == 100 for s in stale), f"fan with stale temperatures: {[s['fan'] for s in stale]}"
    after = self._states(t_end + 1.0, time.monotonic())
    assert after and after[-1][field] == new, f"{field} after the stall: {after[-1][field] if after else None}"
    assert after[-1]["fan"] < 100 and after[-1]["status"] == "ok"

    slow = [kw for name, kw in events if name == "hardwared sensor read slow"]
    assert any(kw["read"] == group and kw["duration"] >= STALL_S - 1.0 for kw in slow), slow
    assert any(name == "hardwared sensor stale" for name, _ in events)
    assert any(name == "hardwared sensor recovered" for name, _ in events)

  def test_sensor_stall_thermal_zone(self):
    self._check_sensor_stall(THERMAL_ZONE.format(3), "cpu", "thermal", [50.] * 8, [55.] * 8, lambda s: s.set_temps(55.))

  def test_sensor_stall_bms_voltage_now(self):
    self._check_sensor_stall(BMS_VOLTAGE, "som", "som_power_draw", 4.0, 5.0, lambda s: s.set_power(ina_w=3.0, som_w=5.0))

  def test_sensor_stall_bms_current_now(self):
    self._check_sensor_stall(BMS_CURRENT, "som", "som_power_draw", 4.0, 5.0, lambda s: s.set_power(ina_w=3.0, som_w=5.0))

  def test_sensor_stall_ina231(self):
    self._check_sensor_stall(INA231, "power", "power_draw", 3.0, 3.5, lambda s: s.set_power(ina_w=3.5, som_w=4.0))

  def test_sensor_stall_usb_c(self):
    self._check_sensor_stall(TYPEC, "usb", "usb_connected", True, False, lambda s: s.set_cable(False))

  def test_stale_sensors_take_the_conservative_path_and_recover(self):
    # shortened limits (create=True: the same test reaches its first assertion on code without them)
    self.mocker.patch.object(hardwared, "SENSOR_STALE_S", 1.0, create=True)
    self.mocker.patch.object(hardwared, "SENSOR_HOLD_S", 3.0, create=True)
    self.mocker.patch.object(hardwared.messaging, "SubMaster", FakeSubMasterInCar)
    events, _ = self._record_logs()
    durations = self._record_iterations()
    self.sysfs = sysfs = FakeCommaSysfs(self.mocker)
    self._start()
    before = FakePubMaster.states[-1]
    assert before["status"] == "ok" and before["fan"] < 100 and before["cpu"] == [50.] * 8

    # one sampler thread: a stuck temperature read leaves every value without a new reading
    t_stall, _ = sysfs.stall(THERMAL_ZONE.format(12))   # pm8998_tz, a PMIC zone
    sysfs.set_temps(52.)
    t_end = t_stall + STALL_S
    time.sleep(max(0., t_end + 1.5 - time.monotonic()))

    # the values were last read at most 0.5 s before t_stall (2 Hz) and at the latest at t_stall
    self._assert_on_schedule(durations, t_stall, t_end)
    held = self._states(t_stall + 1.15, t_stall + 2.4)       # stale (> 1 s), still within the hold (< 3 s)
    blind = self._states(t_stall + 3.15, t_end - 0.1)        # the hold has run out
    assert held and blind
    for s in held + blind:   # the last real reading is what is published: never a default that reads cool
      assert s["cpu"] == [50.] * 8 and s["max_temp"] >= 49.9, s
      assert s["fan"] == 100, s
    assert all(s["status"] == "ok" for s in held), [s["status"] for s in held]
    assert all(s["status"] == "overheated" for s in blind), [s["status"] for s in blind]
    # telemetry: held, then the read-failure defaults (0 W, cable not connected)
    assert all(s["power"] == 3.0 and s["som"] == 4.0 and s["usb"] for s in held), held
    assert all(s["power"] == 0. and s["som"] == 0. and not s["usb"] for s in blind), blind
    # the offroad energy budget keeps integrating the last real draw (3 W) past the hold, never 0 W
    rate_w = (blind[-1]["energy"] - blind[0]["energy"]) * 3600 / 1e6 / (blind[-1]["t"] - blind[0]["t"])
    assert 2.4 < rate_w < 3.6, rate_w

    after = self._states(t_end + 1.0, time.monotonic())
    assert after and after[-1]["status"] == "ok" and after[-1]["fan"] < 100 and after[-1]["cpu"] == [52.] * 8, after[-1:]
    assert after[-1]["power"] == 3.0 and after[-1]["som"] == 4.0 and after[-1]["usb"], after[-1:]
    stale = [kw for name, kw in events if name == "hardwared sensor stale"]
    assert [kw["hold_expired"] for kw in stale] == [False, True], stale
    assert stale[0]["reading"] == "thermal"
    assert any(name == "hardwared sensor recovered" for name, _ in events)

  def test_a_failing_sensor_read_cannot_stop_the_loop(self):
    events, exceptions = self._record_logs()
    durations = self._record_iterations()
    self.sysfs = sysfs = FakeCommaSysfs(self.mocker)
    failing = threading.Event()
    hw = hardwared.HARDWARE
    real_som, real_power = hw.get_som_power_draw, hw.get_current_power_draw

    def som():
      if failing.is_set():
        raise RuntimeError("bms gone")
      return real_som()

    def power():
      if failing.is_set():
        raise RuntimeError("ina231 gone")
      return real_power()
    self.mocker.patch.object(hw, "get_som_power_draw", som)
    self.mocker.patch.object(hw, "get_current_power_draw", power)
    self._start()

    t_fail = time.monotonic()
    failing.set()
    sysfs.fail[THERMAL_ZONE.format(5)] = OSError(errno.EIO, "Input/output error")
    sysfs.fail[TYPEC] = RuntimeError("typec gone")
    sysfs.wait_read(THERMAL_ZONE.format(5), t_fail)   # a temperature read has failed: from here no sample can store 57
    sysfs.set_temps(57.)
    time.sleep(max(0., t_fail + 4.0 - time.monotonic()))
    t_ok = time.monotonic()
    failing.clear()
    sysfs.fail.clear()
    time.sleep(1.5)

    self._assert_on_schedule(durations, t_fail, t_ok)
    assert any(t.name == "hardwared-sensors" and t.is_alive() for t in threading.enumerate()), "the sampler thread died"
    failed = [m for m in exceptions if m.startswith("hardwared sensor read failed")]
    # 4 reads failing at 2 Hz for 4 s: logged once each, the rest counted (SENSOR_LOG_PERIOD_S)
    assert 1 <= len(failed) <= 4, failed
    during = self._states(t_fail + 0.6, t_ok)
    assert during and all(s["cpu"] == [50.] * 8 and s["som"] == 4.0 for s in during)   # last good values kept
    assert during[-1]["fan"] == 100   # stale temperatures after 2 s
    after = FakePubMaster.states[-1]
    assert after["t"] > t_ok + 1.0 and after["cpu"] == [57.] * 8 and after["som"] == 4.0 and after["fan"] < 100, after

  def test_a_slow_first_sample_does_not_publish_a_false_overheat(self):
    self.sysfs = sysfs = FakeCommaSysfs(self.mocker)
    sysfs.delay_next[THERMAL_ZONE.format(0)] = 0.5   # the very first read is slow (0.5 s), not stuck
    self._start()
    first = FakePubMaster.states[0]
    assert first["cpu"] == [50.] * 8 and first["status"] == "ok" and first["fan"] < 100, first

  def test_no_temperature_yet_is_treated_as_blind_until_one_arrives(self):
    self.sysfs = sysfs = FakeCommaSysfs(self.mocker)
    sysfs.delay_next[THERMAL_ZONE.format(0)] = 4.0   # the first read is stuck past the startup wait (SENSOR_STALE_S)
    self._start()
    t_end = sysfs.wait_read(THERMAL_ZONE.format(0), 0.) + 4.0
    blind = self._states(0, t_end - 0.1)
    assert blind, "no deviceState before the first temperature arrived"
    for s in blind:   # nothing read: no temperature published (not a 0 C one), overheated, fan 100 %
      assert s["cpu"] == [] and s["status"] == "overheated" and s["fan"] == 100, s
    time.sleep(max(0., t_end + 1.5 - time.monotonic()))
    after = FakePubMaster.states[-1]
    assert after["cpu"] == [50.] * 8 and after["status"] == "ok" and after["fan"] < 100, after
    # the first real reading starts the temperature filter at that reading, not on a ramp up from the 0 C nobody read
    first_real = next(s for s in FakePubMaster.states if s["cpu"])
    assert first_real["max_temp"] >= 49.9, first_real

  def test_each_sensor_file_is_read_once_per_sample(self):
    self.mocker.patch.object(hardwared, "SENSOR_PERIOD_S", 60.)   # one sample, then a long wait
    self.sysfs = sysfs = FakeCommaSysfs(self.mocker)
    sampler = hardwared.SensorSampler(sysfs.config)
    try:
      counts: dict[str, int] = {}
      for name, path, _ in sysfs.reads:
        assert name == "hardwared-sensors"
        counts[path] = counts.get(path, 0) + 1
      expected = {THERMAL_ZONE.format(n) for n in range(14)} | {BMS_VOLTAGE, BMS_CURRENT, INA231, TYPEC}
      assert set(counts) == expected and set(counts.values()) == {1}, counts
      now = time.monotonic()
      assert sampler.get("som_power_draw", now)[0] == 4.0 and sampler.get("power_draw", now)[0] == 3.0
      assert sampler.get("usb_connected", now)[0] is True and sampler.get("thermal", now)[0]["cpuTempC"] == [50.] * 8
    finally:
      sampler.stop()

  # ---------------- 2026-12-12 review (REVIEW-sampler-lane.md): D1, D3, D4, D12 and the 60 s / dead-sampler checks -----

  def test_a_60s_block_on_the_fuel_gauge_holds_then_floors_and_recovers(self):
    """Review check (b) with the REAL limits: bms/current_now blocked 60 s (8x anything logged). One sampler thread, so
    every value ages with it. deviceState keeps 2 Hz throughout; from 2 s the fan runs at 100 % with every temperature
    (maxTempC too) held at the last real reading; from 30 s thermalStatus is OVERHEATED, the temperatures still held,
    the alert names the sensor instead of a number, the telemetry falls back to 0 W / unplugged; once the read returns
    by itself the new values are published and everything recovers."""
    self.mocker.patch.object(hardwared.messaging, "SubMaster", FakeSubMasterInCar)
    events, _ = self._record_logs()
    durations = self._record_iterations()
    alerts = self._record_temperature_alert()
    self.sysfs = sysfs = FakeCommaSysfs(self.mocker)
    self._start()
    first_send = FakePubMaster.sends[0]
    t_stall, t_block = sysfs.stall(BMS_CURRENT, 60.0)   # t_block: the stuck read began, right after this sample's zones
    sysfs.set_temps(52.)                                 # new values, published only once the stuck read returns
    sysfs.set_power(ina_w=3.5, som_w=5.0)
    t_end = t_stall + 60.0
    time.sleep(max(0., t_end + 2.5 - time.monotonic()))

    self._assert_on_schedule(durations, t_stall, t_end)
    publish_reads = sorted({p for name, p, t in sysfs.reads if name == PUBLISH_THREAD and t > first_send})
    assert not publish_reads, f"the deviceState thread read {publish_reads} itself"
    # the shipped limits, written out (not read from the module): 2 s to stale, 30 s to the hold's end. The zones and the
    # INA231 were read just before t_block, the fuel gauge and the cable one sample (0.5 s) earlier
    held = self._indexed(t_block + 2.0 + 0.3, t_block + 30.0 - 0.8)
    blind = self._indexed(t_block + 30.0 + 0.4, t_end - 0.1)
    assert len(held) > 40 and len(blind) > 40, (len(held), len(blind))
    for i, s in held:
      assert held_temperatures(s) and s["fan"] == 100 and s["status"] == "ok", s
      assert s["power"] == 3.0 and s["som"] == 4.0 and s["usb"], s
      assert alerts[i] == (False, "50.0C"), alerts[i]
    for i, s in blind:
      assert held_temperatures(s) and s["fan"] == 100 and s["status"] == "overheated", s
      assert s["power"] == 0. and s["som"] == 0. and not s["usb"], s
      assert alerts[i] == (False, "temperature sensor"), alerts[i]

    after = self._indexed(t_end + 1.0, time.monotonic())
    assert after, "no deviceState after the read returned"
    i, last = after[-1]
    assert last["cpu"] == [52.] * 8 and last["status"] == "ok" and last["fan"] < 100, last
    assert last["power"] == 3.5 and last["som"] == 5.0 and last["usb"], last
    assert alerts[i][0] is False and (alerts[i][1] or "").endswith("C") and alerts[i][1] != "temperature sensor", alerts[i]
    slow = [kw for name, kw in events if name == "hardwared sensor read slow"]
    assert any(kw["read"] == "som_power_draw" and kw["duration"] >= 59. for kw in slow), slow
    stale = [kw for name, kw in events if name == "hardwared sensor stale"]
    assert [kw["hold_expired"] for kw in stale] == [False, True] and stale[0]["reading"] == "som_power_draw", stale
    assert any(name == "hardwared sensor recovered" for name, _ in events)

  def test_a_sampler_that_dies_after_one_sample_ends_in_the_hold(self):
    """Review Q2 / D8: the sampler thread ENDS (it is gone, not blocked) after one complete sample. Nothing restarts it,
    and the publisher does not fall back to reading sysfs itself: deviceState keeps 2 Hz, every value is held (the
    temperatures and maxTempC at the last real reading), the fan runs at 100 % once they are stale and thermalStatus is
    OVERHEATED once the hold runs out (limits shortened to 1 s / 3 s; the 60 s test runs the real 2 s / 30 s)."""
    self.mocker.patch.object(hardwared, "SENSOR_STALE_S", 1.0)
    self.mocker.patch.object(hardwared, "SENSOR_HOLD_S", 3.0)
    self.mocker.patch.object(hardwared.messaging, "SubMaster", FakeSubMasterInCar)
    events, _ = self._record_logs()
    durations = self._record_iterations()
    alerts = self._record_temperature_alert()
    sampled = threading.Event()

    def one_sample_then_end(sampler):
      for name, read in sampler._reads:
        sampler._sample(name, read)
      sampler._first.set()
      sampled.set()   # returning ends the thread
    self.mocker.patch.object(hardwared.SensorSampler, "_run", one_sample_then_end)
    self.sysfs = sysfs = FakeCommaSysfs(self.mocker)
    self._start()
    assert sampled.wait(5)
    t_read = max(t for name, p, t in sysfs.reads if name == "hardwared-sensors" and "/thermal_zone" in p)
    first_send = FakePubMaster.sends[0]
    sysfs.set_temps(57.)   # never read: the sampler is gone
    time.sleep(max(0., t_read + 6.0 - time.monotonic()))

    assert not any(t.name == "hardwared-sensors" and t.is_alive() for t in threading.enumerate()), "the sampler is alive"
    self._assert_on_schedule(durations, first_send, time.monotonic())
    publish_reads = sorted({p for name, p, t in sysfs.reads if name == PUBLISH_THREAD and t > first_send})
    assert not publish_reads, f"the deviceState thread read {publish_reads} itself"
    held = self._indexed(t_read + 1.3, t_read + 2.8)
    blind = self._indexed(t_read + 3.3, time.monotonic())
    assert len(held) >= 2 and len(blind) >= 4, (len(held), len(blind))
    for i, s in held:
      assert held_temperatures(s) and s["fan"] == 100 and s["status"] == "ok", s
      assert alerts[i] == (False, "50.0C"), alerts[i]
    for i, s in blind:
      assert held_temperatures(s) and s["fan"] == 100 and s["status"] == "overheated", s
      assert s["power"] == 0. and s["som"] == 0. and not s["usb"], s
      assert alerts[i] == (False, "temperature sensor"), alerts[i]
    stale = [kw for name, kw in events if name == "hardwared sensor stale"]
    assert [kw["hold_expired"] for kw in stale] == [False, True] and stale[0]["reading"] is None, stale

  def test_until_the_first_ina231_sample_power_monitoring_reads_it_itself(self):
    """Review D3: before the sampler has any INA231 value (its first sample stuck), PowerMonitoring.calculate gets
    current_power=None and makes its own read, as it did before the sampler, so the offroad budget integrates the real
    draw (3 W) - not an invented 0 W. From the sampler's first value on it gets the cache and the publish thread reads
    no sysfs file again."""
    self.mocker.patch.object(hardwared.messaging, "SubMaster", FakeSubMasterInCar)   # offroad in a car: it integrates
    passed: dict[int, float | None] = {}
    real_calculate = hardwared.PowerMonitoring.calculate

    def calculate(monitor, voltage, ignition, current_power=None):
      passed[len(FakePubMaster.states)] = current_power
      return real_calculate(monitor, voltage, ignition, current_power=current_power)
    self.mocker.patch.object(hardwared.PowerMonitoring, "calculate", calculate)
    self.sysfs = sysfs = FakeCommaSysfs(self.mocker)
    sysfs.delay_next[THERMAL_ZONE.format(0)] = 6.0   # the first sample is stuck in its first read: no INA231 value
    self._start()
    t_unstuck = sysfs.wait_read(THERMAL_ZONE.format(0), 0.) + 6.0
    time.sleep(max(0., t_unstuck + 3.0 - time.monotonic()))
    t_sampled = min(t for name, p, t in sysfs.reads if p == INA231 and name == "hardwared-sensors")
    assert t_sampled >= t_unstuck - 0.05, (t_sampled, t_unstuck)   # the sampler's first INA231 read: after the stuck one

    before = self._indexed(0., t_sampled - 0.05)
    after = self._indexed(t_sampled + 0.6, time.monotonic())
    assert len(before) >= 4 and len(after) >= 3, (len(before), len(after))
    assert all(passed[i] is None for i, _ in before), [passed[i] for i, _ in before]
    assert all(s["power"] == 0. for _, s in before)   # telemetry: nothing sampled yet = the failed-read default
    own = [t for name, p, t in sysfs.reads if name == PUBLISH_THREAD and p == INA231]
    assert len(own) >= len(before) - 1, own   # PowerMonitoring's own read, every frame but its first (no integration yet)
    rate_w = (before[-1][1]["energy"] - before[0][1]["energy"]) * 3600 / 1e6 / (before[-1][1]["t"] - before[0][1]["t"])
    assert 2.4 < rate_w < 3.6, rate_w   # the real 3 W, never an invented 0 W
    assert all(passed[i] == 3.0 for i, _ in after), [passed[i] for i, _ in after]
    assert not [t for t in own if t > t_sampled + 0.6], "the publish thread kept reading the INA231 after it was sampled"

  def test_blind_from_the_start_the_fan_pid_waits_and_the_alert_names_the_sensor(self):
    """Review D4 / D1, with the ignition on: before any temperature is read the fan controller is NOT updated (it would be
    fed the filter's unread 0.0 C), the fan runs at 100 %, thermalStatus is OVERHEATED and the temperature alert shows
    "temperature sensor", not "0.0C"; nothing is published as a temperature. The first real reading is the controller's
    first input, so the fan resumes exactly as a fresh controller at that reading, and the alert clears."""
    self.mocker.patch.object(hardwared.messaging, "SubMaster", FakeSubMasterIgnition)
    alerts = self._record_temperature_alert()
    pid_inputs: dict[int, tuple[float, bool]] = {}
    real_update = hardwared.FanController.update

    def update(controller, cur_temp, ignition):
      pid_inputs[len(FakePubMaster.states)] = (cur_temp, ignition)
      return real_update(controller, cur_temp, ignition)
    self.mocker.patch.object(hardwared.FanController, "update", update)
    self.sysfs = sysfs = FakeCommaSysfs(self.mocker)
    sysfs.delay_next[THERMAL_ZONE.format(0)] = 4.0   # the first read is stuck past the startup wait
    self._start()
    t_end = sysfs.wait_read(THERMAL_ZONE.format(0), 0.) + 4.0
    time.sleep(max(0., t_end + 1.5 - time.monotonic()))

    states = FakePubMaster.states
    k = next(i for i, s in enumerate(states) if s["cpu"])   # the first frame with a reading
    blind = list(enumerate(states[:k]))
    assert len(blind) >= 3, len(blind)
    for i, s in blind:
      assert s["fan"] == 100 and s["status"] == "overheated", s
      assert s["cpu"] == s["gpu"] == s["pmic"] == [] and s["mem"] == 0. and s["max_temp"] == 0., s   # nothing invented
      assert i not in pid_inputs, f"the fan PID was updated with {pid_inputs[i]} before any temperature was read"
      assert alerts[i] == (True, "temperature sensor"), alerts[i]
    assert pid_inputs[k] == (50., True), pid_inputs[k]   # its first input is the first real reading
    fresh = hardwared.FanController(int(1. / hardwared.DT_HW))
    assert states[k]["fan"] == fresh.update(50., True) < 100, states[k]
    assert states[k]["status"] == "ok" and alerts[k] == (False, "50.0C"), (states[k], alerts[k])
    assert all(cur == 50. for cur, _ in pid_inputs.values()), pid_inputs
    assert all(s["fan"] < 100 and s["status"] == "ok" for s in states[k:]), states[k:]

  def test_the_sampler_cache_is_never_seen_torn(self):
    """Review D12 / its surviving mutant M5: a value and the stamp of the read that produced it are two dict entries,
    stored together under one lock and read together under it. A torn read - a fresh stamp on the previous value, an
    old temperature passing as current, or the reverse - must be impossible. Each timed read here returns the monotonic
    time it finished, so a whole entry has 0 <= stamp - value < a sample while a torn one is a whole sample (1 s) off.
    Every store of those entries is slowed by 30 ms (the instant between the two halves, widened), a reader calls get()
    back to back, and every release of the lock audits the cache: a store or a get() without the lock, or an update split
    over two acquisitions, fails here on every sample instead of once in a million."""
    self.mocker.patch.object(hardwared, "SENSOR_PERIOD_S", 1.0)
    hw = hardwared.HARDWARE
    self.mocker.patch.object(hw, "get_current_power_draw", time.monotonic)
    self.mocker.patch.object(hw, "get_som_power_draw", time.monotonic)
    self.mocker.patch.object(hardwared, "cable_connected", lambda: True)
    sampler = hardwared.SensorSampler(ThermalConfig())
    timed = ("power_draw", "som_power_draw")
    storing = threading.Event()
    torn: list[str] = []
    gets = raced = 0

    def audit():
      for name in timed:
        if (name in sampler._values) != (name in sampler._read_t):
          torn.append(f"release: {name} half stored")
        elif name in sampler._values and not -1e-6 <= sampler._read_t[name] - sampler._values[name] < 0.5:
          torn.append(f"release: {name} stamp - value = {sampler._read_t[name] - sampler._values[name]:.3f} s")
    try:
      with sampler._lock:   # nothing stores while the audited lock and the slowed dicts go in
        lock = sampler._lock
        sampler._values = _SlowStores(sampler._values, timed, 0.03, storing)
        sampler._read_t = _SlowStores(sampler._read_t, timed, 0.03, storing)
        cast(Any, sampler)._lock = _AuditedLock(lock, audit)
      t0 = time.monotonic()
      while time.monotonic() - t0 < 3.5:
        racing = storing.is_set()
        now = time.monotonic()
        for name in timed:
          value, age = sampler.get(name, now)
          if value is None:
            continue
          gets += 1
          raced += racing
          if not -1e-6 <= (now - age) - value < 0.5:
            torn.append(f"get(): {name} stamp - value = {(now - age) - value:.3f} s")
        time.sleep(0.002)
    finally:
      sampler.stop()
    assert not torn, torn[:5]
    assert gets > 500 and raced >= 3, (gets, raced)   # the reader really ran into the stores


class TestParamsWorker(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()

  def test_reads_are_cached_and_refreshed(self):
    self.params.put_bool("DisableUpdates", True, block=True)
    w = ParamsWorker(["DisableUpdates"], refresh_period=0.05)
    try:
      assert w.get_bool("DisableUpdates")
      self.params.put_bool("DisableUpdates", False, block=True)
      t0 = time.monotonic()
      while w.get_bool("DisableUpdates"):
        assert time.monotonic() - t0 < 2
        time.sleep(0.01)
    finally:
      w.stop()

  def test_unregistered_read_raises(self):
    w = ParamsWorker([], start=False)
    try:
      w.get("DisableUpdates")
      raise AssertionError("expected KeyError")
    except KeyError:
      pass

  def test_latest_value_wins_and_read_your_writes(self):
    w = ParamsWorker(["OnroadCycleRequested"], start=False)  # worker not running: writes queue up
    w.put_bool("OnroadCycleRequested", True)
    for v in (1.0, 2.0, 3.0):
      w.put("UptimeOnroad", v)
    assert w.get_bool("OnroadCycleRequested") is True
    assert list(w._pending) == ["OnroadCycleRequested", "UptimeOnroad"] and w._pending["UptimeOnroad"][1] == 3.0
    w._thread.start()
    assert w.flush(5)
    assert self.params.get("UptimeOnroad") == 3.0
    assert self.params.get_bool("OnroadCycleRequested")
    w.stop()

  def test_refresh_does_not_resurrect_overwritten_value(self):
    self.params.put_bool("OnroadCycleRequested", True, block=True)
    w = ParamsWorker(["OnroadCycleRequested"], start=False)
    gate, entered = threading.Event(), threading.Event()
    real_get = w.params.get

    def slow_get(key, *a, **kw):
      value = real_get(key, *a, **kw)   # reads True
      entered.set()
      gate.wait(5)
      return value
    w.params.get = slow_get
    t = threading.Thread(target=w._refresh)
    t.start()
    entered.wait(5)
    w.put_bool("OnroadCycleRequested", False)  # write lands while the refresh holds a stale True
    gate.set()
    t.join(5)
    assert w.get_bool("OnroadCycleRequested") is False

  def test_set_alert_is_idempotent_and_off_thread(self):
    w = ParamsWorker([], start=False)
    w.set_alert("Offroad_TiciSupport", False)
    assert "Offroad_TiciSupport" in w._pending   # first call always clears a stale alert
    w._pending.clear()
    for _ in range(100):
      w.set_alert("Offroad_TiciSupport", False)
    assert not w._pending                          # the old code did 100 unlink+fsync(dir) here
    w.set_alert("Offroad_TemperatureTooHigh", True, "80.0C")
    w._thread.start()
    assert w.flush(5)
    assert self.params.get("Offroad_TemperatureTooHigh")["extra"] == "80.0C"
    w.set_alert("Offroad_TemperatureTooHigh", False)
    assert w.flush(5)
    assert self.params.get("Offroad_TemperatureTooHigh") is None
    w.stop()

  def test_dedupe(self):
    w = ParamsWorker([], start=False)
    w.put_bool("NetworkMetered", False, dedupe=True)
    w._pending.clear()
    w.put_bool("NetworkMetered", False, dedupe=True)
    assert not w._pending
    w.put_bool("NetworkMetered", True, dedupe=True)
    assert "NetworkMetered" in w._pending

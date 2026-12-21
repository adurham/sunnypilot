#!/usr/bin/env python3
import fcntl
import math
import os
import queue
import re
import signal
import struct
import subprocess
import sys
import threading
import time
from collections import OrderedDict, namedtuple
from collections.abc import Callable
from typing import Any

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.utils import strip_deprecated_keys
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_HW
from openpilot.common.hardware import HARDWARE, COMMA_HARDWARE
from openpilot.common.basedir import BASEDIR
from openpilot.common.git import get_short_branch
from openpilot.common.hardware.usb import CHESTNUT_FW_VERSION, CHESTNUT_USB_PRODUCT, cable_connected, get_usb_state, get_usb_topology, \
                                          is_chestnut_usb_id, set_usb_state
from openpilot.common.linux import LinuxSystemStats
from openpilot.system.loggerd.config import get_available_percent
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.system.statsd import statlog
from openpilot.system.hardware.power_monitoring import PowerMonitoring
from openpilot.system.hardware.params_worker import ParamsWorker
from openpilot.system.hardware.fan_controller import FanController
from openpilot.system.hardware.chestnut.monitoring import chestnut_state_thread
from openpilot.system.hardware.chestnut.status import ChestnutStatus, chestnut_big_model_on_disk
from openpilot.common.version import terms_version, training_version, get_build_metadata, terms_version_sp

ThermalStatus = log.DeviceState.ThermalStatus
NetworkType = log.DeviceState.NetworkType
NetworkStrength = log.DeviceState.NetworkStrength
CURRENT_TAU = 15.   # 15s time constant
TEMP_TAU = 5.   # 5s time constant
DISCONNECT_TIMEOUT = 5.  # wait 5 seconds before going offroad after disconnect so you get an alert
PANDA_STATES_TIMEOUT = round(1000 / SERVICE_LIST['pandaStates'].frequency * 1.5)  # 1.5x the expected pandaState frequency
ONROAD_CYCLE_TIME = 1  # seconds to wait offroad after requesting an onroad cycle
SLOW_ITERATION_S = 0.3  # a deviceState iteration slower than this is cloudlogged with its slowest step
# StallWatch (diagnostic only): an operation still running after this long gets its thread's kernel state sampled
STALL_WATCH_AFTER_S = 0.4
STALL_WATCH_PERIOD_S = 0.1
STALL_WATCH_MAX_SAMPLES = 120
STALL_WATCH_ROOT_PERIOD_S = 10.   # the root-only stack / thread grab (two sudo processes): at most this often per watch
STALL_WATCH_ROOT_TIMEOUT_S = 1.   # one root command may take this long; then its whole process group is killed
# syscall numbers whose first argument is an fd: read, readv, pread64, ioctl (aarch64 = the comma; x86_64 = a PC)
FD_SYSCALLS = {"aarch64": ("63", "65", "67", "29"), "x86_64": ("0", "19", "17", "16")}.get(os.uname().machine, ())
# the longest a shutdown waits on a Jetlink accelerator that is on its own supply: jetlink's SHUTDOWN_TIMEOUT (25 s) and 5 s,
# written out so it holds without jetlink, so a jetlink regression can never keep a comma on
JETLINK_SHUTDOWN_CAP_S = 30.
JETLINK_REASON_PERIOD_S = 5.
# SensorSampler (2026-12-12): the loop's blocking sysfs reads run on their own thread, the loop publishes their cache
SENSOR_PERIOD_S = DT_HW     # one sample per deviceState frame (2 Hz)
SENSOR_SLOW_READ_S = 0.5    # a read slower than this is cloudlogged ("hardwared sensor read slow") ...
SENSOR_LOG_PERIOD_S = 10.   # ... at most once per read per this many seconds, failed reads alike (the next line counts the rest)
SENSOR_STALE_S = 2.0        # older than this a value is stale: cloudlogged, and stale temperatures run the fan at 100 %
SENSOR_HOLD_S = 30.         # how long a stale value is held before its conservative fallback (see hardware_thread)
SENSOR_STALE_REMIND_S = 60.  # while anything stays stale, the stale line repeats this often

# Every param the publish loop (and PowerMonitoring) reads. They are read by ParamsWorker off-thread; the loop only sees
# the cached values. A key missing here raises KeyError on first use, so a new read can't silently go back to /data.
HARDWARED_PARAM_READS = (
  "OnroadCycleRequested", "ChestnutLoading", "ChestnutActive",
  "Offroad_ConnectivityNeeded", "DisableUpdates", "SnoozeUpdate", "Offroad_ExcessiveActuation", "DoUninstall",
  "HasAcceptedTerms", "HasAcceptedTermsSP", "CompletedTrainingVersion", "IsDriverViewEnabled", "OffroadMode",
  "LastAthenaPingTime",
  # PowerMonitoring (__init__, should_shutdown)
  "CarBatteryCapacity", "MaxTimeOffroad", "DisablePowerDown", "ForcePowerDown",
)


class StepTimer:
  """Per-iteration timing of the deviceState loop: if one iteration takes longer than SLOW_ITERATION_S, the cloudlog
  event names the slowest step, so a future stall identifies its own call instead of needing log forensics."""

  def __init__(self, threshold: float = SLOW_ITERATION_S):
    self.threshold = threshold
    self.start_t = self.last_t = time.monotonic()
    self.steps: list[tuple[str, float]] = []
    self.last_name = "start"     # the step in progress is the one after this mark (read by StallWatch)
    self.running = False
    self.watch: StallWatch | None = None

  def start(self) -> None:
    self.start_t = self.last_t = time.monotonic()
    self.steps = []
    self.last_name = "start"
    if self.watch is not None:
      self.watch.reset()
    self.running = True

  def mark(self, name: str) -> None:
    now = time.monotonic()
    self.steps.append((name, now - self.last_t))
    self.last_t = now
    self.last_name = name

  def finish(self, count: int) -> float:
    total = time.monotonic() - self.start_t
    self.running = False
    if total > self.threshold and self.steps:
      slowest, slowest_dt = max(self.steps, key=lambda s: s[1])
      extra = self.watch.report() if self.watch is not None else {}
      cloudlog.event("hardwared slow iteration", count=count, duration=round(total, 3), slowest_step=slowest,
                     slowest_duration=round(slowest_dt, 3), steps={n: round(dt, 3) for n, dt in self.steps if dt > 0.01},
                     **extra, error=True)
    return total

  def in_progress(self) -> tuple[str, float] | None:
    """For StallWatch: the step in progress (named by the mark before it) and when it began."""
    return (f"after {self.last_name}", self.last_t) if self.running else None


def run_bounded(argv: list[str], timeout: float) -> str | None:
  """argv's stdout, or None. Never raises, and never waits much past 2 x `timeout` (review D9): the command runs in its
  own session, and once `timeout` has passed its whole process group - sudo and what sudo started, e.g. a `ps` stuck
  reading /proc - is SIGKILLed, the pipe is closed unread and even the reap is bounded, so neither a grandchild that
  still holds the pipe nor a kill the kernel refuses can hold the caller. (subprocess.run's timeout kills only the
  direct child, and its TimeoutExpired does not carry the pid a group kill needs.)"""
  try:
    proc = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, start_new_session=True)
  except Exception:
    return None
  try:
    return proc.communicate(timeout=timeout)[0]
  except Exception:   # TimeoutExpired (or anything else): the group goes, nothing more is read, the reap is bounded
    try:
      os.killpg(proc.pid, signal.SIGKILL)   # proc.pid leads the new session's group and is not reaped yet
    except Exception:
      pass
    try:
      if proc.stdout is not None:
        proc.stdout.close()
      proc.wait(timeout)
    except Exception:
      pass
    return None


class StallWatch:
  """DIAGNOSTIC ONLY, no behaviour change (2026-12-12; FINDINGS hardwared-stall section 6, PROPOSED-stallwatch.diff
  adapted to SensorSampler).

  While an operation of the watched thread overruns STALL_WATCH_AFTER_S - a SensorSampler read, or a deviceState step -
  sample that thread's kernel state from /proc/self/task/<tid> every STALL_WATCH_PERIOD_S: scheduler state (R = runnable
  but not running -> CPU starvation; S/D = blocked in the kernel), the CPU it is on, wchan (the kernel function it sleeps
  in), the syscall line and the file its fd argument points at (e.g. /sys/class/power_supply/bms/current_now), and
  schedstat run_delay. Once per overrun longer than 1 s (and at most every STALL_WATCH_ROOT_PERIOD_S) it also grabs the
  root-only kernel stack (sudo -n, so it can never wait on a prompt; run_bounded, so a hung command can never hold this
  watch) and the box's R/D threads with their CPU and RT priority. It all rides on the line the slow operation
  logs anyway ('hardwared sensor read slow' / 'hardwared slow iteration'). If this thread itself could not run during the
  overrun (watch_max_cadence_gap ~ the overrun), the whole interpreter was stopped, i.e. another thread held the GIL - the
  one mechanism /proc cannot show directly. Inert while nothing overruns; reset() and report() never raise.
  """

  def __init__(self, probe: Callable[[], tuple[str, float] | None], tid: int, name: str,
               after: float = STALL_WATCH_AFTER_S, period: float = STALL_WATCH_PERIOD_S):
    self.probe, self.tid, self.after, self.period = probe, tid, after, period
    self.base = f"/proc/self/task/{tid}"
    self._lock = threading.Lock()
    self._samples: list[dict] = []
    self._cadence_gap = 0.0
    self._stack: str | None = None
    self._threads: str | None = None
    self._root_t = -math.inf   # last root grab: a sensor that stays slow must not turn into a stream of sudo processes
    self._end = threading.Event()
    self._thread = threading.Thread(target=self._run, name=name, daemon=True)
    self._thread.start()

  def stop(self) -> None:
    self._end.set()

  def reset(self) -> None:
    try:
      with self._lock:
        self._samples, self._cadence_gap, self._stack, self._threads = [], 0.0, None, None
    except Exception:
      pass

  def _run(self) -> None:
    last = time.monotonic()
    failed = False
    while not self._end.wait(self.period):
      try:
        now = time.monotonic()
        gap, last = now - last, now
        op = self.probe()
        if op is None or now - op[1] < self.after:
          continue
        at, since = op
        sample = self._sample(now - since, at)
        with self._lock:
          self._cadence_gap = max(self._cadence_gap, gap)
          if len(self._samples) < STALL_WATCH_MAX_SAMPLES:
            self._samples.append(sample)
          want_stack = self._stack is None and now - since > 1.0 and now - self._root_t >= STALL_WATCH_ROOT_PERIOD_S
        if want_stack:
          self._root_t = now
          stack, threads = self._run_root(["cat", f"/proc/{os.getpid()}/task/{self.tid}/stack"]), \
                           self._run_root(["ps", "-eLo", "tid,psr,stat,rtprio,ni,wchan:28,comm"], keep=r"^\s*\d+\s+\d+\s+[RD]")
          with self._lock:
            self._stack, self._threads = stack or "", threads
      except Exception:
        if not failed:   # a diagnostic must never become the problem: say so once, keep watching
          failed = True
          cloudlog.exception("hardwared stall watch failed")

  def _sample(self, in_op: float, at: str) -> dict:
    out: dict = {"t": round(in_op, 2), "at": at}
    try:
      with open(self.base + "/stat") as f:
        rest = f.read().rsplit(")", 1)[1].split()
      out["state"], out["cpu"] = rest[0], int(rest[36])   # /proc/<tid>/stat fields 3 and 39
    except (OSError, ValueError, IndexError):
      pass
    for name in ("wchan", "syscall"):
      try:
        with open(f"{self.base}/{name}") as f:
          out[name] = f.read().strip()[:96]
      except OSError:
        pass
    try:
      with open(self.base + "/schedstat") as f:
        out["run_delay_ms"] = round(int(f.read().split()[1]) / 1e6, 1)
    except (OSError, ValueError, IndexError):
      pass
    parts = out.get("syscall", "").split()
    if len(parts) > 1 and parts[0] in FD_SYSCALLS:   # only syscalls whose first argument is an fd
      try:
        out["fd"] = os.readlink(f"/proc/self/fd/{int(parts[1], 16)}")
      except (OSError, ValueError):
        pass
    return out

  @staticmethod
  def _run_root(cmd: list[str], keep: str | None = None) -> str | None:
    text = run_bounded(["sudo", "-n", *cmd], STALL_WATCH_ROOT_TIMEOUT_S)
    if text is None:
      return None
    if keep is not None:
      text = "\n".join(line for line in text.splitlines() if re.match(keep, line))
    return text[-2000:]

  def report(self) -> dict:
    """The samples of the overrun in progress, for the slow line (consecutive equal samples collapse into one run)."""
    try:
      return self._report()
    except Exception as e:
      return {"watch_error": repr(e)[:200]}

  def _report(self) -> dict:
    with self._lock:
      samples, gap, stack, threads = list(self._samples), self._cadence_gap, self._stack, self._threads
    if not samples:
      return {"watch_samples": 0, "watch_max_cadence_gap": round(gap, 2)}
    runs: list[dict] = []   # consecutive samples with the same (at, state, cpu, wchan, syscall nr, fd) collapse into one
    for s in samples:
      key = (s.get("at"), s.get("state"), s.get("cpu"), s.get("wchan"), (s.get("syscall") or "").split(" ")[0], s.get("fd"))
      if runs and runs[-1]["key"] == key:
        runs[-1]["n"] += 1
        runs[-1]["t_last"] = s["t"]
        runs[-1]["run_delay_ms_last"] = s.get("run_delay_ms")
      else:
        runs.append({"key": key, "n": 1, "t_first": s["t"], "t_last": s["t"], "run_delay_ms_first": s.get("run_delay_ms"),
                     "run_delay_ms_last": s.get("run_delay_ms"), "syscall": s.get("syscall")})
    for r in runs:
      at, state, cpu, wchan, _, fd = r.pop("key")
      r.update(at=at, state=state, cpu=cpu, wchan=wchan, fd=fd)
    return {"watch_samples": len(samples), "watch_max_cadence_gap": round(gap, 2), "kernel_wait": runs[:12],
            "kernel_stack": stack, "rd_threads": threads}


class Chestnut:
  # flash before going onroad, modeld ignores chestnut until the product string matches
  MAX_ATTEMPTS = 3
  RETRY_INTERVAL = 20.
  STARTUP_TIMEOUT = 30.

  def __init__(self):
    self.thread: threading.Thread | None = None
    self.attempts = 0
    self.last_attempt = 0.
    self.flashed = False
    self.mismatch = False

  @property
  def flashing(self) -> bool:
    return self.thread is not None and self.thread.is_alive() and time.monotonic() - self.last_attempt < self.STARTUP_TIMEOUT

  @property
  def failed(self) -> bool:
    return self.mismatch and self.attempts >= self.MAX_ATTEMPTS and self.thread is not None and not self.thread.is_alive() and not self.flashed

  def flash(self) -> None:
    ret = subprocess.run(["sudo", sys.executable, os.path.join(BASEDIR, "openpilot/system/hardware/chestnut/flash.py"), CHESTNUT_FW_VERSION],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False)
    cloudlog.event("chestnut flash done", returncode=ret.returncode, output=ret.stdout[-1000:], error=ret.returncode != 0)
    self.flashed = ret.returncode == 0

  def update(self, offroad: bool, usb_state: list[dict]) -> None:
    self.mismatch = any(is_chestnut_usb_id(d["vendorId"], d["productId"], include_bootloader=True) and
                        d["product"] != CHESTNUT_USB_PRODUCT for d in usb_state)
    if not self.mismatch:
      self.flashed = False
      return

    if not offroad or self.flashed or self.attempts >= self.MAX_ATTEMPTS:
      return
    if self.thread is not None and self.thread.is_alive():
      return
    if self.attempts > 0 and time.monotonic() - self.last_attempt < self.RETRY_INTERVAL:
      return

    self.attempts += 1
    self.last_attempt = time.monotonic()
    cloudlog.warning(f"chestnut firmware out of date, flashing (attempt {self.attempts})")
    self.thread = threading.Thread(target=self.flash, daemon=True)
    self.thread.start()


class SlowHardware:
  """2026-11-01 fork: the three calls in the 2 Hz deviceState publish path that can BLOCK for seconds.

  Measured on the 2026-11-01 drive: hardwared stalled 7.70 / 6.20 / 5.30 / 3.81 s while every other service kept its
  rate. Each stall raised commIssueAvgFreq (a soft-disable) and one of them ended in a disengage. The publish path
  itself is cheap - it just assembled the message - so the stall was one of these:
    * get_available_percent(): os.statvfs("/data"). /data was 90 % full with 59 GB of routes and continuous writes;
      statvfs on a loaded, nearly-full filesystem can take seconds.
    * HARDWARE.get_screen_brightness(): sysfs/I2C.
    * HARDWARE.get_gpu_usage_percent(): devfreq sysfs.
  They now run on their own thread and the publisher only ever READS the last value it produced. A blocked read then
  costs freshness of freeSpace/brightness/GPU at worst - never a missed 2 Hz deviceState frame, so selfdrived can
  never see "process communication too slow" from this daemon again.
  """

  def __init__(self, period: float = 2.0):
    self.period = period
    self.free_space_percent = 100.0
    self.screen_brightness_percent = 0
    self.gpu_usage_percent = 0.0
    self._end = threading.Event()
    self._thread = threading.Thread(target=self._run, name="slow-hardware", daemon=True)
    self._thread.start()

  def _run(self) -> None:
    while not self._end.is_set():
      # review N5: a permanently failing read must be visible in the log, not a silent default forever.
      try:
        self.free_space_percent = float(get_available_percent(default=100.0))
      except Exception:
        cloudlog.exception("slow-hardware: free space read failed")
      try:
        self.screen_brightness_percent = int(HARDWARE.get_screen_brightness())
      except Exception:
        cloudlog.exception("slow-hardware: screen brightness read failed")
      try:
        self.gpu_usage_percent = float(HARDWARE.get_gpu_usage_percent())
      except Exception:
        cloudlog.exception("slow-hardware: gpu usage read failed")
      self._end.wait(self.period)

  def stop(self) -> None:
    self._end.set()


class SensorSampler:
  """2026-12-12 fork: the deviceState loop's last blocking reads, on their own thread (the #112/#131 pattern).

  Route 000001d9 (2026-12-11): deviceState went silent four times for 1.6-5.9 s, each time while the 2 Hz publish thread
  sat in a kernel sysfs read it still made itself - three times the PMIC fuel gauge (/sys/class/power_supply/bms/
  voltage_now and current_now, step som_power_draw), once a thermal zone's temp. Two soft-disabled openpilot at 53-54 mph
  (commIssue, deviceState not alive); the 5.84 s one came within 0.8 s of a forced disengage. FORK #131 had left these
  reads on the thread because they are fast on average (<= 1.7 ms); their tail is seconds.

  This thread reads each file once per sample, every SENSOR_PERIOD_S, in this order:
    thermal         every zone of HARDWARE.get_thermal_config() (thermal_zoneN/temp, the PMIC zones included)
    power_draw      the INA231 power monitor (HARDWARE.get_current_power_draw: hwmon1/power1_input)
    som_power_draw  the PMIC fuel gauge (HARDWARE.get_som_power_draw: bms/voltage_now x bms/current_now)
    usb_connected   the USB-C cable (usb.cable_connected: typec_cc_orientation)
  and keeps the last good value of each with the monotonic time its read returned. The publish loop only reads this
  cache (get()), so a blocked read costs freshness, never a deviceState frame. What a stale value does is decided in
  hardware_thread: held for SENSOR_HOLD_S, then a conservative fallback; a failed or slow read never makes a temperature
  read cooler than the last real reading (a zone file that does not exist still reads 0 C in ThermalZone.read and counts
  as a fresh sample: inherited, unchanged here). A read slower than SENSOR_SLOW_READ_S and a read that raises are
  cloudlogged (rate limited); a raising read keeps its last good value, which then ages into stale. Nothing here raises
  into the publish loop.
  """

  def __init__(self, thermal_config, first_wait: float | None = None):
    self._reads: tuple[tuple[str, Callable[[], Any]], ...] = (
      ("thermal", thermal_config.get_msg),
      ("power_draw", lambda: HARDWARE.get_current_power_draw()),
      ("som_power_draw", lambda: HARDWARE.get_som_power_draw()),
      ("usb_connected", lambda: cable_connected()),
    )
    self._lock = threading.Lock()
    self._values: dict[str, Any] = {}
    self._read_t: dict[str, float] = {}
    self._reading: tuple[str, float] | None = None   # (name, start) of the read in progress
    self._log_t: dict[str, float] = {}               # sampler thread only: rate limit of the slow/failed-read lines
    self._log_skipped: dict[str, int] = {}
    self._stale_since: float | None = None           # publisher only: the stale episode in progress
    self._stale_max = 0.
    self._stale_held_out = False
    self._stale_next = 0.
    self._first = threading.Event()
    self._end = threading.Event()
    self.watch: StallWatch | None = None
    self._thread = threading.Thread(target=self._run, name="hardwared-sensors", daemon=True)
    self._thread.start()
    # diagnostic only: a read that overruns gets this thread's kernel wait sampled onto its 'read slow' line
    self.watch = StallWatch(self.in_progress, self._thread.native_id or 0, "hardwared-sensors-watch")
    # like ParamsWorker's synchronous fill, the first iteration normally sees real values; a first sample that is itself
    # stuck delays startup by at most SENSOR_STALE_S, and the loop then starts with nothing cached (the conservative path)
    self._first.wait(SENSOR_STALE_S if first_wait is None else first_wait)

  def stop(self) -> None:
    self._end.set()
    if self.watch is not None:
      self.watch.stop()

  # ---------------- publisher side: never touches sysfs, never raises ----------------

  def get(self, name: str, now: float) -> tuple[Any, float]:
    """The last good value of `name` (None if never read) and its age in seconds (inf if never read)."""
    with self._lock:
      if name not in self._read_t:
        return None, math.inf
      return self._values[name], now - self._read_t[name]

  def reading(self, now: float) -> tuple[str | None, float]:
    """The read in progress and how long it has been running (None, 0 between reads)."""
    with self._lock:
      if self._reading is None:
        return None, 0.
      return self._reading[0], now - self._reading[1]

  def in_progress(self) -> tuple[str, float] | None:
    """For StallWatch: the read in progress and when it began."""
    with self._lock:
      return self._reading

  def log_staleness(self, now: float) -> None:
    """Once per deviceState frame: one line when any value goes stale, one when a hold runs out, a reminder every
    SENSOR_STALE_REMIND_S while it stays stale, and one on recovery."""
    try:
      ages = {name: self.get(name, now)[1] for name, _ in self._reads}
      stale = {n: (round(a, 1) if a != math.inf else None) for n, a in ages.items() if a > SENSOR_STALE_S}
      if not stale:
        if self._stale_since is not None:
          cloudlog.event("hardwared sensor recovered", stale_for=round(now - self._stale_since, 1), max_age=round(self._stale_max, 1))
          self._stale_since = None
        return
      if self._stale_since is None:
        self._stale_since, self._stale_max, self._stale_held_out, self._stale_next = now, 0., False, now
      self._stale_max = max([self._stale_max] + [a for a in ages.values() if a != math.inf])
      held_out = max(ages.values()) > SENSOR_HOLD_S
      if now >= self._stale_next or (held_out and not self._stale_held_out):
        reading, reading_for = self.reading(now)
        cloudlog.event("hardwared sensor stale", stale=stale, hold_expired=held_out, reading=reading,
                       reading_for=round(reading_for, 1), error=True)
        self._stale_next = now + SENSOR_STALE_REMIND_S
        self._stale_held_out = self._stale_held_out or held_out
    except Exception:
      cloudlog.exception("hardwared sensor staleness log failed")

  # ---------------- sampler thread ----------------

  def _run(self) -> None:
    while not self._end.is_set():
      t0 = time.monotonic()
      for name, read in self._reads:
        try:
          self._sample(name, read)
        except Exception:   # only the logging around a read can land here: it must not end the thread
          pass
      self._first.set()
      self._end.wait(max(0., SENSOR_PERIOD_S - (time.monotonic() - t0)))

  def _sample(self, name: str, read: Callable[[], Any]) -> None:
    t0 = time.monotonic()
    if self.watch is not None:
      self.watch.reset()
    with self._lock:
      self._reading = (name, t0)
    try:
      value = read()
    except Exception:
      skipped = self._may_log(f"failed {name}", t0)
      if skipped is not None:
        cloudlog.exception(f"hardwared sensor read failed: {name} (last value kept; {skipped} failures not logged)")
      return
    finally:
      t1 = time.monotonic()
      with self._lock:
        self._reading = None
      if t1 - t0 > SENSOR_SLOW_READ_S:
        skipped = self._may_log(f"slow {name}", t1)
        if skipped is not None:
          extra = self.watch.report() if self.watch is not None else {}
          cloudlog.event("hardwared sensor read slow", read=name, duration=round(t1 - t0, 3), not_logged=skipped, **extra,
                         error=True)
    with self._lock:
      self._values[name], self._read_t[name] = value, t1

  def _may_log(self, key: str, now: float) -> int | None:
    """None while `key` logged within SENSOR_LOG_PERIOD_S (counted), else how many lines were held back since."""
    last = self._log_t.get(key)
    if last is not None and now - last < SENSOR_LOG_PERIOD_S:
      self._log_skipped[key] = self._log_skipped.get(key, 0) + 1
      return None
    self._log_t[key] = now
    return self._log_skipped.pop(key, 0)


ThermalBand = namedtuple("ThermalBand", ['min_temp', 'max_temp'])
HardwareState = namedtuple("HardwareState", ['network_type', 'network_info', 'network_strength', 'network_stats',
                                             'network_metered', 'modem_temps', 'usb_state'])

# List of thermal bands. We will stay within this region as long as we are within the bounds.
# When exiting the bounds, we'll jump to the lower or higher band. Bands are ordered in the dict.
if HARDWARE.get_device_type() == "mici":
  THERMAL_BANDS = OrderedDict({
    ThermalStatus.ok: ThermalBand(None, 100.0),
    ThermalStatus.overheated: ThermalBand(92.0, 107.),
    ThermalStatus.critical: ThermalBand(98.0, None),
  })
else:
  THERMAL_BANDS = OrderedDict({
    ThermalStatus.ok: ThermalBand(None, 96.0),
    ThermalStatus.overheated: ThermalBand(88.0, 107.),
    ThermalStatus.critical: ThermalBand(94.0, None),
  })

# Override to highest thermal band when offroad and above this temp
OFFROAD_DANGER_TEMP = 85 if HARDWARE.get_device_type() == "mici" else 75


def touch_thread(end_event):
  count = 0

  pm = messaging.PubMaster(["touch"])

  event_format = "llHHi"
  event_size = struct.calcsize(event_format)
  event_frame = []

  with open("/dev/input/by-path/platform-894000.i2c-event", "rb") as event_file:
    fcntl.fcntl(event_file, fcntl.F_SETFL, os.O_NONBLOCK)
    while not end_event.is_set():
      if (count % int(1. / DT_HW)) == 0:
        event = event_file.read(event_size)
        if event:
          (sec, usec, etype, code, value) = struct.unpack(event_format, event)
          if etype != 0 or code != 0 or value != 0:
            touch = log.Touch.new_message()
            touch.sec = sec
            touch.usec = usec
            touch.type = etype
            touch.code = code
            touch.value = value
            event_frame.append(touch)
          else: # end of frame, push new log
            msg = messaging.new_message('touch', len(event_frame), valid=True)
            msg.touch = event_frame
            pm.send('touch', msg)
            event_frame = []
          continue

      count += 1
      time.sleep(DT_HW)


def hw_state_thread(end_event, hw_queue):
  """Handles non critical hardware state, and sends over queue"""
  count = 0
  prev_hw_state = None
  prev_usb_topology = set()

  while not end_event.is_set():
    usb_topology = get_usb_topology()
    usb_changed = usb_topology != prev_usb_topology

    # these are expensive calls. update every 10s or when USB devices change
    if (count % int(10. / DT_HW)) == 0 or usb_changed:
      prev_usb_topology = usb_topology
      try:
        network_type = HARDWARE.get_network_type()
        modem_temps = HARDWARE.get_modem_temperatures()
        if len(modem_temps) == 0 and prev_hw_state is not None:
          modem_temps = prev_hw_state.modem_temps

        tx, rx = HARDWARE.get_modem_data_usage()

        hw_state = HardwareState(
          network_type=network_type,
          network_info=HARDWARE.get_network_info(),
          network_strength=HARDWARE.get_network_strength(network_type),
          network_stats={'wwanTx': tx, 'wwanRx': rx},
          network_metered=HARDWARE.get_network_metered(network_type),
          modem_temps=modem_temps,
          usb_state=get_usb_state(),
        )

        try:
          hw_queue.put_nowait(hw_state)
        except queue.Full:
          pass

        prev_hw_state = hw_state
      except Exception:
        cloudlog.exception("Error getting hardware state")

    count += 1
    time.sleep(DT_HW)


def hardware_thread(end_event, hw_queue) -> None:
  system_stats = LinuxSystemStats() if sys.platform == "linux" else None
  pm = messaging.PubMaster(['deviceState'])
  sm = messaging.SubMaster(["peripheralState", "gpsLocationExternal", "selfdriveState", "pandaStates", "chestnutState"], poll="pandaStates")

  count = 0

  onroad_conditions: dict[str, bool] = {
    "ignition": False,
    "not_onroad_cycle": True,
    "device_temp_good": True,
  }
  startup_conditions: dict[str, bool] = {}
  startup_conditions_prev: dict[str, bool] = {}

  off_ts: float | None = None
  started_ts: float | None = None
  started_seen = False
  shutdown_since: float | None = None
  jetlink_reason_next = 0.
  startup_blocked_ts: float | None = None
  thermal_status = ThermalStatus.ok

  last_hw_state = HardwareState(
    network_type=NetworkType.none,
    network_info=None,
    network_metered=False,
    network_strength=NetworkStrength.unknown,
    network_stats={'wwanTx': -1, 'wwanRx': -1},
    modem_temps=[],
    usb_state=get_usb_state(),
  )

  all_temp_filter = FirstOrderFilter(0., TEMP_TAU, DT_HW, initialized=False)
  offroad_temp_filter = FirstOrderFilter(0., TEMP_TAU, DT_HW, initialized=False)
  should_start_prev = False
  in_car = False
  engaged_prev = False
  pwrsave = False
  offroad_cycle_count = 0

  # startup-only reads (before the 2 Hz loop) stay synchronous
  startup_params = Params()
  uptime_offroad: float = startup_params.get("UptimeOffroad", return_default=True)
  uptime_onroad: float = startup_params.get("UptimeOnroad", return_default=True)
  last_uptime_ts: float = time.monotonic()

  # 2026-11-04 fork: from here on the publish loop never touches /data itself - see params_worker.py
  params = ParamsWorker(HARDWARED_PARAM_READS, probes={"big_model_available": chestnut_big_model_on_disk})
  power_monitor = PowerMonitoring(params=params)

  HARDWARE.initialize_hardware()
  thermal_config = HARDWARE.get_thermal_config()
  # 2026-12-12 fork: the loop's sysfs reads (thermal zones, INA231, PMIC fuel gauge, USB-C) run on this thread; the loop
  # publishes their cached values - see SensorSampler
  sensors = SensorSampler(thermal_config)

  fan_controller = FanController(int(1./DT_HW))
  slow_hw = SlowHardware()
  chestnut = Chestnut()
  chestnut_status = ChestnutStatus()
  branch = get_short_branch()
  # build.json / version.h / CHANGELOG.md on /data: read once, it can't change while this process runs
  build_metadata = get_build_metadata()
  is_unsupported_combo = COMMA_HARDWARE and HARDWARE.get_device_type() == "tici" and build_metadata.channel_type != "tici"
  timer = StepTimer()
  # diagnostic only: names the kernel wait of a future stall of this thread (state / CPU / wchan / syscall + file /
  # run_delay / stack); SensorSampler's reads carry their own
  timer.watch = StallWatch(timer.in_progress, threading.get_native_id(), "hardwared-stallwatch")

  while not end_event.is_set():
    sm.update(PANDA_STATES_TIMEOUT)

    pandaStates = sm['pandaStates']
    peripheralState = sm['peripheralState']

    # handle requests to cycle system started state
    if params.get_bool("OnroadCycleRequested"):
      params.put_bool("OnroadCycleRequested", False, block=True)
      offroad_cycle_count = sm.frame
    onroad_conditions["not_onroad_cycle"] = (sm.frame - offroad_cycle_count) >= ONROAD_CYCLE_TIME * SERVICE_LIST['pandaStates'].frequency

    if sm.updated['pandaStates'] and len(pandaStates) > 0:

      # Set ignition based on any panda connected
      onroad_conditions["ignition"] = any(ps.ignitionLine or ps.ignitionCan for ps in pandaStates if ps.pandaType != log.PandaState.PandaType.unknown)

      pandaState = pandaStates[0]

      in_car = pandaState.harnessStatus != log.PandaState.HarnessStatus.notConnected

    elif (time.monotonic() - sm.recv_time['pandaStates']) > DISCONNECT_TIMEOUT:
      if onroad_conditions["ignition"]:
        onroad_conditions["ignition"] = False
        cloudlog.error("panda timed out onroad")

    # Run at 2Hz, plus either edge of ignition
    ign_edge = (started_ts is not None) != all(onroad_conditions.values())
    if (sm.frame % round(SERVICE_LIST['pandaStates'].frequency * DT_HW) != 0) and not ign_edge:
      continue

    timer.start()
    msg = messaging.new_message('deviceState', valid=True)
    # the temperatures SensorSampler read last: held while stale, never replaced by a default (that would read as cool)
    now = time.monotonic()
    temps, temps_age = sensors.get("thermal", now)
    thermal_stale = temps_age > SENSOR_STALE_S   # also true before the first reading (age inf)
    thermal_blind = temps_age > SENSOR_HOLD_S
    if temps is not None:
      msg.deviceState = temps
    msg.deviceState.deviceType = HARDWARE.get_device_type()
    sensors.log_staleness(now)
    timer.mark("thermal")

    try:
      last_hw_state = hw_queue.get_nowait()
    except queue.Empty:
      pass

    memory_usage = system_stats.memory_usage_percent() if system_stats is not None else 0.
    cpu_usage = system_stats.cpu_usage_percent() if system_stats is not None else []
    timer.mark("system_stats")

    msg.deviceState.freeSpacePercent = slow_hw.free_space_percent
    msg.deviceState.memoryUsagePercent = int(round(memory_usage))
    msg.deviceState.gpuUsagePercent = int(round(slow_hw.gpu_usage_percent))
    online_cpu_usage = [int(round(n)) for n in cpu_usage]
    offline_cpu_usage = [0., ] * (len(msg.deviceState.cpuTempC) - len(online_cpu_usage))
    msg.deviceState.cpuUsagePercent = online_cpu_usage + offline_cpu_usage

    msg.deviceState.networkType = last_hw_state.network_type
    msg.deviceState.networkMetered = last_hw_state.network_metered
    msg.deviceState.networkStrength = last_hw_state.network_strength
    msg.deviceState.networkStats = last_hw_state.network_stats
    if last_hw_state.network_info is not None:
      msg.deviceState.networkInfo = last_hw_state.network_info

    msg.deviceState.modemTempC = last_hw_state.modem_temps

    msg.deviceState.screenBrightnessPercent = slow_hw.screen_brightness_percent

    # the cable state is SensorSampler's too: held for SENSOR_HOLD_S, then "not connected", which is what a failed
    # typec read has always published (usb.read_int's 0)
    usb_connected, usb_connected_age = sensors.get("usb_connected", now)
    set_usb_state(msg.deviceState, last_hw_state.usb_state, connected=bool(usb_connected) and usb_connected_age <= SENSOR_HOLD_S)
    chestnut.update(started_ts is None, last_hw_state.usb_state)
    chestnut_state = sm["chestnutState"]
    chestnut_valid = sm.alive["chestnutState"] and sm.valid["chestnutState"]
    chestnut_status.update(started_ts is None or not onroad_conditions["ignition"], branch, last_hw_state.usb_state, chestnut.failed,
                           params.get_bool("ChestnutLoading"), params.get("ChestnutActive"),
                           chestnut_state if chestnut_valid else None, params.set_alert,
                           channel=build_metadata.channel, big_model_available=params.probe("big_model_available"))
    timer.mark("chestnut")
    if temps is not None:
      # this subset is only used for offroad
      temp_sources = [
        msg.deviceState.memoryTempC,
        max(msg.deviceState.cpuTempC, default=0.),
        max(msg.deviceState.gpuTempC, default=0.),
      ]
      offroad_comp_temp = offroad_temp_filter.update(max(temp_sources))

      # this drives the thermal status while onroad
      temp_sources.append(max(msg.deviceState.pmicTempC, default=0.))
      all_comp_temp = all_temp_filter.update(max(temp_sources))
    else:
      # no temperature read yet: nothing to filter (zeros would read as cool); thermal_blind takes the safe path below
      offroad_comp_temp, all_comp_temp = offroad_temp_filter.x, all_temp_filter.x
    msg.deviceState.maxTempC = all_comp_temp

    if temps is None:
      # no temperature read yet: the fan PID is not fed the filter's unread 0.0 C (review D4), it waits for the first
      # real reading, which is then its first input; meanwhile the fan runs at its fail-safe 100 %
      msg.deviceState.fanSpeedPercentDesired = 100
    else:
      msg.deviceState.fanSpeedPercentDesired = fan_controller.update(all_comp_temp, onroad_conditions["ignition"])
      if thermal_stale:
        # the fan is the only thermal actuator: while the temperatures are not current it runs at its fail-safe 100 %
        msg.deviceState.fanSpeedPercentDesired = 100

    is_offroad_for_5_min = (started_ts is None) and ((not started_seen) or (off_ts is None) or (time.monotonic() - off_ts > 60 * 5))
    if is_offroad_for_5_min and offroad_comp_temp > OFFROAD_DANGER_TEMP:
      # if device is offroad and already hot without the extra onroad load,
      # we want to cool down first before increasing load
      thermal_status = ThermalStatus.critical
    else:
      current_band = THERMAL_BANDS[thermal_status]
      band_idx = list(THERMAL_BANDS.keys()).index(thermal_status)
      if current_band.min_temp is not None and all_comp_temp < current_band.min_temp:
        thermal_status = list(THERMAL_BANDS.keys())[band_idx - 1]
      elif current_band.max_temp is not None and all_comp_temp > current_band.max_temp:
        thermal_status = list(THERMAL_BANDS.keys())[band_idx + 1]
    if thermal_blind and thermal_status < ThermalStatus.overheated:
      # no temperature for SENSOR_HOLD_S (or none read yet): assume overheated - no engagement, a soft disable if engaged,
      # fan at 100 %. Not critical: that would end the drive on a missing number rather than a measured one. A fresh
      # reading drops the floor and the bands carry on from overheated (below 88 C, ok again on the next frame).
      # On screen (review D1): selfdrived's overheat alert (events.py overheat_alert) still reads "System Overheated"
      # with the max of the HELD cpu/gpu/memory temperatures, or 0 C when none was ever read, because deviceState has
      # no slot for "temperature sensor blind" and the schema is not changed here. The record of a blind spell is the
      # 'hardwared sensor stale' line with hold_expired: true; the offroad alert names the sensor (extra_text below).
      thermal_status = ThermalStatus.overheated

    # **** starting logic ****

    startup_conditions["up_to_date"] = params.get("Offroad_ConnectivityNeeded") is None or params.get_bool("DisableUpdates") or params.get_bool("SnoozeUpdate")
    startup_conditions["no_excessive_actuation"] = params.get("Offroad_ExcessiveActuation") is None
    startup_conditions["not_uninstalling"] = not params.get_bool("DoUninstall")
    startup_conditions["accepted_terms"] = params.get("HasAcceptedTerms") == terms_version
    startup_conditions["accepted_terms_sp"] = params.get("HasAcceptedTermsSP") == terms_version_sp

    # with 2% left, we killall, otherwise the phone will take a long time to boot
    startup_conditions["free_space"] = msg.deviceState.freeSpacePercent > 2
    startup_conditions["completed_training"] = params.get("CompletedTrainingVersion") == training_version
    startup_conditions["not_driver_view"] = not params.get_bool("IsDriverViewEnabled")

    # must be at an engageable thermal band to go onroad
    startup_conditions["device_temp_engageable"] = thermal_status < ThermalStatus.overheated

    startup_conditions["not_flashing_chestnut"] = not chestnut.flashing
    # no drive may start under the power-off a Jetlink shutdown wait leads to (once should_shutdown has been true the
    # power-off is committed, as it was when DoShutdown went out at once)
    startup_conditions["not_powering_off"] = shutdown_since is None

    # why the Jetlink link a user turned on cannot run (None with the link off): otherwise silently absent
    # (every JETLINK_REASON_PERIOD_S, not every loop: it reads the setting's file, and this loop keeps disk reads off its thread)
    if time.monotonic() >= jetlink_reason_next:
      jetlink_reason_next = time.monotonic() + JETLINK_REASON_PERIOD_S
      jetlink_reason = jetlink_adapter.reason()
      params.set_alert("Offroad_JetlinkUnavailable", jetlink_reason is not None, extra_text=jetlink_reason)

    # ensure device is fully booted
    startup_conditions["device_booted"] = startup_conditions.get("device_booted", False) or HARDWARE.booted()

    # user-forced status
    offroad_mode = params.get_bool("OffroadMode")
    startup_conditions["not_always_offroad"] = not offroad_mode
    onroad_conditions["not_always_offroad"] = not offroad_mode

    # if an unsupported device and branch is detected, going onroad is blocked
    # only allow going onroad when:
    # - TIZI, or
    # - TICI and channel_type is "tici"
    # (is_unsupported_combo is computed once at startup; set_alert is idempotent - this used to unlink+fsync
    #  /data/params/d on EVERY iteration)
    startup_conditions["not_tici"] = not is_unsupported_combo
    onroad_conditions["not_tici"] = not is_unsupported_combo
    params.set_alert("Offroad_TiciSupport", is_unsupported_combo, extra_text=build_metadata.channel)

    # if the temperature enters the danger zone, go offroad to cool down
    onroad_conditions["device_temp_good"] = thermal_status < ThermalStatus.critical
    # blind (no temperature for SENSOR_HOLD_S, or none read yet): the alert names the sensor, not a held or unread number
    extra_text = "temperature sensor" if thermal_blind else f"{offroad_comp_temp:.1f}C"
    show_alert = (not onroad_conditions["device_temp_good"] or not startup_conditions["device_temp_engageable"]) and onroad_conditions["ignition"]
    params.set_alert("Offroad_TemperatureTooHigh", show_alert, extra_text=extra_text)
    timer.mark("startup_logic")

    if show_alert:
      msg.deviceState.fanSpeedPercentDesired = 100

    # Handle offroad/onroad transition
    should_start = all(onroad_conditions.values())
    if started_ts is None:
      should_start = should_start and all(startup_conditions.values())

    if should_start != should_start_prev or (count == 0):
      params.put_bool("IsEngaged", False, block=True)
      engaged_prev = False

    if sm.updated['selfdriveState']:
      engaged = sm['selfdriveState'].enabled
      if engaged != engaged_prev:
        params.put_bool("IsEngaged", engaged, block=True)
        engaged_prev = engaged

      try:
        with open('/dev/kmsg', 'w') as kmsg:
          kmsg.write(f"<3>[hardware] engaged: {engaged}\n")
      except Exception:
        pass
    timer.mark("engaged")

    should_pwrsave = not onroad_conditions["ignition"] and msg.deviceState.screenBrightnessPercent < 1e-3
    if should_pwrsave != pwrsave or (count == 0):
      HARDWARE.set_power_save(should_pwrsave)
    pwrsave = should_pwrsave
    timer.mark("power_save")

    if should_start:
      off_ts = None
      if started_ts is None:
        started_ts = time.monotonic()
        started_seen = True
        if startup_blocked_ts is not None:
          cloudlog.event("Startup after block", block_duration=(time.monotonic() - startup_blocked_ts),
                         startup_conditions=startup_conditions, onroad_conditions=onroad_conditions,
                         startup_conditions_prev=startup_conditions_prev, error=True)
      startup_blocked_ts = None
    else:
      if onroad_conditions["ignition"] and (startup_conditions != startup_conditions_prev):
        cloudlog.event("Startup blocked", startup_conditions=startup_conditions, onroad_conditions=onroad_conditions, error=True)
        startup_conditions_prev = startup_conditions.copy()
        startup_blocked_ts = time.monotonic()

      started_ts = None
      if off_ts is None:
        off_ts = time.monotonic()

    # Offroad power monitoring
    voltage = None if peripheralState.pandaType == log.PandaState.PandaType.unknown else peripheralState.voltage

    # GitHub runner auto off: 9V is used as the threshold because most desktop runners
    # will rarely exceed 5V so 9V is set as our buffer between desk use and car use.
    params.put_bool("GithubRunnerSufficientVoltage", bool((voltage or 0) and voltage > 9000), dedupe=True)

    # the INA231 reading SensorSampler took last. The offroad energy budget integrates it even past the hold: 0 W there
    # would stop the virtual battery draining while the device still draws (the last real draw is the car-battery-safe
    # number). Before the sampler's first INA231 value (None: a first sample still stuck, or a sampler dead at start)
    # PowerMonitoring makes its own read, as it always did, instead of integrating an invented 0 W (review D3); it reads
    # only offroad (with ignition it integrates the charging rate). powerDrawW / somPowerDrawW are telemetry only: held
    # for SENSOR_HOLD_S, then 0 W, which is what a failed read has always published (HardwareBase.read_param_file).
    power_draw, power_draw_age = sensors.get("power_draw", now)
    power_monitor.calculate(voltage, onroad_conditions["ignition"], current_power=power_draw)
    timer.mark("power_monitor")
    msg.deviceState.offroadPowerUsageUwh = power_monitor.get_power_used()
    msg.deviceState.carBatteryCapacityUwh = max(0, power_monitor.get_car_battery_capacity())
    current_power_draw = power_draw if power_draw_age <= SENSOR_HOLD_S else 0
    statlog.sample("power_draw", current_power_draw)
    msg.deviceState.powerDrawW = current_power_draw
    timer.mark("power_draw")

    som_power_draw, som_power_draw_age = sensors.get("som_power_draw", now)
    som_power_draw = som_power_draw if som_power_draw_age <= SENSOR_HOLD_S else 0
    statlog.sample("som_power_draw", som_power_draw)
    msg.deviceState.somPowerDrawW = som_power_draw
    timer.mark("som_power_draw")

    # Check if we need to shut down
    # A Jetlink accelerator on its own supply outlives the comma, so a shutdown asks it to power off first and
    # DoShutdown waits until it says it may, or JETLINK_SHUTDOWN_CAP_S has passed. Link off: shutdown_step() answers
    # `should_shutdown` unchanged, so this is the original two lines.
    should_shutdown = power_monitor.should_shutdown(onroad_conditions["ignition"], in_car, off_ts, started_seen)
    if should_shutdown and shutdown_since is None:
      shutdown_since = time.monotonic()
    capped = shutdown_since is not None and time.monotonic() - shutdown_since > JETLINK_SHUTDOWN_CAP_S
    if jetlink_adapter.shutdown_step(should_shutdown, f"offroad since {off_ts}") or capped:
      cloudlog.warning(f"shutting device down, offroad since {off_ts}")
      params.put_bool("DoShutdown", True, block=True)

    msg.deviceState.started = started_ts is not None and not offroad_mode
    msg.deviceState.startedMonoTime = int(1e9*(started_ts or 0))

    last_ping = params.get("LastAthenaPingTime")
    if last_ping is not None:
      msg.deviceState.lastAthenaPingTime = last_ping

    msg.deviceState.thermalStatus = thermal_status
    timer.mark("assemble")
    pm.send("deviceState", msg)
    timer.mark("send")

    statlog.gauge("free_space_percent", msg.deviceState.freeSpacePercent)
    statlog.gauge("gpu_usage_percent", msg.deviceState.gpuUsagePercent)
    statlog.gauge("memory_usage_percent", msg.deviceState.memoryUsagePercent)
    for i, usage in enumerate(msg.deviceState.cpuUsagePercent):
      statlog.gauge(f"cpu{i}_usage_percent", usage)
    for i, temp in enumerate(msg.deviceState.cpuTempC):
      statlog.gauge(f"cpu{i}_temperature", temp)
    for i, temp in enumerate(msg.deviceState.gpuTempC):
      statlog.gauge(f"gpu{i}_temperature", temp)
    statlog.gauge("memory_temperature", msg.deviceState.memoryTempC)
    for i, temp in enumerate(msg.deviceState.pmicTempC):
      statlog.gauge(f"pmic{i}_temperature", temp)
    for i, temp in enumerate(last_hw_state.modem_temps):
      statlog.gauge(f"modem_temperature{i}", temp)
    statlog.gauge("fan_speed_percent_desired", msg.deviceState.fanSpeedPercentDesired)
    statlog.gauge("screen_brightness_percent", msg.deviceState.screenBrightnessPercent)
    timer.mark("statlog")

    # report to server once every 10 minutes, or every 1s when thermally blocked
    rising_edge_started = should_start and not should_start_prev
    status_packet_interval = 1. if show_alert else 600.
    if rising_edge_started or (count % int(status_packet_interval / DT_HW)) == 0:
      dat = {
        'count': count,
        'pandaStates': [strip_deprecated_keys(p.to_dict()) for p in pandaStates],
        'peripheralState': strip_deprecated_keys(peripheralState.to_dict()),
        'location': (strip_deprecated_keys(sm["gpsLocationExternal"].to_dict()) if sm.alive["gpsLocationExternal"] else None),
        'deviceState': strip_deprecated_keys(msg.to_dict())
      }
      cloudlog.event("STATUS_PACKET", **dat)

      # save last one before going onroad
      if rising_edge_started:
        try:
          params.put("LastOffroadStatusPacket", dat, block=True)
        except Exception:
          cloudlog.exception("failed to save offroad status")
    timer.mark("status_packet")

    params.put_bool("NetworkMetered", msg.deviceState.networkMetered, dedupe=True)

    now_ts = time.monotonic()
    if off_ts:
      uptime_offroad += now_ts - max(last_uptime_ts, off_ts)
    elif started_ts:
      uptime_onroad += now_ts - max(last_uptime_ts, started_ts)
    last_uptime_ts = now_ts

    if (count % int(60. / DT_HW)) == 0:
      params.put("UptimeOffroad", uptime_offroad, block=True)
      params.put("UptimeOnroad", uptime_onroad, block=True)
    timer.mark("uptime")

    timer.finish(count)
    count += 1
    should_start_prev = should_start

  # end_event set: persist whatever the loop queued last (Uptime*, IsEngaged...) before the thread exits
  params.stop()
  sensors.stop()
  timer.watch.stop()


def main():
  hw_queue = queue.Queue(maxsize=1)
  end_event = threading.Event()

  threads = [
    threading.Thread(target=hw_state_thread, args=(end_event, hw_queue)),
    threading.Thread(target=hardware_thread, args=(end_event, hw_queue)),
  ]

  if COMMA_HARDWARE:
    threads.append(threading.Thread(target=touch_thread, args=(end_event,)))
    threads.append(threading.Thread(target=chestnut_state_thread, args=(end_event,)))

  for t in threads:
    t.start()

  try:
    while True:
      time.sleep(1)
      if not all(t.is_alive() for t in threads):
        break
  finally:
    end_event.set()

  for t in threads:
    t.join()


if __name__ == "__main__":
  main()

"""StallWatch (diagnostic only): a SensorSampler read or a deviceState step that overruns gets its thread's kernel wait
sampled onto the line it already logs - and the watch can never become the problem (2026-12-12, FINDINGS hardwared-stall
section 6). The stuck read here is a real read(2) on a FIFO, so /proc shows the same kind of wait a stuck sysfs read does."""
import os
import queue
import signal
import tempfile
import threading
import time
from unittest import mock

from openpilot.common.hardware.base import ThermalConfig
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.hardware import hardwared
from openpilot.system.hardware.tests.test_hardwared_stall import FakePubMaster, FakeSubMaster, NoChestnutStatus

STACK = "[<0>] pipe_read+0x1d4/0x430\n[<0>] vfs_read+0x2c8/0x330\n"
PS = "\n".join(["  TID PSR STAT RTPRIO  NI WCHAN                        COMMAND",
                " 4242   4 R         -   0 -                            kworker/4:1",
                " 4243   2 S         -   0 do_epoll_wait                python3", ""])
# fake `sudo`s for the real run_bounded (TestRootGrabIsBounded), first on PATH
FAKE_SUDO_HANGS = "\n".join([
  "#!/bin/sh",
  "# a sudo whose command hangs holding the pipe, as a `ps` stuck reading /proc would: it starts it and waits for it",
  "sleep 8 &",
  'echo "$$ $!" > "$FAKE_SUDO_PIDS"',
  "wait", ""])
FAKE_SUDO_RUNS = "\n".join([
  "#!/bin/sh",
  "# a sudo that runs its command (after -n), first saying which process group and session it runs in",
  '[ "$1" = -n ] || exit 9',
  "shift",
  "read -r pid comm state ppid pgrp sid rest < /proc/$$/stat",
  'echo "# pid=$pid pgrp=$pgrp sid=$sid"',
  'exec "$@"', ""])


def _gone(pid: int) -> bool:
  """The process has exited: gone, or a zombie its new parent has not reaped yet."""
  try:
    with open(f"/proc/{pid}/stat") as f:
      return f.read().rsplit(")", 1)[1].split()[0] == "Z"
  except FileNotFoundError:
    return True


class TestStallWatch(OpenpilotTestCase):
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
    self.sampler = None
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.tmp = tmp.name
    self.events: list[tuple[str, dict]] = []
    self.exceptions: list[str] = []
    real_event, real_exception = hardwared.cloudlog.event, hardwared.cloudlog.exception
    mocker.patch.object(hardwared.cloudlog, "event", lambda name, **kw: (self.events.append((name, kw)), real_event(name, **kw)))
    mocker.patch.object(hardwared.cloudlog, "exception",
                        lambda msg, *a, **kw: (self.exceptions.append(msg), real_exception(msg, *a, **kw)))
    self.root_calls: list[list[str]] = []

    def fake_root(argv, timeout):   # sudo is the car's; here: record the call and answer like the car would
      self.root_calls.append(list(argv))
      return STACK if "stack" in argv[-1] else PS
    mocker.patch.object(hardwared, "run_bounded", fake_root)   # the real one is TestRootGrabIsBounded's

  def teardown_method(self):
    self.end_event.set()
    if self.sampler is not None:
      self.sampler.stop()
    if self.thread is not None:
      self.thread.join(15)

  def _event(self, name, match=lambda kw: True, timeout=10.):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
      hit = next((kw for n, kw in self.events if n == name and match(kw)), None)
      if hit is not None:
        return hit
      time.sleep(0.05)
    raise AssertionError(f"no '{name}' line within {timeout} s; got {[n for n, _ in self.events]}")

  def _fifo_read(self, name):
    """A sensor read that blocks in read(2) on a FIFO until the test writes the value (open O_RDWR never blocks)."""
    path = os.path.join(self.tmp, name)
    os.mkfifo(path)
    stuck = threading.Event()

    def read():
      if not stuck.is_set():
        return 4.0
      stuck.clear()
      fd = os.open(path, os.O_RDWR)
      try:
        return int(os.read(fd, 16)) / 1e6
      finally:
        os.close(fd)
    return path, stuck, read

  @staticmethod
  def _hold_then_release(sampler, path, read_name, hold=1.5):
    """Wait until the sampler has been inside `read_name` for `hold` s, then write the value that releases it."""
    t0 = time.monotonic()
    while True:
      name, running_for = sampler.reading(time.monotonic())
      if name == read_name and running_for >= hold:
        break
      assert time.monotonic() - t0 < 5, f"the sampler never got stuck in {read_name}"
      time.sleep(0.02)
    fd = os.open(path, os.O_WRONLY | os.O_NONBLOCK)
    os.write(fd, b"5000000")
    os.close(fd)

  def test_a_stuck_sensor_read_names_its_kernel_wait(self):
    som_path, som_stuck, som_read = self._fifo_read("bms_current_now")
    ina_path, ina_stuck, ina_read = self._fifo_read("power1_input")
    self.mocker.patch.object(hardwared.HARDWARE, "get_som_power_draw", som_read)
    self.mocker.patch.object(hardwared.HARDWARE, "get_current_power_draw", ina_read)
    self.mocker.patch.object(hardwared, "cable_connected", lambda: True)
    self.sampler = sampler = hardwared.SensorSampler(ThermalConfig())

    som_stuck.set()
    self._hold_then_release(sampler, som_path, "som_power_draw")
    first = self._event("hardwared sensor read slow", lambda kw: kw["read"] == "som_power_draw")
    assert first["duration"] >= 1.5 and first["watch_samples"] >= 5, first
    assert first["watch_max_cadence_gap"] < 0.5, first   # the watch ran while the read was stuck: not a GIL stop
    waits = first["kernel_wait"]
    assert all(r["at"] == "som_power_draw" for r in waits), waits
    assert any(r["state"] in ("S", "D") and (r["fd"] or "").endswith("/bms_current_now")
               and (r["syscall"] or "").split()[0] in hardwared.FD_SYSCALLS for r in waits), waits
    # once per overrun > 1 s: the kernel stack and the box's runnable/blocked threads, through sudo -n
    pid, tid = os.getpid(), sampler._thread.native_id
    assert self.root_calls == [["sudo", "-n", "cat", f"/proc/{pid}/task/{tid}/stack"],
                               ["sudo", "-n", "ps", "-eLo", "tid,psr,stat,rtprio,ni,wchan:28,comm"]], self.root_calls
    assert first["kernel_stack"] == STACK and first["rd_threads"] == PS.splitlines()[1], first

    # the next stuck read reports only its own wait (the watch starts over at every read)
    ina_stuck.set()
    self._hold_then_release(sampler, ina_path, "power_draw")
    second = self._event("hardwared sensor read slow", lambda kw: kw["read"] == "power_draw")
    assert second["watch_samples"] >= 5 and all(r["at"] == "power_draw" for r in second["kernel_wait"]), second
    assert any((r["fd"] or "").endswith("/power1_input") for r in second["kernel_wait"]), second
    # the root grab is spaced (STALL_WATCH_ROOT_PERIOD_S): a sensor that stays slow is no stream of sudo processes
    assert len(self.root_calls) == 2 and second["kernel_stack"] is None, (self.root_calls, second)

  def test_the_watch_is_inert_while_nothing_overruns(self):
    sampled = []
    real_sample = hardwared.StallWatch._sample
    self.mocker.patch.object(hardwared.StallWatch, "_sample", lambda watch, *a: (sampled.append(a), real_sample(watch, *a))[1])

    def slowish():   # a read in progress most of the time, but never past STALL_WATCH_AFTER_S
      time.sleep(0.3)
      return 4.0
    self.mocker.patch.object(hardwared.HARDWARE, "get_som_power_draw", slowish)
    self.sampler = sampler = hardwared.SensorSampler(ThermalConfig())
    time.sleep(2.5)
    assert sampler.watch is not None and sampler.watch._thread.is_alive()
    assert not sampled and not self.root_calls
    assert not [n for n, _ in self.events if n == "hardwared sensor read slow"]

  def _start(self):
    self.thread = threading.Thread(target=hardwared.hardware_thread, args=(self.end_event, queue.Queue(maxsize=1)),
                                   name="deviceState-publish", daemon=True)
    self.thread.start()
    t0 = time.monotonic()
    while len(FakePubMaster.sends) < 3:
      assert time.monotonic() - t0 < 20, "hardware_thread never published"
      time.sleep(0.05)

  def _slow_once(self, target, name, seconds):
    slow = threading.Event()
    real = getattr(target, name)

    def fn(*a, **kw):
      if slow.is_set():
        slow.clear()
        time.sleep(seconds)
      return real(*a, **kw)
    self.mocker.patch.object(target, name, fn)
    return slow

  def test_a_slow_iteration_carries_the_publish_thread_watch(self):
    slow = self._slow_once(hardwared.HARDWARE, "get_device_type", 1.2)
    self._start()
    slow.set()
    kw = self._event("hardwared slow iteration")
    assert kw["slowest_step"] == "thermal" and kw["watch_samples"] >= 5 and kw["watch_max_cadence_gap"] < 0.5, kw
    assert any(r["at"] == "after start" and r["state"] in ("S", "D") for r in kw["kernel_wait"]), kw["kernel_wait"]
    # a later slow iteration reports only its own samples (the watch starts over at every iteration)
    slow_again = self._slow_once(hardwared.HARDWARE, "get_device_type", 0.6)
    slow_again.set()
    second = self._event("hardwared slow iteration", lambda k: k is not kw)
    assert 1 <= second["watch_samples"] <= 3 and max(r["t_last"] for r in second["kernel_wait"]) < 0.7, second

  def test_a_broken_watch_never_reaches_the_publish_loop(self):
    def broken(*a, **kw):
      raise RuntimeError("watch broken")
    self.mocker.patch.object(hardwared.StallWatch, "_sample", broken)
    self.mocker.patch.object(hardwared.StallWatch, "_report", broken)
    slow_step = self._slow_once(hardwared.HARDWARE, "get_device_type", 0.8)
    slow_read = self._slow_once(hardwared.HARDWARE, "get_som_power_draw", 0.8)
    self._start()
    slow_step.set()
    slow_read.set()
    step = self._event("hardwared slow iteration")
    read = self._event("hardwared sensor read slow")
    assert step["watch_error"].startswith("RuntimeError") and read["watch_error"].startswith("RuntimeError"), (step, read)
    n = len(FakePubMaster.sends)
    time.sleep(1.5)
    assert len(FakePubMaster.sends) >= n + 2, "deviceState stopped after the watch broke"
    alive = {t.name for t in threading.enumerate() if t.is_alive()}
    assert {"hardwared-stallwatch", "hardwared-sensors-watch", "hardwared-sensors"} <= alive, alive
    assert 1 <= self.exceptions.count("hardwared stall watch failed") <= 2, self.exceptions


class TestRootGrabIsBounded(OpenpilotTestCase):
  """Review D9: the root grab (`sudo -n cat .../stack`, `sudo -n ps ...`) through the REAL run_bounded, with a fake `sudo`
  first on PATH. A grabbed command that hangs holding the pipe must neither hold the watch nor outlive the grab, and the
  grab never raises. (The 1 s is the grab's timeout, written out so these run unchanged on older code.)"""
  def setup_method(self):
    mocker = self._fixture("mocker")
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.tmp = tmp.name
    self.pids_file = os.path.join(self.tmp, "pids")
    env = mock.patch.dict(os.environ, {"PATH": f"{self.tmp}:{os.environ.get('PATH', '/usr/bin:/bin')}", "FAKE_SUDO_PIDS": self.pids_file})
    env.start()
    self.addCleanup(env.stop)
    self.mocker = mocker
    self.real_killpg = os.killpg

  def _sudo(self, script):
    path = os.path.join(self.tmp, "sudo")
    with open(path, "w") as f:
      f.write(script)
    os.chmod(path, 0o755)

  def _cleanup(self):   # whatever a failed kill left behind (sudo, its group, the hung child)
    try:
      with open(self.pids_file) as f:
        sudo_pid, child_pid = (int(x) for x in f.read().split())
    except (OSError, ValueError):
      return None, None
    for kill in (lambda: self.real_killpg(sudo_pid, signal.SIGKILL), lambda: os.kill(child_pid, signal.SIGKILL)):
      try:
        kill()
      except OSError:
        pass
    return sudo_pid, child_pid

  def test_a_hung_root_grab_returns_in_time_and_its_whole_group_is_killed(self):
    self._sudo(FAKE_SUDO_HANGS)
    t0 = time.monotonic()
    out = hardwared.StallWatch._run_root(["cat", "/proc/self/stack"])
    took = time.monotonic() - t0
    with open(self.pids_file) as f:
      sudo_pid, child_pid = (int(x) for x in f.read().split())
    try:
      assert out is None and 0.9 <= took < 2.0, (out, took)   # it waited out the 1 s timeout, then let go at once
      t0 = time.monotonic()
      while not (_gone(sudo_pid) and _gone(child_pid)):   # SIGKILLed with its group (the orphan is reaped by init)
        left = {"sudo": (sudo_pid, _gone(sudo_pid)), "its child": (child_pid, _gone(child_pid))}
        assert time.monotonic() - t0 < 2.0, f"the grab outlived its timeout (pid, gone): {left}"
        time.sleep(0.02)
    finally:
      self._cleanup()

  def test_a_refused_group_kill_still_cannot_hold_the_watch(self):
    """On the comma hardwared is not root, so the kill can be refused (EPERM on root's processes): the grab still returns
    within its bound - the reap waits one more timeout at most - and raises nothing."""
    self._sudo(FAKE_SUDO_HANGS)

    def refused(pgid, sig):
      raise PermissionError(1, "Operation not permitted")
    self.mocker.patch.object(hardwared.os, "killpg", refused)
    try:
      t0 = time.monotonic()
      out = hardwared.StallWatch._run_root(["ps", "-eLo", "tid,psr,stat"], keep=r"^\s*\d+")
      took = time.monotonic() - t0
    finally:
      self._cleanup()
    assert out is None and took < 2 * 1.0 + 0.8, (out, took)

  def test_a_root_grab_that_answers_is_read_through_its_own_session(self):
    """The normal path through the real Popen: the command's stdout comes back (filtered by `keep`), and it ran as the
    leader of its own session and process group - the group the timeout path kills, never hardwared's own."""
    self._sudo(FAKE_SUDO_RUNS)
    out = hardwared.StallWatch._run_root(["printf", "%s\\n", " 4242   4 R  kworker/4:1", " 4243   2 S  python3"])
    assert out is not None, out
    first, *rest = out.splitlines()
    ids = dict(kv.split("=") for kv in first.removeprefix("# ").split())
    assert ids["pid"] == ids["pgrp"] == ids["sid"] and int(ids["sid"]) != os.getsid(0), first
    assert rest == [" 4242   4 R  kworker/4:1", " 4243   2 S  python3"], rest
    kept = hardwared.StallWatch._run_root(["printf", "%s\\n", " 4242   4 R  kworker/4:1", " 4243   2 S  python3"],
                                          keep=r"^\s*\d+\s+\d+\s+[RD]")
    assert kept == " 4242   4 R  kworker/4:1", kept

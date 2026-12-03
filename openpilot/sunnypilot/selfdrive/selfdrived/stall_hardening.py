"""Stall observability and hot-loop Params relief for selfdrived (fork, 2026-12-02).

Incident this exists for (route 000001c5--02044d1a09, seg 85, F-STALL-2026-12-02): modeld blocked
215 ms, skipped 3 camera frames, `frameDropPerc` went to 1.471 % (> 1), and because the first-order
filter stays above 1 % for 3.86 s while SOFT_DISABLE_TIME is 3.0 s, openpilot disengaged at
46.5 mph. The log had the threshold crossing and nothing else - no skipped-frame count, no loop
timing, no I/O context; the forensics needed the raw rlog and procLog (F-STALL2-2026-12-02).

Three independent, write-only pieces:

LaggingLog
  When modeldLagging or selfdrivedLagging fires, cloudlog the trigger inputs. cloudlog rather than
  new cereal fields (no schema or sync change). `update()` returns None and nothing here is read
  by the state machine or by any control decision. One event per episode, plus a per-kind 5 s
  floor so a flapping condition (the 2026-11-29 drive logged 14 selfdrivedLagging edges in one
  second) cannot become a log storm.
  `vipc_dropped_frames` is modeld-internal and not in cereal; the frameId delta selfdrived already
  sees is the same quantity at publish granularity, logged as `framesSkipped`.

ChestnutCache
  selfdrived read `ChestnutLoading` and `ChestnutActive` from /data on every 100 Hz cycle (200 file
  reads/s). They are now refreshed on the existing params_thread (0.1 s), the same pattern
  hardwared already uses through ParamsWorker (FORK.md #112). The constructor keeps one synchronous
  read so the first cycle sees real values, exactly as before. Staleness is <= 0.1 s: it can shift
  the big-model loading/ready/failed edges by up to one refresh, never drop them - no alert can be
  lost, only its edge moves. See tests/test_stall_hardening.py.

SelfReport
  The lagging line also carries the victim's own scheduling counters, read on the params thread at
  ~10 Hz and never on the 100 Hz loop: schedstat run_delay, delayacct block-I/O delay, the two
  context-switch counters, PSI io/cpu/memory `some avg10`, and the jbd2 journal summary when its
  procfs entry exists. It separates "runnable but not scheduled" from "blocked in block I/O" from
  "blocked elsewhere in the kernel" in the one line the incident already emits. Every source
  degrades to None. See tests/test_stall_hardening.py::test_self_report_*.

2026-12-03 extension (the USB/xHCI hypothesis, F-DEPLOY-BUNDLE3-2026-12-03)
  The same line also carries the system's interrupt side over the same ~1 s ring: per-CPU and
  total irq/softirq time from /proc/stat, the top-3 /proc/softirqs and /proc/interrupts deltas,
  and every xhci/usb interrupt line, plus the kernel CLOCK_MONOTONIC timestamp and age of the
  last kernel USB/PD line. The kernel lines are the ones journald.py already relays on
  `operatingSystemLog` (the same records the rlog carries); a private conflated subscriber is
  polled on the params thread, so there is no new process and no new privilege. Both halves
  degrade to None when the kernel, the journal relay or the parse is absent.
"""
import glob
import json
import os
import time
from collections import deque

from openpilot.common.swaglog import cloudlog


class IOWaitSampler:
  """Cheap /proc/stat iowait observer, sampled from the selfdrived params thread (~10 Hz).

  fraction = iowait seconds per wall second summed over all CPUs (1.0 = one core waiting on I/O for
  the whole interval). Read-only and exception-free: a failed read just leaves the last value.
  """

  def __init__(self):
    self._prev = self._read()
    self._prev_t = time.monotonic()
    self.fraction = 0.0
    self.valid = False

  @staticmethod
  def _read():
    try:
      with open("/proc/stat") as f:
        for line in f:
          if line.startswith("cpu "):
            return float(line.split()[5]) / os.sysconf("SC_CLK_TCK")
    except Exception:
      pass
    return None

  def sample(self) -> None:
    now = time.monotonic()
    cur = self._read()
    if cur is not None and self._prev is not None and now > self._prev_t + 1e-3:
      self.fraction = max(0.0, (cur - self._prev) / (now - self._prev_t))
      self.valid = True
    self._prev = cur
    self._prev_t = now


class SelfReport:
  """This process's own stall evidence, sampled on the params thread (~10 Hz).

  A lagging episode names the victim's own view of the wait: how long its main thread was
  runnable but not running (`schedstat` run_delay), how long it was blocked on block I/O
  (`delayacct`), how many times it was switched out, and the system's pressure and journal state
  at that moment. Everything is read here, on the params thread; the 100 Hz loop only copies a
  finished dict and never opens a file. Nothing here is read by a control decision.

  The three deltas separate the mechanisms a bare wall-clock gap cannot:
    high run_delay, low blkio  -> runnable but not scheduled (a higher-priority thread or IRQ)
    low run_delay, high blkio  -> blocked in block I/O
    low run_delay, low blkio   -> blocked in the kernel off the block path (driver, mutex, page fault
                                  without I/O), or stopped as a whole process
  A source that is absent (kernel without delayacct, PSI or jbd2 procfs) degrades to None; it
  never costs the log line and never raises.
  """

  WINDOW = 10        # samples kept: ~1 s at the 0.1 s params cadence
  SLOW_EVERY = 10    # PSI and jbd2 are gauges; refresh them at ~1 Hz
  TOP = 3            # softirq / interrupt lines named on the line
  DELTA_KEEP = 48    # per-sample non-USB interrupt deltas kept (bounded memory)
  USB_KEEP = 8       # per-sample xhci/usb interrupt deltas always kept
  IRQ_MAX_LINES = 4096  # hard bound on one /proc/interrupts parse

  def __init__(self, proc: str = "/proc", clock=None, usb_watch=None):
    self._proc = proc
    self._clock = clock if clock is not None else time.monotonic
    self._usb = usb_watch
    try:
      self._ticks = float(os.sysconf("SC_CLK_TCK"))
    except (ValueError, OSError):
      self._ticks = 100.0
    # fork (2026-12-03, C2): construction runs on the main thread before the 100 Hz loop starts, so
    # an escaping read would crash selfdrived at start-up (manager restart loop). Degrade instead:
    # an empty previous sample only makes the first deltas None.
    try:
      self._prev = self._read()
    except Exception:
      self._prev = self._empty_read()
    try:
      self._prev_sys = self._read_system()
    except Exception:
      self._prev_sys = self._empty_system()
    self._prev_t = self._clock()
    self._sys_t = self._prev_t
    self._window = deque(maxlen=self.WINDOW)
    self._n = 0
    self.psi = {"io": None, "cpu": None, "memory": None}
    self.jbd2 = None

  @staticmethod
  def _empty_read() -> dict:
    return {"run_delay_ns": None, "blkio_ticks": None, "vol": None, "nonvol": None}

  @staticmethod
  def _empty_system() -> dict:
    return {"irq": None, "irq_cpu_max": None, "softirq": None, "softirq_cpu_max": None,
            "softirqs": {}, "irqs": {}}

  # -- sources (each optional) ------------------------------------------------

  def _read(self) -> dict:
    out: dict[str, int | None] = {"run_delay_ns": None, "blkio_ticks": None, "vol": None, "nonvol": None}
    base = os.path.join(self._proc, "self")
    try:
      with open(os.path.join(base, "schedstat")) as f:
        out["run_delay_ns"] = int(f.readline().split()[0])
    except (OSError, ValueError, IndexError):
      pass
    try:
      with open(os.path.join(base, "stat")) as f:
        # field 2 (comm) may contain spaces and parentheses; split after the last ')'
        rest = f.read().rsplit(")", 1)[1].split()
      out["blkio_ticks"] = int(rest[39])          # /proc/<pid>/stat field 42
    except (OSError, ValueError, IndexError):
      pass
    try:
      with open(os.path.join(base, "status")) as f:
        for line in f:
          if line.startswith("voluntary_ctxt_switches:"):
            out["vol"] = int(line.split()[1])
          elif line.startswith("nonvoluntary_ctxt_switches:"):
            out["nonvol"] = int(line.split()[1])
    except (OSError, ValueError):
      pass
    return out

  def _read_psi(self) -> dict:
    out = {}
    for name in ("io", "cpu", "memory"):
      try:
        with open(os.path.join(self._proc, "pressure", name)) as f:
          for line in f:
            if line.startswith("some "):
              out[name] = float(line.split()[1].split("=")[1])
              break
      except (OSError, ValueError, IndexError):
        pass
    return out

  def _read_jbd2(self):
    try:
      infos = sorted(glob.glob(os.path.join(self._proc, "fs", "jbd2", "*", "info")))
    except OSError:
      return None
    if not infos:
      return None
    out = {}
    for path in infos[:2]:
      try:
        with open(path) as f:
          text = " ".join(f.read().split())
      except (OSError, ValueError):   # fork (C2): a non-UTF-8 byte is a ValueError, not an OSError
        continue
      out[os.path.basename(os.path.dirname(path))] = text[:160]
    return out or None

  # -- system interrupt sources (extension, 2026-12-03) -----------------------

  @staticmethod
  def _usb_irq(key: str) -> bool:
    low = key.lower()
    return "xhci" in low or "usb" in low or "dwc3" in low

  def _read_system(self) -> dict:
    """One cumulative snapshot of /proc/stat per-CPU irq/softirq and the two IRQ tables.

    Every file is optional and every parse is bounded; a missing or malformed source leaves its
    value None/{} and never raises. /proc/interrupts is the only large one: lines are capped at
    IRQ_MAX_LINES and only the summed per-line counts are kept.
    """
    out = {"irq": None, "irq_cpu_max": None, "softirq": None, "softirq_cpu_max": None,
           "softirqs": {}, "irqs": {}}
    try:
      with open(os.path.join(self._proc, "stat")) as f:
        lines = f.readlines()
    except (OSError, ValueError):   # fork (C2): non-UTF-8 text raises UnicodeDecodeError (a ValueError)
      lines = []
    irq_vals, soft_vals = [], []
    for line in lines:
      if not line.startswith("cpu") or line.startswith("cpu "):
        continue
      parts = line.split()
      if len(parts) < 9:
        continue
      try:
        irq_vals.append(int(parts[6]))
        soft_vals.append(int(parts[7]))
      except ValueError:
        continue
    if irq_vals:
      out["irq"], out["irq_cpu_max"] = sum(irq_vals), max(irq_vals)
      out["softirq"], out["softirq_cpu_max"] = sum(soft_vals), max(soft_vals)

    try:
      with open(os.path.join(self._proc, "softirqs")) as f:
        for line in f:
          if ":" not in line:
            continue
          name, rest = line.split(":", 1)
          vals = []
          for tok in rest.split():
            if not tok.isdigit():
              break
            vals.append(int(tok))
          if vals:
            out["softirqs"][name.strip()] = sum(vals)
    except (OSError, ValueError, IndexError):
      pass

    try:
      with open(os.path.join(self._proc, "interrupts")) as f:
        for i, line in enumerate(f):
          if i >= self.IRQ_MAX_LINES or ":" not in line:
            continue
          name, rest = line.split(":", 1)
          toks = rest.split()
          vals = []
          for tok in toks:
            if not tok.isdigit():
              break
            vals.append(int(tok))
          if not vals:
            continue
          desc = " ".join(toks[len(vals):]).strip() or name.strip()
          key = (name.strip() + ":" + desc)[:80]
          out["irqs"][key] = sum(vals)
    except (OSError, ValueError, IndexError):
      pass

    return out

  def _sample_system(self, cur_sys: dict, dt: float) -> dict:
    """Per-sample deltas, bounded: all softirq classes, top DELTA_KEEP IRQ lines + every USB one."""
    delta = {"irq": None, "irq_cpu_max": None, "softirq": None, "softirq_cpu_max": None,
             "softirqs": {}, "irqs": {}}
    prev = self._prev_sys
    if prev is None or dt <= 0:
      return delta
    for key in ("irq", "irq_cpu_max", "softirq", "softirq_cpu_max"):
      a, b = prev.get(key), cur_sys.get(key)
      delta[key] = None if (a is None or b is None) else max(0, b - a)

    for name, val in cur_sys["softirqs"].items():
      old = prev["softirqs"].get(name)
      if old is not None and val > old:
        delta["softirqs"][name] = val - old

    irq_d = {}
    for key, val in cur_sys["irqs"].items():
      old = prev["irqs"].get(key)
      if old is not None and val > old:
        irq_d[key] = val - old
    usb = {k: n for k, n in irq_d.items() if self._usb_irq(k)}
    if len(usb) > self.USB_KEEP:
      usb = dict(sorted(usb.items(), key=lambda kv: kv[1], reverse=True)[:self.USB_KEEP])
    rest = {k: n for k, n in irq_d.items() if k not in usb}
    if len(rest) > self.DELTA_KEEP:
      rest = dict(sorted(rest.items(), key=lambda kv: kv[1], reverse=True)[:self.DELTA_KEEP])
    delta["irqs"] = {**rest, **usb}
    return delta

  # -- sampling ---------------------------------------------------------------

  def sample(self) -> None:
    now = self._clock()
    cur = self._read()
    dt = now - self._prev_t
    self._prev_t = now
    delta = {"dt": dt if dt > 0 else None}
    for key in ("run_delay_ns", "blkio_ticks", "vol", "nonvol"):
      a, b = self._prev.get(key), cur.get(key)
      delta[key] = None if (a is None or b is None or dt <= 0) else max(0, b - a)
    delta["blkio_ms"] = None if delta["blkio_ticks"] is None else delta["blkio_ticks"] * 1000.0 / self._ticks
    # fork (2026-12-03, C3): /proc/stat, /proc/softirqs and /proc/interrupts are ~1 s snapshots by
    # nature (the episode window is 1 s) and cost ~15x the rest of this batch, so they are read on
    # the same ~1 Hz branch as PSI/jbd2 instead of every 0.1 s. The nine samples in between record
    # an all-None delta; snapshot() sums only the non-None ones, so the reported window is still
    # the last ~1 s. Every read degrades to None, and nothing here can raise out of sample().
    if self._n == 0 or self._n % self.SLOW_EVERY == 0:
      try:
        cur_sys = self._read_system()
      except Exception:                    # defence in depth: _read_system already guards its reads
        cur_sys = self._empty_system()
      sys_dt = now - self._sys_t
      self._sys_t = now
      delta.update(self._sample_system(cur_sys, sys_dt))
      self._prev_sys = cur_sys
    else:
      delta.update(self._sample_system(self._prev_sys, 0.0))
    self._prev = cur
    if self._usb is not None:
      self._usb.poll()
    if delta["dt"] is not None:
      self._window.append(delta)
    self._n += 1
    if self._n == 1 or self._n % self.SLOW_EVERY == 0:
      self.psi = self._read_psi()
      self.jbd2 = self._read_jbd2()

  @staticmethod
  def _label(key: str) -> str:
    """A bounded display name: keep the IRQ number when there is one, else the softirq class."""
    head, sep, rest = key.partition(":")
    if not sep:
      return head[:40]
    return f"{head}:{rest.split()[-1][:36]}"

  EMPTY_SNAPSHOT = {
    "selfWindowS": None, "runDelayMs": None, "blkioDelayMs": None, "volCtxSw": None,
    "nonvolCtxSw": None, "psiIo": None, "psiCpu": None, "psiMem": None, "jbd2": None,
    "sysIrqMs": None, "sysIrqMaxCpuMs": None, "sysSoftirqMs": None, "sysSoftirqMaxCpuMs": None,
    "softirqTop": None, "irqTop": None, "irqUsb": None,
    "usbKernelMonoS": None, "usbKernelAgeS": None, "usbKernelText": None,
  }

  def snapshot(self) -> dict:
    """The last ~1 s of counter deltas plus the latest gauges; every missing source is None.

    fork (2026-12-03, C1): never raises. Two protections, both needed:
    - the window is iterated over a `list()` copy: `params_thread` appends to the deque, and a GIL
      switch inside a deque iteration raises "deque mutated during iteration" (reproduced 13-221
      times per 6 s on the previous code; 0 over 36 M calls with the copy);
    - the whole body is wrapped, so any other failure (e.g. the USB watch) returns the all-None
      dict instead of dropping every field the caller would otherwise attach.
    Before this, `_emit`'s `except Exception` turned such a raise into an episode line with no
    context at all - the fields went missing instead of null.
    """
    try:
      window = list(self._window)

      def total(key, scale=1.0):
        vals = [w.get(key) for w in window if w.get(key) is not None]
        return round(sum(vals) * scale, 2) if vals else None

      def top(acc: dict, scale: float, suffix: str):
        if not acc:
          return None
        best = sorted(acc.items(), key=lambda kv: kv[1], reverse=True)[:self.TOP]
        return [f"{self._label(k)}={n * scale:g}{suffix}" for k, n in best]

      soft_acc, irq_acc, usb_acc = {}, {}, {}
      for w in window:
        for k, n in w.get("softirqs", {}).items():
          soft_acc[k] = soft_acc.get(k, 0) + n
        for k, n in w.get("irqs", {}).items():
          irq_acc[k] = irq_acc.get(k, 0) + n
          if self._usb_irq(k):
            usb_acc[k] = usb_acc.get(k, 0) + n

      usb = self._usb.snapshot() if self._usb is not None else {"usbKernelMonoS": None,
                                                                "usbKernelAgeS": None,
                                                                "usbKernelText": None}
      return {
        "selfWindowS": round(sum(w["dt"] for w in window if w["dt"] is not None), 2),
        "runDelayMs": total("run_delay_ns", 1e-6),
        "blkioDelayMs": total("blkio_ms"),
        "volCtxSw": total("vol"),
        "nonvolCtxSw": total("nonvol"),
        "psiIo": self.psi.get("io"),
        "psiCpu": self.psi.get("cpu"),
        "psiMem": self.psi.get("memory"),
        "jbd2": self.jbd2,
        "sysIrqMs": total("irq", 1000.0 / self._ticks),
        "sysIrqMaxCpuMs": total("irq_cpu_max", 1000.0 / self._ticks),
        "sysSoftirqMs": total("softirq", 1000.0 / self._ticks),
        "sysSoftirqMaxCpuMs": total("softirq_cpu_max", 1000.0 / self._ticks),
        "softirqTop": top(soft_acc, 1.0, ""),
        "irqTop": top(irq_acc, 1.0, ""),
        "irqUsb": top(usb_acc, 1.0, ""),
        **usb,
      }
    except Exception:
      return dict(self.EMPTY_SNAPSHOT)


class UsbKernelWatch:
  """The most recent kernel USB/PD line, from journald's `operatingSystemLog` relay.

  `openpilot/system/journald.py` runs `journalctl -f -o json` onroad and publishes each record as
  an `operatingSystemLog` cereal message (`tag` = SYSLOG_IDENTIFIER, `message` = the journal JSON,
  whose `__MONOTONIC_TIMESTAMP` is CLOCK_MONOTONIC in microseconds). Kernel USB lines therefore
  already reach the rlog on that service; this class reads the same stream through a private
  conflated subscriber, polled on the params thread at the SelfReport cadence. Read-only: no new
  process, no new privilege, no new cereal field. In replay (or with journald down) no record
  arrives and every field stays None.
  """

  KEYWORDS = ("type-c", "usbpd", "xhci", "cannot reset", "host not halted", "aborting reset",
              "attempt power cycle", "unable to enumerate usb", "dwc3")
  MAX_TEXT = 120
  MAX_JSON = 65536   # a journal record larger than this is not a kernel USB line worth parsing

  def __init__(self, sock=None, clock=None):
    self._sock = sock           # a test double, or None: create the real subscriber lazily
    self._tried = sock is not None
    self._clock = clock if clock is not None else time.monotonic
    self.last_mono = None
    self.last_text = None
    self.seen = 0

  def _subscriber(self):
    if self._tried:
      return self._sock
    self._tried = True
    try:
      from openpilot.cereal import messaging
      self._sock = messaging.sub_sock("operatingSystemLog", conflate=True)
    except Exception:
      self._sock = None
    return self._sock

  def poll(self) -> None:
    sock = self._subscriber()
    if sock is None:
      return
    try:
      from openpilot.cereal import messaging
      while True:
        dat = sock.receive(non_blocking=True)
        if dat is None:
          break
        msg = messaging.log_from_bytes(dat)
        if msg.which() == "operatingSystemLog":
          e = msg.operatingSystemLog
          self._observe(str(e.tag), str(e.message))
    except Exception:
      self._sock = None     # a broken channel must not be retried every 0.1 s
      return

  def _observe(self, tag: str, text: str) -> None:
    if len(text) > self.MAX_JSON:
      return
    try:
      j = json.loads(text)
    except (ValueError, TypeError):
      return
    if str(j.get("SYSLOG_IDENTIFIER") or tag or "") != "kernel":
      return
    message = str(j.get("MESSAGE") or "")
    if not any(k in message.lower() for k in self.KEYWORDS):
      return
    try:
      mono_s = int(j.get("__MONOTONIC_TIMESTAMP")) * 1e-6
    except (TypeError, ValueError):
      return
    if self.last_mono is None or mono_s >= self.last_mono:
      self.last_mono = mono_s
      self.last_text = message[:self.MAX_TEXT]
      self.seen += 1

  def snapshot(self) -> dict:
    if self.last_mono is None:
      return {"usbKernelMonoS": None, "usbKernelAgeS": None, "usbKernelText": None}
    age = max(0.0, self._clock() - self.last_mono)
    return {"usbKernelMonoS": round(self.last_mono, 3),
            "usbKernelAgeS": round(age, 3),
            "usbKernelText": self.last_text}


class LaggingLog:
  """Write-only trigger logging for the two lagging alerts. Nothing here feeds an event or a control decision."""

  MIN_INTERVAL_S = 5.0

  def __init__(self, context=None, log_fn=None, clock=None):
    self._context = context if context is not None else dict
    self._log = log_fn if log_fn is not None else (lambda name, **kw: cloudlog.event(name, **kw))
    self._clock = clock if clock is not None else time.monotonic
    self._last = {"modeldLagging": -1e9, "selfdrivedLagging": -1e9}
    self._active = {"modeldLagging": False, "selfdrivedLagging": False}
    self._last_frame_id = None
    self._last_frame_t = None

  def modeld(self, active: bool, frame_drop_perc: float, frame_id: int, exec_ms: float,
             settling: bool, t_ns: int) -> None:
    # frames-skipped bookkeeping runs every cycle so the count at the trigger is the triggering
    # iteration's, but a restart (frameId not advancing) is never reported as a drop.
    # t_ns is cereal logMonoTime: integer nanoseconds. Convert here, at the only place the delta is
    # consumed, so no call site can pass the wrong unit (2026-12-02 review finding C1).
    skipped = None
    gap_ms = None
    if self._last_frame_id is not None and self._last_frame_t is not None and frame_id > self._last_frame_id:
      skipped = frame_id - self._last_frame_id - 1
      gap_ms = (t_ns - self._last_frame_t) / 1e6
    self._last_frame_id, self._last_frame_t = frame_id, t_ns

    if not active:
      self._active["modeldLagging"] = False
      return
    if self._active["modeldLagging"]:
      return
    self._active["modeldLagging"] = True
    self._emit("modeldLagging",
               frameDropPerc=round(float(frame_drop_perc), 3),
               framesSkipped=skipped,
               modelFrameId=int(frame_id),
               modelExecMs=round(float(exec_ms), 1),
               modelGapMs=None if gap_ms is None else round(float(gap_ms), 1),
               bigModelSettling=bool(settling))

  def selfdrived(self, active: bool, late_ms: float, avg_loop_ms: float) -> None:
    if not active:
      self._active["selfdrivedLagging"] = False
      return
    if self._active["selfdrivedLagging"]:
      return
    self._active["selfdrivedLagging"] = True
    self._emit("selfdrivedLagging",
               lateMs=round(float(late_ms), 1),
               avgLoopMs=round(float(avg_loop_ms), 2))

  def _emit(self, kind: str, **fields) -> None:
    now = self._clock()
    if now - self._last[kind] < self.MIN_INTERVAL_S:
      return
    self._last[kind] = now
    try:
      ctx = self._context() or {}
    except Exception:
      ctx = {}
    self._log("selfdrived stall trigger", kind=kind, **fields, **ctx)


class ChestnutCache:
  """ChestnutLoading / ChestnutActive held off the 100 Hz loop.

  Constructor does one synchronous read (the first cycle must see the real values, as before);
  refresh() runs on the existing params_thread every 0.1 s. `loading` / `active` are plain attribute
  reads in the hot loop. Staleness <= 0.1 s, and only the edges of the derived flags move.
  """

  def __init__(self, params):
    self._params = params
    self.loading = params.get_bool("ChestnutLoading")
    self.active = params.get("ChestnutActive")

  def refresh(self) -> None:
    self.loading = self._params.get_bool("ChestnutLoading")
    self.active = self._params.get("ChestnutActive")

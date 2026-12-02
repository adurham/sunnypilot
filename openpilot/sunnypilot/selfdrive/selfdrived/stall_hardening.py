"""Stall observability and hot-loop Params relief for selfdrived (fork, 2026-12-02).

Incident this exists for (route 000001c5--02044d1a09, seg 85, F-STALL-2026-12-02): modeld blocked
215 ms, skipped 3 camera frames, `frameDropPerc` went to 1.471 % (> 1), and because the first-order
filter stays above 1 % for 3.86 s while SOFT_DISABLE_TIME is 3.0 s, openpilot disengaged at
46.5 mph. The log had the threshold crossing and nothing else - no skipped-frame count, no loop
timing, no I/O context; the forensics needed the raw rlog and procLog (F-STALL2-2026-12-02).

Two independent, write-only pieces:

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
"""
import os
import time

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

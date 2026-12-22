"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of jetlink and is licensed under the MIT License.
See the LICENSE file in the root directory for more details.

The phone's thumbs marks, once, on the comma.

A mark is a label on the drive: nothing here reads it back into a control law,
and nothing here changes a frame's path or deadline. It arrives in the state
dictionary that already rides on a reply (`marks`), so the transport stays as it
was; this only decides which marks are new, writes each new one once, and says
so in the log.

The phone keeps sending a mark until three of its state replies were followed by
another request (its journal's retirement), so the same mark arrives in several
replies, again after a reconnect and again after a process restart. The key is
`(session, n)`: the phone's per-launch nonce and the mark's number in it. The
first sighting wins and every later one is dropped. The seen keys are seeded
from the durable file at startup, so a restart inside the phone's window does
not log a mark twice.

Nothing on this path may cost a frame or a link. Every value off the phone is
checked for type, finiteness and range before it is used; observe() and the
writer are wrapped so a junk tail, a raising log sink or a full disk is counted
and dropped, never raised; and the file is capped, rotated, and seeded from a
bounded tail so neither growth nor startup can become unbounded work.
"""
from __future__ import annotations

import json
import math
import os
import queue
import threading
import time

from jetlink.transport.priority import background_thread

# The phone keeps a mark for 24 h; one older than that is not a mark any more.
MAX_AGE_MS = 24 * 3600 * 1000
# The phone draws its launch nonce from Int32 (Int.random(0..<Int32.max)), and
# n counts marks in one launch. Both are bounded so a junk int cannot make a
# key that memory grows around.
MAX_SESSION = 2**31 - 1
MAX_MARK_N = 2**31 - 1
# t_wall is wall-clock milliseconds. Bounded well past any plausible clock:
# 1e13 ms is the year 2286; a value outside this is seconds/us mix-up or junk.
MAX_T_WALL_MS = 10**13
# rx_mono is time.monotonic() seconds. 1e9 s is 31 years of uptime.
MAX_MONO = 10**9
# A phone caps a reply at 16 marks; anything much beyond that is not one, and
# the loop must stay bounded on a frame.
MAX_MARKS_PER_TAIL = 64
# The rlog exists only while loggerd runs; this is the durable copy a drive's
# marks are read from afterwards. Never /data/fca11-log/fca11-shadow.jsonl.
DEFAULT_PATH = '/data/jetlink-log/marks.jsonl'
# The file is rotated at this size and one generation is kept: at most 8 MiB
# on disk (2 x 4 MiB). At ~220 B a line that is ~19k marks per generation, so
# a year of presses is far below one rotation.
MAX_FILE_BYTES = 4 * 1024 * 1024
# Startup seeds from at most this much of the current file and of `.1`, and at
# most SEED_LINES lines from each: at most 2 MiB read and 8192 lines parsed,
# a few ms on a comma, however long the drive history is.
SEED_BYTES = 1 * 1024 * 1024
SEED_LINES = 4096
# At most this many batches wait for the writer. A full queue drops (counted)
# rather than block a frame: if the disk has stopped answering, the label is
# worth less than the frame that carried it.
MAX_QUEUE_BATCHES = 256


def _bounded_number(value, maximum: float) -> float | None:
  """`value` as a finite number in [0, maximum], else None.

  bool is not a number here (`True` would otherwise pass as 1), and a huge int
  that float() cannot represent is rejected rather than raising OverflowError.
  """
  if isinstance(value, bool) or not isinstance(value, (int, float)):
    return None
  try:
    if not math.isfinite(value) or value < 0 or value > maximum:
      return None
  except (OverflowError, ValueError):
    return None
  return value


def _bounded_int(value, maximum: int) -> int | None:
  """`value` as an int in [0, maximum], else None; bool is rejected."""
  if isinstance(value, bool) or not isinstance(value, int):
    return None
  if value < 0 or value > maximum:
    return None
  return value


def _key(mark, session: int | None) -> tuple[int | None, int] | None:
  """The mark's identity, `(session, n)`, or None when it is not a mark.

  A type check, two dict lookups and two range checks, no I/O: observe() runs
  on every frame over a reply's marks, most of which were seen before, and this
  is what a repeat is checked against before anything else is validated.
  """
  if not isinstance(mark, dict):
    return None
  n = _bounded_int(mark.get('n'), MAX_MARK_N)
  if n is None:
    return None
  s = _bounded_int(mark.get('s'), MAX_SESSION)
  return (session if s is None else s, n)


# One observe() call's /proc read, not yet taken: the file is opened at most
# once per call and only for a mark that is actually new.
_UNREAD = object()


def comma_uptime() -> float | None:
  """Seconds since the comma booted, or None where /proc is not there."""
  try:
    with open('/proc/uptime', encoding='ascii') as f:
      return float(f.read().split()[0])
  except (OSError, ValueError):
    return None


class MarksLog:
  """Every new thumbs mark: one `jetlinkMark` event and one durable line.

  `event` is cloudlog.event on a comma and a recorder in the tests. `path` is
  the durable JSONL (JETLINK_MARKS_FILE overrides it for tests). Disk I/O is on
  one writer thread, so a mark never blocks a frame or a reply; the file is
  fsynced after each batch, because the drive's record must not be a page the
  phone's next mark overwrites.

  Nothing here raises into a caller. Malformed marks and a raising log sink are
  counted in `dropped`/`errors`; a failing disk is counted in `errors` and the
  writer carries on with the next batch.
  """

  def __init__(self, event, log, path: str | None = None, uptime=None, clock=time.monotonic):
    self._event = event
    self._log = log
    self._path = path or os.environ.get('JETLINK_MARKS_FILE', DEFAULT_PATH)
    self._uptime = uptime if uptime is not None else comma_uptime
    self._clock = clock
    self._seen: set[tuple[int | None, int]] = set()
    self._lock = threading.Lock()
    self._queue: queue.Queue = queue.Queue(maxsize=MAX_QUEUE_BATCHES)
    self._closed = False
    # diagnostics only: read from another thread, so no promise of exactness
    self.errors = 0   # caught exceptions: a tail, an event sink, a disk
    self.dropped = 0  # marks rejected by validation, or lost to a full queue
    self.written = 0  # rows fsynced to the durable file
    self._load_seen()
    self._writer = threading.Thread(target=self._write_loop, name='jetlink-marks', daemon=True)
    self._writer.start()

  # -- dedupe ---------------------------------------------------------------

  def _load_seen(self) -> None:
    # The current file and one rotation, each only its bounded tail: the keys
    # a phone could still be resending are the recent ones, and a year of marks
    # must not make startup read a year of lines.
    for path in (self._path + '.1', self._path):
      self._seed(path)

  def _seed(self, path: str) -> None:
    # A comma's first run has no file yet, and a test must not reach /data at
    # all: a stat is enough to know there is nothing to seed from.
    if not os.path.exists(path):
      return
    try:
      with open(path, 'rb') as f:
        f.seek(0, os.SEEK_END)
        size = f.tell()
        start = max(0, size - SEED_BYTES)
        f.seek(start)
        data = f.read()
    except OSError:
      return
    lines = data.splitlines()
    if start > 0 and lines:
      lines = lines[1:]  # the first is a partial line, not a record
    for line in lines[-SEED_LINES:]:
      try:
        row = json.loads(line)
      except ValueError:
        continue
      if not isinstance(row, dict) or row.get('v') not in ('up', 'down'):
        continue
      n = _bounded_int(row.get('n'), MAX_MARK_N)
      if n is not None:
        self._seen.add((_bounded_int(row.get('s'), MAX_SESSION), n))

  # -- one state tail -------------------------------------------------------

  def _read_uptime(self) -> float | None:
    """The comma's uptime for this observe() call, or None.

    Taken at most once per call and only when a mark is new: the frame path
    sees the same reply for up to a second, and a repeat must not open /proc.
    """
    try:
      return _bounded_number(self._uptime(), MAX_MONO)
    except Exception:
      self.errors += 1
      return None

  def observe(self, state, rx_mono: float) -> list[dict]:
    """Every mark in `state` not seen before, oldest first, as it was logged.

    `rx_mono` is the comma's monotonic time at which the reply carrying the
    marks was read. A mark's press time is `rx_mono - age_ms`, exactly as the
    scorecard takes it; no clock is shared with the phone.

    Never raises: a junk tail costs the marks, never the frame that carried
    them. What was rejected is counted in `dropped`/`errors`.
    """
    try:
      return self._observe(state, rx_mono)
    except Exception:
      self.errors += 1
      self.dropped += 1
      try:
        self._log.exception('jetlink: the marks log dropped a state tail')
      except Exception:
        pass
      return []

  def _observe(self, state, rx_mono: float) -> list[dict]:
    if not isinstance(state, dict):
      return []
    marks = state.get('marks')
    if not isinstance(marks, list):
      return []
    if len(marks) > MAX_MARKS_PER_TAIL:
      self.dropped += len(marks) - MAX_MARKS_PER_TAIL
      marks = marks[:MAX_MARKS_PER_TAIL]
    rx = _bounded_number(rx_mono, MAX_MONO)
    if rx is None:
      rx = self._clock()
    session = _bounded_int(state.get('session'), MAX_SESSION)
    uptime = _UNREAD
    fresh: list[dict] = []
    with self._lock:
      for mark in marks:
        # The key first, before any validation: a reply's marks repeat for
        # several seconds and this runs on every frame, so a mark already seen
        # must cost one set lookup -- no /proc read, no row built.
        try:
          key = _key(mark, session)
        except Exception:
          self.errors += 1
          self.dropped += 1
          continue
        if key is None:
          self.dropped += 1
          continue
        if key in self._seen:
          continue
        try:
          if uptime is _UNREAD:
            uptime = self._read_uptime()
          row = self._row(mark, key, rx, uptime)
        except Exception:
          self.errors += 1
          self.dropped += 1
          continue
        if row is None:
          self.dropped += 1
          continue
        self._seen.add(key)
        fresh.append(row)
    # Outside the lock: the event sink is the drive's log, and the frame thread
    # must not wait on the other mode's lock while it writes. A logging failure
    # costs the line, never the frame that carried the mark.
    for fields in fresh:
      try:
        self._event('jetlinkMark', **{k: v for k, v in fields.items() if v is not None})
      except Exception:
        self.errors += 1
        try:
          self._log.exception('jetlink: could not log one thumbs mark')
        except Exception:
          pass
    if fresh:
      self._enqueue(fresh)
    return fresh

  def _row(self, mark, key: tuple[int | None, int], rx_mono: float, uptime) -> dict | None:
    """One validated mark as it is logged, or None for anything malformed.

    `key` is the mark's identity from `_key()`, already checked against
    `_seen`; `uptime` is this observe() call's one /proc read, shared by every
    new mark in it.

    Types and ranges: v up/down, age_ms finite and 0..24 h, t_wall finite and
    0..MAX_T_WALL_MS (else the field is omitted), age_src mono/wall.
    """
    if not isinstance(mark, dict):
      return None
    s, n = key
    v = mark.get('v')
    if v not in ('up', 'down'):
      return None
    age = _bounded_number(mark.get('age_ms'), MAX_AGE_MS)
    if age is None:
      return None
    age_ms = int(round(age))
    t_wall = _bounded_number(mark.get('t_wall'), MAX_T_WALL_MS)
    age_src = mark.get('age_src')
    if age_src not in ('mono', 'wall'):
      age_src = None
    up = uptime
    return {
      's': s,
      'n': n,
      'v': v,
      'age_ms': age_ms,
      'rx_mono': round(rx_mono, 3),
      'press_mono': round(rx_mono - age_ms / 1000.0, 3),
      't_wall': int(round(t_wall)) if t_wall is not None else None,
      'age_src': age_src,
      # A press older than this boot cannot have a monotonic press time; the
      # wall/GPS record is the one to trust.
      'pre_boot': bool(up is not None and age_ms / 1000.0 > up),
    }

  # -- the durable copy -----------------------------------------------------

  def _enqueue(self, rows: list[dict]) -> None:
    with self._lock:
      if self._closed:
        return
      try:
        self._queue.put_nowait(rows)
      except queue.Full:
        # Never block a frame on the disk. The event line above already went;
        # only the durable copy of these marks is lost.
        self.dropped += len(rows)
        self.errors += 1

  def _write_loop(self) -> None:
    # The writer is started on modeld's main thread, before the frame loop is
    # realtime; make sure it is not left on the frame core at FIFO priority.
    background_thread()
    while True:
      rows = self._queue.get()
      if rows is None:
        return
      try:
        self._append(rows)
        self.written += len(rows)
      except Exception as e:
        self.errors += 1
        try:
          self._log.warning('jetlink: could not append the marks file %s: %s', self._path, e)
        except Exception:
          pass

  def _append(self, rows: list[dict]) -> None:
    directory = os.path.dirname(self._path)
    if directory:
      os.makedirs(directory, exist_ok=True)
    self._rotate()
    fd = os.open(self._path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
    try:
      for row in rows:
        line = json.dumps(row, separators=(',', ':'), ensure_ascii=False, allow_nan=False) + '\n'
        os.write(fd, line.encode())
      os.fsync(fd)
    finally:
      os.close(fd)

  def _rotate(self) -> None:
    """At the cap, rename the file to `.1` (replacing the older one).

    Total on disk stays under 2 x MAX_FILE_BYTES. A rotation that fails is
    counted and the file keeps growing; losing a mark to a full disk is worse
    than an over-long file.
    """
    try:
      size = os.path.getsize(self._path)
    except OSError:
      return
    if size < MAX_FILE_BYTES:
      return
    try:
      os.replace(self._path, self._path + '.1')
    except OSError as e:
      self.errors += 1
      try:
        self._log.warning('jetlink: could not rotate the marks file %s: %s', self._path, e)
      except Exception:
        pass

  def close(self, timeout: float = 2.0) -> None:
    """Stops the writer after what it already holds. For tests and process end."""
    with self._lock:
      if self._closed:
        return
      self._closed = True
    try:
      self._queue.put(None, timeout=timeout)
    except queue.Full:
      return
    self._writer.join(timeout)

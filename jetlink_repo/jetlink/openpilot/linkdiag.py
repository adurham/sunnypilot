"""What a link timeout is measured against, for the log alone (lane G3).

At a timeout the comma knows only that no answer came: not whether the phone
went silent or its answer reached the comma and was not read in time. This
reads what tells them apart: the link socket's unread bytes (FIONREAD), its
TCP row, the cable netdev's packet and byte counters, the timed-out thread's
run-queue wait and CPUs, and the softnet drops. None of it runs on the frame
thread: a baseline once a second on the runtime record's thread and after
each answered idle ping on the join thread (sample), and one snapshot on the
join thread when a link times out (timeout_fields). Every read is best effort:
a file, a call or a socket that is not there is None, and nothing here raises
or logs.
"""
from __future__ import annotations

import os
import struct
import threading
import time
from pathlib import Path

try:   # not on every platform jetlink's tests run on
  import fcntl
  import termios
except ImportError:   # pragma: no cover
  fcntl = termios = None   # type: ignore[assignment]

SYS_NET = Path('/sys/class/net')
PROC = Path('/proc')
# where configfs names the gadget's NCM netdev (gadget.GADGET_PATH, NET_FUNCTION);
# usb0 when it does not say (the comma's dmesg names the attached link usb0)
GADGET_FUNCTIONS = Path('/sys/kernel/config/usb_gadget/jetlink/functions')
NCM_FUNCTION = 'ncm.usb0'
FALLBACK_IFNAME = 'usb0'
COUNTERS = ('rx_packets', 'rx_bytes', 'tx_packets', 'tx_bytes', 'rx_dropped')
# the record thread's baseline, at most this often (it is woken early on hand-backs)
SAMPLE_PERIOD = 0.9
# timeout lines, at most this often
TIMEOUT_PERIOD = 1.0


def _read(path: Path) -> str | None:
  try:
    with open(path, 'rb') as f:
      return f.read(65536).decode('ascii', 'replace')
  except Exception:
    return None


def is_timeout(error) -> bool:
  """A client timeout: no answer to frames, or to a frame, in the deadline
  (client.infer_begin, infer_end), or a ping's reply not in time (LinkTimeout)."""
  try:
    text = str(error)
    return type(error).__name__ == 'LinkTimeout' or text.startswith('no answer') or 'arrived in time' in text
  except Exception:
    return False


def link_ifname() -> str:
  name = (_read(GADGET_FUNCTIONS / NCM_FUNCTION / 'ifname') or '').strip()
  return name if name and not name.startswith('(') else FALLBACK_IFNAME


def counters(ifname: str) -> dict | None:
  """The netdev's statistics, or None without them."""
  out = {}
  for name in COUNTERS:
    text = _read(SYS_NET / ifname / 'statistics' / name)
    if text is not None:
      try:
        out[name] = int(text.strip())
      except ValueError:
        pass
  return out or None


def schedstat(tid: int | None) -> tuple[int, int] | None:
  """A thread of this process: (ns on a CPU, ns waiting for one), or None."""
  if not tid:
    return None
  text = _read(PROC / 'self' / 'task' / str(tid) / 'schedstat')
  try:
    run, wait = text.split()[:2]   # type: ignore[union-attr]
    return int(run), int(wait)
  except Exception:
    return None


def affinity(tid: int | None) -> list[int] | None:
  try:
    return sorted(os.sched_getaffinity(tid or 0))
  except Exception:
    return None


def softnet() -> tuple[int, int] | None:
  """/proc/net/softnet_stat summed over its CPU rows: (dropped, time_squeeze)."""
  text = _read(PROC / 'net' / 'softnet_stat')
  try:
    rows = [line.split() for line in text.splitlines() if line.strip()]   # type: ignore[union-attr]
    return sum(int(r[1], 16) for r in rows), sum(int(r[2], 16) for r in rows)
  except Exception:
    return None


def unread(sock) -> int | None:
  """Bytes the kernel holds for `sock` that nobody has read (FIONREAD)."""
  try:
    return struct.unpack('i', fcntl.ioctl(sock.fileno(), termios.FIONREAD, b'\0\0\0\0'))[0]  # type: ignore[union-attr]
  except Exception:
    return None


def tcp_row(sock) -> dict | None:
  """The socket's /proc/net/tcp row: state, send and receive queue, retransmits."""
  try:
    local, peer = sock.getsockname()[1], sock.getpeername()[1]
    text = _read(PROC / 'net' / 'tcp')
    for line in text.splitlines()[1:]:   # type: ignore[union-attr]
      f = line.split()
      if int(f[1].split(':')[1], 16) == local and int(f[2].split(':')[1], 16) == peer:
        tx, rx = f[4].split(':')
        return {'st': int(f[3], 16), 'txq': int(tx, 16), 'rxq': int(rx, 16), 'retr': int(f[6], 16)}
  except Exception:
    return None
  return None


def _delta(now, base, key):
  try:
    return now[key] - base[key]
  except Exception:
    return None


class LinkDiag:
  """The baselines and the timeout line. The record and join threads call
  sample(); the join thread calls timeout_fields(); the frame thread only
  ever reads `tel`, a dict that sample() replaces whole."""

  def __init__(self):
    self.ifname: str | None = None
    self.base: dict | None = None       # the latest snapshot, either thread's: a timeout's deltas are from it
    self.prev: dict | None = None       # the one before it
    self.tel_base: dict | None = None   # the record thread's latest, for the 1 Hz ints
    self.tel: dict = {}
    self.logged_at = 0.0
    self.reply_at = 0.0                 # the join thread's last answered ping
    self.errors = 0
    self._lock = threading.Lock()

  def _now(self, tids: dict) -> dict:
    if self.ifname is None:
      self.ifname = link_ifname()
    return {'at': time.monotonic(), 'net': counters(self.ifname), 'softnet': softnet(),
            'sched': {name: schedstat(tid) for name, tid in tids.items()}}

  def sample(self, join_tid: int | None, frame_tid: int | None, reply: bool = False) -> None:
    """A baseline, off the frame thread; never waits (a sample under way on
    the other thread is this one). `reply`: the join thread, after an
    answered ping. The record thread's, at most every SAMPLE_PERIOD, also
    sets the telemetry's two ints: the cable netdev's received packets and
    the join thread's microseconds waiting for a CPU, since its last."""
    if not self._lock.acquire(blocking=False):
      return
    try:
      if not reply and self.tel_base is not None and time.monotonic() - self.tel_base['at'] < SAMPLE_PERIOD:
        return
      now = self._now({'join': join_tid, 'frame': frame_tid})
      self.prev, self.base = self.base, now
      if reply:
        self.reply_at = now['at']
        return
      base, self.tel_base = self.tel_base, now
      tel = {}
      if base is not None:
        if now['net'] and base['net']:
          rx = _delta(now['net'], base['net'], 'rx_packets')
          if rx is not None:
            tel['usb_rx_pkts'] = int(rx)
        j0, j1 = base['sched'].get('join'), now['sched'].get('join')
        if j0 and j1:
          tel['join_wait_us'] = int((j1[1] - j0[1]) // 1000)
      self.tel = tel
    except Exception:
      self.errors += 1
    finally:
      self._lock.release()

  def timeout_fields(self, why: str, error: str | None, client, thread: str, tid: int | None,
                     since_reply: float | None) -> dict | None:
    """The timeout line's fields, at most one per TIMEOUT_PERIOD, else None.
    Deltas are from the latest baseline (`base_age_ms` old); `since_reply_ms`
    is the time since the link's last answer."""
    try:
      t = time.monotonic()
      if t - self.logged_at < TIMEOUT_PERIOD:
        return None
      self.logged_at = t
      sock = getattr(getattr(client, 't', None), 'sock', None)
      now, base = self._now({thread: tid}), self.base or {}
      net, bnet = now['net'] or {}, base.get('net') or {}
      sched, bsched = now['sched'].get(thread), (base.get('sched') or {}).get(thread)
      sn, bsn = now['softnet'], base.get('softnet')
      prev = self.prev or {}
      rate = None
      if base.get('net') and prev.get('net') and base['at'] > prev['at']:
        rate = round(_delta(base['net'], prev['net'], 'rx_packets') / (base['at'] - prev['at']), 1)
      in_flight = waiting = None
      try:
        in_flight = len(getattr(client, '_in_flight', ()) or ())
        waiting = round(client.waiting_for() * 1e3, 1)
      except Exception:
        pass
      fields = {
        'why': why, 'error': (error or '')[:200], 'thread': thread, 'tid': tid, 'cpus': affinity(tid),
        'since_reply_ms': None if since_reply is None else round(since_reply * 1e3, 1),
        'base_age_ms': round((now['at'] - base['at']) * 1e3, 1) if base else None,
        'in_flight': in_flight, 'waiting_ms': waiting,
        'unread': unread(sock) if sock is not None else None, 'tcp': tcp_row(sock) if sock is not None else None,
        'ifname': self.ifname, 'rx_pkts_per_s_before': rate,
        'wait_ms': round((sched[1] - bsched[1]) / 1e6, 2) if sched and bsched else None,
        'run_ms': round((sched[0] - bsched[0]) / 1e6, 2) if sched and bsched else None,
        'softnet_dropped': sn[0] - bsn[0] if sn and bsn else None,
        'softnet_squeeze': sn[1] - bsn[1] if sn and bsn else None,
      }
      for name in COUNTERS:
        fields[name] = _delta(net, bnet, name) if bnet else None
      return fields
    except Exception:
      self.errors += 1
      return None

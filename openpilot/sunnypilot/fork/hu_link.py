"""
Fork: Elantra N head-unit body-signal poller + bidirectional CAN link (adurham/sunnypilot).

Why this exists
---------------
The comma 3X and the Elantra N head unit each see half of the car: openpilot has the powertrain bus (speed, RPM,
steering, acceleration), while the head unit's HSCAN service exposes body signals openpilot never sees (gear,
accelerator pedal, brake, doors, seatbelts, occupancy, climate, temperatures, lamps, tyre pressures, fuel/EV range,
~70 keys in all). A root bridge on the head unit (``elantra-n-hu/hu-link-bridge/Bridge.java``) serves that snapshot
as one JSON line on TCP 9099 for a ``GET\\n`` request. This module is the comma-side reader: poll the bridge and keep
the latest snapshot on disk for other fork code to read.

What it does
------------
* ``fetch_snapshot`` opens one TCP connection per poll (so every poll reconnects; no half-open socket is reused),
  sends ``GET\\n``, reads one JSON line and returns the JSON object. Connect and read share ``TIMEOUT_S``; a reply
  longer than ``MAX_REPLY_BYTES`` is refused rather than buffered without bound.
* ``HuLinkPoller.poll_once`` writes the snapshot to ``/data/hu-link.json`` with a tmp-file + ``os.replace`` (readers
  never see a half-written file) and appends one compact JSON line to ``/data/hu-link.log``:
  ``{"t":...,"ok":1,"ts":...,"GearPosition":...,"AccelPdlVal":...,"FuelLevel":...}``. A failed poll appends
  ``{"t":...,"ok":0,"err":...}`` once per distinct error (an outage does not grow the log at 1 Hz) and retries on
  the next interval.
* ``HuLinkPoller.run`` polls until stopped. Every fetch/write error is contained in ``poll_once`` (the loop never
  raises); importing the module opens no socket and touches no file.

Bidirectional CAN link (Elantra N HU, proven on the car 2026-12-30)
-------------------------------------------------------------------
The body-signal bridge is one direction only; two pure codecs + one card hook add the CAN side
(``research/hu-to-comma.md`` and ``research/carrier-batch2.md``):

* HU -> comma: ``decode_navi_hu`` decodes the 8-byte ``0x544 Navi_HU`` payload the head unit writes at 5 Hz on
  bus 0: byte 0 ``SpeedLim_Nav_Clu`` (0..255), byte 1 bits 0-2 ``frwInfo`` / bits 4-5 ``spdUnit``, bytes 2-3 low
  13 bits ``(countryCode << 3) | linkClass``, byte 4 bits 5-7 ``mapSource``, byte 3 bit 5/6 the DBC
  ``SpeedLim_Nav_General`` / ``SpeedLim_Nav_Cam`` flags.
* comma -> HU: ``encode_lca11_frame`` / ``build_lca11_run`` / ``build_lca11_message`` carry a 0..255 value and an
  optional status byte on the ``0x58b LCA11`` message's 3 spare bits (byte 7 bits 7:5, DBC bits 61-63). Bytes 0-6
  are copied verbatim from a fresh real 0x58b frame (byte 0 stays 0x11: CF_Lca_Stat=1, CF_Rcta_Stat=1, so the HU
  lamp-diag path sees no change) and byte 7 keeps the real low 5 bits. No checksum: framing is run-length 3-bit
  symbols — a MAGIC symbol 7 preamble run, three symbols (9 bits, ``c0 | c1 << 3 | c2 << 6``) per byte, a MAGIC
  separator run, three status symbols — each run 12 frames. ``decode_lca11_symbol`` / ``decode_lca11_message``
  drop the real 10-20 Hz frames (length-1 runs below the >= 3 run threshold), merge adjacent runs and recover the
  field sequence.
* ``HuLinkCanHook`` is the card-side glue: it observes 0x544 and real 0x58b frames in the card CAN list, keeps the
  latest decoded Navi_HU dict + the latest real 0x58b template, and — only when param ``HuLinkCan`` is ON — emits
  the symbol message through the fork's sendcan path (``can_send([(0x58b, payload, bus 0)])``): only 0x58b bus 0,
  at most one 8-byte frame per ``LCA11_FRAME_INTERVAL_S`` (8 ms), runs of 12 frames, idle gap between messages.
  OFF by default: the param is read lazily and any param error (missing key) means OFF; the hook never raises
  into card.

Defaults: host 192.168.86.33, port 9099, interval 1 s, snapshot /data/hu-link.json, log /data/hu-link.log.
Run: ``python3 -m openpilot.sunnypilot.fork.hu_link [host] [port] [interval] [--out PATH] [--log PATH] [--once]``
or ``python3 hu_link.py``. The poller takes no param; the CAN hook is inert unless ``HuLinkCan`` is set.
"""
import argparse
import json
import math
import os
import socket
import sys
import time

HOST = "192.168.86.33"
PORT = 9099
INTERVAL_S = 1.0
TIMEOUT_S = 2.0
SNAPSHOT_PATH = "/data/hu-link.json"
LOG_PATH = "/data/hu-link.log"
MAX_REPLY_BYTES = 65536
LOG_FIELDS = ("ts", "GearPosition", "AccelPdlVal", "FuelLevel")

REQUEST = b"GET\n"

# --- HU -> comma: 0x544 Navi_HU (research/hu-to-comma.md) ---
NAVI_HU_ADDR = 0x544
NAVI_HU_BUS = 0

# --- comma -> HU: 0x58b LCA11 spare-bit channel (research/carrier-batch2.md) ---
LCA11_ADDR = 0x58B
LCA11_BUS = 0
LCA11_DLC = 8
LCA11_BYTE0 = 0x11           # real CF_Lca_Stat=1 / CF_Rcta_Stat=1; must stay 0x11 (lamp-diag silent)
LCA11_SYMBOL_SHIFT = 5       # byte 7 bits 7:5 are the 3 spare bits (DBC bits 61-63)
LCA11_SYMBOL_MASK = 0x07
LCA11_LOW_MASK = 0x1F        # byte 7 bits 4:0 preserved from the real template
LCA11_MAGIC = 7              # 3-bit sync symbol (preamble/separator run)
LCA11_VALUE_MAX = 255        # value/status byte 0..255 -> 9-bit field (3 symbols)
LCA11_MIN_RUN = 3            # runs shorter than this are real 10-20 Hz interleaving and are dropped

# Framing / sender defaults: 12 frames per run at the card's ~100 Hz tick (8 ms min interval).
LCA11_RUN_FRAMES = 12        # ~120 ms per 3-bit symbol
LCA11_FRAME_INTERVAL_S = 0.008
LCA11_IDLE_S = 1.00          # quiet after a message before the next one

# Hook gates.
PARAM_ENABLE = "HuLinkCan"   # BOOL, default OFF (openpilot/common/params_keys.h)
PARAM_REFRESH_S = 1.0
TEMPLATE_TTL_S = 2.0         # no send without a real 0x58b seen this recently (ignition/bus alive)

# Status byte bits (comma -> HU status symbol).
STATUS_ALIVE = 0x01
STATUS_ENGAGED = 0x02
STATUS_LONG_ACTIVE = 0x04


def fetch_snapshot(host: str = HOST, port: int = PORT, timeout: float = TIMEOUT_S) -> dict:
  """One request/response: send ``GET\\n``, parse the single JSON line. Raises OSError/ValueError on failure."""
  with socket.create_connection((host, int(port)), timeout=timeout) as sock:
    sock.settimeout(timeout)
    sock.sendall(REQUEST)
    buf = bytearray()
    while not buf.endswith(b"\n"):
      chunk = sock.recv(4096)
      if not chunk:
        break
      buf.extend(chunk)
      if len(buf) > MAX_REPLY_BYTES:
        raise ValueError(f"reply exceeds {MAX_REPLY_BYTES} bytes")
  line = bytes(buf).split(b"\n", 1)[0].strip()
  if not line:
    raise ValueError("empty reply")
  snap = json.loads(line.decode("utf-8"))
  if not isinstance(snap, dict):
    raise ValueError(f"reply is not a JSON object ({type(snap).__name__})")
  return snap


def write_snapshot(path: str, snap: dict) -> None:
  """Atomic replace: write ``path.tmp`` beside the target, then ``os.replace`` it onto ``path``."""
  tmp = f"{path}.tmp"
  try:
    with open(tmp, "w", encoding="utf-8") as f:
      json.dump(snap, f, separators=(",", ":"), sort_keys=True)
    os.replace(tmp, path)
  except BaseException:
    try:
      os.remove(tmp)
    except OSError:
      pass
    raise


def compact_log_row(snap: dict, wall: float) -> dict:
  row = {"t": round(float(wall), 3), "ok": 1}
  for key in LOG_FIELDS:
    row[key] = snap.get(key)
  return row


def append_log_line(path: str, row: dict) -> None:
  with open(path, "a", encoding="utf-8") as f:
    f.write(json.dumps(row, separators=(",", ":")) + "\n")


# ---------------------------------------------------------------------------------------------------------------
# Pure codecs: HU -> comma 0x544 Navi_HU, comma -> HU 0x58b LCA11 spare-bit channel
# ---------------------------------------------------------------------------------------------------------------

def lca11_symbols(value: int) -> tuple[int, int, int]:
  """Split one 0..255 byte into its three 3-bit symbols: ``c0 | c1 << 3 | c2 << 6``."""
  if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= LCA11_VALUE_MAX:
    raise ValueError(f"value must be 0..{LCA11_VALUE_MAX}, got {value!r}")
  return value & LCA11_SYMBOL_MASK, (value >> 3) & LCA11_SYMBOL_MASK, (value >> 6) & LCA11_SYMBOL_MASK


def decode_navi_hu(data: bytes) -> dict:
  """Decode one 8-byte 0x544 Navi_HU payload into its SLIF fields (research/hu-to-comma.md).

  Byte 0 is ``SpeedLim_Nav_Clu`` (driver-visible speed limit 0..255); byte 1 bits 0-2 ``frwInfo``, bits 4-5
  ``spdUnit`` (bit 6 is a fixed MICOM 1); bytes 2-3 low 13 bits ``(countryCode << 3) | linkClass`` (byte 3 bit
  5/6 are the DBC ``SpeedLim_Nav_General`` / ``SpeedLim_Nav_Cam`` flags, so countryCode masks them out); byte 4
  bits 5-7 ``mapSource``. Raises ValueError on any payload that is not 8 bytes.
  """
  b = bytes(data)
  if len(b) != 8:
    raise ValueError(f"Navi_HU payload must be 8 bytes, got {len(b)}")
  slif = b[2] | ((b[3] & 0x1F) << 8)  # (countryCode << 3) | linkClass, 13 bits
  return {
    "SpeedLim_Nav_Clu": b[0],
    "SpeedLim_Nav_General": (b[3] >> 5) & 1,
    "SpeedLim_Nav_Cam": (b[3] >> 6) & 1,
    "frwInfo": b[1] & 0x07,
    "spdUnit": (b[1] >> 4) & 0x03,
    "countryCode": slif >> 3,
    "linkClass": slif & 0x07,
    "mapSource": (b[4] >> 5) & 0x07,
    "raw": b.hex(),
  }


def encode_lca11_frame(symbol: int, template: bytes) -> bytes:
  """Build one 8-byte 0x58b LCA11 payload carrying one 3-bit symbol in byte 7 bits 7:5.

  Bytes 0-6 are copied verbatim from the real bus-0 template (byte 0 stays its real value, 0x11);
  byte 7 keeps the template's low 5 bits and carries ``symbol`` in bits 7:5. Only 0..7 is accepted.
  """
  if isinstance(symbol, bool) or not isinstance(symbol, int) or not 0 <= symbol <= LCA11_SYMBOL_MASK:
    raise ValueError(f"symbol must be 0..{LCA11_SYMBOL_MASK}, got {symbol!r}")
  t = bytes(template)
  if len(t) != LCA11_DLC:
    raise ValueError(f"LCA11 template must be 8 bytes, got {len(t)}")
  d = bytearray(t)
  d[7] = (t[7] & LCA11_LOW_MASK) | ((symbol & LCA11_SYMBOL_MASK) << LCA11_SYMBOL_SHIFT)
  return bytes(d)


def decode_lca11_symbol(frame: bytes) -> int:
  """Extract the 3-bit symbol from one 8-byte 0x58b payload (byte 7 bits 7:5)."""
  b = bytes(frame)
  if len(b) != LCA11_DLC:
    raise ValueError(f"LCA11 payload must be 8 bytes, got {len(b)}")
  return (b[7] >> LCA11_SYMBOL_SHIFT) & LCA11_SYMBOL_MASK


def build_lca11_run(symbol: int, template: bytes, frames: int = LCA11_RUN_FRAMES) -> list[bytes]:
  """Payloads for one run of the same 3-bit symbol (``frames`` consecutive frames)."""
  if isinstance(frames, bool) or not isinstance(frames, int) or frames < 1:
    raise ValueError(f"frames must be >= 1, got {frames!r}")
  encode_lca11_frame(symbol, template)  # validate symbol/template before the loop
  return [encode_lca11_frame(symbol, template) for _ in range(frames)]


def build_lca11_message(value: int, template: bytes, status: int | None = None, *,
                        run_frames: int = LCA11_RUN_FRAMES) -> list[bytes]:
  """Frames for one message: ``[7][c0][c1][c2]`` (plus ``[7][s0][s1][s2]`` when ``status`` is given).

  Each entry is a run of ``run_frames`` frames carrying one 3-bit symbol; the preamble and the
  value/status separator are ``LCA11_MAGIC`` (7). ``value`` and ``status`` are 0..255 bytes split
  into three symbols each (``c0 | c1 << 3 | c2 << 6``). No checksum: the only bits changed from
  the real 0x58b template are byte 7 bits 7:5.
  """
  t = bytes(template)
  if len(t) != LCA11_DLC:
    raise ValueError(f"LCA11 template must be 8 bytes, got {len(t)}")
  if isinstance(run_frames, bool) or not isinstance(run_frames, int) or run_frames < 1:
    raise ValueError(f"run_frames must be >= 1, got {run_frames!r}")
  lca11_symbols(value)
  if status is not None:
    lca11_symbols(status)

  def run(sym: int) -> list[bytes]:
    return [encode_lca11_frame(sym, t) for _ in range(run_frames)]

  frames = run(LCA11_MAGIC)
  for sym in lca11_symbols(value):
    frames += run(sym)
  if status is not None:
    frames += run(LCA11_MAGIC)
    for sym in lca11_symbols(status):
      frames += run(sym)
  return frames


def decode_lca11_message(payloads, min_run: int = LCA11_MIN_RUN, run_frames: int = LCA11_RUN_FRAMES):
  """Decode one value+status message from a mixed 0x58b payload stream -> ``(value, status)`` or None.

  ``payloads`` is an iterable of 8-byte frames (or ``(t, frame)`` pairs). Real 10-20 Hz 0x58b
  frames appear as short runs (1-2 symbols) and are dropped by ``min_run``; same-symbol runs
  split by those interleaved frames are merged again. Each field is a run of ``run_frames``
  symbols, so a merged run of ``n`` frames yields ``max(1, round(n / run_frames))`` fields. Scans
  the field sequence for MAGIC, c0, c1, c2, MAGIC, s0, s1, s2 and returns ``(value, status)``.
  """
  symbols = []
  for item in payloads or ():
    if isinstance(item, (tuple, list)) and len(item) == 2:
      item = item[1]
    try:
      symbols.append(decode_lca11_symbol(item))
    except (TypeError, ValueError):
      continue
  if not symbols:
    return None
  runs: list[list[int]] = []
  for sym in symbols:
    if runs and runs[-1][0] == sym:
      runs[-1][1] += 1
    else:
      runs.append([sym, 1])
  merged: list[tuple[int, int]] = []
  for sym, n in runs:
    if n < min_run:
      continue
    if merged and merged[-1][0] == sym:
      merged[-1] = (sym, merged[-1][1] + n)
    else:
      merged.append((sym, n))
  fields: list[int] = []
  for sym, n in merged:
    fields.extend([sym] * max(1, int(round(n / run_frames))))
  for i in range(len(fields) - 7):
    if fields[i] != LCA11_MAGIC or fields[i + 4] != LCA11_MAGIC:
      continue
    c0, c1, c2 = fields[i + 1:i + 4]
    s0, s1, s2 = fields[i + 5:i + 8]
    value = c0 | (c1 << 3) | (c2 << 6)
    status = s0 | (s1 << 3) | (s2 << 6)
    if value <= LCA11_VALUE_MAX and status <= LCA11_VALUE_MAX:
      return value, status
  return None


def status_byte(*, enabled: bool = False, long_active: bool = False) -> int:
  """Comma status byte: bit 0 comma alive, bit 1 openpilot engaged, bit 2 longitudinal active."""
  return STATUS_ALIVE | (STATUS_ENGAGED if enabled else 0) | (STATUS_LONG_ACTIVE if long_active else 0)


def speed_code(v_ego) -> int:
  """vEgo (m/s) -> 0..255 km/h value code (rounded, clamped; non-finite -> 0)."""
  try:
    v = float(v_ego)
  except (TypeError, ValueError):
    return 0
  if not math.isfinite(v):
    return 0
  return max(0, min(LCA11_VALUE_MAX, int(round(v * 3.6))))


def _iter_can_frames(can_list):
  """Yield ``(address, dat, src)`` from card's can_list ``[(nanos, [(addr, dat, src), ...]), ...]`` or a flat list."""
  if not can_list:
    return
  for item in can_list:
    try:
      if len(item) == 3 and isinstance(item[0], int):
        yield item[0], item[1], item[2]
      elif len(item) == 2 and isinstance(item[1], (list, tuple)):
        for frame in item[1]:
          if len(frame) == 3:
            yield frame[0], frame[1], frame[2]
    except Exception:
      continue


class HuLinkCanHook:
  """Card-side glue for the HU CAN link: 0x544 in -> state, 0x58b LCA11 symbol message out (off unless ``HuLinkCan``).

  ``observe(can_list, now)`` always runs and keeps ``navi_hu`` (latest decoded 0x544 dict, timestamp, count) and
  ``lca11_template`` (latest real bus-0 0x58b payload used as the sender template). ``step`` adds the sender: when
  the param is ON, a fresh template exists and ``can_send`` is set, it emits one 8-byte 0x58b bus-0 frame per call
  at most every ``LCA11_FRAME_INTERVAL_S`` (8 ms) — a MAGIC preamble run, three value symbol runs, a MAGIC
  separator run, three status symbol runs, then an idle gap before the next message. Every path is contained:
  this hook never raises into card.
  """

  def __init__(self, params=None, can_send=None, param_key: str = PARAM_ENABLE, clock=None,
               param_refresh_s: float = PARAM_REFRESH_S, template_ttl_s: float = TEMPLATE_TTL_S):
    self.params = params
    self.can_send = can_send
    self.param_key = param_key
    self._clock = clock if clock is not None else time.monotonic
    self.param_refresh_s = float(param_refresh_s)
    self.template_ttl_s = float(template_ttl_s)
    # observed state
    self.navi_hu: dict | None = None
    self.navi_hu_ts: float | None = None
    self.navi_hu_frames = 0
    self.lca11_template: bytes | None = None
    self.lca11_ts: float | None = None
    self.lca11_frames = 0
    # sender state
    self.value = 0
    self.status = STATUS_ALIVE
    self.enabled = False
    self.sent = 0
    self.last_err: str | None = None
    self._next_param_read: float | None = None
    self._runs: list[list] = []
    self._run_i = 0
    self._frame_i = 0
    self._next_send_t: float | None = None
    self._idle_until: float | None = None

  def snapshot(self) -> dict:
    """JSON-friendly CAN-side state (latest decoded 0x544 + counters + sender status)."""
    return {
      "navi_hu": self.navi_hu,
      "navi_hu_ts": self.navi_hu_ts,
      "navi_hu_frames": self.navi_hu_frames,
      "lca11_frames": self.lca11_frames,
      "lca11_ts": self.lca11_ts,
      "enabled": self.enabled,
      "value": self.value,
      "status": self.status,
      "sent": self.sent,
    }

  def observe(self, can_list, now: float) -> None:
    """Decode 0x544 Navi_HU (bus 0) into ``navi_hu`` and keep the latest real 0x58b frame as the TX template."""
    for address, dat, src in _iter_can_frames(can_list):
      try:
        if src != 0:  # only the real bus-0 stream; ignore panda TX echoes (128) and bus-2 mirrors (130)
          continue
        data = bytes(dat)
        if len(data) != 8:
          continue
        if address == NAVI_HU_ADDR:
          self.navi_hu = decode_navi_hu(data)
          self.navi_hu_ts = now
          self.navi_hu_frames += 1
        elif address == LCA11_ADDR:
          self.lca11_template = data
          self.lca11_ts = now
          self.lca11_frames += 1
      except Exception:
        continue

  def _refresh_enabled(self, now: float) -> None:
    if self._next_param_read is not None and now < self._next_param_read:
      return
    self._next_param_read = now + self.param_refresh_s
    if self.params is None:
      self.enabled = False
      return
    try:
      if self.param_key == PARAM_ENABLE:
        # literal = PARAM_ENABLE, kept visible to check_param_reachability key-lint
        self.enabled = bool(self.params.get_bool("HuLinkCan"))
      else:
        self.enabled = bool(self.params.get_bool(self.param_key))
    except Exception:  # missing key / param backend error -> OFF
      self.enabled = False

  def _clear_message(self) -> None:
    self._runs = []
    self._run_i = 0
    self._frame_i = 0
    self._next_send_t = None

  def _start_message(self, now: float) -> None:
    self._runs = [[LCA11_MAGIC] * LCA11_RUN_FRAMES]
    for sym in lca11_symbols(self.value):
      self._runs.append([sym] * LCA11_RUN_FRAMES)
    if self.status is not None:
      self._runs.append([LCA11_MAGIC] * LCA11_RUN_FRAMES)
      for sym in lca11_symbols(self.status):
        self._runs.append([sym] * LCA11_RUN_FRAMES)
    self._run_i = 0
    self._frame_i = 0
    self._next_send_t = now

  def step(self, can_list, now: float | None = None, *, value=None, status=None) -> None:
    """Observe this card frame's CAN and (when enabled) send at most one 0x58b LCA11 frame. Never raises."""
    try:
      if now is None:
        now = self._clock()
      now = float(now)
      if value is not None:
        self.value = max(0, min(LCA11_VALUE_MAX, int(value)))
      if status is not None:
        self.status = max(0, min(LCA11_VALUE_MAX, int(status)))
      if can_list is not None:
        self.observe(can_list, now)
      self._refresh_enabled(now)
      if not self.enabled:
        self._clear_message()
        self._idle_until = None
        return
      if self.can_send is None:
        return
      if self.lca11_template is None or self.lca11_ts is None or (now - self.lca11_ts) > self.template_ttl_s:
        self._clear_message()
        return
      if not self._runs:
        if self._idle_until is not None and now < self._idle_until:
          return
        self._start_message(now)
      if self._next_send_t is not None and now < self._next_send_t:
        return

      symbol = self._runs[self._run_i][self._frame_i]
      template = self.lca11_template
      frame = encode_lca11_frame(symbol, template)
      self.can_send([(LCA11_ADDR, frame, LCA11_BUS)])
      self.sent += 1
      self.last_err = None
      self._next_send_t = now + LCA11_FRAME_INTERVAL_S
      self._frame_i += 1
      if self._frame_i >= len(self._runs[self._run_i]):
        self._frame_i = 0
        self._run_i += 1
        if self._run_i >= len(self._runs):
          self._runs = []
          self._run_i = 0
          self._idle_until = now + LCA11_IDLE_S
    except Exception as e:
      self.last_err = f"{type(e).__name__}: {e}"
      self._clear_message()
      self._idle_until = float(now) + LCA11_IDLE_S if isinstance(now, (int, float)) else None


class HuLinkPoller:
  """Polls the head-unit bridge on an interval. Every failure is logged and retried; nothing here raises."""

  def __init__(self, host: str = HOST, port: int = PORT, interval: float = INTERVAL_S, timeout: float = TIMEOUT_S,
               snapshot_path: str = SNAPSHOT_PATH, log_path: str = LOG_PATH, fetch=None, now=None, sleep=None):
    self.host = host
    self.port = int(port)
    self.interval = float(interval)
    self.timeout = float(timeout)
    self.snapshot_path = snapshot_path
    self.log_path = log_path
    self._fetch = fetch if fetch is not None else fetch_snapshot
    self._now = now if now is not None else time.time
    self._sleep = sleep if sleep is not None else time.sleep
    self.last_err: str | None = None
    self.ok = False
    self.polls = 0

  def _error(self, msg: str) -> None:
    self.ok = False
    if msg == self.last_err:
      return
    self.last_err = msg
    try:
      append_log_line(self.log_path, {"t": round(float(self._now()), 3), "ok": 0, "err": msg})
    except Exception:  # a broken log path must not kill the poller
      pass

  def poll_once(self) -> bool:
    """Fetch one snapshot, write it, append the compact log line. Returns True on success; never raises."""
    self.polls += 1
    try:
      snap = self._fetch(self.host, self.port, self.timeout)
    except Exception as e:
      self._error(f"{type(e).__name__}: {e}")
      return False
    try:
      write_snapshot(self.snapshot_path, snap)
      append_log_line(self.log_path, compact_log_row(snap, self._now()))
    except Exception as e:
      self._error(f"write failed: {type(e).__name__}: {e}")
      return False
    self.last_err = None
    self.ok = True
    return True

  def run(self, max_polls: int | None = None) -> None:
    done = 0
    while max_polls is None or done < max_polls:
      self.poll_once()
      done += 1
      if max_polls is not None and done >= max_polls:
        break
      self._sleep(self.interval)


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description="Poll the Elantra N head-unit body-signal bridge.")
  parser.add_argument("host", nargs="?", default=HOST)
  parser.add_argument("port", nargs="?", type=int, default=PORT)
  parser.add_argument("interval", nargs="?", type=float, default=INTERVAL_S)
  parser.add_argument("--out", default=SNAPSHOT_PATH, help="snapshot path (atomic replace)")
  parser.add_argument("--log", default=LOG_PATH, help="append-only compact log path")
  parser.add_argument("--once", action="store_true", help="poll once and exit (status 1 on failure)")
  args = parser.parse_args(argv)
  poller = HuLinkPoller(host=args.host, port=args.port, interval=args.interval,
                        snapshot_path=args.out, log_path=args.log)
  if args.once:
    return 0 if poller.poll_once() else 1
  try:
    poller.run()
  except KeyboardInterrupt:
    pass
  return 0


if __name__ == "__main__":
  sys.exit(main())

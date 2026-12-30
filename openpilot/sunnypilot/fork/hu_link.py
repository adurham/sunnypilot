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
(``research/hu-to-comma.md`` and ``research/c2h-link-design.md``):

* HU -> comma: ``decode_navi_hu`` decodes the 8-byte ``0x544 Navi_HU`` payload the head unit writes at 5 Hz on
  bus 0: byte 0 ``SpeedLim_Nav_Clu`` (0..255), byte 1 bits 0-2 ``frwInfo`` / bits 4-5 ``spdUnit``, bytes 2-3 low
  13 bits ``(countryCode << 3) | linkClass``, byte 4 bits 5-7 ``mapSource``, byte 3 bit 5/6 the DBC
  ``SpeedLim_Nav_General`` / ``SpeedLim_Nav_Cam`` flags.
* comma -> HU: ``encode_yrs12_frame`` / ``build_band_burst`` / ``build_band_message`` encode an integer 0..255 and
  an optional status byte onto the ``0x140 YRS12`` reserved band: symbol ``k`` -> raw ``56305 + 32*k``
  (3.000..4.040 g, 256 codes), magic sync -> raw 65535, MAGIC burst then symbol burst, valid CRC8/J1850 +
  counter nibble. ``decode_band_g`` / ``decode_band_samples`` are the matching bridge-side decoder for
  ``LongAccelVal`` (int 0..255, ``BAND_MAGIC`` or None for real/out-of-band samples; majority needs >= 2 samples).
* ``HuLinkCanHook`` is the card-side glue: it observes 0x544 and real 0x140 frames in the card CAN list, keeps the
  latest decoded Navi_HU dict + the latest real 0x140 template, and — only when param ``HuLinkCan`` is ON — emits
  the band message through the fork's sendcan path (``can_send([(0x140, payload, bus 0)])``): only 0x140 bus 0,
  only reserved-band/magic symbols, at most one 8-byte frame per ``BAND_FRAME_INTERVAL_S`` (8 ms), a MAGIC+value
  burst then a MAGIC+status burst separated by a release gap. OFF by default: the param is read lazily and any
  param error (missing key) means OFF; the hook never raises into card.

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

# --- comma -> HU: 0x140 YRS12 reserved-band channel (research/c2h-link-design.md) ---
YRS12_ADDR = 0x140
YRS12_BUS = 0
YRS12_DLC = 8
YRS12_GAIN = 0.000127465
YRS12_OFFSET = 4.17677312
BAND_RAW0 = 56305            # code 0 -> 3.0001 g; 32 raw LSB per code (step 0.00407888 g)
BAND_STEP = 32
BAND_MAX_CODE = 255          # raw 56305..64465 (3.000..4.040 g)
BAND_MAGIC_RAW = 65535       # 4.1766 g sync symbol, above the data band
BAND_MAGIC = "MAGIC"         # decode_band_g sentinel for the magic symbol
BAND_G0 = BAND_RAW0 * YRS12_GAIN - YRS12_OFFSET
BAND_STEP_G = BAND_STEP * YRS12_GAIN
BAND_MAGIC_G = BAND_MAGIC_RAW * YRS12_GAIN - YRS12_OFFSET
BAND_TOL_G = 0.0018
BAND_MAGIC_TOL_G = 0.0015

# Framing / sender defaults proven in c2h_send.py (200 ms magic + 500 ms value at ~100 Hz, 8 ms period).
BAND_FRAME_INTERVAL_S = 0.008
BAND_SYNC_S = 0.20
BAND_DATA_S = 0.50
BAND_SYNC_FRAMES = 20        # ~0.20 s at the card's 100 Hz tick (8 ms min interval)
BAND_DATA_FRAMES = 50        # ~0.50 s at the card's 100 Hz tick
BAND_GAP_S = 0.30            # release between the value and status bursts
BAND_IDLE_S = 1.00           # release after a message before the next one

# Hook gates.
PARAM_ENABLE = "HuLinkCan"   # BOOL, default OFF (openpilot/common/params_keys.h)
PARAM_REFRESH_S = 1.0
TEMPLATE_TTL_S = 2.0         # no send without a real 0x140 seen this recently (ignition/ACU alive)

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
# Pure codecs: HU -> comma 0x544 Navi_HU, comma -> HU 0x140 YRS12 band channel
# ---------------------------------------------------------------------------------------------------------------

def hyundai_checksum(data: bytes) -> int:
  """CRC8/J1850 (poly 0x1D, init 0xFD, xor-out 0xDF) over bytes 0-6, stored in byte 7 (opendbc hyundaican)."""
  c = 0xFD ^ 0xDF
  for b in bytes(data):
    c ^= b
    for _ in range(8):
      c = ((c << 1) ^ 0x1D) & 0xFF if c & 0x80 else (c << 1) & 0xFF
  return c ^ 0xDF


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


def raw_to_g(raw: int) -> float:
  """YRS12 raw 16-bit value -> LongAccelVal g (raw * 0.000127465 - 4.17677312)."""
  return raw * YRS12_GAIN - YRS12_OFFSET


def code_to_raw(code: int) -> int:
  """Reserved-band symbol 0..255 -> raw 56305 + 32*code. Anything else raises ValueError."""
  if isinstance(code, bool) or not isinstance(code, int) or not 0 <= code <= BAND_MAX_CODE:
    raise ValueError(f"band code out of range 0..{BAND_MAX_CODE}: {code!r}")
  return BAND_RAW0 + code * BAND_STEP


def raw_for_symbol(symbol) -> int:
  """Band code 0..255 or ``BAND_MAGIC`` -> YRS12 raw. Only the reserved band / magic is accepted."""
  if symbol == BAND_MAGIC:
    return BAND_MAGIC_RAW
  if isinstance(symbol, bool) or not isinstance(symbol, int) or not 0 <= symbol <= BAND_MAX_CODE:
    raise ValueError(f"symbol must be a band code 0..{BAND_MAX_CODE} or {BAND_MAGIC!r}: {symbol!r}")
  return BAND_RAW0 + symbol * BAND_STEP


def decode_band_g(g):
  """Bridge ``LongAccelVal`` float -> int 0..255, ``BAND_MAGIC``, or None (real / out-of-band / invalid)."""
  if g is None or isinstance(g, bool):
    return None
  try:
    g = float(g)
  except (TypeError, ValueError):
    return None
  if not math.isfinite(g):
    return None
  if abs(g - BAND_MAGIC_G) <= BAND_MAGIC_TOL_G:
    return BAND_MAGIC
  k = int(round((g - BAND_G0) / BAND_STEP_G))
  if 0 <= k <= BAND_MAX_CODE and abs(g - (BAND_G0 + k * BAND_STEP_G)) <= BAND_TOL_G:
    return k
  return None


def decode_band_samples(samples, min_samples: int = 2):
  """Decode one burst window of bridge samples -> ``(value, n_value, n_magic, n_total)``.

  ``samples`` is an iterable of LongAccelVal values (or ``(t, value)`` pairs); real/out-of-band samples are
  ignored. ``value`` is the majority integer symbol only when it appears at least ``min_samples`` times (>= 2
  rejects a one-off transient), else None. Magic samples are counted separately (sync / channel-alive marker).
  """
  counts: dict[int, int] = {}
  n_magic = 0
  n_total = 0
  for item in samples:
    if isinstance(item, (tuple, list)) and len(item) == 2:
      item = item[1]
    d = decode_band_g(item)
    if d is None:
      continue
    n_total += 1
    if d == BAND_MAGIC:
      n_magic += 1
    else:
      counts[d] = counts.get(d, 0) + 1
  if not counts:
    return None, 0, n_magic, n_total
  value = min(counts, key=lambda k: (-counts[k], k))  # majority, lowest code on a tie
  n_value = counts[value]
  if n_value < min_samples:
    return None, n_value, n_magic, n_total
  return value, n_value, n_magic, n_total


def encode_yrs12_frame(symbol, template: bytes, counter: int, tag: bool = False) -> bytes:
  """Build one 8-byte 0x140 YRS12 payload carrying a reserved-band symbol (or magic).

  * ``symbol``: band code 0..255 or ``BAND_MAGIC``; every other raw is refused (only the reserved band).
  * ``template``: 8-byte real ACU 0x140 frame; bytes 2-5 are preserved so the frame looks like the ACU's
    (with ``tag=True``: byte 2 = 0x00, byte 5 = 0xA5, byte 6 high nibble = 0xE, the proven wire tag that the HU
    parser ignores).
  * ``counter``: 4-bit CR_Yrs_MsgCnt2 (byte 6 low nibble).
  * byte 7 = CRC8/J1850 over bytes 0-6.
  """
  if isinstance(counter, bool) or not isinstance(counter, int) or not 0 <= counter <= 0xF:
    raise ValueError(f"counter must be 0..15, got {counter!r}")
  t = bytes(template)
  if len(t) != YRS12_DLC:
    raise ValueError(f"YRS12 template must be 8 bytes, got {len(t)}")
  raw = raw_for_symbol(symbol)
  d = bytearray(t)
  d[0] = raw & 0xFF
  d[1] = (raw >> 8) & 0xFF
  if tag:
    d[2] = 0x00
    d[5] = 0xA5
    hi = 0xE0
  else:
    hi = t[6] & 0xF0
  d[6] = (hi | counter) & 0xFF
  d[7] = hyundai_checksum(bytes(d[:7]))
  return bytes(d)


def build_band_burst(symbol, template: bytes, sync_frames: int = BAND_SYNC_FRAMES,
                     data_frames: int = BAND_DATA_FRAMES, tag: bool = False,
                     start_counter: int | None = None) -> list[bytes]:
  """Payloads for one framed symbol: MAGIC sync burst then symbol burst, counters +1 mod 16 per frame.

  ``start_counter`` defaults to the template's counter nibble + 1 (what the ACU would send next).
  """
  t = bytes(template)
  if len(t) != YRS12_DLC:
    raise ValueError(f"YRS12 template must be 8 bytes, got {len(t)}")
  if sync_frames < 0 or data_frames < 1:
    raise ValueError(f"need sync_frames >= 0 and data_frames >= 1, got {sync_frames}/{data_frames}")
  c = ((t[6] & 0x0F) + 1) & 0x0F if start_counter is None else start_counter
  if isinstance(c, bool) or not isinstance(c, int) or not 0 <= c <= 0xF:
    raise ValueError(f"start_counter must be 0..15, got {c!r}")
  frames = []
  for _ in range(sync_frames):
    frames.append(encode_yrs12_frame(BAND_MAGIC, t, c, tag=tag))
    c = (c + 1) & 0x0F
  for _ in range(data_frames):
    frames.append(encode_yrs12_frame(symbol, t, c, tag=tag))
    c = (c + 1) & 0x0F
  return frames


def build_band_message(value: int, template: bytes, status: int | None = None, *,
                       sync_frames: int = BAND_SYNC_FRAMES, data_frames: int = BAND_DATA_FRAMES,
                       tag: bool = False, start_counter: int | None = None) -> list[list[bytes]]:
  """Frames for one message: ``[value burst]`` or ``[value burst, status burst]``.

  Each burst is a MAGIC sync burst followed by the symbol burst; counters continue across bursts. Only
  integer band codes 0..255 are accepted for ``value`` / ``status`` (magic is reserved for sync).
  """
  code_to_raw(value)
  if status is not None:
    code_to_raw(status)
  t = bytes(template)
  if len(t) != YRS12_DLC:
    raise ValueError(f"YRS12 template must be 8 bytes, got {len(t)}")
  c = ((t[6] & 0x0F) + 1) & 0x0F if start_counter is None else start_counter
  if isinstance(c, bool) or not isinstance(c, int) or not 0 <= c <= 0xF:
    raise ValueError(f"start_counter must be 0..15, got {c!r}")
  value_frames = build_band_burst(value, t, sync_frames, data_frames, tag=tag, start_counter=c)
  bursts = [value_frames]
  c = (c + len(value_frames)) & 0x0F
  if status is not None:
    bursts.append(build_band_burst(status, t, sync_frames, data_frames, tag=tag, start_counter=c))
  return bursts


def status_byte(*, enabled: bool = False, long_active: bool = False) -> int:
  """Comma status byte: bit 0 comma alive, bit 1 openpilot engaged, bit 2 longitudinal active."""
  return STATUS_ALIVE | (STATUS_ENGAGED if enabled else 0) | (STATUS_LONG_ACTIVE if long_active else 0)


def speed_code(v_ego) -> int:
  """vEgo (m/s) -> 0..255 km/h band code (rounded, clamped; non-finite -> 0)."""
  try:
    v = float(v_ego)
  except (TypeError, ValueError):
    return 0
  if not math.isfinite(v):
    return 0
  return max(0, min(BAND_MAX_CODE, int(round(v * 3.6))))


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
  """Card-side glue for the HU CAN link: 0x544 in -> state, 0x140 band message out (off unless ``HuLinkCan``).

  ``observe(can_list, now)`` always runs and keeps ``navi_hu`` (latest decoded 0x544 dict, timestamp, count) and
  ``yrs12_template`` (latest real bus-0 0x140 payload used as the sender template). ``step`` adds the sender: when
  the param is ON, a fresh template exists and ``can_send`` is set, it emits one 8-byte 0x140 bus-0 frame per call
  at most every ``BAND_FRAME_INTERVAL_S`` — MAGIC+value burst, release gap, MAGIC+status burst, release gap +
  idle — then repeats. Every message starts its counter at the template's counter nibble + 1 (what the ACU would
  send next) and increments it +1 mod 16 per frame, so each burst follows the real stream's counter. Every path is
  contained: this hook never raises into card.
  """

  def __init__(self, params=None, can_send=None, param_key: str = PARAM_ENABLE, clock=None,
               param_refresh_s: float = PARAM_REFRESH_S, template_ttl_s: float = TEMPLATE_TTL_S, tag: bool = False):
    self.params = params
    self.can_send = can_send
    self.param_key = param_key
    self._clock = clock if clock is not None else time.monotonic
    self.param_refresh_s = float(param_refresh_s)
    self.template_ttl_s = float(template_ttl_s)
    self.tag = bool(tag)
    # observed state
    self.navi_hu: dict | None = None
    self.navi_hu_ts: float | None = None
    self.navi_hu_frames = 0
    self.yrs12_template: bytes | None = None
    self.yrs12_ts: float | None = None
    self.yrs12_frames = 0
    # sender state
    self.value = 0
    self.status = STATUS_ALIVE
    self.enabled = False
    self.sent = 0
    self.last_err: str | None = None
    self._next_param_read: float | None = None
    self._bursts: list[list] = []
    self._burst_i = 0
    self._frame_i = 0
    self._next_send_t: float | None = None
    self._gap_until: float | None = None
    self._idle_until: float | None = None
    self._tx_counter = 0

  def snapshot(self) -> dict:
    """JSON-friendly CAN-side state (latest decoded 0x544 + counters + sender status)."""
    return {
      "navi_hu": self.navi_hu,
      "navi_hu_ts": self.navi_hu_ts,
      "navi_hu_frames": self.navi_hu_frames,
      "yrs12_frames": self.yrs12_frames,
      "yrs12_ts": self.yrs12_ts,
      "enabled": self.enabled,
      "value": self.value,
      "status": self.status,
      "sent": self.sent,
    }

  def observe(self, can_list, now: float) -> None:
    """Decode 0x544 Navi_HU (bus 0) into ``navi_hu`` and keep the latest real 0x140 frame as the TX template."""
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
        elif address == YRS12_ADDR:
          self.yrs12_template = data
          self.yrs12_ts = now
          self.yrs12_frames += 1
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
    self._bursts = []
    self._burst_i = 0
    self._frame_i = 0
    self._next_send_t = None
    self._gap_until = None

  def _start_message(self, now: float) -> None:
    # Re-sync the outgoing counter to the template's counter nibble + 1 (build_band_burst's documented rule, what
    # the ACU would send next) at every message start: after the idle gap, after an OFF/ON toggle and after a
    # stale-template restart, instead of free-running from the first-ever send.
    template = self.yrs12_template
    self._tx_counter = ((template[6] & 0x0F) + 1) & 0x0F if template is not None else 0
    self._bursts = [[BAND_MAGIC] * BAND_SYNC_FRAMES + [self.value] * BAND_DATA_FRAMES]
    if self.status is not None:
      self._bursts.append([BAND_MAGIC] * BAND_SYNC_FRAMES + [self.status] * BAND_DATA_FRAMES)
    self._burst_i = 0
    self._frame_i = 0
    self._next_send_t = now
    self._gap_until = None

  def step(self, can_list, now: float | None = None, *, value=None, status=None) -> None:
    """Observe this card frame's CAN and (when enabled) send at most one 0x140 band frame. Never raises."""
    try:
      if now is None:
        now = self._clock()
      now = float(now)
      if value is not None:
        self.value = max(0, min(BAND_MAX_CODE, int(value)))
      if status is not None:
        self.status = max(0, min(BAND_MAX_CODE, int(status)))
      if can_list is not None:
        self.observe(can_list, now)
      self._refresh_enabled(now)
      if not self.enabled:
        self._clear_message()
        self._idle_until = None
        return
      if self.can_send is None:
        return
      if self.yrs12_template is None or self.yrs12_ts is None or (now - self.yrs12_ts) > self.template_ttl_s:
        self._clear_message()
        return
      if not self._bursts:
        if self._idle_until is not None and now < self._idle_until:
          return
        self._start_message(now)
      if self._gap_until is not None and now < self._gap_until:
        return
      if self._next_send_t is not None and now < self._next_send_t:
        return

      symbol = self._bursts[self._burst_i][self._frame_i]
      template = self.yrs12_template
      frame = encode_yrs12_frame(symbol, template, self._tx_counter, tag=self.tag)
      self.can_send([(YRS12_ADDR, frame, YRS12_BUS)])
      self.sent += 1
      self.last_err = None
      self._tx_counter = (self._tx_counter + 1) & 0x0F
      self._next_send_t = now + BAND_FRAME_INTERVAL_S
      self._frame_i += 1
      if self._frame_i >= len(self._bursts[self._burst_i]):
        self._frame_i = 0
        self._burst_i += 1
        if self._burst_i >= len(self._bursts):
          self._bursts = []
          self._burst_i = 0
          self._gap_until = None
          self._idle_until = now + BAND_GAP_S + BAND_IDLE_S
        else:
          self._gap_until = now + BAND_GAP_S
    except Exception as e:
      self.last_err = f"{type(e).__name__}: {e}"
      self._clear_message()
      self._idle_until = float(now) + BAND_IDLE_S if isinstance(now, (int, float)) else None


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

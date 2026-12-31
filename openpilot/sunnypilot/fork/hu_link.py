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
* comma -> HU: ``encode_lca11_frame`` / ``build_lca11_run`` / ``build_lca11_message`` carry a 0..255 value and a
  1..7 status on the ``0x58b LCA11`` message's 3 spare bits (byte 7 bits 7:5, DBC bits 61-63). Bytes 0-6
  are copied verbatim from a fresh real 0x58b frame (byte 0 stays 0x11: CF_Lca_Stat=1, CF_Rcta_Stat=1, so the HU
  lamp-diag path sees no change) and byte 7 keeps the real low 5 bits. No CAN CRC of its own: the 3-bit alphabet is
  base-7 — symbol 7 is a separator, digits 0..6 are data — and v3 adds a mod-7 check digit. The HU reads the fn 0x40 (0x58b) stream at only
  11.43 Hz (87.5 ms/sample), so every symbol is held for ``LCA11_SLOT_S`` (0.45 s ≈ 5 samples, above the
  decoder's >= 3 sample run threshold). Protocol v3 message = 11 time slots
  ``[7][7][d0][7][d1][7][d2][7][s][7][c]``: the DOUBLE separator at the message boundary is the start marker
  (~0.9 s ≈ 10 samples vs ~5 samples for every other separator), ``value = d0 + 7*d1 + 49*d2`` (0..255),
  ``status = s + 1`` (s = status-1 in 0..6, status_byte() is always 1..7), and ``c = (d0 + d1 + d2 + s) % 7``
  is a check digit that rejects any single corrupted/misaligned digit. The separator before every digit also
  stops adjacent equal digits from merging (value 0 / status 1 decodes where the v1 9-bit framing could not)
  and keeps digit 7 out of the data (v1's c0=7 == MAGIC collision). ``decode_lca11_symbol`` /
  ``decode_lca11_message`` drop runs shorter than 3 samples (real 10-20 Hz frames / sampler glitches, without
  breaking a same-symbol run), re-arm only on a long separator run (``LCA11_LONG_SEP_MIN`` samples), then
  collect the next 5 digits (each after a separator), requiring value <= 255 and the check digit to match.
* ``HuLinkCanHook`` is the card-side glue: it observes 0x544 and real 0x58b frames in the card CAN list, keeps the
  latest decoded Navi_HU dict + the latest real 0x58b template, and — only when param ``HuLinkCan`` is ON — emits
  the symbol message through the fork's sendcan path (``can_send([(0x58b, payload, bus 0)])``): only 0x58b bus 0,
  at most one 8-byte frame per ``LCA11_FRAME_INTERVAL_S`` (8 ms) at the card's ~48-50 Hz hook rate, each of
  the 11 slots held ``LCA11_SLOT_S`` (0.45 s), the message repeated continuously (~4.95 s cycle, value/status
  latched at each message start). TX happens ONLY within ``LCA11_QUIET_WINDOW_S`` (22 ms) after a real 0x58b frame
  arrived: continuous 100 Hz TX collided with the real ~20 Hz LCA11 transmitter (CAN error frames -> pedal
  interceptor FAULT_SCE / FCA11 unavailable; real LCA11 starved -> canError "Unknown Vehicle Variant").
  OFF by default: the param is read lazily and any param error (missing key) means OFF;
  the hook never raises into card.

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
LCA11_SEPARATOR = 7          # symbol 7 is the separator run; digits are 0..6 (base-7 alphabet)
LCA11_DIGIT_MAX = 6
LCA11_VALUE_MAX = 255        # value 0..255 -> 3 base-7 digits (d0 + 7*d1 + 49*d2)
LCA11_STATUS_MIN = 1         # status_byte() sets the ALIVE bit: status is always 1..7
LCA11_STATUS_MAX = 7
LCA11_VALUE_DIGITS = 3
LCA11_STATUS_DIGITS = 1      # v3: status-1 packed in one base-7 digit (0..6)
LCA11_CHECK_DIGITS = 1       # v3: check digit (d0 + d1 + d2 + s) % 7
LCA11_DIGITS = LCA11_VALUE_DIGITS + LCA11_STATUS_DIGITS + LCA11_CHECK_DIGITS
LCA11_MIN_RUN = 3            # runs shorter than this are real 10-20 Hz frames / glitches and are dropped
LCA11_RUN_MAX = 60           # longer = idle real stream (TX off): reset the partial message (covers 0.45 s slots
                             # at up to ~130 Hz frame rates; the HU reads at 11.43 Hz so idle runs are >> 60 frames)
LCA11_LONG_SEP_MIN = 7       # v3 start marker: a separator run of >= 7 samples. At 87.5 ms/sample a single
                             # 0.45 s separator slot is <= 6 samples (5.14 nominal); the double separator at the
                             # message boundary is ~0.9 s = 9-11 samples (7-8 after a noisy sample is lost)

# Protocol v3 timing: the HU fn 0x40 stream samples 0x58b at 11.43 Hz (87.5 ms/sample), so a slot of
# 0.45 s gives ~5 samples (>= LCA11_MIN_RUN). Message = [7][7][d0][7][d1][7][d2][7][s][7][c] = 11 slots;
# the double separator at the boundary is the start marker (the v2 10-slot message had no marker, so a lost
# run silently rotated the 5-digit grouping: 2026-12-30 drive route 0000020c gave 44.7% bad-status pairs).
LCA11_SLOT_S = 0.45
LCA11_SLOTS = 11
LCA11_MESSAGE_S = LCA11_SLOTS * LCA11_SLOT_S   # 4.95 s per repeated message cycle
LCA11_FRAME_INTERVAL_S = 0.008                 # rate limit: at most one 8-byte frame per 8 ms
# Collision avoidance (2026-12-31): the real LCA11 transmitter sends 0x58b at ~20 Hz (50 ms period). Sending
# continuously at the card's 100 Hz collided with it (same ID, byte 7 differs -> bit error -> CAN error frames):
# the pedal interceptor latched FAULT_SCE (0x701 STATE=3 -> the fork's pedal-fault latch -> FCA11 braking
# unavailable for that ignition) and the real LCA11 frames were starved (the carState LCA11 parser timed out ->
# canValid false -> canError "Unknown Vehicle Variant"). The sender therefore transmits ONLY in the quiet window
# right after a real 0x58b frame arrived (~3 frames per 50 ms period), never in the real transmitter's slot.
LCA11_QUIET_WINDOW_S = 0.022

# Hook gates.
PARAM_ENABLE = "HuLinkCan"   # BOOL, default OFF (openpilot/common/params_keys.h)
PARAM_REFRESH_S = 1.0
TEMPLATE_TTL_S = 2.0         # no send without a real 0x58b seen this recently (ignition/bus alive)

# Status byte bits (comma -> HU status digits). status_byte() yields 0x01..0x07, inside LCA11_STATUS_MAX.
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

def lca11_value_digits(value: int) -> tuple[int, int, int]:
  """Split a 0..255 value into its three base-7 digits ``d0 + 7*d1 + 49*d2`` (each 0..6)."""
  if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= LCA11_VALUE_MAX:
    raise ValueError(f"value must be 0..{LCA11_VALUE_MAX}, got {value!r}")
  return value % 7, (value // 7) % 7, (value // 49) % 7


def lca11_status_code(status: int) -> int:
  """Pack a 1..7 status byte as its single base-7 digit ``status - 1`` (0..6)."""
  if isinstance(status, bool) or not isinstance(status, int) or not LCA11_STATUS_MIN <= status <= LCA11_STATUS_MAX:
    raise ValueError(f"status must be {LCA11_STATUS_MIN}..{LCA11_STATUS_MAX}, got {status!r}")
  return status - 1


def lca11_check_digit(d0: int, d1: int, d2: int, s: int) -> int:
  """Protocol-v3 check digit ``(d0 + d1 + d2 + s) % 7`` (any single wrong digit fails it)."""
  return (d0 + d1 + d2 + s) % 7


def lca11_message_symbols(value: int, status: int = STATUS_ALIVE) -> list[int]:
  """Protocol-v3 message as its 11 symbol slots: ``[7][7][d0][7][d1][7][d2][7][s][7][c]``.

  Symbol 7 is the separator before every base-7 digit (0..6); the leading DOUBLE separator is the message
  start marker (~0.9 s ≈ 10 HU samples vs ~5 for every other separator). ``value = d0 + 7*d1 + 49*d2``
  (0..255), ``status = s + 1`` (s = status - 1 in 0..6 for the 1..7 status byte), ``c = (d0 + d1 + d2 + s) % 7``.
  The separator keeps adjacent equal digits distinct and keeps digit 7 out of the data.
  """
  d0, d1, d2 = lca11_value_digits(value)
  s = lca11_status_code(status)
  c = lca11_check_digit(d0, d1, d2, s)
  sep = LCA11_SEPARATOR
  symbols = [sep, sep, d0, sep, d1, sep, d2, sep, s, sep, c]
  assert len(symbols) == LCA11_SLOTS
  return symbols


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


def build_lca11_run(symbol: int, template: bytes, frames: int = 1) -> list[bytes]:
  """Payloads for one run of the same 3-bit symbol (``frames`` consecutive frames)."""
  if isinstance(frames, bool) or not isinstance(frames, int) or frames < 1:
    raise ValueError(f"frames must be >= 1, got {frames!r}")
  encode_lca11_frame(symbol, template)  # validate symbol/template before the loop
  return [encode_lca11_frame(symbol, template) for _ in range(frames)]


def build_lca11_message(value: int, status: int = STATUS_ALIVE, *, slots: int | None = None) -> list[int]:
  """Symbol slots of one protocol-v3 message: ``[7][7][d0][7][d1][7][d2][7][s][7][c]``.

  Returns the 11 symbols (each 0..7); the sender holds each slot for ``LCA11_SLOT_S`` seconds and
  encodes one 0x58b frame per hook step with ``encode_lca11_frame(symbol, template)``. ``slots`` is
  a test hook that repeats the message ``slots`` times (default: one message).
  """
  if slots is not None and (isinstance(slots, bool) or not isinstance(slots, int) or slots < 1):
    raise ValueError(f"slots must be >= 1, got {slots!r}")
  one = lca11_message_symbols(value, status)
  return one if slots is None else one * slots


def decode_lca11_message(payloads, min_run: int = LCA11_MIN_RUN):
  """Decode one value+status pair from a mixed 0x58b payload stream -> ``(value, status)`` or None.

  Protocol v3: 3-bit symbols, 7 = separator, digits 0..6 in base 7; message is
  ``[7][7][d0][7][d1][7][d2][7][s][7][c]`` (each slot held 0.45 s ≈ 5 HU samples). The leading DOUBLE
  separator is the message-start marker (~0.9 s ≈ 10 samples vs ~5 for every other separator); the
  message is only decoded after a separator run of at least ``LCA11_LONG_SEP_MIN`` samples, so a lost run
  cannot silently rotate the 5-digit grouping (the v2 failure).

  The stream is run-length encoded into runs of equal symbol. Runs shorter than ``min_run`` are
  glitches (real 10-20 Hz 0x58b frames, sampler jitter): a short run of another symbol does not break
  a run of the same symbol, so samples of one slot that are split by a glitch are merged again. Then
  every non-7 run must follow a separator run and the 5 digits after the marker are d0,d1,d2,s,c:
  ``value = d0 + 7*d1 + 49*d2`` (0..255), ``status = s + 1`` (1..7), ``c = (d0 + d1 + d2 + s) % 7``.
  A group that fails value <= 255 or the check digit is dropped and the decoder waits for the next
  marker. ``payloads`` is the HU-sampled fn 0x40 stream (~5 samples per 0.45 s slot), the same stream
  ``Bridge.Lca11Decoder`` sees; the marker and glitch thresholds are in samples. Returns the first
  valid pair or None.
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
  raw: list[list[int]] = []
  for sym in symbols:
    if raw and raw[-1][0] == sym:
      raw[-1][1] += 1
    else:
      raw.append([sym, 1])
  # Glitch filter: a run shorter than min_run is a glitch (real 10-20 Hz frame sample or sampler jitter).
  # First absorb every short run whose two neighbours carry the same symbol (so one slot split by a glitch,
  # even 2 + glitch + 2, is merged again); then drop edge glitches and finally the shortest remaining
  # short runs (between differing neighbours) until every remaining run is >= min_run.
  while True:
    best = -1
    for k in range(1, len(raw) - 1):
      if raw[k][1] < min_run and raw[k - 1][0] == raw[k + 1][0]:
        # absorb the SHORTEST such glitch first (a 1-sample glitch inside a 7 slot vs a 2-sample
        # separator fragment next to it: merging the 2-sample separator fragment would swallow the
        # separator slot)
        if best < 0 or raw[k][1] < raw[best][1]:
          best = k
    if best >= 0:
      raw[best - 1][1] += raw[best][1] + raw[best + 1][1]
      del raw[best:best + 2]
      continue
    if raw and raw[0][1] < min_run:
      del raw[0]
      continue
    if raw and raw[-1][1] < min_run:
      del raw[-1]
      continue
    short = [k for k, r in enumerate(raw) if r[1] < min_run]
    if not short:
      break
    del raw[min(short, key=lambda k: raw[k][1])]
  kept: list[tuple[int, int]] = [(sym, n) for sym, n in raw]
  digits: list[int] = []
  armed = False
  after_sep = False
  for sym, n in kept:
    if sym == LCA11_SEPARATOR:
      if n >= LCA11_LONG_SEP_MIN:      # double separator = message start marker
        armed = True
        after_sep = True
        digits = []
      elif armed:
        after_sep = True
      continue
    if not armed:
      continue
    if n > LCA11_RUN_MAX:              # long non-7 run = idle real stream (TX off / gap): disarm
      armed = False
      after_sep = False
      digits = []
      continue
    if not after_sep:                  # non-7 run without a separator = framing loss: wait for a marker
      armed = False
      digits = []
      continue
    after_sep = False
    digits.append(sym)
    if len(digits) == LCA11_DIGITS:
      d0, d1, d2, s, c = digits
      digits = []
      armed = False
      value = d0 + 7 * d1 + 49 * d2
      if value <= LCA11_VALUE_MAX and c == lca11_check_digit(d0, d1, d2, s):
        return value, s + 1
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
  ``lca11_template`` (latest real bus-0 0x58b payload used as the sender template).  ``step`` adds the sender: when
  the param is ON, a fresh template exists and ``can_send`` is set, it emits one 8-byte 0x58b bus-0 frame per call
  at most every ``LCA11_FRAME_INTERVAL_S`` (8 ms). The message is 11 time slots ``[7][7][d0][7][d1][7][d2][7][s][7][c]``
  (protocol v3: double-separator start marker, base-7 digits, ``s = status - 1``, check digit
  ``c = (d0 + d1 + d2 + s) % 7``), each slot held ``LCA11_SLOT_S`` (0.45 s) and the whole message
  repeated continuously (~4.95 s cycle); value/status are latched at each message start. Every path is contained:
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
    self._symbols: list[int] = []
    self._slot_i = 0
    self._slot_start_t: float | None = None
    self._msg_value = 0
    self._msg_status = STATUS_ALIVE
    self._next_send_t: float | None = None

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
    self._symbols = []
    self._slot_i = 0
    self._slot_start_t = None
    self._next_send_t = None

  def _start_message(self, now: float) -> None:
    self._msg_value = self.value
    self._msg_status = self.status
    self._symbols = lca11_message_symbols(self._msg_value, self._msg_status)
    self._slot_i = 0
    self._slot_start_t = now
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
        self.status = max(LCA11_STATUS_MIN, min(LCA11_STATUS_MAX, int(status)))
      if can_list is not None:
        self.observe(can_list, now)
      self._refresh_enabled(now)
      if not self.enabled:
        self._clear_message()
        return
      if self.can_send is None:
        return
      if self.lca11_template is None or self.lca11_ts is None or (now - self.lca11_ts) > self.template_ttl_s:
        self._clear_message()
        return
      if not self._symbols:
        self._start_message(now)

      # Time-slot advance: each symbol slot lasts LCA11_SLOT_S (0.45 s). When the 11 slots complete, the
      # message repeats with the latest value/status latched at the new message start.
      if self._slot_start_t is None:
        self._slot_start_t = now
      elapsed = now - self._slot_start_t
      if elapsed >= LCA11_SLOT_S:
        steps = int(elapsed // LCA11_SLOT_S)
        self._slot_i += steps
        self._slot_start_t += steps * LCA11_SLOT_S
        if self._slot_i >= LCA11_SLOTS:
          self._slot_i %= LCA11_SLOTS
          self._msg_value = self.value
          self._msg_status = self.status
          self._symbols = lca11_message_symbols(self._msg_value, self._msg_status)

      if self._next_send_t is not None and now < self._next_send_t:
        return
      # Collision avoidance: never transmit in the real LCA11 transmitter's own slot (see LCA11_QUIET_WINDOW_S).
      if (now - self.lca11_ts) > LCA11_QUIET_WINDOW_S:
        return

      symbol = self._symbols[self._slot_i]
      template = self.lca11_template
      frame = encode_lca11_frame(symbol, template)
      self.can_send([(LCA11_ADDR, frame, LCA11_BUS)])
      self.sent += 1
      self.last_err = None
      self._next_send_t = now + LCA11_FRAME_INTERVAL_S
    except Exception as e:
      self.last_err = f"{type(e).__name__}: {e}"
      self._clear_message()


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

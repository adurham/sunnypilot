"""
Tests for fork/hu_link.py: the comma-side poller for the Elantra N head-unit body-signal bridge.

The bridge is a root app_process on the head unit serving one JSON line per ``GET\\n`` on TCP 9099
(elantra-n-hu/hu-link-bridge/Bridge.java; live on the unit 2026-12-30). Everything here is offline: a fake socket
drives the real ``fetch_snapshot`` protocol handling, and fake fetch callables drive the real poller / log / atomic
snapshot code in a temp directory (never /data).
"""
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from openpilot.sunnypilot.fork import hu_link as hl


class FakeSocket:
  """Minimal socket stand-in: chunks are returned by recv(); an Exception chunk is raised."""

  def __init__(self, chunks=()):
    self.chunks = list(chunks)
    self.sent = []
    self.timeouts = []
    self.closed = False

  def __enter__(self):
    return self

  def __exit__(self, *exc):
    self.close()

  def settimeout(self, timeout):
    self.timeouts.append(timeout)

  def sendall(self, data):
    self.sent.append(data)

  def recv(self, n):
    if not self.chunks:
      return b""
    chunk = self.chunks.pop(0)
    if isinstance(chunk, Exception):
      raise chunk
    return chunk

  def close(self):
    self.closed = True


class TestFetchSnapshot(unittest.TestCase):
  def _fetch(self, chunks, host="10.0.0.2", port=9100, timeout=1.5):
    sock = FakeSocket(chunks)
    calls = []

    def create(addr, timeout=None):
      calls.append((addr, timeout))
      return sock

    with mock.patch.object(hl.socket, "create_connection", side_effect=create):
      snap = hl.fetch_snapshot(host, port, timeout=timeout)
    return snap, sock, calls

  def test_sends_get_and_parses_one_json_line(self):
    snap, sock, calls = self._fetch([b'{"ts": 1700000000, "Gear', b'Position": 5, "FuelLevel": 63}\n'])
    self.assertEqual(snap, {"ts": 1700000000, "GearPosition": 5, "FuelLevel": 63})
    self.assertEqual(sock.sent, [b"GET\n"])
    self.assertEqual(sock.timeouts, [1.5])
    self.assertEqual(calls, [(("10.0.0.2", 9100), 1.5)])
    self.assertTrue(sock.closed)

  def test_accepts_reply_without_trailing_newline_at_eof(self):
    snap, sock, _ = self._fetch([b'{"ts": 1}'])
    self.assertEqual(snap, {"ts": 1})
    self.assertTrue(sock.closed)

  def test_uses_only_the_first_line(self):
    snap, _, _ = self._fetch([b'{"ts": 1}\n{"ts": 2}\n'])
    self.assertEqual(snap, {"ts": 1})

  def test_empty_reply_raises_value_error(self):
    with self.assertRaises(ValueError):
      self._fetch([])

  def test_invalid_json_raises_value_error(self):
    with self.assertRaises(ValueError):
      self._fetch([b"not json\n"])

  def test_non_object_reply_raises_value_error(self):
    for payload in (b"[1, 2]\n", b'"text"\n', b"null\n"):
      with self.subTest(payload=payload):
        with self.assertRaises(ValueError):
          self._fetch([payload])

  def test_reply_too_long_raises_and_closes_socket(self):
    sock = FakeSocket([b"x" * (hl.MAX_REPLY_BYTES + 1)])
    with mock.patch.object(hl.socket, "create_connection", return_value=sock):
      with self.assertRaises(ValueError):
        hl.fetch_snapshot("10.0.0.2", 9100)
    self.assertTrue(sock.closed)

  def test_connect_error_propagates(self):
    with mock.patch.object(hl.socket, "create_connection", side_effect=OSError("refused")) as create:
      with self.assertRaises(OSError):
        hl.fetch_snapshot("h", 9099, timeout=0.5)
    create.assert_called_once_with(("h", 9099), timeout=0.5)

  def test_recv_timeout_propagates_and_closes_socket(self):
    sock = FakeSocket([TimeoutError("timed out")])
    with mock.patch.object(hl.socket, "create_connection", return_value=sock):
      with self.assertRaises(TimeoutError):
        hl.fetch_snapshot("10.0.0.2", 9100)
    self.assertTrue(sock.closed)


class TestSnapshotAndLog(unittest.TestCase):
  def test_write_snapshot_replaces_via_tmp(self):
    with tempfile.TemporaryDirectory() as d:
      path = os.path.join(d, "hu-link.json")
      with mock.patch.object(hl.os, "replace", wraps=os.replace) as replace:
        hl.write_snapshot(path, {"b": 2, "a": [1, 2]})
      replace.assert_called_once_with(path + ".tmp", path)
      self.assertFalse(os.path.exists(path + ".tmp"))
      with open(path, encoding="utf-8") as f:
        self.assertEqual(json.load(f), {"a": [1, 2], "b": 2})

  def test_failed_write_keeps_previous_snapshot_and_cleans_tmp(self):
    with tempfile.TemporaryDirectory() as d:
      path = os.path.join(d, "hu-link.json")
      hl.write_snapshot(path, {"ok": 1})
      with self.assertRaises(TypeError):
        hl.write_snapshot(path, {"bad": {1, 2}})
      self.assertFalse(os.path.exists(path + ".tmp"))
      with open(path, encoding="utf-8") as f:
        self.assertEqual(json.load(f), {"ok": 1})

  def test_compact_log_row_carries_only_the_compact_fields(self):
    row = hl.compact_log_row({"ts": 1700000000, "GearPosition": 5, "AccelPdlVal": 12.5, "FuelLevel": 63,
                              "AirconCtr": 1}, 123.4567)
    self.assertEqual(row, {"t": 123.457, "ok": 1, "ts": 1700000000, "GearPosition": 5, "AccelPdlVal": 12.5,
                           "FuelLevel": 63})
    self.assertEqual(json.dumps(row, separators=(",", ":")),
                     '{"t":123.457,"ok":1,"ts":1700000000,"GearPosition":5,"AccelPdlVal":12.5,"FuelLevel":63}')

  def test_compact_log_row_uses_null_for_missing_fields(self):
    self.assertEqual(hl.compact_log_row({"ts": 1}, 2.0),
                     {"t": 2.0, "ok": 1, "ts": 1, "GearPosition": None, "AccelPdlVal": None, "FuelLevel": None})


class TestHuLinkPoller(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    self.snap_path = os.path.join(self.tmp.name, "hu-link.json")
    self.log_path = os.path.join(self.tmp.name, "hu-link.log")

  def _lines(self):
    if not os.path.exists(self.log_path):
      return []
    with open(self.log_path, encoding="utf-8") as f:
      return f.read().splitlines()

  def _poller(self, fetch, now=1000.0, sleep=None, interval=0.5):
    return hl.HuLinkPoller(host="hu.local", port=9099, interval=interval, timeout=0.25,
                           snapshot_path=self.snap_path, log_path=self.log_path, fetch=fetch,
                           now=lambda: now, sleep=sleep or (lambda s: None))

  def test_poll_once_writes_snapshot_and_compact_log_line(self):
    snap = {"ts": 1700000000, "GearPosition": 5, "AccelPdlVal": 12.5, "FuelLevel": 63, "AirconCtr": 0}
    seen = []

    def fetch(host, port, timeout):
      seen.append((host, port, timeout))
      return snap

    p = self._poller(fetch, now=1234.56789)
    self.assertTrue(p.poll_once())
    self.assertTrue(p.ok)
    self.assertIsNone(p.last_err)
    self.assertEqual(seen, [("hu.local", 9099, 0.25)])
    with open(self.snap_path, encoding="utf-8") as f:
      self.assertEqual(json.load(f), snap)
    self.assertFalse(os.path.exists(self.snap_path + ".tmp"))
    lines = self._lines()
    self.assertEqual(len(lines), 1)
    self.assertEqual(lines[0], '{"t":1234.568,"ok":1,"ts":1700000000,"GearPosition":5,"AccelPdlVal":12.5,'
                               '"FuelLevel":63}')
    self.assertNotIn(" ", lines[0])

  def test_fetch_error_logged_once_then_ok_line(self):
    calls = {"n": 0}
    snap = {"ts": 7, "GearPosition": 1, "AccelPdlVal": 0.0, "FuelLevel": 50}

    def fetch(host, port, timeout):
      calls["n"] += 1
      if calls["n"] <= 2:
        raise ConnectionRefusedError("bridge down")
      return snap

    times = iter([100.0, 101.0])
    p = hl.HuLinkPoller(host="h", port=9099, interval=0.5, timeout=0.25, snapshot_path=self.snap_path,
                        log_path=self.log_path, fetch=fetch, now=lambda: next(times), sleep=lambda s: None)
    self.assertFalse(p.poll_once())
    self.assertFalse(p.ok)
    self.assertEqual(p.last_err, "ConnectionRefusedError: bridge down")
    self.assertFalse(p.poll_once())
    self.assertTrue(p.poll_once())
    self.assertTrue(p.ok)
    self.assertIsNone(p.last_err)
    rows = [json.loads(line) for line in self._lines()]
    self.assertEqual(rows, [
      {"t": 100.0, "ok": 0, "err": "ConnectionRefusedError: bridge down"},
      {"t": 101.0, "ok": 1, "ts": 7, "GearPosition": 1, "AccelPdlVal": 0.0, "FuelLevel": 50},
    ])

  def test_distinct_errors_each_logged_once(self):
    seq = iter([TimeoutError("slow"), ValueError("bad json"), ValueError("bad json"), {"ts": 9}])

    def fetch(host, port, timeout):
      item = next(seq)
      if isinstance(item, Exception):
        raise item
      return item

    p = self._poller(fetch)
    for _ in range(3):
      self.assertFalse(p.poll_once())
    self.assertTrue(p.poll_once())
    rows = [json.loads(line) for line in self._lines()]
    self.assertEqual([r["ok"] for r in rows], [0, 0, 1])
    self.assertEqual([r.get("err") for r in rows[:2]], ["TimeoutError: slow", "ValueError: bad json"])

  def test_write_failure_is_contained(self):
    bad_path = os.path.join(self.tmp.name, "missing-dir", "hu-link.json")
    p = hl.HuLinkPoller(host="h", port=1, interval=0.5, timeout=0.25, snapshot_path=bad_path,
                        log_path=self.log_path, fetch=lambda h, po, t: {"ts": 1}, now=lambda: 50.0)
    self.assertFalse(p.poll_once())
    self.assertFalse(p.ok)
    self.assertTrue(p.last_err.startswith("write failed: FileNotFoundError"))
    rows = [json.loads(line) for line in self._lines()]
    self.assertEqual(len(rows), 1)
    self.assertEqual(rows[0]["ok"], 0)
    self.assertTrue(rows[0]["err"].startswith("write failed:"))

  def test_run_polls_until_max_polls_and_sleeps_between(self):
    snaps = iter([{"ts": 1}, {"ts": 2}, {"ts": 3}])
    sleeps = []
    p = self._poller(lambda h, po, t: next(snaps), now=10.0, sleep=sleeps.append, interval=0.75)
    p.run(max_polls=3)
    self.assertEqual(p.polls, 3)
    self.assertEqual(sleeps, [0.75, 0.75])
    self.assertEqual(len(self._lines()), 3)
    with open(self.snap_path, encoding="utf-8") as f:
      self.assertEqual(json.load(f), {"ts": 3})

  def test_run_survives_fetch_errors(self):
    seq = iter([OSError("down"), OSError("down"), {"ts": 9}])

    def fetch(host, port, timeout):
      item = next(seq)
      if isinstance(item, Exception):
        raise item
      return item

    p = self._poller(fetch, now=5.0)
    p.run(max_polls=3)
    self.assertEqual(p.polls, 3)
    rows = [json.loads(line) for line in self._lines()]
    self.assertEqual([r["ok"] for r in rows], [0, 1])
    with open(self.snap_path, encoding="utf-8") as f:
      self.assertEqual(json.load(f), {"ts": 9})


class TestMainAndDefaults(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    self.snap_path = os.path.join(self.tmp.name, "hu-link.json")
    self.log_path = os.path.join(self.tmp.name, "hu-link.log")

  def test_defaults_match_the_bridge(self):
    self.assertEqual(hl.HOST, "192.168.86.33")
    self.assertEqual(hl.PORT, 9099)
    self.assertEqual(hl.SNAPSHOT_PATH, "/data/hu-link.json")
    self.assertEqual(hl.LOG_PATH, "/data/hu-link.log")

  def test_constructor_is_side_effect_free(self):
    p = hl.HuLinkPoller()
    self.assertEqual((p.host, p.port, p.interval, p.timeout), (hl.HOST, hl.PORT, hl.INTERVAL_S, hl.TIMEOUT_S))
    self.assertEqual((p.snapshot_path, p.log_path), (hl.SNAPSHOT_PATH, hl.LOG_PATH))
    self.assertEqual(p.polls, 0)

  def test_main_once_polls_uses_cli_and_returns_status(self):
    snap = {"ts": 42, "GearPosition": 5, "AccelPdlVal": 1.0, "FuelLevel": 60}
    calls = []

    def fake_fetch(host, port, timeout):
      calls.append((host, port, timeout))
      return snap

    with mock.patch.object(hl, "fetch_snapshot", side_effect=fake_fetch):
      rc = hl.main(["127.0.0.1", "9100", "0.5", "--out", self.snap_path, "--log", self.log_path, "--once"])
    self.assertEqual(rc, 0)
    self.assertEqual(calls, [("127.0.0.1", 9100, hl.TIMEOUT_S)])
    with open(self.snap_path, encoding="utf-8") as f:
      self.assertEqual(json.load(f), snap)
    with open(self.log_path, encoding="utf-8") as f:
      self.assertEqual(len(f.read().splitlines()), 1)

  def test_main_once_returns_1_on_failure(self):
    with mock.patch.object(hl, "fetch_snapshot", side_effect=OSError("no bridge")):
      rc = hl.main(["--out", self.snap_path, "--log", self.log_path, "--once"])
    self.assertEqual(rc, 1)
    self.assertFalse(os.path.exists(self.snap_path))
    with open(self.log_path, encoding="utf-8") as f:
      row = json.loads(f.read().splitlines()[0])
    self.assertEqual((row["ok"], row["err"]), (0, "OSError: no bridge"))


# ---------------------------------------------------------------------------------------------------------------
# Bidirectional CAN link: 0x544 Navi_HU decoder + 0x58b LCA11 spare-bit codec + HuLinkCanHook
# ---------------------------------------------------------------------------------------------------------------

NAVI_BASE = bytes.fromhex("0060401a00000000")
NAVI_LIMIT80 = bytes.fromhex("5060401a00000000")
NAVI_GENERAL = bytes.fromhex("0060403a00000000")
REAL_58B = bytes.fromhex("1100000000000000")          # live bus-0 0x58b LCA11 frame (20 Hz, byte0=0x11, byte7=0)
REAL_58B_LOW = bytes.fromhex("110000000000001f")       # template with byte7 low 5 bits set (must be preserved)


class TestDecodeNaviHu(unittest.TestCase):
  def test_baseline_and_speed_limit_frames(self):
    base = hl.decode_navi_hu(NAVI_BASE)
    self.assertEqual(base["SpeedLim_Nav_Clu"], 0)
    self.assertEqual(base["SpeedLim_Nav_General"], 0)
    self.assertEqual(base["SpeedLim_Nav_Cam"], 0)
    self.assertEqual(base["frwInfo"], 0)
    self.assertEqual(base["spdUnit"], 2)
    self.assertEqual(base["countryCode"], 840)
    self.assertEqual(base["linkClass"], 0)
    self.assertEqual(base["mapSource"], 0)
    self.assertEqual(base["raw"], "0060401a00000000")
    lim = hl.decode_navi_hu(NAVI_LIMIT80)
    self.assertEqual(lim["SpeedLim_Nav_Clu"], 80)
    self.assertEqual(lim["countryCode"], 840)
    self.assertEqual(lim["spdUnit"], 2)
    # untouched baseline: General bit (byte 3 bit 5) set; countryCode must mask it out
    orig = hl.decode_navi_hu(NAVI_GENERAL)
    self.assertEqual(orig["SpeedLim_Nav_General"], 1)
    self.assertEqual(orig["SpeedLim_Nav_Cam"], 0)
    self.assertEqual(orig["countryCode"], 840)

  def test_all_slif_fields(self):
    slif = (840 << 3) | 3        # countryCode 840, linkClass 3
    b2, b3 = slif & 0xFF, (slif >> 8) & 0x1F
    b3 |= 0x20 | 0x40            # SpeedLim_Nav_General + SpeedLim_Nav_Cam on top of the country bits
    payload = bytes([255, 0x40 | (1 << 4) | 5, b2, b3, 3 << 5, 0, 0, 0])
    self.assertEqual(hl.decode_navi_hu(payload), {
      "SpeedLim_Nav_Clu": 255,
      "SpeedLim_Nav_General": 1,
      "SpeedLim_Nav_Cam": 1,
      "frwInfo": 5,
      "spdUnit": 1,
      "countryCode": 840,
      "linkClass": 3,
      "mapSource": 3,
      "raw": payload.hex(),
    })

  def test_accepts_bytes_like_and_rejects_wrong_length(self):
    self.assertEqual(hl.decode_navi_hu(bytearray(NAVI_LIMIT80))["SpeedLim_Nav_Clu"], 80)
    self.assertEqual(hl.decode_navi_hu(memoryview(NAVI_LIMIT80))["SpeedLim_Nav_Clu"], 80)
    for bad in (b"", bytes(7), bytes(9), bytes(16)):
      with self.subTest(length=len(bad)):
        with self.assertRaises(ValueError):
          hl.decode_navi_hu(bad)


class TestLca11Frame(unittest.TestCase):
  # Real bus-0 0x58b LCA11 frame is 1100000000000000 (20 Hz); the batch-2 spoof phases reached the HU
  # hscan_mux fn 0x40 stream as 1100000000000020 / 1100000000000040 (byte7 bits 7:5 = symbol).
  def test_frame_vectors_from_real_and_spoof_frames(self):
    self.assertEqual(hl.encode_lca11_frame(0, REAL_58B).hex(), "1100000000000000")
    self.assertEqual(hl.encode_lca11_frame(1, REAL_58B).hex(), "1100000000000020")
    self.assertEqual(hl.encode_lca11_frame(2, REAL_58B).hex(), "1100000000000040")
    self.assertEqual(hl.encode_lca11_frame(3, REAL_58B).hex(), "1100000000000060")
    self.assertEqual(hl.encode_lca11_frame(hl.LCA11_MAGIC, REAL_58B).hex(), "11000000000000e0")
    # bytes 0-6 copied verbatim; byte 7 low 5 bits kept from the template
    self.assertEqual(hl.encode_lca11_frame(2, REAL_58B_LOW).hex(), "110000000000005f")
    self.assertEqual(hl.encode_lca11_frame(0, REAL_58B_LOW).hex(), "110000000000001f")
    for sym in range(8):
      for tmpl in (REAL_58B, REAL_58B_LOW):
        f = hl.encode_lca11_frame(sym, tmpl)
        with self.subTest(sym=sym, tmpl=tmpl.hex()):
          self.assertEqual(len(f), 8)
          self.assertEqual(f[:7], tmpl[:7])
          self.assertEqual(f[7] & 0x1F, tmpl[7] & 0x1F)
          self.assertEqual((f[7] >> 5) & 0x07, sym)
          self.assertEqual(hl.decode_lca11_symbol(f), sym)
          self.assertEqual(f[0], hl.LCA11_BYTE0)  # byte 0 never changes (lamp-diag silent)

  def test_rejects_bad_symbol_template_and_frames(self):
    for sym in (-1, 8, 9, True, False, 1.0, "1", None):
      with self.subTest(symbol=sym):
        with self.assertRaises(ValueError):
          hl.encode_lca11_frame(sym, REAL_58B)
    for tmpl in (b"", bytes(7), bytes(9), bytes(16)):
      with self.subTest(template_len=len(tmpl)):
        with self.assertRaises(ValueError):
          hl.encode_lca11_frame(0, tmpl)
    for bad in (b"", bytes(7), bytes(9)):
      with self.subTest(frame_len=len(bad)):
        with self.assertRaises(ValueError):
          hl.decode_lca11_symbol(bad)
    for frames in (0, -1, True, 1.0, "1"):
      with self.subTest(frames=frames):
        with self.assertRaises(ValueError):
          hl.build_lca11_run(0, REAL_58B, frames=frames)


class TestLca11Codec(unittest.TestCase):
  def test_lca11_symbols_split_value_9_bits(self):
    self.assertEqual(hl.lca11_symbols(0), (0, 0, 0))
    self.assertEqual(hl.lca11_symbols(1), (1, 0, 0))
    self.assertEqual(hl.lca11_symbols(7), (7, 0, 0))      # c0 == MAGIC
    self.assertEqual(hl.lca11_symbols(42), (2, 5, 0))
    self.assertEqual(hl.lca11_symbols(63), (7, 7, 0))     # c0, c1 == MAGIC
    self.assertEqual(hl.lca11_symbols(255), (7, 7, 3))
    for bad in (-1, 256, 1.0, True, "42", None):
      with self.subTest(value=bad):
        with self.assertRaises(ValueError):
          hl.lca11_symbols(bad)

  def test_build_message_run_layout_from_real_template(self):
    frames = hl.build_lca11_message(42, REAL_58B, status=7)
    self.assertEqual(len(frames), 8 * hl.LCA11_RUN_FRAMES)
    syms = [hl.decode_lca11_symbol(f) for f in frames]
    self.assertEqual(syms, [7] * 12 + [2] * 12 + [5] * 12 + [0] * 12 +
                     [7] * 12 + [7] * 12 + [0] * 12 + [0] * 12)
    for f in frames:
      self.assertEqual(f[:7], REAL_58B[:7])
    # no status -> magic + three value runs only
    value_only = hl.build_lca11_message(255, REAL_58B)
    self.assertEqual(len(value_only), 4 * hl.LCA11_RUN_FRAMES)
    self.assertEqual([hl.decode_lca11_symbol(f) for f in value_only],
                     [7] * 12 + [7] * 12 + [7] * 12 + [3] * 12)
    custom = hl.build_lca11_message(42, REAL_58B, status=7, run_frames=3)
    self.assertEqual(len(custom), 24)
    for value, status in ((256, None), (-1, None), (42, 256), (True, None)):
      with self.subTest(value=value, status=status):
        with self.assertRaises(ValueError):
          hl.build_lca11_message(value, REAL_58B, status=status)
    with self.assertRaises(ValueError):
      hl.build_lca11_message(42, REAL_58B, status=7, run_frames=0)

  def test_all_256_values_round_trip(self):
    for v in range(256):
      st = (v * 7 + 1) & 0xFF
      frames = hl.build_lca11_message(v, REAL_58B, status=st)
      with self.subTest(value=v, status=st):
        self.assertEqual(hl.decode_lca11_message(frames), (v, st))
    self.assertEqual(hl.decode_lca11_message(hl.build_lca11_message(42, REAL_58B)), None)

  def test_decode_drops_real_interleaving_and_merges_runs(self):
    frames = hl.build_lca11_message(42, REAL_58B, status=7)
    # 20 Hz real 0x58b frames (symbol 0, 1100000000000000) interleaved between our ~100 Hz frames: one every 4.
    stream = []
    real = hl.encode_lca11_frame(0, REAL_58B)
    for i, f in enumerate(frames):
      stream.append(f)
      if i % 4 == 3:
        stream.append(real)
    self.assertEqual(hl.decode_lca11_message(stream), (42, 7))
    # 10 Hz real frames carrying a changing top nibble (symbols 1,2,3 in byte7 bits 7:5) still decode:
    # length-1 runs are dropped, adjacent runs of our symbol merged.
    stream = []
    reals = [hl.encode_lca11_frame(s, REAL_58B) for s in (1, 2, 3)]
    for i, f in enumerate(frames):
      stream.append(f)
      if i % 10 == 9:
        stream.append(reals[(i // 10) % 3])
    self.assertEqual(hl.decode_lca11_message(stream), (42, 7))
    # (t, frame) pairs accepted; short-run noise alone yields None
    self.assertEqual(hl.decode_lca11_message([(t * 0.01, f) for t, f in enumerate(frames)]), (42, 7))
    self.assertEqual(hl.decode_lca11_message([real, reals[0], real]), None)
    self.assertEqual(hl.decode_lca11_message([]), None)

  def test_decode_handles_magic_merged_into_data_symbols(self):
    # value 7 -> c0 == 7 merges with the MAGIC preamble; value 63 -> c0,c1 == 7; value 255 -> c0,c1 == 7.
    for v, st in ((7, 0), (63, 7), (255, 255), (7, 7)):
      frames = hl.build_lca11_message(v, REAL_58B, status=st)
      with self.subTest(value=v, status=st):
        self.assertEqual(hl.decode_lca11_message(frames), (v, st))

  def test_message_frames_carry_only_spare_bits_changed(self):
    frames = hl.build_lca11_message(42, REAL_58B, status=7)
    for f in frames:
      self.assertEqual(len(f), 8)
      self.assertEqual(f[:7], REAL_58B[:7])
      self.assertEqual(f[0], 0x11)
      self.assertEqual(f[1:7], bytes(6))
      self.assertIn(f[7] >> 5, range(8))


class TestStatusAndSpeed(unittest.TestCase):
  def test_status_byte_and_speed_code(self):
    self.assertEqual(hl.status_byte(), hl.STATUS_ALIVE)
    self.assertEqual(hl.status_byte(enabled=True), hl.STATUS_ALIVE | hl.STATUS_ENGAGED)
    self.assertEqual(hl.status_byte(enabled=True, long_active=True),
                     hl.STATUS_ALIVE | hl.STATUS_ENGAGED | hl.STATUS_LONG_ACTIVE)
    self.assertEqual(hl.status_byte(long_active=True), hl.STATUS_ALIVE | hl.STATUS_LONG_ACTIVE)
    self.assertEqual(hl.speed_code(0.0), 0)
    self.assertEqual(hl.speed_code(10.0), 36)
    self.assertEqual(hl.speed_code(5.5), 20)
    self.assertEqual(hl.speed_code(-1.0), 0)
    self.assertEqual(hl.speed_code(100.0), 255)
    self.assertEqual(hl.speed_code(float("nan")), 0)
    self.assertEqual(hl.speed_code("bad"), 0)


class _FakeParams:
  def __init__(self, enabled=False):
    self.enabled = enabled
    self.calls = 0

  def get_bool(self, key):
    self.calls += 1
    if key != hl.PARAM_ENABLE:
      raise KeyError(key)
    return self.enabled


class _BoomParams:
  def get_bool(self, key):
    raise RuntimeError("UnknownKeyName")


def _can(nanos, frames):
  return [(nanos, frames)]


class TestHuLinkCanHook(unittest.TestCase):
  def test_observe_decodes_0544_and_captures_0x58b_template(self):
    hook = hl.HuLinkCanHook()
    hook.step(_can(1, [(hl.NAVI_HU_ADDR, NAVI_LIMIT80, 0), (hl.LCA11_ADDR, REAL_58B, 0),
                       (hl.NAVI_HU_ADDR, NAVI_BASE, 130), (hl.LCA11_ADDR, bytes(8), 128)]), 10.0)
    self.assertIsNotNone(hook.navi_hu)
    self.assertEqual(hook.navi_hu["SpeedLim_Nav_Clu"], 80)
    self.assertEqual(hook.navi_hu["countryCode"], 840)
    self.assertEqual((hook.navi_hu_ts, hook.navi_hu_frames), (10.0, 1))
    self.assertEqual(hook.lca11_template, REAL_58B)
    self.assertEqual((hook.lca11_ts, hook.lca11_frames), (10.0, 1))
    # flat frame list also accepted; latest 0x544 wins
    hook.observe([(hl.NAVI_HU_ADDR, NAVI_BASE, 0)], 11.0)
    self.assertEqual(hook.navi_hu["SpeedLim_Nav_Clu"], 0)
    self.assertEqual((hook.navi_hu_ts, hook.navi_hu_frames), (11.0, 2))
    snap = hook.snapshot()
    self.assertEqual(snap["navi_hu"]["SpeedLim_Nav_Clu"], 0)
    self.assertEqual(snap["lca11_frames"], 1)
    self.assertFalse(snap["enabled"])

  def test_observe_ignores_non_bus0_bad_lengths_and_garbage(self):
    hook = hl.HuLinkCanHook()
    hook.observe(_can(1, [(hl.NAVI_HU_ADDR, NAVI_LIMIT80, 2), (hl.NAVI_HU_ADDR, NAVI_LIMIT80, 128),
                          (hl.LCA11_ADDR, REAL_58B, 130), (hl.NAVI_HU_ADDR, NAVI_LIMIT80[:7], 0),
                          (hl.LCA11_ADDR, REAL_58B[:7], 0)]), 1.0)
    hook.observe([None, 42, "x", (1, 2)], 2.0)
    self.assertIsNone(hook.navi_hu)
    self.assertIsNone(hook.lca11_template)
    self.assertEqual((hook.navi_hu_frames, hook.lca11_frames), (0, 0))

  def test_sender_is_off_by_default_and_when_param_raises(self):
    sent = []
    params = _FakeParams(False)
    hook = hl.HuLinkCanHook(params, sent.append)
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 0.0)
    for i in range(1, 50):
      hook.step(_can(0, []), i * 0.01)
    self.assertEqual(sent, [])
    self.assertEqual(hook.sent, 0)
    self.assertFalse(hook.enabled)
    self.assertGreaterEqual(params.calls, 1)

    boom = hl.HuLinkCanHook(_BoomParams(), sent.append)
    boom.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 0.0)
    boom.step(_can(0, []), 2.0)
    self.assertEqual(sent, [])
    self.assertFalse(boom.enabled)

  def test_sender_needs_a_fresh_real_0x58b_template(self):
    sent = []
    hook = hl.HuLinkCanHook(_FakeParams(True), sent.append)
    for i in range(100):
      hook.step(_can(0, []), i * 0.01)       # enabled but no template yet
    self.assertEqual(sent, [])
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 128)]), 1.0)  # TX echo / mirror is not a template
    self.assertIsNone(hook.lca11_template)
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 1.0)    # real template -> starts sending
    self.assertEqual(len(sent), 1)
    self.assertEqual(sent[0][0][0], hl.LCA11_ADDR)
    self.assertEqual(hl.decode_lca11_symbol(sent[0][0][1]), hl.LCA11_MAGIC)
    # stale template (no real 0x58b for > TEMPLATE_TTL_S) stops the sender
    sent.clear()
    hook.step(_can(0, []), 1.0 + hl.TEMPLATE_TTL_S + 0.1)
    for i in range(20):
      hook.step(_can(0, []), 1.0 + hl.TEMPLATE_TTL_S + 0.11 + i * 0.01)
    self.assertEqual(sent, [])
    # a new real frame restarts with the MAGIC preamble symbol
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 10.0)
    self.assertEqual(len(sent), 1)
    self.assertEqual(hl.decode_lca11_symbol(sent[0][0][1]), hl.LCA11_MAGIC)

  def test_sender_transmits_lca11_message_rate_limited_on_0x58b_bus0(self):
    sent = []
    hook = hl.HuLinkCanHook(_FakeParams(True), sent.append)
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 0.0, value=42, status=7)
    self.assertEqual(len(sent), 1)                     # first MAGIC frame goes out immediately
    for _ in range(10):                                # same timestamp -> rate-limited, no burst
      hook.step(_can(0, []), 0.0)
    self.assertEqual(len(sent), 1)
    for _ in range(10):                                # 4 ms < 8 ms -> still no second frame
      hook.step(_can(0, []), 0.004)
    self.assertEqual(len(sent), 1)
    hook.step(_can(0, []), 0.008)
    self.assertEqual(len(sent), 2)

    # Simulate the card loop at the 8 ms send interval through one whole message (8 runs of 12 frames).
    sent.clear()
    hook = hl.HuLinkCanHook(_FakeParams(True), sent.append)
    times = []
    t = 0.0
    step = hl.LCA11_FRAME_INTERVAL_S
    for n in range(200):
      before = len(sent)
      hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), t, value=42, status=7)  # real 0x58b keeps arriving
      self.assertLessEqual(len(sent) - before, 1, "at most one frame per card step")
      if len(sent) > before:
        times.append(t)
      t += step
    one_message = 8 * hl.LCA11_RUN_FRAMES
    self.assertEqual(len(sent), one_message, f"expected one value+status message, got {len(sent)} frames")
    for i in range(1, len(times)):
      self.assertGreaterEqual(times[i] - times[i - 1], hl.LCA11_FRAME_INTERVAL_S - 1e-9)

    syms = []
    for entry in sent:
      self.assertEqual(len(entry), 1)
      addr, frame, bus = entry[0]
      self.assertEqual((addr, bus), (hl.LCA11_ADDR, hl.LCA11_BUS))
      self.assertEqual(len(frame), 8)
      self.assertEqual(frame[:7], REAL_58B[:7])
      self.assertEqual(frame[0], hl.LCA11_BYTE0)
      syms.append(hl.decode_lca11_symbol(frame))
    self.assertEqual(syms, [hl.LCA11_MAGIC] * hl.LCA11_RUN_FRAMES + [2] * hl.LCA11_RUN_FRAMES +
                     [5] * hl.LCA11_RUN_FRAMES + [0] * hl.LCA11_RUN_FRAMES +
                     [hl.LCA11_MAGIC] * hl.LCA11_RUN_FRAMES + [hl.LCA11_MAGIC] * hl.LCA11_RUN_FRAMES +
                     [0] * hl.LCA11_RUN_FRAMES + [0] * hl.LCA11_RUN_FRAMES)
    self.assertEqual(hl.decode_lca11_message([e[0][1] for e in sent]), (42, 7))
    self.assertEqual(hook.sent, len(sent))

    # After the message the channel idles; the next message starts after the idle period with MAGIC again.
    n_before = len(sent)
    t_idle = times[-1] + hl.LCA11_IDLE_S
    hook.step(_can(0, []), t_idle - 0.001)
    self.assertEqual(len(sent), n_before, "idle gap must hold the channel quiet")
    hook.step(_can(0, []), t_idle)
    self.assertEqual(len(sent), n_before + 1)
    self.assertEqual(hl.decode_lca11_symbol(sent[-1][0][1]), hl.LCA11_MAGIC)

  def test_disable_mid_message_stops_and_reenable_restarts_with_magic(self):
    sent = []
    params = _FakeParams(True)
    hook = hl.HuLinkCanHook(params, sent.append, param_refresh_s=0.0)
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 0.0, value=42)
    for i in range(1, 10):
      hook.step(_can(0, []), i * 0.008)
    self.assertEqual(len(sent), 10)
    params.enabled = False
    hook.step(_can(0, [(hl.NAVI_HU_ADDR, NAVI_LIMIT80, 0)]), 0.1)
    self.assertEqual(len(sent), 10)
    self.assertEqual(hook.navi_hu["SpeedLim_Nav_Clu"], 80)   # read path keeps working while TX is off
    params.enabled = True
    hook.step(_can(0, []), 0.2)
    self.assertEqual(len(sent), 11)
    self.assertEqual(hl.decode_lca11_symbol(sent[-1][0][1]), hl.LCA11_MAGIC)

  def test_sender_rebuilds_frames_from_each_fresh_template(self):
    # byte 7 low 5 bits / bytes 0-6 follow the latest real 0x58b template frame
    sent = []
    hook = hl.HuLinkCanHook(_FakeParams(True), sent.append, param_refresh_s=0.0)
    t0 = bytes.fromhex("1100000000000000")
    t1 = bytes.fromhex("110000000000001f")
    hook.step(_can(0, [(hl.LCA11_ADDR, t0, 0)]), 0.0, value=1, status=1)
    self.assertEqual(sent[-1][0][1].hex(), "11000000000000e0")   # MAGIC symbol 7 on t0
    hook.step(_can(0, [(hl.LCA11_ADDR, t1, 0)]), 0.008)
    self.assertEqual(sent[-1][0][1].hex(), "11000000000000ff")   # (0x1f) | (7 << 5)

  def test_can_send_error_is_contained(self):
    calls = []

    def boom(msgs):
      calls.append(msgs)
      raise RuntimeError("sendcan broke")

    hook = hl.HuLinkCanHook(_FakeParams(True), boom)
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 0.0)
    self.assertEqual(len(calls), 1)
    self.assertEqual(hook.sent, 0)
    self.assertIn("RuntimeError", hook.last_err)
    # recover on a later send after the idle pause
    sent = []
    hook.can_send = sent.append
    hook.step(_can(0, []), hl.LCA11_IDLE_S + 0.1)
    self.assertEqual(len(sent), 1)
    self.assertIsNone(hook.last_err)


class TestHuLinkCardWiring(unittest.TestCase):
  def setUp(self):
    self.card_src = (Path(__file__).resolve().parents[4] / "openpilot" / "selfdrive" / "car" / "card.py").read_text(
      encoding="utf-8")

  def test_card_imports_and_steps_the_hook(self):
    src = self.card_src
    self.assertIn("from openpilot.sunnypilot.fork.hu_link import HuLinkCanHook, speed_code, status_byte", src)
    self.assertIn("HuLinkCanHook(self.params, None if REPLAY else self._send_hu_link_can)", src)
    self.assertRegex(src, r"self\._hu_link_can_valid = bool\(CS\.canValid\)\n\s*self\.hu_link_hook\.step\(")
    self.assertRegex(src, r"self\.hu_link_hook\.step\(can_list, now_nanos / 1e9, value=speed_code\(CS\.vEgo\),")

  def test_hook_sendcan_event_carries_valid_cs_can_valid(self):
    # The hook's 0x58b TX must carry the same valid=CS.canValid flag as the production TX path (controls_update).
    src = self.card_src
    self.assertIn("def _send_hu_link_can(self, msgs: list[CanData]) -> None:", src)
    self.assertIn("can_list_to_can_capnp(msgs, msgtype='sendcan', valid=self._hu_link_can_valid)", src)
    self.assertIn("self._hu_link_can_valid = bool(CS.canValid)", src)

  def test_param_key_registered(self):
    keys = Path(__file__).resolve().parents[4] / "openpilot" / "common" / "params_keys.h"
    self.assertIn('{"HuLinkCan", {PERSISTENT | BACKUP, BOOL, "0"}}', keys.read_text(encoding="utf-8"))

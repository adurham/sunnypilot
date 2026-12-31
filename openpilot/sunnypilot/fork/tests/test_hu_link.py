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
    self.assertEqual(hl.encode_lca11_frame(hl.LCA11_SEPARATOR, REAL_58B).hex(), "11000000000000e0")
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
  def _frames(self, value, status, samples=5, template=REAL_58B):
    """Payload list for one v2 message: each of the 10 slots repeated ``samples`` times."""
    return [hl.encode_lca11_frame(sym, template)
            for sym in hl.build_lca11_message(value, status)
            for _ in range(samples)]

  def test_value_and_status_base7_digits(self):
    self.assertEqual(hl.lca11_value_digits(0), (0, 0, 0))
    self.assertEqual(hl.lca11_value_digits(1), (1, 0, 0))
    self.assertEqual(hl.lca11_value_digits(6), (6, 0, 0))
    self.assertEqual(hl.lca11_value_digits(7), (0, 1, 0))
    self.assertEqual(hl.lca11_value_digits(48), (6, 6, 0))
    self.assertEqual(hl.lca11_value_digits(49), (0, 0, 1))
    self.assertEqual(hl.lca11_value_digits(42), (0, 6, 0))
    self.assertEqual(hl.lca11_value_digits(255), (3, 1, 5))   # 3 + 7*1 + 49*5 = 255
    for bad in (-1, 256, 1.0, True, "42", None):
      with self.subTest(value=bad):
        with self.assertRaises(ValueError):
          hl.lca11_value_digits(bad)
    self.assertEqual(hl.lca11_status_digits(0), (0, 0))
    self.assertEqual(hl.lca11_status_digits(1), (1, 0))
    self.assertEqual(hl.lca11_status_digits(7), (0, 1))
    self.assertEqual(hl.lca11_status_digits(48), (6, 6))
    for bad in (-1, 49, 256, 1.0, True, "7", None):
      with self.subTest(status=bad):
        with self.assertRaises(ValueError):
          hl.lca11_status_digits(bad)

  def test_message_symbol_layout_separator_before_every_digit(self):
    self.assertEqual(hl.build_lca11_message(0, 1), [7, 0, 7, 0, 7, 0, 7, 1, 7, 0])
    self.assertEqual(hl.build_lca11_message(69, 33), [7, 6, 7, 2, 7, 1, 7, 5, 7, 4])  # 69=6+14+49, 33=5+28
    self.assertEqual(hl.build_lca11_message(255, 48), [7, 3, 7, 1, 7, 5, 7, 6, 7, 6])
    self.assertEqual(hl.lca11_message_symbols(7, 7), [7, 0, 7, 1, 7, 0, 7, 0, 7, 1])   # data never equals 7
    self.assertEqual(hl.build_lca11_message(42), hl.build_lca11_message(42, hl.STATUS_ALIVE))
    self.assertEqual(hl.build_lca11_message(42, 1, slots=2), hl.build_lca11_message(42, 1) * 2)
    for v, st in ((0, 1), (255, 48), (69, 33)):
      syms = hl.build_lca11_message(v, st)
      with self.subTest(value=v, status=st):
        self.assertEqual(len(syms), hl.LCA11_SLOTS)
        for i, sym in enumerate(syms):
          if i % 2 == 0:
            self.assertEqual(sym, hl.LCA11_SEPARATOR)
          else:
            self.assertIn(sym, range(hl.LCA11_DIGIT_MAX + 1))
    for v, st in ((256, 1), (-1, 1), (True, 1), (42, 49), (42, -1), (42, True), (42, "1")):
      with self.subTest(value=v, status=st):
        with self.assertRaises(ValueError):
          hl.build_lca11_message(v, st)
    with self.assertRaises(ValueError):
      hl.build_lca11_message(42, 1, slots=0)

  def test_all_256_values_and_49_statuses_round_trip(self):
    for v in range(256):
      st = v % 49
      with self.subTest(value=v, status=st):
        self.assertEqual(hl.decode_lca11_message(self._frames(v, st)), (v, st))
    for st in range(49):
      with self.subTest(status=st):
        self.assertEqual(hl.decode_lca11_message(self._frames(255, st)), (255, st))
    # every slot held only 3 samples (the minimum run) still decodes
    for v, st in ((0, 1), (69, 33), (255, 48)):
      self.assertEqual(hl.decode_lca11_message(self._frames(v, st, samples=3)), (v, st))

  def test_parked_value_0_status_1_decodes(self):
    # The v1 failure: value 0 (c0=c1=c2=0) and status 1 merged adjacent equal fields. v2 separators fix it.
    frames = self._frames(0, 1)
    self.assertEqual([hl.decode_lca11_symbol(frames[i * 5]) for i in range(10)],
                     [7, 0, 7, 0, 7, 0, 7, 1, 7, 0])
    self.assertEqual(hl.decode_lca11_message(frames), (0, 1))
    self.assertEqual(hl.decode_lca11_message(self._frames(0, 0)), (0, 0))

  def test_decode_survives_real_frame_glitches_and_short_runs(self):
    # 20 Hz real 0x58b frames (symbol 0) after every slot and inside two slots: 1-sample glitches are dropped
    # (or absorbed into the same-symbol run) and do not break the slot sequence.
    frames = self._frames(69, 33)
    real = hl.encode_lca11_frame(0, REAL_58B)
    stream = []
    for i, f in enumerate(frames):
      stream.append(f)
      if i % 5 == 4:
        stream.append(real)                 # one real frame between slots
    self.assertEqual(hl.decode_lca11_message(stream), (69, 33))
    # mid-slot glitches: slot 1 split 2+0+3, slot 3 split 2+3(glitch)+2 -> merged back
    syms = hl.build_lca11_message(69, 33)
    split = []
    for si, sym in enumerate(syms):
      if si == 1:
        split += [sym] * 2 + [0] + [sym] * 3
      elif si == 3:
        split += [sym] * 2 + [3] + [sym] * 2
      else:
        split += [sym] * 5
    self.assertEqual(hl.decode_lca11_message([hl.encode_lca11_frame(s, REAL_58B) for s in split]), (69, 33))
    # separator slot fragmented 2 + 0(glitch) + 2 right after a 0 digit: the 1-sample glitch is absorbed into
    # the separator (not the 2-sample separator fragments into the 0s), so the separator survives
    frag = ([7] * 5 + [0] * 5 + [7] * 2 + [0] + [7] * 2 + [0] * 5 + [7] * 5 + [0] * 5 +
            [7] * 5 + [1] * 5 + [7] * 5 + [0] * 5)
    self.assertEqual(hl.decode_lca11_message([hl.encode_lca11_frame(s, REAL_58B) for s in frag]), (0, 1))
    # (t, frame) pairs accepted; short-run noise alone yields None; empty stream yields None
    self.assertEqual(hl.decode_lca11_message([(t * 0.01, f) for t, f in enumerate(frames)]), (69, 33))
    reals = [hl.encode_lca11_frame(s, REAL_58B) for s in (0, 1, 2, 0)]
    self.assertEqual(hl.decode_lca11_message(reals * 5), None)
    self.assertEqual(hl.decode_lca11_message([]), None)

  def test_decode_ignores_idle_run_and_resyncs_after_partial_message(self):
    frames = self._frames(69, 33)
    idle = [hl.encode_lca11_frame(0, REAL_58B)] * 200
    # idle real stream before the burst (one long sym-0 run) does not count as a digit
    self.assertEqual(hl.decode_lca11_message(idle + frames), (69, 33))
    # a partial message interrupted by the idle stream resets; the next full message starts aligned
    syms = hl.build_lca11_message(69, 33)
    partial = [hl.encode_lca11_frame(s, REAL_58B) for s in syms[:4] for _ in range(5)]
    self.assertEqual(hl.decode_lca11_message(partial + idle + frames), (69, 33))
    # partial message ending right after a separator slot (after_sep true) + long idle run: the idle run
    # must not count as a digit; the next message still decodes aligned
    partial_sep = [hl.encode_lca11_frame(s, REAL_58B) for s in syms[:3] for _ in range(5)]  # [7][d0][7]
    self.assertEqual(hl.decode_lca11_message(partial_sep + idle + frames), (69, 33))
    # non-7 runs that are not preceded by a separator are ignored
    no_sep = [hl.encode_lca11_frame(5, REAL_58B)] * 5 + frames
    self.assertEqual(hl.decode_lca11_message(no_sep), (69, 33))

  def test_decode_rejects_misaligned_value_over_255_then_reacquires(self):
    bad = [hl.encode_lca11_frame(s, REAL_58B) for s in (7, 6, 7, 6, 7, 6, 7, 6, 7, 6) for _ in range(5)]
    self.assertEqual(hl.decode_lca11_message(bad), None)     # 6+42+294 = 342 > 255
    good = self._frames(0, 1)
    self.assertEqual(hl.decode_lca11_message(bad + good), (0, 1))

  def test_message_frames_carry_only_spare_bits_changed(self):
    frames = self._frames(69, 33)
    for f in frames:
      self.assertEqual(len(f), 8)
      self.assertEqual(f[:7], REAL_58B[:7])
      self.assertEqual(f[0], 0x11)
      self.assertEqual(f[1:7], bytes(6))
      self.assertEqual(f[7] & 0x1F, REAL_58B[7] & 0x1F)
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
    self.assertEqual(hl.decode_lca11_symbol(sent[0][0][1]), hl.LCA11_SEPARATOR)
    # stale template (no real 0x58b for > TEMPLATE_TTL_S) stops the sender
    sent.clear()
    hook.step(_can(0, []), 1.0 + hl.TEMPLATE_TTL_S + 0.1)
    for i in range(20):
      hook.step(_can(0, []), 1.0 + hl.TEMPLATE_TTL_S + 0.11 + i * 0.01)
    self.assertEqual(sent, [])
    # a new real frame restarts with the MAGIC preamble symbol
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 10.0)
    self.assertEqual(len(sent), 1)
    self.assertEqual(hl.decode_lca11_symbol(sent[0][0][1]), hl.LCA11_SEPARATOR)

  def test_sender_transmits_lca11_message_rate_limited_on_0x58b_bus0(self):
    sent = []
    hook = hl.HuLinkCanHook(_FakeParams(True), sent.append)
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 0.0, value=69, status=33)
    self.assertEqual(len(sent), 1)                     # first separator frame goes out immediately
    self.assertEqual(hl.decode_lca11_symbol(sent[0][0][1]), hl.LCA11_SEPARATOR)
    for _ in range(10):                                # same timestamp -> rate-limited, no burst
      hook.step(_can(0, []), 0.0)
    self.assertEqual(len(sent), 1)
    for _ in range(10):                                # 4 ms < 8 ms -> still no second frame
      hook.step(_can(0, []), 0.004)
    self.assertEqual(len(sent), 1)
    hook.step(_can(0, []), 0.008)
    self.assertEqual(len(sent), 2)

    # Simulate the card loop at its observed ~48-50 Hz hook rate (20 ms steps) through two full message cycles
    # (10 slots x 0.45 s = 4.5 s each). Value/status stay constant.
    sent.clear()
    hook = hl.HuLinkCanHook(_FakeParams(True), sent.append)
    syms = []
    t = 0.0
    step = 0.02
    expected = hl.build_lca11_message(69, 33)
    for i in range(475):                               # 9.5 s
      before = len(sent)
      hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), t, value=69, status=33)  # real 0x58b keeps arriving
      self.assertLessEqual(len(sent) - before, 1, "at most one frame per card step")
      if len(sent) > before:
        syms.append(hl.decode_lca11_symbol(sent[-1][0][1]))
      t += step
    self.assertGreaterEqual(len(sent), 440)
    runs = []
    for sym in syms:
      if runs and runs[-1][0] == sym:
        runs[-1][1] += 1
      else:
        runs.append([sym, 1])
    self.assertIn(len(runs), (21, 22))               # two messages + slot 0 (and start of slot 1) of the third
    for i, (sym, n) in enumerate(runs):
      self.assertEqual(sym, expected[i % hl.LCA11_SLOTS], f"run {i}")
      if i < len(runs) - 1:                          # the last run is cut by the 9.5 s window
        self.assertGreaterEqual(n, 20, f"run {i} only {n} frames (slot must last ~0.45 s)")
        self.assertLessEqual(n, 24, f"run {i} has {n} frames")
    self.assertGreaterEqual(runs[0][1], 22)          # first slot really held 0.45 s before the first change
    for entry in sent:
      self.assertEqual(len(entry), 1)
      addr, frame, bus = entry[0]
      self.assertEqual((addr, bus), (hl.LCA11_ADDR, hl.LCA11_BUS))
      self.assertEqual(len(frame), 8)
      self.assertEqual(frame[:7], REAL_58B[:7])
      self.assertEqual(frame[0], hl.LCA11_BYTE0)
    self.assertEqual(hl.decode_lca11_message([e[0][1] for e in sent]), (69, 33))
    self.assertEqual(hook.sent, len(sent))

  def test_sender_latches_value_at_message_start_and_repeats(self):
    sent = []
    hook = hl.HuLinkCanHook(_FakeParams(True), sent.append, param_refresh_s=0.0)
    t = 0.0
    for i in range(460):                               # 9.2 s at 20 ms
      value = 69 if t < 1.0 else 10                    # value changes mid-message
      hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), t, value=value, status=1)
      t += 0.02
    # collapse consecutive equal frames to slot runs; first 10 = message 0, next 10 = message 1 (latched value)
    runs = []
    for entry in sent:
      sym = hl.decode_lca11_symbol(entry[0][1])
      if runs and runs[-1][0] == sym:
        runs[-1][1].append(entry[0][1])
      else:
        runs.append((sym, [entry[0][1]]))
    self.assertGreaterEqual(len(runs), 20)
    msg0 = hl.build_lca11_message(69, 1)
    msg1 = hl.build_lca11_message(10, 1)
    self.assertEqual([r[0] for r in runs[:10]], msg0)
    self.assertEqual([r[0] for r in runs[10:20]], msg1)
    frames0 = [f for _, fs in runs[:10] for f in fs]
    frames1 = [f for _, fs in runs[10:20] for f in fs]
    self.assertEqual(hl.decode_lca11_message(frames0), (69, 1))   # mid-message value change waits for the next start
    self.assertEqual(hl.decode_lca11_message(frames1), (10, 1))

  def test_disable_mid_message_stops_and_reenable_restarts_with_separator(self):
    sent = []
    params = _FakeParams(True)
    hook = hl.HuLinkCanHook(params, sent.append, param_refresh_s=0.0)
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 0.0, value=42, status=1)
    t = 0.0
    for i in range(1, 60):                             # ~1.2 s: slots 0,1,2 partially
      t = i * 0.02
      hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), t, value=42, status=1)
    n_before = len(sent)
    self.assertGreater(n_before, 40)
    params.enabled = False
    for i in range(1, 26):                             # 0.5 s disabled
      t += 0.02
      hook.step(_can(0, [(hl.NAVI_HU_ADDR, NAVI_LIMIT80, 0)]), t)
    self.assertEqual(len(sent), n_before)
    self.assertEqual(hook.navi_hu["SpeedLim_Nav_Clu"], 80)   # read path keeps working while TX is off
    params.enabled = True
    reenabled = []
    for i in range(240):                               # 4.8 s after re-enable: one full message
      t += 0.02
      before = len(sent)
      hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), t, value=42, status=1)
      if len(sent) > before:
        reenabled.append(sent[-1][0][1])
    self.assertGreater(len(reenabled), 200)
    self.assertEqual(hl.decode_lca11_symbol(reenabled[0]), hl.LCA11_SEPARATOR)
    self.assertEqual(hl.decode_lca11_message(reenabled), (42, 1))

  def test_sender_rebuilds_frames_from_each_fresh_template(self):
    # byte 7 low 5 bits / bytes 0-6 follow the latest real 0x58b template frame
    sent = []
    hook = hl.HuLinkCanHook(_FakeParams(True), sent.append, param_refresh_s=0.0)
    t0 = bytes.fromhex("1100000000000000")
    t1 = bytes.fromhex("110000000000001f")
    hook.step(_can(0, [(hl.LCA11_ADDR, t0, 0)]), 0.0, value=1, status=1)
    self.assertEqual(sent[-1][0][1].hex(), "11000000000000e0")   # separator symbol 7 on t0
    hook.step(_can(0, [(hl.LCA11_ADDR, t1, 0)]), 0.008)
    self.assertEqual(sent[-1][0][1].hex(), "11000000000000ff")   # (0x1f) | (7 << 5)

  def test_status_is_clamped_to_0_48(self):
    sent = []
    hook = hl.HuLinkCanHook(_FakeParams(True), sent.append, param_refresh_s=0.0)
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 0.0, value=300, status=200)
    self.assertEqual((hook.value, hook.status), (hl.LCA11_VALUE_MAX, hl.LCA11_STATUS_MAX))
    self.assertEqual(hook._symbols, hl.build_lca11_message(255, 48))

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
    # recover on a later send: the message restarts at the separator slot
    sent = []
    hook.can_send = sent.append
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 0.1)
    self.assertEqual(len(sent), 1)
    self.assertEqual(hl.decode_lca11_symbol(sent[0][0][1]), hl.LCA11_SEPARATOR)
    self.assertIsNone(hook.last_err)

  def test_sender_only_transmits_inside_the_quiet_window_after_a_real_0x58b(self):
    # 2026-12-31 collision fix: the real LCA11 transmitter sends 0x58b at ~20 Hz (50 ms). Continuous 100 Hz TX
    # produced CAN error frames (pedal interceptor FAULT_SCE -> FCA11 unavailable; real LCA11 starved -> canError).
    sent = []
    hook = hl.HuLinkCanHook(_FakeParams(True), sent.append, param_refresh_s=0.0)
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 0.0, value=7, status=1)
    n0 = len(sent)
    self.assertEqual(n0, 1)                            # the tick that saw the real frame sends
    # ticks at +10 ms and +20 ms fall inside the 22 ms window -> one frame each
    hook.step(_can(0, []), 0.010)
    hook.step(_can(0, []), 0.020)
    self.assertEqual(len(sent), 3)
    # outside the window (real slot) nothing goes out, however long we wait
    for t in (0.030, 0.040, 0.049, 0.060, 0.200):
      hook.step(_can(0, []), t)
    self.assertEqual(len(sent), 3)
    # next real frame re-opens the window
    hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), 0.250)
    self.assertEqual(len(sent), 4)
    # a long real-traffic run at 20 Hz ~ 3 frames per 50 ms period, all 0x58b bus 0, symbol held per slot
    sent.clear()
    hook._clear_message()                              # restart at a slot-0 separator (fresh message)
    t = 1.0
    for i in range(100):                               # 5 s: real frame every 50 ms, ticks every 10 ms in between
      hook.step(_can(0, [(hl.LCA11_ADDR, REAL_58B, 0)]), t)
      t += 0.010
      hook.step(_can(0, []), t); t += 0.010
      hook.step(_can(0, []), t); t += 0.010
      hook.step(_can(0, []), t); t += 0.010
      hook.step(_can(0, []), t); t += 0.010
    self.assertGreaterEqual(len(sent), 100)
    self.assertLessEqual(len(sent), 310)               # <= ~3 per 50 ms period (was 100/s continuous: 500)
    self.assertEqual(hl.decode_lca11_message([e[0][1] for e in sent]), (7, 1))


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

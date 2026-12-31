"""A large model in SHADOW, and why a ready link is not driving (FORK.md rows 188 and 204).

A phone's large model whose link may not drive (the drive gate) runs beside the small model. It is swapped in, as any large
model is, only on a frame with nothing in control; from then on it runs whatever is in control and what modeld publishes
stays the small model's, bit for bit. And a ready link that waits for that frame says so: the panel's line, one line a
minute with what is in control, and the seconds it waited in the drive's log. (Until 2026-12-29 a file let a shadow in while
something was in control; it had never been on, and went with that build's review, G40.)

Pure Python and loopback sockets: no native params library, no model; the comma's records are a temporary directory's,
never the machine's.
"""
import json
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np

from jetlink import protocol as P
from jetlink.client import JetlinkClient
from jetlink.comma import gadget
from jetlink.openpilot import events, interface, joining, link
from jetlink.spec import ModelSpec
from jetlink.transport.base import LinkError, LinkTimeout
from jetlink.transport.tcp import TcpTransport

from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter.tests.test_default_off import DefaultOff

Adapter = jetlink_adapter._adapter_class()
ETH = {'kind': 'cable', 'medium': 'eth', 'eth_mbps': 2500, 'eth_driver': 'r8152'}
WHY = "the phone's cable is a USB Ethernet adapter (test)"


class Clock:
  """joining's monotonic clock in a test: a time that moves only when told."""

  def __init__(self, t: float = 1000.0):
    self.t = t

  def __call__(self) -> float:
    return self.t

  def advance(self, dt: float) -> None:
    self.t += dt


class TimeProxy:
  """joining.time with its monotonic() the test's; anything else the real module's."""

  def __init__(self, clock):
    self.monotonic = clock

  def __getattr__(self, name):
    return getattr(time, name)


class Log:
  """cloudlog as jetlink calls it: every line kept with the thread that said it."""

  def __init__(self):
    self.lines: list = []
    self.frame_tid = threading.get_ident()
    # the frame a line was said on, as the driver numbers them (drive()), so a line said on another frame differs
    self.at = None

  def _say(self, level, fmt, *args, **kwargs):
    exc = sys.exc_info()[1]
    self.lines.append((threading.get_ident(), level, fmt, tuple(_plain(a) for a in args),
                       None if exc is None or level != 'exception' else f'{type(exc).__name__}: {exc}', self.at))

  def warning(self, fmt, *args, **kwargs):
    self._say('warning', fmt, *args)

  def error(self, fmt, *args, **kwargs):
    self._say('error', fmt, *args)

  def exception(self, fmt, *args, **kwargs):
    self._say('exception', fmt, *args)

  def info(self, fmt, *args, **kwargs):
    self._say('info', fmt, *args)

  def debug(self, fmt, *args, **kwargs):
    self._say('debug', fmt, *args)

  def frame(self) -> list:
    """The frame thread's lines (the test's own thread drives the frames)."""
    return [line[1:] for line in self.lines if line[0] == self.frame_tid]

  def said(self) -> list[str]:
    out = []
    for _, _level, fmt, args, _exc, _ in self.lines:
      try:
        out.append(fmt % args)
      except Exception:
        out.append(f'{fmt} {args!r}')
    return out


def _plain(value):
  """A log argument as the line says it (%s), floats to the microsecond."""
  if isinstance(value, float):
    return round(value, 6)
  if isinstance(value, (str, int, type(None), bool)):
    return value
  return str(value)


class Small:
  """The fork's small model: a plan from its own history and every input it is handed (the camera buffer's bytes
  included), so anything that reached what it reads, or skipped or doubled one of its runs, shows in what it publishes."""

  def __init__(self):
    self.h = np.zeros(4)
    self.calls = 0
    self.resets = 0
    self.lat_delay = 0.0

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    self.calls += 1
    seen = float(sum(sum(bytes(b.data)) for b in bufs.values())) + float(np.sum(transforms.get('t', 0.0)))
    self.h = 0.5 * self.h + np.asarray(inputs.get('x', np.zeros(4)), dtype=np.float64) + seen
    return {'plan': self.h.copy(), 'n': self.calls}

  def reset(self):
    self.resets += 1
    self.h[:] = 0.0


class Big:
  """A large model as the joining model builds it, its frame split as JetlinkModelState splits it (prepare, send,
  end). `mode` makes the next frame misbehave: raise in prepare, send or end, answer NaN, hang past its io_wait, write
  into what it was handed, fall behind, hold, cost the frame too much (on the test's clock), or raise in run()."""

  def __init__(self, clock=None):
    self.client = SimpleNamespace(dead=False, link=dict(ETH))
    self.lat_delay, self.chestnut, self.behind, self.held = 0.0, True, None, False
    self.calls: list = []
    self.mode = None
    self.clock = clock
    self.n = 0
    self.closed = False

  def _fail(self, where):
    if self.mode == where:
      raise RuntimeError(f'the large model failed in {where}')

  def prepare(self, bufs, transforms, inputs):
    self.n += 1
    self.calls.append(('prepare', self.n))
    self.held, self.behind = self.mode == 'held', None
    if self.mode == 'mutate':
      inputs['x'][:] = 99.0         # its own copy
      transforms['t'][:] = 99.0     # its own copy
      for buf in bufs.values():
        buf.data[0] = 7             # read-only: raises
    if self.mode == 'slow' and self.clock is not None:
      self.clock.advance(0.012)     # its warp and send past SHADOW_COST_BUDGET
    self._fail('prepare')

  def send(self):
    self.calls.append(('send', self.n))
    if self.mode == 'send':
      raise LinkError('send failed; link abandoned')

  def end(self):
    self.calls.append(('end', self.n))
    self._fail('end')
    if self.mode == 'nan':
      raise P.NotFinite('the output has a NaN in it')
    if self.mode == 'hang':
      time.sleep(0.02)              # past io_wait, ignoring it
    if self.mode == 'behind':
      self.behind = 'fell behind'
    return {'plan': np.full(4, float(self.n)), 'n': -self.n, 'from': 'big'}

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    self.n += 1
    self.calls.append(('run', self.n))
    self.held = self.mode == 'held'
    self.behind = 'fell behind' if self.mode == 'behind' else None
    if self.mode in ('run', 'prepare'):
      raise RuntimeError('the large model failed in run')
    if self.mode == 'nan':
      raise P.NotFinite('the output has a NaN in it')
    return {'plan': np.full(4, float(self.n)), 'n': -self.n, 'from': 'big'}

  def close(self):
    self.closed = True


def blocked(should_stop=None):
  """A connect that never returns a link: the test hands links over itself, as the join thread would (Rig.offer), so
  nothing races the test's clock."""
  while not (should_stop is not None and should_stop()):
    time.sleep(0.005)
  raise RuntimeError('closed')


class Rig:
  """A joining model with the test's clock, a small model, large models it builds and links the test hands over."""

  def __init__(self, test, warm=False):
    self.clock = Clock()
    tmp = Path(tempfile.mkdtemp())
    for target, name, value in ((joining, 'time', TimeProxy(self.clock)), (joining, 'SMALL_WARMUP_FRAMES', 0),
                                (gadget, 'RECORD_PERIOD', 3600.0), (gadget, 'MODELD', tmp / 'modeld.json'),
                                (gadget, 'STATUS', tmp / 'status.json')):
      p = mock.patch.object(target, name, value)
      p.start()
      test.addCleanup(p.stop)
    self.small = Small()
    self.log = Log()
    self.bigs: list = []
    self.s = joining.JoiningModelState(self.small, blocked, self.build, reset_small=self.small.reset, progress=mock.MagicMock(),
                                       log=self.log, shadow=lambda client: WHY, warm_handback=warm)
    test.addCleanup(self.close)

  def build(self, client, spec):
    self.bigs.append(Big(self.clock))
    return self.bigs[-1]

  @property
  def big(self):
    return self.bigs[-1] if self.bigs else None

  def offer(self, shadow=WHY):
    """What the join thread does with a ready link: the gate's answer, set with the link under the lock."""
    with self.s._lock:
      self.s._available = shadow is None
      self.s._shadow_why = shadow
      self.s._joined = (SimpleNamespace(dead=False, link=dict(ETH), close=lambda: None), 'spec')

  def frame(self, in_control: bool, dt: float = 0.05, x=None, t=None, data=None):
    self.s.in_control = in_control
    bufs = {'road': SimpleNamespace(data=bytearray(b'\x01\x02\x03\x04' if data is None else data))}
    out = self.s.run(bufs, {'t': np.zeros(3) if t is None else t}, {'x': np.ones(4) if x is None else x})
    self.clock.advance(dt)
    return out

  def close(self):
    self.s.close()
    self.s._thread.join(5)


class TestControlSaid(unittest.TestCase):
  """The fork's control_said(): what the once-a-minute line names, off the messages in_control() read."""

  def sm(self, enabled, mads, alive=True):
    data = {'carControl': SimpleNamespace(enabled=enabled), 'carControlSP': SimpleNamespace(mads=SimpleNamespace(enabled=mads))}
    return SimpleNamespace(__getitem__=None, data=data, all_alive=lambda s: alive, all_valid=lambda s: True)

  def adapter_with(self, sm):
    a = Adapter()
    if sm is not None:
      class SM(dict):
        pass
      d = SM(sm.data)
      d.all_alive, d.all_valid = sm.all_alive, sm.all_valid
      sm = d
    a._sm = sm
    return a

  def test_jetlink_has_it_and_join_hands_it_over(self):
    import inspect
    self.assertIn('control_said', interface.optional(interface.ModelSide))
    self.assertIn("control_said=getattr(op, 'control_said', None)", inspect.getsource(joining.join))
    self.assertEqual(interface.conformance(Adapter(), interface.Openpilot), [])

  def test_it_names_openpilot_and_mads(self):
    self.assertEqual(self.adapter_with(self.sm(False, True)).control_said(), 'openpilot 0, MADS 1')
    self.assertEqual(self.adapter_with(self.sm(True, True)).control_said(), 'openpilot 1, MADS 1')
    self.assertIn('late or invalid', self.adapter_with(self.sm(False, False, alive=False)).control_said())

  def test_nothing_read_or_a_failure_never_raises(self):
    self.assertIn('?', self.adapter_with(None).control_said())
    a = Adapter()
    a._sm = SimpleNamespace()   # not subscriptable
    self.assertIn('?', a.control_said())


class TestTheWindow(unittest.TestCase):
  """Nothing is swapped in while something is in control: a large model that may drive, or one in shadow."""

  def test_a_ready_link_waits_for_nothing_in_control(self):
    for shadow in (WHY, None):
      with self.subTest(shadow=shadow is not None):
        rig = Rig(self)
        rig.offer(shadow)
        for _ in range(50):
          self.assertNotEqual(rig.frame(True).get('from'), 'big')
        self.assertEqual(rig.bigs, [], 'a large model was swapped in with something in control')
        self.assertIsNotNone(rig.s._joined, 'the waiting link was taken')
        out = rig.frame(False)
        self.assertEqual(len(rig.bigs), 1, 'nothing in control and it still waited')
        self.assertEqual(out.get('from'), None if shadow else 'big')
        self.assertEqual(rig.s._shadowing, shadow)

  def test_the_bounds_on_a_shadow(self):
    self.assertEqual(joining.GATED_LOG_PERIOD, 60.0)
    self.assertEqual((joining.SHADOW_LET_GO_MAX, joining.SHADOW_RESTS_MAX, joining.SHADOW_LET_GO_BUDGET), (3, 2, 12))
    self.assertEqual((joining.SHADOW_CLEAN_SECONDS, joining.SHADOW_REST_QUIET), (30.0, 120.0))

  def test_a_shadow_that_keeps_failing_rests_and_then_stops_for_the_run(self):
    rig = Rig(self)
    let_gos = 0
    for _ in range(40):
      rig.clock.advance(5)
      rig.offer()
      rig.frame(False)
      if rig.s._shadowing is None:   # resting, or off for the run
        if rig.s._shadow_rest_until:
          rig.clock.t = max(rig.clock.t, rig.s._shadow_rest_until + 1)
          continue
        break
      rig.big.mode = 'prepare'
      rig.frame(True)
      let_gos += 1
      self.assertIsNone(rig.s._shadowing)
    self.assertEqual((let_gos, rig.s._shadow_rests), (joining.SHADOW_LET_GO_MAX * (joining.SHADOW_RESTS_MAX + 1), joining.SHADOW_RESTS_MAX))
    self.assertIn('rests spent', rig.s._shadow_off)


class TestPublishedIsTheSmallModels(unittest.TestCase):
  """While an adversarial shadow swaps in and out, what is published is the small-only run's, bit for bit, every frame;
  nothing selfdrived reads moves; no reset or warm-up is armed."""

  MODES = (None, None, 'prepare', None, 'send', None, 'end', None, 'nan', None, 'hang', None, 'mutate', None, 'behind',
           None, 'held', None, 'slow', None)

  def test_bit_identical_every_frame(self):
    # the adversary keeps coming back: its streak and run budget are TestTheWindow's, not this test's
    for name, value in (('SHADOW_LET_GO_MAX', 10 ** 6), ('SHADOW_LET_GO_BUDGET', 10 ** 6)):
      p = mock.patch.object(joining, name, value)
      p.start()
      self.addCleanup(p.stop)
    for warm in (False, True):
      with self.subTest(warm=warm):
        rig = Rig(self, warm=warm)
        ref = Small()
        tracker = events.SwapEvents(0.05)
        rng = np.random.default_rng(7)
        frames = swaps = 0
        for frame in range(600):
          waiting = rig.s._shadowing is None
          if rig.s._joined is None and waiting:
            rig.offer()
          if rig.big is not None and not waiting:
            rig.big.mode = self.MODES[frame % len(self.MODES)] if frame % 7 == 0 else None
          x, t, data = rng.standard_normal(4), rng.standard_normal(3), bytearray(rng.bytes(8))
          want = ref.run({'road': SimpleNamespace(data=bytearray(data))}, {'t': t.copy()}, {'x': x.copy()})
          # in control but for the frame that takes it up
          got = rig.frame(not waiting, x=x, t=t, data=data)
          swaps += rig.s._shadowing is not None and waiting
          frames += 1
          self.assertEqual(got['n'], want['n'], f'frame {frame}: a small model run was skipped or doubled')
          self.assertEqual(got['plan'].tobytes(), want['plan'].tobytes(), f'frame {frame}: published differs')
          # what selfdrived and the runtime record read
          self.assertFalse(rig.s.chestnut)
          self.assertEqual(rig.s.big_model_state, 'joining')
          self.assertFalse(rig.s.big_model_available)
          self.assertIs(rig.s._active, rig.small)
          self.assertFalse(any(tracker.update(True, rig.s.chestnut, True, rig.s.big_model_state)), f'frame {frame}')
          record = rig.s._runtime(0, {}, {}, False)
          self.assertFalse(record['active'])
          self.assertNotEqual(record['state'], 'running')
          # nothing of a hand-back is armed for a shadow
          self.assertEqual(rig.small.resets, 0)
          self.assertEqual(rig.s._fade, 0)
          self.assertIsNone(rig.s._cold)
          self.assertTrue(rig.s._loading)
          self.assertEqual((rig.s._drops, rig.s._lags, rig.s._failures), (0, 0, 0))
        self.assertEqual(rig.small.calls, frames)
        self.assertGreaterEqual(swaps, 10, 'the adversary did not swap in and out often enough to mean anything')
        self.assertGreaterEqual(rig.s._shadow_let_gos_run, 8)


class TestTheWindowLines(unittest.TestCase):
  """Why a ready link is not driving: the panel's ready line, the once-a-minute waiting line and its seconds (jetlinkLink's
  ready_gated_s), and the link-not-ready line's carrier."""

  def test_the_panel_says_what_opens_the_window(self):
    self.assertEqual(joining.READY, 'switches when openpilot and MADS are both off')
    self.assertNotIn('re-engage', joining.READY)

  def test_a_ready_link_waiting_for_the_window_says_so_once_a_period_and_counts_it(self):
    client = SimpleNamespace(dead=False, link=None, close=lambda: None, ping=lambda **k: 0.0, state_rx=None)
    said = mock.Mock(return_value='openpilot 0, MADS 1')
    progress, log = mock.MagicMock(), Log()
    with mock.patch.object(joining, 'KEEPALIVE_PERIOD', 0.02), mock.patch.object(joining, 'GATED_LOG_PERIOD', 0.2), \
         mock.patch.object(joining.gadget, 'RECORD_PERIOD', 3600.0), \
         mock.patch.object(joining.gadget, 'MODELD', Path(tempfile.mkdtemp()) / 'modeld.json'):
      s = joining.JoiningModelState(Small(), lambda should_stop=None: (client, 'spec'), lambda c, sp: Big(),
                                    progress=progress, log=log, control_said=said)
      try:
        s.in_control = True
        time.sleep(0.75)
        lines = [line for line in log.said() if 'waiting for nothing in control' in line]
        self.assertGreaterEqual(len(lines), 2, log.said())
        self.assertLessEqual(len(lines), 4, lines)
        self.assertIn('(openpilot 0, MADS 1)', lines[0])
        self.assertRegex(lines[0], r'^jetlink: link ready \d+ s, waiting for nothing in control \(')
        gated = s._ready_gated_s
        self.assertGreater(gated, 0.4)
        s.in_control = False
        time.sleep(0.3)   # nothing in control: no swap here (no frames run), and no more counted
        self.assertLess(s._ready_gated_s - gated, 0.05)
        # the panel's line for it (_report: stage, no fraction, the line, the code)
        self.assertTrue(any(c.args[:3] == ('connect', 0.0, joining.READY) and c.kwargs.get('code') == 'ready_waiting_window'
                            for c in progress.report.call_args_list), progress.report.call_args_list)
      finally:
        s.close()
        s._thread.join(5)

  def test_jetlink_link_carries_the_seconds_it_waited(self):
    rig = Rig(self)
    sink = mock.Mock()
    rig.s._link_event = sink
    rig.s._ready_gated_s = 12.34
    gadget.write_record(gadget.STATUS, {'at': time.monotonic(), 'link': 'cable', 'medium': 'eth',
                                        'eth': {'carrier': True, 'ready_gated_s': 'not the record\'s'}})
    with mock.patch.object(gadget, 'owner_alive', return_value=True):
      rig.s._log_link()
    fields = sink.call_args.kwargs
    self.assertEqual(fields['ready_gated_s'], 12.3)
    self.assertIs(fields['carrier'], True)

  def test_a_link_not_ready_line_says_the_adapter_has_no_carrier(self):
    tmp = Path(tempfile.mkdtemp())
    cases = (('eth', {'carrier': False}, True), ('eth', {'carrier': True}, False), ('usb', None, False),
             ('eth', {}, False), (None, None, False))
    for medium, eth, suffixed in cases:
      with self.subTest(medium=medium, eth=eth):
        with mock.patch.object(gadget, 'STATUS', tmp / f'status-{medium}-{eth}.json'), \
             mock.patch.object(link, 'CONNECT_TIMEOUT', 0.15), mock.patch.object(link, 'CONNECT_DELAY', 0.05):
          if medium is not None:
            record = {'at': time.monotonic(), 'link': 'cable', 'medium': medium}
            if eth is not None:
              record['eth'] = eth
            gadget.write_record(gadget.STATUS, record)
          log = Log()
          lk = SimpleNamespace(log=log, open=mock.Mock(side_effect=TimeoutError('no phone dialed in 8 s')))
          with self.assertRaises(TimeoutError):
            link.connect_patiently(lk)
          lines = [line for line in log.said() if 'link not ready' in line]
          self.assertTrue(lines)
          for line in lines:
            self.assertTrue(line.startswith('jetlink: link not ready (no phone dialed in 8 s), retrying'), line)
            self.assertEqual(line.endswith(link.NO_CARRIER), suffixed, line)
          if not suffixed:
            # no suffix and no stray argument
            self.assertTrue(all(line[2] == "jetlink: link not ready (%s), retrying" for line in log.lines))
    self.assertEqual(link.NO_CARRIER, '; the Ethernet adapter has no carrier (nothing linked at the far end)')


# -- a real socket pair, and a phone that goes silent mid-run ---------------------------------------------------------

def _spec() -> ModelSpec:
  # the jetlink suite's own (tests/test_protocol.py _spec)
  return ModelSpec(sha256='a' * 64, nbytes=765953504, frame_skip=4,
                   input_shapes={'img': (1, 12, 128, 256), 'big_img': (1, 12, 128, 256), 'desire_pulse': (1, 33, 8),
                                 'traffic_convention': (1, 2), 'action_t': (1, 2), 'features_buffer': (1, 32, 32, 512)},
                   output_shapes={'outputs': (1, 18452)}, output_slices={'hidden_state': slice(2066, 18450)},
                   checkpoint=None)


class Phone:
  """The phone's end of the cable over loopback TCP: every dial accepted and served on its own thread, each frame
  answered with its frame id; `quiet` stops the next frame's reader for that long (not reading, not answering), as a
  phone whose app stops taking frames, and `late` every answer. `left`: each LEAVE it was sent, with the dial it came
  over and the frames that dial had carried."""

  def __init__(self, spec):
    self.spec = spec
    self.srv = TcpTransport.listen('127.0.0.1', 0, backlog=4)
    self.port = self.srv.getsockname()[1]
    self.dials = 0
    self.quiet = self.late = 0.0
    self.quiet_at = None
    self.left: list = []
    self._stop = threading.Event()
    threading.Thread(target=self._accept, daemon=True).start()

  def _accept(self):
    self.srv.settimeout(0.1)
    while not self._stop.is_set():
      try:
        sock, _ = self.srv.accept()
      except OSError:
        continue
      self.dials += 1
      threading.Thread(target=self._serve, args=(TcpTransport(sock),), daemon=True).start()

  def _serve(self, t):
    dial, frames = self.dials, 0
    try:
      while not self._stop.is_set():
        try:
          msg = t.recv(timeout=0.2)
        except LinkTimeout:
          continue
        if msg.msg_type == P.Msg.LEAVE:
          self.left.append((dial, frames, json.loads(bytes(msg.payload))))
        if msg.msg_type != P.Msg.INFER_REQ:
          continue
        frames += 1
        frame_id = P.unpack_infer_req(msg.payload)[0]
        if self.quiet:
          quiet, self.quiet = self.quiet, 0.0
          self.quiet_at = time.monotonic()
          time.sleep(quiet)
        time.sleep(self.late)
        payload = P.pack_infer_resp(frame_id, P.Status.OK, 0, 0, 0) + np.full(self.spec.reply_nelem, frame_id,
                                                                               np.float32).tobytes()
        t.send(P.Msg.INFER_RESP, msg.seq, (payload,))
    except (TimeoutError, LinkError, OSError):
      pass
    finally:
      t.close()

  def dial(self, should_stop=None):
    client = JetlinkClient(TcpTransport.connect('127.0.0.1', self.port), want_hidden=False)
    client.spec = self.spec
    client.deadline = link.INFERENCE_TIMEOUT
    return client, self.spec

  def close(self):
    self._stop.set()
    self.srv.close()


class Shadow:
  """The large model in shadow over the production client, its frame split as JetlinkModelState splits it: a drain in
  prepare, a frame it can do without once it has an output (skip_if_busy), and an end that waits at most io_wait."""

  def __init__(self, client, spec):
    self.client, self.spec = client, spec
    self.lat_delay, self.chestnut, self.behind, self.held = 0.0, True, None, False
    self.io_wait = None
    self.n = 0
    self.seq = None

  def prepare(self, bufs, transforms, inputs):
    self.n += 1
    self.client.drain()

  def send(self):
    self.seq = self.client.infer_begin(bytes(self.spec.warped_nbytes), bytes(self.spec.packed_nbytes), frame_id=self.n,
                                       skip_if_busy=self.client.last_output is not None, deadline=0.046)
    self.held = self.seq is None

  def end(self):
    if self.seq is not None:
      self.held = self.client.infer_end(self.seq, hold=self.io_wait or 0.046) is None

  def close(self):
    self.client.close()


class TestASilentPhone(unittest.TestCase):
  """The phone goes silent for 0.3 s while its large model runs in shadow: the link is abandoned at the client's 0.2 s, the
  shadow let go without the small model's frame waiting on it, the phone dialed again after the back-off, and the shadow back
  in. Real loopback sockets and the production client; the frame thread at 20 Hz in real time."""

  def test_it_is_let_go_and_comes_back(self):
    phone = Phone(_spec())
    self.addCleanup(phone.close)
    tmp = Path(tempfile.mkdtemp())
    log = Log()
    for p in (mock.patch.object(joining, 'KEEPALIVE_PERIOD', 30.0), mock.patch.object(gadget, 'RECORD_PERIOD', 3600.0),
              mock.patch.object(gadget, 'MODELD', tmp / 'modeld.json'), mock.patch.object(gadget, 'STATUS', tmp / 's.json'),
              mock.patch.object(gadget, 'host_attached', return_value=True),
              mock.patch.object(gadget, 'cc_orientation', return_value=None),
              # what a shadow may cost is bounded elsewhere: here a loaded test machine must not let it go
              mock.patch.object(joining, 'SHADOW_COST_BUDGET', 10.0), mock.patch.object(joining, 'SHADOW_STEP_BUDGET', 10.0)):
      p.start()
      self.addCleanup(p.stop)
    s = joining.JoiningModelState(Small(), phone.dial, lambda client, sp: Shadow(client, sp), progress=mock.MagicMock(),
                                  log=log, shadow=lambda client: WHY)
    self.addCleanup(lambda: (s.close(), s._thread.join(5)))
    s.in_control = False
    ref = Small()
    first = lost_at = back_at = None
    start = time.monotonic()
    while time.monotonic() - start < 12.0 and back_at is None:
      t0 = time.monotonic()
      was = s._shadowing is not None
      got, want = s.run({}, {}, {'x': np.ones(4)}), ref.run({}, {}, {'x': np.ones(4)})
      self.assertEqual(got['plan'].tobytes(), want['plan'].tobytes())
      now = time.monotonic()
      if s._shadowing is not None and not was:
        first, back_at = (now, None) if first is None else (first, now)
      if was and s._shadowing is None and lost_at is None:
        lost_at = now
      if first is not None and phone.quiet_at is None and now - first > 1.0:
        phone.quiet = 0.3
      self.assertLess(now - t0, 0.1, 'a frame waited on the silent phone')
      time.sleep(max(0.0, 0.05 - (time.monotonic() - t0)))
    self.assertIsNotNone(lost_at, 'the silent phone was never let go')
    # abandoned at the client's 0.2 s deadline (its oldest frame sent just before the silence), the frame after it at
    # 20 Hz, not when the phone's 0.3 s silence was over
    self.assertLess(lost_at - phone.quiet_at, 0.3)
    self.assertGreaterEqual(lost_at - phone.quiet_at, 0.15)
    self.assertTrue([line for line in log.lines if 'in 0.2s; link abandoned' in (line[4] or '')], log.said())
    self.assertIsNotNone(back_at, 'the shadow did not come back')
    self.assertEqual(phone.dials, 2, 'the phone was not dialed again')
    self.assertGreaterEqual(back_at - lost_at, joining.REJOIN_DELAY_QUICK - 0.06)
    self.assertEqual((s._drops, s._lags, s._failures), (0, 0, 0))


class TestLinkOffIsUnchanged(DefaultOff, unittest.TestCase):
  """With the link off nothing asks the fork what is in control."""

  def setUp(self):
    super().setUp()
    spy = mock.patch.object(Adapter, 'control_said', autospec=True)
    self.asked = spy.start()
    self.addCleanup(spy.stop)

  def test_no_setting_is_off(self):
    super().test_no_setting_is_off()
    self.asked.assert_not_called()

  def test_zero_is_off(self):
    super().test_zero_is_off()
    self.asked.assert_not_called()


if __name__ == '__main__':
  unittest.main()

"""The shadow comes back while engaged (FORK.md row 204; F-JETLINK-LARGE-MODEL-2026-12-21 J1 + J3).

J1: with /data/jetlink_shadow_engaged_on present, the adapter's shadow_while_engaged() says True and the vendored jetlink
swaps a phone's large model that runs in SHADOW (its link may not drive) in while openpilot or MADS is in control, and
back in after a let-go or a link loss, at most once every joining.SHADOW_ENGAGED_RETRY in control. A link that may drive
keeps the window (nothing in control) whatever is set, and a shadow never publishes, never reads 'ready' or 'running',
never arms a reset, a warm-up or a fade. J3: the panel's ready line, a once-a-minute line while a ready link waits for
nothing in control, the seconds it waited (jetlinkLink ready_gated_s), and a link-not-ready line that says the Ethernet
adapter has no carrier.

OFF: the file absent, the member answers False, and the frame path is the base build's (4b119c7638, vendored jetlink
12d58d18) call for call: OffIsTheBaseBuild loads that joining.py with `git show` and compares model calls, published
frames and the frame thread's log over seeded runs. Pure Python and loopback sockets: no native params library, no model;
the comma's records are a temporary directory's, never the machine's.
"""
import os
import random
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np

import jetlink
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
# read at import, before any test patches it; getattr so the base build's adapter fails the tests, not the collection
SHIPPED_FLAG = getattr(jetlink_adapter, 'SHADOW_ENGAGED_FLAG', None)
TREE = Path(__file__).resolve().parents[4]
# the car's build this lane is cut from, and its vendored jetlink/ tree
BASE = '4b119c7638f67e578620d66762fb285b6202a810'
ETH = {'kind': 'cable', 'medium': 'eth', 'eth_mbps': 2500, 'eth_driver': 'r8152'}
WHY = "the phone's cable is a USB Ethernet adapter (test) and the fork's Ethernet drive switch (ethernet_drive) is off"
ENGAGED_LINE = "jetlink: the large model runs in shadow while openpilot is in control (shadow_while_engaged)"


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
  """A joining model (lane's, or `mod`'s) with the test's clock, a small model, large models it builds and links the
  test hands over."""

  def __init__(self, test, mod=joining, member=True, warm=False, said=None):
    self.test, self.mod = test, mod
    self.clock = Clock()
    tmp = Path(tempfile.mkdtemp())
    for target, name, value in ((mod, 'time', TimeProxy(self.clock)), (mod, 'SMALL_WARMUP_FRAMES', 0),
                                (gadget, 'RECORD_PERIOD', 3600.0), (gadget, 'MODELD', tmp / 'modeld.json'),
                                (gadget, 'STATUS', tmp / 'status.json')):
      p = mock.patch.object(target, name, value)
      p.start()
      test.addCleanup(p.stop)
    self.small = Small()
    self.log = Log()
    self.bigs: list = []
    self.member = member if callable(member) or member is None else mock.Mock(return_value=member)
    kwargs = {}
    if 'shadow_engaged' in mod.JoiningModelState.__init__.__code__.co_varnames:
      kwargs.update(shadow_engaged=self.member, control_said=said)
    self.s = mod.JoiningModelState(self.small, blocked, self.build, reset_small=self.small.reset, progress=mock.MagicMock(),
                                   log=self.log, shadow=lambda client: WHY, warm_handback=warm, **kwargs)
    test.addCleanup(self.close)

  def build(self, client, spec):
    big = Big(self.clock)
    self.bigs.append(big)
    return big

  @property
  def big(self):
    return self.bigs[-1] if self.bigs else None

  def offer(self, shadow=WHY):
    """What the join thread does with a ready link: the gate's answer and, for a shadow, the member's (the lane's own
    _may_shadow_engaged), set with the link under the lock."""
    s = self.s
    engaged = shadow is not None and hasattr(s, '_may_shadow_engaged') and s._may_shadow_engaged()
    with s._lock:
      s._available = shadow is None
      s._shadow_why = shadow
      if hasattr(s, '_shadow_engaged'):
        s._shadow_engaged = engaged
      s._joined = (SimpleNamespace(dead=False, link=dict(ETH), close=lambda: None), 'spec')

  def frame(self, in_control: bool, dt: float = 0.05, x=None, t=None, data=None):
    self.s.in_control = in_control
    bufs = {'road': SimpleNamespace(data=bytearray(b'\x01\x02\x03\x04' if data is None else data))}
    out = self.s.run(bufs, {'t': np.zeros(3) if t is None else t}, {'x': np.ones(4) if x is None else x})
    self.clock.advance(dt)
    return out

  def close(self):
    self.s.close()
    self.s._thread.join(5)


def swaps_in_control(rig: Rig) -> int:
  return sum(1 for line in rig.log.said() if line == ENGAGED_LINE)


class TestThePinnedJetlinkHasIt(unittest.TestCase):
  def test_the_members_exist_and_are_optional(self):
    for name in ('shadow_while_engaged', 'control_said'):
      self.assertIn(name, interface.members(interface.ModelSide))
      self.assertIn(name, interface.optional(interface.ModelSide))
      self.assertEqual(list(interface.members(interface.ModelSide)[name].parameters), [])

  def test_the_joining_model_takes_them_off_by_default_and_join_wires_them(self):
    import inspect
    params = inspect.signature(joining.JoiningModelState).parameters
    self.assertIsNone(params['shadow_engaged'].default)
    self.assertIsNone(params['control_said'].default)
    source = inspect.getsource(joining.join)
    self.assertIn("shadow_engaged=getattr(op, 'shadow_while_engaged', None)", source)
    self.assertIn("control_said=getattr(op, 'control_said', None)", source)

  def test_the_constants(self):
    self.assertEqual(joining.SHADOW_ENGAGED_RETRY, 5.0)
    self.assertEqual(joining.GATED_LOG_PERIOD, 60.0)
    # the stability lane's bounds, which bound an engaged shadow's run as they bound any shadow's
    self.assertEqual((joining.SHADOW_LET_GO_MAX, joining.SHADOW_RESTS_MAX, joining.SHADOW_LET_GO_BUDGET), (3, 2, 12))
    self.assertEqual((joining.SHADOW_CLEAN_SECONDS, joining.SHADOW_REST_QUIET), (30.0, 120.0))
    from jetlink.openpilot import model_state
    self.assertEqual(model_state.HOLDS_IN_A_ROW, 10)
    self.assertEqual(joining.WARM_MAX, 60)


class TestTheFileSwitch(unittest.TestCase):
  def setUp(self):
    self.flag = Path(tempfile.mkdtemp()) / 'jetlink_shadow_engaged_on'
    p = mock.patch.object(jetlink_adapter, 'SHADOW_ENGAGED_FLAG', self.flag)
    p.start()
    self.addCleanup(p.stop)

  def test_the_shipped_path(self):
    self.assertEqual(str(SHIPPED_FLAG), '/data/jetlink_shadow_engaged_on')

  def test_absent_is_off_present_is_on(self):
    self.assertIs(Adapter().shadow_while_engaged(), False)
    self.flag.write_text('')
    self.assertIs(Adapter().shadow_while_engaged(), True)
    self.flag.unlink()
    self.assertIs(Adapter().shadow_while_engaged(), False)

  def test_a_directory_or_a_failure_is_off(self):
    self.flag.mkdir()
    self.assertIs(Adapter().shadow_while_engaged(), False)
    with mock.patch.object(jetlink_adapter, 'SHADOW_ENGAGED_FLAG', SimpleNamespace(is_file=mock.Mock(side_effect=OSError))):
      self.assertIs(Adapter().shadow_while_engaged(), False)

  def test_it_still_conforms_and_no_param_is_added(self):
    self.assertEqual(interface.conformance(Adapter(), interface.Openpilot), [])
    header = (TREE / 'openpilot' / 'common' / 'params_keys.h').read_text()
    self.assertNotIn('ShadowEngaged', header)
    self.assertNotIn('shadow_engaged', jetlink_adapter.KEYS._fields)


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

  def test_it_names_openpilot_and_mads(self):
    self.assertEqual(self.adapter_with(self.sm(False, True)).control_said(), 'openpilot 0, MADS 1')
    self.assertEqual(self.adapter_with(self.sm(True, True)).control_said(), 'openpilot 1, MADS 1')
    self.assertIn('late or invalid', self.adapter_with(self.sm(False, False, alive=False)).control_said())

  def test_nothing_read_or_a_failure_never_raises(self):
    self.assertIn('?', self.adapter_with(None).control_said())
    a = Adapter()
    a._sm = SimpleNamespace()   # not subscriptable
    self.assertIn('?', a.control_said())


class TestTheGate(unittest.TestCase):
  """Test 1: a ready shadow link with something in control is swapped in only on the member's True; a link that may
  drive never is, whatever is set."""

  def test_a_shadow_swaps_in_while_engaged_only_on_the_members_yes(self):
    rig = Rig(self, member=True)
    rig.offer()
    rig.frame(True)
    self.assertIsNotNone(rig.s._shadowing, 'the shadow did not swap in while engaged')
    self.assertEqual(rig.s._shadow_swaps_engaged, 1)
    self.assertEqual(swaps_in_control(rig), 1)
    self.assertEqual(rig.member.call_count, 1)
    self.assertIs(rig.s._active, rig.small)

  def test_without_the_yes_it_waits_for_nothing_in_control(self):
    for answer in (False, None):
      with self.subTest(answer=answer):
        rig = Rig(self, member=answer)
        rig.offer()
        for _ in range(50):
          rig.frame(True)
        self.assertIsNone(rig.s._shadowing)
        self.assertIsNotNone(rig.s._joined, 'the waiting link was taken')
        self.assertEqual(rig.bigs, [])
        rig.frame(False)
        self.assertIsNotNone(rig.s._shadowing, 'nothing in control and it still waited')
        self.assertEqual(swaps_in_control(rig), 0)
        self.assertEqual(rig.s._shadow_swaps_engaged, 0)

  def test_a_link_that_may_drive_is_never_asked_and_keeps_the_window(self):
    rig = Rig(self, member=True)
    rig.offer(shadow=None)
    rig.member.assert_not_called()
    self.assertFalse(rig.s._shadow_engaged)
    for _ in range(50):
      self.assertNotEqual(rig.frame(True).get('from'), 'big')
    self.assertEqual(rig.bigs, [], 'a link that may drive was swapped in while engaged')
    self.assertEqual(rig.frame(False).get('from'), 'big', 'nothing in control and the driving link did not swap')

  def test_a_link_that_may_drive_keeps_the_window_even_with_a_yes_set(self):
    # belt and braces: the gate keys on the link's own drive-gate answer, not on the engaged answer alone, so even a
    # yes left set (a stale answer, a race) cannot swap a driving link in while something is in control
    rig = Rig(self, member=True)
    rig.offer(shadow=None)
    with rig.s._lock:
      rig.s._shadow_engaged = True
    for _ in range(20):
      self.assertNotEqual(rig.frame(True).get('from'), 'big')
    self.assertEqual(rig.bigs, [], 'a link that may drive was swapped in while engaged')
    self.assertIs(rig.s._active, rig.small)

  def test_the_real_join_thread_asks_once_per_shadow_link_and_never_for_a_driving_one(self):
    member = mock.Mock(return_value=True)
    for shadow, asked in ((WHY, 1), (None, 0)):
      with self.subTest(shadow=shadow is not None):
        client = SimpleNamespace(dead=False, link=dict(ETH), close=lambda: None, ping=lambda **k: 0.0, state_rx=None)
        member.reset_mock()
        with mock.patch.object(joining, 'KEEPALIVE_PERIOD', 30.0), mock.patch.object(joining.gadget, 'RECORD_PERIOD', 3600.0), \
             mock.patch.object(joining.gadget, 'MODELD', Path(tempfile.mkdtemp()) / 'modeld.json'):
          s = joining.JoiningModelState(Small(), lambda should_stop=None, client=client: (client, 'spec'),
                                        lambda c, sp: Big(), progress=mock.MagicMock(), log=Log(),
                                        shadow=lambda c, why=shadow: why, shadow_engaged=member)
          try:
            deadline = time.monotonic() + 5
            while s._joined is None and time.monotonic() < deadline:
              time.sleep(0.005)
            self.assertIsNotNone(s._joined)
            self.assertEqual(member.call_count, asked)
            self.assertIs(s._shadow_engaged, shadow is not None)
          finally:
            s.close()
            s._thread.join(5)


class TestTheMembersAnswer(unittest.TestCase):
  """Test 3: a raise, 1, 'True', None or False is off; True and nothing else is on. Said once per distinct refusal."""

  def test_only_true_is_a_yes(self):
    for answer, on, said in ((True, True, False), (False, False, False), (None, False, False), (1, False, True),
                             ('True', False, True), (np.bool_(True), False, True), (RuntimeError('broken'), False, True)):
      with self.subTest(answer=repr(answer)):
        member = mock.Mock(side_effect=answer) if isinstance(answer, Exception) else mock.Mock(return_value=answer)
        rig = Rig(self, member=member)
        rig.offer()
        rig.offer()
        self.assertIs(rig.s._shadow_engaged, on)
        errors = [line for line in rig.log.lines if line[1] == 'error' and 'shadow_while_engaged' in line[2]]
        self.assertEqual(len(errors), 1 if said else 0, errors)
        rig.frame(True)
        self.assertEqual(rig.s._shadowing is not None, on)


class TestTheRetry(unittest.TestCase):
  """Test 2: a let-go while engaged is swapped back in no sooner than SHADOW_ENGAGED_RETRY; a rest ends while engaged;
  the run budget of 12 stops it for the run."""

  def test_a_let_go_while_engaged_comes_back_after_the_retry(self):
    for mode in ('prepare', 'send', 'end', 'nan', 'behind', 'slow'):
      with self.subTest(mode=mode):
        rig = Rig(self, member=True)
        rig.offer()
        rig.frame(True)
        self.assertIsNotNone(rig.s._shadowing)
        rig.big.mode = mode
        for _ in range(12 if mode == 'slow' else 1):
          rig.frame(True, dt=0.0)
          if rig.s._shadowing is None:
            break
        self.assertIsNone(rig.s._shadowing, f'not let go on {mode}')
        let_go_at = rig.clock()
        rig.clock.t = let_go_at + 1.0     # the join thread's quick retry: the link is ready again
        rig.offer()
        while rig.clock() < let_go_at + joining.SHADOW_ENGAGED_RETRY - 0.05:
          rig.frame(True)
          self.assertIsNone(rig.s._shadowing, f'back in {rig.clock() - let_go_at:.2f} s after the let-go')
        rig.clock.t = let_go_at + joining.SHADOW_ENGAGED_RETRY + 0.01
        rig.frame(True)
        self.assertIsNotNone(rig.s._shadowing, 'not back after the retry')
        self.assertEqual(swaps_in_control(rig), 2)

  def test_with_nothing_in_control_the_retry_does_not_hold_it(self):
    rig = Rig(self, member=True)
    rig.offer()
    rig.frame(True)
    rig.big.mode = 'prepare'
    rig.frame(True)
    self.assertIsNone(rig.s._shadowing)
    rig.clock.advance(1.0)
    rig.offer()
    rig.frame(False)
    self.assertIsNotNone(rig.s._shadowing, 'the engaged retry held a swap with nothing in control')

  def let_go(self, rig, in_control=True):
    rig.big.mode = 'prepare'
    rig.frame(in_control)
    self.assertIsNone(rig.s._shadowing)

  def swap(self, rig, in_control=True):
    rig.clock.advance(joining.SHADOW_ENGAGED_RETRY + 0.1)
    rig.offer()
    rig.frame(in_control)

  def test_a_rest_ends_while_engaged(self):
    rig = Rig(self, member=True)
    rig.offer()
    rig.frame(True)
    for _ in range(joining.SHADOW_LET_GO_MAX):
      self.let_go(rig)
      self.swap(rig)
    self.assertEqual(rig.s._shadow_rests, 1)
    self.assertIsNotNone(rig.s._shadow_off)
    self.assertIsNone(rig.s._shadowing, 'swapped in while resting')
    rested_at = rig.clock()
    while rig.clock() < rested_at + joining.SHADOW_REST_QUIET - 10:
      rig.frame(True, dt=1.0)
      self.assertIsNone(rig.s._shadowing)
    rig.clock.t = rested_at + joining.SHADOW_REST_QUIET + 1
    rig.frame(True)
    self.assertIsNone(rig.s._shadow_off, 'the rest did not end while engaged')
    self.assertIsNotNone(rig.s._shadowing, 'not back in after its rest, engaged')

  def test_the_run_budget_stops_it_for_the_run(self):
    rig = Rig(self, member=True)
    rig.offer()
    rig.frame(True)
    for _ in range(6):
      for _ in range(2):
        self.let_go(rig)
        self.swap(rig)
      # a clean stretch: the streak starts over, no rest spent
      rig.clock.advance(joining.SHADOW_CLEAN_SECONDS + 1)
      rig.frame(True)
    self.assertEqual(rig.s._shadow_let_gos_run, 12)
    self.assertEqual(rig.s._shadow_rests, 0)
    self.assertIn('let-gos are spent', rig.s._shadow_off or '')
    for in_control in (True, False):
      rig.clock.advance(600)
      rig.offer()
      for _ in range(20):
        rig.frame(in_control)
      self.assertIsNone(rig.s._shadowing, 'back in after its run budget was spent')


class TestPublishedIsTheSmallModels(unittest.TestCase):
  """Tests 4 and 5: while an adversarial shadow swaps in and out under something in control, what is published is the
  small-only run's, bit for bit, every frame; nothing selfdrived reads moves; no reset, warm-up or fade is armed."""

  MODES = (None, None, 'prepare', None, 'send', None, 'end', None, 'nan', None, 'hang', None, 'mutate', None, 'behind',
           None, 'held', None, 'slow', None)

  def test_bit_identical_every_frame(self):
    # the adversary keeps coming back: its streak and run budget are TestTheRetry's, not this test's
    for name, value in (('SHADOW_LET_GO_MAX', 10 ** 6), ('SHADOW_LET_GO_BUDGET', 10 ** 6)):
      p = mock.patch.object(joining, name, value)
      p.start()
      self.addCleanup(p.stop)
    for warm in (False, True):
      with self.subTest(warm=warm):
        rig = Rig(self, member=True, warm=warm)
        ref = Small()
        tracker = events.SwapEvents(0.05)
        rng = np.random.default_rng(7)
        frames = swaps = 0
        for frame in range(600):
          if rig.s._joined is None and rig.s._shadowing is None:
            rig.offer()
          if rig.big is not None and rig.s._shadowing is not None:
            rig.big.mode = self.MODES[frame % len(self.MODES)] if frame % 7 == 0 else None
          x, t, data = rng.standard_normal(4), rng.standard_normal(3), bytearray(rng.bytes(8))
          want = ref.run({'road': SimpleNamespace(data=bytearray(data))}, {'t': t.copy()}, {'x': x.copy()})
          was = rig.s._shadowing is not None
          got = rig.frame(True, dt=0.05 if frame % 50 else joining.SHADOW_ENGAGED_RETRY, x=x, t=t, data=data)
          swaps += rig.s._shadowing is not None and not was
          frames += 1
          self.assertEqual(got['n'], want['n'], f'frame {frame}: a small model run was skipped or doubled')
          self.assertEqual(got['plan'].tobytes(), want['plan'].tobytes(), f'frame {frame}: published differs')
          # what selfdrived and the runtime record read
          self.assertFalse(rig.s.chestnut)
          self.assertEqual(rig.s.big_model_state, 'joining')
          self.assertFalse(rig.s.big_model_available)
          self.assertIs(rig.s._active, rig.small)
          flags = tracker.update(True, rig.s.chestnut, True, rig.s.big_model_state)
          self.assertFalse(any(flags), f'frame {frame}: {flags}')
          record = rig.s._runtime(0, {}, {}, False)
          self.assertFalse(record['active'])
          self.assertNotEqual(record['state'], 'running')
          # nothing of a hand-back is armed for a shadow
          self.assertEqual(rig.small.resets, 0)
          self.assertFalse(rig.s._warming)
          self.assertIsNone(rig.s._bump)
          self.assertIsNone(rig.s._cold)
          self.assertTrue(rig.s._loading)
          self.assertEqual((rig.s._drops, rig.s._lags, rig.s._failures), (0, 0, 0))
        self.assertEqual(rig.small.calls, frames)
        self.assertGreaterEqual(swaps, 10, 'the adversary did not swap in and out often enough to mean anything')
        self.assertGreaterEqual(rig.s._shadow_let_gos_run, 8)


class TestTheWindowLines(unittest.TestCase):
  """J3: the panel's ready line, the once-a-minute waiting line and its seconds, the jetlinkLink keys, and the
  link-not-ready line's carrier."""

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

  def test_jetlink_link_carries_the_new_counts(self):
    rig = Rig(self, member=True)
    rig.offer()
    rig.frame(True)
    sink = mock.Mock()
    rig.s._link_event = sink
    rig.s._ready_gated_s = 12.34
    gadget.write_record(gadget.STATUS, {'at': time.monotonic(), 'link': 'cable', 'medium': 'eth',
                                        'eth': {'carrier': True, 'shadow_swaps_engaged': 'not the record\'s',
                                                'ready_gated_s': 'nor this'}})
    with mock.patch.object(gadget, 'owner_alive', return_value=True):
      rig.s._log_link()
    sink.assert_called()
    fields = sink.call_args.kwargs
    self.assertEqual(fields['shadow_swaps_engaged'], 1)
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
            # the base build's call, format and all
            self.assertTrue(all(line[2] == "jetlink: link not ready (%s), retrying" for line in log.lines))
    self.assertEqual(link.NO_CARRIER, '; the Ethernet adapter has no carrier (nothing linked at the far end)')


# -- test 6: a real socket pair, a phone that goes silent mid-run while engaged -------------------------------------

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
  phone whose app stops taking frames."""

  def __init__(self, spec):
    self.spec = spec
    self.srv = TcpTransport.listen('127.0.0.1', 0, backlog=4)
    self.port = self.srv.getsockname()[1]
    self.dials = 0
    self.quiet = 0.0
    self.quiet_at = None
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
    try:
      while not self._stop.is_set():
        try:
          msg = t.recv(timeout=0.2)
        except LinkTimeout:
          continue
        if msg.msg_type != P.Msg.INFER_REQ:
          continue
        frame_id = P.unpack_infer_req(msg.payload)[0]
        if self.quiet:
          quiet, self.quiet = self.quiet, 0.0
          self.quiet_at = time.monotonic()
          time.sleep(quiet)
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


class TestASilentPhoneWhileEngaged(unittest.TestCase):
  """Test 6: the phone goes silent 0.3 s mid-run with something in control: the link is abandoned at the client's
  0.2 s, the shadow let go, the phone dialed again after the back-off, and the shadow back in, still in control, at the
  engaged retry. Real loopback sockets and the production client; the frame thread at 20 Hz in real time."""

  def test_the_shadow_comes_back_while_engaged(self):
    spec = _spec()
    phone = Phone(spec)
    self.addCleanup(phone.close)
    tmp = Path(tempfile.mkdtemp())
    log = Log()
    patches = (mock.patch.object(joining, 'KEEPALIVE_PERIOD', 30.0), mock.patch.object(gadget, 'RECORD_PERIOD', 3600.0),
               mock.patch.object(gadget, 'MODELD', tmp / 'modeld.json'), mock.patch.object(gadget, 'STATUS', tmp / 's.json'),
               mock.patch.object(gadget, 'host_attached', return_value=True),
               mock.patch.object(gadget, 'cc_orientation', return_value=None))
    for p in patches:
      p.start()
      self.addCleanup(p.stop)
    small = Small()
    s = joining.JoiningModelState(small, phone.dial, lambda client, sp: Shadow(client, sp), progress=mock.MagicMock(),
                                  log=log, shadow=lambda client: WHY, shadow_engaged=lambda: True)
    self.addCleanup(lambda: (s.close(), s._thread.join(5)))
    s.in_control = True
    ref = Small()
    swaps, lost_at, back_at = [], None, None
    start = time.monotonic()
    silenced = False
    while time.monotonic() - start < 12.0:
      t0 = time.monotonic()
      was = s._shadowing is not None
      x = np.full(4, float(len(swaps)))
      got = s.run({}, {}, {'x': x})
      want = ref.run({}, {}, {'x': x.copy()})
      self.assertEqual(got['plan'].tobytes(), want['plan'].tobytes())
      now = time.monotonic()
      if s._shadowing is not None and not was:
        swaps.append(now)
        if lost_at is not None:
          back_at = now
          break
      if was and s._shadowing is None and lost_at is None:
        lost_at = now
      if len(swaps) == 1 and not silenced and now - swaps[0] > 1.0:
        silenced = True
        phone.quiet = 0.3
      self.assertLess(now - t0, 0.1, 'a frame waited on the silent phone')
      time.sleep(max(0.0, 0.05 - (time.monotonic() - t0)))
    self.assertTrue(swaps, 'the shadow never swapped in while engaged')
    self.assertIsNotNone(phone.quiet_at, 'the phone never went quiet')
    self.assertIsNotNone(lost_at, 'the silent phone was never let go')
    # abandoned at the client's 0.2 s deadline (its oldest frame sent just before the silence), the frame after it at
    # 20 Hz, not when the phone's 0.3 s silence was over
    self.assertLess(lost_at - phone.quiet_at, 0.3)
    self.assertGreaterEqual(lost_at - phone.quiet_at, 0.15)
    said = log.said()
    abandoned = [line[4] for line in log.lines if line[4] and line[4].startswith('LinkError')
                 and 'in 0.2s; link abandoned' in line[4]]
    self.assertTrue(abandoned, [line for line in log.lines if line[4]])
    self.assertIsNotNone(back_at, 'the shadow did not come back while engaged')
    self.assertEqual(phone.dials, 2, 'the phone was not dialed again')
    # no sooner than the engaged retry, and within the back-off (1 s quick) + a dial + the retry + slack
    self.assertGreaterEqual(back_at - lost_at, joining.SHADOW_ENGAGED_RETRY - 0.06)
    self.assertLess(back_at - lost_at, joining.SHADOW_ENGAGED_RETRY + joining.REJOIN_DELAY_QUICK + 1.0)
    self.assertEqual(s._shadow_swaps_engaged, 2)
    self.assertEqual(sum(1 for line in said if line == ENGAGED_LINE), 2)
    self.assertEqual((s._drops, s._lags, s._failures), (0, 0, 0))


# -- test 7: OFF is the base build, call for call -------------------------------------------------------------------

def base_joining():
  """The base build's joining.py (vendored jetlink 12d58d18), as a module of its own beside the lane's."""
  src = subprocess.run(['git', '-C', str(TREE), 'show', f'{BASE}:jetlink_repo/jetlink/openpilot/joining.py'],
                       capture_output=True, text=True, check=True).stdout
  mod = types.ModuleType('jetlink.openpilot.joining_base')
  mod.__file__ = f'<{BASE[:10]}:jetlink_repo/jetlink/openpilot/joining.py>'
  exec(compile(src, mod.__file__, 'exec'), mod.__dict__)
  return mod


def observed(s) -> tuple:
  """What anything outside the joining model reads of it after a frame: the accelerator state and modelV2.big
  selfdrived and the record see, the handover count modeld compares, what the panel offers, and the shadow's own
  state (running, resting or off, and why)."""
  return (s.big_model_state, s.chestnut, s.handovers, s._available, s._shadowing, s._shadow_off, s._shadow_rests,
          s._shadow_let_gos, s._shadow_let_gos_run, s._loading, s._failures, s._drops, s._lags)


def rest_in_control(test, mod, member) -> dict:
  """A shadow let go three times rests; its link is ready again and something is in control when the rest runs out.
  Off, as on the base build, the rest ends (and is said) on the first frame with nothing in control."""
  rig = Rig(test, mod=mod, member=member)
  out, states = [], []

  def frame(n, in_control, dt=0.05):
    rig.log.at = n
    result = rig.frame(in_control, dt=dt)
    out.append((result.get('from', 'small'), result['plan'].tobytes(), result['n']))
    states.append(observed(rig.s))

  n = 0
  rig.offer()
  frame(n, False)
  for _ in range(3):
    rig.big.mode = 'prepare'
    n += 1
    frame(n, False, dt=1.1)
    rig.offer()
    n += 1
    frame(n, False)
  for in_control, dt in [(True, 0.05)] * 10 + [(True, 121.0)] + [(True, 0.05)] * 10 + [(False, 0.05)] * 5:
    n += 1
    frame(n, in_control, dt)
  trace = {'published': out, 'states': states, 'log': rig.log.frame(),
           'calls': [('small', rig.small.calls, rig.small.resets)] + [tuple(b.calls) for b in rig.bigs]}
  rig.close()
  return trace


def drive(test, mod, seed: int, member, frames: int = 500) -> dict:
  """One seeded run: links handed over (shadow or not), something in control toggling, modeld's drop ratio moving, the
  large model misbehaving, the clock jumping across clean stretches and rests. The same draws every frame on every
  arm, so the arms see the same inputs for as long as they behave the same."""
  rng = random.Random(seed)
  rig = Rig(test, mod=mod, member=member, warm=bool(seed % 2))
  out, states, in_control = [], [], bool(seed % 3)
  modes = (None,) * 12 + ('held', 'behind', 'prepare', 'send', 'end', 'nan', 'slow', 'run')
  for frame in range(frames):
    rig.log.at = frame
    r_offer, r_kind, r_toggle, r_drop, r_mode, r_jump = (rng.random() for _ in range(6))
    if rig.s._joined is None and rig.s._big is None and r_offer < 0.15:
      rig.offer(shadow=WHY if r_kind < 0.75 else None)
    if r_toggle < 0.06:
      in_control = not in_control
    rig.s.frame_drop_ratio = 0.01 if r_drop < 0.01 else 0.005 if r_drop < 0.03 else 0.0
    if rig.big is not None:
      rig.big.mode = modes[int(r_mode * len(modes))]
    dt = 31.0 if r_jump < 0.01 else 121.0 if r_jump < 0.015 else 6.0 if r_jump < 0.03 else 0.05
    result = rig.frame(in_control, dt=dt, x=np.full(4, float(frame % 7)))
    out.append((result.get('from', 'small'), result['plan'].tobytes(), result['n']))
    states.append(observed(rig.s))
  calls = [('small', rig.small.calls, rig.small.resets)] + [tuple(b.calls) for b in rig.bigs]
  trace = {'published': out, 'calls': calls, 'log': rig.log.frame(), 'states': states,
           'swaps': len(rig.bigs), 'shadows': sum(1 for line in rig.log.said() if 'runs in shadow and will not drive' in line),
           'in_control_swaps': swaps_in_control(rig)}
  rig.close()
  return trace


class TestOffIsTheBaseBuild(unittest.TestCase):
  """Test 7: with the member answering False (the file absent) or no member at all, the lane's joining model makes the
  base build's calls, publishes its frames and says its frame-thread lines, over seeded runs with something in control
  toggling; and the same comparison sees the member's True (the positive control)."""

  SEEDS = range(24)

  @classmethod
  def setUpClass(cls):
    cls.base = base_joining()

  def test_off_is_the_base_call_for_call(self):
    totals = {'frames': 0, 'swaps': 0, 'shadows': 0}
    for seed in self.SEEDS:
      base = drive(self, self.base, seed, None)
      for name, member in (('member False', mock.Mock(return_value=False)), ('no member', None)):
        with self.subTest(seed=seed, arm=name):
          lane = drive(self, joining, seed, member)
          self.assertEqual(lane['calls'], base['calls'])
          self.assertEqual(lane['published'], base['published'])
          self.assertEqual(lane['log'], base['log'])
          self.assertEqual(lane['states'], base['states'])
          self.assertEqual(lane['in_control_swaps'], 0)
      totals['frames'] += len(base['published'])
      totals['swaps'] += base['swaps']
      totals['shadows'] += base['shadows']
    # the runs exercised what they claim to: swaps, shadows, let-gos
    self.assertGreater(totals['swaps'], 50, totals)
    self.assertGreater(totals['shadows'], 30, totals)
    said = f"{len(self.SEEDS)} seeds x 2 arms, {totals['frames']} frames, {totals['swaps']} swaps"
    print(f"\nOFF differential: {said} ({totals['shadows']} shadows) - identical to {BASE[:10]}", file=sys.stderr)

  def test_a_rest_that_runs_out_in_control_ends_as_on_the_base(self):
    base = rest_in_control(self, self.base, None)
    self.assertTrue(any('rest is over' in line[1] for line in base['log']), 'the scenario never rested')
    for name, member in (('member False', mock.Mock(return_value=False)), ('no member', None)):
      with self.subTest(arm=name):
        lane = rest_in_control(self, joining, member)
        self.assertEqual(lane['states'], base['states'])
        self.assertEqual(lane['log'], base['log'])
        self.assertEqual(lane['calls'], base['calls'])
        self.assertEqual(lane['published'], base['published'])

  def test_the_comparison_sees_the_yes(self):
    differ = 0
    for seed in self.SEEDS:
      base = drive(self, self.base, seed, None)
      lane = drive(self, joining, seed, mock.Mock(return_value=True))
      if lane['log'] != base['log'] or lane['calls'] != base['calls']:
        differ += 1
        self.assertGreater(lane['in_control_swaps'], 0)
    self.assertGreater(differ, len(self.SEEDS) // 2, 'the differential cannot see the switch on')


class TestLinkOffIsUnchanged(DefaultOff, unittest.TestCase):
  """With the link off nothing asks the new members, file or no file."""

  def setUp(self):
    super().setUp()
    self.asked = []
    for name in ('shadow_while_engaged', 'control_said'):
      spy = mock.patch.object(Adapter, name, autospec=True, return_value=True)
      self.asked.append(spy.start())
      self.addCleanup(spy.stop)

  def test_no_setting_is_off(self):
    super().test_no_setting_is_off()
    for asked in self.asked:
      asked.assert_not_called()

  def test_zero_is_off(self):
    super().test_zero_is_off()
    for asked in self.asked:
      asked.assert_not_called()


LINK_OFF = """
import sys
from openpilot.sunnypilot import jetlink_adapter as ja
model, small = object(), object()
assert ja.prepare(False) is False
assert ja.attach(model, small, 1928, 1208) is model
assert ja.reason() is None
assert ja.handed_over(model) is False
assert ja.state(model) == 'none'
assert ja.should_run(True, None, None) is False
import jetlink
print('jetlink', jetlink.__file__)
print('modules', ' '.join(sorted(m for m in sys.modules if m == 'jetlink' or m.startswith('jetlink.'))))
"""


class TestLinkOffImportsTheSame(unittest.TestCase):
  """With JetlinkLink at 0, a fresh interpreter running modeld's and hardwared's hooks imports exactly the jetlink
  modules it did on the base build's vendored jetlink: no new module, none of the link."""

  def fresh(self, jetlink_root: str) -> tuple[str, set]:
    lane_root = str(Path(jetlink.__file__).resolve().parents[1])
    path = [jetlink_root] + [p for p in sys.path if p and str(Path(p).resolve()) != lane_root]
    with tempfile.TemporaryDirectory() as root:
      Path(root, 'd').mkdir()
      Path(root, 'd', jetlink_adapter.KEYS.link).write_text('0')
      env = {**os.environ, 'PARAMS_ROOT': root, 'OPENPILOT_PREFIX': 'd', 'PYTHONDONTWRITEBYTECODE': '1',
             'PYTHONPATH': os.pathsep.join(path)}
      done = subprocess.run([sys.executable, '-B', '-c', LINK_OFF], env=env, capture_output=True, text=True, timeout=120)
    self.assertEqual(done.returncode, 0, done.stderr)
    lines = dict(line.split(' ', 1) for line in done.stdout.splitlines() if ' ' in line)
    return lines['jetlink'], set(lines.get('modules', '').split())

  def test_the_same_modules_as_the_base(self):
    with tempfile.TemporaryDirectory() as tmp:
      archive = subprocess.run(['git', '-C', str(TREE), 'archive', BASE, 'jetlink_repo/jetlink'], capture_output=True,
                               check=True).stdout
      subprocess.run(['tar', '-x', '-C', tmp], input=archive, check=True)
      base_file, base_modules = self.fresh(str(Path(tmp, 'jetlink_repo')))
      self.assertTrue(base_file.startswith(tmp), base_file)
      lane_file, lane_modules = self.fresh(str(Path(jetlink.__file__).resolve().parents[1]))
    self.assertFalse(lane_file.startswith(tmp))
    self.assertEqual(lane_modules, base_modules)
    never = {'jetlink.comma.ethernet', 'jetlink.comma.owner', 'jetlink.openpilot.joining', 'jetlink.openpilot.link',
             'jetlink.openpilot.model_state'}
    self.assertEqual(lane_modules & never, set())


if __name__ == '__main__':
  unittest.main()

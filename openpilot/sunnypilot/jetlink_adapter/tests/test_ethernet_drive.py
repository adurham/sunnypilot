"""The drive gate (FORK.md row 188): the vendored jetlink runs the phone's large model in SHADOW over a phone's cable the
comma cannot say is the gadget's (a USB Ethernet adapter on the port, or no live gadget owner saying the gadget's), and
nothing switches that off. Until 2026-12-29 the file /data/jetlink_ethernet_drive_on did; a phone on an adapter drives once
it proves who it is, which no phone app can do yet (review J6). The gadget's cable (a live owner on the gadget, nothing on
the port) drives as before, the gate is asked once per ready link, and with the link off nothing of the link is even
imported. Pure Python: no native params library, no model. The comma's records are a temporary directory's, never the
machine's.
"""
import inspect
import os
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import jetlink
from jetlink.comma import ethernet, gadget
from jetlink.openpilot import joining, link

from openpilot.sunnypilot import jetlink_adapter

OPENPILOT = Path(__file__).resolve().parents[3]  # .../openpilot
ETH = {'kind': 'cable', 'medium': 'eth', 'eth_mbps': 2500, 'eth_driver': 'r8152'}
GADGET = {'kind': 'cable', 'usb_speed': 'super-speed'}


class FakeComma:
  """What jetlink's drive gate reads of the comma (link.cable_carrier), under a temporary directory: the gadget owner's
  status record (gadget.STATUS) and the USB-C port's netdevs (ethernet.NET)."""

  def __init__(self, test: unittest.TestCase):
    self.root = Path(tempfile.mkdtemp())
    for target, name, value in ((gadget, 'STATUS', self.root / 'status.json'), (ethernet, 'NET', self.root / 'net')):
      p = mock.patch.object(target, name, value)
      p.start()
      test.addCleanup(p.stop)

  def owner(self, medium, alive=True):
    """The owner's record: 'usb' the gadget's cable, 'eth' a USB Ethernet adapter's."""
    gadget.write_record(gadget.STATUS, {'at': time.monotonic() - (0 if alive else 60), 'link': 'cable', 'medium': medium})

  def adapter(self, name='eth1', driver='r8152'):
    """An RTL8156 on the USB-C port's controller (ethernet.USB_ROOT), bound to `driver`."""
    iface = self.root / 'devices' / 'a600000.ssusb' / 'usb1' / '1-1' / '1-1:1.0'
    iface.mkdir(parents=True)
    (self.root / 'drivers' / driver).mkdir(parents=True)
    (iface / 'driver').symlink_to(self.root / 'drivers' / driver)
    (iface.parent / 'idVendor').write_text('0bda\n')
    (iface.parent / 'idProduct').write_text('8156\n')
    (self.root / 'net' / name).mkdir(parents=True)
    (self.root / 'net' / name / 'device').symlink_to(iface, target_is_directory=True)


class TestThePinnedJetlinkHasIt(unittest.TestCase):
  def test_the_joining_model_has_the_gate_and_join_wires_it(self):
    params = inspect.signature(joining.JoiningModelState).parameters
    self.assertIsNone(params['shadow'].default, 'a joining model built without a gate must drive as before')
    self.assertIn('shadow=links.drive_gate,', inspect.getsource(joining.join))
    # 'ready' offers the driver a switch: a shadow reads 'joining'
    self.assertIn("if self._shadowing is not None:\n      # built and answering, and it never lands",
                  inspect.getsource(joining.JoiningModelState.big_model_state.fget))

  def test_no_file_switches_anything(self):
    # the three that did (FORK.md rows 166, 188 and 204), and the params jetlink would have read in their place
    sources = [*Path(jetlink.__file__).parent.rglob('*.py'), *Path(jetlink.__file__).parent.rglob('*.sh'),
               *Path(jetlink_adapter.__file__).parent.glob('*.py')]
    self.assertGreater(len(sources), 30, 'control: this no longer finds the sources')
    for name in ('jetlink_bumpless_on', 'jetlink_ethernet_drive_on', 'jetlink_shadow_engaged_on', 'JetlinkEthernetDrive'):
      self.assertEqual([p.name for p in sources if name in p.read_text()], [], name)
    self.assertNotIn('JetlinkEthernetDrive', (OPENPILOT / 'common' / 'params_keys.h').read_text())

  def test_the_car_lineage_is_kept(self):
    # what the car's jetlink runs and upstream's does not: hold-run-10, the warm-up and its cap
    from jetlink.openpilot import model_state
    self.assertEqual(model_state.HOLDS_IN_A_ROW, 10)
    self.assertEqual((joining.WARM_MAX, joining.WARM_QUIET), (60, 20))
    self.assertTrue(callable(getattr(joining, 'warm_handback', None)))

  def test_the_shadow_is_bounded_and_latched(self):
    # R2: what a shadow may cost the small model's frame, its waits on the link, its let-gos in one modeld run
    self.assertEqual((joining.SHADOW_COST_BUDGET, joining.SHADOW_IO_WAIT, joining.SHADOW_LET_GO_MAX), (0.010, 0.005, 3))
    self.assertEqual(joining.SHADOW_STEP_BUDGET, 0.046)
    self.assertEqual(joining.SHADOW_SWAP_DROP_RATIO, joining.DROP_LIMIT / 2)


class TestTheGateThroughJetlink(unittest.TestCase):
  """link.drive_gate, the vendored jetlink's own, over a fake comma: a phone's cable the comma cannot say is the gadget's
  runs in shadow; the gadget's cable and every other link drive as before."""

  def setUp(self):
    self.comma = FakeComma(self)

  def gate(self, said):
    return link.drive_gate(SimpleNamespace(link=None if said is None else dict(said)))

  def test_an_ethernet_cable_is_a_shadow(self):
    self.comma.adapter()
    self.comma.owner('eth')
    self.assertIn('USB Ethernet adapter (eth1 on r8152 on the USB-C port), and over one the phone cannot prove who it is yet',
                  self.gate(ETH))

  def test_the_gadget_and_every_other_link_drive_as_before(self):
    self.comma.owner('usb')
    for said in (GADGET, {'kind': 'cable'}, {'kind': 'usb', 'usb_speed': 'super-speed'}, {'kind': 'tcp'}, {}, None):
      self.assertIsNone(self.gate(said), said)

  def test_a_cable_the_comma_cannot_say_is_the_gadgets_is_a_shadow(self):
    # R2, fail closed: no live owner record, a stale one, or an adapter on the port whatever the owner says
    for case in ('no owner', 'stale owner', 'adapter on the port'):
      with self.subTest(case=case):
        gadget.STATUS.unlink(missing_ok=True)
        if case == 'stale owner':
          self.comma.owner('usb', alive=False)
        elif case == 'adapter on the port':
          self.comma.owner('usb')
          self.comma.adapter()
        self.assertIn('USB Ethernet adapter', self.gate(GADGET) or '', case)

  def test_an_owner_that_says_ethernet_is_a_shadow_whatever_the_hello_said(self):
    self.comma.owner('eth')
    for said in (GADGET, {'kind': 'cable'}):
      self.assertIsNotNone(self.gate(said), said)


class Model:
  """A small or large model that says which it is and counts its frames; `raises` ends its link on the next one."""

  def __init__(self, name):
    self.name, self.calls, self.lat_delay, self.chestnut, self.behind, self.held = name, 0, 0.0, name == 'big', None, False
    self.client, self.raises = SimpleNamespace(dead=False, link=dict(ETH)), None

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    if self.raises:
      raise RuntimeError(self.raises)
    self.calls += 1
    return {'from': self.name}


class TestTheGateInTheJoiningModel(unittest.TestCase):
  """The acceptance, through the vendored joining model with jetlink's own gate over a fake comma."""

  def joining(self, said, gate=link.drive_gate):
    """The joining model over a link whose hello said `said`, joined; and the large models it builds."""
    small, bigs = Model('small'), []
    for target, name, value in ((joining, 'SMALL_WARMUP_FRAMES', 0), (joining, 'REJOIN_DELAY_QUICK', 0.01),
                                (gadget, 'RECORD_PERIOD', 3600.0), (gadget, 'MODELD', Path(tempfile.mkdtemp()) / 'modeld.json')):
      p = mock.patch.object(target, name, value)
      p.start()
      self.addCleanup(p.stop)
    joined = SimpleNamespace(link=dict(said), close=lambda: None, ping=lambda **k: None)

    def build(client, spec):
      bigs.append(Model('big'))
      return bigs[-1]

    s = joining.JoiningModelState(small, lambda should_stop=None: (joined, 'spec'), build, progress=mock.MagicMock(),
                                  log=mock.MagicMock(), shadow=gate)
    self.addCleanup(lambda: (s.close(), s._thread.join(5)))
    self.wait_joined(s)
    return s, small, bigs

  def wait_joined(self, s):
    deadline = time.monotonic() + 5
    while s._joined is None and time.monotonic() < deadline:
      time.sleep(0.01)
    self.assertIsNotNone(s._joined, 'never joined')

  def test_over_ethernet_the_large_model_never_drives(self):
    comma = FakeComma(self)
    comma.adapter()
    comma.owner('eth')
    s, small, bigs = self.joining(ETH)
    for in_control in [False] * 5 + [True] * 50 + [False] * 50 + [True] * 20 + [False] * 20:
      s.in_control = in_control
      self.assertEqual(s.run({}, {}, {})['from'], 'small')
      self.assertFalse(s.chestnut)
      self.assertNotIn(s.big_model_state, ('running', 'ready'))
    self.assertEqual([b.calls for b in bigs], [145], 'the shadow did not run every frame')
    self.assertEqual(small.calls, 145)
    self.assertIn('USB Ethernet adapter', s._shadowing)

  def test_the_gate_is_asked_once_per_link(self):
    # an adapter plugged in under a large model that drives over the gadget's cable: that link drives on, and the next one,
    # which is on the adapter, does not
    comma = FakeComma(self)
    comma.owner('usb')
    gate = mock.Mock(side_effect=link.drive_gate)
    s, _, bigs = self.joining(GADGET, gate)
    s.in_control = False
    self.assertEqual(s.run({}, {}, {})['from'], 'big', "the gadget's cable did not let it drive")
    comma.adapter()
    for _ in range(20):
      self.assertEqual(s.run({}, {}, {})['from'], 'big')
    self.assertEqual(gate.call_count, 1)
    bigs[-1].raises = 'the link ends'
    comma.owner('usb')
    self.assertEqual(s.run({}, {}, {})['from'], 'small')
    self.wait_joined(s)
    for _ in range(5):
      self.assertEqual(s.run({}, {}, {})['from'], 'small')
    self.assertEqual(gate.call_count, 2)
    self.assertIsNotNone(s._shadowing, 'the next link drove with an adapter on the port')


# what a fresh interpreter does with the link off: modeld's hooks and hardwared's, then what jetlink imported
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
hooks = ja.hooks()
print('hooks', type(hooks).__module__, type(hooks).__name__, 'bound', getattr(hooks, '_bound', None))
print('modules', ' '.join(sorted(m for m in sys.modules if m == 'jetlink' or m.startswith('jetlink.'))))
"""
# the tracer's own control: the same read after importing what the link-off path must not
CONTROL = """
import sys
from jetlink.comma import owner
from jetlink.openpilot import joining
print('modules', ' '.join(sorted(m for m in sys.modules if m == 'jetlink' or m.startswith('jetlink.'))))
"""
NEVER = ('jetlink.comma.ethernet', 'jetlink.comma.owner', 'jetlink.openpilot.joining', 'jetlink.openpilot.link',
         'jetlink.openpilot.model_state')


class TestLinkOffImportsNothingOfTheLink(unittest.TestCase):
  """With JetlinkLink at 0, a fresh interpreter that imports this adapter and calls the modeld and hardwared hooks
  (prepare, attach, reason, handed_over, state, should_run) binds no Jetlink and imports none of jetlink's link: not
  the gadget owner, not the Ethernet module, not the joining model, its gate or its large model state, so no
  JoiningModelState and no Owner can exist in it."""

  def fresh(self, code):
    with tempfile.TemporaryDirectory() as root:
      Path(root, 'd').mkdir()
      Path(root, 'd', jetlink_adapter.KEYS.link).write_text('0')
      env = {**os.environ, 'PARAMS_ROOT': root, 'OPENPILOT_PREFIX': 'd', 'PYTHONDONTWRITEBYTECODE': '1',
             'PYTHONPATH': os.pathsep.join(p for p in sys.path if p)}
      done = subprocess.run([sys.executable, '-B', '-c', code], env=env, capture_output=True, text=True, timeout=120)
    self.assertEqual(done.returncode, 0, done.stderr)
    lines = dict(line.split(' ', 1) for line in done.stdout.splitlines() if ' ' in line)
    return lines, set(lines.get('modules', '').split())

  def test_the_link_off_hooks_import_nothing_of_the_link(self):
    lines, modules = self.fresh(LINK_OFF)
    self.assertIn('jetlink.openpilot.hooks', modules, 'the real hooks were not what answered')
    self.assertIn('Hooks bound None', lines['hooks'], 'a Jetlink was bound with the link off')
    self.assertEqual(sorted(modules & set(NEVER)), [])

  def test_the_same_read_sees_them_when_they_are_imported(self):
    _, modules = self.fresh(CONTROL)
    self.assertEqual(sorted(modules & set(NEVER)), ['jetlink.comma.ethernet', 'jetlink.comma.owner',
                                                    'jetlink.openpilot.joining', 'jetlink.openpilot.model_state'])


if __name__ == '__main__':
  unittest.main()

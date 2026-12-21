"""The Ethernet drive switch (FORK.md row 188): the vendored jetlink runs the phone's large model in SHADOW over a phone's
cable the comma cannot say is the gadget's (a USB Ethernet adapter on the port, or no live gadget owner saying the
gadget's), unless the adapter's ethernet_drive() says True, which it does only while /data/jetlink_ethernet_drive_on
exists. No Params key: jetlink reads no JetlinkEthernetDrive param once the adapter has the member, so params_keys.h and
libparams_c.so are untouched. The gadget's cable (a live owner on the gadget, nothing on the port) is never asked and
drives as before, the switch is read once per ready link, and with the link off nothing of the link is even imported.
Pure Python: no native params library, no model. The comma's records are a temporary directory's, never the machine's.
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

from jetlink.comma import ethernet, gadget
from jetlink.openpilot import interface, joining, link

from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter.tests.test_default_off import DefaultOff

Adapter = jetlink_adapter._adapter_class()
SHIPPED_FLAG = jetlink_adapter.ETHERNET_DRIVE_FLAG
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
  def test_the_member_exists_and_is_optional(self):
    self.assertIn('ethernet_drive', interface.members(interface.ModelSide))
    self.assertIn('ethernet_drive', interface.optional(interface.ModelSide))
    self.assertEqual(list(interface.members(interface.ModelSide)['ethernet_drive'].parameters), [])

  def test_the_joining_model_has_the_gate_and_join_wires_it(self):
    params = inspect.signature(joining.JoiningModelState).parameters
    self.assertIsNone(params['shadow'].default, 'a joining model built without a gate must drive as before')
    self.assertIn('links.drive_gate(parts, client)', inspect.getsource(joining.join))
    # 'ready' offers the driver a switch: a shadow reads 'joining'
    self.assertIn("if self._shadowing is not None:\n      # built and answering, and it never lands",
                  inspect.getsource(joining.JoiningModelState.big_model_state.fget))

  def test_the_car_lineage_is_kept(self):
    # the port onto the car's jetlink keeps what the car runs: hold-run-10, the warm-up cap, the bumpless constants
    from jetlink.openpilot import model_state
    self.assertEqual(model_state.HOLDS_IN_A_ROW, 10)
    self.assertEqual(joining.WARM_MAX, 60)
    self.assertEqual((joining.BUMPLESS_HOLD_MAX, joining.BUMPLESS_FADE_FRAMES, joining.BUMPLESS_WARM_QUIET), (5, 15, 40))
    self.assertTrue(callable(getattr(joining, 'warm_handback', None)))
    self.assertTrue(callable(getattr(joining, 'bumpless_handback', None)))

  def test_the_shadow_is_bounded_and_latched(self):
    # R2: what a shadow may cost the small model's frame, its waits on the link, its let-gos in one modeld run
    self.assertEqual((joining.SHADOW_COST_BUDGET, joining.SHADOW_IO_WAIT, joining.SHADOW_LET_GO_MAX), (0.010, 0.005, 3))
    self.assertEqual(joining.SHADOW_STEP_BUDGET, 0.046)
    self.assertEqual(joining.SHADOW_SWAP_DROP_RATIO, joining.DROP_LIMIT / 2)


class TestTheFileSwitch(unittest.TestCase):
  def setUp(self):
    self.flag = Path(tempfile.mkdtemp()) / 'jetlink_ethernet_drive_on'
    p = mock.patch.object(jetlink_adapter, 'ETHERNET_DRIVE_FLAG', self.flag)
    p.start()
    self.addCleanup(p.stop)

  def test_the_shipped_path(self):
    # read at import, before setUp's patch: the path the car is switched by
    self.assertEqual(str(SHIPPED_FLAG), '/data/jetlink_ethernet_drive_on')

  def test_absent_is_off_present_is_on(self):
    self.assertIs(Adapter().ethernet_drive(), False)
    self.flag.write_text('')
    self.assertIs(Adapter().ethernet_drive(), True)
    self.flag.unlink()
    self.assertIs(Adapter().ethernet_drive(), False)

  def test_a_directory_or_a_failure_is_off(self):
    self.flag.mkdir()
    self.assertIs(Adapter().ethernet_drive(), False)
    with mock.patch.object(jetlink_adapter, 'ETHERNET_DRIVE_FLAG', SimpleNamespace(is_file=mock.Mock(side_effect=OSError))):
      self.assertIs(Adapter().ethernet_drive(), False)

  def test_it_still_conforms(self):
    self.assertEqual(interface.conformance(Adapter(), interface.Openpilot), [])


class TestTheGateThroughJetlink(unittest.TestCase):
  """link.drive_gate, the vendored jetlink's own, over this fork's adapter and a fake comma: a phone's cable the comma
  cannot say is the gadget's runs in shadow unless the file exists; the gadget's cable and every other link drive as
  before and never ask; the param is never read."""

  def setUp(self):
    self.flag = Path(tempfile.mkdtemp()) / 'jetlink_ethernet_drive_on'
    p = mock.patch.object(jetlink_adapter, 'ETHERNET_DRIVE_FLAG', self.flag)
    p.start()
    self.addCleanup(p.stop)
    self.comma = FakeComma(self)
    # Settings.ethernet_drive (the param) must never be read with the member in place
    self.settings = SimpleNamespace(ethernet_drive=mock.Mock(side_effect=AssertionError('the param was read')))
    self.parts = SimpleNamespace(op=Adapter(), settings=self.settings)

  def gate(self, said):
    return link.drive_gate(self.parts, SimpleNamespace(link=None if said is None else dict(said)))

  def test_an_ethernet_cable_is_a_shadow_without_the_file(self):
    self.comma.adapter()
    self.comma.owner('eth')
    why = self.gate(ETH)
    self.assertIsNotNone(why)
    self.assertIn('USB Ethernet adapter', why)
    self.flag.write_text('')
    self.assertIsNone(self.gate(ETH))

  def test_the_gadget_and_every_other_link_drive_as_before_and_never_ask(self):
    self.comma.owner('usb')
    with mock.patch.object(Adapter, 'ethernet_drive', autospec=True, return_value=False) as asked:
      for said in (GADGET, {'kind': 'cable'}, {'kind': 'usb', 'usb_speed': 'super-speed'}, {'kind': 'tcp'}, {}, None):
        self.assertIsNone(self.gate(said), said)
      asked.assert_not_called()

  def test_a_cable_the_comma_cannot_say_is_the_gadgets_is_a_shadow_without_the_file(self):
    # R2, fail closed: no live owner record, a stale one, or an adapter on the port whatever the owner says
    for case in ('no owner', 'stale owner', 'adapter on the port'):
      with self.subTest(case=case):
        gadget.STATUS.unlink(missing_ok=True)
        if case == 'stale owner':
          self.comma.owner('usb', alive=False)
        elif case == 'adapter on the port':
          self.comma.owner('usb')
          self.comma.adapter()
        why = self.gate(GADGET)
        self.assertIsNotNone(why, case)
        self.assertIn('USB Ethernet adapter', why)
        self.flag.write_text('')
        self.assertIsNone(self.gate(GADGET), case)
        self.flag.unlink()

  def test_an_owner_that_says_ethernet_is_a_shadow_whatever_the_hello_said(self):
    self.comma.owner('eth')
    for said in (GADGET, {'kind': 'cable'}):
      self.assertIsNotNone(self.gate(said), said)


class TestTheShadowSim(unittest.TestCase):
  """The acceptance, through the vendored joining model with this adapter's gate: switch absent, a 145-frame run with
  the large model joined over an Ethernet cable never hands it control, whatever is in control."""

  def test_with_the_file_absent_the_large_model_never_drives(self):
    flag = Path(tempfile.mkdtemp()) / 'jetlink_ethernet_drive_on'
    comma = FakeComma(self)
    comma.adapter()
    comma.owner('eth')
    parts = SimpleNamespace(op=None, settings=SimpleNamespace(ethernet_drive=lambda: True))
    with mock.patch.object(jetlink_adapter, 'ETHERNET_DRIVE_FLAG', flag), \
         mock.patch.object(joining, 'SMALL_WARMUP_FRAMES', 0), \
         mock.patch.object(joining.gadget, 'RECORD_PERIOD', 3600.0), \
         mock.patch.object(joining.gadget, 'MODELD', Path(tempfile.mkdtemp()) / 'modeld.json'):
      parts.op = Adapter()

      class Model:
        def __init__(self, name):
          self.name, self.calls, self.lat_delay, self.chestnut, self.behind, self.held = name, 0, 0.0, name == 'big', None, False
          self.client = SimpleNamespace(dead=False, link=dict(ETH))

        def run(self, bufs, transforms, inputs, after_enqueue=None):
          self.calls += 1
          return {'from': self.name}

      small, big = Model('small'), Model('big')
      joined = SimpleNamespace(link=dict(ETH), close=lambda: None, ping=lambda **k: None)
      connect = mock.Mock(return_value=(joined, 'spec'))
      s = joining.JoiningModelState(small, lambda should_stop=None: connect(), lambda c, sp: big,
                                    progress=mock.MagicMock(), log=mock.MagicMock(),
                                    shadow=lambda client: link.drive_gate(parts, client))
      try:
        for _ in range(500):
          if s._joined is not None:
            break
          joining.time.sleep(0.01)
        self.assertIsNotNone(s._joined, 'never joined')
        for in_control in [False] * 5 + [True] * 50 + [False] * 50 + [True] * 20 + [False] * 20:
          s.in_control = in_control
          self.assertEqual(s.run({}, {}, {})['from'], 'small')
          self.assertFalse(s.chestnut)
          self.assertNotIn(s.big_model_state, ('running', 'ready'))
        self.assertEqual(big.calls, 145, 'the shadow did not run every frame')
        self.assertEqual(small.calls, 145)
        self.assertIn('USB Ethernet adapter', s._shadowing)
      finally:
        s.close()
        s._thread.join(5)


class TestTheSwitchIsReadOncePerLink(unittest.TestCase):
  """The file is read when a link is ready, and its answer holds for that link's life: removing it does not stop a
  large model already driving over Ethernet; the next link is a shadow. Documented, not changed (FORK.md row 188)."""

  def test_removing_the_file_takes_effect_at_the_next_link(self):
    flag = Path(tempfile.mkdtemp()) / 'jetlink_ethernet_drive_on'
    flag.write_text('')
    comma = FakeComma(self)
    comma.adapter()
    parts = SimpleNamespace(op=Adapter(), settings=None)

    class Big:
      def __init__(self):
        self.lat_delay, self.chestnut, self.behind, self.held, self.raises = 0.0, True, None, False, None
        self.client = SimpleNamespace(dead=False)

      def run(self, bufs, transforms, inputs, after_enqueue=None):
        if self.raises:
          raise RuntimeError(self.raises)
        return {'from': 'big'}

    small = SimpleNamespace(lat_delay=0.0, run=lambda *a, **k: {'from': 'small'})
    bigs = []

    def build(client, spec):
      bigs.append(Big())
      return bigs[-1]

    joined = SimpleNamespace(link=dict(ETH), close=lambda: None, ping=lambda **k: None)
    gates = mock.Mock(side_effect=lambda client: link.drive_gate(parts, client))
    with mock.patch.object(jetlink_adapter, 'ETHERNET_DRIVE_FLAG', flag), \
         mock.patch.object(joining, 'SMALL_WARMUP_FRAMES', 0), mock.patch.object(joining, 'REJOIN_DELAY_QUICK', 0.01), \
         mock.patch.object(joining.gadget, 'RECORD_PERIOD', 3600.0), \
         mock.patch.object(joining.gadget, 'MODELD', Path(tempfile.mkdtemp()) / 'modeld.json'):
      comma.owner('eth')
      s = joining.JoiningModelState(small, lambda should_stop=None: (joined, 'spec'), build, progress=mock.MagicMock(),
                                    log=mock.MagicMock(), shadow=gates)
      try:
        def wait_joined():
          deadline = time.monotonic() + 5
          while s._joined is None and time.monotonic() < deadline:
            time.sleep(0.01)
          self.assertIsNotNone(s._joined, 'never joined')
        wait_joined()
        s.in_control = False
        self.assertEqual(s.run({}, {}, {})['from'], 'big', 'the file did not let it drive')
        flag.unlink()
        for _ in range(20):
          self.assertEqual(s.run({}, {}, {})['from'], 'big', 'the removal reached a link already driving')
        self.assertEqual(gates.call_count, 1)
        bigs[-1].raises = 'the link ends'
        comma.owner('eth')
        self.assertEqual(s.run({}, {}, {})['from'], 'small')
        wait_joined()
        for _ in range(5):
          self.assertEqual(s.run({}, {}, {})['from'], 'small')
        self.assertEqual(gates.call_count, 2)
        self.assertIsNotNone(s._shadowing, 'the next link drove without the file')
      finally:
        s.close()
        s._thread.join(5)


class TestNoParamsKey(unittest.TestCase):
  def test_nothing_on_this_fork_names_the_param(self):
    # the member answers instead; the registry is the car's as shipped (no libparams_c rebuild)
    header = (OPENPILOT / 'common' / 'params_keys.h').read_text()
    self.assertNotIn('JetlinkEthernetDrive', header)
    self.assertNotIn('ethernet_drive', jetlink_adapter.KEYS._fields)


class TestLinkOffIsUnchanged(DefaultOff, unittest.TestCase):
  """The link-off hooks with the switch in place and the file present: nothing asks it."""

  def setUp(self):
    super().setUp()
    spy = mock.patch.object(Adapter, 'ethernet_drive', autospec=True, return_value=True)
    self.asked = spy.start()
    self.addCleanup(spy.stop)

  def test_no_setting_is_off(self):
    super().test_no_setting_is_off()
    self.asked.assert_not_called()

  def test_zero_is_off(self):
    super().test_zero_is_off()
    self.asked.assert_not_called()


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

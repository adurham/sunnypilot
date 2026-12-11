"""The Ethernet drive switch (FORK.md row 188): the vendored jetlink runs the phone's large model in SHADOW when its
cable is a USB Ethernet adapter on the comma's port, unless the adapter's ethernet_drive() says True, which it does only
while /data/jetlink_ethernet_drive_on exists. No Params key: jetlink reads no JetlinkEthernetDrive param once the adapter
has the member, so params_keys.h and libparams_c.so are untouched. The gadget's cable (no adapter on the port) is never
asked and drives as before, and with the link off nothing asks at all. Pure Python: no native params library, no model.
"""
import inspect
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from jetlink.openpilot import interface, joining, link

from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter.tests.test_default_off import DefaultOff

Adapter = jetlink_adapter._adapter_class()
SHIPPED_FLAG = jetlink_adapter.ETHERNET_DRIVE_FLAG
OPENPILOT = Path(__file__).resolve().parents[3]  # .../openpilot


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
  """link.drive_gate, the vendored jetlink's own, over this fork's adapter: an Ethernet cable runs in shadow unless the
  file exists; every other link drives as before and never asks; the param is never read."""

  ETH = {'kind': 'cable', 'medium': 'eth', 'eth_mbps': 2500, 'eth_driver': 'r8152'}

  def setUp(self):
    self.flag = Path(tempfile.mkdtemp()) / 'jetlink_ethernet_drive_on'
    p = mock.patch.object(jetlink_adapter, 'ETHERNET_DRIVE_FLAG', self.flag)
    p.start()
    self.addCleanup(p.stop)
    # Settings.ethernet_drive (the param) must never be read with the member in place
    self.settings = SimpleNamespace(ethernet_drive=mock.Mock(side_effect=AssertionError('the param was read')))
    self.parts = SimpleNamespace(op=Adapter(), settings=self.settings)

  def test_an_ethernet_cable_is_a_shadow_without_the_file(self):
    why = link.drive_gate(self.parts, SimpleNamespace(link=dict(self.ETH)))
    self.assertIsNotNone(why)
    self.assertIn('USB Ethernet adapter', why)
    self.flag.write_text('')
    self.assertIsNone(link.drive_gate(self.parts, SimpleNamespace(link=dict(self.ETH))))

  def test_the_gadget_and_every_other_link_drive_as_before_and_never_ask(self):
    with mock.patch.object(Adapter, 'ethernet_drive', autospec=True, return_value=False) as asked, \
         mock.patch.object(link, 'cable_medium', return_value=None):
      for said in ({'kind': 'cable', 'usb_speed': 'super-speed'}, {'kind': 'usb', 'usb_speed': 'super-speed'},
                   {'kind': 'tcp'}, {}, None):
        self.assertIsNone(link.drive_gate(self.parts, SimpleNamespace(link=said)), said)
      asked.assert_not_called()

  def test_a_cable_whose_hello_said_no_medium_but_the_owner_says_eth_is_a_shadow(self):
    with mock.patch.object(link, 'cable_medium', return_value={'medium': 'eth'}):
      self.assertIsNotNone(link.drive_gate(self.parts, SimpleNamespace(link={'kind': 'cable'})))


class TestTheShadowSim(unittest.TestCase):
  """The acceptance, through the vendored joining model with this adapter's gate: switch absent, a 145-frame run with
  the large model joined over an Ethernet cable never hands it control, whatever is in control."""

  def test_with_the_file_absent_the_large_model_never_drives(self):
    flag = Path(tempfile.mkdtemp()) / 'jetlink_ethernet_drive_on'
    parts = SimpleNamespace(op=None, settings=SimpleNamespace(ethernet_drive=lambda: True))
    with mock.patch.object(jetlink_adapter, 'ETHERNET_DRIVE_FLAG', flag), \
         mock.patch.object(joining, 'SMALL_WARMUP_FRAMES', 0), \
         mock.patch.object(joining.gadget, 'RECORD_PERIOD', 3600.0), \
         mock.patch.object(joining.gadget, 'MODELD', Path(tempfile.mkdtemp()) / 'modeld.json'):
      parts.op = Adapter()

      class Model:
        def __init__(self, name):
          self.name, self.calls, self.lat_delay, self.chestnut, self.behind, self.held = name, 0, 0.0, name == 'big', None, False
          self.client = SimpleNamespace(dead=False, link=dict(TestTheGateThroughJetlink.ETH))

        def run(self, bufs, transforms, inputs, after_enqueue=None):
          self.calls += 1
          return {'from': self.name}

      small, big = Model('small'), Model('big')
      joined = SimpleNamespace(link=dict(TestTheGateThroughJetlink.ETH), close=lambda: None, ping=lambda **k: None)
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


if __name__ == '__main__':
  unittest.main()

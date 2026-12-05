"""The bumpless hand-back's switch (FORK.md row 166): the adapter answers True only while /data/jetlink_bumpless_on
exists, jetlink reads that as on and anything else as off, nothing asks with the link off, and the adapter's driver
override is Stock's, off the carState its in_control() reads."""
import inspect
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from jetlink.openpilot import interface, joining

from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter.tests.test_default_off import DefaultOff

Adapter = jetlink_adapter._adapter_class()


class TestThePinnedJetlinkHasIt(unittest.TestCase):
  def test_the_members_exist_and_are_optional(self):
    for name in ('bumpless_handback', 'driver_override'):
      self.assertIn(name, interface.members(interface.ModelSide))
      self.assertIn(name, interface.optional(interface.ModelSide))

  def test_the_joining_model_takes_it_off_by_default(self):
    params = inspect.signature(joining.JoiningModelState).parameters
    self.assertIs(params['bumpless'].default, False)
    self.assertIsNone(params['driver_override'].default)
    self.assertEqual((joining.BUMPLESS_HOLD_MAX, joining.BUMPLESS_FADE_FRAMES, joining.BUMPLESS_WARM_QUIET), (5, 15, 40))


SHIPPED_FLAG = jetlink_adapter.BUMPLESS_FLAG


class TestTheFileSwitch(unittest.TestCase):
  def setUp(self):
    self.flag = Path(tempfile.mkdtemp()) / 'jetlink_bumpless_on'
    p = mock.patch.object(jetlink_adapter, 'BUMPLESS_FLAG', self.flag)
    p.start()
    self.addCleanup(p.stop)

  def test_the_shipped_path(self):
    # read at import, before setUp's patch: the path the car is switched by
    self.assertEqual(str(SHIPPED_FLAG), '/data/jetlink_bumpless_on')

  def test_absent_is_off_present_is_on(self):
    self.assertIs(Adapter().bumpless_handback(), False)
    self.flag.write_text('')
    self.assertIs(Adapter().bumpless_handback(), True)
    self.flag.unlink()
    self.assertIs(Adapter().bumpless_handback(), False)

  def test_a_directory_or_a_failure_is_off(self):
    self.flag.mkdir()
    self.assertIs(Adapter().bumpless_handback(), False)
    with mock.patch.object(jetlink_adapter, 'BUMPLESS_FLAG', SimpleNamespace(is_file=mock.Mock(side_effect=OSError))):
      self.assertIs(Adapter().bumpless_handback(), False)

  def test_jetlink_reads_it(self):
    log = mock.MagicMock()
    self.assertIs(joining.bumpless_handback(Adapter(), log), False)
    self.flag.write_text('')
    self.assertIs(joining.bumpless_handback(Adapter(), log), True)
    self.assertIn('held and faded', log.warning.call_args[0][0])

  def test_it_still_conforms(self):
    self.assertEqual(interface.conformance(Adapter(), interface.Openpilot), [])


class TestTheDriverOverride(unittest.TestCase):
  def test_it_reads_carstate_and_is_on_when_unsure(self):
    self.assertIn('carState', Adapter.IN_CONTROL_SERVICES)
    a = Adapter.__new__(Adapter)
    a._sm = None
    self.assertTrue(a.driver_override())
    cs = SimpleNamespace(steeringPressed=False, brakePressed=False, gasPressed=False)
    sm = mock.MagicMock()
    sm.all_alive.return_value = sm.all_valid.return_value = True
    sm.__getitem__.return_value = cs
    a._sm = sm
    self.assertFalse(a.driver_override())
    for key in ('steeringPressed', 'brakePressed', 'gasPressed'):
      setattr(cs, key, True)
      self.assertTrue(a.driver_override())
      setattr(cs, key, False)


class TestLinkOffIsUnchanged(DefaultOff, unittest.TestCase):
  """The link-off hooks with the switch in place and the file present: nothing asks it."""

  def setUp(self):
    super().setUp()
    spy = mock.patch.object(Adapter, 'bumpless_handback', autospec=True, return_value=True)
    self.asked = spy.start()
    self.addCleanup(spy.stop)

  def test_no_setting_is_off(self):
    super().test_no_setting_is_off()
    self.asked.assert_not_called()

  def test_zero_is_off(self):
    super().test_zero_is_off()
    self.asked.assert_not_called()

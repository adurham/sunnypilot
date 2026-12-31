"""
Cruise > Speed Limit, the fork's "Soft Speed Cap" row (sunnypilot/fork/soft_speed_cap.py), on the real page and a real Params store.
"""
import time
from types import SimpleNamespace
from unittest import mock

from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.cruise_sub_layouts.speed_limit_settings import SpeedLimitSettingsLayout
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.fork.soft_speed_cap import PARAM
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode
from openpilot.system.ui.lib.application import gui_app, MousePos


class StaleParams(Params):
  """a libparams built before the key"""
  def check_key(self, key):
    if key in (PARAM, PARAM.encode()):
      raise UnknownKeyName(key)
    return super().check_key(key)


class TestSoftSpeedCapRow(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.params = Params()
    self.params.put('SpeedLimitMode', int(Mode.warning), block=True)
    for p in (mock.patch.object(gui_app, 'font', return_value=SimpleNamespace(texture=SimpleNamespace(id=1))),
              mock.patch.object(gui_app, 'texture', return_value=SimpleNamespace(id=0, width=64, height=64)),
              mock.patch.object(ui_state, 'params', self.params), mock.patch.object(ui_state, 'has_longitudinal_control', True),
              mock.patch.object(ui_state, 'has_icbm', False)):
      p.start()
      self.addCleanup(p.stop)

  @staticmethod
  def _tap(page) -> None:
    action = page._soft_cap.action_item
    action.toggle.set_enabled(action.enabled)   # as its _render does
    action.toggle._handle_mouse_release(MousePos(0, 0))

  def test_shows_and_writes_the_param(self):
    self.params.put_bool(PARAM, True, block=True)
    page = SpeedLimitSettingsLayout(lambda: None)
    self.assertIn(page._soft_cap, page._scroller._items)
    self.assertTrue(page._soft_cap.action_item.get_state())
    for want in (False, True):
      self._tap(page)
      self.assertEqual(page._soft_cap.action_item.get_state(), want)
      for _ in range(200):                       # the row does not wait for its write
        if self.params.get_bool(PARAM) == want:
          break
        time.sleep(0.01)
      self.assertEqual(self.params.get_bool(PARAM), want)

  def test_live_with_every_speed_limit_setting_and_greyed_without_control_of_the_speed(self):
    page = SpeedLimitSettingsLayout(lambda: None)
    for mode, long_control, icbm, want in (*((mode, True, False, True) for mode in Mode),
                                           (Mode.warning, False, True, True), (Mode.warning, False, False, False)):
      with self.subTest(mode=mode.name, long_control=long_control, icbm=icbm):
        self.params.put('SpeedLimitMode', int(mode), block=True)
        with mock.patch.object(ui_state, 'has_longitudinal_control', long_control), mock.patch.object(ui_state, 'has_icbm', icbm):
          page._update_state()
        self.assertEqual(page._soft_cap.action_item.enabled, want)

  def test_a_stale_libparams_leaves_the_page_up_and_the_row_off(self):
    with mock.patch.object(ui_state, 'params', StaleParams()):
      page = SpeedLimitSettingsLayout(lambda: None)
      self.assertFalse(page._soft_cap.action_item.get_state())
      self._tap(page)                            # nothing to write to: must not raise
      page._update_state()

"""
Settings > Device > Reset Settings (review M16).

Params.all_keys() returns bytes. A filter that compared those keys with text raised inside the last dialog's callback, which runs in the UI's
render loop: the UI was dead until a reboot and not one setting was removed. That filter left with the Bluetooth code; this keeps the button
working. Driven through the REAL DeviceLayoutSP._reset_settings on a real Params store (the test's own); only the dialogs and the reboot are
replaced.
"""
from types import SimpleNamespace

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.ui.widgets import DialogResult
import openpilot.selfdrive.ui.sunnypilot.layouts.settings.device as dev

STORED = {"HyundaiLongitudinalMode": 2, "QuietMode": True, "LanguageSetting": "en", "CarPlatformBundle": {"platform": "X"}}


class TestResetSettings(OpenpilotTestCase):
  def _tap(self, mocker):
    self.params = Params()
    for key, value in STORED.items():
      self.params.put(key, value, block=True)
    self.dialogs: list = []
    self.reboots: list = []
    mocker.patch.object(dev, "ui_state", SimpleNamespace(params=self.params))
    mocker.patch.object(dev, "gui_app", SimpleNamespace(push_widget=self.dialogs.append))
    mocker.patch.object(dev, "ConfirmDialog", lambda text, confirm_text, callback: callback)
    mocker.patch.object(dev.HARDWARE, "reboot", lambda: self.reboots.append(self._stored()))
    dev.DeviceLayoutSP._reset_settings()

  def _stored(self) -> set[str]:
    return {k.decode() for k in self.params.all_keys() if self.params.get(k) is not None}

  def _answer(self, result):
    self.dialogs.pop()(result)

  def test_two_confirms_remove_every_setting_and_reboot(self, mocker):
    self._tap(mocker)
    self._answer(DialogResult.CONFIRM)
    assert self._stored() == set(STORED) and not self.reboots  # the first confirm only asks again

    self._answer(DialogResult.CONFIRM)
    assert self.reboots == [set()]  # one reboot, and nothing was stored any more when it was asked for

  def test_a_cancel_at_either_dialog_changes_nothing(self, mocker):
    for confirms in (0, 1):
      with self.subTest(confirms=confirms):
        self._tap(mocker)
        for _ in range(confirms):
          self._answer(DialogResult.CONFIRM)
        self._answer(DialogResult.CANCEL)
        assert self._stored() == set(STORED) and not self.reboots and not self.dialogs

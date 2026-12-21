"""
L5 X6 (2026-12-12, independent review defect 7): the Settings Reboot button gets the Always Offroad lock - refused while
the car MOVES (onroad, vEgo > ALWAYS_OFFROAD_MAX_V_MS), at the tap and again at the confirm that writes DoReboot; never at
a standstill, never offroad; the engaged check keeps its place and its message.

A reboot at speed with nothing engaged is the same all-controls-off relay transition the Always Offroad lock exists for
(at d7's offroad switch the panda latched relay_malfunction and dropped camera 0x38D forwards). Driven through the REAL
DeviceLayoutSP._reboot_prompt with ui_state / gui_app / the dialogs replaced by recorders (the rig of
test_always_offroad_lock.py), so nothing is rendered and no param store is touched.
"""
from types import SimpleNamespace

import pytest

from openpilot.system.ui.widgets import DialogResult
import openpilot.selfdrive.ui.sunnypilot.layouts.settings.device as dev
from openpilot.selfdrive.ui.tests.test_always_offroad_lock import _UI


@pytest.fixture
def rig(monkeypatch):
  pushed = []

  def make(**kw):
    ui = _UI(**kw)
    monkeypatch.setattr(dev, "ui_state", ui)
    monkeypatch.setattr(dev, "gui_app", SimpleNamespace(push_widget=pushed.append))
    monkeypatch.setattr(dev, "alert_dialog", lambda text: ("alert", text))
    monkeypatch.setattr(dev, "ConfirmDialog", lambda text, confirm, callback: ("confirm", text, callback))
    layout = SimpleNamespace(_params=ui.params)          # the one attribute _reboot_prompt reads off self
    return ui, pushed, layout
  return make


def _prompt(layout):
  dev.DeviceLayoutSP._reboot_prompt(layout)


def test_a_reboot_at_48_mph_is_refused(rig):
  ui, pushed, layout = rig(v_ego=21.4)
  _prompt(layout)
  assert pushed == [("alert", "Stop the car to reboot")]
  assert ui.params.get_bool("DoReboot") is False


@pytest.mark.parametrize("v_ego", [0.0, 0.3, dev.ALWAYS_OFFROAD_MAX_V_MS])
def test_never_blocked_at_a_standstill(rig, v_ego):
  ui, pushed, layout = rig(v_ego=v_ego)
  _prompt(layout)
  kind, _text, cb = pushed[-1]
  assert kind == "confirm", pushed
  cb(DialogResult.CONFIRM)
  assert ui.params.get_bool("DoReboot") is True


@pytest.mark.parametrize("v_ego", [0.51, 1.0, 4.9])
def test_just_above_the_threshold_is_moving(rig, v_ego):
  ui, pushed, layout = rig(v_ego=v_ego)
  _prompt(layout)
  assert pushed[-1][0] == "alert", v_ego
  assert ui.params.get_bool("DoReboot") is False


def test_offroad_is_never_blocked(rig):
  ui, pushed, layout = rig(v_ego=21.4, offroad=True)     # a stale carState offroad must not lock the button
  _prompt(layout)
  pushed[-1][2](DialogResult.CONFIRM)
  assert ui.params.get_bool("DoReboot") is True


def test_the_confirm_rechecks_motion(rig):
  ui, pushed, layout = rig(v_ego=0.0)
  _prompt(layout)
  _kind, _text, cb = pushed[-1]
  ui.sm['carState'].vEgo = 5.0                          # the car started moving while the dialog was up
  cb(DialogResult.CONFIRM)
  assert ui.params.get_bool("DoReboot") is False
  assert pushed[-1] == ("alert", "Stop the car to reboot"), "L5 Y3: the refusal is shown, not silent"


def test_cancel_never_reboots(rig):
  ui, pushed, layout = rig(v_ego=0.0)
  _prompt(layout)
  n = len(pushed)
  pushed[-1][2](DialogResult.CANCEL)
  assert ui.params.get_bool("DoReboot") is False
  assert len(pushed) == n, "a cancel shows nothing"


def test_a_confirm_at_a_standstill_shows_no_refusal(rig):
  ui, pushed, layout = rig(v_ego=0.3)
  _prompt(layout)
  n = len(pushed)
  pushed[-1][2](DialogResult.CONFIRM)
  assert ui.params.get_bool("DoReboot") is True and len(pushed) == n


@pytest.mark.parametrize("v_ego", [0.0, 21.4])
def test_engaged_is_still_refused_first(rig, v_ego):
  ui, pushed, layout = rig(v_ego=v_ego, engaged=True)
  _prompt(layout)
  assert pushed == [("alert", "Disengage to Reboot")]
  assert ui.params.get_bool("DoReboot") is False

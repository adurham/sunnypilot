"""
L5 D (2026-12-12): entering Always Offroad is refused while the car MOVES - never at a standstill, never offroad, never
for an exit.

Route d7 (000001d7, 2026-12-11): the toggle was tapped at 48 mph (21.4 m/s). Entering it onroad drops pandad to NO_OUTPUT
(the relay closes and every openpilot control stops at once). Driven through the REAL
DeviceLayoutSP._handle_always_offroad with ui_state / gui_app / the dialogs replaced by recorders, so nothing is rendered
and no param store is touched.
"""
from types import SimpleNamespace

import pytest

from openpilot.system.ui.widgets import DialogResult
import openpilot.selfdrive.ui.sunnypilot.layouts.settings.device as dev


class _Params:
  def __init__(self, offroad_mode=False):
    self.store = {"OffroadMode": offroad_mode}

  def get_bool(self, key):
    return bool(self.store.get(key, False))

  def put_bool(self, key, value):
    self.store[key] = bool(value)


class _UI:
  def __init__(self, v_ego, offroad=False, engaged=False, offroad_mode=False):
    self.params = _Params(offroad_mode)
    self.sm = {'carState': SimpleNamespace(vEgo=v_ego)}
    self.engaged = engaged
    self._offroad = offroad

  def is_offroad(self):
    return self._offroad


@pytest.fixture
def rig(monkeypatch):
  pushed = []

  def make(**kw):
    ui = _UI(**kw)
    monkeypatch.setattr(dev, "ui_state", ui)
    monkeypatch.setattr(dev, "gui_app", SimpleNamespace(push_widget=pushed.append))
    monkeypatch.setattr(dev, "alert_dialog", lambda text: ("alert", text))
    monkeypatch.setattr(dev, "ConfirmDialog", lambda text, confirm, callback: ("confirm", text, callback))
    return ui, pushed
  return make


def _tap_and_confirm(ui, pushed):
  dev.DeviceLayoutSP._handle_always_offroad()
  kind, _text, cb = pushed[-1]
  assert kind == "confirm", pushed
  cb(DialogResult.CONFIRM)
  return ui.params.get_bool("OffroadMode")


def test_route_d7_tap_at_48_mph_is_refused(rig):
  ui, pushed = rig(v_ego=21.4)
  dev.DeviceLayoutSP._handle_always_offroad()
  assert pushed == [("alert", "Stop the car to enter Always Offroad mode")]
  assert ui.params.get_bool("OffroadMode") is False


@pytest.mark.parametrize("v_ego", [0.0, 0.3, dev.ALWAYS_OFFROAD_MAX_V_MS])
def test_never_blocked_at_a_standstill(rig, v_ego):
  ui, pushed = rig(v_ego=v_ego)
  assert _tap_and_confirm(ui, pushed) is True


@pytest.mark.parametrize("v_ego", [0.51, 0.6, 1.0, 4.9])
def test_just_above_the_threshold_is_moving(rig, v_ego):
  assert dev.ALWAYS_OFFROAD_MAX_V_MS == 0.5, "the lock starts just above a walking pace"
  ui, pushed = rig(v_ego=v_ego)
  dev.DeviceLayoutSP._handle_always_offroad()
  assert pushed[-1][0] == "alert", v_ego
  assert ui.params.get_bool("OffroadMode") is False


def test_an_exit_is_never_blocked(rig):
  ui, pushed = rig(v_ego=21.4, offroad_mode=True)
  assert _tap_and_confirm(ui, pushed) is False, "exiting Always Offroad goes through"


def test_offroad_is_never_blocked(rig):
  ui, pushed = rig(v_ego=21.4, offroad=True)    # a stale carState offroad must not lock the button
  assert _tap_and_confirm(ui, pushed) is True


def test_the_confirm_rechecks_motion(rig):
  ui, pushed = rig(v_ego=0.0)
  dev.DeviceLayoutSP._handle_always_offroad()
  _kind, _text, cb = pushed[-1]
  ui.sm['carState'].vEgo = 5.0                  # the car started moving while the dialog was up
  cb(DialogResult.CONFIRM)
  assert ui.params.get_bool("OffroadMode") is False
  assert pushed[-1] == ("alert", "Stop the car to enter Always Offroad mode"), "L5 Y3: the refusal is shown, not silent"


def test_a_confirm_at_a_standstill_or_a_cancel_shows_no_refusal(rig):
  for result, mode in ((DialogResult.CONFIRM, True), (DialogResult.CANCEL, False)):
    ui, pushed = rig(v_ego=0.0)
    dev.DeviceLayoutSP._handle_always_offroad()
    n = len(pushed)
    pushed[-1][2](result)
    assert ui.params.get_bool("OffroadMode") is mode and len(pushed) == n, (result, pushed)


@pytest.mark.parametrize("v_ego", [0.0, 21.4])
def test_engaged_is_still_refused_first(rig, v_ego):
  """The existing engaged check keeps its place and its message, also while moving."""
  ui, pushed = rig(v_ego=v_ego, engaged=True)
  dev.DeviceLayoutSP._handle_always_offroad()
  assert pushed == [("alert", "Disengage to Enter Always Offroad Mode")]
  assert ui.params.get_bool("OffroadMode") is False

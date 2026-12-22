"""fork: one onroad pass of the comma 3X's BIG-UI onroad view on B8's toolkit, headless, with synthetic state.

The view under test is the one the car runs: layouts/main.py swaps AugmentedRoadViewCal in as AugmentedRoadView (behind
sunnypilot_ui()), and through it HudRendererSP (road-type icon), the 3X top overlays (confidence dot) and
the FCA11-cal consent pill (CalConsentWidget, which lives under mici/ but is drawn by this big-UI view). State goes into the
REAL ui_state.sm the way upstream's own harness does it (selfdrive/ui/tests/profile_onroad.py: sm.data / updated / seen /
recv_frame / valid per message), every frame is rendered between begin_drawing/end_drawing and read back from the screen.

On the S1C tree this pass raised on its second frame (RoadTypeRenderer.update -> ui_state.started_frame, renamed in B8),
then on the highway shield (raylib_nb has no draw_triangle) and on a tap on the pill (MousePos instead of rl.Vector2). Any
of those ends the UI process on the car. Here every frame must render, the fork elements must actually appear, no fork
guard may fire, and a tap on the pending pill must write the bound consent without also toggling the sidebar.

Needs the B8-pinned raylib_nb; skipped where it is not installed.
"""
import json
import os
import tempfile
import time
import unittest
from functools import partial
from unittest import mock

import numpy as np
import pytest

os.environ.setdefault("RAYLIB_BACKEND", "headless")
os.environ.setdefault("SCALE", "1.0")
rl = pytest.importorskip("raylib_nb")

W, H = 2160, 1080            # tici / tizi screen
BORDER = 30                  # UI_BORDER_SIZE: the content rect starts here


def _screen() -> np.ndarray:
  img = rl.load_image_from_screen()
  try:
    return np.frombuffer(img.to_bytes(img.width * img.height * 4), np.uint8).reshape(img.height, img.width, 4).copy()
  finally:
    rl.unload_image(img)


def _changed(a: np.ndarray, b: np.ndarray) -> int:
  return int((np.abs(a[..., :3].astype(int) - b[..., :3].astype(int)).max(axis=-1) > 24).sum())


class TestOnroadPassB8(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    from openpilot.common.prefix import OpenpilotPrefix
    cls.prefix = OpenpilotPrefix()
    cls.prefix.__enter__()
    from openpilot.system.ui.lib.application import gui_app
    from openpilot.selfdrive.ui.ui_state import ui_state
    cls.gui_app, cls.ui_state = gui_app, ui_state
    cls._dims = (gui_app._width, gui_app._height, gui_app._scaled_width, gui_app._scaled_height)
    gui_app._width, gui_app._height, gui_app._scaled_width, gui_app._scaled_height = W, H, W, H   # the 3X screen
    gui_app.init_window("onroad-hud-b8-test")
    ui_state.update_params()

  @classmethod
  def tearDownClass(cls):
    cls.gui_app.close()
    cls.gui_app._width, cls.gui_app._height, cls.gui_app._scaled_width, cls.gui_app._scaled_height = cls._dims
    cls.prefix.__exit__(None, None, None)

  def setUp(self):
    from openpilot.selfdrive.ui.layouts import main as big_main
    from openpilot.selfdrive.ui.sunnypilot.onroad import cal_consent_road_view as ccrv
    from openpilot.selfdrive.ui.sunnypilot.onroad import augmented_road_view as sp_view
    from openpilot.selfdrive.ui.sunnypilot.onroad import hud_renderer as sp_hud
    from openpilot.selfdrive.ui.sunnypilot.mici.onroad.cal_consent_widget import CalConsentWidget
    from openpilot.selfdrive.ui.ui_state import UIStatus
    ui_state, sm = self.ui_state, self.ui_state.sm
    self._saved_ui = {k: getattr(ui_state, k) for k in ("started", "_started_frame", "status", "standstill_timer", "confidence_meter")}
    self._saved_sm = (sm.frame, {k: dict(getattr(sm, k)) for k in ("data", "updated", "seen", "recv_frame", "valid", "alive", "recv_time")})
    self.tmp = tempfile.TemporaryDirectory()
    with mock.patch.object(ccrv, "CalConsentWidget", partial(CalConsentWidget, cal_dir=self.tmp.name)):
      self.view = big_main.AugmentedRoadView()
    self.clicks = 0

    def _click():
      self.clicks += 1
    self.view.set_click_callback(_click)
    # every fork guard logs through cloudlog.exception: any call during the pass means a fork element raised
    self.logged = []
    spy = type("L", (), {"exception": lambda _s, *a, **k: self.logged.append(a[1:] if len(a) > 1 else a)})()
    self._log_patches = [mock.patch.object(sp_hud, "cloudlog", spy, create=True),    # create: a tree without the HUD guard
                         mock.patch.object(sp_view, "cloudlog", spy)]
    for p in self._log_patches:
      p.start()
    ui_state.started, ui_state._started_frame, ui_state.status = True, sm.frame + 1, UIStatus.ENGAGED
    ui_state.standstill_timer, ui_state.confidence_meter = True, True

  def tearDown(self):
    for p in self._log_patches:
      p.stop()
    for k, v in self._saved_ui.items():
      setattr(self.ui_state, k, v)
    sm = self.ui_state.sm
    sm.frame = self._saved_sm[0]
    for k, d in self._saved_sm[1].items():
      getattr(sm, k).clear()
      getattr(sm, k).update(d)
    self.gui_app._mouse_events = []
    self.view.close()
    self.view.shader = None      # see test_cal_consent_big_ui: CameraView.__del__ would unload it again after the window
    self.tmp.cleanup()

  # ------------------------------------------------------------------ helpers
  def _inject(self, road_type="unknown", standstill=False):
    from openpilot.cereal import log, messaging
    sm = self.ui_state.sm
    cs = messaging.new_message("carState").carState
    cs.vEgo, cs.standstill = (0.0 if standstill else 25.0), standstill
    cs.cruiseState.enabled, cs.cruiseState.speed, cs.cruiseState.speedCluster = True, 29.0, 29.0
    ss = messaging.new_message("selfdriveState").selfdriveState
    ss.enabled, ss.active, ss.state = True, True, log.SelfdriveState.OpenpilotState.enabled
    lm = messaging.new_message("liveMapDataSP").liveMapDataSP
    lm.roadType = road_type
    cc = messaging.new_message("carControl").carControl
    cc.enabled = True
    sm.frame += 1
    sm.updated = dict.fromkeys(sm.services, False)
    for svc, msg in (("carState", cs), ("selfdriveState", ss), ("liveMapDataSP", lm), ("carControl", cc)):
      sm.data[svc], sm.updated[svc], sm.seen[svc], sm.recv_frame[svc] = msg, True, True, sm.frame
      sm.valid[svc], sm.alive[svc], sm.recv_time[svc] = True, True, time.monotonic()

  def _frame(self, events=()) -> np.ndarray:
    from openpilot.system.ui.lib.application import MouseEvent, MousePos
    self.gui_app._mouse_events = [MouseEvent(MousePos(x, y), 0, k == "press", k == "release", k == "press", time.monotonic())
                                  for k, x, y in events]
    rl.begin_drawing()
    rl.clear_background(rl.BLACK)
    try:
      self.view.render(rl.Rectangle(0, 0, W, H))
      return _screen()
    finally:
      rl.end_drawing()
      self.gui_app._mouse_events = []

  # ------------------------------------------------------------------ tests
  def test_onroad_pass_every_road_type_standstill_and_the_consent_tap(self):
    # the view the 3X runs: layouts/main.py's swap, with the SP HUD
    self.assertEqual(type(self.view).__name__, "AugmentedRoadViewCal")
    self.assertEqual(type(self.view._hud_renderer).__name__, "HudRendererSP")
    icon = (slice(BORDER + 40 - 30, BORDER + 40 + 30), slice(BORDER + 90 - 30, BORDER + 90 + 30))
    pill = (slice(BORDER + 40, BORDER + 40 + 132), slice(W - BORDER - 40 - 340, W - BORDER - 40))
    self._inject("unknown")
    self._frame()                 # the onroad transition frame: carState not yet "received since started", no HUD update
    frames = {}
    for rt in ("unknown", "urban", "highway", "interstate"):
      self._inject(rt)
      frames[rt] = self._frame()
      self.assertEqual(str(self.view._hud_renderer.road_type_renderer.road_type), rt)
    for rt in ("urban", "highway", "interstate"):
      self.assertGreater(_changed(frames[rt][icon], frames["unknown"][icon]), 300, f"the {rt} icon was not drawn")
    banner = frames["interstate"][BORDER + 40 - 20, BORDER + 90, :3].astype(int)
    self.assertTrue(banner[0] > 120 and banner[0] > banner[1] + 60, ("interstate banner", banner))

    # FORK.md row 189: the fork's top-right hold-timer pill is gone, the clock is upstream's STOPPED circle (drawn by the HUD,
    # once driver monitoring has published since the start)
    self._inject("highway", standstill=True)
    from openpilot.cereal import messaging
    sm, dm = self.ui_state.sm, messaging.new_message("driverStateV2").driverStateV2
    for d in (dm.leftDriverData, dm.rightDriverData):
      d.faceOrientation, d.facePosition = [0., 0., 0.], [0., 0.]
    sm.data["driverStateV2"], sm.recv_frame["driverStateV2"] = dm, sm.frame
    still = self._frame()
    self.assertEqual(_changed(still[pill], frames["highway"][pill]), 0, "the removed hold-timer pill is back")
    circle = (slice(H // 2 - 150, H // 2 + 150), slice(W - 700, W - 400))
    self.assertGreater(_changed(still[circle], frames["highway"][circle]), 5000, "the STOPPED circle was not drawn")

    with open(os.path.join(self.tmp.name, "pending.json"), "w") as f:
      json.dump({"pending": True, "rep_id": "r2-step-24-60", "level_lsb": 24, "level_g": 0.24, "band_kph": 60.0,
                 "seq": 7, "plan_id": "cal-test"}, f)
    w = self.view._cal_consent
    w._last_poll = -1e9
    self._inject("highway")
    self._frame()
    self.assertTrue(w.is_prompting(), "the pending consent pill must show")
    tr = w._tap_rect()
    tx, ty = tr.x + tr.width / 2, tr.y + tr.height / 2
    self._inject("highway")
    self._frame([("press", tx, ty)])
    self._inject("highway")
    self._frame([("release", tx, ty)])
    with open(os.path.join(self.tmp.name, "consent.json")) as f:
      doc = json.load(f)
    self.assertIs(doc["accept"], True)
    self.assertEqual((doc["rep_id"], doc["plan_id"], doc["seq"]), ("r2-step-24-60", "cal-test", 7))
    self.assertEqual(self.clicks, 0, "a tap on the pill must not also toggle the sidebar")
    self.assertEqual(self.logged, [], "a fork element raised during the pass (its guard fired)")

  def test_a_raising_consent_prompt_skips_one_frame_and_logs_once(self):
    with open(os.path.join(self.tmp.name, "pending.json"), "w") as f:
      json.dump({"pending": True, "rep_id": "r", "seq": 1, "plan_id": "p"}, f)
    w = self.view._cal_consent
    calls = []

    def boom(_rect):
      calls.append(1)
      raise RuntimeError("injected")
    with mock.patch.object(w, "_render", boom):
      for _ in range(3):
        w._last_poll = -1e9
        self._inject("highway")
        self._frame()                                    # must never raise
    self.assertEqual(len(calls), 3, "retried every frame, not latched off")
    self.assertEqual(len(self.logged), 1, "logged once")
    self.assertEqual(self.view._top_overlay_errors_logged, {"cal consent prompt"})
    self._inject("highway")
    self._frame([("press", 300, 300)])
    self.assertEqual(self.clicks, 1, "the base view still takes its own taps")


if __name__ == "__main__":
  unittest.main()

"""fork: the road-type icon (selfdrive/ui/sunnypilot/onroad/road_type.py) on B8's toolkit, every road type, headless.

B8 pins comma-deps-raylib 6.0.0.1.post115 (raylib_nb), whose API has no draw_triangle, and B8's UIState made started_frame
private (_started_frame, read through received_since_started()). On the S1C tree both raised inside the 3X HUD:
RoadTypeRenderer.update() on EVERY onroad frame once carState had arrived, and the highway / interstate shields on their
first frame. gui_app.render() catches only KeyboardInterrupt and `ui` is a plain (not restarted) process, so either ended
the UI for the rest of the drive.

These tests drive the REAL renderer (and, for update(), the REAL ui_state and its SubMaster) on raylib_nb's headless
backend and read back the pixels that land on the screen. They also pin the HUD guard around the icon: a raise skips that
frame, is logged once, and does not leave the rest of the HUD clipped to the shield's banner scissor.

Needs the B8-pinned raylib_nb; skipped where it is not installed (an old dev venv), never silently passed.
"""
import os
import unittest
from unittest import mock

import numpy as np
import pytest

os.environ.setdefault("RAYLIB_BACKEND", "headless")   # boxes without a display: the desktop backend needs one
os.environ.setdefault("SCALE", "1.0")                  # no monitor probing in tests
rl = pytest.importorskip("raylib_nb")

CX, CY = 90, 40          # RoadTypeRenderer._render: icon centre = rect.x + 90, rect.y + 40 (rect at the origin here)
BOX = (slice(CY - 34, CY + 34), slice(CX - 34, CX + 34))


def _screen() -> np.ndarray:
  """The current screen as top-down RGBA rows (post115's CPU renderer: RenderTextures read back black, the screen does not)."""
  img = rl.load_image_from_screen()
  try:
    return np.frombuffer(img.to_bytes(img.width * img.height * 4), np.uint8).reshape(img.height, img.width, 4).copy()
  finally:
    rl.unload_image(img)


def _frame(draw) -> np.ndarray:
  rl.begin_drawing()
  rl.clear_background(rl.BLACK)
  try:
    draw()
    return _screen()
  finally:
    rl.end_drawing()


def _nonblack(a: np.ndarray) -> int:
  return int((a[..., :3].astype(int).sum(axis=-1) > 0).sum())


class _Window(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    from openpilot.common.prefix import OpenpilotPrefix
    cls.prefix = OpenpilotPrefix()
    cls.prefix.__enter__()
    from openpilot.system.ui.lib.application import gui_app
    from openpilot.selfdrive.ui.ui_state import ui_state
    cls.gui_app = gui_app
    gui_app.init_window("road-type-render-test")
    ui_state.update_params()   # what ui.py's params thread does before onroad (the SP toggles the HUD reads)

  @classmethod
  def tearDownClass(cls):
    cls.gui_app.close()
    cls.prefix.__exit__(None, None, None)


class TestRoadTypeIcons(_Window):
  def _render(self, road_type) -> np.ndarray:
    from openpilot.selfdrive.ui.sunnypilot.onroad.road_type import RoadTypeRenderer
    r = RoadTypeRenderer()
    r.road_type = road_type
    return _frame(lambda: r.render(rl.Rectangle(0, 0, 400, 200)))

  def test_every_road_type_value_renders_its_icon(self):
    from openpilot.cereal import custom
    values = custom.LiveMapDataSP.RoadType.schema.enumerants
    self.assertTrue({"unknown", "urban", "highway", "interstate"} <= set(values), values)
    for name, value in values.items():
      with self.subTest(road_type=name):
        a = self._render(value)            # a raise here is the bug (AttributeError draw_triangle on the S1C tree)
        n = _nonblack(a[BOX])
        if name == "unknown":
          self.assertEqual(n, 0, "no icon without a known road type")
          continue
        self.assertGreater(n, 500, f"the {name} icon must actually be drawn")
        r, g, b = (int(v) for v in a[CY, CX, :3])
        if name == "highway":              # the white US-route shield (0xFF at alpha 0xDD)
          self.assertTrue(min(r, g, b) >= 200, (r, g, b))
        elif name == "urban":              # the green street sign
          self.assertTrue(g > 60 and g > r + 40 and g > b, (r, g, b))
        elif name == "interstate":         # blue body, red banner (the banner is a scissored fill of the same shield)
          r, g, b = (int(v) for v in a[CY + 6, CX, :3])
          self.assertTrue(b > 100 and b > r + 60 and b > g + 40, ("body", r, g, b))
          r, g, b = (int(v) for v in a[CY - 20, CX, :3])
          self.assertTrue(r > 120 and r > g + 60 and r > b + 60, ("banner", r, g, b))


class TestRoadTypeUpdate(unittest.TestCase):
  """update() through the REAL ui_state: the road type follows liveMapDataSP only once carState arrived after start."""

  def test_update_follows_the_map_only_after_start(self):
    from openpilot.cereal import messaging
    from openpilot.selfdrive.ui.sunnypilot.onroad.road_type import RoadType, RoadTypeRenderer
    from openpilot.selfdrive.ui.ui_state import ui_state
    sm = ui_state.sm
    keys = ("carState", "liveMapDataSP")
    saved = ({k: (sm.data[k], sm.updated[k], sm.recv_frame[k]) for k in keys}, sm.frame, ui_state._started_frame)
    try:
      lm = messaging.new_message("liveMapDataSP").liveMapDataSP
      lm.roadType = "highway"
      sm.data["liveMapDataSP"], sm.updated["liveMapDataSP"] = lm, True
      sm.frame, ui_state._started_frame = 20, 20      # what _update_status records at the onroad transition
      r = RoadTypeRenderer()
      sm.recv_frame["carState"] = 20                  # carState not received since the start yet
      r.update()
      self.assertEqual(r.road_type, RoadType.unknown)
      sm.recv_frame["carState"] = 21                  # first carState after the start
      r.update()
      self.assertEqual(r.road_type, RoadType.highway)
    finally:
      for k, (d, u, f) in saved[0].items():
        sm.data[k], sm.updated[k], sm.recv_frame[k] = d, u, f
      sm.frame, ui_state._started_frame = saved[1], saved[2]


class TestHudGuard(_Window):
  """HudRendererSP guards the fork's icon like AugmentedRoadViewSP guards the 3X top overlays."""

  def setUp(self):
    from openpilot.selfdrive.ui.sunnypilot.onroad import hud_renderer as mod
    self.logged = []
    spy = type("L", (), {"exception": lambda _s, *a, **k: self.logged.append(a[1])})()
    self._log_patch = mock.patch.object(mod, "cloudlog", spy, create=True)   # create: a tree without the guard has none
    self._log_patch.start()
    self.hud = mod.HudRendererSP()

  def tearDown(self):
    self._log_patch.stop()

  def test_a_raising_icon_skips_the_frame_logs_once_and_restores_the_clip(self):
    calls = []

    def raise_inside_the_banner_scissor(_rect):
      calls.append(1)
      rl.begin_scissor_mode(0, 0, 4, 4)       # what a raise inside the interstate banner leaves behind
      raise RuntimeError("injected")

    rect = rl.Rectangle(0, 0, 400, 200)
    with mock.patch.object(self.hud.road_type_renderer, "render", raise_inside_the_banner_scissor):
      for _ in range(3):
        def draw():
          self.hud.render(rect)                                         # must never raise
          rl.draw_rectangle(300, 150, 20, 20, rl.WHITE)                 # drawn after the HUD: must not be clipped away
        a = _frame(draw)
        self.assertGreater(_nonblack(a[150:170, 300:320]), 300, "the HUD left the icon's 4x4 scissor active")
    self.assertEqual(len(calls), 3, "retried every frame, not latched off")
    self.assertEqual(self.logged, ["road type (render)"], "logged once")

  def test_a_raising_update_is_guarded_too(self):
    from openpilot.selfdrive.ui.ui_state import ui_state
    with mock.patch.object(self.hud.road_type_renderer, "update", side_effect=RuntimeError("injected")), \
         mock.patch.object(ui_state, "received_since_started", return_value=True):
      for _ in range(2):
        self.hud._update_state()                                       # must never raise
    self.assertEqual(self.logged, ["road type (update)"])


if __name__ == "__main__":
  unittest.main()

"""fork: the comma 3X onroad additions of 2026-11-20 -- the confidence dot -- and,
since 2026-12-11, upstream sunnypilot's STOPPED circle as the ONE standstill timer.

The screens are pure display: nothing here touches the brake law, the 2:00
countdown, alert text, priorities or timing. What these tests pin:

  * the confidence number means what the mici ball means: the product of "the
    model does not expect a brake takeover" and "it does not expect a steer
    override", with an empty prediction list failing towards LOW confidence;
  * the colour zones and the dot's bottom-to-top travel are the mici ones;
  * the standstill timer is upstream's STOPPED circle (CircularAlertsRenderer,
    driven for real with pyray's draw calls recorded): "STOPPED" over m:ss, no
    minute cap, hidden while ANY selfdrive alert is up (upstream's gate -- the
    reason the fork's top-right pill existed), and the pill is gone (owner,
    2026-12-11: "go back to using the stopped timer from upstream sunnypilot
    instead of the top right banner we made");
  * the fork's one change to that circle, the blip grace: a carState.standstill
    drop shorter than 1.5 s of rendered frames no longer restarts the clock at
    0:00 (the owner's "looped around", route 000001d7); a longer one still does;
  * the WIRING is ordered: the base 3X view calls the SP top overlay AFTER the
    alert renderer (a full-screen alert is drawn first, then the dot on top),
    behind `gui_app.sunnypilot_ui()`.
"""
import ast
import importlib
import math
import os
import unittest
from pathlib import Path
from unittest import mock

os.environ.setdefault("SCALE", "1.0")  # no auto-scale probing of a monitor in tests

REPO = Path(__file__).resolve().parents[4]
BASE_VIEW = REPO / "openpilot" / "selfdrive" / "ui" / "onroad" / "augmented_road_view.py"

from openpilot.selfdrive.ui.sunnypilot.onroad.confidence_meter import (  # noqa: E402
  CONFIDENCE_HIGH, CONFIDENCE_LOW, confidence_tier, disengage_confidence, dot_y,
)


class TestConfidence(unittest.TestCase):
  def test_no_predicted_takeover_is_full_confidence(self):
    self.assertAlmostEqual(disengage_confidence([0.0] * 5, [0.0] * 5), 1.0)

  def test_product_of_the_two_worst_predictions(self):
    # the WORST (max) sample of each list drives it, exactly like the mici ball
    self.assertAlmostEqual(disengage_confidence([0.0, 0.5, 0.1], [0.2, 0.0]), 0.5 * 0.8)

  def test_certain_takeover_is_zero(self):
    self.assertAlmostEqual(disengage_confidence([1.0], [0.0]), 0.0)

  def test_empty_predictions_fail_towards_low_confidence(self):
    # an empty list is NOT evidence of confidence: never invent a high dot
    self.assertAlmostEqual(disengage_confidence([], []), 0.0)
    self.assertAlmostEqual(disengage_confidence([], [0.5]), 0.0)
    self.assertAlmostEqual(disengage_confidence([0.5], []), 0.0)

  def test_result_is_clamped_to_the_unit_interval(self):
    self.assertAlmostEqual(disengage_confidence([-1.0], [-1.0]), 1.0)
    self.assertAlmostEqual(disengage_confidence([2.0], [0.0]), 0.0)

  def test_colour_zones_are_the_mici_thresholds(self):
    self.assertEqual(confidence_tier(CONFIDENCE_HIGH + 0.01), "high")
    self.assertEqual(confidence_tier(CONFIDENCE_HIGH), "medium")      # strict >
    self.assertEqual(confidence_tier(CONFIDENCE_LOW + 0.01), "medium")
    self.assertEqual(confidence_tier(CONFIDENCE_LOW), "low")
    self.assertEqual(confidence_tier(0.0), "low")

  def test_dot_travels_bottom_to_top(self):
    top, bottom = 100.0, 500.0
    self.assertAlmostEqual(dot_y(0.0, top, bottom), bottom)
    self.assertAlmostEqual(dot_y(1.0, top, bottom), top)
    self.assertAlmostEqual(dot_y(0.5, top, bottom), (top + bottom) / 2)
    # out-of-range values clamp instead of drawing off the track
    self.assertAlmostEqual(dot_y(-1.0, top, bottom), bottom)
    self.assertAlmostEqual(dot_y(2.0, top, bottom), top)


class _RlRecorder:
  """pyray with every draw_* call recorded instead of drawn: no window or GL context is needed."""

  def __init__(self, real):
    self._real, self.calls = real, []

  def __getattr__(self, name):
    if name.startswith("draw_"):
      return lambda *a, **_k: self.calls.append((name, a))
    return getattr(self._real, name)

  def texts(self):
    return [a[1] for name, a in self.calls if name == "draw_text_ex"]


class _GuiStub:
  """What circular_alerts.py takes from gui_app: the frame rate, a font and its two textures (no window here)."""

  def __init__(self, fps):
    self.target_fps = fps

  def font(self, *_a, **_k):
    return None

  def texture(self, *_a, **_k):
    return None


class TestStoppedCircle(unittest.TestCase):
  """The standstill timer is upstream sunnypilot's STOPPED circle again (owner, 2026-12-11). The REAL
  CircularAlertsRenderer runs here: update() once per rendered frame (HudRendererSP calls it once per frame) and
  render() with pyray's draw calls recorded. These pin the circle's behaviour: it hides while a FULL screen alert is up
  (small/mid alerts draw it, fork 2026-12-28), and the fork's one change to upstream's clock, the blip grace."""

  FPS = 20   # the comma 3X (tizi) renders the onroad UI at 20 fps (application._DEFAULT_FPS)

  def setUp(self):
    from openpilot.cereal import messaging
    import openpilot.selfdrive.ui.sunnypilot.onroad.circular_alerts as mod
    from openpilot.selfdrive.ui.ui_state import ui_state
    self.mod, self.ui_state = mod, ui_state

    def reader(service, **fields):
      msg = messaging.new_message(service)
      for key, value in fields.items():
        setattr(getattr(msg, service), key, value)
      return getattr(msg.as_reader(), service)

    self.still, self.moving = reader("carState", standstill=True), reader("carState", standstill=False)
    self.alerts = {size: reader("selfdriveState", alertSize=size) for size in ("none", "small", "mid", "full")}

    class SM(dict):
      recv_frame = {"driverStateV2": 1}       # driver monitoring has published since the start, as on the road

    self.sm = SM(carState=self.still, selfdriveState=self.alerts["none"], longitudinalPlanSP=reader("longitudinalPlanSP"))
    self.rl, self.gui = _RlRecorder(mod.rl), _GuiStub(self.FPS)
    for target, name, value in (
        (ui_state, "sm", self.sm), (ui_state, "started", True), (ui_state, "_started_frame", 0),
        (ui_state, "standstill_timer", True), (ui_state, "developer_ui", DeveloperUiState.OFF),
        (mod, "rl", self.rl), (mod, "gui_app", self.gui),
        (mod, "measure_text_cached", lambda _font, text, size, _spacing=0: self.rl.Vector2(len(text) * size / 2, size))):
      patcher = mock.patch.object(target, name, value)
      patcher.start()
      self.addCleanup(patcher.stop)
    self.circle = mod.CircularAlertsRenderer()

  def run_frames(self, n, standstill=True, alert="none"):
    self.sm["carState"] = self.still if standstill else self.moving
    self.sm["selfdriveState"] = self.alerts[alert]
    for _ in range(n):
      self.circle.update()

  def render(self):
    self.rl.calls.clear()
    self.circle.render(self.rl.Rectangle(30, 30, 2100, 1020))
    return self.rl.texts()

  def test_the_circle_shows_stopped_over_the_clock_when_no_alert_is_up(self):
    self.run_frames(int(30.5 * self.FPS))
    self.assertEqual(self.render(), ["STOPPED", "0:30"])
    drawn = [name for name, _ in self.rl.calls]
    self.assertEqual((drawn.count("draw_circle_v"), drawn.count("draw_ring")), (1, 1))
    stopped = next(a for name, a in self.rl.calls if name == "draw_text_ex" and a[1] == "STOPPED")
    self.assertEqual((stopped[5].r, stopped[5].g, stopped[5].b, stopped[5].a), (255, 175, 3, 240))   # upstream's amber

  def test_the_clock_reads_m_ss_and_minutes_are_not_capped(self):
    for seconds, text in ((0.5, "0:00"), (10.5, "0:10"), (60.5, "1:00"), (90.5, "1:30"), (120.5, "2:00")):
      with self.subTest(seconds=seconds):
        self.circle = self.mod.CircularAlertsRenderer()
        self.run_frames(round(seconds * self.FPS))
        self.assertEqual(self.render(), ["STOPPED", text])
    self.circle._standstill_elapsed_time = 3660.5       # an hour-long stop: the minutes are neither capped nor wrapped
    self.run_frames(self.FPS)
    self.assertEqual(self.render(), ["STOPPED", "61:01"])

  def test_the_timer_draws_under_a_small_alert_and_hides_under_mid_or_full(self):
    """Fork 2026-12-28 (owner: "Stop timer is missing", at a stop on West 61st Ave): upstream's gate
    (`_allow_e2e_alerts` needs selfdriveState.alertSize == none) hid the STOPPED circle for the whole FCA11 hold,
    because the hold's small alert ("stop complete - hold brake pedal") is up from the dead stop to the end. Now the
    timer draws under the small alert (its box sits at the bottom, below the circle); the mid alert box reaches up to
    the ring (review 2026-12-28: ~52 px cover), so mid and full keep it hidden. The clock keeps running while hidden."""
    with self.subTest(alert="small"):
      self.circle = self.mod.CircularAlertsRenderer()
      self.run_frames(10 * self.FPS, alert="small")
      self.assertEqual(self.render(), ["STOPPED", "0:10"], "the timer draws under the small alert")
      self.run_frames(self.FPS // 2)
      self.assertEqual(self.render(), ["STOPPED", "0:10"])
    for size in ("mid", "full"):
      with self.subTest(alert=size):
        self.circle = self.mod.CircularAlertsRenderer()
        self.run_frames(10 * self.FPS, alert=size)
        self.assertEqual((self.render(), self.rl.calls), ([], []), f"nothing draws under a {size} alert")
        self.run_frames(self.FPS // 2)
        self.assertEqual(self.render(), ["STOPPED", "0:10"])

  def test_e2e_alert_fire_under_a_small_alert_never_draws_its_text_as_the_clock(self):
    """review 2026-12-28 (major): GREEN LIGHT / LEAD DEPARTING firing while a small alert blocks e2e rendering left
    self._alert_text on the e2e text; the timer branch must draw the clock from the elapsed time, not that text."""
    from openpilot.cereal import messaging
    lp = messaging.new_message("longitudinalPlanSP")
    lp.longitudinalPlanSP.e2eAlerts.greenLightAlert = True
    self.sm["longitudinalPlanSP"] = lp.as_reader().longitudinalPlanSP
    self.run_frames(10 * self.FPS, alert="small")    # green light fires on the first update()
    rendered = self.render()
    # the clock pauses while the e2e alert's 3 s display timer runs (pre-existing upstream behaviour) -> 0:00 (0:00)
    self.assertEqual(rendered, ["STOPPED", "0:00"])
    self.assertNotIn("GREEN", rendered)
    self.assertNotIn("LIGHT", rendered)

  def test_the_standstill_timer_setting_off_draws_no_timer(self):
    self.ui_state.standstill_timer = False
    self.run_frames(10 * self.FPS)
    self.assertEqual((self.render(), self.rl.calls), ([], []))

  # --- the blip grace (fork, 2026-12-11: "the stopped timer looped around") ---------------------------------------------
  # Upstream's clock restarted at 0:00 on the first frame with carState.standstill False. A False run shorter than
  # STANDSTILL_BLIP_S (1.5 s of rendered frames: 30 at the 3X's 20 fps) is now a blip the clock counts through; a run that
  # long is a departure and resets it as before.

  def test_the_grace_is_one_and_a_half_seconds_of_rendered_frames(self):
    self.assertEqual(self.mod.STANDSTILL_BLIP_S, 1.5)

  def test_a_blip_shorter_than_the_grace_neither_resets_nor_pauses_the_clock(self):
    for fps, blip in ((20, 29), (60, 89)):              # the longest blip: 1.45 s at 20 fps, 1.483 s at 60 fps
      with self.subTest(fps=fps):
        self.gui.target_fps = fps
        self.circle = self.mod.CircularAlertsRenderer()
        self.run_frames(60 * fps)
        self.run_frames(blip, standstill=False)
        self.assertEqual(self.render(), [], "the circle itself still hides while carState.standstill is False")
        self.run_frames(fps // 2)
        self.assertAlmostEqual(self.circle._standstill_elapsed_time, (60 * fps + blip + fps // 2) / fps, places=6)
        self.assertEqual(self.render(), ["STOPPED", "1:01"])

  def test_a_drop_as_long_as_the_grace_is_a_departure_and_resets_the_clock(self):
    for fps, drop in ((20, 30), (60, 90)):              # exactly 1.5 s
      with self.subTest(fps=fps):
        self.gui.target_fps = fps
        self.circle = self.mod.CircularAlertsRenderer()
        self.run_frames(60 * fps)
        self.run_frames(drop, standstill=False)
        self.assertEqual(self.circle._standstill_elapsed_time, 0.0)
        self.run_frames(fps // 2)
        self.assertEqual(self.render(), ["STOPPED", "0:00"])

  def test_tonights_stop_does_not_loop_around(self):
    """Route 000001d7: in Park, carState.standstill True from 0.1 to 36.1 min, then False for a moment at 36.1 min and
    again at 37.1 min. Upstream's clock restarted at 0:00 at 36.1 min; with the grace the clock never goes backwards and
    reads the whole stop."""
    for blip in (1, self.FPS):                          # a one-frame blip, and a whole second
      with self.subTest(blip_frames=blip):
        self.circle = self.mod.CircularAlertsRenderer()
        shown, frames = [], 0
        # ends on a half second: the clock is a float sum, so a whole second can read as the one before it
        for standstill, n in ((True, 36 * 60 * self.FPS), (False, blip), (True, 60 * self.FPS), (False, blip),
                              (True, 60 * self.FPS + self.FPS // 2)):
          self.sm["carState"] = self.still if standstill else self.moving
          for _ in range(n):
            self.circle.update()
            minute, second = self.circle._alert_text.split(":")
            shown.append(int(minute) * 60 + int(second))
          frames += n
        backwards = [i for i in range(1, len(shown)) if shown[i] < shown[i - 1]]
        self.assertEqual(backwards, [], "the clock went backwards (looped around)")
        self.assertAlmostEqual(self.circle._standstill_elapsed_time, frames / self.FPS, places=3)
        total = frames // self.FPS
        self.assertEqual(self.render(), ["STOPPED", f"{total // 60}:{total % 60:02d}"])
        self.assertGreaterEqual(total, 38 * 60)

  def test_every_blip_gets_its_own_grace(self):
    self.run_frames(60 * self.FPS)
    for _ in range(3):
      self.run_frames(self.FPS, standstill=False)       # a 1 s blip ...
      self.run_frames(10 * self.FPS)                    # ... and standing again: the grace re-arms
    self.run_frames(self.FPS // 2)                      # 60 + 3 x 11 + 0.5 s
    self.assertEqual(self.render(), ["STOPPED", "1:33"])

  def test_the_grace_only_follows_a_standstill(self):
    # a drive that starts while moving has nothing to bridge: the clock stays at 0, and the first stop starts at 0:00
    self.run_frames(self.FPS // 2, standstill=False)
    self.assertEqual(self.circle._standstill_elapsed_time, 0.0)
    self.run_frames(self.FPS // 2)
    self.assertEqual(self.render(), ["STOPPED", "0:00"])


def _code_names(path):
  """every identifier the module's CODE uses (names, attributes, defs, imports), not its comments or docstrings."""
  names = set()
  for node in ast.walk(ast.parse(path.read_text())):
    if isinstance(node, ast.Name):
      names.add(node.id)
    elif isinstance(node, ast.Attribute):
      names.add(node.attr)
    elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
      names.add(node.name)
    elif isinstance(node, ast.ImportFrom):
      names.add(node.module or "")
      names.update(alias.name for alias in node.names)
    elif isinstance(node, ast.Import):
      names.update(alias.name for alias in node.names)
  return names


def _string_constants(path):
  """every string literal in the module's code (a docstring is one literal, so a word inside it does not count)."""
  try:
    tree = ast.parse(path.read_text())
  except (SyntaxError, UnicodeDecodeError):
    return set()
  return {node.value for node in ast.walk(tree) if isinstance(node, ast.Constant) and isinstance(node.value, str)}


class TestWiring(unittest.TestCase):
  """The overlay must be drawn LAST, or a full-screen alert covers the timer."""

  def test_base_view_calls_the_sp_overlay_after_the_alert_renderer(self):
    tree = ast.parse(BASE_VIEW.read_text())
    render = None
    for node in ast.walk(tree):
      if isinstance(node, ast.FunctionDef) and node.name == "_render":
        render = node
    self.assertIsNotNone(render, "AugmentedRoadView._render not found")
    seg = ast.get_source_segment(BASE_VIEW.read_text(), render)

    alert_call = seg.index("self.alert_renderer.render(")
    overlay_call = seg.index("AugmentedRoadViewSP.render_top_overlays(self, self._content_rect)")
    self.assertGreater(overlay_call, alert_call,
                       "the top overlay must be drawn AFTER the alert renderer")

    # and it must be behind the sunnypilot-UI guard, like the existing SP hooks
    guard = seg.index("if gui_app.sunnypilot_ui():")
    self.assertLess(guard, overlay_call)
    self.assertGreater(overlay_call, guard)
    self.assertLess(overlay_call - guard, 120, "overlay call should sit inside the sunnypilot_ui() block")

  def test_confidence_is_wired_into_the_sp_mixin(self):
    sp_view = (REPO / "openpilot" / "selfdrive" / "ui" / "sunnypilot" / "onroad" / "augmented_road_view.py").read_text()
    self.assertIn("render_top_overlays", sp_view)
    self.assertIn("self._confidence_meter.render(", sp_view)

  def test_there_is_exactly_one_stop_timer(self):
    """Owner, 2026-12-11: "can we go back to using the stopped timer from upstream sunnypilot instead of the top right
    banner we made?"

    The ONE standstill timer is upstream's STOPPED circle in CircularAlertsRenderer (drawn for real in
    TestStoppedCircle); the fork's top-right pill (hold_timer.py, HoldTimerOverlay) is gone, and nothing feeds or draws
    a second one. (From 2026-11-25 to 2026-12-11 this test asserted the opposite: the pill as the only timer and a
    circle that drew none.)
    """
    onroad = REPO / "openpilot" / "selfdrive" / "ui" / "sunnypilot" / "onroad"
    self.assertFalse((onroad / "hold_timer.py").exists(), "the pill's module must be gone")
    with self.assertRaises(ModuleNotFoundError):
      importlib.import_module("openpilot.selfdrive.ui.sunnypilot.onroad.hold_timer")

    # names in the CODE (comments and docstrings may tell the history)
    for path in (onroad / "augmented_road_view.py", onroad / "hud_renderer.py"):
      for banned in ("hold_timer", "HoldTimer", "standstill_elapsed_time", "standstill_timer_running"):
        self.assertFalse([n for n in _code_names(path) if banned in n], f"{path.name} still references {banned}")
    self.assertFalse([n for n in _code_names(onroad / "augmented_road_view.py") if "standstill" in n],
                     "the top overlay must not draw a standstill timer")

    # exactly one module of the UI draws a "STOPPED" label: upstream's circle
    ui = REPO / "openpilot" / "selfdrive" / "ui"
    labels = sorted(p.relative_to(ui).as_posix() for p in ui.rglob("*.py")
                    if "tests" not in p.parts and "STOPPED" in _string_constants(p))
    self.assertEqual(labels, ["sunnypilot/onroad/circular_alerts.py"])
    self.assertIn('alert_alt_text = "STOPPED"', CIRCULAR.read_text())

  def test_confidence_has_a_toggle_and_defaults_on(self):
    keys = (REPO / "openpilot" / "common" / "params_keys.h").read_text()
    self.assertIn('{"ConfidenceMeter", {PERSISTENT | BACKUP, BOOL, "1"}}', keys)
    visuals = (REPO / "openpilot" / "selfdrive" / "ui" / "sunnypilot" / "layouts" / "settings" / "visuals.py").read_text()
    self.assertIn('"ConfidenceMeter": (', visuals)
    ui_state = (REPO / "openpilot" / "selfdrive" / "ui" / "sunnypilot" / "ui_state.py").read_text()
    self.assertIn('self.params.get_bool("ConfidenceMeter")', ui_state)

  def test_the_new_key_is_under_the_compiled_libparams_guard(self):
    # review fix: the UI reads ConfidenceMeter while it builds Settings > Display at startup, so a stale libparams_c.so
    # (no such key) would stop the UI from starting; test_param_reachability checks every FORK_KEY_PREFIXES key against
    # the REAL compiled registry, and CI runs it on the prebuilt tree
    from openpilot.sunnypilot.fork.tests import check_param_reachability as CPR
    self.assertTrue("ConfidenceMeter".startswith(CPR.FORK_KEY_PREFIXES))


# --- review fixes (2026-11-20) ------------------------------------------------------------------------------------------
from openpilot.selfdrive.ui.sunnypilot.onroad.confidence_meter import (  # noqa: E402
  DEV_UI_RIGHT_COLUMN_WIDTH, DOT_RADIUS, EDGE_INSET, dot_center_inset,
)
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui import DeveloperUiState  # noqa: E402

DEV_UI = REPO / "openpilot" / "selfdrive" / "ui" / "sunnypilot" / "onroad" / "developer_ui" / "__init__.py"
CIRCULAR = REPO / "openpilot" / "selfdrive" / "ui" / "sunnypilot" / "onroad" / "circular_alerts.py"
RING = math.ceil(DOT_RADIUS * math.sqrt(2)) + 1     # the black masking ring draw_gradient_dot draws around the dot


def _local_int(path, func, name):
  """the int literal assigned to `name` inside function `func` of `path` (pins our copy of another file's geometry)."""
  for node in ast.walk(ast.parse(path.read_text())):
    if isinstance(node, ast.FunctionDef) and node.name == func:
      for sub in ast.walk(node):
        if isinstance(sub, ast.Assign) and any(isinstance(t, ast.Name) and t.id == name for t in sub.targets):
          return ast.literal_eval(sub.value)
  raise AssertionError(f"{name} not found in {func}")


class TestDotClearsTheDeveloperColumn(unittest.TestCase):
  """With Developer UI = Right/Both (the owner runs Both) the dot must not sit on the column's labels and units."""

  def test_column_geometry_is_the_developer_ui_one(self):
    width = _local_int(DEV_UI, "_draw_right_dev_ui", "container_width")
    border = _local_int(DEV_UI, "_draw_right_dev_ui", "UI_BORDER_SIZE")
    self.assertEqual(DEV_UI_RIGHT_COLUMN_WIDTH, width + 2 * border)   # x = right - width - 2*border

  def test_track_moves_left_of_the_column_only_when_it_is_shown(self):
    self.assertEqual(dot_center_inset(DeveloperUiState.OFF), EDGE_INSET)
    self.assertEqual(dot_center_inset(DeveloperUiState.BOTTOM), EDGE_INSET)
    for mode in (DeveloperUiState.RIGHT, DeveloperUiState.BOTH):
      # the ring's right edge stays >= 16 px left of the column's left edge
      self.assertGreaterEqual(dot_center_inset(mode) - RING, DEV_UI_RIGHT_COLUMN_WIDTH + 16)

  def test_without_the_column_the_dot_still_clears_the_stopped_circle(self):
    # CircularAlertsRenderer: centre x = right - 250 - adj - 3*UI_BORDER_SIZE(30), radius 250, adj 100 without the column
    circle_right_edge_inset = 250 + 100 + 3 * 30 - 250
    self.assertGreater(circle_right_edge_inset - (EDGE_INSET + RING), 100)
    self.assertIn("dev_ui_width_adjustment = 180 if ui_state.developer_ui in (DeveloperUiState.RIGHT, DeveloperUiState.BOTH) "
                  "else 100", CIRCULAR.read_text())


class TestTopOverlayGuard(unittest.TestCase):
  """A raise in the dot skips that frame only: render_top_overlays never raises, the first failure is logged once, and
  the dot draws again on the next frame (retry, not a latch). The overlay draws no stop timer (owner, 2026-12-11)."""

  def setUp(self):
    from openpilot.cereal import messaging
    import openpilot.selfdrive.ui.sunnypilot.onroad.augmented_road_view as sp_view_mod
    from openpilot.selfdrive.ui.ui_state import ui_state
    self.mod, self.ui_state = sp_view_mod, ui_state
    self._saved = {k: getattr(ui_state, k, None) for k in ("sm", "started", "confidence_meter", "standstill_timer")}
    sd = messaging.new_message("selfdriveState")
    sd.selfdriveState.alertSize = "small"           # "stop complete - hold brake pedal" is up during every hold
    cs = messaging.new_message("carState")
    cs.carState.standstill = True
    setattr(ui_state, "sm", {"selfdriveState": sd.selfdriveState.as_reader(), "carState": cs.carState.as_reader()})
    ui_state.started, ui_state.confidence_meter, ui_state.standstill_timer = True, True, True
    self.logged = []
    self._orig_log = sp_view_mod.cloudlog
    setattr(sp_view_mod, "cloudlog", type("L", (), {"exception": lambda _s, *a, **k: self.logged.append(a[1])})())

  def tearDown(self):
    setattr(self.mod, "cloudlog", self._orig_log)
    for k, v in self._saved.items():
      setattr(self.ui_state, k, v)

  def _view(self, fail_frames):
    drawn = []

    class Flaky:
      def __init__(self, name):
        self.name, self.calls = name, 0

      def update(self):
        pass

      def render(self, *_a):
        self.calls += 1
        if self.calls in fail_frames:
          raise RuntimeError(f"{self.name} injected failure")
        drawn.append((self.name, self.calls))

    view = object.__new__(self.mod.AugmentedRoadViewSP)    # no textures/fonts: only the overlay path is under test
    vars(view).update(_confidence_meter=Flaky("dot"), _top_overlay_errors_logged=set())
    return view, drawn

  def test_a_raise_skips_one_frame_logs_once_and_the_next_frame_draws(self):
    view, drawn = self._view(fail_frames={1, 3})
    for _ in range(4):
      view.render_top_overlays(None)                     # must never raise
    self.assertEqual(drawn, [("dot", 2), ("dot", 4)])
    self.assertEqual(self.logged, ["confidence meter"])  # once, not per frame

  def test_the_overlay_draws_no_stop_timer_at_a_held_stop(self):
    # setUp is a held stop (carState.standstill, StandstillTimer on, the small hold alert up): exactly where the pill
    # used to draw. This view has no pill and no HUD clock, so an overlay that still tried to draw a timer would log a
    # failure or raise.
    view, drawn = self._view(fail_frames=set())
    view.render_top_overlays(None)
    self.assertEqual(drawn, [("dot", 1)])
    self.assertEqual(self.logged, [])


if __name__ == "__main__":
  unittest.main()

"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl
from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.ui_state import UIStatus, ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.sunnypilot.onroad.confidence_meter import ConfidenceMeter

BORDER_COLORS_SP = {
  UIStatus.LAT_ONLY: rl.Color(0x00, 0xC8, 0xC8, 0xFF),  # Cyan for lateral-only state
  UIStatus.LONG_ONLY: rl.Color(0x96, 0x1C, 0xA8, 0xFF),  # Purple for longitudinal-only state
}

# (start, end) as fractions of the fade height, (start, end) alpha; eases in like onroad_fade.png's center
FADE_HEIGHT = 0.3
FADE_BANDS = ((0.0, 0.4, 0, 20), (0.4, 0.75, 20, 110), (0.75, 1.0, 110, 210))


class AugmentedRoadViewSP:
  def __init__(self):
    self._fade_alpha_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    # comma 3X addition: the confidence dot (the mici confidence ball).  The
    # standstill timer is upstream's STOPPED circle again (CircularAlertsRenderer).
    self._confidence_meter = ConfidenceMeter()
    self._top_overlay_errors_logged: set[str] = set()

  def update_fade_out_bottom_overlay(self, _content_rect):
    # Fade out bottom of overlays for looks (only when engaged)
    fade_alpha = self._fade_alpha_filter.update(ui_state.status != UIStatus.DISENGAGED)
    if ui_state.torque_bar and fade_alpha > 1e-2:
      # the device UI renders in software: a full-screen texture blend drops tizi from 20 to 10 fps
      h = _content_rect.height * FADE_HEIGHT
      y = _content_rect.y + _content_rect.height - h
      for f0, f1, a0, a1 in FADE_BANDS:
        y0, y1 = int(y + h * f0), int(y + h * f1)
        rl.draw_rectangle_gradient_v(int(_content_rect.x), y0, int(_content_rect.width), y1 - y0,
                                     rl.Color(0, 0, 0, int(a0 * fade_alpha)), rl.Color(0, 0, 0, int(a1 * fade_alpha)))

  def render_top_overlays(self, content_rect: rl.Rectangle) -> None:
    """Draw the 3X addition that must sit ON TOP of the alert layer: the confidence dot.

    Called by AugmentedRoadView._render at the end of its overlay stack (after the
    HUD, the alert renderer and the driver-state renderer), so it cannot be covered
    by an alert box.

    * The confidence dot (the comma 4's confidence ball) on the right edge - off
      while a FULL alert is up: an urgent takeover screen is not the place for it,
      and mici's own full alert covers the ball the same way.

    No standstill timer is drawn here (owner, 2026-12-11: "can we go back to using the
    stopped timer from upstream sunnypilot instead of the top right banner we made?").
    The fork's top-right pill is gone; the timer is upstream's STOPPED circle again,
    drawn by CircularAlertsRenderer inside the HUD; since 2026-12-28 it draws under alertSize none or small (the
    STOPPED clock under the FCA11 hold's small alert); the e2e circular alerts still need no alert up.

    The dot is drawn under its OWN guard (review fix, 2026-11-20): this runs every frame in the process that also draws
    the alert layer, so a raise here must never end the UI process. A failure skips that frame, its first failure is
    logged once, and it is tried again on the next frame. Only this call is guarded - the alert renderer and the HUD
    are not.
    """
    if not ui_state.started:
      return

    alert_size = ui_state.sm['selfdriveState'].alertSize
    if ui_state.confidence_meter and alert_size != log.SelfdriveState.AlertSize.full:
      try:
        self._confidence_meter.update()
        self._confidence_meter.render(content_rect)
      except Exception:
        self._top_overlay_failed("confidence meter")

  def _top_overlay_failed(self, element: str) -> None:
    """Log the first failure of one top-overlay element, with its traceback; never raises."""
    if element in self._top_overlay_errors_logged:
      return
    self._top_overlay_errors_logged.add(element)
    try:
      cloudlog.exception("3X top overlay failed (%s): skipped this frame, retried every frame, logged once", element)
    except Exception:
      pass

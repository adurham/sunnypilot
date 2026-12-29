"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl

from openpilot.cereal import log
from openpilot.selfdrive.ui import UI_BORDER_SIZE
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui import DeveloperUiState
from openpilot.system.ui.lib.application import gui_app, FontWeight, FONT_SCALE
from openpilot.system.ui.lib.text_measure import measure_text_cached

# fork (2026-12-11, owner: "the stopped timer looped around"): carState.standstill can drop for a moment while the car
# stands still. On route 000001d7, in Park with the engine idling, it read False at 36.1 min (vEgo 0.10 -> 0.06 m/s)
# and again at 37.1 min (0.04 -> 0.02), and upstream's clock below restarted at 0:00 on the first such frame. A
# standstill=False run SHORTER than this many seconds of rendered frames is now a blip: the clock neither resets nor
# pauses (it counts on through it, as if the car had stood still). A run this long is a departure and resets the clock
# exactly as before. Frame-count based, like the clock itself. The circle's drawing is unchanged: it is still hidden
# on the blip's frames, as upstream hides it whenever carState.standstill is False. Display only.
STANDSTILL_BLIP_S = 1.5


class CircularAlertsRenderer:
  def __init__(self):
    self._green_light_alert_img = gui_app.texture("../../sunnypilot/selfdrive/assets/images/green_light.png", 250, 250)
    self._lead_depart_alert_img = gui_app.texture("../../sunnypilot/selfdrive/assets/images/lead_depart.png", 250, 250)

    self._e2e_alert_display_timer = 0
    self._e2e_alert_frame = 0
    self._green_light_alert = False
    self._lead_depart_alert = False
    self._standstill_elapsed_time = 0.0
    self._is_standstill = False
    self._standstill_gap_frames: int | None = None  # fork: frames since carState.standstill was last True (None: never)
    self._alert_text = ""
    self._alert_img = None
    self._allow_e2e_alerts = False

  def update(self) -> None:
    sm = ui_state.sm
    lp_sp = sm['longitudinalPlanSP']
    car_state = sm['carState']
    self._green_light_alert = lp_sp.e2eAlerts.greenLightAlert
    self._lead_depart_alert = lp_sp.e2eAlerts.leadDepartAlert
    self._is_standstill = car_state.standstill

    # fork: a standstill blip shorter than STANDSTILL_BLIP_S is not a departure (see the constant)
    if self._is_standstill:
      self._standstill_gap_frames = 0
    elif self._standstill_gap_frames is not None:
      self._standstill_gap_frames += 1
    standstill_blip = (not self._is_standstill and self._standstill_gap_frames is not None and
                       self._standstill_gap_frames / gui_app.target_fps < STANDSTILL_BLIP_S)

    if not ui_state.started:
      self._standstill_elapsed_time = 0.0

    self._allow_e2e_alerts = sm['selfdriveState'].alertSize == log.SelfdriveState.AlertSize.none and \
                             ui_state.received_since_started('driverStateV2')

    if self._green_light_alert or self._lead_depart_alert:
      self._e2e_alert_display_timer = 3 * gui_app.target_fps
      # reset onroad sleep timer for e2e alerts
      ui_state.reset_onroad_sleep_timer()

    if self._e2e_alert_display_timer > 0:
      self._e2e_alert_frame += 1
      self._e2e_alert_display_timer -= 1

      if self._green_light_alert:
        self._alert_text = "GREEN\nLIGHT"
        self._alert_img = self._green_light_alert_img
      elif self._lead_depart_alert:
        self._alert_text = "LEAD VEHICLE\nDEPARTING"
        self._alert_img = self._lead_depart_alert_img

    elif ui_state.standstill_timer and (self._is_standstill or standstill_blip):
      self._alert_img = None
      self._standstill_elapsed_time += 1.0 / gui_app.target_fps
      minute = int(self._standstill_elapsed_time / 60)
      second = int(self._standstill_elapsed_time - (minute * 60))
      self._alert_text = f"{minute:01d}:{second:02d}"
      self._e2e_alert_frame += 1

    else:
      self._e2e_alert_frame = 0
      if not self._is_standstill and not standstill_blip:
        self._standstill_elapsed_time = 0.0

  def render(self, rect: rl.Rectangle) -> None:
    # fork (2026-12-28, owner: "Stop timer is missing" at a stop-complete hold; review fixes same day): upstream gated
    # the whole circle on alertSize == none, and the FCA11 hold's small alert ("stop complete - hold brake pedal") is
    # up for the whole stop, so the STOPPED clock was hidden exactly where the owner wanted it. The timer now draws
    # under alertSize none or small (the small box sits at the bottom, below the circle; the mid box reaches up to the
    # ring, so mid and full keep it hidden). The e2e alerts (GREEN LIGHT / LEAD DEPARTING) keep upstream's stricter
    # alertSize == none gate.
    alert_size = ui_state.sm['selfdriveState'].alertSize
    timer_visible = (ui_state.standstill_timer and self._is_standstill and
                     alert_size in (log.SelfdriveState.AlertSize.none, log.SelfdriveState.AlertSize.small) and
                     ui_state.received_since_started('driverStateV2'))
    e2e_visible = self._allow_e2e_alerts and self._e2e_alert_display_timer > 0
    if not (e2e_visible or timer_visible):
      return
    show_timer = timer_visible and not e2e_visible

    e2e_alert_size = 250
    dev_ui_width_adjustment = 180 if ui_state.developer_ui in (DeveloperUiState.RIGHT, DeveloperUiState.BOTH) else 100

    x = rect.x + rect.width - e2e_alert_size - dev_ui_width_adjustment - (UI_BORDER_SIZE * 3)
    y = rect.y + rect.height / 2 + 20

    alert_rect = rl.Rectangle(x - e2e_alert_size, y - e2e_alert_size, e2e_alert_size * 2, e2e_alert_size * 2)
    center = rl.Vector2(alert_rect.x + alert_rect.width / 2, alert_rect.y + alert_rect.height / 2)

    # Pulse logic
    is_pulsing = (self._e2e_alert_frame % gui_app.target_fps) < (gui_app.target_fps / 2.5)

    # Standstill Timer (STOPPED) should be static white
    if show_timer:
      frame_color = rl.Color(255, 255, 255, 75)
    else:
      frame_color = rl.Color(255, 255, 255, 75) if is_pulsing else rl.Color(0, 255, 0, 75)

    # Draw Circle
    rl.draw_circle_v(center, e2e_alert_size, rl.Color(0, 0, 0, 190))
    # Draw Ring (Border)
    rl.draw_ring(center, e2e_alert_size - 7.5, e2e_alert_size + 7.5, 0, 360, 0, frame_color)

    # Draw Image
    if self._alert_img and e2e_visible:
      img_x = center.x - self._alert_img.width / 2
      img_y = center.y - self._alert_img.height / 2
      rl.draw_texture_ex(self._alert_img, rl.Vector2(img_x, img_y), 0.0, 1.0, rl.WHITE)

    # Draw Text
    txt_color = rl.Color(255, 255, 255, 255) if is_pulsing else rl.Color(0, 255, 0, 190)
    font = gui_app.font(FontWeight.BOLD)
    text_size = 48
    spacing = 0

    lines = self._alert_text.split('\n')

    # Position text at bottom of alert circle
    bottom_y = (alert_rect.y + alert_rect.height) - (alert_rect.height / 7)

    # Draw lines upwards from bottom
    current_y = bottom_y - (len(lines) * text_size * FONT_SCALE)

    if show_timer:
      # Standstill Timer Text
      alert_alt_text = "STOPPED"
      top_text_size = 80
      measure_top = measure_text_cached(font, alert_alt_text, top_text_size, spacing)
      top_y = alert_rect.y + alert_rect.height / 3.5
      rl.draw_text_ex(font, alert_alt_text, rl.Vector2(center.x - measure_top.x / 2, top_y), top_text_size, spacing, rl.Color(255, 175, 3, 240))

      # Timer: formatted from the clock itself, NOT from self._alert_text (review 2026-12-28: a GREEN LIGHT / LEAD
      # DEPARTING firing while a small alert blocks e2e rendering leaves self._alert_text on that e2e text; the clock
      # branch must never draw it as the time).
      minute = int(self._standstill_elapsed_time / 60)
      second = int(self._standstill_elapsed_time - (minute * 60))
      timer_text = f"{minute:01d}:{second:02d}"
      timer_text_size = 100
      measure_timer = measure_text_cached(font, timer_text, timer_text_size, spacing)
      timer_y = (alert_rect.y + alert_rect.height) - (alert_rect.height / 5) - measure_timer.y
      rl.draw_text_ex(font, timer_text, rl.Vector2(center.x - measure_timer.x / 2, timer_y), timer_text_size, spacing, rl.WHITE)
    else:
      for line in lines:
        measure = measure_text_cached(font, line, text_size, spacing)
        line_x = center.x - measure.x / 2
        rl.draw_text_ex(font, line, rl.Vector2(line_x, current_y), text_size, spacing, txt_color)
        current_y += text_size * FONT_SCALE

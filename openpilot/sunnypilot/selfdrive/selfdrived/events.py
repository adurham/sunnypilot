"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log, custom
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import EventsBase, Priority, ET, Alert, \
  NoEntryAlert, ImmediateDisableAlert, EngagementAlert, NormalPermanentAlert, AlertCallbackType, wrong_car_mode_alert
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import PCM_LONG_REQUIRED_MAX_SET_SPEED, CONFIRM_SPEED_THRESHOLD
from openpilot.common.hardware import HARDWARE
from openpilot.sunnypilot.selfdrive.controls.lib.turn_desire_gate import TurnAssistWarning

AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus
VisualAlert = car.CarControl.HUDControl.VisualAlert
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
AudibleAlertSP = custom.SelfdriveStateSP.AudibleAlert
EventNameSP = custom.OnroadEventSP.EventName
# fork (B8 sync): upstream split selfdriveState.alertSound's warningImmediate @5 into warningImmediateSystem @5 (critical.wav)
# and warningImmediateUser @11 (dm_critical.wav). The car-side enum above still has warningImmediate = 5, which soundd would
# now play as critical.wav. The fork's urgent brake alerts (BRAKE NOW, the two hold alerts, FCA11 braking failed) keep
# the sound they had on B6 (dm_critical.wav) through this constant. Open question Q-SND1 (s1/S1-open-questions.md).
WARNING_IMMEDIATE_B6_SOUND = log.SelfdriveState.AudibleAlert.warningImmediateUser


# get event name from enum
EVENT_NAME_SP = {v: k for k, v in EventNameSP.schema.enumerants.items()}

IS_MICI = HARDWARE.get_device_type() == 'mici'


FCA11_STOP_COMPLETE_ALERT = Alert("stop complete - hold brake pedal", "FCA11 is holding the stop; keep a foot ready",
                                  AlertStatus.normal, AlertSize.small, Priority.LOW, VisualAlert.none, AudibleAlert.none, 2.)
FCA11_STOP_COMPLETE_BLINKER_ALERT = Alert("Blinker on: press gas to go", "FCA11 is holding the stop; keep a foot ready",
                                          AlertStatus.normal, AlertSize.small, Priority.LOW, VisualAlert.none,
                                          AudibleAlert.none, 2.)
_BLINKER_HOLD_CACHE = {"t": None, "on": True}


def blinker_hold_banner_enabled() -> bool:
  """Is the blinker hold on (for the banner text)? The planner's own rule: ON unless /data/blinker_hold_off exists. The
  file is stat()ed at most once a second, and only while the hold banner is up with a blinker on (the only caller)."""
  now = time.monotonic()
  c = _BLINKER_HOLD_CACHE
  if c["t"] is None or now - c["t"] >= 1.0:
    c["t"] = now
    try:
      from openpilot.sunnypilot.fork.standstill_launch import blinker_hold_killed
      c["on"] = not blinker_hold_killed()
    except Exception:
      c["on"] = True
  return bool(c["on"])


def fca11_stop_complete_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  if (CS.leftBlinker or CS.rightBlinker) and blinker_hold_banner_enabled():
    return FCA11_STOP_COMPLETE_BLINKER_ALERT
  return FCA11_STOP_COMPLETE_ALERT


# L5 (2026-12-12): with longitudinal held off nothing can prove the panda clear again before the next onroad session, so
# every alert about the FCA11 braking-unavailable latch names the remedy: an offroad -> onroad cycle. L5 X6: worded as
# the ignition cycle, which the logs prove is enough - no reboot (49/49 next routes started unlatched, 33 on the same
# boot; the comma goes offroad <= 0.13 s after key-off; the shortest proven off->on cycles were 3.6-3.9 s:
# l5-latch/grace/REPORT.md section d) - because Settings > Device > Reboot answers "Disengage to Reboot" while MADS is
# paused in Park, the common case.
# Widths (Inter, alert_renderer.py sizes; scripts/alert_text_width.py): every mid-size line fits 1660 px, i.e. even with
# a 300 px sidebar showing, because _draw_centered does not wrap (this one: 1359.5 px).
FCA11_REMEDY_TEXT = "To restore: stop in P, turn the car off and on"
# L5 Y2 (delta review defect 3): the long-only takeover's second line is NEUTRAL about steering. The variant is picked
# from the Mads TOGGLE (CarParams), not live lateral: with UEM off and long engaged by RES alone, or lateral turned off
# with LKAS, MADS is not steering, so "steering stays on" would promise what is not there.
FCA11_LONG_DROPPED_LATERAL_ALERT = Alert("TAKE CONTROL OF SPEED", "FCA11 braking failed: speed control is off",
                                         AlertStatus.critical, AlertSize.full, Priority.HIGHEST, VisualAlert.none,
                                         WARNING_IMMEDIATE_B6_SOUND, 4.)
FCA11_LONG_DROPPED_ALL_ALERT = Alert("TAKE CONTROL IMMEDIATELY", "FCA11 braking failed: openpilot is off",
                                     AlertStatus.critical, AlertSize.full, Priority.HIGHEST, VisualAlert.none,
                                     WARNING_IMMEDIATE_B6_SOUND, 4.)
FCA11_ENGAGE_REFUSED_ALERT = Alert("openpilot Unavailable", FCA11_REMEDY_TEXT, AlertStatus.normal, AlertSize.mid,
                                   Priority.LOW, VisualAlert.none, AudibleAlert.refuse, 3.)
# 2026-12-29 (review H1): the same interlock raised by the LEVER alone (car_specific.py: not in D = no FCA11 braking).
# Nothing failed and no ignition cycle is needed, so these name the lever. "left D", not "is not in D": after a short knock
# it is back there before the driver reads this.
FCA11_LEVER_DROPPED_LATERAL_ALERT = Alert("TAKE CONTROL OF SPEED", "Lever left D: speed control is off",
                                          AlertStatus.critical, AlertSize.full, Priority.HIGHEST, VisualAlert.none,
                                          WARNING_IMMEDIATE_B6_SOUND, 4.)
FCA11_LEVER_DROPPED_ALL_ALERT = Alert("TAKE CONTROL IMMEDIATELY", "Lever left D: openpilot is off",
                                      AlertStatus.critical, AlertSize.full, Priority.HIGHEST, VisualAlert.none,
                                      WARNING_IMMEDIATE_B6_SOUND, 4.)
FCA11_LEVER_REFUSED_ALERT = Alert("openpilot Unavailable", "Shift to D first: openpilot only brakes in D",
                                  AlertStatus.normal, AlertSize.mid, Priority.LOW, VisualAlert.none, AudibleAlert.refuse, 3.)


def fca11_lever_alone(CS: car.CarState, sm: messaging.SubMaster) -> bool:
  """Is the interlock up only because the lever is out of D? The latch wins when both hold (its remedy is the longer one),
  and anything unreadable (tests, replays) words the alert as the latch's, as before."""
  try:
    return CS.gearShifter != car.CarState.GearShifter.drive and not bool(sm['carStateSP'].fca11Unavailable)
  except Exception:
    return False


def fca11_long_dropped_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  """Long-only takeover when MADS keeps lateral (CarParams.alternativeExperience carries ENABLE_MADS, set by card from the
  Mads toggle); without MADS the same pcmDisable drops lateral too, and the text must not promise steering."""
  mads = bool(int(getattr(CP, "alternativeExperience", 0) or 0) & ALTERNATIVE_EXPERIENCE.ENABLE_MADS)
  if fca11_lever_alone(CS, sm):
    return FCA11_LEVER_DROPPED_LATERAL_ALERT if mads else FCA11_LEVER_DROPPED_ALL_ALERT
  return FCA11_LONG_DROPPED_LATERAL_ALERT if mads else FCA11_LONG_DROPPED_ALL_ALERT


def fca11_engage_refused_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  return FCA11_LEVER_REFUSED_ALERT if fca11_lever_alone(CS, sm) else FCA11_ENGAGE_REFUSED_ALERT


# fork (lane TA, 2026-12-05): turn assist ending. The model keeps the turn desire for 100 model frames (5.00 s) after it
# reaches it, then the turn unwinds (F-VIDEO-REPLAY-2026-12-04, mark #2). selfdrived updates TURN_ASSIST_WARNING every
# frame from the published laneTurnDirection (the turn direction the model has: it starts on the frame the desire reached
# the model); 4.0 s later, with the blinker still on and the wheel still turned toward the turn, the turn alert's text
# becomes "Turn assist ending: steer" with one soft chime. Same event (laneTurnLeft/Right), same LOWER priority, so it never
# displaces a hold or safety alert; no visual HUD alert (nothing changes on CAN); the model input is not touched.
TURN_ASSIST_WARNING = TurnAssistWarning(none_direction=0, left_direction=1)  # custom.ModelDataV2SP.TurnDirection: none 0, turnLeft 1
LANE_TURN_LEFT_ALERT = Alert("Turning Left", "", AlertStatus.normal, AlertSize.small, Priority.LOWER, VisualAlert.none,
                             AudibleAlert.none, 1.)
LANE_TURN_RIGHT_ALERT = Alert("Turning Right", "", AlertStatus.normal, AlertSize.small, Priority.LOWER, VisualAlert.none,
                              AudibleAlert.none, 1.)
TURN_ASSIST_ENDING_ALERT = Alert("Turn assist ending: steer", "", AlertStatus.userPrompt, AlertSize.small, Priority.LOWER,
                                 VisualAlert.none, AudibleAlertSP.promptSingleLow, 2.)


def lane_turn_left_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  return TURN_ASSIST_ENDING_ALERT if TURN_ASSIST_WARNING.active else LANE_TURN_LEFT_ALERT


def lane_turn_right_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  return TURN_ASSIST_ENDING_ALERT if TURN_ASSIST_WARNING.active else LANE_TURN_RIGHT_ALERT


def speed_limit_adjust_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  speedLimit = sm['longitudinalPlanSP'].speedLimit.resolver.speedLimit
  speed = round(speedLimit * (CV.MS_TO_KPH if metric else CV.MS_TO_MPH))
  message = f'Adjusting to {speed} {"km/h" if metric else "mph"} speed limit'
  return Alert(
    message,
    "",
    AlertStatus.normal, AlertSize.small,
    Priority.LOW, VisualAlert.none, AudibleAlert.none, 4.)


def speed_limit_pre_active_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  speed_conv = CV.MS_TO_KPH if metric else CV.MS_TO_MPH
  v_cruise_cluster = CS.vCruiseCluster
  set_speed = sm['controlsState'].deprecated.vCruise if v_cruise_cluster == 0.0 else v_cruise_cluster
  set_speed_conv = round(set_speed * speed_conv)

  speed_limit_final_last = sm['longitudinalPlanSP'].speedLimit.resolver.speedLimitFinalLast
  speed_limit_final_last_conv = round(speed_limit_final_last * speed_conv)
  alert_1_str = ""
  alert_size = AlertSize.small

  if CP.openpilotLongitudinalControl and CP.pcmCruise:
    # PCM long
    cst_low, cst_high = PCM_LONG_REQUIRED_MAX_SET_SPEED[metric]
    pcm_long_required_max = cst_low if speed_limit_final_last_conv < CONFIRM_SPEED_THRESHOLD[metric] else cst_high
    pcm_long_required_max_set_speed_conv = round(pcm_long_required_max * speed_conv)
    speed_unit = "km/h" if metric else "mph"

    alert_1_str = f"Speed Limit Assist: set to {pcm_long_required_max_set_speed_conv} {speed_unit} to engage"
  else:
    if IS_MICI:
      if set_speed_conv < speed_limit_final_last_conv:
        alert_1_str = "Press + to confirm speed limit"
      elif set_speed_conv > speed_limit_final_last_conv:
        alert_1_str = "Press - to confirm speed limit"
    else:
      alert_size = AlertSize.none

  return Alert(
    alert_1_str,
    "",
    AlertStatus.normal, alert_size,
    Priority.LOW, VisualAlert.none, AudibleAlertSP.promptSingleLow, .1)


class EventsSP(EventsBase):
  def __init__(self):
    super().__init__()
    self.event_counters = dict.fromkeys(EVENTS_SP.keys(), 0)

  def get_events_mapping(self) -> dict[int, dict[str, Alert | AlertCallbackType]]:
    return EVENTS_SP

  def get_event_name(self, event: int):
    return EVENT_NAME_SP[event]

  def get_event_msg_type(self):
    return custom.OnroadEventSP.Event


FCA11_CAMERA_PAUSE_ALERT = Alert("camera braking", "openpilot braking paused",
                                 AlertStatus.userPrompt, AlertSize.small, Priority.LOW, VisualAlert.none,
                                 AudibleAlert.warningSoft, .2)
FCA11_FOOT_PAUSE_ALERT = Alert("foot on throttle", "openpilot braking paused",
                               AlertStatus.userPrompt, AlertSize.small, Priority.LOW, VisualAlert.none,
                               AudibleAlert.warningSoft, .2)


def fca11_braking_paused_alert(CP, CS, sm, metric: bool, soft_disable_time: int, personality) -> Alert:
  """fca11CameraBraking: the camera's pause, or (0074 v2, D5) the driver's light throttle's - worded by which
  CarStateSP bit raised it (the camera wins when both are set). Anything unreadable words it as the camera's."""
  try:
    cs_sp = sm['carStateSP']
    if bool(cs_sp.fca11DriverThrottle) and not bool(cs_sp.fca11CameraBraking):
      return FCA11_FOOT_PAUSE_ALERT
  except Exception:  # no SubMaster / no carStateSP (tests, replays): the camera's text, as before
    pass
  return FCA11_CAMERA_PAUSE_ALERT


EVENTS_SP: dict[int, dict[str, Alert | AlertCallbackType]] = {
  # sunnypilot
  EventNameSP.lkasEnable: {
    ET.ENABLE: EngagementAlert(AudibleAlert.engage),
  },

  EventNameSP.lkasDisable: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.disengage),
  },

  EventNameSP.manualSteeringRequired: {
    ET.USER_DISABLE: Alert(
      "Automatic Lane Centering is OFF",
      "Manual Steering Required",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.disengage, 1.),
  },

  EventNameSP.manualLongitudinalRequired: {
    ET.WARNING: Alert(
      "Smart/Adaptive Cruise Control: OFF",
      "Manual Speed Control Required",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 1.),
  },

  EventNameSP.silentLkasEnable: {
    ET.ENABLE: EngagementAlert(AudibleAlert.none),
  },

  EventNameSP.silentLkasDisable: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.none),
  },

  EventNameSP.silentBrakeHold: {
    ET.WARNING: EngagementAlert(AudibleAlert.none),
    ET.NO_ENTRY: NoEntryAlert("Brake Hold Active"),
  },

  EventNameSP.silentWrongGear: {
    ET.WARNING: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, 0.),
    ET.NO_ENTRY: Alert(
      "Gear not D",
      "openpilot Unavailable",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 0.),
  },

  EventNameSP.silentReverseGear: {
    ET.PERMANENT: Alert(
      "Reverse\nGear",
      "",
      AlertStatus.normal, AlertSize.full,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, .2, creation_delay=0.5),
    ET.NO_ENTRY: NoEntryAlert("Reverse Gear"),
  },

  EventNameSP.silentDoorOpen: {
    ET.WARNING: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, 0.),
    ET.NO_ENTRY: NoEntryAlert("Door Open"),
  },

  EventNameSP.silentSeatbeltNotLatched: {
    ET.WARNING: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, 0.),
    ET.NO_ENTRY: NoEntryAlert("Seatbelt Unlatched"),
  },

  EventNameSP.silentParkBrake: {
    ET.WARNING: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, 0.),
    ET.NO_ENTRY: NoEntryAlert("Parking Brake Engaged"),
  },

  EventNameSP.controlsMismatchLateral: {
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("Controls Mismatch: Lateral"),
    ET.NO_ENTRY: NoEntryAlert("Controls Mismatch: Lateral"),
  },

  EventNameSP.wrongCarModeAlertOnly: {
    ET.WARNING: wrong_car_mode_alert,
  },

  EventNameSP.pedalPressedAlertOnly: {
    ET.WARNING: NoEntryAlert("Pedal Pressed")
  },

  # fork (lane G1, 2026-12-04): LOWER, not LOW. AlertManager ranks (priority, start_frame), so at equal LOW the turn alert
  # (raised when the blinker comes on) displaced the older "stop complete - hold brake pedal" banner at a held stop
  # (000001c9 9:36.97). Informational, silent; it now yields to every LOW+ alert and still shows on its own.
  EventNameSP.laneTurnLeft: {
    ET.WARNING: lane_turn_left_alert,  # lane TA: "Turning Left" (as B5), or "Turn assist ending: steer" (LOWER too)
  },

  # fork (lane G1, 2026-12-04): LOWER, not LOW. AlertManager ranks (priority, start_frame), so at equal LOW the turn alert
  # (raised when the blinker comes on) displaced the older "stop complete - hold brake pedal" banner at a held stop
  # (000001c9 9:36.97). Informational, silent; it now yields to every LOW+ alert and still shows on its own.
  EventNameSP.laneTurnRight: {
    ET.WARNING: lane_turn_right_alert,  # lane TA: "Turning Right" (as B5), or "Turn assist ending: steer" (LOWER too)
  },

  EventNameSP.speedLimitActive: {
    ET.WARNING: Alert(
      "Auto adjusting to speed limit",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlertSP.promptSingleHigh, 5.),
  },

  EventNameSP.speedLimitChanged: {
    ET.WARNING: Alert(
      "Set speed changed",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlertSP.promptSingleHigh, 5.),
  },

  EventNameSP.speedLimitPreActive: {
    ET.WARNING: speed_limit_pre_active_alert,
  },

  EventNameSP.speedLimitPending: {
    ET.WARNING: Alert(
      "Auto adjusting to last speed limit",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlertSP.promptSingleHigh, 5.),
  },

  EventNameSP.e2eChime: {
    ET.PERMANENT: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.MID, VisualAlert.none, AudibleAlert.prompt, 3.),
  },

  EventNameSP.laneChangeRoadEdge: {
    ET.WARNING: Alert(
      "Lane Change Unavailable: Road Edge",
      "",
      AlertStatus.userPrompt, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 0.1),
  },

  # fork: Hyundai comma pedal. The factory cruise MAIN is armed, so pedal-long is locked out (wrongCruiseMode). MADS strips
  # wrongCruiseMode before the alerts are built (so lateral survives), which made this lockout completely silent.
  EventNameSP.pedalFactoryCruiseLockout: {
    ET.PERMANENT: NormalPermanentAlert("Factory Cruise Armed: openpilot Long Off", "Press the CC button to turn it off"),
  },

  # fork (0040): the low-speed hand-over alert "FCA11: Take Over Below 12 km/h" is DELETED - the speed floors it
  # warned about (panda 9 km/h, planner 12 km/h) are gone and FCA11 now commands through zero and holds. It is
  # replaced by the three owner-approved alerts below. EventNameSP.fca11BrakeLowSpeedDEPRECATED @28 holds the retired
  # ordinal so old logs still decode; no alert is defined for it and nothing raises it.
  #
  # steady YELLOW "stop complete - hold brake pedal": FCA11 has brought the car to a stop and is STILL holding. This
  # is an explicit HAND-OFF, not a cap: the brake command keeps flowing. It tells the driver to put a foot on the
  # brake so releasing openpilot/ignition leaves the car held.
  # fork (lane G1, 2026-12-04): with a turn blinker on the planner does not release the hold (fork/standstill_launch.py
  # "Blinker hold"), so the same banner says how to go. Without a blinker the event is NOT raised (owner 2026-12-28: the
  # steady hand-off banner is pulled); the B4 alert object remains only as the banner-off fallback in the alert function.
  EventNameSP.fca11StopComplete: {
    ET.WARNING: fca11_stop_complete_alert,
  },

  # RED persistent "BRAKE NOW": the ESC is not delivering what we asked (non-response) or the hold was lost. Urgent,
  # driver-facing, cleared ONLY by the driver pressing the brake (the opendbc flag clears on that edge). Deliberately
  # NOT a hold-duration alert.
  EventNameSP.fca11BrakeNow: {
    ET.PERMANENT: Alert("BRAKE NOW", "FCA11 braking is not responding - press the brake",
                        AlertStatus.critical, AlertSize.full, Priority.HIGHEST, VisualAlert.none,
                        WARNING_IMMEDIATE_B6_SOUND, 3.),
  },

  # fork (0043): the standstill HOLD COUNTDOWN v2 (owner, 2026-11-06: "silent banner after 1 min / an audio alert after
  # 1:30 / release the brakes after 2 mins"). The car is held stopped by ESC pressure + a live clutch torque; the hold is
  # NOT a parking brake, so it is BOUNDED now: 2:00 FROM THE MOMENT THE CAR IS FULLY STOPPED BY OPENPILOT (the clock
  # starts at a dead stop - all four wheels at rest - not when the braking began and not while the car still creeps).
  # At 2:00 LONGITUDINAL control disengages - not "openpilot": lateral (MADS) stays engaged by design, see tier 4 below -
  # and the deployed driver-disengage release takes the brakes off. MEASURED under the
  # car's configuration (continuous law ON) through the COMPILED libsafety TX hook
  # (lane-X3/proof_release_compiled.py): the law sends NOTHING on 0x38D after the disengage (6 046/6 046 hold frames
  # accepted, 0 refused) and the panda stops blocking the camera's 0x38D at +90 ms, inside its 100 ms TX_STALE, so the
  # ESC is on the camera's idle level 0. There is no host release ramp on this car (`dynamic_brakes` is False on the
  # shaped instance). Raised from CarStateSP.holdNag (opendbc half: Fca11LongBrake.hold_nag, a pure observer of the
  # SENT level - the law's wire is untouched, proved byte-identical on both configurations).
  #   1 soft     60 s  LOW, silent, MID - a notice that the bound exists. `mid`, not `small` (review D4 of 0041): the
  #                    renderer never draws a `small` alert's text_2, and the second line is the part that says when the
  #                    brakes go. The time is stated ONCE, here, in the same words as the release.
  #   2 loud     90 s  HIGH, AudibleAlert.warningSoft, asserted EVERY frame: soundd loops warningSoft for as long as the
  #                    alert is up (sound_list[warningSoft] has num_loops None), so there is no repeat/pulse logic here
  #                    and no 30 s re-chime any more. HIGH is below BRAKE NOW's HIGHEST, so a real brake fault wins.
  #   3 final   110 s  HIGHEST + warningImmediate: "ten seconds to release" - the same authority as an urgent alert,
  #                    because this one is a hand-off, not a notice.
  #   4 expired 120 s  PERMANENT + NO_ENTRY. The hold HAS ended: at 2:00 longitudinal control disengages and the brakes
  #                    release; lateral (MADS) stays engaged by design (mads.py l.205 strips `pcmDisable` inside
  #                    update_events, so the MADS state machine never sees it). The banner says exactly that - BRAKES
  #                    RELEASED, PRESS BRAKE PEDAL - and never implies steering is off. NO_ENTRY is what refuses a
  #                    longitudinal re-engage until the driver brakes (MADS reads events_sp too -
  #                    sunnypilot/mads/state.py check_contains - so it also refuses lateral RE-entry), and it is cleared
  #                    only by the clear that ends the opendbc latch: the driver's brake press, or (CD6) the car being
  #                    DRIVEN AWAY ON THE GAS above 3.0 m/s - a driver who pulls away on the GAS must not keep a permanent
  #                    red banner and the engage strip for the rest of the drive, and speed alone is not evidence that a
  #                    driver is there (an unattended car can roll to 3 m/s, and wheel speeds carry no direction).
  # The old 0041 wording ("FCA11 has held this stop for over 2 minutes", "can only hold for so long") was about a hold
  # that never ended and is gone with it: not one string here may imply the hold is still being held at 2:00.
  EventNameSP.fca11HoldNagSoft: {
    ET.WARNING: Alert("Stopped - press the brake",
                      "Brakes release 2:00 after openpilot stops the car",
                      AlertStatus.normal, AlertSize.mid, Priority.LOW, VisualAlert.none, AudibleAlert.none, 2.),
  },

  EventNameSP.fca11HoldNagLoud: {
    ET.WARNING: Alert("Press the brake now",
                      "Brakes release 2:00 after the car stopped",
                      AlertStatus.critical, AlertSize.mid, Priority.HIGH, VisualAlert.none,
                      AudibleAlert.warningSoft, 2.),
  },

  EventNameSP.fca11HoldNagFinal: {
    ET.WARNING: Alert("Brakes release in 10 seconds",
                      "Press the brake now to stay stopped",
                      AlertStatus.critical, AlertSize.full, Priority.HIGHEST, VisualAlert.none,
                      WARNING_IMMEDIATE_B6_SOUND, 2.),
  },

  EventNameSP.fca11HoldExpired: {
    ET.PERMANENT: Alert("BRAKES RELEASED", "PRESS BRAKE PEDAL",
                        AlertStatus.critical, AlertSize.full, Priority.HIGHEST, VisualAlert.none,
                        WARNING_IMMEDIATE_B6_SOUND, 3.),
    ET.NO_ENTRY: NoEntryAlert("Press the brake pedal first"),
  },

  EventNameSP.bigModelReady: {
    ET.PERMANENT: Alert(
      "Big Model Ready",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 2.),
  },

  # fork (adurham): drive mode N / N-Custom with DriveModePersonality ON. On a MADS car the log-level
  # driveModePersonalityBlock is stripped so lateral survives, which would make the lockout silent — this is the
  # driver-facing permanent alert, the same pattern as pedalFactoryCruiseLockout.
  EventNameSP.driveModePersonalityLockout: {
    ET.PERMANENT: NormalPermanentAlert("N Mode: openpilot Long Off", "Drive mode N blocks openpilot longitudinal"),
  },

  # fork (adurham), patches 0030 / 0042 / 0053: FCA11-long braking is UNAVAILABLE for the REST OF THIS IGNITION. Two
  # fail-closed causes converge on this one alert (both published by CarStateExt as CarStateSP.fca11Unavailable).
  # 0053: the camera hand-back is NO LONGER one of them (owner, 2026-10-21: "a camera WARNING must not stop openpilot
  # braking ... do not latch until the next ignition") - it has its own transient alert, fca11CameraBraking, below.
  #   - a PEDAL FAULT latched the panda's cut (0042: mirrored in the car layer as _pedal_cut), or
  #   - the panda is REFUSING a sustained wall of our actuating 0x38D (0042: echo-confirmed, >= 3 consecutive
  #     refusals while braking -> _refused_cut).
  # The main text is deliberately NOT camera-specific because the alert now covers all three (it read
  # "Camera Has Brake" while a pedal fault or an echo-confirmed refusal wall was equally covered). The panda refuses
  # every openpilot 0x38D until the next ignition, so openpilot plans stops it cannot execute; without this the loss
  # is completely silent. Permanent + driver-facing, the same pattern as pedalFactoryCruiseLockout. Raised by
  # car_specific.py from CarStateSP.fca11Unavailable (the opendbc half) only when CP_SP.fca11Brake is on (armed).
  # 0042 v2: the pedal-fault mirror is ALERT-ONLY (it never gates a send) and self-heals on an accepted ACTUATING
  # echo (proof the panda is not latched), so a pre-arm blip shows this alert only until the first echoed actuating
  # frame proves the panda is clear.
  # L5 (2026-12-12): no longer alert-only. While it is up openpilot LONGITUDINAL is dropped and cannot be engaged
  # (car_specific.py, the hold-expiry idiom; lateral/MADS is untouched) and the pedal command is held at 0
  # (gas_interceptor.py). The self-heal is unchanged but can no longer fire in practice: it needs an accepted ACTUATING
  # frame, and with long held off none is sent. So, like the panda's own cut that only hyundai_init clears, it lasts
  # until the next offroad -> onroad cycle, and the second line names that remedy: stop in P and turn the car off and on
  # (L5 X6: an ignition cycle is enough; a reboot or an Always Offroad cycle does the same). A card restarted inside the session gets the latch
  # back (fork/fca11_latch_hook.py). The engaged -> dropped edge, a refused engage and leaving Park get their own
  # alerts below.
  EventNameSP.fca11Unavailable: {
    ET.PERMANENT: NormalPermanentAlert("FCA11 Braking Unavailable", FCA11_REMEDY_TEXT),
  },

  # L5: the latch dropped an ENGAGED longitudinal. pcmDisable alone is silent here (MADS strips it before the alerts are
  # built) and with lateral still steering a silent drop reads as "still engaged", so this is the loud long-only takeover.
  # 2026-12-29 (review H1): or the lever left D; the text says which (fca11_lever_alone).
  EventNameSP.fca11LongDropped: {
    ET.PERMANENT: fca11_long_dropped_alert,
  },

  # L5: an engage request (RES) refused while braking is unavailable - the reason and the remedy, not a swallowed press.
  # 2026-12-29 (review H1): or with the lever in S / M; again the text says which.
  EventNameSP.fca11EngageRefused: {
    ET.PERMANENT: fca11_engage_refused_alert,
  },

  # L5: the banner re-announced (with a chime) when the car leaves Park - a latch set while parked must not be news to a
  # driver who is about to drive off expecting openpilot to brake. L5 X6: it carries the remedy, because leaving Park is
  # the one moment the driver can still act on it at no cost.
  EventNameSP.fca11UnavailableReminder: {
    ET.PERMANENT: Alert("FCA11 Braking Still Unavailable", FCA11_REMEDY_TEXT,
                        AlertStatus.userPrompt, AlertSize.mid, Priority.MID, VisualAlert.none, AudibleAlert.prompt, 4.),
  },

  # fork (adurham), patch 0053: TRANSIENT - the stock camera is sending actual BRAKE commands (braking-class FCA11), so
  # openpilot hands FCA11 back and stops injecting; it resumes on its own ~1.5 s after the camera's last braking frame.
  # Raised only while CarStateSP.fca11CameraBraking holds; no latch, no restart needed.
  EventNameSP.fca11CameraBraking: {
    # AUDIBLE on purpose (review 2026-10-21): the hand-back pauses openpilot braking while the car may
    # still be cruising toward a lead, so the driver has to hear it, not just catch a small text line.
    # warningSoft (not warningImmediate) keeps it below a take-control alarm and it does not mask one.
    # 0074 v2 (D5): the same pause, caused by the driver's light throttle (CarStateSP.fca11DriverThrottle without
    # fca11CameraBraking), is worded for the foot - same status, size, priority and sound, no new event ordinal.
    ET.WARNING: fca11_braking_paused_alert,
  },

  # fork (adurham), patch 0053: the panda refused FCA11 frames that only its camera hand-back can refuse while the car
  # layer believed the camera was NOT braking - the two safety layers disagree. The car layer adopts the panda's view
  # (pauses FCA11 braking); a third disagreement in one ignition withholds FCA11 until restart.
  EventNameSP.fca11Divergence: {
    ET.PERMANENT: NormalPermanentAlert("FCA11 Safety Mismatch", "openpilot braking paused - camera state disagrees"),
  },

  # fork (17c FEEDBACK): the TRANSIENT driver-mark confirmation. The owner marks a felt event with ONE bookmark press
  # (good) or TWO rapid presses (bad); the car layer types the burst, writes the k="m" record and arms
  # CarStateSP.driverMark for 2 s. This alert is the whole point: it proves the mark LANDED. The star-button experiment
  # died because the owner pressed it and nothing happened anywhere. Separate ordinals from every FCA11 braking alert,
  # and it cannot fire on a drive with no mark.
  EventNameSP.driverMarkGood: {
    ET.PERMANENT: NormalPermanentAlert("Marked GOOD", duration=2.0),
  },
  EventNameSP.driverMarkBad: {
    ET.PERMANENT: NormalPermanentAlert("Marked BAD", duration=2.0),
  },

  # fork (lane L1, 2026-12-12): CurveSpeedPreview (fork/curve_speed.py, file switch /data/curve_speed_preview). Raised by
  # the planner while, even braking at the stage's decel cap from now on, the model's curve ahead projects a lateral
  # accel above 2.8 m/s^2 -- a curve seen too late; the driver hears it BEFORE the curve, not in it. Engaged-only
  # (WARNING), one prompt chime, never a disengage. Priority.LOWEST (review D1): it must never hide a safety alert
  # (Take Control / steerSaturated, camera braking, FCA11 Braking Unavailable / Safety Mismatch, DM level 1).
  # AlertManager breaks a priority tie by the NEWER start, so LOWER would still hide the two LOWER FCA11 permanent
  # alerts whenever they were raised first; LOWEST loses to every alert in either order. The subtitle does not claim
  # braking (review D10: FCA11 braking may be unavailable or paused).
  EventNameSP.curveSpeedTooFast: {
    ET.WARNING: Alert("Too Fast for the Curve Ahead", "Slow down if needed",
                      AlertStatus.userPrompt, AlertSize.mid, Priority.LOWEST, VisualAlert.none, AudibleAlert.prompt, 1.),
  },
}

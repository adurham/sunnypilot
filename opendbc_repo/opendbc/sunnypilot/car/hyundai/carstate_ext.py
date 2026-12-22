"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import copy
from enum import StrEnum
import time

from opendbc.car import Bus, structs
from opendbc.can.parser import CANParser
from opendbc.car.hyundai.values import HyundaiFlags, CAR
from opendbc.sunnypilot.car.hyundai.gas_interceptor import GAS_INTERCEPTOR_BUS_KEY, HYUNDAI_GAS_INTERCEPTOR_THRESHOLD, \
                                                         PedalFaultMonitor, get_interceptor_gas, get_interceptor_ids
from opendbc.sunnypilot.car.hyundai.drive_mode import DRIVE_MODE_MSG, DRIVE_MODE_SIGNAL, DriveModeDebouncer
from opendbc.sunnypilot.car.hyundai.cruise_delivery import ENGINE_RPM_HOLD_TICKS, ENGINE_RPM_RANGE
from opendbc.sunnypilot.car.hyundai.fuel_level import FUEL_MSG, FUEL_SIGNAL, FuelLevelTracker
from opendbc.sunnypilot.car.hyundai.fca11_long import FCA11_ADDR
from opendbc.sunnypilot.car.hyundai.pause_resume import PauseResumeTracker
from opendbc.sunnypilot.car.hyundai.wheel_consent import WheelConsentDetector, WheelGesture
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, HYUNDAI_FCA11_PEDAL_STATE_OK
from opendbc.sunnypilot.car.hyundai.driver_throttle import Ems16AclAct   # 0074: the ECU's own accelerator flag (F3)

ButtonType = structs.CarState.ButtonEvent.Type

# panda gives up its timed factory-cruise CANCEL 2 s after the trigger (HYUNDAI_FC_CANCEL_WINDOW_US, hyundai_common.h);
# openpilot alerts 0.5 s later (CarState runs at 100 Hz), so a cancel that lands on the last attempt never alerts
FACTORY_CANCEL_GIVE_UP_FRAMES = 250


class CarStateExt:
  cruise_btns_msg_canfd: str

  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.aBasis = 0.0
    self.msg_161 = {}
    self.msg_162 = {}
    self.mdps = {}
    self.cruise_buttons_msg = {}
    # GAS_SENSOR STATE, 0 = NO_FAULT. Read by GasInterceptorCarController.create_gas_command (this CarState instance is
    # the CS it receives) to send the fault-clearing zero frame; escalation comes back through pedal_fault_monitor.
    self.interceptor_state = 0
    # 0042 v3: True if ANY 0x701 frame in this CarState window carried a fault STATE (not in
    # HYUNDAI_FCA11_PEDAL_STATE_OK). The panda latches its fail-closed pedal fault on EVERY frame
    # (safety/modes/hyundai.h:962-963), but the CANParser `vl` view keeps only the LAST value per update, so a
    # single fault frame sandwiched between accepted states (route 156's boot handshake, STATE [5, 3, 5]) is
    # invisible to interceptor_state. This carries the all-frames verdict so the Fca11LongBrake pedal latch mirrors
    # the panda's per-frame faulting. Published on THIS object, exactly like interceptor_state / fca11_unavailable.
    self.interceptor_fault_seen = False
    # 0045 (PROPOSAL): the TRAILING run of fault frames in the window (0 = the newest 0x701 frame is an accepted state).
    # The pedal-fault guards read this instead of the any-frame flag: a fault frame the post-init grace suppressed then
    # cannot latch later on a stale 1 s window, while a persisting fault keeps the run alive at the window's end.
    self.interceptor_fault_run = 0
    self.interceptor_fault_state = 0    # L5 C (log-only): the STATE of the window's first fault frame (0 = none)
    self.interceptor_fault_frames = 0   # L5 C (log-only): the number of fault frames in the window
    self.pedal_fault_monitor = PedalFaultMonitor()
    # fork: FCA11 long braking (HyundaiFca11Brake) inputs the controller reads off CS: the freshest raw bus-2 camera
    # 0x38D frame (t_nanos, dat) for the byte-exact mirror, and the "now" the freshness check compares it against
    # (written by the controller each frame, same pattern as pedal_long_engaged). fca11_lead_closing = a lead is
    # closing (the low-speed hand-over alert gate), also written by the controller from CarControlSP.
    self.fca11_cam_frame: tuple[int, bytes] | None = None
    self.fca11_cam_frames: list[tuple[int, bytes]] = []   # 0053: every camera 0x38D of this tick (hand-back counter)
    self.fca11_now_nanos: int = 0
    self.fca11_lead_closing = False
    # 18x (b): the driveline's creep torque (TCU_DCT13 0x162 Clutch_Driving_Tq, Nm). None = no frame this tick (or no
    # such message on this platform). Read by the level trace (fca11_long._log_dyn_send) and never by the law itself.
    self.fca11_clutch_tq_nm: float | None = None
    # 0063 (cruise delivery lane ON only): the engine speed for the cruise map's gear term, TCU_DCT13 0x162
    # Cluster_Engine_RPM (already subscribed at a NaN rate, so it can never time a parser out). The newest frame of the
    # tick; a tick without one keeps the last value for ENGINE_RPM_HOLD_TICKS, then None (= no gear term). Never read
    # with the lane OFF.
    self.engine_rpm: float | None = None
    self._engine_rpm_age = 0
    # 0029 CAL command mode: the lead's distance (the cal sequencer skips a rep when a lead is within
    # plan.conditions.min_lead_m), and the cal-hold flag the controller publishes so the gas
    # neutralization below reads it. Both are inert (False / None) unless cal mode is running.
    self.fca11_lead_drel_m: float | None = None
    # 0045 lead fields (written by the controller from CarControlSP.leadOne; None = no lead).
    self.fca11_lead_vrel_mps: float | None = None
    self.fca11_lead_one = None
    self.fca11_cal_active = False
    # 0030 (D1-b): the FCA11-long hand-back flag (camera owns / pedal fault), written by the controller each frame
    # (same pattern as fca11_cal_active) and mirrored onto CarStateSP.fca11Unavailable for the superproject alert.
    self.fca11_unavailable = False
    self.fca11_camera_braking = False   # 0053: transient camera hand-back (written by the controller each frame)
    self.fca11_driver_throttle = False  # 0074 v2 (D5): braking withheld under a light foot (written by the controller)
    self.fca11_divergence = False       # 0053: Python <-> panda disagreement on the camera hand-back
    # 17c FEEDBACK: the transient driver-mark confirmation (0 none / 1 "marked GOOD" / 2 "marked BAD"), written by the
    # controller each frame from Fca11LongBrake.mark_alert_code and mirrored onto CarStateSP.driverMark for the alert.
    self.fca11_mark = 0
    # 0040: the slowest WHEEL speed (km/h) of the current frame, written by the base CarState (carstate.py) when the
    # feature is armed. The FCA11 episode logger (fca11_log.py) stores it so the post-drive log answers "what did the
    # ESC do below 12 km/h / at standstill". None = not published this frame.
    self.fca11_wheel_min_kph: float | None = None
    # 0036: the stop-hold lane's inputs (carstate.py, armed only). None / False = not published -> the lane stays off.
    self.fca11_wheel_max_kph: float | None = None
    self.fca11_esc_ack = False
    self.fca11_esc_standstill = False
    # 0074 (F3): the ECU's own accelerator flag (EMS16 CF_Ems_AclAct) as this tick's TRUSTED verdict (checksum, alive
    # counter, defined value - driver_throttle.Ems16AclAct). Read only by the FCA11 law's driver-throttle gate; False =
    # not pressed, no frame, or untrusted. Armed only with FCA11 braking on.
    self.fca11_acl_act = False
    self._fca11_acl_reader: Ems16AclAct | None = None
    self._fca11_acl_reader_failed = False   # 0074 v2 (review D6.2): a reader that cannot be built is never retried
    # 0074 v2 (review D4): the DRIVER's own pedal reading (interceptor ADC, the value gasPressed compares to 420), so the
    # gate can require the ECU's flag to be backed by it; None without the interceptor.
    self.fca11_driver_adc: float | None = None
    # pause/resume button (gas interceptor only). pedal_long_engaged = CarControl.enabled, written by the CarController
    # every frame (this CarState instance is the CS it receives), so it is the engagement state BEFORE a new press.
    self.pause_resume = PauseResumeTracker()
    self.pedal_long_engaged = False
    # factory cruise came on while openpilot long was engaged: panda's timed CANCEL (safety/modes/hyundai_common.h) is
    # trying to turn it off. Still on after FACTORY_CANCEL_GIVE_UP_FRAMES -> accFaulted (audible immediate disable)
    self.factory_cancel_frames = 0          # CarState frames since CRUISE_LAMP_S rose under engaged long; 0 = none
    self.factory_cancel_failed = False
    self.factory_active_prev = False
    # fork (adurham): CLU13 CF_Clu_DriveMode debounce (one frame) + last published raw value. The superproject reads
    # the published raw off CarStateSP.driveMode and maps it to a personality / a longitudinal block.
    self.drive_mode_debouncer = DriveModeDebouncer()
    self.drive_mode = 0
    # 0047: CLU13 CF_Clu_FuelLevel (KDMLink-validated 16-bit fuel sender, see fuel_level.py). The tracker
    # holds the last good value across CAN gaps and rejects the bus's transient outliers (a start burst
    # and a one-frame end-of-drive zero payload); published 0.0 = no level accepted yet.
    self.fuel_level_tracker = FuelLevelTracker()
    # 0034: the STEERING-WHEEL consent gesture. The double-press detector lives HERE, in the CarState
    # phase, because that is the ONE place that both sees the raw CLU11 button stream AND can act on a
    # frame BEFORE the CarController consumes CS.buttonEvents -- which is what lets a gesture swallow its
    # own taps so they never reach cruise.py's set-speed path. The detector writes NOTHING; it only
    # produces a "fire"/"dismiss"/None verdict, consumed by the FCA11 controller via the two methods below.
    self.wheel_consent_detector = WheelConsentDetector()
    self._pending_wheel_gesture: str | None = None   # a fresh verdict for the controller to consume this frame
    self._wheel_fca11_brake = None                    # the Fca11LongBrake instance registered by the controller

  def update_drive_mode(self, cp) -> int:
    """Read CLU13 CF_Clu_DriveMode off the C-CAN parser (debounced one source frame). Absent -> unknown (0)."""
    frames = cp.vl_all[DRIVE_MODE_MSG].get(DRIVE_MODE_SIGNAL, []) if DRIVE_MODE_MSG in cp.vl_all else []
    self.drive_mode = self.drive_mode_debouncer.update(frames)
    return self.drive_mode

  def update_fuel_level(self, cp) -> float:
    """0047: read CLU13 CF_Clu_FuelLevel off the C-CAN parser (already-subscribed message; the value is a
    physical percentage - the DBC factor is applied by the parser). FuelLevelTracker holds the last good
    value across gaps and rejects transients; 0.0 = no valid level accepted yet."""
    frames = cp.vl_all[FUEL_MSG].get(FUEL_SIGNAL, []) if FUEL_MSG in cp.vl_all else []
    return self.fuel_level_tracker.update(frames)

  def update_engine_rpm(self, cp) -> float | None:
    """0063: the newest TCU_DCT13 Cluster_Engine_RPM of this tick (rpm; the DBC applies the 0.9766 factor). A value
    outside ENGINE_RPM_RANGE (a silent bus leaves raw 0) is not a reading; no reading for ENGINE_RPM_HOLD_TICKS ticks
    -> None, so the cruise map's gear term switches itself off (g = 1) instead of acting on a stale gear."""
    frames = cp.vl_all["TCU_DCT13"].get("Cluster_Engine_RPM", []) if "TCU_DCT13" in cp.vl_all else []
    rpm = float(frames[-1]) if frames else None
    if rpm is not None and ENGINE_RPM_RANGE[0] <= rpm <= ENGINE_RPM_RANGE[1]:
      self.engine_rpm, self._engine_rpm_age = rpm, 0
    else:
      self._engine_rpm_age += 1
      if self._engine_rpm_age > ENGINE_RPM_HOLD_TICKS:
        self.engine_rpm = None
    return self.engine_rpm

  def update_telemetry(self, ret_sp, cp) -> None:
    """0048: KDMLink-derived telemetry off the C-CAN parser (messages folded in by patch 0046;
    subscribed explicitly in carstate.get_can_parsers). Plain last-value reads - the parser holds each
    signal's last value across update windows, so there is nothing to debounce here; the N-mode values
    are small enums (cast to int for the UInt8 capnp fields). Field semantics: structs.py CarStateSP."""
    ret_sp.intakeTemp = cp.vl["EMS_453"]["IntakeTemp"]
    ret_sp.lateralAccel = cp.vl["ESP_49D"]["LateralAccel"]
    ret_sp.longAccel = cp.vl["ESP_49D"]["LongAccel"]
    ret_sp.batteryVoltage = cp.vl["BATT_568"]["BatteryVoltage"]
    ret_sp.nModeEngine = int(cp.vl["N_MODE_4A0"]["NMode_Engine"])
    ret_sp.nModeSuspension = int(cp.vl["N_MODE_4A0"]["NMode_Suspension"])
    ret_sp.nModeEsc = int(cp.vl["N_MODE_4A0"]["NMode_ESC"])
    ret_sp.nModeExhaust = int(cp.vl["N_MODE_4A0"]["NMode_Exhaust"])
    ret_sp.nModeRevMatch = int(cp.vl["N_MODE_4A0"]["NMode_RevMatch"])
    ret_sp.nModeELSD = int(cp.vl["N_MODE_4A0"]["NMode_eLSD"])
    ret_sp.nModeSteering = int(cp.vl["N_MODE_4A0"]["NMode_Steering"])

  def update_speed_limit(self, cp, cp_cam) -> float:
    speed_limit = 0

    if self.CP.flags & HyundaiFlags.CANFD:
      if self.CP_SP.flags & HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE:
        bus = cp if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG else cp_cam
        speed_limit = bus.vl["FR_CMR_02_100ms"]["ISLW_SpdCluMainDis"]
    else:
      nav, cam = 0, 0
      if self.CP_SP.flags & HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE:
        nav = cp.vl["Navi_HU"]["SpeedLim_Nav_Clu"]
      if self.CP_SP.flags & HyundaiFlagsSP.HAS_LKAS12:
        cam = cp_cam.vl["LKAS12"]["CF_Lkas_TsrSpeed_Display_Clu"]

      speed_limit = cam if cam not in (0, 255) else nav

    if speed_limit in (0, 255):
      speed_limit = 0

    return speed_limit

  def update_ext(self, ret: structs.CarState, ret_sp: structs.CarStateSP, can_parsers: dict[StrEnum, CANParser], speed_conv: float) -> None:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    self.aBasis = cp.vl["TCS13"]["aBasis"]

    if self.CP_SP.flags & HyundaiFlagsSP.NON_SCC:
      cruise_msg = "LABEL11" if self.CP.flags & HyundaiFlags.EV else \
                   "E_CRUISE_CONTROL" if self.CP.flags & HyundaiFlags.HYBRID else \
                   "EMS16"
      cruise_available_sig = "CC_React" if self.CP.flags & HyundaiFlags.EV else "CRUISE_LAMP_M"
      cruise_enabled_sig = "CC_ACT" if self.CP.flags & HyundaiFlags.EV else "CRUISE_LAMP_S"
      cruise_speed_msg = "E_EMS11" if self.CP.flags & HyundaiFlags.EV else \
                         "ELECT_GEAR" if self.CP.flags & HyundaiFlags.HYBRID else \
                         "EMS_H12" if self.CP.carFingerprint == CAR.HYUNDAI_VENUE_2021_NON_SCC else \
                         "LVR12"
      cruise_speed_sig = "Cruise_Limit_Target" if self.CP.flags & HyundaiFlags.EV else \
                         "SLC_SET_SPEED" if self.CP.flags & HyundaiFlags.HYBRID else \
                         "SLD_VS" if self.CP.carFingerprint == CAR.HYUNDAI_VENUE_2021_NON_SCC else \
                         "CF_Lvr_CruiseSet"
      ret.cruiseState.available = cp.vl[cruise_msg][cruise_available_sig] != 0
      ret.cruiseState.enabled = cp.vl[cruise_msg][cruise_enabled_sig] != 0
      ret.cruiseState.speed = cp.vl[cruise_speed_msg][cruise_speed_sig] * speed_conv
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False

      if not self.CP_SP.flags & HyundaiFlagsSP.NON_SCC_NO_FCA:
        cp_cruise = cp if self.CP_SP.flags & HyundaiFlagsSP.NON_SCC_RADAR_FCA else cp_cam

        aeb_src = "FCA11"
        aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
        aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src]["FCA_CmdAct"] != 0
        ret.stockFcw = aeb_warning and not aeb_braking
        ret.stockAeb = aeb_warning and aeb_braking

    if self.CP_SP.enableGasInterceptor:
      # The pedal sits between the driver's pedal and the ECU, so EMS16 CF_Ems_AclAct (set in carstate.py) also sees
      # openpilot's own command and would latch gasPressed/override. GAS_SENSOR carries only the driver's input;
      # this assignment runs after carstate.py's and replaces it. Same threshold as panda (hyundai.h).
      cp_gas = can_parsers[GAS_INTERCEPTOR_BUS_KEY]
      sensor_msg = get_interceptor_ids(self.CP_SP).sensor_msg  # GAS_SENSOR (0x201) or GAS_SENSOR_R (0x701)
      ret.gasPressed = get_interceptor_gas(cp_gas, sensor_msg) > HYUNDAI_GAS_INTERCEPTOR_THRESHOLD
      self.fca11_driver_adc = float(get_interceptor_gas(cp_gas, sensor_msg))   # 0074 v2 (D4): the same driver reading
      # 0029 CAL: during a scripted CAL hold the commanded pedal is forced to 0, so the bus pedal the
      # car layer parses IS the driver's own input here. gasPressed is therefore left reporting the
      # driver's pedal HONESTLY (not forced False): mid-hold the driver's foot is off (fca11_ok), and a
      # driver intervention must stay visible for the post-drive analysis. The panda independently cuts
      # on its own live gas_pressed, so nothing is hidden from it.
      self.interceptor_state = int(cp_gas.vl[sensor_msg]["STATE"])
      # 0042 v3: the panda faults on the pedal STATE of EVERY 0x701 frame, but `vl` above holds only the LAST value
      # of the window, so a single fault frame sandwiched between accepted states (route 156's boot [5, 3, 5]) never
      # reaches interceptor_state. Read the all-values view (`vl_all`) so the car-layer latch is panda-equivalent:
      # True if any frame in the window is a fault, False when the window carried no 0x701 frame.
      state_frames = cp_gas.vl_all[sensor_msg].get("STATE", []) if sensor_msg in cp_gas.vl_all else []
      self.interceptor_fault_seen = any(int(s) not in HYUNDAI_FCA11_PEDAL_STATE_OK for s in state_frames)
      # L5 C (log-only): the STATE of the window's first fault frame and how many fault frames it carried - the frame
      # data behind CarStateSP.fca11LatchDetail. Read by nothing that controls.
      faults = [int(s) for s in state_frames if int(s) not in HYUNDAI_FCA11_PEDAL_STATE_OK]
      self.interceptor_fault_state = faults[0] if faults else 0
      self.interceptor_fault_frames = len(faults)
      # 0045 (PROPOSAL): the TRAILING consecutive fault run (newest first), the evidence the pedal-fault guards read.
      # A persisting fault ends the window in a fault state, so the run grows tick after tick; a recovered pedal ends it
      # at 0. Cheap: the window is ~50 frames and the loop stops at the first accepted state.
      fault_run = 0
      for s in reversed(state_frames):
        if int(s) in HYUNDAI_FCA11_PEDAL_STATE_OK:
          break
        fault_run += 1
      self.interceptor_fault_run = fault_run
      # pedal fault the clear frames could not recover (set by the controller on the previous frame): standard cruise
      # fault -> immediate disengage + alert, so the driver knows openpilot no longer has throttle authority
      if self.pedal_fault_monitor.escalated:
        ret.accFaulted = True

      # fork: FCA11 long braking — keep the freshest raw bus-2 camera 0x38D frame for the byte-exact mirror. The bus-2
      # parser has capture_addrs={0x38D} when the toggle is on (get_can_parsers); empty set otherwise = no hot-loop cost.
      if self.CP_SP.fca11Brake:
        cap = can_parsers[Bus.cam].captured.get(FCA11_ADDR)
        if cap is not None:
          self.fca11_cam_frame = (cap[0], bytes(cap[1]))
        # 0053: EVERY camera 0x38D of this tick, in order (the hand-back counts camera frames, like the panda)
        self.fca11_cam_frames = list(can_parsers[Bus.cam].captured_all.get(FCA11_ADDR, ()))
        if self.CP_SP.fca11Brake:   # 0074 (F3): this tick's trusted EMS16 accelerator flag, off the parser's own decode
          try:   # v2 (review D6.2): building the reader can never raise out of a CarState update - not pressed instead
            if self._fca11_acl_reader is None and not self._fca11_acl_reader_failed:
              self._fca11_acl_reader = Ems16AclAct(cp.dbc_name)
            self.fca11_acl_act = bool(self._fca11_acl_reader is not None and self._fca11_acl_reader.update(cp))
          except Exception:
            self._fca11_acl_reader_failed = True
            self.fca11_acl_act = False
        # 18x (b): the driveline's creep torque, TCU_DCT13 0x162 Clutch_Driving_Tq. The DBC applies the 10-bit raw's
        # -512 Nm offset, so this is Nm as measured (+26 Nm = creep torque live, -20 Nm = clutch OPEN). Read from the
        # all-frames view of THIS tick: no frame -> None, and a value outside a plausible driveline range (a silent bus
        # leaves the parser at raw 0 = -512 Nm) -> None, so a missing frame can never be logged as a real torque.
        # Purely additive: no existing CarState/CarStateSP field is read, written or reordered here.
        tq_frames = cp.vl_all["TCU_DCT13"].get("Clutch_Driving_Tq", []) if "TCU_DCT13" in cp.vl_all else []
        tq = float(tq_frames[-1]) if tq_frames else None
        self.fca11_clutch_tq_nm = tq if (tq is not None and -100.0 <= tq <= 100.0) else None
      if getattr(self.CP_SP, "cruiseDeliveryMap", False):
        self.update_engine_rpm(cp)

      # Factory cruise lockout: openpilot sends no CLU11 in this mode (no CANCEL), so it must never have to fight the
      # factory cruise. The factory cruise can only engage while its MAIN is armed (EMS16 CRUISE_LAMP_M; off at every
      # ignition on routes 112-123), so arming MAIN locks pedal-long out: nonAdaptive -> wrongCruiseMode
      # ("Adaptive Cruise Disabled": disengages longitudinal, blocks engagement). MADS strips wrongCruiseMode from its own
      # state machine, so lateral is unaffected. Pedal-long availability no longer follows the MAIN lamp (always True;
      # panda acc_main_on mirrors this). Panda enforces the lockout independently (hyundai_factory_main_on, hyundai.h).
      factory_main = bool(cp.vl["EMS16"]["CRUISE_LAMP_M"])
      ret.cruiseState.available = True
      ret.cruiseState.nonAdaptive = factory_main or ret.cruiseState.enabled

      # Mirror of panda's timed factory-cruise CANCEL (hyundai_fc_cancel_*): it starts when CRUISE_LAMP_S rises while
      # openpilot long is engaged and gives up after HYUNDAI_FC_CANCEL_WINDOW_US (2 s). If the factory cruise is still
      # on FACTORY_CANCEL_GIVE_UP_FRAMES after the rise, openpilot raises accFaulted: an audible immediate-disable
      # ("Cruise Fault"), held until the factory cruise is off. The lockout above has already dropped longitudinal.
      factory_active = bool(ret.cruiseState.enabled)
      if factory_active and not self.factory_active_prev and self.pedal_long_engaged:
        self.factory_cancel_frames = 1
      elif factory_active and self.factory_cancel_frames > 0:
        self.factory_cancel_frames += 1
      elif not factory_active:
        self.factory_cancel_frames = 0
        self.factory_cancel_failed = False
      if self.factory_cancel_frames > FACTORY_CANCEL_GIVE_UP_FRAMES:
        self.factory_cancel_failed = True
      self.factory_active_prev = factory_active
      if self.factory_cancel_failed:
        ret.accFaulted = True

      # pause/resume (CF_Clu_CruiseSwState 4): replaces the plain cancel mapping. See pause_resume.py.
      pause_events = self.pause_resume.update(cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"], self.pedal_long_engaged,
                                              ret.brakePressed, ret.gasPressed, factory_main)
      # rebuild by value: ret is a capnp builder, re-assigning its own list elements would corrupt them
      kept = [structs.CarState.ButtonEvent(pressed=bool(be.pressed), type=be.type.raw) for be in ret.buttonEvents
              if be.type != ButtonType.cancel]
      # up/down (CF_Clu_CruiseSwState 1 / 2 -> accelCruise / decelCruise) stay as set-speed events only: they never
      # engage in this mode (CarState.update_button_enable), so they need no brake/MAIN bookkeeping here
      ret.buttonEvents = kept + pause_events

      # 0034: the STEERING-WHEEL consent gesture. Runs AFTER ret.buttonEvents is finalised (so it sees the
      # up/down events whether they came from the base create_button_events or any fork override) and
      # BEFORE the CarController consumes them. It is inert unless a rep is actually parked; when it is,
      # it CONSUMES its own two taps (they leave buttonEvents here, exactly like the pause/resume press
      # above) so a wheel consent gesture never also nudges the set speed.
      self.update_wheel_consent(ret)

    ret_sp.speedLimit = self.update_speed_limit(cp, cp_cam) * speed_conv
    ret_sp.driveMode = self.update_drive_mode(cp)
    ret_sp.fuelLevel = self.update_fuel_level(cp)
    self.update_telemetry(ret_sp, cp)
    # 0030 (D1-b): surface the FCA11-long hand-back (set by the controller on the previous frame, same 1-frame pattern
    # as fca11_cal_active). Only when the feature is armed, so the field is exactly "FCA11-long is unavailable now".
    ret_sp.fca11Unavailable = bool(self.CP_SP.fca11Brake and getattr(self, "fca11_unavailable", False))
    # 0044: WHY it is unavailable (bitfield 1 pedal / 2 refusal wall / 3 both), same armed gate and same 1-frame
    # pattern. Observability only - read from a qlog; nothing consumes it.
    ret_sp.fca11CutSource = int(getattr(self, "fca11_cut_source", 0)) if bool(self.CP_SP.fca11Brake) else 0
    # L5 C: WHICH branch raised it and the frame data behind it (FCA11_LATCH_REASON_*), same armed gate and same 1-frame
    # pattern; kept between the edges so a qlog sample still sees it. Observability only - nothing consumes it.
    ret_sp.fca11LatchReason = int(getattr(self, "fca11_latch_reason", 0)) if bool(self.CP_SP.fca11Brake) else 0
    ret_sp.fca11LatchDetail = int(getattr(self, "fca11_latch_detail", 0)) if bool(self.CP_SP.fca11Brake) else 0
    # 0053: the transient camera hand-back and the Python <-> panda divergence fault (same 1-frame pattern).
    ret_sp.fca11CameraBraking = bool(self.CP_SP.fca11Brake and getattr(self, "fca11_camera_braking", False))
    ret_sp.fca11DriverThrottle = bool(self.CP_SP.fca11Brake and getattr(self, "fca11_driver_throttle", False))
    ret_sp.fca11Divergence = bool(self.CP_SP.fca11Brake and getattr(self, "fca11_divergence", False))
    # 0040: the three FCA11 braking alerts (see structs.py CarStateSP). Only when the feature is armed, so the fields
    # are exactly "this alert is up right now".
    armed = bool(self.CP_SP.fca11Brake)
    ret_sp.superviseStop = bool(armed and getattr(self, "fca11_supervise_stop", False))
    ret_sp.stopComplete = bool(armed and getattr(self, "fca11_stop_complete", False))
    ret_sp.brakeNow = bool(armed and getattr(self, "fca11_brake_now", False))
    # 0043 (four tiers, replaces 0041-N's two): the standstill hold countdown, 0 none / 1 soft (60 s) / 2 loud (90 s) /
    # 3 final (110 s) / 4 EXPIRED (120 s, a sticky latch). Same 1-frame pattern and same `armed` gate, so the field is
    # exactly "this state is up right now"; car_specific.py raises the three tier alerts and the expiry.
    ret_sp.holdNag = int(getattr(self, "fca11_hold_nag", 0)) if armed else 0
    # 17c FEEDBACK: the transient driver-mark confirmation (0 none / 1 "marked GOOD" / 2 "marked BAD"), written by the
    # controller each frame from Fca11LongBrake.mark_alert_code (same 1-frame pattern). Not gated on `armed`: the code
    # can only be non-zero when a mark was just typed, and a mark cannot be typed without the law.
    ret_sp.driverMark = int(getattr(self, "fca11_mark", 0))

  # ------------------------------------------------------------------ 0034 wheel consent gesture
  def register_wheel_brake(self, brake) -> None:
    """0034: the FCA11 controller hands its Fca11LongBrake here (called every controller frame, right
    before it consumes the gesture) so the CarState phase can ask it for the pending rep id. Idempotent."""
    self._wheel_fca11_brake = brake

  def update_wheel_consent(self, ret) -> None:
    """0034: run the double-press detector on this frame's cruise-button events and decide whether the
    taps leave for the set-speed path or are consumed as a wheel consent gesture. Sets
    ``_pending_wheel_gesture`` ("fire" / "dismiss") for the controller to consume this frame.

    INERT unless the FCA11 cal sequencer has a rep parked: with no rep the detector is never called, so
    ``ret.buttonEvents`` is left EXACTLY as built above and set-speed behaves byte-for-byte as today."""
    self._pending_wheel_gesture = None
    brake = self._wheel_fca11_brake
    seq = getattr(brake, "cal_seq", None) if brake is not None else None
    if seq is None:
      return
    pending = seq.pending_rep_id
    if pending is None and not self.wheel_consent_detector.active:
      # no rep parked and no tap window open -> the detector is never stepped, so ordinary set-speed
      # presses (single, double, either arrow) are byte-for-byte today's behaviour.
      return
    gesture, consumed = self.wheel_consent_detector.update(ret.buttonEvents, pending, time.monotonic())
    if gesture != WheelGesture.NONE:
      self._pending_wheel_gesture = "fire" if gesture == WheelGesture.FIRE else "dismiss"
    if consumed:
      # CONSUME the edges the gesture acted on, so its taps do not ALSO nudge the set speed: the gesture
      # and the set-speed action are mutually exclusive BY CONSTRUCTION. Only the triggering tap of a
      # gesture is dropped, and only while a rep is pending -- exactly the frames on which it matters.
      kept = [be for be in ret.buttonEvents
              if (be.type, bool(be.pressed)) not in consumed]
      ret.buttonEvents = kept

  def consume_wheel_consent(self) -> str | None:
    """0034: called by the FCA11 controller each frame AFTER it has stepped the sequencer. Returns the
    gesture to apply ("fire" / "dismiss") or None, consuming it (so a gesture fires at most once)."""
    gesture = self._pending_wheel_gesture
    self._pending_wheel_gesture = None
    return gesture

  def update_canfd_ext(self, ret: structs.CarState, ret_sp: structs.CarStateSP, can_parsers: dict[StrEnum, CANParser],
                       speed_factor: float) -> None:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    self.aBasis = cp.vl["TCS"]["aBasis"]

    if self.CP_SP.flags & HyundaiFlagsSP.CCNC and not self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
      self.msg_161 = copy.copy(cp_cam.vl["CCNC_0x161"])
      self.msg_162 = copy.copy(cp_cam.vl["CCNC_0x162"])
      self.mdps = copy.copy(cp.vl["MDPS"])
      self.cruise_info = copy.copy(cp_cam.vl["SCC_CONTROL"])
      # reading a message adds it to the parser, and one the car doesn't send is never valid
      if not self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
        self.cruise_buttons_msg = copy.copy(cp.vl["CRUISE_BUTTONS"])

    if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS and self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
      self.cruise_buttons_msg = copy.copy(cp.vl[self.cruise_btns_msg_canfd])

    ret_sp.speedLimit = self.update_speed_limit(cp, cp_cam) * speed_factor

"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import IntFlag


class HyundaiSafetyFlagsSP:
  DEFAULT = 0
  ESCC = 1
  LONG_MAIN_CRUISE_TOGGLEABLE = 2
  HAS_LDA_BUTTON = 4
  NON_SCC = 8
  GAS_INTERCEPTOR = 16  # comma pedal longitudinal; C mirror: HYUNDAI_PARAM_SP_GAS_INTERCEPTOR (safety/modes/hyundai_common.h)
  # pedal uses the REMAPPED IDs (cmd 0x700 / sensor 0x701) instead of 0x200/0x201. Only meaningful with GAS_INTERCEPTOR.
  # C mirror: HYUNDAI_PARAM_SP_GAS_INTERCEPTOR_REMAPPED. Also the single source of truth for the dialect in the car layer.
  GAS_INTERCEPTOR_REMAPPED = 32
  # TEST-ONLY, NOT FOR ROAD USE: parked FCA11 (0x38D) brake-injection research. C mirror: HYUNDAI_PARAM_SP_FCA11_BRAKE_TEST.
  # Panda honors it only on non-SCC ICE without openpilot longitudinal; it then blocks the stock camera FCA11 relay and
  # allows CR_VSM_DecCmd <= HYUNDAI_FCA11_TEST_MAX_DEC at standstill. No car-layer code sets it yet.
  FCA11_BRAKE_TEST = 64
  # TEST-ONLY, NOT FOR ROAD USE: extends FCA11_BRAKE_TEST (ignored without it) from standstill-only to a low-speed ROLLING
  # window: same decel cap, HBA/StopReq still blocked, actuation only in D with every wheel in (MIN, MAX] km/h, no pedal,
  # fresh inputs, and a latching cut. C mirror: HYUNDAI_PARAM_SP_FCA11_ROLLING_TEST. No car-layer code sets it.
  FCA11_ROLLING_TEST = 128
  # PRODUCTION (toggle-gated, default OFF): FCA11 longitudinal braking on top of the gas interceptor
  # (needs GAS_INTERCEPTOR; armed by _initialize_hyundai_gas_interceptor from the HyundaiFca11Brake param).
  # Panda (bit 256): actuating FCA11 only while controls_allowed AND heartbeat_engaged, gear D, no pedal, fresh
  # inputs, every wheel above 9 km/h (no ceiling), DecCmd <= 30 (0.30 g), rate-limited growth (+0.04 g/camera
  # period, every (re)opened episode restarting at +0.04 g), NO duration budget / cooldown (0035), and an immediate
  # camera hand-back. C mirror:
  # HYUNDAI_PARAM_SP_FCA11_LONG.
  FCA11_LONG = 256
  # TEST-ONLY, NOT FOR ROAD USE: parked LKAS11 (0x340) steering-torque sweep, armed only by the steer-test runner with
  # LKAS_PARK_TEST. Panda honors it only on non-SCC ICE without openpilot longitudinal and never together with the
  # FCA11 test bits; while armed LKAS11 is the ONLY transmittable message, only parked (gear P/N, every wheel
  # <= 5.0 km/h, fresh inputs), |torque| <= HYUNDAI_LKAS_PARK_MAX_TORQUE with the +3/-7 rate law, a 60 s cap per arm and
  # a latched cut on any MDPS12 fault bit / driver torque / gas / motion / gear change / angle. No car-layer code sets
  # it. C mirror: HYUNDAI_PARAM_SP_LKAS_PARK_TEST.
  LKAS_PARK_TEST = 512
  # Elantra N (HYUNDAI_ELANTRA_2022_NON_SCC) only: panda allows LKAS11 torque rate-up 4/frame (default 3); STEER_MAX stays
  # 384. C mirror: HYUNDAI_PARAM_SP_CN7_STEER_RAMP. Must match CarControllerParams.STEER_DELTA_UP for that platform.
  # Both are test/car-layer SP bits on distinct flags: 512 LKAS_PARK_TEST (unshipped, this file) and 1024 CN7_STEER_RAMP.
  CN7_STEER_RAMP = 1024
  # PROPOSAL (0045, OWNER DECISION): the two pedal-fault guards against the power-transition SCE race (see the
  # HYUNDAI_FCA11_PEDAL_FAULT_* block below). Selected by the INT param HyundaiFca11PedalGuard (bitfield:
  # 1 = grace window after hyundai_init, 2 = N consecutive fault frames, 3 = both; 0 = the deployed rule, DEFAULT).
  # C mirror: HYUNDAI_PARAM_SP_PEDAL_FAULT_GRACE / _FRAMES (safety/modes/hyundai_common.h); both bits clear = deployed.
  PEDAL_FAULT_GRACE = 4096
  PEDAL_FAULT_FRAMES = 8192
  # ccNC (upstream b5e8fe58). Upstream asked for 16 / 2**11, which this fork's gas-interceptor bits already own; those
  # values are mirrored in safety/modes/hyundai_common.h and pinned by fork tests, and current_safety_param_sp is
  # uint16_t, so the fork block cannot move up. Upstream's bit takes the first free slot above it instead. Every use
  # of it is symbolic (HyundaiSafetyFlagsSP.CCNC / HYUNDAI_PARAM_SP_CCNC), so nothing else has to change.
  CCNC = 2048


# Raw CR_VSM_DecCmd cap (0.01 g/LSB) for FCA11_BRAKE_TEST; must equal HYUNDAI_FCA11_TEST_MAX_DEC in safety/modes/hyundai.h
HYUNDAI_FCA11_TEST_MAX_DEC = 10
# Raw CR_VSM_DecCmd cap for the ROLLING mode (FCA11_BRAKE_TEST | FCA11_ROLLING_TEST) only: 0.30 g for the scaling test.
# Must equal HYUNDAI_FCA11_ROLL_MAX_DEC in safety/modes/hyundai.h. The parked mode keeps HYUNDAI_FCA11_TEST_MAX_DEC.
HYUNDAI_FCA11_ROLL_MAX_DEC = 30
# FCA11_ROLLING_TEST speed window (km/h, per wheel); must equal HYUNDAI_FCA11_ROLL_MIN_SPEED / _MAX_SPEED (raw / 32) in
# safety/modes/hyundai.h (unit tests pin both boundaries)
HYUNDAI_FCA11_ROLL_MIN_SPEED_KPH = 5
HYUNDAI_FCA11_ROLL_MAX_SPEED_KPH = 35
# *** PRODUCTION FCA11 long braking (FCA11_LONG) constants; unit tests pin them against safety/modes/hyundai.h ***
# Raw CR_VSM_DecCmd cap: 0.30 g. Measured on the car (roll-20261005T232357Z): 0.30 g -> 2.03 m/s^2 delivered (~69%,
# linear); ~COMFORT_BRAKE. Must equal HYUNDAI_FCA11_LONG_MAX_DEC.
HYUNDAI_FCA11_LONG_MAX_DEC = 46
# 0040: the speed floor constant HYUNDAI_FCA11_LONG_MIN_SPEED_KPH (9 km/h) is DELETED together with the panda's
# HYUNDAI_FCA11_LONG_MIN_SPEED and the planner's FCA11_BRAKE_MIN_KPH. Actuation is legal at any speed, through zero.
# Decel growth rate limit per camera period (20 ms), raw LSB: +0.04 g -> 2.0 g/s. Must equal HYUNDAI_FCA11_LONG_RATE_STEP.
HYUNDAI_FCA11_LONG_RATE_STEP = 4
# 0036: the stop-hold pair's fastest-wheel bound, km/h. Must equal HYUNDAI_FCA11_LONG_STOP_HOLD_MAX_SPEED (raw / 32) in
# safety/modes/hyundai.h (a unit test pins both).
HYUNDAI_FCA11_LONG_STOP_HOLD_MAX_SPEED_KPH = 1.0
# 0053: the camera hand-back masks over the bus-2 0x38D's first 4 bytes read little-endian (= DBC start bits 0..31).
# BRAKING class (hand back): CF_VSM_HBACmd 1-2, CF_VSM_BeltCmd 5-7, CR_VSM_DecCmd 8-15, FCA_CmdAct 20, FCA_StopReq 21,
# CF_VSM_DecCmdAct 31. WARNING class (keep braking): CF_VSM_Prefill 0, CF_VSM_Warn 3-4. Must equal
# HYUNDAI_FCA11_CAM_BRAKE_MASK / _WARN_MASK in safety/modes/hyundai.h (pinned by test, also against the DBC layout).
HYUNDAI_FCA11_CAM_BRAKE_MASK = 0x8030FFE6
HYUNDAI_FCA11_CAM_WARN_MASK = 0x00000019
# 0053: camera frames of non-braking 0x38D after the last braking-class one before the PANDA releases the hand-back
# (~1.5 s at 50 Hz). Must equal HYUNDAI_FCA11_CAM_QUIET_FRAMES in safety/modes/hyundai.h. The car layer resumes at
# HYUNDAI_FCA11_CAM_QUIET_FRAMES + FCA11_CAM_QUIET_MARGIN (fca11_long.py): it is biased stricter than the panda.
HYUNDAI_FCA11_CAM_QUIET_FRAMES = 75
# 0038: driver-gas hold-off after the pedal RELEASES, microseconds; the panda refuses actuating FCA11 for this long
# (a plain elapsed-time check, NOT a latch and NOT a hold cap). Must equal HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US in
# safety/modes/hyundai.h; the car layer mirrors it as GAS_HOLDOFF_FRAMES (100 Hz controller frames) in fca11_long.py.
HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US = 500000   # 0.5 s
# 0038: panda host-liveness (heartbeat) watchdog: no fresh host TX frame for this long -> refuse actuation. Must equal
# HYUNDAI_FCA11_LONG_HOST_HB_TIMEOUT_US in safety/modes/hyundai.h.
HYUNDAI_FCA11_LONG_HOST_HB_TIMEOUT_US = 500000   # 0.5 s
# 0042: the pedal STATE nibble values the panda treats as NON-fault: 0 NO_FAULT, 4 STARTUP, 5 TIMEOUT (DBC
# ``VAL_ 1793 STATE``; safety/modes/hyundai.h: ``pedal_state != 0 && pedal_state != 4 && pedal_state != 5`` -> fault).
# Any other value (1 BAD_CHECKSUM, 2 SEND, 3 SCE, 6 INVALID, ...) is a fault the panda LATCHES into
# ``hyundai_fca11_long_cut`` on ANY rx frame, cleared only by ``hyundai_init`` (the fail-closed re-arm-by-ignition).
# The car layer mirrors the accepted set here (ONE source of truth) for BOTH its per-frame pedal gate and the 0042
# fail-closed latch, so Python and the panda cannot drift apart. Unit test pins {0, 4, 5}.
HYUNDAI_FCA11_PEDAL_STATE_OK = (0, 4, 5)
# *** 0045 (PROPOSAL, OWNER DECISION): the two pedal-fault guards ***
# The deployed rule is fail-closed but has a STARTUP RACE, proven on route 1a0 (2026-11-09): the pedal emits a fault
# burst at EVERY power transition, and a SINGLE STATE=3 (SCE) frame that lands just after `hyundai_init` latched the
# panda's hyundai_fca11_long_cut (cleared only by the next hyundai_init) 14 ms before the car-layer mirror, costing the
# whole drive (187/187 actuating frames refused 666.33-670.07 s; FCA11 braking off 20.7 min). Both guards are OFF at
# their deployed values (HyundaiFca11PedalGuard = 0), so an unmodified build is byte-for-byte today's rule.
#   (a) GRACE: a fault OBSERVED within HYUNDAI_FCA11_PEDAL_FAULT_GRACE_US of hyundai_init does not latch. Bounded - a
#       fault that PERSISTS past the window latches on its first frame outside it (still fails closed).
#   (b) FRAMES: latch only after HYUNDAI_FCA11_PEDAL_FAULT_FRAMES CONSECUTIVE fault frames; any accepted 0x701 frame
#       resets the run. 1 = deployed (any single frame latches).
# C mirrors, unit-tested equal: safety/modes/hyundai.h HYUNDAI_FCA11_PEDAL_FAULT_GRACE_US / _FAULT_FRAMES.
HYUNDAI_FCA11_PEDAL_FAULT_GRACE_US = 500000   # option (a): 0.5 s = ~25x the observed 12-19 ms startup race
HYUNDAI_FCA11_PEDAL_FAULT_FRAMES = 3          # option (b): 3 consecutive @ 100 Hz = ~30 ms of continuous fault
HYUNDAI_FCA11_PEDAL_GUARD_GRACE = 1           # HyundaiFca11PedalGuard bit 0
HYUNDAI_FCA11_PEDAL_GUARD_FRAMES = 2          # HyundaiFca11PedalGuard bit 1
HYUNDAI_FCA11_PEDAL_GUARD_MASK = 3            # any other value is junk -> treated as 0 (deployed)
# L5 B+E (2026-12-12, OWNER DECISION, default OFF): HyundaiFca11PedalGuard bit 2 = re-qualify the FCA11 latch by
# re-arming the panda (pandad re-runs setSafetyMode) after 5 s healthy while parked and disengaged, and byte-match the
# proof-heal to our own frames. NOT a guard and NOT in HYUNDAI_FCA11_PEDAL_GUARD_MASK: it changes no panda bit, so the
# panda's latch rule and safetyParam are identical with it on or off (fca11_long.py FCA11_REARM_*).
HYUNDAI_FCA11_PEDAL_GUARD_REARM = 4           # HyundaiFca11PedalGuard bit 2
# *** TEST-ONLY parked LKAS11 sweep (LKAS_PARK_TEST) constants; unit tests pin each against safety/modes/hyundai.h ***
HYUNDAI_LKAS_PARK_MAX_TORQUE = 384      # = CarControllerParams STEER_MAX
HYUNDAI_LKAS_PARK_RATE_UP = 3           # = STEER_DELTA_UP
HYUNDAI_LKAS_PARK_RATE_DOWN = 7         # = STEER_DELTA_DOWN
HYUNDAI_LKAS_PARK_MAX_ARM_S = 60.0      # per-arm hard cap (C: HYUNDAI_LKAS_PARK_MAX_ARM_US)
HYUNDAI_LKAS_PARK_WHEEL_MAX_RAW = 160   # every wheel <= 160 raw (5.0 km/h). Tire scrub at standstill (owner-authorized 2026-10-06)
HYUNDAI_LKAS_PARK_MAX_ANGLE_DEG = 85.0  # |SAS_Angle| above this latches the firmware cut
HYUNDAI_LKAS_PARK_MAX_DRIVER_TQ_NM = 5.0  # |CR_Mdps_StrTq| above this latches the firmware cut


class HyundaiFlagsSP(IntFlag):
  """
    Flags for Hyundai specific quirks within sunnypilot.
  """
  ENHANCED_SCC = 1
  HAS_LFA_BUTTON = 2  # Deprecated in favor of HyundaiFlags.HAS_LDA_BUTTON
  LONGITUDINAL_MAIN_CRUISE_TOGGLEABLE = 2 ** 2
  ENABLE_RADAR_TRACKS_DEPRECATED = 2 ** 3
  LONG_TUNING_DYNAMIC = 2 ** 4
  LONG_TUNING_PREDICTIVE = 2 ** 5
  NON_SCC = 2 ** 6
  NON_SCC_RADAR_FCA = 2 ** 7  # most with FCA come from the camera
  NON_SCC_NO_FCA = 2 ** 8  # not all have FCA
  SPEED_LIMIT_AVAILABLE = 2 ** 9  # platforms with speed limit data available
  HAS_LKAS12 = 2 ** 10
  GAS_INTERCEPTOR_DETECTED = 2 ** 11  # capability only: comma pedal GAS_SENSOR (0x201) seen on bus 0 of a non-SCC ICE car
  # capability only: remapped-ID pedal (custom firmware) GAS_SENSOR_R (0x701) seen on bus 0 of a non-SCC ICE car.
  # Independent of GAS_INTERCEPTOR_DETECTED (which stays 'standard 0x201 seen'), so 'both seen' is representable.
  GAS_INTERCEPTOR_REMAPPED_DETECTED = 2 ** 12
  # ccNC (upstream b5e8fe58) sits above the fork's two capability bits for the same reason as HyundaiSafetyFlagsSP.CCNC.
  CCNC = 2 ** 13

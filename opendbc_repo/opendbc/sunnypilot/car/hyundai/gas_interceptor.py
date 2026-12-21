"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

comma pedal (gas interceptor) longitudinal for Hyundai CAN non-SCC ICE cars.

Driver-supervisory contract (this module drives the pedal only - it never commands the brakes):
  - accel request >= 0  -> pedal command (throttle), capped at MAX_INTERCEPTOR_GAS
  - accel request <  0  -> pedal command drops toward 0 = lift-off/coast, engine braking only, this path NEVER touches
    the service brakes. (The car has no brake actuator of openpilot's own, but the fork's FCA11-long layer -
    fca11_long.py - can ask the factory camera/safety system to brake; while it does, the pedal here is hard-zeroed
    and gas and brake are never commanded together. See FORK.md and the FCA11 design notes.)
  - No engage floor (minEnableSpeed = -1, like upstream Toyota interceptor cars): the pause/resume button engages at
    ANY speed, including a standstill. The up/down arrows only change the set speed and never engage (buttons-v3).
    Once engaged the throttle is never cut at low speed; it is only limited by LOW_SPEED_MAX_GAS (a throttle-strength
    launch limit, not an engagement floor). Braking authority belongs to the driver (and, opt-in, to FCA11-long).
"""
from collections import deque
from dataclasses import dataclass
import os

import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.can_definitions import CanData
from opendbc.car.carlog import carlog
from opendbc.sunnypilot.car import create_gas_interceptor_command
from opendbc.sunnypilot.car.hyundai.fca11_long import Fca11LongBrake, fca11_cont_coast
from opendbc.sunnypilot.car.hyundai.drive_mode import DRIVE_MODE_NORMAL
from opendbc.sunnypilot.car.hyundai.launch_style import LaunchStyleCar, style_ceiling, CAR_V_END
from opendbc.sunnypilot.car.hyundai.cruise_delivery import CRUISE_MAP_BLEND_HI_V, CRUISE_MAP_BLEND_LO_V, \
  CRUISE_MAP_DRIVE_MODES, cruise_map_pedal
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP

GAS_INTERCEPTOR_DBC = "hyundai_gas_interceptor_generated"


@dataclass(frozen=True)
class GasInterceptorIDs:
  """One pedal CAN ID dialect: addresses + the pedal-DBC message names (identical signals) that carry them."""
  command_addr: int
  sensor_addr: int
  command_msg: str
  sensor_msg: str


# stock comma pedal firmware
STANDARD_IDS = GasInterceptorIDs(0x200, 0x201, "GAS_COMMAND", "GAS_SENSOR")
# custom pedal firmware with the IDs moved +0x500 (avoids 0x200 = EMS20 in the Hyundai DBC). Same payload/crc/counter.
REMAPPED_IDS = GasInterceptorIDs(0x700, 0x701, "GAS_COMMAND_R", "GAS_SENSOR_R")

# legacy aliases (standard dialect)
GAS_COMMAND_ADDR = STANDARD_IDS.command_addr
GAS_SENSOR_ADDR = STANDARD_IDS.sensor_addr


def get_interceptor_ids(CP_SP: structs.CarParamsSP) -> GasInterceptorIDs:
  """Active dialect. The safety param bit is the single source of truth, so panda and openpilot can't disagree."""
  return REMAPPED_IDS if CP_SP.safetyParam & HyundaiSafetyFlagsSP.GAS_INTERCEPTOR_REMAPPED else STANDARD_IDS

# The pedal parser/packer use a separate DBC (see hyundai_gas_interceptor.dbc for why), registered under this key in
# CarState.get_can_parsers so that CarInterfaceBase also folds the pedal into canValid (dead pedal -> CAN invalid).
GAS_INTERCEPTOR_BUS_KEY = Bus.alt

# MUST equal HYUNDAI_GAS_INTERCEPTOR_THRESHOLD in opendbc/safety/modes/hyundai.h (test_gas_interceptor.py enforces this).
# Raw GAS_SENSOR units: average of the two 12-bit ADC tracks of the DRIVER's pedal.
# Bench-measured (2026-10-03): foot-off rest A=465, B=241 -> average 353, noise +/-12. 420 = rest + 67 (~5x the noise
# band), i.e. ~4% pedal travel along the measured A/B curve, below the ~7% travel (A=620) where the car's own ECU
# already flags gas pressed. A too-low value fails safe (gas reads as pressed -> panda never allows longitudinal).
HYUNDAI_GAS_INTERCEPTOR_THRESHOLD = 420

# Cap on openpilot's pedal command, fraction 0..1 of pedal travel (DBC scaling is bench-measured: 0 = rest, 1 = full
# press; 0.35 -> track A 1218 / track B 612 raw, on the measured B = 0.494*A + 10.5 track line). Road-validated
# (route 00000123, drive-123 report): the old 0.15 cap
# was the binding limit 51% of engaged time and could not hold speed on flat ground above ~22 m/s (measured hold
# command 0.124 at 20 m/s) or on a ~4% climb (speed fell 19.9 -> 17.1 m/s pinned at 0.15 while the planner asked for
# +1.0 m/s^2, unclipped command 0.37). 0.30 = the driver's own p90 pedal while driving this car (p99 0.33), the same
# as upstream Toyota's interceptor cap. Per the road fit it holds speed on up to ~4.9% grade at 20 m/s, ~2.8% at 25 m/s
# (vs ~0.9% / none at 0.15). Panda enforces the same ceiling in raw counts
# (HYUNDAI_GAS_INTERCEPTOR_MAX_GAS_A/_B, safety/modes/hyundai.h; test_gas_interceptor.py pins them to this value).
# NOTE: this is intentionally NOT forced below the RX threshold in raw units. The comma pedal reports the driver's raw
# ADC on GAS_SENSOR and applies max(driver, openpilot) only at its DAC output, so openpilot's command can't latch
# gas_pressed (verified against panda c076a9f2^:board/pedal/main.c). Bench gate: ramp the command to this cap with the
# foot off and confirm GAS_SENSOR does not move. test_gas_interceptor.py pins the DBC mapping in raw counts.
# Raised 0.30 -> 0.35 (owner-approved, drive-128 buttons report §5): on routes 127/128 the cap bound on 21 % of the
# no-lead on-ramp samples and the driver's own merge pedal was 0.32-0.345 (p99 while driving 0.35). Panda ceiling moved
# with it (A 1110/B 559 -> A 1218/B 612).
MAX_INTERCEPTOR_GAS = 0.35

# *** personality (adurham fork): the driver's LongitudinalPersonality is the master feel dial for the pedal law ***
# The openpilot personality enum (cereal log.LongitudinalPersonality) is 0 = aggressive, 1 = standard, 2 = relaxed.
# This module is opendbc and must NOT import cereal, so the mapping is pinned here as plain ints (the sunnypilot
# CarControlSP.personality field carries the enum's raw value straight through).
PERSONALITY_AGGRESSIVE = 0
PERSONALITY_STANDARD = 1
PERSONALITY_RELAXED = 2

# The whole pedal law is personality-scaled by one factor per tier; STANDARD reproduces the shipped law bit-for-bit
# (every factor 1.0), so a drive that never touches the personality button is byte-copied from before this change.
# relaxed is 85 % of standard, standard 100 %, aggressive 120 %. The launch ceiling, the cruise-pull gain, the hold
# feedforward and the interceptor cap are all driver-felt; scaling them together keeps the pedal-authority story
# "relaxed is gentler, aggressive bites harder", and the 0.35 interceptor cap (the pedal firmware ceiling) is the hard
# stop only relaxed/standard ever reach, aggressive pins on it.
PERSONALITY_SCALE_BP = [PERSONALITY_AGGRESSIVE, PERSONALITY_STANDARD, PERSONALITY_RELAXED]  # indexes 0,1,2
PERSONALITY_SCALE_V = [1.20, 1.00, 0.85]
# Cap on the personality scale so a future table edit can never push a raw command past the pedal firmware ceiling
# (HYUNDAI_GAS_INTERCEPTOR_MAX_GAS_A/B, panda raw A 1218 / B 612 = the 0.35 command; see test_gas_interceptor). The law
# additionally clips to MAX_INTERCEPTOR_GAS below, so raising this constant alone is never enough to exceed the cap.
MAX_PERSONALITY_SCALE = MAX_INTERCEPTOR_GAS / 0.30  # 1.1667: 0.30 * 1.1667 = 0.35


def personality_scale(personality) -> float:
  """Feel multiplier for a LongitudinalPersonality raw value. Unknown / missing -> STANDARD (never the un-scaled 1.2)."""
  try:
    pid = int(getattr(personality, 'raw', personality))
  except (TypeError, ValueError):
    pid = PERSONALITY_STANDARD
  scale = PERSONALITY_SCALE_V[pid] if 0 <= pid < len(PERSONALITY_SCALE_V) else PERSONALITY_SCALE_V[PERSONALITY_STANDARD]
  return float(min(scale, MAX_PERSONALITY_SCALE))


# Speed at which the launch limit (LOW_SPEED_MAX_GAS below) reaches the full cap. Only a throttle-strength limit: it is NOT
# an engage floor (there is none in pedal mode, CP.minEnableSpeed = -1) and nothing disengages below it.
LOW_SPEED_FULL_GAS_SPEED = 25. * CV.MPH_TO_MS

# accel (m/s^2) -> pedal fraction law: cmd = pedal_scale(v) * accel + hold_cmd(v), clipped to [0, launch ceiling(v)].
#
# History: route 00000123 fit a single highway gain, aEgo(t+0.5 s) = 2.76*cmd + ..., PEDAL_SCALE = 1/2.76 = 0.36, with a
# speed-dependent hold feedforward in m/s^2 (refit on routes 127+128, speed axis vEgo*1.0125 = wheelSpeedFactor).
# Drives 12e/12f (car-features/drive-12e-12f-report.md §A) showed the scalar gain is correct only above ~22-25 m/s: the
# measured gain (aEgo per unit pedal, steady pedal, driver + openpilot fits) is 13.0 @1-3, 9.7 @3-6, 8.25/6.7 @6-9,
# 6.1/5.8 @9-12, 5.05/5.6 @12-15, 3.8/4.0 @15-20, 3.2 @20-25, 2.9 @25-30 m/s. With 0.36 everywhere the launch command was
# simply the launch ceiling (an open-loop throttle ramp: more speed -> more ceiling -> more speed) and, once it opened at
# 8-12 m/s, aEgo hit 2.1-2.5 m/s^2 for a 1.15-1.3 request: the pull-away "surge". The longitudinal PID is P/I = 0, so
# nothing closes the loop on aEgo; the feedforward gain has to be right.
# Gains are ~10-20 % below the fitted 1/G (margin: a too-low gain under-delivers, it never surges). From 22 m/s up the
# gain is the old 0.36, and from 20 m/s up the hold command is exactly 0.36 * the old m/s^2 hold table, so the highway
# law (following, set-speed hold, on-ramp merge at >= 22 m/s) is bit-for-bit the previous one at >= 22 m/s.
PEDAL_SCALE_HIGHWAY = 0.36
PEDAL_SCALE_BP = [0., 3., 6., 9., 12., 15., 18., 22.]                  # vEgo, m/s
PEDAL_SCALE_V = [0.10, 0.10, 0.12, 0.14, 0.165, 0.20, 0.25, PEDAL_SCALE_HIGHWAY]  # pedal fraction per m/s^2

# Hold command (pedal fraction at accel = 0). The standstill anchor is 0: this car has gas-only authority, so a
# zero/negative request at 0 m/s must command EXACTLY 0 pedal (any hold here is uncommanded motion), and 0-5 m/s ramps
# linearly from 0 to the 12e/12f fitted 0.08. From 5 m/s: 12e/12f steady-pedal fit (0.08 @5-10, 0.09 @12-15, 0.11-0.12
# @15-20 m/s). From 20 m/s: PEDAL_SCALE_HIGHWAY * the route-127/128 hold table in m/s^2 (0.34 @20, 0.43 @25, 0.49 @30,
# 0.56 @35), i.e. 0.1224/0.1548/0.1764/0.2016, unchanged.
HOLD_SPEED_OFFSET_HIGHWAY_V = [0.34, 0.43, 0.49, 0.56]                 # m/s^2 equivalent at 20/25/30/35 m/s
HOLD_CMD_BP = [0., 5., 10., 15., 20., 25., 30., 35.]                  # vEgo, m/s
HOLD_CMD_V = [0., 0.08, 0.085, 0.095, *[PEDAL_SCALE_HIGHWAY * o for o in HOLD_SPEED_OFFSET_HIGHWAY_V]]  # pedal fraction

# *** 0047: LOW/MID-SPEED HOLD RECALIBRATION (param HyundaiPedalHoldFit, default OFF) ***
# WHAT WAS MEASURED (25 routes / 390 device segments / 298,341 frames, 2026-11-20; sim/ff/ under
# wsSTOP/drive-2026-11-19, report F-SIM-PEDAL-FF-2026-11-20.md). Frames: longitudinal engaged, driver's feet off both
# pedals, no accepted FCA11 level, gear D, |ask| <= 0.05 m/s^2; road grade removed with the IMU forward specific force
# (per-route mount offset removed - the F-SIM-LSB-MAP method); each frame binned by speed and by the COMMANDED pedal
# (0x700 echo -> gas fraction, create_gas_interceptor_command's units). The pedal that delivers exactly ZERO net
# acceleration - the "holds speed on flat ground" property this table is supposed to have - comes out at:
#   1.5-3 0.016 | 3-4 0.046 | 4-5 0.051 | 5-6 0.061 | 6-7 0.058 | 7-8 0.057 | 8-10 0.058 | 10-12 0.066
#   14-16 0.070 | 16-18 0.069 | 18-20 0.081 | 20-22 0.100 | 22-25 0.130 | 25-30 0.165   (m/s, pedal fraction)
# against HOLD_CMD_V above, which commands 0.080 @5-10, 0.085 @10, 0.095 @15, 0.1224 @20, 0.1548 @25, 0.1764 @30.
# The deployed table therefore OVER-DELIVERS at ask 0. Measured median of the same frames, grade removed:
#   +0.12 (1.5-3) +0.27 (4-5) +0.29 (5-6) +0.28 (6-7) +0.19 (7-8) +0.16 (8-10) +0.12 (10-12) +0.10 (14-16)
#   +0.07 (16-18) +0.07 (18-20) +0.06 (20-22) +0.01 (22-25) 0.00 (25-30) m/s^2
# i.e. at ask 0 the car accelerates instead of holding, peaking near +0.3 m/s^2 at 4-7 m/s. That is the 2026-11-19
# 59:37-59:40 creep (route 000001ac: ask exactly 0.00, pedal command 605-637 raw = 0.071-0.080 pedal, vEgo 4.08 ->
# 5.11 m/s at +0.23..+0.44 m/s^2, 1.4-5.0 m from the lead). The 5-10 m/s leg of HOLD_CMD_V came from a driver
# STEADY-PEDAL fit (12e/12f) that pools accelerating frames; it is ~35 % above the pedal this car needs at that speed,
# and its 12-20 m/s leg is ~25 % above. The old 0.36 * the m/s^2 table is right only at 25 m/s and up, where the
# measured and deployed curves meet within 0.01.
# THE FITTED TABLE replaces the hold at every breakpoint up to 18 m/s and from 20 m/s up IS the deployed table (the
# same float nodes, HOLD_CMD_V[4:] - see HOLD_FIT_V), so above 20 m/s the fitted and the deployed law compute the same
# value from the same pedal: with equal carried pedals (any steady state at >= 20 m/s, any zero / coast / disengage)
# the highway law (0.1224 / 0.1548 / 0.1764 / 0.2016) is BIT-IDENTICAL with the param on or off. A pedal that arrives
# from below 20 m/s with the switch ON can still be lower than the deployed one; it then climbs on the soft re-entry
# cap while it is below the deployed hold (see get_pedal_reentry_rate) until the two meet. The 18-20 segment is the
# blend into that frozen point (at 19 m/s it sits on the measured 20-22 crossing, 0.100). 0 m/s stays exactly 0: this
# car has gas-only authority, so any pedal at a standstill is uncommanded motion.
# NOT addressed (reported, not fixed): the residual +0.06 m/s^2 at 20-22 m/s, which lives inside the frozen highway leg.
# *** 0047 REVISION 2 (2026-11-20): the table moves to the DERIVED values, and the soft re-entry cap is anchored on
# the DEPLOYED hold in both modes. ***
# (a) TABLE. The rows above are the FIRST fit; the derivation in F-HOLD-DERIVE-2026-11-20.md re-measured the same
# quantity two more ways (zero-accel crossing on steadier frames, with route-clustered intervals; and 601 same-road
# opposite-direction pairs, which cancel the grade without the accelerometer) and found the 3/4/5/6/8 m/s nodes still
# 0.006-0.013 pedal too HIGH (predicted +0.10..+0.27 m/s^2 at ask 0 there, against +0.00..+0.05 for the revision).
# Only those five nodes change: 3 -> 0.032, 4 -> 0.038, 5 -> 0.044, 6 -> 0.050, 8 -> 0.052. 0 m/s, 2 m/s (0.014) and
# 10 m/s and up are unchanged (the highway leg: see above), and the direction-check results still hold.
# (b) DIRECTION RULE. With the switch ON the controller must never publish more pedal - and never a later or weaker
# brake frame - than the deployed law publishes from the same inputs. Revision 2 claimed that "by construction" from
# monotone targets on one carried float. That was WRONG: the carried state also holds latches whose evaluation depended
# on per-mode values. Counterexamples measured on revision 2 (and its parent), all through the real controller:
#   R1/R2  the coast-zero latch decided with each mode's own hold, and the over-speed release latch is only
#          re-evaluated on frames the coast-zero latch lets through, so ON could miss a release the deployed law had
#          latched and keep a live throttle (+32.2 / +8.2 LSB, the car's own settings);
#   R3     the small-fall walk ("walk a fall only if <= 8 LSB") is not monotone across modes (+4.6 LSB, rise lag OFF);
#   R4     the sub-bite brake gate and the pedal-fault clear schedule were keyed on this mode's own pedal, so a 1-3 LSB
#          brake frame could open ON's throttle window alone and hide a release from ON (+11.2 LSB).
# (The soft re-entry cap was the first such path: per-mode, it let the lower hold overtake on a rise out of a dip,
# +12.137 LSB at 18 m/s; it is anchored on the deployed hold in both modes, see get_pedal_reentry_rate.)
# HOW IT IS ENFORCED (REVISION 3, create_gas_command / get_law_pedal): the DEPLOYED law always runs on its own carried
# pedal (`_gas_law`) in both modes, and every decision is the deployed law's - the coast-zero latch (deployed hold), the
# over-speed and launch latches, the branch, the sub-bite gate and the fault-clear schedule. The fitted table only
# enters the PUBLISHED pedal: published = min(fitted law stepped from the published pedal, deployed law). So with the
# same inputs the deployed pedal inside an ON controller is the OFF controller's pedal (same code, same state), the ON
# pedal is <= it on every frame and every send slot, and the 0x38D frames are byte-identical. This holds for any ask
# sequence and across a flip of `hold_fit` (tests only - the car reads the key once at start), because the deployed
# state is carried in both modes. Tested: the R1-R4 reproducers and a seeded randomised two-mode property test
# (TestPedalHoldFit47), plus 4,000 random sequences and the real controller on 390 logged segments with and without
# altered asks (sim/hold-fix2). NOT shown: anything closed-loop - on the road the two modes' cars move differently, so
# this is a statement about the controller given the same inputs, not about a drive.
# REVIEW FIX (Opus re-check of revision 3): the 20-35 m/s nodes used to be retyped as the literals 0.1224 / 0.1548 /
# 0.1764 / 0.2016, and 0.1224 is one float ulp BELOW the deployed 0.36 * 0.34 = 0.12240000000000001. At 20-25 m/s the
# fitted steady pedal therefore sat 1 ulp under the deployed hold, and on a rise from it only the switch-ON law took the
# soft re-entry cap (pedal below the deployed hold): up to 1.5 LSB less pedal for ~0.2 s, i.e. NOT bit-identical. The
# nodes are now the deployed ones themselves (pinned by test_highway_rise_from_a_steady_pedal_is_bit_identical).
HOLD_FIT_BP = [0., 2., 3., 4., 5., 6., 8., 10., 12., 14., 16., 18., 20., 25., 30., 35.]   # vEgo, m/s
HOLD_FIT_V = [0., 0.014, 0.032, 0.038, 0.044, 0.050, 0.052, 0.063, 0.066, 0.069, 0.070, 0.081,
              *HOLD_CMD_V[4:]]               # pedal fraction; 20/25/30/35 m/s = the deployed nodes (HOLD_CMD_BP[4:])

# Low-speed ceiling on the command (openpilot side; panda keeps its flat raw ceiling at the cap, it has no vEgo). The
# pedal is far stronger at low speed (driver data 127+128, aEgo(+0.3 s) per unit pedal: 0-1 m/s 10.9, 1-3 13.2, 3-6
# 10.0, 6-10 7.9, 10-14 6.3 vs 2.76 at highway; driver's own launch pedal p50 0.18-0.21). 0.12 at a standstill = ~0.6
# m/s^2, 0.20 at 5 m/s = ~1.3 m/s^2: a gentle green-light launch, never a full-cap (~3 m/s^2) jump. Full cap from 25 mph
# (11.18 m/s). With the speed-scheduled gain this is a bound, no longer the active limiter above ~6 m/s (12e/12f: the
# command sat on it 72-94 % of every launch with the scalar gain).
# Personality tiers (adurham fork, drive 149 §2): the launch ceiling was the dominant "slow off the line" lever and was
# personality-independent. The tiers must satisfy relaxed < standard < aggressive (owner directive); STANDARD keeps the
# shipped 0.12/0.20 exactly (so the default-personality drive is byte-identical and the change is a pure personality
# spread), relaxed sits below it (the owner's older ~10 % backlog intent), aggressive above (drive 149 "next lever").
# All tiers are pinned at the 0.35 interceptor cap from 25 mph. Ceiling(v) <= MAX_INTERCEPTOR_GAS always (aggressive's
# 0.26 @5 m/s is below the cap, so only the cap binds at 25 mph).
LOW_SPEED_MAX_GAS_BP = [0., 5., LOW_SPEED_FULL_GAS_SPEED]  # vEgo, m/s (full cap at 25 mph)
LOW_SPEED_MAX_GAS_V = [0.12, 0.20, MAX_INTERCEPTOR_GAS]     # pedal fraction (standard tier; shipped values)
LOW_SPEED_MAX_GAS_V_OFFSET = {
  PERSONALITY_RELAXED: [-0.02, -0.03],   # 0.10 @0, 0.17 @5 m/s
  PERSONALITY_STANDARD: [0.00, 0.00],    # 0.12 @0, 0.20 @5 m/s (shipped)
  PERSONALITY_AGGRESSIVE: [0.04, 0.06],  # 0.16 @0, 0.26 @5 m/s
}

# Upward slew limit on the pedal command, as a JERK limit in accel units: rate_up(v) = PEDAL_JERK_UP * pedal_scale(v)
# pedal fraction per second (0.20/s at a standstill, 0.33/s at 12 m/s, 0.50/s at 18 m/s, 0.72/s from 22 m/s, i.e.
# about the old fixed 0.75/s on the highway). The old fixed 0.75/s was 0 -> cap in 0.47 s at any speed = +1.0 m/s^2 in
# ~0.5 s on the 11-19 m/s rolling engagements of 12e/12f (the "jump to max"); 2.0 m/s^3 is the planner's own comfort
# jerk scale. Decreases stay immediate: there are no brakes, lifting must never be delayed. Units: 100 Hz controller
# frames (DT_CTRL).
PEDAL_JERK_UP = 2.0  # m/s^3

# *** 0039 (owner requirement 5): launch-specific fast ramp ***
# PEDAL_JERK_UP alone gives rate_up(0) = 2.0 * 0.10 = 0.20 pedal-fraction/s, so from rest the command walks
# 0.02 -> 0.10 -> 0.20 over ~1.5 s (0.12 rest ceiling in ~0.6 s, 0.20 at 5 m/s in ~3.9 s): the car feels asleep
# off a green light - the owner's "at 2 %, then slowly ramps to 10, then 15, then 20". The ceiling is NOT the
# problem and stays untouched. Below LAUNCH_RAMP_V_MAX a genuine pull-away uses a flat LAUNCH_RAMP_RATE_UP,
# reaching the 0.12 rest ceiling in ~0.2 s; above it the gentler PEDAL_JERK_UP rate is byte-identical to before.
# Why this cannot bring back the 12e/12f surge: the old fixed 0.75/s was removed because at 11-19 m/s (rolling
# re-engagements) the ceiling is already high (0.35 by 11.2 m/s) so it jumped the command to the cap in 0.47 s
# (+1.0 m/s^2). Here the fast branch is hard-gated to v <= LAUNCH_RAMP_V_MAX = 3 m/s (3.7x below that band), and
# at 3 m/s the low-speed ceiling is only 0.168, so the fast rate can never reach a high command. The limiter
# only bounds the RISE; a zero/negative request still lifts the very next frame (decreases stay immediate), so
# a fast RISE is never a fast STOP. The rate is not personality-scaled (the rise limit never was): every tier
# gets the same launch latency, and 0039 therefore changes STANDARD as well as relaxed/aggressive. This is a
# deliberate, tier-independent latency change, not a personality change: all magnitude levers (per-tier
# ceiling table, MAX_INTERCEPTOR_GAS, hold, down behaviour) are untouched.
LAUNCH_RAMP_V_MAX = 3.0      # m/s; at or below this a launch from (near) rest is in progress
LAUNCH_RAMP_RATE_UP = 0.6   # pedal fraction per second; 0 -> the 0.12 rest ceiling in 0.2 s


# *** LAUNCH CEILING OPENING (2026-11-29; code switch, OFF as shipped until the gas trim has a clean drive; False = byte-for-byte the shipped ceiling) ***
# THE DEFECT (F-LAUNCH-2026-11-29; 31 system launches + 49 owner-foot launches, same car, same pedal law, all STANDARD personality):
# the low-speed ceiling above (0.12 -> 0.20 over 0-5 m/s, the full 0.35 only by 11.2 m/s) lets the pedal express an ask of only
# ~1.36-1.5 m/s^2 between 3 and 8 m/s ((ceiling - hold_fit) / scale = 1.36 @3, 1.37 @4, 1.38 @5, 1.45 @6, 1.66 @8). The planner asks up
# to 1.7 (its e2e turn budget) + 0.25 (AccelBoostSP) = 1.95 on a launch, so in 16 of 30 logged launches the pedal the law wanted was above
# the ceiling on 35 % or more of the 3-6 m/s frames (median launch: 76 %), and the car delivered 0.88 of what was asked there (0.99 at 6-10).
# On the logged frames the delivered accel falls 0.92 m/s^2 per 1 m/s^2 of ask the ceiling removes (3-5 m/s), while on the frames the
# ceiling does not touch it runs +0.18 m/s^2 ABOVE the (lagged) ask there. The owner's own foot is at 0.22 (median) in the same band.
# THE CHANGE (STANDARD tier only): between LAUNCH_CEILING_V_LO and LAUNCH_CEILING_V_FULL the ceiling is blended up to
#   min(LAUNCH_CEILING_KNEE, hold_fit(v) + scale(v) * LAUNCH_CEILING_ASK_BUDGET)
# and is never lowered (max with the shipped value). ASK_BUDGET 1.7 = the planner's own e2e launch cap, so the pedal may express what
# the planner already asks for up to that, not more (an ask of 1.95 still clips, at 1.7). KNEE 0.23 = the pedal above which the plant
# steepens (the law's out-of-sample bias against the owner's foot is -0.2..+0.1 m/s^2 up to 0.23 pedal and +0.3..+1.1 above it), so the
# opening never reaches where the law under-predicts what the car delivers. Below V_LO (2.5 m/s) nothing changes: the clip there is
# shallow (mean 0.07 m/s^2 of ask) and the band over-delivers (delivered/asked 1.14: clutch slip + creep); above ~6.2 m/s the shipped
# ceiling is already >= KNEE and nothing changes either.
# Relaxed and aggressive are NOT changed: every logged launch ran standard, so the data say nothing about them (aggressive's shipped
# ceiling already reaches the knee by 3.5 m/s; relaxed is the owner's deliberately gentle tier).
# Scope: the PEDAL ceiling only. The planner's ask, no_close, the lead MPC, the FCA11 brake stream (0x38D), the rise lag, the hold
# tables, the launch rate limit and the panda's 0.35 cap are untouched. With the switch False get_personality_ceiling() is the function
# that shipped.
LAUNCH_CEILING_OPEN_ENABLED = False
LAUNCH_CEILING_ASK_BUDGET = 1.7     # m/s^2 of ask the opened ceiling lets the pedal express (the planner's e2e launch cap)
LAUNCH_CEILING_KNEE = 0.23          # pedal fraction: the opening never goes above this (measured plant steepens above it)
LAUNCH_CEILING_V_LO = 2.5           # m/s: no opening at/below this speed
LAUNCH_CEILING_V_FULL = 3.5         # m/s: the full opening at/above this speed (linear blend between)


def get_personality_ceiling(v_ego: float, personality=PERSONALITY_STANDARD, style_w: float = 0.) -> float:
  """Launch ceiling (pedal fraction) for this personality at this speed.
  style_w (lane launch-style 2026-12-21; opendbc .../hyundai/launch_style.py): the car layer's launch-style ceiling weight
  in [0, 1], > 0 only inside its latch (file /data/launch_style_on, default OFF). On the STANDARD tier the ceiling is then
  raised toward the owner's pedal envelope, max(shipped, envelope(v)), blended by the weight and never above
  MAX_INTERCEPTOR_GAS. 0 (every caller's default) returns the shipped function's value itself."""
  ceiling = _personality_ceiling(v_ego, personality)
  if style_w and int(personality) == PERSONALITY_STANDARD:
    ceiling = style_ceiling(v_ego, ceiling, LAUNCH_STYLE_SHIPPED_AT_V_END, min(max(float(style_w), 0.), 1.),
                            MAX_INTERCEPTOR_GAS)
  return ceiling


def _personality_ceiling(v_ego: float, personality=PERSONALITY_STANDARD) -> float:
  """The shipped get_personality_ceiling body (unchanged; the launch-style raise is applied by its caller above)."""
  tier = int(personality)
  if tier not in LOW_SPEED_MAX_GAS_V_OFFSET:
    tier = PERSONALITY_STANDARD   # unknown value: the standard row, exactly as before
  offset = LOW_SPEED_MAX_GAS_V_OFFSET[tier]
  vals = [LOW_SPEED_MAX_GAS_V[0] + offset[0], LOW_SPEED_MAX_GAS_V[1] + offset[1], LOW_SPEED_MAX_GAS_V[2]]
  shipped = min(MAX_INTERCEPTOR_GAS, float(np.interp(v_ego, LOW_SPEED_MAX_GAS_BP, vals)))
  if not LAUNCH_CEILING_OPEN_ENABLED or tier != PERSONALITY_STANDARD or v_ego <= LAUNCH_CEILING_V_LO:
    return shipped
  # the pedal the (fitted-hold) law needs to express LAUNCH_CEILING_ASK_BUDGET at this speed, capped at the knee and the pedal firmware cap
  opened = min(LAUNCH_CEILING_KNEE, MAX_INTERCEPTOR_GAS,
               get_hold_command(v_ego, PERSONALITY_STANDARD, hold_fit=True) + get_pedal_scale(v_ego, PERSONALITY_STANDARD) * LAUNCH_CEILING_ASK_BUDGET)
  if opened <= shipped:
    return shipped
  w = min(max((v_ego - LAUNCH_CEILING_V_LO) / (LAUNCH_CEILING_V_FULL - LAUNCH_CEILING_V_LO), 0.), 1.)
  return float(shipped + w * (opened - shipped))


# lane launch-style: the envelope's last node is the SHIPPED standard ceiling at CAR_V_END (from the function itself, not a
# retyped literal), so at and above 8 m/s the raised ceiling equals the shipped one exactly
LAUNCH_STYLE_SHIPPED_AT_V_END = _personality_ceiling(CAR_V_END, PERSONALITY_STANDARD)


def get_pedal_scale(v_ego: float, personality=PERSONALITY_STANDARD) -> float:
  """Pedal fraction per m/s^2 at this speed, scaled by personality."""
  return personality_scale(personality) * float(np.interp(v_ego, PEDAL_SCALE_BP, PEDAL_SCALE_V))


def get_hold_command(v_ego: float, personality=PERSONALITY_STANDARD, hold_fit: bool = False) -> float:
  """Pedal fraction that holds speed on flat ground (accel request 0). This is a PHYSICS feedforward
  (road-load / aero+rolling resistance), not a feel dial: it replaces a zero integral term (LongControl
  ki=0), so any personality scaling of it is an uncorrected bias - aggressive would track above its own
  plan, relaxed below. Personality-invariant since G3; `personality` is kept in the signature for call
  compatibility but no longer scales the hold. (personality_scale still applies to the pull gain and the
  per-tier launch ceilings, which ARE driver-felt.)

  hold_fit=True (0047, param HyundaiPedalHoldFit, default OFF) uses HOLD_FIT_* instead: the same quantity
  re-measured from the car's own logs, which is lower at 2-18 m/s because the deployed 5-15 m/s leg came from
  a driver steady-pedal fit that over-reads. false is the deployed table, byte for byte."""
  return float(np.interp(v_ego, HOLD_FIT_BP, HOLD_FIT_V)) if hold_fit else float(np.interp(v_ego, HOLD_CMD_BP, HOLD_CMD_V))


# *** 0060: POSITIVE-ASK PEDAL MAP (code switch PEDAL_MAP_FIT_ENABLED, default OFF) ***
# MEASURED (lane F-PEDALMAP-2026-11-30; 122 routes / 1906 segments / 30.6 h, 18.4 h moving, 12.2 h engaged):
# the deployed law pedal = scale(v)*ask + hold(v) is a STRAIGHT line through a plant that is not straight.
# The local plant gain near the hold is 3.4-4.3 m/s^2 per unit pedal at 12-20 m/s, not the 5.0-6.1 the
# deployed scale implies, and it rises with pedal: k = k0 + k1*(p-hold), k1 2.4-8.8. Measured steady
# delivered/asked of the deployed map (pedal AND ask held): 0.85 (10-15), 0.74 (15-20), 1.24 (20-25),
# 0.80 (25-30), 0.79 (30-45) m/s. Requiring the pedal itself to be held 1.5 s changes nothing, so the
# error is a DC gain error, not a lag.
#
# THE LAW: invert the measured curve exactly. pedal = hold(v) + d, d >= 0 solving
# k0(v)*d + k1(v)/2*d^2 = ask (the positive root; monotone in ask, smooth). Clipped to the personality
# ceiling, which includes MAX_INTERCEPTOR_GAS 0.35. The offset d is personality-scaled (the feel dial
# still works), the hold is not (it is physics). Below PEDAL_MAP_BLEND_LO_V the law is EXACTLY
# get_pedal_command (the launch/creep band is ceiling-dominated and the plant is not identifiable
# there), cross-faded over [LO, HI]. No brake path is touched: this is the positive branch only.
#
# PROVENANCE: hold = median pedal in steady-SPEED windows (|dv| < 0.2 m/s over 2 s, pedal held 1.5 s),
# 2.4 h; k0/k1 = within-(segment, 3 s window) fixed-effects regression of aEgo on pedal over every
# moving non-braking frame (18.4 h), so road grade cancels inside each window. aEgo integrates to dv on
# all 1858 segments (bias 0.000 m/s^2); livePose pitch is not used (its +0.4 deg bias makes
# aEgo + g*sin(pitch) 0.07 m/s^2 low). Route-held-out (80/20) the fit reproduces the measured
# delivered/asked of the deployed map to 0.06-0.16 per band. Model: 1.00-1.10 at 10-25 m/s; 25-45 stays
# 0.8-0.9 because the 0.35 cap, not the map, binds there.
PEDAL_MAP_FIT_ENABLED = False       # code switch; OFF is byte-identical to the deployed law
PEDAL_MAP_V = [0., 2., 5., 8., 10., 12., 14., 16., 18., 20., 22., 24., 26., 28., 30., 32., 35., 40.]
PEDAL_MAP_HOLD_V = [0., 0.012, 0.061, 0.082, 0.085, 0.091, 0.098, 0.112, 0.122, 0.128, 0.135, 0.150,
                    0.165, 0.176, 0.187, 0.192, 0.198, 0.210]
PEDAL_MAP_K0_V = [5.299, 5.299, 5.389, 5.304, 5.304, 4.326, 4.326, 3.441, 3.441, 3.182, 3.182, 3.074,
                  3.074, 2.899, 2.899, 2.784, 2.784, 2.784]
PEDAL_MAP_K1_V = [8.817, 8.817, 5.718, 6.877, 6.877, 5.305, 5.305, 7.269, 7.269, 5.508, 5.508, 0.0,
                  0.0, 0.0, 0.0, 2.399, 2.399, 2.399]
PEDAL_MAP_BLEND_LO_V = 8.0
PEDAL_MAP_BLEND_HI_V = 10.0
PEDAL_MAP_DRIVE_MODES = (0, 1, 3)   # unknown / normal / sport; N (7) measured 37 % stronger -> keep deployed

# *** 0060 runtime enable: no libparams rebuild, no reboot ***
# The switch above is a BUILD constant: flipping it needs a new opendbc build on the car. The owner's car already runs
# a param-fed car layer (HyundaiPedalHoldFit / HyundaiFca11StrongHold come from params at build time), but a NEW param
# needs libparams_c.so rebuilt on the device (the key has to be registered) plus a CarParamsSP field, i.e. more work
# than the feature. So the enable is a FILE FLAG, exactly the pattern the planner already uses for the roll-in hold
# (/data/rollin_hold_off): `touch /data/pedal_map_on` arms the map, `rm` disarms it. Read once when the controller is
# built and re-read every PEDAL_MAP_FILE_CHECK_FRAMES frames (2 s at 100 Hz) - never on every frame, and every read is
# inside a try/except: a stat failure keeps the previous value, and the value starts at the shipped answer (OFF).
# Absent file => the shipped law, byte for byte; that is what `test_absent_file_is_bit_identical_off` pins.
# PEDAL_MAP_FILE_ARMS False makes the file inert even if some stale copy exists on /data (a build-time veto).
PEDAL_MAP_ON_FILE = "/data/pedal_map_on"
PEDAL_MAP_FILE_CHECK_FRAMES = 200
PEDAL_MAP_FILE_ARMS = True


def pedal_map_file_on(path: str = PEDAL_MAP_ON_FILE) -> bool:
  """Does the runtime enable file exist? Never raises: any failure (bad path, EIO, no /data) reads as OFF."""
  try:
    return bool(path) and os.path.exists(path)
  except Exception:
    return False


class PedalMapRuntimeEnable:
  """Effective 0060 enable = build switch OR (runtime file AND the build allows the file to arm it).

  Constructed once per controller (one read at build) and advanced from the controller's own frame counter.
  `update` is O(1) per frame; the filesystem is touched only every PEDAL_MAP_FILE_CHECK_FRAMES frames.
  """

  def __init__(self, path: str = PEDAL_MAP_ON_FILE, build_on: bool | None = None, arms: bool = PEDAL_MAP_FILE_ARMS):
    self.path = path
    self._build_on = build_on       # None = follow the module constant live (so tests/replay can monkeypatch it)
    self._arms = bool(arms)
    self._file_on = False
    self._tick = -10 ** 9
    self.refresh()

  def refresh(self) -> bool:
    if self._arms:
      self._file_on = pedal_map_file_on(self.path)
    return self.on()

  def on(self) -> bool:
    build = PEDAL_MAP_FIT_ENABLED if self._build_on is None else bool(self._build_on)
    return bool(build or (self._arms and self._file_on))

  def update(self, frame: int) -> bool:
    if self._arms and (frame - self._tick) >= PEDAL_MAP_FILE_CHECK_FRAMES:
      self._tick = frame
      try:
        self._file_on = pedal_map_file_on(self.path)
      except Exception:
        pass                        # keep the previous value; the first value is the shipped one (OFF)
    return self.on()



def get_pedal_map_command(accel: float, v_ego: float, personality=PERSONALITY_STANDARD,
                          hold_fit: bool = False, style_w: float = 0.) -> float:
  """0060: the measured positive-ask inverse. Monotone in ask, clipped to the ceiling; exactly the
  deployed law at/below PEDAL_MAP_BLEND_LO_V. style_w: the launch-style ceiling weight (0 = shipped)."""
  deployed = get_pedal_command(accel, v_ego, personality, hold_fit, style_w)
  x = min(max((v_ego - PEDAL_MAP_BLEND_LO_V) / (PEDAL_MAP_BLEND_HI_V - PEDAL_MAP_BLEND_LO_V), 0.), 1.)
  w = x * x * (3. - 2. * x)
  if w <= 0.:
    return deployed
  hold = float(np.interp(v_ego, PEDAL_MAP_V, PEDAL_MAP_HOLD_V))
  k0 = float(np.interp(v_ego, PEDAL_MAP_V, PEDAL_MAP_K0_V))
  k1 = float(np.interp(v_ego, PEDAL_MAP_V, PEDAL_MAP_K1_V))
  a = max(float(accel), 0.) * personality_scale(personality)
  d = (-k0 + float(np.sqrt(k0 * k0 + 2. * k1 * a))) / k1 if k1 > 1e-9 else a / k0
  mapped = float(np.clip(hold + d, 0., get_personality_ceiling(v_ego, personality, style_w)))
  if w >= 1.:
    return mapped
  return float((1. - w) * deployed + w * mapped)


def get_cruise_delivery_command(accel: float, v_ego: float, personality=PERSONALITY_STANDARD, hold_fit: bool = False,
                                engine_rpm=None, style_w: float = 0.) -> float:
  """0063 (switch /data/cruise_delivery_map, default OFF): the refitted 2-D positive-ask map with its gear term (cruise_delivery.py),
  anchored on this evaluation's own hold at ask 0, clipped to the personality ceiling (0.35 cap included) and blended to
  the deployed law over CRUISE_MAP_BLEND_LO_V..HI_V: EXACTLY the deployed law at/below 8 m/s, so every launch is
  untouched. The ask is personality-scaled like 0060's (standard = 1.0); the hold is not (physics)."""
  deployed = get_pedal_command(accel, v_ego, personality, hold_fit, style_w)
  w = _smoothstep((v_ego - CRUISE_MAP_BLEND_LO_V) / (CRUISE_MAP_BLEND_HI_V - CRUISE_MAP_BLEND_LO_V))
  if w <= 0.:
    return deployed
  a = max(float(accel), 0.) * personality_scale(personality)
  mapped = float(np.clip(cruise_map_pedal(a, v_ego, get_hold_command(v_ego, personality, hold_fit), engine_rpm),
                         0., get_personality_ceiling(v_ego, personality, style_w)))
  if w >= 1.:
    return mapped
  return float((1. - w) * deployed + w * mapped)


def get_pedal_rate_up(v_ego: float, launching: bool = False) -> float:
  """Upward slew limit, pedal fraction per second. Not personality-scaled: the rise limit is the same for every tier
  (personality changes where the ramp lands, not how fast it climbs).

  launching=True marks a pull-away from (near) rest: below LAUNCH_RAMP_V_MAX it returns the flat launch rate so the
  command reaches its (unchanged) low-speed ceiling promptly. At or above LAUNCH_RAMP_V_MAX - and whenever launching is
  False - it is the exact pre-0039 jerk rate, so a rolling re-engagement is never fast-ramped."""
  if launching and v_ego <= LAUNCH_RAMP_V_MAX:
    return LAUNCH_RAMP_RATE_UP
  return PEDAL_JERK_UP * float(np.interp(v_ego, PEDAL_SCALE_BP, PEDAL_SCALE_V))


def get_pedal_command(accel: float, v_ego: float, personality=PERSONALITY_STANDARD, hold_fit: bool = False,
                      style_w: float = 0.) -> float:
  """accel request -> pedal fraction. Accelerator only: <= 0 means coast, never brake.
  hold_fit (0047) selects the measured hold table; see get_hold_command. style_w: the launch-style ceiling weight
  (get_personality_ceiling); 0 = the shipped ceiling."""
  return float(np.clip(get_pedal_scale(v_ego, personality) * accel + get_hold_command(v_ego, personality, hold_fit),
                       0., get_personality_ceiling(v_ego, personality, style_w)))


# *** over-speed gas release (route 16a, measured) ***
# When the car is ABOVE the cruise set speed and the planner still asks accel <= 0, the hold feedforward must NOT
# apply. Route 16a: the owner lowered the set speed 88->80->72 km/h while at 80.6 km/h; for ~20 s the plan asked
# aTarget ~0 (mean +0.022, min -0.027 m/s^2) but hold_cmd(v) is added unconditionally at accel 0, so the
# interceptor commanded ~13.5 % pedal -> ~8 % engine throttle -> the car HELD 78 km/h instead of coasting. The
# owner wants a slow deceleration / engine braking there. The release must be an EXACT zero, not a small offset:
# pass-through (interceptor idle, foot off, 40-70 km/h) coasts at a median -1.33 m/s^2, and ANY live command
# (even 2 raw counts) collapses that to about -0.05 m/s^2. A gas amount of exactly 0.0 is below the
# create_gas_interceptor_command 0.001 enable threshold, so the wire carries the all-zero ENABLE=0 frame and the
# pedal passes the driver's own signal through.
OVERSPEED_RELEASE_MARGIN = 0.5   # m/s above the set speed where the release boundary sits (fired strictly above; no hysteresis)
V_CRUISE_UNSET_KPH = 255.        # carState.vCruise "no set speed" sentinel (superproject V_CRUISE_UNSET); 0 counts as invalid here too


def over_speed_release(active: bool, accel: float, v_ego: float, v_cruise: float) -> bool:
  """True -> force the pedal command to EXACTLY 0.0 for this frame (all-zero ENABLE=0 frame -> pass-through -> the
  car coasts on engine braking). Measured reason (route 16a): set speed lowered 88->80->72 km/h while at 80.6 km/h;
  plan aTarget ~0 for 20 s, but hold_cmd added anyway -> ~13.5 % pedal -> ~8 % TPS -> no coast. And any live
  command collapses the car's own ~-1.33 m/s^2 coast to ~-0.05, so only an exactly-zero command releases. Narrow by
  design: fires only when longitudinal is active, the set speed is real (0 < vCruise < 255 km/h), vEgo is strictly
  more than OVERSPEED_RELEASE_MARGIN above it, and the plan's accel ask is <= 0. Inert at/below the set speed, on
  positive asks, disengaged, unset vCruise (255/0) and standstill launches."""
  return bool(active and accel <= 0. and
              0. < v_cruise < V_CRUISE_UNSET_KPH and
              v_ego > v_cruise * CV.KPH_TO_MS + OVERSPEED_RELEASE_MARGIN)


# *** 17c blip smoothing (route 17c, measured): over-speed release HYSTERESIS + soft recovery back up to the hold ***
# Route 17c: 87 upward throttle pulses in 825 s at/near the set speed (6.3/min; peaks p50 +5.4 %, p90 +16 %, max +22 %
# pedal; TPS swings to ~30 points). Two law-side mechanisms, both fixed here, neither touching the plan:
#  (1) the over-speed release fired strictly above set + 0.5 m/s with NO hysteresis, so a car hovering at set + 0.45..0.51
#      with a ~0 ask toggled coast <-> hold every 2-5 frames (19:57:53-54: ENABLE 0/1/0/1 at 100 ms, raw 0/480/0/558).
#      Now the release LATCHES once fired (entry predicate unchanged) and holds the exact-zero coast until the car is
#      back down at the set speed (re-arm margin 0.0 m/s: a 0.5 m/s band, wider than the +-0.1..0.3 m/s speed dither
#      at set speed on 17c) or the plan makes a DELIBERATE positive ask (>= 0.5 m/s^2; above the set speed on 17c the
#      ask never exceeded +0.13, and the micro-ask dither is +-0.1..0.4). Entry is still `accel <= 0`, so the
#      release stays inert on positive asks, at/below the set speed, disengaged, unset vCruise, standstill launches.
#  (2) the fall is instant but the rise from a dip back up to the hold was the full jerk rate (0.72 pedal/s >= 22 m/s:
#      0 -> 0.18 hold in 0.25 s), so every dip below the hold (release, law clip to 0 at ask < -hold/scale, or any
#      sag of the ask, and the gas-override hand-back: 19:40:17 was the driver lifting off the pedal, then 0 -> 0.223
#      in 0.3 s) returned as a throttle snap. Now a rise BELOW the hold, for a non-deliberate ask (< OVERSPEED_EXIT_ACCEL),
#      is limited to hold(v) / PEDAL_REENTRY_TIME_S per second: 0 -> hold takes exactly 1.0 s (0.18/s at 30 m/s =
#      0.49 m/s^3 equivalent jerk, ~4x gentler than 0.72/s), and the speed deficit of one full re-entry is bounded by
#      0.5 * hold(v)/scale(v) * 1.0 s ~= 0.25 m/s at 30 m/s. Above the hold, and for a deliberate ask (>= 0.5 m/s^2:
#      lead pulling away, merge, rolling engage with a real ask), the unchanged jerk rate applies.
# NOT touched: the launch ramp (soft recovery is gated off below LOW_SPEED_FULL_GAS_SPEED = 25 mph and while launching),
# the ceilings, the personality tables, MAX_INTERCEPTOR_GAS, the 0.001 enable threshold and the fault-clear frames.
OVERSPEED_REARM_MARGIN = 0.0     # m/s above the set speed at/below which a latched release re-arms (hysteresis band 0.5 m/s)
OVERSPEED_EXIT_ACCEL = 0.5       # m/s^2; a plan ask at/above this breaks a latched release (deliberate, not dither)
PEDAL_REENTRY_TIME_S = 1.0       # s; a rise from 0 back up to the hold takes exactly this long (rate = hold(v)/this)
PEDAL_REENTRY_V_MIN = LOW_SPEED_FULL_GAS_SPEED  # m/s; below this the soft recovery is off (launch/pull-away regime)


def over_speed_release_held(active: bool, accel: float, v_ego: float, v_cruise: float) -> bool:
  """Continuation predicate for an ALREADY-FIRED over-speed release (the latch). True -> keep the exact-zero coast.
  Holds while longitudinal is active, the set speed is real, vEgo stays above set + OVERSPEED_REARM_MARGIN and the
  plan's ask is below OVERSPEED_EXIT_ACCEL. Entry is only ever over_speed_release() (unchanged)."""
  return bool(active and accel < OVERSPEED_EXIT_ACCEL and
              0. < v_cruise < V_CRUISE_UNSET_KPH and
              v_ego > v_cruise * CV.KPH_TO_MS + OVERSPEED_REARM_MARGIN)


def get_pedal_reentry_rate(v_ego: float) -> float:
  """Soft recovery rate (pedal fraction per second) for a rise below the hold: 0 -> hold(v) in PEDAL_REENTRY_TIME_S,
  never faster than the normal jerk rate.

  0047 (dip-then-rise): anchored on the DEPLOYED hold in BOTH modes, on purpose. The soft cap is a RISE LIMIT, not a
  steady target, and it is not monotone in the selected hold: with a per-mode cap the mode with the LOWER hold reaches
  its own hold first, switches to the full jerk rate while the other is still on its slower cap, and OVERTAKES it. On a
  rise out of a dip that sits between the two holds that commanded up to +12.137 LSB (0.0476 pedal, ~+0.17 m/s^2 for
  0.24 s at 18 m/s) MORE pedal with the switch ON than the deployed law. With the cap on the deployed hold both modes
  ramp at the same rate out of any common state. This removes that overshoot, but it is not what guarantees ON <= OFF:
  other paths broke the rule too (the 0047 block above, R1-R4), and the rule is enforced by the min() against the
  deployed law in create_gas_command.
  Side effect (measured, in the LESS-pedal direction): the fitted steady pedal sits BELOW the deployed hold at
  11.2-20 m/s, so with the switch ON a mild rise (ask < OVERSPEED_EXIT_ACCEL) out of a steady cruise climbs at this
  soft rate until it passes the deployed hold: e.g. a +0.45 m/s^2 step at 18 m/s lags the pedal's own target by up to
  ~5 LSB more than the steady ON/OFF gap for ~0.3 s with HyundaiGasRiseLag on (~22 LSB for ~0.4 s with it off). Anchoring
  the FITTED evaluation's cap on its own hold would remove that and still never exceed the deployed law (the min()
  bounds it); that is a design choice left open for the owner, not part of this patch.
  """
  return min(get_hold_command(v_ego) / PEDAL_REENTRY_TIME_S, get_pedal_rate_up(v_ego))


def rate_limit_pedal_command(gas: float, gas_last: float, v_ego: float, launching: bool = False,
                             reentry: bool = False, small_falls: bool = True) -> float:
  """Rise at most get_pedal_rate_up(v_ego, launching) * DT_CTRL per controller frame; fall immediately.
  reentry=True (17c): while the last command is below the hold, the rise is limited to get_pedal_reentry_rate(v_ego);
  the cap is that RATE, never the hold value itself (review #1: a `hold` term here pinned the climb whenever vEgo rose,
  because hold(v_now) > gas_last by ~1e-5 re-entered the branch every frame). At/above the hold the normal rate takes
  over. Inert while launching or below PEDAL_REENTRY_V_MIN. reentry=False is the old limiter.
  The hold this branch tests and the rate it applies are the DEPLOYED ones in both 0047 modes (see
  get_pedal_reentry_rate) - that is the fix for the dip-then-rise asymmetry.
  small_falls=False (0042-Z, whenever the rise lag is ON): the small-fall walk below is skipped on EVERY frame, not only
  on the transparent ones. The walk's floor is gas_last, so with a LAGGED gas_last it can hold the pedal above what the
  unlagged law commands; skipping it is what makes "lagged pedal <= unlagged pedal on every frame" true (Opus defect 1).
  Gating it on `_gas_lagging` alone left 4 frames +4.8 LSB (Opus re-review N2): with the delivery law the PEDAL target
  can fall on a frame whose plan ask is still rising, i.e. a lagging frame, and the walk then held the lift back."""
  limit = gas_last + get_pedal_rate_up(v_ego, launching) * DT_CTRL
  if reentry and not launching and v_ego >= PEDAL_REENTRY_V_MIN:
    hold = get_hold_command(v_ego)          # DEPLOYED hold in both 0047 modes - see get_pedal_reentry_rate
    if gas_last < hold:
      limit = min(limit, gas_last + get_pedal_reentry_rate(v_ego) * DT_CTRL)
  gas_out = min(gas, limit)
  # 2026-11-01 BLIP FIX: a SMALL fall was applied in ONE frame. Measured on that drive (45.5 engaged min, the pedal
  # reconstructed at 100 Hz from the logged law and checked against every 0x700 frame): 14 blips, every one of them a
  # single peak of 0.02-0.03 pedal (~5-8 LSB) - the hold level going down 5-8 LSB and straight back up. One frame of
  # that is an instant torque step; the rise limit then takes ~70 ms to walk it back, which is exactly what a blip
  # feels like. A fall of up to PEDAL_FALL_BLIP_LSB is now walked down at the mirror rate instead of dropping at once.
  # Anything bigger - a real lift, an FCA11/cal/cam-brake zero, a disengage, the over-speed release - is untouched:
  # those are either > 8 LSB or an exact zero, and a zero target still falls in one frame (safety direction).
  if small_falls and gas_out > 0. and gas_last > 0. and (gas_last - gas_out) <= PEDAL_FALL_BLIP_LSB / 255.:
    gas_out = max(gas_out, gas_last - get_pedal_rate_down(v_ego) * DT_CTRL)
  return gas_out


def get_interceptor_gas(cp, sensor_msg: str = STANDARD_IDS.sensor_msg) -> float:
  return (cp.vl[sensor_msg]["INTERCEPTOR_GAS"] + cp.vl[sensor_msg]["INTERCEPTOR_GAS2"]) // 2


# *** 17c DELIVERY: the measured inverse of the plant for negative asks (opt-in, HyundaiPedalDeliveryLaw) ***
# WHAT WAS MEASURED (route 17c, 100 Hz extract: pedal command on 0x700 vs aEgo 0.15-0.65 s later, engaged, driver's
# foot off, brake off, v >= 65 km/h; wsSTOP/fixes-17c/delivery/FINDINGS-delivery.md):
#
#   pedal     aEgo      pedal     aEgo
#   0 (EN=0)  -0.79     10-11.5%  -0.07
#   0.4-2.5%  -0.29     11.5-13%  -0.05
#   2.5-3.7%  -0.28..-0.14   13-14.5%  -0.01
#   4-5.5%    -0.11     14.5-16%  +0.02
#   5.5-9.7%  -0.085 (a DEAD BAND: 4 points of pedal, 0.007 m/s^2)   16-18%  +0.03
#                                       18-20%  +0.04
#                                       20-26%  +0.18..+0.39
#
# So the car's pedal has a ~2.5-3x weaker gain than the linear law assumes (PEDAL_SCALE 0.36 = 2.8 m/s^2 per unit
# pedal) exactly over the 4-13 % plateau, and 0.5-2 % already delivers what the law expects from 8-10 %. The linear
# law therefore UNDER-lifts for shallow negative asks: on 17c, asks of -0.6..-0.05 m/s^2 are 41 % of the engaged
# foot-off time, the mean ask -0.222 was delivered as -0.159 (+0.064 m/s^2 of runaway), and the worst band
# (-0.35..-0.25) asked -0.30 and delivered -0.16 (+0.131).
#
# THE LAW BELOW: for accel < 0 replace `scale(v)*accel + hold(v)` with the MEASURED inverse
#   cmd = clip(hold(v) - DROP(v, |accel|), 0, ceiling(v))
# where DROP is the measured pedal drop below the hold point (monotone, in pedal fraction), rescaled onto this
# speed's own hold(v) so that accel = 0 still gives exactly hold(v) (DROP(0) = 0). It is a PHYSICS table (dead band,
# DFCO cliff), not a feel dial, so it is personality-invariant like the hold. The positive branch calls the
# unchanged get_pedal_command, and the ceiling / the interceptor cap are untouched.
#
# SPEED GATING (review C2/C3). The table was measured at v >= 18 m/s (65 km/h) only, and the pedal is far stronger
# below that speed (the law's own schedule is 0.165 pedal/(m/s^2) at 12 m/s vs 0.36 at 22), so the table is NOT
# extrapolated down there: at/below DELIVERY_BLEND_LO_V the delivered law IS the deployed law - the same function
# call, not a min() and not an extrapolated table (at 12 m/s the table's flat top used to map ask -0.30 to EXACTLY
# 0 pedal, a hard 40-65 km/h coast where the deployed law only coasts at -0.45..-0.54). Between
# DELIVERY_BLEND_LO_V (16 m/s) and DELIVERY_BLEND_HI_V (20 m/s) the two laws are CROSS-FADED:
#   cmd = (1 - w(v)) * get_pedal_command(a, v) + w(v) * delivery_inverse(a, v),   w = smoothstep((v - 16) / 4)
# so there is no branch step in speed anywhere. (The pre-fix branch switched at exactly 18.0 m/s, where the floor
# turned 0 -> 1.0 % pedal: at ask -0.40 that was 0 -> 1.0 % over 0.01 m/s, 108 ENABLE edges in 10 s on a set-speed
# hover; review C3.) The fade is deliberately conservative below 18 m/s: both terms are >= 0, so the blend is 0
# only where BOTH laws are, i.e. the fade itself adds no exact-zero coast below 18 m/s (on 17c the only extra zeros
# left there come from the ask filter's hand-back: 0.1 s, where the deployed command was <= 4 % pedal).
#
# Three parts of the measured curve are deliberate:
#  - |accel| <= 0.27: the measured inverse, 0 -> 0.115 pedal of drop.
#  - 0.27 < |accel| < 0.52 at highway speed: the plateau's FLOOR, 1.0 % pedal (DELIVERY_PEDAL_FLOOR), faded in over
#    18..20 m/s so the floor itself cannot step the command in speed either. A live 0.4-2.5 % command has been
#    measured to deliver -0.29 m/s^2 (the plateau), so the shallow-negative fix keeps a small live command instead
#    of collapsing to a coast; 1 % is 10x the 0.001 ENABLE threshold (1 wire count is ~0.046 % pedal, not the 0.4 %
#    of the extract's bin), so the floor itself never dithers the pedal's ENABLE bit.
#    THE FLOOR IS THE ONE PLACE THE NEW LAW COMMANDS MORE PEDAL THAN THE DEPLOYED ONE: above 18 m/s, for asks
#    between the deployed law's own zero crossing (-0.376 @22 m/s, -0.430 @25, -0.490 @30) and -0.52, the deployed
#    law already coasts (0 pedal = -0.79 m/s^2 pass-through) and the new law holds +1.0 % pedal (a live plateau
#    command, -0.30 m/s^2) - i.e. LESS decel than today, not more. +1.0 % is the absolute maximum excess and it is
#    only reached from 20 m/s up (less inside the fade). Everywhere else the new law is <= the deployed law, and
#    below 18 m/s it is never above it.
#  - |accel| >= 0.52: EXACTLY 0.0 - byte-identical to what the deployed law already does below about -0.34, so
#    every deep ask still lifts the pedal fully and the gas/brake hand-over is unchanged (while the FCA11 brake law is
#    braking, which it opens at ask <= -0.5, the brake path hard-zeroes the pedal anyway, so the wire is identical
#    there too; the 0.50..0.52 sliver differs from today only when FCA11 is NOT braking, i.e. in pedal-only mode).
#    0.52 is the midpoint of the plant's cliff (a live plateau command delivers -0.29, the exact-zero pass-through
#    -0.79, so no ask in -0.52..0.52 can be served better than by one of them).
#
# AND THE ASK FILTER (the pedal path only): the plan's shallow asks dither at 2-4 Hz on 17c (9,509 runs of mean
# 0.09 s, only 3 longer than 0.6 s). With a correct gain that dither would reach the pedal, so the ask is passed
# through a one-sided filter: a DEEPER ask is applied on the same frame (a lift is never delayed - the same rule as
# the rate limiter below), a SHALLOWER ask is approached with a 0.8 s time constant. It advances on EVERY active
# frame, including the frames on which the over-speed release, the FCA11 brake, the cal hold or the cam-brake force
# the pedal to zero, and it is cleared only when longitudinal is NOT active (disengage / a new episode). Three
# deliberate consequences (review C4):
#  - a positive ask does NOT re-seed it. The state is a running minimum-with-decay of the ask stream, so an ask that
#    dithers across zero (-0.25 <-> +0.02, the common set-speed hover) keeps the deep state and the next negative
#    frame does not apply at full depth. Positive asks themselves still use the RAW plan value (the positive branch
#    of the law is bit-identical to the deployed one).
#  - a stale deep state can only ever give LESS pedal: it keeps the coast gate closed for about
#    tau * ln(|stale| / 0.52) ~ 1 s after a -1.5 m/s^2 FCA11 episode, i.e. the hand-back from a brake episode or a
#    coast is a gradual increase instead of a snap. That is the owner's "gradual" direction, and it is the reason
#    the filter must NOT be re-seeded by a zero command.
#  - and a fall inside the shallow band is RATE-LIMITED (get_pedal_rate_down, the mirror of the rise limit) because
#    the inverse is 3.5-4.7x steeper than the linear law near ask -0.09, so that dither would otherwise arrive as
#    downward pedal steps (review C5: 423 -> 670 steps > 0.01 per slot over the 17c drive, +58 %). The exact-zero
#    coast at |ask| >= 0.52, and every release / FCA11 / cal / cam-brake / disengage zero, still falls immediately.
DELIVERY_ACCEL_BP = [0., 0.05, 0.08, 0.11, 0.14, 0.18, 0.22, 0.27, 0.30]      # |accel ask|, m/s^2
DELIVERY_PEDAL_DROP = [0.000, 0.021, 0.045, 0.086, 0.104, 0.108, 0.111, 0.115, 0.1344]  # pedal below hold(v)
DELIVERY_PEDAL_HOLD_MEAS = 0.1414   # measured a=0 pedal on 17c (v >= 65 km/h) - the table's own hold anchor
DELIVERY_PEDAL_FLOOR_MEAS = 0.0070  # the table's pedal at its last point (the bottom of the plateau)
DELIVERY_PEDAL_FLOOR = 0.010     # pedal fraction the law HOLDS over 0.27..0.52 m/s^2 (the measured plateau floor)
DELIVERY_FLOOR_V = 18.0          # m/s; the floor exists only in the measured band (>= 65 km/h) ...
DELIVERY_FLOOR_RAMP_V = 20.0     # m/s; ... and is faded in over [DELIVERY_FLOOR_V, this] so it cannot step cmd
DELIVERY_BLEND_LO_V = 16.0       # m/s; at/below this the delivered law is EXACTLY the deployed law
DELIVERY_BLEND_HI_V = 20.0       # m/s; at/above this the measured inverse is used whole
DELIVERY_COAST_ACCEL = 0.52      # m/s^2; at/above this |ask| the pedal command is EXACTLY 0.0 (coast as today)
DELIVERY_ASK_TAU_S = 0.8         # s; time constant of the SHALLOWER-ask side of the pedal-path ask filter
PEDAL_JERK_DOWN = 1.2            # m/s^3; the fall-rate jerk scale of the delivery law's shallow band. Halved vs the rise
# (PEDAL_JERK_UP = 2.0) on purpose: the owner's complaint is about downward steps, and 1.2 gives a fall of at most
# 0.86 % pedal per 20 ms send slot (1.2 * 0.36 * 2 * DT_CTRL at >= 22 m/s), i.e. under the 1 % step that is felt.


def _smoothstep(x: float) -> float:
  """0 below 0, 1 above 1, C1 in between."""
  x = min(max(float(x), 0.), 1.)
  return x * x * (3. - 2. * x)


def get_delivery_blend_weight(v_ego: float) -> float:
  """Weight of the measured inverse in the delivered law: 0 at/below DELIVERY_BLEND_LO_V (deployed law, exactly), 1
  at/above DELIVERY_BLEND_HI_V, smoothstep between so the law is continuous in speed (review C3)."""
  return _smoothstep((v_ego - DELIVERY_BLEND_LO_V) / (DELIVERY_BLEND_HI_V - DELIVERY_BLEND_LO_V))


def get_delivery_floor(v_ego: float) -> float:
  """The plateau floor (pedal fraction) the inverse holds over 0.27..0.52 m/s^2. Zero below DELIVERY_FLOOR_V (the
  band it was measured in - at a standstill this car must command exactly 0 for any <= 0 ask) and faded in over
  DELIVERY_FLOOR_V..DELIVERY_FLOOR_RAMP_V so the floor cannot step the command in speed."""
  return DELIVERY_PEDAL_FLOOR * _smoothstep((v_ego - DELIVERY_FLOOR_V) / (DELIVERY_FLOOR_RAMP_V - DELIVERY_FLOOR_V))


PEDAL_FALL_BLIP_LSB = 8   # falls up to this are walked down at get_pedal_rate_down instead of one frame (2026-11-01)


def get_pedal_rate_down(v_ego: float) -> float:
  """Fall rate inside the delivery law's shallow band, pedal fraction per second: PEDAL_JERK_DOWN through the law's
  own speed schedule, i.e. the mirror of get_pedal_rate_up (0.12/s at a standstill, 0.30/s at 18 m/s, 0.43/s from
  22 m/s). Not personality-scaled, like the rise. Only the opt-in delivery law uses it, only for a LIVE target, and
  the caller scales it by get_delivery_blend_weight so the limit - like the law it bounds - does not exist below the
  blend band (where the command is the deployed law's, falls included)."""
  return PEDAL_JERK_DOWN * float(np.interp(v_ego, PEDAL_SCALE_BP, PEDAL_SCALE_V))


def get_delivery_pedal_drop(accel: float, v_ego: float, hold_fit: bool = False) -> float:
  """Pedal fraction below hold(v) for a negative ask, from the measured inverse (monotone in |accel|).

  The measured table spans the pedal range [DELIVERY_PEDAL_FLOOR_MEAS, DELIVERY_PEDAL_HOLD_MEAS] at the route's mean
  highway speed. It is mapped onto THIS speed's own [floor, hold(v)] span, so that (a) a = 0 still lands exactly on
  hold(v) (a drop of 0), (b) the table's last point still lands on the plateau floor at any speed, and (c) below the
  measured band the drop shrinks with the law's own speed schedule (the pedal is far stronger there). The span cap
  is what holds the floor: hold(v) - drop >= get_delivery_floor(v) by construction, so no separate max() is needed
  (review C7). hold_fit (0047) anchors the whole negative branch on the measured hold, so the branch stays continuous
  at ask 0 when the fitted table is selected."""
  floor = get_delivery_floor(v_ego)
  span = max(get_hold_command(v_ego, hold_fit=hold_fit) - floor, 0.)
  k = span / (DELIVERY_PEDAL_HOLD_MEAS - DELIVERY_PEDAL_FLOOR_MEAS)
  return min(k * float(np.interp(abs(accel), DELIVERY_ACCEL_BP, DELIVERY_PEDAL_DROP)), span)


def filter_delivery_ask(accel: float, accel_prev: float, dt: float = DT_CTRL) -> float:
  """One-sided filter for the pedal path: a running minimum-with-decay of the ask stream.

  A DEEPER (more negative) ask applies on the same frame - a lift is never delayed. A SHALLOWER ask, INCLUDING one
  that crosses zero, is approached with DELIVERY_ASK_TAU_S: the state is never re-seeded by a positive ask (that was
  review C4.1 - a zero-crossing dither reset the filter on every positive frame and the next negative frame applied
  at full depth). Callers advance it while longitudinal is active and clear it only on a disengage / new episode
  (review C4.2 - it used to be cleared on every exact-zero command, i.e. after every coast and FCA11 hand-back).
  A stale deep state can only ever command LESS pedal, so it is the conservative direction to keep."""
  if accel <= accel_prev:
    return float(accel)
  return float(accel_prev + (accel - accel_prev) * (1. - np.exp(-dt / DELIVERY_ASK_TAU_S)))


# *** 0042-Z: RISE-ONLY FIRST-ORDER LAG ON THE ACCEL ASK (param HyundaiGasRiseLag, default OFF) ***
# Lane Y (BRIEF-Y / YREPORT.md, routes 198 Normal + drive 197) measured the small gas moves: they are REAL 1.3-2 s
# planner requests of 0.1-1.0 m/s^2 that the pedal reproduces with 0.04 s lag and 0.57 % mean error, so no pedal-side
# slew, deadband or quantised-demand threshold can remove them (a 1.48 m/s^3 jerk limit keeps 94 % of the swing). The
# only lever that cuts them is the ASK. A first-order lag on the ask takes the top off a RISE in exchange for lag ON
# THAT RISE ONLY: a FALL passes through unchanged, so lifting off is never delayed.
# The guarantee holds in the PEDAL domain too (Opus reviews of 0042, defects 1 and N2): while the lag is on, the
# small-fall blip walk below is SKIPPED on EVERY frame (not only where the filter happens to be transparent - a lagging
# frame can still carry a FALLING pedal target under the delivery law). Its floor is the previous PEDAL command, and a
# lagged previous command is what made the walk hold the pedal up to 8 LSB ABOVE the unlagged law for up to 13 frames
# after a fall (probe: v=15, ask 0 -> +0.2 for 0.2 s -> -0.1, ON 0.104 vs OFF 0.075). With the walk off the lagged pedal
# is <= the unlagged pedal on every frame: the lag can only hold a rise back.
# Continuous in the ask: no threshold, no bucket, no deadband, and no threshold on the DEMAND either.
# Lane Z's own 5 worst blips (q3_traces.txt = lane Y's Q2 windows, re-run at the SHIPPED tau 0.45 in traces_Z.py:
# 0.339 -> 0.360 / 0.130 -> 0.122 / 0.268 -> 0.200 / 0.030 -> 0.042 / 0.576 -> 0.541 m/s^2) swing +6 / -6 / -25 / +38 /
# -6 % - one of the five grows, so tau is NOT a flat percentage cut (the "35 % cut" this code used to quote was lane
# Y's step-response figure, not this measure; the earlier -22/-11/-17/0/+77 list was the 0.6 s arm and is superseded).
GAS_RISE_LAG_TAU_S = 0.45    # s; first-order time constant of a rise (0.45 = the 0.6 blip counts, less error and lag)
GAS_RISE_LAG_RESET_V = 0.2   # m/s; at/below this the state re-seeds to the current ask (== FCA11_STOP_HOLD_V_MAX_MPS)
# DELAY, NOT MODELLED (Fable follow-up 4): CP.longitudinalActuatorDelay stays 0.5 s (hyundai/interface.py) - this lag
# is applied AFTER the planner, in the pedal law, so the planner's model and the modeld long delay are untouched. On a
# RISING ask the pedal is therefore up to ~tau (0.45 s: 63 % of a step in 0.45 s, 95 % in 1.35 s) later than that model
# assumes; on a FALL it is not later at all. That asymmetry is deliberate and the delay is NOT to be retuned to hide
# it (the planner would then brake/accelerate early everywhere, not only on rises).


def filter_gas_rise(accel: float, accel_prev: float, dt: float = DT_CTRL,
                    tau: float = GAS_RISE_LAG_TAU_S, reset: bool = False) -> float:
  """0042-Z: rise-only first-order lag on the accel ask, in the ASK domain (m/s^2). Time-based (dt, seconds).

  RISE (ask > previous output): approached with time constant `tau`. The output stays strictly between the previous
  output and the ask, so on every rise frame output <= max(ask, previous output) and output < ask.
  FALL (ask <= previous output): returned unchanged, so on every fall frame output == ask and a lift is never delayed.
  PARTIAL FALL (the ask FALLS but stays ABOVE the previous output - e.g. raw 0.8 -> 0.6 while this state is 0.4): the
  ask is compared with the previous OUTPUT, never with the previous ask, so this frame is a RISE and the answer is
  (c): the output KEEPS RISING at `tau` toward the new ask. It does not jump to the raw ask (a) and does not hold (b).
  It cannot overshoot - the output stays strictly below the new ask and converges to it - so the cost is a DELAY on a
  reduction (the pedal keeps rising for up to ~tau after the plan has eased), never an added demand: output <= ask on
  every frame. Pinned by test_partial_fall_below_the_previous_ask_keeps_rising_at_tau; drive-level counts in
  lane-Z4/STATE.md.
  RESET: re-seed to the current ask. The CALLER decides when (longitudinal inactive, the first active frame of an
  episode, driver gas/brake takeover, standstill) so no stale value is ever carried into a new episode AND the first
  active frame is not a rise from the 0 that LongControl sends while inactive.
  PEDAL domain: this function alone only bounds the ASK. The pedal guarantee (lagged pedal <= unlagged pedal on every
  frame) needs the controller's small-fall walk to be OFF on every frame while this filter is on - see
  rate_limit_pedal_command(small_falls=...). It is gated on the SWITCH, not on this frame's lag activity: a lagging
  frame can still carry a FALLING pedal target (the delivery law's shallower ask), and the walk would hold that lift.
  """
  if reset:
    return float(accel)
  if accel <= accel_prev:
    return float(accel)
  return float(accel_prev + (accel - accel_prev) * (1. - np.exp(-dt / tau)))


# *** LAUNCH RISE-LAG BYPASS (lane LAUNCH 2026-12-07; runtime FILE switch, default OFF) ***
# MEASURED (wsSTOP/drive-2026-12-06/lane-launch/F-LAUNCH-2026-12-07.md; 43 engaged launches from a stop on the current planner and
# pedal law, routes 1c5/1c7/1cd): with HyundaiGasRiseLag on (it is on the car), the rise-only lag above holds the pedal-path ask
# 0.1-0.5 m/s^2 under the planner's ask for roughly 0.8-1.8 s of every launch - it is re-seeded only while v <= GAS_RISE_LAG_RESET_V,
# so it starts lagging the moment the car rolls. It is the frame's limiter on 14 % (behind a lead) to 32 % (no lead) of the first
# 3 s after the release (mean loss 0.08-0.17 m/s^2). An offline replay of this law reproduces the logged pedal within 2 LSB on 100 %
# of pedal frames (median launch) only WITH the lag (70 % without), so the lag is live at launch. The lag was built for 1.3-2 s
# highway blips (0042-Z), not for a pull-away, where the planner's own ask is already a ramp.
# THE CHANGE (only while the switch file exists): a launch latch, armed when the engaged ask is positive with the car at (near)
# rest (v <= GAS_RISE_LAG_RESET_V), keeps the lag re-seeded to the planner's ask on every frame (= no lag) until the car reaches
# LAUNCH_LAG_BYPASS_V_MAX, the ask is <= 0, the ask FALLS by more than LAUNCH_LAG_BYPASS_FALL_EPS (0.005 m/s^2) from the previous
# controller frame (the latch is stepped once per frame, DT_CTRL = 0.01 s: a fall faster than 0.5 m/s^3 held over one frame), the
# driver touches a pedal, or longitudinal goes inactive; the lag then carries on from the ask itself (no step).
# So the bypass covers a launch from rest through its rises, flats and SLOW eases. Only a FAST ease - a one-frame fall > 0.005: the
# NoClose cap tightening, the lead MPC or the model easing quickly, or mere frame-to-frame jitter of the ask (41 of the 49 latches
# on the real routes end on this rule, on a median one-frame fall of 0.006 - jitter rather than a real ease; sign-off 16 section 5)
# - hands the rest of that launch back to the deployed lag. An ease whose every frame-to-frame fall is <= 0.005 (slower than
# 0.5 m/s^3 and smooth) does NOT end it: the bypass then lasts until ask <= 0 (largest ease held inside one latch episode on the
# real routes: 0.120 m/s^2 peak to trough, lane FU2; sign-off 16's 0.294 spanned two episodes and the dip between them); the
# pedal there is still <= the deployed law of the planner's own ask.
# "Never above B6 while NoClose acts" is an EMPIRICAL result, not a property of this code: on the lane's replays of the 43 launches
# the falling-ask rule took the frames where the bypassed pedal exceeded B6's while NoClose acted to 0 (279 -> 0 offline, 252 -> 0 in
# the real car-layer replay; sign-off 16 reproduced 0, also on four whole routes) and kept 0.21 of the 0.23 m/s median gain (open
# loop). Nothing here forbids it: after a fall-end the lag state carries on from the higher (unlagged) value and decays toward
# B6's within ~GAS_RISE_LAG_TAU_S, so with the ask still positive the pedal can stay above B6's for a while (sign-off 16 fuzz: up
# to +0.037 pedal, on 28,178 frames) - always <= the deployed law of the planner's own ask.
# A rolling re-engagement (v > GAS_RISE_LAG_RESET_V when the ask turns positive) never arms it.
# NOT touched: the planner's ask (NoClose, the standstill hold and its release), the FCA11 brake path (0x38D), the launch ceiling,
# the hold tables, the rise-rate limiter and every fall. On a bypassed frame the pedal is exactly the deployed law of the planner's
# own ask - the pre-0042-Z pedal - never more.
# Switch: `touch /data/launch_lag_bypass_on` arms it (read at build and every PEDAL_MAP_FILE_CHECK_FRAMES = 2 s, the same file-flag
# class as /data/pedal_map_on, never per frame, every read inside a try/except); absent file = B6 byte for byte.
LAUNCH_LAG_BYPASS_ON_FILE = "/data/launch_lag_bypass_on"
LAUNCH_LAG_BYPASS_V_MAX = 6.0   # m/s: the bypass ends here (above it the lag is the deployed one again)
# m/s^2 per controller frame (0.5 m/s^3 at DT_CTRL = 0.01 s): an ask MORE than this below the previous frame's ends the bypass for
# the rest of the launch; a slower, smooth ease does not (only ask <= 0 ends it then).
LAUNCH_LAG_BYPASS_FALL_EPS = 0.005


class LaunchLagBypassEnable(PedalMapRuntimeEnable):
  """Runtime file flag of the launch rise-lag bypass. Only the file can arm it (no build constant); any stat failure reads OFF.
  `path` None = the module's LAUNCH_LAG_BYPASS_ON_FILE resolved at construction (so a test or replay can redirect it)."""

  def __init__(self, path: str | None = None, arms: bool = True):
    super().__init__(path=LAUNCH_LAG_BYPASS_ON_FILE if path is None else path, build_on=False, arms=arms)


def launch_lag_bypass_latch(prev: bool, enabled: bool, active: bool, ask: float, ask_prev: float, v_ego: float,
                            gas_pressed: bool, brake_pressed: bool) -> bool:
  """The launch latch of the rise-lag bypass (True = re-seed the lag to the ask this frame).

  False whenever the switch is off, longitudinal is inactive, the driver is on a pedal, the ask is not positive, or the car is
  at/above LAUNCH_LAG_BYPASS_V_MAX (a NaN ask or speed, or a non-numeric input, reads as False). Armed only at (near) rest:
  v <= GAS_RISE_LAG_RESET_V with a positive ask (where the deployed lag is re-seeded every frame anyway). Once rolling it holds its
  previous value, except that a one-frame FALL of the ask by more than LAUNCH_LAG_BYPASS_FALL_EPS (ask < ask_prev - FALL_EPS)
  ends it. It can therefore only continue a launch that began at rest - through rises, flats and slow eases (every frame-to-frame
  fall <= FALL_EPS: only the ask <= 0 exit ends those) - and never arms one while rolling (a non-finite ask_prev is no fall)."""
  try:
    a = float(ask)
    v = float(v_ego)
    a_prev = float(ask_prev)
  except (TypeError, ValueError):
    return False
  if not enabled or not active or gas_pressed or brake_pressed:
    return False
  if not (a > 0.) or not (v < LAUNCH_LAG_BYPASS_V_MAX):
    return False
  if v <= GAS_RISE_LAG_RESET_V:
    return True
  if a < a_prev - LAUNCH_LAG_BYPASS_FALL_EPS:
    return False
  return bool(prev)


# lane FU2 (2026-12-07, sign-off 16 SF3): the bypass's EVENTS in the route's own log. `carlog` is opendbc's logger; on the car
# card.py forwards it to cloudlog, so every line lands in the rlog as a logMessage (JSON; msg.event == LAUNCH_LAG_BYPASS_LOG_EVENT;
# INFO: published with the default LOGPRINT, never an errorLogMessage). Lines: "start" when the controller is built (the flag as
# read at build); "flag" on each change of the sampled flag (re-read every PEDAL_MAP_FILE_CHECK_FRAMES: at most one per 2 s);
# "arm" / "end" on a latch transition with its frame, v, ask (and why it ended) - at most one per LAUNCH_LAG_BYPASS_LOG_MIN_FRAMES:
# transitions closer together than that (a toggling input) are coalesced into the next line, which carries the latest transition's
# own frame / v / ask / reason and `edges` = how many transitions it stands for. Never one per frame. Nothing the controller
# computes is read back from the log state, every line goes through launch_lag_bypass_log() (which swallows any exception) and the
# caller's step is wrapped too: a logging failure can never change the pedal.
LAUNCH_LAG_BYPASS_LOG_EVENT = "launch_lag_bypass"
LAUNCH_LAG_BYPASS_LOG_MIN_FRAMES = 100   # 1 s at 100 Hz: at most one arm/end line per second under any input


def launch_lag_bypass_end_reason(enabled, active, ask, ask_prev, v_ego, gas_pressed, brake_pressed) -> str:
  """Why launch_lag_bypass_latch() returned False on a frame whose previous value was True - the latch's own exit order, for the
  log only (never read back). As in the latch, a NaN ask reads "ask<=0" and a NaN speed "v>=6". Never raises."""
  try:
    try:
      a = float(ask)
      v = float(v_ego)
      a_prev = float(ask_prev)
    except (TypeError, ValueError):
      return "bad_input"
    if not enabled:
      return "flag_off"
    if not active:
      return "long_off"
    if gas_pressed:
      return "pedal_gas"
    if brake_pressed:
      return "pedal_brake"
    if not (a > 0.):
      return "ask<=0"
    if not (v < LAUNCH_LAG_BYPASS_V_MAX):
      return "v>=6"
    if a < a_prev - LAUNCH_LAG_BYPASS_FALL_EPS:
      return "fall"
    return "unexplained"
  except Exception:
    return "error"


LAUNCH_STYLE_LOG_EVENT = "launch_style_car"


def launch_style_log(what: str, frame=None, v=None, **kw) -> None:
  """lane launch-style: one carlog line of the car latch (what: start / arm / end / error; at most two per launch).
  Never raises; nothing reads it back."""
  try:
    rec = {"event": LAUNCH_STYLE_LOG_EVENT, "what": what}
    if frame is not None:
      rec["frame"] = int(frame)
    if v is not None:
      rec["v"] = round(float(v), 3)
    rec.update(kw)
    carlog.info(rec)
  except Exception:
    pass


def launch_lag_bypass_log(what: str, frame=None, v=None, ask=None, **kw) -> None:
  """One log line of the launch rise-lag bypass (what: start / flag / arm / end). Never raises."""
  try:
    rec = {"event": LAUNCH_LAG_BYPASS_LOG_EVENT, "what": what}
    if frame is not None:
      rec["frame"] = int(frame)
    if v is not None:
      rec["v"] = round(float(v), 3)
    if ask is not None:
      rec["ask"] = round(float(ask), 4)
    rec.update(kw)
    carlog.info(rec)
  except Exception:
    pass


def get_delivery_pedal_command_highway(accel: float, v_ego: float, personality=PERSONALITY_STANDARD,
                                       hold_fit: bool = False, style_w: float = 0.) -> float:
  """The measured-inverse law alone (blend weight 1). Accelerator only: <= 0 means the plateau floor or a coast,
  never brake. style_w: the launch-style ceiling weight (0 = shipped)."""
  if accel >= 0.:
    return get_pedal_command(accel, v_ego, personality, hold_fit, style_w)
  if -accel >= DELIVERY_COAST_ACCEL:
    return 0.
  ceiling = get_personality_ceiling(v_ego, personality, style_w)
  return float(np.clip(get_hold_command(v_ego, hold_fit=hold_fit) - get_delivery_pedal_drop(accel, v_ego, hold_fit), 0., ceiling))


def get_delivery_pedal_command(accel: float, v_ego: float, personality=PERSONALITY_STANDARD,
                               hold_fit: bool = False, style_w: float = 0.) -> float:
  """accel request -> pedal fraction. The positive branch is exactly get_pedal_command (the deployed linear law);
  the negative branch is the measured inverse cross-faded with the deployed law over DELIVERY_BLEND_LO_V ..
  DELIVERY_BLEND_HI_V, and exactly the deployed law at/below the low end (review C2/C3). style_w: the launch-style
  ceiling weight (0 = shipped)."""
  if accel >= 0.:
    return get_pedal_command(accel, v_ego, personality, hold_fit, style_w)
  ceiling = get_personality_ceiling(v_ego, personality, style_w)
  w = get_delivery_blend_weight(v_ego)
  if w <= 0.:
    return get_pedal_command(accel, v_ego, personality, hold_fit, style_w)
  highway = get_delivery_pedal_command_highway(accel, v_ego, personality, hold_fit, style_w)
  if w >= 1.:
    return highway
  return float(np.clip((1. - w) * get_pedal_command(accel, v_ego, personality, hold_fit, style_w) + w * highway, 0.,
                       ceiling))


# *** 0047 REVISION 3: one frame of the pedal law as a PURE function of the state it is stepped from ***
def get_law_pedal(gas_last: float, hold_fit: bool, cont_branch: bool, accel: float, accel_raw: float,
                  v_ego: float, personality: int, delivery_on: bool, delivery_ask: float,
                  hand_over: bool, launching: bool, small_falls: bool, map_on: bool = False,
                  cruise_map: bool = False, engine_rpm=None, style_w: float = 0.) -> float:
  """The pedal law's arithmetic for one frame, with NO state of its own: `gas_last` is the carried pedal the frame is
  stepped from, and every former `self.gas` read is that argument.

  This is the exact body of the two live branches of create_gas_command, moved out unchanged so the SAME function can be
  evaluated TWICE per frame in 0047: once with the DEPLOYED hold (hold_fit=False) from the controller's carried deployed
  pedal `_gas_law`, which is the law that makes every decision, and once with the selected hold from the published pedal,
  whose result can only LOWER the published value (published = min(fitted, deployed), written so a NaN falls back to the
  deployed value). With the switch OFF the second evaluation does not happen and the first reproduces the deployed law
  bit for bit - that is what makes OFF byte-identical, and it is proved by replay, not by reading this code.

  cont_branch: the 0037 continuous negative branch (engine braking first, no soft re-entry, no launch rate).
  Otherwise the positive/hold branch: the (opt-in) delivery inverse with its shallow-band fall bound, or the deployed
  linear law, then the 185 hand-over seed and the full rate limiter.
  """
  if cont_branch:
    coast = fca11_cont_coast(v_ego)
    pedal_target = get_hold_command(v_ego, hold_fit=hold_fit) * max(0., 1. - (-accel) / coast) if coast > 1e-3 else 0.
    return rate_limit_pedal_command(pedal_target, gas_last, v_ego, small_falls=small_falls)
  if cruise_map and accel >= 0.:
    # 0063 (cruise delivery lane): the refitted 2-D map + gear term for a positive ask; anchored on THIS evaluation's hold
    # at ask 0, so it meets the unchanged negative branches below exactly there; the deployed law below 8 m/s
    pedal_target = get_cruise_delivery_command(accel, v_ego, personality, hold_fit, engine_rpm, style_w)
  elif map_on and accel >= 0.:
    # 0060: the measured positive-ask inverse, blended to the deployed law below PEDAL_MAP_BLEND_HI_V
    pedal_target = get_pedal_map_command(accel, v_ego, personality, hold_fit, style_w)
  elif delivery_on:
    weight = get_delivery_blend_weight(v_ego)
    ask = accel + weight * (delivery_ask - accel) if accel < 0. else accel
    pedal_target = get_delivery_pedal_command(ask, v_ego, personality, hold_fit, style_w)
    if accel_raw < 0. and weight > 0. and pedal_target > 0.:
      # review C5: bound a shallow-band fall to get_pedal_rate_down(v) (the band test is the RAW ask, Opus re-review N1b)
      pedal_target = max(pedal_target, gas_last - weight * get_pedal_rate_down(v_ego) * DT_CTRL)
  else:
    pedal_target = get_pedal_command(accel, v_ego, personality, hold_fit, style_w)
  # 185 HAND-OVER SEED: on the FIRST active frame of an episode start the ramp at the hold instead of 0. The min() chain
  # keeps it strictly conservative: never above this frame's own law target, never above the launch ceiling.
  gas_seed = gas_last
  if hand_over and not launching:
    gas_seed = min(pedal_target, get_hold_command(v_ego, personality, hold_fit),
                   get_personality_ceiling(v_ego, personality))
  return rate_limit_pedal_command(pedal_target, gas_seed, v_ego, launching,
                                  reentry=accel_raw < OVERSPEED_EXIT_ACCEL, small_falls=small_falls)


# *** pedal fault latch recovery (route 11c forensics, FORK.md #14) ***
# The pedal firmware latches ANY fault (GAS_SENSOR STATE != 0, e.g. 3 = FAULT_SCE from a CAN error frame) and then
# ignores every ENABLE=1 command (passthrough = no openpilot throttle). Only a valid ENABLE=0 / all-zero frame clears it.
# While commanding we therefore spend ONE send slot on a zero frame when the pedal reports a fault. It costs no torque:
# a faulted pedal is already in passthrough. Frame units are the 100 Hz carcontroller frame (DT_CTRL).
# Holdoff: zero frame -> 0x701 with STATE 0 measured 16-26 ms on the road, + <=10 ms until CarState sees it; 60 ms
# bounds re-clearing on stale state to at most one extra clear.
PEDAL_CLEAR_HOLDOFF_FRAMES = 6         # >= 60 ms between clear frames
# Escalation: the clear isn't working -> tell the driver throttle authority is gone (accFaulted -> "Cruise Fault").
PEDAL_FAULT_TIMEOUT_FRAMES = 50        # fault continuously visible while commanding for > 0.5 s
PEDAL_MAX_CLEARS = 8                   # more than this many clears ...
PEDAL_CLEAR_WINDOW_FRAMES = 200        # ... within 2 s

# *** 0037/M5: the coast cliff is a QUANTIZED level, not a timer (review M5) ***
# The continuous negative branch hands the pedal over to the engine brake at need = coast(v). That boundary sits where
# the car spends speed-dependent time, and the plan dithers at 2-4 Hz, so the raw predicate toggled
# "ENABLE=0 pass-through" <-> "live 1-2 count pedal" at the dither rate - the 17c "ENABLE 0/1/0/1 at 100 ms" class,
# relocated from -0.52 to the coast cliff. The hysteresis is sized to the pedal's own quantization, not to a delay:
# create_gas_interceptor_command encodes GAS_COMMAND = gas_amount * 255 (one count = 1/255 of pedal) and enables above
# 0.001, so a target below one count is not representable as a live command - and any live command (even 2 raw counts)
# collapses the measured coast (-1.33 m/s^2) to about -0.05 (route 16a). Entry is therefore "the pedal would be below
# one count", and the release needs TWO counts, one LSB of hysteresis.
PEDAL_WIRE_LSB = 1.0 / 255.0           # one GAS_COMMAND count (gas_amount * 255 in create_gas_interceptor_command)
COAST_ZERO_ENTER_PEDAL = 1.0 * PEDAL_WIRE_LSB   # at/below this the wire cannot carry a live command -> exact zero
COAST_ZERO_EXIT_PEDAL = 2.0 * PEDAL_WIRE_LSB    # one LSB of hysteresis above the entry, so dither cannot cross it


class PedalFaultMonitor:
  """Clear-frame policy + escalation. Owned by CarStateExt (which also reads `escalated` into accFaulted) and stepped
  by GasInterceptorCarController once per controller frame; inert unless the gas interceptor is enabled."""
  def __init__(self):
    self.last_clear_frame: int | None = None
    self.clear_frames: deque[int] = deque()
    self.fault_start_frame: int | None = None
    self.escalated = False

  def reset(self) -> None:
    self.fault_start_frame = None
    self.clear_frames.clear()
    self.escalated = False

  def update(self, frame: int, active: bool, state: int, send_slot: bool, gas: float) -> bool:
    """-> True if this send slot must carry the zero (clear) frame instead of `gas`."""
    if not active:
      # not commanding: the stream is all zero frames, which clear any fault by themselves. Re-arm.
      self.reset()
      return False

    if state == 0:
      self.fault_start_frame = None
    elif self.fault_start_frame is None:
      self.fault_start_frame = frame

    while self.clear_frames and frame - self.clear_frames[0] >= PEDAL_CLEAR_WINDOW_FRAMES:
      self.clear_frames.popleft()

    send_clear = (send_slot and state != 0 and gas > 0. and
                  (self.last_clear_frame is None or frame - self.last_clear_frame >= PEDAL_CLEAR_HOLDOFF_FRAMES))
    if send_clear:
      self.last_clear_frame = frame
      self.clear_frames.append(frame)

    if (self.fault_start_frame is not None and frame - self.fault_start_frame > PEDAL_FAULT_TIMEOUT_FRAMES) or \
       len(self.clear_frames) > PEDAL_MAX_CLEARS:
      self.escalated = True  # held until longitudinal disengages (active -> False)
    return send_clear


class GasInterceptorCarController:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, dbc_names: dict):
    self.CP = CP
    self.CP_SP = CP_SP

    self.gas = 0.
    # 0047 REVISION 3: the DEPLOYED law's pedal, carried in BOTH switch modes. Every decision (coast-zero, over-speed,
    # launch, branch, sub-bite gate, fault-clear schedule) is taken from this value and from latches stepped off it, so
    # with the switch ON it stays the OFF controller's pedal bit for bit; the fitted table only LOWERS `gas` below it.
    self._gas_law = 0.
    # 185 HAND-OVER: was longitudinal active on the previous controller frame? Used to recognise the FIRST active frame
    # of an engagement episode (the hand-over), where the command is seeded at the hold instead of 0.
    self._was_active = False
    # 0039: launch latch. Set while an engaged positive request is a (near)-rest pull-away (see the ramp branch
    # below), cleared as soon as the car is moving above LAUNCH_RAMP_V_MAX or the request is non-positive (a
    # lift/coast), so it only ever selects the fast launch rate from rest and never a rolling re-engagement.
    self.gas_launching = False
    # 17c: over-speed release latch (hysteresis). Set by over_speed_release(), held by over_speed_release_held(),
    # cleared whenever longitudinal is not active.
    self.overspeed_released = False
    # 0037/M5: the coast-handover latch (see PEDAL_WIRE_LSB above): once the continuous law's pedal target falls below
    # one wire count the pedal goes to EXACTLY 0, and it stays there until the target reaches two counts.
    self.coast_zero_latched = False
    # 17c delivery (opt-in, HyundaiPedalDeliveryLaw): the pedal-path ask filter state. Unused (and never advanced)
    # unless CP_SP.pedalDeliveryLaw is set, so the OFF path stays byte-for-byte the deployed one.
    self.delivery_law = bool(getattr(CP_SP, 'pedalDeliveryLaw', False))
    self.delivery_ask = 0.
    # 0047 (HyundaiPedalHoldFit, default OFF): use the MEASURED hold table (HOLD_FIT_*) instead of the deployed one.
    # Read once at build time like the sibling flags, so a toggle takes effect at the NEXT ignition; OFF is byte for byte
    # the deployed law (get_hold_command's default).
    self.hold_fit = bool(getattr(CP_SP, 'pedalHoldFit', False))
    # 0042-Z (HyundaiGasRiseLag, default OFF): rise-only ask-lag state. Unused (and never advanced) unless the param is
    # set, so the OFF path is the deployed one frame for frame.
    self.gas_rise_lag = bool(getattr(CP_SP, 'gasRiseLag', False))
    self.gas_ask = 0.
    self._gas_lagging = False
    # lane LAUNCH (2026-12-07): the launch rise-lag bypass - runtime file flag (default OFF, /data/launch_lag_bypass_on) and its
    # launch latch. Only read where the rise lag runs; absent file = the deployed lag frame for frame.
    self.launch_lag_bypass_enable = LaunchLagBypassEnable()
    self._lag_launch = False
    self._lag_ask_prev = 0.
    # lane FU2 (sign-off 16 SF3): the event log's own state (read only by the log) and its one start line (the flag as read at build).
    self._lag_flag_logged = bool(self.launch_lag_bypass_enable.on())
    self._lag_log_latch = False         # the latch state the last arm/end line reported
    self._lag_log_frame = -10 ** 9      # the frame that line was written on (the rate bound)
    self._lag_log_edges = 0             # latch transitions since that line
    self._lag_log_edge = None           # the latest transition: (frame, v, ask, end reason or None)
    launch_lag_bypass_log("start", on=self._lag_flag_logged, rise_lag=bool(self.gas_rise_lag))
    # lane launch-style (2026-12-21): the car side of the launch-style latch (opendbc .../hyundai/launch_style.py) - its own
    # one-time sample of /data/launch_style_on (default OFF), its own latch + hard timeout, and the launch ceiling weight.
    # OFF: update() is never called and the ceiling weight is 0 on every frame (the shipped ceiling, byte for byte).
    self.launch_style = LaunchStyleCar()
    launch_style_log("start", on=bool(self.launch_style.on))
    self.interceptor_ids = get_interceptor_ids(CP_SP)
    self.interceptor_packer = CANPacker(dbc_names[GAS_INTERCEPTOR_BUS_KEY]) if CP_SP.enableGasInterceptor else None
    self.fca11_brake = Fca11LongBrake(CP, CP_SP, dbc_names)
    # 0060 runtime enable (see PedalMapRuntimeEnable): one read at build, then re-read every 2 s from the frame counter.
    self.pedal_map_enable = PedalMapRuntimeEnable()
    # 0063 (switch /data/cruise_delivery_map, default OFF): the refitted 2-D positive-ask map + gear term. The flag is
    # read once at build time (CP_SP, set from the file at CarParams build: a change takes effect at the NEXT card start);
    # OFF = not one frame of the path below changes.
    self.cruise_map = bool(getattr(CP_SP, 'cruiseDeliveryMap', False))

  def _coast_zero(self, accel: float, v_ego: float) -> bool:
    """0037/M5: True -> the pedal must be at EXACTLY 0 (ENABLE=0 pass-through) because the ask is at/past the coast.

    Same `coast(v)` curve the brake law hands over at (engine braking first), with the crossing made QUANTIZED instead
    of raw: the continuous branch's own target `hold(v)·max(0, 1 − need/coast(v))` is computed here, the latch sets when
    that target would be below one GAS_COMMAND count (not representable as a live command) and releases only at two
    counts - one pedal LSB of hysteresis, sized to the wire, no time delay. Inert on every non-continuous instance, on
    asks >= 0, and when the coast is ~0 (v ~ 0, where the hold band owns the frame).

    0047 REVISION 3: the latch is decided with the DEPLOYED hold in BOTH switch modes. Deciding it with the fitted
    (lower) hold made ON's latch a strict superset of OFF's, and because the over-speed release is only re-evaluated on
    the frames this latch lets through, an ON-only coast-zero frame could hide a release OFF had latched (R1 +32.2 /
    R2 +8.2 LSB). The continuous branch's own TARGET still uses the selected hold - only the latch decision is deployed.
    """
    if not (getattr(self.fca11_brake, "cont_law", False) and self.fca11_brake.enabled) or float(accel) >= 0.0:
      self.coast_zero_latched = False
      return False
    coast = fca11_cont_coast(v_ego)
    if coast <= 1e-3:
      self.coast_zero_latched = False
      return False
    pedal = get_hold_command(v_ego) * max(0.0, 1.0 - (-float(accel)) / coast)
    if self.coast_zero_latched:
      if pedal >= COAST_ZERO_EXIT_PEDAL:
        self.coast_zero_latched = False
    elif pedal <= COAST_ZERO_ENTER_PEDAL:
      self.coast_zero_latched = True
    return self.coast_zero_latched

  def _launch_lag_bypass_log_step(self, frame: int, flag: bool, latch: bool, active, ask: float, CS) -> None:
    """lane FU2 (sign-off 16 SF3): the event log of the launch rise-lag bypass (see LAUNCH_LAG_BYPASS_LOG_EVENT). Called only on a
    frame where the sampled flag or the latch changed, or while a coalesced arm/end line is owed; runs before the caller updates
    _lag_launch / _lag_ask_prev (so the end reason sees the previous frame's ask). Writes only the _lag_log* / _lag_flag_logged
    state, which nothing else reads, and never raises."""
    try:
      if flag != self._lag_flag_logged:
        self._lag_flag_logged = flag
        launch_lag_bypass_log("flag", frame=frame, v=CS.out.vEgo, ask=ask, on=bool(flag))
      if latch != self._lag_launch:
        self._lag_log_edges += 1
        reason = None if latch else launch_lag_bypass_end_reason(flag, bool(active), ask, self._lag_ask_prev, CS.out.vEgo,
                                                                    bool(CS.out.gasPressed), bool(CS.out.brakePressed))
        self._lag_log_edge = (frame, CS.out.vEgo, ask, reason)
      if latch != self._lag_log_latch and frame - self._lag_log_frame >= LAUNCH_LAG_BYPASS_LOG_MIN_FRAMES:
        self._lag_log_latch = latch
        self._lag_log_frame = frame
        edges, self._lag_log_edges = self._lag_log_edges, 0
        f, v, a, reason = self._lag_log_edge
        if latch:
          launch_lag_bypass_log("arm", frame=f, v=v, ask=a, edges=edges)
        else:
          launch_lag_bypass_log("end", frame=f, v=v, ask=a, reason=reason, edges=edges)
    except Exception:
      pass

  def _launch_style_step(self, frame: int, flag: bool, active, personality, drive_mode, CS) -> float:
    """lane launch-style: one car-latch step; returns the ceiling weight. Called only with the file ON at build. Any
    exception turns the feature OFF for this controller (weight 0 = the shipped ceiling) and never raises."""
    ls = self.launch_style
    try:
      w = ls.update(frame, bool(flag), bool(active), int(personality), int(drive_mode or 0), float(CS.out.vEgo),
                    bool(CS.out.gasPressed), bool(CS.out.brakePressed),
                    getattr(CS, 'fca11_wheel_min_kph', None), getattr(CS, 'fca11_wheel_max_kph', None),
                    esp=bool(CS.out.espActive))   # review S1: ESC active = HARD end (a read error -> except below: OFF)
      if ls.events:
        for f, what, reason, v in ls.events:
          launch_style_log(what, frame=f, v=v, reason=reason, arms=ls.arms)
        ls.events.clear()
      return w
    except Exception:
      try:
        ls.on = False
        ls.latch = False
        ls.w = 0.
        launch_style_log("error")
      except Exception:
        pass
      return 0.

  def create_gas_command(self, CC: structs.CarControl, CS, frame: int, now_nanos: int = 0,
                         personality: int = PERSONALITY_STANDARD, drive_mode: int = 0,
                         launch_style: bool = False) -> list[CanData]:
    can_sends: list[CanData] = []
    if not self.CP_SP.enableGasInterceptor:
      return can_sends

    # send exactly zero when not actively controlling: the pedal outputs max(driver, command), and zero + ENABLE=0
    # also clears any latched pedal fault (pedal firmware)
    # (no low-speed cut: a pause/resume engagement may start from a standstill; LOW_SPEED_MAX_GAS limits the launch)
    active = CC.longActive
    # 0060: the measured positive-ask map runs only in the modes it was measured in (unknown/normal/sport;
    # N measured 37 % stronger and keeps the deployed law), never on an inactive frame, and only while the runtime
    # enable says so (build switch or /data/pedal_map_on; the file is re-read every 2 s, not per frame).
    map_on = bool(active and int(drive_mode or 0) in PEDAL_MAP_DRIVE_MODES) and self.pedal_map_enable.update(frame)
    # 0063: the cruise delivery map runs only with its param, on an active frame, in the drive mode it was measured in
    # (NORMAL); the engine rpm for its gear term comes from CarStateExt (TCU_DCT13 Cluster_Engine_RPM, None if absent).
    # It takes precedence over 0060 in get_law_pedal. OFF: cruise_on is False and engine_rpm is never read.
    cruise_on = bool(self.cruise_map and active and int(drive_mode or 0) in CRUISE_MAP_DRIVE_MODES)
    engine_rpm = getattr(CS, 'engine_rpm', None) if cruise_on else None
    # *** 185 HAND-OVER: gas must not dip at the driver -> openpilot hand-over ***
    # Route 185 (deployed build, measured at the 100 Hz pedal frames): the rise limiter below starts every episode from
    # 0 (the command is 0 while inactive), so the FIRST engaged frame commanded gas 0.0-1.9 % while the driver's foot
    # had been holding 6.6 / 9.4 / 12.2 % TPS. The pedal outputs max(driver, command), so the engine throttle physically
    # CLOSED to 0.0 % at each hand-over and took 0.4-0.8 s to come back:
    #   t=9.4 s  20.9 km/h  driver TPS 6.6 %  -> first frame gas 1.9 %, TPS 0.0 %, back to 6.6 % in ~0.6 s
    #   t=31.2 s 32.5 km/h  driver TPS 9.4 %  -> first frame gas 1.1 %, TPS 0.0 %, 11.3 % in ~0.8 s
    #   t=76.5 s 37.2 km/h  driver TPS 12.2 % -> first frame gas 0.0 %, TPS 0.0 %, back to 6.6 % in ~0.4 s
    # with aEgo swings +0.16/-0.29, +0.02/-0.18, +0.58/-0.36 m/s^2: the owner's "throttle blip style surges towards the
    # beginning of the drive". hold_cmd(v) is the physically correct feedforward at that speed (0 standstill, 0.08 at
    # 5-10 m/s, 0.09-0.12 at 12-20 m/s) and the car was ALREADY at that pedal level under his foot, so the dip is an
    # artefact of the 0 start, not of the law. On the first active frame of an episode the command is therefore SEEDED
    # at the hold (see the seed in the law branch below); the seed is min()'d against this frame's own law target and
    # the launch ceiling, so it can never command more than the law already justifies and a lift is never delayed.
    hand_over = active and not self._was_active
    # lane launch-style (2026-12-21): the car latch and its ceiling weight (0 unless /data/launch_style_on was present at
    # this controller's build AND the planner's relayed latch rose). OFF: not evaluated, weight 0.
    style_w = self._launch_style_step(frame, launch_style, active, personality, drive_mode, CS) \
      if self.launch_style.on else 0.
    # 17c delivery (opt-in): advance the pedal-path ask filter on EVERY active frame, ahead of the paths below that
    # can zero or bypass the law (over-speed release, FCA11 brake, cal hold, cam-brake, gas override). It is cleared
    # only by a disengage, so the hand-back from any of those zero states - and from a coast - is filtered as well
    # (review C4.2; it used to be re-armed by every exact-zero command, i.e. exactly never where it mattered).
    # fork (adurham): the delivery law is a MEASURED inverse of the pedal plant, and that plant is the accelerator MAP,
    # which Hyundai changes with the drive mode (ECO dulls it, SPORT sharpens it). The table was fit on route 17c, which
    # ran in NORMAL (CarStateSP.driveMode == 1 for 96% of the engaged frames; the remaining aggressive-personality frames
    # were all disengaged, so the whole fit is NORMAL). Applying it in another mode would command the wrong lift, so the
    # measured law runs ONLY in NORMAL; ECO / SPORT / N and an undecoded mode (0) keep the deployed linear law.
    delivery_on = self.delivery_law and int(drive_mode or 0) == DRIVE_MODE_NORMAL
    if delivery_on:
      self.delivery_ask = filter_delivery_ask(CC.actuators.accel, self.delivery_ask) if active else 0.

    # 0042-Z (HyundaiGasRiseLag, default OFF): the rise-only ask lag, advanced on EVERY active frame and ahead of the
    # paths below that can zero or bypass the law - the same placement as the delivery filter above, so the hand-back
    # from a zero state (over-speed release, FCA11 brake, cal hold, cam brake, coast) is filtered as well.
    # It RE-SEEDS to the current ask whenever longitudinal is inactive, the driver is on the gas or the brake, the car
    # is at a standstill, OR this is the FIRST ACTIVE frame of an episode (`hand_over`). The last one matters: on an
    # inactive frame LongControl outputs 0 on the car, so re-seeding there left the state at 0 and the first active
    # frame was a rise FROM 0 (Opus defect 3: 20 m/s, raw 0.5 -> gas_ask 0.0083). Re-seeding on the first active frame
    # makes rolling re-engagement start at that frame's own ask. The state therefore never carries a stale value into
    # a new episode (the 0040 trim lesson: reset on every episode close and veto).
    # `self._gas_lagging` = this frame's ask is actually held back by the filter (a rise). It is DIAGNOSTIC: the pedal
    # limiter's small-fall walk is gated on the SWITCH, not on this flag (Opus re-review N2 - a lagging frame can still
    # carry a falling pedal target, and the walk would then hold the lift back).
    # OFF = `ask` is the raw planner ask and not one frame of the path below changes.
    ask_raw = float(CC.actuators.accel)
    if self.gas_rise_lag:
      lag_reset = (not active) or hand_over or bool(CS.out.gasPressed) or bool(CS.out.brakePressed) \
                  or CS.out.vEgo <= GAS_RISE_LAG_RESET_V
      # lane LAUNCH (2026-12-07): launch rise-lag bypass (file switch, default OFF): from a launch at rest the lag is re-seeded to
      # the planner's own ask (no lag) until LAUNCH_LAG_BYPASS_V_MAX, ask <= 0, a one-frame fall > LAUNCH_LAG_BYPASS_FALL_EPS, a
      # pedal or long off (launch_lag_bypass_latch; a slow ease does not end it). Off = this line changes nothing.
      lag_flag = self.launch_lag_bypass_enable.update(frame)
      # lane launch-style: the bypass is ALSO armed by the launch-style car latch (same rules from there on: armed at
      # v <= 0.2 with a positive ask, ended by a one-frame fall, ask <= 0, 6 m/s, a pedal, long off, or the latch ending).
      # Style latch False (always, with /data/launch_style_on absent) = row 173's own flag exactly.
      lag_flag = lag_flag or bool(self.launch_style.latch)
      lag_launch = launch_lag_bypass_latch(self._lag_launch, lag_flag, bool(active), ask_raw, self._lag_ask_prev, CS.out.vEgo,
                                           bool(CS.out.gasPressed), bool(CS.out.brakePressed))
      # lane FU2 (sign-off 16 SF3): the event log - three compares per frame; the logger runs only on a change (or while a coalesced
      # line is owed), reads the values above and never raises. Nothing below reads its state.
      if lag_flag != self._lag_flag_logged or lag_launch != self._lag_launch or lag_launch != self._lag_log_latch:
        self._launch_lag_bypass_log_step(frame, lag_flag, lag_launch, active, ask_raw, CS)
      self._lag_launch = lag_launch
      self._lag_ask_prev = ask_raw
      lag_reset = lag_reset or self._lag_launch
      self._gas_lagging = bool(active) and not lag_reset and ask_raw > self.gas_ask
      self.gas_ask = filter_gas_rise(ask_raw, self.gas_ask, DT_CTRL, GAS_RISE_LAG_TAU_S, reset=lag_reset)
    else:
      self._gas_lagging = False
      self.gas_ask = ask_raw
    ask = self.gas_ask

    # fork: FCA11 long braking (HyundaiFca11Brake, default OFF). Decides FIRST: while it is braking, the pedal
    # command is hard-zeroed this frame (gas and brake are never commanded together) and the pedal stream keeps
    # flowing (zero frames), which also keeps the pedal fault-clear path alive.
    # Freshness reference for the mirrored camera frame: the same now_nanos CarInterface.apply received (replay-safe).
    CS.fca11_now_nanos = now_nanos
    # 0030 (D2-iii): feed the pandad echo of our own 0x38D frames (collected in CarInterface.update) so the class can
    # confirm the passive close frame was ACCEPTED (the clean hand-back); a refused close frame is re-owed.
    # 0053: the camera hand-back ingests this tick's camera 0x38D frames FIRST, so the echo judgement below (refusal
    # streak, probation, divergence guard) sees the camera state the panda had when it judged our frames.
    self.fca11_brake.ingest_camera(CS, frame)
    self.fca11_brake.observe_echo(getattr(CS, "fca11_echoes", None))
    # 0034: STEERING-WHEEL consent. The CarState phase recognised a double-press on this frame's cruise
    # buttons and (if it was a consent gesture for the rep parked on a PREVIOUS frame) dropped its taps
    # from CS.buttonEvents. Register this brake so CarState can read the pending rep, consume the verdict,
    # and let the sequencer write the SAME consent.json the mici UI writes -- consumed by the tick below
    # (<= 1 send slot, ~20 ms), under the identical freshness/binding/re-verify rules as a touch tap.
    if hasattr(CS, "register_wheel_brake") and self.fca11_brake.cal_seq is not None:
      CS.register_wheel_brake(self.fca11_brake)
      wheel = CS.consume_wheel_consent()
      if wheel is not None:
        self.fca11_brake.cal_seq.wheel_gesture(wheel, frame)
    brake_sends = self.fca11_brake.update(CC, CS, frame, personality)
    # 0030 (D1-b): publish the FCA11-long loss so the CarState side can surface it (CarStateSP.fca11Unavailable);
    # 0053: that PERMANENT alert is the pedal-fault latch / refusal wall only. The camera hand-back is the TRANSIENT
    # fca11CameraBraking, and a Python<->panda disagreement is fca11Divergence.
    CS.fca11_unavailable = bool(self.fca11_brake.fca11_unavailable)
    CS.fca11_cut_source = int(self.fca11_brake.fca11_cut_source)   # 0044: the SOURCE bitfield behind it (qlog only)
    CS.fca11_latch_reason = int(self.fca11_brake.fca11_latch_reason)   # L5 C: which branch raised it (qlog only)
    CS.fca11_latch_detail = int(self.fca11_brake.fca11_latch_detail)   # L5 C: the frame data behind it (qlog only)
    CS.fca11_camera_braking = bool(self.fca11_brake.camera_braking_alert)
    CS.fca11_divergence = bool(self.fca11_brake.fca11_divergence)
    # 0074 v2 (D5): braking withheld under the driver's light throttle within the last 0.5 s - the driver cue
    CS.fca11_driver_throttle = bool(self.fca11_brake.dt.cue_at(frame))
    # 0040: publish the three FCA11 braking alerts (read by CarStateExt -> CarStateSP, then car_specific.py -> events.py).
    CS.fca11_supervise_stop = bool(self.fca11_brake.supervise_stop)
    CS.fca11_stop_complete = bool(self.fca11_brake.stop_complete)
    CS.fca11_brake_now = bool(self.fca11_brake.brake_now)
    # 0043-CD: publish the standstill hold countdown (0 none / 1 soft / 2 loud / 3 final / 4 expired). A pure observer
    # of the SENT level - it never changes a byte on the wire; CarStateExt copies it into CarStateSP.holdNag and
    # car_specific.py raises the four alerts (and, at 4, the LONGITUDINAL disengage - lateral (MADS) stays engaged by
    # design). 0 on every frame of a drive whose holds are
    # shorter than FCA11_HOLD_NAG_SOFT_FRAMES (60 s).
    CS.fca11_hold_nag = int(self.fca11_brake.hold_nag)
    # 0029 CAL: publish the cal-hold state for this frame (read by CarStateExt.gasPressed on the NEXT
    # CarState update -- a <= 10 ms / 1-frame lag, documented in DESIGN.md). The owner's foot must be
    # off the pedal for a cal hold to be active (the production pedal-clear window), so this can only
    # ever LOWER gasPressed toward the truth = 0.
    CS.fca11_cal_active = bool(self.fca11_brake._cal_active)
    # 17c FEEDBACK: the transient driver-mark confirmation (0 none / 1 "marked GOOD" / 2 "marked BAD") armed by
    # Fca11LongBrake.on_driver_mark for 2 s. Same 1-frame pattern as the flags above: CarStateExt copies it into
    # CarStateSP.driverMark on the NEXT frame and car_specific.py raises the alert. 0 on every frame of a drive in
    # which the driver never marked anything.
    CS.fca11_mark = self.fca11_brake.mark_alert_code(frame)

    # jerk-limited upward from the last computed command. The command is 0 while inactive, so the FIRST active frame
    # of an episode has nothing to ramp from - and ramping from 0 physically closed the engine throttle at every
    # driver -> openpilot hand-over (route 185: TPS 6.6/9.4/12.2 % -> 0.0 % on the first commanded frame, 0.4-0.8 s to
    # recover; see the hand-over note above). The first active frame is therefore SEEDED at hold_cmd(v) - min()'d
    # against that frame's law target and the launch ceiling, so it never exceeds what the law already asked for and a
    # lift is never delayed - and the rise limiter then carries on from there. A clear frame below does not reset it:
    # the pedal resumes the command right after a ~20 ms fault blip.
    # While the FCA11 brake is active the pedal command is EXACTLY zero for this frame (hard zero, not the law's
    # zero: the law would still add the hold feedforward at speed).
    # 0029 CAL: while a scripted CAL hold is active the pedal is ALSO forced to 0, for the same reason (gas and
    # brake are never commanded together). This is REQUIRED, not cosmetic: the cal brake is exogenous to the
    # planner, so the planner sees the car slowing and asks for gas; a commanded gas press would set gas_pressed
    # and the panda's driver-cut latch would cut the very episode we are measuring. Forcing the pedal to 0
    # replicates the production condition (when the planner asks brake it never gases) and can only REDUCE
    # actuation. Inert when cal mode is off (`_cal_active` is False).
    # 0053: while the CAMERA is braking (cam_brake), openpilot never throttles against it: the pedal command is forced to
    # exactly 0 (the panda refuses any non-zero GAS_COMMAND then too). The zero stream keeps flowing (fault-clear path).
    # 0037: ENGINE BRAKING FIRST on the continuous path. `cont_coast` is True when the planner's own ask is a decel the
    # measured coast at this speed already delivers: the pedal then goes to EXACTLY 0 (ENABLE=0, pass-through) instead of
    # holding the car's speed on hold_cmd(v). It is the same coast(v) curve the brake law hands over at, so gas and brake
    # meet at one point (DESIGN.md lane-E §3). False on every non-continuous instance and every ask >= 0.
    # 0038-excl (lane F): the brake's own forced zero is the PANDA'S OWN WINDOW, mirrored off the wire - a non-zero
    # GAS_COMMAND is refused for 100 ms after any actuating 0x38D, so the pedal is commanded to exactly 0 for exactly
    # that window and no frame is ever stripped. A sub-bite level (1-3 LSB) never arms the window because it is never
    # SENT alongside throttle (Fca11LongBrake.sub_bite_gate), so a vision phantom still does not cut the throttle.
    # See Fca11LongBrake.gas_hold.
    # M5: the coast cliff is a QUANTIZED level, not a timer - see _coast_zero().
    # 0047 REVISION 3: THE LADDER DECIDES, THE LAW RUNS SEPARATELY. Every latch update and branch choice below is the
    # deployed one and is stepped off the DEPLOYED law's pedal (`_gas_law`, carried in BOTH modes): the coast-zero latch
    # (deployed hold), the over-speed and launch latches, and the branch selector. The ladder only records which branch
    # this frame takes (`law`); the pedal arithmetic is get_law_pedal() further down, evaluated once for the deployed law
    # (whose result the sub-bite gate and the fault-clear schedule use) and, with the switch ON, once for the fitted one.
    law = None
    accel_raw = CC.actuators.accel
    accel = ask
    coast_zero = bool(active) and self._coast_zero(accel_raw, CS.out.vEgo)
    # L5 A (2026-12-12, UNCONDITIONAL): the ACTUATOR GATE. While FCA11 braking is unavailable (fca11_unavailable, the
    # latch set above in update()) openpilot has no brakes, so it must not throttle either: the pedal command is
    # held at exactly 0 (pass-through, the driver's own pedal) on this very frame, before selfdrived's interlock
    # (car_specific.py) has dropped longitudinal - not only through the engagement state machine. The panda's own cut
    # never refuses GAS_COMMAND (compiled-libsafety probe: 20/20 non-zero GAS_COMMAND accepted while latched), so this
    # is the only throttle gate. The zero stream keeps flowing (fault-clear path).
    fca11_latched = bool(self.fca11_brake.fca11_unavailable)
    if self.fca11_brake.cam_brake or coast_zero or fca11_latched:
      self.gas_launching = False
    elif active and not self.fca11_brake.gas_hold and not self.fca11_brake._cal_active:
      # 0042-Z: the pedal law below consumes the (optionally) lagged ask; ALL THREE latch decisions (over-speed release
      # entry + hold, launch latch, soft re-entry) stay on the RAW plan ask so their meaning cannot change when the lag
      # is on (Opus defect 2: the over-speed pair had been left on the lagged ask, so above a real set speed ON
      # released for 150 frames where OFF released for 0 - the lagged ask never reached OVERSPEED_EXIT_ACCEL).
      # over-speed release (route 16a): above a REAL set speed with a <= 0 plan ask the pedal goes to EXACTLY zero
      # (all-zero ENABLE=0 frame, pass-through) so the car coasts on engine braking instead of holding speed on
      # hold_cmd. Every other case falls through to the unchanged law below.
      # 17c: the release LATCHES (hysteresis): entry is the unchanged over_speed_release(), and once fired it holds the
      # exact zero until vEgo is back down at set + OVERSPEED_REARM_MARGIN or the plan asks >= OVERSPEED_EXIT_ACCEL.
      self.overspeed_released = (over_speed_release(active, accel_raw, CS.out.vEgo, CS.out.vCruise) or
                                 (self.overspeed_released and
                                  over_speed_release_held(active, accel_raw, CS.out.vEgo, CS.out.vCruise)))
      if self.overspeed_released:
        self.gas_launching = False
      elif self.fca11_brake.cont_law and accel_raw < 0.:
        # 0037: the continuous negative branch. One straight line in the ASK domain from hold_cmd(v) at ask 0 to EXACTLY
        # 0 at ask = -coast(v), then 0 for every deeper ask: engine braking modulated, then the true coast, then the brake
        # law (which leaves 0 on the same curve). It replaces the deployed/delivery pair on this path - and with it the
        # delivery law's plateau floor and its hard 0 at |ask| >= 0.52 (DELIVERY_COAST_ACCEL), the only step in the gas
        # law (DESIGN.md §1). The rise/fall limiter is the SAME one (a fall inside 8 LSB is walked at PEDAL_JERK_DOWN).
        # 0042-Z: the BRANCH TEST is the RAW ask. With the lagged ask, a sign crossing (raw >= 0, lagged still < 0) took
        # this branch on ON and the positive/hold branch on OFF, and this branch has no soft re-entry, so ON came back
        # onto the gas FASTER than OFF - +21.7 LSB above OFF for ~100 frames at 22 m/s (Opus re-review N1a). The LAW
        # below still consumes the lagged ask; only the selector is raw.
        # 0039: the launch latch is not armed here (an engaged decel is not a pull-away).
        self.gas_launching = False
        law = "cont"
      else:
        # 0039: a launch is an engaged positive request while the car is still at (near) rest. Latch it over the first
        # few metres so the fast launch rate is held until the car is clearly moving, then hand back to the jerk rate
        # (above LAUNCH_RAMP_V_MAX the two branches are the same function anyway). Cleared on any non-positive request
        # or once vEgo exceeds LAUNCH_RAMP_V_MAX, so a rolling re-engagement at 11-19 m/s can never set it.
        if accel_raw > 0. and CS.out.vEgo <= LAUNCH_RAMP_V_MAX:
          self.gas_launching = True
        elif accel_raw <= 0. or CS.out.vEgo > LAUNCH_RAMP_V_MAX:
          self.gas_launching = False
        # 17c: soft recovery up to the hold for a non-deliberate ask (< OVERSPEED_EXIT_ACCEL); a deliberate ask keeps
        # the unchanged jerk-rate response (lead pulling away, merge). rate_limit_pedal_command gates it off below
        # PEDAL_REENTRY_V_MIN and while launching.
        # 17c delivery (opt-in): the negative branch of the law is the measured inverse (cross-faded with the deployed
        # law below 20 m/s, exactly the deployed law below 16 m/s), and its ask is the FILTERED one (deeper asks still
        # land on the same frame; the filter only slows the return toward 0 and the hand-back from a coast/brake
        # episode). Both are faded by the same weight as the law, so below 16 m/s the pedal path is the deployed one
        # INCLUDING its ask and its fall behaviour (except the small-fall walking, which is applied after this branch).
        # Positive asks - including exactly 0 - keep the RAW plan value, so that branch stays bit-identical to the
        # deployed law too. The target itself is computed in get_law_pedal (see the delivery/linear branch there).
        law = "pos"
    elif self.fca11_brake.gas_hold or self.fca11_brake._cal_active:
      self.gas_launching = False
    else:
      self.gas_launching = False
    # The DEPLOYED law, stepped from its own carried pedal in BOTH modes. With the switch OFF this IS the published
    # pedal, and the fitted evaluation below does not happen (OFF is the deployed law bit for bit).
    if law is None:
      self._gas_law = 0.
      self.gas = 0.
    else:
      # lane launch-style: style_w (0 unless the car latch holds or is blending out) raises the STANDARD launch ceiling in
      # BOTH evaluations, so the fitted one cannot clip the deployed one back to the shipped ceiling.
      self._gas_law = get_law_pedal(self._gas_law, False, law == "cont", accel, accel_raw, CS.out.vEgo, personality,
                                    delivery_on, self.delivery_ask, hand_over, self.gas_launching,
                                    small_falls=not self.gas_rise_lag, map_on=map_on,
                                    cruise_map=cruise_on, engine_rpm=engine_rpm, style_w=style_w)
      if self.hold_fit and not (map_on and CS.out.vEgo >= PEDAL_MAP_BLEND_HI_V):
        # 0047: the fitted table only LOWERS the published pedal. Written as `fit if fit < deployed else deployed` so a
        # NaN (a broken table) falls back to the deployed value instead of NaN-ing onto the wire.
        fit = get_law_pedal(self.gas, True, law == "cont", accel, accel_raw, CS.out.vEgo, personality,
                            delivery_on, self.delivery_ask, hand_over, self.gas_launching,
                            small_falls=not self.gas_rise_lag, map_on=map_on,
                            cruise_map=cruise_on, engine_rpm=engine_rpm, style_w=style_w)
        self.gas = fit if fit < self._gas_law else self._gas_law
      else:
        self.gas = self._gas_law
    if not active:
      self.overspeed_released = False
      # 17c delivery (opt-in): clear the pedal-path ask filter ONLY here - a disengage / new episode. It is
      # deliberately NOT cleared when the command happens to be 0 (over-speed release, FCA11 brake, cal hold,
      # cam-brake, deep-ask coast): those frames advance the filter above, and re-arming it there was the second hole
      # review C4 found (the coast -> live hand-back is exactly the transition that snaps the throttle).
      self.delivery_ask = 0.
      # 0042-Z: the rise-lag state needs no separate clear - it is re-seeded to the current ask on EVERY inactive frame
      # by the advance block above, which is strictly stronger than clearing it here.

    # 50 Hz; the pedal only accepts frames whose counter is exactly previous + 1
    send_slot = frame % 2 == 0
    # pedal reports a latched fault while we command -> this slot carries the clear (zero) frame instead
    # (counter stays continuous: the clear frame simply occupies the slot)
    # 0047 REVISION 3: the schedule is keyed on the DEPLOYED pedal in both modes. Its only `gas` use is `gas > 0`, and
    # in ON mode the published pedal is never above the deployed one, so this keeps the clear-frame timing identical
    # between the modes while never sending a clear frame the published pedal would not have sent anyway.
    clear = CS.pedal_fault_monitor.update(frame, active, CS.interceptor_state, send_slot, self._gas_law)
    if send_slot:
      can_sends.append(create_gas_interceptor_command(self.interceptor_packer, 0. if clear else self.gas, frame // 2,
                                                     self.interceptor_ids.command_msg))
      self.fca11_brake.dt.note_pedal(frame, 0. if clear else self.gas)   # 0074 (F3): what our pedal frame carried

    # 0038-excl (lane F): a SUB-BITE brake frame is never offered alongside throttle. The pedal frame above is what the
    # panda judges first, so the value it will carry is already known here: if this slot commands gas and the brake
    # frame is below the measured bite (1-3 LSB), that frame goes out as the PASSIVE shape instead, which does not arm
    # the panda's 100 ms throttle exclusion at all. With the pedal at exactly 0 (a coast) nothing is substituted.
    # 0047 REVISION 3: the gate is keyed on the DEPLOYED pedal in both modes. A 1-3 LSB frame is only SENT (and only
    # arms the panda's 110 ms throttle window) when the deployed pedal is exactly 0 - and in ON mode published <=
    # deployed, so that also means published == 0. This is what makes ON's brake frames byte-identical to OFF's: keyed
    # on its own pedal, ON could send a sub-bite frame OFF withheld (R4 +11.2 LSB through the skipped release update).
    brake_sends = self.fca11_brake.sub_bite_gate(brake_sends, CS, frame,
                                                 0. if (clear or not send_slot) else self._gas_law)
    can_sends.extend(brake_sends)
    # 185 HAND-OVER: remember whether this frame was active, so the NEXT frame can tell an engagement's first frame.
    # Set on every call (including the inactive frames that reset the episode), after all command paths above.
    self._was_active = active
    return can_sends

  def fca11_post_send(self) -> None:
    """0045 FCA11 Shadow: compute + log V3 for the frame create_gas_command just returned. Called by the superproject
    card.py AFTER sendcan is published (so V3 can never delay or alter the OLD-LAW frame on the wire). No-op unless
    Shadow; never raises (Fca11LongBrake.v3_post_send catches + logs every V3 failure)."""
    self.fca11_brake.v3_post_send()

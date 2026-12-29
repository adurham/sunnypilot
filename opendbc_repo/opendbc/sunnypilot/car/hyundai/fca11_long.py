"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Fork: FCA11 longitudinal BRAKING for Hyundai non-SCC ICE cars on the gas interceptor
(param ``HyundaiFca11Brake``, default OFF, ``CP_SP.fca11Brake``). NOT A TEST MODE: this is the
production feature built on the on-car-proven FCA11 path (roll-20261005T232357Z).

Actuator facts this is built on (measured on the car, ~31 km/h, 0.6 s pulses):
  - variant B frames (CF_VSM_Warn=3, FCA_CmdAct=1, CF_VSM_DecCmdAct=0, CR_VSM_DecCmd=g*100,
    CF_VSM_Prefill=1) make the ESC brake: 0.74 / 1.28 / 2.03 m/s^2 extra decel for 0.10 / 0.20 /
    0.30 g, ~2/3 of the command, linear.
  - no response below ~8-10 km/h and at standstill; FCA_ACK rises during braking; the dash shows a
    collision-braking notification with no chime.

Design (see car-features/fca11-long-integration.md for the full picture):
  - the PLANNER asks for accel as usual; the continuous law (0037, FCA11_CONT_* below) turns the part
    of the ask that engine braking cannot deliver into ONE brake level. There is one law and nothing
    selects it (0090). While a level is on the wire and the window is open the pedal command is
    hard-zeroed for that frame (gas and brake are never commanded together) and one FCA11 mirror
    frame goes out at the camera's own rate;
  - the frame MIRRORS the freshest bus-2 camera 0x38D (zero-gap takeover) and overrides ONLY the
    brake fields: CR_VSM_DecCmd, CF_VSM_Prefill, CF_VSM_Warn (3), FCA_CmdAct, CF_VSM_DecCmdAct
    (0), the alive counter (+1, continuing the camera's sequence) and the CRC8-J1850 checksum;
  - panda (bit 256, patch 0014) independently polices every frame: controls_allowed AND
    heartbeat_engaged, gear D, no pedal, fresh inputs, every wheel above 9 km/h, DecCmd <= 0.30 g,
    rate-limited growth (every (re)opened episode restarts at +RATE_STEP), and an immediate camera
    hand-back. There is NO actuation-duration budget and NO cooldown (0035): a brake runs until the
    planner releases it or a gate (floor, driver, camera, stale) ends it. Nothing here can make the
    car brake if the panda rules say no;
  - personality is a GAIN on the demand (fca11_cont_gain), not a cap: every personality has the same
    30-step (0.30 g) ceiling;
  - no auto-resume after a CUT (driver brake/gas, gear != D, pedal fault, camera request): braking
    stays off until the next deliberate pause/resume engagement, per the owner's model.
  - G7 (N1): on every braking true -> false transition ONE passive mirror frame goes out - all brake
    fields 0, Warn 0, the camera's own idle shape: the clean hand-back that ends the episode at the
    panda (an accepted passive frame drops the panda's rate-limit reference to 0, so the next episode
    restarts its onset ramp). 0035 deleted the 2.5 s budget / 3 s cooldown mirror that used to live
    here, together with the budget-edge stop-commanding it drove.
  - G8 (R7 frame contract): the mirror is made a strict subset of what the panda accepts, frame by frame.
    (R7-A) the rate-limit reference (``_dec_last_sent``) advances only on frames actually SENT: the panda
    allows +RATE_STEP over the last ACCEPTED frame, and we only send on the 50 Hz slot, so advancing the
    reference on every 100 Hz frame stepped the sent ramp +8 (twice the allowed rate) and the panda refused
    every actuating frame after the first. (R7-D) the longActive-off exit owes the passive frame too, so a
    mid-episode longActive drop still hands back cleanly.

Byte layout (hyundai_can.dbc BO_ 909 FCA11, Intel/LSB-first start bits):
  CF_VSM_Prefill (0,1), CF_VSM_HBACmd (1,2), CF_VSM_Warn (3,2), CF_VSM_BeltCmd (5,3),
  CR_VSM_DecCmd (8,8), PAINT1_Status (16,2), FCA_Status (18,2), FCA_CmdAct (20,1),
  FCA_StopReq (21,1), FCA_DrvSetStatus (22,3), CF_VSM_DecCmdAct (31,1), FCA_Failinfo (32,3),
  CR_FCA_Alive (35,4), FCA_RelativeVelocity (39,9), FCA_TimetoCollision (48,8),
  CR_FCA_ChkSum (56,8).
"""
import os
import math
import time
from collections import deque
from dataclasses import dataclass

from opendbc.car import structs
from opendbc.car.carlog import carlog
from opendbc.car.hyundai.hyundaican import hyundai_checksum
from opendbc.car.can_definitions import CanData
from opendbc.sunnypilot.car.hyundai.stop_firmup import fca11_stop_firmup   # 0082: a firm level before the wheels stop
from opendbc.sunnypilot.car.hyundai.values import (HYUNDAI_FCA11_LONG_MAX_DEC, HYUNDAI_FCA11_LONG_RATE_STEP,
                                                   HYUNDAI_FCA11_PEDAL_STATE_OK, HYUNDAI_FCA11_CAM_BRAKE_MASK,
                                                   HYUNDAI_FCA11_CAM_WARN_MASK, HYUNDAI_FCA11_CAM_QUIET_FRAMES,
                                                   HYUNDAI_FCA11_PEDAL_FAULT_GRACE_US, HYUNDAI_FCA11_PEDAL_FAULT_FRAMES,
                                                   HYUNDAI_FCA11_PEDAL_GUARD_GRACE, HYUNDAI_FCA11_PEDAL_GUARD_FRAMES,
                                                   HYUNDAI_FCA11_PEDAL_GUARD_MASK)

FCA11_ADDR = 0x38D
FCA11_CAM_BUS = 2

# *** G7 (N1): passive release frame ***
# On every braking true -> false edge ONE passive 0x38D goes out (the camera's idle shape). It is the clean
# hand-back, and an ACCEPTED passive frame drops the panda's rate-limit reference to 0 (safety/modes/hyundai.h,
# the 0035 onset rule), so the next episode restarts at +RATE_STEP - exactly what this layer does too
# (`_dec_last_sent` resets on release). 0035: there is NO actuation-duration budget / cooldown any more, in the
# panda or here, so nothing in this module may end a brake or hold one off on a clock.

# *** 0038: driver GAS = per-frame suppression + a short hold-off, NOT a latch ***
# Owner requirement: hitting the gas to escape an over-brake must override the CURRENT frame (human wins) but must
# NEVER lock out FUTURE braking events. Before 0038 a gas press latched the driver cut, cleared only by a deliberate
# disengage+re-engage, so the next stop after a gas escape was unbraked. Gas is now removed from the driver latch
# (which keeps brake / gear != D only) and enforced per-frame, exactly like the panda (safety/modes/hyundai.h):
#   * while gasPressed -> fca11_ok is False, so the episode releases and the passive (all-zero) frame goes out;
#   * for GAS_HOLDOFF_FRAMES after the pedal releases, fca11_ok stays False (a plain elapsed-frame hold-off, no edge
#     needed to clear it), so a 1-2 Hz brake/gas fight cannot start. A NEW, distinct brake request after the hold-off
#     is served normally, first frame at the onset floor then ramping.
# Frames are the car layer's clock (controller frames are 100 Hz): 50 frames = 0.5 s, matching the panda's
# HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US. Must stay equal (a unit test pins both).
GAS_HOLDOFF_FRAMES = 50
GAS_HOLDOFF_S = GAS_HOLDOFF_FRAMES / 100.0

# 0040: the planner-side speed floor is DELETED. It was 12 km/h, chosen to stay 3 km/h above the panda's (now also
# deleted) 9 km/h backstop. Both floors were OUR assumption that the ESC is inert below ~8-10 km/h - a belief never
# tested, because OUR floor stopped us from ever asking below 12.7 km/h. The owner's directive: treat FCA11 as a real
# brake system, command through zero, and LOG what the ESC does. There is therefore NO speed gate here any more, and no
# hold cap: below STOP_KPH the planner's standstill request keeps being commanded.
#
# The old "FCA11: Take Over Below 12 km/h" alert is now FALSE and is DELETED (see the superproject events.py /
# car_specific.py for its removal). It is replaced by the three owner-approved alerts below.
#
# steady YELLOW "supervise stop": a stop is requested (we are braking) and the car is slow. Warning only.
FCA11_SUPERVISE_KPH = 15.
# steady YELLOW "stop complete - hold brake pedal": at/near a full stop while we keep holding. An explicit HAND-OFF,
# NOT a cap - the command keeps flowing. "standstill" is CarState.standstill (all wheels <= 0.375 km/h).
# RED persistent "BRAKE NOW": the ESC is not doing what we asked, or the hold was lost. Two triggers, both measured:
#   * ESC non-response: delivered aEgo < FCA11_NORESPONSE_FACTOR x expected for FCA11_NORESPONSE_MS while commanding
#     >= FCA11_NORESPONSE_MIN_LSB. aEgo is CS.out.aEgo (m/s^2, measured). expected = dec_cmd * 0.01 g * FCA11_BRAKE_GAIN.
#   * hold lost: v > FCA11_HOLD_LOST_KPH with no gas while we were commanding a stop.
# Clears ONLY on driver brake. There is deliberately NO hold-duration alert.
FCA11_NORESPONSE_FACTOR = 0.4
FCA11_NORESPONSE_MS = 500.
FCA11_NORESPONSE_MIN_LSB = 8
FCA11_HOLD_LOST_KPH = 2.
FCA11_STOP_KPH = 0.5  # the "at/near a full stop" band (stop-complete alert), matching the planner's stop semantics
# 0041 (SHIP-BLOCKER gating fix): no_response is only meaningful on a REAL, SUSTAINED, MOVING brake. A car
# HELD AT STANDSTILL has aEgo ~ 0, so the raw aEgo test tripped at every red light; a standstill hold is
# hold_lost's job, not no_response's. So no_response runs ONLY while the car is moving above this, with a
# real command (>= MIN_LSB) that has been held for the ESC lag (dead 0.14 + 2*tau 0.24 = 0.62 s) before the
# 500 ms measurement timer may start. The command-stable gate resets whenever the command drops below 8 LSB.
FCA11_NORESPONSE_MIN_KPH = 5.0
FCA11_NORESPONSE_CMD_STABLE_S = 0.62
# 0041 (latching): brake_now is still PERSISTENT (it survives frame-to-frame), but it SELF-HEALS once both
# trigger conditions have been continuously false for this long, so a transient can never latch the red
# alert on for a whole drive. (It also clears immediately on driver brake / disengage / gear != D / gas.)
FCA11_BRAKE_NOW_CLEAR_S = 2.0

# *** 0042 (B): echo-based refusal surfacing ***
# The panda's fail-closed cut latches (hyundai_fca11_long_cut / driver_cut) can refuse a SUSTAINED wall of our
# actuating frames for the rest of an ignition, and that failure was otherwise SILENT (route 156: 3143/3143 actuating
# frames refused, no driver alert). The car layer sees the pandad echo of every 0x38D it sends (src 128 = accepted by
# the TX hook, src 192 = REJECTED). Count CONSECUTIVE refused ACTUATING echoes while braking; a streak this long
# (~3 x the 20 ms 50 Hz send slot = ~60 ms) is a wall, not a transient, and sets the surfaced _refused_cut. An
# ACCEPTED actuating echo (src 128) means the wall is gone: reset + self-heal. No send suppression rides on this -
# refused frames never reach the car, so keeping our sends live keeps the ground truth flowing with zero deadlock.
FCA11_REFUSED_STREAK_CUT = 3

# *** 0044: the SURFACED cut SOURCE ***
# fca11Unavailable answers "is FCA11-long dead for this ignition"; it does NOT answer "why". On route 1a0
# (2026-11-09) the whole 20.7 min drive sat behind that flag with no qlog-only way to tell the panda's PEDAL-fault
# latch from the echo-confirmed REFUSAL wall - the answer needed the rlog and a safety replay. This bitfield is
# published as CarStateSP.fca11CutSource at the SAME write site as fca11Unavailable (see update()), so the next
# occurrence is answerable from a qlog alone. Observability ONLY: it gates no send and changes no byte on the wire.
FCA11_CUT_SOURCE_NONE = 0      # not unavailable
FCA11_CUT_SOURCE_PEDAL = 1     # the pedal-fault latch (_pedal_cut): pedal STATE not in {0,4,5}
FCA11_CUT_SOURCE_REFUSED = 2   # the echo-confirmed refusal wall (_refused_cut)
FCA11_CUT_SOURCE_DIVERGED = 4  # 0083: the 0053 divergence latch (_div_latched): no 0x38D of ours until the next ignition

# *** L5 C (2026-12-12): the LATCH REASON (observability only) ***
# fca11CutSource says which SOURCE holds the latch now; this says which BRANCH raised it and with what frame data, so a
# qlog alone answers "why did it latch" (route d7 needed the rlog: one STATE-3 0x701 frame at 31:27.105 in Park).
# Published as CarStateSP.fca11LatchReason / fca11LatchDetail, written at the raise / clear EDGES only (it keeps its
# value in between, so the qlog's 0.1 Hz sampling still sees it), and logged once per edge (carlog -> cloudlog). It
# gates no send and changes no byte on the wire. The braking alerts that are NOT this latch (brakeNow: ESC
# non-response; fca11Divergence: a Python <-> panda disagreement) keep their own flags and never set a reason here
# (0083: except the disagreement that latches for the ignition, which IS this latch now: reason 6).
FCA11_LATCH_REASON_NONE = 0
FCA11_LATCH_REASON_PEDAL = 1           # pedal STATE fault, the deployed any-frame rule. detail = STATE << 8 | fault frames
FCA11_LATCH_REASON_PEDAL_GUARDED = 2   # pedal STATE fault through a 0045 guard. detail = STATE << 8 | trailing run
FCA11_LATCH_REASON_REFUSED = 3         # echo-confirmed refusal wall. detail = consecutive refused actuating echoes
FCA11_LATCH_REASON_PROBATION = 4       # 0053 probation: cumulative refusals after a resume. detail = refused count
FCA11_LATCH_REASON_RESTORED = 5        # re-raised in a card restarted inside the session. detail = the stored cut source
FCA11_LATCH_REASON_DIVERGED = 6        # 0083: the 0053 divergence guard latched. detail = its events this ignition
FCA11_LATCH_REASON_CAMERA = 0x20       # OR-ed in on the clear: the wall was the panda's camera hand-back (divergence)
FCA11_LATCH_REASON_HEALED = 0x40       # OR-ed in on the clear: an accepted actuating echo proved the panda clear
FCA11_LATCH_REASON_REQUALIFIED = 0x80  # OR-ed in on the clear: the L5 panda re-arm was acknowledged

# *** L5 E (2026-12-12): the proof-heal BYTE-MATCHES our own frame ***
# The proof-heal (observe_echo) counts an accepted src-128 actuating 0x38D as proof the panda takes our frames again. A
# src-128 0x38D can also be the panda FORWARDING a camera frame (route d7: one every 20 ms while openpilot sent none),
# which proves nothing about our stream; so only an accepted echo that BYTE-MATCHES one of OUR OWN actuating frames of the
# last FCA11_ECHO_MATCH_FRAMES counts (the alive counter + checksum make ours unique). UNCONDITIONAL (no flag): with the
# L5 interlock a heal re-enables longitudinal, so a forwarded camera frame healing the car layer while the panda is still
# cut would hand pedal long back with no brakes (the 1a0 shape). It can only make the heal stricter. (The L5 B panda
# re-arm is SHELVED: pandad's sources are dev's again, matching the prebuilt binary the car runs.)
FCA11_ECHO_MATCH_FRAMES = 10           # E: an accepted echo must match one of our actuating frames of the last 100 ms
# L5 X5 (post-review item 4, 2026-12-12): NO GRACE for the refusal-wall class, and the wall is STICKY. The ruled grace
# was 2 x the longest self-healed burst on routes 167 + 1c5, ceiling 0.5 s: 167 @607.5 healed 0.90-1.00 s after its
# first refused frame (onroadEventsSP shows the latch up without a break; the panda refused only ~60 ms, the rest was the
# driver's gas hold-off + the onset debounce, which no grace can skip), so the formula asks 1.8-2.0 s > 0.5 s and the
# class gets none (l5-latch/grace/REPORT.md). A wall therefore drops long at once (L5 A), and once it has surfaced (the
# takeover has fired) no HEAL clears it in this card instance - not an accepted echo of our own frame, not a probation
# window closing: the next onroad session does (stop in P, car off and on). The one exception is the 0053 divergence
# attribution, which says the refusals were never a wall but the camera's hand-back (FORK rows 82/89: a camera hand-back
# never latches until the next ignition). The pedal-fault source keeps its E-proof heal. Every wall burst is logged once.
FCA11_WALL_BURST_LOG_MAX = 8           # finished wall-burst records kept for the superproject logger (pop_wall_bursts)
FCA11_WALL_BURST_BYTES_MAX = 6         # refused frames recorded per burst
FCA11_WALL_BURST_QUIET_FRAMES = 50     # a burst with no refused frame for 0.5 s is over
FCA11_WALL_ENGAGE_EDGE_FRAMES = 20     # first refusal within 0.2 s of longActive rising: the engage-edge race class

# *** 0045 (PROPOSAL, OWNER DECISION): the car-layer half of the pedal-fault guards ***
# Mirrors safety/modes/hyundai.h exactly (the 0042 design rule: the two layers must not drift). Off unless the owner sets
# HyundaiFca11PedalGuard (bit 1 = grace, bit 2 = consecutive frames; 0 = the deployed rule, which is what ships). The
# grace window is anchored to the FIRST ENABLED FRAME of this instance - on the real path the controller is created at
# ignition, so that frame is within one 100 Hz tick of the panda's hyundai_init (route 1a0: the panda's init was at
# 7.19 s and the mirror's latch 14 ms later), which is the edge the guard protects.
# MUST equal HYUNDAI_FCA11_PEDAL_FAULT_GRACE_US / _FAULT_FRAMES in values.py (unit-tested; the panda counts microseconds,
# this layer counts 100 Hz controller frames).
FCA11_PEDAL_GUARD_GRACE_FRAMES = HYUNDAI_FCA11_PEDAL_FAULT_GRACE_US // 10000   # 0.5 s @ 100 Hz = 50 frames
FCA11_PEDAL_GUARD_FRAMES = HYUNDAI_FCA11_PEDAL_FAULT_FRAMES

# *** 0053: NON-LATCHING camera hand-back (owner policy 2026-10-21) ***
# "A camera WARNING must not stop openpilot braking. A warning just means we got close to something. If the camera
# starts sending actual BRAKE messages, hand back - but do not latch until the next ignition: when the camera stops
# braking, openpilot resumes." Both incidents that shaped the old latch were WARNING-only (route 14d: 93,170 camera
# frames, 0 braking-class; route 15b: 23,834 frames, 0 braking-class, a 1 s warn/prefill burst that cost the last 99 s
# of the drive). The classes are the shared masks in values.py (one definition, also the panda's):
#   BRAKING (hand back): HBACmd, BeltCmd, DecCmd, CmdAct, StopReq, DecCmdAct.   WARNING (keep braking): Prefill, Warn.
# State machine (cam_brake + a saturating quiet counter, counted in CAMERA FRAMES - never wall time - and NEVER gated on
# engagement): a braking-class frame sets cam_brake and zeroes the counter, a non-braking frame advances it, and the
# hand-back is released at HYUNDAI_FCA11_CAM_QUIET_FRAMES + FCA11_CAM_QUIET_MARGIN. The panda releases at
# HYUNDAI_FCA11_CAM_QUIET_FRAMES, so this layer is STRICTER on both edges: it stops on the same frame it sees a braking
# message (before any send decision) and resumes 2 camera frames after the panda would allow it - the only possible
# disagreement is "we withheld a frame the panda would have accepted". A silent camera does not advance the counter.
FCA11_CAM_QUIET_MARGIN = 2
FCA11_CAM_RESUME_FRAMES = HYUNDAI_FCA11_CAM_QUIET_FRAMES + FCA11_CAM_QUIET_MARGIN
# *** 16a: the RELEASE TAIL - the camera keeps ownership of refusals for a moment after WE let go ***
# This layer counts its quiet tail in CAMERA frames; the panda counts its own in 50 Hz TICKS. The +MARGIN above only makes
# us stricter when the camera's 0x38D rate is at or below the tick rate - above it the two clocks diverge the other way
# and we release FIRST, into a hand-back that is still live on the panda's side. Route 16a (camera braking frames through
# 130.64-136.11 s): we let go, the panda refused the frames we resumed with at 136.07, 136.09 and 136.11, the streak
# latched at 136.13 and "FCA11 Braking Unavailable" stayed up 170 s - while the car had braking again ~1.5 s after the
# camera went quiet. Those refusals were the camera's hand-back, not a wall. So a release arms this tail (controller
# frames = the panda's own quiet window) during which refusals stay camera-owned and cannot count: see
# _camera_owns_refusal. A camera that is still quiet after the tail owns nothing, so a real wall still latches.
FCA11_CAM_RELEASE_TAIL_FRAMES = HYUNDAI_FCA11_CAM_QUIET_FRAMES

# *** 0053: refusal-cut PROBATION after a resume ***
# The echo refusal cut (FCA11_REFUSED_STREAK_CUT, consecutive) is what actually protects against the 14d failure
# (commanding into a refused wall) and stays independent of the camera state. For the first FCA11_PROBATION_ECHOES
# actuating echoes after a hand-back clears and after every (re)engage, a CUMULATIVE count is ALSO kept (an accepted
# echo does not reset it): FCA11_PROBATION_REFUSED_CUT refused actuating echoes inside the window trip the cut too, so an
# intermittent wall (accept 1 / refuse many) right after we resume cannot hide behind the consecutive rule. A probation
# trip holds until the window closes. No probe decel is ever sent to test acceptance: only real braking feeds it.
FCA11_PROBATION_ECHOES = 50
FCA11_PROBATION_REFUSED_CUT = 5

# *** 0053: Python <-> panda DIVERGENCE guard ***
# After 0053 the ONLY panda rule that refuses a well-formed PASSIVE 0x38D is its cam_brake (a passive frame is accepted
# disengaged, outside the window, with a pedal fault ...). So FCA11_DIVERGENCE_PASSIVE_STREAK consecutive REFUSED passive
# echoes while this layer believes the camera is NOT braking = the two layers disagree (e.g. a camera frame the host
# never saw). Reaction: adopt the panda's view (cam_brake = True, counter 0 - the stricter direction) and raise the
# divergence alert; the FCA11_DIVERGENCE_LATCH_EVENTS-th event in one ignition latches: no 0x38D for the rest of it.
# Armed only after the first ACCEPTED 0x38D echo (a panda that is not armed refuses everything).
FCA11_DIVERGENCE_PASSIVE_STREAK = 2
FCA11_DIVERGENCE_LATCH_EVENTS = 3
# Attribution of a refusal WALL (FCA11_REFUSED_STREAK_CUT refused actuating echoes while we see no camera brake): the
# episode is ended for at most this many controller frames (3 send slots) so the owed PASSIVE close frame goes out and
# its echo says whether the panda is handing back to the camera (refused) or the wall is something else (accepted).
FCA11_ATTRIB_HOLD_FRAMES = 6

# PID accel bound the interface hands the planner above the floor: 0.30 g cap x the measured
# delivered/commanded ratio (FCA11_BRAKE_GAIN) + margin. A -2.0 request commands 0.30 g raw
# (clamped). See the FCA11_BRAKE_GAIN block below for what that ratio is and is NOT.
FCA11_A_MAX_MSS2 = 5.0

# *** FCA11_BRAKE_GAIN — ONE provenance block (the single source of truth for this constant) ***
#
# WHAT IT MEANS (exactly): the delivered-decel / commanded-decel RATIO, fitted THROUGH THE ORIGIN
# (zero intercept):  delivered_extra[m/s^2] = FCA11_BRAKE_GAIN * (cmd_LSB * 0.01 * 9.81).
# It is a scalar here, not a slope+offset. ONE reader is left (0090): the ESC no-response alert (_alerts), which expects
# at least FCA11_NORESPONSE_FACTOR of it. The brake law does not use it: it inverts its own measured table
# (FCA11_CONT_PLANT_*). The accel bound above was derived from it.
#
# THERE ARE THREE HISTORICALLY CITED FIGURES, FROM THREE DIFFERENT ESTIMATORS. They were measured
# on DIFFERENT FRAME SHAPES AND DURATIONS and are NOT interchangeable. Do not "reconcile" them
# by picking one; quote each with its origin.
#   1. "2/3 gain", fit slope 6.46 m/s^2 per g  -- the ROLLING-TEST measurement: ~31 km/h,
#      0.6 s pulses, 0.10 / 0.20 / 0.30 g commands delivering 0.74 / 1.28 / 2.03 m/s^2 extra.
#      This is a SLOPE fit over short pulses and it is stated in delivered-decel-per-g-of-command.
#   2. Ratio 0.67 (== this constant) -- the same rolling run read as a through-origin
#      delivered/commanded RATIO (2.03 / (0.30 * 9.81) ~= 0.69; ~0.67 across the points).
#   3. Affine fit of the route-151 PRODUCTION frames: extra = BITE + K * cmd_g, with
#      K ~ 9.7-10.1 (m/s^2 per g) and BITE ~ 0.63-0.75 (m/s^2). This is a TWO-PARAMETER (slope +
#      offset) fit on long, real production brake frames at 50-80 km/h -- a different model
#      shape from (1)/(2).
#
# NOTE THE DISAGREEMENT, PLAINLY: 0.67 x 9.81 = 6.57, so figures (1) and (2) -- both "6.4x" --
# do not even agree with each other (6.46 vs 6.57). Figure (3)'s K ~ 9.7-10.1 is ~1.5x either.
# These are NOT three measurements of one number; they are three different estimators on
# different data. This comment exists so the next reader SEES the disagreement and the
# provenance, not so it is papered over with a single "correct" slope.
FCA11_BRAKE_GAIN = 0.67

# *** 0090: the brake laws before 0037 are gone ***
# The through-origin law with its personality caps, debounce and min-on (rows 45, 48), 0041 affine, 0043 shaped (row 70),
# 0049 / 0051 / 0054 / 0055 feel (rows 76, 79, 91, 94), 18x dynamic release and its plant curve (rows 103, 108, 125, 127),
# the raised 46-step ceiling (rows 116, 121), the stop gate (row 126) and 0035 tracking (row 132). None of them ran on the
# car any more, but two settings switches could still put it back on one, silently and without the holds that live in the
# continuous law. The row numbers are FORK.md's; the texts are in the patches and in the git history.
# The constants below are what the continuous law took over from them (the names are the old blocks').
FCA11_SHAPE_HOLD_BAND_KPH = 3.0    # the stop/hold band is fully in at/below this ...
FCA11_SHAPE_HOLD_EXIT_KPH = 5.0    # ... and fully out at/above this (blended in between, fca11_cont_band_weight)
FCA11_SHAPE_SENT_DT = 0.02         # seconds per SENT (50 Hz) frame: the jerk slew and the trim step per SENT frame
FCA11_FEEL_FIRST_LSB = 4           # the weakest level the ESC answers (~1.0 m/s^2); == the panda's onset RATE_STEP

# *** 17c: the STANDSTILL HOLD level (route 17c, owner note "need higher hold to prevent creep") ***
# Held at 20 steps for 18-26 s the DCT car crept anyway: stop 2 of route 17c went 0 -> 0.165 m/s (net +0.14 m/s^2, one
# +0.46 sample) with CYL_PRES at 0.0 (our pressure is injected downstream of the master-cylinder sensor). 30 is ONE level for
# every personality: the car is stationary, so it is not felt as decel, and a weaker hold creeps more. It is the law's own
# ceiling; the 0057 strong hold (FCA11_SH_*) is the only thing that goes above it.
FCA11_STANDSTILL_HOLD_LSB = 30


def fca11_standstill_hold_lsb() -> int:
  """17c: the standstill hold level (raw CR_VSM_DecCmd), clamped to the LAW ceiling, not to the wire gate (46): raising the
  gate must never make a parked car hold harder than the tuned 30 steps (0.30 g)."""
  return int(min(FCA11_TRACK_CEIL_MAX_LSB, FCA11_STANDSTILL_HOLD_LSB))


# *** 18x (b): the first level with an OPEN clutch ***
# WHY 7, NOT 6 (owner decision, 2026-10-29): the route-182 per-LEVEL medians put 6 LSB at Clutch_Driving_Tq = 0.0 Nm - i.e.
# exactly ON the open/closed boundary, the transition sample - and 5 LSB at -9.0 Nm against a released-state +12..13 Nm;
# 7 LSB reads -20.0 Nm, the same as every level above it, i.e. the clutch is unambiguously open and the creep torque is
# gone. 6 is the boundary, not yet open; one more LSB costs ~+0.1 m/s^2 of commanded brake at crawl.
FCA11_CRAWL_MIN_LSB = 7                   # LSB: first level with an unambiguously OPEN clutch (-20 Nm, creep torque gone)

# *** 0034 STOP-HOLD CLUTCH PAIR: RETIRED 2026-11-10 (patch 0044) ***
# The lane is gone, not switched off. It existed for ONE purpose - to ask the ESC for its own hold (CF_VSM_HBACmd = 1
# + FCA_StopReq = 1) so the DCT would open its clutch - and that purpose is measured dead: the TCU releases the clutch
# on the DRIVER's brake (CYL_PRES 1.3-24 bar / 0x329 BRAKE_ACT), while our ESC braking leaves 0.0 bar at the
# master-cylinder sensor. 6/6 owner stops open it (Clutch_Driving_Tq 0x162 -20 Nm); 14/14 openpilot-held stops keep it
# closed (+18..26 Nm). On the wire it could only ever be a 2-3 frame burst (the panda's window closes on the first
# dropped FCA_ACK, and the ESC drops it ~20 ms after the first pair frame in 13/13 bursts), and the hold it was meant
# to buy is not needed: the FCA11 decel hold alone holds the car at 30 LSB for 103.1 s (measured, FORK row 142).
# FORK.md row 143 carries the reasoning and the evidence; do not re-open this without a new measurement that the TCU
# reads 0x38D at all (it does not: 0x421/0x081/0x490 never appear in 2,690 segments).
# The PANDA side (safety/modes/hyundai.h HYUNDAI_FCA11_LONG_STOP_HOLD_* window) is deliberately untouched: with no
# host frame carrying the pair it is unreachable, and removing it would cost a firmware rebuild for no wire change.

# *** 0043-CD: STANDSTILL HOLD COUNTDOWN v2 + RELEASE ON EXPIRY (owner decision, 2026-11-06) ***
# Owner's words: "move it to 2 mins / a silent banner after 1 min / an audio alert after 1:30 / release the
# brakes after 2 mins". This REVERSES 0041-N ("never release on expiry") and keeps the same shape: a pure
# OBSERVER of the sent level that writes one counter and one published state, never the level, the cap, the rate
# gate, the ramp or any other law state - so the wire bytes are unchanged by construction (proved in the tests).
# The clutch cannot be opened without the owner's foot, so a standstill hold is openpilot holding the car with ESC
# pressure + a live clutch torque. That is safe but it is NOT a parking brake: at 2 min the hold is handed back.
# MEASURED (parent, drives 195-197): the longest real hold is 97.88 s - nothing here fires on the recorded data.
# FOUR TIERS, in SENT frames (20 ms each: controller 100 Hz / FCA11_SEND_EVERY == 2), NOT wall clock:
#   1 soft     3000 frames =  60 s  "Stopped - press the brake" banner, LOW, silent;
#   2 loud     4500 frames =  90 s  HIGH + AudibleAlert.warningSoft, and CONTINUOUS: the alert is asserted every
#                                   frame, and soundd loops warningSoft for as long as an alert is asserted
#                                   (sound_list[warningSoft] has num_loops None), so the old 30 s repeat / 3 s
#                                   pulse logic is GONE - there is nothing left to re-chime;
#   3 final    5500 frames = 110 s  HIGHEST + AudibleAlert.warningImmediate ("the brakes are about to release");
#   4 expired  6000 frames = 120 s  STICKY. at 2:00 LONGITUDINAL control disengages and the brakes release; LATERAL
#                                   (MADS) stays engaged by design (owner decision, Opus review D1 - the MADS state
#                                   machine never sees the disengage: mads.py l.205 strips `pcmDisable` inside
#                                   update_events, before its own state machine runs). The DEPLOYED driver-disengage
#                                   release takes the brakes off: this car sends NOTHING on 0x38D after the disengage
#                                   and the panda hands 0x38D back to the camera's idle frame at +90 ms (compiled
#                                   libsafety, lane-X3/proof_release_compiled.py). There is NO host release ramp.
#                                   A DRIVER-BRAKE release is the
#                                   one path that emits a host passive frame: exactly one, at level 0.
# The clock starts at a DEAD STOP - all four wheels at rest - not when the braking began (CD3, owner definition).
# THE LAW IS NOT TOUCHED BY ANY OF IT. The disengage is raised in the superproject from CarStateSP.holdNag == 4, and
# the law releases because `longActive` goes False, exactly as on any driver disengage. This block only counts.
# COUNTING UNIT: SENT frames, not wall clock - the sent stream is exactly what the ESC is holding on, it is
# reproducible frame-for-frame in a replay (this class's other timers use time.monotonic(), which no replay can age),
# and a frame that was never sent cannot age the hold.
FCA11_HOLD_NAG_SENT_HZ = 50.0        # SENT frames per second (controller 100 Hz, one sent frame per FCA11_SEND_EVERY)
FCA11_HOLD_NAG_MIN_LSB = 20          # LSB: the hold level that arms the countdown (~0.20 g of held pressure)
# CD3 (owner, 2026-11-06): the countdown starts at a DEAD STOP - no motion at all - not at "the two wheels openpilot
# reads say stopped". CS.out.standstill is FL and RR only (opendbc/car/hyundai/carstate.py:117), so a car dragging a
# front-right or rear-left wheel counted as stopped. The strict gate is the FASTEST of all four wheels
# (`CS.fca11_wheel_max_kph`, carstate.py:127), against the same 12 * 0.03125 km/h threshold carstate.py:24 uses.
# MEASURED on the recorded drives (lane-X3/census_strict_gate.py): standstill -> all four at rest lags by at most
# 0.175 s (197, median 0.017) and 0.087 s (198), and 43 frames INSIDE the 13 openpilot holds on 197 had standstill True
# with the fastest wheel above the threshold (the same count over the whole drive, probe_tcs13_agreement.py, is 55 -
# two different windows, both real; the hold-window figure is the one that matters here). The strict gate changes no
# hold length (197 longest 97.88 s either way). TCS13 StandStill is
# DELIBERATELY NOT part of the gate: it agrees within 0.026 s (so it adds no information) and it is False on 134 frames
# INSIDE openpilot holds on 198-19c, which would have reset a running countdown to zero mid-hold.
FCA11_HOLD_NAG_STILL_KPH = 12 * 0.03125   # == carstate.py:24 STANDSTILL_THRESHOLD (pinned equal by test)
# Thresholds are FRAMES (integers) on purpose: 60 s * 50 Hz is exactly 3000, and an integer comparison cannot be
# off by one float rounding at the boundary. Edges are pinned by test: 2999/3000, 4499/4500, 5499/5500, 5999/6000.
FCA11_HOLD_NAG_SOFT_FRAMES = 3000    # 60.0 s: the silent banner
FCA11_HOLD_NAG_LOUD_FRAMES = 4500    # 90.0 s: audible and continuous
FCA11_HOLD_NAG_FINAL_FRAMES = 5500   # 110.0 s: warningImmediate
FCA11_HOLD_NAG_EXPIRE_FRAMES = 6000  # 120.0 s: latch + LONGITUDINAL disengage + brake release (lateral stays)

# The five published states (CarStateSP.holdNag -> car_specific.py -> EventNameSP.fca11HoldNagSoft/Loud/Final and
# fca11HoldExpired). 4 is a LATCH, not a tier: it is not derived from the counter (the counter resets on the frame
# openpilot disengages) and it clears on the driver's brake press OR on a car DRIVEN AWAY ON THE GAS (below).
FCA11_HOLD_NAG_NONE = 0
FCA11_HOLD_NAG_SOFT = 1
FCA11_HOLD_NAG_LOUD = 2
FCA11_HOLD_NAG_FINAL = 3
FCA11_HOLD_NAG_EXPIRED = 4

# CD6: the latch's SECOND clear - the driver who wakes at "BRAKES RELEASED" and drives off ON THE GAS. The red alert
# asks for the brake pedal, and the brake is still the only thing that clears a LATCHED, STOPPED car; but a driver who
# instead accelerates must not carry a PERMANENT full-screen red alert (and the engage strip that goes with it) for
# the rest of the drive. The clear is `gasPressed AND vEgo > this value`, never speed alone: a latched car with nobody
# in it can ROLL to 3 m/s in about 6 s (down a grade, or BACKWARD - the wheel speeds are unsigned, so a backward roll
# reads exactly like a forward one), and one bad wheel-speed frame reaches it at a standstill too, so speed is not
# evidence that a driver is there. 3.0 m/s = 10.8 km/h: creep on this car is estimated at <= 1.5 m/s, so creep with no
# gas pedal can never clear it. Strict `>` and a FINITE value only (fail closed: a missing or NaN vEgo, or a missing
# gasPressed, is not evidence that the driver has taken over).
FCA11_HOLD_NAG_CLEAR_V_MS = 3.0


def hold_nag_level(frames: int) -> int:
  """0043-CD: the pure tier for ``frames`` CONTINUOUS sent frames of a >= FCA11_HOLD_NAG_MIN_LSB hold.

  0 below FCA11_HOLD_NAG_SOFT_FRAMES, 1 from there, 2 from FCA11_HOLD_NAG_LOUD_FRAMES, 3 from
  FCA11_HOLD_NAG_FINAL_FRAMES. It stops at 3: EXPIRED is not a tier of this function but a sticky flag in
  `_hold_nag_step` (it has to survive the counter reset). Pure: no state, so the escalation is testable on its own
  and cannot drift from the counter.
  """
  n = max(0, int(frames))
  if n < FCA11_HOLD_NAG_SOFT_FRAMES:
    return FCA11_HOLD_NAG_NONE
  if n < FCA11_HOLD_NAG_LOUD_FRAMES:
    return FCA11_HOLD_NAG_SOFT
  return FCA11_HOLD_NAG_LOUD if n < FCA11_HOLD_NAG_FINAL_FRAMES else FCA11_HOLD_NAG_FINAL



# *** 2026-11-03 (route 191, owner: "braking feels binary; if the initial force isn't enough nothing more happens") ***
# THE MEASUREMENT that explains it: over 1,568 engaged plan frames on route 191 the planner's own aTarget went below
# -2.0 m/s^2 on EIGHT frames, below -2.4 on ONE, and never below -3.0 - while the driver's pedal hit -2.4..-3.2 in the
# same drive. openpilot's MPC plans a comfortable decel and does not escalate, so raising the LAW's ceiling (0022/0023)
# changes nothing: the ask never arrives. Route 190/191's two near-misses are that gap.
# THE FIX: the law computes its OWN closing demand from the lead it already receives every controller frame
# (CS.fca11_lead_drel_m / fca11_lead_vrel_mps) and takes the harder of that and the planner's ask. Physics, not tuning:
# to stop short of a lead at distance d with closing speed c you need c^2 / (2 * (d - gap)). It only ever ADDS braking,
# only when the car is genuinely closing (c >= 1.0 m/s), only with a lead inside 40 m, and it is capped by the wire gate.
FCA11_AEB_MIN_CLOSING_MPS = 1.0      # m/s: below this the car is following, not closing - never add braking
FCA11_AEB_GAP_M = 4.0                # m: the standstill gap it defends (lead distance minus this is the room it has)
FCA11_AEB_MAX_MSS2 = 3.4             # m/s^2: the DEPLOYED 30 LSB ceiling - the demand may never enter the 31-46 region
# (Fable review: a bridge or a parked car at 36 m reads as a 3.5 m/s^2 demand.)
FCA11_AEB_MAX_RANGE_M = 40.0         # m: a lead beyond this is not an imminent stopping problem

# *** 0035: the FEEDBACK TRIM (routes 193/194, owner: "braking does whatever the first request was and never adjusts") ***
# An integral trim, in LSB, on (what was needed 0.3 s ago - what the brake delivered). The continuous law compares it in the
# brake's own domain (_cont_level_law).
FCA11_TRACK_MIN_SLOPE = 0.02             # m/s^2 per LSB floor on the slope the slew divides by
FCA11_TRACK_KI = 8.0                     # LSB per (m/s^2 * s): 0.5 m/s^2 of shortfall adds 4 LSB per second
FCA11_TRACK_TRIM_UP = 12.0               # LSB
FCA11_TRACK_TRIM_DOWN = 6.0              # LSB
FCA11_TRACK_FB_DELAY_SENT = 25           # sent frames (0.5 s) before the trim integrates (onset transient + ESC lag)
FCA11_TRACK_LAG_SENT = 15                # sent frames (0.3 s): the need is compared with the decel it produces this late
# THE MOST THE LAW MAY COMMAND (0.30 g). The 31-46 wire region was never measured on this plant; only the 0057 strong hold goes
# there, at a real standstill.
FCA11_TRACK_CEIL_MAX_LSB = 30


# *** 0037: FCA11_CONT_* — ONE continuous brake law, engine braking first (owner, 2026-11-05: "treat braking with the same
# logic and respect that we do for accelerating; we don't gate accelerating to buckets"). DESIGN.md lane-E §3-§5 is the
# spec. It has none of the discrete gates the laws before it had: no onset debounce, hard-ask bypass, open/release/light-ask
# threshold, min-on, onset hold, moving floor, personality cap, release ramp or law swap in the hold band. There is one
# demand -> level map, one jerk slew both ways, one ceiling (30 LSB), the physical feedback trim and the physical standstill
# hold. Since 0090 it is the only law: FCA11 braking on = this. ***
# Engine braking first: the coast (foot off, 0x700 ENABLE=0) decel curve, fitted on the disengaged bins of
# lane-E/coast_fit.json (15 bins, weight ~ n, Huber 0.02) as a saturating exponential. Residuals per bin are in
# DESIGN.md §3; mean |resid| 0.033 m/s^2, max 0.090 over the bins with n >= 1000 (a 0.30-wide bin of downhill cruising).
FCA11_CONT_COAST_C = 0.365       # m/s^2 asymptote
FCA11_CONT_COAST_TAU = 6.4       # m/s
FCA11_CONT_BLEND_W = 0.04        # m/s^2: half-width of the C1 quadratic blend around need == coast(v) (<= 0.05)
FCA11_CONT_COAST_REF = 0.3458    # m/s^2: mean coast over the 10-35 m/s range the plateau fit was decoded in - the shift
                                 # that turns the NET measured table into the brake's OWN (incremental) contribution
FCA11_CONT_JERK = 2.0            # m/s^3, the one jerk constant - identical to the gas law's PEDAL_JERK_UP
FCA11_CONT_JERK_DOWN_MULT = 2.0  # a release must not lag the ask (the 0035 convention; a hydraulic release is not free)
FCA11_CONT_DOWN_STEP_LSB = 3.0   # the most one sent frame may fall (the panda's onset step, never reached on the way down)
FCA11_CONT_CEIL_LSB = FCA11_TRACK_CEIL_MAX_LSB   # 30: the one ceiling (panda gate 46 untouched)
FCA11_CONT_HOLD_FLOOR_LSB = FCA11_CRAWL_MIN_LSB  # 7: creep floor in the stop band (an OPEN clutch - measured)
FCA11_CONT_BAND_ENTER_KPH = FCA11_SHAPE_HOLD_BAND_KPH   # 3 km/h
FCA11_CONT_BAND_EXIT_KPH = FCA11_SHAPE_HOLD_EXIT_KPH    # 5 km/h: the blend's other end (both ends are blends now)
# The brake's OWN plant, incremental (decel ABOVE the coast), 0 LSB .. 30 LSB: the measured sustained decel (coast ~0 at
# 10-35 m/s) 4 LSB -> 1.00, 6 -> 1.14, 8 -> 1.20, 13 -> 1.49, 20 -> 1.57 m/s^2 (190/191 rlog plateaus pooled with the 193/194
# per-episode ones, v >= 4 m/s), and 30 -> 2.56 EXTRAPOLATED at 9.9 m/s^2 per g, each shifted by FCA11_CONT_COAST_REF. Between
# 13 and 20 the ESC is nearly flat (+0.08 m/s^2). 1-3 LSB are the linear extension through the ESC's 4 LSB cliff
# (their delivered decel is UNMEASURED on this plant - the law sends them and logs them, nothing else assumes them).
FCA11_CONT_PLANT_LSB = (0, 4, 6, 8, 13, 20, 30)
FCA11_CONT_PLANT_MSS2 = (0.0, 0.654, 0.794, 0.854, 1.144, 1.224, 2.214)

# *** 0040 (lane L, brake slice 1a): THE WIRE QUANTISER HAS HYSTERESIS; THE aEgo TRIM STAYS ON ***
# Fable's review of lane J's 0040 (branch fix/brake-commit @ f66a1070) said split it, because the two halves have
# different risk. Replayed on the REAL class over the same 23 windows of drive 195/196 (lane-K/replay_k_flags.py,
# 50 Hz sent frames): trim ON + no hysteresis (what ships) 2.13 reversals/s and 59 isolated zero frames; trim ON + the
# 1.0 LSB band 0.47/s and 11; trim OFF only 0.95/s and 6; both 0.27/s and 1. The band therefore removes ~78% of the
# reversals on its own, while removing the trim costs 4.2 m of minimum gap on a 6% downhill (lane-K/grade_k.py) and
# buys only the remaining sliver. THIS SLICE SHIPS THE BAND AND NOT THE REMOVAL: `True` below is the 0037 feedback
# trim (KI 8, +12/-6 LSB, 0.5 s delay, 0.3 s lag on `max(0, -aEgo - coast(v))`), byte-identical to what ships, and
# with FCA11_CONT_QHYST_LSB = 0 the level sequence is EXACTLY the 0037/0038 law's on a recorded episode (pinned in
# test_fca11_brake_commit.py). `False` remains the flag-off branch (the trim then contributes EXACTLY zero - it never
# integrates and is never added), and is pinned there too; the trim-removal slice is a separate change set with its
# own replay and its own grade disclosure.
FCA11_CONT_TRIM_ENABLED = True
# The wire quantiser's hysteresis, in LSB. CR_VSM_DecCmd is an INTEGER level and the ESC holds each value until the
# next frame, so re-rounding a smooth fractional target every 20 ms turns ~0.3 LSB of demand motion into a level
# reversal (half the measured flicker). The integer level now changes only when the fractional target is at least
# FCA11_CONT_QHYST_LSB away from the level last SENT, and then it re-rounds. This is a property of the physical
# quantiser (a Schmitt band one LSB wide, i.e. 0.5 LSB either side of the round boundary), NOT a bucket on the
# demand: the demand, the slew and `_shape_acc` stay continuous, and the level still reaches round(target) after
# every change (so the steady-state error at a step is <= 0.5 LSB). A monotone ramp produces a monotone level, and
# command noise below 0.5 LSB produces no level change at all. 0.0 = plain rounding (the pre-0040 behaviour).
FCA11_CONT_QHYST_LSB = 1.0

# *** 0056: THE STANDSTILL CLAMP (param HyundaiFca11StandstillClamp -> CP_SP.fca11StandstillClamp, DEFAULT OFF) ***
# THE PROBLEM (wsSTOP/drive-2026-11-19 F-OPUS-REVIEW-stop-creep §4): every held stop arrives on the 7-step creep floor
# and the standstill hold then slews to its 30 steps at the 2 m/s^3 jerk limit - 7 -> 30 in ~0.69 s. 26 of the logged
# stopped-hold slips (10-29 cm of roll, then a 2.6-4.5 m/s^3 grab) all came within ~11 s of the stop, and 22 of the 28
# gentle clutch-open arrivals slipped. The working hypothesis is that the ESC sets its standstill grip around the moment of
# stopping, so the hold must be in place AT the stop, not 0.7 s later. The car's own "Creep Off" only works under the
# driver's own brake pedal (owner, tested), and the gearbox releases its ~26 Nm of creep only for driver pedal pressure,
# which our ESC braking never produces - so the remaining lever is the speed of the hold itself.
# THE CHANGE: at the stop (CarState.standstill - the hold detection the law already uses for its 30-step target - AND
# vEgo <= FCA11_SS_CLAMP_V_MPS) the law's wire level is raised toward that same hold at up to the PANDA's own onset step,
# +4 per sent frame (7 -> 30 in ~0.12 s). It is a FLOOR inside _cont_level, max(law, floor), and the law's own state
# (_shape_acc, the trim, the quantiser and down-step references) is NEVER written by it, so:
#   * it never commands less than today's law, never more than the 30-step hold (the law ceiling), never more than the
#     panda's +4 over the last sent frame;
#   * it retires the moment the law's own slew reaches it (no step - the two are equal), so there is no hand-back and
#     nothing to re-seed;
#   * it never acts before the stop (vEgo <= 0.08 implies the first vEgo < 0.10 frame has already passed), never while the
#     driver presses gas or brake, never out of D, never on a vetoed frame (`ok`), never when the planner asks to move:
#     the first frame without a stop demand (bn <= 0) hands the wire back to the law's own level on that SAME frame, so
#     the launch/release path is byte-identical to today's from that frame on, and the clamp stays disarmed until the
#     car has moved at >= FCA11_SS_CLAMP_REARM_V_MPS again (once per stop);
#   * a standstill flag that drops while it is engaged (a slip) does NOT end it - the floor keeps its level (it stops
#     rising) while the planner still asks to stop, because weakening the hold during a roll is the one thing it must not
#     do; FCA11_SS_CLAMP_MAX_S bounds that, after which the floor decays at the law's own down-slew toward the law;
#   * any exception latches it off for the ignition (today's law); a non-finite speed retires it for the frame.
# Pedal: the gas side reads gas_hold (the wire window armed by every sent frame >= 4 LSB - armed on exactly the same
# frames with and without the clamp), so the pedal command is identical, i.e. exactly 0 while held.
# Known, intended side effect: the 2:00 hold countdown counts sent frames at >= 20 steps, which the clamp reaches
# ~0.15 s earlier, so the countdown runs that much ahead (the hold at >= 20 steps still lasts the same 120 s).
FCA11_SS_CLAMP_V_MPS = 0.08            # m/s: vEgo at/below this (and CarState.standstill) = the stop; 0.08 < the 0.10 stop edge
FCA11_SS_CLAMP_REARM_V_MPS = 0.5       # m/s: the clamp re-arms only once the car moves again (slips peak 0.12-0.30 m/s)
FCA11_SS_CLAMP_STEP_LSB = HYUNDAI_FCA11_LONG_RATE_STEP   # +4 per SENT frame: the panda's own onset gate, never more
FCA11_SS_CLAMP_MAX_S = 3.0             # s: an engaged floor the law has not reached by then decays at the law's down-slew
FCA11_SS_CLAMP_MAX_FRAMES = int(round(FCA11_SS_CLAMP_MAX_S * 100))   # controller frames at 100 Hz

# *** 0057: THE STRONG STANDSTILL HOLD (param HyundaiFca11StrongHold -> CP_SP.fca11StrongHold, INT, DEFAULT 0 = OFF) ***
# THE PROBLEM (wsSTOP/drive-2026-11-19 F-DRIVE-INTEGRATION-2026-11-21 §1.1-1.2): with the 0056 clamp the hold reaches its
# 30 steps 0.17-0.20 s after every stop (7/7 holds), yet 4 of the 7 still rolled (peak 0.130-0.166 m/s, ~0.2 m, onset
# 3.3-8.4 s after the stop), and at every slip onset the request was ALREADY at the 30-step maximum, the planner asked
# -2.0 m/s^2 and the gearbox pushed +20..+26 Nm. The shortfall is FORCE at a standstill, not rise time. 30 is the LAW's
# ceiling (FCA11_CONT_CEIL_LSB); the panda's is HYUNDAI_FCA11_LONG_MAX_DEC = 46, with no speed floor and no hold-duration
# cap since 0040, and no accepted 0x38D on any retained route has ever carried more than 30 - so whether the ESC honours
# more at a standstill is UNMEASURED. Mode 1 is the candidate fix; mode 2 is the parked staircase that measures it.
# MODE 1 ("On"): once the continuous law ITSELF holds its standstill level (>= the 30-step hold, the 0056 floor retired)
# at a REAL standstill (CarState.standstill AND vEgo <= FCA11_SH_V_MPS), with the planner still asking to stay stopped
# (the law's own stop demand bn > 0 AND the raw planner ask <= FCA11_SH_HOLD_ASK_MPS2), gear D, no pedal, and the ESC
# acknowledging our request (TCS13 FCA_ACK, CS.fca11_esc_ack), the WIRE level is raised above the law to
# FCA11_SH_CEIL_LSB (40) at +2 per sent frame, half the panda's own +4 gate (30 -> 32 -> 34 -> 36 -> 38 -> 40, five
# sent frames, ~0.1 s; with the law alone 29 -> 31 -> ... -> 39 -> 40), so a single lost host frame anywhere in the climb
# still leaves the next frame inside the panda's gate (FCA11_SH_STEP_LSB). Like
# 0056 it is a FLOOR on the wire only, max(law + clamp, floor), and it never writes the law's or the clamp's state (both
# keep seeing the wire they would have sent - `_base_last_sent()`), so:
#   * it never commands less than today's law + clamp, never more than its target (40 in mode 1, the probe step in mode
#     2), never more than HYUNDAI_FCA11_LONG_MAX_DEC (asserted below), never more than +2 over the last sent frame
#     (FCA11_SH_STEP_LSB; the panda's own +4 is the outer bound, also applied);
#   * it only ever RAISES at a real standstill. A slip that drops the standstill flag while it is engaged stops the rise
#     and KEEPS the level while the planner still asks to stop (the 0056 rule: weakening the hold during a roll is the
#     one thing it must not do); the car really moving (>= FCA11_SH_REARM_V_MPS, 0.5 m/s, above every logged slip) hands
#     the wire back;
#   * it steps aside on the SAME sent frame wherever 0056 does - the planner asking to move (bn <= 0, watched on EVERY
#     controller frame by _sh_watch), the driver's gas or brake, gear out of D, a veto (`ok`), a gap in the sent frames,
#     anything else rewriting the wire reference (a passive close, a refused echo, a longActive drop) - and also when the
#     raw planner ask rises above FCA11_SH_HOLD_ASK_MPS2 or the ESC's FCA_ACK drops. The wire is then the law's own
#     level, computed exactly as without this setting, so every launch is byte-identical to today's from that frame on;
#   * an FCA_ACK drop while it is above the law LATCHES it off for the ignition (the 0033 lesson: an ESC that stops
#     acknowledging is not braking at all, so we go straight back to the 30 it does acknowledge, and stay there);
#   * once per stop (armed only after the car has moved >= 0.5 m/s under openpilot, exactly as 0056), bounded by
#     FCA11_SH_MAX_S (= the 2:00 hold countdown, after which the hold is handed back anyway);
#   * any exception latches it off for the ignition (today's law); a non-finite speed retires it.
# MODE 2 ("Parked test"): the same floor and every mode-1 gate, with a SCHEDULE instead of the 40 target: ONE staircase
# per ignition, FCA11_SH_PROBE_STEPS (32 36 40 44 46) for FCA11_SH_PROBE_DWELL_S each (the dwell counts from the step's
# first sent frame, so a 4-step rise spends 1 of its 400 sent frames, 20 ms, on the +2 level between), started once the
# law has held its 30 at a real standstill for FCA11_SH_PROBE_SETTLE_S (no prior motion needed: it is run parked,
# engaged behind a stationary object). It ABORTS - back to the law's own 30-step hold on the same frame, never to
# brake-off, never re-run this ignition - on any motion (vEgo > FCA11_SH_PROBE_ABORT_V_MPS or the standstill flag
# dropping), the ESC's FCA_ACK or StandStill bit dropping, any FCA11 alert state (BRAKE NOW, unavailable, camera
# braking, divergence, hold nag), and every mode-1 step-aside rule. It can never start once the car has been driven
# above FCA11_SH_PROBE_MAX_V_SEEN_MPS this ignition, so a mode 2 left on by mistake cannot run the staircase at a red
# light; after it ends the setting is inert.
# Pedal: the gas side reads gas_hold (armed by every sent frame >= 4 LSB - the same frames with and without this), so the
# pedal command is identical: exactly 0 while held. The hold countdown counts sent frames >= 20 steps, which the law was
# already sending, so it runs exactly as today.
FCA11_SH_MODE_OFF = 0
FCA11_SH_MODE_ON = 1
FCA11_SH_MODE_PROBE = 2
FCA11_SH_CEIL_LSB = 40                     # mode 1 target: 0.40 g requested (the law's hold is 30, the panda's cap 46)
FCA11_SH_V_MPS = FCA11_SS_CLAMP_V_MPS      # 0.08 m/s: it only ever RAISES at/below this AND with CarState.standstill
FCA11_SH_REARM_V_MPS = FCA11_SS_CLAMP_REARM_V_MPS   # 0.5 m/s: really moving -> hand back; the next stop may engage once
FCA11_SH_HOLD_ASK_MPS2 = -1.0              # the RAW planner ask must stay at/below this (a held stop asks -2.0 m/s^2)
FCA11_SH_STEP_LSB = HYUNDAI_FCA11_LONG_RATE_STEP // 2   # +2 per SENT frame: HALF the panda's +4 gate, so ONE lost
# host frame in the climb leaves the next frame at exactly +4 over the panda's last ACCEPTED level (accepted), not +8
# (refused -> the law re-ramps from 4). 30 -> 40 in five sent frames (~0.1 s) instead of three (~0.06 s). Rev 2 of 0057
# (F-OPUS-REVIEW-strong-hold-2026-11-22 §2). +3 would NOT do: a lost 33 makes the next 36 +6 over the panda's 30.
FCA11_SH_MAX_S = 120.0                     # s: = the 2:00 hold countdown (FCA11_HOLD_NAG_EXPIRE_FRAMES)
FCA11_SH_MAX_FRAMES = int(round(FCA11_SH_MAX_S * 100))   # controller frames at 100 Hz
FCA11_SH_PROBE_STEPS = (32, 36, 40, 44, 46)  # mode 2: the parked staircase, climbed from the law's own 30-step hold
FCA11_SH_PROBE_DWELL_S = 8.0               # s at each step (the 30-step slips began 3.3-8.4 s after the stop)
FCA11_SH_PROBE_DWELL_SENT = int(round(FCA11_SH_PROBE_DWELL_S * FCA11_HOLD_NAG_SENT_HZ))   # in SENT frames (50 Hz)
FCA11_SH_PROBE_SETTLE_S = 2.0              # s the law must already hold >= 30 at a real standstill before step 1
FCA11_SH_PROBE_SETTLE_SENT = int(round(FCA11_SH_PROBE_SETTLE_S * FCA11_HOLD_NAG_SENT_HZ))
FCA11_SH_PROBE_ABORT_V_MPS = 0.05          # m/s: any motion above this aborts the staircase
FCA11_SH_PROBE_MAX_V_SEEN_MPS = 2.0        # m/s: driven faster than this this ignition -> the staircase never starts
assert FCA11_SH_CEIL_LSB <= HYUNDAI_FCA11_LONG_MAX_DEC and max(FCA11_SH_PROBE_STEPS) <= HYUNDAI_FCA11_LONG_MAX_DEC
assert FCA11_SH_CEIL_LSB > FCA11_CONT_CEIL_LSB and min(FCA11_SH_PROBE_STEPS) > FCA11_CONT_CEIL_LSB
# rev 2: two climb steps fit inside ONE panda gate, so a single lost frame never makes the next one a refused +8
assert 0 < FCA11_SH_STEP_LSB and 2 * FCA11_SH_STEP_LSB <= HYUNDAI_FCA11_LONG_RATE_STEP
# the whole staircase (settle + 5 dwells = 42 s) ends before the hold countdown's first banner (60 s)
assert FCA11_SH_PROBE_SETTLE_SENT + len(FCA11_SH_PROBE_STEPS) * FCA11_SH_PROBE_DWELL_SENT < FCA11_HOLD_NAG_SOFT_FRAMES

# *** 0070: THE ENGAGE-AT-STANDSTILL HOLD FLOOR (default ON; kill file FCA11_EH_KILL_FILE; FCA11_EH_* block) ***
# THE PROBLEM (wsSTOP/drive-2026-12-11/review/plan/L4-stops/FINDINGS.md section 1, route 1d9 21:21.14): openpilot
# longitudinal engaged at a standstill, second in a red-light queue 3.75 m behind a stopped SUV. The continuous law opened at
# level 0 and climbed at its 2 m/s^3 comfort slew (4 LSB at +0.32 s, 19 at +0.62 s); the DCT creep lifted vEgo over the
# 0.104 m/s standstill edge, the hold target - keyed on the PER-FRAME CarState.standstill - fell from 30 to the 7-step creep
# floor, and the car rolled ~0.4 m at up to 0.41 m/s (gap 3.75 -> 2.98 m). Level 30 came 2.48 s after the engage. The 0056
# clamp and the 0057 strong hold never ran: both arm only after >= 0.5 m/s of motion under openpilot, and _shape_reset()
# disarms them whenever longActive is off. Corpus: 6 engages at a standstill where the planner meant to stay stopped; none
# reached 30 within 0.2 s, 5 rolled 0.30-0.43 m toward a lead 3.75-7.2 m ahead.
# THE CHANGE: a LATCHED floor on the WIRE level - the 0056 mechanism for the stops 0056 cannot see, the ones openpilot did not
# drive into:
#   * ARMED by every _shape_reset() (longActive off, a disable) and DISARMED by the first frame the car moves at
#     >= FCA11_EH_REARM_V_MPS under openpilot - exactly the frame 0056/0057 arm on. From there the stop is an ordinary
#     approach that the clamp and the strong hold own, so every such stop (Firm Hold included) is today's, byte for byte.
#     A positive planner ask or a pedal also disarms it until the next reset (once per engagement: no re-latch chatter).
#   * LATCHED on any longActive frame of an armed stop at CarState.standstill with a stop demand (the law's own bn > 0), a raw
#     planner ask <= 0 and no pedal - the engage frame included. The latch survives the standstill flag dropping (a creep, a
#     flag flicker) below FCA11_EH_REARM_V_MPS, so a creep can never walk the hold down to the 7-step floor.
#   * RISES at the panda's own onset gate, +FCA11_EH_STEP_LSB over the last SENT level, from whatever is on the wire (0 at an
#     engage): 4 8 12 16 20 24 28 30, i.e. 30 at +0.14 s - and only while vEgo <= FCA11_EH_V_MPS (FINDINGS 1.4 item 3:
#     nothing is felt at a crawl; no brake rise on a car that is really creeping). The standstill FLAG is not needed for
#     the rise (only for the latch): a flag flicker at a crawl must not stall it. Above FCA11_EH_V_MPS it KEEPS the wire
#     level: no rise, never lowered.
#   * NOT BEFORE THE PANDA'S HEARTBEAT (review D1, REVIEW-engage-hold.md): the panda refuses every ACTUATING 0x38D while
#     !heartbeat_engaged (safety/modes/hyundai.h l.1252), and pandad tells it `engaged` (selfdriveState.enabled) only at its
#     10 Hz step (pandad.cc l.402-411): measured on 34 real engages, that heartbeat lands p50 45 / p90 71 / max 89 ms after
#     the first longActive frame. A floor frame on the engage frame was refused, zeroed `_dec_last_sent`, re-opened at 4 and
#     was refused again (a third refusal = the `_refused_cut` wall, fca11Unavailable). So the floor puts NOTHING on the wire
#     until CC.enabled has been true for FCA11_EH_HB_WAIT_FRAMES (one heartbeat period + 1): its first frame is >= 110 ms
#     after the engage - after the deployed law's own first frame (+84..+97 ms), which it then rises from - and 30 comes at
#     ~0.25 s. And while the panda is refusing our actuating frames (`_refused_streak` / `_refused_cut`) it sends nothing;
#     a floor that was on the wire then hands back for the rest of that engagement, so it can never feed the wall.
#   * PROOF, NOT TIME (delta review D8, REVIEW-engage-hold-delta.md): the 11-frame wait alone still let a floor frame be the
#     FIRST of three refusals when CC.enabled led longActive by 5-12 frames and the heartbeat came >= 151 ms late, and let
#     it step +4 over a frame the panda had refused whose echo was 3 frames late. So the floor's first frame of an
#     engagement also waits for pandad's echo of one of OUR OWN actuating frames, ACCEPTED (src 128), sent since the
#     CC.enabled edge (`_eh_echo`: matched byte for byte against what we sent - alive counter and checksum make ours
#     unique, and the panda forwarding the camera's own frame, also src 128, never matches): the heartbeat proven, not
#     timed. And every step is +4 over a level the panda is PROVEN to hold as its rate reference (`_eh_ref`): the newest
#     of our frames it accepted (0 once that is old enough for its 100 ms stale rule), lowered to every frame sent since
#     whose verdict is still out - never +4 over a frame it may have refused. On the measured path this costs nothing:
#     the law's own first frame (+8) is accepted and echoed before the floor's first send slot (+12).
#     Delta-2 review (REVIEW-engage-hold-delta2.md): D12 the reference ages in the card's REAL time (CS.fca11_now_nanos),
#     as the panda's 100 ms stale rule does - a card stall advances the frame counter by one - and after a gap of more
#     than FCA11_EH_ACK_MAX_AGE_NS in our own stream nothing above +4 goes out (the panda may have reset its reference
#     to 0). D13 otherwise `top` caps a RISE only: missing echoes (lost, late) hold the level, they never release it.
#     D15 an engagement that ends with the floor waiting for a proof and no echo of ours ever seen logs one line.
#   * DEBOUNCED STOP DEMAND (review D2): a stop demand missing for < FCA11_EH_GAP_FRAMES frames with the raw ask <= 0 does not
#     unlatch it (one dropout mid-creep used to drop 30 -> 3 for the rest of the creep). A go, a pedal, motion, a NaN speed
#     and every veto stay immediate.
#   * SMOOTH MOTION HAND-BACK (review D3): when the car really moves (>= FCA11_EH_REARM_V_MPS) under an engaged floor it
#     walks down to the law at the law's own down-slew (the 0056 decay, <= FCA11_CONT_DOWN_STEP_LSB per sent frame) instead
#     of a one-frame 30 -> 9 on a rolling car. A go / pedal / veto / wire rewrite during it hands back at once.
#   * CEILING: the law's own standstill hold, min(FCA11_CONT_CEIL_LSB, fca11_standstill_hold_lsb()) = 30. Never above it,
#     never above +4 over the last sent frame, never below the law + clamp + strong hold under it (it is the OUTERMOST floor).
#   * STEPS ASIDE on the SAME sent frame - the wire is then the law's own level, computed exactly as without the floor - on a
#     move ask (bn <= 0 or a raw planner ask > 0), the driver's gas or brake, vEgo >= FCA11_EH_REARM_V_MPS, or any veto
#     (`ok`: the floor lives inside _cont_level, which only runs when ok - gear D, no pedal, the gas hold-off, no camera
#     braking, a fresh camera frame...). So a launch is today's from its first positive-ask frame on, and the fast launch
#     release runs untouched. Every step is taken from the level actually on the wire (`_dec_last_sent`), so after
#     anything rewrote it (an owed or a veto's passive close, a refused echo's re-ramp) it restarts from there at +4.
#   * OUT OF REACH (of any host-side floor): an engage inside the 0.5 s gas hold-off (0038 GAS_HOLDOFF_FRAMES, the mirror of
#     the panda's own HYUNDAI_FCA11_LONG_GAS_HOLDOFF_US) - the panda drops every brake frame until it ends. The floor latches
#     meanwhile and rises from the first allowed frame only if the car is still at a crawl (route 1bb 13:34.74, an engage
#     0.02 s after a gas release, creeping by the time the hold-off ended: today's law, unchanged).
#   * RETIRES (no step) the moment the law's own level reaches it. It never writes the law's, the clamp's or the strong hold's
#     state: while its level is on the wire they are computed against the level THEY put out last sent frame (_eh_off_sent)
#     as their `_dec_last_sent` (the 0056 _ss_off_sent rule, one layer further out).
#   * any exception latches it off for the ignition (today's law).
#   * LOGGED (review D6; carlog -> cloudlog, log only, no Params key / schema): one line when the controller is built (ON /
#     the build switch / the kill file), one on the first fault, and one per ended floor engagement (frames, max level, ms
#     from the engage to its first frame and to 30, why it ended), at most FCA11_EH_LOG_MAX per controller. Delta D11: the
#     first engagement of every stop (each arming) is always written; later ones of the SAME stop at most one a minute
#     (FCA11_EH_LOG_GAP_FRAMES) and FCA11_EH_LOG_STOP_MAX in all, the rest folded into the next line written - so a stop
#     whose standstill flag flickers for ten minutes (108 engagements) writes a handful of lines, never the budget.
#   * BRAKE NOW "hold lost" (review D7, intended): the floor keeps >= 8 LSB through a creep, so a car it is holding that
#     still rolls past 2 km/h with no driver input now raises the red BRAKE NOW (today's law walked down below 8 first and
#     stayed silent). That is the alert's own definition of a lost hold; kept, and pinned in the tests.
# NOT TOUCHED: the brake map (FCA11_CONT_PLANT_*), the law's slew / ceiling / down-steps, the 0056 and 0057 rules, the gas
# side, no_close, the panda (its +4 onset gate and 46 cap are what the floor obeys). Pedal: gas_hold is armed by every sent
# frame >= 4 LSB, so the pedal is exactly 0 on every floor frame. Known, intended side effect (as 0056): the 2:00 hold
# countdown counts sent frames >= 20 at a standstill, which an engage now reaches ~1 s earlier (the same 120 s of hold).
# SWITCH: default ON. `touch /data/fca11_engage_hold_off` turns it OFF from the next card start (read ONCE, when the
# controller is built - never per frame); OFF is byte-for-byte today's law. A file, not a Params key: a new key needs
# libparams_c.so rebuilt on the device, and this change ships with the car's binaries unchanged (the switch-file
# pattern of the planner's /data/rollin_hold_off and /data/blinker_hold_off kill files).
FCA11_EH_ENABLED = True
FCA11_EH_KILL_FILE = "/data/fca11_engage_hold_off"
FCA11_EH_V_MPS = FCA11_SS_CLAMP_V_MPS               # 0.08 m/s: it only ever RISES at/below this (latched: flag or not)
FCA11_EH_REARM_V_MPS = FCA11_SS_CLAMP_REARM_V_MPS   # 0.5 m/s: really moving -> hand back and disarm (0056/0057 arm here)
FCA11_EH_STEP_LSB = HYUNDAI_FCA11_LONG_RATE_STEP    # +4 per SENT frame: the panda's own onset gate, never more
assert 0 < FCA11_EH_STEP_LSB <= HYUNDAI_FCA11_LONG_RATE_STEP
FCA11_EH_HB_WAIT_FRAMES = 11   # D1: frames CC.enabled must have been true before the first floor frame (10 Hz heartbeat + 1)
# D2: consecutive frames without a stop demand (raw ask <= 0) before the latch lets go. Corpus (L4 cache, 451,511
# longActive frames < 0.5 m/s): such gaps that end with the demand back lasted 1 / 4 / 5 / 6 / 46 frames (mild-ask
# creeps); the 12 that end in a go last >= 5 (and a go is immediate anyway)
FCA11_EH_GAP_FRAMES = 5
FCA11_EH_LOG_MAX = 60          # D6: the most per-engagement log lines one controller writes (a rate limit; ~1 per engage)
FCA11_EH_LOG_GAP_FRAMES = 6000  # D11: after a stop's first line, at most one line a minute for that stop (the rest folded)
FCA11_EH_LOG_STOP_MAX = 10      # D11: and at most this many lines per stop: one stop can never spend the whole budget
FCA11_EH_TX_MAX = 8             # D8: our own 0x38D frames remembered until pandad echoes the panda's verdict (8 send slots)
FCA11_EH_ACK_MAX_AGE_NS = 80_000_000   # D12: card time: an accepted level (or a gap in our stream) this old may be stale
assert FCA11_EH_HB_WAIT_FRAMES > 10 and FCA11_EH_GAP_FRAMES >= 2
# D8 / D12: the panda drops its rate reference to 0 once our stream is stale > 100 ms of ITS time (hyundai.h
# HYUNDAI_FCA11_LONG_TX_STALE_US): an accepted level counts only while it is younger than that in the card's real time, one
# send slot (20 ms) of margin included
assert FCA11_EH_ACK_MAX_AGE_NS + 20_000_000 <= 100_000_000 and FCA11_EH_TX_MAX * 20_000_000 > FCA11_EH_ACK_MAX_AGE_NS
assert 0 < FCA11_EH_LOG_STOP_MAX < FCA11_EH_LOG_MAX
# the two arming rules are complements only while they share this one speed
assert FCA11_EH_REARM_V_MPS == FCA11_SS_CLAMP_REARM_V_MPS == FCA11_SH_REARM_V_MPS


def fca11_engage_hold_killed(path: str | None) -> bool:
  """0070: True only when the kill file positively exists. Missing / unreadable / any stat error -> False: the floor keeps its
  shipped default (ON) - the planner's blinker_hold_killed rule."""
  if not path:
    return False
  try:
    os.stat(path)
  except Exception:
    return False
  return True


def fca11_eh_actuating(dat: bytes) -> bool:
  """0070 D8: the panda's own test for an ACTUATING 0x38D (hyundai.h: CR_VSM_DecCmd != 0, FCA_CmdAct (bit 20),
  CF_VSM_DecCmdAct (bit 31) or CF_VSM_Prefill (bit 0)) - the frames its heartbeat gate refuses; a passive one it accepts
  without the heartbeat, so only an accepted ACTUATING frame of ours proves the heartbeat landed."""
  return len(dat) == 8 and bool(dat[1] != 0 or (dat[2] >> 4) & 1 or (dat[3] >> 7) & 1 or dat[0] & 1)


def fca11_strong_hold_mode(raw) -> int:
  """0057: the car layer's reading of CP_SP.fca11StrongHold - 1 or 2, anything else (None, junk, a bool False, an old
  CP_SP without the field) is 0 = OFF. A bool True is NOT accepted as mode 1: the field is an int, and a True can only
  come from a mis-wired writer, so it fails closed."""
  if isinstance(raw, bool) or not isinstance(raw, int):
    return FCA11_SH_MODE_OFF
  return int(raw) if int(raw) in (FCA11_SH_MODE_ON, FCA11_SH_MODE_PROBE) else FCA11_SH_MODE_OFF


def fca11_cont_coast(v_ego_mps: float) -> float:
  """Engine-braking decel (m/s^2, >= 0) at ``v`` - the smooth monotone fit of the measured foot-off 0x700 ENABLE=0 bins."""
  return FCA11_CONT_COAST_C * (1.0 - math.exp(-max(0.0, float(v_ego_mps)) / FCA11_CONT_COAST_TAU))


def fca11_cont_brake_need(need: float, v_ego_mps: float) -> float:
  """The demand the FRICTION brake must add: a C1 quadratic blend of max(0, need - coast(v)), width FCA11_CONT_BLEND_W.

  Exactly 0 for need <= coast(v) (so "engine braking is enough" is a true zero, not 0.03 m/s^2 of residual that would
  keep an episode open), C1 at the join (value AND slope are 0 there), monotone, and equal to need - coast(v) - w above
  2w. Max deviation from the pure positive part is w/4 = 0.01 m/s^2 (0.06 LSB) at need - coast = w. The brief's
  "softplus or a small quadratic blend, width <= 0.05" -> this is the quadratic one, because a softplus cannot be
  exactly zero on the coast side (ln2 * w = 0.028 m/s^2 there), which would leave the gas never truly released and the
  level at 0.17 LSB whenever the car was coasting.
  """
  x = float(need) - fca11_cont_coast(v_ego_mps)
  w = FCA11_CONT_BLEND_W
  if x <= 0.0:
    return 0.0
  if x < 2.0 * w:
    return x * x / (4.0 * w)
  return x - w


def fca11_cont_lsb(brake_need: float) -> float:
  """The fractional LSB that delivers ``brake_need`` m/s^2 ABOVE coast (monotone, clamped to [0, 30])."""
  L, A = FCA11_CONT_PLANT_LSB, FCA11_CONT_PLANT_MSS2
  if brake_need <= 0.0:
    return 0.0
  for i in range(1, len(A)):
    if brake_need <= A[i]:
      return L[i - 1] + (brake_need - A[i - 1]) / (A[i] - A[i - 1]) * (L[i] - L[i - 1])
  return float(L[-1])


def fca11_cont_slope(lsb: float) -> float:
  """d(brake decel)/d(LSB) at ``lsb`` (m/s^2 per LSB), floored at FCA11_TRACK_MIN_SLOPE - the slew divides by this."""
  L, A = FCA11_CONT_PLANT_LSB, FCA11_CONT_PLANT_MSS2
  i = 1
  while i < len(L) - 1 and lsb >= L[i]:
    i += 1
  return max(FCA11_TRACK_MIN_SLOPE, (A[i] - A[i - 1]) / (L[i] - L[i - 1]))


def fca11_cont_qhyst(target: float, last_sent: int) -> int:
  """0040: the WIRE quantiser - the integer level for a fractional ``target`` with a one-LSB hysteresis band.

  The level is held at ``last_sent`` until the target is at least ``FCA11_CONT_QHYST_LSB`` away from it, then it
  re-rounds to the nearest integer. ``FCA11_CONT_QHYST_LSB = 0`` reduces this to plain ``int(round())`` (pre-0040).
  Hysteresis here, not on the demand: the caller keeps its continuous accumulator, so the level is still a
  monotone function of a monotone ramp and a static target still lands on its nearest integer after one change.
  """
  band = float(FCA11_CONT_QHYST_LSB)
  # 0040 v2 (review K2): ZERO-SNAP. Below half an LSB there is nothing for the pads to deliver, so the level is 0
  # whatever the hysteresis reference says - a demand that has fallen into (0, 0.5) LSB must RELEASE, not hold the
  # last level for a full band width. This is a property of the physical quantiser (the ESC's weakest actuating level
  # is 4 LSB, FCA11_FEEL_FIRST_LSB), not a bucket on the demand, and it keeps `FCA11_CONT_QHYST_LSB = 0` exactly equal
  # to plain rounding: int(round(t)) is already 0 for every t in [0, 0.5).
  # Lane N: the caller floors the TRIMMED sum at 1 LSB whenever the UNTRIMMED target is >= 0.5 LSB (`_cont_level`), so
  # this snap only ever fires when the DEMAND - not the feedback trim - has fallen below half an LSB.
  if float(target) < 0.5:
    return 0
  if band <= 0.0 or abs(float(target) - float(last_sent)) >= band:
    return int(round(float(target)))
  return int(last_sent)


def fca11_cont_gain(personality) -> float:
  """Personality as a continuous GAIN on the demand - the gas law's exact table and position (PERSONALITY_SCALE_V)."""
  try:
    pid = int(getattr(personality, "raw", personality))
  except (TypeError, ValueError):
    pid = PERSONALITY_STANDARD
  vals = (1.20, 1.00, 0.85)
  return float(vals[pid]) if 0 <= pid < len(vals) else vals[PERSONALITY_STANDARD]


def fca11_cont_band_weight(v_kph: float) -> float:
  """The stop/hold band's blend weight: 1 at/below ENTER_KPH, 0 at/above EXIT_KPH, C1 smoothstep between.

  This replaces the 3 km/h LATCH + law swap: the hold floor (and the standstill hold) fade in over 3->5 km/h, so a DCT
  creeping across the 3 km/h edge cannot step the command between two different laws.
  """
  span = max(1e-3, FCA11_CONT_BAND_EXIT_KPH - FCA11_CONT_BAND_ENTER_KPH)
  x = (FCA11_CONT_BAND_EXIT_KPH - float(v_kph)) / span
  x = min(max(x, 0.0), 1.0)
  return x * x * (3.0 - 2.0 * x)


# *** 18x: GAS HOLD-OFF FOR THE PANDA'S OWN BRAKE/THROTTLE WINDOW (BRAKE_THROTTLE_EXCL_US = 100 ms) ***
# THE DEFECT (routes 181/182): 44/45 (181) and 49/55 (182) releases had a 90-130 ms GAP in the accepted 0x700 gas
# stream. Mechanism: the panda refuses any non-zero GAS_COMMAND within 100 ms of the last ACTUATING 0x38D, while the car
# layer resumed non-zero gas on the very next frame after ours went passive, so those frames were stripped. No pedal
# fault ever resulted (fca11Unavailable = 0 frames on both routes) - it is a hand-over quality defect, and the owner feels
# it as the launch/hand-over not being smooth ("smoothness first").
# THE FIX: after the last actuating frame, hold the gas command at EXACTLY 0 for the same 100 ms, so no frame is refused
# and the 0x700 counter never gaps. Implemented as `braking` (the attribute gas_interceptor.py reads) staying True for
# the window while `_actuating` - the flag the whole law uses - drops on the release frame as it always did. THE 0x38D
# STREAM IS NOT TOUCHED AT ALL: same actuating frames, same passive close frame, same frame numbers. Only the pedal is
# muted for 100 ms instead of being stripped for 90-130 ms.
FCA11_GAS_WINDOW_HOLD_S = 0.10             # == the panda's BRAKE_THROTTLE_EXCL_US
FCA11_GAS_WINDOW_HOLD_FRAMES = 10          # controller frames at 100 Hz

# *** 0038-excl (lane F): the WIRE-side window counter ***
# Same window, but keyed on the level that is ACTUALLY ON THE WIRE instead of on the law's `_actuating` flag, and with
# one frame of margin. Why both:
#   * `_actuating` is a LAW flag. With a sub-bite level withheld from the wire (sub_bite_gate: 1-3 LSB never goes out
#     while the frame commands throttle) the law is actuating but the panda's window was never armed - holding gas on
#     that flag is exactly the 5.2 % -> 0 -> 5.2 % dip M1 removed. So the hold must follow the WIRE.
#   * MARGIN: the panda refuses while `elapsed <= BRAKE_THROTTLE_EXCL_US` (100 ms exactly), and it arms the window when
#     it judges OUR brake frame - which is the frame BEFORE this counter is decremented for the next 100 Hz frame. A
#     10-frame hold therefore lands one gas frame exactly ON the 100 ms edge, and the harness shows that frame refused
#     (lane-F/cp1_after.txt, first run). 11 frames = 110 ms is strictly conservative; the cost is 10 ms of throttle
#     resumption, and it can never be felt because a refused frame resumes nothing.
FCA11_WIRE_WINDOW_FRAMES = 11

# *** FAST LAUNCH RELEASE (code switch, ENABLED in this shipped patch): from a standstill hold on a positive planner ask, release to <= 3 LSB at the panda rate ***
# On a positive plan ask from a stop (a launch), drop the FCA11 request to <= 3 LSB at the panda's own per-frame rate
# (HYUNDAI_FCA11_LONG_RATE_STEP, +4 LSB per sent frame) instead of walking the ~0.5 s comfort ramp. OFF keeps the comfort
# ramp byte-for-byte. The rule applies ONLY to a release that starts from a standstill/stop-band hold while the planner is
# asking to move forward (accel > 0). Untouched: hold at a stop, negative asks, driver taps, camera braking, the emergency
# path, the throttle-exclusion window, and the launch-overlap feature (which stays OFF).
FCA11_FAST_LAUNCH_RELEASE_ENABLED = True  # shipped ON in patch 0058


# LEAD FIELDS (carcontroller.py forwards them every controller frame from CarControlSP.leadOne = radarState.leadOne):
#   CS.fca11_lead_drel_m = leadOne.dRel  and  CS.fca11_lead_vrel_mps = leadOne.vRel; None = no lead. Read by the closing demand
#   (_closing_demand) and the stop firm-up (stop_firmup.py).
#   SIGN CONVENTION (pinned): vRel = vLead - vEgo in m/s (radard: radar track vRel / vision lead v[0] - model vEgo), so
#   vRel < 0 means the gap is CLOSING (the existing fca11_lead_closing gate is `status and vRel < -0.5`).
#   LOW-QUALITY LEAD: NOT filtered here.


# camera-frame freshness for the mirror source (s): the camera sends ~50 Hz; anything older than
# two periods means we do not know the ESC's last-seen state -> no send (never a hardcoded frame).
FCA11_CAM_FRESH_S = 0.100

# send rate divisor: controller frames are 100 Hz; every other frame = the camera's own 50 Hz.
FCA11_SEND_EVERY = 2

# cereal log.LongitudinalPersonality, raw; reaches here via CarControlSP.personality and scales the demand (fca11_cont_gain).
PERSONALITY_AGGRESSIVE = 0
PERSONALITY_STANDARD = 1
PERSONALITY_RELAXED = 2


@dataclass
class Fca11MirrorFrame:
  """The override fields for one mirrored FCA11 frame, before CRC/alive are applied."""
  dec_cmd: int
  prefill: bool
  warn: int
  cmd_act: bool
  dec_cmd_act: bool


def _get_bits(dat: bytes, start: int, length: int) -> int:
  v = 0
  for i in range(length):
    pos = start + i
    v |= ((dat[pos // 8] >> (pos % 8)) & 1) << i
  return v


def _cam_word(dat: bytes) -> int:
  """The camera frame's first 4 bytes, little-endian (= DBC start bits 0..31) - exactly the panda's GET_BYTES_LE(msg, 0, 4)."""
  return int.from_bytes(bytes(dat[:4]), "little")


def camera_braking(dat: bytes) -> bool:
  """0053: True if a bus-2 camera FCA11 frame is BRAKING class (HYUNDAI_FCA11_CAM_BRAKE_MASK) -> hand back."""
  if dat is None or len(dat) != 8:
    return False
  return (_cam_word(dat) & HYUNDAI_FCA11_CAM_BRAKE_MASK) != 0


def camera_warning(dat: bytes) -> bool:
  """0053: True if the frame carries a WARNING-class field (Prefill / Warn). Informational only - never a gate."""
  if dat is None or len(dat) != 8:
    return False
  return (_cam_word(dat) & HYUNDAI_FCA11_CAM_WARN_MASK) != 0


def fca11_passive(dat: bytes) -> bool:
  """A host 0x38D in the camera's idle shape: no brake field and no warning field set (DecCmd 0, Prefill 0, Warn 0,
  CmdAct 0, DecCmdAct 0, HBA 0, StopReq 0, Belt 0). The panda accepts such a frame unless its cam_brake is set."""
  return dat is not None and len(dat) == 8 and \
    (_cam_word(dat) & (HYUNDAI_FCA11_CAM_BRAKE_MASK | HYUNDAI_FCA11_CAM_WARN_MASK)) == 0


def build_fca11_frame(cam_dat: bytes, cam_alive: int, m: Fca11MirrorFrame) -> bytes:
  """The camera's frame with ONLY the brake fields overridden + alive+1 + a fresh CRC.

  ``cam_dat`` is the camera's raw 8-byte FCA11 frame; every other byte (FCA_Status, Failinfo,
  DrvSetStatus, BeltCmd, RelativeVelocity, TimetoCollision, PAINT1, StopReq, HBA, and the
  undefined bits this car always carries, e.g. byte4 bit7 = 1 in 10549/10549 logged frames) is
  copied byte-for-byte, so the ESC only ever sees a shape it has already accepted - with a
  different brake command in it.
  """
  if cam_dat is None or len(cam_dat) != 8:
    raise ValueError(f"FCA11 mirror needs a fresh 8-byte camera frame, got {cam_dat!r}")
  b = bytearray(cam_dat)

  def clear(start: int, length: int) -> None:
    for i in range(length):
      pos = start + i
      b[pos // 8] &= (~(1 << (pos % 8))) & 0xFF

  def setb(start: int, length: int, val: int) -> None:
    for i in range(length):
      pos = start + i
      b[pos // 8] |= ((int(val) >> i) & 1) << (pos % 8)

  # override ONLY: Prefill, DecCmd, Warn, CmdAct, DecCmdAct, Alive. Everything else is mirrored.
  clear(0, 1)      # CF_VSM_Prefill
  clear(8, 8)      # CR_VSM_DecCmd
  clear(3, 2)      # CF_VSM_Warn
  clear(20, 1)     # FCA_CmdAct
  clear(31, 1)     # CF_VSM_DecCmdAct
  clear(35, 4)     # CR_FCA_Alive

  setb(0, 1, 1 if m.prefill else 0)
  setb(8, 8, int(m.dec_cmd) & 0xFF)
  setb(3, 2, int(m.warn) & 0x3)
  setb(20, 1, 1 if m.cmd_act else 0)
  setb(31, 1, 1 if m.dec_cmd_act else 0)
  setb(35, 4, int(cam_alive) & 0xF)

  out = bytes(b[:7])
  return out + bytes([hyundai_checksum(out)])


class Fca11LongBrake:
  """Owned by GasInterceptorCarController; steps once per 100 Hz controller frame.

  Inert (``update`` returns [] and ``braking`` is False) unless ``CP_SP.fca11Brake`` is set. All
  panda-facing state comes through ``CS`` attributes only (CarState writes them), so the class
  works identically against the real card loop and a test double.

  ``braking`` is True only while an ACTUATING frame is being sent; on the true -> false edge the
  class emits exactly one PASSIVE mirror frame (the camera's idle shape: all brake fields 0, Warn 0)
  to close the panda's FCA11-long episode. There is no duration budget: an episode runs as long as the
  planner asks and every gate holds.
  """

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, dbc_names: dict | None = None):
    self.CP = CP
    self.CP_SP = CP_SP
    # 0090: one mode, one law. FCA11 braking on = the CONTINUOUS brake law (0037), with nothing to select it or to fall back to.
    self.enabled = bool(CP_SP.fca11Brake) and bool(CP_SP.enableGasInterceptor)
    # 0045 (PROPOSAL, OWNER DECISION): the pedal-fault guard mode (HyundaiFca11PedalGuard via setup_interfaces), read
    # ONCE here. Masked, so an unknown bit / a hand-built CP_SP / a test double is the deployed rule (0). Mirrors the
    # panda's safetyParam bits PEDAL_FAULT_GRACE / PEDAL_FAULT_FRAMES - the two layers must not drift.
    self.pedal_guard = int(getattr(CP_SP, "fca11PedalGuard", 0) or 0) & HYUNDAI_FCA11_PEDAL_GUARD_MASK
    self._sent_act: deque = deque(maxlen=16)   # L5 E: (frame, payload) of our own recent ACTUATING 0x38D frames
    # The grace anchor: the first frame this ENABLED instance processed (the ignition's arm on the real path).
    self._pedal_arm_frame: int | None = None
    # 18x: `_actuating` is "an FCA11 actuating frame was sent THIS frame" - the flag the whole law reads. The public
    # `braking` (a property, see its docstring) additionally covers the panda's own 100 ms gas window, which is what
    # gas_interceptor.py consumes; splitting them is what lets the pedal be held at 0 exactly as long as the panda
    # refuses gas WITHOUT touching the 0x38D stream.
    self._actuating = False           # an FCA11 actuating frame was sent THIS frame
    self._gas_guard_left = 0          # 18x: controller frames left in the post-actuation gas hold-off
    self.blocked_until_resume = False  # a CUT latched: no braking until the next resume press
    # G9b/0042: split the cut the way the panda does. _driver_cut (brake / gear != D) re-arms on the resume
    # edge but clears on the first clean engaged frame; _pedal_cut (pedal fault, 0042) is fail-closed and NOT
    # re-armed. 0042 v2: blocked_until_resume is the DRIVER cut only - the pedal mirror is ALERT-ONLY and never
    # gates a send (a pre-arm over-latch must never fabricate a brake loss); see update() for the full reasoning.
    # 0053: the camera hand-back is no longer a latch (the old _hard_cut is deleted): see cam_brake below.
    self._driver_cut = False
    self._pedal_cut = False            # 0042: the panda's hyundai_interceptor_pedal_fault, latched (see update())
    self._rearm_pending = False        # a resume edge armed a driver-latch re-arm; consumed by a clean frame
    # 0040: the single low-speed hand-over alert (below the old 12 km/h floor) is DELETED - it is now false. Replaced
    # by three owner-approved alerts (steady yellow / steady yellow / persistent red), all state read by the
    # superproject from CarStateSP. low_speed_alert is kept as an alias of supervise_stop for any stale consumer.
    self.supervise_stop = False        # YELLOW steady, slow + a stop requested
    self.stop_complete = False         # YELLOW steady at standstill while holding (an explicit hand-off, NOT a cap)
    self.brake_now = False             # RED persistent: ESC non-response or hold lost; clears ONLY on driver brake
    self.brake_now_reason = ""         # "no_response" | "hold_lost"
    self.low_speed_alert = False       # alias of supervise_stop (kept so pre-0040 readers do not crash)
    self._noresp_since: float | None = None
    self._hold_lost_armed = False
    # 0041 gating state: `_noresp_cmd_since` is the monotonic time the command has been continuously >= MIN_LSB
    # (the ESC-lag "command stable" gate); `_brake_now_clear_since` is the time BOTH trigger conditions last went
    # false (the 2 s self-heal timer, armed only while brake_now is up).
    self._noresp_cmd_since: float | None = None
    self._brake_now_clear_since: float | None = None
    self._last_why = ""                # this frame's fca11_ok reason (the wall-burst record carries it)
    # 0038: gas hold-off state. `_gas_release_frame` is the controller frame the pedal last read released (None =
    # none yet this controller); the hold-off refuses actuation for GAS_HOLDOFF_FRAMES after it. No edge is needed to
    # clear it (it just ages out), and gas is NOT part of _driver_cut any more.
    self._gas_release_frame: int | None = None
    self._gas_prev = False
    # 0030 (D1-b) / 0042: surface the fail-closed loss. The panda's hyundai_fca11_long_cut is fail-closed for the
    # REST OF THE IGNITION and cannot be cleared, so while FCA11-long is armed it refuses EVERY actuating frame for
    # the whole drive - and that failure was otherwise SILENT (the driver just sees openpilot plan stops it cannot
    # execute; route 156 lost ALL braking this way). The car layer mirrors the panda latch SOURCE as _pedal_cut (a
    # PEDAL FAULT, 0042; fail-closed, NOT re-armed). 0053: the camera hand-back is no longer a source - it is the
    # self-releasing cam_brake with its own transient alert. _refused_cut is the ECHO-CONFIRMED wall (B): the panda's own verdict on our
    # in-flight frames, so even a latch the Python mirror cannot see still surfaces. CarStateExt publishes the OR as
    # CarStateSP.fca11Unavailable; the superproject raises a persistent driver alert from it.
    # 0042 v2: this flag is KNOW + ALERT only - it drives NO send gate (see blocked_until_resume below). While it is
    # set, the three 0040/0041 braking alerts are SUPPRESSED in _alerts() (they all assume we are actually braking):
    # the dedicated unavailability alert supersedes them.
    self.fca11_unavailable = False
    # 0044: WHY it is unavailable (FCA11_CUT_SOURCE_*). Written at the same site as fca11_unavailable so the two can
    # never disagree; CarStateExt publishes it as CarStateSP.fca11CutSource for the qlog. Observability only.
    self.fca11_cut_source = FCA11_CUT_SOURCE_NONE
    # L5 C: which branch raised the latch and its frame data (FCA11_LATCH_REASON_*), written at the edges only.
    self.fca11_latch_reason = FCA11_LATCH_REASON_NONE
    self.fca11_latch_detail = 0
    self._latch_prev = False                        # fca11_unavailable on the previous update(), for the edges
    self._latch_clear_why = FCA11_LATCH_REASON_HEALED   # set by the path that clears a source (heal / camera / re-arm)
    # 0030 (D2-iii): echo-confirmation of the passive close frame. The panda only CLOSES its FCA11-long episode on an
    # ACCEPTED passive 0x38D (hyundai.h:1027-1030); if the close frame was REFUSED (engage/disengage edge), the
    # episode never closes. The car layer sees the pandad echo of every 0x38D it sends (src 128 = sent, 192 = REJECTED)
    # and can re-owe a refused close frame instead of treating a frame that never landed as a hand-back. Inert until
    # the car layer feeds it via observe_echo (a no-op otherwise, so shipping it unwired is safe).
    self._pending_echo: bytes | None = None   # the last passive frame we emitted, awaiting its echo
    self._pending_echo_frame = -1              # controller frame at which it was emitted
    self._echo_rejected = False               # that frame came back 192 (never closed the episode)
    self._echo_wired = False                  # observe_echo has been called
    # 0042 (B): the echo-confirmed refusal wall. `_refused_streak` counts CONSECUTIVE refused ACTUATING echoes while
    # braking; at FCA11_REFUSED_STREAK_CUT it sets `_refused_cut` (surfaced via fca11_unavailable). An ACCEPTED
    # actuating echo resets the streak and self-heals the flag (the wall is gone). No send gating rides on this.
    self._refused_streak = 0
    self._refused_cut = False
    # L5 X5: a surfaced wall holds until the next card instance; the refusal run in progress and the finished records
    self._wall_sticky = False
    self._burst = None
    self.wall_bursts = deque(maxlen=FCA11_WALL_BURST_LOG_MAX)
    self._burst_ctx = {}               # the last update()'s context a new burst is stamped with
    self._long_on_frame = None         # the frame longActive last rose
    # 0053: the NON-LATCHING camera hand-back (see the FCA11_CAM_* block). `cam_brake` = the camera is braking (a
    # braking-class bus-2 0x38D within the last FCA11_CAM_RESUME_FRAMES camera frames): no 0x38D of ours goes out at
    # all and the pedal command is forced to 0. `_cam_quiet` = non-braking camera frames since the last braking one
    # (saturating). Starts released, like the panda's hyundai_init.
    self.cam_brake = False
    self._cam_quiet = FCA11_CAM_RESUME_FRAMES
    # 16a: controller frames left in which the camera STILL OWNS our refusals after we released (see
    # FCA11_CAM_RELEASE_TAIL_FRAMES). 0 = the panda's hand-back cannot outlive ours any more.
    self._cam_tail = 0
    self.camera_braking_alert = False  # transient "camera braking - openpilot braking paused" (CarStateSP)
    # 0053: refusal-cut probation (FCA11_PROBATION_*): actuating echoes left in the window, refused ones counted in it,
    # and whether the window tripped the cut (held until the window closes).
    self._probation_left = 0
    self._probation_refused = 0
    self._probation_cut = False
    # 0053: divergence guard (FCA11_DIVERGENCE_*). `_div_armed` = an accepted 0x38D echo was seen (the panda is armed);
    # `_div_refused_passive` = refused PASSIVE echoes waiting to be judged after this tick's camera frames are ingested;
    # `_div_streak` consecutive ones; `_div_events` per ignition; `_div_latched` = withhold every 0x38D until the next
    # ignition (the only hard camera-side cut left). `fca11_divergence` drives the driver alert.
    self._div_armed = False
    self._div_refused_passive = 0
    self._div_streak = 0
    self._div_events = 0
    self._div_latched = False
    self._div_active = False
    self.fca11_divergence = False
    self._attrib_hold = 0              # controller frames left of a refusal-attribution hold (passive frames only)
    self._cam_ingested_frame: int | None = None
    self._engaged_prev = False         # CC.enabled edge tracker (resume = the re-engage rising edge)
    self._dec_last_sent = 0
    # the law's state: `_shape_acc` is the float LSB accumulator the jerk slew ramps (it starts at TRUE zero, there is no
    # floor to sit on); `_shape_sent_n` counts the SENT frames of this episode that carried a level (the trim's delay is
    # measured in SENT-frame time). The names are the 0043 law's.
    self._shape_acc = 0.0
    self._shape_sent_n = 0
    # 0056: the STANDSTILL CLAMP (FCA11_SS_CLAMP_* block). Read ONCE, from CP_SP only, DEFAULT OFF.
    # `getattr` with False is the fail-CLOSED direction here: a CP_SP without the field is today's law.
    self.ss_clamp = self.enabled and bool(getattr(CP_SP, "fca11StandstillClamp", False))
    self._ss_armed = False             # a stop may clamp (set once the car has moved >= FCA11_SS_CLAMP_REARM_V_MPS)
    self._ss_engaged = False           # the floor is above the law's own level on the wire right now
    self._ss_lvl = 0.0                 # the floor's (fractional) level, only meaningful while engaged
    self._ss_wire = 0                  # the integer level the floor put on the wire last sent frame (while engaged)
    self._ss_since = 0                 # controller frame the floor engaged on (the FCA11_SS_CLAMP_MAX_S clock)
    self._ss_frame: int | None = None  # last SENT frame the clamp step ran on (a gap retires the floor)
    self._ss_off_sent = 0              # the level the LAW ITSELF put on the wire last sent frame (its panda-gate reference)
    self._ss_fault = False             # an exception latched the clamp off for this ignition
    self._ss_handback = False          # _ss_watch saw a move ask / pedal at the stop: retire on the next sent frame
    self.ss_clamp_engagements = 0      # diagnostics only: floors engaged / sent frames raised / exceptions
    self.ss_clamp_frames = 0
    self.ss_clamp_faults = 0
    # 0057: the STRONG STANDSTILL HOLD (FCA11_SH_* block). Read ONCE, from CP_SP only, DEFAULT 0 = OFF. A CP_SP without the
    # field, or any value but 1/2, is OFF (fca11_strong_hold_mode) - the fail-CLOSED direction: today's law.
    self.sh_mode = fca11_strong_hold_mode(getattr(CP_SP, "fca11StrongHold", 0)) if self.enabled else FCA11_SH_MODE_OFF
    self._sh_armed = False             # mode 1: a stop may engage (set once the car has moved >= FCA11_SH_REARM_V_MPS)
    self._sh_engaged = False           # the floor is above the law + clamp on the wire right now
    self._sh_lvl = 0.0                 # the floor's level, only meaningful while engaged
    self._sh_wire = 0                  # the integer level the floor put on the wire last sent frame (while engaged)
    self._sh_since = 0                 # controller frame the floor engaged on (the FCA11_SH_MAX_S clock)
    self._sh_frame: int | None = None  # last SENT frame the strong-hold step ran on (a gap retires the floor)
    self._sh_off_sent = 0              # what the law + clamp put on the wire last sent frame (their wire reference)
    self._sh_fault = False             # an exception latched it off for this ignition
    self._sh_ack_latch = False         # FCA_ACK dropped while above the law: off for this ignition
    self._sh_handback = False          # _sh_watch saw a step-aside condition: retire on the next sent frame
    self._sh_vmax_seen = 0.0           # mode 2: the fastest vEgo seen this ignition (the red-light guard)
    self._sh_probe_state = "idle"      # mode 2: idle -> settling -> running -> done (one staircase per ignition)
    self._sh_probe_n = 0               # mode 2: sent frames counted in the current settle / step
    self._sh_probe_i = 0               # mode 2: index into FCA11_SH_PROBE_STEPS while running
    self._sh_end_reason = ""           # diagnostics: why the last engagement ended
    self.sh_probe_end_reason = ""      # diagnostics (mode 2): why the staircase ended
    self.sh_engagements = 0            # diagnostics only: floors engaged / sent frames raised / max level / exceptions
    self.sh_frames = 0
    self.sh_max_lvl = 0
    self.sh_faults = 0
    # 0070: the ENGAGE-AT-STANDSTILL HOLD FLOOR (FCA11_EH_* block). Default ON, read ONCE here (the kill file is stat'ed once
    # per controller, i.e. once per card start).
    # OFF / killed: none of the state below is ever touched.
    eh_killed = self.enabled and fca11_engage_hold_killed(FCA11_EH_KILL_FILE)
    self.eh_on = self.enabled and bool(FCA11_EH_ENABLED) and not eh_killed
    self._eh_armed = self.eh_on        # a stop may latch: no motion >= FCA11_EH_REARM_V_MPS since the last reset (or build)
    self._eh_latched = False           # an armed stop the planner wants held: set at a standstill, kept through a creep
    self._eh_engaged = False           # the floor is above the law + clamp + strong hold on the wire right now
    self._eh_wire = 0                  # the integer level the floor put on the wire last sent frame (while engaged)
    self._eh_off_sent = 0              # what the law + clamp + strong hold put on the wire last sent frame (their reference)
    self._eh_fault = False             # an exception latched the floor off for this ignition
    self.eh_engagements = 0            # diagnostics only: floors engaged / sent frames raised / exceptions
    self.eh_frames = 0
    self.eh_faults = 0
    self._eh_enabled_since: int | None = None   # D1: the frame CC.enabled last rose on (None = not enabled)
    self._eh_gap = 0                   # D2: consecutive watch frames without a stop demand (raw ask <= 0)
    self._eh_decay = False             # D3: the floor walks down to the law after a motion hand-back
    self._eh_lvl = 0.0                 # D3: the (float) level of that walk-down; the last floor level otherwise
    self._eh_why = ""                  # D6: why the latch / the arm last let go (the end reason of an engagement)
    self._eh_log_n = 0                 # D6: per-engagement lines written by this controller (rate limit)
    self._eh_eng = dict(frames=0, max=0, first=None, t30=None)   # D6: the current engagement's stats
    self._eh_log_stop_n = 0            # D11: lines written for the current stop (the arming period)
    self._eh_log_last: int | None = None   # D11: the frame of the last line written
    self._eh_log_fold = dict(n=0, frames=0, max=0)   # D11: engagements folded into the next line by the rate limit
    self._eh_tx: list = []             # D8: (frame, payload, level, ns) of our own 0x38D frames whose echo is still out
    self._eh_ack: tuple | None = None  # D8: (frame, level, ns) of the newest of them the panda ACCEPTED (None: none / refused)
    self._eh_proof_at: int | None = None   # D8: the frame of the newest ACCEPTED actuating frame of ours (the heartbeat)
    self._eh_last_tx: int | None = None    # D12: the card time (ns) of our last 0x38D frame
    self._eh_echo_seen = False         # D15: an echo of one of our frames has been observed (this controller)
    self._eh_starved = False           # D15: this engagement, the floor waited at the proof gate with no echo ever seen
    self._eh_noecho_logged = False     # D15: its line is written once per controller
    if self.enabled:
      try:
        mode = "ON" if self.eh_on else "OFF"
        kill = f"kill file {FCA11_EH_KILL_FILE} {'present' if eh_killed else 'absent'}"
        carlog.info(f"fca11 0070 engage-hold floor {mode}: build switch {FCA11_EH_ENABLED}, {kill}")
      except Exception:  # a log line can never affect the brake
        pass
    # 0082: the STOP FIRM-UP (stop_firmup.py). Default OFF: None, and every line below is today's. Its switch FILE is read here,
    # once per controller build.
    self.fu = fca11_stop_firmup(self.enabled, fca11_cont_brake_need)
    self._track_trim = 0.0               # 0035: integral trim (LSB), episode-local
    self._track_hist = deque(maxlen=FCA11_TRACK_LAG_SENT + 1)   # 0035: need per sent frame (the 0.3 s lag line)
    self._cont_q_last = 0                # 0040: the level last SENT on the continuous path (the down-step floor / the
    self._cont_q_bus = 0                 # non-send frame's answer) and the level the BUS last carried (the hysteresis
    #                                      reference; sub_bite_gate zeroes it when it withholds a sub-bite frame)
    # 0043-CD: the standstill hold countdown. `_nag_frames` counts CONTINUOUS SENT frames that put a level
    # >= FCA11_HOLD_NAG_MIN_LSB on the wire while the car is held at standstill; `hold_nag` is the published state
    # (0 none / 1 soft / 2 loud / 3 final / 4 EXPIRED-LATCH) the superproject turns into an alert. Neither is ever
    # read by the law.
    self._nag_frames = 0
    self._hold_expired = False         # 0043-CD: the sticky latch (hold_nag == 4). Cleared by the driver's brake press
    #                                    or by a car DRIVEN AWAY ON THE GAS (> 3 m/s); never by gas alone, gear, the
    #                                    disengage or time.
    self.hold_nag = FCA11_HOLD_NAG_NONE
    # 0038-excl (lane F): SENT slots whose SUB-BITE level was withheld from the wire because the same frame commanded
    # throttle (see sub_bite_gate). A counter only - it never feeds the law.
    self.sub_bite_muted = 0
    # 0038-excl (lane F): controller frames left in the host's mirror of the panda's 100 ms throttle-exclusion window,
    # armed by every frame we actually SEND with a level (see FCA11_WIRE_WINDOW_FRAMES / _wire_arm).
    self._wire_arm_left = 0
    # ---- G7 passive release edge ----
    self._release_pending = False      # a passive frame is owed (the braking true -> false edge)
    self._frame_last = 0               # last controller frame seen by update()

  # ---- 18x: the gas-facing flag ----

  @property
  def braking(self) -> bool:
    """True while the pedal must stay at EXACTLY 0 (gas_interceptor.py reads `gas_hold` for that, which is this flag
    read off the wire), which is _actuating OR the panda's own 100 ms gas window after
    the last actuating frame (FCA11_GAS_WINDOW_HOLD_*).

    The split matters: `_actuating` is "an actuating 0x38D went out this frame" - the flag every piece of the law uses
    (episode state, the echo attribution, the div/probation guard, the alerts). `braking` adds the
    window the panda enforces anyway (BRAKE_THROTTLE_EXCL_US), so the car layer stops offering gas frames the panda
    would strip: today the pedal resumed on the frame after ours went passive and the panda refused 90-130 ms of it on
    44/45 (181) and 49/55 (182) releases. The 0x38D stream is untouched by this: same actuating frames, same passive
    close frame, same frame numbers - only the pedal is muted instead of being refused.
    """
    return bool(self._actuating or self._gas_guard_left > 0)

  @property
  def episode_open(self) -> bool:
    """The DEPLOYED meaning of `braking`: an actuating 0x38D went out this frame (True on a non-send frame inside an
    episode too, as it always was). Use this - not `braking` - for "is the brake episode open/closed"."""
    return bool(self._actuating)

  @property
  def no_brakes(self) -> bool:
    """0083 (2026-12-29, review H1): True while a LATCH holds back every brake frame of ours, whatever the planner asks:
    fca11_unavailable (until the next ignition) or the driver cut (until the next engage). The pedal must then be at 0
    (create_gas_command). The driver cut used to be missing there: engaged in S/M, or after the lever had left D for as
    little as 20 ms, openpilot kept the throttle and sent 0 brake frames behind a closing lead, with no alert.
    The vetoes that end by themselves (driver's gas, camera braking, a stale frame) are not latches and not in here."""
    return bool(self.fca11_unavailable or self.blocked_until_resume)

  @property
  def brake_level(self) -> int:
    """The level of the 0x38D that is on the wire for the state `braking` describes: the last level actually SENT
    (0 once the episode has closed - the release path zeroes the reference with the passive close frame). Read by the
    gas side (M1) and by the tests; never by the brake law itself."""
    return int(self._dec_last_sent) if self.braking else 0

  @property
  def gas_hold(self) -> bool:
    """0038-excl: True -> the throttle must be commanded to EXACTLY 0 this frame.

    The predicate is now the PANDA'S OWN WINDOW, read off the WIRE: a non-zero ``GAS_COMMAND`` is refused for
    ``HYUNDAI_FCA11_LONG_BRAKE_THROTTLE_EXCL_US`` (100 ms) after any actuating 0x38D, i.e. after any frame that
    carried a level >= 1 LSB. ``_wire_arm_left`` is armed by exactly those frames (and only by frames actually sent, so
    a sub-bite level withheld by ``sub_bite_gate`` does NOT arm it). So the pedal is at zero exactly when - and only
    when - a non-zero frame would be stripped, which is what keeps the 0x700 stream gap-free.

    This replaces the 0037/M1 form (``braking and _dec_last_sent >= FCA11_FEEL_FIRST_LSB``): that one was right about
    the ONSET (a 1-3 LSB phantom must not cut the throttle - the 5.2 % -> 0 -> 5.2 % dip the owner calls flutter) but
    it let the throttle resume while the panda's window was still open, from the last >= 4 LSB frame of a RELEASE and
    from the clear frame that re-arms it while the pedal is faulted. Measured through the real filter: 10 refused
    pedal frames on a 500 ms phantom (lane-F/cp1_after.txt, first run) - gone with this one.

    It cannot change the pedal's OUTPUT anywhere: a frame that arms the window is only ever sent on a frame that
    commands exactly zero gas (>= 4 LSB -> gas_hold; 1-3 LSB -> sub_bite_gate only sends it when the pedal is at zero),
    so at the moment the window opens the pedal's last applied command is already 0. Holding it for 110 ms instead of
    letting it be refused changes the wire, not the pedal.
    """
    return bool(self._wire_arm_left > 0)

  def _wire_arm(self, level: int) -> None:
    """0038-excl: arm the host's mirror of the panda's throttle-exclusion window for a frame that carries `level` on the
    WIRE. Never clears it (a passive frame does not clear the panda's window either)."""
    if int(level) > 0:
      self._wire_arm_left = FCA11_WIRE_WINDOW_FRAMES

  def cont_coast(self, accel: float, v_ego_mps: float) -> bool:
    """0037: True -> the gas must be at its TRUE ZERO (0x700 ENABLE=0 pass-through) this frame.

    Engine braking first: when the planner's own ask (``accel``) is a deceleration the measured coast at this speed
    already delivers, the friction brake adds nothing and the throttle must be genuinely closed - not `hold_cmd(v)`,
    which would hold the car's speed against the ask. This is the same `coast(v)` curve the brake law subtracts in
    `fca11_cont_brake_need`, so the two actuators hand over at one shared point (DESIGN.md §3). Read by
    gas_interceptor.create_gas_command; False with FCA11 braking off.
    """
    if not self.enabled:
      return False
    return bool(float(accel) < 0.0 and -float(accel) >= fca11_cont_coast(v_ego_mps))

  # ---- window ----

  def _gas_holdoff_ok(self, frame: int) -> bool:
    """0038: True once the driver's gas has been released for at least GAS_HOLDOFF_FRAMES controller frames (or no
    release has been seen this controller). A plain elapsed-frame check - no edge is needed to clear it, it just
    ages out, so it can never lock out a later braking event."""
    if self._gas_release_frame is None:
      return True
    return (frame - self._gas_release_frame) >= GAS_HOLDOFF_FRAMES

  def fca11_ok(self, CS, frame: int = 0) -> tuple[bool, str]:
    """(ok, why-not) from the CarState-provided inputs. The panda re-polices everything anyway."""
    if not self.enabled:
      return False, "disabled"
    if self.blocked_until_resume:
      return False, "blocked_until_resume"
    # 0038: the driver's gas overrides braking per-frame (human always wins), and the short elapsed-frame hold-off
    # after it releases stops a 1-2 Hz brake/gas fight. This is NOT the old latch - it clears on time alone, so a NEW
    # brake request after the hold-off is served normally.
    if bool(CS.out.gasPressed):
      return False, "gas_pressed"
    if not self._gas_holdoff_ok(frame):
      return False, "gas_holdoff"
    # 0040: the speed floor ("below_floor") is DELETED. There is NO minimum speed to request FCA11 braking; the car
    # layer commands through zero and holds at a stop. See the FCA11_SUPERVISE_KPH block above.
    # pedal STATE 0 = NO_FAULT only. 4 STARTUP / 5 TIMEOUT are boot states the panda also accepts,
    # but from openpilot's side a pedal that has never taken a command must not be mixed with a
    # brake. 1 BAD_CHECKSUM / 2 SEND / 3 SCE / 6 INVALID are faults -> never brake. 0042: the accepted
    # set is the shared HYUNDAI_FCA11_PEDAL_STATE_OK mirror (one source of truth with the panda + the latch).
    state = int(getattr(CS, "interceptor_state", 0))
    if state not in HYUNDAI_FCA11_PEDAL_STATE_OK:
      return False, "pedal_fault"
    if CS.out.gearShifter != structs.CarState.GearShifter.drive:
      return False, "gear_not_d"
    cam = getattr(CS, "fca11_cam_frame", None)
    now = getattr(CS, "fca11_now_nanos", None)
    if cam is None or now is None:
      return False, "no_camera_frame"
    t_cam, dat = cam
    if len(dat) != 8 or (now - t_cam) > FCA11_CAM_FRESH_S * 1e9:
      return False, "stale_camera_frame"
    # 0053: ONLY the braking class hands back (a warning keeps openpilot braking). update() already withholds every
    # frame while cam_brake / the divergence latch hold; this is the belt-and-braces gate on the freshest frame.
    if self._div_latched:
      return False, "divergence_latched"
    if self.cam_brake or camera_braking(dat):
      return False, "camera_braking"
    return True, ""

  def _alerts(self, CS, frame: int, v_kph: float, dec_cmd: int) -> None:
    """0040 three-alert state machine (drives CarStateSP.superviseStop / stopComplete / brakeNow).

    YELLOW "supervise stop"  - steady while we are commanding a brake below FCA11_SUPERVISE_KPH.
    YELLOW "stop complete"   - steady while at/near a full stop and still holding (an explicit hand-off, NOT a cap:
                               the command keeps flowing; this only tells the driver to put a foot on the brake).
    RED    "BRAKE NOW"       - persistent; ESC non-response (measured aEgo < 0.4x expected for 500 ms while MOVING
                               above FCA11_NORESPONSE_MIN_KPH and commanding >= 8 LSB, itself sustained for the ESC
                               lag first) or hold lost (v > 2 km/h with no gas while we STILL command the stop hold).
                               Persistence is frame-to-frame survival, not "never clears": it clears immediately on
                               driver brake / gear != D / driver gas, and SELF-HEALS after both conditions have been
                               continuously false for FCA11_BRAKE_NOW_CLEAR_S. There is deliberately NO hold-duration
                               alert.

    0041 FIX (ship-blocker): the 0040 tests for both triggers were too weak. 'no_response' fired at EVERY standstill
    hold (aEgo ~ 0 at a red light, where delivering ~0 net decel is correct) and 'hold_lost' fired on openpilot's own
    launches (the arm ignored whether we were still holding). Both are gated here: no_response requires MOVING above
    5 km/h with a real, SUSTAINED command, and hold_lost disarms the instant we stop commanding the hold - so a
    planner launch (planner releases braking -> self._actuating False) can never arm it.
    """
    if not self.enabled:
      self.supervise_stop = self.stop_complete = self.brake_now = False
      self.low_speed_alert = False
      self._noresp_since = None
      self._noresp_cmd_since = None
      self._hold_lost_armed = False
      self._brake_now_clear_since = None
      self._hold_nag_step(CS, frame, 0)   # 0043: a disabled law holds nothing, so the countdown is not running
      return
    now_us = time.monotonic() * 1e6
    gas = bool(CS.out.gasPressed)
    standstill = bool(getattr(CS.out, "standstill", False))
    moving = bool(v_kph > FCA11_NORESPONSE_MIN_KPH and not standstill)
    commanding = bool(dec_cmd >= FCA11_NORESPONSE_MIN_LSB)
    holding_cmd = bool(self._actuating and dec_cmd > 0)   # STILL commanding the hold this frame

    # Hard clears: driver brake / gear != D / driver gas end the alert at once (never a latch). On a planner launch
    # v > 0 is expected, so these two conditions are what take a standing brake_now down; the self-heal (c) covers
    # the plain "condition went away" case.
    if bool(CS.out.brakePressed) or CS.out.gearShifter != structs.CarState.GearShifter.drive or gas:
      self.brake_now = False
      self.brake_now_reason = ""
      self._noresp_since = None
      self._hold_lost_armed = False
      self._brake_now_clear_since = None

    # (a) ESC non-response: ONLY while MOVING above 5 km/h with a real command (>= 8 LSB) that has been SUSTAINED for
    # at least the ESC lag (0.62 s) before the 500 ms measurement timer may run. At/below a stop this is not a fault
    # (a held stop correctly delivers ~0 net decel) - that case is hold_lost's job. The command-stable gate resets
    # whenever the command drops below 8 LSB, so the timer never spans a release/re-ask.
    if commanding:
      if self._noresp_cmd_since is None:
        self._noresp_cmd_since = now_us
    else:
      self._noresp_cmd_since = None
    expected = dec_cmd * 0.01 * 9.81 * FCA11_BRAKE_GAIN
    aego = float(getattr(CS.out, "aEgo", 0.0) or 0.0)
    nonresp = bool(moving and commanding and
                   aego > -(FCA11_NORESPONSE_FACTOR * expected) and
                   self._noresp_cmd_since is not None and
                   (now_us - self._noresp_cmd_since) >= FCA11_NORESPONSE_CMD_STABLE_S * 1e6)

    # (b) hold lost: ARM only while we are ACTIVELY COMMANDING a stop hold at/near a full stop; once armed it LATCHES
    # (a hold established at a stop that then creeps is exactly the lost condition). DISARM the instant the hold is
    # broken - we stop braking (a planner release / launch), the command drops below 8 LSB, gear != D, or the driver
    # brakes/gases. Fires only while the hold is STILL commanded and the car moves anyway with no driver gas.
    arm_now = bool(self._actuating and dec_cmd > 0 and (v_kph <= FCA11_STOP_KPH or standstill))
    if arm_now:
      self._hold_lost_armed = True
    elif (not self._actuating or dec_cmd < FCA11_NORESPONSE_MIN_LSB or
          CS.out.gearShifter != structs.CarState.GearShifter.drive or bool(CS.out.brakePressed) or gas):
      self._hold_lost_armed = False
    hold_lost = bool(self._hold_lost_armed and holding_cmd and v_kph > FCA11_HOLD_LOST_KPH and not gas)

    if self.brake_now:
      # (c) persistent: only the hard clears above or the 2 s self-heal may take it down. While either condition is
      # true the latch stands; once BOTH have been continuously false for FCA11_BRAKE_NOW_CLEAR_S it self-heals.
      if not nonresp and not hold_lost:
        if self._brake_now_clear_since is None:
          self._brake_now_clear_since = now_us
        elif (now_us - self._brake_now_clear_since) >= FCA11_BRAKE_NOW_CLEAR_S * 1e6:
          self.brake_now = False
          self.brake_now_reason = ""
          self._noresp_since = None
          self._brake_now_clear_since = None
      else:
        self._brake_now_clear_since = None
    else:
      self._brake_now_clear_since = None
      if nonresp:
        if self._noresp_since is None:
          self._noresp_since = now_us
        elif (now_us - self._noresp_since) >= FCA11_NORESPONSE_MS * 1000.0:
          self.brake_now = True
          self.brake_now_reason = "no_response"
      else:
        self._noresp_since = None
      if not self.brake_now and hold_lost:
        self.brake_now = True
        self.brake_now_reason = "hold_lost"

    self.supervise_stop = bool(self._actuating and v_kph <= FCA11_SUPERVISE_KPH)
    self.stop_complete = bool(self._actuating and (v_kph <= FCA11_STOP_KPH or standstill))
    self.low_speed_alert = self.supervise_stop   # alias
    # 0042 v2: while FCA11-long is UNAVAILABLE (the panda refuses every actuating frame for the rest of the
    # ignition: pedal-fault latch / echo-confirmed refusal wall; 0053: no longer the camera), the three 0040/0041 alerts
    # above are MISLEADING - they all assume we are actually braking and delivering decel. The dedicated
    # "FCA11 Braking Unavailable" permanent alert supersedes them, so force them off; they re-arm normally on
    # their own conditions once availability returns (fca11_unavailable clears on an accepted actuating echo).
    if self.fca11_unavailable:
      self.supervise_stop = False
      self.stop_complete = False
      self.brake_now = False
      self.brake_now_reason = ""
      self.low_speed_alert = False
    # 0043: the hold countdown (60 / 90 / 110 s alerts, 120 s expiry). LAST, so it sees this frame's published level
    # and the final availability state; it only writes `_nag_frames` / `hold_nag` - the level, the cap and the
    # release paths above are already decided.
    self._hold_nag_step(CS, frame, dec_cmd)

  def _camera_owns_refusal(self) -> bool:
    """0053/route 16a: True when a REFUSED actuating echo this tick is the camera hand-back's doing, not a wall.

    Route 16a: the stock camera's bus-2 0x38D carried BRAKING-class frames through 130.64-136.11 s, so the panda's
    cam_brake held and it refused our actuating frames at 136.07, 136.09 and 136.11 - the panda doing exactly what the
    camera hand-back requires, and the mirror of our own withhold. The car layer counted those three as evidence of a
    wall, _refused_cut latched at 136.13 and the driver got "FCA11 Braking Unavailable", which then outlived the
    condition by 170 s: the wall could only heal on an ACCEPTED actuating echo and the next brake request was at
    306.63 s, while the car had braking available again ~1.5 s after the camera went quiet. A refusal the hand-back
    explains is therefore not evidence and must never advance (or leave standing) the streak.

    Ownership holds for every tick in which this layer is withheld from 0x38D on the camera's behalf: while
    ``cam_brake`` is set, through the quiet tail it keeps after the last braking camera frame (``_cam_quiet``
    below FCA11_CAM_RESUME_FRAMES), and through FCA11_CAM_RELEASE_TAIL_FRAMES controller frames after its release
    (``_cam_tail``) - the panda counts its quiet window in ticks, we count ours in camera frames, so our release can
    come first and its hand-back still refuse our resumption frames. Both tails decay: a camera that never braked,
    or one that released long ago and stayed quiet, owns nothing and a real wall still latches.
    """
    return bool(self.cam_brake or self._cam_quiet < FCA11_CAM_RESUME_FRAMES or self._cam_tail > 0)

  def observe_echo(self, echoes) -> None:
    """0030 (D2-iii): the car layer's half of the echo-confirmed close.

    ``echoes`` is the pandad echo of every host 0x38D we sent this CAN tick: an iterable of (src, dat) with
    src 128 = accepted / forwarded by the panda TX hook, src 192 = REJECTED by it. The panda CLOSES its
    FCA11-long episode (drops its rate reference to 0) ONLY on an ACCEPTED passive 0x38D. If it comes back
    REFUSED we RE-OWE the close frame and retry, so the hand-back is never assumed on a frame that never
    landed. (0035: there is no cooldown to stamp any more; the echo only drives the re-owe.)

    Called once per controller frame from create_gas_command. Inert (and byte-identical to the shipped
    behaviour) until the first call, which is what sets ``_echo_wired``.
    """
    self._echo_wired = True
    if self.eh_on:
      self._eh_echo(echoes)              # 0070 D8: the panda's verdict on our own frames - the floor's proof and step base
    if self._cam_tail > 0:
      self._cam_tail -= 1              # 16a: one controller frame of the camera's post-release ownership
    if not echoes:
      return
    # 0035: a REFUSED ACTUATING frame while we are still braking restarts the ramp. The panda's onset rule resets its
    # rate reference to 0 once our stream has been stale > TX_STALE (the camera has re-owned the ESC), and a refused
    # frame does not refresh the stream - so if a host/USB hiccup ever leaves a gap, continuing at the old level would
    # be refused on EVERY frame until the planner released (a silent loss of the rest of the brake). Dropping our own
    # reference to 0 makes the next frame RATE_STEP, which the panda accepts, and the ramp climbs back in ~150 ms.
    # It can only ever LOWER the command.
    if self._actuating and any(int(src) == 192 and len(dat) == 8 and dat[1] != 0 for src, dat in echoes):
      self._dec_last_sent = 0
    # 0042 (B): echo-based refusal surfacing. The panda's verdict on our in-flight frames is the ground truth. A
    # REFUSED ACTUATING echo (src 192) while braking extends the consecutive streak; an ACCEPTED ACTUATING echo
    # (src 128) means the panda is taking our frames again, so reset the streak and self-heal the wall flag. At
    # FCA11_REFUSED_STREAK_CUT consecutive refusals the wall is surfaced via fca11_unavailable. NO send suppression
    # rides on this: refused frames never reach the car, so keeping our sends live keeps the ground truth flowing with
    # zero deadlock. (A refused PASSIVE close frame is the separate re-owe path below, not counted here.)
    refused = sum(1 for src, dat in echoes if int(src) == 192 and len(dat) == 8 and dat[1] != 0)
    # L5 E (unconditional): only an accepted echo that BYTE-MATCHES one of OUR OWN actuating frames of the last
    # FCA11_ECHO_MATCH_FRAMES counts (alive counter + checksum make ours unique); a src-128 0x38D can also be the panda
    # FORWARDING a camera frame, which proves nothing about our stream (route d7: one every 20 ms, none of ours).
    ours = {d for f, d in self._sent_act if self._frame_last - f <= FCA11_ECHO_MATCH_FRAMES}
    accepted = sum(1 for src, dat in echoes if int(src) == 128 and len(dat) == 8 and dat[1] != 0 and bytes(dat) in ours)
    # 0053: refusals that land while the camera hand-back is active are the hand-back doing its job, not a wall - see
    # _camera_owns_refusal. They are EXPECTED and say nothing about a wall or a divergence, so they feed neither the
    # refusal streak, the probation, nor the guard. (`_refused_streak` is zeroed too: a wall cannot be "in progress"
    # across a hand-back, so a mixed sequence - a couple of unexplained refusals, then hand-back refusals, then more -
    # must not add up to FCA11_REFUSED_STREAK_CUT. ingest_camera runs BEFORE observe_echo on the real path, so the
    # hand-back state already reflects this tick's camera.)
    owned = self._camera_owns_refusal()
    if owned:
      refused = 0
      if self._actuating:
        self._refused_streak = 0
    # L5 X5 (log-only): a refused actuating frame the camera does not own opens / extends the wall-burst record; an
    # accepted echo of OUR frame ends a run that never surfaced (a 1-2 frame blip, not a wall: nothing is logged).
    if refused and self._actuating:
      self._burst_refused([bytes(dat) for src, dat in echoes if int(src) == 192 and len(dat) == 8 and dat[1] != 0])
    elif accepted and self._burst is not None and not self._burst["latched"]:
      self._burst = None
    # 0053 divergence guard: an ACCEPTED 0x38D of any shape arms it (the panda is in FCA11-long and taking frames) and
    # breaks a refused-passive streak; a REFUSED PASSIVE echo while we believe the camera is NOT braking extends it.
    if any(int(src) == 128 and len(dat) == 8 for src, dat in echoes):
      self._div_armed = True
      self._div_streak = 0
      if any(int(src) == 128 and fca11_passive(bytes(dat)) for src, dat in echoes):
        self._attrib_hold = 0            # attribution answered: the panda takes passive frames -> not the camera
    elif self._div_armed and not self.cam_brake and \
        any(int(src) == 192 and fca11_passive(bytes(dat)) for src, dat in echoes):
      self._div_streak += 1
      if self._div_streak >= FCA11_DIVERGENCE_PASSIVE_STREAK:
        self._divergence_event()
    # 0053 probation: the first FCA11_PROBATION_ECHOES actuating echoes after a resume also run a CUMULATIVE refusal
    # count (an accepted echo does not reset it). Fed only by real braking: no probe decel is ever sent for it.
    if self._probation_left > 0 and (accepted or (refused and self._actuating)):
      n = accepted + (refused if self._actuating else 0)
      self._probation_refused += refused if self._actuating else 0
      self._probation_left = max(0, self._probation_left - n)
      if self._probation_refused >= FCA11_PROBATION_REFUSED_CUT:
        self._probation_cut = True
        self._refused_cut = True
      if self._probation_left == 0:
        self._probation_cut = False   # the window closed: the ordinary consecutive rule (and its heal) owns the cut
    if accepted and self._probation_cut:
      # a probation trip is held until its window closes: an occasional accepted frame in a mostly refused wall is
      # exactly what the cumulative count exists to catch. (The pedal-fault heal below still applies: an accepted
      # actuating frame proves the panda's pedal cut is clear.)
      self._refused_streak = 0
      self._pedal_cut = False
    elif accepted:
      # An ACCEPTED ACTUATING echo (src 128, len 8, dat[1]!=0) is PROOF the panda is NOT latched: it accepted a
      # frame that only goes out while FCA11-long is armed AND its cut is clear. So it resets the refusal streak,
      # clears _refused_cut (the wall is gone) AND clears _pedal_cut (the pedal-fault latch cannot be live if the
      # panda is accepting our actuating frames). 0042 v2: this is the mirror's PROOF-BASED SELF-HEAL - the only
      # thing that clears _pedal_cut, and why a pre-arm over-latch (route 155) self-corrects at the first accepted
      # actuating echo instead of holding a phantom alert all drive. A PASSIVE accepted echo (dat[1]==0) is NOT
      # proof (150709 passive frames flowed on route 156 WITH the cut latched) and must not heal anything.
      self._refused_streak = 0
      self._refused_cut = False
      self._pedal_cut = False
      self._latch_clear_why = FCA11_LATCH_REASON_HEALED   # L5 C: log-only
    elif refused and self._actuating:
      # 16a: `refused` is zero here whenever the camera owns the tick's refusals (see _camera_owns_refusal, which also
      # zeroes the streak), so this increment can only ever count refusals the hand-back does NOT explain.
      was = self._refused_streak
      self._refused_streak += refused
      if self._refused_streak >= FCA11_REFUSED_STREAK_CUT:
        self._refused_cut = True
        # 0053 ATTRIBUTION: a refused ACTUATING frame is ambiguous (window, rate, gas hold-off ... or the panda's
        # cam_brake), a refused PASSIVE one is not. On the crossing into a wall, end the episode so the owed passive
        # close goes out (zero decel - the ESC was getting nothing from us anyway): accepted -> a real wall, the cut
        # stands; refused twice -> the panda is handing back to a camera brake we never saw -> divergence (resync).
        if was < FCA11_REFUSED_STREAK_CUT and self._div_armed and not self.cam_brake:
          self._attrib_hold = FCA11_ATTRIB_HOLD_FRAMES
    if self._pending_echo is None:
      return
    pending = self._pending_echo
    for src, dat in echoes:
      if bytes(dat) != pending:
        continue
      if int(src) == 192 and not self._actuating:
        # the close frame was REFUSED: the panda episode is STILL OPEN. Re-owe it (a later send slot retries).
        # 0035: never while braking again - re-owing then would force the live brake off for a slot (a silent
        # mid-brake truncation); the new episode's own release will owe its own close frame.
        self._echo_rejected = True
        self._release_pending = True
      self._pending_echo = None
      return

  # ---- 0053: camera hand-back + divergence guard ----

  def _cam_step(self, dat: bytes) -> None:
    """One bus-2 camera 0x38D through the hand-back state machine (the panda's hyundai_fca11_long_cam_step, released
    FCA11_CAM_QUIET_MARGIN frames later)."""
    if dat is None or len(dat) != 8:
      return
    if camera_braking(dat):
      if not self.cam_brake:
        self._refused_streak = 0         # refusals around the hand-back edge are the hand-back, not a wall
      self.cam_brake = True
      self._cam_quiet = 0
      self._cam_tail = 0                 # the hand-back itself owns them now; no tail is owed
    elif self._cam_quiet < FCA11_CAM_RESUME_FRAMES:
      self._cam_quiet += 1
      if self._cam_quiet >= FCA11_CAM_RESUME_FRAMES and self.cam_brake:
        self.cam_brake = False
        self._div_active = False         # a resync hold ends with the hand-back it adopted
        self._start_probation()
        # 16a: we released on OUR clock (camera frames), which can run ahead of the panda's (its ticks), so the panda may
        # still be handing back for up to its own quiet window: the camera keeps ownership of refusals until then.
        self._cam_tail = FCA11_CAM_RELEASE_TAIL_FRAMES
        # the FIRST host 0x38D after every release is a PASSIVE frame (the camera's idle shape, zero decel - not a
        # probe): it re-opens our stream cleanly at the panda AND is the divergence guard's evidence - the panda
        # refuses a well-formed passive frame ONLY while its own cam_brake still holds.
        self._release_pending = True

  def _start_probation(self) -> None:
    self._probation_left = FCA11_PROBATION_ECHOES
    self._probation_refused = 0
    self._probation_cut = False

  # ---- L5 X5: the sticky wall's burst record (log-only: nothing below gates a send or the pedal) ----

  def _burst_refused(self, frames) -> None:
    f = self._frame_last
    if self._burst is None:
      self._burst = {"first_frame": f, "last_frame": f, "n_refused": 0, "refused": [], "latched": False,
                     "latch_frame": None, "source": None, **self._burst_ctx}
    b = self._burst
    b["last_frame"] = f
    b["n_refused"] += len(frames)
    for d in frames:
      if len(b["refused"]) < FCA11_WALL_BURST_BYTES_MAX:
        b["refused"].append(d.hex())

  def _burst_surfaced(self, frame: int) -> None:
    """The wall has just surfaced (fca11_unavailable with the refused source): the takeover fires on this frame."""
    if self._burst is None:   # a probation trip across runs, or a restored latch: stamp what this frame knows
      self._burst = {"first_frame": frame, "last_frame": frame, "n_refused": 0, "refused": [], **self._burst_ctx}
    self._burst.update(latched=True, latch_frame=frame, source="probation" if self._probation_cut else "streak")

  @staticmethod
  def _burst_class(b) -> str:
    """The car layer's view of why the panda refused (the panda's own state is added by the superproject logger)."""
    if b.get("cam_brake") or b.get("cam_tail"):
      return "camera"
    if b.get("gas") or b.get("gas_holdoff") or b.get("gas_seen"):
      return "gas"
    s = b.get("since_long_on")
    if s is not None and s <= FCA11_WALL_ENGAGE_EDGE_FRAMES:
      return "engage_edge"
    return "unexplained"

  def _burst_step(self, long_active: bool, frame: int, gas: bool = False) -> None:
    b = self._burst
    if b is None:
      return
    # the panda sees a driver's gas edge before openpilot does (route 167 @607.5): a press at any point of the burst
    b["gas_seen"] = bool(b.get("gas_seen")) or bool(gas)
    quiet = frame - b["last_frame"] > FCA11_WALL_BURST_QUIET_FRAMES
    if not b["latched"]:
      if quiet:
        self._burst = None              # refusals stopped below the wall threshold: not a wall
      return
    if long_active and not quiet:
      return
    rec = {k: v for k, v in b.items() if k != "latched"}
    rec.update(end_frame=frame, dur_s=round((b["last_frame"] - b["first_frame"]) * 0.01 + 0.02, 3),
               cls=self._burst_class(b), sticky=True)
    self.wall_bursts.append(rec)
    self._burst = None
    carlog.warning("fca11 WALL burst " + " ".join(f"{k}={rec[k]}" for k in sorted(rec)))

  def pop_wall_bursts(self) -> list:
    """L5 X5: the finished wall-burst records since the last call (for the superproject logger, which adds the panda's
    own state). Bounded: at most FCA11_WALL_BURST_LOG_MAX are kept if nobody pops them."""
    out = list(self.wall_bursts)
    self.wall_bursts.clear()
    return out

  def _cut_source(self) -> int:
    """The FCA11_CUT_SOURCE_* bits that hold fca11_unavailable right now (0 = none)."""
    return ((FCA11_CUT_SOURCE_PEDAL if self._pedal_cut else 0) | (FCA11_CUT_SOURCE_REFUSED if self._refused_cut else 0) |
            (FCA11_CUT_SOURCE_DIVERGED if self._div_latched else 0))

  def restore_session_latch(self, cut_source: int = FCA11_CUT_SOURCE_PEDAL) -> bool:
    """L5 A (2026-12-12): re-raise the latch in a NEW controller instance of the SAME onroad session - card restarted
    while the panda's hyundai_fca11_long_cut (cleared only by hyundai_init, i.e. the next onroad session) may still be
    latched; without this the new instance starts clean and would let long engage into a panda that refuses every
    brake frame. Called once by the superproject before the first frame (fork/fca11_latch_hook.py, keyed on the
    session). It sets the SOURCES the record names (_pedal_cut / _refused_cut; a record without one -> the pedal
    source), so the restored latch clears exactly like an original one: on an accepted actuating echo only. It only
    ever ADDS a latch; a feature-off instance ignores it. Returns True when the latch was raised."""
    if not self.enabled:
      return False
    src = int(cut_source) & (FCA11_CUT_SOURCE_PEDAL | FCA11_CUT_SOURCE_REFUSED | FCA11_CUT_SOURCE_DIVERGED)
    if src & FCA11_CUT_SOURCE_REFUSED:
      self._refused_cut = True
      self._wall_sticky = True           # L5 X5: it had surfaced in the earlier card: sticky here too
    if src & FCA11_CUT_SOURCE_DIVERGED:
      self._div_latched = True           # 0083: and, like the original, nothing clears it before the next ignition
    if src & FCA11_CUT_SOURCE_PEDAL or not src:
      self._pedal_cut = True
    self.fca11_unavailable = True
    self.fca11_cut_source = self._cut_source()
    # L5 C: the reason says it was restored (not raised by a frame of this instance); no second edge on the first update
    self.fca11_latch_reason = FCA11_LATCH_REASON_RESTORED
    self.fca11_latch_detail = int(cut_source) & 0xFFFF
    self._latch_prev = True
    carlog.warning(f"fca11 latch RESTORED in a restarted card: cut_source={self.fca11_cut_source}")
    return True

  def _latch_edges(self, CC, CS, frame: int) -> None:
    """L5 C: write the latch REASON at the raise / clear edges of fca11_unavailable and log each edge once (carlog ->
    cloudlog, so the rlog carries the window evidence). Observability only: it reads the state, never writes a source."""
    now = bool(self.fca11_unavailable)
    if now and not self._latch_prev:
      if self._pedal_cut:
        # the STATE nibble of the first fault frame of the window (carstate_ext; the last STATE as a fallback)
        state = int(getattr(CS, "interceptor_fault_state", 0) or getattr(CS, "interceptor_state", 0) or 0)
        if self.pedal_guard:
          reason, n = FCA11_LATCH_REASON_PEDAL_GUARDED, int(getattr(CS, "interceptor_fault_run", 0) or 0)
        else:
          reason, n = FCA11_LATCH_REASON_PEDAL, int(getattr(CS, "interceptor_fault_frames", 0) or 0) or 1
        detail = ((state & 0xF) << 8) | min(max(n, 0), 0xFF)
      elif self._div_latched:
        reason, detail = FCA11_LATCH_REASON_DIVERGED, min(int(self._div_events), 0xFFFF)
      elif self._probation_cut:
        reason, detail = FCA11_LATCH_REASON_PROBATION, min(int(self._probation_refused), 0xFFFF)
      else:
        reason, detail = FCA11_LATCH_REASON_REFUSED, min(int(self._refused_streak), 0xFFFF)
      self.fca11_latch_reason, self.fca11_latch_detail = reason, detail
      carlog.warning(" ".join([
        "fca11 latch RAISED", f"reason={reason}", f"detail=0x{detail:04x}", f"cut_source={self.fca11_cut_source}",
        f"frame={frame}", f"pedal_state={int(getattr(CS, 'interceptor_state', 0) or 0)}",
        f"fault_frames={int(getattr(CS, 'interceptor_fault_frames', 0) or 0)}",
        f"fault_run={int(getattr(CS, 'interceptor_fault_run', 0) or 0)}", f"guard={self.pedal_guard}",
        f"vEgo={float(CS.out.vEgo):.2f}", f"gear={CS.out.gearShifter}", f"enabled={bool(CC.enabled)}",
        f"longActive={bool(CC.longActive)}", f"refused_streak={self._refused_streak}"]))
    elif self._latch_prev and not now:
      self.fca11_latch_reason = (self.fca11_latch_reason & 0x1F) | self._latch_clear_why
      carlog.warning(" ".join([
        "fca11 latch CLEARED", f"reason={self.fca11_latch_reason}", f"detail=0x{self.fca11_latch_detail:04x}",
        f"frame={frame}", f"vEgo={float(CS.out.vEgo):.2f}", f"gear={CS.out.gearShifter}"]))
    self._latch_clear_why = FCA11_LATCH_REASON_HEALED
    self._latch_prev = now

  def _divergence_event(self) -> None:
    """The panda refused passive frames while we believed the camera was not braking: adopt the panda's view (the
    stricter direction), raise the alert, latch on the FCA11_DIVERGENCE_LATCH_EVENTS-th event this ignition."""
    self._div_streak = 0
    self._div_events += 1
    self._div_active = True
    self._attrib_hold = 0
    self._refused_streak = 0             # the refusals were the panda's hand-back, not a wall
    self._refused_cut = False
    # L5 X5: the one clear a STICKY wall still takes - it was never a wall but the camera's hand-back, and a camera
    # hand-back must never latch until the next ignition (FORK rows 82/89, owner)
    self._wall_sticky = False
    self._latch_clear_why = FCA11_LATCH_REASON_CAMERA   # L5 C: log-only
    self.cam_brake = True
    self._cam_quiet = 0
    if self._div_events >= FCA11_DIVERGENCE_LATCH_EVENTS:
      self._div_latched = True

  def ingest_camera(self, CS, frame: int) -> None:
    """0053: feed EVERY bus-2 camera 0x38D of this tick to the hand-back state machine, in order. Runs once per
    controller frame, BEFORE observe_echo and update (create_gas_command calls it first; update() calls it itself if
    nobody did). Never gated on engagement or on longActive: the drive-14d divergence was exactly such a gate.

    Real path: CS.fca11_cam_frames (CarStateExt, every frame of the tick). Fallback for callers that only carry the
    freshest frame (CS.fca11_cam_frame): a non-braking frame counts once per 50 Hz send slot (the camera's own rate),
    a BRAKING-class frame counts on every controller frame (the stricter direction: a brake is never skipped)."""
    if self._cam_ingested_frame == frame:
      return
    self._cam_ingested_frame = frame
    if not self.enabled:
      return
    frames = getattr(CS, "fca11_cam_frames", None)
    if frames is None:
      cam = getattr(CS, "fca11_cam_frame", None)
      frames = [cam] if (cam is not None and (frame % FCA11_SEND_EVERY == 0 or camera_braking(cam[1]))) else []
    for _t, dat in frames:
      self._cam_step(bytes(dat))

  def _hold_nag_still(self, CS) -> bool:
    """CD3: a DEAD STOP - openpilot's standstill bit AND every one of the four wheels at rest.

    `CS.out.standstill` is only FL and RR (carstate.py:117). The strict signal is `CS.fca11_wheel_max_kph`, the FASTEST
    of the four wheels (carstate.py:127), which the real CarState populates whenever CP_SP.fca11Brake is on - the only
    case this countdown can run in. A double (or a CarState without the signal) returns False here rather than raising,
    and a fail-closed gate can only ever keep the countdown from starting, never start it early.
    """
    if not bool(getattr(CS.out, "standstill", False)):
      return False
    wheel_max = getattr(CS, "fca11_wheel_max_kph", None)
    if wheel_max is None:
      return False
    return float(wheel_max) <= FCA11_HOLD_NAG_STILL_KPH

  def _hold_nag_driven_away(self, CS) -> bool:
    """CD6: the latch's second clear - the DRIVER has driven the car away, on the gas, above 3 m/s.

    The red alert asks for the brake pedal, and the brake is what clears a latched car that is still stopped. A driver
    who wakes at "BRAKES RELEASED" and presses the GAS instead would otherwise drive off at speed under a PERMANENT
    red full-screen alert - and under the engage strip - until their next brake press.

    SPEED ALONE IS NOT EVIDENCE THAT A DRIVER IS THERE. A latched car with nobody in it gains speed on its own: a
    roll-away down a grade reaches FCA11_HOLD_NAG_CLEAR_V_MS in about 6 s at 0.5 m/s^2, and a backward roll reads
    EXACTLY like a forward one because the wheel speeds are unsigned (WHL_SPD11 is `@1+`). One bad wheel-speed frame
    reaches it too: the speed filter jumps to the raw mean on any change above 2 m/s, so a single frame of one wheel
    at 43.3 km/h at a standstill is vEgo 3.01 - and this latch is permanent, so one frame would end the alarm for
    good. Ending the alarm exactly while an unattended car is gaining speed is the worst possible moment. So the gas
    pedal is required as well: `gasPressed AND vEgo > FCA11_HOLD_NAG_CLEAR_V_MS`, which is a driver who is driving.

    WHY THE GAS PEDAL CANNOT BE OPENPILOT'S OWN COMMAND (this car runs the interceptor): `gasPressed` is the
    GAS_SENSOR (0x201/0x701) ADC of the DRIVER's pedal, assigned after carstate.py's EMS16 value and replacing it
    (carstate_ext.py:194-200). The pedal applies max(driver, openpilot) only at its DAC output, never on GAS_SENSOR
    (gas_interceptor.py:80-83), and while latched the car is disengaged so openpilot commands no throttle at all.
    The threshold is 420 raw counts against a measured foot-off rest of 353 +/- 12, i.e. ~4 % of travel - a foot
    actually on the pedal.

    On the recorded drives (2026-11-06, re-run by CD7 with the CORRECT per-extract column layout): 38 manual
    dead-stop launches cross 3.0 m/s on 195, 196, 197, 198, 199, 19b and 19c, and 38/38 have the gas pedal down at
    the crossing - 0 brake-only, 0 with neither pedal - so requiring the pedal costs 0 of the 38. Every gas launch
    held the gas for at least 98 consecutive frames past the crossing (min 98, max 2533). This was checked against
    the raw pedal signal itself (GAS_SENSOR 0x201/0x701, `(A+B)//2 > 420`): the gas column agrees with the raw ADC on
    99.9-100 % of carState frames on all six drives tested.
    (The earlier "24 launches - 14 with the gas, 10 with the brake" was a COLUMN SWAP, not a measurement: the two
    extractors store carState in opposite orders - `extract_seg.py` writes t, vEgo, aEgo, gasPressed, brakePressed,
    standstill (gas col 3) while `lane-R/extract197.py` writes t, vEgo, standstill, brakePressed, gasPressed, brake,
    gas (gas col 4) - and the first census read gas/brake from columns 3/4 on BOTH, i.e. brakePressed as the gas on
    the 197/198/199/19b/19c sets. With the right columns those 10 are gas launches too, and the count is 38 because
    the 197 set was never loaded.)

    FAIL CLOSED: a missing gasPressed, or a missing/non-numeric/non-finite vEgo, returns False. A signal we cannot
    read is not evidence that the driver has taken over, and this latch must never be released on a guess.
    """
    # the pedal FIRST: it is the "a driver is in the car" term, and an unreadable one must never count as pressed
    if not bool(getattr(CS.out, "gasPressed", False)):
      return False
    v = getattr(CS.out, "vEgo", None)
    if v is None:
      return False
    try:
      v = float(v)
    except (TypeError, ValueError):
      return False
    return math.isfinite(v) and v > FCA11_HOLD_NAG_CLEAR_V_MS

  def _hold_nag_step(self, CS, frame: int, dec_cmd: int) -> int:
    """0043-CD: the standstill hold countdown. Called on EVERY controller frame from _alerts() with the frame index and
    the level the law commanded this frame.

    Advance the clock only on a SENT frame (`frame % FCA11_SEND_EVERY == 0` - the only slot the law puts 0x38D on the
    wire) at >= FCA11_HOLD_NAG_MIN_LSB while we are holding the car at a DEAD STOP (CD3: all four wheels at rest, see
    `_hold_nag_still`); a SENT frame below the level does not advance it and does not reset it (a dip from 30 to 7
    mid-hold is still the same hold). Reset the COUNT on anything that ends the hold the timer is about: the car moves
    (any wheel) / standstill is lost, gear leaves D, driver gas, the panda marks the law unavailable, or we stop
    actuating (a released hold is not a hold - and the next one is a new episode with a new countdown).

    THE LATCH IS NOT PART OF THAT RESET. Once the count reaches FCA11_HOLD_NAG_EXPIRE_FRAMES the hold has expired:
    `_hold_expired` goes True and `hold_nag` becomes FCA11_HOLD_NAG_EXPIRED (4) for as long as the latch lasts, which
    is what makes the superproject disengage and the release path take the brakes off. The counter resets on the very
    frame openpilot disengages (we stop actuating) and the latch has to survive exactly that, so it is stored
    separately and is cleared ONLY by `CS.out.brakePressed` - not by gas alone, not by gear, not by the disengage, not
    by re-engaging and not by time - or (CD6) by the car being DRIVEN AWAY: the driver's gas pedal down AND
    `CS.out.vEgo` above FCA11_HOLD_NAG_CLEAR_V_MS, which is what takes the permanent red alert off a driver who
    accelerates instead of braking. A new ignition is a new instance (`__init__`).

    NOTHING here touches the level: the wire is identical with and without this function (pinned by test).
    """
    if not self.enabled:
      self._nag_frames = 0
      self._hold_expired = False
      self.hold_nag = FCA11_HOLD_NAG_NONE
      return FCA11_HOLD_NAG_NONE
    if bool(CS.out.brakePressed) or self._hold_nag_driven_away(CS):
      # the two clears: the driver's brake (what the red alert asks for), and a DRIVER who has driven away on the gas
      # above 3.0 m/s (`_hold_nag_driven_away`: gasPressed AND vEgo > FCA11_HOLD_NAG_CLEAR_V_MS - speed alone is not
      # a driver, a roll-away and a single wheel glitch reach 3 m/s too).
      self._hold_expired = False
    holding = bool(self._actuating and self._hold_nag_still(CS) and
                   not bool(CS.out.brakePressed) and not bool(CS.out.gasPressed) and
                   CS.out.gearShifter == structs.CarState.GearShifter.drive and not self.fca11_unavailable)
    if not holding:
      self._nag_frames = 0
      # THE LATCH IS DELIBERATELY NOT CLEARED HERE. This branch is what runs on the very frame the superproject
      # disengages (we stop actuating), which is exactly the reset the latch has to survive - see the docstring.
    elif frame % FCA11_SEND_EVERY == 0 and dec_cmd >= FCA11_HOLD_NAG_MIN_LSB:
      self._nag_frames += 1
      if self._nag_frames >= FCA11_HOLD_NAG_EXPIRE_FRAMES:
        self._hold_expired = True
    self.hold_nag = FCA11_HOLD_NAG_EXPIRED if self._hold_expired else hold_nag_level(self._nag_frames)
    return self.hold_nag

  def _passive_frame(self, CS, frame: int) -> list[CanData]:
    """One PASSIVE mirror frame (the camera's own idle shape: DecCmd 0, Prefill 0, Warn 0, CmdAct 0,
    DecCmdAct 0, fresh alive + CRC, every other byte the camera's).

    This is the clean release / hand-back frame the panda accepts while ``controls_allowed`` AND
    ``heartbeat_engaged`` (safety/modes/hyundai.h); it is what ENDS an actuation episode (the panda's
    rate reference drops to 0). Only sent on the FCA11_SEND_EVERY slot, same 50 Hz stream
    as the actuating frames, and only when a fresh camera frame is in hand (never a hardcoded frame -
    the mirror is always sourced from the latest bus-2 0x38D).
    """
    cam = getattr(CS, "fca11_cam_frame", None)
    if cam is None or len(cam[1]) != 8 or frame % FCA11_SEND_EVERY != 0:
      return []
    t_cam, dat = cam
    cam_alive = (dat[4] >> 3) & 0xF  # CR_FCA_Alive is 35|4 = byte4 bits 3-6
    m = Fca11MirrorFrame(dec_cmd=0, prefill=False, warn=0, cmd_act=False, dec_cmd_act=False)
    return [CanData(FCA11_ADDR, build_fca11_frame(dat, (cam_alive + 1) & 0xF, m), 0)]

  def sub_bite_gate(self, brake_sends: list[CanData], CS, frame: int, gas_on_wire: float) -> list[CanData]:
    """0038-excl (lane F): a SUB-BITE actuating frame is never SENT while this same frame commands throttle.

    THE CONSTRAINT IS PHYSICAL, so the host's law has to be consistent with it (owner rule: only physical/safety
    distinctions are allowed - this is one). opendbc/safety/modes/hyundai.h l.1152-1157 arms
    ``host_brake_active_ts`` on ANY actuating 0x38D - ``CR_VSM_DecCmd != 0 || FCA_CmdAct || CF_VSM_DecCmdAct ||
    CF_VSM_Prefill``, i.e. from 1 LSB - and l.1356-1361 then refuses every NON-ZERO ``GAS_COMMAND`` for the next
    ``HYUNDAI_FCA11_LONG_BRAKE_THROTTLE_EXCL_US`` = 100 ms. The pedal stream and the brake stream both run on the
    same 50 Hz slot and the pedal frame is appended FIRST (gas_interceptor.create_gas_command l.832-836), so every
    actuating frame is followed by a refused pedal frame 20 ms later. A 1-3 LSB episode is below the measured first
    bite (FCA11_FEEL_FIRST_LSB = 4 LSB = 1.00 m/s^2), so it does nothing physical while the throttle is HELD - but
    the panda still strips the throttle for it, and the comma pedal then times out (102 ms without an applied frame)
    into pass-through, i.e. the driver-felt dip the owner calls flutter. Measured through the real filter
    (lane-F/cp1_before.txt): a 250 ms / 3 LSB phantom refuses 17 pedal frames and drops the pedal output to exactly
    0 for 320 ms.

    So: below the bite, the brake rides on the COAST only (the engine-braking-first principle this law is built on).
    With the pedal at true zero the frame goes out unchanged (light braking over coast is untouched); with the pedal
    commanding gas the same slot carries the PASSIVE shape instead - level 0 on the wire, which does not arm the
    panda's window at all, so the throttle keeps flowing and NOTHING is refused. The law's own level, episode, trim
    and ramp state are untouched: only the wire frame differs, and ``_dec_last_sent`` is set to what the wire carries
    (0) so the next frame's +RATE_STEP clamp still matches the panda's reference.

    At/above the bite this is a no-op: ``gas_hold`` already forces the pedal to exactly 0 on those frames, so there
    is no throttle to refuse (a >= 4 LSB episode cuts the throttle exactly as before).
    """
    if not self.enabled or not brake_sends or int(frame) != int(self._frame_last):
      return brake_sends
    level = int(self._dec_last_sent)
    if level <= 0 or level >= FCA11_FEEL_FIRST_LSB:
      return brake_sends
    if not (float(gas_on_wire) > 0.):
      self._wire_arm(level)     # the frame goes out at 1-3 LSB: the panda's throttle window is armed by it
      return brake_sends
    passive = self._passive_frame(CS, frame)
    if not passive:
      # no fresh camera frame in hand: an episode cannot be open without one (ok requires it), so this is unreachable;
      # refuse to guess and leave the actuating frame as it is.
      return brake_sends
    self._dec_last_sent = 0     # the panda's rate reference is this PASSIVE frame now, not the level
    # 0040 v2 (review K3): the hysteresis reference is the BUS, so a withheld frame's 0 is what the quantiser must
    # compare against next time. `_cont_q_last` deliberately keeps the law's own level: it answers a NON-SEND frame
    # (`_cont_level`'s early return) and it is the down-step floor, and zeroing it here would close the episode on the
    # very next odd frame (`cont_dec = 0` -> `want_brake = False`) every time a sub-bite frame was muted.
    self._cont_q_bus = 0
    self.sub_bite_muted += 1
    return passive

  def _shape_reset(self) -> None:
    """0043 / 0037: arm a fresh episode - the float LSB accumulator starts at TRUE ZERO (there is no floor to sit on; the
    first level the slew may reach from 0 is 1 LSB), so an episode really does begin from "no brake", and the sent-frame
    counter is cleared. Called on disable and on the longActive-off exit."""
    self._shape_acc = 0.0
    self._shape_sent_n = 0
    self._track_reset()
    if getattr(self, "ss_clamp", False):
      # 0056: longActive off / disable end the clamp AND disarm it (the next stop it may serve is one the
      # car drives into under openpilot again). Floor state only - nothing the law reads.
      self._ss_engaged = False
      self._ss_handback = False
      self._ss_armed = False
      self._ss_frame = None
    if getattr(self, "sh_mode", FCA11_SH_MODE_OFF):
      # 0057: the same two events end the strong hold AND disarm it (a stop it may serve is one openpilot drives into
      # again); a staircase that was running is over for this ignition. Floor state only - nothing the law reads.
      self._sh_retire("reset")
      self._sh_armed = False
      self._sh_frame = None
      if self._sh_probe_state == "running":
        self._sh_probe_state = "done"      # a staircase interrupted mid-way is over for this ignition
      elif self._sh_probe_state == "settling":
        self._sh_probe_state = "idle"      # not started yet: the owner may simply try again
    if getattr(self, "eh_on", False):
      # 0070: the same three events end the engage-at-standstill floor and ARM it (the complement of the two rules above):
      # the next stop it may serve is one openpilot engages on, or stays engaged into, before the car moves at
      # >= FCA11_EH_REARM_V_MPS. Floor state only - nothing the law reads.
      self._eh_retire("reset")
      self._eh_armed = True
      self._eh_latched = False
      self._eh_gap = 0
      self._eh_log_stop_n = 0          # D11: a new stop: its first engagement line is always written
      if self._eh_starved:             # D15: the engagement ended with the floor waiting for an echo that never came
        self._eh_starved = False
        self._eh_log_noecho()
    if getattr(self, "fu", None) is not None:
      self.fu.reset()                  # 0082: the same three events end a firm-up and disarm it

  def _track_reset(self) -> None:
    """0035: a fresh episode for the feedback trim - no trim, no need history.

    0040: also forgets the wire quantiser's hysteresis reference (the next episode starts from 0, the level the wire
    is at when an episode ends), so a stale level can never be held into a new episode.
    """
    self._track_trim = 0.0
    self._track_hist = deque(maxlen=FCA11_TRACK_LAG_SENT + 1)
    self._cont_q_last = 0
    self._cont_q_bus = 0

  def _cont_level(self, accel_ask: float, v_kph: float, CS, frame: int, personality) -> int:
    """0070: the continuous law (`_cont_level_law`: the law + the 0056 clamp + the 0057 strong hold) with the
    engage-at-standstill hold floor as the OUTERMOST wire floor (the FCA11_EH_* block). Floor OFF: exactly
    `_cont_level_law`. While the floor's level is on the wire, the inner layers are computed with the level THEY put out last
    sent frame (`_eh_off_sent`) as their `_dec_last_sent` - restored before this returns - so none of them ever sees it."""
    if not self.eh_on:
      return self._cont_level_law(accel_ask, v_kph, CS, frame, personality)
    on_wire = bool(self._eh_engaged and int(self._dec_last_sent) == int(self._eh_wire))
    wire = self._dec_last_sent
    if on_wire:
      self._dec_last_sent = int(self._eh_off_sent)
    try:
      dec = int(self._cont_level_law(accel_ask, v_kph, CS, frame, personality))
    finally:
      if on_wire:
        self._dec_last_sent = wire
    if frame % FCA11_SEND_EVERY != 0:
      # a NON-send frame re-offers the level last SENT: the floor's while it is engaged AND still on the wire (the 0056 /
      # 0057 rule), so `want_brake` holds the episode on the frame between two sent ones
      return max(dec, int(self._eh_wire)) if on_wire else dec
    return self._eh_step(dec, CS, frame)

  def _cont_level_law(self, accel_ask: float, v_kph: float, CS, frame: int, personality) -> int:
    """0037: the ONE continuous brake level for one frame (DESIGN.md lane-E §4). Returns the raw CR_VSM_DecCmd.

    need -> brake_need (§3: demand above the measured coast) -> personality GAIN -> the brake's own plant inverse ->
    feedback trim -> the stop-band blend -> ONE jerk slew (2.0 m/s^3 up, 2x down, <= 3 LSB/frame, <= the panda's
    +RATE_STEP over the last accepted frame) -> round at the wire. No debounce, no threshold, no latch, no tier cap,
    no floor: 0 is a legal level (it means "no friction brake", and the gas side is then at its true zero coast).

    ``accel_ask`` is the MERGED ask the planner asked for this frame (negative = brake, closing-lead demand included).
    State advances only on the 50 Hz SENT slot; a non-send frame re-offers the accumulator (not transmitted).
    """
    if not self._actuating and self._shape_acc <= 1e-9:
      # at rest between episodes: the accumulator is exactly 0 (it can only be here when an episode ended, since the
      # slew stops AT its target), so the trim and the lag line restart with the next episode. While a ramp is still
      # sub-1-LSB it is NOT reset - that is the continuous start of the next episode, not a new bucket.
      self._track_reset()
    if frame % FCA11_SEND_EVERY != 0:
      # 0040 v2 (review K1): a NON-SEND frame re-offers the level last SENT, not a fresh quantisation of the
      # accumulator. Re-quantising here returned a level the wire does not carry (the onset clamp and the down-step
      # clamp both hold the wire away from `_shape_acc`), and `cont_dec` feeds `want_brake = cont_dec > 0` on EVERY
      # frame - so a stale recomputation could open or hold an episode on a frame that sends nothing.
      base = int(self._cont_q_last)
      if self.ss_clamp and self._ss_engaged and int(self._base_last_sent()) == int(self._ss_wire):
        # 0056: re-offer the level last SENT, which is the clamp's while it is engaged AND still on the wire (a veto or
        # a passive close since then rewrote `_dec_last_sent`, and the law's own answer is then the only one). The floor
        # only exists while the law's own level is >= 4, so `want_brake` is decided exactly as without it.
        base = max(base, int(self._ss_wire))
      if self.sh_mode and self._sh_engaged and int(self._dec_last_sent) == int(self._sh_wire):
        # 0057: the same rule one layer up - the strong hold's level while it is engaged AND still on the wire. It only
        # exists while the law's own level is >= 30, so `want_brake` is decided exactly as without it.
        base = max(base, int(self._sh_wire))
      return base
    v = max(0.0, float(v_kph) / 3.6)
    standstill = bool(getattr(CS.out, "standstill", False))
    need = max(0.0, -float(accel_ask))
    bn = fca11_cont_brake_need(need, v)
    # M4 (review): the trim is NOT zeroed on `bn <= 0`. Around the coast handover the plan dithers at 2-4 Hz across
    # need == coast(v), so zeroing on every zero-demand frame disarmed the only closed loop on this actuator and
    # restarted it from its 0.5 s delay exactly at the 1-3 LSB levels whose gain is least known. It cannot wind up
    # (its update is gated on bn > 0), it is not APPLIED while bn <= 0 (the target below is 0, so the level walks down),
    # and it IS dropped when the episode genuinely closes - `_track_reset()` at the top of the next frame, which is
    # what actually killed the phantom hold this guard was first added for.
    self._track_hist.append(bn)
    prev = float(self._shape_acc)
    # feedback trim: the same numbers as 0035 (KI 8, +12/-6, 0.5 s delay, 0.3 s lag), but compared in the brake's OWN
    # domain - what the pads delivered is the measured net decel MINUS the coast the engine is already providing - and
    # only while there IS a demand to correct (see above). `_shape_sent_n` counts SENT frames that actually carried a
    # level, so the 0.5 s delay is 0.5 s of real braking, not of sitting at 0.
    # 0040: the trim is ON in this slice (FCA11_CONT_TRIM_ENABLED = True, the 0037 path byte-identical to shipped).
    # With the flag False it never integrates and (below) is never added, so it contributes EXACTLY zero and the level
    # is a pure function of the demand. See the FCA11_CONT_TRIM_ENABLED block.
    if (FCA11_CONT_TRIM_ENABLED and bn > 0.0 and self._shape_sent_n >= FCA11_TRACK_FB_DELAY_SENT
            and len(self._track_hist) > FCA11_TRACK_LAG_SENT):
      delivered_b = max(0.0, -float(getattr(CS.out, "aEgo", 0.0)) - fca11_cont_coast(v))
      err = self._track_hist[0] - delivered_b
      ceil_now = float(FCA11_CONT_CEIL_LSB)
      if not ((err > 0.0 and prev >= ceil_now - 0.5) or (err < 0.0 and prev <= 0.5)):
        self._track_trim += FCA11_TRACK_KI * err * FCA11_SHAPE_SENT_DT
        self._track_trim = max(-FCA11_TRACK_TRIM_DOWN, min(FCA11_TRACK_TRIM_UP, self._track_trim))
    if bn > 0.0:
      # 0040-nz: the UNTRIMMED demand, in LSB - the feed-forward half of the target. Everything that decides whether this
      # frame still brakes (the zero-snap in the quantiser, and the floor below) is decided on THIS value; the trim is
      # added afterwards and may only refine the level.
      untrimmed = fca11_cont_lsb(fca11_cont_gain(personality) * bn)
      target = untrimmed + (self._track_trim if FCA11_CONT_TRIM_ENABLED else 0.0)
    else:
      # M4: no demand -> target 0 whatever the held trim says, so the level walks down (no phantom hold) while the
      # trim itself survives the handover for the next real ask.
      untrimmed = 0.0
      target = 0.0
    # the stop/hold band is a BLEND now: the creep floor (or the standstill hold) fades in over 3->5 km/h instead of
    # swapping the law at 3 km/h. Only while the demand is a stop demand (bn > 0) - the planner asking to move must
    # release, exactly like the panda's gas/brake exclusion does.
    bw = fca11_cont_band_weight(v_kph)
    if bw > 0.0 and bn > 0.0:
      hold = float(fca11_standstill_hold_lsb()) if standstill else float(FCA11_CONT_HOLD_FLOOR_LSB)
      target = (1.0 - bw) * target + bw * max(target, hold)
    target = max(0.0, min(float(FCA11_CONT_CEIL_LSB), target))
    # FAST LAUNCH RELEASE: on a positive planner ask from a standstill hold, drop the hold at the panda's own per-frame
    # rate (HYUNDAI_FCA11_LONG_RATE_STEP) until the level is <= 3 LSB. The caller's ok/withhold/brake_now gates already
    # excluded driver taps, camera braking and the emergency path. The rule is OFF by default; OFF leaves every number below
    # byte-identical.
    launch_release = bool(FCA11_FAST_LAUNCH_RELEASE_ENABLED and float(accel_ask) > 0.0 and standstill and prev > 3.0)
    # 0040-nz (lane N): a CORRECTION term must refine a level, never END an episode. The trim is a feedback term on the
    # level, so while a level is on the wire it may lower it to the weakest actuating step (1 LSB) but not to 0 as long
    # as the UNTRIMMED demand is still asking for the pads: an untrimmed demand of >= 0.5 LSB is exactly what
    # `fca11_cont_qhyst` refuses to zero-snap, so the sum is floored at 1 LSB on that same condition. Measured cause of
    # the 11 isolated zeros in 195/196 (lane L): the trim's down-rail (-0.2 .. -6.0 LSB) walked a 0.37..0.50 LSB target
    # below the snap, the last level released, the episode closed, `_track_reset()` zeroed the trim and the SAME ask
    # re-opened at 1 LSB one frame later - a 20 ms brake-off blip on the wire per occurrence.
    # `_cont_q_last > 0` is the "a level is actually being held" half, and it is NOT cosmetic: a level of 0 has nothing
    # to refine, and without it the floor also raises the OPENING threshold from 1.0 LSB (the band holds 0 until the
    # target is a full LSB away) to 0.5 LSB, i.e. this fix would start episodes slice 1a never starts (measured: 5
    # isolated zeros instead of 1 on the 23 windows).
    # NOT confined to the sub-1-LSB regime (lane W, review D2 - the earlier "byte-identical opening path" claim was
    # false): holding an episode open also changes the trim's own walk, so later levels differ too. Measured against
    # slice 1a: brake-on 95.4 -> 105.2 s (195/196) and 211.2 -> 233.6 s (197); time at level 1 16.7 -> 30.9 s and
    # 32.0 -> 61.5 s; 23 / 42 frames above 0 where 1a sends 0; levels up to 16 differ. What IS unchanged is the
    # release: below 0.5 LSB of untrimmed demand nothing is floored and the target walks to 0 exactly as 1a does.
    if FCA11_CONT_TRIM_ENABLED and untrimmed >= 0.5 and int(self._cont_q_last) > 0:
      if target < 1.0:
        # 0040-nz3 (lane W, review D1): BACK-CALCULATE the trim from the correction actually applied. Without this the
        # floor holds `_shape_acc` at 1.0, so the trim's own anti-windup guard above (`err < 0 and prev <= 0.5`) can
        # never fire: the trim integrates to its -6 rail while the level sits on the floor, and the next real demand
        # starts 4-8 LSB short of slice 1a for 1-3 s (195 t=11022-11025: 1,1,2,4,8,11,15 where 1a sends
        # 5,6,8,10,12,16,20). The applied correction here IS `1.0 - untrimmed` - that is what the floor puts on the
        # wire - so the integrator state is pinned to it (the textbook back-calculation). A no-op whenever the floor
        # does not bind (`target >= 1.0` implies the trim is already above `1.0 - untrimmed`).
        self._track_trim = max(self._track_trim, 1.0 - untrimmed)
      target = max(target, 1.0)
    rate = FCA11_CONT_JERK * FCA11_SHAPE_SENT_DT / fca11_cont_slope(prev)
    step = float(HYUNDAI_FCA11_LONG_RATE_STEP)
    if target >= prev:
      new_acc = min(target, prev + min(step, rate))
    else:
      if launch_release:
        # panda's own per-frame rate down to <= 3 LSB (then normal release closes the next frame).
        new_acc = max(0.0, prev - step)
      else:
        new_acc = max(target, prev - min(step, FCA11_CONT_JERK_DOWN_MULT * rate, float(FCA11_CONT_DOWN_STEP_LSB)))
    new_acc = max(0.0, new_acc)
    self._shape_acc = new_acc
    # 0040 v2: the WIRE quantiser (see the block below). The slew above stays continuous, and the demand is untouched.
    # 0040: the WIRE quantiser rounds with a one-LSB hysteresis band against the level the BUS last carried
    # (`_cont_q_bus`, not `_cont_q_last`: a sub-bite frame withheld by sub_bite_gate put 0 on the wire, and the physical
    # band the ESC holds is around THAT). Then the two wire limits the law already owed, in this order:
    #   1. the down-step clamp (FCA11_CONT_DOWN_STEP_LSB = 3 per sent frame) - a property of OUR law;
    #   2. the panda's +RATE_STEP onset gate - OUTERMOST (review K3). It is the firmware's own reference, computed from
    #      the last frame it ACCEPTED (`_dec_last_sent`, updated at the send site of THIS function's caller, l.3941,
    #      i.e. after this law and before the 0038 sub-bite substitution), so it must be the LAST word: applied first it
    #      was raised again by the down clamp (v1 could emit `_dec_last_sent + 4 + 1` after an episode closed with a
    #      non-zero wire level, and the panda refused the frame -> _refused_cut -> fca11Unavailable).
    prev_wire = int(self._cont_q_last)
    dec = fca11_cont_qhyst(new_acc, self._cont_q_bus)
    # FAST LAUNCH RELEASE: the down-step clamp is the comfort-ramp limit (3 LSB / sent frame); during a launch release we
    # drop at the panda's own +4 rate instead, so the clamp must allow a 4-LSB step. OFF path is unchanged.
    down_step = int(HYUNDAI_FCA11_LONG_RATE_STEP) if launch_release else int(FCA11_CONT_DOWN_STEP_LSB)
    dec = max(dec, prev_wire - down_step)
    # 0056: while the standstill clamp is engaged the wire carries the clamp's level, so the law's own panda-gate
    # reference is the level the LAW put on the wire last sent frame (`_ss_off_sent`) - exactly the `_dec_last_sent` it
    # would have had without the clamp. OFF (and whenever the floor is not engaged): `_dec_last_sent`, byte for byte.
    # 0057: `_base_last_sent()` is `_dec_last_sent` byte for byte unless the strong hold is engaged and on the wire, when
    # it is the level the law + clamp put out under it (so neither of them ever sees the strong hold's level).
    ref_sent = self._ss_off_sent if (self.ss_clamp and self._ss_engaged and
                                     int(self._base_last_sent()) == int(self._ss_wire)) else self._base_last_sent()
    dec = min(dec, ref_sent + HYUNDAI_FCA11_LONG_RATE_STEP)
    dec = max(0, int(dec))
    self._cont_q_last = dec
    self._cont_q_bus = dec     # sub_bite_gate zeroes this on a frame it withholds (the wire then carries 0)
    if dec > 0:
      self._shape_sent_n += 1     # SENT frames that carried a level (the trim's 0.5 s delay is real braking time)
    if self.ss_clamp:
      # 0056: the standstill clamp - a floor on the WIRE level only; everything above (the law's state) is already final.
      dec = self._ss_clamp_step(dec, bn, bw, standstill, CS, frame)
    if self.sh_mode:
      # 0057: the strong standstill hold - a second floor on the WIRE level only, over the law + clamp (both final).
      dec = self._sh_step(dec, bn, bw, standstill, CS, frame)
    return dec

  def _base_last_sent(self) -> int:
    """0057: the `_dec_last_sent` the law and the 0056 clamp would hold WITHOUT the strong hold. While the strong hold is
    engaged and its level is still the one on the wire, that is what the law + clamp put out under it (`_sh_off_sent`);
    otherwise - always with the setting OFF - it is `_dec_last_sent` itself, so OFF is byte-for-byte today's law."""
    if self.sh_mode and self._sh_engaged and int(self._dec_last_sent) == int(self._sh_wire):
      return int(self._sh_off_sent)
    return self._dec_last_sent

  def _ss_retire(self) -> None:
    """0056: end an engaged floor; the wire is the law's own level from this frame on (nothing of the law is touched)."""
    self._ss_engaged = False
    self._ss_handback = False
    self._ss_lvl = 0.0
    self._ss_wire = 0

  def _ss_watch(self, CS, accel: float) -> None:
    """0056: run on EVERY longActive controller frame, before any veto or send-slot gate, so no frame of a launch request
    or a driver input can be missed by the clamp (the law itself only advances on the 50 Hz send slot):
      * moving (no standstill flag, vEgo >= FCA11_SS_CLAMP_REARM_V_MPS): an engaged floor is handed back to the law on
        the next sent frame (it never brakes a car that is really moving), and the next stop may clamp once;
      * at a standstill, the planner asking to move (the law's own `bn <= 0`) or the driver's gas / brake: disarm for
        the rest of this stop and hand an engaged floor back to the law on the next sent frame (whose law level is
        computed exactly as without the clamp), so the launch is byte-identical to today's from there on."""
    if self._ss_fault:
      return
    try:
      v = float(CS.out.vEgo)
      if not math.isfinite(v):
        self._ss_armed = False
        self._ss_handback = True
        return
      standstill = bool(getattr(CS.out, "standstill", False))
      if (not standstill) and v >= FCA11_SS_CLAMP_REARM_V_MPS:
        # really moving (well above the 0.12-0.30 m/s of a slip): not a stop any more - hand an engaged floor back to
        # the law, and let the next stop clamp once
        self._ss_armed = True
        if self._ss_engaged:
          self._ss_handback = True
      move_ask = fca11_cont_brake_need(max(0.0, -float(accel)), max(0.0, v)) <= 0.0
      if standstill and (move_ask or bool(CS.out.gasPressed) or bool(CS.out.brakePressed)):
        self._ss_armed = False
        if self._ss_engaged:
          self._ss_handback = True
    except Exception:  # noqa: BLE001 - the clamp may only ever fall back to today's law
      self._ss_fault = True
      self.ss_clamp_faults += 1
      self._ss_armed = False
      self._ss_handback = True

  def _ss_clamp_step(self, dec_off: int, bn: float, bw: float, standstill: bool, CS, frame: int) -> int:
    """0056: the wire level for one SENT frame of the continuous law with the standstill clamp ON (see FCA11_SS_CLAMP_*).

    ``dec_off`` is the law's own level for this frame, computed exactly as without the clamp. Returns ``dec_off`` or a
    floor above it. FAIL-SAFE: any exception latches the clamp off for the ignition and returns ``dec_off``.
    """
    if self._ss_fault:
      self._ss_retire()
      return int(dec_off)
    try:
      return self._ss_clamp_step_checked(int(dec_off), float(bn), float(bw), bool(standstill), CS, int(frame))
    except Exception:  # noqa: BLE001 - the clamp may only ever fall back to today's law
      self._ss_fault = True
      self.ss_clamp_faults += 1
      self._ss_retire()
      self._ss_armed = False
      return int(dec_off)

  def _ss_clamp_step_checked(self, dec_off: int, bn: float, bw: float, standstill: bool, CS, frame: int) -> int:
    contiguous = self._ss_frame is not None and (frame - self._ss_frame) == FCA11_SEND_EVERY
    self._ss_frame = frame
    if self._ss_engaged and int(self._base_last_sent()) != int(self._ss_wire):
      # something other than the clamp rewrote the wire reference since the last sent frame (a passive close, a refused
      # echo's re-ramp, a longActive drop): today's law owns the wire - `_cont_level` already used `_dec_last_sent`
      # for this frame's gate (see ref_sent there), exactly as without the clamp
      self._ss_retire()
      contiguous = False
    v = float(CS.out.vEgo)
    if not math.isfinite(v):
      # a speed we cannot read is not a stop: today's law, and no clamp until the car has moved again
      self._ss_retire()
      self._ss_armed = False
      return dec_off
    if (not standstill) and v >= FCA11_SS_CLAMP_REARM_V_MPS:
      self._ss_armed = True            # the car is really moving: the next stop may clamp once
    if standstill and bn <= 0.0:
      self._ss_armed = False           # the planner asked to move at this stop: hands off until the car has moved again
    hold = float(min(int(FCA11_CONT_CEIL_LSB), int(fca11_standstill_hold_lsb())))
    # the stop demand the law's own hold blend serves (bn > 0, stop band), a level the ESC actually bites on (>= 4 LSB:
    # never the sub-bite range the throttle gate owns), no driver input, gear D. `ok` (every veto) already holds - this
    # function only runs inside _cont_level, which update() calls only when it does.
    clean = bool(bn > 0.0 and bw > 0.0 and dec_off >= FCA11_FEEL_FIRST_LSB and
                 not bool(CS.out.gasPressed) and not bool(CS.out.brakePressed) and
                 CS.out.gearShifter == structs.CarState.GearShifter.drive)
    trigger = bool(standstill and v <= FCA11_SS_CLAMP_V_MPS)
    if not self._ss_engaged:
      if not (self._ss_armed and clean and trigger and contiguous and dec_off < hold) or self._ss_handback:
        self._ss_handback = False
        return dec_off
      self._ss_armed = False           # once per stop
      self._ss_engaged = True
      self._ss_since = frame
      self._ss_lvl = float(dec_off)
      self.ss_clamp_engagements += 1
    elif not (clean and contiguous) or self._ss_handback:
      # no stop demand any more (the planner asks to move), driver input, gear, a sub-bite law level, a gap in the
      # sent frames, or _ss_watch saw a move ask / a pedal at this stop on any frame since the last sent one: today's
      # law owns this frame - the SAME frame, so a launch is byte-identical from here on
      self._ss_retire()
      return dec_off
    lvl = float(self._ss_lvl)
    if (frame - self._ss_since) < FCA11_SS_CLAMP_MAX_FRAMES:
      if trigger:
        lvl = min(hold, float(self._base_last_sent()) + float(FCA11_SS_CLAMP_STEP_LSB))   # up at the panda's +4, to the hold
    else:
      # bounded: a floor the law has not reached in FCA11_SS_CLAMP_MAX_S (the car kept rolling under a stop demand)
      # decays at the law's own down-slew toward the law instead of being held indefinitely
      lvl -= min(float(HYUNDAI_FCA11_LONG_RATE_STEP), FCA11_CONT_JERK_DOWN_MULT * FCA11_CONT_JERK * FCA11_SHAPE_SENT_DT /
                 fca11_cont_slope(lvl), float(FCA11_CONT_DOWN_STEP_LSB))
    # the panda's onset gate on the REAL wire (the last level actually sent), the 30-step hold, and never below the law
    lvl = min(lvl, float(self._base_last_sent() + HYUNDAI_FCA11_LONG_RATE_STEP), hold)
    out = int(math.floor(lvl + 0.5))
    if out <= dec_off:
      self._ss_retire()                # the law has reached the floor: the two are equal, so there is no step
      return dec_off
    self._ss_lvl = lvl
    self._ss_wire = out
    self._ss_off_sent = dec_off        # what the law itself would have put on the wire (its gate reference next frame)
    self.ss_clamp_frames += 1
    return out

  # ---- 0057: the strong standstill hold (FCA11_SH_* block) ----

  def _sh_retire(self, reason: str = "") -> None:
    """0057: end an engaged strong hold; the wire is the law + clamp's own level from this frame on (nothing of theirs
    is touched)."""
    if self._sh_engaged:
      self._sh_end_reason = str(reason)
    if self.sh_mode == FCA11_SH_MODE_PROBE and self._sh_probe_state == "running":
      # mode 2: ANYTHING that ends a running staircase ends it for this ignition (it is never resumed or restarted)
      self._sh_probe_end(str(reason))
    self._sh_engaged = False
    self._sh_handback = False
    self._sh_lvl = 0.0
    self._sh_wire = 0

  def _sh_probe_end(self, reason: str) -> None:
    """0057 mode 2: the staircase is over for this ignition (completed or aborted: `sh_probe_end_reason`)."""
    if self._sh_probe_state == "done":
      return
    self._sh_probe_state = "done"
    self.sh_probe_end_reason = str(reason)

  def _sh_off_for_ignition(self) -> bool:
    """0057: True once anything has switched the strong hold off for the rest of this ignition."""
    return bool(self._sh_fault or self._sh_ack_latch or
                (self.sh_mode == FCA11_SH_MODE_PROBE and self._sh_probe_state == "done"))

  def _sh_watch(self, CS, accel: float) -> None:
    """0057: run on EVERY longActive controller frame, before any veto or send-slot gate (the 0056 watcher's twin), so
    no frame of a launch request or a driver input can be missed (the law only advances on the 50 Hz send slot):
      * really moving (no standstill flag, vEgo >= FCA11_SH_REARM_V_MPS): an engaged floor is handed back on the next
        sent frame, and the next stop may engage once;
      * the planner asking to move (the law's own bn <= 0), its raw ask above FCA11_SH_HOLD_ASK_MPS2, or the driver's gas
        or brake: an engaged floor is handed back on the next sent frame and this stop is over for it; at a standstill
        a move request or a pedal also disarms a stop it has not engaged on yet (exactly the 0056 rule).
    Mode 2 additionally records the fastest speed of the ignition (the guard that keeps the staircase off the road)."""
    if self._sh_fault:
      return
    try:
      v = float(CS.out.vEgo)
      if not math.isfinite(v):
        self._sh_armed = False
        self._sh_handback = True
        return
      self._sh_vmax_seen = max(self._sh_vmax_seen, v)
      standstill = bool(getattr(CS.out, "standstill", False))
      if (not standstill) and v >= FCA11_SH_REARM_V_MPS:
        self._sh_armed = True
        if self._sh_engaged:
          self._sh_handback = True
      move_ask = fca11_cont_brake_need(max(0.0, -float(accel)), max(0.0, v)) <= 0.0
      soft_ask = float(self._planner_ask) > FCA11_SH_HOLD_ASK_MPS2
      pedal = bool(CS.out.gasPressed) or bool(CS.out.brakePressed)
      if standstill and (move_ask or pedal):
        self._sh_armed = False
      if self._sh_engaged and (move_ask or soft_ask or pedal):
        self._sh_armed = False
        self._sh_handback = True
        if self.sh_mode == FCA11_SH_MODE_PROBE and self._sh_probe_state == "running":
          # mode 2: a move ask, an eased ask or a pedal ends the staircase for this ignition on THIS frame (a pedal is
          # also a production veto, so the law sends nothing above itself until it is gone anyway)
          self._sh_probe_end("pedal" if pedal else ("move_ask" if move_ask else "eased_ask"))
    except Exception:  # noqa: BLE001 - the strong hold may only ever fall back to today's law
      self._sh_fault = True
      self.sh_faults += 1
      self._sh_armed = False
      self._sh_handback = True

  def _sh_step(self, dec_in: int, bn: float, bw: float, standstill: bool, CS, frame: int) -> int:
    """0057: the wire level for one SENT frame of the continuous law with the strong hold ON (see FCA11_SH_*).

    ``dec_in`` is the law + clamp level for this frame, computed exactly as without the strong hold. Returns ``dec_in``
    or a floor above it. FAIL-SAFE: any exception latches it off for the ignition and returns ``dec_in``.
    """
    if self._sh_off_for_ignition():
      self._sh_retire("off")
      return int(dec_in)
    try:
      return self._sh_step_checked(int(dec_in), float(bn), float(bw), bool(standstill), CS, int(frame))
    except Exception:  # noqa: BLE001 - the strong hold may only ever fall back to today's law
      self._sh_fault = True
      self.sh_faults += 1
      self._sh_retire("fault")
      self._sh_armed = False
      return int(dec_in)

  def _sh_probe_abort(self, CS, v: float, standstill: bool) -> str:
    """0057 mode 2: the staircase's stop rule - the reason to abort this frame, or "" to go on."""
    if v > FCA11_SH_PROBE_ABORT_V_MPS or not standstill:
      return "probe_motion"
    if not bool(getattr(CS, "fca11_esc_standstill", False)):
      return "probe_esc_standstill"
    if (self.brake_now or self.fca11_unavailable or self.camera_braking_alert or self.fca11_divergence or
        self.hold_nag != FCA11_HOLD_NAG_NONE):
      return "probe_alert"
    return ""

  def _sh_target(self, CS, v: float, standstill: bool, hold_now: bool) -> float | None:
    """0057: this sent frame's target level, or None = nothing above the law this frame. Mode 1: FCA11_SH_CEIL_LSB.
    Mode 2 advances the one-per-ignition staircase: idle -> settling (the law's own hold at a real standstill for
    FCA11_SH_PROBE_SETTLE_SENT consecutive sent frames) -> running (FCA11_SH_PROBE_STEPS, FCA11_SH_PROBE_DWELL_SENT each)
    -> done. ``hold_now`` = every engage condition holds on this frame (real standstill, clean, acked, law at its hold)."""
    if self.sh_mode == FCA11_SH_MODE_ON:
      return float(FCA11_SH_CEIL_LSB)
    st = self._sh_probe_state
    if st == "running" and not self._sh_engaged:
      self._sh_probe_end("lost")           # belt and braces: a running staircase that lost the wire is over
      st = self._sh_probe_state
    if st == "done":
      return None
    if self._sh_vmax_seen > FCA11_SH_PROBE_MAX_V_SEEN_MPS:
      # driven this ignition: the staircase is a PARKED test and never runs on the road
      self._sh_probe_end("driven")
      return None
    if st in ("idle", "settling"):
      if not hold_now or self._sh_probe_abort(CS, v, standstill):
        self._sh_probe_state, self._sh_probe_n = "idle", 0
        return None
      self._sh_probe_state = "settling"
      self._sh_probe_n += 1
      if self._sh_probe_n < FCA11_SH_PROBE_SETTLE_SENT:
        return None
      self._sh_probe_state, self._sh_probe_i, self._sh_probe_n = "running", 0, 0
    # running
    self._sh_probe_n += 1
    if self._sh_probe_n > FCA11_SH_PROBE_DWELL_SENT:
      self._sh_probe_i += 1
      self._sh_probe_n = 1
      if self._sh_probe_i >= len(FCA11_SH_PROBE_STEPS):
        self._sh_probe_end("complete")
        return None
    return float(FCA11_SH_PROBE_STEPS[self._sh_probe_i])

  def _sh_step_checked(self, dec_in: int, bn: float, bw: float, standstill: bool, CS, frame: int) -> int:
    contiguous = self._sh_frame is not None and (frame - self._sh_frame) == FCA11_SEND_EVERY
    self._sh_frame = frame
    if self._sh_engaged and int(self._dec_last_sent) != int(self._sh_wire):
      # something else rewrote the wire reference since the last sent frame (a passive close, a refused echo's re-ramp,
      # a longActive drop): the law owns the wire, and `_base_last_sent()` already handed the law + clamp the real
      # `_dec_last_sent` for this frame, exactly as without the strong hold
      self._sh_retire("wire")
      self._sh_armed = False
      contiguous = False
    v = float(CS.out.vEgo)
    if not math.isfinite(v):
      self._sh_retire("speed")
      self._sh_armed = False
      return dec_in
    if (not standstill) and v >= FCA11_SH_REARM_V_MPS:
      self._sh_armed = True              # really moving: the next stop may engage once
      if self._sh_engaged:
        self._sh_retire("moving")
        return dec_in
    if standstill and bn <= 0.0:
      self._sh_armed = False             # the planner asked to move at this stop: hands off until the car has moved
    hold = int(min(int(FCA11_CONT_CEIL_LSB), int(fca11_standstill_hold_lsb())))
    acked = bool(getattr(CS, "fca11_esc_ack", False))
    # the stop demand the law's own hold blend serves, the planner still asking to stay stopped, no driver input, gear
    # D. `ok` (every veto) already holds - this runs only inside _cont_level, which update() calls only when it does.
    clean = bool(bn > 0.0 and bw > 0.0 and float(self._planner_ask) <= FCA11_SH_HOLD_ASK_MPS2 and
                 not bool(CS.out.gasPressed) and not bool(CS.out.brakePressed) and
                 CS.out.gearShifter == structs.CarState.GearShifter.drive)
    trigger = bool(standstill and v <= FCA11_SH_V_MPS)
    # engage only on top of the law's OWN hold: the 0056 floor retired, the law + clamp at >= 30, the ESC executing it
    hold_now = bool(clean and trigger and contiguous and acked and dec_in >= hold and
                    not (self.ss_clamp and self._ss_engaged))
    if self._sh_engaged and self.sh_mode == FCA11_SH_MODE_PROBE:
      why = self._sh_probe_abort(CS, v, standstill)
      if why:
        self._sh_probe_end(why)
        self._sh_retire(why)
        return dec_in
    if self._sh_engaged and not acked:
      # the ESC stopped acknowledging while we asked for more than the law: back to the law's level now, and stay there
      # for the rest of the ignition (an ESC that does not execute our request is not braking at all)
      self._sh_ack_latch = True
      self._sh_retire("ack")
      return dec_in
    if self._sh_engaged and (not (clean and contiguous) or self._sh_handback or
                             (frame - self._sh_since) >= FCA11_SH_MAX_FRAMES):
      # the planner asks to move / eased its ask, driver input, gear, a gap in the sent frames, _sh_watch saw a
      # step-aside condition on any frame since the last sent one, or the 2:00 bound: today's law owns this frame -
      # the SAME frame, so a launch is byte-identical from here on
      self._sh_retire("handback" if self._sh_handback else ("timeout" if clean and contiguous else "clean"))
      self._sh_armed = False
      if self.sh_mode == FCA11_SH_MODE_PROBE and self._sh_probe_state != "done":
        self._sh_probe_end("handback")
      return dec_in
    if self.sh_mode == FCA11_SH_MODE_ON and not self._sh_engaged and not self._sh_armed:
      self._sh_handback = False
      return dec_in
    target = self._sh_target(CS, v, standstill, hold_now or (self._sh_engaged and clean and contiguous and acked))
    if target is None:
      self._sh_retire("probe_end")
      return dec_in
    if not self._sh_engaged:
      if not hold_now or self._sh_handback:
        self._sh_handback = False
        return dec_in
      if self.sh_mode == FCA11_SH_MODE_ON:
        self._sh_armed = False           # once per stop
      self._sh_engaged = True
      self._sh_since = frame
      self._sh_lvl = float(dec_in)
      self.sh_engagements += 1
    lvl = float(self._sh_lvl)
    if trigger:
      lvl = min(float(target), float(self._dec_last_sent) + float(FCA11_SH_STEP_LSB))   # up at +2 (half the panda's +4)
    # a slip (no trigger) keeps the level: never rises while moving, never weakens the hold during a roll. The panda's
    # onset gate on the REAL wire, the target, the panda cap - and never below the law + clamp.
    lvl = min(lvl, float(self._dec_last_sent + HYUNDAI_FCA11_LONG_RATE_STEP), float(target),
              float(HYUNDAI_FCA11_LONG_MAX_DEC))
    out = int(math.floor(lvl + 0.5))
    if out <= dec_in:
      self._sh_lvl = float(dec_in)
      self._sh_wire = int(dec_in)
      self._sh_off_sent = int(dec_in)
      return dec_in                      # nothing above the law this frame (the probe's first step from 30 is 32)
    self._sh_lvl = lvl
    self._sh_wire = out
    self._sh_off_sent = dec_in           # what the law + clamp would have put on the wire (their reference next frame)
    self.sh_frames += 1
    self.sh_max_lvl = max(self.sh_max_lvl, out)
    return out

  # ---- 0070: the engage-at-standstill hold floor (FCA11_EH_* block) ----

  def _eh_retire(self, why: str = "") -> None:
    """0070: end an engaged floor (and its D3 walk-down); the wire is the law + clamp + strong hold's own level from this
    frame on (nothing of theirs is touched). D6: an engagement that really ends is logged once (rate limited)."""
    if self._eh_engaged:
      self._eh_log_end(why or self._eh_why or "unlatched")
    self._eh_engaged = False
    self._eh_wire = 0
    self._eh_decay = False

  def _eh_log_end(self, why: str) -> None:
    """0070 D6: one carlog line per ended floor engagement, at most FCA11_EH_LOG_MAX per controller (then one 'suppressed'
    line). D11: the first engagement of each stop (each arming) is always written; a later one of the same stop only once
    FCA11_EH_LOG_GAP_FRAMES have passed since the last line, and at most FCA11_EH_LOG_STOP_MAX lines per stop - the rest
    are folded (count, sent frames, max level) into the next line written. Log only: it never raises and never touches a
    brake state."""
    try:
      e = self._eh_eng
      fold = self._eh_log_fold
      now = int(self._frame_last)
      if self._eh_log_stop_n > 0 and (self._eh_log_stop_n >= FCA11_EH_LOG_STOP_MAX or
                                      now - int(self._eh_log_last) < FCA11_EH_LOG_GAP_FRAMES):
        fold["n"] += 1
        fold["frames"] += int(e["frames"])
        fold["max"] = max(int(fold["max"]), int(e["max"]))
        return
      self._eh_log_n += 1
      if self._eh_log_n <= FCA11_EH_LOG_MAX:
        since = e.get("since")

        def ms(f):
          return "-" if f is None or since is None else f"{(int(f) - int(since)) * 10} ms"
        when = f"first frame {ms(e['first'])} and 30 {ms(e['t30'])} after the engage"
        more = ""
        if fold["n"]:
          more = f"; {fold['n']} earlier engagements folded in ({fold['frames']} sent frames, max level {fold['max']})"
        head = f"fca11 0070 engage-hold floor engagement: {e['frames']} sent frames, max level {e['max']}"
        carlog.info(f"{head}, {when}, ended: {why}{more}")
        self._eh_log_fold = dict(n=0, frames=0, max=0)
        self._eh_log_last = now
        self._eh_log_stop_n += 1
      elif self._eh_log_n == FCA11_EH_LOG_MAX + 1:
        carlog.info("fca11 0070 engage-hold floor: further engagement lines suppressed for this controller")
    except Exception:  # a log line can never affect the brake
      pass

  def _eh_log_noecho(self) -> None:
    """0070 D15: an engagement ended with the floor waiting at its proof gate and NO echo of our 0x38D ever observed by
    this controller (a pandad that does not echo them: the floor never acts, today's law). One line per controller."""
    if self._eh_echo_seen or self._eh_noecho_logged:
      return
    self._eh_noecho_logged = True
    try:
      msg = "fca11 0070 engage-hold floor: no echo of our 0x38D frames ever observed"
      carlog.warning(f"{msg} - the floor waits for one and never acts (today's law)")
    except Exception:  # a log line can never affect the brake
      pass

  @staticmethod
  def _eh_now(CS, frame: int) -> int:
    """0070 D12: the card's monotonic time of this frame (ns): CS.fca11_now_nanos, the clock the camera's freshness gate
    reads; 10 ms per frame where a harness gives none."""
    t = getattr(CS, "fca11_now_nanos", None)
    return int(t) if isinstance(t, (int, float)) and not isinstance(t, bool) else int(frame) * 10_000_000

  def _eh_sent(self, sends, frame: int, CS) -> None:
    """0070 D8: remember our own 0x38D frames of this controller frame (any shape) until pandad echoes the panda's verdict
    on them (`_eh_echo`); the oldest beyond FCA11_EH_TX_MAX never get one (and `_eh_ref` no longer trusts what is older).
    D12: with the card time they were sent at."""
    if self._eh_fault:
      return
    try:
      now = self._eh_now(CS, frame)
      for s in sends:
        if int(s.address) == FCA11_ADDR and len(s.dat) == 8:
          self._eh_tx.append((int(frame), bytes(s.dat), int(s.dat[1]), now))
          self._eh_last_tx = now
      del self._eh_tx[:-FCA11_EH_TX_MAX]
    except Exception as e:  # the floor may only ever fall back to today's law
      self._eh_on_fault(e)

  def _eh_echo(self, echoes) -> None:
    """0070 D8: the panda's verdict on OUR 0x38D frames - pandad's echo, src 128 accepted / 192 refused by its TX hook -
    matched byte for byte against what we sent (alive counter + checksum make ours unique; the panda FORWARDING the
    camera's own frame is also src 128 and never matches). An accepted ACTUATING frame of ours proves the heartbeat landed
    (`_eh_proof_at`); an accepted frame of any shape is the panda's rate reference (`_eh_ack`); a refused one leaves none
    proven. A frame sent before the matched one that never got its own echo is dropped with it."""
    if self._eh_fault or not echoes or not self._eh_tx:
      return
    try:
      for src, dat in echoes:
        if int(src) not in (128, 192):
          continue
        d = bytes(dat)
        k = next((i for i, t in enumerate(self._eh_tx) if t[1] == d), None)
        if k is None:
          continue
        f, _d, lvl, t = self._eh_tx[k]
        del self._eh_tx[:k + 1]
        self._eh_echo_seen = True
        if int(src) == 128:
          self._eh_ack = (f, lvl, t)
          if fca11_eh_actuating(d):
            self._eh_proof_at = f
        else:
          self._eh_ack = None
    except Exception as e:  # the floor may only ever fall back to today's law
      self._eh_on_fault(e)

  def _eh_ref(self, now: int) -> int:
    """0070 D8: a level the panda's rate reference is PROVEN to be at or above. The panda steps from the last frame of ours
    it ACCEPTED (0 once that is > 100 ms old): the newest of our frames whose echo came back accepted - counted as 0 when
    there is none, the last verdict was a refusal, or (D12) it was sent FCA11_EH_ACK_MAX_AGE_NS of card time before `now` -
    lowered to every frame sent since whose verdict is still out (any of them may be the one it holds)."""
    ack = self._eh_ack
    ref = int(ack[1]) if ack is not None and int(now) - int(ack[2]) < FCA11_EH_ACK_MAX_AGE_NS else 0
    for tx in self._eh_tx:
      ref = min(ref, int(tx[2]))
    return max(0, ref)

  def _eh_on_fault(self, err) -> None:
    """0070: latch the floor off for this ignition (today's law from here on). D6: the first fault is logged."""
    first = not self._eh_fault
    self._eh_fault = True
    self.eh_faults += 1
    self._eh_latched = False
    self._eh_decay = False
    if first:
      try:
        carlog.error(f"fca11 0070 engage-hold floor FAULTED off for this ignition: {type(err).__name__}: {err}")
      except Exception:  # a log line can never affect the brake
        pass

  def _eh_watch(self, CS, accel: float) -> None:
    """0070: run on EVERY longActive controller frame, before any veto or send-slot gate (the 0056/0057 watchers' twin), so
    no frame of a launch request, a driver input or real motion is missed (the floor only steps on the 50 Hz send slot):
      * a raw planner ask > 0 or the driver's gas / brake DISARM it until the next reset and end it on this frame (a D3
        walk-down included): a launch, or the driver's stop - none of them the floor's again;
      * really moving (vEgo >= FCA11_EH_REARM_V_MPS) disarms it too - the stop is then one openpilot drives into (the clamp
        and the strong hold arm on that same frame) - and an ENGAGED floor walks down to the law (D3) instead of stepping
        off a rolling car in one frame;
      * D2: a stop demand (the law's own bn > 0) missing for FCA11_EH_GAP_FRAMES frames in a row (with the raw ask <= 0)
        unlatches it; a shorter gap does not. Disarmed always unlatches;
      * otherwise an armed stop at CarState.standstill latches (the engage frame included), and a latched one STAYS latched
        while the standstill flag drops (a creep below FCA11_EH_REARM_V_MPS is exactly what it must hold)."""
    if self._eh_fault:
      return
    try:
      v = float(CS.out.vEgo)
      if not math.isfinite(v):
        self._eh_latched = self._eh_decay = False   # a speed we cannot read is not a stop: today's law this frame
        self._eh_why = "speed"
        return
      go = float(self._planner_ask) > 0.0
      if go or bool(CS.out.gasPressed) or bool(CS.out.brakePressed):
        if self._eh_armed or self._eh_latched or self._eh_decay:
          self._eh_why = "go" if go else "pedal"
        self._eh_armed = self._eh_latched = self._eh_decay = False
      elif v >= FCA11_EH_REARM_V_MPS:
        if self._eh_latched:
          self._eh_why = "motion"
          self._eh_decay = bool(self._eh_engaged)
        self._eh_armed = self._eh_latched = False
      if not self._eh_armed:
        self._eh_latched = False
        self._eh_gap = 0
      elif fca11_cont_brake_need(max(0.0, -float(accel)), v) > 0.0:
        self._eh_gap = 0
        if bool(getattr(CS.out, "standstill", False)):
          self._eh_latched = True
      else:
        self._eh_gap += 1                      # D2: no stop demand, raw ask <= 0 (a go disarmed above)
        if self._eh_gap >= FCA11_EH_GAP_FRAMES:
          if self._eh_latched:
            self._eh_why = "no_demand"
          self._eh_latched = False
    except Exception as e:  # the floor may only ever fall back to today's law
      self._eh_on_fault(e)

  def _eh_step(self, dec_in: int, CS, frame: int) -> int:
    """0070: the wire level for one SENT frame with the floor ON. ``dec_in`` is the law + clamp + strong hold level for this
    frame, computed exactly as without the floor. Returns ``dec_in`` or a floor above it. FAIL-SAFE: any exception latches
    the floor off for the ignition and returns ``dec_in`` (the fault latch is enforced by `_eh_watch`, the only writer of
    `_eh_latched = True`, which returns early once `_eh_fault` is set - so a faulted floor is never latched again)."""
    try:
      return self._eh_step_checked(int(dec_in), CS, int(frame))
    except Exception as e:  # the floor may only ever fall back to today's law
      self._eh_on_fault(e)
      self._eh_retire("fault")
      return int(dec_in)

  def _eh_put(self, lvl: int, dec_in: int, frame: int) -> int:
    """0070: the floor's ``lvl`` goes on the wire this sent frame, above ``dec_in`` (the inner layers' own level)."""
    if not self._eh_engaged:
      self._eh_engaged = True
      self.eh_engagements += 1
      self._eh_eng = dict(frames=0, max=0, first=frame, t30=None, since=self._eh_enabled_since)
    e = self._eh_eng
    e["frames"] += 1
    e["max"] = max(int(e["max"]), int(lvl))
    if e["t30"] is None and int(lvl) >= min(int(FCA11_CONT_CEIL_LSB), int(fca11_standstill_hold_lsb())):
      e["t30"] = frame
    self._eh_wire = lvl
    self._eh_off_sent = dec_in           # what the inner layers put out under it (their wire reference next frame)
    self.eh_frames += 1
    return lvl

  def _eh_step_checked(self, dec_in: int, CS, frame: int) -> int:
    if self._refused_streak or self._refused_cut:
      # D1: the panda is refusing our actuating frames right now - nothing of the floor's goes on top of that, and a floor
      # that was on the wire hands back for the rest of this engagement, so it can never feed the _refused_cut wall
      if self._eh_engaged:
        self._eh_armed = self._eh_latched = False
        self._eh_retire("refused")
      return dec_in
    if self._eh_decay:
      # D3: after a motion hand-back, walk down to the law at the law's own down-slew (the 0056 decay) - only while it is
      # still the floor's level on the wire (a veto's close or a refused echo hands the wire to the law at once)
      if not (self._eh_engaged and int(self._dec_last_sent) == int(self._eh_wire)):
        self._eh_retire("motion")
        return dec_in
      lvl = float(self._eh_lvl)
      lvl -= min(float(HYUNDAI_FCA11_LONG_RATE_STEP), FCA11_CONT_JERK_DOWN_MULT * FCA11_CONT_JERK * FCA11_SHAPE_SENT_DT /
                 fca11_cont_slope(lvl), float(FCA11_CONT_DOWN_STEP_LSB))
      out = int(math.floor(lvl + 0.5))
      if out <= dec_in:
        self._eh_retire("motion")              # the law has reached it: no step
        return dec_in
      self._eh_lvl = lvl
      return self._eh_put(out, dec_in, frame)
    if not self._eh_latched:
      self._eh_retire()
      return dec_in
    since = self._eh_enabled_since
    if since is None or (frame - since) < FCA11_EH_HB_WAIT_FRAMES:
      # D1: pandad may not have told the panda `engaged` yet - an actuating frame now would be REFUSED (and a refusal
      # zeroes the panda's rate reference, the next one re-opens at 4, a third is the wall)
      self._eh_retire()
      return dec_in
    proof = self._eh_proof_at
    if proof is None or proof < since:
      # D8: and not before the panda has ACCEPTED one of our own actuating frames sent since the CC.enabled edge (the
      # heartbeat proven by its echo, not timed): a CC.enabled edge leading longActive, or a heartbeat later than the wait,
      # can then never make a floor frame the first refusal of a wall
      self._eh_starved = self._eh_starved or not self._eh_echo_seen   # D15
      self._eh_retire()
      return dec_in
    hold = min(int(FCA11_CONT_CEIL_LSB), int(fca11_standstill_hold_lsb()))
    # the level on the wire now - the floor's own, the law's, or the 0 of a passive close (an owed one, a veto's) or of a
    # refused echo's re-ramp. Every step is taken from it, so the floor can never leave the panda's +4 gate, whatever
    # rewrote the wire since its last frame.
    wire = int(self._dec_last_sent)
    # D8: and never more than +4 over a level the panda is PROVEN to hold (an accepted echo, lowered to every frame whose
    # verdict is still out): no step over a frame it may have refused (a 3-frame echo holds the level one slot instead)
    now = self._eh_now(CS, frame)
    top = self._eh_ref(now) + int(FCA11_EH_STEP_LSB)
    if self._eh_last_tx is not None and now - self._eh_last_tx <= FCA11_EH_ACK_MAX_AGE_NS:
      # D13: `top` caps a RISE only - missing echoes (lost, late) hold the level, never release it. D12: unless our own
      # stream has a gap the panda may have timed out (its reference is then 0: nothing above +4 goes out)
      top = max(top, wire)
    if float(CS.out.vEgo) <= FCA11_EH_V_MPS:
      lvl = min(hold, wire + int(FCA11_EH_STEP_LSB), top)   # up at the panda's own +4 onset gate, to the hold (flag or not)
    else:
      lvl = min(hold, wire, top)         # a creep keeps the level: no rise on a moving car, never lowered while latched
    if lvl <= dec_in:
      self._eh_retire("law")             # the law + clamp + strong hold are at or above it: no floor and no step
      return dec_in
    self._eh_lvl = float(lvl)
    return self._eh_put(lvl, dec_in, frame)

  def update(self, CC: structs.CarControl, CS, frame: int, personality=PERSONALITY_STANDARD) -> list[CanData]:
    self._frame_last = int(frame)
    sends = self._update_law(CC, CS, frame, personality)
    for s in sends:   # L5 E: remember our own ACTUATING 0x38D payloads for the byte-matched proof-heal
      if s.address == FCA11_ADDR and len(s.dat) == 8 and s.dat[1] != 0:
        self._sent_act.append((int(frame), bytes(s.dat)))
    if self.eh_on:
      self._eh_sent(sends, frame, CS)    # 0070 D8: our own 0x38D frames, until pandad echoes the panda's verdict on them
    return sends

  def _closing_demand(self, CS, accel: float) -> float:
    """The law's OWN closing-lead demand, or ``accel`` unchanged.

    To stop short of a lead at distance d while closing at c: a = -c^2 / (2 * (d - gap)). Takes the harder of that and
    the planner's ask, never softens it, and is capped by the wire gate.
    A missing lead, a lead beyond range, or any non-closing state leaves the ask exactly as the planner sent it.
    """
    try:
      d = float(getattr(CS, "fca11_lead_drel_m", None))
      vr = float(getattr(CS, "fca11_lead_vrel_mps", None))
    except (TypeError, ValueError):
      return accel
    if not (0.0 < d <= FCA11_AEB_MAX_RANGE_M):
      return accel
    closing = -vr                       # vRel is v_lead - v_ego, so closing is its negative
    if closing < FCA11_AEB_MIN_CLOSING_MPS:
      return accel
    room = max(d - FCA11_AEB_GAP_M, 1.0)
    a_req = -(closing * closing) / (2.0 * room)
    a_req = max(a_req, -FCA11_AEB_MAX_MSS2)
    return min(float(accel), a_req)

  def _update_law(self, CC: structs.CarControl, CS, frame: int, personality=PERSONALITY_STANDARD) -> list[CanData]:
    """One 100 Hz frame: the latches and gates, the continuous law, and the 0x38D frames it sends."""
    sends: list[CanData] = []
    if self.sh_mode == FCA11_SH_MODE_PROBE:
      # 0057 mode 2: the fastest speed of the ignition, on EVERY frame (engaged or not), so a staircase can never start
      # at a stop the car was DRIVEN to - not even after a stretch driven with openpilot off
      try:
        v_seen = float(CS.out.vEgo)
        self._sh_vmax_seen = max(self._sh_vmax_seen, v_seen) if math.isfinite(v_seen) else float("inf")
      except Exception:  # noqa: BLE001 - unreadable speed: treat the car as driven (the staircase never starts)
        self._sh_vmax_seen = float("inf")
    # 18x: the gas window ages out one controller frame per frame, on EVERY frame (including a disabled one and one with
    # longActive off): it is a fact about the panda's BRAKE_THROTTLE_EXCL_US, not about our episode.
    if self._gas_guard_left > 0:
      self._gas_guard_left -= 1
    # 0038-excl (lane F): same ageing for the WIRE-side window mirror (gas_hold reads this one)
    if self._wire_arm_left > 0:
      self._wire_arm_left -= 1
    if not self.enabled:
      self._actuating = False
      self.low_speed_alert = False
      # 0040: the three alerts are all inert when the feature is off.
      self.supervise_stop = self.stop_complete = self.brake_now = False
      self.brake_now_reason = ""
      self._noresp_since = None
      self._hold_lost_armed = False
      # 0041: and the gating timers, so a disable is a clean start.
      self._noresp_cmd_since = None
      self._brake_now_clear_since = None
      # 0043: and the hold countdown - a disabled law holds nothing.
      self._nag_frames = 0
      self.hold_nag = FCA11_HOLD_NAG_NONE
      # G7: likewise no owed close frame survives a disable (a re-arm is a clean panda episode too).
      self._release_pending = False
      # G9b/0042: and no cut/re-arm state either (a disable is a fresh start, matching the panda's init).
      self._driver_cut = False
      self._pedal_cut = False
      self._rearm_pending = False
      self.blocked_until_resume = False
      # 0042: and nothing is UNAVAILABLE while the feature is off (the surfaced flag is the OR of the cut sources).
      self.fca11_unavailable = False
      self.fca11_cut_source = FCA11_CUT_SOURCE_NONE   # 0044: same write site as the flag
      self.fca11_latch_reason = FCA11_LATCH_REASON_NONE   # L5 C: a disable is a fresh start for the reason too
      self.fca11_latch_detail = 0
      self._latch_prev = False
      # 0042 (B): clear the echo-confirmed refusal wall too.
      self._refused_streak = 0
      self._refused_cut = False
      # 0053: the camera hand-back, the probation and the divergence guard start clean too (the panda's hyundai_init).
      self.cam_brake = False
      self._cam_quiet = FCA11_CAM_RESUME_FRAMES
      self._cam_tail = 0
      self.camera_braking_alert = False
      self._probation_left = self._probation_refused = 0
      self._probation_cut = False
      self._div_armed = self._div_latched = self._div_active = self.fca11_divergence = False
      self._div_streak = self._div_events = self._attrib_hold = 0
      # 0038: no gas hold-off state either.
      self._gas_release_frame = None
      self._gas_prev = False
      # 0043: and no law state survives a disable (a re-arm starts from zero).
      self._shape_reset()
      return sends

    # 0045 (PROPOSAL): the grace anchor - the first frame of this ENABLED instance (the ignition's arm on the real path).
    if self._pedal_arm_frame is None:
      self._pedal_arm_frame = frame

    # resume model: any disengage -> re-engage transition clears a cut latch (the pause/resume
    # press is the only engagement path in pedal mode, so this IS the driver's deliberate press).
    # G9b (drive-14): the resume edge only ARMS the re-arm; the driver latch clears on the first CLEAN
    # frame after the grant, so an input merely HELD at the grant (engaging with the foot still on the
    # gas: gasReleased mid-engagement) stops barring FCA11 the moment it is actually released instead
    # of killing braking for the whole engagement (the panda refuses every frame otherwise).
    engaged = bool(CC.enabled)
    if engaged and not self._engaged_prev:
      self._rearm_pending = True
      self._start_probation()          # 0053: every (re)engage opens a refusal-cut probation window
    self._engaged_prev = engaged
    if self.eh_on:
      # 0070 D1: the clock of the panda's heartbeat gate - pandad says `engaged` (selfdriveState.enabled) at its 10 Hz step
      self._eh_enabled_since = (self._eh_enabled_since if self._eh_enabled_since is not None else frame) if engaged else None

    # latch the cut on what the car layer CAN observe (driver brake, gear).
    # 0038: GAS is deliberately NOT part of _driver_cut any more (owner requires a gas press never lock out future
    # braking). It is enforced per-frame in fca11_ok below plus the elapsed-frame hold-off. The DRIVER latch
    # (_driver_cut) mirrors the panda's hyundai_fca11_long_driver_cut (brake / gear != D): it re-arms on the resume
    # edge but clears only on the first clean engaged frame. A pedal FAULT goes to _pedal_cut (0042), mirroring the
    # panda's hyundai_fca11_long_cut. 0053: the camera is NOT a latch any more (cam_brake, ingest_camera).
    driver_cut = (bool(CS.out.brakePressed) or
                  CS.out.gearShifter != structs.CarState.GearShifter.drive)
    if CC.longActive and driver_cut:
      self._driver_cut = True
    elif self._rearm_pending and engaged:
      self._driver_cut = False
      self._rearm_pending = False
    cam = getattr(CS, "fca11_cam_frame", None)
    # 0053: the camera hand-back. EVERY bus-2 0x38D of this tick steps the non-latching state machine REGARDLESS of
    # longActive / engagement, exactly like the panda's hyundai_fca11_long_cam_step (the 0030 D1-a lesson: the old
    # `CC.longActive and ...` gate on drive 14d let the two layers disagree for 16 minutes). Idempotent per frame: the
    # real path already ran it in create_gas_command BEFORE observe_echo. Only the BRAKING class sets cam_brake; a
    # warning (the whole of 14d and 15b) leaves openpilot braking. While cam_brake holds, nothing of ours goes out on
    # 0x38D (see `withhold` below) and the pedal is forced to 0 (gas_interceptor.py).
    self.ingest_camera(CS, frame)
    withhold = bool(self.cam_brake or self._div_latched)
    self.camera_braking_alert = bool(self.enabled and self.cam_brake and not self._div_active)
    self.fca11_divergence = bool(self.enabled and (self._div_active or self._div_latched))
    # 0042 (A): latch the PEDAL FAULT exactly like the panda. The panda computes pedal_state = (data[4] >> 4) & 0xF
    # from ANY 0x701 frame and sets hyundai_interceptor_pedal_fault = state not in {0,4,5} (hyundai.h:962-963), which
    # hyundai_fca11_long_rx folds into hyundai_fca11_long_cut on ANY rx frame regardless of engagement/arm and only
    # hyundai_init clears it (hyundai.h:369-371). CS.interceptor_state is that same nibble (carstate_ext.py reads the
    # DBC STATE of GAS_SENSOR_R), so latching it here is EXACT panda equivalence: any frame, no longActive gate,
    # sticky against a clean pedal state and a resume edge (this instance's lifetime); the ONLY thing that clears it is the
    # proof-based heal in observe_echo (an accepted ACTUATING echo), or the end of the ignition.
    # 0042 v3: the panda faults on EVERY 0x701 frame, but the CANParser `vl` view keeps only the LAST value of the
    # window - so a single fault frame sandwiched between accepted states (route 156's boot handshake, STATE [5, 3, 5])
    # is invisible to CS.interceptor_state (its last value is an accepted 5). CS.interceptor_fault_seen carries the
    # all-frames verdict from carstate_ext.py (vl_all), so the latch is panda-equivalent on the real path too.
    # 0045 (PROPOSAL, OWNER DECISION): the two opt-in guards are vetoes on the SAME rule. With HyundaiFca11PedalGuard = 0
    # (the shipped default) this is bit-for-bit the deployed mirror: ANY fault frame in the window latches. With a guard
    # on, the latch reads the TRAILING run (CS.interceptor_fault_run, carstate_ext) instead of the any-frame flag, so a
    # fault frame the guard suppressed can never latch later on a stale 1 s window; a persisting fault keeps producing
    # trailing fault frames, so the grace expires and the run reaches N - still fail-closed.
    #   (a) grace: no latch while frame - arm_frame < FCA11_PEDAL_GUARD_GRACE_FRAMES (0.5 s = 50 frames @ 100 Hz).
    #   (b) frames: no latch until FCA11_PEDAL_GUARD_FRAMES (3) consecutive trailing fault frames.
    # KNOWN, DOCUMENTED EDGE (only with a guard ON): a single NON-trailing fault frame inside an otherwise-clean window,
    # observed OUTSIDE the grace, is caught by the panda's all-frame rule but not by this trailing-run mirror - the panda
    # still refuses, and the divergence guard surfaces the disagreement. With the shipped guard = 0 there is no such edge.
    guard = self.pedal_guard
    if guard:
      fault_run = int(getattr(CS, "interceptor_fault_run", 0))
      in_grace = bool(guard & HYUNDAI_FCA11_PEDAL_GUARD_GRACE) and self._pedal_arm_frame is not None and \
          (frame - self._pedal_arm_frame) < FCA11_PEDAL_GUARD_GRACE_FRAMES
      short_run = bool(guard & HYUNDAI_FCA11_PEDAL_GUARD_FRAMES) and fault_run < FCA11_PEDAL_GUARD_FRAMES
      if fault_run > 0 and not in_grace and not short_run:
        self._pedal_cut = True
    else:
      pedal_state = int(getattr(CS, "interceptor_state", 0))
      if pedal_state not in HYUNDAI_FCA11_PEDAL_STATE_OK or bool(getattr(CS, "interceptor_fault_seen", False)):
        self._pedal_cut = True
    if not engaged:
      self._rearm_pending = False
    # 0042 v2: SEND GATE vs ALERT. blocked_until_resume stays the DRIVER cut ONLY (0053: the camera gate is cam_brake,
    # which releases on its own; it is not a resume-gated latch any more) - the pedal mirror
    # (_pedal_cut) must NEVER gate a send. The car-layer mirror has no per-frame ARM gate (its arm is the constant
    # `enabled`), so on route 155 it over-latches on a pre-arm STATE=1 blip the deployed panda never saw; letting
    # that fabricate a `blocked_until_resume` would invent a brake loss and suppress every send for the rest of the
    # ignition. Refused sends are inert (they never reach the car), so keeping ours LIVE preserves the ground truth
    # + the echo evidence, and there is no deadlock. _pedal_cut (and _refused_cut) only drive fca11_unavailable:
    # KNOW + ALERT (and the alert-state suppression in _alerts()), never control.
    self.blocked_until_resume = self._driver_cut
    # 0038: track the driver's gas RELEASE edge (for the elapsed-frame hold-off). CS.out.gasPressed is the driver's
    # physical pedal (the panda's gas source is the interceptor sensor, not our throttle command). On the frame the
    # pedal releases, stamp the frame; _gas_holdoff_ok refuses for GAS_HOLDOFF_FRAMES after it. No latch.
    gas_now = bool(CS.out.gasPressed)
    if self._gas_prev and not gas_now:
      self._gas_release_frame = frame
    self._gas_prev = gas_now
    # 0042: surface the fail-closed loss. _pedal_cut (pedal fault) is the hyundai_fca11_long_cut latch source and
    # _refused_cut (B) is the echo-confirmed refusal wall. 0053: the camera's own braking is NOT one: it owns the
    # transient camera_braking_alert instead. 0083 (2026-12-29, review H1): the divergence LATCH is one. It withholds
    # every 0x38D until the next ignition just like the other two, but openpilot stayed engaged on it with the throttle
    # live and a banner that said "paused". _driver_cut stays out: a RES press clears it, and every brake press sets it
    # (selfdrived handles its two causes itself: pedalPressed, and the lever in car_specific.py). See no_brakes.
    if self._wall_sticky:
      self._refused_cut = True   # L5 X5: no heal path (echo, divergence, probation close) clears a wall that has surfaced
    self.fca11_unavailable = bool(self.enabled and (self._pedal_cut or self._refused_cut or self._div_latched))
    # 0044: the SOURCE bitfield, at the same write site so the two can never disagree: 1 = pedal-fault latch,
    # 2 = echo-confirmed refusal wall, 4 = divergence latch, OR-ed (0 = not unavailable). Published as
    # CarStateSP.fca11CutSource so the NEXT occurrence is answerable from a qlog alone - route 1a0 needed the rlog + a
    # safety replay to tell these apart, because all surface through the same boolean. Observability only: no send reads it.
    self.fca11_cut_source = self._cut_source() if self.fca11_unavailable else FCA11_CUT_SOURCE_NONE
    self._latch_edges(CC, CS, frame)   # L5 C: the latch reason (log-only)
    # L5 X5: a wall that surfaces is sticky from this frame (the takeover fires on it); its burst is logged once
    if self.fca11_unavailable and self._refused_cut and not self._wall_sticky:
      self._wall_sticky = True
      self._burst_surfaced(frame)
    long_now = bool(CC.longActive)
    if long_now and self._long_on_frame is None:
      self._long_on_frame = frame
    elif not long_now:
      self._long_on_frame = None
    self._burst_step(long_now, frame, bool(CS.out.gasPressed))
    self._burst_ctx = {"v_ego": round(float(CS.out.vEgo), 2), "planner_accel": round(float(CC.actuators.accel), 3),
                       "gas": bool(CS.out.gasPressed), "cam_brake": bool(self.cam_brake), "cam_tail": self._cam_tail > 0,
                       "gas_holdoff": self._gas_release_frame is not None and frame - self._gas_release_frame < GAS_HOLDOFF_FRAMES,
                       "level": int(self._dec_last_sent), "why": str(self._last_why),
                       "since_long_on": None if self._long_on_frame is None else frame - self._long_on_frame}

    # 0040: this frame's speed (km/h), read by the alert state machine.
    v_kph_now = float(CS.out.vEgo) * 3.6

    if not CC.longActive:
      # R7-D: a mid-episode longActive drop must still close the FCA11 episode with a passive frame. We cannot
      # send it here (longActive is off), so we OWE it: the first longActive send slot back emits it before any
      # new actuation. An episode that never opened owes nothing.
      if self._actuating:
        self._release_pending = True
      self._actuating = False
      self._dec_last_sent = 0
      # 0043: the law's ramp state goes too: the next engagement starts from zero.
      self._shape_reset()
      self._alerts(CS, frame, v_kph_now, 0)   # 0040: braking is over -> supervise/stop-complete off (brake_now persists)
      return sends

    self._planner_ask = float(CC.actuators.accel)   # the raw planner ask (the strong hold, the 0070 floor and the firm-up key on it)
    accel = self._closing_demand(CS, self._planner_ask)
    if self.ss_clamp:
      self._ss_watch(CS, accel)   # 0056: EVERY longActive frame (any send slot, any veto): arming + the hand-back rules
    if self.sh_mode:
      self._sh_watch(CS, accel)   # 0057: the same, for the strong hold
    if self.eh_on:
      self._eh_watch(CS, accel)   # 0070: the same, for the engage-at-standstill hold floor
    if self.fu is not None:
      self.fu.watch(self, CS, accel, frame)   # 0082: the same, for the stop firm-up
    ok, _why = self.fca11_ok(CS, frame)
    self._last_why = _why  # this frame's gate reason (the wall-burst record carries it)

    # 0037: the LEVEL is the episode. There is no debounce, no bypass, no open/release threshold,
    # no min-on and no crawl hold-off: a phantom cannot open because the slew cannot reach 1 LSB inside a 50 ms model
    # frame (DESIGN.md §5), and a release is the level reaching 0, not a threshold. `ok` (every safety veto) still owns
    # the frame.
    if self.fu is None:
      cont_dec = self._cont_level(accel, v_kph_now, CS, frame, personality) if ok else 0
    else:   # 0082: the outermost floor; it calls _cont_level itself, exactly as above
      cont_dec = self.fu.level(self, accel, v_kph_now, CS, frame, personality) if ok else self.fu.veto()
    want_brake = bool(cont_dec > 0)
    # 0035: the G7 budget-edge stop and the 3 s cooldown hold-off that used to sit here are DELETED with the
    # panda's budget/cooldown. The only things that end a brake are the level reaching 0 and the `ok`
    # gates (driver, gear, camera, pedal, staleness). The one remaining hold-off is the close-frame
    # ORDERING: a passive frame still owed from the previous episode goes out first, so a re-brake waits at most
    # ONE 50 Hz send slot (<= 20 ms). It cannot wedge: the owed frame is emitted on the next send slot whenever a
    # fresh camera frame exists (and without one `ok` is False anyway), and observe_echo never re-owes a close
    # frame while braking.
    if want_brake and self._release_pending:
      want_brake = False
    # 0053: refusal attribution (see FCA11_ATTRIB_HOLD_FRAMES): end the episode briefly so the passive close frame is
    # the next thing the panda judges. Bounded, so it can never wedge braking.
    if self._attrib_hold > 0:
      self._attrib_hold -= 1
      want_brake = False
    dec_cmd_now = 0   # 0040: the level COMMANDED this frame (0 = no actuating frame); feeds the alerts

    if want_brake:
      dec_cmd = int(cont_dec)   # 0037: _cont_level already produced this frame's level (it owns its own reset and slew)
      t_cam, dat = cam
      if frame % FCA11_SEND_EVERY == 0:
        cam_alive = (dat[4] >> 3) & 0xF  # CR_FCA_Alive is 35|4 = byte4 bits 3-6
        m = Fca11MirrorFrame(dec_cmd=dec_cmd, prefill=True, warn=3, cmd_act=True, dec_cmd_act=False)
        out = build_fca11_frame(dat, (cam_alive + 1) & 0xF, m)
        sends.append(CanData(FCA11_ADDR, out, 0))
        # R7-A: the panda allows +RATE_STEP over the last ACCEPTED frame, and we only SEND on the 50 Hz
        # slot. Advancing the reference on every 100 Hz frame (the pre-G8 code) made the SENT ramp step
        # +2*RATE_STEP, so the panda refused every actuating frame after the first. The reference must
        # advance ONLY on frames actually sent (the panda's last-accepted frame).
        self._dec_last_sent = dec_cmd
        # 0038-excl: the panda's throttle window is armed by ANY level on the wire (>= 1 LSB). Only a >= bite frame is
        # armed HERE (it is never muted: gas_hold forces its pedal to exactly 0) - a 1-3 LSB frame may still be
        # withheld from the wire by sub_bite_gate, which arms the window itself on the frames it does send.
        if dec_cmd >= FCA11_FEEL_FIRST_LSB:
          self._wire_arm(dec_cmd)
      self._actuating = True
      self._gas_guard_left = 0          # 18x: an actuating frame re-arms the panda's window; the guard restarts at the edge
      dec_cmd_now = dec_cmd   # 0040: the level COMMANDED this frame (feeds the alerts)
    else:
      # not braking: the camera's own FCA11 keeps flowing, and G7 sends ONE passive frame to close the
      # panda's episode (see _passive_frame). The camera path alone does NOT pass the panda TX hook, so
      # without this the panda's act_active stays latched across brakes (round-5 N1).
      was_braking = self._actuating
      self._actuating = False
      self._dec_last_sent = 0
      # 0040 v2 (review K4): the episode is CLOSED at level 0 on the wire, so both of the law's wire references go to
      # 0 with it. Leaving them on the last level was the whole of the v1 re-open defect: the down-step floor
      # `prev_wire - 3` then held the next frame at `level - 3` and the panda's onset gate was applied BEFORE that
      # floor, so the frame could go out at `_dec_last_sent + RATE_STEP + 1` and be refused.
      self._cont_q_last = 0
      self._cont_q_bus = 0
      # 0040-nz3 (lane W, review D3): a VETO close (`ok == False`: driver gas / driver brake / gear / pedal fault /
      # stale or absent camera / camera braking / the divergence latch / blocked_until_resume) ends the episode
      # without ever calling `_cont_level`, so the trim was never reset: `_track_reset()` at the top of `_cont_level`
      # only fires once `_shape_acc` <= 1e-9, and the -6 LSB rail then crossed the gas-press gap and shortened the
      # next demand (1a leaves 0.46 / -2.66 on the same frames). The floor makes that railed state routine, so the
      # trim side goes with the episode. A release the ask itself drove (`ok == True`) still keeps the trim for the
      # next ask - that is the M4 note in `_cont_level`.
      # `_shape_acc` is deliberately NOT zeroed: it is the level the ESC may still be holding, and it is what the
      # re-open walks down onto the 1 LSB floor from (pinned by Test0040Corrections K1 and Test0040NoTrimClose (d)).
      # The defect this closes is the TRIM crossing the gap, and `_track_reset()` also drops the hysteresis
      # references - the whole of the stale state that is a correction rather than a level.
      if not ok:
        self._track_reset()
      if was_braking:
        # braking true -> false edge: end the panda episode, owe a passive frame (the clean hand-back).
        self._release_pending = True
        # 18x: arm the 100 ms gas window from THIS frame (the last actuating one): frames N+1..N+10 hold gas at 0.
        self._gas_guard_left = FCA11_GAS_WINDOW_HOLD_FRAMES
      # 0053: while the camera is braking (or the divergence latch holds) NOTHING of ours goes out on 0x38D, not even
      # the passive close frame (the panda refuses it then, and the camera's own frame is what the ESC must see). The
      # close frame stays OWED and goes out on the first send slot after the hand-back releases.
      if self._release_pending and not withhold:
        sends += self._passive_frame(CS, frame)
        if sends:  # emitted (frame % SEND_EVERY == 0); if [] we retry next frame
          self._release_pending = False
          if self._echo_wired:
            # 0030 (D2-iii): record the frame we just put on the wire and wait for the pandad echo (observe_echo):
            # refused (src 192) RE-OWES the close frame so the hand-back is retried.
            self._pending_echo = bytes(sends[-1].dat)
            self._pending_echo_frame = frame
            self._echo_rejected = False

    # 0040: alert state (over this frame's braking).
    self._alerts(CS, frame, v_kph_now, dec_cmd_now)

    return sends

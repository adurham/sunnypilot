#ifndef SAFETY_MODES_HYUNDAI_COMMON_H
#define SAFETY_MODES_HYUNDAI_COMMON_H

#include "opendbc/safety/declarations.h"

static const uint8_t HYUNDAI_PREV_BUTTON_SAMPLES = 8;  // roughly 160 ms

static const uint32_t HYUNDAI_STANDSTILL_THRSLD = 12;  // 0.375 kph

#define HYUNDAI_BTN_RESUME 1U
#define HYUNDAI_BTN_SET 2U
#define HYUNDAI_BTN_CANCEL 4U

enum {
  HYUNDAI_PARAM_SP_ESCC = 1,
  HYUNDAI_PARAM_SP_LONGITUDINAL_MAIN_CRUISE_TOGGLEABLE = 2,
  HYUNDAI_PARAM_SP_HAS_LDA_BUTTON = 4,
  HYUNDAI_PARAM_SP_NON_SCC = 8,
  HYUNDAI_PARAM_SP_GAS_INTERCEPTOR = 16,  // comma pedal longitudinal (non-SCC ICE only), see hyundai.h
  HYUNDAI_PARAM_SP_GAS_INTERCEPTOR_REMAPPED = 32,  // pedal on remapped IDs: cmd 0x700 / sensor 0x701 (needs GAS_INTERCEPTOR)
  HYUNDAI_PARAM_SP_FCA11_BRAKE_TEST = 64,  // TEST-ONLY: parked FCA11 (0x38D) brake-injection research, see hyundai.h
  HYUNDAI_PARAM_SP_FCA11_ROLLING_TEST = 128,  // TEST-ONLY: extends 64 to a low-speed rolling window (needs 64), see hyundai.h
  HYUNDAI_PARAM_SP_FCA11_LONG = 256,  // PRODUCTION (toggle-gated): FCA11 decel on top of the gas interceptor, see hyundai.h
  HYUNDAI_PARAM_SP_LKAS_PARK_TEST = 512,  // TEST-ONLY: parked LKAS11 (0x340) steering-torque sweep, see hyundai.h
  HYUNDAI_PARAM_SP_CN7_STEER_RAMP = 1024,  // Elantra N (CN7 non-SCC): LKAS11 torque rate-up 4/frame instead of 3, see hyundai.h
  // ccNC (upstream b5e8fe58). Upstream asked for bit 16, which this fork already gave to GAS_INTERCEPTOR: 16..1024 are
  // the fork's, they are mirrored by HyundaiSafetyFlagsSP in the car layer and pinned there by unit tests, and the
  // field is uint16_t (current_safety_param_sp) so the block cannot simply move up. Upstream's bit therefore takes the
  // first free slot above it. Values are symbolic everywhere, so this is invisible to both car layers.
  HYUNDAI_PARAM_SP_CCNC = 2048,
  // PROPOSAL (0045, OWNER DECISION): the pedal-fault guards on the FCA11-long cut. 4096 = grace window after
  // hyundai_init, 8192 = N consecutive fault frames; both clear = the deployed rule. See hyundai.h.
  HYUNDAI_PARAM_SP_PEDAL_FAULT_GRACE = 4096,
  HYUNDAI_PARAM_SP_PEDAL_FAULT_FRAMES = 8192,
};

// CN7 (Elantra N, non-SCC) faster steering-torque ramp: max_rate_up 4 (default HKG 3). Same 384 max, same rate-down 7,
// same max_rt_delta 112 / 250 ms (4 x 25 frames = 100 < 112, so 4 is the largest rate the real-time check permits).
// Honored only together with NON_SCC and never with ALT_LIMITS / ALT_LIMITS_2 (see hyundai.h).
// SafetySetup.hyundai_cn7_steer_ramp (declarations.h): one per copy of the dual computation

// Gas interceptor (comma pedal) longitudinal. Deliberately a separate mode from hyundai_longitudinal:
// hyundai_longitudinal selects the SCC11/SCC12/SCC14/FCA11/radar-UDS TX allowlist, which pedal-long must NOT get.
// Pedal-long only adds 0x200 (GAS_COMMAND) TX + 0x201 (GAS_SENSOR) RX, and uses button-based controls_allowed.
// SafetySetup.hyundai_gas_interceptor (declarations.h): one per copy of the dual computation

// Pedal CAN ID dialect, only meaningful while hyundai_gas_interceptor. Standard comma pedal: GAS_COMMAND 0x200 TX /
// GAS_SENSOR 0x201 RX. Remapped (custom pedal firmware, +0x500 to dodge the 0x200 EMS20 address): 0x700 TX / 0x701 RX.
// Exactly one dialect is active: the other dialect's command is not in the TX allowlist and its sensor is not parsed.
// SafetySetup.hyundai_gas_interceptor_remapped (declarations.h): one per copy of the dual computation

// TEST-ONLY, NOT FOR ROAD USE. Parked/standstill research mode for FCA11 (0x38D) brake-message injection on non-SCC
// cars (forward camera -> ESC). When armed, panda owns FCA11 on bus 0 (the stock camera's FCA11 is no longer forwarded)
// and openpilot may request a small, capped CR_VSM_DecCmd at standstill only. Mutually exclusive with every
// openpilot longitudinal mode (SCC-replacement and the gas interceptor). Limits/rules: hyundai_tx_hook.
// SafetySetup.hyundai_fca11_brake_test (declarations.h): one per copy of the dual computation

// TEST-ONLY extension of hyundai_fca11_brake_test (never on its own): instead of standstill-only, the SAME capped decel
// is allowed ONLY inside a low-speed rolling window (D, no pedals, fresh inputs), with a latching cut. Rules and per-arm
// state: hyundai.h (hyundai_fca11_rolling_*). Never set on CAN-FD / legacy.
// SafetySetup.hyundai_fca11_rolling_test (declarations.h): one per copy of the dual computation

// PRODUCTION FCA11 longitudinal braking (HYUNDAI_PARAM_SP_FCA11_LONG, bit 256), a fork feature armed by CarParamsSP
// from the HyundaiFca11Brake param (default OFF). Unlike the TEST bits (64/128), this rides ON TOP of the gas
// interceptor (pedal-long): the pedal TX/RX path stays fully active and openpilot is ENGAGED (controls_allowed +
// heartbeat_engaged) while it sends FCA11 decel. All rules and per-arm state: hyundai.h (hyundai_fca11_long_*).
// Never set on CAN-FD / legacy; never together with the test bits (64/128) or SCC-replacement longitudinal.
// SafetySetup.hyundai_fca11_long (declarations.h): one per copy of the dual computation

// PROPOSAL (0045, OWNER DECISION): the two pedal-fault guards on the FCA11-long cut (safetyParam bits 4096/8192, set
// from the car layer's HyundaiFca11PedalGuard param). Both false = the deployed fail-closed rule: ANY pedal fault frame
// latches hyundai_fca11_long_cut for the arm. Rules and state: hyundai.h (hyundai_fca11_pedal_fault_cut_ok).
// SafetySetup.{hyundai_fca11_pedal_grace, hyundai_fca11_pedal_frames_guard} (declarations.h): one per copy of the dual computation

// TEST-ONLY, NOT FOR ROAD USE (HYUNDAI_PARAM_SP_LKAS_PARK_TEST, bit 512). Parked steering-torque sweep: armed ONLY by the
// steer-test runner (raw 0xdf/0xdc, openpilot stopped). While armed the ONLY transmittable message is LKAS11 (0x340),
// and only while the car is parked (gear P or N, every wheel at standstill, inputs fresh), within a 60 s cap per arm,
// with |torque| <= 384 and the +3/-7 per-frame rate law enforced by panda itself; any MDPS12 fault bit, driver torque,
// gas, wheel motion, gear change or the cap LATCHES a cut until the next init. Non-SCC ICE only, never with any
// openpilot longitudinal mode or the FCA11 test/long bits. Rules and per-arm state: hyundai.h (hyundai_lkas_park_*).
// SafetySetup.hyundai_lkas_park_test (declarations.h): one per copy of the dual computation

// Gas interceptor only: factory (conventional) cruise MAIN armed, EMS16 CRUISE_LAMP_M. The factory cruise can only engage
// while MAIN is armed, and openpilot never sends CLU11 in this mode (no CANCEL to fight it), so pedal-long is locked out
// while it is armed: controls_allowed is cleared and no button may grant it (fail closed, never two speed controllers).
// SafetyState.hyundai_factory_main_on (declarations.h): one per copy of the dual computation

// Gas interceptor only: the steering-wheel pause/resume button (CLU11 CF_Clu_CruiseSwState 4, "CANCEL" in the DBC) is
// the ONLY way controls_allowed is granted in pedal mode. The up/down arrows (CruiseSwState 1 RES/ACCEL and 2 SET/DECEL)
// only change openpilot's set speed and never grant or clear controls here (buttons-v3; openpilot's buttonEnable mirrors
// this: opendbc/car/hyundai/carstate.py update_button_enable).
// Holding pause/resume clears controls (the disengage). Its debounced release (HYUNDAI_PAUSE_RELEASE_SAMPLES consecutive
// NONE samples) grants controls_allowed, but ONLY when the press started with the brake released and the factory MAIN
// off, the brake was not pressed at any sample of the press or its debounce, and MAIN is still off at the release. The
// grant is a PERMISSION superset of openpilot: openpilot itself only engages on it when it was disengaged at the press
// start (pause_resume.py); after a disengage press openpilot stays off, sends zero gas, and the 1 Hz heartbeat clears the
// unused grant. Deliberately NOT conditioned on controls_allowed (route 00000128 @139.2 s: a stale grant made panda judge
// a press 'disengage' while openpilot judged it 'resume'). Gas may be held (engages into override). Speed is not checked:
// there is no engage floor at all (green-light resume from standstill). Nothing else grants controls: no timer, brake
// release, speed recovery or up/down press.
// MUST equal PAUSE_RELEASE_SAMPLES in opendbc/sunnypilot/car/hyundai/pause_resume.py (a unit test enforces this).
#define HYUNDAI_PAUSE_RELEASE_SAMPLES 3U  // CLU11 is 50 Hz: 60 ms
// SafetyState.{hyundai_pause_armed, hyundai_pause_released_cnt} (declarations.h): one per copy of the dual computation

// ********** Gas interceptor: timed factory-cruise CANCEL (the ONLY CLU11 this panda ever transmits in pedal mode) **********
// Safety net for the MAIN lockout: if the factory (non-adaptive) cruise reports ACTIVE (EMS16 CRUISE_LAMP_S) while
// openpilot longitudinal is engaged (controls_allowed AND the openpilot heartbeat says engaged), panda cancels it with
// CLU11 (0x4F1) CF_Clu_CruiseSwState = 4 frames that it builds and transmits ITSELF, from the bus-0 RX path:
//  * Timing: one frame, queued synchronously while a CLUSTER CLU11 is being received (rx hook), i.e. right after that
//    frame's EOF. The cluster sends CLU11 every 19.8 ms, so its next frame is ~19.8 ms away and the two can never contend
//    for the same arbitration slot (routes 11c/123: every bus error, bus-off and pedal SCE onset came from our old,
//    unsynchronised CLU11 frames arbitrating together with the cluster's). No RX of a cluster CLU11 -> no TX, ever.
//  * Payload: the cluster's frame just received, with ONLY the button field set to 4, CF_Clu_AliveCnt1 = cluster + 1 and
//    CF_Clu_ParityBit1 recomputed over the final payload (the old create_clu11 copied the cluster's parity after
//    rewriting the counter: 1998/3983 of its frames on 11c had a wrong parity bit).
//  * Schedule: up to 4 attempts of 3 frames (a 3-sample press, like the driver's; odd because CruiseSwState 4 is a
//    pause/resume TOGGLE on this ECM; one well-formed frame is NOT enough on the logs), at most ONE frame per cluster
//    frame, >= 400 ms between attempts to watch CRUISE_LAMP_S, at most 12 frames, >= 15 ms apart, stop on the
//    first EMS16 with CRUISE_LAMP_S = 0, give up 2 s after the trigger (openpilot raises an audible alert).
//    Every frame needs FRESH positive evidence that the factory cruise is still on: the latest bus-0 EMS16 (10 ms period)
//    is <= 30 ms old and says CRUISE_LAMP_S = 1. A later attempt additionally needs >= 2 EMS16 frames with
//    CRUISE_LAMP_S = 1 received >= 250 ms after the previous attempt's last frame (lamp confirmation). Toggle-back margin
//    (integration-3b-report.md, routes 11c/123/127/128): the lamp falls <= 150.5 ms after the frame the ECM acted on
//    (44/45 <= 50.5 ms), and the ECM's torque request drops <= 99.7 ms before the lamp, so the confirmation can only
//    complete while the cruise is still really on. Inside one attempt, frames 2-3 (+19.8 / +39.6 ms) may still land
//    after the ECM acted on frame 1: unavoidable for a press shape, and the same exposure as a driver's 3-frame press.
//    On the logs no 4 alone ever re-engaged the cruise sooner than 1.74 s after it went off (331 trailing frames 0-995 ms
//    after a fall: 0 re-engagements without a driver SET/RES). A driver
//    SET/RES/pause press on the cluster aborts it (the driver is operating the factory cruise himself); frames with
//    MAIN held are skipped. No frame while the brake is pressed (the ECM cancels on the brake itself).
//  * Not reachable over USB: 0x4F1 is not in the pedal-mode TX allowlist, so openpilot can't send CLU11 at all.
// The lockout itself is unchanged: controls_allowed is still cleared on the same EMS16 (two speed controllers never run
// together), so the trigger is evaluated on that EMS16 frame BEFORE the lockout clears it.
#define HYUNDAI_FC_CANCEL_BUTTON 4U
#define HYUNDAI_FC_CANCEL_WINDOW_US 2000000U       // give up this long after the trigger
#define HYUNDAI_FC_CANCEL_MIN_GAP_US 15000U        // hard rate cap: never two frames closer than this (cluster: 19.8 ms)
#define HYUNDAI_FC_CANCEL_ATTEMPT_GAP_US 400000U   // between attempts: > worst lamp lag (150.5 ms) + 2 confirmations, << 1.74 s
#define HYUNDAI_FC_CANCEL_LAMP_LAG_US 250000U      // lamp confirmation samples count only this long after an attempt
#define HYUNDAI_FC_CANCEL_LAMP_CONFIRM 2U          // EMS16 samples with CRUISE_LAMP_S = 1 needed before the next attempt
#define HYUNDAI_FC_CANCEL_LAMP_FRESH_US 30000U     // the latest EMS16 (10 ms period) must be this recent for every frame
#define HYUNDAI_FC_CANCEL_ATTEMPTS 4U
#define HYUNDAI_FC_CANCEL_FRAMES_PER_ATTEMPT 3U    // odd (toggle), = a short driver press (3 frames of 4, ~60 ms)
#define HYUNDAI_FC_CANCEL_MAX_FRAMES 12U           // == ATTEMPTS * FRAMES_PER_ATTEMPT (independent hard cap)

// SafetyState.hyundai_fc_* (11 fields, declarations.h): one per copy of the dual computation
// D-TX (b) (PROPOSED, lane S2B2): the safety code never transmits by itself any more. The rule below only QUEUES the
// frame in the current copy's SafetyState.pending_tx; the engine sends it once per received frame, after copy B and
// copy A decided it and only if both queued the same frame (safety_take_pending_tx, safety.h), and the board puts it on
// the bus after closing the MPU window (panda board/drivers/fdcan.h can_rx; libsafety: tests/libsafety/safety.c).

static void hyundai_fc_cancel_reset(void) {
  safety.hyundai_fc_active = false;
  safety.hyundai_fc_cancel_armed = false;
  safety.hyundai_fc_cancel_done = false;
  safety.hyundai_fc_cancel_start_ts = 0U;
  safety.hyundai_fc_cancel_next_us = 0U;
  safety.hyundai_fc_cancel_last_tx_ts = 0U;
  safety.hyundai_fc_cancel_attempt = 0U;
  safety.hyundai_fc_cancel_attempt_frames = 0U;
  safety.hyundai_fc_cancel_frames = 0U;
  safety.hyundai_fc_ems16_ts = 0U;
  safety.hyundai_fc_cancel_confirm = 0U;
}

// CF_Clu_ParityBit1 (bit 5) = parity over CF_Clu_CruiseSwState (bits 0-2) + CF_Clu_CruiseSwMain (bit 3) +
// CF_Clu_AliveCnt1 (byte 3 bits 4-7): bit5 == popcount(those 8 bits) % 2. Holds for 174557/174557 cluster frames on
// routes 11c/123/128 (CF_Clu_SldMainSW, bit 4, was 0 in all of them; frames with it set are never copied).
static uint8_t hyundai_clu11_parity(uint8_t byte0, uint8_t byte3) {
  uint8_t bits = (uint8_t)((byte0 & 0x0FU) | (byte3 & 0xF0U));
  uint8_t n = 0U;
  for (uint8_t i = 0U; i < 8U; i++) {
    n += (uint8_t)((bits >> i) & 1U);
  }
  return (uint8_t)(n & 1U);
}

// TX policy for the firmware-built frame (the only CLU11 source in pedal mode). Every condition is re-checked on the
// final packet, independent of how it was built.
static bool hyundai_fc_cancel_tx_allowed(const CANPacket_t *pkt, const CANPacket_t *cluster) {
  bool ok = safety_setup.hyundai_gas_interceptor && safety.hyundai_fc_cancel_armed && safety.hyundai_fc_active && !safety.relay_malfunction;
  ok = ok && (pkt->addr == 0x4F1U) && (pkt->bus == 0U) && (pkt->extended == 0U) && (pkt->fd == 0U) && (GET_LEN(pkt) == 4U);
  ok = ok && ((pkt->data[0] & 0x1FU) == HYUNDAI_FC_CANCEL_BUTTON);  // CANCEL, MAIN 0, SldMainSW 0
  ok = ok && (((pkt->data[0] >> 5) & 1U) == hyundai_clu11_parity(pkt->data[0], pkt->data[3]));
  ok = ok && ((pkt->data[3] >> 4) == (((cluster->data[3] >> 4) + 1U) & 0xFU));
  ok = ok && ((pkt->data[0] & 0xC0U) == (cluster->data[0] & 0xC0U)) && (pkt->data[1] == cluster->data[1]) &&
            (pkt->data[2] == cluster->data[2]) && ((pkt->data[3] & 0x0FU) == (cluster->data[3] & 0x0FU));
  return ok;
}

// D-TX (b) (PROPOSED, lane S2B2): queue the frame in THIS copy's slot. Every slot field is written from the frame (no
// outside counter, nothing left from an earlier frame). Refused (nothing queued, nothing counted: no cancel, fail
// closed) if the slot is already taken or the frame is not a classic standard-id frame of at most
// SAFETY_PENDING_TX_DATA_LEN bytes; neither happens with the policy above and a board that takes after every rx.
static bool hyundai_fc_cancel_queue(const CANPacket_t *pkt) {
  bool queued = false;
  if (!safety.pending_tx.pending && (pkt->extended == 0U) && (pkt->fd == 0U) && (pkt->addr <= 0x7FFU) &&
      (GET_LEN(pkt) <= SAFETY_PENDING_TX_DATA_LEN)) {
    safety.pending_tx.addr = (uint16_t)pkt->addr;
    safety.pending_tx.pending = true;
    safety.pending_tx.extended = false;
    safety.pending_tx.fd = false;
    safety.pending_tx.bus = pkt->bus;
    safety.pending_tx.data_len_code = pkt->data_len_code;
    safety.pending_tx.spare = 0U;
    for (uint32_t i = 0U; i < SAFETY_PENDING_TX_DATA_LEN; i++) {
      safety.pending_tx.data[i] = 0U;
      if (i < GET_LEN(pkt)) {
        safety.pending_tx.data[i] = pkt->data[i];
      }
    }
    queued = true;
  }
  return queued;
}

// EMS16 (bus 0), gas interceptor only. Must run BEFORE the MAIN/active lockout clears controls_allowed.
static void hyundai_fc_cancel_ems16(bool factory_active) {
  uint32_t ts = safety_ts;
  if (!factory_active) {
    // factory cruise off: success (or never needed). Re-arm.
    safety.hyundai_fc_cancel_armed = false;
    safety.hyundai_fc_cancel_done = false;
  } else if (!safety.hyundai_fc_cancel_armed && !safety.hyundai_fc_cancel_done && safety.controls_allowed && safety.heartbeat_engaged) {
    safety.hyundai_fc_cancel_armed = true;
    safety.hyundai_fc_cancel_start_ts = ts;
    safety.hyundai_fc_cancel_next_us = 0U;
    safety.hyundai_fc_cancel_attempt = 0U;
    safety.hyundai_fc_cancel_attempt_frames = 0U;
    safety.hyundai_fc_cancel_frames = 0U;
    safety.hyundai_fc_cancel_confirm = 0U;
  } else if (safety.hyundai_fc_cancel_armed && (safety_get_ts_elapsed(ts, safety.hyundai_fc_cancel_start_ts) >= HYUNDAI_FC_CANCEL_WINDOW_US)) {
    safety.hyundai_fc_cancel_armed = false;  // give up (openpilot alerts on its own: CRUISE_LAMP_S still on)
    safety.hyundai_fc_cancel_done = true;
  } else if (safety.hyundai_fc_cancel_armed && (safety.hyundai_fc_cancel_attempt > 0U) && (safety.hyundai_fc_cancel_attempt_frames == 0U) &&
             (safety_get_ts_elapsed(ts, safety.hyundai_fc_cancel_last_tx_ts) >= HYUNDAI_FC_CANCEL_LAMP_LAG_US) &&
             (safety.hyundai_fc_cancel_confirm < HYUNDAI_FC_CANCEL_LAMP_CONFIRM)) {
    // still on well after the last attempt could have shown on the lamp: confirmation sample for the next attempt
    safety.hyundai_fc_cancel_confirm += 1U;
  } else {
  }
  safety.hyundai_fc_ems16_ts = ts;
  safety.hyundai_fc_active = factory_active;
}

// cluster CLU11 just received on bus 0 (gas interceptor only): the only place a CLU11 is ever transmitted.
// INVARIANT: only a frame the cluster put on the bus may trigger (and be copied into) a CANCEL; our own transmitted
// frame must never feed back into this function. Today that holds without the guard below: the panda board's TX echo
// (process_can, returned = 1) goes only to the USB rx queue, never through safety_rx_hook, and FDCAN does not loop a
// self-transmitted frame into the RX FIFO (can_loopback defaults to false). The guard makes it hold by construction, so
// a future board/harness change that routes echoes or loopback frames through the RX hook can't make panda answer its
// own CANCEL with another one (a self-sustaining loop of a pause/resume toggle).
//
// Call path (board/drivers/fdcan.h): FDCANx_IT0 IRQ -> can_rx() -> safety_rx_hook() -> hyundai_rx_hook() -> here (queue,
// once per copy) -> safety_fwd_hook() -> safety_take_pending_tx() (D-TX (b): compare, take once, clear both slots; same
// MPU window) -> mpu_safety_close() -> can_send(skip_tx_hook) -> can_push() onto the bus-0 TX ring (ENTER_CRITICAL) ->
// process_can(0) (ENTER_CRITICAL) moves
// at most ONE ring element into the FDCAN TX FIFO if it has room, else returns; the TX-FIFO-empty IRQ (IT1) drains the
// rest. The ring is FIFO, shared with USB-sent pedal/LKAS frames, so our frame keeps its order relative to those but can
// wait behind them: worst-case latency is the ring backlog at that moment, not the 30-400 us of an idle ring. A frame
// that waits longer than one cluster period (19.8 ms) loses the collision-free slot; the 15 ms rate cap is measured
// from queue time, not wire time. Road checklist: integration-3b-report.md (TX latency under USB load).
static void hyundai_fc_cancel_cluster_frame(const CANPacket_t *msg) {
  if (safety.hyundai_fc_cancel_armed && (msg->returned == 0U)) {
    uint32_t ts = safety_ts;
    uint32_t elapsed = safety_get_ts_elapsed(ts, safety.hyundai_fc_cancel_start_ts);
    bool driver_cruise_button = ((msg->data[0] & 0x07U) != 0U);  // CruiseSwState: SET / RES / pause-resume
    bool driver_main_button = ((msg->data[0] & 0x18U) != 0U);    // CruiseSwMain / SldMainSW
    if (!safety.hyundai_fc_active) {
      safety.hyundai_fc_cancel_armed = false;
    } else if ((elapsed >= HYUNDAI_FC_CANCEL_WINDOW_US) || driver_cruise_button) {
      // window over, or the driver is operating the factory cruise himself (his own pause/resume press is a toggle
      // too: never interleave ours with it). Done until CRUISE_LAMP_S falls.
      safety.hyundai_fc_cancel_armed = false;
      safety.hyundai_fc_cancel_done = true;
    } else {
      // MAIN held (e.g. the MAIN press that made the lamp come on): never copy it, wait for a released frame
      // only a bus-0 CLU11 from the cluster (the RX whitelist already guarantees this; checked again here)
      bool send = (msg->addr == 0x4F1U) && (msg->bus == 0U) && (GET_LEN(msg) == 4U) && !driver_main_button &&
                  !safety.brake_pressed && (elapsed >= safety.hyundai_fc_cancel_next_us) &&
                  (safety.hyundai_fc_cancel_attempt < HYUNDAI_FC_CANCEL_ATTEMPTS) &&
                  (safety.hyundai_fc_cancel_frames < HYUNDAI_FC_CANCEL_MAX_FRAMES) &&
                  (((msg->data[0] >> 5) & 1U) == hyundai_clu11_parity(msg->data[0], msg->data[3]));
      // fresh lamp: CRUISE_LAMP_S = 1 (checked above) from an EMS16 at most LAMP_FRESH old; a stale lamp skips this
      // cluster frame (no abort), so a lost EMS16 can never let a frame through on old information
      send = send && (safety_get_ts_elapsed(ts, safety.hyundai_fc_ems16_ts) <= HYUNDAI_FC_CANCEL_LAMP_FRESH_US);
      // a new attempt only after the lamp confirmed (twice, after LAMP_LAG) that the previous one did not cancel
      send = send && ((safety.hyundai_fc_cancel_attempt == 0U) || (safety.hyundai_fc_cancel_attempt_frames > 0U) ||
                      (safety.hyundai_fc_cancel_confirm >= HYUNDAI_FC_CANCEL_LAMP_CONFIRM));
      if (send && (safety.hyundai_fc_cancel_frames > 0U)) {
        send = safety_get_ts_elapsed(ts, safety.hyundai_fc_cancel_last_tx_ts) >= HYUNDAI_FC_CANCEL_MIN_GAP_US;
      }
      if (send) {
        CANPacket_t pkt;
        pkt.fd = 0U;
        pkt.returned = 0U;
        pkt.rejected = 0U;
        pkt.extended = 0U;
        pkt.addr = 0x4F1U;
        pkt.bus = 0U;
        pkt.data_len_code = msg->data_len_code;
        uint8_t counter = (uint8_t)(((msg->data[3] >> 4) + 1U) & 0xFU);
        pkt.data[0] = (uint8_t)((msg->data[0] & 0xC0U) | HYUNDAI_FC_CANCEL_BUTTON);
        pkt.data[1] = msg->data[1];
        pkt.data[2] = msg->data[2];
        pkt.data[3] = (uint8_t)((uint8_t)(counter << 4) | (msg->data[3] & 0x0FU));
        pkt.data[0] |= (uint8_t)(hyundai_clu11_parity(pkt.data[0], pkt.data[3]) << 5);
        if (hyundai_fc_cancel_tx_allowed(&pkt, msg)) {
          // D-TX (b) (PROPOSED, lane S2B2): this rule runs once per copy, so it only QUEUES the frame in this copy's
          // slot; the engine sends it ONCE, after copy A and copy B queued the same frame, and never once the copies
          // have disagreed. Policy enforced right above; CLU11 is deliberately not in the TX allowlist.
          bool queued = hyundai_fc_cancel_queue(&pkt);  /* D-TX site */
          if (queued) {
            safety.hyundai_fc_cancel_frames += 1U;
            safety.hyundai_fc_cancel_attempt_frames += 1U;
            safety.hyundai_fc_cancel_last_tx_ts = ts;
            if (safety.hyundai_fc_cancel_attempt_frames >= HYUNDAI_FC_CANCEL_FRAMES_PER_ATTEMPT) {
              safety.hyundai_fc_cancel_attempt += 1U;
              safety.hyundai_fc_cancel_attempt_frames = 0U;
              safety.hyundai_fc_cancel_confirm = 0U;
              safety.hyundai_fc_cancel_next_us = elapsed + HYUNDAI_FC_CANCEL_ATTEMPT_GAP_US;
            }
          }
        }
      }
    }
  }
}

// Gas interceptor: called on every RX message (hyundai_rx_hook), so a brake press is caught even when it falls
// between two CLU11 samples. Brake during a pause/resume press (or its release debounce) cancels that resume.
// FCA11 long (bit 256) ALSO uses this: a pedal fault means the pedal is in passthrough (driver's pedal straight
// to the ECU) and openpilot throttle authority is gone, so panda latches the FCA11 long cut (hyundai.h) - mixing
// an ESC brake with a throttle we no longer control is the two-controllers case. Defined BEFORE hyundai_common_init
// (which clears it) and before hyundai_rx_hook reads it.
// SafetyState.hyundai_interceptor_pedal_fault (declarations.h): one per copy of the dual computation

static void hyundai_common_init(uint16_t param) {
  const uint16_t HYUNDAI_PARAM_EV_GAS = 1;
  const uint16_t HYUNDAI_PARAM_HYBRID_GAS = 2;
  const uint16_t HYUNDAI_PARAM_CAMERA_SCC = 8;
  const uint16_t HYUNDAI_PARAM_CANFD_LKA_STEER_MSG = 16;
  const uint16_t HYUNDAI_PARAM_ALT_LIMITS = 64;  // TODO: shift this down with the rest of the common flags
  const uint16_t HYUNDAI_PARAM_FCEV_GAS = 256;
  const uint16_t HYUNDAI_PARAM_ALT_LIMITS_2 = 512;

  safety_setup.hyundai_ev_gas_signal = GET_FLAG(param, HYUNDAI_PARAM_EV_GAS);
  safety_setup.hyundai_hybrid_gas_signal = !safety_setup.hyundai_ev_gas_signal && GET_FLAG(param, HYUNDAI_PARAM_HYBRID_GAS);
  safety_setup.hyundai_camera_scc = GET_FLAG(param, HYUNDAI_PARAM_CAMERA_SCC);
  safety_setup.hyundai_canfd_lka_steer_msg = GET_FLAG(param, HYUNDAI_PARAM_CANFD_LKA_STEER_MSG);
  safety_setup.hyundai_alt_limits = GET_FLAG(param, HYUNDAI_PARAM_ALT_LIMITS);
  safety_setup.hyundai_fcev_gas_signal = GET_FLAG(param, HYUNDAI_PARAM_FCEV_GAS);
  safety_setup.hyundai_alt_limits_2 = GET_FLAG(param, HYUNDAI_PARAM_ALT_LIMITS_2);

  safety_setup.hyundai_escc = GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_ESCC);
  safety_setup.hyundai_longitudinal_main_cruise_toggleable = GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_LONGITUDINAL_MAIN_CRUISE_TOGGLEABLE);
  safety_setup.hyundai_has_lda_button = GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_HAS_LDA_BUTTON);
  safety_setup.hyundai_non_scc = GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_NON_SCC);
  safety_setup.hyundai_cn7_steer_ramp = GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_CN7_STEER_RAMP);
  safety_setup.hyundai_ccnc = GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_CCNC);
  // PROPOSAL (0045): the two pedal-fault guards, only meaningful on the FCA11-long path (hyundai.h); both clear = the
  // deployed fail-closed rule.
  safety_setup.hyundai_fca11_pedal_grace = GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_PEDAL_FAULT_GRACE);
  safety_setup.hyundai_fca11_pedal_frames_guard = GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_PEDAL_FAULT_FRAMES);

  safety.hyundai_last_button_interaction = HYUNDAI_PREV_BUTTON_SAMPLES;

  safety.hyundai_main_button_prev = false;
  safety.hyundai_factory_main_on = false;
  safety.hyundai_pause_armed = false;
  safety.hyundai_pause_released_cnt = HYUNDAI_PAUSE_RELEASE_SAMPLES;
  hyundai_fc_cancel_reset();
  safety.hyundai_interceptor_pedal_fault = false;
  safety.hyundai_acc_main_on_prev = false;
  safety.hyundai_acc_main_on_tx = false;
  safety.hyundai_acc_main_on_mismatches = 0U;

#ifdef ALLOW_DEBUG
  const uint16_t HYUNDAI_PARAM_LONGITUDINAL = 4;
  safety_setup.hyundai_longitudinal = GET_FLAG(param, HYUNDAI_PARAM_LONGITUDINAL);
#else
  safety_setup.hyundai_longitudinal = false;
#endif

  // Pedal-long and the FCA11 brake test are only defined for non-SCC ICE cars (EMS16 gas/cruise signals, no SCC ECU to
  // fight with) and never coexist with SCC-replacement longitudinal. Safety modes that don't support them reset them after init.
  // cppcheck-suppress knownConditionTrueFalse ; hyundai_longitudinal is always false in non-ALLOW_DEBUG builds
  const bool non_scc_ice_no_long = safety_setup.hyundai_non_scc && !safety_setup.hyundai_longitudinal && !safety_setup.hyundai_camera_scc &&
                                   !safety_setup.hyundai_ev_gas_signal && !safety_setup.hyundai_hybrid_gas_signal && !safety_setup.hyundai_fcev_gas_signal;
  safety_setup.hyundai_gas_interceptor = GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_GAS_INTERCEPTOR) && non_scc_ice_no_long;
  safety_setup.hyundai_gas_interceptor_remapped = safety_setup.hyundai_gas_interceptor &&
                                     GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_GAS_INTERCEPTOR_REMAPPED);

  // FCA11 brake test (TEST-ONLY) takes precedence over the pedal: while armed there is no openpilot accel path at all
  // (no 0x200/0x700 TX).
  safety_setup.hyundai_fca11_brake_test = GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_FCA11_BRAKE_TEST) && non_scc_ice_no_long;
  if (safety_setup.hyundai_fca11_brake_test) {
    safety_setup.hyundai_gas_interceptor = false;
    safety_setup.hyundai_gas_interceptor_remapped = false;
  }
  // rolling extension: only on top of an armed bit 64 (so non-SCC ICE, no openpilot longitudinal, no pedal)
  safety_setup.hyundai_fca11_rolling_test = safety_setup.hyundai_fca11_brake_test && GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_FCA11_ROLLING_TEST);

  // parked LKAS11 sweep (TEST-ONLY, bit 512): non-SCC ICE, no openpilot longitudinal, never together with the FCA11
  // test bits (64/128 win: one test mode at a time). Like the FCA11 test it removes the pedal (no 0x200/0x700 TX) and
  // therefore FCA11 long (bit 256, which needs the pedal) as well.
  safety_setup.hyundai_lkas_park_test = GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_LKAS_PARK_TEST) && non_scc_ice_no_long &&
                           !safety_setup.hyundai_fca11_brake_test;
  if (safety_setup.hyundai_lkas_park_test) {
    safety_setup.hyundai_gas_interceptor = false;
    safety_setup.hyundai_gas_interceptor_remapped = false;
  }

  // PRODUCTION FCA11 long braking (bit 256) rides ON TOP of the gas interceptor: it needs the pedal active
  // (non-SCC ICE, no SCC-replacement longitudinal) and is mutually exclusive with the TEST bits (64/128), which
  // take over FCA11 for runner-driven research with openpilot disengaged. While armed, panda polices FCA11 decel
  // with its own window/cap/rate/budget rules (hyundai.h) IN ADDITION to the pedal checks; nothing about the pedal
  // path changes.
  safety_setup.hyundai_fca11_long = safety_setup.hyundai_gas_interceptor && !safety_setup.hyundai_fca11_brake_test &&
                       GET_FLAG(safety_setup.current_safety_param_sp, HYUNDAI_PARAM_SP_FCA11_LONG);
}

static void hyundai_common_cruise_state_check(const bool cruise_engaged) {
  // some newer HKG models can re-enable after spamming cancel button,
  // so keep track of user button presses to deny engagement if no interaction

  // enter controls on rising edge of ACC and recent user button press, exit controls when ACC off
  // (openpilot-managed longitudinal, incl. gas interceptor, uses the buttons instead: see hyundai_common_cruise_buttons_check)
  if (!(safety_setup.hyundai_longitudinal || safety_setup.hyundai_gas_interceptor)) {
    if (cruise_engaged && !safety.cruise_engaged_prev && (safety.hyundai_last_button_interaction < HYUNDAI_PREV_BUTTON_SAMPLES)) {
      enter_controls();
    }

    if (!cruise_engaged) {
      exit_controls();
    }
    safety.cruise_engaged_prev = cruise_engaged;
  } else if (safety_setup.hyundai_gas_interceptor) {
    // The factory (non-adaptive) cruise never grants controls here; it is locked out via its MAIN lamp instead
    // (hyundai_factory_main_on, hyundai.h). Tracked for visibility only: openpilot sends no CLU11 in this mode.
    safety.cruise_engaged_prev = cruise_engaged;
  } else {
  }
}

// Gas interceptor: called on every RX message (hyundai_rx_hook), so a brake press is caught even when it falls
// between two CLU11 samples. Brake during a pause/resume press (or its release debounce) cancels that resume.
// FCA11 long (bit 256) also reads hyundai_interceptor_pedal_fault (defined above, before hyundai_common_init).
static void hyundai_gas_interceptor_pedal_check(void) {
  if (safety.brake_pressed) {
    safety.hyundai_pause_armed = false;
  }
}

// pause/resume button state machine, gas interceptor only. Must run BEFORE the CANCEL-held clear below: a new press
// samples whether longitudinal was engaged at the moment the press began.
static void hyundai_gas_interceptor_pause_button_check(const uint8_t cruise_button) {
  if (cruise_button == HYUNDAI_BTN_CANCEL) {
    if (safety.hyundai_pause_released_cnt >= HYUNDAI_PAUSE_RELEASE_SAMPLES) {
      // new press (not a bounce of the previous one): may grant on its release if the brake is up and MAIN is off
      safety.hyundai_pause_armed = !safety.brake_pressed && !safety.hyundai_factory_main_on;
    }
    safety.hyundai_pause_released_cnt = 0U;
  } else if (cruise_button != 0U) {
    // rolled onto another cruise button: the pause press is abandoned (that button follows its own rules)
    safety.hyundai_pause_armed = false;
    safety.hyundai_pause_released_cnt = HYUNDAI_PAUSE_RELEASE_SAMPLES;
  } else if (safety.hyundai_pause_released_cnt < HYUNDAI_PAUSE_RELEASE_SAMPLES) {
    safety.hyundai_pause_released_cnt += 1U;
    if (safety.hyundai_pause_armed && !safety.brake_pressed && !safety.hyundai_factory_main_on &&
        (safety.hyundai_pause_released_cnt == HYUNDAI_PAUSE_RELEASE_SAMPLES)) {
      enter_controls();
      safety.hyundai_pause_armed = false;
    }
  } else {
  }
  // brake at any time during the press or its release debounce cancels the resume
  if (safety.brake_pressed) {
    safety.hyundai_pause_armed = false;
  }
}

static void hyundai_common_cruise_buttons_check(const uint8_t cruise_button, const bool main_button) {
  if ((cruise_button == HYUNDAI_BTN_RESUME) || (cruise_button == HYUNDAI_BTN_SET) || (cruise_button == HYUNDAI_BTN_CANCEL) || main_button) {
    safety.hyundai_last_button_interaction = 0U;
  } else {
    safety.hyundai_last_button_interaction = safety_min_uint8(safety.hyundai_last_button_interaction + 1U, HYUNDAI_PREV_BUTTON_SAMPLES);
  }

  if (safety_setup.hyundai_longitudinal || safety_setup.hyundai_gas_interceptor) {
    if (safety_setup.hyundai_gas_interceptor) {
      // pedal mode: the pause/resume release is the only grant; up/down (RES/SET) edges never grant (buttons-v3)
      hyundai_gas_interceptor_pause_button_check(cruise_button);
    } else {
      // enter controls on falling edge of resume or set
      bool set = (cruise_button != HYUNDAI_BTN_SET) && (safety.cruise_button_prev == HYUNDAI_BTN_SET);
      bool res = (cruise_button != HYUNDAI_BTN_RESUME) && (safety.cruise_button_prev == HYUNDAI_BTN_RESUME);
      // (upstream #4102 reset, moved into the SCC-replacement branch because the fork scopes set/res here (J2); 0064:
      // merged into the grant, two consecutive identical conditions trip cppcheck's duplicateCondition. enter_controls()
      // zeroes the mismatches too, so this is behaviour-identical. In pedal mode the grant is the pause/resume release,
      // see hyundai_gas_interceptor_pause_button_check)
      if (set || res) {
        enter_controls();
        safety.heartbeat_engaged_mismatches = 0U;
      }
    }

    // exit controls on cancel press
    if (cruise_button == HYUNDAI_BTN_CANCEL) {
      exit_controls();
    }

    // toggle main cruise state on rising edge of main cruise button
    // not for the gas interceptor: on non-SCC cars acc_main_on stays sourced from the factory cruise main lamp
    // (EMS16 CRUISE_LAMP_M), matching what sunnypilot reports as cruiseState.available, so there is a single writer
    if (main_button && !safety.hyundai_main_button_prev && safety_setup.hyundai_longitudinal_main_cruise_toggleable && !safety_setup.hyundai_gas_interceptor) {
      safety.acc_main_on = !safety.acc_main_on;
    }

    safety.cruise_button_prev = cruise_button;
    safety.hyundai_main_button_prev = main_button;
  }
}

static uint32_t hyundai_common_canfd_compute_checksum(const CANPacket_t *msg) {
  // CRC-16 lookup table for poly 0x1021 (CRC-16/XMODEM)
  // generated with: python3 -c 'f=lambda c:[c:=((c<<1)^0x1021)&0xFFFF if c&0x8000 else (c<<1)&0xFFFF for _ in range(8)][-1];print(",\n".join("  "+", ".join(f"0x{f(i<<8):04X}U" for i in range(r,min(r+12,256))) for r in range(0,256,12)))'
  static const uint16_t hyundai_canfd_crc_lut[256] = {
    0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U, 0x8108U, 0x9129U, 0xA14AU, 0xB16BU,
    0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU, 0x1231U, 0x0210U, 0x3273U, 0x2252U, 0x52B5U, 0x4294U, 0x72F7U, 0x62D6U,
    0x9339U, 0x8318U, 0xB37BU, 0xA35AU, 0xD3BDU, 0xC39CU, 0xF3FFU, 0xE3DEU, 0x2462U, 0x3443U, 0x0420U, 0x1401U,
    0x64E6U, 0x74C7U, 0x44A4U, 0x5485U, 0xA56AU, 0xB54BU, 0x8528U, 0x9509U, 0xE5EEU, 0xF5CFU, 0xC5ACU, 0xD58DU,
    0x3653U, 0x2672U, 0x1611U, 0x0630U, 0x76D7U, 0x66F6U, 0x5695U, 0x46B4U, 0xB75BU, 0xA77AU, 0x9719U, 0x8738U,
    0xF7DFU, 0xE7FEU, 0xD79DU, 0xC7BCU, 0x48C4U, 0x58E5U, 0x6886U, 0x78A7U, 0x0840U, 0x1861U, 0x2802U, 0x3823U,
    0xC9CCU, 0xD9EDU, 0xE98EU, 0xF9AFU, 0x8948U, 0x9969U, 0xA90AU, 0xB92BU, 0x5AF5U, 0x4AD4U, 0x7AB7U, 0x6A96U,
    0x1A71U, 0x0A50U, 0x3A33U, 0x2A12U, 0xDBFDU, 0xCBDCU, 0xFBBFU, 0xEB9EU, 0x9B79U, 0x8B58U, 0xBB3BU, 0xAB1AU,
    0x6CA6U, 0x7C87U, 0x4CE4U, 0x5CC5U, 0x2C22U, 0x3C03U, 0x0C60U, 0x1C41U, 0xEDAEU, 0xFD8FU, 0xCDECU, 0xDDCDU,
    0xAD2AU, 0xBD0BU, 0x8D68U, 0x9D49U, 0x7E97U, 0x6EB6U, 0x5ED5U, 0x4EF4U, 0x3E13U, 0x2E32U, 0x1E51U, 0x0E70U,
    0xFF9FU, 0xEFBEU, 0xDFDDU, 0xCFFCU, 0xBF1BU, 0xAF3AU, 0x9F59U, 0x8F78U, 0x9188U, 0x81A9U, 0xB1CAU, 0xA1EBU,
    0xD10CU, 0xC12DU, 0xF14EU, 0xE16FU, 0x1080U, 0x00A1U, 0x30C2U, 0x20E3U, 0x5004U, 0x4025U, 0x7046U, 0x6067U,
    0x83B9U, 0x9398U, 0xA3FBU, 0xB3DAU, 0xC33DU, 0xD31CU, 0xE37FU, 0xF35EU, 0x02B1U, 0x1290U, 0x22F3U, 0x32D2U,
    0x4235U, 0x5214U, 0x6277U, 0x7256U, 0xB5EAU, 0xA5CBU, 0x95A8U, 0x8589U, 0xF56EU, 0xE54FU, 0xD52CU, 0xC50DU,
    0x34E2U, 0x24C3U, 0x14A0U, 0x0481U, 0x7466U, 0x6447U, 0x5424U, 0x4405U, 0xA7DBU, 0xB7FAU, 0x8799U, 0x97B8U,
    0xE75FU, 0xF77EU, 0xC71DU, 0xD73CU, 0x26D3U, 0x36F2U, 0x0691U, 0x16B0U, 0x6657U, 0x7676U, 0x4615U, 0x5634U,
    0xD94CU, 0xC96DU, 0xF90EU, 0xE92FU, 0x99C8U, 0x89E9U, 0xB98AU, 0xA9ABU, 0x5844U, 0x4865U, 0x7806U, 0x6827U,
    0x18C0U, 0x08E1U, 0x3882U, 0x28A3U, 0xCB7DU, 0xDB5CU, 0xEB3FU, 0xFB1EU, 0x8BF9U, 0x9BD8U, 0xABBBU, 0xBB9AU,
    0x4A75U, 0x5A54U, 0x6A37U, 0x7A16U, 0x0AF1U, 0x1AD0U, 0x2AB3U, 0x3A92U, 0xFD2EU, 0xED0FU, 0xDD6CU, 0xCD4DU,
    0xBDAAU, 0xAD8BU, 0x9DE8U, 0x8DC9U, 0x7C26U, 0x6C07U, 0x5C64U, 0x4C45U, 0x3CA2U, 0x2C83U, 0x1CE0U, 0x0CC1U,
    0xEF1FU, 0xFF3EU, 0xCF5DU, 0xDF7CU, 0xAF9BU, 0xBFBAU, 0x8FD9U, 0x9FF8U, 0x6E17U, 0x7E36U, 0x4E55U, 0x5E74U,
    0x2E93U, 0x3EB2U, 0x0ED1U, 0x1EF0U
  };

  uint32_t len = GET_LEN(msg);
  uint32_t address = msg->addr;

  uint16_t crc = 0;

  for (uint32_t i = 2U; i < len; i++) {
    crc = (crc << 8U) ^ hyundai_canfd_crc_lut[(crc >> 8U) ^ msg->data[i]];
  }

  // Add address to crc
  crc = (crc << 8U) ^ hyundai_canfd_crc_lut[((uint32_t)crc >> 8U) ^ ((address >> 0U) & 0xFFU)];
  crc = (crc << 8U) ^ hyundai_canfd_crc_lut[((uint32_t)crc >> 8U) ^ ((address >> 8U) & 0xFFU)];

  if (len == 24U) {
    crc ^= 0x819dU;
  }
  if (len == 32U) {
    crc ^= 0x9f5bU;
  }

  return crc;
}

// reset mismatches on rising edge of acc_main_on to avoid rare race conditions when using non-PCM main cruise state
static void hyundai_common_reset_acc_main_on_mismatches(void) {
  if (safety.acc_main_on && !safety.hyundai_acc_main_on_prev) {
    safety.hyundai_acc_main_on_mismatches = 0U;
  }
  safety.hyundai_acc_main_on_prev = safety.acc_main_on;
}

// exit lateral controls allowed if sunnypilot and panda main cruise states are desynced
static void hyundai_common_acc_main_on_sync(void) {
  if (safety.acc_main_on && !safety.hyundai_acc_main_on_tx) {
    safety.hyundai_acc_main_on_mismatches += 1U;

    if (safety.hyundai_acc_main_on_mismatches >= 3U) {
      safety.acc_main_on = false;
      mads_exit_controls(MADS_DISENGAGE_REASON_NON_PCM_ACC_MAIN_DESYNC);
    }
  } else {
    safety.hyundai_acc_main_on_mismatches = 0U;
  }
}

#endif  // SAFETY_MODES_HYUNDAI_COMMON_H

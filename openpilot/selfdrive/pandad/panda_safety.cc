#include "selfdrive/pandad/pandad.h"

#include <cstdlib>

#include "openpilot/cereal/messaging/messaging.h"
#include "common/swaglog.h"

void PandaSafety::configureSafetyMode(bool is_onroad) {
  if (is_onroad && !safety_configured_) {
    updateMultiplexingMode();

    auto car_params = fetchCarParams();
    if (!car_params.empty()) {
      LOGW("got %lu bytes CarParams", car_params[0].size());
      LOGW("got %lu bytes CarParamsSP", car_params[1].size());
      setSafetyMode(car_params);
      safety_configured_ = true;
      // fork (L5 B, OWNER DECISION, default OFF): the FCA11 latch re-arm flag, read once with the session's safety mode
      fca11_rearm_allowed_ = (std::atoi(params_.get("HyundaiFca11PedalGuard").c_str()) & 4) != 0;
    }
  } else if (!is_onroad) {
    initialized_ = false;
    safety_configured_ = false;
    log_once_ = false;
    // fork (L5 B): a new onroad session starts with no re-arm state (its own setSafetyMode runs hyundai_init anyway)
    fca11_rearm_allowed_ = false;
    fca11_rearm_pending_ = 0;
    fca11_rearm_done_ = 0;
    fca11_rearm_ack_ = 0;
  }
}

// fork (L5 B, OWNER DECISION, default OFF: HyundaiFca11PedalGuard bit 2): the FCA11 braking-unavailable latch re-arm.
// The car layer (opendbc fca11_long.py) asks for it in carStateSP.fca11RearmRequest only while latched, parked at a dead
// stop with nothing engaged, after 5 s of a healthy pedal and CAN. Re-running setSafetyMode is the call every onroad
// start makes: set_safety_hooks -> hyundai_init clears hyundai_fca11_long_cut (and controls_allowed and the driver cut;
// a resume edge is needed again). Done only while the panda allows NO control (controls_allowed, lateral and
// longitudinal all clear) and runs the safety model this session configured; one 10 Hz tick later the panda must still
// report that model and param with no control allowed, and only then is the request acknowledged
// (pandaStates.fca11RearmAck). Each request is acted on at most once. The panda firmware is untouched.
void PandaSafety::serviceFca11Rearm(uint32_t request) {
  if (!fca11_rearm_allowed_ || !safety_configured_) {
    return;
  }
  auto health_opt = panda_->get_state();
  if (!health_opt) {
    return;
  }
  const health_t &h = *health_opt;
  const bool no_long = ((h.flags_pkt & HEALTH_FLAG_CONTROLS_ALLOWED) == 0U) && ((h.controls_allowed_sp_pkt & 2U) == 0U);
  const bool no_control = no_long && ((h.controls_allowed_sp_pkt & 1U) == 0U);

  if (fca11_rearm_pending_ != 0U) {
    const uint32_t pending = fca11_rearm_pending_;
    fca11_rearm_pending_ = 0U;
    // The verification ignores the LATERAL bit: right after hyundai_init the panda's MADS re-learns acc_main_on from the
    // next EMS16 frame, reads it as a main-cruise edge and grants lateral by itself for ~2-3 s, until the heartbeat says
    // MADS is off - exactly as after every onroad start (compiled-libsafety replay of d7, l5-latch/proofs/REPORT.md;
    // the car's own panda showed it at d7's arm). Requiring it clear here failed 95 % of the re-arms. The pre-check
    // below, before any re-arm, still requires every control bit clear.
    if (no_long && (h.safety_mode_pkt == fca11_rearm_mode_) && (h.safety_param_pkt == fca11_rearm_param_)) {
      fca11_rearm_ack_ = pending;
      LOGW("fca11 re-arm %u acknowledged", pending);
    } else {
      LOGE("fca11 re-arm %u NOT acknowledged: mode %d param %d no_long %d", pending, (int)h.safety_mode_pkt,
           (int)h.safety_param_pkt, (int)no_long);
    }
    return;
  }

  if ((request == 0U) || (request == fca11_rearm_done_)) {
    return;
  }
  fca11_rearm_done_ = request;
  const bool car_mode = (h.safety_mode_pkt != (uint8_t)cereal::CarParams::SafetyModel::SILENT) &&
                        (h.safety_mode_pkt != (uint8_t)cereal::CarParams::SafetyModel::NO_OUTPUT) &&
                        (h.safety_mode_pkt != (uint8_t)cereal::CarParams::SafetyModel::ELM327);
  if (!no_control || !car_mode) {
    LOGW("fca11 re-arm %u refused: no_control %d mode %d", request, (int)no_control, (int)h.safety_mode_pkt);
    return;
  }
  auto car_params = fetchCarParams();
  if (car_params.empty()) {
    return;
  }
  fca11_rearm_mode_ = h.safety_mode_pkt;
  fca11_rearm_param_ = h.safety_param_pkt;
  LOGW("fca11 re-arm %u: re-running setSafetyMode (hyundai_init clears the FCA11 cut)", request);
  setSafetyMode(car_params);
  fca11_rearm_pending_ = request;
}

void PandaSafety::updateMultiplexingMode() {
  // Initialize to ELM327 without OBD multiplexing for initial fingerprinting
  if (!initialized_) {
    prev_obd_multiplexing_ = false;
    panda_->set_safety_model(cereal::CarParams::SafetyModel::ELM327, 1U);
    initialized_ = true;
  }

  // Switch between multiplexing modes based on the OBD multiplexing request
  bool obd_multiplexing_requested = params_.getBool("ObdMultiplexingEnabled");
  if (obd_multiplexing_requested != prev_obd_multiplexing_) {
    const uint16_t safety_param = obd_multiplexing_requested ? 0U : 1U;
    panda_->set_safety_model(cereal::CarParams::SafetyModel::ELM327, safety_param);
    prev_obd_multiplexing_ = obd_multiplexing_requested;
    params_.putBool("ObdMultiplexingChanged", true);
  }
}

// TODO-SP: Use structs instead of vector
std::vector<std::string> PandaSafety::fetchCarParams() {
  if (!params_.getBool("FirmwareQueryDone")) {
    return {};
  }

  if (!log_once_) {
    LOGW("Finished FW query, Waiting for params to set safety model");
    log_once_ = true;
  }

  if (!params_.getBool("ControlsReady")) {
    return {};
  }
  return {params_.get("CarParams"), params_.get("CarParamsSP")};
}

// TODO-SP: Use structs instead of vector
void PandaSafety::setSafetyMode(const std::vector<std::string> &params_string) {
  AlignedBuffer aligned_buf;
  AlignedBuffer aligned_buf_sp;

  capnp::FlatArrayMessageReader cmsg(aligned_buf.align(params_string[0].data(), params_string[0].size()));
  cereal::CarParams::Reader car_params = cmsg.getRoot<cereal::CarParams>();

  capnp::FlatArrayMessageReader cmsg_sp(aligned_buf_sp.align(params_string[1].data(), params_string[1].size()));
  cereal::CarParamsSP::Reader car_params_sp = cmsg_sp.getRoot<cereal::CarParamsSP>();

  auto safety_configs = car_params.getSafetyConfigs();
  uint16_t alternative_experience = car_params.getAlternativeExperience();
  uint16_t safety_param_sp = car_params_sp.getSafetyParam();

  cereal::CarParams::SafetyModel safety_model = safety_configs[0].getSafetyModel();
  uint16_t safety_param = safety_configs[0].getSafetyParam();

  LOGW("setting safety model: %d, param: %d, alternative experience: %d, param_sp: %d", (int)safety_model, safety_param, alternative_experience, safety_param_sp);
  panda_->set_alternative_experience(alternative_experience, safety_param_sp);
  panda_->set_safety_model(safety_model, safety_param);
}

bool PandaSafety::getOffroadMode() {
  auto offroad_mode = params_.getBool("OffroadMode");
  return offroad_mode;
}

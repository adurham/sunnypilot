#pragma once

#include <string>

#include "common/params.h"
#include "selfdrive/pandad/panda.h"

void pandad_main_thread(std::string serial);

// deprecated devices
static const std::vector<cereal::PandaState::PandaType> SUPPORTED_PANDA_TYPES = {
  cereal::PandaState::PandaType::RED_PANDA,
  cereal::PandaState::PandaType::TRES,
  cereal::PandaState::PandaType::CUATRO,
};


class PandaSafety {
public:
  PandaSafety(Panda *panda) : panda_(panda) {}
  void configureSafetyMode(bool is_onroad);
  bool getOffroadMode();
  // fork (L5 B, OWNER DECISION, default OFF): the FCA11 latch re-arm (panda_safety.cc)
  void serviceFca11Rearm(uint32_t request);
  uint32_t fca11RearmAck() const { return fca11_rearm_ack_; }

private:
  void updateMultiplexingMode();
  std::vector<std::string> fetchCarParams();
  void setSafetyMode(const std::vector<std::string> &params_string);

  bool initialized_ = false;
  bool log_once_ = false;
  bool safety_configured_ = false;
  bool prev_obd_multiplexing_ = false;
  bool fca11_rearm_allowed_ = false;   // HyundaiFca11PedalGuard bit 2, read once when the session's safety is set
  uint32_t fca11_rearm_pending_ = 0;   // a re-arm done on the previous tick, verified before it is acknowledged
  uint32_t fca11_rearm_done_ = 0;      // the last request acted on (never acted on twice)
  uint32_t fca11_rearm_ack_ = 0;       // published as pandaStates.fca11RearmAck
  uint8_t fca11_rearm_mode_ = 0;       // the safety model / param the re-arm must find unchanged
  uint16_t fca11_rearm_param_ = 0;
  Panda *panda_;
  Params params_;
};

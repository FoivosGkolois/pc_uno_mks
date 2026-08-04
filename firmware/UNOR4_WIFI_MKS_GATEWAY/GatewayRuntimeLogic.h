#pragma once

// Compatibility umbrella for existing host tests and downstream includes.
// New code should include StandaloneTestController.h and MksMotorBackend.h
// directly so the high-level test profile and the motor backend boundary stay
// explicit.
#include "StandaloneTestController.h"
#include "MksMotorBackend.h"

namespace gateway_runtime {

using TestPhase = standalone_test::TestPhase;
using TestEvent = standalone_test::TestEvent;
using TimedTestController = standalone_test::StandaloneTestController;
using MksMotorBackend = mks_backend::MksMotorBackend;

inline const char* phaseName(TestPhase phase) {
  return standalone_test::phaseName(phase);
}

inline int64_t slewTowardUa(int64_t current_ua, int64_t target_ua,
                            int32_t slew_ma_s, uint32_t dt_us) {
  return mks_backend::slewTowardUa(
      current_ua, target_ua, slew_ma_s, dt_us);
}

inline int32_t roundUaToMa(int64_t value_ua) {
  return mks_backend::roundUaToMa(value_ua);
}

}  // namespace gateway_runtime

#pragma once

#include <stdint.h>

namespace mks_backend {

inline int64_t slewTowardUa(int64_t current_ua, int64_t target_ua,
                            int32_t slew_ma_s, uint32_t dt_us) {
  if (current_ua == target_ua) return current_ua;
  int64_t step_ua =
      (static_cast<int64_t>(slew_ma_s) * static_cast<int64_t>(dt_us)) / 1000LL;
  if (step_ua < 1) step_ua = 1;
  if (current_ua < target_ua) {
    const int64_t delta = target_ua - current_ua;
    return current_ua + (delta < step_ua ? delta : step_ua);
  }
  const int64_t delta = current_ua - target_ua;
  return current_ua - (delta < step_ua ? delta : step_ua);
}

inline int32_t roundUaToMa(int64_t value_ua) {
  if (value_ua >= 0) return static_cast<int32_t>((value_ua + 500LL) / 1000LL);
  return static_cast<int32_t>((value_ua - 500LL) / 1000LL);
}

// Owns the single motor-command input and the existing deterministic
// effort -> current target shaping. UART transactions remain in the gateway
// transport layer; this class is deliberately independent of USB and GUI code.
class MksMotorBackend {
 public:
  void configure(int32_t iq_limit_ma, int32_t slew_ma_s,
                 int32_t command_sign) {
    iq_limit_ma_ = iq_limit_ma;
    slew_ma_s_ = slew_ma_s;
    command_sign_ = command_sign;
  }

  void configureProfile(int32_t iq_limit_ma, int32_t slew_ma_s) {
    iq_limit_ma_ = iq_limit_ma;
    slew_ma_s_ = slew_ma_s;
  }

  void resetTarget() {
    requested_effort_milli_ = 0;
    desired_internal_ua_ = 0;
    applied_internal_ua_ = 0;
  }

  void setEffortMilli(int32_t effort_milli) {
    requested_effort_milli_ = effort_milli;
  }

  void service(uint32_t dt_us) {
    const int64_t desired_user_ua =
        static_cast<int64_t>(requested_effort_milli_) *
        static_cast<int64_t>(iq_limit_ma_);
    desired_internal_ua_ =
        static_cast<int64_t>(command_sign_) * desired_user_ua;

    applied_internal_ua_ = slewTowardUa(
        applied_internal_ua_, desired_internal_ua_, slew_ma_s_, dt_us);

    const int64_t signed_limit = static_cast<int64_t>(iq_limit_ma_);
    const int64_t absolute_limit_ua =
        (signed_limit < 0 ? -signed_limit : signed_limit) * 1000LL;
    if (applied_internal_ua_ > absolute_limit_ua) {
      applied_internal_ua_ = absolute_limit_ua;
    } else if (applied_internal_ua_ < -absolute_limit_ua) {
      applied_internal_ua_ = -absolute_limit_ua;
    }
  }

  int32_t requestedEffortMilli() const { return requested_effort_milli_; }
  int32_t iqLimitMa() const { return iq_limit_ma_; }
  int32_t slewMaPerSecond() const { return slew_ma_s_; }
  int32_t commandSign() const { return command_sign_; }
  int64_t desiredInternalUa() const { return desired_internal_ua_; }
  int64_t appliedInternalUa() const { return applied_internal_ua_; }
  int32_t targetMilliamp() const { return roundUaToMa(applied_internal_ua_); }

 private:
  int32_t requested_effort_milli_ = 0;
  int32_t iq_limit_ma_ = 1000;
  int32_t slew_ma_s_ = 300;
  int32_t command_sign_ = 1;
  int64_t desired_internal_ua_ = 0;
  int64_t applied_internal_ua_ = 0;
};

}  // namespace mks_backend

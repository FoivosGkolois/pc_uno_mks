#pragma once

#include <math.h>
#include <stdint.h>

namespace standalone_test {

enum class TestPhase : uint8_t {
  IDLE = 0,
  RAMP_UP = 1,
  HOLD = 2,
  RAMP_DOWN = 3,
};

enum class TestEvent : uint8_t {
  NONE = 0,
  HOLD_STARTED = 1,
  RAMP_DOWN_STARTED = 2,
  COMPLETE = 3,
  ABORTED = 4,
};

enum class RampProfile : uint8_t {
  LINEAR = 0,
  SMOOTHSTEP = 1,
  S_CURVE = 2,
  EXPONENTIAL = 3,
};

inline bool validRampProfile(int32_t value) {
  return value >= static_cast<int32_t>(RampProfile::LINEAR) &&
         value <= static_cast<int32_t>(RampProfile::EXPONENTIAL);
}

inline const char* rampProfileName(RampProfile profile) {
  switch (profile) {
    case RampProfile::LINEAR: return "LINEAR";
    case RampProfile::SMOOTHSTEP: return "SMOOTHSTEP";
    case RampProfile::S_CURVE: return "S_CURVE";
    case RampProfile::EXPONENTIAL: return "EXPONENTIAL";
  }
  return "UNKNOWN";
}

inline const char* phaseName(TestPhase phase) {
  switch (phase) {
    case TestPhase::IDLE: return "IDLE";
    case TestPhase::RAMP_UP: return "RAMP_UP";
    case TestPhase::HOLD: return "HOLD";
    case TestPhase::RAMP_DOWN: return "RAMP_DOWN";
  }
  return "UNKNOWN";
}

inline float effortFromMilli(int32_t effort_milli) {
  return static_cast<float>(effort_milli) / 1000.0f;
}

inline float clamp01(float value) {
  if (value <= 0.0f) return 0.0f;
  if (value >= 1.0f) return 1.0f;
  return value;
}

inline float profileValue(RampProfile profile, float progress,
                          bool descending) {
  const float p = clamp01(progress);
  switch (profile) {
    case RampProfile::LINEAR:
      return p;
    case RampProfile::SMOOTHSTEP:
      return p * p * (3.0f - 2.0f * p);
    case RampProfile::S_CURVE:
      return p * p * p * (p * (p * 6.0f - 15.0f) + 10.0f);
    case RampProfile::EXPONENTIAL: {
      constexpr float k = 3.0f;
      if (descending) {
        return (1.0f - expf(-k * p)) / (1.0f - expf(-k));
      }
      return (expf(k * p) - 1.0f) / (expf(k) - 1.0f);
    }
  }
  return p;
}

inline float maximumProfileSlope(RampProfile profile) {
  switch (profile) {
    case RampProfile::LINEAR: return 1.0f;
    case RampProfile::SMOOTHSTEP: return 1.5f;
    case RampProfile::S_CURVE: return 1.875f;
    case RampProfile::EXPONENTIAL: {
      constexpr float k = 3.0f;
      return k * expf(k) / (expf(k) - 1.0f);
    }
  }
  return 1.0f;
}

inline uint32_t rampDurationMs(float effort_magnitude, int32_t iq_limit_ma,
                               int32_t slew_ma_s, RampProfile profile) {
  if (effort_magnitude <= 0.0f || iq_limit_ma <= 0 || slew_ma_s <= 0) return 0;
  const float target_ma = effort_magnitude * static_cast<float>(iq_limit_ma);
  const float duration_ms =
      1000.0f * target_ma * maximumProfileSlope(profile) /
      static_cast<float>(slew_ma_s);
  if (duration_ms < 1.0f) return 1;
  if (duration_ms > 4294967040.0f) return 0xFFFFFF00u;
  return static_cast<uint32_t>(duration_ms + 0.5f);
}

class StandaloneTestController {
 public:
  bool start(float effort, uint32_t hold_ms, int32_t iq_limit_ma,
             int32_t slew_ma_s, RampProfile rise_profile,
             RampProfile fall_profile, uint32_t now_ms) {
    if (active_) return false;
    active_ = true;
    cancelled_ = false;
    phase_ = TestPhase::RAMP_UP;
    effort_ = effort;
    hold_ms_ = hold_ms;
    rise_profile_ = rise_profile;
    fall_profile_ = fall_profile;
    rise_duration_ms_ = rampDurationMs(
        fabsf(effort_), iq_limit_ma, slew_ma_s, rise_profile_);
    full_fall_duration_ms_ = rampDurationMs(
        fabsf(effort_), iq_limit_ma, slew_ma_s, fall_profile_);
    fall_duration_ms_ = full_fall_duration_ms_;
    fall_start_effort_ = effort_;
    phase_started_ms_ = now_ms;
    return true;
  }

  bool abort(uint32_t now_ms) {
    if (!active_) return false;
    const float current_effort = requestedEffort(now_ms);
    cancelled_ = true;
    phase_ = TestPhase::RAMP_DOWN;
    fall_start_effort_ = current_effort;
    if (fabsf(effort_) > 0.000001f) {
      fall_duration_ms_ = static_cast<uint32_t>(
          static_cast<float>(full_fall_duration_ms_) *
          fabsf(current_effort / effort_) + 0.5f);
    } else {
      fall_duration_ms_ = 0;
    }
    phase_started_ms_ = now_ms;
    return true;
  }

  void reset() {
    active_ = false;
    cancelled_ = false;
    phase_ = TestPhase::IDLE;
    effort_ = 0.0f;
    fall_start_effort_ = 0.0f;
    hold_ms_ = 0;
    rise_duration_ms_ = 0;
    full_fall_duration_ms_ = 0;
    fall_duration_ms_ = 0;
    phase_started_ms_ = 0;
    rise_profile_ = RampProfile::LINEAR;
    fall_profile_ = RampProfile::LINEAR;
  }

  bool active() const { return active_; }
  bool cancelled() const { return cancelled_; }
  TestPhase phase() const { return phase_; }
  float effort() const { return effort_; }
  uint32_t holdMs() const { return hold_ms_; }
  uint32_t riseDurationMs() const { return rise_duration_ms_; }
  uint32_t fallDurationMs() const { return full_fall_duration_ms_; }
  RampProfile riseProfile() const { return rise_profile_; }
  RampProfile fallProfile() const { return fall_profile_; }

  float requestedEffort(uint32_t now_ms) const {
    if (!active_) return 0.0f;
    if (phase_ == TestPhase::HOLD) return effort_;
    const uint32_t elapsed = static_cast<uint32_t>(now_ms - phase_started_ms_);
    if (phase_ == TestPhase::RAMP_UP) {
      if (rise_duration_ms_ == 0) return effort_;
      const float progress = static_cast<float>(elapsed) /
                             static_cast<float>(rise_duration_ms_);
      return effort_ * profileValue(rise_profile_, progress, false);
    }
    if (phase_ == TestPhase::RAMP_DOWN) {
      if (fall_duration_ms_ == 0) return 0.0f;
      const float progress = static_cast<float>(elapsed) /
                             static_cast<float>(fall_duration_ms_);
      return fall_start_effort_ *
             (1.0f - profileValue(fall_profile_, progress, true));
    }
    return 0.0f;
  }

  TestEvent update(uint32_t now_ms, int64_t applied_ua, int64_t target_ua) {
    if (!active_) return TestEvent::NONE;
    const uint32_t elapsed = static_cast<uint32_t>(now_ms - phase_started_ms_);

    if (phase_ == TestPhase::RAMP_UP && elapsed >= rise_duration_ms_ &&
        applied_ua == target_ua) {
      phase_ = TestPhase::HOLD;
      phase_started_ms_ = now_ms;
      return TestEvent::HOLD_STARTED;
    }

    if (phase_ == TestPhase::HOLD && elapsed >= hold_ms_) {
      phase_ = TestPhase::RAMP_DOWN;
      fall_start_effort_ = effort_;
      fall_duration_ms_ = full_fall_duration_ms_;
      phase_started_ms_ = now_ms;
      return TestEvent::RAMP_DOWN_STARTED;
    }

    if (phase_ == TestPhase::RAMP_DOWN && elapsed >= fall_duration_ms_ &&
        applied_ua == 0) {
      const bool was_cancelled = cancelled_;
      reset();
      return was_cancelled ? TestEvent::ABORTED : TestEvent::COMPLETE;
    }

    return TestEvent::NONE;
  }

 private:
  bool active_ = false;
  bool cancelled_ = false;
  TestPhase phase_ = TestPhase::IDLE;
  float effort_ = 0.0f;
  float fall_start_effort_ = 0.0f;
  uint32_t hold_ms_ = 0;
  uint32_t rise_duration_ms_ = 0;
  uint32_t full_fall_duration_ms_ = 0;
  uint32_t fall_duration_ms_ = 0;
  uint32_t phase_started_ms_ = 0;
  RampProfile rise_profile_ = RampProfile::LINEAR;
  RampProfile fall_profile_ = RampProfile::LINEAR;
};

}  // namespace standalone_test

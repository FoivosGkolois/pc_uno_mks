#pragma once

#include <math.h>
#include <stdint.h>

namespace standalone_test {

enum class TestMode : uint8_t {
  LEGACY = 0,
  PULSE = 1,
  STAIRCASE = 2,
  SINE = 3,
};

enum class TestPhase : uint8_t {
  IDLE = 0,
  RAMP_UP = 1,
  HOLD = 2,
  RAMP_DOWN = 3,
  ZERO_WAIT = 4,
  STAIR_RAMP = 5,
  STAIR_HOLD = 6,
  SINE_RAMP_OFFSET = 7,
  SINE_STABILIZE = 8,
  SINE_ACTIVE = 9,
  SINE_RAMP_ZERO = 10,
};

enum class TestEvent : uint8_t {
  NONE = 0,
  HOLD_STARTED = 1,
  RAMP_DOWN_STARTED = 2,
  COMPLETE = 3,
  ABORTED = 4,
  STABILIZATION_STARTED = 5,
  SINE_STARTED = 6,
  RETURN_TO_ZERO_STARTED = 7,
};

constexpr uint32_t kSineStabilizationMs = 2000;
constexpr float kTwoPi = 6.28318530717958647692f;

inline const char* modeName(TestMode mode) {
  switch (mode) {
    case TestMode::LEGACY: return "LEGACY";
    case TestMode::PULSE: return "PULSE";
    case TestMode::STAIRCASE: return "STAIRCASE";
    case TestMode::SINE: return "SINE";
  }
  return "UNKNOWN";
}

inline const char* phaseName(TestPhase phase) {
  switch (phase) {
    case TestPhase::IDLE: return "IDLE";
    case TestPhase::RAMP_UP: return "RAMP_UP";
    case TestPhase::HOLD: return "HOLD";
    case TestPhase::RAMP_DOWN: return "RAMP_DOWN";
    case TestPhase::ZERO_WAIT: return "ZERO_WAIT";
    case TestPhase::STAIR_RAMP: return "STAIR_RAMP";
    case TestPhase::STAIR_HOLD: return "STAIR_HOLD";
    case TestPhase::SINE_RAMP_OFFSET: return "SINE_RAMP_OFFSET";
    case TestPhase::SINE_STABILIZE: return "SINE_STABILIZE";
    case TestPhase::SINE_ACTIVE: return "SINE_ACTIVE";
    case TestPhase::SINE_RAMP_ZERO: return "SINE_RAMP_ZERO";
  }
  return "UNKNOWN";
}

inline float effortFromMilli(int32_t effort_milli) {
  return static_cast<float>(effort_milli) / 1000.0f;
}

inline int32_t effortToMilli(float effort) {
  const float scaled = effort * 1000.0f;
  return scaled >= 0.0f
             ? static_cast<int32_t>(scaled + 0.5f)
             : static_cast<int32_t>(scaled - 0.5f);
}

inline int32_t absoluteInt32(int32_t value) {
  return value < 0 ? -value : value;
}

class StandaloneTestController {
 public:
  // Compatibility entry point: preserves the exact original single-pulse test.
  bool start(float effort, uint32_t hold_ms, uint32_t now_ms) {
    return startLegacy(effort, hold_ms, now_ms);
  }

  bool startLegacy(float effort, uint32_t hold_ms, uint32_t now_ms) {
    if (active_) return false;
    reset();
    active_ = true;
    mode_ = TestMode::LEGACY;
    phase_ = TestPhase::RAMP_UP;
    effort_ = effort;
    hold_ms_ = hold_ms;
    phase_started_ms_ = now_ms;
    return true;
  }

  bool startPulse(float effort, uint32_t hold_ms, uint32_t zero_ms,
                  uint32_t pulse_count, uint32_t now_ms) {
    if (active_ || pulse_count == 0) return false;
    reset();
    active_ = true;
    mode_ = TestMode::PULSE;
    phase_ = TestPhase::RAMP_UP;
    effort_ = effort;
    hold_ms_ = hold_ms;
    zero_ms_ = zero_ms;
    pulse_count_ = pulse_count;
    pulse_index_ = 0;
    phase_started_ms_ = now_ms;
    return true;
  }

  bool startStaircase(float max_effort, float effort_step, uint32_t hold_ms,
                      uint32_t now_ms) {
    if (active_) return false;
    const int32_t step_milli = absoluteInt32(effortToMilli(effort_step));
    if (step_milli <= 0) return false;

    reset();
    active_ = true;
    mode_ = TestMode::STAIRCASE;
    phase_ = TestPhase::STAIR_RAMP;
    hold_ms_ = hold_ms;
    stair_max_milli_ = effortToMilli(max_effort);
    stair_step_milli_ = step_milli;
    stair_sign_ = stair_max_milli_ < 0 ? -1 : 1;
    stair_max_abs_milli_ = absoluteInt32(stair_max_milli_);
    stair_ascending_ = true;
    const int32_t first_abs = stair_max_abs_milli_ < stair_step_milli_
                                  ? stair_max_abs_milli_
                                  : stair_step_milli_;
    stair_target_milli_ = stair_sign_ * first_abs;
    phase_started_ms_ = now_ms;
    return true;
  }

  bool startSine(float amplitude, uint32_t frequency_millihz,
                 uint32_t duration_ms, float offset, uint32_t now_ms) {
    if (active_ || frequency_millihz == 0) return false;
    reset();
    active_ = true;
    mode_ = TestMode::SINE;
    phase_ = TestPhase::SINE_RAMP_OFFSET;
    sine_amplitude_ = amplitude;
    sine_frequency_millihz_ = frequency_millihz;
    sine_duration_ms_ = duration_ms;
    sine_offset_ = offset;
    phase_started_ms_ = now_ms;
    return true;
  }

  bool abort(uint32_t now_ms) {
    if (!active_) return false;
    cancelled_ = true;
    phase_ = TestPhase::RAMP_DOWN;
    phase_started_ms_ = now_ms;
    return true;
  }

  void reset() {
    active_ = false;
    cancelled_ = false;
    mode_ = TestMode::LEGACY;
    phase_ = TestPhase::IDLE;
    effort_ = 0.0f;
    hold_ms_ = 0;
    zero_ms_ = 0;
    pulse_count_ = 0;
    pulse_index_ = 0;
    stair_max_milli_ = 0;
    stair_max_abs_milli_ = 0;
    stair_step_milli_ = 0;
    stair_target_milli_ = 0;
    stair_sign_ = 1;
    stair_ascending_ = true;
    sine_amplitude_ = 0.0f;
    sine_frequency_millihz_ = 0;
    sine_duration_ms_ = 0;
    sine_offset_ = 0.0f;
    sine_started_ms_ = 0;
    phase_started_ms_ = 0;
  }

  bool active() const { return active_; }
  bool cancelled() const { return cancelled_; }
  TestMode mode() const { return mode_; }
  TestPhase phase() const { return phase_; }
  float effort() const { return effort_; }
  uint32_t holdMs() const { return hold_ms_; }
  uint32_t zeroMs() const { return zero_ms_; }
  uint32_t pulseCount() const { return pulse_count_; }
  float maxEffort() const { return effortFromMilli(stair_max_milli_); }
  float stepEffort() const { return effortFromMilli(stair_step_milli_); }
  float sineAmplitude() const { return sine_amplitude_; }
  uint32_t sineFrequencyMillihz() const { return sine_frequency_millihz_; }
  uint32_t sineDurationMs() const { return sine_duration_ms_; }
  float sineOffset() const { return sine_offset_; }

  float requestedEffort(uint32_t now_ms) const {
    if (!active_ || cancelled_) return 0.0f;

    switch (mode_) {
      case TestMode::LEGACY:
        return (phase_ == TestPhase::RAMP_UP || phase_ == TestPhase::HOLD)
                   ? effort_
                   : 0.0f;

      case TestMode::PULSE:
        return (phase_ == TestPhase::RAMP_UP || phase_ == TestPhase::HOLD)
                   ? effort_
                   : 0.0f;

      case TestMode::STAIRCASE:
        return effortFromMilli(stair_target_milli_);

      case TestMode::SINE:
        if (phase_ == TestPhase::SINE_RAMP_OFFSET ||
            phase_ == TestPhase::SINE_STABILIZE) {
          return sine_offset_;
        }
        if (phase_ == TestPhase::SINE_ACTIVE) {
          const uint32_t elapsed_ms =
              static_cast<uint32_t>(now_ms - sine_started_ms_);
          const float elapsed_s = static_cast<float>(elapsed_ms) / 1000.0f;
          const float frequency_hz =
              static_cast<float>(sine_frequency_millihz_) / 1000.0f;
          return sine_offset_ + sine_amplitude_ *
                                    sinf(kTwoPi * frequency_hz * elapsed_s);
        }
        return 0.0f;
    }
    return 0.0f;
  }

  TestEvent update(uint32_t now_ms, int64_t applied_ua, int64_t target_ua) {
    if (!active_) return TestEvent::NONE;

    if (cancelled_) {
      if (applied_ua == 0) {
        reset();
        return TestEvent::ABORTED;
      }
      return TestEvent::NONE;
    }

    switch (mode_) {
      case TestMode::LEGACY:
        return updateLegacy(now_ms, applied_ua, target_ua);
      case TestMode::PULSE:
        return updatePulse(now_ms, applied_ua, target_ua);
      case TestMode::STAIRCASE:
        return updateStaircase(now_ms, applied_ua, target_ua);
      case TestMode::SINE:
        return updateSine(now_ms, applied_ua, target_ua);
    }
    return TestEvent::NONE;
  }

 private:
  TestEvent updateLegacy(uint32_t now_ms, int64_t applied_ua,
                         int64_t target_ua) {
    if (phase_ == TestPhase::RAMP_UP && applied_ua == target_ua) {
      phase_ = TestPhase::HOLD;
      phase_started_ms_ = now_ms;
      return TestEvent::HOLD_STARTED;
    }

    if (phase_ == TestPhase::HOLD &&
        static_cast<uint32_t>(now_ms - phase_started_ms_) >= hold_ms_) {
      phase_ = TestPhase::RAMP_DOWN;
      phase_started_ms_ = now_ms;
      return TestEvent::RAMP_DOWN_STARTED;
    }

    if (phase_ == TestPhase::RAMP_DOWN && applied_ua == 0) {
      reset();
      return TestEvent::COMPLETE;
    }

    return TestEvent::NONE;
  }

  TestEvent updatePulse(uint32_t now_ms, int64_t applied_ua,
                        int64_t target_ua) {
    if (phase_ == TestPhase::RAMP_UP && applied_ua == target_ua) {
      phase_ = TestPhase::HOLD;
      phase_started_ms_ = now_ms;
      return TestEvent::HOLD_STARTED;
    }

    if (phase_ == TestPhase::HOLD &&
        static_cast<uint32_t>(now_ms - phase_started_ms_) >= hold_ms_) {
      phase_ = TestPhase::RAMP_DOWN;
      phase_started_ms_ = now_ms;
      return TestEvent::RAMP_DOWN_STARTED;
    }

    if (phase_ == TestPhase::RAMP_DOWN && applied_ua == 0) {
      if (pulse_index_ + 1u >= pulse_count_) {
        reset();
        return TestEvent::COMPLETE;
      }
      phase_ = TestPhase::ZERO_WAIT;
      phase_started_ms_ = now_ms;
      return TestEvent::NONE;
    }

    if (phase_ == TestPhase::ZERO_WAIT &&
        static_cast<uint32_t>(now_ms - phase_started_ms_) >= zero_ms_) {
      ++pulse_index_;
      phase_ = TestPhase::RAMP_UP;
      phase_started_ms_ = now_ms;
    }

    return TestEvent::NONE;
  }

  void advanceStaircaseTarget() {
    const int32_t current_abs = absoluteInt32(stair_target_milli_);

    if (stair_ascending_) {
      if (current_abs < stair_max_abs_milli_) {
        int32_t next_abs = current_abs + stair_step_milli_;
        if (next_abs > stair_max_abs_milli_) next_abs = stair_max_abs_milli_;
        stair_target_milli_ = stair_sign_ * next_abs;
        return;
      }

      stair_ascending_ = false;
      if (stair_max_abs_milli_ == 0) {
        stair_target_milli_ = 0;
        return;
      }
      const int32_t next_abs =
          ((stair_max_abs_milli_ - 1) / stair_step_milli_) * stair_step_milli_;
      stair_target_milli_ = stair_sign_ * next_abs;
      return;
    }

    int32_t next_abs = current_abs - stair_step_milli_;
    if (next_abs < 0) next_abs = 0;
    stair_target_milli_ = stair_sign_ * next_abs;
  }

  TestEvent updateStaircase(uint32_t now_ms, int64_t applied_ua,
                            int64_t target_ua) {
    if (phase_ == TestPhase::STAIR_RAMP && applied_ua == target_ua) {
      if (!stair_ascending_ && stair_target_milli_ == 0) {
        reset();
        return TestEvent::COMPLETE;
      }
      phase_ = TestPhase::STAIR_HOLD;
      phase_started_ms_ = now_ms;
      return TestEvent::HOLD_STARTED;
    }

    if (phase_ == TestPhase::STAIR_HOLD &&
        static_cast<uint32_t>(now_ms - phase_started_ms_) >= hold_ms_) {
      advanceStaircaseTarget();
      phase_ = TestPhase::STAIR_RAMP;
      phase_started_ms_ = now_ms;
    }

    return TestEvent::NONE;
  }

  TestEvent updateSine(uint32_t now_ms, int64_t applied_ua,
                       int64_t target_ua) {
    if (phase_ == TestPhase::SINE_RAMP_OFFSET && applied_ua == target_ua) {
      phase_ = TestPhase::SINE_STABILIZE;
      phase_started_ms_ = now_ms;
      return TestEvent::STABILIZATION_STARTED;
    }

    if (phase_ == TestPhase::SINE_STABILIZE &&
        static_cast<uint32_t>(now_ms - phase_started_ms_) >=
            kSineStabilizationMs) {
      phase_ = TestPhase::SINE_ACTIVE;
      phase_started_ms_ = now_ms;
      sine_started_ms_ = now_ms;
      return TestEvent::SINE_STARTED;
    }

    if (phase_ == TestPhase::SINE_ACTIVE &&
        static_cast<uint32_t>(now_ms - sine_started_ms_) >= sine_duration_ms_) {
      phase_ = TestPhase::SINE_RAMP_ZERO;
      phase_started_ms_ = now_ms;
      return TestEvent::RETURN_TO_ZERO_STARTED;
    }

    if (phase_ == TestPhase::SINE_RAMP_ZERO && applied_ua == 0) {
      reset();
      return TestEvent::COMPLETE;
    }

    return TestEvent::NONE;
  }

  bool active_ = false;
  bool cancelled_ = false;
  TestMode mode_ = TestMode::LEGACY;
  TestPhase phase_ = TestPhase::IDLE;

  float effort_ = 0.0f;
  uint32_t hold_ms_ = 0;
  uint32_t zero_ms_ = 0;
  uint32_t pulse_count_ = 0;
  uint32_t pulse_index_ = 0;

  int32_t stair_max_milli_ = 0;
  int32_t stair_max_abs_milli_ = 0;
  int32_t stair_step_milli_ = 0;
  int32_t stair_target_milli_ = 0;
  int32_t stair_sign_ = 1;
  bool stair_ascending_ = true;

  float sine_amplitude_ = 0.0f;
  uint32_t sine_frequency_millihz_ = 0;
  uint32_t sine_duration_ms_ = 0;
  float sine_offset_ = 0.0f;
  uint32_t sine_started_ms_ = 0;

  uint32_t phase_started_ms_ = 0;
};

}  // namespace standalone_test

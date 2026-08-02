#pragma once

#include <stdint.h>

namespace gateway_runtime {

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

inline const char* phaseName(TestPhase phase) {
  switch (phase) {
    case TestPhase::IDLE: return "IDLE";
    case TestPhase::RAMP_UP: return "RAMP_UP";
    case TestPhase::HOLD: return "HOLD";
    case TestPhase::RAMP_DOWN: return "RAMP_DOWN";
  }
  return "UNKNOWN";
}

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

class TimedTestController {
 public:
  bool start(int32_t effort_milli, uint32_t hold_ms, uint32_t now_ms) {
    if (active_) return false;
    active_ = true;
    cancelled_ = false;
    phase_ = TestPhase::RAMP_UP;
    effort_milli_ = effort_milli;
    hold_ms_ = hold_ms;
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
    phase_ = TestPhase::IDLE;
    effort_milli_ = 0;
    hold_ms_ = 0;
    phase_started_ms_ = 0;
  }

  bool active() const { return active_; }
  bool cancelled() const { return cancelled_; }
  TestPhase phase() const { return phase_; }
  int32_t effortMilli() const { return effort_milli_; }
  uint32_t holdMs() const { return hold_ms_; }

  int32_t requestedEffortMilli() const {
    if (!active_) return 0;
    return (phase_ == TestPhase::RAMP_UP || phase_ == TestPhase::HOLD)
               ? effort_milli_
               : 0;
  }

  TestEvent update(uint32_t now_ms, int64_t applied_ua, int64_t target_ua) {
    if (!active_) return TestEvent::NONE;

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
  int32_t effort_milli_ = 0;
  uint32_t hold_ms_ = 0;
  uint32_t phase_started_ms_ = 0;
};

}  // namespace gateway_runtime

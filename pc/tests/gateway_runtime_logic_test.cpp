#include <cassert>
#include <cstdint>
#include "GatewayRuntimeLogic.h"

using gateway_runtime::TestEvent;
using gateway_runtime::TestPhase;
using gateway_runtime::TimedTestController;

int main() {
  // Low slew values must retain sub-mA precision instead of rounding to 1 mA/tick.
  int64_t current_ua = 0;
  for (int i = 0; i < 10; ++i) {
    current_ua = gateway_runtime::slewTowardUa(current_ua, 10000, 10, 10000);
  }
  assert(current_ua == 1000);  // 0.01 A/s for 0.1 s = 1 mA.

  TimedTestController test;
  assert(test.start(1.0f, 500, 0));
  assert(test.phase() == TestPhase::RAMP_UP);

  // 100 mA target with 100 mA/s slew: ramp-up takes exactly 1 s.
  current_ua = 0;
  TestEvent event = TestEvent::NONE;
  uint32_t now_ms = 0;
  for (int i = 0; i < 100; ++i) {
    now_ms += 10;
    current_ua = gateway_runtime::slewTowardUa(current_ua, 100000, 100, 10000);
    event = test.update(now_ms, current_ua, 100000);
  }
  assert(current_ua == 100000);
  assert(event == TestEvent::HOLD_STARTED);
  assert(test.phase() == TestPhase::HOLD);

  // Hold duration starts only after the target is reached.
  assert(test.update(1499, current_ua, 100000) == TestEvent::NONE);
  assert(test.update(1500, current_ua, 100000) == TestEvent::RAMP_DOWN_STARTED);
  assert(test.phase() == TestPhase::RAMP_DOWN);

  // Ramp-down uses the same slew and completes at true zero.
  event = TestEvent::NONE;
  for (int i = 0; i < 100; ++i) {
    now_ms = 1510 + static_cast<uint32_t>(i) * 10;
    current_ua = gateway_runtime::slewTowardUa(current_ua, 0, 100, 10000);
    event = test.update(now_ms, current_ua, 0);
  }
  assert(current_ua == 0);
  assert(event == TestEvent::COMPLETE);
  assert(!test.active());

  // User abort changes only the phase; it still ramps safely to zero.
  assert(test.start(-0.5f, 5000, 3000));
  current_ua = -20000;
  assert(test.abort(3200));
  assert(test.phase() == TestPhase::RAMP_DOWN);
  while (current_ua != 0) {
    current_ua = gateway_runtime::slewTowardUa(current_ua, 0, 100, 10000);
  }
  assert(test.update(4000, current_ua, 0) == TestEvent::ABORTED);
  assert(!test.active());

  // Irregular scheduler intervals must preserve the requested physical slew.
  current_ua = 0;
  for (int i = 0; i < 100; ++i) {
    current_ua = gateway_runtime::slewTowardUa(current_ua, 50000, 25, 7000);
    current_ua = gateway_runtime::slewTowardUa(current_ua, 50000, 25, 13000);
  }
  assert(current_ua == 50000);  // 25 mA/s for exactly 2 s.

  // Negative targets use the same deterministic slew and exact endpoint.
  current_ua = 0;
  for (int i = 0; i < 50; ++i) {
    current_ua = gateway_runtime::slewTowardUa(current_ua, -25000, 50, 10000);
  }
  assert(current_ua == -25000);


  // The extracted backend keeps exactly the legacy integer mapping and slew.
  gateway_runtime::MksMotorBackend backend;
  backend.configure(100, 100, 1);
  backend.setEffort(1.0f);
  for (int i = 0; i < 100; ++i) backend.service(10000);
  assert(backend.desiredInternalUa() == 100000);
  assert(backend.appliedInternalUa() == 100000);
  assert(backend.targetMilliamp() == 100);

  // Test-only profile updates must preserve the configured hardware sign.
  backend.configure(200, 200, -1);
  backend.resetTarget();
  backend.configureProfile(50, 50);
  backend.setEffort(0.5f);
  for (int i = 0; i < 50; ++i) backend.service(10000);
  assert(backend.commandSign() == -1);
  assert(backend.desiredInternalUa() == -25000);
  assert(backend.appliedInternalUa() == -25000);
  assert(backend.targetMilliamp() == -25);
  backend.resetTarget();
  assert(backend.effort() == 0.0f);
  assert(backend.appliedInternalUa() == 0);

  // Active sine may bypass the ramp slew without changing the default backend behavior.
  backend.configure(1000, 10, 1);
  backend.resetTarget();
  backend.setEffort(0.5f);
  backend.service(10000, false);
  assert(backend.appliedInternalUa() == 500000);
  backend.resetTarget();

  // Repeated pulse: hold starts only at target, zero wait starts only at true zero.
  TimedTestController pulse;
  assert(pulse.startPulse(0.5f, 100, 50, 2, 0));
  assert(pulse.requestedEffort(0) == 0.5f);
  assert(pulse.update(0, 500000, 500000) == TestEvent::HOLD_STARTED);
  assert(pulse.update(99, 500000, 500000) == TestEvent::NONE);
  assert(pulse.update(100, 500000, 500000) == TestEvent::RAMP_DOWN_STARTED);
  assert(pulse.requestedEffort(100) == 0.0f);
  assert(pulse.update(110, 0, 0) == TestEvent::NONE);
  assert(pulse.phase() == TestPhase::ZERO_WAIT);
  assert(pulse.update(159, 0, 0) == TestEvent::NONE);
  assert(pulse.update(160, 0, 0) == TestEvent::NONE);
  assert(pulse.phase() == TestPhase::RAMP_UP);
  assert(pulse.requestedEffort(160) == 0.5f);
  assert(pulse.update(170, 500000, 500000) == TestEvent::HOLD_STARTED);
  assert(pulse.update(270, 500000, 500000) == TestEvent::RAMP_DOWN_STARTED);
  assert(pulse.update(280, 0, 0) == TestEvent::COMPLETE);
  assert(!pulse.active());

  // Staircase reaches the exact max even when step does not divide it, then mirrors down.
  TimedTestController stair;
  assert(stair.startStaircase(0.8f, 0.25f, 100, 0));
  const int32_t expected_stair_milli[] = {250, 500, 750, 800, 750, 500, 250, 0};
  uint32_t stair_now = 0;
  for (size_t i = 0; i < 7; ++i) {
    assert(standalone_test::effortToMilli(stair.requestedEffort(stair_now)) ==
           expected_stair_milli[i]);
    const int64_t target_ua = static_cast<int64_t>(expected_stair_milli[i]) * 1000LL;
    assert(stair.update(stair_now, target_ua, target_ua) == TestEvent::HOLD_STARTED);
    stair_now += 100;
    assert(stair.update(stair_now, target_ua, target_ua) == TestEvent::NONE);
    stair_now += 10;
  }
  assert(standalone_test::effortToMilli(stair.requestedEffort(stair_now)) == 0);
  assert(stair.update(stair_now, 0, 0) == TestEvent::COMPLETE);
  assert(!stair.active());

  // Sine: ramp to offset, fixed 2 s stabilization, active sine, then safe zero return.
  TimedTestController sine;
  assert(sine.startSine(0.5f, 1000, 1000, 0.5f, 0));
  assert(sine.requestedEffort(0) == 0.5f);
  assert(sine.update(0, 500000, 500000) == TestEvent::STABILIZATION_STARTED);
  assert(sine.update(1999, 500000, 500000) == TestEvent::NONE);
  assert(sine.update(2000, 500000, 500000) == TestEvent::SINE_STARTED);
  assert(standalone_test::effortToMilli(sine.requestedEffort(2000)) == 500);
  assert(standalone_test::effortToMilli(sine.requestedEffort(2250)) == 1000);
  assert(standalone_test::effortToMilli(sine.requestedEffort(2500)) == 500);
  assert(standalone_test::effortToMilli(sine.requestedEffort(2750)) == 0);
  assert(sine.update(3000, 500000, 500000) == TestEvent::RETURN_TO_ZERO_STARTED);
  assert(sine.requestedEffort(3010) == 0.0f);
  assert(sine.update(3010, 0, 0) == TestEvent::COMPLETE);
  assert(!sine.active());

  // Every legacy GUI effort step maps to exactly the same internal target.
  // This proves that the new float boundary is behavior-preserving.
  const int32_t limits_ma[] = {50, 1000, 4000, 7000};
  const int32_t signs[] = {-1, 1};
  for (int32_t limit_ma : limits_ma) {
    for (int32_t sign : signs) {
      backend.configure(limit_ma, 1000000, sign);
      for (int32_t effort_milli = -1000; effort_milli <= 1000; ++effort_milli) {
        backend.resetTarget();
        backend.setEffort(standalone_test::effortFromMilli(effort_milli));
        backend.service(1000000);
        const int64_t expected_ua =
            static_cast<int64_t>(sign) *
            static_cast<int64_t>(effort_milli) *
            static_cast<int64_t>(limit_ma);
        assert(backend.desiredInternalUa() == expected_ua);
        assert(backend.appliedInternalUa() == expected_ua);
      }
    }
  }

  // Long deterministic A/B run: the float interface must produce the exact
  // same desired and slewed current as the previous integer implementation.
  uint32_t rng = 0x5A17C9E3u;
  auto nextRandom = [&rng]() -> uint32_t {
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
  };
  int64_t legacy_applied_ua = 0;
  backend.resetTarget();
  for (int step = 0; step < 400000; ++step) {
    const int32_t effort_milli =
        static_cast<int32_t>(nextRandom() % 2001u) - 1000;
    const int32_t limit_ma =
        50 + static_cast<int32_t>(nextRandom() % 6951u);
    const int32_t slew_ma_s =
        1 + static_cast<int32_t>(nextRandom() % 200000u);
    const int32_t sign = (nextRandom() & 1u) ? 1 : -1;
    const uint32_t dt_us = 1u + (nextRandom() % 30000u);
    backend.configure(limit_ma, slew_ma_s, sign);
    backend.setEffort(standalone_test::effortFromMilli(effort_milli));
    backend.service(dt_us);

    const int64_t legacy_desired_ua =
        static_cast<int64_t>(sign) *
        static_cast<int64_t>(effort_milli) *
        static_cast<int64_t>(limit_ma);
    legacy_applied_ua = gateway_runtime::slewTowardUa(
        legacy_applied_ua, legacy_desired_ua, slew_ma_s, dt_us);
    const int64_t limit_ua = static_cast<int64_t>(limit_ma) * 1000LL;
    if (legacy_applied_ua > limit_ua) legacy_applied_ua = limit_ua;
    if (legacy_applied_ua < -limit_ua) legacy_applied_ua = -limit_ua;

    assert(backend.desiredInternalUa() == legacy_desired_ua);
    assert(backend.appliedInternalUa() == legacy_applied_ua);
  }

  // Out-of-range and NaN inputs fail closed at the single backend boundary.
  backend.configure(1000, 1000000, 1);
  backend.resetTarget();
  backend.setEffort(2.0f);
  backend.service(1000000);
  assert(backend.effort() == 1.0f);
  assert(backend.desiredInternalUa() == 1000000);
  backend.resetTarget();
  backend.setEffort(-2.0f);
  backend.service(1000000);
  assert(backend.effort() == -1.0f);
  assert(backend.desiredInternalUa() == -1000000);
  backend.resetTarget();
  const float nan_effort = 0.0f / 0.0f;
  backend.setEffort(nan_effort);
  backend.service(1000000);
  assert(backend.effort() == 0.0f);
  assert(backend.desiredInternalUa() == 0);

  // Starting a second test while one is active is rejected.
  assert(test.start(0.1f, 1000, 0));
  assert(!test.start(0.2f, 1000, 0));
  test.reset();

  // Unsigned time arithmetic keeps HOLD correct across millis() wrap.
  const uint32_t near_wrap = 0xFFFFFF00u;
  assert(test.start(0.0f, 500, near_wrap));
  assert(test.update(near_wrap, 0, 0) == TestEvent::HOLD_STARTED);
  assert(test.update(0x000000F3u, 0, 0) == TestEvent::NONE);
  assert(test.update(0x000000F4u, 0, 0) == TestEvent::RAMP_DOWN_STARTED);
  assert(test.update(0x000000FEu, 0, 0) == TestEvent::COMPLETE);

  return 0;
}

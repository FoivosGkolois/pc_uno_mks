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
  assert(test.start(1000, 500, 0));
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
  assert(test.start(-500, 5000, 3000));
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
  backend.setEffortMilli(1000);
  for (int i = 0; i < 100; ++i) backend.service(10000);
  assert(backend.desiredInternalUa() == 100000);
  assert(backend.appliedInternalUa() == 100000);
  assert(backend.targetMilliamp() == 100);

  // Test-only profile updates must preserve the configured hardware sign.
  backend.configure(200, 200, -1);
  backend.resetTarget();
  backend.configureProfile(50, 50);
  backend.setEffortMilli(500);
  for (int i = 0; i < 50; ++i) backend.service(10000);
  assert(backend.commandSign() == -1);
  assert(backend.desiredInternalUa() == -25000);
  assert(backend.appliedInternalUa() == -25000);
  assert(backend.targetMilliamp() == -25);
  backend.resetTarget();
  assert(backend.requestedEffortMilli() == 0);
  assert(backend.appliedInternalUa() == 0);

  // Starting a second test while one is active is rejected.
  assert(test.start(100, 1000, 0));
  assert(!test.start(200, 1000, 0));
  test.reset();

  // Unsigned time arithmetic keeps HOLD correct across millis() wrap.
  const uint32_t near_wrap = 0xFFFFFF00u;
  assert(test.start(0, 500, near_wrap));
  assert(test.update(near_wrap, 0, 0) == TestEvent::HOLD_STARTED);
  assert(test.update(0x000000F3u, 0, 0) == TestEvent::NONE);
  assert(test.update(0x000000F4u, 0, 0) == TestEvent::RAMP_DOWN_STARTED);
  assert(test.update(0x000000FEu, 0, 0) == TestEvent::COMPLETE);

  return 0;
}

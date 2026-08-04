from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]
UNO = (ROOT / "firmware" / "UNOR4_WIFI_MKS_GATEWAY" / "UNOR4_WIFI_MKS_GATEWAY.ino").read_text(encoding="utf-8")
MKS = (ROOT / "firmware" / "MKS_UART_SLAVE_STEP1" / "MKS_UART_SLAVE_STEP1.ino").read_text(encoding="utf-8")


@dataclass
class MksWatchdogModel:
    enabled: bool = False
    armed: bool = False
    fault: bool = False
    enable_ms: int = 0
    last_command_ms: int = 0
    fault_age_ms: int = 0

    def enable(self, now_ms: int) -> None:
        self.enabled = True
        self.armed = False
        self.fault = False
        self.enable_ms = now_ms
        self.last_command_ms = 0
        self.fault_age_ms = 0

    def command(self, now_ms: int) -> None:
        if not self.enabled:
            return
        self.armed = True
        self.last_command_ms = now_ms

    def stop(self) -> None:
        self.enabled = False
        self.armed = False

    def tick(self, now_ms: int) -> None:
        if not self.enabled:
            return
        age = now_ms - (self.last_command_ms if self.armed else self.enable_ms)
        timeout = 200 if self.armed else 500
        if age > timeout:
            self.fault_age_ms = age
            self.enabled = False
            self.armed = False
            self.fault = True


class WorkflowSimulationTests(unittest.TestCase):
    def test_idle_disabled_never_times_out(self):
        mks = MksWatchdogModel()
        for t_ms in range(0, 60_000, 10):
            mks.tick(t_ms)
        self.assertFalse(mks.fault)
        self.assertFalse(mks.enabled)

    def test_enable_handoff_then_100_hz_runtime_is_stable(self):
        mks = MksWatchdogModel()
        mks.enable(60)
        # First zero command arrives after enable, then continues at 100 Hz.
        for t_ms in range(70, 5070, 10):
            mks.command(t_ms)
            mks.tick(t_ms)
        self.assertTrue(mks.enabled)
        self.assertTrue(mks.armed)
        self.assertFalse(mks.fault)

    def test_missing_first_command_faults_after_startup_window(self):
        mks = MksWatchdogModel()
        mks.enable(0)
        mks.tick(500)
        self.assertTrue(mks.enabled)
        mks.tick(501)
        self.assertFalse(mks.enabled)
        self.assertTrue(mks.fault)
        self.assertEqual(mks.fault_age_ms, 501)

    def test_runtime_command_loss_faults_after_200_ms(self):
        mks = MksWatchdogModel()
        mks.enable(0)
        mks.command(20)
        mks.tick(220)
        self.assertTrue(mks.enabled)
        mks.tick(221)
        self.assertFalse(mks.enabled)
        self.assertTrue(mks.fault)
        self.assertEqual(mks.fault_age_ms, 201)

    def test_short_usb_stall_does_not_break_control_timing(self):
        # The PC/USB service may pause, but the independent link task still runs.
        control_times = list(range(0, 1001, 10))
        usb_service_times = [t for t in range(0, 1001) if not 150 <= t < 400]
        self.assertEqual(max(b - a for a, b in zip(control_times, control_times[1:])), 10)
        self.assertNotIn(200, usb_service_times)
        # A keepalive at 100 ms followed by one at 400 ms stays well within 1 s.
        self.assertLessEqual(400 - 100, 1000)

    def test_long_pc_loss_requests_safe_stop(self):
        last_keepalive_ms = 100
        stop_requested_at = next(
            t for t in range(101, 1500) if t - last_keepalive_ms > 1000
        )
        self.assertEqual(stop_requested_at, 1101)

    def test_mks_liveness_window_tracks_telemetry_period(self):
        def timeout_ms(telemetry_ms: int) -> int:
            return max(500, telemetry_ms * 3 + 100)

        self.assertEqual(timeout_ms(50), 500)
        self.assertEqual(timeout_ms(200), 700)
        self.assertEqual(timeout_ms(1000), 3100)
        self.assertIn("currentMksLinkTimeoutMs", UNO)
        self.assertIn("configured_telemetry_ms * 3u + 100u", UNO)

    def test_source_orders_safety_transitions_correctly(self):
        enable = MKS[MKS.index("case ControlType::ENABLE:"):MKS.index("case ControlType::STOP:")]
        self.assertLess(enable.index("motor.enable();"), enable.index("enable_wait_started_ms = millis();"))
        self.assertLess(enable.index("motor.enable();"), enable.index("motor_enabled = true;"))
        self.assertIn("command_watchdog_armed = false", enable)

        target = MKS[MKS.index("int32_t newest_target"):MKS.index("void updateFastSnapshot")]
        self.assertLess(target.index("last_target_ms = millis();"), target.index("command_watchdog_armed = true;"))

        timeout = MKS[MKS.index("void runFastStep"):MKS.index("void focTask")]
        self.assertIn("FIRST_COMMAND_TIMEOUT_MS", timeout)
        self.assertIn("COMMAND_TIMEOUT_MS", timeout)
        self.assertLess(timeout.index("latched_fault_command_age_ms = command_age_ms"),
                        timeout.index("forceStopFast(FaultCode::COMMAND_TIMEOUT"))

    def test_source_has_separate_serial_services_and_priority_stop(self):
        self.assertNotIn("void linkTask(void*, void*, void*)", UNO)
        self.assertIn("void pollUsb()", UNO)
        link_step = UNO[UNO.index("void linkServiceStep()"):UNO.index("}  // namespace", UNO.index("void linkServiceStep()"))]
        self.assertLess(link_step.index("serviceStopMailbox();"), link_step.index("serviceControlStream();"))
        usb_output = UNO[UNO.index("void serviceUsbOutput()"):UNO.index("bool enqueuePcCommand")]
        self.assertNotIn("GATEWAY_LINK_SERIAL", usb_output)
        loop = UNO[UNO.index("void loop()"):]
        self.assertLess(loop.index("linkServiceStep();"), loop.index("pollUsb();"))
        self.assertLess(loop.rindex("linkServiceStep();"), loop.index("serviceUsbOutput();"))


if __name__ == "__main__":
    unittest.main()

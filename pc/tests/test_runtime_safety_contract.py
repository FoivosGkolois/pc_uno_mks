from __future__ import annotations

import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MKS = (ROOT / "firmware" / "MKS_UART_SLAVE_STEP1" / "MKS_UART_SLAVE_STEP1.ino").read_text(encoding="utf-8")
UNO = (ROOT / "firmware" / "UNOQ_UART_MASTER_STEP1" / "UNOQ_UART_MASTER_STEP1.ino").read_text(encoding="utf-8")
APP = (ROOT / "pc" / "app.py").read_text(encoding="utf-8")
SERIAL_CLIENT = (ROOT / "pc" / "serial_client.py").read_text(encoding="utf-8")
CONFIG_MODEL = (ROOT / "pc" / "config_model.py").read_text(encoding="utf-8")


def function_body(source: str, function_name: str) -> str:
    match = re.search(rf"\b(?:void|bool)\s+{re.escape(function_name)}\s*\([^)]*\)\s*\{{", source)
    if not match:
        raise AssertionError(f"Function not found: {function_name}")
    start = match.end()
    depth = 1
    index = start
    while index < len(source) and depth:
        if source[index] == "{":
            depth += 1
        elif source[index] == "}":
            depth -= 1
        index += 1
    return source[start:index - 1]


class RuntimeSafetyContractTests(unittest.TestCase):
    def test_proven_voltage_init_then_current_enable(self):
        configure = function_body(MKS, "configureMotorBeforeInit")
        fast_control = function_body(MKS, "processControlCommandsFast")
        self.assertIn("TorqueControlType::voltage", configure)
        self.assertIn("TorqueControlType::foc_current", fast_control)
        self.assertLess(fast_control.index("motor.target = 0.0f"),
                        fast_control.index("motor.torque_controller = TorqueControlType::foc_current"))
        self.assertLess(fast_control.index("motor.torque_controller = TorqueControlType::foc_current"),
                        fast_control.index("motor.enable()"))

    def test_init_requires_valid_config(self):
        self.assertIn("init_config_received", MKS)
        self.assertIn("ReasonCode::CONFIG_INIT_FIRST", MKS)
        self.assertIn("validateInitConfig(candidate)", MKS)
        self.assertIn("kConfigInitPayloadSize", UNO)

    def test_runtime_payloads_are_explicit_and_validated(self):
        self.assertIn("decodePI", MKS)
        self.assertNotIn("validatePI", MKS)
        self.assertIn("ReasonCode::INVALID_ENABLE_CONFIG", MKS)
        self.assertIn("d.getI16(target_ma)", MKS)

    def test_runtime_is_100_hz_and_telemetry_is_not_queued(self):
        self.assertIn("kControlPeriodUs = 10000", UNO)
        self.assertIn("sendTelemetry", MKS)
        telemetry = function_body(MKS, "sendTelemetry")
        self.assertIn("reliable_active.valid", telemetry)
        self.assertIn("reliable_queue_count", telemetry)
        self.assertIn("10 <= self.telemetry_ms <= 1000", CONFIG_MODEL)

    def test_telemetry_sequence_supports_drop_detection(self):
        self.assertIn("++telemetry_sequence", MKS)
        self.assertIn("dropped_samples", APP)
        self.assertIn("expected = (self.last_sample_seq + 1) & 0xFFFF", APP)
        self.assertIn("gap = (sequence - expected) & 0xFFFF", APP)

    def test_start_test_carries_complete_test_parameters(self):
        start = APP[APP.index("    def start_test"):APP.index("    def _after_test_request")]
        self.assertIn("effort_milli=milli(self.cfg.effort)", start)
        self.assertIn("duration_ms=round(self.cfg.test_duration_s * 1000.0)", start)
        self.assertIn("iq_limit_ma=milli(self.cfg.iq_limit_a)", start)
        self.assertIn("slew_ma_s=milli(self.cfg.current_slew_a_s)", start)
        self.assertNotIn("IQ_LIMIT_EXCEEDS_ENABLED_CEILING", UNO)
        self.assertIn("iq_limit_ma = cmd.iq_limit_ma", UNO)

    def test_unsolicited_reliable_events_have_unique_sequences(self):
        self.assertIn("uint16_t event_sequence = 0", MKS)
        self.assertIn("allocateEventSequence()", MKS)
        response = function_body(MKS, "sendRuntimeResponse")
        self.assertIn("response.sequence != 0", response)
        self.assertIn("allocateEventSequence()", response)
        duplicate = function_body(MKS, "isDuplicateReliableRequest")
        self.assertIn("reliable_active.type != MessageType::EVENT", duplicate)
        self.assertIn("reliable_queue[i].type != MessageType::EVENT", duplicate)

    def test_test_started_event_is_aligned_with_first_control_frame(self):
        handler = function_body(UNO, "handleControlCommand")
        self.assertIn("test_start_event_pending = true", handler)
        stream = function_body(UNO, "serviceControlStream")
        send_pos = stream.index("sendBinary(MessageType::CONTROL_CMD")
        event_pos = stream.index('sendUsbEvent("INFO", "TEST_STARTED"')
        self.assertLess(send_pos, event_pos)

    def test_keepalive_is_independent_of_gui_rendering(self):
        self.assertIn("_keepalive_thread", SERIAL_CLIENT)
        self.assertIn("_keepalive_worker", SERIAL_CLIENT)
        periodic = APP[APP.index("    def _periodic"):APP.index("    def _refresh_pending_done")]
        self.assertNotIn("KEEPALIVE", periodic)
        self.assertIn("kPcTimeoutMs = 3500", UNO)

    def test_enable_pending_is_covered_by_pc_keepalive(self):
        enable = APP[APP.index("    def enable_motor"):APP.index("    def _after_enable")]
        self.assertLess(enable.index("set_keepalive_enabled(True)"), enable.index("self._send("))
        pc_timeout = UNO[UNO.index("void servicePcTimeout"):UNO.index("uint32_t currentMksLinkTimeoutMs")]
        self.assertIn("GatewayMode::ENABLE_PENDING", pc_timeout)

    def test_reconnect_cannot_reuse_old_reader_thread(self):
        self.assertIn("self.serial is serial_port", SERIAL_CLIENT)
        self.assertIn("reader_thread.join(timeout=0.5)", SERIAL_CLIENT)

    def test_stop_preserves_fault_and_reset_clears_it(self):
        fast_control = function_body(MKS, "processControlCommandsFast")
        self.assertIn("preserve_fault", fast_control)
        self.assertIn("ControlType::RESET_FAULT", fast_control)
        self.assertIn("forceStopFast(FaultCode::NONE, false)", fast_control)

    def test_reset_session_is_safe_and_transactions_are_sequential(self):
        self.assertIn("clearGatewaySession();", UNO)
        self.assertIn("MessageType::SAFE_SYNC_REQ", UNO)
        self.assertIn('self._send("HELLO", on_ack=self._after_hello)', APP)
        self.assertNotIn('self._send("STATUS"', APP)
        self.assertNotIn("_after_initial_status", APP)

    def test_gui_distinguishes_hardware_and_communication_failure(self):
        self.assertIn("FOC RESULT NOT CONFIRMED — COMMUNICATION FAILURE", APP)
        self.assertIn("FOC INITIALIZATION FAILED", APP)
        self.assertIn("INIT_PROGRESS", APP)


if __name__ == "__main__":
    unittest.main()

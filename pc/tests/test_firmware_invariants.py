from __future__ import annotations

import hashlib
import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
UNO_PATH = ROOT / "firmware" / "UNOR4_WIFI_MKS_GATEWAY" / "UNOR4_WIFI_MKS_GATEWAY.ino"
MKS_PATH = ROOT / "firmware" / "MKS_UART_SLAVE_STEP1" / "MKS_UART_SLAVE_STEP1.ino"
UNO_HEADER_PATH = ROOT / "firmware" / "UNOR4_WIFI_MKS_GATEWAY" / "BinaryLinkProtocol.h"
MKS_HEADER_PATH = ROOT / "firmware" / "MKS_UART_SLAVE_STEP1" / "BinaryLinkProtocol.h"
STANDALONE_TEST_PATH = ROOT / "firmware" / "UNOR4_WIFI_MKS_GATEWAY" / "StandaloneTestController.h"
MOTOR_BACKEND_PATH = ROOT / "firmware" / "UNOR4_WIFI_MKS_GATEWAY" / "MksMotorBackend.h"
UNO = UNO_PATH.read_text(encoding="utf-8")
MKS = MKS_PATH.read_text(encoding="utf-8")
HEADER = UNO_HEADER_PATH.read_text(encoding="utf-8")
STANDALONE_TEST = STANDALONE_TEST_PATH.read_text(encoding="utf-8")
MOTOR_BACKEND = MOTOR_BACKEND_PATH.read_text(encoding="utf-8")


def body(source: str, function_name: str) -> str:
    match = re.search(rf"\b(?:void|bool|ReasonCode)\s+{re.escape(function_name)}\s*\([^)]*\)\s*\{{", source)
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


class FirmwareInvariantTests(unittest.TestCase):
    def test_shared_protocol_is_byte_identical(self):
        self.assertEqual(
            hashlib.sha256(UNO_HEADER_PATH.read_bytes()).digest(),
            hashlib.sha256(MKS_HEADER_PATH.read_bytes()).digest(),
        )

    def test_binary_frame_fits_bounded_uart_buffer(self):
        self.assertIn("kMaxWireFrameSize <= 64", HEADER)
        self.assertIn("COBS", HEADER)
        self.assertIn("crc16CcittFalse", HEADER)
        self.assertIn("No raw C/C++ structs", HEADER)

    def test_standalone_profile_and_motor_backend_are_separated(self):
        self.assertIn('#include "StandaloneTestController.h"', UNO)
        self.assertIn('#include "MksMotorBackend.h"', UNO)
        self.assertIn("StandaloneTestController", STANDALONE_TEST)
        self.assertIn("requestedEffort", STANDALONE_TEST)
        self.assertNotIn("CONTROL_CMD", STANDALONE_TEST)
        self.assertIn("class MksMotorBackend", MOTOR_BACKEND)
        self.assertIn("setEffort(float effort)", MOTOR_BACKEND)
        self.assertIn("float effort_cmd_", MOTOR_BACKEND)
        self.assertNotIn("requested_effort_milli_", MOTOR_BACKEND)
        self.assertIn("slew_ma_s_", MOTOR_BACKEND)
        self.assertNotIn("Serial", MOTOR_BACKEND)
        self.assertIn("MessageType::CONTROL_CMD", UNO)
        self.assertNotIn('SET_EFFORT', MKS)



    def test_characterization_imus_are_monitoring_only(self):
        self.assertIn('#include "KneeImuSensor.h"', UNO)
        self.assertIn('knee_imu_sensor::begin();', UNO)
        sampler = body(UNO, "serviceCharacterizationTelemetry")
        self.assertIn('knee_imu_sensor::read(micros())', sampler)
        self.assertIn('if (!test_stream_active) return;', sampler)
        control = body(UNO, "serviceControlStream")
        self.assertNotIn('knee_imu_sensor', control)
        self.assertNotIn('Wire1', control)
        loop = body(UNO, "loop")
        self.assertIn('serviceCharacterizationTelemetry();', loop)
        self.assertIn('knee_imu_sensor::service(gateway_mode == GatewayMode::SAFE_IDLE)', loop)

    def test_fixed_motor_settings_are_canonical(self):
        self.assertIn("kFixedAlignmentVoltageMv = 2000", UNO)
        self.assertIn("kFixedFocPeriodUs = 250", UNO)
        self.assertIn("kFixedTelemetryMs = 10", UNO)
        self.assertIn("kFixedModulation = 1", UNO)
        self.assertIn("kFixedMotorPolarity = 1", UNO)
        self.assertIn("FIXED_ALIGNMENT_VOLTAGE_MV = 2000", MKS)
        self.assertIn("FIXED_FOC_PERIOD_US = 250", MKS)
        self.assertIn("FIXED_TELEMETRY_MS = 10", MKS)
        self.assertIn("FOCModulationType::SpaceVectorPWM", MKS)

    def test_both_watchdogs_exist(self):
        self.assertIn("kPcTimeoutMs", UNO)
        self.assertIn("COMMAND_TIMEOUT_MS", MKS)
        self.assertIn("FaultCode::COMMAND_TIMEOUT", MKS)

    def test_safe_default_output_flow(self):
        self.assertIn("hardOutputsOff();", body(MKS, "setup"))
        init_body = body(MKS, "initializeFOC")
        self.assertIn("motor.disable();", init_body)
        self.assertIn("hardOutputsOff();", init_body)
        self.assertIn("MOTOR_ENABLED_AT_ZERO", MKS)

    def test_no_uart_in_fast_task(self):
        for function_name in ("runFastStep", "focTask"):
            fast = body(MKS, function_name)
            for forbidden in ("Serial.", "LinkSerial.", "sendPacketNow", "queueReliable"):
                self.assertNotIn(forbidden, fast)

    def test_init_is_event_based_not_polled(self):
        init_request = UNO[UNO.index('strcmp(cmd.name, "INIT_FOC")'):
                           UNO.index('strcmp(cmd.name, "APPLY_PI")')]
        self.assertNotIn("STATUS_REQ", init_request)
        self.assertIn("INIT_STARTED", UNO)
        self.assertIn("INIT_PROGRESS", UNO)
        self.assertIn("INIT_RESULT", UNO)

    def test_no_bench_or_voltage_runtime(self):
        for forbidden in ("RUN_CURRENT_BENCH", "RUN_VOLTAGE", "VOLTAGE_TIMED"):
            self.assertNotIn(forbidden, MKS)
            self.assertNotIn(forbidden, UNO)

    def test_init_progress_is_sparse_and_all_stages_are_recorded(self):
        progress = body(MKS, "sendInitProgress")
        self.assertIn("recordDiagnostic(stage, value)", progress)
        self.assertIn("AS5600_STATUS", progress)
        self.assertIn("MOTOR_INIT_FOC", progress)
        self.assertIn("INIT_COMPLETE_MOTOR_DISABLED", progress)

    def test_gateway_status_lines_fit_ascii_transport(self):
        self.assertIn("char line[pc_ascii::kLineCapacity]", UNO)
        self.assertIn("GATEWAY_LINK", UNO)


    def test_status_protocol_removed_and_diagnostics_requested_only_at_test_end(self):
        self.assertNotIn("STATUS_REQ", HEADER)
        self.assertNotIn("MessageType::STATUS", UNO)
        self.assertNotIn("MessageType::STATUS", MKS)
        self.assertIn("LINK_DIAGNOSTICS_REQ", HEADER)
        self.assertIn("requestLinkDiagnosticsAtTestEnd();", body(UNO, "finishTestStream"))
        communication = body(MKS, "communicationTask")
        self.assertNotIn("last_diagnostics_ms", communication)
        self.assertNotIn("sendLinkDiagnostics", communication)
        self.assertIn("case MessageType::LINK_DIAGNOSTICS_REQ", MKS)
        self.assertIn("kProtocolVersion = 2", HEADER)

    def test_usb_transport_is_compact_event_driven_and_command_first(self):
        self.assertIn('#include "PcBinaryProtocol.h"', UNO)
        self.assertIn("encodeTelemetryFrame", UNO)
        self.assertIn("kTelemetryQueueDepth = 8", UNO)
        self.assertIn("encodeLinkDiagnosticsFrame", UNO)
        self.assertNotIn("test_capture_buffer", UNO)
        self.assertNotIn("kTestCaptureMaxSamples", UNO)
        telemetry = body(UNO, "handleTelemetry")
        self.assertIn("latest_mks_telemetry", telemetry)
        self.assertNotIn("enqueueTelemetrySample", telemetry)
        sampler = body(UNO, "serviceCharacterizationTelemetry")
        self.assertIn("enqueueTelemetrySample", sampler)
        self.assertIn("motor_backend.targetMilliamp()", sampler)
        self.assertIn("cable_force_sensor::read()", sampler)
        loop = body(UNO, "loop")
        self.assertLess(loop.index("linkServiceStep();"), loop.index("pollUsb();"))
        self.assertLess(loop.rindex("linkServiceStep();"), loop.index("serviceUsbOutput();"))
        usb = body(UNO, "serviceUsbOutput")
        for forbidden in ("delay(", "flush(", "while ("):
            self.assertNotIn(forbidden, usb)


if __name__ == "__main__":
    unittest.main()

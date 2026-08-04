from __future__ import annotations

import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
UNO = (ROOT / "firmware" / "UNOR4_WIFI_MKS_GATEWAY" / "UNOR4_WIFI_MKS_GATEWAY.ino").read_text(encoding="utf-8")
MKS = (ROOT / "firmware" / "MKS_UART_SLAVE_STEP1" / "MKS_UART_SLAVE_STEP1.ino").read_text(encoding="utf-8")
HEADER = (ROOT / "firmware" / "UNOR4_WIFI_MKS_GATEWAY" / "BinaryLinkProtocol.h").read_text(encoding="utf-8")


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


class UnoR4RxHardeningTests(unittest.TestCase):
    def test_compact_transport_is_bounded(self):
        self.assertIn("kMaxPayloadSize = 40", HEADER)
        self.assertIn("kMaxWireFrameSize <= 64", HEADER)
        self.assertNotIn("key=value", MKS)
        self.assertNotIn("validateLineCrc", MKS)
        self.assertIn("kTelemetryQueueDepth = 8", UNO)
        self.assertNotIn("test_capture_buffer", UNO)
        self.assertNotIn("kTestCaptureMaxSamples", UNO)
        self.assertNotIn("noInterrupts()", UNO)

    def test_cobs_resynchronization_and_crc_exist(self):
        self.assertIn("kDelimiter = 0x00", HEADER)
        self.assertIn("cobsEncode", HEADER)
        self.assertIn("cobsDecode", HEADER)
        self.assertIn("CRC_ERROR", HEADER)
        self.assertIn("resetFrame", HEADER)

    def test_serial_interfaces_have_separate_owners(self):
        link_step = function_body(UNO, "linkServiceStep")
        self.assertTrue(link_step.strip().startswith("pollLink();"))
        self.assertGreaterEqual(link_step.count("pollLink();"), 2)
        self.assertIn("serviceControlStream();", link_step)
        self.assertIn("servicePcCommandQueue();", link_step)
        usb_loop = function_body(UNO, "loop")
        self.assertIn("pollUsb();", usb_loop)
        self.assertIn("serviceUsbOutput();", usb_loop)
        output = function_body(UNO, "serviceUsbOutput")
        self.assertNotIn("GATEWAY_LINK_SERIAL", output)
        self.assertNotIn("linkTask", UNO)
        self.assertLess(usb_loop.index("linkServiceStep();"), usb_loop.index("pollUsb();"))
        self.assertGreaterEqual(usb_loop.count("linkServiceStep();"), 2)
        self.assertLess(usb_loop.rindex("linkServiceStep();"), usb_loop.index("serviceUsbOutput();"))

    def test_one_pending_transaction_and_retries(self):
        self.assertIn("PendingTransaction pending", UNO)
        self.assertIn("GATEWAY_TRANSACTION_BUSY", UNO)
        self.assertIn("kTransactionMaxAttempts", UNO)
        self.assertIn("transaction_retries", UNO)

    def test_responses_use_single_ack_path_without_receipt_ack(self):
        self.assertNotIn("RECEIPT_ACK", UNO)
        self.assertNotIn("RECEIPT_ACK", MKS)
        self.assertNotIn("RELIABLE_RETRY_MS", MKS)
        self.assertNotIn("reliable_queue", MKS)
        self.assertIn("ResponseCache", MKS)
        self.assertIn("sendInitResult", MKS)

    def test_diagnostics_do_not_stream_verbose_uart_text(self):
        self.assertIn("diagnostic_ring", MKS)
        self.assertIn("recordDiagnostic", MKS)
        self.assertNotIn("sendDiag", MKS)
        self.assertNotIn("prefix_hex", UNO)

    def test_gateway_is_unor4_wifi_only_and_uses_d0_d1_uart(self):
        self.assertIn("ARDUINO_UNOR4_WIFI", UNO)
        self.assertIn("#define GATEWAY_LINK_SERIAL Serial1", UNO)
        self.assertIn("SERIAL1_D1_TX_D0_RX", UNO)
        self.assertNotIn("ARDUINO_UNO_Q", UNO)
        self.assertNotIn("ARDUINO_UNOR4_MINIMA", UNO)
        self.assertNotIn("Serial2", UNO)
        self.assertNotIn("Serial3", UNO)

    def test_control_active_flag_is_in_binary_header(self):
        control_section = UNO[UNO.index("void serviceControlStream()"):]
        self.assertIn("binary_link::kControlFlagActive", control_section)
        self.assertIn("encoder.putU16(0)", control_section)

    def test_init_retry_cannot_fail_before_long_confirmation_window(self):
        service = function_body(UNO, "servicePendingTransaction")
        self.assertIn("kInitConfirmationTimeoutMs", service)
        self.assertIn("kInitRequestRetryMs", service)
        init_branch = service[service.index("MessageType::INIT_FOC_REQ"):]
        self.assertNotIn('failPending("LINK_TRANSACTION_TIMEOUT")', init_branch.split("if (static_cast", 1)[0])


if __name__ == "__main__":
    unittest.main()

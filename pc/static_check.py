from __future__ import annotations

import ast
import hashlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
UNO_PATH = ROOT / "firmware" / "UNOR4_WIFI_MKS_GATEWAY" / "UNOR4_WIFI_MKS_GATEWAY.ino"
MKS_PATH = ROOT / "firmware" / "MKS_UART_SLAVE_STEP1" / "MKS_UART_SLAVE_STEP1.ino"
UNO_HEADER = ROOT / "firmware" / "UNOR4_WIFI_MKS_GATEWAY" / "BinaryLinkProtocol.h"
MKS_HEADER = ROOT / "firmware" / "MKS_UART_SLAVE_STEP1" / "BinaryLinkProtocol.h"
APP = ROOT / "pc" / "app.py"
CONFIG_MODEL = ROOT / "pc" / "config_model.py"
SERIAL_CLIENT = ROOT / "pc" / "serial_client.py"
STANDALONE_TEST = ROOT / "firmware" / "UNOR4_WIFI_MKS_GATEWAY" / "StandaloneTestController.h"
MOTOR_BACKEND = ROOT / "firmware" / "UNOR4_WIFI_MKS_GATEWAY" / "MksMotorBackend.h"

uno = UNO_PATH.read_text(encoding="utf-8")
mks = MKS_PATH.read_text(encoding="utf-8")
header = UNO_HEADER.read_text(encoding="utf-8")
app = APP.read_text(encoding="utf-8")
serial_client = SERIAL_CLIENT.read_text(encoding="utf-8")
standalone_test = STANDALONE_TEST.read_text(encoding="utf-8")
motor_backend = MOTOR_BACKEND.read_text(encoding="utf-8")

checks: list[tuple[bool, str]] = [
    ("strtok_r" not in uno and "strtof" not in uno,
     "Gateway avoids unavailable Zephyr parsers"),
    (hashlib.sha256(UNO_HEADER.read_bytes()).digest() ==
     hashlib.sha256(MKS_HEADER.read_bytes()).digest(),
     "UNO/MKS binary protocol headers are identical"),
    ("kMaxWireFrameSize <= 64" in header and "COBS" in header,
     "Every internal frame fits the bounded UART frame size"),
    ("kPcTimeoutMs" in uno and "COMMAND_TIMEOUT_MS" in mks,
     "Two-layer timeout safety"),
    ('#include "StandaloneTestController.h"' in uno and
     '#include "MksMotorBackend.h"' in uno and
     "StandaloneTestController" in standalone_test and
     "class MksMotorBackend" in motor_backend and
     "setEffort(float effort)" in motor_backend and
     "float effort_cmd_" in motor_backend and
     "requested_effort_milli_" not in motor_backend and
     "MessageType::CONTROL_CMD" in uno,
     "Standalone test profile is separated from the MKS motor backend boundary"),
    ("SET_EFFORT" not in mks and "validateLineCrc" not in mks,
     "MKS receives compact current commands, not GUI effort/ASCII frames"),
    ("hardOutputsOff();" in mks and "MOTOR_ENABLED_AT_ZERO" in mks,
     "MKS boots off and enables at zero"),
    ("RUN_CURRENT_BENCH" not in app + uno + mks,
     "Bench sequence removed"),
    ("RUN_VOLTAGE" not in app + uno + mks,
     "Voltage test modes removed"),
    ("effort: float = 0.0" in CONFIG_MODEL.read_text(encoding="utf-8"),
     "Default effort is zero"),
    (('py -3.12 pc\\app.py' in (ROOT / "01_RUN_GUI.bat").read_text(encoding="utf-8") or
      'pyw -3.12 pc\\app.py' in (ROOT / "01_RUN_GUI.bat").read_text(encoding="utf-8")),
     "Windows launcher pins Python 3.12"),
    ("TorqueControlType::voltage" in mks and
     "TorqueControlType::foc_current" in mks,
     "Proven voltage init and explicit current-mode enable"),
    ("INIT_STARTED" in uno and "INIT_PROGRESS" in uno and
     "INIT_RESULT" in uno,
     "FOC initialization is event based"),
    ("RECEIPT_ACK" not in uno + mks and
     "resendCachedResponse" in mks and "last_response" in mks,
     "Request retries use cached single responses without receipt ACK"),
    ("ARDUINO_UNOR4_WIFI" in uno and
     "#define GATEWAY_LINK_SERIAL Serial1" in uno and
     "ARDUINO_UNO_Q" not in uno and "ARDUINO_UNOR4_MINIMA" not in uno and
     "Serial2" not in uno and "Serial3" not in uno,
     "Gateway is UNO R4 WiFi-only and uses Serial1 on D1/D0"),
    ("FOC RESULT NOT CONFIRMED — COMMUNICATION FAILURE" in app,
     "GUI distinguishes communication failure from FOC hardware failure"),
    ("void linkTask(void*, void*, void*)" not in uno and
     "K_MUTEX_DEFINE(shared_mutex)" not in uno and
     "noInterrupts()" not in uno and
     "void serviceUsbOutput()" in uno,
     "UNO R4 uses one cooperative runtime without Zephyr locks"),
    ("PcBinaryProtocol.h" in uno and
     "encodeTelemetryFrame" in uno and "kTelemetryQueueDepth = 8" in uno and
     "test_capture_buffer" not in uno and "kTestCaptureMaxSamples" not in uno and
     "usb_critical_queue" in uno,
     "PC transport uses live compact telemetry with bounded R4 memory"),
    ("standalone_test_controller" in uno and "START_TEST" in uno and
     "TEST_COMPLETE" in uno and "CONTROL_CMD" not in standalone_test and
     "Serial" not in motor_backend,
     "UNO R4 keeps behavior while profile and backend responsibilities are isolated"),
    ("FIRST_COMMAND_TIMEOUT_MS" in mks and
     "command_watchdog_armed" in mks and
     "latched_fault_command_age_ms" in mks,
     "MKS watchdog has safe enable handoff and fault snapshot"),
    ("kFixedFocPeriodUs = 250" in uno and
     "FIXED_FOC_PERIOD_US = 250" in mks and
     "e.putU32(kFixedFocPeriodUs)" in uno and
     "candidate.foc_period_us = limits::FIXED_FOC_PERIOD_US" in mks,
     "FOC period is hardcoded consistently to 250 us on R4 and MKS"),
    ('parsed.tag not in {"SAMPLE", "T", "L"}' in app and
     "effort_requested" not in (ROOT / "pc" / "session_logger.py").read_text(encoding="utf-8"),
     "Events are not spammed by telemetry and requested effort is not repeated"),
    ("_keepalive_worker" in serial_client and
     'KEEPALIVE_LINE = "CMD,id=0,name=KEEPALIVE"' in serial_client and
     "KEEPALIVE_PERIOD_S = 1.0" in serial_client and
     "kPcTimeoutMs = 3500" in uno,
     "PC keepalive is a quiet 1 Hz heartbeat with a 3.5 s supervisor"),
    ("currentMksLinkTimeoutMs" in uno and
     "configured_telemetry_ms * 3u + 100u" in uno,
     "MKS liveness timeout scales with configured telemetry period"),
]

ast.parse(app)
failed = [description for passed, description in checks if not passed]
for passed, description in checks:
    print(f"{'PASS' if passed else 'FAIL'}  {description}")
if failed:
    raise SystemExit("Static checks failed: " + "; ".join(failed))
print(f"PASS  Python AST: {APP.name}")
print("STATIC CHECKS PASSED")

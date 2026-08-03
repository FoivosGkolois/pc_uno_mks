#include <Arduino.h>
#include "BinaryLinkProtocol.h"
#include "PcAsciiProtocol.h"
#include "PcBinaryProtocol.h"
#include "GatewayRuntimeLogic.h"

#if defined(ARDUINO_UNO_Q) && !defined(GATEWAY_HOST_TEST)
#include <zephyr/kernel.h>
#endif

/*
  UNO Q / UNO R4 gateway for the V10-style PC GUI.

  PC <-> gateway:
    Newline-delimited ASCII. Commands/events remain readable; 100 Hz
    telemetry uses compact positional T/L records with fixed field order.

  Gateway <-> MKS:
    Compact binary COBS frames with CRC16 and explicit serialization.
    Every complete internal wire frame is <= 50 bytes and therefore fits the
    64-byte default UNO Q Zephyr serial ring buffer.

  Ownership:
    - Gateway owns effort -> Iq mapping, slew, PC session and safety timeout.
    - MKS owns SimpleFOC, current control, encoder and hardware output.
    - Initialization is event based. No STATUS polling occurs during alignment.
    - Runtime CONTROL_CMD is sent at 100 Hz and doubles as the MKS heartbeat.
*/

#if defined(ARDUINO_UNO_Q)
  #define GATEWAY_LINK_SERIAL Serial3
  constexpr const char* kGatewayBoardName = "UNO_Q";
  constexpr const char* kGatewayLinkName = "SERIAL3_SCL_D21_TX_SDA_D20_RX";
  #ifdef CONFIG_ARDUINO_API_SERIAL_BUFFER_SIZE
    constexpr int32_t kGatewayCoreRxBuffer = CONFIG_ARDUINO_API_SERIAL_BUFFER_SIZE;
  #else
    constexpr int32_t kGatewayCoreRxBuffer = 64;
  #endif
#elif defined(ARDUINO_UNOR4_WIFI)
  // UNO R4 WiFi maps the exposed D1/TX + D0/RX header UART to Serial2.
  #define GATEWAY_LINK_SERIAL Serial2
  constexpr const char* kGatewayBoardName = "UNO_R4_WIFI";
  constexpr const char* kGatewayLinkName = "SERIAL2_D1_TX_D0_RX";
  constexpr int32_t kGatewayCoreRxBuffer = 512;
#elif defined(ARDUINO_UNOR4_MINIMA)
  // UNO R4 Minima maps the exposed D1/TX + D0/RX header UART to Serial1.
  #define GATEWAY_LINK_SERIAL Serial1
  constexpr const char* kGatewayBoardName = "UNO_R4_MINIMA";
  constexpr const char* kGatewayLinkName = "SERIAL1_D1_TX_D0_RX";
  constexpr int32_t kGatewayCoreRxBuffer = 512;
#else
  #error "Supported gateway boards: Arduino UNO Q, UNO R4 WiFi, UNO R4 Minima"
#endif

namespace {
using binary_link::AckDetail;
using binary_link::Decoder;
using binary_link::Encoder;
using binary_link::EventCode;
using binary_link::FaultCode;
using binary_link::InitStage;
using binary_link::MessageType;
using binary_link::Packet;
using binary_link::ReasonCode;
using binary_link::RuntimeState;

constexpr uint32_t kUsbBaud = 115200;
constexpr uint32_t kLinkBaud = 230400;
constexpr uint32_t kControlPeriodUs = 10000;  // 100 Hz
constexpr uint32_t kPcTimeoutMs = 3500;
constexpr uint32_t kMksLinkTimeoutMs = 500;
constexpr uint32_t kTransactionRetryMs = 350;
constexpr uint32_t kEnableRetryMs = 1000;
constexpr uint8_t kTransactionMaxAttempts = 3;
constexpr uint32_t kInitRequestRetryMs = 1000;
constexpr uint32_t kInitConfirmationTimeoutMs = 60000;
constexpr uint32_t kPriorityStopRetryMs = 100;
constexpr uint8_t kPriorityStopMaxAttempts = 5;
constexpr int32_t kMaxIqMa = 4000;
constexpr uint32_t kMinTestDurationMs = 200;
constexpr uint32_t kMaxTestDurationMs = 60000;
constexpr size_t kUsbCriticalQueueDepth = 32;
// PC transport writes are intentionally aggregated. 1024 bytes is the
// application-side ceiling; normal telemetry bursts target 3/4 of it so the
// routed Serial path receives substantial writes without using the full buffer.
constexpr size_t kUsbTxBatchCapacity = 1024u;
constexpr size_t kUsbTelemetryBurstTargetBytes = 768u;
constexpr size_t kUsbTelemetryBurstMinSamples = 40u;
constexpr size_t kTestCaptureMaxSamples = 6000;  // 60 s at 100 Hz
constexpr uint32_t kTestCaptureZeroWaitMs = 250;
constexpr size_t kPcCommandQueueDepth = 8;
constexpr size_t kLinkRxByteBudget = 256;
constexpr size_t kUsbRxByteBudget = 128;

struct UsbCommand {
  uint32_t id = 0;
  char name[32] = "";
  uint32_t voltage_limit_mv = 0;
  uint32_t alignment_voltage_mv = 0;
  uint32_t foc_period_us = 0;
  uint32_t telemetry_ms = 0;
  int32_t modulation = 0;
  int32_t display_angle_sign = 0;
  int32_t p_q_milli = 0;
  int32_t i_q_milli = 0;
  uint32_t tf_q_us = 0;
  int32_t p_d_milli = 0;
  int32_t i_d_milli = 0;
  uint32_t tf_d_us = 0;
  int32_t effort_milli = 0;
  uint32_t duration_ms = 0;
  int32_t iq_limit_ma = 0;
  int32_t slew_ma_s = 0;
  int32_t command_sign = 0;
  bool has_id = false;
  bool has_name = false;
};

struct PendingTransaction {
  bool active = false;
  uint16_t sequence = 0;
  uint32_t pc_id = 0;
  MessageType request_type = MessageType::HELLO_REQ;
  uint8_t payload[binary_link::kMaxPayloadSize]{};
  uint8_t payload_length = 0;
  uint8_t attempts = 0;
  bool init_started = false;
  uint32_t last_send_ms = 0;
  uint32_t last_activity_ms = 0;
};

struct PriorityStop {
  bool active = false;
  uint16_t sequence = 0;
  uint32_t pc_id = 0;
  char pc_name[12] = "STOP";
  uint8_t attempts = 0;
  uint32_t last_send_ms = 0;
};

struct UsbLine {
  char text[pc_ascii::kLineCapacity] = "";
};

struct UsbTxState {
  uint8_t bytes[kUsbTxBatchCapacity]{};
  uint16_t length = 0;
  uint16_t offset = 0;
  bool protocol_frame = false;
};

struct __attribute__((packed)) TestCaptureSample {
  uint16_t mks_sequence = 0;
  uint32_t timestamp_ms = 0;
  int16_t target_ma = 0;
  int16_t iq_ma = 0;
  int16_t id_ma = 0;
  uint8_t fault = 0;
  uint16_t last_control_sequence = 0;
};

static_assert(sizeof(TestCaptureSample) == 15, "Unexpected test capture sample size");
static_assert(kTestCaptureMaxSamples * sizeof(TestCaptureSample) <= 90000,
              "Test capture buffer exceeds the intended 90 kB RAM budget");

struct MksLinkDiagnostics {
  bool valid = false;
  uint32_t timestamp_ms = 0;
  uint16_t last_control_sequence_received = 0;
  uint32_t control_frames_received = 0;
  uint16_t rx_error_total = 0;
  uint16_t tx_errors = 0;
  uint16_t command_age_ms = 0;
};

struct StopMailbox {
  bool pending = false;
  uint32_t pc_id = 0;
  char pc_name[12] = "STOP";
};

enum class GatewayMode : uint8_t {
  SAFE_IDLE = 0,
  ENABLE_PENDING = 1,
  ENABLED = 2,
  STOPPING = 3,
  FAULT = 4,
};

pc_ascii::LineReceiver usb_receiver;
binary_link::Receiver link_receiver;
PendingTransaction pending;
PriorityStop priority_stop;

UsbLine usb_critical_queue[kUsbCriticalQueueDepth];
size_t usb_critical_head = 0;
size_t usb_critical_tail = 0;
size_t usb_critical_count = 0;

TestCaptureSample test_capture_buffer[kTestCaptureMaxSamples];
size_t test_capture_count = 0;
size_t test_dump_index = 0;
bool test_capture_active = false;
bool test_dump_active = false;
bool test_capture_overflow = false;
bool test_capture_finish_pending = false;
bool test_data_begin_sent = false;
bool test_data_end_pending = false;
bool pc_link_diagnostics_pending = false;
uint32_t test_capture_finish_deadline_ms = 0;

UsbCommand pc_command_queue[kPcCommandQueueDepth];
size_t pc_command_head = 0;
size_t pc_command_tail = 0;
size_t pc_command_count = 0;
StopMailbox stop_mailbox;
volatile uint32_t shared_pc_keepalive_ms = 0;

uint16_t next_sequence = 1;
uint16_t control_sequence = 1;
uint16_t last_receipt_sequence = 0;
MessageType last_receipt_type = MessageType::NACK;

bool mks_initialized = false;
bool mks_enabled = false;
GatewayMode gateway_mode = GatewayMode::SAFE_IDLE;
RuntimeState mks_state = RuntimeState::PREINIT;
FaultCode mks_fault = FaultCode::NONE;

gateway_runtime::TimedTestController timed_test;
int64_t applied_iq_internal_ua = 0;
int32_t iq_limit_ma = 1000;
int32_t enabled_iq_ceiling_ma = 1000;
int32_t slew_ma_s = 300;
int32_t command_sign = 1;
uint32_t configured_telemetry_ms = 50;
uint32_t last_control_us = 0;
uint32_t next_control_us = 0;
uint32_t last_control_frame_us = 0;
uint32_t last_mks_packet_ms = 0;
bool mks_packet_seen = false;
bool test_start_event_pending = false;

uint32_t link_tx_errors = 0;
uint32_t transaction_timeouts = 0;
uint32_t transaction_retries = 0;
uint32_t control_frames_sent = 0;
uint32_t control_frames_late = 0;
uint32_t max_control_gap_us = 0;
uint32_t usb_ascii_frames_produced = 0;
uint32_t usb_ascii_frames_sent = 0;
uint32_t usb_ascii_frames_dropped = 0;
uint32_t usb_critical_drops = 0;
uint32_t usb_queue_peak = 0;
uint32_t pc_command_drops = 0;
uint16_t pc_ascii_sequence = 0;
uint16_t last_mks_telemetry_sequence = 0;
bool mks_telemetry_sequence_seen = false;
uint32_t mks_telemetry_sequence_gaps = 0;
MksLinkDiagnostics latest_mks_link_diagnostics;
UsbTxState usb_tx_state;

#if defined(ARDUINO_UNO_Q) && !defined(GATEWAY_HOST_TEST)
constexpr size_t kLinkTaskStackBytes = 6144;
constexpr int kLinkTaskPriority = 2;
K_THREAD_STACK_DEFINE(link_task_stack, kLinkTaskStackBytes);
K_MUTEX_DEFINE(shared_mutex);
struct k_thread link_task_data;
k_tid_t link_task_id = nullptr;
#endif

void copySafe(char* destination, size_t capacity, const char* source) {
  if (!pc_ascii::copyText(destination, capacity, source) && capacity > 0) {
    destination[0] = '\0';
  }
}

const char* stateName(RuntimeState state) {
  switch (state) {
    case RuntimeState::PREINIT: return "PREINIT";
    case RuntimeState::READY: return "READY";
    case RuntimeState::ENABLED: return "ENABLED";
    case RuntimeState::FAULT: return "FAULT";
  }
  return "UNKNOWN";
}

const char* faultName(FaultCode fault) {
  switch (fault) {
    case FaultCode::NONE: return "NONE";
    case FaultCode::COMMAND_TIMEOUT: return "COMMAND_TIMEOUT";
    case FaultCode::INIT_FAILED: return "INIT_FAILED";
    case FaultCode::INTERNAL_ERROR: return "INTERNAL_ERROR";
  }
  return "UNKNOWN_FAULT";
}


const char* gatewayModeName(GatewayMode mode) {
  switch (mode) {
    case GatewayMode::SAFE_IDLE: return "SAFE_IDLE";
    case GatewayMode::ENABLE_PENDING: return "ENABLE_PENDING";
    case GatewayMode::ENABLED: return "ENABLED";
    case GatewayMode::STOPPING: return "STOPPING";
    case GatewayMode::FAULT: return "FAULT";
  }
  return "UNKNOWN";
}

bool modeSendsControl(GatewayMode mode) {
  return mode == GatewayMode::ENABLE_PENDING ||
         mode == GatewayMode::ENABLED ||
         mode == GatewayMode::STOPPING;
}

void lockShared() {
#if defined(ARDUINO_UNO_Q) && !defined(GATEWAY_HOST_TEST)
  k_mutex_lock(&shared_mutex, K_FOREVER);
#else
  noInterrupts();
#endif
}

void unlockShared() {
#if defined(ARDUINO_UNO_Q) && !defined(GATEWAY_HOST_TEST)
  k_mutex_unlock(&shared_mutex);
#else
  interrupts();
#endif
}

void updateSharedPcKeepalive() {
  lockShared();
  shared_pc_keepalive_ms = millis();
  unlockShared();
}

uint32_t readSharedPcKeepalive() {
  lockShared();
  const uint32_t value = shared_pc_keepalive_ms;
  unlockShared();
  return value;
}

const char* reasonName(ReasonCode reason) {
  switch (reason) {
    case ReasonCode::NONE: return "NONE";
    case ReasonCode::BUSY: return "BUSY";
    case ReasonCode::INVALID_PAYLOAD: return "INVALID_PAYLOAD";
    case ReasonCode::UNKNOWN_COMMAND: return "UNKNOWN_COMMAND";
    case ReasonCode::CONFIG_INIT_FIRST: return "CONFIG_INIT_FIRST";
    case ReasonCode::INIT_FOC_FIRST: return "INIT_FOC_FIRST";
    case ReasonCode::ALREADY_INITIALIZED: return "ALREADY_INITIALIZED";
    case ReasonCode::INVALID_CONFIG: return "INVALID_CONFIG";
    case ReasonCode::INVALID_PI: return "INVALID_PI";
    case ReasonCode::INVALID_ENABLE_CONFIG: return "INVALID_ENABLE_CONFIG";
    case ReasonCode::MOTOR_NOT_DISABLED: return "MOTOR_NOT_DISABLED";
    case ReasonCode::CLEAR_FAULT_FIRST: return "CLEAR_FAULT_FIRST";
    case ReasonCode::CONTROL_QUEUE_FULL: return "CONTROL_QUEUE_FULL";
    case ReasonCode::DRIVER_INIT_FAILED: return "DRIVER_INIT_FAILED";
    case ReasonCode::CURRENT_SENSE_INIT_FAILED: return "CURRENT_SENSE_INIT_FAILED";
    case ReasonCode::MOTOR_INIT_FAILED: return "MOTOR_INIT_FAILED";
    case ReasonCode::MOTOR_INIT_FOC_FAILED: return "MOTOR_INIT_FOC_FAILED";
    case ReasonCode::QUEUE_CREATE_FAILED: return "QUEUE_CREATE_FAILED";
    case ReasonCode::TASK_CREATE_FAILED: return "TASK_CREATE_FAILED";
    case ReasonCode::FOC_TIMER_FAILED: return "FOC_TIMER_FAILED";
    case ReasonCode::COMMAND_TIMEOUT: return "COMMAND_TIMEOUT";
    case ReasonCode::PROTOCOL_MISMATCH: return "PROTOCOL_MISMATCH";
    case ReasonCode::INTERNAL_ERROR: return "INTERNAL_ERROR";
    case ReasonCode::ALREADY_ENABLED: return "ALREADY_ENABLED";
    case ReasonCode::TRANSACTION_TIMEOUT: return "TRANSACTION_TIMEOUT";
  }
  return "UNKNOWN_REASON";
}

const char* stageName(InitStage stage) {
  switch (stage) {
    case InitStage::INIT_ENTER: return "INIT_ENTER";
    case InitStage::AS5600_STATUS: return "AS5600_STATUS";
    case InitStage::SENSOR_INIT_DONE: return "SENSOR_INIT_DONE";
    case InitStage::MOTOR_CONFIG_DONE: return "MOTOR_CONFIG_DONE";
    case InitStage::DRIVER_INIT: return "DRIVER_INIT";
    case InitStage::CURRENT_SENSE_INIT: return "CURRENT_SENSE_INIT";
    case InitStage::MOTOR_INIT: return "MOTOR_INIT";
    case InitStage::MOTOR_INIT_FOC: return "MOTOR_INIT_FOC";
    case InitStage::INIT_COMPLETE_MOTOR_DISABLED: return "INIT_COMPLETE_MOTOR_DISABLED";
  }
  return "UNKNOWN_STAGE";
}

const char* requestName(MessageType type) {
  switch (type) {
    case MessageType::HELLO_REQ: return "HELLO";
    case MessageType::SAFE_SYNC_REQ: return "RESET_SESSION";
    case MessageType::CONFIG_INIT_REQ: return "CONFIG_INIT";
    case MessageType::INIT_FOC_REQ: return "INIT_FOC";
    case MessageType::APPLY_PI_REQ: return "APPLY_PI";
    case MessageType::ENABLE_REQ: return "ENABLE";
    case MessageType::STOP_REQ: return "STOP";
    case MessageType::RESET_FAULT_REQ: return "RESET_FAULT";
    case MessageType::STATUS_REQ: return "STATUS";
    default: return "INTERNAL";
  }
}

bool enqueueUsb(const char* line, bool critical = true) {
  if (line == nullptr || !critical) return false;
  lockShared();
  if (usb_critical_count >= kUsbCriticalQueueDepth) {
    ++usb_critical_drops;
    unlockShared();
    return false;
  }
  UsbLine& slot = usb_critical_queue[usb_critical_tail];
  if (!pc_ascii::copyText(slot.text, sizeof(slot.text), line)) {
    ++usb_critical_drops;
    unlockShared();
    return false;
  }
  usb_critical_tail = (usb_critical_tail + 1u) % kUsbCriticalQueueDepth;
  ++usb_critical_count;
  if (usb_critical_count > usb_queue_peak) usb_queue_peak = usb_critical_count;
  unlockShared();
  return true;
}

bool takeUsbCritical(UsbLine& output) {
  lockShared();
  if (usb_critical_count == 0) {
    unlockShared();
    return false;
  }
  output = usb_critical_queue[usb_critical_head];
  usb_critical_head = (usb_critical_head + 1u) % kUsbCriticalQueueDepth;
  --usb_critical_count;
  unlockShared();
  return true;
}

void clearUsbTelemetryQueue() {
  // Protocol V2 has no bulk live-telemetry queue. Test samples stay in RAM
  // until the bounded binary trace transfer begins.
}

uint16_t nextPcAsciiSequence() {
  ++pc_ascii_sequence;
  if (pc_ascii_sequence == 0) ++pc_ascii_sequence;
  return pc_ascii_sequence;
}

void sendUsbEvent(const char* level, const char* name, const char* detail);

void resetTestCapture() {
  lockShared();
  test_capture_count = 0;
  test_dump_index = 0;
  test_capture_active = true;
  test_dump_active = true;
  test_capture_overflow = false;
  test_capture_finish_pending = false;
  test_data_begin_sent = false;
  test_data_end_pending = false;
  test_capture_finish_deadline_ms = 0;
  unlockShared();
}

void queueTestDataEndEvent() {
  size_t count = 0;
  bool overflow = false;
  lockShared();
  if (!test_data_end_pending) {
    unlockShared();
    return;
  }
  test_data_end_pending = false;
  test_dump_active = false;
  count = test_capture_count;
  overflow = test_capture_overflow;
  unlockShared();

  char detail[96]{};
  snprintf(detail, sizeof(detail), "COUNT_%lu_OVERFLOW_%d",
           static_cast<unsigned long>(count), overflow ? 1 : 0);
  sendUsbEvent(overflow ? "WARN" : "INFO", "TEST_DATA_END", detail);
}

void finishTestCapture() {
  bool no_unsent_samples = false;
  lockShared();
  test_capture_active = false;
  test_capture_finish_pending = false;
  test_capture_finish_deadline_ms = 0;
  test_data_end_pending = true;
  no_unsent_samples = test_dump_index >= test_capture_count;
  test_dump_active = !no_unsent_samples;
  unlockShared();

  // Most of the trace has already streamed during the test. If no tail remains,
  // close the transfer immediately; otherwise the USB service sends the final
  // partial burst and then emits TEST_DATA_END.
  if (no_unsent_samples) queueTestDataEndEvent();
}


void requestTestCaptureFinish() {
  lockShared();
  if (test_capture_active) {
    test_capture_finish_pending = true;
    test_capture_finish_deadline_ms = millis() + kTestCaptureZeroWaitMs;
  }
  unlockShared();
}

void serviceTestCaptureFinishTimeout() {
  bool timed_out = false;
  lockShared();
  if (test_capture_active && test_capture_finish_pending &&
      static_cast<int32_t>(millis() - test_capture_finish_deadline_ms) >= 0) {
    timed_out = true;
  }
  unlockShared();
  if (timed_out) {
    sendUsbEvent("WARN", "TEST_CAPTURE_ZERO_TIMEOUT",
                 "TRACE_ENDED_WITHOUT_CONFIRMED_ZERO_SAMPLE");
    finishTestCapture();
  }
}

bool appendTestCapture(const TestCaptureSample& sample) {
  lockShared();
  if (!test_capture_active) {
    unlockShared();
    return false;
  }
  if (test_capture_count >= kTestCaptureMaxSamples) {
    test_capture_overflow = true;
    unlockShared();
    return true;
  }
  test_capture_buffer[test_capture_count++] = sample;
  unlockShared();
  return true;
}

bool encodeTelemetryBurst() {
  size_t capture_count = 0;
  size_t dump_index = 0;
  bool capture_active = false;
  bool begin_sent = false;
  bool end_pending = false;

  lockShared();
  capture_count = test_capture_count;
  dump_index = test_dump_index;
  capture_active = test_capture_active;
  begin_sent = test_data_begin_sent;
  end_pending = test_data_end_pending;
  unlockShared();

  const size_t available_samples = capture_count - dump_index;
  if (available_samples == 0) {
    if (end_pending) queueTestDataEndEvent();
    return false;
  }

  // While the test is running, wait for a meaningful block. At test end, send
  // the final partial block immediately. This keeps USB writes large without
  // delaying the control/UART task or the final plot.
  if (capture_active && available_samples < kUsbTelemetryBurstMinSamples) {
    return false;
  }

  if (!begin_sent) {
    char detail[96]{};
    snprintf(detail, sizeof(detail), "STREAMING_BLOCKS_TARGET_%lu_BYTES",
             static_cast<unsigned long>(kUsbTelemetryBurstTargetBytes));
    sendUsbEvent("INFO", "TEST_DATA_BEGIN", detail);
    lockShared();
    test_data_begin_sent = true;
    unlockShared();
    return false;
  }

  size_t write_length = 0;
  size_t samples_encoded = 0;
  uint8_t frame_bytes[pc_binary::kMaxWireFrameSize]{};

  while (samples_encoded < available_samples) {
    const size_t remaining_samples = available_samples - samples_encoded;
    const uint8_t batch_count = static_cast<uint8_t>(
        remaining_samples < pc_binary::kTelemetryBatchMaxSamples
            ? remaining_samples
            : pc_binary::kTelemetryBatchMaxSamples);

    uint8_t payload[pc_binary::kTelemetryBatchPayloadSize]{};
    Encoder encoder(payload, sizeof(payload));
    encoder.putU8(batch_count);
    for (uint8_t index = 0; index < batch_count; ++index) {
      const TestCaptureSample& sample =
          test_capture_buffer[dump_index + samples_encoded + index];
      encoder.putU16(sample.mks_sequence);
      encoder.putU32(sample.timestamp_ms);
      encoder.putI16(sample.target_ma);
      encoder.putI16(sample.iq_ma);
      encoder.putI16(sample.id_ma);
      encoder.putU8(sample.fault);
      encoder.putU16(sample.last_control_sequence);
    }
    if (!encoder.ok()) return false;

    const uint16_t frame_sequence = nextPcAsciiSequence();
    const size_t frame_length = pc_binary::encodeFrame(
        pc_binary::FrameType::TELEMETRY_BATCH, frame_sequence, payload,
        static_cast<uint8_t>(encoder.size()), frame_bytes, sizeof(frame_bytes));
    if (frame_length == 0) return false;

    if (write_length > 0 &&
        write_length + frame_length > kUsbTelemetryBurstTargetBytes) {
      break;
    }
    if (write_length + frame_length > sizeof(usb_tx_state.bytes)) break;

    memcpy(usb_tx_state.bytes + write_length, frame_bytes, frame_length);
    write_length += frame_length;
    samples_encoded += batch_count;
    ++usb_ascii_frames_produced;
  }

  if (write_length == 0 || samples_encoded == 0) return false;

  usb_tx_state.length = static_cast<uint16_t>(write_length);
  usb_tx_state.offset = 0;
  usb_tx_state.protocol_frame = true;

  bool finished_all = false;
  lockShared();
  test_dump_index += samples_encoded;
  finished_all = !test_capture_active && test_dump_index >= test_capture_count;
  if (finished_all) test_dump_active = false;
  unlockShared();

  // TEST_DATA_END must be queued only after the final binary burst has been
  // accepted by Serial.write(). serviceUsbOutput() handles that transition.
  return true;
}

bool encodeLinkDiagnosticsFrame() {
  if (!pc_link_diagnostics_pending || !latest_mks_link_diagnostics.valid) return false;
  const binary_link::ReceiverStats& uno_rx = link_receiver.stats();
  const uint32_t uno_rx_error_total = uno_rx.cobs_errors + uno_rx.crc_errors +
      uno_rx.format_errors + uno_rx.overflow_errors;
  uint8_t payload[pc_binary::kLinkDiagnosticsPayloadSize]{};
  Encoder encoder(payload, sizeof(payload));
  encoder.putU32(millis());
  encoder.putU16(control_sequence);
  encoder.putU32(control_frames_sent);
  encoder.putU16(pc_binary::clampU16(control_frames_late));
  encoder.putU16(pc_binary::clampU16(max_control_gap_us));
  encoder.putU16(pc_binary::clampU16(link_tx_errors));
  encoder.putU16(pc_binary::clampU16(uno_rx_error_total));
  encoder.putU16(latest_mks_link_diagnostics.last_control_sequence_received);
  encoder.putU32(latest_mks_link_diagnostics.control_frames_received);
  encoder.putU16(latest_mks_link_diagnostics.rx_error_total);
  encoder.putU16(latest_mks_link_diagnostics.tx_errors);
  encoder.putU16(latest_mks_link_diagnostics.command_age_ms);
  encoder.putU16(last_mks_telemetry_sequence);
  encoder.putU32(mks_telemetry_sequence_gaps);
  encoder.putU32(usb_ascii_frames_produced);
  encoder.putU32(usb_ascii_frames_sent);
  encoder.putU32(usb_ascii_frames_dropped);
  encoder.putU16(pc_binary::clampU16(usb_critical_drops));
  const uint16_t frame_sequence = nextPcAsciiSequence();
  const size_t length = pc_binary::encodeFrame(
      pc_binary::FrameType::LINK_DIAGNOSTICS, frame_sequence, payload,
      static_cast<uint8_t>(encoder.size()), usb_tx_state.bytes,
      sizeof(usb_tx_state.bytes));
  if (length == 0) return false;
  pc_link_diagnostics_pending = false;
  usb_tx_state.length = static_cast<uint16_t>(length);
  usb_tx_state.offset = 0;
  usb_tx_state.protocol_frame = true;
  ++usb_ascii_frames_produced;
  return true;
}

bool loadNextUsbRecord() {
  if (usb_tx_state.length != 0) return true;

  // ACK/NACK, STOP confirmations, faults and state events always go first.
  UsbLine line;
  if (takeUsbCritical(line)) {
    const size_t text_length = strnlen(line.text, pc_ascii::kLineCapacity - 1);
    if (text_length + 1u > sizeof(usb_tx_state.bytes)) {
      ++usb_critical_drops;
      return false;
    }
    memcpy(usb_tx_state.bytes, line.text, text_length);
    usb_tx_state.bytes[text_length] = '\n';
    usb_tx_state.length = static_cast<uint16_t>(text_length + 1u);
    usb_tx_state.offset = 0;
    usb_tx_state.protocol_frame = false;
    return true;
  }

  // Full-resolution data is streamed during the test. Existing four-sample CRC
  // frames are aggregated into one ~768-byte Serial.write() burst, preserving
  // protocol compatibility while removing the small-write bottleneck.
  if (encodeTelemetryBurst()) return true;

  // Diagnostics are latest-value/event based, never an accumulating queue.
  return encodeLinkDiagnosticsFrame();
}

void serviceUsbOutput() {
  // One bounded record/batch per pass. A rare partial driver write resumes on
  // the next pass; there is no busy-wait, flush, delay or queue-draining loop.
  if (!loadNextUsbRecord()) return;
  const size_t remaining = usb_tx_state.length - usb_tx_state.offset;
  const size_t written = Serial.write(usb_tx_state.bytes + usb_tx_state.offset,
                                      remaining);
  if (written == 0) return;
  usb_tx_state.offset = static_cast<uint16_t>(usb_tx_state.offset + written);
  if (usb_tx_state.offset < usb_tx_state.length) return;
  if (usb_tx_state.protocol_frame) ++usb_ascii_frames_sent;
  const bool completed_protocol_burst = usb_tx_state.protocol_frame;
  usb_tx_state = UsbTxState{};

  if (completed_protocol_burst) {
    bool close_trace = false;
    lockShared();
    close_trace = test_data_end_pending && !test_capture_active &&
                  test_dump_index >= test_capture_count;
    unlockShared();
    if (close_trace) queueTestDataEndEvent();
  }
}

bool enqueuePcCommand(const UsbCommand& command) {
  lockShared();
  if (pc_command_count >= kPcCommandQueueDepth) {
    ++pc_command_drops;
    unlockShared();
    return false;
  }
  pc_command_queue[pc_command_tail] = command;
  pc_command_tail = (pc_command_tail + 1u) % kPcCommandQueueDepth;
  ++pc_command_count;
  unlockShared();
  return true;
}

bool takePcCommand(UsbCommand& command) {
  lockShared();
  if (pc_command_count == 0) {
    unlockShared();
    return false;
  }
  command = pc_command_queue[pc_command_head];
  pc_command_head = (pc_command_head + 1u) % kPcCommandQueueDepth;
  --pc_command_count;
  unlockShared();
  return true;
}

bool submitStopRequest(uint32_t pc_id, const char* pc_name) {
  lockShared();
  if (stop_mailbox.pending) {
    unlockShared();
    return false;
  }
  stop_mailbox.pending = true;
  stop_mailbox.pc_id = pc_id;
  copySafe(stop_mailbox.pc_name, sizeof(stop_mailbox.pc_name), pc_name);
  unlockShared();
  return true;
}

bool takeStopRequest(StopMailbox& request) {
  lockShared();
  if (!stop_mailbox.pending) {
    unlockShared();
    return false;
  }
  request = stop_mailbox;
  stop_mailbox = StopMailbox{};
  unlockShared();
  return true;
}

void sendUsbAck(uint32_t id, const char* name, const char* detail = "OK") {
  char line[180]{};
  snprintf(line, sizeof(line), "ACK,id=%lu,name=%s,detail=%s",
           static_cast<unsigned long>(id), name, detail);
  enqueueUsb(line, true);
}

void sendUsbNack(uint32_t id, const char* name, const char* reason) {
  char line[200]{};
  snprintf(line, sizeof(line), "NACK,id=%lu,name=%s,reason=%s",
           static_cast<unsigned long>(id), name, reason);
  enqueueUsb(line, true);
}

void sendUsbDone(uint32_t id, const char* name, bool pass, const char* reason,
                 int32_t zero_el_urad = 0, int8_t sensor_direction = 0,
                 int16_t pin_a = -1, int16_t pin_b = -1) {
  char line[260]{};
  snprintf(line, sizeof(line),
           "DONE,id=%lu,name=%s,result=%s,reason=%s,zero_el_urad=%ld,"
           "sensor_direction=%s,pin_a=%d,pin_b=%d",
           static_cast<unsigned long>(id), name, pass ? "PASS" : "FAIL", reason,
           static_cast<long>(zero_el_urad),
           sensor_direction > 0 ? "CCW" : (sensor_direction < 0 ? "CW" : "UNKNOWN"),
           pin_a, pin_b);
  enqueueUsb(line, true);
}

void sendUsbEvent(const char* level, const char* name, const char* detail) {
  char line[240]{};
  snprintf(line, sizeof(line), "EVENT,level=%s,name=%s,detail=%s",
           level, name, detail);
  enqueueUsb(line, true);
}

void printGatewayHello() {
  char line[300]{};
  snprintf(line, sizeof(line),
           "HELLO,firmware=GATEWAY_DETERMINISTIC_V3,board=%s,pc=USB_SERIAL,"
           "link=%s,baud=%lu,protocol=COBS_CRC16_BINARY_V2,"
           "pc_protocol=ASCII_LINE_V1,max_wire_frame=%lu",
           kGatewayBoardName, kGatewayLinkName,
           static_cast<unsigned long>(kLinkBaud),
           static_cast<unsigned long>(binary_link::kMaxWireFrameSize));
  enqueueUsb(line, true);
}

void printGatewayStatus() {
  const uint32_t keepalive_ms = readSharedPcKeepalive();
  const int32_t applied_ma = gateway_runtime::roundUaToMa(applied_iq_internal_ua);
  char line[pc_ascii::kLineCapacity]{};
  snprintf(line, sizeof(line),
           "GATEWAY_STATUS,state=%s,mks_state=%s,initialized=%d,motor_enabled=%d,"
           "fault=%s,test_active=%d,test_phase=%s,iq_applied_internal_ma=%ld,"
           "pc_age_ms=%lu,pending=%d,init_started=%d",
           gatewayModeName(gateway_mode), stateName(mks_state),
           mks_initialized ? 1 : 0, mks_enabled ? 1 : 0, faultName(mks_fault),
           timed_test.active() ? 1 : 0,
           gateway_runtime::phaseName(timed_test.phase()),
           static_cast<long>(applied_ma),
           static_cast<unsigned long>(modeSendsControl(gateway_mode)
               ? millis() - keepalive_ms : 0),
           pending.active ? 1 : 0, pending.init_started ? 1 : 0);
  enqueueUsb(line, true);
}

void printGatewayLinkDiagnostics() {
  const binary_link::ReceiverStats& stats = link_receiver.stats();
  lockShared();
  const size_t critical_count = usb_critical_count;
  const size_t telemetry_count = pc_link_diagnostics_pending ? 1u : 0u;
  const size_t command_count = pc_command_count;
  unlockShared();

  char link_line[pc_ascii::kLineCapacity]{};
  snprintf(link_line, sizeof(link_line),
           "GATEWAY_LINK,good=%lu,cobs=%lu,crc=%lu,format=%lu,overflow=%lu,"
           "tx_errors=%lu,timeouts=%lu,retries=%lu,control_frames=%lu,"
           "control_late=%lu,max_control_gap_us=%lu,core_rx_buffer=%ld,"
           "max_wire_frame=%lu",
           static_cast<unsigned long>(stats.good_frames),
           static_cast<unsigned long>(stats.cobs_errors),
           static_cast<unsigned long>(stats.crc_errors),
           static_cast<unsigned long>(stats.format_errors),
           static_cast<unsigned long>(stats.overflow_errors),
           static_cast<unsigned long>(link_tx_errors),
           static_cast<unsigned long>(transaction_timeouts),
           static_cast<unsigned long>(transaction_retries),
           static_cast<unsigned long>(control_frames_sent),
           static_cast<unsigned long>(control_frames_late),
           static_cast<unsigned long>(max_control_gap_us),
           static_cast<long>(kGatewayCoreRxBuffer),
           static_cast<unsigned long>(binary_link::kMaxWireFrameSize));
  enqueueUsb(link_line, true);

  char queue_line[pc_ascii::kLineCapacity]{};
  snprintf(queue_line, sizeof(queue_line),
           "GATEWAY_QUEUES,usb_critical=%lu,usb_telemetry=%lu,"
           "usb_queue_peak=%lu,usb_ascii_produced=%lu,usb_ascii_sent=%lu,"
           "usb_ascii_dropped=%lu,usb_critical_drops=%lu,"
           "pc_commands=%lu,pc_command_drops=%lu",
           static_cast<unsigned long>(critical_count),
           static_cast<unsigned long>(telemetry_count),
           static_cast<unsigned long>(usb_queue_peak),
           static_cast<unsigned long>(usb_ascii_frames_produced),
           static_cast<unsigned long>(usb_ascii_frames_sent),
           static_cast<unsigned long>(usb_ascii_frames_dropped),
           static_cast<unsigned long>(usb_critical_drops),
           static_cast<unsigned long>(command_count),
           static_cast<unsigned long>(pc_command_drops));
  enqueueUsb(queue_line, true);
}

uint16_t allocateSequence() {
  ++next_sequence;
  if (next_sequence == 0) ++next_sequence;
  return next_sequence;
}

bool sendBinary(MessageType type, uint16_t sequence, const uint8_t* payload,
                uint8_t payload_length, uint8_t flags = 0) {
  const bool ok = binary_link::sendPacket(
      GATEWAY_LINK_SERIAL, type, sequence, flags, payload, payload_length);
  if (!ok) ++link_tx_errors;
  return ok;
}

void sendReceiptAck(MessageType received_type, uint16_t sequence) {
  uint8_t payload[2]{};
  Encoder encoder(payload, sizeof(payload));
  encoder.putU8(static_cast<uint8_t>(received_type));
  encoder.putU8(0);
  sendBinary(MessageType::RECEIPT_ACK, sequence, payload,
             static_cast<uint8_t>(encoder.size()));
  last_receipt_sequence = sequence;
  last_receipt_type = received_type;
}

bool startTransaction(uint32_t pc_id, MessageType type,
                      const uint8_t* payload = nullptr, uint8_t payload_length = 0) {
  if (pending.active) {
    sendUsbNack(pc_id, requestName(type), "GATEWAY_TRANSACTION_BUSY");
    return false;
  }
  if (payload_length > binary_link::kMaxPayloadSize) {
    sendUsbNack(pc_id, requestName(type), "INTERNAL_PAYLOAD_TOO_LARGE");
    return false;
  }

  pending = PendingTransaction{};
  pending.active = true;
  pending.sequence = allocateSequence();
  pending.pc_id = pc_id;
  pending.request_type = type;
  pending.payload_length = payload_length;
  if (payload_length > 0) memcpy(pending.payload, payload, payload_length);
  pending.attempts = 1;
  pending.last_send_ms = millis();
  pending.last_activity_ms = pending.last_send_ms;

  if (!sendBinary(type, pending.sequence, pending.payload, pending.payload_length)) {
    pending.active = false;
    sendUsbNack(pc_id, requestName(type), "LINK_WRITE_FAILED");
    return false;
  }
  return true;
}

void completePending() {
  pending = PendingTransaction{};
}

void resetTestAndTarget() {
  lockShared();
  const bool capture_was_active = test_capture_active;
  unlockShared();
  if (capture_was_active) finishTestCapture();
  timed_test.reset();
  test_start_event_pending = false;
  applied_iq_internal_ua = 0;
  last_control_us = micros();
  next_control_us = last_control_us;
  last_control_frame_us = 0;
}

void enterSafeIdle() {
  resetTestAndTarget();
  gateway_mode = GatewayMode::SAFE_IDLE;
  mks_enabled = false;
}

void enterFault(FaultCode fault) {
  resetTestAndTarget();
  gateway_mode = GatewayMode::FAULT;
  mks_enabled = false;
  mks_fault = fault;
  mks_state = RuntimeState::FAULT;
}

void clearGatewaySession() {
  enterSafeIdle();
  pending = PendingTransaction{};
  priority_stop = PriorityStop{};
  link_receiver.resetAll();
  mks_initialized = false;
  mks_state = RuntimeState::PREINIT;
  mks_fault = FaultCode::NONE;
  mks_packet_seen = false;
  last_mks_packet_ms = 0;
  transaction_timeouts = 0;
  transaction_retries = 0;
  control_frames_sent = 0;
  control_frames_late = 0;
  max_control_gap_us = 0;
  usb_ascii_frames_produced = 0;
  usb_ascii_frames_sent = 0;
  usb_ascii_frames_dropped = 0;
  usb_critical_drops = 0;
  usb_queue_peak = 0;
  pc_command_drops = 0;
  pc_ascii_sequence = 0;
  last_mks_telemetry_sequence = 0;
  mks_telemetry_sequence_seen = false;
  mks_telemetry_sequence_gaps = 0;
  latest_mks_link_diagnostics = MksLinkDiagnostics{};
  usb_tx_state = UsbTxState{};

  lockShared();
  usb_critical_head = 0;
  usb_critical_tail = 0;
  usb_critical_count = 0;
  pc_command_head = 0;
  pc_command_tail = 0;
  pc_command_count = 0;
  stop_mailbox = StopMailbox{};
  shared_pc_keepalive_ms = millis();
  // RESET_SESSION is a hard boundary: never dump a trace captured by the
  // previous PC session into the new one.
  test_capture_count = 0;
  test_dump_index = 0;
  test_capture_active = false;
  test_dump_active = false;
  test_capture_overflow = false;
  test_capture_finish_pending = false;
  test_data_begin_sent = false;
  test_data_end_pending = false;
  test_capture_finish_deadline_ms = 0;
  unlockShared();

  int available_now = GATEWAY_LINK_SERIAL.available();
  while (available_now-- > 0) {
    if (GATEWAY_LINK_SERIAL.read() < 0) break;
  }
}

bool parseUsbCommand(char* line, UsbCommand& out) {
  char* cursor = line;
  char* token = pc_ascii::nextCsvToken(cursor);
  if (token == nullptr || strcmp(token, "CMD") != 0) return false;

  while ((token = pc_ascii::nextCsvToken(cursor)) != nullptr) {
    char* key = nullptr;
    char* value = nullptr;
    if (!pc_ascii::splitKeyValue(token, key, value)) return false;
    if (strcmp(key, "id") == 0) out.has_id = pc_ascii::parseUnsigned32(value, out.id);
    else if (strcmp(key, "name") == 0) out.has_name = pc_ascii::copyText(out.name, sizeof(out.name), value);
    else if (strcmp(key, "voltage_limit_mv") == 0) pc_ascii::parseUnsigned32(value, out.voltage_limit_mv);
    else if (strcmp(key, "alignment_voltage_mv") == 0) pc_ascii::parseUnsigned32(value, out.alignment_voltage_mv);
    else if (strcmp(key, "foc_period_us") == 0) pc_ascii::parseUnsigned32(value, out.foc_period_us);
    else if (strcmp(key, "telemetry_ms") == 0) pc_ascii::parseUnsigned32(value, out.telemetry_ms);
    else if (strcmp(key, "modulation") == 0) pc_ascii::parseSigned32(value, out.modulation);
    else if (strcmp(key, "display_angle_sign") == 0) pc_ascii::parseSigned32(value, out.display_angle_sign);
    else if (strcmp(key, "p_q_milli") == 0) pc_ascii::parseSigned32(value, out.p_q_milli);
    else if (strcmp(key, "i_q_milli") == 0) pc_ascii::parseSigned32(value, out.i_q_milli);
    else if (strcmp(key, "tf_q_us") == 0) pc_ascii::parseUnsigned32(value, out.tf_q_us);
    else if (strcmp(key, "p_d_milli") == 0) pc_ascii::parseSigned32(value, out.p_d_milli);
    else if (strcmp(key, "i_d_milli") == 0) pc_ascii::parseSigned32(value, out.i_d_milli);
    else if (strcmp(key, "tf_d_us") == 0) pc_ascii::parseUnsigned32(value, out.tf_d_us);
    else if (strcmp(key, "effort_milli") == 0) pc_ascii::parseSigned32(value, out.effort_milli);
    else if (strcmp(key, "duration_ms") == 0) pc_ascii::parseUnsigned32(value, out.duration_ms);
    else if (strcmp(key, "iq_limit_ma") == 0) pc_ascii::parseSigned32(value, out.iq_limit_ma);
    else if (strcmp(key, "slew_ma_s") == 0) pc_ascii::parseSigned32(value, out.slew_ma_s);
    else if (strcmp(key, "command_sign") == 0) pc_ascii::parseSigned32(value, out.command_sign);
  }
  return out.has_id && out.has_name;
}

bool encodeConfig(const UsbCommand& cmd, uint8_t* payload, uint8_t& length) {
  if (cmd.voltage_limit_mv > 65535 || cmd.alignment_voltage_mv > 65535 ||
      cmd.foc_period_us > 65535 || cmd.telemetry_ms > 65535 ||
      cmd.tf_q_us > 65535 || cmd.tf_d_us > 65535) return false;
  Encoder e(payload, binary_link::kMaxPayloadSize);
  e.putU16(static_cast<uint16_t>(cmd.voltage_limit_mv));
  e.putU16(static_cast<uint16_t>(cmd.alignment_voltage_mv));
  e.putU16(static_cast<uint16_t>(cmd.foc_period_us));
  e.putU16(static_cast<uint16_t>(cmd.telemetry_ms));
  e.putI32(cmd.p_q_milli);
  e.putI32(cmd.i_q_milli);
  e.putU16(static_cast<uint16_t>(cmd.tf_q_us));
  e.putI32(cmd.p_d_milli);
  e.putI32(cmd.i_d_milli);
  e.putU16(static_cast<uint16_t>(cmd.tf_d_us));
  e.putU8(static_cast<uint8_t>(cmd.modulation));
  e.putI8(static_cast<int8_t>(cmd.display_angle_sign));
  length = static_cast<uint8_t>(e.size());
  return e.ok() && length == binary_link::kConfigInitPayloadSize;
}

bool encodePI(const UsbCommand& cmd, uint8_t* payload, uint8_t& length) {
  if (cmd.tf_q_us > 65535 || cmd.tf_d_us > 65535) return false;
  Encoder e(payload, binary_link::kMaxPayloadSize);
  e.putI32(cmd.p_q_milli);
  e.putI32(cmd.i_q_milli);
  e.putU16(static_cast<uint16_t>(cmd.tf_q_us));
  e.putI32(cmd.p_d_milli);
  e.putI32(cmd.i_d_milli);
  e.putU16(static_cast<uint16_t>(cmd.tf_d_us));
  length = static_cast<uint8_t>(e.size());
  return e.ok() && length == binary_link::kPiPayloadSize;
}

bool encodeEnable(const UsbCommand& cmd, uint8_t* payload, uint8_t& length) {
  if (cmd.iq_limit_ma < -32768 || cmd.iq_limit_ma > 32767 ||
      cmd.telemetry_ms > 65535) return false;
  Encoder e(payload, binary_link::kMaxPayloadSize);
  e.putI16(static_cast<int16_t>(cmd.iq_limit_ma));
  e.putI8(static_cast<int8_t>(cmd.command_sign));
  e.putI8(static_cast<int8_t>(cmd.display_angle_sign));
  e.putU16(static_cast<uint16_t>(cmd.telemetry_ms));
  length = static_cast<uint8_t>(e.size());
  return e.ok() && length == binary_link::kEnablePayloadSize;
}

void abortPendingForStop() {
  if (!pending.active) return;
  const uint32_t pc_id = pending.pc_id;
  const MessageType request = pending.request_type;
  const bool init_started = pending.init_started;
  completePending();
  if (request == MessageType::INIT_FOC_REQ) {
    sendUsbDone(pc_id, "INIT_FOC", false,
                init_started ? "ABORTED_AFTER_INIT_STARTED" : "ABORTED_BY_STOP");
  } else {
    sendUsbNack(pc_id, requestName(request), "ABORTED_BY_STOP");
  }
}

void requestPriorityStop(uint32_t pc_id, const char* pc_name) {
  abortPendingForStop();
  const bool test_was_active = timed_test.active();
  resetTestAndTarget();
  gateway_mode = GatewayMode::STOPPING;
  priority_stop = PriorityStop{};
  priority_stop.active = true;
  priority_stop.sequence = allocateSequence();
  priority_stop.pc_id = pc_id;
  copySafe(priority_stop.pc_name, sizeof(priority_stop.pc_name), pc_name);
  priority_stop.attempts = 1;
  priority_stop.last_send_ms = millis();
  sendBinary(MessageType::STOP_REQ, priority_stop.sequence, nullptr, 0);
  if (test_was_active) sendUsbEvent("WARN", "TEST_ABORTED", pc_name);
}

void handleControlCommand(const UsbCommand& cmd) {
  if (strcmp(cmd.name, "RESET_SESSION") == 0) {
    clearGatewaySession();
    startTransaction(cmd.id, MessageType::SAFE_SYNC_REQ);
    return;
  }

  if (strcmp(cmd.name, "HELLO") == 0) {
    startTransaction(cmd.id, MessageType::HELLO_REQ);
    return;
  }

  if (strcmp(cmd.name, "STATUS") == 0) {
    printGatewayStatus();
    printGatewayLinkDiagnostics();
    startTransaction(cmd.id, MessageType::STATUS_REQ);
    return;
  }

  if (strcmp(cmd.name, "CONFIG_INIT") == 0) {
    if (gateway_mode != GatewayMode::SAFE_IDLE || mks_enabled) {
      sendUsbNack(cmd.id, cmd.name, "DISABLE_MOTOR_FIRST");
      return;
    }
    uint8_t payload[binary_link::kMaxPayloadSize]{};
    uint8_t length = 0;
    if (!encodeConfig(cmd, payload, length)) {
      sendUsbNack(cmd.id, cmd.name, "INVALID_CONFIG_ENCODING");
      return;
    }
    configured_telemetry_ms = cmd.telemetry_ms;
    startTransaction(cmd.id, MessageType::CONFIG_INIT_REQ, payload, length);
    return;
  }

  if (strcmp(cmd.name, "INIT_FOC") == 0) {
    if (gateway_mode != GatewayMode::SAFE_IDLE || mks_enabled) {
      sendUsbNack(cmd.id, cmd.name, "DISABLE_MOTOR_FIRST");
      return;
    }
    startTransaction(cmd.id, MessageType::INIT_FOC_REQ);
    return;
  }

  if (strcmp(cmd.name, "APPLY_PI") == 0) {
    if (gateway_mode != GatewayMode::SAFE_IDLE || mks_enabled) {
      sendUsbNack(cmd.id, cmd.name, "DISABLE_MOTOR_FIRST");
      return;
    }
    uint8_t payload[binary_link::kMaxPayloadSize]{};
    uint8_t length = 0;
    if (!encodePI(cmd, payload, length)) {
      sendUsbNack(cmd.id, cmd.name, "INVALID_PI_ENCODING");
      return;
    }
    startTransaction(cmd.id, MessageType::APPLY_PI_REQ, payload, length);
    return;
  }

  if (strcmp(cmd.name, "ENABLE") == 0) {
    if (!mks_initialized) {
      sendUsbNack(cmd.id, cmd.name, "INIT_FOC_FIRST");
      return;
    }
    if (mks_fault != FaultCode::NONE || gateway_mode == GatewayMode::FAULT) {
      sendUsbNack(cmd.id, cmd.name, "CLEAR_FAULT_FIRST");
      return;
    }
    if (gateway_mode != GatewayMode::SAFE_IDLE || mks_enabled) {
      sendUsbNack(cmd.id, cmd.name, "ALREADY_ENABLED");
      return;
    }
    if (cmd.iq_limit_ma < 50 || cmd.iq_limit_ma > kMaxIqMa ||
        cmd.slew_ma_s < 10 || cmd.slew_ma_s > 200000 ||
        (cmd.command_sign != -1 && cmd.command_sign != 1) ||
        (cmd.display_angle_sign != -1 && cmd.display_angle_sign != 1) ||
        cmd.telemetry_ms < 10 || cmd.telemetry_ms > 1000) {
      sendUsbNack(cmd.id, cmd.name, "INVALID_ENABLE_CONFIG");
      return;
    }
    uint8_t payload[binary_link::kMaxPayloadSize]{};
    uint8_t length = 0;
    if (!encodeEnable(cmd, payload, length)) {
      sendUsbNack(cmd.id, cmd.name, "INVALID_ENABLE_ENCODING");
      return;
    }
    enabled_iq_ceiling_ma = cmd.iq_limit_ma;
    iq_limit_ma = cmd.iq_limit_ma;
    slew_ma_s = cmd.slew_ma_s;
    command_sign = cmd.command_sign;
    configured_telemetry_ms = cmd.telemetry_ms;
    resetTestAndTarget();
    gateway_mode = GatewayMode::ENABLE_PENDING;
    mks_packet_seen = true;
    last_mks_packet_ms = millis();
    updateSharedPcKeepalive();
    if (!startTransaction(cmd.id, MessageType::ENABLE_REQ, payload, length)) {
      gateway_mode = GatewayMode::SAFE_IDLE;
    }
    return;
  }

  if (strcmp(cmd.name, "START_TEST") == 0 ||
      strcmp(cmd.name, "SET_EFFORT") == 0) {
    if (gateway_mode != GatewayMode::ENABLED || !mks_enabled) {
      sendUsbNack(cmd.id, cmd.name, "ENABLE_FIRST");
      return;
    }
    if (timed_test.active()) {
      sendUsbNack(cmd.id, cmd.name, "TEST_ALREADY_ACTIVE");
      return;
    }
    if (cmd.effort_milli < -1000 || cmd.effort_milli > 1000) {
      sendUsbNack(cmd.id, cmd.name, "EFFORT_RANGE");
      return;
    }
    if (cmd.duration_ms < kMinTestDurationMs ||
        cmd.duration_ms > kMaxTestDurationMs) {
      sendUsbNack(cmd.id, cmd.name, "DURATION_RANGE");
      return;
    }
    if (cmd.iq_limit_ma < 50 ||
        cmd.iq_limit_ma > enabled_iq_ceiling_ma) {
      sendUsbNack(cmd.id, cmd.name, "IQ_LIMIT_EXCEEDS_ENABLED_CEILING");
      return;
    }
    if (cmd.slew_ma_s < 10 || cmd.slew_ma_s > 200000) {
      sendUsbNack(cmd.id, cmd.name, "SLEW_RANGE");
      return;
    }
    iq_limit_ma = cmd.iq_limit_ma;
    slew_ma_s = cmd.slew_ma_s;
    lockShared();
    const bool previous_dump_active = test_dump_active || test_data_end_pending;
    unlockShared();
    if (previous_dump_active) {
      sendUsbNack(cmd.id, cmd.name, "PREVIOUS_TEST_DATA_PENDING");
      return;
    }
    resetTestCapture();
    timed_test.start(cmd.effort_milli, cmd.duration_ms, millis());
    test_start_event_pending = true;
    updateSharedPcKeepalive();
    sendUsbAck(cmd.id, cmd.name, "TEST_ACCEPTED");
    return;
  }

  if (strcmp(cmd.name, "ABORT_TEST") == 0 ||
      strcmp(cmd.name, "SET_ZERO") == 0) {
    if (gateway_mode != GatewayMode::ENABLED || !mks_enabled) {
      sendUsbNack(cmd.id, cmd.name, "ENABLE_FIRST");
      return;
    }
    const bool active = timed_test.abort(millis());
    if (active) test_start_event_pending = false;
    updateSharedPcKeepalive();
    sendUsbAck(cmd.id, cmd.name, active ? "RAMPING_TO_ZERO" : "ALREADY_ZERO");
    if (active) sendUsbEvent("WARN", "TEST_RAMP_DOWN_STARTED", "USER_ABORT");
    return;
  }

  if (strcmp(cmd.name, "RESET_FAULT") == 0) {
    if (mks_enabled || gateway_mode == GatewayMode::ENABLED ||
        gateway_mode == GatewayMode::ENABLE_PENDING) {
      sendUsbNack(cmd.id, cmd.name, "MOTOR_NOT_DISABLED");
      return;
    }
    startTransaction(cmd.id, MessageType::RESET_FAULT_REQ);
    return;
  }

  sendUsbNack(cmd.id, cmd.name, "UNKNOWN_COMMAND");
}

void handleUsbCommand(char* original_line) {
  char parse_copy[pc_ascii::kLineCapacity]{};
  if (!pc_ascii::copyText(parse_copy, sizeof(parse_copy), original_line)) {
    sendUsbNack(0, "UNKNOWN", "USB_LINE_TOO_LONG");
    return;
  }
  UsbCommand cmd;
  if (!parseUsbCommand(parse_copy, cmd)) {
    sendUsbNack(0, "UNKNOWN", "MALFORMED_COMMAND");
    return;
  }

  if (strcmp(cmd.name, "KEEPALIVE") == 0) {
    updateSharedPcKeepalive();
    return;
  }
  if (strcmp(cmd.name, "STOP") == 0 || strcmp(cmd.name, "DISABLE") == 0) {
    if (!submitStopRequest(cmd.id, cmd.name)) {
      sendUsbNack(cmd.id, cmd.name, "STOP_ALREADY_PENDING");
    }
    return;
  }
  if (!enqueuePcCommand(cmd)) {
    sendUsbNack(cmd.id, cmd.name, "GATEWAY_COMMAND_QUEUE_FULL");
  }
}

void pollUsb() {
  size_t budget = kUsbRxByteBudget;
  while (budget-- > 0 && Serial.available() > 0) {
    const int value = Serial.read();
    if (value < 0) break;
    char* completed = nullptr;
    const pc_ascii::FeedResult result = usb_receiver.feed(
        static_cast<uint8_t>(value), completed);
    if (result == pc_ascii::FeedResult::LINE) handleUsbCommand(completed);
    else if (result == pc_ascii::FeedResult::OVERFLOW) {
      sendUsbNack(0, "UNKNOWN", "USB_LINE_OVERFLOW");
    }
  }
}

void handleAck(const Packet& packet, bool nack) {
  Decoder d(packet.payload, packet.payload_length);
  uint8_t request_raw = 0;
  uint8_t detail_raw = 0;
  if (!d.getU8(request_raw) || !d.getU8(detail_raw) || !d.finished()) return;
  const MessageType request = static_cast<MessageType>(request_raw);
  sendReceiptAck(packet.type, packet.sequence);

  if (priority_stop.active && packet.sequence == priority_stop.sequence &&
      request == MessageType::STOP_REQ) {
    if (nack) {
      if (priority_stop.pc_id != 0) {
        sendUsbNack(priority_stop.pc_id, priority_stop.pc_name,
                    reasonName(static_cast<ReasonCode>(detail_raw)));
      }
      gateway_mode = GatewayMode::FAULT;
    } else {
      if (priority_stop.pc_id != 0) {
        sendUsbAck(priority_stop.pc_id, priority_stop.pc_name, "MOTOR_DISABLED");
      }
      if (mks_fault == FaultCode::NONE) enterSafeIdle();
      else enterFault(mks_fault);
    }
    priority_stop = PriorityStop{};
    mks_state = mks_fault == FaultCode::NONE ? RuntimeState::READY : RuntimeState::FAULT;
    return;
  }

  if (!pending.active || packet.sequence != pending.sequence ||
      request != pending.request_type) return;

  const uint32_t pc_id = pending.pc_id;
  const char* name = requestName(pending.request_type);
  if (nack) {
    const MessageType failed_request = pending.request_type;
    sendUsbNack(pc_id, name, reasonName(static_cast<ReasonCode>(detail_raw)));
    if (failed_request == MessageType::INIT_FOC_REQ) {
      sendUsbDone(pc_id, name, false,
                  reasonName(static_cast<ReasonCode>(detail_raw)));
    }
    if (failed_request == MessageType::ENABLE_REQ) enterSafeIdle();
    completePending();
    return;
  }

  const AckDetail detail = static_cast<AckDetail>(detail_raw);
  if (pending.request_type == MessageType::APPLY_PI_REQ) {
    sendUsbDone(pc_id, "APPLY_PI", true, "APPLIED");
  } else {
    const char* detail_text = "OK";
    if (detail == AckDetail::APPLIED) detail_text = "APPLIED";
    else if (detail == AckDetail::SAFE_STATE) detail_text = "SAFE_STATE";
    else if (detail == AckDetail::MOTOR_ENABLED_AT_ZERO) detail_text = "MOTOR_ENABLED_AT_ZERO";
    else if (detail == AckDetail::MOTOR_DISABLED) detail_text = "MOTOR_DISABLED";
    else if (detail == AckDetail::READY_MOTOR_DISABLED) detail_text = "READY_MOTOR_DISABLED";
    sendUsbAck(pc_id, name, detail_text);
  }

  if (pending.request_type == MessageType::SAFE_SYNC_REQ) {
    enterSafeIdle();
    mks_fault = FaultCode::NONE;
  } else if (pending.request_type == MessageType::ENABLE_REQ) {
    mks_enabled = true;
    gateway_mode = GatewayMode::ENABLED;
    mks_state = RuntimeState::ENABLED;
    mks_fault = FaultCode::NONE;
    updateSharedPcKeepalive();
    last_control_us = micros();
    next_control_us = last_control_us;
  } else if (pending.request_type == MessageType::RESET_FAULT_REQ) {
    mks_fault = FaultCode::NONE;
    enterSafeIdle();
  }
  completePending();
}

void handleHello(const Packet& packet) {
  if (!pending.active || pending.request_type != MessageType::HELLO_REQ ||
      packet.sequence != pending.sequence) return;
  Decoder d(packet.payload, packet.payload_length);
  uint8_t board_id = 0;
  uint8_t protocol = 0;
  uint8_t max_wire = 0;
  uint8_t capabilities = 0;
  if (!d.getU8(board_id) || !d.getU8(protocol) || !d.getU8(max_wire) ||
      !d.getU8(capabilities) || !d.finished()) return;
  (void)board_id;
  (void)capabilities;
  printGatewayHello();
  if (protocol != binary_link::kProtocolVersion ||
      max_wire > binary_link::kMaxWireFrameSize) {
    sendUsbNack(pending.pc_id, "HELLO", "PROTOCOL_MISMATCH");
  } else {
    sendUsbAck(pending.pc_id, "HELLO", "MKS_BINARY_LINK_OK");
  }
  completePending();
}

void handleInitStarted(const Packet& packet) {
  if (!pending.active || pending.request_type != MessageType::INIT_FOC_REQ ||
      packet.sequence != pending.sequence) return;
  pending.init_started = true;
  pending.last_activity_ms = millis();
  sendUsbAck(pending.pc_id, "INIT_FOC", "STARTED");
  sendUsbEvent("INFO", "INIT_STARTED", "MKS_ACKNOWLEDGED");
}

void handleInitProgress(const Packet& packet) {
  Decoder d(packet.payload, packet.payload_length);
  uint8_t stage_raw = 0;
  int32_t value = 0;
  if (!d.getU8(stage_raw) || !d.getI32(value) || !d.finished()) return;
  if (pending.active && pending.request_type == MessageType::INIT_FOC_REQ &&
      packet.sequence == pending.sequence) {
    pending.init_started = true;
    pending.last_activity_ms = millis();
  }
  char detail[96]{};
  snprintf(detail, sizeof(detail), "%s_VALUE_%ld",
           stageName(static_cast<InitStage>(stage_raw)), static_cast<long>(value));
  sendUsbEvent("INFO", "INIT_PROGRESS", detail);
}

void handleInitResult(const Packet& packet) {
  Decoder d(packet.payload, packet.payload_length);
  uint8_t success = 0;
  uint8_t reason_raw = 0;
  int8_t sensor_direction = 0;
  uint8_t reserved = 0;
  int32_t zero_el_urad = 0;
  int16_t pin_a = -1;
  int16_t pin_b = -1;
  if (!d.getU8(success) || !d.getU8(reason_raw) || !d.getI8(sensor_direction) ||
      !d.getU8(reserved) || !d.getI32(zero_el_urad) ||
      !d.getI16(pin_a) || !d.getI16(pin_b) || !d.finished()) return;
  (void)reserved;
  sendReceiptAck(packet.type, packet.sequence);

  if (!pending.active || pending.request_type != MessageType::INIT_FOC_REQ ||
      packet.sequence != pending.sequence) return;
  const ReasonCode reason = static_cast<ReasonCode>(reason_raw);
  mks_initialized = success != 0;
  mks_enabled = false;
  mks_state = success ? RuntimeState::READY : RuntimeState::PREINIT;
  mks_fault = success ? FaultCode::NONE : FaultCode::INIT_FAILED;
  if (success) enterSafeIdle();
  else gateway_mode = GatewayMode::FAULT;
  sendUsbDone(pending.pc_id, "INIT_FOC", success != 0, reasonName(reason),
              zero_el_urad, sensor_direction, pin_a, pin_b);
  completePending();
}

void handleStatus(const Packet& packet) {
  Decoder d(packet.payload, packet.payload_length);
  uint8_t state_raw = 0, initialized = 0, enabled = 0, fault_raw = 0;
  int16_t remote_iq_limit = 0, target_ma = 0;
  uint16_t loop_hz = 0, actual_period = 0;
  uint32_t missed_ticks = 0;
  uint16_t command_age = 0, rx_crc = 0, rx_cobs = 0, rx_format = 0,
           rx_overflow = 0, tx_errors = 0;
  if (!d.getU8(state_raw) || !d.getU8(initialized) || !d.getU8(enabled) ||
      !d.getU8(fault_raw) || !d.getI16(remote_iq_limit) || !d.getI16(target_ma) ||
      !d.getU16(loop_hz) || !d.getU16(actual_period) || !d.getU32(missed_ticks) ||
      !d.getU16(command_age) || !d.getU16(rx_crc) || !d.getU16(rx_cobs) ||
      !d.getU16(rx_format) || !d.getU16(rx_overflow) || !d.getU16(tx_errors) ||
      !d.finished()) return;

  mks_state = static_cast<RuntimeState>(state_raw);
  mks_initialized = initialized != 0;
  mks_enabled = enabled != 0;
  mks_fault = static_cast<FaultCode>(fault_raw);
  if (mks_fault != FaultCode::NONE) {
    enterFault(mks_fault);
  } else if (!mks_enabled && gateway_mode == GatewayMode::ENABLED) {
    const bool test_was_active = timed_test.active();
    enterSafeIdle();
    if (test_was_active) sendUsbEvent("WARN", "TEST_ABORTED", "REMOTE_STATUS");
    sendUsbEvent("WARN", "MOTOR_DISABLED_EXTERNALLY", "REMOTE_STATUS");
  }

  char line[360]{};
  snprintf(line, sizeof(line),
           "STATUS,state=%s,initialized=%d,motor_enabled=%d,fault=%s,"
           "iq_limit_ma=%d,target_ma=%d,loop_hz=%u,actual_period_us=%u,"
           "missed_ticks=%lu,command_age_ms=%u,link_crc_errors=%u,"
           "link_cobs_errors=%u,link_format_errors=%u,link_overflow_errors=%u,"
           "link_tx_errors=%u",
           stateName(mks_state), initialized ? 1 : 0, enabled ? 1 : 0,
           faultName(mks_fault), remote_iq_limit, target_ma, loop_hz, actual_period,
           static_cast<unsigned long>(missed_ticks), command_age, rx_crc, rx_cobs,
           rx_format, rx_overflow, tx_errors);
  enqueueUsb(line, true);

  if (pending.active && pending.request_type == MessageType::STATUS_REQ &&
      packet.sequence == pending.sequence) {
    sendUsbAck(pending.pc_id, "STATUS", "RECEIVED");
    completePending();
  }
}

void enqueuePcLinkDiagnostics() {
  // Keep only the latest diagnostics snapshot. There is nothing to queue.
  pc_link_diagnostics_pending = latest_mks_link_diagnostics.valid;
}

void handleTelemetry(const Packet& packet) {
  Decoder d(packet.payload, packet.payload_length);
  uint32_t t_ms = 0;
  int16_t target_ma = 0, iq_ma = 0, id_ma = 0;
  uint8_t fault_raw = 0;
  uint16_t last_control_sequence_received = 0;
  if (!d.getU32(t_ms) || !d.getI16(target_ma) || !d.getI16(iq_ma) ||
      !d.getI16(id_ma) || !d.getU8(fault_raw) ||
      !d.getU16(last_control_sequence_received) || !d.finished()) return;

  if (mks_telemetry_sequence_seen) {
    const uint16_t expected = static_cast<uint16_t>(last_mks_telemetry_sequence + 1u);
    const uint16_t gap = static_cast<uint16_t>(packet.sequence - expected);
    if (gap > 0 && gap < 0x8000u) mks_telemetry_sequence_gaps += gap;
  }
  last_mks_telemetry_sequence = packet.sequence;
  mks_telemetry_sequence_seen = true;

  mks_fault = static_cast<FaultCode>(fault_raw);
  if (mks_fault != FaultCode::NONE) enterFault(mks_fault);

  TestCaptureSample captured;
  captured.mks_sequence = packet.sequence;
  captured.timestamp_ms = t_ms;
  captured.target_ma = target_ma;
  captured.iq_ma = iq_ma;
  captured.id_ma = id_ma;
  captured.fault = fault_raw;
  captured.last_control_sequence = last_control_sequence_received;
  if (appendTestCapture(captured)) {
    bool finish_after_zero = false;
    lockShared();
    finish_after_zero = test_capture_finish_pending && target_ma == 0;
    unlockShared();
    if (finish_after_zero) finishTestCapture();
    return;
  }

  // Outside a test, telemetry is consumed locally for safety/state only.
  // The PC receives state changes and diagnostics through protocol frames;
  // repeated live samples are intentionally not streamed.
}

void handleLinkDiagnostics(const Packet& packet) {
  Decoder d(packet.payload, packet.payload_length);
  MksLinkDiagnostics diagnostics;
  diagnostics.valid = true;
  if (!d.getU32(diagnostics.timestamp_ms) ||
      !d.getU16(diagnostics.last_control_sequence_received) ||
      !d.getU32(diagnostics.control_frames_received) ||
      !d.getU16(diagnostics.rx_error_total) ||
      !d.getU16(diagnostics.tx_errors) ||
      !d.getU16(diagnostics.command_age_ms) || !d.finished()) {
    return;
  }
  latest_mks_link_diagnostics = diagnostics;
  enqueuePcLinkDiagnostics();
}

void handleEvent(const Packet& packet) {
  Decoder d(packet.payload, packet.payload_length);
  uint8_t event_raw = 0, fault_raw = 0;
  int16_t value = 0;
  if (!d.getU8(event_raw) || !d.getU8(fault_raw) || !d.getI16(value) ||
      !d.finished()) return;
  sendReceiptAck(packet.type, packet.sequence);
  const EventCode event = static_cast<EventCode>(event_raw);
  const FaultCode event_fault = static_cast<FaultCode>(fault_raw);

  if (event == EventCode::COMMAND_TIMEOUT) {
    if (pending.active && pending.request_type == MessageType::ENABLE_REQ) {
      sendUsbNack(pending.pc_id, "ENABLE", "MKS_COMMAND_TIMEOUT");
      completePending();
    }
    enterFault(event_fault == FaultCode::NONE
                   ? FaultCode::COMMAND_TIMEOUT : event_fault);
    char detail[64]{};
    snprintf(detail, sizeof(detail), "MOTOR_DISABLED_AGE_%d_MS", value);
    sendUsbEvent("FAULT", "COMMAND_TIMEOUT", detail);
    return;
  }

  if (event == EventCode::STARTUP_MISSED_TICKS) {
    char detail[64]{};
    snprintf(detail, sizeof(detail), "ENABLE_MISSED_TICKS_%d", value);
    sendUsbEvent("INFO", "STARTUP_FOC_TICKS", detail);
    return;
  }

  if (event_fault != FaultCode::NONE) enterFault(event_fault);
  char detail[64]{};
  snprintf(detail, sizeof(detail), "CODE_%u_VALUE_%d", event_raw, value);
  sendUsbEvent(event_fault == FaultCode::NONE ? "INFO" : "FAULT",
               "MKS_EVENT", detail);
}

void handlePacket(const Packet& packet) {
  mks_packet_seen = true;
  last_mks_packet_ms = millis();
  switch (packet.type) {
    case MessageType::HELLO_RESP: handleHello(packet); break;
    case MessageType::ACK: handleAck(packet, false); break;
    case MessageType::NACK: handleAck(packet, true); break;
    case MessageType::INIT_STARTED: handleInitStarted(packet); break;
    case MessageType::INIT_PROGRESS: handleInitProgress(packet); break;
    case MessageType::INIT_RESULT: handleInitResult(packet); break;
    case MessageType::STATUS: handleStatus(packet); break;
    case MessageType::TELEMETRY: handleTelemetry(packet); break;
    case MessageType::EVENT: handleEvent(packet); break;
    case MessageType::LINK_DIAGNOSTICS: handleLinkDiagnostics(packet); break;
    default: break;
  }
}

void pollLink() {
  size_t budget = kLinkRxByteBudget;
  while (budget-- > 0 && GATEWAY_LINK_SERIAL.available() > 0) {
    const int value = GATEWAY_LINK_SERIAL.read();
    if (value < 0) break;
    Packet packet;
    const binary_link::ReceiveResult result = link_receiver.feed(
        static_cast<uint8_t>(value), packet);
    if (result == binary_link::ReceiveResult::PACKET) handlePacket(packet);
  }
}

void failPending(const char* reason) {
  if (!pending.active) return;
  ++transaction_timeouts;
  const uint32_t pc_id = pending.pc_id;
  const MessageType request = pending.request_type;
  const bool init_started = pending.init_started;
  completePending();
  if (request == MessageType::INIT_FOC_REQ) {
    sendUsbDone(pc_id, "INIT_FOC", false,
                init_started ? "FOC_INIT_RESULT_NOT_CONFIRMED" : reason);
    sendUsbEvent("ERROR", "INIT_COMMUNICATION_FAILURE",
                 init_started ? "MKS_STARTED_BUT_RESULT_NOT_CONFIRMED" : reason);
  } else {
    sendUsbNack(pc_id, requestName(request), reason);
  }
  if (request == MessageType::ENABLE_REQ) {
    sendUsbEvent("ERROR", "ENABLE_NOT_CONFIRMED", "SAFE_STOP_REQUESTED");
    requestPriorityStop(0, "STOP");
  }
}

void servicePendingTransaction() {
  if (!pending.active) return;
  const uint32_t now = millis();

  if (pending.request_type == MessageType::INIT_FOC_REQ) {
    // INIT is a long event-based transaction. A lost INIT_STARTED frame must not
    // make the gateway declare failure while the MKS is physically aligning.
    if (static_cast<uint32_t>(now - pending.last_activity_ms) >
        kInitConfirmationTimeoutMs) {
      failPending("INIT_CONFIRMATION_TIMEOUT");
      return;
    }
    if (!pending.init_started &&
        pending.attempts < kTransactionMaxAttempts &&
        static_cast<uint32_t>(now - pending.last_send_ms) >=
            kInitRequestRetryMs) {
      if (sendBinary(pending.request_type, pending.sequence,
                     pending.payload, pending.payload_length)) {
        ++pending.attempts;
        ++transaction_retries;
        pending.last_send_ms = now;
      }
    }
    return;
  }

  const uint32_t retry_ms = pending.request_type == MessageType::ENABLE_REQ
      ? kEnableRetryMs : kTransactionRetryMs;
  if (static_cast<uint32_t>(now - pending.last_send_ms) < retry_ms) return;
  if (pending.attempts >= kTransactionMaxAttempts) {
    failPending("LINK_TRANSACTION_TIMEOUT");
    return;
  }
  if (sendBinary(pending.request_type, pending.sequence,
                 pending.payload, pending.payload_length)) {
    ++pending.attempts;
    ++transaction_retries;
    pending.last_send_ms = now;
  }
}

void servicePriorityStop() {
  if (!priority_stop.active) return;
  const uint32_t now = millis();
  if (static_cast<uint32_t>(now - priority_stop.last_send_ms) <
      kPriorityStopRetryMs) return;
  if (priority_stop.attempts >= kPriorityStopMaxAttempts) {
    sendUsbEvent("FAULT", "STOP_NOT_CONFIRMED", "MKS_LINK_UNCONFIRMED");
    if (priority_stop.pc_id != 0) {
      sendUsbNack(priority_stop.pc_id, priority_stop.pc_name,
                  "STOP_NOT_CONFIRMED");
    }
    priority_stop = PriorityStop{};
    enterFault(FaultCode::INTERNAL_ERROR);
    return;
  }
  if (sendBinary(MessageType::STOP_REQ, priority_stop.sequence, nullptr, 0)) {
    ++priority_stop.attempts;
    priority_stop.last_send_ms = now;
  }
}

void serviceStopMailbox() {
  StopMailbox request;
  if (!takeStopRequest(request)) return;
  if (priority_stop.active) {
    if (request.pc_id != 0) {
      sendUsbNack(request.pc_id, request.pc_name, "STOP_ALREADY_PENDING");
    }
    return;
  }
  requestPriorityStop(request.pc_id, request.pc_name);
}

void servicePcCommandQueue() {
  UsbCommand command;
  if (!takePcCommand(command)) return;
  if (priority_stop.active || pending.active) {
    sendUsbNack(command.id, command.name, "GATEWAY_TRANSACTION_BUSY");
    return;
  }
  handleControlCommand(command);
}

void servicePcTimeout() {
  if (gateway_mode != GatewayMode::ENABLE_PENDING &&
      gateway_mode != GatewayMode::ENABLED) return;
  const uint32_t keepalive_ms = readSharedPcKeepalive();
  if (static_cast<uint32_t>(millis() - keepalive_ms) <= kPcTimeoutMs) return;
  if (!priority_stop.active) {
    requestPriorityStop(0, "STOP");
    sendUsbEvent("FAULT", "PC_TIMEOUT", "TEST_ABORTED_MOTOR_DISABLE_REQUESTED");
  }
}

uint32_t currentMksLinkTimeoutMs() {
  const uint32_t telemetry_based_ms = configured_telemetry_ms * 3u + 100u;
  return telemetry_based_ms > kMksLinkTimeoutMs
      ? telemetry_based_ms : kMksLinkTimeoutMs;
}

void serviceMksLinkTimeout() {
  if (!modeSendsControl(gateway_mode) || !mks_packet_seen) return;
  if (static_cast<uint32_t>(millis() - last_mks_packet_ms) <=
      currentMksLinkTimeoutMs()) return;
  if (!priority_stop.active) {
    requestPriorityStop(0, "STOP");
    sendUsbEvent("FAULT", "MKS_LINK_TIMEOUT", "NO_VALID_MKS_PACKET");
  }
}

void emitTestEvent(gateway_runtime::TestEvent event) {
  switch (event) {
    case gateway_runtime::TestEvent::HOLD_STARTED:
      sendUsbEvent("INFO", "TEST_HOLD_STARTED", "TARGET_REACHED");
      break;
    case gateway_runtime::TestEvent::RAMP_DOWN_STARTED:
      sendUsbEvent("INFO", "TEST_RAMP_DOWN_STARTED", "HOLD_COMPLETE");
      break;
    case gateway_runtime::TestEvent::COMPLETE:
      sendUsbEvent("INFO", "TEST_COMPLETE", "TARGET_ZERO");
      requestTestCaptureFinish();
      break;
    case gateway_runtime::TestEvent::ABORTED:
      sendUsbEvent("WARN", "TEST_ABORTED", "TARGET_ZERO");
      requestTestCaptureFinish();
      break;
    case gateway_runtime::TestEvent::NONE:
      break;
  }
}

void serviceControlStream() {
  if (!modeSendsControl(gateway_mode)) return;
  const uint32_t now_us = micros();
  if (next_control_us == 0) next_control_us = now_us;
  if (static_cast<int32_t>(now_us - next_control_us) < 0) return;

  const uint32_t lateness_us = static_cast<uint32_t>(now_us - next_control_us);
  if (lateness_us >= kControlPeriodUs) ++control_frames_late;
  next_control_us += kControlPeriodUs;
  if (lateness_us > 5u * kControlPeriodUs) {
    next_control_us = now_us + kControlPeriodUs;
  }

  if (last_control_frame_us != 0) {
    const uint32_t gap_us = static_cast<uint32_t>(now_us - last_control_frame_us);
    if (gap_us > max_control_gap_us) max_control_gap_us = gap_us;
  }
  last_control_frame_us = now_us;

  const uint32_t dt_us = last_control_us == 0
      ? kControlPeriodUs
      : static_cast<uint32_t>(now_us - last_control_us);
  last_control_us = now_us;

  int32_t requested_effort_milli = 0;
  if (gateway_mode == GatewayMode::ENABLED) {
    requested_effort_milli = timed_test.requestedEffortMilli();
  }
  const int64_t desired_user_ua =
      static_cast<int64_t>(requested_effort_milli) *
      static_cast<int64_t>(iq_limit_ma);
  const int64_t desired_internal_ua = command_sign * desired_user_ua;
  applied_iq_internal_ua = gateway_runtime::slewTowardUa(
      applied_iq_internal_ua, desired_internal_ua, slew_ma_s, dt_us);
  const int64_t absolute_limit_ua = static_cast<int64_t>(kMaxIqMa) * 1000LL;
  if (applied_iq_internal_ua > absolute_limit_ua) {
    applied_iq_internal_ua = absolute_limit_ua;
  } else if (applied_iq_internal_ua < -absolute_limit_ua) {
    applied_iq_internal_ua = -absolute_limit_ua;
  }

  uint8_t payload[binary_link::kControlPayloadSize]{};
  Encoder encoder(payload, sizeof(payload));
  const int32_t target_ma = gateway_runtime::roundUaToMa(applied_iq_internal_ua);
  encoder.putI16(static_cast<int16_t>(constrain(target_ma, -kMaxIqMa, kMaxIqMa)));
  encoder.putU16(0);
  ++control_sequence;
  if (control_sequence == 0) ++control_sequence;
  if (sendBinary(MessageType::CONTROL_CMD, control_sequence, payload,
                 static_cast<uint8_t>(encoder.size()),
                 binary_link::kControlFlagActive)) {
    ++control_frames_sent;
    if (gateway_mode == GatewayMode::ENABLED && timed_test.active()) {
      if (test_start_event_pending) {
        test_start_event_pending = false;
        char detail[160]{};
        snprintf(detail, sizeof(detail),
                 "EFFORT_MILLI_%ld_HOLD_MS_%lu_IQ_LIMIT_MA_%ld_SLEW_MA_S_%ld",
                 static_cast<long>(timed_test.effortMilli()),
                 static_cast<unsigned long>(timed_test.holdMs()),
                 static_cast<long>(iq_limit_ma),
                 static_cast<long>(slew_ma_s));
        sendUsbEvent("INFO", "TEST_STARTED", detail);
      }
      emitTestEvent(timed_test.update(
          millis(), applied_iq_internal_ua, desired_internal_ua));
    }
  }
}

void linkServiceStep() {
  pollLink();
  serviceStopMailbox();
  servicePcTimeout();
  serviceMksLinkTimeout();
  serviceControlStream();
  servicePendingTransaction();
  servicePriorityStop();
  servicePcCommandQueue();
  serviceTestCaptureFinishTimeout();
  pollLink();
}

#if defined(ARDUINO_UNO_Q) && !defined(GATEWAY_HOST_TEST)
void linkTask(void*, void*, void*) {
  for (;;) {
    linkServiceStep();
    k_usleep(500);
  }
}
#endif

}  // namespace

void setup() {
  Serial.begin(kUsbBaud);
  GATEWAY_LINK_SERIAL.begin(kLinkBaud);
  delay(250);
  updateSharedPcKeepalive();
  printGatewayHello();
  printGatewayStatus();
  printGatewayLinkDiagnostics();
#if defined(ARDUINO_UNO_Q) && !defined(GATEWAY_HOST_TEST)
  link_task_id = k_thread_create(
      &link_task_data, link_task_stack,
      K_THREAD_STACK_SIZEOF(link_task_stack), linkTask,
      nullptr, nullptr, nullptr, kLinkTaskPriority, 0, K_NO_WAIT);
  if (link_task_id == nullptr) {
    sendUsbEvent("FAULT", "LINK_TASK_CREATE_FAILED", "MOTOR_REMAINS_DISABLED");
  }
#endif
}

void loop() {
  // Bound both USB directions per pass. There is deliberately no delay and
  // no queue-draining loop here. The UNO Q MKS/control path runs separately.
  pollUsb();
  serviceUsbOutput();
#if !defined(ARDUINO_UNO_Q) || defined(GATEWAY_HOST_TEST)
  // Host tests and optional UNO R4 builds use a cooperative fallback.
  linkServiceStep();
#endif
}

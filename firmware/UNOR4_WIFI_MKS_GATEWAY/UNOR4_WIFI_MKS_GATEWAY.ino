#include <Arduino.h>
#include "BinaryLinkProtocol.h"
#include "PcAsciiProtocol.h"
#include "PcBinaryProtocol.h"
#include "StandaloneTestController.h"
#include "MksMotorBackend.h"
#include "CableForceSensor.h"
#include "KneeImuSensor.h"

/*
  Arduino UNO R4 WiFi gateway for the standalone PC GUI.

  PC <-> gateway:
    USB Serial carries newline-delimited ASCII commands/events plus compact
    binary telemetry frames.

  Gateway <-> MKS:
    Serial1 on D1/TX and D0/RX carries compact COBS+CRC16 binary frames.

  Ownership:
    - StandaloneTestController owns the existing ramp/hold/ramp-down profile.
    - MksMotorBackend owns the single normalized effort input and current shaping.
    - Gateway transport owns PC session, acknowledgements and safety timeout.
    - MKS owns SimpleFOC, current control, encoder and hardware output.
    - Runtime CONTROL_CMD is sent at 100 Hz and doubles as the MKS heartbeat.
*/

#if !defined(ARDUINO_UNOR4_WIFI) && !defined(GATEWAY_HOST_TEST)
  #error "This gateway firmware supports Arduino UNO R4 WiFi only"
#endif

#define GATEWAY_LINK_SERIAL Serial1
constexpr const char* kGatewayBoardName = "UNO_R4_WIFI";
constexpr const char* kGatewayLinkName = "SERIAL1_D1_TX_D0_RX";
constexpr int32_t kGatewayCoreRxBuffer = 512;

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
constexpr uint16_t kFixedAlignmentVoltageMv = 2000;
constexpr uint32_t kFixedFocPeriodUs = 250;
constexpr uint16_t kFixedTelemetryMs = 10;
constexpr uint8_t kFixedModulation = 1;  // SpaceVectorPWM
constexpr int8_t kFixedMotorPolarity = 1;
constexpr int8_t kFixedDisplayVelocitySign = 1;
constexpr uint32_t kPcTimeoutMs = 3500;
constexpr uint32_t kMksLinkTimeoutMs = 500;
constexpr uint32_t kTransactionRetryMs = 350;
constexpr uint32_t kEnableRetryMs = 1000;
constexpr uint8_t kTransactionMaxAttempts = 3;
constexpr uint32_t kInitRequestRetryMs = 1000;
constexpr uint32_t kInitConfirmationTimeoutMs = 60000;
constexpr uint32_t kPriorityStopRetryMs = 100;
constexpr uint8_t kPriorityStopMaxAttempts = 5;
constexpr uint32_t kMinTestDurationMs = 200;
constexpr uint32_t kMaxTestDurationMs = 60000;
constexpr size_t kUsbCriticalQueueDepth = 8;
constexpr size_t kUsbTxCapacity = pc_ascii::kLineCapacity;
constexpr size_t kTelemetryQueueDepth = 8;
constexpr uint32_t kTestStreamZeroWaitMs = 250;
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
  int32_t mode = 0;
  int32_t effort_milli = 0;
  int32_t max_effort_milli = 0;
  int32_t step_milli = 0;
  int32_t amplitude_milli = 0;
  int32_t offset_milli = 0;
  uint32_t frequency_millihz = 0;
  uint32_t duration_ms = 0;
  uint32_t zero_ms = 0;
  uint32_t pulse_count = 0;
  int32_t iq_limit_ma = 0;
  int32_t slew_ma_s = 0;
  int32_t bypass_slew = 0;
  int32_t command_sign = 0;
  bool has_id = false;
  bool has_name = false;
};

struct PendingTransaction {
  bool active = false;
  uint16_t sequence = 0;
  uint32_t pc_id = 0;
  MessageType request_type = MessageType::SYNC_REQ;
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
  uint8_t bytes[kUsbTxCapacity]{};
  uint16_t length = 0;
  uint16_t offset = 0;
  bool protocol_frame = false;
};

struct __attribute__((packed)) TelemetrySample {
  uint16_t mks_sequence = 0;
  uint32_t timestamp_ms = 0;
  int16_t target_ma = 0;
  int16_t iq_ma = 0;
  int16_t id_ma = 0;
  int32_t velocity_mrad_s = 0;
  int16_t effort_milli = 0;
  uint16_t thread_force_raw_adc = 0;
  int32_t thread_force_mN = 0;
  uint8_t fault = 0;
  uint16_t last_control_sequence = 0;
  uint8_t imu_status = 0;
  int16_t thigh_gx_raw = 0;
  int16_t thigh_gy_raw = 0;
  int16_t thigh_gz_raw = 0;
  int16_t thigh_ax_raw = 0;
  int16_t thigh_ay_raw = 0;
  int16_t thigh_az_raw = 0;
  int16_t shank_gx_raw = 0;
  int16_t shank_gy_raw = 0;
  int16_t shank_gz_raw = 0;
  int16_t shank_ax_raw = 0;
  int16_t shank_ay_raw = 0;
  int16_t shank_az_raw = 0;
  int32_t knee_angle_mdeg = 0;
  int32_t knee_speed_mdeg_s = 0;
};

static_assert(sizeof(TelemetrySample) == 60, "Unexpected telemetry sample size");

// Latest motor-side feedback is cached independently from the characterization
// sampler. Characterization timing is owned by the UNO R4 at 100 Hz, so force
// and effort recording does not disappear if an MKS telemetry packet is late.
struct LatestMksTelemetry {
  bool valid = false;
  uint16_t sequence = 0;
  uint32_t timestamp_ms = 0;
  int16_t target_ma = 0;
  int16_t iq_ma = 0;
  int16_t id_ma = 0;
  int32_t velocity_mrad_s = 0;
  uint8_t fault = 0;
  uint16_t last_control_sequence = 0;
  uint32_t received_ms = 0;
};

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

TelemetrySample telemetry_queue[kTelemetryQueueDepth];
size_t telemetry_head = 0;
size_t telemetry_tail = 0;
size_t telemetry_count = 0;
bool test_stream_active = false;
bool test_stream_finish_pending = false;
bool test_data_end_pending = false;
bool pc_link_diagnostics_pending = false;
uint32_t test_stream_finish_deadline_ms = 0;
uint32_t test_stream_samples = 0;
uint32_t test_stream_drops = 0;
uint32_t next_test_sample_ms = 0;
LatestMksTelemetry latest_mks_telemetry;

UsbCommand pc_command_queue[kPcCommandQueueDepth];
size_t pc_command_head = 0;
size_t pc_command_tail = 0;
size_t pc_command_count = 0;
StopMailbox stop_mailbox;
uint32_t shared_pc_keepalive_ms = 0;

uint16_t next_sequence = 1;
uint16_t control_sequence = 1;

bool mks_initialized = false;
bool mks_enabled = false;
GatewayMode gateway_mode = GatewayMode::SAFE_IDLE;
RuntimeState mks_state = RuntimeState::PREINIT;
FaultCode mks_fault = FaultCode::NONE;

standalone_test::StandaloneTestController standalone_test_controller;
mks_backend::MksMotorBackend motor_backend;
uint32_t configured_telemetry_ms = kFixedTelemetryMs;
uint32_t last_control_us = 0;
uint32_t next_control_us = 0;
uint32_t last_control_frame_us = 0;
uint32_t last_mks_packet_ms = 0;
bool mks_packet_seen = false;
bool test_start_event_pending = false;
bool test_bypass_slew = false;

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

void lockShared() {}
void unlockShared() {}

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
    case MessageType::SYNC_REQ: return "RESET_SESSION";
    case MessageType::CONFIG_INIT_REQ: return "CONFIG_INIT";
    case MessageType::INIT_FOC_REQ: return "INIT_FOC";
    case MessageType::APPLY_PI_REQ: return "APPLY_PI";
    case MessageType::ENABLE_REQ: return "ENABLE";
    case MessageType::STOP_REQ: return "STOP";
    case MessageType::RESET_FAULT_REQ: return "RESET_FAULT";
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
  telemetry_head = 0;
  telemetry_tail = 0;
  telemetry_count = 0;
}

uint16_t nextPcAsciiSequence() {
  ++pc_ascii_sequence;
  if (pc_ascii_sequence == 0) ++pc_ascii_sequence;
  return pc_ascii_sequence;
}

void sendUsbEvent(const char* level, const char* name, const char* detail);
void requestLinkDiagnosticsAtTestEnd();

void resetTestStream() {
  clearUsbTelemetryQueue();
  test_stream_active = true;
  test_stream_finish_pending = false;
  test_data_end_pending = false;
  test_stream_finish_deadline_ms = 0;
  test_stream_samples = 0;
  test_stream_drops = 0;
  next_test_sample_ms = millis();
}

void queueTestDataEndEvent() {
  if (!test_data_end_pending) return;
  test_data_end_pending = false;

  char detail[96]{};
  snprintf(detail, sizeof(detail), "COUNT_%lu_DROPPED_%lu",
           static_cast<unsigned long>(test_stream_samples),
           static_cast<unsigned long>(test_stream_drops));
  sendUsbEvent(test_stream_drops == 0 ? "INFO" : "WARN",
               "TEST_DATA_END", detail);
}

void finishTestStream() {
  test_stream_active = false;
  test_stream_finish_pending = false;
  test_stream_finish_deadline_ms = 0;
  test_data_end_pending = true;
  requestLinkDiagnosticsAtTestEnd();
  if (telemetry_count == 0 && usb_tx_state.length == 0) {
    queueTestDataEndEvent();
  }
}

void requestTestStreamFinish() {
  if (!test_stream_active) return;
  test_stream_finish_pending = true;
  test_stream_finish_deadline_ms = millis() + kTestStreamZeroWaitMs;
}

void serviceTestStreamFinishTimeout() {
  if (!test_stream_active || !test_stream_finish_pending) return;
  if (static_cast<int32_t>(millis() - test_stream_finish_deadline_ms) < 0) return;
  sendUsbEvent("WARN", "TEST_STREAM_ZERO_TIMEOUT",
               "STREAM_ENDED_WITHOUT_CONFIRMED_ZERO_SAMPLE");
  finishTestStream();
}

bool enqueueTelemetrySample(const TelemetrySample& sample) {
  if (!test_stream_active) return false;
  if (telemetry_count >= kTelemetryQueueDepth) {
    telemetry_head = (telemetry_head + 1u) % kTelemetryQueueDepth;
    --telemetry_count;
    ++test_stream_drops;
    ++usb_ascii_frames_dropped;
  }
  telemetry_queue[telemetry_tail] = sample;
  telemetry_tail = (telemetry_tail + 1u) % kTelemetryQueueDepth;
  ++telemetry_count;
  ++test_stream_samples;
  return true;
}

bool takeTelemetrySample(TelemetrySample& sample) {
  if (telemetry_count == 0) return false;
  sample = telemetry_queue[telemetry_head];
  telemetry_head = (telemetry_head + 1u) % kTelemetryQueueDepth;
  --telemetry_count;
  return true;
}

bool encodeTelemetryFrame() {
  TelemetrySample sample;
  if (!takeTelemetrySample(sample)) return false;

  uint8_t payload[pc_binary::kTelemetryPayloadSize]{};
  Encoder encoder(payload, sizeof(payload));
  encoder.putU16(sample.mks_sequence);
  encoder.putU32(sample.timestamp_ms);
  encoder.putI16(sample.target_ma);
  encoder.putI16(sample.iq_ma);
  encoder.putI16(sample.id_ma);
  encoder.putI32(sample.velocity_mrad_s);
  encoder.putI16(sample.effort_milli);
  encoder.putU16(sample.thread_force_raw_adc);
  encoder.putI32(sample.thread_force_mN);
  encoder.putU8(sample.fault);
  encoder.putU16(sample.last_control_sequence);
  encoder.putU8(sample.imu_status);
  encoder.putI16(sample.thigh_gx_raw);
  encoder.putI16(sample.thigh_gy_raw);
  encoder.putI16(sample.thigh_gz_raw);
  encoder.putI16(sample.thigh_ax_raw);
  encoder.putI16(sample.thigh_ay_raw);
  encoder.putI16(sample.thigh_az_raw);
  encoder.putI16(sample.shank_gx_raw);
  encoder.putI16(sample.shank_gy_raw);
  encoder.putI16(sample.shank_gz_raw);
  encoder.putI16(sample.shank_ax_raw);
  encoder.putI16(sample.shank_ay_raw);
  encoder.putI16(sample.shank_az_raw);
  encoder.putI32(sample.knee_angle_mdeg);
  encoder.putI32(sample.knee_speed_mdeg_s);
  if (!encoder.ok()) {
    ++usb_ascii_frames_dropped;
    return false;
  }

  const uint16_t frame_sequence = nextPcAsciiSequence();
  const size_t length = pc_binary::encodeFrame(
      pc_binary::FrameType::TELEMETRY, frame_sequence, payload,
      static_cast<uint8_t>(encoder.size()), usb_tx_state.bytes,
      sizeof(usb_tx_state.bytes));
  if (length == 0) {
    ++usb_ascii_frames_dropped;
    return false;
  }
  usb_tx_state.length = static_cast<uint16_t>(length);
  usb_tx_state.offset = 0;
  usb_tx_state.protocol_frame = true;
  ++usb_ascii_frames_produced;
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

  if (encodeTelemetryFrame()) return true;
  return encodeLinkDiagnosticsFrame();
}

void serviceUsbOutput() {
  // One small record per pass. Motor-link service runs before and after USB.
  if (!loadNextUsbRecord()) return;
  const size_t remaining = usb_tx_state.length - usb_tx_state.offset;
  const size_t written = Serial.write(usb_tx_state.bytes + usb_tx_state.offset,
                                      remaining);
  if (written == 0) return;
  usb_tx_state.offset = static_cast<uint16_t>(usb_tx_state.offset + written);
  if (usb_tx_state.offset < usb_tx_state.length) return;
  if (usb_tx_state.protocol_frame) ++usb_ascii_frames_sent;
  const bool completed_protocol_frame = usb_tx_state.protocol_frame;
  usb_tx_state = UsbTxState{};

  if (completed_protocol_frame && test_data_end_pending &&
      telemetry_count == 0) {
    queueTestDataEndEvent();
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
  const int32_t applied_ma = motor_backend.targetMilliamp();
  char line[pc_ascii::kLineCapacity]{};
  snprintf(line, sizeof(line),
           "GATEWAY_STATUS,state=%s,mks_state=%s,initialized=%d,motor_enabled=%d,"
           "fault=%s,test_active=%d,test_phase=%s,iq_applied_internal_ma=%ld,"
           "pc_age_ms=%lu,pending=%d,init_started=%d,imu_thigh_configured=%d,"
           "imu_shank_configured=%d",
           gatewayModeName(gateway_mode), stateName(mks_state),
           mks_initialized ? 1 : 0, mks_enabled ? 1 : 0, faultName(mks_fault),
           standalone_test_controller.active() ? 1 : 0,
           standalone_test::phaseName(standalone_test_controller.phase()),
           static_cast<long>(applied_ma),
           static_cast<unsigned long>(modeSendsControl(gateway_mode)
               ? millis() - keepalive_ms : 0),
           pending.active ? 1 : 0, pending.init_started ? 1 : 0,
           knee_imu_sensor::thighConfigured() ? 1 : 0,
           knee_imu_sensor::shankConfigured() ? 1 : 0);
  enqueueUsb(line, true);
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

void requestLinkDiagnosticsAtTestEnd() {
  const uint16_t sequence = allocateSequence();
  sendBinary(MessageType::LINK_DIAGNOSTICS_REQ, sequence, nullptr, 0);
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
  if (test_stream_active) finishTestStream();
  standalone_test_controller.reset();
  test_start_event_pending = false;
  test_bypass_slew = false;
  motor_backend.resetTarget();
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
  pc_link_diagnostics_pending = false;
  usb_tx_state = UsbTxState{};

  usb_critical_head = 0;
  usb_critical_tail = 0;
  usb_critical_count = 0;
  pc_command_head = 0;
  pc_command_tail = 0;
  pc_command_count = 0;
  stop_mailbox = StopMailbox{};
  shared_pc_keepalive_ms = millis();
  clearUsbTelemetryQueue();
  test_stream_active = false;
  test_stream_finish_pending = false;
  test_data_end_pending = false;
  test_stream_finish_deadline_ms = 0;
  test_stream_samples = 0;
  test_stream_drops = 0;
  next_test_sample_ms = 0;
  latest_mks_telemetry = LatestMksTelemetry{};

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
    else if (strcmp(key, "mode") == 0) pc_ascii::parseSigned32(value, out.mode);
    else if (strcmp(key, "effort_milli") == 0) pc_ascii::parseSigned32(value, out.effort_milli);
    else if (strcmp(key, "max_effort_milli") == 0) pc_ascii::parseSigned32(value, out.max_effort_milli);
    else if (strcmp(key, "step_milli") == 0) pc_ascii::parseSigned32(value, out.step_milli);
    else if (strcmp(key, "amplitude_milli") == 0) pc_ascii::parseSigned32(value, out.amplitude_milli);
    else if (strcmp(key, "offset_milli") == 0) pc_ascii::parseSigned32(value, out.offset_milli);
    else if (strcmp(key, "frequency_millihz") == 0) pc_ascii::parseUnsigned32(value, out.frequency_millihz);
    else if (strcmp(key, "duration_ms") == 0) pc_ascii::parseUnsigned32(value, out.duration_ms);
    else if (strcmp(key, "zero_ms") == 0) pc_ascii::parseUnsigned32(value, out.zero_ms);
    else if (strcmp(key, "pulse_count") == 0) pc_ascii::parseUnsigned32(value, out.pulse_count);
    else if (strcmp(key, "iq_limit_ma") == 0) pc_ascii::parseSigned32(value, out.iq_limit_ma);
    else if (strcmp(key, "slew_ma_s") == 0) pc_ascii::parseSigned32(value, out.slew_ma_s);
    else if (strcmp(key, "bypass_slew") == 0) pc_ascii::parseSigned32(value, out.bypass_slew);
    else if (strcmp(key, "command_sign") == 0) pc_ascii::parseSigned32(value, out.command_sign);
  }
  return out.has_id && out.has_name;
}

bool encodeConfig(const UsbCommand& cmd, uint8_t* payload, uint8_t& length) {
  if (cmd.voltage_limit_mv > 65535) return false;
  Encoder e(payload, binary_link::kMaxPayloadSize);
  e.putU16(static_cast<uint16_t>(cmd.voltage_limit_mv));
  e.putU16(kFixedAlignmentVoltageMv);
  e.putU32(kFixedFocPeriodUs);
  e.putU16(kFixedTelemetryMs);
  e.putI32(cmd.p_q_milli);
  e.putI32(cmd.i_q_milli);
  e.putU32(cmd.tf_q_us);
  e.putI32(cmd.p_d_milli);
  e.putI32(cmd.i_d_milli);
  e.putU32(cmd.tf_d_us);
  e.putU8(kFixedModulation);
  e.putI8(kFixedDisplayVelocitySign);
  length = static_cast<uint8_t>(e.size());
  return e.ok() && length == binary_link::kConfigInitPayloadSize;
}

bool encodePI(const UsbCommand& cmd, uint8_t* payload, uint8_t& length) {
  Encoder e(payload, binary_link::kMaxPayloadSize);
  e.putI32(cmd.p_q_milli);
  e.putI32(cmd.i_q_milli);
  e.putU32(cmd.tf_q_us);
  e.putI32(cmd.p_d_milli);
  e.putI32(cmd.i_d_milli);
  e.putU32(cmd.tf_d_us);
  length = static_cast<uint8_t>(e.size());
  return e.ok() && length == binary_link::kPiPayloadSize;
}

bool encodeEnable(const UsbCommand& cmd, uint8_t* payload, uint8_t& length) {
  if (cmd.iq_limit_ma < -32768 || cmd.iq_limit_ma > 32767) return false;
  Encoder e(payload, binary_link::kMaxPayloadSize);
  e.putI16(static_cast<int16_t>(cmd.iq_limit_ma));
  e.putI8(kFixedMotorPolarity);
  e.putI8(kFixedDisplayVelocitySign);
  e.putU16(kFixedTelemetryMs);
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
  const bool test_was_active = standalone_test_controller.active();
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
    startTransaction(cmd.id, MessageType::SYNC_REQ);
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
    configured_telemetry_ms = kFixedTelemetryMs;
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
    uint8_t payload[binary_link::kMaxPayloadSize]{};
    uint8_t length = 0;
    if (!encodeEnable(cmd, payload, length)) {
      sendUsbNack(cmd.id, cmd.name, "INVALID_ENABLE_ENCODING");
      return;
    }
    motor_backend.configure(
        cmd.iq_limit_ma, cmd.slew_ma_s, kFixedMotorPolarity);
    configured_telemetry_ms = kFixedTelemetryMs;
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
    if (standalone_test_controller.active()) {
      sendUsbNack(cmd.id, cmd.name, "TEST_ALREADY_ACTIVE");
      return;
    }
    if (cmd.mode < 0 || cmd.mode > 3) {
      sendUsbNack(cmd.id, cmd.name, "TEST_MODE_RANGE");
      return;
    }

    if (cmd.bypass_slew < 0 || cmd.bypass_slew > 1) {
      sendUsbNack(cmd.id, cmd.name, "BYPASS_SLEW_RANGE");
      return;
    }

    const standalone_test::TestMode mode =
        static_cast<standalone_test::TestMode>(cmd.mode);
    switch (mode) {
      case standalone_test::TestMode::LEGACY:
        if (cmd.effort_milli < -1000 || cmd.effort_milli > 1000) {
          sendUsbNack(cmd.id, cmd.name, "EFFORT_RANGE");
          return;
        }
        if (cmd.duration_ms < kMinTestDurationMs ||
            cmd.duration_ms > kMaxTestDurationMs) {
          sendUsbNack(cmd.id, cmd.name, "DURATION_RANGE");
          return;
        }
        break;

      case standalone_test::TestMode::PULSE:
        if (cmd.effort_milli < -1000 || cmd.effort_milli > 1000) {
          sendUsbNack(cmd.id, cmd.name, "EFFORT_RANGE");
          return;
        }
        if (cmd.duration_ms < 10 || cmd.duration_ms > kMaxTestDurationMs ||
            cmd.zero_ms > kMaxTestDurationMs) {
          sendUsbNack(cmd.id, cmd.name, "PULSE_DURATION_RANGE");
          return;
        }
        if (cmd.pulse_count < 1 || cmd.pulse_count > 1000) {
          sendUsbNack(cmd.id, cmd.name, "PULSE_COUNT_RANGE");
          return;
        }
        break;

      case standalone_test::TestMode::STAIRCASE:
        if (cmd.max_effort_milli < -1000 || cmd.max_effort_milli > 1000) {
          sendUsbNack(cmd.id, cmd.name, "MAX_EFFORT_RANGE");
          return;
        }
        if (cmd.step_milli < 1 || cmd.step_milli > 1000) {
          sendUsbNack(cmd.id, cmd.name, "STEP_RANGE");
          return;
        }
        if (cmd.duration_ms < 10 || cmd.duration_ms > kMaxTestDurationMs) {
          sendUsbNack(cmd.id, cmd.name, "STEP_DURATION_RANGE");
          return;
        }
        break;

      case standalone_test::TestMode::SINE:
        if (cmd.amplitude_milli < 0 || cmd.amplitude_milli > 1000 ||
            cmd.offset_milli < -1000 || cmd.offset_milli > 1000 ||
            (cmd.offset_milli < 0 ? -cmd.offset_milli : cmd.offset_milli) +
                    cmd.amplitude_milli >
                1000) {
          sendUsbNack(cmd.id, cmd.name, "SINE_EFFORT_RANGE");
          return;
        }
        if (cmd.frequency_millihz < 10 || cmd.frequency_millihz > 20000) {
          sendUsbNack(cmd.id, cmd.name, "SINE_FREQUENCY_RANGE");
          return;
        }
        if (cmd.duration_ms < kMinTestDurationMs ||
            cmd.duration_ms > kMaxTestDurationMs) {
          sendUsbNack(cmd.id, cmd.name, "DURATION_RANGE");
          return;
        }
        break;
    }

    if (test_stream_active || test_data_end_pending || telemetry_count != 0) {
      sendUsbNack(cmd.id, cmd.name, "PREVIOUS_TEST_DATA_PENDING");
      return;
    }

    motor_backend.configureProfile(cmd.iq_limit_ma, cmd.slew_ma_s);
    const uint32_t now_ms = millis();
    bool started = false;
    switch (mode) {
      case standalone_test::TestMode::LEGACY:
        started = standalone_test_controller.startLegacy(
            standalone_test::effortFromMilli(cmd.effort_milli),
            cmd.duration_ms, now_ms);
        break;
      case standalone_test::TestMode::PULSE:
        started = standalone_test_controller.startPulse(
            standalone_test::effortFromMilli(cmd.effort_milli),
            cmd.duration_ms, cmd.zero_ms, cmd.pulse_count, now_ms);
        break;
      case standalone_test::TestMode::STAIRCASE:
        started = standalone_test_controller.startStaircase(
            standalone_test::effortFromMilli(cmd.max_effort_milli),
            standalone_test::effortFromMilli(cmd.step_milli),
            cmd.duration_ms, now_ms);
        break;
      case standalone_test::TestMode::SINE:
        started = standalone_test_controller.startSine(
            standalone_test::effortFromMilli(cmd.amplitude_milli),
            cmd.frequency_millihz, cmd.duration_ms,
            standalone_test::effortFromMilli(cmd.offset_milli), now_ms);
        break;
    }
    if (!started) {
      sendUsbNack(cmd.id, cmd.name, "TEST_START_REJECTED");
      return;
    }

    test_bypass_slew = cmd.bypass_slew != 0;
    resetTestStream();
    test_start_event_pending = true;
    updateSharedPcKeepalive();
    sendUsbAck(cmd.id, cmd.name, "TEST_ACCEPTED");
    sendUsbEvent("INFO", "TEST_DATA_BEGIN", "LIVE_STREAM_R4");
    return;
  }

  if (strcmp(cmd.name, "ABORT_TEST") == 0 ||
      strcmp(cmd.name, "SET_ZERO") == 0) {
    if (gateway_mode != GatewayMode::ENABLED || !mks_enabled) {
      sendUsbNack(cmd.id, cmd.name, "ENABLE_FIRST");
      return;
    }
    const bool active = standalone_test_controller.abort(millis());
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

  if (pending.request_type == MessageType::ENABLE_REQ) {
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

void handleSync(const Packet& packet) {
  if (!pending.active || pending.request_type != MessageType::SYNC_REQ ||
      packet.sequence != pending.sequence) return;
  Decoder d(packet.payload, packet.payload_length);
  uint8_t board_id = 0;
  uint8_t protocol = 0;
  uint8_t max_wire = 0;
  uint8_t capabilities = 0;
  uint8_t initialized = 0;
  uint8_t enabled = 0;
  uint8_t state_raw = 0;
  uint8_t fault_raw = 0;
  if (!d.getU8(board_id) || !d.getU8(protocol) || !d.getU8(max_wire) ||
      !d.getU8(capabilities) || !d.getU8(initialized) || !d.getU8(enabled) ||
      !d.getU8(state_raw) || !d.getU8(fault_raw) || !d.finished()) return;
  (void)board_id;
  (void)capabilities;
  (void)initialized;
  if (protocol != binary_link::kProtocolVersion ||
      max_wire > binary_link::kMaxWireFrameSize || enabled != 0) {
    sendUsbNack(pending.pc_id, "RESET_SESSION",
                protocol != binary_link::kProtocolVersion ||
                        max_wire > binary_link::kMaxWireFrameSize
                    ? "PROTOCOL_MISMATCH"
                    : "MKS_NOT_SAFE");
    completePending();
    return;
  }
  mks_state = static_cast<RuntimeState>(state_raw);
  mks_fault = static_cast<FaultCode>(fault_raw);
  enterSafeIdle();
  mks_fault = FaultCode::NONE;
  printGatewayHello();
  sendUsbAck(pending.pc_id, "RESET_SESSION", "SYNCED_MKS_SAFE");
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

void enqueuePcLinkDiagnostics() {
  // Keep only the latest diagnostics snapshot. There is nothing to queue.
  pc_link_diagnostics_pending = latest_mks_link_diagnostics.valid;
}

void handleTelemetry(const Packet& packet) {
  Decoder d(packet.payload, packet.payload_length);
  uint32_t t_ms = 0;
  int16_t target_ma = 0, iq_ma = 0, id_ma = 0;
  int32_t velocity_mrad_s = 0;
  uint8_t fault_raw = 0;
  uint16_t last_control_sequence_received = 0;
  if (!d.getU32(t_ms) || !d.getI16(target_ma) || !d.getI16(iq_ma) ||
      !d.getI16(id_ma) || !d.getI32(velocity_mrad_s) || !d.getU8(fault_raw) ||
      !d.getU16(last_control_sequence_received) || !d.finished()) return;

  if (mks_telemetry_sequence_seen) {
    const uint16_t expected = static_cast<uint16_t>(last_mks_telemetry_sequence + 1u);
    const uint16_t gap = static_cast<uint16_t>(packet.sequence - expected);
    if (gap > 0 && gap < 0x8000u) mks_telemetry_sequence_gaps += gap;
  }
  last_mks_telemetry_sequence = packet.sequence;
  mks_telemetry_sequence_seen = true;

  latest_mks_telemetry.valid = true;
  latest_mks_telemetry.sequence = packet.sequence;
  latest_mks_telemetry.timestamp_ms = t_ms;
  latest_mks_telemetry.target_ma = target_ma;
  latest_mks_telemetry.iq_ma = iq_ma;
  latest_mks_telemetry.id_ma = id_ma;
  latest_mks_telemetry.velocity_mrad_s = velocity_mrad_s;
  latest_mks_telemetry.fault = fault_raw;
  latest_mks_telemetry.last_control_sequence = last_control_sequence_received;
  latest_mks_telemetry.received_ms = millis();

  mks_fault = static_cast<FaultCode>(fault_raw);
  if (mks_fault != FaultCode::NONE) enterFault(mks_fault);
}

// Characterization samples are generated by the UNO R4 clock at the fixed
// 100 Hz test rate. The input command and force sensor are therefore always
// recorded on the same timeline. MKS current/velocity values are the latest
// feedback received from the motor board and remain diagnostic fields.
void serviceCharacterizationTelemetry() {
  if (!test_stream_active) return;

  const uint32_t now_ms = millis();
  if (next_test_sample_ms == 0) next_test_sample_ms = now_ms;
  if (static_cast<int32_t>(now_ms - next_test_sample_ms) < 0) return;

  next_test_sample_ms += kFixedTelemetryMs;
  if (static_cast<uint32_t>(now_ms - next_test_sample_ms) >
      5u * kFixedTelemetryMs) {
    next_test_sample_ms = now_ms + kFixedTelemetryMs;
  }

  TelemetrySample sample{};
  sample.mks_sequence = latest_mks_telemetry.valid
      ? latest_mks_telemetry.sequence : 0;
  sample.timestamp_ms = now_ms;

  const int32_t target_ma = motor_backend.targetMilliamp();
  sample.target_ma = static_cast<int16_t>(constrain(
      target_ma, static_cast<int32_t>(-32768), static_cast<int32_t>(32767)));
  if (latest_mks_telemetry.valid) {
    sample.iq_ma = latest_mks_telemetry.iq_ma;
    sample.id_ma = latest_mks_telemetry.id_ma;
    sample.velocity_mrad_s = latest_mks_telemetry.velocity_mrad_s;
    sample.fault = latest_mks_telemetry.fault;
    sample.last_control_sequence = latest_mks_telemetry.last_control_sequence;
  } else {
    sample.fault = static_cast<uint8_t>(mks_fault);
  }

  const int32_t iq_limit_ma = motor_backend.iqLimitMa();
  int32_t effort_milli = 0;
  if (iq_limit_ma != 0) {
    effort_milli = target_ma * 1000L / iq_limit_ma;
    effort_milli = constrain(effort_milli, static_cast<int32_t>(-1000),
                             static_cast<int32_t>(1000));
  }
  sample.effort_milli = static_cast<int16_t>(effort_milli);

  const cable_force_sensor::Reading force = cable_force_sensor::read();
  sample.thread_force_raw_adc = force.raw_adc;
  sample.thread_force_mN = force.valid
      ? cable_force_sensor::forceToMilliNewton(force.force_N)
      : 0;

  const knee_imu_sensor::Sample imu = knee_imu_sensor::read(micros());
  sample.imu_status = imu.status;
  sample.thigh_gx_raw = imu.thigh.gx_raw;
  sample.thigh_gy_raw = imu.thigh.gy_raw;
  sample.thigh_gz_raw = imu.thigh.gz_raw;
  sample.thigh_ax_raw = imu.thigh.ax_raw;
  sample.thigh_ay_raw = imu.thigh.ay_raw;
  sample.thigh_az_raw = imu.thigh.az_raw;
  sample.shank_gx_raw = imu.shank.gx_raw;
  sample.shank_gy_raw = imu.shank.gy_raw;
  sample.shank_gz_raw = imu.shank.gz_raw;
  sample.shank_ax_raw = imu.shank.ax_raw;
  sample.shank_ay_raw = imu.shank.ay_raw;
  sample.shank_az_raw = imu.shank.az_raw;
  if ((imu.status & knee_imu_sensor::kStatusKneeAngleValid) != 0) {
    sample.knee_angle_mdeg = knee_imu_sensor::milliDegrees(imu.knee_angle_deg);
    sample.knee_speed_mdeg_s = knee_imu_sensor::milliDegrees(imu.knee_speed_deg_s);
  }

  if (!enqueueTelemetrySample(sample)) return;
  if (test_stream_finish_pending && target_ma == 0) finishTestStream();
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
    case MessageType::SYNC_RESP: handleSync(packet); break;
    case MessageType::ACK: handleAck(packet, false); break;
    case MessageType::NACK: handleAck(packet, true); break;
    case MessageType::INIT_STARTED: handleInitStarted(packet); break;
    case MessageType::INIT_PROGRESS: handleInitProgress(packet); break;
    case MessageType::INIT_RESULT: handleInitResult(packet); break;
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

void emitTestEvent(standalone_test::TestEvent event) {
  switch (event) {
    case standalone_test::TestEvent::HOLD_STARTED:
      sendUsbEvent("INFO", "TEST_HOLD_STARTED", "TARGET_REACHED");
      break;
    case standalone_test::TestEvent::RAMP_DOWN_STARTED:
      sendUsbEvent("INFO", "TEST_RAMP_DOWN_STARTED", "HOLD_COMPLETE");
      break;
    case standalone_test::TestEvent::COMPLETE:
      sendUsbEvent("INFO", "TEST_COMPLETE", "TARGET_ZERO");
      requestTestStreamFinish();
      break;
    case standalone_test::TestEvent::ABORTED:
      sendUsbEvent("WARN", "TEST_ABORTED", "TARGET_ZERO");
      requestTestStreamFinish();
      break;
    case standalone_test::TestEvent::STABILIZATION_STARTED:
      sendUsbEvent("INFO", "TEST_STABILIZATION_STARTED", "OFFSET_REACHED_2S");
      break;
    case standalone_test::TestEvent::SINE_STARTED:
      sendUsbEvent("INFO", "TEST_SINE_STARTED", "STABILIZATION_COMPLETE");
      break;
    case standalone_test::TestEvent::RETURN_TO_ZERO_STARTED:
      sendUsbEvent("INFO", "TEST_RAMP_DOWN_STARTED", "PROFILE_COMPLETE");
      break;
    case standalone_test::TestEvent::NONE:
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

  const uint32_t now_ms = millis();
  float requested_effort = 0.0f;
  if (gateway_mode == GatewayMode::ENABLED) {
    requested_effort = standalone_test_controller.requestedEffort(now_ms);
  }
  motor_backend.setEffort(requested_effort);
  const bool sine_active =
      standalone_test_controller.active() &&
      standalone_test_controller.mode() == standalone_test::TestMode::SINE &&
      standalone_test_controller.phase() == standalone_test::TestPhase::SINE_ACTIVE;
  const bool abort_ramp_active = standalone_test_controller.cancelled();
  const bool bypass_profile_slew =
      standalone_test_controller.active() && test_bypass_slew && !abort_ramp_active;
  motor_backend.service(dt_us,
                        abort_ramp_active || (!bypass_profile_slew && !sine_active));

  uint8_t payload[binary_link::kControlPayloadSize]{};
  Encoder encoder(payload, sizeof(payload));
  const int32_t target_ma = motor_backend.targetMilliamp();
  encoder.putI16(static_cast<int16_t>(constrain(
      target_ma, static_cast<int32_t>(-32768), static_cast<int32_t>(32767))));
  encoder.putU16(0);
  ++control_sequence;
  if (control_sequence == 0) ++control_sequence;
  if (sendBinary(MessageType::CONTROL_CMD, control_sequence, payload,
                 static_cast<uint8_t>(encoder.size()),
                 binary_link::kControlFlagActive)) {
    ++control_frames_sent;
    if (gateway_mode == GatewayMode::ENABLED &&
        standalone_test_controller.active()) {
      if (test_start_event_pending) {
        test_start_event_pending = false;
        char detail[180]{};
        switch (standalone_test_controller.mode()) {
          case standalone_test::TestMode::LEGACY:
            snprintf(detail, sizeof(detail),
                     "MODE_LEGACY_EFFORT_MILLI_%ld_HOLD_MS_%lu_IQ_LIMIT_MA_%ld_SLEW_MA_S_%ld",
                     static_cast<long>(mks_backend::effortToMilli(
                         standalone_test_controller.effort())),
                     static_cast<unsigned long>(standalone_test_controller.holdMs()),
                     static_cast<long>(motor_backend.iqLimitMa()),
                     static_cast<long>(motor_backend.slewMaPerSecond()));
            break;
          case standalone_test::TestMode::PULSE:
            snprintf(detail, sizeof(detail),
                     "MODE_PULSE_EFFORT_MILLI_%ld_HOLD_MS_%lu_ZERO_MS_%lu_COUNT_%lu",
                     static_cast<long>(mks_backend::effortToMilli(
                         standalone_test_controller.effort())),
                     static_cast<unsigned long>(standalone_test_controller.holdMs()),
                     static_cast<unsigned long>(standalone_test_controller.zeroMs()),
                     static_cast<unsigned long>(standalone_test_controller.pulseCount()));
            break;
          case standalone_test::TestMode::STAIRCASE:
            snprintf(detail, sizeof(detail),
                     "MODE_STAIRCASE_MAX_MILLI_%ld_STEP_MILLI_%ld_HOLD_MS_%lu",
                     static_cast<long>(mks_backend::effortToMilli(
                         standalone_test_controller.maxEffort())),
                     static_cast<long>(mks_backend::effortToMilli(
                         standalone_test_controller.stepEffort())),
                     static_cast<unsigned long>(standalone_test_controller.holdMs()));
            break;
          case standalone_test::TestMode::SINE:
            snprintf(detail, sizeof(detail),
                     "MODE_SINE_A_MILLI_%ld_F_MILLIHZ_%lu_DURATION_MS_%lu_OFFSET_MILLI_%ld",
                     static_cast<long>(mks_backend::effortToMilli(
                         standalone_test_controller.sineAmplitude())),
                     static_cast<unsigned long>(
                         standalone_test_controller.sineFrequencyMillihz()),
                     static_cast<unsigned long>(
                         standalone_test_controller.sineDurationMs()),
                     static_cast<long>(mks_backend::effortToMilli(
                         standalone_test_controller.sineOffset())));
            break;
        }
        sendUsbEvent("INFO", "TEST_STARTED", detail);
      }
      emitTestEvent(standalone_test_controller.update(
          now_ms, motor_backend.appliedInternalUa(),
          motor_backend.desiredInternalUa()));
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
  serviceTestStreamFinishTimeout();
  pollLink();
}

}  // namespace

void setup() {
  Serial.begin(kUsbBaud);
  GATEWAY_LINK_SERIAL.begin(kLinkBaud);
  cable_force_sensor::begin();
  knee_imu_sensor::begin();
  delay(250);
  updateSharedPcKeepalive();
  printGatewayHello();
  printGatewayStatus();
}

void loop() {
  // The motor link and STOP/watchdog path have priority over PC traffic.
  linkServiceStep();
  pollUsb();
  linkServiceStep();
  serviceCharacterizationTelemetry();
  serviceUsbOutput();

  // Missing IMUs are retried only with the gateway safely idle. No Wire1
  // recovery/reconfiguration work is allowed while the motor is enabled.
  knee_imu_sensor::service(gateway_mode == GatewayMode::SAFE_IDLE);
}

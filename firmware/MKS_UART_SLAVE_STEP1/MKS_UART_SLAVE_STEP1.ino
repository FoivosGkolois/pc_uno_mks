#include <Arduino.h>
#include <SimpleFOC.h>
#include <Wire.h>
#include <esp_timer.h>
#include <math.h>
#include "BinaryLinkProtocol.h"

/*
  MKS ESP32 FOC V1.0 runtime slave.

  Internal transport:
    COBS framed binary packets, CRC16-CCITT-FALSE, explicit little-endian fields.
    Every complete wire frame is <= 64 bytes.

  Ownership:
    - MKS owns SimpleFOC, PWM, AS5600 and current sensing.
    - UNO gateway sends bounded current commands at 100 Hz.
    - The fast FOC task never writes UART.
    - The communication task is the sole UART TX owner after runtime starts.

  Safe defaults:
    - Outputs are LOW at boot and after initialization.
    - Explicit ENABLE is required.
    - Missing CONTROL_CMD frames force zero + disable + latched fault.
*/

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

namespace hw {
constexpr int PWM_A = 32;
constexpr int PWM_B = 33;
constexpr int PWM_C = 25;
constexpr int ENABLE_M0 = 22;
constexpr int ENABLE_M1 = 12;
constexpr int SDA_M0 = 19;
constexpr int SCL_M0 = 18;
constexpr int CURRENT_A = 39;
constexpr int CURRENT_B = 36;
constexpr float SHUNT_OHM = 0.01f;
constexpr float AMP_GAIN = 50.0f;
constexpr uint32_t I2C_HZ = 400000UL;
constexpr int POLE_PAIRS = 11;
constexpr uint8_t AS5600_ADDRESS = 0x36;
}

namespace limits {
constexpr uint32_t USB_BAUD = 115200;
constexpr uint32_t LINK_BAUD = 230400;
constexpr int LINK_RX_PIN = 23;
constexpr int LINK_TX_PIN = 5;
constexpr float SUPPLY_V = 24.0f;
constexpr int32_t ABS_CURRENT_MA = 4000;
constexpr uint32_t COMMAND_TIMEOUT_MS = 200;
constexpr uint32_t FIRST_COMMAND_TIMEOUT_MS = 500;
constexpr uint32_t MOTION_PERIOD_US = 1000;
constexpr uint32_t MIN_FOC_PERIOD_US = 500;
constexpr uint32_t MAX_FOC_PERIOD_US = 2000;
constexpr uint32_t MIN_TELEMETRY_MS = 10;
constexpr uint32_t MAX_TELEMETRY_MS = 1000;
constexpr uint32_t FOC_STACK = 8192;
constexpr uint32_t COMM_STACK = 8192;
constexpr uint32_t RELIABLE_RETRY_MS = 100;
constexpr uint8_t RELIABLE_MAX_ATTEMPTS = 10;
constexpr size_t RELIABLE_QUEUE_DEPTH = 8;
constexpr size_t DIAG_RING_DEPTH = 32;
}

struct CurrentPI {
  int32_t p_q_milli = 100000;
  int32_t i_q_milli = 20000;
  uint32_t tf_q_us = 2000;
  int32_t p_d_milli = 100000;
  int32_t i_d_milli = 20000;
  uint32_t tf_d_us = 2000;
};

struct InitConfig {
  uint32_t voltage_limit_mv = 22000;
  uint32_t alignment_voltage_mv = 3000;
  uint32_t foc_period_us = 500;
  int32_t modulation = 1;  // 0=SinePWM, 1=SpaceVectorPWM
  uint32_t telemetry_ms = 50;
  int32_t display_angle_sign = -1;
  CurrentPI pi;
};

enum class ControlType : uint8_t {
  APPLY_PI = 0,
  ENABLE = 1,
  STOP = 2,
  RESET_FAULT = 3,
};

struct ControlCommand {
  ControlType type = ControlType::STOP;
  uint16_t sequence = 0;
  MessageType request_type = MessageType::STOP_REQ;
  CurrentPI pi;
  int32_t iq_limit_ma = 1000;
  int32_t command_sign = 1;
  int32_t display_angle_sign = -1;
  uint32_t telemetry_ms = 50;
};

struct ControlResponse {
  MessageType type = MessageType::ACK;
  uint16_t sequence = 0;
  MessageType request_type = MessageType::STOP_REQ;
  uint8_t code = 0;
  int16_t value = 0;
};

struct TelemetrySnapshot {
  uint32_t timestamp_ms = 0;
  RuntimeState state = RuntimeState::PREINIT;
  bool initialized = false;
  bool motor_enabled = false;
  FaultCode fault = FaultCode::NONE;
  int32_t target_user_ma = 0;
  int32_t iq_user_ma = 0;
  int32_t id_ma = 0;
  int32_t angle_user_mrad = 0;
  int32_t velocity_user_mrad_s = 0;
  int32_t uq_mv = 0;
  int32_t ud_mv = 0;
  uint32_t actual_period_us = 0;
  uint32_t loop_hz = 0;
  uint32_t missed_ticks = 0;
  uint32_t command_age_ms = 0;
};

struct ReliableFrame {
  bool valid = false;
  MessageType type = MessageType::NACK;
  uint16_t sequence = 0;
  uint8_t payload[binary_link::kMaxPayloadSize]{};
  uint8_t payload_length = 0;
  uint8_t attempts = 0;
  uint32_t last_send_ms = 0;
};

struct DiagnosticRecord {
  uint32_t timestamp_ms = 0;
  InitStage stage = InitStage::INIT_ENTER;
  int32_t value = 0;
};

HardwareSerial LinkSerial(2);
TwoWire encoder_bus(0);
MagneticSensorI2C sensor(AS5600_I2C);
BLDCDriver3PWM driver(hw::PWM_A, hw::PWM_B, hw::PWM_C, hw::ENABLE_M0);
BLDCMotor motor(hw::POLE_PAIRS);
InlineCurrentSense current_sense(hw::SHUNT_OHM, hw::AMP_GAIN,
                                 hw::CURRENT_A, hw::CURRENT_B);
binary_link::Receiver link_receiver;

InitConfig init_cfg;
CurrentPI effective_pi;
volatile bool initialization_complete = false;
volatile bool runtime_started = false;
bool init_config_received = false;
uint16_t telemetry_sequence = 0;
uint16_t diagnostics_sequence = 0;
uint16_t event_sequence = 0;
uint16_t last_control_sequence_received = 0;
uint32_t control_frames_received = 0;

QueueHandle_t control_queue = nullptr;
QueueHandle_t target_queue = nullptr;
QueueHandle_t response_queue = nullptr;
TaskHandle_t foc_task_handle = nullptr;
TaskHandle_t comm_task_handle = nullptr;
esp_timer_handle_t foc_timer = nullptr;

portMUX_TYPE snapshot_mux = portMUX_INITIALIZER_UNLOCKED;
TelemetrySnapshot snapshot;

RuntimeState runtime_state = RuntimeState::PREINIT;
FaultCode fault_code = FaultCode::NONE;
bool motor_enabled = false;
int32_t iq_limit_ma = 1000;
int32_t command_sign = 1;
int32_t target_internal_ma = 0;
uint32_t last_target_ms = 0;
uint32_t enable_wait_started_ms = 0;
bool command_watchdog_armed = false;
uint32_t latched_fault_command_age_ms = 0;
uint32_t last_motion_us = 0;
uint32_t missed_ticks = 0;
uint32_t startup_missed_ticks = 0;
bool classify_next_notifications_as_startup = false;
int32_t angle_zero_mrad = 0;

ReliableFrame reliable_active;
ReliableFrame reliable_queue[limits::RELIABLE_QUEUE_DEPTH];
size_t reliable_queue_count = 0;
uint32_t link_tx_errors = 0;
uint32_t reliable_drops = 0;

DiagnosticRecord diagnostic_ring[limits::DIAG_RING_DEPTH];
size_t diagnostic_head = 0;
size_t diagnostic_count = 0;

uint16_t clampU16(uint32_t value) {
  return value > 65535u ? 65535u : static_cast<uint16_t>(value);
}

uint16_t allocateEventSequence() {
  ++event_sequence;
  if (event_sequence == 0) ++event_sequence;
  return event_sequence;
}

void hardOutputsOff() {
  pinMode(hw::ENABLE_M0, OUTPUT);
  pinMode(hw::ENABLE_M1, OUTPUT);
  digitalWrite(hw::ENABLE_M0, LOW);
  digitalWrite(hw::ENABLE_M1, LOW);
}

TelemetrySnapshot readSnapshot() {
  TelemetrySnapshot result;
  portENTER_CRITICAL(&snapshot_mux);
  result = snapshot;
  portEXIT_CRITICAL(&snapshot_mux);
  return result;
}

void writeSnapshot(const TelemetrySnapshot& value) {
  portENTER_CRITICAL(&snapshot_mux);
  snapshot = value;
  portEXIT_CRITICAL(&snapshot_mux);
}

void recordDiagnostic(InitStage stage, int32_t value) {
  diagnostic_ring[diagnostic_head] = {millis(), stage, value};
  diagnostic_head = (diagnostic_head + 1u) % limits::DIAG_RING_DEPTH;
  if (diagnostic_count < limits::DIAG_RING_DEPTH) ++diagnostic_count;
}

bool sendPacketNow(MessageType type, uint16_t sequence,
                   const uint8_t* payload = nullptr,
                   uint8_t payload_length = 0) {
  if (!binary_link::sendPacket(LinkSerial, type, sequence, 0,
                               payload, payload_length)) {
    ++link_tx_errors;
    return false;
  }
  return true;
}

bool activateReliable(const ReliableFrame& frame) {
  reliable_active = frame;
  reliable_active.valid = true;
  reliable_active.attempts = 1;
  reliable_active.last_send_ms = millis();
  return sendPacketNow(reliable_active.type, reliable_active.sequence,
                       reliable_active.payload, reliable_active.payload_length);
}

void removeReliableQueueIndex(size_t index) {
  if (index >= reliable_queue_count) return;
  for (size_t i = index + 1; i < reliable_queue_count; ++i) {
    reliable_queue[i - 1] = reliable_queue[i];
  }
  --reliable_queue_count;
}

bool queueReliable(MessageType type, uint16_t sequence,
                   const uint8_t* payload, uint8_t payload_length) {
  if (payload_length > binary_link::kMaxPayloadSize) return false;
  ReliableFrame frame;
  frame.valid = true;
  frame.type = type;
  frame.sequence = sequence;
  frame.payload_length = payload_length;
  if (payload_length > 0 && payload != nullptr) {
    memcpy(frame.payload, payload, payload_length);
  }

  if (!reliable_active.valid) return activateReliable(frame);
  if (reliable_active.sequence == sequence && reliable_active.type == type) {
    reliable_active.last_send_ms = millis();
    return sendPacketNow(reliable_active.type, reliable_active.sequence,
                         reliable_active.payload, reliable_active.payload_length);
  }
  if (reliable_queue_count >= limits::RELIABLE_QUEUE_DEPTH) {
    ++reliable_drops;
    return false;
  }
  reliable_queue[reliable_queue_count++] = frame;
  return true;
}

void startNextReliable() {
  if (reliable_active.valid || reliable_queue_count == 0) return;
  ReliableFrame next = reliable_queue[0];
  removeReliableQueueIndex(0);
  activateReliable(next);
}

void serviceReliable() {
  if (!reliable_active.valid) {
    startNextReliable();
    return;
  }
  const uint32_t now = millis();
  if (static_cast<uint32_t>(now - reliable_active.last_send_ms) <
      limits::RELIABLE_RETRY_MS) return;
  if (reliable_active.attempts >= limits::RELIABLE_MAX_ATTEMPTS) {
    reliable_active = ReliableFrame{};
    ++reliable_drops;
    startNextReliable();
    return;
  }
  ++reliable_active.attempts;
  reliable_active.last_send_ms = now;
  sendPacketNow(reliable_active.type, reliable_active.sequence,
                reliable_active.payload, reliable_active.payload_length);
}

void acknowledgeReliable(uint16_t sequence, MessageType acknowledged_type) {
  if (reliable_active.valid && reliable_active.sequence == sequence &&
      reliable_active.type == acknowledged_type) {
    reliable_active = ReliableFrame{};
    startNextReliable();
  }
}

void sendAck(uint16_t sequence, MessageType request, AckDetail detail) {
  uint8_t payload[binary_link::kAckPayloadSize]{};
  Encoder e(payload, sizeof(payload));
  e.putU8(static_cast<uint8_t>(request));
  e.putU8(static_cast<uint8_t>(detail));
  queueReliable(MessageType::ACK, sequence, payload,
                static_cast<uint8_t>(e.size()));
}

void sendNack(uint16_t sequence, MessageType request, ReasonCode reason) {
  uint8_t payload[binary_link::kAckPayloadSize]{};
  Encoder e(payload, sizeof(payload));
  e.putU8(static_cast<uint8_t>(request));
  e.putU8(static_cast<uint8_t>(reason));
  queueReliable(MessageType::NACK, sequence, payload,
                static_cast<uint8_t>(e.size()));
}

void sendInitStarted(uint16_t sequence) {
  sendPacketNow(MessageType::INIT_STARTED, sequence);
}

void sendInitProgress(uint16_t sequence, InitStage stage, int32_t value) {
  // Keep every diagnostic locally. Publish only sparse, decision-relevant
  // milestones so initialization cannot create a UART burst.
  recordDiagnostic(stage, value);
  const bool publish =
      stage == InitStage::AS5600_STATUS ||
      stage == InitStage::MOTOR_INIT_FOC ||
      stage == InitStage::INIT_COMPLETE_MOTOR_DISABLED;
  if (!publish) return;

  uint8_t payload[binary_link::kInitProgressPayloadSize]{};
  Encoder e(payload, sizeof(payload));
  e.putU8(static_cast<uint8_t>(stage));
  e.putI32(value);
  sendPacketNow(MessageType::INIT_PROGRESS, sequence, payload,
                static_cast<uint8_t>(e.size()));
}

void sendInitResult(uint16_t sequence, bool success, ReasonCode reason) {
  uint8_t payload[binary_link::kInitResultPayloadSize]{};
  Encoder e(payload, sizeof(payload));
  e.putU8(success ? 1u : 0u);
  e.putU8(static_cast<uint8_t>(reason));
  e.putI8(motor.sensor_direction == Direction::CCW ? 1 : -1);
  e.putU8(0);
  e.putI32(static_cast<int32_t>(lroundf(motor.zero_electric_angle * 1000000.0f)));
  e.putI16(static_cast<int16_t>(current_sense.pinA));
  e.putI16(static_cast<int16_t>(current_sense.pinB));
  queueReliable(MessageType::INIT_RESULT, sequence, payload,
                static_cast<uint8_t>(e.size()));
}

void queueRuntimeResponse(MessageType type, uint16_t sequence,
                          MessageType request, uint8_t code,
                          int16_t value = 0) {
  if (response_queue == nullptr) return;
  ControlResponse response;
  response.type = type;
  response.sequence = sequence;
  response.request_type = request;
  response.code = code;
  response.value = value;
  xQueueSend(response_queue, &response, 0);
}

void setFault(FaultCode reason) {
  runtime_state = RuntimeState::FAULT;
  fault_code = reason;
}

bool validatePI(const CurrentPI& pi) {
  return pi.p_q_milli >= 0 && pi.p_q_milli <= 10000000 &&
         pi.i_q_milli >= 0 && pi.i_q_milli <= 1000000000 &&
         pi.p_d_milli >= 0 && pi.p_d_milli <= 10000000 &&
         pi.i_d_milli >= 0 && pi.i_d_milli <= 1000000000 &&
         pi.tf_q_us >= 10 && pi.tf_q_us <= 50000 &&
         pi.tf_d_us >= 10 && pi.tf_d_us <= 50000;
}

bool validateInitConfig(const InitConfig& cfg) {
  return cfg.voltage_limit_mv >= 1000 && cfg.voltage_limit_mv <= 24000 &&
         cfg.alignment_voltage_mv >= 500 && cfg.alignment_voltage_mv <= 6000 &&
         cfg.foc_period_us >= limits::MIN_FOC_PERIOD_US &&
         cfg.foc_period_us <= limits::MAX_FOC_PERIOD_US &&
         (cfg.modulation == 0 || cfg.modulation == 1) &&
         cfg.telemetry_ms >= limits::MIN_TELEMETRY_MS &&
         cfg.telemetry_ms <= limits::MAX_TELEMETRY_MS &&
         (cfg.display_angle_sign == -1 || cfg.display_angle_sign == 1) &&
         validatePI(cfg.pi);
}

void applyPIToMotor(const CurrentPI& pi) {
  motor.PID_current_q.P = pi.p_q_milli / 1000.0f;
  motor.PID_current_q.I = pi.i_q_milli / 1000.0f;
  motor.PID_current_q.D = 0.0f;
  motor.PID_current_q.limit = init_cfg.voltage_limit_mv / 1000.0f;
  motor.PID_current_q.output_ramp = NOT_SET;

  motor.PID_current_d.P = pi.p_d_milli / 1000.0f;
  motor.PID_current_d.I = pi.i_d_milli / 1000.0f;
  motor.PID_current_d.D = 0.0f;
  motor.PID_current_d.limit = init_cfg.voltage_limit_mv / 1000.0f;
  motor.PID_current_d.output_ramp = NOT_SET;

  motor.LPF_current_q.Tf = pi.tf_q_us / 1000000.0f;
  motor.LPF_current_d.Tf = pi.tf_d_us / 1000000.0f;
  motor.PID_current_q.reset();
  motor.PID_current_d.reset();
  effective_pi = pi;
}

void configureMotorBeforeInit() {
  driver.voltage_power_supply = limits::SUPPLY_V;
  driver.voltage_limit = init_cfg.voltage_limit_mv / 1000.0f;
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;
  motor.foc_modulation = init_cfg.modulation == 1
      ? FOCModulationType::SpaceVectorPWM
      : FOCModulationType::SinePWM;
  motor.voltage_limit = init_cfg.voltage_limit_mv / 1000.0f;
  motor.current_limit = limits::ABS_CURRENT_MA / 1000.0f;
  motor.voltage_sensor_align = init_cfg.alignment_voltage_mv / 1000.0f;
  motor.motion_downsample = 0;
  motor.target = 0.0f;
  motor.current_sp = 0.0f;
  motor.feed_forward_voltage = {0.0f, 0.0f};
  motor.feed_forward_current = {0.0f, 0.0f};
}

bool readAs5600Status(uint8_t& status) {
  encoder_bus.beginTransmission(hw::AS5600_ADDRESS);
  encoder_bus.write(0x0B);
  if (encoder_bus.endTransmission(false) != 0) return false;
  if (encoder_bus.requestFrom(static_cast<int>(hw::AS5600_ADDRESS), 1) != 1) return false;
  status = static_cast<uint8_t>(encoder_bus.read());
  return true;
}

ReasonCode initializeFOC(uint16_t sequence) {
  sendInitProgress(sequence, InitStage::INIT_ENTER, 0);
  hardOutputsOff();
  analogReadResolution(12);

  encoder_bus.begin(hw::SDA_M0, hw::SCL_M0, hw::I2C_HZ);
  uint8_t as5600_status = 0;
  const bool as5600_ok = readAs5600Status(as5600_status);
  sendInitProgress(sequence, InitStage::AS5600_STATUS,
                   as5600_ok ? as5600_status : -1);

  sensor.init(&encoder_bus);
  sendInitProgress(sequence, InitStage::SENSOR_INIT_DONE, 1);

  configureMotorBeforeInit();
  sendInitProgress(sequence, InitStage::MOTOR_CONFIG_DONE,
                   static_cast<int32_t>(init_cfg.foc_period_us));

  const int driver_result = driver.init();
  sendInitProgress(sequence, InitStage::DRIVER_INIT, driver_result);
  if (!driver_result) return ReasonCode::DRIVER_INIT_FAILED;
  driver.disable();
  hardOutputsOff();

  motor.linkSensor(&sensor);
  motor.linkDriver(&driver);
  current_sense.linkDriver(&driver);
  motor.linkCurrentSense(&current_sense);

  current_sense.skip_align = false;
  const int current_result = current_sense.init();
  sendInitProgress(sequence, InitStage::CURRENT_SENSE_INIT, current_result);
  if (!current_result) return ReasonCode::CURRENT_SENSE_INIT_FAILED;
  driver.disable();
  hardOutputsOff();

  motor.useMonitoring(Serial);  // Local USB only; never the gateway UART.
  const int motor_result = motor.init();
  sendInitProgress(sequence, InitStage::MOTOR_INIT, motor_result);
  if (!motor_result) return ReasonCode::MOTOR_INIT_FAILED;

  applyPIToMotor(init_cfg.pi);
  const int foc_result = motor.initFOC();
  sendInitProgress(sequence, InitStage::MOTOR_INIT_FOC, foc_result);
  if (!foc_result) return ReasonCode::MOTOR_INIT_FOC_FAILED;

  sensor.update();
  angle_zero_mrad = static_cast<int32_t>(lroundf(motor.shaftAngle() * 1000.0f));
  motor.target = 0.0f;
  motor.current_sp = 0.0f;
  motor.disable();
  hardOutputsOff();

  initialization_complete = true;
  runtime_state = RuntimeState::READY;
  motor_enabled = false;
  fault_code = FaultCode::NONE;
  sendInitProgress(sequence, InitStage::INIT_COMPLETE_MOTOR_DISABLED, 1);
  return ReasonCode::NONE;
}

void forceStopFast(FaultCode reason, bool fault) {
  target_internal_ma = 0;
  command_watchdog_armed = false;
  enable_wait_started_ms = 0;
  motor.target = 0.0f;
  motor.current_sp = 0.0f;
  if (motor_enabled) {
    motor.move(0.0f);
    motor.loopFOC();
  }
  motor.disable();
  hardOutputsOff();
  motor_enabled = false;
  if (fault) setFault(reason);
  else {
    latched_fault_command_age_ms = 0;
    runtime_state = initialization_complete ? RuntimeState::READY
                                            : RuntimeState::PREINIT;
    fault_code = FaultCode::NONE;
  }
}

void processControlCommandsFast() {
  ControlCommand command;
  while (control_queue != nullptr &&
         xQueueReceive(control_queue, &command, 0) == pdTRUE) {
    switch (command.type) {
      case ControlType::APPLY_PI:
        if (runtime_state != RuntimeState::READY || motor_enabled) {
          queueRuntimeResponse(MessageType::NACK, command.sequence,
                               command.request_type,
                               static_cast<uint8_t>(ReasonCode::MOTOR_NOT_DISABLED));
        } else {
          applyPIToMotor(command.pi);
          queueRuntimeResponse(MessageType::ACK, command.sequence,
                               command.request_type,
                               static_cast<uint8_t>(AckDetail::APPLIED));
        }
        break;

      case ControlType::ENABLE:
        if (runtime_state == RuntimeState::FAULT) {
          queueRuntimeResponse(MessageType::NACK, command.sequence,
                               command.request_type,
                               static_cast<uint8_t>(ReasonCode::CLEAR_FAULT_FIRST));
        } else if (!initialization_complete) {
          queueRuntimeResponse(MessageType::NACK, command.sequence,
                               command.request_type,
                               static_cast<uint8_t>(ReasonCode::INIT_FOC_FIRST));
        } else if (motor_enabled) {
          queueRuntimeResponse(MessageType::NACK, command.sequence,
                               command.request_type,
                               static_cast<uint8_t>(ReasonCode::ALREADY_ENABLED));
        } else {
          iq_limit_ma = command.iq_limit_ma;
          command_sign = command.command_sign;
          init_cfg.display_angle_sign = command.display_angle_sign;
          init_cfg.telemetry_ms = command.telemetry_ms;
          target_internal_ma = 0;
          command_watchdog_armed = false;
          latched_fault_command_age_ms = 0;
          missed_ticks = 0;
          startup_missed_ticks = 0;
          classify_next_notifications_as_startup = true;
          motor.target = 0.0f;
          motor.current_sp = 0.0f;
          motor.feed_forward_voltage = {0.0f, 0.0f};
          motor.feed_forward_current = {0.0f, 0.0f};
          motor.PID_current_q.reset();
          motor.PID_current_d.reset();
          motor.torque_controller = TorqueControlType::foc_current;
          motor.enable();
          motor_enabled = true;
          enable_wait_started_ms = millis();
          runtime_state = RuntimeState::ENABLED;
          queueRuntimeResponse(MessageType::ACK, command.sequence,
                               command.request_type,
                               static_cast<uint8_t>(AckDetail::MOTOR_ENABLED_AT_ZERO));
        }
        break;

      case ControlType::STOP: {
        const bool preserve_fault = runtime_state == RuntimeState::FAULT;
        const FaultCode preserved = fault_code;
        forceStopFast(preserved, preserve_fault);
        queueRuntimeResponse(MessageType::ACK, command.sequence,
                             command.request_type,
                             static_cast<uint8_t>(AckDetail::MOTOR_DISABLED));
        break;
      }

      case ControlType::RESET_FAULT:
        forceStopFast(FaultCode::NONE, false);
        queueRuntimeResponse(MessageType::ACK, command.sequence,
                             command.request_type,
                             static_cast<uint8_t>(AckDetail::READY_MOTOR_DISABLED));
        break;
    }
  }

  int32_t newest_target = 0;
  if (target_queue != nullptr &&
      xQueueReceive(target_queue, &newest_target, 0) == pdTRUE) {
    target_internal_ma = constrain(newest_target, -iq_limit_ma, iq_limit_ma);
    last_target_ms = millis();
    command_watchdog_armed = true;
  }
}

void updateFastSnapshot(uint32_t actual_period_us) {
  TelemetrySnapshot s;
  s.timestamp_ms = millis();
  s.state = runtime_state;
  s.initialized = initialization_complete;
  s.motor_enabled = motor_enabled;
  s.fault = fault_code;
  s.actual_period_us = actual_period_us;
  s.loop_hz = actual_period_us > 0 ? 1000000UL / actual_period_us : 0;
  s.missed_ticks = missed_ticks;
  if (fault_code == FaultCode::COMMAND_TIMEOUT) {
    s.command_age_ms = latched_fault_command_age_ms;
  } else if (motor_enabled && command_watchdog_armed) {
    s.command_age_ms = static_cast<uint32_t>(millis() - last_target_ms);
  } else if (motor_enabled) {
    s.command_age_ms = static_cast<uint32_t>(millis() - enable_wait_started_ms);
  } else {
    s.command_age_ms = 0;
  }
  s.target_user_ma = command_sign * target_internal_ma;

  if (motor_enabled) {
    s.iq_user_ma = command_sign *
        static_cast<int32_t>(lroundf(motor.current.q * 1000.0f));
    s.id_ma = static_cast<int32_t>(lroundf(motor.current.d * 1000.0f));
  }

  const float angle_relative = motor.shaftAngle() - (angle_zero_mrad / 1000.0f);
  s.angle_user_mrad = init_cfg.display_angle_sign *
      static_cast<int32_t>(lroundf(angle_relative * 1000.0f));
  s.velocity_user_mrad_s = init_cfg.display_angle_sign *
      static_cast<int32_t>(lroundf(motor.shaftVelocity() * 1000.0f));
  if (motor_enabled) {
    s.uq_mv = static_cast<int32_t>(lroundf(motor.voltage.q * 1000.0f));
    s.ud_mv = static_cast<int32_t>(lroundf(motor.voltage.d * 1000.0f));
  }
  writeSnapshot(s);
}

void runFastStep(uint32_t notifications, uint32_t actual_period_us) {
  if (classify_next_notifications_as_startup) {
    classify_next_notifications_as_startup = false;
    if (notifications > 1) {
      startup_missed_ticks += notifications - 1;
      queueRuntimeResponse(
          MessageType::EVENT, 0, MessageType::CONTROL_CMD,
          static_cast<uint8_t>(EventCode::STARTUP_MISSED_TICKS),
          static_cast<int16_t>(constrain(startup_missed_ticks, 0u, 32767u)));
    }
  } else if (notifications > 1) {
    missed_ticks += notifications - 1;
  }
  processControlCommandsFast();
  if (!initialization_complete) return;

  if (motor_enabled) {
    const uint32_t now_ms = millis();
    const uint32_t command_age_ms = command_watchdog_armed
        ? static_cast<uint32_t>(now_ms - last_target_ms)
        : static_cast<uint32_t>(now_ms - enable_wait_started_ms);
    const uint32_t timeout_ms = command_watchdog_armed
        ? limits::COMMAND_TIMEOUT_MS
        : limits::FIRST_COMMAND_TIMEOUT_MS;
    if (command_age_ms > timeout_ms) {
      latched_fault_command_age_ms = command_age_ms;
      forceStopFast(FaultCode::COMMAND_TIMEOUT, true);
      queueRuntimeResponse(
          MessageType::EVENT, 0, MessageType::CONTROL_CMD,
          static_cast<uint8_t>(EventCode::COMMAND_TIMEOUT),
          static_cast<int16_t>(constrain(command_age_ms, 0u, 32767u)));
    }
  }

  const uint32_t now_us = micros();
  const bool motion_due =
      static_cast<uint32_t>(now_us - last_motion_us) >= limits::MOTION_PERIOD_US;

  if (motor_enabled) {
    if (motion_due) {
      last_motion_us = now_us;
      motor.move(target_internal_ma / 1000.0f);
    }
    motor.loopFOC();
  } else if (motion_due) {
    last_motion_us = now_us;
    sensor.update();
  }

  if (motion_due) updateFastSnapshot(actual_period_us);
}

void focTask(void*) {
  uint32_t previous_start_us = 0;
  for (;;) {
    const uint32_t notifications = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const uint32_t now_us = micros();
    const uint32_t actual_period_us = previous_start_us == 0
        ? init_cfg.foc_period_us
        : static_cast<uint32_t>(now_us - previous_start_us);
    previous_start_us = now_us;
    runFastStep(notifications, actual_period_us);
  }
}

void focTimerCallback(void*) {
  if (foc_task_handle != nullptr) xTaskNotifyGive(foc_task_handle);
}

void sendStatus(uint16_t sequence) {
  const TelemetrySnapshot s = readSnapshot();
  const binary_link::ReceiverStats& rx = link_receiver.stats();
  uint8_t payload[binary_link::kStatusPayloadSize]{};
  Encoder e(payload, sizeof(payload));
  e.putU8(static_cast<uint8_t>(s.state));
  e.putU8(s.initialized ? 1u : 0u);
  e.putU8(s.motor_enabled ? 1u : 0u);
  e.putU8(static_cast<uint8_t>(s.fault));
  e.putI16(static_cast<int16_t>(constrain(iq_limit_ma, -32768, 32767)));
  e.putI16(static_cast<int16_t>(constrain(s.target_user_ma, -32768, 32767)));
  e.putU16(clampU16(s.loop_hz));
  e.putU16(clampU16(s.actual_period_us));
  e.putU32(s.missed_ticks);
  e.putU16(clampU16(s.command_age_ms));
  e.putU16(clampU16(rx.crc_errors));
  e.putU16(clampU16(rx.cobs_errors));
  e.putU16(clampU16(rx.format_errors));
  e.putU16(clampU16(rx.overflow_errors));
  e.putU16(clampU16(link_tx_errors));
  sendPacketNow(MessageType::STATUS, sequence, payload,
                static_cast<uint8_t>(e.size()));
}

void sendTelemetry() {
  if (reliable_active.valid || reliable_queue_count > 0) return;
  const TelemetrySnapshot s = readSnapshot();
  uint8_t payload[binary_link::kTelemetryPayloadSize]{};
  Encoder e(payload, sizeof(payload));
  e.putU32(s.timestamp_ms);
  e.putI16(static_cast<int16_t>(constrain(s.target_user_ma, -32768, 32767)));
  e.putI16(static_cast<int16_t>(constrain(s.iq_user_ma, -32768, 32767)));
  e.putI16(static_cast<int16_t>(constrain(s.id_ma, -32768, 32767)));
  e.putU8(static_cast<uint8_t>(s.fault));
  e.putU16(last_control_sequence_received);
  ++telemetry_sequence;
  if (telemetry_sequence == 0) ++telemetry_sequence;
  sendPacketNow(MessageType::TELEMETRY, telemetry_sequence, payload,
                static_cast<uint8_t>(e.size()));
}

void sendLinkDiagnostics() {
  if (reliable_active.valid || reliable_queue_count > 0) return;
  const TelemetrySnapshot s = readSnapshot();
  const binary_link::ReceiverStats& rx = link_receiver.stats();
  const uint32_t rx_error_total = rx.cobs_errors + rx.crc_errors +
      rx.format_errors + rx.overflow_errors;
  uint8_t payload[binary_link::kLinkDiagnosticsPayloadSize]{};
  Encoder e(payload, sizeof(payload));
  e.putU32(s.timestamp_ms);
  e.putU16(last_control_sequence_received);
  e.putU32(control_frames_received);
  e.putU16(clampU16(rx_error_total));
  e.putU16(clampU16(link_tx_errors));
  e.putU16(clampU16(s.command_age_ms));
  ++diagnostics_sequence;
  if (diagnostics_sequence == 0) ++diagnostics_sequence;
  sendPacketNow(MessageType::LINK_DIAGNOSTICS, diagnostics_sequence, payload,
                static_cast<uint8_t>(e.size()));
}

void sendRuntimeResponse(const ControlResponse& response) {
  if (response.type == MessageType::ACK) {
    sendAck(response.sequence, response.request_type,
            static_cast<AckDetail>(response.code));
  } else if (response.type == MessageType::NACK) {
    sendNack(response.sequence, response.request_type,
             static_cast<ReasonCode>(response.code));
  } else if (response.type == MessageType::EVENT) {
    uint8_t payload[binary_link::kEventPayloadSize]{};
    Encoder e(payload, sizeof(payload));
    e.putU8(response.code);
    e.putU8(static_cast<uint8_t>(fault_code));
    e.putI16(response.value);
    const uint16_t sequence = response.sequence != 0
        ? response.sequence : allocateEventSequence();
    queueReliable(MessageType::EVENT, sequence, payload,
                  static_cast<uint8_t>(e.size()));
  }
}

bool decodePI(Decoder& d, CurrentPI& pi) {
  uint16_t tf_q_us = 0;
  uint16_t tf_d_us = 0;
  if (!d.getI32(pi.p_q_milli) || !d.getI32(pi.i_q_milli) ||
      !d.getU16(tf_q_us) || !d.getI32(pi.p_d_milli) ||
      !d.getI32(pi.i_d_milli) || !d.getU16(tf_d_us)) return false;
  pi.tf_q_us = tf_q_us;
  pi.tf_d_us = tf_d_us;
  return true;
}

void queueControl(const ControlCommand& command, MessageType request) {
  if (control_queue == nullptr ||
      xQueueSend(control_queue, &command, 0) != pdTRUE) {
    sendNack(command.sequence, request, ReasonCode::CONTROL_QUEUE_FULL);
  }
}

bool isDuplicateReliableRequest(const Packet& packet) {
  // Unsolicited EVENT frames use their own sequence numbers and must never
  // shadow an unrelated request that happens to use the same numeric value.
  if (reliable_active.valid &&
      reliable_active.type != MessageType::EVENT &&
      reliable_active.sequence == packet.sequence) {
    reliable_active.last_send_ms = millis();
    sendPacketNow(reliable_active.type, reliable_active.sequence,
                  reliable_active.payload, reliable_active.payload_length);
    return true;
  }
  for (size_t i = 0; i < reliable_queue_count; ++i) {
    if (reliable_queue[i].type != MessageType::EVENT &&
        reliable_queue[i].sequence == packet.sequence) return true;
  }
  return false;
}

void handlePacket(const Packet& packet);

void communicationTask(void*) {
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  uint32_t last_telemetry_ms = 0;
  uint32_t last_diagnostics_ms = 0;
  for (;;) {
    while (LinkSerial.available() > 0) {
      const int value = LinkSerial.read();
      if (value < 0) break;
      Packet packet;
      const binary_link::ReceiveResult result =
          link_receiver.feed(static_cast<uint8_t>(value), packet);
      if (result == binary_link::ReceiveResult::PACKET) handlePacket(packet);
    }

    ControlResponse response;
    while (xQueueReceive(response_queue, &response, 0) == pdTRUE) {
      sendRuntimeResponse(response);
    }
    serviceReliable();
    const uint32_t now = millis();
    if (static_cast<uint32_t>(now - last_telemetry_ms) >= init_cfg.telemetry_ms) {
      last_telemetry_ms = now;
      sendTelemetry();
    }
    if (static_cast<uint32_t>(now - last_diagnostics_ms) >= 1000u) {
      last_diagnostics_ms = now;
      sendLinkDiagnostics();
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

bool startRuntimeInfrastructure() {
  if (control_queue == nullptr) control_queue = xQueueCreate(16, sizeof(ControlCommand));
  if (target_queue == nullptr) target_queue = xQueueCreate(1, sizeof(int32_t));
  if (response_queue == nullptr) response_queue = xQueueCreate(16, sizeof(ControlResponse));
  if (control_queue == nullptr || target_queue == nullptr || response_queue == nullptr) {
    return false;
  }

  if (xTaskCreatePinnedToCore(focTask, "FOC_FAST", limits::FOC_STACK,
                              nullptr, 4, &foc_task_handle, 1) != pdPASS ||
      xTaskCreatePinnedToCore(communicationTask, "COMM_SLOW", limits::COMM_STACK,
                              nullptr, 1, &comm_task_handle, 0) != pdPASS) {
    return false;
  }

  esp_timer_create_args_t timer_args = {};
  timer_args.callback = &focTimerCallback;
  timer_args.arg = nullptr;
  timer_args.dispatch_method = ESP_TIMER_TASK;
  timer_args.name = "foc_tick";
  timer_args.skip_unhandled_events = true;
  if (esp_timer_create(&timer_args, &foc_timer) != ESP_OK ||
      esp_timer_start_periodic(foc_timer, init_cfg.foc_period_us) != ESP_OK) {
    return false;
  }
  return true;
}

void handlePacket(const Packet& packet) {
  if (packet.type == MessageType::RECEIPT_ACK) {
    Decoder d(packet.payload, packet.payload_length);
    uint8_t acknowledged_raw = 0, reserved = 0;
    if (d.getU8(acknowledged_raw) && d.getU8(reserved) && d.finished()) {
      acknowledgeReliable(packet.sequence,
                          static_cast<MessageType>(acknowledged_raw));
    }
    return;
  }

  if (binary_link::isRequest(packet.type) && isDuplicateReliableRequest(packet)) {
    return;
  }

  Decoder d(packet.payload, packet.payload_length);
  switch (packet.type) {
    case MessageType::HELLO_REQ: {
      if (!d.finished()) {
        sendNack(packet.sequence, packet.type, ReasonCode::INVALID_PAYLOAD);
        break;
      }
      uint8_t payload[binary_link::kHelloPayloadSize]{};
      Encoder e(payload, sizeof(payload));
      e.putU8(1);  // board id: MKS ESP32 FOC V1
      e.putU8(binary_link::kProtocolVersion);
      e.putU8(static_cast<uint8_t>(binary_link::kMaxWireFrameSize));
      e.putU8(0x07);  // init, current control, telemetry
      sendPacketNow(MessageType::HELLO_RESP, packet.sequence, payload,
                    static_cast<uint8_t>(e.size()));
      break;
    }

    case MessageType::SAFE_SYNC_REQ:
      if (!d.finished()) {
        sendNack(packet.sequence, packet.type, ReasonCode::INVALID_PAYLOAD);
        break;
      }
      if (runtime_started && control_queue != nullptr) {
        ControlCommand command;
        command.type = ControlType::STOP;
        command.sequence = packet.sequence;
        command.request_type = packet.type;
        queueControl(command, packet.type);
      } else {
        hardOutputsOff();
        target_internal_ma = 0;
        motor_enabled = false;
        if (fault_code == FaultCode::COMMAND_TIMEOUT) fault_code = FaultCode::NONE;
        runtime_state = initialization_complete ? RuntimeState::READY
                                                : RuntimeState::PREINIT;
        sendAck(packet.sequence, packet.type, AckDetail::SAFE_STATE);
      }
      break;

    case MessageType::CONFIG_INIT_REQ: {
      InitConfig candidate = init_cfg;
      uint16_t voltage_limit_mv = 0;
      uint16_t alignment_voltage_mv = 0;
      uint16_t foc_period_us = 0;
      uint16_t telemetry_ms = 0;
      uint8_t modulation = 0;
      int8_t display_angle_sign = 0;
      if (!d.getU16(voltage_limit_mv) ||
          !d.getU16(alignment_voltage_mv) ||
          !d.getU16(foc_period_us) ||
          !d.getU16(telemetry_ms) ||
          !decodePI(d, candidate.pi) ||
          !d.getU8(modulation) ||
          !d.getI8(display_angle_sign) || !d.finished()) {
        sendNack(packet.sequence, packet.type, ReasonCode::INVALID_PAYLOAD);
        break;
      }
      candidate.voltage_limit_mv = voltage_limit_mv;
      candidate.alignment_voltage_mv = alignment_voltage_mv;
      candidate.foc_period_us = foc_period_us;
      candidate.telemetry_ms = telemetry_ms;
      candidate.modulation = modulation;
      candidate.display_angle_sign = display_angle_sign;
      if (initialization_complete || runtime_started) {
        sendNack(packet.sequence, packet.type, ReasonCode::ALREADY_INITIALIZED);
      } else if (!validateInitConfig(candidate)) {
        sendNack(packet.sequence, packet.type, ReasonCode::INVALID_CONFIG);
      } else {
        init_cfg = candidate;
        effective_pi = candidate.pi;
        init_config_received = true;
        sendAck(packet.sequence, packet.type, AckDetail::APPLIED);
      }
      break;
    }

    case MessageType::INIT_FOC_REQ: {
      if (!d.finished()) {
        sendNack(packet.sequence, packet.type, ReasonCode::INVALID_PAYLOAD);
        break;
      }
      if (!init_config_received) {
        sendNack(packet.sequence, packet.type, ReasonCode::CONFIG_INIT_FIRST);
        break;
      }
      if (runtime_started || initialization_complete) {
        sendNack(packet.sequence, packet.type, ReasonCode::ALREADY_INITIALIZED);
        break;
      }
      sendInitStarted(packet.sequence);
      const ReasonCode result = initializeFOC(packet.sequence);
      if (result != ReasonCode::NONE) {
        motor.disable();
        hardOutputsOff();
        initialization_complete = false;
        runtime_state = RuntimeState::PREINIT;
        fault_code = FaultCode::INIT_FAILED;
        sendInitResult(packet.sequence, false, result);
        break;
      }
      if (!startRuntimeInfrastructure()) {
        motor.disable();
        hardOutputsOff();
        initialization_complete = false;
        runtime_state = RuntimeState::PREINIT;
        fault_code = FaultCode::INTERNAL_ERROR;
        sendInitResult(packet.sequence, false, ReasonCode::TASK_CREATE_FAILED);
        break;
      }
      runtime_started = true;
      sendInitResult(packet.sequence, true, ReasonCode::NONE);
      if (comm_task_handle != nullptr) xTaskNotifyGive(comm_task_handle);
      break;
    }

    case MessageType::APPLY_PI_REQ: {
      CurrentPI pi;
      if (!decodePI(d, pi) || !d.finished()) {
        sendNack(packet.sequence, packet.type, ReasonCode::INVALID_PAYLOAD);
      } else if (!validatePI(pi)) {
        sendNack(packet.sequence, packet.type, ReasonCode::INVALID_PI);
      } else if (!runtime_started) {
        sendNack(packet.sequence, packet.type, ReasonCode::INIT_FOC_FIRST);
      } else {
        ControlCommand command;
        command.type = ControlType::APPLY_PI;
        command.sequence = packet.sequence;
        command.request_type = packet.type;
        command.pi = pi;
        queueControl(command, packet.type);
      }
      break;
    }

    case MessageType::ENABLE_REQ: {
      int16_t limit_ma = 0;
      int8_t cmd_sign = 0, angle_sign = 0;
      uint16_t telemetry_ms = 0;
      if (!d.getI16(limit_ma) || !d.getI8(cmd_sign) ||
          !d.getI8(angle_sign) || !d.getU16(telemetry_ms) || !d.finished()) {
        sendNack(packet.sequence, packet.type, ReasonCode::INVALID_PAYLOAD);
      } else if (limit_ma < 50 || limit_ma > limits::ABS_CURRENT_MA ||
                 (cmd_sign != -1 && cmd_sign != 1) ||
                 (angle_sign != -1 && angle_sign != 1) ||
                 telemetry_ms < limits::MIN_TELEMETRY_MS ||
                 telemetry_ms > limits::MAX_TELEMETRY_MS) {
        sendNack(packet.sequence, packet.type,
                 ReasonCode::INVALID_ENABLE_CONFIG);
      } else if (!runtime_started) {
        sendNack(packet.sequence, packet.type, ReasonCode::INIT_FOC_FIRST);
      } else {
        ControlCommand command;
        command.type = ControlType::ENABLE;
        command.sequence = packet.sequence;
        command.request_type = packet.type;
        command.iq_limit_ma = limit_ma;
        command.command_sign = cmd_sign;
        command.display_angle_sign = angle_sign;
        command.telemetry_ms = telemetry_ms;
        queueControl(command, packet.type);
      }
      break;
    }

    case MessageType::STOP_REQ: {
      if (!d.finished()) {
        sendNack(packet.sequence, packet.type, ReasonCode::INVALID_PAYLOAD);
      } else if (runtime_started) {
        ControlCommand command;
        command.type = ControlType::STOP;
        command.sequence = packet.sequence;
        command.request_type = packet.type;
        queueControl(command, packet.type);
      } else {
        hardOutputsOff();
        sendAck(packet.sequence, packet.type, AckDetail::MOTOR_DISABLED);
      }
      break;
    }

    case MessageType::RESET_FAULT_REQ: {
      if (!d.finished()) {
        sendNack(packet.sequence, packet.type, ReasonCode::INVALID_PAYLOAD);
      } else if (runtime_started) {
        ControlCommand command;
        command.type = ControlType::RESET_FAULT;
        command.sequence = packet.sequence;
        command.request_type = packet.type;
        queueControl(command, packet.type);
      } else {
        fault_code = FaultCode::NONE;
        hardOutputsOff();
        sendAck(packet.sequence, packet.type, AckDetail::SAFE_STATE);
      }
      break;
    }

    case MessageType::CONTROL_CMD: {
      int16_t target_ma = 0;
      uint16_t reserved = 0;
      if (!d.getI16(target_ma) || !d.getU16(reserved) || !d.finished()) break;
      if (!runtime_started || !motor_enabled ||
          (packet.flags & binary_link::kControlFlagActive) == 0) break;
      const int32_t bounded = constrain(static_cast<int32_t>(target_ma),
                                        -limits::ABS_CURRENT_MA,
                                        limits::ABS_CURRENT_MA);
      xQueueOverwrite(target_queue, &bounded);
      last_control_sequence_received = packet.sequence;
      ++control_frames_received;
      break;
    }

    case MessageType::STATUS_REQ:
      if (d.finished()) sendStatus(packet.sequence);
      else sendNack(packet.sequence, packet.type, ReasonCode::INVALID_PAYLOAD);
      break;

    default:
      if (binary_link::isRequest(packet.type)) {
        sendNack(packet.sequence, packet.type, ReasonCode::UNKNOWN_COMMAND);
      }
      break;
  }
}

void serviceIncomingLink() {
  while (LinkSerial.available() > 0) {
    const int value = LinkSerial.read();
    if (value < 0) break;
    Packet packet;
    const binary_link::ReceiveResult result =
        link_receiver.feed(static_cast<uint8_t>(value), packet);
    if (result == binary_link::ReceiveResult::PACKET) handlePacket(packet);
  }
}

}  // namespace

void setup() {
  hardOutputsOff();
  Serial.begin(limits::USB_BAUD);
  LinkSerial.setRxBufferSize(2048);
  LinkSerial.begin(limits::LINK_BAUD, SERIAL_8N1,
                   limits::LINK_RX_PIN, limits::LINK_TX_PIN);
  effective_pi = init_cfg.pi;
  delay(250);
  Serial.println("MKS_GUI_RUNTIME_V2_READY,motor=DISABLED,link=COBS_CRC16_BINARY_V2");
}

void loop() {
  if (!runtime_started) {
    serviceIncomingLink();
    serviceReliable();
    delay(1);
  } else {
    delay(1000);
  }
}

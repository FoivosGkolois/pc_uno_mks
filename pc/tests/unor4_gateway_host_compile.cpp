#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "Wire.h"

class MockSerialPort {
 public:
  void begin(unsigned long) {}
  int available() { return 0; }
  int read() { return -1; }
  size_t write(const uint8_t* data, size_t length) {
    bytes.insert(bytes.end(), data, data + length);
    return length;
  }
  size_t write(uint8_t data) {
    bytes.push_back(data);
    return 1;
  }
  void clear() { bytes.clear(); }
  std::vector<uint8_t> bytes;
};

MockSerialPort Serial;
MockSerialPort Serial1;
TwoWire Wire1;

static uint32_t fake_time = 0;
uint32_t millis() { return fake_time; }
uint32_t micros() { return fake_time * 1000U; }
void delay(unsigned long value) { fake_time += static_cast<uint32_t>(value); }
void noInterrupts() {}
void interrupts() {}

#ifndef A3
#define A3 17
#endif
#ifndef INPUT
#define INPUT 0
#endif
static int fake_force_adc = 100;
void analogReadResolution(int) {}
void pinMode(int, int) {}
int analogRead(int) { return fake_force_adc; }

template <typename T>
T constrain(T value, T low, T high) {
  return value < low ? low : (value > high ? high : value);
}

#include "../../firmware/UNOR4_WIFI_MKS_GATEWAY/UNOR4_WIFI_MKS_GATEWAY.ino"

int main() {
  static_assert(binary_link::kMaxWireFrameSize <= 64, "frame too large");

  knee_imu_sensor::begin();
  assert(knee_imu_sensor::thighConfigured());
  assert(knee_imu_sensor::shankConfigured());
  knee_imu_sensor::detail::resetAngleProcessor();
  knee_imu_sensor::ImuMeasurement thigh;
  knee_imu_sensor::ImuMeasurement shank;
  thigh.ok = true;
  shank.ok = true;
  thigh.az_g = 1.0f;
  shank.ay_g = -0.5f;
  shank.az_g = 0.8660254f;
  float synthetic_angle = 0.0f;
  float synthetic_speed = 0.0f;
  assert(knee_imu_sensor::detail::estimateKneeAngle(
      thigh, shank, 10000, synthetic_angle, synthetic_speed));
  assert(synthetic_angle > 29.9f && synthetic_angle < 30.1f);
  UsbCommand command;
  command.voltage_limit_mv = 24000;
  command.alignment_voltage_mv = 3000;
  command.foc_period_us = 500;
  command.telemetry_ms = 50;
  command.p_q_milli = 100000;
  command.i_q_milli = 20000;
  command.tf_q_us = 2000;
  command.p_d_milli = 100000;
  command.i_d_milli = 20000;
  command.tf_d_us = 2000;
  command.modulation = 1;
  command.display_angle_sign = -1;

  uint8_t payload[binary_link::kMaxPayloadSize]{};
  uint8_t length = 0;
  assert(encodeConfig(command, payload, length));
  assert(length == 36);
  assert(encodePI(command, payload, length));
  assert(length == 24);

Serial1.clear();
  assert(startTransaction(10, binary_link::MessageType::SYNC_REQ));
assert(!Serial1.bytes.empty());
  assert(Serial1.bytes.size() <= binary_link::kMaxWireFrameSize);
  completePending();

  // Runtime current commands must carry the active bit in the binary header,
  // not only inside the payload.
Serial1.clear();
  gateway_mode = GatewayMode::ENABLED;
  mks_enabled = true;
  motor_backend.configure(100, 10000, 1);
  assert(standalone_test_controller.start(1.0f, 1000, 0));
  last_control_us = 0;
  next_control_us = 0;
  fake_time = 1;
  serviceControlStream();

  binary_link::Packet control_packet;
  binary_link::Receiver control_receiver;
  binary_link::ReceiveResult receive_result = binary_link::ReceiveResult::NONE;
const auto& control_bytes = Serial1.bytes;
  for (uint8_t byte_value : control_bytes) {
    receive_result = control_receiver.feed(byte_value, control_packet);
  }
  assert(receive_result == binary_link::ReceiveResult::PACKET);
  assert(control_packet.type == binary_link::MessageType::CONTROL_CMD);
  assert((control_packet.flags & binary_link::kControlFlagActive) != 0);
  assert(control_packet.payload_length == binary_link::kControlPayloadSize);

  usb_critical_head = usb_critical_tail = usb_critical_count = 0;
  clearUsbTelemetryQueue();
  usb_tx_state = UsbTxState{};
  test_stream_active = true;
  TelemetrySample telemetry_sample;
  telemetry_sample.mks_sequence = 1;
  telemetry_sample.timestamp_ms = 100;
  telemetry_sample.target_ma = 10;
  telemetry_sample.iq_ma = 9;
  telemetry_sample.id_ma = 0;
  telemetry_sample.velocity_mrad_s = 250;
  telemetry_sample.effort_milli = 100;
  telemetry_sample.thread_force_raw_adc = 100;
  telemetry_sample.thread_force_mN = 1234;
  telemetry_sample.imu_status = knee_imu_sensor::kStatusThighConfigured |
                                knee_imu_sensor::kStatusThighReadOk |
                                knee_imu_sensor::kStatusShankConfigured |
                                knee_imu_sensor::kStatusShankReadOk |
                                knee_imu_sensor::kStatusKneeAngleValid;
  telemetry_sample.thigh_ax_raw = 100;
  telemetry_sample.shank_ax_raw = 200;
  telemetry_sample.knee_angle_mdeg = 12345;
  telemetry_sample.knee_speed_mdeg_s = -2500;
  telemetry_sample.fault = 0;
  telemetry_sample.last_control_sequence = 1;
  assert(enqueueTelemetrySample(telemetry_sample));
  assert(enqueueUsb("DONE,id=10,name=INIT_FOC,result=PASS", true));
  assert(usb_ascii_frames_dropped == 0);
  assert(usb_critical_drops == 0);
  Serial.clear();
  serviceUsbOutput();
  const std::string first_record(Serial.bytes.begin(), Serial.bytes.end());
  assert(first_record == "DONE,id=10,name=INIT_FOC,result=PASS\n");
  Serial.clear();
  serviceUsbOutput();
  assert(!Serial.bytes.empty());
  assert(Serial.bytes.front() == 0x00);
  assert(Serial.bytes[1] == pc_binary::kMarker);
  assert(Serial.bytes.back() == 0x00);
  assert(usb_ascii_frames_sent == 1);
  // Simulate a blocked PC/USB path for one second. The control scheduler must
  // still emit the 100 Hz command stream while USB output is not serviced.
Serial1.clear();
  standalone_test_controller.reset();
  motor_backend.resetTarget();
  gateway_mode = GatewayMode::ENABLED;
  mks_enabled = true;
  next_control_us = 0;
  last_control_us = 0;
  last_control_frame_us = 0;
  max_control_gap_us = 0;
  const uint32_t frames_before = control_frames_sent;
  for (fake_time = 0; fake_time <= 1000; ++fake_time) {
    serviceControlStream();
  }
  const uint32_t emitted = control_frames_sent - frames_before;
  assert(emitted >= 100 && emitted <= 102);
  assert(max_control_gap_us <= 10000U);

  float force_N = 0.0f;
  assert(cable_force_sensor::estimateForceN(0, force_N));
  assert(force_N == 0.0f);
  assert(cable_force_sensor::estimateForceN(1023, force_N));
  assert(force_N > 98.0f && force_N < 99.0f);
  return 0;
}

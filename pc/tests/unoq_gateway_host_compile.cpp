#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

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
MockSerialPort Serial3;
MockSerialPort Serial1;
MockSerialPort Serial2;

static uint32_t fake_time = 0;
uint32_t millis() { return fake_time; }
uint32_t micros() { return fake_time * 1000U; }
void delay(unsigned long value) { fake_time += static_cast<uint32_t>(value); }
void noInterrupts() {}
void interrupts() {}

template <typename T>
T constrain(T value, T low, T high) {
  return value < low ? low : (value > high ? high : value);
}

#include "../../firmware/UNOQ_UART_MASTER_STEP1/UNOQ_UART_MASTER_STEP1.ino"

int main() {
  static_assert(binary_link::kMaxWireFrameSize <= 64, "frame too large");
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

#if defined(ARDUINO_UNO_Q)
  Serial3.clear();
#elif defined(ARDUINO_UNOR4_WIFI)
  Serial2.clear();
#else
  Serial1.clear();
#endif
  assert(startTransaction(10, binary_link::MessageType::SYNC_REQ));
#if defined(ARDUINO_UNO_Q)
  assert(!Serial3.bytes.empty());
  assert(Serial3.bytes.size() <= binary_link::kMaxWireFrameSize);
#elif defined(ARDUINO_UNOR4_WIFI)
  assert(!Serial2.bytes.empty());
  assert(Serial2.bytes.size() <= binary_link::kMaxWireFrameSize);
#else
  assert(!Serial1.bytes.empty());
  assert(Serial1.bytes.size() <= binary_link::kMaxWireFrameSize);
#endif
  completePending();

  // Runtime current commands must carry the active bit in the binary header,
  // not only inside the payload.
#if defined(ARDUINO_UNO_Q)
  Serial3.clear();
#elif defined(ARDUINO_UNOR4_WIFI)
  Serial2.clear();
#else
  Serial1.clear();
#endif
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
#if defined(ARDUINO_UNO_Q)
  const auto& control_bytes = Serial3.bytes;
#elif defined(ARDUINO_UNOR4_WIFI)
  const auto& control_bytes = Serial2.bytes;
#else
  const auto& control_bytes = Serial1.bytes;
#endif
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
  test_capture_count = 1;
  test_dump_index = 0;
  test_dump_active = true;
  test_capture_active = false;
  test_data_begin_sent = true;
  test_capture_buffer[0] = TestCaptureSample{1, 100, 10, 9, 0, 250, 0, 1};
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
  // Simulate a blocked PC/USB path for one second. The isolated link service
  // must still emit the 100 Hz control stream because serviceUsbOutput() is
  // deliberately not called in this interval.
#if defined(ARDUINO_UNO_Q)
  Serial3.clear();
#elif defined(ARDUINO_UNOR4_WIFI)
  Serial2.clear();
#else
  Serial1.clear();
#endif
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
  return 0;
}

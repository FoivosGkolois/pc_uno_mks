#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Compact internal transport for UNO gateway <-> MKS ESP32.
// Wire format:
//   COBS(header | payload | CRC16-CCITT-FALSE) | 0x00
// Header fields are explicitly serialized little-endian:
//   version:u8, type:u8, sequence:u16, payload_length:u8, flags:u8
// No raw C/C++ structs are sent on the wire.
namespace binary_link {

constexpr uint8_t kProtocolVersion = 2;
constexpr size_t kHeaderSize = 6;
constexpr size_t kCrcSize = 2;
constexpr size_t kMaxPayloadSize = 40;
constexpr size_t kMaxRawFrameSize = kHeaderSize + kMaxPayloadSize + kCrcSize;
constexpr size_t kMaxEncodedFrameSize =
    kMaxRawFrameSize + (kMaxRawFrameSize / 254u) + 1u;
constexpr size_t kMaxWireFrameSize = kMaxEncodedFrameSize + 1u;  // delimiter
constexpr uint8_t kDelimiter = 0x00;
constexpr uint16_t kCrcInitial = 0xFFFFu;

// Fixed payload contracts. Both endpoints compile the same header.
constexpr uint8_t kHelloPayloadSize = 4;
constexpr uint8_t kAckPayloadSize = 2;
constexpr uint8_t kConfigInitPayloadSize = 30;
constexpr uint8_t kPiPayloadSize = 20;
constexpr uint8_t kEnablePayloadSize = 6;
constexpr uint8_t kControlPayloadSize = 4;
constexpr uint8_t kReceiptAckPayloadSize = 2;
constexpr uint8_t kInitProgressPayloadSize = 5;
constexpr uint8_t kInitResultPayloadSize = 12;
constexpr uint8_t kStatusPayloadSize = 28;
constexpr uint8_t kTelemetryPayloadSize = 13;
constexpr uint8_t kEventPayloadSize = 4;
constexpr uint8_t kLinkDiagnosticsPayloadSize = 16;

static_assert(kMaxWireFrameSize <= 64,
              "Internal UART frame must fit the 64-byte UNO Q core RX buffer");

// Requests 0x01..0x3F, responses/events 0x80..0xBF.
enum class MessageType : uint8_t {
  HELLO_REQ = 0x01,
  SAFE_SYNC_REQ = 0x02,
  CONFIG_INIT_REQ = 0x03,
  INIT_FOC_REQ = 0x04,
  APPLY_PI_REQ = 0x05,
  ENABLE_REQ = 0x06,
  STOP_REQ = 0x07,
  RESET_FAULT_REQ = 0x08,
  CONTROL_CMD = 0x09,
  STATUS_REQ = 0x0A,
  RECEIPT_ACK = 0x0B,

  HELLO_RESP = 0x80,
  ACK = 0x81,
  NACK = 0x82,
  INIT_STARTED = 0x83,
  INIT_PROGRESS = 0x84,
  INIT_RESULT = 0x85,
  STATUS = 0x86,
  TELEMETRY = 0x87,
  EVENT = 0x88,
  LINK_DIAGNOSTICS = 0x89,
};

enum class AckDetail : uint8_t {
  OK = 0,
  APPLIED = 1,
  SAFE_STATE = 2,
  MOTOR_ENABLED_AT_ZERO = 3,
  MOTOR_DISABLED = 4,
  READY_MOTOR_DISABLED = 5,
};

enum class ReasonCode : uint8_t {
  NONE = 0,
  BUSY = 1,
  INVALID_PAYLOAD = 2,
  UNKNOWN_COMMAND = 3,
  CONFIG_INIT_FIRST = 4,
  INIT_FOC_FIRST = 5,
  ALREADY_INITIALIZED = 6,
  INVALID_CONFIG = 7,
  INVALID_PI = 8,
  INVALID_ENABLE_CONFIG = 9,
  MOTOR_NOT_DISABLED = 10,
  CLEAR_FAULT_FIRST = 11,
  CONTROL_QUEUE_FULL = 12,
  DRIVER_INIT_FAILED = 13,
  CURRENT_SENSE_INIT_FAILED = 14,
  MOTOR_INIT_FAILED = 15,
  MOTOR_INIT_FOC_FAILED = 16,
  QUEUE_CREATE_FAILED = 17,
  TASK_CREATE_FAILED = 18,
  FOC_TIMER_FAILED = 19,
  COMMAND_TIMEOUT = 20,
  PROTOCOL_MISMATCH = 21,
  INTERNAL_ERROR = 22,
  ALREADY_ENABLED = 23,
  TRANSACTION_TIMEOUT = 24,
};

enum class InitStage : uint8_t {
  INIT_ENTER = 1,
  AS5600_STATUS = 2,
  SENSOR_INIT_DONE = 3,
  MOTOR_CONFIG_DONE = 4,
  DRIVER_INIT = 5,
  CURRENT_SENSE_INIT = 6,
  MOTOR_INIT = 7,
  MOTOR_INIT_FOC = 8,
  INIT_COMPLETE_MOTOR_DISABLED = 9,
};

enum class RuntimeState : uint8_t {
  PREINIT = 0,
  READY = 1,
  ENABLED = 2,
  FAULT = 3,
};

enum class FaultCode : uint8_t {
  NONE = 0,
  COMMAND_TIMEOUT = 1,
  INIT_FAILED = 2,
  INTERNAL_ERROR = 3,
};

enum class EventCode : uint8_t {
  COMMAND_TIMEOUT = 1,
  LINK_UNCONFIRMED = 2,
  STARTUP_MISSED_TICKS = 3,
};

constexpr uint8_t kControlFlagActive = 0x01u;

struct Packet {
  MessageType type = MessageType::NACK;
  uint16_t sequence = 0;
  uint8_t flags = 0;
  uint8_t payload_length = 0;
  uint8_t payload[kMaxPayloadSize]{};
};

struct ReceiverStats {
  uint32_t good_frames = 0;
  uint32_t cobs_errors = 0;
  uint32_t crc_errors = 0;
  uint32_t format_errors = 0;
  uint32_t overflow_errors = 0;
};

enum class ReceiveResult : uint8_t {
  NONE,
  PACKET,
  COBS_ERROR,
  CRC_ERROR,
  FORMAT_ERROR,
  OVERFLOW_ERROR,
};

class Encoder {
 public:
  Encoder(uint8_t* data, size_t capacity) : data_(data), capacity_(capacity) {}

  bool putU8(uint8_t value) { return putBytes(&value, 1); }
  bool putI8(int8_t value) { return putU8(static_cast<uint8_t>(value)); }

  bool putU16(uint16_t value) {
    uint8_t bytes[2] = {
        static_cast<uint8_t>(value & 0xFFu),
        static_cast<uint8_t>((value >> 8) & 0xFFu)};
    return putBytes(bytes, sizeof(bytes));
  }

  bool putI16(int16_t value) { return putU16(static_cast<uint16_t>(value)); }

  bool putU32(uint32_t value) {
    uint8_t bytes[4] = {
        static_cast<uint8_t>(value & 0xFFu),
        static_cast<uint8_t>((value >> 8) & 0xFFu),
        static_cast<uint8_t>((value >> 16) & 0xFFu),
        static_cast<uint8_t>((value >> 24) & 0xFFu)};
    return putBytes(bytes, sizeof(bytes));
  }

  bool putI32(int32_t value) { return putU32(static_cast<uint32_t>(value)); }

  bool putBytes(const uint8_t* source, size_t length) {
    if (source == nullptr || size_ + length > capacity_) return false;
    memcpy(data_ + size_, source, length);
    size_ += length;
    return true;
  }

  size_t size() const { return size_; }
  bool ok() const { return size_ <= capacity_; }

 private:
  uint8_t* data_ = nullptr;
  size_t capacity_ = 0;
  size_t size_ = 0;
};

class Decoder {
 public:
  Decoder(const uint8_t* data, size_t length) : data_(data), length_(length) {}

  bool getU8(uint8_t& value) {
    if (position_ + 1 > length_) return false;
    value = data_[position_++];
    return true;
  }

  bool getI8(int8_t& value) {
    uint8_t raw = 0;
    if (!getU8(raw)) return false;
    value = static_cast<int8_t>(raw);
    return true;
  }

  bool getU16(uint16_t& value) {
    if (position_ + 2 > length_) return false;
    value = static_cast<uint16_t>(data_[position_]) |
            static_cast<uint16_t>(data_[position_ + 1]) << 8;
    position_ += 2;
    return true;
  }

  bool getI16(int16_t& value) {
    uint16_t raw = 0;
    if (!getU16(raw)) return false;
    value = static_cast<int16_t>(raw);
    return true;
  }

  bool getU32(uint32_t& value) {
    if (position_ + 4 > length_) return false;
    value = static_cast<uint32_t>(data_[position_]) |
            static_cast<uint32_t>(data_[position_ + 1]) << 8 |
            static_cast<uint32_t>(data_[position_ + 2]) << 16 |
            static_cast<uint32_t>(data_[position_ + 3]) << 24;
    position_ += 4;
    return true;
  }

  bool getI32(int32_t& value) {
    uint32_t raw = 0;
    if (!getU32(raw)) return false;
    value = static_cast<int32_t>(raw);
    return true;
  }

  size_t remaining() const { return length_ - position_; }
  bool finished() const { return position_ == length_; }

 private:
  const uint8_t* data_ = nullptr;
  size_t length_ = 0;
  size_t position_ = 0;
};

inline uint16_t crc16CcittFalse(const uint8_t* data, size_t length) {
  uint16_t crc = kCrcInitial;
  for (size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000u)
          ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
          : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

inline size_t cobsEncode(const uint8_t* input, size_t input_length,
                         uint8_t* output, size_t output_capacity) {
  if (output == nullptr || output_capacity == 0) return 0;
  size_t read_index = 0;
  size_t write_index = 1;
  size_t code_index = 0;
  uint8_t code = 1;

  while (read_index < input_length) {
    if (input[read_index] == 0) {
      if (code_index >= output_capacity) return 0;
      output[code_index] = code;
      code = 1;
      code_index = write_index++;
      if (write_index > output_capacity) return 0;
      ++read_index;
    } else {
      if (write_index >= output_capacity) return 0;
      output[write_index++] = input[read_index++];
      ++code;
      if (code == 0xFFu) {
        if (code_index >= output_capacity) return 0;
        output[code_index] = code;
        code = 1;
        code_index = write_index++;
        if (write_index > output_capacity) return 0;
      }
    }
  }

  if (code_index >= output_capacity) return 0;
  output[code_index] = code;
  return write_index;
}

inline size_t cobsDecode(const uint8_t* input, size_t input_length,
                         uint8_t* output, size_t output_capacity) {
  if (input == nullptr || output == nullptr || input_length == 0) return 0;
  size_t read_index = 0;
  size_t write_index = 0;

  while (read_index < input_length) {
    const uint8_t code = input[read_index++];
    if (code == 0) return 0;
    const size_t copy_count = static_cast<size_t>(code) - 1u;
    if (read_index + copy_count > input_length ||
        write_index + copy_count > output_capacity) return 0;
    for (size_t i = 0; i < copy_count; ++i) {
      output[write_index++] = input[read_index++];
    }
    if (code != 0xFFu && read_index < input_length) {
      if (write_index >= output_capacity) return 0;
      output[write_index++] = 0;
    }
  }
  return write_index;
}

template <typename SerialT>
inline bool sendPacket(SerialT& serial, MessageType type, uint16_t sequence,
                       uint8_t flags, const uint8_t* payload,
                       uint8_t payload_length) {
  if (payload_length > kMaxPayloadSize ||
      (payload_length > 0 && payload == nullptr)) return false;

  uint8_t raw[kMaxRawFrameSize]{};
  raw[0] = kProtocolVersion;
  raw[1] = static_cast<uint8_t>(type);
  raw[2] = static_cast<uint8_t>(sequence & 0xFFu);
  raw[3] = static_cast<uint8_t>((sequence >> 8) & 0xFFu);
  raw[4] = payload_length;
  raw[5] = flags;
  if (payload_length > 0) memcpy(raw + kHeaderSize, payload, payload_length);

  size_t raw_length = kHeaderSize + payload_length;
  const uint16_t crc = crc16CcittFalse(raw, raw_length);
  raw[raw_length++] = static_cast<uint8_t>(crc & 0xFFu);
  raw[raw_length++] = static_cast<uint8_t>((crc >> 8) & 0xFFu);

  uint8_t encoded[kMaxEncodedFrameSize]{};
  const size_t encoded_length = cobsEncode(
      raw, raw_length, encoded, sizeof(encoded));
  if (encoded_length == 0 || encoded_length + 1 > kMaxWireFrameSize) return false;

  encoded[encoded_length] = kDelimiter;
  return serial.write(encoded, encoded_length + 1u) == encoded_length + 1u;
}

template <typename SerialT>
inline bool sendEmpty(SerialT& serial, MessageType type, uint16_t sequence,
                      uint8_t flags = 0) {
  return sendPacket(serial, type, sequence, flags, nullptr, 0);
}

class Receiver {
 public:
  ReceiveResult feed(uint8_t byte_value, Packet& packet) {
    if (dropping_oversized_) {
      if (byte_value == kDelimiter) {
        dropping_oversized_ = false;
        encoded_length_ = 0;
        ++stats_.overflow_errors;
        return ReceiveResult::OVERFLOW_ERROR;
      }
      return ReceiveResult::NONE;
    }

    if (byte_value != kDelimiter) {
      if (encoded_length_ >= sizeof(encoded_)) {
        encoded_length_ = 0;
        dropping_oversized_ = true;
        return ReceiveResult::NONE;
      }
      encoded_[encoded_length_++] = byte_value;
      return ReceiveResult::NONE;
    }

    if (encoded_length_ == 0) return ReceiveResult::NONE;

    uint8_t raw[kMaxRawFrameSize]{};
    const size_t raw_length = cobsDecode(
        encoded_, encoded_length_, raw, sizeof(raw));
    encoded_length_ = 0;
    if (raw_length == 0) {
      ++stats_.cobs_errors;
      return ReceiveResult::COBS_ERROR;
    }
    if (raw_length < kHeaderSize + kCrcSize) {
      ++stats_.format_errors;
      return ReceiveResult::FORMAT_ERROR;
    }

    const uint16_t received_crc =
        static_cast<uint16_t>(raw[raw_length - 2]) |
        static_cast<uint16_t>(raw[raw_length - 1]) << 8;
    const uint16_t expected_crc = crc16CcittFalse(raw, raw_length - kCrcSize);
    if (received_crc != expected_crc) {
      ++stats_.crc_errors;
      return ReceiveResult::CRC_ERROR;
    }

    const uint8_t version = raw[0];
    const uint8_t payload_length = raw[4];
    const size_t expected_length = kHeaderSize + payload_length + kCrcSize;
    if (version != kProtocolVersion ||
        payload_length > kMaxPayloadSize ||
        expected_length != raw_length) {
      ++stats_.format_errors;
      return ReceiveResult::FORMAT_ERROR;
    }

    packet.type = static_cast<MessageType>(raw[1]);
    packet.sequence = static_cast<uint16_t>(raw[2]) |
                      static_cast<uint16_t>(raw[3]) << 8;
    packet.payload_length = payload_length;
    packet.flags = raw[5];
    if (payload_length > 0) {
      memcpy(packet.payload, raw + kHeaderSize, payload_length);
    }
    ++stats_.good_frames;
    return ReceiveResult::PACKET;
  }

  void resetFrame() {
    encoded_length_ = 0;
    dropping_oversized_ = false;
  }

  void resetAll() {
    resetFrame();
    stats_ = ReceiverStats{};
  }

  const ReceiverStats& stats() const { return stats_; }
  size_t bufferedBytes() const { return encoded_length_; }

 private:
  uint8_t encoded_[kMaxEncodedFrameSize]{};
  size_t encoded_length_ = 0;
  bool dropping_oversized_ = false;
  ReceiverStats stats_{};
};

inline bool isReliableResponse(MessageType type) {
  return type == MessageType::ACK ||
         type == MessageType::NACK ||
         type == MessageType::INIT_RESULT ||
         type == MessageType::EVENT;
}

inline bool isRequest(MessageType type) {
  const uint8_t raw = static_cast<uint8_t>(type);
  return raw >= 0x01u && raw <= 0x3Fu;
}

}  // namespace binary_link

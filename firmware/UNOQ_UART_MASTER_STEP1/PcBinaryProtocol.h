#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "BinaryLinkProtocol.h"

// Compact UNO Q -> PC monitoring transport.
// Mixed with the existing newline-delimited ASCII command/event stream:
//   0x00 | 0xA5 | COBS(version | type | frame_seq | payload_len | payload | CRC16) | 0x00
// The leading marker makes the binary frame unambiguous inside the mixed USB stream.
namespace pc_binary {

constexpr uint8_t kProtocolVersion = 1;
constexpr uint8_t kMarker = 0xA5;
constexpr uint8_t kDelimiter = 0x00;
constexpr size_t kHeaderSize = 5;  // version, type, frame_seq:u16, payload_len
constexpr size_t kCrcSize = 2;
constexpr size_t kMaxPayloadSize = 96;
constexpr size_t kMaxRawFrameSize = kHeaderSize + kMaxPayloadSize + kCrcSize;
constexpr size_t kMaxEncodedFrameSize =
    kMaxRawFrameSize + (kMaxRawFrameSize / 254u) + 1u;
constexpr size_t kMaxWireFrameSize = 2u + kMaxEncodedFrameSize + 1u;

constexpr uint8_t kTelemetryPayloadSize = 19;
constexpr uint8_t kTelemetryBatchMaxSamples = 4;
constexpr uint8_t kTelemetryBatchPayloadSize =
    1u + kTelemetryBatchMaxSamples * kTelemetryPayloadSize;
constexpr uint8_t kLinkDiagnosticsPayloadSize = 50;

enum class FrameType : uint8_t {
  TELEMETRY = 1,
  LINK_DIAGNOSTICS = 2,
  TELEMETRY_BATCH = 3,
};

inline uint16_t clampU16(uint32_t value) {
  return value > 65535u ? 65535u : static_cast<uint16_t>(value);
}

inline size_t encodeFrame(FrameType type, uint16_t frame_sequence,
                          const uint8_t* payload, uint8_t payload_length,
                          uint8_t* output, size_t output_capacity) {
  if (output == nullptr || output_capacity < 4 ||
      payload_length > kMaxPayloadSize ||
      (payload_length > 0 && payload == nullptr)) {
    return 0;
  }

  uint8_t raw[kMaxRawFrameSize]{};
  raw[0] = kProtocolVersion;
  raw[1] = static_cast<uint8_t>(type);
  raw[2] = static_cast<uint8_t>(frame_sequence & 0xFFu);
  raw[3] = static_cast<uint8_t>((frame_sequence >> 8) & 0xFFu);
  raw[4] = payload_length;
  if (payload_length > 0) memcpy(raw + kHeaderSize, payload, payload_length);

  size_t raw_length = kHeaderSize + payload_length;
  const uint16_t crc = binary_link::crc16CcittFalse(raw, raw_length);
  raw[raw_length++] = static_cast<uint8_t>(crc & 0xFFu);
  raw[raw_length++] = static_cast<uint8_t>((crc >> 8) & 0xFFu);

  uint8_t encoded[kMaxEncodedFrameSize]{};
  const size_t encoded_length = binary_link::cobsEncode(
      raw, raw_length, encoded, sizeof(encoded));
  const size_t wire_length = 2u + encoded_length + 1u;
  if (encoded_length == 0 || wire_length > output_capacity) return 0;

  output[0] = kDelimiter;
  output[1] = kMarker;
  memcpy(output + 2, encoded, encoded_length);
  output[2 + encoded_length] = kDelimiter;
  return wire_length;
}

}  // namespace pc_binary

namespace pc_binary {
constexpr uint8_t kEffortCommandType = 16;
constexpr uint8_t kEffortFlagStart = 0x01;
constexpr uint8_t kEffortFlagEnd = 0x02;
constexpr uint8_t kEffortFlagAbort = 0x04;

struct EffortCommand {
  uint16_t sequence = 0;
  int16_t effort_milli = 0;
  uint8_t flags = 0;
};

class InputReceiver {
 public:
  enum class Result : uint8_t { NONE, ASCII_BYTE, EFFORT, ERROR };

  Result feed(uint8_t value, uint8_t& ascii_value, EffortCommand& effort) {
    if (in_binary_) {
      if (value == kDelimiter) {
        in_binary_ = false;
        const Result result = decode(effort);
        length_ = 0;
        after_zero_ = true;
        return result;
      }
      if (length_ >= sizeof(encoded_)) {
        dropping_ = true;
        return Result::NONE;
      }
      if (!dropping_) encoded_[length_++] = value;
      return Result::NONE;
    }

    if (after_zero_) {
      if (value == kMarker) {
        after_zero_ = false;
        in_binary_ = true;
        dropping_ = false;
        length_ = 0;
        return Result::NONE;
      }
      if (value == kDelimiter) return Result::NONE;
      after_zero_ = false;
    }

    if (value == kDelimiter) {
      after_zero_ = true;
      return Result::NONE;
    }
    ascii_value = value;
    return Result::ASCII_BYTE;
  }

  void reset() {
    in_binary_ = false;
    after_zero_ = false;
    dropping_ = false;
    length_ = 0;
  }

 private:
  Result decode(EffortCommand& effort) {
    if (dropping_ || length_ == 0) return Result::ERROR;
    uint8_t raw[kMaxRawFrameSize]{};
    const size_t raw_length = binary_link::cobsDecode(
        encoded_, length_, raw, sizeof(raw));
    if (raw_length != kHeaderSize + 3u + kCrcSize) return Result::ERROR;
    if (raw[0] != kProtocolVersion || raw[1] != kEffortCommandType || raw[4] != 3u) {
      return Result::ERROR;
    }
    const uint16_t expected_crc = binary_link::crc16CcittFalse(raw, raw_length - 2u);
    const uint16_t received_crc = static_cast<uint16_t>(raw[raw_length - 2u]) |
        (static_cast<uint16_t>(raw[raw_length - 1u]) << 8u);
    if (expected_crc != received_crc) return Result::ERROR;
    effort.sequence = static_cast<uint16_t>(raw[2]) |
        (static_cast<uint16_t>(raw[3]) << 8u);
    effort.effort_milli = static_cast<int16_t>(
        static_cast<uint16_t>(raw[5]) | (static_cast<uint16_t>(raw[6]) << 8u));
    effort.flags = raw[7];
    if (effort.effort_milli < -1000 || effort.effort_milli > 1000) {
      return Result::ERROR;
    }
    return Result::EFFORT;
  }

  uint8_t encoded_[kMaxEncodedFrameSize]{};
  size_t length_ = 0;
  bool in_binary_ = false;
  bool after_zero_ = false;
  bool dropping_ = false;
};
}  // namespace pc_binary

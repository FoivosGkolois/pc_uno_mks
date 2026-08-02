#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

namespace pc_ascii {

// Maximum wire-frame size used by both boards. The UNO Q may use a larger
// local receive buffer without changing the wire protocol.
constexpr size_t kLineCapacity = 384;

inline uint16_t crc16CcittFalse(const uint8_t* data, size_t length) {
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                            : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

inline bool parseHex16(const char* text, uint16_t& value) {
  if (text == nullptr || strlen(text) != 4) return false;
  char* end = nullptr;
  const unsigned long parsed = strtoul(text, &end, 16);
  if (end == nullptr || *end != '\0' || parsed > 0xFFFFul) return false;
  value = static_cast<uint16_t>(parsed);
  return true;
}

struct CrcInspection {
  bool has_separator = false;
  bool expected_valid = false;
  size_t line_length = 0;
  size_t payload_length = 0;
  uint16_t expected = 0;
  uint16_t actual = 0;
};

inline CrcInspection inspectLineCrc(const char* line) {
  CrcInspection result;
  if (line == nullptr) return result;

  result.line_length = strlen(line);
  const char* last_comma = strrchr(line, ',');
  if (last_comma == nullptr) return result;

  result.has_separator = true;
  result.payload_length = static_cast<size_t>(last_comma - line);
  result.expected_valid = parseHex16(last_comma + 1, result.expected);
  result.actual = crc16CcittFalse(
      reinterpret_cast<const uint8_t*>(line), result.payload_length);
  return result;
}

inline bool validateLineCrc(char* line, char*& payload_without_crc) {
  if (line == nullptr) return false;
  char* last_comma = strrchr(line, ',');
  if (last_comma == nullptr) return false;

  uint16_t expected = 0;
  if (!parseHex16(last_comma + 1, expected)) return false;

  const size_t payload_length = static_cast<size_t>(last_comma - line);
  const uint16_t actual = crc16CcittFalse(
      reinterpret_cast<const uint8_t*>(line), payload_length);
  if (actual != expected) return false;

  *last_comma = '\0';
  payload_without_crc = line;
  return true;
}

enum class FeedResult : uint8_t {
  NONE = 0,
  LINE = 1,
  OVERFLOW = 2,
};

template <size_t Capacity>
class BasicLineReceiver {
 public:
  static_assert(Capacity >= 16, "Line receiver capacity is too small");

  FeedResult feed(uint8_t byte_value, char*& completed_line) {
    completed_line = nullptr;
    if (byte_value == '\r') return FeedResult::NONE;

    if (byte_value == '\n') {
      if (discarding_) {
        last_overflow_bytes_ = discarded_bytes_;
        length_ = 0;
        discarding_ = false;
        discarded_bytes_ = 0;
        return FeedResult::OVERFLOW;
      }
      if (length_ == 0) return FeedResult::NONE;
      buffer_[length_] = '\0';
      completed_line = buffer_;
      last_line_length_ = length_;
      length_ = 0;
      return FeedResult::LINE;
    }

    if (discarding_) {
      ++discarded_bytes_;
      return FeedResult::NONE;
    }

    if (length_ >= sizeof(buffer_) - 1) {
      discarding_ = true;
      discarded_bytes_ = length_ + 1;
      length_ = 0;
      return FeedResult::NONE;
    }

    buffer_[length_++] = static_cast<char>(byte_value);
    return FeedResult::NONE;
  }

  void reset() {
    length_ = 0;
    discarding_ = false;
    discarded_bytes_ = 0;
    last_line_length_ = 0;
    last_overflow_bytes_ = 0;
  }

  size_t currentLength() const { return length_; }
  size_t lastLineLength() const { return last_line_length_; }
  size_t lastOverflowBytes() const { return last_overflow_bytes_; }
  bool discarding() const { return discarding_; }
  static constexpr size_t capacity() { return Capacity; }

 private:
  char buffer_[Capacity]{};
  size_t length_ = 0;
  size_t discarded_bytes_ = 0;
  size_t last_line_length_ = 0;
  size_t last_overflow_bytes_ = 0;
  bool discarding_ = false;
};

using LineReceiver = BasicLineReceiver<kLineCapacity>;

inline char* nextCsvToken(char*& cursor) {
  if (cursor == nullptr) return nullptr;
  char* token = cursor;
  char* comma = strchr(cursor, ',');
  if (comma != nullptr) {
    *comma = '\0';
    cursor = comma + 1;
  } else {
    cursor = nullptr;
  }
  return token;
}

inline bool splitKeyValue(char* token, char*& key, char*& value) {
  if (token == nullptr) return false;
  char* equals = strchr(token, '=');
  if (equals == nullptr || equals == token || equals[1] == '\0') return false;
  *equals = '\0';
  key = token;
  value = equals + 1;
  return true;
}

inline bool parseUnsigned32(const char* text, uint32_t& value) {
  if (text == nullptr || *text == '\0' || *text == '-') return false;
  char* end = nullptr;
  const unsigned long parsed = strtoul(text, &end, 10);
  if (end == nullptr || *end != '\0') return false;
  value = static_cast<uint32_t>(parsed);
  return true;
}

inline bool parseSigned32(const char* text, int32_t& value) {
  if (text == nullptr || *text == '\0') return false;
  bool negative = false;
  const char* digits = text;
  if (*digits == '-' || *digits == '+') {
    negative = *digits == '-';
    ++digits;
  }
  if (*digits == '\0') return false;
  char* end = nullptr;
  const unsigned long parsed = strtoul(digits, &end, 10);
  if (end == nullptr || *end != '\0') return false;
  if ((!negative && parsed > 2147483647UL) ||
      (negative && parsed > 2147483648UL)) return false;
  if (negative && parsed == 2147483648UL) value = static_cast<int32_t>(-2147483647L - 1L);
  else value = negative ? -static_cast<int32_t>(parsed) : static_cast<int32_t>(parsed);
  return true;
}

inline bool copyText(char* destination, size_t capacity, const char* source) {
  if (destination == nullptr || capacity == 0 || source == nullptr) return false;
  const size_t length = strlen(source);
  if (length >= capacity) return false;
  memcpy(destination, source, length + 1);
  return true;
}

inline bool appendText(char* destination, size_t capacity, const char* text) {
  if (destination == nullptr || text == nullptr || capacity == 0) return false;
  const size_t current = strlen(destination);
  const size_t extra = strlen(text);
  if (current + extra >= capacity) return false;
  memcpy(destination + current, text, extra + 1);
  return true;
}

template <typename PortType>
inline bool writePayloadWithCrc(PortType& port, const char* payload) {
  if (payload == nullptr) return false;
  const size_t payload_length = strlen(payload);
  if (payload_length + 7 >= kLineCapacity) return false;
  const uint16_t crc = crc16CcittFalse(
      reinterpret_cast<const uint8_t*>(payload), payload_length);
  char line[kLineCapacity]{};
  const int length = snprintf(line, sizeof(line), "%s,%04X\n", payload, crc);
  if (length <= 0 || static_cast<size_t>(length) >= sizeof(line)) return false;
  return port.write(reinterpret_cast<const uint8_t*>(line),
                    static_cast<size_t>(length)) == static_cast<size_t>(length);
}

}  // namespace pc_ascii

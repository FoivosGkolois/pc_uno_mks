#include <cassert>
#include <cstdint>
#include <cstring>
#include <vector>
#include "BinaryLinkProtocol.h"

class MockPort {
 public:
  size_t write(const uint8_t* data, size_t length) {
    bytes.insert(bytes.end(), data, data + length);
    return length;
  }
  std::vector<uint8_t> bytes;
};

int main() {
  using namespace binary_link;
  static_assert(kMaxWireFrameSize <= 64, "wire frame exceeds bounded UART size");

  const uint8_t vector[] = {'1','2','3','4','5','6','7','8','9'};
  assert(crc16CcittFalse(vector, sizeof(vector)) == 0x29B1u);

  // COBS round trips all bounded payload lengths, including many zero bytes.
  for (size_t length = 1; length <= kMaxRawFrameSize; ++length) {
    uint8_t raw[kMaxRawFrameSize]{};
    for (size_t i = 0; i < length; ++i) {
      raw[i] = (i % 5 == 0) ? 0 : static_cast<uint8_t>((i * 37u + length) & 0xFFu);
    }
    uint8_t encoded[kMaxEncodedFrameSize]{};
    uint8_t decoded[kMaxRawFrameSize]{};
    const size_t encoded_length = cobsEncode(raw, length, encoded, sizeof(encoded));
    assert(encoded_length > 0);
    const size_t decoded_length = cobsDecode(
        encoded, encoded_length, decoded, sizeof(decoded));
    assert(decoded_length == length);
    assert(std::memcmp(raw, decoded, length) == 0);
  }

  uint8_t payload[8]{};
  Encoder e(payload, sizeof(payload));
  assert(e.putI16(-321));
  assert(e.putU16(654));
  assert(e.putU32(0x12345678u));

  MockPort port;
  assert(sendPacket(port, MessageType::CONTROL_CMD, 77, kControlFlagActive,
                    payload, static_cast<uint8_t>(e.size())));
  assert(port.bytes.size() <= kMaxWireFrameSize);
  assert(port.bytes.back() == kDelimiter);

  Receiver receiver;
  Packet packet;
  ReceiveResult result = ReceiveResult::NONE;
  for (uint8_t byte : port.bytes) result = receiver.feed(byte, packet);
  assert(result == ReceiveResult::PACKET);
  assert(packet.type == MessageType::CONTROL_CMD);
  assert(packet.sequence == 77);
  assert(packet.flags == kControlFlagActive);
  Decoder d(packet.payload, packet.payload_length);
  int16_t a = 0;
  uint16_t b = 0;
  uint32_t c = 0;
  assert(d.getI16(a) && d.getU16(b) && d.getU32(c) && d.finished());
  assert(a == -321 && b == 654 && c == 0x12345678u);

  // Maximum-size payload still produces one complete frame below 64 bytes.
  uint8_t max_payload[kMaxPayloadSize]{};
  for (size_t i = 0; i < sizeof(max_payload); ++i) {
    max_payload[i] = static_cast<uint8_t>(i * 11u);
  }
  MockPort max_port;
  assert(sendPacket(max_port, MessageType::TELEMETRY, 65535, 0,
                    max_payload, sizeof(max_payload)));
  assert(max_port.bytes.size() <= 50);

  // A corrupted frame is rejected, then the very next delimited frame is parsed.
  std::vector<uint8_t> damaged = port.bytes;
  damaged[3] ^= 0x20u;
  std::vector<uint8_t> stream = damaged;
  stream.insert(stream.end(), port.bytes.begin(), port.bytes.end());
  Receiver resync_receiver;
  size_t packets_seen = 0;
  size_t errors_seen = 0;
  for (uint8_t byte : stream) {
    const ReceiveResult r = resync_receiver.feed(byte, packet);
    if (r == ReceiveResult::PACKET) ++packets_seen;
    else if (r != ReceiveResult::NONE) ++errors_seen;
  }
  assert(errors_seen >= 1);
  assert(packets_seen == 1);
  assert(packet.sequence == 77);

  // Oversized garbage is dropped until the delimiter; the next frame recovers.
  Receiver overflow_receiver;
  for (size_t i = 0; i < kMaxEncodedFrameSize + 10; ++i) {
    overflow_receiver.feed(0x55, packet);
  }
  const ReceiveResult overflow_result = overflow_receiver.feed(kDelimiter, packet);
  assert(overflow_result == ReceiveResult::OVERFLOW_ERROR);
  ReceiveResult recovered = ReceiveResult::NONE;
  for (uint8_t byte : port.bytes) recovered = overflow_receiver.feed(byte, packet);
  assert(recovered == ReceiveResult::PACKET);
  return 0;
}

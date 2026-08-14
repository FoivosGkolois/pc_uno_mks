#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

class TwoWire {
 public:
  void begin() {}
  void setClock(uint32_t) {}
  void setWireTimeout(uint32_t, bool) {}
  void beginTransmission(uint8_t address) { current_address = address; tx.clear(); }
  size_t write(uint8_t value) { tx.push_back(value); return 1; }
  int endTransmission(bool = true) { return 0; }
  uint8_t requestFrom(uint8_t address, uint8_t length) {
    current_address = address;
    rx.clear();
    rx_index = 0;
    if (!tx.empty() && tx.front() == 0x0F && length == 1) {
      rx.push_back(0x6C);
      return 1;
    }
    for (uint8_t i = 0; i < length; ++i) rx.push_back(0);
    return length;
  }
  int read() {
    if (rx_index >= rx.size()) return -1;
    return rx[rx_index++];
  }

  uint8_t current_address = 0;
  std::vector<uint8_t> tx;
  std::vector<uint8_t> rx;
  size_t rx_index = 0;
};

extern TwoWire Wire1;

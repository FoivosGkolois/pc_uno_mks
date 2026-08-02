#pragma once
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

class DummyPort {
 public:
  size_t write(const uint8_t*, size_t length) { return length; }
};

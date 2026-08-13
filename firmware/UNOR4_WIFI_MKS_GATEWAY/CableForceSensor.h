#pragma once

#include <Arduino.h>
#include <math.h>
#include <stdint.h>

namespace cable_force_sensor {

constexpr uint8_t kPin = A3;
constexpr int kAdcBits = 10;
constexpr int kAdcMax = 1023;
constexpr float kFixedResistorOhm = 3300.0f;
constexpr float kKgToN = 9.80665f;

// Exact FSR lookup used by the current thesis-master cable-force path.
// Pairing is resistance [kOhm] -> force [kg].
constexpr size_t kLookupCount = 10;
constexpr float kResistanceKohm[kLookupCount] = {
    0.26f, 0.31f, 0.45f, 0.75f, 1.1f,
    2.1f, 3.3f, 6.3f, 10.0f, 30.0f};
constexpr float kForceKg[kLookupCount] = {
    10.0f, 7.0f, 4.0f, 2.0f, 1.0f,
    0.52f, 0.26f, 0.1f, 0.05f, 0.02f};

struct Reading {
  uint16_t raw_adc = 0;
  float force_N = 0.0f;
  bool valid = false;
};

inline float interpolateBelowLookupRangeKg(float raw_adc) {
  const float minimum_resistance_ohm =
      kResistanceKohm[kLookupCount - 1] * 1000.0f;
  const float first_calibrated_raw =
      static_cast<float>(kAdcMax) /
      (1.0f + minimum_resistance_ohm / kFixedResistorOhm);
  if (!isfinite(first_calibrated_raw) || first_calibrated_raw <= 0.0f) {
    return 0.0f;
  }
  float interpolation = raw_adc / first_calibrated_raw;
  if (interpolation < 0.0f) interpolation = 0.0f;
  if (interpolation > 1.0f) interpolation = 1.0f;
  return interpolation * kForceKg[kLookupCount - 1];
}

inline bool estimateForceN(int raw_adc, float& force_N) {
  force_N = 0.0f;
  if (raw_adc < 0 || raw_adc > kAdcMax) return false;
  if (raw_adc == 0) return true;
  if (raw_adc >= kAdcMax) {
    force_N = kForceKg[0] * kKgToN;
    return true;
  }

  const float raw = static_cast<float>(raw_adc);
  const float resistance_ohm =
      kFixedResistorOhm * (static_cast<float>(kAdcMax) / raw - 1.0f);
  if (!isfinite(resistance_ohm) || resistance_ohm < 0.0f) return false;

  const float highest_resistance_ohm =
      kResistanceKohm[kLookupCount - 1] * 1000.0f;
  float force_kg = 0.0f;
  if (resistance_ohm >= highest_resistance_ohm) {
    force_kg = interpolateBelowLookupRangeKg(raw);
  } else {
    bool found = false;
    for (size_t i = 0; i + 1 < kLookupCount; ++i) {
      const float r0 = kResistanceKohm[i] * 1000.0f;
      const float r1 = kResistanceKohm[i + 1] * 1000.0f;
      if (resistance_ohm >= r0 && resistance_ohm <= r1) {
        const float t = (logf(resistance_ohm) - logf(r0)) /
                        (logf(r1) - logf(r0));
        force_kg = expf(logf(kForceKg[i]) +
                        t * (logf(kForceKg[i + 1]) - logf(kForceKg[i])));
        found = true;
        break;
      }
    }
    if (!found && resistance_ohm <= kResistanceKohm[0] * 1000.0f) {
      force_kg = kForceKg[0];
    }
  }

  force_N = force_kg * kKgToN;
  return isfinite(force_N);
}

inline void begin() {
  analogReadResolution(kAdcBits);
  pinMode(kPin, INPUT);
}

inline Reading read() {
  Reading reading;
  const int raw = analogRead(kPin);
  if (raw < 0 || raw > kAdcMax) return reading;
  reading.raw_adc = static_cast<uint16_t>(raw);
  reading.valid = estimateForceN(raw, reading.force_N);
  return reading;
}

inline int32_t forceToMilliNewton(float force_N) {
  if (!isfinite(force_N)) return 0;
  const float scaled = force_N * 1000.0f;
  return scaled >= 0.0f
             ? static_cast<int32_t>(scaled + 0.5f)
             : static_cast<int32_t>(scaled - 0.5f);
}

}  // namespace cable_force_sensor

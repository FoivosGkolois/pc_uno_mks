#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdint.h>

// Monitoring-only two-IMU acquisition for the characterization tool.
//
// Hardware mapping copied from the thesis sensor stack:
//   - two Modulino Movement / LSM6DSOX devices on UNO R4 WiFi Wire1 (Qwiic)
//   - thigh address: 0x6A
//   - shank address: 0x6B
//
// This module NEVER gates motor output and NEVER changes the effort command.
// If an IMU becomes unavailable, the current sample is marked invalid and
// reconfiguration is attempted only while the gateway is in a safe idle state.
namespace knee_imu_sensor {

constexpr uint8_t kThighAddress = 0x6A;
constexpr uint8_t kShankAddress = 0x6B;
constexpr uint8_t kWhoAmIRegister = 0x0F;
constexpr uint8_t kWhoAmIValue = 0x6C;
constexpr uint8_t kCtrl1XlRegister = 0x10;
constexpr uint8_t kCtrl2GRegister = 0x11;
constexpr uint8_t kCtrl3CRegister = 0x12;
constexpr uint8_t kOutXLGRegister = 0x22;

constexpr uint32_t kI2cClockHz = 400000;
constexpr uint32_t kI2cTimeoutUs = 1500;
constexpr uint32_t kRetryIntervalMs = 1000;
constexpr uint8_t kReadFailureThreshold = 3;

constexpr float kAccelScaleGPerLsb = 0.000061f;     // +/-2 g
constexpr float kGyroScaleDpsPerLsb = 0.00875f;     // 250 dps

// Knee-angle estimator defaults copied from the thesis processing block.
constexpr int kRotationAxis = 0;                    // X rotation axis
constexpr float kGyroRateSign = 1.0f;
constexpr float kAccAxis1Sign = -1.0f;
constexpr float kAccAxis2Sign = 1.0f;
constexpr float kRelativeAngleSign = 1.0f;
constexpr float kStraightLegOffsetDeg = 0.0f;
constexpr float kGyroDeadbandDps = 1.0f;
constexpr float kFilterAlphaStable = 0.90f;
constexpr float kFilterAlphaDynamic = 0.975f;
constexpr float kAccFullTrustDeviationG = 0.06f;
constexpr float kAccNoTrustDeviationG = 0.30f;
constexpr float kMaxAccelCorrectionDeg = 10.0f;
constexpr float kMinValidDtS = 0.001f;
constexpr float kMaxValidDtS = 0.250f;
constexpr float kNominalDtS = 0.010f;

constexpr uint8_t kStatusThighConfigured = 1u << 0;
constexpr uint8_t kStatusThighReadOk = 1u << 1;
constexpr uint8_t kStatusShankConfigured = 1u << 2;
constexpr uint8_t kStatusShankReadOk = 1u << 3;
constexpr uint8_t kStatusKneeAngleValid = 1u << 4;

struct ImuMeasurement {
  bool ok = false;
  int16_t gx_raw = 0;
  int16_t gy_raw = 0;
  int16_t gz_raw = 0;
  int16_t ax_raw = 0;
  int16_t ay_raw = 0;
  int16_t az_raw = 0;

  float gx_dps = 0.0f;
  float gy_dps = 0.0f;
  float gz_dps = 0.0f;
  float ax_g = 0.0f;
  float ay_g = 0.0f;
  float az_g = 0.0f;
};

struct Sample {
  uint8_t status = 0;
  ImuMeasurement thigh;
  ImuMeasurement shank;
  float knee_angle_deg = 0.0f;
  float knee_speed_deg_s = 0.0f;
};

namespace detail {

bool thigh_configured = false;
bool shank_configured = false;
uint8_t thigh_failures = 0;
uint8_t shank_failures = 0;
uint32_t last_retry_ms = 0;

bool filter_initialized = false;
float thigh_angle_deg = 0.0f;
float shank_angle_deg = 0.0f;
bool relative_angle_initialized = false;
float unwrapped_relative_angle_deg = 0.0f;
uint32_t previous_timestamp_us = 0;

inline void resetAngleProcessor() {
  filter_initialized = false;
  thigh_angle_deg = 0.0f;
  shank_angle_deg = 0.0f;
  relative_angle_initialized = false;
  unwrapped_relative_angle_deg = 0.0f;
  previous_timestamp_us = 0;
}

inline bool writeRegister(uint8_t address, uint8_t reg, uint8_t value) {
  Wire1.beginTransmission(address);
  Wire1.write(reg);
  Wire1.write(value);
  return Wire1.endTransmission() == 0;
}

inline bool readRegisters(uint8_t address, uint8_t start_reg,
                          uint8_t* buffer, uint8_t length) {
  Wire1.beginTransmission(address);
  Wire1.write(start_reg);
  if (Wire1.endTransmission(false) != 0) return false;

  const uint8_t received = static_cast<uint8_t>(Wire1.requestFrom(address, length));
  if (received != length) return false;
  for (uint8_t i = 0; i < length; ++i) {
    buffer[i] = static_cast<uint8_t>(Wire1.read());
  }
  return true;
}

inline bool probeAndConfigure(uint8_t address) {
  Wire1.beginTransmission(address);
  if (Wire1.endTransmission() != 0) return false;

  uint8_t who = 0;
  if (!readRegisters(address, kWhoAmIRegister, &who, 1) || who != kWhoAmIValue) {
    return false;
  }

  // CTRL3_C: block data update + register auto-increment.
  if (!writeRegister(address, kCtrl3CRegister, 0x44)) return false;
  // CTRL1_XL: accelerometer 104 Hz, +/-2 g.
  if (!writeRegister(address, kCtrl1XlRegister, 0x40)) return false;
  // CTRL2_G: gyroscope 104 Hz, 250 dps.
  if (!writeRegister(address, kCtrl2GRegister, 0x40)) return false;
  return true;
}

inline int16_t littleEndianInt16(uint8_t low, uint8_t high) {
  return static_cast<int16_t>((static_cast<uint16_t>(high) << 8) | low);
}

inline ImuMeasurement readImu(uint8_t address, bool configured) {
  ImuMeasurement measurement;
  if (!configured) return measurement;

  uint8_t data[12]{};
  if (!readRegisters(address, kOutXLGRegister, data, sizeof(data))) return measurement;

  measurement.ok = true;
  measurement.gx_raw = littleEndianInt16(data[0], data[1]);
  measurement.gy_raw = littleEndianInt16(data[2], data[3]);
  measurement.gz_raw = littleEndianInt16(data[4], data[5]);
  measurement.ax_raw = littleEndianInt16(data[6], data[7]);
  measurement.ay_raw = littleEndianInt16(data[8], data[9]);
  measurement.az_raw = littleEndianInt16(data[10], data[11]);

  measurement.gx_dps = measurement.gx_raw * kGyroScaleDpsPerLsb;
  measurement.gy_dps = measurement.gy_raw * kGyroScaleDpsPerLsb;
  measurement.gz_dps = measurement.gz_raw * kGyroScaleDpsPerLsb;
  measurement.ax_g = measurement.ax_raw * kAccelScaleGPerLsb;
  measurement.ay_g = measurement.ay_raw * kAccelScaleGPerLsb;
  measurement.az_g = measurement.az_raw * kAccelScaleGPerLsb;
  return measurement;
}

inline float shortestAngleErrorDeg(float target_deg, float reference_deg) {
  float error = target_deg - reference_deg;
  while (error > 180.0f) error -= 360.0f;
  while (error < -180.0f) error += 360.0f;
  return error;
}

inline float unwrapNearReferenceDeg(float new_angle_deg, float reference_angle_deg) {
  return reference_angle_deg + shortestAngleErrorDeg(new_angle_deg, reference_angle_deg);
}

inline float accelerationNormG(const ImuMeasurement& imu) {
  return sqrtf(imu.ax_g * imu.ax_g + imu.ay_g * imu.ay_g + imu.az_g * imu.az_g);
}

inline float accelerationAngleDeg(const ImuMeasurement& imu) {
  float axis_1 = 0.0f;
  float axis_2 = 0.0f;
  if (kRotationAxis == 0) {
    axis_1 = kAccAxis1Sign * imu.ay_g;
    axis_2 = kAccAxis2Sign * imu.az_g;
  } else if (kRotationAxis == 2) {
    axis_1 = kAccAxis1Sign * imu.ay_g;
    axis_2 = kAccAxis2Sign * imu.ax_g;
  } else {
    axis_1 = kAccAxis1Sign * imu.az_g;
    axis_2 = kAccAxis2Sign * imu.ax_g;
  }
  return atan2f(axis_1, axis_2) * 57.2957795f;
}

inline float gyroRateForAxisDps(const ImuMeasurement& imu) {
  if (kRotationAxis == 0) return kGyroRateSign * imu.gx_dps;
  if (kRotationAxis == 2) return kGyroRateSign * imu.gz_dps;
  return kGyroRateSign * imu.gy_dps;
}

inline float applyDeadband(float value) {
  return fabsf(value) < kGyroDeadbandDps ? 0.0f : value;
}

inline float adaptiveAlpha(float accel_norm_g) {
  const float deviation = fabsf(accel_norm_g - 1.0f);
  if (deviation <= kAccFullTrustDeviationG) return kFilterAlphaStable;
  if (deviation >= kAccNoTrustDeviationG) return kFilterAlphaDynamic;
  const float ratio = (deviation - kAccFullTrustDeviationG) /
                      (kAccNoTrustDeviationG - kAccFullTrustDeviationG);
  return kFilterAlphaStable + ratio * (kFilterAlphaDynamic - kFilterAlphaStable);
}

inline float clampCorrection(float correction_deg) {
  if (correction_deg > kMaxAccelCorrectionDeg) return kMaxAccelCorrectionDeg;
  if (correction_deg < -kMaxAccelCorrectionDeg) return -kMaxAccelCorrectionDeg;
  return correction_deg;
}

inline float complementaryStep(float previous_deg, float accel_deg,
                               float gyro_dps, float accel_norm_g, float dt_s) {
  const float gyro_prediction = previous_deg + gyro_dps * dt_s;
  const float accel_unwrapped = unwrapNearReferenceDeg(accel_deg, gyro_prediction);
  float correction = shortestAngleErrorDeg(accel_unwrapped, gyro_prediction);
  correction = clampCorrection(correction);
  return gyro_prediction + (1.0f - adaptiveAlpha(accel_norm_g)) * correction;
}

inline float validDtS(uint32_t timestamp_us) {
  if (previous_timestamp_us == 0) return kNominalDtS;
  const float dt_s = static_cast<float>(static_cast<uint32_t>(
      timestamp_us - previous_timestamp_us)) / 1000000.0f;
  if (dt_s < kMinValidDtS || dt_s > kMaxValidDtS) return kNominalDtS;
  return dt_s;
}

inline bool estimateKneeAngle(const ImuMeasurement& thigh,
                              const ImuMeasurement& shank,
                              uint32_t timestamp_us,
                              float& knee_angle_deg,
                              float& knee_speed_deg_s) {
  if (!thigh.ok || !shank.ok) {
    resetAngleProcessor();
    return false;
  }

  const float thigh_acc_deg = accelerationAngleDeg(thigh);
  const float shank_acc_deg = accelerationAngleDeg(shank);
  const float thigh_gyro_dps = applyDeadband(gyroRateForAxisDps(thigh));
  const float shank_gyro_dps = applyDeadband(gyroRateForAxisDps(shank));
  knee_speed_deg_s = -kRelativeAngleSign * (shank_gyro_dps - thigh_gyro_dps);

  const float dt_s = validDtS(timestamp_us);
  if (!filter_initialized) {
    thigh_angle_deg = thigh_acc_deg;
    shank_angle_deg = shank_acc_deg;
    filter_initialized = true;
  } else {
    thigh_angle_deg = complementaryStep(
        thigh_angle_deg, thigh_acc_deg, thigh_gyro_dps, accelerationNormG(thigh), dt_s);
    shank_angle_deg = complementaryStep(
        shank_angle_deg, shank_acc_deg, shank_gyro_dps, accelerationNormG(shank), dt_s);
  }
  previous_timestamp_us = timestamp_us;

  const float wrapped_relative = shortestAngleErrorDeg(shank_angle_deg, thigh_angle_deg);
  if (!relative_angle_initialized) {
    unwrapped_relative_angle_deg = wrapped_relative;
    relative_angle_initialized = true;
  } else {
    unwrapped_relative_angle_deg = unwrapNearReferenceDeg(
        wrapped_relative, unwrapped_relative_angle_deg);
  }

  knee_angle_deg = kRelativeAngleSign * unwrapped_relative_angle_deg -
                   kStraightLegOffsetDeg;
  if (!isfinite(knee_angle_deg) || !isfinite(knee_speed_deg_s)) {
    resetAngleProcessor();
    knee_angle_deg = 0.0f;
    knee_speed_deg_s = 0.0f;
    return false;
  }
  return true;
}

inline void updateFailureState(bool read_ok, bool& configured, uint8_t& failures) {
  if (read_ok) {
    failures = 0;
    return;
  }
  if (!configured) return;
  if (failures < 255) ++failures;
  if (failures >= kReadFailureThreshold) configured = false;
}

}  // namespace detail

inline void begin() {
  Wire1.begin();
  Wire1.setClock(kI2cClockHz);
#if defined(ARDUINO_ARCH_RENESAS)
  Wire1.setWireTimeout(kI2cTimeoutUs, true);
#endif
  detail::thigh_configured = detail::probeAndConfigure(kThighAddress);
  detail::shank_configured = detail::probeAndConfigure(kShankAddress);
  detail::thigh_failures = 0;
  detail::shank_failures = 0;
  detail::last_retry_ms = millis();
  detail::resetAngleProcessor();
}

// Retry device configuration only when the caller explicitly says it is safe.
// This keeps recovery I2C traffic out of enabled motor operation.
inline void service(bool allow_reconfigure) {
  if (!allow_reconfigure) return;
  if (detail::thigh_configured && detail::shank_configured) return;
  const uint32_t now_ms = millis();
  if (static_cast<uint32_t>(now_ms - detail::last_retry_ms) < kRetryIntervalMs) return;
  detail::last_retry_ms = now_ms;

  if (!detail::thigh_configured) {
    detail::thigh_configured = detail::probeAndConfigure(kThighAddress);
    detail::thigh_failures = 0;
  }
  if (!detail::shank_configured) {
    detail::shank_configured = detail::probeAndConfigure(kShankAddress);
    detail::shank_failures = 0;
  }
  if (detail::thigh_configured && detail::shank_configured) {
    detail::resetAngleProcessor();
  }
}

inline Sample read(uint32_t timestamp_us) {
  Sample sample;
  sample.thigh = detail::readImu(kThighAddress, detail::thigh_configured);
  sample.shank = detail::readImu(kShankAddress, detail::shank_configured);

  detail::updateFailureState(
      sample.thigh.ok, detail::thigh_configured, detail::thigh_failures);
  detail::updateFailureState(
      sample.shank.ok, detail::shank_configured, detail::shank_failures);

  if (detail::thigh_configured) sample.status |= kStatusThighConfigured;
  if (sample.thigh.ok) sample.status |= kStatusThighReadOk;
  if (detail::shank_configured) sample.status |= kStatusShankConfigured;
  if (sample.shank.ok) sample.status |= kStatusShankReadOk;

  if (detail::estimateKneeAngle(sample.thigh, sample.shank, timestamp_us,
                                sample.knee_angle_deg, sample.knee_speed_deg_s)) {
    sample.status |= kStatusKneeAngleValid;
  }
  return sample;
}

inline bool thighConfigured() { return detail::thigh_configured; }
inline bool shankConfigured() { return detail::shank_configured; }

inline int32_t milliDegrees(float degrees) {
  return static_cast<int32_t>(lroundf(degrees * 1000.0f));
}

}  // namespace knee_imu_sensor

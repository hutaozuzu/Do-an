#pragma once

#include <cstddef>
#include <cstdint>

namespace ackermann_proto {

constexpr uint8_t SYNC_BYTE_1 = 0xAA;
constexpr uint8_t TYPE_TELEMETRY = 0x55;
constexpr uint8_t TYPE_COMMAND = 0x56;

constexpr uint8_t TEL_FLAG_ZUPT        = (1u << 0);
constexpr uint8_t TEL_FLAG_IMU_VALID   = (1u << 1);
constexpr uint8_t TEL_FLAG_FAILSAFE    = (1u << 2);
constexpr uint8_t TEL_FLAG_STEER_LIMIT = (1u << 3);

constexpr uint8_t CMD_FLAG_ENABLE      = (1u << 0);
constexpr uint8_t CMD_FLAG_ESTOP       = (1u << 1);
constexpr uint8_t CMD_FLAG_RESET_ODOM  = (1u << 2);

struct __attribute__((packed)) TelemetryPacket {
  uint8_t header[2];
  uint16_t seq;
  uint32_t stamp_ms;
  int32_t enc_steer;
  int32_t enc_left;
  int32_t enc_right;
  float v_left_mps;
  float v_right_mps;
  float steer_rad;
  float q_imu[4];
  float gyro_z_rps;
  float lin_acc_x_mps2;
  uint8_t flags;
  uint8_t crc8;
};

struct __attribute__((packed)) CommandPacket {
  uint8_t header[2];
  uint16_t seq;
  float v_ref_mps;
  float omega_ref_rps;
  uint8_t flags;
  uint8_t crc8;
};

inline uint8_t computeCrc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      if (crc & 0x80) {
        crc = static_cast<uint8_t>((crc << 1) ^ 0x07);
      } else {
        crc = static_cast<uint8_t>(crc << 1);
      }
    }
  }
  return crc;
}

}  // namespace ackermann_proto

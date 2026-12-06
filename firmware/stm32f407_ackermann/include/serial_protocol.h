#pragma once

#include <stdint.h>
#include <stddef.h>

// Shared packed binary protocol between STM32F407 Discovery and Laptop ROS 2 Bridge

namespace ackermann_proto {

constexpr uint8_t SYNC_BYTE_1 = 0xAA;
constexpr uint8_t TYPE_TELEMETRY = 0x55;
constexpr uint8_t TYPE_COMMAND = 0x56;

// Telemetry flags bitmask
constexpr uint8_t TEL_FLAG_ZUPT         = (1u << 0);
constexpr uint8_t TEL_FLAG_IMU_VALID    = (1u << 1);
constexpr uint8_t TEL_FLAG_FAILSAFE     = (1u << 2);
constexpr uint8_t TEL_FLAG_STEER_LIMIT  = (1u << 3);

// Command flags bitmask
constexpr uint8_t CMD_FLAG_ENABLE       = (1u << 0);
constexpr uint8_t CMD_FLAG_ESTOP        = (1u << 1);
constexpr uint8_t CMD_FLAG_RESET_ODOM   = (1u << 2);

struct __attribute__((packed)) TelemetryPacket {
  uint8_t header[2];       // 0xAA, 0x55
  uint16_t seq;            // Rolling packet counter
  uint32_t stamp_ms;       // MCU millis()
  int32_t enc_steer;       // Total quadrature steering counts
  int32_t enc_left;        // Total quadrature rear-left counts
  int32_t enc_right;       // Total quadrature rear-right counts
  float v_left_mps;        // Filtered rear-left wheel speed [m/s]
  float v_right_mps;       // Filtered rear-right wheel speed [m/s]
  float steer_rad;         // Current steering angle delta [rad]
  float q_imu[4];          // IMU quaternion (x, y, z, w)
  float gyro_z_rps;        // IMU yaw angular velocity [rad/s]
  float lin_acc_x_mps2;    // IMU forward linear acceleration [m/s^2]
  uint8_t flags;           // TEL_FLAG_*
  uint8_t crc8;            // CRC-8/MAXIM or polynomial 0x07 over bytes [0 .. sizeof-2]
};

struct __attribute__((packed)) CommandPacket {
  uint8_t header[2];       // 0xAA, 0x56
  uint16_t seq;            // Rolling command counter
  float v_ref_mps;         // Target forward velocity [m/s]
  float omega_ref_rps;     // Target angular velocity [rad/s]
  uint8_t flags;           // CMD_FLAG_*
  uint8_t crc8;            // CRC-8 over bytes [0 .. sizeof-2]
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

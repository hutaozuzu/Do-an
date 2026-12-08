#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "ackermann_fgo_bringup/pose2d.hpp"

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

static_assert(sizeof(TelemetryPacket) == 58, "TelemetryPacket must be 58 packed bytes");
static_assert(sizeof(CommandPacket) == 14, "CommandPacket must be 14 packed bytes");

inline CommandPacket packCommandPacket(uint16_t seq,
                                       float v_ref_mps,
                                       float omega_ref_rps,
                                       uint8_t flags) {
  CommandPacket pkt{};
  pkt.header[0] = SYNC_BYTE_1;
  pkt.header[1] = TYPE_COMMAND;
  pkt.seq = seq;
  pkt.v_ref_mps = v_ref_mps;
  pkt.omega_ref_rps = omega_ref_rps;
  pkt.flags = flags;
  pkt.crc8 = computeCrc8(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);
  return pkt;
}

inline bool decodeTelemetryPacket(const uint8_t* data, size_t len, TelemetryPacket& out) {
  if (data == nullptr || len < sizeof(TelemetryPacket)) {
    return false;
  }
  if (data[0] != SYNC_BYTE_1 || data[1] != TYPE_TELEMETRY) {
    return false;
  }
  if (computeCrc8(data, sizeof(TelemetryPacket) - 1) != data[sizeof(TelemetryPacket) - 1]) {
    return false;
  }
  std::memcpy(&out, data, sizeof(TelemetryPacket));
  return true;
}

struct FusedTelemetryStep {
  bool zupt{false};
  bool imu_valid{false};
  double vx{0.0};
  double steer{0.0};
  double omega_steer{0.0};
  double omega_imu{0.0};
  double slip_residual_omega{0.0};
  double w_odom{1.0};
  double omega_fused{0.0};
};

inline FusedTelemetryStep fuseTelemetryAndIntegrateOdom(const TelemetryPacket& pkt,
                                                        double wheel_base,
                                                        double sigma_omega_blend,
                                                        double dt_sec,
                                                        double& io_x,
                                                        double& io_y,
                                                        double& io_yaw) {
  FusedTelemetryStep res;
  res.zupt = (pkt.flags & TEL_FLAG_ZUPT) != 0;
  res.imu_valid = (pkt.flags & TEL_FLAG_IMU_VALID) != 0;
  res.vx = res.zupt ? 0.0
                    : 0.5 * (static_cast<double>(pkt.v_left_mps) +
                             static_cast<double>(pkt.v_right_mps));
  res.steer = static_cast<double>(pkt.steer_rad);
  res.omega_steer = res.zupt ? 0.0 : (res.vx / wheel_base) * std::tan(res.steer);
  res.omega_imu = static_cast<double>(pkt.gyro_z_rps);

  res.omega_fused = res.omega_steer;
  if (res.imu_valid) {
    res.slip_residual_omega = std::abs(res.omega_steer - res.omega_imu);
    const double denom = 2.0 * sigma_omega_blend * sigma_omega_blend;
    res.w_odom = 0.35 * std::exp(-(res.slip_residual_omega * res.slip_residual_omega) / denom);
    res.omega_fused =
        res.zupt ? 0.0 : (res.w_odom * res.omega_steer + (1.0 - res.w_odom) * res.omega_imu);
  }

  if (dt_sec > 0.0 && dt_sec < 0.25) {
    const double mid_yaw = io_yaw + 0.5 * res.omega_fused * dt_sec;
    io_x += res.vx * std::cos(mid_yaw) * dt_sec;
    io_y += res.vx * std::sin(mid_yaw) * dt_sec;
    io_yaw = ackermann_common::normalizeAngle(io_yaw + res.omega_fused * dt_sec);
  }
  return res;
}

}  // namespace ackermann_proto

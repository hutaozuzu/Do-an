#pragma once

#include <cmath>
#include <cstdlib>

namespace adis16488 {

struct ImuSample {
  double roll_rad{0.0};
  double pitch_rad{0.0};
  double yaw_rad{0.0};
  double wx_rps{0.0};
  double wy_rps{0.0};
  double wz_rps{0.0};
  double ax_mps2{0.0};
  double ay_mps2{0.0};
  double az_mps2{0.0};
};

/// Parse one ASCII payload line from IMU-ADIS16488 J4 (between 0x0A start and 0x0D stop).
/// Supports default 9-field ($DATOP 1110) and 12-field ($DATOP 1111, with mag) frames:
///   roll pitch yaw wx wy wz ax ay az [mx my mz]
/// Units: angles 0.001 deg, gyro 0.001 deg/s, accel 0.1 mg.
inline bool parseAdis16488Line(const char* line, ImuSample& out, bool ned_to_enu = true) {
  if (line == nullptr) {
    return false;
  }

  long v[12] = {};
  int count = 0;
  const char* p = line;
  while (*p != '\0') {
    while (*p == ' ' || *p == '\t') ++p;
    if (*p == '\0') break;
    if (count >= 12) return false;
    char* end = nullptr;
    v[count] = std::strtol(p, &end, 10);
    if (end == p || (*end != '\0' && *end != ' ' && *end != '\t')) {
      return false;
    }
    ++count;
    p = end;
  }

  if (count != 9 && count != 12) {
    return false;
  }

  // Trust-boundary range check against ADIS16488 datasheet limits (no CRC byte in protocol)
  if (std::labs(v[0]) > 185000L || std::labs(v[1]) > 95000L || std::labs(v[2]) > 185000L ||
      std::labs(v[3]) > 460000L || std::labs(v[4]) > 460000L || std::labs(v[5]) > 460000L ||
      std::labs(v[6]) > 85000L  || std::labs(v[7]) > 85000L  || std::labs(v[8]) > 85000L) {
    return false;
  }

  constexpr double kMdegToRad = 1e-3 * M_PI / 180.0;
  constexpr double kTenthMgToMps2 = 1e-4 * 9.80665;
  const double sgn = ned_to_enu ? -1.0 : 1.0;

  // ADIS16488 PCB axes (PDF p.2): X forward, Y right, Z down (FRD).
  // Verified on live unit: stationary flat reads az ≈ +1.0g, nose-up (pitch>0) reads ax < 0,
  // right-down (roll>0) reads ay > 0 -> raw accel is gravity-positive (-specific_force in FRD).
  // Converting to ROS 2 REP-103 FLU (X fwd, Y left, Z up, specific force +g on +Z):
  //   angles/gyro: (+x, -y, -z)
  //   accel:       f_FLU = R_FRD2FLU * (-a_raw) = (-ax_raw, +ay_raw, +az_raw)
  out.roll_rad  = static_cast<double>(v[0]) * kMdegToRad;
  out.pitch_rad = sgn * static_cast<double>(v[1]) * kMdegToRad;
  out.yaw_rad   = sgn * static_cast<double>(v[2]) * kMdegToRad;

  out.wx_rps = static_cast<double>(v[3]) * kMdegToRad;
  out.wy_rps = sgn * static_cast<double>(v[4]) * kMdegToRad;
  out.wz_rps = sgn * static_cast<double>(v[5]) * kMdegToRad;

  out.ax_mps2 = sgn * static_cast<double>(v[6]) * kTenthMgToMps2;
  out.ay_mps2 = static_cast<double>(v[7]) * kTenthMgToMps2;
  out.az_mps2 = static_cast<double>(v[8]) * kTenthMgToMps2;
  return true;
}

}  // namespace adis16488

#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <vector>

#include <Eigen/Dense>

namespace ackermann_deskew {

inline double normalizeAngle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

struct TimedPose2D {
  double stamp_sec{0.0};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

inline bool interpolatePose(const std::deque<TimedPose2D>& buf, double t_sec, TimedPose2D& out) {
  if (buf.empty()) {
    return false;
  }
  if (buf.size() == 1 || t_sec <= buf.front().stamp_sec) {
    out = buf.front();
    out.stamp_sec = t_sec;
    return true;
  }
  if (t_sec >= buf.back().stamp_sec) {
    out = buf.back();
    out.stamp_sec = t_sec;
    return true;
  }

  auto it = std::lower_bound(
      buf.begin(), buf.end(), t_sec,
      [](const TimedPose2D& entry, double t) { return entry.stamp_sec < t; });
  if (it == buf.begin()) {
    out = *it;
    out.stamp_sec = t_sec;
    return true;
  }

  const TimedPose2D& b = *it;
  const TimedPose2D& a = *(it - 1);
  const double dt = b.stamp_sec - a.stamp_sec;
  const double alpha = (dt > 1e-6) ? std::clamp((t_sec - a.stamp_sec) / dt, 0.0, 1.0) : 0.0;

  out.stamp_sec = t_sec;
  out.x = a.x + alpha * (b.x - a.x);
  out.y = a.y + alpha * (b.y - a.y);
  out.yaw = normalizeAngle(a.yaw + alpha * normalizeAngle(b.yaw - a.yaw));
  return true;
}

/// Deskew an entire 2D LaserScan into the laser frame at scan_ref_sec (msg.header.stamp).
/// Supports signed time_increment_sec (negative for CW-to-CCW remapped lasers like LD06/LD19)
/// and accounts for the base_footprint -> laser_frame lever arm (laser_x, laser_y, laser_yaw).
inline std::vector<float> deskewScanToStartFrame(
    const std::vector<float>& raw_ranges,
    float angle_min,
    float angle_increment,
    float range_min,
    float range_max,
    double scan_ref_sec,
    double time_increment_sec,
    const std::deque<TimedPose2D>& odom_buf,
    std::vector<Eigen::Vector2d>* out_points_in_ref_laser = nullptr,
    double laser_in_base_x = 0.0,
    double laser_in_base_y = 0.0,
    double laser_in_base_yaw = 0.0,
    const std::vector<float>* raw_intensities = nullptr,
    std::vector<float>* out_intensities = nullptr) {
  const size_t n = raw_ranges.size();
  const float inf_val = std::numeric_limits<float>::infinity();
  std::vector<float> out_ranges(n, inf_val);
  const bool remap_int = (raw_intensities != nullptr && out_intensities != nullptr &&
                          raw_intensities->size() == n);
  if (remap_int) {
    out_intensities->assign(n, 0.0f);
  }
  if (out_points_in_ref_laser) {
    out_points_in_ref_laser->clear();
    out_points_in_ref_laser->reserve(n);
  }
  if (n == 0 || odom_buf.empty()) {
    if (remap_int) *out_intensities = *raw_intensities;
    return raw_ranges;
  }

  TimedPose2D base_ref;
  if (!interpolatePose(odom_buf, scan_ref_sec, base_ref)) {
    if (remap_int) *out_intensities = *raw_intensities;
    return raw_ranges;
  }

  auto baseToLaserWorld = [&](const TimedPose2D& bp, double& lx, double& ly, double& lyaw) {
    const double cb = std::cos(bp.yaw);
    const double sb = std::sin(bp.yaw);
    lx = bp.x + cb * laser_in_base_x - sb * laser_in_base_y;
    ly = bp.y + sb * laser_in_base_x + cb * laser_in_base_y;
    lyaw = normalizeAngle(bp.yaw + laser_in_base_yaw);
  };

  double ref_x = 0.0, ref_y = 0.0, ref_yaw = 0.0;
  baseToLaserWorld(base_ref, ref_x, ref_y, ref_yaw);
  const double c_ref = std::cos(ref_yaw);
  const double s_ref = std::sin(ref_yaw);

  for (size_t i = 0; i < n; ++i) {
    const float r = raw_ranges[i];
    if (!std::isfinite(r) || r < range_min || r > range_max) {
      continue;
    }

    const double t_beam = scan_ref_sec + static_cast<double>(i) * time_increment_sec;
    TimedPose2D base_i;
    interpolatePose(odom_buf, t_beam, base_i);

    double li_x = 0.0, li_y = 0.0, li_yaw = 0.0;
    baseToLaserWorld(base_i, li_x, li_y, li_yaw);

    const double ang_i = static_cast<double>(angle_min) +
                         static_cast<double>(i) * static_cast<double>(angle_increment);
    const double lx = static_cast<double>(r) * std::cos(ang_i);
    const double ly = static_cast<double>(r) * std::sin(ang_i);

    // Transform beam endpoint to world (odom) at t_beam, then back into laser frame at scan_ref_sec
    const double ci = std::cos(li_yaw);
    const double si = std::sin(li_yaw);
    const double wx = li_x + ci * lx - si * ly;
    const double wy = li_y + si * lx + ci * ly;

    const double dx = wx - ref_x;
    const double dy = wy - ref_y;
    const double rx = c_ref * dx + s_ref * dy;
    const double ry = -s_ref * dx + c_ref * dy;

    if (out_points_in_ref_laser) {
      out_points_in_ref_laser->emplace_back(rx, ry);
    }

    const float r_corr = static_cast<float>(std::hypot(rx, ry));
    if (r_corr < range_min || r_corr > range_max) {
      continue;
    }
    double ang_corr = std::atan2(ry, rx) - static_cast<double>(angle_min);
    while (ang_corr < 0.0) ang_corr += 2.0 * M_PI;
    while (ang_corr >= 2.0 * M_PI) ang_corr -= 2.0 * M_PI;

    const int bin = static_cast<int>(std::llround(ang_corr / static_cast<double>(angle_increment))) %
                    static_cast<int>(n);
    const size_t b_idx = static_cast<size_t>(bin < 0 ? bin + static_cast<int>(n) : bin);
    if (r_corr < out_ranges[b_idx]) {
      out_ranges[b_idx] = r_corr;
      if (remap_int) {
        (*out_intensities)[b_idx] = (*raw_intensities)[i];
      }
    }
  }

  return out_ranges;
}

/// Mask LiDAR beams whose endpoint in base_footprint falls inside the robot's own chassis box
/// (e.g. onboard Laptop, frame posts, cables behind the LiDAR) with quiet_NaN so costmaps,
/// SLAM, and collision_monitor neither mark the robot itself as "Start occupied" nor falsely
/// raytrace free space through occluded angles.
inline void maskRobotFootprintHits(
    std::vector<float>& ranges,
    float angle_min,
    float angle_increment,
    float range_min,
    float range_max,
    double laser_in_base_x,
    double laser_in_base_y,
    double laser_in_base_yaw,
    double x_min,
    double x_max,
    double y_min,
    double y_max) {
  const double cl = std::cos(laser_in_base_yaw);
  const double sl = std::sin(laser_in_base_yaw);
  const float nan_val = std::numeric_limits<float>::quiet_NaN();
  for (size_t i = 0; i < ranges.size(); ++i) {
    const float r = ranges[i];
    if (!std::isfinite(r) || r < range_min || r > range_max) {
      continue;
    }
    const double ang = static_cast<double>(angle_min) +
                       static_cast<double>(i) * static_cast<double>(angle_increment);
    const double lx = static_cast<double>(r) * std::cos(ang);
    const double ly = static_cast<double>(r) * std::sin(ang);
    const double bx = laser_in_base_x + cl * lx - sl * ly;
    const double by = laser_in_base_y + sl * lx + cl * ly;
    if (bx >= x_min && bx <= x_max && by >= y_min && by <= y_max) {
      ranges[i] = nan_val;
    }
  }
}

}  // namespace ackermann_deskew

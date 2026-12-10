#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

#include <gtsam/geometry/Pose2.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include "ackermann_fgo_bringup/pose2d.hpp"

namespace ackermann_fgo {

using ackermann_common::Pose2D;
using ackermann_common::betweenPose;
using ackermann_common::composePose;
using ackermann_common::normalizeAngle;

struct TimedPose2D {
  double stamp_sec{0.0};
  Pose2D pose;
  double vx{0.0};
  double omega_z{0.0};
  double lin_acc_x{0.0};
};

struct GridConfig {
  double resolution{0.05};
  int width{1600};   // 80m x 80m outdoor/indoor grid
  int height{1600};
  double origin_x{-40.025};
  double origin_y{-40.025};
};

struct CsmResult {
  bool matched{false};
  Pose2D pose;
  double hit_ratio{0.0};
  double score{0.0};
  double min_eigenvalue{0.0};
  bool degenerate{false};
};

struct SlipAdaptiveResult {
  double odom_sigma_scale{1.0};
  double nhc_sigma{0.015};
  double accel_residual{0.0};
  double yaw_rate_residual{0.0};
  double lateral_accel{0.0};
};

inline SlipAdaptiveResult computeSlipAdaptiveCovariance(
    double vx, double a_odom_x, double a_imu_x,
    double omega_odom, double omega_imu, bool have_imu) {
  SlipAdaptiveResult res;
  if (!have_imu) {
    return res;
  }
  res.accel_residual = std::abs(a_odom_x - a_imu_x);
  res.yaw_rate_residual = std::abs(omega_odom - omega_imu);
  res.lateral_accel = std::abs(vx * omega_imu);

  // Relax odometry stiffness during sudden acceleration, hard braking, or cornering slip
  const double slip_index =
      0.6 * res.accel_residual + 1.8 * res.yaw_rate_residual + 0.5 * res.lateral_accel;
  res.odom_sigma_scale = std::clamp(1.0 + 1.5 * slip_index, 1.0, 8.0);
  // NHC stays tight ("solid steel") during low lateral acceleration and softens under high sideslip
  res.nhc_sigma = std::clamp(0.012 + 0.04 * res.lateral_accel + 0.05 * res.yaw_rate_residual,
                             0.012, 0.25);
  return res;
}

inline bool interpolateOdomPose(
    const std::deque<TimedPose2D>& buf,
    double target_stamp_sec,
    Pose2D& out_pose,
    double& out_vx,
    double& out_omega_z,
    double& out_lin_acc_x,
    double max_staleness_sec = std::numeric_limits<double>::infinity()) {
  if (buf.empty()) return false;
  if (target_stamp_sec <= buf.front().stamp_sec) {
    if (buf.front().stamp_sec - target_stamp_sec > max_staleness_sec) return false;
    out_pose = buf.front().pose;
    out_vx = buf.front().vx;
    out_omega_z = buf.front().omega_z;
    out_lin_acc_x = buf.front().lin_acc_x;
    return true;
  }
  if (target_stamp_sec >= buf.back().stamp_sec) {
    if (target_stamp_sec - buf.back().stamp_sec > max_staleness_sec) return false;
    out_pose = buf.back().pose;
    out_vx = buf.back().vx;
    out_omega_z = buf.back().omega_z;
    out_lin_acc_x = buf.back().lin_acc_x;
    return true;
  }

  auto it = std::lower_bound(
      buf.begin(), buf.end(), target_stamp_sec,
      [](const TimedPose2D& entry, double t) { return entry.stamp_sec < t; });
  if (it == buf.begin()) {
    out_pose = it->pose;
    out_vx = it->vx;
    out_omega_z = it->omega_z;
    out_lin_acc_x = it->lin_acc_x;
    return true;
  }

  const TimedPose2D& b = *it;
  const TimedPose2D& a = *(it - 1);
  if ((target_stamp_sec - a.stamp_sec > max_staleness_sec) ||
      (b.stamp_sec - target_stamp_sec > max_staleness_sec)) {
    return false;
  }
  const double dt = b.stamp_sec - a.stamp_sec;
  const double alpha = (dt > 1e-6) ? std::clamp((target_stamp_sec - a.stamp_sec) / dt, 0.0, 1.0) : 0.0;

  out_pose.x = a.pose.x + alpha * (b.pose.x - a.pose.x);
  out_pose.y = a.pose.y + alpha * (b.pose.y - a.pose.y);
  out_pose.theta = normalizeAngle(a.pose.theta + alpha * normalizeAngle(b.pose.theta - a.pose.theta));
  out_vx = a.vx + alpha * (b.vx - a.vx);
  out_omega_z = a.omega_z + alpha * (b.omega_z - a.omega_z);
  out_lin_acc_x = a.lin_acc_x + alpha * (b.lin_acc_x - a.lin_acc_x);
  return true;
}

inline void stampScanPointsToGrid(const std::vector<Eigen::Vector2d>& scan_points_base,
                                  const Pose2D& pose,
                                  const GridConfig& grid,
                                  std::vector<float>& log_odds,
                                  float occ_value = 3.0f) {
  const double c = std::cos(pose.theta);
  const double s = std::sin(pose.theta);
  const double inv_res = 1.0 / grid.resolution;
  for (const auto& p : scan_points_base) {
    const double wx = pose.x + c * p.x() - s * p.y();
    const double wy = pose.y + s * p.x() + c * p.y();
    const int gx = static_cast<int>(std::floor((wx - grid.origin_x) * inv_res));
    const int gy = static_cast<int>(std::floor((wy - grid.origin_y) * inv_res));
    if (gx >= 0 && gx < grid.width && gy >= 0 && gy < grid.height) {
      log_odds[static_cast<size_t>(gy) * static_cast<size_t>(grid.width) +
               static_cast<size_t>(gx)] = occ_value;
    }
  }
}

/// Multi-resolution Correlative Scan Matching (Coarse 0.04m/0.025rad -> Fine 0.005m/0.005rad)
/// with 3x3 Gaussian scoring kernel and 2D spatial covariance degeneracy detection.
inline CsmResult matchScanToGridCSM(const std::vector<Eigen::Vector2d>& scan_points_base,
                                    const std::vector<float>& log_odds,
                                    const GridConfig& grid,
                                    const Pose2D& init_map_pose,
                                    double search_xy = 0.24,
                                    double search_theta = 0.14) {
  CsmResult res;
  res.pose = init_map_pose;
  if (scan_points_base.size() < 15 ||
      log_odds.size() != static_cast<size_t>(grid.width) * static_cast<size_t>(grid.height)) {
    return res;
  }

  std::vector<Eigen::Vector2d> pts;
  const size_t stride = std::max<size_t>(1, scan_points_base.size() / 110);
  pts.reserve(scan_points_base.size() / stride + 1);
  for (size_t i = 0; i < scan_points_base.size(); i += stride) {
    pts.push_back(scan_points_base[i]);
  }

  const double inv_res = 1.0 / grid.resolution;
  const double inv_n = 1.0 / static_cast<double>(pts.size());
  const double inv_two_sig2 = 1.0 / (2.0 * grid.resolution * grid.resolution);
  constexpr float kOccThresh = 0.30f;

  std::vector<Eigen::Vector2d> rot_pts(pts.size());
  auto evalRotated = [&](double px, double py, double pth, double& out_hit_ratio) -> double {
    double score_sum = 0.0;
    int hits = 0;

    for (const auto& rp : rot_pts) {
      const double wx = px + rp.x();
      const double wy = py + rp.y();
      const int gx = static_cast<int>(std::floor((wx - grid.origin_x) * inv_res));
      const int gy = static_cast<int>(std::floor((wy - grid.origin_y) * inv_res));
      if (gx < 1 || gx >= grid.width - 1 || gy < 1 || gy >= grid.height - 1) {
        continue;
      }
      double best_pt_score = 0.0;
      for (int oy = -1; oy <= 1; ++oy) {
        const size_t row = static_cast<size_t>(gy + oy) * static_cast<size_t>(grid.width);
        for (int ox = -1; ox <= 1; ++ox) {
          const int nx = gx + ox;
          if (log_odds[row + static_cast<size_t>(nx)] > kOccThresh) {
            const double cx = grid.origin_x + (nx + 0.5) * grid.resolution;
            const double cy = grid.origin_y + (gy + oy + 0.5) * grid.resolution;
            const double d2 = (wx - cx) * (wx - cx) + (wy - cy) * (wy - cy);
            best_pt_score = std::max(best_pt_score, std::exp(-d2 * inv_two_sig2));
          }
        }
      }
      if (best_pt_score > 0.0) {
        score_sum += best_pt_score;
        if (best_pt_score > 0.35) {
          ++hits;
        }
      }
    }

    out_hit_ratio = static_cast<double>(hits) * inv_n;
    const double dx = px - init_map_pose.x;
    const double dy = py - init_map_pose.y;
    const double dth = normalizeAngle(pth - init_map_pose.theta);
    return score_sum * inv_n - 0.015 * (dx * dx + dy * dy) - 0.015 * (dth * dth);
  };

  auto rotatePts = [&](double th) {
    const double c = std::cos(th);
    const double s = std::sin(th);
    for (size_t i = 0; i < pts.size(); ++i) {
      rot_pts[i].x() = c * pts[i].x() - s * pts[i].y();
      rot_pts[i].y() = s * pts[i].x() + c * pts[i].y();
    }
  };

  // 1. Coarse Search (0.04m, 0.025rad) — rotate scan once per heading angle
  double best_score = -1e9;
  double best_hit_ratio = 0.0;
  Pose2D coarse_best = init_map_pose;

  constexpr double coarse_xy_step = 0.04;
  constexpr double coarse_th_step = 0.025;
  for (double dth = -search_theta; dth <= search_theta + 1e-6; dth += coarse_th_step) {
    const double th = normalizeAngle(init_map_pose.theta + dth);
    rotatePts(th);
    for (double dy = -search_xy; dy <= search_xy + 1e-6; dy += coarse_xy_step) {
      for (double dx = -search_xy; dx <= search_xy + 1e-6; dx += coarse_xy_step) {
        double hr = 0.0;
        const double sc = evalRotated(init_map_pose.x + dx, init_map_pose.y + dy, th, hr);
        if (sc > best_score) {
          best_score = sc;
          best_hit_ratio = hr;
          coarse_best = Pose2D{init_map_pose.x + dx, init_map_pose.y + dy, th};
        }
      }
    }
  }

  // 2. Fine Search (0.005m, 0.005rad)
  Pose2D fine_best = coarse_best;
  constexpr double fine_xy_range = 0.030;
  constexpr double fine_xy_step = 0.005;
  constexpr double fine_th_range = 0.020;
  constexpr double fine_th_step = 0.005;

  for (double dth = -fine_th_range; dth <= fine_th_range + 1e-6; dth += fine_th_step) {
    const double th = normalizeAngle(coarse_best.theta + dth);
    rotatePts(th);
    for (double dy = -fine_xy_range; dy <= fine_xy_range + 1e-6; dy += fine_xy_step) {
      for (double dx = -fine_xy_range; dx <= fine_xy_range + 1e-6; dx += fine_xy_step) {
        double hr = 0.0;
        const double sc = evalRotated(coarse_best.x + dx, coarse_best.y + dy, th, hr);
        if (sc > best_score) {
          best_score = sc;
          best_hit_ratio = hr;
          fine_best = Pose2D{coarse_best.x + dx, coarse_best.y + dy, th};
        }
      }
    }
  }

  // 3. Geometric Degeneracy Check via Spatial Covariance Eigenvalues
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const auto& p : pts) mean += p;
  mean *= inv_n;

  Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
  for (const auto& p : pts) {
    const Eigen::Vector2d d = p - mean;
    cov.noalias() += d * d.transpose();
  }
  cov *= inv_n;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(cov);

  res.pose = fine_best;
  res.hit_ratio = best_hit_ratio;
  res.score = best_score;
  res.min_eigenvalue = eig.eigenvalues()(0);
  res.degenerate = (res.min_eigenvalue < 0.25);
  res.matched = (best_hit_ratio >= 0.38);
  return res;
}

inline bool shouldAcceptLoopClosureCandidate(size_t new_id,
                                             size_t old_id,
                                             double new_cum_dist,
                                             double old_cum_dist,
                                             double euclid_dist,
                                             int min_keyframe_gap = 35,
                                             double min_travel_dist = 6.0,
                                             double max_search_radius = 1.8) {
  const size_t effective_gap = static_cast<size_t>(std::max(1, min_keyframe_gap));
  if (new_id < old_id || (new_id - old_id) < effective_gap) return false;
  if ((new_cum_dist - old_cum_dist) < min_travel_dist) return false;
  return euclid_dist <= max_search_radius;
}

inline bool shouldRebuildFullGrid(bool loop_closed,
                                  double max_shift_m,
                                  double shift_thresh_m = 0.12) {
  return loop_closed || (max_shift_m > shift_thresh_m);
}

inline bool shouldPublishOccupancyGrid(bool force_publish,
                                       bool has_published_map,
                                       double elapsed_since_last_pub_sec,
                                       double min_period_sec = 0.5) {
  if (force_publish || !has_published_map) return true;
  return elapsed_since_last_pub_sec < 0.0 || elapsed_since_last_pub_sec >= min_period_sec;
}

// ============================================================================
// Custom GTSAM Factors for Ackermann Kinematics & Wheel Slip Estimation
// ============================================================================

/// Ternary Kinematic-Slip Factor connecting (X_{k-1}, X_k, S_k)
/// where S_k = [kappa (longitudinal slip), beta (lateral slip), alpha_w (yaw slip)]^T
class KinematicSlipFactor
    : public gtsam::NoiseModelFactorN<gtsam::Pose2, gtsam::Pose2, gtsam::Vector3> {
public:
  using Base = gtsam::NoiseModelFactorN<gtsam::Pose2, gtsam::Pose2, gtsam::Vector3>;

  KinematicSlipFactor() = default;

  KinematicSlipFactor(gtsam::Key x1_key, gtsam::Key x2_key, gtsam::Key slip_key,
                      const Pose2D& odom_delta, const gtsam::SharedNoiseModel& model)
      : Base(model, x1_key, x2_key, slip_key), odom_delta_(odom_delta) {}

  ~KinematicSlipFactor() override = default;

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return boost::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new KinematicSlipFactor(*this)));
  }

  gtsam::Vector evaluateError(const gtsam::Pose2& x1,
                              const gtsam::Pose2& x2,
                              const gtsam::Vector3& s,
                              boost::optional<gtsam::Matrix&> H1 = boost::none,
                              boost::optional<gtsam::Matrix&> H2 = boost::none,
                              boost::optional<gtsam::Matrix&> H3 = boost::none) const override {
    gtsam::Matrix3 D_hx_x1, D_hx_x2;
    const gtsam::Pose2 hx = gtsam::traits<gtsam::Pose2>::Between(
        x1, x2, H1 ? &D_hx_x1 : nullptr, H2 ? &D_hx_x2 : nullptr);

    const double hat_x = (1.0 - s(0)) * odom_delta_.x;
    const double hat_y = odom_delta_.y + s(1) * odom_delta_.x;
    const double hat_th = normalizeAngle((1.0 - s(2)) * odom_delta_.theta);
    const gtsam::Pose2 hat_T(hat_x, hat_y, hat_th);

    gtsam::Matrix3 H_local_hat, H_local_hx;
    const gtsam::Vector3 err = gtsam::traits<gtsam::Pose2>::Local(
        hat_T, hx, H3 ? &H_local_hat : nullptr, (H1 || H2) ? &H_local_hx : nullptr);

    if (H1) {
      *H1 = H_local_hx * D_hx_x1;
    }
    if (H2) {
      *H2 = H_local_hx * D_hx_x2;
    }
    if (H3) {
      // Tangent coordinates xi of hat_T: [dx, dy] rotated by R(-hat_th), dth unchanged
      const double c = std::cos(hat_th);
      const double si = std::sin(hat_th);
      gtsam::Matrix3 R_inv_se2;
      R_inv_se2 << c, si, 0.0,
                  -si, c, 0.0,
                   0.0, 0.0, 1.0;

      gtsam::Matrix3 D_euclid_s;
      D_euclid_s << -odom_delta_.x, 0.0, 0.0,
                     0.0, odom_delta_.x, 0.0,
                     0.0, 0.0, -odom_delta_.theta;

      *H3 = H_local_hat * (R_inv_se2 * D_euclid_s);
    }

    return err;
  }

private:
  Pose2D odom_delta_;
};

/// Ackermann Non-Holonomic Constraint (NHC) Factor: enforces minimal lateral motion (v_y ≈ 0)
/// at the rear axle center between consecutive keyframes X_{k-1} and X_k.
class AckermannNhcFactor : public gtsam::NoiseModelFactorN<gtsam::Pose2, gtsam::Pose2> {
public:
  using Base = gtsam::NoiseModelFactorN<gtsam::Pose2, gtsam::Pose2>;

  AckermannNhcFactor() = default;

  AckermannNhcFactor(gtsam::Key x1_key, gtsam::Key x2_key,
                     const gtsam::SharedNoiseModel& model)
      : Base(model, x1_key, x2_key) {}

  ~AckermannNhcFactor() override = default;

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return boost::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new AckermannNhcFactor(*this)));
  }

  gtsam::Vector evaluateError(const gtsam::Pose2& x1,
                              const gtsam::Pose2& x2,
                              boost::optional<gtsam::Matrix&> H1 = boost::none,
                              boost::optional<gtsam::Matrix&> H2 = boost::none) const override {
    gtsam::Matrix3 D_hx_x1, D_hx_x2;
    const gtsam::Pose2 hx = gtsam::traits<gtsam::Pose2>::Between(
        x1, x2, H1 ? &D_hx_x1 : nullptr, H2 ? &D_hx_x2 : nullptr);

    if (H1 || H2) {
      Eigen::Matrix<double, 1, 3> J_y;
      J_y << std::sin(hx.theta()), std::cos(hx.theta()), 0.0;
      if (H1) {
        *H1 = J_y * D_hx_x1;
      }
      if (H2) {
        *H2 = J_y * D_hx_x2;
      }
    }

    gtsam::Vector1 err;
    err << hx.y();
    return err;
  }
};

}  // namespace ackermann_fgo

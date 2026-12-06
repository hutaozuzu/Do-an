#include <cmath>
#include <deque>
#include <limits>
#include <vector>

#include <gtest/gtest.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include "ackermann_fgo_bringup/adis16488_parser.hpp"
#include "ackermann_fgo_bringup/scan_deskew.hpp"
#include "ackermann_fgo_slam/fgo_core.hpp"

using gtsam::symbol_shorthand::S;
using gtsam::symbol_shorthand::X;

using ackermann_fgo::AckermannNhcFactor;
using ackermann_fgo::CsmResult;
using ackermann_fgo::GridConfig;
using ackermann_fgo::KinematicSlipFactor;
using ackermann_fgo::Pose2D;
using ackermann_fgo::computeSlipAdaptiveCovariance;
using ackermann_fgo::matchScanToGridCSM;
using ackermann_fgo::normalizeAngle;
using ackermann_fgo::shouldAcceptLoopClosureCandidate;

namespace {

std::vector<Eigen::Vector2d> makeRoomScan(const Pose2D& pose, double min_xy = -3.0, double max_xy = 3.0) {
  std::vector<Eigen::Vector2d> world_pts;
  for (double s = min_xy; s <= max_xy; s += 0.05) world_pts.emplace_back(s, min_xy);
  for (double s = min_xy; s <= max_xy; s += 0.05) world_pts.emplace_back(max_xy, s);
  for (double s = max_xy; s >= min_xy; s -= 0.05) world_pts.emplace_back(s, max_xy);
  for (double s = max_xy; s >= min_xy; s -= 0.05) world_pts.emplace_back(min_xy, s);

  const double c = std::cos(-pose.theta);
  const double s = std::sin(-pose.theta);
  std::vector<Eigen::Vector2d> local_pts;
  for (const auto& wp : world_pts) {
    const double dx = wp.x() - pose.x;
    const double dy = wp.y() - pose.y;
    local_pts.emplace_back(c * dx - s * dy, s * dx + c * dy);
  }
  return local_pts;
}

void stampPointsIntoGrid(const std::vector<Eigen::Vector2d>& local_pts,
                         const Pose2D& pose,
                         const GridConfig& cfg,
                         std::vector<float>& log_odds) {
  const double c = std::cos(pose.theta);
  const double s = std::sin(pose.theta);
  for (const auto& p : local_pts) {
    const double wx = pose.x + c * p.x() - s * p.y();
    const double wy = pose.y + s * p.x() + c * p.y();
    const int gx = static_cast<int>(std::floor((wx - cfg.origin_x) / cfg.resolution));
    const int gy = static_cast<int>(std::floor((wy - cfg.origin_y) / cfg.resolution));
    if (gx >= 0 && gx < cfg.width && gy >= 0 && gy < cfg.height) {
      log_odds[static_cast<size_t>(gy) * static_cast<size_t>(cfg.width) + static_cast<size_t>(gx)] = 3.0f;
    }
  }
}

}  // namespace

TEST(AckermannFgoTest, PerRayDeskewCorrectsHighSpeed10KmhMotionSkew) {
  // Simulate vehicle driving forward at v = 2.78 m/s (10 km/h) during a 100 ms LiDAR rotation (27.8 cm travel)
  constexpr int kBins = 504;
  constexpr double kScanTime = 0.10;
  constexpr double kTimeInc = kScanTime / kBins;
  constexpr double kVx = 2.78;
  constexpr double kWallX = 5.0;  // Vertical wall at world x = 5.0 m

  std::deque<ackermann_deskew::TimedPose2D> odom_buf;
  for (int i = 0; i <= 20; ++i) {
    const double t = 10.0 + i * 0.01;
    odom_buf.push_back(ackermann_deskew::TimedPose2D{t, kVx * (t - 10.0), 0.0, 0.0});
  }

  const float angle_inc = static_cast<float>((2.0 * M_PI) / kBins);
  std::vector<float> raw_ranges(kBins, std::numeric_limits<float>::infinity());
  for (int i = 0; i < kBins; ++i) {
    const double ang = static_cast<double>(i) * angle_inc;
    if (std::cos(ang) > 0.25) {
      const double t_beam = 10.0 + i * kTimeInc;
      const double robot_x = kVx * (t_beam - 10.0);
      const double range = (kWallX - robot_x) / std::cos(ang);
      if (range >= 0.15 && range <= 12.0) {
        raw_ranges[static_cast<size_t>(i)] = static_cast<float>(range);
      }
    }
  }

  std::vector<Eigen::Vector2d> pts;
  ackermann_deskew::deskewScanToStartFrame(
      raw_ranges, 0.0f, angle_inc, 0.15f, 12.0f, 10.0, kTimeInc, odom_buf, &pts);

  ASSERT_GT(pts.size(), 100u);
  for (const auto& p : pts) {
    // At scan start t = 10.0, robot_x = 0.0, so every deskewed wall point must align cleanly on x = 5.0 m
    EXPECT_NEAR(p.x(), kWallX, 0.02);
  }
}

TEST(AckermannFgoTest, KinematicSlipAndNhcJacobiansMatchNumericalDerivatives) {
  auto noise3 = gtsam::noiseModel::Isotropic::Sigma(3, 0.05);
  const Pose2D odom_delta{0.50, 0.0, 0.15};
  KinematicSlipFactor slip_factor(X(0), X(1), S(1), odom_delta, noise3);

  const gtsam::Pose2 x1(1.0, 2.0, 0.30);
  const gtsam::Pose2 x2(1.42, 2.18, 0.42);
  const gtsam::Vector3 s(0.12, -0.04, 0.10);

  gtsam::Matrix H1, H2, H3;
  slip_factor.evaluateError(x1, x2, s, H1, H2, H3);

  auto fn1 = [&](const gtsam::Pose2& p) { return slip_factor.evaluateError(p, x2, s); };
  auto fn2 = [&](const gtsam::Pose2& p) { return slip_factor.evaluateError(x1, p, s); };
  auto fn3 = [&](const gtsam::Vector3& sv) { return slip_factor.evaluateError(x1, x2, sv); };

  const gtsam::Matrix numH1 = gtsam::numericalDerivative11<gtsam::Vector, gtsam::Pose2>(fn1, x1, 1e-6);
  const gtsam::Matrix numH2 = gtsam::numericalDerivative11<gtsam::Vector, gtsam::Pose2>(fn2, x2, 1e-6);
  const gtsam::Matrix numH3 = gtsam::numericalDerivative11<gtsam::Vector, gtsam::Vector3>(fn3, s, 1e-6);

  EXPECT_TRUE(H1.isApprox(numH1, 1e-5));
  EXPECT_TRUE(H2.isApprox(numH2, 1e-5));
  EXPECT_TRUE(H3.isApprox(numH3, 1e-5));

  auto noise1 = gtsam::noiseModel::Isotropic::Sigma(1, 0.02);
  AckermannNhcFactor nhc_factor(X(0), X(1), noise1);
  gtsam::Matrix N1, N2;
  nhc_factor.evaluateError(x1, x2, N1, N2);

  auto nfn1 = [&](const gtsam::Pose2& p) { return nhc_factor.evaluateError(p, x2); };
  auto nfn2 = [&](const gtsam::Pose2& p) { return nhc_factor.evaluateError(x1, p); };
  const gtsam::Matrix numN1 = gtsam::numericalDerivative11<gtsam::Vector, gtsam::Pose2>(nfn1, x1, 1e-6);
  const gtsam::Matrix numN2 = gtsam::numericalDerivative11<gtsam::Vector, gtsam::Pose2>(nfn2, x2, 1e-6);

  EXPECT_TRUE(N1.isApprox(numN1, 1e-5));
  EXPECT_TRUE(N2.isApprox(numN2, 1e-5));
}

TEST(AckermannFgoTest, SlipStateFactorRecoversLongitudinalSlipUnderWheelspin) {
  // Odometry claims 1.0 m step while scan matching observes only 0.70 m (kappa = +0.30 wheelspin)
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values init;

  auto prior_noise = gtsam::noiseModel::Isotropic::Sigma(3, 1e-4);
  graph.add(gtsam::PriorFactor<gtsam::Pose2>(X(0), gtsam::Pose2(0.0, 0.0, 0.0), prior_noise));

  auto slip_weak = gtsam::noiseModel::Isotropic::Sigma(3, 1.0);
  graph.add(gtsam::PriorFactor<gtsam::Vector3>(S(1), gtsam::Vector3::Zero(), slip_weak));

  auto odom_noise = gtsam::noiseModel::Isotropic::Sigma(3, 0.02);
  graph.add(KinematicSlipFactor(X(0), X(1), S(1), Pose2D{1.0, 0.0, 0.0}, odom_noise));

  auto scan_noise = gtsam::noiseModel::Isotropic::Sigma(3, 0.01);
  graph.add(gtsam::BetweenFactor<gtsam::Pose2>(X(0), X(1), gtsam::Pose2(0.70, 0.0, 0.0), scan_noise));

  init.insert(X(0), gtsam::Pose2(0.0, 0.0, 0.0));
  init.insert(X(1), gtsam::Pose2(0.75, 0.0, 0.0));
  init.insert(S(1), gtsam::Vector3(0.0, 0.0, 0.0));

  gtsam::LevenbergMarquardtOptimizer opt(graph, init);
  const gtsam::Values result = opt.optimize();

  const gtsam::Pose2 x1_est = result.at<gtsam::Pose2>(X(1));
  const gtsam::Vector3 s1_est = result.at<gtsam::Vector3>(S(1));

  EXPECT_NEAR(x1_est.x(), 0.70, 0.02);
  EXPECT_NEAR(s1_est(0), 0.30, 0.02);  // Recovered 30% longitudinal slip
}

TEST(AckermannFgoTest, MultiResCsmRecoversPoseAndDetectsCorridorDegeneracy) {
  GridConfig cfg;
  cfg.resolution = 0.05;
  cfg.width = 480;
  cfg.height = 480;
  cfg.origin_x = -12.025;
  cfg.origin_y = -12.025;
  std::vector<float> log_odds(static_cast<size_t>(cfg.width * cfg.height), 0.0f);

  const Pose2D ref_pose{0.0, 0.0, 0.0};
  stampPointsIntoGrid(makeRoomScan(ref_pose), ref_pose, cfg, log_odds);

  const Pose2D true_pose{0.28, -0.16, 0.14};
  const auto cur_scan = makeRoomScan(true_pose);
  const Pose2D noisy_guess{0.18, -0.08, 0.06};

  const CsmResult res = matchScanToGridCSM(cur_scan, log_odds, cfg, noisy_guess, 0.20, 0.14);
  ASSERT_TRUE(res.matched);
  EXPECT_FALSE(res.degenerate);
  EXPECT_NEAR(res.pose.x, true_pose.x, 0.025);
  EXPECT_NEAR(res.pose.y, true_pose.y, 0.025);
  EXPECT_NEAR(normalizeAngle(res.pose.theta - true_pose.theta), 0.0, 0.02);

  // Straight narrow wall/corridor should trigger geometric degeneracy (lambda_min < 0.25)
  std::vector<Eigen::Vector2d> wall_pts;
  for (double x = -3.0; x <= 3.0; x += 0.05) {
    wall_pts.emplace_back(x, 1.0);
  }
  const CsmResult deg = matchScanToGridCSM(wall_pts, log_odds, cfg, ref_pose, 0.08, 0.04);
  EXPECT_TRUE(deg.degenerate);

  // Check slip-adaptive covariance inflation during wheelspin/cornering
  const auto slip = computeSlipAdaptiveCovariance(2.5, 0.4, -1.2, 0.2, 0.9, true);
  EXPECT_GT(slip.odom_sigma_scale, 3.0);
  EXPECT_GT(slip.nhc_sigma, 0.05);

  EXPECT_FALSE(shouldAcceptLoopClosureCandidate(24, 12, 4.8, 2.4, 2.4));
  EXPECT_TRUE(shouldAcceptLoopClosureCandidate(55, 10, 11.0, 2.0, 1.2));
}

TEST(AckermannFgoTest, PerRayDeskewHandlesClockwiseLd06FlippedToCcwAndLeverArm) {
  // Simulate LD06 CW sweep flipped into CCW bins: bin 0 measured at t_end (10.10 s),
  // negative time_increment = -0.10 / 504, while robot drives and rotates with 0.52 m laser lever arm.
  constexpr int kBins = 504;
  constexpr double kScanTime = 0.10;
  constexpr double kTimeInc = -kScanTime / kBins;
  constexpr double kTStart = 10.0;
  constexpr double kTEnd = kTStart + kScanTime;
  constexpr double kVx = 1.5;
  constexpr double kOmega = 0.8;
  constexpr double kLaserX = 0.52;
  constexpr double kWallX = 5.0;

  std::deque<ackermann_deskew::TimedPose2D> odom_buf;
  for (int i = 0; i <= 25; ++i) {
    const double t = kTStart - 0.02 + i * 0.01;
    const double dt = t - kTStart;
    odom_buf.push_back(ackermann_deskew::TimedPose2D{t, kVx * dt, 0.0, kOmega * dt});
  }

  const float angle_inc = static_cast<float>((2.0 * M_PI) / kBins);
  std::vector<float> raw_ranges(kBins, std::numeric_limits<float>::infinity());
  std::vector<float> raw_int(kBins, 0.0f);
  for (int i = 0; i < kBins; ++i) {
    const double t_beam = kTEnd + i * kTimeInc;  // i=0 -> t_end, i=503 -> t_start
    const double dt = t_beam - kTStart;
    const double bx = kVx * dt;
    const double byaw = kOmega * dt;
    const double lx = bx + kLaserX * std::cos(byaw);
    const double lyaw = byaw;
    const double ang_local = static_cast<double>(i) * angle_inc;
    const double ang_world = lyaw + ang_local;
    if (std::cos(ang_world) > 0.35) {
      const double range = (kWallX - lx) / std::cos(ang_world);
      if (range >= 0.15 && range <= 12.0) {
        raw_ranges[static_cast<size_t>(i)] = static_cast<float>(range);
        raw_int[static_cast<size_t>(i)] = 200.0f;
      }
    }
  }

  std::vector<Eigen::Vector2d> pts;
  std::vector<float> out_int;
  const auto out_ranges = ackermann_deskew::deskewScanToStartFrame(
      raw_ranges, 0.0f, angle_inc, 0.15f, 12.0f, kTEnd, kTimeInc,
      odom_buf, &pts, kLaserX, 0.0, 0.0, &raw_int, &out_int);

  // Transform deskewed laser-frame points at t_end back to world and confirm wall aligns at x = 5.0 m
  const double end_yaw = kOmega * kScanTime;
  const double end_lx = kVx * kScanTime + kLaserX * std::cos(end_yaw);
  const double end_ly = kLaserX * std::sin(end_yaw);
  ASSERT_GT(pts.size(), 80u);
  for (const auto& p : pts) {
    const double wx = end_lx + std::cos(end_yaw) * p.x() - std::sin(end_yaw) * p.y();
    EXPECT_NEAR(wx, kWallX, 0.025);
  }
  int matched_int = 0;
  for (size_t i = 0; i < out_ranges.size(); ++i) {
    if (std::isfinite(out_ranges[i])) {
      EXPECT_FLOAT_EQ(out_int[i], 200.0f);
      ++matched_int;
    }
  }
  EXPECT_GT(matched_int, 80);
}

TEST(AckermannFgoTest, LoopClosureLocalSubmapRecoversDriftedPose) {
  GridConfig cfg;
  cfg.resolution = 0.05;
  cfg.width = 480;
  cfg.height = 480;
  cfg.origin_x = -12.0;
  cfg.origin_y = -12.0;
  std::vector<float> local_submap(static_cast<size_t>(cfg.width * cfg.height), 0.0f);

  const Pose2D old_pose{0.0, 0.0, 0.0};
  ackermann_fgo::stampScanPointsToGrid(makeRoomScan(old_pose), old_pose, cfg, local_submap, 3.0f);

  const Pose2D true_return{0.05, -0.04, 0.03};
  const Pose2D drifted_guess{0.42, -0.22, 0.14};  // 0.41 m drifted pose
  const CsmResult res = matchScanToGridCSM(
      makeRoomScan(true_return), local_submap, cfg, drifted_guess, 0.50, 0.25);

  ASSERT_TRUE(res.matched);
  EXPECT_FALSE(res.degenerate);
  EXPECT_NEAR(res.pose.x, true_return.x, 0.03);
  EXPECT_NEAR(res.pose.y, true_return.y, 0.03);
  EXPECT_NEAR(normalizeAngle(res.pose.theta - true_return.theta), 0.0, 0.025);
}

TEST(AckermannFgoTest, Adis16488ParserDecodes9And12FieldFramesAndRejectsCorruptLines) {
  adis16488::ImuSample s;
  // 9-field ($DATOP 1110) matching verified ADIS16488 FRD (+1g upright on +Z_down):
  // roll=10 deg, pitch=20 deg, yaw=90 deg, wz=45 deg/s, ax=-0.1g, ay=+0.1g, az=+1g
  ASSERT_TRUE(adis16488::parseAdis16488Line(
      "0010000 0020000 0090000 0000000 0000000 0045000 -01000 01000 10000", s, true));
  EXPECT_NEAR(s.roll_rad, 10.0 * M_PI / 180.0, 1e-6);
  EXPECT_NEAR(s.pitch_rad, -20.0 * M_PI / 180.0, 1e-6);
  EXPECT_NEAR(s.yaw_rad, -90.0 * M_PI / 180.0, 1e-6);
  EXPECT_NEAR(s.wz_rps, -45.0 * M_PI / 180.0, 1e-6);
  EXPECT_NEAR(s.ax_mps2, 0.980665, 1e-4);
  EXPECT_NEAR(s.ay_mps2, 0.980665, 1e-4);
  EXPECT_NEAR(s.az_mps2, 9.80665, 1e-4);

  // 12-field ($DATOP 1111 with mag)
  ASSERT_TRUE(adis16488::parseAdis16488Line(
      "0 0 -15000 0 0 -10000 -1000 0 10000 100 200 300", s, true));
  EXPECT_NEAR(s.yaw_rad, 15.0 * M_PI / 180.0, 1e-6);
  EXPECT_NEAR(s.ax_mps2, 0.980665, 1e-4);
  EXPECT_NEAR(s.az_mps2, 9.80665, 1e-4);

  // Reject truncated, text reply, and out-of-range lines
  EXPECT_FALSE(adis16488::parseAdis16488Line("DATOP: 1110", s, true));
  EXPECT_FALSE(adis16488::parseAdis16488Line("100 200 300 400 500", s, true));
  EXPECT_FALSE(adis16488::parseAdis16488Line("999999 0 0 0 0 0 0 0 0", s, true));
}

TEST(AckermannFgoTest, MaskRobotFootprintHitsStripsSelfHitsAndKeepsExternalWalls) {
  // 4 beams at 0, +90, 180, -90 deg from laser at base=(0.52, 0, 0)
  std::vector<float> ranges = {
      1.50f,  // 0 deg -> base (2.02, 0.00): external front wall (keep)
      0.50f,  // +90 deg -> base (0.52, +0.50): external left wall (keep)
      0.30f,  // 180 deg -> base (0.22, 0.00): onboard laptop inside chassis (mask -> NaN)
      0.20f,  // -90 deg -> base (0.52, -0.20): chassis edge inside footprint (mask -> NaN)
  };
  ackermann_deskew::maskRobotFootprintHits(
      ranges, 0.0f, static_cast<float>(M_PI / 2.0), 0.15f, 12.0f,
      0.52, 0.0, 0.0, -0.20, 0.84, -0.31, 0.31);
  EXPECT_NEAR(ranges[0], 1.50f, 1e-5f);
  EXPECT_NEAR(ranges[1], 0.50f, 1e-5f);
  EXPECT_TRUE(std::isnan(ranges[2]));
  EXPECT_TRUE(std::isnan(ranges[3]));
}

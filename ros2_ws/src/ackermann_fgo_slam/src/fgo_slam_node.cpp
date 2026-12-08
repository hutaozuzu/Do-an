#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include <gtsam/geometry/Pose2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "ackermann_fgo_slam/fgo_core.hpp"

using gtsam::symbol_shorthand::S;
using gtsam::symbol_shorthand::X;

using ackermann_fgo::AckermannNhcFactor;
using ackermann_fgo::CsmResult;
using ackermann_fgo::GridConfig;
using ackermann_fgo::KinematicSlipFactor;
using ackermann_fgo::Pose2D;
using ackermann_fgo::SlipAdaptiveResult;
using ackermann_fgo::TimedPose2D;
using ackermann_fgo::betweenPose;
using ackermann_fgo::composePose;
using ackermann_fgo::computeSlipAdaptiveCovariance;
using ackermann_fgo::interpolateOdomPose;
using ackermann_fgo::matchScanToGridCSM;
using ackermann_fgo::normalizeAngle;
using ackermann_fgo::shouldAcceptLoopClosureCandidate;
using ackermann_fgo::shouldPublishOccupancyGrid;
using ackermann_fgo::shouldRebuildFullGrid;
using ackermann_fgo::stampScanPointsToGrid;

namespace {

inline gtsam::Pose2 toGtsamPose(const Pose2D& p) {
  return gtsam::Pose2(p.x, p.y, p.theta);
}

inline Pose2D fromGtsamPose(const gtsam::Pose2& p) {
  return Pose2D{p.x(), p.y(), normalizeAngle(p.theta())};
}

struct Keyframe {
  size_t id{0};
  Pose2D odom_pose;
  Pose2D opt_pose;
  gtsam::Vector3 slip_state{gtsam::Vector3::Zero()};
  double cum_dist{0.0};
  std::vector<Eigen::Vector2d> scan_points;
  Eigen::Vector2d laser_origin_in_base{0.0, 0.0};
};

}  // namespace

class FgoSlamNode : public rclcpp::Node {
public:
  FgoSlamNode()
      : Node("fgo_slam_node"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/scan_deskewed");
    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/odom");
    imu_topic_ = this->declare_parameter<std::string>("imu_topic", "/imu/data");
    imu_timeout_sec_ = std::max(0.01, this->declare_parameter<double>("imu_timeout_sec", 0.25));

    keyframe_dist_thresh_ = this->declare_parameter<double>("keyframe_dist_thresh", 0.20);
    keyframe_angle_thresh_ = this->declare_parameter<double>("keyframe_angle_thresh", 0.22);
    loop_search_radius_ = this->declare_parameter<double>("loop_search_radius", 1.8);
    loop_min_keyframe_gap_ =
        std::max(1, static_cast<int>(this->declare_parameter<int>("loop_min_keyframe_gap", 35)));
    loop_min_travel_dist_ = this->declare_parameter<double>("loop_min_travel_dist", 6.0);
    loop_min_hit_ratio_ = this->declare_parameter<double>("loop_min_hit_ratio", 0.72);
    max_raycast_omega_ = this->declare_parameter<double>("max_raycast_omega", 0.85);
    enable_slip_factor_ = this->declare_parameter<bool>("enable_slip_factor", true);
    enable_nhc_factor_ = this->declare_parameter<bool>("enable_nhc_factor", true);

    // 1600 x 1600 grid = 80m x 80m @ 0.05m resolution, aligned cell centers
    grid_.resolution = this->declare_parameter<double>("map_resolution", 0.05);
    grid_.width = this->declare_parameter<int>("map_width", 1600);
    grid_.height = this->declare_parameter<int>("map_height", 1600);
    grid_.origin_x = -0.5 * (grid_.width + 1) * grid_.resolution;
    grid_.origin_y = -0.5 * (grid_.height + 1) * grid_.resolution;
    log_odds_.assign(static_cast<size_t>(grid_.width) * static_cast<size_t>(grid_.height), 0.0f);

    gtsam::ISAM2Params isam_params;
    isam_params.relinearizeThreshold = 0.05;
    isam_params.relinearizeSkip = 1;
    isam_ = std::make_unique<gtsam::ISAM2>(isam_params);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", map_qos);
    traj_pub_ = this->create_publisher<nav_msgs::msg::Path>("/fgo/trajectory", 10);
    marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>("/fgo/pose_graph_markers", 10);
    slip_pub_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/fgo/slip_state", 10);

    auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(100)).best_effort();
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, sensor_qos,
        std::bind(&FgoSlamNode::odomCallback, this, std::placeholders::_1));

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, sensor_qos,
        std::bind(&FgoSlamNode::imuCallback, this, std::placeholders::_1));

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_, rclcpp::SensorDataQoS(),
        std::bind(&FgoSlamNode::scanCallback, this, std::placeholders::_1));

    last_map_pub_stamp_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());

    // 25 Hz TF broadcaster for map -> odom
    tf_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(40),
        std::bind(&FgoSlamNode::publishTfTimerCallback, this));

    RCLCPP_INFO(this->get_logger(),
                "Ackermann FGO SLAM initialized (%dx%d = %.0fx%.0fm, scan=%s, slip_factor=%s, nhc=%s)",
                grid_.width, grid_.height, grid_.width * grid_.resolution,
                grid_.height * grid_.resolution, scan_topic_.c_str(),
                enable_slip_factor_ ? "on" : "off",
                enable_nhc_factor_ ? "on" : "off");
  }

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    TimedPose2D tp;
    tp.stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
    tp.pose.x = msg->pose.pose.position.x;
    tp.pose.y = msg->pose.pose.position.y;
    tp.pose.theta = tf2::getYaw(msg->pose.pose.orientation);
    tp.vx = msg->twist.twist.linear.x;
    tp.omega_z = msg->twist.twist.angular.z;

    if (!odom_buffer_.empty()) {
      const double dt = tp.stamp_sec - odom_buffer_.back().stamp_sec;
      if (dt <= 0.0) {
        return;
      }
      tp.lin_acc_x = (tp.vx - odom_buffer_.back().vx) / std::max(0.005, dt);
    }

    odom_buffer_.push_back(tp);
    while (odom_buffer_.size() > 500) {
      odom_buffer_.pop_front();
    }
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    TimedPose2D imu_sample;
    imu_sample.stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
    imu_sample.pose.theta = tf2::getYaw(msg->orientation);
    imu_sample.omega_z = msg->angular_velocity.z;
    imu_sample.lin_acc_x = msg->linear_acceleration.x;

    if (!imu_buffer_.empty() && imu_sample.stamp_sec <= imu_buffer_.back().stamp_sec) {
      return;
    }
    imu_buffer_.push_back(imu_sample);
    while (imu_buffer_.size() > 1500) {
      imu_buffer_.pop_front();
    }
  }

  bool lookupLaserExtrinsic(const std::string& laser_frame) {
    if (has_laser_extrinsic_) return true;
    if (laser_frame == base_frame_) {
      laser_in_base_ = Pose2D{0.0, 0.0, 0.0};
      has_laser_extrinsic_ = true;
      return true;
    }
    try {
      auto tf = tf_buffer_.lookupTransform(base_frame_, laser_frame, tf2::TimePointZero);
      laser_in_base_.x = tf.transform.translation.x;
      laser_in_base_.y = tf.transform.translation.y;
      laser_in_base_.theta = tf2::getYaw(tf.transform.rotation);
      has_laser_extrinsic_ = true;
      return true;
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  std::vector<Eigen::Vector2d> extractPointsInBase(const sensor_msgs::msg::LaserScan::SharedPtr& scan) {
    std::vector<Eigen::Vector2d> pts;
    pts.reserve(scan->ranges.size());
    const double c_ext = std::cos(laser_in_base_.theta);
    const double s_ext = std::sin(laser_in_base_.theta);
    const float r_min = std::max(0.15f, scan->range_min);
    const float r_max = std::min(11.8f, scan->range_max);

    for (size_t i = 0; i < scan->ranges.size(); ++i) {
      const float r = scan->ranges[i];
      if (!std::isfinite(r) || r < r_min || r > r_max) {
        continue;
      }
      const double angle = static_cast<double>(scan->angle_min) +
                           static_cast<double>(i) * static_cast<double>(scan->angle_increment);
      const double lx = static_cast<double>(r) * std::cos(angle);
      const double ly = static_cast<double>(r) * std::sin(angle);
      pts.emplace_back(laser_in_base_.x + c_ext * lx - s_ext * ly,
                       laser_in_base_.y + s_ext * lx + c_ext * ly);
    }
    return pts;
  }

  void raycastKeyframeIntoGrid(const Keyframe& kf) {
    const double c = std::cos(kf.opt_pose.theta);
    const double s = std::sin(kf.opt_pose.theta);

    const double ox = kf.opt_pose.x + c * kf.laser_origin_in_base.x() - s * kf.laser_origin_in_base.y();
    const double oy = kf.opt_pose.y + s * kf.laser_origin_in_base.x() + c * kf.laser_origin_in_base.y();

    const int x0 = static_cast<int>(std::floor((ox - grid_.origin_x) / grid_.resolution));
    const int y0 = static_cast<int>(std::floor((oy - grid_.origin_y) / grid_.resolution));
    if (x0 < 0 || x0 >= grid_.width || y0 < 0 || y0 >= grid_.height) return;

    min_gx_ = std::min(min_gx_, x0);
    max_gx_ = std::max(max_gx_, x0);
    min_gy_ = std::min(min_gy_, y0);
    max_gy_ = std::max(max_gy_, y0);

    constexpr float kLogFree = -0.40f;
    constexpr float kLogOcc = 0.85f;
    constexpr float kLogMin = -4.0f;
    constexpr float kLogMax = 4.5f;

    for (const auto& bp : kf.scan_points) {
      const double wx = kf.opt_pose.x + c * bp.x() - s * bp.y();
      const double wy = kf.opt_pose.y + s * bp.x() + c * bp.y();
      const int x1 = static_cast<int>(std::floor((wx - grid_.origin_x) / grid_.resolution));
      const int y1 = static_cast<int>(std::floor((wy - grid_.origin_y) / grid_.resolution));

      int dx = std::abs(x1 - x0);
      int dy = std::abs(y1 - y0);
      int sx = (x0 < x1) ? 1 : -1;
      int sy = (y0 < y1) ? 1 : -1;
      int err = dx - dy;

      int cx = x0;
      int cy = y0;
      while (true) {
        if (cx == x1 && cy == y1) {
          if (cx >= 0 && cx < grid_.width && cy >= 0 && cy < grid_.height) {
            const size_t idx = static_cast<size_t>(cy) * static_cast<size_t>(grid_.width) +
                               static_cast<size_t>(cx);
            log_odds_[idx] = std::min(kLogMax, log_odds_[idx] + kLogOcc);
            min_gx_ = std::min(min_gx_, cx);
            max_gx_ = std::max(max_gx_, cx);
            min_gy_ = std::min(min_gy_, cy);
            max_gy_ = std::max(max_gy_, cy);
          }
          break;
        }
        if (cx >= 0 && cx < grid_.width && cy >= 0 && cy < grid_.height) {
          const size_t idx = static_cast<size_t>(cy) * static_cast<size_t>(grid_.width) +
                             static_cast<size_t>(cx);
          log_odds_[idx] = std::max(kLogMin, log_odds_[idx] + kLogFree);
          min_gx_ = std::min(min_gx_, cx);
          max_gx_ = std::max(max_gx_, cx);
          min_gy_ = std::min(min_gy_, cy);
          max_gy_ = std::max(max_gy_, cy);
        }
        const int e2 = 2 * err;
        if (e2 > -dy) {
          err -= dy;
          cx += sx;
        }
        if (e2 < dx) {
          err += dx;
          cy += sy;
        }
      }
    }
  }

  void rebuildFullOccupancyGrid() {
    std::fill(log_odds_.begin(), log_odds_.end(), 0.0f);
    min_gx_ = grid_.width;
    max_gx_ = -1;
    min_gy_ = grid_.height;
    max_gy_ = -1;
    for (const auto& kf : keyframes_) {
      raycastKeyframeIntoGrid(kf);
    }
  }

  void publishMapAndVisuals(const rclcpp::Time& stamp, bool force_map_publish = false) {
    // Publish compact cropped OccupancyGrid at <= 2 Hz (or immediately on KF0 / full grid rebuild)
    const double map_elapsed =
        has_published_map_ ? (stamp - last_map_pub_stamp_).seconds() : 0.0;
    if (max_gx_ >= min_gx_ && max_gy_ >= min_gy_ &&
        shouldPublishOccupancyGrid(force_map_publish, has_published_map_, map_elapsed)) {
      constexpr int kPad = 20;
      const int x0 = std::max(0, min_gx_ - kPad);
      const int y0 = std::max(0, min_gy_ - kPad);
      const int x1 = std::min(grid_.width - 1, max_gx_ + kPad);
      const int y1 = std::min(grid_.height - 1, max_gy_ + kPad);
      const int cw = x1 - x0 + 1;
      const int ch = y1 - y0 + 1;

      nav_msgs::msg::OccupancyGrid grid;
      grid.header.stamp = stamp;
      grid.header.frame_id = map_frame_;
      grid.info.resolution = static_cast<float>(grid_.resolution);
      grid.info.width = static_cast<uint32_t>(cw);
      grid.info.height = static_cast<uint32_t>(ch);
      grid.info.origin.position.x = grid_.origin_x + x0 * grid_.resolution;
      grid.info.origin.position.y = grid_.origin_y + y0 * grid_.resolution;
      grid.info.origin.orientation.w = 1.0;

      grid.data.resize(static_cast<size_t>(cw) * static_cast<size_t>(ch), -1);
      for (int gy = y0; gy <= y1; ++gy) {
        const size_t src_row = static_cast<size_t>(gy) * static_cast<size_t>(grid_.width);
        const size_t dst_row = static_cast<size_t>(gy - y0) * static_cast<size_t>(cw);
        for (int gx = x0; gx <= x1; ++gx) {
          const float l = log_odds_[src_row + static_cast<size_t>(gx)];
          const size_t di = dst_row + static_cast<size_t>(gx - x0);
          if (std::abs(l) < 0.05f) {
            grid.data[di] = -1;
          } else if (l > 0.30f) {
            grid.data[di] = 100;
          } else if (l < -0.20f) {
            grid.data[di] = 0;
          } else {
            const double prob = 1.0 / (1.0 + std::exp(-static_cast<double>(l)));
            grid.data[di] = static_cast<int8_t>(std::round(prob * 100.0));
          }
        }
      }
      map_pub_->publish(grid);
      last_map_pub_stamp_ = stamp;
      has_published_map_ = true;
    }

    nav_msgs::msg::Path path;
    path.header.stamp = stamp;
    path.header.frame_id = map_frame_;
    for (const auto& kf : keyframes_) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = kf.opt_pose.x;
      ps.pose.position.y = kf.opt_pose.y;
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, kf.opt_pose.theta);
      ps.pose.orientation = tf2::toMsg(q);
      path.poses.push_back(ps);
    }
    traj_pub_->publish(path);

    visualization_msgs::msg::MarkerArray marr;
    visualization_msgs::msg::Marker nodes_marker;
    nodes_marker.header.frame_id = map_frame_;
    nodes_marker.header.stamp = stamp;
    nodes_marker.ns = "fgo_nodes";
    nodes_marker.id = 0;
    nodes_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    nodes_marker.action = visualization_msgs::msg::Marker::ADD;
    nodes_marker.scale.x = 0.09;
    nodes_marker.scale.y = 0.09;
    nodes_marker.scale.z = 0.09;
    nodes_marker.color.r = 0.1f;
    nodes_marker.color.g = 0.85f;
    nodes_marker.color.b = 0.25f;
    nodes_marker.color.a = 0.9f;
    for (const auto& kf : keyframes_) {
      geometry_msgs::msg::Point pt;
      pt.x = kf.opt_pose.x;
      pt.y = kf.opt_pose.y;
      pt.z = 0.05;
      nodes_marker.points.push_back(pt);
    }
    marr.markers.push_back(nodes_marker);

    visualization_msgs::msg::Marker loop_marker;
    loop_marker.header.frame_id = map_frame_;
    loop_marker.header.stamp = stamp;
    loop_marker.ns = "fgo_loop_closures";
    loop_marker.id = 1;
    loop_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    loop_marker.action = visualization_msgs::msg::Marker::ADD;
    loop_marker.scale.x = 0.03;
    loop_marker.color.r = 1.0f;
    loop_marker.color.g = 0.6f;
    loop_marker.color.b = 0.0f;
    loop_marker.color.a = 0.9f;
    for (const auto& edge : loop_edges_) {
      if (edge.first < keyframes_.size() && edge.second < keyframes_.size()) {
        geometry_msgs::msg::Point p1, p2;
        p1.x = keyframes_[edge.first].opt_pose.x;
        p1.y = keyframes_[edge.first].opt_pose.y;
        p1.z = 0.08;
        p2.x = keyframes_[edge.second].opt_pose.x;
        p2.y = keyframes_[edge.second].opt_pose.y;
        p2.z = 0.08;
        loop_marker.points.push_back(p1);
        loop_marker.points.push_back(p2);
      }
    }
    marr.markers.push_back(loop_marker);
    marker_pub_->publish(marr);

    if (!keyframes_.empty()) {
      geometry_msgs::msg::Vector3Stamped slip_msg;
      slip_msg.header.stamp = stamp;
      slip_msg.header.frame_id = base_frame_;
      slip_msg.vector.x = keyframes_.back().slip_state(0);
      slip_msg.vector.y = keyframes_.back().slip_state(1);
      slip_msg.vector.z = keyframes_.back().slip_state(2);
      slip_pub_->publish(slip_msg);
    }
  }

  void updateMapToOdomTransform(const Pose2D& map_to_base, const Pose2D& odom_to_base) {
    const double yaw_diff = normalizeAngle(map_to_base.theta - odom_to_base.theta);
    const double c = std::cos(yaw_diff);
    const double s = std::sin(yaw_diff);
    Pose2D map_to_odom;
    map_to_odom.x = map_to_base.x - (c * odom_to_base.x - s * odom_to_base.y);
    map_to_odom.y = map_to_base.y - (s * odom_to_base.x + c * odom_to_base.y);
    map_to_odom.theta = yaw_diff;

    std::lock_guard<std::mutex> lock(tf_mutex_);
    map_to_odom_ = map_to_odom;
    has_map_to_odom_ = true;
  }

  void publishTfTimerCallback() {
    Pose2D m2o{0.0, 0.0, 0.0};
    {
      std::lock_guard<std::mutex> lock(tf_mutex_);
      if (has_map_to_odom_) {
        m2o = map_to_odom_;
      }
    }
    const rclcpp::Time now = this->now();
    if (now.nanoseconds() == 0) return;

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = now;
    tf_msg.header.frame_id = map_frame_;
    tf_msg.child_frame_id = odom_frame_;
    tf_msg.transform.translation.x = m2o.x;
    tf_msg.transform.translation.y = m2o.y;
    tf_msg.transform.translation.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, m2o.theta);
    tf_msg.transform.rotation = tf2::toMsg(q);
    tf_broadcaster_->sendTransform(tf_msg);
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
    if (!lookupLaserExtrinsic(scan->header.frame_id)) {
      return;
    }

    const rclcpp::Time stamp(scan->header.stamp, this->get_clock()->get_clock_type());
    const double scan_t = stamp.seconds();

    Pose2D odom_pose, imu_pose;
    double odom_vx = 0.0, odom_omega = 0.0, odom_ax = 0.0;
    double imu_vx = 0.0, imu_omega = 0.0, imu_ax = 0.0;
    bool have_odom = false;
    bool have_imu = false;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      have_odom = interpolateOdomPose(odom_buffer_, scan_t, odom_pose, odom_vx, odom_omega, odom_ax);
      have_imu = interpolateOdomPose(
          imu_buffer_, scan_t, imu_pose, imu_vx, imu_omega, imu_ax, imu_timeout_sec_);
    }
    if (!have_odom) return;

    std::vector<Eigen::Vector2d> pts = extractPointsInBase(scan);
    if (pts.size() < 15) return;

    // Keyframe 0 initialization
    if (keyframes_.empty()) {
      Keyframe kf0;
      kf0.id = 0;
      kf0.odom_pose = odom_pose;
      kf0.opt_pose = odom_pose;
      kf0.slip_state = gtsam::Vector3::Zero();
      kf0.cum_dist = 0.0;
      kf0.scan_points = std::move(pts);
      kf0.laser_origin_in_base = Eigen::Vector2d(laser_in_base_.x, laser_in_base_.y);

      auto prior_pose_noise = gtsam::noiseModel::Diagonal::Sigmas(
          (gtsam::Vector(3) << 1e-3, 1e-3, 1e-3).finished());
      graph_.add(gtsam::PriorFactor<gtsam::Pose2>(X(0), toGtsamPose(kf0.opt_pose), prior_pose_noise));
      initial_estimates_.insert(X(0), toGtsamPose(kf0.opt_pose));

      if (enable_slip_factor_) {
        auto slip_prior_noise = gtsam::noiseModel::Diagonal::Sigmas(
            (gtsam::Vector(3) << 0.10, 0.05, 0.10).finished());
        graph_.add(gtsam::PriorFactor<gtsam::Vector3>(S(0), gtsam::Vector3(0.0, 0.0, 0.0), slip_prior_noise));
        initial_estimates_.insert(S(0), gtsam::Vector3(0.0, 0.0, 0.0));
      }

      isam_->update(graph_, initial_estimates_);
      current_estimates_ = isam_->calculateEstimate();
      graph_.resize(0);
      initial_estimates_.clear();

      keyframes_.push_back(std::move(kf0));
      raycastKeyframeIntoGrid(keyframes_.back());
      updateMapToOdomTransform(keyframes_.back().opt_pose, odom_pose);
      publishMapAndVisuals(stamp, true);
      return;
    }

    const Keyframe& prev_kf = keyframes_.back();
    const Pose2D odom_delta = betweenPose(prev_kf.odom_pose, odom_pose);
    const double dist = std::hypot(odom_delta.x, odom_delta.y);
    const double d_yaw_odom = std::abs(odom_delta.theta);

    const double cur_omega = have_imu ? imu_omega : odom_omega;
    if (dist < keyframe_dist_thresh_ && d_yaw_odom < keyframe_angle_thresh_) {
      if (has_published_map_ &&
          shouldPublishOccupancyGrid(false, true, (stamp - last_map_pub_stamp_).seconds())) {
        publishMapAndVisuals(stamp);
      }
      return;
    }

    const size_t new_id = keyframes_.size();
    Pose2D predicted_pose = composePose(prev_kf.opt_pose, odom_delta);

    // 1. Inertial-Residual Slip-Adaptive Odometry / Ternary Kinematic-Slip Factor
    const SlipAdaptiveResult slip_res = computeSlipAdaptiveCovariance(
        odom_vx, odom_ax, imu_ax, odom_omega, imu_omega, have_imu);

    auto odom_noise = gtsam::noiseModel::Diagonal::Sigmas(
        (gtsam::Vector(3) << 0.025 * slip_res.odom_sigma_scale,
                             0.025 * slip_res.odom_sigma_scale,
                             0.015 * slip_res.odom_sigma_scale).finished());

    if (enable_slip_factor_) {
      graph_.add(KinematicSlipFactor(
          X(new_id - 1), X(new_id), S(new_id), odom_delta, odom_noise));

      // Slip Random-Walk Factor: maintains terrain memory across LiDAR-degraded sections
      auto slip_rw_noise = gtsam::noiseModel::Diagonal::Sigmas(
          (gtsam::Vector(3) << 0.08, 0.05, 0.08).finished());
      graph_.add(gtsam::BetweenFactor<gtsam::Vector3>(
          S(new_id - 1), S(new_id), gtsam::Vector3::Zero(), slip_rw_noise));

      // Weak Prior Factor on S_k ensures strict positive-definiteness when stationary/straight
      auto slip_weak_prior = gtsam::noiseModel::Diagonal::Sigmas(
          (gtsam::Vector(3) << 0.50, 0.25, 0.50).finished());
      graph_.add(gtsam::PriorFactor<gtsam::Vector3>(
          S(new_id), gtsam::Vector3::Zero(), slip_weak_prior));

      initial_estimates_.insert(S(new_id), prev_kf.slip_state);
    } else {
      graph_.add(gtsam::BetweenFactor<gtsam::Pose2>(
          X(new_id - 1), X(new_id), toGtsamPose(odom_delta), odom_noise));
    }

    // 2. Ackermann Non-Holonomic Constraint (v_y ≈ 0 at rear axle)
    if (enable_nhc_factor_) {
      auto nhc_noise = gtsam::noiseModel::Isotropic::Sigma(1, slip_res.nhc_sigma);
      graph_.add(AckermannNhcFactor(X(new_id - 1), X(new_id), nhc_noise));
    }

    // 3. Multi-Resolution CSM + Degeneracy-Aware Covariance + Huber(1.345)
    if (std::abs(cur_omega) <= max_raycast_omega_) {
      const CsmResult csm = matchScanToGridCSM(pts, log_odds_, grid_, predicted_pose, 0.20, 0.12);
      if (csm.matched) {
        const Pose2D csm_delta = betweenPose(prev_kf.opt_pose, csm.pose);
        const double deg_scale = csm.degenerate ? 3.5 : 1.0;
        const double sigma_xy = (0.015 + 0.03 * (1.0 - csm.hit_ratio)) * deg_scale;
        const double sigma_th = (0.010 + 0.02 * (1.0 - csm.hit_ratio)) * deg_scale;

        auto scan_noise = gtsam::noiseModel::Diagonal::Sigmas(
            (gtsam::Vector(3) << sigma_xy, sigma_xy, sigma_th).finished());
        auto robust_scan = gtsam::noiseModel::Robust::Create(
            gtsam::noiseModel::mEstimator::Huber::Create(1.345), scan_noise);

        graph_.add(gtsam::BetweenFactor<gtsam::Pose2>(
            X(new_id - 1), X(new_id), toGtsamPose(csm_delta), robust_scan));
        predicted_pose = csm.pose;
      }
    }

    // 4. Strictly-Gated Loop Closure + Huber Robust Kernel
    const double new_cum_dist = prev_kf.cum_dist + dist;
    bool loop_closed = false;
    if (static_cast<int>(new_id) >= loop_min_keyframe_gap_ &&
        (last_loop_kf_id_ == 0 || new_id >= last_loop_kf_id_ + 10)) {
      int best_loop_id = -1;
      double best_dist = loop_search_radius_;
      for (size_t j = 0; j <= new_id - static_cast<size_t>(loop_min_keyframe_gap_); ++j) {
        const double d = std::hypot(predicted_pose.x - keyframes_[j].opt_pose.x,
                                    predicted_pose.y - keyframes_[j].opt_pose.y);
        if (shouldAcceptLoopClosureCandidate(
                new_id, j, new_cum_dist, keyframes_[j].cum_dist, d,
                loop_min_keyframe_gap_, loop_min_travel_dist_, loop_search_radius_) &&
            d < best_dist) {
          best_dist = d;
          best_loop_id = static_cast<int>(j);
        }
      }

      if (best_loop_id >= 0) {
        // Build an isolated local submap strictly from old keyframes around best_loop_id so
        // recently raycast drifted walls cannot cause a false self-match.
        const Pose2D& loop_ref = keyframes_[static_cast<size_t>(best_loop_id)].opt_pose;
        GridConfig local_grid;
        local_grid.resolution = grid_.resolution;
        local_grid.width = 480;
        local_grid.height = 480;
        local_grid.origin_x = loop_ref.x - 0.5 * local_grid.width * local_grid.resolution;
        local_grid.origin_y = loop_ref.y - 0.5 * local_grid.height * local_grid.resolution;
        std::vector<float> loop_submap(
            static_cast<size_t>(local_grid.width) * static_cast<size_t>(local_grid.height), 0.0f);

        const size_t max_old_id = new_id - static_cast<size_t>(loop_min_keyframe_gap_);
        const size_t sub_start = (best_loop_id > 6) ? static_cast<size_t>(best_loop_id - 6) : 0;
        const size_t sub_end = std::min(max_old_id, static_cast<size_t>(best_loop_id + 6));
        for (size_t k = sub_start; k <= sub_end; ++k) {
          stampScanPointsToGrid(keyframes_[k].scan_points, keyframes_[k].opt_pose,
                                local_grid, loop_submap, 3.0f);
        }

        const CsmResult loop_csm =
            matchScanToGridCSM(pts, loop_submap, local_grid, predicted_pose, 0.50, 0.25);
        if (loop_csm.matched && !loop_csm.degenerate && loop_csm.hit_ratio >= loop_min_hit_ratio_) {
          const Pose2D loop_delta = betweenPose(loop_ref, loop_csm.pose);
          auto loop_noise = gtsam::noiseModel::Diagonal::Sigmas(
              (gtsam::Vector(3) << 0.03, 0.03, 0.02).finished());
          auto robust_loop = gtsam::noiseModel::Robust::Create(
              gtsam::noiseModel::mEstimator::Huber::Create(1.345), loop_noise);

          graph_.add(gtsam::BetweenFactor<gtsam::Pose2>(
              X(static_cast<size_t>(best_loop_id)), X(new_id),
              toGtsamPose(loop_delta), robust_loop));
          loop_edges_.emplace_back(static_cast<size_t>(best_loop_id), new_id);
          loop_closed = true;
          last_loop_kf_id_ = new_id;
          RCLCPP_INFO(this->get_logger(),
                      "Loop Closure X(%d) <-> X(%zu) (hit_ratio=%.2f, path=%.1fm)",
                      best_loop_id, new_id, loop_csm.hit_ratio,
                      new_cum_dist - keyframes_[static_cast<size_t>(best_loop_id)].cum_dist);
        }
      }
    }

    // 5. Incremental iSAM2 Update
    initial_estimates_.insert(X(new_id), toGtsamPose(predicted_pose));
    isam_->update(graph_, initial_estimates_);
    if (loop_closed) {
      isam_->update();
    }
    current_estimates_ = isam_->calculateEstimate();
    graph_.resize(0);
    initial_estimates_.clear();

    Keyframe kf_new;
    kf_new.id = new_id;
    kf_new.odom_pose = odom_pose;
    kf_new.opt_pose = fromGtsamPose(current_estimates_.at<gtsam::Pose2>(X(new_id)));
    if (enable_slip_factor_) {
      kf_new.slip_state = current_estimates_.at<gtsam::Vector3>(S(new_id));
    }
    kf_new.cum_dist = new_cum_dist;
    kf_new.scan_points = std::move(pts);
    kf_new.laser_origin_in_base = Eigen::Vector2d(laser_in_base_.x, laser_in_base_.y);
    keyframes_.push_back(std::move(kf_new));

    double max_shift = 0.0;
    for (size_t k = 0; k < keyframes_.size(); ++k) {
      const Pose2D updated = fromGtsamPose(current_estimates_.at<gtsam::Pose2>(X(k)));
      const double shift = std::hypot(updated.x - keyframes_[k].opt_pose.x,
                                      updated.y - keyframes_[k].opt_pose.y);
      max_shift = std::max(max_shift, shift);
      keyframes_[k].opt_pose = updated;
    }

    const bool rebuild_grid = shouldRebuildFullGrid(loop_closed, max_shift);
    if (rebuild_grid) {
      rebuildFullOccupancyGrid();
    } else if (std::abs(cur_omega) <= max_raycast_omega_) {
      raycastKeyframeIntoGrid(keyframes_.back());
    }

    updateMapToOdomTransform(keyframes_.back().opt_pose, odom_pose);
    publishMapAndVisuals(stamp, rebuild_grid);
  }

  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string scan_topic_;
  std::string odom_topic_;
  std::string imu_topic_;
  double imu_timeout_sec_{0.25};

  double keyframe_dist_thresh_{0.20};
  double keyframe_angle_thresh_{0.22};
  double loop_search_radius_{1.8};
  int loop_min_keyframe_gap_{35};
  double loop_min_travel_dist_{6.0};
  double loop_min_hit_ratio_{0.72};
  double max_raycast_omega_{0.85};
  bool enable_slip_factor_{true};
  bool enable_nhc_factor_{true};

  GridConfig grid_;
  std::vector<float> log_odds_;
  int min_gx_{1600};
  int max_gx_{-1};
  int min_gy_{1600};
  int max_gy_{-1};

  std::unique_ptr<gtsam::ISAM2> isam_;
  gtsam::NonlinearFactorGraph graph_;
  gtsam::Values initial_estimates_;
  gtsam::Values current_estimates_;

  std::vector<Keyframe> keyframes_;
  std::vector<std::pair<size_t, size_t>> loop_edges_;
  size_t last_loop_kf_id_{0};

  std::mutex data_mutex_;
  std::deque<TimedPose2D> odom_buffer_;
  std::deque<TimedPose2D> imu_buffer_;

  Pose2D laser_in_base_;
  bool has_laser_extrinsic_{false};

  std::mutex tf_mutex_;
  Pose2D map_to_odom_;
  bool has_map_to_odom_{false};
  bool has_published_map_{false};
  rclcpp::Time last_map_pub_stamp_{0, 0, RCL_ROS_TIME};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr traj_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr slip_pub_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FgoSlamNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

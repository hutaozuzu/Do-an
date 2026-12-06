#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace {

inline double normalizeAngle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double theta{0.0};
};

inline Pose2D composePose(const Pose2D& a, const Pose2D& b) {
  const double c = std::cos(a.theta);
  const double s = std::sin(a.theta);
  return Pose2D{
      a.x + c * b.x - s * b.y,
      a.y + s * b.x + c * b.y,
      normalizeAngle(a.theta + b.theta),
  };
}

inline Pose2D betweenPose(const Pose2D& a, const Pose2D& b) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double c = std::cos(a.theta);
  const double s = std::sin(a.theta);
  return Pose2D{
      c * dx + s * dy,
      -s * dx + c * dy,
      normalizeAngle(b.theta - a.theta),
  };
}

struct SubmapKeyframe {
  Pose2D pose;
  std::vector<Eigen::Vector2d> pts_base;
};

}  // namespace

class LaserOdomNode : public rclcpp::Node {
public:
  LaserOdomNode()
      : Node("laser_odom_node"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/scan");
    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/odom");
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
    publish_tf_ = this->declare_parameter<bool>("publish_tf", true);

    kf_dist_thresh_ = this->declare_parameter<double>("keyframe_dist_thresh", 0.08);
    kf_angle_thresh_ = this->declare_parameter<double>("keyframe_angle_thresh", 0.08);
    max_keyframes_ = static_cast<size_t>(this->declare_parameter<int>("max_keyframes", 20));

    const double two_sig2 = 2.0 * kSigma * kSigma;
    for (int dy = -kKernelRadius; dy <= kKernelRadius; ++dy) {
      for (int dx = -kKernelRadius; dx <= kKernelRadius; ++dx) {
        const double d2 = static_cast<double>(dx * dx + dy * dy) * kGridRes * kGridRes;
        kernel_[static_cast<size_t>((dy + kKernelRadius) * kKernelWidth + (dx + kKernelRadius))] =
            static_cast<float>(std::exp(-d2 / two_sig2));
      }
    }

    grid_.assign(static_cast<size_t>(kGridCells * kGridCells), 0.0f);
    touched_cells_.reserve(150000);
    recenterGrid(0.0, 0.0);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    auto odom_qos = rclcpp::QoS(rclcpp::KeepLast(50)).reliable();
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(odom_topic_, odom_qos);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_, rclcpp::SensorDataQoS(),
        std::bind(&LaserOdomNode::scanCallback, this, std::placeholders::_1));

    tf_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(33),
        std::bind(&LaserOdomNode::tfKeepaliveCallback, this));

    RCLCPP_INFO(this->get_logger(),
                "Standalone 2D Scan-Matching Laser Odom started (%s -> %s, TF %s -> %s)",
                scan_topic_.c_str(), odom_topic_.c_str(),
                odom_frame_.c_str(), base_frame_.c_str());
  }

private:
  static constexpr double kGridRes = 0.025;
  static constexpr double kInvGridRes = 1.0 / kGridRes;
  static constexpr int kGridCells = 1200;
  static constexpr int kKernelRadius = 3;
  static constexpr int kKernelWidth = 2 * kKernelRadius + 1;
  static constexpr double kSigma = 0.035;

  void recenterGrid(double cx, double cy) {
    grid_center_x_ = cx;
    grid_center_y_ = cy;
    grid_origin_x_ = cx - 0.5 * kGridCells * kGridRes;
    grid_origin_y_ = cy - 0.5 * kGridCells * kGridRes;
  }

  void clearGridSparse() {
    for (size_t idx : touched_cells_) {
      grid_[idx] = 0.0f;
    }
    touched_cells_.clear();
  }

  void splatKeyframe(const SubmapKeyframe& kf) {
    const double c = std::cos(kf.pose.theta);
    const double s = std::sin(kf.pose.theta);
    for (const auto& p : kf.pts_base) {
      const double wx = kf.pose.x + c * p.x() - s * p.y();
      const double wy = kf.pose.y + s * p.x() + c * p.y();
      const int gx = static_cast<int>(std::floor((wx - grid_origin_x_) * kInvGridRes));
      const int gy = static_cast<int>(std::floor((wy - grid_origin_y_) * kInvGridRes));
      if (gx < kKernelRadius || gx >= kGridCells - kKernelRadius ||
          gy < kKernelRadius || gy >= kGridCells - kKernelRadius) {
        continue;
      }
      for (int oy = -kKernelRadius; oy <= kKernelRadius; ++oy) {
        const size_t row_off = static_cast<size_t>((gy + oy) * kGridCells);
        const size_t k_row = static_cast<size_t>((oy + kKernelRadius) * kKernelWidth);
        for (int ox = -kKernelRadius; ox <= kKernelRadius; ++ox) {
          const size_t cell_idx = row_off + static_cast<size_t>(gx + ox);
          const float kval = kernel_[k_row + static_cast<size_t>(ox + kKernelRadius)];
          if (grid_[cell_idx] == 0.0f && kval > 0.0f) {
            touched_cells_.push_back(cell_idx);
          }
          if (kval > grid_[cell_idx]) {
            grid_[cell_idx] = kval;
          }
        }
      }
    }
  }

  void rebuildSubmap(const Pose2D& ref_pose) {
    if (std::abs(ref_pose.x - grid_center_x_) > 4.0 ||
        std::abs(ref_pose.y - grid_center_y_) > 4.0) {
      recenterGrid(ref_pose.x, ref_pose.y);
    }
    clearGridSparse();
    for (const auto& kf : keyframes_) {
      splatKeyframe(kf);
    }
  }

  double scorePoseDiscrete(const std::vector<Eigen::Vector2d>& pts, const Pose2D& pose) const {
    const double c = std::cos(pose.theta);
    const double s = std::sin(pose.theta);
    double sum = 0.0;
    for (const auto& p : pts) {
      const double wx = pose.x + c * p.x() - s * p.y();
      const double wy = pose.y + s * p.x() + c * p.y();
      const int gx = static_cast<int>(std::floor((wx - grid_origin_x_) * kInvGridRes));
      const int gy = static_cast<int>(std::floor((wy - grid_origin_y_) * kInvGridRes));
      if (gx >= 0 && gx < kGridCells && gy >= 0 && gy < kGridCells) {
        sum += static_cast<double>(grid_[static_cast<size_t>(gy * kGridCells + gx)]);
      }
    }
    return sum;
  }

  Pose2D correlativeSearch(const std::vector<Eigen::Vector2d>& pts,
                           const Pose2D& center,
                           double xy_range,
                           double xy_step,
                           double th_range,
                           double th_step) const {
    Pose2D best_pose = center;
    double best_score = scorePoseDiscrete(pts, center);
    const int n_th = static_cast<int>(std::round(th_range / th_step));
    const int n_xy = static_cast<int>(std::round(xy_range / xy_step));
    std::vector<Eigen::Vector2d> rot_pts(pts.size());

    for (int ith = -n_th; ith <= n_th; ++ith) {
      const double th = normalizeAngle(center.theta + static_cast<double>(ith) * th_step);
      const double c = std::cos(th);
      const double s = std::sin(th);
      for (size_t i = 0; i < pts.size(); ++i) {
        rot_pts[i].x() = c * pts[i].x() - s * pts[i].y();
        rot_pts[i].y() = s * pts[i].x() + c * pts[i].y();
      }
      for (int iy = -n_xy; iy <= n_xy; ++iy) {
        const double py = center.y + static_cast<double>(iy) * xy_step;
        for (int ix = -n_xy; ix <= n_xy; ++ix) {
          const double px = center.x + static_cast<double>(ix) * xy_step;
          double score = 0.0;
          for (const auto& rp : rot_pts) {
            const int gx = static_cast<int>(std::floor((px + rp.x() - grid_origin_x_) * kInvGridRes));
            const int gy = static_cast<int>(std::floor((py + rp.y() - grid_origin_y_) * kInvGridRes));
            if (gx >= 0 && gx < kGridCells && gy >= 0 && gy < kGridCells) {
              score += static_cast<double>(grid_[static_cast<size_t>(gy * kGridCells + gx)]);
            }
          }
          if (score > best_score) {
            best_score = score;
            best_pose = Pose2D{px, py, th};
          }
        }
      }
    }
    return best_pose;
  }

  inline void sampleBilinear(double wx, double wy, double& val, double& dmdx, double& dmdy) const {
    const double u = (wx - grid_origin_x_) * kInvGridRes - 0.5;
    const double v = (wy - grid_origin_y_) * kInvGridRes - 0.5;
    const int i = static_cast<int>(std::floor(u));
    const int j = static_cast<int>(std::floor(v));
    if (i < 0 || i >= kGridCells - 1 || j < 0 || j >= kGridCells - 1) {
      val = 0.0;
      dmdx = 0.0;
      dmdy = 0.0;
      return;
    }
    const double fx = u - static_cast<double>(i);
    const double fy = v - static_cast<double>(j);
    const size_t row0 = static_cast<size_t>(j * kGridCells + i);
    const size_t row1 = row0 + static_cast<size_t>(kGridCells);
    const double m00 = static_cast<double>(grid_[row0]);
    const double m10 = static_cast<double>(grid_[row0 + 1]);
    const double m01 = static_cast<double>(grid_[row1]);
    const double m11 = static_cast<double>(grid_[row1 + 1]);

    val = (1.0 - fy) * ((1.0 - fx) * m00 + fx * m10) + fy * ((1.0 - fx) * m01 + fx * m11);
    dmdx = kInvGridRes * ((1.0 - fy) * (m10 - m00) + fy * (m11 - m01));
    dmdy = kInvGridRes * ((1.0 - fx) * (m01 - m00) + fx * (m11 - m10));
  }

  double evaluateBilinearCost(const std::vector<Eigen::Vector2d>& pts, const Pose2D& pose) const {
    const double c = std::cos(pose.theta);
    const double s = std::sin(pose.theta);
    double cost = 0.0;
    for (const auto& p : pts) {
      const double wx = pose.x + c * p.x() - s * p.y();
      const double wy = pose.y + s * p.x() + c * p.y();
      double m, gx, gy;
      sampleBilinear(wx, wy, m, gx, gy);
      const double r = 1.0 - m;
      cost += r * r;
    }
    return cost;
  }

  Pose2D refineGaussNewton(const std::vector<Eigen::Vector2d>& pts, const Pose2D& init_pose) const {
    Pose2D cur = init_pose;
    double cur_cost = evaluateBilinearCost(pts, cur);
    double lambda = 1.0;

    for (int iter = 0; iter < 10; ++iter) {
      const double c = std::cos(cur.theta);
      const double s = std::sin(cur.theta);
      Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
      Eigen::Vector3d b = Eigen::Vector3d::Zero();
      int active = 0;

      for (const auto& p : pts) {
        const double wx = cur.x + c * p.x() - s * p.y();
        const double wy = cur.y + s * p.x() + c * p.y();
        double m, dmdx, dmdy;
        sampleBilinear(wx, wy, m, dmdx, dmdy);
        if (m <= 0.02) {
          continue;
        }
        ++active;
        const double dwdth_x = -s * p.x() - c * p.y();
        const double dwdth_y = c * p.x() - s * p.y();

        Eigen::Vector3d J;
        J(0) = dmdx;
        J(1) = dmdy;
        J(2) = dmdx * dwdth_x + dmdy * dwdth_y;
        H.noalias() += J * J.transpose();
        b.noalias() += J * (1.0 - m);
      }

      if (active < 12) {
        break;
      }
      Eigen::Matrix3d H_damped = H;
      H_damped(0, 0) += lambda;
      H_damped(1, 1) += lambda;
      H_damped(2, 2) += lambda;

      const Eigen::Vector3d delta = H_damped.ldlt().solve(b);
      if (!delta.allFinite() || (delta.head<2>().norm() < 1e-4 && std::abs(delta(2)) < 1e-4)) {
        break;
      }

      Pose2D cand{
          cur.x + std::clamp(delta(0), -0.05, 0.05),
          cur.y + std::clamp(delta(1), -0.05, 0.05),
          normalizeAngle(cur.theta + std::clamp(delta(2), -0.05, 0.05)),
      };
      const double cand_cost = evaluateBilinearCost(pts, cand);
      if (cand_cost < cur_cost) {
        cur = cand;
        cur_cost = cand_cost;
        lambda = std::max(0.1, lambda * 0.5);
      } else {
        lambda *= 4.0;
        if (lambda > 1e4) {
          break;
        }
      }
    }
    return cur;
  }

  bool lookupExtrinsic(const std::string& laser_frame) {
    if (has_extrinsic_) {
      return true;
    }
    if (laser_frame == base_frame_) {
      laser_in_base_ = Pose2D{0.0, 0.0, 0.0};
      has_extrinsic_ = true;
      return true;
    }
    try {
      auto tf = tf_buffer_.lookupTransform(base_frame_, laser_frame, tf2::TimePointZero);
      laser_in_base_.x = tf.transform.translation.x;
      laser_in_base_.y = tf.transform.translation.y;
      laser_in_base_.theta = tf2::getYaw(tf.transform.rotation);
      has_extrinsic_ = true;
      return true;
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  void broadcastPoseTf(const Pose2D& pose, const rclcpp::Time& stamp) {
    if (!publish_tf_) {
      return;
    }
    std::lock_guard<std::mutex> lock(tf_mutex_);
    if (has_last_tf_ && stamp <= last_tf_stamp_) {
      return;
    }
    last_tf_stamp_ = stamp;
    has_last_tf_ = true;

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = odom_frame_;
    tf_msg.child_frame_id = base_frame_;
    tf_msg.transform.translation.x = pose.x;
    tf_msg.transform.translation.y = pose.y;
    tf_msg.transform.translation.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, pose.theta);
    tf_msg.transform.rotation = tf2::toMsg(q);
    tf_broadcaster_->sendTransform(tf_msg);
  }

  void tfKeepaliveCallback() {
    if (!publish_tf_) {
      return;
    }
    const rclcpp::Time now = this->now();
    if (now.nanoseconds() == 0) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(tf_mutex_);
      // Only publish idle keepalive when scans are absent, so live scan TFs are never dropped
      if (has_last_tf_ && (now - last_tf_stamp_).seconds() < 0.20) {
        return;
      }
    }
    Pose2D pose_copy;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      pose_copy = cur_pose_;
    }
    broadcastPoseTf(pose_copy, now);
  }

  void publishOdometry(const Pose2D& pose, const Pose2D& vel, const rclcpp::Time& stamp) {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = pose.x;
    odom.pose.pose.position.y = pose.y;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, pose.theta);
    odom.pose.pose.orientation = tf2::toMsg(q);
    odom.pose.covariance[0] = 0.002;
    odom.pose.covariance[7] = 0.002;
    odom.pose.covariance[35] = 0.001;

    odom.twist.twist.linear.x = vel.x;
    odom.twist.twist.linear.y = vel.y;
    odom.twist.twist.angular.z = vel.theta;
    odom_pub_->publish(odom);
    broadcastPoseTf(pose, stamp);
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
    if (!lookupExtrinsic(scan->header.frame_id)) {
      return;
    }

    std::vector<Eigen::Vector2d> pts;
    pts.reserve(scan->ranges.size());
    const double ce = std::cos(laser_in_base_.theta);
    const double se = std::sin(laser_in_base_.theta);
    const float r_min = std::max(0.12f, scan->range_min);
    const float r_max = std::min(11.8f, scan->range_max);

    for (size_t i = 0; i < scan->ranges.size(); ++i) {
      const float r = scan->ranges[i];
      if (!std::isfinite(r) || r < r_min || r > r_max) {
        continue;
      }
      const double ang = static_cast<double>(scan->angle_min) +
                         static_cast<double>(i) * static_cast<double>(scan->angle_increment);
      const double lx = static_cast<double>(r) * std::cos(ang);
      const double ly = static_cast<double>(r) * std::sin(ang);
      pts.emplace_back(laser_in_base_.x + ce * lx - se * ly,
                       laser_in_base_.y + se * lx + ce * ly);
    }
    if (pts.size() < 20) {
      return;
    }

    const rclcpp::Time stamp(scan->header.stamp, this->get_clock()->get_clock_type());
    const double t_sec = stamp.seconds();

    if (!initialized_) {
      SubmapKeyframe kf0;
      kf0.pose = Pose2D{0.0, 0.0, 0.0};
      kf0.pts_base = pts;
      keyframes_.push_back(std::move(kf0));
      rebuildSubmap(Pose2D{0.0, 0.0, 0.0});
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        cur_pose_ = Pose2D{0.0, 0.0, 0.0};
      }
      prev_pose_ = Pose2D{0.0, 0.0, 0.0};
      last_delta_ = Pose2D{0.0, 0.0, 0.0};
      prev_stamp_sec_ = t_sec;
      initialized_ = true;
      publishOdometry(Pose2D{0.0, 0.0, 0.0}, Pose2D{0.0, 0.0, 0.0}, stamp);
      return;
    }

    std::vector<Eigen::Vector2d> sub_pts;
    const size_t stride = std::max<size_t>(1, pts.size() / 160);
    sub_pts.reserve(pts.size() / stride + 1);
    for (size_t i = 0; i < pts.size(); i += stride) {
      sub_pts.push_back(pts[i]);
    }

    Pose2D damped_step{
        std::clamp(0.75 * last_delta_.x, -0.18, 0.18),
        std::clamp(0.75 * last_delta_.y, -0.18, 0.18),
        std::clamp(0.75 * last_delta_.theta, -0.25, 0.25),
    };
    Pose2D pred_pose = composePose(prev_pose_, damped_step);
    if (scorePoseDiscrete(sub_pts, prev_pose_) > scorePoseDiscrete(sub_pts, pred_pose)) {
      pred_pose = prev_pose_;
    }

    Pose2D coarse = correlativeSearch(sub_pts, pred_pose, 0.15, 0.03, 0.24, 0.03);
    Pose2D fine = correlativeSearch(sub_pts, coarse, 0.03, 0.0075, 0.03, 0.006);
    Pose2D refined = refineGaussNewton(pts, fine);

    Pose2D step_delta = betweenPose(prev_pose_, refined);
    if (std::hypot(step_delta.x, step_delta.y) < 0.0015 && std::abs(step_delta.theta) < 0.0014) {
      refined = prev_pose_;
      step_delta = Pose2D{0.0, 0.0, 0.0};
    }

    const double dt = std::max(0.02, t_sec - prev_stamp_sec_);
    Pose2D body_vel{step_delta.x / dt, step_delta.y / dt, step_delta.theta / dt};

    const Pose2D kf_delta = betweenPose(keyframes_.back().pose, refined);
    if (std::hypot(kf_delta.x, kf_delta.y) >= kf_dist_thresh_ ||
        std::abs(kf_delta.theta) >= kf_angle_thresh_) {
      SubmapKeyframe kf;
      kf.pose = refined;
      kf.pts_base = std::move(pts);
      keyframes_.push_back(std::move(kf));
      if (keyframes_.size() > max_keyframes_) {
        keyframes_.pop_front();
        rebuildSubmap(refined);
      } else if (std::abs(refined.x - grid_center_x_) > 4.0 ||
                 std::abs(refined.y - grid_center_y_) > 4.0) {
        rebuildSubmap(refined);
      } else {
        splatKeyframe(keyframes_.back());
      }
    }

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      cur_pose_ = refined;
    }
    last_delta_ = step_delta;
    prev_pose_ = refined;
    prev_stamp_sec_ = t_sec;
    publishOdometry(refined, body_vel, stamp);
  }

  std::string scan_topic_;
  std::string odom_topic_;
  std::string odom_frame_;
  std::string base_frame_;
  bool publish_tf_{true};

  double kf_dist_thresh_{0.08};
  double kf_angle_thresh_{0.08};
  size_t max_keyframes_{20};

  std::array<float, static_cast<size_t>(kKernelWidth * kKernelWidth)> kernel_{};
  std::vector<float> grid_;
  std::vector<size_t> touched_cells_;
  double grid_center_x_{0.0};
  double grid_center_y_{0.0};
  double grid_origin_x_{-15.0};
  double grid_origin_y_{-15.0};

  std::deque<SubmapKeyframe> keyframes_;
  bool initialized_{false};
  Pose2D prev_pose_;
  Pose2D last_delta_;
  double prev_stamp_sec_{0.0};

  std::mutex state_mutex_;
  Pose2D cur_pose_;
  Pose2D laser_in_base_;
  bool has_extrinsic_{false};

  std::mutex tf_mutex_;
  rclcpp::Time last_tf_stamp_{0, 0, RCL_ROS_TIME};
  bool has_last_tf_{false};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LaserOdomNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

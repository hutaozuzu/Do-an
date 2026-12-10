#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "ackermann_fgo_bringup/scan_deskew.hpp"

class ScanDeskewNode : public rclcpp::Node {
public:
  ScanDeskewNode()
      : Node("scan_deskew_node"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    input_scan_topic_ = this->declare_parameter<std::string>("input_scan_topic", "/scan");
    output_scan_topic_ =
        this->declare_parameter<std::string>("output_scan_topic", "/scan_deskewed");
    output_cloud_topic_ =
        this->declare_parameter<std::string>("output_cloud_topic", "/scan_deskewed_cloud");
    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/odom");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
    max_wait_sec_ = this->declare_parameter<double>("max_wait_sec", 0.035);
    self_filter_enable_ = this->declare_parameter<bool>("self_filter_enable", true);
    self_filter_x_min_ = this->declare_parameter<double>("self_filter_x_min", -0.20);
    self_filter_x_max_ = this->declare_parameter<double>("self_filter_x_max", 0.84);
    self_filter_y_min_ = this->declare_parameter<double>("self_filter_y_min", -0.31);
    self_filter_y_max_ = this->declare_parameter<double>("self_filter_y_max", 0.31);

    auto qos_reliable = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(output_scan_topic_, qos_reliable);
    cloud_pub_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>(output_cloud_topic_, qos_reliable);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::QoS(rclcpp::KeepLast(100)).best_effort(),
        std::bind(&ScanDeskewNode::odomCallback, this, std::placeholders::_1));

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        input_scan_topic_, rclcpp::SensorDataQoS(),
        std::bind(&ScanDeskewNode::scanCallback, this, std::placeholders::_1));

    // Process pending scans waiting for end-of-scan odometry sample
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(5),
        std::bind(&ScanDeskewNode::processPendingScans, this));

    RCLCPP_INFO(this->get_logger(),
                "Per-Ray Scan Deskew Node started (%s + %s -> %s & %s)",
                input_scan_topic_.c_str(), odom_topic_.c_str(),
                output_scan_topic_.c_str(), output_cloud_topic_.c_str());
  }

private:
  struct PendingScan {
    sensor_msgs::msg::LaserScan::SharedPtr msg;
    double t_start_sec{0.0};
    double t_end_sec{0.0};
    rclcpp::Time queued_at;
  };

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    ackermann_deskew::TimedPose2D tp;
    tp.stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
    tp.x = msg->pose.pose.position.x;
    tp.y = msg->pose.pose.position.y;
    tp.yaw = tf2::getYaw(msg->pose.pose.orientation);

    std::lock_guard<std::mutex> lock(mutex_);
    if (!odom_buf_.empty() && tp.stamp_sec <= odom_buf_.back().stamp_sec) {
      return;
    }
    odom_buf_.push_back(tp);
    while (odom_buf_.size() > 600) {
      odom_buf_.pop_front();
    }
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    const double t_ref = rclcpp::Time(msg->header.stamp).seconds();
    double time_inc = static_cast<double>(msg->time_increment);
    if (time_inc == 0.0 && !msg->ranges.empty()) {
      const double dur = (msg->scan_time > 0.0f) ? static_cast<double>(msg->scan_time) : 0.10;
      time_inc = dur / static_cast<double>(msg->ranges.size());
    }
    const double t_other = t_ref + time_inc * static_cast<double>(msg->ranges.size());

    PendingScan ps;
    ps.msg = msg;
    ps.t_start_sec = t_ref;
    ps.t_end_sec = std::max(t_ref, t_other);
    ps.queued_at = this->now();

    std::lock_guard<std::mutex> lock(mutex_);
    pending_.push_back(std::move(ps));
    while (pending_.size() > 5) {
      pending_.pop_front();
    }
  }

  void lookupLaserExtrinsic(const std::string& laser_frame) {
    if (has_extrinsic_) return;
    if (laser_frame.empty() || laser_frame == base_frame_) {
      has_extrinsic_ = true;
      return;
    }
    try {
      auto tf = tf_buffer_.lookupTransform(base_frame_, laser_frame, tf2::TimePointZero);
      laser_in_base_x_ = tf.transform.translation.x;
      laser_in_base_y_ = tf.transform.translation.y;
      laser_in_base_yaw_ = tf2::getYaw(tf.transform.rotation);
      has_extrinsic_ = true;
    } catch (const tf2::TransformException&) {
      // Fall back to zero lever-arm until static TF becomes available
    }
  }

  void publishCloud(const sensor_msgs::msg::LaserScan& scan,
                    const std::vector<Eigen::Vector2d>& pts) {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = scan.header;
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(pts.size());
    cloud.is_bigendian = false;
    cloud.is_dense = true;

    sensor_msgs::msg::PointField fx, fy, fz;
    fx.name = "x";
    fx.offset = 0;
    fx.datatype = sensor_msgs::msg::PointField::FLOAT32;
    fx.count = 1;
    fy.name = "y";
    fy.offset = 4;
    fy.datatype = sensor_msgs::msg::PointField::FLOAT32;
    fy.count = 1;
    fz.name = "z";
    fz.offset = 8;
    fz.datatype = sensor_msgs::msg::PointField::FLOAT32;
    fz.count = 1;

    cloud.fields = {fx, fy, fz};
    cloud.point_step = 12;
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.data.resize(cloud.row_step);

    for (size_t i = 0; i < pts.size(); ++i) {
      const float x = static_cast<float>(pts[i].x());
      const float y = static_cast<float>(pts[i].y());
      const float z = 0.0f;
      uint8_t* dst = cloud.data.data() + i * 12;
      std::memcpy(dst + 0, &x, 4);
      std::memcpy(dst + 4, &y, 4);
      std::memcpy(dst + 8, &z, 4);
    }
    cloud_pub_->publish(cloud);
  }

  void processPendingScans() {
    std::vector<PendingScan> ready;
    std::deque<ackermann_deskew::TimedPose2D> odom_snapshot;

    const rclcpp::Time now = this->now();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (pending_.empty()) {
        return;
      }
      while (!pending_.empty()) {
        const auto& front = pending_.front();
        const bool have_end_odom =
            !odom_buf_.empty() && (odom_buf_.back().stamp_sec >= front.t_end_sec);
        const bool timed_out = (now - front.queued_at).seconds() >= max_wait_sec_;
        if (have_end_odom || timed_out) {
          ready.push_back(front);
          pending_.pop_front();
        } else {
          break;
        }
      }
      if (!ready.empty()) {
        odom_snapshot = odom_buf_;
      }
    }

    const bool want_cloud = cloud_pub_->get_subscription_count() > 0;
    for (const auto& item : ready) {
      const auto& in = item.msg;
      lookupLaserExtrinsic(in->header.frame_id);
      sensor_msgs::msg::LaserScan out = *in;

      std::vector<Eigen::Vector2d> pts;
      if (odom_snapshot.size() >= 2) {
        double time_inc = static_cast<double>(in->time_increment);
        if (time_inc == 0.0 && !in->ranges.empty()) {
          const double dur = (in->scan_time > 0.0f) ? static_cast<double>(in->scan_time) : 0.10;
          time_inc = dur / static_cast<double>(in->ranges.size());
        }
        out.ranges = ackermann_deskew::deskewScanToStartFrame(
            in->ranges, in->angle_min, in->angle_increment,
            in->range_min, in->range_max, item.t_start_sec, time_inc,
            odom_snapshot, nullptr,
            laser_in_base_x_, laser_in_base_y_, laser_in_base_yaw_,
            &in->intensities, &out.intensities);
        // After deskewing all beams into header.stamp, residual intra-scan skew is removed
        out.time_increment = 0.0f;
      }

      if (self_filter_enable_ && has_extrinsic_) {
        ackermann_deskew::maskRobotFootprintHits(
            out.ranges, out.angle_min, out.angle_increment, out.range_min, out.range_max,
            laser_in_base_x_, laser_in_base_y_, laser_in_base_yaw_,
            self_filter_x_min_, self_filter_x_max_, self_filter_y_min_, self_filter_y_max_);
      }

      if (want_cloud) {
        pts.clear();
        pts.reserve(out.ranges.size());
        for (size_t i = 0; i < out.ranges.size(); ++i) {
          const float r = out.ranges[i];
          if (!std::isfinite(r) || r < out.range_min || r > out.range_max) {
            continue;
          }
          const double a = static_cast<double>(out.angle_min) +
                           static_cast<double>(i) * static_cast<double>(out.angle_increment);
          pts.emplace_back(r * std::cos(a), r * std::sin(a));
        }
      }

      scan_pub_->publish(out);
      if (want_cloud) {
        publishCloud(out, pts);
      }
    }
  }

  std::string input_scan_topic_;
  std::string output_scan_topic_;
  std::string output_cloud_topic_;
  std::string odom_topic_;
  std::string base_frame_;
  double max_wait_sec_{0.035};
  bool self_filter_enable_{true};
  double self_filter_x_min_{-0.20};
  double self_filter_x_max_{0.84};
  double self_filter_y_min_{-0.31};
  double self_filter_y_max_{0.31};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  double laser_in_base_x_{0.0};
  double laser_in_base_y_{0.0};
  double laser_in_base_yaw_{0.0};
  bool has_extrinsic_{false};

  std::mutex mutex_;
  std::deque<ackermann_deskew::TimedPose2D> odom_buf_;
  std::deque<PendingScan> pending_;

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ScanDeskewNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "ackermann_fgo_bringup/serial_protocol.hpp"

namespace {

inline double normalizeAngle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

speed_t toTermiosBaud(int baud) {
  switch (baud) {
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    case 500000:
      return B500000;
    case 921600:
      return B921600;
    default:
      return B921600;
  }
}

}  // namespace

class Stm32SerialBridgeNode : public rclcpp::Node {
public:
  Stm32SerialBridgeNode() : Node("stm32_serial_bridge_node") {
    port_name_ = this->declare_parameter<std::string>("port_name", "/dev/ttyACM0");
    baudrate_ = this->declare_parameter<int>("baudrate", 921600);
    wheel_base_ = this->declare_parameter<double>("wheel_base", 0.65);
    wheel_radius_ = this->declare_parameter<double>("wheel_radius", 0.08);
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
    imu_frame_ = this->declare_parameter<std::string>("imu_frame", "imu_link");
    publish_tf_ = this->declare_parameter<bool>("publish_tf", true);
    enable_motors_ = this->declare_parameter<bool>("enable_motors", true);
    max_linear_vel_ = this->declare_parameter<double>("max_linear_vel", 0.56);
    min_linear_vel_ = this->declare_parameter<double>("min_linear_vel", -0.25);
    max_angular_vel_ = this->declare_parameter<double>("max_angular_vel", 0.50);
    cmd_vel_timeout_sec_ = this->declare_parameter<double>("cmd_vel_timeout_sec", 0.20);
    sigma_omega_blend_ = this->declare_parameter<double>("sigma_omega_blend", 0.35);

    auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(50)).reliable();
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", sensor_qos);
    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", sensor_qos);
    joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 20);
    slip_diag_pub_ =
        this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/stm32/slip_diagnostics", 20);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 20,
        std::bind(&Stm32SerialBridgeNode::cmdVelCallback, this, std::placeholders::_1));

    estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/estop", 10,
        std::bind(&Stm32SerialBridgeNode::estopCallback, this, std::placeholders::_1));

    last_cmd_vel_time_ = this->now();
    last_packet_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());

    // 50 Hz command + heartbeat transmitter (guarantees < 200ms watchdog safety on STM32)
    cmd_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(20),
        std::bind(&Stm32SerialBridgeNode::sendCommandTimerCallback, this));

    running_.store(true);
    rx_thread_ = std::thread(&Stm32SerialBridgeNode::serialLoop, this);

    RCLCPP_INFO(this->get_logger(),
                "STM32 USB-UART Bridge started on %s @ %d baud (L=%.2fm, cmd_watchdog=%.0fms)",
                port_name_.c_str(), baudrate_, wheel_base_, cmd_vel_timeout_sec_ * 1000.0);
  }

  ~Stm32SerialBridgeNode() override {
    running_.store(false);
    if (rx_thread_.joinable()) {
      rx_thread_.join();
    }
    std::lock_guard<std::mutex> lock(fd_mutex_);
    if (serial_fd_ >= 0) {
      ackermann_proto::CommandPacket stop_pkt{};
      stop_pkt.header[0] = ackermann_proto::SYNC_BYTE_1;
      stop_pkt.header[1] = ackermann_proto::TYPE_COMMAND;
      stop_pkt.seq = tx_seq_++;
      stop_pkt.flags = ackermann_proto::CMD_FLAG_ESTOP;
      stop_pkt.crc8 = ackermann_proto::computeCrc8(
          reinterpret_cast<const uint8_t*>(&stop_pkt), sizeof(stop_pkt) - 1);
      const ssize_t written = ::write(serial_fd_, &stop_pkt, sizeof(stop_pkt));
      (void)written;
      ::close(serial_fd_);
      serial_fd_ = -1;
    }
  }

private:
  int openPort() const {
    int fd = ::open(port_name_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
      return -1;
    }

    struct termios tty {};
    if (::tcgetattr(fd, &tty) != 0) {
      ::close(fd);
      return -1;
    }
    ::cfmakeraw(&tty);
    tty.c_cflag &= ~(CSTOPB | CRTSCTS | PARENB);
    tty.c_cflag |= (CS8 | CREAD | CLOCAL);

    speed_t spd = toTermiosBaud(baudrate_);
    ::cfsetispeed(&tty, spd);
    ::cfsetospeed(&tty, spd);

    if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
      ::close(fd);
      return -1;
    }
    ::tcflush(fd, TCIOFLUSH);
    return fd;
  }

  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    cmd_v_ = static_cast<float>(msg->linear.x);
    cmd_omega_ = static_cast<float>(msg->angular.z);
    last_cmd_vel_time_ = this->now();
    has_received_cmd_ = true;
  }

  void estopCallback(const std_msgs::msg::Bool::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    estop_active_ = msg->data;
  }

  void sendCommandTimerCallback() {
    int fd_copy = -1;
    {
      std::lock_guard<std::mutex> lock(fd_mutex_);
      fd_copy = serial_fd_;
    }
    if (fd_copy < 0) {
      return;
    }

    float v_out = 0.0f;
    float w_out = 0.0f;
    bool estop = false;
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      estop = estop_active_;
      const double age = (this->now() - last_cmd_vel_time_).seconds();
      if (has_received_cmd_ && !estop && age <= cmd_vel_timeout_sec_) {
        v_out = static_cast<float>(
            std::clamp(static_cast<double>(cmd_v_), min_linear_vel_, max_linear_vel_));
        w_out = static_cast<float>(
            std::clamp(static_cast<double>(cmd_omega_), -max_angular_vel_, max_angular_vel_));
      }
    }

    ackermann_proto::CommandPacket pkt{};
    pkt.header[0] = ackermann_proto::SYNC_BYTE_1;
    pkt.header[1] = ackermann_proto::TYPE_COMMAND;
    pkt.seq = tx_seq_++;
    pkt.v_ref_mps = v_out;
    pkt.omega_ref_rps = w_out;
    pkt.flags = 0;
    if (enable_motors_ && !estop) {
      pkt.flags |= ackermann_proto::CMD_FLAG_ENABLE;
    }
    if (estop) {
      pkt.flags |= ackermann_proto::CMD_FLAG_ESTOP;
    }
    pkt.crc8 = ackermann_proto::computeCrc8(
        reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);

    std::lock_guard<std::mutex> lock(fd_mutex_);
    if (serial_fd_ >= 0) {
      const ssize_t written = ::write(serial_fd_, &pkt, sizeof(pkt));
      (void)written;
    }
  }

  void handleTelemetry(const ackermann_proto::TelemetryPacket& pkt) {
    // Timestamp immediately on Laptop CLOCK_MONOTONIC for tight sensor synchronization
    const rclcpp::Time stamp = this->now();

    const bool zupt = (pkt.flags & ackermann_proto::TEL_FLAG_ZUPT) != 0;
    const bool imu_valid = (pkt.flags & ackermann_proto::TEL_FLAG_IMU_VALID) != 0;

    const double vx = zupt ? 0.0 : 0.5 * (static_cast<double>(pkt.v_left_mps) +
                                          static_cast<double>(pkt.v_right_mps));
    const double steer = static_cast<double>(pkt.steer_rad);
    const double omega_steer = zupt ? 0.0 : (vx / wheel_base_) * std::tan(steer);
    const double omega_imu = static_cast<double>(pkt.gyro_z_rps);

    // Dynamic Yaw Blending: drop encoder steering trust automatically when slip residual spikes
    double omega_fused = omega_steer;
    double slip_residual_omega = 0.0;
    double w_odom = 1.0;
    if (imu_valid) {
      slip_residual_omega = std::abs(omega_steer - omega_imu);
      const double denom = 2.0 * sigma_omega_blend_ * sigma_omega_blend_;
      w_odom = 0.35 * std::exp(-(slip_residual_omega * slip_residual_omega) / denom);
      omega_fused = zupt ? 0.0 : (w_odom * omega_steer + (1.0 - w_odom) * omega_imu);
    }

    if (last_packet_time_.nanoseconds() > 0) {
      const double dt = (stamp - last_packet_time_).seconds();
      if (dt > 0.0 && dt < 0.25) {
        const double mid_yaw = odom_yaw_ + 0.5 * omega_fused * dt;
        odom_x_ += vx * std::cos(mid_yaw) * dt;
        odom_y_ += vx * std::sin(mid_yaw) * dt;
        odom_yaw_ = normalizeAngle(odom_yaw_ + omega_fused * dt);

        // Integrate rear wheel rotation angles for URDF joint_states
        wheel_angle_l_ = normalizeAngle(wheel_angle_l_ + (pkt.v_left_mps / wheel_radius_) * dt);
        wheel_angle_r_ = normalizeAngle(wheel_angle_r_ + (pkt.v_right_mps / wheel_radius_) * dt);
      }
    }
    last_packet_time_ = stamp;

    // 1. Publish /odom
    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = stamp;
    odom_msg.header.frame_id = odom_frame_;
    odom_msg.child_frame_id = base_frame_;
    odom_msg.pose.pose.position.x = odom_x_;
    odom_msg.pose.pose.position.y = odom_y_;
    tf2::Quaternion q_odom;
    q_odom.setRPY(0.0, 0.0, odom_yaw_);
    odom_msg.pose.pose.orientation = tf2::toMsg(q_odom);
    odom_msg.pose.covariance[0] = 0.01;
    odom_msg.pose.covariance[7] = 0.01;
    odom_msg.pose.covariance[35] = 0.02;
    odom_msg.twist.twist.linear.x = vx;
    odom_msg.twist.twist.linear.y = 0.0;  // Ackermann rear-axle NHC
    odom_msg.twist.twist.angular.z = omega_fused;
    odom_msg.twist.covariance[0] = 0.02;
    odom_msg.twist.covariance[7] = 0.001;
    odom_msg.twist.covariance[35] = 0.04;
    odom_pub_->publish(odom_msg);

    // 2. Publish TF odom -> base_footprint
    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp = stamp;
      tf_msg.header.frame_id = odom_frame_;
      tf_msg.child_frame_id = base_frame_;
      tf_msg.transform.translation.x = odom_x_;
      tf_msg.transform.translation.y = odom_y_;
      tf_msg.transform.translation.z = 0.0;
      tf_msg.transform.rotation = odom_msg.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf_msg);
    }

    // 3. Publish /imu/data when STM32 IMU stream is active
    if (imu_valid) {
      sensor_msgs::msg::Imu imu_msg;
      imu_msg.header.stamp = stamp;
      imu_msg.header.frame_id = imu_frame_;
      imu_msg.orientation.x = pkt.q_imu[0];
      imu_msg.orientation.y = pkt.q_imu[1];
      imu_msg.orientation.z = pkt.q_imu[2];
      imu_msg.orientation.w = pkt.q_imu[3];
      imu_msg.orientation_covariance[0] = 0.01;
      imu_msg.orientation_covariance[4] = 0.01;
      imu_msg.orientation_covariance[8] = 0.02;
      imu_msg.angular_velocity.z = omega_imu;
      imu_msg.angular_velocity_covariance[0] = 0.02;
      imu_msg.angular_velocity_covariance[4] = 0.02;
      imu_msg.angular_velocity_covariance[8] = 0.01;
      imu_msg.linear_acceleration.x = static_cast<double>(pkt.lin_acc_x_mps2);
      imu_msg.linear_acceleration_covariance[0] = 0.05;
      imu_msg.linear_acceleration_covariance[4] = 0.05;
      imu_msg.linear_acceleration_covariance[8] = 0.05;
      imu_pub_->publish(imu_msg);
    }

    // 4. Publish /joint_states for K2022 URDF visualization
    sensor_msgs::msg::JointState js;
    js.header.stamp = stamp;
    js.name = {
        "front_left_steering_joint",
        "front_right_steering_joint",
        "rear_left_wheel_joint",
        "rear_right_wheel_joint",
    };
    js.position = {steer, steer, wheel_angle_l_, wheel_angle_r_};
    js.velocity = {0.0, 0.0, pkt.v_left_mps / wheel_radius_, pkt.v_right_mps / wheel_radius_};
    joint_pub_->publish(js);

    // 5. Publish slip diagnostic residuals (S_omega, w_odom, v_diff_check)
    geometry_msgs::msg::Vector3Stamped diag;
    diag.header.stamp = stamp;
    diag.header.frame_id = base_frame_;
    diag.vector.x = slip_residual_omega;
    diag.vector.y = w_odom;
    diag.vector.z = static_cast<double>(pkt.lin_acc_x_mps2);
    slip_diag_pub_->publish(diag);
  }

  void serialLoop() {
    std::vector<uint8_t> rx_buf;
    rx_buf.reserve(4096);
    uint8_t chunk[512];

    while (running_.load() && rclcpp::ok()) {
      int fd_local = -1;
      {
        std::lock_guard<std::mutex> lock(fd_mutex_);
        fd_local = serial_fd_;
      }

      if (fd_local < 0) {
        fd_local = openPort();
        if (fd_local < 0) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                               "Waiting for STM32F407 USB-UART on %s...", port_name_.c_str());
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
          continue;
        }
        {
          std::lock_guard<std::mutex> lock(fd_mutex_);
          serial_fd_ = fd_local;
        }
        rx_buf.clear();
        RCLCPP_INFO(this->get_logger(), "Connected to STM32F407 on %s", port_name_.c_str());
      }

      struct pollfd pfd {};
      pfd.fd = fd_local;
      pfd.events = POLLIN;
      const int pret = ::poll(&pfd, 1, 50);
      if (pret < 0) {
        std::lock_guard<std::mutex> lock(fd_mutex_);
        ::close(serial_fd_);
        serial_fd_ = -1;
        continue;
      }
      if (pret == 0) {
        continue;
      }
      if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        std::lock_guard<std::mutex> lock(fd_mutex_);
        ::close(serial_fd_);
        serial_fd_ = -1;
        continue;
      }

      const ssize_t nread = ::read(fd_local, chunk, sizeof(chunk));
      if (nread <= 0) {
        if (nread == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) {
          std::lock_guard<std::mutex> lock(fd_mutex_);
          ::close(serial_fd_);
          serial_fd_ = -1;
        }
        continue;
      }

      rx_buf.insert(rx_buf.end(), chunk, chunk + nread);

      constexpr size_t kTelSize = sizeof(ackermann_proto::TelemetryPacket);
      size_t idx = 0;
      while (idx + kTelSize <= rx_buf.size()) {
        if (rx_buf[idx] != ackermann_proto::SYNC_BYTE_1 ||
            rx_buf[idx + 1] != ackermann_proto::TYPE_TELEMETRY) {
          ++idx;
          continue;
        }
        const uint8_t* ptr = rx_buf.data() + idx;
        if (ackermann_proto::computeCrc8(ptr, kTelSize - 1) != ptr[kTelSize - 1]) {
          ++idx;
          continue;
        }
        ackermann_proto::TelemetryPacket pkt;
        std::memcpy(&pkt, ptr, kTelSize);
        handleTelemetry(pkt);
        idx += kTelSize;
      }

      if (idx > 0) {
        rx_buf.erase(rx_buf.begin(), rx_buf.begin() + static_cast<std::ptrdiff_t>(idx));
      }
      if (rx_buf.size() > 4096) {
        rx_buf.clear();
      }
    }
  }

  std::string port_name_;
  int baudrate_{921600};
  double wheel_base_{0.65};
  double wheel_radius_{0.08};
  std::string odom_frame_;
  std::string base_frame_;
  std::string imu_frame_;
  bool publish_tf_{true};
  bool enable_motors_{true};
  double max_linear_vel_{0.56};
  double min_linear_vel_{-0.25};
  double max_angular_vel_{0.50};
  double cmd_vel_timeout_sec_{0.20};
  double sigma_omega_blend_{0.35};

  std::mutex fd_mutex_;
  int serial_fd_{-1};

  std::mutex cmd_mutex_;
  float cmd_v_{0.0f};
  float cmd_omega_{0.0f};
  bool estop_active_{false};
  bool has_received_cmd_{false};
  rclcpp::Time last_cmd_vel_time_{0, 0, RCL_ROS_TIME};
  uint16_t tx_seq_{0};

  double odom_x_{0.0};
  double odom_y_{0.0};
  double odom_yaw_{0.0};
  double wheel_angle_l_{0.0};
  double wheel_angle_r_{0.0};
  rclcpp::Time last_packet_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr slip_diag_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::TimerBase::SharedPtr cmd_timer_;

  std::atomic<bool> running_{false};
  std::thread rx_thread_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Stm32SerialBridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

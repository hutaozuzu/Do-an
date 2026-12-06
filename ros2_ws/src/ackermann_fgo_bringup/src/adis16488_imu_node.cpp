#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "ackermann_fgo_bringup/adis16488_parser.hpp"

namespace {

speed_t toTermiosBaud(int baud) {
  switch (baud) {
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    case 921600:
      return B921600;
    default:
      return B230400;
  }
}

}  // namespace

class Adis16488ImuNode : public rclcpp::Node {
public:
  Adis16488ImuNode() : Node("adis16488_imu_node") {
    port_name_ = this->declare_parameter<std::string>("port_name", "/dev/ttyUSB2");
    baudrate_ = this->declare_parameter<int>("baudrate", 460800);
    frame_id_ = this->declare_parameter<std::string>("frame_id", "imu_link");
    imu_topic_ = this->declare_parameter<std::string>("imu_topic", "/imu/data");
    ned_to_enu_ = this->declare_parameter<bool>("ned_to_enu", true);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(50)).reliable();
    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(imu_topic_, qos);

    running_.store(true);
    reader_thread_ = std::thread(&Adis16488ImuNode::serialLoop, this);

    RCLCPP_INFO(this->get_logger(),
                "ADIS16488 RS232 IMU driver started (%s @ %d baud -> %s, frame=%s, ned_to_enu=%s)",
                port_name_.c_str(), baudrate_, imu_topic_.c_str(), frame_id_.c_str(),
                ned_to_enu_ ? "true" : "false");
  }

  ~Adis16488ImuNode() override {
    running_.store(false);
    if (reader_thread_.joinable()) {
      reader_thread_.join();
    }
  }

private:
  int openSerialPort() const {
    int fd = ::open(port_name_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return -1;

    struct termios tty {};
    if (::tcgetattr(fd, &tty) != 0) {
      ::close(fd);
      return -1;
    }
    ::cfmakeraw(&tty);
    tty.c_cflag &= ~(CSTOPB | CRTSCTS | PARENB);
    tty.c_cflag |= (CS8 | CREAD | CLOCAL);

    const speed_t spd = toTermiosBaud(baudrate_);
    ::cfsetispeed(&tty, spd);
    ::cfsetospeed(&tty, spd);

    if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
      ::close(fd);
      return -1;
    }
    ::tcflush(fd, TCIFLUSH);
    return fd;
  }

  void publishSample(const adis16488::ImuSample& s) {
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = frame_id_;

    tf2::Quaternion q;
    q.setRPY(s.roll_rad, s.pitch_rad, s.yaw_rad);
    msg.orientation = tf2::toMsg(q);
    // Datasheet RMS: 0.2 deg roll/pitch, 0.3 deg dynamic yaw
    msg.orientation_covariance[0] = 1.2e-5;
    msg.orientation_covariance[4] = 1.2e-5;
    msg.orientation_covariance[8] = 2.8e-5;

    msg.angular_velocity.x = s.wx_rps;
    msg.angular_velocity.y = s.wy_rps;
    msg.angular_velocity.z = s.wz_rps;
    msg.angular_velocity_covariance[0] = 1.0e-5;
    msg.angular_velocity_covariance[4] = 1.0e-5;
    msg.angular_velocity_covariance[8] = 1.0e-5;

    msg.linear_acceleration.x = s.ax_mps2;
    msg.linear_acceleration.y = s.ay_mps2;
    msg.linear_acceleration.z = s.az_mps2;
    msg.linear_acceleration_covariance[0] = 2.0e-3;
    msg.linear_acceleration_covariance[4] = 2.0e-3;
    msg.linear_acceleration_covariance[8] = 2.0e-3;

    imu_pub_->publish(msg);
  }

  void serialLoop() {
    int fd = -1;
    char chunk[256];
    std::string line;
    line.reserve(128);
    size_t published = 0;

    while (running_.load() && rclcpp::ok()) {
      if (fd < 0) {
        fd = openSerialPort();
        if (fd < 0) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                               "Waiting for ADIS16488 IMU on %s (keep still 12s after power-on)...",
                               port_name_.c_str());
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
          continue;
        }
        RCLCPP_INFO(this->get_logger(), "Connected to ADIS16488 IMU on %s", port_name_.c_str());
        line.clear();
      }

      struct pollfd pfd {};
      pfd.fd = fd;
      pfd.events = POLLIN;
      const int pret = ::poll(&pfd, 1, 50);
      if (pret < 0 || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) {
        ::close(fd);
        fd = -1;
        continue;
      }
      if (pret == 0) continue;

      const ssize_t nread = ::read(fd, chunk, sizeof(chunk));
      if (nread <= 0) {
        if (nread == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) {
          ::close(fd);
          fd = -1;
        }
        continue;
      }

      for (ssize_t i = 0; i < nread; ++i) {
        const char c = chunk[i];
        if (c == '\r' || c == '\n') {
          if (!line.empty()) {
            adis16488::ImuSample sample;
            if (adis16488::parseAdis16488Line(line.c_str(), sample, ned_to_enu_)) {
              publishSample(sample);
              if (++published == 1) {
                RCLCPP_INFO(this->get_logger(),
                            "First ADIS16488 frame published (yaw=%.2f deg, wz=%.3f rad/s, az=%.2f m/s^2)",
                            sample.yaw_rad * 180.0 / M_PI, sample.wz_rps, sample.az_mps2);
              }
            }
            line.clear();
          }
        } else if (line.size() < 120) {
          line.push_back(c);
        } else {
          line.clear();
        }
      }
    }

    if (fd >= 0) ::close(fd);
  }

  std::string port_name_;
  int baudrate_{460800};
  std::string frame_id_;
  std::string imu_topic_;
  bool ned_to_enu_{true};

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  std::atomic<bool> running_{false};
  std::thread reader_thread_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Adis16488ImuNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace {

constexpr size_t kPacketSize = 47;
constexpr uint8_t kHeaderByte = 0x54;
constexpr uint8_t kVerLenByte = 0x2C;
constexpr int kPointsPerPacket = 12;

constexpr std::array<uint8_t, 256> kCrcTable = {
    0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae, 0xf2, 0xbf, 0x68, 0x25, 0x8b, 0xc6, 0x11, 0x5c,
    0xa9, 0xe4, 0x33, 0x7e, 0xd0, 0x9d, 0x4a, 0x07, 0x5b, 0x16, 0xc1, 0x8c, 0x22, 0x6f, 0xb8, 0xf5,
    0x1f, 0x52, 0x85, 0xc8, 0x66, 0x2b, 0xfc, 0xb1, 0xed, 0xa0, 0x77, 0x3a, 0x94, 0xd9, 0x0e, 0x43,
    0xb6, 0xfb, 0x2c, 0x61, 0xcf, 0x82, 0x55, 0x18, 0x44, 0x09, 0xde, 0x93, 0x3d, 0x70, 0xa7, 0xea,
    0x3e, 0x73, 0xa4, 0xe9, 0x47, 0x0a, 0xdd, 0x90, 0xcc, 0x81, 0x56, 0x1b, 0xb5, 0xf8, 0x2f, 0x62,
    0x97, 0xda, 0x0d, 0x40, 0xee, 0xa3, 0x74, 0x39, 0x65, 0x28, 0xff, 0xb2, 0x1c, 0x51, 0x86, 0xcb,
    0x21, 0x6c, 0xbb, 0xf6, 0x58, 0x15, 0xc2, 0x8f, 0xd3, 0x9e, 0x49, 0x04, 0xaa, 0xe7, 0x30, 0x7d,
    0x88, 0xc5, 0x12, 0x5f, 0xf1, 0xbc, 0x6b, 0x26, 0x7a, 0x37, 0xe0, 0xad, 0x03, 0x4e, 0x99, 0xd4,
    0x7c, 0x31, 0xe6, 0xab, 0x05, 0x48, 0x9f, 0xd2, 0x8e, 0xc3, 0x14, 0x59, 0xf7, 0xba, 0x6d, 0x20,
    0xd5, 0x98, 0x4f, 0x02, 0xac, 0xe1, 0x36, 0x7b, 0x27, 0x6a, 0xbd, 0xf0, 0x5e, 0x13, 0xc4, 0x89,
    0x63, 0x2e, 0xf9, 0xb4, 0x1a, 0x57, 0x80, 0xcd, 0x91, 0xdc, 0x0b, 0x46, 0xe8, 0xa5, 0x72, 0x3f,
    0xca, 0x87, 0x50, 0x1d, 0xb3, 0xfe, 0x29, 0x64, 0x38, 0x75, 0xa2, 0xef, 0x41, 0x0c, 0xdb, 0x96,
    0x42, 0x0f, 0xd8, 0x95, 0x3b, 0x76, 0xa1, 0xec, 0xb0, 0xfd, 0x2a, 0x67, 0xc9, 0x84, 0x53, 0x1e,
    0xeb, 0xa6, 0x71, 0x3c, 0x92, 0xdf, 0x08, 0x45, 0x19, 0x54, 0x83, 0xce, 0x60, 0x2d, 0xfa, 0xb7,
    0x5d, 0x10, 0xc7, 0x8a, 0x24, 0x69, 0xbe, 0xf3, 0xaf, 0xe2, 0x35, 0x78, 0xd6, 0x9b, 0x4c, 0x01,
    0xf4, 0xb9, 0x6e, 0x23, 0x8d, 0xc0, 0x17, 0x5a, 0x06, 0x4b, 0x9c, 0xd1, 0x7f, 0x32, 0xe5, 0xa8,
};

uint8_t computeCrc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; ++i) {
    crc = kCrcTable[(crc ^ data[i]) & 0xFF];
  }
  return crc;
}

uint16_t readUint16LE(const uint8_t* p) {
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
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
      return B230400;
  }
}

struct RawPoint {
  double angle_cw_deg{0.0};
  uint16_t dist_mm{0};
  uint8_t intensity{0};
};

}  // namespace

class LdLidarDriverNode : public rclcpp::Node {
public:
  LdLidarDriverNode() : Node("ldlidar_driver_node") {
    port_name_ = this->declare_parameter<std::string>("port_name", "/dev/ttyUSB0");
    baudrate_ = this->declare_parameter<int>("baudrate", 230400);
    frame_id_ = this->declare_parameter<std::string>("frame_id", "laser_frame");
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/scan");
    num_bins_ = std::clamp<int>(this->declare_parameter<int>("num_bins", 504), 180, 1440);
    range_min_ = this->declare_parameter<double>("range_min", 0.15);
    range_max_ = this->declare_parameter<double>("range_max", 12.0);
    min_intensity_ = this->declare_parameter<int>("min_intensity", 12);
    counterclockwise_ = this->declare_parameter<bool>("counterclockwise", true);
    yaw_offset_deg_ = this->declare_parameter<double>("yaw_offset_deg", 0.0);

    // Built-in speckle (ROR) & edge shadow filters replacing external laser_filters
    enable_speckle_filter_ = this->declare_parameter<bool>("enable_speckle_filter", true);
    speckle_radius_m_ = this->declare_parameter<double>("speckle_radius_m", 0.16);
    enable_shadow_filter_ = this->declare_parameter<bool>("enable_shadow_filter", true);
    shadow_jump_m_ = this->declare_parameter<double>("shadow_jump_m", 0.45);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(scan_topic_, qos);

    running_.store(true);
    reader_thread_ = std::thread(&LdLidarDriverNode::serialLoop, this);

    RCLCPP_INFO(this->get_logger(),
                "LDROBOT LiDAR driver started (%s @ %d baud -> %s, frame=%s, range=[%.2f, %.2f]m, filters=%s)",
                port_name_.c_str(), baudrate_, scan_topic_.c_str(), frame_id_.c_str(),
                range_min_, range_max_, enable_speckle_filter_ ? "ROR+Shadow" : "off");
  }

  ~LdLidarDriverNode() override {
    running_.store(false);
    if (reader_thread_.joinable()) {
      reader_thread_.join();
    }
  }

private:
  int openSerialPort() const {
    int fd = ::open(port_name_.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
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
    ::tcflush(fd, TCIFLUSH);
    return fd;
  }

  void applyScanFilters(std::vector<float>& ranges, std::vector<float>& intensities) const {
    const int n = static_cast<int>(ranges.size());
    const float inf_val = std::numeric_limits<float>::infinity();
    std::vector<bool> keep(static_cast<size_t>(n), true);

    if (enable_speckle_filter_) {
      // Remove isolated ghost points (sunlight / dust / single-ray reflections)
      const double angle_inc = (2.0 * M_PI) / static_cast<double>(n);
      const float r_thresh = static_cast<float>(speckle_radius_m_);
      for (int i = 0; i < n; ++i) {
        const float ri = ranges[static_cast<size_t>(i)];
        if (!std::isfinite(ri)) {
          continue;
        }
        int neighbors = 0;
        for (int off : {-2, -1, 1, 2}) {
          const int j = (i + off + n) % n;
          const float rj = ranges[static_cast<size_t>(j)];
          if (!std::isfinite(rj)) {
            continue;
          }
          const double dtheta = static_cast<double>(off) * angle_inc;
          const double dist2 = static_cast<double>(ri) * ri + static_cast<double>(rj) * rj -
                               2.0 * ri * rj * std::cos(dtheta);
          if (dist2 <= static_cast<double>(r_thresh) * r_thresh) {
            ++neighbors;
          }
        }
        if (neighbors == 0) {
          keep[static_cast<size_t>(i)] = false;
        }
      }
    }

    if (enable_shadow_filter_) {
      // Suppress mixed-pixel edge points on sharp depth discontinuities
      const float jump = static_cast<float>(shadow_jump_m_);
      for (int i = 0; i < n; ++i) {
        const float ri = ranges[static_cast<size_t>(i)];
        if (!std::isfinite(ri)) {
          continue;
        }
        const int prev = (i - 1 + n) % n;
        const int next = (i + 1) % n;
        const float rp = ranges[static_cast<size_t>(prev)];
        const float rn = ranges[static_cast<size_t>(next)];
        const bool jump_prev = std::isfinite(rp) && (std::abs(ri - rp) > jump);
        const bool jump_next = std::isfinite(rn) && (std::abs(ri - rn) > jump);
        if (jump_prev && jump_next) {
          keep[static_cast<size_t>(i)] = false;
        }
      }
    }

    for (int i = 0; i < n; ++i) {
      if (!keep[static_cast<size_t>(i)]) {
        ranges[static_cast<size_t>(i)] = inf_val;
        intensities[static_cast<size_t>(i)] = 0.0f;
      }
    }
  }

  void publishRevolution(const std::vector<RawPoint>& pts, const rclcpp::Time& scan_start_stamp,
                         double scan_duration_sec) {
    sensor_msgs::msg::LaserScan msg;
    const float angle_inc = static_cast<float>((2.0 * M_PI) / static_cast<double>(num_bins_));
    const double clamped_dur = std::clamp(scan_duration_sec, 0.04, 0.50);

    // LD06/LD19 sweeps CW (0->360 over t_start->t_end). When flipped to CCW bins (360-deg),
    // bin 0 was measured at t_end and increasing bins step backwards in time (negative time_increment).
    // shortcut: assumes yaw_offset_deg == 0 for linear time_increment; store per-beam stamps if rotated.
    const double dt_bin = clamped_dur / static_cast<double>(num_bins_);
    if (counterclockwise_) {
      msg.header.stamp = scan_start_stamp + rclcpp::Duration::from_seconds(clamped_dur);
      msg.time_increment = -static_cast<float>(dt_bin);
    } else {
      msg.header.stamp = scan_start_stamp;
      msg.time_increment = static_cast<float>(dt_bin);
    }
    msg.header.frame_id = frame_id_;

    msg.angle_min = 0.0f;
    msg.angle_increment = angle_inc;
    msg.angle_max = msg.angle_min + static_cast<float>(num_bins_ - 1) * angle_inc;
    msg.scan_time = static_cast<float>(clamped_dur);
    msg.range_min = static_cast<float>(range_min_);
    msg.range_max = static_cast<float>(range_max_);

    const float inf_val = std::numeric_limits<float>::infinity();
    msg.ranges.assign(static_cast<size_t>(num_bins_), inf_val);
    msg.intensities.assign(static_cast<size_t>(num_bins_), 0.0f);

    for (const auto& pt : pts) {
      if (pt.dist_mm == 0 || static_cast<int>(pt.intensity) < min_intensity_) {
        continue;
      }
      const float r_m = static_cast<float>(pt.dist_mm) * 0.001f;
      if (r_m < msg.range_min || r_m > msg.range_max) {
        continue;
      }

      double deg = counterclockwise_ ? (360.0 - pt.angle_cw_deg) : pt.angle_cw_deg;
      deg = std::fmod(deg + yaw_offset_deg_, 360.0);
      if (deg < 0.0) {
        deg += 360.0;
      }

      const double rad = deg * (M_PI / 180.0);
      int bin = static_cast<int>(std::llround(rad / static_cast<double>(angle_inc))) % num_bins_;
      if (bin < 0) {
        bin += num_bins_;
      }

      const size_t idx = static_cast<size_t>(bin);
      if (r_m < msg.ranges[idx]) {
        msg.ranges[idx] = r_m;
        msg.intensities[idx] = static_cast<float>(pt.intensity);
      }
    }

    applyScanFilters(msg.ranges, msg.intensities);
    scan_pub_->publish(msg);
  }

  void serialLoop() {
    std::vector<uint8_t> rx_buf;
    rx_buf.reserve(4096);

    std::vector<RawPoint> rev_points;
    rev_points.reserve(720);

    bool has_prev_angle = false;
    double prev_angle_cw = 0.0;
    rclcpp::Time rev_start_ros = this->now();
    auto rev_start_tp = std::chrono::steady_clock::now();
    size_t published_scans = 0;

    int fd = -1;
    uint8_t chunk[1024];

    while (running_.load() && rclcpp::ok()) {
      if (fd < 0) {
        fd = openSerialPort();
        if (fd < 0) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                               "Waiting for LD06/LD19 LiDAR on %s...", port_name_.c_str());
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
          continue;
        }
        RCLCPP_INFO(this->get_logger(), "Connected to LD06/LD19 LiDAR on %s", port_name_.c_str());
        rx_buf.clear();
        rev_points.clear();
        has_prev_angle = false;
        rev_start_ros = this->now();
        rev_start_tp = std::chrono::steady_clock::now();
      }

      struct pollfd pfd {};
      pfd.fd = fd;
      pfd.events = POLLIN;
      int pret = ::poll(&pfd, 1, 50);
      if (pret < 0) {
        ::close(fd);
        fd = -1;
        continue;
      }
      if (pret == 0) {
        continue;
      }
      if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        ::close(fd);
        fd = -1;
        continue;
      }

      ssize_t nread = ::read(fd, chunk, sizeof(chunk));
      if (nread <= 0) {
        if (nread == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) {
          ::close(fd);
          fd = -1;
        }
        continue;
      }

      rx_buf.insert(rx_buf.end(), chunk, chunk + nread);

      size_t idx = 0;
      while (idx + kPacketSize <= rx_buf.size()) {
        if (rx_buf[idx] != kHeaderByte || rx_buf[idx + 1] != kVerLenByte) {
          ++idx;
          continue;
        }
        const uint8_t* pkt = rx_buf.data() + idx;
        if (computeCrc8(pkt, kPacketSize - 1) != pkt[kPacketSize - 1]) {
          ++idx;
          continue;
        }

        const uint16_t speed_dps = readUint16LE(pkt + 2);
        const uint16_t start_raw = readUint16LE(pkt + 4);
        const uint16_t end_raw = readUint16LE(pkt + 42);

        const double start_deg = static_cast<double>(start_raw % 36000) * 0.01;
        const double end_deg = static_cast<double>(end_raw % 36000) * 0.01;
        double span_deg = end_deg - start_deg;
        if (span_deg < 0.0) {
          span_deg += 360.0;
        }

        if (span_deg <= 40.0) {
          for (int i = 0; i < kPointsPerPacket; ++i) {
            double ang_cw = start_deg + span_deg * (static_cast<double>(i) / (kPointsPerPacket - 1));
            if (ang_cw >= 360.0) {
              ang_cw -= 360.0;
            }

            if (has_prev_angle && prev_angle_cw > 300.0 && ang_cw < 60.0) {
              const auto now_tp = std::chrono::steady_clock::now();
              const rclcpp::Time now_ros = this->now();
              const double dt = std::chrono::duration<double>(now_tp - rev_start_tp).count();

              if (rev_points.size() >= 360) {
                publishRevolution(rev_points, rev_start_ros, dt);
                ++published_scans;
                if (published_scans == 1) {
                  RCLCPP_INFO(this->get_logger(),
                              "First filtered 360 scan published (%zu raw points, %.2f Hz)",
                              rev_points.size(), speed_dps / 360.0);
                }
              }
              rev_start_tp = now_tp;
              rev_start_ros = now_ros;
              rev_points.clear();
            }

            const uint8_t* pt_ptr = pkt + 6 + i * 3;
            RawPoint rp;
            rp.angle_cw_deg = ang_cw;
            rp.dist_mm = readUint16LE(pt_ptr);
            rp.intensity = pt_ptr[2];
            rev_points.push_back(rp);

            prev_angle_cw = ang_cw;
            has_prev_angle = true;
          }
        }

        idx += kPacketSize;
      }

      if (idx > 0) {
        rx_buf.erase(rx_buf.begin(), rx_buf.begin() + static_cast<std::ptrdiff_t>(idx));
      }
      if (rx_buf.size() > 8192) {
        rx_buf.clear();
      }
    }

    if (fd >= 0) {
      ::close(fd);
    }
  }

  std::string port_name_;
  int baudrate_{230400};
  std::string frame_id_;
  std::string scan_topic_;
  int num_bins_{504};
  double range_min_{0.15};
  double range_max_{12.0};
  int min_intensity_{12};
  bool counterclockwise_{true};
  double yaw_offset_deg_{0.0};
  bool enable_speckle_filter_{true};
  double speckle_radius_m_{0.16};
  bool enable_shadow_filter_{true};
  double shadow_jump_m_{0.45};

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  std::atomic<bool> running_{false};
  std::thread reader_thread_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LdLidarDriverNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

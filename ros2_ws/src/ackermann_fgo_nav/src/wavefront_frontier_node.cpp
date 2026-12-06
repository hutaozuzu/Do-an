#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace {

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

inline double normalizeAngle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

struct FrontierCluster {
  std::vector<std::pair<int, int>> cells;
  double goal_x{0.0};
  double goal_y{0.0};
  double size_m{0.0};
  double dist_m{0.0};
  double utility{0.0};
};

}  // namespace

class WavefrontFrontierNode : public rclcpp::Node {
public:
  WavefrontFrontierNode()
      : Node("wavefront_frontier_node"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
    min_frontier_size_ = this->declare_parameter<int>("min_frontier_size", 6);
    potential_scale_ = this->declare_parameter<double>("potential_scale", 1.5);
    gain_scale_ = this->declare_parameter<double>("gain_scale", 1.2);
    heading_scale_ = this->declare_parameter<double>("heading_scale", 0.35);
    progress_timeout_sec_ = this->declare_parameter<double>("progress_timeout", 15.0);
    blacklist_radius_ = this->declare_parameter<double>("blacklist_radius", 0.75);
    planner_period_sec_ = this->declare_parameter<double>("planner_period", 2.0);
    obstacle_clearance_cells_ = this->declare_parameter<int>("obstacle_clearance_cells", 8);

    last_progress_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());

    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", map_qos,
        std::bind(&WavefrontFrontierNode::mapCallback, this, std::placeholders::_1));

    frontier_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/explore/frontiers", 10);

    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(planner_period_sec_ * 1000.0)),
        std::bind(&WavefrontFrontierNode::explorationTick, this));

    RCLCPP_INFO(this->get_logger(),
                "Wavefront Frontier Explorer initialized (base_frame=%s, clearance=%d cells)",
                base_frame_.c_str(), obstacle_clearance_cells_);
  }

private:
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(map_mutex_);
    latest_map_ = msg;
  }

  bool getRobotPose(double& x, double& y, double& yaw) {
    try {
      auto tf = tf_buffer_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
      x = tf.transform.translation.x;
      y = tf.transform.translation.y;
      yaw = tf2::getYaw(tf.transform.rotation);
      return true;
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  static bool isFree(int8_t v) { return v >= 0 && v < 45; }
  static bool isOccupied(int8_t v) { return v >= 65; }

  bool isNearObstacle(const nav_msgs::msg::OccupancyGrid& map, int gx, int gy, int radius) const {
    const int w = static_cast<int>(map.info.width);
    const int h = static_cast<int>(map.info.height);
    for (int dy = -radius; dy <= radius; ++dy) {
      for (int dx = -radius; dx <= radius; ++dx) {
        const int nx = gx + dx;
        const int ny = gy + dy;
        if (nx < 0 || nx >= w || ny < 0 || ny >= h) return true;
        if (isOccupied(map.data[static_cast<size_t>(ny * w + nx)])) return true;
      }
    }
    return false;
  }

  bool isFrontierCell(const nav_msgs::msg::OccupancyGrid& map, int gx, int gy) const {
    const int w = static_cast<int>(map.info.width);
    const int h = static_cast<int>(map.info.height);
    if (!isFree(map.data[static_cast<size_t>(gy * w + gx)])) return false;

    const int dx4[4] = {1, -1, 0, 0};
    const int dy4[4] = {0, 0, 1, -1};
    for (int k = 0; k < 4; ++k) {
      const int nx = gx + dx4[k];
      const int ny = gy + dy4[k];
      if (nx >= 0 && nx < w && ny >= 0 && ny < h) {
        if (map.data[static_cast<size_t>(ny * w + nx)] == -1) {
          return true;
        }
      }
    }
    return false;
  }

  std::vector<FrontierCluster> detectFrontiers(const nav_msgs::msg::OccupancyGrid& map,
                                               double rx, double ry, double ryaw) const {
    std::vector<FrontierCluster> clusters;
    const int w = static_cast<int>(map.info.width);
    const int h = static_cast<int>(map.info.height);
    const double res = map.info.resolution;
    const double ox = map.info.origin.position.x;
    const double oy = map.info.origin.position.y;

    int sx = static_cast<int>(std::floor((rx - ox) / res));
    int sy = static_cast<int>(std::floor((ry - oy) / res));
    if (sx < 0 || sx >= w || sy < 0 || sy >= h) return clusters;

    if (!isFree(map.data[static_cast<size_t>(sy * w + sx)])) {
      bool found = false;
      for (int r = 1; r <= 8 && !found; ++r) {
        for (int dy = -r; dy <= r && !found; ++dy) {
          for (int dx = -r; dx <= r && !found; ++dx) {
            const int nx = sx + dx;
            const int ny = sy + dy;
            if (nx >= 0 && nx < w && ny >= 0 && ny < h &&
                isFree(map.data[static_cast<size_t>(ny * w + nx)])) {
              sx = nx;
              sy = ny;
              found = true;
            }
          }
        }
      }
      if (!found) return clusters;
    }

    std::vector<uint8_t> map_visited(static_cast<size_t>(w * h), 0);
    std::vector<uint8_t> frontier_flag(static_cast<size_t>(w * h), 0);
    std::queue<int> bfs;
    const int start_idx = sy * w + sx;
    bfs.push(start_idx);
    map_visited[static_cast<size_t>(start_idx)] = 1;

    const int dx8[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int dy8[8] = {0, 0, 1, -1, 1, -1, 1, -1};

    std::vector<int> frontier_indices;
    while (!bfs.empty()) {
      const int cur = bfs.front();
      bfs.pop();
      const int cx = cur % w;
      const int cy = cur / w;

      for (int k = 0; k < 8; ++k) {
        const int nx = cx + dx8[k];
        const int ny = cy + dy8[k];
        if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
        const int nidx = ny * w + nx;
        if (map_visited[static_cast<size_t>(nidx)]) continue;

        if (isFree(map.data[static_cast<size_t>(nidx)])) {
          map_visited[static_cast<size_t>(nidx)] = 1;
          bfs.push(nidx);
          if (isFrontierCell(map, nx, ny)) {
            frontier_flag[static_cast<size_t>(nidx)] = 1;
            frontier_indices.push_back(nidx);
          }
        }
      }
    }

    std::vector<uint8_t> f_visited(static_cast<size_t>(w * h), 0);
    for (int fidx : frontier_indices) {
      if (f_visited[static_cast<size_t>(fidx)]) continue;

      FrontierCluster fc;
      std::queue<int> fq;
      fq.push(fidx);
      f_visited[static_cast<size_t>(fidx)] = 1;

      while (!fq.empty()) {
        const int cur = fq.front();
        fq.pop();
        const int cx = cur % w;
        const int cy = cur / w;
        fc.cells.emplace_back(cx, cy);

        for (int k = 0; k < 8; ++k) {
          const int nx = cx + dx8[k];
          const int ny = cy + dy8[k];
          if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
          const int nidx = ny * w + nx;
          if (!f_visited[static_cast<size_t>(nidx)] && frontier_flag[static_cast<size_t>(nidx)]) {
            f_visited[static_cast<size_t>(nidx)] = 1;
            fq.push(nidx);
          }
        }
      }

      if (static_cast<int>(fc.cells.size()) < min_frontier_size_) continue;

      double sum_x = 0.0, sum_y = 0.0;
      for (const auto& cell : fc.cells) {
        sum_x += ox + (cell.first + 0.5) * res;
        sum_y += oy + (cell.second + 0.5) * res;
      }
      const double cent_x = sum_x / static_cast<double>(fc.cells.size());
      const double cent_y = sum_y / static_cast<double>(fc.cells.size());

      double best_score = std::numeric_limits<double>::max();
      bool found_safe = false;
      for (const auto& cell : fc.cells) {
        if (!isNearObstacle(map, cell.first, cell.second, obstacle_clearance_cells_)) {
          const double wx = ox + (cell.first + 0.5) * res;
          const double wy = oy + (cell.second + 0.5) * res;
          const double d_cent = std::hypot(wx - cent_x, wy - cent_y);
          if (d_cent < best_score) {
            best_score = d_cent;
            fc.goal_x = wx;
            fc.goal_y = wy;
            found_safe = true;
          }
        }
      }

      if (!found_safe) {
        const double dx = rx - cent_x;
        const double dy = ry - cent_y;
        const double len = std::hypot(dx, dy);
        if (len > 0.6) {
          fc.goal_x = cent_x + 0.45 * (dx / len);
          fc.goal_y = cent_y + 0.45 * (dy / len);
          const int gx = static_cast<int>(std::floor((fc.goal_x - ox) / res));
          const int gy = static_cast<int>(std::floor((fc.goal_y - oy) / res));
          const int min_fb_clearance = std::max(4, obstacle_clearance_cells_ / 2);
          if (gx < 0 || gx >= w || gy < 0 || gy >= h ||
              !isFree(map.data[static_cast<size_t>(gy * w + gx)]) ||
              isNearObstacle(map, gx, gy, min_fb_clearance)) {
            continue;
          }
        } else {
          continue;
        }
      }

      fc.dist_m = std::hypot(fc.goal_x - rx, fc.goal_y - ry);
      if (fc.dist_m < 0.70) continue;  // Respect Ackermann chassis clearance

      fc.size_m = static_cast<double>(fc.cells.size()) * res;
      const double bearing = std::atan2(fc.goal_y - ry, fc.goal_x - rx);
      const double heading_err = std::abs(normalizeAngle(bearing - ryaw));
      fc.utility = gain_scale_ * fc.size_m - potential_scale_ * fc.dist_m -
                   heading_scale_ * heading_err;
      clusters.push_back(std::move(fc));
    }

    std::sort(clusters.begin(), clusters.end(),
              [](const FrontierCluster& a, const FrontierCluster& b) {
                return a.utility > b.utility;
              });
    return clusters;
  }

  bool isBlacklisted(double gx, double gy) const {
    for (const auto& bg : blacklist_) {
      if (std::hypot(gx - bg.first, gy - bg.second) < blacklist_radius_) {
        return true;
      }
    }
    return false;
  }

  void publishFrontierMarkers(const std::vector<FrontierCluster>& clusters,
                              const FrontierCluster* selected,
                              const rclcpp::Time& stamp) {
    visualization_msgs::msg::MarkerArray marr;
    visualization_msgs::msg::Marker clear_m;
    clear_m.action = visualization_msgs::msg::Marker::DELETEALL;
    marr.markers.push_back(clear_m);

    int id = 1;
    for (const auto& fc : clusters) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = map_frame_;
      m.header.stamp = stamp;
      m.ns = "frontiers";
      m.id = id++;
      m.type = visualization_msgs::msg::Marker::POINTS;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.scale.x = 0.06;
      m.scale.y = 0.06;
      m.color.r = 0.0f;
      m.color.g = 0.75f;
      m.color.b = 1.0f;
      m.color.a = 0.85f;
      for (const auto& c : fc.cells) {
        geometry_msgs::msg::Point pt;
        pt.x = last_map_origin_x_ + (c.first + 0.5) * last_map_res_;
        pt.y = last_map_origin_y_ + (c.second + 0.5) * last_map_res_;
        pt.z = 0.04;
        m.points.push_back(pt);
      }
      marr.markers.push_back(m);
    }

    if (selected != nullptr) {
      visualization_msgs::msg::Marker target;
      target.header.frame_id = map_frame_;
      target.header.stamp = stamp;
      target.ns = "selected_frontier";
      target.id = 9999;
      target.type = visualization_msgs::msg::Marker::SPHERE;
      target.action = visualization_msgs::msg::Marker::ADD;
      target.pose.position.x = selected->goal_x;
      target.pose.position.y = selected->goal_y;
      target.pose.position.z = 0.15;
      target.scale.x = 0.28;
      target.scale.y = 0.28;
      target.scale.z = 0.28;
      target.color.r = 1.0f;
      target.color.g = 0.2f;
      target.color.b = 0.2f;
      target.color.a = 0.95f;
      marr.markers.push_back(target);
    }

    frontier_pub_->publish(marr);
  }

  void sendGoal(double gx, double gy, double rx, double ry) {
    if (!nav_client_->wait_for_action_server(std::chrono::milliseconds(200))) {
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Waiting for Nav2 navigate_to_pose action server...");
      return;
    }

    NavigateToPose::Goal goal_msg;
    goal_msg.pose.header.frame_id = map_frame_;
    goal_msg.pose.header.stamp = this->now();
    goal_msg.pose.pose.position.x = gx;
    goal_msg.pose.pose.position.y = gy;
    const double yaw = std::atan2(gy - ry, gx - rx);
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    goal_msg.pose.pose.orientation = tf2::toMsg(q);

    active_goal_x_ = gx;
    active_goal_y_ = gy;
    has_active_goal_ = true;
    const uint64_t gid = ++active_goal_id_;
    last_progress_time_ = this->now();
    last_progress_x_ = rx;
    last_progress_y_ = ry;

    RCLCPP_INFO(this->get_logger(), "Sending Ackermann frontier goal: (%.2f, %.2f)", gx, gy);

    auto send_opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    send_opts.goal_response_callback =
        [this, gid](const GoalHandleNav::SharedPtr& handle) {
          if (gid != active_goal_id_) {
            // The goal may have been accepted after its progress timeout. Do not
            // leave that late-arriving goal running in Nav2.
            if (handle) {
              nav_client_->async_cancel_goal(handle);
            }
            return;
          }
          if (!handle) {
            has_active_goal_ = false;
          } else {
            active_goal_handle_ = handle;
          }
        };
    send_opts.result_callback =
        [this, gid, gx, gy](const GoalHandleNav::WrappedResult& result) {
          if (gid != active_goal_id_) return;
          has_active_goal_ = false;
          active_goal_handle_.reset();
          if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            RCLCPP_INFO(this->get_logger(), "Reached frontier goal (%.2f, %.2f).", gx, gy);
          } else if (result.code == rclcpp_action::ResultCode::ABORTED) {
            RCLCPP_WARN(this->get_logger(),
                        "Frontier goal (%.2f, %.2f) ABORTED; blacklisting.", gx, gy);
            blacklist_.emplace_back(gx, gy);
          }
        };

    nav_client_->async_send_goal(goal_msg, send_opts);
  }

  void explorationTick() {
    nav_msgs::msg::OccupancyGrid::SharedPtr map;
    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      map = latest_map_;
    }
    if (!map) return;

    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    if (!getRobotPose(rx, ry, ryaw)) return;

    last_map_res_ = map->info.resolution;
    last_map_origin_x_ = map->info.origin.position.x;
    last_map_origin_y_ = map->info.origin.position.y;

    auto clusters = detectFrontiers(*map, rx, ry, ryaw);
    const FrontierCluster* best = nullptr;
    for (const auto& fc : clusters) {
      if (!isBlacklisted(fc.goal_x, fc.goal_y)) {
        best = &fc;
        break;
      }
    }

    publishFrontierMarkers(clusters, best, this->now());

    // Process the active goal before checking whether a new frontier exists.
    // Otherwise an empty/all-blacklisted frontier set can bypass this timeout.
    if (has_active_goal_) {
      const double moved = std::hypot(rx - last_progress_x_, ry - last_progress_y_);
      const rclcpp::Time now = this->now();
      if (moved >= 0.15) {
        last_progress_x_ = rx;
        last_progress_y_ = ry;
        last_progress_time_ = now;
      } else if ((now - last_progress_time_).seconds() > progress_timeout_sec_) {
        RCLCPP_WARN(this->get_logger(), "Frontier progress timeout; blacklisting (%.2f, %.2f).",
                    active_goal_x_, active_goal_y_);
        blacklist_.emplace_back(active_goal_x_, active_goal_y_);
        ++active_goal_id_;  // Invalidate callbacks belonging to the timed-out goal.
        if (active_goal_handle_) {
          nav_client_->async_cancel_goal(active_goal_handle_);
        }
        has_active_goal_ = false;
        active_goal_handle_.reset();
      }
      return;
    }

    if (best == nullptr) {
      if (!clusters.empty() && !blacklist_.empty()) {
        blacklist_.clear();
      }
      return;
    }

    sendGoal(best->goal_x, best->goal_y, rx, ry);
  }

  std::string map_frame_;
  std::string base_frame_;
  int min_frontier_size_{6};
  double potential_scale_{1.5};
  double gain_scale_{1.2};
  double heading_scale_{0.35};
  double progress_timeout_sec_{15.0};
  double blacklist_radius_{0.75};
  double planner_period_sec_{2.0};
  int obstacle_clearance_cells_{8};

  std::mutex map_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
  double last_map_res_{0.05};
  double last_map_origin_x_{0.0};
  double last_map_origin_y_{0.0};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr frontier_pub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool has_active_goal_{false};
  double active_goal_x_{0.0};
  double active_goal_y_{0.0};
  double last_progress_x_{0.0};
  double last_progress_y_{0.0};
  rclcpp::Time last_progress_time_{0, 0, RCL_ROS_TIME};
  uint64_t active_goal_id_{0};
  GoalHandleNav::SharedPtr active_goal_handle_;
  std::vector<std::pair<double, double>> blacklist_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<WavefrontFrontierNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

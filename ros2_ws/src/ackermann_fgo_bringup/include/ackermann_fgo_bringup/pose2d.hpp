#pragma once

#include <cmath>

namespace ackermann_common {

inline double normalizeAngle(double angle) {
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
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

}  // namespace ackermann_common

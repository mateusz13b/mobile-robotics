#pragma once

#include <deque>
#include <vector>

#include "racer_core/safety_gate.hpp"

namespace racer_core
{

struct Pose
{
  double x{0.0};
  double y{0.0};
  double heading{0.0};
};

/// The points as a robot at this pose sees them.
std::vector<Point> seen_from(const Pose & pose, const std::vector<Point> & points);

/// Closes the way the robot came from with an imaginary wall.
///
/// To a lidar the track looks the same in both directions, so a robot that swerves around an
/// obstacle may find the way back more inviting than the way on. The wall stands across the
/// robot's trail, about `distance` behind it, and moves up only when the robot gets further away.
class WayBack
{
public:
  explicit WayBack(double distance = 1.5, double half_width = 1.0);

  /// Takes the next pose in a frame that stays put, such as odometry.
  void update(const Pose & pose);

  /// The wall as the robot sees it from its last pose; empty until it has gone far enough.
  std::vector<Point> wall() const;

private:
  double distance_;
  double half_width_;
  bool closed_{false};
  std::deque<Pose> trail_;  // the first pose is where the wall stands
  Pose pose_;
};

}  // namespace racer_core

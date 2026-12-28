#pragma once

#include "racer_core/drive_command.hpp"
#include "racer_core/scan.hpp"

namespace racer_core
{

enum class Side {left, right};

struct WallFollowerConfig
{
  Side side{Side::right};
  double distance{0.7};        // m, to keep between the turning centre and the wall
  double lookahead{0.8};       // m, how far ahead the distance is predicted
  double max_curvature{2.0};   // 1/m
  double max_speed{1.2};       // m/s
  double min_speed{0.2};       // m/s, keeps the robot turning when a wall is right ahead
  double lateral_accel{1.5};   // m/s^2, limits speed in bends
  double brake{1.5};           // m/s^2, limits speed towards a wall ahead
  double stop_distance{0.45};  // m, from the lidar
};

/// Drives along one wall at a fixed distance: the simple driver that others must beat.
///
/// Two beams, one square to the robot and one 45 degrees ahead of it, give the distance to the
/// wall and the angle to it. The robot steers so that the distance is right a little further on.
class WallFollower
{
public:
  explicit WallFollower(const WallFollowerConfig & config = {});

  DriveCommand drive(const Scan & scan) const;

private:
  WallFollowerConfig config_;
};

}  // namespace racer_core

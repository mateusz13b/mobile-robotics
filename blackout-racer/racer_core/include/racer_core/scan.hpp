#pragma once

#include <vector>

namespace racer_core
{

/// One turn of the lidar. Angles are in the robot frame: 0 is ahead, positive to the left.
struct Scan
{
  double angle_min{0.0};        // rad
  double angle_increment{0.0};  // rad
  std::vector<double> ranges;   // m, infinite where nothing was hit

  /// Median range within `half_width` of `angle`, so that a single bad reading has no effect.
  double range_at(double angle, double half_width) const;

  /// Shortest range within `half_width` of `angle`.
  double closest(double angle, double half_width) const;

private:
  std::vector<double> sector(double angle, double half_width) const;
};

}  // namespace racer_core

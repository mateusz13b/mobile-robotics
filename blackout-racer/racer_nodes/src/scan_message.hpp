#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

#include "racer_core/scan.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

// The lidar sits on the robot's turning centre and looks ahead, so its frame serves as the robot's.
inline racer_core::Scan from_message(const sensor_msgs::msg::LaserScan & message)
{
  racer_core::Scan scan{message.angle_min, message.angle_increment, {}};
  scan.ranges.reserve(message.ranges.size());
  for (const double range : message.ranges) {
    if (std::isnan(range) || range > message.range_max) {
      scan.ranges.push_back(std::numeric_limits<double>::infinity());
    } else {
      scan.ranges.push_back(std::max(range, static_cast<double>(message.range_min)));
    }
  }
  return scan;
}

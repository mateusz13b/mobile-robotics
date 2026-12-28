#pragma once

#include <vector>

#include "racer_core/drive_command.hpp"

namespace racer_core
{

struct Point
{
  double x{0.0};
  double y{0.0};
};

struct SafetyGateConfig
{
  double half_length{0.20};    // m, robot outline around its turning centre
  double half_width{0.19};     // m, wheels included
  double margin{0.05};         // m, distance to keep from any obstacle
  double max_accel{3.0};       // m/s^2, how fast the robot can pick up speed
  double max_turn_accel{12.0};  // rad/s^2
  double brake{2.5};           // m/s^2, below what the robot can do, to leave a reserve
  double turn_brake{10.0};     // rad/s^2
  double min_latency{0.02};    // s, before a new command has any effect, at best
  double latency{0.06};        // s, the same at worst
  double period{0.04};         // s, how long a command may last before the next check
};

/// Lets a command through only if the robot can still stop after it without touching anything.
///
/// Every check plays the motion forward: the previous command for `latency`, because the robot
/// is still answering that one, then the new command for `period`, then full braking. If the outline would come too close to an obstacle on the way,
/// the command is slowed down along the same curve until it fits. The motion is played for the
/// shortest and the longest latency: in a bend at full speed they end in different places. Because braking was already
/// checked one step earlier, there is a safe way out as long as obstacles stand still, the data
/// are fresh and the next check comes in time. The margin covers small deviations from that.
class SafetyGate
{
public:
  explicit SafetyGate(const SafetyGateConfig & config = {});

  /// `previous` is the last command sent to the motors, `current` the measured motion.
  /// `obstacles` are in the robot frame: x forward, y left, origin at the turning centre.
  DriveCommand limit(
    const DriveCommand & request, const DriveCommand & previous, const DriveCommand & current,
    const std::vector<Point> & obstacles) const;

  /// Distance from the robot outline to a point; negative inside.
  double clearance(const Point & point) const;

private:
  struct Watched
  {
    Point point;
    double min_clearance;
  };

  bool can_stop(
    const DriveCommand & command, const DriveCommand & previous, const DriveCommand & current,
    const std::vector<Watched> & obstacles, double latency) const;

  SafetyGateConfig config_;
};

}  // namespace racer_core

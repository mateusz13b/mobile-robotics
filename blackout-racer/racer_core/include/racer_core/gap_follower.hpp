#pragma once

#include <vector>

#include "racer_core/drive_command.hpp"
#include "racer_core/safety_gate.hpp"
#include "racer_core/scan.hpp"
#include "racer_core/way_back.hpp"

namespace racer_core
{

struct GapFollowerConfig
{
  double radius{0.28};         // m, half the robot's width and the room to leave beside it
  double horizon{5.0};         // m, ways longer than this are equally good
  double turn_cost{0.4};       // m of way given up to turn one radian less
  double max_curvature{4.0};   // 1/m
  double max_speed{3.0};       // m/s
  double max_turn_rate{3.5};   // rad/s
  double lateral_accel{4.0};   // m/s^2, limits speed in bends
  double brake{2.0};           // m/s^2, less than the safety gate counts on, so that it can rest
  double reaction{0.10};       // s, from a scan to its effect on the wheels
  double reverse_speed{0.4};   // m/s
  double reverse_cost{0.5};    // m of way given up to not drive backwards
};

/// Drives through the gap that leads furthest, as fast as the way there allows.
///
/// A way is an arc and then a straight line, wide enough for the robot. Out of a fan of such ways
/// the robot takes the one that gets it furthest before something blocks it, and picks a speed
/// from which it can still stop within that way. Backing off first is a way like any other, only
/// a costly one, so the robot gets out of a dead end by itself.
class GapFollower
{
public:
  explicit GapFollower(const GapFollowerConfig & config = {});

  /// `motion` is the present motion of the robot, `closed` are more obstacles than the lidar sees,
  /// in the robot frame.
  DriveCommand drive(
    const Scan & scan, const DriveCommand & motion,
    const std::vector<Point> & closed = {}) const;

  /// How far the robot can go along an arc before it touches a point, up to the horizon.
  /// The obstacles are in the robot frame.
  double free_way(const std::vector<Point> & obstacles, double curvature) const;

private:
  double safe_speed(double way, double curvature) const;

  GapFollowerConfig config_;
};

}  // namespace racer_core

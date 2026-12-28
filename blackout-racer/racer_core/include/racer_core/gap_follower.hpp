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
  double radius{0.30};         // m, half the robot's width and the room to leave beside it
  double slow_radius{0.25};    // m, the same when the robot hardly moves: enough to squeeze through
  double fast{2.0};            // m/s, from here on it leaves all of the room
  double horizon{5.0};         // m, ways longer than this are equally good
  double turn_cost{0.4};       // m of way given up to turn one radian less
  double onward_turn_cost{0.3};  // the same for the second part of a way
  double max_curvature{4.0};   // 1/m
  double max_speed{3.0};       // m/s
  double max_turn_rate{3.5};   // rad/s
  double lateral_accel{4.0};   // m/s^2, limits speed in bends
  double brake{2.0};           // m/s^2, less than the safety gate counts on, so that it can rest
  double reaction{0.10};       // s, from a scan to its effect on the wheels
  double spin_radius{0.31};    // m, from the centre to a corner of the robot and a little room
  double spin_rate{2.0};       // rad/s
  double reverse_speed{0.4};   // m/s
  double reverse_cost{0.5};    // m of way given up to not drive backwards
};

/// Drives through the gap that leads furthest, as fast as the way there allows.
///
/// A way is an arc and then a straight line or a second arc, wide enough for the robot. The second
/// part shows whether a gap leads on or ends behind the obstacle. Out of a fan of such ways the
/// robot takes the one that gets it furthest before something blocks it, and picks a speed
/// from which it can still stop within that way. When it stands, it may also turn on the spot or
/// back off first, so it gets out of a dead end by itself.
class GapFollower
{
public:
  explicit GapFollower(const GapFollowerConfig & config = {});

  /// `motion` is the present motion of the robot, `closed` are more obstacles than the lidar sees,
  /// in the robot frame.
  DriveCommand drive(
    const Scan & scan, const DriveCommand & motion,
    const std::vector<Point> & closed = {}) const;

  /// How far a robot of this radius can go along an arc before it touches a point, up to the
  /// horizon. The obstacles are in the robot frame.
  double free_way(
    const std::vector<Point> & obstacles, double curvature, double radius) const;

private:
  struct Onward
  {
    double way;    // m
    double cost;   // m, of its turns
    double speed;  // m/s, at which the robot may start on it
  };

  /// The best way from where the first arc ends, straight on or along a second arc.
  Onward onward(
    const std::vector<Point> & obstacles, double horizon, double radius) const;

  bool free_to_spin(const std::vector<Point> & obstacles) const;
  double bend_speed(double curvature) const;
  double safe_speed(double way, double curvature) const;

  GapFollowerConfig config_;
};

}  // namespace racer_core

#include "racer_core/gap_follower.hpp"

#include <algorithm>
#include <cmath>

namespace racer_core
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kStraight = 1e-3;  // 1/m, a gentler arc counts as a straight line
constexpr double kSlack = 0.03;     // m, more than the noise of the lidar
constexpr double kStanding = 0.3;   // m/s, backing off is no choice at a higher speed
constexpr double kShortest = 0.3;   // m, not worth starting for
constexpr int kArcsPerSide = 10;
constexpr double kArcLengths[] = {0.3, 0.6, 1.0, 1.5, 2.0};  // m
constexpr double kReverseLengths[] = {0.2, 0.5};             // m

/// Where an arc ends; a negative length leads backwards.
Pose along(double curvature, double length)
{
  if (std::abs(curvature) < kStraight) {return {length, 0.0, 0.0};}
  const double turn = curvature * length;
  return {std::sin(turn) / curvature, (1.0 - std::cos(turn)) / curvature, turn};
}

}  // namespace

GapFollower::GapFollower(const GapFollowerConfig & config)
: config_(config) {}

DriveCommand GapFollower::drive(
  const Scan & scan, const DriveCommand & motion, const std::vector<Point> & closed) const
{
  std::vector<Point> obstacles = closed;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    if (!std::isfinite(scan.ranges[i])) {continue;}
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    obstacles.push_back(
      {scan.ranges[i] * std::cos(angle), scan.ranges[i] * std::sin(angle)});
  }
  // The command starts to work a little further on.
  const double turn = motion.angular * config_.reaction;
  const double moved = motion.linear * config_.reaction;
  obstacles = seen_from(
    {moved * std::cos(turn / 2.0), moved * std::sin(turn / 2.0), turn}, obstacles);
  // The same seen backwards, to check the ways in reverse.
  const auto behind = seen_from({0.0, 0.0, kPi}, obstacles);

  const bool standing = motion.linear < kStanding;
  double best = -INFINITY;
  DriveCommand command;
  const auto consider = [&](double score, double speed, double curvature) {
      if (score > best) {
        best = score;
        command = {speed, speed * curvature};
      }
    };
  for (int i = -kArcsPerSide; i <= kArcsPerSide; ++i) {
    // Closer together near straight ahead, where a small difference matters at high speed.
    const double share = static_cast<double>(i) / kArcsPerSide;
    const double curvature = config_.max_curvature * share * std::abs(share);
    const double arc = free_way(obstacles, curvature);
    if (!standing || arc >= kShortest) {
      consider(
        arc - config_.turn_cost * std::abs(curvature) * arc, safe_speed(arc, curvature),
        curvature);
    }
    for (const double length : kArcLengths) {
      if (length > arc) {break;}
      const double way = std::min(
        length + free_way(seen_from(along(curvature, length), obstacles), 0.0), config_.horizon);
      consider(
        way - config_.turn_cost * std::abs(curvature) * length,
        safe_speed(way, curvature), curvature);
    }
    if (!standing) {continue;}
    for (const double length : kReverseLengths) {
      // Backwards the same circle bends the other way.
      if (length > free_way(behind, -curvature)) {break;}
      const double way = free_way(seen_from(along(curvature, -length), obstacles), 0.0);
      consider(
        way - config_.reverse_cost - config_.turn_cost * std::abs(curvature) * length,
        -std::min(
          config_.reverse_speed, config_.max_turn_rate / std::max(std::abs(curvature), 1e-6)),
        curvature);
    }
  }
  return command;
}

double GapFollower::safe_speed(double way, double curvature) const
{
  const double bend = std::max(std::abs(curvature), 1e-6);
  return std::min(
    {config_.max_speed, std::sqrt(2.0 * config_.brake * way),
      std::sqrt(config_.lateral_accel / bend), config_.max_turn_rate / bend});
}

double GapFollower::free_way(const std::vector<Point> & obstacles, double curvature) const
{
  const bool straight = std::abs(curvature) < kStraight;
  const double r = straight ? 0.0 : 1.0 / std::abs(curvature);
  double way = config_.horizon;
  if (!straight) {way = std::min(way, kPi * r);}  // beyond half a turn the arc leads back
  for (const auto & point : obstacles) {
    if (std::abs(point.x) > way + config_.radius) {continue;}
    // A point that is already too close, if only by the noise, blocks just the ways towards it.
    const double radius =
      std::min(config_.radius, std::hypot(point.x, point.y) - kSlack);
    if (radius <= 0.0) {return 0.0;}
    if (straight) {
      if (point.x > 0.0 && std::abs(point.y) < radius) {
        way = std::min(way, point.x - std::sqrt(radius * radius - point.y * point.y));
      }
      continue;
    }
    // Seen from the centre of the circle, with the robot at angle zero and moving on.
    const double across = r - (curvature > 0.0 ? point.y : -point.y);
    const double d = std::hypot(point.x, across);
    if (std::abs(d - r) >= radius) {continue;}
    const double angle = std::atan2(point.x, across);
    if (angle <= 0.0) {continue;}  // behind the robot
    const double cosine = (d * d + r * r - radius * radius) / (2.0 * d * r);
    way = std::min(way, (angle - std::acos(std::clamp(cosine, -1.0, 1.0))) * r);
  }
  return std::max(way, 0.0);
}

}  // namespace racer_core

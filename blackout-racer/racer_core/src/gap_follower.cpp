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
constexpr double kWorthwhile = 1.0;  // m; a standing robot starts for less only if it must
constexpr double kNotWorthwhile = 2.0;  // m, added to the cost of such a way
constexpr double kSpacing = 0.03;   // m, points closer together add nothing but work
constexpr int kArcsPerSide = 10;
constexpr int kSpinsPerSide = 8;
constexpr double kArcLengths[] = {0.3, 0.6, 1.0, 1.5, 2.0};  // m
constexpr double kOnwardCurvatures[] = {0.4, 1.0, 2.0, 3.5};  // 1/m
constexpr double kReverseLengths[] = {0.2, 0.5, 0.8};             // m

/// Where an arc ends; a negative length leads backwards.
Pose along(double curvature, double length)
{
  if (std::abs(curvature) < kStraight) {return {length, 0.0, 0.0};}
  const double turn = curvature * length;
  return {std::sin(turn) / curvature, (1.0 - std::cos(turn)) / curvature, turn};
}

/// Leaves out points right beside the one before them.
std::vector<Point> thinned(const std::vector<Point> & points)
{
  std::vector<Point> result;
  for (const auto & point : points) {
    if (result.empty() ||
      std::hypot(point.x - result.back().x, point.y - result.back().y) > kSpacing)
    {
      result.push_back(point);
    }
  }
  return result;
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
    {moved * std::cos(turn / 2.0), moved * std::sin(turn / 2.0), turn}, thinned(obstacles));
  // The same seen backwards, to check the ways in reverse.
  const auto behind = seen_from({0.0, 0.0, kPi}, obstacles);

  const double radius = config_.slow_radius + (config_.radius - config_.slow_radius) *
    std::min(std::abs(motion.linear) / config_.fast, 1.0);
  const bool standing = motion.linear < kStanding;
  double best = -INFINITY;
  DriveCommand command;
  const auto consider = [&](double score, double speed, double curvature) {
      if (score > best) {
        best = score;
        command = {speed, speed * curvature};
      }
    };
  // Without this, a robot that backs out of a dead end would drive right into it again.
  const auto reluctance = [standing](double way) {
      return standing && way < kWorthwhile ? kNotWorthwhile : 0.0;
    };
  // From straight ahead outwards: a good gentle way makes it needless to look at tighter ones.
  for (int i = 0; i <= 2 * kArcsPerSide; ++i) {
    // Closer together near straight ahead, where a small difference matters at high speed.
    const double share = static_cast<double>((i + 1) / 2) / kArcsPerSide;
    const double curvature = (i % 2 == 0 ? 1.0 : -1.0) * config_.max_curvature * share * share;
    const double cost = config_.turn_cost * std::abs(curvature);
    const double arc = free_way(obstacles, curvature, radius);
    consider(arc - cost * arc - reluctance(arc), safe_speed(arc, curvature), curvature);
    for (const double length : kArcLengths) {
      if (length > arc || config_.horizon - cost * length <= best) {break;}
      const auto next = onward(
        seen_from(along(curvature, length), obstacles), config_.horizon - length, radius);
      const double way = length + next.way;
      // Slow enough at the end of this arc for the bend that follows.
      const double entry = std::sqrt(next.speed * next.speed + 2.0 * config_.brake * length);
      consider(
        way - cost * length - next.cost - reluctance(way), std::min(safe_speed(way, curvature), entry),
        curvature);
    }
    if (!standing) {continue;}
    for (const double length : kReverseLengths) {
      // Backwards the same circle bends the other way.
      if (length > free_way(behind, -curvature, radius)) {break;}
      const auto next =
        onward(seen_from(along(curvature, -length), obstacles), config_.horizon, radius);
      consider(
        next.way - next.cost - config_.reverse_cost - cost * length,
        -std::min(
          config_.reverse_speed, config_.max_turn_rate / std::max(std::abs(curvature), 1e-6)),
        curvature);
    }
  }
  if (standing && free_to_spin(obstacles)) {
    for (int i = 1; i <= kSpinsPerSide; ++i) {
      const double angle = kPi * i / (kSpinsPerSide + 1);
      for (const double side : {1.0, -1.0}) {
        const auto next =
          onward(seen_from({0.0, 0.0, side * angle}, obstacles), config_.horizon, radius);
        const double score = next.way - next.cost - config_.turn_cost * angle;
        if (score > best) {
          best = score;
          command = {0.0, side * config_.spin_rate};
        }
      }
    }
  }
  return command;
}

bool GapFollower::free_to_spin(const std::vector<Point> & obstacles) const
{
  return std::all_of(
    obstacles.begin(), obstacles.end(), [this](const Point & point) {
      return std::hypot(point.x, point.y) > config_.spin_radius;
    });
}

GapFollower::Onward GapFollower::onward(
  const std::vector<Point> & obstacles, double horizon, double radius) const
{
  Onward best{std::min(free_way(obstacles, 0.0, radius), horizon), 0.0, config_.max_speed};
  for (const double curvature : kOnwardCurvatures) {
    for (const double side : {1.0, -1.0}) {
      if (best.way - best.cost >= horizon * (1.0 - config_.onward_turn_cost * curvature)) {
        return best;
      }
      const double way = std::min(free_way(obstacles, side * curvature, radius), horizon);
      const double cost = config_.onward_turn_cost * curvature * way;
      if (way - cost > best.way - best.cost) {best = {way, cost, bend_speed(curvature)};}
    }
  }
  return best;
}

double GapFollower::bend_speed(double curvature) const
{
  const double bend = std::max(std::abs(curvature), 1e-6);
  return std::min(
    {config_.max_speed, std::sqrt(config_.lateral_accel / bend), config_.max_turn_rate / bend});
}

double GapFollower::safe_speed(double way, double curvature) const
{
  return std::min(bend_speed(curvature), std::sqrt(2.0 * config_.brake * way));
}

double GapFollower::free_way(
  const std::vector<Point> & obstacles, double curvature, double radius) const
{
  const bool straight = std::abs(curvature) < kStraight;
  const double r = straight ? 0.0 : 1.0 / std::abs(curvature);
  double way = config_.horizon;
  if (!straight) {way = std::min(way, kPi * r);}  // beyond half a turn the arc leads back
  for (const auto & point : obstacles) {
    if (std::abs(point.x) > way + radius) {continue;}
    // A point that is already too close, if only by the noise, blocks just the ways towards it.
    const double keep = std::min(radius, std::hypot(point.x, point.y) - kSlack);
    if (keep <= 0.0) {return 0.0;}
    if (straight) {
      if (point.x > 0.0 && std::abs(point.y) < keep) {
        way = std::min(way, point.x - std::sqrt(keep * keep - point.y * point.y));
      }
      continue;
    }
    // Seen from the centre of the circle, with the robot at angle zero and moving on.
    const double across = r - (curvature > 0.0 ? point.y : -point.y);
    const double d = std::hypot(point.x, across);
    if (std::abs(d - r) >= keep) {continue;}
    const double angle = std::atan2(point.x, across);
    if (angle <= 0.0) {continue;}  // behind the robot
    const double cosine = (d * d + r * r - keep * keep) / (2.0 * d * r);
    way = std::min(way, (angle - std::acos(std::clamp(cosine, -1.0, 1.0))) * r);
  }
  return std::max(way, 0.0);
}

}  // namespace racer_core

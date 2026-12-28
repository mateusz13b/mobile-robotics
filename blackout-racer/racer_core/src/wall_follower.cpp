#include "racer_core/wall_follower.hpp"

#include <algorithm>
#include <cmath>

namespace racer_core
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kBeamAngle = kPi / 4.0;   // between the two beams
constexpr double kBeamWidth = kPi / 120.0;  // each side of a beam
constexpr double kFrontWidth = kPi / 18.0;  // each side of straight ahead
constexpr double kFarWall = 3.0;           // m; a wall that falls away looks no further than this

}  // namespace

WallFollower::WallFollower(const WallFollowerConfig & config)
: config_(config) {}

DriveCommand WallFollower::drive(const Scan & scan) const
{
  const double side = config_.side == Side::left ? 1.0 : -1.0;
  const double beside = std::min(scan.range_at(side * kPi / 2.0, kBeamWidth), kFarWall);
  const double ahead =
    std::min(scan.range_at(side * (kPi / 2.0 - kBeamAngle), kBeamWidth), kFarWall);

  // Positive when the robot is heading away from the wall.
  const double angle =
    std::atan2(ahead * std::cos(kBeamAngle) - beside, ahead * std::sin(kBeamAngle));
  const double distance = beside * std::cos(angle) + config_.lookahead * std::sin(angle);

  // The arc that corrects the distance after `lookahead` metres.
  const double curvature = std::clamp(
    side * 2.0 * (distance - config_.distance) / (config_.lookahead * config_.lookahead),
    -config_.max_curvature, config_.max_curvature);

  const double room = std::max(scan.closest(0.0, kFrontWidth) - config_.stop_distance, 0.0);
  const double speed = std::max(
    std::min(
      {config_.max_speed, std::sqrt(2.0 * config_.brake * room),
        std::sqrt(config_.lateral_accel / std::max(std::abs(curvature), 1e-6))}),
    config_.min_speed);
  return {speed, speed * curvature};
}

}  // namespace racer_core

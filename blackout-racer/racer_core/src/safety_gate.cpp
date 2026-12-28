#include "racer_core/safety_gate.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace racer_core
{
namespace
{

constexpr double kStep = 0.02;       // s, step of the predicted motion
constexpr int kSpeedLevels = 20;     // how finely a command is slowed down
constexpr double kRounding = 1e-9;   // m

bool finite(const DriveCommand & command)
{
  return std::isfinite(command.linear) && std::isfinite(command.angular);
}

/// Whole steps, rounded up: a latency is never taken for shorter than it is.
long steps(double seconds)
{
  return static_cast<long>(std::ceil(seconds / kStep - 1e-6));
}

double approach(double value, double target, double max_change)
{
  return value + std::clamp(target - value, -max_change, max_change);
}

}  // namespace

SafetyGate::SafetyGate(const SafetyGateConfig & config)
: config_(config)
{
  // Without brakes the predicted motion would never end.
  if (!(config.brake > 0.0 && config.turn_brake > 0.0)) {
    throw std::invalid_argument("the safety gate needs brakes greater than zero");
  }
}

double SafetyGate::clearance(const Point & point) const
{
  const double dx = std::abs(point.x) - config_.half_length;
  const double dy = std::abs(point.y) - config_.half_width;
  if (dx <= 0.0 && dy <= 0.0) {return std::max(dx, dy);}
  return std::hypot(std::max(dx, 0.0), std::max(dy, 0.0));
}

DriveCommand SafetyGate::limit(
  const DriveCommand & request, const DriveCommand & previous, const DriveCommand & current,
  const std::vector<Point> & obstacles) const
{
  if (!finite(request) || !finite(previous) || !finite(current)) {return {};}

  // Only what the robot could reach before stopping matters.
  const double top_speed = std::max(
    {std::abs(request.linear), std::abs(previous.linear), std::abs(current.linear)});
  const double reach = std::hypot(config_.half_length, config_.half_width) + config_.margin +
    top_speed * (config_.latency + config_.period + kStep) +
    top_speed * top_speed / (2.0 * config_.brake);

  std::vector<Watched> watched;
  for (const auto & point : obstacles) {
    if (std::hypot(point.x, point.y) < reach) {
      // An obstacle already inside the margin may not get any closer, but the robot may leave it.
      // No tolerance there: repeated at every check, it would let the robot creep into a wall.
      const double now = clearance(point);
      watched.push_back({point, now < config_.margin ? now - kRounding : config_.margin});
    }
  }

  for (int level = kSpeedLevels; level > 0; --level) {
    const double scale = static_cast<double>(level) / kSpeedLevels;
    const DriveCommand command{request.linear * scale, request.angular * scale};
    if (can_stop(command, previous, current, watched, config_.latency) &&
      can_stop(command, previous, current, watched, config_.min_latency))
    {
      return command;
    }
  }
  return {};
}

bool SafetyGate::can_stop(
  const DriveCommand & command, const DriveCommand & previous, const DriveCommand & current,
  const std::vector<Watched> & obstacles, double latency) const
{
  double v = current.linear;
  double w = current.angular;
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;

  // Counted in whole steps, so that rounding cannot add one.
  const long effect = steps(latency);
  const long end = effect + steps(config_.period);
  for (long step = 0; ; ++step) {
    if (step >= end) {
      if (v == 0.0 && w == 0.0) {return true;}
      v = approach(v, 0.0, config_.brake * kStep);
      w = approach(w, 0.0, config_.turn_brake * kStep);
    } else {
      const auto & active = step >= effect ? command : previous;
      v = approach(v, active.linear, config_.max_accel * kStep);
      w = approach(w, active.angular, config_.max_turn_accel * kStep);
    }
    x += v * std::cos(heading + 0.5 * w * kStep) * kStep;
    y += v * std::sin(heading + 0.5 * w * kStep) * kStep;
    heading += w * kStep;

    const double c = std::cos(heading);
    const double s = std::sin(heading);
    for (const auto & obstacle : obstacles) {
      const double dx = obstacle.point.x - x;
      const double dy = obstacle.point.y - y;
      if (clearance({c * dx + s * dy, c * dy - s * dx}) < obstacle.min_clearance) {return false;}
    }
  }
}

}  // namespace racer_core

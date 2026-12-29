#pragma once

#include <cmath>

namespace kidnap_core
{

struct Pose
{
  double x{0.0};        // m
  double y{0.0};        // m
  double heading{0.0};  // rad
};

inline double wrap(double angle) {return std::remainder(angle, 2 * M_PI);}

/// Pose b, given in the frame of a, in the frame that a is in.
inline Pose compose(const Pose & a, const Pose & b)
{
  const double c = std::cos(a.heading), s = std::sin(a.heading);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.heading + b.heading)};
}

/// Pose b in the frame of a, both given in the same frame.
inline Pose between(const Pose & a, const Pose & b)
{
  const double c = std::cos(a.heading), s = std::sin(a.heading);
  const double dx = b.x - a.x, dy = b.y - a.y;
  return {c * dx + s * dy, c * dy - s * dx, wrap(b.heading - a.heading)};
}

}  // namespace kidnap_core

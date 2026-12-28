#include "racer_core/way_back.hpp"

#include <cmath>

namespace racer_core
{
namespace
{

constexpr double kTrailStep = 0.05;  // m
constexpr double kWallStep = 0.1;    // m, between the points of the wall

double between(const Pose & a, const Pose & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

}  // namespace

std::vector<Point> seen_from(const Pose & pose, const std::vector<Point> & points)
{
  const double c = std::cos(pose.heading);
  const double s = std::sin(pose.heading);
  std::vector<Point> result;
  result.reserve(points.size());
  for (const auto & point : points) {
    const double dx = point.x - pose.x;
    const double dy = point.y - pose.y;
    result.push_back({c * dx + s * dy, c * dy - s * dx});
  }
  return result;
}

WayBack::WayBack(double distance, double half_width)
: distance_(distance), half_width_(half_width) {}

void WayBack::update(const Pose & pose)
{
  pose_ = pose;
  if (trail_.empty() || between(trail_.back(), pose) >= kTrailStep) {trail_.push_back(pose);}
  while (trail_.size() > 1 && between(trail_[1], pose) >= distance_) {
    trail_.pop_front();
    closed_ = true;
  }
}

std::vector<Point> WayBack::wall() const
{
  if (!closed_) {return {};}
  const auto & at = trail_.front();
  std::vector<Point> points;
  const int count = static_cast<int>(std::lround(half_width_ / kWallStep));
  for (int i = -count; i <= count; ++i) {
    const double aside = i * kWallStep;
    points.push_back(
      {at.x - aside * std::sin(at.heading), at.y + aside * std::cos(at.heading)});
  }
  return seen_from(pose_, points);
}

}  // namespace racer_core

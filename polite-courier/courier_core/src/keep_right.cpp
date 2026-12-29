#include "courier_core/keep_right.hpp"

#include <algorithm>
#include <cmath>

namespace courier_core
{

namespace
{

constexpr double kAround = 0.5;  // m of the way before and after a point that give its direction

/// The free distance from a point in a direction, at most up to a limit.
double room(const FloorPlan & plan, Point from, double ux, double uy, double limit, double step)
{
  double distance = 0;
  while (distance < limit && !plan.solid({from.x + ux * distance, from.y + uy * distance})) {
    distance += step;
  }
  return distance;
}

}  // namespace

std::vector<Point> oncoming_side(
  const FloorPlan & plan, const std::vector<Point> & way, double cell,
  const KeepRightConfig & config)
{
  std::vector<Point> side;
  double gone = 0, next = 0;
  for (std::size_t i = 0; i < way.size(); ++i) {
    if (i > 0) {gone += std::hypot(way[i].x - way[i - 1].x, way[i].y - way[i - 1].y);}
    if (gone < next) {continue;}
    next = gone + cell;

    std::size_t before = i, after = i;
    const auto away = [&](std::size_t j) {
        return std::hypot(way[j].x - way[i].x, way[j].y - way[i].y);
      };
    while (before > 0 && away(before) < kAround) {--before;}
    while (after + 1 < way.size() && away(after) < kAround) {++after;}
    double ux = way[after].x - way[before].x, uy = way[after].y - way[before].y;
    const double length = std::hypot(ux, uy);
    if (length < kAround) {continue;}
    ux /= length;
    uy /= length;

    const double left = room(plan, way[i], -uy, ux, config.wide, cell / 2);
    const double right = room(plan, way[i], uy, -ux, config.wide, cell / 2);
    if (left + right < config.narrow || left + right > config.wide) {continue;}
    // From a little right of the middle to the left wall.
    for (double aside = (left - right) / 2 - config.beyond; aside < left; aside += cell) {
      side.push_back({way[i].x - uy * aside, way[i].y + ux * aside});
    }
  }
  return side;
}

}  // namespace courier_core

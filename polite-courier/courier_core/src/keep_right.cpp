#include "courier_core/keep_right.hpp"

#include <algorithm>
#include <cmath>

namespace courier_core
{

namespace
{

constexpr double kAround = 0.7;  // m of the way before and after a point that give its direction
constexpr double kOpening = 1.4;  // m along the way to look for a wall; doors are narrower than twice

/// A point of the way with its direction and the free distance to both sides.
struct Section
{
  Point at;
  double ux, uy;
  double left, right;
};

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
  std::vector<Section> sections;
  const double step = 0.6 * cell;  // so that no cell is left out
  double gone = 0, next = 0;
  for (std::size_t i = 0; i < way.size(); ++i) {
    if (i > 0) {gone += std::hypot(way[i].x - way[i - 1].x, way[i].y - way[i - 1].y);}
    if (gone < next) {continue;}
    next = gone + step;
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
    sections.push_back({way[i], ux, uy, room(plan, way[i], -uy, ux, config.wide, cell / 2),
        room(plan, way[i], uy, -ux, config.wide, cell / 2)});
  }

  std::vector<Point> side;
  for (std::size_t i = 0; i < sections.size(); ++i) {
    // The nearest walls of the sections around, because here may be a door.
    const auto & here = sections[i];
    double left = here.left, right = here.right;
    const auto look = [&](const Section & other) {
        const double dx = other.at.x - here.at.x, dy = other.at.y - here.at.y;
        if (std::hypot(dx, dy) > kOpening) {return false;}
        if (other.ux * here.ux + other.uy * here.uy > 0.8) {
          const double aside = dy * here.ux - dx * here.uy;
          left = std::min(left, aside + other.left);
          right = std::min(right, other.right - aside);
        }
        return true;
      };
    for (std::size_t j = i; j-- > 0 && look(sections[j]); ) {}
    for (std::size_t j = i + 1; j < sections.size() && look(sections[j]); ++j) {}
    if (left + right < config.narrow || left + right > config.wide) {continue;}
    // From a little right of the middle to the left wall.
    for (double aside = (left - right) / 2 - config.beyond; aside < left; aside += step) {
      side.push_back({here.at.x - here.uy * aside, here.at.y + here.ux * aside});
    }
  }
  return side;
}

}  // namespace courier_core

#include "courier_core/caution.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace courier_core
{

namespace
{

constexpr double kStep = 0.2;  // m between two points of the way that are looked at
constexpr double kGrid = 0.2;  // m between two places where somebody could be hidden
constexpr double kStands = 0.3;  // m/s; slower somebody does not count as walking
constexpr double kFree = std::numeric_limits<double>::infinity();

/// Call a function with points of the way and their distance along it until it returns true.
template<typename Function>
void follow(const std::vector<Point> & way, double length, Function && at)
{
  double gone = 0, next = 0;
  for (std::size_t i = 0; i + 1 < way.size(); ++i) {
    const double part = std::hypot(way[i + 1].x - way[i].x, way[i + 1].y - way[i].y);
    for (; next <= gone + part; next += kStep) {
      if (next > length) {return;}
      const double t = part > 0 ? (next - gone) / part : 0;
      if (at(Point{way[i].x + (way[i + 1].x - way[i].x) * t,
            way[i].y + (way[i + 1].y - way[i].y) * t}, next)) {return;}
    }
    gone += part;
  }
}

}  // namespace

double stopping_speed(double distance, const CautionConfig & config)
{
  if (distance <= 0) {return 0;}
  const double lost = config.brake * config.reaction;
  return std::sqrt(lost * lost + 2 * config.brake * distance) - lost;
}

double blind_corner_speed(
  const FloorPlan & plan, const std::vector<Point> & way, const CautionConfig & config)
{
  if (way.empty()) {return kFree;}
  const Point robot = way.front();
  const int reach = static_cast<int>(config.sudden / kGrid);
  double limit = kFree;
  follow(way, config.look, [&](Point point, double gone) {
      for (int row = -reach; row <= reach; ++row) {
        for (int column = -reach; column <= reach; ++column) {
          const Point hidden{point.x + column * kGrid, point.y + row * kGrid};
          if (std::hypot(row, column) * kGrid > config.sudden || plan.solid(hidden) ||
            plan.sees(robot, hidden) || !plan.sees(point, hidden)) {continue;}
          limit = std::max(config.creep, stopping_speed(gone - config.sudden / 2, config));
          return true;
        }
      }
      return false;
    });
  return limit;
}

double speed_near_people(
  const std::vector<Point> & way, const std::vector<Person> & people,
  const CautionConfig & config)
{
  double limit = kFree;
  for (const auto & person : people) {
    follow(way, config.look, [&](Point point, double gone) {
        // Where the person comes closest to this point within the time looked ahead.
        const double dx = point.x - person.place.x, dy = point.y - person.place.y;
        const double vx = person.velocity.x, vy = person.velocity.y;
        const double speed = vx * vx + vy * vy;
        const double time = speed > 0.01 ?
        std::clamp((dx * vx + dy * vy) / speed, 0.0, config.foresee) : 0;
        if (std::hypot(dx - vx * time, dy - vy * time) > config.keep) {return false;}
        // Behind somebody who walks away there is nothing to wait for.
        if (gone < kStep / 2 && dx * vx + dy * vy < 0) {return false;}
        double allowed = stopping_speed(gone - kStep, config);
        // Somebody who stands may be waiting for the robot, which then has to go around.
        if (speed < kStands * kStands) {allowed = std::max(allowed, config.creep);}
        limit = std::min(limit, allowed);
        return true;
      });
  }
  return limit;
}

}  // namespace courier_core

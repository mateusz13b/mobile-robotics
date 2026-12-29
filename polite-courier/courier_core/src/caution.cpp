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

/// Call a function with points of the way, its direction and the distance until it returns true.
template<typename Function>
void follow(const std::vector<Point> & way, double length, Function && at)
{
  double gone = 0, next = 0;
  for (std::size_t i = 0; i + 1 < way.size(); ++i) {
    const double part = std::hypot(way[i + 1].x - way[i].x, way[i + 1].y - way[i].y);
    if (part <= 0) {continue;}
    const Point along{(way[i + 1].x - way[i].x) / part, (way[i + 1].y - way[i].y) / part};
    for (; next <= gone + part; next += kStep) {
      if (next > length) {return;}
      const double on = next - gone;
      if (at(Point{way[i].x + along.x * on, way[i].y + along.y * on}, along, next)) {return;}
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
  follow(way, config.look, [&](Point point, Point, double gone) {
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

bool in_the_lane_of(const Person & person, Point point, const CautionConfig & config)
{
  const double vx = person.velocity.x, vy = person.velocity.y, speed = std::hypot(vx, vy);
  if (speed < kStands) {return false;}
  const double dx = point.x - person.place.x, dy = point.y - person.place.y;
  const double ahead = (dx * vx + dy * vy) / speed, aside = (dx * vy - dy * vx) / speed;
  return ahead > 0 && ahead < speed * config.foresee && std::abs(aside) < config.lane;
}

double speed_near_people(
  const std::vector<Point> & way, const std::vector<Person> & people,
  const CautionConfig & config)
{
  double limit = kFree;
  for (const auto & person : people) {
    const double vx = person.velocity.x, vy = person.velocity.y, speed = std::hypot(vx, vy);
    // Already in the lane of this person it is too late to wait; better leave it quickly.
    if (!way.empty() && in_the_lane_of(person, way.front(), config)) {continue;}
    bool behind = false;
    follow(way, config.look, [&](Point point, Point direction, double gone) {
        // To slow down in front of somebody who comes from behind would only hold them up.
        behind = behind || (gone == 0 && (person.place.x - point.x) * direction.x +
        (person.place.y - point.y) * direction.y < 0);
        if (behind) {return true;}
        const double dx = point.x - person.place.x, dy = point.y - person.place.y;
        // Where the person comes closest to this point within the time looked ahead.
        const double time = speed > kStands ?
        std::clamp((dx * vx + dy * vy) / (speed * speed), 0.0, config.foresee) : 0;
        if (std::hypot(dx - vx * time, dy - vy * time) > config.keep) {return false;}
        double allowed = stopping_speed(gone - kStep, config);
        // Somebody who stands may be waiting for the robot, which then has to go around, but
        // not so close that it could touch them.
        if (speed < kStands && std::hypot(dx, dy) > config.body) {
          allowed = std::max(allowed, config.creep);
        }
        limit = std::min(limit, allowed);
        return true;
      });
  }
  return limit;
}

}  // namespace courier_core

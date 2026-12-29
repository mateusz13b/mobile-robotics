#include "courier_core/personal_space.hpp"

#include <cmath>

namespace courier_core
{

double personal_space(const Person & person, Point point, const PersonalSpaceConfig & config)
{
  const double speed = std::hypot(person.velocity.x, person.velocity.y);
  const double dx = point.x - person.place.x, dy = point.y - person.place.y;
  double along = 0, across = std::hypot(dx, dy);
  if (speed > 0.1) {
    along = (dx * person.velocity.x + dy * person.velocity.y) / speed;
    across = (dy * person.velocity.x - dx * person.velocity.y) / speed;
  }
  const double length = config.around + (along > 0 ? speed * config.ahead : 0);
  const double u = along / length, v = across / config.around;
  // Hardly less at the far end of the lane than close to the person, then falling quickly.
  return std::exp(-((along > 0 ? u * u * u * u : u * u) + v * v));
}

double reach(const Person & person, const PersonalSpaceConfig & config)
{
  // At twice the length the space has faded to e^-4 or less.
  return 2 * (config.around +
         std::hypot(person.velocity.x, person.velocity.y) * config.ahead);
}

}  // namespace courier_core

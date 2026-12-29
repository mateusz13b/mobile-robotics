#pragma once
#include <vector>

#include "courier_core/floor_plan.hpp"

namespace courier_core
{

struct KeepRightConfig
{
  double narrow = 1.6;  // m; in a narrower passage there is only one lane
  double wide = 3.4;  // m; anything wider is not a corridor
  double beyond = 0.25;  // m past the middle that still belong to those who come
};

/// Points, one in every cell, of the side of the corridors that belongs to those who come along
/// the other way. Whoever keeps out of it drives on the right.
std::vector<Point> oncoming_side(
  const FloorPlan & plan, const std::vector<Point> & way, double cell,
  const KeepRightConfig & config = {});

}  // namespace courier_core

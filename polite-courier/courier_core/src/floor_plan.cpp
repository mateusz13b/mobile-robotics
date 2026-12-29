#include "courier_core/floor_plan.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace courier_core
{

FloorPlan::FloorPlan(int width, int height, double cell, Point origin, std::vector<bool> solid)
: width_(width), height_(height), cell_(cell), origin_(origin), solid_(std::move(solid))
{
  if (width <= 0 || height <= 0 || !(cell > 0) ||
    solid_.size() != static_cast<std::size_t>(width) * height)
  {
    throw std::invalid_argument("the floor plan needs width x height cells");
  }
}

bool FloorPlan::solid(Point point) const
{
  const double column = std::floor((point.x - origin_.x) / cell_);
  const double row = std::floor((point.y - origin_.y) / cell_);
  if (!(column >= 0 && column < width_ && row >= 0 && row < height_)) {return true;}
  return solid_[static_cast<std::size_t>(row) * width_ + static_cast<std::size_t>(column)];
}

bool FloorPlan::solid_near(Point point, double distance) const
{
  const int reach = static_cast<int>(std::ceil(distance / cell_));
  for (int row = -reach; row <= reach; ++row) {
    for (int column = -reach; column <= reach; ++column) {
      if (std::hypot(row, column) * cell_ <= distance &&
        solid({point.x + column * cell_, point.y + row * cell_}))
      {
        return true;
      }
    }
  }
  return false;
}

bool FloorPlan::sees(Point from, Point to) const
{
  const double length = std::hypot(to.x - from.x, to.y - from.y);
  const int steps = std::max(1, static_cast<int>(std::ceil(length / cell_)));
  for (int i = 0; i <= steps; ++i) {
    const double part = static_cast<double>(i) / steps;
    if (solid({from.x + (to.x - from.x) * part, from.y + (to.y - from.y) * part})) {return false;}
  }
  return true;
}

}  // namespace courier_core

#pragma once
#include <vector>

namespace courier_core
{

struct Point
{
  double x, y;  // m
};

/// The walls and furniture of the map.
class FloorPlan
{
public:
  /// The cells go row by row from the lower left corner; outside of them everything is solid.
  FloorPlan(int width, int height, double cell, Point origin, std::vector<bool> solid);

  bool solid(Point point) const;
  /// Whether there is something solid within this distance.
  bool solid_near(Point point, double distance) const;
  /// Whether one point can be seen from the other.
  bool sees(Point from, Point to) const;

private:
  int width_, height_;
  double cell_;
  Point origin_;
  std::vector<bool> solid_;
};

}  // namespace courier_core

#pragma once

#include <vector>

namespace kidnap_core
{

enum class Cell : char {free, occupied, unknown};

/// A map that knows for every cell how far the nearest obstacle is.
class GridMap
{
public:
  static constexpr double far = 1.0;  // m, larger distances are not told apart

  struct Point
  {
    double x;
    double y;
  };

  /// The cells go row by row from the corner at `origin_x`, `origin_y`.
  GridMap(
    int width, int height, double resolution, double origin_x, double origin_y,
    const std::vector<Cell> & cells);

  /// Distance from a point to the nearest obstacle in m, at most `far`.
  float distance(double x, double y) const
  {
    const double column = (x - origin_x_) / resolution_, row = (y - origin_y_) / resolution_;
    if (!(column >= 0 && row >= 0 && column < width_ && row < height_)) {return far;}
    return distances_[static_cast<int>(row) * width_ + static_cast<int>(column)];
  }

  /// Centres of the cells the robot can be in.
  const std::vector<Point> & free() const {return free_;}
  double resolution() const {return resolution_;}

private:
  int width_;
  int height_;
  double resolution_;
  double origin_x_;
  double origin_y_;
  std::vector<float> distances_;
  std::vector<Point> free_;
};

}  // namespace kidnap_core

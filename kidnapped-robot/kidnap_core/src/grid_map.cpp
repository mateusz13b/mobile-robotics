#include "kidnap_core/grid_map.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace kidnap_core
{

GridMap::GridMap(
  int width, int height, double resolution, double origin_x, double origin_y,
  const std::vector<Cell> & cells)
: width_(width), height_(height), resolution_(resolution), origin_x_(origin_x),
  origin_y_(origin_y), distances_(cells.size(), far)
{
  if (width <= 0 || height <= 0 || !(resolution > 0) ||
    cells.size() != static_cast<std::size_t>(width) * height)
  {
    throw std::invalid_argument("the size of the map does not fit its cells");
  }
  // Every obstacle tells the cells around it how far away it is.
  const int reach = static_cast<int>(std::ceil(far / resolution));
  for (int row = 0; row < height; ++row) {
    for (int column = 0; column < width; ++column) {
      const Cell cell = cells[row * width + column];
      if (cell == Cell::free) {
        free_.push_back(
          {origin_x + (column + 0.5) * resolution, origin_y + (row + 0.5) * resolution});
      }
      if (cell != Cell::occupied) {continue;}
      for (int r = std::max(0, row - reach); r <= std::min(height - 1, row + reach); ++r) {
        for (int c = std::max(0, column - reach); c <= std::min(width - 1, column + reach); ++c) {
          float & distance = distances_[r * width + c];
          distance = std::min(
            distance, static_cast<float>(std::hypot(r - row, c - column) * resolution));
        }
      }
    }
  }
}

}  // namespace kidnap_core

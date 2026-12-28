#include "racer_core/scan.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace racer_core
{

double Scan::range_at(double angle, double half_width) const
{
  auto values = sector(angle, half_width);
  const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

double Scan::closest(double angle, double half_width) const
{
  const auto values = sector(angle, half_width);
  return *std::min_element(values.begin(), values.end());
}

std::vector<double> Scan::sector(double angle, double half_width) const
{
  const auto index = [this](double a) {
      return static_cast<long>(std::lround((a - angle_min) / angle_increment));
    };
  const long last = static_cast<long>(ranges.size()) - 1;
  const long from = std::max(index(angle - half_width), 0L);
  const long to = std::min(index(angle + half_width), last);
  if (from > to) {return {std::numeric_limits<double>::infinity()};}
  return {ranges.begin() + from, ranges.begin() + to + 1};
}

}  // namespace racer_core

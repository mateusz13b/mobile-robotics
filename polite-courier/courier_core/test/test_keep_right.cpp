#include <gtest/gtest.h>

#include <algorithm>
#include <vector>

#include "courier_core/keep_right.hpp"

using courier_core::FloorPlan;
using courier_core::oncoming_side;
using courier_core::Point;

namespace
{

/// A corridor along x around y = 5, as wide as given.
FloorPlan corridor(double width)
{
  std::vector<bool> solid(200 * 200);
  for (int row = 0; row < 200; ++row) {
    for (int column = 0; column < 200; ++column) {
      solid[row * 200 + column] = std::abs((row + 0.5) * 0.05 - 5) > width / 2;
    }
  }
  return {200, 200, 0.05, {0, 0}, solid};
}

std::vector<Point> straight(double from, double to, double y)
{
  std::vector<Point> way;
  for (int i = 0; i <= 40; ++i) {way.push_back({from + (to - from) * i / 40, y});}
  return way;
}

}  // namespace

TEST(KeepRight, TheLeftSideBelongsToThoseWhoCome)
{
  const auto side = oncoming_side(corridor(2.6), straight(2, 8, 5), 0.05);
  ASSERT_FALSE(side.empty());
  const auto [low, high] = std::minmax_element(
    side.begin(), side.end(), [](auto & a, auto & b) {return a.y < b.y;});
  EXPECT_NEAR(low->y, 4.75, 0.1);
  EXPECT_NEAR(high->y, 6.3, 0.1);
}

TEST(KeepRight, TheOtherWayItIsTheOtherSide)
{
  for (const auto & point : oncoming_side(corridor(2.6), straight(8, 2, 5), 0.05)) {
    EXPECT_LT(point.y, 5.35);
  }
}

TEST(KeepRight, TheMiddleDoesNotDependOnWhereTheWayIs)
{
  for (const double y : {4.2, 5.0, 5.8}) {
    double low = 10;
    for (const auto & p : oncoming_side(corridor(2.6), straight(2, 8, y), 0.05)) {
      low = std::min(low, p.y);
    }
    EXPECT_NEAR(low, 4.75, 0.1) << y;
  }
}

TEST(KeepRight, DoorsDoNotInterruptTheCorridor)
{
  // Openings of 1.2 m on both sides around x = 5.
  std::vector<bool> solid(200 * 200);
  for (int row = 0; row < 200; ++row) {
    for (int column = 0; column < 200; ++column) {
      const double x = (column + 0.5) * 0.05, y = (row + 0.5) * 0.05;
      solid[row * 200 + column] = std::abs(y - 5) > 1.3 && std::abs(x - 5) > 0.6;
    }
  }
  const FloorPlan plan{200, 200, 0.05, {0, 0}, solid};
  for (double x = 3; x < 7; x += 0.25) {
    int here = 0;
    for (const auto & p : oncoming_side(plan, straight(2, 8, 5), 0.05)) {
      here += std::abs(p.x - x) < 0.06 && p.y > 4.7 && p.y < 6.35;
    }
    EXPECT_GT(here, 50) << x;
  }
}

TEST(KeepRight, OnlyInCorridors)
{
  EXPECT_TRUE(oncoming_side(corridor(1.2), straight(2, 8, 5), 0.05).empty());
  EXPECT_TRUE(oncoming_side(corridor(5.0), straight(2, 8, 5), 0.05).empty());
  EXPECT_TRUE(oncoming_side(corridor(2.6), {}, 0.05).empty());
}

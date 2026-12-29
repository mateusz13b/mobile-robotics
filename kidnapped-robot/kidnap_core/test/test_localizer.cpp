// Drives a simulated robot through a small building and kidnaps it.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "kidnap_core/localizer.hpp"

using kidnap_core::between;
using kidnap_core::Cell;
using kidnap_core::compose;
using kidnap_core::GridMap;
using kidnap_core::Localizer;
using kidnap_core::Pose;
using kidnap_core::Scan;

namespace
{

constexpr double kCell = 0.05;
constexpr int kWidth = 240, kHeight = 120;  // 12 x 6 m

/// A corridor along the south with three rooms; the first two look the same from inside.
std::vector<Cell> building()
{
  std::vector<Cell> cells(kWidth * kHeight, Cell::free);
  const auto fill = [&cells](double x0, double y0, double x1, double y1, Cell cell) {
      for (int r = std::lround(y0 / kCell); r < std::lround(y1 / kCell); ++r) {
        for (int c = std::lround(x0 / kCell); c < std::lround(x1 / kCell); ++c) {
          cells[r * kWidth + c] = cell;
        }
      }
    };
  fill(0, 0, 12, 0.1, Cell::occupied);
  fill(0, 5.9, 12, 6, Cell::occupied);
  fill(0, 0, 0.1, 6, Cell::occupied);
  fill(11.9, 0, 12, 6, Cell::occupied);
  fill(0, 1.9, 12, 2.0, Cell::occupied);
  fill(3.5, 2, 3.6, 6, Cell::occupied);
  fill(7.0, 2, 7.1, 6, Cell::occupied);
  for (const double room : {0.1, 3.6}) {
    fill(room + 1.0, 1.9, room + 2.0, 2.0, Cell::free);          // door
    fill(room + 2.9, 4.0, room + 3.4, 5.0, Cell::occupied);      // cupboard
  }
  fill(10.0, 1.9, 11.0, 2.0, Cell::free);
  fill(7.1, 5.0, 8.5, 5.9, Cell::occupied);
  return cells;
}

class World
{
public:
  Pose pose;

  Scan scan()
  {
    std::normal_distribution<double> noise(0.0, 0.01);
    Scan scan{-M_PI, 2 * M_PI / 240, {}};
    for (int i = 0; i < 240; ++i) {
      const double angle = pose.heading + scan.angle_min + i * scan.angle_increment;
      double range = 0;
      while (cells_[static_cast<int>((pose.y + range * std::sin(angle)) / kCell) * kWidth +
        static_cast<int>((pose.x + range * std::cos(angle)) / kCell)] != Cell::occupied)
      {
        range += 0.01;
      }
      scan.ranges.push_back(range + noise(random_));
    }
    return scan;
  }

  /// Drive straight to a point and let the filter follow; the odometry is 2% too long.
  void drive_to(double x, double y, Localizer & localizer)
  {
    const double heading = std::atan2(y - pose.y, x - pose.x);
    step({0, 0, kidnap_core::wrap(heading - pose.heading)}, localizer);
    while (std::hypot(x - pose.x, y - pose.y) > 0.08) {step({0.15, 0, 0}, localizer);}
  }

  double error(const Localizer & localizer) const
  {
    const Pose off = between(pose, localizer.estimate().pose);
    return std::hypot(off.x, off.y) + std::abs(off.heading);
  }

private:
  void step(const Pose & motion, Localizer & localizer)
  {
    pose = compose(pose, motion);
    odometry_ = compose(odometry_, {motion.x * 1.02, motion.y, motion.heading});
    localizer.update(odometry_, scan());
  }

  std::vector<Cell> cells_ = building();
  Pose odometry_{3, 4, 1};  // starts anywhere
  std::mt19937 random_{7};
};

GridMap map() {return {kWidth, kHeight, kCell, 0, 0, building()};}

}  // namespace

TEST(GridMap, knows_the_distance_to_the_nearest_wall)
{
  const GridMap grid = map();
  EXPECT_NEAR(grid.distance(1.025, 0.525), 0.45, 0.01);  // to the southern wall
  EXPECT_FLOAT_EQ(grid.distance(1.0, 0.05), 0.0);
  EXPECT_FLOAT_EQ(grid.distance(-3.0, 1.0), GridMap::far);
  EXPECT_FLOAT_EQ(grid.distance(NAN, 1.0), GridMap::far);
}

TEST(GridMap, refuses_a_size_that_does_not_fit)
{
  EXPECT_THROW(GridMap(3, 3, 0.05, 0, 0, std::vector<Cell>(8)), std::invalid_argument);
}

TEST(Localizer, follows_the_robot_from_a_known_start)
{
  Localizer localizer(map());
  World world;
  world.pose = {1, 1, 0};
  localizer.place(world.pose);
  world.drive_to(10.5, 1, localizer);
  world.drive_to(10.5, 4, localizer);
  EXPECT_LT(world.error(localizer), 0.1);
  EXPECT_TRUE(localizer.estimate().sure);
  EXPECT_EQ(localizer.searches(), 0) << "it doubted itself without a reason";
}

TEST(Localizer, finds_the_robot_without_a_start)
{
  Localizer localizer(map());
  World world;
  world.pose = {10.5, 4, 2};
  world.drive_to(10.5, 1, localizer);
  world.drive_to(8, 1, localizer);
  EXPECT_LT(world.error(localizer), 0.1);
  EXPECT_TRUE(localizer.estimate().sure);
}

TEST(Localizer, notices_a_kidnapping_and_recovers)
{
  Localizer localizer(map());
  World world;
  world.pose = {1, 1, 0};
  localizer.place(world.pose);
  world.drive_to(5, 1, localizer);
  ASSERT_LT(world.error(localizer), 0.1);
  world.pose = {9.5, 4, 1};
  world.drive_to(10.5, 3, localizer);
  world.drive_to(10.5, 1, localizer);
  EXPECT_GE(localizer.searches(), 1);
  EXPECT_LT(world.error(localizer), 0.1);
  EXPECT_TRUE(localizer.estimate().sure);
}

TEST(Localizer, does_not_choose_between_rooms_that_look_the_same)
{
  // Twenty filters with different luck: none may be sure inside, all must be right outside.
  for (unsigned seed = 1; seed <= 20; ++seed) {
    SCOPED_TRACE(seed);
    Localizer localizer(map(), {}, seed);
    World world;
    world.pose = {4.6, 5, -1};
    world.drive_to(5.1, 4, localizer);
    world.drive_to(5.1, 3, localizer);
    EXPECT_FALSE(localizer.estimate().sure);
    world.drive_to(5.1, 1, localizer);
    world.drive_to(8, 1, localizer);
    EXPECT_LT(world.error(localizer), 0.1);
    EXPECT_TRUE(localizer.estimate().sure);
  }
}

TEST(Localizer, ignores_a_scan_without_a_hit_and_a_robot_that_stands_still)
{
  Localizer localizer(map());
  Scan empty{-M_PI, 0.1, std::vector<double>(60, std::numeric_limits<double>::infinity())};
  EXPECT_FALSE(localizer.update({}, empty));
  World world;
  world.pose = {10.5, 4, 2};
  EXPECT_TRUE(localizer.update({}, world.scan()));
  EXPECT_FALSE(localizer.update({}, world.scan()));
}

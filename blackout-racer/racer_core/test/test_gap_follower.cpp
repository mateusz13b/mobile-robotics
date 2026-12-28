#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "racer_core/gap_follower.hpp"
#include "racer_core/way_back.hpp"

using racer_core::DriveCommand;
using racer_core::GapFollower;
using racer_core::GapFollowerConfig;
using racer_core::Point;
using racer_core::Pose;
using racer_core::Scan;
using racer_core::WayBack;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kPillar = 0.12;  // m, radius

/// A straight corridor along x, 2 m wide, with pillars and maybe a wall across its end.
struct Corridor
{
  std::vector<Point> pillars;
  double end{std::numeric_limits<double>::infinity()};

  Scan look(const Pose & pose) const
  {
    Scan scan{-kPi, 2.0 * kPi / 960, {}};
    for (int i = 0; i < 960; ++i) {
      const double angle = pose.heading + scan.angle_min + i * scan.angle_increment;
      const double dx = std::cos(angle);
      const double dy = std::sin(angle);
      double range = std::numeric_limits<double>::infinity();
      if (dy != 0.0) {range = ((dy > 0.0 ? 1.0 : -1.0) - pose.y) / dy;}
      if (dx > 0.0) {range = std::min(range, (end - pose.x) / dx);}
      for (const auto & p : pillars) {
        const double ahead = (p.x - pose.x) * dx + (p.y - pose.y) * dy;
        const double aside = (p.y - pose.y) * dx - (p.x - pose.x) * dy;
        if (ahead > 0.0 && std::abs(aside) < kPillar) {
          range = std::min(range, ahead - std::sqrt(kPillar * kPillar - aside * aside));
        }
      }
      scan.ranges.push_back(range > 10.0 ? std::numeric_limits<double>::infinity() : range);
    }
    return scan;
  }
};

struct Run
{
  Pose pose;
  double closest{std::numeric_limits<double>::infinity()};  // from the centre to a pillar's face
};

/// Drives with limited acceleration and commands that take 0.05 s to work.
Run drive(const Corridor & corridor, Pose pose, double seconds)
{
  const GapFollower driver;
  WayBack way_back;
  DriveCommand motion;
  DriveCommand next;
  Run run;
  for (double t = 0.0; t < seconds; t += 0.05) {
    way_back.update(pose);
    const auto active = next;
    next = driver.drive(corridor.look(pose), motion, way_back.wall());
    for (int i = 0; i < 5; ++i) {
      motion.linear += std::clamp(active.linear - motion.linear, -0.03, 0.03);
      motion.angular += std::clamp(active.angular - motion.angular, -0.12, 0.12);
      pose.heading += motion.angular * 0.01;
      pose.x += motion.linear * std::cos(pose.heading) * 0.01;
      pose.y += motion.linear * std::sin(pose.heading) * 0.01;
      for (const auto & p : corridor.pillars) {
        run.closest =
          std::min(run.closest, std::hypot(p.x - pose.x, p.y - pose.y) - kPillar);
      }
    }
  }
  run.pose = pose;
  return run;
}

}  // namespace

TEST(GapFollower, MeasuresTheFreeWayAlongALineAndAnArc)
{
  const GapFollowerConfig config;
  const GapFollower driver(config);
  EXPECT_NEAR(driver.free_way({{2.0, 0.0}}, 0.0), 2.0 - config.radius, 1e-9);
  EXPECT_DOUBLE_EQ(driver.free_way({{2.0, 0.5}}, 0.0), config.horizon);
  EXPECT_DOUBLE_EQ(driver.free_way({{-1.0, 0.0}}, 0.0), config.horizon);
  // A quarter of a circle with radius 1 m to the left ends at (1, 1).
  const double chord = 2.0 * std::asin(config.radius / 2.0);
  EXPECT_NEAR(driver.free_way({{1.0, 1.0}}, 1.0), kPi / 2.0 - chord, 1e-9);
  EXPECT_NEAR(driver.free_way({{1.0, -1.0}}, -1.0), kPi / 2.0 - chord, 1e-9);
  EXPECT_NEAR(driver.free_way({{1.0, -1.0}}, 1.0), kPi, 1e-9);
}

TEST(GapFollower, APointBesideTheRobotDoesNotBlockTheWayOn)
{
  // Closer than the radius by less than the noise of the lidar.
  const GapFollowerConfig config;
  EXPECT_DOUBLE_EQ(
    GapFollower(config).free_way({{0.0, config.radius - 0.01}}, 0.0), config.horizon);
}

TEST(GapFollower, GoesFlatOutOnAStraight)
{
  const auto command = GapFollower().drive(Corridor{}.look({}), {3.0, 0.0});
  EXPECT_DOUBLE_EQ(command.linear, GapFollowerConfig().max_speed);
  EXPECT_DOUBLE_EQ(command.angular, 0.0);
}

TEST(GapFollower, SlowsDownInTimeForAWall)
{
  const GapFollowerConfig config;
  const auto command = GapFollower(config).drive(Corridor{{}, 1.5}.look({}), {1.0, 0.0});
  EXPECT_LT(command.linear, std::sqrt(2.0 * config.brake * 1.5));
}

TEST(GapFollower, PassesPillarsOnTheOpenSide)
{
  for (const double y : {0.3, -0.3}) {
    const Corridor corridor{{{4.0, y}, {8.0, -y}, {12.0, 0.0}}};
    const auto run = drive(corridor, {}, 8.0);
    EXPECT_GT(run.pose.x, 13.0);
    EXPECT_GT(run.closest, 0.24);
  }
}

TEST(GapFollower, BacksOffFromAPillarInFrontOfIt)
{
  const Corridor corridor{{{0.42, 0.0}}};
  EXPECT_LT(GapFollower().drive(corridor.look({}), {}).linear, 0.0);
  EXPECT_GT(drive(corridor, {}, 8.0).pose.x, 2.0);
}

TEST(GapFollower, DoesNotGoBackTheWayItCame)
{
  const Corridor dead_end{{}, 6.0};
  const auto run = drive(dead_end, {}, 10.0);
  EXPECT_GT(run.pose.x, 3.0);
}

TEST(WayBack, KeepsItsDistanceAndStaysWhenTheRobotReturns)
{
  WayBack way_back(1.0, 1.0);
  for (int i = 0; i <= 5; ++i) {way_back.update({i * 0.1, 0.0, 0.0});}
  EXPECT_TRUE(way_back.wall().empty());
  for (int i = 6; i <= 30; ++i) {way_back.update({i * 0.1, 0.0, 0.0});}
  ASSERT_EQ(way_back.wall().size(), 21u);
  EXPECT_NEAR(way_back.wall().front().x, -1.0, 0.11);
  EXPECT_NEAR(way_back.wall().front().y, -1.0, 1e-9);
  const double at = 3.0 + way_back.wall().front().x;
  way_back.update({2.5, 0.0, 0.0});
  EXPECT_NEAR(2.5 + way_back.wall().front().x, at, 1e-9);
}

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <utility>
#include <vector>

#include "racer_core/gap_follower.hpp"
#include "racer_core/standstill.hpp"
#include "racer_core/way_back.hpp"

using racer_core::DriveCommand;
using racer_core::GapFollower;
using racer_core::GapFollowerConfig;
using racer_core::Point;
using racer_core::Pose;
using racer_core::Scan;
using racer_core::Standstill;
using racer_core::WayBack;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kPillar = 0.12;  // m, radius

struct Segment {double ax, ay, bx, by;};

struct World
{
  std::vector<Segment> walls;
  std::vector<Point> pillars;

  Scan look(const Pose & pose) const
  {
    Scan scan{-kPi, 2.0 * kPi / 960, {}};
    for (int i = 0; i < 960; ++i) {
      const double angle = pose.heading + scan.angle_min + i * scan.angle_increment;
      const double dx = std::cos(angle);
      const double dy = std::sin(angle);
      double range = std::numeric_limits<double>::infinity();
      for (const auto & w : walls) {
        const double ex = w.bx - w.ax;
        const double ey = w.by - w.ay;
        const double cross = dx * ey - dy * ex;
        if (std::abs(cross) < 1e-12) {continue;}
        const double t = ((w.ax - pose.x) * ey - (w.ay - pose.y) * ex) / cross;
        const double u = ((w.ax - pose.x) * dy - (w.ay - pose.y) * dx) / cross;
        if (t > 0.0 && u >= 0.0 && u <= 1.0) {range = std::min(range, t);}
      }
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

/// A straight corridor along x, 2 m wide, with pillars and maybe a wall across its end.
World corridor(std::vector<Point> pillars = {}, double end = 100.0)
{
  return {{{-100, -1, end, -1}, {-100, 1, end, 1}, {end, -1, end, 1}}, std::move(pillars)};
}

struct Run
{
  Pose pose;
  double closest{std::numeric_limits<double>::infinity()};  // from the centre to a pillar's face
};

/// Drives with limited acceleration, commands that take 0.05 s to work and a lidar with noise.
Run drive(
  const World & world, Pose pose, double seconds, const GapFollowerConfig & config = {})
{
  const GapFollower driver(config);
  std::mt19937 random(1);
  std::normal_distribution<double> noise(0.0, 0.01);
  WayBack way_back;
  DriveCommand motion;
  DriveCommand next;
  Run run;
  for (double t = 0.0; t < seconds; t += 0.05) {
    way_back.update(pose);
    const auto active = next;
    auto scan = world.look(pose);
    for (auto & range : scan.ranges) {range += noise(random);}
    next = driver.drive(scan, motion, way_back.wall());
    for (int i = 0; i < 5; ++i) {
      motion.linear += std::clamp(active.linear - motion.linear, -0.03, 0.03);
      motion.angular += std::clamp(active.angular - motion.angular, -0.12, 0.12);
      pose.heading += motion.angular * 0.01;
      pose.x += motion.linear * std::cos(pose.heading) * 0.01;
      pose.y += motion.linear * std::sin(pose.heading) * 0.01;
      for (const auto & p : world.pillars) {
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
  EXPECT_NEAR(driver.free_way({{2.0, 0.0}}, 0.0, config.radius), 2.0 - config.radius, 1e-9);
  EXPECT_DOUBLE_EQ(driver.free_way({{2.0, 0.5}}, 0.0, config.radius), config.horizon);
  EXPECT_DOUBLE_EQ(driver.free_way({{-1.0, 0.0}}, 0.0, config.radius), config.horizon);
  // A quarter of a circle with radius 1 m to the left ends at (1, 1).
  const double chord = 2.0 * std::asin(config.radius / 2.0);
  EXPECT_NEAR(driver.free_way({{1.0, 1.0}}, 1.0, config.radius), kPi / 2.0 - chord, 1e-9);
  EXPECT_NEAR(driver.free_way({{1.0, -1.0}}, -1.0, config.radius), kPi / 2.0 - chord, 1e-9);
  EXPECT_NEAR(driver.free_way({{1.0, -1.0}}, 1.0, config.radius), kPi, 1e-9);
}

TEST(GapFollower, APointBesideTheRobotDoesNotBlockTheWayOn)
{
  // Closer than the radius by less than the noise of the lidar.
  const GapFollowerConfig config;
  EXPECT_DOUBLE_EQ(
    GapFollower(config).free_way({{0.0, config.radius - 0.01}}, 0.0, config.radius), config.horizon);
}

TEST(GapFollower, GoesFlatOutOnAStraight)
{
  const auto command = GapFollower().drive(corridor().look({}), {3.0, 0.0});
  EXPECT_DOUBLE_EQ(command.linear, GapFollowerConfig().max_speed);
  EXPECT_DOUBLE_EQ(command.angular, 0.0);
}

TEST(GapFollower, SlowsDownInTimeForAWall)
{
  // The wall is 1.5 m from the centre; the robot stops when its own radius is left.
  const GapFollowerConfig config;
  const auto command =
    GapFollower(config).drive(corridor({}, 1.5).look({}), {config.fast, 0.0});
  EXPECT_LE(command.linear, std::sqrt(2.0 * config.brake * (1.5 - config.radius)));
  EXPECT_GT(command.linear, 0.5);
}

TEST(GapFollower, PassesPillarsOnTheOpenSide)
{
  for (const double y : {0.3, -0.3}) {
    const auto run = drive(corridor({{4.0, y}, {8.0, -y}, {12.0, 0.0}}), {}, 8.0);
    EXPECT_GT(run.pose.x, 13.0);
    EXPECT_GT(run.closest, 0.24);
  }
}

TEST(GapFollower, BacksOffFromAPillarInFrontOfIt)
{
  const auto world = corridor({{0.42, 0.0}});
  EXPECT_LT(GapFollower().drive(world.look({}), {}).linear, 0.0);
  EXPECT_GT(drive(world, {}, 8.0).pose.x, 2.0);
}

TEST(GapFollower, SqueezesThroughANarrowGapFromStandstill)
{
  // 0.57 m between the pillars, the robot is 0.38 m wide.
  const auto world = corridor({{0.1, 0.405}, {0.1, -0.405}});
  EXPECT_GT(drive(world, {-0.1, 0.0, 0.2}, 4.0).pose.x, 3.0);
}

TEST(GapFollower, TurnsOnTheSpotWhenNoArcFits)
{
  // It has just passed a pillar on its right and stands almost square to the left wall, with a
  // wall across the corridor behind it.
  auto world = corridor({{0.31, 0.07}});
  world.walls.push_back({-0.9, -1, -0.9, 1});
  const Pose pose{0.0, 0.55, 75.0 * kPi / 180.0};
  const auto command = GapFollower().drive(world.look(pose), {});
  EXPECT_DOUBLE_EQ(command.linear, 0.0);
  EXPECT_LT(command.angular, 0.0);
  EXPECT_GT(drive(world, pose, 4.0).pose.x, 3.0);
}

TEST(GapFollower, DrivesThroughABendWithAPillarInIt)
{
  // A corridor 2 m wide that bends to the right by 90 degrees. The robot fits through only on the
  // inner side of the pillar.
  const std::vector<Segment> bend{
    {-100, 1, 7, 1}, {7, 1, 7, -100}, {-100, -1, 5, -1}, {5, -1, 5, -100}};
  for (const double x : {6.3, 6.43}) {
    const auto run = drive({bend, {{x, 0.0}}}, {0.0, 0.4, 0.0}, 8.0);
    EXPECT_LT(run.pose.y, -8.0);
    EXPECT_GT(run.closest, 0.24);
  }
}

TEST(GapFollower, DoesNotGoBackTheWayItCame)
{
  const auto run = drive(corridor({}, 6.0), {}, 10.0);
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

TEST(Standstill, LeavesADriverAloneWhoGetsAhead)
{
  Standstill standstill;
  for (double t = 0.0; t < 3.0; t += 0.05) {
    EXPECT_DOUBLE_EQ(standstill.resolve({2.0, 1.0}, {1.0, 0.5}, t).linear, 2.0);
  }
  for (double t = 3.0; t < 6.0; t += 0.05) {
    EXPECT_DOUBLE_EQ(standstill.resolve({0.0, 0.0}, {0.0, 0.0}, t).linear, 0.0);
  }
}

TEST(Standstill, RetreatsWhenTheRobotDoesNotMoveThenTriesTheOtherWay)
{
  Standstill standstill(0.5, 0.7, 0.3);
  std::vector<double> speeds;
  for (int i = 0; i < 60; ++i) {
    speeds.push_back(standstill.resolve({2.0, 1.0}, {}, i * 0.05).linear);
  }
  EXPECT_DOUBLE_EQ(speeds[5], 2.0);
  EXPECT_DOUBLE_EQ(speeds[15], -0.3);
  EXPECT_DOUBLE_EQ(speeds[28], 2.0);
  EXPECT_DOUBLE_EQ(speeds[40], 0.3);
}

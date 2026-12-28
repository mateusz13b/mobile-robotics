#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "racer_core/wall_follower.hpp"

using racer_core::Scan;
using racer_core::Side;
using racer_core::WallFollower;
using racer_core::WallFollowerConfig;

namespace
{

constexpr double kPi = 3.14159265358979323846;

struct Segment {double ax, ay, bx, by;};

struct Pose {double x, y, heading;};

Scan look(const std::vector<Segment> & walls, const Pose & pose)
{
  Scan scan;
  scan.angle_min = -kPi;
  scan.angle_increment = 2.0 * kPi / 960;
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
    scan.ranges.push_back(range);
  }
  return scan;
}

Pose drive(const WallFollower & driver, const std::vector<Segment> & walls, Pose pose, double time)
{
  for (double t = 0.0; t < time; t += 0.05) {
    const auto command = driver.drive(look(walls, pose));
    pose.heading += command.angular * 0.05;
    pose.x += command.linear * std::cos(pose.heading) * 0.05;
    pose.y += command.linear * std::sin(pose.heading) * 0.05;
  }
  return pose;
}

const std::vector<Segment> kCorridor{{-50, -1, 50, -1}, {-50, 1, 50, 1}};

}  // namespace

TEST(Scan, MedianIgnoresASingleBadReading)
{
  Scan scan{-0.1, 0.1, {2.0, 0.1, 2.1}};
  EXPECT_DOUBLE_EQ(scan.range_at(0.0, 0.1), 2.0);
  EXPECT_DOUBLE_EQ(scan.closest(0.0, 0.1), 0.1);
}

TEST(Scan, SeesNothingOutsideItsView)
{
  const Scan scan{-0.1, 0.1, {2.0, 2.0, 2.0}};
  EXPECT_TRUE(std::isinf(scan.range_at(2.0, 0.1)));
}

TEST(WallFollower, SettlesAtTheRightDistanceFromEitherWall)
{
  WallFollowerConfig config;
  auto pose = drive(WallFollower(config), kCorridor, {0.0, 0.3, 0.2}, 10.0);
  EXPECT_NEAR(pose.y, -1.0 + config.distance, 0.02);
  EXPECT_NEAR(pose.heading, 0.0, 0.02);

  config.side = Side::left;
  pose = drive(WallFollower(config), kCorridor, {0.0, -0.3, -0.2}, 10.0);
  EXPECT_NEAR(pose.y, 1.0 - config.distance, 0.02);
}

TEST(WallFollower, GoesFlatOutOnAStraight)
{
  const WallFollowerConfig config;
  const auto command = WallFollower(config).drive(look(kCorridor, {0.0, -0.3, 0.0}));
  EXPECT_NEAR(command.linear, config.max_speed, 1e-9);
  EXPECT_NEAR(command.angular, 0.0, 0.02);
}

TEST(WallFollower, SlowsDownTowardsAWallAhead)
{
  auto walls = kCorridor;
  walls.push_back({0.8, -1, 0.8, 1});
  const WallFollowerConfig config;
  EXPECT_LT(WallFollower(config).drive(look(walls, {0.0, -0.3, 0.0})).linear, config.max_speed);
}

TEST(WallFollower, TurnsTowardsAWallThatFallsAway)
{
  // The right wall ends beside the robot.
  const std::vector<Segment> walls{{-50, -1, 0.1, -1}, {0.1, -1, 0.1, -50}, {-50, 1, 50, 1}};
  EXPECT_LT(WallFollower().drive(look(walls, {0.0, -0.3, 0.0})).angular, -0.5);
}

TEST(WallFollower, FollowsARoundWallInBothDirections)
{
  std::vector<Segment> ring;
  for (int i = 0; i < 90; ++i) {
    const double a = i * 2.0 * kPi / 90;
    const double b = (i + 1) * 2.0 * kPi / 90;
    for (const double r : {2.0, 3.8}) {
      ring.push_back({r * std::cos(a), r * std::sin(a), r * std::cos(b), r * std::sin(b)});
    }
  }
  for (const double way : {1.0, -1.0}) {
    const auto pose = drive(WallFollower(), ring, {2.9, 0.0, way * kPi / 2.0}, 40.0);
    const double wall = way > 0.0 ? 3.8 : 2.0;  // the wall on the robot's right
    EXPECT_NEAR(std::abs(std::hypot(pose.x, pose.y) - wall), 0.7, 0.15);
  }
}

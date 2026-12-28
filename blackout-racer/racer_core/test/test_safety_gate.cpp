#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

#include "racer_core/safety_gate.hpp"

using racer_core::DriveCommand;
using racer_core::Point;
using racer_core::SafetyGate;

namespace
{

std::vector<Point> line(Point from, Point to)
{
  std::vector<Point> points;
  const int count = static_cast<int>(std::hypot(to.x - from.x, to.y - from.y) / 0.01);
  for (int i = 0; i <= count; ++i) {
    const double t = static_cast<double>(i) / count;
    points.push_back({from.x + t * (to.x - from.x), from.y + t * (to.y - from.y)});
  }
  return points;
}

/// A robot that obeys commands late and with limited acceleration, among fixed obstacles.
class Robot
{
public:
  /// `delay` is in steps of 0.02 s.
  Robot(double x, double y, double heading, std::vector<Point> world, int delay = 2)
  : x_(x), y_(y), heading_(heading), world_(std::move(world)), pending_(delay) {}

  void drive(const SafetyGate & gate, const DriveCommand & request, double seconds)
  {
    for (double t = 0.0; t < seconds; t += 0.02) {
      const auto points = seen();
      for (const auto & point : points) {
        closest = std::min(closest, gate.clearance(point));
      }
      const DriveCommand active = pending_.front();
      const DriveCommand previous = pending_.back();
      pending_.pop_front();
      pending_.push_back(gate.limit(request, previous, velocity, points));
      velocity.linear += std::clamp(active.linear - velocity.linear, -0.06, 0.06);
      velocity.angular += std::clamp(active.angular - velocity.angular, -0.24, 0.24);
      top_speed = std::max(top_speed, std::abs(velocity.linear));
      heading_ += velocity.angular * 0.02;
      x_ += velocity.linear * std::cos(heading_) * 0.02;
      y_ += velocity.linear * std::sin(heading_) * 0.02;
    }
  }

  DriveCommand velocity;
  double closest{std::numeric_limits<double>::infinity()};
  double top_speed{0.0};

private:
  std::vector<Point> seen() const
  {
    std::vector<Point> points;
    const double c = std::cos(heading_);
    const double s = std::sin(heading_);
    for (const auto & p : world_) {
      const double dx = p.x - x_;
      const double dy = p.y - y_;
      points.push_back({c * dx + s * dy, c * dy - s * dx});
    }
    return points;
  }

  double x_;
  double y_;
  double heading_;
  std::vector<Point> world_;
  std::deque<DriveCommand> pending_;
};

}  // namespace

TEST(SafetyGate, MeasuresClearanceFromTheOutline)
{
  const SafetyGate gate;
  EXPECT_NEAR(gate.clearance({0.30, 0.0}), 0.10, 1e-9);
  EXPECT_NEAR(gate.clearance({0.0, -0.29}), 0.10, 1e-9);
  EXPECT_NEAR(gate.clearance({0.23, 0.23}), 0.05, 1e-9);
  EXPECT_LT(gate.clearance({0.1, 0.1}), 0.0);
}

TEST(SafetyGate, DoesNotTouchACommandWhenTheWayIsFree)
{
  const SafetyGate gate;
  const auto out = gate.limit({2.0, 1.5}, {2.0, 1.5}, {2.0, 1.5}, line({-3.0, 4.0}, {3.0, 4.0}));
  EXPECT_DOUBLE_EQ(out.linear, 2.0);
  EXPECT_DOUBLE_EQ(out.angular, 1.5);
}

TEST(SafetyGate, DoesNotSlowDownBesideAParallelWall)
{
  const SafetyGate gate;
  const auto out = gate.limit({2.0, 0.0}, {2.0, 0.0}, {2.0, 0.0}, line({-3.0, 0.27}, {3.0, 0.27}));
  EXPECT_DOUBLE_EQ(out.linear, 2.0);
}

TEST(SafetyGate, SlowsDownAlongTheSameCurve)
{
  const SafetyGate gate;
  const auto out = gate.limit({1.0, 0.5}, {0.7, 0.35}, {0.7, 0.35}, line({0.45, -1.0}, {0.45, 1.0}));
  EXPECT_GT(out.linear, 0.0);
  EXPECT_LT(out.linear, 1.0);
  EXPECT_NEAR(out.angular / out.linear, 0.5, 1e-9);
}

TEST(SafetyGate, StopsBeforeAWallAtFullSpeed)
{
  const SafetyGate gate;
  Robot robot(0.0, 0.0, 0.0, line({7.0, -2.0}, {7.0, 2.0}));
  robot.drive(gate, {3.0, 0.0}, 8.0);
  EXPECT_GT(robot.top_speed, 2.9);
  EXPECT_NEAR(robot.velocity.linear, 0.0, 1e-6);
  EXPECT_GT(robot.closest, 0.03);
  EXPECT_LT(robot.closest, 0.15);  // close to the wall, not metres before it
}

TEST(SafetyGate, StopsWhenReversing)
{
  const SafetyGate gate;
  Robot robot(0.0, 0.0, 0.0, line({-4.0, -2.0}, {-4.0, 2.0}));
  robot.drive(gate, {-3.0, 0.0}, 8.0);
  EXPECT_NEAR(robot.velocity.linear, 0.0, 1e-6);
  EXPECT_GT(robot.closest, 0.03);
}

TEST(SafetyGate, DoesNotSwingACornerIntoAWall)
{
  const SafetyGate gate;
  // The corner reaches 0.276 m from the centre, the wall is 0.24 m away.
  Robot robot(0.0, 0.0, 0.0, line({-1.0, 0.24}, {1.0, 0.24}));
  robot.drive(gate, {0.0, 1.8}, 3.0);
  EXPECT_GT(robot.closest, 0.03);
}

TEST(SafetyGate, LetsTheRobotLeaveAWallItIsTooCloseTo)
{
  const SafetyGate gate;
  const auto wall = line({0.22, -1.0}, {0.22, 1.0});  // 2 cm ahead, inside the margin
  EXPECT_DOUBLE_EQ(gate.limit({0.5, 0.0}, {}, {}, wall).linear, 0.0);
  EXPECT_DOUBLE_EQ(gate.limit({-0.5, 0.0}, {}, {}, wall).linear, -0.5);
}

TEST(SafetyGate, CountsOnThePreviousCommandStillAtWork)
{
  const SafetyGate gate;
  const auto wall = line({0.60, -1.0}, {0.60, 1.0});
  const DriveCommand request{1.2, 0.0};
  const auto steady = gate.limit(request, {1.0, 0.0}, {1.0, 0.0}, wall);
  const auto speeding_up = gate.limit(request, {3.0, 0.0}, {1.0, 0.0}, wall);
  EXPECT_LT(speeding_up.linear, steady.linear);
}

TEST(SafetyGate, StopsWhenANumberIsMissing)
{
  const SafetyGate gate;
  const auto wall = line({5.0, -1.0}, {5.0, 1.0});
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(gate.limit({nan, 0.0}, {1.0, 0.0}, {1.0, 0.0}, wall).linear, 0.0);
  EXPECT_DOUBLE_EQ(gate.limit({1.0, nan}, {1.0, 0.0}, {1.0, 0.0}, wall).linear, 0.0);
  EXPECT_DOUBLE_EQ(gate.limit({1.0, 0.0}, {1.0, 0.0}, {1.0, nan}, wall).linear, 0.0);
}

TEST(SafetyGate, RefusesToWorkWithoutBrakes)
{
  racer_core::SafetyGateConfig config;
  config.brake = 0.0;
  EXPECT_THROW(SafetyGate{config}, std::invalid_argument);
}

TEST(SafetyGate, SurvivesRandomDriversInASmallRoom)
{
  const SafetyGate gate;
  std::vector<Point> room;
  for (const auto & wall : {line({-2, -1}, {2, -1}), line({2, -1}, {2, 1}),
      line({2, 1}, {-2, 1}), line({-2, 1}, {-2, -1}), line({0.6, -0.1}, {0.8, 0.1})})
  {
    room.insert(room.end(), wall.begin(), wall.end());
  }
  for (int seed = 0; seed < 12; ++seed) {
    std::mt19937 random(seed);
    std::uniform_real_distribution<double> speed(-3.0, 3.0);
    std::uniform_real_distribution<double> turn(-4.0, 4.0);
    Robot robot(-1.0, 0.0, 0.3, room, 1 + seed % 3);
    for (int i = 0; i < 200; ++i) {
      const double linear = speed(random);
      robot.drive(gate, {linear, turn(random)}, 0.5);
    }
    EXPECT_GT(robot.top_speed, 0.8) << "driver " << seed;
    EXPECT_GT(robot.closest, 0.03) << "driver " << seed;
  }
}

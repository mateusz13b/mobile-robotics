#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "courier_core/caution.hpp"

using courier_core::blind_corner_speed;
using courier_core::FloorPlan;
using courier_core::Person;
using courier_core::Point;
using courier_core::speed_near_people;
using courier_core::stopping_speed;

namespace
{

/// A corridor along x, 2 m wide around y = 5, that another one crosses from below at x = 10.
FloorPlan crossing()
{
  const int size = 200;
  std::vector<bool> solid(size * size, true);
  for (int row = 0; row < size; ++row) {
    for (int column = 0; column < size; ++column) {
      const double x = (column + 0.5) * 0.1, y = (row + 0.5) * 0.1;
      if ((y > 4 && y < 6) || (x > 9 && x < 11 && y < 5)) {solid[row * size + column] = false;}
    }
  }
  return {size, size, 0.1, {0, 0}, solid};
}

}  // namespace

TEST(Caution, StoppingSpeedLeavesRoomToBrake)
{
  const double speed = stopping_speed(1.0);
  EXPECT_NEAR(speed * 0.3 + speed * speed / (2 * 0.8), 1.0, 1e-9);
  EXPECT_EQ(stopping_speed(0), 0);
  EXPECT_EQ(stopping_speed(-1), 0);
}

TEST(Caution, OpenCorridorNeedsNone)
{
  EXPECT_GT(blind_corner_speed(crossing(), {{1, 5}, {4, 5}}), 10);
}

TEST(Caution, SlowsDownTowardsABlindCorner)
{
  const auto plan = crossing();
  double before = blind_corner_speed(plan, {{5.5, 4.6}, {15, 4.6}});
  for (const double x : {6.5, 7.5, 8.2}) {
    const double now = blind_corner_speed(plan, {{x, 4.6}, {15, 4.6}});
    EXPECT_LT(now, before) << x;
    before = now;
  }
  EXPECT_LT(before, 0.7);
  EXPECT_GE(before, 0.3);
  // Once past the corner nothing is hidden any more.
  EXPECT_GT(blind_corner_speed(plan, {{10, 4.6}, {15, 4.6}}), 1);
}

TEST(Caution, KeepingAwayFromTheCornerAllowsMoreSpeed)
{
  const auto plan = crossing();
  EXPECT_GT(blind_corner_speed(plan, {{7.5, 5.6}, {15, 5.6}}),
    blind_corner_speed(plan, {{7.5, 4.4}, {15, 4.4}}));
}

TEST(Caution, WaitsBeforeTheLaneOfSomebody)
{
  const std::vector<Point> way{{0, 0}, {5, 0}};
  // Somebody crosses 1.3 m ahead of the robot.
  EXPECT_LT(speed_near_people(way, {{1, {1.3, -1.5}, {0, 1}}}), 0.7);
  EXPECT_LT(speed_near_people(way, {{1, {0.9, -1.5}, {0, 1}}}), 0.1);
  // The same person further away, or already across.
  EXPECT_GT(speed_near_people(way, {{1, {1.3, -6}, {0, 1}}}), 10);
  EXPECT_GT(speed_near_people(way, {{1, {1.3, 1}, {0, 1}}}), 10);
}

TEST(Caution, DoesNotWaitInTheLaneOfSomebody)
{
  // Somebody comes towards the robot, which is about to turn off.
  EXPECT_GT(speed_near_people({{0, 0}, {0, 3}}, {{1, {3, 0.2}, {-1, 0}}}), 10);
}

TEST(Caution, KnowsTheLaneOfSomebody)
{
  const Person person{1, {0, 0}, {1, 0}};
  EXPECT_TRUE(courier_core::in_the_lane_of(person, {3, 0.3}));
  EXPECT_FALSE(courier_core::in_the_lane_of(person, {3, 1.0}));
  EXPECT_FALSE(courier_core::in_the_lane_of(person, {-1, 0}));
  EXPECT_FALSE(courier_core::in_the_lane_of(person, {8, 0}));
}

TEST(Caution, WaitsInADoorWhenOnlyItsNoseIsInTheLane)
{
  // The robot comes out of a door, 0.6 m from the line somebody walks along.
  EXPECT_LT(speed_near_people({{0, 0}, {0, 3}}, {{1, {-3, 0.6}, {1.2, 0}}}), 0.1);
}

TEST(Caution, WaitsBesideTheLaneToTurnIntoIt)
{
  EXPECT_LT(speed_near_people({{0, 0}, {0, 3}}, {{1, {2.5, 1}, {-1, 0}}}), 0.5);
}

TEST(Caution, CreepsAroundSomebodyWhoStands)
{
  const double speed = speed_near_people({{0, 0}, {5, 0}}, {{1, {0.5, 0.4}, {0, 0}}});
  EXPECT_NEAR(speed, 0.3, 1e-9);
}

TEST(Caution, DrivesOnWhenThePersonIsBehind)
{
  EXPECT_GT(speed_near_people({{0, 0}, {5, 0}}, {{1, {-0.6, 0}, {-1, 0}}}), 10);
  EXPECT_GT(speed_near_people({{0, 0}, {5, 0}}, {{1, {-0.9, 0}, {1, 0}}}), 10);
}

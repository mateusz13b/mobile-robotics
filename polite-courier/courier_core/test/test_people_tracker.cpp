#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "courier_core/people_tracker.hpp"

using courier_core::PeopleTracker;
using courier_core::Point;

namespace
{

/// Two legs that swing while somebody walks along x.
void add_legs(std::vector<Point> & points, double x, double y, double time)
{
  const double swing = 0.2 * std::sin(6 * time);
  for (int i = -1; i <= 1; ++i) {
    points.push_back({x + swing, y - 0.1 + 0.04 * i});
    points.push_back({x - swing, y + 0.1 + 0.04 * i});
  }
}

}  // namespace

TEST(PeopleTracker, FollowsAWalkingPerson)
{
  PeopleTracker tracker;
  int id = -1;
  for (double time = 0; time < 4; time += 0.05) {
    std::vector<Point> points;
    add_legs(points, time * 1.2, 2, time);
    const auto & people = tracker.update(time, points);
    if (time < 1) {continue;}
    ASSERT_EQ(people.size(), 1u) << time;
    if (id < 0) {id = people[0].id;}
    EXPECT_EQ(people[0].id, id);
    EXPECT_NEAR(people[0].place.x, time * 1.2, 0.15);
    EXPECT_NEAR(people[0].place.y, 2, 0.05);
    if (time > 2) {
      EXPECT_NEAR(people[0].velocity.x, 1.2, 0.35);
      EXPECT_NEAR(people[0].velocity.y, 0, 0.15);
    }
  }
}

TEST(PeopleTracker, IgnoresThingsThatStand)
{
  PeopleTracker tracker;
  for (double time = 0; time < 3; time += 0.05) {
    std::vector<Point> points;
    for (int i = 0; i < 4; ++i) {points.push_back({1 + 0.02 * std::sin(40 * time), 0.05 * i});}
    EXPECT_TRUE(tracker.update(time, points).empty());
  }
}

TEST(PeopleTracker, KeepsTwoPeopleApartWhoPassEachOther)
{
  PeopleTracker tracker;
  std::vector<int> ids;
  for (double time = 0; time < 5; time += 0.05) {
    std::vector<Point> points;
    add_legs(points, time, 0, time);
    add_legs(points, 5 - time, 0.9, time);
    const auto & people = tracker.update(time, points);
    if (time < 1) {continue;}
    ASSERT_EQ(people.size(), 2u) << time;
    if (ids.empty()) {ids = {people[0].id, people[1].id};}
    EXPECT_EQ(people[0].id, ids[0]);
    EXPECT_EQ(people[1].id, ids[1]);
    EXPECT_NEAR(people[0].place.y, 0, 0.1);
    EXPECT_GT(people[0].velocity.x, 0.4);
    EXPECT_NEAR(people[1].place.y, 0.9, 0.1);
    EXPECT_LT(people[1].velocity.x, -0.4);
  }
}

TEST(PeopleTracker, RemembersSomebodyForAMoment)
{
  PeopleTracker tracker;
  double time = 0;
  for (; time < 2; time += 0.05) {
    std::vector<Point> points;
    add_legs(points, time, 0, time);
    tracker.update(time, points);
  }
  const auto hidden = tracker.update(time + 0.5, {});
  ASSERT_EQ(hidden.size(), 1u);
  EXPECT_NEAR(hidden[0].place.x, 2.5, 0.2);
  EXPECT_TRUE(tracker.update(time + 1.4, {}).empty());
}

TEST(PeopleTracker, StartsAnewWhenTheClockJumps)
{
  PeopleTracker tracker;
  for (double time = 10; time < 12; time += 0.05) {
    std::vector<Point> points;
    add_legs(points, time, 0, time);
    tracker.update(time, points);
  }
  EXPECT_TRUE(tracker.update(1, {}).empty());
}

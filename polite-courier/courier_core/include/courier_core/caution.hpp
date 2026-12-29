#pragma once
#include <vector>

#include "courier_core/floor_plan.hpp"
#include "courier_core/people_tracker.hpp"

namespace courier_core
{

struct CautionConfig
{
  double look = 4.0;  // m of the way ahead to think about
  double sudden = 1.0;  // m from the way; somebody hidden this close can suddenly be on it
  double brake = 0.8;  // m/s^2, gently
  double reaction = 0.3;  // s
  double creep = 0.3;  // m/s; the way around a corner opens only if the robot goes on
  double keep = 0.75;  // m between the middles of the robot and a person, to stop at
  double body = 0.6;  // m between the middles, just before they touch
  double lane = 0.45;  // m to both sides of somebody; at its edge they still get past the robot
  double foresee = 4.5;  // s to think ahead of people
};

/// The highest speed from which the robot can stop within a distance.
double stopping_speed(double distance, const CautionConfig & config = {});

/// The highest speed at which nobody who steps out from behind a corner is run into.
///
/// The way begins at the robot. Hidden is what the robot cannot see from where it is now.
double blind_corner_speed(
  const FloorPlan & plan, const std::vector<Point> & way, const CautionConfig & config = {});

/// Whether a point is where somebody is about to walk.
bool in_the_lane_of(const Person & person, Point point, const CautionConfig & config = {});

/// The highest speed at which the robot can stop before it gets too close to somebody.
///
/// It is zero to let somebody pass whose lane the robot would enter. In the lane already, it does
/// not wait there, because nobody would get past. It creeps around people who stand, and those behind it do not count.
double speed_near_people(
  const std::vector<Point> & way, const std::vector<Person> & people,
  const CautionConfig & config = {});

}  // namespace courier_core

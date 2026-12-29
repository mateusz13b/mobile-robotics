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
  double aside = 0.45;  // m/s; to make room for somebody who comes along the same way
  double keep = 0.75;  // m between the middles of the robot and a person, to stop at
  double foresee = 2.0;  // s to think ahead of people
};

/// The highest speed from which the robot can stop within a distance.
double stopping_speed(double distance, const CautionConfig & config = {});

/// The highest speed at which nobody who steps out from behind a corner is run into.
///
/// The way begins at the robot. Hidden is what the robot cannot see from where it is now.
double blind_corner_speed(
  const FloorPlan & plan, const std::vector<Point> & way, const CautionConfig & config = {});

/// The highest speed at which the robot can stop before it gets too close to somebody.
///
/// It is zero to let people cross. For those who come along the way, or stand, the robot keeps
/// moving, because it has to get out of their way. People behind it do not count.
double speed_near_people(
  const std::vector<Point> & way, const std::vector<Person> & people,
  const CautionConfig & config = {});

}  // namespace courier_core

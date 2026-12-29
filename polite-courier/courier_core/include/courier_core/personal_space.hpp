#pragma once
#include "courier_core/people_tracker.hpp"

namespace courier_core
{

struct PersonalSpaceConfig
{
  double around = 0.75;  // m, how far the space reaches behind and beside somebody
  double ahead = 4.0;  // s; it reaches as far as somebody walks in this time further ahead
};

/// How much a point is part of the space of a person, from 0 to 1.
///
/// Where the person is going the space is a long lane, so the robot moves out of it in time and
/// rather passes behind than in front.
double personal_space(const Person & person, Point point, const PersonalSpaceConfig & config = {});

/// The distance from the person beyond which the space is negligible.
double reach(const Person & person, const PersonalSpaceConfig & config = {});

}  // namespace courier_core

#pragma once
#include <vector>

#include "courier_core/floor_plan.hpp"

namespace courier_core
{

struct Person
{
  int id;
  Point place;  // m
  Point velocity;  // m/s
};

struct PeopleTrackerConfig
{
  double link = 0.4;  // m; points closer than this belong together, such as two legs
  int points = 3;  // that make a group
  double widest = 0.9;  // m, a wider group is not one person
  double gate = 0.7;  // m from where a person was expected
  double apart = 0.35;  // m; people cannot be closer, so it is one person, seen twice
  double seen_error = 0.10;  // m; the middle of the legs is not the middle of the person
  double push = 1.5;  // m/s^2, how suddenly people change their speed
  double fastest = 1.8;  // m/s
  double walked = 0.3;  // m to be taken for a person and not for a thing
  double memory = 1.0;  // s to keep expecting somebody who is not seen
};

/// Finds people in what the lidar sees but the map does not have, and follows them.
class PeopleTracker
{
public:
  explicit PeopleTracker(const PeopleTrackerConfig & config = {});

  /// Take the points that are not on the map, in the frame of the map, and return the people.
  const std::vector<Person> & update(double time, const std::vector<Point> & points);

  const std::vector<Person> & people() const {return people_;}

private:
  /// A Kalman filter for a constant speed, with the same certainty along x and y.
  struct Track
  {
    Person person;
    Point first;
    double last_seen;
    double pp, pv, vv;  // covariance of place and speed
    bool walks;
  };

  std::vector<Point> groups(const std::vector<Point> & points) const;

  PeopleTrackerConfig config_;
  std::vector<Track> tracks_;
  std::vector<Person> people_;
  double time_ = 0;
  int next_id_ = 0;
};

}  // namespace courier_core

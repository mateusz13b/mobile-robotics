#include "courier_core/people_tracker.hpp"

#include <algorithm>
#include <cmath>

namespace courier_core
{

namespace
{

double distance(Point a, Point b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

}  // namespace

PeopleTracker::PeopleTracker(const PeopleTrackerConfig & config)
: config_(config) {}

std::vector<Point> PeopleTracker::groups(const std::vector<Point> & points) const
{
  std::vector<Point> middles;
  std::vector<bool> taken(points.size(), false);
  for (std::size_t start = 0; start < points.size(); ++start) {
    if (taken[start]) {continue;}
    std::vector<std::size_t> group{start};
    taken[start] = true;
    for (std::size_t i = 0; i < group.size(); ++i) {
      for (std::size_t other = 0; other < points.size(); ++other) {
        if (!taken[other] && distance(points[group[i]], points[other]) < config_.link) {
          taken[other] = true;
          group.push_back(other);
        }
      }
    }
    if (static_cast<int>(group.size()) < config_.points) {continue;}
    Point low = points[start], high = low;
    for (const auto i : group) {
      low = {std::min(low.x, points[i].x), std::min(low.y, points[i].y)};
      high = {std::max(high.x, points[i].x), std::max(high.y, points[i].y)};
    }
    if (distance(low, high) > config_.widest) {continue;}
    // The middle of the box, because the nearer leg gets more points.
    middles.push_back({(low.x + high.x) / 2, (low.y + high.y) / 2});
  }
  return middles;
}

const std::vector<Person> & PeopleTracker::update(double time, const std::vector<Point> & points)
{
  const double dt = time - time_;
  if (dt < 0 || dt > 1) {tracks_.clear();}  // the clock jumped
  time_ = time;

  if (dt > 0) {
    const double push = config_.push * config_.push;
    for (auto & t : tracks_) {
      t.person.place.x += t.person.velocity.x * dt;
      t.person.place.y += t.person.velocity.y * dt;
      t.pp += dt * (2 * t.pv + dt * t.vv) + push * dt * dt * dt / 3;
      t.pv += dt * t.vv + push * dt * dt / 2;
      t.vv += push * dt;
    }
  }

  // Every group belongs to the nearest person: in a long step the legs are two groups.
  const auto seen = groups(points);
  std::vector<std::vector<Point>> parts(tracks_.size());
  std::vector<Point> strangers;
  for (const auto & group : seen) {
    std::size_t nearest = tracks_.size();
    double best = config_.gate;
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
      const double off = distance(tracks_[i].person.place, group);
      if (off < best) {
        best = off;
        nearest = i;
      }
    }
    if (nearest < tracks_.size()) {parts[nearest].push_back(group);} else {
      strangers.push_back(group);
    }
  }
  for (std::size_t i = 0; i < tracks_.size(); ++i) {
    if (parts[i].empty()) {continue;}
    Point middle{0, 0};
    for (const auto & part : parts[i]) {
      middle.x += part.x / parts[i].size();
      middle.y += part.y / parts[i].size();
    }
    auto & t = tracks_[i];
    const double all = t.pp + config_.seen_error * config_.seen_error;
    const double place_gain = t.pp / all, speed_gain = t.pv / all;
    const Point error{middle.x - t.person.place.x, middle.y - t.person.place.y};
    t.person.place.x += place_gain * error.x;
    t.person.place.y += place_gain * error.y;
    t.person.velocity.x += speed_gain * error.x;
    t.person.velocity.y += speed_gain * error.y;
    const double speed = std::hypot(t.person.velocity.x, t.person.velocity.y);
    if (speed > config_.fastest) {
      t.person.velocity.x *= config_.fastest / speed;
      t.person.velocity.y *= config_.fastest / speed;
    }
    t.vv -= speed_gain * t.pv;
    t.pv *= 1 - place_gain;
    t.pp *= 1 - place_gain;
    t.last_seen = time;
    t.walks = t.walks || distance(t.person.place, t.first) > config_.walked;
  }

  // The older track stays, because its speed is known better.
  std::vector<Track> kept;
  for (const auto & t : tracks_) {
    const bool gone = time - t.last_seen > config_.memory;
    const bool twice = std::any_of(kept.begin(), kept.end(), [&](const Track & other) {
        return distance(other.person.place, t.person.place) < config_.apart;
      });
    if (!gone && !twice) {kept.push_back(t);}
  }
  tracks_ = kept;
  for (const auto & place : strangers) {
    tracks_.push_back({{next_id_++, place, {0, 0}}, place, time,
        config_.seen_error * config_.seen_error, 0, 1, false});
  }

  people_.clear();
  for (const auto & t : tracks_) {
    if (t.walks) {people_.push_back(t.person);}
  }
  return people_;
}

}  // namespace courier_core

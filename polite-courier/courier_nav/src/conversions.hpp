#pragma once
#include <vector>

#include "courier_core/floor_plan.hpp"
#include "courier_core/people_tracker.hpp"
#include "courier_msgs/msg/people.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace courier_nav
{

inline courier_core::FloorPlan to_plan(const nav_msgs::msg::OccupancyGrid & map)
{
  std::vector<bool> solid;
  solid.reserve(map.data.size());
  for (const auto percent : map.data) {solid.push_back(percent < 0 || percent >= 65);}
  const auto & info = map.info;
  return {static_cast<int>(info.width), static_cast<int>(info.height), info.resolution,
    {info.origin.position.x, info.origin.position.y}, solid};
}

inline std::vector<courier_core::Person> to_people(const courier_msgs::msg::People & message)
{
  std::vector<courier_core::Person> people;
  for (const auto & p : message.people) {
    people.push_back({static_cast<int>(p.id), {p.position.x, p.position.y},
        {p.velocity.x, p.velocity.y}});
  }
  return people;
}

}  // namespace courier_nav

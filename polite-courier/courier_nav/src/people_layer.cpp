// A layer of the costmap that makes it costly to pass close to people, above all in front of them.
#include <algorithm>
#include <cmath>
#include <mutex>
#include <utility>
#include <vector>

#include "conversions.hpp"
#include "courier_core/personal_space.hpp"
#include "courier_msgs/msg/people.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace courier_nav
{

class PeopleLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("cost", rclcpp::ParameterValue(220.0));
    declareParameter("around", rclcpp::ParameterValue(space_.around));
    declareParameter("ahead", rclcpp::ParameterValue(space_.ahead));
    declareParameter("patience", rclcpp::ParameterValue(0.5));
    const auto node = node_.lock();
    node->get_parameter(getFullName("enabled"), enabled_);
    node->get_parameter(getFullName("cost"), cost_);
    node->get_parameter(getFullName("around"), space_.around);
    node->get_parameter(getFullName("ahead"), space_.ahead);
    node->get_parameter(getFullName("patience"), patience_);
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    subscription_ = node->create_subscription<courier_msgs::msg::People>(
      "/people_seen", 10, [this](const courier_msgs::msg::People & message) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = message;
      }, options);
    current_ = true;
  }

  void reset() override {}
  bool isClearable() override {return false;}

  void updateBounds(
    double, double, double, double * min_x, double * min_y, double * max_x,
    double * max_y) override
  {
    if (!enabled_) {return;}
    // Where people were has to be cleared too.
    const auto before = people_;
    people_ = people_here();
    for (const std::vector<courier_core::Person> * people : {&before, &std::as_const(people_)}) {
      for (const auto & person : *people) {
        const double reach = courier_core::reach(person, space_);
        *min_x = std::min(*min_x, person.place.x - reach);
        *min_y = std::min(*min_y, person.place.y - reach);
        *max_x = std::max(*max_x, person.place.x + reach);
        *max_y = std::max(*max_y, person.place.y + reach);
      }
    }
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & grid, int min_i, int min_j, int max_i, int max_j) override
  {
    if (!enabled_) {return;}
    for (const auto & person : people_) {
      const double reach = courier_core::reach(person, space_);
      int low_i, low_j, high_i, high_j;
      grid.worldToMapEnforceBounds(person.place.x - reach, person.place.y - reach, low_i, low_j);
      grid.worldToMapEnforceBounds(person.place.x + reach, person.place.y + reach, high_i, high_j);
      for (int j = std::max(min_j, low_j); j < std::min(max_j, high_j + 1); ++j) {
        for (int i = std::max(min_i, low_i); i < std::min(max_i, high_i + 1); ++i) {
          courier_core::Point point;
          grid.mapToWorld(i, j, point.x, point.y);
          // The robot cannot be where a person is; everywhere else it is only impolite.
          const bool body =
            std::hypot(point.x - person.place.x, point.y - person.place.y) < body_;
          const auto cost = body ? nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE :
            static_cast<unsigned char>(
            cost_ * courier_core::personal_space(person, point, space_));
          const auto old = grid.getCost(i, j);
          if (old != nav2_costmap_2d::NO_INFORMATION && cost > old) {grid.setCost(i, j, cost);}
        }
      }
    }
  }

private:
  /// The people in the frame of this costmap.
  std::vector<courier_core::Person> people_here()
  {
    courier_msgs::msg::People latest;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest = latest_;
    }
    if (latest.people.empty() ||
      (clock_->now() - latest.header.stamp).seconds() > patience_) {return {};}
    geometry_msgs::msg::Transform transform;
    try {
      transform = tf_->lookupTransform(
        layered_costmap_->getGlobalFrameID(), latest.header.frame_id,
        tf2::TimePointZero).transform;
    } catch (const tf2::TransformException &) {
      return {};
    }
    const double turn = tf2::getYaw(transform.rotation);
    const double c = std::cos(turn), s = std::sin(turn);
    auto people = to_people(latest);
    for (auto & p : people) {
      p.place = {transform.translation.x + c * p.place.x - s * p.place.y,
        transform.translation.y + s * p.place.x + c * p.place.y};
      p.velocity = {c * p.velocity.x - s * p.velocity.y, s * p.velocity.x + c * p.velocity.y};
    }
    return people;
  }

  courier_core::PersonalSpaceConfig space_;
  double cost_ = 220;  // of the space close to a person; from 253 on the way would be closed
  double body_ = 0.5;  // m between the middles of the robot and a person who touch
  double patience_ = 0.5;  // s; older news about people is not used
  std::mutex mutex_;
  courier_msgs::msg::People latest_;
  std::vector<courier_core::Person> people_;
  rclcpp::Subscription<courier_msgs::msg::People>::SharedPtr subscription_;
};

}  // namespace courier_nav

PLUGINLIB_EXPORT_CLASS(courier_nav::PeopleLayer, nav2_costmap_2d::Layer)

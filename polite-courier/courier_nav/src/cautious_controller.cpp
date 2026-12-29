// A controller that lets another one drive, but slower at blind corners and near people.
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "conversions.hpp"
#include "courier_core/caution.hpp"
#include "courier_msgs/msg/people.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"
#include "std_msgs/msg/float32.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using courier_core::Point;

namespace courier_nav
{

class CautiousController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    const auto node = parent.lock();
    tf_ = tf;
    clock_ = node->get_clock();
    base_ = costmap->getBaseFrameID();
    const auto parameter = [&](const std::string & key, auto value) {
        const auto full = name + "." + key;
        if (!node->has_parameter(full)) {node->declare_parameter(full, value);}
        return node->get_parameter(full).get_value<decltype(value)>();
      };
    caution_.look = parameter("look", caution_.look);
    caution_.sudden = parameter("sudden", caution_.sudden);
    caution_.brake = parameter("brake", caution_.brake);
    caution_.creep = parameter("creep", caution_.creep);
    caution_.keep = parameter("keep", caution_.keep);
    caution_.foresee = parameter("foresee", caution_.foresee);
    const auto driver = parameter("driver", std::string(
        "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"));
    // Its settings are below this controller's, under inside.
    inside_ = loader_.createSharedInstance(driver);
    inside_->configure(parent, name + ".inside", tf, costmap);

    map_subscription_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).transient_local(), [this](const nav_msgs::msg::OccupancyGrid & map) {
        std::lock_guard<std::mutex> lock(mutex_);
        plan_.emplace(to_plan(map));
      });
    people_subscription_ = node->create_subscription<courier_msgs::msg::People>(
      "/people_seen", 10, [this](const courier_msgs::msg::People & message) {
        std::lock_guard<std::mutex> lock(mutex_);
        people_ = message;
      });
    limit_publisher_ = node->create_publisher<std_msgs::msg::Float32>("speed_limit_caution", 10);
  }

  void cleanup() override {inside_->cleanup();}
  void activate() override
  {
    limit_publisher_->on_activate();
    inside_->activate();
  }
  void deactivate() override
  {
    inside_->deactivate();
    limit_publisher_->on_deactivate();
  }
  bool cancel() override {return inside_->cancel();}
  void reset() override {inside_->reset();}
  void setSpeedLimit(const double & limit, const bool & percentage) override
  {
    inside_->setSpeedLimit(limit, percentage);
  }

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    inside_->setPlan(path);
    path_.clear();
    for (const auto & pose : path.poses) {
      path_.push_back({pose.pose.position.x, pose.pose.position.y});
    }
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    const auto [corner, near] = limits();
    const double limit = std::min(corner, near);
    std_msgs::msg::Float32 shown;
    shown.data = static_cast<float>(std::min(limit, 10.0));
    limit_publisher_->publish(shown);

    geometry_msgs::msg::TwistStamped command;
    try {
      command = inside_->computeVelocityCommands(pose, velocity, goal_checker);
    } catch (const nav2_core::ControllerException &) {
      // With somebody in the way this is no failure to recover from. They will walk on.
      if (near > kWaiting) {throw;}
      command.header.frame_id = base_;
      command.header.stamp = clock_->now();
      return command;
    }
    const double speed = std::abs(command.twist.linear.x);
    if (speed > limit) {
      // Turning is slowed down as much, so the robot stays on its curve.
      command.twist.linear.x *= limit / speed;
      command.twist.angular.z *= limit / speed;
    }
    return command;
  }

private:
  static constexpr double kWaiting = 0.35;  // m/s; below this somebody is in the way

  /// The highest speeds that blind corners and people allow.
  std::pair<double, double> limits()
  {
    constexpr double free = std::numeric_limits<double>::infinity();
    geometry_msgs::msg::Transform robot;
    try {
      robot = tf_->lookupTransform("map", base_, tf2::TimePointZero).transform;
    } catch (const tf2::TransformException &) {
      return {free, free};
    }
    const auto way = way_ahead({robot.translation.x, robot.translation.y});
    std::lock_guard<std::mutex> lock(mutex_);
    const bool fresh = (clock_->now() - people_.header.stamp).seconds() < 0.5;
    const auto people = fresh ? to_people(people_) : std::vector<courier_core::Person>();
    const double near = courier_core::speed_near_people(way, people, caution_);
    // Creeping towards a corner in somebody's lane would only hold them up.
    const bool in_the_way = std::any_of(people.begin(), people.end(), [&](const auto & person) {
          return courier_core::in_the_lane_of(person, way.front(), caution_);
        });
    const double corner = plan_ && !in_the_way ?
      courier_core::blind_corner_speed(*plan_, way, caution_) : free;
    return {corner, near};
  }

  /// The path from the robot on, beginning at the robot itself.
  std::vector<Point> way_ahead(Point robot) const
  {
    const auto away = [&](const Point & p) {return std::hypot(p.x - robot.x, p.y - robot.y);};
    const auto nearest = std::min_element(path_.begin(), path_.end(), [&](auto & a, auto & b) {
          return away(a) < away(b);
        });
    std::vector<Point> way{robot};
    // A little ahead of the nearest point, or the way would begin with a step aside.
    auto from = nearest;
    while (from != path_.end() && away(*from) < 0.3) {++from;}
    way.insert(way.end(), from, path_.end());
    return way;
  }

  pluginlib::ClassLoader<nav2_core::Controller> loader_{"nav2_core", "nav2_core::Controller"};
  nav2_core::Controller::Ptr inside_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::Clock::SharedPtr clock_;
  std::string base_;
  courier_core::CautionConfig caution_;
  std::vector<Point> path_;  // on the map
  std::mutex mutex_;
  std::optional<courier_core::FloorPlan> plan_;  // empty until there is a map
  courier_msgs::msg::People people_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp::Subscription<courier_msgs::msg::People>::SharedPtr people_subscription_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float32>::SharedPtr limit_publisher_;
};

}  // namespace courier_nav

PLUGINLIB_EXPORT_CLASS(courier_nav::CautiousController, nav2_core::Controller)

// A layer of the costmap that makes the left side of corridors costly, seen along the present plan.
//
// The planner does not know which way it is going to drive. The last plan tells, and the next one,
// a second later, keeps to the right.
#include <algorithm>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

#include "conversions.hpp"
#include "courier_core/keep_right.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace courier_nav
{

class KeepRightLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("cost", rclcpp::ParameterValue(70));
    declareParameter("patience", rclcpp::ParameterValue(4.0));
    const auto node = node_.lock();
    int cost = 70;
    node->get_parameter(getFullName("enabled"), enabled_);
    node->get_parameter(getFullName("cost"), cost);
    node->get_parameter(getFullName("patience"), patience_);
    cost_ = static_cast<unsigned char>(std::clamp(cost, 0, 252));
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    map_subscription_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).transient_local(), [this](const nav_msgs::msg::OccupancyGrid & map) {
        std::lock_guard<std::mutex> lock(mutex_);
        plan_.emplace(to_plan(map));
      }, options);
    path_subscription_ = node->create_subscription<nav_msgs::msg::Path>(
      "/plan", 1, [this](const nav_msgs::msg::Path & path) {
        std::lock_guard<std::mutex> lock(mutex_);
        path_ = path;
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
    // Where the side was has to be cleared too.
    auto points = std::exchange(side_, side());
    points.insert(points.end(), side_.begin(), side_.end());
    for (const auto & p : points) {
      *min_x = std::min(*min_x, p.x);
      *min_y = std::min(*min_y, p.y);
      *max_x = std::max(*max_x, p.x);
      *max_y = std::max(*max_y, p.y);
    }
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & grid, int min_i, int min_j, int max_i, int max_j) override
  {
    if (!enabled_) {return;}
    for (const auto & p : side_) {
      unsigned int i, j;
      if (!grid.worldToMap(p.x, p.y, i, j) || static_cast<int>(i) < min_i ||
        static_cast<int>(j) < min_j || static_cast<int>(i) >= max_i ||
        static_cast<int>(j) >= max_j) {continue;}
      if (grid.getCost(i, j) < cost_) {grid.setCost(i, j, cost_);}
    }
  }

private:
  std::vector<courier_core::Point> side()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!plan_ || path_.poses.empty() ||
      (clock_->now() - path_.header.stamp).seconds() > patience_) {return {};}
    std::vector<courier_core::Point> way;
    for (const auto & pose : path_.poses) {
      way.push_back({pose.pose.position.x, pose.pose.position.y});
    }
    return courier_core::oncoming_side(
      *plan_, way, layered_costmap_->getCostmap()->getResolution());
  }

  unsigned char cost_ = 70;
  double patience_ = 4;  // s; an older plan is not followed any more
  std::mutex mutex_;
  std::optional<courier_core::FloorPlan> plan_;  // empty until there is a map
  nav_msgs::msg::Path path_;
  std::vector<courier_core::Point> side_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_subscription_;
};

}  // namespace courier_nav

PLUGINLIB_EXPORT_CLASS(courier_nav::KeepRightLayer, nav2_costmap_2d::Layer)

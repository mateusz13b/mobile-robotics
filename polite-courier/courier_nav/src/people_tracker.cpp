// Finds people around the robot: scan and map in, people with their speeds out, and the scan
// without them for planning, where people are not walls but have a layer of their own.
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "conversions.hpp"
#include "courier_core/people_tracker.hpp"
#include "courier_msgs/msg/people.hpp"
#include "message_filters/subscriber.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/message_filter.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

using courier_core::Point;
using nav_msgs::msg::OccupancyGrid;
using sensor_msgs::msg::LaserScan;

namespace
{

class PeopleTrackerNode : public rclcpp::Node
{
public:
  PeopleTrackerNode()
  : Node("people_tracker"), buffer_(get_clock()), listener_(buffer_),
    scans_(this, "scan", rmw_qos_profile_sensor_data),
    ready_scans_(scans_, buffer_, "map", 20, get_node_logging_interface(),
      get_node_clock_interface()),
    off_the_map_(declare_parameter("off_the_map", 0.2)),
    range_(declare_parameter("range", 8.0))
  {
    buffer_.setCreateTimerInterface(std::make_shared<tf2_ros::CreateTimerROS>(
        get_node_base_interface(), get_node_timers_interface()));
    publisher_ = create_publisher<courier_msgs::msg::People>("people_seen", 10);
    rest_publisher_ = create_publisher<LaserScan>("scan_without_people", rclcpp::SensorDataQoS());
    markers_ = create_publisher<visualization_msgs::msg::MarkerArray>("people_markers", 10);
    map_ = create_subscription<OccupancyGrid>(
      "map", rclcpp::QoS(1).transient_local(), [this](const OccupancyGrid & message) {
        plan_.emplace(courier_nav::to_plan(message));
      });
    ready_scans_.registerCallback(&PeopleTrackerNode::on_scan, this);
  }

private:
  void on_scan(const LaserScan::ConstSharedPtr & scan)
  {
    if (!plan_) {return;}
    const auto lidar =
      buffer_.lookupTransform("map", scan->header.frame_id, scan->header.stamp).transform;
    const double heading = tf2::getYaw(lidar.rotation);
    std::vector<Point> points, all(scan->ranges.size());
    std::vector<bool> hit(scan->ranges.size(), false);
    for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
      const double range = scan->ranges[i];
      if (!(range > scan->range_min && range < range_)) {continue;}
      const double direction = heading + scan->angle_min + i * scan->angle_increment;
      const Point point{lidar.translation.x + range * std::cos(direction),
        lidar.translation.y + range * std::sin(direction)};
      all[i] = point;
      hit[i] = true;
      if (!plan_->solid_near(point, off_the_map_)) {points.push_back(point);}
    }

    courier_msgs::msg::People message;
    message.header.stamp = scan->header.stamp;
    message.header.frame_id = "map";
    for (const auto & person : tracker_.update(rclcpp::Time(scan->header.stamp).seconds(), points)) {
      auto & p = message.people.emplace_back();
      p.id = person.id;
      p.position.x = person.place.x;
      p.position.y = person.place.y;
      p.velocity.x = person.velocity.x;
      p.velocity.y = person.velocity.y;
    }
    publisher_->publish(message);

    auto rest = *scan;
    for (std::size_t i = 0; i < all.size(); ++i) {
      for (const auto & person : tracker_.people()) {
        if (hit[i] && std::hypot(all[i].x - person.place.x, all[i].y - person.place.y) < 0.6 &&
          !plan_->solid_near(all[i], off_the_map_))
        {
          rest.ranges[i] = std::numeric_limits<float>::quiet_NaN();
        }
      }
    }
    rest_publisher_->publish(rest);
    if (markers_->get_subscription_count() > 0) {show(message);}
  }

  void show(const courier_msgs::msg::People & message)
  {
    visualization_msgs::msg::MarkerArray markers;
    for (const auto & person : message.people) {
      visualization_msgs::msg::Marker marker;
      marker.header = message.header;
      marker.id = static_cast<int>(person.id);
      marker.lifetime = rclcpp::Duration(std::chrono::milliseconds(300));
      marker.color.r = 0.95f;
      marker.color.g = 0.35f;
      marker.color.a = 0.9f;
      marker.pose.orientation.w = 1;
      marker.ns = "person";
      marker.type = marker.CYLINDER;
      marker.pose.position = person.position;
      marker.pose.position.z = 0.5;
      marker.scale.x = marker.scale.y = 0.4;
      marker.scale.z = 1.0;
      markers.markers.push_back(marker);
      marker.ns = "going";
      marker.type = marker.ARROW;
      marker.pose.position = geometry_msgs::msg::Point();
      marker.scale.x = 0.08;
      marker.scale.y = 0.18;
      marker.scale.z = 0.0;
      marker.points = {person.position, person.position};
      marker.points[1].x += person.velocity.x;
      marker.points[1].y += person.velocity.y;
      markers.markers.push_back(marker);
    }
    markers_->publish(markers);
  }

  courier_core::PeopleTracker tracker_;
  std::optional<courier_core::FloorPlan> plan_;  // empty until there is a map
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  message_filters::Subscriber<LaserScan> scans_;
  tf2_ros::MessageFilter<LaserScan> ready_scans_;  // once the pose of their moment is there
  double off_the_map_;  // m; nearer to something on the map a point belongs to that
  double range_;  // m; further away too few beams hit a leg
  rclcpp::Subscription<OccupancyGrid>::SharedPtr map_;
  rclcpp::Publisher<courier_msgs::msg::People>::SharedPtr publisher_;
  rclcpp::Publisher<LaserScan>::SharedPtr rest_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PeopleTrackerNode>());
  rclcpp::shutdown();
  return 0;
}

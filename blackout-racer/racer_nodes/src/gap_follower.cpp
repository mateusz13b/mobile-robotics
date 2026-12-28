// Autopilot that takes the way that leads furthest: one drive command for every scan.
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "racer_core/gap_follower.hpp"
#include "racer_core/standstill.hpp"
#include "racer_core/way_back.hpp"
#include "rclcpp/rclcpp.hpp"
#include "scan_message.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using geometry_msgs::msg::Twist;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::LaserScan;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("gap_follower");

  racer_core::GapFollowerConfig config;
  config.radius = node->declare_parameter("radius", config.radius);
  config.max_speed = node->declare_parameter("max_speed", config.max_speed);
  config.lateral_accel = node->declare_parameter("lateral_accel", config.lateral_accel);
  config.brake = node->declare_parameter("brake", config.brake);
  const racer_core::GapFollower driver(config);

  racer_core::WayBack way_back;
  racer_core::Standstill standstill;
  racer_core::DriveCommand motion;
  const auto publisher = node->create_publisher<Twist>("cmd_vel_request", 10);
  const auto odometry = node->create_subscription<Odometry>(
    "odom", 10, [&way_back, &motion](const Odometry & message) {
      const auto & pose = message.pose.pose;
      way_back.update({pose.position.x, pose.position.y, tf2::getYaw(pose.orientation)});
      motion = {message.twist.twist.linear.x, message.twist.twist.angular.z};
    });
  const auto scans = node->create_subscription<LaserScan>(
    "scan", rclcpp::SensorDataQoS(),
    [&driver, &way_back, &standstill, &motion, &publisher](const LaserScan & message) {
      const auto wanted = driver.drive(from_message(message), motion, way_back.wall());
      const auto command =
        standstill.resolve(wanted, motion, rclcpp::Time(message.header.stamp).seconds());
      Twist twist;
      twist.linear.x = command.linear;
      twist.angular.z = command.angular;
      publisher->publish(twist);
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

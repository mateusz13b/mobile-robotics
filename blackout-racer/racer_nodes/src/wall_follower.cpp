// Autopilot that follows a wall: one drive command for every scan.
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "racer_core/wall_follower.hpp"
#include "rclcpp/rclcpp.hpp"
#include "scan_message.hpp"

using geometry_msgs::msg::Twist;
using sensor_msgs::msg::LaserScan;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("wall_follower");

  racer_core::WallFollowerConfig config;
  config.side = node->declare_parameter("left_wall", false) ?
    racer_core::Side::left : racer_core::Side::right;
  config.distance = node->declare_parameter("distance", config.distance);
  config.lookahead = node->declare_parameter("lookahead", config.lookahead);
  config.max_speed = node->declare_parameter("max_speed", config.max_speed);
  config.lateral_accel = node->declare_parameter("lateral_accel", config.lateral_accel);
  const racer_core::WallFollower driver(config);

  const auto publisher = node->create_publisher<Twist>("cmd_vel_request", 10);
  const auto subscription = node->create_subscription<LaserScan>(
    "scan", rclcpp::SensorDataQoS(), [&driver, &publisher](const LaserScan & message) {
      const auto command = driver.drive(from_message(message));
      Twist twist;
      twist.linear.x = command.linear;
      twist.angular.z = command.angular;
      publisher->publish(twist);
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

// The last node before the motors: passes cmd_vel_request on to cmd_vel only as far as it is safe.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "racer_core/safety_gate.hpp"
#include "racer_core/way_back.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/exceptions.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using geometry_msgs::msg::Twist;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::LaserScan;

class SafetyGateNode : public rclcpp::Node
{
public:
  SafetyGateNode()
  : Node("safety_gate"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    racer_core::SafetyGateConfig config;
    config.margin = declare_parameter("margin", config.margin);
    config.brake = declare_parameter("brake", config.brake);
    config.latency = declare_parameter("latency", config.latency);
    gate_ = racer_core::SafetyGate(config);
    // A scan may be older: its points stay put in the odometry frame.
    scan_timeout_ = declare_parameter("scan_timeout", 0.25);
    odom_timeout_ = declare_parameter("odom_timeout", 0.1);
    request_timeout_ = declare_parameter("request_timeout", 0.5);

    publisher_ = create_publisher<Twist>("cmd_vel", 10);
    request_subscription_ = create_subscription<Twist>(
      "cmd_vel_request", 10, [this](const Twist & message) {
        request_ = {message.linear.x, message.angular.z};
        request_time_ = now();
      });
    odom_subscription_ = create_subscription<Odometry>(
      "odom", 10, [this](Odometry::ConstSharedPtr message) {odom_ = message;});
    scan_subscription_ = create_subscription<LaserScan>(
      "scan", rclcpp::SensorDataQoS(), [this](LaserScan::ConstSharedPtr message) {
        new_scan_ = message;
      });
    timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::milliseconds(20), [this] {update();});
  }

private:
  void update()
  {
    warn_about_a_pause();
    racer_core::DriveCommand command;
    const auto problem = missing_input();
    if (problem) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Holding the robot: %s", problem->c_str());
    } else if (now() - request_time_ < rclcpp::Duration::from_seconds(request_timeout_)) {
      command = gate_.limit(
        request_, sent_, {odom_->twist.twist.linear.x, odom_->twist.twist.angular.z},
        obstacles_now());
      if (std::abs(command.linear) < std::abs(request_.linear) ||
        std::abs(command.angular) < std::abs(request_.angular))
      {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000, "Obstacle: %.1f m/s requested, %.1f m/s allowed",
          request_.linear, command.linear);
      }
    }
    Twist message;
    message.linear.x = command.linear;
    message.angular.z = command.angular;
    publisher_->publish(message);
    sent_ = command;
  }

  /// While the gate does not run, the last command stays in force. That cannot be undone, only told.
  void warn_about_a_pause()
  {
    const auto pause = last_update_ ? (now() - *last_update_).seconds() : 0.0;
    if (pause > kLongestPause) {
      RCLCPP_WARN(get_logger(), "The gate paused for %.0f ms", pause * 1000.0);
    }
    last_update_ = now();
  }

  /// Takes in the newest scan and names whatever is missing to judge a command.
  std::optional<std::string> missing_input()
  {
    if (!odom_) {return "no odometry yet";}
    if (new_scan_) {take_in_scan();}
    if (!scan_time_) {return "no usable scan yet";}
    if (age(*scan_time_) > scan_timeout_) {return "the lidar has gone silent";}
    if (age(odom_->header.stamp) > odom_timeout_) {return "odometry has gone silent";}
    return std::nullopt;
  }

  double age(const rclcpp::Time & stamp) const {return (now() - stamp).seconds();}

  /// Fixes the scan points in the odometry frame, where they stay put while the robot moves on.
  void take_in_scan()
  {
    tf2::Transform odom_from_lidar;
    try {
      tf2::fromMsg(
        tf_buffer_.lookupTransform(
          odom_->header.frame_id, new_scan_->header.frame_id,
          tf2_ros::fromMsg(new_scan_->header.stamp)).transform, odom_from_lidar);
    } catch (const tf2::TransformException &) {
      return;  // The transform for this moment may still be on its way: try again next time.
    }
    points_.clear();
    for (std::size_t i = 0; i < new_scan_->ranges.size(); ++i) {
      double range = new_scan_->ranges[i];
      if (std::isnan(range) || range > new_scan_->range_max) {continue;}  // nothing in range
      range = std::max(range, static_cast<double>(new_scan_->range_min));  // -inf: too close
      const double angle = new_scan_->angle_min + static_cast<double>(i) * new_scan_->angle_increment;
      points_.push_back(
        odom_from_lidar * tf2::Vector3(range * std::cos(angle), range * std::sin(angle), 0.0));
    }
    scan_time_ = rclcpp::Time(new_scan_->header.stamp);
    new_scan_.reset();
  }

  std::vector<racer_core::Point> obstacles_now() const
  {
    tf2::Transform odom_from_robot;
    tf2::fromMsg(odom_->pose.pose, odom_from_robot);
    const auto robot_from_odom = odom_from_robot.inverse();
    std::vector<racer_core::Point> obstacles;
    obstacles.reserve(points_.size());
    for (const auto & point : points_) {
      const auto p = robot_from_odom * point;
      obstacles.push_back({p.x(), p.y()});
    }
    // The odometry is a little old: the robot has moved on since.
    const double since = std::max(age(odom_->header.stamp), 0.0);
    const double way = odom_->twist.twist.linear.x * since;
    const double turn = odom_->twist.twist.angular.z * since;
    return racer_core::seen_from(
      {way * std::cos(turn / 2.0), way * std::sin(turn / 2.0), turn}, obstacles);
  }

  static constexpr double kLongestPause = 0.06;  // s; the gate counts on a check every 0.04 s

  racer_core::SafetyGate gate_;
  std::optional<rclcpp::Time> last_update_;
  double scan_timeout_{};
  double odom_timeout_{};
  double request_timeout_{};

  racer_core::DriveCommand request_;
  racer_core::DriveCommand sent_;
  rclcpp::Time request_time_{0, 0, RCL_ROS_TIME};
  Odometry::ConstSharedPtr odom_;
  LaserScan::ConstSharedPtr new_scan_;
  std::optional<rclcpp::Time> scan_time_;
  std::vector<tf2::Vector3> points_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<Twist>::SharedPtr publisher_;
  rclcpp::Subscription<Twist>::SharedPtr request_subscription_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyGateNode>());
  rclcpp::shutdown();
  return 0;
}

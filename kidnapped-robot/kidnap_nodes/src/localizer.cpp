// Localizes the robot on a map: listens to the lidar and the odometry, sends map -> odom.
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "kidnap_core/localizer.hpp"
#include "message_filters/subscriber.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/message_filter.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

using geometry_msgs::msg::PoseArray;
using geometry_msgs::msg::PoseWithCovarianceStamped;
using kidnap_core::Pose;
using nav_msgs::msg::OccupancyGrid;
using sensor_msgs::msg::LaserScan;

namespace
{

geometry_msgs::msg::Pose to_message(const Pose & pose)
{
  geometry_msgs::msg::Pose message;
  message.position.x = pose.x;
  message.position.y = pose.y;
  message.orientation.z = std::sin(pose.heading / 2);
  message.orientation.w = std::cos(pose.heading / 2);
  return message;
}

kidnap_core::GridMap from_message(const OccupancyGrid & message)
{
  std::vector<kidnap_core::Cell> cells;
  cells.reserve(message.data.size());
  for (const auto percent : message.data) {
    cells.push_back(
      percent < 0 ? kidnap_core::Cell::unknown :
      percent >= 65 ? kidnap_core::Cell::occupied : kidnap_core::Cell::free);
  }
  const auto & info = message.info;
  return {static_cast<int>(info.width), static_cast<int>(info.height), info.resolution,
    info.origin.position.x, info.origin.position.y, cells};
}

class LocalizerNode : public rclcpp::Node
{
public:
  LocalizerNode()
  : Node("localizer"), buffer_(get_clock()), listener_(buffer_), broadcaster_(*this),
    scans_(this, "scan", rmw_qos_profile_sensor_data),
    ready_scans_(scans_, buffer_, "odom", 50, get_node_logging_interface(),
      get_node_clock_interface())
  {
    config_.particles = declare_parameter("particles", config_.particles);
    config_.lost_fit = declare_parameter("lost_fit", config_.lost_fit);
    config_.patience = declare_parameter("patience", config_.patience);
    config_.trust = declare_parameter("trust", config_.trust);
    if (declare_parameter("start_known", false)) {
      start_ = Pose{declare_parameter("start_x", 0.0), declare_parameter("start_y", 0.0),
        declare_parameter("start_heading", 0.0)};
    }

    buffer_.setCreateTimerInterface(std::make_shared<tf2_ros::CreateTimerROS>(
        get_node_base_interface(), get_node_timers_interface()));
    const auto latched = rclcpp::QoS(1).transient_local();
    sure_publisher_ = create_publisher<std_msgs::msg::Bool>("sure", latched);
    particles_publisher_ = create_publisher<PoseArray>("particles", 10);
    map_subscription_ = create_subscription<OccupancyGrid>(
      "map", latched, [this](const OccupancyGrid & message) {
        localizer_.emplace(from_message(message), config_);
        if (start_) {localizer_->place(*start_);}
        correction_.reset();
      });
    place_subscription_ = create_subscription<PoseWithCovarianceStamped>(
      "initialpose", 1, [this](const PoseWithCovarianceStamped & message) {
        const auto & pose = message.pose.pose;
        if (localizer_) {
          localizer_->place({pose.position.x, pose.position.y, tf2::getYaw(pose.orientation)});
        }
      });
    ready_scans_.registerCallback(&LocalizerNode::on_scan, this);
  }

private:
  void on_scan(const LaserScan::ConstSharedPtr & message)
  {
    if (!localizer_) {return;}
    // The lidar sits above the centre of the robot, so its pose is that of the robot.
    const auto transform =
      buffer_.lookupTransform("odom", message->header.frame_id, message->header.stamp).transform;
    const Pose odometry{
      transform.translation.x, transform.translation.y, tf2::getYaw(transform.rotation)};

    const kidnap_core::Scan scan{
      message->angle_min, message->angle_increment, {message->ranges.begin(), message->ranges.end()}};
    const int searches = localizer_->searches();
    if (localizer_->update(odometry, scan)) {
      const auto & estimate = localizer_->estimate();
      if (localizer_->searches() > searches) {
        RCLCPP_INFO(get_logger(), "I do not know where I am: searching the whole map");
      }
      correction_ = kidnap_core::compose(
        estimate.pose, kidnap_core::between(odometry, Pose{}));
      std_msgs::msg::Bool sure;
      sure.data = estimate.sure;
      sure_publisher_->publish(sure);
      PoseArray particles;
      particles.header.stamp = message->header.stamp;
      particles.header.frame_id = "map";
      for (const Pose & pose : localizer_->particles()) {
        particles.poses.push_back(to_message(pose));
      }
      particles_publisher_->publish(particles);
    }
    if (!correction_) {return;}
    geometry_msgs::msg::TransformStamped correction;
    // It holds until the next one, so others need not wait for it.
    correction.header.stamp =
      rclcpp::Time(message->header.stamp) + rclcpp::Duration(std::chrono::milliseconds(100));
    correction.header.frame_id = "map";
    correction.child_frame_id = "odom";
    const auto pose = to_message(*correction_);
    correction.transform.translation.x = pose.position.x;
    correction.transform.translation.y = pose.position.y;
    correction.transform.rotation = pose.orientation;
    broadcaster_.sendTransform(correction);
  }

  kidnap_core::LocalizerConfig config_;
  std::optional<Pose> start_;
  std::optional<kidnap_core::Localizer> localizer_;  // empty until there is a map
  std::optional<Pose> correction_;  // from the map to the odometry
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  tf2_ros::TransformBroadcaster broadcaster_;
  message_filters::Subscriber<LaserScan> scans_;
  tf2_ros::MessageFilter<LaserScan> ready_scans_;  // once the odometry of their moment is there
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr sure_publisher_;
  rclcpp::Publisher<PoseArray>::SharedPtr particles_publisher_;
  rclcpp::Subscription<OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp::Subscription<PoseWithCovarianceStamped>::SharedPtr place_subscription_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalizerNode>());
  rclcpp::shutdown();
  return 0;
}

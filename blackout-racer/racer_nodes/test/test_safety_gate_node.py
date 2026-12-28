"""Feeds the safety gate by hand, without a simulation, and lets one input after another fail."""
import math
import time
import unittest

from geometry_msgs.msg import TransformStamped, Twist
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_testing.actions import ReadyToTest
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

BEAMS = 360


def generate_test_description():
    return LaunchDescription([
        Node(package='racer_nodes', executable='safety_gate', output='screen'), ReadyToTest()])


class TestSafetyGateNode(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node('test_safety_gate_node')
        self.sent = None
        self.node.create_subscription(Twist, 'cmd_vel', self.on_command, 10)
        self.request = self.node.create_publisher(Twist, 'cmd_vel_request', 10)
        self.odom = self.node.create_publisher(Odometry, 'odom', 10)
        self.scan = self.node.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.transforms = TransformBroadcaster(self.node)

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def on_command(self, message):
        self.sent = message.linear.x

    def feed(self, seconds, distance=9.0, speed=0.0, request=2.0, without=(), delay=0.0):
        """Act as a robot in a round room; its odometry may be missing or arrive late."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            now = self.node.get_clock().now()
            transform = TransformStamped()
            transform.header.stamp = now.to_msg()
            transform.header.frame_id, transform.child_frame_id = 'odom', 'lidar_link'
            transform.transform.rotation.w = 1.0
            self.transforms.sendTransform(transform)
            if 'odom' not in without:
                late = rclpy.duration.Duration(seconds=delay)
                odom = Odometry()
                odom.header.stamp = (now - late).to_msg()
                odom.header.frame_id = 'odom'
                odom.pose.pose.orientation.w = 1.0
                odom.twist.twist.linear.x = speed
                self.odom.publish(odom)
            if 'scan' not in without:
                scan = LaserScan()
                scan.header.stamp = now.to_msg()
                scan.header.frame_id = 'lidar_link'
                scan.angle_min, scan.angle_increment = -math.pi, 2 * math.pi / BEAMS
                scan.range_min, scan.range_max = 0.08, 10.0
                scan.ranges = [distance] * BEAMS
                self.scan.publish(scan)
            if 'request' not in without:
                message = Twist()
                message.linear.x = request
                self.request.publish(message)
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def test_no_data_no_driving(self):
        for missing in ('scan', 'odom', 'request'):
            self.feed(1.5)
            self.assertEqual(self.sent, 2.0, f'before the {missing} went silent')
            self.feed(1.0, without=[missing])
            self.assertEqual(self.sent, 0.0, f'without the {missing}')

    def test_old_odometry_is_no_odometry(self):
        self.feed(1.5, delay=0.03)
        self.assertEqual(self.sent, 2.0)
        self.feed(1.0, delay=0.15)
        self.assertEqual(self.sent, 0.0)

    def test_survives_a_request_that_is_not_a_number(self):
        self.feed(1.5)
        self.feed(0.5, request=math.nan)
        self.assertEqual(self.sent, 0.0)
        self.feed(0.5)
        self.assertEqual(self.sent, 2.0)

    def test_counts_the_way_since_the_odometry(self):
        # At 2 m/s the robot needs 0.8 m to stop and 0.2 m for its front; 6 cm more or less decide.
        self.feed(1.5, distance=1.32, speed=2.0)
        fresh = self.sent
        self.feed(1.0, distance=1.32, speed=2.0, delay=0.06)
        self.assertGreater(fresh, self.sent)

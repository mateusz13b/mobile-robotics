"""Starts the simulation without windows and checks that the robot sees the walls and drives."""
import math
import os
import time
import unittest

from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_testing.actions import ReadyToTest
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def generate_test_description():
    launch_file = PathJoinSubstitution(
        [FindPackageShare('racer_sim'), 'launch', 'race.launch.py'])
    return LaunchDescription([
        # A Gazebo server left over from another test must not mix its clock into this one.
        SetEnvironmentVariable('GZ_PARTITION', f'drive_{os.getpid()}'),
        IncludeLaunchDescription(launch_file, launch_arguments={'headless': 'true'}.items()),
        ReadyToTest(),
    ])


class TestDrive(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node('test_drive')
        self.scan = None
        self.odom = None
        self.node.create_subscription(
            LaserScan, 'scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.node.create_subscription(Odometry, 'odom', lambda m: setattr(self, 'odom', m), 10)
        self.cmd = self.node.create_publisher(Twist, 'cmd_vel_request', 10)

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, condition, timeout, what):
        end = time.monotonic() + timeout
        while not condition():
            self.assertLess(time.monotonic(), end, f'timed out waiting for {what}')
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def range_at(self, degrees):
        index = round((math.radians(degrees) - self.scan.angle_min) / self.scan.angle_increment)
        return self.scan.ranges[index]

    def test_sees_the_walls_and_drives(self):
        self.spin_until(lambda: self.scan and self.odom, 40, 'the first scan and odometry')
        self.assertEqual(len(self.scan.ranges), 960)
        self.assertEqual(self.scan.header.frame_id, 'lidar_link')
        # The corridor is 2 m wide, its walls 0.1 m thick, and the robot starts in the middle.
        self.assertAlmostEqual(self.range_at(90), 0.95, delta=0.08)
        self.assertAlmostEqual(self.range_at(-90), 0.95, delta=0.08)
        # The east wall's face is at x = 5.95, the lidar at x = 0.
        self.assertAlmostEqual(self.range_at(0), 5.95, delta=0.1)

        forward = Twist()
        forward.linear.x = 0.5

        def moved_a_metre():
            self.cmd.publish(forward)
            return self.odom.pose.pose.position.x > 1.0

        self.spin_until(moved_a_metre, 20, 'the robot to drive 1 m')

        def stopped():
            self.cmd.publish(Twist())
            return abs(self.odom.twist.twist.linear.x) < 0.01

        self.spin_until(stopped, 10, 'the robot to stop')
        travelled = self.odom.pose.pose.position.x
        self.scan = None
        self.spin_until(lambda: self.scan, 5, 'a scan after stopping')
        self.assertAlmostEqual(self.range_at(0), 5.95 - travelled, delta=0.15)
        self.assertLess(abs(self.odom.pose.pose.position.y), 0.05)

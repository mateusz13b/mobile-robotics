"""Kidnaps the robot and checks that lidar and true pose change but odometry does not notice."""
import math
import os
import time
import unittest

from kidnap_sim.building import CELL, generate
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_testing.actions import ReadyToTest
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import LaserScan

SEED = 3
LIDAR_RANGE = 10.0


def generate_test_description():
    launch_file = PathJoinSubstitution(
        [FindPackageShare('kidnap_sim'), 'launch', 'building.launch.py'])
    return LaunchDescription([
        # A Gazebo server left over from another test must not mix its clock into this one.
        SetEnvironmentVariable('GZ_PARTITION', f'kidnapping_{os.getpid()}'),
        IncludeLaunchDescription(
            launch_file, launch_arguments={'headless': 'true', 'seed': str(SEED)}.items()),
        ReadyToTest(),
    ])


def cast(building, x, y, direction):
    """Return the distance to the first solid cell of the map."""
    distance = 0.0
    while distance < LIDAR_RANGE:
        row, column = building.cell_at(
            x + distance * math.cos(direction), y + distance * math.sin(direction))
        if building.solid[row, column]:
            return distance
        distance += CELL / 10
    return math.inf


class TestKidnapping(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node('test_kidnapping')
        self.scan = self.odom = self.truth = None
        self.node.create_subscription(
            LaserScan, 'scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.node.create_subscription(Odometry, 'odom', lambda m: setattr(self, 'odom', m), 10)
        self.node.create_subscription(
            Odometry, 'ground_truth', lambda m: setattr(self, 'truth', m), 10)
        self.carry = self.node.create_client(SetEntityPose, '/world/building/set_pose')

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, condition, timeout, what):
        end = time.monotonic() + timeout
        while not condition():
            self.assertLess(time.monotonic(), end, f'timed out waiting for {what}')
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def wait_for_new_data(self):
        self.scan = self.odom = self.truth = None
        self.spin_until(lambda: self.scan and self.odom and self.truth, 40, 'scan and poses')

    def check_view(self, building, x, y, heading):
        """Check that the scan is what the map shows from this pose."""
        fits = [abs(measured - expected) < 0.1 for measured, expected in (
            (self.scan.ranges[i],
             cast(building, x, y, heading + self.scan.angle_min + i * self.scan.angle_increment))
            for i in range(0, len(self.scan.ranges), 8)) if expected < LIDAR_RANGE - 0.1]
        self.assertGreater(len(fits), 60)
        # A few rays just pass or just touch the edge of a door.
        self.assertGreater(sum(fits), 0.93 * len(fits))

    def test_kidnapping(self):
        building = generate(SEED)
        self.wait_for_new_data()
        self.check_view(building, *building.start)
        before = self.odom.pose.pose

        room = next(s for s in building.spaces if s.name == 'room_1').area
        x, y = building.centre_of((room.y0 + room.y1) // 2, (room.x0 + room.x1) // 2)
        heading = 2.0
        request = SetEntityPose.Request()
        request.entity.name = 'rover'
        request.entity.type = request.entity.MODEL
        request.pose.position.x, request.pose.position.y = float(x), float(y)
        request.pose.position.z = 0.02
        request.pose.orientation.z = math.sin(heading / 2)
        request.pose.orientation.w = math.cos(heading / 2)
        self.assertTrue(self.carry.wait_for_service(20), 'no service to move the robot')
        reply = self.carry.call_async(request)
        self.spin_until(reply.done, 10, 'the robot to be moved')
        self.assertTrue(reply.result().success)

        self.spin_until(
            lambda: math.dist((self.truth.pose.pose.position.x, self.truth.pose.pose.position.y),
                              (x, y)) < 0.05, 5, 'the true pose to change')
        settled = time.monotonic() + 1.0
        self.spin_until(lambda: time.monotonic() > settled, 5, 'the robot to stand still')
        self.wait_for_new_data()
        self.check_view(building, x, y, heading)
        after = self.odom.pose.pose
        self.assertLess(math.dist((before.position.x, before.position.y),
                                  (after.position.x, after.position.y)), 0.05)
        self.assertLess(abs(after.orientation.z - before.orientation.z), 0.03)

"""Kidnaps the wandering robot in the simulation and checks that it finds itself again."""
import math
import os
import time
import unittest

from kidnap_sim.building import generate
from kidnap_sim.judge import compose
from kidnap_sim.kidnapping import kidnap_request, SERVICE
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_testing.actions import ReadyToTest
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage

SEED = 3


def generate_test_description():
    launch_file = PathJoinSubstitution(
        [FindPackageShare('kidnap_sim'), 'launch', 'demo.launch.py'])
    return LaunchDescription([
        # A Gazebo server left over from another test must not mix its clock into this one.
        SetEnvironmentVariable('GZ_PARTITION', f'recovery_{os.getpid()}'),
        IncludeLaunchDescription(
            launch_file, launch_arguments={'headless': 'true', 'seed': str(SEED)}.items()),
        ReadyToTest(),
    ])


def planar(position, orientation):
    return position.x, position.y, 2 * math.atan2(orientation.z, orientation.w)


class TestRecovery(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node('test_recovery')
        self.odometry = self.truth = self.correction = None
        self.sure = False
        self.node.create_subscription(Odometry, 'odom', self.on_odometry, 10)
        self.node.create_subscription(Odometry, 'ground_truth', self.on_truth, 10)
        self.node.create_subscription(TFMessage, 'tf', self.on_tf, 100)
        self.node.create_subscription(
            Bool, 'sure', lambda m: setattr(self, 'sure', m.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.carry = self.node.create_client(SetEntityPose, SERVICE)

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def on_odometry(self, message):
        self.odometry = planar(message.pose.pose.position, message.pose.pose.orientation)

    def on_truth(self, message):
        self.truth = planar(message.pose.pose.position, message.pose.pose.orientation)

    def on_tf(self, message):
        for t in message.transforms:
            if t.header.frame_id == 'map':
                self.correction = planar(t.transform.translation, t.transform.rotation)

    def error(self):
        """Return how far the robot is from where it believes to be, in m."""
        if not (self.odometry and self.truth and self.correction):
            return math.inf
        return math.dist(compose(self.correction, self.odometry)[:2], self.truth[:2])

    def spin_until(self, condition, timeout, what):
        end = time.monotonic() + timeout
        while not condition():
            self.assertLess(time.monotonic(), end, f'timed out waiting for {what}')
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def test_recovery(self):
        knows = lambda: self.sure and self.error() < 0.3  # noqa: E731
        self.spin_until(knows, 40, 'the robot to know where it is')
        building = generate(SEED)
        room = next(s for s in building.spaces if s.name == 'room_1').area
        x, y = building.centre_of((room.y0 + room.y1) // 2, (room.x0 + room.x1) // 2)
        self.assertTrue(self.carry.wait_for_service(20), 'no service to move the robot')
        reply = self.carry.call_async(kidnap_request(float(x), float(y), 2.0))
        self.spin_until(reply.done, 10, 'the robot to be moved')
        self.spin_until(lambda: self.error() > 2, 10, 'the kidnapping to take effect')
        self.spin_until(knows, 60, 'the robot to find itself')

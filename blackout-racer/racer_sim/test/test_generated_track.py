"""Starts the simulation on a generated track and checks that the first scan fits its walls."""
import math
import os
from pathlib import Path
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_testing.actions import ReadyToTest
from racer_sim.track import write_track
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

SEED = 7
THICKNESS = 0.1
LIDAR_RANGE = 10.0


def generate_test_description():
    launch_file = PathJoinSubstitution(
        [FindPackageShare('racer_sim'), 'launch', 'race.launch.py'])
    return LaunchDescription([
        # A Gazebo server left over from another test must not mix its clock into this one.
        SetEnvironmentVariable('GZ_PARTITION', f'generated_track_{os.getpid()}'),
        IncludeLaunchDescription(
            launch_file, launch_arguments={'headless': 'true', 'seed': str(SEED)}.items()),
        ReadyToTest(),
    ])


def distance_along_ray(x, y, direction, box):
    """Return how far the ray goes before it enters the box; infinite if it misses."""
    dx, dy = x - box.x, y - box.y
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    enter, leave = 0.0, math.inf
    for start, step, half in (
            (dx * c + dy * s, math.cos(direction - box.yaw), box.length / 2),
            (dy * c - dx * s, math.sin(direction - box.yaw), THICKNESS / 2)):
        if abs(step) < 1e-9:
            if abs(start) > half:
                return math.inf
            continue
        near, far = sorted(((-half - start) / step, (half - start) / step))
        enter, leave = max(enter, near), min(leave, far)
    return enter if enter <= leave else math.inf


class TestGeneratedTrack(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node('test_generated_track')
        self.scan = None
        self.node.create_subscription(
            LaserScan, 'scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def test_first_scan_fits_the_track(self):
        end = time.monotonic() + 40
        while not self.scan:
            self.assertLess(time.monotonic(), end, 'timed out waiting for the first scan')
            rclpy.spin_once(self.node, timeout_sec=0.05)

        template = Path(get_package_share_directory('racer_sim'), 'worlds', 'first_track.sdf')
        with tempfile.TemporaryDirectory() as directory:
            track, _ = write_track(SEED, template, directory)
        x, y, heading = track.start
        angles = [self.scan.angle_min + i * self.scan.angle_increment
                  for i in range(len(self.scan.ranges))]
        expected = [min(distance_along_ray(x, y, heading + angle, box) for box in track.walls)
                    for angle in angles]

        for side in (math.pi / 2, -math.pi / 2):
            index = round((side - self.scan.angle_min) / self.scan.angle_increment)
            self.assertAlmostEqual(self.scan.ranges[index], track.width / 2, delta=0.08)
        for angle, measured, wall in zip(angles, self.scan.ranges, expected):
            if not math.isfinite(measured):
                self.assertGreater(
                    wall, LIDAR_RANGE - 0.1, f'no return at {math.degrees(angle):.1f} degrees')
        # Nearly all rays agree; a few just pass or just touch the edge of a bend.
        fits = sum(abs(measured - wall) < 0.1 for measured, wall in zip(self.scan.ranges, expected)
                   if wall < LIDAR_RANGE - 0.1)
        self.assertGreater(fits, 0.95 * sum(wall < LIDAR_RANGE - 0.1 for wall in expected))

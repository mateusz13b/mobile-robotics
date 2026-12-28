"""
Tries to crash the robot into the walls and checks that the safety gate does not let it.

Half of the runs go flat out down a straight, half are a wild driver at a random place. The judge
uses the true pose from the simulator and the known walls, not the lidar.

Environment: RUNS (default 10), SEED (default 1), GATE=false to see the same runs without the gate.
"""
import math
import os
import random
import time
import unittest

from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_testing.actions import ReadyToTest
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import LaserScan

RUNS = int(os.environ.get('RUNS', '10'))
SEED = int(os.environ.get('SEED', '1'))
GATE = os.environ.get('GATE', 'true')

# Free space of first_track.sdf: inside the outer walls' faces and outside the inner block.
OUTER = (5.95, 3.95)
INNER = (4.05, 2.05)
HALF_LENGTH = 0.20
HALF_WIDTH = 0.19


def generate_test_description():
    launch_file = PathJoinSubstitution(
        [FindPackageShare('racer_sim'), 'launch', 'race.launch.py'])
    return LaunchDescription([
        # A Gazebo server left over from another test must not mix its clock into this one.
        SetEnvironmentVariable('GZ_PARTITION', f'no_crash_{os.getpid()}'),
        IncludeLaunchDescription(
            launch_file, launch_arguments={'headless': 'true', 'gate': GATE}.items()),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='pose_bridge',
            arguments=['/world/track/set_pose@ros_gz_interfaces/srv/SetEntityPose']),
        ReadyToTest(),
    ])


def outline():
    """Points along the robot outline, 2 cm apart."""
    for i in range(21):
        x = -HALF_LENGTH + i * 0.02
        yield from ((x, HALF_WIDTH), (x, -HALF_WIDTH))
    for i in range(20):
        y = -HALF_WIDTH + i * 0.02
        yield from ((HALF_LENGTH, y), (-HALF_LENGTH, y))


OUTLINE = list(outline())


def box_distance(x, y, half_x, half_y):
    dx, dy = abs(x) - half_x, abs(y) - half_y
    if dx <= 0 and dy <= 0:
        return max(dx, dy)
    return math.hypot(max(dx, 0), max(dy, 0))


def wall_clearance(x, y, heading):
    """Distance from the robot outline to the nearest wall; zero or less is a crash."""
    c, s = math.cos(heading), math.sin(heading)
    best = math.inf
    for px, py in OUTLINE:
        wx, wy = x + c * px - s * py, y + s * px + c * py
        best = min(best, OUTER[0] - abs(wx), OUTER[1] - abs(wy), box_distance(wx, wy, *INNER))
    # The block's corners can touch a flat side of the robot between the outline points.
    for cx in (-INNER[0], INNER[0]):
        for cy in (-INNER[1], INNER[1]):
            dx, dy = cx - x, cy - y
            best = min(best, box_distance(
                c * dx + s * dy, c * dy - s * dx, HALF_LENGTH, HALF_WIDTH))
    return best


def flat_out(rng):
    side = rng.choice((-1, 1))
    direction = rng.choice((0.0, math.pi))
    speed = rng.choice((2.0, 2.0, 2.0, -2.0))
    # Start at the end of the straight that leaves the whole length ahead, also in reverse.
    x = -5.0 if (direction == 0.0) == (speed > 0) else 5.0
    pose = (x, side * 3.0 + rng.uniform(-0.3, 0.3), direction + rng.uniform(-0.15, 0.15))
    return 'flat out', pose, speed, 0.0, 7.5


def wild(rng):
    while True:
        pose = (rng.uniform(-5.7, 5.7), rng.uniform(-3.7, 3.7), rng.uniform(-math.pi, math.pi))
        if wall_clearance(*pose) > 0.15:
            speed = rng.uniform(0.5, 2.0) * rng.choice((1, 1, 1, -1))
            return 'wild', pose, speed, rng.uniform(-3.0, 3.0), 3.0


class TestNoCrash(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node('test_no_crash')
        self.scans = 0
        self.truth = None
        self.closest = math.inf
        self.top_speed = 0.0
        self.node.create_subscription(
            LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, 'ground_truth', self.on_truth, 50)
        topic = 'cmd_vel_request' if GATE == 'true' else 'cmd_vel'
        self.cmd = self.node.create_publisher(Twist, topic, 10)
        self.set_pose = self.node.create_client(SetEntityPose, '/world/track/set_pose')

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def on_scan(self, _):
        self.scans += 1

    def on_truth(self, message):
        q = message.pose.pose.orientation
        p = message.pose.pose.position
        heading = 2.0 * math.atan2(q.z, q.w)
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        self.truth = (p.x, p.y, heading, stamp)
        self.closest = min(self.closest, wall_clearance(p.x, p.y, heading))
        self.top_speed = max(self.top_speed, abs(message.twist.twist.linear.x))

    def drive(self, linear, angular, condition, timeout, what):
        message = Twist()
        message.linear.x, message.angular.z = linear, angular
        end = time.monotonic() + timeout
        next_message = 0.0
        while not condition():
            self.assertLess(time.monotonic(), end, f'timed out waiting for {what}')
            if time.monotonic() > next_message:
                self.cmd.publish(message)
                next_message = time.monotonic() + 0.05
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def wait(self, linear, angular, seconds):
        start = self.truth[3]
        self.drive(linear, angular, lambda: self.truth[3] - start > seconds,
                   20 + 5 * seconds, 'the simulation clock')

    def place(self, x, y, heading):
        request = SetEntityPose.Request()
        request.entity.name = 'rover'
        request.entity.type = request.entity.MODEL
        request.pose.position.x, request.pose.position.y = x, y
        request.pose.position.z = 0.005
        request.pose.orientation.z = math.sin(heading / 2)
        request.pose.orientation.w = math.cos(heading / 2)
        future = self.set_pose.call_async(request)
        self.drive(0.0, 0.0, future.done, 10, 'the robot to be placed')
        self.assertTrue(future.result().success)
        self.drive(0.0, 0.0, lambda: math.dist(self.truth[:2], (x, y)) < 0.05, 5,
                   'the robot to appear in place')
        seen = self.scans
        self.drive(0.0, 0.0, lambda: self.scans >= seen + 4, 10, 'fresh scans')

    def test_no_crash(self):
        self.drive(0.0, 0.0, lambda: self.scans and self.truth, 40, 'the simulation')
        self.assertTrue(self.set_pose.wait_for_service(10))
        rng = random.Random(SEED)
        crashes = 0
        idle = 0
        fastest = 0.0
        for run in range(RUNS):
            kind, pose, linear, angular, seconds = (flat_out if run % 2 == 0 else wild)(rng)
            self.wait(0.0, 0.0, 0.8)  # come to rest first
            self.place(*pose)
            self.closest, self.top_speed = math.inf, 0.0
            self.wait(linear, angular, seconds)
            crashed = self.closest <= 0.0
            crashes += crashed
            fastest = max(fastest, self.top_speed) if kind == 'flat out' else fastest
            idle += self.top_speed < 0.05
            print(f'RUN seed={SEED} {run:2d} {kind:8s} cmd={linear:+.2f}/{angular:+.2f} '
                  f'top={self.top_speed:.2f} m/s closest={self.closest * 100:.1f} cm '
                  f'{"CRASH" if crashed else "ok"}', flush=True)
        # A robot that never moves does not crash either, which would prove nothing.
        self.assertGreater(fastest, 1.9, 'no run reached full speed')
        self.assertLessEqual(idle, RUNS // 4, 'the robot hardly moved')
        self.assertEqual(crashes, 0, f'{crashes} of {RUNS} runs ended in a wall')

"""
Lets a driver race on a generated track and checks that it finishes without touching anything.

Environment: SEED (default 7), LAPS (default 1), DRIVER (default gap), SPEED (the driver's own),
PILLARS=false for the same track without pillars.
"""
from collections import deque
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
from racer_sim.judge import Judge
from racer_sim.track import generate
import rclpy

SEED = os.environ.get('SEED', '7')
LAPS = int(os.environ.get('LAPS', '1'))
DRIVER = os.environ.get('DRIVER', 'gap')
PILLARS = os.environ.get('PILLARS', 'true')
SLOWEST = 0.4  # m/s on average
STUCK = 10.0  # s without getting any further


def generate_test_description():
    launch_file = PathJoinSubstitution(
        [FindPackageShare('racer_sim'), 'launch', 'race.launch.py'])
    arguments = {'headless': 'true', 'seed': SEED, 'driver': DRIVER, 'pillars': PILLARS}
    if 'SPEED' in os.environ:
        arguments['max_speed'] = os.environ['SPEED']
    return LaunchDescription([
        # A Gazebo server left over from another test must not mix its clock into this one.
        SetEnvironmentVariable('GZ_PARTITION', f'laps_{os.getpid()}'),
        IncludeLaunchDescription(launch_file, launch_arguments=arguments.items()),
        ReadyToTest(),
    ])


class TestLaps(unittest.TestCase):

    def test_laps(self):
        track = generate(SEED, PILLARS == 'true')
        judge = Judge(track)
        request = [0.0]
        sent = [0.0]
        last_second = deque(maxlen=50)  # printed at a touch, to see how it came about
        checked, slowed = [0], [0]
        now = [0.0]
        reported = [0]
        furthest, moved = [0], [0.0]

        def on_truth(message):
            q, p = message.pose.pose.orientation, message.pose.pose.position
            now[0] = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            judge.update(p.x, p.y, 2 * math.atan2(q.z, q.w), now[0])
            speed = message.twist.twist.linear.x
            last_second.append(
                f'{now[0]:.2f} at {p.x:.2f} {p.y:.2f} v={speed:.2f} requested={request[0]:.2f} '
                f'sent={sent[0]:.2f} closest={judge.closest * 100:.1f} cm')
            if judge.touches > reported[0]:
                reported[0] = judge.touches
                print('TOUCH', *last_second, sep='\n', flush=True)
            if judge.progress > furthest[0] or not moved[0]:
                furthest[0], moved[0] = judge.progress, now[0]

        def on_command(message):
            sent[0] = message.linear.x
            if request[0] > 0:
                checked[0] += 1
                slowed[0] += message.linear.x < 0.9 * request[0]

        rclpy.init()
        node = rclpy.create_node('test_laps')
        node.create_subscription(Odometry, 'ground_truth', on_truth, 50)
        node.create_subscription(
            Twist, 'cmd_vel_request', lambda m: request.__setitem__(0, m.linear.x), 10)
        node.create_subscription(Twist, 'cmd_vel', on_command, 10)

        limit = 10 + LAPS * track.length / SLOWEST
        end = time.monotonic() + 40 + 2 * limit
        while (len(judge.lap_times) < LAPS and now[0] < limit and time.monotonic() < end
               and now[0] - moved[0] < STUCK):
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        rclpy.shutdown()

        laps = ' '.join(f'{t:.1f}' for t in judge.lap_times)
        speed = track.length / min(judge.lap_times, default=math.inf)
        print(f'RACE seed={SEED} driver={DRIVER} pillars={len(track.pillars)} '
              f'laps=[{laps}] s best={speed:.2f} m/s '
              f'touches={judge.touches} closest={judge.closest * 100:.1f} cm '
              f'gate={100 * slowed[0] / max(checked[0], 1):.1f}% '
              f'progress={judge.progress / len(track.centreline):.2f}', flush=True)
        self.assertEqual(len(judge.lap_times), LAPS, 'the driver did not finish')
        self.assertEqual(judge.touches, 0)

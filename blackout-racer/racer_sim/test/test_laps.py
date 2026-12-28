"""
Lets a driver race on a generated track and checks that it finishes without touching anything.

Environment: SEED (default 7), LAPS (default 1), DRIVER (default gap), SPEED (the driver's own),
PILLARS=false for the same track without pillars.
"""
import os
import unittest

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_testing.actions import ReadyToTest
from racer_sim.race import follow
from racer_sim.track import generate

SEED = os.environ.get('SEED', '7')
LAPS = int(os.environ.get('LAPS', '1'))
DRIVER = os.environ.get('DRIVER', 'gap')
PILLARS = os.environ.get('PILLARS', 'true')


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
        race = follow(track, LAPS)
        laps = ' '.join(f'{t:.1f}' for t in race.lap_times)
        print(f'RACE seed={SEED} driver={DRIVER} pillars={len(track.pillars)} '
              f'laps=[{laps}] s best={race.best_speed or 0:.2f} m/s '
              f'touches={race.touches} closest={race.closest * 100:.1f} cm '
              f'gate={100 * (race.gate_share or 0):.1f}% '
              f'progress={race.progress:.2f}', flush=True)
        self.assertEqual(len(race.lap_times), LAPS, 'the driver did not finish')
        self.assertEqual(race.touches, 0)

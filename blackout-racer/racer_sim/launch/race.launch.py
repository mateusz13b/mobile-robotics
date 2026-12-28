"""Starts the track with the robot; with windows unless headless:=true."""
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
    SetLaunchConfiguration)
from launch.conditions import IfCondition, LaunchConfigurationEquals, UnlessCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from racer_sim.track import write_track


def share(package, *path):
    return PathJoinSubstitution([FindPackageShare(package), *path])


def choose_track(context):
    """Set the start pose and, if there is a seed, generate a track and use it as the world."""
    seed = LaunchConfiguration('seed').perform(context)
    if not seed:
        return start_at(0, -3, 0)
    directory = tempfile.TemporaryDirectory(prefix='blackout_racer_')
    template = Path(get_package_share_directory('racer_sim'), 'worlds', 'first_track.sdf')
    track, path = write_track(
        seed, template, directory.name,
        pillars=IfCondition(LaunchConfiguration('pillars')).evaluate(context))
    return [
        SetLaunchConfiguration('world', str(path)),
        *start_at(*track.start),
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: directory.cleanup())),
    ]


def start_at(x, y, heading):
    return [SetLaunchConfiguration(name, str(value))
            for name, value in (('x', x), ('y', y), ('heading', heading))]


def generate_launch_description():
    headless = LaunchConfiguration('headless')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'world', default_value=share('racer_sim', 'worlds', 'first_track.sdf')),
        DeclareLaunchArgument(
            'seed', default_value='',
            description='Number of a random track to generate and use instead of the world'),
        DeclareLaunchArgument(
            'pillars', default_value='true',
            description='Whether pillars stand on the random track'),
        DeclareLaunchArgument(
            'gate', default_value='true', description='Whether the safety gate guards the robot'),
        DeclareLaunchArgument(
            'driver', default_value='keyboard', choices=['keyboard', 'wall', 'gap'],
            description='Who drives: wasd_teleop from another terminal or an autopilot'),
        DeclareLaunchArgument(
            'max_speed', default_value='3.0', description='Top speed of the autopilot in m/s'),
        OpaqueFunction(function=choose_track),
        IncludeLaunchDescription(
            share('ros_gz_sim', 'launch', 'gz_sim.launch.py'),
            launch_arguments={
                'gz_args': [
                    IfElseSubstitution(headless, '-s ', ''), '-r ', LaunchConfiguration('world')],
                'on_exit_shutdown': 'true',
            }.items()),
        IncludeLaunchDescription(share('rover_description', 'launch', 'description.launch.py')),
        Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-name', 'rover', '-topic', 'robot_description',
                       '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                       '-z', '0.02', '-Y', LaunchConfiguration('heading')]),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            parameters=[{'config_file': share('racer_sim', 'config', 'bridge.yaml'),
                         'use_sim_time': True}]),
        Node(
            package='racer_nodes', executable='safety_gate', output='screen',
            condition=IfCondition(LaunchConfiguration('gate')),
            parameters=[{'use_sim_time': True}]),
        *[Node(
            package='racer_nodes', executable=f'{driver}_follower', output='screen',
            condition=LaunchConfigurationEquals('driver', driver),
            parameters=[{
                'use_sim_time': True,
                'max_speed': ParameterValue(LaunchConfiguration('max_speed'), value_type=float),
            }]) for driver in ('wall', 'gap')],
        Node(
            package='rviz2', executable='rviz2', condition=UnlessCondition(headless),
            arguments=['-d', share('racer_sim', 'rviz', 'race.rviz')],
            parameters=[{'use_sim_time': True}]),
    ])

"""Starts a hospital with people and the courier; with a window unless headless:=true."""
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from courier_sim.hospital import write_hospital
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

DRIVERS = 'mppi', 'rpp', 'layer', 'caution', 'own'


def share(package, *path):
    return PathJoinSubstitution([FindPackageShare(package), *path])


def start_hospital(context):
    directory = tempfile.TemporaryDirectory(prefix='polite_courier_')
    template = Path(get_package_share_directory('courier_sim'), 'worlds', 'empty_floor.sdf')
    hospital, path = write_hospital(
        LaunchConfiguration('seed').perform(context), template, directory.name,
        rate=float(LaunchConfiguration('rate').perform(context)),
        # From above, in the window, a ceiling would hide everything.
        ceiling=LaunchConfiguration('headless').perform(context) == 'true')
    x, y, heading = map(str, hospital.start)
    return [
        IncludeLaunchDescription(
            share('rover_sim', 'launch', 'rover.launch.py'),
            launch_arguments={
                'world': str(path), 'x': x, 'y': y, 'heading': heading, 'courier': 'true',
                'camera': LaunchConfiguration('camera'),
                'headless': LaunchConfiguration('headless')}.items()),
        IncludeLaunchDescription(
            share('courier_sim', 'launch', 'navigation.launch.py'),
            launch_arguments={
                'map': str(path.with_suffix('.yaml')), 'x': x, 'y': y, 'heading': heading,
                'driver': LaunchConfiguration('driver')}.items()),
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: directory.cleanup())),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('seed', default_value='3', description='Number of the hospital'),
        DeclareLaunchArgument('driver', default_value='own', choices=DRIVERS),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('camera', default_value='false', description='What the robot sees'),
        DeclareLaunchArgument(
            'rate', default_value='1.0', description='Speed of the simulation, times real time'),
        OpaqueFunction(function=start_hospital),
        # Where the people really are, for the judge only.
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='people_bridge',
             parameters=[{'config_file': share('courier_sim', 'config', 'bridge.yaml'),
                          'use_sim_time': True}]),
        Node(package='ros_gz_image', executable='image_bridge', arguments=['camera'],
             condition=IfCondition(LaunchConfiguration('camera'))),
    ])

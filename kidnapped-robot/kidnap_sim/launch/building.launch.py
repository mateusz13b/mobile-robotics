"""Starts a generated building with the robot; with windows unless headless:=true."""
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from kidnap_sim.building import write_building
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def start_building(context):
    directory = tempfile.TemporaryDirectory(prefix='kidnapped_robot_')
    template = Path(get_package_share_directory('kidnap_sim'), 'worlds', 'empty_floor.sdf')
    building, path = write_building(
        LaunchConfiguration('seed').perform(context), template, directory.name,
        rate=float(LaunchConfiguration('rate').perform(context)))
    x, y, heading = building.start
    return [
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('rover_sim'), 'launch', 'rover.launch.py']),
            launch_arguments={
                'world': str(path), 'x': str(x), 'y': str(y), 'heading': str(heading),
                'headless': LaunchConfiguration('headless'),
                'ground_truth': LaunchConfiguration('ground_truth')}.items()),
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: directory.cleanup())),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('seed', default_value='3', description='Number of the building'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'rate', default_value='1.0', description='Speed of the simulation, times real time'),
        DeclareLaunchArgument(
            'ground_truth', default_value='true',
            description='Whether the true pose is sent, for judging runs only'),
        OpaqueFunction(function=start_building),
        # Carries the robot somewhere else without its wheels noticing.
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='kidnapper',
            arguments=['/world/building/set_pose@ros_gz_interfaces/srv/SetEntityPose']),
    ])

"""Starts the track with the robot; with windows unless headless:=true."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def share(package, *path):
    return PathJoinSubstitution([FindPackageShare(package), *path])


def generate_launch_description():
    headless = LaunchConfiguration('headless')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'world', default_value=share('racer_sim', 'worlds', 'first_track.sdf')),
        DeclareLaunchArgument(
            'gate', default_value='true', description='Whether the safety gate guards the robot'),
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
                       '-x', '0', '-y', '-3', '-z', '0.02']),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            parameters=[{'config_file': share('racer_sim', 'config', 'bridge.yaml'),
                         'use_sim_time': True}]),
        Node(
            package='racer_nodes', executable='safety_gate', output='screen',
            condition=IfCondition(LaunchConfiguration('gate')),
            parameters=[{'use_sim_time': True}]),
        Node(
            package='rviz2', executable='rviz2', condition=UnlessCondition(headless),
            arguments=['-d', share('racer_sim', 'rviz', 'race.rviz')],
            parameters=[{'use_sim_time': True}]),
    ])

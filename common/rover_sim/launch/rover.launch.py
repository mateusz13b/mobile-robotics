"""Starts Gazebo with a world and the robot in it, and connects the robot's topics to ROS."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def share(package, *path):
    return PathJoinSubstitution([FindPackageShare(package), *path])


def bridge(name, **options):
    return Node(
        package='ros_gz_bridge', executable='parameter_bridge', name=name,
        parameters=[{'config_file': share('rover_sim', 'config', f'{name}.yaml'),
                     'use_sim_time': True}], **options)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', description='Path of the SDF file'),
        DeclareLaunchArgument('x', default_value='0'),
        DeclareLaunchArgument('y', default_value='0'),
        DeclareLaunchArgument('heading', default_value='0'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'ground_truth', default_value='true',
            description='Whether the true pose is sent, for judging runs only'),
        IncludeLaunchDescription(
            share('ros_gz_sim', 'launch', 'gz_sim.launch.py'),
            launch_arguments={
                'gz_args': [
                    IfElseSubstitution(LaunchConfiguration('headless'), '-s ', ''),
                    '-r ', LaunchConfiguration('world')],
                'on_exit_shutdown': 'true',
            }.items()),
        DeclareLaunchArgument('courier', default_value='false'),
        DeclareLaunchArgument('camera', default_value='false'),
        IncludeLaunchDescription(
            share('rover_description', 'launch', 'description.launch.py'),
            launch_arguments={name: LaunchConfiguration(name)
                              for name in ('courier', 'camera')}.items()),
        Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-name', 'rover', '-topic', 'robot_description',
                       '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                       '-z', '0.02', '-Y', LaunchConfiguration('heading')]),
        bridge('bridge'),
        bridge('ground_truth', condition=IfCondition(LaunchConfiguration('ground_truth'))),
    ])

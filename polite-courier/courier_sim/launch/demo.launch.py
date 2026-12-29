"""The courier in a hospital, with its map, the people it has found and what its camera sees."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def share(*path):
    return PathJoinSubstitution([FindPackageShare('courier_sim'), *path])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('seed', default_value='3', description='Number of the hospital'),
        DeclareLaunchArgument('driver', default_value='own'),
        DeclareLaunchArgument(
            'headless', default_value='true', description='false opens the window of Gazebo too'),
        IncludeLaunchDescription(
            share('launch', 'hospital.launch.py'),
            launch_arguments={
                'camera': 'true',
                **{name: LaunchConfiguration(name)
                   for name in ('seed', 'driver', 'headless')}}.items()),
        Node(package='rviz2', executable='rviz2', arguments=['-d', share('rviz', 'demo.rviz')],
             parameters=[{'use_sim_time': True}]),
    ])

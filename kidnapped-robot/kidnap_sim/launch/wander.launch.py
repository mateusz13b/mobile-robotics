"""Lets the robot wander by lidar alone, guarded by the safety gate, wherever it is."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('speed', default_value='0.7', description='Top speed in m/s'),
        Node(package='racer_nodes', executable='safety_gate', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='racer_nodes', executable='gap_follower', output='screen',
             parameters=[{
                 'use_sim_time': True,
                 'max_speed': ParameterValue(LaunchConfiguration('speed'), value_type=float)}]),
    ])

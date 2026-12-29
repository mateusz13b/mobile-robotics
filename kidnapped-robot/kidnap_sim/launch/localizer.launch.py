"""Localizes with the particle filter of this project, told where it starts as AMCL is."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Path of the .yaml file'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        Node(package='nav2_map_server', executable='map_server', output='screen',
             parameters=[{'use_sim_time': True, 'yaml_filename': LaunchConfiguration('map')}]),
        Node(package='kidnap_nodes', executable='localizer', output='screen',
             parameters=[{
                 'use_sim_time': True, 'start_known': True,
                 **{name: ParameterValue(LaunchConfiguration(name), value_type=float)
                    for name in ('start_x', 'start_y')}}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['map_server']}]),
    ])

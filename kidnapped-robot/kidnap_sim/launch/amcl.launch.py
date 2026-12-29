"""Localizes with the AMCL of Nav2; its settings are those of nav2_bringup but for the arguments."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def number(name, kind=float):
    return ParameterValue(LaunchConfiguration(name), value_type=kind)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Path of the .yaml file'),
        DeclareLaunchArgument('alpha_slow', default_value='0.0'),
        DeclareLaunchArgument('alpha_fast', default_value='0.0'),
        DeclareLaunchArgument('max_particles', default_value='2000'),
        DeclareLaunchArgument('update_min_d', default_value='0.25'),
        DeclareLaunchArgument('update_min_a', default_value='0.2'),
        Node(package='nav2_map_server', executable='map_server', output='screen',
             parameters=[{'use_sim_time': True, 'yaml_filename': LaunchConfiguration('map')}]),
        Node(package='nav2_amcl', executable='amcl', output='screen',
             parameters=[
                 PathJoinSubstitution(
                     [FindPackageShare('nav2_bringup'), 'params', 'nav2_params.yaml']),
                 {'use_sim_time': True,
                  # The survey started where the robot starts, so this is the origin of the map.
                  'set_initial_pose': True,
                  'initial_pose.x': 0.0, 'initial_pose.y': 0.0, 'initial_pose.yaw': 0.0,
                  'max_particles': number('max_particles', int),
                  'update_min_d': number('update_min_d'),
                  'update_min_a': number('update_min_a'),
                  'recovery_alpha_slow': number('alpha_slow'),
                  'recovery_alpha_fast': number('alpha_fast')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['map_server', 'amcl']}]),
    ])

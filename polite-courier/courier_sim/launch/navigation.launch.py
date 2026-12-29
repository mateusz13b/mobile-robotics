"""Localizes the robot on a map and lets Nav2 drive it with the chosen driver."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def share(package, *path):
    return PathJoinSubstitution([FindPackageShare(package), *path])


def generate_launch_description():
    settings = [
        share('nav2_bringup', 'params', 'nav2_params.yaml'),
        share('courier_sim', 'config', 'nav2.yaml'),
        PathJoinSubstitution([FindPackageShare('courier_sim'), 'config',
                              [LaunchConfiguration('driver'), '.yaml']]),
        {'use_sim_time': True}]

    polite = PythonExpression(
        ["'", LaunchConfiguration('driver'), "' in ('layer', 'caution', 'own')"])
    trees = IfElseSubstitution(
        polite, share('courier_sim', 'config', 'replan_often.xml'),
        share('nav2_bt_navigator', 'behavior_trees',
              'navigate_to_pose_w_replanning_and_recovery.xml'))

    def server(package, executable, *remappings, **more):
        return Node(package=package, executable=executable, output='screen',
                    parameters=[*settings, more], remappings=remappings)

    return LaunchDescription([
        DeclareLaunchArgument('map', description='Path of the .yaml file'),
        DeclareLaunchArgument('driver', default_value='own'),
        *(DeclareLaunchArgument(name) for name in ('x', 'y', 'heading')),
        Node(package='nav2_map_server', executable='map_server', output='screen',
             parameters=[{'use_sim_time': True, 'yaml_filename': LaunchConfiguration('map')}]),
        # The particle filter of Kidnapped Robot, told where it starts.
        Node(package='kidnap_nodes', executable='localizer', output='screen',
             parameters=[{
                 'use_sim_time': True, 'start_known': True,
                 **{f'start_{name}': ParameterValue(LaunchConfiguration(name), value_type=float)
                    for name in ('x', 'y', 'heading')}}]),
        Node(package='courier_nav', executable='people_tracker', output='screen',
             parameters=[{'use_sim_time': True}], condition=IfCondition(polite)),
        server('nav2_controller', 'controller_server', ('cmd_vel', 'cmd_vel_nav')),
        server('nav2_planner', 'planner_server'),
        server('nav2_behaviors', 'behavior_server', ('cmd_vel', 'cmd_vel_nav')),
        server('nav2_bt_navigator', 'bt_navigator', default_nav_to_pose_bt_xml=trees),
        server('nav2_velocity_smoother', 'velocity_smoother', ('cmd_vel', 'cmd_vel_nav')),
        server('nav2_collision_monitor', 'collision_monitor'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': [
                 'map_server', 'controller_server', 'planner_server', 'behavior_server',
                 'velocity_smoother', 'collision_monitor', 'bt_navigator']}]),
    ])

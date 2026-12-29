"""Start the Python simulation, planner, command arbitration and RViz."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('cleaner_bringup')
    description = os.path.join(get_package_share_directory('cleaner_description'), 'urdf', 'cleaner.urdf')
    with open(description, encoding='utf-8') as model:
        urdf = model.read()
    arguments = [
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('seed', default_value='42'),
        DeclareLaunchArgument('autostart_mission', default_value='false'),
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'demo.yaml')),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'house.png')),
    ]
    params = [LaunchConfiguration('config'), {
        'map_path': LaunchConfiguration('map'),
        'seed': ParameterValue(LaunchConfiguration('seed'), value_type=int),
        'autostart_mission': ParameterValue(LaunchConfiguration('autostart_mission'), value_type=bool),
    }]
    nodes = [Node(package='cleaner_app', executable=executable, name=executable,
                  parameters=params, output='screen')
             for executable in ['world_node', 'robot_node', 'navigation_node', 'command_mux', 'mission_node']]
    nodes.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                      parameters=[{'robot_description': urdf}], output='screen'))
    nodes.append(Node(package='rviz2', executable='rviz2',
                      arguments=['-d', os.path.join(share, 'rviz', 'demo.rviz')],
                      condition=IfCondition(LaunchConfiguration('rviz')), output='screen'))
    return LaunchDescription(arguments + nodes)

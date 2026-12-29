"""Start a finite autonomous cleaning mission, with RViz by default."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('cleaner_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('seed', default_value='42'),
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'demo.yaml')),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'house.png')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'demo.launch.py')),
            launch_arguments={
                'rviz': LaunchConfiguration('rviz'),
                'seed': LaunchConfiguration('seed'),
                'config': LaunchConfiguration('config'),
                'map': LaunchConfiguration('map'),
                'autostart_mission': 'true',
            }.items()),
    ])

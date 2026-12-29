"""The robot wanders through a building and always tries to know where it is."""
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from kidnap_sim.building import write_building
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.conditions import UnlessCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include(name, **arguments):
    return IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('kidnap_sim'), 'launch', f'{name}.launch.py']),
        launch_arguments=arguments.items())


def localize(context):
    """Localize on the exact map of the building, whose frame is that of the world."""
    directory = tempfile.TemporaryDirectory(prefix='kidnapped_robot_map_')
    template = Path(get_package_share_directory('kidnap_sim'), 'worlds', 'empty_floor.sdf')
    building, path = write_building(
        LaunchConfiguration('seed').perform(context), template, directory.name)
    x, y, _ = building.start
    return [
        include('localizer', map=str(path.with_suffix('.yaml')), start_x=str(x), start_y=str(y)),
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: directory.cleanup()))]


def generate_launch_description():
    headless = LaunchConfiguration('headless')
    return LaunchDescription([
        DeclareLaunchArgument('seed', default_value='3', description='Number of the building'),
        DeclareLaunchArgument('headless', default_value='false'),
        include('building', seed=LaunchConfiguration('seed'), headless=headless),
        include('wander'),
        OpaqueFunction(function=localize),
        Node(package='rviz2', executable='rviz2', condition=UnlessCondition(headless),
             arguments=['-d', PathJoinSubstitution(
                 [FindPackageShare('kidnap_sim'), 'rviz', 'demo.rviz'])],
             parameters=[{'use_sim_time': True}]),
    ])

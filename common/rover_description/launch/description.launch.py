from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model = PathJoinSubstitution(
        [FindPackageShare('rover_description'), 'urdf', 'rover.urdf.xacro'])
    return LaunchDescription([
        DeclareLaunchArgument('courier', default_value='false', description='With a locker'),
        DeclareLaunchArgument('camera', default_value='false', description='Only on a courier'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'use_sim_time': True,
                'robot_description': ParameterValue(Command([
                    'xacro ', model, ' courier:=', LaunchConfiguration('courier'),
                    ' camera:=', LaunchConfiguration('camera')]), value_type=str),
            }],
        ),
    ])

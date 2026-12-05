"""O.R.A with MoveIt and mock hardware (no board needed).

ros2 launch ora_moveit_config demo.launch.py [rviz:=false]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ora_moveit_config'), 'launch', 'bringup.launch.py'])),
            launch_arguments={'use_mock_hardware': 'true',
                              'rviz': LaunchConfiguration('rviz')}.items()),
    ])

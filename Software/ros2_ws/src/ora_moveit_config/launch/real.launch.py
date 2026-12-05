"""O.R.A with MoveIt on the real STM driver board (arm_hardware/ArmSystem). Gripper is still mock.

Put the arm in the zero pose (straight up) first: ArmSystem sets the zero on activation.

ARM_PORT=/dev/ttyACM0 ros2 launch ora_moveit_config real.launch.py
ros2 launch ora_moveit_config real.launch.py port:=/dev/ttyACM1 rviz:=false
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value=os.environ.get('ARM_PORT', '/dev/ttyACM0')),
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ora_moveit_config'), 'launch', 'bringup.launch.py'])),
            launch_arguments={'use_mock_hardware': 'false',
                              'port': LaunchConfiguration('port'),
                              'rviz': LaunchConfiguration('rviz')}.items()),
    ])

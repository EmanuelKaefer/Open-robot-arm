import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('ora_description')
    xacro_file = os.path.join(pkg, 'urdf', 'ora.urdf.xacro')
    controllers = os.path.join(pkg, 'config', 'ros2_controllers.yaml')
    rviz_file = os.path.join(pkg, 'rviz', 'display.rviz')

    plugin = LaunchConfiguration('hardware_plugin')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_ros2_control:=true hardware_plugin:=', plugin]),
        value_type=str)

    def spawner(name):
        return Node(package='controller_manager', executable='spawner', arguments=[name])

    return LaunchDescription([
        DeclareLaunchArgument('hardware_plugin', default_value='mock_components/GenericSystem'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers], output='screen'),
        spawner('joint_state_broadcaster'),
        spawner('arm_controller'),
        spawner('gripper_controller'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file], output='screen'),
    ])

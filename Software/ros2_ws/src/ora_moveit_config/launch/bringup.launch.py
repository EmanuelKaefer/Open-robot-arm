"""O.R.A with MoveIt: robot_state_publisher, ros2_control, controllers, move_group, RViz.

Usually started through demo.launch.py (mock) or real.launch.py (STM board).
Arguments:
  use_mock_hardware  true/false (default true)
  port               serial port of the board (default: env ARM_PORT or /dev/ttyACM0)
  rviz               true/false (default true)
"""
import os

from launch import LaunchDescription, LaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (
    generate_move_group_launch,
    generate_moveit_rviz_launch,
    generate_rsp_launch,
    generate_spawn_controllers_launch,
)


def _bringup(context):
    use_mock = LaunchConfiguration('use_mock_hardware').perform(context)
    port = LaunchConfiguration('port').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context).lower() in ('1', 'true', 'yes')

    # Every part gets THIS moveit_config. generate_demo_launch() would include separate
    # rsp/move_group launch files that build their own config without the mappings (= always mock).
    moveit_config = (
        MoveItConfigsBuilder('ora', package_name='ora_moveit_config')
        .robot_description(mappings={'use_mock_hardware': use_mock, 'port': port})
        .to_moveit_configs()
    )

    def include(ld):
        return IncludeLaunchDescription(LaunchDescriptionSource(ld))

    actions = [
        include(generate_rsp_launch(moveit_config)),   # publishes /robot_description
        include(generate_move_group_launch(moveit_config)),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[str(moveit_config.package_path / 'config/ros2_controllers.yaml')],
            remappings=[('/controller_manager/robot_description', '/robot_description')],
            output='screen',
        ),
        include(generate_spawn_controllers_launch(moveit_config)),
    ]
    if rviz:
        actions.append(include(generate_moveit_rviz_launch(moveit_config)))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_mock_hardware', default_value='true'),
        DeclareLaunchArgument('port', default_value=os.environ.get('ARM_PORT', '/dev/ttyACM0')),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=_bringup),
    ])

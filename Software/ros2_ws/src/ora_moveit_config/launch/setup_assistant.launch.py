"""MoveIt Setup Assistant for this package.

Only use it to edit the SRDF (groups, poses, collision matrix). In the last step write ONLY
config/ora.srdf: the other files (ros2_control xacro, controllers, launch) are hand-written.
"""
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_setup_assistant_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder('ora', package_name='ora_moveit_config').to_moveit_configs()
    return generate_setup_assistant_launch(moveit_config)

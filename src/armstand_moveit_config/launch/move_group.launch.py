from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("armstand_moveit_config", package_name="armstand_moveit_config").to_moveit_configs()
    return generate_move_group_launch(moveit_config)

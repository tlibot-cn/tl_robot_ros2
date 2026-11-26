from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_moveit_rviz_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "tl_tcb605lvf", package_name="tl_tcb605lvf_config"
    ).to_moveit_configs()
    return generate_moveit_rviz_launch(moveit_config)

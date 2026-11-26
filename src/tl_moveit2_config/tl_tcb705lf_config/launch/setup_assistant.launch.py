from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_setup_assistant_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "tl_tcb705lf", package_name="tl_tcb705lf_config"
    ).to_moveit_configs()
    return generate_setup_assistant_launch(moveit_config)

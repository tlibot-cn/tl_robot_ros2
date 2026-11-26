from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_spawn_controllers_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "tl_tcb705lvf", package_name="tl_tcb705lvf_config"
    ).to_moveit_configs()
    return generate_spawn_controllers_launch(moveit_config)

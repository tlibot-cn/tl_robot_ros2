import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    arm_type = LaunchConfiguration("arm_type").perform(context)

    pkg_share = get_package_share_directory("tl_driver")

    configs = {
        # 605 系列（6 轴）
        "tcb605": {"config": os.path.join(pkg_share, "config", "tl_tcb605_config.yaml")},
        "tcb605f": {"config": os.path.join(pkg_share, "config", "tl_tcb605f_config.yaml")},
        "tcb605l": {"config": os.path.join(pkg_share, "config", "tl_tcb605l_config.yaml")},
        "tcb605lf": {"config": os.path.join(pkg_share, "config", "tl_tcb605lf_config.yaml")},
        "tcb605lv": {"config": os.path.join(pkg_share, "config", "tl_tcb605lv_config.yaml")},
        "tcb605lvf": {"config": os.path.join(pkg_share, "config", "tl_tcb605lvf_config.yaml")},
        "tcb605v": {"config": os.path.join(pkg_share, "config", "tl_tcb605v_config.yaml")},
        "tcb605vf": {"config": os.path.join(pkg_share, "config", "tl_tcb605vf_config.yaml")},
        # 610 系列（6 轴）
        "tcb610": {"config": os.path.join(pkg_share, "config", "tl_tcb610_config.yaml")},
        "tcb610f": {"config": os.path.join(pkg_share, "config", "tl_tcb610f_config.yaml")},
        "tcb610v": {"config": os.path.join(pkg_share, "config", "tl_tcb610v_config.yaml")},
        "tcb610vf": {"config": os.path.join(pkg_share, "config", "tl_tcb610vf_config.yaml")},
        # 705 系列（7 轴）
        "tcb705": {"config": os.path.join(pkg_share, "config", "tl_tcb705_config.yaml")},
        "tcb705f": {"config": os.path.join(pkg_share, "config", "tl_tcb705f_config.yaml")},
        "tcb705l": {"config": os.path.join(pkg_share, "config", "tl_tcb705l_config.yaml")},
        "tcb705lf": {"config": os.path.join(pkg_share, "config", "tl_tcb705lf_config.yaml")},
        "tcb705lv": {"config": os.path.join(pkg_share, "config", "tl_tcb705lv_config.yaml")},
        "tcb705lvf": {"config": os.path.join(pkg_share, "config", "tl_tcb705lvf_config.yaml")},
        "tcb705v": {"config": os.path.join(pkg_share, "config", "tl_tcb705v_config.yaml")},
        "tcb705vf": {"config": os.path.join(pkg_share, "config", "tl_tcb705vf_config.yaml")},
        # 710 系列（7 轴）
        "tcb710": {"config": os.path.join(pkg_share, "config", "tl_tcb710_config.yaml")},
        "tcb710f": {"config": os.path.join(pkg_share, "config", "tl_tcb710f_config.yaml")},
        "tcb710v": {"config": os.path.join(pkg_share, "config", "tl_tcb710v_config.yaml")},
        "tcb710vf": {"config": os.path.join(pkg_share, "config", "tl_tcb710vf_config.yaml")},
    }

    if arm_type not in configs:
        raise RuntimeError(
            f"Unsupported arm_type: {arm_type}. " f"Supported arm_type: {list(configs.keys())}"
        )

    config_path = configs[arm_type]["config"]

    if not os.path.exists(config_path):
        raise FileNotFoundError(f"Config file not found: {config_path}")

    tl_driver_node = Node(
        package="tl_driver",
        executable="tl_driver",
        name="tl_driver",
        output="screen",
        parameters=[config_path, {"arm_ip": LaunchConfiguration("arm_ip")}],
    )

    return [tl_driver_node]


def generate_launch_description():
    declare_arm_type = DeclareLaunchArgument(
        "arm_type",
        default_value="tcb605",
        description="Arm type",
        choices=[
            "tcb605",
            "tcb605f",
            "tcb605l",
            "tcb605lf",
            "tcb605lv",
            "tcb605lvf",
            "tcb605v",
            "tcb605vf",
            "tcb610",
            "tcb610f",
            "tcb610v",
            "tcb610vf",
            "tcb705",
            "tcb705f",
            "tcb705l",
            "tcb705lf",
            "tcb705lv",
            "tcb705lvf",
            "tcb705v",
            "tcb705vf",
            "tcb710",
            "tcb710f",
            "tcb710v",
            "tcb710vf",
        ],
    )

    declare_arm_ip = DeclareLaunchArgument(
        "arm_ip",
        default_value="192.168.1.13",
        description="机械臂控制器IP，可覆盖config中的默认值",
    )

    return LaunchDescription(
        [declare_arm_type, declare_arm_ip, OpaqueFunction(function=launch_setup)]
    )

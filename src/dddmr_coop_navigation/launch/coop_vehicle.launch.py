import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def read_board_identity(identity_file=None):
    path = Path(
        identity_file
        or os.environ.get("ROBOT_IDENTITY_FILE")
        or (Path.home() / ".config/robot_identity")
    )
    if not path.is_file():
        return ""
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("ROBOT_ID="):
            return line.split("=", 1)[1].strip().strip("\"'")
    return ""


def resolve_vehicle_launch(context):
    board_locked = read_board_identity()
    env_robot = os.environ.get("ROBOT_ID", "").strip()
    requested = context.launch_configurations.get("robot", "").strip()
    allow_override = (
        context.launch_configurations.get("allow_robot_override", "false").lower() == "true"
    )

    robot = requested or board_locked or env_robot
    if robot not in ("diff_drive", "ackermann"):
        raise ValueError(
            "robot must be 'diff_drive' or 'ackermann' "
            "(set ROBOT_ID or ~/.config/robot_identity, or pass robot:=...)"
        )
    if board_locked and robot != board_locked and not allow_override:
        raise ValueError(
            f"This board is locked to robot={board_locked!r} via ~/.config/robot_identity; "
            f"refusing to launch {robot!r} (pass allow_robot_override:=true to override)"
        )

    explicit_config = context.launch_configurations.get("config", "").strip()
    if explicit_config:
        config_path = Path(explicit_config)
    else:
        share_dir = Path(get_package_share_directory("dddmr_coop_navigation"))
        candidate = share_dir / "config" / f"vehicle_{robot}.yaml"
        config_path = candidate if candidate.is_file() else (share_dir / "config" / "vehicle.yaml")

    clock = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    return [
        Node(
            package="dddmr_coop_navigation",
            executable="motion_guard",
            namespace=robot,
            parameters=[str(config_path), {"robot": robot, "use_sim_time": clock}],
            output="screen",
        ),
        Node(
            package="dddmr_coop_navigation",
            executable="process_agent",
            namespace=robot,
            parameters=[str(config_path), {"robot": robot, "use_sim_time": clock}],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="", choices=["", "diff_drive", "ackermann"]),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("config", default_value=""),
        DeclareLaunchArgument("allow_robot_override", default_value="false", choices=["false", "true"]),
        OpaqueFunction(function=resolve_vehicle_launch),
    ])

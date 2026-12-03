from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot = LaunchConfiguration("robot")
    clock = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    config = LaunchConfiguration("config")
    return LaunchDescription([
        DeclareLaunchArgument("robot", choices=["diff_drive", "ackermann"]),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("config", default_value=PathJoinSubstitution([
            FindPackageShare("dddmr_coop_navigation"), "config", "vehicle.yaml"])),
        Node(package="dddmr_coop_navigation", executable="motion_guard", namespace=robot,
             parameters=[config, {"robot": robot, "use_sim_time": clock}], output="screen"),
        Node(package="dddmr_coop_navigation", executable="process_agent", namespace=robot,
             parameters=[config, {"robot": robot, "use_sim_time": clock}], output="screen"),
    ])

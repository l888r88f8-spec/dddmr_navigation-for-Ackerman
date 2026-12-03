from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    clock = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(package="dddmr_coop_navigation", executable="coop_mission_coordinator",
             parameters=[{"use_sim_time": clock}], output="screen"),
        Node(package="dddmr_coop_navigation", executable="peer_obstacle_bridge",
             parameters=[{"use_sim_time": clock}], output="screen"),
    ])

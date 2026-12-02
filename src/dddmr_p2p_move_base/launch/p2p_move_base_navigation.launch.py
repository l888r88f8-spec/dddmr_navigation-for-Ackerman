import os
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler,
    SetEnvironmentVariable, SetLaunchConfiguration,
)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def configure_vehicle(context, config_path):
    robot = LaunchConfiguration('robot').perform(context)
    if robot == 'configured':
        return []

    settings = yaml.safe_load(Path(config_path.perform(context)).read_text(encoding='utf-8'))
    settings['/**']['ros__parameters'].update({
        'robot_base_frame': f'{robot}/base_link',
        'sensor_frame': f'{robot}/lidar_link',
        'odom_topic': f'/{robot}/odom',
        'cmd_vel_topic': f'/{robot}/cmd_vel',
    })
    directory = tempfile.TemporaryDirectory(prefix='dddmr_navigation_')
    rewritten_config = Path(directory.name) / 'navigation.yaml'
    rewritten_config.write_text(yaml.safe_dump(settings), encoding='utf-8')

    def remove_config(_context):
        directory.cleanup()

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=remove_config)])),
        SetLaunchConfiguration('active_navigation_config', str(rewritten_config)),
    ]


def generate_launch_description():
    p2p_share_dir = get_package_share_directory('p2p_move_base')
    mcl_share_dir = get_package_share_directory('mcl_3dl')

    use_sim = LaunchConfiguration('use_sim')
    rviz_config = LaunchConfiguration('rviz_config')
    use_rviz = LaunchConfiguration('use_rviz')
    global_planner_prefix = LaunchConfiguration('global_planner_prefix')
    map_path = LaunchConfiguration('map_path')

    pcl_publisher_config = os.path.join(
        mcl_share_dir,
        'config',
        'pcl_publisher.yaml',
    )
    default_rviz_config = os.path.join(
        p2p_share_dir,
        'rviz',
        'p2p_move_base_navigation.rviz',
    )
    default_localization_config = PathJoinSubstitution([
        p2p_share_dir,
        'config',
        PythonExpression([
            "'p2p_move_base_grid_localization.yaml' if '",
            LaunchConfiguration('planner'),
            "' == 'grid' else 'p2p_move_base_localization.yaml'",
        ]),
    ])
    active_localization_config = LaunchConfiguration(
        'active_navigation_config', default=default_localization_config)

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot',
            default_value='configured',
            choices=('configured', 'diff_drive', 'ackermann'),
            description='Select vehicle TF frames and chassis topics, or keep YAML values.',
        ),
        DeclareLaunchArgument(
            'planner',
            default_value='grid',
            choices=('original', 'grid'),
            description=(
                'Global planner to start: original (global_planner) or grid '
                '(grid_global_planner). Exactly one is started.'
            ),
        ),
        DeclareLaunchArgument(
            "use_sim",
            default_value=os.environ.get("USE_SIM_TIME") or "false",
            description=(
                "Use simulation clock if true. Defaults to USE_SIM_TIME from the "
                "launch process environment, or false when unset; an explicit "
                "use_sim:=... overrides it."
            ),
        ),
        DeclareLaunchArgument(
            "map_path",
            default_value="/home/robot/map/hesai_sim2",
            description="Directory containing GlobalMap.pcd and GroundMap.pcd.",
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz_config,
            description='Path to the RViz configuration file.',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Start RViz.',
        ),
        DeclareLaunchArgument(
            'global_planner_prefix',
            default_value='',
            description='Optional command prefix for the selected planner, e.g. gdb.',
        ),
        SetEnvironmentVariable('RCUTILS_COLORIZED_OUTPUT', '1'),
        OpaqueFunction(function=configure_vehicle, args=[default_localization_config]),
        Node(
            package='mcl_3dl',
            executable='pcl_publisher',
            output='screen',
            respawn=False,
            emulate_tty=True,
            condition=LaunchConfigurationEquals('planner', 'original'),
            parameters=[
                pcl_publisher_config,
                active_localization_config,
                {
                    'map_dir': PathJoinSubstitution([map_path, 'GroundMap.pcd']),
                    'ground_dir': PathJoinSubstitution([map_path, 'GroundMap.pcd']),
                    'use_sim_time': use_sim,
                },
            ],
        ),
        Node(
            package='mcl_3dl',
            executable='pcl_publisher',
            output='screen',
            respawn=False,
            emulate_tty=True,
            condition=LaunchConfigurationEquals('planner', 'grid'),
            parameters=[
                pcl_publisher_config,
                active_localization_config,
                {
                    'map_dir': PathJoinSubstitution([map_path, 'GlobalMap.pcd']),
                    'ground_dir': PathJoinSubstitution([map_path, 'GroundMap.pcd']),
                    'ground_down_sample': 0.2,
                    'use_sim_time': use_sim,
                },
            ],
        ),
        Node(
            package='global_planner',
            executable='global_planner_node',
            output='screen',
            respawn=False,
            emulate_tty=True,
            prefix=global_planner_prefix,
            condition=LaunchConfigurationEquals('planner', 'original'),
            parameters=[active_localization_config, {'use_sim_time': use_sim}],
        ),
        Node(
            package='grid_global_planner',
            executable='grid_global_planner_perception_node',
            output='screen',
            respawn=False,
            emulate_tty=True,
            prefix=global_planner_prefix,
            condition=LaunchConfigurationEquals('planner', 'grid'),
            remappings=[('/grid_global_planner/path', '/global_path')],
            parameters=[active_localization_config, {'use_sim_time': use_sim}],
        ),
        Node(
            package='p2p_move_base',
            executable='p2p_move_base_node',
            output='screen',
            respawn=False,
            emulate_tty=True,
            parameters=[active_localization_config, {'use_sim_time': use_sim}],
        ),
        Node(
            package='p2p_move_base',
            executable='clicked2goal.py',
            output='screen',
            respawn=False,
            emulate_tty=True,
            parameters=[
                {'use_sim_time': use_sim},
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            emulate_tty=True,
            condition=IfCondition(use_rviz),
            parameters=[
                {'use_sim_time': use_sim},
            ],
        ),
    ])

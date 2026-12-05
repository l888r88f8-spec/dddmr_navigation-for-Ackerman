import os
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler,
    SetEnvironmentVariable, SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _merge_nested_dict(target, overrides):
    for parameter, value in overrides.items():
        if isinstance(value, dict):
            _merge_nested_dict(target.setdefault(parameter, {}), value)
        else:
            target[parameter] = value


def configure_vehicle(context, config_path):
    robot = LaunchConfiguration('robot').perform(context)
    cooperative = LaunchConfiguration('cooperative').perform(context) == 'true'
    cmd_vel_topic = f'/{robot}/coop/cmd_vel_nav' if cooperative else f'/{robot}/cmd_vel'
    settings = yaml.safe_load(Path(config_path).read_text(encoding='utf-8'))
    settings['/**']['ros__parameters'].update({
        'robot_base_frame': f'{robot}/mapping_base_link',
        'sensor_frame': f'{robot}/mapping_lidar_link',
        'input_cloud_topic': '/pgo/current_lidar',
        'odom_topic': f'/{robot}/odom',
        'cmd_vel_topic': cmd_vel_topic,
    })
    profiles_path = Path(config_path).with_name('mppi_vehicle_profiles.yaml')
    profile = yaml.safe_load(profiles_path.read_text(encoding='utf-8'))[robot]
    if profile.get('cuboid'):
        _merge_nested_dict(
            settings['/**']['ros__parameters'].setdefault('cuboid', {}),
            profile['cuboid'],
        )
    mppi_profile = profile['mppi']
    mppi = settings['local_planner']['ros__parameters']['mppi']
    for overrides in (mppi_profile['common'], mppi_profile.get('exploration', {})):
        _merge_nested_dict(mppi, overrides)

    directory = tempfile.TemporaryDirectory(prefix='dddmr_exploration_')
    rewritten_config = Path(directory.name) / 'exploration.yaml'
    rewritten_config.write_text(yaml.safe_dump(settings), encoding='utf-8')

    def remove_config(_context):
        directory.cleanup()

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=remove_config)])),
        SetLaunchConfiguration('active_exploration_config', str(rewritten_config)),
        SetLaunchConfiguration('active_exploration_cmd_vel', cmd_vel_topic),
    ]


def generate_launch_description():
    p2p_share_dir = get_package_share_directory('p2p_move_base')

    use_sim = LaunchConfiguration('use_sim')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    robot = LaunchConfiguration('robot')
    mapping_base = ParameterValue([robot, '/mapping_base_link'], value_type=str)
    mapping_lidar = ParameterValue([robot, '/mapping_lidar_link'], value_type=str)
    base_odometry = '/pgo/base_odom'
    registered_scan = '/pgo/current_lidar'

    exploration_config = os.path.join(
        p2p_share_dir,
        'config',
        'p2p_move_base_exploration.yaml',
    )
    terrain_analysis_config = os.path.join(
        p2p_share_dir,
        'config',
        'terrain_analysis.yaml',
    )
    tare_config = os.path.join(
        p2p_share_dir,
        'config',
        'tare_exploration.yaml',
    )
    default_rviz_config = os.path.join(
        p2p_share_dir,
        'rviz',
        'p2p_move_base_exploration.rviz',
    )
    active_exploration_config = LaunchConfiguration(
        'active_exploration_config', default=exploration_config)
    active_exploration_cmd_vel = LaunchConfiguration(
        'active_exploration_cmd_vel', default='/diff_drive/cmd_vel')

    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='diff_drive',
                              choices=('diff_drive', 'ackermann')),
        DeclareLaunchArgument(
            'cooperative',
            default_value='false',
            choices=('false', 'true'),
            description='Route cmd_vel through /{robot}/coop/cmd_vel_nav for motion_guard arbitration.',
        ),
        DeclareLaunchArgument(
            'use_sim',
            default_value=os.environ.get('USE_SIM_TIME') or 'false',
            description=(
                'Use simulation clock if true. Defaults to USE_SIM_TIME from the '
                'launch process environment, or false when unset.'
            ),
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Start RViz2.',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz_config,
            description='Path to the RViz configuration file.',
        ),
        SetEnvironmentVariable('RCUTILS_COLORIZED_OUTPUT', '1'),
        OpaqueFunction(function=configure_vehicle, args=[exploration_config]),

        # 1. 近场 3D 地形与坡道可通行性分析 (/terrain_map)
        Node(
            package='terrain_analysis',
            executable='terrainAnalysis',
            name='terrainAnalysis',
            output='screen',
            respawn=False,
            remappings=[
                ('/state_estimation', base_odometry),
                ('/registered_scan', registered_scan),
            ],
            parameters=[terrain_analysis_config, {'use_sim_time': use_sim}],
        ),

        # 2. 扩展范围地形分析 (/terrain_map_ext)
        Node(
            package='terrain_analysis_ext',
            executable='terrainAnalysisExt',
            name='terrainAnalysisExt',
            output='screen',
            respawn=False,
            remappings=[
                ('/state_estimation', base_odometry),
                ('/registered_scan', registered_scan),
            ],
            parameters=[{
                'use_sim_time': use_sim,
                'scanVoxelSize': 0.15,
                'decayTime': 10.0,
                'noDecayDis': 0.0,
                'clearingDis': 30.0,
                'useSorting': False,
                'quantileZ': 0.1,
                'vehicleHeight': 0.9,
                'voxelPointUpdateThre': 100,
                'voxelTimeUpdateThre': 2.0,
                'lowerBoundZ': -2.5,
                'upperBoundZ': 1.0,
                'disRatioZ': 0.1,
                'checkTerrainConn': False,
                'terrainConnThre': 0.5,
                'terrainUnderVehicle': -0.75,
                'ceilingFilteringThre': 2.0,
                'localTerrainMapRadius': 4.0,
            }],
        ),

        # 3. TARE 分层 3D 自主探索选点器
        Node(
            package='tare_planner',
            executable='tare_planner_node',
            name='tare_planner_node',
            output='screen',
            respawn=False,
            parameters=[tare_config, {
                'use_sim_time': use_sim,
                'sub_state_estimation_topic_': base_odometry,
                'sub_registered_scan_topic_': registered_scan,
            }],
        ),

        # 4. 探索桥接节点：提供轻量 /get_plan，并将 /way_point 转发给 /p2p_move_base
        Node(
            package='p2p_move_base',
            executable='tare_to_p2p_bridge.py',
            name='tare_to_p2p_bridge',
            output='screen',
            respawn=False,
            emulate_tty=True,
            parameters=[{
                'use_sim_time': use_sim,
                'global_frame': 'map',
                'robot_base_frame': mapping_base,
                'way_point_topic': '/way_point',
                'local_path_topic': '/local_path',
                'odom_topic': base_odometry,
                'exploration_finish_topic': '/exploration_finish',
                'route_action_name': 'get_plan',
                'p2p_action_name': 'p2p_move_base',
                'min_goal_change_m': 0.6,
                'min_goal_interval_sec': 1.0,
            }],
        ),

        # 6. p2p_move_base 导航与 CUDA MPPI 局部控制（按 robot 切换车型配置）
        Node(
            package='p2p_move_base',
            executable='p2p_move_base_node',
            output='screen',
            respawn=False,
            emulate_tty=True,
            parameters=[active_exploration_config, {
                'use_sim_time': use_sim,
                'robot_base_frame': mapping_base,
                'sensor_frame': mapping_lidar,
                'input_cloud_topic': registered_scan,
                'odom_topic': ParameterValue(['/', robot, '/odom'], value_type=str),
                'cmd_vel_topic': ParameterValue(active_exploration_cmd_vel, value_type=str),
            }],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            emulate_tty=True,
            condition=IfCondition(use_rviz),
            parameters=[{'use_sim_time': use_sim}],
        ),
    ])

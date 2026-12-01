import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    p2p_share_dir = get_package_share_directory('p2p_move_base')

    use_sim = LaunchConfiguration('use_sim')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')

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

    return LaunchDescription([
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

        # 1. 近场 3D 地形与坡道可通行性分析 (/terrain_map)
        Node(
            package='terrain_analysis',
            executable='terrainAnalysis',
            name='terrainAnalysis',
            output='screen',
            respawn=False,
            remappings=[
                ('/state_estimation', '/lio_sam/mapping/odometry'),
                ('/registered_scan', '/lio_sam/mapping/cloud_registered_raw'),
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
                ('/state_estimation', '/lio_sam/mapping/odometry'),
                ('/registered_scan', '/lio_sam/mapping/cloud_registered_raw'),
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
            parameters=[tare_config, {'use_sim_time': use_sim}],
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
                'robot_base_frame': 'base_link',
                'way_point_topic': '/way_point',
                'local_path_topic': '/local_path',
                'odom_topic': '/lio_sam/mapping/odometry',
                'exploration_finish_topic': '/exploration_finish',
                'route_action_name': 'get_plan',
                'p2p_action_name': 'p2p_move_base',
                'min_goal_change_m': 0.6,
                'min_goal_interval_sec': 1.0,
            }],
        ),

        # 6. p2p_move_base 导航与 Ackermann CUDA MPPI 局部控制
        Node(
            package='p2p_move_base',
            executable='p2p_move_base_node',
            output='screen',
            respawn=False,
            emulate_tty=True,
            parameters=[exploration_config, {'use_sim_time': use_sim}],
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

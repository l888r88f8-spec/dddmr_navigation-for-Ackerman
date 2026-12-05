import os
import re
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


_NAMESPACE_SEGMENT_RE = re.compile(r'^[A-Za-z_][A-Za-z0-9_]*$')


def normalize_namespace(raw):
    stripped = (raw or '').strip('/')
    if not stripped:
        if raw:
            raise ValueError(
                f"Invalid robot namespace {raw!r}: expected empty or a single ROS name segment "
                "such as 'diff_drive' or 'ackermann'."
            )
        return ''
    if not _NAMESPACE_SEGMENT_RE.fullmatch(stripped):
        raise ValueError(
            f"Invalid robot namespace {raw!r}: expected a single ROS name segment "
            "such as 'diff_drive' or 'ackermann'."
        )
    return stripped


def _merge_nested_dict(target, overrides):
    for parameter, value in overrides.items():
        if isinstance(value, dict):
            _merge_nested_dict(target.setdefault(parameter, {}), value)
        else:
            target[parameter] = value


def configure_vehicle(context, config_path, pcl_config_path=None):
    ns = normalize_namespace(context.launch_configurations.get('namespace', ''))
    robot = context.launch_configurations.get('robot', 'configured')
    vehicle_names = ('diff_drive', 'ackermann')
    cooperative = context.launch_configurations.get('cooperative', 'false') == 'true'
    if cooperative and ns not in vehicle_names:
        raise ValueError('Cooperative navigation requires a vehicle namespace.')
    if ns in vehicle_names:
        if robot not in ('configured', ns):
            raise ValueError(f'Robot {robot!r} does not match namespace {ns!r}.')
        robot = ns
    raw_route_backend = context.launch_configurations.get('raw_route_backend', 'auto')
    if robot == 'configured' and raw_route_backend == 'auto' and ns == '':
        return []

    settings = yaml.safe_load(Path(config_path.perform(context)).read_text(encoding='utf-8'))
    planner = LaunchConfiguration('planner').perform(context)
    if cooperative and planner != 'grid':
        raise ValueError('Cooperative navigation requires the grid planner.')
    global_section = 'grid_global_planner' if planner == 'grid' else 'global_planner'

    if robot != 'configured':
        settings['/**']['ros__parameters'].update({
            'robot_base_frame': f'{robot}/base_link',
            'sensor_frame': f'{robot}/lidar_link',
            'odom_topic': f'/{robot}/odom',
            'cmd_vel_topic': f'/{robot}/cmd_vel',
        })
        profiles_path = Path(config_path.perform(context)).with_name('mppi_vehicle_profiles.yaml')
        profile = yaml.safe_load(profiles_path.read_text(encoding='utf-8'))[robot]

        if profile.get('cuboid'):
            _merge_nested_dict(
                settings['/**']['ros__parameters'].setdefault('cuboid', {}),
                profile['cuboid'],
            )
        if profile.get('perception_3d_global') and 'perception_3d_global' in settings:
            _merge_nested_dict(
                settings['perception_3d_global']['ros__parameters'],
                profile['perception_3d_global'],
            )
        if planner == 'grid' and profile.get('grid_global_planner'):
            _merge_nested_dict(
                settings[global_section]['ros__parameters'],
                profile['grid_global_planner'],
            )

        global_overrides = profile.get('global_planner', {})
        if global_overrides:
            _merge_nested_dict(settings[global_section]['ros__parameters'], global_overrides)

        if profile.get('local_planner'):
            _merge_nested_dict(
                settings['local_planner']['ros__parameters'],
                profile['local_planner'],
            )

        mppi_profile = profile['mppi']
        mppi = settings['local_planner']['ros__parameters']['mppi']
        for overrides in (mppi_profile['common'], mppi_profile.get(planner, {})):
            _merge_nested_dict(mppi, overrides)

    if raw_route_backend != 'auto':
        settings[global_section]['ros__parameters']['raw_route_backend'] = raw_route_backend

    if ns:
        settings['/**']['ros__parameters'].update({
            'input_cloud_topic': f'/{ns}/localization/current_lidar',
            'preprocessed_cloud_topic': f'/{ns}/local_grid/obstacle_cloud',
            'local_grid_ground_topic': f'/{ns}/local_grid/ground_cloud',
            'external_obstacle_cloud_topic': f'/{ns}/coop/external_obstacles',
            'map_topic': 'mapcloud',
            'ground_topic': 'mapground',
        })
        if cooperative:
            settings['/**']['ros__parameters'].update({
                'cmd_vel_topic': f'/{ns}/coop/cmd_vel_nav',
                'recovery_cmd_vel_topic': f'/{ns}/coop/cmd_vel_nav',
                'mppi_safety_scale_topic': f'/{ns}/coop/mppi_safety_scale',
            })
            settings['p2p_move_base']['ros__parameters']['use_twist_stamped'] = False
        if pcl_config_path is not None and Path(pcl_config_path).is_file():
            pcl_settings = yaml.safe_load(Path(pcl_config_path).read_text(encoding='utf-8')) or {}
            pcl_params = pcl_settings.get('pcl_publisher', {}).get('ros__parameters', {})
            target_pcl = settings.setdefault('pcl_publisher', {'ros__parameters': {}})
            _merge_nested_dict(target_pcl.setdefault('ros__parameters', {}), pcl_params)

        scoped = {}
        for key, value in settings.items():
            if key == '/**':
                scoped[key] = value
            else:
                scoped[f'/{ns}/{key.lstrip("/")}'] = value
        settings = scoped

    directory = tempfile.TemporaryDirectory(prefix='dddmr_navigation_')
    rewritten_config = Path(directory.name) / 'navigation.yaml'
    rewritten_config.write_text(yaml.safe_dump(settings), encoding='utf-8')

    def remove_config(_context):
        directory.cleanup()

    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=remove_config)])),
        SetLaunchConfiguration('active_navigation_config', str(rewritten_config)),
    ]
    if ns:
        actions.append(SetLaunchConfiguration('active_namespace', ns))
    return actions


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
    active_namespace = LaunchConfiguration(
        'active_namespace',
        default=LaunchConfiguration('namespace', default=''),
    )

    return LaunchDescription([
        DeclareLaunchArgument('cooperative', default_value='false', choices=['false', 'true'],
                              description='Route motion through the vehicle motion guard.'),
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description=(
                'Optional single-segment robot namespace (e.g. diff_drive or ackermann); '
                'a vehicle namespace selects its matching vehicle profile; empty preserves '
                'the root namespace.'
            ),
        ),
        DeclareLaunchArgument(
            'robot',
            default_value='configured',
            choices=('configured', 'diff_drive', 'ackermann'),
            description=(
                'Select vehicle TF frames, chassis topics, global search backend '
                'and MPPI parameters, or keep YAML values.'
            ),
        ),
        DeclareLaunchArgument(
            'raw_route_backend',
            default_value='auto',
            choices=('auto', 'graph_a_star', 'hybrid_a_star'),
            description=(
                'Global search backend override: auto uses the vehicle profile '
                '(ackermann->hybrid_a_star, diff_drive->graph_a_star) or YAML default.'
            ),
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
        OpaqueFunction(
            function=configure_vehicle,
            args=[default_localization_config, pcl_publisher_config],
        ),
        Node(
            package='mcl_3dl',
            executable='pcl_publisher',
            namespace=active_namespace,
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
            namespace=active_namespace,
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
            namespace=active_namespace,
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
            namespace=active_namespace,
            output='screen',
            respawn=False,
            emulate_tty=True,
            prefix=global_planner_prefix,
            condition=LaunchConfigurationEquals('planner', 'grid'),
            remappings=[(
                PythonExpression([
                    "'grid_global_planner/path' if '", active_namespace,
                    "' else '/grid_global_planner/path'",
                ]),
                PythonExpression([
                    "'global_path' if '", active_namespace, "' else '/global_path'",
                ]),
            )],
            parameters=[active_localization_config, {'use_sim_time': use_sim}],
        ),
        Node(
            package='p2p_move_base',
            executable='p2p_move_base_node',
            namespace=active_namespace,
            output='screen',
            respawn=False,
            emulate_tty=True,
            parameters=[active_localization_config, {'use_sim_time': use_sim}],
        ),
        Node(
            package='p2p_move_base',
            executable='clicked2goal.py',
            namespace=active_namespace,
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

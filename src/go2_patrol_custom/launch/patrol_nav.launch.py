import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_custom = get_package_share_directory('go2_patrol_custom')
    default_params = os.path.join(pkg_custom, 'config', 'nav2_foxy_go2_params.yaml')
    default_bt_xml = os.path.join(pkg_custom, 'config', 'navigate_w_replanning_no_backup.xml')
    default_waypoints = os.path.join(pkg_custom, 'config', 'waypoints.yaml')

    start_driver = LaunchConfiguration('start_driver')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    bt_xml_file = LaunchConfiguration('bt_xml_file')
    waypoints_file = LaunchConfiguration('waypoints_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    enable_patrol = LaunchConfiguration('enable_patrol')
    patrol_auto_start = LaunchConfiguration('patrol_auto_start')
    scan_topic = LaunchConfiguration('scan_topic')

    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key='',
        param_rewrites={
            'use_sim_time': use_sim_time,
            'yaml_filename': map_yaml,
            'default_bt_xml_filename': bt_xml_file,
        },
        convert_types=True,
    )

    actions = [
        DeclareLaunchArgument('start_driver', default_value='true'),
        DeclareLaunchArgument('map', description='Full path to saved map YAML file'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('bt_xml_file', default_value=default_bt_xml),
        DeclareLaunchArgument('waypoints_file', default_value=default_waypoints),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('enable_patrol', default_value='true'),
        DeclareLaunchArgument(
            'patrol_auto_start',
            default_value='false',
            description='Set true only if robot starts at known dock pose; otherwise send /patrol/command start after AMCL alignment',
        ),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
    ]

    # Include only low-level Go2 driver + pointcloud-to-scan pipeline (no upstream SLAM/Nav2/RViz/video)
    try:
        pkg_go2_core = get_package_share_directory('go2_core')
        go2_base_launch = os.path.join(pkg_go2_core, 'launch', 'go2_base.launch.py')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(go2_base_launch),
                condition=IfCondition(start_driver),
                launch_arguments={'video_enable': 'false'}.items(),
            )
        )
    except Exception:
        pass

    try:
        pkg_go2_perception = get_package_share_directory('go2_perception')
        go2_pointcloud_launch = os.path.join(
            pkg_go2_perception, 'launch', 'go2_pointcloud_process.launch.py'
        )
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(go2_pointcloud_launch),
                condition=IfCondition(start_driver),
            )
        )
    except Exception:
        pass

    # --- Localization (map_server + AMCL) ---
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[configured_params],
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[configured_params],
    )

    lifecycle_localization = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'autostart': autostart},
            {'node_names': ['map_server', 'amcl']},
        ],
    )

    # --- Navigation (Nav2 Foxy, /cmd_vel remapped to /cmd_vel_nav) ---
    nav_remappings = [('cmd_vel', '/cmd_vel_nav')]

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        output='screen',
        parameters=[configured_params],
        remappings=nav_remappings,
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[configured_params],
    )

    recoveries_server = Node(
        package='nav2_recoveries',
        executable='recoveries_server',
        name='recoveries_server',
        output='screen',
        parameters=[configured_params],
        remappings=nav_remappings,
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[configured_params],
    )

    lifecycle_navigation = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'autostart': autostart},
            {
                'node_names': [
                    'controller_server',
                    'planner_server',
                    'recoveries_server',
                    'bt_navigator',
                ]
            },
        ],
    )

    # --- Independent Safety Filter (/cmd_vel_nav -> /cmd_vel) ---
    safety_filter = Node(
        package='go2_patrol_custom',
        executable='cmd_vel_safety_filter',
        name='cmd_vel_safety_filter',
        output='screen',
        parameters=[
            {
                'cmd_vel_in': '/cmd_vel_nav',
                'cmd_vel_out': '/cmd_vel',
                'scan_topic': scan_topic,
                'max_vx': 0.40,
                'min_vx': 0.0,
                'max_vy': 0.15,
                'max_wz': 0.50,
                'watchdog_timeout': 0.50,
                'front_stop_distance': 0.45,
                'full_stop_distance': 0.30,
                'require_fresh_scan': True,
            }
        ],
    )

    # --- Waypoint Patrol Manager ---
    patrol_manager = Node(
        package='go2_patrol_custom',
        executable='patrol_manager',
        name='patrol_manager',
        output='screen',
        condition=IfCondition(enable_patrol),
        parameters=[
            {
                'waypoints_file': waypoints_file,
                'auto_start': patrol_auto_start,
            }
        ],
    )

    actions.extend([
        map_server,
        amcl,
        lifecycle_localization,
        controller_server,
        planner_server,
        recoveries_server,
        bt_navigator,
        lifecycle_navigation,
        safety_filter,
        patrol_manager,
    ])

    return LaunchDescription(actions)

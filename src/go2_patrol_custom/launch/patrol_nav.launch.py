import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_custom = get_package_share_directory('go2_patrol_custom')
    default_params = os.path.join(pkg_custom, 'config', 'nav2_foxy_go2_params.yaml')
    default_bt_xml = os.path.join(pkg_custom, 'config', 'navigate_w_replanning_and_recovery.xml')
    default_rtk_params = os.path.join(pkg_custom, 'config', 'rtk_ekf_foxy.yaml')
    default_data_dir = os.path.join(os.getcwd(), 'data')

    start_driver = LaunchConfiguration('start_driver')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    bt_xml_file = LaunchConfiguration('bt_xml_file')
    data_dir = LaunchConfiguration('data_dir')
    localization_mode = LaunchConfiguration('localization_mode')
    rtk_params_file = LaunchConfiguration('rtk_params_file')
    set_initial_pose = LaunchConfiguration('set_initial_pose')
    initial_pose_x = LaunchConfiguration('initial_pose_x')
    initial_pose_y = LaunchConfiguration('initial_pose_y')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw')
    default_task_timeout_sec = LaunchConfiguration('default_task_timeout_sec')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    scan_topic = LaunchConfiguration('scan_topic')

    is_amcl = IfCondition(PythonExpression(["'", localization_mode, "' == 'amcl'"]))
    is_rtk_ekf = IfCondition(PythonExpression(["'", localization_mode, "' == 'rtk_ekf'"]))
    rtk_enabled_expr = PythonExpression(["'", localization_mode, "' == 'rtk_ekf'"])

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

    configured_rtk_params = RewrittenYaml(
        source_file=rtk_params_file,
        root_key='',
        param_rewrites={
            'use_sim_time': use_sim_time,
        },
        convert_types=True,
    )

    actions = [
        DeclareLaunchArgument('start_driver', default_value='true'),
        DeclareLaunchArgument('map', description='Full path to saved map YAML file'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('bt_xml_file', default_value=default_bt_xml),
        DeclareLaunchArgument(
            'data_dir',
            default_value=default_data_dir,
            description='Persistent directory for waypoints.json and keepout_zones.json',
        ),
        DeclareLaunchArgument(
            'localization_mode',
            default_value='amcl',
            description='Localization backend: amcl or rtk_ekf',
        ),
        DeclareLaunchArgument('rtk_params_file', default_value=default_rtk_params),
        DeclareLaunchArgument('set_initial_pose', default_value='false'),
        DeclareLaunchArgument('initial_pose_x', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_y', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_yaw', default_value='0.0'),
        DeclareLaunchArgument('default_task_timeout_sec', default_value='60.0'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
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
        get_package_share_directory('go2_perception')
        actions.extend([
            Node(
                package='go2_perception',
                executable='cloud_accumulation',
                name='cloud_accumulation',
                condition=IfCondition(start_driver),
                remappings=[('cloud', '/trans_cloud')],
                parameters=[{
                    'max_clouds': 4,
                    'min_z': 0.22,
                    'max_z': 1.0,
                }],
            ),
            Node(
                package='go2_perception',
                executable='pointcloud_to_laserscan_node',
                name='pointcloud_to_laserscan_node',
                condition=IfCondition(start_driver),
                remappings=[
                    ('cloud_in', '/trans_cloud'),
                    ('scan', '/scan'),
                ],
                parameters=[{
                    'target_frame': 'base_link',
                    'transform_tolerance': 0.15,
                    'min_height': -0.08,
                    'max_height': 0.90,
                    'angle_min': -3.14,
                    'angle_max': 3.14,
                    'angle_increment': 0.01745,
                    'scan_time': 0.065,
                    'range_min': 0.25,
                    'range_max': 16.0,
                    'use_inf': True,
                    'inf_epsilon': 1.0,
                }],
            ),
        ])
    except Exception:
        pass

    # --- Static Map Server (always enabled for /map display & map_assets_manager) ---
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[configured_params],
    )

    # --- AMCL Localization Mode ---
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        condition=is_amcl,
        parameters=[
            configured_params,
            {
                'set_initial_pose': ParameterValue(set_initial_pose, value_type=bool),
                'initial_pose.x': ParameterValue(initial_pose_x, value_type=float),
                'initial_pose.y': ParameterValue(initial_pose_y, value_type=float),
                'initial_pose.yaw': ParameterValue(initial_pose_yaw, value_type=float),
            },
        ],
    )

    lifecycle_localization_amcl = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        condition=is_amcl,
        parameters=[
            {'use_sim_time': use_sim_time},
            {'autostart': autostart},
            {'node_names': ['map_server', 'amcl']},
        ],
    )

    # --- RTK + EKF Localization Mode (reserved for outdoor deployment) ---
    lifecycle_localization_rtk = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        condition=is_rtk_ekf,
        parameters=[
            {'use_sim_time': use_sim_time},
            {'autostart': autostart},
            {'node_names': ['map_server']},
        ],
    )

    rtk_fix_gate = Node(
        package='go2_patrol_custom',
        executable='rtk_fix_gate',
        name='rtk_fix_gate',
        output='screen',
        parameters=[
            {
                'enabled': ParameterValue(rtk_enabled_expr, value_type=bool),
                'input_topic': '/rtk/fix',
                'output_topic': '/rtk/fix_filtered',
            }
        ],
    )

    navsat_transform = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform_node',
        output='screen',
        condition=is_rtk_ekf,
        parameters=[configured_rtk_params],
        remappings=[
            ('gps/fix', '/rtk/fix_filtered'),
            ('odometry/filtered', '/odometry/global'),
            ('imu/data', '/imu/data'),
        ],
    )

    ekf_filter_map = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_map',
        output='screen',
        condition=is_rtk_ekf,
        parameters=[configured_rtk_params],
        remappings=[
            ('odometry/filtered', '/odometry/global'),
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
                'min_vx': -0.25,
                'max_vy': 0.15,
                'max_wz': 0.80,
                'watchdog_timeout': 0.50,
                'front_stop_distance': 0.45,
                'full_stop_distance': 0.30,
                'require_fresh_scan': True,
            }
        ],
    )

    # --- Unified Map Assets Manager (waypoints + keepout zones + /map_nav + /keepout/mask + /robot/pose) ---
    map_assets_manager = Node(
        package='go2_patrol_custom',
        executable='map_assets_manager',
        name='map_assets_manager',
        output='screen',
        parameters=[
            {
                'data_dir': data_dir,
                'frame_id': 'map',
                'base_frame': 'base_link',
                'localization_mode': localization_mode,
                'pose_publish_rate_hz': 5.0,
            }
        ],
    )

    # --- Single-Waypoint Task Executor (/nav/task_cmd -> Nav2 -> /nav/task_status) ---
    nav_task_executor = Node(
        package='go2_patrol_custom',
        executable='nav_task_executor',
        name='nav_task_executor',
        output='screen',
        parameters=[
            {
                'action_name': 'navigate_to_pose',
                'frame_id': 'map',
                'default_timeout_sec': ParameterValue(
                    default_task_timeout_sec, value_type=float
                ),
                'accept_timeout_sec': 10.0,
                'status_rate_hz': 2.0,
            }
        ],
    )

    actions.extend([
        map_server,
        amcl,
        lifecycle_localization_amcl,
        lifecycle_localization_rtk,
        rtk_fix_gate,
        navsat_transform,
        ekf_filter_map,
        controller_server,
        planner_server,
        recoveries_server,
        bt_navigator,
        lifecycle_navigation,
        safety_filter,
        map_assets_manager,
        nav_task_executor,
    ])

    return LaunchDescription(actions)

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

    is_voxel = IfCondition(PythonExpression(["'", localization_mode, "' == 'voxel'"]))
    is_amcl = IfCondition(PythonExpression(["'", localization_mode, "' == 'amcl'"]))
    is_rtk_ekf = IfCondition(PythonExpression(["'", localization_mode, "' == 'rtk_ekf'"]))
    is_non_amcl = IfCondition(PythonExpression(["'", localization_mode, "' != 'amcl'"]))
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
            default_value='voxel',
            description='Localization backend: voxel (default smooth 3D scan-to-map), amcl, or rtk_ekf',
        ),
        DeclareLaunchArgument('rtk_params_file', default_value=default_rtk_params),
        DeclareLaunchArgument('set_initial_pose', default_value='false'),
        DeclareLaunchArgument('initial_pose_x', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_y', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_yaw', default_value='0.0'),
        DeclareLaunchArgument('default_task_timeout_sec', default_value='90.0'),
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
                    'max_clouds': 3,
                    'min_z': 0.18,
                    'max_z': 1.35,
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
                    'min_height': -0.5,
                    'max_height': 1.5,
                    'angle_min': -3.14,
                    'angle_max': 3.14,
                    'angle_increment': 0.0087,
                    'scan_time': 0.065,
                    'range_min': 0.22,
                    'range_max': 14.0,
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

    # --- Voxel 3D Scan-to-Map Localization Mode (default, teleport-free) ---
    voxel_localizer = Node(
        package='go2_patrol_custom',
        executable='voxel_localizer',
        name='voxel_localizer',
        output='screen',
        condition=is_voxel,
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'cloud_topic': '/utlidar/cloud_deskewed',
                'pose_topic': '/utlidar/robot_pose',
                'map_topic': '/map',
                'initialpose_topic': '/initialpose',
                'status_topic': '/localization/status',
                'map_frame': 'map',
                'odom_frame': 'odom',
                'data_dir': data_dir,
                'auto_restore_pose': True,
                'auto_restore_min_score': 42.0,
                'pose_save_interval_sec': 5.0,
                'set_initial_pose': ParameterValue(set_initial_pose, value_type=bool),
                'initial_pose.x': ParameterValue(initial_pose_x, value_type=float),
                'initial_pose.y': ParameterValue(initial_pose_y, value_type=float),
                'initial_pose.yaw': ParameterValue(initial_pose_yaw, value_type=float),
                'tf_publish_rate_hz': 20.0,
                'tf_future_offset_sec': 0.15,
                'match_interval_sec': 0.20,
                'obstacle_min_z': 0.18,
                'obstacle_max_z': 1.35,
                'min_range': 0.25,
                'max_range': 13.5,
                'downsample_cell_m': 0.10,
                'max_scan_points': 320,
                'min_scan_points': 20,
                'sigma_m': 0.15,
                'max_likelihood_dist_m': 0.65,
                'track_xy_cells': 4,
                'track_yaw_deg': 4.0,
                'track_yaw_step_deg': 2.0,
                'init_coarse_xy_m': 1.50,
                'init_coarse_yaw_deg': 36.0,
                'init_xy_cells': 6,
                'init_yaw_deg': 6.0,
                'init_yaw_step_deg': 1.0,
                'prior_xy_weight': 30.0,
                'prior_yaw_weight': 180.0,
                'min_match_score': 30.0,
                'min_score_gain': 1.2,
                'alpha_xy': 0.25,
                'alpha_yaw': 0.20,
                'max_step_xy_m': 0.04,
                'max_step_yaw_rad': 0.018,
            }
        ],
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

    # --- Map-Server-Only Lifecycle Manager (used by voxel & rtk_ekf modes) ---
    lifecycle_localization_rtk = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        condition=is_non_amcl,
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
                'max_vx': 0.70,
                'min_vx': -0.25,
                'max_vy': 0.15,
                'max_wz': 0.75,
                'watchdog_timeout': 0.50,
                'front_stop_distance': 0.60,
                'full_stop_distance': 0.35,
                'require_fresh_scan': True,
                'smooth_alpha': 0.40,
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
        voxel_localizer,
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

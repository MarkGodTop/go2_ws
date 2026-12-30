import math
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def _as_bool(value: str) -> bool:
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def _load_yaml_datum(rtk_params_file: str):
    """Extract fallback [lat, lon, yaw] datum from rtk_ekf YAML if available."""
    try:
        with open(rtk_params_file, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        datum = data.get('navsat_transform_node', {}).get('ros__parameters', {}).get('datum')
        if isinstance(datum, list) and len(datum) >= 2:
            lat = float(datum[0])
            lon = float(datum[1])
            yaw = float(datum[2]) if len(datum) >= 3 else 0.0
            if math.isfinite(lat) and math.isfinite(lon) and math.isfinite(yaw):
                return (lat, lon, yaw)
    except Exception:
        pass
    return (None, None, 0.0)


def _build_launch_actions(context, *args, **kwargs):
    pkg_custom = get_package_share_directory('go2_patrol_custom')
    indoor_params = os.path.join(pkg_custom, 'config', 'nav2_foxy_go2_params.yaml')
    outdoor_params = os.path.join(pkg_custom, 'config', 'nav2_foxy_outdoor_rolling_params.yaml')

    nav_profile = LaunchConfiguration('nav_profile').perform(context).strip().lower()
    if nav_profile not in ('indoor_static', 'outdoor_rolling'):
        nav_profile = 'indoor_static'
    is_outdoor = nav_profile == 'outdoor_rolling'

    start_driver = _as_bool(LaunchConfiguration('start_driver').perform(context))
    map_yaml = LaunchConfiguration('map').perform(context).strip()
    raw_params_file = LaunchConfiguration('params_file').perform(context).strip()
    params_file = (
        raw_params_file if raw_params_file else (outdoor_params if is_outdoor else indoor_params)
    )
    bt_xml_file = LaunchConfiguration('bt_xml_file').perform(context).strip()
    data_dir = LaunchConfiguration('data_dir').perform(context).strip()
    localization_mode = LaunchConfiguration('localization_mode').perform(context).strip().lower()
    rtk_params_file = LaunchConfiguration('rtk_params_file').perform(context).strip()

    set_initial_pose = _as_bool(LaunchConfiguration('set_initial_pose').perform(context))
    initial_pose_x = float(LaunchConfiguration('initial_pose_x').perform(context))
    initial_pose_y = float(LaunchConfiguration('initial_pose_y').perform(context))
    initial_pose_yaw = float(LaunchConfiguration('initial_pose_yaw').perform(context))
    default_task_timeout_sec = float(LaunchConfiguration('default_task_timeout_sec').perform(context))
    use_sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))
    autostart = _as_bool(LaunchConfiguration('autostart').perform(context))
    scan_topic = LaunchConfiguration('scan_topic').perform(context).strip() or '/scan'

    raw_use_gseg = LaunchConfiguration('use_ground_segmentation').perform(context).strip().lower()
    use_ground_seg = is_outdoor if raw_use_gseg == 'auto' else _as_bool(raw_use_gseg)
    input_cloud_topic = (
        LaunchConfiguration('input_cloud_topic').perform(context).strip()
        or '/utlidar/cloud_deskewed'
    )
    aux_cloud_topic = LaunchConfiguration('aux_cloud_topic').perform(context).strip()
    ground_max_clouds = max(1, int(LaunchConfiguration('ground_max_clouds').perform(context)))

    enable_geofence_guard = _as_bool(LaunchConfiguration('enable_geofence_guard').perform(context))
    geofence_stop_margin_m = float(LaunchConfiguration('geofence_stop_margin_m').perform(context))
    raw_stop_loc = LaunchConfiguration('stop_on_localization_lost').perform(context).strip().lower()
    stop_on_loc_lost = is_outdoor if raw_stop_loc == 'auto' else _as_bool(raw_stop_loc)

    # T-RTK UM982 driver & datum parameters
    raw_start_um982 = LaunchConfiguration('start_um982_driver').perform(context).strip().lower()
    rtk_serial_port = LaunchConfiguration('rtk_serial_port').perform(context).strip() or '/dev/ttyUSB0'
    rtk_baudrate = int(LaunchConfiguration('rtk_baudrate').perform(context))
    use_dual_antenna_heading = _as_bool(
        LaunchConfiguration('use_dual_antenna_heading').perform(context)
    )
    rtk_heading_offset_deg = float(LaunchConfiguration('rtk_heading_offset_deg').perform(context))
    rtk_auto_configure = _as_bool(LaunchConfiguration('rtk_auto_configure').perform(context))
    rtk_wait_for_datum = _as_bool(LaunchConfiguration('rtk_wait_for_datum').perform(context))
    raw_dlat = LaunchConfiguration('rtk_datum_lat').perform(context).strip()
    raw_dlon = LaunchConfiguration('rtk_datum_lon').perform(context).strip()
    rtk_datum_yaw = float(LaunchConfiguration('rtk_datum_yaw').perform(context))

    # Stage 2 Livox Mid-360 optional static TF extrinsic hook
    livox_extrinsic_xyz = LaunchConfiguration('livox_extrinsic_xyz').perform(context).strip()
    livox_extrinsic_rpy = LaunchConfiguration('livox_extrinsic_rpy').perform(context).strip() or '0.0 0.0 0.0'
    livox_frame_id = LaunchConfiguration('livox_frame_id').perform(context).strip() or 'livox_frame'

    is_voxel = localization_mode == 'voxel'
    is_amcl = localization_mode == 'amcl'
    is_rtk_ekf = localization_mode == 'rtk_ekf'
    is_lio_rtk = localization_mode == 'lio_rtk'
    rtk_gate_enabled = is_rtk_ekf or is_lio_rtk
    start_um982 = (
        (rtk_gate_enabled and start_driver)
        if raw_start_um982 == 'auto'
        else _as_bool(raw_start_um982)
    )

    # Resolve effective datum for navsat_transform_node + rtk_fix_gate datum sanity guard
    yaml_lat, yaml_lon, yaml_yaw = _load_yaml_datum(rtk_params_file)
    has_cli_datum = bool(raw_dlat and raw_dlon)
    if has_cli_datum:
        eff_datum_lat = float(raw_dlat)
        eff_datum_lon = float(raw_dlon)
        eff_datum_yaw = rtk_datum_yaw
    else:
        eff_datum_lat = yaml_lat
        eff_datum_lon = yaml_lon
        eff_datum_yaw = yaml_yaw

    need_map_server = bool(map_yaml) and (not is_outdoor or is_voxel or is_amcl)

    param_rewrites = {
        'use_sim_time': str(use_sim_time).lower(),
        'default_bt_xml_filename': bt_xml_file,
    }
    if map_yaml:
        param_rewrites['yaml_filename'] = map_yaml

    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key='',
        param_rewrites=param_rewrites,
        convert_types=True,
    )

    configured_rtk_params = RewrittenYaml(
        source_file=rtk_params_file,
        root_key='',
        param_rewrites={
            'use_sim_time': str(use_sim_time).lower(),
            'wait_for_datum': str(rtk_wait_for_datum).lower(),
            'use_odometry_yaw': str(not use_dual_antenna_heading).lower(),
        },
        convert_types=True,
    )

    actions = []

    # --- Low-level Go2 driver ---
    if start_driver:
        try:
            pkg_go2_core = get_package_share_directory('go2_core')
            go2_base_launch = os.path.join(pkg_go2_core, 'launch', 'go2_base.launch.py')
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(go2_base_launch),
                    launch_arguments={'video_enable': 'false'}.items(),
                )
            )
        except Exception:
            pass

    # --- Stage 2 Hook: Optional static TF base_link -> livox_frame for Livox Mid-360 ---
    if livox_extrinsic_xyz:
        xyz_parts = livox_extrinsic_xyz.split()
        rpy_parts = livox_extrinsic_rpy.split()
        if len(xyz_parts) == 3 and len(rpy_parts) == 3:
            # tf2_ros static_transform_publisher takes x y z yaw pitch roll parent child
            actions.append(
                Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name='livox_extrinsic_tf',
                    output='screen',
                    arguments=[
                        xyz_parts[0],
                        xyz_parts[1],
                        xyz_parts[2],
                        rpy_parts[2],
                        rpy_parts[1],
                        rpy_parts[0],
                        'base_link',
                        livox_frame_id,
                    ],
                )
            )

    # --- Perception pipeline: slope-aware 3D ground segmentation OR legacy fixed-Z scan ---
    if use_ground_seg:
        actions.append(
            Node(
                package='go2_patrol_custom',
                executable='ground_segmentation_filter',
                name='ground_segmentation_filter',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': use_sim_time,
                        'input_cloud_topic': input_cloud_topic,
                        'aux_cloud_topic': aux_cloud_topic,
                        'obstacle_cloud_topic': '/perception/obstacle_cloud',
                        'obstacle_scan_topic': scan_topic,
                        'publish_scan': True,
                        'target_frame': 'base_link',
                        'max_clouds': ground_max_clouds,
                        'min_range': 0.25,
                        'max_range': 14.0,
                        'max_slope_deg': 22.0,
                        'obstacle_min_height': 0.16,
                        'obstacle_max_height': 1.65,
                        'voxel_leaf_m': 0.08,
                    }
                ],
            )
        )
    elif start_driver:
        try:
            get_package_share_directory('go2_perception')
            actions.extend([
                Node(
                    package='go2_perception',
                    executable='cloud_accumulation',
                    name='cloud_accumulation',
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
                    remappings=[
                        ('cloud_in', '/trans_cloud'),
                        ('scan', scan_topic),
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

    # --- Optional Static Map Server + Localization Lifecycle ---
    loc_lifecycle_nodes = []
    if need_map_server:
        actions.append(
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[configured_params],
            )
        )
        loc_lifecycle_nodes.append('map_server')

    if is_voxel:
        actions.append(
            Node(
                package='go2_patrol_custom',
                executable='voxel_localizer',
                name='voxel_localizer',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': use_sim_time,
                        'cloud_topic': input_cloud_topic,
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
                        'set_initial_pose': set_initial_pose,
                        'initial_pose.x': initial_pose_x,
                        'initial_pose.y': initial_pose_y,
                        'initial_pose.yaw': initial_pose_yaw,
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
        )

    if is_amcl:
        actions.append(
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                parameters=[
                    configured_params,
                    {
                        'set_initial_pose': set_initial_pose,
                        'initial_pose.x': initial_pose_x,
                        'initial_pose.y': initial_pose_y,
                        'initial_pose.yaw': initial_pose_yaw,
                    },
                ],
            )
        )
        loc_lifecycle_nodes.append('amcl')

    if loc_lifecycle_nodes:
        actions.append(
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                parameters=[
                    {'use_sim_time': use_sim_time},
                    {'autostart': autostart},
                    {'node_names': loc_lifecycle_nodes},
                ],
            )
        )

    # --- T-RTK UM982 Native ROS 2 Serial Driver (4G+CORS on com3, USB on com1) ---
    if start_um982:
        actions.append(
            Node(
                package='go2_patrol_custom',
                executable='um982_rtk_driver',
                name='um982_rtk_driver',
                output='screen',
                parameters=[
                    {
                        'port': rtk_serial_port,
                        'baudrate': rtk_baudrate,
                        'frame_id': 'base_link',
                        'fix_topic': '/rtk/fix',
                        'quality_topic': '/rtk/quality',
                        'heading_imu_topic': '/rtk/heading_imu',
                        'use_dual_antenna_heading': use_dual_antenna_heading,
                        'heading_offset_deg': rtk_heading_offset_deg,
                        'auto_configure_um982': rtk_auto_configure,
                    }
                ],
            )
        )

    # --- RTK quality gate + datum sanity guard + /odom covariance sanitizer ---
    gate_params = {
        'enabled': rtk_gate_enabled,
        'input_topic': '/rtk/fix',
        'output_topic': '/rtk/fix_filtered',
        'quality_topic': '/rtk/quality',
        'require_gga_quality_4': True,
        'publish_loc_status': is_rtk_ekf,
        'sanitize_odom_cov': is_rtk_ekf,
        'check_datum_distance': (rtk_wait_for_datum and eff_datum_lat is not None and eff_datum_lon is not None),
        'datum_lat': float(eff_datum_lat) if eff_datum_lat is not None else float('nan'),
        'datum_lon': float(eff_datum_lon) if eff_datum_lon is not None else float('nan'),
        'max_datum_distance_m': 5000.0,
    }
    actions.append(
        Node(
            package='go2_patrol_custom',
            executable='rtk_fix_gate',
            name='rtk_fix_gate',
            output='screen',
            parameters=[gate_params],
        )
    )

    if is_rtk_ekf:
        navsat_extra = {}
        if has_cli_datum and eff_datum_lat is not None and eff_datum_lon is not None:
            navsat_extra['datum'] = [eff_datum_lat, eff_datum_lon, eff_datum_yaw]

        navsat_remappings = [
            ('gps/fix', '/rtk/fix_filtered'),
            ('odometry/filtered', '/odometry/global'),
            ('imu/data', '/rtk/heading_imu' if use_dual_antenna_heading else '/imu/data'),
        ]
        actions.extend([
            Node(
                package='robot_localization',
                executable='navsat_transform_node',
                name='navsat_transform_node',
                output='screen',
                parameters=[configured_rtk_params, navsat_extra] if navsat_extra else [configured_rtk_params],
                remappings=navsat_remappings,
            ),
            Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node_map',
                output='screen',
                parameters=[configured_rtk_params],
                remappings=[
                    ('odometry/filtered', '/odometry/global'),
                ],
            ),
        ])

    # --- Navigation (Nav2 Foxy, /cmd_vel remapped to /cmd_vel_nav) ---
    nav_remappings = [('cmd_vel', '/cmd_vel_nav')]
    actions.extend([
        Node(
            package='nav2_controller',
            executable='controller_server',
            output='screen',
            parameters=[configured_params],
            remappings=nav_remappings,
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[configured_params],
        ),
        Node(
            package='nav2_recoveries',
            executable='recoveries_server',
            name='recoveries_server',
            output='screen',
            parameters=[configured_params],
            remappings=nav_remappings,
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[configured_params],
        ),
        Node(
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
        ),
    ])

    # --- Independent Safety Filter (/cmd_vel_nav -> /cmd_vel) + Fail-Closed Geofence ---
    actions.append(
        Node(
            package='go2_patrol_custom',
            executable='cmd_vel_safety_filter',
            name='cmd_vel_safety_filter',
            output='screen',
            parameters=[
                {
                    'cmd_vel_in': '/cmd_vel_nav',
                    'cmd_vel_out': '/cmd_vel',
                    'scan_topic': scan_topic,
                    'max_vx': 0.80 if is_outdoor else 0.70,
                    'min_vx': -0.25,
                    'max_vy': 0.15,
                    'max_wz': 0.75,
                    'watchdog_timeout': 0.50,
                    'front_stop_distance': 0.60,
                    'full_stop_distance': 0.35,
                    'require_fresh_scan': True,
                    'smooth_alpha': 0.40,
                    'enable_geofence_guard': enable_geofence_guard,
                    'geofence_stop_margin_m': geofence_stop_margin_m,
                    'geofence_warn_margin_m': max(geofence_stop_margin_m + 0.45, 0.90),
                    'geofence_coast_margin_m': 2.50,
                    'geofence_fail_closed': is_outdoor,
                    'stop_on_localization_lost': stop_on_loc_lost,
                }
            ],
        )
    )

    # --- Unified Map Assets Manager (waypoints + keepout zones + base_link /keepout/cloud) ---
    actions.append(
        Node(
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
                    'publish_keepout_cloud': True,
                    'keepout_cloud_radius_m': 27.0,
                    'keepout_cloud_rate_hz': 2.0,
                }
            ],
        )
    )

    # --- Topological Road Network Manager (data/topo_graph.json + live teach recorder) ---
    actions.append(
        Node(
            package='go2_patrol_custom',
            executable='topo_route_manager',
            name='topo_route_manager',
            output='screen',
            parameters=[
                {
                    'data_dir': data_dir,
                    'frame_id': 'map',
                    'record_spacing_m': 10.0,
                    'record_turn_deg': 28.0,
                    'max_leg_length_m': 14.0,
                    'max_snap_dist_m': 25.0,
                }
            ],
        )
    )

    # --- Task Executor (aligned outdoor keepout margin > geofence stop margin + auto-segmenting) ---
    outdoor_keepout_margin = max(geofence_stop_margin_m + 0.05, 0.50)
    actions.append(
        Node(
            package='go2_patrol_custom',
            executable='nav_task_executor',
            name='nav_task_executor',
            output='screen',
            parameters=[
                {
                    'action_name': 'navigate_to_pose',
                    'frame_id': 'map',
                    'default_timeout_sec': default_task_timeout_sec,
                    'accept_timeout_sec': 10.0,
                    'status_rate_hz': 2.0,
                    'keepout_safety_margin_m': outdoor_keepout_margin if is_outdoor else 0.32,
                    'topo_max_leg_length_m': 14.0,
                    'topo_max_snap_dist_m': 25.0,
                    'topo_pass_through_radius_m': 1.2 if is_outdoor else 0.0,
                    'max_direct_goal_dist_m': 14.0 if is_outdoor else 0.0,
                }
            ],
        )
    )

    return actions


def generate_launch_description():
    pkg_custom = get_package_share_directory('go2_patrol_custom')
    default_bt_xml = os.path.join(pkg_custom, 'config', 'navigate_w_replanning_and_recovery.xml')
    default_rtk_params = os.path.join(pkg_custom, 'config', 'rtk_ekf_foxy.yaml')
    default_data_dir = os.path.join(os.getcwd(), 'data')

    return LaunchDescription([
        DeclareLaunchArgument('start_driver', default_value='true'),
        DeclareLaunchArgument(
            'nav_profile',
            default_value='indoor_static',
            description='Navigation profile: indoor_static (default) or outdoor_rolling (map-free large scene)',
        ),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Full path to saved map YAML file (optional in outdoor_rolling mode)',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value='',
            description='Optional Nav2 params YAML override (empty = auto-select by nav_profile)',
        ),
        DeclareLaunchArgument('bt_xml_file', default_value=default_bt_xml),
        DeclareLaunchArgument(
            'data_dir',
            default_value=default_data_dir,
            description='Persistent directory for waypoints.json, keepout_zones.json, and topo_graph.json',
        ),
        DeclareLaunchArgument(
            'localization_mode',
            default_value='voxel',
            description='Localization backend: voxel, amcl, rtk_ekf, or lio_rtk (external 3D LIO+RTK)',
        ),
        DeclareLaunchArgument('rtk_params_file', default_value=default_rtk_params),
        DeclareLaunchArgument(
            'start_um982_driver',
            default_value='auto',
            description='Launch built-in ROS 2 UM982 serial driver: auto (true in rtk_ekf/lio_rtk), true, or false',
        ),
        DeclareLaunchArgument('rtk_serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('rtk_baudrate', default_value='115200'),
        DeclareLaunchArgument(
            'use_dual_antenna_heading',
            default_value='false',
            description='false for single-antenna UM982; set true when upgrading to dual-antenna GPTHS heading',
        ),
        DeclareLaunchArgument('rtk_heading_offset_deg', default_value='0.0'),
        DeclareLaunchArgument('rtk_auto_configure', default_value='false'),
        DeclareLaunchArgument(
            'rtk_wait_for_datum',
            default_value='true',
            description='true to pin map origin to rtk_datum_lat/lon; false to auto-init at first RTK_FIXED (ad-hoc airfield test)',
        ),
        DeclareLaunchArgument('rtk_datum_lat', default_value=''),
        DeclareLaunchArgument('rtk_datum_lon', default_value=''),
        DeclareLaunchArgument('rtk_datum_yaw', default_value='0.0'),
        DeclareLaunchArgument('set_initial_pose', default_value='false'),
        DeclareLaunchArgument('initial_pose_x', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_y', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_yaw', default_value='0.0'),
        DeclareLaunchArgument('default_task_timeout_sec', default_value='90.0'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument(
            'use_ground_segmentation',
            default_value='auto',
            description='auto (true for outdoor_rolling, false for indoor_static), true, or false',
        ),
        DeclareLaunchArgument(
            'input_cloud_topic',
            default_value='/utlidar/cloud_deskewed',
            description='Primary 3D LiDAR PointCloud2 topic (L2: /utlidar/cloud_deskewed; Mid-360: /livox/lidar)',
        ),
        DeclareLaunchArgument(
            'aux_cloud_topic',
            default_value='',
            description='Optional auxiliary 3D LiDAR topic (e.g. L2 near-field blind-spot fusion with Mid-360)',
        ),
        DeclareLaunchArgument('ground_max_clouds', default_value='3'),
        DeclareLaunchArgument('enable_geofence_guard', default_value='true'),
        DeclareLaunchArgument('geofence_stop_margin_m', default_value='0.45'),
        DeclareLaunchArgument('stop_on_localization_lost', default_value='auto'),
        DeclareLaunchArgument(
            'livox_extrinsic_xyz',
            default_value='',
            description='Stage 2 optional Mid-360 mounting translation "x y z" in base_link (meters)',
        ),
        DeclareLaunchArgument('livox_extrinsic_rpy', default_value='0.0 0.0 0.0'),
        DeclareLaunchArgument('livox_frame_id', default_value='livox_frame'),
        OpaqueFunction(function=_build_launch_actions),
    ])

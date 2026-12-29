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
    default_slam_params = os.path.join(pkg_custom, 'config', 'slam_toolbox_foxy.yaml')
    default_nav_params = os.path.join(pkg_custom, 'config', 'nav2_foxy_mapping_params.yaml')
    default_bt_xml = os.path.join(pkg_custom, 'config', 'navigate_w_replanning_and_recovery.xml')

    start_driver = LaunchConfiguration('start_driver')
    mapper_mode = LaunchConfiguration('mapper_mode')
    slam_params_file = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    enable_nav = LaunchConfiguration('enable_nav')
    nav_params_file = LaunchConfiguration('nav_params_file')
    bt_xml_file = LaunchConfiguration('bt_xml_file')
    autostart = LaunchConfiguration('autostart')
    scan_topic = LaunchConfiguration('scan_topic')
    default_task_timeout_sec = LaunchConfiguration('default_task_timeout_sec')

    configured_nav_params = RewrittenYaml(
        source_file=nav_params_file,
        root_key='',
        param_rewrites={
            'use_sim_time': use_sim_time,
            'default_bt_xml_filename': bt_xml_file,
        },
        convert_types=True,
    )

    is_nav = IfCondition(enable_nav)
    is_voxel_mapper = IfCondition(PythonExpression(["'", mapper_mode, "' == 'voxel'"]))
    is_slam_toolbox = IfCondition(PythonExpression(["'", mapper_mode, "' == 'slam_toolbox'"]))

    declare_args = [
        DeclareLaunchArgument(
            'start_driver',
            default_value='true',
            description='Launch go2_core/go2_base.launch.py and go2_perception/go2_pointcloud_process.launch.py',
        ),
        DeclareLaunchArgument(
            'mapper_mode',
            default_value='voxel',
            description='Mapping backend: voxel (3D /utlidar/cloud_deskewed hit-count 2D grid, default) or slam_toolbox',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=default_slam_params,
            description='Full path to slam_toolbox YAML parameters',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'enable_nav',
            default_value='true',
            description='Enable low-speed Nav2 obstacle-avoidance navigation for Web click-to-map; set false for manual teleop mapping',
        ),
        DeclareLaunchArgument(
            'nav_params_file',
            default_value=default_nav_params,
            description='Full path to mapping Nav2 YAML parameters',
        ),
        DeclareLaunchArgument(
            'bt_xml_file',
            default_value=default_bt_xml,
            description='Full path to Nav2 behavior tree XML',
        ),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('default_task_timeout_sec', default_value='60.0'),
    ]

    actions = list(declare_args)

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
        # Allow launching slam_toolbox standalone on dev machine before go2_ros2_toolbox is installed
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
                    'range_max': 12.0,
                    'use_inf': True,
                    'inf_epsilon': 1.0,
                }],
            ),
        ])
    except Exception:
        pass

    voxel_mapper_node = Node(
        package='go2_patrol_custom',
        executable='voxel_grid_mapper',
        name='voxel_grid_mapper',
        output='screen',
        condition=is_voxel_mapper,
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'cloud_topic': '/utlidar/cloud_deskewed',
                'pose_topic': '/utlidar/robot_pose',
                'map_topic': '/map',
                'map_frame': 'map',
                'odom_frame': 'odom',
                'publish_map_odom_tf': True,
                'tf_publish_rate_hz': 20.0,
                'tf_future_offset_sec': 0.10,
                'resolution': 0.05,
                'obstacle_min_z': 0.18,
                'obstacle_max_z': 1.35,
                'ground_min_z': -0.25,
                'ground_max_z': 0.03,
                'min_range': 0.22,
                'max_occ_range': 8.0,
                'max_free_range': 10.0,
                'robot_clear_radius': 0.32,
                'log_odds_occ': 35,
                'log_odds_free': 8,
                'log_odds_min': -60,
                'log_odds_max': 120,
                'occ_threshold': 70,
                'strong_occ_threshold': 115,
                'free_threshold': -20,
                'min_occ_neighbors': 2,
                'close_wall_gaps': True,
                'free_fill_iters': 2,
                'crop_padding_cells': 60,
                'lock_confirmed_walls': True,
                'free_erode_min_range': 0.85,
                'enable_xy_alignment': True,
                'normal_only_alignment': True,
                'enable_yaw_alignment': True,
                'enable_loop_closure': True,
                'keyframe_dist_m': 0.50,
                'keyframe_yaw_deg': 15.0,
                'local_submap_keyframes': 24,
                'loop_min_travel_m': 12.0,
                'loop_trigger_radius_m': 6.0,
                'loop_coarse_xy_m': 3.00,
                'loop_coarse_yaw_deg': 22.0,
                'loop_min_score': 45.0,
                'match_search_cells': 5,
                'match_yaw_deg': 1.5,
                'match_yaw_step_deg': 0.5,
                'publish_rate_hz': 1.0,
                'stationary_max_frames': 10,
            }
        ],
    )
    actions.append(voxel_mapper_node)

    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        condition=is_slam_toolbox,
        parameters=[
            slam_params_file,
            {'use_sim_time': use_sim_time},
        ],
    )
    actions.append(slam_node)

    # --- Optional Low-Speed Navigation Stack for Web Click-to-Map (default enable_nav:=true) ---
    nav_remappings = [('cmd_vel', '/cmd_vel_nav')]

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        output='screen',
        condition=is_nav,
        parameters=[configured_nav_params],
        remappings=nav_remappings,
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        condition=is_nav,
        parameters=[configured_nav_params],
    )

    recoveries_server = Node(
        package='nav2_recoveries',
        executable='recoveries_server',
        name='recoveries_server',
        output='screen',
        condition=is_nav,
        parameters=[configured_nav_params],
        remappings=nav_remappings,
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        condition=is_nav,
        parameters=[configured_nav_params],
    )

    lifecycle_navigation = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        condition=is_nav,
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

    safety_filter = Node(
        package='go2_patrol_custom',
        executable='cmd_vel_safety_filter',
        name='cmd_vel_safety_filter',
        output='screen',
        condition=is_nav,
        parameters=[
            {
                'cmd_vel_in': '/cmd_vel_nav',
                'cmd_vel_out': '/cmd_vel',
                'scan_topic': scan_topic,
                'max_vx': 0.40,
                'min_vx': -0.25,
                'max_vy': 0.15,
                'max_wz': 0.75,
                'watchdog_timeout': 0.50,
                'front_stop_distance': 0.45,
                'full_stop_distance': 0.30,
                'require_fresh_scan': True,
                'smooth_alpha': 0.40,
            }
        ],
    )

    nav_task_executor = Node(
        package='go2_patrol_custom',
        executable='nav_task_executor',
        name='nav_task_executor',
        output='screen',
        condition=is_nav,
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
        controller_server,
        planner_server,
        recoveries_server,
        bt_navigator,
        lifecycle_navigation,
        safety_filter,
        nav_task_executor,
    ])

    return LaunchDescription(actions)

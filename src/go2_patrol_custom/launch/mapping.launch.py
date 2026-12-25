import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_custom = get_package_share_directory('go2_patrol_custom')
    default_slam_params = os.path.join(pkg_custom, 'config', 'slam_toolbox_foxy.yaml')
    default_nav_params = os.path.join(pkg_custom, 'config', 'nav2_foxy_mapping_params.yaml')
    default_bt_xml = os.path.join(pkg_custom, 'config', 'navigate_w_replanning_and_recovery.xml')

    start_driver = LaunchConfiguration('start_driver')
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

    declare_args = [
        DeclareLaunchArgument(
            'start_driver',
            default_value='true',
            description='Launch go2_core/go2_base.launch.py and go2_perception/go2_pointcloud_process.launch.py',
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
                    'min_z': 0.25,
                    'max_z': 0.90,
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
                    'min_height': -0.05,
                    'max_height': 0.60,
                    'angle_min': -3.14,
                    'angle_max': 3.14,
                    'angle_increment': 0.01745,
                    'scan_time': 0.065,
                    'range_min': 0.25,
                    'range_max': 12.0,
                    'use_inf': True,
                    'inf_epsilon': 1.0,
                }],
            ),
        ])
    except Exception:
        pass

    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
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
                'max_wz': 0.65,
                'watchdog_timeout': 0.50,
                'front_stop_distance': 0.45,
                'full_stop_distance': 0.30,
                'require_fresh_scan': True,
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

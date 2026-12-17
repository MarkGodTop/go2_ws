import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_custom = get_package_share_directory('go2_patrol_custom')
    default_slam_params = os.path.join(pkg_custom, 'config', 'slam_toolbox_foxy.yaml')

    start_driver = LaunchConfiguration('start_driver')
    slam_params_file = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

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

    return LaunchDescription(actions)

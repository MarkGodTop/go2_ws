import os
from glob import glob
from setuptools import setup

package_name = 'go2_patrol_custom'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'web'), glob('web/*')),
    ],
    install_requires=['setuptools', 'PyYAML', 'numpy'],
    zip_safe=True,
    maintainer='Go2 Patrol Maintainer',
    maintainer_email='dev@example.com',
    description='Custom ROS 2 Foxy navigation, safety filter, and waypoint patrol for Unitree Go2 EDU',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cmd_vel_safety_filter = go2_patrol_custom.cmd_vel_safety_filter:main',
            'ground_segmentation_filter = go2_patrol_custom.ground_segmentation_filter:main',
            'map_assets_manager = go2_patrol_custom.map_assets_manager:main',
            'nav_task_executor = go2_patrol_custom.nav_task_executor:main',
            'rtk_fix_gate = go2_patrol_custom.rtk_fix_gate:main',
            'topo_route_manager = go2_patrol_custom.topo_route_manager:main',
            'um982_rtk_driver = go2_patrol_custom.um982_rtk_driver:main',
            'voxel_grid_mapper = go2_patrol_custom.voxel_grid_mapper:main',
            'voxel_localizer = go2_patrol_custom.voxel_localizer:main',
            'web_monitor_server = go2_patrol_custom.web_monitor_server:main',
        ],
    },
)

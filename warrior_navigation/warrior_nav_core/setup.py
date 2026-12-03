from glob import glob
from setuptools import find_packages, setup

package_name = 'warrior_nav_core'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        
    ],
    install_requires=['setuptools', 'pyproj', 'numpy'],
    zip_safe=True,
    maintainer='Yihao Cai',
    maintainer_email='yihaocai007@gmail.com',
    description='Navigation package for the Warrior robot, including lane detection and path planning.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # --- STUBS for the planned custom nav solution: no source file yet. ---
            # Re-enable each once warrior_nav_core/<module>.py exists.
            # 'direct_path_generator = warrior_nav_core.direct_path_generator:main',
            # 'map_robot_pose = warrior_nav_core.map_robot_pose:main',
            # 'linear_path_controller = warrior_nav_core.linear_path_controller:main',
            # 'astar_planner = warrior_nav_core.astar_planner:main',
            # --- live entry points ---
            'path_to_pose_server = warrior_nav_core.compute_path_to_pose:main',
            'recovery_manager = warrior_nav_core.recovery_manager:main',
            'follow_path = warrior_nav_core.follow_path:main',
            'waypoint_follower = warrior_nav_core.logged_waypoint_follower:main',
            'gps_waypoint_manager = warrior_nav_core.gps_waypoint_manager:main',
            'nav2_gps_waypoint_follower = warrior_nav_core.nav2_gps_waypoint_follower:main',
            'ground_obstacle_scan = warrior_nav_core.ground_obstacle_scan:main',
            'lane_follower = warrior_nav_core.lane_follower:main',
            'lane_mission = warrior_nav_core.lane_mission:main',
        ],
    },
)

#!/usr/bin/env python3
"""IGVC 2027 AutoNav lap in Isaac Sim, with no waypoints in the lanes.

Isaac counterpart of igvc2027_lane_mission.launch.py (Gazebo). It composes:

  igvc2027_isaac_nav.launch.py  Isaac course + robot, RGB-D camera, classic
      lane segmentation, dual EKF/navsat and Nav2; the GPS waypoint mission is
      off (autostart_waypoints:=false) and the robot spawns on the east lane
  lane_follower                 starts disabled; lane_mission enables it
  lane_mission                  LANE -> no-man's-land targets -> LANE -> DONE

Only the four no-man's-land GPS targets are given, as at the competition.

Usage:
  pixi run launch-igvc2027-isaac-lane-mission
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = Path(get_package_share_directory('warrior_bringup')) / 'launch'
    nav_cfg = Path(get_package_share_directory('warrior_nav_core')) / 'config'
    use_sim_time = {'use_sim_time': True}

    arguments = [
        ('headless', 'false', 'Run without the Isaac GUI'),
        ('launch_rviz', 'true', 'Navigation RViz view (opens after Nav2 is active)'),
        # Same lap start as the Gazebo lane mission: 2 m behind centreline
        # sample 0, inside the east straight.
        ('spawn_x', '56.416', 'Spawn east (m)'),
        ('spawn_y', '10.263', 'Spawn north (m)'),
        ('spawn_z', '-2.347', 'Spawn height (m), measured terrain + 0.1'),
        ('spawn_yaw', '1.5918', 'Spawn heading (rad, ENU), along the lane'),
        ('nml_waypoint_file', str(nav_cfg / 'igvc2027_autonav_nml_waypoints.yaml'),
         "No-man's-land GPS targets: entrance, interior..., exit"),
        ('use_wheel_odometry', 'true',
         'Fuse wheel encoders with GNSS/INS; false uses GNSS/INS alone'),
    ]
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup / 'igvc2027_isaac_nav.launch.py')),
        launch_arguments={
            'autostart_waypoints': 'false',   # lane_mission owns the GPS targets
            'use_lane_detection': 'true',
            **{name: LaunchConfiguration(name) for name in (
                'headless', 'launch_rviz', 'spawn_x', 'spawn_y', 'spawn_z', 'spawn_yaw',
                'use_wheel_odometry')},
        }.items())
    follower = Node(package='warrior_nav_core', executable='lane_follower',
                    name='lane_follower', output='screen',
                    parameters=[{**use_sim_time, 'enabled': False}])
    mission = Node(package='warrior_nav_core', executable='lane_mission',
                   name='lane_mission', output='screen',
                   parameters=[{**use_sim_time,
                                'waypoint_file': LaunchConfiguration('nml_waypoint_file')}])
    return LaunchDescription([
        *[DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in arguments],
        sim, follower, mission,
    ])

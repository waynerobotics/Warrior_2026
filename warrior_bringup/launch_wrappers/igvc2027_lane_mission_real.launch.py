#!/usr/bin/env python3
"""IGVC AutoNav lap on the REAL robot: lane following + no-man's-land GPS targets.

Real-robot counterpart of igvc2027_lane_mission.launch.py. It composes:

  swerve_gps_nav_real.launch.py  navigation:=true, autostart_waypoints:=false
      pad + warrior_driver, Unitree L2, Xsens MTi-680G, dual EKF/navsat,
      Nav2, and twist_mux (pad overrides Nav2 while the deadman is held)
  lane_detection.real.launch.py  RealSense D435i -> neural_engine (or classic)
      -> /perception/lane_points, pothole_points, lane_free_points,
         lane_ground_points  (robot_state_publisher:=false: the teleop
         bringup already publishes the URDF TF)
  lane_follower                  starts disabled; lane_mission enables it
  lane_mission                   LANE -> no-man's-land targets -> LANE -> DONE

``nml_waypoint_file`` has no default on purpose: the four no-man's-land
targets are only known on the day, and the simulator's coordinates must never
drive the real robot.

Usage:
  pixi run ros2 launch warrior_bringup igvc2027_lane_mission_real.launch.py \\
      nml_waypoint_file:=/path/to/nml_waypoints.yaml

Nothing drives until lane_mission has converted the GPS targets and Nav2 is
active (GNSS fix needed). Hold RB on the pad at any time to take over.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    def bringup(*parts):
        return PathJoinSubstitution([FindPackageShare('warrior_bringup'), *parts])

    arguments = [
        ('nml_waypoint_file', None,
         "No-man's-land GPS targets (entrance, interior..., exit) measured on site"),
        ('mask_source', 'neural', "Lane pixels: 'neural' (neural_engine) or 'classic'"),
        ('use_wheel_odometry', 'true',
         'Fuse wheel velocities; false uses MTi-680G GNSS velocity and IMU instead'),
        ('launch_rviz', 'true', 'Launch the GPS navigation RViz view'),
        ('joy_dev', '0', 'Joystick device ID'),
        ('launch_driver', 'true',
         'Start warrior_driver; false when it runs separately (pixi run launch-driver)'),
    ]
    declared = [DeclareLaunchArgument(name, description=text) if default is None
                else DeclareLaunchArgument(name, default_value=default, description=text)
                for name, default, text in arguments]

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bringup('launch', 'swerve_gps_nav_real.launch.py')),
        launch_arguments={
            'navigation': 'true',
            'autostart_waypoints': 'false',   # lane_mission owns the GPS targets
            'use_twist_mux': 'true',
            'use_wheel_odometry': LaunchConfiguration('use_wheel_odometry'),
            'launch_rviz': LaunchConfiguration('launch_rviz'),
            'joy_dev': LaunchConfiguration('joy_dev'),
            'launch_driver': LaunchConfiguration('launch_driver'),
            'launch_camera': 'false',         # lane_detection.real starts the RealSense
        }.items())
    lanes = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bringup('launch', 'lane_detection.real.launch.py')),
        launch_arguments={
            'mask_source': LaunchConfiguration('mask_source'),
            'robot_state_publisher': 'false',
        }.items())
    follower = Node(package='warrior_nav_core', executable='lane_follower',
                    name='lane_follower', output='screen',
                    parameters=[{'use_sim_time': False, 'enabled': False}])
    mission = Node(package='warrior_nav_core', executable='lane_mission',
                   name='lane_mission', output='screen',
                   parameters=[{'use_sim_time': False,
                                'waypoint_file': LaunchConfiguration('nml_waypoint_file')}])
    return LaunchDescription([*declared, navigation, lanes, follower, mission])

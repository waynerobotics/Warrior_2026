#!/usr/bin/env python3
"""
Real-robot counterpart of swerve_gps_nav_sim.launch.py.

Same localization / obstacle / Nav2 pipeline as the simulation, with the
Gazebo plant and simulated sensors replaced by the real ones:

  Gazebo + ros2_control (sim)  ->  warrior_swerve_teleop.launch.py
                                   (ros2_control + warrior_driver + Xbox pad)
  Gazebo lidar /unilidar/cloud ->  unitree_l2_lidar (UDP, 192.168.1.62)
  warrior_mti680g_sim          ->  xsens_mti_ros2_driver  (/imu/data, /gnss/pvt)
                                   + xsens_gnss_adapter   (/gnss, /gnss/velocity)
  Gazebo camera                ->  realsense2_camera (/camera/camera/..., launch_camera:=true)

Defaults are conservative for a physical robot:
  * navigation:=false          sensors + EKFs + obstacle scan only; drive with the
                               pad and check /odometry/global in RViz first.
  * autostart_waypoints:=false even with navigation:=true, the GPS mission only
                               starts when explicitly requested.

The joystick stays live and wins: with use_twist_mux:=true (default) the pad
(/cmd_vel_joy) and Nav2 (/cmd_vel) go through twist_mux, pad first. Hold the
deadman to take over at once; release it and Nav2 resumes after 0.5 s.

Prerequisites (see warrior_bringup/README.md, "Real GPS navigation"):
  * Host NIC on the lidar subnet: 192.168.1.2/24 (lidar is 192.168.1.62).
  * MTi-680G antenna with open sky; indoors there is no fix and
    navigation:=true times out waiting for /odometry/gps.
"""

import math

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription,
    OpaqueFunction, RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml

USE_SIM_TIME = 'false'


def share(package, *parts):
    return PathJoinSubstitution([FindPackageShare(package), *parts])


def include(package, filename, arguments):
    return GroupAction(actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share(package, 'launch', filename)),
        launch_arguments=arguments.items(),
    )])


def _setup(context):
    def flag(name):
        value = LaunchConfiguration(name).perform(context).lower()
        if value not in ('true', 'false'):
            raise ValueError(f'{name} must be true or false')
        return value == 'true'

    # The local EKF owns odom -> base_footprint; wheel odometry is still published.
    controllers = RewrittenYaml(
        source_file=LaunchConfiguration('controller_params_file'),
        param_rewrites={
            'swerve_drive_controller.ros__parameters.enable_odom_tf': 'false',
        },
        convert_types=True,
    )
    mux = flag('use_twist_mux')
    robot = include('warrior_bringup', 'warrior_swerve_teleop.launch.py', {
        'joy_dev': LaunchConfiguration('joy_dev'),
        'launch_driver': LaunchConfiguration('launch_driver'),
        # Our own launch_rviz would otherwise be forwarded into the include and
        # open a second RViz (warrior.real.rviz); this file opens its own view.
        'launch_rviz': 'false',
        'controller_params_file': controllers,
        **({'cmd_vel_topic': '/cmd_vel_joy', 'publish_stamped': 'false'} if mux else {}),
    })
    lidar = include('unitree_l2_lidar', 'unitree_l2.launch.py', {
        'params_file': LaunchConfiguration('lidar_params_file'),
    })
    xsens = Node(
        package='xsens_mti_ros2_driver', executable='xsens_mti_node',
        name='xsens_mti_node', output='screen',
        parameters=[LaunchConfiguration('xsens_params_file')],
    )
    gnss_adapter = Node(
        package='warrior_localization', executable='xsens_gnss_adapter',
        name='xsens_gnss_adapter', output='screen',
        parameters=[{'antenna_frame': 'gnss_antenna_frame', 'enu_frame': 'gnss_enu'}],
    )
    localization = include('warrior_localization', 'gps_sim.launch.py', {
        'use_sim_time': USE_SIM_TIME,
        'use_wheel_odometry': LaunchConfiguration('use_wheel_odometry'),
        'params_file': LaunchConfiguration('ekf_params_file'),
    })
    obstacle_scan = Node(
        package='warrior_nav_core', executable='ground_obstacle_scan',
        name='navigation_obstacle_scan', output='screen',
        parameters=[{
            'use_sim_time': False,
            'target_frame': 'base_footprint',
            'ground_height': 0.0,
            'min_height': 0.15, 'max_height': 1.5,
            'range_min': 0.9, 'range_max': 15.0,
            'angle_min': -math.pi, 'angle_max': math.pi,
            'angle_increment': math.pi / 180.0,
            'scan_time': 0.1,
            'use_inf': True,
        }],
        remappings=[('cloud_in', '/unilidar/cloud'), ('scan', '/navigation/scan')],
    )
    rviz = Node(
        package='rviz2', executable='rviz2', name='nav2_rviz', output='screen',
        arguments=['-d', share('warrior_bringup', 'rviz', 'warrior.gps_nav_real.rviz')],
        parameters=[{'use_sim_time': False}],
    )
    # Pad and Nav2 are arbitrated before the controller; see twist_mux_real.yaml.
    # Without the mux only Nav2 goes through the stamper (pad publishes stamped).
    stamper = Node(
        package='twist_stamper', executable='twist_stamper',
        name='nav2_twist_stamper', output='screen',
        parameters=[{'frame_id': 'base_footprint', 'use_sim_time': False}],
        remappings=[('cmd_vel_in', '/cmd_vel_mux' if mux else '/cmd_vel'),
                    ('cmd_vel_out', '/cmd_vel_stamped')],
    )
    twist_mux = Node(
        package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
        parameters=[LaunchConfiguration('twist_mux_params_file'), {'use_sim_time': False}],
        remappings=[('cmd_vel_out', '/cmd_vel_mux')],
    )
    actions = [robot, lidar, xsens, gnss_adapter, localization, obstacle_scan]
    if flag('launch_camera'):
        # Same arguments as `pixi run launch-realsense`.
        actions.append(include('realsense2_camera', 'rs_launch.py', {
            'align_depth.enable': 'true',
            'publish_tf': 'false',
        }))
    if mux:
        actions += [twist_mux, stamper]

    if not flag('navigation'):
        if flag('launch_rviz'):
            actions.append(rviz)
        return actions

    navigation = include('nav2_bringup', 'navigation_launch.py', {
        'use_sim_time': USE_SIM_TIME,
        'params_file': LaunchConfiguration('params_file'),
        'autostart': 'false',
        'use_composition': 'False',
    })
    readiness = Node(
        package='warrior_bringup', executable='wait_for_nav_ready.py',
        name='wait_for_nav_ready', output='screen',
        parameters=[{
            'odom_topic': '/odometry/local',
            'global_frame': 'map',
            'robot_base_frame': 'base_footprint',
            'scan_topic': '/navigation/scan',
            'gps_odom_topic': '/odometry/gps',
            'timeout_sec': ParameterValue(
                LaunchConfiguration('nav_ready_timeout'), value_type=float),
        }],
    )
    activate = Node(
        package='warrior_bringup', executable='activate_nav2.py',
        name='activate_nav2', output='screen',
        parameters=[{
            'timeout_sec': ParameterValue(
                LaunchConfiguration('nav2_activation_timeout'), value_type=float),
            'discovery_settle_sec': 2.0,
        }],
    )
    mission = []
    if flag('launch_rviz'):
        mission.append(rviz)
    if flag('autostart_waypoints'):
        mission.append(Node(
            package='warrior_nav_core', executable='nav2_gps_waypoint_follower',
            name='nav2_gps_waypoint_follower', output='screen',
            parameters=[{
                'use_sim_time': False,
                'waypoint_file': LaunchConfiguration('waypoint_file'),
                'conversion_mode': 'from_ll',
                'global_frame': 'map',
                'robot_base_frame': 'base_footprint',
                'from_ll_service': '/fromLL',
                'navsat_odom_topic': '/odometry/gps',
                'costmap_topic': '/global_costmap/costmap',
                'intermediate_goal_distance': ParameterValue(
                    LaunchConfiguration('intermediate_goal_distance'), value_type=float),
                'wait_for_action_timeout': 120.0,
            }],
        ))

    def start_navigation(event, _context):
        if event.returncode == 0:
            return [navigation, activate]
        return [EmitEvent(event=Shutdown(
            reason='GPS navigation readiness failed (no GNSS fix or no lidar?)'))]

    def start_mission(event, _context):
        if event.returncode == 0:
            return mission
        return [EmitEvent(event=Shutdown(reason='Nav2 activation failed'))]

    return actions + ([] if mux else [stamper]) + [
        RegisterEventHandler(OnProcessExit(target_action=readiness, on_exit=start_navigation)),
        RegisterEventHandler(OnProcessExit(target_action=activate, on_exit=start_mission)),
        readiness,
    ]


def generate_launch_description():
    arguments = [
        ('use_wheel_odometry', 'true',
         'Fuse wheel velocities; false uses MTi-680G GNSS velocity and IMU instead'),
        ('navigation', 'false',
         'Start Nav2 after localization and lidar are ready (needs a GNSS fix)'),
        ('autostart_waypoints', 'false',
         'With navigation:=true, start the YAML GPS mission after Nav2 activates'),
        ('launch_rviz', 'true', 'Launch the GPS navigation RViz view'),
        ('joy_dev', '0', 'Joystick device ID'),
        ('launch_driver', 'true',
         'Start warrior_driver; false when it runs separately (pixi run launch-driver)'),
        ('use_twist_mux', 'true',
         'Arbitrate pad and Nav2 with twist_mux (pad wins); false = both publish directly'),
        ('twist_mux_params_file', share('warrior_bringup', 'config', 'twist_mux_real.yaml'),
         'twist_mux topics / priorities / timeouts'),
        ('nav_ready_timeout', '180.0', 'Wait for localization and lidar (seconds)'),
        ('nav2_activation_timeout', '90.0', 'Wait for Nav2 activation (seconds)'),
        ('intermediate_goal_distance', '20.0',
         'Subgoal distance; keep below half the global costmap width minus margin'),
        ('waypoint_file',
         share('warrior_nav_core', 'config', 'igvc2027_no_mans_land_waypoints.yaml'),
         'YAML containing waypoints: latitude, longitude, yaw (ENU radians)'),
        ('params_file', share('warrior_nav_core', 'config', 'nav2_gps_sim_params.yaml'),
         'Nav2 mapless GPS parameters (use_sim_time is rewritten to false)'),
        ('ekf_params_file', share('warrior_localization', 'config', 'gps_sim_ekf.yaml'),
         'Dual EKF / navsat tuning; same MTi-680G topic contract as the simulator'),
        ('controller_params_file',
         share('warrior_control', 'config', 'warrior_controllers_real.yaml'),
         'Controller YAML; odometry TF is disabled so the local EKF owns it'),
        ('launch_camera', 'true',
         'Start the RealSense D435i (false when something else already runs it)'),
        ('lidar_params_file', share('unitree_l2_lidar', 'config', 'unitree_l2.yaml'),
         'Unitree L2 driver parameters'),
        ('xsens_params_file', share('warrior_bringup', 'config', 'xsens_mti680g_real.yaml'),
         'Xsens MTi driver parameters (never writes device configuration)'),
    ]
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=description)
          for name, default, description in arguments],
        OpaqueFunction(function=_setup),
    ])

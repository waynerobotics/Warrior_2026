#!/usr/bin/env python3
"""
warrior_swerve_teleop.launch.py
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Drive the REAL Warrior swerve robot from an Xbox controller.

Pipeline:

  joy_node  →  teleop_twist_joy  →  /cmd_vel_stamped (TwistStamped)
    →  swerve_drive_controller            (ros2_control)
    →  warrior_system/SwerveTopicBridge   →  /warrior_swerve_command
    →  warrior_driver                     →  USB (drive Arduinos + SPARK MAX steering)

By default this launch file also starts warrior_driver (launch_driver:=true).
To keep the driver running on its own and restart only the upper layers, run
them separately — never both with the driver, or two processes will fight
over the USB ports:

  pixi run launch-driver     # terminal 1: warrior_driver only (calibrates once per SPARK power-up)
  pixi run launch-teleop     # terminal 2: this file with launch_driver:=false launch_rviz:=true

Prerequisites:
  * Robot powered (12 V on) and all USB connected (expect ~7 /dev/ttyACM*).
  * After a SPARK MAX power-up: wheels set to their calibration pose
    (calib_heading_deg in warrior_driver.yaml: front 0, left +30, right -30 deg).
    While the SPARKs stay powered, warrior_driver reuses the saved calibration
    (calibrate:=true forces a new one).
  * Xbox controller paired BEFORE launch — joy_node blocks waiting for it.

Usage:
  ros2 launch warrior_bringup warrior_swerve_teleop.launch.py                       # with driver
  ros2 launch warrior_bringup warrior_swerve_teleop.launch.py launch_driver:=false  # without

Pad mapping is the same as main's warrior.real.launch.py (pixi run
launch-teleop): hold RB (teleop_twist_joy's default enable button 5) to drive;
left stick = forward/back (axis 1) + sideways (axis 0), right stick
horizontal = yaw (axis 3); scales 1.0 m/s, 1.0 m/s, 2.0 rad/s.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    desc_pkg = FindPackageShare('warrior_description')
    control_pkg = FindPackageShare('warrior_control')
    driver_pkg = FindPackageShare('warrior_driver')

    # ------------------------------------------------------------------ args
    # Default: the pad drives the controller directly. GPS / lane bringups set
    # /cmd_vel_joy + unstamped so twist_mux can arbitrate it against Nav2.
    cmd_vel_topic_arg = DeclareLaunchArgument(
        'cmd_vel_topic', default_value='/cmd_vel_stamped',
        description='Pad velocity output topic')
    publish_stamped_arg = DeclareLaunchArgument(
        'publish_stamped', default_value='true',
        description='Pad publishes TwistStamped (true) or Twist (false, for twist_mux)')

    joy_dev_arg = DeclareLaunchArgument(
        'joy_dev', default_value='0',
        description='Joystick device ID (usually 0)')
    joy_dev = LaunchConfiguration('joy_dev')

    launch_driver_arg = DeclareLaunchArgument(
        'launch_driver', default_value='true',
        description='Start warrior_driver here; false when it runs separately '
                    '(pixi run launch-driver)')

    calibrate_arg = DeclareLaunchArgument(
        'calibrate', default_value='false',
        description='warrior_driver: recalibrate even if the SPARK MAXes stayed powered')

    # Off by default: the GPS / lane bringups include this file and open
    # their own RViz. pixi run launch-teleop turns it on (as main's
    # swerve_drive.real.launch.py does).
    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz', default_value='false',
        description='Open RViz (warrior.real.rviz) once the swerve controller is active')

    # Real-robot description: loads the warrior_system/SwerveTopicBridge
    # ros2_control hardware (NOT the gazebo plugin).
    xacro_file = PathJoinSubstitution([desc_pkg, 'urdf', 'warrior.urdf.xacro'])
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    # The GPS bringup passes a rewritten copy with enable_odom_tf=false.
    controller_params_arg = DeclareLaunchArgument(
        'controller_params_file',
        default_value=PathJoinSubstitution(
            [control_pkg, 'config', 'warrior_controllers_real.yaml']),
        description='ros2_control controller YAML')
    controllers_yaml = LaunchConfiguration('controller_params_file')

    # Same teleop_twist_joy parameters as main's warrior.real.launch.py, so the
    # pad behaves identically under launch-teleop and launch-gps-real.
    teleop_params = {
        'frame': 'base_footprint',  # swerve_drive_controller rejects any other frame_id
        'axis_linear.x': 1,
        'axis_linear.y': 0,
        'axis_angular.yaw': 3,
        'scale_linear.x': 1.0,
        'scale_linear.y': 1.0,
        'scale_angular.yaw': 2.0,
    }

    # -------------------------------------------------------- control + driver

    # ros2_control: owns the SwerveTopicBridge hardware + the controllers.
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[{'robot_description': robot_description}, controllers_yaml],
        remappings=[('~/robot_description', '/robot_description')],
        output='both',
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '120'],
        output='screen',
    )

    swerve_drive_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['swerve_drive_controller', '--controller-manager-timeout', '120'],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', PathJoinSubstitution(
            [FindPackageShare('warrior_bringup'), 'rviz', 'warrior.real.rviz'])],
        parameters=[{'robot_description': robot_description}],
    )

    # Hardware driver — owns the USB serial connections. Skipped with
    # launch_driver:=false when warrior_driver is already running on its own.
    warrior_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([driver_pkg, 'launch', 'warrior_driver.launch.py'])),
        launch_arguments={'calibrate': LaunchConfiguration('calibrate')}.items(),
        condition=IfCondition(LaunchConfiguration('launch_driver')),
    )

    # --------------------------------------------------------------- joystick

    # joy_node — reads the Xbox controller, publishes sensor_msgs/Joy.
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[{'device_id': ParameterValue(joy_dev, value_type=int)}],
    )

    # teleop_twist_joy — Joy → TwistStamped on /cmd_vel_stamped (or a plain Twist
    # on cmd_vel_topic with publish_stamped:=false, e.g. into twist_mux).
    teleop_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_node',
        output='screen',
        parameters=[teleop_params, {'publish_stamped_twist': ParameterValue(
            LaunchConfiguration('publish_stamped'), value_type=bool)}],
        remappings=[('cmd_vel', LaunchConfiguration('cmd_vel_topic'))],
    )

    return LaunchDescription([
        joy_dev_arg,
        launch_driver_arg,
        calibrate_arg,
        launch_rviz_arg,
        cmd_vel_topic_arg,
        publish_stamped_arg,
        controller_params_arg,
        robot_state_publisher,
        controller_manager,
        joint_state_broadcaster_spawner,
        # Bring up swerve_drive_controller only after the broadcaster is active.
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[swerve_drive_controller_spawner],
            )
        ),
        # RViz after the controller is active, like main's swerve_drive.real.launch.py.
        # The condition sits on the handler, not on the rviz Node: the handler
        # is registered while this file's launch arguments are in scope, but
        # on_exit runs later in the including file's scope, where a parent's
        # launch_rviz:=true (e.g. swerve_gps_nav_real) would open a second RViz.
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=swerve_drive_controller_spawner,
                on_exit=[rviz],
            ),
            condition=IfCondition(LaunchConfiguration('launch_rviz')),
        ),
        warrior_driver,
        joy_node,
        teleop_node,
    ])

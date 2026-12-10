#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):

    namespace = LaunchConfiguration("namespace").perform(context)

    # ---- FIX use_sim_time (convert string → bool) ----
    use_sim_time_raw = LaunchConfiguration("use_sim_time").perform(context)
    use_sim_time = (use_sim_time_raw.lower() == "true")

    controller_type = LaunchConfiguration("controller_type").perform(context)

    warrior_description_pkg = FindPackageShare("warrior_description")
    
    warrior_control_pkg = FindPackageShare("warrior_control")

    warrior_driver_pkg = FindPackageShare("warrior_driver")

    world_name = LaunchConfiguration("world_name").perform(context)

    xacro_file = PathJoinSubstitution([warrior_description_pkg, "urdf", "gzsim.urdf.xacro"])
    robot_description = Command(["xacro ", xacro_file])

    # Choose controller
    if controller_type == "diff_drive_controller":
        controller_file = "diff_drive.gazebo.launch.py"
    else:
        controller_file = "swerve_drive.real.launch.py"

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([warrior_control_pkg, "launch", controller_file])
        ),
        launch_arguments={
            "use_sim_time": str(use_sim_time).lower(),
            "robot_description": robot_description,
            "world_name": world_name,
        }.items()
    )

    # Hardware driver (owns USB serial to drive Arduinos + SPARK MAXes)
    warrior_driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([warrior_driver_pkg, "launch", "warrior_driver.launch.py"])
        ),
    )

    # Joy node
    joy_node = Node(
        package="joy",
        executable="joy_node",
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )

    # Teleop node
    teleop = Node(
        package="teleop_twist_joy",
        executable="teleop_node",
        name="teleop_twist_joy",
        parameters=[
            {
            "publish_stamped_twist": True,
            "frame": "base_footprint",  # swerve_drive_controller rejects any other frame_id
            "use_sim_time": use_sim_time,
            "axis_linear.x": 1,
            "axis_linear.y": 0,
            "axis_angular.yaw": 3,
            "scale_linear.x": 1.0,
            "scale_linear.y": 1.0,
            "scale_angular.yaw": 2.0
        }],
        remappings=[
            ("cmd_vel", "/cmd_vel_stamped" if controller_type == "swerve_drive_controller"
             else "/diff_drive_controller/cmd_vel")
        ],
        output="screen",
    )

    return [
        # warrior_driver_launch,
        controller_launch,
        joy_node,
        teleop,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="warrior"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),  # real robot: no /clock publisher
        DeclareLaunchArgument("controller_type", default_value="swerve_drive_controller"),
        DeclareLaunchArgument("world_name", default_value="competition.world"),
        
        OpaqueFunction(function=launch_setup),
    ])

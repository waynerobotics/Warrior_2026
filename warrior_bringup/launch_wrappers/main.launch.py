#!/usr/bin/env python3
"""
Master launch file for Warrior robot bringup.

This file provides a unified entry point for launching all robot configurations:
- Simulated Swerve drive robot (IGVC competition world)
- Simulated Differential drive robot (empty world)
- Real Warrior hardware

Usage examples:
  ros2 launch warrior_bringup main.launch.py robot_type:=swerve_sim
  ros2 launch warrior_bringup main.launch.py robot_type:=swerve_sim world_name:=empty.world
  ros2 launch warrior_bringup main.launch.py robot_type:=diff_sim world_name:=competition.world
  ros2 launch warrior_bringup main.launch.py robot_type:=warrior_real

Supported robot_type values:
  - swerve_sim: Simulated swerve-drive Warrior robot (default world: competition.world)
  - diff_sim: Simulated differential-drive Warrior robot (default world: empty.world)
  - warrior_real: Real Warrior robot hardware
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare


def launch_robot(context, *args, **kwargs):
    """
    Conditional launch based on robot_type argument.
    This function is called after all launch arguments are resolved.
    """
    robot_type = LaunchConfiguration('robot_type').perform(context)
    world_name = LaunchConfiguration('world_name').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    launch_gui = LaunchConfiguration('launch_gui').perform(context)
    launch_rviz = LaunchConfiguration('launch_rviz').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context)
    
    launch_actions = []
    
    # ===================== SWERVE SIMULATION =====================
    if robot_type == 'swerve_sim':
        pkg_warrior_control = FindPackageShare('warrior_control')
        swerve_launcher = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg_warrior_control, "launch", "swerve_drive.gazebo.launch.py"])
            ),
            launch_arguments={
                'world_name': world_name,
                'use_sim_time': use_sim_time,
                'launch_gui': launch_gui,
                'launch_rviz': launch_rviz,
            }.items(),
        )
        launch_actions.append(swerve_launcher)
    
    # ===================== DIFFERENTIAL SIMULATION =====================
    elif robot_type == 'diff_sim':
        pkg_warrior_control = FindPackageShare('warrior_control')
        diff_launcher = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg_warrior_control, "launch", "diff_drive.gazebo.launch.py"])
            ),
            launch_arguments={
                'world_name': world_name,
                'use_sim_time': use_sim_time,
            }.items(),
        )
        launch_actions.append(diff_launcher)
    
    # ===================== REAL WARRIOR HARDWARE =====================
    elif robot_type == 'warrior_real':
        pkg_warrior_bringup = FindPackageShare('warrior_bringup')
        warrior_real_launcher = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg_warrior_bringup, "launch", "warrior.launch.py"])
            ),
            launch_arguments={
                'use_sim_time': 'false',
                'namespace': namespace,
            }.items(),
        )
        launch_actions.append(warrior_real_launcher)
    
    else:
        raise ValueError(
            f"Unknown robot_type: '{robot_type}'. "
            "Must be one of: swerve_sim, diff_sim, warrior_real"
        )
    
    return launch_actions


def generate_launch_description():
    """Generate the launch description."""
    
    return LaunchDescription([
        # ===================== LAUNCH ARGUMENTS =====================
        DeclareLaunchArgument(
            'robot_type',
            default_value='swerve_sim',
            description='Type of robot to launch. Options: swerve_sim, diff_sim, warrior_real',
            choices=['swerve_sim', 'diff_sim', 'warrior_real']
        ),
        DeclareLaunchArgument(
            'world_name',
            default_value='competition.world',
            description='Name of the Gazebo world file. '
                        'Defaults: competition.world (swerve_sim), empty.world (diff_sim). '
                        'Ignored for real robot launches.'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time (true for simulation, false for real hardware)',
            choices=['true', 'false']
        ),
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Namespace for robot (typically empty or /robot1 for multi-robot setup)'
        ),
        DeclareLaunchArgument(
            'launch_gui',
            default_value='true',
            description='Launch a simulator GUI when supported'
        ),
        DeclareLaunchArgument(
            'launch_rviz',
            default_value='true',
            description='Launch RViz when supported'
        ),
        
        # ===================== OPAQUE FUNCTION FOR CONDITIONAL LAUNCH =====================
        # OpaqueFunction allows runtime decision-making based on argument values
        OpaqueFunction(function=launch_robot),
    ])

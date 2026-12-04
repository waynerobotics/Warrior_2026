#!/usr/bin/env python3
"""IGVC 2027 Self Drive test scenarios in Gazebo, scored by the referee.

Each scenario (rules III.5 qualification, III.6 functions, III.7 full course)
has its own world with props; the referee starts the run, publishes the
instruction and scores it from ground truth.

  ros2 launch warrior_bringup igvc2027_selfdrive.launch.py scenario:=fiii2_left_turn
  ros2 launch warrior_bringup igvc2027_selfdrive.launch.py scenario:=full_course driver:=oracle
  ros2 launch warrior_bringup igvc2027_selfdrive.launch.py driver:=agent \\
      policy:=warrior_selfdrive_eval.vlm_policy:VLMPolicy \\
      policy_params:='{"base_url": "http://localhost:8000/v1", "model": "..."}'

driver: none (drive /cmd_vel yourself), oracle (privileged reference driver),
agent (camera-only policy runner). Scenario list:
  ros2 run warrior_selfdrive_eval dry_run    (also checks each is passable)
"""

import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    'scenario': ('full_course', 'Scenario id (see warrior_selfdrive_eval config/scenarios.json)'),
    'driver': ('none', 'none | oracle | agent'),
    'policy': ('warrior_selfdrive_eval.agent_node:HoldPolicy',
               'driver:=agent policy class, "package.module:Class"'),
    'policy_params': ('{}', 'JSON keyword arguments for the policy class'),
    'policy_rate_hz': ('2.0', 'How often the agent policy is queried'),
    'sign': ('random', 'Sign draw: random, or a variant (stop, soup, igvc, stop_blue); '
                       'comma-separate one per phase for FII.1'),
    'seed': ('-1', 'Random seed for sign draws (-1: random)'),
    'front_camera': ('true', 'Add the level front camera /front_camera/image_raw'),
    'record': ('false', 'Record image/instruction/action episodes'),
    'auto_start': ('true', 'Start the run once the robot is ready'),
    'shutdown_on_finish': ('false', 'Stop the whole launch when the referee finishes'),
    'launch_gui': ('true', 'Gazebo GUI'),
    'launch_rviz': ('false', 'RViz'),
}


def setup(context):
    value = {name: LaunchConfiguration(name).perform(context) for name in ARGS}
    share = Path(get_package_share_directory('warrior_selfdrive_eval'))
    course = json.loads((share / 'config/scenarios.json').read_text())
    if value['scenario'] not in course['scenarios']:
        raise RuntimeError(f'Unknown scenario {value["scenario"]!r}. Choose from: '
                           + ', '.join(course['scenarios']))
    scenario = course['scenarios'][value['scenario']]
    x, y, z, yaw = scenario['spawn']
    world = course['world_name']
    control = Path(get_package_share_directory('warrior_control')) / 'launch'
    sim = {'use_sim_time': True}
    common = dict(scenario=value['scenario'], **sim)
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(control / 'swerve_drive.gazebo.launch.py')),
            launch_arguments={
                'world_name': scenario['world'], 'spawn_x': str(x), 'spawn_y': str(y),
                'spawn_z': str(z), 'spawn_yaw': str(yaw), 'launch_gui': value['launch_gui'],
                'launch_rviz': value['launch_rviz'], 'front_camera': value['front_camera'],
            }.items()),
        # The referee moves props (pedestrian, swapped signs) through this service.
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='selfdrive_set_pose',
             arguments=[f'/world/{world}/set_pose@ros_gz_interfaces/srv/SetEntityPose'],
             output='screen'),
        Node(package='warrior_selfdrive_eval', executable='referee', name='selfdrive_referee',
             output='screen', on_exit=Shutdown(reason='referee exited'),
             parameters=[dict(common, sign=value['sign'], seed=int(value['seed']),
                              auto_start=value['auto_start'] == 'true',
                              shutdown_on_finish=value['shutdown_on_finish'] == 'true')]),
    ]
    cameras = ['camera', 'front_camera'] if value['front_camera'] == 'true' else ['camera']
    if value['driver'] == 'oracle':
        actions.append(Node(package='warrior_selfdrive_eval', executable='oracle',
                            name='selfdrive_oracle', output='screen', parameters=[common]))
    elif value['driver'] == 'agent':
        actions.append(Node(package='warrior_selfdrive_eval', executable='agent',
                            name='selfdrive_agent', output='screen',
                            parameters=[dict(sim, policy=value['policy'],
                                             policy_params=value['policy_params'],
                                             rate_hz=float(value['policy_rate_hz']),
                                             cameras=cameras)]))
    elif value['driver'] != 'none':
        raise RuntimeError(f'driver must be none, oracle or agent, not {value["driver"]!r}')
    if value['record'] == 'true':
        actions.append(Node(package='warrior_selfdrive_eval', executable='recorder',
                            name='selfdrive_recorder', output='screen',
                            parameters=[dict(common, cameras=cameras)]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('IGN_IP', '127.0.0.1'),
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        *[DeclareLaunchArgument(name, default_value=default, description=text)
          for name, (default, text) in ARGS.items()],
        OpaqueFunction(function=setup),
    ])

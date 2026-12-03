"""Real-robot lane detection: RealSense D435i -> neural_engine -> lane clouds.

    realsense2_camera (colour + depth aligned to colour, 640x480 @ 30 Hz)
      /camera/camera/color/image_raw ------------------> multitask_node
      /camera/camera/aligned_depth_to_color/image_raw -+
      /camera/camera/color/camera_info ----------------+-> lane_segmentation
    /ai/seg_mask ---------------------------------------+
      -> /perception/lane_points, pothole_points, lane_free_points,
         lane_mask, lane_debug (green overlay)

The camera TF (base_footprint -> camera_color_optical_frame) comes from the
URDF, so the driver runs with publish_tf:=false. This launch starts its own
robot_state_publisher for that; pass robot_state_publisher:=false when
warrior_swerve_teleop.launch.py (pixi run launch-real) is already running.

Usage:
  pixi run launch-lane-real
  ros2 launch warrior_bringup lane_detection.real.launch.py mask_source:=classic
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

CAM = '/camera/camera'  # rs_launch.py camera_namespace/camera_name


def generate_launch_description():
    robot_description = ParameterValue(Command(['xacro ', PathJoinSubstitution(
        [FindPackageShare('warrior_description'), 'urdf', 'warrior.urdf.xacro'])]), value_type=str)
    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])),
        condition=IfCondition(LaunchConfiguration('launch_camera')),
        launch_arguments={
            'align_depth.enable': 'true',
            'publish_tf': 'false',
            'enable_sync': 'true',
            'rgb_camera.color_profile': LaunchConfiguration('color_profile'),
            'depth_module.depth_profile': LaunchConfiguration('depth_profile'),
        }.items())
    lanes = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('warrior_lane_detection'), 'launch', 'lane_segmentation.launch.py'])),
        launch_arguments={
            'use_sim_time': 'false',
            'mask_source': LaunchConfiguration('mask_source'),
            'image_topic': f'{CAM}/color/image_raw',
            'depth_topic': f'{CAM}/aligned_depth_to_color/image_raw',
            'camera_info_topic': f'{CAM}/color/camera_info',
        }.items())
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               output='screen', condition=IfCondition(LaunchConfiguration('robot_state_publisher')),
               parameters=[{'robot_description': robot_description}])
    return LaunchDescription([
        DeclareLaunchArgument('mask_source', default_value='neural',
                              description="'neural' (neural_engine) or 'classic'"),
        DeclareLaunchArgument('launch_camera', default_value='true',
                              description='Start realsense2_camera here'),
        DeclareLaunchArgument('robot_state_publisher', default_value='true',
                              description='false if launch-real already publishes the URDF TF'),
        DeclareLaunchArgument('color_profile', default_value='640,480,30'),
        DeclareLaunchArgument('depth_profile', default_value='640,480,30'),
        rsp, realsense, lanes,
    ])

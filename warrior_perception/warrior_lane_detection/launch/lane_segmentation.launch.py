"""Lane segmentation: neural_engine mask (default) or classic white test.

mask_source:=neural  starts neural_engine/multitask_node on the same camera,
                     and lane_segmentation projects its ai/seg_mask onto the
                     ground (depth + TF) for the Nav2 lane_layer.
mask_source:=classic hand-tuned brightness / top-hat test, no TensorRT needed.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def neural_engine_node(context, use_sim_time):
    """Look up neural_engine only when it is used: it is built separately
    (pixi run build-perception), so mask_source:=classic must not need it."""
    if LaunchConfiguration('mask_source').perform(context) != 'neural':
        return []
    share = get_package_share_directory('neural_engine')
    engine = (LaunchConfiguration('engine_path').perform(context)
              or os.path.join(share, 'models', 'resnet18.engine'))
    return [Node(package='neural_engine', executable='multitask_node', name='multitask_node',
                 output='screen',
                 parameters=[os.path.join(share, 'config', 'multitask.yaml'), {
                     'use_sim_time': use_sim_time,
                     'engine_path': engine,
                     'image_topic': LaunchConfiguration('image_topic'),
                     'seg_topic': '/ai/seg_mask',
                     'detections_topic': '/ai/detections',
                     # lane_segmentation's depth ground test removes sky and
                     # robot body; the engine's fixed row crops would cut near lanes.
                     'sky_zone_frac': 0.0,
                     'robot_body_frac': 1.0,
                 }])]


def generate_launch_description():
    mask_source = LaunchConfiguration('mask_source')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
            [FindPackageShare('warrior_lane_detection'), 'config', 'lane_segmentation.yaml'])),
        DeclareLaunchArgument('mask_source', default_value='neural',
                              description="'neural' (neural_engine) or 'classic'"),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('engine_path', default_value='',
                              description='TensorRT engine built on this Jetson (trtexec); '
                                          'empty = neural_engine/models/resnet18.engine'),
        OpaqueFunction(function=neural_engine_node, args=[use_sim_time]),
        Node(package='warrior_lane_detection', executable='lane_segmentation',
             name='lane_segmentation', output='screen',
             parameters=[LaunchConfiguration('params_file'), {
                 'use_sim_time': use_sim_time,
                 'mask_source': mask_source,
                 'image_topic': LaunchConfiguration('image_topic'),
                 'neural_mask_topic': '/ai/seg_mask',
                 'depth_topic': LaunchConfiguration('depth_topic'),
                 'camera_info_topic': LaunchConfiguration('camera_info_topic'),
             }]),
    ])

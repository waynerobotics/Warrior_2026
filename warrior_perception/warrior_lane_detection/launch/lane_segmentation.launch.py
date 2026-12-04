"""Lane segmentation: classic white test (default) or neural_engine mask.

mask_source:=classic hand-tuned brightness / top-hat test, no TensorRT needed.
                     Default, used by the Gazebo and Isaac simulations.
mask_source:=neural  starts neural_engine/multitask_node on the same camera,
                     and lane_segmentation projects its ai/seg_mask onto the
                     ground (depth + TF) for the Nav2 lane_layer. Used on the
                     real robot (lane_detection.real.launch.py). neural_engine
                     needs CUDA + TensorRT: pixi run build-perception.
"""
import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def lane_nodes(context, use_sim_time):
    mask_source = LaunchConfiguration('mask_source').perform(context)
    actions = []
    if mask_source == 'neural':
        try:
            share = get_package_share_directory('neural_engine')
        except PackageNotFoundError:
            raise RuntimeError(
                "mask_source:=neural needs neural_engine, which is not installed: build it "
                "with 'pixi run build-perception', or use mask_source:=classic") from None
        engine = (LaunchConfiguration('engine_path').perform(context)
                  or os.path.join(share, 'models', 'resnet18.engine'))
        actions.append(Node(
            package='neural_engine', executable='multitask_node', name='multitask_node',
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
            }]))
    # Optional second file with a few overrides (e.g. Isaac's lower contrast).
    extra = LaunchConfiguration('extra_params_file').perform(context)
    extra_params = [extra] if extra else []
    actions.append(Node(
        package='warrior_lane_detection', executable='lane_segmentation',
        name='lane_segmentation', output='screen',
        parameters=[LaunchConfiguration('params_file'), *extra_params, {
            'use_sim_time': use_sim_time,
            'mask_source': mask_source,
            'image_topic': LaunchConfiguration('image_topic'),
            'neural_mask_topic': '/ai/seg_mask',
            'depth_topic': LaunchConfiguration('depth_topic'),
            'camera_info_topic': LaunchConfiguration('camera_info_topic'),
        }]))
    return actions


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
            [FindPackageShare('warrior_lane_detection'), 'config', 'lane_segmentation.yaml'])),
        DeclareLaunchArgument('extra_params_file', default_value='',
                              description='Optional overrides applied after params_file'),
        DeclareLaunchArgument('mask_source', default_value='classic',
                              description="'neural' (neural_engine) or 'classic'"),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('engine_path', default_value='',
                              description='TensorRT engine built on this Jetson (trtexec); '
                                          'empty = neural_engine/models/resnet18.engine'),
        OpaqueFunction(function=lane_nodes, args=[use_sim_time]),
    ])

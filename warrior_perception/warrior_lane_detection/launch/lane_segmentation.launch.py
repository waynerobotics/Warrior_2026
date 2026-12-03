"""Lane segmentation: neural_engine mask (default) or classic white test.

mask_source:=neural  starts neural_engine/multitask_node on the same camera,
                     and lane_segmentation projects its ai/seg_mask onto the
                     ground (depth + TF) for the Nav2 lane_layer.
mask_source:=classic hand-tuned brightness / top-hat test, no TensorRT needed.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mask_source = LaunchConfiguration('mask_source')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    neural = IfCondition(PythonExpression(["'", mask_source, "' == 'neural'"]))
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
            [FindPackageShare('warrior_lane_detection'), 'config', 'lane_segmentation.yaml'])),
        DeclareLaunchArgument('mask_source', default_value='neural',
                              description="'neural' (neural_engine) or 'classic'"),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('engine_path', default_value=PathJoinSubstitution(
            [FindPackageShare('neural_engine'), 'models', 'resnet18.engine']),
            description='TensorRT engine built on this Jetson (trtexec)'),
        Node(package='neural_engine', executable='multitask_node', name='multitask_node',
             output='screen', condition=neural,
             parameters=[PathJoinSubstitution(
                 [FindPackageShare('neural_engine'), 'config', 'multitask.yaml']), {
                 'use_sim_time': use_sim_time,
                 'engine_path': LaunchConfiguration('engine_path'),
                 'image_topic': LaunchConfiguration('image_topic'),
                 'seg_topic': '/ai/seg_mask',
                 'detections_topic': '/ai/detections',
                 # lane_segmentation's depth ground test removes sky and robot
                 # body; the engine's fixed row crops would cut near lanes.
                 'sky_zone_frac': 0.0,
                 'robot_body_frac': 1.0,
             }]),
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

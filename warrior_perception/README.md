# warrior_perception

Umbrella for Warrior 2026 perception drivers + processing nodes:
360° camera, Unitree L2 LiDAR, neural inference, camera↔LiDAR fusion.

Jetson bring-up / driver / network detail → [PERCEPTION_SETUP.md](PERCEPTION_SETUP.md).

## Sub-packages

| Package | Build | Executable(s) / launch | Purpose |
| --- | --- | --- | --- |
| [unitree_l2_lidar](../third_party/unitree_l2_lidar/) | `ament_cmake` | `unitree_l2.launch.py` | Launch + config wrapper around upstream `unitree_lidar_ros2_node`. |
| [unilidar_sdk2/](../third_party/unilidar_sdk2/) | vendored | provides `unitree_lidar_ros2` | Unitree SDK (C++ lib + ROS 2 driver; the upstream ROS 1 driver is removed). Cloned from `github.com/unitreerobotics/unilidar_sdk2`. |
| [insta360_camera](insta360_camera/) | `ament_cmake` | `insta360_node` · `insta360.launch.py` | C++ V4L2 driver for Insta360 X4/X5 in UVC/webcam mode → `camera/image_raw`. |
| [neural_engine](neural_engine/) | `ament_cmake` | `multitask_node`, `seg_viz_node` · `multitask.launch.py` | TensorRT multitask net (ResNet18): image → `ai/seg_mask` (lane) + `ai/detections`. Engine is per-Jetson, rebuilt with `trtexec`. |
| [warrior_lane_detection](warrior_lane_detection/) | `ament_python` | `lane_segmentation` · `lane_segmentation.launch.py` | Lane mask → ground-projected lane / pothole / free clouds (depth + TF) for the Nav2 `lane_layer`. Mask from `neural_engine` (default) or a classic white test. |
| [omnivision](omnivision/) | `ament_python` | see node table · `perception.launch.py` | 360° camera + LiDAR fusion: textured clouds, depth maps, overlays, mask-filtered obstacle clouds/scans, yaw-calibration GUIs. |

## Data flow

```mermaid
flowchart LR
  CAM[insta360_node<br/>Insta360 X4/X5 UVC] -->|camera/image_raw| NE
  CAM -->|camera/image_raw| OV
  LID[unitree_lidar_ros2<br/>Unitree L2] -->|/unilidar/cloud| OV
  NE[neural_engine<br/>multitask_node] -->|ai/seg_mask| OV
  NE -->|ai/detections| OUT1[Detection2DArray]
  subgraph OV[omnivision]
    F[fusion] --> PC[textured pointcloud<br/>depth map / overlay]
    M2P[mask_to_pointcloud] --> OBP[obstacle_pointcloud]
    M2L[mask_to_laserscan] --> SCAN[LaserScan]
  end
```

## omnivision nodes

| Executable | Role |
| --- | --- |
| `fusion` | Project LiDAR into camera → textured pointcloud, depth map, image overlay, lane pointcloud |
| `mask_to_pointcloud` | Seg mask + LiDAR + image → obstacle PointCloud2 (+ debug/textured) |
| `mask_to_laserscan` | Seg mask + LiDAR → obstacle LaserScan (+ debug overlay) |
| `transformation_reconfigure` | Apply/store camera↔LiDAR yaw transform params |
| `transformation_calibrator` | OpenCV trackbar calibration UI |
| `transformation_gui` | PyQt5 slider calibration UI |

## Lane detection

`lane_segmentation.launch.py` has two lane-pixel sources:

| `mask_source` | Used by | Needs |
|---|---|---|
| `classic` (default) | Gazebo and Isaac simulations | nothing extra (hand-tuned brightness / top-hat threshold) |
| `neural` | real robot (`lane_detection.real.launch.py`, `igvc2027_lane_mission_real.launch.py`) | `neural_engine` (`pixi run build-perception`, CUDA + TensorRT); the launch stops with an error if it is not installed |

With `mask_source:=neural` it starts `multitask_node` + `lane_segmentation`:

```
camera/image_raw ─► multitask_node ─► /ai/seg_mask (1280x640, same stamp)
camera/image_raw + depth + /ai/seg_mask ─► lane_segmentation
    ─► /perception/lane_points, pothole_points, lane_free_points, lane_mask
```

`lane_segmentation` only projects the network mask onto the ground (depth
+ TF, ±`ground_tolerance` of base_footprint) and splits potholes by shape.
The engine's fixed sky / robot-body row crops are turned off in this launch
because the ground test already handles them. Args: `engine_path:=`
(default `share/neural_engine/models/resnet18.engine`, FP16, build it per Jetson:
`trtexec --onnx=models/resnet18.onnx --saveEngine=models/resnet18.engine --fp16`), `image_topic:=`.
`igvc2027_lane_mission.launch.py` forwards `mask_source` (default `classic`).

## Build

```bash
pixi run build-perception
```

The normal `pixi run build` builds the camera and LiDAR packages but skips
`neural_engine` and its dependent `omnivision` package. The perception task
adds both and expects CUDA + TensorRT from the host (JetPack on Jetson).

Jetson TensorRT engine build, version matrix, and tuning → [PERCEPTION_SETUP.md](PERCEPTION_SETUP.md).

## Launch

```bash
pixi shell
```

Then, inside that shell:

```bash
ros2 launch omnivision perception.launch.py          # full pipeline: cam + lidar + neural_engine + fusion
# individual pieces:
ros2 launch unitree_l2_lidar unitree_l2.launch.py
ros2 launch insta360_camera insta360.launch.py
ros2 launch neural_engine multitask.launch.py engine_path:=/opt/warrior/models/resnet18_fp16.engine
```

The omnivision calibration GUIs run in the same Pixi shell:

```bash
ros2 run omnivision transformation_calibrator   # OpenCV trackbar UI
ros2 run omnivision transformation_gui          # PyQt5 slider UI
```

## Unitree L2 network

Main L2 is at `192.168.1.62`; backup is at `192.168.123.110`.
Host NIC (`enp2s0`) needs `192.168.1.2/24` for the main unit.
Full `nmcli` setup and backup-swap instructions are in [PERCEPTION_SETUP.md](PERCEPTION_SETUP.md).

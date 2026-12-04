# warrior_simulation

Gazebo and Isaac Sim environments and robot simulation for Warrior. See the
[workspace README](../README.md) for the overall robot/teleop overview.

## Contents

| Sub-package | Build | Holds |
| --- | --- | --- |
| [warrior_gazebo](warrior_gazebo/) | `ament_cmake` | Sim worlds (`worlds/`) + SDF models (`models/`). No nodes/launch — see its [README](warrior_gazebo/README.md) for the full worlds + models tables. |
| [igvc2027](igvc2027/) | Course generator | Shared georeferenced AutoNav geometry, materials, GPS targets and references. |
| [igvc2027_selfdrive](igvc2027_selfdrive/) | Course generator | IGVC 2027 Self Drive road network on P37 and one Gazebo world per rules test (Q.1–Q.4, FI–FVII, full course). |
| [warrior_selfdrive_eval](warrior_selfdrive_eval/) | `ament_python` | Self Drive referee (scores runs against the rules from ground truth), reference driver, camera-only policy runner for VLA/VLM agents, episode recorder. See its [README](warrior_selfdrive_eval/README.md). |
| [warrior_isaac](warrior_isaac/) | Isaac Sim 5.1 + ROS adapter | USD course, physical Warrior articulation, lidar/IMU/encoder sensors and GPS navigation; requires an existing Isaac installation. |
| [warrior_mti680g_sim](warrior_mti680g_sim/) | `ament_cmake` | Xsens MTi-680G simulation: adapts Gazebo's native IMU and NavSat sensors to `/imu/data`, a NavSatFix and the antenna-point ENU velocity, with rates, mounting and noise from `warrior_description/config/mti680g.yaml`. See its [README](warrior_mti680g_sim/README.md). |

## Stack

The locked Pixi environment supplies **ROS 2 Humble** + **Gazebo Fortress
(Ignition)** on Linux x86_64 and ARM64. It is not Gazebo Classic or
Garden/Harmonic/Ionic; `gz_ros2_control` is pinned to Fortress on Humble.

## How worlds are launched

Worlds are not launched from this package. `warrior_bringup` sim launches
take a `world_name:=` arg and load the matching file from
`warrior_gazebo/worlds/`.

Run the commands below inside `pixi shell`, after `pixi run build`.

```mermaid
flowchart LR
  BR[warrior_bringup<br/>main.launch.py robot_type:=swerve_sim] --> SS[swerve_sim.launch.py]
  SS --> CTL[warrior_control<br/>swerve_drive.gazebo.launch.py]
  CTL -->|sets GZ_SIM_RESOURCE_PATH<br/>→ warrior_gazebo/models| GZ[ros_gz_sim<br/>+ world_name]
  WG[(warrior_gazebo<br/>worlds/ + models/)] --> GZ
```

```bash
# full sim (default world per robot_type):
ros2 launch warrior_bringup main.launch.py robot_type:=swerve_sim
ros2 launch warrior_bringup main.launch.py robot_type:=diff_sim world_name:=competition.world

# direct:
ros2 launch warrior_bringup swerve_sim.launch.py world_name:=empty.world
ros2 launch warrior_bringup diff_sim.launch.py   world_name:=competition.world
```

Default worlds: `competition.world` (swerve_sim), `empty.world` (diff_sim).
Full world list →
[warrior_gazebo/README.md](warrior_gazebo/README.md).

## Build

```bash
pixi run build
```

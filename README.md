# Warrior 2026

ROS 2 stack for Wayne Robotics' 2026 IGVC entry. The Pixi lock targets Linux
`x86_64` and `aarch64` with **ROS 2 Humble** + **Gazebo Fortress**.

<table>
  <tr>
    <td width="50%"><img src="docs/images/igvc2027_gazebo_course.jpg" alt="Warrior in the Gazebo IGVC 2027 AutoNav course"></td>
    <td width="50%"><img src="docs/images/igvc2027_rviz_nml.jpg" alt="RViz: Nav2 costmap and planned path through the no-man's-land drums"></td>
  </tr>
  <tr>
    <td align="center"><sub>Full lap in Gazebo: lanes, then the no-man's-land GPS targets (<code>pixi run launch-igvc2027-gazebo</code>)</sub></td>
    <td align="center"><sub>RViz: Nav2 costmap and planned path through the no-man's-land drums</sub></td>
  </tr>
  <tr>
    <td width="50%"><img src="docs/images/igvc2027_isaac_lane.jpg" alt="Warrior following the lane in Isaac Sim"></td>
    <td width="50%"><img src="docs/images/igvc2027_isaac_lane_detection.jpg" alt="Lane detection on the Isaac RealSense camera, detected white line in green"></td>
  </tr>
  <tr>
    <td align="center"><sub>Lane mission in Isaac Sim (<code>pixi run launch-igvc2027-isaac</code>)</sub></td>
    <td align="center"><sub>Lane detection on the simulated RealSense: detected white line in green</sub></td>
  </tr>
</table>

## Quick start

The development environment is managed by [Pixi](https://pixi.sh). Do not
source an apt-installed ROS environment before running these commands.

```bash
# One-time Pixi installation (skip when `pixi --version` already works)
curl -fsSL https://pixi.sh/install.sh | bash
export PATH="${HOME}/.pixi/bin:${PATH}"

git clone git@github.com:waynerobotics/Warrior_2026.git
cd Warrior_2026
pixi install
pixi run build
pixi run launch-sim
```

The committed [pixi.lock](pixi.lock) contains the ROS 2 Humble environment for
`linux-64` and `linux-aarch64`. Its Python 3.12 packages live in
`.pixi/envs/default/`, and the ROS overlay lives in `install/pixi/`.
Isaac Sim uses a separate optional `isaac` environment with Python 3.11 and
Isaac Sim 5.1.0, available on `linux-64` NVIDIA RTX workstations. Project setup
does not modify `/opt/ros`, apt sources, or a shared Isaac installation.

Everyday commands use `pixi run <task>`. Pixi reuses `pixi.lock` while it
matches `pixi.toml` and can update it when dependencies change. Keep the
lockfile in Git so fresh installs share the same resolved versions. Use
`pixi update` for intentional dependency upgrades; `--locked` is optional
for CI or checks that must fail when the manifest and lockfile disagree.

| Command | Purpose |
|---|---|
| `pixi run build` | Build the base stack, excluding TensorRT perception packages. |
| `pixi run test` | Rebuild and run the ROS tests. |
| `pixi run launch-sim` | Build and launch the default swerve simulation for manual driving. |
| `pixi run launch-nav-sim` | Build and launch the swerve simulation with mapless, odom-relative Nav2. |
| `pixi run launch-gps-sim` | Build and launch MTi-680G GPS/IMU navigation with wheel odometry, lidar avoidance and a waypoint mission. |
| `pixi run launch-igvc2027-gazebo` | Full Gazebo lap: starts on the east lane, follows the lanes (classic lane mask), drives the four no-man's-land GPS targets, then follows the lanes back. |
| `pixi run launch-igvc2027-gazebo-gps-waypoint` | Gazebo P37 course, GPS mission only: starts at the no-man's-land entrance and drives the four GPS targets. |
| `pixi run launch-igvc2027-selfdrive scenario:=<id> driver:=<none\|oracle\|agent>` | IGVC 2027 Self Drive tests (Q.1–Q.4, FI–FVII, full course) in Gazebo, scored by a referee; `driver:=agent` runs a camera-only VLA/VLM policy ([guide](warrior_simulation/warrior_selfdrive_eval/README.md)). |
| `pixi run install-isaac` | Install the separate, pinned Isaac Sim environment on a Linux x86_64 GPU workstation. |
| `pixi run configure-isaac` | Open NVIDIA's interactive EULA prompt once before launching Isaac through ROS. |
| `pixi run launch-igvc2027-isaac` | Full Isaac Sim lap, same as `launch-igvc2027-gazebo`. |
| `pixi run launch-igvc2027-isaac-gps-waypoint` | Isaac Sim, GPS mission only: starts at the no-man's-land entrance and drives the four GPS targets with simulated sensors. |
| `pixi run inspect-igvc2027-isaac` | Inspect the matching Isaac course without starting a robot mission. |
| `pixi run launch-real` | Build and launch real-robot Xbox teleoperation. |
| `pixi run launch-gps-real` | Real robot: teleop + Unitree L2 lidar + Xsens MTi-680G + the GPS simulation's EKF pipeline; `navigation:=true` adds Nav2 ([guide](warrior_bringup/README.md#real-gps-navigation)). |
| `pixi run build-perception` | Build `neural_engine` + `omnivision`; requires host CUDA and TensorRT. |
| `pixi shell` | Open an activated shell for arbitrary `ros2`/`colcon` commands. |

The same environment also runs in Docker (`docker compose -f docker/compose.yaml up -d`,
then `docker exec -it warrior warrior <task>`); see [docker/README.md](docker/README.md).

For keyboard controls and sending a navigation goal from RViz or the command
line, see the [bringup simulation guide](warrior_bringup/README.md#simulation-workflows).

For Isaac, run `pixi run install-isaac`, then `pixi run configure-isaac` in a
terminal before the first launch. The configure task presents NVIDIA's actual
EULA prompt for the user to review and accept; setup does not accept it
automatically. This separate step is required because ROS launch cannot answer
the interactive prompt. Launchers select `.pixi/envs/isaac/` automatically;
a global Isaac installation is not used. See the
[Isaac setup guide](warrior_simulation/warrior_isaac/README.md) for details.

GPS waypoint navigation supports **with wheel odometry** (default) and
**without wheel odometry**. After `pixi run build`, launch the full updated
IGVC 2027 map without wheel odometry in either simulator:

```bash
# Gazebo: full updated IGVC 2027 map
pixi run ros2 launch warrior_bringup igvc2027_autonav.launch.py use_wheel_odometry:=false

# Isaac Sim: full updated IGVC 2027 map
pixi run ros2 launch warrior_bringup igvc2027_isaac_nav.launch.py use_wheel_odometry:=false
```

Change `false` to `true` in either command to enable wheel odometry.
`swerve_gps_nav_sim.launch.py` uses the smaller schematic no-man's-land map.
Both simulators model one Xsens MTi-680G
RTK GNSS/INS; without wheel odometry, GNSS velocity and IMU measurements supply
local motion while GNSS position corrects the global pose. Sensor assumptions
and topic contracts are documented in the [localization guide](warrior_localization/README.md).

The [IGVC 2027 course guide](warrior_simulation/igvc2027/README.md) includes
simulator previews, geographic provenance, generated GPS targets and editing instructions.
The [Self Drive course guide](warrior_simulation/igvc2027_selfdrive/README.md) covers the
road network and per-test worlds for the Self Drive challenge.

The test task reports the repository's existing lint/test debt instead of
hiding it; the migration baseline is not yet a green test suite.

Native execution already has host networking, display, and device visibility.
Real hardware still needs normal host permissions (for example `dialout` for
serial and access to video/input devices). Jetson inference uses the CUDA and
TensorRT supplied by JetPack and must be validated on the target Jetson. See
[warrior_scripts/README.md](warrior_scripts/README.md) for workflow details and
[warrior_bringup/README.md](warrior_bringup/README.md) for launch choices.

## System layout

```mermaid
flowchart LR
    subgraph INPUT["Input"]
        JOY[warrior_joy]
        NAV[warrior_navigation]
        PERC[warrior_perception]
    end

    subgraph BRAIN["Estimation & Control"]
        LOC[warrior_localization]
        CTRL[warrior_control]
    end

    subgraph PLANT["Plant"]
        SIM[warrior_simulation]
        HW[warrior_hardware]
    end

    DESC[warrior_description]
    BRINGUP[warrior_bringup]
    MSGS[warrior_msgs]

    JOY -->|cmd_vel| CTRL
    NAV -->|cmd_vel| CTRL
    CTRL -->|joint cmds| HW
    CTRL -->|joint cmds| SIM
    HW -->|joint states, sensors| LOC
    SIM -->|joint states, sensors| LOC
    PERC -->|clouds, detections| NAV
    LOC -->|odom, tf| NAV
    DESC -.->|URDF| SIM
    DESC -.->|URDF| CTRL
    BRINGUP -.->|launches| BRAIN
    BRINGUP -.->|launches| PLANT
    BRINGUP -.->|launches| INPUT
    MSGS -.->|types| BRAIN
    MSGS -.->|types| PLANT
```

## Packages

| Package | What it does | README |
|---|---|---|
| [warrior_bringup](warrior_bringup/) | Top-level launchers (sim, real) + systemd unit | [README](warrior_bringup/README.md) |
| [warrior_control](warrior_control/) | Swerve / diff drive controllers, kinematics | [README](warrior_control/README.md) |
| [warrior_costmap_plugins](warrior_navigation/warrior_costmap_plugins/) | Nav2 costmap layers: `LaneLayer` (camera lane lines at the highest passable cost, potholes at a lower one, so the planner drives over a pothole before crossing a line) | [README](warrior_navigation/warrior_costmap_plugins/README.md) |
| [warrior_nav_controllers](warrior_navigation/warrior_nav_controllers/) | Nav2 controller plugins: `HolonomicPurePursuit` (swerve pure pursuit using vx/vy; no in-place rotation or U-turns) | [README](warrior_navigation/warrior_nav_controllers/README.md) |
| [warrior_description](warrior_description/) | URDF / xacro / meshes | [README](warrior_description/README.md) |
| [warrior_hardware](warrior_hardware/) | `ros2_control` HW interface + USB driver for swerve Arduinos and SPARK MAXes | [README](warrior_hardware/README.md) |
| [warrior_joy](warrior_joy/) | Gamepad → cmd_vel | [README](warrior_joy/README.md) |
| [warrior_localization](warrior_localization/) | EKF, SLAM, sensor fusion | [README](warrior_localization/README.md) |
| [warrior_mti680g_sim](warrior_simulation/warrior_mti680g_sim/) | MTi-680G IMU/GNSS noise, covariance, and Gazebo sensor adapter | [README](warrior_simulation/warrior_mti680g_sim/README.md) |
| [warrior_msgs](warrior_msgs/) | Custom message definitions | [README](warrior_msgs/README.md) |
| [warrior_navigation](warrior_navigation/) | Navigation directory (not a package): `warrior_nav_core`, `warrior_costmap_plugins`, `warrior_nav_controllers` | [README](warrior_navigation/README.md) |
| [warrior_nav_core](warrior_navigation/warrior_nav_core/) | Nav2 params/launch, lane follower, lane mission, GPS waypoints | [README](warrior_navigation/warrior_nav_core/README.md) |
| [warrior_perception](warrior_perception/) | Perception model harness, Lidar SDK, Omnivision, RGB-D white-lane segmentation (`warrior_lane_detection`) | [README](warrior_perception/README.md) |
| [warrior_scripts](warrior_scripts/) | Pixi activation + dev helpers | [README](warrior_scripts/README.md) |
| [warrior_selfdrive_eval](warrior_simulation/warrior_selfdrive_eval/) | IGVC 2027 Self Drive referee, reference driver and VLA/VLM policy runner | [README](warrior_simulation/warrior_selfdrive_eval/README.md) |
| [warrior_simulation](warrior_simulation/) | Gazebo worlds + SDF models | [README](warrior_simulation/README.md) |

## Where things live

- **Launch anything** → [warrior_bringup](warrior_bringup/README.md)
- **Install / first-time setup** → [warrior_scripts](warrior_scripts/README.md)
- **Robot kinematics & math** → [warrior_control](warrior_control/README.md)
- **Sim worlds** → [warrior_simulation](warrior_simulation/README.md)
- **Real-hw control flow** → [warrior_hardware](warrior_hardware/README.md)
- **Lidar / cameras / perception** → [warrior_perception](warrior_perception/README.md)

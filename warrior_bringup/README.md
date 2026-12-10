# warrior_bringup

Top-level launchers. Pick a robot type, get a running stack.
See the [workspace README](../README.md) for the whole-system picture.

## Quick Start

Run `pixi run build` once, then enter `pixi shell` before using the
`ros2` commands below. The top-level Pixi tasks cover the common cases directly.
Before the first Isaac launch on a Linux x86_64 NVIDIA RTX workstation, run
`pixi run install-isaac`, then `pixi run configure-isaac` in a terminal.
Installation creates `.pixi/envs/isaac/` with Python 3.11 and
Isaac Sim 5.1.0, separate from the ROS Humble/Python 3.12 environment. The
launch commands select it automatically. The configure task presents NVIDIA's
actual EULA prompt; the user must review and accept it before the first ROS
launch, which cannot handle the interactive prompt. Setup does not accept it
automatically.

| Goal | Command |
|---|---|
| Manual swerve simulation | `pixi run launch-sim` |
| Autonomous swerve simulation | `pixi run launch-nav-sim` |
| GPS waypoint simulation | `pixi run launch-gps-sim` |
| 2027 AutoNav full lap (lanes + no-man's-land), Gazebo | `pixi run launch-igvc2027-gazebo` |
| 2027 AutoNav GPS mission only (four no-man's-land targets), Gazebo | `pixi run launch-igvc2027-gazebo-gps-waypoint` |
| 2027 AutoNav full lap, Isaac | `pixi run launch-igvc2027-isaac` |
| 2027 AutoNav GPS mission only, Isaac | `pixi run launch-igvc2027-isaac-gps-waypoint` |
| Real swerve teleop | `pixi run launch-real` |
| **Drive real swerve (Xbox)** | `pixi run launch-driver`, then `pixi run launch-teleop` (or one-shot `pixi run launch-real`) |
| Swerve sim | `ros2 launch warrior_bringup swerve_sim.launch.py` |
| Swerve sim + Nav2 | `ros2 launch warrior_bringup swerve_nav_sim.launch.py` |
| Real Warrior (ros2_control only) | `ros2 launch warrior_control swerve_drive.real.launch.py` |

These commands reuse the committed `pixi.lock` while it matches `pixi.toml`.
Pixi can update the lockfile when dependencies change; review and commit those
changes with the manifest. See the [environment guide](../README.md#quick-start).

## Simulation workflows

The [full IGVC 2027 course](../warrior_simulation/igvc2027/README.md) is available
in both Gazebo and Isaac. `igvc2027_autonav.launch.py` uses its generated spawn
profile and four GPS targets, with the GPS navigation pipeline described below.
`igvc2027_isaac_nav.launch.py` starts the matching Isaac articulation, wheel
drives, lidar, IMU, encoder odometry and GPS adapter, then the same EKFs and
Nav2 mission. Its default view follows the robot. See the
[Isaac guide](../warrior_simulation/warrior_isaac/README.md) for installation,
headless runs and transport details. Run one simulator at a time in the same
ROS domain because both publish the robot's normal topics and clock.

After `pixi run build`, launch the full updated map without wheel odometry:

```bash
# Gazebo: full updated IGVC 2027 map
pixi run ros2 launch warrior_bringup igvc2027_autonav.launch.py use_wheel_odometry:=false

# Isaac Sim: full updated IGVC 2027 map
pixi run ros2 launch warrior_bringup igvc2027_isaac_nav.launch.py use_wheel_odometry:=false
```

Change `false` to `true` in either command to enable wheel odometry.
The `swerve_gps_nav_sim.launch.py` examples below use the smaller schematic
no-man's-land map.

### Manual keyboard driving

Start the base simulation:

```bash
pixi run launch-sim
```

Then, in a second terminal in the repository, run:

```bash
pixi run ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p stamped:=true -p frame_id:=base_footprint \
  -r cmd_vel:=/cmd_vel_stamped
```

Keep that terminal focused and use the keys printed there. Releasing a key does
not itself send a stop, so press `k` (or the space bar) to stop immediately;
the simulation controller also stops a stale keyboard command within 0.75 s.

### Autonomous pose goals

Start the simulation and its odom-relative Nav2 stack:

```bash
pixi run launch-nav-sim
```

RViz intentionally opens only after controller odometry, the `odom` to
`base_footprint` transform, and Nav2's `/navigate_to_pose` action server are
ready. It uses the Warrior Orbit/3D profile with the robot, lidar point cloud,
costmap, and planned path. In the RViz toolbar, select **Nav2 Goal**, click the
target position, and drag the arrow to choose the final heading.

The same goal can be sent from another terminal. This example requests a pose
2 m forward from the robot's startup origin:

```bash
pixi run ros2 action send_goal \
  /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: odom}, pose: {position: {x: 2.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}" \
  --feedback
```

This simulation profile is deliberately mapless: goals are expressed in
`odom`, relative to the startup pose, and drift is not globally corrected. It
does not require RViz's **2D Pose Estimate** step. Use the GPS/localization
stack for globally referenced field goals.

Do not start keyboard or joystick teleoperation while `launch-nav-sim` is
controlling the robot. There is currently no command-velocity mux/arbitration,
so two publishers would compete for control.

### GPS waypoints through an open area

```bash
pixi run launch-gps-sim
```

This starts the Warrior at world `(0, -2)` facing north in
`igvc2027_no_mans_land.world`, then runs the GPS YAML mission after sensor
localization, GPS conversion, lidar, and Nav2 are ready. The separate world
is a **simulation approximation** of the four-marker pattern on page 11 of
the [2027 rules](https://gl-systems-technology.net/uploads/3/4/7/2/34727963/igvc_2027_rules_version_7_july_26.pdf).
The schematic has no surveyed GPS coordinates; its 40 m length, 8 m width,
orientation, barrel locations, and waypoint spacing are chosen test geometry.
It models only no-man's-land, not the full AutoNav course.

`igvc2027_no_mans_land_waypoints.yaml` contains entrance `(0, 0)`, interior
`(0, 17)` and `(0, 22)`, and exit `(0, 40)`, converted to latitude/longitude
using the Gazebo WGS84 datum. The 17 m and 18 m legs exceed the simulated
lidar's 15 m range. Barrel rows require obstacle avoidance between targets.
The original `competition.world` and a separate three-point
`no_mans_land_waypoints.yaml` smoke route are retained.

The simulated Xsens MTi-680G publishes `/imu/data`, `/gnss/fix`, and
`/gnss/velocity`. Select either localization mode after building:

```bash
# Wheel velocities + MTi-680G IMU and GNSS position (default).
pixi run ros2 launch warrior_bringup swerve_gps_nav_sim.launch.py use_wheel_odometry:=true

# MTi-680G GNSS velocity + IMU and GNSS position; neither EKF consumes /odom.
pixi run ros2 launch warrior_bringup swerve_gps_nav_sim.launch.py use_wheel_odometry:=false
```

The same switch is forwarded by `igvc2027_autonav.launch.py` and
`igvc2027_isaac_nav.launch.py`. In the mode without wheel odometry,
GNSS velocity is rotated from ENU into the base frame using measured IMU
attitude and corrected for the antenna lever arm before fusion. Nav2 always
uses `/odometry/local`; GPS waypoints still use `/fromLL`. The Gazebo controller
may publish `/odom` for diagnostics in either mode, with its TF disabled so
the EKFs own `map -> odom -> base_footprint`. Ground truth `/odom_gt` is
available for comparison but is not used for navigation.

The [MTi-680G profile](../warrior_description/config/mti680g.yaml) defines the
simulated rates and measurement uncertainty. Defaults assume an RTK fix in
open sky. Mount positions are provisional and should be updated to match the
installed module and single antenna. See the [localization guide](../warrior_localization/README.md)
for sensor topics, frame conventions, and model limitations.
Lidar `/unilidar/cloud` is transformed to the base frame. `ground_obstacle_scan`
fits a bounded local road plane from nearby low lidar returns, then follows
gradual height changes in radial sectors using low measured returns. Obstacles
0.15–1.5 m above that surface become `/navigation/scan` returns, with a limited
extra tolerance at longer ranges. This removes
the inverted sensor's ground-return ring and supports the sloping P37 surface.
The filter uses sensor returns, without querying the terrain map or ground
truth pose. Camera/lane perception is not required for this GPS mission.

Waypoint conversion uses navsat's `/fromLL` service, so GPS targets and the
robot share one coordinate reference. The global planner can traverse unseen
space. Distant GPS destinations become successive goals at most 20 m away,
inside the 80 m rolling global costmap. Nav2 still replans around observed
obstacles. Intermediate endpoints are checked against the current global
costmap and shortened if they land inside a known inflated obstacle. Actual
GPS targets are never relocated. A rejected or failed leg stops the mission and leaves subsequent
waypoints unattempted.

After building, use a custom world and waypoint file with:

```bash
pixi run ros2 launch warrior_bringup swerve_gps_nav_sim.launch.py \
  world_name:=/absolute/path/to/course.world \
  waypoint_file:=/absolute/path/to/waypoints.yaml \
  spawn_x:=0.0 spawn_y:=-2.0 spawn_yaw:=1.5707963267948966
```

Replace the example spawn with coordinates in that world's open area. The
world must supply WGS84 spherical coordinates, ENU axes with `heading_deg=0`,
and the IMU/navsat systems, as `competition.world` does. Fortress's NavSat
velocity output requires this world-axis convention. External models must be on Gazebo's resource path.
Use `launch_gui:=false launch_rviz:=false` for a server-only run, or
`autostart_waypoints:=false` to inspect sensors before sending goals. RViz shows
the GPS targets and route in `map`.

Keep `intermediate_goal_distance` below half the smaller global costmap
dimension minus footprint/inflation margin. Subgoals do not provide global
route search around barriers outside the rolling map. Unknown obstacles can
still invalidate a goal after it is sent; add route waypoints when a mission
requires a particular corridor. Painted course lines
are not lidar obstacles. The MTi-680G sensor model adds measurement noise,
but does not model RTK corrections, multipath, outages, or proprietary INS
behavior; this test does not establish field accuracy or full-course lane compliance.

## Launch files

All `*_sim` / `*_real` wrappers just pre-set `robot_type` on `main.launch.py`.

| File | Starts | Sim/Real |
|---|---|---|
| [warrior_swerve_teleop.launch.py](launch/warrior_swerve_teleop.launch.py) | **one-shot real teleop** — RSP, `ros2_control_node` (SwerveTopicBridge HW), joint_state_broadcaster → swerve_drive_controller, `warrior_driver` (skip with `launch_driver:=false`), joy + teleop_twist_joy | real |
| [main.launch.py](launch/main.launch.py) | dispatcher — branches on `robot_type` (see matrix) | both |
| [swerve_sim.launch.py](launch/swerve_sim.launch.py) | `main` w/ `robot_type:=swerve_sim` | sim |
| [swerve_nav_sim.launch.py](launch_wrappers/swerve_nav_sim.launch.py) | Swerve simulation + Twist stamper + odom-relative Nav2 + Nav2 RViz | sim |
| [swerve_gps_nav_sim.launch.py](launch_wrappers/swerve_gps_nav_sim.launch.py) | Swerve simulation + dual EKF/navsat + mapless GPS Nav2 + YAML mission | sim |
| [swerve_gps_nav_real.launch.py](launch_wrappers/swerve_gps_nav_real.launch.py) | Real teleop + Unitree L2 lidar + Xsens MTi-680G + the same dual EKF/navsat; Nav2/mission opt-in (see [Real GPS navigation](#real-gps-navigation)) | real |
| [igvc2027_lane_mission_real.launch.py](launch_wrappers/igvc2027_lane_mission_real.launch.py) | Real GPS nav + twist_mux + RealSense lane detection + lane following + no-man's-land mission | real |
| [diff_sim.launch.py](launch/diff_sim.launch.py) | `main` w/ `robot_type:=diff_sim` | sim |
| [warrior_real.launch.py](launch/warrior_real.launch.py) | `main` w/ `robot_type:=warrior_real` | real |
| [warrior.launch.py](launch/warrior.launch.py) | legacy differential-drive bringup; controller parameters are disabled (see limitations below) | real |
| [warrior.gazebo.launch.py](launch/warrior.gazebo.launch.py) | DEPRECATED — controller launch + joy + teleop_twist_joy | sim |
| [warrior.real.launch.py](launch/warrior.real.launch.py) | unused variant of teleop (driver include commented out) | real |

> `warrior_real` (via `main`) calls `warrior.launch.py` — **not** the teleop
> file. For Xbox swerve driving use `warrior_swerve_teleop.launch.py` directly.

### Legacy launcher limitations

These older entry points still need migration and are not covered by the
current swerve/GPS simulation runtime checks:

| Entry point | Known problem |
|---|---|
| `diff_sim.launch.py` | Its controller launcher searches for worlds in `warrior_description/worlds`, which does not exist, and references a missing RViz file. |
| `warrior_real.launch.py` / `warrior.launch.py` | Controller YAML is disabled, so controller types cannot load; the RViz path is also missing. Use the swerve entry points in the quick-start table. |

### main.launch.py dispatch

```mermaid
flowchart LR
    M[main.launch.py] -->|swerve_sim| A[warrior_control/swerve_drive.gazebo.launch.py]
    M -->|diff_sim| B[warrior_control/diff_drive.gazebo.launch.py]
    M -->|warrior_real| C[warrior.launch.py]
```

### main.launch.py arguments

| Arg | Default | Choices |
|---|---|---|
| `robot_type` | `swerve_sim` | `swerve_sim`, `diff_sim`, `warrior_real` |
| `world_name` | `competition.world` | any `.world` (swerve world dir = warrior_gazebo) |
| `use_sim_time` | `true` | `true`, `false` |
| `namespace` | (empty) | string (multi-robot) |

`swerve_nav_sim.launch.py` is a dedicated composition rather than a
`main.launch.py` branch. Its useful arguments are `world_name`, `launch_gui`,
`launch_rviz`, `nav_ready_timeout`, `nav2_activation_timeout`,
`nav2_discovery_settle`, `gazebo_gui_delay`, and `params_file`.

## Real swerve teleop pipeline

```mermaid
flowchart LR
    JOY[joy_node] --> TEL[teleop_twist_joy]
    TEL -->|/cmd_vel_stamped TwistStamped| CTRL[swerve_drive_controller]
    CTRL -->|joint cmds| BR[warrior_system/SwerveTopicBridge]
    BR -->|/warrior_swerve_command| DRV[warrior_driver]
    DRV -->|USB| HW[(drive Arduinos + SPARK MAX)]
```

- OWNS `warrior_driver` — do **not** start the driver / `steer_calibration_node` separately.
- Prereqs: 12 V on, ~7 `/dev/ttyACM*` connected, steering calibrated, **Xbox pad paired before launch** (joy_node blocks).
- Pad mapping (same as main's `warrior.real.launch.py`): hold RB; left stick = forward/back + sideways, right stick = yaw. Parameters: `teleop_params` in `warrior_bringup/launch/warrior_swerve_teleop.launch.py`.
- Description: `warrior.urdf.xacro` (real SwerveTopicBridge HW); controllers: `warrior_control/config/warrior_controllers_real.yaml`.

## Real GPS navigation

`pixi run launch-gps-real` (= `swerve_gps_nav_real.launch.py`) runs the
GPS-simulation pipeline on the robot. Only the plant and the sensor drivers
change; localization, obstacle scan and Nav2 are the same nodes and configs.

| Simulation | Real robot | Topics (identical) |
|---|---|---|
| Gazebo + ros2_control | `warrior_swerve_teleop.launch.py` (includes `warrior_driver` + pad) | `/odom`, `/cmd_vel_stamped` |
| Gazebo lidar | `unitree_l2_lidar` (UDP) | `/unilidar/cloud` in `unilidar_lidar` |
| `warrior_mti680g_sim` | `xsens_mti_ros2_driver` ([config](config/xsens_mti680g_real.yaml)) + `warrior_localization/xsens_gnss_adapter` | `/imu/data` in `imu_frame`; `/gnss` in `gnss_antenna_frame`; `/gnss/velocity` in `gnss_enu` |

Safety defaults: `navigation:=false` (sensors + EKFs + RViz only) and
`autostart_waypoints:=false`. Typical sequence:

```bash
pixi run launch-gps-real                                   # drive by pad, watch /odometry/global
pixi run ros2 launch warrior_bringup swerve_gps_nav_real.launch.py navigation:=true
pixi run ros2 launch warrior_bringup swerve_gps_nav_real.launch.py navigation:=true autostart_waypoints:=true \
    waypoint_file:=/path/to/real_waypoints.yaml
```

**Pad vs Nav2 (`use_twist_mux:=true`, default).** The pad publishes
`/cmd_vel_joy` and Nav2 `/cmd_vel`; [twist_mux](config/twist_mux_real.yaml)
picks the pad while the deadman (RB) is held, hands back to Nav2 0.5 s after
release, and `twist_stamper` turns the result into `/cmd_vel_stamped`. With no
input the mux goes quiet and the controller's 0.25 s `cmd_vel_timeout` stops
the robot.

**Full AutoNav lap (real).** `pixi run launch-lane-mission-real
nml_waypoint_file:=/path/to/nml.yaml` (=
[igvc2027_lane_mission_real.launch.py](launch_wrappers/igvc2027_lane_mission_real.launch.py))
adds RealSense lane detection, `lane_follower` and `lane_mission` on top of
`navigation:=true`. The no-man's-land file has no default on purpose: the
simulator's coordinates must never drive the real robot.

Prerequisites:

- **Lidar network.** The main L2 is `192.168.1.62` and streams to
  `192.168.1.2:6201`. The robot NIC is `eno1` (not `enp2s0` as the driver
  comments say). One-off: `sudo ip addr add 192.168.1.2/24 dev eno1`. Persistent:
  `sudo nmcli con modify "Wired connection 1" connection.id "unitree lidar" +ipv4.addresses 192.168.1.2/24 && sudo nmcli con up "unitree lidar"`
  (already applied on the Jetson on 2026-12-09: the eno1 connection is now named
  `unitree lidar` and keeps both 192.168.123.100/24 and 192.168.1.2/24 across reboots).
- **GNSS fix.** Indoors the MTi reports 0 satellites; `/gnss` has
  `status: -1`, `/gnss/velocity` and `/odometry/gps` stay silent, and
  `navigation:=true` times out. Go outside with open sky.
- **Antenna lever arm.** The driver config never writes the device
  (`enable_deviceConfig: false`). The MTi's own INS uses its stored GNSS lever
  arm; set it once in MT Manager to the measured IMU→antenna offset, and keep
  `warrior_description/config/mti680g.yaml` (`imu_xyz`, `antenna_xyz`) in sync
  with the real mounting.
- **Heading.** With the MTi-680G's default `General_RTK` filter profile (no
  magnetometer; the device's current profile was not checked), yaw converges
  only after the robot drives under GNSS. Expect the map heading to settle
  after the first few metres of driving.
- **No RTK corrections yet.** The upstream NTRIP client
  (`third_party/xsens_mti_driver/src/ntrip`) is `COLCON_IGNORE`d: it uses Boost
  APIs removed from our environment. Plain GNSS is metre-level.

## Config

| File | Used by |
|---|---|
| [config/warrior_bridge.yaml](config/warrior_bridge.yaml) | swerve Gazebo bridge (clock, lidar, diagnostic ground truth); `warrior_mti680g_sim` handles GNSS/IMU |
| [config/diff_gz_bridge.yaml](config/diff_gz_bridge.yaml) | diff-drive gz bridge |
| [config/swerve_gz_bridge.yaml](config/swerve_gz_bridge.yaml) / [swerve_rosgz_bridge.yaml](config/swerve_rosgz_bridge.yaml) | per-joint gz cmd_vel bridges (legacy) |

rviz configs in [rviz/](rviz/): `warrior.nav2.rviz`, `warrior.gazebo.rviz`,
`warrior.real.rviz`.

## Launch on boot (systemd)

Shell helpers live in [scripts/](scripts/) alongside the Python nodes:

- [scripts/on_start.sh](scripts/on_start.sh) — enters the locked Pixi environment, sets `ROS_DOMAIN_ID=30`, and launches real teleoperation.
- [scripts/launch_gazebo.sh](scripts/launch_gazebo.sh) — software-GL Gazebo launch (`world_name` arg).

Provision the environment and build as the service user before enabling the
unit; boot should not need to download packages:

```bash
sudo -u fire -H bash -lc 'cd /home/fire/Warrior_2026 && ~/.pixi/bin/pixi install && ~/.pixi/bin/pixi run build'
```

Example unit (`/etc/systemd/system/warrior-2026.service`):

```ini
[Unit]
Description=Warrior 2026 robot stack
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=fire
WorkingDirectory=/home/fire/Warrior_2026
Environment=ROS_DOMAIN_ID=30
ExecStart=/home/fire/Warrior_2026/warrior_bringup/scripts/on_start.sh
Restart=on-failure

[Install]
WantedBy=multi-user.target
```

```bash
sudo systemctl enable --now warrior-2026.service
journalctl -u warrior-2026.service -f
```

> **Gotchas:**
> - The `.sh` helpers in `scripts/` are **not installed** by [CMakeLists.txt](CMakeLists.txt) (only the three Python nodes are). Point the unit at the source path as above.
> - Xbox pad must be paired before the service starts (joy_node blocks).

## Troubleshooting

| Symptom | Fix |
|---|---|
| `Resource not found: warrior_control` | Run `pixi run build`, then use `pixi shell` or `pixi run …`. |
| Teleop sends nothing | controller subscribes `/cmd_vel_stamped` as **TwistStamped** — use `stamped:=true` and remap `cmd_vel:=/cmd_vel_stamped` |
| RViz never opens | Check the launch terminal for a Nav2 activation error; RViz is gated until `/navigate_to_pose` is ready. |
| RViz goal is rejected or never starts | Use the **Nav2 Goal** toolbar tool from `launch-nav-sim`; goals use the `odom` frame and need no **2D Pose Estimate**. |
| Xbox does nothing | hold RB (teleop_twist_joy enable button 5) |
| Gazebo OGRE crash on WSL2 | already patched (`--render-engine ogre`) |

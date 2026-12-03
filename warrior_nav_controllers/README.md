# warrior_nav_controllers

Nav2 controller plugins for Warrior.

## HolonomicPurePursuit

`warrior_nav_controllers::HolonomicPurePursuit` is a pure pursuit controller
for the swerve base. It uses `vy`, which Regulated Pure Pursuit never does.

**Why not RPP or MPPI**

- **RPP** commands only `vx` and `wz`. When the path turns more than about
  45°, it stops and rotates in place (`use_rotate_to_heading`). When the goal
  is behind the robot, it makes a U-turn.
- **MPPI** in the pixi Humble environment (robostack
  `nav2-mppi-controller` 1.1.20) drives away from goals in both `Omni` and
  `DiffDrive` mode, even when the transformed plan is correct.
  - Disabling critics one at a time showed that `PathFollowCritic` and
    `GoalCritic` push the robot away from their targets.
  - This points to a numerical problem in that build, not to tuning.
    Rebuild MPPI against compatible xtensor/xsimd before using it again.

**How it works** (the math is in [pursuit_core.cpp](src/pursuit_core.cpp),
which has no ROS dependencies and is unit-tested):

1. **Path in the robot frame.** The plan is transformed into the robot frame.
   The controller finds the closest path point, searching forward only and
   at most `closest_search_dist` along the path.
2. **Translation.** The carrot is the path point `lookahead` metres along the
   path, with `lookahead = speed × lookahead_time`, clamped to
   [`min_lookahead_dist`, `max_lookahead_dist`]. The robot translates
   straight toward the carrot using `vx` and `vy` together. A goal behind the
   robot means backing up, not a U-turn. A sharp turn means strafing, not an
   in-place stop.
3. **Heading.** Heading is controlled separately:
   `wz = heading_kp × (chord direction)`. The chord runs from the robot's
   projection on the path to the carrot. The robot therefore faces along the
   path, which keeps the camera and lidar pointed where it is going. Within
   `final_heading_dist` of the goal, it turns to the goal orientation
   instead.
4. **Off-axis slowdown.** Travel sideways or backwards relative to the nose
   is slower: speed scales with `cos(travel angle)`, down to
   `off_axis_min_speed_scale`. Strafing is for corrections. The robot does
   not drive long distances into ground its sensors cannot see.
5. **Direction-rate limit (swerve-specific).** The direction of the
   commanded velocity rotates by at most `max_direction_rate`.
   - Every direction change makes all three modules re-steer. In Gazebo,
     a command that kept changing direction left the modules part-way
     through steering. They fought each other and scrubbed, so the robot
     barely moved even though wheel odometry reported 0.3 m/s.
   - A requested change larger than `direction_reset_angle` stops
     translation for one cycle, so the modules re-steer from rest.
6. **Approach and limits.** Near the goal, speed drops linearly inside
   `approach_velocity_scaling_dist`, but never below
   `min_approach_linear_velocity`. Per-axis caps
   (`max_forward_vel`, `max_reverse_vel`, `max_lateral_vel`) scale the whole
   vector, so the direction of travel is kept.
7. **Collision check.** Like RPP, the controller projects the real footprint
   polygon along the command for `max_allowed_time_to_collision` seconds. On a
   lethal cell it throws, so the behaviour tree replans or recovers.

**Parameters**

All parameters go under the controller's plugin name (e.g. `FollowPath.`).
Every double parameter can be changed at runtime with `ros2 param set`.

| Parameter | Default | Meaning |
|---|---|---|
| `desired_linear_vel` | 0.70 | Cruise speed (m/s) along the travel direction |
| `max_forward_vel` / `max_reverse_vel` / `max_lateral_vel` | 0.80 / 0.35 / 0.45 | Per-axis caps (m/s) |
| `max_angular_vel` | 1.0 | Cap on wz (rad/s) |
| `heading_kp` | 1.5 | Heading P-gain |
| `lookahead_time`, `min_lookahead_dist`, `max_lookahead_dist` | 1.5, 0.4, 1.2 | Carrot distance |
| `off_axis_min_speed_scale` | 0.5 | Speed fraction when moving sideways or backwards |
| `max_direction_rate` | 2.0 | Max rotation rate of the velocity direction (rad/s) |
| `direction_reset_angle` | 1.5708 | Larger direction changes stop translation first (rad) |
| `approach_velocity_scaling_dist`, `min_approach_linear_velocity` | 0.6, 0.05 | Goal approach |
| `final_heading_dist` | 0.5 | Switch to goal orientation inside this distance (m) |
| `closest_search_dist` | 2.0 | Forward search window for the closest path point (m) |
| `use_collision_detection`, `max_allowed_time_to_collision` | true, 1.0 | Footprint look-ahead |
| `transform_tolerance` | 0.2 | TF lookup timeout (s) |

Keep the `velocity_smoother` `max_velocity` / `min_velocity` limits outside
these caps. Otherwise the smoother silently clips the command, and clipping
`vx` and `vy` separately changes the direction of travel.

**Debugging**

- `lookahead_point` (`geometry_msgs/PointStamped`, robot base frame) is the
  current carrot.

**Tests**

```bash
pixi run test   # or build with -DBUILD_TESTING=ON and run test_pursuit_core
```

[test_pursuit_core.cpp](test/test_pursuit_core.cpp) covers:

- forward tracking and sideways correction
- goal behind → back up, not a U-turn
- 90° turn → strafe while rotating
- direction-rate limiting and stopping before a reversal
- a jagged path does not swing the heading
- goal approach, goal heading, speed limit

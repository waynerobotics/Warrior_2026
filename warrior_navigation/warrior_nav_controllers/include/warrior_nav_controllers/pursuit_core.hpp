// Holonomic pure pursuit: ROS-free math, unit-tested in test/test_pursuit_core.cpp.
//
// The path is given in the robot frame (x forward, y left). The controller
// translates straight toward a lookahead "carrot" on the path with vx/vy and
// steers the heading independently toward the path direction, so a swerve base
// never has to stop and rotate in place or make a U-turn.
#pragma once

#include <cstddef>
#include <vector>

namespace warrior_nav_controllers
{

struct Point2
{
  double x{0.0};
  double y{0.0};
};

struct Velocity
{
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct PursuitParams
{
  double desired_linear_vel{0.70};    // m/s, speed along the travel direction
  double max_forward_vel{0.80};       // m/s, cap on +vx
  double max_reverse_vel{0.35};       // m/s, cap on -vx (magnitude)
  double max_lateral_vel{0.45};       // m/s, cap on |vy|
  double max_angular_vel{1.0};        // rad/s
  double heading_kp{1.5};             // wz = kp * heading error
  double lookahead_time{1.5};         // s, lookahead = speed * time
  double min_lookahead_dist{0.4};     // m
  double max_lookahead_dist{1.2};     // m
  // Speed scale when travelling sideways or backwards relative to the robot
  // nose (the camera and lidar face forward): 1.0 when moving forward, falling
  // with cos(travel angle) to this floor at 90 deg and beyond.
  double off_axis_min_speed_scale{0.5};
  // Max rotation rate of the commanded velocity vector's direction (rad/s).
  // Swerve modules must re-steer for every direction change; rotating the
  // command faster than they turn makes the wheels fight and scrub.
  double max_direction_rate{2.0};
  // A requested direction change larger than this stops translation for one
  // cycle (modules re-steer from rest) instead of sweeping through it.
  double direction_reset_angle{1.5708};
  double approach_velocity_scaling_dist{0.6};  // m, slow down inside this
  double min_approach_linear_velocity{0.05};   // m/s floor while approaching
  // Within this distance of the goal, steer toward the goal orientation
  // instead of the path direction.
  double final_heading_dist{0.5};
};

// Index of the path point closest to the origin (the robot), searching from
// `start` forward while the cumulative arc length from `start` stays within
// `max_search_dist`. Returns `start` for an empty search window.
std::size_t findClosestIndex(
  const std::vector<Point2> & path, std::size_t start, double max_search_dist);

struct Carrot
{
  Point2 point;
  Point2 start;           // robot's projection onto the path (arc origin)
  double tangent{0.0};    // path direction at the carrot (rad, robot frame)
  // Direction of the chord start -> carrot: the path direction averaged over
  // the lookahead, robust to the jagged 5 cm segments of a grid planner.
  double chord{0.0};
  bool at_end{false};     // carrot clamped to the last path point
};

// Point at arc length `lookahead` past the closest point `from`, linearly
// interpolated between path points. The first segment starts at the robot's
// projection onto the path, so a robot beside the path still looks ahead.
Carrot carrotAtDistance(
  const std::vector<Point2> & path, std::size_t from, double lookahead);

// Lookahead distance for a given speed, clamped to [min, max].
double lookaheadDistance(const PursuitParams & p, double speed);

struct PursuitInput
{
  std::vector<Point2> path;     // robot frame, ordered start -> goal
  std::size_t closest{0};       // from findClosestIndex
  double goal_yaw{0.0};         // goal orientation in the robot frame (rad)
  Velocity previous;            // last command sent (for rate limiting)
  double dt{0.05};              // s since the previous command
  double speed_limit{-1.0};     // m/s, <= 0 means none
};

struct PursuitOutput
{
  Velocity cmd;
  Carrot carrot;
  double lookahead{0.0};
  double goal_dist{0.0};
};

PursuitOutput computeCommand(const PursuitParams & p, const PursuitInput & in);

// Smallest signed difference a - b, wrapped to (-pi, pi].
double angleDiff(double a, double b);

}  // namespace warrior_nav_controllers

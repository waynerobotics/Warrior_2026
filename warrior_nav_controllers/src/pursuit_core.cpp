#include "warrior_nav_controllers/pursuit_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace warrior_nav_controllers
{

namespace
{

double norm(double x, double y) {return std::hypot(x, y);}

// Scale (vx, vy) uniformly so every per-axis cap holds; the direction is kept.
void capVector(const PursuitParams & p, double & vx, double & vy)
{
  double k = 1.0;
  if (vx > p.max_forward_vel && vx > 0.0) {k = std::min(k, p.max_forward_vel / vx);}
  if (vx < -p.max_reverse_vel && vx < 0.0) {k = std::min(k, p.max_reverse_vel / -vx);}
  if (std::abs(vy) > p.max_lateral_vel) {k = std::min(k, p.max_lateral_vel / std::abs(vy));}
  vx *= k;
  vy *= k;
}

}  // namespace

double angleDiff(double a, double b)
{
  return std::remainder(a - b, 2.0 * M_PI);
}

std::size_t findClosestIndex(
  const std::vector<Point2> & path, std::size_t start, double max_search_dist)
{
  if (path.empty() || start >= path.size()) {
    return path.empty() ? 0 : path.size() - 1;
  }
  std::size_t best = start;
  double best_d = norm(path[start].x, path[start].y);
  double arc = 0.0;
  for (std::size_t i = start + 1; i < path.size(); ++i) {
    arc += norm(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
    if (arc > max_search_dist) {
      break;
    }
    const double d = norm(path[i].x, path[i].y);
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

Carrot carrotAtDistance(
  const std::vector<Point2> & path, std::size_t from, double lookahead)
{
  Carrot c;
  if (path.empty()) {
    c.at_end = true;
    return c;
  }
  from = std::min(from, path.size() - 1);

  auto segment_tangent = [&](std::size_t i) {
      // Direction of segment (i-1, i); falls back to the bearing of point i.
      if (i >= 1) {
        const double dx = path[i].x - path[i - 1].x;
        const double dy = path[i].y - path[i - 1].y;
        if (norm(dx, dy) > 1e-6) {return std::atan2(dy, dx);}
      }
      return std::atan2(path[i].y, path[i].x);
    };

  // Start at the robot's projection onto the segment leaving `from`.
  Point2 current = path[from];
  if (from + 1 < path.size()) {
    const Point2 & a = path[from];
    const Point2 & b = path[from + 1];
    const double sx = b.x - a.x;
    const double sy = b.y - a.y;
    const double len2 = sx * sx + sy * sy;
    if (len2 > 1e-12) {
      const double t = std::clamp(-(a.x * sx + a.y * sy) / len2, 0.0, 1.0);
      current = {a.x + t * sx, a.y + t * sy};
    }
  }

  c.start = current;
  auto finish = [&](Carrot & r) {
      const double dx = r.point.x - r.start.x;
      const double dy = r.point.y - r.start.y;
      // A very short chord (goal right here) has no reliable direction.
      r.chord = norm(dx, dy) > 0.1 ? std::atan2(dy, dx) : r.tangent;
      return r;
    };

  double remaining = lookahead;
  for (std::size_t i = from + 1; i < path.size(); ++i) {
    const double sx = path[i].x - current.x;
    const double sy = path[i].y - current.y;
    const double len = norm(sx, sy);
    if (len >= remaining && len > 1e-9) {
      const double f = remaining / len;
      c.point = {current.x + f * sx, current.y + f * sy};
      c.tangent = segment_tangent(i);
      return finish(c);
    }
    remaining -= len;
    current = path[i];
  }
  c.point = path.back();
  c.tangent = segment_tangent(path.size() - 1);
  c.at_end = true;
  return finish(c);
}

double lookaheadDistance(const PursuitParams & p, double speed)
{
  return std::clamp(std::abs(speed) * p.lookahead_time, p.min_lookahead_dist, p.max_lookahead_dist);
}

PursuitOutput computeCommand(const PursuitParams & p, const PursuitInput & in)
{
  PursuitOutput out;
  if (in.path.empty()) {
    return out;
  }
  const Point2 & goal = in.path.back();
  out.goal_dist = norm(goal.x, goal.y);

  const double prev_speed = norm(in.previous.vx, in.previous.vy);
  out.lookahead = lookaheadDistance(p, prev_speed);
  out.carrot = carrotAtDistance(in.path, in.closest, out.lookahead);

  // --- Heading: face along the path (sensors forward), goal yaw at the end.
  const double target_heading =
    out.goal_dist < p.final_heading_dist ? in.goal_yaw : out.carrot.chord;
  const double heading_err = angleDiff(target_heading, 0.0);
  out.cmd.wz = std::clamp(p.heading_kp * heading_err, -p.max_angular_vel, p.max_angular_vel);

  // --- Translation: straight toward the carrot.
  const double cx = out.carrot.point.x;
  const double cy = out.carrot.point.y;
  const double carrot_dist = norm(cx, cy);
  if (carrot_dist < 1e-3) {
    return out;   // on the carrot (i.e. on the goal): rotate only
  }
  const double dir = std::atan2(cy, cx);

  double speed = p.desired_linear_vel;
  if (in.speed_limit > 0.0) {
    speed = std::min(speed, in.speed_limit);
  }
  if (out.goal_dist < p.approach_velocity_scaling_dist && p.approach_velocity_scaling_dist > 0.0) {
    speed = std::max(
      p.min_approach_linear_velocity,
      speed * out.goal_dist / p.approach_velocity_scaling_dist);
    // Never overshoot: no faster than reaching the goal in one lookahead_time.
    speed = std::min(speed, std::max(p.min_approach_linear_velocity,
      out.goal_dist / std::max(p.lookahead_time, 1e-3)));
  }
  // Travelling off the nose (sideways/backwards) is slower: sensors face forward.
  speed *= std::max(p.off_axis_min_speed_scale, std::cos(dir));

  double vx = speed * std::cos(dir);
  double vy = speed * std::sin(dir);
  capVector(p, vx, vy);

  // --- Rate-limit the direction of the velocity vector (swerve re-steer).
  if (prev_speed > 0.02) {
    const double prev_dir = std::atan2(in.previous.vy, in.previous.vx);
    const double d = angleDiff(dir, prev_dir);
    if (std::abs(d) > p.direction_reset_angle) {
      vx = 0.0;   // stop translating; modules re-steer from rest next cycle
      vy = 0.0;
    } else {
      const double max_step = p.max_direction_rate * std::max(in.dt, 0.0);
      if (std::abs(d) > max_step) {
        const double new_dir = prev_dir + std::copysign(max_step, d);
        // Slow down by how far the command still points from the carrot.
        const double mag = norm(vx, vy) * std::max(0.0, std::cos(d - std::copysign(max_step, d)));
        vx = mag * std::cos(new_dir);
        vy = mag * std::sin(new_dir);
        capVector(p, vx, vy);
      }
    }
  }

  out.cmd.vx = vx;
  out.cmd.vy = vy;
  return out;
}

}  // namespace warrior_nav_controllers

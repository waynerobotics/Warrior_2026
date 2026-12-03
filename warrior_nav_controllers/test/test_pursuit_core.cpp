#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "warrior_nav_controllers/pursuit_core.hpp"

using warrior_nav_controllers::Carrot;
using warrior_nav_controllers::Point2;
using warrior_nav_controllers::PursuitInput;
using warrior_nav_controllers::PursuitParams;
using warrior_nav_controllers::Velocity;
using warrior_nav_controllers::carrotAtDistance;
using warrior_nav_controllers::computeCommand;
using warrior_nav_controllers::findClosestIndex;

namespace
{

// Straight line from (x0, y0) in direction `heading`, `length` m, 5 cm spacing
// (the global planner's resolution).
std::vector<Point2> line(double x0, double y0, double heading, double length)
{
  std::vector<Point2> pts;
  for (double s = 0.0; s <= length + 1e-9; s += 0.05) {
    pts.push_back({x0 + s * std::cos(heading), y0 + s * std::sin(heading)});
  }
  return pts;
}

PursuitInput input(std::vector<Point2> path, Velocity previous = {})
{
  PursuitInput in;
  in.path = std::move(path);
  in.closest = findClosestIndex(in.path, 0, 2.0);
  in.previous = previous;
  in.dt = 0.05;
  return in;
}

double speed(const Velocity & v) {return std::hypot(v.vx, v.vy);}

}  // namespace

TEST(FindClosest, PicksNearestWithinWindow)
{
  const auto path = line(-1.0, 0.3, 0.0, 4.0);   // passes 0.3 m left of the robot
  const auto i = findClosestIndex(path, 0, 2.0);
  EXPECT_NEAR(path[i].x, 0.0, 0.026);
}

TEST(FindClosest, DoesNotJumpPastSearchWindow)
{
  // Path comes back near the robot after a long excursion; the window keeps
  // the index on the nearby, earlier part.
  std::vector<Point2> path = line(1.0, 0.0, 0.0, 3.0);      // 1..4 m ahead
  const auto back = line(4.0, 0.0, M_PI, 4.0);              // returns through the robot
  path.insert(path.end(), back.begin(), back.end());
  const auto i = findClosestIndex(path, 0, 2.0);
  EXPECT_LT(i, 61u);   // stays within the first 2 m of arc
}

TEST(Carrot, InterpolatesAlongPath)
{
  const auto path = line(0.0, 0.0, 0.0, 3.0);
  const Carrot c = carrotAtDistance(path, 0, 1.03);
  EXPECT_NEAR(c.point.x, 1.03, 1e-6);
  EXPECT_NEAR(c.point.y, 0.0, 1e-9);
  EXPECT_NEAR(c.tangent, 0.0, 1e-9);
  EXPECT_FALSE(c.at_end);
}

TEST(Carrot, ClampsToGoal)
{
  const auto path = line(0.0, 0.0, M_PI / 2, 0.5);
  const Carrot c = carrotAtDistance(path, 0, 1.0);
  EXPECT_TRUE(c.at_end);
  EXPECT_NEAR(c.point.y, 0.5, 1e-6);
  EXPECT_NEAR(c.tangent, M_PI / 2, 1e-6);
}

TEST(Command, StraightAheadDrivesForward)
{
  PursuitParams p;
  const auto out = computeCommand(p, input(line(0, 0, 0.0, 5.0), {0.7, 0, 0}));
  EXPECT_NEAR(out.cmd.vx, p.desired_linear_vel, 1e-6);
  EXPECT_NEAR(out.cmd.vy, 0.0, 1e-6);
  EXPECT_NEAR(out.cmd.wz, 0.0, 1e-6);
}

TEST(Command, OffsetPathCorrectsSidewaysWithoutTurning)
{
  // Path parallel to the robot, 0.3 m to the left: strafe in, keep heading.
  PursuitParams p;
  const auto out = computeCommand(p, input(line(-0.5, 0.3, 0.0, 5.0)));
  EXPECT_GT(out.cmd.vx, 0.3);
  EXPECT_GT(out.cmd.vy, 0.05);
  EXPECT_NEAR(out.cmd.wz, 0.0, 1e-6);
}

TEST(Command, GoalBehindBacksUpInsteadOfUTurn)
{
  // Path straight behind the robot: translate backward immediately (no stop,
  // no forward arc) while the heading turns toward the travel direction.
  PursuitParams p;
  const auto out = computeCommand(p, input(line(0, 0, M_PI, 5.0)));
  EXPECT_LT(out.cmd.vx, -0.1);
  EXPECT_GE(out.cmd.vx, -p.max_reverse_vel - 1e-9);
  EXPECT_NEAR(out.cmd.vy, 0.0, 1e-6);
  EXPECT_NEAR(std::abs(out.cmd.wz), p.max_angular_vel, 1e-6);
}

TEST(Command, SharpTurnKeepsTranslating)
{
  // Path leaves 90 deg to the left: RPP would stop and rotate in place; here
  // the robot strafes left and rotates at the same time.
  PursuitParams p;
  const auto out = computeCommand(p, input(line(0, 0, M_PI / 2, 5.0)));
  EXPECT_GT(out.cmd.vy, 0.1);
  EXPECT_GT(out.cmd.wz, 0.5);
  EXPECT_LE(out.cmd.vy, p.max_lateral_vel + 1e-9);
}

TEST(Command, OffAxisTravelIsSlower)
{
  PursuitParams p;
  const auto fwd = computeCommand(p, input(line(0, 0, 0.0, 5.0)));
  const auto side = computeCommand(p, input(line(0, 0, M_PI / 2, 5.0)));
  EXPECT_LT(speed(side.cmd), speed(fwd.cmd));
  EXPECT_NEAR(speed(side.cmd), p.desired_linear_vel * p.off_axis_min_speed_scale, 1e-6);
}

TEST(Command, DirectionChangeIsRateLimited)
{
  // Moving forward at speed, path suddenly 60 deg left: the command rotates by
  // at most max_direction_rate * dt this cycle.
  PursuitParams p;
  const auto out = computeCommand(p, input(line(0, 0, M_PI / 3, 5.0), {0.7, 0.0, 0.0}));
  const double dir = std::atan2(out.cmd.vy, out.cmd.vx);
  EXPECT_NEAR(dir, p.max_direction_rate * 0.05, 1e-6);
  EXPECT_GT(speed(out.cmd), 0.0);
}

TEST(Command, ReversalStopsTranslationFirst)
{
  // Moving forward, path now straight behind: stop translating this cycle so
  // the modules re-steer from rest instead of sweeping 180 deg while driving.
  PursuitParams p;
  const auto out = computeCommand(p, input(line(0, 0, M_PI, 5.0), {0.7, 0.0, 0.0}));
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.cmd.vy, 0.0);
}

TEST(Command, JaggedPathDoesNotSwingHeading)
{
  // Grid-planner staircase: +-2 cm zig-zag every 5 cm along +x. The 5 cm
  // segment at the carrot points up to ~22 deg off; the chord does not.
  PursuitParams p;
  auto path = line(0, 0, 0.0, 5.0);
  for (std::size_t i = 0; i < path.size(); ++i) {
    path[i].y = (i % 2) ? 0.02 : -0.02;
  }
  const auto out = computeCommand(p, input(path, {0.7, 0, 0}));
  EXPECT_LT(std::abs(out.cmd.wz), 0.1);
}

TEST(Command, SlowsDownApproachingGoal)
{
  PursuitParams p;
  const auto out = computeCommand(p, input(line(0, 0, 0.0, 0.2)));
  EXPECT_LT(out.cmd.vx, p.desired_linear_vel * 0.5);
  EXPECT_GE(out.cmd.vx, p.min_approach_linear_velocity - 1e-9);
}

TEST(Command, NearGoalSteersToGoalYaw)
{
  PursuitParams p;
  auto in = input(line(0, 0, 0.0, 0.3));
  in.goal_yaw = 0.4;
  const auto out = computeCommand(p, in);
  EXPECT_NEAR(out.cmd.wz, std::min(p.heading_kp * 0.4, p.max_angular_vel), 1e-6);
}

TEST(Command, RespectsSpeedLimit)
{
  PursuitParams p;
  auto in = input(line(0, 0, 0.0, 5.0), {0.3, 0, 0});
  in.speed_limit = 0.3;
  const auto out = computeCommand(p, in);
  EXPECT_NEAR(out.cmd.vx, 0.3, 1e-6);
}

TEST(Command, EmptyPathIsZero)
{
  PursuitParams p;
  PursuitInput in;
  const auto out = computeCommand(p, in);
  EXPECT_DOUBLE_EQ(speed(out.cmd), 0.0);
  EXPECT_DOUBLE_EQ(out.cmd.wz, 0.0);
}

#include "warrior_nav_controllers/holonomic_pure_pursuit.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace warrior_nav_controllers
{

namespace
{

// Every tunable double, by parameter suffix. Bound to fields of `p`.
std::vector<std::pair<std::string, double *>> doubleParams(PursuitParams & p)
{
  return {
    {"desired_linear_vel", &p.desired_linear_vel},
    {"max_forward_vel", &p.max_forward_vel},
    {"max_reverse_vel", &p.max_reverse_vel},
    {"max_lateral_vel", &p.max_lateral_vel},
    {"max_angular_vel", &p.max_angular_vel},
    {"heading_kp", &p.heading_kp},
    {"lookahead_time", &p.lookahead_time},
    {"min_lookahead_dist", &p.min_lookahead_dist},
    {"max_lookahead_dist", &p.max_lookahead_dist},
    {"off_axis_min_speed_scale", &p.off_axis_min_speed_scale},
    {"max_direction_rate", &p.max_direction_rate},
    {"direction_reset_angle", &p.direction_reset_angle},
    {"approach_velocity_scaling_dist", &p.approach_velocity_scaling_dist},
    {"min_approach_linear_velocity", &p.min_approach_linear_velocity},
    {"final_heading_dist", &p.final_heading_dist},
  };
}

}  // namespace

void HolonomicPurePursuit::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("HolonomicPurePursuit: unable to lock node");
  }
  name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  collision_checker_ = std::make_unique<
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>(
    costmap_ros_->getCostmap());

  const std::string pre = name_ + ".";
  for (auto & [key, field] : doubleParams(params_)) {
    nav2_util::declare_parameter_if_not_declared(node, pre + key, rclcpp::ParameterValue(*field));
    node->get_parameter(pre + key, *field);
  }
  nav2_util::declare_parameter_if_not_declared(
    node, pre + "transform_tolerance", rclcpp::ParameterValue(transform_tolerance_));
  nav2_util::declare_parameter_if_not_declared(
    node, pre + "closest_search_dist", rclcpp::ParameterValue(closest_search_dist_));
  nav2_util::declare_parameter_if_not_declared(
    node, pre + "use_collision_detection", rclcpp::ParameterValue(use_collision_detection_));
  nav2_util::declare_parameter_if_not_declared(
    node, pre + "max_allowed_time_to_collision", rclcpp::ParameterValue(collision_time_));
  node->get_parameter(pre + "transform_tolerance", transform_tolerance_);
  node->get_parameter(pre + "closest_search_dist", closest_search_dist_);
  node->get_parameter(pre + "use_collision_detection", use_collision_detection_);
  node->get_parameter(pre + "max_allowed_time_to_collision", collision_time_);

  carrot_pub_ = node->create_publisher<geometry_msgs::msg::PointStamped>("lookahead_point", 1);

  RCLCPP_INFO(
    logger_,
    "HolonomicPurePursuit '%s': v=%.2f m/s (fwd<=%.2f rev<=%.2f lat<=%.2f), wz<=%.2f, "
    "lookahead %.2f-%.2f m, direction rate %.2f rad/s",
    name_.c_str(), params_.desired_linear_vel, params_.max_forward_vel,
    params_.max_reverse_vel, params_.max_lateral_vel, params_.max_angular_vel,
    params_.min_lookahead_dist, params_.max_lookahead_dist, params_.max_direction_rate);
}

void HolonomicPurePursuit::cleanup()
{
  carrot_pub_.reset();
  collision_checker_.reset();
}

void HolonomicPurePursuit::activate()
{
  carrot_pub_->on_activate();
  previous_ = Velocity{};
  if (auto node = node_.lock()) {
    param_cb_ = node->add_on_set_parameters_callback(
      std::bind(&HolonomicPurePursuit::onParameters, this, std::placeholders::_1));
  }
}

void HolonomicPurePursuit::deactivate()
{
  carrot_pub_->on_deactivate();
  param_cb_.reset();
}

void HolonomicPurePursuit::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;
  closest_ = 0;   // each new plan starts at the robot
}

void HolonomicPurePursuit::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (speed_limit == nav2_costmap_2d::NO_SPEED_LIMIT) {
    speed_limit_ = -1.0;
  } else if (percentage) {
    speed_limit_ = params_.desired_linear_vel * speed_limit / 100.0;
  } else {
    speed_limit_ = speed_limit;
  }
}

rcl_interfaces::msg::SetParametersResult HolonomicPurePursuit::onParameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<std::mutex> lock(mutex_);
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  const std::string pre = name_ + ".";
  auto fields = doubleParams(params_);
  for (const auto & param : parameters) {
    const auto & n = param.get_name();
    if (n.rfind(pre, 0) != 0) {continue;}
    const std::string key = n.substr(pre.size());
    for (auto & [k, field] : fields) {
      if (k == key && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        *field = param.as_double();
      }
    }
    if (key == "use_collision_detection" && param.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      use_collision_detection_ = param.as_bool();
    } else if (key == "max_allowed_time_to_collision" &&
      param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
    {
      collision_time_ = param.as_double();
    } else if (key == "closest_search_dist" &&
      param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
    {
      closest_search_dist_ = param.as_double();
    }
  }
  return result;
}

std::vector<Point2> HolonomicPurePursuit::planInRobotFrame(
  const geometry_msgs::msg::PoseStamped & pose, double & goal_yaw) const
{
  // plan frame (map) -> pose frame (costmap global frame, odom)
  geometry_msgs::msg::TransformStamped plan_to_pose;
  try {
    plan_to_pose = tf_->lookupTransform(
      pose.header.frame_id, global_plan_.header.frame_id, tf2::TimePointZero,
      tf2::durationFromSec(transform_tolerance_));
  } catch (const tf2::TransformException & e) {
    throw nav2_core::PlannerException(
            std::string("HolonomicPurePursuit: plan transform failed: ") + e.what());
  }
  const double rx = pose.pose.position.x;
  const double ry = pose.pose.position.y;
  const double ryaw = tf2::getYaw(pose.pose.orientation);
  const double c = std::cos(-ryaw);
  const double s = std::sin(-ryaw);

  std::vector<Point2> pts;
  pts.reserve(global_plan_.poses.size());
  geometry_msgs::msg::PoseStamped in_pose_frame;
  for (const auto & p : global_plan_.poses) {
    tf2::doTransform(p, in_pose_frame, plan_to_pose);
    const double dx = in_pose_frame.pose.position.x - rx;
    const double dy = in_pose_frame.pose.position.y - ry;
    pts.push_back({c * dx - s * dy, s * dx + c * dy});
  }
  goal_yaw = angleDiff(tf2::getYaw(in_pose_frame.pose.orientation), ryaw);
  return pts;
}

bool HolonomicPurePursuit::collisionAhead(
  const geometry_msgs::msg::PoseStamped & pose, const Velocity & cmd)
{
  const double speed = std::hypot(cmd.vx, cmd.vy);
  if (collision_time_ <= 0.0 || (speed < 1e-3 && std::abs(cmd.wz) < 1e-3)) {
    return false;
  }
  auto * costmap = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
  const auto footprint = costmap_ros_->getRobotFootprint();
  // Step about one cell of travel (or 0.1 rad of rotation) per check.
  const double res = costmap->getResolution();
  const double dt = std::clamp(
    std::min(res / std::max(speed, 1e-3), 0.1 / std::max(std::abs(cmd.wz), 1e-3)), 0.02, 0.2);
  double x = pose.pose.position.x;
  double y = pose.pose.position.y;
  double th = tf2::getYaw(pose.pose.orientation);
  const bool unknown_is_lethal = costmap_ros_->getLayeredCostmap()->isTrackingUnknown();
  for (double t = dt; t <= collision_time_ + 1e-9; t += dt) {
    x += (cmd.vx * std::cos(th) - cmd.vy * std::sin(th)) * dt;
    y += (cmd.vx * std::sin(th) + cmd.vy * std::cos(th)) * dt;
    th += cmd.wz * dt;
    const double cost = collision_checker_->footprintCostAtPose(x, y, th, footprint);
    if (cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
      (unknown_is_lethal && cost == nav2_costmap_2d::NO_INFORMATION))
    {
      return true;
    }
  }
  return false;
}

geometry_msgs::msg::TwistStamped HolonomicPurePursuit::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & /*velocity*/,
  nav2_core::GoalChecker * /*goal_checker*/)
{
  if (global_plan_.poses.empty()) {
    throw nav2_core::PlannerException("HolonomicPurePursuit: received an empty plan");
  }

  PursuitParams params;
  double speed_limit;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    params = params_;
    speed_limit = speed_limit_;
  }

  const rclcpp::Time now = clock_->now();
  double dt = last_time_.nanoseconds() > 0 ? (now - last_time_).seconds() : 0.0;
  if (dt <= 0.0 || dt > 0.5) {
    previous_ = Velocity{};   // stale: new goal or controller restarted
    dt = 0.05;
  }
  last_time_ = now;

  PursuitInput in;
  in.path = planInRobotFrame(pose, in.goal_yaw);
  closest_ = findClosestIndex(in.path, std::min(closest_, in.path.size() - 1), closest_search_dist_);
  in.closest = closest_;
  in.previous = previous_;
  in.dt = dt;
  in.speed_limit = speed_limit;

  const PursuitOutput out = computeCommand(params, in);

  if (carrot_pub_->is_activated()) {
    geometry_msgs::msg::PointStamped carrot;
    carrot.header.frame_id = costmap_ros_->getBaseFrameID();
    carrot.header.stamp = now;
    carrot.point.x = out.carrot.point.x;
    carrot.point.y = out.carrot.point.y;
    carrot_pub_->publish(carrot);
  }

  if (use_collision_detection_ && collisionAhead(pose, out.cmd)) {
    previous_ = Velocity{};
    throw nav2_core::PlannerException("HolonomicPurePursuit detected collision ahead!");
  }

  previous_ = out.cmd;
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.frame_id = pose.header.frame_id;
  cmd.header.stamp = now;
  cmd.twist.linear.x = out.cmd.vx;
  cmd.twist.linear.y = out.cmd.vy;
  cmd.twist.angular.z = out.cmd.wz;
  return cmd;
}

}  // namespace warrior_nav_controllers

PLUGINLIB_EXPORT_CLASS(warrior_nav_controllers::HolonomicPurePursuit, nav2_core::Controller)

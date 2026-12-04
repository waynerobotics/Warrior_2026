// Nav2 controller plugin: holonomic pure pursuit for the Warrior swerve base.
// Math lives in pursuit_core.hpp; this class handles TF, plan bookkeeping,
// parameters, collision look-ahead and debug topics.
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2_ros/buffer.h"

#include "warrior_nav_controllers/pursuit_core.hpp"

namespace warrior_nav_controllers
{

class HolonomicPurePursuit : public nav2_core::Controller
{
public:
  HolonomicPurePursuit() = default;
  ~HolonomicPurePursuit() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  rcl_interfaces::msg::SetParametersResult onParameters(
    const std::vector<rclcpp::Parameter> & parameters);
  // Plan in the robot frame; also returns the goal yaw in the robot frame.
  std::vector<Point2> planInRobotFrame(
    const geometry_msgs::msg::PoseStamped & pose, double & goal_yaw) const;
  // True if driving `cmd` for collision_time hits a lethal cell.
  bool collisionAhead(const geometry_msgs::msg::PoseStamped & pose, const Velocity & cmd);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_{rclcpp::get_logger("HolonomicPurePursuit")};
  rclcpp::Clock::SharedPtr clock_;
  std::unique_ptr<nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>
  collision_checker_;

  std::mutex mutex_;   // params_, speed_limit_
  PursuitParams params_;
  double speed_limit_{-1.0};
  double transform_tolerance_{0.2};
  double closest_search_dist_{2.0};
  bool use_collision_detection_{true};
  double collision_time_{1.0};

  nav_msgs::msg::Path global_plan_;
  std::size_t closest_{0};
  Velocity previous_;
  rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};

  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PointStamped>::SharedPtr carrot_pub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

}  // namespace warrior_nav_controllers

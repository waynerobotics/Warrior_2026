#include <algorithm>
#include <cmath>
#include <eigen3/Eigen/Dense>
#include <utility>
#include "warrior_control/swerve_drive_controller.hpp"

namespace warrior::control {

// ═══════════════════════════════════════════════════════════════════════════
//  Interface configuration
// ═══════════════════════════════════════════════════════════════════════════
controller_interface::InterfaceConfiguration
SwerveDriveController::command_interface_configuration() const
{
    controller_interface::InterfaceConfiguration cmd_config;
    cmd_config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    cmd_config.names.reserve(steer_joint_names_.size() + drive_joint_names_.size());

    for (const auto & name : steer_joint_names_) {
        cmd_config.names.push_back(name + "/position");
        // RCLCPP_INFO(get_node()->get_logger(), "Command Interface added: %s", (name + "/position").c_str());
    }
    for (const auto & name : drive_joint_names_) {
        cmd_config.names.push_back(name + "/velocity");
        // RCLCPP_INFO(get_node()->get_logger(), "Command Interface added: %s", (name + "/velocity").c_str());
    }
    return cmd_config;
}

controller_interface::InterfaceConfiguration
SwerveDriveController::state_interface_configuration() const
{
    controller_interface::InterfaceConfiguration state_config;
    state_config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    state_config.names.reserve(steer_joint_names_.size() + drive_joint_names_.size());

    for (const auto & name : steer_joint_names_) {
        state_config.names.push_back(name + "/position");
        // state_config.names.push_back(name + "/velocity");
        // state_config.names.push_back(name + "/effort");
    }
    for (const auto & name : drive_joint_names_) {
        state_config.names.push_back(name + "/position");
        state_config.names.push_back(name + "/velocity");
        // state_config.names.push_back(name + "/effort");
    }
    return state_config;
}

// ═══════════════════════════════════════════════════════════════════════════
//  Lifecycle callbacks
// ═══════════════════════════════════════════════════════════════════════════
controller_interface::CallbackReturn SwerveDriveController::on_init()
{
    auto logger = get_node()->get_logger();
    RCLCPP_INFO(logger, "Initializing SwerveDriveController...");

    // Robot geometry
    wheel_radius_      = auto_declare<double>("wheel_radius", 0.1);
    steer_joint_names_ = auto_declare<std::vector<std::string>>("steer_joint_names", {});
    drive_joint_names_ = auto_declare<std::vector<std::string>>("drive_joint_names", {});

    // Command input / odometry / TF
    cmd_vel_topic_            = auto_declare<std::string>("cmd_vel_topic", "/cmd_vel_stamped");
    odom_topic_               = auto_declare<std::string>("odom_topic", "/odom_est");
    odom_frame_               = auto_declare<std::string>("odom_frame_id", "odom");
    base_frame_               = auto_declare<std::string>("base_frame_id", "base_footprint");
    enable_odom_tf_           = auto_declare<bool>("enable_odom_tf", true);

    // Kalman filter noise
    process_noise_position_   = auto_declare<double>("kf.process_noise_position",  1e-3);
    process_noise_yaw_        = auto_declare<double>("kf.process_noise_yaw",        1e-3);
    process_noise_velocity_   = auto_declare<double>("kf.process_noise_velocity",   1e-2);
    measurement_noise_linear_ = auto_declare<double>("kf.measurement_noise_linear", 5e-2);
    measurement_noise_angular_= auto_declare<double>("kf.measurement_noise_angular",5e-2);

    // Wheel geometry
    wheel_to_center_["front"] = auto_declare<double>("wheel_to_center.front", 0.0);
    wheel_to_center_["left"]  = auto_declare<double>("wheel_to_center.left",  0.0);
    wheel_to_center_["right"] = auto_declare<double>("wheel_to_center.right", 0.0);

    alpha_["front"] = auto_declare<double>("alpha.front", 0.0);
    alpha_["left"]  = auto_declare<double>("alpha.left",  0.0);
    alpha_["right"] = auto_declare<double>("alpha.right", 0.0);

    // Velocity limits
    const auto vx_limit = auto_declare<std::vector<double>>("cmd_vel_limit.vx_limit", {-0.3, 0.3});
    const auto vy_limit = auto_declare<std::vector<double>>("cmd_vel_limit.vy_limit", {-0.3, 0.3});
    const auto wz_limit = auto_declare<std::vector<double>>("cmd_vel_limit.wz_limit", {-0.5, 0.5});

    if (vx_limit.size() >= 2) { vx_limit_min_ = vx_limit[0]; vx_limit_max_ = vx_limit[1]; }
    if (vy_limit.size() >= 2) { vy_limit_min_ = vy_limit[0]; vy_limit_max_ = vy_limit[1]; }
    if (wz_limit.size() >= 2) { wz_limit_min_ = wz_limit[0]; wz_limit_max_ = wz_limit[1]; }

    // ──────────────────── Velocity smoother parameters ──────────────────────
    // Normal acceleration limits (used when driving / changing direction)
    max_accel_linear_  = auto_declare<double>("smoother.max_accel_linear",  1.0);
    max_accel_angular_ = auto_declare<double>("smoother.max_accel_angular", 2.0);

    // Emergency-stop deceleration limits (used when target drops below threshold)
    max_decel_linear_  = auto_declare<double>("smoother.max_decel_linear",  3.0);
    max_decel_angular_ = auto_declare<double>("smoother.max_decel_angular", 5.0);

    // Threshold below which target velocity is treated as "stop"
    stop_threshold_linear_  = auto_declare<double>("smoother.stop_threshold_linear",  0.01);
    stop_threshold_angular_ = auto_declare<double>("smoother.stop_threshold_angular", 0.01);
    cmd_vel_timeout_        = auto_declare<double>("cmd_vel_timeout", 0.25);

    // Initialize SwerveIK
    try {
        swerve_ik_ = std::make_unique<SwerveIK>(wheel_to_center_, alpha_, wheel_radius_);
    } catch (const std::exception & e) {
        RCLCPP_ERROR(logger, "Failed to initialize SwerveIK: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(logger,
        "Cmd vel limits: vx=[%.2f, %.2f], vy=[%.2f, %.2f], wz=[%.2f, %.2f]",
        vx_limit_min_, vx_limit_max_,
        vy_limit_min_, vy_limit_max_,
        wz_limit_min_, wz_limit_max_);
    RCLCPP_INFO(logger,
        "Smoother: accel_lin=%.2f, accel_ang=%.2f, decel_lin=%.2f, decel_ang=%.2f",
        max_accel_linear_, max_accel_angular_,
        max_decel_linear_, max_decel_angular_);
    RCLCPP_INFO(logger,
        "SwerveDriveController initialized with %zu steer joints and %zu drive joints.",
        steer_joint_names_.size(), drive_joint_names_.size());

    for (const auto & name : steer_joint_names_)
        RCLCPP_INFO(logger, "Steer Joint: %s", name.c_str());
    for (const auto & name : drive_joint_names_)
        RCLCPP_INFO(logger, "Drive Joint: %s", name.c_str());

    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SwerveDriveController::on_configure(
    const rclcpp_lifecycle::State & previous_state)
{
    (void)previous_state;
    auto logger = get_node()->get_logger();
    RCLCPP_INFO(logger, "Configuring SwerveDriveController...");

    steer_cmd_.reserve(steer_joint_names_.size());
    drive_cmd_.reserve(drive_joint_names_.size());

    // Store commands in a realtime-safe buffer; smoothing runs in update().
    cmd_vel_sub_ = get_node()->create_subscription<geometry_msgs::msg::TwistStamped>(
        cmd_vel_topic_, rclcpp::QoS(1),
        [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg)
        {
            if ((!msg->header.frame_id.empty() && msg->header.frame_id != base_frame_) ||
                !std::isfinite(msg->twist.linear.x) ||
                !std::isfinite(msg->twist.linear.y) ||
                !std::isfinite(msg->twist.angular.z))
            {
                RCLCPP_WARN_THROTTLE(
                    get_node()->get_logger(), *get_node()->get_clock(), 2000,
                    "Ignoring invalid velocity command (expected frame '%s', got '%s').",
                    base_frame_.c_str(), msg->header.frame_id.c_str());
                return;
            }

            VelocityCommand command;
            command.vx = std::clamp(msg->twist.linear.x, vx_limit_min_, vx_limit_max_);
            command.vy = std::clamp(msg->twist.linear.y, vy_limit_min_, vy_limit_max_);
            command.wz = std::clamp(msg->twist.angular.z, wz_limit_min_, wz_limit_max_);
            command.received_at = std::chrono::steady_clock::now();
            command.valid = true;
            command_buffer_.writeFromNonRT(command);
        }
    );

    odom_pub_       = get_node()->create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
    // Sensor-fusion launches let the local EKF own odom -> base instead.
    if (enable_odom_tf_) {
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(get_node());
    } else {
        tf_broadcaster_.reset();
    }

    RCLCPP_INFO(logger, "SwerveDriveController configured; listening on %s.", cmd_vel_topic_.c_str());
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SwerveDriveController::on_activate(
    const rclcpp_lifecycle::State & previous_state)
{
    (void)previous_state;
    auto logger = get_node()->get_logger();
    RCLCPP_INFO(logger, "Activating SwerveDriveController...");

    steer_cmd_.clear();
    drive_cmd_.clear();

    // Reset smoother state so robot doesn't lurch on re-activation
    vx_cmd_ = vy_cmd_ = wz_cmd_ = 0.0;
    have_last_steer_cmd_ = false;   // hold the measured angles until the first command
    vx_target_ = vy_target_ = wz_target_ = 0.0;
    command_buffer_.writeFromNonRT(VelocityCommand{});

    RCLCPP_INFO(logger, "command_interfaces_ size: %zu", command_interfaces_.size());

    for (auto & cmd_interface : command_interfaces_) {
        std::string interface_name = cmd_interface.get_name();
        RCLCPP_INFO(logger, "Interface name: %s", interface_name.c_str());  
        
        for (const auto & steer_name : steer_joint_names_) {
            if (interface_name == steer_name + "/position") {
                steer_cmd_.emplace_back(std::ref(cmd_interface));
            }
        }
        for (const auto & drive_name : drive_joint_names_) {
            if (interface_name == drive_name + "/velocity") {
                drive_cmd_.emplace_back(std::ref(cmd_interface));
            }
        }
    }

    if (steer_cmd_.size() != 3 || drive_cmd_.size() != 3) {
        RCLCPP_ERROR(logger, "Expected 3 steer and 3 drive interfaces, got %zu and %zu.",
            steer_cmd_.size(), drive_cmd_.size());
        return controller_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(logger, "SwerveDriveController activated with %zu steer and %zu drive interfaces.",
        steer_cmd_.size(), drive_cmd_.size());
        
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SwerveDriveController::on_deactivate(
    const rclcpp_lifecycle::State & previous_state)
{
    (void)previous_state;
    command_buffer_.writeFromNonRT(VelocityCommand{});
    vx_cmd_ = vy_cmd_ = wz_cmd_ = 0.0;
    vx_target_ = vy_target_ = wz_target_ = 0.0;

    for (auto & command_interface : drive_cmd_) {
        command_interface.get().set_value(0.0);
    }

    steer_cmd_.clear();
    drive_cmd_.clear();
    return controller_interface::CallbackReturn::SUCCESS;
}

// ═══════════════════════════════════════════════════════════════════════════
//  Main update loop
// ═══════════════════════════════════════════════════════════════════════════
controller_interface::return_type SwerveDriveController::update(
    const rclcpp::Time & time, const rclcpp::Duration & period)
{
    const double dt = period.seconds();

    const VelocityCommand * command = command_buffer_.readFromRT();
    const bool fresh = command != nullptr && command->valid &&
        (cmd_vel_timeout_ <= 0.0 ||
         std::chrono::duration<double>(
             std::chrono::steady_clock::now() - command->received_at).count() <= cmd_vel_timeout_);
    if (fresh) {
        vx_target_ = command->vx;
        vy_target_ = command->vy;
        wz_target_ = command->wz;
    } else {
        vx_target_ = vy_target_ = wz_target_ = 0.0;
    }

    // 1. Smooth cmd vel (includes emergency-stop detection), then hard-clamp
    smoothCmdVel(dt);
    applyCmdVelLimits();

    // 2. Read sensor states
    readWheelAngularVel();
    readSteeringAngles();

    // 3. Estimate body twist from wheel kinematics; fall back to cmd on failure
    Eigen::Vector3d body_twist = Eigen::Vector3d::Zero();
    if (!estimateBodyTwist(body_twist)) {
        body_twist << vx_cmd_, vy_cmd_, wz_cmd_;
    }

    // 4. Kalman filter
    if (!kf_initialized_) {
        kf_state_.setZero();
        kf_state_.segment<3>(3) = body_twist;
        kf_initialized_ = true;
    }
    kalmanPredict(dt);
    kalmanCorrect(body_twist);

    // 5. Send smoothed commands to joints
    computeJointCommand(vx_cmd_, vy_cmd_, wz_cmd_);

    updateOdometry(time);

    return controller_interface::return_type::OK;
}

// ═══════════════════════════════════════════════════════════════════════════
//  Velocity smoother
// ═══════════════════════════════════════════════════════════════════════════
/**
 * Rate-limits vx_cmd_, vy_cmd_, wz_cmd_ toward their respective targets.
 *
 * Logic:
 *  - If the target is within the "stop threshold" (operator released the stick),
 *    use the higher deceleration limit so the robot stops quickly and cleanly.
 *  - Otherwise use the normal acceleration limit, which also covers direction
 *    reversal — the robot ramps down through zero before ramping back up,
 *    preventing the front-wheel lift seen with instantaneous reversal.
 */
void SwerveDriveController::smoothCmdVel(double dt)
{
    // Lambda: ramp `current` toward `target` with at most `max_step` change per dt
    auto ramp = [](double current, double target, double max_accel, double dt) -> double {
        const double delta    = target - current;
        const double max_step = max_accel * dt;
        if (std::abs(delta) <= max_step) return target;
        return current + std::copysign(max_step, delta);
    };

    // Linear axes — detect stop intent
    const bool stopping_linear =
        (std::abs(vx_target_) < stop_threshold_linear_) &&
        (std::abs(vy_target_) < stop_threshold_linear_);

    const double accel_lin = stopping_linear ? max_decel_linear_ : max_accel_linear_;

    vx_cmd_ = ramp(vx_cmd_, vx_target_, accel_lin, dt);
    vy_cmd_ = ramp(vy_cmd_, vy_target_, accel_lin, dt);

    // Angular axis — detect stop intent independently
    const bool stopping_angular = (std::abs(wz_target_) < stop_threshold_angular_);
    const double accel_ang = stopping_angular ? max_decel_angular_ : max_accel_angular_;

    wz_cmd_ = ramp(wz_cmd_, wz_target_, accel_ang, dt);
}

void SwerveDriveController::applyCmdVelLimits()
{
    vx_cmd_ = std::clamp(vx_cmd_, vx_limit_min_, vx_limit_max_);
    vy_cmd_ = std::clamp(vy_cmd_, vy_limit_min_, vy_limit_max_);
    wz_cmd_ = std::clamp(wz_cmd_, wz_limit_min_, wz_limit_max_);
}

// ═══════════════════════════════════════════════════════════════════════════
//  Sensor reading
// ═══════════════════════════════════════════════════════════════════════════
void SwerveDriveController::readWheelAngularVel()
{
    for (const auto & state_interface : state_interfaces_) {
        const std::string & interface_name = state_interface.get_name();
        for (const auto & drive_name : drive_joint_names_) {
            if (interface_name == drive_name + "/velocity") {
                if      (drive_name.find("front") != std::string::npos) front_wheel_w_ = state_interface.get_value();
                else if (drive_name.find("left")  != std::string::npos) left_wheel_w_  = state_interface.get_value();
                else if (drive_name.find("right") != std::string::npos) right_wheel_w_ = state_interface.get_value();
            }
        }
    }
}

void SwerveDriveController::readSteeringAngles()
{
    for (const auto & state_interface : state_interfaces_) {
        const std::string & interface_name = state_interface.get_name();
        for (const auto & steer_name : steer_joint_names_) {
            if (interface_name == steer_name + "/position") {
                if      (steer_name.find("front") != std::string::npos) front_steer_angle_ = state_interface.get_value();
                else if (steer_name.find("left")  != std::string::npos) left_steer_angle_  = state_interface.get_value();
                else if (steer_name.find("right") != std::string::npos) right_steer_angle_ = state_interface.get_value();
            }
        }
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  Kinematics — body twist estimation
// ═══════════════════════════════════════════════════════════════════════════
bool SwerveDriveController::estimateBodyTwist(Eigen::Vector3d & body_twist) const
{
    Eigen::Matrix<double, 6, 3> A;
    Eigen::Matrix<double, 6, 1> b;
    A.setZero();
    b.setZero();

    const double df = wheel_to_center_.at("front");
    const double dl = wheel_to_center_.at("left");
    const double dr = wheel_to_center_.at("right");
    const double alpha_front = alpha_.at("front");
    const double alpha_left  = alpha_.at("left");
    const double alpha_right = alpha_.at("right");

    const double front_x = df * std::cos(alpha_front);
    const double front_y = df * std::sin(alpha_front);
    const double left_x  = dl * std::cos(alpha_left);
    const double left_y  = dl * std::sin(alpha_left);
    const double right_x = dr * std::cos(alpha_right);
    const double right_y = dr * std::sin(alpha_right);

    const std::array<double, 3> steer_angles  = {front_steer_angle_, left_steer_angle_,  right_steer_angle_};
    const std::array<double, 3> wheel_speeds   = {front_wheel_w_,     left_wheel_w_,      right_wheel_w_};
    const std::array<std::pair<double, double>, 3> module_pos = {{
        {front_x, front_y}, {left_x, left_y}, {right_x, right_y}
    }};

    for (size_t i = 0; i < 3; ++i) {
        const double wheel_linear = wheel_speeds[i] * wheel_radius_;
        const double theta = steer_angles[i];
        const double c = std::cos(theta), s = std::sin(theta);
        const double x = module_pos[i].first, y = module_pos[i].second;

        A(2*i,     0) = 1.0;   A(2*i,     2) = -y;
        A(2*i + 1, 1) = 1.0;   A(2*i + 1, 2) =  x;
        b(2*i)     = wheel_linear * c;
        b(2*i + 1) = wheel_linear * s;
    }

    const Eigen::Vector3d solution = A.colPivHouseholderQr().solve(b);
    if (!solution.allFinite()) return false;

    body_twist = solution;
    return true;
}

// ═══════════════════════════════════════════════════════════════════════════
//  Kalman filter
// ═══════════════════════════════════════════════════════════════════════════
void SwerveDriveController::kalmanPredict(double dt)
{
    Eigen::Matrix<double, 6, 6> F = Eigen::Matrix<double, 6, 6>::Identity();
    const double yaw = kf_state_(2);
    const double vx = kf_state_(3);
    const double vy = kf_state_(4);
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);

    // Velocity is expressed in the child (base) frame. Rotate it into odom
    // before integrating pose, while keeping the reported twist body-fixed.
    kf_state_(0) += (vx * cy - vy * sy) * dt;
    kf_state_(1) += (vx * sy + vy * cy) * dt;
    kf_state_(2) = wrap2Pi(kf_state_(2) + kf_state_(5) * dt);

    F(0, 2) = (-vx * sy - vy * cy) * dt;
    F(0, 3) = cy * dt;
    F(0, 4) = -sy * dt;
    F(1, 2) = (vx * cy - vy * sy) * dt;
    F(1, 3) = sy * dt;
    F(1, 4) = cy * dt;
    F(2, 5) = dt;

    Eigen::Matrix<double, 6, 6> Q = Eigen::Matrix<double, 6, 6>::Zero();
    Q(0, 0) = process_noise_position_ * dt * dt;
    Q(1, 1) = process_noise_position_ * dt * dt;
    Q(2, 2) = process_noise_yaw_      * dt * dt;
    Q(3, 3) = process_noise_velocity_ * dt;
    Q(4, 4) = process_noise_velocity_ * dt;
    Q(5, 5) = process_noise_velocity_ * dt;

    kf_cov_      = F * kf_cov_ * F.transpose() + Q;
}

void SwerveDriveController::kalmanCorrect(const Eigen::Vector3d & body_twist)
{
    Eigen::Matrix<double, 3, 6> H = Eigen::Matrix<double, 3, 6>::Zero();
    H(0, 3) = 1.0; H(1, 4) = 1.0; H(2, 5) = 1.0;

    Eigen::Matrix<double, 3, 3> R = Eigen::Matrix<double, 3, 3>::Zero();
    R(0, 0) = measurement_noise_linear_;
    R(1, 1) = measurement_noise_linear_;
    R(2, 2) = measurement_noise_angular_;

    const Eigen::Matrix<double, 3, 1> z          = body_twist;
    const Eigen::Matrix<double, 3, 1> innovation  = z - H * kf_state_;
    const Eigen::Matrix<double, 3, 3> S           = H * kf_cov_ * H.transpose() + R;
    const Eigen::Matrix<double, 6, 3> K           = kf_cov_ * H.transpose() * S.inverse();

    kf_state_   += K * innovation;
    kf_state_(2) = wrap2Pi(kf_state_(2));
    kf_cov_      = (Eigen::Matrix<double, 6, 6>::Identity() - K * H) * kf_cov_;
}

double SwerveDriveController::wrap2Pi(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

// ═══════════════════════════════════════════════════════════════════════════
//  Odometry publish + TF
// ═══════════════════════════════════════════════════════════════════════════
void SwerveDriveController::updateOdometry(const rclcpp::Time & time)
{
    x_   = kf_state_(0);
    y_   = kf_state_(1);
    yaw_ = kf_state_(2);

    const double body_vx = kf_state_(3), body_vy = kf_state_(4), body_wz = kf_state_(5);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp    = time;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id  = base_frame_;

    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;

    tf2::Quaternion q;
    q.setRPY(0, 0, yaw_);
    odom.pose.pose.orientation = tf2::toMsg(q);

    odom.twist.twist.linear.x  = body_vx;
    odom.twist.twist.linear.y  = body_vy;
    odom.twist.twist.angular.z = body_wz;

    odom.pose.covariance[0]  = kf_cov_(0, 0);
    odom.pose.covariance[7]  = kf_cov_(1, 1);
    odom.pose.covariance[35] = kf_cov_(2, 2);
    odom.twist.covariance[0]  = kf_cov_(3, 3);
    odom.twist.covariance[7]  = kf_cov_(4, 4);
    odom.twist.covariance[35] = kf_cov_(5, 5);
    odom_pub_->publish(odom);

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header                   = odom.header;
    tf_msg.child_frame_id           = base_frame_;
    tf_msg.transform.translation.x  = x_;
    tf_msg.transform.translation.y  = y_;
    tf_msg.transform.rotation       = odom.pose.pose.orientation;
    if (tf_broadcaster_) {
        tf_broadcaster_->sendTransform(tf_msg);
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  Joint command output
// ═══════════════════════════════════════════════════════════════════════════
void SwerveDriveController::computeJointCommand(double vx, double vy, double wz)
{
    const std::array<double, 3> current_angles = {
        front_steer_angle_, left_steer_angle_, right_steer_angle_};

    // Until the first command after activation, hold the measured angles.
    const auto cmds = swerve_ik_->computeSwerveCommand(
        vx, vy, wz, current_angles, have_last_steer_cmd_ ? &last_steer_cmd_ : nullptr);
    for (int j = 0; j < 3; ++j) {
        last_steer_cmd_[j] = cmds[j].steering_angle;
    }
    have_last_steer_cmd_ = true;

    // RCLCPP_INFO(get_node()->get_logger(),
    //     "Steering (deg): Front=%.2f  Left=%.2f  Right=%.2f",
    //     cmds[0].steering_angle * 180.0 / M_PI,
    //     cmds[1].steering_angle * 180.0 / M_PI,
    //     cmds[2].steering_angle * 180.0 / M_PI);
    // RCLCPP_INFO(get_node()->get_logger(),
    //     "Drive (rad/s):  Front=%.2f  Left=%.2f  Right=%.2f",
    //     cmds[0].driving_speed, cmds[1].driving_speed, cmds[2].driving_speed);

    for (size_t i = 0; i < drive_cmd_.size(); ++i) {
        for (int j = 0; j < 3; ++j) {
            if (drive_cmd_[i].get().get_prefix_name().find(SwerveIK::WHEEL_NAMES[j]) != std::string::npos) {
                drive_cmd_[i].get().set_value(cmds[j].driving_speed);
            }
        }
    }
    for (size_t i = 0; i < steer_cmd_.size(); ++i) {
        for (int j = 0; j < 3; ++j) {
            if (steer_cmd_[i].get().get_prefix_name().find(SwerveIK::WHEEL_NAMES[j]) != std::string::npos) {
                steer_cmd_[i].get().set_value(cmds[j].steering_angle);
            }
        }
    }
}

}  // namespace warrior::control

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(warrior::control::SwerveDriveController, controller_interface::ControllerInterface)

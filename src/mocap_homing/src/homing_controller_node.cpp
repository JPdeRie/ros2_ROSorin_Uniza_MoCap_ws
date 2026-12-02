/**
 * @file homing_controller_node.cpp
 * @brief Implementation of the precision holonomic PID homing controller.
 */

#include "mocap_homing/homing_controller_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>

#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace mocap_homing
{

HomingControllerNode::HomingControllerNode(const rclcpp::NodeOptions & options)
: Node("homing_controller_node", options),
  state_(HomingState::WAITING_FOR_POSE),
  has_pose_(false),
  initial_error_recorded_(false),
  initial_dist_err_(0.0),
  initial_yaw_err_(0.0)
{
  // Topics
  pose_topic_ = this->declare_parameter<std::string>("pose_topic", "/robot/pose");
  cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");

  // Target pose: [0, 0, z] with X forward (yaw = 0.0 rad)
  target_x_ = this->declare_parameter<double>("target_x", 0.0);
  target_y_ = this->declare_parameter<double>("target_y", 0.0);
  target_yaw_ = this->declare_parameter<double>("target_yaw", 0.0);

  // Tolerances and timing
  pos_tolerance_ = this->declare_parameter<double>("pos_tolerance", 0.005);     // 5 mm
  yaw_tolerance_ = this->declare_parameter<double>("yaw_tolerance", 0.0175);    // ~1.0 deg
  settle_duration_ = this->declare_parameter<double>("settle_duration", 1.0);   // 1.0 s hold
  pose_timeout_ = this->declare_parameter<double>("pose_timeout", 0.5);         // 0.5 s watchdog
  control_rate_hz_ = this->declare_parameter<double>("control_rate_hz", 50.0);
  hold_after_completion_ = this->declare_parameter<bool>("hold_after_completion", false);

  // PID gains for linear X/Y (body frame)
  const double kp_lin = this->declare_parameter<double>("kp_linear", 1.2);
  const double ki_lin = this->declare_parameter<double>("ki_linear", 0.15);
  const double kd_lin = this->declare_parameter<double>("kd_linear", 0.05);
  const double max_lin_vel = this->declare_parameter<double>("max_linear_vel", 0.35);
  const double max_lin_int = this->declare_parameter<double>("max_linear_integral", 0.15);

  // PID gains for angular Z (yaw)
  const double kp_ang = this->declare_parameter<double>("kp_angular", 1.5);
  const double ki_ang = this->declare_parameter<double>("ki_angular", 0.10);
  const double kd_ang = this->declare_parameter<double>("kd_angular", 0.05);
  const double max_ang_vel = this->declare_parameter<double>("max_angular_vel", 0.6);
  const double max_ang_int = this->declare_parameter<double>("max_angular_integral", 0.20);

  pid_x_.setGains(kp_lin, ki_lin, kd_lin, max_lin_vel, max_lin_int);
  pid_y_.setGains(kp_lin, ki_lin, kd_lin, max_lin_vel, max_lin_int);
  pid_yaw_.setGains(kp_ang, ki_ang, kd_ang, max_ang_vel, max_ang_int);

  pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    pose_topic_,
    rclcpp::QoS(10),
    std::bind(&HomingControllerNode::poseCallback, this, std::placeholders::_1));

  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
    cmd_vel_topic_,
    rclcpp::QoS(10));

  last_control_time_ = this->now();
  last_progress_log_time_ = this->now();

  const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, control_rate_hz_));
  control_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&HomingControllerNode::controlLoop, this));

  RCLCPP_INFO(
    this->get_logger(),
    "HomingControllerNode initialized.\n"
    "  Target      : x=%.3f m, y=%.3f m, yaw=%.3f rad\n"
    "  Tolerances  : pos=%.4f m, yaw=%.4f rad (settle=%.2f s)\n"
    "  Waiting for pose on %s ...",
    target_x_, target_y_, target_yaw_,
    pos_tolerance_, yaw_tolerance_, settle_duration_,
    pose_topic_.c_str());
}

HomingControllerNode::~HomingControllerNode()
{
  publishStop();
}

void HomingControllerNode::publishStop()
{
  geometry_msgs::msg::Twist stop_msg;
  if (cmd_vel_pub_) {
    cmd_vel_pub_->publish(stop_msg);
  }
}

double HomingControllerNode::normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double HomingControllerNode::extractYaw(const geometry_msgs::msg::Quaternion & q)
{
  tf2::Quaternion tf_q;
  tf2::fromMsg(q, tf_q);
  tf_q.normalize();
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
  return yaw;
}

void HomingControllerNode::poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  latest_pose_ = *msg;
  last_pose_time_ = this->now();
  has_pose_ = true;

  if (state_ == HomingState::WAITING_FOR_POSE || state_ == HomingState::ERROR_TIMEOUT) {
    RCLCPP_INFO(this->get_logger(), "Valid mocap pose received. Starting homing sequence.");
    pid_x_.reset();
    pid_y_.reset();
    pid_yaw_.reset();
    state_ = HomingState::HOMING;
  }
}

void HomingControllerNode::logProgress(double dist_err, double yaw_err)
{
  const rclcpp::Time now = this->now();
  if ((now - last_progress_log_time_).seconds() < 0.5) {
    return;
  }
  last_progress_log_time_ = now;

  // Compute progress percentage relative to initial error
  const double dist_ratio = (initial_dist_err_ > 1e-4)
    ? std::clamp(1.0 - (dist_err / initial_dist_err_), 0.0, 1.0)
    : 1.0;
  const double yaw_ratio = (initial_yaw_err_ > 1e-4)
    ? std::clamp(1.0 - (yaw_err / initial_yaw_err_), 0.0, 1.0)
    : 1.0;
  const double progress_pct = 100.0 * (0.5 * dist_ratio + 0.5 * yaw_ratio);

  const int bar_width = 20;
  const int filled = static_cast<int>(std::round((progress_pct / 100.0) * bar_width));
  std::string bar(filled, '#');
  bar.append(bar_width - filled, '-');

  const char * state_str = (state_ == HomingState::SETTLING) ? "SETTLING" : "HOMING  ";

  RCLCPP_INFO(
    this->get_logger(),
    "[%s] [%s] %5.1f%% | dist_err: %.4f m | yaw_err: %.2f deg",
    state_str, bar.c_str(), progress_pct, dist_err, yaw_err * 180.0 / M_PI);
}

void HomingControllerNode::controlLoop()
{
  const rclcpp::Time now = this->now();
  const double dt = (now - last_control_time_).seconds();
  last_control_time_ = now;

  // 1. Check if we have ever received a pose
  if (!has_pose_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 3000,
      "Waiting for transformed pose on '%s'...", pose_topic_.c_str());
    return;
  }

  // 2. Watchdog check for stale mocap data
  const double pose_age = (now - last_pose_time_).seconds();
  if (pose_age > pose_timeout_) {
    if (state_ != HomingState::ERROR_TIMEOUT) {
      RCLCPP_ERROR(
        this->get_logger(),
        "MOCAP TIMEOUT: No pose received for %.2f s (limit: %.2f s). Halting robot!",
        pose_age, pose_timeout_);
      state_ = HomingState::ERROR_TIMEOUT;
      pid_x_.reset();
      pid_y_.reset();
      pid_yaw_.reset();
    }
    publishStop();
    return;
  }

  // 3. If completed and not configured to hold position, keep robot stopped
  if (state_ == HomingState::COMPLETED && !hold_after_completion_) {
    publishStop();
    return;
  }

  // 4. Compute world-frame errors
  const double cur_x = latest_pose_.pose.position.x;
  const double cur_y = latest_pose_.pose.position.y;
  const double cur_yaw = extractYaw(latest_pose_.pose.orientation);

  const double ex_world = target_x_ - cur_x;
  const double ey_world = target_y_ - cur_y;
  const double eyaw = normalizeAngle(target_yaw_ - cur_yaw);

  const double dist_err = std::hypot(ex_world, ey_world);
  const double abs_yaw_err = std::abs(eyaw);

  if (!initial_error_recorded_) {
    initial_dist_err_ = std::max(dist_err, pos_tolerance_);
    initial_yaw_err_ = std::max(abs_yaw_err, yaw_tolerance_);
    initial_error_recorded_ = true;
  }

  // 5. Transform world-frame linear error into the robot's current body frame.
  // Because the robot is holonomic but may not rotate purely around its Z axis,
  // continuously projecting world error into the live body frame allows vx and vy
  // to immediately cancel any lateral drift induced by angular velocity wz.
  const double cos_y = std::cos(cur_yaw);
  const double sin_y = std::sin(cur_yaw);
  const double ex_body = cos_y * ex_world + sin_y * ey_world;
  const double ey_body = -sin_y * ex_world + cos_y * ey_world;

  // 6. Check tolerance and settling state machine
  const bool within_tol = (dist_err <= pos_tolerance_) && (abs_yaw_err <= yaw_tolerance_);

  if (within_tol) {
    if (state_ == HomingState::HOMING) {
      state_ = HomingState::SETTLING;
      settle_start_time_ = now;
    } else if (state_ == HomingState::SETTLING) {
      if ((now - settle_start_time_).seconds() >= settle_duration_) {
        state_ = HomingState::COMPLETED;
        publishStop();
        RCLCPP_INFO(
          this->get_logger(),
          "\n============================================================\n"
          "  HOMING SEQUENCE COMPLETE\n"
          "  Final Pose  : x = %+.4f m, y = %+.4f m, yaw = %+.2f deg\n"
          "  Final Error : dist = %.4f m, yaw = %.2f deg\n"
          "  Robot is stopped and ready for testing.\n"
          "============================================================",
          cur_x, cur_y, cur_yaw * 180.0 / M_PI,
          dist_err, abs_yaw_err * 180.0 / M_PI);
        return;
      }
    }
  } else if (state_ == HomingState::SETTLING) {
    // Drifted out of tolerance (e.g., due to off-center rotation); resume homing
    state_ = HomingState::HOMING;
  }

  // 7. Compute body-frame PID velocity commands
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = pid_x_.compute(ex_body, dt);
  cmd.linear.y = pid_y_.compute(ey_body, dt);
  cmd.angular.z = pid_yaw_.compute(eyaw, dt);

  cmd_vel_pub_->publish(cmd);
  logProgress(dist_err, abs_yaw_err);
}

}  // namespace mocap_homing
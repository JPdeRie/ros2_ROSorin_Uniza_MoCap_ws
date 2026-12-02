/**
 * @file homing_controller_node.hpp
 * @brief Precision holonomic PID homing controller node for ROS 2 Humble.
 */

#ifndef MOCAP_HOMING__HOMING_CONTROLLER_NODE_HPP_
#define MOCAP_HOMING__HOMING_CONTROLLER_NODE_HPP_

#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mocap_homing/pid_controller.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mocap_homing
{

/**
 * @enum HomingState
 * @brief Finite state machine states for the homing sequence.
 */
enum class HomingState
{
  WAITING_FOR_POSE,  ///< No valid pose received yet.
  HOMING,            ///< Actively driving toward target pose.
  SETTLING,          ///< Inside tolerance band; verifying stability over settle_duration.
  COMPLETED,         ///< Target reached and held; publishing zero velocity.
  ERROR_TIMEOUT      ///< Mocap stream timed out; robot halted for safety.
};

/**
 * @class HomingControllerNode
 * @brief Drives a holonomic robot to [target_x, target_y, z] with target_yaw using
 *        coupled body-frame PID control that compensates for off-center rotation axes.
 */
class HomingControllerNode : public rclcpp::Node
{
public:
  /**
   * @brief Construct the HomingControllerNode.
   * @param options Node options.
   */
  explicit HomingControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /**
   * @brief Destructor ensures a final zero-velocity command is sent.
   */
  ~HomingControllerNode() override;

  /**
   * @brief Immediately publish a zero Twist command to halt the robot.
   */
  void publishStop();

private:
  /**
   * @brief Callback for transformed robot pose updates.
   * @param msg Incoming PoseStamped message.
   */
  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

  /**
   * @brief Main fixed-rate control loop timer callback.
   */
  void controlLoop();

  /**
   * @brief Wrap an angle in radians to the interval [-pi, pi].
   * @param angle Angle in radians.
   * @return Normalized angle in [-pi, pi].
   */
  static double normalizeAngle(double angle);

  /**
   * @brief Extract planar yaw (rotation around Z-up) from a geometry_msgs Quaternion.
   * @param q Orientation quaternion.
   * @return Yaw in radians.
   */
  static double extractYaw(const geometry_msgs::msg::Quaternion & q);

  /**
   * @brief Log formatted progress bar and residual errors to the terminal.
   * @param dist_err Euclidean XY distance error in meters.
   * @param yaw_err Absolute yaw error in radians.
   */
  void logProgress(double dist_err, double yaw_err);

  // Topics
  std::string pose_topic_;
  std::string cmd_vel_topic_;

  // Target pose
  double target_x_;
  double target_y_;
  double target_yaw_;

  // Tolerances and timing
  double pos_tolerance_;
  double yaw_tolerance_;
  double settle_duration_;
  double pose_timeout_;
  double control_rate_hz_;
  bool hold_after_completion_;

  // PID controllers (operating in the robot's body frame)
  PIDController pid_x_;
  PIDController pid_y_;
  PIDController pid_yaw_;

  // State tracking
  HomingState state_;
  bool has_pose_;
  geometry_msgs::msg::PoseStamped latest_pose_;
  rclcpp::Time last_pose_time_;
  rclcpp::Time last_control_time_;
  rclcpp::Time settle_start_time_;
  rclcpp::Time last_progress_log_time_;

  // Initial errors for progress percentage calculation
  bool initial_error_recorded_;
  double initial_dist_err_;
  double initial_yaw_err_;

  // ROS interfaces
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace mocap_homing

#endif  // MOCAP_HOMING__HOMING_CONTROLLER_NODE_HPP_
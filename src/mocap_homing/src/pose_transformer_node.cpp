/**
 * @file pose_transformer_node.cpp
 * @brief Implementation of PoseTransformerNode with full 6-DOF translation and rotation offset.
 */

#include "mocap_homing/pose_transformer_node.hpp"

#include <cmath>
#include <functional>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace mocap_homing
{

PoseTransformerNode::PoseTransformerNode(const rclcpp::NodeOptions & options)
: Node("pose_transformer_node", options)
{
  // Declare topic and frame parameters
  input_topic_ = this->declare_parameter<std::string>("input_topic", "/vrpn_mocap/ROSorin/pose");
  output_topic_ = this->declare_parameter<std::string>("output_topic", "/robot/pose");
  output_frame_override_ = this->declare_parameter<std::string>("output_frame_override", "");

  // Declare full 6-DOF local rigid-body offset parameters (mocap frame -> robot frame).
  // Default: +0.05 m forward in local X, zero rotation.
  const double offset_x = this->declare_parameter<double>("offset_x", 0.05);
  const double offset_y = this->declare_parameter<double>("offset_y", 0.0);
  const double offset_z = this->declare_parameter<double>("offset_z", 0.0);
  const double offset_roll = this->declare_parameter<double>("offset_roll", 0.0);
  const double offset_pitch = this->declare_parameter<double>("offset_pitch", 0.0);
  const double offset_yaw = this->declare_parameter<double>("offset_yaw", 0.0);

  // Build the static rigid-body transform T_mocap_robot.
  // To modify translation or orientation, change these parameters in homing_params.yaml.
  tf2::Quaternion q_offset;
  q_offset.setRPY(offset_roll, offset_pitch, offset_yaw);
  q_offset.normalize();

  tf2::Vector3 t_offset(offset_x, offset_y, offset_z);
  local_offset_tf_.setOrigin(t_offset);
  local_offset_tf_.setRotation(q_offset);

  // VRPN mocap typically publishes with SensorDataQoS (Best Effort).
  // Using SensorDataQoS ensures compatibility with vrpn_mocap out of the box.
  pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    input_topic_,
    rclcpp::SensorDataQoS(),
    std::bind(&PoseTransformerNode::poseCallback, this, std::placeholders::_1));

  pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
    output_topic_,
    rclcpp::QoS(10));

  RCLCPP_INFO(
    this->get_logger(),
    "PoseTransformerNode started.\n"
    "  Subscribing to : %s\n"
    "  Publishing to  : %s\n"
    "  Local Offset   : xyz=[%.4f, %.4f, %.4f] m, rpy=[%.4f, %.4f, %.4f] rad",
    input_topic_.c_str(), output_topic_.c_str(),
    offset_x, offset_y, offset_z,
    offset_roll, offset_pitch, offset_yaw);
}

bool PoseTransformerNode::isPoseValid(const geometry_msgs::msg::PoseStamped & msg) const
{
  const auto & p = msg.pose.position;
  const auto & q = msg.pose.orientation;

  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w))
  {
    return false;
  }

  const double norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return norm_sq > 1e-6;
}

void PoseTransformerNode::poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (!isPoseValid(*msg)) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Received invalid mocap pose (NaN/Inf or zero quaternion). Dropping message.");
    return;
  }

  // Convert incoming pose to tf2::Transform (T_world_mocap)
  tf2::Transform tf_world_mocap;
  tf2::fromMsg(msg->pose, tf_world_mocap);

  // Normalize incoming quaternion to prevent numerical drift
  tf2::Quaternion q_in = tf_world_mocap.getRotation();
  q_in.normalize();
  tf_world_mocap.setRotation(q_in);

  // Compose transforms: T_world_robot = T_world_mocap * T_mocap_robot
  // This applies the translation and rotation offset in the mocap rigid body's local frame.
  const tf2::Transform tf_world_robot = tf_world_mocap * local_offset_tf_;

  geometry_msgs::msg::PoseStamped out_msg;
  out_msg.header = msg->header;
  if (!output_frame_override_.empty()) {
    out_msg.header.frame_id = output_frame_override_;
  }
  tf2::toMsg(tf_world_robot, out_msg.pose);

  pose_pub_->publish(out_msg);
}

}  // namespace mocap_homing
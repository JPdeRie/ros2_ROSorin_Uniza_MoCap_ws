/**
 * @file pose_transformer_node.hpp
 * @brief ROS 2 node that applies a configurable 6-DOF rigid-body offset to a mocap pose.
 */

#ifndef MOCAP_HOMING__POSE_TRANSFORMER_NODE_HPP_
#define MOCAP_HOMING__POSE_TRANSFORMER_NODE_HPP_

#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Transform.h"

namespace mocap_homing
{

/**
 * @class PoseTransformerNode
 * @brief Subscribes to a raw VRPN mocap PoseStamped topic, applies a static local
 *        translation and orientation offset, and republishes the corrected robot pose.
 */
class PoseTransformerNode : public rclcpp::Node
{
public:
  /**
   * @brief Construct the PoseTransformerNode and declare all ROS parameters.
   * @param options Node options for composition or remapping.
   */
  explicit PoseTransformerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  /**
   * @brief Validate incoming pose for NaN/Inf and invalid quaternions.
   * @param msg Incoming pose message.
   * @return true if the pose is mathematically valid.
   */
  bool isPoseValid(const geometry_msgs::msg::PoseStamped & msg) const;

  /**
   * @brief Callback for raw mocap PoseStamped messages.
   * @param msg Shared pointer to the incoming PoseStamped message.
   */
  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

  std::string input_topic_;
  std::string output_topic_;
  std::string output_frame_override_;

  /// Static rigid-body transform from mocap marker frame to robot base frame (T_mocap_robot).
  tf2::Transform local_offset_tf_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
};

}  // namespace mocap_homing

#endif  // MOCAP_HOMING__POSE_TRANSFORMER_NODE_HPP_
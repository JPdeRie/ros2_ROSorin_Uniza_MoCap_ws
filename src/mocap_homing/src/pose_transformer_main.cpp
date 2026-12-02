/**
 * @file pose_transformer_main.cpp
 * @brief Entry point for the pose_transformer_node executable.
 */

#include <memory>

#include "mocap_homing/pose_transformer_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mocap_homing::PoseTransformerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
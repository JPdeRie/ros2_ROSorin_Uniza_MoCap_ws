/**
 * @file homing_controller_main.cpp
 * @brief Entry point for the homing_controller_node executable with safe shutdown.
 */

#include <memory>

#include "mocap_homing/homing_controller_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mocap_homing::HomingControllerNode>();

  // Ensure zero velocity is sent on SIGINT / Ctrl+C
  rclcpp::on_shutdown([node]() {
    node->publishStop();
  });

  rclcpp::spin(node);
  node->publishStop();
  rclcpp::shutdown();
  return 0;
}
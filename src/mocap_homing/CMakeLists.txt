cmake_minimum_required(VERSION 3.8)
project(mocap_homing)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(include)

# Reusable PID library
add_library(pid_controller src/pid_controller.cpp)
target_include_directories(pid_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Node 1: Pose Transformer
add_executable(pose_transformer_node
  src/pose_transformer_node.cpp
  src/pose_transformer_main.cpp
)
ament_target_dependencies(pose_transformer_node
  rclcpp
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# Node 2: Homing Controller
add_executable(homing_controller_node
  src/homing_controller_node.cpp
  src/homing_controller_main.cpp
)
target_link_libraries(homing_controller_node pid_controller)
ament_target_dependencies(homing_controller_node
  rclcpp
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

install(TARGETS
  pid_controller
  pose_transformer_node
  homing_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
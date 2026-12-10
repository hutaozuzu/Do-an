cmake_minimum_required(VERSION 3.16)
project(ackermann_fgo_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3 -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ackermann_fgo_bringup REQUIRED)

add_executable(wavefront_frontier_node src/wavefront_frontier_node.cpp)
ament_target_dependencies(wavefront_frontier_node
  rclcpp
  rclcpp_action
  nav_msgs
  geometry_msgs
  visualization_msgs
  nav2_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  ackermann_fgo_bringup
)

install(TARGETS
  wavefront_frontier_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

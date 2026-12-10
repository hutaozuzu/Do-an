cmake_minimum_required(VERSION 3.16)
project(ackermann_fgo_bringup)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3 -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(include ${EIGEN3_INCLUDE_DIRS})

# 1. LDROBOT LD06 / LD19 / STL-27L UART Driver + ROR/Shadow Filter
add_executable(ldlidar_driver_node src/ldlidar_driver_node.cpp)
ament_target_dependencies(ldlidar_driver_node
  rclcpp
  sensor_msgs
)

# 2. STM32F407 USB-UART/CDC Bridge + Dynamic Yaw Blending + 200ms Watchdog
add_executable(stm32_serial_bridge_node src/stm32_serial_bridge_node.cpp)
ament_target_dependencies(stm32_serial_bridge_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# 3. Per-Ray Motion Deskewing Node (/scan + /odom + /imu/data -> /scan_deskewed & /scan_deskewed_cloud)
add_executable(scan_deskew_node src/scan_deskew_node.cpp)
ament_target_dependencies(scan_deskew_node
  rclcpp
  sensor_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)
target_link_libraries(scan_deskew_node Eigen3::Eigen)

# 4. Standalone 2D Scan-Matching Laser Odometry (used when testing LiDAR without STM32)
add_executable(laser_odom_node src/laser_odom_node.cpp)
ament_target_dependencies(laser_odom_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)
target_link_libraries(laser_odom_node Eigen3::Eigen)

# 5. ADIS16488 RS232 IMU Driver (230400 baud ASCII 100 Hz -> /imu/data)
add_executable(adis16488_imu_node src/adis16488_imu_node.cpp)
ament_target_dependencies(adis16488_imu_node
  rclcpp
  sensor_msgs
  tf2
  tf2_geometry_msgs
)

install(TARGETS
  ldlidar_driver_node
  stm32_serial_bridge_node
  scan_deskew_node
  laser_odom_node
  adis16488_imu_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  config
  launch
  urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_package()

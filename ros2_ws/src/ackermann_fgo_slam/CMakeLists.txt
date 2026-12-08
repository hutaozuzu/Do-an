cmake_minimum_required(VERSION 3.16)
project(ackermann_fgo_slam)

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
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ackermann_fgo_bringup REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization system filesystem thread date_time timer chrono regex)

# Locate local GTSAM 4.2 installation
get_filename_component(WS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
get_filename_component(PARENT_OK_GTSAM "${WS_ROOT}/../../ros2_ws/gtsam_local" ABSOLUTE)

if(DEFINED ENV{GTSAM_LOCAL_ROOT} AND EXISTS "$ENV{GTSAM_LOCAL_ROOT}/usr/include/gtsam/nonlinear/ISAM2.h")
  set(GTSAM_LOCAL_ROOT "$ENV{GTSAM_LOCAL_ROOT}")
elseif(EXISTS "${WS_ROOT}/gtsam_local/usr/include/gtsam/nonlinear/ISAM2.h")
  set(GTSAM_LOCAL_ROOT "${WS_ROOT}/gtsam_local")
elseif(EXISTS "${PARENT_OK_GTSAM}/usr/include/gtsam/nonlinear/ISAM2.h")
  set(GTSAM_LOCAL_ROOT "${PARENT_OK_GTSAM}")
else()
  set(GTSAM_LOCAL_ROOT "")
endif()

if(GTSAM_LOCAL_ROOT)
  set(GTSAM_INCLUDE_DIR "${GTSAM_LOCAL_ROOT}/usr/include")
  set(GTSAM_LIB_DIR "${GTSAM_LOCAL_ROOT}/usr/lib/x86_64-linux-gnu")
  message(STATUS "Using local GTSAM from ${GTSAM_LOCAL_ROOT}")
  set(GTSAM_LIBRARIES
    "${GTSAM_LIB_DIR}/libgtsam.so"
    "${GTSAM_LIB_DIR}/libmetis.so.5"
    Boost::serialization
    Boost::system
    Boost::filesystem
    Boost::thread
    Boost::date_time
    Boost::timer
    Boost::chrono
    Boost::regex
    tbb
    tbbmalloc
  )
else()
  find_package(GTSAM REQUIRED)
  set(GTSAM_LIBRARIES gtsam)
  set(GTSAM_LIB_DIR "")
endif()

add_executable(fgo_slam_node src/fgo_slam_node.cpp)
target_include_directories(fgo_slam_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${GTSAM_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIRS}
)
ament_target_dependencies(fgo_slam_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  ackermann_fgo_bringup
)
target_link_libraries(fgo_slam_node
  ${GTSAM_LIBRARIES}
  Eigen3::Eigen
)
if(GTSAM_LIB_DIR)
  set_target_properties(fgo_slam_node PROPERTIES
    BUILD_RPATH "${GTSAM_LIB_DIR}"
    INSTALL_RPATH "${GTSAM_LIB_DIR}"
  )
  target_link_options(fgo_slam_node PRIVATE "-Wl,--disable-new-dtags")
endif()

install(TARGETS
  fgo_slam_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ackermann_fgo test/test_ackermann_fgo.cpp)
  target_include_directories(test_ackermann_fgo PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${GTSAM_INCLUDE_DIR}
    ${EIGEN3_INCLUDE_DIRS}
  )
  ament_target_dependencies(test_ackermann_fgo
    ackermann_fgo_bringup
  )
  target_link_libraries(test_ackermann_fgo
    ${GTSAM_LIBRARIES}
    Eigen3::Eigen
  )
  if(GTSAM_LIB_DIR)
    set_target_properties(test_ackermann_fgo PROPERTIES
      BUILD_RPATH "${GTSAM_LIB_DIR}"
      INSTALL_RPATH "${GTSAM_LIB_DIR}"
    )
    target_link_options(test_ackermann_fgo PRIVATE "-Wl,--disable-new-dtags")
  endif()
endif()

ament_export_include_directories(include)
ament_export_dependencies(ackermann_fgo_bringup)
ament_package()

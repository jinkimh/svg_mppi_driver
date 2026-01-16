cmake_minimum_required(VERSION 3.13)
project(reference_waypoint_loader)

add_compile_options(-std=c++17)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE "RelWithDebInfo" CACHE STRING "Choose the type of build." FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()

#### Options
option(BUILD_TESTS "Build test" OFF)
option(BUILD_WITH_MARCH_NATIVE "Build with -march=native" OFF)

find_package(ament_cmake REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(waypoint_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)

###########
## Build ##
###########

add_executable(reference_waypoint_loader_node
  src/reference_waypoint_loader.cpp
  src/reference_waypoint_loader_node.cpp
)

ament_target_dependencies(reference_waypoint_loader_node
  waypoint_msgs
  nav_msgs
  visualization_msgs
  rclcpp
  tf2_ros
  rosbag2_cpp
)

target_include_directories(reference_waypoint_loader_node PUBLIC
  include
)

install(TARGETS
  reference_waypoint_loader_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

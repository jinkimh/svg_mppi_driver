cmake_minimum_required(VERSION 3.13)
project(reference_sdf_generator)

add_compile_options(-std=c++17)
add_compile_options(-Wall -Wextra)
add_compile_options(-O3 -fopenmp)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE "RelWithDebInfo" CACHE STRING "Choose the type of build." FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)
# Note: grid_map_rviz_plugin and grid_map_visualization require Qt5, removed as not needed
# find_package(grid_map_rviz_plugin REQUIRED)
# find_package(grid_map_visualization REQUIRED)
find_package(waypoint_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

find_package(Eigen3 REQUIRED)

# For OpenMP
find_package(OpenMP REQUIRED)
if(OpenMP_FOUND)
    if(TARGET OpenMP::OpenMP_CXX)
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    endif()
endif()

###########
## Build ##
###########
add_executable(${PROJECT_NAME}_node
  src/reference_sdf_generator_node.cpp
  src/reference_sdf_generator.cpp
)

ament_target_dependencies(${PROJECT_NAME}_node
  geometry_msgs
  nav_msgs
  rclcpp
  tf2_geometry_msgs
  tf2_ros
  grid_map_core
  grid_map_ros
  grid_map_msgs
  waypoint_msgs
  visualization_msgs
)

target_include_directories(${PROJECT_NAME}_node PUBLIC
  include
  ${EIGEN3_INCLUDE_DIR}
)

if(OPENMP_FOUND)
    if(TARGET OpenMP::OpenMP_CXX)
        target_link_libraries(${PROJECT_NAME}_node OpenMP::OpenMP_CXX)
    endif()
endif()

#############
## Install ##
#############
install(TARGETS
  ${PROJECT_NAME}_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

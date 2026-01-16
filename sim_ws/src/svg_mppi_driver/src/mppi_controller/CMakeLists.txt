cmake_minimum_required(VERSION 3.13)
project(mppi_controller)

option(BUILD_WITH_GPU "Build with GPU support" OFF)

add_compile_options(-std=c++17)
add_compile_options(-Wall -Wextra)
add_compile_options(-O3 -fopenmp)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE "RelWithDebInfo" CACHE STRING "Choose the type of build." FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)
# Note: grid_map_rviz_plugin and grid_map_visualization require Qt5
# Removed as they are not needed for core functionality
# find_package(grid_map_rviz_plugin QUIET)
# find_package(grid_map_visualization QUIET)
find_package(mppi_metrics_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

find_package(Eigen3 REQUIRED)

# For OpenMP
find_package(OpenMP REQUIRED)
if(OpenMP_FOUND)
    if(TARGET OpenMP::OpenMP_CXX)
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    endif()
endif()

if(BUILD_WITH_GPU)
  find_package(CUDA REQUIRED)
  include_directories(${CUDA_INCLUDE_DIRS})
  link_directories(${CUDA_LIBRARY_DIRS})
  enable_language(CUDA)
endif()

###########
## Build ##
###########

#### Library (CPU) ####
add_library(mppi_solver SHARED
  src/prior_samples_with_costs.cpp
  src/mpc_base.cpp
  src/forward_mppi.cpp
  src/reverse_mppi.cpp
  src/stein_variational_mpc.cpp
  src/stein_variational_guided_mppi.cpp
)

ament_target_dependencies(mppi_solver
  grid_map_core
  grid_map_ros
  grid_map_msgs
)

if(OPENMP_FOUND)
    if(TARGET OpenMP::OpenMP_CXX)
        target_link_libraries(mppi_solver OpenMP::OpenMP_CXX)
    endif()
endif()

target_include_directories(mppi_solver PUBLIC
  include
  ${EIGEN3_INCLUDE_DIR}
)

#### App ####
add_executable(${PROJECT_NAME}_node 
  src/mppi_controller_node.cpp
  src/mppi_controller_ros.cpp
)

ament_target_dependencies(${PROJECT_NAME}_node
  ackermann_msgs
  geometry_msgs
  nav_msgs
  rclcpp
  std_msgs
  tf2_geometry_msgs
  tf2_ros
  tf2_eigen
  grid_map_core
  grid_map_ros
  grid_map_msgs
  mppi_metrics_msgs
  visualization_msgs
)

target_include_directories(${PROJECT_NAME}_node PUBLIC
  include
  ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(${PROJECT_NAME}_node 
  mppi_solver
)

### CUDA ###
if(BUILD_WITH_GPU)
  set(CMAKE_CUDA_STANDARD 17)
  set(CMAKE_CUDA_FLAGS "${CMAKE_CUDA_FLAGS} --expt-relaxed-constexpr")
  add_definitions(-DUSE_CUDA)

  add_library(mppi_solver_gpu SHARED
    src/mppi_gpu.cu
  )

  target_include_directories(mppi_solver_gpu PRIVATE
    include
    ${CUDA_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
  )

  ament_target_dependencies(mppi_solver_gpu
    grid_map_core
    grid_map_ros
    grid_map_msgs
  )

  target_link_libraries(mppi_solver_gpu 
    ${CUDA_LIBRARIES}
    ${CUDA_curand_LIBRARY}
  )
  find_library(CUBLAS_LIB cublas)
  if(CUBLAS_LIB)
    target_link_libraries(mppi_solver_gpu ${CUBLAS_LIB})
  endif()

  # add mppi_solver_gpu to mppi_solver
  target_link_libraries(mppi_solver
    mppi_solver_gpu
  )
  add_dependencies(mppi_solver mppi_solver_gpu)
endif()

#############
## Install ##
#############

install(TARGETS
  ${PROJECT_NAME}_node
  mppi_solver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_WITH_GPU)
  install(TARGETS
    mppi_solver_gpu
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
endif()

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

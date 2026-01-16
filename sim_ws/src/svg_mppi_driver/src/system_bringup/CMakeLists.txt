cmake_minimum_required(VERSION 3.13)
project(system_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME}
)

# Install regression test script
install(PROGRAMS
  scripts/regression_test.sh
  DESTINATION share/${PROJECT_NAME}/scripts
)

ament_package()

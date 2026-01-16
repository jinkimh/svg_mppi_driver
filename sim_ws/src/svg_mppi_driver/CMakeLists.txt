cmake_minimum_required(VERSION 3.8)
project(svg_mppi_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

# Install config files (if any)
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/
  OPTIONAL
)

# Install maps
install(DIRECTORY maps
  DESTINATION share/${PROJECT_NAME}/
  OPTIONAL
)

# Install racelines
install(DIRECTORY racelines
  DESTINATION share/${PROJECT_NAME}/
  OPTIONAL
)

ament_package()

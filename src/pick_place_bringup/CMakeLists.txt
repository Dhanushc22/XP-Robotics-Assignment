cmake_minimum_required(VERSION 3.8)
project(pick_place_bringup)

find_package(ament_cmake REQUIRED)

# Install launch and config directories
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

cmake_minimum_required(VERSION 3.8)
project(pick_place_gazebo)

find_package(ament_cmake REQUIRED)

# Install worlds, models, and launch files
install(DIRECTORY worlds models launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

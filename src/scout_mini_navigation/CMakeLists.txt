cmake_minimum_required(VERSION 3.8)
project(scout_mini_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()

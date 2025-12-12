cmake_minimum_required(VERSION 3.8)
project(scout_object_detector)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/YoloDetection.msg"
  DEPENDENCIES std_msgs
)

install(PROGRAMS
  scout_object_detector/object_detection_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME detection_node
)

ament_package()

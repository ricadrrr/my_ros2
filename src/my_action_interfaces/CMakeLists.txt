cmake_minimum_required(VERSION 3.5)
project(my_action_interfaces)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/CountUntil.action"
  DEPENDENCIES action_msgs
)

ament_package()
cmake_minimum_required(VERSION 3.8)
project(cpp_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(action_msgs REQUIRED)
find_package(my_action_interfaces REQUIRED)


add_executable(cpp_node src/my_first_node.cpp)
ament_target_dependencies(cpp_node rclcpp)  

add_executable(pub_test src/pub_test.cpp)
ament_target_dependencies(pub_test rclcpp example_interfaces)

add_executable(sub_test src/sub_test.cpp)
ament_target_dependencies(sub_test rclcpp example_interfaces)

add_executable(add_two_ints_server src/add_two_ints_server.cpp)
ament_target_dependencies(add_two_ints_server rclcpp example_interfaces)



install(TARGETS                    
  sub_test
  cpp_node
  pub_test
  add_two_ints_server

  DESTINATION lib/${PROJECT_NAME}

)

ament_package()

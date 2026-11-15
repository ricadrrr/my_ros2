cmake_minimum_required(VERSION 3.8)
project(my_robot_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

install(#告诉编译器编译完成后把文件复制到系统能找到的目录里
  DIRECTORY config #要安装的对象
  DESTINATION share/${PROJECT_NAME}/#安装的目标位置
)#把包里的配置文件安装到包的共享目录

install(
  FILES
    launch/benben_sim.launch.py
    launch/benben_real.launch.py
    launch/benben_moveit_real.launch.py
    launch/my_robot_gezabo.launch.py
    launch/my_robot_gezabo.launch.xml
  DESTINATION share/${PROJECT_NAME}/launch
)

# ===== BenbenHardware 编译 =====

find_package(hardware_interface REQUIRED)
find_package(controller_manager REQUIRED)
find_package(joint_trajectory_controller REQUIRED)
find_package(joint_state_broadcaster REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(benben_hardware SHARED
  src/benben_can_bus.cpp
  src/benben_parser.cpp
  src/benben_hardware.cpp
)
target_include_directories(benben_hardware PRIVATE include)
ament_target_dependencies(benben_hardware
  hardware_interface
  rclcpp
  pluginlib
  std_msgs
  sensor_msgs
)

pluginlib_export_plugin_description_file(
  hardware_interface
  plugin_description.xml
)

install(TARGETS benben_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/ DESTINATION include)

ament_package()

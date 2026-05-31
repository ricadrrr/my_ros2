cmake_minimum_required(VERSION 3.8)
project(my_robot_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


find_package(ament_cmake REQUIRED)

install(#告诉编译器编译完成后把文件复制到系统能找到的目录里
  DIRECTORY urdf launch rviz meshes #要安装的对象
  DESTINATION share/${PROJECT_NAME}/#安装的目标位置
)#把包里的 urdf 文件夹，安装到系统的共享目录下，让模型文件能被 ROS 工具和别的node找到

ament_package()

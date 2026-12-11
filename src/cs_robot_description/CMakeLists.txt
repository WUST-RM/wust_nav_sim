cmake_minimum_required(VERSION 3.8)
project(cs_robot_description)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# 内置 Ignition Gazebo 6 纯仿真插件（ChassisDrive / GimbalDrive / KinematicImu）
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-transport11 REQUIRED)
find_package(ignition-msgs8 REQUIRED)

add_library(ChassisDrive SHARED plugins/ChassisDrive.cc)
target_link_libraries(ChassisDrive ignition-gazebo6::ignition-gazebo6)

add_library(GimbalDrive SHARED plugins/GimbalDrive.cc)
target_link_libraries(GimbalDrive ignition-gazebo6::ignition-gazebo6)

add_library(KinematicImu SHARED plugins/KinematicImu.cc)
target_link_libraries(KinematicImu ignition-gazebo6::ignition-gazebo6)

install(TARGETS ChassisDrive GimbalDrive KinematicImu
  LIBRARY DESTINATION lib
)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/gazebo.dsv.in")

# 安装资源目录
install(DIRECTORY config launch meshes urdf models world rviz
  DESTINATION share/${PROJECT_NAME}
)

# Mid-360 非重复花瓣点云 + 200 Hz 运动学 IMU 仿真节点
add_executable(sim_livox src/sim_livox.cpp)
ament_target_dependencies(sim_livox rclcpp sensor_msgs)

install(TARGETS sim_livox
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/keyboard_teleop.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

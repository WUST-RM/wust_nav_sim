cmake_minimum_required(VERSION 3.8)
project(cs_robot_description)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(cs_sim_interfaces REQUIRED)

# 内置 Ignition Gazebo 6 仿真插件（原 cs_gz_plugins + rmoss ProjectileShooter，零外部仿真包依赖）
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-transport11 REQUIRED)
find_package(ignition-msgs8 REQUIRED)

add_library(ChassisDrive SHARED plugins/ChassisDrive.cc)
target_link_libraries(ChassisDrive ignition-gazebo6::ignition-gazebo6)

add_library(KinematicImu SHARED plugins/KinematicImu.cc)
target_link_libraries(KinematicImu ignition-gazebo6::ignition-gazebo6)

add_library(ProjectileShooter SHARED plugins/ProjectileShooter.cc)
target_link_libraries(ProjectileShooter ignition-gazebo6::ignition-gazebo6)

install(TARGETS ChassisDrive KinematicImu ProjectileShooter
  LIBRARY DESTINATION lib
)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/gazebo.dsv.in")

# 安装资源目录
install(DIRECTORY config launch meshes textures urdf models world rviz
  DESTINATION share/${PROJECT_NAME}
)

# 兼容旧遥控/简单控制节点（零 rmoss_interfaces 依赖）
add_executable(controller_joint src/controller_joint.cpp)
ament_target_dependencies(controller_joint
  rclcpp
  sensor_msgs
  nav_msgs
  std_msgs
  geometry_msgs
  cs_sim_interfaces
)

# 模拟下位机 MCU 节点（小陀螺 + 大 Yaw 反旋巡扫 + 停稳归零缩头互锁 + ROS2 上行）
add_executable(sim_mcu_node src/sim_mcu_node.cpp)
ament_target_dependencies(sim_mcu_node
  rclcpp
  sensor_msgs
  nav_msgs
  std_msgs
  geometry_msgs
  cs_sim_interfaces
)

# Mid-360 非重复花瓣点云 + 200 Hz 运动学 IMU 仿真节点
add_executable(sim_livox src/sim_livox.cpp)
ament_target_dependencies(sim_livox rclcpp sensor_msgs)

install(TARGETS controller_joint sim_mcu_node sim_livox
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/keyboard_teleop.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

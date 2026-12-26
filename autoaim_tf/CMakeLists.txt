cmake_minimum_required(VERSION 3.8)
project(autoaim_tf)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(autoaim_msgs REQUIRED)

add_executable(gimbal_tf src/gimbal_tf.cpp)
ament_target_dependencies(gimbal_tf rclcpp geometry_msgs tf2 tf2_ros autoaim_msgs)

add_executable(pose_transformer src/pose_transformer.cpp)
ament_target_dependencies(pose_transformer
  rclcpp geometry_msgs tf2 tf2_ros tf2_geometry_msgs)

install(TARGETS gimbal_tf pose_transformer
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch scripts
  DESTINATION share/${PROJECT_NAME})

ament_package()

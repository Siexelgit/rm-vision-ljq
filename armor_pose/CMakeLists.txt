cmake_minimum_required(VERSION 3.8)
project(armor_pose)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(armor_interfaces REQUIRED)
find_package(OpenCV REQUIRED)

add_library(pose_core SHARED src/pose_core.cpp)
target_include_directories(pose_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(pose_core PUBLIC ${OpenCV_LIBS})

add_executable(pose_selftest tools/pose_selftest.cpp)
target_link_libraries(pose_selftest pose_core)

add_executable(armor_pose_node src/pose_node.cpp)
target_include_directories(armor_pose_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(armor_pose_node
  rclcpp
  sensor_msgs
  cv_bridge
  message_filters
  armor_interfaces
)
target_link_libraries(armor_pose_node pose_core)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS pose_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS pose_selftest armor_pose_node DESTINATION lib/${PROJECT_NAME})

ament_package()

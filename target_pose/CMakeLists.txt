cmake_minimum_required(VERSION 3.8)
project(target_pose)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

add_library(target_core STATIC src/target_core.cpp)
target_include_directories(target_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(target_core ${OpenCV_LIBS})

add_executable(target_pose_node src/target_node.cpp)
target_link_libraries(target_pose_node target_core ${OpenCV_LIBS})
ament_target_dependencies(target_pose_node
  rclcpp
  sensor_msgs
  geometry_msgs
  cv_bridge
)

add_executable(target_selftest tools/target_selftest.cpp)
target_link_libraries(target_selftest target_core ${OpenCV_LIBS})

install(TARGETS target_pose_node target_selftest
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

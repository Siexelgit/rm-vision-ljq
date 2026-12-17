cmake_minimum_required(VERSION 3.8)
project(armor_detector)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(armor_interfaces REQUIRED)


add_library(armor_core SHARED
  src/armor_core.cpp
)
target_include_directories(armor_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(armor_core PUBLIC ${OpenCV_LIBS})

add_executable(armor_detector_node
  src/armor_node.cpp
  src/main.cpp
)
target_include_directories(armor_detector_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(armor_detector_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  armor_interfaces
)
target_link_libraries(armor_detector_node armor_core)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS armor_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS armor_detector_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(PROGRAMS tools/image_publisher_test.py tools/save_sample.py DESTINATION lib/${PROJECT_NAME})

ament_package()

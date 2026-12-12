cmake_minimum_required(VERSION 3.8)
project(armor_detector)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Armor.msg"
  "msg/Armors.msg"
  DEPENDENCIES std_msgs
)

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
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(armor_detector_node armor_core "${cpp_typesupport_target}")

install(DIRECTORY include/ DESTINATION include)
install(TARGETS armor_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS armor_detector_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(PROGRAMS tools/image_publisher_test.py tools/save_sample.py DESTINATION lib/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()

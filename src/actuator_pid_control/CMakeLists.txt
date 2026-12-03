cmake_minimum_required(VERSION 3.16)
project(actuator_pid_control LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# Protocol + transports: no ROS dependency, unit tested on their own.
add_library(actuator_bus STATIC
  src/mks_protocol.cpp
  src/socketcan.cpp
  src/mks_can_bus.cpp
  src/mock_bus.cpp
)
set_target_properties(actuator_bus PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(actuator_bus PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

# ros2_control hardware plugin.
add_library(${PROJECT_NAME} SHARED src/actuator_system.cpp)
target_link_libraries(${PROJECT_NAME} PUBLIC actuator_bus)
ament_target_dependencies(${PROJECT_NAME} PUBLIC
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)
pluginlib_export_plugin_description_file(hardware_interface actuator_pid_control_plugin.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS actuator_bus ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/reference_generator.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mks_protocol test/test_mks_protocol.cpp)
  target_link_libraries(test_mks_protocol actuator_bus)
  ament_add_gtest(test_mock_bus test/test_mock_bus.cpp)
  target_link_libraries(test_mock_bus actuator_bus)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()

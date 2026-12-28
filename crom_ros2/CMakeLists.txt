cmake_minimum_required(VERSION 3.16)
project(crom_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(crom_cpp REQUIRED)
find_package(rclcpp REQUIRED)

# C++: header only, crom_ros2/rclcpp.hpp
add_library(crom_ros2 INTERFACE)
target_include_directories(crom_ros2 INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(crom_ros2 INTERFACE crom::crom rclcpp::rclcpp)
install(TARGETS crom_ros2 EXPORT export_${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(crom_cpp rclcpp)

# Python: crom_ros2.rclpy
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(crom REQUIRED)
  # The programs the tests start, stop with SIGINT and read.
  add_executable(crom_ros2_probe test/probe.cpp)
  target_link_libraries(crom_ros2_probe crom_ros2 ${std_msgs_TARGETS})
  ament_add_gtest(test_rclcpp test/test_rclcpp.cpp TIMEOUT 240
    ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp CROM_AUTOSTART=0)
  target_compile_definitions(test_rclcpp PRIVATE
    "PROBE=\"$<TARGET_FILE:crom_ros2_probe>\"" "CROM_TOOL=\"${CROM_EXECUTABLE}\"")
  ament_add_pytest_test(test_rclpy test/test_rclpy.py TIMEOUT 240
    ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp CROM_AUTOSTART=0 "CROM_TOOL=${CROM_EXECUTABLE}"
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
endif()

ament_package()

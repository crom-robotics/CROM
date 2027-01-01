cmake_minimum_required(VERSION 3.16)
project(crom_dds_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(crom_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rmw REQUIRED)

add_executable(crom_dds_bridge src/crom_dds_bridge.cpp)
target_include_directories(crom_dds_bridge PRIVATE include)
target_link_libraries(crom_dds_bridge crom::crom rclcpp::rclcpp rmw::rmw)
install(TARGETS crom_dds_bridge DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(crom_ros_interfaces REQUIRED)
  ament_add_gtest(test_bridge test/test_bridge.cpp
    TIMEOUT 120
    ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp)
  target_include_directories(test_bridge PRIVATE include)
  target_link_libraries(test_bridge crom::crom crom::std_msgs rclcpp::rclcpp rmw::rmw ${std_msgs_TARGETS})

  # The same over CycloneDDS, which names the publisher of a message otherwise than its
  # graph does; on this machine only.
  find_package(rmw_cyclonedds_cpp QUIET)
  if(rmw_cyclonedds_cpp_FOUND)
    ament_add_gtest_test(test_bridge
      TEST_NAME test_bridge_cyclonedds
      TIMEOUT 120
      ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  endif()

  # Over rmw_zenoh there is nothing to bridge: it says so and ends.
  add_test(NAME refuses_rmw_zenoh
    COMMAND ${CMAKE_COMMAND} -E env RMW_IMPLEMENTATION=rmw_zenoh_cpp CROM_AUTOSTART=0
      $<TARGET_FILE:crom_dds_bridge> --to-crom /odom)
  set_tests_properties(refuses_rmw_zenoh PROPERTIES
    PASS_REGULAR_EXPRESSION "CROM already meets those nodes" TIMEOUT 30)
  add_test(NAME refuses_bad_arguments COMMAND $<TARGET_FILE:crom_dds_bridge> /odom)
  set_tests_properties(refuses_bad_arguments PROPERTIES
    PASS_REGULAR_EXPRESSION "which way does /odom go" TIMEOUT 30)
endif()

ament_package()

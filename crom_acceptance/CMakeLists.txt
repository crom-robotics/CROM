cmake_minimum_required(VERSION 3.16)
project(crom_acceptance CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)

# The programs of the site's "Code examples" (D-173, rule 2), as the page shows them: each one
# written first for ROS 2 (ros2/, the reference) and then for CROM (crom/). They are acceptance
# tests: each is started, its output checked against what it is for, stopped with SIGINT, and it
# must end with code 0. One that needs a workaround means the API is fixed, not the program.
# Nothing is installed: it is a test of CROM.
set(programs ex01_idle ex02_loop ex02_timer ex03_publisher ex04_subscriber ex05_server
  ex05_client ex06_action_server ex06_action_client ex07_rates ex08_pipeline ex09_tf
  ex10_lifecycle)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(crom_cpp REQUIRED)
  foreach(program ${programs})
    add_executable(crom_${program} crom/cpp/${program}.cpp)
    target_link_libraries(crom_${program} crom::crom)
    crom_interfaces(crom_${program} std_msgs example_interfaces)
  endforeach()

  # The ROS 2 programs, where ROS 2 is there: what the CROM ones are judged against.
  set(ros2 0)
  foreach(package rclcpp rclcpp_action rclcpp_lifecycle std_msgs geometry_msgs example_interfaces tf2 tf2_ros
      tf2_geometry_msgs)
    find_package(${package} QUIET)
  endforeach()
  # They were written on Rolling, as the page says: the reference there.
  if(rclcpp_FOUND AND rclcpp_action_FOUND AND rclcpp_lifecycle_FOUND AND tf2_ros_FOUND AND tf2_geometry_msgs_FOUND
      AND (NOT DEFINED ENV{ROS_DISTRO} OR "$ENV{ROS_DISTRO}" STREQUAL "rolling"))
    set(ros2 1)
    foreach(program ${programs})
      add_executable(ros2_${program} ros2/cpp/${program}.cpp)
      target_link_libraries(ros2_${program} rclcpp::rclcpp rclcpp_action::rclcpp_action
        rclcpp_lifecycle::rclcpp_lifecycle tf2::tf2 tf2_ros::tf2_ros tf2_geometry_msgs::tf2_geometry_msgs
        ${std_msgs_TARGETS} ${geometry_msgs_TARGETS} ${example_interfaces_TARGETS})
    endforeach()
  endif()

  # fmrico's programs written by hand (D-179), adapted to the API they asked for: each one is
  # checked for what it is for by test/test_manual.py.
  set(manual simple rt_logger rt_multi_logger talker_listener talker_listener_mailbox
    talker_listener_mailbox_chained)
  foreach(program ${manual})
    add_executable(manual_${program} manual/cpp/${program}.cpp)
    target_link_libraries(manual_${program} crom::crom)
    crom_interfaces(manual_${program} std_msgs)
  endforeach()
  # The types of an interface package, made where they are used (D-198).
  ament_add_pytest_test(interfaces test/test_interfaces.py TIMEOUT 900)

  ament_add_pytest_test(manual test/test_manual.py TIMEOUT 300
    ENV "ACCEPTANCE_BUILD=${CMAKE_CURRENT_BINARY_DIR}")

  ament_add_pytest_test(acceptance test/test_acceptance.py TIMEOUT 900
    ENV "ACCEPTANCE_SOURCE=${CMAKE_CURRENT_SOURCE_DIR}" "ACCEPTANCE_BUILD=${CMAKE_CURRENT_BINARY_DIR}"
    "ACCEPTANCE_ROS2=${ros2}" "ACCEPTANCE_SUMMARY=${CMAKE_CURRENT_BINARY_DIR}/acceptance.txt")
endif()

ament_package()

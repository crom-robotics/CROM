cmake_minimum_required(VERSION 3.16)
project(crom_bench)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
# Brings CARGO_EXECUTABLE and crom_cargo_args(): cargo against the installed CROM crates
find_package(crom REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# ROS 2 side: ros_bench_pub, ros_bench_sub
foreach(program ros_bench_pub ros_bench_sub)
  add_executable(${program} ros/${program}.cpp)
  target_link_libraries(${program} rclcpp::rclcpp ${sensor_msgs_TARGETS})
  install(TARGETS ${program} DESTINATION lib/${PROJECT_NAME})
endforeach()

# CROM side: crom_bench_pub, crom_bench_sub
crom_cargo_args(CROM_BENCH_CARGO_ARGS)
set(CROM_BENCH_TARGET_DIR "${CMAKE_CURRENT_BINARY_DIR}/cargo")
add_custom_target(crom_bench_cargo_build ALL
  COMMAND ${CARGO_EXECUTABLE} build --quiet --release --bins ${CROM_BENCH_CARGO_ARGS}
    --target-dir ${CROM_BENCH_TARGET_DIR}
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build (CROM benchmark)"
  VERBATIM
)
install(PROGRAMS
  ${CROM_BENCH_TARGET_DIR}/release/crom_bench_pub
  ${CROM_BENCH_TARGET_DIR}/release/crom_bench_sub
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(crom_bench_cargo_test
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND ${CARGO_EXECUTABLE} test --release ${CROM_BENCH_CARGO_ARGS} --target-dir ${CROM_BENCH_TARGET_DIR}
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 600
  )
endif()

ament_package()

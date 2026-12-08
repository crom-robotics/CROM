cmake_minimum_required(VERSION 3.16)
project(crom_examples CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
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
# The C++ API
find_package(crom_cpp REQUIRED)
# The types of example_interfaces, generated once by its companion package
find_package(crom_example_interfaces REQUIRED)

crom_cargo_args(CROM_EXAMPLES_CARGO_ARGS)
set(CROM_EXAMPLES_TARGET_DIR "${CMAKE_CURRENT_BINARY_DIR}/cargo")

add_custom_target(crom_examples_cargo_build ALL
  COMMAND ${CARGO_EXECUTABLE} build --quiet --release --bins ${CROM_EXAMPLES_CARGO_ARGS}
    --target-dir ${CROM_EXAMPLES_TARGET_DIR}
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build (CROM examples)"
  VERBATIM
)

# `ros2 run crom_examples talker`, `ros2 run crom_examples listener`
install(PROGRAMS
  ${CROM_EXAMPLES_TARGET_DIR}/release/talker
  ${CROM_EXAMPLES_TARGET_DIR}/release/listener
  ${CROM_EXAMPLES_TARGET_DIR}/release/relay
  ${CROM_EXAMPLES_TARGET_DIR}/release/metronome
  ${CROM_EXAMPLES_TARGET_DIR}/release/pipeline
  ${CROM_EXAMPLES_TARGET_DIR}/release/two_rates
  ${CROM_EXAMPLES_TARGET_DIR}/release/heater
  ${CROM_EXAMPLES_TARGET_DIR}/release/add_two_ints_server
  ${CROM_EXAMPLES_TARGET_DIR}/release/add_two_ints_client
  ${CROM_EXAMPLES_TARGET_DIR}/release/cruise
  ${CROM_EXAMPLES_TARGET_DIR}/release/fibonacci_action_server
  ${CROM_EXAMPLES_TARGET_DIR}/release/fibonacci_action_client
  ${CROM_EXAMPLES_TARGET_DIR}/release/tf_broadcaster
  ${CROM_EXAMPLES_TARGET_DIR}/release/tf_listener
  DESTINATION lib/${PROJECT_NAME}
)

# The same programs in C++: `ros2 run crom_examples talker_cpp`, `listener_cpp`...
foreach(program talker listener relay metronome pipeline heater cruise)
  add_executable(${program}_cpp cpp/${program}.cpp)
  target_link_libraries(${program}_cpp crom_cpp::crom_cpp crom::example_interfaces)
  install(TARGETS ${program}_cpp DESTINATION lib/${PROJECT_NAME})
endforeach()

# A service has a type of its own: its request and its response come with it.
foreach(program add_two_ints_server add_two_ints_client)
  add_executable(${program}_cpp cpp/${program}.cpp)
  target_link_libraries(${program}_cpp crom_cpp::crom_cpp crom::example_interfaces)
  install(TARGETS ${program}_cpp DESTINATION lib/${PROJECT_NAME})
endforeach()

# And an action has its goal, its result and its news.
foreach(program fibonacci_action_server fibonacci_action_client)
  add_executable(${program}_cpp cpp/${program}.cpp)
  target_link_libraries(${program}_cpp crom_cpp::crom_cpp crom::example_interfaces)
  install(TARGETS ${program}_cpp DESTINATION lib/${PROJECT_NAME})
endforeach()

# Transforms need no message type of their own, and neither does a program that only counts.
foreach(program tf_broadcaster tf_listener two_rates)
  add_executable(${program}_cpp cpp/${program}.cpp)
  target_link_libraries(${program}_cpp crom_cpp::crom_cpp)
  install(TARGETS ${program}_cpp DESTINATION lib/${PROJECT_NAME})
endforeach()

# And in Python: `ros2 run crom_examples talker_py`, `listener_py`...
foreach(program talker listener relay metronome pipeline heater add_two_ints_server add_two_ints_client
    cruise fibonacci_action_server fibonacci_action_client tf_broadcaster tf_listener two_rates)
  install(PROGRAMS py/${program}.py DESTINATION lib/${PROJECT_NAME} RENAME ${program}_py)
endforeach()

# The parameters of `cruise` in a file: `--ros-args --params-file <this>`
install(DIRECTORY params DESTINATION share/${PROJECT_NAME})

# And in Ada, where there is a compiler for it: `ros2 run crom_examples talker_ada`, `listener_ada`
find_package(crom_ada QUIET)
set(test_languages "rust:cpp:python")
if(crom_ada_AVAILABLE)
  foreach(program talker listener relay metronome)
    crom_ada_add_executable(${program}_ada ada/${program}.adb TYPES example_interfaces/msg/String)
    install(PROGRAMS ${${program}_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  endforeach()
  string(APPEND test_languages ":ada")
else()
  message(STATUS "CROM for Ada is not available: the Ada examples are not built")
endif()

if(BUILD_TESTING)
  # The examples are also the test that the languages, and ROS 2, understand each other.
  # They run from the installation: `colcon test` after `colcon build`.
  find_package(ament_cmake_pytest REQUIRED)
  # Where each program is, told explicitly so that the test does not depend on how the
  # environment is set up. The ROS 2 side is optional: without it that part is skipped.
  get_filename_component(crom_prefix "${crom_DIR}/../../.." ABSOLUTE)
  set(program_dirs "${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}" "${crom_prefix}/lib/crom" "${crom_prefix}/bin")
  foreach(package rmw_zenoh_cpp demo_nodes_cpp tf2_ros)
    find_package(${package} QUIET)
    if(${package}_FOUND)
      get_filename_component(prefix "${${package}_DIR}/../../.." ABSOLUTE)
      list(APPEND program_dirs "${prefix}/lib/${package}")
    endif()
  endforeach()
  list(JOIN program_dirs ":" program_dirs)
  ament_add_pytest_test(test_languages test/test_languages.py TIMEOUT 600
    ENV "CROM_TEST_PROGRAM_DIRS=${program_dirs}" "CROM_TEST_LANGUAGES=${test_languages}")
endif()

ament_package()

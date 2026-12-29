cmake_minimum_required(VERSION 3.16)
project(crom_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(crom REQUIRED)
# The headers start threads: with a glibc older than 2.34 (conda's sysroot) that is a library.
find_package(Threads REQUIRED)

# Headers only: the library is the C interface of the `crom` package.
add_library(crom_cpp INTERFACE)
target_include_directories(crom_cpp INTERFACE
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(crom_cpp INTERFACE crom::c Threads::Threads)
target_compile_features(crom_cpp INTERFACE cxx_std_17)
# Its name for whoever uses it, here and installed (cmake/crom_cpp-extras.cmake): crom::crom.
add_library(crom::crom ALIAS crom_cpp)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_dependencies(crom)
# Threads is found by cmake/crom_cpp-extras.cmake, only where a language is enabled.

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  include(cmake/crom_cpp-extras.cmake)

  # Memory and undefined-behaviour checks in the tests, where the toolchain has them.
  include(CheckCXXSourceCompiles)
  set(CMAKE_REQUIRED_FLAGS "-fsanitize=address,undefined")
  check_cxx_source_compiles("int main() {return 0;}" CROM_CPP_HAS_SANITIZERS)
  unset(CMAKE_REQUIRED_FLAGS)
  function(crom_cpp_test name)
    ament_add_gtest(${name} test/${name}.cpp TIMEOUT 300)
    target_link_libraries(${name} crom_cpp)
    if(CROM_CPP_HAS_SANITIZERS)
      target_compile_options(${name} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined)
      target_link_options(${name} PRIVATE -fsanitize=address,undefined)
    endif()
  endfunction()

  crom_cpp_test(test_cdr)

  # crom_cpp_generate_for_tests(<target> <type>...)
  #
  # Only for the tests of this package: everybody else gets the types of an interface
  # package from the package that generates them once (crom_interface_package() of
  # crom_idl), which this package cannot depend on, because it depends on this one.
  # Generates the C++ headers of the given types (and of every type they contain) and
  # makes them available to <target>:
  #
  #   crom_cpp_generate_for_tests(my_node sensor_msgs/msg/LaserScan geometry_msgs/msg/Twist)
  #
  #   #include "crom/sensor_msgs/msg/laser_scan.hpp"  // struct crom::sensor_msgs::msg::LaserScan
  #
  # The definitions are read from the installed message packages, so those must be found
  # (a <depend> on them in package.xml is enough).
  function(crom_cpp_generate_for_tests target)
    set(types ${ARGN})
    if(NOT TARGET ${target})
      message(FATAL_ERROR "crom_cpp_generate_for_tests: '${target}' is not a target")
    endif()
    if(NOT types)
      message(FATAL_ERROR "crom_cpp_generate_for_tests(${target}): no message types given")
    endif()
    set(dir "${CMAKE_CURRENT_BINARY_DIR}/crom_generated/${target}")
    # Now, so that a type that does not exist stops the configuration with its reason...
    execute_process(
      COMMAND ${CROM_EXECUTABLE} generate cpp --out ${dir} ${types}
      RESULT_VARIABLE result ERROR_VARIABLE error OUTPUT_QUIET)
    if(NOT result EQUAL 0)
      message(FATAL_ERROR "crom_cpp_generate_for_tests(${target}): ${error}")
    endif()
    # ...and on every build, so that a changed definition is picked up. Unchanged headers
    # are not rewritten, so nothing is recompiled for them.
    add_custom_target(${target}_crom_interfaces
      COMMAND ${CROM_EXECUTABLE} generate cpp --out ${dir} ${types} > ${dir}/generated.txt
      COMMENT "Generating CROM message headers for ${target}"
      VERBATIM)
    add_dependencies(${target} ${target}_crom_interfaces)
    get_target_property(kind ${target} TYPE)
    if(kind STREQUAL "INTERFACE_LIBRARY")
      target_include_directories(${target} INTERFACE "$<BUILD_INTERFACE:${dir}>")
    else()
      target_include_directories(${target} PRIVATE "${dir}")
    endif()
  endfunction()

  crom_cpp_test(test_api)
  crom_cpp_generate_for_tests(test_api
    std_msgs/msg/String sensor_msgs/msg/Image geometry_msgs/msg/PoseWithCovariance
    rcl_interfaces/msg/ParameterDescriptor sensor_msgs/msg/NavSatStatus std_msgs/msg/Empty std_msgs/msg/ColorRGBA
    example_interfaces/srv/AddTwoInts example_interfaces/action/Fibonacci
    std_msgs/msg/Header builtin_interfaces/msg/Duration std_msgs/msg/Int32)

  # Without sanitizers: it replaces operator new to count what reading allocates.
  ament_add_gtest(test_no_alloc test/test_no_alloc.cpp TIMEOUT 300)
  target_link_libraries(test_no_alloc crom_cpp)
  crom_cpp_generate_for_tests(test_no_alloc
    std_msgs/msg/String sensor_msgs/msg/Image rcl_interfaces/msg/ListParametersResult)

  # Linked with libcrom_watch: the allocations of its real-time steps are counted (Aud-4).
  ament_add_gtest(test_watch test/test_watch.cpp TIMEOUT 300)
  target_link_libraries(test_watch crom_cpp)
  crom_watch_allocations(test_watch)
  crom_cpp_generate_for_tests(test_watch rcl_interfaces/msg/Log)

  # TF against what tf2 answers (the fixtures of crom, made by tools/tf2_fixtures.py).
  crom_cpp_test(test_tf_parity)
  crom_cpp_generate_for_tests(test_tf_parity
    geometry_msgs/msg/PointStamped geometry_msgs/msg/PoseStamped geometry_msgs/msg/Vector3Stamped
    geometry_msgs/msg/QuaternionStamped geometry_msgs/msg/TransformStamped geometry_msgs/msg/WrenchStamped
    geometry_msgs/msg/PoseWithCovarianceStamped geometry_msgs/msg/Twist)
  get_filename_component(tf2_fixtures "${crom_DIR}/../test/tf2_parity.txt" ABSOLUTE)
  target_compile_definitions(test_tf_parity PRIVATE "CROM_TF2_FIXTURES=\"${tf2_fixtures}\"")

  crom_cpp_test(test_smart_ptr)
  crom_cpp_generate_for_tests(test_smart_ptr
    std_msgs/msg/String example_interfaces/srv/AddTwoInts example_interfaces/action/Fibonacci)

  # Every installed interface, generated and compiled, against messages serialized by ROS 2.
  set(all_dir "${CMAKE_CURRENT_BINARY_DIR}/crom_generated/all")
  execute_process(
    COMMAND ${CROM_EXECUTABLE} generate cpp --all --out ${all_dir}
    RESULT_VARIABLE result OUTPUT_VARIABLE generated ERROR_VARIABLE skipped)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "cannot generate the headers of the installed interfaces: ${skipped}")
  endif()
  string(REGEX MATCHALL "[^\n]+" generated_types "${generated}")
  set(includes "")
  set(cases "")
  set(names "")
  set(hashes "")
  foreach(type ${generated_types})
    # The header and the type as CROM names them (D-93): crom/sensor_msgs/msg/laser_scan.hpp,
    # ::crom::sensor_msgs::msg::LaserScan.
    string(REGEX REPLACE "^([^/]+/[^/]+)/(.+)$" "\\1" where "${type}")
    string(REGEX REPLACE "^([^/]+/[^/]+)/(.+)$" "\\2" name "${type}")
    string(REGEX REPLACE "(.)([A-Z][a-z]+)" "\\1_\\2" file "${name}")
    string(REGEX REPLACE "([a-z0-9])([A-Z])" "\\1_\\2" file "${file}")
    string(TOLOWER "${file}" file)
    set(header "crom/${where}/${file}.hpp")
    string(REPLACE "/" "::" cpp_type "::crom::${type}")
    string(APPEND includes "#include \"${header}\"\n")
    string(APPEND cases "  if (type == \"${type}\") {return round_trip<${cpp_type}>(data, size, out);}\n")
    string(APPEND names "  \"${type}\",\n")
    string(APPEND hashes "  {\"${type}\", ${cpp_type}::TYPE_HASH},\n")
  endforeach()
  file(WRITE "${all_dir}/dispatch.hpp.new"
    "// Generated by CMake. Do not edit.\n#include <cstddef>\n#include <cstdint>\n#include <string>\n#include <vector>\n"
    "${includes}\n"
    "template<typename T>\nbool round_trip(const std::uint8_t * data, std::size_t size, std::vector<std::uint8_t> & out)\n"
    "{\n  T message;\n  crom::cdr::decode(data, size, message);\n  out = crom::cdr::encode(message);\n"
    "  T again;\n  crom::cdr::decode(out.data(), out.size(), again);\n  return again == message && T::TYPE != nullptr;\n}\n\n"
    "// Decodes and encodes again a message of `type`; false if the type was not generated\n// (then `known` is false) or the message does not survive the trip.\n"
    "inline bool dispatch(const std::string & type, const std::uint8_t * data, std::size_t size, std::vector<std::uint8_t> & out, bool & known)\n"
    "{\n  known = true;\n${cases}  known = false;\n  return false;\n}\n\n"
    "static const char * const GENERATED[] = {\n${names}};\n\n"
    "// Each generated type and the hash its code carries.\n"
    "static const char * const HASHES[][2] = {\n${hashes}};\n")
  execute_process(COMMAND ${CMAKE_COMMAND} -E copy_if_different "${all_dir}/dispatch.hpp.new" "${all_dir}/dispatch.hpp")
  crom_cpp_test(test_fixtures)
  # The headers follow the generator on every build, not only when CMake configures.
  add_custom_target(test_fixtures_crom_interfaces
    COMMAND ${CROM_EXECUTABLE} generate cpp --all --out ${all_dir} > ${all_dir}/generated.txt 2> ${all_dir}/skipped.txt
    COMMENT "Generating CROM message headers for every installed interface"
    VERBATIM)
  add_dependencies(test_fixtures test_fixtures_crom_interfaces)
  target_include_directories(test_fixtures PRIVATE "${all_dir}")
  get_filename_component(fixtures "${crom_DIR}/../test/cdr_fixtures.txt" ABSOLUTE)
  target_compile_definitions(test_fixtures PRIVATE "CROM_FIXTURES=\"${fixtures}\"")
endif()

ament_package(CONFIG_EXTRAS cmake/crom_cpp-extras.cmake)

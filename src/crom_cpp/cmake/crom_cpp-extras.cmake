# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# The `crom` command, which generates the message headers
get_filename_component(_crom_bin "${crom_DIR}/../../../bin" ABSOLUTE)
find_program(CROM_EXECUTABLE crom HINTS "${_crom_bin}" REQUIRED)
unset(_crom_bin)

# crom_generate_interfaces(<target> <type>...)
#
# Generates the C++ headers of the given ROS 2 message types (and of every type they
# contain) and makes them available to <target>:
#
#   crom_generate_interfaces(my_node sensor_msgs/msg/LaserScan geometry_msgs/msg/Twist)
#
#   #include "sensor_msgs/msg/laser_scan.hpp"     // struct sensor_msgs::msg::LaserScan
#
# The definitions are read from the installed message packages, so those must be found
# (a <depend> on them in package.xml is enough).
function(crom_generate_interfaces target)
  set(types ${ARGN})
  if(NOT TARGET ${target})
    message(FATAL_ERROR "crom_generate_interfaces: '${target}' is not a target")
  endif()
  if(NOT types)
    message(FATAL_ERROR "crom_generate_interfaces(${target}): no message types given")
  endif()
  set(dir "${CMAKE_CURRENT_BINARY_DIR}/crom_generated/${target}")
  # Now, so that a type that does not exist stops the configuration with its reason...
  execute_process(
    COMMAND ${CROM_EXECUTABLE} generate cpp --out ${dir} ${types}
    RESULT_VARIABLE result ERROR_VARIABLE error OUTPUT_QUIET)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "crom_generate_interfaces(${target}): ${error}")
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

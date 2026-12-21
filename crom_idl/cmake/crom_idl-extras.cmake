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

# crom_interface_package(<interface_package> [DEPENDS <interface_package>...])
#
# Generates the CROM types of every message, service and action of a package of ROS 2
# interfaces, from its installed definitions, and installs them. This is the one place
# where the types of that package are generated: whoever uses them finds them here.
#
# A package with nothing else is enough (a "companion" of the interface package):
#
#   project(crom_sensor_msgs NONE)
#   find_package(ament_cmake REQUIRED)
#   find_package(crom_idl REQUIRED)
#   crom_interface_package(sensor_msgs DEPENDS builtin_interfaces geometry_msgs std_msgs)
#   ament_package()
#
# An interface package of yours needs no companion: it calls this on itself
# (`crom_interface_package(${PROJECT_NAME} DEPENDS ...)`), next to whatever else it does
# with its definitions, and its types are read from its sources.
#
# DEPENDS names the other interface packages its types contain; their types come from
# the packages `crom_<name>`, which package.xml has to depend on. Who uses the types:
#
#   find_package(crom_sensor_msgs REQUIRED)
#   target_link_libraries(my_node crom::sensor_msgs)
#
#   #include "crom/sensor_msgs/msg/laser_scan.hpp"     // crom::sensor_msgs::msg::LaserScan
#
# With rclcpp in the same program, "crom/ros/sensor_msgs/msg/laser_scan.hpp" adds
# crom::to_ros() and crom::from_ros() to go to and from the type of ROS 2 (D-93).
function(crom_interface_package package)
  cmake_parse_arguments(ARG "" "" "DEPENDS" ${ARGN})
  if(ARG_UNPARSED_ARGUMENTS)
    message(FATAL_ERROR "crom_interface_package(${package}): unexpected ${ARG_UNPARSED_ARGUMENTS}")
  endif()
  set(dir "${CMAKE_CURRENT_BINARY_DIR}/crom_interfaces")
  # Where the definitions are: the prefixes this package is built against (in a build for
  # another platform the environment does not say them), then those of the environment.
  string(REPLACE ";" ":" prefixes "${CMAKE_PREFIX_PATH}")
  set(ament "${prefixes}:$ENV{AMENT_PREFIX_PATH}")
  if(package STREQUAL PROJECT_NAME)
    # Its own interfaces: they are not installed yet, so their definitions are read
    # from the sources, found where an installed package would have them.
    file(MAKE_DIRECTORY "${dir}/own/share")
    file(CREATE_LINK "${CMAKE_CURRENT_SOURCE_DIR}" "${dir}/own/share/${package}" SYMBOLIC)
    set(ament "${dir}/own:${ament}")
  endif()
  set(generate ${CMAKE_COMMAND} -E env "AMENT_PREFIX_PATH=${ament}"
    ${CROM_EXECUTABLE} generate cpp --out ${dir}/cpp --package ${package})
  # Now, so that a package that is not there stops the configuration with its reason...
  execute_process(COMMAND ${generate}
    RESULT_VARIABLE result OUTPUT_VARIABLE contains ERROR_VARIABLE error
    OUTPUT_STRIP_TRAILING_WHITESPACE)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "crom_interface_package(${package}): ${error}")
  endif()
  if(error)
    # What cannot be generated (said once, here) is left out; the rest is there.
    string(STRIP "${error}" error)
    message(STATUS "crom_interface_package(${package}): ${error}")
  endif()
  # What its types contain is what it has to say it depends on: no more, no less.
  separate_arguments(contains)
  foreach(other ${contains})
    if(NOT other IN_LIST ARG_DEPENDS)
      message(FATAL_ERROR
        "crom_interface_package(${package}): its types contain types of '${other}': "
        "add it to DEPENDS, and <depend>crom_${other}</depend> to package.xml")
    endif()
  endforeach()
  foreach(other ${ARG_DEPENDS})
    if(NOT other IN_LIST contains)
      message(FATAL_ERROR
        "crom_interface_package(${package}): no type of it contains a type of '${other}': "
        "take it out of DEPENDS")
    endif()
  endforeach()
  # ...and on every build, so that a changed definition is picked up. Headers that do
  # not change are not rewritten, so nothing is compiled again for them.
  add_custom_target(crom_interfaces_of_${package} ALL
    COMMAND ${generate} --quiet
    COMMENT "Generating the CROM types of ${package}"
    VERBATIM)

  # Rust: the crate crom_<package> (D-136), its sources installed for whoever builds
  # against them, as the `crom` package installs its own.
  set(generate_rust ${CMAKE_COMMAND} -E env "AMENT_PREFIX_PATH=${ament}"
    ${CROM_EXECUTABLE} generate rust --out ${dir}/rust --package ${package} --quiet)
  execute_process(COMMAND ${generate_rust}
    RESULT_VARIABLE result OUTPUT_QUIET ERROR_VARIABLE error)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "crom_interface_package(${package}): its Rust crate: ${error}")
  endif()
  add_custom_target(crom_rust_of_${package} ALL
    COMMAND ${generate_rust}
    COMMENT "Generating the CROM Rust crate of ${package}"
    VERBATIM)
  install(DIRECTORY ${dir}/rust/ DESTINATION share/${PROJECT_NAME}/cargo)

  # C++: headers only, where ROS 2 has its own but under a root of ours.
  add_library(crom_types_of_${package} INTERFACE)
  set_target_properties(crom_types_of_${package} PROPERTIES EXPORT_NAME ${package})
  add_library(crom::${package} ALIAS crom_types_of_${package})
  add_dependencies(crom_types_of_${package} crom_interfaces_of_${package})
  target_include_directories(crom_types_of_${package} INTERFACE
    "$<BUILD_INTERFACE:${dir}/cpp>" "$<INSTALL_INTERFACE:include/crom_interfaces>")
  target_link_libraries(crom_types_of_${package} INTERFACE crom::crom)
  set(found "find_package(crom_cpp REQUIRED)\n")
  foreach(other ${ARG_DEPENDS})
    find_package(crom_${other} REQUIRED)
    target_link_libraries(crom_types_of_${package} INTERFACE crom::${other})
    string(APPEND found "find_package(crom_${other} REQUIRED)\n")
  endforeach()
  install(DIRECTORY ${dir}/cpp/ DESTINATION include/crom_interfaces)
  install(TARGETS crom_types_of_${package} EXPORT crom_interfaces_of_${package})
  install(EXPORT crom_interfaces_of_${package} NAMESPACE crom::
    FILE crom_interfaces_of_${package}.cmake DESTINATION share/${PROJECT_NAME}/cmake)

  # What `find_package` of this package brings: the target `crom::<package>`. Not named
  # crom_interfaces_of_<package>-*.cmake: install(EXPORT) takes those for files of its own
  # and removes them whenever the export changes.
  set(extras "${CMAKE_CURRENT_BINARY_DIR}/crom_extras_of_${package}.cmake")
  # And its crate, for crom_cargo_args() of whoever builds Rust code against it.
  file(WRITE ${extras}
    "${found}include(\"\${${PROJECT_NAME}_DIR}/crom_interfaces_of_${package}.cmake\")\n"
    "get_filename_component(_crom_crate \"\${${PROJECT_NAME}_DIR}/../cargo\" ABSOLUTE)\n"
    "set_property(GLOBAL APPEND PROPERTY CROM_INTERFACE_CRATES \"crom_${package}=\${_crom_crate}\")\n"
    "unset(_crom_crate)\n")
  list(APPEND ${PROJECT_NAME}_CONFIG_EXTRAS ${extras})
  set(${PROJECT_NAME}_CONFIG_EXTRAS ${${PROJECT_NAME}_CONFIG_EXTRAS} PARENT_SCOPE)
endfunction()

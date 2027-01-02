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

# For ROS packages with Rust code that uses the CROM crates.
#
# `crom` installs the sources of its crates and of the third-party crates they
# need. A package declares `crom = "<version>"` in its Cargo.toml and builds with
# the arguments given by crom_cargo_args(), which point cargo at those sources:
# no network and no path to another package in the source tree.

# Only packages with Rust code need cargo: it is looked for when they ask for it. In a
# conda build for another platform, the cargo of the machine that builds.
if(DEFINED ENV{BUILD_PREFIX} AND EXISTS "$ENV{BUILD_PREFIX}/bin/cargo")
  set(CARGO_EXECUTABLE "$ENV{BUILD_PREFIX}/bin/cargo" CACHE FILEPATH "cargo of the machine that builds" FORCE)
endif()
find_program(CARGO_EXECUTABLE cargo)

# The Rust target of a machine.
function(_crom_rust_triple processor out)
  if(processor MATCHES "^(aarch64|arm64|ARM64)$")
    set(${out} "aarch64-unknown-linux-gnu" PARENT_SCOPE)
  elseif(processor MATCHES "^(x86_64|AMD64|amd64)$")
    set(${out} "x86_64-unknown-linux-gnu" PARENT_SCOPE)
  else()
    message(FATAL_ERROR "crom: no Rust target for a ${processor} machine")
  endif()
endfunction()

# Where the CROM cargo workspace is installed
get_filename_component(crom_CARGO_DIR "${crom_DIR}/../cargo" ABSOLUTE)

# The `crom` command, which generates the types of each language (CROM_EXECUTABLE). Cross
# compiling (a conda build for another platform): the crom of the machine that builds,
# which can run here; the one of the target cannot.
if(CMAKE_CROSSCOMPILING AND DEFINED ENV{BUILD_PREFIX} AND EXISTS "$ENV{BUILD_PREFIX}/bin/crom")
  set(CROM_EXECUTABLE "$ENV{BUILD_PREFIX}/bin/crom" CACHE FILEPATH "the crom command of the machine that builds" FORCE)
endif()
get_filename_component(_crom_bin "${crom_DIR}/../../../bin" ABSOLUTE)
find_program(CROM_EXECUTABLE crom HINTS "${_crom_bin}")
unset(_crom_bin)

# Where the definitions of interface packages are looked for: the prefixes this package is
# built against (in a build for another platform the environment does not say them), then
# those of the environment. Its own interfaces are not installed yet: read from its sources,
# found where an installed package would have them.
function(_crom_interface_prefixes package out)
  string(REPLACE ";" ":" prefixes "${CMAKE_PREFIX_PATH}")
  set(ament "${prefixes}:$ENV{AMENT_PREFIX_PATH}")
  if(package STREQUAL PROJECT_NAME)
    set(own "${CMAKE_CURRENT_BINARY_DIR}/crom_interfaces/own")
    file(MAKE_DIRECTORY "${own}/share")
    file(CREATE_LINK "${CMAKE_CURRENT_SOURCE_DIR}" "${own}/share/${package}" SYMBOLIC)
    set(ament "${own}:${ament}")
  endif()
  set(${out} "${ament}" PARENT_SCOPE)
endfunction()

# An interface package a package names has to be in its package.xml: what builds here from
# an environment that happens to have it would not build from a clean one.
function(_crom_interface_declared package by)
  if(package STREQUAL PROJECT_NAME OR NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/package.xml")
    return()
  endif()
  file(READ "${CMAKE_CURRENT_SOURCE_DIR}/package.xml" manifest)
  if(NOT manifest MATCHES "<(depend|build_depend|test_depend)[^>]*>[ \t\r\n]*${package}[ \t\r\n]*<")
    message(FATAL_ERROR "${by}: '${package}' is not in package.xml: add <depend>${package}</depend>")
  endif()
endfunction()

# crom_interfaces(<target> [PUBLIC|PRIVATE] <interface_package>...)
#
# Gives <target> the CROM types of packages of ROS 2 interfaces: of every message, service
# and action of each package named, and of the packages their types contain (D-198). They
# are made here, in the build tree of this package, from the definitions the ROS 2 package
# installed; the package.xml depends on the ROS 2 package itself, as with rclcpp:
#
#   <depend>sensor_msgs</depend>
#
#   add_executable(my_node src/my_node.cpp)
#   target_link_libraries(my_node crom::crom)
#   crom_interfaces(my_node sensor_msgs nav_msgs)
#
#   #include "crom/sensor_msgs/msg/laser_scan.hpp"     // crom::sensor_msgs::msg::LaserScan
#
# With rclcpp in the same program, "crom/ros/sensor_msgs/msg/laser_scan.hpp" adds
# crom::to_ros() and crom::from_ros() to go to and from the type of ROS 2 (D-93).
#
# PRIVATE (the default): the headers are for the sources of <target>. PUBLIC: the headers of
# <target> show these types, so they are installed with it and whoever links it has them.
# A package that uses its own definitions names itself (${PROJECT_NAME}).
#
# This is for C++. Rust: crom_cargo_args() makes the crates the Cargo.toml names. Ada:
# crom_ada_add_executable(... TYPES ...).
function(crom_interfaces target)
  set(packages ${ARGN})
  set(scope PRIVATE)
  if(packages)
    list(GET packages 0 first)
    if(first STREQUAL "PUBLIC" OR first STREQUAL "PRIVATE")
      set(scope ${first})
      list(REMOVE_AT packages 0)
    endif()
  endif()
  if(NOT TARGET ${target})
    message(FATAL_ERROR "crom_interfaces: '${target}' is not a target")
  endif()
  if(NOT packages)
    message(FATAL_ERROR "crom_interfaces(${target}): no interface package given")
  endif()
  if(NOT CROM_EXECUTABLE)
    message(FATAL_ERROR "crom_interfaces(${target}): the crom command was not found")
  endif()
  # One place for the project: a package made for one target is there for the others.
  set(dir "${CMAKE_CURRENT_BINARY_DIR}/crom_interfaces/cpp")
  foreach(package ${packages})
    _crom_interface_declared(${package} "crom_interfaces(${target})")
  endforeach()
  set(pending ${packages})
  set(given "")
  while(pending)
    list(POP_FRONT pending package)
    if(package IN_LIST given)
      continue()
    endif()
    list(APPEND given ${package})
    get_property(made DIRECTORY "${PROJECT_SOURCE_DIR}" PROPERTY CROM_INTERFACES_OF_${package} SET)
    if(NOT made)
      _crom_interface_prefixes(${package} ament)
      set(generate ${CMAKE_COMMAND} -E env "AMENT_PREFIX_PATH=${ament}"
        ${CROM_EXECUTABLE} generate cpp --out ${dir} --package ${package})
      # Now, so that a package that is not there stops the configuration with its reason...
      execute_process(COMMAND ${generate}
        RESULT_VARIABLE result OUTPUT_VARIABLE contains ERROR_VARIABLE error
        OUTPUT_STRIP_TRAILING_WHITESPACE)
      if(NOT result EQUAL 0)
        message(FATAL_ERROR "crom_interfaces(${target}): ${package}: ${error}")
      endif()
      if(error)
        # What cannot be generated (said once, here) is left out; the rest is there.
        string(STRIP "${error}" error)
        message(STATUS "crom_interfaces(${target}): ${package}: ${error}")
      endif()
      separate_arguments(contains)
      # ...and on every build, so that a changed definition is picked up. Headers that do
      # not change are not rewritten, so nothing is compiled again for them.
      add_custom_target(crom_interfaces_of_${package}
        COMMAND ${generate} --quiet
        COMMENT "Generating the CROM types of ${package}"
        VERBATIM)
      set_property(DIRECTORY "${PROJECT_SOURCE_DIR}" PROPERTY CROM_INTERFACES_OF_${package} "${contains}")
    endif()
    get_property(contains DIRECTORY "${PROJECT_SOURCE_DIR}" PROPERTY CROM_INTERFACES_OF_${package})
    list(APPEND pending ${contains})
    add_dependencies(${target} crom_interfaces_of_${package})
  endwhile()
  get_target_property(kind ${target} TYPE)
  set(installed "$<INSTALL_INTERFACE:include/${PROJECT_NAME}/crom_interfaces>")
  if(kind STREQUAL "INTERFACE_LIBRARY")
    target_include_directories(${target} INTERFACE "$<BUILD_INTERFACE:${dir}>")
    if(scope STREQUAL "PUBLIC")
      target_include_directories(${target} INTERFACE "${installed}")
    endif()
  elseif(scope STREQUAL "PUBLIC")
    target_include_directories(${target} PUBLIC "$<BUILD_INTERFACE:${dir}>" "${installed}")
  else()
    target_include_directories(${target} PRIVATE "${dir}")
  endif()
  # Installed once, with what the whole project made: the same text wherever it is.
  get_property(installs DIRECTORY "${PROJECT_SOURCE_DIR}" PROPERTY CROM_INTERFACES_INSTALLED SET)
  if(scope STREQUAL "PUBLIC" AND NOT installs)
    install(DIRECTORY ${dir}/ DESTINATION include/${PROJECT_NAME}/crom_interfaces)
    set_property(DIRECTORY "${PROJECT_SOURCE_DIR}" PROPERTY CROM_INTERFACES_INSTALLED TRUE)
  endif()
endfunction()

# The Rust crate crom_<package> of an interface package (D-136), made in the build tree of
# this package; says where it is.
function(_crom_interface_crate package out)
  set(crate "${CMAKE_CURRENT_BINARY_DIR}/crom_interfaces/rust/crom_${package}")
  get_property(made DIRECTORY "${PROJECT_SOURCE_DIR}" PROPERTY CROM_INTERFACE_CRATE_OF_${package} SET)
  if(NOT made)
    _crom_interface_prefixes(${package} ament)
    set(generate ${CMAKE_COMMAND} -E env "AMENT_PREFIX_PATH=${ament}"
      ${CROM_EXECUTABLE} generate rust --out ${crate} --package ${package} --quiet)
    execute_process(COMMAND ${generate} RESULT_VARIABLE result OUTPUT_QUIET ERROR_VARIABLE error)
    if(NOT result EQUAL 0)
      message(FATAL_ERROR "crom_cargo_args: the Rust crate of ${package}: ${error}")
    endif()
    set_property(DIRECTORY "${PROJECT_SOURCE_DIR}" PROPERTY CROM_INTERFACE_CRATE_OF_${package} TRUE)
  endif()
  set(${out} "${crate}" PARENT_SCOPE)
endfunction()

# crom_cargo_args(<variable>): cargo arguments to build against the installed CROM crates.
function(crom_cargo_args variable)
  if(NOT CARGO_EXECUTABLE)
    message(FATAL_ERROR "cargo was not found: a package with Rust code needs <build_depend>cargo</build_depend>")
  endif()
  set(${variable}
    "--locked"
    "--offline"
    "--config" "source.crates-io.replace-with=\"crom-vendor\""
    "--config" "source.crom-vendor.directory=\"${crom_CARGO_DIR}/vendor\""
    "--config" "patch.crates-io.crom.path=\"${crom_CARGO_DIR}/crates/crom\"")
  # The crates of interface packages (crom_<package>, D-136) that the Cargo.toml of this
  # package uses, and those they use, made here from the definitions of the ROS 2 packages
  # (D-198): only those, as a patch that is not used is written into Cargo.lock.
  # Named as they are (`crom_std_msgs = "..."`) or renamed (`std_msgs = { package = "crom_std_msgs", ... }`).
  file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/Cargo.toml" wanted REGEX "^crom_[A-Za-z0-9_]+ *=|package *= *\"crom_")
  set(pending "")
  foreach(line ${wanted})
    if(line MATCHES "package *= *\"crom_([A-Za-z0-9_]+)\"")
      list(APPEND pending ${CMAKE_MATCH_1})
    elseif(line MATCHES "^crom_([A-Za-z0-9_]+)")
      list(APPEND pending ${CMAKE_MATCH_1})
    endif()
  endforeach()
  foreach(package ${pending})
    _crom_interface_declared(${package} "crom_cargo_args: Cargo.toml uses crom_${package}")
  endforeach()
  set(patched "")
  while(pending)
    list(POP_FRONT pending package)
    if(package IN_LIST patched)
      continue()
    endif()
    list(APPEND patched ${package})
    _crom_interface_crate(${package} crate)
    list(APPEND ${variable} "--config" "patch.crates-io.crom_${package}.path=\"${crate}\"")
    file(STRINGS "${crate}/Cargo.toml" uses REGEX "^crom_[A-Za-z0-9_]+ *=")
    foreach(line ${uses})
      string(REGEX MATCH "^crom_([A-Za-z0-9_]+)" other "${line}")
      list(APPEND pending ${CMAKE_MATCH_1})
    endforeach()
  endwhile()
  # Cross compiling: for the target of the other platform, linked with its compiler, and
  # the build scripts with the one of this machine.
  if(CMAKE_CROSSCOMPILING)
    _crom_rust_triple("${CMAKE_SYSTEM_PROCESSOR}" target)
    # The compiler of the project links: C, or C++ in a project that has no C.
    set(linker "${CMAKE_C_COMPILER}")
    if(NOT linker)
      set(linker "${CMAKE_CXX_COMPILER}")
    endif()
    if(NOT linker)
      set(linker "$ENV{CC}")
    endif()
    list(APPEND ${variable} "--target" "${target}"
      "--config" "target.${target}.linker=\"${linker}\"")
    if(DEFINED ENV{CC_FOR_BUILD})
      _crom_rust_triple("${CMAKE_HOST_SYSTEM_PROCESSOR}" host)
      list(APPEND ${variable} "--config" "target.${host}.linker=\"$ENV{CC_FOR_BUILD}\"")
    endif()
  endif()
  set(${variable} ${${variable}} PARENT_SCOPE)
endfunction()

# crom_cargo_output(<variable> <target-dir>): where cargo leaves what it builds in release,
# `<target-dir>/release`, or `<target-dir>/<target>/release` when cross compiling.
function(crom_cargo_output variable target_dir)
  if(CMAKE_CROSSCOMPILING)
    _crom_rust_triple("${CMAKE_SYSTEM_PROCESSOR}" target)
    set(${variable} "${target_dir}/${target}/release" PARENT_SCOPE)
  else()
    set(${variable} "${target_dir}/release" PARENT_SCOPE)
  endif()
endfunction()

# The C interface as a target: target_link_libraries(<target> crom::c)
if(NOT TARGET crom::c)
  get_filename_component(_crom_prefix "${crom_DIR}/../../.." ABSOLUTE)
  add_library(crom::c SHARED IMPORTED)
  set_target_properties(crom::c PROPERTIES
    IMPORTED_LOCATION "${_crom_prefix}/lib/libcrom_c.so.0"
    IMPORTED_SONAME "libcrom_c.so.0"
    INTERFACE_INCLUDE_DIRECTORIES "${_crom_prefix}/include")
  unset(_crom_prefix)
endif()

# crom_watch_allocations(<target>): the allocations of <target> inside real-time steps are
# counted by their cycles, said, and shown by crom ps (Aud-4, D-139); the schedule may make
# them fault or stop the run (on_alloc). Links libcrom_watch ahead of the C library.
function(crom_watch_allocations target)
  find_library(_crom_watch crom_watch HINTS "${crom_DIR}/../../../lib" REQUIRED NO_DEFAULT_PATH)
  # Link options, which go with either signature of target_link_libraries.
  target_link_options(${target} PRIVATE "LINKER:--no-as-needed" "${_crom_watch}" "LINKER:--as-needed")
endfunction()

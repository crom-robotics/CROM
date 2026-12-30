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
  # package uses, and those they use, from the sources their packages installed: only those,
  # as a patch that is not used is written into Cargo.lock.
  get_property(crates GLOBAL PROPERTY CROM_INTERFACE_CRATES)
  foreach(crate ${crates})
    string(REPLACE "=" ";" parts "${crate}")
    list(GET parts 0 name)
    list(GET parts 1 path)
    set(_crom_crate_${name} "${path}")
  endforeach()
  # Named as they are (`crom_std_msgs = "..."`) or renamed (`std_msgs = { package = "crom_std_msgs", ... }`).
  file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/Cargo.toml" wanted REGEX "^crom_[A-Za-z0-9_]+ *=|package *= *\"crom_")
  set(pending "")
  foreach(line ${wanted})
    if(line MATCHES "package *= *\"(crom_[A-Za-z0-9_]+)\"")
      list(APPEND pending ${CMAKE_MATCH_1})
    elseif(line MATCHES "^(crom_[A-Za-z0-9_]+)")
      list(APPEND pending ${CMAKE_MATCH_1})
    endif()
  endforeach()
  set(patched "")
  while(pending)
    list(POP_FRONT pending name)
    if(name IN_LIST patched)
      continue()
    endif()
    if(NOT DEFINED _crom_crate_${name})
      message(FATAL_ERROR "crom_cargo_args: Cargo.toml uses ${name}: find_package() the package that "
        "has it before crom_cargo_args() (crom_ros_interfaces for the usual ROS 2 interfaces), and "
        "<depend> on it in package.xml")
    endif()
    list(APPEND patched ${name})
    list(APPEND ${variable} "--config" "patch.crates-io.${name}.path=\"${_crom_crate_${name}}\"")
    file(STRINGS "${_crom_crate_${name}}/Cargo.toml" uses REGEX "^crom_[A-Za-z0-9_]+ *=")
    foreach(line ${uses})
      string(REGEX MATCH "^crom_[A-Za-z0-9_]+" other "${line}")
      list(APPEND pending ${other})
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

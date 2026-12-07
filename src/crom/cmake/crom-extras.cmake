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

# Only packages with Rust code need cargo: it is looked for when they ask for it.
find_program(CARGO_EXECUTABLE cargo)

# Where the CROM cargo workspace is installed
get_filename_component(crom_CARGO_DIR "${crom_DIR}/../cargo" ABSOLUTE)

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
    "--config" "patch.crates-io.crom.path=\"${crom_CARGO_DIR}/crates/crom\""
    PARENT_SCOPE)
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

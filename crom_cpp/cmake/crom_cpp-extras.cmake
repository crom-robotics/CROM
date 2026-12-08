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

# The headers start threads: what links crom_cpp links Threads. Interface packages
# (project(... NONE)) find crom_cpp too, and FindThreads needs C or C++.
get_property(_crom_languages GLOBAL PROPERTY ENABLED_LANGUAGES)
if("C" IN_LIST _crom_languages OR "CXX" IN_LIST _crom_languages)
  find_package(Threads REQUIRED)
endif()
unset(_crom_languages)

# The `crom` command, which generates the message headers
# Cross compiling (a conda build for another platform): the crom of the machine that
# builds, which can run here; the one of the target cannot.
if(CMAKE_CROSSCOMPILING AND DEFINED ENV{BUILD_PREFIX} AND EXISTS "$ENV{BUILD_PREFIX}/bin/crom")
  set(CROM_EXECUTABLE "$ENV{BUILD_PREFIX}/bin/crom" CACHE FILEPATH "the crom command of the machine that builds" FORCE)
endif()
get_filename_component(_crom_bin "${crom_DIR}/../../../bin" ABSOLUTE)
find_program(CROM_EXECUTABLE crom HINTS "${_crom_bin}" REQUIRED)
unset(_crom_bin)

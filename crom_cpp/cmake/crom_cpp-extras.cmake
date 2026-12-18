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

# The `crom` command, which generates the message headers (CROM_EXECUTABLE, crom-extras.cmake).
find_package(crom REQUIRED)
if(NOT CROM_EXECUTABLE)
  message(FATAL_ERROR "crom_cpp: the crom command was not found")
endif()

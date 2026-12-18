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

# Whether the answers.ts kept in @crom/types is what crom writes now from its shapes.
execute_process(COMMAND ${CROM} generate ts --answers --out ${OUT} RESULT_VARIABLE result ERROR_VARIABLE error)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "crom generate ts --answers: ${error}")
endif()
file(READ ${KEPT} kept)
file(READ ${OUT}/answers.ts now)
if(NOT kept STREQUAL now)
  message(FATAL_ERROR "${KEPT} is out of date: crom generate ts --answers --out crom_ts/types/src")
endif()
message(STATUS "answers.ts is up to date")

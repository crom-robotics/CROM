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

# What a package that has programs in TypeScript uses (D-120): the compiler kept by crom_ts
# (nothing from the network) and @crom/types and @crom/node, found through NODE_PATH.
#
# TypeScript is optional in CROM, as Ada: check crom_ts_AVAILABLE first.
#
#   find_package(crom_ts QUIET)
#   if(crom_ts_AVAILABLE)
#     crom_ts_add_program(talker_ts ts/talker.ts)
#     install(PROGRAMS ${talker_ts_PROGRAM} DESTINATION lib/${PROJECT_NAME})
#   endif()

find_program(NODE_EXECUTABLE node)
get_filename_component(crom_ts_SHARE "${crom_ts_DIR}/.." ABSOLUTE)
set(crom_ts_TSC "${crom_ts_SHARE}/typescript/lib/tsc.js")
set(crom_ts_NODE_MODULES "${crom_ts_SHARE}/node_modules")
# Not there if crom_ts was built without Node.
if(NODE_EXECUTABLE AND EXISTS "${crom_ts_TSC}" AND EXISTS "${crom_ts_NODE_MODULES}/@crom/node")
  set(crom_ts_AVAILABLE TRUE)
else()
  set(crom_ts_AVAILABLE FALSE)
endif()

# crom_ts_add_program(<name> <main.ts>)
#
# Compiles <main.ts> to a program of Node (CommonJS, its first line `#!/usr/bin/env node`
# kept), type-checked against @crom/node. The program is left in ${<name>_PROGRAM}.
function(crom_ts_add_program name main)
  if(NOT crom_ts_AVAILABLE)
    message(FATAL_ERROR "crom_ts_add_program(${name}): CROM for TypeScript is not available; check crom_ts_AVAILABLE")
  endif()
  get_filename_component(source "${main}" ABSOLUTE)
  get_filename_component(stem "${main}" NAME_WE)
  set(out "${CMAKE_CURRENT_BINARY_DIR}/crom_ts/${name}")
  set(config "${out}/tsconfig.json")
  file(MAKE_DIRECTORY "${out}")
  file(WRITE "${config}" "{
  \"compilerOptions\": {
    \"target\": \"ES2023\", \"lib\": [\"ES2024\"], \"module\": \"commonjs\", \"moduleResolution\": \"node10\",
    \"strict\": true, \"baseUrl\": \"${crom_ts_NODE_MODULES}\", \"outDir\": \"${out}/js\", \"rootDir\": \"${CMAKE_CURRENT_SOURCE_DIR}\"
  },
  \"files\": [\"${source}\", \"${crom_ts_SHARE}/types/node-min.d.ts\"]
}
")
  file(RELATIVE_PATH relative "${CMAKE_CURRENT_SOURCE_DIR}" "${source}")
  string(REGEX REPLACE "\\.ts$" ".js" compiled "${relative}")
  add_custom_command(
    OUTPUT "${out}/${name}"
    COMMAND ${NODE_EXECUTABLE} ${crom_ts_TSC} -p "${config}"
    COMMAND ${CMAKE_COMMAND} -E copy "${out}/js/${compiled}" "${out}/${name}"
    # Executable where it is built too: a symlinked install points at it.
    COMMAND chmod 755 "${out}/${name}"
    DEPENDS "${source}"
    COMMENT "TypeScript ${name}"
    VERBATIM)
  add_custom_target(${name} ALL DEPENDS "${out}/${name}")
  set(${name}_PROGRAM "${out}/${name}" PARENT_SCOPE)
endfunction()

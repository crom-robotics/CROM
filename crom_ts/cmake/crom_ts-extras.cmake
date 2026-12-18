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
#     crom_ts_add_program(talker_ts ts/talker.ts TYPES example_interfaces/msg/String)
#     install(PROGRAMS ${talker_ts_PROGRAM} DESTINATION lib/${PROJECT_NAME})
#   endif()

find_program(NODE_EXECUTABLE node)
# The `crom` command, which generates the types (CROM_EXECUTABLE, crom-extras.cmake).
find_package(crom QUIET)
get_filename_component(crom_ts_SHARE "${crom_ts_DIR}/.." ABSOLUTE)
set(crom_ts_TSC "${crom_ts_SHARE}/typescript/lib/tsc.js")
set(crom_ts_NODE_MODULES "${crom_ts_SHARE}/node_modules")
# Not there if crom_ts was built without Node.
if(NODE_EXECUTABLE AND CROM_EXECUTABLE AND EXISTS "${crom_ts_TSC}" AND EXISTS "${crom_ts_NODE_MODULES}/@crom/node")
  set(crom_ts_AVAILABLE TRUE)
else()
  set(crom_ts_AVAILABLE FALSE)
endif()

# crom_ts_add_program(<name> <main.ts> [TYPES <type>...])
#
# Compiles <main.ts> to a program of Node (CommonJS, its first line `#!/usr/bin/env node`
# kept), type-checked against @crom/node. TYPES (messages, or whole services and actions)
# get their static types (`crom generate ts`); the others are a Message. The program is
# left in ${<name>_PROGRAM}.
function(crom_ts_add_program name main)
  cmake_parse_arguments(ARG "" "" "TYPES" ${ARGN})
  if(NOT crom_ts_AVAILABLE)
    message(FATAL_ERROR "crom_ts_add_program(${name}): CROM for TypeScript is not available; check crom_ts_AVAILABLE")
  endif()
  if(ARG_UNPARSED_ARGUMENTS)
    message(FATAL_ERROR "crom_ts_add_program(${name}): unknown arguments: ${ARG_UNPARSED_ARGUMENTS}")
  endif()
  get_filename_component(source "${main}" ABSOLUTE)
  if(NOT EXISTS "${source}")
    message(FATAL_ERROR "crom_ts_add_program(${name}): ${source} does not exist")
  endif()
  set(out "${CMAKE_CURRENT_BINARY_DIR}/crom_ts/${name}")
  set(config "${out}/tsconfig.json")
  file(MAKE_DIRECTORY "${out}")
  set(types_file "")
  set(depends "${source}")
  if(ARG_TYPES)
    # Now, so that a type that does not exist stops the configuration with its reason...
    execute_process(
      COMMAND ${CROM_EXECUTABLE} generate ts --out ${out}/generated ${ARG_TYPES}
      RESULT_VARIABLE result ERROR_VARIABLE error OUTPUT_QUIET)
    if(NOT result EQUAL 0)
      message(FATAL_ERROR "crom_ts_add_program(${name}): ${error}")
    endif()
    set(types_file ", \"${out}/generated/crom-types.d.ts\"")
    # ...and on every build, so that a changed definition is picked up (the file is only
    # rewritten if it changed, and the program compiled again only then).
    add_custom_target(${name}_types
      COMMAND ${CROM_EXECUTABLE} generate ts --out ${out}/generated ${ARG_TYPES}
      BYPRODUCTS "${out}/generated/crom-types.d.ts"
      COMMENT "TypeScript types of ${name}"
      VERBATIM)
    list(APPEND depends "${out}/generated/crom-types.d.ts")
  endif()
  file(WRITE "${config}" "{
  \"compilerOptions\": {
    \"target\": \"ES2023\", \"lib\": [\"ES2024\"], \"module\": \"commonjs\", \"moduleResolution\": \"node10\",
    \"strict\": true, \"baseUrl\": \"${crom_ts_NODE_MODULES}\", \"outDir\": \"${out}/js\", \"rootDir\": \"${CMAKE_CURRENT_SOURCE_DIR}\"
  },
  \"files\": [\"${source}\", \"${crom_ts_SHARE}/types/node-min.d.ts\"${types_file}]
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
    DEPENDS ${depends}
    COMMENT "TypeScript ${name}"
    VERBATIM)
  add_custom_target(${name} ALL DEPENDS "${out}/${name}")
  if(ARG_TYPES)
    add_dependencies(${name} ${name}_types)
  endif()
  set(${name}_PROGRAM "${out}/${name}" PARENT_SCOPE)
endfunction()

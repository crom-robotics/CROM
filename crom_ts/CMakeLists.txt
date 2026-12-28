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

# CROM for TypeScript (D-120). Nothing comes from the network: koffi is built from its
# source (vendor/, with its cnoke) and the TypeScript is compiled by the tsc kept beside it.
cmake_minimum_required(VERSION 3.16)
project(crom_ts NONE)

find_package(ament_cmake REQUIRED)
find_program(NODE_EXECUTABLE node)

# TypeScript is optional, as Ada: the rest of the workspace (a robot's) builds without Node.
if(NOT NODE_EXECUTABLE)
  set(skip "node was not found (on Ubuntu: sudo apt install nodejs; in pixi: nodejs)")
  if(DEFINED ENV{CROM_REQUIRE_TS})
    message(FATAL_ERROR "crom_ts: CROM_REQUIRE_TS is set, but ${skip}")
  endif()
  message(WARNING "crom_ts: CROM for TypeScript is not built: ${skip}")
  ament_package(CONFIG_EXTRAS cmake/crom_ts-extras.cmake)
  return()
endif()

set(VENDOR ${CMAKE_CURRENT_SOURCE_DIR}/vendor)
set(OUT ${CMAKE_CURRENT_BINARY_DIR}/node_modules)

# The tarballs kept, checked against their sums, and opened in the build.
file(STRINGS ${VENDOR}/SHA256SUMS sums)
foreach(line IN LISTS sums)
  string(REGEX MATCH "^([0-9a-f]+)  (.+)$" _ "${line}")
  set(sum ${CMAKE_MATCH_1})
  set(pack ${CMAKE_MATCH_2})
  file(SHA256 ${VENDOR}/${pack} found)
  if(NOT found STREQUAL sum)
    message(FATAL_ERROR "crom_ts: ${pack} is not the one kept (its sum changed)")
  endif()
  string(REGEX REPLACE "\\.tgz$" "" name ${pack})
  file(ARCHIVE_EXTRACT INPUT ${VENDOR}/${pack} DESTINATION ${CMAKE_CURRENT_BINARY_DIR}/vendor/${name})
endforeach()
set(KOFFI ${CMAKE_CURRENT_BINARY_DIR}/vendor/koffi-3.5.1/package)
set(TSC ${CMAKE_CURRENT_BINARY_DIR}/vendor/typescript-5.9.3/package/lib/tsc.js)

# koffi, built here from its source with its own cnoke (CMake and a C++ compiler).
add_custom_command(
  OUTPUT ${KOFFI}/built.stamp
  COMMAND ${CMAKE_COMMAND} -E env HOME=${CMAKE_CURRENT_BINARY_DIR} ${NODE_EXECUTABLE} cnoke.cjs -P . -D src/koffi --release
  COMMAND ${CMAKE_COMMAND} -E touch built.stamp
  WORKING_DIRECTORY ${KOFFI}
  COMMENT "koffi, from its source"
  VERBATIM)

# The two packages, compiled to CommonJS (programs require() them through NODE_PATH).
file(GLOB_RECURSE TYPES_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/types/src/*.ts)
file(GLOB_RECURSE NODE_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/node/src/*.ts)
file(GLOB_RECURSE TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/*.ts)
add_custom_command(
  OUTPUT ${OUT}/@crom/types/dist/index.js
  COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_CURRENT_SOURCE_DIR}/types/package.json ${OUT}/@crom/types/package.json
  COMMAND ${NODE_EXECUTABLE} ${TSC} -p ${CMAKE_CURRENT_SOURCE_DIR}/types/tsconfig.json --outDir ${OUT}/@crom/types/dist
  DEPENDS ${TYPES_SOURCES} ${CMAKE_CURRENT_SOURCE_DIR}/types/tsconfig.json ${CMAKE_CURRENT_SOURCE_DIR}/types/package.json
  COMMENT "@crom/types"
  VERBATIM)
# The declarations a program reads need nothing of Node: checked without any of its types.
set(bare ${CMAKE_CURRENT_BINARY_DIR}/declarations_tsconfig.json)
file(WRITE ${bare} "{
  \"compilerOptions\": { \"noEmit\": true, \"strict\": true, \"target\": \"ES2023\", \"lib\": [\"ES2024\"],
    \"module\": \"commonjs\", \"moduleResolution\": \"node10\", \"types\": [], \"baseUrl\": \"${OUT}\" },
  \"files\": [\"${OUT}/@crom/node/dist/index.d.ts\"]
}
")
add_custom_command(
  OUTPUT ${OUT}/@crom/node/dist/index.js
  COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_CURRENT_SOURCE_DIR}/node/package.json ${OUT}/@crom/node/package.json
  COMMAND ${CMAKE_COMMAND} -E create_symlink ${KOFFI} ${OUT}/koffi
  COMMAND ${NODE_EXECUTABLE} ${TSC} -p ${CMAKE_CURRENT_SOURCE_DIR}/node/tsconfig.json --outDir ${OUT}/@crom/node/dist
    --baseUrl ${OUT}
  COMMAND ${NODE_EXECUTABLE} ${TSC} -p ${bare}
  DEPENDS ${NODE_SOURCES} ${OUT}/@crom/types/dist/index.js ${KOFFI}/built.stamp
    ${CMAKE_CURRENT_SOURCE_DIR}/node/tsconfig.json ${CMAKE_CURRENT_SOURCE_DIR}/node/package.json
  COMMENT "@crom/node"
  VERBATIM)
add_custom_target(crom_ts ALL DEPENDS ${OUT}/@crom/node/dist/index.js)

# Installed: the packages and koffi (only what it needs to run), found through NODE_PATH.
install(DIRECTORY ${OUT}/@crom DESTINATION share/${PROJECT_NAME}/node_modules)
install(FILES ${KOFFI}/package.json ${KOFFI}/index.cjs ${KOFFI}/index.d.ts ${KOFFI}/LICENSE.txt
  DESTINATION share/${PROJECT_NAME}/node_modules/koffi)
# Its loader (the .cjs under src/koffi, not the C++ it was built from) and the module built here.
install(DIRECTORY ${KOFFI}/src/koffi DESTINATION share/${PROJECT_NAME}/node_modules/koffi/src
  FILES_MATCHING PATTERN "*.cjs")
install(DIRECTORY ${KOFFI}/build/koffi DESTINATION share/${PROJECT_NAME}/node_modules/koffi/build
  FILES_MATCHING PATTERN "koffi.node" PATTERN "v*_native" EXCLUDE)
ament_environment_hooks(env-hooks/crom_ts_node_path.dsv.in env-hooks/crom_ts_node_path.sh.in)
# The compiler and the little of Node programs are checked against, for packages with programs
# in TypeScript (cmake/crom_ts-extras.cmake).
install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/vendor/typescript-5.9.3/package/
  DESTINATION share/${PROJECT_NAME}/typescript)
install(FILES types_min/node-min.d.ts DESTINATION share/${PROJECT_NAME}/types)

if(BUILD_TESTING)
  find_package(crom REQUIRED)
  if(NOT CROM_EXECUTABLE)
    message(FATAL_ERROR "the crom command was not found: it generates the types of the tests")
  endif()
  # The types of every installed interface (`crom generate ts --all`): all of them compile,
  # and the tests check them against what the codec decodes.
  set(generated ${CMAKE_CURRENT_BINARY_DIR}/test_types)
  add_custom_target(crom_ts_test_types
    COMMAND ${CROM_EXECUTABLE} generate ts --all --out ${generated} > ${generated}.txt 2> ${generated}.skipped
    BYPRODUCTS ${generated}/crom-types.d.ts
    COMMENT "TypeScript types of every installed interface"
    VERBATIM)
  # The tests, compiled beside the packages and run with the test runner of Node.
  set(config ${CMAKE_CURRENT_BINARY_DIR}/test_tsconfig.json)
  file(WRITE ${config} "{
  \"extends\": \"${CMAKE_CURRENT_SOURCE_DIR}/test/tsconfig.json\",
  \"compilerOptions\": { \"outDir\": \"${CMAKE_CURRENT_BINARY_DIR}/test\", \"baseUrl\": \"${OUT}\" },
  \"include\": [\"${CMAKE_CURRENT_SOURCE_DIR}/test/*.ts\", \"${CMAKE_CURRENT_SOURCE_DIR}/node/src/node.d.ts\",
    \"${generated}/crom-types.d.ts\"]
}
")
  add_custom_command(
    OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/test/messages.test.js
    COMMAND ${NODE_EXECUTABLE} ${TSC} -p ${config}
    # On the target, not on its files: the rules that make them would run twice at once.
    DEPENDS ${TEST_SOURCES} ${generated}/crom-types.d.ts crom_ts crom_ts_test_types
    COMMENT "crom_ts tests"
    VERBATIM)
  add_custom_target(crom_ts_tests ALL DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/test/messages.test.js)
  find_package(ament_cmake_test REQUIRED)
  # answers.ts is written from the shapes of crom-cli: kept up to date with them.
  ament_add_test(crom_ts_answers
    COMMAND ${CMAKE_COMMAND} -DCROM=${CROM_EXECUTABLE} -DKEPT=${CMAKE_CURRENT_SOURCE_DIR}/types/src/answers.ts
      -DOUT=${CMAKE_CURRENT_BINARY_DIR}/answers_now -P ${CMAKE_CURRENT_SOURCE_DIR}/test/answers_up_to_date.cmake
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    TIMEOUT 60)
  # The tests by name: a pattern would be Node's to expand, and Node before 21 (Jazzy's
  # 18) does not.
  set(TEST_FILES "")
  foreach(source ${TEST_SOURCES})
    get_filename_component(name ${source} NAME)
    if(name MATCHES "\\.test\\.ts$")
      string(REGEX REPLACE "\\.ts$" ".js" js ${name})
      list(APPEND TEST_FILES ${CMAKE_CURRENT_BINARY_DIR}/test/${js})
    endif()
  endforeach()
  set(RESULT ${CMAKE_BINARY_DIR}/test_results/${PROJECT_NAME}/crom_ts_test.xunit.xml)
  ament_add_test(crom_ts_test
    RESULT_FILE ${RESULT}
    COMMAND ${NODE_EXECUTABLE} --test --test-reporter=junit --test-reporter-destination=${RESULT}
      --test-reporter=spec --test-reporter-destination=stdout
      ${TEST_FILES}
    ENV NODE_PATH=${OUT} CROM_TS_TEST_TYPES=${generated}/crom-types.d.ts
    TIMEOUT 300)
endif()

ament_package(CONFIG_EXTRAS cmake/crom_ts-extras.cmake)

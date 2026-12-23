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

cmake_minimum_required(VERSION 3.16)
project(crom_manager NONE)

find_package(ament_cmake REQUIRED)
find_package(crom_ts QUIET)

# Without Node (and so without crom_ts) there is no Crom Manager; the rest builds.
if(NOT crom_ts_AVAILABLE)
  set(skip "CROM for TypeScript (crom_ts, with Node) is not available")
  if(DEFINED ENV{CROM_REQUIRE_TS})
    message(FATAL_ERROR "crom_manager: CROM_REQUIRE_TS is set, but ${skip}")
  endif()
  message(WARNING "crom_manager: Crom Manager is not built: ${skip}")
  ament_package()
  return()
endif()

# The pages are built with npm out of the build (web/, `npm run build`) and kept in
# web/dist: nothing is fetched here.
set(DIST ${CMAKE_CURRENT_SOURCE_DIR}/web/dist)
if(NOT EXISTS ${DIST}/index.html)
  message(FATAL_ERROR "crom_manager: web/dist is not there (cd web && npm ci && npm run build)")
endif()

ament_package_xml()
set(OUT ${CMAKE_CURRENT_BINARY_DIR}/out)
file(GLOB_RECURSE SERVER_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/server/src/*.ts)
file(GLOB_RECURSE WEB_FILES CONFIGURE_DEPENDS ${DIST}/*)
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/version.json "\"${crom_manager_VERSION}\"\n")

# The server, compiled with the compiler that crom_ts keeps; the pages beside it, as built.
add_custom_command(
  OUTPUT ${OUT}/server/main.js
  # @crom/types gives the shapes of the answers of crom (only types: nothing of it runs here).
  COMMAND ${NODE_EXECUTABLE} ${crom_ts_TSC} -p ${CMAKE_CURRENT_SOURCE_DIR}/server/tsconfig.json --outDir ${OUT}/server
    --baseUrl ${crom_ts_NODE_MODULES}
  COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_CURRENT_BINARY_DIR}/version.json ${OUT}/server/version.json
  COMMAND ${CMAKE_COMMAND} -E rm -rf ${OUT}/web
  COMMAND ${CMAKE_COMMAND} -E copy_directory ${DIST} ${OUT}/web
  DEPENDS ${SERVER_SOURCES} ${WEB_FILES} ${CMAKE_CURRENT_SOURCE_DIR}/server/tsconfig.json
  COMMENT "Crom Manager"
  VERBATIM)
add_custom_target(crom_manager ALL DEPENDS ${OUT}/server/main.js)
configure_file(crom-manager.in ${CMAKE_CURRENT_BINARY_DIR}/crom-manager COPYONLY)

install(DIRECTORY ${OUT}/server ${OUT}/web DESTINATION share/${PROJECT_NAME})
# In lib/<package>/: `crom manager` finds it there (D-107).
install(PROGRAMS ${CMAKE_CURRENT_BINARY_DIR}/crom-manager DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  file(GLOB TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/*.ts)
  set(TEST_OUT ${CMAKE_CURRENT_BINARY_DIR}/test_js)
  add_custom_command(
    OUTPUT ${TEST_OUT}/test/args.test.js
    COMMAND ${NODE_EXECUTABLE} ${crom_ts_TSC} -p ${CMAKE_CURRENT_SOURCE_DIR}/test/tsconfig.json --outDir ${TEST_OUT}
      --baseUrl ${crom_ts_NODE_MODULES}
    DEPENDS ${TEST_SOURCES} ${SERVER_SOURCES} ${CMAKE_CURRENT_SOURCE_DIR}/test/tsconfig.json
    COMMENT "crom_manager tests"
    VERBATIM)
  add_custom_target(crom_manager_tests ALL DEPENDS ${TEST_OUT}/test/args.test.js crom_manager)
  # The tests by name: Node 18 (Jazzy's) does not expand a pattern.
  set(TEST_FILES "")
  foreach(source ${TEST_SOURCES})
    get_filename_component(name ${source} NAME)
    if(name MATCHES "\\.test\\.ts$")
      string(REGEX REPLACE "\\.ts$" ".js" js ${name})
      list(APPEND TEST_FILES ${TEST_OUT}/test/${js})
    endif()
  endforeach()
  find_package(ament_cmake_test REQUIRED)
  set(RESULT ${CMAKE_BINARY_DIR}/test_results/${PROJECT_NAME}/crom_manager_test.xunit.xml)
  ament_add_test(crom_manager_test
    RESULT_FILE ${RESULT}
    COMMAND ${NODE_EXECUTABLE} --test --test-reporter=junit --test-reporter-destination=${RESULT}
      --test-reporter=spec --test-reporter-destination=stdout
      ${TEST_FILES}
    ENV CROM_MANAGER_PROGRAM=${OUT}/server/main.js CROM_MANAGER_WEB=${OUT}/web
    TIMEOUT 120)
endif()

ament_package()

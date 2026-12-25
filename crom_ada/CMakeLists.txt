cmake_minimum_required(VERSION 3.16)
project(crom_ada NONE)

find_package(ament_cmake REQUIRED)
find_package(crom REQUIRED)

# Finds gprbuild and the `crom` command, and brings crom_ada_add_executable()
include(cmake/crom_ada-extras.cmake)
find_program(GPRINSTALL_EXECUTABLE gprinstall)

# Ada is optional: the rest of the workspace builds without it.
set(skip "")
if(DEFINED ENV{CONDA_BUILD})
  # No Ada compiler there, and one from the system must not be mixed in.
  set(skip "Ada is not part of the conda packages of CROM")
elseif(NOT GPRBUILD_EXECUTABLE OR NOT GPRINSTALL_EXECUTABLE)
  set(skip "gprbuild was not found (on Ubuntu: sudo apt install gnat gprbuild)")
endif()
if(skip)
  if(DEFINED ENV{CROM_REQUIRE_ADA})
    message(FATAL_ERROR "crom_ada: CROM_REQUIRE_ADA is set, but ${skip}")
  endif()
  message(WARNING "crom_ada: CROM for Ada is not built: ${skip}")
  ament_package(CONFIG_EXTRAS cmake/crom_ada-extras.cmake)
  return()
endif()

get_filename_component(crom_prefix "${crom_DIR}/../../.." ABSOLUTE)
set(ada_build "${CMAKE_CURRENT_BINARY_DIR}/ada")
set(gpr_args -q -j0 "-XCROM_ADA_OUT=${ada_build}")

# gprbuild decides by itself what has to be compiled again
add_custom_target(crom_ada_library ALL
  COMMAND ${GPRBUILD_EXECUTABLE} ${gpr_args} -P ${CMAKE_CURRENT_SOURCE_DIR}/crom_ada.gpr
  COMMENT "gprbuild (CROM for Ada)"
  VERBATIM)

# Sources, library and crom_ada.gpr: include/crom_ada, lib/crom_ada and share/gpr
install(CODE "
  execute_process(
    COMMAND ${GPRINSTALL_EXECUTABLE} -q -p -f \"-XCROM_ADA_OUT=${ada_build}\"
      -P \"${CMAKE_CURRENT_SOURCE_DIR}/crom_ada.gpr\" \"--prefix=\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}\"
    RESULT_VARIABLE result)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR \"gprinstall failed\")
  endif()")

set(AMENT_CMAKE_ENVIRONMENT_HOOKS_DESC_crom_ada "prepend-non-duplicate;GPR_PROJECT_PATH;share/gpr")
ament_environment_hooks(env-hooks/crom_ada.sh.in)

if(BUILD_TESTING)
  if(NOT CROM_EXECUTABLE)
    message(FATAL_ERROR "the crom command was not found: it generates the message packages of the tests")
  endif()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)

  # Every installed interface, generated and compiled, against messages serialized by ROS 2.
  set(generated "${CMAKE_CURRENT_BINARY_DIR}/crom_generated/all")
  set(dispatch "${CMAKE_CURRENT_BINARY_DIR}/crom_generated/dispatch")
  file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/crom_generated")
  add_custom_target(crom_ada_tests ALL
    COMMAND ${CROM_EXECUTABLE} generate ada --all --out ${generated}
      > ${CMAKE_CURRENT_BINARY_DIR}/crom_generated/generated.txt 2> ${CMAKE_CURRENT_BINARY_DIR}/crom_generated/skipped.txt
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/make_dispatch.py
      ${CMAKE_CURRENT_BINARY_DIR}/crom_generated/generated.txt ${dispatch}
    COMMAND ${GPRBUILD_EXECUTABLE} ${gpr_args} "-XCROM_ADA_GENERATED=${generated}" "-XCROM_ADA_DISPATCH=${dispatch}"
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/tests.gpr -largs "-L${crom_prefix}/lib"
    COMMENT "gprbuild (tests of CROM for Ada)"
    VERBATIM)
  add_dependencies(crom_ada_tests crom_ada_library)

  get_filename_component(fixtures "${crom_DIR}/../test/cdr_fixtures.txt" ABSOLUTE)
  ament_add_test(test_fixtures
    COMMAND ${ada_build}/test/test_fixtures ${fixtures}
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 300
    APPEND_LIBRARY_DIRS "${crom_prefix}/lib")
  get_filename_component(layout "${crom_DIR}/../test/abi_layout.txt" ABSOLUTE)
  get_filename_component(tf2_fixtures "${crom_DIR}/../test/tf2_parity.txt" ABSOLUTE)
  ament_add_test(test_api
    COMMAND ${ada_build}/test/test_api ${layout} ${tf2_fixtures}
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 300
    APPEND_LIBRARY_DIRS "${crom_prefix}/lib")
endif()

ament_package(CONFIG_EXTRAS cmake/crom_ada-extras.cmake)

cmake_minimum_required(VERSION 3.16)
project(crom_matrix CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# The matrix of D-173 (design 16.22): one table of features and execution models
# (matrix.yaml), a program per language that runs any cell of it, and a test per language
# that runs every cell with a peer. Nothing of it is installed: it is a test of CROM.
if(BUILD_TESTING)
  find_package(crom REQUIRED)
  find_package(crom_cpp REQUIRED)
  find_package(crom_std_msgs REQUIRED)
  find_package(crom_example_interfaces REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  # What each language dispatches on, generated from the table: a feature or a model it does
  # not have does not build.
  set(generated "${CMAKE_CURRENT_BINARY_DIR}/generated")
  set(generate "${CMAKE_CURRENT_SOURCE_DIR}/generate.py")
  set(table "${CMAKE_CURRENT_SOURCE_DIR}/matrix.yaml")
  add_custom_command(OUTPUT "${generated}/matrix_table.hpp"
    COMMAND ${Python3_EXECUTABLE} ${generate} cpp "${generated}/matrix_table.hpp"
    DEPENDS ${generate} ${table} VERBATIM)
  add_custom_command(OUTPUT "${generated}/matrix_table.py"
    COMMAND ${Python3_EXECUTABLE} ${generate} python "${generated}/matrix_table.py"
    DEPENDS ${generate} ${table} VERBATIM)
  add_custom_target(crom_matrix_python ALL DEPENDS "${generated}/matrix_table.py")

  add_executable(matrix_cpp cells/cpp/matrix_cell.cpp "${generated}/matrix_table.hpp")
  target_include_directories(matrix_cpp PRIVATE "${generated}")
  target_link_libraries(matrix_cpp crom::crom crom::std_msgs crom::example_interfaces)

  # Rust: a crate of its own against the installed CROM crates, as a user's package is.
  add_custom_command(OUTPUT "${generated}/matrix_table.rs"
    COMMAND ${Python3_EXECUTABLE} ${generate} rust "${generated}/matrix_table.rs"
    DEPENDS ${generate} ${table} VERBATIM)
  crom_cargo_args(MATRIX_CARGO_ARGS)
  set(matrix_cargo "${CMAKE_CURRENT_BINARY_DIR}/cargo")
  crom_cargo_output(MATRIX_CARGO_OUT "${matrix_cargo}")
  add_custom_target(matrix_rust ALL
    COMMAND ${CMAKE_COMMAND} -E env "MATRIX_GENERATED=${generated}"
      ${CARGO_EXECUTABLE} build --quiet --release --bins ${MATRIX_CARGO_ARGS} --target-dir ${matrix_cargo}
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    DEPENDS "${generated}/matrix_table.rs"
    COMMENT "cargo build (the matrix in Rust)"
    VERBATIM)

  get_filename_component(crom_prefix "${crom_DIR}/../../.." ABSOLUTE)
  set(matrix_env "MATRIX_DIR=${CMAKE_CURRENT_SOURCE_DIR}" "MATRIX_CROMD=${crom_prefix}/lib/crom/cromd"
    "MATRIX_GENERATED=${generated}")

  # One test per language, each running its cells several at a time (MATRIX_JOBS).
  ament_add_pytest_test(matrix_cpp test/test_matrix.py TIMEOUT 900
    ENV ${matrix_env} "MATRIX_LANGUAGE=cpp" "MATRIX_PROGRAM=$<TARGET_FILE:matrix_cpp>"
    "MATRIX_SUMMARY=${CMAKE_CURRENT_BINARY_DIR}/matrix_cpp.txt")
  ament_add_pytest_test(matrix_rust test/test_matrix.py TIMEOUT 900
    ENV ${matrix_env} "MATRIX_LANGUAGE=rust" "MATRIX_PROGRAM=${MATRIX_CARGO_OUT}/matrix_rust"
    "MATRIX_SUMMARY=${CMAKE_CURRENT_BINARY_DIR}/matrix_rust.txt")
  # TypeScript, where it is built (it is optional, as Ada): checked against its table when it runs.
  find_package(crom_ts QUIET)
  if(crom_ts_AVAILABLE)
    add_custom_command(OUTPUT "${generated}/matrix_table.ts"
      COMMAND ${Python3_EXECUTABLE} ${generate} typescript "${generated}/matrix_table.ts"
      DEPENDS ${generate} ${table} VERBATIM)
    add_custom_target(crom_matrix_typescript_table ALL DEPENDS "${generated}/matrix_table.ts")
    crom_ts_add_program(matrix_ts cells/typescript/matrix_cell.ts
      TYPES std_msgs/msg/String example_interfaces/srv/AddTwoInts example_interfaces/action/Fibonacci)
    ament_add_pytest_test(matrix_typescript test/test_matrix.py TIMEOUT 900
      ENV ${matrix_env} "MATRIX_LANGUAGE=typescript" "MATRIX_PROGRAM=${matrix_ts_PROGRAM}"
      "MATRIX_SUMMARY=${CMAKE_CURRENT_BINARY_DIR}/matrix_typescript.txt")
  endif()
  # Ada, where there is a compiler for it.
  find_package(crom_ada QUIET)
  if(crom_ada_AVAILABLE)
    add_custom_command(OUTPUT "${generated}/matrix_table.ads"
      COMMAND ${Python3_EXECUTABLE} ${generate} ada "${generated}/matrix_table.ads"
      DEPENDS ${generate} ${table} VERBATIM)
    add_custom_target(matrix_ada_table DEPENDS "${generated}/matrix_table.ads")
    crom_ada_add_executable(matrix_ada cells/ada/matrix_cell.adb SOURCE_DIRS "${generated}"
      TYPES std_msgs/msg/String
      example_interfaces/srv/AddTwoInts_Request example_interfaces/srv/AddTwoInts_Response
      example_interfaces/action/Fibonacci_Goal example_interfaces/action/Fibonacci_Result
      example_interfaces/action/Fibonacci_Feedback)
    add_dependencies(matrix_ada matrix_ada_table)
    ament_add_pytest_test(matrix_ada test/test_matrix.py TIMEOUT 900
      ENV ${matrix_env} "MATRIX_LANGUAGE=ada" "MATRIX_PROGRAM=${matrix_ada_PROGRAM}"
      "MATRIX_SUMMARY=${CMAKE_CURRENT_BINARY_DIR}/matrix_ada.txt")
  endif()
  ament_add_pytest_test(matrix_python test/test_matrix.py TIMEOUT 900
    ENV ${matrix_env} "MATRIX_LANGUAGE=python"
    "MATRIX_PROGRAM=${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/cells/python/matrix_cell.py"
    "MATRIX_SUMMARY=${CMAKE_CURRENT_BINARY_DIR}/matrix_python.txt")
endif()

ament_package()

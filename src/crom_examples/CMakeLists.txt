cmake_minimum_required(VERSION 3.16)
project(crom_examples NONE)

find_package(ament_cmake REQUIRED)
# Brings CARGO_EXECUTABLE and crom_cargo_args(): cargo against the installed CROM crates
find_package(crom REQUIRED)

crom_cargo_args(CROM_EXAMPLES_CARGO_ARGS)
set(CROM_EXAMPLES_TARGET_DIR "${CMAKE_CURRENT_BINARY_DIR}/cargo")

add_custom_target(crom_examples_cargo_build ALL
  COMMAND ${CARGO_EXECUTABLE} build --quiet --release --bins ${CROM_EXAMPLES_CARGO_ARGS}
    --target-dir ${CROM_EXAMPLES_TARGET_DIR}
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build (CROM examples)"
  VERBATIM
)

# `ros2 run crom_examples talker`, `ros2 run crom_examples listener`
install(PROGRAMS
  ${CROM_EXAMPLES_TARGET_DIR}/release/talker
  ${CROM_EXAMPLES_TARGET_DIR}/release/listener
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

cmake_minimum_required(VERSION 3.16)
# C is needed by the crom-zenoh build script (shim over libzenohc)
project(crom C)

find_package(ament_cmake REQUIRED)
find_program(CARGO_EXECUTABLE cargo REQUIRED)

# The buildfarm has no network: versions are pinned by Cargo.lock and third-party
# crates are read from vendor/ (refresh it with `cargo vendor`). Override
# CROM_CARGO_ARGS for development against crates.io.
# Not a cache variable: a stale build directory must not keep old flags.
if(NOT DEFINED CROM_CARGO_ARGS)
  set(CROM_CARGO_ARGS
    "--locked"
    "--offline"
    "--config" "source.crates-io.replace-with=\"crom-vendor\""
    "--config" "source.crom-vendor.directory=\"${CMAKE_CURRENT_SOURCE_DIR}/vendor\"")
endif()
set(CROM_CARGO_TARGET_DIR "${CMAKE_CURRENT_BINARY_DIR}/cargo")

# Tells the crom-zenoh build script where libzenohc is and which compiler to use.
# zenoh-c's own CMake package (installed by zenoh_cpp_vendor) says where it is,
# whatever the layout of the distribution.
# In conda (RoboStack) zenohc is in the prefix, and zenoh_cpp_vendor asks for zenohcxx,
# which is not there: zenohc first. With apt packages zenohc lives in
# opt/zenoh_cpp_vendor, which zenoh_cpp_vendor adds to the search.
find_package(zenohc QUIET)
if(NOT zenohc_FOUND)
  find_package(zenoh_cpp_vendor REQUIRED)
  find_package(zenohc REQUIRED)
endif()
get_target_property(CROM_ZENOHC_LIBRARY zenohc::shared IMPORTED_LOCATION)
get_filename_component(CROM_ZENOHC_LIBDIR "${CROM_ZENOHC_LIBRARY}" DIRECTORY)
get_filename_component(CROM_ZENOHC_PREFIX "${CROM_ZENOHC_LIBDIR}" DIRECTORY)
# A compiler without an unprefixed `ar` next to it (conda's `cc`) still has its gcc-ar.
set(CROM_AR "${CMAKE_AR}")
if(NOT CROM_AR AND CMAKE_C_COMPILER_AR)
  set(CROM_AR "${CMAKE_C_COMPILER_AR}")
endif()
set(CROM_CARGO_ENV
  ${CMAKE_COMMAND} -E env
  "CROM_ZENOHC_PREFIX=${CROM_ZENOHC_PREFIX}"
  "CC=${CMAKE_C_COMPILER}"
  "AR=${CROM_AR}"
)

add_custom_target(crom_cargo_build ALL
  COMMAND ${CROM_CARGO_ENV} ${CARGO_EXECUTABLE} build --quiet --release --workspace --bins --lib ${CROM_CARGO_ARGS}
    --target-dir ${CROM_CARGO_TARGET_DIR}
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build (CROM workspace)"
  VERBATIM
)

# The `crom` command, on the PATH
install(PROGRAMS ${CROM_CARGO_TARGET_DIR}/release/crom DESTINATION bin)

# `ros2 run crom cromd`
install(PROGRAMS ${CROM_CARGO_TARGET_DIR}/release/cromd DESTINATION lib/${PROJECT_NAME})

# The C interface, which the C++ and Python APIs are built on: libcrom_c.so.0 and crom/crom.h
install(FILES ${CROM_CARGO_TARGET_DIR}/release/libcrom_c.so DESTINATION lib RENAME libcrom_c.so.0)
install(CODE "execute_process(COMMAND \${CMAKE_COMMAND} -E create_symlink libcrom_c.so.0
  \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/lib/libcrom_c.so\")")
install(DIRECTORY crates/crom-sys/include/ DESTINATION include)
ament_export_include_directories(include)
ament_export_libraries(crom_c)
set(AMENT_CMAKE_ENVIRONMENT_HOOKS_DESC_crom_library_path "prepend-non-duplicate;LIBRARY_PATH;lib")
ament_environment_hooks(env-hooks/crom_library_path.sh.in)

# Messages serialized by ROS 2 itself, for the tests of the language APIs
install(FILES crates/crom-idl/tests/data/cdr_fixtures.txt DESTINATION share/${PROJECT_NAME}/test)

# The sources of the crates, for other packages with Rust code (see cmake/crom-extras.cmake)
install(FILES Cargo.toml Cargo.lock DESTINATION share/${PROJECT_NAME}/cargo)
# Without the tests of the crates and their data, which a dependent build never reads
install(DIRECTORY crates DESTINATION share/${PROJECT_NAME}/cargo PATTERN "tests" EXCLUDE)
install(DIRECTORY vendor DESTINATION share/${PROJECT_NAME}/cargo)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(crom_cargo_test
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND ${CROM_CARGO_ENV} ${CARGO_EXECUTABLE} test --no-fail-fast --release --workspace ${CROM_CARGO_ARGS}
      --target-dir ${CROM_CARGO_TARGET_DIR}
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 900
  )
endif()

ament_package(CONFIG_EXTRAS cmake/crom-extras.cmake)

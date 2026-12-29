cmake_minimum_required(VERSION 3.16)
# C is needed by the crom-zenoh build script (shim over libzenohc)
project(crom C)

find_package(ament_cmake REQUIRED)
# The cargo of the machine that builds: in a conda build for another platform the one of
# the build environment ($BUILD_PREFIX), not the one of the target, which cannot run here.
if(DEFINED ENV{BUILD_PREFIX} AND EXISTS "$ENV{BUILD_PREFIX}/bin/cargo")
  set(CARGO_EXECUTABLE "$ENV{BUILD_PREFIX}/bin/cargo" CACHE FILEPATH "cargo of the machine that builds" FORCE)
endif()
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

# Cross compiling (a robot of another platform): cargo builds for the target of the other
# platform, links with its compiler, and the build scripts with the one of this machine.
set(CROM_CARGO_OUT "${CROM_CARGO_TARGET_DIR}/release")
set(CROM_CARGO_TARGET_ARGS "")
if(CMAKE_CROSSCOMPILING)
  function(crom_rust_triple processor out)
    if(processor MATCHES "^(aarch64|arm64|ARM64)$")
      set(${out} "aarch64-unknown-linux-gnu" PARENT_SCOPE)
    elseif(processor MATCHES "^(x86_64|AMD64|amd64)$")
      set(${out} "x86_64-unknown-linux-gnu" PARENT_SCOPE)
    else()
      message(FATAL_ERROR "crom: no Rust target for a ${processor} machine")
    endif()
  endfunction()
  function(crom_linker_variable triple out)
    string(TOUPPER "${triple}" t)
    string(REPLACE "-" "_" t "${t}")
    set(${out} "CARGO_TARGET_${t}_LINKER" PARENT_SCOPE)
  endfunction()
  crom_rust_triple("${CMAKE_SYSTEM_PROCESSOR}" CROM_RUST_TARGET)
  crom_linker_variable("${CROM_RUST_TARGET}" target_linker)
  list(APPEND CROM_CARGO_ENV "${target_linker}=${CMAKE_C_COMPILER}")
  if(DEFINED ENV{CC_FOR_BUILD})
    crom_rust_triple("${CMAKE_HOST_SYSTEM_PROCESSOR}" host_triple)
    crom_linker_variable("${host_triple}" host_linker)
    list(APPEND CROM_CARGO_ENV "${host_linker}=$ENV{CC_FOR_BUILD}")
  endif()
  set(CROM_CARGO_TARGET_ARGS --target ${CROM_RUST_TARGET})
  set(CROM_CARGO_OUT "${CROM_CARGO_TARGET_DIR}/${CROM_RUST_TARGET}/release")
endif()

add_custom_target(crom_cargo_build ALL
  COMMAND ${CROM_CARGO_ENV} ${CARGO_EXECUTABLE} build --quiet --release --workspace --bins --lib ${CROM_CARGO_ARGS}
    ${CROM_CARGO_TARGET_ARGS} --target-dir ${CROM_CARGO_TARGET_DIR}
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build (CROM workspace)"
  VERBATIM
)

# The `crom` command, on the PATH
install(PROGRAMS ${CROM_CARGO_OUT}/crom DESTINATION bin)

# `ros2 run crom cromd`
install(PROGRAMS ${CROM_CARGO_OUT}/cromd DESTINATION lib/${PROJECT_NAME})

# The C interface, which the C++ and Python APIs are built on: libcrom_c.so.0 and crom/crom.h
install(FILES ${CROM_CARGO_OUT}/libcrom_c.so DESTINATION lib RENAME libcrom_c.so.0)
# The link that linkers look for, made here and installed as a file is: a link made at
# install time by a script is not seen by every packager (conda's is not).
# Here it leads to what cargo makes, so that it is no broken link for a symlink install.
file(CREATE_LINK "${CROM_CARGO_OUT}/libcrom_c.so" "${CMAKE_CURRENT_BINARY_DIR}/libcrom_c.so.0" SYMBOLIC)
file(CREATE_LINK libcrom_c.so.0 "${CMAKE_CURRENT_BINARY_DIR}/libcrom_c.so" SYMBOLIC)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/libcrom_c.so" DESTINATION lib)
install(DIRECTORY crates/crom-sys/include/ DESTINATION include)
# The allocations of C, C++ and Ada inside real-time steps, seen by the core (Aud-4):
# crom_watch_allocations(<target>) links it (cmake/crom-extras.cmake), or LD_PRELOAD.
add_library(crom_watch SHARED watch/crom_watch.c)
set_target_properties(crom_watch PROPERTIES C_STANDARD 11 C_VISIBILITY_PRESET default)
target_compile_options(crom_watch PRIVATE -Wall -Wextra -O2)
install(TARGETS crom_watch LIBRARY DESTINATION lib)
ament_export_include_directories(include)
ament_export_libraries(crom_c)
set(AMENT_CMAKE_ENVIRONMENT_HOOKS_DESC_crom_library_path "prepend-non-duplicate;LIBRARY_PATH;lib")
ament_environment_hooks(env-hooks/crom_library_path.sh.in)
# Completion of the crom command: the setup of the workspace loads it in bash and zsh.
ament_environment_hooks(crates/crom-cli/completion/crom.bash crates/crom-cli/completion/crom.zsh)
install(FILES crates/crom-cli/completion/crom.fish DESTINATION share/fish/vendor_completions.d)

# Messages serialized by ROS 2 itself, for the tests of the language APIs
install(FILES crates/crom-idl/tests/data/cdr_fixtures.txt crates/crom-idl/tests/data/cdr_fixture_hashes.txt
  crates/crom-idl/tests/data/text_cases.txt
  DESTINATION share/${PROJECT_NAME}/test)
# What tf2 answers, for the bindings to check their TF against (tools/tf2_fixtures.py)
install(FILES crates/crom/tests/fixtures/tf2_parity.txt DESTINATION share/${PROJECT_NAME}/test)
# The layout of the C interface, for the bindings to compare theirs with (D-118)
install(FILES crates/crom-sys/abi/layout.txt DESTINATION share/${PROJECT_NAME}/test RENAME abi_layout.txt)

# The sources of the crates, for other packages with Rust code (see cmake/crom-extras.cmake)
install(FILES Cargo.toml Cargo.lock DESTINATION share/${PROJECT_NAME}/cargo)
# Without the tests of the crates and their data, which a dependent build never reads
install(DIRECTORY crates DESTINATION share/${PROJECT_NAME}/cargo PATTERN "tests" EXCLUDE)
install(DIRECTORY vendor DESTINATION share/${PROJECT_NAME}/cargo)

if(BUILD_TESTING)
  # The tests are compiled with the build, as CMake builds a package's tests: the test step only
  # runs them (compiling them there took most of its 900 s on a machine of the CI).
  add_custom_target(crom_cargo_tests ALL
    COMMAND ${CROM_CARGO_ENV} ${CARGO_EXECUTABLE} test --quiet --no-run --release --workspace --exclude crom-stress
      ${CROM_CARGO_ARGS} --target-dir ${CROM_CARGO_TARGET_DIR}
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    COMMENT "cargo test --no-run (CROM workspace)"
    VERBATIM
  )
  add_dependencies(crom_cargo_tests crom_cargo_build)
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(crom_cargo_test
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    # The stress bench (minutes of scenarios) runs on its own, as cargo test -p crom-stress.
    COMMAND ${CROM_CARGO_ENV} ${CARGO_EXECUTABLE} test --no-fail-fast --release --workspace --exclude crom-stress ${CROM_CARGO_ARGS}
      --target-dir ${CROM_CARGO_TARGET_DIR}
    # The C library this build made, for the C program test (not built again there).
    ENV CROM_C_LIBRARY_DIR=${CROM_CARGO_OUT}
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 900
  )
endif()

ament_package(CONFIG_EXTRAS cmake/crom-extras.cmake)

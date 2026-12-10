cmake_minimum_required(VERSION 3.16)
project(crom_guide_test)

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  # The first package of the guide, built in a workspace of its own and run, as written.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_first_package test/test_first_package.py
    ENV "CROM_GUIDE=${CMAKE_CURRENT_SOURCE_DIR}/../docs/getting-started.md"
    TIMEOUT 900)
endif()

ament_package()

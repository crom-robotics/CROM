cmake_minimum_required(VERSION 3.16)
project(crom_ext_example NONE)

find_package(ament_cmake REQUIRED)

# Installed as `crom-example` in lib/<package>/: `crom example` finds it there.
install(PROGRAMS crom_example.py DESTINATION lib/${PROJECT_NAME} RENAME crom-example)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_example test/test_example.py)
endif()

ament_package()

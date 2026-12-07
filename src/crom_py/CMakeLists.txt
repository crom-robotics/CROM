cmake_minimum_required(VERSION 3.16)
project(crom_py NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# The Python module is `crom`: `import crom`
ament_python_install_package(crom)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_messages test/test_messages.py TIMEOUT 300)
  ament_add_pytest_test(test_api test/test_api.py TIMEOUT 300)
endif()

ament_package()

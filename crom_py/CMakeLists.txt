cmake_minimum_required(VERSION 3.16)
project(crom_py NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# The Python module is `crom`: `import crom`
ament_python_install_package(crom)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # Messages serialized by ROS 2, installed by the crom package: told to the test
  # explicitly, so that it does not depend on how the environment is set up.
  find_package(crom REQUIRED)
  get_filename_component(fixtures "${crom_DIR}/../test/cdr_fixtures.txt" ABSOLUTE)
  ament_add_pytest_test(test_messages test/test_messages.py TIMEOUT 300
    ENV "CROM_FIXTURES=${fixtures}")
  get_filename_component(layout "${crom_DIR}/../test/abi_layout.txt" ABSOLUTE)
  ament_add_pytest_test(test_api test/test_api.py TIMEOUT 300
    ENV "CROM_ABI_LAYOUT_FILE=${layout}")
  ament_add_pytest_test(test_accepted test/test_accepted.py TIMEOUT 120)
  ament_add_pytest_test(test_losses test/test_losses.py TIMEOUT 120)
  ament_add_pytest_test(test_bounded test/test_bounded.py TIMEOUT 120)
  get_filename_component(tf2_fixtures "${crom_DIR}/../test/tf2_parity.txt" ABSOLUTE)
  ament_add_pytest_test(test_tf_parity test/test_tf_parity.py TIMEOUT 120
    ENV "CROM_TF2_FIXTURES=${tf2_fixtures}")
endif()

ament_package()

cmake_minimum_required(VERSION 3.16)
project(crom_idl NONE)

find_package(ament_cmake REQUIRED)

ament_export_dependencies(crom crom_cpp)
ament_package(CONFIG_EXTRAS cmake/crom_idl-extras.cmake)

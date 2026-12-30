# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.16)
project(crom_ros_interfaces NONE)

find_package(ament_cmake REQUIRED)
find_package(crom_idl REQUIRED)

# The CROM types of the usual packages of ROS 2 interfaces, each generated once, here (D-194).
# Each package after those its types contain.
crom_interface_package(builtin_interfaces)
crom_interface_package(unique_identifier_msgs)
crom_interface_package(service_msgs DEPENDS builtin_interfaces)
crom_interface_package(std_msgs DEPENDS builtin_interfaces)
crom_interface_package(geometry_msgs DEPENDS builtin_interfaces std_msgs)
crom_interface_package(rcl_interfaces DEPENDS builtin_interfaces service_msgs)
crom_interface_package(action_msgs DEPENDS builtin_interfaces service_msgs unique_identifier_msgs)
crom_interface_package(composition_interfaces DEPENDS builtin_interfaces rcl_interfaces service_msgs)
crom_interface_package(diagnostic_msgs DEPENDS builtin_interfaces service_msgs std_msgs)
crom_interface_package(example_interfaces DEPENDS builtin_interfaces service_msgs unique_identifier_msgs)
crom_interface_package(lifecycle_msgs DEPENDS builtin_interfaces service_msgs)
crom_interface_package(nav_msgs DEPENDS builtin_interfaces geometry_msgs service_msgs std_msgs)
crom_interface_package(rosgraph_msgs DEPENDS builtin_interfaces rcl_interfaces)
crom_interface_package(sensor_msgs DEPENDS builtin_interfaces geometry_msgs service_msgs std_msgs)
crom_interface_package(shape_msgs DEPENDS geometry_msgs)
crom_interface_package(statistics_msgs DEPENDS builtin_interfaces)
crom_interface_package(std_srvs DEPENDS builtin_interfaces service_msgs)
crom_interface_package(stereo_msgs DEPENDS builtin_interfaces sensor_msgs std_msgs)
crom_interface_package(tf2_msgs DEPENDS builtin_interfaces geometry_msgs service_msgs std_msgs unique_identifier_msgs)
crom_interface_package(trajectory_msgs DEPENDS builtin_interfaces geometry_msgs std_msgs)
crom_interface_package(type_description_interfaces DEPENDS builtin_interfaces service_msgs)
crom_interface_package(visualization_msgs DEPENDS builtin_interfaces geometry_msgs sensor_msgs service_msgs std_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_interface_packages test/test_interface_packages.py TIMEOUT 900)
endif()

ament_package()

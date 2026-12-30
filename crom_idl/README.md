# crom_idl

Generates the CROM types of a package of ROS 2 interfaces once, from its definitions, and
installs them for everybody else: the C++ headers and the Rust crate `crom_<package>` (Ada
and TypeScript generate theirs when a program is built, with `crom generate`). The package [`crom_ros_interfaces`](../crom_ros_interfaces) makes the
types of the usual ROS 2 interface packages with it; a package of interfaces of your own uses it
the same way:

```cmake
find_package(crom_idl REQUIRED)
crom_interface_package(${PROJECT_NAME} DEPENDS std_msgs geometry_msgs)
```

How a program uses the types is in [crom_ros_interfaces/README.md](../crom_ros_interfaces/README.md)
and in the API page of each language ([docs](../docs)).

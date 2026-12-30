# crom_cpp

The C++ API of CROM: header-only C++17 on the C interface of the core.

```cmake
find_package(crom_cpp REQUIRED)
find_package(crom_ros_interfaces REQUIRED)
target_link_libraries(my_node crom::crom crom::std_msgs)
crom_watch_allocations(my_node)   # optional: allocations in real-time steps are watched
```

```cpp
#include "crom/crom.hpp"
#include "crom/std_msgs/msg/string.hpp"
```

The reference is [docs/api-cpp.md](../docs/api-cpp.md).

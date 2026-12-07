# C++ API

The `crom_cpp` package: headers only, C++17. Every failure is a `crom::Error` with a
`status()` that says what kind it is.

## A talker and a listener

```cpp
#include "crom/crom.hpp"
#include "example_interfaces/String.hpp"

int main()
{
  crom::Component component("talker");
  auto chatter = component.connect_out<example_interfaces::String>("/chatter");
  crom::Rate rate(1.0);
  example_interfaces::String message;
  for (std::uint64_t count = 1;; ++count) {
    message.data = "Hello World: " + std::to_string(count);
    chatter.set(message);
    rate.sleep();
  }
}
```

```cpp
#include "crom/crom.hpp"
#include "example_interfaces/String.hpp"

int main()
{
  crom::Component component("listener");
  auto chatter = component.connect<example_interfaces::String>("/chatter");
  crom::Rate rate(100.0);
  while (true) {
    chatter.drain(
      [](const example_interfaces::String & message, const crom::SampleInfo &) {
        std::cout << "I heard: [" << message.data << "]" << std::endl;
      });
    rate.sleep();
  }
}
```

These are `talker_cpp` and `listener_cpp` in `crom_examples`. They talk to the Rust ones
and to ROS 2 nodes.

## Building

```cmake
find_package(crom_cpp REQUIRED)

add_executable(my_node src/my_node.cpp)
target_link_libraries(my_node crom_cpp::crom_cpp)
crom_generate_interfaces(my_node sensor_msgs/msg/LaserScan geometry_msgs/msg/Twist)
```

```xml
<depend>crom_cpp</depend>
<depend>sensor_msgs</depend>
<depend>geometry_msgs</depend>
```

## Messages

`crom_generate_interfaces(<target> <type>...)` generates one header per message type, and
per type it contains, from the installed ROS 2 definitions:

```cpp
#include "sensor_msgs/LaserScan.hpp"

sensor_msgs::LaserScan scan;          // a plain struct
scan.header.frame_id = "laser";       // std::string
scan.ranges.resize(360);              // std::vector<float>
```

| In the definition | In C++ |
|---|---|
| `float64 x` | `double x` |
| `string name` | `std::string name` |
| `float64[9] k` | `std::array<double, 9> k` |
| `float32[] ranges`, `int32[<=3] few` | `std::vector<float> ranges`, `std::vector<std::int32_t> few` |
| `geometry_msgs/Point p` | `geometry_msgs::Point p` |
| `uint8 KIND=1` | `static constexpr std::uint8_t KIND = 1` |
| a default value | the initial value of the field |

Each struct also has `TYPE`, `TYPE_HASH`, `==` and `!=`. A field whose name is a C++ keyword
gets a trailing underscore (`class_`). Bounds (`<=N`) are checked when a message is sent and
when it is received.

The types are `<package>::<Name>`, in `<package>/<Name>.hpp`. They are not the ones `rosidl`
generates (`<package>::msg::<Name>`), and both can be used in the same program. They are
the same messages on the wire. `wstring` fields are not supported yet.

## Components

```cpp
crom::Component component("planner");               // root namespace
crom::Component component("planner", "/robot1");
```

| | |
|---|---|
| `connect<T>(topic, options = {})` | open a topic for reading: an `In<T>` |
| `connect_out<T>(topic, options = {})` | open a topic for writing: an `Out<T>` |

`crom::Options`: `capacity` (largest message, 64 KiB by default;
`crom::Options::with_capacity(n)`), `max_readers` (8), and the QoS announced to ROS 2.

## Inputs: `crom::In<T>`

| | |
|---|---|
| `get()` | pointer to the latest value, or `nullptr` if nothing was ever written; valid until the next call |
| `updated()` | whether a value newer than the last one read is available |
| `wait(timeout)` | sleep until there is one; not for a thread that must not block |
| `get_fresh(max_age)` | the value only if it is at most that old |
| `drain(f)` | call `f(const T &, const crom::SampleInfo &)` with the new value of every writer, oldest first |
| `info()` | sequence number, source timestamp and writer of the value last read |
| `has_writer()`, `writers()` | whether the topic has live writers, and how many |
| `remap(topic)`, `remap_when_ready(topic, timeout)` | point the input at another topic |

```cpp
if (const auto * scan = laser.get()) {
  use(*scan);
}
```

## Outputs: `crom::Out<T>`

| | |
|---|---|
| `set(value)` | publish; returns the sequence number. Encoded straight into shared memory |
| `capacity()` | largest message it accepts |
| `remap(topic)` | move the output to another topic |

A message larger than the capacity throws `crom::Error` with `Status::TooLarge`, and
nothing is published.

## Threads and lifetime

An object is used by one thread at a time; different objects (even of the same topic) may
be used from different threads. Inputs and outputs can be moved, and keep working after
their `Component` is destroyed.

## `crom::Rate`

`crom::Rate rate(100.0)` (hertz) or `crom::Rate rate(10ms)`. `sleep()` waits until the next
tick without drift; `missed()` counts the ticks it could not keep.

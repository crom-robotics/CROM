# Rust API

The `crom` crate. Everything returns `Result<_, crom::Error>`.

## A talker and a listener

```rust
use crom::msg::ExampleString;
use crom::{Component, Rate};

fn main() -> Result<(), crom::Error> {
    let mut component = Component::new("talker")?;
    let mut chatter = component.connect_out::<ExampleString>("/chatter")?;
    let mut rate = Rate::new(1.0);
    let mut count = 0u64;
    loop {
        count += 1;
        chatter.set(&ExampleString::new(format!("Hello World: {count}")))?;
        rate.sleep();
    }
}
```

```rust
use crom::msg::ExampleString;
use crom::{Component, Rate};

fn main() -> Result<(), crom::Error> {
    let mut component = Component::new("listener")?;
    let mut chatter = component.connect::<ExampleString>("/chatter")?;
    let mut rate = Rate::new(100.0);
    loop {
        chatter.drain(|message, _| println!("I heard: [{}]", message.data))?;
        rate.sleep();
    }
}
```

## Components

```rust
let mut c = Component::new("planner")?;                       // root namespace, domain from the environment
let mut c = Component::builder("planner").namespace("/robot1").build()?;
```

| Method | |
|---|---|
| `connect::<T>(name)` / `connect_with(name, options)` | open a topic for reading |
| `connect_out::<T>(name)` / `connect_out_with(name, options)` | open a topic for writing |
| `connect_dyn`, `connect_out_dyn` | the same with the type given by name; values are `crom::Value` |
| `connect_bytes`, `connect_out_bytes` | the same with encoded messages (CDR) |
| `resolve(name)` | the full name a topic name resolves to |

`Options`: `capacity` (largest message, 64 KiB by default), `max_readers` (8), and the
QoS announced to ROS 2 (`depth`, `reliable`, `transient_local`).

A topic does not need to exist to connect to it: an input returns `None` until someone
writes it.

## Inputs: `In<T>`

| Method | |
|---|---|
| `get()` | the latest value, or `None` if nothing was ever written |
| `updated()` | whether a value newer than the last one read is available |
| `wait(timeout)` | sleep until there is one; not for a thread that must not block |
| `get_fresh(max_age)` | the value only if it is at most that old |
| `view()` | the value in place, borrowed from shared memory (types that support it) |
| `drain(f)` | call `f` with the new value of every writer, oldest first |
| `info()` | sequence number, source timestamp and writer of the value last read |
| `has_writer()`, `writers()` | whether the topic has live writers, and how many |
| `remap(name)`, `remap_when_ready(name, timeout)` | point the input at another topic |

A value stays available after its writer is gone; `has_writer()` and `get_fresh()` tell
the difference.

## Outputs: `Out<T>`

| Method | |
|---|---|
| `set(&value)` | publish; returns the sequence number |
| `capacity()` | largest message it accepts |
| `remap(name)` | move the output to another topic |

A message larger than the capacity is refused with `Error::TooLarge`, and nothing is published.

## Messages

`crom::msg` has a few common types written by hand (`ExampleString`, `StdString`,
`sensor::Image`, `sensor::PointCloud2`). For any other ROS 2 message, generate the code
from its `.msg` definition in a build script:

```rust
// build.rs
fn main() {
    crom_idl::rust::generate_to_out_dir(&["geometry_msgs/msg/Twist", "sensor_msgs/msg/LaserScan"]).unwrap();
}
```

```rust
// in the crate
include!(concat!(env!("OUT_DIR"), "/crom_messages.rs"));
```

The generated types implement `crom::Message`, carry the constants and defaults of the
definition, and are the same messages ROS 2 nodes exchange.

## Timing

`Rate::new(hz)` keeps a period without drift (`sleep()` waits until the next tick, not
"what is left"); `missed()` counts the ticks it could not keep.

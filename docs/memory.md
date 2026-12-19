# Memory of a topic

Every topic a component writes lives in shared memory. Each topic takes only the memory it needs. You never have to size it, unless you want a guarantee for real time.

## Elastic: the default

- **Its size comes from the type.** A type with a largest message has exactly that room. Such a type has no unbounded strings or sequences, for example `geometry_msgs/msg/Twist`. Such a topic never grows, and it never wastes room.
- **Other types start small and grow.** A type without a largest message starts with 4 KiB, for example `sensor_msgs/msg/LaserScan`. If a message does not fit, the writer makes the topic large enough for it, to the next power of two. The message is published, numbered after the last one, and readers get it like any other.
- **Readers are not tied to buffers.** A topic admits 64 readers by default (`max_readers`). If readers hold every buffer, the writer adds buffers instead of waiting.

A declared `capacity` is where an elastic topic starts. A topic never grows past the largest message its type allows: a larger message is not a message of the type. It is refused as too large.

Growing a topic means the writer opens a new writer of the same topic and closes the old one. Readers find it like any writer that arrives, and they lose nothing. Messages kept for readers that drain (`history`) belong to the old writer. A reader that connects after the growth finds the history of the new writer only.

## Fixed: for real time

Growing reserves memory and makes system calls, which real time must not do while it runs. Declare a topic fixed (`fixed`, or `Options::fixed()` / `as_fixed()`) and it changes:

- all its memory is reserved when it is created, and it is never made again;
- a message that does not fit is an error that gives both sizes, and nothing is published;
- it needs a known size: from the type, or a declared `capacity`. Without one, connecting is refused, and the error says what to declare.

A cycle declared real-time makes the topics it writes fixed by itself, before it starts:
at the largest message of the type, or the capacity declared. Its inputs look for new
writers only between cycles. `crom check` warns when a component with a real-time cycle
reads a topic written with memory that grows: when it grows, the real-time cycle sees it
one cycle later.

In a fixed topic neither side ever waits. The writer always finds a free buffer. A reader takes the latest message in at most two tries: if the writer publishes twice while it tries, the writer has already set a message aside for it. So a reader may hold two buffers for an instant, and a fixed topic keeps two buffers for each reader that may read at the same time (`wait_free_readers`, 8 by default when fixed), and two more for the writer: `2 × wait_free_readers + 2`. With 8 readers that is 18 buffers. A camera image of 6 MB with 4 readers takes 60 MB. The help also takes 16 bytes per reader the topic admits.

Any other topic keeps one buffer for each of those readers, and two more: `wait_free_readers + 2`. Its readers try again for as long as the writer keeps publishing in between. `crom ps` shows how often that happened (`RETRY`).

## What comes from outside

`cromd` writes what arrives from other machines into topics of the same kind. If a message from outside does not fit, the topic grows. Nothing is dropped for its size, up to the largest message its type allows. For a type without a largest message, the limit is 64 MiB, so the network cannot make a topic grow without end. What goes past the limit is counted as dropped.

## What CROM itself takes

Besides what its topics declare, a component costs about 30 KiB of memory of its own (its
records, its ports, what it keeps of its writers), measured with an input and an output each,
once the first component of the process made what a process makes once. The daemon at rest
takes about 1.2 MiB of its own (heap and stacks). What `ps` shows as resident (about 14 MiB)
is mostly the code of `libzenohc` and of the C library: shared with every process that maps
it, dropped when memory is short, and counted more or less depending on what else runs (its
proportional share, PSS, is about 7.5 MiB on a laptop and 12.8 MiB in a container where
nothing else maps it). The CI checks both on every change: less than 1 MiB per component, and
less than 10 MiB of its own for the daemon.

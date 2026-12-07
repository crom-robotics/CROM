# Getting started

This guide takes you from a clone to a CROM talker and listener that also talk to ROS 2
nodes, and shows the tools to look at the running system.

## Requirements

- Linux.
- [Pixi](https://pixi.sh). It brings everything else: ROS 2 Rolling (from RoboStack), the
  Rust toolchain and the Zenoh libraries.

## Build

```bash
git clone https://github.com/fmrico/CROM.git
cd CROM
pixi run test          # optional: builds the core and runs its test suite
pixi shell -e pkg      # a shell with ROS 2 Rolling and the CROM packages installed
```

The first `pixi shell -e pkg` builds and installs the packages (`crom`,
`crom_cpp`, `crom_py`, `crom_examples`, `crom_bench`). Open that shell in every terminal you use below.

> Building in a regular ROS 2 Rolling workspace also works: clone into `src/` and run
> `colcon build`. You need `cargo` and `rmw_zenoh_cpp` installed.

## 1. Two CROM components

```bash
ros2 run crom_examples talker
```
```bash
ros2 run crom_examples listener
```

The listener prints what the talker publishes, through shared memory. `talker_cpp`, `listener_cpp`, `talker_py` and
`listener_py` are the same programs in C++ and Python (and `talker_ada` and `listener_ada` in Ada, where the workspace was built with an Ada compiler), and any of them talks to any other. The first component of a domain also starts `cromd`, the CROM daemon, if it is not
running. It is what makes the components visible to ROS 2 and cleans up after the ones that
die. It leaves by itself when the domain has had no components for a while.

## 2. Join the ROS 2 graph

CROM talks to ROS 2 nodes that use `rmw_zenoh`. Start the Zenoh router ROS 2 uses:

```bash
ros2 run rmw_zenoh_cpp rmw_zenohd
```

That is all: `cromd` is already running, and it connects to the router as soon as it is there.

Now the CROM components are ROS 2 nodes for every tool:

```bash
ros2 node list
ros2 topic list -t
ros2 topic info /chatter -v
ros2 topic echo /chatter
```

## 3. Mix CROM and ROS 2

With the CROM talker still running, start a ROS 2 listener; it hears it:

```bash
ros2 run demo_nodes_cpp listener
```

And the other way around: a ROS 2 talker is heard by the CROM listener. If the CROM talker
is still running, `/chatter` now has two writers, and both listeners hear both.

```bash
ros2 run demo_nodes_cpp talker
```

## 4. Look at the system

```bash
crom ps              # components and nodes: where they run, state, inputs and outputs
crom top             # live view of the topics: writers, readers, rate, age, size, lag
crom graph           # who is really connected to whom, and through what
crom why /chatter    # what is going on with a topic
crom topic echo /chatter
crom topic hz /chatter
```

`ps`, `top`, `graph` and `why` read the shared memory of the machine: they do not subscribe
to anything, so looking does not change what you look at. See [the `crom` command](cli.md).

## 5. Break things

- Kill the CROM talker with `kill -9` and run `crom ps` and `ros2 node list`: it is gone
  from both within a fraction of a second, and the listeners keep running.
- Kill `cromd`: the CROM components keep talking to each other; `crom ps` tells you that
  ROS 2 no longer sees them. Start it again (`ros2 run crom cromd`) and they are back on
  the graph.

## Notes

- Everything uses domain 0 unless `ROS_DOMAIN_ID` says otherwise; set it the same in every
  terminal.
- `cromd` looks for the router at `tcp/localhost:7447`; `CROM_ZENOH_ROUTER` changes it.
- The shared memory of a domain lives in `/dev/shm/crom-<uid>-<domain>`, private to your
  user; `CROM_SHM_DIR` changes it.
- `CROM_AUTOSTART=0` stops components from starting `cromd`: run it yourself, for example
  as a service. A `cromd` you start does not leave by itself, and there is never more than
  one per domain.

Next: [how it behaves](features.md), and how to [write a component](api-rust.md).

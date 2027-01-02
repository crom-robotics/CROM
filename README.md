<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="media/crom_logo_dark.png">
    <img src="media/crom_logo.png" alt="CROM - Critical Robotics Open Middleware" width="640">
  </picture>
</p>

<p align="center">
  <a href="https://github.com/crom-robotics/CROM/actions/workflows/ci.yml"><img src="https://github.com/crom-robotics/CROM/actions/workflows/ci.yml/badge.svg?branch=main" alt="CI"></a>
  <a href="https://github.com/crom-robotics/CROM/actions/workflows/rolling.yml"><img src="https://github.com/crom-robotics/CROM/actions/workflows/rolling.yml/badge.svg?branch=main" alt="Rolling"></a>
  <a href="https://github.com/crom-robotics/CROM/actions/workflows/lyrical.yml"><img src="https://github.com/crom-robotics/CROM/actions/workflows/lyrical.yml/badge.svg?branch=main" alt="Lyrical"></a>
  <a href="https://github.com/crom-robotics/CROM/actions/workflows/jazzy.yml"><img src="https://github.com/crom-robotics/CROM/actions/workflows/jazzy.yml/badge.svg?branch=main" alt="Jazzy"></a>
</p>

<hr>

<p align="center">
  <a href="https://codecov.io/gh/crom-robotics/CROM"><img src="https://codecov.io/gh/crom-robotics/CROM/branch/main/graph/badge.svg" alt="Coverage"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-Apache--2.0-blue.svg" alt="License: Apache-2.0"></a>
  <img src="https://img.shields.io/badge/status-early%20development-orange.svg" alt="Status: early development">
</p>
<p align="center">
  <img src="https://img.shields.io/badge/ROS%202-Rolling%20%7C%20Lyrical%20%7C%20Jazzy-22314E?logo=ros&logoColor=white" alt="ROS 2 Rolling, Lyrical and Jazzy">
  <img src="https://img.shields.io/badge/core-Rust-CE422B?logo=rust&logoColor=white" alt="Core written in Rust">
  <img src="https://img.shields.io/badge/rustc-1.75%2B-CE422B?logo=rust&logoColor=white" alt="Rust 1.75 or newer">
  <img src="https://img.shields.io/badge/transport-Zenoh-00A3E0" alt="Zenoh">
  <img src="https://img.shields.io/badge/wire-rmw__zenoh%20compatible-22314E" alt="rmw_zenoh compatible">
  <img src="https://img.shields.io/badge/platform-Linux-FCC624?logo=linux&logoColor=black" alt="Linux">
</p>
<p align="center">
  <img src="https://img.shields.io/badge/build-colcon%20%7C%20Pixi-FFD43B" alt="Builds with colcon and Pixi">
  <img src="https://img.shields.io/badge/packaging-Pixi%20%2B%20RoboStack-FFD43B" alt="Pixi and RoboStack">
  <img src="https://img.shields.io/badge/third--party%20crates-1%20(vendored)-success" alt="One vendored third-party crate">
  <img src="https://img.shields.io/badge/store-model%20checked%20with%20loom-8A2BE2" alt="Store model checked with loom">
  <img src="https://img.shields.io/badge/local%20transport-shared%20memory-2E8B57" alt="Shared memory between local components">
  <img src="https://img.shields.io/badge/large%20messages-zero--copy-2E8B57" alt="Zero-copy reads of large messages">
  <img src="https://img.shields.io/badge/API-Rust%20%7C%20C%2B%2B%20%7C%20Python%20%7C%20Ada%20%7C%20TypeScript%20%7C%20C-CE422B" alt="Rust, C++, Python, Ada, TypeScript and C APIs">
</p>
<p align="center">
  <a href="https://github.com/crom-robotics/CROM/commits/main"><img src="https://img.shields.io/github/last-commit/crom-robotics/CROM" alt="Last commit"></a>
  <a href="https://github.com/crom-robotics/CROM/issues"><img src="https://img.shields.io/github/issues/crom-robotics/CROM" alt="Issues"></a>
  <a href="https://github.com/crom-robotics/CROM/pulls"><img src="https://img.shields.io/github/issues-pr/crom-robotics/CROM" alt="Pull requests"></a>
  <img src="https://img.shields.io/github/languages/top/crom-robotics/CROM" alt="Top language">
  <img src="https://img.shields.io/github/languages/code-size/crom-robotics/CROM" alt="Code size">
  <a href="https://github.com/crom-robotics/CROM/stargazers"><img src="https://img.shields.io/github/stars/crom-robotics/CROM?style=flat" alt="Stars"></a>
</p>

# CROM

**CROM (Critical Robotics Open Middleware)** brings new capabilities to ROS 2 systems:
fast local communication through shared memory, a simple `get`/`set` programming model,
and tools that show what the system is really doing. CROM components are ordinary
citizens of the ROS 2 graph: they appear as nodes, their topics show up in
`ros2 topic list` and `ros2 topic echo`, and they exchange data with any ROS 2 node.

CROM is built for robots where timing, isolation and predictability matter, and it is meant
to grow next to the ROS 2 software you already have, not instead of it.

> [!NOTE]
> CROM is in its first steps. Interfaces will change, and it is not ready for production.

<img src="media/crom_mascot.png" alt="The CROM mascot" width="230" align="right">

## What it gives you today

- **Shared-memory topics.** Components on the same machine exchange data without it ever
  touching the network, and large messages (images, point clouds) can be read in place,
  without copies.
- **A small API.** A topic holds a value: `set` writes it, `get` reads the latest one.
  No callbacks, executors or queues to configure for the common case.
- **Rust, C++, Python, Ada and TypeScript**, with the same model in all of them, on one C
  interface; components written in different languages talk to each other.
- **Part of the ROS 2 graph.** The `cromd` daemon connects a CROM system with ROS 2 nodes
  running `rmw_zenoh`, in both directions, and announces every component as a node.
- **Several writers and readers per topic**, mixing CROM components and ROS 2 nodes.
- **Fault containment between processes.** Each writer owns its memory and readers map it
  read-only (sealed, on Linux 5.1 or newer); when a component crashes, the daemon cleans up
  after it and the rest keeps running. Processes still share the user, the kernel, memory
  and processors: see the [threat model](docs/threat-model.md).
- **Monitoring that does not disturb.** `crom ps`, `crom top`, `crom graph` and
  `crom why <topic>` read the state of the system straight from shared memory: rates, ages,
  real connections and how far behind each reader is, without subscribing to anything.
- **A console in a browser.** Crom Manager shows the graph, component health, resource
  usage and traces of a running robot, and an operator can remap ports, change parameters
  and modes, drive life-cycle transitions and deploy a release from it.
- **Remapping at run time.** Inputs and outputs can be pointed to another topic while the
  component runs.
- **Cycles with a contract.** A step runs at a fixed rate without drift, on a picture of its
  inputs that cannot change mid-step, never on data older than it said it accepts
  (`max_age`), with a deadline and a budget; messages can expire (`valid_for`) and be checked
  (`integrity`). A value is accepted whole or not at all: a message that cannot be read
  never brings back an expired one. A missed deadline, a stale input, a step that never
  ends, a daemon that is gone or an allocation in a real-time step is counted and said, with
  a declared reaction, and a message or an answer lost is never lost in silence.
- **Real time.** Priorities derived from deadlines, memory locked, cycles tied to a
  processor, a data path that allocates nothing and makes no system call in steady state
  (fixed topics; the exceptions are documented), and allocations of your own real-time steps
  watched.
- **Several activities in one program**, each at its rate in a thread CROM makes, sharing
  state without locks (`Shared`, `Mailbox`) or in place with priority inheritance
  (`Guarded`); several components in a declared order (a chain), in one process or
  across processes. A component that runs in one way says so in its constructor
  (`schedule`).
- **Everything a ROS 2 node offers**: services and actions without callbacks, parameters,
  the managed life cycle, TF, logging to `/rosout`, recordings in MCAP that `ros2 bag`
  reads, simulated time and repeatable replays in lockstep.
- **A system checked before it runs.** `crom check` asks every program what it declares and
  says whether it fits: writers, types, freshness, chains, memory, and the schedulability of
  real-time cycles on each processor, from their declared budgets. Each property gets a
  verdict (proven, failing, or not proven and why), and what a contract that declares rigor
  cannot prove stops the deploy. A sealed system refuses anything else, including a binary
  whose execution contract changed. Modes say
  what it does when a part fails, `cromd` restarts what falls, and a black box keeps what
  happened before a failure.
- **Evidence for safety.** A hazard and failure analysis of the core, with every requirement
  traced to its code and its tests, a safety manual with the assumptions of use and how to
  integrate a safety function, and a threat model. IEC 61508-3 SIL 2 is the target of the
  evidence; CROM is not certified, and it is not the safety path
  ([docs/safety-manual.md](docs/safety-manual.md)).
- **Secure when asked.** Mutual TLS between machines, `access:` rules per machine, signed
  releases.
- **From the desk to the robot.** `crom deploy` installs a system on a robot from the pixi
  environment of the workspace, with its packages built here for the robot (or on it),
  runs it as a service, checks that it comes up and goes back to the release before when it
  does not, as a transaction a cut connection or a reboot does not leave half done; what
  runs is signed whole and checked before any of it runs (the cases covered are in [docs/deploy.md](docs/deploy.md#a-switch-is-a-transaction)); `crom doctor` says what the robot needs
  ([docs/deploy.md](docs/deploy.md)).

## A component

```rust
use crom::Component;
use example_interfaces::msg;   // the crate crom_example_interfaces, renamed in Cargo.toml

let mut component = Component::new("talker")?;
let mut chatter = component.connect_out::<msg::String>("/chatter")?;
chatter.set(&msg::String { data: "Hello World".into() })?;
```

```rust
let mut component = Component::new("listener")?;
let mut chatter = component.connect_in::<msg::String>("/chatter")?;
// Each new message, as it comes: asleep in between.
while chatter.wait(std::time::Duration::from_secs(60))? {
    if let Some(message) = chatter.get()? {
        println!("I heard: [{}]", message.data);
    }
}
```

A ROS 2 `listener` hears this talker, and this listener hears a ROS 2 `talker`.

## By Crom! Try it

In a ROS 2 Rolling, Lyrical or Jazzy workspace, with the examples next to CROM:

```bash
mkdir -p crom_ws/src && cd crom_ws
git clone https://github.com/crom-robotics/CROM.git src/CROM
git clone https://github.com/crom-robotics/crom_examples.git src/crom_examples
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

Then, one command per terminal. ROS 2 nodes must use Zenoh to see CROM: in each terminal
that runs a ROS 2 node or `ros2` command, `export RMW_IMPLEMENTATION=rmw_zenoh_cpp` first
(and `ros2 daemon stop` once, if a `ros2` daemon was started with another RMW).

```bash
ros2 run rmw_zenoh_cpp rmw_zenohd     # the Zenoh router ROS 2 uses
ros2 run crom_examples talker         # a CROM component
ros2 run demo_nodes_cpp listener      # a ROS 2 node that hears it
crom top                              # what the system is doing
```

The first component starts the `cromd` daemon, which connects CROM with the ROS 2 graph:
there is nothing to launch for it.

[Pixi](https://pixi.sh) with ROS 2 Rolling from RoboStack also works for the core: `pixi run test`.

## Documentation

[Getting started](docs/getting-started.md) ·
[Features](docs/features.md) ·
[The `crom` command](docs/cli.md) ·
[C++ API](docs/api-cpp.md) ·
[Python API](docs/api-python.md) ·
[Ada API](docs/api-ada.md) ·
[TypeScript API](docs/api-typescript.md) ·
[Rust API](docs/api-rust.md) ·
[C interface](docs/api-c.md) ·
[From ROS 2 to CROM: the words](docs/ros2-to-crom.md) ·
[Deployment](docs/deploy.md) ·
[Memory](docs/memory.md) ·
[Extending CROM](docs/extending.md) ·
[Formats and versions](docs/formats.md) ·
[Safety manual](docs/safety-manual.md) ·
[Safety analysis](docs/safety-analysis.md) ·
[Threat model](docs/threat-model.md)

## Packages

| Package | Contents |
|---|---|
| [`crom`](crom) | The core, the `cromd` daemon and the `crom` command |
| [`crom_cpp`](crom_cpp) | The C++ API |
| [`crom_py`](crom_py) | The Python API |
| [`crom_ada`](crom_ada) | The Ada API, built where an Ada compiler is installed |
| [`crom_ts`](crom_ts) | The TypeScript API for Node, built where Node is installed |
| [`crom_dds_bridge`](crom_dds_bridge) | A bridge of topics between DDS and CROM, for hardware that speaks only DDS |
| [`crom_ros2`](crom_ros2) | ROS 2 and CROM in one program: one init and one run for `rclcpp` and `rclpy` |
| [`crom_idl`](crom_idl) | Generates the types of a package of ROS 2 interfaces, once, and installs them |
| [`crom_ros_interfaces`](crom_ros_interfaces) | The CROM types of the usual ROS 2 interface packages (`std_msgs`, `sensor_msgs`, `geometry_msgs`...), in one package |
| [`crom_examples`](https://github.com/crom-robotics/crom_examples) (own repository) | Small components that talk to each other and to ROS 2 nodes |
| [`crom_deployments`](https://github.com/crom-robotics/crom_deployments) (own repository) | Workspaces that deploy a navigation system to real robots with `crom deploy`: a Unitree Go2, an iRobot Create 3, a simulated Kobuki |
| [`crom_bench`](crom_bench) | The same publisher and subscriber as CROM components and as ROS 2 nodes, to measure |
| [`crom_guide_test`](crom_guide_test) | Builds and runs the first package of the guide as it is written there (tests only) |

## The name

Crom is the god of Conan the Cimmerian in Robert E. Howard's stories: a grim god who lives
on a mountain, gives a man courage and strength at birth, and expects him to do the rest
himself. That is also what a robot should get from its middleware: what it needs to stand
on its own, and no interference. It explains the mountain in the logo, the otter on its
stone throne, and why things here get done *by Crom!*

Conan rarely asks him for anything. When he does, before the battle in
*Conan the Barbarian* (1982), his prayer ends:

> "And if you do not listen, then to hell with you!"

## License

Apache License 2.0. See [LICENSE](LICENSE).

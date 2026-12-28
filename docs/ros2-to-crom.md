# From ROS 2 to CROM: the words

What you know from ROS 2, and its name in CROM. Most things keep their name; the rows below
are the ones that change, or that work differently. Examples are in Rust; the other
languages use the same names ([C++](api-cpp.md), [Python](api-python.md),
[Ada](api-ada.md), [TypeScript](api-typescript.md)).

| ROS 2 | CROM | What changes |
|---|---|---|
| node | **component** (`Component::new("talker")`) | It is a ROS 2 node for every ROS 2 tool, while `cromd` and a Zenoh router run |
| publisher | **output** (`connect_out`, `set`) | Through shared memory on one machine |
| subscription | **input** (`connect_in`, `get`, `drain`) | No callback: the program reads it when it wants, or an activity wakes on its new data (`Schedule::on_data`). It holds the latest value; `drain` gives every new one |
| queue depth (QoS history) | `history` of an output | Without it a topic holds its latest value, which is what state needs |
| QoS deadline, lifespan | **freshness contract** (`set_max_age`), `valid_for` | Checked by CROM: a step does not run on data older than declared |
| timer and its callback | **cycle** and its **step** (`node.schedule(crom::hz(...))?` given its step; in the other languages a class with `step()` that calls `schedule(...)` in its constructor; or an activity) | CROM runs the loop at the rate of a `Schedule`, and says how late each step started. A component that runs in one way says it with `schedule` (on a rate, new data, requests or triggers); several ways are activities |
| executor | `crom::run` and **activities** (`activity`), **chains** (`Chain`) | Each activity has its schedule and a thread CROM makes; a chain runs components in a fixed order the program gives, never in the order threads wake up |
| `rclcpp::init`, `rclcpp::spin` with CROM in the same program | `crom::rclcpp::init`, `crom::rclcpp::run(activities..., node)` (package `crom_ros2`; Python `crom_ros2.rclpy`) | One init for both; the executor spins, event-driven, in a thread of CROM; Ctrl-C stops CROM's activities, then ROS 2 |
| component container | several components in one process (`crom::run(&[&a, &b], ...)`) | Each one is still a node, with its own counters and contracts |
| managed (lifecycle) node | every component (`on_transition` and `start_in` for code of its own) | `crom lifecycle` and `ros2 lifecycle` drive it |
| service server, client | `serve` in the step; `ask`, or `call` then `answer` | No callback: the server answers in its step, which can wake on each request (`Schedule::on_requests`). `ask` waits; in a step, `call` and look later |
| action server, client | `goal`, `feedback`, `succeed`, `canceled` in the step; `ask` | No goal handles, no callbacks |
| parameter | declared parameter (`param`, `param_with` and `ParamOptions`) | Type and limits are checked before a value reaches the component; no callback |
| `tf2` buffer and listener | `component.tf()`, `tf.at(...)`, `transform`, `lookup_velocity` | A lookup never waits; "now" is a little ahead, said as a guess; each cycle sees the frames as they were when it began |
| `RCLCPP_INFO` and `/rosout` | `component.info()`, `warn`, `error` | Same console format, also to `/rosout` |
| `ros2` command | `crom` command (`ps`, `top`, `graph`, `why`, `trace`...) | Reads shared memory: looking does not change what is looked at. `ros2` also works |
| `ros2 bag` | `crom bag` | MCAP, both ways; `--lockstep` plays a recording deterministically |
| RMW, DDS | shared memory on one machine; `cromd` and Zenoh outside it | Nothing to choose: outside is `rmw_zenoh` |
| `use_sim_time` | the clock of the domain | Follows `/clock` when a node publishes it, for every component, with nothing to set |

What has no ROS 2 counterpart (modes of the system, faults on purpose, the black box, a
sealed system, real time from a deadline) is in [the features](features.md) and the second
part of [the guide](getting-started.md).

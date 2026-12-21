# From ROS 2 to CROM: the words

What you know from ROS 2, and its name in CROM. Most things keep their name; the rows below
are the ones that change, or that work differently. Examples are in Rust; the other
languages use the same names ([C++](api-cpp.md), [Python](api-python.md),
[Ada](api-ada.md), [TypeScript](api-typescript.md)).

| ROS 2 | CROM | What changes |
|---|---|---|
| node | **component** (`Component::new("talker")`) | It is a ROS 2 node for every ROS 2 tool, while `cromd` and a Zenoh router run |
| publisher | **output** (`connect_out`, `set`) | Through shared memory on one machine |
| subscription | **input** (`connect_in`, `get`, `drain`) | No callback: the program reads it when it wants. It holds the latest value; `drain` gives every new one |
| queue depth (QoS history) | `history` of an output | Without it a topic holds its latest value, which is what state needs |
| QoS deadline, lifespan | **freshness contract** (`set_max_age`), `valid_for` | Checked by CROM: a step does not run on data older than declared |
| timer and its callback | **cycle** and its **step** (`component.run(schedule, ...)`) | CROM runs the loop at the rate of a `Schedule`, and says how late each step started |
| executor | `crom::run`, **sequence**, **loop**, **activity** | Components run in a fixed order the program gives, never in the order threads wake up |
| component container | several components in one process (`Sequence`) | Each one is still a node, with its own counters and contracts |
| managed (lifecycle) node | every component (`run_managed` for code of its own) | `crom lifecycle` and `ros2 lifecycle` drive it |
| service server, client | `serve` in the step; `ask`, or `call` then `answer` | No callback: the server answers in its step. `ask` waits; in a step, `call` and look later |
| action server, client | `goal`, `feedback`, `succeed`, `canceled` in the step; `ask` | No goal handles, no callbacks |
| parameter | declared parameter (`param`, `param_with` and `ParamOptions`) | Type and limits are checked before a value reaches the component; no callback |
| `tf2` buffer and listener | `component.tf()`, `tf.at(...)` | A lookup never waits; "now" is a little ahead, said as a guess |
| `RCLCPP_INFO` and `/rosout` | `component.info()`, `warn`, `error` | Same console format, also to `/rosout` |
| `ros2` command | `crom` command (`ps`, `top`, `graph`, `why`, `trace`...) | Reads shared memory: looking does not change what is looked at. `ros2` also works |
| `ros2 bag` | `crom bag` | MCAP, both ways; `--lockstep` plays a recording deterministically |
| RMW, DDS | shared memory on one machine; `cromd` and Zenoh outside it | Nothing to choose: outside is `rmw_zenoh` |
| `use_sim_time` | the clock of the domain | Follows `/clock` when a node publishes it, for every component, with nothing to set |

What has no ROS 2 counterpart (modes of the system, faults on purpose, the black box, a
sealed system, real time from a deadline) is in [the features](features.md) and the second
part of [the guide](getting-started.md).

### What is analysed

The **safety core** of CROM: the code that the data of a safety function goes through, and
the code that watches it.

- `crom-shm`, the store: slots, the pin/publish protocol, histories, sealed memory,
  lifelines, status pages and their requests, the clock of the domain, the locks.
- In `crom`, the cycle and its ports: snapshots, freshness, the writers seen alive,
  integrity, reactions and modes.
- `crom-sys`, the C interface that every language other than Rust goes through.

Outside the core, each for a reason:

- `cromd`, but for what it applies of the core: it is not in the data path (D-1), components
  keep exchanging data without it, and its loss is seen by every cycle (Aud-9). The policies
  it applies (modes, supervised restart, requests of transitions) are code of the core
  (`crom::modes`, `crom::supervise`, `crom::manage`) and are analysed; so is what `cromd`
  does with them, through its tests.
- The gateway to Zenoh and the network are not a path for safety functions (an assumption of
  use).
- The `crom` command, the tools, traces and the black box observe; they never take part.
- The generator of message code is a tool, qualified separately (C-2).

### The structure

```text
            integrator: system file (modes, seal, freshness, integrity, schedule)
                                       |
                                       v
 +-----------+ set  +---------------------------+ pin/get  +-----------+ step  +-----------+
 | component | ---> | store (crom-shm)          | -------> | ports of  | ----> | component |
 | (writer)  |      | slot of the writer, read- |          | the cycle |       | code      |
 +-----------+      | only and sealed for all   |          | (crom)    | <---- | (reader)  |
       |            | others; lifelines; clock  |          +-----------+ react +-----------+
       |            +---------------------------+                |
       |                  ^            ^ marks deaths            | status page,
       +-- lifeline ------+            |                         | requests
                                  +---------+  restarts, modes   v
                                  |  cromd  | <------------- supervisor, crom tools
                                  +---------+
```

**Controllers and their control actions.**

| Controller | Control action | On what |
|---|---|---|
| Writer (through its slot) | publish a sample | readers of the topic |
| Store, reader side | give a sample to a step (`get`, `drain`, `view`) | the code of a component |
| Store, liveness | say whether a writer lives (`has_writer`, `writers`) | the code of a component, the cycle |
| Cycle | start a step, at its time | the code of a component |
| Cycle | react to what it sees (stale input, writer lost, late cycle, daemon lost) | the component, the system |
| Supervisor, `cromd` | ask transitions, restart, change modes | components |
| Time source | say what time it is | every clock of the domain |

**Feedback.** Sequence numbers and stamps of each sample, the writers of a topic, lifeline
words, the beat of the daemon, status pages, the answers to requests.

### How the analysis is made

Hazards are stated at the level of the robot. An unsafe control action is one of the
actions above given when it should not be, not given when it should, given too late, or
held too long, and leading to a hazard. Each failure mode is a way a module of the core
fails, found by reading its code and its decisions and from the faults seen in testing.
Each one says how it is found out. What controls it is a requirement on CROM, verified by
tests, or an assumption of use that the integrator must make true.

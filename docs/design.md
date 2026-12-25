# CROM design

This document describes the design of CROM (Critical Robotics Open Middleware): what each
part is, how it works, why it was decided that way, what was considered and rejected, and
which rules a change must respect.

**Reference commit.** This document describes CROM as of commit
[`eb0e7b3`](https://github.com/crom-robotics/CROM/commit/eb0e7b378cc63fb503fd03b5c705dbdb7c66fea5)
of the `main` branch (`eb0e7b378cc63fb503fd03b5c705dbdb7c66fea5`). To see what has changed
in the code since the design was last brought up to date, compare that commit with the
current one: `git log eb0e7b3..HEAD`. Every update of this document moves this reference
(section 1.4).

## 1. About this document

### 1.1 Who it is for

It is written for people who want to contribute to CROM, and for the AI assistants they
work with. Give this file to your assistant before asking it to change or extend CROM: it
holds the context in which the code was written, so that a proposal fits the decisions
already taken instead of working against them.

The user documentation is elsewhere in this folder: [getting started](getting-started.md),
[features](features.md), the API of each language, [the `crom` command](cli.md),
[deployment](deploy.md), [memory of a topic](memory.md), [formats and versions](formats.md),
[extending `crom`](extending.md), [Crom Manager](manager.md), the words of
[ROS 2 in CROM](ros2-to-crom.md), the [threat model](threat-model.md), and the
[safety manual](safety-manual.md) with its generated [analysis](safety-analysis.md). Those
pages say how to use CROM. This one says why it
is the way it is.

### 1.2 How to read it

Chapters 2 to 4 give the purpose, the principles and the overall architecture; read them
first, because every later chapter assumes them. Chapters 5 to 23 each cover one area.
Chapter 24 says what is still planned before version 1.0, chapter 25 lists the risks and the
open questions, and chapter 26 is the checklist for a change. Appendix A is an index of
decisions.

Inside a chapter, each subsection describes the design and then, where they apply:

- **Why.** The reasons for the decision.
- **Rejected.** The alternatives that were considered, and why they lost. Do not propose
  one of them again without a new argument.
- **Rules.** What a change in this area must respect.
- **Status.** One of: *Implemented*, *Partly implemented* (with what is missing),
  *Planned for 1.0*, *After 1.0*, or *Discarded* (with the reason, and whether the design is
  kept for later).

### 1.3 Identifiers

Decisions have stable identifiers, which the code, the tests and the commit messages cite:

| Prefix | Meaning |
|---|---|
| **D-n** | A decision taken, with its reasons |
| **A-n** | A question that was open at some point; most are now closed by a decision |
| **R-n** | A risk |
| **C-n** | A gap that an engineer of critical systems would find (chapter 22) |
| **Aud-n** | A recommendation of the audit of CROM against its own goals (chapter 24) |
| **F0 to F8** | The phases of the plan (chapter 23) |
| **H-n**, **UCA-n**, **FM-n** | A hazard, an unsafe control action, a failure mode of the safety analysis (22.14) |
| **SR-n**, **AoU-n** | A safety requirement; an assumption of use the integrator must meet (22.14) |
| **TL-n**, **CK-n** | A tool and its class; a rule of `crom check` (22.15) |

The numbers follow the order in which decisions were taken, not the order of this document.
A later decision can revise an earlier one; the text always describes the final design and
names what it revised when the reason is instructive.

### 1.4 Keeping it current

**This document is part of every change.** A contribution that adds a feature, changes a
mechanism, reverses a decision or closes a planned item updates this file in the same pull
request:

- A new design decision takes the next free D-number and gets its own subsection, with its
  *Why*, *Rejected*, *Rules* and *Status*, and a row in Appendix A.
- A change to an existing mechanism edits the subsection that describes it. If it reverses a
  decision, the old choice moves to *Rejected* with the reason it was abandoned.
- A planned item that is done changes its *Status* and leaves chapter 24.
- The **reference commit** at the top of the document moves to the commit the update
  describes: the parent of the commit that carries the update, or the last commit of the
  series when code and document go together. It is the only commit named here.
- Apart from that reference, nothing here carries dates, authors or commit hashes: the
  history of the repository holds those.

A change whose design cannot be explained in this form is probably not ready.

### 1.5 Vocabulary

| Term | Meaning |
|---|---|
| **Component** | The unit a user writes: a piece of code with inputs, outputs and a life cycle. From ROS 2 it is seen as a node |
| **Domain** | The set of components that see each other on one machine; a private directory of shared memory, one per user and domain number |
| **Topic** | A named, typed stream of data, with the same name it has in ROS 2 |
| **Slot** | The shared memory one writer owns for one topic. A topic is the set of the slots of its writers |
| **Input / output (port)** | The handle a component reads a topic with (`get`) or writes it with (`set`) |
| **Cycle** | A periodic execution of a component: at each period the core takes a snapshot of the inputs and calls the step |
| **Step** | The user code that runs once per cycle |
| **Activity** | A named thread of a component with its own cycle and its own ports |
| **Sequence, stage** | Several components of one process run one after another in a declared order; each is a stage |
| **Store** | All the shared memory of a domain: slots, registry, clock page, status pages, traces |
| **`cromd`** | The daemon of a domain: the gateway to Zenoh (ROS 2 and other machines) and the one that cleans up after a crash. It is not in the path of local data |
| **Gateway** | The part of `cromd` that carries topics and services between the store and Zenoh |
| **System file** | `crom.system.yaml`: the declaration of a whole system, which `crom check` verifies |
| **Sealed (closed) system** | A system in which only the components, ports, types and contracts that were checked may run |
| **Mode** | A named configuration of the whole system (nominal, degraded, safe) that `cromd` changes as a unit |
| **Core** | The Rust crates that implement everything; the languages only adapt it |

## 2. What CROM is, and its place in the ROS ecosystem

### 2.1 Vision

CROM is a robotics runtime with a core written in Rust. It gives a ROS 2 system three
things: local communication through shared memory, deterministic execution in real time,
and verification of the system before it runs. Seen from outside, CROM components are
ROS 2 nodes like any other: they appear in the graph, their topics, services, actions and
parameters are those of ROS 2, and the ROS 2 tools work with them.

CROM lives inside the ROS 2 ecosystem and works together with it. It is a contribution to
that ecosystem: a robot can have some of its software in CROM components, where timing,
isolation and predictability matter most, and the rest in ROS 2 nodes, and both parts form
one system.

### 2.2 What CROM is for

These six points are what justifies using CROM, in order of importance. They are also the
test for any new piece: it belongs in CROM if it serves one of them.

1. **A more deterministic execution model.** Cycles with a snapshot of the inputs,
   contracts of freshness and deadline, a declared order of execution, and a check of the
   system before it runs.
2. **Light on one machine, and with no large cost between machines.** Components of the
   same machine share memory; when data goes to another machine or to a ROS 2 node, the cost
   is comparable to that of a ROS 2 node doing the same.
3. **Compatible with ROS 2 at build time and at run time.** CROM packages build in a ROS 2
   workspace with colcon, and CROM components talk to ROS 2 nodes and are seen in their
   graph.
4. **Languages as a very thin layer over the core.** This is why Ada and TypeScript fit
   next to Rust, C, C++ and Python at a low cost, and why another language can be added.
5. **Managed deployment on robots.** `crom deploy`, with versions, rollback and security.
6. **A system that is seen and operated from outside.** A complete view of the graph, live
   rewiring, monitoring, and management of deployments, available to command-line tools, to
   an operator console (Crom Manager, 19.15) and to assistants through MCP. The graph includes the
   ROS 2 nodes of the system: they are shown next to the CROM components with their topics,
   services and actions, even though they cannot be rewired or managed as CROM components
   can. This makes the tools useful from the first day, when only part of a robot is in
   CROM.

### 2.3 Consequences of working inside the ROS ecosystem

- **Living together with ROS 2 is part of the product**, not an intermediate step.
  Doing it well (several distributions, quality of service, hardware that speaks DDS)
  weighs more than reproducing in CROM every function ROS 2 has.
- **A piece of CROM's own is justified by what it adds** to the six points above. Before
  building something that ROS 2 already offers, the question is what the user gains from a
  CROM version of it. When the answer is nothing, the ROS 2 one is used.
- **What ROS 2 already gives, and that does not touch what CROM adds, is taken from
  ROS 2**: launching, composition, `pluginlib`, `message_filters`, RViz, rqt, Nav2, MoveIt.
- **What is said in public and what guides the design are the same thing.** CROM
  collaborates with ROS 2 and uses ROS software freely.

### 2.4 Scope

Out of scope, with no date:

- Reimplementing the ROS 2 client libraries (`rcl`, `rclcpp`, `rclpy`, `rmw`) or their
  ecosystem.

Out of scope at least until 1.0:

- Source compatibility with `rclcpp` or `rclpy`. CROM is compatible on the wire, not in the
  API (principle 1).
- Speaking DDS directly. A ROS 2 system on DDS reaches CROM through `rmw_zenoh`, through
  `zenoh-bridge-ros2dds`, or through `crom_dds_bridge` for hardware that only speaks DDS
  (D-94).
- Real time on Windows and macOS (chapter 17).
- A certificate. CROM is designed to be certifiable; it does not promise certification.

### 2.5 Related work

CROM was designed knowing these projects. Each solves part of the problem well; what CROM
adds is the combination.

| Project | What it does | How CROM relates |
|---|---|---|
| ROS 2 (`rcl` with `rmw_zenoh`) | The reference and the ecosystem | CROM speaks its protocol and adds shared-memory local transport, a deterministic execution model and whole-system verification |
| Hiroz (formerly ROS-Z) | A native Rust stack over Zenoh, interoperable with `rmw_zenoh` | Same publish and subscribe model as ROS 2. CROM reads its code and its documentation of key formats as a reference and uses it as a second peer to test interoperability (D-20) |
| Copper (`cu29`) | A deterministic Rust runtime with a task graph built at compile time and bit-exact replay | One process and Rust only. CROM takes the same interest in determinism to several processes and languages, as part of the ROS 2 graph |
| dora-rs | Dataflow with shared memory and Arrow, in several languages | No real-time model and no native place in the ROS 2 graph |
| iceoryx2 | Zero-copy, lock-free inter-process communication in Rust | A transport only. CROM's store is its own (D-21) because it needs read-only isolation per writer and the `get`/`set` semantics |
| micro-ROS, Pico-ROS, nano-ros | ROS on microcontrollers | The embedded part only; CROM plans a microcontroller as one more machine of the system after 1.0 |
| Apex.OS, Cyber RT | Real time and determinism on a ROS-like model | Closed, or outside the ROS ecosystem |

**The combination CROM provides:** (a) a shared-memory data plane with `get`/`set`
semantics, (b) real-time scheduling derived from a declaration, (c) verification of the
whole system before it runs, (d) native citizenship in the ROS 2 graph, and (e) several
languages over one core.

### 2.6 What shaped the design

These are the problems the design had to answer beyond the first idea of "shared memory
with `get` and `set`". Each one is behind a decision described later.

1. The ROS 2 side must use `rmw_zenoh`; with DDS a bridge is needed (chapter 13).
2. `get`/`set` alone loses the "every message" semantics: history and `drain` are needed
   (chapter 6).
3. Services, actions, parameters, life cycle, logging and recording each need their own
   answer (chapters 9 and 14).
4. Connecting to a topic named by a string clashes with verification before running: the
   declaration is frozen, in a file or in code, and collected by the build (chapter 11).
5. Python cannot be real time, and C++ does not inherit the guarantees of Rust (chapters 8
   and 15).
6. Shared memory must be robust against crashes, and a daemon must not be a single point of
   failure (D-1, D-3).
7. Memory isolation between components is a safety mechanism (D-3, D-113).
8. The freshness of data is a contract the runtime enforces (D-6).
9. Reproducibility, and lockstep with a simulator (chapter 10).
10. The type hash must be the one of ROS 2, and the protocol CROM depends on has no stable
    specification (D-10, R-2).
11. Security: TLS and access rules derived from the declared system (chapter 21).
12. Time: one logical clock for real execution, simulation and replay, and a common
    timeline between machines without NTP (chapter 10).
13. Unbounded types against static memory (chapters 5 and 7).
14. Every claim about performance is backed by a measurement, starting with the ROS 2
    baseline.

## 3. Principles and rules that every change respects

### 3.1 The seven principles

1. **Compatible on the wire, not in the API.** CROM speaks the protocol of `rmw_zenoh` and
   follows the naming of ROS. It does not reimplement `rcl` or `rclcpp` and does not depend
   on them.
2. **Static by default, dynamic on request.** What is declared is verified before running.
   Dynamic behaviour exists, but stays outside the critical part.
3. **Local data never goes through the network.** Between CROM components of one machine
   there is only shared memory. Zenoh appears at the boundary: other machines, ROS 2, tools.
4. **The core does the work; the languages only expose it.** No logic in the bindings.
5. **The data plane depends on no central process.** If the daemon dies, local components
   keep communicating.
6. **Fail early and visibly.** A broken contract (type, freshness, deadline) is an error
   the runtime detects, counts and reports, never a silent behaviour.
7. **Simple first.** The common case is written in a few lines and without declaring
   anything; the advanced case is added on top without rewriting what was there. Every new
   function has a default that works unconfigured, and is reviewed against one question:
   is the simple case still as short as before? When ROS 2 can do something CROM cannot,
   the answer may well be "use ROS 2 for that" (section 2.3).

### 3.2 Simple by default, demanding when declared

A beginner must be able to use CROM the way they use ROS 2 in a hobby project, even though
underneath it is prepared for critical systems. What CROM verifies beyond the usual is
split in three levels:

1. **Free and invisible.** What CROM does without being asked: shared memory, a data path
   without allocations, types and hashes checked, cleanup after a crash. The user notices
   only that things fail less and that errors are explained better.
2. **Advice, never a stop.** What looks wrong when nobody asked for rigor (two writers on
   one topic, a topic nobody writes) is a warning, and everything continues.
3. **Demanded only when declared.** `max_age`, deadlines, `closed: true`, `chains:`,
   modes, integrity. The declaration is the switch, and CROM is demanding about what was
   declared, not about everything.

**Rules.**

- Every new feature states what a user who does not ask for it sees (ideally nothing), how
  it is switched on, and whether what it detects is a warning or an error depending on what
  was declared.
- A feature that forces a beginner to write something they did not ask for is badly
  designed.
- Every feature for critical systems comes in through a declaration.
- Applied: `crom deploy` stops on what `crom check` finds only if the system declares
  rigor (`closed: true` or `chains:`); otherwise it says so and deploys. `crom check` run
  by hand always reports errors, because there rigor was asked for.
- APIs are judged by how little the programmer has to write. Services and actions in
  particular must be easy (D-56).
- A "your first package" guide is built and run as written by the CI (`crom_guide_test`),
  so that the beginner's path cannot break unnoticed.

### 3.3 Light: the machinery does not compete with the algorithms

The infrastructure must not take the CPU or the bandwidth the robot's algorithms need.

**Rules.**

- **Nothing travels and nothing is computed unless somebody asks.** Information about other
  machines is fetched when a command looks; a topic leaves the machine only while somebody
  outside reads it.
- **No busy polling** where an event or a slower rhythm will do. Every periodic job of the
  infrastructure (the daemon, the DDS bridge, the checks of a deployment) is justified with
  its rate and its cost.
- **One copy, no extra threads,** and memory taken at the start.
- **It is measured.** Every new mechanism says how much CPU and how many bytes per second
  it costs, idle and in use.

Measurements that fixed the current design: the DDS bridge moved from a 200 Hz cycle
(0.9 % of a core when idle) to events (0.1 %); the daemon moved from 538 wake-ups per
second when idle to 6 (0.03 % of a core) by sleeping on futex words until something changes
(D-96); making `cromd` a client of its local router instead of a peer of each node was
measured and not adopted, because it doubled the latency of large messages and loaded the
router.

### 3.4 Everything once, in the core

- **Core only (D-88).** Every behaviour is implemented once, in the Rust core. A binding
  converts types and calls the core; if a binding contains logic (a wait, a retry, a
  validation, a default), that logic is a defect to move into the core.
- **One way to do each thing (D-118).** Each concern has one mechanism and one home in the
  code: the health of a component, background threads, waiting and waking, the files of a
  domain, text formats, user input, time and its presentation, machine identity and network
  keys, the boundary between core, C interface, bindings and command line, and messages to
  the user. Before adding a helper, look for the existing mechanism and extend it. The
  script `tools/one_way.sh` guards this in the CI.
- **Architecture, not patches.** A structural problem gets one designed mechanism,
  described in this document first. A second special case is the signal to design the
  mechanism, not to add a third.
- **A public API that the tools themselves use (D-125).** Every `crom` command could have
  been written by an outside contributor on the public API. `tools/public_api.sh` counts
  the places where the command line reaches below the API, and that number only goes down.

Chapter 16 gives the full map.

### 3.5 Robust

- **Validate every boundary.** What comes from a file, a command line, the network, shared
  memory written by another process, or a caller of the C interface is checked before it is
  used. An impossible length is an argument error, never undefined behaviour.
- **Minimal `unsafe` (D-89).** No `unsafe` unless there is no other way, and then enclosed
  in a small module behind a safe API, documented, and counted: the budget of `unsafe` per
  crate is checked in the CI and only goes down.
- **No code without tests that can fail (D-29).** Tests cover the failure paths, edge
  values and sequences, not only the case that works. Concurrent protocols are model-checked
  (loom). A test that fails now and then is investigated until its cause is found; it is
  never retried into passing.
- **No wait without a limit.** Neither in the product nor in the tests; whoever gives up
  says what it was waiting for.

### 3.6 Rules of the data path and of real time

These follow from the principles and are repeated here because they are the easiest to
break by accident:

- The local data path is shared memory only. Zenoh exists only in `cromd`, with one session
  per machine; its asynchronous runtime never enters a real-time thread (D-2).
- Nothing local may depend on `cromd` being alive (D-1).
- One writer per slot; the slot belongs to its writer and everybody else maps it read-only
  (D-3).
- No memory allocation and no unbounded system call in `set`, `get`, the start of a cycle,
  or a real-time step (D-47). A real-time step that allocates is counted and said (D-139).
- The data path only moves data: per message, wait, read or write the slot, and hand it to
  Zenoh or take it from Zenoh. Supervision goes at its own pace, never per message (D-131).
- No callbacks, no executor queues and no wait-sets in the model: a step never waits, and
  waiting is forbidden in a real-time thread.
- A cycle works on a snapshot of its inputs (D-7), and freshness is a contract (D-6).
- Two clocks with separate roles; the logical clock is a page of the store with a single
  writer (D-25, D-26).
- The source of interfaces is the `.msg`, `.srv` and `.action` files of ROS, unchanged
  (D-8), with one generator (D-9) and the type hash of ROS 2 (D-10).
- Python is never real time.
- No CROM thread ever calls into JavaScript (D-120).

## 4. Architecture

### 4.1 The picture

```
 Machine A
┌─────────────────────────────────────────────────────────────────────────────┐
│  process P1               process P2               process P3               │
│ ┌──────────────────────┐ ┌──────────────────────┐ ┌──────────────────────┐  │
│ │ component(s) in Rust │ │ component(s) in C++  │ │ component(s), Python │  │
│ │                      │ │ crom_cpp (headers)   │ │ crom_py (ctypes)     │  │
│ │                      │ │ ──── libcrom_c ───── │ │ ──── libcrom_c ───── │  │
│ │ crate `crom`: get/set, cycles and activities (each in its thread),     │  │
│ │ sequences, life cycle, services, actions, parameters, TF, log, time    │  │
│ └──────────┬───────────┘ └──────────┬───────────┘ └──────────┬───────────┘  │
│            │   direct reads and writes (mmap), nobody in between            │
│ ┌──────────▼────────────────────────▼────────────────────────▼───────────┐  │
│ │ DOMAIN IN SHARED MEMORY, private to the user                           │  │
│ │  · topic slots: one per writer, with its history if asked              │  │
│ │  · services and actions: hidden request and response topics            │  │
│ │  · registry of endpoints and epoch (who writes and reads what)         │  │
│ │  · CLOCK page (source, time, rate, epoch, lockstep turn)               │  │
│ │  · status of the cycles (and life-cycle requests) · traces · black box │  │
│ └───▲─────────────────────────▲───────────────────────────▲──────────────┘  │
│     │ reads only              │ reads and writes          │ writes the clock│
│ ┌───┴────────────────┐ ┌──────┴──────────────────┐ ┌──────┴───────────────┐ │
│ │ the `crom` command │ │ cromd (on demand)       │ │ time source          │ │
│ │ ps top graph why   │ │ Zenoh gateway: graph,   │ │ (one, with a lock):  │ │
│ │ topic service      │ │ topics, services,       │ │ a replayed recording,│ │
│ │ action param       │ │ latched data; cleanup   │ │ or cromd following   │ │
│ │ lifecycle trace    │ │ after crashes; modes;   │ │ /clock or driving a  │ │
│ │ clock bag check …  │ │ black box to disk       │ │ simulator            │ │
│ └────────────────────┘ └──────────▲──────────────┘ └──────────────────────┘ │
└──────────────────────────────────┼──────────────────────────────────────────┘
                                   │ Zenoh (CDR, keys and tokens of rmw_zenoh)
                                   ▼
       ROS 2 nodes (rmw_zenoh), RViz2, ros2 bag, tf2 · the cromd of another machine
```

Ada, TypeScript and C programs sit over `libcrom_c` exactly as C++ and Python do.

### 4.2 The pieces

- **Components.** Each one links the library (`crom` in Rust; `libcrom_c` under C, C++,
  Python, Ada and TypeScript) and does everything of its own **itself**: it reads and
  writes its topics, runs its cycles and its life cycle, serves its services, actions and
  parameters between two cycles, keeps its TF buffer and writes its log. No other process
  takes part. A component has a main cycle and, if it wants, other named activities (a fast
  loop next to a slow one), each in its own thread, with its own rate, its own ports and
  its own status page; the life cycle is one for the whole component. Several components of
  a process can run in sequence, each stage at its own rate.
- **The domain in shared memory.** A directory private to the user. Besides the data it
  holds what components need to see one another (the registry of endpoints and its epoch),
  the clock page, the status of every cycle, and the traces.
- **`cromd`.** Started by the first component or command of the domain that needs it, and
  gone when the domain has been empty for a while; one per domain and machine, guaranteed
  by a lock. It is the **boundary**: the only Zenoh session, it announces the components as
  ROS 2 nodes, carries topics and services in both directions (only those somebody asks
  for), brings in what outside publishers keep for late joiners, and cleans up after a dead
  process. It is also where system-wide coordination lives: system modes, supervised
  restart, taking the black box to disk, and following or driving a simulator's clock.
- **The time source.** At most one, guaranteed by a file lock. It is whoever writes the
  clock page: a recording being replayed, or `cromd` following a simulator. With no source,
  the clock is that of the system.
- **The `crom` command.** It reads the domain without taking part in it (monitoring,
  traces, clock). When it has to, it joins as one more component (`topic echo`, `param`,
  `bag`).

### 4.3 The daemon is out of the data path (D-1)

Without `cromd`, the components of a machine communicate, serve one another's services and
actions, share TF, are recorded and are replayed with their clock. `cromd` is needed only
to talk to ROS 2 and to other machines, to clean up after a crash, and for the functions
that coordinate the whole system.

**Why.** A central process in the path of the data would be a single point of failure and a
source of latency and jitter for every message. With the daemon outside, its death or its
slowness cannot stop a control loop.

**Rules.**

- No local function may require `cromd`. A new feature that needs it must say what happens
  when it is absent, as the modes, restarts and the black box do (Aud-9, 19.1).
- `cromd` never sits between a writer and a reader of the same machine.

**Status.** Implemented.

### 4.4 Zenoh only in the gateway (D-2)

There is one Zenoh session per machine, in `cromd`, instead of one per node.

**Why.** Less discovery traffic, and the asynchronous runtime of Zenoh (tokio) never enters
a real-time thread or a component's process at all. It also keeps the unstable parts of the
Zenoh API (its shared memory, R-3) in a single place.

**Rules.** A component does not open a Zenoh session. Whatever must cross the boundary is
asked of the gateway.

**Status.** Implemented.

### 4.5 What changed from the first design

The first design gave the daemon a larger role. Each of these moves took work out of the
daemon and into the component, for the reason given in 4.3; none of them should be undone.

| The first design said | Now | Decision |
|---|---|---|
| `cromd` creates and sizes the segments and starts the processes | Each writer creates its own slot; `cromd` starts nothing, and the first component starts it | D-38, A-23 |
| One TF buffer per machine, in `cromd` | One buffer per component that asks, fed from `/tf` and `/tf_static` | D-57 |
| `cromd` keeps the parameters | Each component declares, validates and serves its own, between two cycles | D-54, D-60 |
| `cromd` publishes the logical clock | Whoever is the time source writes it; `cromd` only when it follows a simulator | D-59, D-72 |
| Without `cromd` nothing starts and nothing reaches outside | Without `cromd` everything local works; only the outside is missing | D-1 |
| A log registry in `cromd` | Each component writes to the console and to `/rosout` | — |
| A component has one thread and one cycle | A main cycle and other named activities, each in its thread; one life cycle | D-64, D-87 |
| All the stages of a sequence run at the rate of the sequence | Each stage can have its own rate, without drift, and code for its transitions | D-65, D-66 |
## 5. The data plane: the shared-memory store

The data plane is the part of CROM that moves messages between components on one machine. It is
called the **store**: a directory of shared-memory segments that every process of a **domain**
maps directly. No process sits between a writer and its readers. The daemon `cromd` is not in
this path (see D-1): it only carries data across the boundary to ROS 2 nodes and to other
machines, and it tidies up after a crash.

This chapter describes the model of the store, the protocol that makes it safe between
processes, how its memory is sized, what it guarantees to real-time code, and how it is
protected and versioned. The user-facing reading and writing API built on it is described
under D-5, D-6, D-7, D-40 and D-86.

### 5.1 The model: a domain directory, topics as sets of single-writer slots (D-3, D-38)

A **domain** is a set of processes that see each other. On Linux it is a directory
`/dev/shm/crom-<uid>-<id>/`, private to the user (directory mode 700, files mode 600). It
holds:

| What | Where | Written by |
|---|---|---|
| Slots: the data of each writer of each topic | `<topic>#<id>.data`, and `<topic>#<id>.hist` when the writer keeps a history | the one writer that owns it |
| Endpoint records: who writes and reads what, with type, hash, QoS and shape | `endpoints/` | each component, for its own endpoints |
| Reader registry and each reader's hazard segment | next to the slot | readers (several writers by design) |
| The epoch: a counter of writers arriving and leaving | `.epoch` | every writer, on creating and closing a slot |
| Lifelines: one word per writer process, to learn that it died | `lifelines/<pid>-<start>` | the process, and whoever notices its death |
| The clock page | `.clock` | the single time source (see D-59) |
| Status pages, one per cycle | `status/<pid>-<n>.status` | the component; tools ask for transitions in it |
| Trace rings | `trace/<pid>-<n>.trace` | the component |
| The store format of the domain | `.format` | the first process of the domain |
| Tables the tools give to the domain (schedule, modes, integrity, seal...) | `.schedule`, `.modes`, `.integrity`, `sealed.yaml`... | the tools or `cromd` |

A **slot** is the unit of data. It belongs to exactly one writer and holds the buffers of that
writer for one topic: the latest value and, if asked for, a history of earlier ones. A slot is
identified by the fully resolved ROS name of the topic, the type hash (D-10) and a writer id:
`<topic>#<pid>-<n>` for a component, `<topic>#gw-<pid>-<n>` for the gateway.

A **topic** is not an object of the store. It is the set of the slots of its writers. A reader
of a topic attaches to all of them and merges what they publish (5.5).

Every sample carries a sequence number given by its writer (starting at 1, one count per
writer), the origin time stamp in the domain clock, the monotonic write stamp of the machine,
and the identity of its writer.

**Why.** A single writer per piece of memory is what makes isolation by permissions possible
(5.3) and what keeps the cross-process protocol simple enough to verify (5.4). Putting the
"several publishers" case at the level of the topic instead of the slot keeps both.

**Rules.**
- One slot, one writer. Nothing ever writes into memory it does not own.
- Everything a local feature needs lives in the domain directory or in the component's own
  library. A local feature must never need `cromd` to work (D-1).
- Components never open a Zenoh session and never link Zenoh; a test checks the binaries.

**Status.** Implemented.

### 5.2 An own store (D-21)

The store is CROM's own code, in the crate `crom-shm`. It does not use iceoryx2 or another
existing shared-memory transport.

**Why.** Three properties were wanted together and no existing transport offered them as a
set: isolation by memory permissions with no broker (5.3), get/set semantics with freshness
built in (D-5, D-6), and full control of what the data path does in a real-time thread (5.10).

**Rejected.** iceoryx2 as the transport (open question A-2). It is a sound zero-copy IPC
library; it lost because it is a transport only, and the three properties above would have had
to be built around it instead of into it.

**Rules.**
- The cost of this decision is recorded as risk R-6: the cross-process lock-free structures
  are CROM's own and must be verified. Any change to them comes with a `loom` model that
  covers it, property tests against a reference model, and multi-process tests that kill
  readers and writers. The `loom` suite includes a deliberately broken variant that the model
  must detect.
- The slot format and the pin/publish protocol use only `core`, so that a `no_std` profile
  can reuse them (D-31). Operating-system calls stay in the platform modules (`map`, `proc`,
  `sys`).
- `unsafe` in `crom-shm` is confined to a few modules and counted against a budget that only
  goes down (D-89).

**Status.** Implemented.

### 5.3 One segment per writer, read-only for everybody else (D-3)

Each writer owns its segments and maps them for writing. Every other process maps them
read-only. A component with a wild pointer cannot damage what another component publishes:
the operating system stops it with `SIGSEGV` in the faulty process. This gives fault
containment between components of different criticality without copying data.

Because readers cannot write in the writer's segment, a reader records what it is reading in
a segment of **its own** (a hazard word), and the writer consults those words before it
reuses a buffer (5.4).

Verified by tests with real child processes:

- a process that writes into another's segment dies with `SIGSEGV`;
- a reader that holds a sample keeps it intact while the writer keeps publishing;
- `kill -9` of a reader holding a sample, or of the writer, neither blocks nor corrupts the
  others;
- the hot path does not allocate memory.

**Why.** Isolation enforced by the kernel is a safety mechanism that does not depend on the
language or the discipline of each component. It is one of the reasons for an own store
(D-21).

**Rejected.** A central process that owns the memory and hands it out. It would put a single
point of failure in the data path (against D-1). An earlier form of the design had `cromd`
create and size the segments; that was replaced by "each writer creates its own slot" (D-38).

**Rules.**
- Read-only mapping protects against *accidental* writes only. What protects against a
  process of the same user opening the file for writing is sealed memory (5.11, D-113). Keep
  both.
- The segments with several writers by design (reader registry, hazard segments, status and
  control pages, mailbox) are validated on every read. A reader whose segment cannot be
  mapped is **never taken** into its writer's table, so it pins nothing and the writer never
  publishes blind; data is never damaged through them.
- Mapping a new reader is not a real-time operation: the discoverer of the writer's process
  does `open` and `mmap`, off the publishing path (D-170, 5.19).

**Status.** Implemented.

### 5.4 The pin/publish protocol (D-3, D-61)

The protocol is a form of hazard pointers that works across processes. It lives in
`crom_shm::protocol`, uses only `core`, and is the same code that `crom::Shared` uses inside
a process (D-87).

State per slot: a word `latest` in the writer's segment packs the sequence number and the
index of the buffer that holds the newest sample. Each reader owns one `hazard` word, in its
own segment, naming the buffer it is reading.

- **Reader (`pin`)**: load `latest`, store its buffer index in `hazard`, load `latest` again.
  If it has not changed, the buffer is pinned and can be read in place for as long as the
  hazard stands. Otherwise retry.
- **Writer**: (1) take the table of readers the discoverer of its process published last
  (D-170, 5.19); (2) `pick_free` a buffer that is neither `latest` nor named in any hazard of
  the table; (3) fill it; (4) `publish` it by storing `latest`.

All accesses are sequentially consistent, so they form one total order; the module carries
the argument of why a pinned buffer is never rewritten. A reader pins only once its writer
**took** it (an ack word in the registry holds its id): the discoverer of the writer's
process maps its segment, makes a table with it current, and only then stores the ack, so
every publication that begins after the ack scans that reader's hazard (D-170).

**Progress.** With `readers + 2` buffers the writer is **wait-free**: each reader makes at
most one buffer busy, one more is the latest, so one is always free. The reader is
**lock-free**: it retries only when the writer publishes between its two loads.

**Blocking wait.** A reader can sleep until the next publication. A word `notify` in the
writer's segment is raised on every publication and is the futex word the reader sleeps on; a
word `waiting` in the reader's segment says it is, or is about to be, asleep. The writer
wakes sleepers only if some `waiting` is set, so a publication with nobody asleep costs no
system call. The ordering of the stores guarantees that no wake-up is lost.

**Costs.** A slot header is 384 bytes (256 of them the name) and each buffer header 64 bytes;
payloads are aligned to 64 bytes. A reader costs a 16-byte registry entry, an 8-byte ack
word (D-170) and a 64-byte hazard record that occupies one page.

**Why.** The writer of a control loop must never wait for a reader, and a reader of a large
message must be able to read it in place. Hazard words in the reader's own memory give both
without the reader ever writing in the writer's segment.

**Rules.**
- The writer loads each hazard **exactly once per publication**. Loading a hazard again for
  each candidate buffer makes a reader that is in the middle of a pin look like two pins, and
  the writer runs out of buffers. This was found by stress tests; a regression test and a
  `loom` model of the failure guard it.
- A writer never blocks on a reader, dead or alive.
- A change to the protocol changes its `loom` model and its proof comment in the same commit.
- Waiting on several slots at once (5.5) is not in the `loom` model, which covers the
  one-slot protocol. Treat changes there with extra tests.

**Readers that never wait (Aud-1).** `pin()` above retries for as long as the writer
publishes between its two loads, so a reader under a very fast writer on a loaded machine
could be starved. Fixed topics, and the topics of a real-time cycle, now have a reader that
ends in a counted number of steps, with help from the writer:

- Each reader also owns an `ann` word in its segment; the writer has a `help` entry per
  reader in its own data segment (a token and a buffer index, 16 bytes).
- The reader takes a new token and stores it in `ann`, then tries the usual pin twice. If
  both fail, it reads its `help` entry: the writer has already left there its token and the
  index of a whole, published buffer, which stays busy while `ann` holds the token. The
  reader moves that index into its `hazard` and clears `ann`.
- The writer, in its scan of the readers (each word read once), loads `ann` before `hazard`;
  a reader that announced a token not yet served gets the current latest buffer. It never
  helps before the first publication. A token carries its reader's id (D-170), so the help
  left for whoever had a registry entry before never matches the new reader's.
- Why two tries are enough: if the second one fails, a publication stored `latest` after the
  reader's second load; the scan of the publication before it ran after the reader stored
  `ann`, so it left the help. At most two validations and one read: wait-free, and nobody
  writes the memory of another process (D-113).

The cost is buffers: a reader can hold two buffers for an instant, so a fixed topic keeps
`2 × wait_free_readers + 2` (an image of 6 MB with 4 readers takes 60 MB instead of 36). Other
topics keep the old retry, which is cheap in memory, and **count** it: retries per reader,
shown by `crom ps` (column `RETRY`). The proof is written in `crom_shm::protocol`, with `loom`
models of one and two readers under a fast writer, and negative models (a writer that does
not help, one that helps a served token again, one that reads `hazard` before `ann`, `R + 2`
buffers): each of them rewrites a pinned buffer or loses wait-freedom. A writer that does not
help is detected by the reader (`Error::Corrupt`), never a hang.

**Rejected** for Aud-1: the helping protocol for every topic (it almost doubles the memory of
every slot, which only fixed and real-time topics have reason to pay); a reader that gives up
and keeps what it had (with one hazard word the old buffer is released while the new one is
tried, so keeping it would cost two pins anyway).

**Status.** Implemented (slot format 5). `crom::Shared` inside a process still uses the pin
without help.

### 5.5 Several writers per topic (D-38)

A topic may have any number of writers. Each has its own slot, in its own memory. The
isolation of D-3 is unchanged: a writer that dies or blocks does not affect the others.

**The reader merges.** A reader attaches to every slot of the topic:

- `get()` returns the value most recently published by anyone, ordered by the monotonic write
  stamp, which is common to the machine;
- `updated()` and `wait()` respond to any writer;
- `drain()` delivers what is new from **each** writer: those of one writer in sequence order,
  writers merged by the monotonic write time (D-166). This is what a topic such as `/tf`
  needs, where every writer contributes different data;
- `SampleInfo` (`seq`, `stamp`, `writer`) says which writer each sample comes from. The
  sequence number is per writer.

**Discovery without polling.** The domain has one shared counter, the epoch (`.epoch`), which
each writer raises when it creates and when it closes a slot. A reader compares it on each
read: one atomic load, no system call. The directory is walked only when the counter has
changed, once per process and not once per reader (D-152, 5.9). `wait()` sleeps on all the slots and on the epoch at once (`futex_waitv`, Linux
≥ 5.16), so it wakes both when any writer publishes and when a new writer arrives. On an
older kernel, or with more than 128 writers on a topic, it polls every millisecond.

**The gateway is one more writer.** What arrives from outside for a topic is written by
`cromd` into a gateway slot that lives next to the local writers. In the other direction
there is one forwarder and one Zenoh publisher per local writer, each with its own identity
and sequence, as two publishers of one ROS 2 node would have. What the gateway sends for a
local writer comes back through its own subscription; it recognises it by the publisher
identity and discards it.

**Uniqueness is a property of the system, not a lock.** `connect_out` never fails because the
topic already has a writer, and `Out::remap` joins the writers of the destination. That a
critical topic has a single writer is checked statically by `crom check`: several writers are
accepted only if the system description declares the topic `multi` (`/tf`, `/rosout`, a
`/cmd_vel` multiplexer), and the declaration is part of the seal of a closed system (D-48).

**Why.** ROS 2 topics may have several publishers, and CROM components must be ordinary
members of the ROS graph. Solving it as "a set of single-writer slots" keeps D-3 intact and
adds no shared lock.

**Rejected.** A run-time lock that allows only one writer per topic (open question A-16). It
would make remapping and multiplexers special cases, and it cannot be enforced across
machines anyway. The static check gives the guarantee where it matters.

**Rules.**
- Gateway writer ids are `gw-<pid>-<n>` and never repeat. Readers recognise a writer by its
  name; a gateway that restarted with a fixed name would not be seen by readers that already
  held the previous one. `endpoint::is_gateway` is the one place that recognises them.
- Keep the self-echo filter of the gateway; a test proves that without it every message
  arrives twice.
- A reader that arrives does not receive what a dead writer left (5.13).

**Known limits.** A writer that appears, publishes and leaves between two reads of a reader
is not seen. A writer of another type on the same topic gives the readers an error while it
is there. Each reader takes a seat in each writer. The epoch is one per domain, so any new
writer makes every process that reads walk the directory once.

**Status.** Implemented.

### 5.6 The last value persists (D-34, D-52)

A slot always holds the last value its writer published. A reader that attaches later finds
it. This is the natural behaviour of the store, not a special quality of service.

What a new reader receives beyond that is decided by one rule: **a new reader starts from the
last value**; it receives the past history of a writer only if it asks for it
(`transient_local` in its options); and it receives in full what writers that appear later
publish.

A value outlives its writer only for those who were already reading it: a connected reader
keeps the last value of a writer that leaves or dies, and sees that the writer is gone. A
reader that arrives afterwards does not receive it.

**Why.** State topics (`/odom`, `/cmd_vel`) are read with `get()`, and a late reader must not
wait for the next publication to have a value. Not replaying history by default avoids a
server executing, after a restart, requests made before it existed (see D-52).

**What remains valid from D-34.** D-34 described the first version of the store. Three of its
statements are still the design: messages are stored as CDR bytes (7.4); the control plane is
plain files in the domain directory (endpoint records, read by `cromd` and by the tools);
forwarding outwards is lazy (nothing leaves towards Zenoh while no external subscriber is
announced, and then one thread per topic sleeps in the kernel until there is data). The
statements about "last value only" and "no history" were replaced by D-51.

**Status.** Implemented.

### 5.7 History per writer (D-51)

An output may keep its last messages besides the latest one: `Options::history` (default 0).
They live in a ring next to the slot (`<slot>.hist`, `crom_shm::HistoryWriter` and
`HistoryReader`):

- records of variable size, positions in atomic words;
- the writer moves the tail **before** it overwrites, and never waits;
- each reader copies a record and validates afterwards (`position >= tail`); it learns what it
  lost from the jump in sequence numbers;
- the ring is reserved whole (`fallocate`), so a full `/dev/shm` gives an error at creation
  instead of `SIGBUS` later.

`drain()` delivers all the messages of the writers that keep history (and the last one of
those that do not), ordered by time stamp. `get()` is still the last value.

The cost is one copy per message and `history × capacity` bytes of memory. `cromd` forwards
every message of a writer with history.

**Why.** Topics of events (commands, log lines, requests of a service) need every message,
and a last-value slot loses those that arrive between two reads. A ring owned by the writer
keeps the single-writer rule and lets each reader go at its own pace.

**Rejected.** A queue per reader filled by the writer: the writer would write in memory it
does not own, or wait for a slow reader. Blocking the writer when the ring is full: a writer
never waits; loss is counted and visible instead.

**Rules.**
- The history is created **before** the slot becomes visible
  (`Writer::create_with_history`). A reader that attached in the gap would be left without
  history for good and would lose messages in bursts.
- Loss by overflow is never silent: it shows as a gap in the sequence numbers of that writer,
  and tools that drain (the recorder, `crom topic echo`) report it.
- No module chooses its own history depth; depths come from the table of D-85 (5.8).

**Status.** Implemented.

### 5.8 The memory model of slots (D-85, D-4, D-84, D-61)

One function decides the shape of every slot: `crom::shape::Shape { capacity, buffers,
readers, history }`. It takes the class of the endpoint and whatever the programmer declared.
No module has size constants of its own; `cromd` uses the same function for its gateway slots
(`cromd::slot::GatewaySlot`).

**Capacity comes from the type.** If the type is bounded (no unbounded strings or sequences),
the capacity is its largest CDR size, computed by `crom_idl` from the definition (7.9). Such a
slot never grows and wastes nothing: a `Twist` takes room for a `Twist`. If the type is
unbounded, the slot starts at 4 KiB.

**Elastic by default.** A writer re-creates its slot when it needs to:

- a message that does not fit gives capacity for it, rounded up to a power of two;
- not finding a free buffer, because more readers hold samples than there are buffers, gives
  more buffers.

It is always the writer that decides, at the moment it publishes. No reader has to ask for
anything.

**Re-creating a slot is opening a new writer of the same topic and closing the old one.**
Readers already understand "a writer arrives, another leaves", so there is no gap and no new
concept. The new writer continues the numbering of the old one (`Writer::continue_from`), so
`set` does not go back to 1. The old slot is kept while it has something unread, so readers
lose nothing. The history is **not** copied: copying would give duplicates to readers that
had already read it; a reader that attaches later sees the history of the new writer only. A
`set_with` fill function may be called a second time with a larger buffer.

**Limits.** A bounded type also gives the maximum: nothing grows above it, and a larger
message is `TooLarge` because it is not a message of that type. What arrives from outside has
an additional ceiling, `MAX_INBOUND_MESSAGE` (64 MiB), so the network cannot make a slot grow
without end; what exceeds it is counted (`dropped_in`). The limit travels in the endpoint
record (`limit=`), so the gateway need not resolve the type.

**Readers are not tied to buffers.** The registry admits `max_readers` readers (64 by
default; each costs 16 bytes and one hazard page). Buffers start at 4 and grow on demand. A
separate option, `wait_free_readers`, says for how many simultaneous readers the writer is
guaranteed never to lack a buffer (`buffers = wait_free_readers + 2`). `max_readers = 0` is
legal: a topic nobody can read. A reader that does not fit gets an error that says what to
change.

**Fixed when declared.** `Options::fixed()` (C++ `.as_fixed()`, Python
`crom.Options(fixed=True)`), a system with `closed: true`, or a real-time cycle (5.9) make a
slot fixed: all its memory is reserved when it is created, `buffers = 2 × wait_free_readers +
2` (8 readers by default when fixed; the writer helps its readers so that they never wait,
5.4), it is never re-created, and what does not fit is an error
that gives both sizes. A fixed slot needs a known size: the type's maximum or a declared
`capacity`. Without one, connecting is refused and the error says what to declare.

**History depth per class.** One table, used unless the programmer declares a value:

| Class of endpoint | History |
|---|---|
| State topic | 0 |
| Requests of a service (one topic per client) | 16 |
| Responses of a service (shared by all its clients) | 64 |
| Events | 64 |
| Feedback of an action | 32 |
| `/rosout` | 64 |
| `/tf` | 100 |

The history is sized in bytes (`depth × current capacity`) and re-created with the slot. When
a slot grows the ring keeps its bytes, not its count: with larger messages fewer fit, and at
least 4 of the largest are always kept.

**Options, as the programmer sees them** (`crom::Options`, the same fields in every
language): `capacity`, `max_readers`, `wait_free_readers`, `fixed`, `history`, `local` (never
leaves this machine), `integrity` (D-110), and the quality of service announced on the ROS
graph (`depth`, `reliable`, `transient_local`).

**Visibility.** `crom topic info` shows the memory of each writer: whether it grows, how many
times it was re-created, or that it is fixed. The endpoint record carries `fixed=true` and
`--crom-describe` reports it under `outputs`. `docs/memory.md` is the user-facing text.

**Why.** Before this decision every slot reserved `(readers + 2) × capacity` plus
`depth × capacity` up front, with a default capacity of 64 KiB for every type, and each
module picked its own numbers. Measured: a component with parameters took 35 MB of shared
memory, 33 MB of it in its parameter services; a service with defaults took about 4.8 MB and
an action more than 15 MB. With the single shape function a topic starts at about 16 KB, a
service at about 50 KB, a client at about 32 KB, and a component with parameters at about
0.3 MB. The principle is "simple by default, strict when declared" (§18.0): a program that
declares nothing works and uses little memory; rigour appears only when it is asked for.

**What this replaced.** D-4 (static sizing of every slot from the system description) remains
true only for fixed slots; it is no longer the default. D-84 (smaller sizes and growth only
for the services the library runs on behalf of a component) became the general mechanism.
D-61 (a limit of 8 readers per writer, with an open question about readers that copy without
taking a seat) is closed by separating admitted readers from buffers.

**Rejected.** Keeping generous fixed defaults (memory, and locked memory under real time).
Letting readers request growth (the writer is the only one who writes its memory and knows
its messages). Copying history into the re-created slot (duplicates). Growing in place
(readers hold mappings of the old size; a new writer is something they already handle).

**Rules.**
- One shape function for every slot. A new kind of endpoint gets a class in the table, not
  constants in its module.
- Growth is decided by the writer at publish time and is always "new writer, old writer
  leaves".
- Nothing grows beyond the maximum of a bounded type, nor beyond `MAX_INBOUND_MESSAGE` for
  inbound data.
- Sequence numbers continue across re-creation; history is not copied.
- A declared resource that cannot be had is an error that says what to change, never a silent
  fallback.

**Status.** Implemented in the core, the C interface and all languages, with the `memory`
example and `docs/memory.md`. Hugepages for heavy data, mentioned by D-4, are not
implemented.

### 5.9 Ports of a real-time cycle (D-85, D-47, D-152)

Re-creating a slot allocates memory and makes system calls. That is outside what a real-time
cycle may do in steady state (5.10). Two rules follow.

**Declaring `realtime` on a cycle is declaring rigour.** When a real-time `run` starts, and
before it enters the real-time regime (memory locked and pre-faulted), every port of the
cycle gets `Port::prepare_realtime()`. An elastic output is re-created **once** as a fixed
slot: capacity is the type's maximum if it is bounded, or the declared one (or the current
one if it has already grown larger), with `wait_free_readers + 2` buffers. If the type is
unbounded and no capacity was declared (`LaserScan`, `PointCloud2`), `run` **refuses to start
and says what to declare**. It does not guess. Servers and clients of services are prepared
in the same way, with their two topics. Since activities own their ports (D-87), this covers
every port of a real-time activity in every language, including outputs the program never
passes to the cycle.

**A real-time reader does not pay for someone else's growth inside its step.** An ordinary
input looks at the epoch at the start of each cycle and, if a writer arrived or left, walks
the directory and maps the new slot there and then. A real-time input discovers **only
between cycles** (`Sources::deferred`): the start of the cycle reads from the sources it
already has, and the walk happens in the wait (`Port::between_cycles`). A writer that is
re-created leaves no gap, because the old source is kept while it has something unread.

**The directory is read once per change, never inside a real-time step (D-152).** Every
input of a process shares one `Directory` per domain (`crom/src/directory.rs`): the writers
of every topic as of the last value of the epoch. An input that a step reads without having
declared it as a port of its stage follows the same rule as a declared one: inside a
real-time step it uses what is known and, if that is out of date, asks for a new look; the
loop whose step asked takes it while it waits between cycles, without waiting for anybody (a
loop that never asked does not pay for another's look). Outside real time
a new writer is seen at once. Before this, each input walked the whole directory by itself,
and an undeclared one did it inside the step. What remains in the step of an undeclared
input is connecting to a new writer **of its own topic**, once per writer. Rule: nothing in
the core lists the directory of the domain from an input except through `Directory`.

`crom check` warns when a real-time cycle reads a topic whose writer is neither fixed nor
real-time: the growth costs the reader nothing, but the reader sees the new slot one cycle
later. `crom check` also reports, by name, a real-time output of an unbounded type with no
declared capacity, before the program is run.

**Why.** A control loop that silently reserved 64 KiB per port, or that mapped a file in the
middle of a step, would break the guarantee of 5.10 in ways that only show under load. A
refusal at start, with the text of what to declare, is cheaper than a late cycle on the
robot.

**Rules.**
- Real-time cycles use fixed ports only and take what the discoverer prepared only between
  cycles (D-170).
- `run` refuses to start rather than guess a capacity.
- Preparation happens before the real-time regime is entered, never inside it.

**Status.** Implemented.

### 5.10 Bounded-time primitives (D-47)

In steady state, `get`, `set`, `updated`, `drain` and the start of a cycle **allocate no
memory and make no system calls**. Rediscovery of writers and readers happens off the data
path and off the threads of the cycles: the discoverer of the process does it, and a port
only swaps the table it prepared, between cycles (D-170, 5.19). This closes gap C-3 of the
critical-systems review. Both properties are tests that run in CI; the test of system calls
includes readers that join and leave and writers replaced during real-time cycles.

**No allocation.** `crates/crom/tests/no_alloc.rs` installs a counting allocator and counts
the allocations of reading, writing, `drain` and thousands of full cycles with their status
page and trace. Decoding reuses memory: `Message::decode_into` and the generated `read_into`
(`clear` + `push_str`, `truncate` + `resize_with`, nested messages in place). An input decodes
into a **spare value and swaps it in only if decoding succeeded**, so a broken message never
leaves a half-written value. C++ does the same (`spare_`, and `resize` without `clear` in
generated code). Python and Ada still allocate when they read; neither is offered for hard
real time (Python never is).

**No system calls.** `crates/crom/tests/no_syscalls.rs` counts every system call of the
thread under test with a seccomp `USER_NOTIF` filter (unprivileged, Linux ≥ 5.5): another
thread records each call by name and lets it continue. The count is zero in reading, writing
and cycles, except the wait itself and the warning line of a late cycle.

**Lifelines: knowing a writer died without asking the kernel.** A reader used to look at
`/proc` to learn whether a writer was alive. Now each writer process has one word in
`<domain>/lifelines/<pid>-<start>` (`crom_shm::lifeline`), created with its first writer and
removed with its last. Whoever learns of the death marks it: `cromd`, which holds one pidfd
per process and learns at once, or a reader that looks at `/proc`. `cromd` beats in
`.lifelines.watch` with a generation number; a reader skips `/proc` only if that heartbeat is
fresh **and** the lifeline says this watcher already has the process in hand. That covers a
writer that dies before `cromd` has seen it, and a `cromd` that restarts. Answers to
`has_writer` and `writers` are remembered for 100 ms.

**Without `cromd`** the look at `/proc` is done between cycles by an input outside real
time (`Port::between_cycles`), and for a real-time input by the discoverer of the process,
every 100 ms while it has writers (a read of `/proc` can block for milliseconds on a process
being torn down, D-170). Inside the step the answer is what is already known.

**One place for between-cycle work.** All of it goes through `Cycle::between_cycles`, which
is called in **every** kind of wait: an inactive component, a clock driven by a simulator or a
recording, lockstep, and the system clock. It runs once per wait: what it does no longer
grows with the domain (the discoverer finds the writers, D-170), so it is not admitted by a
cost estimate any more.

**Worst case, measured.** `crom_bench_wcet` (package `crom_bench`) times `set` and `get` of a
string and of an image, and the start delay of a 1 kHz cycle, giving median, p99, p99.99 and
maximum. On a laptop with a `PREEMPT_RT` kernel at priority 80: the start delay has a maximum
of 523 µs idle and 553 µs with fifteen cores under `stress-ng`, the same as `cyclictest`
alone on that machine (481 and 597 µs). CROM adds no measurable latency; the limit is the
machine. `set`/`get` p99.99 is at most 12.5 µs for a string and 33 µs for a 320×240 image.
Each feature that touches the data path adds its row to this bench.

**Why.** A middleware that allocates or enters the kernel on the data path has an execution
time that depends on the state of the whole machine. Counting, rather than reviewing, is what
keeps the property true as the code changes.

**Rejected.** Checking for allocations and system calls by code review or documentation
only. Reading `/proc` on every `get` (it was the original implementation of `has_writer`).
Giving `cromd` real-time priority so that it detects deaths faster (D-80: it is outside the
data path and Zenoh's threads are not real-time code).

**Rules.**
- Any change to the data path keeps `no_alloc` and `no_syscalls` green. A new feature on the
  data path adds its own cases to both, and a row to `crom_bench_wcet`.
- Rediscovery, cleaning and anything that touches the file system happen in the discoverer
  of the process (D-170), never in the step nor on the thread of a real-time cycle; what a
  port takes from it, it takes in `Cycle::between_cycles`, reached from every wait.
- Between-cycle work is bounded; it must not grow with the size of the domain.
- No busy polling: everything wakes by event (D-31).

**Measures kept, and limits (Aud-7).** `crom_bench_wcet [rt] [seconds] --save DIR` writes a
measure as CSV: the processor, the kernel, whether it ran in real time, a note of the load
(`--note`), and a row per primitive in nanoseconds (p50, p99, p99.99, maximum). No machine
name: the repository is public. `--limits FILE` compares it with the most each primitive may
take (p99 and maximum in microseconds, either may be empty) and exits with 2 naming the row,
the figure and the limit; a row of the limits that the measure lacks is an error, so a
renamed primitive cannot switch a limit off. The measures are kept in `crom_bench/data/wcet`,
and the CI measures one second against `crom_bench/limits/ci.csv`: limits for a shared
machine and a debug build, p99 only, which catch a wait, a read of `/proc` or a system call
in the data path, not microseconds. A robot keeps its own limits next to its system.

**Status.** Implemented. Measurement on a robot with `PREEMPT_RT` is pending. The cycle
itself waits with an absolute `clock_nanosleep` (Aud-2, 8.2), pre-faults the stack of
real-time threads (Aud-3, 8.3) and counts what a real-time step allocates (Aud-4, D-139,
8.22).

### 5.11 Sealed memory: nobody else can write what a process writes (D-113)

Read-only mapping (D-3) stops a stray pointer. It does not stop another process **of the same
user** from opening a segment file for writing (a buggy program, a tool, an accidental
redirection), nor from truncating it, in which case every process that has it mapped dies
with `SIGBUS`. Sealed memory closes that. It answers open question A-15.

**Mechanism.** The writer creates the segment with `memfd_create` (anonymous memory, not a
named file), maps it for writing and **seals** it with
`F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_FUTURE_WRITE` (Linux ≥ 5.1). From then on the kernel
lets nobody, not even the writer, create another writable mapping, write through `write()`,
or change the size. The mapping the writer already holds keeps writing. Seals cannot be
removed. The data path is untouched: the same shared memory and atomic loads as before; only
how a segment is born and opened changes.

**How a reader finds it.** The slot's `.data` name (and `.hist`) in the domain directory is a
**symbolic link to `/proc/<pid>/fd/<n>`** of the writer. Listing writers, opening a slot and
all the tools work as before. A reader opens the link read-only, which the kernel allows to a
process of the same user. `cromd` is not involved.

Everything new is in `crom-shm/src/sealed.rs`. On opening, a reader checks that the link
leads to a memfd **created for that name** (`/memfd:crom:<slot>`), that it carries all
**three seals** (a missing seal is refused and reported as corruption), and that the process
in the link is the `writer_pid` of the header, so that a PID reused after the writer died
cannot lead to another process's memory. A link to a regular file, to an unsealed memfd or to
a memfd of another name is rejected.

**What is sealed.** The data and the history of every slot, the clock page and the trace
rings: everything with a single writer. **What stays a file**: the reader registry and hazard
segments, the status pages, the black-box ring, the mailbox and the control pages, because
they have several writers by design. Damage to those affects availability, not data: nobody
can change what a reader receives through them, and they are validated on every read.
Truncating one would still kill whoever maps it. This risk is accepted and stated.

**What can be promised** (to be said in these words in user documentation):

- against a **buggy** process of the same user: everything. It can neither write nor truncate
  another's data;
- against a **malicious** process of the same user: the kernel prevents it unless that
  process can debug the writer (`ptrace`, `process_vm_writev`); with
  `kernel.yama.ptrace_scope ≥ 1` only the process that launched the writer can;
- real isolation from a malicious process of the same user needs distinct users per process.

**Consequences.**
- A memfd lives while someone has it open or mapped. A connected reader keeps the last value
  of a dead writer. A late reader cannot open `/proc/<pid>/fd` of a dead process and does not
  reach its data: what the core already guaranteed (D-38) is now also a property of the store.
  `crom why` says that what the writer wrote went with it.
- A dead writer leaves a **dangling link**. It is treated as leftovers: a reader removes it
  when it finds it (between cycles), and so does an arriving writer. Orphan data needs no
  cleaning; the kernel frees it with its last user.
- Sealed memory **is not in `/dev/shm`**: it counts as process memory. In a container
  `--shm-size` no longer limits topics. `crom check` and `crom doctor` account for it.

**Fallback.** Without kernel support the store uses files, as before, and `crom doctor` says
that memory is unsealed. `CROM_SEAL=0` forces files. A system that declares rigour
(`closed: true`) can require sealing: `crom check` and `crom deploy` give an error if the
machine does not seal.

**Why.** Integrity checking (D-110) *detects* damage on the topics that declare it. Sealing
*prevents* it on all topics, at no cost on the data path.

**Rejected.** `cromd` handing out file descriptors over a socket: components must keep
working without the daemon. Sealing the multi-writer segments against truncation only
(`F_SEAL_SHRINK | F_SEAL_GROW`): considered and not taken; they stay files with the risk
stated.

**Rules.**
- Single-writer segments that others read are sealed. A new segment of that kind is born
  through `crom_shm::sealed`.
- A reader verifies seals, name and process before trusting a segment.
- Tests that damage a segment from outside run with files (`CROM_SEAL=0`).
- The three `unsafe` uses it added (`memfd_create`, `from_raw_fd`, `fcntl`) are encapsulated
  in the system module like the rest (D-89).

**Status.** Implemented. Not done: a test of `process_vm_writev` from a sibling process (a
kernel property; `crom doctor` reports `ptrace_scope`), and the cost of connecting through
`/proc` measured in `crom_bench`. After 1.0: one user per process in the units written by
`crom deploy`, which also isolates from a malicious process.

### 5.12 Files written atomically, in one place (D-116)

The control plane of the store is made of small files that several processes write and read:
tables, what `cromd` says about itself, requests. Each is written whole or not at all, through
one function: `crom_shm::files::write_atomic(path, bytes, Durable::{No, Yes})`.

- The temporary file is in the same directory and is named `<name>.<pid>.<n>.partial`, where
  `n` is a process-wide atomic counter. The name is unique across threads and processes.
- Permissions are explicit (0600 by default).
- With `Durable::Yes` the file and its directory are synced (the black box uses it).
- On any failure the temporary is removed. Orphan `*.partial` files of dead processes are
  swept when `cromd` starts.

**Why.** About fifteen places each wrote "temporary, then rename" in their own way, deriving
the temporary name from the extension. Names collided: three different files of `cromd` all
used `.cromd.partial`. With two writers at once, one renamed the other's temporary, or a file
ended up with the content of another. The general lesson is D-118: a structural problem gets
one designed mechanism, not a fix per site.

**Rules.**
- No file shared between processes is written other than through `crom_shm::files`
  (`write_atomic`, `update_atomic`, `Journal`, `open_log`). The guard `tools/one_way.sh`
  enforces it in CI.
- Never derive a temporary name from the target's extension.

**Status.** Implemented.

### 5.13 What happens when a component dies

The store must survive `kill -9` of any process without blocking or corrupting the others.
These are the consequences, each covered by tests with real processes:

| What the dead process left | What happens | Who does it |
|---|---|---|
| Its node, publishers and subscribers in the ROS graph | Withdrawn | `cromd` |
| Its endpoint records | Deleted | `cromd` |
| Forwarding of its topics to Zenoh | Stops | `cromd` |
| Its reader seat and the buffer it had pinned | Released; the writer was never blocked by it | `cromd`, or the writer when it finds the dead reader or closes |
| Its reader seat in a slot that closed before it was found dead | Its file removed: a seat whose slot incarnation (its registry) is gone is a leftover | `cromd`, by the topic, when it finds the reader dead |
| Its slot, if nobody reads it | Removed | `cromd`; with sealed memory the kernel frees the data and only the link is removed |
| Its slot, if somebody reads it | Readers that were attached keep the last value and see that the writer is gone; new readers do not get it. Removed when no longer read or when another writer arrives | `cromd`, a reader between cycles, or the arriving writer |
| Other writers of the same topic | Unaffected | by design |
| Its status page and trace ring | Deleted | `cromd` |
| Its lifeline | Marked, so readers learn without asking the kernel | `cromd` (pidfd) or a reader (`/proc`) |
| The clock, if it was the time source | The next component that starts recovers it | the core |

If `cromd` is what dies, Zenoh withdraws its announcements and the components disappear from
the ROS graph, but **they keep communicating with each other**. When `cromd` starts again it
announces them again from the records. Without a running `cromd`, cleaning is done by the
components themselves: an arriving writer removes the slots of dead writers of its topic,
and readers clean dangling links between cycles.

A process is identified by its PID and its start time (lifelines, sealed links, history
headers), so a PID reused by the kernel is not taken for the dead process.

A killed reader may still look alive (a zombie not yet reaped) when its writer closes or moves
(D-165): the writer frees the seats of the readers it finds dead as it closes, and the daemon,
when it finds the reader dead later, removes its seats in every slot of the topic whose
registry is gone. Unlinking the file of a reader that is still alive is harmless: its memory
stays mapped and its own removal finds nothing. Found by the stress bench (`kill_readers` under
load).

Two moments of a death are easy to misread, and are not: while a process is torn down,
opening the link to its sealed memory says "permission denied", not "not found"; a link to
the memory of a process that no longer runs is dangling whatever the kernel says, so the slot
is removed (an orphan that cannot be removed yet is tried again on the next scan, its error
said once). And a writer may end between a reader opening its sealed segment and checking
whose it is: the reader finds it gone (`NotFound`, as for a writer that left), not corrupt; a
live process whose link is not its memory is still corruption.

**Rules.**
- A dead reader or writer never blocks a live one.
- Everything a process leaves behind must be recognisable as leftovers by someone other than
  `cromd`.
- Every test with processes has a time limit and leaves neither processes nor files behind
  (D-29).

**Status.** Implemented.

### 5.14 Heavy data and zero copy (D-115, D-128)

Images and point clouds are megabytes; the design counts copies.

- **Writing in place.** `set()` encodes the message directly into a buffer of the slot.
  `set_with(fill)` (C `crom_out_set_with`) lends the buffer to a fill function, which is the
  path C++ and Python use for large fields; the store then publishes by swapping an index.
- **Reading in place.** A reader pins the buffer and reads it where it is. `view()` gives the
  message with its strings and byte buffers borrowed from shared memory (D-128, described
  with the reading API). A view in Python lends its bytes through the buffer protocol,
  read-only, so NumPy can wrap an image without copying.
- **Outwards.** `cromd` forwards only when an external subscriber exists. Samples of 16 KiB
  or more are **lent** to Zenoh without copying: the forwarder holds the pinned sample
  (`crom_shm::Held`) and Zenoh receives a foreign buffer with a deleter; the gateway does not
  take another sample from that writer until Zenoh gives it back. Smaller samples and history
  messages are copied, because below that size copying is cheaper than coordinating. Measured
  effect on large loads: 10 to 20 % lower median latency and less `cromd` CPU.
- **Inwards.** `cromd` writes what arrives directly into its gateway slot.

Measured between two CROM components on one machine: a 9.8 MB RGB-D point cloud in 1.1 ms.
The goal for the gateway, stated as a rule of the benchmarks, is that a message between a
CROM component and a ROS 2 node costs about what it costs between two ROS 2 nodes on
`rmw_zenoh`, at any size and in both directions; all figures are published, including those
where CROM is slower.

**Rejected.** Components publishing directly on Zenoh when there are external subscribers. It
would save the hop through the gateway, but it would break "only `cromd` touches the
network": one place that decides what goes out and comes in, applies security and per-hop
integrity, and keeps the Zenoh stack out of every real-time process. The gateway is the
boundary; it is made cheap instead. Zenoh's own shared memory towards local ROS 2 nodes was
evaluated and not needed.

**Rules.**
- A new path for data states how many copies it makes, and is measured with the bench.
- A lent buffer is not released before Zenoh says so; the fallback to copying must keep
  working.
- `cromd` joins Zenoh as a peer, like a ROS 2 node, not as a client behind the router.

**Status.** Implemented. A rate limit per external subscriber in the gateway (so that a
viewer at 5 Hz does not force serialising every point cloud) and GPU buffer handles (DMA-BUF)
as a kind of slot are ideas of the original design that are not implemented and not planned
for 1.0.

### 5.15 The format of the store and its version (D-114)

Shared memory is ephemeral: it is rebuilt when its processes start, so it has no past to
keep. The rule is **one version per domain**.

One number, `crom_shm::STORE_FORMAT`, summarises the formats of all segments (slot, history,
status page, control page, mailbox, trace, black-box ring, clock, lifeline, faults) and of the
messages of services laid on them (D-171), each of which has its own version listed by
`crom_shm::formats()`. The first process of a domain
writes the number into `.format`. A process of another format **does not join**, and says so
once, with the two numbers and what to do (stop the processes of the domain and start them
again). `cromd` obeys the same rule. A format left by processes that are all gone is taken
over by the next one (`crom::formats::join`).

Formats that outlive a run follow other rules, described with D-114: what is stored on disk
(black box, seals, descriptions, recordings) is always readable by newer versions; what
crosses between machines only gains additions; a program of the C interface runs with a
library of the same major and the same or a later minor (15.3). The table of all formats and versions is
`docs/formats.md`; the user-facing description of slot memory is `docs/memory.md`.

**Why.** Before this rule each segment had its own version and two different builds in one
domain failed segment by segment, with unrelated errors. One number gives one clear error.

**Rules.**
- Any change to the layout of a shared-memory segment, or to the messages of services, raises
  its version, raises `STORE_FORMAT`, and adds a line to the table in `docs/formats.md`. A test of `crom-shm`
  lists every segment with its version and fails otherwise.
- Do not add compatibility code between store formats; a domain runs one version of CROM.

**Status.** Implemented.

### 5.16 Messages that expire: `valid_for` at the writer (Aud-8)

The last value of a slot persists (5.6). For a reader that declares no `max_age` a
`/cmd_vel` written long ago was still what `get()` returned: freshness was a contract of the
reader only (D-6), and a ROS 2 node cannot declare it at all. Now an output can say how long
each of its messages is good for after it is published: `Options::valid_for(d)` in the code
(every language; C `crom_options_t.valid_for_ns`) or `valid_for: {/cmd_vel: 300ms}` in the
system file. With both, the shorter holds.

- The time counts from the **publication**, on the monotonic clock of the machine, not from
  the stamp of the message: a stamp in the past (a recording) does not expire it early.
- It is fixed per writer and lives in the slot header (`valid_for_ns`, slot format 6, with a
  local header check since slot format 8, D-166); a slot
  that grows keeps it.
- Every CROM reader on the machine applies it without declaring anything. An input keeps when
  the sample it took expires (write time plus `valid_for`). Outside a cycle `get` gives
  nothing once expired; in a cycle it is looked at when the snapshot is taken and holds for
  the whole step: the input is stale, the cycle is held as with `max_age`, and it counts for
  the `on_stale` reactions. What `drain` brought last is what `get` gives afterwards, for the
  same time. A binding that keeps a value asks `crom_in_expired`. Each message of a history
  carries its own write time, so a drain does not deliver one that already expired (D-166).
- The writer may stop publishing, block or die: the message expires all the same.
- `crom check` says it is an error when a message expires before its writer writes the next
  one (a `valid_for` shorter than the period of the writer).
- Readers on other machines and ROS 2 nodes do not apply it. The gateway announces it as the
  lifespan of the topic (13.9) and does not send a sample that has already expired; a ROS 2
  driver keeps its own timeout. The example `deadman` is a teleop whose operator lets go and a
  driver that stops.

**Why.** A command must not be acted on by a reader that forgot to declare its freshness.
The writer knows how long what it says is true; one declaration covers every reader.

**Rejected.** The stamp as the origin of the time (a replayed or simulated stamp would expire
messages at once). A safe value that CROM publishes when `valid_for` passes without a `set`
(it would need a thread of the writer's process and `cromd` for a dead process; left out of
1.0). Applying it on other machines now (the endpoint record carries it, so it can come
later).

**Status.** Implemented in every language.

### 5.17 The memory CROM takes, measured (Aud-26)

D-31 fixes budgets for the small machine: less than 1 MiB per component besides its data,
less than 10 MiB for the daemon. They are measured and guarded by tests that the CI runs on
every change (`crom/tests/budgets.rs`, `cromd/tests/budgets.rs`):

- A component costs about 30 KiB of its own (records, ports, what it keeps of its writers),
  measured with one input and one output, after the first component of the process made what
  a process makes once.
- The daemon at rest takes about 1.2 MiB of its own (heap and stacks, anonymous memory). What
  `ps` shows as resident (about 14 MiB) is mostly the code of `libzenohc` and of the C library,
  shared and dropped when memory is short. Its proportional share (PSS) depends on what else
  maps that code (about 7.5 MiB on a laptop, 12.8 MiB in a CI container), so the budget is the
  anonymous memory, the part that belongs to `cromd` whatever else runs; RSS and PSS are
  reported next to it.

**Rejected.** PSS as the budget of the daemon: the CI showed it moves with the machine, not
with `cromd`.

**Status.** Implemented. `docs/memory.md` gives the figures to users.

### 5.18 The data path only moves data (D-131)

**What.** Per message, in writing, waiting, reading and the gateway (both ways), CROM does
only this: wait on the futex, read or write the slot, and hand the message to Zenoh or take it
from Zenoh. Nothing else per message: no system call of supervision, no allocation, no lock
that does not protect the data, no counter with strong ordering (counters are statistics,
`Relaxed`).

**How.** Supervision goes at its own pace:

- Whether a writer is alive is known without looking (`writer_known_gone`, one atomic load)
  on every turn; `/proc` is looked at only when a wait ends without data, at most every
  `LIVENESS_PERIOD`, never when the daemon watches, and without allocating (path and text on
  the stack). The wait of an input (`In::wait`) uses the look it already had.
- The forwarder of `cromd` looked at `/proc` on every turn (a quarter of its CPU): now only
  when its wait ends empty. `Outflow` takes no lock and tells nobody when no simulator waits
  for it. Waiting on several slots builds its arrays on the stack (three allocations per wait
  before).
- Inwards (ROS 2 to CROM), a message is not walked or judged twice: the settling of the
  clocks of D-28 runs when what it reads changes (the smallest delay of a publisher, its
  clock, which clock its headers follow), and otherwise once per second; where a type has its
  headers (none, first, inside) is known once, and the message is walked only when stamps
  must move.

Measured with the same protocol before and after: CPU of the forwarder per message 14.6 to
8.6 µs (1 KiB at 1000 Hz); CPU of `cromd` per received message 27.6 to 25.6 µs, the rest
being Zenoh's. The test `waiting_for_data_does_not_allocate` guards it (24 allocations in 300
waits before).

**Why.** The machinery must not take time from the algorithms (3.3), and a middleware cannot
lose efficiency to its own instrumentation.

**Rejected.** Components publishing on Zenoh themselves when a topic is declared to need the
lowest latency (`direct`): measured, it saved tens of microseconds in a few cases, within the
noise, and was slower with large messages (the gateway lends shared memory to Zenoh without
copying); it would link `libzenohc` into every program, make two data paths, break "only
`cromd` touches the network" (5.14), and move the delivery to the network into the step, so
that `set()` would no longer take the same few microseconds. What it would have saved, the
wake-up of the forwarder, is addressed by D-134 (19.16).

**Rules.**
- A change to the data path says what it adds per message. Anything that is not moving the
  data goes to a thread or a moment of its own.
- Counters on the data path are `Relaxed`.

**Status.** Implemented.

### 5.19 Who joins is prepared off the real-time thread (D-170)

**Status.** Implemented. Found by the stress bench (D-164,
`rt_churn`, test `crom-stress/tests/rt_discovery.rs`); the same root as audit findings N07,
MEM-01, MEM-02 and I17.

**The problem.** When the set of writers or readers changes, the work of finding and mapping
them is done by whoever notices first, and that can be a real-time thread:
- **A reader** whose domain epoch changed reads the whole directory between cycles
  (`Directory::read`, cost proportional to the size of the domain) and maps the new writers.
  With 2000 topics in another process, a 1 kHz cycle with real time granted misses its
  deadline by up to 4.4 ms; the cost it learned then blocks the next attempts for up to a
  second, so a new writer of its input is unseen and its samples are lost.
- **A writer** maps the hazard segments of new readers inside `loan` (MEM-02, I17): opens,
  `fstat`, `mmap`, on the publishing path.
- **The trigger** of data ports takes a mutex shared with name lookups (N07), and following a
  remap rebuilds vectors on the cycle's thread.
- **A real-time input** reading a writer without help (an elastic one) retries without bound
  (MEM-01): lock-free, not wait-free, while 5.4 says real-time topics take a counted number of
  steps.

**Decision: one discoverer per process; the hot paths only swap.** Each process has one
discoverer, a `crom::Worker` started with its first port, that waits on the domain epoch
(a futex, no polling) and does all the work of a change: reading the directory, opening and
mapping new writers' slots and new readers' hazard segments, closing the ones that left. It
publishes, per port, an immutable table (the writers to read, or the readers to scan) with a
generation. Between cycles, a port compares the generation and, if it moved, swaps its table:
a pointer exchange, no system call, no allocation, no directory. The old table is released by
the discoverer. A writer's `loan` scans the readers of its current table; a reader that joined
is in the next table, within one change of the discoverer.

The trigger of data ports reads the topics of its table by index, without a lock; names are
asked to the discoverer's table, not under the step's lock (N07).

**Real-time inputs read writers with help.** A real-time input whose writer gives no help
(`fixed: false`) is an error at connection when the input's contract declares rigor
(`realtime: Required`, D-167) and a warning otherwise; `crom check` reports the pair before
running (MEM-01).

**Non-real-time cycles** use the same discoverer: one way to find writers, not two. A process
with no port has no discoverer.

**Cost.** The discoverer sleeps on the epoch and runs once per change of the domain; what a
cycle pays for a change is one comparison and, when it moved, one swap. 3.3 "Light"
is kept: nothing polls.

**What it replaces.** `Look::Idle` reading the directory, `idle_cost` and `IDLE_AT_LEAST`
(the admission of discovery work between cycles), `sync_readers` in `loan`, the trigger's
mutex for names, the per-port rebuilds of `DataWatch::follow`.

**Tests.** `rt_discovery.rs` without `#[ignore]` (no late cycle with 2000 topics elsewhere and
a writer replaced every 300 ms, debug and release); the quick `rt_churn` without `#[ignore]`;
`no_syscalls.rs` extended with readers joining and leaving and writers replaced during the
cycles (zero system calls in the step and between cycles of a real-time thread); a new writer
of a real-time input is read within one change of the discoverer; an elastic writer of a
real-time input is refused when declared, warned otherwise.

**Rejected.** Admitting discovery between cycles by a better cost estimate: the cost is
proportional to the domain and cannot be bounded on the real-time thread. One discoverer per
port: N threads for N ports, against "CROM is light".

**As implemented.**
- `crom_shm::discoverer`: the thread (`crom-discoverer`, a `Worker`) sleeps on two words of
  the counter of each domain, the slots and their readers (a word added for D-170, moved when
  a reader joins or leaves), on a bell that asks for a round and on its stop; it reads the
  directory once per change, whoever asks. It ends when it has no job left. Its jobs: a
  writer's table of readers (`crom-shm/src/writer.rs`), an input's writers (`crom/src/io.rs`)
  and the slots a sequence's triggers watch (`crom/src/data_watch.rs`).
- `crom_shm::exchange`: `Published` (two copies, read under a read lock that never waits,
  replaced by one thread) for a writer's table and the names of a trigger; an exchange of
  three places (`Giver`, `Taker`) for what a port takes and owns, its old list and what it
  dropped going back to the discoverer with the place it leaves.
- A reader pins only once its writer took it (the ack word in the registry, a bell in its
  header rings when the discoverer takes readers; store format 11). `Reader::connect` waits
  up to a second for it; the discoverer uses `Reader::register`, which does not wait.
- An input outside real time that sees the counter of the domain move waits, at most a
  second, for the discoverer to have seen it and for the writers it connected to take it:
  what a program reads right after a writer comes is what it read before (one way).
- `require_help`: a real-time input of cycles that require real time refuses a writer that
  gives it no help (`Error::Options` when it is readied, not read if it comes later), and
  says it otherwise; `crom check` reports the pair (CK-19 warning, CK-78 error).
- Measured (`crom-stress/tests/rt_discovery.rs`, release, 2000 topics in another process, a
  writer replaced every 300 ms, 1 kHz, 600 us of work, 6000 cycles): before, 8 to 11 late
  cycles a run, starts up to 3.9 ms late, and 4 or 5 of the 17 writers ever read; after, all
  17 read and 0 late cycles in most runs. The rare late cycle left (one in some runs, a start
  some 400 to 700 us late) is the jitter of the generic kernel of the machine under other load:
  the same run with no writer at all shows it too.

**Open.** Whether a fixed system (`closed: true`) freezes its tables at activation and refuses
changes, as the audit suggests for a strict profile; proposed after 1.0.

## 6. Reading and writing: the get/set model

A component communicates through **ports**. An input port (`In<T>`) reads a topic; an output
port (`Out<T>`) writes one. The model is deliberately not "publish and be called back": a
component looks at its inputs when it runs, takes the latest value, and writes its outputs.
Nothing calls into the component when data arrives.

### 6.1 The shape of the API (D-130)

```cpp
auto scan = component.connect_in<crom::sensor_msgs::msg::LaserScan>("/scan");
auto cmd  = component.connect_out<crom::geometry_msgs::msg::Twist>("/cmd_vel");

if (const auto * reading = scan.get()) { /* the latest value */ }
cmd.set(twist);
```

| | Rust | C++ | Python | TypeScript | Ada | C |
|---|---|---|---|---|---|---|
| Open for reading | `connect_in::<T>(name)`, `connect_in_with(name, options)` | `connect_in<T>(name, options)` | `connect_in(type, name, options)` | `connectIn(name, type)` | `Connect` (overloaded by `Input`) | `crom_connect_in` |
| Open for writing | `connect_out::<T>(name)`, `connect_out_with` | `connect_out<T>(name, options)` | `connect_out(type, name, options)` | `connectOut(name, type)` | `Connect` (overloaded by `Output`) | `crom_connect_out` |

The same pairing holds for the whole family: `connect_in_dyn` / `connect_out_dyn` (a type
known only by name), `connect_in_bytes` / `connect_out_bytes` and `connect_in_generic` /
`connect_out_generic` (already serialised CDR, see 7.12). A port connected from an activity
belongs to that activity (D-87).

**Why.** The reading side used to be a bare `connect`, next to `connect_out`, while the C
interface already said `crom_connect_in` and `crom_connect_out`. The asymmetry made the
reading side look like the default and the writing side like a variant.

**Rejected.** Keeping `connect` as a deprecated alias: there were no users yet, so everything
was renamed at once.

**Rules.**
- The reading side is always `connect_in*` and the writing side `connect_out*`, in every
  language that does not overload by type. Do not reintroduce a bare `connect`.
- A rename of this kind is reviewed by hand: a mechanical one catches unrelated `connect`s and
  misses references to the method that do not call it.

**Status.** Implemented.

### 6.2 `get()` returns a reference valid until the next read of that port (D-5)

`get()` returns the latest value of the topic, or nothing if there is none yet. What it
returns stays valid until the next call on the same port. The typed ports decode into a value
the port owns and reuses (no allocation in steady state, D-47); `view()` and the byte-level
ports point into the pinned buffer in shared memory.

In Rust the borrow checker enforces the lifetime. In C++ it is a documented contract. In
Python a view that is used after the next read raises `ValueError` (6.8). Inside a cycle the
value is the one of the snapshot taken when the cycle began (D-7), so two `get()` in one step
return the same value.

**Why.** Returning a reference into memory the port already holds is what lets a read cost
neither a copy of a large message nor an allocation.

**Rules.**
- A read never hands out memory whose lifetime the caller must manage.
- No call on a port may invalidate what a call on *another* port returned.

**Status.** Implemented.

### 6.3 Two ways of using a topic: state and events (D-40, D-51)

Topics are of two natures, and the verbs say which one is meant:

| Nature | Examples | Write | Read | Semantics |
|---|---|---|---|---|
| State | `/scan`, `/odom`, `/cmd_vel` | `set` | `get` | the last value; a new one overwrites it |
| Events | commands, `/rosout`, requests of a service | `set` on an output with `history` | `drain` | every message, in order, once; loss by overflow is a visible gap in sequence numbers |

D-40 first proposed a second writing verb, `push`, for events. When history arrived (D-51) it
turned out that it was not needed: the difference is in how the output is declared
(`Options::history`) and in how the input is read (`drain`), not in the call that writes.

`get()` is not a queue. If two writers publish between two reads, or one writer publishes
twice, `get()` delivers only the last. A component that needs every message drains. The
`listener` examples and `crom topic echo` use `drain()` for this reason.

**Why.** Most data in a robot is state: the consumer wants the newest value, and a queue of
old ones only adds latency. Events are the exception and say so in their declaration.

**Rejected.** Renaming `set` to `send` or `publish`. `set` says what happens (it overwrites);
`send` and `push` promise a delivery that a last-value topic does not give. A separate `push`
verb: one more concept with no behaviour of its own.

**Rules.**
- No new writing verbs. An event topic is an output with history.
- Loss is never silent: a reader that drains learns what it missed from the sequence numbers,
  per writer.

**Status.** Implemented.

### 6.4 `get` and `drain` are two separate reads (D-86)

Each source (each writer of the topic, as seen by one input) has a single cursor: the one of
`drain`. Reading the latest value, by `get()` or by the snapshot of a cycle, does not move it.
A `drain` delivers every message exactly once, including one that `get()` has already
returned.

**Why.** The earlier rule was "`get` and `drain` take from the same place". Under it, the
snapshot taken at the start of a cycle marked as delivered the latest message of each writer
and everything before it, so a `drain` inside the step lost whatever had arrived between two
cycles. The smallest failing case was two messages and a `drain` that returned nothing.

**Accepted limit.** If a writer leaves, what `get()` read and no `drain` fetched is lost for
`drain` once the source is forgotten.

**Rules.**
- `get` must never advance the `drain` cursor.
- A port is normally used one way: `get` (or `view`) for state, `drain` for events.

**Status.** Implemented.

### 6.5 How to know whether there is new data

| Call | Meaning |
|---|---|
| `updated()` | a sample has arrived since the previous read (inside a cycle: since the previous cycle) |
| `info()` | the `SampleInfo` of the value in hand (the one the input accepted, D-166): `seq` (per writer, from 1), `stamp` (origin, in the domain clock), `writer` |
| `age()` | how old the value in hand is, by the domain clock; none for a stamp ahead of the clock or a value of before the clock started again (D-166) |
| `get_fresh(max_age)` | the value only if it is at most that old; the manual check |
| `set_max_age(...)` / `max_age` | declares the freshness contract of the input (D-6) |
| `drain(f)` | every unseen message, each with its `SampleInfo` |
| `wait(timeout)` | sleeps until there is new data; **refused inside a step** |
| `refused()` | how many samples the input discarded: failing the integrity check (D-110), a damaged header, or one that could not be decoded (D-166) |
| `readers()` on an output | how many readers the output has |
| `has_writer()` / `writers()` | whether, and how many, writers the topic has (remembered for 100 ms, D-47) |

A view is a read like `get()`: after `view()`, `updated()` is false.

**Rules.**
- A step looks; it does not wait. `wait` inside a step returns `Error::WouldBlock`
  (`CROM_ERR_WOULD_BLOCK`) without doing anything (D-56).
- Ages and freshness use the **domain clock** (D-25, D-59), so that pausing a simulator does
  not make data stale. Deadlines use the monotonic clock.

**Status.** Implemented.

### 6.6 Freshness is a contract, not a manual check (D-6)

An input can declare `max_age`: the oldest value its component accepts. In Rust and C++ it is
`set_max_age`; in Python the attribute `max_age` (seconds); in the system description it is
declared per input. The runtime enforces it at the start of every cycle: if an input with a
contract has no value, or its value is older than `max_age`, **the step is not run**. The
cycle is *held*, the fact is counted, and `crom ps` shows the cycle as `held` with the name of
the input.

Consequence: inside a step, an input with a contract always has a value that meets it. User
code needs no defensive checks and cannot forget them.

What happens when the condition persists is declared, not coded (D-82):
`Schedule::on_stale(reaction, after)` with `Warn`, `Deactivate`, `Fault` or `Stop`, applied
after `after` consecutive held cycles. With nothing declared the default is a warning on the
console, at most once every 10 seconds per streak, and the cycle keeps being held. The
original design named the policies `hold`, `degrade` and `safe_stop`; what is built is `hold`
as the behaviour of the contract and the four reactions as the policy.

A freshness contract holds back **its own** activity only (D-87). Freshness between machines
relies on the common timeline (D-27); freshness of data from an external ROS 2 node is judged
by its arrival stamp (D-28).

**Why.** Consuming stale data silently is a classic failure of robot software: the sensor
stopped, the last value is still there, and the controller keeps acting on it. Making
freshness part of the declaration of the input turns it into something the runtime can
enforce, `crom check` can verify against the rate of the producer, and the tools can show.

**Rejected.** Leaving freshness to a check in user code (`get_fresh` exists for programs
without a cycle, but it is the manual form, not the contract). A new callback when data goes
stale: the reaction is a declared policy.

**Rules.**
- A step never runs with an input that violates its declared contract.
- A sample that is discarded (damaged, D-110) refreshes nothing: freshness reacts by itself.
- A new reason to distrust a value is expressed as "the value did not arrive", so that the
  existing contract and reactions handle it. Do not add parallel reactions.

**Status.** Implemented. The contract is opt-in per input; a reader that declares nothing
accepts any age; an output that declares `valid_for` closes that gap from the writer's side
(Aud-8, 5.16).

### 6.7 The per-cycle snapshot (D-7)

When a cycle begins, the core fixes the inputs: for the whole step, `get`, `view`, `updated`
and `info` return what was there at that instant. A typed input decodes and accepts its new
sample when the cycle begins, before the freshness contract is judged (D-166): a sample that
cannot be decoded is refused there and the step reads what the input had. Time is fixed the same way (`ctx.now()` is the instant the cycle
began), parameters are a single value during a step of the main cycle, and a TF buffer is a
port that changes only between steps. The byte-level input remembers the sample a cycle took
and nobody read, so that a language binding that reads later does not lose it.

**Outputs are published at `set()`.** The original text of D-7 also said that outputs become
visible when the step ends. That part was considered and **discarded**: publication is
immediate. In a sequence or an ordered schedule this is what lets a later stage see, in the
same period, what an earlier stage wrote (D-49).

`drain` inside a step reads the live topic, not the snapshot: it delivers everything that has
arrived up to the call (D-86).

**Why.** With a snapshot, what a step computes depends only on its inputs at one instant.
That is what makes execution reproducible: inputs can be recorded and replayed, and a system
can run in lockstep with a simulator or a recording with bit-identical results (D-62).

**Rejected.** Publishing outputs at the end of the step: it requires holding the loans of the
store across the step, delays data that an ordered next stage needs in the same period, and
was not judged worth it. The related option of publishing exactly at the deadline (logical
execution time) is not implemented.

**Rules.**
- Nothing may make an input change in the middle of a step. A new kind of port takes its
  snapshot at the start of the cycle like the others (the pattern followed by TF buffers,
  `Shared` readers and parameters).
- The snapshot is taken without system calls or allocations (D-47).

**Status.** Implemented for inputs. Publication at the end of the step: discarded.

### 6.8 Views without copy, and writing once from Python (D-128)

**Views.** `In::view()` gives the latest message without copying its large parts. The
generators emit a view type wherever a type has something to lend:

- Rust: trait `Viewable`, `TView<'_>` with `&str` and `&[u8]`; hand-written for `Image` and
  `PointCloud2`.
- C++: `T::View`, with `std::string_view` for strings, `crom::cdr::Bytes` (pointer and size,
  with `to_vector()`) for byte buffers, `Contained::View` for nested types. A type with
  nothing to lend has `using View = T;`.
- Python: byte fields are `crom.BytesView`, which reads like `bytes` and lends its memory
  through the buffer protocol, always read-only.

Sequences of numbers other than bytes are copied in every language, for alignment. Strings
are copied in Python. A `wstring` is always copied (7.8).

A view is stable until the next call on that input. In Python the next call releases the
views; using one afterwards raises `ValueError` instead of reading memory that is no longer
the port's. If something built from a view is still alive (a NumPy array made with
`frombuffer`), the input raises `crom.Error` and does not go on; closing the input in that
state does not destroy the handle either: **a leak is preferred to an array that points at
memory that is no longer ours**. A view can be published again as it is, so an image relay
copies once.

No new C function was needed: views read with `crom_in_latest`, which already lends a pointer
into shared memory.

**Python writes once.** Writing a large message from Python used to copy it up to four times.
Now the encoder keeps large fields without copying them: byte fields of 128 KiB or more, and
numeric arrays that already have the wire shape (contiguous, one dimension, same element
type, little endian, as NumPy arrays are). If a message has such a field, `Out.set` publishes
with `crom_out_set_with` and one fill function copies each field once, straight into shared
memory; it is called again if the slot has to grow. Below the threshold the old path stays,
because lending has a fixed cost of about 3 µs. Measured: 1 KB and 5 KB messages unchanged
(4.3 µs); 1 MB from 1045 µs to 25 µs; a 9.8 MB RGB-D image from 15.6 ms to 0.74 ms.

**Rules.**
- An input is read with `get` or with `view`, not both.
- A view never outlives the next call on its input, and a language that cannot guarantee it
  statically must detect misuse rather than read freed memory.
- Thresholds that keep the simple path for small messages are part of the design ("simple by
  default"); change them only with measurements.

**Status.** Implemented in Rust, C++ and Python. Ada's `Get` copies the message; it has no
views.

### 6.9 Integrity of what is read (D-110)

A topic can declare an integrity check (`Options::integrity()`, or `integrity:` in the system
description). The writer stores a CRC-32C of the topic identity, sequence number, stamp,
length and bytes in the buffer header; the reader verifies it when it takes its snapshot. For
the get/set model the consequence is one rule: **a sample that fails the check does not
arrive**. It is not delivered, not decoded, counted in `refused()`, and it refreshes nothing,
so the freshness contract (6.6) reacts if the damage persists. The full design is under
D-110.

### 6.10 What get/set does not cover, and where each is solved

| Need | How it is solved | Decision |
|---|---|---|
| Every message matters | an output with `history` and `drain()` | D-51, D-86 |
| Request and reply | services over hidden topics with history (the requests, and a reply topic per client); the server serves in its step, the client asks and looks for the answer later; no callbacks | D-52, D-56, D-171 |
| Long tasks with feedback | actions, the ROS 2 protocol over services and topics | D-55, D-56 |
| Configuration | parameters declared with type and limits, served between cycles | D-54, D-60 |
| Transforms | a TF buffer per component, a port that never waits | D-57 |
| Time | the domain clock, the same with real, simulated or replayed time | D-25, D-59 |
| State shared between threads of one component | `Shared`, `Mailbox`, `Guarded` | D-87, D-98 |
| Record and replay | `crom bag`, MCAP | D-58, D-62 |
| Already serialised data of any type | generic ports | D-94, D-125 |

All of them are built on slots, the snapshot and the rule that a step never waits. None adds
a callback.

### 6.11 Skew between inputs: bounded by freshness (Aud-10)

Freshness bounds the age of each input on its own. The audit asked whether two inputs used
together (a scan and an odometry, two cameras) also need a contract on how far apart in time
they are. They do not get one: with `max_age` d on each input, all of them were published
within d of each other when the snapshot is taken, so the bound is already there. Aligning
sensors more finely, to a common instant, is what `message_filters` of ROS 2 does, and it is
used alongside (13.1).

**Rejected.** A `max_skew` in the schedule of a cycle over named inputs, held like a stale
input: one more field in every language for a bound that `max_age` already gives.

**Status.** Discarded, with this reason; `docs/features.md` says it to users. Expiry of
outputs (Aud-8) also changes what `get()` returns for readers without a contract: see 5.16.

### 6.12 A value is accepted whole, or not at all (D-166)

**Status.** Implemented. Accepted by fmrico (2026-12-25). From the independent audit of
2026-12-24 (I01, MEM-07, I18, I19, I06, I07, TIME-01, I20, I09, MEM-04) and its verification
on `e15cd32`.

**The problem.** What an input holds is four things that must belong to the same sample: the
value, its `SampleInfo` (writer, sequence, stamps), its expiry (`valid_for`, 5.16) and the
topic it was read from. Today each is updated at a different moment, so they can describe
different samples:
- `RawIn::take` consumes a sample and sets the expiry before the value is decoded. A sample
  that does not decode keeps the old value with the new expiry: a stale command comes back to
  life (I01). With a second writer that has no `valid_for`, the old value never expires.
- In a cycle, `Snapshot::state` judges freshness on the pending sample before it is decoded,
  so a malformed sample makes a cycle with `max_age` run on the old value.
- The bindings keep their own cache: `last` changes before decoding, `take` and `drain` do not
  update `get`, and a remap, theirs or one made from outside (`crom remote remap`), does not
  clear it (I18, I19). `crom_in_topic` keeps the old name.
- `view()` does not look at the expiry; `drain` delivers events that already expired (I07) and,
  with the clock going back, two messages of one writer in the wrong order (I06).
- A stamp from the future has age zero (TIME-01): design rule 10.4 says a component "does not
  keep a stamp from the future", and the core did.
- A positive `valid_for` that rounds to zero nanoseconds means "no limit" (I20).

**Decision: one acceptance, in the core, in two phases.**
1. **Candidate.** Taking a sample (`get`, `take`, `drain`, the cycle's snapshot, `view`) gives
   a candidate: the bytes, their `SampleInfo`, the expiry computed from that sample, the topic
   generation. Nothing the port holds changes yet; the sample is consumed (it is never offered
   again), as today.
2. **Accept or reject.** A decode that succeeds accepts the candidate: value, info, expiry and
   topic generation are replaced together. A decode that fails rejects it: the port keeps what
   it held, with *its* expiry, and counts the refusal, as a sample with a wrong check already
   does (6.9, "refreshes nothing"). The error goes to the caller as today.

The cycle's freshness (6.6) is judged on accepted values only: the snapshot accepts its inputs
before the step decides whether to run, so `max_age` and `on_stale` see what the step will
read.

**The bindings keep no state of their own.** A binding asks the core for the value it accepted.
Where it must decode (its own types), it uses the same two phases through the C ABI:
`crom_in_take` gives the candidate, `crom_in_accept` or `crom_in_reject` ends it, and
`crom_in_fresh`, `crom_in_age`, `crom_in_info` and `crom_in_topic` speak of the accepted value.
Each input carries a **binding generation**, bumped by the core whenever what the port is bound
to changes (its own remap, a remap from outside, a reconnection); a binding compares it at
each read and drops its decoded copy when it changed. `drain` accepts each event the same way,
and the user's callback runs after acceptance in every language.

**Time.** An age is never negative by accident: a stamp later than *now* by more than the
declared clock uncertainty (D-27, zero locally) is `InvalidTime`, not fresh, and is counted.
When the domain clock changes epoch (a reset, a jump back), every input forgets the freshness
it had: values are kept and flagged stale until a sample of the new epoch arrives.
`drain` gives the events of one writer in sequence order and merges writers by monotonic write
time, as `get` already chooses the newest; each history entry carries its own write time, so
an event that expired is not delivered as data (a history read that wants it asks for it).

**Durations.** One conversion, in the core, for every duration that crosses an API
(`valid_for`, `max_age`, periods, deadlines): a positive value that rounds to zero, a negative
one, NaN or infinity is an error, in every binding (I20, and the analysis side in D-167).

**Integrity of the header (MEM-04).** The end-to-end check of 6.9 covers topic, sequence,
stamp, length and bytes. The fields that decide expiry locally (`write_mono`, `valid_for_ns`)
and the writer's generation get a local header check written with them, so a corrupted header
cannot make a value live longer.

**Declarations read from the domain (I09).** The tables of `valid_for` and `integrity:` that a
process reads from the domain are absent, valid or damaged, never "damaged, so empty": a
damaged table is an error at the opening of the port that needs it, with its path, and nothing
is memorised from a failed read.

**What it replaces.** The binding caches (Python, C++, Ada, TypeScript), the `last`/`value`
split of the TypeScript port, the separate expiry update in `RawIn::take`, the freshness on
pending samples in `Snapshot::state`.

**Tests.** Each audit probe becomes an assertion, in Rust and through every binding: A valid,
expired, then B malformed (a stale value never comes back); B from a writer without
`valid_for`; ten bad samples then a good one (accepted, with its own sequence and age); a
malformed sample with a correct check; take, drain and remap followed by `get`; a remap from
outside; a stamp 10 s ahead; a clock reset; `drain` after the clock went back; `valid_for` of
0.1 ns.

**Rejected.** Fixing each binding's cache: the same defect would come back with the next
binding. Clearing the value on any decode error: a single malformed sample would erase a valid
command that has not expired.

**As implemented.**
- Core (`crates/crom/src/io.rs`): `RawIn` keeps `Accepted` (information, expiry, clock epoch)
  and a binding generation; `RawIn::candidate` gives a `Candidate`, `accept` and `refuse` end
  it. `Typed<V>` is the one reading of `In<T>` and `DynIn` (get, drain, the picture, view);
  `BytesIn` accepts what `take` and `latest` hand out and `BytesIn::reject` puts back what it
  had (inside a step the input then has no value for the rest of it); `drain_decoding` is the
  drain of code that decodes. A refused sample is remembered per writer (`declined`) and not
  offered again by `take`, `latest` or `drain`. Freshness, age and the contract are judged on
  `Accepted`: `PortState::InvalidTime` holds a cycle like a stale input; `invalid_times()`
  counts, and the refusals' teller says them (Kind `Late`). `CLOCK_UNCERTAINTY_NS` is zero:
  the gateway already stamps what comes from outside at most at its arrival (D-28).
- Header check (`crom-shm`): `BufHeader.meta` = `header_check(seq, write_mono, valid_for_ns,
  nonce)`, written by the writer, checked by the reader (`Sample::intact`, refusal `Header`);
  history records carry `Written { mono, meta }`. Slot format 8, history 3, store format 9. A
  reshape copies only intact history records and seals them again. The gateway does not send a
  history record that expired or whose header is damaged.
- Durations: `crom::lasting(seconds, what)`, C `crom_duration_ns(seconds, what, &ns)`; the
  bindings convert `valid_for`, `max_age`, periods and deadlines through it (C++ and Ada check
  their integral and fixed-point values through it too). Waits keep their own rule (D-118:
  infinity is no limit).
- Tables: `validity::declared` and `integrity::declared` return an error with the path of a
  damaged table or seal; the error of the port being opened (`Error::Options`); only a good
  read is kept.
- C interface, ABI 1.14: `crom_in_settle(input, refuse, &info, &available)` ends what
  `crom_in_take` or `crom_in_latest` handed out (refusing it, or accepting it) and gives what
  the input holds; any other call accepts it, so a program written for 1.13 that does not
  decode keeps working. `crom_in_drain_each(input, decode, user, &count)` with
  `crom_decode_fn` (`CROM_OK` accepts). `crom_sample_info_t.generation` (40 bytes).
  `crom_in_topic` is made again when the generation moved. Eight `unsafe` more than the budget
  of crom-sys (608: two per new function, the call of the decoder, the type `crom_decode_fn`),
  awaiting fmrico's OK.
- Bindings: each keeps only the decoded copy, keyed by (generation, writer, sequence) from
  `crom_in_settle`; `info`, `age`, freshness and expiry come from the core, and so do the
  counts of refusals and invalid times and the freshness contract (`crom_in_refused`,
  `crom_in_invalid_times`, `crom_in_max_age`: `refused`/`invalid_times`/`max_age` in every
  language; the copies of `max_age` the bindings kept are gone). A drain's callback
  runs once the decode accepted the sample; what it raises does not change the acceptance.
- Removed: the caches of `last`/`info` in Python, C++, Ada and TypeScript and the `last`/`value`
  split of TypeScript; `RawIn::take`, `take_borrowed`, `note_expiry`; `Snapshot::pending`,
  `In::settle`, `DynIn::settle` and the freshness on pending samples; `Clock::age_of` (age zero
  for a stamp ahead); `_positive_ns` and the binding-side conversions of durations.

## 7. Interfaces: message types

An **interface** is the definition of a message, a service or an action. CROM uses the
interface definitions of ROS 2 as they are, computes the same type hash, encodes with the
same CDR, and generates its own native types for each language with one generator. A ROS 2
node and a CROM component exchange the same bytes under the same type name.

### 7.1 The source is ROS's `.msg`, `.srv` and `.action`, unchanged (D-8)

A CROM interface package **is** a valid ROS 2 interface package. CROM reads the definition
files that ROS 2 interface packages install (from binary packages as well as from a
workspace); nothing else of those packages is needed.

The original design reserved comments of the form `# @crom ...` for extensions (bounds,
units, ranges) that `rosidl` ignores. No such annotation is implemented. Bounds are those the
IDL already expresses (`string<=N`, `T[<=N]`, `T[N]`).

**Why.** The interfaces of the ROS ecosystem are its common language. Reusing them unchanged
means every existing message works, and nothing has to be converted at the boundary.

**Rules.**
- Never require a change to a definition file that `rosidl` would not accept.
- An extension, if one is ever added, must be invisible to `rosidl` and must not change the
  type hash.

**Status.** Implemented. Annotations: not implemented, not planned for 1.0.

### 7.2 One generator, `crom-idl`, written in Rust (D-9, D-43)

The crate `crom-idl` has one parser and one model of the interface definitions, and one
back end per language: `crom_idl::rust`, `cpp`, `ada`, `ts`, and the JSON description that
Python and TypeScript build their codecs from. It has no third-party dependencies (its own
SHA-256 and JSON), uses no Python or template engine at build time, and there is no
type-support library per middleware.

The languages **do not wrap Rust objects**. In the store there are CDR bytes and a type
hash; each language has its native type with its own encoder and decoder. Wrapping would take
`std::vector` and `std::string` away from the fields of a C++ message.

How each language reaches the core is fixed by D-43: the C interface (`crom-sys`,
`libcrom_c`) carries messages as CDR bytes and the language on top provides the types. C++
is headers over the C interface. Python uses `ctypes`, not a compiled extension: with a
compiled extension dozens of crates would have had to be packaged for the buildfarm, while
with `ctypes` the package is pure Python over `libcrom_c`.

**Why.** One generator means one reading of the definitions, so the languages cannot drift
apart, and the build needs nothing beyond `cargo` and the system compiler (D-30).

**Rejected.** Using the `rosidl` generation pipeline (Python, templates, a type support per
middleware): it would tie CROM's build to it and to its data layout. A generator per language
written in that language.

**Rules.**
- A new language adds a back end to `crom-idl` and adapts the C interface. It does not add a
  parser or a second model.
- No logic in the bindings: what a type needs at run time comes from the core (D-88).
- The C header is written by hand and a test checks that it declares everything exported.

**Status.** Implemented.

### 7.3 The type hash is that of ROS 2 (D-10)

CROM computes the RIHS01 hash of every type exactly as ROS 2 does. It is a condition for
interoperability: the hash is part of the Zenoh key under which `rmw_zenoh` publishes a
topic, and it identifies a slot in the store.

A test compares, on every run, the hash `crom-idl` computes with the one ROS 2 gives for all
installed interfaces, including the types they reference.

**Rules.**
- Any change to `crom-idl` keeps the hashes bit-identical to those of ROS 2. The test stays.
- A reader and a writer of a topic with different hashes do not connect; the error names both
  types.

**Status.** Implemented.

### 7.4 What is in memory: CDR (D-23, D-34)

The store holds each message as **CDR bytes**, the encoding ROS 2 uses on the wire, with its
header. Typed ports encode on `set` and decode on `get`; the encoding is done directly in the
buffer of the slot, and decoding reuses the memory of the previous value (D-47). The gateway
forwards the bytes untouched in both directions.

D-23 answered open question A-3 with a different representation: an own flat layout (fixed
part, table of offsets, variable tails aligned to 64 bytes) giving access to any field in
constant time, with CDR produced only at the gateway. The first version stored CDR as a
provisional step (D-34) and the flat layout was never built. Everything since assumes CDR in
the store: the C interface, generic ports, recording, `Shared` and `Mailbox`, the integrity
check, the lending of buffers to Zenoh. Views (6.8) give in-place access to the parts where
copying is expensive, which were the main argument for the flat layout.

**Why CDR stayed.** The same bytes serve the store, the gateway, the recorder (MCAP with the
`ros2` profile) and every language; nothing is converted at the boundary, and a tool can read
any topic knowing only its type name. The cost is that reaching a field after a
variable-length one means walking the message, which generated decoders do once per read.

**Rules.**
- Do not assume a flat layout anywhere. What a slot, a history record, a `Shared` or a
  `Mailbox` holds is CDR with its header; bytes without a CDR header are rejected.
- A type that exceeds the capacity of a fixed slot is an error in `set`, visible and counted.
- A decoder never leaves a half-written value: it decodes into a spare and swaps on success.

**Status.** CDR in the store: implemented. The flat layout of D-23: not implemented; it is
not planned for 1.0.

### 7.5 One way for interfaces: generated once, in a package that installs them (D-63)

The principle is that the types of an interface package are generated **once, at build time,
in one package that installs them**, and everybody else uses that. A type generated twice in
two packages is two types to a compiler.

**Who generates.**
- A package with its own interfaces calls the macro in its `CMakeLists.txt`.
- For an interface package CROM does not control (those of ROS 2), a **companion package**
  `crom_<pkg>` generates and installs its types. A companion is a `package.xml` and a few
  lines of CMake; it copies no definition file:

```cmake
cmake_minimum_required(VERSION 3.16)
project(crom_std_msgs NONE)
find_package(ament_cmake REQUIRED)
find_package(crom_idl REQUIRED)
crom_interface_package(std_msgs DEPENDS builtin_interfaces)
ament_package()
```

- The companions of the usual ROS 2 interface packages live **inside the CROM repository**,
  in `crom_interfaces/`, one directory each (`crom_std_msgs`, `crom_geometry_msgs`,
  `crom_sensor_msgs`, `crom_nav_msgs`, `crom_tf2_msgs`, `crom_rcl_interfaces`,
  `crom_lifecycle_msgs`, `crom_action_msgs` and others).

**The macro.** The package `crom_idl` provides `crom_interface_package(<pkg> DEPENDS ...)`.
It runs `crom generate cpp --package <pkg>`, which generates all the messages, services and
actions of that package and only those, and reports which other packages contain types they
use. The macro requires `DEPENDS` to be **exactly** that list, no more and no less. Headers
are installed under `include/crom_interfaces/` and the package exports the CMake target
`crom::<pkg>`:

```cmake
find_package(crom_sensor_msgs REQUIRED)
target_link_libraries(my_node crom::crom crom::sensor_msgs)
```

The earlier per-executable macro `crom_generate_interfaces(target ...)` no longer exists.
`crom_cpp_generate_for_tests` remains, private to the tests of `crom_cpp`, because a
companion depends on `crom_cpp` and the dependency cannot go the other way.

**State per language.** The principle is applied in C++ and Rust. Ada still generates per
program, and Python and TypeScript build their types at run time:

| Language | How a program gets its types today |
|---|---|
| C++ | companion packages, target `crom::<pkg>` |
| Rust | companion crates `crom_<pkg>`, generated by the same macro (`crom generate rust --package`) and installed as source in `share/crom_<pkg>/cargo`; `crom_cargo_args()` points cargo at the crates the program's `Cargo.toml` uses and those they contain, also under the ROS 2 name (`std_msgs = { package = "crom_std_msgs" }`). Services and actions carry a type that is a `crom::Service` or `crom::Action`. `crom::msg` keeps only what the core encodes itself; hand-written types for the tests of the core are in `crom::testing::msg` (D-136) |
| Python | classes built on demand at run time from the description the core gives (`crom.message('pkg/msg/X')`, `crom.service`, `crom.action`); no build step |
| Ada | `crom_ada_add_executable(<name> <main.adb> TYPES ...)` generates at configure time, each type already instantiated (`<Package>.<Type>.Topics`, `<Package>.<Name>_Service`, `<Package>.<Name>_Action`) |
| TypeScript | codecs from the core's description at run time; `crom_ts_add_program(<name> <main.ts> TYPES ...)` generates only static types |

D-63 planned one Rust crate per interface package (installed as source, since Rust has no
stable ABI), Python modules under a prefix (the import name of ROS cannot be reused, because
ROS owns `site-packages/<pkg>`), and the same for Ada. In Python and TypeScript the run-time
construction from the core's description is by design the single source, so there is nothing
to duplicate.

**Why.** Before this decision there were hand-written Rust types, C++ and Ada types
generated per executable and Python classes made at run time: three approaches, and two
libraries of one workspace could each generate `sensor_msgs` for themselves.

**Rejected.** A separate repository for the companions: it made CROM's own examples depend on
a second clone and created a dependency across repositories. Generating in every consuming
package (the original D-9): duplicated types and build time.

**Rules.**
- Nobody but the interface package or its companion generates C++ types for a package.
- A companion's `DEPENDS` is exact; the macro checks it.
- When generated output changes, verify from a clean build directory: stale headers have
  hidden a failure that only showed in CI.
- Libraries whose headers include `rclcpp`, `tf2_ros` or `message_filters`
  (`tf2_geometry_msgs`, `pcl_conversions`) cannot be used in a component that does not link
  ROS 2; the math-only `tf2` can. A port needs its own small conversions with the same names.

**Status.** Partly implemented: complete for C++ and Rust; the equivalent for Ada is not
done, and it is not on the list of work for 1.0.

### 7.6 C++ types next to those of ROS 2 (D-93, D-128)

CROM's C++ types have the names they have in ROS 2, inside `crom::` and under `crom/`:

```cpp
#include "crom/sensor_msgs/msg/laser_scan.hpp"
crom::sensor_msgs::msg::LaserScan scan;
```

They are plain structures with the same fields (`std::string`, `std::vector`, `std::array`),
`SharedPtr`/`ConstSharedPtr`/`UniquePtr` aliases, constants and default values, and their CDR
encoder and decoder.

D-63 first gave them exactly the ROS 2 names and include paths, with an `#error` if both
were included. D-93 moved them into `crom::` so that one program can use `rclcpp` nodes and
CROM components together: with identical names, two definitions in one file are a compile
error and in two files of one binary a silent violation of the one-definition rule.

**Conversions.** When the ROS 2 package is installed, the generator also emits
`crom/ros/<pkg>/<kind>/<name>.hpp`, which includes both types and specialises
`crom::ros_detail::Ros<T>` and `CromOf<R>`. `crom/ros_convert.hpp` then gives `crom::to_ros`
and `crom::from_ros`: a field-by-field copy, nested messages and sequences included. It is
compiled only if included; CROM does not depend on `rosidl`.

**ROS 2 types directly in typed ports (closes A-22).** `connect_in<T>` and `connect_out<T>`
accept a `rosidl` type. A trait `detail::Wire<T>` maps it to its CROM type through `CromOf<T>`,
which exists only if the `crom/ros/...` header is included. The port uses the type name of
the CROM type, so the topic, the type in the graph and the type check are the same for
everybody. `In<T>` decodes the CROM type and converts with `to_ros`; `Out<T>::set` converts
once with `from_ros` and encodes. A ROS 2 type without its header is rejected at compile time
with a message that says what to include. The example is `ros_types_cpp`.

**Why CROM keeps its own types.** They are built for the data path: decoding in place
without allocation (D-47), a known largest size (7.9), views (6.8). The conversion costs one
copy and is paid only at the boundary with code that needs the `rosidl` structure.

**Rejected.** Serialising with the ROS 2 type support directly into the slot: faster for
large messages, but it would tie `crom_cpp` to `rosidl_typesupport_fastrtps_cpp`.

**Rules.**
- `crom_cpp` and the generated types depend on nothing of ROS 2. Anything that needs `rosidl`
  is in a header that is compiled only when the program includes it.
- The type name on the wire and in the graph is always the ROS 2 name, whatever C++ type the
  port was declared with.

**Status.** Implemented.

### 7.7 Generated types per language (D-43, D-45, D-120)

| Language | Type | Strings | Sequences | 64-bit integers | Notes |
|---|---|---|---|---|---|
| Rust | struct per type, implements `crom::Message` | `String` | `Vec<T>` | `i64`/`u64` | view type `TView<'_>`; defaults and constants of the `.msg` |
| C++ | `crom::<pkg>::<kind>::<Name>` | `std::string` | `std::vector`, `std::array` | `int64_t`/`uint64_t` | `T::View`; services get `Request`/`Response`, actions `Goal`/`Result`/`Feedback` |
| Python | class built from the core's description | `str` | lists, `bytes` for `uint8[]`, NumPy arrays accepted | `int` | `crom.BytesView` in views |
| Ada | child package per type (`Sensor_Msgs.Image`) with `type Message is record` | `Unbounded_String` | `Ada.Containers.Vectors`, arrays; `uint8[]` as `Crom.Bytes.Buffer` | `Interfaces` types | reserved or clashing names get a suffix (`String_Msg`, `_Field`, `_Const`, `_Pkg`) |
| TypeScript | types only, in one `crom-types.d.ts` that augments the maps of `@crom/types`, keyed by the ROS 2 name | `string` | arrays; `Uint8Array` for bytes | `bigint` | works untyped (`Message`) without generating anything |

Two lessons from Ada are rules: the library is compiled without float validation
(`-gnatVcdimoprst`, not `-gnatVa`), because NaN and infinity are legitimate values in a laser
scan; and no access to a nested subprogram is passed to C, because it forces an executable
stack.

`crom generate ts` emits **only types, nothing that runs**: the codecs come from
`crom_describe_type`, with the hash of the installed type, so generated CDR code would
duplicate them and could go stale.

**Rules.**
- A message decodes to the same value and encodes to the same bytes in every language; the
  common fixtures (7.13) are the judge.
- A generated type carries the constants and the default values of its definition.

**Status.** Implemented in the five languages.

### 7.8 `wstring` (D-128)

The wire format was verified against `rclpy` (the same with `rmw_zenoh` and with Fast DDS)
before any code was written: a `uint32` with the number of **UTF-16 code units**, no
terminator, then each unit in 4 bytes (little endian, aligned to 4).

In every language the text is the language's ordinary string, in UTF-8; on the wire it is
UTF-16 in 4-byte units. A bound `wstring<=N` counts UTF-16 units, which is what goes on the
wire and what `rosidl` counts. In views a `wstring` is copied: UTF-16 cannot be lent as UTF-8.
Decoding rejects a unit above 0xFFFF, half a surrogate pair, a NUL, and a count larger than
what is left of the message. It is implemented in the dynamic codec (`Elem::WStr`), in the
runtime and generator of the five languages, and in the `to_ros`/`from_ros` conversion
(`std::u16string` of `rosidl`).

**Rule.** Verify an external format against ROS 2 itself before coding it, and keep the
result as fixtures.

**Status.** Implemented; the generator test covers every installed type with none skipped.

### 7.9 The largest size of a type

`crom_idl` computes, from the definition, whether a type is **bounded** and, if so, its
largest CDR size. A type is bounded when it has no unbounded string or sequence, directly or
in the types it contains. The result feeds the memory model (D-85): a bounded type gives both
the capacity of its slot and the limit above which a message is refused; an unbounded type
gives neither, starts at 4 KiB and grows, or must declare `capacity` to be fixed (5.8, 5.9).

**Rules.**
- The size is computed in one place, `crom_idl`, and travels in the endpoint record
  (`limit=`). No language computes it again.
- A change to the CDR encoder that alters sizes must keep this computation an upper bound.

**Status.** Implemented.

### 7.10 `crom generate`

| Command | What it writes |
|---|---|
| `crom generate cpp --out <dir> --package <pkg>` | all the types of one package (what `crom_interface_package` runs); reports the packages it depends on |
| `crom generate cpp --out <dir> (<types>... \| --all)` | chosen types and those they contain |
| `crom generate ada --out <dir> (<types>... \| --all)` | one child package per type |
| `crom generate ts --out <dir> (<types>... \| --all)` | `crom-types.d.ts`, types only |
| `crom generate ts --answers` | the TypeScript types of the versioned `--json` answers of the CLI (D-120) |

Rust code is generated from a build script through `crom_idl::rust`, and Python needs no
generation. A type that does not exist stops the configuration of the package that asked for
it, with its reason.

**Rule.** The generators are part of the CLI but **not** part of the public API for
extensions (D-125): they stay internal, with that reason written in `tools/public_api.sh`.

**Status.** Implemented.

### 7.11 The type registry and `crom::types` (D-125)

The registry (`Registry`) resolves a type name to its definition by looking in the `share`
directories of the installed packages (`ShareDirs::from_env()`, which follows
`AMENT_PREFIX_PATH`). It serves the dynamic codec (reading and writing a message known only
by name), the generators, and the tools.

It is public API as `crom::types`, so that a tool written by a contributor can do what
`crom topic echo` and `crom bag` do:

| Rust | What it gives |
|---|---|
| `installed_interfaces`, `installed_types`, `installed_json()` | what is installed (`{"version":1,"interfaces":[...],"types":[...]}`, sorted) |
| `definition`, `installed_definition(type)` | the text of a type and of those it contains, in the form ROS 2 recordings keep it |
| `format_message` | a message as text, as `crom topic echo` shows it |
| `Registry`, `ShareDirs`, `MemorySource`, `Source` | the registry itself, for other sources of definitions (tests use it so) |

Through the C interface: `crom_describe_type` (JSON with fields, constants, defaults and
hash), `crom_type_definition(type, char ** text)` and `crom_types_installed(char ** json)`;
the strings are freed with `crom_string_free`. Bindings: C++ `crom::type_definition`,
`crom::installed_types`; Python `crom.type_definition`, `crom.installed_types`; Ada
`Crom.Generic_Topics.Type_Definition`, `Installed_Types`; TypeScript `typeDefinition`,
`installedTypes`. The example is `type_info`.

`installed_definition` gives an error for a type that is not installed and for a part of a
service or an action, which has no text of its own.

**Why.** Every command of `crom` should be writable by a contributor with the public API. The
type registry was one of the largest things the CLI took from inside the core.

**Rules.**
- A tool reaches types through `crom::types` and its C functions, never through `crom_idl`
  directly. `tools/public_api.sh` counts what the CLI takes from inner crates, and the count
  only goes down.
- Functions that return text or JSON through C follow the pattern of `crom_describe_type`
  (an out pointer, freed with `crom_string_free`).

**Status.** Implemented.

### 7.12 Generic ports: data of a type known only by name (D-94, D-125)

A generic port carries already serialised CDR bytes of a type given by name. It needs no
generated code: the hash and the definition come from the registry.

| Language | API |
|---|---|
| Rust | `connect_in_bytes` / `connect_out_bytes` (`BytesIn`, `BytesOut`); `connect_in_dyn` / `connect_out_dyn` for decoded dynamic values |
| C++ | `connect_in_generic(topic, type)` / `connect_out_generic(topic, type)` → `crom::GenericIn`, `crom::GenericOut` |
| Python | `connect_in_generic` / `connect_out_generic` → `GenericIn`, `GenericOut` |
| Ada | `Crom.Generic_Topics` (`Take`, `Set`, `Wait`) |
| C | `crom_connect_in` with the type name, `crom_in_take`, `crom_out_set` |

They exist for bridges and tools: `crom_dds_bridge` passes messages between DDS and CROM as
bytes with one copy and no per-type code, and the recorder and `crom topic echo` read any
topic. The example is `raw_relay`.

**Rule.** Bytes without a CDR header are rejected. A generic port is checked against the
type hash like a typed one.

**Status.** Implemented.

### 7.13 Verification of the codecs, and fuzzing (Aud-19)

Every language's message code is checked against **the same fixtures**: messages serialised
by ROS 2 itself (`rclpy`) for hundreds of types. Each language must decode them to the same
values and encode them back to the same bytes; every truncation of every fixture must be
rejected with the language's message error and nothing else; corrupted copies must never
produce another kind of failure. In C++ the tests run under AddressSanitizer and UBSan. The
generator test (`gentest`) compiles the generated code of all installed types. New fixtures
are appended with `tools/gen_cdr_fixtures.py <types>`, each type with its own random
generator, so that existing fixtures do not change.

**Rules.**
- "External truth": whatever ROS 2 defines (type hashes, CDR, `wstring`) is compared with
  what ROS 2 generates, for all installed interfaces, not with CROM's own expectations.
- A decoder facing arbitrary bytes returns an error; it never panics, reads out of bounds or
  allocates without bound. A count read from a message is checked against what is left of the
  message before anything is reserved.

**Every installed type, in every language (C-2).** The fixtures cover every type of the
packages they are made from (more than 350 types, with the parts of services and actions and
`test_msgs`), and a test fails if an installed type has no fixture. The hash of ROS 2 is
checked in the code generated for Rust, C++ and Ada and at run time in C++, Python and
TypeScript, and generating twice gives the same bytes. By design C++ and TypeScript do not
generate the protocol parts of actions (the core encodes them), and nobody generates the types
ROS 2 defines only in IDL (keyed `test_msgs/Keyed*`: CROM does not read `.idl`); the tests
count those apart, with the reason. The fixtures were made on Rolling and keep the hash of
each type where they were made: on another distribution the tests check the types defined
the same way there, say which were left out, and fail if more than one in twenty is.

**Fuzzing (Aud-19).** What reads data from outside is fuzzed at two levels. On every push,
with `proptest` (`crom/verify/tests/fuzz.rs`): random and mutated bytes into the CDR decoder
of a type with nesting, strings and bounded and unbounded sequences, and text into the parser
of `.msg` files and the YAML of parameter and system files. Never a panic; what decodes
re-encodes to the same bytes; a length longer than the message takes no memory. Guided by
coverage, with `cargo fuzz` (`crom/fuzz`, nightly Rust), the same three targets every week and
by hand. The YAML reader lives in `crom-core` (`crom_core::yaml`, re-exported as `crom::yaml`)
so that it is fuzzed without the runtime.

**Status.** Implemented. The first runs (14 million inputs to the `.msg` parser, 2.6 million
to YAML, 32 million to CDR) found nothing.

### 7.14 The type description service (Aud-31)

ROS 2 nodes offer `~/get_type_description`
(`type_description_interfaces/srv/GetTypeDescription`), which returns the full description of
a type from its name and hash, so that tools can decode a topic whose definition they do not
have installed. Every CROM component answers it too, and **`cromd` answers for all the
components of its machine**: from ROS 2 a CROM node is only reached through `cromd`, which
already announces every node in Zenoh. It announces each node's `get_type_description` with
it and answers from the types the node uses (the endpoint records, with their hashes) and the
installed definitions (`Registry`). The answer is the same description from which the RIHS01
hash is computed (7.3), with the types it references and, if asked, the `.msg`/`.srv` text of
those that have a file. A type the node does not use, or a hash that does not match, is
`successful: false` with the reason, as in ROS 2. The map from node to types is rebuilt only
when the local endpoints change, never per message. Without `type_description_interfaces`
installed it is not offered.

**Why.** Zero cost per component and one place, nothing in the bindings.

**Rejected.** Each component serving it between cycles, like parameters: one more service per
component (its slots, its announcement, its polling) for a call that almost never comes.

**Status.** Implemented, tested with `ros2 service call`.
## 8. The execution model

The execution model is the first of the things CROM contributes: a component does not react to callbacks, it runs a **step** once per **cycle**, at a declared rate, on a fixed picture of its inputs, under contracts (freshness, deadline) that the core enforces and reports. The approach throughout is that the user **declares** and the core **derives**: the user never picks a priority number, never creates a thread, never writes a mutex, and never programs the check for stale data.

Terms used in this chapter:

- **step**: the user function executed once per cycle.
- **cycle**: one activation of a step: wait for the instant, take the picture of the inputs, check the contracts, run the step, account for it.
- **held** cycle: a cycle whose step was not run because a contract failed (a stale mandatory input, a life-cycle transition in progress).
- **activity**: a named cycle of a component, with its own schedule, its own thread and its own ports.
- **loop**: several activities, possibly of different components, run in order in one thread.
- **status page**: a small shared-memory file per cycle where the core writes what the cycle does, read by `crom ps` and by other tools without the component noticing.

### 8.1 What the user writes and what the core does (D-46)

A component is inputs, outputs and a step. The step is either periodic (a rate or a period) or activated by data (it runs when a given input has new data, see D-49 (2)). There are **no callbacks, no executor queues and no waitsets**: nothing in the order of execution depends on which thread wakes first. Services, actions, parameters, life-cycle requests and TF are all either polled from the step or served by the core between two cycles (see D-52, D-54, D-55, D-56, D-57).

From the declaration, the core does the following without the user programming it:

- **Drift-free schedule.** Activations are instants on a grid, not "sleep what is left". After an overrun the cycle keeps its phase: missed instants are skipped and counted, never run late in a burst.
- **Input snapshot** (D-7): the inputs are fixed when the cycle begins; two reads of one input in the same step return the same value.
- **Freshness contract** (D-6): each input may declare `max_age`; while it does not hold, the step does not run and the cycle is counted as held.
- **Deadline**: the step must end within the deadline (by default the period); a late cycle is counted and reported (D-82).
- **Priorities** derived from deadlines, memory locked, optional CPU affinity, for the cycles that ask for real time (section 8.3).
- **Life cycle**: the step only runs while the component is active (D-42).
- **Visibility**: every cycle writes its status page and its trace (D-50) with no instrumentation.
- **Orderly stop**: SIGINT and SIGTERM finish the cycle in progress and return control (D-129).

The original design sketched an attribute-macro form for Rust (`#[crom::component(rate = "100Hz", deadline = "5ms")]` with `#[input(max_age = ...)]` fields). What exists is the programmatic form described in the following sections (`Schedule`, ports, a step closure or function); the declarative description of a system lives in `crom.system.yaml` and in the self-description of each program (see D-78).

Two items of the original design are **not** part of the design as it stands:

- **Outputs published at the end of the step.** An output is published at `set()` (or `commit()`), immediately, not when the step ends. Publishing at the end was considered (it needs to keep the loan of the store held until the end of the step) and discarded. A reader in another cycle may therefore see an output written in the middle of a step; inside one process, the order of a sequence or loop relies on exactly this (a later stage sees what an earlier one just wrote).
- **Logical execution time (LET)**, publishing exactly at the deadline for constant latency. It was described as an option (`let = true`) and has not been implemented; it would need end-of-step publication first. A contributor proposing it must start from that dependency.

**Why.** A robot control loop has a rate, a deadline and inputs that must be fresh. When those are declarations, the core can enforce them, show them (`crom ps`), check them before running (`crom check`, D-78, D-99) and derive scheduling from them. When they are code scattered through callbacks, none of that is possible. A step that depends only on the picture of its inputs can also be recorded and replayed exactly (section 8.20).

**Rejected.** Callback-style APIs for subscriptions, timers, services or actions: the order of execution would depend on arrival order and on the executor, which is what the model exists to remove.

**Rules.**
- Do not add an API that runs user code when data arrives. New functionality is polled from the step or served between cycles.
- A step never waits for another party (D-56): blocking calls inside a step are rejected with `Error::WouldBlock` before anything is sent.
- Nothing may change an input, a parameter of the main cycle or a TF buffer during a step.
- Everything is implemented once in the Rust core; the language libraries only adapt it (D-88).
- Every feature has a default that needs no declaration (the simple case stays as short as it was).

**Status.** Implemented, except LET (not implemented) and end-of-step publication (discarded; publication is immediate at `set()`).

### 8.2 The cycle (D-46)

The cycle is a core object, `crom::Cycle`, with two primitives, `begin` and `end`. `Component::run(schedule, ports, step)` is built on top of them.

In Rust the ports are **lent** to the cycle: a `&mut` to one input or output, a tuple of up to twelve, or a vector. The compiler guarantees that nobody else touches them while the cycle runs, so there is no shared ownership and no lock. Each cycle does, in order:

1. **Wait** for its instant (on the system clock, or on the domain clock when a simulator or a recording drives it; see D-59). During the wait the core does the *between-cycles work*: serving parameters and life-cycle requests, rediscovering writers, updating TF buffers.
2. **Snapshot of the inputs**: `get`, `view`, `updated`, `info` return what was there when the cycle began. A typed input accepts its new sample here, decoding it (D-166); a bytes input accepts the bytes, and a binding that cannot decode them refuses them in the step.
3. **Freshness contract** per input (`set_max_age`). If it fails, the cycle is held and counted (policy *hold*).
4. **Step**, only if the component is active.
5. **Deadline** check (`Schedule::deadline`) when the step ends, with the monotonic clock.
6. **Report**: counters in the status page, a span in the trace, and at the end of the run a `RunReport`.

`Begin` is what `Cycle::begin` returns: `Step(tick)` (run the step, then call `end`), `Held(tick)`, `Stop(reason)`, `Rest` (only for a stage of a sequence: nothing to do in this cycle), `Transition(t)` (only with `Schedule::managed`: the driver must run the transition code and call `Cycle::transition_done`). `Stop` says why a run ended: `Step` (the step asked for it with `ctx.stop()`), `Shutdown`, `MaxCycles`, `Finalized`, `DeadlineMissed`, `Stale`, `Together` (another activity of the same run ended), `DaemonLost` (the daemon went, with `on_daemon_lost: stop`, 19.1) and `Allocated` (a real-time step allocated, with `on_alloc: stop`, 8.22).

The `Schedule` is a value built with `Schedule::hz(f)` or `Schedule::every(period)` and refined with `deadline`, `budget` (D-99), `on_miss`, `on_stale` (D-82), `on_stuck` (D-104), `on_daemon_lost` (Aud-9), `on_alloc` (D-139), `realtime`, `cpu`, `start_in`, `managed`, `lifecycle_services`, `max_cycles`, `handle_signals`. `hz` and `every` always give a schedule; a rate that makes no sense is said by `Schedule::validate` when the cycle is created, with what makes no sense, so there is nothing to unwrap where a schedule is written. A schedule is validated when the cycle is created; a rejected schedule releases everything the failed creation had reserved (a cycle name must not stay taken).

In the other languages:

| Language | Form |
|---|---|
| Rust | `component.run(schedule, ports, step)`, `run_managed`, `run_as` |
| C++ | `component.run(schedule, crom::Inputs(...), step)`, or `run(schedule, step)` without inputs; a last argument for transition code |
| Python | `component.run(step, hz=, inputs=[...], on_transition=...)` |
| Ada | generic `Crom.Run` with `Crom.Input_Set`; inputs derive from `Crom.Any_Input` |
| C | `crom_cycle_create(component, ...)`, `crom_cycle_begin`, `crom_cycle_end` |

The C interface exposes the two primitives **instead of a callback** for the simple cycle, so each language drives its own loop and its exceptions never cross the foreign-function boundary. (Activities and loops are different: there the core owns the threads and calls the step back; see D-87.) A cycle always belongs to a component (`Cycle::for_component`, `crom_cycle_create(component, ...)`, `Crom.Run (Node, ...)`), which is what lets `crom ps` name it. The byte-level input used by the bindings remembers the sample a cycle took and nobody read, so that a `get` in the language binding does not lose it.

**Between-cycles work is a single point.** `Cycle::between_cycles` is called in **every** kind of wait: inactive component, clock driven by another source, lockstep or not, system clock. It runs once per wait: the ports take what the discoverer of the process prepared (D-170), which costs a swap. This rule came from a defect: the work used to be done only when waiting on the system clock, so with a simulator driving the clock a real-time input never found a writer that arrived later.

**Steady state** (D-47): `get`, `set`, `updated` and the start of a cycle allocate no memory and make no system call. Two tests enforce it in CI: one counts allocations over thousands of full cycles, the other counts system calls of the thread with a seccomp filter (zero, except the wait itself and the warning line of a late cycle).

**Why.** Lending the ports removes locks and makes ownership explicit. `begin`/`end` as primitives keep the logic (snapshot, contracts, schedule, counters) in the core while each language keeps its natural loop and error handling.

**Rules.**
- The logic of a cycle lives in `crom::Cycle`; a binding never re-implements a contract or a counter.
- Any new periodic work on behalf of a component goes into `Cycle::between_cycles`, with a measured cost, never into the step path.
- The steady state of a cycle allocates nothing and makes no system call; the two CI tests must stay green.
- `drain` and `get` are independent reads (D-86): the snapshot never advances the `drain` cursor.

**The wait sleeps until an instant (Aud-2).** On the system clock a cycle sleeps until the instant it is due, an absolute time of the monotonic clock (`clock_nanosleep` with `TIMER_ABSTIME`, `crom_shm::rt::sleep_until`), in slices of 50 ms when that instant is far. Being preempted just before sleeping adds nothing to the wake-up, which is what the drift-free schedule promises at the system-call level.

**A step knows how its cycles went.** The tick of a step carries the cycles that ended late (`deadline_misses`) and those that never started (`skipped`) so far, also when the caller or a bridge drives the cycle (C `crom_tick_t`, ABI 1.4), so that a program can lower its own load before its schedule has to stop it.

**Status.** Implemented in Rust, C, C++, Python, Ada and TypeScript.

### 8.3 Real-time cycles and priority derived from the deadline (D-46, A-4)

`Schedule::realtime(Realtime::Required | Realtime::IfPermitted)` (default `Off`) asks for real-time scheduling of the thread that executes the cycles. The thread switches to `SCHED_FIFO` with a priority **derived from the deadline** by one function, `crom_shm::rt::priority_for`:

| Deadline | Priority |
|---|---|
| ≤ 100 µs | 90 |
| 1 ms | 80 |
| 10 ms | 70 |
| 100 ms | 60 |
| 1 s | 50 |

Ten less per decade, rounded, never above 90 and never below 1. Besides the priority, the process memory is locked (`mlockall`) and the thread can be tied to a processor with `Schedule::cpu(n)`.

Details that are part of the design:

- Real time is entered on the first `begin`, in the thread that actually executes, and undone when the run ends, on that thread: `RealTime` and `Pinned` are `!Send`, and the cycle keeps them as `rt::Kept`, which gives them back only on the thread that took them (D-168).
- It is **refused before starting** if it cannot hold: for instance if the locked-memory limit is not unlimited, which would otherwise fail later and far from its cause. The error says what to change (`ulimit -r`, `ulimit -l`). With `IfPermitted` the run continues with ordinary scheduling and `RunReport::realtime` tells which it got; with `Required` the run does not start.
- **Affinity without real time**: `cpu(n)` pins the thread with or without real time (`crom_shm::rt::Pinned`), restores the previous affinity at the end, and a processor that cannot be obtained is an error before the first cycle, also with `IfPermitted`.
- **Declaring real time is declaring rigour** (D-85): the ports of a real-time cycle become fixed-size, are prepared before entering the regime, and discover writers only between cycles. An output of an unbounded type with no declared capacity makes `run` refuse to start, saying what to declare.
- `crom ps` shows the priority, for example `rt80`.
- Available in Rust, C, C++ and Ada. **Python does not offer real time**, on purpose (interpreter lock, garbage collector); a Python component always runs with ordinary scheduling, and `crom check` rejects one in a chain with a bound.

**A-4: `SCHED_FIFO` or `SCHED_DEADLINE`.** The policy in use is `SCHED_FIFO` with derived priorities. `SCHED_DEADLINE` fits the declarative model (it is given budget, deadline and period, and it isolates overruns), but it does not allow pinning a thread to a processor, needs `CAP_SYS_NICE`, and is less known. The question was studied in full as D-103 (section 8.19): `SCHED_DEADLINE` stays as a designed option for after 1.0.

Measured values that support the design: with a 1 kHz cycle on a desktop kernel, the maximum start delay is about 1.3 ms without real time and about 0.3 ms with it. On a `PREEMPT_RT` kernel (laptop, 1 kHz, priority 80) the maximum start delay is 523 µs idle and 553 µs under load on 15 cores, the same as `cyclictest` alone on that machine (481 and 597 µs): CROM adds no measurable latency, the limit is the machine. `set`/`get` at p99.99 take at most 12.5 µs for a string and 33 µs for a 320×240 image.

**Why.** The same rule in every process gives a consistent deadline-monotonic assignment across the whole system **without any coordination** between processes, and without the user choosing numbers that only make sense relative to everyone else's. Refusing before the first cycle follows the general rule that a declared resource that cannot be had is never silently ignored.

**Rejected.** User-chosen priorities as the normal path (they do not compose across packages written by different people). `SCHED_DEADLINE` as the default (see above and D-103).

**Rules.**
- Priorities come only from `priority_for`; do not add a second rule, and do not let a binding compute one.
- A declared `realtime` or `cpu` that cannot be granted is an error before the first cycle, with a message that says what to change.
- Any helper thread created by CROM must not inherit real-time scheduling, affinity or seccomp filters by accident: it resets itself with `crom_shm::rt::ordinary()` (lesson of D-104).
- Python never gets real time.

**The stack is there before the step (Aud-3).** Entering real time touches 256 KiB of the stack of the thread after locking the memory (`crom_shm::rt::prefault_stack`), so a step never page-faults on its stack; a test counts the minor faults of the thread.

**Allocating in a real-time step is visible (Aud-4).** See D-139, section 8.22.

**Real time in the CI (Aud-6).** The containers of the CI give the unprivileged test user real time (`--ulimit rtprio=99 --ulimit memlock=-1`, and the capabilities `SYS_NICE` and `SYS_RESOURCE` so that PAM can raise its limits), and `CROM_REQUIRE_RT=1` makes a machine without it a failure of the real-time tests instead of a silent skip.

**Status.** Implemented (`SCHED_FIFO`). Pending: the `PREEMPT_RT` measurement on the robot (done on a laptop; pending on robot hardware, together with a look at late cycles seen on a small single-board computer); considering that a real-time run requests `/dev/cpu_dma_latency` and documenting `isolcpus`. Letting the system file fix a priority is not done. `SCHED_DEADLINE`: after 1.0 (D-103).

### 8.4 The state of every cycle is visible from outside (D-46)

Each run writes what its cycles do into `<domain>/status/<pid>-<n>.status` through `crom_shm::StatusWriter`: atomic words protected by a counter that is odd while being written (a seqlock), with **no system call per cycle**. `crom ps` reads the page without the component taking part. The `CYCLE` column says `running`, `held` or `stalled` (no cycle finished in three periods **and** at least one second; with D-104, `stuck 3.2 s`), followed by rate, steps, held, late and skipped cycles and step times; `crom ps --json` gives everything. The page also carries the life-cycle state and its request mailbox (D-42, D-108), the cause of a reaction (D-82), the role of the cycle (`[chain rt]`, `[drives the life cycle]`, `[order control #2, +3 ms]`, `[on /goals]`), and the lock statistics of `Guarded` (D-98). `cromd` deletes the page of a dead process.

The page has a version (6 at the time of writing, 18 words). A change of protocol or layout is a new version, and components and tools must be of the same version, as for all shared memory (see D-114). The picture exchanged between machines carries 18 numbers and still accepts 15 from older machines.

**Rules.**
- Writing the page costs a few atomic stores; no system call, no allocation.
- A page that is being written must still be openable: `StatusWatch::open` reads only the header (written once, before the magic number). Validating with a full coherent read once made a cycle invisible to lockstep.
- New per-cycle figures go into this page (with a version bump and a row in `docs/formats.md`), not into a new file.

**Status.** Implemented.

### 8.5 A component with several cycles (D-64)

A component has **one main cycle** and may have **other named ones** (letters, digits and `_`): a fast loop next to a slow one. Each named cycle has its own thread, rate, deadline, counters, trace and status page, shown as `/component:name` in `crom ps` and `crom trace`.

API: `Cycle::for_component_as`, `Component::run_as` (Rust); `run_as()` (C++); `run(cycle=...)` (Python); `crom_cycle_create_named` (C); `.cycle("rt")` on a stage of a sequence.

- **The life cycle is one, the component's.** The main cycle carries it (transitions, the `lifecycle_msgs` services, the request mailbox); the others **follow**: their step only runs while the component is active and they end when it is finalized. A component with no main cycle is unconfigured and its other cycles do nothing; this is strict on purpose, so that nothing depends on which thread starts first. Asking a named cycle for a transition is refused at once.
- **One cycle per name at a time, and a single main one**; a second is rejected with `Error::Cycle`.
- **Parameters** are served by the main cycle between its steps. A step of another cycle may see a parameter change between two reads; if it needs one value from start to end, it reads it once. With activities (D-87) the barrier removes this limitation for components run with `crom::run`.
- **TF**: a buffer belongs to the cycles that maintain it: `tf()` to the main one, `tf("rt")` to those of that name (`crom_tf_create_for`). Each sees its own still snapshot.
- In the C layer the component can be used from the threads of its cycles at once (the component behind a lock; time is read without it; the log has its own lock).

**Why.** In the EasyNav port, sensors, localizer, controller and recovery each work both in a real-time loop and in a normal one.

**Rejected.** Two components per node (one per rate): parameters, life cycle and name would be split in two for something the user thinks of as one node.

**Status.** Implemented; generalised by activities (D-87), which are named cycles that also own their ports and whose threads CROM creates.

### 8.6 Sequences: several components in one thread, stages with their own rate and transition code (D-49, D-65, D-66)

A `Sequence` runs the steps of several components of one process **in a given order, in one thread, every cycle** (a cyclic executive): `add(component, ports, step)` in the desired order, then `run(schedule)`. The order is exact and costs no coordination, and what stage A publishes is seen by stage C **in the same cycle**.

It is built on the primitive `Cycle::begin_within` (`crom_cycle_begin_within`): a cycle **without a component** carries the time, and each component has its own cycle, which does not wait, takes its snapshot **just before its own step**, and counts its deadline from the start of the common cycle. Each component keeps its contracts, counters, status page and trace. The `pipeline` example (sensor, filter, control) shows zero cycles of delay in order and two in reverse order.

**Stages with their own rate (D-65).** A stage can declare its rate (`.hz()`, `.every()`; in C, a period longer than the sequence's). It runs in the first cycle of the sequence at or after each of its own instants, which are one own period apart, so there is **no drift** whatever the two rates (30 Hz inside a 50 Hz sequence is 30 per second). Cycles of the sequence in which the stage is not due count neither as held nor as skipped (`Begin::Rest`, `CROM_TICK_REST`); if the stage falls more than one period behind, the lost instants are counted as skipped and not recovered. A stage faster than its sequence is an error. Instants are counted in the time in which the sequence's cycles are counted: system monotonic, or the domain's when a simulator or a recording drives it (in lockstep it is exact and repeatable). The stage's status page says its rate; its deadline is the sequence's unless it states another.

**Stages with transition code (D-66).** `Sequence::add_managed` (Rust), fourth argument of `add` (C++), `on_transition=` (Python), a `managed` schedule on the stage (C). In each cycle of the sequence a stage first receives its pending transitions (those of start-up, in order, and those requested from outside) and then its step runs, if it is active. Refusing a transition leaves that component where it was and the others continue. Each stage can start in a different state (`start_in`); the sequence itself always runs, and an inactive stage is not executed.

In lockstep (D-62) the common cycle of a sequence *leads* its stages (`Cycle::lead`, `crom_cycle_lead`): it answers the time source on behalf of all, so a sequence takes one turn for all its components.

**Why.** For D-65: the alternative was to keep a check such as "is it time for me to run?" inside the step; the decision is that **scheduling must be visible** (in the status page, in `crom ps`, in `crom check`), not hidden in user code. For D-66: real nodes load their plugins on `configure`, so stages need the same transition code a lone component has.

**Rules.**
- A stage never runs faster than its sequence.
- A stage's rate is kept on its own grid; lost instants are counted, never recovered in a burst.
- A sequence does not change the contracts of its components: each keeps its freshness, deadline, counters and trace.

**Status.** Implemented in Rust, C, C++, Python and Ada (`Crom.Activities`; `Sequence` is the Ada name of a loop because `loop` is reserved). `Sequence` is now the implementation of `Loop` (D-87).

### 8.7 Activities: owned ports, CROM's threads, one barrier, loops (D-87)

A component with real-time work and slow work (a localizer that predicts at 50 Hz and corrects at 5 Hz) needs several threads. With named cycles alone the programmer created the threads, assembled sequences by hand and shared state with `std::mutex`. Measured in the EasyNav port, that gave priority inversion (a real-time step waiting for a slow correction), data races, one output written from two threads, and outputs of a real-time cycle that CROM could not make fixed because it did not know whose they were. Activities are the designed answer, in seven points.

1. **An activity** is one way a component executes, with its own requirements: `component.activity("predict", Schedule::every(20ms).deadline(5ms).realtime(...).cpu(2))`. It is the named cycle of D-64 (same `/comp:activity` name, same status page), which additionally **owns its ports** and whose **thread is CROM's**. `component.run(...)` is a component with one activity; the simple case does not change.
2. **Ports belong to an activity**: inputs, outputs, servers, clients, actions and TF connected through the activity are its own; anything connected from the component belongs to its main activity. Consequences: a real-time activity fixes its outputs and defers discovery of its inputs in every language, because the core knows which they are; **one writer, one thread**: writing an output, answering a service or publishing feedback from another activity is `Error::Activity` (`CROM_ERR_ACTIVITY` = 15), at the cost of one thread-local read and one comparison; a freshness contract holds back only its own activity; and `crom check` knows exactly what each activity reads.
3. **CROM creates, prioritises and stops the threads.** `crom::run(component, activities)` starts one thread per activity or loop. Priority is derived from the deadline if real time. Signals are handled in the calling thread; the first activity that ends, or the first error, stops all in order (`Stop::Together`, `CROM_STOP_TOGETHER` = 6), and there is one report per activity. **Nobody writes `std::thread`.**
4. **One life cycle per component, with a barrier.** Transitions and parameter changes run outside the steps of **all** activities of the component and of its followers (D-68), in the thread that called `crom::run`, which is not real time. A pending transition makes each activity, when it begins a cycle, **withhold** that cycle (cause `transition`, counted as held) instead of waiting; the driver waits until no activity is inside its step (with a warning at 1 s), runs the transition or applies the parameters, and releases. **A real-time activity never waits for a transition.** A transition requested from inside a step is left pending and executed afterwards.
5. **Loops across components.** `crom::Loop rt("rt", schedule); rt.add(localizer.activity("predict")).add(controller.activity("compute"));` runs those activities in order in one thread. This is what `Sequence` was; a `Loop` is a `Sequence` with a name and its schedule that the run executes in a CROM thread, with the barrier and the joint stop. An activity with its own rate inside a loop is a stage with `.hz()`. The loop's wait does the between-cycles work of all its activities.
6. **Cooperation between activities** without locks: `Shared` and `Mailbox` (section 8.8), and `Guarded` for large state (D-98).
7. **Visibility**: the self-description (`--crom-describe`) lists activities with their schedule and ports (`owns`, `loop`); `crom ps` shows their role; `crom check` judges each activity's rate against its loop and warns precisely about real-time readers of elastic writers.

Entry points in Rust: `crom::run(&component, activities)`; `crom::run_managed(&component, start, on_transition, activities)` for a component with transition code; `crom::run_all(&component, start, on_transition, activities, loops)` when there are loops too. In C++ `crom::run(base, {&control, &plan}, {&rt})` with optional start state and transition code; in Python `crom.run(base, [control, plan], [fast], start=..., on_transition=...)`; in Ada `Crom.Activities` with `Port_Set`, `Step_Handler`, `Activity`, `Sequence` and `Run`; in C `crom_activity_create`, `crom_chain_create`/`crom_chain_add` with a `crom_stage_t`, and `crom_run(component, initial state, transitions, activities, loops, reports)`.

How it is built:

- The calling thread drives the life cycle with a step-less main cycle every 10 ms (`crom::activity::driver`/`drive`; shown as the cycle that `[drives the life cycle]`).
- `Life` (the shared life state of a component) carries the barrier: `hold`/`release` for transitions, `quiet` for parameters; `enter_step` returns `Entered`, `Inactive` or `Barrier`. Parameter changes are applied under the barrier, so a step that starts afterwards sees the new value from its beginning.
- Each core port carries the identifier of its activity (0 = no owner); `Port::adopt` sets it when the step is given; outputs check the owner (own thread, or nobody while not running). A real-time activity prepares **all** its ports (`prepare_realtime`), including outputs never passed to `begin`.
- The core takes the input snapshot: the activity knows its ports, so the loop freezes and releases them without the program passing them. In Rust the step is a closure that keeps the ports (`activity.step(ports, |ctx, ports| ...)`).
- Through the C interface the core executes activities and loops through **callbacks** (`int32_t (*)(void *, crom_step_t *, const crom_tick_t *)` for the step and `bool (*)(void *, int32_t transition)` for transitions): the bindings do not assemble loops. A step that returns a status other than `CROM_OK` ends the run with that error; C++ stores the exception and rethrows it on return from `crom_run`; Ada registers each callback thread with the GNAT runtime. Destroying an input that belongs to a running activity is an error, not a crash.
- `drive` checks that every activity belongs to the component that runs it.

**Why.** The four measured defects above all come from CROM not knowing which thread owns what. Once ports have an owner and threads are CROM's, the fixes are structural: real-time preparation works in every language, a double writer is detected, and the barrier makes transitions and parameters safe without a real-time thread ever blocking.

**Rejected.** Leaving threads to the programmer with guidance; a lock around transitions that activities take (a real-time activity would wait for slow transition code); joining same-process activities of an order into one thread (see D-49 (2)).

**Rules.**
- No user-created threads in components; threads are CROM's.
- One writer, one thread, per output, server and feedback; violating it is `Error::Activity`.
- Transitions and parameter changes never overlap any step of the component or its followers; a real-time activity never waits for them, it withholds the cycle.
- A transition requested inside a step is deferred.
- A test of a barrier must be shown to fail when the barrier is removed (the tests are mutation-checked).
- Bindings only adapt types; they must not re-implement loops or the barrier.

**Status.** Implemented in the core and in Rust, C, C++, Python and Ada, with the `activities` and `two_rates` examples; TypeScript has named runs of a component (`run({name})`). EasyNav's system node runs three loops (`rt`, `main`, `slow`) with `crom::run` and no thread of its own.

### 8.8 `Shared` and `Mailbox`: cooperation between activities without locks (D-87)

- **`crom::Shared<T>`: the latest state.** One activity writes (the one that creates it with a prototype value), the others read. `write()` gives the writer a buffer of its own holding a copy of the last published value; `publish()` makes it visible. `read()` gives a reader the last published value, **stable during its whole step** (taken when the cycle starts, the same idea as the input snapshot), never waiting and never making the writer wait. Memory is `readers + 2` copies reserved at creation (the buffer-and-hazard protocol of the store, in process memory); up to 16 readers at a time (a reader that is dropped gives its place back, with what it had pinned). A reader sees `None`/`nullptr` until the first publication.
- **`crom::Mailbox<T, N>`: notifications.** Several producers (any activity), one consumer (the activity that creates it). `send()` never waits: it returns whether the message fitted, so the sender always knows; nothing is lost silently. `drain()` in the consumer's step delivers the messages in order, each once. Capacity is fixed and reserved at creation.
- Between components in different processes the tool is a topic, as always.

Their size is that of the largest message of their type: only a type without one (an unbounded string or sequence) asks for a size, with an error that says why (`crom::types::room`, C `crom_type_room`; D-136). The prototype only has to fit.

Both are implemented **once, in the Rust core**, and store **encoded messages (CDR)**, like topics: `T` is a CROM message type; reader and writer get a decoded copy that reuses its memory (`decode_into`), without allocating in steady state. Through C they are byte-level (`crom_shared_*`, `crom_mailbox_*`) and each language adapts the type.

They live in the crate `crom`, which **forbids `unsafe`**. Messages are kept in atomic words; if a protocol failed, a reader would get wrong bytes, never undefined behaviour. What does not fit the memory fixed at creation is `Error::TooLarge` and changes nothing. `Shared` uses the store's pin/pick-free/publish protocol (`crom_shm::protocol`); `Mailbox` uses a bounded multi-producer single-consumer ring (`crom_shm::ring`) whose cells carry even marks for free (`2*pos`) and odd marks for written (`2*pos + 1`). With marks `pos`/`pos + 1` a one-cell ring took a written cell for a free one; the even/odd encoding must be kept.

Verification required by the decision: loom models of every interleaving (one writer and two readers; two producers and one consumer; a deliberately broken version must be detected), property tests against a reference model, stress with real threads, and the no-allocation and no-system-call tests of the steady state.

**Rejected.** Mutexes in user code (they do not inherit priority and CROM cannot see them); storing native language objects (each language would need its own lock-free structure, against the core-only rule).

**Rules.**
- Core-only, `unsafe`-free, fixed memory, wait-free for the real-time side.
- A full mailbox is always reported to the sender.
- A reader never sees a half-written state nor one older than one it already saw; nothing in a mailbox is lost, duplicated or reordered.

**Status.** Implemented in Rust, C, C++, Python and Ada.

**Any type, not only messages (D-145).** The protocol does not need to know what is in the
buffers, only which one is the latest and which are pinned. A `Shared` or a `Mailbox` of a
type of the program keeps its values in the program, one per buffer (readers + 2) or per
cell, and the core says which. Same protocols, same rules, no copy when reading. In Rust it
is only for messages so far.

### 8.9 `Guarded<T>`: large state shared between activities, without priority inversion (D-98)

`Shared` copies the whole value on every publication. For large state that one activity changes in parts and another consults (a 2000×2000 costmap, a particle filter), that copy is too expensive for a real-time step. `Guarded<T>` is the one sanctioned lock.

1. **The data is inside the lock.** Rust `Guarded::new(name, value, &[&a, &b])`; C++ `crom::Guarded<Costmap> g("costmap", value, {&a, &b})`; Ada generic `Crom.Activities.Guarded_States`. Access is only through `with(|state| ...)`, which returns what the closure returns and releases on exit, also on an exception or a panic; that exit poisons it until `recover(|state| ...)` (D-168, section 8.30). There is no loose `lock`/`unlock` and no reference to the data outside `with`. Memory is reserved at creation.
2. **Priority inheritance** with the Linux PI futex (`FUTEX_LOCK_PI`/`FUTEX_UNLOCK_PI`): uncontended, one atomic operation and no system call; contended, the holder rises to the waiter's priority until it releases.
3. **Declared users.** The activities (or loops) that use it are given at creation; a `with` from another activity is `Error::Activity`. Before the run, there is no restriction (to prepare the state). A state declared for nobody is anybody's, also while activities run: what a whole program shares (a blackboard whose keys are made while it runs, also used by the code of the transitions) has nobody to declare. Its description gives it to every cycle of the process, and `crom check` counts it for all of them.
4. **No nesting.** A `with` inside another `with`, of the same or another `Guarded`, is an error: no deadlock by construction.
5. **Measured and visible.** Per activity: number of waits, longest wait, longest hold, in the status page (`crom ps`: `guarded: N waits (max X), held max Y`) and `--json`; the longest wait of each step is a span `wait:<name>` in the trace; a deadline missed while waiting says so ("it waited 12104us for 'grid', held by map").
6. **`crom check`.** The description lists the guarded states each cycle may hold (`locks:`, D-167); there is a warning if a real-time activity shares with one that is not, or if two real-time ones share with deadlines ten times apart.
7. **The most it is held (Aud-5, D-139).** `max_hold(d)` declares the longest section of a `Guarded` (Rust, C++ `max_hold`, C `crom_guarded_set_max_hold`, Ada `Set_Max_Hold`; before its users run), or the system file declares it (`sections: {costmap: 300us}`, which wins, as `budgets:` does). The description says it per cycle (`locks: {costmap: 300us}`) and it is the blocking term of the response times (11.6). It is also watched: a `with` that holds longer is counted (`hold_overruns` in the statistics, the report and the status page) and said at most every 10 s. A late cycle always names who held what it waited for: each activity notes the thread that runs it, and a waiter finds the holder by the thread id that the lock word itself holds.

Implementation: `crom_shm::PiLock` is a word holding the owner's thread id (compare-and-swap 0→tid uncontended; the PI futex otherwise). `crom::Guarded<T>` itself has no `unsafe`: the `PiLock` stands in front of a `std::Mutex` that is never contended and only hands over the value. In C: `crom_guarded_create`, `crom_guarded_share`, `crom_guarded_with`, `crom_guarded_stats`, `crom_guarded_destroy`. `share` is a separate call because in C++ an activity is a description whose C handle is born inside `crom::run()`, while the `Guarded` is made before (the steps capture it).

The number that justifies it: in the classic inversion on one pinned processor, the high-priority thread waits 100 ms with inheritance and 500 ms without.

Usage guide: `Shared` for the latest small or medium value; `Mailbox` for notices; `Guarded` only for large state modified in parts, with expensive work kept outside the `with`.

**Rejected.** Priority ceiling (derivable from deadlines, but it costs system calls on every access). A loom model: the wait is in the Linux kernel, which loom does not model; CROM's own part is the fast-path compare-and-swap, exercised by the stress and inversion tests.

**Rules.**
- No raw lock/unlock API and no reference escaping `with`.
- Uncontended `with`: no allocation and no system call (guarded by tests).
- Users are declared; nesting is an error.
- Not offered in Python (its interpreter lock already serialises everything; it uses `Shared` and `Mailbox`) nor in TypeScript.

**Status.** Implemented in Rust, C, C++ and Ada (example `costmap_guard`, which declares `max_hold` of 1 ms). `crom check --live` does not report hold times.

**Families (D-150).** A name that ends in `*` (`nav_state*`) declares a family: that state and
every other of the process whose name begins the same, made or still to be made. The
description says the family once, with one `max_hold` for all. As the number of its members
is not known, the analysis bounds their blocking by the lower-priority tasks (each can hold
one, since they do not nest), not by the states.

### 8.10 Declared global order and activation (D-49, D-49 (2))

The integrator of a system can fix the order in which activities run and how they are activated, **without touching component code**, and CROM both enforces the order and uses it to tighten the bounds of cause-effect chains. Four ways of ordering exist:

1. **Sequence or loop in one process** (in code): exact order in one thread (sections 8.6 and 8.7).
2. **Order declared in the system file**: CROM chooses the mechanism.
3. **Activation by data**: an activity runs when its input has new data.
4. **Independent** (the default): each activity at its own rate, no order.

What is declared, per machine, in `crom.system.yaml` (all optional):

```yaml
schedule:
  control:                       # one order, with a name
    order: [/sensors_node:rt, /localizer_node:rt, /controller_node:rt]
    period: 10ms                 # of all of them; if absent, the one they declare (must match)
  activation:
    /planner_node: on /goals     # runs when data arrives
    /mapper_node:                # and at most 20 times a second: analysable (11.11)
      on: /scan
      at_most: 20
```

What is ordered or activated is an **activity** (`/controller_node:rt`; the main activity is named as the component).

**`order`.** In every period the activities run one after another, each seeing what the earlier ones published in that same period. The mechanism is chosen by CROM, not by the integrator:

- **Between processes of one machine: a time table.** All activities are on the grid of the clock with an offset inside the period derived from the deadlines, `offset(i+1) = offset(i) + deadline(i)`. Precedence is guaranteed by the deadline, which CROM already watches. A stage that does not finish within its deadline and steps on the next is an ordinary missed deadline, with its cause.
- **Inside one process: relay.** Each activity stays in its own thread and at its table offset, but if the previous activity of the order lives in the same process, the next starts **as soon as the previous finishes** its step of that period. The offset becomes the *latest* start: if the previous one did not finish (or did not run: inactive, held), the next starts at its offset. The following period goes back to the grid; the advance is not carried over. Mechanism: a per-process registry keyed by (order, position) holding a futex word (`crom_shm::Relay`, the number of the finished period plus one). On finishing the step the cycle writes it and wakes the waiter (one write and one `futex_wake` per period); the next activity waits on it with its offset as the timeout. No allocation in the loop.

**`activation: on <topic>`.** The activity wakes when its input has new data (it waits on the existing slot, `Port::wait_data`), not by clock. Its period is the watch interval: if nothing arrives within a period, it counts as a stale input and the usual `on_stale` handling applies. It gives the minimum chain latency between processes with no coordinator. With `at_most: <hz>` (`{ on: <topic>, at_most: <hz> }`, the same rate in hertz as `at_most` in the code) data that comes sooner than the least gap waits for it, counted from the start of the last step woken by data (the core keeps it, `Entry::On::at_most`); `crom check` takes that gap, and the period of its clock, as its arrival, and the gap as its deadline when its code gives none (11.11). Without it the arrival has no least gap and its response is `UNKNOWN`, saying so.

**How the table reaches the processes.** `crom check` and `crom deploy` compile the section into a plain-text table (activity, order, offset, period, activation). It is written to `<shm>/.schedule` by `crom schedule set [crom.system.yaml]`; `crom schedule` shows it and `crom schedule clear` removes it. A deployed release carries it as `crom.schedule` and each launcher exports the environment variable `CROM_SCHEDULE` naming that file (so there is no race with `cromd`). The core reads the table when a cycle is created (`crom::schedule::{Table, Entry, Place, Relays}`): in an order it **imposes the period** and starts the cycle on the grid plus its offset. **No component is touched or recompiled, in any language**; only the core interprets the table. A changed table takes effect at the next start of each process.

**What `crom check` verifies** before anything runs: every named activity exists; an order is within one machine, acyclic and of one period; an activity that reads what a later activity of the order writes gets a warning (it sees the previous period's value); the sum of deadlines of an order across processes fits in the period (error with the figures otherwise); for `on <topic>`, the activity reads the topic and someone writes it. Chain bounds become tighter: a stage costs only its deadline if it goes after the previous stage in the order or is activated by its data, instead of period plus deadline; the first stage of a chain costs its writer's deadline plus its own. With costs (D-99) the link kinds are distinguished as `schedule::Link::{Unchained, TimeTable, Relay, OnData}`: in a time table only the last stage counts its response time, in a relay and on data all do.

**Visibility.** `crom ps` shows the role of each activity (`[order control #2, +3 ms]`, with `, relayed` when the relay applies, or `[on /goals]`); `crom trace gantt` draws the order.

Measured effects: a chain bound went from 27 ms to 17 ms with the table and to 9 ms with the sensor in the order; two components ordered at 20 ms whose code says 50 ms each run at their offset, the second seeing same-period data; data activation gives a median below 10 ms with code that says 1 s; with relay the median gap between the end of one and the start of the next is below 1 ms. In the `ordered` example (one component per process, in different languages), the last stage always sees data aged 39 to 40 ms with the table, and 31 to 138 ms without it, depending on start-up.

**Why.** Who integrates a system knows the order; who writes a component does not. A declared order is also information for analysis: an unordered chain must assume the worst phase between every pair of stages.

**Rejected.** Joining consecutive same-process activities into one thread: it conflicts with what each activity declares for itself (priority, processor, deadline, own life cycle) and cannot reach components that run in different `run` calls. A coordinator process that triggers each stage: a central process in the execution path, against D-1. Deducing the order from the data flow when it is not declared (an early idea): the default is independence.

**Rules.**
- Only the core interprets the schedule table; components and bindings do not know it exists.
- A violation of an order is an ordinary missed deadline; do not add a second reporting path.
- An order is per machine. Between machines, use activation by data.
- Python can be in an order but cannot be part of a bounded chain; `crom check` says so.

**Status.** Implemented, with the `ordered` example in Rust, C++, Python and Ada. Not in 1.0: hyperperiods with non-harmonic (or harmonic) different rates in one order, EDF, orders across machines.

### 8.11 Scheduled loops in a ROS 2 program, without a component (D-124)

An `rclcpp` program can take from CROM rate, deadlines, reactions, real time and visibility in `crom ps` without knowing `crom::Component`. An activity created without a component belongs to **the component of the process**, which the core creates the first time it is needed, named after the program (the name of the script without extension when the program is an interpreter).

It is not a new concept for the core: it is a component like the others, with its life cycle, its status pages (`/motor:control`), its trace and its black box. The differences are that the program does not see it, that it **does not appear in the ROS 2 graph** (the program already has its own nodes) and that it has no parameter or life-cycle services (`ComponentBuilder::hidden`). Its life cycle exists all the same, because the reactions `Deactivate` and `Fault` need it, and is reached with `crom lifecycle set /motor ...`.

```cpp
crom::Activity control("control", crom::Schedule::every(2ms).deadline(1ms));
control.step(crom::Ports(order_reader), step_fn);
crom::run({&control, &ros});          // optional: start state, on_transition
```

Python: `crom.activity`, `crom.run([...])`, `crom.now()`. Ada: `Create` and `Run` without a node, `Crom.Now`. TypeScript: `run()` and `now()` without a component. Rust: `crom::process::{name, builder, component}`. C: `NULL` is accepted as the component in `crom_activity_create`, `crom_run`, `crom_cycle_create_named` and `crom_now_ns`. Mixing activities of the process and of an explicit component in one `run` is refused.

**Why.** One mechanism in the core instead of a parallel component-less path, and a gentle path for existing ROS 2 programs, which keep their nodes and add CROM scheduling (see D-93 for living with ROS 2 in one program).

**Rejected.** A function to name the process component (`crom::name("motor")`): it cost new `unsafe` in the C layer and the program's name is enough. Exposing the process component as a managed ROS 2 node: left open, not taken.

**Status.** Implemented; the `ros2_with_crom` example uses it.

### 8.12 Starting and stopping: `init`, `ok`, `why` (D-129)

A program with its own loop stops in order with the pattern a ROS 2 programmer expects.

- **`init(argc, argv)`** (no arguments where the language has them) takes SIGINT and SIGTERM and keeps `argv` as the default command line of the components. Optional and idempotent.
- **`ok()`** is one atomic load. If nobody called `init`, the first call takes the signals.
- **`why()`** says why the program was asked to stop. The first reason wins and stays: `Signal(n)` or `Requested(text)` (from `shutdown("reason")`).
- **Every wait of CROM wakes on a stop request**, including `Rate::sleep()`.
- A second Ctrl-C kills as usual.

Names: Rust `crom::{init, init_with, ok, shutdown, why, Why}`; C `crom_init`, `crom_ok`, `crom_shutdown`, `crom_why`; Ada `Crom.Request_Shutdown ("reason")` (because `Shutdown` is a life-cycle transition there).

Decisions taken while building it:

- **An ending of `run()` does not stop the program.** A component that reaches `Finalized`, or an `on_miss` reaction `Stop`, would otherwise stop the other components of the process. So there is no `Error` reason: `why()` is a signal or a request.
- **No chaining of previous signal handlers.** A program that also uses rclcpp calls `rclcpp::init(..., SignalHandlerOptions::None)` and uses `crom::ok()`.
- **Uncaught errors.** `init` installs a hook that acts only if nobody catches the error: C++ `std::set_terminate` (a `crom::Error` is printed as `program: text` and the process exits with 1; anything else goes to the previous handler), Python a chained `sys.excepthook`, TypeScript `process.on('uncaughtException')` for `CromError`. A user's own `try` works as before. Stated cost: without a `try`, C++ does not guarantee destructors.
- In TypeScript the signals are taken by the core for the whole program; a program with its own Node listeners does not call `init` and uses `handleSignals: false`. In Python, without `init` the signals are taken only while waiting (`KeyboardInterrupt` as usual); with `init` they belong to CROM for the whole program.

**Rules.**
- A new blocking wait in the core must wake on a stop request.
- New examples use `init` and `ok`, with no `while (true)` and no filler `try`.
- A component's own ending never stops the rest of the process.

**Status.** Implemented in the five languages and Rust.

### 8.13 Reaction to missed deadlines and stale inputs: `on_miss`, `on_stale` (D-82)

With nothing declared, a missed deadline is reported on the console, at once and then at most every 10 s with the accumulated count, and the cycle continues. A schedule can declare more:

- `Schedule::on_miss(miss, after, within)`: react after `after` misses in the last `within` cycles (`within` ≤ 64: a bit mask, no dynamic memory). One isolated slow cycle is not a failure.
- `Schedule::on_stale(miss, after)`: the same after `after` consecutive cycles held by a stale input, with the input's name in the cause.

| `Miss` | What happens |
|---|---|
| `Warn` | reported, at most every 10 s (the default for deadlines; for stale inputs once per streak) |
| `Deactivate` | the component goes to `Inactive`: no step runs until something activates it |
| `Fault` | the error processing of ROS 2 (`ErrorProcessing`): transition `Error` (60, never requestable from outside); accepted by the component's code it leads to `Unconfigured`, refused to `Finalized`; the `lifecycle_msgs` event carries 60 or 61 |
| `Stop` | the run ends with `Stop::DeadlineMissed` or `Stop::Stale` |

Each reaction is reported as an error and leaves its **cause** in the status page, which `crom ps` shows next to the state (`deactivated: deadline: 3 of the last 5 cycles over 10ms`); returning to `Active` clears the cause and forgets the misses. The cause matters beyond display: supervised restart (D-112) treats "not active with a cause" as a fall and "not active without a cause" as intentional. When the system mode changes (D-121), each cycle resets its `on_stale` counters, so that old data from the gap of the change does not count.

Reactions only apply with the system clock: a cycle driven by a simulator or a recording says nothing about how late it is on the wall. Per language: C `crom_miss_t` and fields of `crom_schedule_t`; C++ `.on_miss(crom::Miss::Stop, 3, 5)`; Python `on_miss=('stop', 3, 5)`; Ada fields of the schedule.

A step that exceeds its declared **budget** (D-99) is counted (`budget_overruns`) and warned in the same way, with no new reaction.

**Why.** The reaction to a broken contract is part of the contract. Declared, it is visible, uniform across languages and known to `crom check` and to the modes (D-105).

**Rules.**
- With nothing declared the behaviour is a warning and nothing else.
- Counting misses uses no dynamic memory and no system call; the warning line is rate-limited.
- A reaction always leaves its cause in the status page.

**Status.** Implemented in all languages (example `watchdog`).

### 8.14 A step that never ends (D-104)

Deadlines are checked when the step finishes, so a stuck step (an infinite loop, a call that never returns) never triggers `on_miss`. It cannot be interrupted from outside in any language, and while a thread is in its step no life-cycle transition can be made (the barrier waits for it), so `Deactivate` and `Fault` are impossible.

- **Watcher.** One thread per process, `crom-watch`. Each cycle leaves it one atomic word: the instant its step started, or 0 outside a step (one write on entry, one on exit, no system call).
- **When.** The step is stuck when it has lasted more than `on_stuck(after, ...)` if declared, otherwise `max(10 × deadline, 1 s)`.
- **Reaction** `Schedule::on_stuck(after, Stuck)`:
  - `Stuck::Warn` (the default): reported once per stuck step, as an error, with elapsed time and deadline; the cause goes to the status page (`crom ps` shows `stuck 3.2 s`). If the step eventually finishes, that is reported too.
  - `Stuck::Exit`: reports and **ends the process with exit code 70** (`STUCK_EXIT`, as `EX_SOFTWARE`), the only thing that recovers a stuck thread. Under `crom deploy`, systemd starts it again; readers of its outputs hold by freshness meanwhile.
- There is deliberately **no `Deactivate` or `Fault`** for a stuck step: they cannot be performed, and promising them would be false.
- A stuck step counts as `lost` for the mode rules (D-105) and is not something supervised restart can repair (D-112).

The watcher is born with the component (`Component::new`, normally the main thread, before any real time), once per process. With no steps to watch it sleeps without a timeout; with cycles it waits on a condition until the next step in progress is due (on the monotonic clock), looks at cycles outside a step again after their threshold (never more often than every 50 ms), and a new set of cycles wakes it at once (D-168). Its start is a handshake: a component whose watcher cannot start is not made. At birth it puts itself under ordinary scheduling and on all processors allowed to the process (`crom_shm::rt::ordinary()`). It was first created inside the cycle's thread, where it inherited the real-time priority, the pinned processor and a seccomp filter; hence the general rule in section 8.3. What it cannot undo (a seccomp filter of the creating thread) is documented: create the component outside threads with filters.

Per language: C `stuck_after_ns`, `on_stuck`, `CROM_STUCK_*`; C++ `.on_stuck(2s, crom::Stuck::Exit)`; Python `on_stuck=(2.0, 'exit')`; Ada `Stuck_After`/`On_Stuck`.

**Status.** Implemented (example `watchdog stuck`). Not done: `crom check --live` reporting a stuck cycle as an error.

### 8.15 Integrated execution traces (D-50, D-143)

Every cycle of every component is traced by the core with no instrumentation: when it should have started, when it started, how long the step took, whether it was held. The Gantt chart of the whole system, across processes, comes without writing a line. The functionality follows that of the YAETS tracing library, and its file format is kept so that its analysis scripts work unchanged.

- **Own spans** inside a step, as scope guards: `ctx.span("x")` (Rust), `cycle.span("x")` (C++), `with cycle.span('x')` (Python), `Crom.Span` (Ada), `crom_cycle_trace`/`crom_step_trace` (C), `cycle.span(name, work)` (TypeScript, also with promises). In TypeScript the step runs in the JavaScript thread, which never touches the ring: it leaves each stretch in the state of the bridge (at most 64 per step, only inside a step) and the thread of the cycle writes them when it gets the answer (`crom_bridge_trace`, ABI 1.1).
- **No perturbation.** The component writes into a shared-memory ring, `<domain>/trace/<pid>-<n>.trace` (`crom_shm::TraceWriter`/`TraceReader`): 16384 spans of 32 bytes and a table of 256 names. The writer overwrites the oldest and **never waits**; no system call, no allocation. Each reader keeps its own position and counts what it lost. The file is written by another process, `crom trace record`.
- **Analysis.** `crom trace stats|hist|gantt|record`; export to the YAETS format and to trace JSON for Perfetto; `--file` reads a YAETS file; `crom trace --machine` reads another machine's trace (D-95). The reading and writing of these formats lives in the crate `crom-formats` (D-125).
- The trace also carries the longest lock wait of each step (`wait:<name>`, D-98) and mode changes (`/crom/modes`, D-105), and it is the basis of the black box (D-109).
- **A loop of a run is traced as a whole (D-143).** In a loop of `crom::run` each stage was traced (`/sensors_node:rt`), but the cycle that keeps the time of the loop belongs to no component: how long a whole cycle takes and how late it starts were only in the final report (`ChainReport::whole`). That cycle now has a trace of its own, `<component>:chain.<loop>` (`/system_node:chain.rt`), where the component is the one of the run (the one that leads the life cycle). Each cycle of the loop is one step of that trace, from before its first stage to after its last, with its due instant, so `crom trace stats|gantt|hist|record` give its duration, period and lateness as for any step. No cycle can take that name (a cycle name has no dot). A sequence that is not a loop of a run (`Sequence::run`, `Loop::run_alone`) has no name to say it with and keeps no trace of its own. It lives only in the core (`Sequence::run_until`, `activity::drive`), so every language has it, at the cost of one record per cycle of the loop. What a loop or a sequence says (its warnings) also carries its name.
- **Traces as answers of the core.** `crom::system::answer` gives `trace stats` (the figures of `crom trace stats`, made in the core) and `trace spans` (the newest 20 000 spans, to draw), following the traces for the time asked (1 s by default, at most 30 s): what a tool such as Crom Manager reads. Both give the last of the traces, not what the rings held before, as `audit` and `blackbox` give the last of what they keep.

**Why.** Tracing that must be added by hand is missing exactly when it is needed. Because the core runs every cycle, it can trace all of them at the cost of a few words per step.

**Rejected.** LTTng tracepoints as the first option (an external dependency and a set-up step for something the core can give by default).

**Rules.**
- Tracing never blocks and never makes a system call from the component; what does not fit is counted as lost.
- The YAETS file format stays readable and writable.

**Status.** Implemented. Missing: spans shared between components (that start in one and end in another), keeping the trace of a dead process for post-mortem analysis (`cromd` deletes it; the black box covers incidents), and tracing from a component without `run`.

### 8.16 Processes, criticality and languages

Composition in one process or isolation in several is decided **in the system description, not in the code**. The default rule is one criticality, one process: the store gives fault containment between processes (D-3), and a sequence or loop gives exact order inside one.

**Python is never real time**: its components run with ordinary scheduling, `crom check` rejects a Python component in a chain with a bound, and Python has no `Guarded`. TypeScript is in the same position (D-120). Real time is offered in Rust, C, C++ and Ada.

**Rules.**
- Do not add a feature that forces a deployment choice (one process or several) into component code.
- Do not offer a real-time guarantee in a language whose runtime cannot keep it.

**Status.** Implemented.

### 8.17 Analysis before running (pointer to D-99)

`crom check` proves, before anything runs, whether the real-time activities fit in the processors of each machine: cost from a declared budget (`budgets:` in the system file, or `Schedule::budget`) or measured live, the model taken from CROM's own declarations (priority from the deadline, pinned processor, a loop as one task, an `on <topic>` activity as sporadic), fixed-priority response-time analysis per pinned processor, and tighter chain bounds. It is described with the rest of `crom check` under D-99 and D-78. The caveat that belongs in any text about it: the analysis is as good as its costs, and a measured cost is not a guarantee.

**Status.** Implemented (D-99). The analysis also counts the blocking of locks with inheritance (D-98), activation jitter and context switches (Aud-5, D-139; section 11.6).

### 8.18 Scheduling of `cromd` as it relates to real time (D-80)

`cromd` does **not** run with real-time scheduling by default, because:

- it is outside the local data path (D-1);
- at priority 80 it would compete with 1 ms components;
- its Zenoh runtime is not real-time code, and its threads would inherit `SCHED_FIFO`;
- above the network interrupt threads (50 on `PREEMPT_RT`) it would delay the very packets it waits for;
- the network does not become bounded by it; that is what `max_age` is for.

The integrator can set it per machine with the `cromd:` key of `crom.system.yaml` (`realtime`, `nice`, `cpus`, `memory`, like a process), applied to its systemd unit. `crom check` warns if its priority is 50 or more, or not below a real-time component of its machine; `crom doctor` checks the `rtprio` and `nice` limits. The recommendation is `nice: -10`. The `PREEMPT_RT` measurement confirmed it: `cromd` did not take part and nothing suggested giving it real time.

**Rules.**
- Nothing on a real-time path may depend on `cromd` reacting in bounded time.

**Status.** Implemented; the default is confirmed on a laptop with `PREEMPT_RT` and pending confirmation on the robot.

### 8.19 Time partitioning: enforced CPU budgets (D-103)

Budgets today are **monitored** (D-99): an overrun is counted and reported, and `on_miss` reacts, but the step is not stopped. A real-time step that overruns can make lower-priority activities on the same processor miss their deadlines. Enforced budgets were designed and postponed.

The kept design has two levels, with plain Linux mechanisms:

1. **Activities: a kernel reservation (`SCHED_DEADLINE`).** A new mode `Realtime::Reserved`: the thread gets `runtime = budget` every `period` with `deadline = deadline`, and the kernel throttles it until its next period on overrun (`SCHED_FLAG_DL_OVERRUN` counted in `budget_overruns`). The kernel rejects a reservation that does not fit; `crom check` would say it earlier with an EDF analysis. `cpu()` with `Reserved` would be a validation error (the kernel does not allow pinning). It needs `CAP_SYS_NICE`; with `IfPermitted` and no permission it would fall back to `SCHED_FIFO` with a monitored budget and say so.
2. **Processes: a CPU cap**, `cpu_quota: 30%` per process in the system file, mapped to systemd `CPUQuota=`, for non-real-time work.

`crom ps` would show `dl 2ms/10ms` instead of `rt80`.

**Why postponed.** What exists covers the normal case: priorities from deadlines, `crom check` proves the fit, budgets are monitored, `on_miss` reacts, and Linux leaves 5 % of each processor to non-real-time work. Isolation between activities on one processor is for certifiable mixed criticality, and it costs `CAP_SYS_NICE`, the loss of `cpu()`, a new `unsafe` (`sched_setattr`) and a second analysis.

**Rejected.** Stopping the thread from CROM with a timer that demotes it (re-implements badly what the kernel does well, with signals and more `unsafe`, and no admission guarantee); fixed ARINC 653 windows (they need a hypervisor or certifiable operating system, C-10, after 1.0); cgroup v1 real-time groups (obsolete).

**Rules.**
- A contributor who wants enforced budgets starts from this design.

**Status.** Discarded for 1.0; the design is kept for after 1.0.

### 8.20 Reproducibility

Because a step works on the picture of its inputs taken at the start of the cycle, and because time is the domain clock (D-59), what a deterministic component computes depends only on what it is given. Two capabilities follow: **recording the inputs and replaying them bit for bit**, and **running in lockstep with a time source** so that the load of the machine does not change the result. Both are described under D-62. What takes part is what hands its loop to CROM (a run, a sequence, a loop); a program with a loop of its own goes by itself.

**Rules.**
- Do not let a step read anything that is not in its snapshot, the domain clock, or its own state: a hidden input breaks replay.

**Status.** Implemented for recordings (D-62) and with Gazebo as a time barrier (D-62 (2)).

### 8.21 Triggers between stages (D-144)

A stage of a sequence runs at its own rate **or because an earlier stage asks for it**. A
trigger has a name and belongs to the sequence (`Sequence::trigger`, `Loop::trigger`):

1. The step of a stage that declares it (`.raises(&t)`) raises it with `t.raise()`. That a
   stage runs or publishes raises nothing. Anywhere else, raising it is an error.
2. The later stages with `.on(&t)` run in that same cycle, in their order. It is gone when
   the next cycle begins.
3. `.at_most(hz)` sets the shortest gap between two runs of the stage. A trigger that comes
   sooner waits, and several that wait are one.
4. After a triggered run, the next one by the clock is a whole period away. A stage due by
   both runs once, and it counts as due by the clock.
5. A stage that is held or inactive uses the trigger up, as it does its turn of the clock.
6. Refused at start: a trigger that nobody raises or nobody listens to, `.on` in a stage
   before those that raise it, an `at_most` that does not fit between the rate of the stage
   and that of the sequence. A stage that runs in every cycle may listen to a trigger: nothing
   changes for it, and a program that gives each stage the rate of its configuration need not
   know which ones are slower than their loop.
7. The turn of a stage is decided once per cycle of the sequence, also when the work between
   cycles makes the beginning of a cycle start again (a stage asked twice used to sit out a
   cycle that was due).
8. The description of a program says them (`raises`, `on` and `at_most` of each cycle in
   `--crom-describe`), and `crom check` needs nothing more for its timing: a loop is counted
   with every stage in every one of its cycles, which a stage run for a trigger never
   exceeds. `crom trace` marks each cycle run for a trigger (`triggered`) and each trigger
   that had to wait (`deferred`).

**Why.** "New data, so localize, so control, in the same cycle" is what a navigation stack
needs, and with rates alone the reaction waits for the next turn. The order of the stages
stays the one declared, so the analysis still holds with `at_most` as the rate.

**Rejected.** A trigger "by data" in the core: a small stage that looks at `updated()` and
raises does the same with nothing new. (Revised by D-156, 8.23: such a stage runs only in the
cycles of its loop, so it cannot shorten the wait for data.)

**Status.** Implemented in Rust, C, C++, Python and Ada (C interface 1.2). Example
`on_new_data`.

### 8.22 Nothing unbounded in a real-time step, and what the analysis assumes is watched (D-139)

**What.** One rule for Aud-4 and Aud-5: **what the analysis assumes is declared, and watched
while running**, as the budget already was (D-99). Each figure that enters `crom check` has
its counter while the system runs, its warning and its line in `crom ps`.

**How: a real-time step that allocates (Aud-4).**

1. **The core knows when it is in a real-time step**: a mark per thread (a `thread_local`
   with a constant initialiser, no allocation) that `begin` sets and `end` clears in cycles
   declared `realtime` (activities, stages of loops, main cycle), also on a machine that does
   not grant real time, so that allocations are seen on the PC too.
2. **Who sees allocations.** In Rust, `crom::rt::Watching`, a global allocator that wraps
   `System` (one line: `#[global_allocator] static A: crom::rt::Watching =
   crom::rt::Watching::SYSTEM;`) and counts in a per-thread cell each allocation made under
   the mark: one load and one add, no system call, no lock. In C, C++ and Ada,
   `libcrom_watch.so` interposes `malloc`, `calloc`, `realloc`, `posix_memalign`,
   `aligned_alloc` and `memalign` on the C library and calls `crom_alloc_note` of
   `libcrom_c`; it is linked with `crom_watch_allocations(target)` in CMake or preloaded. It
   is a small C file, not a Rust crate, because it needs a **weak** reference to
   `crom_alloc_note` (stable Rust has none): in a process where `libcrom_c` is not in the
   global scope (Python opens it locally) it counts nothing instead of killing the program
   on its first `malloc`, and the page does not say `watched`.
3. **A visible error.** When the step ends, outside the mark, what was seen is counted in the
   report (`allocations`), in the status page (status format 8: `allocations`, and `watched`
   when the process watches) and in `crom ps` (", allocated in steps: N", only when it
   watches: without a watcher `crom ps` does not invent a 0), and said at most every 10 s ("a
   real-time step must not allocate"). The reaction is `on_alloc` in the schedule, like
   `on_miss`: `warn` by default, `fault`, `deactivate`, or `stop` (`Stop::Allocated`), for
   whoever wants it fatal in tests.

The core itself allocates nothing under the mark (`no_alloc.rs`, and `tests/watch.rs` with
exact counts); the C++ test linked with `libcrom_watch` also proves the C++ binding allocates
nothing in a step. Python and TypeScript have the field and it stays 0 (they are never real
time).

**How: what the analysis was missing (Aud-5).** See 11.6 for the equation.

1. **Blocking B.** The longest section of each `Guarded` is declared (`max_hold`, or
   `sections:` in the file; 8.9) and watched (`hold_overruns`). A shared state used by a
   real-time task without a declared figure is a warning ("not guaranteed"), as a step without
   a budget is.
2. **Activation jitter J.** Per machine, `timing: {jitter: 50us}` (how long a real-time thread
   takes to wake there, measured with `crom doctor` or `cyclictest` on the target). An activity
   `on <topic>` also inherits as jitter the response of its writer. `crom check --live` takes
   the largest start delay seen as measured, and says when a real-time cycle started later than
   the declared jitter.
3. **Context switches.** Per machine, `timing: {switch: 5us}`; each task pays two per
   preemption: `C' = C + 2·switch`.

**Why.** An analysis that assumes what nobody checks is a promise nobody keeps. Declaring the
figure and counting it while running makes a wrong assumption visible on the robot, not in a
post-mortem.

**Rejected.** Checking allocations only by review or in debug builds. Making the watching
allocator the default (it is the program's allocator, a choice of the program). A Rust crate
for the interposer (no weak symbols in stable Rust).

**Rules.**
- A new figure that `crom check` assumes comes with its counter, its warning and its place in
  `crom ps`.
- Nothing the core does in a real-time step allocates; `tests/watch.rs` counts it exactly.

**Status.** Implemented (C interface 1.1: `crom_alloc_note`, `crom_schedule_t.on_alloc`,
`crom_run_report_t.allocations`, `CROM_STOP_ALLOCATED`, `crom_guarded_set_max_hold`,
`hold_overruns`). Examples `costmap_guard` (with `max_hold`) and `metronome` (Rust, with
`Watching`: 0). An Ada program watches with `crom_ada_add_executable(... WATCH_ALLOCATIONS)`.
Missing: `allocations` in `crom_cycle_view_t` (C has it through the JSON of the system
view).

### 8.23 Triggers by data: a stage runs as soon as new data comes (D-156)

**What.** A trigger of a loop or sequence (8.21) may be raised by the core when new data
arrives on some topics, not only by the step of a stage. A stage that listens to it runs as
soon as the data is there, **also between two cycles of its loop**: the loop wakes up for it.
This shortens the time from a message to the reaction to it from up to a whole period of the
loop to the time it takes to wake up.

Two forms, the same mechanism:

```cpp
// A list of topics, from the configuration.
const crom::TopicTrigger data = rt.trigger("sensor_data", sensor_topics);
rt.add(sensors, step).cycle(kRealTimeCycle).on(data).at_most(max_hz).raises(perceptions);

// Or the inputs of the stage itself: no names written twice.
rt.add(sensors, crom::Inputs(scan, imu), step).cycle(kRealTimeCycle).on_new_data();
```

In the step, which topics brought data:

```cpp
if (data.fired()) {                 // there is data this stage has not had (a run for data)
  if (data.has_new(0)) {...}        // the first topic of the list
  if (data.has_new("/imu")) {...}
}
if (scan.updated()) {...}           // per port, as always: free inside a step (6.5)
```

**How.**

1. **A trigger by data is a trigger** (`crom::TopicTrigger`, Rust `crate::DataTrigger`) on
   topic names as a program has them: a relative one (`scan`, as configurations write them)
   is resolved as the component of the first stage that listens resolves the names of its
   ports, and `has_new` takes the name as it was given. `.on()`
   takes it like any other, `.raises()` does not, and it has no `raise()` (a step cannot raise
   it: the compiler says so). Its name goes to the description, `crom check` and the trace as
   the other triggers do.
2. **It watches without reading.** For each of its topics it follows the slots of their
   writers on this machine (and the gateway's, for data from elsewhere) with a **watcher**
   (`crom_shm::Watcher`): an entry of the slot's table of readers in a state of its own
   (`ENTRY_WATCHING`), so that the writer wakes it when it publishes exactly as it wakes a
   reader that waits (nothing changes on the path of the writer), but it takes no sample, pins
   no buffer, and is not a reader: not counted by `readers()`, not listed by `crom ps` or
   `topic info`, no lag (`inspect` counts it apart, `watchers`). It takes a place of the slot's
   readers (`max_readers`). The slot format goes to 7 and the store to 8: an older process
   would take the new state for a dead reader and free it. A counter of watchers in the slot
   header was rejected: sealed slots (D-113) let nobody but their writer map them for writing. Writers that come and go are followed by
   the discoverer of the process (D-170): it opens the watchers of new slots and the sequence
   takes its table between cycles; until then the first samples of a writer that comes later
   are seen at the cycles of the loop, as without the trigger.
3. **Raised at the beginning of a cycle.** The sequence compares the newest sequence number of
   each slot with what each listening stage had of it when it last ran: a topic is new for a
   stage if a sample came since **that stage's** last run (not the loop's), so a stage held
   back by `at_most` loses no notice. `fired()` and `has_new(topic)` say it in the step (bits
   the core has already, at most 64 topics per trigger).
4. **It wakes the loop.** Between cycles the loop sleeps until its next instant **or** until
   a watched word changes (one `futex_waitv` with that absolute deadline: no CPU while
   waiting). A cycle woken by data is a *data cycle*: only the stages that listen to the
   trigger run, and those that listen to triggers they raise; the stages that run by the
   clock (also those of every cycle) wait for their instant. The clock of the loop keeps its
   phase: a data cycle moves no clock cycle.
5. **At most.** For a stage on data, `at_most` bounds its runs **for data**, which come besides
   those of its clock (also for a stage that runs in every cycle of its loop: that is where the
   time is gained); without one, at most as many runs for data as its loop has cycles. A notice
   that comes sooner waits for a later cycle (rule 3 of 8.21), and several are one. So `at_most`
   may be more often than the loop, which 8.21 refuses for other triggers.
6. **What `crom check` counts.** A stage on data at its own rate plus its `at_most`. The
   cycles of the loop by the clock may wait for a data cycle in progress: the longest data
   cycle is added to their response time, and to the deadline check of the loop.
7. **More words than the kernel waits on** (128): the loop does not wake early for the rest;
   they are seen at the next cycle. A slot that cannot be watched (no place among its
   readers) is said once, and its data is seen at the cycles of the loop.
8. **With `on <topic>` of the schedule (D-49 (2), 8.10).** That is a simple cycle (not a
   sequence) run on the data of one of its own inputs: it waits on that input, which it reads.
   It stays as it is; a trigger by data is for the stages of sequences and loops. Time driven
   by a simulator or a recording does not wake a loop for data: its cycles are that time's.
9. **Seen while running.** The trace marks each run for data (`data`, with the topics), `crom
   ps` counts the data cycles of a loop, `--crom-describe` says the topics of each trigger.
10. **Languages.** Rust: `Sequence::trigger_on` and `Loop::trigger_on` give a `DataTrigger`
    (`fired`, `has_new`), `StageSetup::on` takes either kind and `on_new_data`. C (ABI 1.9):
    `crom_chain_trigger_on` (name and topics), in
    `crom_stage_t` a flag for the inputs of the stage (a field at the end, sized), and
    `crom_trigger_fired`, `crom_trigger_has_new`; C++, Python and Ada over it. TypeScript has
    no loops of threads (8.21), so no triggers by data either.

**Why.** A navigation stack reacts to its sensors: with rates alone, a scan that arrives just
after a cycle waits a whole period before anything looks at it. A stage that looks at
`updated()` and raises (what D-144 said instead) runs only in the cycles of the loop, so it
cannot shorten that wait, and costs a stage in every cycle. Declared, the core knows which
topics a stage reacts to, and `crom check` can say what they cost.

**Rejected.**
- A callback per message: CROM has none (a step works on a picture of its inputs, 5.1).
- A reader per topic for the trigger: copies, buffers and lag for data nobody reads there.
- Waking each stage alone: the stages of a loop share its thread and its order.
- Data cycles that run every stage: the stages by the clock would run more often than their
  loop, and the analysis would not hold.

**Rules.**
- A trigger by data is raised only by the core; nothing in a step waits for data.
- A data cycle runs only the stages that listen; the clock of the loop is never moved by data.

**Tests.** Raised by one topic and by several; new per stage across an `at_most`; a data cycle
between two clock cycles, with the clock keeping its phase; writers that come, go and restart;
a topic from the gateway; more topics than the kernel waits on; refused: `.raises` of a trigger
by data, `has_new` of a topic not in it, more than 64 topics; in every language; the time from
a publication to the step, before and after (EasyNav's sensors on the iCreate3). The core keeps
its 0 branches not covered (`tools/coverage_core.sh`).

**Status.** Rust core done (2026-12-23): `crom_shm::Watcher`, `crom::data_watch`, data cycles
in `Cycle`, the checks; tests of the core (`data_triggers`: a publication seen within 30 ms in
a loop of 10 Hz whose clock keeps its place, two topics, at_most, `on_new_data` with a writer
that comes later, what is refused) and of the watcher. Then C 1.9 (`crom_chain_trigger_on`,
`crom_trigger_fired`, `crom_trigger_has_new`, `crom_stage_t.on_new_data`; unsafe of crom-sys
544 -> 550, approved), Python (`trigger_on`, `DataTrigger`, `on_new_data=`), C++
(`trigger(name, topics)` gives a `TopicTrigger` without `raise()`, `Stage::on_new_data()`) and
Ada (`Create (T, Q, Name, Topics)`, `Fired`, `Has_New`, `On_New_Data`), each with its tests,
and the `on_data` example in Rust, C++, Python and Ada (a lidar out of step with a sequence of
5 Hz, each scan seen within milliseconds). The core keeps 0 branches not covered (CE-122 is
the one exception added). EasyNav's sensors run on a trigger by data on the topics of their
configuration (`SensorsNode::input_topics`, read from the parameters, so known when the loops
are made): in the Kobuki simulation (rt loop of 200 Hz, a scan every 100 ms) the time from a
scan written to the step of the sensors went from median 3.57 ms (mean 2.94, max 4.0) to
median 1.11 ms (mean 1.64, max 4.1), and to the controller from 3.64 to 1.24 ms; it reaches
the goal, also in safety mode. The longest stays: a scan that comes as a cycle begins waits for
that cycle. A loop that is idle wakes in about 0.1 ms (`on_data`).

### 8.24 Running a component: every activity it made (D-159)

**Status.** Merged into D-161 (8.25): `crom::run(node)` runs every activity the component
made, as part of the execution model there.

### 8.25 One execution model: components, activities, `crom::run` (D-161)

**Status.** Implemented (2026-12-24) in the core, the C interface (ABI 1.10), C++, Python
and Ada, with the examples and their tests in those languages; TypeScript since 2026-12-25,
through turns (ABI 1.12, see "As implemented" below). It replaces D-159 and the first draft of D-161. The use cases
were written with fmrico in `crom_ws/proposal_execution.cpp`.

**Why.** CROM had six ways to run code with its scheduling, `component.run`, `run_as`,
`Sequence`, `Loop`, activities with `crom::run(component, activities, loops)` and the run
of the process, plus the program's own loop. They overlap: an activity, a loop and a
sequence are the same idea, a thread with a schedule that runs steps. One rule made it
worse, because some features belonged to one way only. The trigger by data, for instance,
was an option of a stage, so a single component that wanted to wake on its data had to be
put in a loop of one stage. The model below keeps every feature (see the table at the end)
with three concepts.

**The model.**

1. **A component** has names, ports, parameters and one life cycle. It runs nothing by
   itself.
2. **An activity** is a step, a member function or a lambda, plus **when** it runs: its
   `Schedule`. It runs in a thread CROM makes and follows the life cycle of its component. An
   activity can also have steps of several components, run in order in one thread: a
   **chain**, which is what `Sequence` and `Loop` were.
3. **A `Schedule`** says when the activity runs and how:
   - when: by the clock (`crom::hz(10.0)`, `crom::every(1s)`), on new data of its inputs,
     on a trigger raised by another activity, on a request to a server it owns, or a mix of
     them;
   - how: deadline, real time, processor, budget, reactions, limits.
4. **`crom::run(...)`** runs every activity of the components and activities it is given,
   until Ctrl-C or until one of them ends. The calling thread drives the life cycles and
   runs no step, unless one activity asks for it (use case 18).

Leaving the API: `Sequence`, `Loop`, `run_as` (Python `run(cycle=)`), the lists of
`crom::run(component, {activities}, {loops})`, and `start`/`on_transition` as arguments of a
run.
Staying:
- `step()` + `schedule(s)` (D-157, D-174): a component with one way of executing declares it, and
  that is exactly an activity with its name; `node.run()` runs it, `node.run(schedule)` is the
  short form, `crom::run(a, b, c)` runs several, each with its own;
- the program's own loop with `crom::ok()`, `In::wait()`, `Rate` and `Throttle`;
- the cycle driven by the program (`crom_cycle_begin`/`end` in C, `Cycle::begin`/`end` in
  Rust), the layer the bindings and the TypeScript bridge are built on.

**The use cases** (C++; every language has them in its idiom):

```cpp
// 1. A component with activities. The component keeps what it made (D-159):
//    keeping an activity as a member is optional, only to refer to it later.
MyNode() : crom::Component("my_node")
{
  activity("count", crom::hz(10.0), &MyNode::count);
  activity("report", crom::every(1s), &MyNode::report);
  activity("inform", crom::every(20s), [this](crom::Cycle &) {inform_now();});
}
...
MyNode node;
crom::run(node);   // three threads, one life cycle; Ctrl-C stops them in order

// 2-3. On new data of its inputs (D-156): the thread sleeps until data comes.
activity("process", crom::on_new_data(chatter_), &Listener::process);
activity("process",
  crom::on_new_data(chatter_1_, chatter_2_).at_most(100.0).every(1s),   // and a clock
  &Listener::process);        // in the step: cycle.has_new(chatter_1_)
// On topics it does not read (what TopicTrigger did): crom::on_new_data("/scan", "/imu")

// 4. Periodic, on a picture of its inputs taken when each cycle begins.
activity("control", crom::hz(100.0).inputs(scan_, odom_).outputs(cmd_), &Robot::control);

// 5. Real time, and what to do when it goes wrong.
activity("control", crom::every(2ms).deadline(1ms).realtime(crom::Realtime::Required).cpu(2)
  .budget(400us).on_miss(crom::Miss::Deactivate, 3, 10).on_stale(crom::Miss::Hold)
  .on_stuck(50ms, crom::Stuck::Fault).on_alloc(crom::Miss::Fault)
  .on_daemon_lost(crom::Miss::Deactivate, 3s), &Motor::control);

// 6. Triggers between activities (new between threads; D-144 was inside one loop).
crom::Trigger path_ready = trigger("path_ready");        // plan() calls path_ready.raise()
activity("plan", crom::hz(2.0), &Planner::plan);
activity("follow", crom::hz(20.0).on(path_ready).at_most(50.0), &Planner::follow);

// 7. Serving (new: woken by a request, as by data).
activity("answer", crom::on_request(sum_), &Server::answer);
activity("work", crom::hz(5.0).on_request(fibonacci_), &Server::work);

// 8. Code for the life cycle and its start state.
start_in(crom::State::Unconfigured);
bool on_transition(crom::Transition t) override;        // or on_transition(lambda)
wheels.follow(base);                                     // one life cycle for both (D-68)

// 9. A chain: steps of several components, in order, in one thread (was Loop / Sequence).
crom::Activity rt("rt", crom::every(10ms).deadline(5ms).realtime(crom::Realtime::Required));
rt.add(sensors, &Sensors::read)
  .add(sensors, *this, &System::sense_rt)               // a method of another object
  .add(localizer, &Localizer::predict).inputs(odom).cycle("rt")
  .add(localizer, &Localizer::correct).hz(5.0)          // its own rate
  .add(controller, &Controller::compute).on_new_data();
crom::run(sensors, localizer, controller, rt);

// 10-11. Several components in one process; components without a class.
crom::run(camera, detector, tracker);
robot.activity("drive", crom::hz(20.0).inputs(scan), [&](crom::Cycle &) {...});

// 12. The simplest, like a ROS 2 timer (D-157): override step(), say how it runs in the
//     constructor and run it (D-174); run(schedule) is the short form.
schedule(crom::hz(10.0));                 // or crom::on_new_data(chatter_), crom::on_request(sum_)
node.run();                               // crom::run(a, b, c): each with its schedule

// 13. A ROS 2 program with CROM's scheduling, without a CROM component (D-124).
crom::Activity control("control", crom::every(2ms).deadline(1ms), [&](crom::Cycle &) {...});
crom::Activity ros("ros", crom::hz(100.0), [&](crom::Cycle &) {rclcpp::spin_some(node);});
crom::run(control, ros);

// 14. A rate read each time the component becomes active (D-147).
activity("plan", crom::hz([this] {return frequency_.get();}), &Planner::plan);

// 15. Ending and reports.
auto reports = crom::run(node);   // per activity; a chain as a whole and each step
std::cout << reports;             // cycle.stop(), max_cycles(n), handle_signals(false)

// 16. TF in an activity: taken in when its cycle begins, the component's buffer (tf()) and
//     its own (tf("name")); nothing to update by hand. With two activities each cycle sees
//     the buffer as it was when it began (a view, 14.9).
// 17. Without scheduling: while (crom::ok()) {...} with wait(), Rate or Throttle.

// 18. In the calling thread: a run with one activity runs it here (no thread is made);
//     with several, at most one says so.
activity("draw", crom::hz(30.0).inputs(image_).in_calling_thread(), &Viewer::draw);
activity("record", crom::hz(5.0).inputs(image_), &Viewer::record);   // a thread of CROM
```

**Rules.**

1. **The ports of an activity are known before it runs.** A real-time activity prepares
   all its ports first (fixed outputs, deferred discovery of inputs, 8.7), and `crom check`
   judges what each activity reads and writes. So an activity names its ports:
   - those in `inputs()`, `on_new_data()` and `on_request()`;
   - the outputs it writes, with `outputs()`.

   A component with a single activity names nothing: every port of the component is that
   activity's, as today. With several, writing an output that no activity named is
   `Error::Activity`, and the error says which activity should name it.
2. **One writer, one thread; no `std::thread`; one life cycle per component with its
   barrier.** These rules of 8.7 hold unchanged. A chain's steps follow the life cycles of
   their components.
3. **The calling thread.** It drives the life cycles. It also runs a step when the run has
   a single activity, or the one activity marked `in_calling_thread()`; two marked are
   refused before anything runs. Then the transitions happen between its steps, as with
   `component.run` today, and it may be real time as it is today.
4. **A component with no activity** stays alive until Ctrl-C: in the graph and in `crom ps`,
   answering its parameter and life-cycle services.
5. **One mechanism in the core.**
   - One public API and one `drive` with one list of work, with two engines inside
     (decided 2026-12-24): a **direct** engine for an activity of one step woken only by
     its clock (`Cycle::run_steps`, as today), and the **chain** engine (`Sequence`) for
     everything else, an activity on data, triggers or requests included, run as a chain of
     one step. Such a lone step is the cycle of its owner, with its execution contract
     (identity, policy, deadline, budget), its whole made from that contract, and one report
     with the step's measures and the thread's (D-167, 11.11). Merging the engines fully
     waits: a stage does not yet keep its place in the schedule table of D-49 and its relays,
     and that needs tests on the schedule table first.
   - The trigger by data, the trigger raised by a step and the wake on a request are one
     wait (`futex_waitv` on the words of the slots, the triggers and the servers), whatever
     the activity.
   - Who shares a `Guarded` is gathered by the core (decided 2026-12-24): a `Guarded` is
     registered with its component (`component.guarded(name, value)`), and at the start of
     a run the core shares it among the activities of that component and the chains that
     have a step of it. The program lists no users.
   - The calling thread drives the life cycles of every component in the run: this is the
     main new work in the core.
6. **Bare numbers are not schedules.** `crom::hz(10.0)` and `crom::every(1s)`
   (`std::chrono`), in place of a `Schedule(10.0)` whose unit a reader must guess.

**In the other languages.**

| Language | Idiom |
|---|---|
| Rust | `node.activity("count", crom::hz(10.0), \|cycle\| ...)?; crom::run(&[&node])?`; a chain borrows its components |
| Python | `self.activity('count', self.count, hz=10.0)`; `crom.run(node)`; `on_new_data=[...]`, `inputs=[...]`, `outputs=[...]`, `on=[...]` |
| Ada | `Count.Create (Node, "count", Crom.Hz (10.0), Handler'Access); Crom.Run (Node)`; a chain keeps the name `Sequence` (`loop` is reserved) |
| TypeScript | `this.activity('count', { hz: 10 }, (c) => this.count(c)); await crom.run(node)`; every step in the event loop of Node, so `in_calling_thread` adds nothing |
| C | `crom_activity_create` with a null stage and `crom_activity_set_step`, `crom_run(component, ...)` with empty lists: every activity it made; the new schedule and stage fields in ABI 1.10 |

**Equivalence: every feature of the API before D-161, and where it is now.**

| # | Before D-161 (C++ / Python / Rust / Ada / TypeScript / C) | Under D-161 | Use case |
|---|---|---|---|
| 1 | `component.run(schedule, [inputs,] step)` / `run(step, hz=...)` / `Component::run` / `Run (Node, S, Inputs, Report)` / `run({hz}, step)` / `crom_cycle_create` + loop | `node.run(schedule)` (one activity, calling thread), or `activity(...)` + `crom::run` | 12, 18 |
| 2 | `run(..., on_transition)` / `on_transition=` / `run_managed` / `On_Transition` / `onTransition` / `crom_stage_t.transition`, `crom_run(..., transition)` | virtual `on_transition()` or `component.on_transition(lambda)` | 8 |
| 3 | `Schedule::start_in`, `start=` / `start_in` / `Start` / `start` / `start_state` | `component.start_in(state)` | 8 |
| 4 | `Schedule::lifecycle_services`, `managed` (Rust) / `lifecycle_services=` / ... | the same, on the component (D-136 rule unchanged) | 8 |
| 5 | `run_as(name, ...)` / `run(cycle=)` / `Component::run_as` / - / `run({name})` / `crom_cycle_create_named` | `activity(name, schedule, step)` | 1 |
| 6 | `component.activity(name, schedule)` + `step(ports, fn)` / `activity(name, step, ...)` / `Component::activity` + `Activity::step` / `Activities.Create` / - / `crom_activity_create` | `activity(name, schedule, step)` with `inputs()`/`outputs()` | 1, 4, rule 1 |
| 7 | `Activity::step(this, &C::m)` (D-157) | `activity(name, schedule, &C::m)` | 1 |
| 8 | `crom::run(c, {acts}, {loops}, start, on_transition)` / `crom.run(c, acts, loops, ...)` / `run`, `run_managed`, `run_all` / `Activities.Run` / - / `crom_run` | `crom::run(c, ...)`: every activity of each component given | 1, 9, 10 |
| 9 | activities and loops of the process (D-124): `crom::run({&a})`, `crom::run(loop)` / `crom.run([...])` / `crom::process` / `Run (Activities, ...)` / `run()` without a component / `crom_run(NULL, ...)` | `crom::Activity name(...)` + `crom::run(a, b)` | 13 |
| 10 | `crom::Sequence` + `run(schedule)` / `Sequence` / `Sequence::run` / `Sequence` + `Run_Alone` / - / `crom_chain_create` + `crom_chain_run` | a chain (`crom::Activity` with `add()`), alone or `in_calling_thread()` | 9, 18 |
| 11 | `crom::Loop` + `run()` or in `crom::run` / `Loop` / `Loop::new`, `run_alone` / `Sequence` / - / `crom_chain_*` | a chain | 9 |
| 12 | `add(c, [inputs,] step[, on_transition])`, `add_managed`, `add(c, &C::m)`, `add(c, obj, &C::m)` | `chain.add(...)`, the same forms | 9 |
| 13 | stage `hz()`, `hz(lambda)`, `every()`, `hz_from`, `rates_from` / `Hz_From` | `.hz()` of a chain step; `crom::hz(lambda)` of an activity | 9, 14 |
| 14 | stage `deadline()`, `start_in()`, `cycle(name)` / `Cycle_Name` / `crom_stage_t.cycle` | the same on a chain step | 9 |
| 15 | `Trigger`: `raises()`, `on()`, `at_most()`, `at_most(lambda)`, `at_most_from` / `Raises`, `On`, `At_Most` / `crom_chain_trigger` | the same in a chain, and between activities (new between threads) | 6, 9 |
| 16 | `TopicTrigger` (`trigger(name, topics)`, `trigger_on`), `fired()`, `has_new()` / `crom_chain_trigger_on`, `crom_trigger_fired`, `crom_trigger_has_new` | `crom::on_new_data("/topic", ...)`, `cycle.fired()`, `cycle.has_new(...)` | 3 |
| 17 | stage `on_new_data()` / `On_New_Data` / `crom_stage_t.on_new_data` | `crom::on_new_data(inputs...)` of an activity; `.on_new_data()` of a chain step | 2, 3, 9 |
| 18 | `Schedule::hz`, `every` / `hz=`, `period=` / `period_ns` | `crom::hz()`, `crom::every()` | 1 |
| 19 | `deadline`, `realtime`, `cpu`, `budget` / `deadline_ns`, `realtime`, `cpu`, `pin_cpu`, `budget_ns` | the same in `Schedule` | 5 |
| 20 | `on_miss`, `on_stale`, `on_stuck`, `on_alloc`, `on_daemon_lost` | the same | 5 |
| 21 | `max_cycles`, `handle_signals` / `maxCycles`, `handleSignals` | the same | 15 |
| 22 | `Inputs(...)` (picture when a cycle begins) / `inputs=` / `Ports` / `Input_Set` / `inputs` | `.inputs(...)` | 4 |
| 23 | `In::max_age`, `Options::valid_for` | unchanged | 4 |
| 24 | ports owned by an activity through `step(ports, ...)` | `inputs()`, `outputs()`, `on_new_data()`, `on_request()`; all of the component with a single activity | rule 1 |
| 25 | `component.follow(leader)` | unchanged | 8 |
| 26 | `Shared`, `Mailbox`, `Guarded` (`share`, `set_max_hold`) | unchanged; who shares a `Guarded` is gathered by the core | 6 |
| 27 | `when_quiet()`, parameters applied under the barrier | unchanged | 14 |
| 28 | `RunReport`, `ChainReport` (whole and stages), `RunReports`, `operator<<` | a report per activity; a chain as a whole and each step | 15 |
| 29 | `Stop::Together`, `cycle.stop()`, an exception of a step ends the run | unchanged | 15 |
| 30 | `Cycle`: `number`, `now`, `span`, `late`, `skipped`, `deadline_misses`, `mode_changed`, `transition_done` | unchanged | all |
| 31 | `component.tf(cycle)`, transforms taken in when a cycle begins | per activity | 16 |
| 32 | a server answered in a periodic step or in the program's own loop (`wait()` + `serve()`) | the same, and `crom::on_request(server)` (new) | 7 |
| 33 | virtual `step()` + `node.run(schedule)`, `add(node)` (D-157) | `schedule(s)` in the constructor + `node.run()`, `run(schedule)` its short form (D-174); `add(node)` unchanged | 12, 9 |
| 34 | the calling thread runs the step (`component.run`, `sequence.run`, `loop.run`) | one activity, or `in_calling_thread()` | 18 |
| 35 | `while (crom::ok())` with `wait()`, `drain()`, `Rate`, `Throttle` | unchanged | 17 |
| 36 | the cycle driven by the program: `crom_cycle_begin`/`end`, Rust `Cycle::begin`/`end` | unchanged (the layer of the bindings and the bridge) | 17 |

No row is left without a place: nothing that could be done before D-161 is lost. Four
things are new:
- triggers between activities of different threads;
- waking on a request;
- `in_calling_thread()` with several activities;
- an output owned by an activity without being passed to a step.

**As implemented.** Where the code differs from the text above, and why:
- **Rust.** A chain keeps a type of its own, `Chain` (the former `Loop`), and
  `crom::run(&[&c], activities, chains)` takes the components, the activities of the
  process and the chains as three lists: Rust has no variadic functions. `run_as`, the free
  `run_managed` and `run_all` are gone; `Sequence` stays, hidden, as the engine of a chain.
- **C++.** The code for the transitions of a component is given with
  `component.set_on_transition(code)`: `on_transition` is the virtual of a class (D-157), and
  one name for both made `&C::on_transition` ambiguous. The process has
  `crom::set_on_transition(code)`.
- **Python.** A component's `on_transition`, a method or an attribute, is what a run calls;
  `crom.set_on_transition(code)` for the process, also usable as a decorator.
  `Component.run(cycle=...)` is gone.
- **Ada.** `Crom.Activities.Run` is overloaded (a component, several, the process); a list
  written in place is qualified (`Activity_List'(...)`, `Component_List'(...)`). The
  schedules without a clock are `Crom.On_New_Data`, `Crom.On_Request` and `Crom.On_Trigger`;
  a server is a port, so an activity can own it. The exception of a step of an activity a
  component keeps leaves `Run` as it was raised.
- **C.** `CROM_RUN_ON_NEW_DATA` wakes an activity on every input among its ports: the C
  interface does not tell `inputs` from `on_new_data`; the bindings give it both lists as
  ports.
- **Cleaned up after the first push (fmrico, 2026-12-24).** Rust `Component::run_managed`
  is gone, and `Component::run` starts where the component says (`start_in`) with its
  code (`on_transition`); C++ `run` lost its `on_transition` argument and
  `Schedule::start_in` (`component.start_in`, `set_on_transition` or the virtual); Python
  `run` lost `on_transition=` and `start=` (`start_in`, the `on_transition` attribute or
  method); Ada `Run` follows `Start_In` and `Set_On_Transition`. `Schedule::start_in` and
  `managed` stay hidden in Rust for the C interface (`crom_schedule_t`) and TypeScript.
  `SequenceReport` is `ChainReport`; `Sequence` stays, as the engine of a chain, hidden in
  Rust, out of `__all__` in Python and marked internal in C++.
- **A rate from the configuration** (row 13): `Activity::hz_from(f)` in Rust,
  `Schedule::hz_from(f)` in C++, the `rate` of the stage of an activity in C: asked each time
  the component becomes active; its schedule is the most often it runs. Such an activity runs
  as a chain of one step, which asks rates. Python, Ada and TypeScript: pending.
- **`crom::Trigger` declared empty** (D-160, C++): a member made later with
  `Component::trigger()` or the `trigger()` of a chain.
- **The process.** Its code for transitions and its starting state are given before the run:
  `crom::set_on_transition` and `crom::start_in` (C++), `crom.set_on_transition` and
  `crom.start_in` (Python), `Crom.Activities.Set_On_Transition` and `Start_In` (Ada); a run
  does not mix components with activities of the process.
- **A component with nothing to run.** A run of a component with no activity (or whose
  activities ran) lives until it is stopped, as a node that only spins.
- **A fix found on the way.** The runs of a chain step for data or a trigger were counted
  against the clock of the chain, late, since D-156: they are counted from when they
  started.
- **TypeScript: turns** (approved by fmrico 2026-12-24; ABI 1.12; implemented). No thread of CROM calls
  JavaScript, so the activities and the life cycle of a TypeScript run are those of the
  core, whose code hands each turn over and waits:
  - `crom::turns::Turns` (core): a step or a transition is handed over under the id of who
    it is (each activity, each component's life cycle) and its thread waits for the answer;
    whoever makes the steps takes the turns of all of them, one at a time (`next`, which
    waits), and answers each (`done`, which does not), naming stretches for the trace.
  - C: `crom_turns_*`, `crom_activity_take_turns` (the activity's step is that hand-over;
    its ports and triggers as `crom_activity_set_step`), `crom_component_take_turns` (its
    transitions). The steps are Rust closures inside crom-sys: no code of the caller is
    called by a thread of CROM.
  - One turns object per run, not per activity: Node keeps one `crom_turns_next` in the pool
    of libuv, besides `crom_run`, however many activities there are (the pool has 4 threads).
    A slow, asynchronous step keeps only its own activity waiting: the other activities'
    turns are taken and answered meanwhile.
  - What D-161 gives the other languages comes with it: one life cycle per component,
    `on_new_data`, `on_request`, shared triggers, outputs of their activity, deadlines.
  - Rejected: one bridge per activity (a thread of the pool held per activity: the pool
    would run out with five); activities emulated in JavaScript with named runs (each its own
    life cycle, no shared triggers, no data or request wake-ups).
  - As implemented: `crom_turns_fail` (a step or a transition that failed, with its reason:
    the run ends with it, not a refusal); `crom_turns_run` runs the components in a thread of
    CROM with the stack the core needs (a thread of the pool of Node has a small one: a
    failed configure overflowed it), ends the turns when the run is over, and gives the
    text of its failure (`char ** error`), which the caller cannot read in its own thread.
    While a step is handed over its activity's owner is lent (`Owner::lend`): the thread
    that makes the step writes the activity's outputs while the activity's thread waits.
    Between activities of the same Node program the core cannot tell writers apart (one
    thread, never two steps at once); that part is the program's. TypeScript API:
    `component.activity`, `component.trigger`, `startIn`, `setOnTransition`,
    `run(...components)` (crom_ts/node/src/component.ts, test/activities.test.ts).

**Rejected.**
- `Loop` as the name of the concept: fmrico's model calls everything an activity, and a
  chain is an activity with several steps.
- "The first activity that writes an output owns it": it is known too late for real time
  and for `crom check`.
- Removing `node.run(schedule)`: it is the first thing a beginner writes, a ROS 2 timer.
- Keeping `Sequence` or `Loop` as aliases: two names stay in documents and answers.

**Cost.**
- **API.** It changes in C++, Python, Rust and Ada, and TypeScript gets activities. The
  examples with activities, loops and sequences change in the five languages, and so do
  their tests.
- **EasyNav.** After D-160 and D-161 the port is reviewed as a whole, to read as a clear
  CROM example:
  - the `SystemNode` builds its three chains (`rt`, `main`, `slow`) without the
    `crom::Loop` objects and the lists of `crom::run`;
  - plugins and nodes declare their ports without `std::optional` (D-160);
  - tests move from `run_as` to activities.

  Only scheduling, ports and life cycle are touched, never the algorithms.
- **Core.**
  - one runner for activities and chains;
  - the calling thread driving several life cycles;
  - triggers between threads;
  - the wake on a request;
  - the sharing of `Guarded`.
- **C interface (ABI 1.10).**
  - a null stage and `crom_activity_set_step`;
  - `crom_run` with empty lists;
  - schedule fields `on_new_data`, `at_most_ns`, `in_calling_thread`, and the inputs,
    outputs and servers of an activity.

  It adds new `unsafe` blocks in `crom-sys`, to be counted and approved before the budget
  is raised.
- **Documents.** api-*.md and the book.

### 8.26 Waking on the data of ports a step does not own (D-162)

**Status.** Implemented (2026-12-24), with the amendment below; accepted by fmrico.

**Why.** EasyNav wakes the step of its sensors as soon as any sensor has new data: a trigger
by data of its real-time chain (D-156) on the topics the parameters name
(`rt.trigger("sensor_data", sensors.input_topics())`). Two things are wrong with that:
- **Remaps.** The trigger watches names, taken once. A sensor remapped while EasyNav runs
  (`crom remap`) reads its new topic, and the trigger goes on watching the old one: the step
  no longer wakes for that sensor. Since D-161 the trigger of a step on its *own* inputs
  (`on_new_data`) follows its ports when they move; a trigger on a list of names cannot.
- **Names twice.** The topics are said in the parameters and again in the trigger, with a
  limit of 64 that EasyNav has to check (`kMostTopics`).

Making the inputs the step's own (`.on_new_data()` with `crom::Inputs(...)`) is not the
answer either:
- **Ownership.** The inputs are read by another activity of the sensors node too (`sense`,
  points for whoever looks), and an input of one step is not read from another thread.
- **Picture.** An input given to a step is frozen when the step begins; the perception
  handlers drain their inputs themselves.
- **Freshness.** An input with `max_age` that goes stale holds the step: the whole step of
  the sensors would stop, where today EasyNav decides what a silent sensor means.

**What.** A trigger by data on *ports*: it wakes the steps that listen to it as soon as one
of the ports has new data, and it does not take them. The ports go on being read, drained
and checked by whoever reads them, as before.

```cpp
// C++: a trigger of the chain on the inputs of the sensors, whatever topics they read now.
sensor_data_ = rt.trigger_on_ports("sensor_data", sensors.inputs());   // crom::Inputs, not owned
rt.add(sensors, *this, &SystemNode::sense_rt).on(sensor_data_);
```

```rust
// Rust
let sensor_data = rt.trigger_on_ports("sensor_data", &[&scan, &cloud])?;
```

- **The topics are the ports'.** The trigger watches the topics the ports read when the chain
  starts, and follows them: when a port moves (`crom remap`), the watch looks at its new
  topic (the mechanism of D-161: a counter of moved ports, the sequence rests, the watch
  takes the new topics). No list of names, no limit but the 64 of a trigger by data.
- **Nothing is owned.** A port in such a trigger is not given to the step: no picture, no
  freshness contract applied by the step, no ownership. `fired()` and `has_new(i)` say which
  port (by its place in the list) has data the step has not had.
- **An activity too.** `crom::on_new_data_of(ports...)` in the schedule of an activity: it
  wakes on those ports without owning them (where `crom::on_new_data(inputs...)` owns them).

**How.**
- A port keeps the topic it reads now in a small shared cell (an `Arc` with a lock that is
  taken only when the port moves, and to read it once per move), so that the thread of the
  chain reads it without touching the port, which belongs to another thread.
- The data watch of the sequence holds those cells for a trigger on ports, and takes their
  topics again when the counter of moved ports changes (`Begin::Rest`, D-161).
- C interface, ABI 1.11: `crom_chain_trigger_on_ports(chain, name, ports, count, &trigger)`, next to
  `crom_chain_trigger_on` (the C names lost "loop" in 1.11 too, see below), and
  the flag `CROM_RUN_ON_NEW_DATA_OF` with the ports of the stage marked as not owned. The
  ports list reuses the checked list of `crom_port_t` of stages: no new `unsafe` expected
  beyond reading that list, to be measured.

**Cost.**
- Core: the shared cell of the topic in each port; the watch on ports; tests of a remap while
  waiting, of several ports, of a port read by another activity.
- Bindings: the trigger on ports and `on_new_data_of` in Rust, C, C++, Python and Ada.
- EasyNav: `SensorsNode::inputs()` (the inputs of its perception handlers) and one line in
  `SystemNode::add_rt_steps`; `input_topics()` and the check of `kMostTopics` go.

**Amendment (2026-12-24, accepted): ports given later.** Found while porting EasyNav:
its sensor inputs are made by the perception handlers when the sensors node configures, and
destroyed when it cleans up, while the chain and its triggers are made before anything is
configured. A trigger that takes its ports when it is made cannot be made then, and after a
reconfiguration it would watch inputs that are gone. So a trigger on ports may be made with
none and be given them later, and given others whenever they change:

```cpp
sensor_data_ = rt.trigger_on_ports("sensor_data", crom::Inputs());  // nothing watched yet
rt.add(sensors, *this, &SystemNode::sense_rt).on(sensor_data_);
// in the transition that configures the sensors, and again after each reconfiguration:
sensor_data_.watch(sensors.inputs());
// in cleanup:
sensor_data_.watch(crom::Inputs());
```

- `watch(ports)` replaces the ports, from any thread, between or during cycles: the list is
  swapped under the trigger's lock and the counter of moved ports is raised, so the chain
  takes the new topics between its cycles (the same path as a remap, D-161). Places of
  `has_new` are those of the last list given.
- A trigger with no ports wakes nothing; it is not an error (a robot with no sensors).
- An input that is destroyed while watched only stops being followed: the trigger keeps its
  topic cell (shared), never the input. The program gives the new list, or an empty one.
- Rust `DataTrigger::watch(&[&dyn InputPort])`, C `crom_trigger_watch(trigger, inputs,
  count)` (on a trigger made by `crom_chain_trigger_on_ports`, also with count 0), C++
  `TopicTrigger::watch(Inputs)`, Python `trigger.watch([...])`, Ada `Watch (T, Inputs)`.
- Not offered: `watch` on a trigger by names (its topics are its names) or on one a step
  raises.

**As implemented.**
- Rust `Chain::trigger_on_ports` / `Sequence::trigger_on_ports(name, &[&dyn InputPort])`
  and `DataTrigger::watch`; `InputPort` (sealed) is `In`, `DynIn` and `BytesIn`. Each input
  keeps its topic in a `TopicNow` cell (a lock taken only when it moves or is read between
  cycles); a move by the program bumps the counter of moved ports too, so the watch follows
  `In::remap` as well as `crom remap`.
- C `crom_chain_trigger_on_ports(chain, name, inputs, count, &trigger)` takes `crom_in_t`
  handles (not `crom_port_t`: only inputs make sense) and `crom_trigger_watch`; ABI 1.11.
- C++ `trigger_on_ports(name, crom::Inputs(...))` (not an overload of `trigger`: with a
  braced list of names it would be ambiguous) and `TopicTrigger::watch(Inputs)`;
  `Inputs::add` is public, for a list made piece by piece. Python `trigger_on_ports` and
  `DataTrigger.watch`; Ada `Create (T, Q, Name, Inputs : Input_Set)` and `Watch`.
- With the rename of D-162 the C names lost "loop": `crom_chain_t`, `crom_chain_*`; `crom
  ps` says `[chain rt]`, traces `/component:chain.rt`, the description `chain:`.
- EasyNav: `SensorsNode::inputs()` (each perception handler adds its own,
  `PerceptionHandler::add_inputs`); SystemNode makes the trigger with the inputs there are
  and watches the new ones after each configure, none before cleanup or shutdown.
  `input_topics()` and the check of `kMostTopics` are gone.

**Rejected.**
- Triggers on names that are re-resolved: a name says nothing of which port moved.
- Owning the inputs (`on_new_data`): see "Why".

### 8.27 What the bindings did by themselves, in the core (D-163)

**Status.** Approved by fmrico 2026-12-24 ("arregla todo para la 1.0"); implemented (ABI 1.13).

**Why.** An audit of the bindings against the core-only rule found behaviour written in
each language: four copies that had drifted into different results, and duplicated rules.
For 1.0 each moves to one place in the core, reached through the C interface:

| Was in the bindings | Now |
|---|---|
| A generic output refused bytes without a little-endian CDR header (C++, Python, Ada, TS); C and Rust published them | `BytesOut::set`/`set_with` refuse them (`Error::Argument`) for everyone |
| The accept loop of a single-goal action server, with its filter: three behaviours | `crom_action_server_accept(server, decide, user, &taken, &error)`: without `decide` the goal is taken undecoded; `decide` returns `CROM_OK` with whether to take it, or the status of its failure (`CROM_ERR_MESSAGE`: it could not read it; refused, the first failure said at the end); it stops at the first goal taken |
| `serve(answer)` of a service: three error policies | `crom_server_serve(server, answer, user, &served, &error)`: `answer` fills the response with `crom_reply_set`; a request it cannot read (`CROM_ERR_MESSAGE`) or code that failed is not answered, the others still are, and the first failure is said at the end; an error of the library ends it at once |
| `at_most` in Hz turned into nanoseconds in each binding | `crom_schedule_at_most_hz(schedule, hz)`, checked by the core |
| The period of an activity with no clock (100 ms) copied in each binding | `period_ns` 0 with `CROM_RUN_WITHOUT_CLOCK`: the core's own look |
| `has_new` by a topic's name, looked up in each binding's list | `crom_trigger_has_new_topic(trigger, name, &has)`, on the core's list |
| Whether a component written as a class offers the lifecycle services (C++, Python) | `CROM_LIFECYCLE_SERVICES_BY_START`: offered unless it starts active, whatever `managed` says |
| `crom.testing` made domain directories and faked the daemon's lock by hand (Python) | `crom_testing_domain_create`, `crom_testing_fake_daemon_create`/`_destroy`: the core's `TestDomain` and `FakeDaemon` |

Also in the bindings, without new C: TypeScript asks the core for names (`crom_in_topic`,
`crom_out_topic`, `crom_component_name`) instead of keeping what the program gave, and
takes 0 (do not wait) and `Infinity` (no limit) as the core does; Ada takes 0, allows 64
inputs, and leaves periods to the core; Python waits in one call of the core.

**And what was missing, for 1.0.** TypeScript: the server of several goals, `Rate`, a
client's `take`/`wait` by sequence, an action client's `wait`, `serve_parameters`,
`Param.given`, `Out.readers`. Ada: `GoalsServer`, `serve_parameters`, a client's
`wait`/`take`/`call_wait`, remote parameters, the component's name, the zero-copy calls of
shared states and mailboxes, `Rate` by period. C++ and Python: an action client's `wait`.

**Found on the way, fixed in the core.**
- The waits of inputs, servers and clients (`Sources::wait`) and of an action client did not
  wake when the process was asked to stop; Python hid it waiting in slices. They look at
  least every 50 ms and end with nothing new (test `stop_wakes.rs`).
- A lone activity that did its cycles said `step`, not `max_cycles`.
- In the bindings: a callback from C is at library level in Ada (`Crom.Glue`: a nested one
  needs an executable stack); a handle in use by code the core runs (`serve`, `accept`)
  refuses other calls (`WouldBlock`) in Python and TypeScript.

**Rejected.** Keeping the checks in the bindings as well as in the core: they drift.

### 8.28 A bench that takes CROM to its limits (D-164)

**Status.** Accepted by fmrico (2026-12-25); scale, faults, dynamics, duration, real time
under load and network implemented (`crates/crom-stress`, its README lists each scenario, its
invariants and its levels; the bridge to DDS, `crom_dds_bridge`, a colcon-built program, is not
started by the bench). Bindings, tools and concurrency tooling are next. What the bench found is
fixed (D-165; the seat of a reader that dies after its slot closed, 8.2) or kept as an ignored
regression test until fixed: `Modes` keeps every request it sent; a writer killed but not yet
collected is taken for corrupt sealed memory; writer discovery reads the whole directory from a
real-time thread between cycles (late cycles, a new writer unseen for up to 1 s); a client
keeps only the highest request number answered, so answers given in another order than asked
are lost in silence, as the results of actions that end in another order, and the gateway
never sends the first message of a slot (a writer that comes while a subscriber outside
listens, an elastic output that grows) (`two_machines`); a component of a domain first used
while `/dev/shm` is full dies of SIGBUS (a file given its length before its memory, kept when
the memory is refused), and each output refused for want of memory leaves its registry file
(`shm_full`; the four in `crom-stress/tests/found.rs`).
The quick `soak` waits for the second fix; the quick `rt_churn` fails at times until the
third; the quick `two_machines` and `shm_full` wait for the last ones. fmrico: "CROM tiene que ser robusto
como una roca. Nuestro banco de pruebas debe llevarlo al límite, en todas sus dimensiones, y
comprobar que no falla." Without sudo: the network (network namespaces, veth, netem) and a full
`/dev/shm` (a small tmpfs) run in a user namespace of the bench's own; the full level at most
8 hours.

**Why.** What exists checks pieces: the models (loom, proptest) of the store and the rings,
fuzzing of CDR, messages and YAML, `crom_bench` (latency, throughput, the worst case of each
primitive), fault injection (`crom fault`), the fake robot. Nothing takes the whole system to
its limits at once and checks that it does not fail. The bench does, with invariants checked,
not only numbers measured.

**What.** A package `crom_stress`: scenarios, each a set of processes started from a
description (counts, rates, sizes, durations, faults, seed), a checker that reads what they
report and what the system shows, and a report. Every scenario is reproducible from its seed.

| Dimension | Scenarios |
|---|---|
| Scale | hundreds of components and processes, thousands of topics; readers of a topic up to its limit; many servers, clients, action servers and goals at once; messages up to their capacity and elastic outputs growing; rates from 1 to 10 kHz |
| Duration | hours of the scenarios above, watching memory (RSS), file descriptors, threads and what is left in `/dev/shm` |
| Real time under load | latency, jitter and late cycles with CPU, memory and I/O saturated (stress-ng); zero late cycles where real time is granted |
| Faults | SIGKILL at random of writers, readers and the daemon, also in the middle of a write; restarts; a full `/dev/shm`, few file descriptors, no memlock (ulimit, cgroups) |
| Dynamics | remaps all the time under load; components born and dying in a loop; life-cycle transitions at 100 Hz; reconfigurations; mode changes |
| Network | zenoh between two machines (two network namespaces) with loss, delay, reordering, duplication and cuts (netem); the bridge to ROS 2 (rmw_zenoh nodes) under load, against two ROS 2 nodes over the same link |
| Concurrency and memory | loom and miri extended; fuzzing of the C interface's arguments, system files and recordings; TSAN and ASAN on the C and C++ bindings |
| Bindings | the same scenarios with components in C++, Python, Ada and TypeScript (many asynchronous activities on turns) |
| Tools under load | `crom ps`, `top`, `trace`, `graph` and Crom Manager with thousands of topics |

**Invariants checked** (a failure stops the scenario, keeps its logs and its seed):
- sequence numbers grow per writer; no torn read; nothing lost beyond what the options allow
  (history, latest-only), and what is lost is counted;
- every request answered once, every goal ends once;
- no crash, no hang (a watchdog per process), every process ends cleanly when told;
- deadlines: no late cycle where real time is granted; elsewhere, counted and bounded;
- resources bounded: RSS, descriptors and threads stop growing after warm-up; nothing left in
  `/dev/shm` or the domain directory after the end; the daemon cleans after killed processes;
- what the tools show matches what the scenario did.

**Levels.**
- **quick**: a few minutes, every dimension at a small size, no sudo; part of the full battery.
- **full**: up to 8 hours, every dimension at its limit; announced and launched by hand. Netem,
  network namespaces and the tmpfs of a full `/dev/shm` need no root: the bench is root in a
  user namespace of its own. What needs root on the machine (stress-ng's limits, cgroups) runs
  under sudo configured without a password for those commands, or is launched by fmrico.

**Order.** Scale and faults first (where a middleware breaks), then dynamics, duration, real
time, network, bindings, tools; concurrency tooling alongside. Each dimension lands with its
quick scenarios in the battery.

**Rejected.** Only longer versions of the existing tests: they do not combine dimensions
(faults during remaps under load) and do not check invariants across processes.

### 8.29 A writer that moves keeps what it kept (D-165)

**Status.** Accepted and implemented (fmrico OK 2026-12-25).
Found by the stress bench (D-164, `many_services`).

**The bug.** An elastic output whose readers hold every buffer is rebuilt
(`RawOut::reshape`): a new slot for the same topic, numbering continued, the old slot
closed. Its history went with the old slot. A reader finds new writers only when it looks
(`Sources::refresh`), so a slot that lives between two of its looks is never seen, and all
that was published there is lost for that reader, whatever the history depth. With 16
clients on a server, the reply slot grew 4 -> 8 -> 16 -> 26 buffers in about 15 ms; clients
that skipped the middle slot lost every answer given there (some, all 50 of theirs).

**The fix** (`crates/crom/src/io.rs`, about 30 lines):
- **Lineage in the name.** The slot of a reshape is called `<id>_<n>` (the writer's id,
  then how many times it grew), so a reader tells "the same writer, moved" from a new one.
  Nothing else reads the writer id (checked: the parsers of `pid-n` are of status files and
  processor lists).
- **The writer carries its history.** `reshape` copies the old slot's history into the new
  one, with the same sequence numbers, stamps and checks (the integrity check still holds).
  Once per reshape, which is rare.
- **The reader does not deliver twice.** Attaching to a slot with history whose lineage is
  one it reads, the new source inherits the old one's key, what it had taken and its
  checks; the old one gives nothing more and is forgotten as any gone slot. A side effect:
  `SampleInfo::writer` no longer changes when its writer reshapes (better: it is one writer).
- Topics without history are as before (latest value).

**Test.** `history.rs::a_reader_that_missed_a_slot_between_two_looks_still_gets_what_it_held`,
deterministic (two reshapes while two readers do not look): fails without the fix (sequences
2 and 3 lost), passes with it. `crom_stress run many_services`: 26 of 26 runs pass (6 of 7
failed before).

**Open.**
- The gateway's slots in cromd (`gw-<pid>-<n>`, a new one for each larger slot) may lose the
  same way if they keep a history: to check with a stress scenario through the gateway.
- In theory a directory listing that showed neither the old slot nor the new one in one look
  would forget the old source before the new one inherits, and the copied history would be
  delivered twice; tmpfs lists in creation order, so it does not happen there.

### 8.30 What watches never fails in silence (D-168)

**Status.** Implemented. From the independent audit of 2026-12-24 (I03, RT-06 in its code
part, SAFE-03 in its documented part, N08, I04, I05, I39, I16, TIME-03, I08, I10 = SAFE-06)
and its verification on `e15cd32`. The threads of a run of activities borrow what they run,
so they are made with `std::thread::Builder::spawn_scoped` (an error, not a panic) and held
at a gate until all were made and are there (5 s), instead of `crom::Worker`.

**The problem.** The parts of CROM that watch or decide for others can fail without anybody
knowing, or wait without bound:
- **The stuck watch** (`watch.rs`) sleeps a quarter of the shortest threshold it knew; a step
  registered meanwhile with a shorter one is looked at only after that sleep, so a short step
  that ends by itself is never marked (I03). A step that ends while the watch publishes it
  can stay "stuck" for ever and drive the modes to safe. If its thread cannot be made, `start`
  only records it, even with `Stuck::Exit` declared (RT-06).
- **Activities** (`activity.rs`): if a thread cannot be made, the program hangs: the threads
  already made wait for a start that never comes (N08).
- **The modes manager** (`cromd/src/modes.rs`): a failed initialisation ends its thread
  normally and nobody restarts it (I04); a board that cannot be read ends the evaluation of
  every following rule (I05); with a stale topic and the system already in the target mode,
  it wakes every millisecond (I39), against 3.3 "Light".
- **The domain clock reader** (`crom-shm/src/clock.rs`) spins and yields while the source is
  in the middle of a write: a real-time reader on the source's CPU may never let it finish;
  an error querying the source's lock is taken for its death, and time jumps to the system
  clock in the middle of a simulation (I16, TIME-03), against 10.2.
- **Real-time guards** (`Pinned`, `RealTime`) are `Send`: dropped on another thread they
  restore that thread and leave the first one pinned (I08).
- **`Guarded<T>`** recovers a poisoned lock silently: after a panic in the middle of an update
  the next user sees the half-written state as if it were whole (I10).

**Decision: three rules, applied to each of them.**
1. **Starting is a handshake.** Whatever watches or decides (the stuck watch, the modes
   manager, the supervisor, each thread of an activity) answers `Ready` or `Failed(reason)`
   before the caller goes on, within a bound. The caller turns `Failed` into an error of the
   start, never a log line. A worker that ends without being asked is a failure, whether or
   not it panicked, and its owner says so and restarts it where a restart is defined (the
   modes manager). Threads are made through `crom::Worker` with a result, and a group of
   threads is released only when all were made (N08).
2. **Every wait has a deadline and a wake.** The stuck watch waits on a condition with the
   next due time computed from a monotonic clock and a generation of its register, so a new
   step with a shorter threshold wakes it (I03); publishing "stuck" is checked against the
   step's generation after it is written, and undone if the step ended meanwhile. The clock
   reader waits on the futex the source already wakes, with a bound, instead of yielding;
   an error reading the source's lock is "unknown", the last coherent reading is kept with its
   age, and only a source known dead hands the clock over (I16). The modes manager computes
   its next wake with the same eligibility as its rules, so a rule that cannot change anything
   does not wake it (I39).
3. **Unknown is a state, not a default.** A rule of the modes whose input cannot be read is
   "unknown" for that rule only; the others are still evaluated, and what an unknown
   supervision input does is the table's choice (`on_unknown`, default: keep the mode and say
   so) (I05). An age that cannot be measured is not zero.

**Guards stay on their thread.** `Pinned` and `RealTime` are `!Send`, and a cycle gives them
back on the thread that took them, when its run ends (I08).

**A poisoned `Guarded` is poisoned.** After a panic inside `with`, the next access returns
`Error::Poisoned` until the owner calls `recover(|state| ...)`, which validates or rebuilds
the state and says so in the trace (I10). Internal locks of the core follow the same rule
where a half-done update could be seen.

**What the manual says (SAFE-03).** The safety manual's table of detection times shows, per
mechanism, the threshold, the interval of observation and the scheduling it depends on, and
that the watch runs as an ordinary thread: under a real-time task that never yields on every
CPU it has no bound. Measured values stay labelled as measured.

**What it replaces.** The sleep of `look`, the boolean `looking` of `start`, the spin of
`state_of`, the early returns of `rule`, `next_stale`'s own filter, the silent `into_inner` of
`Guarded`.

**Tests.** The audit's probe C (a 20 ms step after a 4 s one is marked), the publish/leave race
forced with barriers, a thread factory that fails at position k (the run returns an error and
every thread ends), a modes manager whose `Keeper` fails (said and retried), an unreadable
board with a stale topic in both rule orders, the modes manager in safe with a sensor
unplugged (no wakes in 10 s), a clock source stopped in the middle of a write and an
unreadable lock (bounded wait, no jump), a `compile_fail` sending a guard to another thread, a
panic inside `Guarded::with` (the next access is `Poisoned`).

**Rejected.** Raising the watch's frequency: more CPU, the same race. Clearing a poisoned
`Guarded` automatically: hides exactly what the poison says.

### 8.31 A component says how it runs (D-174)

**Status.** Implemented. Accepted by fmrico (2026-12-25). Found writing the site's code
examples (each a ROS 2 program and the same in CROM, D-173 rule 2).

**The problem.** The simplest form, a class that overrides `step()` and is run with its rate
(`node.run(crom::hz(10.0))`, use case 12), stops being enough as soon as:
- its schedule names its own ports (`on_new_data(chatter_)`, `on_request(sum_)`), which only
  the class knows, while `run(schedule)` is called from outside it;
- several such components with different rates run in one process: `crom::run(a, b, c)`
  takes components with activities, not a rate for each;
- in Python, `run(...)` has no `on_new_data` nor `on_request`.
So five of the ten examples had to use activities for a component that executes in one way,
which is what activities are not for (they are for a component with several ways of
executing).

**Decision.** A component with `step()` declares, in its constructor, how it runs:

```cpp
Listener() : crom::Component("listener")
{
  chatter_ = connect_in<String>("/chatter");
  schedule(crom::on_new_data(chatter_));     // or crom::hz(2.0), crom::on_request(sum_), ...
}
...
crom::run(talker, listener, server);          // each with its own schedule, its own thread
listener.run();                                // alone, in the calling thread (use case 18)
```

```python
class Listener(crom.Component):
    def __init__(self):
        super().__init__('listener')
        self.chatter = self.connect_in(String, '/chatter')
        self.schedule(on_new_data=self.chatter)   # or hz=2, on_request=self.sum, ...

crom.run(Talker(), Listener(), Server())
```

- `schedule(s)` is exactly `activity(<component name>, s, step)`: one activity, made by the
  core, with the component's name; describe, check, reports and the trace see an activity, as
  today. No second execution path.
- `run()` without arguments runs the declared schedule; `run(schedule)` stays as the short form
  of `schedule(schedule)` + `run()` for programs that set the rate from outside.
- A component that declares a schedule and also has activities is an error at `run`, saying
  to make the step one more activity: one way to say how a component runs.
- Every language gets the same: `schedule` with every option of a `Schedule` (rates, data,
  requests, triggers, deadlines, real time), decided in the core; Python's `run`/`schedule`
  take `on_new_data` and `on_request` like `activity` does.

**Rules.**
- One way of executing: `step()` + `schedule`. Several: activities.
- The site's examples use the simplest form that fits.

**Rejected.** A `schedule()` virtual method returning the schedule: the class would build it
before its ports exist in some languages; a call in the constructor, after the ports, works the
same everywhere.

**As implemented.**
- **Core.** `Component::schedule(schedule)` is `activity(<its name>, schedule)` with a mark: the
  activity is the component's declared schedule. A second one is refused when it is made (its
  cycle has the component's name); a run refuses a component whose declared schedule comes with
  other activities of it, given or kept, saying to make the step one more activity. The run takes
  it as any activity: alone, in the calling thread. The declared schedule's `lifecycle_services`
  says whether the component offers the services of a managed node (the run that drives it takes
  it); its `handle_signals` is not used, the run takes the signals as any run.
- **C (additive in ABI 1.14).** `crom_component_schedule(component, schedule, stage, &activity)`:
  `crom_activity_create` with the component's name, kept as its declared schedule; the step is
  given then or later (`crom_activity_set_step`, `crom_activity_take_turns`). Two unsafe items in
  crom-sys (fmrico's OK, 2026-12-25).
- **Rust.** No `step()` to override: `node.schedule(s)?` gives the activity, which is given its
  step (`.step(ports, f)`) and run with `crom::run(&[&node], vec![own], vec![])`; triggers with
  `.on()`/`.raises()` as any activity.
- **C++.** `schedule(s)` in the constructor (it returns the `Activity`, keeping it optional), with
  every option of `Schedule`; `run()` runs it (an error says so when nothing was declared);
  `run(schedule[, inputs])` is `schedule(...)` + `run()`. `run()` cannot tell whether
  `on_transition()` was overridden, so a declared schedule offers the services by its start
  unless it says `lifecycle_services` (D-157 rule 3).
- **Python.** `self.schedule(hz=..., on_new_data=..., on_request=..., on=..., ...)` takes what
  `activity` takes (a single port or trigger needs no list) and `lifecycle_services`; `run()` and
  `run(hz=...)` (the short form, with the same keywords) run it. `handle_signals=False` is refused
  there: it is of `run(step, ...)`.
- **Ada.** `Crom.Activities.Set_Schedule (A, Node, S, Ports, Handler, Raises, On)` (`Schedule` is
  the name of the type) and `Crom.Activities.Run (Node, Report)`.
- **TypeScript.** `this.schedule(options, step?)`: the options of an activity and
  `lifecycleServices`, the step by default its method `step(cycle)`; `await this.run()` runs it.
- **The forms that are given their step** (`run(schedule, step)` in C++, `run(step, hz=...)` in
  Python, `Component::run` in Rust, the generic `Run` in Ada, `run(options, step)` in
  TypeScript) stay the run of the component's own cycle in the calling thread (8.25, row 1): a
  component that is not a class, by its clock.

## 9. The life cycle

### 9.1 Every component has a life cycle, compatible with ROS 2's (D-42)

Every component that hands its loop to CROM has the life cycle of a ROS 2 managed node: the four states `Unconfigured` (1), `Inactive` (2), `Active` (3) and `Finalized` (4), the transitions `configure`, `activate`, `deactivate`, `cleanup` and `shutdown`, with the numeric identifiers of `lifecycle_msgs` (`State`, `Transition`).

- **It costs nothing if not used.** A component that declares nothing is **active from its first cycle**. There is **no separate class** for a managed component; `Schedule::start_in(state)` makes it start elsewhere and `Schedule::managed(true)` says it has code for its transitions.
- **The core imposes the semantics.** The step only runs in `Active`, and this is enforced by the core, not left to the component or to a binding. In a sequence, an inactive stage is not executed. Since outputs are written from the step, a component that is not active publishes nothing, with no special publishers to activate by hand.
- **Own code per transition, which can refuse.** `run_managed` (Rust), fourth argument of `run` (C++), `on_transition=` (Python), a `Transition_Handler` (Ada), `onTransition` (TypeScript). The code receives the transition and answers accept, refuse (the component stays in the previous state and the requester is told) or fail (D-91). A run ends with `Stop::Finalized` when the component is shut down.
- **Requests from outside go through a mailbox in the status page** (`crom_shm::request`): one requester at a time, with a claim that can be stolen from a dead requester. The component looks at it between cycles and, if it is not active, at least 20 times per second, with no system call. The same function serves `crom lifecycle set`, the modes (D-105) and supervised restart (D-112), through `crom::manage`.
- **CLI.** `crom lifecycle list`, `crom lifecycle get [<machine>:]<component>`, `crom lifecycle set <component> configure|activate|deactivate|cleanup|shutdown [--timeout T]` (5 s by default); `crom ps` shows the state. `component.state()` says where a component is; from a program, `observe` and `manager` (D-123) look at and ask other components without waiting.
- **`Fault`** is expressed as ROS 2's `ErrorProcessing`: the transition `Error` (60), raised only by a reaction (D-82) or by transition code that failed (9.6), never requestable from outside. Not recovered, the component is finalized for good: neither a run nor a transition takes it further, it is made anew (as a finalized node of ROS 2).

**Why.** The ROS 2 life cycle is what existing tools and managers already speak, so the standard part is kept exactly. Making it universal and free removes the split between two kinds of node, and enforcing "the step only runs in `Active`" in the core removes a class of errors (publishers that must be activated by hand, callbacks that must check the state).

**Rejected.** A separate managed-component class. A control channel per feature: the mailbox in the status page is the single channel for requests to a component.

**Rules.**
- State and transition numbers stay those of `lifecycle_msgs`.
- "The step only runs in `Active`" is enforced in the core, never in a binding.
- Requests to a component from outside go through the one mailbox mechanism; reuse it instead of adding a channel. Looking at it stays free of system calls.
- Transition code never runs inside a step, and never concurrently with a step of its component or group (D-87, D-71).

**Status.** Implemented, in every language. The life cycle is exactly the one of ROS 2: the own states of the original design were discarded (section 9.8).

### 9.2 A request that expires is withdrawn or known to be in progress (D-108)

A requester that timed out used to release the mailbox while the request stayed posted: the component performed it later, after the requester had gone. `crom lifecycle set --timeout` said "no answer" and the transition happened anyway; in a mode change, a late deactivation could arrive after the system had already moved to its safe mode, leaving it half-applied.

The component now **takes** the request before performing it, with a compare-and-swap of the request word to "taken"; the requester, on timeout, tries to **withdraw** it with another compare-and-swap on the same word. Exactly one wins:

- withdrawn: it is certain it will never be done (`RequestError::Timeout`);
- already taken: it is being done (`RequestError::InProgress`); the requester can wait for its end (`request_within` waits a second deadline) or read the state afterwards.

A new request is never posted over one in progress (`Busy` if it does not finish in time). `crom lifecycle set` says which of the two happened. The distinction is carried upwards: `manage::Refused::{Withdrawn, InProgress}` and the `How` of a mode outcome (D-121).

The protocol is pure and lives in `crom-shm/src/request.rs`: one word, `number << 2 | phase`, with phases *answered, posted, taken, withdrawn* and operations `next`, `post`, `take`, `complete`, `answer`, `withdraw`. It is model-checked with loom (a withdrawal without the compare-and-swap is found as "withdrawn and done"). `StatusWriter::take` is how the component takes a request.

**Why.** "No answer" is not an outcome a supervisor can act on. A two-party outcome must be decided by a single atomic transition on one word, never by "write, then check again" (the same rule as D-127).

**Rules** (model-checked; they must hold after any change):
- A withdrawn request is never performed.
- A taken request is never withdrawn, and its answer arrives.
- A request is never posted over one in progress.

**Status.** Implemented.

### 9.3 The life cycle seen from ROS 2 (D-53)

A component serves the `lifecycle_msgs` services itself (`<node>/change_state`, `get_state`, `get_available_states`, `get_available_transitions`, `get_transition_graph`) and publishes `<node>/transition_event` (history 16). They are attended by the cycle **between cycles** (every 10 ms while working, on each loop while waiting), never inside a step. Because they are built with the ordinary service mechanism (D-52), `cromd` carries them to ROS 2 through its generic bridge with no specific code: `ros2 lifecycle nodes|get|list|set` and life-cycle managers such as Nav2's operate on a CROM component without knowing it is one.

Decisions:

1. **Only components written to be governed offer the services**: `managed(true)`, or an initial state other than active. `Schedule::lifecycle_services(bool)` overrides. A plain component is not filled with services it does not use, and is still governed with `crom lifecycle`.
2. **ROS numbers**: `shutdown` is 5, 6 or 7 depending on the starting state. The intermediate states (`configuring` and the like) are only announced as destinations in the lists; the component does not pass through them.
3. Without `lifecycle_msgs` installed there are no services and nothing else changes.
4. The process component of D-124 is outside the ROS 2 graph and offers none.

**Why.** The services are ordinary CROM services, so the life cycle towards ROS 2 costs no new bridge code and inherits everything the service bridge guarantees.

**Rules.**
- No life-cycle-specific code in `cromd`'s bridge.
- The services are answered between cycles only.

**Status.** Implemented. Missing: `ros2 lifecycle get` on a follower of a group. (There are no own transitions to show: 9.8.)

### 9.4 Several components of a process with one life cycle (D-68)

`follower.follow(leader)`, called before the follower has cycles, makes the leader's life cycle the follower's too: all its cycles, the main one included, follow what the leader's main cycle does. It is the same piece as D-64 (the shared life state), shared between components.

- The leader is the only one that is asked for transitions and the only one that runs code for them: there the system configures and activates the others in its order, all or nothing.
- While that code runs nobody has changed state: on activation the followers' steps start when the activation has finished; on deactivation they continue until it finishes.

**Why.** A system such as EasyNav is several components (sensors, maps, localizer, planner, controller, recovery) with a single life cycle, the system's.

**Rejected.** Independent managed stages (a failure while configuring one leaves the rest active); requesting transitions through the mailbox within the same thread (deadlocks); a single component with many cycles (parameters would lose their per-node sections).

**Rules.**
- A group is all or nothing by design. Activating one member separately is an application matter (use separate groups), not something to add to the group.

**Status.** Implemented; extended by D-71.

### 9.5 Group life cycle: each follower brings its own code (D-71)

With D-71 a follower brings its own code for the group's transitions: `follow_with(leader, code)` in Rust, C and Python; `follow(leader, code)` in C++; `Follow_With` with a `Transition_Handler` in Ada; in TypeScript `follow` without code, with the members' code in the leader's `onTransition`. `transition()` by hand works without any group cycles, for programs without a loop and for tests.

- **Going up** (`configure`, `activate`): the leader first, then the followers in the order in which they started following. If one refuses, everything already done is **undone in reverse order, including the leader** (its cycle receives the inverse transition, with no state change), and nobody changes state. If one fails (throws, panics), nothing is undone: the group goes to its error processing (9.6).
- **Going down** (`deactivate`, `cleanup`, `shutdown`): the group stops starting steps and waits for the steps in flight on any thread. The mechanism is an atomic counter incremented **before** looking at the state, so either the transition sees the step or the step sees the transition. Then the followers run in reverse order and the leader last. **The group goes down even if somebody refuses**; the refusal is reported.

Going down regardless of a refusal is a deliberate difference from the usual ROS 2 convention, where a refused transition leaves the node where it was: stopping must never depend on one component's consent. In EasyNav the order going up is sensors, maps manager, localizer, planner, recovery, controller; going down the controller goes first, because it brakes the robot.

Boundary with other languages: the `unsafe` stays in `crom-sys`; the context pointer and the fact that the function may be called from another thread are promises of the caller, documented in `crom.h`. Neither panics nor exceptions cross the boundary. In Ada the handler must live as long as the component.

**Rules.**
- No transition code ever runs concurrently with a step of its group.
- A main cycle continues from the component's current state; it never re-configures a configured component, and never undoes what was made by hand before its run (9.11).
- `transition()` does not hold the component while user code runs.
- Code that touches its own group from inside a transition (another transition, a `follow`) gets an error instead of a deadlock; a member destroyed from inside transition code leaves the group at once.
- A follower whose cycles are all named stages of loops or activities has no main cycle to serve its parameters: its leader serves them between its own cycles, as it serves its own. A step still sees one value from start to end, and no real-time loop answers anybody.

**Status.** Implemented in every language (example `group`).

### 9.6 Transition code that fails (D-91)

Transition code has three answers: accept, refuse and **fail**.

- **Fail** is an exception (C++, Python, Ada, TypeScript), any error but a refusal in Rust, a panic, or `crom::fail_transition` / `crom_transition_fail` (C). Returning `false` is a refusal; in Rust a refusal is said explicitly, `Err(crom::refuse("why"))`, and any other `Err` is a failure, the same answer in the core for `run_managed`, sequences, activities, `follow_with` and `transition_with` (D-136). A panic is caught wherever transition code runs (the leader's and the followers'), never left to unwind through the run.
- **A failure is ROS 2's `ErrorProcessing`**, as an exception or `ERROR` in a callback of `rclcpp_lifecycle`: the transition is not made and nothing is undone; the component (its group: followers first, in reverse order, then the leader) receives `Error` (60), the same transition a `Fault` reaction raises (D-82). Its code for `error` decides: accepted, the component is `Unconfigured`; refused or failed again, it is `Finalized` **for good**: the core keeps why, and neither a run (`Error::Cycle`, "make the component anew") nor a transition takes it further until it is made anew. A `Fault` reaction that is not recovered ends the same way. The cause of the component says `error: its code for <t> failed: ...`.
- **The run that drives it still ends with that error** once the error processing is over, recovered or not (confirmed by fmrico, 2026-12-25): an exception in configuration code is a defect that ends the program visibly instead of leaving it idle. Recovered, a new run starts from `Unconfigured`. Before this, a refused `configure` left `crom::run` waiting for ever with an unconfigured component.
- **A panic leaves no lock poisoned behind** (D-168, 8.30). The code a run of activities holds for a component's transitions is behind a lock; a panic in it is caught while it is held, so the lock is never left half way, and what the panic may have left half done is what the error processing is for: its code for `error` validates or rebuilds the state (as `Guarded::recover` does for a guarded state), or the component is finalized and never used again.
- One mechanism: a per-thread flag, cleared when the transition is delivered (so that something said outside does not blame the next one) and collected in `Cycle::transition_done`, which raises `Error` as a reaction would and keeps the failure until it is done. The first failure of a follower is kept in `Life` and collected by whoever drives. The next `begin` (or `begin_within`) hands out `Error`, and the one after returns the failure, so `run_managed`, stages, loops and the driver of `crom::run` all end.
- A transition by hand makes the error processing in the same way and returns the error; C++ and Python re-raise the original exception of the leader's code. Whoever asked from outside is told it failed, not that it was refused: the answer `TRANSITION_ERROR` (`Refused::Errored`, "failed to <t>: its code failed and its run ends").
- `bring_up` of the supervisor looks again, within its deadline, at a component that starts inactive and makes its own first transitions, instead of losing it for asking one it had just made.

**Why.** "No" and "this is broken" are different answers. A refusal is a legitimate state of a managed system; a failure leaves the component's state unknown, so it goes where ROS 2 sends it, and its own code says whether it can be trusted again.

**Tests.** `crom/tests/group.rs`: a panic in a run's code recovered or not (usable again, or refused until made anew), a panic in the code of a run of activities (poisoned, `error` still runs), a follower that fails in a run (no undo, everybody told), a hook that panics by hand (group finalized); `reactions.rs`: a transition asked from outside whose code panics (`TRANSITION_ERROR`, unconfigured), a `Fault` not recovered that a new run refuses.

**Status.** Implemented in every language.

### 9.7 How other mechanisms use the life cycle

The life cycle is the single place where "this component works or does not" is expressed, and other mechanisms act through it instead of adding states of their own:

- **Reactions** (`on_miss`, `on_stale`, D-82) deactivate or fault a component and leave a cause.
- **The barrier** of activities (D-87) keeps transitions and parameter changes outside every step.
- **System modes** (D-105) are, per component, a life-cycle state plus parameter values.
- **Supervised restart** (D-112) brings back, a bounded number of times, a component that is not active *with a cause*, or whose process died; one taken out on purpose (no cause) is left alone. It is described under D-112.
- **Lockstep** (D-62): stopped or non-active cycles hold nobody back.

**Rules.**
- A new mechanism that needs to stop or start a component uses transitions through `crom::manage`; it does not add a parallel "enabled" flag.

### 9.8 No own states: the life cycle stays the one of ROS 2 (A-20, A-21)

The original design of D-42 had an **extensible life cycle**: a component would declare own
states (`Calibrating`, `Degraded`, `Paused`, `Docking`) and transitions between them, each
own state equivalent to a standard one so that ROS 2 tools still saw a valid machine. It is
discarded. The rest of D-42 came by other ways: code per transition in every language,
`Fault` and the reactions (D-82, D-104), the modes of the system (D-105), groups (D-68,
D-71), observation (D-123) and the services of `lifecycle_msgs` (D-53). What own states were
wanted for is done with what there is:

- **Paused** is `Inactive`: `crom lifecycle set /pilot deactivate` (or `ros2 lifecycle set`, or
  a mode that leaves it out) stops its step and its outputs; what it does on pausing, such as
  braking, goes in its code for `deactivate`.
- **Calibrating**, **docking** and the like are what the component does while it is active:
  its own state, kept in its code and published on a topic of its own if others must know it.
  While it publishes no data, its readers' `max_age` and a rule of the modes react on their
  own.
- **Degraded** and **safe stop** are modes of the whole system (22.3).

**Why.** `ros2 lifecycle` and the lifecycle managers of ROS 2 do not understand own states
(they would see `Active` or `Inactive`), the cases that justified them are covered, and they
would have cost API in five languages and in the C interface just before freezing it.

**Rejected.** Own states and transitions (above). A-20 (how own transitions are identified
towards `lifecycle_msgs`) and A-21 (whether an own state may activate a subset of the ports)
are closed by this.

**Remote queries.** `crom lifecycle list` and `get` show the components of every machine
whose daemon answers (`crom lifecycle get robot:/controller`, tested), and `crom lifecycle
set` acts on the components of this machine; from a program, `manager` (D-123) asks another
component for a transition.

**Life cycle when living with ROS 2 in one program** (D-93): pending for 1.0, described with
D-93.

**Status.** Discarded (own states), with `docs/features.md` saying how to do those cases.

### 9.9 Reconfiguring without taking the loops down (D-147)

Two pieces, for a program that changes its own configuration while it runs:

- **Rates that are asked again.** The rate of a stage and its `at_most` may be a function.
  It is called before the first step of each activation, in the thread of the loop. A rate
  that is not valid ends the run and says why. The rate of the loop itself does not change
  while it runs: its deadline and its real-time priority follow from it.
- **Work in quiet.** `component.when_quiet(work)`, from any step and without waiting: the
  thread that leads the life cycle does it between cycles, with every step of the group
  held (the same barrier as a transition). Inside, the program may take the group down, set
  parameters and take it up again. A transition asked from outside meanwhile waits in the
  mailbox, and none is lost.

A step also sees what its loop has counted so far: `deadline_misses` and `skipped` of the
tick, in every language (TypeScript included), also when the caller or a bridge drives the
cycle.

**Why.** Without it, a program had to end its loops, reconfigure, and make new ones: real-time
threads destroyed and created, and a gap in which a shutdown asked from outside was lost.

**Status.** Implemented in Rust, C, C++, Python and Ada; not in TypeScript, whose steps run
in the event loop. Example `run_reconfigure`.

### 9.10 Reading and freezing the whole configuration (D-146)

`param_names()` and `param_values()` give every declared parameter of a component, whatever
its type. `freeze_parameters(reason)` refuses every change from then on, from outside or from
inside, with that reason; `unfreeze_parameters()` undoes it.

**Rules.**
- Frozen parameters are still read, and new ones may be declared; those do not change either.
- Setting the value a parameter already has is a change asked for, and is refused too.

**Why.** A program in a safety mode signs its configuration and must know that it stays so.

**Status.** Implemented in every language. `crom param list` does not say yet that the
parameters are frozen.

### 9.11 A program that makes its own transitions: by hand before its run, with its own code

A component driven only by its life cycle, written as ROS 2 programs write one (configure,
activate, run, deactivate, shut down), had no evident way to do it: transitions made by hand
before `run` were undone (the run took it back to its `start_in`), refused as soon as the
component had activities ("cycles of its group exist", activities have cycles from the moment
they are made), and `transition(t)` without code did not use the class's own `on_transition`.
The web examples had to use `when_quiet` with a dummy step and pass a lambda. Three rules in
the core, nothing in the bindings:

- **By hand is refused only while a run drives the group.** The life cycle counts the cycles
  that drive it (a main cycle of its leader, a stage of it: `Life::drivers`), not every cycle:
  an activity made and not running yet drives nothing. While a run drives it, a transition by
  hand is an error, but inside `when_quiet` (D-147), as before: transitions are asked of it.
- **A run goes on from where the program left it.** A transition made by hand marks the
  component as moved (`Life::moved`); the next run takes it, from where it is, *up* to its
  `start_in`, never down: what the program made is not undone. Without anything made by hand
  a run starts as before (from where it is to `start_in`, both ways).
- **Without code, the component's own.** `transition(t)` with no code uses the component's
  own code for its transitions (`Component::on_transition` in Rust, what the C interface
  registers with `crom_component_on_transition`), and without any simply makes it
  (`Transitions::make_own`, which takes the code out while it runs so it may use the
  component). C++, Python and TypeScript give the core the class's `on_transition`
  (`onTransition`) or what was set for the length of the call; Ada its `Set_On_Transition`
  handler, already registered. What that code raises is raised by `transition`.
- **The words of the states and transitions are the core's**: `crom_state_name`,
  `crom_transition_name` (ABI 1.14, additive), behind `crom::to_string` and `operator<<` in
  C++, `Crom.To_String` in Ada, and the strings of Python and TypeScript.

```cpp
Blinker node;                                  // start_in(Unconfigured), on_transition()
node.transition(crom::Transition::Configure);  // its on_transition("configure")
node.transition(crom::Transition::Activate);
node.run(crom::hz(1.0));                       // active from its first cycle
node.transition(crom::Transition::Deactivate);
```

**Tests.** `crom/tests/group.rs`: a transition by hand without code uses the component's code;
transitions by hand before a run (also with activities) are where it goes on from; by hand is
refused only while a run drives the group; the main cycle completes the way up from where it
was taken by hand. `crom-sys/tests/cycle.rs`: without code, the component's own; the words of
the core. In each language a class (a handler in Ada) taken to work by hand before its run.

**Status.** Implemented in every language.

## 10. Time

### 10.1 Two clocks with separate roles (D-25)

| Clock | What it is | Used for |
|---|---|---|
| **Monotonic** | the machine's `CLOCK_MONOTONIC`; it never jumps | measuring computation: deadlines, budgets, watchdogs, timeouts, step times |
| **Logical** (the *domain clock*) | the time of the application | message stamps, TF, periodic activations, freshness (`max_age`), the log |

**Why.** Mixing the two is the origin of most time problems in robotics software: a deadline measured in simulated time means nothing when the simulator runs at half speed, and data stamped with a wall clock becomes "56 years old" when the rest of the system follows a simulator.

**Rules.**
- Never measure a deadline, a budget or a timeout with the domain clock.
- Never stamp data or judge freshness with the monotonic clock or with the system clock read directly.
- In the code there is one function for each "now" (`crom_shm::system_now_ns` for the wall clock, re-exported as `crom_core::time::wall_ns`; the monotonic clock also in `crom-shm`); no `SystemTime::now()` elsewhere except for real file timestamps (D-118).

**Status.** Implemented.

### 10.2 The domain clock is a page of the store (D-26, D-59)

The domain clock is not a topic. It is a 64-byte file of the domain, `.clock`, protected by a seqlock whose word is also a futex:

```
{ source, epoch, logical_base, monotonic_base, rate }   (+ lockstep flag and turn, D-62)
now = logical_base + (monotonic_now − monotonic_base) × rate
```

- A page of all zeros means "the system clock", so the page **always exists** and reading it with no source is one atomic load. With a source, reading the time is one memory read plus one `clock_gettime`.
- There is no `/clock` subscription per node, no thread and no callback, and all processes of the machine see exactly the same time. There is no `use_sim_time` per component: that parameter is ignored when found in a parameter file (D-60).
- Inside a step, `cycle.now()` is the instant fixed when the cycle began, consistent with the input snapshot.
- **The page is written by whoever is the time source, not by `cromd`.** A file lock guarantees a single source (`ClockWriter::claim`, `crom::ClockDriver`). On release the clock is the system's again. If the source dies, the next component that starts recovers the page (`release_abandoned_clock`).
- A reader facing a half-written page **waits while the source still holds the lock**: a source that merely lost the processor in the middle of a write must not be taken for dead (an earlier version fell back to the system clock, which broke lockstep). It sleeps on the futex of the page, which the source wakes when it ends the write, for at most 100 ms (`READ_BOUND`), never spinning or yielding; past it, or if the lock cannot be asked, the clock is unknown and the reader keeps its last coherent reading, with its age (`ClockState::kept`): time goes on at its pace, without jumping. Only a source known dead hands the clock to the system (D-168).
- `crom::Clock`, one per domain and process, is what everything uses: stamps of what is published, `Tick::now_ns`, freshness (`max_age`, `get_fresh`, the age of a sample), the log, TF.

The original design had `cromd` write the page and the source chosen in the system file, and included an `uncertainty` field. As built, the writer is the source, the source is determined by what is running (D-72), and the uncertainty of the common clock is shown by `crom clock` but is not a field read by components.

**Why.** A page works without the daemon, like everything local (D-1). One page read by all is what makes "one clock for the whole system" true by construction, with nothing to configure per component.

**Rejected.** A `/clock` subscription per component (a thread or a callback per process, and components can disagree for a while); `cromd` as the only writer (local replay would need the daemon).

**Rules.**
- One time source at a time, guaranteed by the lock; a source hands the clock over without releasing it when another takes over in the same process (D-62 (2)).
- Reading the clock never blocks on a dead source and never mistakes a live one for dead.
- All time used for stamps, freshness and periodic activation comes from `crom::Clock`.

**Status.** Implemented.

### 10.3 The clock is given by whoever has it (D-72)

The source of time is a property of the system (is there a `/clock`? is a recording being played?), not of a process's environment. Sources of the page:

| Source | Who writes the page | Behaviour |
|---|---|---|
| `system` | nobody (page of zeros) | real time; the default |
| `sim` | `cromd`, following `/clock` over Zenoh | zero until the first tick; with few or uneven ticks, time does not advance between them, as in ROS 2; with a steady stream it goes on between two ticks at the pace the simulator has shown, for at most 50 ms after the last tick that advanced time (D-148), so a late `/clock` delays no cycle; it stops when the simulator pauses, at most that far ahead, and never goes back |
| `replay` | `crom bag play --clock` | the rate of the playback; time advances by itself between messages; the time is also published on `/clock` for ROS 2 nodes |
| `common` | `cromd`, following the reference machine | slewed towards the reference (D-27) |
| lockstep | a mode of a source (a flag and a turn in the page) | used by `crom bag play --lockstep` and by `cromd` conducting Gazebo (D-62) |

`sim` and `replay` are the same mechanism with a different writer.

**Automatic by default.** While some ROS 2 node publishes `/clock` (a simulator, `ros2 bag play --clock`), `cromd` makes the domain clock follow it, and returns to the system clock **2 s after `/clock` disappears** (publishers that come and go while the graph is being discovered do not count as a change). Start order does not matter. When the source changes, the epoch changes, cycles start again and each process says so once (section 10.5).

**Pinning**, valid while the daemon lives:

- `crom clock pin system`: a real robot that must never take another time;
- `crom clock pin sim`: wait for `/clock`, standing still until a node publishes it;
- `crom clock pin gazebo [<world>]`: conduct a Gazebo world in lockstep (D-62 (2));
- `crom clock unpin`: back to automatic;
- `crom clock`: what the daemon is doing, the source, the pace, the resets, the clocks outside.

The pin is the file `.cromd.clock_pin` in the domain; the daemon deletes at start only a pin older than its own start, and deletes it on exit. From a systemd unit the clock is fixed with `cromd --clock system|sim|auto|gazebo:<world>` and, in a deployment, with the `clock:` key of the machine in `crom.system.yaml` (a deployed robot keeps `system` unless told otherwise), because a pin written after start would race with the daemon's start.

**Why.** With an environment variable (`CROM_CLOCK=sim`, the first implementation), the decision was taken by whichever program happened to start `cromd`; in the first user test, simulator data looked 56 years old and was discarded.

**Rejected.** `CROM_CLOCK` (discarded). Choosing the source per component.

**Rules.**
- No per-component or per-process setting of the time source.
- A component that discards data stamped by another clock says why, and does not keep a stamp from the future.

**Status.** Implemented.

### 10.4 What follows which clock (D-59)

- **Periodic activations follow the domain clock.** With a source other than the system, cycles are scheduled at logical instants and sleep on the page's futex. A 100 Hz component runs 100 times per *simulated* second: at half speed it runs at 50 real Hz, and paused it does not run. With rate 0 (ticks), a coarse tick gives a single cycle and counts the skipped instants. The same binary works on the robot, in simulation and in replay.
- **Deadlines and step times follow the monotonic clock.** Computation takes what it takes regardless of simulation speed. The reactions of D-82 only act with the system clock.
- **Freshness follows the domain clock.** Pausing a simulator makes no data stale. A stamp
  later than the clock by more than its uncertainty (zero on one machine) has no age: invalid
  time, never fresh (D-166).
- **What comes from outside** is stamped by the gateway with the domain time on arrival (D-28).
- **Stages with their own rate** (D-65) count their instants in the time of their sequence.
- The schedule table of D-49 (2) places cycles on the grid of the monotonic clock plus their offset.

**Rules.**
- A new feature that involves time must state which of the two clocks it uses, following D-25.

**Status.** Implemented.

### 10.5 The epoch, and telling code that time started again (D-59, D-101)

The page carries an **epoch** that changes when the source changes or when time goes backwards (a simulator restarted, a recording played from its start). On a new epoch the next cycle starts immediately, cycles start afresh, freshness is judged anew (every input keeps its value, stale until a sample of the new epoch arrives, D-166), and `TfBuffer` forgets what moves (static transforms stay). No component ever sees a negative interval.

The core knowing is not enough: component code that keeps a "last stamp" and discards data "not newer than the last" would discard everything for ever after a switch from system time (about 1.79·10⁹ s) to simulator time (from 0). So the cycle tells the code:

- **`cycle.time_reset()`**: Rust `ctx.time_reset()`, C++ `cycle.time_reset()`, Python `cycle.time_reset`, Ada `Time_Reset (C)`, C the `time_reset` field of `crom_tick_t`. It is true in the **first cycle that runs a step** after the domain time started again; a held cycle does not consume it. Verified semantics: exactly once on taking a simulator clock, once on a backward jump, once on releasing it; never on pause, speed change or normal advance.
- Outside a cycle, Rust has `Component::time_epoch()`, a number that changes at each restart (not in C: it would have exceeded the `unsafe` budget of the C layer).

With the automatic clock the domain uses system time until `cromd` hears `/clock`, so a system started before its simulator sees one reset at start-up. Avoiding it would force components to wait for `cromd` before their first cycle, against "simple by default"; the reset stays and `time_reset()` makes it harmless.

**Rejected.** Hiding the reset by "correcting" stamps: it would lie about the time of the data. Making `cromd` look at the graph before declaring system time: with the automatic clock `cromd` never declares system time; the domain simply has it while nobody claims the page.

**Rules.**
- Any code, in a component or inside CROM, that stores stamps for later comparison (last stamp, filters, histories) must forget them on `time_reset()`.
- A time reset is an event that is announced, never masked.

**Status.** Implemented. The end-to-end test has a switch that starts the simulator after the application to exercise it.

### 10.6 `crom::Time` and `crom::Duration` (D-92)

- **`Time`** is an instant of the **domain clock**, in nanoseconds since the Unix epoch. `Time − Time` gives `Duration`; `Time ± Duration` gives `Time`; arithmetic saturates. Conversions: `seconds()`, `nanoseconds()`, `builtin_interfaces/Time`, `std::chrono`.
- **`Duration`** is signed, like `rclcpp::Duration`: from `std::chrono`, from seconds, from nanoseconds; arithmetic, comparisons and `builtin_interfaces/Duration`.
- **`cycle.now()`** returns `Time`. A bare `now_ns()` is not offered in C++, Python and Ada; in Rust it was never public. The C interface keeps nanoseconds (`crom_now_ns`, `Tick::now_ns`) and each language converts at its boundary. Without a component, `crom::now()` (D-124).
- The rules of the arithmetic live in the Rust core; the other languages adapt. Conversions exist once: `crom::ns_to_msg` for nanoseconds to (`sec`, `nanosec`), saturating correctly, and `crom_shm::{ns_of, signed_ns_of}` for durations (D-118).

**Why.** An integer has neither units nor a clock; `now_ns()` invited mixing the wall clock, the monotonic clock and the domain clock.

**Rules.**
- Stamps come from `cycle.now()`. `steady_clock` (or its equivalent) is only for measuring wall durations. Code that has no component must not stamp data with the system clock.

**Status.** Implemented in every language.

### 10.7 Lockstep and bit-exact replay (D-62)

**Guarantee.** Two replays of the same recording give every component exactly the same data, in the same order and with the same stamps; what a deterministic component computes comes out bit-identical, however fast or slow the machine. It does **not** promise to match the original execution, which ran in real time with whatever interleaving happened.

**How.** The clock page carries a `lockstep` flag and a `turn`. Each cycle's status page carries its own number and an acknowledgement (clock sequence seen, instant of its next cycle). The source (`crom::Lockstep`) does, at each instant:

1. publish what belongs to that instant;
2. wait for the acknowledgement of all live cycles;
3. give the turn to the first pending one, **in order of component name**, and wait until it acknowledges a later instant; repeat;
4. advance to the next instant: that of the next message or of the next pending cycle, whichever comes first.

A cycle does not start without the turn. A sequence or loop takes **one** turn for all its components (its common cycle leads them).

Robustness: a cycle that does not answer or does not finish within 10 s (configurable) **stops the replay, naming it**; dead processes and stopped or non-active cycles hold nobody back; claiming the clock in lockstep mode is a single change of the page, so no cycle runs free in between.

Use: `crom bag play --lockstep [--rate N]` (the rate is the cap; 1000 means as fast as the components compute). The recorder uses the domain clock and orders by (instant, topic, number), so recording a replay gives the same file.

**Why.** Reproducing a failure seen once is the hardest part of debugging a robot. With snapshots and one clock, determinism only needs the time source to wait for the components.

**Rules.**
- The order inside an instant is the order of component names: fixed, not dependent on which process woke first.
- Lockstep never hangs silently: whoever holds it back is named.

**Status.** Implemented for recordings. Programs with their own loop do not take part. Missing: the recorder as a participant (so as not to depend on history). `Lockstep` through the C interface is postponed until a simulator in another language asks for it.

### 10.8 Lockstep with Gazebo: the simulator waits for CROM (D-62 (2))

With a simulator, the domain follows `/clock`: the simulator advances at its own pace and the components run when they can. On a slow or loaded machine, cycles arrive late in simulated time, the robot sees an old world, and an end-to-end test passes or fails depending on the machine. The goal is that **simulated time never gets ahead of CROM**: a slow machine takes longer on the wall but does not change what happens.

**Option A (built): a time barrier conducted by `cromd`.** Enabled with `crom clock pin gazebo [<world>]` or `cromd --clock gazebo:<world>`. Each round:

1. ask `Lockstep` for the next instant `t` at which some cycle is due (`Lockstep::next_due()`);
2. ask Gazebo to run to `t` and pause (the world-control service `/world/<w>/control`, `ros_gz_interfaces/srv/ControlWorld`, request `run_to_sim_time`), bridged to ROS 2 by `ros_gz_bridge`;
3. wait until `/clock` says so; **CROM's time is always what `/clock` says on stopping**, not the requested instant (Gazebo stops at the first iteration at or after `t`);
4. wait for what the simulator published up to `t` to **settle**;
5. advance and run the cycles due, in order;
6. wait until `cromd` has forwarded outside what they wrote, then repeat.

Design points:

- **A single owner of the clock.** The conductor follows `/clock` while it cannot conduct (Gazebo absent or not answering, a cycle not answering) and moves to lockstep **without releasing the clock** (`Lockstep::take_over(ClockDriver)`, `into_driver()`). No reader sees the system clock in between and there is **no new epoch** when starting or stopping to conduct; a new epoch would make components forget their state.
- **It never leaves the world paused**: on failure or at the end it sends `Run`. The 10 s patience applies to Gazebo too: if it does not answer or `/clock` does not reach `t`, it is reported by name and `/clock` is followed again. With no cycle due it advances in steps of 100 ms so the world does not stop. Its waits observe shutdown.
- **Outputs.** Each forwarder of the gateway reports up to which sequence number it forwarded; the conductor compares with the latest written.
- **Inputs (settling).** Per topic it keeps the stamp of the first header and its period; a topic is regular after 3 equal intervals within 2 %; it waits for a topic only when the instant reaches **exactly** its next stamp, for at most four times the slowest arrival seen (between 20 ms and 1 s). A 10 Hz sensor therefore does not hold back a 20 Hz cycle at instants when it does not publish.
- The service request goes to every queryable that intersects a key with a wildcard in the type hash, so the `ros_gz` interfaces need not be installed for CROM.
- `crom ps` and `crom clock` say `gazebo (lockstep)`; `crom clock` counts rounds and waits in vain.

**Guarantee of A.** Each cycle runs at its simulated instant, never late, and physics does not advance while it runs. It is **not bit-exact**: the bridge between Gazebo and ROS 2 is asynchronous, and there is no acknowledgement that Gazebo applied a command (at most one physics step of delay). Measured: the EasyNav end-to-end run reaches its goal with every processor of the machine busy; restricted to one core it takes 40 s against 25 s without lockstep, the cost being the round trips of each round.

**Option B (kept for later): a CROM system plugin inside Gazebo**, in C++, that advances and runs the due cycles in `PreUpdate` and is also the data bridge (sensors into CROM, commands out, in one process). It would be bit-exact as far as Gazebo's physics is deterministic, at a large cost: `Lockstep` in the C interface, conversions per sensor type, and a package tied to the Gazebo version.

**Why A.** What 1.0 needs is correctness and machine independence on a PC; A gives that with little code, all in Rust in `cromd`, with no new `unsafe` and no change to the C interface, and it works for any simulator with a "run to t and pause" service.

**Rules.**
- The clock is never released and re-claimed when switching between following and conducting.
- The conductor never leaves a simulator paused and never waits without a bound.
- A component with its own loop does not take part (as in D-62).

**Status.** Option A implemented (example `lockstep`); option B after 1.0, when bit-exact simulation is needed.

### 10.9 Data from ROS 2 nodes with another clock (D-28)

A ROS 2 node stamps what it publishes with the clock of its machine, which CROM does not rule. A base whose clock is 1.5 s behind gives scans that look 1.5 s old and transforms TF cannot place. The gateway handles it **automatically, with nothing to declare**:

- It estimates the offset of each outside clock: the minimum of (arrival − send) per second, over a 10 s window (the shortest delay is the best estimate, as NTP reasons).
- **Every outside sample is stamped with this machine's time**, so `age()`, `max_age` and freshness mean what they say whatever the sender's clock.
- **Header stamps are moved** to this machine's clock (every `std_msgs/Header` of the message, including those inside a `TFMessage`; they are located without decoding the message) when the offset exceeds **20 ms** (moving stops below **10 ms**: hysteresis) **and** the headers go by the sender's clock (within 1 s of the send time, three in a row). Headers in simulated time, from a recording, or equal to zero ("the latest" for TF) are never touched. The first messages of a publisher, until its clock is known, arrive as sent.
- **One offset per clock, not per publisher.** Publishers whose clocks measure the same (within 10 ms) are one clock with a single offset, which is **held**: changed only on drift or a time step (more than 2 ms), and then for all of them at once; on a time step nothing changes until all of them see it; a publisher that stays apart for 3 s belongs to another clock. Relative times between messages of one machine are thus preserved to the nanosecond, so a scan still meets its transform.
- `crom clock` lists the clocks outside and whether their stamps are moved; the daemon says when it starts or stops moving them.

The original design had a sample keep two stamps (origin and arrival), an explicit per-source declaration (`external: {/scan: {clock: robot_base, rebase: true}}`) and an option for `cromd` to publish the domain clock on `/clock` (`publish_clock: true`). As built there is one stamp, nothing is declared, and there is no `publish_clock` (a replayed recording does publish `/clock`). The first implementation used an offset per publisher and was replaced, because the scans and transforms of one base were moved by amounts a few milliseconds apart.

**Why.** The stated preference is to configure nothing. Coexistence with ROS 2 nodes on machines CROM does not control (robot bases, sensor computers) is part of the product, and their clocks are a fact, not a fault.

**Rules.**
- Stamps are moved only when it is established which clock they go by; simulated, recorded and zero stamps are never touched.
- All publishers of one outside clock share one offset and change together.
- Integrity signatures cross the gateway per section because stamps may be moved (D-110).

**Status.** Implemented.

### 10.10 One time for every machine of the domain (D-27, D-117)

NTP or PTP are not required, the system clock is not touched, and nobody needs to be root. Machines whose clocks the operating system keeps synchronised agree already. The others follow one **reference**:

- The reference is the machine that is marked (`cromd --time-reference`, `time_reference: true` in `crom.system.yaml`); otherwise one that is synchronised by the system (detected with `adjtimex`); otherwise the machine with the first name.
- Each other `cromd` asks the reference what time it is once per second, with the four-timestamp exchange of NTP over Zenoh, believing the answers that travelled least (best of the last 8) and measuring drift over about half a minute.
- The domain clock takes a new source, `common`, and is **slewed** towards the reference with `set_pace`: at most **0.5 %**, never a jump, never backwards. A difference of more than 1 s (a machine that booted in 1970) is corrected at once, with a restart (a new epoch, and `time_reset()` in every component).
- Two machines that are both system-synchronised do not follow each other. A simulator or a recording still takes over when there is one, and the common clock returns afterwards.
- `crom clock` shows whom it follows, how far apart, the uncertainty (`±`: half the shortest round trip) and the drift. `cromd --pretend-clock-offset` allows testing on one PC.

**Not from a single answer (D-117).** Under load, a loopback round trip can take 30 to 40 ms, and an estimate from one answer was 15 to 20 ms off; claiming the clock or jumping with it told components "time was reset" with a bad value. When starting to follow a reference, the daemon asks every 50 ms until it has **4 valid answers** (at most 200 ms more at start), and neither claims the clock nor resets before that; the value used is the one with the lowest delay of the four. A later reset (a jump of more than 1 s while already following) needs the last four answers to confirm it. Afterwards the cadence is 1 s (`Estimator::{knows_enough, confirms}`).

Expected precision: well under a millisecond on a wired network, a few milliseconds over Wi-Fi. It is not a replacement for PTP: fusing sensors of different machines to the microsecond still needs PTP, or stamping on the acquiring machine.

**Why.** Robots have computers without a battery-backed clock and networks without a time server. That all machines agree matters more than that the date is right.

**Rejected.** Requiring NTP or PTP; setting the system clock (needs root, and affects everything else on the machine); jumping to the reference (components would see time reset for a correction of milliseconds).

**Rules.**
- The common clock never jumps or goes back for a difference under 1 s; it changes pace by at most 0.5 %.
- Never claim or reset the common clock on fewer than 4 answers; the chosen estimate is the lowest-delay one.
- A system-synchronised machine is not steered.

**Status.** Implemented. Pending: the uncertainty figure in `crom doctor`, and `crom check` rejecting a `max_age` across machines that is smaller than the expected uncertainty of the link (both part of the original D-27); run-time monitoring of an uncertainty above a declared threshold is not built. Aud-34 (a measurement between machines) was left out of 1.0.

### 10.11 Civil time

The domain clock is initialised with the UTC time of the reference, correct or not. Logs and recordings additionally keep each machine's system time, so they can be correlated afterwards; the mode history, for instance, records both the domain time and the wall time of each change.

Dates and durations are presented by one set of functions (D-118): `crom_core::time::{civil, rfc3339, date_text, log_stamp, file_stem}` (`civil` also works before 1970; `file_stem` is the ROS 2 style `YYYY_MM_DD-HH_MM_SS`, used for recordings and black-box incidents), and `units::{duration_text, size_text}` for exact values against `units::{human_duration, human_bytes}` for approximate ones. A displayed value says the real value (1.5 s, not "1 s"; 500 µs, not "0 ms").

**Rules.**
- No new date or duration formatter; use the existing ones.

**Status.** Implemented.

### 10.12 The clock as an API (D-125, step 5)

What the CLI does with the clock is available to programs, so that a tool or an extension does not rely on an implicit protocol ("write a file and notify the daemon"). `crom::clock` is a public module:

- `Pin` (`System`, `Sim`, `Gazebo(world)`) with `parse` and `Display`: **the single rule of what a pin is**, used by the CLI, by `cromd` (`ClockPolicy::from_pin`) and by C.
- `pin(domain, Option<&Pin>)`: tells the daemon (error `Unanswered` without one); `None` unpins.
- `pinned(domain)`: the current pin.
- `restart(domain) -> Restarted { before, after }`: starts time again (a new epoch). It is refused with `Closed` in a sealed system that does not allow faults (`faults: allowed`, D-106), checked in the core, and with `Parameter` if a source holds the clock.

`crom clock pin`, `crom clock unpin` and `crom fault clock-reset` are built on these. Per language: C `crom_clock_pin` (`NULL` unpins), `crom_clock_pinned`, `crom_clock_restart`; C++ `crom::clock::{pin, unpin, pinned, restart}`; Python `crom.clock`; Ada `Crom.Clock`; TypeScript `clock`. Example `clock_pin` in the five languages.

**Why.** Every `crom` command should be something a contributor could have written with the public API (D-125); a rule that exists in two places (the CLI and the daemon) drifts.

**Rules.**
- One definition of a pin (`crom::clock::Pin`); do not parse pin text elsewhere.
- Being a time source (`ClockDriver`, `Lockstep`) stays a Rust API until a concrete need justifies its cost in the C interface.

**Status.** Implemented. `Lockstep` in C: postponed.
## 11. Declaring and verifying a system

CROM verifies a system before it runs. To do that it needs to know, without executing any
step, what every component reads, writes, serves, calls and promises. This chapter describes
where that knowledge comes from (the system file and the self-description of each program),
what `crom check` does with it, how a verified system can be sealed so that nothing else runs,
and how strict each of these tools is depending on what the user declared.

### 11.1 The tension between static and dynamic, and the common rule (D-11, D-12)

The API a programmer wants is the one ROS users already know: `connect("/scan")` with a name
given as a string, in ordinary code, with no generated classes and no mandatory file. A free
string in code cannot be verified by reading the code: the name may be computed, remapped
from the command line, or placed in a namespace. A system that must be checked before it runs
needs the opposite: the set of ports, types, rates and contracts as data.

CROM resolves the tension with one rule and two sources.

The rule: **every component has a declaration that is frozen before execution starts.** The
declaration is the set of its ports (topics read and written, services served and called,
actions served and called) with their types and type hashes, its cycles and activities (rate,
deadline, real time, budget), its freshness contracts (`max_age`), its parameters with their
limits, and what it shares with other activities.

The two sources:

- **The program itself.** A component is declared in code at the start of the program and the
  declaration freezes when its cycles start. Any CROM program can be asked to print that
  declaration and exit without running a step (`--crom-describe`, section 11.3). This is the
  default: the user writes nothing beyond the program.
- **A file.** The system file `crom.system.yaml` (section 11.2) says which processes make up
  the system and adds what no single program can know: what is external, which chains must be
  fast enough, the order of activities, the modes, and so on. A stored description file can
  also stand in for a program that cannot be asked (`describe: <file>`).

Both sources feed **the same internal model** (in `crom-cli`, the `check` module:
`Component`, `Cycle`, `Port`), and they can be mixed in one system: some processes described
by running them, others by a stored file, others not described at all. `crom check` analyses
the model and does not care where each part came from.

Connections made after the cycles start are allowed: a tool, or an exploratory Python
program, can call `connect` at any time, and the connection is verified at that moment (type,
hash). They are simply not part of what was verified in advance. A system that needs the
guarantee that nothing undeclared connects declares itself closed (section 11.8); there, a
late connection that is not in the seal is refused.

**Why.** Requiring a file for every component would make CROM unusable for a beginner and
would duplicate what the code already says. Requiring nothing would make verification
impossible. Making the binary describe itself keeps the simple case simple (a complete
program with no file and no code generation) and still gives the build a declarative model to
analyse. A declarative system file, unlike an imperative launch script, can be analysed
statically.

**Rejected.** (1) A declaration only in files, with port code generated from them: the first
design of D-11 placed a `crom:` block per node inside a ROS parameter file and generated
typed port accessors from it, so that an undeclared port could not even be written. It was
not built: self-description gives the same model with no generated code and no second place
to keep in step with the program. (2) Verification only at run time: errors such as a
misspelt topic would appear on the robot rather than at the desk.

**Rules.**
- Anything added to what a component can declare (a new kind of port, a new contract, a new
  schedule option) must appear in the self-description and must be checkable by `crom check`.
  A feature that the description does not show is invisible to verification.
- There is one model. Do not add a check that only works for one source of declarations.
- The declaration phase must be runnable without side effects on the real domain
  (section 11.3). Code that must run before cycles start may not depend on other components
  being present.

**Status.** Implemented.

### 11.2 The system file: `crom.system.yaml` (D-11, D-75, D-78)

The system file describes a system as its integrator sees it: machines, processes, and the
global constraints and options. It lives at the root of the workspace, next to `pixi.toml`.
The same file is read by `crom check`, `crom deploy`, `crom schedule set`, `crom mode load`,
`crom restart load` and `crom sbom`. This chapter owns its overall structure and
the keys that concern verification; each other key is owned by the decision cited next to it,
where its semantics are described.

A complete example with every key:

```yaml
system: kobuki_nav          # name: units, directories and logs are called after it
domain: 0                   # ROS_DOMAIN_ID of every process (0..232)
leader: /system_node        # the release is good when this component is Active...
start_timeout: 90           # ...within this many seconds (default 60; 1..3600)
environment: robot          # pixi environment packed for the robot (default: default)
build: [easynav_system]     # packages to build, with what they need (default: all)
build_on: here              # here (default) or robot
security: off               # on: mutual TLS for router, ROS 2 nodes and cromd
closed: false               # true: only what crom check verified may run
access:                     # with security on: what each named machine may do
  laptop:
    subscribe: [/odom, /scan]
    rewire: [/fusion]
    modes: [robot]
machines:
  kobuki:
    ssh: crom@192.168.1.10
    platform: linux-aarch64 # or linux-64 (default)
    root: ~/crom
    clock: system           # system (default), sim or auto
    time_reference: true
    network:
      export: [/odom, /scan, /tf, /map*]
      import: [/goal_pose, /initialpose]
    cores: 4
    shm: 2G
    cromd:
      nice: -10
    processes:
      driver:
        run: kobuki_ros_node --ros-args --params-file config/kobuki.yaml
        describe: no
      easynav:
        run: system_main --ros-args --params-file config/easynav.params.yaml
        after: [driver]
        realtime: 50
        cpus: [2, 3]
        memory: 1G
        env:
          RMW_IMPLEMENTATION: rmw_zenoh_cpp
external: [/scan, /odom]
multi: [/diagnostics]
chains:
  scan_to_cmd:
    path: [/scan, /system_node, /cmd_vel]
    max_latency: 100ms
    network: 2ms
budgets:
  /controller_node:rt: 2ms
schedule:
  control:
    order: [/sensors_node:rt, /localizer_node:rt, /controller_node:rt]
    period: 10ms
  activation:
    /planner_node: on /goals
modes:
  nominal:
    active: [/sensors_node, /controller_node]
    fallback: safe_stop
  safe_stop:
    active: [/stopper]
  initial: nominal
  safe: safe_stop
  within: 500ms
  settle: 300ms
  when:
    lost /sensors_node: safe_stop
restart:
  /pilot:
    max: 3
    within: 60s
    grace: 5s
integrity: [/cmd_vel]
blackbox: on
faults: allowed
```

Top-level keys:

| Key | Meaning | Owner |
|---|---|---|
| `system` | Required. Name of the system; systemd units (`crom-<system>.target`), directories and logs are named after it | D-75 |
| `domain` | The domain (`ROS_DOMAIN_ID`) of every process; 0 by default | D-75 |
| `leader` | The component that must reach `Active` for a release to be good | D-75 |
| `start_timeout` | Seconds the leader has to get there; 60 by default | D-75 |
| `environment` | The pixi environment packed for the robot | D-75 |
| `build` | Packages built (with their dependencies); everything by default | D-75, D-76 |
| `build_on` | `here` (default: built on the developer's machine for the robot's platform) or `robot` | D-76 |
| `security` | `on`: mutual TLS and certificates per machine | D-77 |
| `access` | Per named machine: `publish`, `subscribe`, `call`, `serve` (D-77), `rewire` (component patterns it may rewire, D-81), `modes` (machines whose mode it may change, D-105) | D-77, D-81, D-105 |
| `machines` | Map of machines by name (below) | D-75 |
| `external` | Topics, services and actions written or served outside what `crom check` asks (a ROS 2 driver). Patterns with `*` | D-78 |
| `multi` | Topics that have several writers on purpose. Patterns with `*`. `/tf` and `/tf_static` always are | D-78, D-38 |
| `chains` | Named cause-effect paths with the longest they may take: `path` (topic, component, topic, ...), `max_latency`, and `network` (the delay added where the path crosses machines, D-99) | D-78, D-99 |
| `closed` | `true`: the system is sealed from what `crom check` verified | D-48 |
| `budgets` | Activity name to the longest its step takes, measured on the target | D-99 |
| `schedule` | Named orders (`order`, `period`) and `activation` (`<activity>: on <topic>`) | D-49 |
| `modes` | The modes of the system, from most capable to safest, with `active`, `parameters`, `fallback` per mode and `initial`, `safe`, `within`, `settle`, `when` | D-105, D-121 |
| `restart` | Per component: `max` restarts `within` a window, and `grace` | D-112 |
| `integrity` | Topics whose messages carry an integrity check (counter and CRC-32C) that readers verify | D-110 |
| `blackbox` | `on`, or a map with `size`, `incidents`, `dir` | D-109 |
| `faults` | `allowed`: components accept the faults of `crom fault` | D-106 |

Keys of a machine (`machines.<name>`):

| Key | Meaning | Owner |
|---|---|---|
| `ssh` | `user@host[:port]`, or an alias of `~/.ssh/config` | D-75 |
| `platform` | `linux-64` (default) or `linux-aarch64` | D-75, D-76 |
| `root` | Where releases go on the machine (`~/crom` by default) | D-75 |
| `clock` | The clock its daemon keeps: `system` (default), `sim`, `auto` | D-72 |
| `time_reference` | The other machines of the domain take their time from this one | D-27 |
| `network` | `export` and `import`: the only names that leave and enter the machine (all by default) | D-77 |
| `cores` | Its number of processors, for `crom check` (otherwise measured by `crom doctor`, or this computer's) | D-99 |
| `shm` | The size of its `/dev/shm`, for `crom check` (otherwise measured) | D-102 |
| `cromd` | Scheduling of its daemon: `realtime`, `nice`, `cpus`, `memory`, as for a process | D-80 |
| `processes` | Map of processes by name (below) | D-75 |

Keys of a process (`machines.<m>.processes.<name>`):

| Key | Meaning | Owner |
|---|---|---|
| `run` | Required. The command line, run by bash from the workspace root in the environment of the release. Its `--ros-args -r`, `-p` and `--params-file` are read by `crom check` | D-75, D-79, D-102 |
| `after` | Processes of the same machine that start first. A cycle, or a name that is not there, is an error | D-75 |
| `realtime` | `SCHED_FIFO` priority (1..99) of the systemd unit; or `nice` (-20..19), not both | D-75 |
| `cpus` | The processors it may run on | D-75, D-99 |
| `memory` | Its systemd memory limit; `crom check` compares it with what its slots take | D-75, D-102 |
| `env` | Environment variables | D-75 |
| `describe` | `no`: the process is not asked what it declares (a driver that only runs on the robot). `<file>`: read this stored description instead of running it | D-78 |

Format rules:

- The file uses CROM's YAML reader, the same one that reads ROS 2 parameter files
  (`crom::yaml`, `param_file`). Processes, chains, orders, modes and restart entries are
  **maps by name**, never lists of maps. Inline maps (`{ a: 1 }`) are accepted, also nested
  and on several lines; a repeated key is an error.
- Durations and sizes go through one grammar (`crom_core::units`): `ns us µs ms s m min h`
  and `B K M G T` or `KiB MiB ...` (powers of 1024; `KB`/`MB` are refused as ambiguous).
  Yes/no keys (`security`, `closed`, `blackbox`, `describe`) go through one vocabulary
  (`units::flag`).
- An unknown key is an error. `crom deploy check` reads the whole file and reports every
  mistake at once, each with its path in the file.
- Component names are ROS node names (fully qualified, `/controller`). An activity that is
  not the main one of its component is named `/component:activity`.
- The system file has **one reader, the CLI**. The daemon never parses it: what `cromd` needs
  (schedule table, mode table, restart list, integrity list, black box settings, seal) is
  compiled by the CLI into small files that travel in the release (`crom.schedule`,
  `crom.modes`, `crom.restart`, `crom.integrity`, `crom.blackbox`, the seal) or are placed in
  the domain by a command (`crom schedule set`, `crom mode load`, `crom restart load`,
  `crom seal`).

**Why.** The first design (D-11) put everything in one file with the shape of a ROS parameter
file: node names at the first level, a `crom:` block next to `ros__parameters`, and a
reserved key `crom__system` for deployment and global constraints. The shape was chosen so
that an existing ROS parameter file would be a valid CROM file. In the final design the two
roles separated. What a component declares comes from the program (section 11.3), in that
same parameter-file shape, so parameter files stay untouched and valid. What the integrator
declares lives in `crom.system.yaml`, which appeared with `crom deploy` (D-75) and became the
single description of the system. One file for check and deploy means the system that is
verified is the system that is sent.

**Rejected.** Lists of maps for processes or chains (the reader shared with parameter files
does not have them, and names make error messages and overrides addressable). A separate
security policy file (policy is derived from this file, D-44). A `criticality:` mark per
component (no such mark exists; rigor is declared per system, section 11.9).

**Rules.**
- A new key states its owner decision, is off or neutral when absent, and is validated by
  the single parser (`deploy/system.rs`) with a path-based error.
- New structure uses maps by name, the shared duration and size grammars, and the shared
  flag vocabulary.
- If the daemon or the core needs the new information at run time, the CLI compiles it into
  a versioned file of the domain or the release; `cromd` does not read the system YAML.
- If the key changes what may run or how it behaves on a sealed system, it goes into the
  seal under its fingerprint (section 11.8).

**Status.** Implemented. Keys that belong to designs kept for later and do not exist today:
`alternatives:` (D-119, section 12.10) and `cpu_quota:` (D-103).

### 11.3 A program says what it declares: `--crom-describe` (D-12, D-78 B1)

A component is defined in code. In the simplest form the whole program is:

```cpp
int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  crom::Component component("controller");
  auto scan = component.connect_in<crom::sensor_msgs::msg::LaserScan>("/scan");
  auto cmd = component.connect_out<crom::geometry_msgs::msg::Twist>("/cmd_vel");
  auto max_speed = component.param("max_speed", 1.0);
  scan.set_max_age(150ms);

  component.run(
    crom::Schedule::hz(100.0), crom::Inputs(scan), [&](crom::Cycle & cycle) {
      cmd.set(compute(*scan.get(), max_speed.get()));
    });
}
```

There is no file and no generated code, and no class has to be inherited (one may be, 15.15,
D-157). The declaration is
verified when the program starts (type, hash, permissions, the seal if there is one), and a
component whose declaration fails does not reach `Active`.

Any CROM program, in any language (Rust, C, C++, Python, Ada, TypeScript), describes itself
on request. The trigger is the environment variable `CROM_DESCRIBE` or the option
`--crom-describe` on its command line:

- `CROM_DESCRIBE=1` writes the description on standard output;
- `CROM_DESCRIBE=<file>` writes it to that file, apart from whatever the program prints;
- `CROM_DESCRIBE=<dir>/` writes `<pid>.yaml` in that directory, so that a command that starts
  several processes (a launch file) yields one description per process.

What happens in a describing process:

1. Its components join a **private domain** in `/dev/shm` (`crom-describe-<pid>-<n>`), empty,
   without a daemon. Nothing of the real domain is touched. The private domain remembers the
   number of the domain the program would have joined.
2. The program runs as far as its cycles. **No step is executed.**
3. The description is written once every cycle that was created has started (the stages of a
   sequence start with their lead) and nothing new has been declared for 0.5 s. A program
   without cycles (its own loop, a wait, a long start-up) is described when nothing has been
   declared for 3 s; its loop runs meanwhile in the private domain.
4. The process ends with `_exit` (`crom_shm::shutdown::exit_now`). The rest of the program is
   still on the stack; its exit path (C++ destructors, the Python interpreter) must not run.
5. A describing process that dies leaves its private domain behind; the next process that
   describes removes it.

The decision to describe is taken once per process, when the first component is constructed.
It lives in the core (`crom/src/describe.rs`); the language libraries contribute nothing,
because all of them start their cycles through the core.

The output has the shape of a ROS 2 parameter file:

```yaml
# What this program declares (crom --crom-describe).
crom__describe:
  version: 2
  crom: 0.0.1
  program: relay
/relay:
  crom:
    cycle:
      period: 500ms
      deadline: 500ms
    inputs:
      /chatter:
        type: example_interfaces/msg/String
        hash: RIHS01_5509d866...
        max_age: 2500ms
    outputs:
      /relay:
        type: example_interfaces/msg/String
        hash: RIHS01_5509d866...
  ros__parameters:
    gain: 1.0
```

Per component, under `crom:`:

- `cycle` (the main cycle) and `cycles` (named cycles and activities), each its execution
  contract (11.11, D-167): `period` (with a clock), `min_gap` and `sources` (what wakes it:
  `data`, `requests`, `trigger <name>`), `deadline`, `realtime` (`try` or `required`) with its
  `priority`, `cpus`, `budget` (D-99), `start`, the reactions that are not the default
  (`on_miss: deactivate 3/10`...). An activity or a step of a chain also says what is its own
  and where it runs: `owns: ["output /wheels/command", "shared reader speed"]` and
  `chains: ["rt"]` (D-87), and the guarded states it may hold with their most held:
  `locks: {costmap: 300us}` (`unknown` when not declared, `open` when nobody was declared for
  it, D-98). A thread that only drives the life cycle of a component is not said: it runs no
  step. Version 1 (`rate`, `realtime: true`, `at_most`, `shares`, `holds`) is still read.
- `inputs` and `outputs` with `type`, `hash`, and where they apply `max_age`, `local`
  (D-77), `fixed: true` (a fixed slot shape, D-85), `integrity: true` (D-110). Each output
  also gives its capacity, its limit if it can grow, its buffers and history, from which
  `bytes`, `bytes_most` and `bytes_realtime` are computed (D-102).
- `services`, `clients`, `actions`, `action_clients`.
- `parameters` with their limits and `required: true` where declared without a default
  (D-102).

`ros__parameters` holds the parameter values, exactly as a parameter file would. What ROS 2
gives every node by itself (the parameter and lifecycle services, `/rosout`) is left out.

When a parameter value given to the program would be refused, or a required parameter is
missing, the description does not stop at the first problem: it continues with the default so
that `crom check` can report every problem at once (D-102).

**Precedence when a file and a program both speak for a component.** The file wins for
values (rate, names, parameter values); a disagreement in type or direction is an error.

**Why.** Self-description is the piece that lets the programmatic form keep verification
before running. Running the real program to its cycles, rather than analysing its source,
means names computed in code, namespaces, remaps and parameter files are all resolved by the
same code that will resolve them on the robot. The private domain makes it safe to ask a
whole system at once on a development machine where a real system may be running. `_exit` is
used because the program was interrupted in the middle of its start-up and an ordinary exit
would run arbitrary user code.

**Rejected.** Static analysis of source code in five languages. A separate build of only the
"declaration phase" as the general mechanism (kept as one of the two options for
cross-compilation, section 11.10).

**Rules.**
- The same example must give the same description in every language. A test in
  `crom_examples` compares the descriptions of the examples across languages. Memory figures
  are excluded from that comparison, because each language opens different internal slots.
- Describing never runs a step, never touches the real domain, never starts a daemon and
  never uses the network.
- Everything a component declares must be declared before its cycles start to be part of the
  description. A component should not hide declarations behind the arrival of data.
- The format carries `version` under `crom__describe`; a change to the format raises it.
- The YAML reader that reads descriptions is the one that reads ROS 2 parameter files; it
  understands escapes in quotes (`"a \"b\""`, `'it''s'`) and an apostrophe inside a word.
  Fixes to it affect parameter files too, and must keep them compatible.

**Status.** Implemented. Missing: a way to obtain the description of a cross-compiled program
on the build machine (A-11, section 11.10); until then such a process uses `describe: <file>`
or `describe: no`.

### 11.4 `crom check`: whether the system fits together (D-78 B2)

`crom check` answers one question before anything runs: do the components of this system fit
together? Errors are printed with `!` and make the command fail; warnings with `~` do not.

```
$ crom check
crom check: 4 components in 5 processes (not described: camera)
  ! /chatter has 2 writers (/talker, /talker2): add it to multi: if that is meant
  ! /controller reads /odom with max_age 50ms: /base writes it every 100ms, so it is often older
  ~ process lidar: ended with code 1 before saying what it declares: cannot open /dev/ttyUSB0
    chain scan_to_cmd (/scan → /controller → /cmd_vel): at most 15ms (limit 30ms)
2 errors, 1 warning
```

**How it gathers the model.** It starts every process of `crom.system.yaml`, all at once,
with `CROM_DESCRIBE=<dir>/`. Each process runs in its own process group, which is killed at
the end. The processes are kept off the network: `ROS_AUTOMATIC_DISCOVERY_RANGE=OFF`, and
Zenoh neither connecting nor listening. Each has 15 s by default (`--timeout S`). A process
with `describe: no` is not started; one with `describe: <file>` is read from the file.
`crom check a.yaml b.yaml` adds stored descriptions, or checks them alone without a system
file.

The command line of each process is read with the same reader the runtime uses
(`crom_core::ros_args`), applying parameter files and `-p` in the order given, so the remaps
and parameters `crom check` predicts are the ones the component will apply.

A process that fails, is not a CROM program, or does not answer in time is a **warning, never
silence**. It also weakens what can be concluded: "nobody writes `/x`" becomes a warning that
names the processes that could not be asked.

**What it checks.** The first design listed ten checks; the table says what each became.

| Check | Example it catches | Result |
|---|---|---|
| Everything read has a writer, everything called has a server, or it is in `external:` | a subscription to `/scna` | error (warning if some process was not described) |
| One type and one hash per name | `Twist` against `TwistStamped`; two versions of a message | error |
| One writer per topic unless in `multi:`; one server per service and per action | two controllers on `/cmd_vel` | error |
| Freshness can be met: `max_age` below the period of its writer | `max_age = 50 ms` from a 10 Hz writer | error |
| Freshness is tight: `max_age` below the writer's period plus its deadline | a value from a writer that runs late | warning |
| Loops between components without cycles | each value may set off the next without end | warning (with a cycle there is a delay, so it is fine) |
| Chains: each named path against its `max_latency` | a chain out of bound; a bound that rests on a deadline, a response not proven or a crossing without `network:`; a component without a cycle or in Python on the path | error |
| Order and activation (`schedule:`) | an activity that does not exist, an order across machines, deadlines that do not fit the period, an order against the data flow | error or warning (D-49) |
| Schedulability | utilization above 1; a response time above the deadline | section 11.6 |
| Parameters and memory | a required parameter nobody gives; `/dev/shm` too small | section 11.7 |
| Real time and slot shapes | a real-time activity that writes an elastic port, or reads a topic whose writer is neither fixed nor real time | warning (D-85) |
| Guarded states | one shared by a real-time activity and one that is not, or by real-time ones with deadlines ten times apart | warning (D-98) |
| Daemon scheduling | `cromd` at priority 50 or above, or at or above a real-time component of its machine; a process whose `realtime:` is above its activities | warning (D-80, D-99) |
| Modes | a mode that leaves a contracted input without an active writer; a rule that goes up | error (D-105) |
| Restart | a supervised component that does not exist or whose process is unknown | error or warning (D-112) |
| Integrity | a writer of a topic with integrity that cannot add the check (a ROS 2 node) | error (D-110) |
| Sealed memory | a closed system on a machine that cannot seal memory | error (D-113) |

Freshness is judged by the cycle that owns the output being read (the `owns` of the
description), not by the fastest cycle of the writing component.

**Chains.** A chain is a path `topic, component, topic, ...` that data follows, with the
longest it may take end to end. Its bound is the sum, over the stages on the path, of the
wait for its turn (a period, when the stage may have just missed the datum) plus its proven
response (section 11.6). Declared order tightens it (D-49): a stage that runs after the
previous one in an `order`, or is activated by its data, does not wait a period; the first
stage counts the writer of its input. The stage of a component is the cycle that owns the
output (`owns`, by direction and name); with several cycles and none owning it, which one
writes it is not said: an error. A stage whose response is not proven makes the chain
`UNKNOWN`, with its hypotheses said (a deadline is never printed as a bound); a chain
declares rigor, so that is an error. A component without a cycle cannot be bounded, and
neither can one in Python or TypeScript (no real-time guarantee can be given for them): both
are errors in a chain.

**Single writer.** CROM allows several writers per topic at run time (D-38). That a topic has
one writer is therefore a property verified here, not a lock in the store: more than one
writer is an error unless the topic is in `multi:`.

**Other outputs.** `--json` gives everything as one object. `--seal F` writes the seal
(section 11.8). `crom deploy check` and `crom deploy` run `crom check` before sending
anything; `crom schedule set`, `crom mode load` and `crom restart load` run it before writing
anything into the domain.

**Why.** These are the errors that otherwise appear on the robot as a component that
silently receives nothing, a controller that is always held by a freshness contract, or a
chain that is too slow once a month. All of them are decidable from declarations.

**Rejected.** Making `crom check` a mandatory build step for every package (the first design
said "a failing check fails the build"): a system is a property of an integration, not of a
package, and a beginner's package must build and run with nothing declared (section 11.9).
Hiding processes that could not be described: an incomplete model must be visible, because
every conclusion drawn from it is weaker.

**Rules.**
- All analysis is in the CLI, before running. `crom check` adds no cost to a running system.
- A new check states whether its finding is an error or a warning and why; what smells wrong
  when no rigor was declared is a warning (section 11.9).
- `crom check` must predict exactly what the runtime does: it uses the core's readers for
  `--ros-args`, names, parameter files, units and slot sizes. A second implementation of any
  of these inside the checker is a defect.
- A message names the component, the port, the figures and what to change.
- Checks for features that do not exist yet arrive with the feature, not before.
- Each finding is a rule CK-n in `safety/tools.yaml`, with at least one test that seeds that
  error into an otherwise correct system and sees it said, and a correct system gives no
  finding at all (D-138, 22.15). A new finding takes the next CK number with its test.

**Status.** Implemented. Missing: the warning for `rclcpp` used inside a real-time cycle
(D-93), and the black-box history estimate (D-109 stage 2); both are planned for 1.0. Checks
for declared remap alternatives are part of D-119 (not now).

**A program that checks itself (D-151).** `crom check system.yaml <process>=<description>` takes
the description that the process has already given instead of starting it again, so that a
program can check the system it is about to be part of before it activates.

### 11.5 `crom check --live` (D-78, D-99)

`crom check --live` applies the same checks to the **running domain** instead of to
descriptions. It builds the model from what the monitoring tools already read (endpoint
records, status pages, the graph kept by `cromd`), so ROS 2 nodes seen through the daemon
take part as writers and readers. The components that are the `crom` tool itself looking
(`/crom_cli_*`) are left out, as is what every node has by itself.

It differs from the static check in three ways:

- **No freshness.** `max_age` exists only in descriptions, not in the domain, so freshness is
  not checked live.
- **Measured costs.** For schedulability it uses the longest step seen so far for each
  activity, labelled `measured` and stated not to be a guarantee (section 11.6).
- **No `shares`.** Which activities use each guarded state is only in descriptions; the hold
  and wait times are shown by `crom ps` per activity instead.
- **Jitter seen.** The largest start delay of each real-time cycle is compared with the
  `jitter:` its machine declares, and a cycle that started later is said (CK-75).

`--live` cannot be combined with `--seal`: a running domain is not sealed from what it
happens to show; a seal comes from checking what the processes declare.

**Why.** It answers "is what runs now consistent?" without stopping anything, and it is the
only way to include programs that cannot describe themselves. It is deliberately the weaker
form: it sees one moment of one execution.

**Rules.**
- `--live` reads; it never takes a reader seat on a topic or perturbs a component.
- A figure that was measured is always labelled as such and never presented as a bound.

**Status.** Implemented. Not done: reporting a stuck step (D-104) as an error.

### 11.6 Schedulability: does it fit the machine? (D-99)

Fitting together is not enough: each real-time activity must also finish before its deadline
on the processors of its machine. `crom check` proves it where a proof is possible and says
plainly where it is not.

**The cost of a step** (C) is the one input the declarations lacked. It comes from three
sources, in order of precedence, and the source used is always printed:

1. **The integrator**, measured on the target hardware: `budgets:` in the system file
   (`/controller_node:rt: 2ms`). Printed as `file`.
2. **The programmer**: `Schedule::budget(d)` in Rust, `.budget()` in C++, `Budget` in Ada,
   `budget=` in Python (accepted, without guarantee). It must be greater than zero and at
   most the deadline. It appears in the description. At run time a step that exceeds its
   budget is counted (`budget_overruns`) and reported, at most every 10 s and without
   allocating, like a missed deadline; the reaction is the usual `on_miss` (D-82). Printed as
   `budget`.
3. **Measured**, only with `--live`: the longest step seen. Printed as `measured`; a
   response built on it is shown, never proven (`UNKNOWN`).

Without a cost nothing is invented: the response of a real-time activity without one is
`UNKNOWN`, saying so.

**The model** is the one of the execution contracts (11.11, D-167), and nothing beyond it.
The analysis reads each cycle's contract and gives a verdict per property: `PASS`, `FAIL`,
`UNKNOWN` (with what is missing) or `NA`.

- Tasks: the contracts with real time (`Try` or `Required`). Those without it are not
  analysed (`NA`): they run below every `SCHED_FIFO` thread and no guarantee can be given; they
  still count as holders of guarded states.
- Priority: the executor's, derived from the deadline by the same rule in every process
  (D-46); a step of a chain runs at the priority of its chain.
- Processor: the contract's CPU set (`cpu(n)`), or the `cpus:` of its process in the file
  (by the process of its identity, a field); otherwise any.
- Arrival: `Periodic` by its period; `Sporadic` (on data, requests or triggers) by its least
  gap, `at_most`, or `UNKNOWN` without one; `Mixed` adds the demand of both: its clock and its
  least gap each bring a step, and a step of each may wait at once. An activity the schedule of
  the system activates `on <topic>` has no least gap: `UNKNOWN`. The time between looks of a
  step without a clock is never a period.
- A chain is one task: its steps merged by union (the sum of their costs; the most frequent
  clock and every least gap; the strictest deadline; the longest hold per guarded state, an
  unknown one dominating), so that no order of declarations changes a verdict.
- Offsets of a time table are ignored (a safe bound).

**The analysis.**

- **Pinned to a processor.** Per processor, fixed-priority response-time analysis:
  `w = C' + B + Σ ⌈(w + Jj)/Tj⌉·Cj'` over the activities `j` of higher or equal priority on
  that processor, iterated to a fixed point or past the deadline, and `R = J + w`. Activities of equal priority (FIFO threads
  do not preempt one another) count each other as interference. The activity is schedulable
  if `R ≤ D`. A task's own streams each add one step (a mixed arrival pays two). The
  recurrence is exact for one processor, independent tasks and `D ≤ T`: CROM refuses `D > T`
  in a periodic real-time schedule, and any other contract with a deadline beyond its least
  separation (`D > T`, the case of Lehoczky) is outside the model: `UNKNOWN`, never a
  number. Integer nanoseconds, a bounded number of iterations.
- **Per-processor utilization** `U = Σ C/T`: above 1 is an error, with the figures.
- **Not pinned.** Linux places the thread and there is no cheap exact analysis: the response
  of a task not tied to one processor is `UNKNOWN`, and it interferes with every processor it
  may run on (its CPU set, or all). Total utilization above the number of processors is a
  `FAIL`.

**Blocking, jitter and context switches (Aud-5, D-139).** The three terms the textbook
equation adds to C and to the interference:

- **B, blocking** by guarded states (8.9), whose locks inherit priority and never nest. For
  task i, over the states that i or a task of higher or equal priority uses (push-through
  blocking) and the holders j of lower priority in the same process, `B_i = min(Σ_k max_j
  h_jk, Σ_j max_k h_jk)`, where h is the declared most held (`max_hold`, or `sections:` in the
  file). The holders are all the contracts that declare the state, with real time or not.
  A family of states (D-150) counts once per lower-priority holder. `UNKNOWN` when a holder's
  section is not declared (CK-73), when the state has no declared users (any thread may hold
  it), or when its users are not all on the one processor of the task (blocking across
  processors is outside the model, CK-76).
- **J, activation jitter**: `jitter:` per machine (or for all of them under `timing:`), how
  late a real-time thread wakes there.
- **Context switches**: `switch:` per machine; each task pays two per preemption,
  `C' = C + 2·switch`.

Without `timing:` both are 0 and a note says that the bound leaves them out. Lines show `B`
and `J` when they are not 0. `crom check --live` compares the start delay seen with the
declared jitter and says a real-time cycle that started later (CK-75).

**Structural checks**, made even without costs: a processor the machine does not have
(`cores:` per machine, or what `crom doctor` measures at deploy, or this computer's) is an
error; two real-time activities on one processor with the same priority is a note; a
real-time activity that is not pinned while others are is a warning; a process whose
`realtime:` (its systemd priority) is above the priorities CROM gives its activities is a
warning.

**Tighter chains.** A chain's bound is built from proven responses only: a stage that is
ordered or data-driven adds its response time R; in a time table, the stages before the last
count their deadline slot, proven only because their responses are. A stage whose response
is not proven (no cost, not real time, not pinned, no least gap) makes the chain `UNKNOWN`,
and the output says the hypothesis (`if /x ends within its deadline 8ms (why), it is at most
…`): a declared deadline is never printed as a bound (CK-77). A chain that crosses machines
adds the `network:` delay declared on the chain; without it, the chain is `UNKNOWN`.
How stages are linked matters and is modelled explicitly (`schedule::Link`: `Unchained`,
`TimeTable`, `Relay`, `OnData`): in a time table between processes the next stage starts at
its offset even if the previous one finishes early, so only the last stage counts its R; in
a relay inside one process and with activation on data, every stage counts its R.

Output, per machine and processor:

```
    processor 2 of robot: 3 real-time activities, utilization 0.41
      /sensors_node:rt     C 0.2ms (budget), T 5ms, D 5ms: R 0.2ms
      /localizer_node:rt   C 2.3ms (file), T 20ms, D 20ms: R 2.5ms
      /controller_node:rt  C 4ms (budget), T 33ms, D 10ms: R 6.5ms
  ! processor 3 of robot: utilization 1.20 (more than 1): /a 6ms/10ms, /b 3ms/5ms
  ~ /planner_node:plan of robot: not proven: its cost is not known (Schedule::budget, budgets: in the file)
```

**What a verdict does** follows rigor (11.9): of a contract that declares it (`realtime:
Required`, a deadline with `on_miss`, a stage of a declared chain, a closed system), a `FAIL`
or an `UNKNOWN` is an error, which stops `crom deploy` (and a closed system does not start);
of one that does not, it is advice. A processor the machine does not have is always an
error.

**Why.** Period, deadline, priority and processor were already declared; with the cost, a
textbook analysis gives a real guarantee for the common deployment (critical activities
pinned to isolated processors). Deriving the model from what the runtime actually does means
the proof is about the system that runs, not about a separate configuration.

**Rejected.** Inventing a cost when none is given (a default would turn "unknown" into a
false proof). Treating a measured maximum as a bound. An approximate multi-processor test
presented as a guarantee.

**Limits (not in 1.0).** Exact global multi-processor analysis; cache and memory
interference; EDF; guarantees for work that is not real time; statistical worst-case costs
(pWCET). Budgets are monitored, not enforced: enforcement by the kernel (`SCHED_DEADLINE`)
is the design of D-103, kept for after 1.0.

**Rules.**
- The analysis uses the runtime's own rules (`priority_for`, the schedule table, the loop
  structure). If the runtime's scheduling changes, the model changes in the same commit.
- Every simplification must err on the safe side and be named as a bound.
- A cost always carries its source; a result that rests on a measurement says so.
- Run-time cost of this feature is one subtraction per cycle when a budget is declared; no
  allocation and no system call.
- The reference test is the textbook example (C, T) = (3, 7), (3, 12), (5, 20), with
  R = 3, 6, 20, and a variant that does not fit; it must keep passing.

**Status.** Implemented, with the terms of Aud-5 and the verdicts of D-167 (11.11). The
reference tests include the textbook blocking cases (two tasks and one lock, push-through
blocking, the minimum of the two sums), properties of the analyser (permuting declarations
never changes a verdict, raising a cost or a hold never improves one, an unknown holder never
makes one better) and a discrete-time simulator that no proven response is below, with the
case of Lehoczky (`D > T`) `UNKNOWN`.

**Rejected** for Aud-5: a blocking term for nested locks (nesting is an error, 8.9); priority
ceiling (8.9).

### 11.7 Parameters and memory, checked before running (D-102)

**Parameters.** The parameters of a component are those of a ROS 2 node: type, default,
range and read-only as in the ROS 2 descriptors; values through `--ros-args -p` and
`--params-file` with `ros__parameters`; `ros2 param` operates on them. CROM adds no
parameter semantics of its own. What it adds is the check before running, from what the
system file already holds (each `run:` line carries its `-p` and `--params-file`) and what
each program declares.

- **Required parameters.** A parameter declared without a default must be given, as with
  `declare_parameter<T>(name)` in rclcpp. In CROM: `param_required::<T>(name)` or
  `ParamOptions::required()` in Rust, `ParamOptions` with `required` in C++,
  `param(name, type=..., required=True)` in Python, the `required` field of
  `crom_param_options_t` in C. At run time, without a value the component is not created and
  says so. `crom check` reports it as an error: "`/controller` needs parameter `max_speed`:
  give it with `-p` or in its parameter file".
- **A value that would be refused** (another type, out of range) is an error with the reason
  and where it was given: "`/controller.max_speed`: "fast" is not a number (from
  `params/nav.yaml`)". The judgement is the core's (`crom::param::refusal`), the same the
  component would make.
- **Given but declared by nobody** is a warning with the closest declared name ("`max_sped`
  is given to `/controller`, which does not declare it (`max_speed`?)"). The same for a block
  of a parameter file for a node that is not in that process, and for `-p node:name` naming a
  node that is not there. `use_sim_time` and `qos_overrides.*` are excluded; `/**` blocks are
  supported.
- **Read-only** parameters need no check in advance: a change at run time is refused then.

**Memory.** The store lives in `/dev/shm` (tmpfs) and counts against the memory of the
process that writes each slot.

- The size of each slot is computed with the store's own formula (`crom_shm::slot_bytes`,
  `history_bytes`) from what the description gives for each output: capacity, limit if it
  grows, buffers, history. An elastic output is counted at its limit, the most it can take.
- **Per process:** if the file sets `memory:`, what its slots take must not exceed it
  (systemd would end the process when the slots grow): an error with the figures.
- **Per machine:** the sum of its slots against its `/dev/shm` (`shm:` in the file, or what
  `crom doctor` measures at deploy, or this computer's): above 80 % a warning, above 100 % an
  error. This catches, for example, a container with the default 64 MB of `/dev/shm` before
  anything runs.
- **Real time:** an output of a real-time activity whose type is unbounded and has no
  declared capacity is a start-up error (D-85); `crom check` reports it earlier, by name.

Output: one line per machine with its use and space and its largest slots, then the errors
and warnings:

```
    memory of robot: 412 MiB of 1.9 GiB of /dev/shm (21%); largest: /points 256 MiB, /map 48 MiB
  ! process camera of robot: its slots take 300 MiB, over its memory: 256M
```

**Why.** A parameter name typed wrong is accepted silently by a node unless it allows
undeclared parameters only on purpose, and is one of the most common configuration mistakes;
a store that does not fit fails at the third message rather than at start-up. Both are
decidable from declarations.

**Rules.**
- No CROM-specific parameter semantics: a parameter file valid for ROS 2 is valid for CROM
  and means the same.
- Memory figures come from the same functions the store uses; tests compare them with the
  real size of the files in `/dev/shm`. A second formula is a defect.
- A beginner example keeps working with a bare `ros2 run`: examples meant for beginners do
  not gain required parameters.

**Limits (not in 1.0).** Values given at run time (the component judges those on arrival);
the heap memory of each program (it is not declared).

**Status.** Implemented.

### 11.8 Static configuration: the closed, sealed system (D-48)

A system can be declared **closed**: only the components, ports, types and contracts that
were checked may run, and what runs can be proved to match them (the files are covered by the
signed release, D-169; a hostile process of the same user is outside, as the threat model says). This closes the gap that a critical-systems review names
"static configuration" (C-4).

The mechanism has three parts.

**The seal.** `crom check --seal F` writes, when the system fits together with no errors,
what it verified: every component with the machine it runs on (or `*` for any), its ports
with their types and hashes (the hidden topics of a service or action go with their port),
`external` and `multi`, and the declarations that must not be changed afterwards: `faults:
allowed` (D-106), the black box (D-109) and `integrity:` (D-110); and, since its version 2,
the execution contract of each cycle and the `max_age` of each input (D-167, 11.11): a cycle
whose period, policy, deadline or reactions changed, or an input whose freshness changed, is
refused with `Error::Closed` when it starts. The seal carries a
**fingerprint**: the SHA-256 of its canonical text. Processes that were not described are
listed with a warning: if they make CROM components, a sealed system refuses them.

**Sealing a domain.** `crom seal F [--machine M]`, or `cromd --sealed F --machine M`, places
the seal in the domain (`<shm>/sealed.yaml`). It stays there if `cromd` dies and until it is
lifted with `crom seal --off`. `crom seal` with no file says how the domain is sealed and
lists the last things refused.

**Enforcement, in the core, for every language.** When a component is constructed and when
each port is created, it is checked against the seal. A component, port, type or hash that is
not in the seal is refused with `Error::Closed` (`CROM_ERR_CLOSED` in C, `Status::Closed` in
C++, `Status.CLOSED` in Python, `Closed_Error` in Ada), with the reason, and the refusal is
recorded (`sealed.refused`):

```
sealed system: /listener: input /chater (example_interfaces/msg/String) is not in the sealed
system (fingerprint 3f2a91c4)
```

Consequences:

- **Nothing is rewired.** A remap from code or with `crom remap` is refused at once
  (chapter 12; the one planned exception is D-119).
- **Fail closed.** A seal that cannot be read, or that was edited after it was written (its
  fingerprint no longer matches), refuses everything new.
- A sealed component may restart and connect its ports again.
- A machine with no components in the seal refuses everything CROM. That is valid for a
  machine that only runs drivers, and `crom seal` warns about it.
- `crom ps` starts with the state of the seal:
  `sealed <fingerprint> as <machine>: complete`, or `incomplete: ...` with what is missing,
  and the number of refusals.
- A closed system uses fixed slot shapes (D-85): everything is reserved at start-up and
  never re-created.
- Towards other machines no extra policy is needed: in a sealed domain only sealed ports
  exist, and those are the only thing `cromd` forwards.

**In deployment.** `closed: true` in `crom.system.yaml` makes `crom deploy` require the
check (it cannot be combined with `--no-check`), seal what was verified, ship the seal in the
release, and have `cromd` seal the domain of each machine before anything starts. A release
of a closed system is good only once everything sealed for the machine runs. A closed system
also requires the signature of the release (D-114) and, where the kernel supports it, sealed
memory (D-113).

**Why.** Verification before running is only worth as much as the guarantee that the system
that runs is the one that was verified. The seal turns the result of `crom check` into
something the runtime enforces, and the fingerprint into evidence that can be read on the
robot. Because CROM has no per-component criticality mark, the closed system is also the
place where "strict" is declared for a whole system.

**Rejected.** A seal that lives only in the daemon (it must survive the daemon, and
enforcement must not depend on a process that can die). Opening the system when the seal is
unreadable (an attacker or an accident would only need to damage the file). A separate
allow-list written by hand (the seal is derived from the check, so there is nothing to keep
in step).

**Rules.**
- Enforcement is in the core, at construction and at port creation; a binding never decides.
- Anything new that connects, moves or changes what a component may do must be checked
  against the seal, and any new system-file declaration that affects safety must be carried
  by the seal under its fingerprint.
- The seal format is canonical text; a change to what it contains changes fingerprints and
  must be versioned and documented in `docs/formats.md`.
- A refusal always says what was refused and the fingerprint, and is recorded.

**Status.** Implemented, in the core for all languages.

### 11.9 Three levels of rigor (design principle "simple by default")

A beginner must be able to use CROM exactly as they would write a small ROS 2 program, while
the same runtime serves a critical system. What CROM verifies is therefore split into three
levels, and `crom check` and `crom deploy` follow them.

1. **Free and invisible.** What CROM does without being asked: types and hashes checked at
   connection, shared memory, cleanup after a crash, the declaration verified at start-up. A
   user who declares nothing sees only that things fail less and errors explain more.
2. **Advice, never a block.** What smells wrong when nobody asked for rigor (two writers on a
   topic, a topic nobody writes, a parameter nobody declares) is reported and everything
   carries on.
3. **Demanded only when declared.** `max_age`, deadlines, budgets, `chains:`, `modes:`,
   `closed: true`, `integrity:`, `restart:`. The declaration is the switch, and CROM is
   strict with what was declared, not with everything.

Applied to the tools:

- `crom check` run by hand **returns its errors as errors**: whoever runs it asked for the
  verdict.
- `crom deploy` and `crom deploy check` run `crom check` first. What it finds **stops the
  deploy only if the system declares rigor**: `closed: true`, `chains:` or `modes:`
  (`declares_rigor` in `crom-cli`), or if a contract that declares rigor (`realtime:
  Required`, a deadline with `on_miss`) has a property that fails or is not proven (D-167).
  Otherwise the findings are printed and the deploy goes on, with a line that says so. `--no-check` skips the check, except that a closed system and
  a system with modes cannot be deployed without it.
- Running a program needs no check and no system file at all.
- A sealed system is the strictest level: the check is no longer advice or a gate but
  something the core enforces at run time.

Every feature that touches verification must state three things: what someone who does not
ask for it sees (ideally nothing), how it is switched on, and whether each thing it detects
is a warning or an error depending on what was declared.

**Why.** A tool that blocks a beginner for something they did not ask for is abandoned, and
a tool that only advises is not enough for a system that must be certified. Making the
declaration the switch gives both without two products.

**Rules.**
- No new check may stop a system that declared no rigor.
- No feature may force a user to write a declaration they did not ask for.
- Rigor is declared per system (and per contract), not by a global "strict mode" flag.

**Status.** Implemented.

### 11.10 Planned work on declaration and verification (A-11)

**`--crom-describe` under cross-compilation (A-11).** With `build_on: here` the binaries are
built for the robot's platform and cannot run on the build machine, so `crom check` cannot
ask them. Today such a process uses `describe: <file>` (a description stored from a native
run, or written by hand), `describe: no`, which weakens the check to warnings for what it
might write, or `<process>=<file>` with the description the program gave on the robot. Two
options are open: run the binary under emulation (qemu-user), or also build the declaration
phase for the host. The solution must keep the property that the description comes from the
same code that runs. Planned for 1.0.

**Done from this list:** the timing terms of Aud-5 (11.6, D-139) and the confidence in the
tools, C-2 (22.15): each rule of `crom check` is specified and tested with the error it
catches, and the output of `crom generate` is verified against ROS 2.

**Other pending checks**, owned by their decisions: the warning for `rclcpp` inside a
real-time cycle (D-93), the black-box history estimate (D-109 stage 2), and `max_age` across
machines against the measured clock uncertainty (D-27).

**Status.** Planned for 1.0.

### 11.11 One execution contract, from the code to the verdict (D-167)

**Status.** Implemented. Accepted by fmrico (2026-12-25). From the independent audit of
2026-12-24 (N01, N02, N03, I02, I11 = RT-01, RT-02, I12, I13, I14, I15, I40, RT-03, RT-04,
RT-05, RT-08 in part, SAFE-01 in part) and its verification on `e15cd32`.

**The problem.** What a program asks of its execution (period or trigger, deadline, budget,
CPU, real-time policy, locks it holds, outputs it owns) is rebuilt three times, by three sets
of rules:
- **The runtime** splits a `Schedule` into a whole and its stages (`whole_of_one`,
  `for_stage`). A `Component::run` that also wakes on data or requests becomes a one-stage
  sequence whose stage loses CPU, real-time policy and deadline (N01); its report is the
  stage's, not the whole's (N03).
- **The description** prints the cycle registered under the component, which can be that
  stage, so the activity leaves the analysis; and it prints the internal look of 100 ms as
  the rate of an activity woken by data (N02). `Try` and `Required` are described alike
  (RT-03).
- **`crom check`** parses with its own conversions (`rate: 1e-30` panics, `realtime: tru` is
  false, I14), matches identities by text (I12, I13), takes lock holders only from real-time
  tasks (I11: a non-real-time holder blocks for 0), merges a chain's locks keeping the first
  one found (I02: the order of the stages changes the verdict), groups by CPU only tasks
  pinned to it (I40), applies the response-time recurrence where it is not valid (`D > T`,
  RT-05; 11.6 says `D ≤ T` is validated, and it is not), and turns "not known" into a note or
  a deadline used as if it were a proven bound (RT-03, RT-04).

The result can be a PASS that nothing supports: the worst outcome for a tool meant for
critical systems.

**Decision: an `ExecutionContract`, built once, used by the three.** When a cycle is made, the
core builds its contract from the `Schedule` and the ports, validated once with one set of
conversions:
- **identity**: machine, process, component, activity, as fields, never parsed back from text;
- **executor**: policy (`Off`, `Try`, `Required`), CPU set, priority;
- **arrival**: `Periodic { period }`, `Sporadic { min_gap, sources }` (data or requests,
  `min_gap` from `at_most`, or unknown), or `Mixed` (both);
- **deadline** (`D ≤ T` for a periodic real-time contract, validated) and **budget**;
- **locks**: each `Guarded` it may hold, with its longest hold and holds per step, or unknown;
- **owns**: its ports as `{direction, name}`; the chains it is part of.

The runtime derives the whole and its stages *from* the contract, so a lone stage runs with
its owner's identity and policy, and one report carries the whole's measures and the step's,
named apart (N03). `--crom-describe` serialises the contract as it is; `crom check`
deserialises it into the same type (one crate, `crom`, owns the type and its validation).
The same conversions serve the C ABI and the bindings, so a duration means the same in YAML,
in Rust and in Python (I14, I15, and D-166).

**The analysis gives a verdict per property**: `PASS`, `FAIL`, `UNKNOWN` (with what is
missing) or `NA`. Its model, written in 11.6 and nothing beyond it:
- tasks are the contracts with a policy other than `Off`; a sporadic arrival without a known
  `min_gap` is `UNKNOWN`, a mixed one adds the demand of both sources;
- the holders of a lock are **all** the contracts that declare it, real-time or not, and a
  `Guarded` without declared users has an unknown holder: `UNKNOWN`;
- merging a chain's stages is a union: the longest hold per lock, and unknown dominates; the
  result does not depend on the order of anything;
- a task not pinned to a CPU interferes with every CPU it may run on;
- a lock shared by tasks on different CPUs, or a contract with `D > T`, is outside the model:
  `UNKNOWN`, not a number;
- a chain's bound is built from proven responses only; a stage whose response is not proven,
  or a crossing without `network:`, makes the chain `UNKNOWN`, and the output says which
  parts are hypotheses (a declared deadline is labelled as such, never printed as a bound).

**Rigor decides what `UNKNOWN` does (11.9).** A system without declared rigor sees advice. A
contract that declares rigor (`realtime: Required`, a deadline with `on_miss`, `chains:`,
`closed: true`) turns `FAIL` and `UNKNOWN` of its properties into errors: `crom deploy` stops,
and a closed system does not start. No global "strict" flag: the declaration is the switch, as
11.9 requires.

**The seal covers the contract (SAFE-01, in part).** A closed system's fingerprint includes the
contracts, not only names and types: a binary whose period, policy, deadline, `max_age` or
reactions changed does not match what was checked.

**Properties tested on the analyser.** Permuting declarations never changes a verdict; raising
a cost or a hold never improves one; adding an unknown holder never makes one better; the
response-time result is checked against a discrete-time simulator on small task sets
(including the case of Lehoczky with `D > T`, which must be `UNKNOWN`).

**Also.** The stuck watch of a step starts when the cycle starts, before its inputs are taken,
so a wait while taking them is watched (RT-08, the code part). Budgets stay watched, not
enforced (D-103).

**What it replaces.** The split attributes of `whole_of_one`/`for_stage`, the `Cycle` fields
that mirror the `Schedule`, the reader of descriptions in `crom-cli/src/check` with its own
conversions, `realtime_asked()` as a boolean, and the binary verdicts of `timing.rs`.

**Tests.** The twelve variants of the verification (`Component::run` and activity, each
periodic, on data, mixed, limited, on requests, both) from description to tasks, with the
exact set of identities, policies and arrivals; a deliberately unfeasible one must `FAIL`;
every probe of the audit (I02 permutations, I11 non-real-time holder, I13 owner of `/cmd`,
I14 vectors, I40 free task) as a test of `crom check`; `Try` and `Required` told apart.

**Rejected.** Patching `for_stage` to copy the attributes: the description, the analysis and
the runtime would still disagree elsewhere. Extending the analyser to every variant of
priority inheritance across CPUs: outside what can be proven simply; such systems get
`UNKNOWN`.

**As implemented.**
- The type is `crom::contract::ExecutionContract` (`Identity`, `Executor` with `Policy`,
  `Arrival`, `Lock`, `Own` with `Direction`, `Reactions`). `Schedule::validate` and
  `ExecutionContract::of` are one validation; `ExecutionContract::read` is the one reader of a
  description (versions 1 and 2) and the seal reads its contracts with it. `Cycle::contract()`
  gives it. The reactions (`on_miss`, `on_stale`, `on_stuck`, `on_alloc`, `on_daemon_lost`) are
  part of it: a deadline with a reaction declares rigor, and the seal covers them.
- A cycle keeps its contract, not a copy of the schedule: its deadline, its wake on data or
  requests and its least gap are the contract's. A step of a chain takes the executor of its
  chain (the description says the policy it really runs with); a lone step (a
  `Component::run` or an activity woken by data, requests or triggers) is the cycle of its
  owner, with its identity, policy, deadline and budget, and its whole is made from its
  contract (`Cycle::pace_alone`: the period, or how often it looks while nothing wakes it,
  never written as a rate). `Component::run` on data is built as an activity of one step.
  Its report: the step's measures, and the thread's (`stop`, `skipped`, `realtime`), named in
  the fields of `RunReport`. The cycles of a lone step are counted on it (`max_cycles`, held
  ones too), with no second counter: a step whose cycles are over (its `max_cycles`, a
  reaction that stops) ends its chain, and the report says why (`Stop::MaxCycles`...).
- The thread that only drives the life cycle of a component of a run (`driver`) runs no step:
  it has no contract to say or to seal, and is not described.
- The description (`crom__describe` version 2) writes the contract: `period`, `min_gap`,
  `sources` (`data`, `requests`, `trigger <name>`), `deadline`, `realtime` (`try` or
  `required`), `priority`, `cpus`, `budget`, `start`, `chains`, `raises`, `owns`, `locks`
  (`<hold>` or `unknown`, `x <n>` holds per step, `open` when nobody was declared for it) and
  the reactions that are not the default. Version 1 (`rate`, `realtime: true`, `on`,
  `at_most`, `shares`, `holds`) is still read; `realtime: true` reads as `Try`, the weaker.
- `crom check` keeps the contract of each cycle (`check::Cycle`), with the machine and the
  process of its identity set by the collector as fields. Its timing analysis gives a
  `Property` per subject (`timing::analyse`) with its `Verdict`; a finding demanded by a
  contract's rigor (`Finding::demanded`) stops `crom deploy` even in a system that declares no
  rigor itself. A cost that was only measured (`--live`) never proves a response.
- The seal (version 2) carries each cycle's contract and each input's `max_age`; when a cycle
  starts, the core compares its contract (without the guarded states, which the description
  gathers; without its rates when they are asked, D-147) and the freshness of its inputs with
  the seal: a difference is `Error::Closed`, saying what runs and what was checked. A seal of
  version 1 says nothing of contracts.
- The stuck watch is armed when the cycle starts, before its inputs are taken (the watch
  itself is D-168's). The wait of a cycle on a simulated clock uses the one conversion of the
  clock (`ClockState::until`, I15).
- Holds per step are carried (`Lock::per_step`) but nothing declares them yet: no API gives
  them, so they read as unknown and the blocking formula does not use them.
- **No invented deadline.** The deadline of a contract is the one declared, its period, or its
  least gap (`at_most`); a step woken by data or requests with neither has none
  (`ExecutionContract::deadline` is `None`, the description writes no `deadline:`), never the
  look of its cycles (100 ms). Its response is `UNKNOWN`, saying what is missing ("neither
  at_most nor a deadline"), and a chain through it is `UNKNOWN` ("not known: ... has no
  deadline"), never a bound with the look in it. The runtime still watches such a step against
  how often it looks (`Cycle::watched_deadline`), and its priority comes from it: neither is a
  promise. A version 1 description without a deadline nor a rate has none either.
- **`schedule: activation` with `at_most`.** The system file says how often at most an activity
  it activates on data may run (`{ on: <topic>, at_most: <hz> }`, read with the one conversion
  of rates, `contract::gap_of_hz`); the core keeps that gap at runtime (8.10), and the analysis
  takes it, with its clock, as its arrival (`timing::OnData`), and as its deadline when its code
  gives none. Tests: `an_activity_activated_by_data_with_at_most_in_the_file_is_analysed`,
  `a_sporadic_step_with_neither_at_most_nor_a_deadline_is_unknown_and_says_why`,
  `an_activity_on_data_keeps_the_least_gap_of_the_file` (the core), and the file's mistakes in
  `the_file_says_orders_and_activations_and_its_mistakes`.

## 12. Names, namespaces and rewiring

A CROM component is a node of the ROS 2 graph, and its topics, services and actions are
named by the ROS rules. This chapter describes how names are resolved, how they are changed
from the command line, and how the connections of a running component are changed: from its
own code, from a command, from another program, and from another machine.

### 12.1 Full ROS naming (D-15)

CROM implements the ROS naming rules in full: fully qualified names, relative names (resolved
against the namespace of the node), private names (`~`, resolved against the node's own
name), namespaces, remapping rules, and the domain (`ROS_DOMAIN_ID`, or `domain:` in the
system file). Hidden names follow the ROS convention: a name with a component that starts
with `_` (`/_debug`) is declared, can be remapped and is checked, but is not listed by
default.

Resolution happens once, in the core, when a component is created and when each port is
connected. The rules live in one place, `crom_core::names` (re-exported as `crom::names`):
`split_fqn`, the parsing of activity names (`component:activity`), the classification of a
name (`NameKind`: topic, hidden, part of a service, part of an action, a standard ROS name),
and the list of services every node has (`NODE_SERVICES`). `crom check` and every tool use
the same functions, so the name `crom check` predicts for a port is the name it will have.

**Why.** A component must be placeable in a namespace, renamed and remapped exactly as a ROS
2 node is, or it cannot be dropped into an existing system or launched twice for two robots.
Using the same rules also means the ROS 2 tools show CROM components under the names users
expect.

**Rejected.** The first design resolved names only in `crom check`, before running, and kept
the run time free of naming rules. It did not survive the programmatic form: a program run by
hand with `--ros-args` must behave as its ROS equivalent would, with or without a check.

**Rules.**
- One implementation of naming, in `crom_core::names`. Splitting names by hand
  (`split_once(':')`, `rsplit_once('/')`) in a tool or a binding is a defect.
- Resolution matches ROS 2. A difference is a bug, not a design choice.
- Programs should use relative names, so that a namespace moves the whole component.

**Status.** Implemented.

### 12.2 Namespaces and node names from the command line (D-73)

- `--ros-args -r __ns:=/robot1` moves a component, and every relative name it uses, into a
  namespace.
- `--ros-args -r __node:=name` renames it.
- `<node>:__ns:=...` and `<node>:__node:=...` apply to one node of a process that has
  several.

Every language hands the command line to the core when the program starts (`crom::init(argc,
argv)` in C++); the core reads it once with `crom_core::ros_args`, the single reader of `--ros-args`, which
also yields the remap rules (section 12.3) and the parameters (`-p`, `--params-file`).

**Why.** Without this a system could not be launched in a namespace, which is the ordinary
way to run several robots or several instances. The syntax is the ROS 2 one so that launch
files and habits carry over.

**Rules.**
- One reader of `--ros-args` for the runtime and for `crom check`. A malformed `-r` or `-p`,
  or one without a value, is an error, as in rcl; the values of other options (`--log-level`,
  `-e`) are not mistaken for flags.
- A rule addressed to a node (`node:...`) matches the name given in code or the final name
  after `__node`.

**Status.** Implemented.

### 12.3 Remap rules at start-up (D-79)

`--ros-args -r from:=to` (also `--remap`, and `node:from:=to` for one node of a process)
points every topic, service or action the component calls `from` to `to`, before it
connects. Names on both sides are resolved as ROS 2 resolves them (relative, absolute, `~`),
and the first rule that matches wins.

A rule that cannot be read is `Error::Remap` and the component **is not created**.

A remap given at start-up, like one in the `run:` line of the system file, is part of what
the program declares: `--crom-describe` shows the final names, and `crom check` verifies the
system as remapped.

**Why.** Remap rules were once accepted and ignored. That was found by `crom check`, which
predicted one wiring while the program ran another. A rule that is silently dropped leaves a
robot wired differently from what its launch file says, which is worse than failing.

**Rules.**
- A remap rule is never ignored: it applies or the program stops with what is wrong in it.
- A remapping made at start-up lasts as long as the process; one made live (below) too. A
  restarted process follows its command line again.

**Status.** Implemented.

### 12.4 Remapping from the component's own code (D-36)

A port is a handle that attaches to slots by name and already knows how to re-attach: it
does so whenever a writer of its topic dies and another appears. Pointing it at another
topic therefore rebuilds nothing.

- **Inputs:** `input.remap("/scan_backup")` switches at once. `remap_when_ready(topic,
  timeout)` attaches to the new source, waits for a datum there, and only then releases the
  previous one, so the input is never left without a value. This is what switching to a
  backup sensor needs. (Ada: `Remap`, `Remap_When_Ready`; TypeScript:
  `input.remap('/other', 0.5)`.)
- **Outputs:** `output.remap("/other")` creates the writer under the new name and closes the
  old one, whose readers see that it has no writer. Since a topic may have several writers
  (D-38), the output simply joins the writers of the destination; whether that topic should
  have one writer is a matter for `crom check`.
- **Type-checked:** if the destination has another type the call fails and the port stays as
  it was.
- **The ROS graph follows:** the old announcements are withdrawn and the new ones published.

Uses: a backup sensor, alternating two algorithms, inserting a filter or a recorder into a
running chain, injecting recorded data.

**Why.** In systems where a subscription is bound to its name when it is created, rewiring
means destroying and recreating entities, with a gap. Here the mechanism already existed for
fault tolerance (a reader follows whichever writers its topic has), so remapping is the same
operation with a different name.

**Rules.**
- A remap that fails leaves the port exactly as it was.
- A remap never happens inside a step that did not ask for it (section 12.5).
- In a sealed system every remap is refused (`Error::Closed`).

**Status.** Implemented in every language.

### 12.5 Live remapping from outside: the control page (D-79)

A program other than the component, such as a command or a GUI that rewires a system while
it runs, can list the ports of every component and point them elsewhere. The component's
code needs nothing for it.

```
$ crom remap /fusion
/fusion (pid 4242)
  in  /scan                    sensor_msgs/msg/LaserScan
  out /fused                   sensor_msgs/msg/LaserScan
  client /get_map              nav_msgs/srv/GetMap
  action_server /navigate      nav2_msgs/action/NavigateToPose
$ crom remap /fusion /scan:=/scan_back --when-ready 2
/fusion: in  /scan → /scan_back (was /scan)
$ crom remap /fusion --reset
```

`crom remap` with no rules lists; with rules `<port>:=<topic>` it rewires; `--reset` takes
every port back to the name it was declared with. Options: `--when-ready S`, `--timeout S`,
`--machine M`. A port is named by the name it was declared with, wherever it points now.

**Mechanism.** Each component has a **control page** in shared memory
(`<shm>/control/`, `crom_shm::control`), created when the component is constructed (so it is
visible even with no ports). It holds:

- the list of ports, each with its kind, its declared name, its current name and its type;
- a mailbox for one request: a request number protected by a seqlock, the rules (port and
  target, as text in atomic words), and an answer per rule.

A requester writes the rules and raises the request number. Each port looks at the mailbox
when it is used, at the cost of one atomic load: inputs in `get`, `updated`, `wait`,
`drain`, `take`, `latest` and `view`; outputs in `set`. **In a component that runs a cycle,
the page is read only when the cycle begins (`begin_cycle`), never inside a step.** At the
beginning of a cycle the page is read once per thread, with the request number frozen and
without allocating, so rules for several ports of one component always land in the same
cycle.

The requester's side (`crom::remote`) does the following:

1. Checks before asking: the component exists, each port exists, and the destination's type,
   as far as the registries of the domain show it, matches.
2. Posts the request and waits for each rule's answer, up to the timeout.
3. **All or nothing:** if any rule fails or is not answered in time, it undoes the ones that
   were done and reports the reason for each rule.
4. An abandoned request is withdrawn, and a port that picks it up late undoes what it did.
5. `--when-ready` does not block the component: the port waits for data at the destination
   across its own accesses, and switches when it is there or gives up at the limit.

A ROS 2 node cannot be rewired while it runs; the command says so.

**Why.** The request is served by the component's own threads at the moment they touch the
port, so no thread of another process ever changes what a step sees, and no helper thread is
needed inside the component. Reading the page at the start of the cycle makes a remap one
more thing that changes between cycles, like inputs and parameters: a step runs with one
consistent wiring. The cost for a component nobody rewires is one atomic load per access or
per cycle.

**Rejected.** A daemon that rewires components (the local data path must not depend on
`cromd`). A dedicated thread per component that listens for requests (extra threads, and a
change that could land in the middle of a step). Applying each rule when its port happens to
be used in a cycle (two ports of one request could change in different cycles; a
deterministic test fails without the frozen request number).

**Rules.**
- A remap is applied between cycles, never inside a step.
- Several rules of one request are applied in the same cycle, or not at all.
- No allocation and no system call on the port's side when there is no request.
- The control page is a format of the store: a change to it raises its version and is
  recorded in `docs/formats.md`.
- What the library serves on behalf of a component (its parameter and lifecycle services) is
  not a port and is not remappable.

**Status.** Implemented.

### 12.6 A multi-port remap is whole or nothing, also when answering (D-127)

The all-or-nothing rule needs every rule of a request to have exactly one outcome that both
parties agree on: either the port did it, or the requester gave up before the port did.

Each rule has **one fate**: a single word of the control page (`R_FATE`) that holds the
request number and a state: waiting, answered (with its result code), or abandoned. It is
decided exactly once, by compare-and-swap. The port moves it from "waiting" to "answered";
the requester, on giving up, moves it from "waiting" to "abandoned". Whoever wins the swap
decides, and both know the result: the port undoes its change only if it lost, and the
requester counts exactly the rules the port won. When a request is posted, each rule is set
to "waiting" with that request's number, so an answer to an earlier request cannot land on a
later one. The result code lives in the same word, so a late answer cannot overwrite it.
Only the human-readable message could be mixed in a microsecond race, and it is only text.

**Why.** The earlier protocol stored the answer and then re-read the request number to learn
whether the requester had given up. As soon as the last port answered, the requester could
see all answers and post its next request; a port that then re-read the number saw a
different one, concluded that the requester had given up, and undid its change while another
port of the same request kept its own. A step could see one port moved and the other not.
The same window existed when giving up. Under load the effect was large: with all processors
busy, hundreds to over a thousand of 4000 answers were undone; with the fate word, none.

**Rules.**
- **An outcome that two parties must agree on is decided by a single atomic transition on
  one word, never by "write, then check again".** This applies to any future
  request-and-answer protocol in shared memory, not only to remapping.
- The stress test for such a protocol runs thousands of consecutive requests with threads
  occupying every processor, so that either party can lose the CPU at any point, and
  includes answering and giving up at the same instant with a single outcome.

**Status.** Implemented (control page version 2, store format 3).

### 12.7 Hot remapping of services and actions (D-83)

The control page stores the **kind** of each port (`PortKind`): `in`, `out`, `server`,
`client`, `action_server`, `action_client`. A kind a reader does not know is not shown.

A service or an action is **one port**, with its name and its type (`pkg/srv/X`,
`pkg/action/X`), and it moves as a whole (`Movable` in the core): its hidden topics (the
requests and responses of a service; the three services and the feedback and status topics
of an action) and its announcement in the graph, all or nothing, with rollback if one piece
fails. It is never half at one name and half at another.

It is applied when the port is next used, or at the start of the cycle if the port was given
to `run`.

Semantics of a move:

- A **server** that moves discards what had been requested under the new name before it
  arrived (as a new server would) and does not answer what it had taken and not yet
  answered.
- A **client** that moves does not receive what the previous server still owed it. A goal it
  was following ends with the event `Lost` (`Error::Unanswered`, "the client was pointed
  elsewhere before the goal ended"), so the client does not stay busy for ever.
- `crom remap` checks the type of the destination (for an action, through its `send_goal`
  service).

**Why.** A GUI that rewires a system needs to move a client from one server to another as
easily as a subscription. Treating the service as one port keeps the user's model simple
(one name, one type) and makes the internal topics an implementation detail that cannot be
left inconsistent.

**Rejected.** Exposing the hidden topics as separate remappable ports. Keeping a moved
client attached to the old server until its pending answers arrive (it would have two
servers at once and an unbounded wait).

**Rules.**
- A composite port moves atomically or not at all.
- A request or goal that is cut by a move ends with an explicit error; nothing waits for
  ever.
- A new kind of port gets a `PortKind`, a type string, and an entry in the verification
  matrix (section 12.11).

**Status.** Implemented.

### 12.8 Rewiring components of other machines (D-81)

The same `crom remap` and the same `crom::remote` API reach components on other machines of
the domain. A component is looked up on this machine first. `machine:/node`, or
`--machine M`, names one on another machine; a name that exists on several other machines
must be qualified. The listing shows where each component is (`/listener on robot-b`).

Path of a request:

1. The program writes it in its local daemon's mailbox in shared memory
   (`crom_shm::mailbox`, file `.cromd.mailbox`): one requester at a time, the request number
   marked "writing" while it is written, and a dead requester does not block it.
2. The local `cromd` asks every other `cromd` of the domain, each by its exact key
   (`@crom/<domain>/ports/<session>`; the sessions come from the daemons' presence tokens
   `@crom/<domain>/<session>/<host>`).
3. It sends the request to the component's daemon at
   `@crom_rewire/<domain>/<session>/<node>`.
4. That daemon performs it locally (`remap_here`), in a thread of its own, never in a Zenoh
   thread, through the control page as in section 12.5: all or nothing, between cycles.

The text exchanged between daemons is defined in `crom::remote::wire` and carries a version.

**Access control.** With security on, `rewire:` under `access:` in the system file lists,
per named machine, the component patterns it may rewire; it becomes Zenoh ACL rules on
`@crom_rewire/*/*/<node>`. Each daemon answers for its own components. Machines that are not
named may do everything (D-77). A `**` rule does not cover keys that start with `@`, so the
rewire keys are always listed explicitly.

**Why.** An operator's laptop must be able to rewire a robot with the same command and the
same guarantees as locally. Routing through the daemons keeps components off the network
(only `cromd` has a network session, D-44) and reuses the local mechanism unchanged on the
far side, so the all-or-nothing and between-cycles guarantees do not depend on the network.

**Rules.**
- **A query with a wildcard does not reach the queryables of other peers; a query with an
  exact key does.** Requests between daemons are therefore one exact-key query per session.
  Any new daemon-to-daemon request follows this pattern.
- The remote operation is the local operation executed by the remote daemon; there is no
  second implementation of remapping for the network.
- Daemon work for a request runs in the daemon's own thread, with a time limit; a machine
  that does not answer is reported, not waited for.

**Status.** Implemented.

### 12.9 The remapping API in each language (D-79, D-88)

Remapping from outside is offered as an API so that a program, typically a GUI or a
supervisor, can do what `crom remap` does. The logic is in the Rust core (`crom::remote`);
every language adapts it.

| Language | List | Rewire | Reset |
|---|---|---|---|
| Rust | `remote::ports(&domain)` | `remote::remap(&domain, node, &[(port, topic)], when_ready, timeout)` | `remote::reset(&domain, node, timeout)` |
| C | `crom_remote_ports` | `crom_remote_remap` | `crom_remote_reset` |
| C++ | `crom::remote::ports()` | `crom::remote::remap(node, {{port, topic}}, when_ready, timeout)` | `crom::remote::reset(node)` |
| Python | `crom.remote.ports()` | `crom.remote.remap(node, rules, when_ready=None, timeout=5.0)` | `crom.remote.reset(node, timeout=5.0)` |
| Ada | `Crom.Remote.Ports` | `Crom.Remote.Remap (Node, Port, Topic)`, or with a list of `To_Rule` | `Crom.Remote.Reset (Node)` |
| TypeScript | `remote.ports()` | `remote.remap('/listener', { '/chatter': '/chatter2' })` | `remote.reset('/listener')` |

`ports` returns, per component, its machine, its process and its ports with kind, declared
name, current name and type. `remap` returns what changed (port, new name, previous name) or
fails with the reason for each rule. `when_ready` applies to inputs. A node on another
machine is named `machine:/node`.

Through the C interface the answers are **structures**, not text: `crom_remote_component_t`,
`crom_remote_port_t` and `crom_remote_change_t`, owned by a `crom_remote_t` answer released
with `crom_remote_free`; rules go in as `crom_remote_rule_t` pairs. The core judges names
and waits: a negative wait is an error in every language.

**Why.** The first C interface returned tab-separated text that each language split by
itself, and rules were strings `a:=b` joined by spaces. The languages had already diverged
(one capped waits at a day, another turned a negative wait into zero, a third rejected it).
Structured answers and validation in the core remove every place where a binding could
decide.

**Rules.**
- A binding converts types and errors; it does not parse, validate, retry or time anything
  (D-88). A binding that needs logic means the core is missing a function.
- Every operation of `crom remap` is available in the API, and the command is built on the
  API.
- All calls of this API wait; none may be called from inside a step.

**Status.** Implemented in the six languages.

### 12.10 Declared remap alternatives for critical components (D-37, D-119)

The first design distinguished two regimes. In normal components remapping is free and
verified at the moment it is asked. In critical components an arbitrary remap would bypass
the verification made before running, so it would be accepted only among **alternatives
declared in advance**, which `crom check` verifies as it verifies the main wiring (type,
freshness that can be met, chain bounds), and a request for an undeclared destination would
be an error that changes nothing.

This has not been built, by decision: hot remapping from the command and from code covers
the present needs, and the priority was to verify that it works well (section 12.11). The
design is kept for whoever takes it up:

- **What "critical" means.** There is no per-component criticality mark. What already means
  "verified and nothing else" is the closed system (D-48). So: critical = sealed. Outside a
  sealed system remapping stays free.
- **Where alternatives are declared.** In the system file, next to `multi` and `external`,
  per component and port by declared name:
  `alternatives: { /controller: { /scan: [/scan_backup] } }`. A port may be an input or an
  output and may have several targets.
- **`crom check`.** For each alternative: a writer exists (or it is `external`), the type
  and hash match, freshness can be met with its producer, and the chains through the port
  stay within their bound with the alternative producer. Otherwise an error.
- **Seal.** `crom check --seal` writes the alternatives into the seal; they enter the
  fingerprint.
- **Run time.** `sealed::check_remap` lets through a remap `(component, port, target)` that
  is in the seal; anything else remains `Error::Closed` with its reason. `crom remap` and the
  API do not change.
- **Tests foreseen.** The check (another type, no writer, impossible freshness, a chain out
  of bound); the seal with and without alternatives (different fingerprints); a remap allowed
  and one denied in a sealed domain; an example in every language.

**Rules.**
- Until this exists, the invariant is simple and must hold: **in a sealed system every remap
  is refused.**
- A future implementation starts from this design: alternatives are declared in the system
  file, verified by `crom check`, carried by the seal, and enforced by the core. A
  per-component criticality flag, or a run-time-only allow-list, would contradict D-48.

**Status.** Discarded for now; the design is kept. Not part of the work planned for 1.0.

### 12.11 The verification matrix of hot remapping

Hot remapping touches every kind of port, every language and both sides of the ROS 2
boundary, and a defect in it leaves a running robot wired wrongly. It is therefore verified
as a matrix, and a change to remapping, to ports or to the control page must keep every cell
covered and add the cells it creates.

| Dimension | Cases that must be tested |
|---|---|
| Who asks | The component's own code (`remap`, `remap_when_ready`); the command `crom remap`; the API `crom::remote` from another program |
| Language of the component being rewired | Rust, C, C++, Python, Ada, TypeScript |
| Kind of port | Input, output, service server, service client, action server, action client |
| State of the system | Running, with data flowing; a port rewired from outside while its component publishes or serves; `--reset` back to the declared names |
| Other side of the topic | CROM components, and `rclcpp` nodes on the other side of the gateway (a talker and a listener in each language, one writer at a time) |
| Atomicity | Several rules in one request land in one cycle; a failing rule undoes the others; an abandoned request is undone by a port that picks it up late; answer and give-up at the same instant have one outcome (D-127) |
| Where it applies | Ports of the main cycle and ports owned by an activity; never inside a step |
| Machine | The same machine; another machine through the daemons; with TLS and `access: rewire` allowing and denying |
| Refusals | Another type; a port the component does not have; a port not used within the timeout; a ROS 2 node; a sealed system |

The `switchboard` example exists in every language and exercises an input and a service
server; it is part of the tests that run all languages against each other.

**Rules.**
- A new kind of port, a new language binding or a new way to ask for a remap is not done
  until its row and column of the matrix are tested.
- Tests of atomicity are deterministic where possible (a frozen request number makes the
  "same cycle" property testable without timing) and are shown to fail when the mechanism
  they guard is removed.
- A remap is tested with the system running and data flowing, not only on idle ports.

**Status.** Implemented and verified across the matrix.
## 13. Working with ROS 2

CROM components are ordinary nodes of the ROS 2 graph. A system is normally mixed: some
processes are CROM components, others are ROS 2 nodes (drivers, RViz, a planner, a simulator),
and they exchange topics, services, actions, parameters, TF and time. This chapter describes
how that works on the wire, what CROM takes from ROS 2 instead of building, and the rules that
keep the two sides working together.

### 13.1 Living together with ROS 2 is part of the product (Aud-38)

Working together with ROS 2 is a permanent feature of CROM and one of the reasons it exists.
It is not a stage on the way to something else. CROM contributes three things to a ROS 2
system (shared-memory communication on one machine, a deterministic execution model, and
verification of the system before it runs) plus thin language layers, managed deployment and
tools to see and operate the system. Everything else is used from ROS 2.

Two principles follow.

**Compatible on the wire, not through the API.** CROM speaks the protocol of `rmw_zenoh`
(D-13) and follows the ROS naming rules. It does not reimplement `rcl`, `rclcpp`, `rclpy` or
`rmw`, and it does not depend on them. A CROM component and a ROS 2 node meet on the network,
with the same keys, the same message encoding and the same type identity.

**An own piece is justified by what it contributes.** Before building something that ROS 2
already has, ask what the user gains from a CROM version. If the answer is not one of the
things CROM contributes (determinism, local cost, verification, a thin language layer,
deployment, visibility), the piece is taken from ROS 2 (see 13.18).

**Why.** Porting a large ROS 2 application to another API is a rewrite, and a robot depends on
a wide set of existing packages. A runtime that is useful only when everything has been ported
is useful to nobody. With coexistence, a user moves one control loop to CROM and keeps the rest
of the robot as it is, and CROM's tools are useful from the first day because they show the
ROS 2 nodes too.

**Rules.**
- Doing coexistence well (distributions, QoS, DDS hardware) has priority over adding CROM
  versions of features that ROS 2 already provides.
- Every feature is reviewed against two questions: is the simple case still as short as it
  was, and is there anything a ROS 2 user can do that a CROM user cannot? For the second
  question, "yes, and the user does it with ROS 2 next to CROM" is a valid answer (Aud-38;
  principle 7 in section 3.1 is worded that way).
- Public text describes CROM as a contribution to the ROS ecosystem. It never presents CROM as
  taking the place of ROS 2.
- A CROM-only slot is never hidden from the ROS graph (D-14).

**Status.** Standing rule.

### 13.2 The `rmw_zenoh` wire protocol (D-13)

CROM speaks the wire protocol of `rmw_zenoh`, the Zenoh-based ROS 2 middleware. The format was
obtained by observing a real ROS 2 Rolling node and reproducing it from a program that contains
no ROS code. The observation tools live in `tools/interop`, and a capture is kept as a
reference.

**Data key.** A topic is published on the Zenoh key

```
<domain>/<topic without leading slash>/<pkg>::msg::dds_::<Type>_/<RIHS01 hash>
```

for example `0/chatter/example_interfaces::msg::dds_::String_/RIHS01_5509…b06b`. The domain is
`ROS_DOMAIN_ID`; the hash is the ROS 2 type hash, which CROM computes itself and which must be
bit-identical to the one ROS 2 computes.

**Payload.** CDR, with the 4-byte header `00 01 00 00` (little-endian). The store already
holds messages as CDR bytes with their type hash, so crossing to ROS 2 forwards bytes; it does
not convert them.

**Attachment.** Every sample carries a 33-byte attachment: a sequence number (`int64`), a
timestamp in nanoseconds (`int64`), and the 16-byte GID of the publisher preceded by its length
(`0x10`).

**Graph.** Every entity announces itself with a Zenoh *liveliness token* (a key that exists
while its owner is alive and that other sessions can list and watch):

```
@ros2_lv/<domain>/<Zenoh session id>/<node id>/<entity id>/<class>/<enclave>/<namespace>/<node>[/<topic>/<type>/<hash>/<QoS>]
```

The class is `NN` (node), `MP` (publisher), `MS` (subscriber), `SS` (service server) or `SC`
(service client). Slashes inside names are written as `%`. The QoS is encoded as text (see
13.9).

**Types with a byte buffer.** A topic whose type contains, directly or nested, an unbounded
`uint8[]` (`Image`, `PointCloud2`, `CompressedImage`, `UInt8MultiArray` and similar) travels on
a channel per memory *backend*: the data key carries the suffix `/_buf_cpu`, the publisher and
subscriber tokens add `/backends:cpu:`, and a ROS 2 publisher does not send until it sees a
subscriber with that backend. `byte[]`, `int8[]`, bounded sequences and services do not carry
the suffix. This rule was deduced from captures of ten types, not read in a specification; a
test checks it against every captured token.

**Services.** A service is a Zenoh *queryable* (an entity that answers queries) on the key
`<domain>/<name>/<dds type>/<hash>`. The reply carries the same 33-byte attachment, with the
sequence number and GID of the asker.

**Standard endpoints.** `/rosout`, `/parameter_events`, the parameter and lifecycle services,
`/tf`, `/tf_static` and `/clock` use the same names and types as in ROS 2.

**Why.** Speaking the protocol of an existing ROS 2 middleware makes every CROM component
visible to every ROS 2 tool with no bridge process to configure and no translation of names or
types.

**Rejected.** Speaking DDS directly: it would bring a DDS stack into CROM for no gain in what
CROM contributes. ROS 2 systems on a DDS middleware are reached through `rmw_zenoh` on the
ROS 2 side or through `crom_dds_bridge` (D-94).

**Rules.**
- The format is not a stable specification. The captures are automatic tests against real
  ROS 2 nodes, repeated for every supported distribution. A change to the protocol code must
  keep them passing.
- Do not "improve" the format. CROM reproduces what `rmw_zenoh` does, including details that
  look arbitrary.
- Test interoperability with a spread of types, not only strings. The byte-buffer rule was
  missed by the first captures (made with strings) and was found when the measurement bench
  delivered nothing for `Image`.
- Any change to the IDL code must keep the type hashes identical to those of ROS 2.

**Status.** Implemented for topics, services, actions and the graph. Backends other than `cpu`
have not been observed.

### 13.3 The protocol layer is CROM's own implementation (D-20)

The code that builds keys, tokens, attachments and QoS text is written in CROM
(`crom-zenoh/src/protocol.rs`). It uses Zenoh through its C library (`zenoh-c`), enclosed in
one module (`crom-zenoh/src/session.rs`) with safe types.

Interoperability is tested against two peers: `rmw_zenoh_cpp`, with real ROS 2 nodes and the
`ros2` command line tools, and Hiroz, an independent Rust implementation of the same protocol
whose code and documentation of the key formats also serve as reading reference.

**Why.** The protocol layer is small, and owning it keeps the gateway's behaviour (what is
announced, when data is sent, how memory is lent) under CROM's control. It also keeps the
dependency tree small: the workspace must build without network access from vendored sources.

**Rejected.** Depending on another project's protocol library. It would tie CROM's release
cycle and its dependency tree to that project, for a layer that fits in one file.

**Rules.**
- No dependency on ROS 2 client libraries in the core. The packages that test against ROS 2
  declare the ROS 2 packages they use (`rmw_zenoh_cpp`, `demo_nodes_cpp`, `ros2cli` and
  others) as test dependencies only.
- `unsafe` code for Zenoh stays in the session module, and each new site is counted and agreed
  beforehand (see D-89).

**Status.** Implemented.

### 13.4 Zenoh only in the gateway, one session per machine (D-2)

Component processes never open a Zenoh session. On each machine one process does: `cromd`, the
daemon that acts as *gateway*, the boundary between the shared-memory domain and the network.
There is one `cromd` per domain and machine, guaranteed by a lock.

Components do not depend on it for local work. Without `cromd`, the components of one machine
exchange topics, serve services and actions, share TF and parameters, and are recorded and
replayed. `cromd` is needed only to reach ROS 2 nodes and other machines, and to clean up
after a process that died. The first component of a domain starts it (`CROM_AUTOSTART=0` turns
that off), commands that look outside start it too, and it exits when the domain has been
unused for a while.

**Why.**
- Less discovery traffic: one session announces a whole machine.
- Zenoh's asynchronous runtime never enters a real-time thread, because it never enters a
  component process.
- One place decides what leaves and enters the machine. Security (certificates, access rules,
  topics that stay local) and per-hop integrity are applied there, and components hold no
  credentials and open no sockets.

**Rejected.** A component publishing directly on Zenoh when it has outside subscribers. It was
considered as a way to reduce the cost of the gateway and rejected (D-115): it breaks "only
`cromd` touches the network" and puts the Zenoh stack in every real-time process. The gateway
was made cheap instead.

**Rules.**
- Only `cromd` touches the network. No component, binding or tool opens a socket for data.
- No feature may make a local function (topics, services, actions, TF, parameters, lifecycle,
  time, recording) require `cromd`.
- `cromd` is not on the path of local data. Two components on one machine communicate through
  shared memory whether or not it is running.

**Status.** Implemented.

### 13.5 Always visible, lazy on the data (D-14)

Two things are kept apart.

**The graph is always announced.** Every component is a ROS 2 node and every topic it writes
or reads is announced with its publisher and subscriber tokens, including topics that only
connect two CROM components through shared memory. `ros2 node list`, `ros2 node info`,
`ros2 topic list` and `ros2 topic info -v` show the complete system, with names, types, type
hashes and QoS.

**Data crosses only if somebody asks.** `ros2 topic echo /scan` creates a subscriber outside.
`cromd` sees its liveliness token, starts publishing that topic on Zenoh, and stops when the
subscriber disappears. In the other direction, `cromd` subscribes outside only to what some
local component reads.

`cromd` reacts to a change in the graph at once: each token that appears or disappears wakes
its control loop (2 ms later, to gather bursts), so a new ROS 2 subscriber receives data from
the first message published after it arrived.

**Why.** Debugging and monitoring with the ROS 2 tools work with no configuration. When nobody
outside listens, the cost of being in the ROS 2 graph is only that of announcing it. This is
one case of a general rule: CROM's own machinery must not load the robot's CPU or network, so
nothing travels if nobody asks.

**Rules.**
- Never hide a CROM-only topic from the ROS graph. The exceptions are the hidden topics that
  carry services and actions (D-52), which are announced as the services they are, and the
  component of a process that has no explicit component (D-124).
- Never send data outside without a consumer outside.
- A topic that does not cross because of a policy (`Options::local()`, the `export`/`import`
  lists, access rules) is said to be held back by `crom why` and `crom graph`. It does not
  silently disappear.

**Status.** Implemented.

### 13.6 The gateway inside `cromd`: what crosses, and in which direction

The gateway is the part of `cromd` (`cromd/src/gateway.rs`, `services.rs`, `slot.rs`) that
moves data between the store and Zenoh.

| What | Outwards (CROM to ROS 2 and other machines) | Inwards |
|---|---|---|
| Graph | A node token per component, publisher/subscriber/server/client tokens per port. Withdrawn when the process ends or dies. | Outside nodes and their endpoints are kept by `cromd` and written to the domain's `.graph` file, where `crom graph`, `crom node list` and the others read them. |
| Topics | A *forwarder* per local writer with an outside subscriber. It reads the slot as one more reader and publishes on the data key. With history (D-51) it forwards every message, not only the latest. | For each topic a local component reads and somebody outside publishes, `cromd` writes into an inbound slot whose writer is named `#gw`. Local readers treat it as one more writer of the topic. The inbound slot keeps history (as much as readers ask for, up to 8 MiB) so that `drain` loses no ROS 2 message between two reads. |
| Latched data | A late ROS 2 subscriber of a `transient_local` topic receives what the writer keeps. | A local reader that asks for `transient_local` receives what was published outside before it arrived: `cromd` makes the query `<key>/@adv/**?_max=N` of Zenoh's advanced subscribers, once per outside publisher with memory, without duplicating samples. This is how a `/tf_static` published once by `robot_state_publisher` reaches a component that starts later. |
| Services and actions | A queryable per locally served service; each query becomes a local request (13.8). | A local client with no local server and a server outside is bridged to it (13.8). |
| Time | `/clock` is published when a recording is replayed with `--clock`. | While somebody outside publishes `/clock`, `cromd` makes the domain clock follow it (see D-72). |
| Clock of each outside publisher | not applicable | Samples are stamped with this machine's time on arrival and header stamps are corrected when the sender's clock is off (see D-28). |

A topic crosses in the direction that somebody needs: out when there is an outside subscriber,
in when there is a local reader. A local reader always sees local writers through shared
memory; it never receives a local writer's data a second time through the network.

**`cromd` is a Zenoh peer.** It joins as a *peer* of the ROS 2 nodes of its machine, not as a
*client* of the local router. In client mode all traffic between ROS 2 nodes and CROM
components passes through the router. Measured: 100 to 600 µs more at the median on small
messages, 0.7 to 1.2 ms more on a VGA image, twice the latency on an RGB-D cloud (4.5 to
9.2 ms), and the router going from 0 % to between 8 % and 26 % of a core. Client mode only wins
when one CROM writer feeds many ROS 2 subscribers. A `cromd` reaches the router of *another*
machine as a client (see D-95).

**Finding the router.** `CROM_ZENOH_ROUTER` if given; otherwise the local router if something
listens on port 7447; otherwise the last router that `crom deploy` noted for the domain. A
Zenoh session configuration file (`ZENOH_SESSION_CONFIG_URI`, the same variable `rmw_zenoh`
uses) is honoured, so `cromd` and the ROS 2 nodes share one security configuration (see D-77).

**Policies.** What may leave or enter is decided in one place, `crom_core::policy`:
`Options::local()` on a port, and the per-machine `network: {export, import}` lists (see
D-77). By default everything crosses, as between ROS 2 nodes.

**Cleaning up.** When a component dies, even with `kill -9`, `cromd` withdraws its tokens from
the ROS 2 graph and removes its files from the domain.

**Designed, not built.** The original design let the gateway reduce the rate per outside
subscriber for heavy data (RViz at 5 Hz should not force 30 point clouds per second onto the
network). No such option exists in the code. Since the gateway lends large buffers instead of
copying them (D-115), the need has not been shown by a measurement.

**Rules.**
- Only what somebody asks for crosses.
- A local server or writer is always preferred to an outside one of the same name.
- Every periodic job in `cromd` must be justified with its rate and its idle cost. Prefer an
  event (a futex word, a liveliness callback) to polling. Idle `cromd` was reduced from 0.58 %
  of a core and 538 wake-ups per second to 0.23 % and 65 by replacing a 2 ms poll of its
  mailbox with a futex bell.
- New wake-up words are placed in header bytes that used to be zero, so old and new programs
  interoperate without a format change, and the side that waits keeps a slow fallback look.

**Status.** Implemented, except the per-subscriber rate limit (not planned for 1.0).

### 13.7 Cost of the gateway (D-115, A-17, Aud-27, Aud-34)

**Goal.** Communication between a CROM component and a ROS 2 node is never worse than between
two ROS 2 nodes, at any message size and in either direction.

The first measurement showed the path through `cromd` 1.3 to 2 times slower than two ROS 2
nodes talking directly (recorded as open question A-17). Three changes resolved it:

1. `cromd` joins Zenoh as a peer, so there is no hop through the router (13.6).
2. Incoming data is written straight into shared memory, and `set()` encodes into the store,
   so the gateway never re-encodes.
3. **Lending to Zenoh.** For a large sample the forwarder does not copy. It takes the sample
   from the store pinned in place and hands Zenoh a foreign buffer with a deleter
   (`z_bytes_from_buf`). The forwarder does not take another sample from that writer until
   Zenoh says it has finished with the buffer.

Details of the loan:
- API: `crom_shm::Held` (a reader lends its pinned sample; `Error::Held`,
  `wait_given_back`), `Publisher::put_owned` over the shim function `crom_z_put_lent`. The
  deleter runs exactly once, also on failure. `Stats::lent_out` counts loans.
- Threshold: samples of 16 KiB or more are lent. Smaller samples, and messages taken from a
  history ring, are copied: below that size copying is cheaper than coordinating.
- Waiting for a buffer to come back is done in 50 ms slices that check the stop word, so the
  control thread never stalls.
- Limit: if a loan has not come back within 1 s when the reader closes, that one message may
  leave corrupted; a receiver that checks integrity (see D-110) rejects it.

**Measured.** Lending reduced median latency on large loads by 10 to 20 % (1 MiB at 100 Hz:
1.45 to 1.29 ms; a 64-beam lidar: 5.4 to 4.9 ms; a 1080p image: 7.3 to 5.9 ms) and reduced the
CPU of `cromd` in every case. Three rounds of the bench, joined (Aud-27), give CROM to ROS 2
against ROS 2 to ROS 2 (median of the p50 of three): with large messages (1 MiB and more,
images, clouds) 0.98 to 1.11, within the noise (in some rounds CROM is faster); with 64 KiB,
1.07 to 1.27, always slower (at 1000 Hz between 1.18 and 1.33): the hop through `cromd` costs
some 70 to 100 µs. The earlier "within 3 to 7 %" did not hold and is withdrawn. ROS 2 to CROM
is faster than ROS 2 to ROS 2. Between two CROM components a 9.8 MB cloud takes 1.1 ms. The
wake-up of the forwarder, which is what the hop costs with small messages, is reduced for
writers tied to a processor by D-134 (19.16); what the forwarder does per message, by D-131
(5.18).

**The bench.** `tools/bench/run_bench.py` runs loads from 64 B to a 9.8 MB RGB-D cloud in four
directions (CROM to CROM, CROM to ROS 2, ROS 2 to CROM, and ROS 2 to ROS 2 as reference), on
one machine and across two domains through a router, and reports latency p50/p99/p99.9, losses
and `cromd` CPU. Lessons that are now rules of the bench: it must be hermetic (its own
`CROM_SECURITY_DIR`, so that it does not pick up the machine's TLS settings); two full runs
differ by ±30 %, so a decision is taken with an alternating A/B comparison of several rounds;
and it runs release builds.

**A repeatable bench, kept, and a gate (Aud-25).** `run_bench.py --repeat N` (3 by default
for the full plan) runs the whole plan N times in a row, so the drift of the machine is
spread over every combination. It refuses to run unless the CPU governor is `performance`
(it never touches the system; `--any-governor` runs anyway and the report says so in its
first line). `report.py` gives per combination the median of the repetitions with its range
and the ratio to ROS 2 per repetition, and says "within noise" instead of a ratio when the
ranges overlap. Results are kept in `crom_bench/data/latency/<date>-<plan>/` (no machine
name), next to `data/wcet` (5.10). The CI gate (`crom_bench/tests/latency.rs`) runs CROM to
CROM through shared memory, without the daemon, for a few seconds at 1 KiB and 1000 Hz and with
a VGA image at 30 Hz, against `limits/latency_ci.csv` (limits for a shared machine and a debug
build: they catch a blocking call or an extra copy, not microseconds); it asks what a topic
promises: in order, never backwards, and at most 1 % lost. Comparisons with ROS 2 stay in the
bench, not in the CI (the noise of a shared machine).

**What a history lost is counted.** A large message lent to Zenoh is waited for before the
slot is read again, so a writer with a history can go further ahead than its history keeps.
The forwarder counts the gaps of sequence of a writer with history (`missed_out`) and says it
in the log of `cromd`; nothing is lost silently.

**Rejected.**
- Components publishing directly on Zenoh (13.4, 5.18).
- Zenoh shared memory between `cromd` and local ROS 2 nodes (`z_shm_provider`). It is an
  unstable API in `zenoh-c`, `rmw_zenoh` ships with it off, and after lending the measurement
  did not ask for it. Zenoh's SHM, if ever used, stays confined to the gateway; the store does
  not depend on it.

**Rules.**
- Each optimisation step is taken only if a measurement asks for it.
- A pinned buffer is never released before Zenoh says so; a test simulates a slow deleter, and
  the fallback to copying must keep working.
- No message is lost or repeated when draining a topic with history through the gateway.
- Idle `cromd` CPU must not grow with a change to the data path.

**Status.** Implemented. Aud-34, a measurement between two machines, was left out of 1.0:
the claim that crossing machines costs about what it costs between ROS 2 nodes rests on the
gateway being the same in both cases, not on a measurement.

### 13.8 Services through the gateway (D-52, D-100)

A CROM service is hidden topics: the requests, and a reply topic per client (D-52, D-171).
The gateway bridges it to a ROS 2 service in both
directions with one generic mechanism (`cromd/src/services.rs`). Because actions, parameters
and the lifecycle are built from services and topics, they need no bridge code of their own.

**Served here, asked from outside.** `cromd` declares a queryable on the service key. Each
query becomes a request made by `cromd` as one more local client (request slot
`<svc>/_crom_request#gw-<pid>-<n>`), answered by the local servers on the gateway's own reply
topic (`<svc>/_crom_reply/cgw_<pid>_<n>`); the reply answers the query with the attachment of
the asker. A query waits (parked, decision 3) until a server has opened that topic. The
service is announced with an `SS` token.

**Asked here, served outside.** If there are local clients, no local server, and a server
outside (an `SS` token with the same name and type), `cromd` opens the reply topic of each
local client (`<svc>/_crom_reply/c<client>`) once it reads that client's requests, which makes
the client's `server_ready` true, and turns each request into a Zenoh `get` whose answer goes
to the client that asked. The client is announced with an `SC` token.

**Decisions.**
1. A local server always wins over an outside one.
2. The bridge is opened before the service is announced and closed after the announcement is
   withdrawn, so a ROS 2 client that asks on seeing the token always finds the queryable.
3. A query that arrives when no server is alive (the gap between one server and the next) is
   *parked*: at most 64 queries, for 10 s, delivered to the server that arrives. Nobody could
   have taken it, so it is not duplicated.
4. A query waiting for a server that died is not retried: delivery is at most once, as in
   ROS 2. It is released when the bridge closes. At most 1024 queries are pending.
5. **A bridge lingers 2 s** (`LINGER`) after its last local server (served bridge) or its last
   local client (requested bridge).

**D-100: a requested bridge must not vanish between two clients.** The requested bridge used
to be removed at once with its last client. A client asks when it sees the writer of its reply
topic alive, and that answer is cached for 100 ms. So client 1 ends, client 2 sees the bridge and
writes its request, the control loop removes the bridge before noticing client 2, and the new
bridge reads "from now": the request is lost, although from the user's side the ROS 2 server
was there all along. The lifetime of a bridge is CROM's business and must not be noticeable.
The fix is one mechanism for both directions:

- The requested bridge stays `LINGER` after its last client, only while the outside server
  remains. If the server leaves, the bridge is removed at once and clients see it.
- When a bridge is removed the time is recorded. A new bridge for the same service created
  within the window in which a client could have believed there was a server (the 100 ms cache
  plus one scan period, taken as `LINGER`) reads its clients' slots from their first request.
- Outside that window the general rule holds: what was requested when nobody served is not
  served.
- When the set of clients of a bridge changes, the control loop bumps the slot counter
  (`Epoch::bump`) so that the first request of a new client is not left waiting for a timeout.

**Rejected.** Re-sending from the client. It would change the semantics of a call: a
non-idempotent service would run twice.

**Rules.**
- At most once. Never retry a request on the user's behalf.
- A request made when no server existed is not served later, except inside the two windows
  above, where the client had reason to believe there was a server.
- Hidden topics of services are never announced outside as topics.

**Status.** Implemented and verified with `demo_nodes_cpp` (client and server),
`ros2 service list|call`, `ros2 node info`, and between two `cromd` (two machines).

### 13.9 QoS (D-13, D-132, Aud-30)

ROS 2 quality-of-service settings describe a queue between publisher and subscriber. A CROM
topic has no queue: it holds the latest value, and an output may keep its last messages
(`history`) for readers that drain them. The mapping is therefore between what CROM does and
what it announces.

| Port option (`Options`) | Default | Meaning |
|---|---|---|
| `reliable` | true | Announced reliability: reliable or best effort. |
| `transient_local` | false | Announced durability. A reader that sets it receives what writers kept before it arrived, from CROM writers and from ROS 2 publishers alike. |
| `depth` | 10 | The history depth announced on the ROS graph. It is what ROS 2 nodes use for their own queues; it does not create a queue in CROM. |
| `history` | 0 | How many of its last messages an output really keeps (D-51). |

The default announced profile is the ROS 2 default: reliable, volatile, keep last 10. In the
token the QoS is text, `reliability:durability:history,depth:deadline:lifespan:liveliness`,
with empty fields for defaults (`::,7:,:,:,,` is reliable, volatile, depth 7). The parser
reads deadline, lifespan and liveliness lease from outside tokens.

**Deadline, lifespan and liveliness: as `rmw_zenoh` does (D-132, Aud-30).** In `rmw_zenoh`
there are no QoS incompatibilities (`rmw_qos_profile_check_compatible` always says yes, with a
warning only for a `transient_local` publisher and a `volatile` subscriber); deadline and
liveliness events are `UNSUPPORTED`, and lifespan is announced and not applied. Between two
ROS 2 nodes over Zenoh those three policies do nothing. CROM does the same in what ROS 2 sees,
applies what it has with its own mechanisms, and says what it does not apply:

1. *Outwards.* The `valid_for` of an output (5.16) travels in the endpoint record
   (`valid_for_ns=`, optional like `limit`) and the gateway announces it as the lifespan in
   the QoS of the token. The forwarder does not send a sample of the slot that has already
   expired (one comparison, and a clock read only when there is a `valid_for`: D-131). A
   history carries no write time and goes out as it is.
2. *Inwards.* A ROS 2 endpoint with a deadline, lifespan or liveliness other than the default,
   on a topic that CROM reads or writes on this machine, is said once per endpoint by
   `cromd`, with what CROM does instead: `max_age` at the reader, `valid_for` at the writer,
   the watcher of each writer (`has_writer` and the lifelines) for liveliness. They are not
   applied: there is no right way with several publishers of different lifespans feeding one
   slot, and ROS 2 over Zenoh does not apply them either.
3. *Incompatible:* none, as in `rmw_zenoh`. Through `crom_dds_bridge`, DDS matches DDS.

**Why.** Announcing the ROS 2 defaults makes every ROS 2 subscriber compatible without
configuration. Keeping `depth` and `history` separate avoids promising a queue that the
latest-value model does not have.

**Rules.**
- A QoS that CROM does not honour must not be announced as honoured.
- An incompatibility between endpoints must be visible in `crom why`; it must never be a
  silent absence of data.
- `qos_overrides.*` entries in ROS 2 parameter files are accepted and ignored without a
  warning (D-60).

**Rejected.** Applying a ROS 2 node's deadline or lifespan inside CROM (see 2 above).
Reporting incompatibilities that ROS 2 over Zenoh does not have.

**Status.** Implemented: reliability, durability and depth are announced and honoured;
deadline, lifespan and liveliness as D-132 says.

### 13.10 Target distributions: Rolling, Lyrical and Jazzy (D-24, Aud-29)

CROM was developed on one ROS 2 distribution, Rolling, and is now built and tested on the
active ones: **Rolling, Lyrical and Jazzy** (the LTS most robots run). The CI builds everything
with colcon in the `ros:<distribution>` image of each and runs the interoperability tests
against the `rmw_zenoh_cpp` of that image (`CROM_ROS` names the distribution of a job). The
message fixtures were made on Rolling and keep the hash of each type there; on another
distribution the tests check the types defined the same way (7.13). TypeScript runs on the
Node.js of each (18 on Jazzy). **Not Humble**: it has no type hashes, which the protocol of
`rmw_zenoh` uses to tell types apart, and its support ends in May 2027.

**Why.** The wire protocol is not a stable specification and has changed between
distributions. Following one format while the core matures keeps the protocol code single.
Each further distribution costs its own interoperability CI. Humble would cost the most,
because its key format carries no type hash.

**Rules.**
- A distribution is supported only when the capture-based tests run against its real nodes in
  CI.
- Differences between distributions live in the protocol layer (`crom-zenoh`), never in
  components or bindings.

**Status.** Implemented for Rolling, Lyrical and Jazzy. Humble: discarded, for the reason
above.

### 13.11 Logging and `/rosout` (D-51)

A component logs with a level (debug, info, warn, error, fatal).

| Language | API |
|---|---|
| Rust | `Logger`, obtained from the component |
| C++ | `component.info("v = %f", v)`, `warn`, `error`... (printf-style formatting) |
| Python | `component.info(...)` |
| Ada | `Crom.Log_Info` and siblings |
| C | `crom_log`, `crom_log_n` (text with a length) |

Every record goes to two places: the console, in the ROS 2 console format, and `/rosout` as
`rcl_interfaces/msg/Log` with the node name, where `rqt_console` and `ros2 topic echo /rosout`
see it. `/rosout` is an output with a history of 64 messages, so the gateway forwards every
record; the published text is limited to 1000 bytes. The console does not depend on the
gateway.

The minimum level comes from `CROM_LOG_LEVEL` (`debug`, `info`, `warn`, `error`, `fatal`;
default `info`) or from `set_level`. Repetition is limited by key and period with
`crom::Throttle` (`crom_throttle_*`), implemented in the core.

The rules about content live in the core (`Logger::log_bytes`): a NUL byte is shown as a
space, anything that is not UTF-8 as U+FFFD, on the console and on `/rosout` alike.

**Why.** A ROS 2 user already has tools to read `/rosout`. CROM does not need its own log
viewer.

**Rules.**
- Logging never fails the component, whatever is said and whatever the state of the gateway.
- Formatting idioms belong to each language. What is accepted, how it is truncated and how it
  is limited belong to the core (see D-88).

**Status.** Partly implemented. Missing: a real-time-safe path (the step writes only the
arguments into a lock-free buffer and a non-real-time thread composes the text; today logging
allocates), changing the level through the ROS 2 logging services, and sinks to a file and to
journald.

### 13.12 Time shared with ROS 2 (D-28, D-72)

Two decisions described elsewhere complete the picture of coexistence and are named here so
that a change to the gateway takes them into account.

- **`/clock` (see D-72).** While a ROS 2 node publishes `/clock` (a simulator,
  `ros2 bag play --clock`), `cromd` makes the domain clock follow it, with no configuration.
  CROM components and ROS 2 nodes with `use_sim_time` then share one time. The key
  `use_sim_time` in a parameter file is ignored by CROM: the clock belongs to the domain, not
  to a node.
- **Outside publishers with another clock (see D-28).** A ROS 2 node stamps its messages with
  the clock of its machine. The gateway estimates the offset of each outside clock, stamps
  what arrives with this machine's time, and shifts `std_msgs/Header` stamps when the offset
  is large and the headers follow the sender's clock. Headers in simulated time, from a
  recording, or equal to zero are never touched.

**Rules.**
- The gateway is the only place where a timestamp written by somebody else is modified.
- Relative time between messages of one source is preserved: one offset per clock, not per
  publisher.

**Status.** Implemented (details under D-28 and D-72).

### 13.13 Living with ROS 2 in the same program (D-93, D-124, A-22)

A C++ program can contain `rclcpp` nodes and CROM components together: a node that keeps its
ROS 2 interfaces and hands its control loop to CROM, or a CROM component that uses a ROS 2
library needing a node.

**The problem.** CROM's generated C++ types first had exactly the names and include paths of
the `rosidl` ones (`geometry_msgs::msg::Twist`, `"geometry_msgs/msg/twist.hpp"`). In one
translation unit that is a redefinition; across the files of one binary it is a silent
violation of the one-definition rule.

**The design.**

1. **CROM's C++ types live in `crom::`.** The type is `crom::geometry_msgs::msg::Twist` and
   the header is `#include "crom/geometry_msgs/msg/twist.hpp"`. The name after `crom::` is the
   ROS 2 one. Python, Rust, Ada and TypeScript already had their own namespaces. CROM keeps
   its own types because they are designed for real time: decoding into an existing value
   without allocating (see D-47) and views that lend memory.
2. **Generated conversions.** For every type the generator (`crom-idl/src/cpp.rs`) also emits
   `crom/ros/<pkg>/<kind>/<name>.hpp`, which includes both types and specialises
   `crom::ros_detail::Ros<T>` and `CromOf<R>`. `crom/ros_convert.hpp` gives `crom::to_ros` and
   `crom::from_ros`: a field-by-field copy, through nested messages, sequences and arrays.
   These headers are compiled only if a program includes them, so CROM does not depend on
   `rosidl`.
3. **`rosidl` types in typed ports (A-22).** `connect_in<T>` and `connect_out<T>` accept a
   `rosidl` type when its `crom/ros/...` header is included. A trait `detail::Wire<T>` maps it
   to the CROM type: the topic, its graph type and its type checks are the same for everybody.
   `In<T>` decodes the CROM type and converts with `to_ros`; `Out<T>::set` converts once with
   `from_ros` and encodes. A ROS 2 type without its header is refused at compile time with a
   message that says what to include. Example: `ros_types_cpp`.
4. **A bridge inside the process.** An `rclcpp` callback converts and leaves the datum in a
   `Shared` or a `Mailbox` (the in-process exchange objects of D-87), and a CROM activity
   takes it in its cycle. The `rclcpp` executor can itself be spun by an activity. Example
   `ros2_with_crom`: an `rclcpp` node, a 500 Hz real-time control activity, an activity that
   spins the executor and a 10 Hz report, joined by `Shared`.
5. **Scheduled loops without a component (see D-124).** An `rclcpp` program can create
   `crom::Activity` objects and call `crom::run` without ever creating a `crom::Component`.
   The activities belong to a hidden "component of the process" named after the program, which
   appears in `crom ps` but not in the ROS 2 graph, because the program already has its nodes.
   This is the gentlest way in: an existing node gains rate, deadline, reactions, real time
   and visibility, and keeps everything else.
6. **Signals (see D-129).** One party takes Ctrl-C. The program calls
   `rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None)` and
   uses `crom::init` and `crom::ok()`. CROM does not chain to a handler installed before it.

**Why.** Coexistence at the level of one process lets a team adopt CROM for the loop that
needs determinism without splitting a node in two or porting its ROS 2 interfaces.

**Rejected.**
- Keeping CROM's C++ types in the global ROS 2 namespaces with an `#error` when both are
  included. It made it impossible to combine the two in one binary.
- Serialising `rosidl` messages into the slot with the ROS 2 type support. It is faster for
  large messages but ties `crom_cpp` to `rosidl_typesupport_fastrtps_cpp`. The accepted cost
  is the field-by-field copy, the same a user converting by hand would pay.
- A layer with `rclcpp`-like class names over CROM (a `Node`, a `LifecycleNode`, log macros).
  It was started for the EasyNav port and deleted: CROM does not promise source compatibility
  with `rclcpp`.

**Rules.**
- No `rclcpp` call inside a real-time cycle. `rclcpp` allocates and locks.
- `crom_cpp` never depends on `rosidl` or on ROS 2 serialisation libraries. Conversion headers
  are opt-in.
- A conversion is a copy at the boundary; the store always holds the same CDR for a given
  type, whoever wrote it.
- Libraries whose headers include `rclcpp` or `tf2_ros` (`tf2_geometry_msgs`,
  `pcl_conversions`, `cv_bridge`) cannot be used on CROM types directly. `tf2` (the math) is
  independent and usable. A program needing them converts at the boundary.

**Status.** Partly implemented: types in `crom::`, conversions, `rosidl` types in ports, the
in-process bridge, activities without a component and signals are done. Planned for 1.0
(D-93 remaining parts): a `crom check` warning when a real-time cycle uses `rclcpp`, and an
`rclcpp_lifecycle` node that follows the lifecycle of a leader component (see D-68).

### 13.14 Pointer names as in `rclcpp` (D-69)

C++ classes of CROM carry the pointer aliases a ROS 2 programmer expects. `crom/macros.hpp`
provides `CROM_SMART_PTR_DEFINITIONS(Class)`, which defines `SharedPtr`, `ConstSharedPtr`,
`WeakPtr`, `ConstWeakPtr`, `UniquePtr`, `make_shared()` and `make_unique()`; its parts
(`CROM_SHARED_PTR_DEFINITIONS` and others); and `CROM_SMART_PTR_ALIASES_ONLY`.

`Component`, `Sequence`, `Rate`, `Throttle`, `Tf`, `TfBroadcaster` and the objects a component
hands out (`In`, `Out`, `Param`, `Server`, `Client`, `ActionServer`, `ActionClient`) carry
them. A class derived from `Component` puts the macro with its own name, as with
`rclcpp::Node`. Generated message types have `SharedPtr`, `ConstSharedPtr` and `UniquePtr`
too.

Two deliberate details: `make_shared` and `make_unique` exist only for the arguments of a
public constructor (through SFINAE), so misuse fails at the call and traits can ask whether a
construction is valid; and `Component` does not inherit from `enable_shared_from_this`,
because without callbacks nothing needs a pointer to itself.

**Why.** Code that stores handles in members reads the same as ROS 2 code, which lowers the
cost of writing a first component. It is a naming convention, not source compatibility.

**Status.** Implemented (C++).

### 13.15 Hardware that only speaks DDS: `crom_dds_bridge` (D-94, D-133, Aud-33)

Some hardware offers ROS 2 only over DDS and cannot be reconfigured: the iRobot Create 3 base
speaks Fast DDS or Cyclone DDS, and its firmware does not offer Zenoh.

`crom_dds_bridge` is an optional package in the CROM repository. It is one process containing
an `rclcpp` node on a DDS middleware and a CROM component.

- Messages pass as CDR bytes, with one copy and no per-type code. Types come from the DDS
  graph.
- Each DDS publisher becomes its own CROM writer, with its history and durability, so `/tf`
  and `/tf_static` cross without loss.
- Towards DDS there is one publisher per topic, created once a DDS subscriber states the type;
  topics to send are named with `--to-dds`.
- A topic goes in one direction only.
- Started with `rmw_zenoh` as its middleware, it refuses to run: there would be nothing to
  bridge.
- **Event driven.** DDS to CROM: the `rclcpp` executor spins and each subscription callback
  writes into CROM, with a 1 Hz timer to follow the graph. CROM to DDS: one thread per topic
  asleep in `GenericIn::wait`. The first version polled in a 200 Hz cycle and cost 0.9 % of a
  laptop core idle and about 3 % of a Raspberry Pi 4 core; the event-driven version costs
  about 0.1 % idle and adds no one-period latency.

**Generic ports.** The bridge needed ports that carry already-serialised messages of a type
known only by name. They are now part of the API in every language: `crom::GenericIn` and
`crom::GenericOut` (`connect_generic`, `connect_out_generic`) in C++ and Python,
`Crom.Generic_Topics` in Ada, `connect_bytes` and `connect_out_bytes` in Rust. They carry CDR
bytes with their header; bytes without a CDR header are rejected.

The `icreate3` and `turtlebot4` profiles of `crom deploy init` use the bridge, with
`irobot_create_msgs` in the environment.

**Why.** The control loop that drives such a base must not cross a wireless link to reach a
bridge on another computer, so the bridge runs on the robot's computer, next to the
components.

**Rejected.** `zenoh-bridge-ros2dds`. What it puts on Zenoh is not named as `rmw_zenoh` names
it (keys without domain or type, different presence tokens), so neither `cromd` nor
`rmw_zenoh` nodes would see it.

**Rules.**
- Nothing in CROM depends on `crom_dds_bridge`, and the core does not change for it. It is the
  only package of the repository that depends on `rclcpp` at run time.
- The bridge must not poll. Its idle cost is measured and stated.

**With DDS there are only topics (D-133, Aud-33).** Services and actions of a DDS base do not
cross the bridge. Making them cross needs `rclcpp::GenericService`, which Jazzy does not have
(Kilted and Rolling do), and the bridge is one for every distribution. For 1.0 it is said, not
done: `docs/deploy.md` says "Topics only", and so does the `usage` of the bridge.

**Status.** Implemented for topics. Services and actions (the base's dock and undock actions):
after 1.0, if a base asks for them, with `GenericClient`/`GenericService` where they exist.

### 13.16 Between CROM machines

Two CROM systems on different machines talk through their `cromd` with the same protocol they
use with ROS 2: CDR payloads, `rmw_zenoh` keys and tokens. A client on one machine asks a
server on another, a reader on one machine reads a writer on another, and each sees the other
side's components as nodes.

On top of that, each `cromd` announces itself with its machine name
(`@crom/<domain>/<session>/<machine>`), so a remote component is shown as `crom@<machine>`,
and the daemons answer queries about their own machine for `crom ps`, `crom top`,
`crom graph`, `crom why` and `crom trace --machine` (see D-95). For a ROS 2 node the machine
is unknown, because its announcement does not carry it.

Data between machines goes router to router; a peer does not bridge between peers.

**Why.** One path to test. Everything that makes CROM visible to ROS 2 also makes it work
between machines, and a ROS 2 node on a third machine sees both.

**Rejected.** A native format between gateways. It stays a possible later optimisation, only
if a measurement asks for it (the measurement between machines, Aud-34, was left out of
1.0).

**Rules.**
- No CROM-to-CROM data path that a ROS 2 node cannot also read.
- `@crom/...` keys carry management information only (presence, pictures, traces), on demand.

**Status.** Implemented.

### 13.17 Which ROS 2 tools work with CROM

With `cromd` running and `RMW_IMPLEMENTATION=rmw_zenoh_cpp` on the ROS 2 side, the following
work on CROM components as on any node. All are exercised by tests against real ROS 2
programs.

| ROS 2 tool | What it does on a CROM system | Decision |
|---|---|---|
| `ros2 node list|info` | lists components and their endpoints | D-13, D-14 |
| `ros2 topic list|info -v|echo|hz|pub` | reads and writes topics | D-13, D-14 |
| `ros2 service list|call` | calls services served by components | D-52 |
| `ros2 action info|send_goal --feedback` | drives action servers | D-55 |
| `ros2 param list|get|set|describe|dump` | parameters of a component | D-54 |
| `ros2 lifecycle nodes|get|list|set` | managed components | D-53 |
| `ros2 bag record|play|info` | records a CROM system; plays files recorded by `crom bag` | D-58 |
| `tf2_echo`, `static_transform_publisher`, `robot_state_publisher` | TF in both directions | D-57 |
| RViz2, `rqt_console`, Foxglove | visualisation, `/rosout`, the graph | D-14 |
| Gazebo through `ros_gz_bridge` | sensors, commands and `/clock` | D-72 |

`crom shell [machine]`, `crom env [machine]` and `crom run [machine] -- <command>` set the
environment (`ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, router, security configuration) that a
ROS 2 tool needs to see a deployed robot (see D-97).

Known limits: `ros2 action` does not show a local action *client* as such until it asks;
recordings compressed by `ros2 bag` are not read (the error says how to convert them); the
hidden component of a process (D-124) is not in the ROS 2 graph, so `ros2 lifecycle` does not
see it.

**Type description service (Aud-31).** ROS 2 nodes serve `~/get_type_description`, which lets
a tool obtain a message definition from the node that uses it. Every CROM component answers
it too, through `cromd` (7.14).

**Rules.**
- A feature that changes what CROM announces or sends is tested against the corresponding
  `ros2` tool, not only against another CROM program.
- CROM's own commands (`crom topic`, `crom param`, `crom bag`, `crom lifecycle`) are shaped
  like the `ros2` ones so that nothing new has to be learned, and they work without `cromd`
  for what is on the machine.

**Status.** Implemented.

### 13.18 What is taken from ROS 2 instead of being rebuilt

Whatever ROS 2 already provides and that does not touch what CROM contributes is used from
ROS 2.

| ROS 2 piece | How a CROM system uses it |
|---|---|
| `launch` | CROM programs are ordinary executables that accept `--ros-args`, `-r`, `-p` and `--params-file`, so launch files start them. `crom.system.yaml` is not a launcher: it is the declarative description that `crom check` and `crom deploy` analyse. |
| Composition | A ROS 2 composable-node container is a ROS 2 matter. CROM has its own way to put several components in one process (sequences and activities, D-87), because their scheduling is what CROM contributes. |
| `pluginlib` | Used as it is to load C++ plugins that receive a component handle. It depends on the ament index, not on `rclcpp`. |
| `message_filters` | Not rebuilt. The per-cycle snapshot of inputs with freshness contracts covers the common case of reading several inputs together; a program that needs exact time synchronisation uses the ROS 2 library on the ROS 2 side. |
| RViz, rqt, Foxglove | Used through the graph and the gateway. CROM writes no visualiser. |
| Nav2, MoveIt | Run as ROS 2 nodes next to CROM components and exchange topics, services, actions and TF with them. |
| `ros2 bag`, MCAP | The same file format (D-58). |
| `rmw_zenoh`, its router and its security configuration | The same router (`rmw_zenohd`) and the same configuration files and SROS2 enclaves (D-77). |
| `.msg`, `.srv`, `.action` | CROM generates its types from the files installed by the ROS 2 interface packages, binary packages included. |
| colcon, `package.xml`, rosdep, bloom | A CROM package is a normal ROS package. |

What CROM does write itself, and why: services, actions, parameters, lifecycle and TF *as seen
from inside a component* (chapter 14), because their ROS 2 forms are built on callbacks and
executors, and the execution model is exactly what CROM contributes; the recorder, because it
reads shared memory and takes part in the domain clock; and the `crom` command, because it
reads the store instead of joining the graph.

**The rule.** Before building something ROS 2 already has, ask what the user gains from a CROM
version. A CROM version must give a concrete answer in terms of determinism, local cost,
verification, language reach, deployment or visibility. "To be complete" is not an answer.

**Out of scope, without a date.** Reimplementations of `rcl`, `rclcpp`, `rclpy` or `rmw`, and
source compatibility with them.

**Status.** Standing rule.

### 13.19 ROS 2 nodes in the system view (Aud-36)

The system view (`crom graph`, `crom ps`, `crom top`, `crom why`, their `--json` answers, and
Crom Manager and the MCP tools built on them) includes ROS 2 nodes. They are shown
next to CROM components with their topics, services and actions, drawn with a different
border, with "zenoh" edges between a publisher and a subscriber of the same topic and type.
They cannot be rewired or managed as components can, and the view says so.

**Why.** The view is useful from the first day, when only part of the robot runs on CROM, and
its usefulness does not depend on how much has been moved.

**Rules.**
- Never filter ROS 2 nodes out of a view by default. `crom graph --here` is the explicit way
  to see only the local machine.
- The map leaves out, as ROS 2 does, a node whose name starts with `_` (the modes node
  `_crom_<machine>` of each daemon) unless every topic is asked for (`--all`); what it writes
  still counts as written, so its topics never show as "nobody writes".
- An operation that is not possible on a ROS 2 node (live remap, lifecycle of an unmanaged
  node) is refused with a reason.

What the view gives of them, as answers of the core (`crom::system`) that every command and
program reads:

- `node list`, `service list` and `action list` (with `--json`): every node, service, action
  and topic of the domain that `cromd` sees through Zenoh, of any machine of its network,
  whether it talks to CROM or not. Nodes carry their origin (`crom` or `ros2`) and machine
  (local, the machine of another daemon, or none for a ROS 2 node, which does not say where
  it runs); services and actions their types and origins; topics the origins of their ends.
- The map of `crom graph` (`crom::system::map`, 19.11) has the type of every end, ROS 2 ones
  included.
- `crom why` says when what comes from outside, read here, is more than 5 s old and no
  publisher of it is seen outside any more: its node left, or the link to it was lost (found
  on a robot, where `/scan` stopped for 13 minutes while `why` saw nothing wrong).

Authorisation per operation and the record of who did what, the other half of Aud-36, are
D-140 (21.11).

**Status.** Implemented.

### 13.20 What crosses machines is lost only where it is counted (D-175)

**Status.** Proposed (2026-12-25), for fmrico to review. Found by the stress bench's network
dimension (D-164, `two_machines`).

**The problem.** The gateway publishes on Zenoh with Zenoh's default congestion control, which
drops a message when the link is congested (`crom-zenoh/shim/crom_zenoh_shim.c`, the
publisher's options). A topic with history then loses messages between machines, and nothing in
CROM counts them: under netem (20 ± 5 ms, 0.3 % loss, link cuts) a full run lost 71 083
messages of topics with history around the cuts, none of them said anywhere. This breaks
D-171's rule 2, "a loss is never silent", for exactly the case where a loss is most likely.

**Decision (proposed).**
1. **Topics with history are published with congestion control `Block` by the gateway**;
   latest-only topics keep `Drop` (an older value is worth nothing once a newer one exists).
   This goes further than `rmw_zenoh`, which blocks only for `RELIABLE` + `KEEP_ALL` and drops
   for `KEEP_LAST` (the closest to a CROM topic with history): the reason is CROM's rule that a
   loss is never silent, which a drop inside Zenoh would break and a blocked gateway does not. Blocking only slows the
   gateway's forwarding thread: local writers never wait for it (their slots are shared memory),
   and when the gateway falls behind its own slot reader, what it misses is counted by the
   history reader that already counts losses (D-165, D-171).
2. **The receiving gateway counts gaps** in the per-writer sequence numbers that already travel
   with every message, and publishes them as losses of that writer: they reach `drain`,
   `SampleInfo`, the port counters, `crom ps` and the status page through the general part of
   D-171's rule 2, the same as a local loss.
3. **Queries** (services and actions across machines) that Zenoh loses are already ended by
   their timeouts; the gateway also counts them, so `crom ps` shows a service that loses
   requests on a link.
4. The bench's `two_machines` judges losses of topics with history: zero outside the cuts, and
   every one counted during them.

**Rejected.** Keeping `Drop` and only counting: a reliable topic would still lose messages that
blocking would have delivered once the link recovers. `Block` for every topic: latest-only
topics would queue values nobody needs.

**Open.** Whether a topic declared `local` or with `integrity` changes anything here (it does
not cross, or it crosses with its check); the bound of a blocked gateway on a link that never
recovers (it falls behind and counts, it never blocks a writer).

## 14. Services, actions, parameters, TF and recording

A topic that holds the latest value does not cover requests, long-running goals, configuration,
coordinate frames or recordings. Each has its own design. All of them share three properties:
they look to a ROS 2 node exactly like their ROS 2 counterparts, they work on one machine
without `cromd`, and nothing in them is a callback.

### 14.1 The common model: polled in the step, served between cycles

In CROM, user code runs in a *step*, the function executed once per cycle on a snapshot of the
inputs. Nothing from outside may interrupt it or change what it sees. Services, actions,
parameters, lifecycle requests and TF follow from that:

- What the **user** serves (a service, an action) is looked at by the step itself: the step
  asks "which requests have arrived?" and answers them. When a request is served is decided by
  the server's schedule.
- What the **library** serves on behalf of the component (the parameter services, the
  lifecycle services) is attended by the cycle *between* two steps: every 10 ms while the
  component works, and on each loop while it waits. Never inside a step.
- What is **read** (a parameter, a transform) is fixed for the duration of a step, like an
  input.

**Why.** A callback runs when a message arrives, on whichever thread the executor chooses, and
its timing depends on the other callbacks. A component whose every piece of code runs in its
step has one schedule, one deadline and a reproducible execution.

**Rules.**
- No new callback-based API. A feature that needs to deliver something to user code delivers
  it as data that the step reads.
- Everything is implemented once in the Rust core, at byte level, and exposed through the C
  ABI. Bindings adapt types and errors (see D-88).
- Each service, action, parameter or TF feature works without `cromd` on one machine, and is
  carried to ROS 2 by the generic bridge of services and topics (13.8), with no specific code
  in `cromd`.

**Status.** Implemented.

### 14.2 Services without callbacks (D-52)

**Model.** The server looks, in its step, at the requests that have arrived and answers them.
The client sends a request and collects the answer when it is there.

**How it is built.** A service is hidden topics with history (D-51): `<service>/_crom_request`,
with one writer per client, and a reply topic per client, `<service>/_crom_reply/<client>`,
named by the writer the client asks with and written by each server that sees that client
(D-171). Each message is prefixed with 8 bytes: the request number. A client reads only its
own reply topic; the server knows who asked by the writer the request came from. The endpoint
registry has roles for them (`Direction::ServiceServer` and `ServiceClient`), `crom service
list` shows services, and the hidden topics do not appear in topic listings and are not
announced outside as topics.

**Full API.**

| | Server | Client |
|---|---|---|
| Rust | `Server::serve(\|req\| resp)`; `take` / `reply` with a `Ticket` to answer in a later cycle | `call` (returns a request number), `take`, `server_ready`, `call_wait` |
| C | `crom_serve`, `crom_server_take`, `crom_server_reply`, `crom_ticket_t` | `crom_client_create`, `crom_client_ready`, `crom_client_call`, `crom_client_take`, `crom_client_call_wait` |
| C++ | `Server<S>` | `Client<S>`; the generator adds `Request` and `Response` to the service type |
| Python | `crom.service()`, `Server` | `Client` |
| Ada | `Crom.Services` | `Crom.Services` |
| TypeScript | available, same model | available, same model |

The simple forms that most programs use are in 14.4.

**Decisions.**
- A request made with no server is not attended. The client checks `server_ready`.
- A server does not execute what was requested before it started. A restarted server must not
  repeat actions.
- With two servers of one service, the client keeps one answer.
- A reply must not be lost if the server leaves before the client looks: `call` attaches to
  the servers present at that moment, which opened the client's reply topic before they can
  answer it.
- **A new reader starts from the last value.** It receives a writer's past history only if it
  asks for it (`transient_local`). What writers that appear later publish, it receives in
  full. This is a rule of the store that services made necessary.
- **Start-up order of a server.** It discards pending requests first and becomes visible
  afterwards. Opening a client's reply topic is what makes `server_ready` true for that
  client; the opposite order dropped a request made in the gap. A server opens the reply
  topic of a client when it first sees the client's request writer (when it looks: `take`,
  `serve`, `wait`, between cycles), so a client that comes later is ready once the server
  has looked (D-171).
- The history ring of an output is created before its slot becomes visible
  (`Writer::create_with_history`). A reader that attached in the gap was left without history
  and lost messages in bursts.

**Why.** Hidden topics reuse everything topics already have: shared memory, history, liveness
of the writer, the registry, remapping, recording and the gateway. A service needed no new
transport.

**Rejected.** A callback invoked when a request arrives, and an executor to run it (14.1).

**Rules.**
- Delivery is at most once, as in ROS 2. Nothing retries on the user's behalf.
- Adding functions to the C interface does not change its ABI version; changing a structure or
  a meaning does.
- A service or action is one *port* for remapping: it moves as a whole, all or nothing (see
  D-83).

**Status.** Implemented in Rust, C, C++, Python, Ada and TypeScript, and bridged to ROS 2 in
both directions. Known gap, shared with ROS 2 over `rmw_zenoh`: a ROS 2 client waits for its
own timeout if a CROM server dies while holding its request.

### 14.3 Actions (D-55)

An action is exactly what it is in ROS 2: three services (`send_goal`, `cancel_goal`,
`get_result`) and two topics (`feedback`, and `status` holding its last value) under
`<name>/_action`, with the same messages. A ROS 2 action client or server is therefore
compatible without translation.

**No callbacks and no thread per goal.** In its step the server:
- looks at the goals requested (`take_goal`) and decides each (`accept` or `reject`);
- advances the goals it pursues and reports on them (`feedback`);
- learns which were asked to stop (`cancel_requested`, `take_cancel`);
- says how each ends (`succeed`, `abort`, `canceled`).

Several goals can be pursued at once in that single loop. The client sends (`send_goal`
returns a `GoalId`) and then takes events: `Accepted`, `Rejected`, `Feedback`, `Finished`, and
`Lost` when the client was pointed elsewhere before the goal ended.

**Implementation.** At byte level in the core (`crom/src/action.rs`: `BytesActionServer`,
`BytesActionClient`), on top of the existing services and topics. Goal, result and feedback
are wrapped in the action's request and response messages with the *dynamic codec*, which
handles the CDR alignment of nested messages without generated code. The typed
`ActionServer<A>` and `ActionClient<A>` of each language sit on top.

**Decisions.**
- A stop request is always accepted. The goal goes to `canceling`, and the component decides
  when and how it ends.
- The result is kept for 10 s after the goal finishes, as `rcl_action` does.
- When a goal ends, the server first attends what is pending, so the result leaves in that
  same step.
- At most 64 goals may be waiting for a decision.
- What belongs to one client (the acceptance of its goals, their results, the answers to its
  requests to stop) comes on its own reply topics, as any service answer (D-171); feedback
  and status stay topics shared by every client.
- `crom action list` shows local actions. Their services and topics do not appear in
  listings.

**Why.** Using the ROS 2 action protocol unchanged means `cromd` needs nothing specific, and
`ros2 action send_goal --feedback` and an `rclpy` action server both work against CROM.

**Status.** Implemented in the five languages and C. Not implemented: rejecting a stop
request.

### 14.4 Services and actions, easy to use (D-56)

**Criterion.** APIs are judged by how little the programmer has to write. The common case fits
in one or two calls, with no identifiers, futures or wait loops. The complete API of 14.2 and
14.3 stays underneath for the uncommon case, and examples and tutorials teach the simple form
first.

**Services.**

| Situation | Form |
|---|---|
| Server, in its step | `serve(\|request\| response)` |
| Server with no cycle | `wait(timeout)` until a request is there, then `serve`: no rate of its own (D-136) |
| Client with no cycle (a tool, a start-up sequence, a test) | `ask(request)` or `ask(request, timeout)` (Rust `ask_within`): waits for the server, asks, and returns the answer, or the error `Unanswered` (`CROM_ERR_UNANSWERED`), which says what was missing. Without a time it waits 5 s, one value of the core for every language (`crom::SERVICE_TIMEOUT`) |
| Client inside a step | `call(request)`, and in later cycles `answer()`: the answer to the last request, when it has arrived |

**Actions.**

| Situation | Form |
|---|---|
| Server, one goal at a time | `serve_action` gives a server with `goal()`, `started()`, `stop_requested()`, `feedback(...)`, `succeed(...)`, `abort(...)`, `canceled(...)`; `accept_if` filters goals; `when_busy(Replace \| Queue \| Reject)` says what happens to a goal that arrives while another is pursued |
| Client with no cycle | `ask(goal, \|feedback\| ...)` or with a timeout (Rust `ask_within`); the timeout covers the whole goal, and when it passes the goal is asked to stop. Without one it is 60 s, one value of the core (`crom::ACTION_TIMEOUT`) |
| Client inside a step | `send(goal)`, then `feedback()`, `result()` and `stop()` in later cycles |
| Server of several goals at once | `serve_action_goals`, which gives a `GoalsServer` working with `GoalId` |

The default of `when_busy` is `Replace`: the new goal wins, as in the `SimpleActionServer`
many ROS programmers know.

**One implementation.** The one-goal-at-a-time logic lives at byte level in the core
(`BytesGoalServer`: `poll`, `offer` / `decide`, `goal`, `stop_requested`, `feedback`,
`finish`; the simple client in `BytesActionClient`: `send`, `feedback(latest)`, `result`,
`stop`), so every language behaves the same. The goal filter (`accept_if`, `accept=` in
Python) is evaluated in the component's language between `offer` and `decide`. The waiting
forms are in the core too (`crom_client_ask`, `crom_client_call_wait`,
`crom_action_client_ask`) and are interruptible by Ctrl-C.

**The multi-goal server in every language.** `GoalsServer` is available in C
(`crom_goals_server_t`, `crom_goal_id_t`, states `CROM_GOAL_UNKNOWN` to `CROM_GOAL_CANCELING`),
C++ (`GoalsServer<A>`, `crom::GoalId`, `GoalStatus` with the intermediate states), Python
(`GoalsServer`, 16-byte goal names, states as text) and Ada (`Crom.Actions`), with the
behaviour of the Rust one. The C++ generator gives `pkg/action/X` its `Goal`, `Result` and
`Feedback`; Python has `crom.action()`.

**Why.** Most servers pursue one goal and most clients ask one thing. An API that makes that
case take identifiers, a future and a spin loop makes every program longer and gives every
program the same places to go wrong.

**Rules.**
- A new feature must not make the simple form longer.
- Do not add a second simple form for the same thing: one way to do each thing.
- The simple form is built on the full API in the core, never reimplemented in a binding.

**Status.** Implemented.

### 14.5 A step waits for nobody (D-56)

A blocking call to a service from inside a step desynchronises execution: if the answer is
slow, the cycle misses its deadline, and the cause is in another process.

CROM knows when a thread is inside a step: a per-thread counter is raised at the cycle's
`begin` and lowered at its `end` (`crom::in_step()`, `crom_in_step()`). Inside a step, every
call that waits for another party is refused with the error `WouldBlock`
(`CROM_ERR_WOULD_BLOCK`, value 12), **without sending anything**, and the error text says what
to use instead. The calls refused are `ask`, `call_wait` and `wait` of services, `ask` and
`wait` of actions, and `In::wait` on an input (a step looks with `updated()`; it does not
wait).

The forms for a step are `call` and, in later cycles, `answer()`; `send` and then `feedback()`
and `result()` for actions. `ask` is for code that has no cycle.

A related rule covers asking something of another component: a transition or a parameter
change requested from a step returns a request object whose `outcome()` is looked at in later
cycles (see D-123).

**Why.** The refusal is immediate and explains itself. A deadline missed because of a slow
server on another machine would be much harder to trace back.

**Rules.**
- Any new function that can wait for another process checks `in_step` and refuses.
- The refusal happens before any side effect: nothing is sent.
- A query that only reads local state (a parameter, a transform, an input) never waits and is
  allowed in a step.

**Status.** Implemented in the core, so it holds in every language.

### 14.6 Clients per service, and the memory of the library's services (D-84, D-61)

**The problem.** Every slot used to reserve `(readers + 2) × capacity` bytes plus its history
up front, with a default capacity of 64 KiB and at most 8 readers. Measured consequences: a
component with parameters took 35 MB of shared memory, 33 MB of it in its parameter services
(64 stored responses of 64 KiB each per service); a service with default settings took about
4.8 MB, a client about 1.7 MB and an action more than 15 MB. And the ninth client of a service
was refused, because the server's reply slot admitted eight readers.

**D-84, first answer.** The services that the library serves for a component (parameters,
`/parameter_events`, lifecycle) started small (responses of 4 KiB, 2 KiB for lifecycle, room
for 32 clients, 8 stored responses) and grew when a response did not fit: the server opened a
larger writer of its response topic, which clients found by themselves. The `cruise` example
went from 35 MB to 3.3 MB.

**Final state.** D-84's special cases were generalised into the single memory model of slots
(see D-85), which now applies to every topic and service:
- capacity comes from the type when it is bounded, and otherwise starts at 4 KiB and grows;
- the reader register admits 64 readers by default and is separate from the number of buffers;
- one table gives history depths per class of endpoint: requests 16, responses 16 (per
  client, or what its requests keep if deeper, D-171), events 64, action feedback 32, `/rosout` 64, `/tf` 100, state topics 0. No
  module chooses its own.

Expected cost before growth: a topic about 16 KB, a service about 50 KB, a client about 32 KB,
a component with parameters about 0.3 MB.

Since D-171 no shared reply slot limits the clients of a server: each client has a reply topic
of its own, and `max_readers` when serving applies to each of those topics. The limit of
clients that D-84 introduced (`Unanswered` for a client beyond `max_readers`) is gone with the
shared slot. What a client costs its server is one reply topic (about 16 KiB written, measured
in `memory_per_client_is_one_small_reply_topic`) and, with sealed memory (D-113), its
descriptors.

**Rejected.** Raising the default number of readers while keeping buffers tied to readers. It
costs memory for every topic, and locked memory under real time. Also rejected: readers that
copy without taking a seat (considered under D-61, made unnecessary by D-85).

**Rules.**
- No module sets its own slot sizes or history depths. They come from the shape function and
  the class table of D-85.
- An error about a limit says who sets the limit and how to change it.
- A real-time cycle uses fixed slots (D-85); elastic growth allocates.

**Status.** Implemented.

### 14.7 Parameters (D-54)

**Declaration.** A component declares each parameter with its default value, which fixes its
type (the nine ROS 2 parameter types), and with what it admits (`ParamOptions`: description,
read-only, a range for numbers, and `required`). A required parameter has no usable default:
without a value the component is not created, and says so.

**No validation callback.** A value that breaks the declaration is refused before it reaches
the component. At declaration time it is an error; from outside, the requester is told the
reason. The component has no code to check values and never sees a value it did not ask for.

**Reading.** `Param<T>::get` costs one atomic load when nothing changed. `updated` says
whether the value changed since the last look, and `set` changes it from inside, validated the
same way.

**External changes are applied between cycles** by the cycle, every 10 ms while the component
works. Inside a step a parameter is a single value. A component with its own loop calls
`serve_parameters()`.

**Several cycles.** Parameters are served by the main cycle, between its steps. A step of
another activity of the same component may see a parameter change between two reads; if it
needs one value from start to end, it reads once and keeps it. This limitation is accepted:
freezing per activity would require coordinating threads, which a real-time loop cannot wait
for.

**Initial values**, as in ROS 2: `--ros-args -p name:=value`, also `-p node:name:=value` for
one node of a process; a parameter file (14.8); or `ComponentBuilder::arguments` to pass
arguments by hand. An integer is accepted where a real is expected. Values are written as in
YAML, infinity included (`.inf`, `-.inf`); NaN is never a parameter value. `[]` is a valid
empty list of any type.

**Seen from outside**, they are the parameters of a ROS 2 node. The component serves the six
`rcl_interfaces` parameter services (hand-encoded in `crom::param::wire`) and publishes
`/parameter_events`; `cromd` carries them with the generic bridge.

**The services are born with the first parameter.** A component with no parameters offers no
parameter services. A ROS 2 node always has them; here the choice is not to fill a component
with services it does not use, which matters for memory and for the size of the graph. For the
same reason the self-description of a program (see D-78) leaves out what every node has.

**Declaring again.** Declaring a parameter a second time in the same way returns another
handle with the current value, for a plugin that is destroyed and created again.

**Tools and API.**

| | |
|---|---|
| CLI | `crom param list|get|set|describe` (one more client; works without `cromd`) |
| Rust | `Param<T>`, `ParamOptions` |
| C | `crom_param_*` (the value is a tagged structure, options in `crom_param_options_t`) |
| C++ | `Param<T>` |
| Python | `component.param(name, default, ...)`, `required=True` |
| Ada | `Crom.Parameters` |
| TypeScript | available |

**Checked before running.** `crom check` (see D-102) reports, with the source file, a value
that would be refused, a required parameter that nobody gives, and a parameter given to a node
that does not declare it, with the closest declared name as a hint. `use_sim_time` and
`qos_overrides.*` are excluded from the last check.

**Why.** A declared type and range is information that the build can verify and tools can
show. A validation callback is code that runs at an arbitrary moment and that every component
writes again.

**Rejected.**
- Parameters held by `cromd` (the first design). Each component holds its own, so they work
  without the daemon.
- Undeclared or dynamic parameters. Not planned: they cannot be verified.
- Moving parameters to an extensions repository (A-28). It would need a public "work between
  cycles" hook only for that.

**Rules.**
- A parameter never changes inside a step of the main cycle.
- A refused value changes nothing and is answered with its reason.
- The rules of validation live in the core (`crom::param::refusal`), and `crom check` uses the
  same function as the running component.

**Status.** Implemented. Example: `cruise`. Verified with
`ros2 param list|get|set|describe|dump`.

### 14.8 ROS 2 parameter files (D-60)

`--ros-args --params-file f.yaml` reads a ROS 2 parameter file. Files and `-p` options are
applied in command-line order, and the last one wins.

CROM has its own reader for the YAML subset these files use (`crom/src/param_file.rs`, public
as `crom::yaml`), with no dependencies. It understands maps by indentation, lists in brackets
(also on several lines) or with dashes, quotes with escapes (`"a \"b\""`, `'it''s'`) and
comments. Nested names are joined with dots. Node keys may be `name`, `/ns/name`, `ns/name`, a
nested namespace, `/**`, and `/*/name`.

**Behaviour.**
- A file that cannot be read or is malformed prevents the component from starting, and the
  error names the file and the line.
- Values go through the same validation as `-p`: declared type and limits.
- A parameter in the file that nobody declares is ignored at run time (`use_sim_time` is the
  usual case) and reported as a warning by `crom check`.

**Not supported.** YAML anchors and aliases, inline maps (`{a: 1}`), multi-line strings, and
lists of maps.

The same reader reads `crom.system.yaml`. That is why the system file uses maps by name where
another format would use a list of maps (for example `processes:` and `chains:`).

**Why.** Existing parameter files must work unchanged: a user who moves one node to CROM keeps
the robot's configuration. An own reader keeps the workspace building without network access
and keeps the errors precise.

**Rules.**
- An existing ROS 2 parameter file is a valid input. Never require a CROM-specific key in it.
- Fail at start-up with file and line rather than run with part of the configuration.
- New keys in CROM's YAML files stay inside the supported subset: no maps inside lists.

**Status.** Implemented. Validated against the 43 parameter files of the EasyNav playgrounds
(297 nodes, 5614 parameters) by comparing the result with PyYAML.

### 14.9 TF: a buffer per component that asks (D-57)

TF is the ROS 2 system of coordinate frames: transforms published on `/tf` and `/tf_static` as
`tf2_msgs/msg/TFMessage`. CROM uses the same topics and messages, so `tf2_echo`, RViz and
every ROS 2 node see what components publish, and components see what ROS 2 nodes publish.

**No daemon.** Each component that asks has its own buffer (`TfBuffer`, in `crom/src/tf.rs`):
a tree (`TfTree`) fed from `/tf` (volatile, depth and history 100) and from `/tf_static`
(`transient_local`, so a late component receives it). `TFMessage` is encoded and decoded by
hand in the core.

**As `tf2` does.** One parent per frame; samples ordered by instant; a 10 s cache;
interpolation between the two samples around the requested instant (linear for translation,
slerp along the whole arc for rotation); the latest common instant of a chain; an instant of
zero asks for the latest; lookup through a fixed frame; distinct errors for an unknown frame,
frames that are not connected, and extrapolation.

**Values moved, velocities and operators, as `tf2` does (tf2 parity).** The core moves the
values of `geometry_msgs` as `tf2`'s `doTransform` and `tf2_geometry_msgs` do: a point
(rotation and translation), a vector (rotation only), a quaternion (the product), a pose and a
transform (composition), a wrench (force and torque rotated) and a pose with its covariance
(each 3x3 block rotated, R C R'). In Rust they are the `Transformable` types (`Point`,
`Vector3`, `Quaternion`, `Pose`, `Transform`, `Wrench`, `PoseWithCovariance`), with
`Transform::rotate`, `rotate_quaternion`, `rotate_covariance` and `a * b`. A stamped value is
moved by the transform at the instant of its header, through the component's buffer, never
waiting (`TfView::transform`, `tf.transform(msg, target)` in the bindings), and its result
carries the target frame and the instant of the transform used. `lookup_velocity` is `tf2`'s
`lookupVelocity` with its window (centred on the instant, ending at the latest transform at
most, stamped at its middle), with the reference frame, the point and its frame of the full
form. It gives what `tf2` documents, the velocity of the point in the reference frame. `tf2`'s
own formula rotates the velocity by the orientation of the tracking frame and multiplies two
vectors element by element; both agree for a frame that does not turn with respect to the
reference and for a turn about an axis through the point, and the tests compare with `tf2`
there. Operators: `*` in Rust, C++ (`operator*`, for the generated types of CROM) and Python
(`__mul__`, for messages of CROM and of rclpy; no `@`: one operator for one thing, the one of
`tf2`'s C++ and of PyKDL), `"*"` in Ada (with records of its own and a generic `Move` for
stamped values), and `mul` and `transform(type, value)` in TypeScript, which has no operators
and whose messages do not carry their type. The C functions of the math take and return
structs by value (`crom_transform_rotate`, `_quaternion`, `_wrench`, `_covariance`,
`_pose_with_covariance`): no pointers, no `unsafe`. Expected values are made with `tf2`,
`tf2_geometry_msgs` and `tf_transformations` (`tools/tf2_fixtures.py`, installed as
`share/crom/test/tf2_parity.txt`), and Rust, C and every binding are checked against them.

**Forward extrapolation.** A control loop asks for "now", and "now" is always a little ahead
of the last transform published. A query ahead of the latest common instant, within a margin
(14.10), is answered by integrating the constant velocity of the chain, measured over a 50 ms
window with the exact exponential in SE(3). The answer says it is a guess
(`Stamped::extrapolated`). `set_future_extrapolation(0)` turns it off. It is on by default.
This is the technique of EasyNav's real-time TF buffer, built into the core.

**Specific to CROM.**
- A query never waits.
- **The buffer is a port.** It is updated when the cycle begins and does not change during the
  step, like an input. In no language does the program pass the buffer to `run`: a component's
  cycles update its buffers when they begin.
- With several activities, a buffer belongs to the cycles that maintain it: `tf()` to every
  cycle of the component, `tf("rt")` to the activity of that name (`crom_tf_create_for`). Each
  cycle sees its own still snapshot: a shared buffer (`SharedTf`) gives each cycle a **view**,
  the generation of the tree when that cycle began. Every entry of the tree carries the
  generation it was taken in and the one it was replaced or let go at; a view sees the entries
  alive at its generation. Nothing is copied: what an open view still sees (a sample said
  again for one instant, one older than the cache, a frame that became fixed or moving, what a
  reset of time forgets) is kept until the oldest open view ends, then let go. Who asks is the
  activity of the thread, or, for a step made outside the threads of CROM (TypeScript), the
  activity the binding names (`crom_tf_view_of`); outside a cycle a lookup sees everything.
- When the domain clock's epoch changes (the time source changed, or time went backwards), the
  buffer forgets what moves; static transforms stay.
- TF instants are in the domain clock, so TF works the same with real, simulated and replayed
  time.

**Broadcasting.** `TfBroadcaster::send` and `send_static`. The static transforms of one
broadcaster all go in one message, as in ROS 2. A program can also set transforms locally in
its own tree (`Tf::set`, `set_static`), for tests.

**An unanswered query is not an exception.** In C++ a lookup returns `std::optional`, in
Python `None`, and `why` says what is missing. It is the normal case while a system starts.
Misuse is an exception. In C the error is `CROM_ERR_TRANSFORM` (13).

**API.** Rust `Tf`, `SharedTf`, `TfView`, `TfBroadcaster`; C `crom_tf_*` (with
`crom_tf_velocity` and `crom_tf_view_of`), `crom_tf_broadcaster_*`, `crom_transform_*`; C++
`crom::Tf`, `crom::TfBroadcaster`; Python the same names; Ada `Crom.Tf`; TypeScript available.
The transform math exists only in Rust.

**What `cromd` needed for TF.** Fetching what outside publishers with memory keep (13.6), and
history in the inbound slot so that `drain` loses no TF message between two reads.

**Why.** A buffer in a daemon would make every transform lookup an inter-process request, and
would make TF stop when the daemon stops. A buffer per component is a local, bounded read. And
TF stays in the core (A-28) because the real-time buffer with forward extrapolation is one of
the things CROM contributes.

**Rejected.** One buffer per machine inside `cromd` (the first design): it contradicts "works
without the daemon". Waiting lookups (`waitForTransform`-style): a step waits for nobody.

**Rules.**
- A lookup never blocks and never changes during a step.
- An extrapolated answer is always marked.
- `/tf` and `/tf_static` are always multi-writer topics for `crom check`.
- Math in the core only; bindings carry numbers.
- Lookups and sends of transforms allocate nothing once the buffer is warm.

**Status.** Implemented in the five languages and C, tf2 parity and the view per cycle
included. Verified with `tf2_echo` and `static_transform_publisher`, and against the answers
of `tf2` (`tools/tf2_fixtures.py`).

### 14.10 TF extrapolation margin (A-29)

**Rule.** The buffer answers ahead of the last sample up to **the larger of 50 ms and 1.5
times the usual interval** between samples of the slowest frame on the path. The usual
interval is the mean of the last 8 intervals (`TF_FUTURE_INTERVALS`).
`set_future_extrapolation` sets the minimum; zero turns extrapolation off. The margin is
bounded to 15 s, because the cache is 10 s.

**Why.** The first rule was a fixed 50 ms. With TF published at 20 Hz, one sample every 50 ms,
that leaves no margin at all. When replaying a recording with `--clock`, the listener's cycles
and the `/tf` messages fall on the same 50 ms grid with a fixed offset, and at the edge the
cycle and the message of the same instant race: on a slower machine every query of the replay
failed. The problem is not specific to tests. Live, with TF at 20 Hz, a "now" query fails
whenever latency takes it past 50 ms. A margin that follows the observed rate of each frame
covers slow publishers without widening the guess for fast ones.

**Rejected.**
- Fixing it only in the tests and examples. The example broadcaster was nevertheless made
  faster (50 Hz), as good practice.
- In replay with `--clock`, publishing what belongs to an instant before its cycles run. That
  ordering remains a property of `--lockstep` only (see D-62).

**Status.** Implemented.

### 14.11 TF when the publisher of a frame changes (D-122)

**Problem.** Forward extrapolation used the last two samples of a frame, whoever wrote them.
If the writer changed between them (one localizer handing over to another), the difference is
a jump, not a motion. Shown by a test: writer A holds a frame at 0 m until 1 s, writer B
publishes it at 2 m at 1.04 s, and 40 ms later the extrapolation placed it beyond 3 m.

**Mechanism.** Each sample remembers its writer (`TfTree::set_from`; plain `set` is writer 0;
`TfBuffer` passes the writer from the sample's `SampleInfo`). If the velocity window contains
samples of different writers, **there is no velocity**: the last sample is held, and the
answer is marked as a guess. One writer keeps extrapolating; a new writer regains a velocity
once it owns the whole window.

**Known limit.** What arrives from ROS 2 enters through `cromd` as a single writer, so a
change of publisher on the ROS 2 side is not distinguished.

**Rejected.** Forgetting the buffer when the system mode changes. It was not necessary, and it
would discard valid data.

**Rules.**
- No velocity is ever computed across samples of different writers.
- Method: first a test that demonstrates the problem, then the fix.

**Status.** Implemented.

### 14.12 `crom tf`: watching and touching TF from the command line (D-90)

The verbs:

- `crom tf tree [--horizontal] [--root <frame>]`: the frame tree drawn in the terminal,
  vertical by default, whole or from a chosen frame.
- `crom tf list`: every frame with its parent, who publishes it, its rate and its age (what
  `hz` per frame would give).
- `crom tf echo <source> <target>`: the transform between two frames in readable form
  (translation, rotation as roll/pitch/yaw and as quaternion, age, and who publishes it), at
  the rate it arrives, as `tf2_echo` does.
- `crom tf static set <parent> <child> --x --y --z --roll --pitch --yaw`: publishes a static
  transform until Ctrl-C.

Each takes `--json` with its declared shape, and the shell completes frame names. The core
says what it knows of each frame (`TfTree::frame_info`) and turns roll, pitch and yaw into a
rotation and back, so the command only prints. It reads `/tf` and `/tf_static` like any
input, without the daemon; what comes from ROS 2 through the gateway appears the same.

**Why.** The questions "is this frame published, by whom, how old is it" are among the most
frequent when bringing up a robot, and `crom` already answers them for topics. The tree drawn
in the terminal avoids generating a file to look at it.

**Rejected.** Storing a static transform somewhere so that it outlives the command: a static
transform that must stay belongs to a program of the system.

**Rules.** It uses the public API of the core only, like every `crom` command (see D-125). It
adds no daemon and takes no part in real-time execution.

**Status.** Implemented.

### 14.13 Record and replay (D-58)

`crom bag record|play|info` is shaped like `ros2 bag`, so nothing new has to be learned.

```
crom bag record -o run.mcap /scan /odom     # these topics, until Ctrl-C
crom bag record -a --duration 30            # every topic, for 30 seconds
crom bag info run.mcap
crom bag play run.mcap --rate 2 --loop --topics /scan
crom bag play run.mcap --clock              # the recording is the time source
crom bag play run.mcap --lockstep           # bit-exact replay
```

**Format.** MCAP with the `ros2` profile, the default format of `ros2 bag`. It is written and
read by CROM's own code, with no dependencies: header; `ros2msg` schemas with the concatenated
definition as rosbag2 writes it; `cdr` channels with `offered_qos_profiles` and
`topic_type_hash`; unchunked messages; and the summary section (schemas, channels, statistics,
footer) that `ros2 bag info` needs. It is interoperable in both directions: `ros2 bag
info|play` on files written by CROM, and `crom bag info|play` on files written by `ros2 bag
record`, which by default writes chunks without compression.

**Reader.** It withstands a file cut at any byte and garbage inside it (tested byte by byte):
a recording whose recorder was killed is read up to where it reaches. A compressed chunk (zstd
or lz4) gives an error that says how to convert the file.

**Recorder.**
- It reads from shared memory, with one thread per topic asleep on the slot's futex, and one
  writer thread. Nothing goes through the network and no daemon takes part.
- It reorders in a 100 ms window by publication stamp. `log_time` never goes back and never
  precedes the start.
- Pending memory is bounded to 256 MiB; beyond that, topics wait.
- It discovers topics when the domain epoch changes, and every 500 ms for topics from outside.
- It reads with `transient_local` to take what a writer still keeps. Of what precedes the
  start it keeps only the last value of each writer: the state of the topic at that instant.
- It counts sequence gaps per writer and reports them at the end. A topic without history is
  sampled, and the recorder says how many messages were gone before it could read them.
- It never overwrites a file. Without `-o` the name is `crom_bag_<date>-<time>.mcap`.
- It uses the domain clock and orders by (instant, topic, number), so recording a replay
  produces the same file.

**Player.** Two passes: first sizes and QoS, then publication at the pace of `log_time`. Each
topic has a history of up to 256 messages or 16 MiB so that bursts are not lost, and the
player waits 0.5 s after announcing its topics. With `--clock` the recording becomes the
domain's time source and the time is also published on `/clock` for ROS 2 nodes. With
`--lockstep` every cycle runs at its recorded instant in a fixed order (see D-59 and D-62).

**Why.** Recording from the store sees exactly what components saw, costs the robot no network
traffic, and works without the daemon. Using the ROS 2 file format means the recordings open
in the existing tools (`ros2 bag`, Foxglove), and CROM plays what ROS 2 recorded.

**Rejected.** A CROM-specific recording format. And an MCAP library as a dependency: the
format is small, and the workspace must build offline.

**Rules.**
- The file is always valid ROS 2 MCAP. Extra information goes in fields the profile allows.
- A loss is counted and reported, never hidden.
- Reading tolerates any truncation.
- The format is versioned as `docs/formats.md` says.

**Status.** Implemented. Not implemented: recording services and actions; chunking and
indexing to seek in large files; pause and single-step in `crom bag play`; the recorder as a
lockstep participant. **After 1.0:** compressed recordings (zstd, reading and writing).

### 14.14 Formats as a library, and the extensions repository (A-28, D-125, Aud-37)

**Formats as a library.** The MCAP writer and readers no longer live inside the `crom`
command. They are in the crate `crom-formats` (module `mcap`: writer, readers, `info`),
together with the trace formats (YAETS, Perfetto) and the on-disk format of the black box.
`crom-formats` uses only the public API of the crate `crom`, as a contributor's crate would,
and its tests use only its own API. This follows from the principle that every `crom` command
could have been written by a contributor (see D-125). What a recorder needs beyond formats is
public too: the text of a type's definition with the types it contains
(`crom::types::definition`, `crom_type_definition`), the list of installed types, generic
ports by type name, and the domain clock (`crom::clock`, `ClockDriver`, `Lockstep`).

**The extensions repository (A-28).** The question was which pieces leave the core repository.
The first decision, now revised (below):

| Piece | Where | Reason |
|---|---|---|
| TF | core | The real-time buffer with forward extrapolation is something CROM contributes. |
| Parameters | core | Taking them out would need a public "work between cycles" hook that is not worth having. |
| Services, lifecycle, logical clock, lockstep | core | Part of the execution model. |
| The whole `crom` command | core | It is the other way to reach and watch components. |
| Recordings (`crom bag`, MCAP) | to leave, into a repository `crom_extensions`, package `crom_bag` | Nothing in the execution model depends on them. |
| Actions, a launcher, CROM-to-CROM discovery without the ROS protocol | undecided | Actions are a ROS-shaped layer over services. |

`crom bag` would keep its spelling, because `crom` forwards an unknown subcommand to an
executable `crom-<subcommand>` found on the `PATH` or in `lib/<package>/`, as `git` and
`cargo` do. `play --clock` and `--lockstep` would use the public `ClockDriver` and `Lockstep`.

**Reviewed with the current criterion (Aud-37): everything stays.** The table above was the
first decision, taken with a criterion that no longer holds. With the criterion of 13.1 (a
piece of its own is justified by what it gives to the purpose of CROM): recordings never
left and stay, because they record from shared memory without crossing the network and play
back with the clock or in lockstep to repeat a run exactly, while `ros2 bag` still serves for
the rest (the same MCAP both ways); actions are part of working with ROS 2 and are in the core;
a launcher is ROS 2's. There is no `crom_extensions` repository for 1.0. What others write
reaches `crom` the way that already exists: an executable `crom-<name>` on the `PATH` or in an
installed package (18.2). A-28 is closed by this.

**Rules.**
- `crom-formats` depends only on the public API of `crom`.
- `crom-cli` reaches the core only through the crate `crom` (a CI guard checks it).
- Reading or inspecting never creates or switches on what it inspects.
- A contribution that is not part of the core is a package with an executable `crom-<name>`,
  with the same requirement of tests (`docs/extending.md`).

**Status.** Implemented in Rust; the C interface of `crom-formats` is pending (D-125).
### 14.15 Each client its own answers, and nothing lost in silence (D-171)

**Status.** Implemented; the general part of rule 2 (`drain`, `SampleInfo`, port counters,
`crom ps`) waits for D-166. Found by the stress bench (D-164, `churn`): a call of a client made
a moment before got no answer in 5 s, 4 runs of 24 under load. Root cause found with an
instrumented copy and a deterministic test.

**The problem.** All the answers of a server go through one reply topic with one history ring
(14.2): 64 entries by default (class "responses", 14.6). Every client reads the whole ring and
keeps its own. If the server answers other clients more times than the ring holds between a
client's call and its next look, that client's answer is overwritten. With a busy client at
40 000 answers per second, 256 entries last about 6 ms, and a client woken late under load
loses its answer. The history reader counts the loss (`HistoryReader::read`), but
`Sources::take_each` drops the count, so the client only sees a timeout. This breaks 14.2
("a reply must not be lost") for a reason that has nothing to do with the client: someone
else's traffic. And every client copies and filters every answer of everybody.

**Decision 1: each client is answered on its own topic.** The server answers a client on
`<service>/_crom_reply/<client>`, a reply output it opens when it first takes a request of
that client and closes when that client's request writer is gone. The client reads only its
own reply topic; its history (class "responses", 16) is bounded by its own calls, not by the
server's load. What one client does can no longer cost another its answers, and nobody
filters the traffic of the others.
- **Ready.** A server is ready when its request reader is registered (it discards pending
  requests first, as today); a client's first call is answered on its topic, which the server
  opens before it answers, so no answer is written where nobody reads.
- **Leaving.** A server that leaves after answering leaves the client's topic as any writer
  that leaves does (5.6): an attached reader keeps what it had, so 14.2's rule holds.
- **Remapping and bridging** see one port, as today (D-83): the per-client topics live under
  the service's name and move with it. The gateway answers a ROS 2 client through its own
  CROM client, so nothing changes outside.
- **Actions (14.3)** use the same delivery for what belongs to one client (goal acceptance,
  result); feedback stays a shared topic, whose losses are counted by rule 2.

**Decision 2: a loss is never silent.** What a history reader counts as lost reaches whoever
reads: `drain` returns it with the events, `SampleInfo` and the port's counters carry it,
`crom ps` and the status page show it. A client whose own answer was overwritten (it made
more calls than its history without looking) gets `Error::Lost` from `take`, not a timeout.

**Cost.** A server holds one small reply output per client that has called it (elastic, 4 KiB
to start, 16 entries); a client holds one reader. Measured before and after on the bench:
memory per client, and the copy work that disappears from every client.

**What it replaces.** The single `<service>/_crom_reply` topic with a client tag filtered by
every client (`Inbox::refill`), and the dropped loss count of `Sources::take_each`.

**Tests.** The deterministic test of the investigation (a server with history 4, a slow client
and 16 calls of a busy one: the slow client still gets its answer); a client that makes more
calls than its history without looking gets `Lost`; `churn` 24 runs under load with no
unanswered call; the bridge tests of services and actions both ways; a server that leaves
after answering (the client still takes its answer); memory per client measured.

**Rejected.** A deeper reply history: moves the threshold, keeps the defect. A server that
keeps unread answers until each client acknowledges: a cross-process protocol where a topic
per client already gives it.

**How it was built** (`crom/src/service.rs`, `cromd/src/services.rs`), and where it differs
from the text above:
- **Opened when the server sees the client, not at its first request.** A topic opened at the
  first request is written before its client can have attached to it: a server that answered
  and left at once took the answer with it (14.2, `an_answer_outlives_the_server_that_gave_it`).
  So the server opens a client's reply topic as soon as it sees the client's request writer
  (when it looks: `take`, `serve`, `wait`, between cycles), and a client is ready when its own
  reply topic has a writer; `server_ready` and `call` attach to it before any answer exists.
  The request reader takes its place in the client's slot at that same look, so a client
  that comes after its server is ready once the server has looked, in either reading of
  readiness (within a cycle; 100 ms at most for a run on requests only). A server asleep in
  `wait` wakes when a writer of its requests comes or goes (`RawIn::wait_or_writers`). A client
  that never calls costs its server a topic all the same.
- **One version per domain.** The messages of services are listed with the segments of the
  store (`service` 2) and the store goes to format 9: a process of before does not join.
- **Named by the writer the client asks with**: `c<pid>_<n>` from its id `<pid>-<n>`, the same
  while it grows (`endpoint::reply_topic`, `lineage`); the gateway's writers keep their
  lineage too when they grow (`gw-<pid>-<n>_<k>`). The header of a message shrinks to 8 bytes
  (the request number): the server knows who asked by the writer the request came from. A
  ticket carries the process of the asker in its high 32 bits (D-140) and a number the server
  never gives twice, so a ticket of a client gone, or of before a move, answers nobody.
- **Its history** is the server's (16 by default) or, if deeper, what the client's requests
  keep (`HistoryReader::depth`): as many answers as the client can have requests waiting.
  The client decides how many it may have in flight; the gateway, which asks for many
  clients outside at once (64 kept), loses none when a server answers them in a burst.
- **Closed** when the client's request writer is gone: closed, found dead, or swept by the
  daemon (`Sources` counts a writer whose slot left as a change).
- **Lost.** Every answer of a writer on a client's topic is for that client, so a number a
  writer skipped is an answer lost: the client counts them per writer and `take` gives
  `Error::Lost { count }` (C `CROM_ERR_LOST` = 17, additive; Python `Status.LOST`, C++
  `Status::Lost`, TypeScript `Status.Lost`, Ada `Lost_Error`) once, then the answers kept.
  `ask`, `call_wait` and `answer` look for the newest answer, never the one overwritten, and
  do not stumble on an older loss. An action client says it through its `take` too.
- **No shared seat.** The limit of clients of D-84 (`max_readers` when serving) went with the
  shared slot (14.6).
- **Type.** A client of a service served with another type is refused when it is made, by the
  records of the servers (`served_as`): its reply topic is its own, so the store can no longer
  tell.
- **Gateway** (13.8): as a client of local servers it has its own reply topic, and a query
  waits until a server opened it; as the server of local clients it opens one per client
  once it reads that client's requests, and answers each query on the topic of the client
  that asked.
- **Measured** (`memory_per_client_is_one_small_reply_topic`, release, 17 clients against 1):
  shared memory written per client 12 KiB before, 16 KiB after (its reply topic in the
  server). Fifty rounds of every client asking once and taking once: 790 µs before, 480 µs
  after; with 17 clients each took 17 answers per round and dropped 16, now it takes its own.
  With sealed memory (D-113) a server holds the descriptors of each reply topic it opened
  (2 per client in `lifecycle_100hz`). Stress: `churn` quick seed 1, 24 runs under
  `stress-ng --cpu 8`, all pass, 777 889 calls of the long-lived client answered of 777 889
  sent, with the default reply history; `many_services` quick seeds 1 to 10 pass, the history
  of each client four times its window instead of every client's window eight times.

## 15. Languages and the C interface

CROM programs are written in five languages: Rust, C++, Python, Ada and TypeScript. A sixth,
plain C, is available to anyone who wants to build on the boundary directly. This chapter
describes how the languages reach the core, what a language library is allowed to contain,
how each one was built, and what a change must respect so that the five stay equal.

```
crom (Rust, API)          ──┐
crom_cpp (C++17, headers) ──┤
crom_py (ctypes)          ──┼──►  crom-sys (C interface: libcrom_c, <crom/crom.h>)  ──►  core
crom_ada (Ada 2012)       ──┤
crom_ts (Node + koffi)    ──┘
```

Terms used here. The *core* is the set of Rust crates that implement CROM (`crom-shm`,
`crom-core`, `crom-idl`, `crom-zenoh`, `crom`, the daemon `cromd`). The *C interface* is the
shared library `libcrom_c` with its header `<crom/crom.h>`, built by the crate `crom-sys`;
its version number is called the *ABI version*. A *binding* is the library of one language
(`crom_cpp`, `crom_py`, `crom_ada`, `crom_ts`). CDR is the serialisation ROS 2 uses for
messages on the wire.

### 15.1 The rule: a language is a thin layer over the core (D-16, D-88)

Everything CROM does is implemented once, in the Rust core. The C interface exposes it, and
each binding adapts it to the idioms of its language. A binding contains handles, generated
message types and adaptation code, and nothing else. There are not five implementations of a
rule; where two are found, one of them is a defect and is corrected.

What a binding may contain (adaptation, not logic):

- conversion of types and of errors (a status code becomes an exception);
- ownership: RAII, finalisers, closing what a component created;
- the CDR codec of the generated message types, and reuse of a decoded value;
- callback wrappers that keep an exception from crossing into the core;
- formatting idioms (printf-style logging in C++);
- in Python, slicing a long wait so that the interpreter can attend Ctrl-C when the program
  did not hand the signals to CROM (D-129).

What a binding may not contain: timing, validation of values, protocols, state machines,
retry policies, measurement, or the parsing of a text format that the core produces. A
binding that needs any of these shows that the core is missing a function.

**Why.** The core carries the guarantees that give CROM its purpose: bounded waits, no
allocation in steady state, the domain clock, the checks of a sealed system. A rule
re-implemented in a binding does not inherit them and drifts: before D-88 the bindings
measured the age of a sample with the system clock while the core used the domain clock, so
with simulated time `get_fresh` contradicted the declared contracts. One implementation also
means one place to test, to review and to certify. It is also what makes a new language
cheap: Ada and TypeScript were added without touching the core's logic.

**Rejected.** A native implementation per language (faster to write the first time, and
natural in each language) is rejected because the copies diverge at the first change and
each would need its own verification. Rust-specific bridges per language (PyO3 for Python,
`cxx` for C++) are rejected in favour of one C boundary that every language can call (see
D-43 below).

**Rules.**
- New behaviour goes into the Rust core and is exposed through the C interface. The binding
  only adapts.
- A feature added to the core is added to the C interface and to the five bindings in the
  same change, with a runnable example in each language (see the parity rule below), or the
  text says why a language cannot have it.
- Where a language cannot have a feature, it is stated with its reason and not emulated
  (`Guarded` in Python and TypeScript, `follow_with` in TypeScript).
- The asymmetry is accepted: Rust's guarantees (borrowing, no data races) do not exist in
  C++, Python, Ada or TypeScript. It is compensated by the memory protection between
  components given by the operating system (D-3), by generated port code, and by checks in
  the core that hold for every language (declared users of a `Guarded`, one thread per
  handle, no waiting inside a step).

**Status.** Implemented. Two guards keep it: the duplication guard `tools/one_way.sh`
(D-118) and the public-API guard `tools/public_api.sh` (D-125).

### 15.2 The C interface: `libcrom_c` and `crom-sys` (D-16, D-43)

The crate `crom-sys` builds `libcrom_c` and installs `<crom/crom.h>`. A C or C++ package
uses it with `find_package(crom REQUIRED)` and the CMake target `crom::c`. At this level a
message is a block of CDR bytes, as ROS 2 sends it; the language on top brings the message
types. Application code is expected to use a language API; the C interface is for bindings
and for tools.

The contract that holds for every function:

- It returns a `crom_status_t`. `CROM_OK` is 0. The failure classes are `CROM_ERR_ARGUMENT`
  (a null pointer, text that is not UTF-8, a value out of range), `CROM_ERR_NAME` (a name
  that breaks the ROS naming rules), `CROM_ERR_DOMAIN`, `CROM_ERR_TYPE` (type not installed
  or invalid), `CROM_ERR_TYPE_MISMATCH` (the topic exists with another type),
  `CROM_ERR_TOO_LARGE`, `CROM_ERR_MESSAGE`, `CROM_ERR_SHM`, `CROM_ERR_IO`,
  `CROM_ERR_INTERNAL` (a defect inside CROM was contained; destroy the handle),
  `CROM_ERR_UNANSWERED`, `CROM_ERR_WOULD_BLOCK` (a call that waits was made inside a step),
  `CROM_ERR_TRANSFORM`, `CROM_ERR_CLOSED` (the system is sealed and this is not in the seal)
  and `CROM_ERR_MODE`. Each binding maps one failure class to one exception or error value.
- A bad argument is an error and never a crash.
- A Rust panic never crosses the boundary: it is caught and reported as
  `CROM_ERR_INTERNAL`.
- A failed call leaves its output arguments untouched (the only exception is the `error`
  text of the calls that wait, below).
- A handle is used by one thread at a time; different handles may be used from different
  threads.
- Destroying a null handle does nothing. Inputs and outputs outlive their component.
- Callbacks must not throw or long-jump.
- Messages meant for people are the exception to the UTF-8 rule: logging never fails
  because of what is said (D-88, point 9).
- Every wait (`timeout_ns`, `wait_ns`) goes from 0 (do not wait) to `CROM_WAIT_FOREVER`
  (`INT64_MAX`). A negative value is `CROM_ERR_ARGUMENT` in every function, never "do not
  wait". The single named exception is `CROM_REMAP_AT_ONCE` (-1) of `crom_in_remap`.
  Bindings pass a negative value through unchanged so that the core judges it.
- The interface rejects invalid values; it does not correct them. Zero as "not said" is a
  documented sentinel only where the header says so (`deadline_ns` 0 means "the period",
  `max_cycles` 0 means "no limit"); the bindings do not let the user write those by hand,
  and schedule fields are set with `crom_schedule_set`, which never receives a zero.
- Option defaults have one source, `crom_options_default()`. C++ and Python read from it;
  Ada checks at load that its `Default_Options` equals the core's.
- Answers that own memory (texts, JSON, remote-remapping structures) are freed by the
  function the header names (`crom_string_free`, `crom_remote_free`, ...). Samples read
  with `crom_in_take` and `crom_in_latest` are lent: the pointer goes into shared memory and
  is stable until the next call on that input.

The header is written by hand. A test checks that it declares everything the library
exports, and another compares the layout of every structure (see D-118 below).

**Why.** A C interface is the one boundary every language can call without a build
dependency of its own, and it is the boundary that can be frozen and reviewed. It is also
the unit of cost for `unsafe`: nearly all the `unsafe` of CROM lives in `crom-sys`, each C
function costs two counted items (its declaration and its block), and the count is a budget
that only grows with approval (D-89). This pressure is deliberate: it makes a new C function
a design decision and favours extending an existing one.

**Rejected.**
- Generating the header with `cbindgen`: one more build dependency, which the offline build
  of the ROS buildfarm (D-30) makes expensive. The hand-written header plus tests gives the
  same assurance.
- Generating `crom.h` from `crom-sys` and the Python and Ada declarations from it was the
  preferred design of D-118 and is not done; the layout file is the minimum that catches
  the same errors.
- Inlining the lock-free read in the C++ header to save the call. `get()` from C++ costs one
  non-inline call, a few nanoseconds. It is duplicated in the header only if a measurement
  demands it.

**Rules.**
- A function that can fail returns a status and leaves outputs untouched; it never aborts.
- Estimate two `unsafe` per new C function and agree the cost before writing it. Prefer an
  out parameter on an existing function to a new variant, and reuse the helpers of
  `crom-sys` (`Kept` for answer texts, `guard`, `tell`).
- New waiting calls follow the single wait rule and wake on a stop request (D-129).
- Anything the header declares is documented in `docs/api-c.md`.

**Status.** Implemented.

### 15.3 Versioning of the C interface (D-16, D-118, Aud-23)

The C interface is frozen for 1.x (Aud-23). Its version is major and minor:
`CROM_ABI_MAJOR`.`CROM_ABI_MINOR` in the header is the version a program is built for, and
`crom_abi_major()` / `crom_abi_minor()` give the version of the library in use. **A program
built for 1.N runs with any library 1.M with M ≥ N.** Every binding compares them when it
loads the library and refuses a library of another major or of an older minor, saying both
versions. A program in C does the same check itself.

Before the freeze the version was one number that moved with every change (up to 30), and
any change refused every program built before. What makes growth possible without that:

- **Structures that may grow start with `size_t size`.** The caller sets it (`CROM_..._INIT`
  in C with `sizeof`, `crom_*_default()` and `crom_options_default(&o)`, which write into the
  caller's struct; the wrappers of C++, the constructors of Python, Ada and TypeScript), so
  nobody who uses a language sees it. When it reads, the library takes `min(size, its own)`
  over a default value, so what an older caller lacks is the default; a `size` smaller than
  the 1.0 header is `CROM_ERR_ARGUMENT`. When it writes (reports, statistics, views), it
  never writes past the caller's `size`.
- **Lists the library gives** are stepped by the `size` of their first element (`CROM_AT`),
  so a caller built for an older minor walks a list of longer elements correctly. Lists the
  caller gives (`crom_port_t`, `crom_remote_rule_t`) are fixed.
- **Values that will not grow** have no `size` and say so in their comment: a goal id (the 16
  bytes of ROS 2), a ticket, a transform, a parameter value (a new kind is a new function).
- Flags of options and schedules are read as bytes, 0 or 1.

In `crom-sys` this is one module, `sized` (reading by size over defaults; `Out` and
`OutList`, which never write past the caller's size; the macro `sized!`, which also accepts
fields added in a later minor: a caller with the size of 1.0 stays valid).

**Rules of 1.x.**
- Fields only at the end of a structure; enumerations only gain values; functions are never
  removed nor change signature (a new one takes another name).
- A minor version adds its line to `docs/formats.md` (1.1 to 1.6 so far), and a test of
  `crom-sys` checks that the newest version has its line.
- The layout of the structures is pinned by `crom-sys/abi/layout.txt` (`abi 1.x`, then
  `struct size align` and `struct.field offset size`). A test writes it by reading the
  structures from `crom.h`, generating a C program with `sizeof` and `offsetof` and compiling
  it; there is no hand-kept list. Within 1.x the test accepts only additions: new structures,
  fields at the end, new functions. `CROM_ABI_LAYOUT=write` (through `tools/cargo.sh`)
  rewrites the file. Rust compares `size_of` and `align_of`. The file is installed as
  `share/crom/test/abi_layout.txt` and each binding that declares the structures again
  compares itself with it: Python its `ctypes` offsets, Ada with `Crom.ABI_Layout` and
  `'Position`, TypeScript its koffi structures. C++ uses `crom.h` directly.
- A change to the interface updates the five bindings in the same change.
- A binding checks the version before any other call and reports a mismatch as a clear
  error.

**Why.** Before the layout file, the C interface was described by hand four times (Rust
`repr(C)`, `crom.h`, `ctypes`, Ada) with no test comparing them; a field added in one place
would have corrupted memory in another language silently. Freezing before the evidence for
certification (C-1, C-2) makes that evidence cover the final interface, and a 1.0 that every
later 1.x keeps running is what a robot whose programs come from several builds needs. The
cost, touching every structure once in five languages, was the cheapest it would ever be.

**Rejected.** Strict equality of versions after 1.0 (every new field would break every
program built before). A size argument per call instead of a field per structure (one more
argument in hundreds of calls, and lists would still need their step).

**Status.** Implemented: 1.0 is the frozen interface, and the current minor is in
[formats.md](formats.md). The formats of the store, of the files of a domain and of what
crosses the network follow their own rules, written in `docs/formats.md` as the promise of
1.0 (5.15).

### 15.4 Errors across the boundary (D-43, D-120)

On failure a function returns its status and stores a text that describes the failure;
`crom_last_error()` returns that text. The text is kept per thread, so a caller reads it on
the thread that made the call.

That is not enough for a caller that waits on one thread and handles the failure on another.
Node does exactly this: a waiting call runs on a thread of the libuv pool and JavaScript
continues on the event loop, where the pool thread's text cannot be read. So the calls that
wait take a final `char ** error`, which may be `NULL`: on failure it receives the same text
as `crom_last_error()`, to be freed with `crom_string_free`; on success it is set to `NULL`.
The calls are `crom_client_ask`, `crom_action_client_ask`, `crom_mode_request_wait`,
`crom_asked_wait` and `crom_bridge_next`. C++, Python and Ada pass `NULL` and read the error
on their own thread.

**Why.** The text of an error is the core's, written once; before this, the TypeScript
binding rebuilt a reason from the status code. The out parameter costs no new `unsafe`: the
pointer is checked in the block each function already had, and a safe helper writes it.

**Rejected.** `_why` variants of the waiting functions (four duplicated functions and eight
`unsafe`). A `crom_last_error_take()` called inside the same asynchronous call (koffi does
not chain calls on one pool thread).

**Rules.**
- One rule in the header: calls that wait carry `char ** error` last. A new waiting call
  follows it.
- Bindings turn every status into the language's error with the core's text; they do not
  write their own messages for failures the core reports.
- An uncaught `crom::Error` is printed cleanly by the hook that `init` installs (D-129);
  bindings and examples do not add a filler `try`.

**Status.** Implemented.

### 15.5 Everything in the core: what the language libraries used to do (D-88)

D-88 is the audit that turned the rule of 15.1 into code. It found ten things that the C++,
Python and Ada libraries each did on their own. The table gives where each lives now; it is
the reference for "where does this kind of thing go".

| What the bindings did | Where it lives now |
|---|---|
| Sample age and `get_fresh`, measured with the system clock (`system_clock`, `time.time_ns`, `Ada.Calendar`) | The core, with the domain clock: `crom_in_take_fresh`, `crom_sample_age`, and later `crom_in_fresh` (the freshness rule `io::fresh`, the same one `In::get_fresh` uses) |
| `ask` for actions: the same state machine in C++ and Python (poll every 2 ms, feedback, 50 ms slices, `stop` on timeout) | `crom_action_client_ask` |
| Service waits (`call_wait`; Python re-implemented `ask`) | `crom_client_call_wait` and `crom_client_ask`; waits in the core wake on a stop request (D-129) |
| Sequences: the loop of stages, `lead`, `begin_within`, transitions and stop built in C++ and Python; absent in Ada | The core runs activities and loops and calls the steps through callbacks: the shape of the C interface of D-87 |
| `Rate`: three copies of the missed-tick arithmetic (Ada's failed below about 0.47 Hz) | `crom_rate_*` over the core's `rate.rs` |
| `Throttle` (C++ only) | The core: logging limited by key and period, `crom_throttle_*` |
| Schedule validation and Hz-to-period conversion, already diverging; the interface masked zeros with `max(1)` | `crom_schedule_hz`, `crom_schedule_every`, `crom_schedule_check`, `crom_schedule_set` (`Schedule::validate` in the core). Languages build and ask; an invalid schedule is `Error::Argument` |
| The text protocol of remote remapping, split in each language (Python capped waits at one day, C++ turned a negative wait into 0, Ada rejected it) | Structures owned by an answer: `crom_remote_component_t`, `crom_remote_port_t`, `crom_remote_change_t` inside a `crom_remote_t` freed with `crom_remote_free`; rules go in as `crom_remote_rule_t` pairs. The core judges names and waits. Ada's `Remap (Node, "a:=b c:=d")` became `Remap (Node, Port, Topic)` or a list of `To_Rule` |
| A NUL in a log message: Ada wrote a space, C++ truncated, Python rejected | `crom_log_n` (text with length) and one rule in `Logger::log_bytes`: a NUL shows as a space, on the console and in `/rosout`; bytes that are not UTF-8 show as U+FFFD |
| UTF-8 validation of CDR strings, hand-written in C++ and Ada | `crom_cdr_text` over `crom_idl::cdr::text`: UTF-8 with no NUL, for both directions and for every decoder including the dynamic one of tools and gateway. Python uses the language's strict codec, checked against the same cases (`crom-idl/tests/data/text_cases.txt`, installed next to the fixtures) |

D-118 (mechanism I, "boundaries") continued the same work: one wait rule in the interface,
one source of option defaults, `crom_mode_request_wait` instead of a loop per binding, one
seconds-to-nanoseconds conversion in Python (`_lib.ns`, saturating: `inf` is
`CROM_WAIT_FOREVER`), and the layout file of 15.3.

**Why.** Each row was either a bug already (the clock, the low-rate `Rate` in Ada, strings
with a NUL accepted on read) or two answers to one question waiting to become one.

**Rules.**
- Timing uses the domain clock, and only the core reads it.
- The interface returns structures, never a text for each language to split.
- Logging never fails because of its content.
- CDR strings are UTF-8 with no NUL everywhere.
- Before writing a helper in a binding, look for the core function; if there is none, add
  it to the core.

**Status.** Implemented (all ten). Still planned from D-118 mechanism I: `crom_component_run`
(the single-component cycle loop only in the core, with `Component::run` as sugar over the
activity engine), `crom_span_*` (named spans of a step through C), and the `_positive_ns`
check of stage times.

### 15.6 Rust, C++ and Python (D-43)

**Rust.** The crate `crom` is the public API of the core and the reference for the other
languages. Message types are generated at build time by `crom_idl::rust` (from a `build.rs`,
or once per interface package in the companion packages, D-118): a struct per type, its
constants, the default values of the `.msg`, direct encoding into shared memory, and a view
type (`TView`) that borrows strings and byte buffers from the sample.

**C++.** `crom_cpp` is a set of C++17 headers over the C interface; it has no compiled
library of its own. Message types are generated by `crom generate cpp` from CMake as
`<package>::<Name>`. They coexist with the `rosidl` types of ROS 2
(`<package>::msg::<Name>`) because the names do not clash, so one program can include both.
An output encodes directly into the shared-memory slot (`crom_out_set_with`, a fill
callback that is called again if the slot has to grow).

**Python.** `crom_py` is pure Python over `libcrom_c` with `ctypes`. Message classes are
built on demand from a JSON description of the type that the core gives
(`crom_describe_type`: fields, constants, default values and the type hash).

**Common verification.** The message code of each language is checked against the same
fixtures: 800 messages of 300 types serialised by ROS 2, every truncation of each one, and
corrupted copies. In C++ the test runs under AddressSanitizer and UBSan. The fixtures are
produced with `tools/gen_cdr_fixtures.py` from `rclpy`; new types are appended with their
own random generator so that existing fixtures do not change.

**Why.** `ctypes` instead of PyO3 changes the original D-16: PyO3 would have forced the
packaging of dozens of crates for the buildfarm, which builds without network (D-30); with
`ctypes` the package is pure Python and installs like any ROS 2 Python package. Building
the Python classes from the core's description means there is no generated Python to go
stale and the hash is always the installed type's. C++ headers keep `crom_cpp` free of ABI
concerns of its own: the only binary boundary is the C one.

**Rejected.** PyO3 (packaging cost). `cbindgen` (build dependency). Reusing the `rosidl`
C++ structures as CROM's own C++ types: it would tie `crom_cpp` to the ROS 2 serialisation
libraries; instead the two type families coexist and convert (D-93, D-128 part 4).

**Rules.**
- A decoder never crashes or reads out of bounds on a truncated or corrupted message: it
  reports a message error. Every codec passes the common fixtures.
- `crom_cpp` does not depend on ROS 2 serialisation libraries and includes nothing from
  ROS 2 unless the program includes a `crom/ros/...` header itself.
- The Python choice is to be revisited only with measurements.

**Status.** Implemented.

### 15.7 Ada (D-45, D-126)

`crom_ada` (Ada 2012, built with the GNAT and `gprbuild` of the distribution; this closed
A-26) has three layers: a thin private binding (`Crom.C`), the API (`Crom`, with
`Component`, `Options`, `Sample_Info`, `Rate` and one exception per failure class:
`Argument_Error`, `Name_Error`, `Domain_Error`, `Type_Error`, `Type_Mismatch_Error`,
`Too_Large_Error`, `Message_Error`, `Shm_Error`, `IO_Error`, `Internal_Error`, and later
`Unanswered_Error`, `Would_Block_Error`, `Transform_Error`), and generics instantiated with
the generated message packages. It is a static library and uses no Ada tasks.

The style is: generics over the generated packages, no callbacks in the user's code, and
anything that waits only outside a step.

| Package | What it gives |
|---|---|
| `Crom.Topics` (generic over a message type) | `Input` and `Output`: `Connect`, `Get`, `Get_Fresh`, `Set`, `Updated`, `Wait`, generic `Drain`, `Remap`, `Remap_When_Ready`, `Close` |
| `Crom.Activities` (D-87) | activities, `Shared`, `Mailbox`, and the generic `Guarded_States` (D-98) |
| `Crom.Services` (generic over request and response) | server `Take` / `Reply` / `Answer_All`; client `Ready` / `Call` / `Answer` / `Ask` |
| `Crom.Parameters` | declared parameters |
| `Crom.Actions` | action server and client |
| `Crom.Tf` | transforms |
| `Crom.Remote`, `Crom.Manage`, `Crom.Clock`, `Crom.Generic_Topics` | remote remapping, observing and managing, the domain clock, CDR bytes by type name |
| `Crom.Glue` (private) | what the packages share to talk to C, including a pair of generics for the CDR of services and actions (measure and write; read what is lent) |

Ada keeps `Connect`, overloaded by `Input` and `Output`, where the other languages say
`connect_in` and `connect_out` (D-130). Its shutdown request is `Crom.Request_Shutdown`,
because `Shutdown` is already a lifecycle transition (D-129).

Message code comes from `crom generate ada` (`crom_idl::ada`): one child package per type
(`Sensor_Msgs.Image` with `type Message is record ...`, constants, defaults, `Type_Name`,
`Type_Hash`, `Encode`, `Decode`). Strings are `Unbounded_String`, sequences
`Ada.Containers.Vectors`, fixed arrays are arrays, `uint8[]` is `Crom.Bytes.Buffer` (copied
in one piece). Reserved or clashing names get a suffix (`String_Msg`, `_Field`, `_Const`,
`_Pkg`). Every installed type compiles without warnings.

Build: `crom_ada.gpr`, invoked from CMake (`gprbuild`, installed with `gprinstall` into
`include/crom_ada`, `lib/crom_ada`, `share/gpr`). The package is skipped with a warning if
there is no `gprbuild` or in a conda build (`CONDA_BUILD`); `CROM_REQUIRE_ADA` turns the
warning into an error, which CI uses. A package that uses it checks `crom_ada_AVAILABLE`
and calls `crom_ada_add_executable(<name> <main.adb> TYPES ...)`. Environment hooks set
`GPR_PROJECT_PATH` (in `crom_ada`) and `LIBRARY_PATH` (in `crom`).

**Why.** Ada is used in critical systems, which is the audience of CROM; it was also the
proof that a language can be added over the C interface without touching the core. Parity
(D-126) was required so that "five languages" means the same features in each: with
services, parameters, actions and TF, Ada has the same examples as the others.

**Rules** (each comes from a defect found):
- Compile with `-gnatVcdimoprst`, not `-gnatVa`: full validity checking rejects NaN and
  infinities, which are legitimate values in a message (a laser scan carries them). A test
  holds the bit patterns.
- Never pass to C an access to a nested subprogram, or to one of a generic instantiated
  inside a subprogram: GNAT then places code on the stack and the program needs an
  executable stack. The functions that C calls exist once, at library level (`Crom.Calls`,
  and `Guarded_Call` in `Crom.Activities`), and dispatch through a tagged type.
- The external variable of the project file is `CROM_ADA_OUT`, not the default
  `<PROJECT>_BUILD` that `gprinstall` uses.
- Shared code between Ada packages goes to `Crom.Glue`; no copy per package.
- In the tests of `crom_examples`, the set `ADA_HAS` states what Ada has; the languages of
  each test are derived from it.

**Status.** Implemented, including `wstring` (D-128). Limits that remain: `Get` copies the
message (no views); neither the Ravenscar profile nor SPARK is checked; it is optional in a
build and not published in the conda packages; it is not promised on platforms without
GNAT.

### 15.8 TypeScript (D-120)

TypeScript is the fifth language, built with the same criteria as Python and Ada: the C
interface is its only access to the core, the binding only adapts, and it has the same
examples and cross-language tests. It was chosen with two planned consumers in mind, an
operator console in the browser and servers for AI agents (see D-125 and the planned
consumers in the chapter on extending CROM).

**How it calls `libcrom_c`.** Node (20 or newer) with koffi, a runtime foreign-function
library with structures and asynchronous calls.

**Rejected** for the call mechanism: an N-API addon in C (fastest and with no third-party
code, but one binary package per platform and one more layer of C to maintain); Deno or Bun
with their own FFI (robotics users of TypeScript are on Node: `rclnodejs`, Foxglove);
WebAssembly (it cannot reach shared memory or futexes).

The design, point by point:

1. **Two packages.** `@crom/types` is pure TypeScript with nothing native, valid in a
   browser: the CDR codec, the message types that `crom generate ts` produces, the codec of
   CROM's text records (`crom_core::record`), names, durations and units, and the types of
   the versioned `--json` answers. `@crom/node` is the Node binding to `libcrom_c`
   (components, topics, cycles, services, actions, parameters, TF, remapping, modes,
   observe and manage, the clock); it depends on the first. Generated code imports only
   `@crom/types`.
2. **No CROM thread ever calls JavaScript.** A callback invoked from another thread would
   stay blocked until Node's event loop attends it, which is exactly what a core thread
   must never do. So TypeScript has no C callbacks: cycles are driven from JavaScript, and
   whatever waits (the next cycle, data, a reply) is an asynchronous koffi call in the
   libuv pool that returns a Promise. The step runs on the event loop; a slow step only
   misses its own deadline, which is reported as everywhere, and never stops a core thread
   or another component. Consequence: no real time and no `Guarded` in TypeScript, as in
   Python (one interpreter thread); `crom check` warns by language when such a component is
   in a critical chain.
3. **One contract for introspection and management: the existing one.** The `--json`
   answers of the CLI (version 1, in `docs/formats.md`) are the shape of management data.
   Their types are in `@crom/types`, so a browser understands them with nothing native.
   When something live is needed that the CLI does not give, it is done once in the core,
   through the C interface, and the CLI uses it too. D-123 and D-125 applied this rule
   (`crom_observe_*`, `crom_system_view`).
4. **No network when building and no foreign binaries** (D-30, D-114). koffi 3.5.1 (MIT)
   carries its source and the N-API headers; its pinned tarball, with a checksum, is in the
   repository and colcon compiles it. No npm at build time, no precompiled koffi packages.
   Node comes from the rosdep key `nodejs` (or `nodejs` from conda-forge). Like Ada, the
   package is optional: without Node it is skipped.
5. **Asynchronous calls do not stop Node.** Verified before committing to the design: a
   300 ms blocking call made with koffi's `.async` lets the event loop keep running.
6. **One bridge per TypeScript cycle.** `crom_cycle_begin` does more than wait for time: it
   serves transitions and parameters, does the between-cycles work of the ports, and waits
   for lockstep, hand-overs and the data of an input. A separate "wait for the next cycle"
   call would duplicate that or get it wrong. So a core thread does `begin` and `end` like
   any cycle, untouched, and when a step is due it waits for JavaScript:
   `crom_bridge_next(bridge, &tick, &error)` blocks in the libuv pool (it waits on a
   condition and touches none of CROM's per-thread state) and returns the tick: step,
   transition or stop. JavaScript runs the step on the Node thread and answers with
   `crom_bridge_done(bridge, status)`, which does not wait (for a transition, the status
   says whether it is accepted). The cycle thread then does `end` or `transition_done`.
   The functions are `crom_bridge_start`, `crom_bridge_next`, `crom_bridge_done`,
   `crom_bridge_stop`, `crom_bridge_destroy`. Deadlines, lockstep, hand-overs, transitions
   and the per-cycle input snapshot are the same as in every language, because the snapshot
   lives in the ports, not in the thread.
7. **The TypeScript compiler is carried in the repository.** The Node of the distribution
   is built without TypeScript support, there is no rosdep key for `tsc`, and TypeScript 7
   is a compiled program with per-platform binaries. The `typescript` 5.9.3 tarball
   (Apache-2.0, pure JavaScript) is in the repository and colcon compiles with it.
   Rejected: writing the library in JavaScript with JSDoc types and stored `.d.ts` files;
   asking for a new rosdep key (slow, and not on every platform).
8. **Finding installed packages.** ESM imports ignore `NODE_PATH`, and colcon installs each
   package in its own prefix. So the packages are also compiled as CommonJS, which
   `require` finds through `NODE_PATH` (set by the environment hook of `crom_ts`), and an
   ESM program imports them all the same. `@crom/types` is also built as ESM for the
   browser. Both colcon layouts (isolated and merged) must work.
9. **Verification.** `@crom/types` passes the common CDR fixtures with none skipped and
   rejects every truncated message. `@crom/node` checks the ABI version and the layout
   against `abi_layout.txt` when it loads the library, and turns C errors into exceptions
   (`CromError`) that carry their status.
10. **Services, actions, parameters, TF, remapping, modes.** A service server uses `take`
    and `reply` in the step, without waiting; a client has `ask` (a Promise over
    `crom_client_ask`) and `call` / `answer` for use inside a step. A handle is used by one
    call at a time: `ask`s queue in JavaScript, other calls are rejected with `WouldBlock`
    while one is in flight, and `close` waits for them. Actions: a single-goal server
    (`goal`, `started`, `stopRequested`, `feedback`, `succeed`, `abort`, `canceled`,
    `accept`, `whenBusy`) as in Python; a client with `send`, `feedback`, `result`, `busy`,
    `stop` and `ask`. The feedback callbacks of `ask` are called by the core on the libuv
    pool thread (not a CROM thread), and koffi passes them to the Node thread. Parameters:
    `component.param(name, default, {description, readOnly, range, type, required})`;
    integers are `bigint` as in messages, a `number` is a double. TF: `tf()`,
    `tfBroadcaster()`, `Transform` with the core's maths. Remapping: `Input.remap`,
    `Output.remap`, and `remote.ports` / `remote.remap` / `remote.reset`, which are
    synchronous so that the error arrives whole. Modes: `modes()`, `set` without waiting,
    `outcome`, asynchronous `wait`, `status`, `history`. A `Component` closes what it
    created, and open ones are closed on exit. An input of a run is used only in its steps
    (otherwise `WouldBlock`). Because TypeScript steps run on the Node thread,
    `crom_in_step()` does not see them, so the binding itself applies the rule "do not wait
    inside a step" where the core cannot. Signals are taken by the core (D-129); a program
    with its own Node listeners does not call `init` and passes `handleSignals: false`.
11. **`crom generate ts` writes only types, nothing that runs.** The codecs already come
    from the core's description of the type (`crom_describe_type`), with the hash of the
    installed type; generated CDR code would duplicate that and could go stale. What
    TypeScript lacks is the static type. `crom generate ts --out <dir> (<types>... |
    --all)` writes one `crom-types.d.ts` that augments the empty maps of `@crom/types`
    (`Messages`, `MessageConstants`, `Services`, `Actions`), keyed by the ROS 2 name, for
    example `'std_msgs/msg/Header': { stamp: Messages['builtin_interfaces/msg/Time'];
    frame_id: string }`. There are no namespaces of its own, so nothing clashes. The API
    does not change: `connectOut('/chatter', 'example_interfaces/msg/String')` gives
    `Output<{data: string}>` if the type was generated and an untyped `Message` if not, so
    a program works without generating anything. `set`, `reply` and `feedback` accept a
    `Draft<T>` (missing fields take their defaults, nested too); what is read is the whole
    `T`. `MessageOf<'pkg/msg/X'>` names a type. Mapping: 64-bit integers are `bigint`,
    other numbers `number`, `uint8` / `byte` / `char` arrays and sequences `Uint8Array`,
    `wstring` a string (D-128). In colcon, `crom_ts_add_program(<name> <main.ts> TYPES
    <types>...)` generates at configure time and on every build; a type that does not exist
    stops configuration with its reason.
12. **The types of the `--json` answers have one source, in Rust.** The shape of each
    answer is declared once next to the answer (`Shape`: an object with fields and types,
    list, text, integer, number, boolean, optional, one of several texts), in
    `crom::system`. `Answer::shape()` is mandatory, and in debug builds an answer that does
    not match its shape stops the program, so every `--json` test checks it. `crom generate
    ts --answers` writes the TypeScript interfaces from the shapes; the result,
    `answers.ts`, is stored in `@crom/types` (a browser cannot run `crom`), and the test
    `crom_ts_answers` fails if the stored file is not what `crom` writes now. Known limit:
    nanoseconds since 1970 exceed 2^53 and a JavaScript number rounds them; a version 2 of
    the answers would give them as text.
13. **Lifecycle.** `run({start, onTransition})` as in Python: the component is managed
    only when there is code for the transitions. `component.state`, and
    `component.transition(name, code)` by hand over `crom_component_transition`: the code
    is called back on the Node thread for the duration of that call, so it cannot be
    asynchronous; what it throws is told to the core with `crom_transition_fail` and
    rethrown.
14. **Activities and groups.** In C both call user code from a core thread, which
    TypeScript cannot have. An activity is one of several named runs of the same component
    (`run({hz, name: 'fast'}, step)` over `crom_cycle_create_named` and its own bridge):
    each has its rate, its deadline and its line in `crom ps` (`/component:fast`), and all
    steps run on the Node thread one after another. There are no shared states or
    mailboxes: with one JavaScript thread a variable is enough. A group is `follow(leader)`
    without code; a follower's code goes in the leader's `onTransition` when the leader is
    TypeScript. `follow_with` is not offered: it would have to run on a core thread.
15. **The error text of calls that wait**: the `char ** error` rule of 15.4.

**Why.** Each point follows from two constraints: a core thread must never wait for an
interpreter, and the build must work offline with nothing precompiled. The bridge keeps the
cycle engine single (the same `begin` / `end` as every language) and the cost of a slow
JavaScript step confined to its own cycle.

**Rules.**
- No C callback into JavaScript from a CROM thread, ever. A feature that needs one is
  redesigned (as activities and groups were) or not offered, with its reason.
- `@crom/types` stays free of anything native and of anything Node-only.
- Changing a `--json` answer without changing its shape breaks a test; changing the shape
  requires regenerating `answers.ts`.
- An option the API accepts must be covered by a test that shows it takes effect
  (`onTransition` was once accepted and never called, and no test noticed).
- Nothing is downloaded at build time; a new dependency is vendored as source with its
  checksum, or not added.

**Status.** Implemented: components, topics, cycles, services, actions, parameters, TF,
remapping, modes, lifecycle, activities, groups, observe and manage, the system view, the
clock, installed types, `init` / `ok` / `why`, named stretches of a step (`cycle.span`, 8.15),
the whole configuration (D-146) and views asked in a step (D-151). Every example of
`crom_examples` that fits TypeScript has its version, and `docs/api-typescript.md` says what
TypeScript does not have and why. A worker of `@crom/node` stopped while it answers fails what
was in flight and lets the program go on. Not
offered by design: real time, `Guarded`, `Shared`, `Mailbox`, `followWith`, `whenQuiet`.

**Safety in TypeScript (Aud-11).** The safety features work in TypeScript through the core,
with tests: the options of a connection (`validFor`, `integrity`, `local`, `history`,
`fixed`, the capacity of an output), on an input `maxAge`, `getFresh`, `age`, `info`,
`drain` (every writer, as in every language) and `writers`; in `run`, `deadline`, `budget`,
`onMiss`, `onStale`, `onStuck` and `onDaemonLost`. `get()` takes the message, so `updated()`
says whether a newer one came. The examples `deadman`, `checked_talker`, `guarded_listener`
and `watchdog` exist in TypeScript and are in the tests of every language. TypeScript has no
real time, like Python, and `crom check` does not bound a chain through it. A topic can also
be read and written by the name of its type, as CDR bytes.

### 15.9 Parity of C++ and Python with Rust: views, writing once, `wstring`, `rosidl` structures (D-128)

D-128 closed the differences that remained between the languages for message handling. It
has five parts.

**Python writes once.** The Python encoder keeps large fields without copying them: byte
fields of 128 KiB or more, and numeric arrays that already have the wire shape (contiguous,
one dimension, same element type, little endian, for example a numpy array). If a message
has any such field, `Out.set` publishes with `crom_out_set_with`, and one module-level fill
function copies those fields once into shared memory; it is called again if the slot of the
topic has to grow, as in C++. Below the threshold the previous path is kept, because
lending has a fixed cost of about 3 µs. Measured: 1 KB and 5 KB messages unchanged at
4.3 µs; 1 MB from 1045 µs to 25 µs; a 9.8 MB RGB-D image from 15.6 ms to 0.74 ms. Services,
actions, `Shared` and `Mailbox` still go through `encode`.

**Views in C++.** A *view* reads a sample in place: strings and byte buffers point into
shared memory instead of being copied. The C++ generator emits `T::View` wherever Rust
emits `TView`: `std::string_view` for strings, `crom::cdr::Bytes` (pointer and size, with
`to_vector()`) for byte buffers, `Contained::View` for nested types; sequences of numbers
are copied, as in Rust, for alignment reasons; a type with nothing to lend has `using View
= T;`. `In<T>::view()` reads with `crom_in_latest`; inside a cycle it is the snapshot taken
at the start of the cycle.

**Views in Python.** `In.view()` also reads with `crom_in_latest`. Byte fields are
`crom.BytesView`, which reads like `bytes` and lends its memory through the buffer protocol
(PEP 688), always as a read-only `memoryview`. Strings and numeric arrays are copied. On
the next call on the input (`get`, `view`, `drain`, `remap`, `close`) the views are
released, and using one afterwards raises `ValueError`. If something built from a view is
still alive (a numpy array made with `frombuffer`), the input raises `crom.Error` and does
not go on; closing the input in that state does not destroy the handle either. Before
reporting "in use" the binding runs `gc.collect()` once, because CPython leaves the lending
wrapper in a reference cycle. With Python older than 3.12 the view is a read-only
`memoryview` without the in-use detection. A view can be republished as it is: an image
relay copies once.

**`rosidl` structures in typed ports (closes A-22).** A C++ program can use a ROS 2 message
structure directly as the type of a CROM port. `crom.hpp` includes `ros_convert.hpp`, which
includes nothing from ROS 2. The trait `detail::Wire<T>` is `T` for a CROM type, and for a
`rosidl` type the CROM type given by `CromOf<T>`, which exists only if the corresponding
`crom/ros/...` header (generated by D-93) is included. `connect_in<T>` and
`connect_out<T>` use the type name of that CROM type, so the topic, the graph type and the
type check are the same for everybody. `In<T>` decodes the CROM type and converts with
`to_ros`; `Out<T>::set` converts once with `from_ros` and encodes. `view()` gives the view
of the CROM type. A ROS 2 type without its header is rejected at compile time with a
message that says what to include. Example: `ros_types_cpp`, a velocity limiter without
`rclcpp`.

**`wstring`.** The wire format was verified against `rclpy` with two RMW implementations
before any code was written: a `uint32` with the number of UTF-16 code units, no
terminator, then each unit in 4 bytes (little endian, aligned to 4). In the five languages
the value is the language's ordinary string; on the wire it is UTF-16 in 4-byte units. A
bound `wstring<=N` counts UTF-16 units, which is what goes on the wire and what `rosidl`
counts. It is implemented in the dynamic codec (`Elem::WStr`), in the runtime and generator
of the five languages, and in the D-93 conversion (`std::u16string` to and from UTF-8). In
views it is copied. A decoder rejects a unit above 0xFFFF, half a surrogate pair, a NUL,
and a count larger than what is left of the message. With it the generator test covers
every installed type with none skipped.

**Why.** Large sensor data is where copies cost: four copies became one in Python without
penalising small messages. Views existed in Rust and in the C interface; exposing them was
adaptation only, with no new C. `rosidl` structures in ports let a ROS 2 program hand its
existing messages to CROM without writing the conversion; the cost accepted is the
field-by-field copy of D-93, the same a user converting by hand pays.

**Rejected.** Serialising with the ROS 2 typesupport directly into the slot: faster for
large messages, but it would make `crom_cpp` depend on `rosidl_typesupport_fastrtps_cpp`.
Leaving `wstring` documented as unsupported was the agreed fallback had the format been
unclear; it was not needed.

**Rules.**
- A view is valid until the next call on that input, in every language.
- A view is a read like `get()`: afterwards `updated()` is false. An input is read with one
  of the two, not both.
- In Python, a leak is preferred to an array pointing at memory that is no longer ours:
  never free what a live buffer still references.
- Thresholds that choose a path (128 KiB) are set by measurement and keep the simple path
  for small messages.
- Verify an external format against ROS 2 before coding it, and take the fixtures from
  `rclpy`.

**Status.** Implemented (all five parts). Views are not offered in Ada or TypeScript.

### 15.10 Observing and managing other components from the C interface (D-123)

A program can look at and act on components other than itself, in any language. The core
modules are `crom::observe` and `crom::manage`; nothing new is measured, the C interface
exposes what the core already reads for `crom ps` and `crom top`.

1. **A component.** `crom::observe::component(domain, node)` gives its lifecycle state, the
   cause if a reaction took it out of work, whether its step is stuck, its process, and its
   cycles (the words of its status page: rate, held samples, deadlines, the lock waits of
   D-98). For a component of another machine it gives what that machine's picture says
   (D-95).
2. **A topic without subscribing.** `TopicWatch` gives the live writers, the age of the
   last message, and the rate between one look and the previous. It reads the store's
   bookkeeping and does not take a reader seat, so watching does not count against the
   topic's reader limit and costs the writers nothing. The rate needs two looks, which is
   why it is an object that is kept. `observe::measure` is the single measurement, also
   used by `crom top`.
3. **Asking without waiting.** A transition or a parameter change of another component
   returns a request object with `outcome()`: nothing yet, done, or why not (with the
   "withdrawn" and "in progress" cases of D-108 and D-121). A thread of the request does
   the work, as for a mode request. So a step can, for example, limit another component's
   `max_speed` without waiting. Types: `crom::manage::Manager`, `Asked`, `Answer`. The
   helper component that parameter calls need (`/crom_cli_manage_<pid>`) is created only if
   parameters are requested.
4. **The whole picture of a machine** was designed as an owned C answer and not exposed
   through C at this point; the system view of D-125 (`crom_system_view`) later covered it
   with the `--json` shapes.

In C these are `crom_observe_*`, `crom_topic_watch_*` and `crom_request_*` (twelve
functions and three structures), plus `crom_asked_wait` for a caller that wants to wait.
Per language: C++ `observe`, `topic_watch`, `manager`, `ParamSetting`; Python
`crom.manage`; Ada `Crom.Manage`; TypeScript `observe`, `topicWatch`, `manager`
(`transition`, `setParameters`, `AskedRequest`). The example is `supervisor`, in every
language. The CLI is built on the same functions (`crom ps`, `crom param set`, `crom
lifecycle set`).

**Why.** Supervisors, operator tools and the web console need this, and before
D-123 only Rust could do it. Putting it once in the core closed what D-118 had left open
("remote parameters and lifecycle in C").

**Rules.**
- Everything here is called outside a step, except asking and looking at `outcome()`.
- Observing never becomes a reader of the topic and never adds a node to the ROS 2 graph
  unless parameters are requested.
- The CLI and the bindings use the same core functions; a new management capability is
  added there first.

**Status.** Implemented.

### 15.11 The parity rule (D-43, D-126, D-128)

The five languages offer the same features with the same names, adapted only where the
language requires it. Parity is enforced by examples and tests, not by intention:

- `crom_examples` (its own repository) holds the same example in every language, named
  with a suffix: none for Rust, `_cpp`, `_py`, `_ada`, `_ts`.
- The examples are the interoperability tests. For each feature, every pair of languages is
  run against each other (a talker in one, a listener in another; a server in one, a client
  in another), and each language is run against real ROS 2 nodes in both directions.
- A feature ships with a runnable example in each language, in the same change, and that
  example enters the all-languages test.
- Where a language lacks a feature, the test states it explicitly (`ADA_HAS`, the reduced
  TypeScript set), so that a gap is a visible line of code and not an omission.
- Names are the same across languages unless a language's convention forbids it: reading
  is `connect_in*` and writing `connect_out*` (`connectIn` / `connectOut` in TypeScript,
  overloaded `Connect` in Ada; D-130); the program lifecycle is `init`, `ok`, `why`
  (D-129).
- Each language has its guide (`docs/api-rust.md`, `api-cpp.md`, `api-python.md`,
  `api-ada.md`, `api-typescript.md`, `api-c.md`), updated in the same change.

What is deliberately different:

| Feature | Rust | C++ | Python | Ada | TypeScript |
|---|---|---|---|---|---|
| Real-time steps | yes | yes | no (interpreter) | yes | no (interpreter) |
| `Guarded<T>` (D-98) | yes | yes | no: uses `Shared` / `Mailbox` | yes | no: one thread, a variable is enough |
| Views (zero-copy read) | yes | yes | yes (byte fields) | no | no |
| Group follower with code (`follow_with`) | yes | yes | yes | yes | no: code goes in the leader's `onTransition` |
| `rosidl` structures in typed ports | by conversion | yes | not applicable | no | not applicable |

**Why.** Users choose a language per component (a controller in C++ or Ada, a tool in
Python or TypeScript) and must find the same model in each. Testing every pair is what
proves that the generated codecs and the adapted semantics really are the same.

**Rules.**
- No feature is merged in one language only. If it cannot be done in a language, the
  reason is written in this document and in that language's guide.
- A rename is done in every language at once, without a deprecated alias while there are
  no released users, and is reviewed by hand: a mechanical rename catches unrelated names
  and misses indirect uses.
- An example is small, uses `init` + `ok`, and has no filler error handling.

**Status.** Implemented for Rust, C++, Python and Ada. Partly implemented for TypeScript
(examples missing, see 15.13).

### 15.12 Adding a new language (D-16, D-45, D-120)

A new language needs, in this order:

1. A way to call `libcrom_c` that needs no network at build time and no precompiled
   binaries (D-30, D-114), and that is optional in a build if its toolchain is not in every
   target distribution (as Ada and TypeScript are).
2. A check of `crom_abi_version()` against the version it was written for, and of its
   structure declarations against `abi_layout.txt`.
3. One error type per status class, carrying the core's text.
4. A message path: either a generator in `crom-idl` (`crom generate <language>`) or classes
   built from `crom_describe_type`; in both cases the codec passes the common CDR fixtures,
   every truncation and the corrupted copies. Types keep their ROS 2 names.
5. A decision on threads: may a core thread call code of this language? If yes, callbacks
   are wrapped so that nothing crosses the boundary (C++, Python, Ada). If not, the bridge
   of D-120 is used.
6. The adaptation of each feature, with no logic of its own, and the examples with the
   language's suffix in `crom_examples`, added to the all-languages tests against every
   other language and against ROS 2.
7. A guide `docs/api-<language>.md` and its column in `docs/extending.md`.
8. A statement of what the language cannot have (real time, `Guarded`, views) and the
   corresponding warning in `crom check` for critical chains.

**Rules.**
- A new language adds no function to the C interface for its convenience unless the
  function is useful to all (the `char ** error` parameter is the model: it served
  TypeScript and is one rule for everybody).
- If the new language needs logic the others have in the core, it uses the core's; if the
  core lacks it, it is added to the core.

**Status.** The procedure has been followed twice (Ada, TypeScript). No further language is
planned for 1.0.

### 15.13 Planned work for languages and the C interface

Done from this list: safety in TypeScript (Aud-11, 15.8), the TypeScript examples and guide
(D-120), the simplicity audit group B (D-136, 15.14) and the freeze of the C interface
(Aud-23, 15.3). What remains:

- **From D-118 mechanism I:** `crom_component_run`, `crom_span_*`, the `_positive_ns`
  check. Each is a new function of a minor version now (15.3).
- **From D-125:** the C interface of `crom-formats`, the change counter of `crom::inspect`
  in C, and lockstep in C are postponed until an extension asks for them (see D-125).

### 15.14 Simplicity, group B: what a beginner writes, the same in every language (D-136)

**What.** An audit of what a beginner must know (the guide and the API of the five languages)
found API differences that needed a decision before the freeze. All of them were made, in the
five languages at once, without aliases for the old names (there were no users yet, as with
D-130), and renames limited to the repositories of CROM and of its testbed:

- **Waiting without a rate (B-3).** A listener waits for data (`In::wait`) and a server for
  requests (`Server::wait(timeout)`, C `crom_server_wait`): refused inside a step, where a
  server is polled with `serve`. The examples `listener` and `add_two_ints_server` of every
  language wait instead of having a rate. In TypeScript `Server.serve(answer)` and
  `Input.wait` are asynchronous; while a wait uses a handle in the pool, other calls on it are
  refused, as a C handle is used by one thread at a time.
- **Message types generated in Rust (B-5).** Rust programs use companion crates
  `crom_<package>` generated once per interface package (`crom generate rust --package`),
  installed in `share/crom_<package>/cargo`, with the names of ROS 2 (`use
  crom_std_msgs::msg::String;`); they may also rename them to the ROS 2 crate names. The
  hand-written types live in `crom::testing::msg`, for the tests of the core (7.5).
- **Refusing a transition (B-6, B-7).** In Rust `Err(crom::refuse("why"))` refuses and any
  other error fails (9.6), as `false` and an exception do in C++ and Python; `run_managed`
  needs no `managed(true)`, and a plain `run` still offers no lifecycle services.
- **One default time for calls (B-12).** A service call waits 5 s when no time is given and
  an action 60 s, one value each in the core (`crom::SERVICE_TIMEOUT`,
  `crom::ACTION_TIMEOUT`; C `crom_service_timeout()`, `crom_action_timeout()`) from which every
  language takes its default. In Rust, `ask(&request)` and `ask_within(&request, timeout)`.
- **A schedule is a value (B-13).** `Schedule::hz` and `every` give a schedule; a rate that
  makes no sense is said by `run` (8.2).
- **Logging in Rust like the others (B-14):** `component.info()`, `warn`, `error` and the
  rest, with a logger of the component made the first time (one writer of `/rosout`).
- **One name per concept (B-15),** the one most languages used (`cycle.number()`,
  `namespace()`...). Kept and documented: the differences the language imposes (no
  overloading in Rust, reserved words in C++, Ada and Python, no time type in TypeScript) and
  the idiomatic ones.
- **No empty boilerplate (B-16, B-22, B-23, B-24).** C++ `run(schedule, step)` without
  `crom::Inputs()` when there are no inputs; `Shared` and `Mailbox` take the size of the
  largest message of their type, and only a type without one asks for a size, with an error
  that says why (`crom::types::room`, C `crom_type_room`); `crom generate ada` generates the
  package of each type already instantiated; every CMake target is under `crom::`
  (`crom::crom`, `crom::c`, `crom::<package>`).
- **The guide (B-8, B-9)** in two parts, "what you know from ROS 2" and "what CROM adds", and
  a table of ROS 2 words and their CROM counterparts (`docs/ros2-to-crom.md`).

**Why.** Services and actions, and everything else, are judged by how little the programmer
writes (3.2). A difference between languages that the language does not impose is a cost
for nobody's benefit.

**Rejected.** Keeping old names as deprecated aliases (no users yet). For refusing in Rust,
a `Result<bool, Error>` (it would force the step to return a `bool` too, or split one closure
in two) or a transition object with `refuse()`: `crom::refuse` changes no signature. For
Rust types, a `build.rs` in every crate generating from the installed definitions (companion
crates are generated once, as for C++, Ada and TypeScript). 5 s for actions (it would cancel
any long goal, such as navigation).

**Status.** Implemented in the five languages.

### 15.15 Components written as classes (D-157)

**What.** A programmer from ROS 2 writes a node as a class: its state in members, its work in
methods. CROM takes such a class as it is, next to the style with closures, which stays:

```cpp
class Motor : public crom::Component
{
public:
  Motor() : crom::Component("motor") {}
  void step(crom::Cycle & cycle) override {...}                 // what each cycle does
  bool on_transition(crom::Transition t) override {...}        // optional
};

Motor motor;
motor.run(crom::Schedule::hz(10.0));    // or with crom::Inputs(...)

crom::Loop main_loop("main_loop", crom::Schedule::hz(500.0));
main_loop.add(motor);                   // .hz(), inputs... as with a closure
main_loop.add(sensor, [&](crom::Cycle & c) {...});
crom::run(main_loop);                   // loops of the process (D-124)
```

**How.**

1. **C++.** `crom::Component` has `virtual void step(Cycle &)` and `virtual bool
   on_transition(Transition)` (accepts by default), and a virtual destructor. `run(schedule
   [, inputs])`, `Sequence::add(component [, inputs])` and `Loop::add(component [, inputs])`
   call them; each one only hands the existing overload a closure, so there is no second
   path. Since D-174 (8.31) the class says how it runs with `schedule(s)` in its constructor,
   an activity with its name, and `run(schedule)` is `schedule(s)` + `run()`. The step of an activity may be a method too: `count_.step(this, &Node::count)`
   (with ports first, if any), and so may the step of a stage, when one component has
   several steps in several loops: `rt.add(controller, &Controller::cycle_rt)`, or a method
   of another object for that component, `rt.add(sensors, *this, &System::sense_rt)` (the
   stage stays the component's in `crom ps`; inputs go after the component). The compiler
   checks that the method is of the class of the component, or of the object; what it
   returns is not used.
2. **A class without a step.** `add()` knows the class, and does not compile one that does not
   override `step()`. `run()` cannot know it: the base `step()` throws `component 'x' has no
   step`, which ends the run at its first cycle.
3. **Its transitions and the services of ROS 2.** By D-136, code for the transitions makes a
   component managed, and a managed one offers the services of a ROS 2 managed node. In a
   loop or sequence `add()` sees whether the class overrides `on_transition()` and follows
   that rule. `run()` cannot (C++17 has no way to tell there whether a virtual function was
   overridden), so a class always takes part in its transitions, and offers the services only
   when its schedule says so (`Schedule::lifecycle_services(true)`) or when it does not start
   active. A beginner's class adds nothing to the graph of ROS 2.
4. **`lifecycle_services` in every language.** The choice the core always had
   (`Schedule::lifecycle_services` in Rust) is now in the C interface (`crom_schedule_t`
   field `lifecycle_services`, `crom_lifecycle_services_t`: by the rule, offered, not offered;
   ABI 1.8, in the padding of the struct, which keeps its 112 bytes), C++
   `Schedule::lifecycle_services(bool)`, Python `run(lifecycle_services=)`, Ada
   `Schedule.Lifecycle_Services` and TypeScript `lifecycleServices`.
5. **Python.** The same: a subclass of `crom.Component` defines `step(self, cycle)` and, if it
   wants, `on_transition(self, name)`; `run(hz=10)`, `Loop.add(node)`, `Sequence.add(node)` and
   `crom.run(loop)` take it without a step. Python can see the methods, but follows the rule of
   point 3 so that both languages say the same.
6. **Rust, Ada and TypeScript** keep their own idioms: a struct that owns its component and
   whose methods are called by the closures (Rust), a type derived from `Crom.Component` with
   its primitives in a package and handlers that call them (Ada), a class that extends
   `Component` whose methods are given to `run` (TypeScript). Examples `run_timer`,
   `inheritance_lifecycle` and `run_activities` in the five languages.
7. **Reports for people.** C++ `std::cout << report` (`RunReport`, `ChainReport`,
   `RunReports`) and `crom::to_string(Stop)`; Python reports print as dataclasses.

**Why.** The way a ROS 2 programmer already writes a node should work (3.2): CROM is learnt
from what is known. Overriding a step costs nothing at run time beyond one virtual call.

**Rejected.** A separate class for components with a life cycle (as `rclcpp_lifecycle`): one
more class to learn, and every CROM component already has a life cycle (9.1). Deciding the
services by detecting the override at run time (not portable in C++17). Offering the services
to every class (it would fill the graph of ROS 2 for a beginner's class that never asked for
them). Making the classes not movable: a class is used like the closures it replaces, which
also refer to the object.

**Status.** Implemented in C++ and Python, `lifecycle_services` in the five languages, the
examples in the five.

### 15.16 Ports declared empty, connected later (D-160)

**Status.** Implemented in C++ (2026-12-24). The EasyNav port declares its ports without
`std::optional`.

**What.** In C++ an input, an output and the other handles of a component can be members
declared empty and connected later, as a ROS 2 programmer does with
`rclcpp::Subscription<T>::SharedPtr`:

```cpp
class Listener : public crom::Component
{
public:
  Listener()
  : crom::Component("listener")
  {
    chatter_ = connect_in<String>("/chatter");     // today: does not compile
  }

private:
  crom::In<String> chatter_;
};
```

Today `crom::In<T>` has no default constructor: it only exists connected. A port that
cannot be connected in the member initializer list has to be kept as `std::optional` and
filled with `emplace()`. That is the case of every EasyNav plugin, because its component is
only given at `initialize()`. The port of EasyNav has 31 such members (`In`, `Out`,
`TfBroadcaster`, `Tf`, `Server`, `Manager`...), used with `->` and `*`. That is a workaround
forced by the API, not something the programmer wants.

**How.**

1. **Default constructors.** `In`, `Out`, `GenericIn`, `GenericOut`, `Param`, `Server`,
   `Client`, `ActionServer`, `GoalsServer`, `ActionClient`, `Tf`, `TfBroadcaster`,
   `TopicWatch`, `SystemWatch`, `ModeRequest`, `AskedRequest`, `Manager` and `Modes` get a
   public default constructor that makes them *not connected*. This is the same state a
   moved-from handle has today: a null handle. They stay move-only.
2. **Using one that is not connected is an error that names it, never undefined
   behaviour.** The C interface already refuses a null handle (`CROM_ERR_ARGUMENT`, `input is
   null`), and the functions that return text give an empty string for one. C++ checks
   first and throws `crom::Error` with `Status::Argument` and a message that says what to
   do: `an input that is not connected: connect it with connect_in() before using it`. The
   check is one comparison of a pointer, in C++, with no new code in the core: the state and
   its refusal are already the core's.
3. **Asking.** `connected()` (and `explicit operator bool`) says whether it is connected,
   as `if (sub_)` does in ROS 2.
4. **Before running.** `crom::Inputs(...)`, `Activity::step(ports, ...)` and the stages of a
   sequence or loop refuse a port that is not connected when they are given it: the error
   comes when the program is put together, not at the first step.
5. **Other languages.** Nothing changes. In Python, Ada and TypeScript a member can start as
   `None`, `null` or a default record without anything from CROM. Rust keeps
   `Option<In<T>>`, which is the language's own way of saying "maybe not there", and costs
   nothing to read.
6. **EasyNav.** After it, the plugins and nodes of the port of EasyNav declare their ports
   directly and drop `std::optional`. Only the ports are touched, nothing of the
   algorithms.

**Why.** The way a ROS 2 programmer writes a node should work (3.2, D-157), and the port of
EasyNav should read like a clear CROM example. The not-connected state already exists (a
moved-from handle); this makes it a documented state with a clear error, instead of a state
that can be reached only by moving.

**Rejected.**
- Keeping `std::optional` as the way: it is longer, and `->` hides that the port may not
  be there.
- A two-phase API (`declare_in<T>()` and then `connect()`): more names for the same thing.
- Connecting lazily on first use: the topic and its QoS would be decided in the middle of a
  step, maybe a real-time one.

**Cost.** C++ only: one constructor and one check per handle class, and tests of every
handle used while not connected, of a move into a declared member, and of `Inputs` with one
that is not connected. The example `listener` and the port of EasyNav change. No C
interface change, no new `unsafe`.

## 16. How the code is kept coherent

CROM is a large code base that several people and their assistants change. This chapter
describes the rules that keep it one design: which crate owns what, where each job has its
single home, how `unsafe` code is confined and counted, what a test must do, and which
checks in CI refuse a change that goes another way. Read it before writing any helper,
thread, file format, wait, parser or C function: most of them already exist, and adding a
second one is a defect that the CI will report.

### 16.1 The crates and what may depend on what (D-35, D-118, D-125)

The Rust core is one cargo workspace in the ROS package `crom` (`crom/Cargo.toml`, members
`crom/crates/*`). The crates are internal organisation: what is published per ROS
distribution is the ROS package (see D-35). All the crates share one `Cargo.lock` and one
`vendor/` directory.

| Crate | What it owns | Depends on |
|---|---|---|
| `crom-idl` | Reading ROS 2 `.msg`, `.srv` and `.action` files unchanged; the type description and the `RIHS01` type hash; CDR; the code generators (`rust`, `cpp`, `ada`, `ts`); its own SHA-256 | nothing |
| `crom-shm` | The shared-memory store (slots, readers, writers, pinning protocol, history), every system call (`sys.rs`), every access to mapped memory (`map.rs`), futex and bells, process identity (`proc.rs`), the file lock, atomic file writing (`files.rs`), background threads (`worker.rs`), real-time scheduling calls (`rt`), the mailbox, control and status pages, the black-box ring, sealed memory, the system and monotonic clocks | `libc` only |
| `crom-core` | The model shared by components and by the daemon: names (`names`), the domain and the registry of its files (`domain`), endpoint records (`endpoint`), the external graph (`graph`), the versioned line codec (`record`), domain tables (`table`), units (`units`), dates (`time`), machine identity (`host`), Zenoh keys of the daemons and access patterns (`keys`), `--ros-args` (`ros_args`), routers, policy, security | `crom-idl`, `crom-shm` |
| `crom-zenoh` | The `rmw_zenoh` wire format as plain data (`protocol`: key expressions, liveliness tokens, QoS text, sample attachment) and the Zenoh session over `libzenohc` (`session`, feature `zenohc`, D-33) | `crom-idl`, `crom-core` |
| `crom` | The public Rust API and the whole runtime of a component: components, ports, cycle, activities, groups, lifecycle, parameters, services, actions, modes, supervision helpers, management (`manage`), reporting (`report`), the sweep of a domain (`sweep`), daemon state types (`daemon_state`), the system view, `testing` | `crom-core`, `crom-idl`, `crom-shm` |
| `crom-sys` | The C interface: `libcrom_c` (`cdylib`, `staticlib` and an `rlib` for its tests), the header `include/crom/crom.h`, the ABI layout file `abi/layout.txt` | `crom` |
| `crom-formats` | The formats other tools read and write, as a library: MCAP recordings with the ROS 2 profile, execution traces (YAETS, Perfetto JSON), the black box on disk (`CRBX`) | `crom` (its public API only) |
| `crom-cli` | The `crom` command as a library plus its `main`: the grammar table, the answers (text and `--json`), `check`, `deploy`, `security`, `shell`, `sbom`, completion | `crom`, `crom-formats`; and `crom-core`, `crom-idl`, `crom-shm` only for the named exceptions of `tools/public_api.sh` |
| `cromd` | The daemon: the gateway between a domain's shared memory and Zenoh, services that cross, modes, supervision, the common clock, the black-box archiver, rewiring | `crom`, `crom-core`, `crom-idl`, `crom-shm`, `crom-zenoh` |

Two crates live in the package but outside the workspace, each with its own `Cargo.lock`,
so that their dependency trees never enter the released package: `crom/verify/` (model
tests with `proptest`, interleavings with `loom`) and `crom/gentest/` (the generated code
of every installed interface, compiled and checked against ROS 2).

The first design named two more crates, `crom-rt` (components, scheduler, monitors) and
`crom-check` (static analysis). They were never separate crates: the runtime is in `crom`
and the analysis is `crom-cli/src/check`. A `no_std` profile `microm` is designed and not
built (D-31).

**Why.** The direction of the dependencies carries three decisions.

- `crom-core` depends on `crom-shm`, and not the other way round (D-118). `crom-shm`
  already holds the strong identity of a process and the only file lock, which needs
  `fcntl`. With this direction `crom-core` has no `unsafe` of its own and `crom-shm`
  depends only on `libc`.
- Only `cromd` links Zenoh. A component links `crom` (through `crom-sys` in the other
  languages) and therefore no network stack: only the daemon touches the network (D-115).
  `crom-cli` does not link `crom-zenoh` either; this is why the Zenoh keys of the daemons
  live in `crom_core::keys` and not in `crom-zenoh`.
- `crom-cli` and `crom-formats` are written as a contributor would write a tool: on the
  public API of `crom` (D-125). What the command needs from inside is either made a
  designed public function or is a named exception.

**Rules.**
- No new dependency between crates against the table. In particular: `crom-shm` never
  depends on another CROM crate; `crom-idl` depends on nothing; `crom` never depends on
  `crom-zenoh`; `crom-formats` uses only the public API of `crom`.
- A new or changed `crom` command uses the public API of the crate `crom`. The guard
  `tools/public_api.sh` counts, per module, what the sources of `crom-cli` take from
  `crom_core`, `crom_shm`, `crom_zenoh` and `crom_idl`. The exceptions are a `KEEP` table
  inside the script, each with its reason (keys, security, routers, policy, `ros_args`,
  `host`, `units`, `time`, `terminal`, `files`, clock words, the generators, the hashes of
  `crom sbom`). Everything else is listed in `tools/public_api.txt`, which may only go
  down (`--update` lowers it, `--init` made it once).
- Behaviour (timing, validation, protocols, state machines, policies) is implemented once
  in the Rust core and exposed through the C interface; a language library only adapts it
  (see D-88). A binding that needs logic means the core lacks a function.
- Third-party crates are not added lightly: see D-30 and D-89 for the criteria.

**Status.** Implemented. Two entries are left in `tools/public_api.txt`
(`crom_shm::pid_runs` in the deployment flow and `crom_shm::sealed` in `crom check`).

### 16.2 One way to do each thing: the rule (D-118)

A full audit of the code, crate by crate and theme by theme, found about sixty groups of
duplication. The number mattered less than the pattern: the same question answered in
several places with different rules, which already gave different answers. Twelve
hand-written "temporary file plus rename" writers shared temporary names and could leave
one file with the content of another (D-116); three definitions of "this process is
alive" disagreed about zombies and reused pids; four readers of `--ros-args` made
`crom check` predict something different from what the runtime applied.

The answer is not sixty fixes. The duplications are grouped into ten single mechanisms,
named A to J below. Each has an owner crate, a small API and the list of copies that it
removed. The rule that keeps them from coming back has three parts:

1. **One job, one mechanism.** Each mechanism has its home, written in the table of
   section 16.4. Before writing a helper, look it up there.
2. **A guard in CI**, `tools/one_way.sh` (section 16.3), that counts the replaced ways of
   doing a thing outside their home.
3. **Formats between processes and between machines, text included, are listed in
   `docs/formats.md` with a version.** This extends the format registry of D-114 to text.

None of the mechanisms changes what a beginner sees: D-118 is internal coherence.

**Why.** Duplicated logic in a middleware is a correctness problem, not a style problem:
two copies of a rule drift, and then two programs of the same system disagree about
whether a component is alive, whether a name is valid or how long 500 µs is. A single
home also makes the properties checkable: one place to test, one place to measure.

**Rejected.** Fixing each duplicate where it was found: it leaves the pattern and the next
feature copies its neighbour again. A wrapper for everything: where a one-line idiom
already exists, a wrapper removes nothing (a `Once<K>` type for "say it once" was decided
against; `BTreeSet::insert` or `AtomicBool::swap` is the idiom).

**Rules.**
- A structural problem gets one designed mechanism, described in this document first,
  not a local patch. Reuse and unify before adding a helper.
- A new mechanism states its home crate and module, and, when a pattern can be searched
  for, adds a rule to `tools/one_way.sh`.
- A named exception is written down with its reason (several are listed below). An
  unnamed second way is a defect.

**Status.** Implemented, in three phases: correctness (A, D, B, the keys and host of H, E),
coherence for the user (F, G, J and the CLI part of I), and boundaries (the ABI part of I,
and C). What is left is listed in section 16.15.

### 16.3 The guard: `tools/one_way.sh` (D-118)

`tools/one_way.sh` reads the sources of the crates (`crom/crates/*/src/**/*.rs`, without
`tests.rs`, without what follows `#[cfg(test)]`, without comments) and counts forbidden
patterns outside their home. What is still done another way is listed in
`tools/one_way.txt` (lines `rule<TAB>file<TAB>count`), which may only go down, as the
`unsafe` budget does.

| Rule | Pattern | Only home |
|---|---|---|
| A temporary next to a file | `with_extension("partial" \| "new" \| "tmp")` | `crom-shm/src/files.rs` |
| Is a process alive | `Path::new("/proc").join(` | `crom-shm/src/proc.rs` |
| The name of the machine | `/proc/sys/kernel/hostname` | `crom-core/src/host.rs` |
| Keys of the daemons on Zenoh | `"@crom_rewire`, `"@crom_modes` | `crom-core/src/keys.rs` |
| A domain made without its checks | `create_dir_all(…domain.shm_dir())` | nowhere |
| A file of a domain named by hand | `shm_dir().join("` | nowhere |
| A thread of its own | `std::thread::Builder::new()`, `std::thread::spawn(` | `crom-shm/src/worker.rs` |
| The state of a component read from its text | `starts_with("stuck` | nowhere |

Usage: `tools/one_way.sh` checks and fails if something is done another way again;
`--update` lowers the list to what there is now (and refuses if anything went up);
`--init` created the list once. The script runs in the `lint` job of CI, next to
`tools/unsafe_budget.sh` and `tools/public_api.sh`.

Candidates named by the design for further rules: `fs::write` inside a domain,
`SystemTime::now`, the literal `"7447"`, `Epoch::open(..).ring_daemon()` and
`as_millis()` in messages.

**Why.** A written rule is forgotten; a count in CI is not. A list that only goes down
lets the code converge without one large change, and makes every remaining exception
visible by file.

**Rules.**
- Never raise a count in `tools/one_way.txt`. If the check fails, use the home.
- When a remaining entry is migrated, run `--update` in the same change.

**Status.** Implemented. The list holds four hand-made threads still to move to `Worker`
(in `crom/src/describe.rs`, `crom/src/modes.rs`, `crom/src/watch.rs` and
`cromd/src/conduct.rs`).

### 16.4 Where each thing lives (D-118, D-116)

This is the lookup table of rule 1. The names are those of the code as built; where the
first design used another name it is given in the mechanism's section.

| Job | Home |
|---|---|
| Is a process alive; its strong identity (pid and start time) | `crom_shm::Identity`, `pid_runs` (module `proc`) |
| The state of a component, read once | `crom::manage::look` / `Look`, `Seen::of(&Look)` |
| One snapshot of all components per pass of the daemon | `crom::manage::Board` |
| Bring a component to Active | `crom::manage::bring_up` |
| Is a domain in use | `crom::users::of` |
| A background thread with a stop | `crom_shm::Worker::spawn` (`Worker::start` when it has something to make ready), `crom_shm::Stop` |
| Wait on a bell; claim a cross-process request | `crom_shm::bell::{ring, until, Claim, Waited, LOOK}` |
| Tell the daemon that something changed | `crom::daemon::tell` (the daemon bell of the domain `Epoch`) |
| Wait for a server to appear | `crom::service::wait_for_server` |
| Process shutdown (Ctrl-C) as something to wait on | `crom_shm::shutdown` |
| The files of a domain and their paths | `Domain::FILES`, `Domain::file_in` in `crom-core`; `crom_shm::names` for the names of `crom-shm` |
| Write a file whole, atomically | `crom_shm::files::write_atomic(path, bytes, Durable)` |
| Read-modify-write under a lock | `crom_shm::files::update_atomic` |
| Append to a journal; read it | `crom_shm::files::Journal` |
| Open a log file | `crom_shm::files::open_log` |
| Lock a file | `crom_shm::FileLock` (the only lock; `is_held` has three states) |
| Private directories; config, state and runtime directories | `ensure_private`, `private_dir`, `create_private`, `dirs::{config, state, runtime}` |
| A table of a domain and what happens when it is corrupt | trait `DomainTable` (`crom-core/src/table.rs`) |
| Clean what dead programs left | `crom::sweep` (and `sweep_partials`) |
| A text format between processes or machines | `crom_core::record` (`Writer`, `read`, `RecordError`) |
| State the daemon writes for the tools | `crom::daemon_state::{NetworkStatus, ClockReport}` |
| Durations and sizes written by a user | `crom_core::units::{duration, duration_in, size, size_in, in_range}` |
| Durations and sizes shown to a user | exact: `units::{duration_text, size_text}`; approximate: `units::{human_duration, human_bytes}` |
| Yes/no words | `crom_shm::env::{flag, var_flag}`, re-exported as `units::flag` |
| The YAML of parameters and system files | the reader of `crom::param_file` |
| `--ros-args` | `crom_core::ros_args::{parse, is_for}` |
| Rules of names | `crom_core::names` (re-exported as `crom::names`); slot names in `crom-shm` |
| Wall-clock now | `crom_shm::system_now_ns` (re-exported as `crom_core::time::wall_ns`) |
| `Duration` to nanoseconds | `crom_shm::{ns_of, signed_ns_of}` |
| Nanoseconds to a ROS time message | `crom::ns_to_msg` |
| Dates | `crom_core::time::{civil, rfc3339, date_text, log_stamp, file_stem}` |
| Zenoh keys of the daemons; access patterns | `crom_core::keys` |
| The name of the machine and of the operator | `crom_core::host::{machine_label, operator}` |
| The layout of the C structs | `crom-sys/abi/layout.txt`, generated from `crom.h` |
| Defaults of the options | `crom_options_default()` in the C interface; `crom_shm::DEFAULT_MAX_READERS` |
| The grammar of the command line, its help and its completion | the table of `crom_cli::grammar` |
| Text and `--json` of a command | one type implementing `views::Answer { text, json }`; `json::quoted` for escapes |
| Say something rarely; count refusals | `crom::report::Rarely`; `Refused`, `Refusals`, `integrity::Refusal` |
| What the daemon says after start-up | `Voice` in `cromd` (console and black box) |
| The name of the release manifest | `crom::release::MANIFEST` |
| A system call | `crom-shm/src/sys.rs` (D-89) |
| An access to mapped memory | `crom-shm/src/map.rs` (D-89) |
| A call to `libzenohc` | `crom-zenoh/src/session.rs` (D-89, D-33) |
| Waiting in a test | `crom::testing::wait_until(condition, what, timeout)` |
| A domain for one test | `crom::testing::TestDomain`, `FakeDaemon` |

### 16.5 Mechanism A: the health of a component has one truth (D-118)

Before, three predicates answered "is it alive" (pid plus start time in `crom-shm`; a bare
`/proc/<pid>` elsewhere, which takes a zombie or a reused pid for a live process), records
stored a pid without its start time, "stuck" was detected by comparing the text of the
cause in three places, and the modes and the supervisor decided "lost" separately, with a
window in which one sent the system to its safe mode while the other was about to restore
the component.

As built:

- `crom_shm::Identity { pid, start }` (module `proc`: `identity(pid)`, `me()`, `alive()`,
  `group_gone`) and `pid_runs` are the only liveness checks. A zombie is dead.
- `EndpointRecord` carries a `start=` field and has `alive()`. A record written without it
  is judged with the strict `pid_runs`.
- The status page has a typed `stuck` word (offset 536), written with compare-and-swap in
  `watch.rs`. Nothing compares the text of a cause.
- `manage::look` returning `Look` is the single reading of a component's state. The modes
  use the same reading.
- `manage::Board` is one snapshot per pass of the daemon's control thread: one scan of the
  status pages, handed to the modes and to the supervisor together with the notification.
- The supervisor is the only owner of "lost" for a supervised component. A supervised
  component is `Pending` until its first publication, never "unsupervised"; when the
  restart table is reloaded, `hand_over` leaves no gap.
- A single `manage::bring_up(..., Unmanaged)`.
- `crom::users::of` is the one definition of "this domain is in use"; each consumer
  applies its own policy to the answer.
- The cycle rings the daemon bell whenever its health, lifecycle state or cause changes
  (outside the step). The watcher and every `mark_dead` ring too. The daemon therefore
  sees a fall at once, not at its next periodic look.

**Rules.**
- Never test liveness with a bare pid or a path under `/proc`.
- Never decide the state of a component from text; read `Look`.
- A new consumer of component health takes the `Board` of the pass; it does not scan the
  pages again.
- Anything that changes what the daemon must react to rings the daemon bell.

**Status.** Implemented.

### 16.6 Mechanism B: background threads are `Worker`s (D-118)

About fifteen "thread with a stop" patterns existed (an `AtomicBool`, a `Stop`, a
condition variable, a channel, threads never joined). Some stops took up to 120 s. A
panic in a thread of `cromd` died silently while the rest of the daemon kept notifying
the dead thread, so modes and restarts stopped being applied without anybody being told.

`crom_shm::Worker::spawn(name, |stop| ...)` (`crom-shm/src/worker.rs`) is the only way to
start a thread: a named thread with ordinary, non-real-time scheduling (`rt::ordinary`),
whose body runs under `catch_unwind`, so that `died()` tells. Starting is a handshake
(D-168): `Worker::start(name, within, ready, body)` returns only once `ready` answered in the
thread, and its error, its panic, a thread that cannot be made or one that does not answer
within the bound are the error of the start; `spawn` is the case with nothing to make
ready. `died()` tells any end nobody asked for, a panic or a body that returned while not
stopped. `stop()` stops and joins.
Every wait inside the body takes `&Stop` (`Stop::sleep`, `Reader::wait_any_or`). The
control thread of `cromd` checks `died()` on each pass, reports it to the black box and
starts the worker again. `activity::run` raises `Stop` through a drop guard, so that an
activity that panics ends the run and does not hang the process.

**Rules.**
- No `std::thread::spawn` or `std::thread::Builder` outside `worker.rs` (guarded), but for the scoped threads of a run of activities, which borrow what they run (`activity.rs`, D-168).
- No wait that cannot be stopped: a wait takes a `Stop` or a deadline.
- The death of a thread is always seen and reported by somebody.
- Components have no background threads of the core (D-31); `Worker` is for the daemon,
  the tools and the few helpers of a process.

**Status.** Partly implemented: modes, restarts, the black box and rewiring are migrated;
the four threads of `tools/one_way.txt` are left.

### 16.7 Mechanism C: waiting is done on bells, not by polling (D-118, D-96)

At least twelve wake-up mechanisms coexisted, and many waits polled where a bell already
existed: lifecycle transitions looked every 200 µs, lockstep spun every 50 µs, "is there a
server" was asked every 2 to 5 ms in three copies. The three cross-process request
protocols (control page, status page, mailbox) were the same code copied three times,
already differing in the order of the compare-and-swap and the liveness check.

A *bell* is a futex word in shared memory that whoever changes something increments and
wakes. `crom_shm::bell::{ring, until, Claim, Waited, LOOK}` is one wait-on-a-bell and one
`Claim` type for control, status and mailbox. Whoever answers rings, and whoever returns
the `Claim` rings. The control and status pages gained a bell word in bytes that were
zero (offsets 504 and 1280).

- Waiting for a server is one function, `service::wait_for_server`, on the domain `Epoch`
  (which rings when a slot comes or goes). `BytesClient::ask`, `BytesActionClient::ask`
  and `manage::parameter_service` use it.
- In lockstep the cycle rings the bell of its page when it confirms, and
  `crom_shm::wait_rung` sleeps on all of them with `wait_many`.
- The daemon follows the same rule (D-96): every thread of `cromd` sleeps on a futex word
  or a channel that is rung by whoever changes something, and wakes on time only when
  there is a real deadline.

The measure that justified it: a thread waiting 300 ms for an answer made about 1100
voluntary context switches before and 15 after. A test keeps it at 40 or fewer
(`crom-shm/tests/bell_cost.rs`).

**The compatibility pattern.** A new bell word is placed in header bytes that were zero,
and the side that waits always keeps a slow look (`LOOK`, 20 ms) for a peer that does not
ring. Old and new programs therefore work together with no change of format version.

**Named exceptions.** The waits of a mode change (10 to 100 ms, rare),
`group::wait_steps` (only during transitions) and Python's 50 ms slices to attend Ctrl-C
keep their polling on purpose.

**Rules.**
- No periodic wake-up "just in case" in CROM machinery. A wait is on a bell, with a real
  deadline when there is one, and it measures its cost before and after.
- A new cross-process request uses `Claim`; it does not write a fourth protocol.
- A new bell keeps the compatibility pattern above.
- A guard value that must live until the end of a scope is built with `then(|| ...)`, not
  with `bool::then_some(Guard { .. })`, which builds and drops it at once.

**Status.** Implemented, with the named exceptions.

### 16.8 Mechanism D: the files of a domain have one registry, one writer and one sweep (D-118, D-116)

The files of a domain were named half in `Domain` and half loose, and each writer had its
own temporary. Appends and trims ran without a lock (`modes.log` lost events, two mode
requests could get the same number, two deployments at once lost a router). Each kind of
leftover had its own sweeper, or none. Directories were made with `create_dir_all`, which
follows symbolic links in the world-writable `/dev/shm`.

As built:

- **Registry.** `Domain::FILES` in `crom-core` is one table, built by a macro that
  generates the path methods and the list, with a test that no two names are equal;
  `Domain::file_in`. The names that belong to `crom-shm` are in `crom_shm::names`.
- **Writing.** `crom_shm::files::write_atomic(path, bytes, Durable::{No, Yes})` writes a
  temporary in the same directory named `<name>.<pid>.<n>.partial` (`n` is a process-wide
  atomic counter, so the name is unique across threads and processes), with explicit
  permissions (0600 by default), with `fsync` of the file and of the directory when
  `Durable::Yes` (the black box), and removes the temporary on any failure.
  `update_atomic` reads, modifies and writes under the lock (`routers`, `modes::ask`).
  `Journal { append, lines }` has one criterion, it keeps the latest (`modes.log`,
  `sealed.refused`). `open_log` appends with mode 0600 and never truncates a log that
  somebody holds.
- **Private directories.** `ensure_private` for every table and for `control/` and
  `lifelines/`. `dirs::{config, state, runtime}` filter empty variables and never fall
  back to `/tmp` silently.
- **Tables.** The trait `DomainTable` gives the common read, write and remove. What
  happens when a table is corrupt is chosen on purpose per table: modes and restart
  report an error; the schedule reports it (`Table::effective` with `CROM_SCHEDULE`);
  integrity is `Checked`; the black-box `Settings` fall back to "black box on, with
  defaults".
- **Sweep.** `crom::sweep` is one sweep with its table of kinds. It lives in `crom`
  because it sees both `crom-core` and `crom-shm`. It runs when `cromd` starts, under the
  daemon lock (where it also removes the state of a dead daemon), and periodically.
- **Locking.** The open-file-description lock of `crom-shm`, `FileLock`, is the only one.
- **Who makes a directory.** Only whoever joins a domain makes it (D-142, 16.21).

**Rules.**
- No file of a domain is named by hand: add it to `Domain::FILES`.
- No file read by another process is written other than through `crom_shm::files`.
- A function that lists does not delete. Reading or inspecting never creates or switches
  on what it inspects (for instance `Ring::open` returns `None` when there is no black-box
  ring).
- A new table says what a corrupt file means.
- Never scan a directory once per item: read it once for all (a per-topic scan made a
  snapshot take longer than its deadline on a small board).

**Status.** Implemented.

### 16.9 Mechanism E: text between processes has one versioned codec (D-118)

About fifteen tab-separated formats existed with four escaping policies, three error
styles, nanoseconds here and milliseconds there, and no version. A tab inside a string
parameter broke the modes table and the daemon rejected all of it.

`crom_core::record` is the codec:

- a reversible escape of `\\`, `\t`, `\n` and `\r`; text is escaped, never cut;
- `Writer::new(kind, version)` writes the header line `crom-<kind>\t<version>`;
- `read(text, kind, newest)` returns the version and the lines (`Line { number, fields }`).
  A text without a header is version 1. A version higher than the known one is the error
  "written by another version of CROM";
- errors are `RecordError { kind, line, why }` with `where_why()`;
- times are always nanoseconds; booleans are `0` or `1` (`flag`, `flag_text`); names are
  validated with `validate_fqn`.

It carries the modes table, the restart table, the schedule, the black-box settings,
integrity, mode requests and status (`mode-request`, `mode-status`), journal events,
`restart-said`, `faults` and `graph`. The state the daemon writes for the tools has
shared types in `crom::daemon_state`: `NetworkStatus` (kind `daemon-network`) and
`ClockReport` (kind `daemon-clock`); the CLI reads the same type that `cromd` writes, and
the text and the `--json` of `crom clock` read the same data. Between machines, pictures,
remote requests and traces use the same escape.

**Named exceptions.** `routers` stays space-separated because it is a user file in
`~/.config`. `Look` keeps its framing because it wraps texts that already carry a
version. The clock pin stays a single word.

**Rules.**
- A new text file, or a new text reply between machines, uses `crom_core::record` and is
  added to the section "Text between processes" of `docs/formats.md` with its kind and
  version.
- The writer and the reader of a format are the same type in the same crate; a tool never
  parses by hand what the daemon writes.
- A format change that an older reader cannot read raises the version.

**Status.** Implemented.

### 16.10 Mechanism F: what the user writes is read by one reader (D-118)

There were three grammars for durations, two for sizes, five vocabularies for yes and no,
four copies of the `--ros-args` reader, and a YAML reader that did not accept the inline
maps that the documentation used.

- **`crom_core::units`.** `duration(text, Bare::{Seconds, Refused})` accepts `ns`, `us`,
  `µs`, `ms`, `s`, `m`, `min` and `h`, without regard to case, as exact integers, rounding
  parts below a nanosecond; `duration_in` adds a range. `size` and `size_in` accept `B`,
  `K`, `M`, `G`, `T` and `KiB`…, always powers of 1024. `KB` and `MB` are not accepted
  because they are ambiguous. `m` means minute, as `min` does. On the command line a bare
  number means seconds (documented); in a file a bare number can be refused.
  `duration_text` and `size_text` are exact and read back identically; `human_duration`
  and `human_bytes` are approximate, with one decimal.
- **Yes and no.** `crom_shm::env::{flag, var_flag}`, because `crom-shm` reads `CROM_SEAL`
  and is the lowest crate; `units::flag` re-exports it. `CROM_AUTOSTART`, `CROM_FAULTS`,
  `CROM_BLACKBOX` and `CROM_SEAL` use `var_flag`, and a value that cannot be understood is
  reported. `CROM_IDLE_EXIT` and `CROM_STATS_PERIOD` are durations with a cap.
- **The system file.** `memory`, `shm` and `blackbox.size` use `units::size`; `security`,
  `closed`, `blackbox` and `describe` use `flag`. Inline maps `{ }` are read, also nested
  and over several lines; a repeated key is an error. `blackbox: { size: 64M }` is valid.
- **`crom_core::ros_args`.** `parse` returns the arguments in order
  (`RosArg::{Remap, Param, ParamsFile}`); `is_for(&[names])`. A malformed `-p` or `-r`, or
  one without a value, is an error, as in rcl. The component reads it once. `crom check`
  uses the same reader and applies files and `-p` in the given order, so its prediction
  is what the runtime does; a test pins it.
- **Names.** `crom_core::names`: `split_fqn`; `Activity { parse, name, component_of }`
  (the name of an activity is `component:activity`); `kind_of` returning
  `NameKind { Topic, Hidden, ServicePart, ActionPart, Ros }`; `declared()` and `listed()`;
  `NODE_SERVICES` and `is_node_service`. One rule where there were three: a name such as
  `/_debug` is declared (it can be remapped and it is checked) and not listed, as in
  ROS 2.

**Rules.**
- Nothing parses a duration, a size, a boolean, `--ros-args` or a name on its own. No
  manual `split_once(':')` or `rsplit_once('/')` on names.
- A tool that predicts what the runtime will do uses the reader the runtime uses.
- An input that cannot be understood is an error with its place, never a silent default.

**Status.** Implemented.

### 16.11 Mechanism G: time and its presentation (D-118)

"Now" by the wall clock existed in nine copies, the conversion from nanoseconds to
seconds and nanoseconds was right in one private place and wrong in six (a large negative
time became `i32::MAX`), and eight duration formatters disagreed (`500us` was shown as
"0ms").

- Wall clock: `crom_shm::system_now_ns`, re-exported as `crom_core::time::wall_ns`.
  `crom-shm` also holds the monotonic clock. `SystemTime::now()` appears nowhere else,
  except for real file timestamps.
- `Duration` to nanoseconds: `crom_shm::{ns_of, signed_ns_of}`.
- Nanoseconds to a ROS time: `crom::ns_to_msg`, which saturates correctly. The timeline
  skips, on purpose, where it would saturate.
- Dates: `crom_core::time::{civil, rfc3339, date_text, log_stamp, file_stem}`. `civil`
  also works before 1970. `file_stem` is the ROS 2 style (`YYYY_MM_DD-hh_mm_ss`), also
  used for black-box incidents (`<stem>.<ms>-<cause>.crombox`).
- Presentation: exact or approximate, from `units` (section 16.10). A shown value says the
  real value: 1.5 s, not "1 s".

**Rules.**
- The age of data, deadlines and freshness are measured with the clock of the domain, in
  the core, never with a language's system clock (see D-88).
- Times between processes are nanoseconds.

**Status.** Implemented.

### 16.12 Mechanism H: machine identity, network keys and constants (D-118)

The Zenoh keys produced by `crom-zenoh` and `cromd` were copied by hand by the generator
of access rules, with no test tying them: a change of format would have left rules that do
not match, which deny traffic or, worse, do not restrict it. The name of the machine was
computed in seven places with different results, so that a certificate could carry one
name and the keys of the daemon another.

- `crom_core::keys` holds the keys of the daemons and the access patterns. A cross test
  ties it to `topic_key` in `crom-zenoh`. It lives in `crom-core` so that `crom-cli` does
  not link zenoh-c.
- `crom_core::host::{machine_label, operator}` give the name of the machine and of the
  operator.

**Rules.**
- A key that goes on the network and its access rule come from the same function, with a
  test that compares them.
- The name of a machine comes from `host::machine_label`.

**Status.** Partly implemented. Keys and host are done. Still designed and not built: one
module with the name of every `CROM_*` environment variable, the constants defined once
(the port 7447 still appears in several crates), and a common header for the
shared-memory segments.

### 16.13 Mechanism I: the boundaries between core, C interface, languages and command line (D-118, D-88, D-125)

The C interface was described by hand four times (the Rust `repr(C)` structs, `crom.h`,
Python's ctypes and Ada) with no test comparing sizes and offsets. "Change mode and wait"
was written five times. A negative timeout meant "do not wait" in some C functions and an
error in others. The command line had its grammar in three sources (parser, completion,
help) and its text and JSON outputs as two implementations.

**The C interface.**

- **The layout file.** `crom-sys/abi/layout.txt` (`abi <version>`, then
  `struct size align` and `struct.field offset size`) is written by a test that reads the
  structs from `crom.h`, generates a C program with `sizeof` and `offsetof` and compiles
  it. Rust compares `size_of` and `align_of`. The file is installed as
  `share/crom/test/abi_layout.txt`; Python compares its ctypes offsets with it, and Ada
  compares with `'Position` (`Crom.ABI_Layout`); C++ uses `crom.h` directly. If the layout
  changes in a way the rules of 1.x do not allow the test fails; `CROM_ABI_LAYOUT=write`
  (through `tools/cargo.sh`) rewrites it. `docs/formats.md` records the ABI version, and a
  test compares it with the header (`CROM_ABI_MAJOR`, `CROM_ABI_MINOR`).
- **One rule for waits.** A timeout goes from 0 to `CROM_WAIT_FOREVER` (`INT64_MAX`). A
  negative value is `CROM_ERR_ARGUMENT` in every function. The single named exception is
  `CROM_REMAP_AT_ONCE` (-1) of `crom_in_remap`. A binding passes a negative value through
  unchanged; the core judges it.
- **One source of defaults.** `crom_options_default()`. Python and C++ read from it; Ada
  checks in `Check_Library` that its `Default_Options` equal the core's.
- **Functions in place of copies.** `crom_mode_request_wait` (the core's
  `ModeRequest::wait`), `crom_in_fresh` (the freshness rule, `io::fresh`),
  `crom_schedule_set(schedule, CROM_SCHEDULE_{DEADLINE, BUDGET, MAX_CYCLES, STUCK_WARN,
  STUCK_EXIT}, value)`. Zero as "not said" is never passed; if the result is inconsistent
  the schedule stays as it was. The interface rejects an invalid value; it does not
  correct it.
- **The three promises of `crom-sys`.** A bad argument is an error and not a crash; a
  panic never unwinds into foreign code (each call runs under `catch_unwind`); a failed
  call leaves its output arguments untouched.

**The command line.**

- **One grammar.** `crom_cli::grammar` is a declarative table (`Cmd`, `Flag`, `Kind`) in
  which each command and flag carries its help and each value its kind (`Time`, `Size`,
  `Count`, `Real`, `Text`, or a fixed set). `read(words)` returns
  `Parsed { path, args, raw, ended }` and produces one message per error: an unknown
  command with the closest one, an unknown or repeated flag, a missing or unreadable
  value (a flag is never taken as a value; a negative number is not a flag). `usage()`,
  `crom <command> --help` and the completion are generated from the table. A test walks
  it: every command has help and every flag appears in its help.
- **One answer.** Each command returns a data type that implements
  `views::Answer { text, json }`. JSON is built as a `json::Value`, never written by hand.
- **In the core.** `crom::modes::{send, look_of, set_and_wait}` and
  `crom::manage::{list_parameters, get_parameter, describe_parameters}`; the command only
  formats.

**Why.** An ABI described four times drifts without a compile error, because each
language trusts its own copy. A layout generated from the header and compared by every
language turns the drift into a failing test.

**Rejected.** Generating `crom.h` from `crom-sys`, and the Python and Ada declarations
from it, was the preferred design; the layout file is the minimum that gives the same
guarantee and is what exists. It may still be done.

**Rules.**
- A change to any struct of the C interface raises the ABI version and regenerates the
  layout file, in the same change, together with `docs/formats.md`.
- A new C function follows the wait rule, the three promises, and has its binding and an
  example in every language that can have it.
- Each C function costs counted `unsafe` (D-89): prefer an out parameter on an existing
  function to a new variant, and agree the increase beforehand.
- A new command or flag is added to the grammar table and nowhere else. Text and `--json`
  come from the same data. `docs/cli.md` is updated in the same change.
- The `--json` answers are versioned and are the one shape of management data; do not
  create a second shape.

**Status.** Partly implemented. Left: the cycle loop only in the core for every language
(`crom_component_run`), spans in C (`crom_span_*`), remote parameters and remote
lifecycle in C, and the generation of the header.

### 16.14 Mechanism J: messages to the user (D-118)

Seven hand-made rate limiters and six "say once" states existed next to `crom::Throttle`,
and the daemon reported through three channels, so that real failures did not reach the
black box.

`crom::report::Rarely` always counts; it says the first occurrence at once and then at
most one per period, with how many came. It does not allocate and can be used inside a
step (`count`, `count_many`, `due`, `note`, `total`). `Refused` (in a component) and
`Refusals` (in the daemon) are built on it and share one text
(`integrity::Refusal::{of, text}`, `refusal_words`). In `cromd`, after start-up everything
goes through `Voice`, which writes to the console and to the black box. `eprintln!` stays
only for start-up messages. The counters and the statistics of the gateway come from one
list (the macro `counters!`).

**Rules.**
- A repeated problem is reported with `Rarely`: never once per message, never silently.
- In `cromd`, what is said after start-up goes through `Voice`.
- Logging never fails because of what is said (see D-88).

**Status.** Implemented.

### 16.15 What D-118 still has to do (D-118)

The audit also listed small items. Done among them: one JSON escape (`json::quoted`), one
"tell the daemon" (`crom::daemon::tell`), the manifest name (`crom::release::MANIFEST`).
Not confirmed as done, and to be settled before 1.0:

- one `crc32c` in `crom-shm` in place of two (the black box has its own, slower, and its
  result is stored on disk, so the two must always agree);
- one shell quoting, one hexadecimal text, one source of random numbers;
- the restart limits, counted both by systemd (processes) and by `cromd` (falls of a
  component);
- the mapping from QoS to options, which the DDS bridge and the gateway do with different
  rules;
- the latency summary of `crom_bench`, written four times with different percentiles;
- common CDR fixtures run against the five codecs (the fixtures are installed in
  `share/crom/test/cdr_fixtures.txt` and `text_cases.txt`);
- the leftovers of sections 16.6, 16.12 and 16.13.

**Status.** Planned for 1.0.

### 16.16 Safe Rust: the minimum `unsafe`, enclosed and counted (D-89)

Rust was chosen for the core for its safety and its efficiency. `unsafe` code is therefore
kept to what cannot be avoided, enclosed in a few modules behind safe functions, and
counted.

**Where `unsafe` is allowed.**

| Crate | Rule | Where the `unsafe` is |
|---|---|---|
| `crom`, `crom-core`, `crom-idl`, `crom-cli`, `cromd` (and `crom_bench`) | `#![forbid(unsafe_code)]` | nowhere |
| `crom-formats` | budget 0 | nowhere |
| `crom-shm` | `#![deny(unsafe_code)]`, with `#[allow(unsafe_code)]` per module | `sys` (system calls), `map` (mapped memory), `layout` (headers), and its `tests` |
| `crom-zenoh` | `#![deny(unsafe_code)]`, allowed in one module | `session.rs` (the calls to `libzenohc`) |
| `crom-sys` | the C interface is `unsafe` by nature | the entry of each function |

In the three crates that have `unsafe`, `clippy::undocumented_unsafe_blocks` is denied:
every block carries a `// SAFETY:` comment that says why it is sound. The workspace also
denies `unsafe_op_in_unsafe_fn`.

**System calls: `sys.rs`.** `crom-shm/src/sys.rs` has one safe function per system call.
Each validates what it receives, returns a `Result`, and holds its `unsafe` in one line.
The rest of `crom-shm` (futex, lock, proc, rt, shutdown, terminal…) calls the system
without `unsafe`.

**Mapped memory: `map.rs`.** Reading topics without a copy is kept, enclosed in one
module with checked accesses (`view`, `word32`, `word64`, `read`, `write`, `bytes`,
`bytes_mut`; texts are read byte by byte through `AtomicU8`) and one `unsafe trait Shared`
per kind of header. The trust this places in the processes of the domain is documented
(see D-3 and D-113 for the protection that the operating system adds).

**The C interface: pointers once, at the entry.** Each function of `crom-sys` converts
its pointers once, at its entry, into safe types (`Out` and `OutArray` for outputs,
constructors that are `unsafe fn`). No safe helper dereferences a pointer of the caller.
An impossible length is an argument error, not undefined behaviour. One weakness is
known and kept: `Inputs::each` and `RawPorts::each` dereference stored pointers inside
safe methods.

**Zenoh: `session.rs`.** All the `unsafe` of zenoh-c is in `crom-zenoh/src/session.rs`.
The public API is RAII types with `Drop` (`Session`, `Publisher`, `Subscriber`, `Token`,
`Queryable`, `PendingQuery`) and no `pub unsafe`.

**The budget.** `tools/unsafe_budget.sh` counts, per crate, the occurrences of
`unsafe {`, `unsafe fn`, `unsafe impl` and `unsafe extern` in `crates/<crate>/src` and
compares them with `crom/unsafe-budget.txt`. A crate over its budget fails the `lint` job
of CI. `--update` lowers the budget to the present count and refuses to raise it.
`--raise "<why>"` sets it to the present count even if higher, and writes a `# raised`
line with the reason into the budget file, which therefore is the history of every
increase. A crate that is not in the file has a budget of zero. At the time of writing
the three crates with `unsafe` hold roughly 60 (`crom-shm`), 55 (`crom-zenoh`) and 480
(`crom-sys`) sites; the file has the exact numbers.

The budget of `crom-sys` grows with the C interface, because each C function costs about
two `unsafe` by construction. Each of its increases was agreed beforehand for a named
feature (the modes in C, `Guarded`, the system view, the TypeScript bridge…). This cost
shapes the design of the interface: an out parameter on an existing function is
preferred to a new variant, and a function that would only save a binding one line is
not added.

**Checks beyond the compiler.**

- **Miri**, through `tools/miri.sh`, over everything that runs without the operating
  system: the library tests of `crom-idl`, those of `crom`, and the tests of `crom-shm`
  that touch only words, layouts and protocol steps. It reports no undefined behaviour.
  The tests that use `mmap`, futex or pidfd are left out, because Miri does not emulate
  them. Miri needs the nightly toolchain and about ten minutes, so it is run by hand and
  is not a CI job.
- **AddressSanitizer** over the tests of `crom-sys`, `crom-shm` and `crom`: no reports. It
  is also run by hand.
- **`loom`** over the lock-free protocols (section 16.18).

**Why.** A middleware for critical systems cannot ask its users to trust several hundred
scattered `unsafe` blocks. Enclosing them means a reviewer reads four modules, not
twenty; counting them means the number is a decision and not an accident.

**Rejected.**
- **`rustix`** for the system calls. It was tried: it brings 6 crates and about 41 MB of
  vendored code (19 MB of `windows-sys`, 18 MB of `linux-raw-sys`), against the rule that
  everything is vendored and builds without network (D-30). CROM's own `sys.rs` over
  `libc` gives the same safe surface for the thirty or so calls it uses.
- **The Rust crate of Zenoh** in place of zenoh-c. It was evaluated: its API is complete
  and stable and interoperability was proven on reception, but it brings about 263 crates
  (tokio, rustls, ring, quinn), about 140 MB of vendored code for Linux alone, about
  12 000 `unsafe` in its tree, and a fragile fit with Rust 1.75. zenoh-c is kept (D-33):
  it is the library the ROS distribution already installs, and its `unsafe` on CROM's
  side is 50-odd enclosed sites.
- **Copying on read** to avoid mapped views: it would give up the reason for the store.

**Rules.**
- No new `unsafe` outside `sys.rs`, `map.rs`, `layout.rs`, `session.rs` and the entry of a
  `crom-sys` function. Code that needs a new system call adds a safe wrapper to `sys.rs`.
- Every `unsafe` block has its `// SAFETY:` comment.
- The budget only goes down. An increase needs the maintainers' agreement before the code
  is written, is compensated by removing other `unsafe` where possible, and is recorded
  with `--raise` and its reason.
- A new dependency is judged also by its vendored size and by the `unsafe` in its tree.
- No `pub unsafe` in the API of `crom-zenoh`; no safe function of `crom-sys` that
  dereferences a caller's pointer.

**Status.** Implemented. Miri and AddressSanitizer are not in CI.

### 16.17 Panics (Aud-13)

The policy is written, not `panic = "abort"`:

- A panic never crosses the C interface: every call of `crom-sys` runs under a guard
  (`catch_unwind`) and becomes a status and a text.
- A panic in a `Worker` is caught, reported and the worker restarted (16.6); a panic in an
  activity ends the run through a drop guard and does not hang the process.
- A panic in transition code counts as a failed transition, with the panic as its cause, and
  what was done is undone in reverse order (9.6).
- Outside tests, the published crates do not `unwrap`, `expect`, `panic!`, `unreachable!`,
  `todo!` or `unimplemented!`: the lints `clippy::unwrap_used`, `expect_used`, `panic`,
  `unreachable`, `todo` and `unimplemented` are `deny` outside tests in the nine crates that
  are published, and the lint of the CI stops a change that adds one. The places that had one
  were rewritten so that they cannot fail or return an error (a shared state without a free
  buffer is `NoFreeBuffer`). Allowed, each with its reason: `Rate::new` and
  `Rate::from_period` (documented, with `try_` forms), `crom::testing`, the check of the shape
  of a `--json` answer in debug builds only, and build scripts. Generators of `crom-idl` write
  a name as it is when it cannot be parsed. `docs/api-rust.md` says it to users ("Panics").

**Why.** With `abort`, CROM could not catch the panics of transition code nor keep them
from crossing the C interface: a defect in one component would end every component of the
process without a word.

**Rejected.** `panic = "abort"` for the released binaries (above).

**Rules.**
- Code of the core that can fail returns an error. A new allowed panic needs its reason
  where it is allowed.
- Nothing on the hot path of a cycle panics on data that comes from outside the process.
- Neither a panic nor an exception crosses the C interface, in either direction.

**Status.** Implemented.

### 16.18 No code enters without tests that can fail (D-29)

The goal of the tests is to find errors, not to reach a percentage. Each module tests
boundary values, invalid inputs and sequences of operations, not only the expected case.
A test that cannot fail (one that would pass with the feature removed) does not count.

| Kind | What it covers | How |
|---|---|---|
| Unit | Each function: limits, errors, tables of cases | `cargo test` |
| External truth | What ROS defines is compared with what ROS generates (type hashes, CDR), for every installed interface | `gentest/`, and fixtures generated from rclpy (`tools/gen_cdr_fixtures.py`) |
| Properties | Random sequences of operations against a reference model | `proptest`, in `verify/` (`model`, `ring_model`) |
| Concurrency | The interleavings of the lock-free protocols: the store, the mailbox ring, requests, the black-box ring | `loom`, in `verify/` (`loom`, `loom_ring`, `loom_request`, `loom_box`), with `LOOM_MAX_PREEMPTIONS=3`. It includes a variant broken on purpose that the test must detect |
| Memory | Undefined behaviour in `unsafe` code | Miri, AddressSanitizer (section 16.16) |
| Several processes | Memory permissions, `kill -9` of readers and writers, late readers | real child processes (`crom-shm/tests/process.rs`, `full.rs`) |
| Stress | Readers and writers under contention for a time; priority inversion | `crom-shm/tests/stress.rs`, `pilock_inversion.rs` |
| No allocation | The hot path does not allocate | a counting global allocator (`crom-shm/tests/no_alloc.rs`) |
| Cost | A wait does not poll | a bound on context switches (`crom-shm/tests/bell_cost.rs`) |
| Interoperability | CROM components and real ROS 2 nodes, in both directions | `ros_interop` tests of `crom-zenoh` and `cromd` (run with `--ignored`, own router on a private port); all pairs of languages and ROS 2 in the CI of `crom_examples` |
| Languages | The same behaviour in every language | the tests of `crom_cpp`, `crom_py`, `crom_ada`, `crom_ts` under `colcon test`; the common fixtures |
| Documentation | The first package of the guide builds and runs as written | `crom_guide_test` |
| Build | The oldest supported Rust, without network; `colcon build`; reproducible binaries | the `msrv`, `colcon` and `reproducible` jobs |
| Fuzzing | The parsers of `.msg`, CDR and YAML | `proptest` on every push, `cargo fuzz` every week (7.13, Aud-19) |
| Undefined behaviour | The lib tests of `crom-idl`, `crom-shm` and `crom` | Miri, every week and by hand, one job per crate; a test that needs what Miri does not emulate (shared mappings, futex, processes) says so with `cfg_attr(miri, ignore = why)` (Aud-20) |
| Safety evidence | Each safety requirement has its tests, and each rule of `crom check` the test that seeds its error | `safety_trace.rs` (22.14, 22.15) |

**Rules of the harness.**

- **Every wait has a limit and says what it waited for.** A test waits with
  `crom::testing::wait_until(condition, what, timeout)`, which fails with "timed out after
  … waiting for `what`". A bare `sleep` followed by an assertion is not a wait: it is
  either too short on a loaded machine or too long everywhere.
- **Every test has its own domain.** `crom::testing::TestDomain` gives a directory of its
  own in `/dev/shm`, never the user's domain and never one shared with another test, and
  removes it when dropped. `FakeDaemon` holds the daemon lock for what only needs a daemon
  to exist. These are public (`crom::testing`), so that an extension tests itself as CROM
  does.
- **A test leaves nothing behind**: no process, no file, no shared-memory directory.
- **A stale daemon binary is refused.** `cargo test -p crom-cli` builds `crom` and not
  `cromd`, so tests that start the daemon could run an old one and fail in ways that look
  intermittent. The support code of those tests (`tests/support/cromd.rs`) refuses at once
  a `cromd` binary older than any source of the crates it is built from, and says
  `cargo build -p cromd`.
- **Flakiness is root-caused.** An intermittent failure is a defect in the code or in the
  test until proven otherwise. It is never answered with a retry, a longer sleep or
  `#[ignore]`. The causes found so far were real: a stale binary, a reader without a
  bound on its retries, a time reset that arrived during start-up.
- **Every bug becomes a failing test first**, and is fixed afterwards.
- **Tests run as an unprivileged user** (section 17.5): root has no limits on real time
  or locked memory, and the tests check how CROM refuses those conditions.
- **`--no-fail-fast`** on every `cargo test`: one run shows all the failures.
- **Timing bugs show in optimised builds.** The ROS build runs the tests in release mode
  (`crom_cargo_test`); the Pixi task `test-release` does the same locally.
- **Failure paths are tested**: every boundary validates what it receives, and there is a
  test that feeds it the invalid value.
- **Each feature ships with its tests, a runnable example in every language that has it,
  and its documentation**, in the same change.

**Coverage (Aud-21).** Line coverage is measured with `cargo llvm-cov` in the `coverage`
job, which **fails under 90 % of lines** (`--fail-under-lines 90`) and prints its summary.
Under `cfg(coverage)` a child process ends with `exit` instead of `_exit`, so that the code
children run is counted. The safety core has its own, stricter measure: every branch and
condition covered or excused one by one (22.14).

**Why.** The lock-free protocols between processes have no third-party implementation to
lean on, so their correctness rests on CROM's own verification: model tests, all
interleavings, and real processes that are killed.

**Status.** Implemented.

### 16.19 Promises of verification, kept or withdrawn (Aud-18 to Aud-22, Aud-25)

The first design promised more verification than existed. Each promise was kept or removed
from the design; none stays as an unverified claim.

| Id | What | Decision |
|---|---|---|
| Aud-13 | Panic policy | a written policy, enforced by lints (16.17) |
| Aud-18 | Audit of third-party crates | `cargo deny` in the CI: licences (Apache-2.0 and MIT), RustSec advisories, crates.io only; internal dependencies carry a version in `[workspace.dependencies]` |
| Aud-19 | Fuzzing of CDR, `.msg` and YAML | done: `proptest` on every push, `cargo fuzz` weekly, outside the released workspace (7.13) |
| Aud-20 | Kani (bounded model checking) | removed from the design: it proves sequential code, not interleavings (that is `loom`), and the sequential parts that matter (store geometry, CDR bounds) are covered by `proptest` and fuzzing. Miri runs in the CI every week and by hand |
| Aud-21 | A coverage gate | 90 % of lines, in the CI (16.18) |
| Aud-22 | A Ferrocene-compatible subset | not promised. What is checked is said instead: the core is stable Rust with no nightly features, and its minimum version (1.75) is built in the CI, which keeps the way to a qualified compiler open |
| Aud-25 | A repeatable bench and a performance gate | done (13.7, 5.10) |
| Aud-23 | Freeze the C interface and the formats | done (15.3) |
| C-1, C-2 | Evidence for certification, confidence in the tools | done (22.14, 22.15) |

**Rules.**
- A verification tool that brings dependencies stays outside the released workspace.
- A performance claim in the documentation has a stored measurement behind it; decisions
  are taken with alternating A/B runs, because two full runs differ by tens of percent.

**Status.** Done. The latency data stored so far were taken with the `powersave` governor
(`--any-governor`); repeating them with `performance` is pending.

### 16.20 What a change must check (D-118, D-89, D-29, D-125)

A contribution is complete when:

- what it adds is in its home (section 16.4) or adds a home, with its entry in this
  document;
- `tools/one_way.sh`, `tools/unsafe_budget.sh` and `tools/public_api.sh` pass without
  raising a list;
- `cargo fmt --check` and `cargo clippy --workspace --all-targets -- -D warnings` pass
  (the workspace warns on `missing_docs`, so every public item is documented);
- it builds and its tests pass with Rust 1.75, `--locked --offline`, from `vendor/`;
- behaviour is in the core, with its C function and its binding in each language, and an
  example in each;
- a change of the C interface only adds (15.3), with its minor version, its layout file and
  its line in `docs/formats.md`; a changed
  format has its version and its entry in `docs/formats.md`; a changed command has its
  row in the grammar table and in `docs/cli.md`;
- it has tests that fail without it, including the invalid inputs and the failure paths;
- it adds no periodic wake-up, no allocation in steady state and no thread outside
  `Worker`;
- this document describes it.

### 16.21 A domain is made only by whoever joins it (D-142)

**What.** The directory of a domain and its subdirectories are made only by
`Domain::ensure_private`, when somebody joins: a component, the daemon, or a command that
writes into the domain. The openings of `crom-shm` (`Epoch::open`, `BoxRing::open_named`, the
clock, the faults page) make their **file** inside a directory that already exists, never
the directory: if the domain was removed they fail with `NotFound`, and whoever called them
takes it as "the domain is gone" (the threads of the daemon wait and stop).

**How.** `crom_shm::files::subdir` makes a private directory and never its parents; it is used
for `control`, `status`, `trace` and the records of `crom-core`. Whoever writes and is part of
the domain joins first: claiming the clock (also in lockstep), restarting it, declaring a
fault. Asking what a domain that is not there declared gives an empty list; an entry of the
audit trail does not make the domain. In `cromd` the keeper of the audit trail makes
`audit.kept` without parents, and the pieces of the black box do not make their directory.
The special case `Epoch::open_existing` is gone. Tests stop the daemon before removing its
directory.

**Why.** Directories of removed test domains kept appearing in `/dev/shm` (hundreds, with only
`.epoch` or an audit ring): a test removed the domain and stopped the daemon, and while it
stopped one of its threads opened a file of the domain and made it again (the bridges of
services looping on `Epoch::open`, the keeper of the audit trail starting late), because each
of those openings called `create_dir_all`. Fixing each call would have been a patch that the
next caller would undo; one rule closes the whole class.

**Rejected.** Fixing each opening on its own (as `open_existing` once did).

**Rules.**
- An opening in `crom-shm` never makes a directory. A new piece of a domain that needs one
  gets it from whoever joins, through `ensure_private` or `subdir`.
- A test stops what it started before removing the directory it used.

**Status.** Implemented, with a test in `crom-shm` (every opening in a removed domain gives
`NotFound` and makes nothing) and `cromd/tests/removed_domain.rs`.

### 16.22 Tested from what the user wants, in every combination (D-173)

**Status.** Accepted by fmrico (2026-12-25); being implemented.

**Why.** On 2026-12-25, with more than 3000 tests passing, the audit, the stress bench and the
first examples written from a user's goal found defects in basic things: TF never updated in
an activity, `transition(t)` ignoring a class's own `on_transition`, the answers of one client
lost to another's traffic, discovery on the real-time thread, the description, the analysis
and the runtime disagreeing about the same cycle. The causes were in how CROM was tested:
- a feature was tested in the execution model that existed when it was written, not in those
  that came later (90 % of lines covered says nothing of combinations);
- tests and examples were written by the code's author, from the API as it was, and absorbed
  its workarounds;
- each layer was tested against itself, never against the others;
- everything ran small, short and on an idle machine.

**Decision: four rules, each with its tests in the battery.**
1. **The matrix.** Every feature that a step uses (topics, history and drain, services,
   actions, parameters, TF, life cycle, modes, shared state and mailboxes, triggers) is
   tested in every execution model (`Component::run`, activity, chain, triggered by data) and
   in every language that exposes it. The matrix is generated from one table of features and
   models, so that a new feature or a new model adds its row or column, not a list to
   remember; a cell that does not apply says why.
2. **Examples from the user's goal are acceptance tests.** The programs of the site's "Code
   examples" (each written first as a ROS 2 program, then in CROM) run in CI and must pass.
   When one needs a workaround, the API is fixed, not the example.
3. **Round trips between layers.** For each variant of the matrix: what the program runs, what
   `--crom-describe` says and what `crom check` analyses are the same contract (D-167); what a
   port accepted is what every binding shows (D-166).
4. **Under load.** The battery runs its timing-sensitive suites a second time with background
   load on part of the cores (stress-ng), so that what fails only under load fails at home.
   The stress bench (D-164) keeps its own dimensions.

**Rules.**
- A feature or execution model is not done until its row or column of the matrix passes.
- A defect found outside the tests gets the test that would have found it, in the matrix
  when it is a combination.

## 17. Packages, build, distribution and platforms

CROM is built, tested and released with the tools the ROS community already uses: its
packages are ordinary ROS packages, built with colcon, with dependencies resolved by
rosdep, and meant for the ROS buildfarm. This chapter describes the packages, how the Rust
core fits into that build, the repositories and their CI, the resource budgets and the
platforms.

### 17.1 A CROM package is a normal ROS package (D-18)

A package that uses CROM has a `package.xml` and a `CMakeLists.txt` (C++), or a
`Cargo.toml` (Rust), or is a Python package, and optionally `config/*.yaml` with the
description of its components (see D-11). A Rust package also has a minimal
`CMakeLists.txt` that calls cargo, so that colcon and the buildfarm build it without any
extension. There is no CROM build tool and no CROM package format.

**Why.** A user of ROS 2 already knows colcon, `package.xml` and rosdep, and a workspace
mixes CROM packages and `rclcpp` packages freely. The precedent for Rust on the buildfarm
exists: `zenoh_cpp_vendor` is a released ROS package that compiles Rust with cargo.

**Rejected.** A build system of CROM's own, or requiring a colcon extension for Rust:
either would make a CROM package something other than a ROS package.

**Rules.**
- Anything CROM needs at build time is found through `find_package` and `package.xml`
  dependencies with real rosdep keys.
- A package must build with plain `colcon build`.

**Status.** Implemented.

### 17.2 The ROS packages of the repository (D-35, D-63, D-94, D-120)

The Rust crates are internal; the unit of publication is the ROS package. The repository
holds these at its root:

| ROS package | Content | Released |
|---|---|---|
| `crom` | The whole Rust core (the crates of section 16.1): `libcrom_c`, the header `crom/crom.h`, the `crom` command, the `cromd` daemon, shell completion, and the sources of its crates for other Rust packages (D-39) | yes |
| `crom_cpp` | The C++ API, header-only over `libcrom_c` | yes |
| `crom_py` | The Python API, over `libcrom_c` through ctypes | yes |
| `crom_ada` | The Ada API. Built only where GNAT and `gprbuild` are installed; without them the package is skipped, unless `CROM_REQUIRE_ADA` is set, which makes their absence an error (CI sets it) | yes, where Ada exists |
| `crom_ts` | TypeScript and Node: `@crom/types` (messages and the answers of the tools, nothing native, also for a browser) and `@crom/node` (the C interface through koffi) (D-120) | yes |
| `crom_idl` | The CMake function `crom_interface_package()`, which generates once the types of a package of ROS 2 interfaces and installs them for everybody else (D-63) | yes |
| `crom_interfaces/crom_<pkg>` | One companion package per common ROS 2 interface package (`crom_std_msgs`, `crom_sensor_msgs`, `crom_geometry_msgs`, `crom_nav_msgs`, `crom_tf2_msgs`, `crom_rcl_interfaces`, `crom_lifecycle_msgs`, `crom_example_interfaces`… about twenty). Each is a `package.xml` and a three-line `CMakeLists.txt` calling `crom_interface_package(<pkg> DEPENDS …)` | yes |
| `crom_dds_bridge` | Optional. Topics between ROS 2 over DDS and CROM in one process, for hardware whose driver speaks only DDS (D-94). The only package that depends on `rclcpp` and a DDS RMW | yes, optional |
| `crom_bench` | The measurement bench: the same publisher and subscriber as CROM components (Rust, C++, Python) and as ROS 2 nodes | yes |
| `crom_guide_test` | Builds and runs the first package of the user guide as it is written there | no: a test only |

`crom_examples` (the examples in every language, which are also the tests of all pairs of
languages and ROS 2) is in its own repository (D-70). The repository also has `docs/`
(the user documentation and this document), `tools/` (the guards, the bench, the
reproducibility and Miri scripts), and `templates/` (a template of an extension package,
marked `COLCON_IGNORE`).

D-35 first counted five packages, then six with Ada. The table above is the present
state; the principle is unchanged.

**Why.** Few packages: each is a unit of publication per distribution, and the crates of
the core share one `Cargo.lock` and one `vendor/`, so releasing them as separate ROS
packages would multiply the release work without any gain. The interface companions are
in the same repository because a separate repository made every change to the generator
a change across two repositories.

**Rules.**
- A new language library is one ROS package `crom_<lang>` that depends on `crom` and only
  adapts the C interface.
- Types are generated once per interface package, at build time, with the ROS 2 names. A
  package of its own interfaces calls `crom_interface_package()` itself; a ROS 2 interface
  package that CROM does not control gets a companion `crom_<pkg>` in `crom_interfaces/`.
- Only `crom_dds_bridge` may depend on `rclcpp`. The core and the language libraries
  never do.
- `crom/package.xml` declares as `test_depend` every message package and every ROS 2 tool
  its tests use (`rmw_zenoh_cpp`, `demo_nodes_cpp`, `ros2cli`, `ros2node`, `ros2topic`,
  the message packages).

**Status.** Implemented.

### 17.3 How the core is built, and how another package uses its crates (D-30, D-39)

**The package `crom`.** `crom/package.xml` is an `ament_cmake` package with
`<build_depend>cargo</build_depend>` and `<depend>zenoh_cpp_vendor</depend>`. Its
`CMakeLists.txt`:

- finds cargo (the one of the build machine when cross-compiling) and `zenohc`
  (`find_package(zenohc)`, and `find_package(zenoh_cpp_vendor)` first when it is needed,
  section 17.6);
- runs `cargo build --release --workspace --bins --lib` with
  `--locked --offline --config source.crates-io.replace-with="crom-vendor"` and the
  `vendor/` directory of the package as that source;
- when `CMAKE_CROSSCOMPILING` is set, passes `--target` (`aarch64-unknown-linux-gnu` or
  `x86_64-unknown-linux-gnu`) and the linker of the CMake toolchain;
- installs `bin/crom`, `lib/crom/cromd`, `lib/libcrom_c.so.0` with its `libcrom_c.so`
  link, `include/crom/crom.h`, the shell completion (bash and zsh as environment hooks,
  fish in its vendor directory), and the test data other packages compare against
  (`share/crom/test/cdr_fixtures.txt`, `text_cases.txt`, `abi_layout.txt`);
- registers `cargo test --no-fail-fast --release --workspace` as the `ament` test
  `crom_cargo_test`, with a time limit;
- exports the environment hook `crom_library_path` (the name avoids a clash with the
  standard hook).

**Another Rust package.** `crom` installs its cargo workspace into `share/crom/cargo`:
`Cargo.toml`, `Cargo.lock`, the `crates/` directory without the tests, and `vendor/`. Its
CMake extras provide `crom_cargo_args(<variable>)`, which returns the cargo arguments that
point at those installed sources (`--locked --offline`, the vendored source, and
`patch.crates-io.crom.path` set to the installed `crates/crom`, plus the target and linker
when cross-compiling), and `crom_cargo_output()` for the output directory. The other
package declares `crom = "<version>"` in its `Cargo.toml`, has its own `Cargo.lock`, and
builds with those arguments: no network, and no path into the source tree of another
package. To work inside a workspace with cargo directly, a `.cargo/config.toml` in the
package points at `../crom`; the CMake build overrides it.

**Vendored dependencies.** The released workspace has one third-party crate, `libc`, in
`crom/vendor/`. `crom-idl` has none (it has its own SHA-256 and JSON). Test-only crates
(`loom`, `proptest` and the roughly fifty crates they bring) are in `verify/`, outside the
workspace. `crom_ts` vendors the pinned source tarballs of koffi and of the TypeScript
compiler with their checksums (`crom_ts/vendor/SHA256SUMS`); colcon compiles koffi from
source, with no npm and no precompiled binary at build time.

**Why.** The buildfarm builds without network. A build that passes on a development
machine only because the crate cache is already full is not a build that passes: when
this was tested with an empty cache, `--offline` could not even find `libc`. Installing
the sources of the crates lets a Rust package of a user be an ordinary ROS package that
depends on `crom`, with the same versions the core was built with.

**Rejected.** Publishing the crates only on crates.io and letting each package download
them: it needs network at build time and separates the version of the crates from the
version of the installed `libcrom_c` and `cromd`.

**Rules.**
- Nothing downloads at build time. A new third-party dependency is vendored with its
  checksum, builds offline, builds with Rust 1.75 and is justified against D-89.
- `Cargo.lock` is versioned and stays in the format that Rust 1.75 reads (format 3).
- Test-only dependencies go to `verify/` or `gentest/`.
- What other packages need from `crom` at build or test time is installed by `crom`, not
  read from its source tree.

**Status.** Implemented. Verified by copying two packages out of the tree and building
them with colcon against the installed `crom`, with an empty crate cache and Rust 1.75.

### 17.4 Pixi is the development environment; colcon is the build (D-17, D-70)

The first decision was Pixi as build system and environment, because `pixi-build-ros`
builds ROS packages from their `package.xml` without colcon. D-70 revised it: the
documented way to build, and the CI, are colcon in a ROS 2 Rolling workspace. Pixi stays
as the development environment of the core and as one way to deploy.

The `pixi.toml` at the root resolves ROS 2 Rolling from RoboStack for `linux-64`,
`linux-aarch64`, `osx-arm64` and `win-64`, sets `RMW_IMPLEMENTATION=rmw_zenoh_cpp`, and
defines features and tasks:

| Feature | For |
|---|---|
| `dev` | the latest stable Rust and `cargo-llvm-cov` |
| `msrv` | Rust 1.75, the oldest toolchain that must keep working |
| `colcon` | checking that the workspace builds with colcon inside Pixi |
| `pkg` | the CROM packages built from source by `pixi-build-ros`, as a user would get them |

Tasks: `test`, `test-release`, `lint`, `fmt-check`, `coverage`, `verify-model`,
`verify-loom`, `verify-gen`, `interop`, `router`. They call cargo through
`tools/cargo.sh`, which runs it in a clean environment (`env -i`), under a memory cap
(`CROM_MEM`, 8 GiB by default, through a systemd scope; `CROM_NO_SCOPE=1` skips it) and a
hard time limit (`CROM_TIMEOUT`).

Each package also has its own `pixi.toml`, which is what `crom deploy` uses to build
conda packages for a robot (see D-75, D-76).

**Why.** `pixi-build-ros` is still a preview (R-4), and the buildfarm builds with colcon
and the distribution's cargo. A project that wants to live in the ROS distributions must
be tested the way they build it.

**Rules.**
- A change must build with `colcon build` from the root of a workspace against the apt
  packages of ROS 2 Rolling. Building only under Pixi is not enough.
- A new package has both a `package.xml` (the truth for dependencies) and a `pixi.toml`.

**Status.** Implemented.

### 17.5 Repositories, layout and CI (D-70)

**Repositories.** `crom-robotics/CROM` holds the packages at its root, with no `src/`
directory: it is cloned into the `src/` of a colcon workspace. `crom-robotics/crom_examples`
is separate; it brings CROM in with a `crom.repos` file (vcstool), and its
`.cargo/config.toml` points at `../CROM/crom`. The tests of all pairs of languages and
ROS 2 run in the CI of the examples, which also runs daily against CROM's `main`.

**CI.** The workflow `.github/workflows/ci.yml` runs on every push to `main` and every pull
request; two more run every week and by hand: `fuzz.yml` (`cargo fuzz`, 7.13) and `miri.yml`
(Miri, one job per crate, 16.18). Every job runs in an official `ros:<distribution>`
container image (Rolling unless the job says another) with
`--shm-size=2g` (the store lives in `/dev/shm` and Docker gives 64 MB by default).
Dependencies come from the `package.xml` files with `rosdep install`, so the CI also
checks that they are declared. Packages are installed as root; builds and tests run as
the unprivileged user `ci`.

| Job | What it does |
|---|---|
| `colcon` | `colcon build` with Ubuntu's cargo, as on the buildfarm, with `CROM_REQUIRE_ADA=1`; then `colcon test --parallel-workers 1` and `colcon test-result` |
| `lint` | `cargo fmt --all --check` and `cargo clippy --workspace --all-targets -- -D warnings` for `crom` and `crom_bench`; `cargo deny` (Aud-18); then `tools/unsafe_budget.sh`, `tools/one_way.sh` and `tools/public_api.sh` |
| `test` | with stable Rust: `cargo build -p crom-sys`, `cargo test --no-fail-fast --workspace`; the memory budgets in release (5.17); the tests of `crom_bench` with their limits (5.10, 13.7); the tests against real ROS 2 nodes, also with a secured `rmw_zenohd` (`-p crom-zenoh -p cromd --test ros_interop -- --ignored`) |
| `reproducible` | `tools/reproducible.sh crom`: builds twice in two places and compares the binaries; then `crom sbom` writes the SPDX file, kept as an artifact (D-114) |
| `msrv` | Rust 1.75, `--workspace --locked --offline` from `vendor/`: build and tests of the core, tests of `crom_bench` |
| `verify` | the model tests (`model`, `ring_model`), the `loom` interleavings in release mode with `--cfg loom`, and `gentest` (the generated code of the installed interfaces) |
| `lyrical`, `jazzy` | the `colcon` job in the image of that distribution (13.10) |
| `cross` | everything compiles for `aarch64` and `armv7` with Ubuntu's cross compilers (what links `libzenohc` is checked, not linked); the tests of `crom-shm`, `crom-core`, `crom-idl` and `crom-formats` run there under `qemu-user` (Aud-28) |
| `coverage_core` | branch and condition coverage of the safety core with nightly Rust, against its exceptions (22.14) |
| `coverage` | `cargo llvm-cov --workspace`, which fails under 90 % of lines (Aud-21), to an lcov file uploaded to Codecov (the upload does not fail the job) |
| `manager-web` | the pages of Crom Manager: `npm ci`, their tests with a coverage floor, and the build, which must give the `web/dist` kept (19.15) |

**Why an unprivileged user.** Root has no limits on real time or locked memory and owns
every file, so the tests that check how CROM refuses those conditions cannot fail as
root, and failed for the wrong reason. Running as a user is also how a user runs. The user
is still given real time (Aud-6, 8.3), and `CROM_REQUIRE_RT=1` and `CROM_REQUIRE_OPENSSL=1`
make a missing permission or a missing `openssl` a failure instead of a silent skip.

**Lessons that became rules.**
- With the apt packages `zenohc` lives under `opt/zenoh_cpp_vendor`: the CMake does
  `find_package(zenoh_cpp_vendor)` when `zenohc` is not found directly, and `crom-zenoh`
  looks there.
- The generated Ada silences the warning about padding in record containers, which
  `-gnatwe` turned into an error with `test_msgs`.
- A test never executes a program from `/dev/shm`: Docker mounts it `noexec`. Tests write
  their executables from a child process.
- Docker's default seccomp profile refuses `futex_waitv` with `EPERM`: it is taken like
  `ENOSYS`, and the process looks at its slots instead of waiting on all of them at once.
- `qemu-user` answers for itself what a process reads of `/proc/<pid>/stat`: a test that reads
  it about its own process asks another process (`cat`).
- A machine of 32 bits refuses the largest geometry of a slot (1 GiB there, 1 TiB on 64 bits)
  instead of overflowing (found by `cross`).
- `colcon test` runs with one worker: the tests start daemons, routers and child
  processes and measure time.

**Rules.**
- Every job stays in a `ros:<distribution>` image with rosdep; nothing in CI depends on Pixi.
- A new check that guards a design rule goes into the `lint` job as a script in `tools/`
  with a list that only goes down.
- After a push, the run of that exact commit is the one that counts.

**Status.** Implemented. Pending: Codecov activated for the repository.

### 17.6 The workspace builds with what the buildfarm has (D-30, D-33)

Two constraints of the ROS buildfarm shape the core: the Rust toolchain is the one of the
distribution's Ubuntu, and there is no network during a build.

**Minimum Rust: 1.75.** It is the version in Ubuntu Noble. It is declared in the
workspace (`rust-version = "1.75"`), pinned in the Pixi feature `msrv`, and checked by the
`msrv` job. It implies `Cargo.lock` in format 3 and no newer language feature or library
function. The edition is 2021.

**No network.** Section 17.3 describes the vendoring. The released `Cargo.lock` has one
external dependency.

**Zenoh through `libzenohc` (D-33).** `crom-zenoh` does not use the Rust crate `zenoh`.
It calls the C library that ROS installs with `zenoh_cpp_vendor`: the same Zenoh version
that `rmw_zenoh` uses in that distribution. The types of zenoh-c are opaque blocks whose
size changes between versions, so a small C wrapper (`crom-zenoh/shim/`, a few hundred
lines) keeps them behind pointers and offers a stable interface of its own; `build.rs`
compiles it with the system C compiler, with no build dependencies. Access to Zenoh is
behind the cargo feature `zenohc`, on by default; without it the crate offers only the
`protocol` module, which needs nothing native.

**Why.** Using the distribution's own Zenoh gives wire compatibility with `rmw_zenoh` of
that distribution by construction, adds zero crates, and keeps a heavy Rust dependency
tree out of the buildfarm (the figures are in section 16.16).

**Rejected.** A newer Rust installed by the build (not possible on the buildfarm).
The Rust crate of Zenoh (section 16.16). Using the zenoh-c types directly from Rust
(their sizes change between versions).

**Rules.**
- Code must compile with Rust 1.75. A feature that needs a newer compiler waits until the
  oldest supported distribution has it.
- `crom-zenoh` talks to Zenoh only through the shim; a new Zenoh function is added to the
  shim and wrapped in `session.rs`.
- `find_package(zenohc)` must keep working with both layouts: the deb packages and
  RoboStack.

**Status.** Implemented and verified with an empty crate cache: `colcon build` and
`colcon test` without network, the isolated Pixi build, and Rust 1.75.

### 17.7 The core is designed for the small machine (D-31)

CROM's machinery must not take from the robot's computer what the robot's algorithms
need, and it must fit a small board. The budgets:

| Resource | Target |
|---|---|
| Resident memory of `cromd` at rest | < 10 MiB |
| Overhead per component, without its data | < 1 MiB |
| Store overhead per slot | hundreds of bytes plus the declared buffers |
| CPU at rest | 0: no polling, everything wakes by event |
| Threads per process | those of its components plus one of the core |
| Allocation in steady state | none |

Design consequences:

- **`no_std` where it matters (D-19).** The slot format and the pinning protocol of `crom-shm`
  (`protocol` and the segment layout) use only `core`, with no allocation, so that a
  `no_std` profile can reuse them over static memory. Code that depends on the operating
  system is in separate modules.
- **No async runtime in the core.** No tokio and no background threads in components.
  The only asynchronous code is Zenoh's, inside the daemon.
- **A replaceable gateway.** On a computer the daemon uses `libzenohc`; on a small Linux
  device it could use zenoh-pico, which fits in hundreds of KiB.
- **What is optional can be left out at build time.** The design asks that TF, recording,
  parameters and ROS services be cargo features, so that a sensor that only publishes
  does not link them. As built, the only feature is `zenohc` of `crom-zenoh`.
- **Cross-compilation.** `aarch64` and `armv7`, and a bare-metal `thumbv7em` target for
  the `no_std` crates. As built, the CMake of `crom` and `crom_cargo_args()` cross-compile
  to `aarch64` and this is used by `crom deploy` (D-76); it is not yet a CI job.
- **Measurements on small hardware.** The bench also runs on a Raspberry Pi, not only on
  the development computer. This rule was earned: an early `cromd` used about a third of
  a core of a Pi at rest, which the laptop did not show.

The CPU budget is the one most worked on. After D-96 an idle `cromd` makes about 6
wake-ups per second (from 75) and uses about 0.03 % of a core, and a crossing topic with
no messages costs no wake-ups at all.

**Why.** Robots run on embedded computers shared with perception and control. A
middleware that polls takes CPU and, worse, adds jitter to the real-time cycles it is
meant to protect.

**Rules.**
- No busy polling and no periodic wake-up in CROM machinery (section 16.7).
- No allocation in steady state on the path of a cycle; a test with a counting allocator
  checks it.
- No new background thread in a component.
- A new mechanism states its idle cost, and it is measured on the small board.
- The `core`-only modules of `crom-shm` stay free of `std` and of allocation.

**Status.** Partly implemented. The CPU, thread and allocation rules are in force and
tested; the memory budgets are measured and guarded (Aud-26, 5.17); the repeatable bench has
its gate (Aud-25, 13.7); `aarch64` and `armv7` are built and the core tested there in the CI
(Aud-28, 17.5). The optional features and the zenoh-pico gateway are design intent. After
1.0: the embedded profile (section 17.9).

### 17.8 Three levels of platform support (D-32)

| Level | Platforms | What it offers |
|---|---|---|
| 1. Complete | Linux x86-64 and aarch64 | Everything, with real time (`PREEMPT_RT`). Where robots run |
| 2. Functional | macOS (arm64) and Windows (x64) | Publishing, reading, parameters, tools and working together with ROS 2, without real-time scheduling or deadline guarantees. For developing and for tools on a laptop |
| 3. Reduced | Microcontrollers | The profile `microm` (section 17.9) |

At level 2 the execution model is the same (components, `step()`, the snapshot per cycle,
the logical clock), but `crom check` warns that deadlines are not guaranteed and
`crom doctor` says so. The memory isolation (D-3) is kept where the system allows it:
read-only views exist on both.

What a port of level 2 has to provide:

| Piece | Linux | macOS | Windows |
|---|---|---|---|
| Segments | files in `/dev/shm` and `mmap` | `shm_open` and `mmap` | `CreateFileMapping` and views |
| Process alive | `/proc`, `pidfd` | `libproc`, `kqueue` | a process handle |
| Wake on data | `futex` | `os_sync_wait_on_address` | `WaitOnAddress` |
| Scheduling | `SCHED_FIFO`, `SCHED_DEADLINE` | normal threads | normal threads |
| Supervision | systemd | launchd | a Windows service |

**The portability rule, in force now.** No call that is specific to an operating system
appears outside the platform modules of `crom-shm`: `sys.rs` (every system call, D-89),
`map.rs`, `proc.rs` and `rt`. The rest of the code uses only portable `core` and `std`.
This is the same enclosure D-89 made for safety, and it is what makes a port a matter of
writing those modules again and not of searching the whole code.

A feature that depends on a Linux-only primitive (the priority-inheritance futex of
`Guarded`, D-98; sealed memory with `memfd`, D-113; `pidfd`) belongs to level 1 and sits
behind the platform modules, with a defined behaviour where the primitive is missing.

**Why.** Robots run Linux, and real-time guarantees are only claimed where the kernel
can give them. Developers, however, also use laptops with other systems, and RoboStack
publishes ROS 2 Rolling and `rmw_zenoh_cpp` for the four platforms of levels 1 and 2, so
the tools and a development setup are worth supporting there without promising timing.

**Rejected.** Claiming real time on macOS or Windows: neither offers the scheduling
needed. Certifiable operating systems (QNX, VxWorks) and partition hypervisors are a
separate line of work (C-10), after 1.0.

**Rules.**
- No `libc::` call, `/proc` path or `cfg(target_os)` outside the platform modules.
- A new mechanism names its primitive per platform, or declares itself level 1.
- Documentation never promises deadlines outside level 1.

**Status.** Level 1 is implemented and is the whole of 1.0. Levels 2 and 3 are after 1.0.
The design asked for CI to build the system-independent crates on macOS and Windows from
the start; today the CI is Linux only, so the portability rule is kept by review and by
the enclosure of D-89.

### 17.9 Embedded: the `microm` profile (D-31, D-32)

`microm` is the designed level-3 profile: a `no_std` library without dynamic allocation
that reuses the slot format and the generated types of the core as they are, and that
makes a microcontroller one more machine of the system, reaching the robot's router with
zenoh-pico (serial, UDP; CAN to be verified) and checked by `crom check` like any other
machine. It is not a ROS package: it would be distributed as a Rust crate.

**Rules.** Until it exists, its only effect on the code is the rule of section 17.7: the
protocol and layout modules of `crom-shm` and the generated types use only `core`.

**Status.** After 1.0. Nothing is built.

### 17.10 Distribution channels (D-35, D-70)

CROM is meant to be installed with one command, through the channels ROS users already
have:

- **The ROS buildfarm**, with bloom: deb packages per distribution. This is why the build
  obeys D-30. Rolling is the development target; Lyrical and Jazzy are built and tested
  in the CI too (13.10) and are the distributions to release; not Humble.
- **conda, through RoboStack**: the same packages for Pixi and conda users, and what
  `crom deploy` installs on a robot. Build notes already learnt: find `zenohc` before
  `zenoh_cpp_vendor`; `crom_ada` is not published where there is no Ada compiler.

The first design also listed a conda channel of the project on prefix.dev, crates.io for
the Rust crates and PyPI for `crom_py`. They are not part of the 1.0 plan: a Rust or
Python package of a user gets CROM from the installed ROS package (section 17.3), which
keeps one version of the core per installation.

**Rules.**
- One version number for all the packages of the repository
  (`[workspace.package] version`, and the `package.xml` files).
- Nothing is released that the buildfarm could not build.
- The name is checked against trademarks and package registries before the first public
  release (R-7).

**Status.** Planned for 1.0: the buildfarm release with bloom and the conda packages in
RoboStack; Codecov activated; the published reference documentation.

### 17.11 What is released is what was built (D-114)

The supply chain has its own decision, D-114, described with deployment and security.
Three of its parts touch this chapter: the `reproducible` job proves that the same
sources give the same binaries wherever they are built (`tools/reproducible.sh`);
`crom sbom` writes an SPDX description of what CROM is made of, kept by CI; and the rule
"no foreign binaries" is why koffi and the TypeScript compiler are vendored as source
(section 17.3). The format registry `docs/formats.md` that D-114 started is the one D-118
extends to text (section 16.9). What is signed on the robot is the whole release as it is
there after building, checked before any of it runs (D-169, 20.13).

**Rules.**
- A change must not make the build depend on the path, the time or the machine where it
  runs.
- A vendored archive is pinned by checksum.

**Status.** Implemented; see D-114.

### 17.12 Planned work for packages, build and platforms

| Id | What | When |
|---|---|---|
| — | Packages on the ROS buildfarm (bloom) and in conda (RoboStack); Codecov activated | 1.0 |
| — | Features to leave out optional parts at build time; a zenoh-pico gateway | design intent, not scheduled |
| D-32 | macOS and Windows (level 2) | after 1.0 |
| D-31 | `microm`, a microcontroller as a machine of the system (level 3) | after 1.0 |
| C-10 | Certifiable operating systems (QNX, VxWorks) and partition hypervisors | after 1.0 |

Done from this list: the audit of third-party crates (Aud-18), the coverage gate (Aud-21),
the repeatable bench (Aud-25), the memory budgets (Aud-26), cross-compilation in the CI
(Aud-28) and the distributions (Aud-29).

## 18. Extending CROM

This chapter describes how CROM is built so that a contribution that extends it is easy to
write and cannot diverge from the core: the public API that tools are written against,
user commands, what is and is not an interface, and the design rules of the two planned
consumers of that API.

### 18.1 The principle: every `crom` command could have been written by a contributor (D-125)

`crom` is the command-line tool (`crom ps`, `crom top`, `crom graph`, `crom topic`, `crom
bag`, `crom clock`, ...). The test case that defined D-125 was: if `crom bag` did not
exist, could a contributor write it as a package of their own? Before D-125 the answer was
no. The hook for user commands existed (D-107), and the `--json` answers were versioned,
but the built-in commands read from inner crates (`crom_core`, `crom_shm`) that have no C
interface, and what they did (the graph view including nodes outside CROM, MCAP, the domain
clock, lockstep, the text of type definitions) was not reachable from C++, Python, Ada or
TypeScript, and only partly from Rust.

The principle: what a command needs from the core is in the public API (the crate `crom`)
and in the C interface (D-88), so an extension in any language reaches the same as `crom`.
The commands of `crom` are the first clients of the public API. That is what keeps the API
sufficient: if `crom` can only use what a contributor can use, a missing capability shows
up in CROM's own code first.

The plan had eight steps, Ext-1 to Ext-8: an audit; the system view as API; time and
replay; complete types; formats as a library; the contract of an extension; a test kit;
and a proof. The sections below describe the result of each.

**Why.** CROM is a contribution to the ROS ecosystem, and an ecosystem grows by packages
written outside the core repository. A core that only its authors can extend would force
every new tool either into the core or into reading internal files that change without
notice. The same API also serves the planned operator console and agent servers, which are
consumers like any extension.

**Rules.**
- A capability exposed to tools exists once in the core, with a C function, a binding in
  the five languages and an example in each.
- A new or changed `crom` command uses the public API of the crate `crom`. If it needs
  something from inside, the fix is to design that as public API, not to add an exception.
- Move, do not redo: when something internal becomes public it is moved whole, and the old
  path re-exports it, so behaviour and tests stay the same.
- New `unsafe` is counted and agreed before it is written (D-89).

**Status.** Implemented, with the pending items listed in each section.

### 18.2 User commands: `crom-<name>` (D-107)

`crom foo args...`, when `foo` is not a built-in command, executes the program `crom-foo
args...`, as `git` and `cargo` do.

- **How it is found.** On the `PATH`, and in `lib/<package>/` of installed packages
  (`lib/*/` under `AMENT_PREFIX_PATH` and `CONDA_PREFIX`). So a colcon or pixi package that
  installs `crom-foo` adds the command. By convention the package is named
  `crom_ext_<name>`.
- **Built-in commands cannot be shadowed.** `crom-ps` does not change `crom ps`. The list
  of built-ins is taken from the CLI's grammar table, so this holds automatically for new
  built-ins. If there are two `crom-foo`, the first on the `PATH` wins and `crom help`
  warns about the duplicate.
- **Its environment.** The extension is run with `exec`, and its exit code is the exit code
  of `crom`. It receives the context `crom` resolved:

  | Variable | What it is |
  |---|---|
  | `CROM_DOMAIN` | the number of the domain |
  | `CROM_DOMAIN_DIR` | the directory of the domain (its shared memory) |
  | `CROM_ZENOH_ROUTER`, `CROM_SECURITY_DIR` | the router and the security settings, if set |
  | `CROM_CLI` | the path of `crom`, to call it back |

  `ROS_DOMAIN_ID` and `CROM_SHM_DIR` are the user's, as for `crom`, so the API finds the
  same domain.
- **Help and completion.** `crom help` lists extensions separately, with the first line of
  `crom-foo --help` if it answers within 1 s. Shell completion knows them for the first
  word.
- **Output for programs.** The query commands take `--json`: `ps`, `top`, `topic list`,
  `topic info`, `graph`, `clock`, `mode`, `mode log`, `lifecycle list`, `lifecycle get`,
  `param list`, `param get`, `check`, `trace stats`. The JSON has the same content as the
  text, built from the same data (`trait Answer { text, json }`), and carries a `"version"`
  field for its format. `--json` on a command that does not offer it says so. The JSON
  writer and reader are CROM's own, with no dependency.
- **Any language.** Two examples are installed by `crom_examples`: `crom-hello` (Python,
  reads `crom ps --json` by calling `crom` back) and `crom-topics` (`crom topic list`
  written again with the API only).

**Why.** It allows extensions to live in their own packages and repositories, installed
apart, without touching the core. It costs nothing when unused: the search happens only
for an unknown command, and an unknown command with no extension still says "unknown
command" with the closest built-in.

**Rules.**
- A built-in command is never shadowed by an extension.
- Every `--json` answer carries `"version"` and says the same as the text form; tests parse
  both and compare. Within a version fields are only added. The `--json` format is one of
  the versioned formats of `docs/formats.md` (D-114).
- Text and JSON come from the same data, so they cannot say different things.
- A new command or flag of `crom` is added to the grammar table (`crom_cli::grammar`) and
  nowhere else; parsing, help and completion come from it (D-118).
- An extension reads `"version"` and refuses one it does not know instead of guessing.

**Status.** Implemented. Not done, and optional: completion of what follows an extension
name (`crom-foo --complete`).

### 18.3 What is a public interface and what is not (D-125)

An extension, a tool or a consumer builds on exactly these:

| Interface | Where | How its version is known |
|---|---|---|
| The Rust API | crate `crom` (and `crom-formats`) | the crate version |
| The C interface | `libcrom_c`, `<crom/crom.h>` | `crom_abi_major()`/`crom_abi_minor()` against `CROM_ABI_MAJOR`/`CROM_ABI_MINOR` (15.3) |
| The language APIs | `crom_cpp`, `crom_py`, `crom_ada`, `crom_ts` | they check the ABI when they load |
| The `--json` answers | `crom <command> --json`, `crom::system::answer`, `crom_system_view` | the `"version"` field (1) |
| The versioned file and wire formats | `docs/formats.md` | each format's own version |
| The extension contract | `docs/extending.md` | the environment variables above |

Nothing below the API is an interface: the files and pages of a domain directory, the
layout of shared memory, the daemon's mailbox, the keys the daemons use on Zenoh, and the
inner crates `crom_core`, `crom_shm`, `crom_zenoh`, `crom_idl`. They change between
versions without notice. Some of them are versioned (the store format, the status page,
the mailbox requests), but that versioning exists so that two CROM processes of different
versions refuse each other clearly, not so that third parties read them.

Some things stay internal on purpose, with a written reason: the code generators,
security, access control and routers, the checks of `crom deploy` and `crom check`, the
terminal handling, the thread helper `Worker`, and the server side of remote remapping
(`crom::remote::{remap_here, reset_here, wire}` are `#[doc(hidden)]`: they are what the
daemon does when another machine asks, never what a tool does).

**Why.** A small, explicit surface is what can be kept stable, tested and frozen. Internal
formats must remain free to change for performance and safety reasons; a tool that read a
status page directly would break silently at the next layout change, or worse, read it
wrongly.

**Rules.**
- Do not build on anything below the API, even if it is readable today. If the API lacks
  something, add it to the API.
- Do not make an internal item public by widening its visibility; design the function, its
  C form and its bindings.
- Management data has one shape, the versioned `--json` answers. Do not create a second
  shape for the same information.

**Status.** Implemented; frozen at 1.0 by Aud-23.

### 18.4 The audit and the guard `tools/public_api.sh` (D-125)

The audit (Ext-1) listed, for each command of `crom` and for `cromd`, what it used that was
not public API. Every command except `trace` used something. The findings fell into three
families: gaps to close because a contributor would need them (the system view, the type
registry and dynamic CDR, store inspection, setting the domain clock, the formats, the
daemon mailbox); things reasonably internal (listed in 18.3); and small fixes
(`crom::picture::Picture` was public but its fields had types that `crom` did not export,
so it could be received but not named; the CLI used inner functions where public
equivalents existed, such as `crom::daemon::held`; several uses were only a matter of
import path).

The small fixes were made first: `crom::picture` re-exports everything a `Picture` carries
(`EndpointRecord`, `Direction`, `TypeHash`, `SlotInfo`, `ReaderInfo`, `StatusInfo`,
`CycleStatus`, the `CYCLE_*` states), and the CLI calls through `crom` whatever was already
public (`names`, `Domain`, `rt`, `shutdown`, `cdr`, `monotonic_now_ns`).

Then the guard. `tools/public_api.sh` counts, per module and file, what the sources of
`crom-cli` (not its tests, not comments) take from `crom_core`, `crom_shm`, `crom_zenoh`
and `crom_idl`.

- Exceptions carry their reason inside the script, in a `KEEP` table: keys, security,
  routers, policy, ROS arguments, host name, units and dates, the terminal, files,
  generators, the software bill of materials and `Worker`.
- Everything else is listed in `tools/public_api.txt` (lines of module, file, count), and
  that list may only go down, like the `unsafe` budget.
- `tools/public_api.sh` checks and fails if the CLI reaches inside again; `--update` lowers
  the list to the current state; `--init` creates it once. It runs in the test battery and
  in CI.

The count went from 47 uses to 2 as the steps below were done. The two left are
`crom_shm::pid_runs` in the deploy flow and `crom_shm::sealed` in `crom check`.

**Why.** A principle without a guard erodes: the next command written in a hurry would
reach inside again. A count that can only go down makes the erosion a failing test.

**Rules.**
- `tools/public_api.txt` only goes down. A change that needs it to go up is redesigned.
- A new exception in `KEEP` needs a one-line reason and the maintainer's agreement.

**Status.** Implemented.

### 18.5 The system view: `crom::system` (D-125, D-123, D-151)

The system view is what `crom ps`, `top`, `graph`, `why` and the list commands gather: the
components and their cycles, ports, topics with their writers and readers here and on
other machines, the nodes that are not CROM components (the ROS 2 nodes of the graph), and
machines that have gone silent. It extends D-123 (one component, one topic) to everything.

It used to live in `crom-cli`. It was moved whole to `crom::system`: the snapshot
(`View`, made of this machine's picture, the daemon's graph snapshot, the daemon's network
and the access rules, plus those of other machines), the rows computed from it, the
answers as text and as JSON, and the shapes of D-120. The CLI keeps modules of the same
names that only re-export.

- Rust: `crom::system::View` with `take` / `take_all`, and rows as data: `nodes()`,
  `topics(before)`, `edges()`, `why(topic) -> Diagnosis`, `services()`, `actions()`,
  `lifecycles()`.
- `crom::system::answer(domain, what, argument)`, with the table `ANSWERS`, gives the
  `--json` of `ps`, `graph`, `topic list`, `topic info`, `clock`, `lifecycle list` and
  `lifecycle get`. `Watch` gives `top`, which needs the previous snapshot. The CLI calls
  this same function.
- C: `crom_system_view(const char * what, const char * argument, char ** json)`, where
  `what` is the name of the answer (`"ps"`, `"graph"`, ...), and the JSON is freed with
  `crom_string_free`; and `crom_system_watch_create`, `crom_system_watch_look`,
  `crom_system_watch_destroy` for `top`. A bad `what` or argument is `CROM_ERR_ARGUMENT`, a
  read failure `CROM_ERR_IO`, a call inside a step `CROM_ERR_WOULD_BLOCK`.
- Bindings: C++ `crom::system_view` / `crom::system_watch` (text); Python
  `crom.system_view` / `crom.system_watch` (parsed); Ada `Crom.Manage.System_View` /
  `System_Watch`; TypeScript `systemView` / `systemWatch`, typed by `SystemAnswers` in
  `@crom/types`.
- A tool looks at a domain without being a component: what it reads does not make it
  appear in `crom ps` or in the ROS 2 graph.
- Example: `look_around` in the five languages.
- **From a step (D-151).** Looking at the graph may wait for other machines, so a step cannot
  do it. `manager.system_view(what, argument)` returns a request like every other order of
  the `Manager`: its thread does it, and a later step looks at the outcome without waiting.
  The `graph` answer has `ends`, one entry per endpoint this machine sees (topic, node,
  direction, its own type, origin, machine, alive or not), for programs; `boxes` and `links`
  are for people. Example `lookout`.

**Why.** One C function that returns JSON, instead of a family of structures, because the
JSON is the same shape as `--json`, its TypeScript types already exist, the four non-Rust
languages read JSON natively, and it costs four functions' worth of `unsafe` instead of
dozens. The human-readable text moved to the core too (a deviation from the first
proposal, which moved only the data), so that an extension can say exactly what `crom`
says and there are not two forms.

**Rules.**
- The CLI's `--json` and the C function give the same text for the same domain (a test
  checks it).
- A new answer is added to `ANSWERS` with its `Shape`, and `answers.ts` is regenerated.
- Looking at the system never adds a component, a reader or a graph node.

**Status.** Partly implemented: there is no JSON answer yet for `why`. The answers now include
`node list`, `service list` and `action list` with the origin of each (13.19), the journal of
the domain (`mode`, `mode log`, `audit`, `blackbox`, `blackbox incidents`, `blackbox show`),
`param describe`, and the traces (`trace stats`, `trace spans`, 8.15).

### 18.6 Store inspection: `crom::inspect` (D-125)

`crom::inspect` is the public form of what `topic echo` uses for its diagnostics and `bag`
for discovery: `Changes` (the domain's counter of writers, which changes when a writer
appears or leaves, so a tool can sleep until the set of topics changes instead of polling),
`slots(domain, topic)` (each writer of a topic with its memory and its readers), and
`refused_by` (who was refused a seat and why, built on `slots`). `crom::system` re-exports
the service suffixes (`REQUEST_SUFFIX`, `REPLY_SUFFIX`).

**Rules.**
- Inspection reads bookkeeping only; it never takes a reader seat.

**Status.** Implemented in Rust. In C it is not needed for one topic
(`crom_system_view("topic info")` gives it); the change counter in C is postponed until an
extension asks for it.

### 18.7 Types and generic ports: `crom::types` (D-125, D-94)

A tool that works with any topic needs the type registry: which types are installed, the
text of a type's definition together with the types it contains (in ROS 2 format, which is
what MCAP and other ROS 2 tools ask for), its hash, and a way to format a message it does
not know at compile time.

- Rust: `crom::types` with `format_message`, `installed_interfaces`, `installed_types`,
  `definition`, `installed_definition(type)` (an error if the type is not installed, or is
  a part of a service or action, which has no text of its own), `installed_json()`
  (`{"version":1,"interfaces":[...],"types":[...]}`, sorted), and the registry under public
  names (`Registry`, `ShareDirs`, `MemorySource`, `Source`) for other sources, as tests
  use.
- C: `crom_type_definition(type, char ** text)` and `crom_types_installed(char ** json)`,
  next to the existing `crom_describe_type` (JSON with fields and hash).
- Bindings: C++ `crom::type_definition` / `crom::installed_types`; Python
  `crom.type_definition` / `crom.installed_types`; Ada
  `Crom.Generic_Topics.Type_Definition` / `Installed_Types`; TypeScript `typeDefinition` /
  `installedTypes`. Example: `type_info` in the five languages.

A *generic port* carries already-serialised CDR bytes for a type given by name at run
time; it is what a recorder, a relay or a bridge uses. Rust has `connect_in_bytes` /
`connect_out_bytes` (D-94); C++ `connect_in_generic` / `connect_out_generic`; Python the
same names, giving `GenericIn` / `GenericOut`; Ada `Crom.Generic_Topics` with `Take`,
`Set`, `Wait`. They are built on the existing C functions (`crom_connect_in` with the type
name, `crom_in_take`, `crom_out_set`); no new C was needed. Bytes without a CDR header are
rejected. Example: `raw_relay`. In TypeScript a port is always opened by type name and
decodes with the codec built from the core's description, so it handles any installed type
without generated code; it has no raw-bytes port.

**Why.** Code generation stays internal (it is a build tool, not something an extension
calls), but the knowledge of types is what makes generic tools possible, and it had been
reachable only from inside.

**Rules.**
- Type names are the ROS 2 names everywhere (`pkg/msg/Name`).
- A generic port checks the type name and hash like a typed one; it is not a way around
  the type check.

**Status.** Implemented.

### 18.8 The domain clock as API: `crom::clock` (D-125)

The domain clock (D-117 and the clock decisions it builds on) could be read by anyone but
set only through an implicit protocol: write a file and notify the daemon. `crom::clock`
replaces that protocol with functions.

- `Pin` is what the clock is pinned to: `System`, `Sim`, or `Gazebo(world)`, with `parse`
  and `Display`. It is the single rule of what a pin is, used by the CLI, by `cromd` and by
  C.
- `pin(domain, Option<&Pin>)` tells the daemon (error `Unanswered` without a daemon);
  `pinned(domain)` reads it; `restart(domain) -> Restarted { before, after }` restarts the
  clock epoch (error `Closed` in a sealed system without `faults: allowed`, checked in the
  core; `Parameter` if a source holds the clock).
- CLI: `crom clock pin`, `crom clock unpin` and `crom fault clock-reset` are built on
  these.
- C: `crom_clock_pin` (NULL unpins), `crom_clock_pinned`, `crom_clock_restart`.
- Bindings: C++ `crom::clock::{pin, unpin, pinned, restart}`; Python `crom.clock`; Ada
  `Crom.Clock`; TypeScript `clock`. Example: `clock_pin` in the five languages.

Driving the clock tick by tick (`ClockDriver`) and lockstep (`Lockstep`) are public in
Rust; a player or a simulator bridge written in Rust uses them.

**Rules.**
- The clock is changed through `crom::clock` only; no tool writes the domain's files.
- The checks of a sealed system are in the core function, so every caller gets them.

**Status.** Implemented. Lockstep through the C interface is postponed until a simulator
in another language asks for it.

### 18.9 Formats as a library: the crate `crom-formats` (D-125)

`crom-formats` holds the reading and writing of CROM's file formats, taken out of
`crom-cli`. It uses only the public API of `crom`, as a contributor would; that is the
proof that the API is enough for a recorder.

- `mcap`: writer, readers and `info` (the recording format of `crom bag`). The printed
  report stays in the CLI, because it is presentation.
- `trace`: the YAETS format round trip, Perfetto output, and `keep_last`.
- `blackbox`: the on-disk format `CRBX` and `records(domain)`, over the core's
  `crom::blackbox::{Record, Ring, records}`.

The formats themselves stay versioned as `docs/formats.md` says.

**Why.** A recorder, a converter or an analysis tool should not copy a format's code from
the CLI. Keeping the crate outside the core's inner layers, on the public API only, also
tests the API.

**Rules.**
- `crom-formats` depends only on the public API of `crom`.
- Reading never creates or switches on what it reads: `Ring::open` returns `None` if there
  is no ring. Otherwise looking at a switched-off black box would switch it on.
- A reader rejects a truncated, damaged or foreign file with an error, never with a crash.

**Status.** Partly implemented: done in Rust. Its C interface is pending (the `unsafe` is
to be agreed), and so is stage 2 of the black box built on it (D-109).

### 18.10 The daemon mailbox stays internal (D-125)

The *mailbox* is how a local process asks the daemon `cromd` for something: a file-based
request and answer in the domain directory (`crom_shm::mailbox`), with seven requests
(`ports`, `pictures`, `trace`, `remap`, `reset`, `modes`, `mode`). The audit asked whether
it should be a C function, `crom_daemon_tell`.

The decision is no. The mailbox is not an interface for contributors. They use the API
that wraps it (`crom::remote`, the modes, the clock, the system view), which is in C and in
the five languages. What was done instead:

- every request carries a version (`v1\t...`), and `cromd` refuses another version with a
  clear reason, so a `crom` and a `cromd` of different versions on one machine say why they
  do not understand each other;
- a row in `docs/formats.md` ("Text between processes") says it is local to one
  installation and lists the seven requests with the public function for each;
- a test covers the refused version.

**Why.** Everything the daemon reads already has a typed API. A raw `tell` would be a
second way to do each of those things, without their checks, and would freeze a text
protocol that should remain free to change.

**Rejected.** `crom_daemon_tell` in C.

**Rules.**
- Do not build on the mailbox or on `remote::*_here`.
- A new request to the daemon gets a public function in the core, its C form and
  bindings; the mailbox request behind it is an implementation detail with a version.

**Status.** Implemented.

### 18.11 The contract, the template, the test kit and the proof (D-125: Ext-6, Ext-7, Ext-8)

**The contract (Ext-6)** is `docs/extending.md`. It says what an extension is and how it is
named and installed (18.2), what it is given in the environment, which API it uses for
each job in each language, which versions it can rely on and how they are checked
(`crom_abi_version()`, the `"version"` field, calling `crom` back through `CROM_CLI` with
`--json`), and how it behaves in a sealed system and in `crom check`:

- an extension that only looks is not a component, and a sealed system lets it look;
- an extension that makes a component is a component like any other: in a sealed system it
  runs only if it is in the seal (declared in the system file, `crom check --seal`), and
  `crom check` reads what it declares (`--crom-describe`) as for any program.

**The template** is `templates/crom_ext_python`: a whole package with `package.xml`, a
`CMakeLists.txt` that installs `crom-<name>`, the program and a test. It is copied,
`example` is renamed everywhere, and it builds with colcon. The `templates` directory has
a `COLCON_IGNORE` so that templates are not built as part of CROM, and the tests of
`crom_py` run the test of each template so that it never goes stale.

**The test kit (Ext-7)** gives an extension what CROM's own tests use:

- Python, `crom.testing`: `Domain` (its own directory and domain number, removed
  afterwards; `domain.run(program, ...)` starts a program with the domain's environment,
  `domain.crom(...)` calls the CLI), `wait_until(condition, what, timeout)`, and
  `FakeDaemon(domain)` for what needs a daemon, such as pinning the clock.
- Rust, `crom::testing::{TestDomain, wait_until, FakeDaemon}`, the same three.

**The proof (Ext-8)** is `crom-topics`, in `crom_examples`: `crom topic list` written again
as a Python extension with the public API only. A test checks that the two always say the
same. If one day the command can no longer be written from outside, the test says so.

**Why.** A contract without a way to test against it produces extensions that work on
their author's machine. The kit encodes the rules CROM's tests follow, so extensions are
tested like the core. The proof turns the principle of 18.1 into a test that can fail.

**Rules.**
- A test runs in a domain of its own: never the user's domain, never one shared with
  another test.
- A test that waits says what it waited for when it gives up, never waits without a limit,
  and leaves no processes or files behind.
- A template is covered by a test.
- An extension follows the same rules as a component: it ships with tests, describes
  itself, and is subject to the seal.

**Status.** Partly implemented. Done: `docs/extending.md`, the Python template, the kit in
Python and Rust, `crom-topics`, and the system view without a component in every language.
Pending: migrating CROM's own tests to the kit; templates and kits for the other languages
are added when an extension in that language needs them.

### 18.12 Where extensions live (A-28, Aud-37)

Nothing leaves the core for 1.0. A-28 had once decided that recordings (the MCAP code and
`crom bag`) would move to a separate repository, `crom_extensions`. Reviewed with the current
criterion (Aud-37, 14.14), everything stays where it is: recordings give CROM something of its
own (recording from shared memory, replaying in lockstep), actions are part of working with
ROS 2, and a launcher is ROS 2's. There is no extensions repository. What others write is a
package that installs an executable `crom-<name>` (by convention in a package
`crom_ext_<name>`), found by the hook of D-107 (18.2).

**Status.** Decided; A-28 is closed.

### 18.13 Consumers of the public API: the operator console and MCP (D-120, D-149, Aud-36)

Two consumers were in mind when TypeScript and the public API were designed. The console
exists now, as Crom Manager (19.15); an MCP server is next. Their design rules are fixed
here, because those rules constrain what may be added to the core.

**The operator console** (called CROM Web while it was planned, Crom Manager now) is in the
browser: an overview, the graph with an inspector, rewiring by dragging, components with
their lifecycle and parameters, modes, the audit trail and the black box, traces, the
machines of the domain, and deployments. **MCP servers** would
give AI agents the same read (and later, authorised write) operations through the Model
Context Protocol; for 1.0 only the common API they would share with the console is
designed, and MCP itself is not a requirement.

What the base already gives them: `crom_ts` over the C interface; `@crom/types` with the
versioned answers (`SystemAnswers`), usable in the browser; `crom::system` (the view and
`top`); `crom::inspect`; `observe` and `Manager`; `crom::remote` (all-or-nothing remapping,
on another machine, `reset`); `crom::clock`; installed types; `crom deploy`; the seal and
`crom check`; traces.

What was added to the core for them: authorisation by role and the record of who did what
(Aud-36, D-140, 21.11); ROS 2 nodes, services and actions in the system view (13.19); the
map of `crom graph` as an answer of the core (`crom::system::map`); checking a remap before
doing it (`crom::remote::check`); the journal of the domain (modes, audit, black box) and the
traces as answers; a view asked in a step (D-151); a tool that manages without being a
component (C 1.6); and the `--json` of `crom deploy` and `crom doctor`, with the progress of
long steps (D-153).

What they still need:

- **A fleet inventory:** several robots and domains at once, with reconnection and a state
  per robot (online, degraded, offline).
- **An event channel:** a snapshot followed by versioned deltas, at bounded rates, with
  64-bit values as text in JSON (the limit noted in D-120 point 12).
- **Deployment to several robots:** preflight, plan, canary, progress per robot, a batch
  report.

A new primitive in the core for them is added within the rules of the 1.x C interface
(15.3): new functions and fields at the end, a new minor version.

**Rules** (these do not change, whatever the implementation):
- The UI never invents state or metrics. Everything shown is marked as observed, declared,
  proposed or unknown, and comes from the core.
- The console is never in the control loop. No real-time thread waits for JavaScript or
  for the network (the rule of D-120 point 2, extended to the whole product).
- Observing does not make the console a reader of every topic: it uses the system view and
  the topic watch, which read bookkeeping, and subscribes only to what an operator opens.
  CROM machinery must not load the robot's CPU or network.
- Security rules live in the backend and in the core, never in the UI. A UI that hides a
  button is not an access control.
- No logic of the core is duplicated in the backend. A missing capability is added to the
  core, through the C interface, and `crom` uses it too.
- Management data keeps one shape: the versioned answers. A consumer that needs another
  field adds it to the answer and its `Shape`.
- A consumer is an extension like any other: it builds only on the interfaces of 18.3.

**Status.** The console is implemented in its first steps (19.15). Pending: the fleet
inventory, the event channel and deployment to several robots in one batch; a read-only MCP
server on the same API. MCP servers as a product: after 1.0.

### 18.14 What a contribution must check (D-125, D-107, D-88)

A summary of the rules of this chapter and the previous one, as a checklist for a change
that adds or extends a capability:

- Is the behaviour implemented once, in the Rust core? (D-88)
- Does it have a C function that follows the contract of the interface (status, untouched
  outputs, the wait rule, `char ** error` if it waits), with its `unsafe` counted and
  agreed? Was the ABI version bumped, the layout file regenerated and `docs/formats.md`
  given its line? (D-16, D-118, D-89)
- Does each of the five languages adapt it, with no logic of its own, or is the reason a
  language cannot have it written down? (D-88)
- Is there a runnable example in each language in `crom_examples`, in the all-languages
  tests? (D-43, D-126)
- If `crom` shows or does it: does the command use only the crate `crom`
  (`tools/public_api.sh` passes without raising the list), is the command in the grammar
  table, do text and `--json` come from one answer with a `Shape`, and was `answers.ts`
  regenerated? (D-125, D-118, D-120)
- Does looking at something leave it unchanged (no ring created, no reader seat taken, no
  node added to the graph)? (D-125, D-123)
- Does it respect a sealed system, with the check in the core? (D-48)
- Does it avoid everything below the API: domain files, pages, the mailbox, daemon keys?
  (D-125)
- Are its tests in a domain of their own, with limits on every wait? (D-29, D-125)
- Are the guides (`docs/api-*.md`, `docs/cli.md`, `docs/extending.md`) and this document
  updated in the same change?
## 19. The daemon and the tools that observe the system

Every machine that runs CROM components can run one daemon per domain, `cromd`. This chapter
says what the daemon is for, what it must never become, how it is started and how much it may
cost, and then describes the `crom` command: the tools that look at a running system and
operate it, on one machine or on several.

Two terms are used throughout. The *domain* is the set of processes that share one
`ROS_DOMAIN_ID` on one machine; its state lives in a private directory of shared memory
(`/dev/shm/crom-<uid>-<domain>` unless `CROM_SHM_DIR` says otherwise), called here the *domain
directory* or *the store*. The *gateway* is the part of `cromd` that carries data between the
store and the Zenoh network used by ROS 2 nodes with `rmw_zenoh` and by other CROM machines.

### 19.1 The daemon is out of the data path and nobody depends on it (D-1 revised)

Without `cromd`, the components of one machine still exchange topics, serve and call services
and actions, share TF, declare and serve parameters, run their lifecycle, follow the domain
clock, and are recorded and replayed. Each writer creates its own slot in the store, each
component serves its own parameters between two cycles, and each component keeps its own TF
buffer. `cromd` is needed only for two things:

1. to talk to what is outside the machine: ROS 2 nodes and CROM components of other machines;
2. to do the jobs that need an observer or I/O: cleaning up after a crash, and the declared
   system-level functions listed in 19.2.

A daemon that dies or is stopped therefore does not stop a local control loop. `crom daemon
stop` leaves the components exchanging data among themselves, without ROS 2 nodes and other
machines, until a daemon starts again.

**When the daemon hangs or goes (Aud-9).** What does live in the daemon (modes, supervised
restart, the network, the black-box archive, cleaning up after a death) must not stop
silently:

1. **A cycle knows.** The beat of the lifelines (19.4) says whether a daemon watches. A cycle
   reads it between cycles (one word of shared memory, no system call; it opens the page at
   most every 2 s until it exists). Once it has seen a daemon, a daemon silent for 3 s is said,
   once, and said again when it is back. `Schedule::on_daemon_lost(reaction, after)` takes the
   usual reactions instead of `warn` (`deactivate`, `fault`, `stop` with `Stop::DaemonLost`),
   with at least 500 ms; C `crom_schedule_t.on_daemon_lost` and `daemon_lost_after_ns`, and
   every language. Without a daemon from the start (development) nothing is said in every
   cycle.
2. **A change of mode asked meanwhile fails at once** ("no daemon to take it"), and so does a
   request in flight whose daemon goes, instead of waiting for an answer that never comes;
   `crom mode set` too.
3. **A hung daemon is restarted.** Deployed, its unit is `Type=notify`, `NotifyAccess=main`,
   `WatchdogSec=15` (20.5). Only under a systemd watchdog, the main thread asks each essential
   thread (control, modes, restarts, lifelines, black box) every third of `WatchdogSec` and
   wakes it; each answers in its own loop (`cromd::health`). A thread is hung when it did not
   answer the last two questions and is not busy until a deadline of its own (a change of mode
   until its `within`, a restart until its grace, and whoever waits for its turn until the
   deadline of the one that has it plus its own). `READY=1` is sent with the gateway running,
   `WATCHDOG=1` only while every thread answers, `STOPPING=1` on the way out, and the log says
   which threads stopped answering. A thread that dies of a panic stays dead. The lifelines
   are judged by their beat in shared memory.

The example `watchdog daemon`, in every language, stops when its daemon is killed, saying why.

**Rejected** for Aud-9: a pulse of every thread every second (the threads of modes and
restarts wait with no limit, D-96: waking them only to beat would be polling); an answer
from the threads without systemd's watchdog (nobody would act on it).

**Why.** The data plane must not depend on a central process: a single point whose failure
stops the robot is not acceptable in a critical system, and a process that every message
passes through adds latency to every message. The first design had `cromd` create and size the
segments, start the processes, and hold TF, the parameters, the logical clock and the log
registry ("without `cromd` nothing starts"). Every one of those responsibilities was moved into
the library each component links, so that the daemon is only the boundary of the machine.

**Rejected.** A daemon that brokers local connections (hands out descriptors, mediates the
reader registry). It was considered again for sealed memory (D-113) and rejected again for the
same reason: components must keep talking without the daemon.

**Rules.**
- Never add a feature that makes a local function (topics, services, actions, TF, parameters,
  lifecycle, time, recording) require `cromd`.
- `cromd` never launches the processes of the system. systemd does (see D-75), or the user.
- A command of `crom` that only needs this machine must work, and say so, when no daemon runs.

**Status.** Implemented.

### 19.2 What `cromd` does and does not do (D-1, D-2, D-115)

`cromd` is the only process of a machine that holds a Zenoh session and the only CROM process
that does file I/O on behalf of the system. Components open no sockets and hold no
credentials.

| `cromd` does | Decision |
|---|---|
| Runs the gateway: announces every local component and slot in the ROS 2 graph, forwards a local topic outside only while somebody outside reads it, writes incoming data straight into shared memory, and bridges services and actions in both directions | D-13, D-14, D-115 |
| Keeps the picture of what is outside (ROS 2 nodes, components of other machines) in the domain's `.graph` file, for the tools | D-41 |
| Applies the per-machine network policy: `export`, `import`, `local` endpoints, TLS and access rules | D-77 |
| Cleans up after a crash: watches processes (pidfd and lifelines), releases the pins of dead readers, sweeps leftovers of dead processes and of a dead daemon | D-3, D-118 |
| Follows `/clock` when a ROS 2 node publishes it, keeps the common time between machines, and can drive a simulator in lockstep | D-72, D-27, D-62 |
| Answers the other daemons of the domain: ports and rewiring, pictures, traces, modes | D-81, D-95 |
| Keeps the declared system functions: modes, supervised restart, the black-box archiver, the seal and the integrity list given at start | D-105, D-112, D-109, D-48, D-110 |

| `cromd` does not | Why |
|---|---|
| Sit between two local components | D-1: local data is shared memory read directly |
| Create or size slots, or hold TF, parameters or logs | Each component does, in its own memory |
| Start, stop or restart processes | systemd does; `cromd` only takes components through their lifecycle |
| Run under real-time scheduling by default | D-80 |
| Let components publish on the network by themselves | D-115: one place decides what leaves and enters |

`cromd` joins Zenoh as a *peer* of the ROS 2 nodes of its machine (it talks to each directly),
not as a *client* of the router (see 19.7 for the measurement), and reaches a router on another
machine as a client (`Config::reaching`).

Its options show its scope: `cromd [--autostarted] [--clock auto|system|sim|gazebo[:<world>]]
[--time-reference] [--pretend-clock-offset MS] [--export NAMES] [--import NAMES] [--sealed FILE
[--machine M]] [--modes FILE] [--blackbox FILE] [--integrity FILE] [--restart FILE]`. Its
environment: `ROS_DOMAIN_ID` (default 0), `CROM_SHM_DIR`, `CROM_ZENOH_ROUTER` (default
`tcp/localhost:7447`, where `rmw_zenohd` listens), `ZENOH_SESSION_CONFIG_URI` (the Zenoh
configuration to start from, as ROS 2 nodes do), `CROM_IDLE_EXIT`, and `CROM_STATS_PERIOD`
(seconds between counter reports; off by default).

`crom daemon` says which `cromd` serves the domain, who started it and whether it reaches the
router; `crom daemon stop` asks it to leave in order (it withdraws what it announced and
removes what it wrote in the domain; after `--timeout`, 10 s by default, it is killed);
`crom daemon restart` stops it and starts another the way a component would, which is also how
a change of `crom security` is taken. A daemon run by systemd is stopped with `systemctl
--user stop`, since systemd would start it again.

**Rules.**
- "Only `cromd` touches the network." A proposal that puts a Zenoh session, a socket or a
  credential in a component process breaks D-2, D-77 and D-115 at once.
- Every job given to `cromd` after start-up reports through its single voice (console log and
  black box, D-118), and every thread it runs is a `crom_shm::Worker` that can be stopped and
  whose death is noticed and repaired.
- `cromd` is not a single source of truth for local state: the store is. The daemon is the
  single source of truth only for what is outside the machine.

**Status.** Implemented.

### 19.3 Automatic start: on demand, one per domain and machine (A-23)

Nobody has to start the daemon. A component that needs it and does not find one launches
`cromd --autostarted`, detached from itself. So do the commands of `crom` that look outside the
machine (see D-95 in 19.12). `CROM_AUTOSTART=0` turns this off.

- **One per domain and machine.** `cromd` takes an exclusive lock of the domain; a second one
  cannot run. This closed a robustness defect that existed with or without automatic start.
- **It leaves when the domain is empty.** A daemon started on demand exits once the domain has
  had no component, and no tool has looked through it, for `CROM_IDLE_EXIT` (30 s by default;
  a duration, checked every `min(5 s, CROM_IDLE_EXIT/4)`). `cromd::in_use` is the one
  definition: components present, or a recent *use mark* left by a command.
- **One started on purpose never leaves by itself.** Launched by hand or by systemd (the units
  of `crom deploy`), it runs until stopped. If a daemon started on demand already holds the
  domain, the one started on purpose asks it to leave and takes the domain over.
- **It waits for the router.** A daemon started on demand that finds no router yet keeps
  trying instead of failing.

**Why.** The principle "simple by default" (§18.0): a beginner runs a talker and `ros2 topic
echo` sees it, with no service to install. A daemon that stayed forever after one test would
be machinery left running for nothing (§18.0b), so the convenience start is tied to actual use.
A critical deployment does not rely on it: the daemon is an explicit systemd unit.

**Rejected.** Requiring an installed service for every use (too much for a first program);
letting any process start a second daemon (two gateways announce everything twice).

**Rules.**
- At most one `cromd` per domain and machine, enforced by the domain lock, never by convention.
- An explicit daemon wins over a convenience one; a convenience daemon never outlives its use.
- Whatever a command needs from outside must work from a cold start: the command starts the
  daemon, waits (with a limit) for it to reach the router, and says so if it does not.

**Status.** Implemented.

### 19.4 `cromd` sleeps until something changes (D-96)

Every thread of `cromd` sleeps on a futex word (or a channel) that is rung by whoever changes
something, and wakes on time only when there is a real deadline. This is one mechanism, not a
set of tuned periods. A *bell* is a word in shared memory that a writer increments and wakes
(`fetch_add` and `futex_wake`); a sleeper waits on the value it last saw.

1. **The daemon bell.** Word 4 of the domain's `.epoch` file (64 bytes, of which only the first
   word was used; no format change). It is not the slots' `Epoch`, which would wake every
   reader. It is rung by the core when an endpoint record is published or removed (a single
   wrapper, `crom::record::Announced`, rings on create and on drop), by `crom clock pin` and
   `unpin`, by a cycle whose health, lifecycle state or cause changes (outside the step), and
   inside the daemon by liveliness subscriptions, common-time answers, the process watcher on a
   death, and shutdown. The control thread does its pass and sleeps on the bell until the next
   deadline. A 2 ms pause after a ring gathers a burst into one pass.
2. **Real deadlines, not scans.** Whether the router is reachable (every 1 s: Zenoh gives no
   event for it), the common-time question (1 s, only while following another machine), the
   grace of `/clock`, and the forgetting of dead things. The 1 s deadline is also the safety
   net for a program built before the bell existed: what it changes is seen within 1 s.
   `scan_period` defaults to 1 s.
3. **Stops that wake.** Waits on slots accept extra words that also end the wait
   (`crom_shm::Stop`, `Reader::wait_any_or`). `cromd` passes its stop word and rings it on
   shutdown, so forwarders and service workers wait with no time limit. Those waiting for a
   slot that does not exist yet wait on the domain `Epoch`. The mailbox thread waits with a 1 s
   cap (`Mailbox::wake`).
4. **The main thread** sleeps on the shutdown flag, which is a futex word that the signal
   handler rings (`futex_wake` is async-signal-safe): `crom_shm::shutdown::wait`.
5. **The process watcher.** Deaths arrive at once through pidfd. Its heartbeat is 400 ms (it
   counts as fresh for 1 s); on each beat it re-reads who is there, and on a death it rings the
   daemon bell.

Measured with `cromd` alone for 60 s: from 75 to 6 wake-ups per second and from 0.25 % to
0.03 % of a core (watcher 2.5/s, control 1/s, mailbox 1/s, main 0.3/s). A crossing topic costs
0 wake-ups per second while no message flows; it used to cost 10. With `scan_period` set to
30 s a new component still appears on Zenoh, and leaves, in under 0.4 s, because the bell
tells.

**Why.** Periodic "just in case" wake-ups grow with the system: fifteen crossing topics meant
150 extra wake-ups per second without one message. On a Raspberry Pi an earlier daemon used
about 36 % of a core. The robot's processor belongs to the robot's algorithms (§18.0b).

**Rejected.** `inotify` on the domain directory (more new `unsafe`, and it reports changes that
do not matter, while the bell mechanism already existed for the mailbox and the epoch); Zenoh
connection events (Zenoh does not provide them; if it does one day, the 1 s network deadline
goes away too).

**Rules.**
- No thread of `cromd` wakes periodically without a written reason, rate and measured cost.
- A new bell word goes into header bytes that were zero, so that old and new programs
  interoperate with no format bump, and the side that waits keeps a slow fallback look for
  peers that do not ring.
- Never scan a directory once per item: `Picture::take` once read the shared-memory directory
  once per topic (1.4 s on a Pi, longer than its 1 s deadline); `crom_shm::writers_of` reads it
  once for all.
- Measure on the target board, not only on the development machine.

The control thread also reads the endpoint records only when something changed (D-135,
19.17), and sweeps what dead processes left on every pass.

**Status.** Implemented. Remaining: stopping the watcher waits for its beat (at most 400 ms),
and the cost with many crossing topics is not measured yet.

### 19.5 Scheduling of `cromd` (D-80)

`cromd` runs with ordinary scheduling unless the system file says otherwise. A machine may
give its daemon the same keys as a process, under `cromd:`:

```yaml
machines:
  robot:
    cromd:
      nice: -10        # or realtime: <1-99>, cpus: [...], memory: <size>
```

`crom deploy` writes them into the daemon's systemd unit. `crom check` warns when the daemon's
real-time priority is 50 or more, or at or above a real-time component of its machine. `crom
doctor` checks that the user may use the priority and the niceness asked for (a negative
`nice` without permission used to make the unit fail with no prior warning). The recommended
setting on a busy machine is `nice: -10` and CPUs apart from the critical components.

**Why.** Real time for the daemon was considered and not made the default, for five reasons:
it is outside the local data path (D-1); at a high priority it would compete with 1 ms
components (priorities follow deadlines); Zenoh's threads are not real-time code and would
inherit the priority; above the kernel's network interrupt threads (priority 50 under
`PREEMPT_RT`) it would delay the very packets it waits for; and the network does not become
bounded however high the daemon runs, which is what `max_age` contracts are for. The
measurement on a `PREEMPT_RT` kernel did not involve `cromd` and gave no reason to change it.

**Rules.**
- No critical path may assume a bounded response from `cromd` or from the network. What crosses
  the gateway is protected by freshness contracts, not by the daemon's priority.

**Status.** Implemented (key, unit, checks). The measurement on a real robot under
`PREEMPT_RT` is pending.

### 19.6 The daemon mailbox: internal and versioned (D-81, D-125)

Programs on a machine talk to their daemon through a *mailbox* in shared memory
(`crom_shm::mailbox`, file `.cromd.mailbox` of the domain): one requester at a time, a request
number that reads "writing" while the request is being written, a separate counter, and a
claim that a dead requester cannot hold. The requests are lines of text defined in
`crom::remote::wire`: `ports`, `pictures`, `trace`, `remap`, `reset`, `modes`, `mode`. Its
header carries two bells (request and reply): the daemon sleeps in `Mailbox::wait` and the
asker sleeps on the reply bell, looking again every 50 ms in case the owner died. An answer
too long for the mailbox (the picture of a robot exceeded 64 KiB) is written to a file of the
domain and the mailbox carries its path.

The mailbox is not an interface for contributors. They use the API that wraps it
(`crom::remote`, modes, clock, the system view), which exists in C and in every language.
Instead of a public `crom_daemon_tell`:

- every request carries a version (`v1\t...`), and `cromd` refuses another version with a
  clear reason, so a `crom` and a `cromd` of different versions on one machine say why they do
  not understand each other;
- `docs/formats.md` has its row ("Text between processes": local to one installation, its
  seven requests and the public function for each);
- a test covers the refused version.

**Why.** The mailbox was an implicit protocol: public in Rust, absent in C, relying on files
nobody had documented. Making it public would have frozen an internal text protocol and cost
counted `unsafe` in the C interface (D-89), when everything the daemon reads already has an
API.

**Rules.**
- Do not build on the mailbox or on `remote::*_here`. A new capability gets a function in the
  core, exposed in C and the languages, that uses the mailbox underneath.
- A new request kind is added to `crom::remote::wire`, versioned, and listed in
  `docs/formats.md`.

**Status.** Implemented.

### 19.7 Lightness, as it applies to the daemon (§18.0b)

The cross-cutting principle: CROM's machinery must not take the processor or the network that
the robot's algorithms need. For the daemon it means:

- **Nothing travels or is computed unless somebody asks.** A topic leaves the machine only
  while somebody outside reads it (D-14); the figures of another machine travel only while a
  command looks (D-95); a trace of another machine only on request.
- **No active polling** where an event or a slower rate will do (D-96).
- **One copy, no extra threads, memory taken at start-up.** Samples of 16 KiB or more are lent
  to Zenoh without a copy (D-115).
- **It is measured.** Every mechanism states what it costs idle and in use.

Measurements that fixed the design:

| Question | Measured | Decision |
|---|---|---|
| `cromd` as a Zenoh peer of each node, or as a client of the local router | As a client all ROS 2↔CROM traffic passes through the router: p50 +100–600 µs on small messages, +0.7–1.2 ms on a VGA image, twice on an RGB-D cloud (4.5 → 9.2 ms); the router goes from 0 % to 8 % of a core at 1 kHz and 26 % with RGB-D at 30 Hz. Delivery 100 % in both. Client mode only wins on fan-out towards many ROS 2 readers (VGA to 16: 21.6 % of a core as peer, 3.7 % as client) | `cromd` stays a peer. Client mode is not adopted without first proving a cause |
| Idle `cromd`, mailbox thread polling every 2 ms | 0.58 % of a core, 538 wake-ups/s | Bells in the mailbox header: 0.23 %, 65 wake-ups/s |
| Idle `cromd`, remaining periodic scans | 0.25 %, 75 wake-ups/s | D-96: 0.03 %, 6 wake-ups/s |

**Rules.**
- A change that adds a periodic job, a thread, a copy or traffic to `cromd` states its idle and
  in-use cost, measured, in its design note.
- A check that keeps a cost bounded stays in the test suite (for instance
  `crom-shm/tests/bell_cost.rs` bounds the context switches of a wait).

**Status.** Implemented and measured on a laptop and on a Raspberry Pi.

### 19.8 Tools that read the store rather than take part in it (D-41)

On a machine, everything that happens is in one place, the domain directory, and a tool reads
it as it is. A tool does not need to discover, ask and wait, and it does not need to subscribe
to a topic to measure it. Three properties follow:

- the answer is **immediate**: there is no discovery phase;
- it is **exact**: the figures are those the components themselves use, not an estimate made
  from outside;
- **observing does not alter** what is observed: reading counters adds no subscriber, takes no
  reader place and copies no data. Only commands that read the messages (`topic echo`, `topic
  hz`, `bag record`) join the topic as a reader.

Where each piece of information comes from:

| What | Source |
|---|---|
| Components, their inputs and outputs, type, size, QoS, process | endpoint records of the domain |
| Who writes each topic and whether it is still alive | header of each slot, and `crom_shm::Identity` (pid and start time) |
| Frequency, age and sequence of the last value, without subscribing | counter and stamps of the slot |
| Who really reads from whom (connections, not coinciding names) | reader registry of each slot |
| Lag and skipped samples per reader | each reader records its last read sequence (one atomic write per read) |
| Memory used per topic | size of the segments |
| Lifecycle state, real period, step time, missed deadlines, cause of a reaction | status page each cycle writes, without system calls |
| What the components executed and when | trace rings (D-50) |
| ROS 2 nodes and components of other machines | `cromd`, which keeps that graph in `.graph` |

The daemons announce themselves to each other with their machine name
(`@crom/<domain>/<session>/<machine>`), so a remote component is shown as `crom@<machine>`. A
ROS 2 node is shown as `ros2`: its announcement does not say where it runs.

There are therefore three levels of detail, and the commands say which one they are giving:
this machine in full detail from shared memory; other CROM machines in full detail when asked
(D-95); and ROS 2 nodes with names and types but without figures.

**Why.** Diagnosis is where a robot developer spends most time, and a tool that perturbs the
system it measures, or that needs seconds of discovery before answering, hides the faults that
matter. The store already holds the truth; the tools only had to read it.

**Rules.**
- Observation tools stay readers of the store. They never add subscribers, never take reader
  places for counters, and never touch a real-time thread.
- A tool never creates or switches on what it inspects (opening a switched-off black box must
  not switch it on).
- A new mechanism must be visible: it states where it shows in `crom ps`, `crom why` or `crom
  topic info`.
- `crom-cli` reaches the core only through the public crate `crom` (D-125, guard
  `tools/public_api.sh`): whatever a tool can see, a user's program can see with the same
  function.

**Status.** Implemented.

### 19.9 The `crom` commands (D-41, D-107, D-118)

One program, `crom`, with these commands. `docs/cli.md` is the reference; the list is given
here so that a new command is placed next to its relatives, not beside them.

| Command | What it is for |
|---|---|
| `crom ps` | Components and nodes: where they run, state, ports, and per cycle its rate, steps, held, late, skipped and step time; first lines say the mode, the seal and what is lost |
| `crom top` | Topics, live: writers and readers (here + outside), rate, age, size, memory, lag of the slowest reader |
| `crom graph` | The map of who is connected to whom (D-74) |
| `crom why <topic>` | A diagnosis in sentences, problems first: nobody writes, the writer is gone, types disagree, no reader places, a reader lags, kept here by policy, `cromd` not running or not reaching the router |
| `crom trace stats\|gantt\|hist\|record` | What the components executed and when, from the trace rings; `--machine M` for another machine; YAETS and Perfetto formats |
| `crom node list`, `crom topic list\|info\|echo\|hz`, `crom service list`, `crom action list` | The graph by name, with the origin and machine of each (13.19), also as `--json`; `echo` and `hz` join as readers |
| `crom param list\|get\|set\|describe` | Parameters of components here and of nodes outside |
| `crom lifecycle list\|get\|set` | States and transitions of a managed node; a request that times out is either withdrawn or reported as in progress (D-108) |
| `crom clock`, `crom clock pin system\|sim\|gazebo`, `unpin` | Who gives the time of the domain (D-72) |
| `crom bag record\|play\|info` | MCAP recordings; `--clock` and `--lockstep` replays |
| `crom check [--live] [--seal F] [<process>=<file>]` | Whether the declared system fits together (D-78); a description a process already gave stands for it |
| `crom seal` | Seal the domain: only the components, ports, types and contracts that were checked run (D-48) |
| `crom remap [--check] [--json]` | Point ports elsewhere while they run, here or on another machine (D-79, D-81); `--check` says what it would do and does nothing |
| `crom tf tree\|list\|echo\|static set` | The frames of TF (D-90, 14.12) |
| `crom audit [--since T] [--machine M]` | Who did what to the running system (D-140, 21.11) |
| `crom schedule set\|clear` | The order and activation table of a machine (D-98) |
| `crom mode`, `mode load\|set\|log\|clear` | System modes (D-105) |
| `crom restart`, `restart load\|clear` | Supervised restart (D-112) |
| `crom fault` | Faults on purpose, only where allowed (D-106) |
| `crom blackbox` | What the black box kept (D-109) |
| `crom deploy ...`, `crom doctor` | Install a system on a robot and check the robot (chapter 20); `--json` for a console: what they find and do, and the progress of long steps (D-149, D-153) |
| `crom usage` | What each machine, process and cycle costs, live; `--machine M`, `--period S`, `--json` (D-154) |
| `crom manager start\|stop\|status` | Crom Manager, the console in a browser (D-149, 19.15) |
| `crom shell`, `crom env`, `crom run` | A terminal that sees a robot (D-97) |
| `crom security [enable\|disable]` | Mutual TLS (D-77) |
| `crom sbom` | What a system is made of, as SPDX (D-114) |
| `crom daemon [stop\|restart]` | The `cromd` of the domain |
| `crom generate cpp\|rust\|ada\|ts` | Message code from installed ROS 2 definitions |
| `crom completion bash\|zsh\|fish` | Shell completion |
| `crom help`, `crom <command> --help` | Help, generated from the grammar |

Four properties hold for all of them.

**One grammar.** `crom_cli::grammar` is a single declarative table (`Cmd`, `Flag`, `Kind`) in
which each command and flag carries its help and each value its kind (`Time`, `Size`, `Count`,
`Real`, `Text`, or a fixed set of words). The parser, `crom help`, `crom <command> --help` and
shell completion are all produced from it, so they cannot disagree. A test walks the table:
every command has help and every flag appears in its help. Errors are one message each
(unknown command with the closest one, unknown or repeated flag, missing or unreadable value).

**One reading of user input.** Times, sizes and yes/no are read the same way on the command
line, in the system file and in `CROM_*` variables (`crom_core::units`): times with `ns us ms
s m min h`, sizes with `B K M G T` or `KiB…` as powers of 1024 (`KB` and `MB` are refused as
ambiguous), and `true/false`, `on/off`, `yes/no`, `1/0`. On the command line a bare number is
seconds; in files the unit must be written.

**Completion of what lives in the system.** Tab completes commands, flags, topics of the
domain, components and their transitions, nodes and their parameter names, installed types,
the machines and processes of `crom.system.yaml`, robot profiles and deployed machines. It
reads what is on disk and in shared memory; only the parameters of a node are asked for, with
a 300 ms limit, so the shell never waits.

**Extensions (D-107).** `crom foo args…`, when `foo` is not a built-in command, runs `crom-foo
args…`, found on the `PATH` or in `lib/<package>/` of installed packages. A built-in command is
never shadowed. The extension receives `CROM_DOMAIN`, `CROM_DOMAIN_DIR`, the router and
security settings as `crom` resolved them, and `CROM_CLI` to call back; its exit code is that
of `crom`. This is how a contributor's command (and Crom Manager, `crom manager`) keeps the
spelling of a built-in one.

**Rules.**
- A new command or flag is added to the grammar table and nowhere else.
- A new command that looks outside the machine is added to the list that starts and keeps the
  daemon (`crom-cli::observe`, D-95).
- Messages to the user say the real value (1.5 s, not "1 s") and say what to do.
- `docs/cli.md` is updated in the same change.

**Status.** Implemented.

### 19.10 Versioned `--json` answers, one shape per answer (D-107, D-118, D-120, D-125)

The commands that look at the system say what they say as JSON with `--json`: `ps`, `top`,
`graph`, `clock`, `mode`, `mode log`, `blackbox`, `blackbox incidents`, `blackbox show`,
`check`, `trace stats`, `topic list`, `topic info`, `lifecycle list`, `lifecycle get`, `param
list` and `param get`. Any other command refuses `--json` as it refuses any flag it does not
take.

- **One object per answer, with `"version"`** (the version of that answer's format).
- **Text and JSON come from the same answer.** Each command builds a data value that implements
  `views::Answer { text, json }`; there is no hand-written JSON and one escape function. The
  two forms therefore cannot say different things. Tests parse both and compare.
- **One shape per answer.** `crom::system::shape` (re-exported as `crom_cli::shape`) describes
  every answer once with a small type (`Bool`, `Int`, `Num`, `Str`, `Word`, `Opt`, `List`,
  `Obj`, `Absent`, `Named`). In a debug build every answer is checked against its shape as it
  is said, so every test of a command checks it. The TypeScript types of `@crom/types`
  (`answers.ts`) are generated from the same shapes with `crom generate ts --answers`.
- **Times in `--json` are exact** (seconds or nanoseconds as documented per answer), and
  machines that did not answer appear in a `silent` field (D-95).

**Why.** The first users of `--json` are programs: extensions, test scripts, and the web
console planned on top of CROM. A second description of the same data (a hand-written JSON
printer, or types written by hand in another language) is where two answers start to differ.

**Rules.**
- Management data has one shape. Do not create a second representation of an answer; extend
  the shape and bump its `version` when a field changes meaning or is removed. Adding a field
  is compatible.
- The `--json` formats are among the versioned formats of D-114 and are listed in
  `docs/formats.md`.
- No dependency is added for JSON: `Value`, its writer and its reader are CROM's own.

**Status.** Implemented.

### 19.11 `crom graph`, the live map of the system (D-74)

With no options `crom graph` takes the whole terminal and refreshes several times per second.

- **Boxes.** One per component or node. Rounded: a CROM component of this machine, with its
  state and rate. Double border: a ROS 2 node or a component of another machine. Dashed:
  `nobody`, the other end of a reader nothing feeds or of a client nothing serves.
- **Lines** go from who writes to who reads: `─` a topic, `═` a service, `≡` an action, with
  the name on the line. A topic read by several boxes is one line that branches; several
  topics between the same two boxes are one line (`/odom +2`).
- **Colour is health.** Green: active and on time. Yellow: to look at (cycles held or late,
  not active, old data, a reader lagging). Red: wrong (dead, a step that does not return, a
  broken contract, types that disagree, a client nobody serves). Grey: quiet, or a machine
  that does not answer. Cyan: outside, seen but not measured.
- **What moves.** `*` runs along a topic in the direction of the data at a speed that follows
  its rate; `?` and `!` on a service; `>` and `<` on an action.
- **Keys.** `Tab`/`Shift-Tab` select a box or a line and a pane below shows its detail (the
  content of `crom why` and `crom ps`); arrows or `hjkl` move; `/` filters; `a` shows the
  infrastructure topics hidden by default (`/rosout`, `/parameter_events`, lifecycle and
  parameter services; `--all`); `p` pauses; `q` quits.
- **Layout.** Columns from writers to readers; in a loop the box that writes more than it
  reads comes first and the closing line returns below the boxes.
- **Other outputs.** `--once` prints one picture (`NO_COLOR` is honoured); `--table` prints
  connections with a `VIA` column (`shm` for a reader really attached to a writer's memory,
  `cromd` through the gateway, `kept` for what policy keeps on the machine); `--dot` prints
  Graphviz. When the output is not a terminal, the table is printed. `--here` restricts the
  picture to this machine.

The data are those of `ps`, `top` and `why`; the graph adds no source of its own.

**Why.** A robot system is understood as a picture of who feeds whom. A link in this picture
is a real attachment read from the reader registry, not two endpoints that happen to share a
name, so the picture shows what the data path is, including what is broken.

**Rejected.** A terminal UI library. The view is drawn with ANSI escape codes and raw mode
written by hand: no new dependency in the core (vendored size and transitive `unsafe` are
decision criteria, D-89).

**Rules.**
- The graph never invents a state: what is seen but not measured is drawn as such (cyan), and
  a machine that stops answering stays drawn, grey, with the reason.
- What is not visible because of policy or security is said (the `(kept here)` link, D-77).

**Status.** Implemented.

Since D-149 the model of the map (boxes, links, health) is in the core, `crom::system::map`,
and `crom graph --json` says it (`boxes`, `links`, `unreached`, `silent`, besides
`connections`; `--period` streams it): the terminal and Crom Manager draw one judgement.

### 19.12 Seeing and operating a distributed system without doing anything special (D-95)

The requirement: from a laptop, with nothing beyond the `crom` commands, see every ROS 2 node
and CROM component running, wherever it is, with figures, smoothly and robustly. Before this
decision one had to launch `cromd` by hand with the robot's address, and even then only this
machine was drawn. Six points make it up.

**1. Commands start and keep the daemon.** Every command that looks outside (`ps`, `top`,
`graph`, `why`, `topic`, `node`, `service`, `action`, `param`, `lifecycle`, `remap`) starts
`cromd` if it is missing and leaves a *use mark* in the domain (`Domain::observed_mark()`,
file `.cromd.observed`). The daemon counts the mark as activity and leaves 30 s after the last
use, not after the last component. A guard renews the mark when the command ends, also on
error. The first command waits, with a limit, for the daemon to reach the router, and says so
if it does not.

**2. Finding the router without being told.** The order is: `CROM_ZENOH_ROUTER` if given; else
this machine's router if something listens on port 7447; else the last router noted for the
domain, reached as a client. Routers are noted in the *routers file*,
`~/.config/crom/routers` (or `$XDG_CONFIG_HOME/crom/routers`, or `$CROM_ROUTERS_FILE`), with
lines `<domain> <endpoint> <machine>`; `crom deploy` writes a line when a release turns out
good, with a `tcp/` or `tls/` endpoint according to the system's security. `crom_core::routers`
holds the pure functions (`local_listens`, `known`, `choose`, `environment`) that both `cromd`
and `crom shell` use. The file stays space-separated on purpose: it is a user file.

**3. Each daemon reports its own machine, with figures, on demand.** Each `cromd` offers a
Zenoh queryable per domain and machine, `@crom/<domain>/picture/<session>`, that returns a
*picture*: what otherwise exists only in its shared memory. `crom::picture::Picture { host,
mono_ns, records, services, slots, cycles, alive_pids }` carries components with their cycles
(rate, steps, held, late, role, loop), topics with writers, readers, rate and age, and who
reads whom. It is taken when asked and is line-based text with the common escape. `ps`, `top`,
`why` and `graph` ask all daemons of the domain (`crom::remote::pictures`, a `pictures` request
in the local mailbox) and merge the answers with the local view; outside items look like local
ones, tagged with their machine. Liveness is judged where the process runs, from the picture,
never from the local `/proc`. The local view and the remote view use the same code
(`View::take` is `Picture::take`).

**4. `crom graph` of everything.** Edges come from three sources: this machine's shared memory;
what each daemon reports of its own machine (edges inside another machine, through shared
memory there); and the ROS 2 graph via liveliness (a publisher and a subscriber of the same
topic and type: a "zenoh" edge). Boxes are grouped by machine and named `machine:/node` in the
table and dot outputs. In the live view pictures are requested by a separate thread every
500 ms while the view is open, so a machine that does not answer does not freeze the drawing.

**5. Robust: "no answer".** Answers have a time limit. A machine that does not answer does not
disappear: it is listed as `crom@robot: no answer (...)` by `ps`, `top`, `graph` and `why`, in
a `silent` field of `--json`, and in the live view its boxes turn grey with the last picture it
gave. The daemon keeps the list of live daemons (session → machine, from their liveliness
tokens) and of those that left (machine → when); a machine that returns under any session
leaves the second list, and after 10 minutes a gone machine is forgotten, so one switched off
on purpose does not stay forever. The `pictures` answer starts with one line
`silent\t<machine>\t<ms since it left | ->` per machine that did not answer in time or that
left. An older command ignores what precedes the first picture, and an older daemon does not
send the lines, so the two are compatible in both directions. With security on, everything
uses the same TLS session and the access rules apply; what cannot be seen is said.

**6. The trace of another machine.** `crom trace stats|gantt|hist|record --machine M`: that
machine's `cromd` reads its trace rings for the seconds asked (at most 120 s, in its own
thread) and returns the spans; they are drawn and saved locally, Perfetto included. The answer
may be large, so it goes to a file of the domain and the mailbox carries its path.

Mode requests (`crom mode --machine`) and rewiring (`crom remap --machine`, D-81) follow the
same path: local mailbox → local daemon → an exact-key query to the daemon of the other
machine, which acts in its own thread, never in Zenoh's.

**Why.** A robot is operated from another computer. If seeing it requires setting variables
and launching daemons by hand, the tools of 19.8 are only useful on a development machine. The
design keeps the cost at zero while nobody looks (§18.0b) and keeps one source of truth per
machine: its own daemon.

**Rejected.**
- Zenoh multicast scouting to find routers: `rmw_zenohd` ships with it disabled
  (`scouting.multicast.enabled: false`), so it would not find the robot.
- Daemons that publish their state periodically: traffic and CPU with nobody watching.
- A wildcard query to all daemons: a wildcard query does not reach the queryables of other
  peers, while an exact-key query does, hence one exact-key query per session.

**Rules.**
- Nothing is asked of another machine unless a command (or an open live view) asks.
- A machine that does not answer is always shown as such, never dropped silently.
- One implementation for the local and the remote view; a new figure goes into `Picture` and
  the shapes, with compatibility both ways (new fields ignored by old readers).
- Remote work in `cromd` runs in its own threads, with a stop, never in Zenoh's callbacks.

**Status.** Implemented, except multicast scouting (not done, by decision). `crom lifecycle
get [<machine>:]<component>` reads the state from the pictures; `crom lifecycle set` acts only
on this machine. "`crom lifecycle get` of a component of another
machine" remains an open item for 1.0 (chapter 24), to be closed with its test.

### 19.13 `crom shell`, `crom env`, `crom run`: a terminal that sees the robot (D-97)

- `crom shell [machine]` opens a child shell with everything set and the prompt
  `(crom@machine)`; `exit` gives the terminal back as it was.
- `crom env [machine]` prints the `export` lines, for `eval "$(crom env <machine>)"` in
  scripts.
- `crom run [machine] -- <command>` runs one command with that environment and returns its
  exit code.

They set `ROS_DOMAIN_ID` (the domain of that machine, from the routers file),
`RMW_IMPLEMENTATION=rmw_zenoh_cpp`, the machine's router in `ZENOH_CONFIG_OVERRIDE` (client
mode; `tls/` or `tcp/` according to its security) and, with security,
`ZENOH_SESSION_CONFIG_URI` from `crom security` and
`RUST_LOG=warn,zenoh_link_tls::utils=error`. Without a machine argument the rule is the one
`cromd` uses (D-95 point 2). An unknown machine is reported with the list of known ones; a
secured one without a certificate here, with what to do. `CROM_SHELL` marks the shell and
prevents nesting. In bash the prompt is set with an `--rcfile` that loads `~/.bashrc`; other
shells get the variables only.

**Why.** Running `rviz2` or `ros2 topic list` on a laptop against a deployed robot needed five
or six variables typed by hand. A program cannot change the variables of the terminal that
launched it, so the design follows `pixi shell`: a child shell, a printable environment, and a
one-shot runner. This is the piece that makes ordinary ROS 2 tools work against a CROM
deployment with nothing to learn.

**Rules.**
- The choice of router and of its variables is implemented once, in `crom_core::routers`; the
  shell, `cromd` and any future tool call the same functions.

**Status.** Implemented.

### 19.14 Planned work for the daemon and the tools

- **Black box of another machine** (`crom blackbox --machine`, through the daemons like `crom
  trace`), and **faults on another machine** (`crom fault` asking its daemon): planned with
  D-109 stage 2 and D-106 second phase.

Done from this list: a component when `cromd` is absent and the watchdog of its unit (Aud-9,
19.1), ROS 2 nodes in the system view (Aud-36, 13.19), `crom lifecycle get` across machines
(9.8), and the memory budget of `cromd` (Aud-26, 5.17).

### 19.15 Crom Manager: the operator's console in a browser (D-149)

**What it is.** Crom Manager is the console of CROM in a browser: it will show the system's
graph (CROM components and ROS 2 nodes), its health, timings, parameters, life cycles,
modes and deployments, and let an operator rewire a running system. It is off by default.
`crom manager start [--port N] [--host H]` starts a server in the background, waits until
it listens (at most 10 s), prints the address to open and gives the terminal back (if one
already runs, it prints that one's address); `crom manager stop [--timeout T]` stops it
(SIGTERM, then SIGKILL after the time); `crom manager status [--json]` says whether it runs
and where. The first step ships the server, the commands, the security and the frame of the
pages (light and dark); the views come in later steps.

**How.**
- **An extension of `crom` (D-107).** The package `crom_manager` installs
  `lib/crom_manager/crom-manager`, a shell script that runs the server with Node. `crom-cli`
  does not know about it.
- **One per user, not one per domain.** Its state is `$XDG_RUNTIME_DIR/crom/manager.json`
  (or `<tmp>/crom-<uid>/`): the directory is made 0700 and checked (owned by the user, not a
  link), the file is 0600 and written whole (rename). A random 128-bit instance is in the
  server's command line, and `/proc/<pid>/cmdline` must show it: a reused pid is never taken
  for the server, and never signalled. Only the last directory is made: a recursive `mkdir`
  of Node loops forever on a pseudo file system such as `/proc`.
- **Port 7420**, or a free one if it is taken; with `--port`, that one or none. Only this
  machine (127.0.0.1, ::1, localhost); from another machine, `ssh -L`.
- **Security.** The address carries a 256-bit token. Opening it starts a session (an
  HttpOnly, SameSite=Strict cookie, one name per port) and redirects to the address without
  it. The token also works as `Authorization: Bearer` for programs (`status`, a future MCP
  server). The `Host` header must be one of the server's names (no DNS rebinding); anything
  but GET needs the server's own `Origin` (no CSRF); the Content Security Policy allows
  nothing inline and nothing from elsewhere; no frames, no Referer. Whatever changes the
  system is asked with the actor `crom-manager:<user>` (`CROM_ACTOR`), so the audit trail
  (D-140) says who.
- **The server: Node 18 or later (Jazzy's), with no npm dependency.** Only `http`, `crypto`,
  `child_process` and `fs`, and later `@crom/node` and `@crom/types` (D-120); compiled with
  the `tsc` that `crom_ts` keeps. Live data goes to the pages as Server-Sent Events (Node 18
  has no WebSocket server); the heartbeat runs only while a page is open, at most 16 pages.
- **The pages: React and Vite, built outside the buildfarm.** `web/` has its
  `package-lock.json` (exact versions), and the built `web/dist` is kept in the repository;
  CMake only copies it. CI runs `npm ci`, the tests with their coverage floor and the build,
  and fails if `dist` changes: the pages kept are the ones the lockfile builds.
  `dist/THIRD_PARTY_LICENSES.txt` carries the licences of what is bundled.
- **Light and dark.** The system's choice by default; a button cycles system, light and
  dark, and the browser keeps the choice. `theme.js` sets it before the first paint.
- **Honest data.** A value not known is shown as not known, never as zero or a guess.

**Why.** A console is what lets an operator understand and rewire a system that is partly
CROM and partly ROS 2 (section 2). React, Vite and their graph components save thousands of
lines over a framework of our own; npm never runs on the buildfarm (D-30, D-114), and the
server stays without dependencies.

**Rejected.** Pages in TypeScript without a framework (much more code of our own, above all
for the graph). Keeping the sources of the npm packages in the repository (hundreds of
packages, some with native binaries for each platform). A server per domain (an operator
looks at several). Listening on other machines without TLS (the token would travel in
clear).

**Looking at the system (second step).** The server looks at the system only while a page
is open: `crom ps --json` every second, never two at a time, and one `crom top --json` that
reports every second, started again if it ends (waiting longer each time, up to 10 s). Each
look goes to the pages as an event `sample` (command, time, the answer as the command gave
it, or why there is none), and a new page gets the last looks at once. A page far behind in
reading skips looks rather than make the server keep them. The answers are the commands'
`--json` (D-120): the console takes them as they are, version 1, and works out no health of
its own; the colour of a state follows the word `crom ps` says. The shapes come from
`@crom/types`, as types only, and the API's own types (`protocol.ts`) are shared by the
server and the pages. Measured: about 1.3 % of one CPU and 62 MB while a page is open,
nothing without one.

**The map, judged once (third step).** The map `crom graph` draws (a box per component or
node, a link per connection, each with its health) moved from the CLI to the core,
`crom::system::map`: the terminal, `crom graph --json` and Crom Manager take the same
judgement, and no page judges health of its own. `crom graph --json` keeps its `connections`
and adds `boxes`, `links`, `unreached` and `silent` (fields only added: still version 1).
Rates need two looks: the command takes two half a second apart (as `--once`), `--period`
streams one answer per period through `crom::system::Watch::graph`, and the core's one-look
answer (`crom::system::answer`, `crom_system_view`) gives `null` rates, not zero. The console
draws the map with React Flow (left to right with dagre, laid out again only when boxes or
links come or go, a box moved by hand kept), solid topics, dashed services, dotted actions,
moving while data flows, and the core's detail of whatever is clicked.

**Rewiring, checked first (fourth step, CROM).** What a remap would do is known before it
is done: `crom::remote::check` makes the checks of `remap` (the port, the name, a port in
two rules, the type where it goes, an action by its parts, a sealed system), one function
shared by both (`plan`), where the component runs: on another machine through the daemons,
with a mailbox request `check` added (the mailbox stays at `v1`). It asks nothing of the
component, changes nothing, and is not in the audit. A remap checks again: a check only
informs. C (1.5) has `crom_remote_check` and `crom_system_watch_graph` (the map with its
rates, a watch of its own for it), and every language has both. `crom remap` takes
`--check` and `--json` (the ports, and what was done or would be done), answers of the core
with their shapes.

**Calls that wait, off the thread of Node.** `@crom/node` makes the calls that may wait
(the ports of every machine, a remap or reset taken between two cycles, a check through the
daemons, the answers of the system and its watches) in one worker thread of its own, as
`...Async` versions: `crom_last_error()` belongs to the thread that failed, so a call of the
pool of libuv (`.async` of koffi) would lose the reason; the worker reads it in its own
thread and every reason arrives whole. No function of the C interface was added for this.
Rejected: versions of five C functions with an `error` output (D-120's way for waits that a
component makes), which would duplicate the interface for management calls.

**Rewiring from the pages (fourth step, the console).** The server takes everything through
`@crom/node` (no command is run): the looks of `ps`, `top` and the map in its worker, and
the ports, checks, remaps and resets. A page asks with a POST (its session, its `Origin`,
JSON of at most 16 KiB, names, rules and waits checked as data first); one change at a time
on a component; CROM's refusals become HTTP statuses with their reason. The server sets
`CROM_ACTOR=crom-manager:<user>`, so the audit says on whose behalf. The pages follow the
four steps of the product guide: prepared (topics of the same type offered; an input may
wait for data), checked by CROM (with who writes and reads where it would go), confirmed
and applied, and verified by looking at the ports again; a reset the same way. Not
offered for ROS 2 nodes; not saved in the system file. Dragging on the canvas is left for
when boxes draw their ports.

**Managing (fifth step).** What the domain keeps is an answer of the core like any other:
`mode`, `mode log`, `audit` and `blackbox` (how far back as the argument), `blackbox
incidents`, `blackbox show` (an incident by its name, never a path: a tool that passes on what
it is given only reads the box). Their making left the CLI for `crom::system::journal`; the
CLI only prints. `param describe` gives every parameter of a node with its value, type,
description, read only and range; it asks the node, so a `Manager` gives it. A tool needs not
be a component to manage: C 1.6 takes a NULL component in `crom_manager_create` and
`crom_modes_create` (the domain of the environment, in the name of its actor), and every
language has `system_manager` and `system_modes`; were the console a component, it would be a
box in every map. The pages take a component through its life cycle and change its
parameters (written as on a command line, read with the type the node gave), change the mode
with a reason, and show the audit trail and the black box, read only while shown. Every
change is confirmed first, one at a time per component, and CROM's refusals are said with
their reason. The map also leaves out what the dead run of a component restarted under the
same name left (its old topics), which made a rewired link look as if it were still there.

**Status.** Done: commands, server, security, the frame of the pages; overview, graph,
components (with an inspector: life cycle, parameters, ports) and topics, live, with a pause;
rewiring checked first, also by dragging on the map; modes, audit trail and black box (tests:
server 63; pages 99, 98 % of lines, 95 % of branches; core map 4 and journal 4; the console
example in five languages). Also done: traces (`trace stats` and `trace spans` of the next
seconds, answers of the core, drawn as a table and a timeline), the machines of the domain at a
glance, and two workers in `@crom/node` (one looks, one acts) so that a change that waits never
holds a live view. Deployments from the console go through `crom deploy` itself, whose
`--json` (check, doctor, status, and deploy and rollback as events a line) a console reads: the
system file fixed at start (`--system`), `crom` run without a shell with fixed arguments for its
machines only, `crom doctor` before, the first machine alone first and none after one that
fails, confirmed by the system's name. While a long step runs, each machine has a bar drawn from
the `progress` events (D-153): a percentage only when the total is known, the step number, what
it is at, how long the step and the whole deploy have taken, and a warning once the tool below
has said nothing for 20 s (the quiet time grows between events, so a deploy that stops talking
is still seen as quiet). A new unit within a step is another phase of it, and the bar starts
again. A malformed event is ignored, never drawn. Tests: server 72; pages 115, 98 % of lines.
The console says only what it knows (D-169, 20.13): a deploy has an absolute deadline and its
success needs a `done` event, exit code 0 and no timeout together, anything else read back
from the robot; every watch retries one way; a view without current evidence is `unknown`, and
after a reconnection old data is labelled old and changes wait for the identity; each change
carries that identity and the server refuses (`409`) one that is not the identity it serves.
Tests: server 82; pages 145.
Next: the Dashboard, what the system costs, live, on every machine (D-154,
19.18); then an MCP server on the same API.

### 19.16 The forwarder runs on the processor of its writer (D-134)

**What.** The forwarder of `cromd` that sends what a writer writes to ROS 2 runs on the
processor of that writer when the writer is **tied to a processor** (its schedule or the
system file say `cpu`). Nothing to declare, and no CPU added. A writer that is not tied is
forwarded as before.

**How.** The status page says the processor the cycles of a process are tied to (`cpu`,
plus one; status format 7). On every pass (also the light ones of D-135), the control thread
looks at the pages of the node that writes each forwarded output and, if all its cycles are on
the same processor, tells the forwarder through an atomic word. The forwarder reads that word
on every turn (one load, D-131) and ties itself to it only when it changes. Tests: the
decision (`writer_cpu`: one cycle, activities on the same processor, on two, one free,
another process or node, a dead page) and the real affinity of the thread in a running
gateway. The bench has `--pub-cpu N` (publish from tied cycles) and `--cromd-bin`.

**Why.** The jump from CROM to ROS 2 costs a wake-up of the forwarder, asleep on an idle core
(on the measuring machine 127 µs to leave C2 and 1048 µs to leave C3). The writer's core is
awake, since it has just written, and the message is in its cache. Measured (1 KiB at 100 Hz,
p50, three interleaved runs): today 594 µs; busy waiting 433 (at 110 % of a CPU of `cromd`:
only a bound); waking early 424 (5.9 % of a CPU); **the writer's core 364 (1.0 % of a CPU, as
today)**; real-time priority 604; the three together 512 with p99 up to 1.6 ms (they get in
each other's way); ROS 2 to ROS 2, 486. It gains nothing with many subscribers or at 1000 Hz
(there the core does not sleep). The forwarder has ordinary priority, so a real-time writer
on that processor always wins.

**Rejected.** Busy waiting, waking early and real-time priority for the forwarder (above).
Following an untied writer to the core where it ran last (looked up in `/proc`): measured, it
neither won nor lost clearly. Publishing from the component's own process (5.18).

**Status.** Implemented.

### 19.17 `cromd` reads the records only when something changes (D-135)

**What.** The control thread of `cromd` reads the endpoint records from the domain directory
only when the domain bell rang (a record came or went, a process died, the graph outside
changed), and at least every `FULL_EVERY` (10 s) for what does not ring. Otherwise its pass
works on the records it already knows, in memory: services with their deadlines, forwarders,
the graph, the clock, the modes and the restarts keep their time.

**How.** A full pass reads the records, sweeps what dead processes left and cleans orphans. A
light pass skips the reading. The sweep runs on every pass (it is cheap: about 4 % of an old
pass), and each change is looked at twice, when the bell rings and on the next pass, because
the supervisor and the cleaning after a death take more than one step. The maps of records
are keyed by the path as bytes (`RecordKey = OsString`), not by `PathBuf`, which compares
component by component.

**Why.** Found on a robot: with a navigation stack of 238 endpoints and 148 slots,
`cromd-control` took 5.75 % of a core on a Raspberry Pi waking once a second, because every
pass read every record from disk (list, read, parse, check names), looked in `/proc` at every
process, rebuilt the map keyed by path and synchronised everything, even when nothing had
changed. Measured with that stack on a laptop (60 s windows, three alternated): 0.37 % of a
core before, 0.22 % after; at rest the bell does not ring and only the full pass every 10 s
runs.

**Rejected.** Skipping the synchronisation too in the light passes (the bridge of a service
closes on a deadline of its own inside it). Sweeping only on full passes (tests of restarts
failed: the cleaning after a death needs more than one pass).

**Rules.**
- A new duty of the control thread says whether it needs fresh records (then it rings the
  bell, or waits for the full pass) or works on the known ones.

**Status.** Implemented.

### 19.18 Usage: what the system costs, live, on every machine (D-154)

**What.** An operator sees, as charts that move, what the system costs while it runs: each
machine (its cores, memory, network, temperature), CROM as a whole (messages, bytes, the
health of its cycles, what CROM's own machinery costs), and each component (its CPU, memory,
switches, faults, and how its cycles keep their time). Every machine of the domain is
included: another computer or a robot is seen as this one is, because each machine measures
itself. It is shown in a view of its own of Crom Manager, **Dashboard**, as charts rather
than numbers, and `crom usage` gives the same in a terminal. Nothing is kept: the charts hold
what was seen while the page was open.

**What is measured.** Only what is read, never estimated; what cannot be read is shown as
not known.

| Level | What | Where it is read |
|---|---|---|
| Machine | busy fraction of each core; which cores are isolated, and which hold real-time cycles | `/proc/stat`, `/sys/devices/system/cpu/isolated`, the `cpu` of the status pages |
| Machine | memory total and available; what CROM's shared memory takes | `/proc/meminfo`; the sizes of the files of the domain directory (`CROM_SHM_DIR`) |
| Machine | bytes in and out per second | `/proc/net/dev` (all but `lo`) |
| Machine | the hottest temperature, if the machine says one | `/sys/class/thermal/thermal_zone*/temp`; not known otherwise |
| Process (each CROM process, and `cromd`) | CPU fraction, resident memory, threads, involuntary switches and major faults per second | `/proc/<pid>/stat`, `/proc/<pid>/status` |
| Cycle (each cycle and loop of a component) | steps, held, deadline misses, skipped, allocations and lock waits per second; the last step and the last lateness (sampled); the largest since the start | the status page (5.x): counters already there, read from shared memory |
| CROM | messages and bytes per second of the domain; cycles sane, late and stuck over time | what `crom top` and `crom ps` already answer |
| CROM | the events of the domain on the same time line: modes, life cycles, remaps, deployments | the audit trail (D-140) and the console's deploy job |

Counted events (a miss, a skipped cycle, an allocation in a real-time step) are exact: they
come from counters. Step durations and lateness on the cards are samples of the last step,
and are labelled so. The distribution of a cycle (median, 99th percentile and largest step
and lateness, each second) comes from its traces, `trace stats` (8.15), and only for the
component that is opened.

**How.**
- **Made in the core.** `crom::system::usage` reads one machine at one instant: raw counters
  and its monotonic time, nothing derived. A watch, `Watch::usage()`, keeps the answer before
  of each machine and gives the rates between two looks; the first look gives `null` rates,
  not zero, as the map does (19.15). It reads `/proc` and `/sys` through our own `sys.rs`
  (D-89), with no new `unsafe`. The CLI, C and every language take it from there (D-151): C
  1.7 adds `crom_system_watch_usage(watch, json)`, `@crom/node` has `usageAsync` in its looking
  worker, `@crom/types` has `UsageAnswer`, and `crom usage [--machine M] [--period S] [--json]`
  prints it (bars in the terminal, the answer with `--json`, version 1).
- **Every machine measures itself.** The daemons answer a mailbox request `usage` about their
  own machine (the mailbox stays at `v1`, as with `check`), through the same channels and with
  the same security as `ps` and `top` (D-95): a robot or another computer of the domain is
  measured by its own `cromd`, and the watch where the tool runs makes the rates, with the
  time of each machine for its own differences. `cromd` keeps nothing for it and reads only
  when asked. A machine that does not answer in time leaves a gap in its charts, marked
  silent, never a line drawn across it.
- **ROS 2 nodes.** A node of the ROS 2 graph that is not CROM is in the totals of its machine
  when that machine runs `cromd`, but it has no process of its own on the charts: its
  announcement says neither its process nor its machine, and a process is never guessed by
  its name. A machine without `cromd` (a robot with ROS 2 only) is shown as not measured; to
  measure it, run `cromd` there (19.3), with no CROM component.
- **Honest across restarts.** A process that restarted (another pid, or counters that went
  back) starts a new line: never a negative rate, never a line joining two runs. A process
  that ended leaves its line where it ended.
- **Only while looked at.** Crom Manager starts the watch when a page of it is open (the page
  asks its stream of events for it, `/api/v1/events?usage=1`, as the Graph asks for every
  topic with `all=1`: one mechanism of looks asked on demand in the server for both) and
  stops it when no page is open: one look a second, never two at a time, as the other looks
  (19.15). The traces of a component are followed only while its detail is open. Nothing is
  asked of the components: their status pages are read from shared memory, so no real-time
  step waits for, or notices, the dashboard.
- **No history.** The page keeps the last ten minutes of each series (600 points at 1 Hz) and
  shows one, five or ten. It keeps them while another view is shown, so that coming back to
  the Dashboard shows what happened meanwhile; reloading the page, or another domain, starts
  again. The robot and the server keep nothing.

**The Dashboard view: charts, not numbers.**
- **The style of the original design (its Overview, "Resources").** Every chart is a small
  card: its title on the left, one figure that sums it up on the right (`24.7 % avg`), the
  window above (`Last 1 min`); inside, one line in the accent colour over a lightly filled
  area, three faint grid lines and no axes. All charts of the view are of this kind, small
  or large.
- **Machines**, one row each: CPU (all cores) as such a card, and under it one small card per
  core in the same style instead of the numbers of the original (isolated cores and cores with
  real-time cycles marked; above 16 cores, one strip with a row per core, its shade how
  busy); memory as the same card (CROM's shared memory and CROM's processes as areas inside),
  network in and out, and temperature. A silent machine is hatched grey from when it went
  silent.
- **CROM**: messages and bytes per second as areas; the cycles as a stacked band (sane, late,
  stuck), so that a moment of trouble shows as a change of colour and pattern; what `cromd`
  costs on each machine as a line.
- **Components**, a card each, the worst first, filtered by machine: sparklines of CPU and
  memory, and for each cycle a band of its sampled lateness against its period, with marks
  for misses, skipped cycles and allocations in real-time steps. Its border has the colour of
  its health, with a pattern too (the colour is never the only sign).
- **One component opened**: large charts of its CPU, memory, involuntary switches and major
  faults, and for each cycle its step and lateness each second (median, 99th percentile,
  largest, from the traces) with the period and the deadline drawn as lines.
- **One time axis.** The events of the domain are marks across every chart; pointing at any
  chart points at the same instant in all of them. Numbers appear only there: on pointing,
  and as a small label at the end of each line. Live and pause, as in the other views.
- **Drawn by us.** The charts are SVG components of our own (the card with its line and area,
  the strip of cores, the marks of events), a few hundred lines, in the colours of the theme, checked in
  light and dark.

**Why.** The original design of the console (its Overview) drew and asked for CPU per host and core, memory, shared
memory and events, and an operator understands a running system faster from lines that move
than from tables. What sets this apart from a generic monitor is the time of the cycles, which
CROM already counts in its status pages for free. A robot is where the cost matters most, so
the remote machines are part of the design from the start, not an addition.

**Rejected.**
- Reading `/proc` in the Node server of the console: it would be a second implementation
  (§18, core only), and it could never measure another machine.
- A metrics service (a Prometheus exporter, a Grafana board): one more service on the robot,
  always running, with history kept there. An export may come later, on the same answer.
- Keeping history on the robot or in the server: the black box (D-140) is where the past of a
  robot is kept, for incidents.
- A chart library (Recharts, uPlot): one more dependency for four kinds of chart.
- Components measuring themselves or publishing their usage: that would alter what is
  measured, and cost every robot always.
- A per-second largest step in the status page: the reader would have to reset it, and
  readers only read; the traces give the distribution when it is asked for.
- Finding the processes of ROS 2 nodes by their names: a guess, shown as a fact.

**Rules.**
- Every figure of the dashboard comes from `crom::system::usage` or from an answer the core
  already gives; the pages judge nothing of their own.
- Nothing is read, on any machine, while no one looks.
- A value not known is drawn as a gap or said as not known, never as zero.

**Tests.** The reading of `/proc` and `/sys` against files kept as fixtures (a Raspberry Pi, a
laptop, a container without thermal zones or isolated cores); counters that go back, a reused
pid, a process that ends between two reads, a file that cannot be read; rates of the first
look, of a silent machine, and across two machines with different clocks; the mailbox request
with a machine that answers late or not at all; the cost measured, before and after, with the
navigation stack of D-135 on the Raspberry Pi (the goal: under 0.5 % of a core for `cromd` at
one look a second, nothing without a page open); the pages with the coverage floor of the
console. An example in each language, `usage_watch`: the answers of a few looks as JSON lines,
as a tool that draws them reads them (C++ and Ada print the text the core gives, as the other
examples of answers do).

**Steps.** U1 the answer, the watch, `crom usage`, C and every language, on this machine. U2
the other machines, through the daemons. U3 the Dashboard view. U4 the opened component, with
its traces. Then the docs and the website.

**Status.** For 1.0. U1 done: `crom::system::usage` (`read`, `machine`, `answer`, `text`),
`Watch::usage`, `crom usage [--once] [--period S] [--json]`, C 1.7 `crom_system_watch_usage`,
`usage()` in C++, Python, TypeScript (also in the looking worker) and Ada, `UsageAnswer` in
`@crom/types`, `usage_watch` in five languages. The CPU of a process has the grain of the
kernel's clock (10 ms in each second: 1 % of a core). Measured on the laptop with four cycles
running: 1.4 ms of CPU a look, 0.14 % of a core at one look a second. On the Raspberry Pi 4 of
the iCreate3 with EasyNav (3 processes, 18 cycles, 400 slots, 820 files in the domain): a look
first cost about 120 ms, because it took the whole picture of the domain, opening and mapping
every slot. Usage reads lightly now: a `usage::Reader` (one in a watch, one in each daemon)
keeps the status pages mapped (`crom_shm::StatusPages`), reads the control files and lists a
directory only when it changed (or changed within a second: the grain of its time), looks for
each process once per look, and counts the shared memory at most every `SHM_EVERY` (10 s; a
walk stats every file, 25 ms there). Measured there, steady (the difference of two runs): 120,
13, 6.9 and then **5.5 ms of CPU a look**, 0.55 % of a core at one look a second, by `crom
usage` on the robot itself; a daemon that answers another machine does a part of that (the
reading and its text). Found on the way: `crom ps`, `crom top`, `crom graph` and the live views
of Crom Manager still take the whole picture each look (about 100 ms there): D-158, 19.19. U2 done: each daemon answers `@crom/<domain>/usage/<session>` with the reading of its
machine, taken when asked (`usage::encode`, a line per thing, the cycles as `Picture` writes
them, now with their processor); the mailbox request `usage` gathers them as `pictures` does
(one function, `gather`, for both) with the machines that did not answer as `silent`;
`Watch::usage` adds them when a daemon serves the domain, and names this machine as its daemon
names it to the others; `crom usage --machine M`. U3 and U4 done: the Dashboard view of Crom
Manager (`charts.tsx`: the card, the chart with its gaps, marks, shared cursor and reference
lines, the strip of cores; `Dashboard.tsx`), and the opened component, whose traces
(`/api/v1/traces/stats?seconds=1`) are read each second only while it is open; tests of the
server (usage only for the pages that ask, the first look at once, no look after the last page
leaves: a timer of a look asked on demand looked once more after it was no longer asked, for
the map with every topic too, fixed) and of the pages (128, 98 % of lines, 93 % of branches).
The figures of a step are the average, the 99th percentile and the largest (what `trace stats`
gives), and of lateness the largest: the median of the design is not in the traces' figures. A
reference far above what is drawn (a deadline of 100 ms over steps of 20 µs) is not drawn: it
would flatten the line; the card says it.

### 19.19 The picture of a machine, look after look (D-158)

**What.** Whatever looks at a machine again and again (a watch of Crom Manager, `crom top`,
the live `crom graph`, a daemon that answers the tools of another machine) keeps a
`crom::picture::Reader` and asks it for each picture, instead of taking each one from
nothing. A picture said by the reader is the one `Picture::take` would say at that instant;
`Picture::take` is a reader used once.

**Why.** A picture opened, mapped and closed every slot, the registry and the hazard segment
of each of its readers, read the start time of each reader's process from `/proc` once per
slot, and read and parsed every record file, at every look. Measured on the laptop with 80
components (720 records, 240 slots): 3.9 ms a look, 60 % in the slots and 30 % in the
records; on the Raspberry Pi of D-154, about 100 ms. Crom Manager looks every second, and
each daemon of the domain takes its own picture for it: a tenth of a core of the robot spent
on being looked at.

**How it works.**
- Records: a record file is written whole once, under a name of its own, and never changed
  (`EndpointFile::publish`); so the reader parses each file once, and lists the directory
  again only when it changed.
- The writers of every topic: the directory of the slots is listed again only when it changed.
- Slots: `crom_shm::Slots` keeps each slot mapped while its writer runs and keeps it open,
  with its registry and the hazard segment of each reader (kept while the entry of the
  registry has the same word: another reader in the same place is opened again). A look reads
  them and asks after each process once (pid and start time), however many slots name it. A
  slot closed or left by its writer is let go and opened again by name: another may have it.
  `inspect` is the same code used once, so the two cannot say different things.
- Status pages: `crom_shm::StatusPages` (D-154), as before.
- "Changed" is told by `crom_shm::files::DirChanges`: by the modification time of the
  directory, whose grain is the tick of the kernel's clock, so one changed within a second
  is said to have changed again. The status pages and the control files of `usage::Reader`
  use it too: one rule, written once.
- A reader keeps mapped only what the processes of the machine still keep, but what a
  process leaves after the last look stays mapped until the next one, and memory sealed with
  its process (D-113) is freed only when nobody maps it. So a reader is held only while
  somebody looks: a watch is closed when its last page leaves (D-149); a daemon answers
  pictures and usage on a thread of its own (no longer on Zenoh's), which lets both readers go
  after `LOOKS_REST` (10 s) without a question and then sleeps until the next one.

**Measured.** On the laptop, 80 components: 3.9 to 0.32 ms a look (30 components: 1.46 to
0.11 ms); what is left is the copying of the records into the picture. On the Raspberry Pi:
pending (the robot was off).

**Rejected.**
- A daemon that keeps the picture always up to date: it would work while nobody looks.
- A timer that lets the readers go: the thread waits for the next question with the rest as
  its limit, and only while it holds a reader.
- Reading slots without a mapping (`pread` of the header): the newest buffer's header is
  checked against `latest` with atomic loads, which a copy cannot do.

**Rules.**
- A picture by a reader is the picture taken now: any difference is a bug of the reader.
- A reader is held only while somebody looks.
- Nothing kept is trusted without the check of each look: the writer runs and keeps the
  slot open, the entry of each reader has the word it had.

**Tests.** `crom_shm::Slots` against `inspect` look after look: a slot that fills, readers
that come, read and go, a watcher, another reader in the place of one that left, a slot
closed and another of the same name, names that are no slot or not valid, those not asked
let go, a writer killed with its memory sealed and with files. `DirChanges`: told once,
every time within a second, always for a directory that cannot be looked at.
`picture::Reader` against `Picture::take` as components come, publish, read and go, with a
file that is no record.

**Status.** Done for 1.0.

## 20. Deployment

`crom deploy` takes the workspace a developer works in to the computer of a robot and runs it
there as a service: the same environment, started at boot, and back to the release before if
the new one does not come up. This chapter describes the description file, the steps, what is
left on the robot, how packages are built, and the rules that came out of deploying to slow
robots.

### 20.1 Goal and scope (§12, D-75)

The goal is: from the description of a system to a working robot with one command, repeatably
and reversibly, by any user on their own robot.

- **The robot needs neither ROS 2 nor CROM installed.** It needs Linux with systemd, ssh,
  rsync, tar and bash (and `openssl` and `sha256sum` for signed releases). Everything that runs
  comes from the `pixi.lock` of the workspace: its packages are sent as files and installed
  by a `pixi` that `crom deploy` brings (20.12). The developer's computer needs `pixi`, `ssh`
  and `rsync`.
- **Repeatable.** The lock file fixes the environment; releases are numbered directories.
- **Reversible.** A release that does not come up is replaced by the previous good one
  automatically; `crom deploy rollback` does it by hand.
- **It runs ROS 2 programs as well as CROM ones.** A process is a command line: an `rmw_zenohd`
  router, a ROS 2 driver, a launch of nodes, and CROM components are deployed the same way.

The first target robots are the Kobuki, the TurtleBot 4, the iRobot Create 3 with a Raspberry
Pi, TIAGo, Summit XL and the Unitree platforms, starting with the first ones.

**Why.** Deployment is one of the stated purposes of CROM: verification before running and
scheduling with systemd priorities, affinities and limits only help if what was verified is
what runs on the robot, installed the same way every time. Packing from `pixi.lock` removes
the dependency on a particular OS distribution or a ROS installation on the robot.

**Rejected.** Requiring ROS 2 on the robot; container images as the only vehicle (an OCI image
from the same lock file stays a possible option, not the mechanism); a system service that
needs root (units are *user* units with lingering, so the deploy needs no `sudo`).

**Status.** Implemented and tested end to end on the fake robot (20.11) and on a real Create 3
with a Raspberry Pi.

### 20.2 The system file, `crom.system.yaml` (D-75a and later)

One file at the root of the workspace, next to `pixi.toml`, describes the whole system. It is
the file `crom check` verifies, `crom deploy` installs, and `crom mode`, `crom restart` and
`crom schedule` load on a development computer. It is read with CROM's own YAML reader
(`crom::yaml`), the same one that reads ROS 2 parameter files.

Top-level keys:

| Key | Meaning | Default |
|---|---|---|
| `system` | Name; units, directories and logs are called after it | required |
| `domain` | `ROS_DOMAIN_ID` of every process | 0 |
| `leader` | Component that must reach Active for a release to be good | none |
| `start_timeout` | Seconds the leader has to get there | 60 |
| `environment` | The pixi environment packed for the robot | `default` |
| `build` | Packages to build, with what they need | everything in `src/` |
| `build_on` | `here` or `robot` (D-76) | `here` |
| `security` | `on` for mutual TLS (D-77) | off |
| `access` | Per-machine rights with security on (D-77) | everything allowed |
| `closed` | `true`: seal what `crom check` verified; only that runs (D-48) | false |
| `external`, `multi` | Topics written by programs `crom check` does not ask; topics with several writers (patterns with `*`) | none |
| `chains` | Named paths with `path`, `max_latency`, `network` (D-78) | none |
| `budgets` | Longest step of each activity, measured on the robot (D-99) | none |
| `schedule` | `order` and `activation` of activities (D-98) | none |
| `modes` | System modes (D-105) | none |
| `restart` | Supervised restart per component: `max`, `within`, `grace` (D-112) | none |
| `integrity` | Topics whose messages carry a checked CRC (D-110) | none |
| `blackbox` | `on`, or `size`, `incidents`, `dir` (D-109) | off |
| `faults` | `allowed`: components take the faults of `crom fault` (D-106) | off |
| `machines` | Map of machines by name | required |

Keys of a machine:

| Key | Meaning | Default |
|---|---|---|
| `ssh` | `user@host[:port]`, or an alias of `~/.ssh/config` | required |
| `platform` | pixi platform: `linux-64` or `linux-aarch64` | `linux-64` |
| `root` | Where releases go | `~/crom` |
| `clock` | What its daemon keeps: `system`, `sim` or `auto` (written as `cromd --clock`) | `system` |
| `time_reference` | The other machines take their time from this one (D-27) | false |
| `network` | `export` and `import`: the only names that leave and enter (D-77) | everything |
| `cores`, `shm` | Its processors and its `/dev/shm`, for `crom check` | measured by `crom doctor` |
| `cromd` | `realtime`, `nice`, `cpus`, `memory` of its daemon (D-80) | ordinary scheduling |
| `processes` | Map of processes by name | required |

Keys of a process:

| Key | Meaning |
|---|---|
| `run` | The command line, run by bash from the root of the workspace in the environment of the release, with what was built sourced |
| `after` | Processes of the same machine that start before it (a name or a list); a circle, or a name that is not there, is an error |
| `realtime` | `SCHED_FIFO` priority 1–99; or `nice` (−20…19), not both |
| `cpus` | The CPUs it may run on |
| `memory` | A size; above it systemd ends the process and starts it again |
| `env` | Environment variables |
| `describe` | `no` for a process that only runs on the robot (a driver), or a file with a stored description (D-78) |

**Why one file.** The description of the system is what is verified, what is sealed, what is
installed and what the security rules are derived from. Several files would let them
disagree. It also keeps the rule that the user writes what they already know (processes,
machines) and that every rigor feature is a key that is simply absent for a beginner (§18.0).

**Rules.**
- **Maps by name, not lists of maps.** Processes, machines, chains, restart entries and modes
  are maps keyed by name, so that the one YAML reader reads them and each has a name for
  messages. A new section follows the same form. Inline maps `{ }` are accepted by the reader.
- Durations carry their unit and sizes are powers of 1024 (`crom_core::units`); a value that
  cannot be read is an error that names the range.
- `crom deploy check` reads the description and reports every mistake at once, with where it
  is; nothing is sent until it is right.
- Each system-level feature travels the same way: a key here, verification in `crom check`, a
  file `crom.<feature>` in the release, an option `cromd --<feature> FILE` in the daemon's
  start script, and, when it matters for safety, inclusion under the seal's fingerprint.

**Status.** Implemented.

### 20.3 The steps of `crom deploy` (D-75, D-75a, D-75b)

`crom deploy [--target M] [--dry-run] [--no-check] [--file F]` prints one line per step, stops
at the first failure, and says what to do. The work was built in six stages that remain the
structure of the code and of its tests: S1 description and plan (`--dry-run`), S2 `doctor`,
S3 pack, send and build, S4 units, switch, wait and rollback (with `status`, `logs`,
`rollback`), S5 `init`, profiles and documentation, S6 end to end with the examples on the fake
robot.

1. **Read and validate** the description, and run `crom check` on it (20.9).
2. **Check the machine** (`doctor`, 20.8), take the deploy lock (20.7) and clean what failed
   deploys left.
3. **Build and gather.** With `build_on: here`, build the packages of `src/` as conda
   packages for the robot's platform and solve the robot's environment with them (20.6).
   With `build_on: robot`, take the environment of `pixi.lock` as it is. Either way the
   environment is a lock and the files of its packages, gathered here once and checked
   against the lock (D-141, 20.12).
4. **Send the environment**: only the package files the robot lacks, checked there with
   their SHA-256, and installed by `pixi` in `envs/<id>`, linking what the robot already had
   (20.12). Nothing is sent if the robot already has that environment.
5. **Send the sources** with `rsync` to `work/src`: everything except `build/`, `install/`,
   `log/`, `.pixi/`, `.git/`, `target/` and `__pycache__/`, and what a `.cromignore` file says
   of its directory (as a `.gitignore` does). Sources are sent even with `build_on: here`,
   because parameters and maps are read from them by relative path.
6. **Build on the robot** (only with `build_on: robot`): colcon, optimised (Release) and
   without tests, in `work/build` and `work/install`.
7. **Write the release**: `releases/<N>` with `src`, `install` (when built there), a link
   `env` to its environment, a script per process in `bin/`, `bin/cromd`, `bin/run`, the units,
   the `crom.*` files, `security/` and `sbom.spdx.json`; then the manifest of the whole tree,
   made there, checked against what was written here, signed here and verified there (D-114,
   D-169).
8. **Start it**, as one transaction on the robot (D-169, 20.13): stop what runs and read it
   back, put the units of the release in place and `current` at it, start
   `crom-<system>.target`, and wait until the release is good. If anything fails after the old
   release was asked to stop, go back to it and check it as a deploy checks a release, and say
   how that went (`restored`, `failed`, `unknown`) with the last lines of the process that
   failed. A switch cut in the middle is finished by the next command or at boot.

`--dry-run` writes the scripts, units and access rules of a release in
`build/crom_deploy/<machine>` to read them, and sends nothing.

Other verbs: `crom deploy check`, `status` (what runs, whether it starts at boot, the
fingerprint of the release and whether its signature still holds), `rollback`, `logs
[<process>|cromd] [-f] [-n N]`, `stop`, `start`, `enable`, `disable`, `remove`, and `init`.
`--target` names the machine when the description has several; `CROM_SSH_OPTIONS` adds options
to every ssh and rsync.

**Rules.**
- Each step is one line of output with its duration; a failure says the cause and the remedy.
- A failed build or a failed check changes nothing on the robot: what runs keeps running.
- Every remote command starts by setting `XDG_RUNTIME_DIR` (`remote::USER_SYSTEMD`): over ssh
  without a login session it is not set and `systemctl --user` cannot see the user manager.
  The fake robot did not show this; a real Raspberry Pi did.
- ssh is used with a key and never asks for a password.

**Status.** Implemented.

### 20.4 What is on the robot: releases, good releases and rollback (D-75b)

```
~/crom/envs/<id>/        an environment, installed once per lock
~/crom/channel/          the package files of the environments kept, as they came (20.12)
~/crom/pkgs/             the same packages unpacked, the cache of pixi: environments link to it
~/crom/tools/pixi        the pixi that installs them, of the version of the computer
~/crom/work/src          the sources as last sent; work/build and work/install, the build
~/crom/releases/<N>/     src, install, env -> ../../envs/<id>, bin, units, crom.* files
~/crom/current           -> releases/<N>: what runs
~/crom/trust/ca.pem      the certificate of the authority, outside the releases
~/crom/tools/crom-verify the verifier of releases, outside the releases (D-169)
~/crom/tools/crom-switch the switch of releases, with its journal in releases/<N>/journal
~/crom/switching         -> releases/<N> while a switch is open (D-169)
```

- **Always build in `work/`.** The release receives a *copy* of `work/install` with the paths
  inside its text files rewritten to the release location, the way conda relocates packages.
  A new environment, or a different build mode, starts the build from scratch.
- **A release is good** when its leader is Active within `start_timeout` *and* every process
  has run for 5 s without restarting, measured on the monotonic clock of the robot from the
  first reading where all was well (D-169). Without a leader the second condition is enough.
  With `closed: true`, everything sealed for the machine must also be running.
- **Rollback is automatic and only goes to a good release**, and is checked as a deploy
  checks a release (D-169). `crom deploy rollback` is the same switch, to the good release
  before the current one. A bad release keeps what its processes said in
  `releases/<N>/start.log`.
- **Retention.** The last 5 good releases are kept, with the environments they use;
  environments no kept release uses are pruned, and the package files and cache entries
  that no kept environment uses with them. When room is short, the environment of the good
  release before the current one goes first (20.7).
- **On the robot itself**, `~/crom/current/bin/run <command>` runs any command in the
  environment of the running release (`ssh robot ~/crom/current/bin/run crom graph`).

**Why.** With the leader alone, a process that died at start-up went unnoticed; the 5 s rule
catches crash loops. Building in a fixed `work/` keeps the build incremental between releases.

**Rejected.** Building directly in `releases/N/install`: it mixed releases, because CMake
remembers where it found each package (`<pkg>_DIR`) and colcon does not reconfigure when
`--install-base` changes.

**Rules.**
- `current` is switched atomically and only after the release verified its signature.
- A release never depends on files of another release; only environments are shared.
- Rollback never goes to a release that was not itself good.

**Status.** Implemented.

### 20.5 The systemd units (D-75a, D-80, D-112)

`crom deploy` writes *user* units: `crom-<system>.target` (started at boot through lingering),
`crom-<system>-cromd.service`, and one service per process.

- Every unit starts the verifier outside the release (`<root>/tools/crom-verify start`),
  which checks the release `current` points at before anything of it runs and hands over to
  its script (D-114, D-169). The daemon unit does so with `Restart=always`, and carries the
  scheduling of the `cromd:` key. Its start script passes `--clock`, `--export`,
  `--import`, `--sealed`, `--modes`, `--restart`, `--integrity`, `--blackbox` and
  `--time-reference` as the description says. The clock is fixed in the unit because a pin
  written after start raced with the daemon, which clears old pins when it starts.
- Each process unit has `After=` from `after:`, the priority (`realtime` as `SCHED_FIFO`, or
  `nice`), CPU affinity, `MemoryMax=` and `Restart=on-failure`. A process that hosts a
  component with a `restart:` entry also gets `StartLimitBurst` and `StartLimitIntervalSec`
  from `max` and `within` (the strictest if several components share the process).
- The preamble of every process exports the domain, and with security `CROM_SECURITY_DIR`,
  `ZENOH_SESSION_CONFIG_URI`, `ZENOH_ROUTER_CONFIG_URI` and the `RUST_LOG` filter (unless the
  process sets its own), also for the ROS 2 processes of the release.

**Why systemd.** It already does supervised start, ordering, priorities, affinity, memory
limits, restart limits and logs on every Linux robot. `cromd` does not launch processes
(D-1), so there is one supervisor of processes and it is the system's.

**Rules.**
- Process supervision belongs to systemd; lifecycle supervision belongs to `cromd`. A feature
  that needs a process started or limited writes it into a unit.
- Units are generated from the description and never edited on the robot: an edited unit
  fails the signature check at the next start.

- The daemon unit is `Type=notify` with `NotifyAccess=main` and `WatchdogSec=15`: `cromd`
  says it is ready once its gateway runs, and stops feeding the watchdog when one of its
  essential threads stops answering, so that systemd restarts a hung daemon too (Aud-9,
  19.1). The start script `exec`s the daemon, so the notifications come from the main
  process.

**Status.** Implemented.

### 20.6 Where packages are built: `build_on` (D-76)

`build_on: here` is the default: the packages of `src/` are built on the developer's computer,
as conda packages for the robot's platform, and the robot only installs them. It suits a slow robot
(a Raspberry Pi) and a release that is handed over. `build_on: robot` builds on the robot with
colcon, incrementally; it suits a robot as fast as the computer while developing, and then the
robot's environment needs colcon, cmake and the compilers. The default was `robot` at first
and was changed after deploying to a Pi.

With `here`:

- The workspace packages are the `package.xml` files under `src/` without `COLCON_IGNORE`;
  deploy takes the closure of `build:` among them and their topological order.
- One pixi manifest per package is generated in
  `build/crom_deploy/packages/manifests/<pkg>`, outside the user's code: the source is the
  package, the backend is `pixi-build-ros`, and host and run dependencies point by `path` to
  the workspace packages it depends on. Rust and its standard library for the target are added
  when the package uses cargo. Workspace packages named in `test_depend` are built from source
  too, so that the published package (another version of the same code) is not taken instead.
- `pixi build --target-platform <platform>` builds each, in order, into a directory of
  `.conda` files. For another platform this is cross-compilation (x86_64 → aarch64), which
  CROM and the packages that use it support: the `crom` type generator and `cargo` are those of
  the build machine, target prefixes are passed to the generator, and the CMake helpers
  `crom_cargo_args()` and `crom_cargo_output()` hide it. Interfaces cross-compiled for the robot
  get NumPy and `cross-python`, as RoboStack builds them. Nothing installed for the user of
  the computer (`~/.local`, `PYTHONPATH`) gets into a build.
- **A local channel, then a solve.** The `.conda` files are indexed as a local channel
  (`rattler-index`) and the robot's environment is *solved* in a generated workspace: the local
  channel, the user's explicit dependencies pinned to their lock, and the built packages. The
  solver adds what the packages need at run time, and compilers and colcon are left out.
- The lock of that solve is what goes to the robot, with the files of its packages: only
  those it lacks travel (D-141, 20.12). pixi writes a package of a channel of this computer
  as a path, as it is; `crom deploy` takes it as a file to copy, not a URL to fetch.
- On the robot there is one environment per lock, no `install`. With no packages in `src/`
  there is nothing to build and the environment goes as it is.

Measured: the CROM examples cross-built for aarch64 give a 314 MiB environment, against
1.4 GiB with what it takes to build.

**Why.** Compiling a navigation stack on a Raspberry Pi takes a long time and wears its SD
card; a delivered release should not carry compilers. Building as conda packages reuses the
packaging the ROS ecosystem already has (RoboStack) instead of inventing a format.

**Rejected.**
- `pixi publish` through pixi-pack: it does not mark the build as cross, uses the target's
  Python and fails under emulation.
- `pixi-pack --inject` of the built packages (the first design): the missing run dependencies
  had to be discovered one by one; a solve finds them.
- Running `--crom-describe` on the robot's binaries from the build machine: a cross-built
  binary cannot run there. A process may give `describe: <file>`; the general answer is the
  open item A-11.

**Rules (found the hard way).**
- pixi's build cache does not see every change in a package (a `.cmake` file, for instance):
  deploy hashes the sources of each package and deletes its cache and that of its dependents.
  A rebuilt package keeps its file name but brings another SHA-256 in the lock, so it is
  copied into the channel again and its old entry leaves the cache on the robot; otherwise
  the robot would keep old binaries.
- The conda package of `crom` ships `libcrom_c.so`. In conda builds, find `zenohc` before
  `zenoh_cpp_vendor`, use `gcc-ar` when there is no unprefixed `ar`, and link `Threads` in
  `crom_cpp` (glibc older than 2.34).
- Version pins of the workspace's `build` feature apply when building here.
- A process reads its own start time from `/proc/<pid>/task/<pid>/stat`: under qemu-user the
  other path is off by one tick half of the time, and the daemon declared live processes dead.

**Status.** Implemented, including cross-compiled interfaces, on a real aarch64 robot.

### 20.7 Room on the robot, long steps, and the deploy lock (D-76, D-75, D-153)

**Room.** Installing needs room for what arrives, for what is unpacked of it and for what is
copied instead of linked; a failure must not leave it behind. One mechanism covers it:

- `prepare`, holding the deploy lock, deletes `tmp/` and the environments without a
  `.complete` marker (left-overs of failed deploys), and reports the free space, the `pixi`
  there and the package files its channel has, already checked;
- before sending, the room needed is six times what arrives new plus half of what the files
  of the environment weigh (`environment::room`); if there is less, the environment of the
  good release before the current one goes, if it is another one, with what only it used
  (`make_room_script`), and if it is still short `release::room_for` stops, stating the free
  space, the space needed and what is being kept;
- the install script deletes its own output on failure (`trap ERR`), and what no kept
  environment uses is pruned from the channel and the cache (`PRUNE`);
- only the environments of the current release and of the previous good one are kept when
  room is short.

**Long steps do not hang from ssh.** Unpacking 614 packages onto a Pi's SD card (before
D-141) saturated it; the Pi missed the ssh keepalives, `crom deploy` took the step as failed and released the lock
while the unpack went on, orphaned, where another deploy would have deleted it half-way. Every
long robot-side step (installing the environment, colcon build) therefore:

1. is launched detached from the session (`setsid nohup`, output to a log of the release, exit
   code to a file) and **holds the deploy lock itself**: the step releases it when done, not
   the ssh session;
2. is polled from the computer with short connections every 5 s, tolerating some failures,
   until the exit code appears or a total limit is reached;
3. runs with `nice -n 19 ionice -c3`, so the robot, the release running on it, its network and
   its ssh stay responsive (§18.0b).

A network cut in the middle of the step leaves the step to finish, and the next deploy finds
it done.

**A long step says how far it is (D-153).** Only what is measured, never an estimate: packages
built or installed, bytes brought or sent, processes that run. There is no time left, because
packages take very different times. Every tool runs through one function,
`remote::run_followed`, which tells what the tool says while it runs. Each step turns that into
a `Far` (done, total, unit, what it is at), and `Track` (`deploy/far.rs`) decides when it is
worth saying: on a terminal its line is written over every second; in a file, a line every
30 s; with `--json`, the `progress` event (every second while something changes, every 5 s
while nothing does), which Crom Manager draws. The jobs on the robot give their count in the
same look every 5 s, with no more connections. The sign of life is how long nothing has moved
and the tool has said nothing: a clock that goes on only shows that `crom` is alive.

**The lock, with an owner.** One deploy at a time goes to a machine. The lock says who holds
it (computer and process). A deploy from this computer that died without releasing it leaves
it behind; the next deploy from the same computer sees that the process is gone and takes it.
A lock held from another computer is reported and respected.

**Operating a deployed system.** `crom deploy stop` and `start` act now, through the switch
of the robot (D-169): `stop` reads the units back and says the system stopped, failed to, or
that it is not known; `start` waits for the system to come up as a deploy does; `enable` and `disable` say whether it starts at boot;
`status` says both. `remove` stops the system, disables it, removes its units and deletes what
deploy put in its root (releases, environments, the build), saying how much it frees. It asks
first (`--yes` skips the question) and refuses, touching nothing, when the root holds anything
deploy did not put there, a release of another system, or is the home directory itself. What
was set up with `sudo` (lingering, limits) stays.

**Rules.**
- A deploy step on the robot never depends on the ssh session that started it, and never runs
  at a priority that can disturb the running release.
- Every script that creates something large removes it on failure.
- `remove` deletes only what deploy created and can prove it created.

**Status.** Implemented.

### 20.8 `crom doctor` and `crom deploy init` (D-75, D-94)

`crom doctor [--target M]` answers "can the robot take it, and what to change" over one ssh
connection, each finding with its remedy. It checks: ssh with a key; the platform against the
description; systemd for the user and lingering; that the root can be written; free space;
clock synchronisation; `/dev/shm` and its size (a warning below 1 GiB); the real-time limit
when a process asks for a priority and the niceness limit, the daemon's too; the CPUs named;
the memory controller when a limit is set; `rsync`, `tar`, `bash`; `openssl` and `sha256sum`;
and whether the kernel seals memory, with the value of `ptrace_scope` (D-113). `crom deploy`
runs it first and stops on a failure. Still pending in `doctor`: the uncertainty of the common
clock between machines (D-27).

`crom deploy init --ssh user@robot [--robot R] [--name N] [--platform P] [--distro D]` writes a
first `crom.system.yaml` and, if there is none, a `pixi.toml` with ROS 2 of the given
distribution (RoboStack), `rmw_zenoh_cpp` and what it takes to build. `--list` shows the robot
profiles: `kobuki`, `icreate3`, `turtlebot4` and `custom`. Lines marked `CHECK` are what
depends on the user's robot (drivers, ports, parameters). Profiles set `describe: no` on
drivers. The Create 3 base speaks ROS 2 over DDS, so the `icreate3` and `turtlebot4` profiles
run `crom_dds_bridge` (D-94) on the robot.

**Why.** Most deployment failures are properties of the target (limits, lingering, space,
clock) that are cheap to check before sending gigabytes. Profiles exist so that a user with a
common robot starts from something that works, not from an empty file.

**Rules.**
- A new requirement on the robot gets a `doctor` check with a remedy in the same change.
- A profile contains only what is true of that robot, and marks what the user must verify.

**Status.** Implemented.

### 20.9 `crom check` stops a deploy only when the system declares rigor (§18.0)

`crom deploy check` and `crom deploy` run `crom check` before sending anything. What it finds
is advice, and the deploy goes on, unless the system declares rigor: `closed: true`, `chains:`
or `modes:` (`declares_rigor`). Then an error stops the deploy. `--no-check` skips the check,
and cannot be combined with `closed: true` or with `modes:` (the check is what says which
machine keeps the modes and in which order). `crom check` called by hand always returns its
errors: there, rigor was asked for.

The same switch governs the other deploy-time requirements: a system with `closed: true`
requires the signature of the release (D-114) and can require sealed memory (D-113); one
without it writes the signature and only warns on a mismatch.

**Why.** A beginner who deploys a talker must not be stopped because a topic has no reader
yet. A team that wrote latency chains or modes has said it wants to be held to them.

**Rules.**
- A new deploy-time verification states what a system without rigor sees (a warning, the
  deploy continues) and what a system with rigor sees (an error).

**Status.** Implemented.

### 20.10 The fake robot

`tools/fake_robot` is a podman container with systemd and sshd that takes deploys as a robot
would (`start.sh <key.pub> <port>`), on `localhost` and platform `linux-64`.
`FAKE_ROBOT_PLATFORM=linux/arm64` makes it an emulated arm64 machine: slow, but what runs
there is what an arm64 robot runs. `start.sh <key> <port> <name> host` puts it on the network
of the computer, with its own shared memory, so that its daemon reaches a router and a
simulator here. `tools/fake_robot/e2e.sh <crom_examples>` deploys the examples, then a release
that does not come up, then rolls back by hand, and checks each step. Two domains with two
routers on one machine serve as two "machines" for the tests of D-95. Without a container,
`crom-cli/tests/deploy_machine.rs` deploys against a machine that is this computer, with fake
`ssh`, `systemctl`, `journalctl` and `pixi` first in the `PATH` and the real `rsync` and
`openssl`: status, stop, start, enable, disable, rollback, logs, remove, doctor and the
environment of D-141, also secured, and a link cut in the middle of a switch.
`crom-cli/tests/deploy_switch.rs` runs the switch of the robot itself with faults after each
of its steps (D-169).

**Why.** Deployment must be tested in CI and by contributors without hardware. The fake robot
found most problems; the real one found those tied to a login-less ssh session, SD-card I/O
and cross-compiled interfaces, each of which became a rule above and a test where possible
(the network cut in mid-step is tested on the fake robot).

**Rules.**
- A change to `crom deploy` passes `e2e.sh`. A defect found on a real robot gets a test on the
  fake robot when it can be reproduced there.

**Status.** Implemented.

### 20.11 Planned work for deployment

- **Faster deploy, the rest (was Aud-35).** The incremental environment is done (D-141,
  20.12); its measurement on the Pi is pending. After 1.0: `ccache` in `pixi build`, measured
  apart, and not rebuilding dependents when the interface of a package does not change, which
  is delicate because the cache rule of 20.6 exists precisely to avoid stale binaries.
- **Every machine of a system in one go.** A description may have several machines; today each
  is deployed with its own `--target`.
- **Deployment to several robots.** Crom Manager deploys through `crom deploy --json`, one
  machine after another, the first alone first and none after one that fails (19.15). A
  fleet in one batch (preflight, plan, canary, a batch report) is still to be designed
  against what `crom deploy` offers, without duplicating its logic.
- **`--crom-describe` under cross-compilation (A-11)**, planned for 1.0.
- **Real-time measurement on the robot** under `PREEMPT_RT`, pending on hardware.
- **After 1.0:** a microcontroller as one more machine of the system (`microm`), and
  protection of the unpacked environment by the kernel (dm-verity, IMA).

### 20.12 Only the packages the robot lacks are sent (D-141)

**What.** An environment is **a lock and the files of its packages**. The files are gathered
on the computer once, the robot keeps a channel of them and a cache of pixi, and only what it
lacks travels. The same mechanism serves `build_on: here` and `build_on: robot`.

**How.**

1. **Here.** The lock of the robot is cut down to one environment (`default`) and one
   platform, with the URL of each package rewritten to `file:///__CROM_CHANNEL__/<subdir>/
   <file>` and its `subdir` written (lock version 7 asks for it outside a channel). With
   `build_on: here` it is the lock solved with the packages built here; with `build_on:
   robot`, the environment of the workspace's `pixi.lock`. The files are downloaded once to
   `build/crom_deploy/channel/<subdir>/` (the packages built here are copied from their
   channel, which pixi may write as a plain path) and checked against the SHA-256 of the lock;
   `.sums` lists those already checked. PyPI packages are not deployed: a `pypi:` entry in the
   environment is said and stops the deploy.
2. **Sent.** rsync sends the list of files of the lock to `<root>/channel/` (times kept: what
   did not change does not travel), with the lock and its `SHA256SUMS`.
3. **On the robot.** `pixi install --frozen`, with the static `pixi` of the version of the
   computer in `<root>/tools/pixi` (the same binary when the platform is the same; otherwise
   the one of that release, checked with its `.sha256`, fetched once), installs in
   `envs/<id>/` with `PIXI_CACHE_DIR=<root>/pkgs`, which stays: what was there is
   hard-linked, only what is new is unpacked. No network. `env -> .pixi/envs/default` and an
   `activate.sh` like the one of `pixi-unpack` (`PATH`, `CONDA_PREFIX`, `activate.d`), so
   releases, units and start scripts did not change.

**Integrity (D-114).** pixi does **not** check the SHA-256 of a `file://` package (tested: it
installs a tampered one). CROM does: the lock arrives with its SHA-256, and on the robot
`sha256sum -c` checks every file that is not already in `channel/.sums` before installing; a
file that arrives new has its entry in the cache removed. A tampered lock, list or package is
not installed.

**Disk.** The cache and `channel/` keep only what the kept environments use; they are pruned
when an environment is installed or removed. Room needed: six times what arrives new, plus
half of what the files of the environment weigh, for what is copied instead of linked
(20.7).

**Measured.** On the computer (the environment of the end-to-end test, 468 packages):
`pixi-unpack` 13.4 s; `pixi install` with an empty cache 3.2 s, with a full one 0.6 s; the
environment owns 252 MB, the rest are links to 2.9 GB of cache. On the simulated robot: the
environment step with one more package in the lock went from 46.6 s (everything again) to
5.7 s (1 of 469 sent); an empty robot from 45.8 s to 7.1 s (plus 28 s of download on the
computer, once); disk with two environments from 9.8 to 8.4 GB.

**Why.** Before, every new lock was sent whole (rsync of one fixed archive, which the delta
helps little) and `pixi-unpack` unpacked on the robot **every** package (614, about 3 GB) into
a temporary directory, without a cache: five to six minutes on a Pi, and nine times the size
of the pack on disk at once. Changing one of our packages redid everything. Deploying to
robots is one of the purposes of CROM (2.2).

**Rejected.** `pixi-pack` and `pixi-unpack` (above). Trusting pixi to check `file://` packages.
Sending PyPI packages.

**Rules.**
- What is installed on the robot is checked there against the lock before pixi sees it.
- The channel and the cache on the robot hold only what a kept environment uses.

**Status.** Implemented, with `tests/deploy_environment.rs` (the lock cut down and its
refusals; gathering and checking; a package rebuilt with the same name; installing with a fake
`pixi` that links what was there, unpacks what is new and prunes; a tampered lock, list or
package not installed), `deploy_machine` and the end-to-end test of the simulated robot with
the real `pixi`. Pending: the measurement on a Pi.

### 20.13 A deploy is a transaction, and the operator is told the truth (D-169)

**Status.** Implemented. Accepted by fmrico (2026-12-25), from the independent audit of
2026-12-24 (DEP-01, DEP-02, DEP-03, I21, I22, I23, I24, I25, I26, I29, N06, I30) and its
verification on `e15cd32`.

**The problem.**
- **Switching is not a transaction.** Between stopping the running release and starting the
  new one, `crom deploy` removes units, copies others, moves `current`, reloads and starts. An
  ssh or `systemctl` error, or a timeout, inside the switch or the wait leaves with `?` before
  the rollback: the robot is left stopped, with a half-copied set of units (DEP-03, I23). The
  automatic rollback says the previous release "runs again" without checking it (I21); a stop
  that failed is reported as done (I22); "steady for 5 s" is five readings, four seconds
  apart at best (I24).
- **The signature does not cover what runs.** The manifest lists what was written locally
  (scripts, units, seal, tables); `install/` and `src/`, built on the robot or sent, are not
  in it, and the check only verifies what is listed: a changed `.so` passes (DEP-01), against
  17.11 and the threat model. The units `source` the release's environment before verifying
  it (DEP-02).
- **Crom Manager can say more than it knows.** A deploy timeout that the child ignores is not
  enforced (I25); a `done` event followed by an error exit counts as success (I26); a failed
  first watch of `usage` is not retried (I29); a view with no fresh evidence still shows
  healthy, and a reconnection shows old data as current (N06, I30).

**Decision: the switch is a state machine kept on the robot.** The release directory holds a
small journal written before each step (`prepared`, `stopped`, `switched`, `started`,
`verified`, `committed`, or `reverting`, `reverted`, `stopped-unverified`), with the release
it comes from and the one it goes to. Every step is idempotent and the whole switch is one
script on the robot, so a cut connection does not leave it half done: the next `crom deploy`,
`status` or boot reconciles from the journal. Any failure after the old release stopped goes
to **one** restore operation: switch back, then the same `wait_up` as a deploy; its outcome is
`restored`, `failed` or `unknown`, and that is what is said. Stopping is confirmed by reading
the units back (`stopped`, `failed`, `unknown`), never assumed. Steadiness is measured on a
monotonic clock from the first good reading, reset by any restart.

**What is signed is what runs.** The manifest is made of the release tree as it is on the
robot after building (`install/`, `src/`, scripts, units, tables): every file with its hash,
links as links, modes. A build on the robot produces it there and the deploy signs its digest;
a build here signs it here. Verification rejects a listed file that changed and a file that is
not listed (an explicit allowlist covers logs and caches), and it runs **before** anything of
the release is sourced or executed: the units call a verifier that lives outside the release,
installed with `cromd` itself, which then hands over to the release. The environment stays
outside the signature, as 21.9 already says, and its digest is recorded.

**Crom Manager tells what it knows.**
- A deploy runs with an absolute deadline: SIGTERM to the process group, a grace, then SIGKILL;
  the result is the robot's state read back, or `unknown` until it is read.
- Success needs a `done` event, exit code 0 and no timeout together; a contradiction is shown
  as such, with the release found on the robot.
- Every watch (graph, top, usage) uses the same retry, with a generation that a newer demand
  cancels.
- Each view shows the age of its evidence: no data, or data older than its window, is
  `unknown`, never healthy; after a reconnection old data stays visible, labelled old, and
  actions that need the current identity wait until it is confirmed. Every action carries the
  identity it was confirmed for (the header `x-crom-identity`: instance, process, start and
  domain), and the server answers `409` to one that is not the identity it serves: none, a server
  started again, another domain.

**What it replaces.** The `?` exits of `flow.rs` around the switch, the separate rollback
paths, `stop_script`'s `; true`, the count of five readings, the local manifest, the verifier
inside the release, and the per-watch retry logic of the Manager server.

**Tests.** On the fake robot (20.10), a fault injected after each step of the switch (ssh cut,
`systemctl` failing, a reboot simulated), twice in a row: the result is always the old release
verified, the new one verified, or an explicit "intervention needed"; a previous release that
comes up and dies a second later is not called restored; a stop with ssh down is `unknown`. A
byte changed in a binary, a library, a script of the environment, a link and a unit, and an
extra file, are each rejected before any code of the release runs. The audit's Manager probes
(F) become tests.

**How it was built.**
- **Two programs on the robot, outside the releases.** Every command of `crom deploy` that
  touches a release first installs them under `<root>/tools/` when they differ from those of
  this `crom` (`switch::with_tools`; nothing is made where nothing was deployed): the verifier
  `crom-verify` (`security::verifier`) and the switch `crom-switch` (`switch::program`). Both
  use only the tools of the system (bash, coreutils, find, awk, openssl). They sit next to `trust/ca.pem`, which is what "installed with `cromd`
  itself" became: installed by the deploy that installs the daemon, never inside a release.
- **The switch.** `crom-switch <root> <prefix> switch <n> <keep> | rollback <keep> | start |
  stop | reconcile | state`. One at a time: the lock `<root>/.switch.lock` holds the pid of
  the switch that runs, so a switch killed or cut by a reboot holds nothing (a lock on an open
  file was tried first: the processes the switch had started kept it after it was killed); `<root>/switching` points at the release of an open switch; the journal is
  `releases/<to>/journal`, one line per step (`<step> from=<n|-> to=<n> at=<uptime>[ restore=|
  stop=][ why=]`), synced before the step. While a switch is open the target does not start at
  boot; at its end it does if what runs is known good (committed or restored). The unit
  `crom-<system>-reconcile.service` (oneshot, enabled with the units) runs `reconcile` at boot:
  a switch cut before `verified` goes back; one cut after it is started and checked again, then
  committed. How a release is judged is in the release (`crom.start`: leader, closed,
  `start_timeout`), so going back uses the judgement of the release it goes back to. Readings
  every second on `/proc/uptime`; good after five seconds from the first reading where every
  unit runs, none restarted, the leader Active and (closed) the seal complete; a unit systemd
  cannot read makes the wait `unknown`. Retention of good releases is part of the commit. The
  computer runs the switch as a long step apart from ssh (D-153) whose output it follows line
  by line over one connection (`remote::long_script_live`), falling back to looking every 5 s
  when the connection drops; when no end was said, it reads the journal (`state`) and finishes
  an open switch (`reconcile`). `deploy`, `status`, `rollback`, `start` and `stop` finish a
  switch left open before anything else. `stop` says `stopped`, `failed` or, when the machine or
  systemd does not answer, `unknown`.
- **The manifest** (`crom::release`): `release.manifest`, a header with its version and the
  SHA-256 of the environment's lock (`environment <sha256|none>`), then one line per entry,
  `<f|l|d>\t<mode|->\t<sha256|target|->\t<path>`, sorted by path. Not signed: `journal`,
  `start.log`, `start.result`, `.good`, `.bad` at its top, and every `__pycache__`. The deploy
  writes the files of the computer and the security configurations, then `crom-verify list`
  makes the manifest there; the computer checks that every file it wrote is in it with its
  SHA-256 (`Manifest::differs`), signs it (`sign_manifest`) and sends the signature, and
  `crom-verify check` must pass (an error with rigor, a warning without). A release made before
  keeps its `release.sha256` and is still checked, said as covering only its configuration
  (`covers` in `deploy status`). A name with a control character or a backslash cannot be
  listed and stops the deploy.
- **Before anything runs.** Every unit is `ExecStart=<root>/tools/crom-verify start <root>
  <process> [--required]` (`--required` with rigor). For the daemon it checks the release
  `current` points at, whole, and that the units installed are those of the release, records
  what it checked (`<root>/.verified`: the release, the digest of its manifest and the shape of
  its tree: sizes, times, inodes, modes, links, read without hashing) and `exec`s
  `bin/cromd` (still the main process for `Type=notify`). A process whose release has that
  same shape and a manifest still signed starts at once; any other is checked whole. The
  scripts of the release no longer check anything.
- **Crom Manager.** `cromRunner` starts `crom` in a process group of its own; at the deadline
  SIGTERM to the group, SIGKILL after 5 s, an answer at most 1 s later whatever holds its output;
  a line longer than 64 KiB is dropped up to its newline and counted (I27). `judge` decides
  `done` (a `done` event, exit 0, in time), `failed`, `contradicted` or `timed_out`; any end but
  `done` stops the job and reads back `crom deploy status` (its own 30 s deadline), shown as the
  release found or "not known". One retry for every look with a watch (`ps`, `top`, graph, the
  graph of every topic, usage): each runs in a lane whose identity is its generation, replaced
  by a newer demand, whose late answers and pending retry are voided. The pages tell transport
  (`connection`), identity (`confirmed` only after a `manager` event on this connection) and
  data of before (`old`) apart; evidence is `none`, `failed`, `old`, `stale` (older than 5 s)
  or `current`, aged by a one-second clock; a component's health without current evidence is
  `unknown`; every change goes through one confirmation that waits, with its reason, until the
  identity is confirmed; every POST of the pages goes through one `post` that carries the
  identity confirmed on the connection (`identityOf` of `protocol.ts`, shared by the server and
  the pages), and the server checks it before reading the body (`409` otherwise). Deployments
  show what the signature covers and the last switch.

**Tests.** `deploy_switch` (`crom-switch` with a `systemctl` that keeps each unit and fails or
reboots the machine after a chosen step, and a clock that only `sleep` moves): a failed
`systemctl` and a reboot after `prepared`, `stopped`, `switched`, `started`, `verified` and
while going back, twice in a row (24 runs, each ending as expected); 4.9 s and 5.1 s; an old
release restarted a second after it came up is `failed`, not restored; stop read back
(stopped, failed, unknown); rollback as the same switch; one switch at a time; retention.
`supply`: a byte of a binary, a library, the setup script, a unit, a link retargeted, a mode,
an added and a missing file, a changed environment lock, each refused and named; what a running
release writes accepted; every unit refusing with rigor before its process runs; an edited
installed unit; a release signed before. `deploy_machine`: whole deploys through the switch, a
link cut for 8 s in the middle of a switch, a cut switch finished by `status`, a stop with ssh
down said as not known. `tools/fake_robot/e2e.sh` adds a changed library and an added file
(said by `status`, and by `cromd` when it starts), a switch killed on the robot finished at
once, and a stop with sshd down. Manager: server 82, pages 145 (see 19.15), the identity of a
change included (none, another server, started again, another domain or instance: `409`).

**Rejected.** A distributed transaction across machines: 1.0 deploys one machine at a time and
says so (DEP-05). Signing the environment's packages: they come from the lock file and their
digest is recorded; signing them is after 1.0. Checking the whole tree at every start of every
process: at boot on a Pi that is several seconds of hashing per process; the daemon checks it
whole and a process checks that nothing in it moved since (a same-user process that keeps
sizes, times and inodes is outside what CROM protects, see the threat model).

## 21. Security

Security in CROM covers who can read and write the data of a machine, what crosses the
boundary of a machine and who is on the other side, and whether what runs on the robot is
what was built. It follows two ideas: decisions are paid once, at connection time, never per
message; and the user writes no separate policy, because the policy is derived from the
system description.

### 21.1 Paying at connect time, and what is on by default (D-44, D-77, Aud-14)

**Principle.** Local data travels through mapped memory, so the access decision is taken by
the operating system kernel at the moment of mapping. Afterwards there is nothing to check per
message: neither encryption nor signature is needed inside a machine. At the boundary of the
machine there is one process with a network connection, `cromd`, so TLS, authentication and
access rules live in one place and cost only there.

**The rule on defaults.** Security must be very simple, almost automatic, and never a headache
for a beginner:

- what is *transparent* is on by default: the private domain per user (level 1) and, where the
  kernel supports it, sealed memory (D-113). Nobody notices them except that things fail less;
- anything that can *hide* something (TLS, access rules, per-topic filters) is off by default
  and is turned on in one step (`crom security enable`, `security: on`). By default everything
  is open, as in a ROS 2 system without security;
- when something is not visible because of security, `crom why` and `crom graph` say so.

**One wording (Aud-14).** D-44 was once titled "secure by default", and D-77 stated the rule
above ("off by default if it can hide topics"); they were not the same promise. The wording
chosen is the second, written the same everywhere: **security on the network is off by
default, and one step turns it on** (`security: on`, or `crom security enable`). What is
transparent (the private domain, sealed memory) is on.

**The user writes no separate policy.** At level 1 the user writes nothing. Above it, the user
writes what the system description already holds (inputs, outputs, `local`, `network:`,
`access:`), and the Zenoh configuration is generated from it.

**Limits that are stated, not solved.** Root sees everything. Within one user there is no
isolation from a malicious process without separate users. Denial of service by CPU or memory
is a matter for cgroups and the limits in the units. Remote security is that of Zenoh and its
configuration.

**Rules.**
- No per-message security cost on the local data path.
- A protection that can make a topic disappear is never on by default and always explains
  itself in `crom why` and `crom graph`.
- No policy file to maintain by hand beside the system file.

**Status.** Implemented, with one wording (Aud-14).

### 21.2 Levels and threat table (D-44)

| Threat | Defence | Cost | Level and status |
|---|---|---|---|
| Another user of the machine reads or writes topics | Domain directory per user, `crom-<uid>-<id>`, mode 700, files 600; refusal to use a directory that is not ours, is a symbolic link, or has more open permissions | None | Level 1. Implemented |
| Another user creates the directory name beforehand | The same owner-and-mode check on open (`ensure_private`) | None | Level 1. Implemented |
| A critical topic leaves the machine, or outside data enters it | `local` endpoints in code; `export` and `import` per machine | None | Level 2. Implemented (D-77) |
| Unauthorised remote access | `cromd` is the only process with network: mutual TLS and Zenoh access rules in one place | Only at the boundary | Level 2. Implemented (D-77) |
| A process of the same user writes or truncates another's data by mistake | Sealed memory (`memfd` with seals) | None on the data path | Implemented (D-113) |
| A component reads or writes what it did not declare (same user) | A sealed system: only verified ports exist (D-48). Connection mediated over a Unix socket with `SO_PEERCRED` and descriptors passed with `SCM_RIGHTS` | Once, at connect | Seal implemented. Mediated descriptors: level 3, after 1.0 |
| A process of the same user inspects another (`ptrace`, `/proc/<pid>/mem`) | Different users or sandboxes per criticality group, generated by `crom deploy` as units | None at run time | Level 3. After 1.0 |

Level 1 replaced a state in which the domain directory was `/dev/shm/crom-<id>` with mode 775
and files 644: any user could read all topics, the name was predictable in a world-writable
directory, and the reader registry was world-writable.

**Rejected.** Per-message encryption or signing inside the machine: the kernel already decides
at mapping time, and it would put a cost on every message of every control loop. A daemon
that hands out descriptors as the normal path (level 3 as first designed): components must
work without the daemon (D-1), so sealed memory was done without it (D-113).

**Rules.**
- Every directory and table of the domain is created through `ensure_private`
  (`private_dir`, `create_private`); never `create_dir_all` in `/dev/shm` (guard
  `tools/one_way.sh`).
- Files that cross processes are written with `crom_shm::files` with explicit permissions
  (0600 by default).
- Open questions A-24 (sharing a domain between several users through a declared Unix group)
  stays open; A-25 (fit with SROS2 and with the security configuration of `rmw_zenoh`) is
  closed by D-77.

**Status.** Levels 1 and 2 implemented; level 3 after 1.0.

### 21.3 What crosses the machine boundary, per topic (D-77)

Two ways to say it, one place that decides.

**In code, for what is critical: `Options::local()`** on an input or an output (in every
language; one byte of padding in the C options struct, so its size did not change). It is
recorded in the endpoint record and `cromd` enforces it: a local output is not published
outside, and a local input is not fed from outside, even if an outside node publishes the
topic (a local input does not read the gateway's writer). Typical uses are the brake and the
controller's `/cmd_vel`. The record carries `local=true` only when it is local; an older daemon
rejects such a record, so the topic does not leave either: it fails closed.

**Per machine, in the system file:**

```yaml
machines:
  robot:
    network:
      export: [/odom, /scan, /tf, /map*]    # the only names that leave (default: everything)
      import: [/goal_pose, /initialpose]    # the only names that enter (default: everything)
```

Patterns use `*`. The lists apply to services and actions by name: offering a local one
outside is exporting it, and using an outside one is importing it; an action goes by its name
with all its parts. `crom deploy` passes them to the daemon; by hand, `cromd --export` and
`--import`.

`crom_core::policy` is the single place that decides, for both `cromd` and `crom why`. What
stays is visible: `crom graph` draws a link `(kept here)` for what stays on the machine while
somebody outside waits for it (`kept` in the table and dot outputs), `crom why` says "does not
go out: policy" or "does not come in: local" and who outside is waiting, and `cromd` says it
once in its log.

**Why.** The most important security property of a robot is often that its command topic
cannot be written from the network. That should be one word next to the port, verified where
the network is, and it costs nothing per message because the gateway simply does not forward.

**Rules.**
- One decision function (`crom_core::policy`) for the daemon and the tools, so that what the
  tool explains is what the daemon does.
- `local` fails closed across versions.
- Filters act only if someone writes them; an absent `network:` means everything crosses.

**Status.** Implemented, with the example `local_talker` in Rust, C++, Python and Ada tested
against a ROS 2 listener.

### 21.4 Mutual TLS with CROM's own authority, shared with ROS 2 nodes (D-77)

The network security of CROM is Zenoh's own, the same a ROS 2 node with `rmw_zenoh` uses.
`cromd` accepts a Zenoh session configuration file (the variable `ZENOH_SESSION_CONFIG_URI` of
`rmw_zenoh`, or its own option) and puts its own settings on top (mode, router). `cromd` and
the ROS 2 nodes therefore share one configuration, and SROS2 enclaves produced with
`zenoh_security_tools` are valid as they are.

`crom security enable` makes it one step:

- it creates, with `openssl`, a certificate authority of the user and a certificate for this
  machine (EC P-256, valid ten years, keys with mode 0600 in a directory with mode 0700, in
  `$CROM_SECURITY_DIR` or `~/.config/crom/security`); existing ones are kept;
- it writes the configurations of the router and of the sessions (`router.json5`,
  `session.json5`), **derived from the ones `rmw_zenoh` installs**: endpoints `tcp/` become
  `tls/` and a TLS block is added. Every edit must be found exactly once; otherwise minimal
  configurations with only what matters are written, with a warning;
- it prints the line the router and the ROS 2 nodes need.

`crom security` (or `status`) says whether it is on, until when the certificates are valid,
whether the nodes of this shell would join, whether `cromd` reaches the router and with which
security, and whether the daemon started before a change (`crom daemon restart` takes it).
`crom security disable` turns it off and keeps the certificates.

**Trust is in the authority, not in the host name** (`verify_name_on_connect: false`): to get
in, a machine needs a certificate signed by the authority, and the same files work whatever
address a machine is reached at. The name inside the certificate is the identity used by the
access rules.

`cromd` (`crom-core/src/security.rs`) takes `ZENOH_SESSION_CONFIG_URI` first, then the
`enabled` marker of `crom security`; `CROM_ZENOH_ROUTER` overrides the file's router. It writes
its network state (whether it reaches the router, where, with what security, and whether that
changed since it started) as a versioned record of the domain (`NetworkStatus`), which `crom
why`, `crom graph`, `crom daemon` and `crom security` read.

**With `crom deploy`.** `security: on` issues, with the user's authority, one certificate per
machine (`machines/<name>.pem` locally). The release carries `security/` with the machine's
certificate and the authority's certificate, **never the authority's key**. On the robot,
`crom security enable` in *member mode* builds the configurations from the robot's own
`rmw_zenoh`, and every process of the release, ROS 2 ones included, gets the variables. The
developer's own computer is not secured by the deploy: `crom security enable` there makes its
certificate of the same authority, and `crom shell <machine>` sets the rest (D-97).

**Why.** A robot system built with CROM contains ROS 2 nodes. A second security system beside
the one of `rmw_zenoh` would mean two configurations to keep consistent, and nodes that one
half of the system cannot see. Using Zenoh's own TLS means one configuration, one authority and
one router for everything.

**Rejected.**
- `crom security init <dir> --machines robot,laptop` with `security: <dir>` in the YAML (the
  first proposal): `enable`/`disable`/`status` with `security: on` is simpler.
- Verifying host names: robots change address and are reached by IP; trust by authority plus
  access rules by certificate name gives the same control without tying certificates to
  addresses.
- Writing cryptography in Rust without dependencies, or adding a TLS stack to the core:
  `openssl` is the tool for keys and signatures, and Zenoh (through `zenoh-c`) is the TLS
  stack (D-89).

**Rules.**
- CROM never keeps a second network configuration: it starts from `rmw_zenoh`'s and edits it.
- The authority's key never leaves the computer that issued it; a release never contains it.
- A security change never takes effect silently: the tools say when a running daemon predates
  it.

**Status.** Implemented and verified against an `rmw_zenohd` router with TLS: a ROS 2 talker
with a certificate is seen, one without is invisible, and another authority or no TLS is left
outside.

### 21.5 Access rules per machine (D-77, D-81, D-105)

With security on, the machines named in `access:` may only do what is listed for them. Any
other machine with a certificate of the authority may do everything.

```yaml
security: on
access:
  laptop:                       # the name in its certificate
    publish: [/goal_pose, /initialpose]
    subscribe: [/odom, /scan, /tf, /map*]
    call: [/navigate_to_pose]   # services and actions, by name
    serve: []
    rewire: [/viewer/*]         # components it may point elsewhere (crom remap)
    modes: [robot]              # machines whose mode it may change (names, or *)
  screen:
    role: viewer                # sees everything, changes nothing
```

- **Identity** is the name in the certificate: the machine name of the system file for those
  deploy installs, the host name for the user's own computer.
- **Where they are checked.** The rules are Zenoh access-control rules, written into the
  router and the nodes of the deployed machine, and applied to every message that comes in or
  goes out there.
- **What exists is always seen.** The graph keys (`@ros2_lv`, `@crom`) are open to every
  member: a node of the laptop that publishes `/cmd_vel` appears in `ros2 topic list` and
  `crom graph`, and `crom why /cmd_vel` on the robot says that the access rules keep its data
  out and which machine is not allowed.
- **Patterns.** A `*` stays within one level of a name; a trailing one also covers the levels
  below.
- **`rewire:`** lists the components a machine may rewire with `crom remap` (D-81); it becomes
  rules on `@crom_rewire/*/*/<node>`. A machine not named may rewire any component. A refused
  request is reported as not answered. Every member answers for its own components.
- **`modes`** lists the machines whose system mode this machine may change (`crom mode
  --machine`, D-105; machine names or `*`); it becomes rules on the `@crom_modes` keys.
- **Roles (D-140).** Instead of lists, a machine may be given a role: `viewer` sees everything
  and changes nothing (it expands to `subscribe: [/*]`, no `publish`, `serve`, `rewire` or
  `modes`, and `call` only for the services that read: `get`, `list` and `describe` of
  parameters, `get_parameter_types`, `get_state`, `get_available_states` and
  `get_available_transitions`, `get_type_description`); `operator`, the default, may do
  everything, which is what a machine with no lists could already do. Explicit lists still
  hold and win over the role (a bounded operator).
- `crom deploy --dry-run` writes the rules (`security/access.json5`) and the same in words
  (`access.txt`), with what each role allows.

Facts about Zenoh access control that shape the generated rules:

- an explicit deny always wins, and a wildcard subject next to named subjects stops matching
  the names. The generator therefore emits `default_permission: deny`, the list for each
  restricted machine, `**` for the other members *by name* (the authority knows them, plus the
  machines of the system file), and the graph keys for everybody;
- `**` does not cover keys that start with `@`, so the daemon keys are named explicitly;
- the key form is `*/<name>/$*dds_$*/*/**`: the type chunk anchors the match, so `/odom` does
  not open `/odom/raw`;
- publishing needs an outgoing `declare_subscriber` permission and calling needs
  `declare_queryable`;
- data between machines goes router to router (a peer does not bridge between peers).

The key patterns live in `crom_core::keys`, with a cross test that ties them to the keys
`crom-zenoh` really produces, and the machine name comes from `crom_core::host` everywhere.

**Why.** Per machine is the granularity a robot operator thinks in ("the laptop may send
goals and look, not drive"). Named restrictions with everything else open keep the default
simple.

**Rejected.** A default of deny for unnamed machines (it would make turning security on break
a working system); rules per user or per process (planned differently, see 21.9).

**Rules.**
- Access key patterns are never written by hand next to the code that produces the keys: both
  come from `crom_core::keys`, and the cross test must pass. A mismatch would deny traffic or,
  worse, produce rules that restrict nothing.
- One name per machine, from `crom_core::host`, in certificates, rules and daemon keys.
- A new operation that one machine can ask of another gets its own entry under `access:` and
  its own key family, and is refused visibly.

**Status.** Implemented and verified against `rmw_zenohd` and real `demo_nodes`, in the CI
(Aud-17).

### 21.6 The TLS name-verification warning (D-77)

Because the name is not checked, every Zenoh session warns `Skipping name verification of TLS
server` on each client connection. The decision is to remove the warning, not the
trust-by-authority, and to let no other problem stay silent.

- `zenoh_link_tls::utils` emits the warning, and it is the only thing that module logs. The
  filter is `warn,zenoh_link_tls::utils=error`, a constant `LOG_FILTER` in `crom-core` and
  `crom-zenoh` (a test keeps them equal).
- `crom deploy` exports it as `RUST_LOG` to every process that brings none; `crom security
  enable` proposes it as optional; `cromd` initialises the log of `zenoh-c` with it when
  `RUST_LOG` is not set (before, it showed no Zenoh warnings or errors at all).
- Verified: `rmw_zenoh` honours `RUST_LOG` (default `warn` in nodes, `info` in the router); a
  `RUST_LOG` Zenoh cannot read falls back to the filter; a router without TLS still gives its
  warning.

**Rules.**
- Never silence a whole logger to hide one expected message: filter the one module.

**Status.** Implemented.

### 21.7 Tests that security requires (D-77)

Any change in this area keeps these passing: a router with mutual TLS that `cromd` with its
certificate gets through and without it does not; an access rule that denies `/cmd_vel` leaves
out that topic and nothing else; `Options::local()` and the `network` lists in both directions,
also with services; rewiring across machines with real TLS and access rules, with two and
three daemons. The measurement bench is hermetic with respect to the machine's security (it
uses its own `CROM_SECURITY_DIR`), and so are the tests of the examples: a test must never
pick up the user's certificates.

**Status.** Implemented. The tests against a secured `rmw_zenohd` and ROS 2 nodes run in the
CI next to the other ROS 2 tests, and `openssl` is installed explicitly; with
`CROM_REQUIRE_OPENSSL` a machine without it fails the TLS tests instead of skipping them
(Aud-17).

### 21.8 Sealed memory, as a pointer (D-113)

The private domain keeps other users out; it does not keep a buggy process of the same user
from opening a segment for writing or truncating it. Sealed memory closes that: a writer
creates its data with `memfd_create` and seals it (`F_SEAL_SHRINK | F_SEAL_GROW |
F_SEAL_FUTURE_WRITE`), and readers reach it through a link to `/proc/<pid>/fd/<n>`, with no
daemon in between and no cost on the data path. It protects fully against a buggy process of
the same user, and against a malicious one as far as the kernel's `ptrace` policy does. It is
on where the kernel supports it (`CROM_SEAL=0` forces files) and a system with `closed: true`
can require it. The design, what is and is not sealed, and its consequences are described
with the store (see D-113).

### 21.9 Supply chain: what runs on the robot is what was built (D-114)

Four questions a critical system must answer, and one self-contained piece for each. None
touches the data path or adds `unsafe`.

**1. What happens if versions are mixed: one written format policy.**

- **Shared memory is single-version.** It is ephemeral and rebuilt on restart. One number,
  `crom_shm::STORE_FORMAT`, summarises the formats of all segments (`crom_shm::formats()`
  lists them). The first process of a domain writes it into the domain (`.format`); a process
  of another format does not join, with one clear error (`DomainError::OtherFormat`) that says
  the whole domain must be one version, if some live process uses the domain; otherwise it
  takes the domain over. `cromd` obeys the same rule (`crom::formats::join`).
- **What is stored on disk is always readable by newer versions:** the black box, seals,
  descriptions, recordings (MCAP) and release files. Each reader accepts every earlier version;
  tests read stored files of every version under `tests/formats/<format>/v<n>`. If that ever
  becomes impossible, the format changes *name*, not version.
- **What crosses between machines stays compatible:** things are only added (as the CRC
  attachment of D-110, which `rmw_zenoh` ignores), and what is not understood is ignored.
- **The C ABI** requires version equality, checked by each binding at load, and every bump is
  recorded.
- Text between processes and machines uses `crom_core::record` with a kind and a version
  (D-118). `docs/formats.md` is the table of all of them and the source of truth for the
  current numbers.

**2. Do these binaries come from this source: reproducible builds.** `tools/reproducible.sh`
and a CI job build `crom`, `cromd` and `libcrom_c` twice, in two directories and as a
different user, with `--remap-path-prefix`, `-ffile-prefix-map` and `SOURCE_DATE_EPOCH` (that
of the last commit), and compare SHA-256; a difference fails CI and says what differs. Builds
are `--locked --offline` with vendored crates, also with the minimum supported Rust.

**3. What is it made of: `crom sbom`.** `crom sbom [<system>] [--machine M] [-o F]` writes an
SPDX 2.3 JSON document: CROM's crates and what they vendor (from `Cargo.lock`) and every
package of the robot's environment (from `pixi.lock`, for the machine's environment and
platform), each with name, version, origin, SHA-256 and licence. The generator is CROM's own
(`crom-cli/src/sbom.rs`), with no new dependency, and its output is deterministic with
`SOURCE_DATE_EPOCH`. `crom deploy` leaves `sbom.spdx.json` in each release and CI publishes
one for CROM with each version.

**4. Is it untouched: signed releases.** Every release has a manifest, `release.manifest`, of
the whole release tree as it is on the robot after building (D-169, 20.13): `install/`,
`src/`, the converted system file, the `crom.*` files, the seal, the units, the scripts, the
security configurations and the SBOM, every file with its mode and SHA-256, links as links,
and the SHA-256 of the lock of its environment. The robot makes it (`crom-verify list`), the
computer checks that what it wrote is in it as it wrote it, and signs it with the key of the
user's authority, the one of `crom
security` (created by the first deploy if there is none). The machine is given the authority's
certificate the first time, at `<root>/trust/ca.pem`, outside the releases; a different
authority later is reported. The robot checks, with its own `openssl` and `sha256sum`:

- **the environment, before it is installed:** the SHA-256 of every package file against the
  lock, which carries them (pixi does not check local packages: 20.12). The environment is
  not in the release manifest, because it is shared between releases;
- **the release, once written,** before it is started: the signature, every entry listed, and
  nothing unlisted (only what a running release writes is not signed: its journal, its logs,
  its marks and `__pycache__`); what differs is named;
- **the release, before any of it runs:** every unit starts the verifier outside the release
  (`<root>/tools/crom-verify`), which checks it whole when `cromd` starts, with the units
  installed, and for each process that nothing in it moved since; then hands over. A release
  edited by hand on the robot does not start with rigor, and says so.

`crom deploy status` reports the fingerprint of the active release and whether its signature
still holds. A system with `closed: true` requires all of it; without rigor a mismatch is
reported and the release runs (§18.0). The format of the manifest is a pure module
(`crom::release`); signing is in the CLI (`security::sign`); what runs on the robot is one
program (`security::verifier`), and the tests execute that same program. A release made before
D-169 keeps its `release.sha256` of the files written by the computer, and is still checked,
said to cover only its configuration.

**Why.** Verification before running (`crom check`, the seal) is worth as much as the
certainty that the verified thing is what runs. The four pieces reuse what existed (the lock
files, the authority, the seal's fingerprint) instead of adding a parallel mechanism.

**Rejected.**
- CycloneDX for the SBOM: SPDX 2.3 JSON was chosen, one standard read by vulnerability tools.
- A separate signing key (`crom sign init`): the existing authority is reused. (Aud-16 reopens
  this: see 21.10.)
- Implementing ECDSA in dependency-free Rust instead of requiring `openssl` on the robot:
  hand-written cryptography is what should least be written by hand.
- Putting the files of the environment in the release manifest: it is shared between
  releases, and the lock already names the SHA-256 of each of its packages; the manifest
  records the SHA-256 of that lock (D-169).

**Rules.**
- A change to a shared-memory layout bumps `STORE_FORMAT` and the table in `docs/formats.md`;
  the test that enumerates the segments fails otherwise.
- A change to an on-disk format keeps readers for every older version and adds a stored sample.
- A change to what crosses machines is additive only.
- Never use `env!("CARGO_MANIFEST_DIR")`, or anything else that embeds a build path or a date,
  in non-test code: it breaks reproducibility.
- Every file of a release is in its manifest, made of the tree itself: a new file needs
  nothing; a file a running release writes in its own directory is added to the unsigned list
  of `crom::release`, or it stops a release with rigor.

**Not covered, and said so.** A binary changed inside an environment already installed: that
needs the kernel (dm-verity, IMA) and is after 1.0. The official SPDX validator has not been
run against the SBOM.

**Status.** Implemented, with those limits.

### 21.10 Planned work for security

- **A-24.** Sharing a domain between several users through a declared Unix group.
  **Status.** Open.
- **After 1.0: certificates and the authority (Aud-16).** Rotation and revocation of
  certificates (today a certificate lasts ten years and cannot be revoked short of a new
  authority); a TLS authority separate from the one that signs releases (today they are the
  same key, so whoever can admit a machine can also sign what it runs); and a protected
  authority key (today a file with mode 0600). Left out of 1.0; the threat model says it as
  "not yet".
- **After 1.0: one user per process.** `User=` or `DynamicUser=` in the units `crom deploy`
  writes, with group-readable segments, which isolates also from a malicious process of what
  is today the same user; descriptors passed with `SO_PEERCRED` and `SCM_RIGHTS` (level 3 of
  D-44); and kernel protection of the installed environment. **Status.** After 1.0.

Done from this list: one wording for the default (Aud-14, 21.1); the threat model (Aud-15,
`docs/threat-model.md`: two pages with the assets, the attackers, what each level stops and
what it does not, linked from the index); secured tests in the CI (Aud-17, 21.7); the
dependency audit (Aud-18, 17.5); roles and the record of who did what (Aud-36, 21.11).

### 21.11 Who may do what, and who did what (D-140, Aud-36)

**What.** Before a remote console or an assistant can change a robot, two things: roles
instead of lists, covering everything that changes a running system; and a record of who
changed it. The operations that change a system are: rewiring (`crom remap`, `remote`),
transitions of the life cycle, parameters, modes, restarts, the clock (`pin`, `unpin`,
`restart`), faults on purpose, the black box (`on`, `off`, `mark`) and the seal. Deploying
goes through ssh: whoever has the key of the robot may (outside CROM, and said so).

**How: roles (authorisation).** Per machine in `access:` (21.5): `viewer` or `operator`. They
are applied where access is already applied, in the access control of Zenoh: no new path.
There is no `deployer` role: deploying is ssh.

**How: the record (audit).** Always on, and light. Every request that changes the system,
made or refused, leaves an entry **where it is made** (the component or the daemon that makes
it) and where it was asked: the time (of the wall clock and of the domain), the operation,
its target, its arguments in short, the result, and **who**: locally, the process that asked
(pid and program, which the claim of the mailbox and of the control page already keep); from
another machine, the name its daemon gives (with security on, Zenoh already lets through
only what its certificate allows; the name itself is what the asker says, and it is
documented so); and, when given, **on behalf of whom**: `CROM_ACTOR` or
`crom::audit::set_actor("crom-manager:alice")`, what a console or an assistant sets for the
person behind it, which travels with the request; the command line names it too where it says
who (`crom::audit::operator()`: the cause of `crom mode set`, `crom blackbox mark`, who made a
release), or `user@machine` without one. A parameter set or a transition asked with
`ros2 param set` or `ros2 lifecycle set` from another machine is written by the component
that made it, as asked through `cromd`. A rewiring asked by another machine is written there
as "another machine, through Zenoh" (the protocol of `remap` does not carry who asks and was
not changed): the record of the machine that asked says who.

- **Where.** A ring of fixed size in the memory of the domain (`audit`, 256 KiB, the same
  mechanism as the ring of the black box, `BoxRing::open_named`): it never allocates or
  blocks, and never touches the data path. `cromd` keeps it on disk as it comes (`Keeper`,
  asleep on the futex of the ring, woken by each entry), in pieces like the black box's, in
  `$XDG_STATE_HOME/crom/audit/<domain>` (or inside the domain when the domain is in a
  directory of its own, so that tests leave nothing in the home directory), so it outlives a
  restart of the machine. Reading joins disk and ring without repeating.
- **Reading.** `crom audit [--since 10m] [--json]`, and `--machine M` through the daemons
  (a request `audit`, read only). The answer has its shape (`AuditAnswer` in `@crom/types`)
  and is also `system_view("audit")` (19.15). Reading is looking: a `viewer` may.
- A refusal by access was already said "not answered" to whoever asked; it is also in its
  record.

**Why.** Operating robots asks who changed what, and an operator's console must not be the
place where rights are enforced (18.13). Two roles are the simple default; lists stay for
whoever needs them.

**Rejected.** A third role between them (an operator without restarts, the clock or faults):
lists already give it. A record off unless asked, like the black box: it is small, and it is
what operating robots needs.

**Rules.**
- A new operation that changes a running system writes its entry where it is asked and where
  it is made, and is covered by the roles.
- Writing an entry never allocates in the component.

**Status.** Implemented (tests: a `viewer` cannot set parameters, transitions or modes nor
rewire, with the generated rules and, with security on the test bench, the real refusal; the
entry of each operation with who, locally, remotely and with an actor; the ring wraps;
nothing allocates in the component). On-disk format 1 in `docs/formats.md`.

## 22. Safety and critical systems

This chapter describes what CROM offers to a system whose failure matters: the principles that
the whole code base follows, the list of gaps that a critical-systems engineer would find in a
robotics middleware and where each one ended, and the mechanisms that closed them (system
modes, supervised restart, end-to-end integrity, the black box, fault injection). Two words
are kept apart throughout the project: *safety* (the system does not cause harm when
something fails) is the subject of this chapter; *security* (protection against a deliberate
attacker) is covered by D-44, D-77 and D-113.

Two rules of the project shape every mechanism below and are repeated because a change must
respect them:

- **Simple by default, demanding when declared.** Nothing in this chapter exists for a system
  that does not ask for it. Without a `modes:`, `restart:`, `integrity:`, `blackbox:` or
  `faults:` declaration, a CROM component behaves as a beginner expects, and pays nothing.
- **Lightweight.** CROM's own machinery never takes processor or network from the robot's
  algorithms: it sleeps until something happens, it does not poll, and its cost is measured
  with `crom_bench_wcet` before a mechanism is accepted.

### 22.1 Safety and robustness principles

These principles apply to the whole code base. Each one says what is promised and, where the
promise is not yet met, what remains.

**`unsafe` is confined.** Rust code that the compiler cannot check (`unsafe`) lives only in
three places: the crate `crom-shm` (shared memory), the crate `crom-sys` (the C interface)
and the `session` module of `crom-zenoh` (the calls into `libzenohc`). Every other crate
carries `#![forbid(unsafe_code)]`. Each of the three places has a counted budget that only
goes down, and system calls go through CROM's own `sys.rs` (see D-89). A mechanism that would
need new `unsafe` is first designed without it; this is why CRC-32C is computed in software
(D-110) and why the count of refused messages has no C function of its own.

**The lock-free structures are verified, not only tested.** The shared-memory protocols
(slots, the request word of D-108, the black box ring of D-109) are pure modules over atomic
words, written so that they compile under `loom`, a model checker that explores thread
interleavings, and run under Miri, the Rust interpreter that detects undefined behaviour
(every week in the CI, and by hand). The original principle also named Kani (bounded model
checking); it was removed (Aud-20): it proves sequential code, not interleavings, and the
sequential parts that matter are covered by a model against a reference, `proptest` and
fuzzing.

**Parsers are fuzzed.** The principle asks for fuzzing of every parser that reads data from
outside the process: CDR (the ROS 2 wire encoding), `.msg` definitions and the YAML system
file: with `proptest` on every push and `cargo fuzz` every week (Aud-19, 7.13).

**The way to a qualified compiler stays open.** Ferrocene is a qualified Rust compiler for
ISO 26262 and IEC 61508, and it accepts stable Rust. The core is stable Rust with no nightly
features, and its minimum version (1.75) is built in the CI. No subset is promised (Aud-22):
the core uses `std` and depends on Zenoh, and qualification looks at much more than the
compiler.

**A written policy for panics.** A panic in Rust unwinds the thread that raised it; in a
process with several cycles this leaves the rest running without one of its parts. The
principle is that the core does not panic on any input: errors are returned. The policy is
written and enforced by lints in every published crate (Aud-13, 16.17); neither a panic nor a
C++, Python or Ada exception crosses the C interface.

**Fault containment.** A reader maps a writer's memory read-only (D-3) and, on Linux 5.1 or
later, the writer seals it so that no other process of the same user can write it (D-113).
Components are split into processes by criticality, and resource limits are those of the
operating system (cgroups through the systemd units that `crom deploy` writes).

**End-to-end protection.** Every sample carries a sequence number and a time stamp, always.
Freshness (`max_age`, D-82) is a contract that the reader declares. A checksum that detects
corruption and messages of another topic is optional per topic (D-110).

**A declared safe state.** A system says what it does when a part fails, in its system file,
and `crom check` verifies the declaration before anything runs (D-105).

**Observation without disturbance.** The tools (`crom ps`, `crom top`, `crom why`,
`crom trace`) read shared memory as one more reader and never touch the real-time path
(D-41). Trace points are always compiled in and cost nothing when nobody reads them.

**Logging that is safe in real time.** A component's logger does not block the step; its
output reaches the console in ROS 2 format and `/rosout`.

**Bounded time on the data path.** In steady state `get`, `set`, `updated` and the start of a
cycle allocate no memory and make no system calls, which is checked in CI by counting
allocations and by a seccomp filter that counts system calls (D-47). Every mechanism of this
chapter that runs inside a step is added to those tests.

**Rules.**
- New `unsafe` outside the three places is not accepted; inside them it needs the budget to
  be respected or an explicit, written exception.
- A new lock-free protocol is a pure module with a `loom` model, and the model must fail when
  the protocol is deliberately broken (a mutation).
- Anything that runs inside a step must pass the no-allocation and no-system-call tests.
- A principle that is not met is either scheduled or removed from this list with its reason;
  the list must not promise what the code does not do.

**Status.** Implemented.

### 22.2 The gaps a critical-systems engineer would find (C-1 to C-12)

A review of the design against what standards for critical systems ask (IEC 61508, ISO 26262,
AUTOSAR E2E, ARINC 653) produced twelve gaps. Two were brought forward because the execution
model depends on them (C-3 and C-4); the rest form the phase "readiness for critical systems"
(F8), which is part of 1.0. The rule of that phase is that each gap ends resolved or discarded
with its reason; none is left silent.

| Id | Gap | Where it ended |
|---|---|---|
| C-1 | Certification evidence: traceability requirement ↔ test ↔ code, hazard analysis of the middleware itself (FMEA/STPA), a safety manual with assumptions of use, MC/DC coverage | Implemented, after the interface freeze: D-137 (22.14) |
| C-2 | Qualification of the tools (`crom generate`, `crom check`) or independent verification of their output | Implemented: D-138 (22.15) |
| C-3 | Bounded, measured time of the primitives: no allocation and no system call on the data path, checked in CI | Implemented: D-47 |
| C-4 | Static configuration: everything created at start-up, nothing connects afterwards, a fingerprint of what runs | Implemented: D-48 |
| C-5 | Redundancy: voting, hot standby, supervised restart | Voting and standby discarded for 1.0 with the design kept (D-111); supervised restart implemented (D-112) |
| C-6 | End-to-end integrity also inside the machine (counter, CRC, deadline) | Implemented, stage 1: D-110 |
| C-7 | Fault injection for the integrator | Implemented on the local machine: D-106 |
| C-8 | Black box: a recorder of bounded cost that survives a crash | Implemented, stage 1; stage 2 planned for 1.0: D-109 |
| C-9 | Time partitioning: processor budgets enforced, not only monitored | Postponed after 1.0 with the design kept: D-103 |
| C-10 | Certifiable operating systems (QNX, VxWorks) and partitioning hypervisors | After 1.0 |
| C-11 | System modes (nominal, degraded, safe stop) with coherent, verified changes | Implemented on one machine: D-105, extended by D-121 |
| C-12 | Supply chain: reproducible builds, SBOM, signed releases and configuration, a stability policy for formats | Implemented: D-114 |

Three mechanisms that were not in the list came out of this work and are described elsewhere:
the watchdog for a step that never ends (D-104), requests that time out being either
withdrawn or known to be in progress (D-108), and sealed memory (D-113).

**Why.** The list exists so that the claim "prepared for critical systems" can be checked
item by item. A middleware that only offers fast communication leaves each integrator to
build modes, recording and fault tests by hand, and what is built by hand in each
application cannot be verified by a tool.

**Rules.**
- A gap is closed by one mechanism in the core, declared in the system file and verified by
  `crom check`; never by code in each language binding.
- When a gap is discarded, its design stays written, and a contributor who wants the feature
  starts from that design and reopens the decision instead of inventing another.

**Status.** Implemented (C-9 and C-10 after 1.0; the voting and standby part of C-5
discarded; stage 2 of C-8 planned).

### 22.3 System modes (D-105)

Each component can react on its own to its own problems (a missed deadline, a stale input, a
stuck step). Nothing in those reactions decides what the *whole system* does when a part is
missing: a robot without its camera may continue slowly on its lidar; without the lidar it
must stop. Logic of that kind written by hand and scattered over components cannot be
verified. D-105 makes it a declaration.

**What a mode is.** For each component that the mode names, a mode says its lifecycle state
(active or inactive) and, optionally, values for its parameters. Nothing else. Behaviour stays
in components: "degraded" is a lower `max_speed` parameter, and the safe stop is an ordinary
component that publishes zero velocity. Components that no mode names are not touched.

**Declaration.** Modes are written in the system file (`crom.system.yaml`), in order from the
most capable to the safest. That order has meaning: automatic rules and fallbacks only go
downwards.

```yaml
modes:
  nominal:
    active: [/lidar, /camera, /pilot]
    parameters:
      /pilot:
        max_speed: 1.0
    fallback: degraded      # where a failed change to nominal goes (safe if omitted; D-121)
  degraded:
    active: [/lidar, /pilot]
    parameters:
      /pilot:
        max_speed: 0.3
  safe_stop:
    active: [/stopper]
  initial: nominal          # the first mode if omitted
  safe: safe_stop           # the last mode if omitted: where any failure ends
  within: 500ms             # how long a change may take
  settle: 300ms             # after a change the rules wait this long (0 if omitted; D-121)
  when:                     # automatic rules, only towards safer modes
    lost /camera: degraded
    stale /scan 300ms: safe_stop
```

The reader of the system file does not accept inline maps, so parameters and rules are
written in block form as above.

**How a change happens.** A change is requested with `crom mode set <mode>`, by a rule or
through the API. The daemon `cromd` then:

1. computes which components stop being active, which become active and which parameters
   change;
2. deactivates first those that leave, so that what they publish stops before anything else
   moves;
3. sets the parameters, with the same checks as any parameter change (type, range,
   existence; the component judges them);
4. activates those that enter, in chain order: a writer before its readers.

Each step uses what remains of `within`. If anything fails (a transition refused, a parameter
refused, the deadline), the system goes to the fallback of the requested mode and from there
down to `safe`, and says why. If the change to `safe` itself fails, it is reported as fatal
and each component stays where it could get. The change is whole: `crom mode` always shows
the requested mode, the reached mode and what is missing. There is never a half-applied mode
that nobody reports. When a deadline expires, D-108 guarantees that each pending transition
is either withdrawn (it will never be done) or known to be in progress (the change to `safe`
waits for it), so nothing arrives late and undoes the safe mode.

**Automatic rules.** Two conditions are observable without the component doing anything:

- `lost <component>`: its process died (lifelines, D-47), a fault left it unconfigured or
  finalized, a reaction deactivated it, or its step is stuck (D-104);
- `stale <topic> <duration>`: `cromd`'s reader of that topic has seen no fresh data for that
  long. It is a timed wait per watched topic, not a poll, and only for a rule that can change
  something now (D-168): already in its mode or a safer one, or settling, it wakes nothing.

A rule whose input cannot be read (the board of status pages, the age of a topic) is
**unknown**, for that rule only: the others are still looked at. `on_unknown` in the table
says what it does: `keep` (the default) keeps the mode and says it (the log of the daemon, and
`unknown` lines in the status that `crom mode` shows), `act` acts as if the condition held
(D-168). An age that cannot be measured is unknown, never zero.

A rule can only lead to a mode safer than the current one. A failure never moves the system
up, so it cannot oscillate. Going back up is explicit: `crom mode set nominal` or the API.

**Who does it.** `cromd`, on each machine, for the components of its machine. It already sees
their status pages, it requests transitions with the same core function as
`crom lifecycle set` (`crom_shm::request`) and sets parameters with the same call as
`crom param set` (module `crom::manage`), and it is on no real-time path. The work runs in a
dedicated thread (`cromd-modes`), not in the daemon's main loop, because a change may last
`within`. The thread sleeps on a condition and wakes on a request, on the daemon's bell when
a process dies or a status page changes, or on the timeout of a `stale` rule. Its start is a
handshake (its component made, D-168): a failure is said and tried again every second, and a
thread that ends without being asked is said and started again.

The table of modes lives in the core (`crom::modes::Table`). The command-line tool is the
only reader of the system YAML: `crom mode load <file>` runs the checks and writes the table
into the domain (file `.modes`); `crom deploy` ships it in the release as `crom.modes` and
`cromd --modes <file>` loads it at start. `cromd` owns a hidden component,
`/_crom_<machine>`, to issue parameter requests and to publish the mode; names that start
with `_` are hidden in `crom ps` and `ros2 node list`, as hidden nodes are in ROS 2.

**Verified before running.** `crom check` verifies, without executing anything: every named
component exists; every parameter is declared and its value is valid; in every mode, each
input that has a freshness contract or belongs to a chain, of a component active in that
mode, has a writer active in that mode ("in degraded, /pilot reads /scan_filtered and nobody
writes it"); every rule names something that exists and goes to a safer mode; `safe` does not
depend on any rule to be reached; and chains and schedulability (D-99) hold in each mode.

**How components and ROS 2 nodes see it.** The current mode is published on `/crom/mode`
(`std_msgs/msg/String`, latched, that is `transient_local`). The gateway carries it to ROS 2
like any other topic, so a ROS 2 node reads the mode with an ordinary subscription. `crom ps`
shows the mode at the top. Every change is recorded with its instant (domain time and wall
time), origin and destination, cause (who asked, or which rule with its condition, or the
failure of a previous change) and result (reached and how long it took, or what failed and
where each component ended): in the domain file `.modes.log` (the last 1000 events), in the
log of `cromd` and in the trace (topic `/crom/modes`). `crom mode log` shows the last 20,
`--all` everything, `-f` follows.

**Commands.** `crom mode` (state), `crom mode set <mode> [--because <text>]`,
`crom mode log`, `crom mode load <file>`, `crom mode clear`, all with `--json` where they
query. `crom mode set` writes the request into the domain with a growing number, rings the
bell and waits for the result of that number (up to `within` plus 2 s).

**Another machine's modes.** `crom mode --machine M` asks the local `cromd`, which asks the
daemon of machine M through a key addressed to that machine
(`@crom_modes/<domain>/<session>/<machine>/look|set`). The key is per machine because a
wildcard query does not reach the queryables of other peers. Seeing the modes is open to
every member of a secured network; changing them needs `access.<m>.modes` in the system
file.

**The API.** A component manages modes from code in Rust, C, C++, Python and Ada through the
same core object (`crom::modes::Modes`; C++ `crom::Modes`, Python `crom.modes`, Ada
`Crom.Modes`, eight functions in the C interface with the error code `CROM_ERR_MODE`):

- `component.modes()` (or `on(machine)` for another machine) gives `names()`, `current()`
  (the reached mode), `status()` (requested, reached, phase, cause, what is missing) and
  `history(n)`;
- `set(mode)` does not wait. It returns a request with its number; `request.outcome()` is
  empty while the change is under way, then reached or not reached; `request.wait(timeout)`
  is for callers outside a step;
- inside a step, `set` only leaves the intention and the core sends it between cycles, as it
  does with a publication: a step makes no system calls and waits for nobody;
- a request from a component may go up or down, which a rule cannot. An application that
  manages modes itself may declare no rules at all.

**Why.** Three choices define the design. Parameters belong to a mode because without them a
degraded mode could only switch parts off, not make them go slower. Return upwards is only on
request because an automatic `recover` rule adds a way to oscillate for little gain; it was
sketched and left out. And `cromd` executes the change because it is the one process that
already watches every component of the machine and is not real-time.

**Rejected.** A mode that carries behaviour (code that runs on entering a mode): behaviour
belongs to components, and a mode that is only state and parameters can be verified
statically. Automatic `recover` rules in 1.0. A new language API only to learn the mode: a
topic is enough. Running mode changes in the daemon's main loop: it would stall for `within`.
A service for ROS 2 nodes to change the mode (`/crom/set_mode` with types in a new interface
package): it would add a package that ROS 2 users must install; postponed after 1.0, and
until then ROS 2 nodes read `/crom/mode` and changes come from a CROM component or from
`crom mode`.

**Rules.**
- A mode is lifecycle state plus parameter values. Do not add behaviour to modes.
- The order of the list is the order from capable to safe; rules and fallbacks only go down.
- The order of a change is: deactivate what leaves, set parameters, activate what enters in
  chain order.
- A failure always ends in a declared, reported place. No silent partial state.
- No cost while no mode changes, and no polling.
- `cromd` never parses the system YAML; mode work never runs in the daemon's main loop nor
  on a real-time path; a step never blocks on a mode request.
- With modes declared, `crom deploy` has no `--no-check`.

**Status.** Partly implemented: complete on one machine, including the management of another
machine's modes. Missing, after 1.0: one mode change coordinated across several machines (the
design is kept: each request carries a growing epoch, every daemon applies the highest epoch
and, on a tie, the safer mode, publishes what it reached and requests `safe` with a new epoch
if it fails; until then `crom check` gives an error when modes name components on several
machines), automatic `recover` rules, and a service for ROS 2 nodes to change the mode.
The modes are executed by `cromd`, so a cycle detects that the daemon is absent and has a
declared reaction (`on_daemon_lost`), a change of mode asked without a daemon fails at once,
and systemd restarts a hung daemon (Aud-9, 19.1); a rule never takes the system to a mode less
safe than the current one while it runs, which a test of the gateway checks.

### 22.4 Modes for an adaptation manager (D-121)

An adaptation manager is an application that decides at run time which configuration the
robot should be in. D-105 describes states; a manager drives the passage from one to another.
D-121 adds five things it needs, without changing D-105: a system that does not use them sees
no difference. The cost at run time is one atomic load per cycle.

**Where a failed change goes: `fallback:`.** Each mode may declare `fallback: <mode>`; the
default is `safe`. If the change to mode M fails, `cromd` goes to the fallback of M, then to
that mode's fallback, and so on; the chain ends in `safe`, and if `safe` fails the result is
fatal as before. A fallback must be a safer mode (lower in the list), which makes every chain
acyclic and ending in `safe` by construction, with no separate cycle check.

**Withdrawn or in progress, in `Outcome`.** D-108 distinguishes in the core a request that
was withdrawn (it will never be done) from one already taken (it is being done). That
distinction now reaches the caller: `Outcome::NotReached` says in which mode the system ended
and how, with `How::{Failed, Withdrawn, InProgress, Superseded}` (`CROM_MODE_HOW_*` in C), in
every language and in `status()`. A manager that rolls back after an expired deadline is
guaranteed to end in the mode it asked for.

**Code learns that the mode changed: `mode_changed`.** `cromd` raises a mode epoch (an atomic
word in a domain page) each time it reaches a mode different from the last one announced.
Each cycle reads it at its start with one load. `ctx.mode_changed()` in Rust,
`cycle.mode_changed()` in C++ and Python, `Mode_Changed (C)` in Ada and
`crom_tick_t.mode_changed` in C are true in the first cycle after another mode is reached,
and never after a failed change that returns to the same mode. A cycle that was withheld
leaves the flag for the next cycle that runs a step. Outside a cycle,
`component.mode_epoch()` gives the number. The mechanism is the same as `time_reset` (D-101).

**Grace after a change.** A change leaves a gap in which data is legitimately old. When the
mode epoch changes, each cycle resets its `on_stale` counters. In the table, `settle:
<duration>` (default 0) is a time after reaching a mode during which `cromd` evaluates no
`when:` rule, `lost` included; topics under a `stale` rule are watched from the end of that
time. `crom mode` shows the remaining grace time.

**The reason for a change.** `set(mode, reason)` takes an optional short text (Rust
`set_because`, a `reason` argument in `crom_modes_set`, `crom mode set --because`). It
travels with the requester into the cause, `crom mode log`, the history and the trace, with
no format change. The limit is 256 bytes; a longer reason makes the request fail.

**Why.** A manager must know exactly where the system is after a failed change before it
decides the next one, and it must not be fooled by the transient that its own change
produced.

**Rejected.** For now, waiting for a real case: remapping and ordering inside a mode, a
standby (reserve) lifecycle state, and modes along several independent dimensions (the last
one after 1.0). Activating one member of a group separately was also asked and refused: a
group (D-68) is all or nothing by design, and choosing among alternatives inside it is a
matter for the application.

**Rules.**
- A fallback is always a safer mode.
- `mode_changed` is never raised by a failed change that returns to the same mode.
- The mode table is versioned (version 2 adds `fallback` and `settle`; version 1 is still
  read), under the format policy of D-114.

**Status.** Implemented.

### 22.5 Requests that time out and steps that never end (D-108, D-104)

Two mechanisms support the modes and are described with the execution model. D-108: a
lifecycle transition requested from outside that times out is either withdrawn, with the
certainty that it will never be performed, or reported as in progress; a new request is never
posted over one in progress. D-104: one watchdog thread per process notices a step that has
lasted longer than `max(10 × deadline, 1 s)` or the declared `on_stuck` threshold, reports it,
and with `Stuck::Exit` ends the process with exit code 70 so that its supervisor restarts it.
For the modes, a stuck step counts as `lost`.

### 22.6 Supervised restart (D-112)

A component that goes into fault through a reaction stays unconfigured, and one that a
reaction deactivates stays inactive: nothing brings it back. A process that dies is restarted
by systemd, but without limit, so a component that crashes in a loop restarts for ever and
nobody notices. D-112 restores what falls a bounded number of times within a window, reports
it, and declares the component lost when it cannot be restored, so that the modes react.

**Declaration.** In the system file, off unless declared:

```yaml
restart:
  /pilot:            # up to 3 restarts in 60 s; the fourth failure: lost
    max: 3
    within: 60s
  /camera:
    max: 5
    within: 300s
    grace: 10s
```

`max` goes from 1 to 100; `within` and `grace` from 1 s to 1 h. `grace` (default 5 s) is how
long a component whose process died may take to come back. `crom check` verifies the values
and that the components exist, and warns when a supervised component is in no known process
unit, because then the restart of its process cannot be limited.

**What falling means.** A component that is not active *with a cause* in its status page: a
reaction writes the cause (`deactivated: ...`, `fault: ...`) and it is cleared when the
component is active again. Without a cause it is not a fall: somebody took it there on
purpose (`crom lifecycle set`, a mode change) and it is left alone. A dead process (its
lifeline, D-47) is also a fall.

**Who restores what.** There are two levels under one declaration.

- The lifecycle is restored by `cromd`, in a thread of its own (`cromd-restart`) that the
  daemon's news wake (a dead process, a status page that changes); it does not poll. It takes
  the component to where it should be with the same transitions as the modes
  (`unconfigured → inactive → active`): active if the current mode wants it active or if
  there are no modes.
- The process is restored by systemd. `crom deploy` writes `StartLimitBurst` and
  `StartLimitIntervalSec`, derived from `max` and `within`, into the unit of the process that
  holds the component (the strictest values when several supervised components share the
  process), next to the existing `Restart=on-failure`. When the process is back, `cromd`
  takes the component where it should be. `cromd` does not launch processes: without systemd,
  a dead process does not come back and is lost after `grace`.

**Lost.** After `max` falls within `within`, or `grace` without coming back, or a restoring
transition that fails, the component is lost. This is reported as an error (an incident in
the black box) and no more attempts are made until somebody raises it by hand
(`crom lifecycle set`) or `cromd` restarts. The `lost` rule of the modes waits while a
supervised component is being restored, because otherwise a fault repaired in milliseconds
would take the system to `safe`; it fires as soon as the component is lost. An unsupervised
component is `lost` at once, as before.

**Visibility and commands.** Every restoration and every loss goes to the black box, to the
log of `cromd` and to `crom ps` (the count of restarts within the window, or `lost`), with
what caused the fall. The table reaches the daemon like the other declarations: `crom.restart`
in the release and `cromd --restart FILE`; on a development machine `crom restart load <file>`
and `crom restart clear`.

**Why.** Restart is the one redundancy pattern that every robot needs, and it reuses what
exists: the transitions of the modes and the service manager of the operating system.

**Rejected.** `cromd` launching processes: it would duplicate systemd and make the daemon a
process supervisor with the privileges that implies.

**Rules.**
- What has not started yet has not fallen. `cromd` starts before the processes; supervision of
  a component begins the first time it is seen alive.
- A new process is recognised by its PID, not by having observed the gap.
- A stuck step is not a fall that a transition can repair: it is left to the process
  (`on_stuck` with `Exit`, and systemd), and the `lost` rule fires immediately.
- The policy is pure code in the core (`crom/src/supervise.rs`); the daemon only applies it;
  `crom deploy` only writes the unit; the modes only ask whether a component is lost.

**Status.** Implemented.

### 22.7 Redundancy: voting replicas and hot standby (D-111)

Standards for critical systems name three patterns to keep working despite a failed part:
voting among replicas (k of n, for a part that gives a wrong value without dying), hot standby
(a second warm copy that takes over in bounded time, for a part that goes silent) and
supervised restart. Only the third is in CROM (D-112). The design of the other two is kept
and summarised here so that it is the starting point if the decision is reopened.

**The kept design.** Replicas would be ordinary components writing the same topic with the
same type, declared per topic in a `redundancy:` section with `replicas:`, `policy: vote` or
`standby`, `agree:` and `within:`. Reader code would not change. The choice would be made in
each reader, in the core, when the cycle takes its snapshot, with no separate voter process:
no extra hop, no extra process that can fail, and the reader already knows each writer
separately (D-38). With `standby` the reader takes the first replica in the list that is alive
and fresh, switches in the same snapshot when it dies or goes silent, and never switches back
by itself. With `vote`, a round gathers the new sample of each live replica; if at least
`agree` of them have the same encoded bytes, excluding the header time stamps, the reader
receives that sample, and otherwise nothing arrives, exactly as with a damaged message in
D-110. `crom check` would require replicas in different processes, the same type, a valid
`agree`, and that no mode leaves fewer active replicas than `agree`. Two new mode rules
(`outvoted`, `switched`) would feed D-105. Replicated services and actions were out of scope
even in the proposal.

**Why it is out.** Voting and hot standby were judged not useful enough for a robotics
middleware to justify their weight in 1.0: robots rarely run three copies of a controller,
and when a part fails the useful answers are to restart it (D-112) and to move the system to
a safer mode (D-105).

**Rules.**
- Do not implement replicas or voting without reopening the decision.
- If it is reopened: the choice is made in the reader in the core, not in a separate voter;
  it is declared per topic and costs nothing when not declared; a vote that fails delivers
  nothing and lets freshness and the modes react.

**Status.** Discarded for 1.0 (judged not useful for a robotics middleware; the design is
kept for later). Its restart part is D-112.

### 22.8 End-to-end integrity (D-110)

A reader knows whether a sample is fresh (`max_age`) and its sequence number, but not whether
its bytes are those the writer wrote. A buffer overwritten by a faulty process, a flipped bit
in memory or a fault in the gateway between machines would pass as good. Standards (AUTOSAR
E2E, the black channel of IEC 61508) ask that the receiver itself detect corruption,
repetition, loss, reordering, delay and masquerade (a message of another topic or writer).
CROM already covered four of them: delay by freshness, loss and reordering by the per-writer
sequence number, repetition by a number equal to the last one seen. D-110 adds the two
missing ones with one mechanism: a checksum over what matters, with the identity of the topic
inside it. The three parts are therefore a counter, a CRC and a deadline.

**Declaration.** Per topic, off by default. In the system file:

```yaml
integrity: [/cmd_vel, /scan]    # full names, no patterns
```

or in code when connecting: `Options::integrity()` in Rust, `.with_integrity()` in C++,
`crom.Options(integrity=True)` in Python, the field `crom_options_t.integrity` in C, and its
equivalent in Ada. The set of checked topics is the union of what code asks, what the domain
declares and what the seal of a closed system (D-48) carries; each source can only add.
Every writer and every reader of a declared topic uses it.

**The writer.** It computes a CRC-32C and stores it in the buffer header. The CRC covers
`topic_id ‖ seq ‖ stamp ‖ len ‖ bytes`, where `topic_id` is a hash of the topic name and the
type hash. The time stamp is covered because freshness relies on it. The machine-local
monotonic write instant is not covered, because it has no meaning on another machine. The
computation happens in memory before publishing, with no system calls and no allocation.

**What the reader refuses.** When a cycle takes its snapshot, the core checks every sample
and every history record of a declared topic. It refuses a sample that is damaged, that
belongs to another topic, that carries no check, or whose sequence number goes back below the
last good one without a change of writer. A refused sample does not arrive: it is not pinned,
not decoded, not delivered. It is counted once per sequence number
(`In::refused()` and its `DynIn` and `BytesIn` equivalents) and it refreshes nothing, so
the reader's freshness reaction (`on_stale`) and the `stale` rule of the modes act by
themselves if the problem persists. The refusal is reported outside the step, at most every
10 s, and goes to the black box as an error.

**The gateway works by segments.** Between machines the check is per hop, not one CRC from
the original writer to the final reader. The reason is that the receiving gateway rewrites
time stamps to bring them to the local timeline (D-28), so the writer's CRC cannot survive
the crossing. The sending side checks the local sample, does not forward one that fails, and
adds a CRC for the network; the receiving side checks that CRC before touching anything and
publishes locally with a new check. The only window not covered is the few microseconds in
which the message is in `cromd`'s memory. On the wire the CRC is five extra bytes after the
`rmw_zenoh` attachment (a marker byte and the CRC); `rmw_zenoh` accepts the longer attachment,
so ROS 2 nodes keep receiving these topics.

**In the system description.** `crom check` gives an error if a writer of a declared topic is
a ROS 2 node, because it cannot add the check, or if a reader asks for integrity in code and
a writer does not; and a warning if the topic comes from outside or nobody uses it. The seal
carries `integrity:` under its fingerprint; the release carries `crom.integrity`
(`cromd --integrity FILE`). `--crom-describe` reports `integrity: true` per port.
`crom topic info` marks the checked ports and how many messages each reader refused (also in
`--json`), and `crom why` explains a refusal.

**Cost.** The CRC is computed in software (slicing-by-8 with constant tables, no `unsafe`) at
about 2 to 3 GB/s. Measured medians: for a 64-byte message `set` goes from 0.2 to 1.3 µs and
`get` from 0.1 to 0.4 µs; for a 230 KB image `set` goes from 4 to 125 µs and `get` from 4 to
89 µs. The cost is negligible for commands and significant for images, which is why the check
is chosen per topic.

**It is not a signature (Aud-12).** A CRC-32C detects accidental corruption and messages
that are in the wrong place. It is not a cryptographic signature: it gives no protection
against somebody who alters a message on purpose and recomputes the CRC. Protection against
deliberate writes is another mechanism (sealed memory, D-113; TLS between machines, D-77).
The first implementation used the words "sign" and "signed"; the mechanism is now called by
its name everywhere (Aud-12): `Verdict::Unchecked` and `Refusal::Unchecked`,
`Check::with_crc`, the table `integrity::Checked`, "it carries no check" in messages,
`crom topic info` marks the ports "checked", the rows of `crom_bench_wcet` are "checked", the
example is `checked_talker` (with `guarded_listener`), and the documentation speaks of checked
messages. New code and text must not describe integrity as signing; "signed" stays reserved
for releases and certificates (D-114).

**Why.** The mechanism is in the core and optional per topic because the six failure modes
must be detected by the receiver, for every language at once, and because its cost depends on
the size of the message.

**Rejected.** Always on: the cost on large messages, and nothing strict unless declared. A
new `on_corrupt` reaction: a damaged message is a message that did not arrive, and the
existing contracts already react to that. The processor's CRC instruction (SSE4.2, ARMv8),
about ten times faster, from the start: it needs `unsafe` intrinsics and a bigger budget, so
software came first and was measured. A separate Zenoh key for the CRC: not needed, since
the attachment can carry it. One CRC end to end across machines: impossible with rewritten
stamps.

**Rules.**
- A sample that fails the check is never delivered or decoded, and never refreshes freshness.
- The check stays free of system calls and allocations in the step.
- A corruption injected with `crom fault <topic> corrupt` on a declared topic is applied
  after the CRC is computed and must always end refused.
- The gateway never forwards a sample that fails locally and never publishes one that fails
  on arrival.
- No new C function for the refused count: the core reports it in every language.
- The buffer header and the history record are versioned formats (D-114).

**Status.** Partly implemented: stage 1 is complete for topics. Stage 2, not yet scheduled
in detail: the estimated cost per cycle in `crom check`, the processor's CRC instruction, and
checking services and actions.

### 22.9 The black box (D-109)

After an incident (the robot stopped, a process died, the machine rebooted) one needs to know
what happened in the seconds before, and without a recorder almost everything is gone: each
component's trace lives in shared memory and goes with its process, the history of modes and
the daemon's log do not survive a reboot, and a recording with `crom bag` must have been
started beforehand. The black box is a recorder that is always running once declared, has a
bounded cost, and survives the death of the process and, as far as possible, of the machine.

**Off unless asked.** Without a declaration there is no black box at all: no ring, no thread
in `cromd`, no file. It is enabled with `blackbox: on` or `blackbox: {size, incidents, dir}`
in the system file, which `crom deploy` carries to each machine (`crom.blackbox` in the
release, `cromd --blackbox`); with `crom blackbox on` on a development machine (and
`crom blackbox off`); or with `CROM_BLACKBOX=1` in the environment to try it without a file.
A closed system that declares the black box cannot turn it off: the seal carries it under its
fingerprint. A component decides at start-up; `cromd` follows changes while running.

**What it stores, without the component doing anything.** From every component: lifecycle
transitions; reactions with their cause; a per-second summary of late cycles (how many and
the worst, not each one); a stuck step (D-104); applied faults (D-106); time starting again
(D-101); what the seal rejected (D-48); parameter changes (name, from what to what); refused
messages (D-110); and every message of level WARN or higher written with the component's
logger. From `cromd`: mode changes, restarts and losses (D-112), the start and death of each
process with its exit code or signal, the router lost and recovered, and a change of clock
source. The severity of an event is the ROS 2 log level; there is no second scale.

**Two hard constraints.** A component process does no input or output; and the last thing
that happened before a hang must reach the disk.

- *A ring in shared memory, with no system calls in the step.* Components write only to
  memory. A file mapped from a disk is unsuitable: once a page has been written back, the
  next write to it causes a page fault in which the file system may block the thread, and the
  kernel throttles a process that dirties many pages. The ring therefore lives in `/dev/shm`
  (`<domain>/blackbox`), with its pages touched on opening. It is a byte ring with several
  writers: a writer claims space with one atomic addition on the cursor, copies the record
  and closes it with its header (number, length, kind, severity, process id, the monotonic,
  wall and domain instants, and a CRC). On wrap it overwrites the oldest. A reader discards
  whatever does not check. Writing a record is a few atomic operations and a copy, valid
  inside a real-time step, and the seccomp test of D-47 covers it. Because the ring is in
  `/dev/shm` and not in the process, it survives any process that dies.
- *Only `cromd` writes to disk*, in a non-real-time thread of its own. It copies what is new
  from the ring to a file of records in the same format, of bounded size (16 MiB by default),
  in pieces that rotate. The location is `$XDG_STATE_HOME/crom/blackbox/<domain>` in every
  case, deployed robots included, unless `dir` says otherwise; the box survives releases.
- *Important events go to disk at once.* An event of level WARN or higher marks the ring; the
  component wakes `cromd` when its step ends, between cycles and never inside the step (one
  wake-up call of the kind it already makes there), and `cromd` copies and synchronises the
  file immediately. What may have caused a hang is on disk within milliseconds. Routine
  content is copied once per second. What stays exposed to a power cut is only what was being
  written at that instant.
- *If `cromd` dies*, the ring keeps receiving and the next `cromd` continues from the
  archived position kept in the ring header. If the machine dies with no `cromd`, what was
  not copied is lost.

**Incidents.** When something serious happens, `cromd` freezes a copy: it waits a few more
seconds (5 by default, to keep what follows too) and copies the ring to
`incidents/<date>-<cause>.crombox`. The last 20 are kept (`incidents:`). An incident is an
event of level ERROR or worse that does not come from a logger, a FATAL from a logger, or a
mark made by hand with `crom blackbox mark "<why>"`. This covers a change to `safe` (other
than at start-up) or a failed change, a process that dies, a reaction that stops a component,
a stuck step and a lost component. What arrives in the following 5 s joins the same incident.

**A single reporting path.** The core has one place through which it says what happens to a
component: `crom/src/report.rs` (`Teller`). It writes the console line, as before, and an
event in the box if the box is on. Cycles, the step watchdog, faults, the logger, groups and
the clock warning do not write on their own; they call it. `cromd` has the equivalent for its
own voice. The code is split in five pieces with strict boundaries: the ring protocol over
atomic words (`crom-shm/src/boxring.rs`, pure, with its `loom` model); the ring of a domain
in shared memory (`crom-shm/src/blackbox.rs`); what an event is, the settings and the disk
format (`crom/src/blackbox.rs`); the reporting path; and the archiver in `cromd`, which is the
only code that does input or output.

**Commands.** `crom blackbox` shows recent events (`--since 30s`, `-f` to follow, `--json`);
`crom blackbox incidents` lists them with their cause; `crom blackbox show <incident>` opens
one; `crom blackbox mark <text>` leaves a mark and keeps an incident around it;
`crom blackbox on` and `off` switch it for the domain.

**Cost.** In a component: a few atomic operations and one memory copy per event, plus one
system call between cycles only after an important event. Measured: one event costs 0.3 µs in
median and 2.2 µs at the 99th percentile, like publishing a short string, and every other
measurement is unchanged with the box on.

**Stage 2 (planned for 1.0).**
- *Topic data.* The last seconds of declared topics at a declared rate
  (`blackbox: {topics: {/cmd_vel: all, /odom: 10Hz, /scan: 2Hz}}`), written by the publisher
  into the ring. Topics are declared and rate-limited because large topics at a high rate
  wear an SD card.
- *MCAP.* `crom blackbox save <file>.mcap` writes events and recorded topics in MCAP, the
  recording format of `ros2 bag`, so that the result opens with `crom bag`, `ros2 bag` and
  Foxglove. It is built on the crate `crom-formats`, which holds the readers and writers of
  CROM's file formats.
- *`crom check`.* An estimate of the history: bytes per second with what is declared, and a
  warning when the ring holds fewer than a given number of seconds.
- *`--machine`.* `crom blackbox --machine M` through the daemons, like `crom trace`.
- Changes of an external clock and of the common timeline through the daemon's voice (today
  they only reach the console).

**Why.** The two constraints decide the whole design: no I/O in a component keeps the
real-time guarantees of D-47 with the box on, and immediate synchronisation of important
events is what makes the box useful after a hang.

**Rejected.** A disk-backed mapped ring written by components (it can block in page faults).
On by default (it was first accepted and then changed: nothing unless declared). A separate
severity scale. A different disk location for deployed robots (one rule is simpler).

**Rules.**
- Nothing the core says may bypass `report.rs`; nothing `cromd` says may bypass its voice.
- A component process never writes the box to disk; only `cromd` does I/O.
- Writing an event makes no system call; the wake-up of `cromd` happens between cycles.
- In the ring protocol, a commit word left from a previous lap is "not yet", not "bad", and
  overwriting is detected by reading the cursor again after reading the record, with the CRC
  as a second barrier.
- The ring and the disk file are versioned formats (D-114).

**Status.** Partly implemented: stage 1 is complete; stage 2 is planned for 1.0. After 1.0:
memory that survives a warm reboot (`pstore`/`ramoops`) for a kernel hang without loss of
power.

### 22.10 Fault injection: `crom fault` (D-106)

The reactions CROM offers (freshness and `on_stale`, deadlines and `on_miss`, the stuck step,
the modes, supervised restart, integrity) can only be trusted if they have been seen to work,
and that requires the failure to really happen. Without a tool the integrator kills processes
by hand, unplugs sensors or writes test code into each component. `crom fault` provokes each
failure on demand and reproducibly, with no change to component code.

**Every fault.**

| Target | Fault | Effect |
|---|---|---|
| Topic, at its writer | `drop <p%>` or `drop every <n>` | Messages are lost for all readers |
| Topic, at its writer | `stop <t>` | Nothing is published for a time: freshness, `stale` |
| Topic, at its writer | `corrupt` | Bytes changed after encoding and before commit: the decoder, or integrity (D-110), must catch it |
| Topic, at its writer | `stamp <+t>` | Shifted time stamps: the publisher's clock is wrong |
| Topic, at a reader | `delay <t>` | That reader sees each message `t` later |
| Component | `slow <t>` | Each step takes `t` longer: counts against the deadline, appears in the trace as `fault:slow` |
| Component | `stall` | The next step never finishes (D-104) |
| Component | `refuse <transition>` | A transition requested from outside is rejected before any component code runs |
| Component | `kill` | Its process ends with SIGKILL: `lost`, restart |
| Time | `clock reset` | The domain time starts again (D-101) |

`kill` only applies to processes that existed before the fault was set, so a restarted
process does not die in a loop. `clock reset` is done by the tool when no source holds the
clock; if a simulator or a playback holds it, the tool says so and does nothing.

**Commands.** `crom fault /scan drop 30% --for 10s`, `crom fault /pilot slow 5ms`,
`crom fault list` (active faults and their remaining time), `crom fault clear`,
`crom fault clock reset`; options `--for` and `--seed`.

**Mechanism.** The active faults live in a page of the domain (`<domain>/.faults`, 8 KiB,
read with a seqlock like the clock page), each with its target, class, parameters, seed and
end time. `crom fault` writes the page and bumps an epoch word. A component that accepts
faults looks at that epoch with one atomic load at the start of a step and when writing; only
if it changed does it read the page. Faults at a writer are applied where an output is
written, faults at a reader where the snapshot is taken, and faults on a component just
before the step runs and where transitions are delivered. Everything is in the core; the
language bindings do not change. Randomness is a stateless hash of the seed and the message
number, not of the clock, so that under lockstep (D-62) the same fault gives the same
execution. Each applied fault is reported to the component's log the first time and every ten
seconds, to its trace for component faults, and to the black box, so that a test can relate
the fault to the reaction.

**Only in processes that accept them.** A process decides once, when its first component is
created: it accepts faults if `CROM_FAULTS=1` is in its environment, or if the seal of the
system carries `faults: allowed` (key `faults: allowed` in the system file, under the
fingerprint). Otherwise the page is never opened and each check is a branch on an empty
option. In a closed system that did not declare it, `crom fault` says so and does nothing.
There is no way to inject a fault into a robot that did not declare it.

**Cost.** Measured at 1 kHz: accepting faults with none declared gives the same `set`
(0.2 µs) and `get` (0.1 µs) medians as not accepting them.

**Why.** A reaction that has never been exercised is an assumption. Putting injection in the
core makes every reaction testable in every language, and making it reproducible makes the
test usable as evidence.

**Rules.**
- Injection is impossible unless explicitly allowed by the environment or the seal.
- With no fault active the only cost is one atomic load; never a system call or an
  allocation.
- Randomness stays a pure function of seed and message number.
- Faults apply to user topics only, never to the hidden topics of services and actions.

**Status.** Partly implemented: complete on the local machine. Missing: injecting on another
machine through its `cromd` (a second phase, in the manner of `crom lifecycle set`), and a
span in the trace for writer and reader faults, which today are only logged.

### 22.11 Time partitioning (D-103)

Today a real-time activity runs under `SCHED_FIFO` with a priority derived from its deadline
(D-46), `crom check` proves that the set fits the machine (D-99), each budget is monitored
and `on_miss` reacts when it is exceeded. What is not done is *enforcement*: a step that
takes three times its budget is counted and reported but not stopped, so lower-priority
activities on that core may miss their deadlines through no fault of their own.

**The kept design.** Two levels with plain Linux mechanisms, no hypervisor and no kernel
patches. For activities, a kernel reservation with `SCHED_DEADLINE`: a new real-time mode
`Realtime::Reserved` gives the thread `runtime = budget` every `period`, and the kernel
throttles it until its next period when it overruns; the kernel refuses a reservation that
does not fit, and `crom check` would say so earlier with an EDF analysis. For processes that
are not real-time, a `cpu_quota:` per process in the system file, mapped to `CPUQuota=` in
its systemd unit. `crom ps` would show the reservation and how often the kernel throttled.

**Why it is postponed.** What exists covers the normal case. Isolation between activities on
one core is a need of certifiable mixed-criticality systems, and it has costs: the capability
`CAP_SYS_NICE` (with `setcap` in a user deployment), no combination with pinning a thread to
a processor, new `unsafe` for `sched_setattr`, and a second schedulability analysis.

**Rejected inside the design.** Stopping the thread from CROM with a timer that demotes it:
it re-implements badly what the kernel does well, with more `unsafe` and no admission
guarantee. Fixed windows in the style of ARINC 653: they need a hypervisor or a certifiable
operating system (C-10). Real-time groups of cgroup v1: obsolete and disabled in distribution
kernels.

**Rules.**
- A contributor who wants enforced budgets starts from this design.
- Do not describe monitored budgets as enforced anywhere in code or documentation.

**Status.** After 1.0 (the design is kept).

### 22.12 Related mechanisms described elsewhere (D-47, D-48, D-113, D-114)

- D-47 closes C-3: the primitives of the data path allocate nothing and make no system calls
  in steady state, and their worst case is measured.
- D-48 closes C-4: a system can be declared closed; everything is created at start-up, nothing
  new connects afterwards, and the fingerprint of the verified description stays in the store.
  The seal is what carries `integrity:`, `blackbox:` and `faults: allowed` so that a running
  robot cannot be given a weaker configuration than the verified one.
- D-113: the data and history of each slot live in memory sealed by their writer, so that no
  other process of the same user can write them.
- D-114 closes C-12: reproducible builds, an SBOM per release, signed releases checked on the
  robot, and one written policy for every versioned format.

### 22.13 The safety items of the audit (Aud-8 to Aud-13, C-1, C-2)

An audit of the project's goals against the code produced a numbered list (Aud-n). The items
that belong to safety are all closed, each where its mechanism is described:

| Id | What | Where it ended |
|---|---|---|
| Aud-8 | Expiry of outputs: an old command must not stay valid for a reader that declares no `max_age` | `valid_for` at the writer (5.16) |
| Aud-9 | The daemon absent or hung | `on_daemon_lost`, modes that fail at once, the watchdog of the unit (19.1) |
| Aud-10 | Skew between inputs | Discarded: `max_age` bounds it (6.11) |
| Aud-11 | Safety in TypeScript | Offered and tested (15.8) |
| Aud-12 | The name of integrity | "checked", not "signed" (22.8) |
| Aud-13 | Panics | A written policy, enforced (16.17) |
| Aud-19, Aud-20, Aud-22 | Fuzzing; Kani; Ferrocene | Fuzzing done; Kani removed, Miri in the CI; what is checked said instead of a subset (16.19, 22.1) |
| C-1 | Evidence for certification | D-137 (22.14) |
| C-2 | Confidence in the tools | D-138 (22.15) |

**The order that was kept.** The C interface and the formats were frozen first (Aud-23,
15.3), and only then were C-1 and C-2 written, beginning with the small core: `crom-shm` and
the cycle. Evidence written against an interface that then changes would have to be written
again.

**Rules.**
- After the freeze, a change to the C interface follows the rules of 1.x (15.3), and a change
  to a format bumps its version and updates `docs/formats.md`.
- Evidence (C-1, C-2) follows the code: a change to the safety core updates its data in
  `safety/` in the same commit, or the trace test fails.

**Status.** Done.

### 22.14 Evidence for certification (D-137, C-1)

**What.** CROM is designed to be certifiable and does not promise a certificate. C-1 leaves
the evidence an assessor would ask for, and leaves it checked by machine so that it does not
age. The frame is IEC 61508-3 (software, generic), with SIL 2 as the target of the evidence:
the standards for robots (ISO 10218, ISO 13482, and ISO 13849 for safety functions) refer to
it or accept it for software. No sector-specific standard is chosen: whoever integrates CROM
chooses theirs and adapts this evidence.

**Scope: the safety core.** The code through which the data of a safety function pass, and
what watches it: all of `crom-shm` (store, protocol, history, status pages, lifelines, clock,
mailbox, control, `sys`); in `crom`, the cycle (`run.rs`), the ports (`io.rs`: snapshot,
freshness, live writers, integrity), the modes and the reactions (`modes.rs`, `supervise.rs`),
and what `cromd` applies of them (modes, restart, requests); and `crom-sys`, because C, C++,
Python, TypeScript and Ada go through it. Outside, with the reason written in the analysis:
`cromd` as a whole (out of the data path, D-1, and its loss is detected, Aud-9), the Zenoh
gateway (the network is not a safety path, which an assumption of use says), `crom-cli` and
the generator (C-2).

**How.**

1. **Hazard analysis on two levels.** STPA for the system: the control structure is component
   → port → store → reader → cycle → reaction, with `cromd` and the source of time beside it
   (`safety/control-structure.md`). From it come the hazards (H-1 to H-6, among them a stale
   value taken as fresh, a dead writer taken as alive, a missed deadline unseen, a torn read,
   data of another type or writer, an order after the safe stop, a mode changed by halves,
   and the safe state) and the unsafe control actions (UCA-n). An FMEA per module: each
   failure mode (FM-n) with its effect, how it is detected, what mitigates it and which
   requirement covers it (a writer dead in mid-publication, a sequence that wraps, a jump of
   the clock, a full `/dev/shm`, `mlock` failing, `EACCES` opening the sealed memory of a
   dying process, a page read in mid-write...). Intermittent failures found while testing
   were the best source: each root cause is a real failure mode.
2. **New identifiers** (1.3): H-n hazard, UCA-n unsafe control action, FM-n failure mode,
   SR-n safety requirement, AoU-n assumption of use. Each SR says what it controls (H, UCA or
   FM), the decision it comes from (D-n), the code that implements it (`path#function`) and how
   it is verified (test, model, `loom`, or analysis).
3. **Data, not prose, and checked.** Everything lives in `safety/` (in English, public):
   `hazards.yaml`, `fmea.yaml`, `requirements.yaml`, `assumptions.yaml`, read with the YAML
   reader of `crom-core`, no new dependency. A test of the workspace,
   `crates/crom/tests/safety_trace.rs`, fails when an H, UCA or FM has no SR or AoU that
   covers it, an SR has no verification, a cited identifier does not exist or is of a class
   that field does not admit, a function cited as code is not in its file, or a cited test is
   gone. Tests say what they verify with a line above them, `// Verifies SR-12.` (in Rust,
   Python, GoogleTest or TypeScript), which the trace test collects. From the data the test
   writes `docs/safety-analysis.md` (the STPA and FMEA tables, the requirements, and the matrix
   requirement ↔ code ↔ test), and fails if the file kept differs, as `abi/layout.txt` does
   (`CROM_SAFETY_WRITE=1` rewrites it). It runs in `cargo test` and the CI; built as a package
   alone, without `safety/`, it checks nothing.
4. **A safety manual**, `docs/safety-manual.md`, written by hand: what CROM is in a safety
   system, the assumptions of use with how to meet them (the trace test checks that it
   explains every AoU and no other), what CROM detects and how soon (with measured figures),
   what it does not detect, how to configure a system for safety (the seal, `fixed`,
   `integrity:`, `valid_for:`, the modes, the black box), the tools (22.15), and how the
   evidence is kept. It cites this document instead of repeating it.
5. **Structural coverage of the core.** IEC 61508-3 asks for statement and branch coverage and
   recommends MC/DC at SIL 2. The nightly compiler no longer accepts MC/DC instrumentation,
   so the measure is branch and **condition** coverage (each condition of each decision both
   ways, and the branches): condition/decision coverage. `tools/coverage_core.sh` measures the
   safety core with the tests of `crom-shm`, `crom`, `crom-sys`, `cromd` and `crom-cli`, binary
   by binary (the `#[no_mangle]` functions of `crom-sys` have the same name in every binary,
   and one report read one copy). The target is **100 %, with exceptions justified one by
   one** in `safety/coverage_exceptions.yaml`, in four classes: `interleaving` (with the
   tests that show it), `system` (an error of the system, or a second machine, that a test
   cannot cause), `defensive` (a check that cannot fail while the rest holds), `outside` (code
   run in a process the measure does not see, such as `--crom-describe`). An exception that is
   no longer needed fails when its class does not depend on the environment. The CI job
   "Branch coverage of the safety core" runs it with nightly Rust only to measure; the product
   stays on stable Rust 1.75.

**Found on the way, each closed with a test** (and each test checked by mutating the code):
the `EACCES` case of removing a stale slot had no test (the decision moved to a pure
function); a slot or history whose sealed memory belongs to another process than its header
(a reused pid) had no test; a mode rule never moving to a mode less safe than the current one
was checked only on the table by `crom check`; the warning of a lost daemon and of its return;
a panic in a C call; a rule that never rises, a daemon that comes back, a component that cannot
be restored lost at once. Some new tests passed without checking anything (the step did not
run): tests now count the steps.

**Why.** An assessor asks what can go wrong, what controls it, which code does it and which
test shows it. Evidence kept by hand ages with the first change; generated from data and
checked by a test, the public matrix always says the truth and nobody writes it.

**Rejected.** Choosing the standard of one sector. Prose documents of hazards and
requirements without a check. MC/DC by hand for every decision (the compiler's condition
coverage stands for it, and a decision with many conditions is split into nested `if`s where
it can be).

**Rules.**
- A change to the safety core keeps `safety_trace.rs` green: a new failure mode gets its FM
  and its SR, a new SR its test with `// Verifies SR-n.`, and `docs/safety-analysis.md` is
  regenerated in the same commit.
- A new branch of the safety core is covered, or excused with its class and reason.
- Out of C-1: the independent assessment and the safety process of the organisation; the
  manual says what exists (review of every change, test batteries, CI, reproducible builds).

**Status.** Implemented: H-1 to H-6, UCA-1 to UCA-16, FM-1 to FM-49, SR-1 to SR-47, AoU-1 to
AoU-10; no branch of the safety core uncovered or unexcused.

### 22.15 Confidence in the tools (D-138, C-2)

**What.** The same frame as C-1 (IEC 61508-3, SIL 2 as the target) and the same form: data in
`safety/`, checked by the trace test, and a section of the generated document. Instead of
validating a tool, the standard accepts verifying its output independently; the reference is
ROS 2 itself, which is independent of CROM.

**Which tools, of which class** (`safety/tools.yaml`, TL-n):

- `crom generate` (`crom-idl`), **T3**: what it makes goes into the program (the code that
  encodes and decodes every message, in five languages, and the hash of every type).
  Verified by its output against ROS 2 (7.13): the bytes `rclpy` writes for every type of the
  packages it is made from, decoded to the values ROS 2 put in and encoded back to those bytes
  in every language; the hash of ROS 2 in the generated code and at run time; the same output
  twice, to the byte; a test that fails when an installed type has no fixture, with the types
  left out by design counted apart.
- `crom check` (also with `--seal` and as the gate of `crom deploy`), **T2**: it verifies, so a
  fault of its own can let an error through but adds none. **Each finding is a rule CK-n**
  (CK-1 to CK-75), with what it checks, its code and whether it is an error or a warning, and
  at least one test that **seeds that error** in an otherwise correct system and sees it said
  (found by mutating each finding to learn which test sees it; three rules had none and got
  one). A correct system gives no finding at all: a false positive would block a deploy. What
  `crom check` does not check is said in the manual (what only shows while running: `crom
  check --live`).
- `crom deploy`: what it puts on the robot is verified there by the signature and fingerprint
  of each release (D-114, C-12).
- The compilers (Rust, C++, Ada) are chosen and qualified by the integrator (AoU-10).

The branch coverage of `crom-cli/src/check/` and `crom-idl` is measured as a report, without a
gate: tools verified by their output do not need it.

**Why.** A safety argument that rests on generated code and on a checker must say why they can
be trusted. Verifying what they produce, against ROS 2 and against seeded errors, is cheaper
than qualifying them and stronger than a statement.

**Rejected.** Qualifying the tools themselves. 100 % coverage of `check` and `crom-idl` as a
gate.

**Rules.**
- A new finding of `crom check` takes the next CK number, with the test that seeds its error.
- A type that cannot be generated or fixed is counted apart with its reason, never dropped
  silently.

**Status.** Implemented.

### 22.16 What 1.0 promises for safety, and how a safety function is integrated (D-172)

**Status.** Accepted by fmrico (2026-12-25); documentation part done (items 1, 2 and 4; the
example of item 3 is pending). From the independent audits of 2026-12-23 and
2026-12-24 (SAFE-02 to SAFE-05, RT-06, RT-08, gate G3, and the review of the site's claims).

**The question.** Should CROM 1.0 carry the means to *be* the safety path (a command lease
checked by an independent supervisor, outputs of a failed cycle never applied, measured
fault-tolerant time intervals on a robot), or should it be the middleware of nominal control
that a safety function, outside it, can rely on and check?

**Decision.** CROM 1.0 is for nominal control with verified contracts. A safety function is
external to it, and 1.0 says exactly how to integrate one. The reasons: the acceptance of a
safety path needs hardware (an independent supervisor, HIL, physical stop times) that cannot be
shown on a computer; and what an assessor values most is that every claim is precise and
backed, which a half-done safety path would not be. CROM already gives most of the pieces: an
expiring command (`valid_for`, D-166 makes it impossible to revive), freshness contracts and
reactions (`max_age`, `on_stale`), modes with a safe mode (22.3), end-to-end integrity (22.8),
stuck steps and watchers that never fail in silence (D-168).

**What 1.0 carries.**
1. **A matrix of the assumptions of use** (`safety/assumptions.yaml`, shown in the safety
   manual): for each one, whether `crom check` verifies it, whether the runtime enforces it,
   or whether it is the integrator's duty, and what happens when it does not hold (SAFE-04).
2. **A chapter on integrating a safety function** in the safety manual: the reference
   architecture (an independent supervisor and an arbiter that applies only valid, unexpired
   commands with its own time base), what CROM does and what it does not, the detection table
   of D-168, the common causes it does not cover (power, kernel, same user, SAFE-05).
3. **An example in every language**: an actuator driver that applies only commands that are
   fresh, unexpired and intact, goes to its safe output when they stop, and leaves the place
   where an external watchdog plugs in.
4. **The site says what is proven**: the claims rewritten with their conditions (the table of
   the audit of 2026-12-23, section 11), a short page of guarantees, conditions and what CROM
   does not provide, and a matrix of maturity per feature and language.

**After 1.0.** A command lease with an epoch, checked by the receiver; a token of a cycle
completed in time, so that the output of a failed cycle is never applied (RT-08); the
physical effect of the safe mode acknowledged (SAFE-02); a campaign with fault-tolerant time
intervals on a robot and a real supervisor; `crom doctor --rt-profile` (RT-07); admission by
resources (MEM-03); a deny-by-default access profile for connected systems (SEC-01). The
measurement of real time on a robot, the last step before 1.0, is the first step of that
campaign.

**Rejected.** A command lease and an independent supervisor inside 1.0 without the hardware to
accept them: it would be a claim without its evidence.

## 23. Validation: what porting a real navigation stack taught

Small examples show that each feature works. They do not show what a real application asks of
a runtime, nor whether the execution model holds when several real algorithms share a
machine. CROM's main testbed is therefore a real application: EasyNav, a ROS 2 navigation
framework, whose CROM port runs alongside ROS 2 tools such as RViz2, Gazebo and `ros2 bag`.
This chapter records what the port validated, which gaps it exposed, and the rules that came
out of it. It also gives the phase plan in which this validation sits.

### 23.1 The phase plan (F0 to F8)

The project advances in phases. Each ends with a demonstration and a measurable exit
criterion.

| Phase | What it is | What it had to demonstrate |
|---|---|---|
| F0 Validation | Throw-away prototypes: the store with pinning across processes, minimal interoperability with `rmw_zenoh`, the type hash, CDR; the measurement bench and a ROS 2 baseline | The prototypes work, the uncertain points are confirmed or corrected, and there are ROS 2 figures to measure against |
| F1 Publish/subscribe in Rust | `crom-shm`, `cromd` with the gateway, the Rust API in programmatic form, `crom topic` | CROM↔CROM, CROM→ROS 2, ROS 2→CROM and ROS 2↔ROS 2 behave the same from outside; `ros2 node list`, `ros2 topic list/echo/hz` and RViz2 see CROM components; first measurements published |
| F2 Publish/subscribe in every language | The C interface (`crom-sys`), `crom_cpp`, `crom_py`, message generation; Ada added | The same publisher and subscriber in each language; every pair of languages talks to each other and to ROS 2; the cost of each binding measured |
| F3 Execution | Components with a step, real-time scheduling, monitors, the logical clock, the system file, `crom check` | A 1 kHz loop on `PREEMPT_RT` with bounded, measured jitter; the declared errors detected at build or check time |
| F4 ROS parity | Services, parameters, TF, lifecycle, actions, logging, recording and replay | `ros2 param/service/action/bag` operate on a CROM system; bit-exact replay |
| Validation | EasyNav on CROM, after F4 and before F5 | EasyNav navigates, in simulation and on a real robot, with its components on CROM |
| F5 Deployment | `crom deploy`, `crom doctor`, several machines, the common timeline, security | Deployment and rollback on a real robot with two computers |
| F6 Embedded | `microm` | A microcontroller as one machine of the system, verified by `crom check` |
| F7 Publication | Documentation, the ROS buildfarm, conda, announcement | Installable with one command; integration examples documented |
| F8 Readiness for critical systems | The gaps C-1, C-2 and C-5 to C-12 | Each gap resolved or discarded with its reason; 1.0 is published after this phase |

The first three phases pursue one thing, the classic publisher and subscriber, first in one
language and then in all, mixable with ROS 2 and measured. Rust goes first because it is the
language of the core: in F1 no binding can hide a problem of the store or the gateway. The
measurement rule from F0 stands for every later phase: same limits and same machine for
every configuration measured, kernel and governor recorded, and all figures published,
including those where CROM is slower.

**Status.** F0, F1, F2 and F4 are closed. F3 lacks only the `PREEMPT_RT` measurement on the
robot. F5 was tested with a simulated robot and with one real robot; the two-computer robot
is pending. F7 is partly done (public repository, CI). F8 is described in the previous
chapter. F6, and the ports to macOS and Windows, are after 1.0.

### 23.2 Why a real application is the main testbed (D-22, D-67)

The first decision (D-22) was the opposite: no large application would be ported, and each
phase would deliver small examples in the package `crom_examples` that demonstrate working
together with ROS 2 (a component that reads `/scan` from a ROS 2 node and publishes
`/cmd_vel`, an image seen in RViz2, services, parameters, actions, TF, recording). That part
stands, with its rule: the examples are also the interoperability tests of CI, and every
feature ships with a runnable example in each language.

The part about not porting was revised after F4. Examples exercise one feature at a time; the
execution model (cycles, deadlines, freshness contracts, declared order) is only tested when
real algorithms with different rates share one machine. An EasyNav port was added as a
validation phase, and it became the main testbed. Its purpose is to show what CROM
contributes to the development of critical systems, with scheduling as the important part,
on top of everything working.

D-67 decides the form of the port: it is native. EasyNav's code uses `crom::Component`,
`crom::Param`, `crom::In` and `crom::Out`, `crom::Tf`, cycles and sequences directly.

**Why.** The port must show what an application looks like when it is written against the
CROM API, because that is what it validates.

**Rejected.** A layer with `rclcpp`-like names (`easynav::Node`, `LifecycleNode`, `Time`, log
macros), started in order to touch the plugins as little as possible, was deleted: it would
have validated the layer, not CROM. Source compatibility with `rclcpp` or `rclpy` is not a
goal of CROM either. The port showed that adapting a large application at API level amounts
to rewriting much of it; this is one of the reasons why CROM is designed so that its
components work in the same graph as existing ROS 2 nodes, each staying as it is, and only
the parts that need shared-memory communication, a deterministic real-time cycle or
verification before running are written as CROM components.

**Rules.**
- In the port, only middleware matters are touched: real time, scheduling, locks, memory and
  contracts. Algorithms are never reworked. A change to how AMCL or the controller computes
  is outside the port, even when it would be an improvement.
- A gap found by the port is closed with one designed mechanism in the CROM core, not with a
  workaround in the application.
- The port stays runnable end to end: the simulated robot reaching its goal is a test.

**Status.** Implemented (the port navigates in simulation and on a real robot).

### 23.3 What the port started from and what CROM already covered

The original application is a single process with seven lifecycle nodes and a TF node, two
hand-written fixed-rate loops (one of them under `SCHED_FIFO`) that spin two executors split
by callback groups, and no timers. It has no actions, twelve service servers and no clients;
navigation goals travel over topics. It declares about 600 parameters with names nested by
plugin, about 58 publishers and 45 subscriptions, and about 68 plugin classes that receive
the node and call `rclcpp` directly. Its TF buffer extrapolates slightly into the future.

Before porting, the scope was reduced to one complete configuration: the costmap maps
manager, the A* costmap planner, the AMCL costmap localizer and the MPC controller, with the
basic recovery manager; about 20 000 lines. The acceptance criterion is that the playground
launch file of the Kobuki robot starts and the robot reaches its goal.

What CROM already had fitted without change: fixed-rate cycles with real time in place of the
two loops and of the tracing library, inputs read in the step in place of callbacks, TF with
future extrapolation built in (D-57), nested parameter names and ROS 2 parameter files
(D-60), lifecycle, services, logging and simulated time (D-59).

### 23.4 The gaps the port exposed and the decision each became

| What the application needed | What CROM gained |
|---|---|
| To sign the configuration of the whole system and keep it from changing afterwards (the safety mode of EasyNav) | `param_names` and `param_values` read every parameter of a component, and `freeze_parameters(reason)` refuses every change, from outside or inside, until it is let go (D-146) |
| To know whether a parameter was given or is the default | `param_given`; also declaring a parameter again in the same way returns another handle with the current value |
| Two rates in one process over the same components (a real-time loop and a normal one) | A component admits several cycles (D-64); each stage has its own rate (D-65) and its transitions (D-66) |
| Seven nodes with a single lifecycle, the system's | `follow` (D-68) and then the group lifecycle in the core (D-71; see below) |
| Publishing only when somebody reads | `Out::readers()` |
| Message types used as internal data, and libraries that need `rosidl` types | Identified as the largest mechanical change of any port; led to the work on types (A-22, D-93) |
| Local injection into the TF buffer | `Tf::set` and `set_static` in C, C++ and Python |
| Tests that configure each node | A component created with its own arguments (`crom_component_create_with`); `[]` valid as an empty list of any type |
| The node name and namespace from code | `component.name()` and `node_namespace()` in every language |
| Trace spans named at run time without allocating in real time | `crom::SpanName`, and `cycle.span("literal")` without a copy |
| The real-time step of the localizer waiting for the slow correction behind a mutex (a measured priority inversion) | Activities (D-87), and `Shared`, `Mailbox` and `Guarded<T>` (D-98) for state that crosses threads |
| The localizer blocked when simulated time started again while the application was starting | `cycle.time_reset()` (D-101) |
| A transform slightly ahead of the available data | The future-extrapolation margin of TF (A-29) |
| Stamps and durations as bare integers | `crom::Time`, `crom::Duration` and `cycle.now()` (D-92) |
| Dependencies that only exist for ROS 2 (`robot_localization`, `diagnostic_updater`, the RViz plugin) | No change: they stay ROS 2 processes and exchange data through the gateway |

Deadline and liveliness quality-of-service settings became the reader's freshness contract
and `has_writer`. Plugin loading with `pluginlib` was kept as it is.

**Why.** Each row was a place where the application would otherwise have needed its own
workaround. The rule that everything is implemented once in the core (D-88) means that each
gain reached every language at once.

**Status.** Implemented.

### 23.5 The shape of the ported process

The ported process has seven components with the names of the original nodes. Only the
system component serves transitions; the other six follow it. Its execution is three loops
(real-time, main and slow) run by `crom::run` (D-87), with no thread created by the
application. The real-time sequence holds sensors, localizer, controller, recovery and the
`cmd_vel` output; the normal one holds system, sensors, localizer, maps, goals, planner and
recovery. Each stage runs at the rate of its plugin (`<plugin>.rt_freq`, `<plugin>.freq`),
and `crom ps` shows each with its rate, delays and skips.

Several things of the original were deliberately not emulated, because the CROM cycle already
does them or because they contradict its model:

- *Triggers.* In the original, the localizer and controller also ran when a perception
  arrived and the planner when a goal arrived. In the port every stage is periodic and works
  on the most recent snapshot. A new goal waits at most one planner period.
- The application's own rate monitors, timing of `spin`, clock watchdog and "is it time to
  run" checks.
- Run-time reconfiguration requested by recovery.
- `use_sim_time`: the clock is that of the domain.
- The application's own command guard, safety layer and fault injection. Inside the
  controller node remain: discarding non-finite commands, braking when there is no recent
  command (`cmd_timeout`, 0.5 s) and a single voice when stopping.

Decisions of the port that are also guidance for any CROM application:

- **A freshness contract goes on the inputs whose staleness must withhold the cycle, not on
  all of them.** The controller declares a contract on the pose. Sensors keep the
  application's own per-perception check, because a contract on every input would stop the
  robot for a secondary sensor.
- **Control messages are events.** The goal manager reads them with a history (`history =
  100`, `drain`), so none is lost between two cycles. A message that does not fit is rejected
  at the client and contained in the manager.
- **Sensors without callbacks.** Each handler has its own input, read in the real-time cycle,
  with a declared capacity per sensor (16 MiB by default for clouds).
- **Time** is nanoseconds from the cycle (`cycle.now()`), and geometry uses Eigen.

### 23.6 Data as topics instead of a shared state object

The original application keeps a blackboard inside the process (`NavState`) through which
its nodes exchange the pose, the map, the path and the goals. It exists to avoid the cost of
communication between nodes of one process. With CROM a local topic is shared memory, so that
cost is gone, and the port removes the blackboard: every datum travels on a topic with its
usual ROS name.

| Datum | Topic and type | Writer → readers |
|---|---|---|
| Robot pose | `/odometry/filtered`, `nav_msgs/Odometry` | localizer → controller, planner, obstacle filter, goal manager |
| Static map | `/map`, `nav_msgs/OccupancyGrid`, kept for late joiners | maps manager → localizer |
| Costmap | `/global_costmap/costmap_raw` (exact costs, `easynav_interfaces/Costmap`) and `/global_costmap/costmap` (`OccupancyGrid`, only if somebody reads it) | maps manager → planner |
| Path | `/plan`, `nav_msgs/Path` | planner → controller |
| Goals | `/goals`, `nav_msgs/Goals` | goal manager → planner |
| Navigation state and tolerances | `/navigation_state`, `easynav_interfaces/NavigationState` | goal manager → controller |
| Takeover and override commands | `/cmd_vel_takeover`, `/cmd_vel_override`, `geometry_msgs/TwistStamped` | recovery → controller |
| Fused perceptions | `/perceptions/points`, `sensor_msgs/PointCloud2`, one writer per sensor | sensors → localizer, obstacle filter |
| Diagnostics | `/diagnostics`, `diagnostic_msgs/DiagnosticArray` | all → system, recovery |
| Output | `/cmd_vel` (`Twist`) or `cmd_vel_stamped` | controller → robot |

Two data are not topics: the controller's command, which it gives to its base class and the
node proposes to a velocity multiplexer; and the obstacle bounds, internal to the filters of
the maps manager.

The pattern used in every step of this change is a rule for CROM applications: the plugin
*gives* its result to its base class (`set_path`, `set_pose`); the node validates it at the
boundary and publishes it under the usual name; readers open their inputs at initialisation.
What is not valid is never published as if it were: a path that is not finite or does not fit
goes out empty and the robot stops; an invalid pose is not published and the previous one
ages until the contract withholds the controller.

What this demonstrates, as the principles the port was asked to show:

1. Each node is a component with its cycles, rates and deadlines declared, and `crom ps`,
   `crom top`, `crom why` and `crom trace` show them.
2. Data contracts: with a stale pose (`pose_max_age`, 0.5 s) the controller's cycles are
   withheld, nobody proposes a command, the robot brakes by `cmd_timeout`, and `crom why` says
   why. The plan carries no age contract: a plan stays valid while the world does not change,
   and when planning is impossible an empty plan is published.
3. Declared order: the real-time chain sensors → localizer → controller is a sequence, and
   the controller sees the pose of that same cycle.
4. Visible from ROS 2 with no code: `/map`, `/plan`, the costmap and `/cmd_vel` reach ROS 2
   tools through `cromd`, so the plugins' debug publishers are unnecessary. What used to be
   the blackboard is also offered as text on `<topic>/stringview`, computed only if somebody
   reads it.
5. Bit-exact replay under lockstep, as evidence.
6. Isolation by criticality: one process with two sequences first, two processes (real-time
   and planning) later.

**Rules** that came out of this step:
- Never connect from a cycle. Connecting takes the component, which one of its cycles may
  hold. Open inputs and outputs at initialisation.
- Each output belongs to one thread. A component with two cycles that write the same topic
  has one writer per cycle.
- A plugin with a real-time cycle is compiled optimised by default: an unoptimised localizer
  did not fit its period.
- Whoever navigates only has what is published. A map that does not fit its declared capacity
  leaves the localizer without a map and the planner with an empty costmap: nobody works with
  a wrong one, and the capacity must be sized for the real map.
- A command source must renew its proposal every cycle, or the robot brakes by `cmd_timeout`.
- The clock of a domain is that of its daemon; `CROM_CLOCK` only counts for whoever starts
  the daemon. Readers say why they discard data stamped by another clock and never keep a
  stamp from the future.
- Application topics are relative names, and `-r __ns:=` and `__node:=` on the command line
  work as in ROS 2 (D-73).
- Plugin instances are destroyed before their loader.

**Status.** Partly implemented (the split into two processes is not done: it needs the system
component to drive the lifecycle of components in other processes, and following is
in-process only).

### 23.7 The group life cycle (D-68, D-71)

Making each node a `crom::Component` required a lifecycle shared by a group of components,
in the core: hooks per component, a declared order, all or nothing.

A follower is attached to a leader with code for its transitions: `follow_with(leader, code)`
in Rust, `follow(leader, code)` in C++, `Follow_With` in Ada. Going up (configure, activate),
the leader goes first and then the followers in their declared order; if one refuses, what
was done is undone in reverse order, the leader included. Going down, the group stops
starting steps and waits for those in progress on any thread, then the followers go in
reverse order and the leader last; going down proceeds even if somebody refuses, and says so.
The wait uses an atomic counter that is incremented *before* looking at the state, so that
either the transition sees the step or the step sees the transition.

In the port the order going up is sensors, maps manager, localizer, planner, recovery,
controller; going down it is reversed, so the controller, which brakes the robot, goes first.
A configure that fails or throws is undone.

**Rejected.** Independent managed stages: a failure while configuring would leave the rest
active. Requesting transitions through the mailbox within the same thread: it deadlocks. One
component with many cycles: parameters would lose their per-node sections.

**Rules.**
- A group is all or nothing. Activating one member separately is an application matter.
- Neither a panic nor an exception crosses the C interface; user transition code that
  touches its own group gets an error, not a deadlock.

**Status.** Implemented.

### 23.8 Results in simulation and on the robot

**Simulation.** A Kobuki in a simulated house (Gazebo without a window, ROS 2 over
`rmw_zenoh`, `cromd` following the simulator's clock, MPC, AMCL and A*), with the goal sent on
`/goal_pose` from an ordinary `rclpy` node, reaches its goals within 8 to 9 cm. `crom ps`
shows no withheld step, all stages at their rate and the real-time loop with its derived
priority. The remaining warnings are three in the first cycle, before TF and the first scan
arrive. This run is an end-to-end test of the project, including a variant in which the
simulator starts late.

**Real robot.** EasyNav runs on an iCreate3 base with a Raspberry Pi, deployed with
`crom deploy` with `security: on`. Goals are sent from RViz2 on a laptop over TLS, `crom ps`
on the laptop shows the figures of the robot's cycles, and a node without a certificate does
not connect. The test changed the deployment tool more than the runtime: building on the
developer's machine by default (`build_on: here`), cleaning up after failed deployments,
checking free space, keeping only the current and the previous good environment, and reading
the domain directory once instead of once per topic, which took over a second on the Pi.

What the robot test left open: some cycles of the `cmd_vel` output arrive late on the Pi
(roughly one in a thousand, with maxima of tens of milliseconds). The cause is not yet
studied; it is to be examined together with the `PREEMPT_RT` measurement on the robot.

**Real time measured.** On a laptop with the Ubuntu real-time kernel (`PREEMPT_RT`), a 1 kHz
cycle at priority 80 starts with a maximum delay of about 0.5 ms, idle and under heavy load
on every other core, which is the same figure `cyclictest` gives alone on that machine. CROM
adds no measurable latency to the machine's own; the limit is the machine. `set` and `get`
stay under 12.5 µs for a string and 33 µs for a 320×240 image at the 99.99th percentile.
`cromd` took no part in the measurement and keeps ordinary scheduling by default (D-80).

**What remains for 1.0.** The `PREEMPT_RT` measurement on the robot, with the study of the
late cycles on the Pi; and, for F5, deployment and rollback on a robot with two computers.
Outside the port: the application's Python tools still read the old topics and logs and
should read `crom trace`, and the CI of the ported repositories does not yet build against
CROM.

**Rules.**
- A claim about real time is backed by a measurement on the named machine and kernel,
  alongside the machine's own baseline (`cyclictest`).
- A flaky end-to-end run is a defect to be explained, never retried until it passes: the
  intermittent failure of this test is what uncovered D-101.

**Status.** Partly implemented (missing: `PREEMPT_RT` on the robot; the two-computer robot).
## 24. The road to 1.0

### 24.1 What 1.0 means

CROM 1.0 is a version in which everything this document describes works, on Linux and on a
robot that runs Linux. It is reached when:

1. **A real robot** navigates with a navigation stack on CROM, deployed with `crom deploy`
   from a laptop, with security on, and with the laptop seeing and rewiring the system.
2. **Real time is measured**: a 1 kHz loop on `PREEMPT_RT` with bounded, measured jitter.
3. **What is not met is detected**: declaration errors before running (`crom check`) and
   missed deadlines while running, with a defined reaction.
4. **It is simple for a beginner**: a program like those of ROS 2 works without declaring
   anything, and what is demanding appears only when it is declared (section 3.2).
5. **It is prepared for critical and real-time systems**: the gaps C-1 to C-12 of chapter
   22, except C-10, are solved or discarded with their reason.
6. **An independent review has been answered**: every point of the report of an independent
   reviewer is solved or replied to.
7. **It installs with one command and is documented**: from the ROS buildfarm or from
   conda, with the website and the reference documentation published.

After 1.0: embedded targets (a microcontroller as one more machine of the system),
certifiable operating systems (QNX, VxWorks, partitioning hypervisors; C-10), macOS and
Windows, and compressed recordings.

### 24.2 Where the work stands

| Area | State |
|---|---|
| Store, languages, parity with what ROS 2 nodes expect | Done; the C interface is frozen for 1.x (15.3) |
| Execution: declared scheduling, schedulability, real time, sealed system, deadlines and reactions | Done; the `PREEMPT_RT` measurement on the robot is missing |
| Critical systems | Done: stuck step, system modes, expiring requests and outputs, fault injection, black box (stage 1), end-to-end integrity (stage 1), supervised restart, sealed memory, supply chain, certification evidence (C-1) and confidence in the tools (C-2) |
| Deployment | Done and tested with a simulated robot and on one real robot; the incremental environment is to be measured on the real one |
| Working with ROS 2 | Done on Rolling, Lyrical and Jazzy; QoS as `rmw_zenoh` does; type descriptions served |
| Operation | Crom Manager in its first steps (19.15); roles and the record of who did what |
| Validation with a real navigation stack | Navigates in simulation and on a real robot; measurements on the robot pending |
| Publication | CI and public repositories exist; buildfarm, conda, website and announcement are missing |

### 24.3 What remains, by area

Each item is described in the chapter of its area; this is the complete list in one place.
When an item is done, it leaves this list and the *Status* of its subsection changes. Of the
audit (Aud-n), every item is done or decided except those named here.

**Real time**

| Id | What |
|---|---|
| — | The `PREEMPT_RT` measurement on the robot |

**Safety**

| Id | What |
|---|---|
| D-109 | Black box, stage 2: topic data, MCAP, `crom check`, `--machine` |
| D-110 | Integrity, stage 2: cost in `crom check`, CRC by instruction, services and actions |

**Working with ROS 2**

| Id | What |
|---|---|
| D-93 | Living with ROS 2 in one program: the `crom check` warning and the life cycle |

**Operation and tools**

| Id | What |
|---|---|
| A-11 | `--crom-describe` under cross-compilation |
| D-141 | The incremental deploy measured on a real robot (a Raspberry Pi) |
| D-125 | The remaining steps of extensibility (chapter 18), among them the C side of `crom-formats` |
| D-149 | Crom Manager: the next steps, and a read-only MCP server on the same API |

**Publication**

Reference documentation complete and the getting-started guide reviewed; packages on the
ROS buildfarm (bloom) and conda (RoboStack); coverage service activated; website
published; announcement.

**Left out of 1.0, with their reason:** Aud-16 (rotation and revocation of certificates, a
separate release authority, a protected key: 21.10) and Aud-34 (a measurement between
machines: 13.7).

### 24.4 Order

1. The loose items: A-11, D-93, D-109 stage 2, D-125, and the measurements on the robot
   (`PREEMPT_RT`, the incremental deploy).
2. Crom Manager's next steps and the MCP server.
3. The independent review, and publication.

**What the order was, and why.** The audit items went first (the small real-time items, the
two safety holes of expiring outputs and an absent daemon, the promises that cost little, the
bench, working with ROS 2), then the work that changes the API (the simplicity audit, what the
console needs from the core, roles and the audit trail), then the freeze of the C interface
(Aud-23), and only then the certification evidence (C-1, C-2), so that it covers the final
code. What the console needs from the core after the freeze is added as minor versions of
1.x, which only add (15.3).

### 24.5 Crom Manager

The operator console, once called CROM Web, is built and described in 19.15 (D-149), with
the rules every tool built on CROM follows in 18.13:

- The interface does not invent states or figures: everything shown is observed, declared,
  proposed or unknown, and says which.
- It is never in the control loop. No real-time thread waits for JavaScript or for the
  network.
- It observes without becoming a reader of every topic.
- The security rules live in the backend and the core, not in the interface.
- It does not duplicate logic of the core: what it needs and is missing is added to the
  core's public API.

**Status.** Partly implemented (19.15): overview, graph, components, topics, rewiring checked
first, modes, audit trail, black box, traces, machines and deployments with their progress.
Next: an MCP server on the same API, a fleet inventory, and deployment to several robots in
one batch.

## 25. Risks and open questions

### 25.1 Risks

| Id | Risk | How it is contained | Rule that follows |
|---|---|---|---|
| R-1 | A large scope for a small team, made larger by implementing the protocol (D-20) and the store (D-21) in-house | Phases with exit criteria; one ROS distribution first (D-24) | A new piece must be justified by section 2.2 |
| R-2 | The wire protocol of `rmw_zenoh` changes between distributions | Interoperability tests in the CI against real ROS 2 nodes of each supported distribution; contact with the maintainers of `rmw_zenoh` | Everything that knows the protocol is in one crate (`crom-zenoh`) and its keys in one module |
| R-3 | The shared-memory API of Zenoh is marked unstable | Only the gateway uses it; the store does not depend on it | Zenoh shared memory stays in the gateway |
| R-4 | `pixi-build-ros` is in preview | Packages build with colcon (D-18) | Every package must keep building with colcon |
| R-5 | Adoption: nobody moves code to components | Living together with ROS 2 from the first day; integration examples; scheduled loops usable inside an ordinary ROS 2 program (D-124) | A user must be able to adopt one piece of CROM without adopting all of it |
| R-6 | Lock-free structures between processes are hard to get right, and there is no third-party alternative that fits (D-21) | Miri and loom on the protocols; tests that kill processes | A change to a shared-memory protocol comes with its model |
| R-7 | The name "CROM" may be in use | Check trademarks and package registries before publishing | — |

### 25.2 Open questions

| Id | Question | Where it stands |
|---|---|---|
| A-4 | `SCHED_FIFO` with derived priorities, or `SCHED_DEADLINE` | `SCHED_FIFO` is what is implemented. `SCHED_DEADLINE` belongs to the time partitioning of D-103, after 1.0 |
| A-10 | Licence and governance | Apache-2.0, in an organisation of its own; a process for design proposals is to be defined. Until then, section 1.4 is the process |
| A-11 | `--crom-describe` when cross-compiling | Open: emulation, or a declaration phase built for the host. Planned for 1.0 |
| A-12 | With a simulated clock, stepped or interpolated time between two ticks of `/clock` | Stepped at first; a real case asked for it (one 41 ms period in 11 268 of a 5 ms real-time loop, with a regular simulator: a late `/clock`): since D-148 the clock goes on between two ticks of a steady stream, bounded to 50 ms. Lockstep stays stepped and deterministic |
| A-13 | Re-stamping of data from external sources (D-28) on by default or not | Superseded by the implementation of D-28, which is automatic and needs no declaration (chapter 10) |

### 25.3 Questions that are closed

These identifiers appear in older code comments and commits. Each was closed by the decision
named, where the reasons are given.

| Id | Question | Closed by |
|---|---|---|
| A-1 | Build on Hiroz or implement the protocol layer | Own implementation (D-20) |
| A-2 | Own store or iceoryx2 | Own store (D-21) |
| A-3 | Representation of a message in memory | D-23, as revised: the store holds CDR (chapter 7) |
| A-5 | Declaration in a file or in code | Both, joined by `--crom-describe` (D-11, D-12) |
| A-6 | Which ROS distributions | Rolling first (D-24); now Rolling, Lyrical and Jazzy, not Humble (Aud-29, 13.10) |
| A-7 | Format of the description | YAML in the style of ROS parameter files (D-11) |
| A-8 | C++ standard | C++17, header-only (D-43) |
| A-9 | A pilot application | Integration examples (D-22), and later a real navigation stack as the main testbed (D-67) |
| A-14 | How Zenoh is linked | `libzenohc` through its C interface (D-33) |
| A-15 | Deliberate writes between processes of one user | Sealed memory (D-113) |
| A-16 | Several writers per topic | A topic is a set of single-writer slots (D-38) |
| A-17 | Cost of the gateway | Measured again and reduced (D-115) |
| A-18 | How another package uses the crates | `crom` installs the sources of its crates (D-39) |
| A-19 | Remapping in critical components | Only among declared alternatives (D-37); its implementation, D-119, is not built for now |
| A-22 | Ports with ROS 2 types | D-93, D-128 |
| A-23 | Starting `cromd` | On demand, one per domain and machine |
| A-26 | Where the Ada compiler comes from | The distribution's GNAT and `gprbuild` (D-45) |
| A-27 | A declared global order of execution | D-49 |
| A-29 | Margin of TF extrapolation | The larger of 50 ms and 1.5 times the usual interval between samples (chapter 14) |
| A-20 | How a component's own transitions are identified to `lifecycle_msgs` | No own states or transitions: the life cycle is exactly the one of ROS 2 (9.8) |
| A-21 | Whether a component's own state may activate a subset of its inputs and outputs | No own states (9.8) |
| A-28 | What leaves the core for a repository of extensions | Nothing, for 1.0; what others write is a `crom-<name>` command (Aud-37, 14.14, 18.12) |
| Aud-10 | A contract on the skew between inputs | Discarded: `max_age` bounds it (6.11) |
| Aud-14 | The default of security | Off by default, one step turns it on (21.1) |
| Aud-20, Aud-22 | Kani and the Ferrocene subset | Kani removed; no subset promised, what is checked is said (16.19) |

## 26. Contributing a change

### 26.1 Before writing code

1. **Find the chapter** of the area you touch and read its *Rules* and its *Rejected*
   paragraphs. If what you want was rejected, you need a new argument, and the place to
   make it is the design discussion, before the code.
2. **Place it against section 2.2.** Say which of the six points the change serves. If
   ROS 2 already offers it, say what the user gains from having it in CROM.
3. **Look for the existing mechanism** (chapter 16). Extend it; do not add a second one.
4. **If the problem is structural, design first.** Write the mechanism as a new subsection
   of this document and agree on it before implementing.

### 26.2 What a finished change contains

- **The code in the core.** Bindings only adapt. If the change adds to the C interface, it
  only adds (15.3), the minor version moves and [formats.md](formats.md) says what changed;
  any format of the store or of a file moves its version the same way.
- **Its safety evidence**, if it touches the safety core: its failure modes and requirements
  in `safety/`, tests marked `// Verifies SR-n.`, every branch covered or excused (22.14); a
  new finding of `crom check` with its CK rule and the test that seeds it (22.15).
- **Every language.** A feature of the public API reaches Rust, C, C++, Python, Ada and
  TypeScript, or the change says why one is left out.
- **A runnable example in each language**, in the examples repository, exercised by its
  tests against the other languages and, where it applies, against ROS 2 nodes.
- **Tests that can fail**: the failure paths, the edge values, sequences of operations,
  and a model (loom) for any new concurrent protocol. No wait without a limit.
- **The cost, measured**: CPU and bytes per second, idle and in use, for anything that runs
  periodically or adds work to the data path.
- **What a beginner sees**: nothing, unless they ask. How it is switched on. Whether what it
  detects is a warning or an error.
- **What happens without `cromd`**, if the feature needs it.
- **Its declaration**, if it is checkable: what `--crom-describe` says about it and what
  `crom check` verifies.
- **How it is seen**: what `crom ps`, `crom why`, the traces and the `--json` answers show.
  A `--json` answer has a declared shape and a version; fields are only added within a
  version.
- **The user documentation** of the affected pages.
- **This document**, updated as section 1.4 says.

### 26.3 What the CI will check

Formatting and lints (no panics outside tests in the published crates); the tests of every
crate and of every binding, on Rolling, Lyrical and Jazzy; interoperability with real ROS 2
nodes, also with a secured router; the minimum supported Rust version; the colcon build;
cross-compilation to `aarch64` and `armv7`; line coverage of at least 90 %; branch and
condition coverage of the safety core, against its exceptions; the safety evidence
(`safety_trace.rs`); the memory budgets and the limits of the bench; the third-party crates
(`cargo deny`); the beginner's guide built and run as written; the `unsafe` budget per crate, which only goes
down (`tools/unsafe_budget.sh`); one way to do each thing (`tools/one_way.sh`); uses of
internals from the command line, which only go down (`tools/public_api.sh`); the count of
system calls on the data path; the reproducible build; that [formats.md](formats.md)
matches the header of the C interface, and that the layout of the C interface only adds
within 1.x; and the pages of Crom Manager. Every week, Miri and `cargo fuzz`.

### 26.4 Things not to do

- Do not present CROM, in code, comments, documentation or messages, as competing with or
  replacing ROS or ROS 2. It is part of that ecosystem.
- Do not put Zenoh, or any network library, in a component's process.
- Do not add a dependency lightly: the core has one vendored third-party crate, it builds
  without network, and it must build with what the ROS buildfarm provides (D-30).
- Do not make anything local depend on the daemon.
- Do not add a callback, a queue serviced by an executor, or a wait inside a step.
- Do not add polling where an event exists.
- Do not put logic in a binding, or a second implementation of something the core has.
- Do not read below the public API from a tool: the files and pages of a domain and the
  mailbox of the daemon are not interfaces, and change without notice.
- Do not retry a flaky test into passing.

## Appendix A. Index of decisions

Where each decision is described. The first column of sections lists those whose heading
names the decision (its main description); the second, other sections that rely on it.
When you add a decision, add its row.

| Id | Described in | Also relevant in |
|---|---|---|
| D-1 | 4.3 The daemon is out of the data path; 19.1 The daemon is out of the data path and nobody depends on it; 19.2 What `cromd` does and does not do | 2.6, 3.6, 4.5, 5, 5.1, 5.3, 8.10, 8.18, … |
| D-2 | 4.4 Zenoh only in the gateway; 13.4 Zenoh only in the gateway, one session per machine; 19.2 What `cromd` does and does not do | 3.6 |
| D-3 | 5.1 The model: a domain directory, topics as sets of single-writer slots; 5.3 One segment per writer, read-only for everybody else; 5.4 The pin/publish protocol | 2.6, 3.6, 5.5, 5.11, 8.16, 15.1, 16.16, 17.8, … |
| D-4 | 5.8 The memory model of slots |  |
| D-5 | 6.2 `get()` returns a reference valid until the next read of that port | 5, 5.2 |
| D-6 | 6.6 Freshness is a contract, not a manual check | 2.6, 3.6, 5, 5.2, 5.16, 6.5, 8.1 |
| D-7 | 6.7 The per-cycle snapshot | 3.6, 5, 6.2, 8.1 |
| D-8 | 7.1 The source is ROS's `.msg`, `.srv` and `.action`, unchanged | 3.6 |
| D-9 | 7.2 One generator, `crom-idl`, written in Rust | 3.6, 7.5 |
| D-10 | 7.3 The type hash is that of ROS 2 | 2.6, 3.6, 5.1 |
| D-11 | 11.1 The tension between static and dynamic, and the common rule; 11.2 The system file: `crom.system.yaml` | 17.1, 25.3 |
| D-12 | 11.1 The tension between static and dynamic, and the common rule; 11.3 A program says what it declares: `--crom-describe` | 25.3 |
| D-13 | 13.2 The `rmw_zenoh` wire protocol; 13.9 QoS | 13.1, 13.17, 19.2 |
| D-14 | 13.5 Always visible, lazy on the data | 13.1, 13.17, 19.2, 19.7 |
| D-15 | 12.1 Full ROS naming |  |
| D-16 | 15.1 The rule: a language is a thin layer over the core; 15.2 The C interface: `libcrom_c` and `crom-sys`; 15.3 Versioning of the C interface; 15.12 Adding a new language | 15.6, 18.14 |
| D-17 | 17.4 Pixi is the development environment; colcon is the build |  |
| D-18 | 17.1 A CROM package is a normal ROS package | 25.1 |
| D-19 | 17.7 The core is designed for the small machine |  |
| D-20 | 13.3 The protocol layer is CROM's own implementation | 2.5, 25.1, 25.3 |
| D-21 | 5.2 An own store | 2.5, 5.3, 25.1, 25.3 |
| D-22 | 23.2 Why a real application is the main testbed | 25.3 |
| D-23 | 7.4 What is in memory: CDR | 25.3 |
| D-24 | 13.10 Target distributions: Rolling, Lyrical and Jazzy | 25.1, 25.3 |
| D-25 | 10.1 Two clocks with separate roles | 3.6, 6.5, 6.10, 10.4 |
| D-26 | 10.2 The domain clock is a page of the store | 3.6 |
| D-27 | 10.10 One time for every machine of the domain | 6.6, 10.3, 11.2, 11.10, 19.2, 20.2, 20.8 |
| D-28 | 10.9 Data from ROS 2 nodes with another clock; 13.12 Time shared with ROS 2 | 6.6, 10.4, 13.6, 22.8, 25.2 |
| D-29 | 16.18 No code enters without tests that can fail; 16.20 What a change must check | 3.5, 5.13, 7.13, 18.14 |
| D-30 | 17.3 How the core is built, and how another package uses its crates; 17.6 The workspace builds with what the buildfarm has | 7.2, 15.2, 15.6, 15.8, 15.12, 16.1, 16.16, 17.10, … |
| D-31 | 17.7 The core is designed for the small machine; 17.9 Embedded: the `microm` profile | 5.2, 5.10, 5.17, 16.1, 16.6, 17.12, 19.14 |
| D-32 | 17.8 Three levels of platform support; 17.9 Embedded: the `microm` profile | 17.12 |
| D-33 | 17.6 The workspace builds with what the buildfarm has | 16.1, 16.4, 16.16, 25.3 |
| D-34 | 5.6 The last value persists; 7.4 What is in memory: CDR |  |
| D-35 | 16.1 The crates and what may depend on what; 17.2 The ROS packages of the repository; 17.10 Distribution channels |  |
| D-36 | 12.4 Remapping from the component's own code |  |
| D-37 | 12.10 Declared remap alternatives for critical components | 25.3 |
| D-38 | 5.1 The model: a domain directory, topics as sets of single-writer slots; 5.5 Several writers per topic | 4.5, 5.3, 5.11, 11.2, 11.4, 12.4, 22.7, 25.3 |
| D-39 | 17.3 How the core is built, and how another package uses its crates | 17.2, 25.3 |
| D-40 | 6.3 Two ways of using a topic: state and events | 5 |
| D-41 | 19.8 Tools that read the store rather than take part in it; 19.9 The `crom` commands | 19.2, 22.1 |
| D-42 | 9.1 Every component has a life cycle, compatible with ROS 2's; 9.8 No own states: the life cycle stays the one of ROS 2 | 8.1, 8.4 |
| D-43 | 7.2 One generator, `crom-idl`, written in Rust; 7.7 Generated types per language; 15.2 The C interface: `libcrom_c` and `crom-sys`; 15.4 Errors across the boundary | 15.1, 18.14, 25.3 |
| D-44 | 21.1 Paying at connect time, and what is on by default; 21.2 Levels and threat table | 11.2, 12.8, 21.10, 22 |
| D-45 | 7.7 Generated types per language; 15.7 Ada; 15.12 Adding a new language | 25.3 |
| D-46 | 8.1 What the user writes and what the core does; 8.2 The cycle; 8.3 Real-time cycles and priority derived from the deadline; 8.4 The state of every cycle is visible from outside | 11.6, 22.11 |
| D-47 | 5.9 Ports of a real-time cycle; 5.10 Bounded-time primitives; 22.12 Related mechanisms described elsewhere | 3.6, 5.3, 6.2, 6.5, 6.7, 7.4, 7.6, 8.2, … |
| D-48 | 11.8 Static configuration: the closed, sealed system; 22.12 Related mechanisms described elsewhere | 5.5, 5.10, 11.2, 12.10, 18.14, 19.2, 19.9, 20.2, … |
| D-49 | 8.6 Sequences: several components in one thread, stages with their own rate and transition code; 8.10 Declared global order and activation (D-49, D-49 (2)) | 6.7, 8.1, 8.7, 10.4, 11.2, 11.4, 25.3 |
| D-50 | 8.15 Integrated execution traces | 8.1, 19.8 |
| D-51 | 5.7 History per writer; 6.3 Two ways of using a topic: state and events; 13.11 Logging and `/rosout` | 5.6, 6.10, 13.6, 13.9, 14.2 |
| D-52 | 5.6 The last value persists; 13.8 Services through the gateway; 14.2 Services without callbacks | 6.10, 7.14, 8.1, 9.3, 13.5, 13.17 |
| D-53 | 9.3 The life cycle seen from ROS 2 | 13.17 |
| D-54 | 14.7 Parameters | 4.5, 6.10, 7.14, 8.1, 13.17 |
| D-55 | 14.3 Actions | 6.10, 8.1, 13.17 |
| D-56 | 14.4 Services and actions, easy to use; 14.5 A step waits for nobody | 3.2, 6.5, 6.10, 8.1 |
| D-57 | 14.9 TF: a buffer per component that asks | 4.5, 6.10, 8.1, 13.17, 23.3 |
| D-58 | 14.13 Record and replay | 6.10, 13.17, 13.18 |
| D-59 | 10.2 The domain clock is a page of the store; 10.4 What follows which clock; 10.5 The epoch, and telling code that time started again | 4.5, 5.1, 6.5, 6.10, 8.2, 8.20, 14.13, 23.3 |
| D-60 | 14.8 ROS 2 parameter files | 4.5, 6.10, 10.2, 13.9, 23.3 |
| D-61 | 5.4 The pin/publish protocol; 5.8 The memory model of slots; 14.6 Clients per service, and the memory of the library's services |  |
| D-62 | 10.7 Lockstep and bit-exact replay; 10.8 Lockstep with Gazebo: the simulator waits for CROM (D-62 (2)) | 6.7, 6.10, 8.6, 8.20, 9.7, 10.2, 10.3, 14.10, … |
| D-63 | 7.5 One way for interfaces: generated once, in a package that installs them; 17.2 The ROS packages of the repository | 7.6 |
| D-64 | 8.5 A component with several cycles | 4.5, 8.7, 9.4, 23.4 |
| D-65 | 8.6 Sequences: several components in one thread, stages with their own rate and transition code | 4.5, 10.4, 23.4 |
| D-66 | 8.6 Sequences: several components in one thread, stages with their own rate and transition code | 4.5, 23.4 |
| D-67 | 23.2 Why a real application is the main testbed | 25.3 |
| D-68 | 9.4 Several components of a process with one life cycle; 23.7 The group life cycle | 8.7, 9.8, 13.13, 22.4, 23.4 |
| D-69 | 13.14 Pointer names as in `rclcpp` |  |
| D-70 | 17.4 Pixi is the development environment; colcon is the build; 17.5 Repositories, layout and CI; 17.10 Distribution channels | 17.2 |
| D-71 | 9.5 Group life cycle: each follower brings its own code; 23.7 The group life cycle | 9.1, 9.4, 9.8, 23.4 |
| D-72 | 10.3 The clock is given by whoever has it; 13.12 Time shared with ROS 2 | 4.5, 10.2, 11.2, 13.6, 13.17, 19.2, 19.9 |
| D-73 | 12.2 Namespaces and node names from the command line | 23.6 |
| D-74 | 19.11 `crom graph`, the live map of the system | 19.9 |
| D-75 | 11.2 The system file: `crom.system.yaml`; 20.1 Goal and scope (§12, D-75); 20.3 The steps of `crom deploy`; 20.7 Room on the robot, long steps, and the deploy lock | 17.4, 19.1 |
| D-76 | 20.6 Where packages are built: `build_on`; 20.7 Room on the robot, long steps, and the deploy lock | 11.2, 17.4, 17.7, 20.2, 20.12 |
| D-77 | 21.1 Paying at connect time, and what is on by default; 21.3 What crosses the machine boundary, per topic; 21.4 Mutual TLS with CROM's own authority, shared with ROS 2 nodes; 21.5 Access rules per machine | 11.2, 11.3, 12.8, 13.6, 13.18, 19.2, 19.9, 19.11, … |
| D-78 | 11.2 The system file: `crom.system.yaml`; 11.3 A program says what it declares: `--crom-describe`; 11.4 `crom check`: whether the system fits together; 11.5 `crom check --live` | 8.1, 8.17, 14.7, 19.9, 20.2 |
| D-79 | 12.3 Remap rules at start-up; 12.5 Live remapping from outside: the control page; 12.9 The remapping API in each language | 11.2, 19.9 |
| D-80 | 8.18 Scheduling of `cromd` as it relates to real time; 19.5 Scheduling of `cromd`; 20.5 The systemd units | 5.10, 11.2, 11.4, 19.2, 20.2, 23.8 |
| D-81 | 12.8 Rewiring components of other machines; 19.6 The daemon mailbox: internal and versioned; 21.5 Access rules per machine | 11.2, 19.2, 19.9, 19.12 |
| D-82 | 8.13 Reaction to missed deadlines and stale inputs: `on_miss`, `on_stale` | 6.6, 8.1, 8.2, 8.4, 9.1, 9.7, 10.4, 11.6, … |
| D-83 | 12.7 Hot remapping of services and actions | 14.2 |
| D-84 | 5.8 The memory model of slots; 14.6 Clients per service, and the memory of the library's services |  |
| D-85 | 5.8 The memory model of slots; 5.9 Ports of a real-time cycle | 5.3, 5.7, 7.9, 8.3, 11.3, 11.4, 11.7, 11.8, … |
| D-86 | 6.4 `get` and `drain` are two separate reads | 5, 6.7, 6.10, 8.2 |
| D-87 | 8.7 Activities: owned ports, CROM's threads, one barrier, loops; 8.8 `Shared` and `Mailbox`: cooperation between activities without locks | 4.5, 5.4, 5.9, 6.1, 6.6, 6.10, 8.2, 8.5, … |
| D-88 | 12.9 The remapping API in each language; 15.1 The rule: a language is a thin layer over the core; 15.5 Everything in the core: what the language libraries used to do; 16.13 Mechanism I: the boundaries between core, C interface, languages and command line | 3.4, 7.2, 8.1, 13.11, 14.1, 15.2, 16.1, 16.11, … |
| D-89 | 16.16 Safe Rust: the minimum `unsafe`, enclosed and counted; 16.20 What a change must check | 3.5, 5.2, 5.11, 13.3, 15.2, 16.1, 16.4, 16.13, … |
| D-90 | 14.12 `crom tf`: watching and touching TF from the command line | 19.9 |
| D-91 | 9.6 Transition code that fails | 9.1 |
| D-92 | 10.6 `crom::Time` and `crom::Duration` | 23.4 |
| D-93 | 7.6 C++ types next to those of ROS 2; 13.13 Living with ROS 2 in the same program | 8.11, 9.8, 11.4, 11.10, 15.6, 15.9, 23.4, 24.3, … |
| D-94 | 7.12 Generic ports: data of a type known only by name; 13.15 Hardware that only speaks DDS: `crom_dds_bridge`; 17.2 The ROS packages of the repository; 18.7 Types and generic ports: `crom::types` | 2.4, 6.10, 13.2 |
| D-95 | 19.12 Seeing and operating a distributed system without doing anything special | 8.15, 9.8, 13.6, 13.16, 15.10, 19.2, 19.3, 19.7, … |
| D-96 | 16.7 Mechanism C: waiting is done on bells, not by polling; 19.4 `cromd` sleeps until something changes | 3.3, 17.7, 19.7 |
| D-97 | 19.13 `crom shell`, `crom env`, `crom run`: a terminal that sees the robot | 13.17, 19.9, 21.4 |
| D-98 | 8.9 `Guarded<T>`: large state shared between activities, without priority inversion | 6.10, 8.4, 8.7, 8.15, 8.17, 11.3, 11.4, 11.10, … |
| D-99 | 8.17 Analysis before running (pointer to D-99); 11.5 `crom check --live`; 11.6 Schedulability: does it fit the machine? | 8.1, 8.2, 8.9, 8.10, 8.13, 8.19, 11.2, 11.3, … |
| D-100 | 13.8 Services through the gateway |  |
| D-101 | 10.5 The epoch, and telling code that time started again | 22.4, 22.9, 22.10, 23.4, 23.8 |
| D-102 | 11.7 Parameters and memory, checked before running | 11.2, 11.3, 14.7 |
| D-103 | 8.19 Time partitioning: enforced CPU budgets; 22.11 Time partitioning | 8.3, 11.2, 11.6, 22.2, 25.2 |
| D-104 | 8.14 A step that never ends; 22.5 Requests that time out and steps that never end | 8.2, 8.3, 8.4, 11.5, 22.2, 22.3, 22.9, 22.10 |
| D-105 | 21.5 Access rules per machine; 22.3 System modes | 8.13, 8.14, 8.15, 9.1, 9.7, 9.8, 11.2, 11.4, … |
| D-106 | 22.10 Fault injection: `crom fault` | 10.12, 11.2, 11.8, 19.9, 19.14, 20.2, 22.2, 22.9 |
| D-107 | 18.2 User commands: `crom-<name>`; 18.14 What a contribution must check; 19.9 The `crom` commands; 19.10 Versioned `--json` answers, one shape per answer | 18.1, 18.12 |
| D-108 | 9.2 A request that expires is withdrawn or known to be in progress; 22.5 Requests that time out and steps that never end | 8.4, 15.10, 19.9, 22.1, 22.2, 22.3, 22.4 |
| D-109 | 22.9 The black box | 8.15, 11.2, 11.4, 11.8, 11.10, 18.9, 19.2, 19.9, … |
| D-110 | 6.9 Integrity of what is read; 22.8 End-to-end integrity | 5.8, 5.11, 6.5, 6.6, 10.9, 11.2, 11.3, 11.4, … |
| D-111 | 22.7 Redundancy: voting replicas and hot standby | 22.2 |
| D-112 | 20.5 The systemd units; 22.6 Supervised restart | 8.13, 8.14, 9.1, 9.7, 11.2, 11.4, 19.2, 19.9, … |
| D-113 | 5.11 Sealed memory: nobody else can write what a process writes; 21.8 Sealed memory, as a pointer; 22.12 Related mechanisms described elsewhere | 2.6, 5.3, 11.4, 11.8, 16.16, 17.8, 19.1, 20.8, … |
| D-114 | 5.15 The format of the store and its version; 17.11 What is released is what was built; 21.9 Supply chain: what runs on the robot is what was built; 22.12 Related mechanisms described elsewhere | 8.4, 11.8, 15.8, 15.12, 16.2, 17.5, 18.2, 19.9, … |
| D-115 | 5.14 Heavy data and zero copy; 13.7 Cost of the gateway; 19.2 What `cromd` does and does not do | 13.4, 13.6, 16.1, 19.7, 25.3 |
| D-116 | 5.12 Files written atomically, in one place; 16.4 Where each thing lives; 16.8 Mechanism D: the files of a domain have one registry, one writer and one sweep | 16.2 |
| D-117 | 10.10 One time for every machine of the domain | 18.8 |
| D-118 | 15.3 Versioning of the C interface; 16.1 The crates and what may depend on what; 16.2 One way to do each thing: the rule; 16.3 The guard: `tools/one_way.sh` | 3.4, 5.12, 10.1, 10.6, 10.11, 15.1, 15.2, 15.5, … |
| D-119 | 12.10 Declared remap alternatives for critical components | 11.2, 11.4, 11.8, 25.3 |
| D-120 | 7.7 Generated types per language; 15.4 Errors across the boundary; 15.8 TypeScript; 15.12 Adding a new language | 3.6, 7.10, 8.16, 15.13, 18.5, 18.13, 18.14 |
| D-121 | 22.4 Modes for an adaptation manager | 8.13, 9.2, 11.2, 15.10, 22.2, 22.3 |
| D-122 | 14.11 TF when the publisher of a frame changes |  |
| D-123 | 15.10 Observing and managing other components from the C interface; 18.5 The system view: `crom::system` | 9.1, 9.8, 14.5, 15.8, 18.14 |
| D-124 | 8.11 Scheduled loops in a ROS 2 program, without a component; 13.13 Living with ROS 2 in the same program | 9.3, 10.6, 13.5, 13.17, 25.1 |
| D-125 | 7.11 The type registry and `crom::types`; 7.12 Generic ports: data of a type known only by name; 10.12 The clock as an API; 14.14 Formats as a library, and the extensions repository | 3.4, 6.10, 7.10, 8.15, 14.12, 15.1, 15.8, 15.10, … |
| D-126 | 15.7 Ada; 15.11 The parity rule | 18.14 |
| D-127 | 12.6 A multi-port remap is whole or nothing, also when answering | 9.2, 12.11 |
| D-128 | 5.14 Heavy data and zero copy; 6.8 Views without copy, and writing once from Python; 7.6 C++ types next to those of ROS 2; 7.8 `wstring` | 15.6, 15.7, 15.8, 25.3 |
| D-129 | 8.12 Starting and stopping: `init`, `ok`, `why` | 8.1, 13.13, 15.1, 15.2, 15.4, 15.5, 15.7, 15.8, … |
| D-130 | 6.1 The shape of the API | 15.7, 15.11 |
| D-131 | 5.18 The data path only moves data | 3.6, 13.7, 13.9, 19.16 |
| D-132 | 13.9 QoS | 5.16 |
| D-133 | 13.15 Hardware that only speaks DDS: `crom_dds_bridge` | 24.3 |
| D-134 | 19.16 The forwarder runs on the processor of its writer | 5.18, 13.7 |
| D-135 | 19.17 `cromd` reads the records only when something changes | 19.4, 19.16 |
| D-136 | 15.14 Simplicity, group B: what a beginner writes, the same in every language | 7.5, 8.2, 9.6, 15.13 |
| D-137 | 22.14 Evidence for certification | 1.3, 16.18, 16.19, 22.2, 22.13, 26.2 |
| D-138 | 22.15 Confidence in the tools | 7.13, 11.4, 11.10, 22.2, 22.13 |
| D-139 | 8.22 Nothing unbounded in a real-time step, and what the analysis assumes is watched | 3.6, 5.10, 8.2, 8.3, 8.9, 8.17, 11.6 |
| D-140 | 21.11 Who may do what, and who did what | 13.19, 18.13, 19.9, 19.15, 21.5 |
| D-141 | 20.12 Only the packages the robot lacks are sent | 20.1, 20.3, 20.4, 20.6, 20.7, 21.9, 24.3 |
| D-142 | 16.21 A domain is made only by whoever joins it | 16.8 |
| D-143 | 8.15 Integrated execution traces | |
| D-144 | 8.21 Triggers between stages | 23 |
| D-145 | 8.8 `Shared` and `Mailbox`: cooperation between activities without locks | 8.9 |
| D-146 | 9.10 Reading and freezing the whole configuration | 11.7 |
| D-147 | 9.9 Reconfiguring without taking the loops down | 8.6, 9.5 |
| D-148 | 10.3 The clock is given by whoever has it | 25 |
| D-149 | 19.15 Crom Manager: the operator's console in a browser | 2, 12, 15, 18.2, 19.9, 19.10, 19.11 |
| D-150 | 8.9 `Guarded<T>`: large state shared between activities, without priority inversion | 11.6 |
| D-151 | 18.5 The system view: `crom::system` | 11.4, 15.10 |
| D-152 | 5.9 Ports of a real-time cycle | 5.5 |
| D-153 | 20.7 Room on the robot, long steps, and the deploy lock | 19.15 |
| D-154 | 19.18 Usage: what the system costs, live, on every machine | 19.15, 19.12 |
| D-156 | 8.23 Triggers by data: a stage runs as soon as new data comes | 8.21, 8.10 |
| D-157 | 15.15 Components written as classes | 3.2, 8.11, 9.3, 15.14 |
| D-158 | 19.19 The picture of a machine, look after look | 19.18, 18.5, 19.15 |
| D-159 | 8.24 Running a component: every activity it made (merged into D-161) | 8.25 |
| D-160 | 15.16 Ports declared empty, connected later | 3.2, 15.15 |
| D-161 | 8.25 One execution model: components, activities, `crom::run` | 8.7, 8.11, 8.21, 8.23, 15.15, 15.16, 3.2 |
| D-162 | 8.26 Waking on the data of ports a step does not own | 8.23, 8.25 |
| D-163 | 8.27 What the bindings did by themselves, in the core | 8.25, 15.5 |
| D-164 | 8.28 A bench that takes CROM to its limits | 8.27, 16 |
| D-165 | 8.29 A writer that moves keeps what it kept | 8.28 |
| D-166 | 6.12 A value is accepted whole, or not at all | 5.16, 6.6, 6.9, 10.4 |
| D-167 | 11.11 One execution contract, from the code to the verdict | 8.25, 11.3, 11.4, 11.6, 11.9 |
| D-168 | 8.30 What watches never fails in silence | 8.9, 10.2, 22.3 |
| D-169 | 20.13 A deploy is a transaction, and the operator is told the truth | 17.11, 20.3, 20.4 |
| D-170 | 5.19 Who joins is prepared off the real-time thread | 5.4, 5.10, 8.26, D-47 |
| D-171 | 14.15 Each client its own answers, and nothing lost in silence | 14.2, 14.3, 14.6, 5.6 |
| D-172 | 22.16 What 1.0 promises for safety, and how a safety function is integrated | 22.3, 22.8, 22.14, D-166, D-168 |
| D-173 | 16.22 Tested from what the user wants, in every combination | 16.20, D-164, D-166, D-167 |
| D-174 | 8.31 A component says how it runs | 8.25, D-157, D-173 |
| D-175 | 13.20 What crosses machines is lost only where it is counted (proposed) | 13.x, D-171, D-164 |

# Safety manual

For the engineer who builds a safety-related robot system with CROM. It says what CROM
guarantees, what the system around it must make true, what CROM detects and how soon, what
it does not detect, and how to configure a system for safety. The evidence behind each
statement (hazards, failure modes, requirements, the code and the tests of each) is in the
[safety analysis](safety-analysis.md).

The reference is IEC 61508-3, with SIL 2 as the target of the evidence. CROM is designed to
be certifiable and does not claim a certificate: the safety case of a system is made by
whoever builds it, for its own hazards and under its own standard (ISO 13849, ISO 10218,
ISO 13482 or another). This manual and the analysis are what CROM contributes to it.

## What CROM is in a safety system

CROM is a software element that moves data between the components of a robot, runs their
cycles on time and watches them. Its **safety core** is the shared-memory store
(`crom-shm`), the cycle and its ports, the modes and the supervised restart (in `crom`), and
the C interface that every language other than Rust goes through (`crom-sys`). The daemon
`cromd` is not in the data path: components keep exchanging data without it, and every
cycle sees when it is gone. The network, the gateway to ROS 2 and the tools are outside the
core.

CROM does not judge what components compute. It guarantees that a value arrives whole, from
the writer it says, not damaged, not older than declared, and that a component that stops,
falls behind or dies is seen and reacted to as declared.

## Assumptions of use

What the system must make true. Each one has its identifier in the
[analysis](safety-analysis.md#assumptions-of-use), with the failure modes it controls.

| Id | Assumption | How to meet it |
|---|---|---|
| AoU-1 | Every process of a domain runs as one user, and no process that is not trusted runs as that user. | One user for the robot software; nothing else runs as it. See the [threat model](threat-model.md). |
| AoU-2 | Linux 5.1 or newer, so that memory can be sealed; `kernel.yama.ptrace_scope` is 1 or more. | `crom doctor` says whether memory is sealed. Declare `closed: true` to require it. |
| AoU-3 | Topics that carry safety data declare integrity when a change of memory outside any bug is a concern. | `integrity:` in the system file ([deploy](deploy.md#checked-messages-integrity)). |
| AoU-4 | Real-time cycles run on a `PREEMPT_RT` kernel, as a user allowed to lock memory and to take real-time priorities. | `ulimit -l unlimited` and `ulimit -r` high enough (`crom doctor` checks the real-time limit); a cycle that requires real time refuses to start otherwise. |
| AoU-5 | No safety function depends on data that crosses the network or the gateway to ROS 2. | Keep safety loops on one machine, between CROM components; mark their topics `local`. |
| AoU-6 | Every input of a safety function declares `max_age` and `on_stale`; every safety loop declares its deadline and `on_miss`. | In the code of each component: see [cycles with a contract](features.md#cycles-with-a-contract). |
| AoU-7 | The system declares a safe mode that brings the robot to rest, and rules that lead to it. | `modes:` with `safe:` and `when:` ([deploy](deploy.md#modes-of-the-system-modes)); the safe mode activates a component that stops the robot. |
| AoU-8 | On the robot, components run under systemd as `crom deploy` writes their units. | Deploy with `crom deploy`; do not start safety components by hand. |
| AoU-9 | A program that uses the C interface directly keeps the contract of the header on its handles: none used after it is destroyed, nor from two threads at once unless the header allows it. | Use the bindings of CROM (C++, Python, TypeScript, Ada), which keep it; in C, follow `crom.h`. |
| AoU-10 | The compilers that build a system (Rust, C++, Ada) are chosen and qualified by its integrator. | CROM builds with stable Rust, without nightly features, so a qualified compiler can be used. |

## What CROM detects, and how soon

Each row says who looks, the threshold, how often it looks (the interval of observation: the
worst detection time is the threshold plus that interval plus what the scheduling adds), and
which scheduling it depends on. A mechanism that runs in an ordinary thread (the watcher of a
process, the threads of the daemon) has no bound while real-time tasks that never yield hold
every processor it may run on: on such a system, keep a processor free of real-time work. Times
marked *measured* come from tests on a laptop, not from a proof.

| Fault | Who looks | Threshold | Interval of observation | Depends on | What happens |
|---|---|---|---|---|---|
| An input older than its `max_age`, or with no value | Its own cycle, at the start of every cycle | `max_age` | One period of the cycle | The cycle's own scheduling | The step does not run; `on_stale` after its count |
| A missed deadline | Its own cycle, when the step ends, on the monotonic clock | The deadline | None: at the end of that step | The cycle's own scheduling | Counted; `on_miss` after its count within its window |
| A step that never ends | The watcher of the process (`crom-watch`), an ordinary thread started with the first component; a component whose watcher cannot start is not made | `on_stuck` (by default the longer of 10 deadlines and 1 s) | It sleeps until the next step is due, on the monotonic clock; a set of cycles outside a step is looked at again after its threshold (at least every 50 ms): worst case, the threshold plus that scheduling | Ordinary scheduling: no bound under real-time tasks that never yield on every processor | Said with its cause, in its status page; with `exit`, the process ends and systemd starts it again. A step that ends while it is being said is never left marked stuck |
| A writer that dies | Its lifeline: the daemon is told by the kernel; without it, a reader looks at `/proc` between cycles | The death itself | With the daemon, when the kernel tells; without it, between the reader's cycles | The daemon's threads (ordinary) or the reader's cycle | Readers keep its last value and see it gone; `writers()` and `has_writer()` say so; the `lost` rule of the modes. *Measured*: under 100 ms with the daemon, under 500 ms without it |
| A damaged sample on a topic with integrity | The reader, its CRC-32C when the snapshot is taken | Any mismatch | None: at the snapshot | The reader's cycle | Refused, counted, never decoded; it refreshes nothing |
| A sample past the time its writer said it is good for (`valid_for`) | The reader, when the snapshot is taken | `valid_for` | None: at the snapshot | The reader's cycle | Not given as valid |
| A message lost because a history was full | The reader, a gap in the sequence numbers of its writer | One message | When the next one is read | The reader | Counted; the tools that drain say it |
| The daemon gone or hung | Every cycle, its beat, without a system call | `on_daemon_lost`: 3 s by default, at least 0.5 s | One period of the cycle | The cycle's own scheduling | Said, and said again when it is back; or the declared reaction |
| A component that falls (a reaction left it inactive or unconfigured, its process died) | The restarts of the daemon, from its status page and its lifeline | The fall itself | When the page changes or the kernel tells | The daemon's threads (ordinary) | Put back up to `max` times within `within`; then lost, and the modes react |
| A rule of the modes whose input cannot be read (the board of components, a topic) | The modes of the daemon | — | At each look of the modes | The daemon's threads (ordinary) | Unknown for that rule only, the others still looked at; by default the mode is kept and it is said (`crom mode`), or the rule acts (`on_unknown: act`) |
| A thread of the daemon (modes, restarts) that ends without being asked, or cannot start | The daemon's loop; its start is a handshake | — | At each look of the daemon | The daemon's main thread | Said, and started again (the modes are retried every second) |
| A change of mode that fails or runs out of time | The modes of the daemon, step by step | `within` of the modes | Each step of the change | The daemon's threads (ordinary) | The fallback, then the safe mode; what was reached and what is missing is said |
| A source of time that stops in the middle of a write, or whose lock cannot be asked | Every reader of the clock | 100 ms | None: the reader sleeps on the word the source wakes | The source's scheduling | The reader keeps its last reading with its age (time goes on at its pace, no jump); only a source known dead hands the clock to the system |
| A panic in the middle of an update of a guarded state | The guarded state itself | The panic | None: at once | — | Poisoned: every use is refused (`Poisoned`) until its owner recovers it |
| Memory of a writer written or truncated by another process of the user | Prevented: read-only mappings and sealed memory | — | Before it happens | — | Refused by the kernel |
| A segment of another format, name or type, or cut short | Checked when it is opened | — | At once | — | Refused; a process of another store format does not join |

## What CROM does not detect

- **A wrong value written correctly.** CROM carries what a component publishes; whether it is
  right is the component's affair. Plausibility checks belong to the application.
- **A writer that keeps publishing within its `max_age` but too slowly for the system.**
  Declare `max_age` from what the loop needs, not from what the writer does.
- **A process of the same user that means harm** (AoU-1).
- **Faults of the kernel or the hardware**, beyond what the integrity check of a topic sees.
- **Overruns of a step that does not end late.** Budgets are watched and counted, not
  enforced: a real-time step that runs too long can delay steps of lower priority on its
  processor. `crom check` proves that the declared budgets fit; enforcing them is designed
  for after 1.0.
- **Lateness on a clock that is not the system's.** With a simulator or a recording driving
  the time, deadline reactions do not apply.
- **Data from outside the machine** as a safety input (AoU-5).

## Configuring a system for safety

In the code of each safety component, in its schedule and its ports (see the API page of
each language):

- `max_age` on every safety input, with `on_stale`; a deadline and `on_miss` on every safety
  loop; `on_stuck` with `exit` (AoU-6).
- Real time required where a loop needs it (AoU-4): its ports become fixed, and an unbounded
  type needs a declared `capacity` ([memory of a topic](memory.md#fixed-for-real-time)).
- `local` on the options of safety topics (AoU-5).

In `crom.system.yaml` ([deploy](deploy.md)):

- `closed: true`, and a seal made with `crom check --seal`: only what was verified runs,
  memory must be sealed, and nothing is rewired
  ([sealed system](features.md#a-sealed-system-only-what-was-verified-runs)).
- `integrity:` and `valid_for:` for the topics of safety data (AoU-3).
- `modes:` with a safe mode and the rules that lead to it (AoU-7), and `restart:` for what may
  be put back.
- `blackbox:`, so that what happened before a failure is kept.
- `crom check` before every deploy; with modes declared, `crom deploy` does not skip it.

## Tools

Three tools of CROM make what runs in a system or verify it. Each is trusted for a reason that
is checked in every test run; the [analysis](safety-analysis.md#tools) lists them with their
tests.

| Tool | Class (IEC 61508-3) | Why it can be trusted | What is left to the integrator |
|---|---|---|---|
| `crom generate` | T3: its code runs in the system | What it makes is checked against ROS 2 itself, in every language: the bytes rclpy writes for every type of its packages are decoded to the values ROS 2 put in, and those values are encoded to those bytes; every type carries the hash ROS 2 gives it; made twice, its code is the same to the byte | Types of other packages: generate them, and check them against ROS 2 the same way (`tools/gen_cdr_fixtures.py`) |
| `crom check` | T2: it may let an error through | Every rule it applies is shown by a test that makes its error happen in a system otherwise right, and a system without errors gives no finding ([its rules](safety-analysis.md#rules-of-crom-check)) | What it cannot see from declarations: run `crom check --live` on the running system, and measure the worst case of each step (`crom_bench_wcet`) |
| `crom deploy` | T3: it puts on the robot what runs | Every release is signed; the daemon checks its fingerprint each time it starts, and with rigor refuses one that does not match | Keep the key of the authority safe |

The compilers that build a system are the integrator's to choose and qualify (AoU-10).

## How the evidence is kept

- Every requirement in the [analysis](safety-analysis.md) is verified by tests that say so,
  and a test of CROM fails when a hazard, an unsafe control action or a failure mode is left
  without control, when a requirement has no test, or when the code or a test it cites is
  gone. The analysis is written from the data, never by hand.
- Every branch and every condition of the safety core is taken both ways by a test, or is
  excused one by one in the [analysis](safety-analysis.md#coverage-exceptions): an
  interleaving with the tests that show it, an error of the system that a test cannot cause,
  a check that cannot fail while the rest holds, or code run in a process the measure does
  not see. The CI measures it on every change (`tools/coverage_core.sh`). The compiler no
  longer measures MC/DC; this condition coverage is what stands for it.
- The lock-free structures of the store are checked against a reference model and, for every
  interleaving, with `loom`; parsers are fuzzed; the data path is shown to reserve no memory
  and to make no system call.
- Unsafe Rust is confined to three crates and counted against a budget that only goes down.
- Builds are reproducible, with an SBOM, and releases are signed.
- Every change is reviewed, passes the test batteries of the project (including a navigation
  stack in simulation) and the CI.

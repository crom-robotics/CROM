# Safety manual

For the engineer who builds a safety-related robot system with CROM. It says what CROM
guarantees, what the system around it must make true, what CROM detects and how soon, what
it does not detect, how to configure a system for safety, and how to integrate a safety
function with it. The evidence behind each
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

What the system must make true, and how each assumption is covered: verified by `crom check`
before anything runs (*check*), refused or warned by `crom deploy` through `crom doctor`
before it starts (*deploy*), enforced by the runtime while it runs (*runtime*), or left to
the integrator because no tool can tell (*integrator*). An assumption that is partly the
integrator's is never a pass of a tool: the last column says what happens when it does not
hold. The identifiers of the evidence (requirements SR-n, rules of `crom check` CK-n, and the
tests) are in the [analysis](safety-analysis.md#assumptions-of-use), which is written from
`safety/assumptions.yaml` and checked in every test run.

| Id | Assumption | Covered by | How | When it does not hold |
|---|---|---|---|---|
| AoU-1 | Every process of a domain runs as one user, and no process that is not trusted runs as that user. | runtime, deploy, integrator | Runtime: the store is open only to its user (0700, 0600); the memory of a writer is read-only for every other process and sealed (SR-9). Deploy: `crom doctor` warns when `kernel.yama.ptrace_scope` is 0. Integrator: one user for the robot software, nothing untrusted under it ([threat model](threat-model.md)). | A process of the same user can read every topic, fill the shared memory, kill or stop components and bypass the library, the seal included. Nothing in CROM detects it. |
| AoU-2 | Linux 5.1 or newer, so that memory can be sealed; `kernel.yama.ptrace_scope` is 1 or more. | deploy, runtime | Deploy: `crom doctor`, which `crom deploy` runs first, fails a `closed: true` system on a kernel that cannot seal, and warns otherwise. Runtime: the store seals every writer's memory when the kernel can; a reader then refuses memory without its seals (SR-9). | The memory of a writer is a file any process of the user can write: only integrity (AoU-3) sees a change. A process started by hand skips the doctor. |
| AoU-3 | Topics that carry safety data declare integrity when a change of memory outside any bug is a concern. | check, runtime, integrator | Check: the declarations agree (CK-7, CK-8, CK-9, CK-25). Runtime: a CRC-32C per sample, refused when it does not match (SR-12). Integrator: choosing the topics, with `integrity:` ([deploy](deploy.md#checked-messages-integrity)). | A changed bit is read as a valid value; only freshness is still checked. Services and actions carry no check yet (design 22.8). |
| AoU-4 | Real-time cycles run on a `PREEMPT_RT` kernel, as a user allowed to lock memory and to take real-time priorities. | runtime, deploy, check, integrator | Runtime: a cycle that requires real time gets priority, processor, locked memory and stack before its first step, or does not start (SR-23). Deploy: `crom doctor` fails when the real-time limit is below what a process asks. Check: `crom check --live` warns of a cycle that starts later than the declared jitter (CK-75). Integrator: the `PREEMPT_RT` kernel and the tuning of the platform, which no tool of CROM checks. | Without `PREEMPT_RT` the latency of a cycle has no bound, and the response times of `crom check` rest on a jitter the kernel does not keep. |
| AoU-5 | No safety function depends on data that crosses the network or the gateway to ROS 2. | runtime, check, integrator | Runtime: a port declared `local` is neither sent to nor fed from the network. Check: a chain across machines is not proven unless the network is in it (CK-32). Integrator: safety loops between CROM components of one machine, their topics `local`. | Data across the network can be late, lost, or sent by anyone on it without `security: on`; a ROS 2 node cannot add integrity, and `valid_for` is not applied by readers on other machines. |
| AoU-6 | Every input of a safety function declares `max_age` and `on_stale`; every safety loop declares its deadline and `on_miss`. | runtime, check, integrator | Runtime: no step on an input older than its `max_age`; what persists is reacted to as declared (SR-25 to SR-28). Check: each `max_age` and `valid_for` against the period of its writer, the deadlines against the processors (CK-20, CK-22, CK-23, CK-57). Integrator: declaring them ([cycles with a contract](features.md#cycles-with-a-contract)); `crom check` cannot tell a safety input from another and does not demand them. | An input without `max_age` is used whatever its age; with no reaction declared, what persists is only said, at most every 10 s. |
| AoU-7 | The system declares a safe mode that brings the robot to rest, and rules that lead to it. | check, runtime, integrator | Check: the table holds together and its safe mode is there (CK-69); a safe mode that activates nothing is a warning (CK-66). Runtime: a change that fails or runs out of time goes down to the safe mode, saying what was reached (SR-34 to SR-37). Integrator: `modes:` with `safe:` and `when:` ([deploy](deploy.md#modes-of-the-system-modes)), and what the safe mode does physically. | Without modes nothing brings the robot to rest. A safe mode reached is a configuration of the software, not the actuator acknowledged at rest. |
| AoU-8 | On the robot, components run under systemd as `crom deploy` writes their units. | deploy, runtime, integrator | Deploy: a unit per process that starts it again on failure, within its restart policy. Runtime: `on_stuck` with `exit` ends the process of a stuck step (SR-28); a fallen component is put back a bounded number of times (SR-37). Integrator: starting safety components only through `crom deploy`. | A process started by hand that dies stays down: its readers see the writer gone and the modes see it lost. |
| AoU-9 | A program that uses the C interface directly keeps the contract of the header on its handles: none used after it is destroyed, nor from two threads at once unless the header allows it. | runtime, integrator | Runtime: every pointer, text, length and count is checked at the entry of each call, and no panic crosses it (SR-39 to SR-42). Integrator: use the bindings of CROM, which keep the contract; in C, follow `crom.h`. | Undefined behaviour in that process. Other processes keep their memory and see a writer that dies. |
| AoU-10 | The compilers that build a system (Rust, C++, Ada) are chosen and qualified by its integrator. | integrator | CROM declares the oldest Rust it supports (`rust-version`, 1.75) and the CI builds it with that stable compiler, without nightly features, so a qualified compiler can be used. | An error of the compiler reaches the binary unseen. |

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
| A sample that cannot be decoded, or whose local header (write time, `valid_for`, writer) is damaged | The reader, when it takes the sample (a cycle's snapshot checks the bytes of an input with `max_age` before accepting them) | Any | None: at the snapshot | The reader's cycle | Refused and counted (`refused`); the input keeps what it had, with its own expiry: an expired value never comes back |
| A sample stamped ahead of the clock of the domain | The reader, when it accepts the sample | More than the clock's uncertainty (zero on one machine) | None: at the snapshot | The reader's cycle | Kept, never fresh (`InvalidTime`, counted): a cycle with `max_age` is held |
| A sample past the time its writer said it is good for (`valid_for`) | The reader, when the snapshot is taken | `valid_for` | None: at the snapshot | The reader's cycle | Not given as valid |
| A message lost because a history was full | The reader, a gap in the sequence numbers of its writer | One message | When the next one is read | The reader | Said with the next message of that writer (`lost`), counted by the input (`lost()`), shown by `crom ps` (`LOST`); a client is told the answers it lost, and the requests its server lost, by an error `Lost` |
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

- `closed: true`, and a seal made with `crom check --seal`: only the components, ports, types and contracts that were checked run,
  memory must be sealed, and nothing is rewired
  ([sealed system](features.md#a-sealed-system)).
- `integrity:` and `valid_for:` for the topics of safety data (AoU-3).
- `modes:` with a safe mode and the rules that lead to it (AoU-7), and `restart:` for what may
  be put back.
- `blackbox:`, so that what happened before a failure is kept.
- `crom check` before every deploy; with modes declared, `crom deploy` does not skip it.

## Integrating a safety function

CROM 1.0 is the middleware of nominal control with verified contracts. It is not the safety
path: a safety function (a protective stop, a speed and separation monitor, a limit on what an
actuator may do) is external to it, and relies on what CROM checks and says (design 22.16).
The acceptance of a safety path needs hardware that CROM cannot show on a computer: an
independent supervisor, tests with the hardware in the loop, measured stopping times.

### The reference architecture

```
 sensors --> [ CROM components: nominal control ] -- command (valid_for, integrity) --+
                    |                                                                 v
                    | status, modes, writers gone                      [ arbiter: actuator driver ] --> actuator
                    v                                                                 ^
             [ independent supervisor: own processor, own time base, own stop path ] -+--> stop (STO, contactor)
```

- **CROM as nominal control.** Perception, planning and control run as CROM components, with
  their contracts declared and checked (AoU-6), and the modes of the system bring the software
  to a safe configuration when a part fails (AoU-7).
- **An arbiter in front of the actuator.** The last element before the actuator applies a
  command only when it is *valid* (decoded, its integrity check passed), *unexpired* (within
  its `valid_for`) and *intact*, and goes to its safe output when there is none. It measures
  time on its own time base, not on a time that the nominal control gives it. It is best a
  process of its own, on a processor without other real-time work, or a drive or
  microcontroller outside the computer. The example `rt_safe_actuator` of `crom_examples` (to
  come, in every language) is an actuator driver that does this as a CROM component, and
  shows where an external watchdog plugs in.
- **An independent supervisor.** It does not share the causes of failure of the nominal
  control: its own processor or controller, its own monitoring of power, a hardware watchdog
  that the arbiter must keep alive, and a stop path that does not ask CROM (safe torque off, a
  contactor). It may read what CROM says (the state of the components, the mode, the writers
  that are gone) as information, never as its only input.

### What CROM gives it

| Mechanism | What it gives the arbiter and the supervisor | Design | Evidence |
|---|---|---|---|
| `valid_for` | A command that expires: counted from its publication on the monotonic clock of the machine, whatever its stamp; it expires even if its writer blocks or dies. A sample that cannot be decoded never brings an expired value back, nor gives it the expiry of another sample; the write time and `valid_for` of a sample are covered by a local header check. A stamp from the future is not fresh. Only CROM readers on the same machine apply it. | 5.16, 6.12 (D-166) | SR-5; tests `a_stale_value_never_comes_back_after_a_sample_that_cannot_be_decoded`, `a_value_keeps_its_own_expiry_when_another_writer_sends_what_cannot_be_decoded`, `a_drain_does_not_hand_out_what_already_expired`, `a_stamp_from_the_future_has_no_age_and_is_never_fresh` (`crom/crates/crom/tests/accepted.rs`) |
| `max_age` and `on_stale` | A step that never runs on an input older than declared, judged on the clock of the domain; after a count of held cycles, the declared reaction. | 6.6 | SR-25, SR-26 |
| Deadline and `on_miss` | A missed deadline counted when the step ends, and reacted to after a count within a window. It is seen after the step: what the step published before is already out. | 8.13 (D-82) | SR-26, SR-27 |
| Modes and the safe mode | A declared table of modes; rules that only go to safer modes; a change that fails or runs out of time goes down to the safe mode, and what was reached is said. Complete on one machine; a change coordinated across machines is after 1.0. | 22.3 (D-105) | SR-34 to SR-37, CK-66, CK-69 |
| Integrity | A CRC-32C per sample of a topic that declares it; a reader refuses what does not match, and it refreshes nothing. Topics only: services and actions carry no check yet. | 22.8 (D-110) | SR-12 |
| Stuck watch and watchers | A step that never ends is seen by a watcher outside it, said with its cause, and with `exit` its process ends so that systemd starts it again. Whatever watches or decides starts with a handshake, or the start is an error; no failure of a watcher is silent. The [detection table](#what-crom-detects-and-how-soon) gives, for each mechanism, its threshold, its interval of observation and the scheduling it depends on. | 8.14, 8.30 (D-168) | SR-28, SR-33, SR-6 |

### What CROM does not give it

- **It is not the safety path.** There is no command lease checked by its receiver, and no
  token of a cycle completed in time: a command published during a step that then misses its
  deadline, or whose process then dies, stays valid for its readers until its `valid_for`
  passes (RT-08). Keep `valid_for` of commands as short as the arbiter can bear. Both are
  after 1.0 (design 22.16).
- **No enforced time partitioning.** Budgets are watched and counted, not enforced (D-103,
  design 8.19 and 22.11): a real-time step that runs away delays everything of lower priority
  on its processor, the stuck watch and the threads of the daemon included, which run with
  ordinary scheduling. Keep a processor free of real-time work, and the arbiter apart.
- **A safe mode is a configuration, not a physical state.** The mode reached says which
  components are active; it does not acknowledge that the actuator is at rest (SAFE-02). The
  arbiter and the supervisor stop the actuator without waiting for a change of mode.
- **Causes common to everything on the computer** (SAFE-05): its power, its kernel and its
  hardware (memory, processors), the resources every process shares (memory, `/dev/shm`,
  processor time), and every process of the same user (AoU-1). A process that dies takes all
  its activities with it. CROM runs on Linux, which is not a certified operating system.
- **Detection times are not fault-tolerant time intervals.** The times marked *measured* in
  the detection table come from tests on a laptop; the interval of a safety function is
  measured on its robot, with its supervisor.

### Commissioning checklist

For each system, signed by whoever is responsible for its safety case:

- [ ] The hazards of the robot are analysed, and each safety function is assigned to a path
      outside CROM: the arbiter, the supervisor, the stop path.
- [ ] Every assumption of use (AoU-1 to AoU-10) is met, and each one that is the integrator's
      is recorded with how.
- [ ] Every command to an actuator declares `valid_for` and `integrity`, and the arbiter is a
      CROM reader on the same machine as its writers (AoU-3, AoU-5).
- [ ] Every safety input declares `max_age` and `on_stale`; every safety loop a deadline,
      `on_miss` and `on_stuck` with `exit` (AoU-6).
- [ ] `modes:` declares a safe mode that activates what stops the robot, and rules for every
      lost component and stale topic that matters (AoU-7).
- [ ] `closed: true`, a seal made with `crom check --seal`, and `crom check` with no errors.
- [ ] `crom doctor` passes on every machine; the kernel is `PREEMPT_RT` (AoU-2, AoU-4).
- [ ] Every component runs as `crom deploy` writes its units (AoU-8).
- [ ] A processor is free of real-time work, and the arbiter runs apart from the nominal
      control.
- [ ] The arbiter goes to its safe output when commands stop, expire, are refused or
      revived, and when its watchdog is not kept alive: each case tested on the robot.
- [ ] The time from each fault to the actuator at rest is measured on the robot, with the
      real supervisor, and is within the interval of its safety function.
- [ ] `blackbox:` is on, so that what happened before a stop is kept.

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

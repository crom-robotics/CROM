# The `crom` command

```
crom ps [--json]                       components and nodes
crom top [--once] [--period S] [--json]  topics, live
crom usage [--once] [--period S] [--machine M] [--json]  what each machine, process and cycle costs, live
crom graph [--once|--table|--dot] [--all] [--json [--period S]]  the live map: who is connected to whom
crom why <topic>                       what is going on with a topic
crom check [--live] [<description>...]  whether the components of crom.system.yaml fit together
crom remap [<component> <port>:=<topic>... [--check]] [--json]  point ports elsewhere while they run
crom seal [<file>] | --off             only what was checked may run
crom schedule [set|clear]              the order and activation of the activities of a machine
crom mode [load|set|log|clear]         the modes of the system
crom restart [load|clear]              what cromd puts back when it falls
crom fault ...                         faults on purpose: topics, components, the clock
crom blackbox [on|off|incidents|show|mark]   what happened before a failure
crom sbom                              the software of a system, as SPDX
crom deploy [init|check|status|rollback|stop|start|enable|disable|remove|logs]   install a system on a robot (see deploy.md)
crom doctor                            can the robot take it, and what to change
crom shell|run|env [<machine>]         a terminal (a command, the variables) that sees a robot
crom trace stats|gantt|hist|record [--machine M]   what the components executed, and when
crom lifecycle list|get|set            the life cycle of the components
crom param list|get|set|describe       the parameters of the components
crom node list
crom topic list [-t]
crom topic info <topic>
crom topic echo <topic> [<type>] [--once | --count N] [--timeout S]
crom topic hz <topic> [<type>] [--window N] [--timeout S]
crom service list [-t]
crom action list [-t]
crom tf tree|list|echo|static set      the transforms of the domain
crom bag record|play|info              recordings, in MCAP as ros2 bag
crom clock [pin|unpin]                 the time of the domain
crom generate cpp|rust|ada|ts          the message code of a language
crom daemon [status|stop|restart]      the cromd of the domain
crom audit [--since T] [--machine M]   who did what to the running system
crom manager                           Crom Manager, the console in a browser (see manager.md)
crom security [enable|disable]         a secured network (mutual TLS)
crom config [--init]                   your settings, and where each comes from
crom completion bash|zsh|fish          the completion script of a shell
```

The domain is taken from `ROS_DOMAIN_ID` and `CROM_SHM_DIR`, like the components do.

Tab completes everything: commands, flags, and what lives in the system: the topics of the
domain (here and outside), the components with a life cycle and their transitions, the
nodes with parameters and their parameter names, the installed types (for `topic echo`, the
type of the topic first), the machines and processes of `crom.system.yaml`, the robot
profiles, and the files a command takes (`.mcap` for `bag`). In bash and zsh, sourcing the
setup of the workspace loads it; in fish, `crom completion fish | source` (it is also
installed in `share/fish/vendor_completions.d`). It reads what is on disk and in shared
memory; only the parameters of a node are asked for, with a limit of 300 ms, so the shell
never waits.

## Commands of your own, and JSON for programs

`crom foo args...`, when `foo` is not a command of `crom`, runs `crom-foo args...`: a program
of that name on the `PATH`, or installed in `lib/<package>/` by a package (colcon or pixi). A
command of `crom` is never taken by one (`crom-ps` does not change `crom ps`); if two are
found, the first on the `PATH` runs and `crom help` says which. The extension is given the
context `crom` works in: `CROM_DOMAIN`, `CROM_DOMAIN_DIR` (the directory of the domain), the
router and the security as `crom` takes them, and `CROM_CLI` (the path of `crom`, to call
it back); its exit is the exit of `crom`. `crom help` lists the extensions, each with the
first line of what `crom-foo --help` says, and the completion of the shell knows them.
`crom_examples` installs `crom-hello`, a few lines of Python.
`crom_manager` installs `crom manager`, the console in a browser ([manager.md](manager.md)).

The commands that look at the system say what they say as JSON with `--json`: one object per
answer, with `"version"` (the version of its format, 1). The text and the JSON of a command
come from the same answer, so they always say the same things. The commands that take it are
`ps`, `top` (with `"machines"`, as its text has them), `graph`, `remap`, `clock`, `mode`, `mode log`,
`blackbox`, `check`, `trace stats` (`{"version", "spans": [...]}`) and:
- `topic list`, `topic info`;
- `lifecycle list`, `lifecycle get`;
- `node list`, `service list`, `action list`: each with where it comes from (`"origin"` or
  `"origins"`: `crom`, `ros2`) and, for nodes, their machine (`local`, another machine of
  CROM, or `null` for a node of ROS 2, which does not say where it runs). `topic list` says
  the `"origins"` of each topic too;
- `param list`, `param get`;
- `blackbox incidents`, `blackbox show`;
- `tf tree`, `tf list` (`{"version", "frames": [...]}`), and `tf echo`, one object per line.

Any other command refuses `--json` as it refuses any flag it does not take.

`crom help` lists every command. `crom <command> --help` shows only that command and the ones
under it (`crom mode --help`). Both are made from the same table the command line is read
with, and so is the completion of the shell, so they cannot disagree.

## Times, sizes and yes/no

The command line, the system file, descriptions and the `CROM_*` variables all read them the
same way. Letter case does not matter.

- **Times:** a number and `ns`, `us`, `ms`, `s`, `m` or `min`, or `h` (`500ms`, `0.5s`, `5min`).
  On the command line and in variables, a number alone is seconds (`--timeout 2`). In files
  the unit must be written.
- **Sizes:** a number and `B`, `K`, `M`, `G` or `T`, or `KiB`, `MiB`, `GiB`, `TiB`. These are
  always powers of 1024 (`512K`, `16M`, `1.5GiB`). A number alone is bytes. `KB` and `MB` are
  refused because they are ambiguous.
- **Yes/no:** `true`/`false`, `on`/`off`, `yes`/`no`, `1`/`0`.

A value that cannot be read is refused, and the message names the range it must be in.

## Two kinds of information

**This machine, in detail.** `ps`, `top`, `graph` and `why` read the shared memory and the
records of the domain. They do not subscribe, do not take a reader place and do not copy
data: looking at a topic does not change it, and the answer is immediate.

**Other machines, in detail, when asked.** `ps`, `top`, `why` and `graph` (table and
`--dot`) also ask the daemon of each other machine of the domain what it has, at that
moment: its components with their cycles, its topics with their rates and readers, and who
reads whom there. They are shown as this machine's are, marked with their machine
(`crom@robot`; `robot:/node` in the graph). Nothing travels unless a command asks.

**Outside the machine, with less detail.** While `cromd` runs, it keeps track of the ROS 2
nodes and of the CROM components of other machines, with their topics and services. They
are listed with their names and types, but without figures. A component of another CROM
system is shown as `crom@<machine>`; a ROS 2 node as `ros2` (it does not say where it runs).

Without `cromd` the commands still work for this machine, and say so.

## `crom ps`

The outputs on this page are examples.

```
COMPONENT    WHERE         PID     STATE  IN  OUT  SRV  RETRY  LOST  BUSY  CYCLE
/listener    local         495188  alive  1   0    -    0      0     -     -
/relay       local         495201  alive  1   1    -    0      0     0     running: 2.0 Hz, 9 steps, 1 held, 0 withheld, 0 late, 0 skipped, step 24 us (max 34 us)
/talker      local         495216  alive  0   1    -    0      0     -     -
/driver      crom@robot-b  -       alive  1   1    0    0      0     -     -
/rviz        ros2          -       alive  3   1    7    0      0     -     -
```

`STATE` is `dead` for a component whose process is gone and has not been cleaned up yet
(`cromd` does it). `IN`/`OUT` count topics; `SRV`, services of nodes outside.
`RETRY` counts the reads of a local component that had to look again because a new message
was published while they took one. A reader of a `fixed` topic, or of one a real-time cycle
uses, looks at most twice and is then given the message by its writer: it never waits. A
real-time cycle reading any other writer (an elastic one) looks at most 16 times; any other
reader looks again as often as it needs, so a large count there means its writer publishes
faster than it reads.
`BUSY` counts, for a component with cycles, the real-time reads that found nothing because an
elastic writer overtook every one of their 16 looks (D-177): the input kept what it held, and
the cycle judged freshness as for a message that did not come. `-` without cycles.
`LOST` counts the messages a local component lost: overwritten in their writer's history before
it read them (a drain of events, the requests a server takes, the answers a client takes), or
lost on the way from another machine: on the link, or refused by `cromd` because their check
did not match what was sent (D-185). A
loss is never silent: the drain says it with the next message of that writer, the input counts
it (`lost()`), the component says it in its log, a client is told which of its requests its
server lost, and `crom topic info` names the reader and the writer.

`CYCLE` is there for a local component that hands its loop to CROM (`run`): its rate and
what happened so far.

| | |
|---|---|
| `unconfigured`, `inactive`, `finalized` | the component is not active: its step does not run |
| `running` | the last cycle ran its step |
| `rt80` | after the state: the cycles run under real-time scheduling, with that priority |
| `(deactivated: ...)` | after the state: a reaction of its schedule took it out of work, and why |
| `held` | the last cycle did not: an input has no data recent enough for its contract |
| `withheld` | the last cycle did not because it was given to the life cycle: a transition, a change of parameters or work in quiet under way (D-182); normal, not a fault |
| `stalled` | no cycle finished for much longer than the period: a step that does not return |
| `(stuck in its step for 3s)` | after the state: a step has been running for longer than it may take (ten times the deadline, at least one second, or `on_stuck`); it goes away when the step ends |
| `steps`, `held`, `withheld` | cycles that ran their step, cycles a broken contract held, and cycles given to the life cycle |
| `late_cause`, `late_cause_s` | why the worst late real-time cycle last said was late: `preempted` (it waited for its processor: a thread of more priority, or real-time throttling), `own work`, or `woken late` (the kernel), and for how long; null when none was said (D-184) |
| `late` | cycles that finished after their deadline |
| `skipped` | scheduled cycles that never started because the previous ones took too long |
| `step` | how long the last step took, and the longest one |
| `allocated in steps` | allocations made inside real-time steps, only where the process watches them (`crom::rt::Watching`, `libcrom_watch`); a real-time step must make none |
| `[chain rt]` | at the end: the cycles are a step of the chain `rt`, which runs in a thread of CROM next to the other chains and activities of a run |
| `[drives the life cycle]` | at the end: the cycles of a run of activities and chains that make its transitions, with no step of any of them in progress |

The component writes these figures in shared memory as it goes, without system calls;
`crom ps` reads them without the component noticing. `--json` has them under `cycle`, in
seconds, with `last_late` and `max_late` (how late a cycle started) besides, `role`
(`chain rt`, `drives the life cycle`, or `null`), and `allocations` (`null` where the process
does not watch them).

## `crom top`

```
TOPIC     TYPE                           WR   RD   HZ    AGE     SIZE     MEM      LAG
/chatter  example_interfaces/msg/String  1+1  2+1  2.0   769 ms  24 B     1.8 MiB  0
/cloud    sensor_msgs/msg/PointCloud2    1    1    30.0  12 ms   9.4 MiB  38 MiB   0
```

| Column | Meaning |
|---|---|
| `WR`, `RD` | writers and readers: on this machine `+` outside it |
| `HZ` | publications per second seen on this machine, between two looks |
| `AGE` | time since the last publication |
| `SIZE` | size of the newest message |
| `MEM` | shared memory the topic takes |
| `LAG` | how many messages the slowest reader is behind |

It refreshes every second (`--period`). `--once` prints one table; `--json` is for scripts.

## `crom usage`

What the system costs (D-154): the cores, memory, network and temperature of the machine,
and each CROM process (and `cromd`) and each cycle.

```
challenger (this machine)
  cpu     █░░░░░░░░░░░░░░░░░░░   3 %
  memory  ████░░░░░░░░░░░░░░░░ 11.5 GB of 65.5 GB, CROM 53.1 MB, shared memory 2.8 MB
  network in 1 kB/s, out 759 B/s
  temperature 54 °C
  core 0  ███░░░░░░░  30 %
  core 1  ░░░░░░░░░░   4 % isolated, real time
  processes
    1447320 ░░░░░░░░░░   0 %   4.4 MB  switches 0/s  faults 0/s  /lidar
    1447324 ░░░░░░░░░░   0 %  15.2 MB  switches 0/s  faults 1/s  cromd
  cycles
    /lidar running: steps 10/s, late 0/s, skipped 0/s, step 17 µs (max 19 µs), late by 399 µs (max 480 µs)
```

Everything is read, never estimated: the machine from `/proc` and `/sys`, the cycles from
their status pages in shared memory (the components do not notice). The shared memory of the
domain is counted at most every 10 s (it stats every file of the domain). Rates are between two
looks, so the first comes a period after it starts; what cannot be read is said as `?`.
Switches are those a process did not ask for; faults, those that read from disk. The process
CPU is in cores (100 % is one core busy the whole time). Step and lateness are of the last
step (sampled); late and skipped are counted exactly. Nothing is read while nobody asks.

Every machine of the domain is there: another computer or a robot is measured by its own
`cromd`, which reads it only when asked, and the daemon of this machine brings what it says
(as for `crom ps`). A machine that does not answer, or whose daemon left, is said as
`crom@<machine>: no answer (why)`, with no figures. A node of ROS 2 that is not CROM counts
in the totals of its machine when that machine runs `cromd`, but has no line of its own: its
process is not known, and is never guessed from its name. `--machine M` shows only `M`.

It refreshes every second (`--period`, at least 0.1 s). `--once` prints one look; `--json`
gives one answer per look (`UsageAnswer` in `@crom/types`): per machine its `cores`
(`busy`, `isolated`, `rt`: tied real-time cycles), `memory` (`total`, `available`, `shm`,
`crom`), `network`, `temperature`, `processes` and `cycles`, with rates per second and `null`
for what is not known.

## `crom graph`

The live map of the system, in the terminal: a box for each component or node, a line for
each connection, and the colour of each saying how it is doing.

```
   ╔════════════╗           ╭────────────────╮             ╭───────────────╮          ╭───────────────╮
   ║ /driver    ║─/scan─┐   │ /sensors       │─/points──*  │ /localizer    │─/pose─┐  │ /controller   │─/cmd_vel─┐
┌─▶║ ROS 2      ║       *──▶│ running 200 Hz │         ┌┼─▶│ running 50 Hz │       └*▶│ running 30 Hz │          │
│  ║            ║─/tf───*┐  │                │         ││  │               │          ╰───────────────╯          *
│  ║            ║        ├─▶│                │         │└─▶│               │                                     │
│  ╚════════════╝        │  ╰────────────────╯         │   ╰───────────────╯                                     │
│                        └─────────────────────────────┘                                                         │
└────────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
```

- **Boxes.** Rounded: a CROM component of this machine, with its state and its rate. Double:
  a ROS 2 node or a component of another machine, seen through `cromd`. Dashed: `nobody`,
  the other end of a reader nothing feeds or of a client nothing serves.
- **Lines.** `─` a topic, `═` a service, `≡` an action, with its name on it. A line goes
  from who writes to who reads (`▶`); a topic read by several boxes is one line that
  branches. Topics between the same two boxes are one line: `/odom +2` stands for three.
- **Colours.** Green, fine; yellow, to look at (cycles held, late, not active, old data);
  red, wrong (dead, stalled, types that do not agree, a client nobody serves); grey, quiet
  (nothing flows, or a goal nobody has sent yet); cyan, outside: seen, not measured.
- **Restarts.** A component started again under the same name is one box: what its dead
  run left (old topics, a remap undone by the restart) is not drawn. A component with no
  live process stays, red, until it is cleaned up.
- **What moves.** `*` runs along a topic while data flows, faster the higher the rate.
  `?` and `!` go and come on a service, `>` and `<` on an action.

Keys: `Tab` and `Shift-Tab` choose a box or a line, and the pane below says all about it
(its topics, rates, ages, problems); the arrows or `hjkl` move the picture; `/` keeps only
what matches; `a` shows the topics every component has (`/rosout`, `/parameter_events`,
lifecycle and parameter services) and the nodes ROS 2 hides (a name that starts with `_`,
such as `_crom_<machine>` of each daemon), hidden by default as `--all` does; `p` stops the
picture; `q` leaves.

Boxes go in columns from who writes to who reads. In a loop (the robot's driver feeds the
sensors, the controller feeds the driver) the box that writes most more than it reads, the
driver, comes first, and the line that closes the loop goes back below the boxes.

`--once` prints the picture once, with colours on a terminal (`NO_COLOR` turns them off).
`--table` prints the connections as a table:

```
FROM            TOPIC     TO                VIA
/talker         /chatter  /listener         shm
/talker         /chatter  /listener [ros2]  cromd
/talker [ros2]  /chatter  /listener         cromd
```

`shm` is a reader really attached to the memory of a writer, not just two endpoints with
the same topic name; `cromd` goes through the gateway. A writer nobody reads, or a reader
nothing feeds, shows `(nobody)` on the other side. `--dot` prints Graphviz. When the output
is not a terminal, `crom graph` prints the table.

`--json` says the connections of the table and the map itself, as the core judges it, the
same one the terminal draws and Crom Manager shows:

- `boxes`: `id`, `kind` (`component`, `ros2`, `crom` for a component of another machine,
  `nobody`), `lines` (what the box says: its name, then how it runs), `health` and `detail`
  (what the pane below the picture says);
- `links`: `kind` (`topic`, `service`, `action`), `name`, `from`, `to`, `health`, `rate`
  and `back_rate` (messages per second each way: requests and answers, goals and their
  news) and `detail`;
- `health` is one of `ok`, `idle` (nothing moves), `outside` (seen, not measured), `warn`
  and `bad`, the colours above;
- `unreached`: why nothing outside this machine is seen although `cromd` runs, or `null`;
  `silent`: the machines that told nothing.

Rates need two looks: `crom graph --json` takes two, half a second apart, as `--once` does.
`--period S` gives one answer every `S` (one line each, as `crom top --json`) until stopped.
The answer of the core without a command (`crom::system::answer`, `crom_system_view`) takes
one look: its rates are `null`, not known, never zero.

## `crom why <topic>`

A diagnosis in sentences: problems first (`!`), then facts (`-`).

```
/scan: problems found
  ! reader /planner is 40 samples behind writer /lidar
  ! writer /lidar has no reader places left (8 of 8): another reader cannot connect
  - type sensor_msgs/msg/LaserScan
  - writer /lidar: 5120 publications, the last one 3 ms ago, 8.2 KiB
  - read by /planner, /rviz [ros2]
```

It reports, among others: nobody writing, a writer that is gone, a writer that never
published, endpoints that disagree on the type, no reader places left, readers that fall
behind, publishers outside whose data has not arrived, `cromd` not running, and `cromd` not
reaching the router (with security on: the router has to be secured too).

What stays on this machine while somebody outside waits for it (an endpoint declared local,
or a name the machine does not export or import) is a link of its own in `crom graph`,
`(kept here)`, to look at, with the reason in its detail; `--table` and `--dot` show it as
`kept`.

## `crom remap`

What each port of each component reads or writes, and pointing ports elsewhere while they
run: see [features](features.md#changing-connections-at-run-time).

```
crom remap [<component>] [--machine M] [--json]
crom remap <component> <port>:=<topic>... [--when-ready S] [--timeout S] [--machine M] [--json]
crom remap <component> <port>:=<topic>... --check [--json]
crom remap <component> --reset [--machine M] [--json]
```

A port is a topic it reads (`in`) or writes (`out`), a service it serves (`server`) or asks
(`client`), or an action it serves (`action_server`) or asks (`action_client`); a service
or an action moves with all its parts.

`--check` says what the rules would do and changes nothing: the same checks as a remap
(the port, the name, the type where it goes, a sealed system), made where the component
runs, through the daemons for another machine. A remap checks again: what was fine may not
be a moment later. A check is not in the record of who did what (`crom audit`): it changed
nothing.

```
$ crom remap /planner /scan:=/scan_rear --check
/planner: it would be done, and nothing was changed
/planner: in  /scan would point to /scan_rear (now /scan)
```

`--json`: the ports as `{"version", "components": [{"machine", "node", "pid", "ports":
[{"kind", "declared", "current", "type"}]}]}`; a remap, a reset or a check as `{"version",
"node", "done", "rules": [{"port", "kind", "before", "now"}]}`, with `done` false for a
check. A failure is said as without `--json`, and the command fails.

## `crom seal`

```
crom seal [<file>] [--machine M]    seal the domain with a seal of crom check --seal; no file: how it is
crom seal --off                     lift it
```

See [features](features.md#a-sealed-system).

## `crom check`

Whether the components of a system fit together, from what each one declares: every
process of `crom.system.yaml` is asked (`CROM_DESCRIBE`), all at once and off the network.
Each cycle comes as its execution contract (D-167), read with the same type and the same
conversions the program used, so what runs, what it describes and what is checked cannot
disagree. Errors (`!`) make it fail; warnings (`~`) are said and do not; notes (indented)
say what was proven.

Every property it analyses (the response of a real-time activity, the utilization of a
processor, the latency of a chain) gets a verdict: `PASS` (proven, said as a note), `FAIL`,
`UNKNOWN` (not proven either way, saying what is missing) or `NA`. Rigor decides what a `FAIL`
or `UNKNOWN` does: of a contract that declares it (`realtime: Required`, a deadline with
`on_miss`, a chain, `closed: true`) it is an error, and `crom deploy` stops; otherwise it is a
warning. There is no global strict flag: the declaration is the switch.

```
$ crom check
crom check: 4 components in 5 processes (not described: camera)
  ! /listener reads /chater (example_interfaces/msg/String): nobody writes it, and it is not external
  ~ /relay reads /chatter with max_age 600ms: /talker writes it every 500ms, up to 1s old when it runs late
    chain chatter_to_relay (/chatter → /relay → /relay): at most 1s (limit 1500ms)
1 error, 1 warning
```

`crom check a.yaml b.yaml` adds descriptions written before (or checks them alone).
`crom check easynav=a.yaml` says that a.yaml is what the process `easynav` of the system
declares, and it is not asked: a program that describes itself, with the parameters it was
started with, checks itself with the system file of its robot before it moves anything.

Of a checked topic (`integrity:`, or `Options::integrity()` in code) it says who would add
no check: a ROS 2 node that writes it, or a writer whose code does not ask for it when the system
does not declare it. `crom topic info` marks the checked ports and says what each reader
refused, and `crom why` says it as a problem.

`--timeout S` gives each process more time (15 s by default); `--live` checks the running
domain instead; `--seal F` writes what fits together into F, for `crom seal`. What it checks: [features](features.md#checked-before-it-runs).

**Whether it fits in time.** For the real-time activities of each machine it says whether
each one always ends before its deadline. It does that one processor at a time, with the
priorities CROM gives from the deadlines, and the cost of each step:

- `budgets:` in the system file, measured on the robot (`file`);
- `Schedule::budget` in its code (`budget`);
- with `--live`, the longest step seen so far (`measured`: not a guarantee).

```
    processor 0 of this_computer: 2 real-time activities, utilization 0.10
      /camera  C 5ms (budget), T 100ms, D 20ms: R 10ms
      /smoother  C 5ms (budget), T 100ms, D 20ms: R 10ms
  ! processor 3 of robot: utilization 1.20 (more than 1): /a 6ms/10ms, /b 3ms/5ms
  ~ /x of robot: not proven: its cost is not known (Schedule::budget, budgets: in the file)
```

`R` is the response time: the step and everything of more or equal priority that can run
before it on that processor. It fits if `R` is at most the deadline `D`; if not, it is a
`FAIL` with the numbers. What the model cannot prove is `UNKNOWN`, never a number: a cost
not known, one only measured (`--live`), an activity not tied to one processor, one woken by
data or requests with neither `at_most` nor a deadline, a deadline longer than its period, a
guarded state shared by activities on different processors or with a holder nobody declared.
Every contract that declares a guarded state holds it, real-time or not.

What CROM itself adds is counted too, each where it is declared, and each line says it when
it is not zero:

- `B`, blocking: the longest section of each guarded state that an activity of less
  priority in its process shares with it (or with one above it, raised by inheritance), at
  most once per state and once per activity below. The most a state is held is declared in
  its code (`max_hold`, or `max_hold_of` for one holder) or in the system file (`sections:`,
  which wins: `costmap: 300us` for any holder, `nav_state*: {/system_node:goals: 100us, slow:
  550us}` for each holder named, `0` for one that never holds it); without either, the
  response is `UNKNOWN`, and a hold longer than declared is counted and said as it runs. The
  thread that only makes the transitions of a component is a holder too, of no real time,
  named as the component: its transitions use what its cycles use. A holder named in
  `sections:` that the system does not have is a warning.
- `J`, jitter: how late a real-time thread may be woken on that machine (`timing: jitter`),
  and, for an activity woken by data, the deadline of its writer.
- The cost of a switch (`timing: switch`): each step pays one to it and one away from it.

Without `timing:` a note says the response times leave jitter and switches out. With
`--live`, a real-time cycle seen starting later than the jitter declared for its machine is
a warning: the response times are optimistic, and the jitter needs measuring again.

Activities not tied to a processor (`cpu()`) count in the utilization of every processor
they may run on, and their own response is `UNKNOWN`: Linux places them, and only tied ones
can be proved. A loop counts as one task with all its stages (the longest hold of each guarded
state among them, whatever their order). An activity woken by data comes at most as often as
its `at_most` says (in its code, or `schedule: activation` in the system file); without it,
`UNKNOWN`.

It also says:
- a processor the machine does not have (`cores:` in the file, or this computer's);
- equal priorities on one processor;
- a process whose `realtime:` is above its activities.

A chain's bound is built from proven responses only, plus `network:` where it goes from one
machine to another. A stage whose response is not proven, or a crossing without `network:`,
makes the chain `UNKNOWN`, saying on what it would hold: `not proven: if <hypotheses>, it is
at most 25ms`. A declared deadline is a hypothesis, never printed as a bound.

**Real-time inputs and their writers.** A component with a real-time cycle that reads a topic
written with memory that grows, without help (D-170): an error when its cycles require real
time (the input refuses such a writer when its cycle starts), a warning otherwise. Declare the
output fixed, or write it from a real-time cycle.

**Parameters and memory.** The parameters are those of a ROS 2 node. What the command line
of each process gives them (`-p`, `--params-file`) is checked against what its components
declare:
- a value of another type or out of range is an error, with where it was given;
- a parameter declared without a value of its own (required) that nobody gives is an
  error;
- a name nobody declares, which a ROS 2 node ignores, is a warning with the name meant;
- so is a node of a parameter file that is not in the process.

The memory is that of the store, in `/dev/shm`, which counts in the memory of the process
that writes each slot. Each output says what it takes now and at most (an elastic one, at
its largest message), and `crom check` adds it up:
- per process, against its `memory:`, since systemd would end it;
- per machine, against its `/dev/shm` (`shm:` in the file, or this computer's): over 80 %
  is a warning, over 100 % an error;
- an output of a real-time activity whose type has no largest size and no capacity
  declared is an error before it starts.

```
    memory of robot: 412 MiB of 1.9 GiB of /dev/shm (21%); largest: /points 256 MiB, /map 48 MiB
  ! /controller needs parameter robot_radius: give it with -p robot_radius:=<value> or in its parameter file
  ~ max_sped is given to /controller (in params/nav.yaml), which does not declare it (max_speed?)
```

## `crom schedule`

```
$ crom schedule set ordered.system.yaml
crom check: 3 components in 3 processes
    order sense_to_drive: every 100ms, /camera 20ms → /smoother 20ms → /pilot 20ms
    chain raw_to_smooth (/raw → /smoother → /smooth): at most 40ms (limit 50ms)
fine: 0 errors, 0 warnings
/camera  order sense_to_drive #1, +0 ms
/smoother  order sense_to_drive #2, +20 ms
/pilot  order sense_to_drive #3, +40 ms
(each process takes it when it starts)
```

The `schedule:` of a system file ([deploy](deploy.md#the-order-of-a-machine-schedule)) put
into the domain of this computer: `crom check` first, and nothing is written unless it
fits. `crom schedule` shows the table, `crom schedule clear` takes it away. Each process
reads it when it starts (one that runs keeps what it read). `--machine M` picks the
machine of a file with several; `--timeout S` gives each process more time to describe
itself. `crom ps` shows each activity's place in its role (`[order sense_to_drive #2,
+20 ms]`, `[on /goals]`, and `relayed` when the one before runs in the same process).

## `crom mode`

```
$ crom mode load modes.system.yaml
crom check: 4 components in 4 processes
fine: 0 errors, 0 warnings
  1. nominal (initial): /lidar, /camera, /pilot
      /pilot max_speed=1.0
  2. degraded: /lidar, /pilot
      /pilot max_speed=0.3
  3. safe_stop (safe): /stopper
  when lost /camera -> degraded
  when stale /scan 300ms -> safe_stop
cromd takes them now and goes to nominal
$ crom mode set degraded
degraded: reached
$ crom mode log
2026-12-16 06:21:55 UTC  (none) -> nominal  start  reached in 48 ms
2026-12-16 06:21:59 UTC  nominal -> degraded  crom mode set (ana@laptop)  reached in 19 ms
2026-12-16 06:22:00 UTC  degraded -> safe_stop  rule stale /scan 300ms: nothing new for 301 ms  reached in 46 ms
```

The `modes:` of a system file ([deploy](deploy.md#modes-of-the-system-modes)), kept by the
daemon of this computer. `crom mode load [<file>]` runs `crom check` first and gives them
to the domain only if they fit; the daemon goes to the initial mode at once. `crom mode`
says the mode it is in, why, and every mode; `crom ps` says it in its first line. `crom
mode set <mode> [--because WHY]` asks for a change and waits to say how it went: reached,
or not reached and why (a failure goes to the fallback of the mode, or to the safe mode, and
says which component did not follow and where each one stayed); `--because` goes into the
cause, the log and the history; it exits with an error when the mode asked for is not the one
reached. Up is only by request; rules only go down. `crom mode log` shows the last 20
changes (`--all`, `-f` to follow): when, from and to, why, how it ended and how long it
took. `crom mode clear` takes the modes away; the components are left as they are. The
mode is on `/crom/mode` too: `ros2 topic echo /crom/mode`.

## `crom sbom`

```
[pc ~/ws] $ crom sbom                                  # CROM itself: its crates
[pc ~/ws] $ crom sbom crom.system.yaml --machine robot -o robot.spdx.json
robot.spdx.json: 579 packages (SPDX 2.3)
```

What CROM is made of (its crates, from its `Cargo.lock`) and, of a system, what the
environment of one of its machines is made of (every package of `pixi.lock` for its
platform): name, version, where it comes from, the SHA-256 of what is downloaded and its
license, as an SPDX 2.3 document in JSON, which the tools that look for vulnerabilities read.
`crom deploy` leaves one in each release. With `SOURCE_DATE_EPOCH`, the same document every
time.

## `crom restart`

```
$ crom restart load modes.system.yaml
crom check: 4 components in 4 processes
fine: 0 errors, 0 warnings
/camera: up to 1 restart(s) in 60 s, 3 s to come back: not looked after yet (no cromd)
$ crom restart
/camera: up to 1 restart(s) in 60 s, 3 s to come back: 1 restart(s) in the window
$ crom ps
restart: /camera lost (its process did not come back in 3 s)
...
```

The `restart:` of a system file ([deploy](deploy.md#what-falls-is-put-back-restart)), looked
after by the daemon of this computer. `crom restart load [<file>]` runs `crom check` first;
`crom restart` says, for each component, its limits and its restarts in the window, or that
it is lost and why; `crom ps` says it in a line of its own; `crom restart clear` takes the
list away (what falls stays down). Each restart and each loss go to the log of the daemon
and to the black box.

## `crom fault`

```
$ crom fault /scan stop 2s
fault: /scan stop, 2.0 s left: made by the components that accept faults (CROM_FAULTS=1, or a seal with faults: allowed)
$ crom fault /pilot slow 20ms --for 10s
$ crom fault /scan drop 30% --seed 7
$ crom fault list
/pilot  slow 20ms (seed 1), 9.4 s left
/scan  drop 30% (seed 7), until cleared
$ crom fault clear
```

Faults made on purpose, to see that the system reacts as it was declared to:
freshness and `on_stale`, deadlines and `on_miss`, a stuck step, the modes, a lost process.
On a topic, at its writer: `drop <n>%` or `drop every <n>` (messages lost), `stop <time>`
(not published for that long), `corrupt` (the bytes after the header changed), `stamp
<+-time>` (its stamps moved: a wrong clock). At its readers: `delay <time>` (each message
seen that much later). On a component: `slow <time>` (each step takes that much more),
`stall` (the next step never ends), `refuse <transition>` (refused when asked from
outside), `kill` (its process dies with SIGKILL, once: a process started after it is not
killed again). `crom fault clock reset`: the time of the domain starts again, when
no source holds the clock. `--for` makes a fault last that long; a share chooses its
messages by their number and the seed (`--seed`, 1 by default): the same seed, the same
messages, and with lockstep the same run. A fault of the same kind on the same target takes
the place of the one before.

Only the components that accept faults apply them: `CROM_FAULTS=1` in their environment,
or a sealed system that says `faults: allowed` (then whatever the environment says; a seal
without it refuses every fault). The others never open the faults and pay nothing. Each
fault applied is said by the component the first time and every ten seconds after, and a
step that suffers one shows it in `crom trace` (`fault:slow`).


## `crom audit`

Who did what to the running system: every request that changes it (rewiring, transitions,
parameters, modes, restarts, the clock, faults, the black box, the seal), where it was asked
and where it was made, made or refused, with who asked and on behalf of whom:

```
$ crom audit --since 10m
2026-12-23 10:41:07.112  parameter /nav/planner (max_speed:=0.8): made; by crom (pid 51234) on laptop for crom-web:alice
2026-12-23 10:41:07.114  parameter /nav/planner (max_speed:=0.8): made; by crom (pid 51234) on laptop
2026-12-23 10:42:30.020  mode robot (safe): refused: no mode 'safe' on robot (there are: normal, degraded, stop); by crom (pid 51301) on laptop
```

The first line is where it was asked, the second where the component made it. `--json`
gives every field (`op`, `target`, `detail`, `result`, `by`, `actor`, the instants);
`--machine robot` reads the record of another machine, as its daemon keeps it. The record is
always on: a ring in the memory of the domain, which the daemon keeps on disk as it comes
(`$XDG_STATE_HOME/crom/audit/<domain>`, its newest pieces), so that it outlives the machine
starting again. Reading it is what only looks: a machine with `role: viewer` may.

## `crom blackbox`

```
$ crom blackbox on
the black box is on for the processes that start from now on; kept in /home/me/.local/state/crom/blackbox/0
$ crom blackbox --since 1m
2026-12-16 10:31:02.114  [WARN] [/pilot] late: 3 cycle(s) over their deadline of 10ms (the worst took 14ms; said at most every 10 s)
2026-12-16 10:31:02.120  [ERROR] [/pilot] reaction: deadline: 3 of the last 10 cycles over 10ms: deactivated
2026-12-16 10:31:02.131  [ERROR] [cromd] mode: nominal -> safe_stop (rule lost /pilot): reached in 4 ms
$ crom blackbox incidents
20261216-103102.120-reaction.crombox  412 events  [ERROR] /pilot: deadline: 3 of the last 10 cycles over 10ms: deactivated
$ crom blackbox show 20261216-1031
$ crom blackbox mark "it hit the door"
```

What the black box of the domain kept: the events of the last 30 s (`--since`, in
s, m or h; `-f` follows what comes), the incidents and what one holds (by its name, the
start of it, or its file), and a mark that keeps an incident around it. `crom blackbox on`
turns it on for the processes that start from then on (`--size`, `--dir`); `off` turns it
off (not for a system sealed with it). `--json` gives the events and the incidents to
programs. On a robot it is declared in the system file ([deploy](deploy.md#a-black-box-blackbox)).

## `crom node list`, `crom topic list`, `crom topic info`

The graph as `ros2 node list`, `ros2 topic list` and `ros2 topic info` show it, with the
components of CROM and the nodes of ROS 2 together. `crom topic list -t` adds the type of
each topic; `crom topic info <topic>` gives its type, its publishers and its subscribers.
All three take `--json`.

## `crom doctor` and `crom deploy`

`crom doctor [--target M] [--file F] [--json]` says whether a machine can take the system of
the file (ssh, platform, systemd services, room, clock synchronization, `/dev/shm`, real-time
limits, processors) and what to change; see
[deploy](deploy.md#is-the-robot-ready-crom-doctor). `crom deploy` installs a system on its
machines, as a transaction on each one: see [deploy](deploy.md).
`crom deploy init` writes a first description: the empty form, or that of a profile, a
directory with a `crom.system.yaml` found on disk (`--list` shows them): see
[deploy](deploy.md#starting-from-a-robot-crom-deploy-init).

## `crom config`

`crom config` prints the settings of `crom` for this user and where each comes from (the
file or the default); `crom config --init` writes the file, every key commented. The file
is `~/.config/crom/crom.yaml` (`$XDG_CONFIG_HOME`; `CROM_CONFIG_FILE` names another), in
YAML, optional: the distribution and the channels of a new `pixi.toml` (`ros:`), and where
robot profiles are looked for (`profiles:`). A key it does not know is an error. See
[deploy](deploy.md#your-settings-configcromcromyaml).

## `crom manager`

`crom manager start [--port N] [--host H] [--system F]` starts Crom Manager, the console of
CROM in a browser, and says the address to open; `crom manager stop` and
`crom manager status [--json]` stop it and say whether it runs. It is off until started, and
listens on 127.0.0.1 by default: see [Crom Manager](manager.md).

## `crom topic echo` and `crom topic hz`

They read the messages, so unlike the commands above they join the topic as a reader.
For a local writer the data comes straight from shared memory, with no network involved.
The type is only needed when nobody declares the topic.

`echo` prints the newest message of each writer; if a writer publishes several times
between two reads, the intermediate ones are not shown (a topic holds its latest value).

What ROS 2 nodes and other machines publish comes through `cromd`: these commands start it
when it is not running, as any component does (`CROM_AUTOSTART=0` says no). When nothing
arrives before `--timeout`, `echo` says so, and that no `cromd` serves the domain if that
is why.

## `crom tf`

The frames of the transforms (`/tf`, `/tf_static`), as the components see them: those of
CROM, and those of ROS 2 nodes through `cromd`. `tree` and `list` listen for a second
(`--wait`) and say what they saw; static frames are there at once.

```
$ crom tf tree
map
└── odom  static
    └── base_link  50.0 Hz, 3 ms old
        ├── camera  static
        └── laser  static

$ crom tf tree --horizontal
map ── odom ── base_link ─┬─ camera
                          └─ laser
```

`--root <frame>` draws the tree from that frame; frames that do not hang from one another are
drawn as separate trees, and said: it is a usual mistake. `list` gives one line per frame:
its parent, and whether it is static or its rate and age.

`crom tf echo <source> <target>` says where `<target>` is in `<source>`, as `tf2_echo`:
translation, rotation (quaternion, and roll, pitch and yaw in radians and degrees) and age,
once per second (`--rate`); while there is no transform, it says why once (a frame that does
not exist, frames that are not joined) and keeps waiting.

`crom tf static set <parent> <child> --x --y --z --roll --pitch --yaw` (metres and radians, 0
if not given) tells where `<child>` is in `<parent>`, for good, until Ctrl-C, as
`static_transform_publisher`. What must be there always belongs in a component or in what
the system starts. Frames complete in the shell, from what is told at that moment.

## `crom service list`, `crom action list`

Services of the components of this machine, and services and actions offered by ROS 2
nodes and other machines (`-t` adds the types). While `cromd` runs, the services of this
machine can be called from outside, and the ones outside from this machine.
Hidden services and the ones that make up an action are left out of `service list`, and
so are its topics of `topic list`: `action list` shows the action.

## `crom param`

```
crom param list [<node>]
crom param get <node> <name>
crom param set <node> <name> <value>
crom param describe <node> [<name>...] [--json]
```

The parameters of the components of this machine, and of the nodes outside while `cromd`
runs. `list` without a node shows every node that has parameters. A value is written as on
the command line of a component: `true`, `3`, `1.5`, `[1, 2.5]`, and anything else is
text. `set` is refused, with the reason the node gives, if the value breaks what the node
declared (another type, out of its range, a parameter that is read only). `--timeout S`
(5 by default) is how long to wait for a node that does not answer. A component answers
between its cycles; one whose cycles are all steps of chains, with no main cycle of its own, is
answered for by the component that leads its life cycle, never from a real-time loop.
`describe` without names describes every parameter; with `--json`, every one with its value,
type, description, read only and range (`ParamDescribeAnswer`), as a tool gets it through a
manager (`system_view("param describe", node)`).

## `crom bag`

```bash
crom bag record -o run.mcap /scan /odom     # these topics, until Ctrl-C
crom bag record -a --duration 30            # every topic, for 30 seconds
crom bag info run.mcap
crom bag play run.mcap
crom bag play run.mcap --rate 2 --loop --topics /scan
```

`record` writes what the topics carry to an MCAP file, the format of `ros2 bag`. Without
`-o` the file is `crom_bag_<date>-<time>.mcap`; a file that exists is never written over.
`-a` is every topic that is not hidden (no part of its name starts with `_`), also the
ones that appear while it records; a topic given by name is waited for. It reads the
shared memory of this machine, and what ROS 2 nodes publish while `cromd` is running. When
it ends it says how many messages of each topic it wrote, and how many it could not read
in time: a topic keeps its latest value, and its last messages only if its writer asked
for it (`Options::history`).

`play` publishes the messages with the pace they were recorded at, each topic as it was
announced (type, reliability, whether late readers get the past). `--rate` changes the
pace, `--loop` starts again at the end, `--topics` plays only some, and `--delay` is how
long after announcing the topics the first message is published (half a second by
default), so that whoever wants them is connected. Messages are published now: what they
say about time inside (a stamp in a header) is still that of the recording.

With `--clock` the recording is the time of the whole domain while it is played: each
message is published at its instant of that time, and every component (its cycles, its
stamps, its transforms) lives in it. The time is also told on `/clock`, for ROS 2 nodes
with `use_sim_time`. It is refused if the clock already has a source.

With `--lockstep` time advances step by step, waiting for the components: the messages
of an instant are published, then the cycles due at that instant run one at a time, in
the order of the names of their components, and only then comes the next instant. Every
replay gives every component exactly the same. `--rate` is then the fastest it may go
(`--rate 1000`: as fast as the components compute). If a component does not end its step
in ten seconds, the replay stops and says which.

## `crom clock`

```
$ crom clock
Source: replay
Now:    1796665687.198475345
Pace:   1 times the clock on the wall
Resets: 2
```

What time it is in the domain and who says so: `system`, `sim` (the daemon follows
`/clock`, which it does by itself while a ROS 2 node publishes it) or `replay` (`crom bag
play --clock`) or `common` (the time of another machine of the domain, which this one
follows). A pace of zero is time that advances only when its source says so; the resets
count the times time was set back. `Daemon:` says what the daemon does with it.

When there are other machines, `Common:` says whom this one follows, how far apart they
are, how sure that is and how the clocks drift (or that the system keeps them
synchronized, or that this machine is the reference). A daemon started on demand by a tool
(`crom shell`, Crom Manager, a program on a laptop) follows the machines of a system and is
never followed by them: looking at a robot does not change its time (D-197). `Clocks outside:` lists the clocks of
the ROS 2 nodes it hears from, each with how far it is, its topics, and whether the stamps
of their headers are moved to this machine's:

```
Common: follows challenger: 0.0 ms apart, ±0.3 ms, drift 0 ppm
Clocks outside:
  a clock 1500 ms behind, the stamps of its headers are moved: /scan, /tf
```

`crom clock pin system` keeps the clock the system's whoever publishes `/clock` (a real
robot), and `crom clock pin sim` makes it follow `/clock`, standing still until a node
publishes it; both last as long as the daemon. `crom clock unpin` goes back to following
`/clock` while a node publishes it.

`crom clock pin gazebo [<world>]` (`cromd --clock gazebo:<world>`) makes the daemon drive a
world of Gazebo (`default` unless named) in lockstep with the cycles: the cycles due at an
instant run, one at a time; what they wrote leaves; the world runs to the next instant a
cycle is due and stops there; what it published up to there (its sensors, which come at
regular instants) comes in; and only then time advances. Simulated time never gets ahead of
the cycles: a step that takes long, or a slow machine, takes longer on the wall and changes
nothing in the world. It needs the control service of the world bridged to ROS 2:

```
ros2 run ros_gz_bridge parameter_bridge /world/default/control@ros_gz_interfaces/srv/ControlWorld
```

The playgrounds of EasyNav bridge it already (`world_name:=` names the world). The example
`system_lockstep` of [crom_examples](https://github.com/crom-robotics/crom_examples) shows the
difference with an empty world.

While the world cannot be driven (it is not there, or does not answer in 10 s, or a cycle
does not) the daemon says so, follows `/clock` meanwhile and tries again every 5 s; it
never leaves the world stopped. Pinned or unpinned while it runs, time goes on from where
it is: the components see no reset. `crom clock` says what it does: `Daemon: drives gazebo world
'default' in lockstep: 1800 rounds, 0 waited in vain for what left, 0 for what came`. It is
not bit by bit: the bridge between the two is asynchronous. A program with a loop of its own
does not take part.

`info` reads the whole file and says what it holds; for a recording that was cut short,
what could be read.

## `crom daemon`

```
$ crom daemon
cromd of domain 0: pid 3184875, started on demand: it leaves once, for a while, the domain has had no component, no tool has looked through it (crom, Crom Manager) and no daemon of another machine is there
  reaches the router (tcp/localhost:7447), security off
  hears the daemons of icreate3
$ crom daemon restart
cromd (pid 3184875) stopped
cromd of domain 0 started again: pid 3712004, started on demand: it leaves once, for a while, the domain has had no component, no tool has looked through it (crom, Crom Manager) and no daemon of another machine is there
  security off
```

Which `cromd` serves the domain, who started it, and whether it reaches the router
(`crom daemon status` says the same). `stop`
asks it to leave in order (SIGTERM, as SIGINT does): it withdraws what it announced and
removes what it wrote in the domain; one that has not left after `--timeout` seconds (10 by
default) is killed. The components go on exchanging data among them, without ROS 2 nodes and
other machines, until a `cromd` starts again. `restart` stops it and starts another as a
component would, so that does not wait; it also takes a change of `crom security`. One run
by systemd (`crom deploy`) is only stopped with `systemctl --user stop`: it would be started
again.

`cromd` is started for you: by the first component of the domain, by `crom` or by `crom
deploy`. Its own flags (`--machine`, `--blackbox`, `--integrity`, `--valid-for`, `--modes`,
`--restart`, `--sealed`, `--clock`, `--export`, `--import`, `--time-reference`, `--no-realtime`) are written by
`crom deploy` into the unit of each machine, from the system file: there is no need to give
them by hand.

## `crom security`

```
$ crom security enable
security is on
  certificates in /home/me/.config/crom/security: a new authority and this machine's
Everything has to use it, or it is not seen:
  the router:   ZENOH_ROUTER_CONFIG_URI=/home/me/.config/crom/security/router.json5 ros2 run rmw_zenoh_cpp rmw_zenohd
  ROS 2 nodes:  export ZENOH_SESSION_CONFIG_URI=/home/me/.config/crom/security/session.json5   (each shell, or ~/.bashrc)
                export RUST_LOG=warn,zenoh_link_tls::utils=error   (optional: hides "Skipping name
                verification of TLS server", expected: members are checked by certificate)
  cromd:        takes it when it starts (crom daemon restart)
crom security disable turns it off.
```

Mutual TLS between the router, the ROS 2 nodes and `cromd`, off by default. `enable` makes,
with `openssl`, a certificate authority of the user and a certificate for this machine
(kept if they are there), and writes the configurations of the router and of the sessions:
the ones `rmw_zenoh` installed, with `tls/` endpoints and the certificates. Every member
trusts the authority, not a host name, so the same files work whatever address a machine
is reached at. Its key (`ca.key`) lets new members in: keep it private. The certificates are
valid from 1970, so that a machine whose clock is not set (a robot computer that boots in
1970) takes them; an authority made before that is signed again with its own key and name
the next time it is used, and what it signed stays valid (D-197). For the same reason every
process CROM starts gets `UHLC_MAX_DELTA_MS` (Zenoh's logical clock takes the stamps of a
machine far ahead instead of rejecting them), and the lines above say it for a router and
nodes started by hand.

As the name is not checked, every Zenoh session warns `Skipping name verification of TLS
server` when it connects. It is expected: to get in, a machine needs a certificate of your
authority, and what a member may do is the work of `access:` (see deploy), not of names.
The `RUST_LOG` line hides that notice and nothing else: every other warning and error of
Zenoh is still shown, and a `RUST_LOG` Zenoh cannot read falls back to it. `cromd` uses it
when `RUST_LOG` is not set and writes Zenoh's log on its output.

`crom security` says whether it is on, until when the certificates are valid, whether the
nodes of this shell would join, and whether `cromd` reaches the router, with which security,
and whether it started before a change (`crom daemon restart` makes it take it). `disable`
turns it off and keeps the certificates. `cromd` takes `ZENOH_SESSION_CONFIG_URI` first,
when it is set, as ROS 2 nodes do; `CROM_SECURITY_DIR` moves the files somewhere else.

## `crom shell`, `crom run`, `crom env`

```
[pc ~/ws] $ crom shell icreate3
crom shell: icreate3 (domain 0, router tls/192.168.1.56:7447, security on); exit to leave
(crom@icreate3) $ ros2 node list
/controller_node
/dds_bridge
...
(crom@icreate3) $ rviz2
```

A shell of this computer that sees a robot deployed to from here: `rviz2`, `ros2 topic
list` and every ROS 2 program just work in it, with nothing to type. It sets the domain of
that machine (`ROS_DOMAIN_ID`), `RMW_IMPLEMENTATION=rmw_zenoh_cpp`, its router as a Zenoh
client (`ZENOH_CONFIG_OVERRIDE`, `tls/` when the network is secured), and, with security,
the certificate of this computer (`ZENOH_SESSION_CONFIG_URI`) and the `RUST_LOG` of `crom
security`. The prompt says where it points; `exit` gives the terminal back as it was. In
bash the prompt is changed; other shells get the variables only.

`ros2 topic list` and the other `ros2` commands ask the ROS 2 daemon (`ros2 daemon`) of the
domain, and one started from another terminal sees another router. `crom shell` and `crom run`
stop that one when they start, and say so. They also stop the one they started when they end,
so that each terminal gets a daemon that sees what it sees. `crom env` does the same when it
prints.

The machines are those `crom deploy` wrote down (`~/.config/crom/routers`), and the
completion of the shell knows them. Without a machine it reaches the router of this
computer if one listens, else the last robot deployed to in the domain of the terminal: the
same rule as `cromd`. A machine unknown here is said with the ones there are; a secured one
without a certificate here, with what to do (`crom security enable`).

`crom run icreate3 -- rviz2 -d nav.rviz` runs one command that way and ends with its exit
code. `eval "$(crom env icreate3)"` sets the same variables in the terminal itself (for
scripts). A `crom shell` inside another is refused: exit the first.

## `crom generate cpp`, `crom generate rust`, `crom generate ada`, `crom generate ts`

```bash
crom generate cpp --out generated sensor_msgs/msg/LaserScan geometry_msgs/msg/Twist
crom generate ada --out generated sensor_msgs/msg/LaserScan
crom generate ada --out generated --all
crom generate ts --out generated example_interfaces/srv/AddTwoInts geometry_msgs/msg/Twist
crom generate ts --out generated --answers
```

Writes the message code of the given types, and of every type they contain, from the
installed ROS 2 definitions: C++ headers or Ada packages. `--all` does it for every
installed type. It prints what it wrote (for Ada, the package of each type), and files that
did not change are left untouched. For TypeScript it writes only the static types, in one
file, `crom-types.d.ts`, and takes whole services and actions too; with `--answers`, the
types of what the commands say with `--json` (`answers.ts`, kept in `@crom/types`). The build of a package
normally runs it for you: see the [C++](api-cpp.md), [Ada](api-ada.md) and
[TypeScript](api-typescript.md) pages.

```bash
crom generate cpp --out generated --package sensor_msgs
crom generate rust --out crom_sensor_msgs --package sensor_msgs
```

With `--package` it writes the code of every interface of one package and only of it (for
Rust, the whole crate `crom_<package>`), and prints the packages its types contain, so that
theirs are made too: what `crom_interfaces()` and `crom_cargo_args()` run when a package is
built. `--quiet` keeps to itself the types it skipped.

## `crom trace`

```bash
crom trace stats [--seconds S] [--file F] [--json]
crom trace gantt [--seconds S] [--file F] [--width N]
crom trace hist <span> [--elapsed] [--seconds S] [--file F]
crom trace record --out F [--seconds S] [--format yaets|perfetto]
```

Each of them takes `--machine M`: the trace of another machine of the domain (its name as
`crom ps` shows it), read there by its daemon during the seconds asked and brought here, so
that EasyNav on a robot is traced, and opened in Perfetto, from the laptop. Only while it is
asked: nothing travels otherwise.

What the components executed and when. A component that hands its loop to CROM leaves a
trace of every step in a ring of shared memory, without system calls, and of the stretches
it marks inside its steps. `crom trace` reads those rings without the components noticing.

| | |
|---|---|
| `stats` | per span: count, rate, execution time (average, longest, 99th percentile), time between two starts (average, shortest, longest) and, for steps, the latest start; `--json`: the same for programs, times in nanoseconds |
| `gantt` | one line per span, time from left to right; `--width` columns (100 by default) |
| `hist` | how the execution times of one span are spread; `--elapsed` for the times between two starts |
| `record` | follows the system for `--seconds` (5 by default) and writes the trace to a file |

A step is named after its component (`/relay`), a stretch inside it `/relay:work`, and a
cycle that was held `/relay:held` (one given to the life cycle, `/relay:withheld`). A chain of a run is there as a whole too, under the
component that runs it: `/system:chain.rt` is each cycle of the chain `rt`, from its first
stage to its last, next to the steps of its stages. `--seconds S` keeps the last `S` seconds. `--file`
analyses a trace recorded before, in the format of YAETS (`name start end` per line, in
nanoseconds), whoever wrote it. `record --format perfetto` writes JSON trace events for
[Perfetto](https://ui.perfetto.dev).

A ring holds the last 16383 spans of its component: older ones are overwritten, and a
recording that cannot keep up says how many it missed. The trace of a component goes away
when its cycles end.

## `crom lifecycle`

```bash
crom lifecycle list
crom lifecycle get [<machine>:]<component>
crom lifecycle set <component> configure|activate|deactivate|cleanup|shutdown [--timeout T]
```

The life cycle of the components that hand their loop to CROM: the states and transitions
of a ROS 2 managed node. (`ros2 lifecycle` works too, on the components written to be
driven: see the tutorial.)

`list` and `get` show the components of this machine and those of every machine whose
daemon answers, each with where it runs (`local` or `crom@<host>`). If two machines have a
component with the same name, `get` asks which one: `crom lifecycle get robot:/controller`.
`set` acts on the components of this machine.

| Transition | From | To |
|---|---|---|
| `configure` | unconfigured | inactive |
| `activate` | inactive | active |
| `deactivate` | active | inactive |
| `cleanup` | inactive | unconfigured |
| `shutdown` | any | finalized: the component ends its cycles |

`set` leaves the request in the shared memory of the component, which looks at it between
two cycles (at least twenty times per second), and waits for the answer for `--timeout`
seconds (5 by default). It prints the change (`/heater: inactive -> active`), or fails with
the reason: the transition does not start from the state the component is in, the component
refused it, or it did not answer. Out of time, it is never left behind: if the component
had not taken the request it is withdrawn ("withdrawn, it will not be done"), and if it
had, `set` says the component is still doing it (its end shows in `crom lifecycle get`). A
request is never put over one still being done. The step of a component only runs while it
is active.

## Environment variables

What a component, `cromd` and `crom` read from the environment. ROS 2's `ROS_DOMAIN_ID`
and `--ros-args` are read as ROS 2 reads them (`--log-level` is accepted and ignored: the
level is `CROM_LOG_LEVEL`).

| Variable | What it does |
|---|---|
| `ROS_DOMAIN_ID` | The domain (0 by default) |
| `CROM_SHM_DIR` | The directory of the domain in shared memory (by default `/dev/shm/crom-<uid>-<domain>`) |
| `CROM_ZENOH_ROUTER` | The router `cromd` reaches (`tcp/localhost:7447` by default) |
| `CROM_AUTOSTART` | `0`: a component does not start `cromd` when there is none |
| `CROM_CROMD` | The `cromd` program to start, when set: that file and no other (nothing is started if it is not a program). By default the one of the `crom` package of the environment (`lib/crom/cromd` under `AMENT_PREFIX_PATH` or `CONDA_PREFIX`), the one next to the program that asks, or the one in the `PATH` |
| `CROM_ACTOR` | On behalf of whom this program acts (`crom-web:alice`): written with every change it asks for (`crom audit`), and the cause of `crom mode set`, the mark of `crom blackbox mark` and who made a release name it instead of `user@machine` |
| `CROM_IDLE_EXIT` | Seconds without components, tools that look through it or daemons of other machines after which a `cromd` started on demand leaves (30) |
| `CROM_STATS_PERIOD` | Seconds between the counters `cromd` prints on its output (off by default) |
| `CROM_LOG_LEVEL` | The level of the messages of a program: `debug`, `info` (the default), `warn`, `error`, `fatal` |
| `CROM_BLACKBOX` | `1`: this process writes the black box even if the system does not ask for it |
| `CROM_BLACKBOX_DIR` | Where `cromd` keeps the black box on disk (by default `$XDG_STATE_HOME/crom/blackbox/<domain>`) |
| `CROM_FAULTS` | `1`: the components accept the faults of `crom fault` |
| `CROM_DESCRIBE` | Set by `crom check`: the program says what it declares and ends, without running a step |
| `CROM_SCHEDULE` | Set by `crom deploy`: the file with the order of the activities of the machine |
| `CROM_SECURITY_DIR` | Where the certificates and configurations of `crom security` are (`~/.config/crom/security`) |
| `CROM_CONFIG_FILE` | The settings of the user (`~/.config/crom/crom.yaml`): see `crom config` |
| `CROM_ROUTERS_FILE` | The machines `crom deploy` wrote down for `crom shell` (`~/.config/crom/routers`) |
| `CROM_SSH_OPTIONS` | Options for every ssh and rsync of `crom deploy` |
| `CROM_SHELL` | Set in a terminal of `crom shell`: the machine it reaches |
| `CROM_DOMAIN`, `CROM_DOMAIN_DIR`, `CROM_CLI` | Set for a command of your own, `crom-<name>` ([extending](extending.md)) |

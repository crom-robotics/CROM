# Deploying to a robot: `crom deploy`

`crom deploy` takes the workspace you develop in to the computer of the robot and runs
it there as a service: the same environment, built there, started at boot, and back to
the release before if the new one does not come up. `[pc ~/ws]` before a command says it runs
on your computer in the directory `~/ws`, the workspace; `[robot ~]`, on the robot's.

```
[pc ~/ws] $ crom deploy init --ssh ir@192.168.1.56                    # a first crom.system.yaml and pixi.toml
[pc ~/ws] $ pixi lock                                                  # the environment the robot gets
[pc ~/ws] $ crom doctor                                                # can the robot take it? what to change
[pc ~/ws] $ crom deploy                                                # send, build, start, check
[pc ~/ws] $ crom deploy status                                         # what runs there
[pc ~/ws] $ crom deploy logs easynav -f                                # what it says
[pc ~/ws] $ crom deploy rollback                                       # back to the release before
```

A deploy of the CROM examples to the test machine of `tools/fake_robot` (see below),
once the environment is there (it is sent only for a new lock file, and only what changed
is built):

```
deploying demo to fakebot (crom@localhost:2222)
  [1/7] checking the machine ... ready (0.2 s)
  [2/7] packing environment 'robot' for linux-64 ... already packed, 913 MiB (0.0 s)
  [3/7] sending the environment ... already there (0.0 s)
  [4/7] sending the sources ... sent (0.2 s)
  [5/7] building release 4 on the machine ... built (5.9 s)
  [6/7] writing the release ... release 4 is ready (0.2 s)
  [7/7] starting release 4 ... up: every process ran for 5 s (4.6 s)
release 4 of demo is on fakebot
```

The robot needs neither ROS 2 nor CROM installed: only Linux with systemd, ssh, rsync
and bash. What runs there comes from the `pixi.lock` of your workspace: its packages for
the platform of the robot are sent and installed there by `pixi`, which deploy brings. On
your computer you need `pixi`, `curl`, `ssh` and `rsync`.

The programs need no CROM: a process is any command (`ros2 run`, `ros2 launch`, a script, a
binary), and everything in this page works for it: signed releases, rollback, systemd
units, `restart:`, `realtime:`/`nice:`, `cpus:`, `memory:`, `crom doctor`, crash cores and
`crom shell`. The one part of CROM a release always runs is `cromd`: the workspace brings
CROM, in `src/` or in the environment, or the unit of the daemon fails with "cromd not
found". What needs CROM components is what CROM knows inside them: `schedule:`, `modes:`,
`budgets:`, `sections:` and the chains and contracts of `crom check` (topics that ROS 2
programs write go in `external:`).

## The description: `crom.system.yaml`

At the root of the workspace, next to `pixi.toml`:

```yaml
system: kobuki_nav          # units, directories and logs are called after it
domain: 0                   # ROS_DOMAIN_ID of every process
leader: /system_node        # the release is good when it is Active...
start_timeout: 90           # ...within this many seconds (60 by default)
environment: robot          # the pixi environment packed for the robot (default: default)
build: [easynav_system, easynav_costmap_localizer, easynav_costmap_planner, easynav_mpc_controller]  # with what they need; all by default
build_on: here              # here (the default) or robot: see below
# ros: {distro: kilted, channels: [...]}   # where its ROS 2 packages come from, if not RoboStack (see "Your settings")
security: off               # on: mutual TLS for the router, ROS 2 nodes and cromd (below)
machines:
  kobuki:
    ssh: crom@192.168.1.10  # user@host[:port], or an alias of ~/.ssh/config
    platform: linux-aarch64 # or linux-64 (the default)
    root: ~/crom            # where releases go (the default)
    clock: system           # the clock cromd keeps: system (the default), sim or auto
    time_reference: true    # the other machines of the domain take their time from this one
    network:                # the only names that leave it, and that enter (all by default)
      export: [/odom, /scan, /tf, /map*]
      import: [/goal_pose, /initialpose]
    cores: 4                # its processors, for crom check (optional)
    timing:                 # its own jitter of activations and cost of a switch, for crom check (optional)
      jitter: 80us
      switch: 8us
    shm: 2G                 # its /dev/shm, for crom check (optional; crom doctor measures it)
    cromd:                  # its daemon: realtime, nice, cpus, memory, as a process (none by default)
      nice: -10
    processes:
      router:
        run: ros2 run rmw_zenoh_cpp rmw_zenohd
      driver:
        run: ros2 launch kobuki_node kobuki_node-launch.py
        after: router
        nice: -5
      easynav:
        run: ros2 run easynav_system system_main --ros-args --params-file config/easynav.params.yaml
        after: [driver]
        realtime: 50        # SCHED_FIFO priority (1-99); or nice (-20..19), not both
        cpus: [2, 3]        # the CPUs it may run on
        memory: 1G          # killed and started again above it
        env:
          RMW_IMPLEMENTATION: rmw_zenoh_cpp
external: [/scan, /odom]    # written by ROS 2 programs, outside what crom check asks
multi: [/diagnostics]       # topics with several writers on purpose (crom check warns otherwise)
chains:                     # paths that must be quick enough (crom check)
  scan_to_cmd:
    path: [/scan, /system_node, /cmd_vel]
    max_latency: 100ms
    network: 2ms            # what the network adds where it goes from machine to machine
faults: allowed             # its components take the faults of crom fault, sealed too (off by default)
blackbox: on                # what happens, kept on each machine (below; off by default)
integrity: [/cmd_vel]       # topics whose messages carry a check (below; none by default)
restart:                    # what falls is put back to work, a bounded number of times (below)
  /pilot:
    max: 3
    within: 60s
budgets:                    # how long each step takes at most, measured on the robot (crom check)
  /controller_node:rt: 2ms
sections:                   # the most each guarded state is held, measured on the robot (crom check)
  costmap: 300us            # by any holder
  nav_state*:               # by each holder: an activity, a chain by its name, a component's own thread
    /sensors_node:sense: 0  # never holds it
    /system_node:goals: 100us
    slow: 550us
    /system_node: 200us     # the thread that makes its transitions
timing:                     # jitter of activations and cost of a switch, for every machine (crom check)
  jitter: 50us
  switch: 5us
schedule:                   # the order and activation of activities (below)
  control:
    order: [/sensors_node:rt, /localizer_node:rt, /controller_node:rt]
    period: 10ms
  activation:
    /planner_node: on /goals
modes:                      # which components run, and how, in each mode (below)
  nominal:
    active: [/sensors_node, /controller_node]
  safe_stop:
    active: [/stopper]
```

Each process is a command line, run by bash from the root of the workspace (so
`config/...` is found) in the environment of the release, with what was built sourced.
`after` starts it after others of the same machine; a process that waits in a circle, or
for one that is not there, is an error. `crom deploy check` reads the description and
says every mistake at once, with where it is; nothing is sent until it is right.

With `closed: true`, `crom deploy` seals what `crom check` verified, sends the seal with the
release, and `cromd` seals the domain of each machine with it before anything starts: only
the components, ports, types and contracts that were checked run there
([features](features.md#a-sealed-system)).
It cannot go with `--no-check`, and a release is good only once everything sealed for the
machine runs.

The daemon (`cromd:`) is out of the path of data between the components of a machine:
only what comes from ROS 2 or from other machines goes through it. That way in and out runs
under real-time scheduling by default (`SCHED_FIFO` 10): Zenoh's threads and the forwarders,
above any ordinary load and below every component that runs in real time. Its other threads
stay ordinary. Without the right to real time it says so in its log and runs as any process.
- `realtime: N` puts the whole daemon at N, and its way in and out keeps N. `crom check`
  warns when N is at or above the threads of the network interrupts (50 under PREEMPT_RT),
  or at or above a component of its machine that runs in real time.
- `nice: N` keeps all of it ordinary (`cromd --no-realtime`), with that niceness.
- CPUs apart from the critical components help it when the machine is busy.

The network is not bounded however high the daemon runs. `crom doctor` checks that the user
may use the priority and the niceness asked for, the daemon's too.

systemd watches the daemon (`Type=notify`, `WatchdogSec=15` in its unit). `cromd` says it
is ready once it serves, and that it is alive only while its threads (control, modes,
restarts, black box, lifelines) answer: it asks each of them every five seconds, waking it
only then, and one that answered neither of the last two questions, unless it is busy with
something that has its own deadline (a change of mode, a restart), is stuck. Its log says
which; systemd kills it and starts it again. The components see it go, and say it, or react
as their schedule says (`on_daemon_lost`, [features](features.md#when-the-daemon-is-gone)).

Then `crom check` asks every process what it declares (`CROM_DESCRIBE`, see
[features](features.md#checked-before-it-runs)) and says whether they fit together: who
writes what is read, types, freshness, chains. `crom deploy check` and `crom deploy` run it.
What it finds is advice, and the deploy goes on, unless the system declares rigor:
`closed: true`, `chains:` or `modes:`, which make it stop a deploy (`--no-check` skips the check).
A component's own rigor counts too: what a contract that declares it (real time required, a
deadline with a reaction) fails or cannot prove (`FAIL`, `UNKNOWN`) stops the deploy even in a
system that declares none. A process that only runs on
the robot, a driver, gets `describe: no` (the profiles of `crom deploy init` put it on
theirs); a process that is not a CROM program is only a warning.
`crom deploy --dry-run` writes the scripts and units of a release in
`build/crom_deploy/<machine>`, to read them.

`budgets:` and `sections:` are what `crom check` counts on for the response times, measured
on the robot, and they win over what the code declares. A section is the longest a guarded
state is held: for any holder (`costmap: 300us`), or for each holder named
(`nav_state*: {/sensors_node:sense: 0, /system_node:goals: 100us, slow: 550us}`), named as
`crom ps` names them: an activity `/component:activity`, a chain by its name, or a component
`/component` for its own thread (its cycle, or the one that makes its transitions). `0` says
that holder never holds it. A holder the file does not name takes the figure for any holder,
or its code's; one the system does not have is a warning. Each holder of less priority
blocks once with its own figure, so a holder that never holds it adds nothing.

## The order of a machine: `schedule:`

Who integrates a system decides when its activities run, without touching their code:

- **`order`**: activities of one machine (`/component` for the schedule a component declares,
  its one cycle; `/component:activity` for one of its activities) that run one after the other in every period, each seeing what
  those before it wrote in that same period. Between processes each starts at its offset
  in the period of the machine, taken from the deadlines (the second at the deadline of the
  first, and so on); in one process the next starts as soon as the one before ends, with
  its offset as the latest. `period` is that of all of them; without it, the one they
  declare, which must be the same.
- **`activation: <activity>: on <topic>`**: the activity runs when its input has new data
  instead of by the clock; with none in a period it runs at its period anyway, and the
  input counts as stale. `<activity>: { on: <topic>, at_most: <hz> }` says how often at most
  (times per second, as `at_most` in the code): data that comes sooner waits for the least
  gap, and `crom check` can then prove its response (without it, it says it cannot).

`crom check` says whether it fits (every activity there, one machine, one period, the
deadlines within it, an order against the flow of data, a topic nobody writes) and bounds
the chains with it: in an order a stage adds its deadline, not its period. `crom deploy`
carries the table of each machine in its release (`crom.schedule`); on this computer
`crom schedule set` puts it in the domain (see the [CLI reference](cli.md#crom-schedule)).
Each process takes it when it starts. `ordered.system.yaml` of `crom_examples` orders three
processes in three languages (`system_ordered`: `order: [/camera, /smoother, /pilot]`).

## Modes of the system: `modes:`

What the whole system does when a part fails is declared, not programmed in each component.
A mode says which of the components it names are active, and which parameters
they take; components no mode names are left as they are. The modes go from the most
capable to the safest:

```yaml
modes:
  nominal:
    active: [/lidar, /camera, /pilot]
    parameters:
      /pilot:
        max_speed: 1.0
    fallback: degraded      # a failed change to nominal goes here (safe if not said)
  degraded:
    active: [/lidar, /pilot]
    parameters:
      /pilot:
        max_speed: 0.3
  safe_stop:
    active: [/stopper]
  initial: nominal          # the first one if not said
  safe: safe_stop           # the last one if not said: where any failure ends
  within: 500ms             # what a change may take
  settle: 300ms             # after a change, the rules wait this long (0 if not said)
  on_unknown: keep          # a rule whose input cannot be read: keep (default) or act
  when:                     # by themselves, only towards safer modes
    lost /camera: degraded
    stale /scan 300ms: safe_stop
```

The daemon of the machine keeps them. A change deactivates first what leaves (in reverse
order), then sets the parameters (judged by the component, as any other way), then
activates what enters, whoever writes before whoever reads; all within `within`. If any
step fails (a transition refused, a parameter refused, the time), it goes to the `fallback`
of the mode asked for, and from there down its fallbacks to the safe mode, saying why;
nothing is left half done without saying so. A fallback is always a safer mode, so the
chain ends in the safe mode. Right after a change the system settles: for `settle` the
rules do not act, and a topic watched by `stale` is watched from then. A rule goes down by itself when
a component of the current mode is **lost** (its process gone, not active any more, or
stuck in its step) or a topic is **stale** (nothing new for so long); it never goes up:
back up is asked (`crom mode set`). The safe mode should need nothing that can be lost: a
stopper, not the sensors. A rule whose input cannot be read (the status pages of the
components, a topic) is **unknown**, for that rule only: the other rules are still looked at.
With `on_unknown: keep` (the default) the mode is kept and it is said, in the log of the
daemon and in `crom mode` (`unknown: rule ...`); with `on_unknown: act` the rule acts as if
its condition held. A rule that cannot change anything (the system is already in its mode or
a safer one, or still settling) never wakes the daemon.

`crom check` checks the modes before anything runs: every component named exists, every
parameter is declared and its value fits, every input with a freshness contract or in a
chain of a component active in a mode has a writer active in that mode, and the rules name
what exists and only go down. `crom deploy` carries the modes in the release
(`crom.modes`) and the daemon keeps them from the start; on this computer `crom mode load`
gives them to the domain (see the [CLI reference](cli.md#crom-mode)). The mode is published
on `/crom/mode` (`std_msgs/msg/String`, latched) for components and ROS 2 nodes, and every
change goes to `crom mode log`, the log of the daemon and `crom trace`. `modes.system.yaml`
of `crom_examples` is a robot with three modes, in three languages.

## A black box: `blackbox:`

```yaml
blackbox: on                # or, with what it keeps:
blackbox:
  size: 64M                 # on disk, in 4 pieces, the oldest goes (16M if not said)
  incidents: 50             # copies kept around grave events (20)
  dir: /var/lib/crom/box    # where (~/.local/state/crom/blackbox/<domain>)
```

Off unless declared. With it, every machine keeps what happened, to know afterwards why
the robot did what it did: transitions of the life cycle, reactions and late cycles, stuck
steps, faults, changes of mode, processes that died, the router lost, the clock changing
hands, and what the loggers say from `WARN` up. A component writes into a ring in shared
memory and nothing else (no system call, no file in the step); only `cromd` writes to disk:
what is new every second, and a warning or worse at once, synced, so that what happened
right before a crash is there. Something grave (`ERROR` or worse, a `FATAL` of a logger, or
`crom blackbox mark`) makes an *incident*: five seconds later, a copy of the ring is kept
apart. `crom deploy` carries it to every machine (`crom.blackbox`) and `cromd` turns it on
before anything starts; a sealed system keeps it on. `crom blackbox` reads it ([CLI
reference](cli.md#crom-blackbox)).

## What runs is what was built: signed releases

Each release carries a manifest of all it is on the machine (`release.manifest`): what was
built (`install/`), the sources, the scripts, the units, the configuration and the SBOM, every
file with its SHA-256 and mode, links as links, and the SHA-256 of the lock of its environment.
The machine makes it once the release is in place, the computer checks that what it wrote is in
it as it wrote it, and signs it with the authority of the user (the one of `crom security`,
made by the first deploy if there is none). The machine is given the certificate of the
authority the first time (`<root>/trust/ca.pem`, out of the releases), and a small verifier
next to it (`<root>/tools/crom-verify`), and checks with the tools of its system, openssl,
sha256sum and find:

- the environment, before it is installed: its lock and the SHA-256 of each package that
  came, from the lock;
- the release, before it starts: its signature, every entry it lists, and nothing more (a
  file changed, missing or added is named; what a running release writes itself, its journal,
  its logs and `__pycache__`, is not signed);
- the release, before any of it runs: every unit starts the verifier, which checks the whole
  release when `cromd` starts (and that the units systemd reads are those of the release), and
  for each process that nothing in it changed since, before handing over.

A system that declares rigor (`closed: true`) requires all of it; otherwise a mismatch is
said and the release runs. `crom deploy status` says whether the release that runs is still
the one that was signed (a release made by an older `crom` is said to cover only its
configuration). Each release also has `sbom.spdx.json`: what it is made of (SPDX 2.3; `crom
sbom` makes the same here). What the signature does not cover: a binary changed by hand inside
an environment already installed (that needs the kernel: dm-verity, IMA).

## A switch is a transaction

Starting a release, going back from one that does not come up, `crom deploy rollback`, `start`
and `stop` are made on the machine by one program (`<root>/tools/crom-switch`) that writes each
step in a journal of the release before taking it. A lost connection does not leave a switch
half done, and one cut by a reboot is finished at boot, or by the next `crom deploy` or `crom
deploy status`: it goes back to the release that ran, unless it had already been verified.
Going back is checked as a deploy checks a release, and what it came to is said: the release
before runs again, or it failed too, or whether it runs is not known, and then the machine
needs someone to look at it. A stop is read back from the units: stopped, failed, or not known
(the machine did not answer). `crom deploy status` shows the last line of the journal.

## What falls is put back: `restart:`

```yaml
restart:
  /pilot:
    max: 3          # restarts it may have...
    within: 60s     # ...in this window
    grace: 5s       # how long its process may take to come back (5 s if not said)
```

A component of this list that falls is put back to work: one that a reaction took out (a
fault on its deadlines, a deactivation) is taken through its life cycle again by `cromd`,
to where its mode wants it (active, if there are no modes); one whose process died is
started again by systemd (`crom deploy` writes `StartLimitBurst` and
`StartLimitIntervalSec` from these numbers in the unit of the process that runs it, as
`crom check` found it), and `cromd` takes it to work when it comes back. What somebody took
out of work on purpose (`crom lifecycle set`, a change of mode) is left as it is. Past `max`
restarts in `within`, or when its process does not come back in `grace`, it is lost: said
as an incident, and the rule `lost` of the modes holds (while it is being put back, it does
not); once it is put back to work by hand it is watched again. `crom check` says when a
component is not there, is a ROS 2 node, or its process is not known. `crom deploy` carries
the list (`crom.restart`) and `cromd --restart` takes it from the start; on this computer,
`crom restart load` ([CLI](cli.md#crom-restart)).

## Checked messages: `integrity:`

```yaml
integrity: [/cmd_vel, /scan]
```

The messages of these topics carry a check (a CRC-32C) added by every writer and verified by
every reader, on every machine, whatever their code says: what does not match (damaged, of
another topic, without a check, a number that goes back) is refused as if it had not come, and the freshness
contract and the modes react if it goes on. `crom check` says it is an error when a writer
cannot add the check (a ROS 2 node) and when, without the declaration, a reader asks for it in its
code and a writer does not. `crom deploy` carries the list to every machine
(`crom.integrity`) and `cromd` gives it to the domain before anything starts; a sealed
system keeps it. In code, the same per port: `Options::integrity()`.

## Messages that expire: `valid_for:`

```yaml
valid_for:
  /cmd_vel: 300ms
```

Each message of these topics is good for that long after it is published, whoever writes
it, on every machine; older, every reader of CROM takes it as none
([features](features.md#messages-that-expire)). With `Options::valid_for` in the code too,
the shorter holds. `crom check` says it is an error when a writer writes the topic less often
than that, and warns when nothing writes it. `crom deploy` carries it to every machine
(`crom.valid_for`) and `cromd` gives it to the domain before anything starts; a sealed system
keeps it.

## Built here, or on the robot: `build_on`

With `build_on: robot` the sources are built on the robot, with colcon, in the environment
that is sent there: what changed builds again in seconds, which suits a robot as fast as
this computer while you develop. The environment of the robot then needs colcon, cmake and
the compilers.

With `build_on: here` (the default) the packages of `src/` are built on this computer, as
conda packages for the platform of the robot, and the robot only installs them: nothing is
compiled there. Right for a slow robot (a Raspberry Pi), and for a release you hand over.
Without packages in `src/` there is nothing to build: the environment goes as it is.

- each package (and the packages of the workspace it needs) is built with `pixi build`
  for the platform of the robot, with a manifest crom writes in `build/crom_deploy` (nothing
  is added to your sources). For another platform it is cross compiled: this amd64 computer
  builds for an arm64 robot. CROM and the packages that use it support it;
- they go into a channel of their own, and the environment of the robot is solved with
  them and what your environment asks for: what they need to run is added, compilers and
  colcon are not (the environment of the CROM examples is 314 MiB this way, 1.4 GiB with
  what it takes to build);
- a package is built again when its sources change, and what depends on it with it;
- what the tests of a package need (`test_depend`) of the workspace is built from its
  sources too (the backend puts it in the environment it builds in, and would otherwise
  take the published package: another version of the same code);
- interfaces cross compiled for the robot get NumPy and `cross-python`, as RoboStack
  builds them, and nothing installed for the user of this computer (`~/.local`, or
  `PYTHONPATH`) gets into a build;
- the environment goes to the robot as a plain archive, always the same file there: rsync
  sends what changed.

```
deploying here_demo to armbot (crom@localhost:2224)
  [1/8] checking the machine ... ready (1.3 s)
  [2/8] building the packages here for linux-aarch64 ... 20 conda packages, 10 built again (126.5 s)
  [3/8] gathering environment 'default' for linux-aarch64 ... 212 packages, 10 fetched (1.0 s)
  [4/8] sending the environment ... 10 of 212 packages sent, installed (26.0 s)
  [5/8] sending the sources ... sent (0.7 s)
  [6/8] putting release 4 together ... together (0.7 s)
  [7/8] writing the release ... release 4 is ready (0.7 s)
  [8/8] starting release 4 ... up: /metronome is Active and every process ran for 5 s (17.2 s)
release 4 of here_demo is on armbot
```

While a long step runs, its line says how far it is, measured: the packages built or
installed, the megabytes brought or sent, the processes that run.

```
  [2/8] building the packages here for linux-aarch64 ... 6 of 33 packages, easynav_common (18 %, 1 min 40 s)
```

The percentage counts packages, and some take much longer than others: it says how much is
done, not how long is left. `nothing new for 45 s` at the end of the line is how long
nothing has moved and the tool underneath has said nothing; a big package compiles quietly
for a while. When the output is not a terminal, it is a line every half a minute.

The sources are still sent (parameters and maps are read from them). `pixi` is needed
here; for a robot of another platform, the `pixi` of its release (of the version here) is
fetched once, checked against its SHA-256, and sent with the first environment.

## A secured network: `security: on`

Off by default. With `security: on`, deploy gives each machine a certificate signed by your
authority (the one of `crom security`, made the first time if you have none; your own
computer is not secured by this), and the release carries it in `security/` with the
certificate of the authority, never its key. On the robot, the configurations of the router
and of the sessions are made from the `rmw_zenoh` the robot has, and every process of the
release, `cromd` included, gets `ZENOH_SESSION_CONFIG_URI` and `ZENOH_ROUTER_CONFIG_URI`
(and `RUST_LOG=warn,zenoh_link_tls::utils=error` unless the process sets its own, which
hides only the expected notice about TLS names, see `crom security` in the CLI reference):
the router (`ros2 run rmw_zenoh_cpp rmw_zenohd` as a process) listens with TLS, and the ROS 2
nodes the release starts join it. A node without the certificate does not get in, and is
not seen.

To see the robot from your computer, your sessions need a certificate of the same
authority: `crom security enable` on your computer makes one. Each machine is known to the
others by the name in its certificate: the name of the machine in `crom.system.yaml` for
those deploy installs, the host name for your computer (`crom security` says it).

Then `crom shell <machine>` opens a shell where ROS 2 programs (`rviz2`, `ros2 topic list`)
see the robot, with its domain, its router and the certificate set for you (see `crom
shell` in the CLI reference); without security it works the same. On the robot itself,
`~/crom/current/bin/run <command>` runs a command in the environment of the running release.

### Who may do what: `access:`

With security on, the machines named in `access:` may only do what is listed for them; any
other machine with a certificate may do everything, as without it:

```yaml
security: on
access:
  laptop:                       # the name in its certificate
    publish: [/goal_pose, /initialpose]
    subscribe: [/odom, /scan, /tf, /map*]
    call: [/navigate_to_pose]   # services and actions, by name
    serve: []
    rewire: [/viewer/*]         # components it may point elsewhere (crom remap), anywhere
    modes: [robot]              # machines whose mode it may change (crom mode set); * for all
  screen:
    role: viewer                # sees everything, changes nothing
```

A role says it in one word: `viewer` reads every topic and calls only the services that only
look (parameters read, state, type descriptions), of every node, and publishes, serves,
rewires and changes modes nothing; `operator` (the default) may do everything, as a machine
not named. What is listed wins over the role: `role: viewer` with `subscribe: [/odom]` reads
only `/odom`. Deploying is not a role: it is whoever has the ssh key of the robot. Every
change asked of the system, by any machine, is written where it is asked and where it is
made ([`crom audit`](cli.md#crom-audit)).

The rules go into the router and the nodes of the machine deployed, where they are checked
for every message that comes in or goes out. What exists is always seen: a node of the
laptop that publishes `/cmd_vel` appears in `ros2 topic list` and `crom graph`, and
`crom why /cmd_vel` on the robot says that the access rules keep its data out. A `*` stays
within one level of a name, but a trailing one also covers the levels below. A machine not
named may rewire any component (`crom remap`); one named, only those in `rewire:`; a
request refused is said as not answered. Every member may see the modes of every machine;
only the machines in `modes:` may change them, and a machine not named may change any. `crom deploy
--dry-run` writes the rules (`security/access.json5`) and them in words (`access.txt`).

## Is the robot ready? `crom doctor`

One ssh connection, and each finding with what to do:

```
fakebot (crom@localhost:2222):
  ok   reached by ssh as crom
  ok   linux-64, as described
  ok   systemd runs services for crom
  ok   its services keep running when nobody is logged in
  ok   ~/crom can be written
  ok   355.8 GiB free
  ok   its clock is synchronized
  ok   /dev/shm holds 512 MiB
  FAIL talker asks for realtime 99, crom may have up to 98: add `crom - rtprio 99` to
       /etc/security/limits.d/crom.conf, then sudo systemctl restart user@1001
  ok   16 CPUs
  ok   memory limits are applied
not ready: 1 problem(s) to fix first
```

It checks: ssh with a key (it never asks for a password), the platform, systemd for the
user and lingering (services that keep running when nobody is logged in), space, clock
synchronization, `/dev/shm`, the realtime limit when a process asks for it, the CPUs
given, the memory controller when a limit is set, and rsync, tar and bash. `crom deploy`
runs it first and stops on a failure.

## A crash leaves its core

A process that crashes on the robot leaves its core, the memory and threads at that moment, so
that why it crashed can be read here (D-192). Every process, `cromd` too, starts with the core
limit as large as the machine allows. Where the core goes is the kernel's
(`kernel.core_pattern`), and `crom doctor` says what it means: a file in the release, kept by
systemd-coredump, or by apport, which `crom deploy` lets keep these programs too (in
`~/.config/apport/settings`); a machine that keeps none is a warning, with the line for root.

```
[pc ~/ws] $ crom deploy status
  ...
  ! talker dumped core (SEGV) at 2026-12-29T20:13:24+00:00: crom deploy core talker
[pc ~/ws] $ crom deploy core talker
the core of talker on fakebot (it died of SEGV at 1798576580, the clock of the machine), with the 77 files it had loaded, is in crom-cores/fakebot-talker-1798576580
read it with:
  gdb-multiarch -iex 'set sysroot crom-cores/fakebot-talker-1798576580/sysroot' crom-cores/fakebot-talker-1798576580/sysroot/home/crom/crom/envs/robot-linux-64-a409669037038b26/.pixi/envs/default/bin/python3.14 crom-cores/fakebot-talker-1798576580/core
```

`crom deploy core` brings the core with every file the process had loaded, read from the core
itself, under the same paths, and the other names the loader knew them by (the links at the
top of the root, a library by its soname, the hard links of the environment to its packages):
gdb reads it here, for the processor of the robot, with every library and its lines. A program a
process started (as `ros2 run` starts one) dumps core without systemd saying so: then it is the
newest core since the release was made. Crom Manager says which process dumped core too.

## What happens on the robot

```
~/crom/envs/<id>/        an environment, installed once for each pixi.lock
~/crom/channel/          the packages of the environments kept, as they came
~/crom/pkgs/             the same packages, unpacked: environments link to them
~/crom/work/src          the sources as last sent; work/build and work/install, the build
~/crom/releases/<N>/     src, install, env -> ../../envs/<id>, bin, units, release.txt
~/crom/current           -> releases/<N>: what runs
```

1. The environment of `pixi.lock` is installed there once for each lock file: its packages
   are downloaded here once (`build/crom_deploy/channel`) and checked against the lock;
   only those the robot lacks are sent, each checked there against its SHA-256; `pixi`
   installs the environment, linking what the robot already had and unpacking only what
   is new. A lock that changes one package sends and unpacks that package. What no kept
   environment uses is removed. PyPI packages are not sent: take them from conda-forge.
2. The sources are sent with rsync: everything but `build/`, `install/`, `log/`,
   `.pixi/`, `.git/` and `target/`, and what a `.cromignore` file says of its directory
   (as a `.gitignore` does).
3. They are built there with colcon, optimized and without tests. The build is kept
   between releases, so only what changed is built again; a new environment builds
   anew. The release gets a copy of what was installed.
4. The release gets a script for each process (`bin/<process>`), one for the daemon
   (`bin/cromd`) and `bin/run`, which runs any command in its environment:
   `ssh robot ~/crom/current/bin/run crom graph`.
5. Its manifest is made there, signed here and checked there.
6. As one transaction on the machine (see "A switch is a transaction"): what runs stops,
   the systemd user units of the release replace its own, `current` points to it at once,
   and `crom-<system>.target` starts (and starts at boot once it is good): `cromd` first,
   then the processes in their order.
7. The release is good when its leader is Active in time (`crom lifecycle get`) and every
   process has been running for 5 s, counted on the clock of the machine from the first
   moment all ran; without a leader, the second is enough. A process that fails, that had
   to be started again, or that is not running when the time is up, makes it bad.

A bad release keeps what its processes said in `releases/<N>/start.log`, the release
before runs again and is checked as a deploy checks a release, and `crom deploy` says how
that went and the last lines of the process that failed:

```
crom: release 5 did not come up: crom-demo-broken.service failed or was started again; went back to release 4, which runs again: every process ran for 5 s
the last lines of crom-demo-broken.service:
  Started crom-demo-broken.service - broken of CROM system demo.
  cannot open /dev/ttyUSB0
  crom-demo-broken.service: Main process exited, code=exited, status=3/NOTIMPLEMENTED
  crom-demo-broken.service: Failed with result 'exit-code'.
  crom-demo-broken.service: Scheduled restart job, restart counter is at 1.
(everything it said is in ~/crom/releases/5/start.log there)
```

A failed build changes nothing: what runs keeps running, and the log says why. The last
5 good releases are kept, to go back to (`crom deploy rollback`), and the environments
they use. One deploy at a time goes to a machine.

## Starting from a robot: `crom deploy init`

`crom deploy init` writes a first `crom.system.yaml` and, if there is none, a `pixi.toml`.
Without `--robot` it writes the empty form: a router, one process to fill in, and an
environment with ROS 2 and `rmw_zenoh_cpp`.

```
[pc ~/ws] $ crom deploy init --ssh crom@192.168.1.10 --name my_robot --platform linux-aarch64
wrote ./crom.system.yaml (the empty form)
wrote ./pixi.toml (ROS 2 rolling)
next: check the lines marked CHECK, then `pixi lock`, `crom doctor` and `crom deploy`
```

### Profiles: start from a system that is described

A **profile** is a directory that holds a `crom.system.yaml`: any described system is
something to start from. `crom` carries no list of robots; it finds the profiles on disk:

```
[pc ~/ws] $ crom deploy init --list
profiles for crom deploy init --robot:
  custom    the empty form: what runs on the robot is yours to write
  go2       EasyNav on CROM in a Unitree Go2 EDU with a Hesai XT16 lidar on its back...  (src/crom_deployments/go2)
  icreate3  EasyNav on CROM in an iRobot Create 3 base with a Raspberry Pi 4 and an...  (src/crom_deployments/icreate3)
a profile is a directory with a crom.system.yaml; looked for 4 levels deep under: .
[pc ~/ws] $ crom deploy init --robot go2 --ssh unitree@go2 --dir ~/go2_ws
wrote /home/me/go2_ws/crom.system.yaml (from /home/me/ws/src/crom_deployments/go2)
wrote /home/me/go2_ws/pixi.toml (the environment of the profile)
what else its workspace holds (parameters, packages, a .repos file) is in /home/me/ws/src/crom_deployments/go2: not copied
```

- **Where they are looked for.** Under the directory the command runs in, under the
  workspace that is active (the one whose `install/setup.bash` was sourced), and under the
  directories your settings name (`profiles: dirs:`, below). `--from <dir>` looks only there.
  Four levels deep, links not followed, and nothing below a profile: a deployment that holds
  sources does not list the descriptions inside them.
- **Its name** is the name of its directory, and what is said of it is the first comment
  line of its file. Two with one name are listed by their paths; `--robot` takes a name or
  a path (any directory with a `crom.system.yaml`, listed or not).
- **What is written.** The `crom.system.yaml` of the profile, and its `pixi.toml` and
  `pixi.lock` if the directory written to has no `pixi.toml`. `--ssh`, `--name` and
  `--platform` replace those three lines (`--target M` says which machine, when the profile
  has several); everything else, comments included, is the profile's. Its parameters,
  packages and `.repos` file are not copied: the command says where they are.
- **Completion.** `crom deploy init --robot <Tab>` offers the same names, found as you
  press the key (within 0.3 s: it answers with what it found by then).

Complete workspaces for real robots are in
[crom_deployments](https://github.com/crom-robotics/crom_deployments): a Unitree Go2, an
iRobot Create 3, a TurtleBot 4, a Kobuki and a simulated Kobuki, each with its
`crom.system.yaml`, its environment and the `.repos` file of what it builds. Clone it next
to your workspaces and name it in your settings (or with `--from`), and `--list` shows
them. A profile of your own is a directory you make.

The lines marked `CHECK` in a profile are what depends on your robot: drivers, ports,
parameters. A driver the channels do not have goes in `src/` and is built here for the robot.

### Your settings: `~/.config/crom/crom.yaml`

What is yours to say for every workspace goes in one optional file (`$XDG_CONFIG_HOME/crom/crom.yaml`;
`CROM_CONFIG_FILE` names another). Every key is optional, and a key that is not known is an
error that says its line:

```yaml
ros:
  distro: kilted              # for a new pixi.toml, when --distro is not given (rolling)
  # Where the ROS 2 packages come from, the first first; {distro} is the distribution.
  channels: ["https://prefix.dev/robostack-{distro}", conda-forge]
profiles:
  dirs: [~/ros/crom_deployments]   # more places to look for profiles in
  depth: 4                         # how deep below a directory
```

```
[pc ~] $ crom config            # what is in force, and where each value comes from
settings: /home/me/.config/crom/crom.yaml
  ros.distro      kilted  (the file)
  ros.channels    https://prefix.dev/robostack-{distro}, conda-forge  (default)
  profiles.dirs   ~/ros/crom_deployments  (the file)
  profiles.depth  4  (default)
[pc ~] $ crom config --init     # writes the file, every key commented
```

`crom` has no list of distributions: `--distro` and `ros: distro:` take any name, and
`pixi lock` says whether the channels have it.

**Your settings never change what a described workspace deploys.** They decide what `init`
writes in a new `pixi.toml` and where profiles are looked for. What a deploy builds with is
read from the workspace, so that whoever deploys it sends the same release: the distribution
is that of the `robostack-<distro>` channel of its `pixi.toml`, and the channels are RoboStack's
and conda-forge, unless its `crom.system.yaml` says otherwise:

```yaml
ros:
  distro: kilted
  channels: ["https://lab.example/ros-{distro}", "https://prefix.dev/robostack-{distro}", conda-forge]
```

When your settings name channels, `crom deploy init` writes that `ros:` block into the
description of the empty form, for them to travel with the workspace.

### Hardware that speaks only DDS: `crom_dds_bridge`

```
RMW_IMPLEMENTATION=rmw_fastrtps_cpp crom_dds_bridge --to-crom /odom /tf /tf_static --to-dds /cmd_vel
```

One process, a node of `rclcpp` over DDS on one side (`crom_dds_bridge`) and a component of
CROM on the other (`dds_bridge`, or the name given with `--name`, for two bridges on one
machine). Nothing runs while nothing comes: a message of DDS is
written to CROM in its callback, and one of CROM wakes the thread that sends it to DDS (at
rest it takes about 0.1 % of a core of a laptop, starting included). The messages
pass as they travel, CDR bytes, with one copy: no code per type, the types come from the
DDS graph. Each DDS publisher becomes a writer of the CROM topic of its own, with its
history and durability: `/tf` of several publishers loses none, and `/tf_static` keeps what
each said. To DDS, one publisher per topic sends what CROM writers write, as soon as a DDS
subscriber says the type. A topic goes one way only; with `rmw_zenoh` it refuses to start
(there is nothing to bridge). Topics only: services and actions of the base do not pass.

## Trying it without a robot

`tools/fake_robot` is a container with systemd and sshd that takes deploys as a robot
would. `tools/fake_robot/e2e.sh <crom_examples>` deploys the examples to one, a release
that does not come up after it, and rolls back by hand, checking each step:

```
[pc ~/crom_ws/src/CROM] $ ssh-keygen -t ed25519 -f fake_key -N ''
[pc ~/crom_ws/src/CROM] $ tools/fake_robot/start.sh fake_key.pub 2222
[pc ~/crom_ws/src/CROM] $ export CROM_SSH_OPTIONS="-i $PWD/fake_key"      # extra ssh options for crom
[pc ~/crom_ws/src/CROM] $ cd ~/ws
[pc ~/ws] $ crom deploy init --ssh crom@localhost:2222 --platform linux-64
```

`FAKE_ROBOT_PLATFORM=linux/arm64 start.sh ...` makes it an arm64 machine (a Raspberry Pi),
emulated with qemu: slow, but what runs there is what an arm64 robot runs.

`start.sh <key> <port> <name> host` puts it on the network of this computer, as a robot on
the same network: its daemon reaches the Zenoh router and the ROS 2 nodes here (a
simulator), and its sshd listens on the port given; its shared memory (4 GiB) is its own,
as another machine's. EasyNav has a workspace that does it all with a simulated Kobuki
(`kobuki_simulation` of [crom_deployments](https://github.com/crom-robotics/crom_deployments)): the robot, Gazebo, the
deploy, a goal sent, and the Kobuki arriving.

How much shared memory a robot needs is how much its topics take: a navigation stack takes
more than 512 MiB. `crom doctor` warns below 1 GiB; a robot without enough is told when a
topic cannot be made, with what was needed.

## Commands

```
crom deploy init --ssh user@robot [--robot R] [--from D] [--target M] [--name N] [--platform P] [--distro D] [--force] [--dir D]
crom deploy init --list [--from D]
crom config [--init]
crom deploy check [--no-check] [--file F] [--json]
crom doctor [--target M] [--file F] [--json]
crom deploy [--target M] [--dry-run] [--no-check] [--file F] [--json]
crom deploy status [--target M] [--file F] [--json]
crom deploy rollback [--target M] [--file F] [--json]
crom deploy stop|start [--target M] [--file F]
crom deploy enable|disable [--target M] [--file F]
crom deploy remove [--yes] [--target M] [--file F]
crom deploy logs [<process>|cromd] [-f] [-n N] [--target M] [--file F]
crom deploy core <process> [--to DIR] [--target M] [--file F]
```

With `--json`, a program (Crom Manager, a script) reads what they say: `check` the system
and its machines (`DeployTargetsAnswer`), `doctor` each check and whether the machine is
ready (`DoctorAnswer`), `status` the release that runs, its units and the releases kept
(`DeployStatusAnswer`); `deploy` and `rollback` say what they do as it goes, one event a line
(`DeployEventAnswer`: `start`, each `step` and how it ended, `stepped`, how far a long one
is, `progress`, a `line` it said, and last `done` with the release, or `failed` with why).
A `progress` comes at most once a second while something moves, and every five seconds while
nothing does: `done` of `total` (left out when it is not known) in `unit` (`packages`,
`bytes` or `processes`), `what` it is at, the `seconds` of the step and `quiet_s`, how long
nothing has moved. A step may count one thing and then another: sending the environment
counts bytes, then the packages installed. The shapes are in `formats.md`,
and `@crom/types` has them.

`stop` and `start` act now, through the switch of the machine: `stop` reads the units back
and says whether the system stopped, failed to, or whether that is not known (the machine
did not answer); `start` waits for the system to come up, as a deploy does;
`enable` and `disable` say whether it starts when the machine does; `status` says both.
`remove` stops the system, keeps it from starting at boot, takes its units away and
deletes everything deploy put in its root there (releases, environments, the build),
saying how much it frees. It asks first (`--yes` does not), and refuses, touching
nothing, when the root holds anything deploy did not put there or a release of another
system, or is the home itself. What was set up with sudo (lingering, limits) stays.

One deploy at a time goes to a machine: the lock says who holds it (computer and
process). A deploy of this computer that died without letting it go (killed) leaves it
behind; the next one from here sees that process is gone and takes it.

`--target` names the machine when the description has several. `CROM_SSH_OPTIONS` adds
options to every ssh and rsync (a key, a known hosts file).

A description may have several machines; each is deployed with its own `--target`. Not
there yet: every machine of a system in one go.

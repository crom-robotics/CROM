# Features

What CROM does today and how it behaves. Things that are planned but not done are marked as such.

## Components and topics

A **component** is a participant with a name. It connects to **topics** for reading or for
writing, by name and message type. Names follow the ROS rules and resolve the same way
(relative names against the namespace, `~` against the node name).

A topic holds **the latest value**: `set` writes it and `get` reads it. There is no queue
between them. If a writer publishes twice before a reader looks, the reader sees the second
value; this is what state-like data (a scan, an odometry, a velocity command) needs.
For data where every message matters (events, requests), an output keeps its last messages
too (`history`) and a reader drains them: see [Events that are not lost](#events-that-are-not-lost).
This is unlike a ROS 2 subscription, which queues 10 messages by default: in CROM a reader
that is slower than its writer sees the newest value, not a backlog. The `depth` of the
options is only what the topic announces to ROS 2 nodes, for their own queues.

| A reader asks | With |
|---|---|
| the latest value | `get()` |
| whether there is a newer one | `updated()` |
| to sleep until there is | `wait(timeout)` |
| the value only if it is recent enough | `get_fresh(max_age)` |
| the value in place, without copying it | `view()` |
| where it comes from | `info()`: sequence number, source timestamp, writer |

## Shared memory

Between components on the same machine the data never leaves shared memory.

- **No copies for large data.** A writer can encode straight into shared memory, and a
  reader can look at an image or a point cloud in place.
- **No daemon in the data path.** Components keep exchanging data if `cromd` is not running.
- **Waiting does not poll.** A reader that waits sleeps in the kernel and is woken by the
  publication.
- **Memory that fits the messages.** A topic takes what its type needs: a bounded type
  its largest message, any other a small start that grows when a message does not fit.
  Declared `fixed`, it is reserved whole and never grows, for real time: a larger message
  is refused with an error that says both sizes, and nothing is published.

## Several writers, several readers

A topic can have any number of writers and readers, CROM components and ROS 2 nodes alike.

- `get()` returns the value published last, whoever wrote it.
- `drain()` gives the new value of **each** writer, those of one writer in the order it
  wrote them and writers merged by when they wrote: what a topic fed by several sources with
  different data needs. Each value says which writer it comes from; one past what its writer
  said it is good for is not data any more and does not come.
- A value is accepted whole, or not at all: a message that cannot be decoded is an error,
  counted, never offered again, and the input keeps the value it had, with its own expiry and
  information. A message stamped ahead of the clock has no age and is never fresh; when the
  time of the domain starts again, every input keeps its value but forgets its freshness until
  a new message comes. A duration that would round to no time (`valid_for` of 0.1 ns) is an
  error, in every language.
- Each writer admits a maximum number of readers (64 by default; `max_readers` in the
  options of the output). One reader too many is told so, with what to change, and the
  others are not disturbed. The transforms of a broadcaster admit as many.

## Isolation and failures

- **Each writer owns its memory**; readers map it read-only, and on Linux 5.1 or newer the
  kernel lets no other process write it. A mistake in one component cannot corrupt the data
  of another one; a process of the same user that means harm can
  ([threat model](threat-model.md)).
- **A reader never blocks a writer**, and a slow or stopped reader does not make it wait.
- **When a component dies** (even with `kill -9`), `cromd` removes it from the ROS 2 graph,
  frees what it held and deletes its records, within a fraction of a second. The other
  writers and readers of its topics are not disturbed.
- **A reader keeps the last value** of a writer that is gone, and can tell that it has no
  writer. A reader that arrives later does not get values left by a writer that is gone.
- **A writer of another type on the same topic** is an error for the readers while it is
  there, not silent garbage.
- **A shared memory that is full** is an error when a topic is made, that says how much was
  needed and how much is left, never a process killed when it writes: every topic takes its
  memory when it is made. `/dev/shm` is half of the memory by default; in a container, give
  it room (`--shm-size`): a navigation stack takes more than 512 MiB.

## Private by default

The shared memory of a domain belongs to the user who runs it: no other user of the machine
can read a topic, write one, or prepare the directory in advance to receive the data. There
is nothing to configure, and it costs nothing per message: access is decided once, by the
operating system, when a component connects.

Within the user, what one component writes no other process can write. The memory of a
topic is sealed by its writer as soon as it is made (Linux 5.1 or newer): the kernel lets
nobody else open it for writing, write it, or change its size (which, with plain shared
files, would kill whoever reads it). A reader checks that what it opens is sealed memory, and
of the process that says it wrote it. A process that wanted to write it anyway would have to
debug the writer, which `kernel.yama.ptrace_scope` 1 (Ubuntu's default) allows only to whoever
started it; `crom doctor` says both. This memory is the memory of the processes, not of
`/dev/shm`: in a container, `--shm-size` no longer limits the topics.

Components do not open network connections. Only `cromd` does, so there is a single place
where what leaves and enters the machine is decided.

The network can be secured in one step, and is not by default: a secured router does not let
in a node without a certificate, and nobody sees it. `crom security enable` makes a
certificate authority of the user and a certificate for the machine, and writes the Zenoh
configurations of the router and of the nodes, those of `rmw_zenoh` with mutual TLS. `cromd`
takes it by itself; the router and the ROS 2 nodes need one variable each, and `crom
security` says which and what is still missing. When `cromd` does not reach the router,
`crom why` and `crom graph` say so, and why it may be. `crom security disable` turns it off
and keeps the certificates.

What must never cross the network is said where it is written: an output or an input
declared local stays on this machine, whatever the nodes outside do. And a machine can say
the only names that leave it and the only ones that enter (`network:` in
`crom.system.yaml`, `cromd --export/--import`). By default everything crosses, as in ROS 2;
`cromd` says in its log what it keeps, and `crom why` says it for a topic, and who outside
is waiting for it.

Between machines, `access:` in the system file says what each one may publish, read, call,
serve, rewire and set in modes ([deployment](deploy.md#who-may-do-what-access)), or simply
its role: `viewer` sees everything and changes nothing (a screen, a dashboard), `operator`
may do everything. Not there yet: restricting what each component of the same user may read
(each process under a user of its own).

## Who did what

Every request that changes a running system leaves an entry: rewiring, transitions of the
life cycle, parameters, modes, restarts, the clock, faults on purpose, the black box and the
seal. It is written where it is asked and where it is made, made or refused, with the
process and the machine that asked and, if the program says it, on behalf of whom
(`CROM_ACTOR=crom-web:alice`, or `crom::audit::set_actor` in Rust: what a web interface or an
assistant sets for the person behind it). A parameter changed or a transition asked with
`ros2 param set` or `ros2 lifecycle set` from another machine is written by the component
that made it, as asked through `cromd`; a rewiring asked by another machine, as asked by
another machine, whose own record says who. It is always on, in a ring of fixed size in the
memory of the domain (some thousands of entries, the newest kept), and never in the path of
the data. `crom audit` reads it ([CLI](cli.md#crom-audit)).

A tool needs not be a component to manage a system: `system_manager` (transitions, parameters,
every parameter of a node described with its value) and `system_modes` act on the domain of
the environment in every language, and what they change is written for their actor. What the
domain kept (this trail, the modes and their changes, the black box and its incidents) is read
as any other answer of the core (`system_view("audit")`, `"mode log"`, `"blackbox incidents"`):
Crom Manager shows it in a browser.

## The daemon takes care of itself

`cromd` is started by the first component of a domain and leaves when the domain has been
empty for a while. There is never more than one per domain. Components keep exchanging data
if it is not running: only the ROS 2 side and the cleaning up after crashes need it.
`CROM_AUTOSTART=0` leaves it to you, as a deployed system does.

## Part of the ROS 2 graph

`cromd` connects a CROM system with ROS 2 nodes that use `rmw_zenoh`.

- Every component appears as a **node**, with its publishers and subscriptions: `ros2 node
  list`, `ros2 topic list|info|echo|hz` work on them.
- Data flows **both ways**, and only when needed: a topic is sent to the network only while
  somebody outside subscribes to it. What a component whose cycles are tied to a processor
  writes is sent from that same processor, which is awake and has the message in its cache:
  nothing to declare.
- What comes from ROS 2 and what goes to it travels under **real-time scheduling**, where
  the system allows it: ordinary load on the machine does not delay it, and it never delays
  a component that runs in real time. `cromd --no-realtime` keeps it ordinary
  ([deploy](deploy.md)).
- Messages are the standard ROS 2 ones (`.msg` definitions), with the same type identity.
  Every component answers `<node>/get_type_description`, as a ROS 2 node does: the
  description of the types it uses, and their `.msg` text (`cromd` answers for all the
  components of its machine, at no cost to them).
- **Services** work both ways too: a ROS 2 client calls a service that a component serves
  (`ros2 service list|call` work on it), and a component calls a service of a ROS 2 node.
- Two CROM systems on different machines see each other the same way: a client on one
  machine asks a server on another.
- **QoS** as with `rmw_zenoh`: reliability, durability and history depth are announced and
  applied, and no two QoS are incompatible. Deadline, lifespan and liveliness are announced
  and not applied, in ROS 2 over Zenoh as here; what a CROM output is good for (see
  [Messages that expire](#messages-that-expire)) is announced as its lifespan, and `cromd`
  says once, for each ROS 2 node that asks for them on a topic of its machine, what CROM
  has instead (`max_age`, `valid_for`, the watcher of each writer).

- **Namespaces and names** come from the command line as in ROS 2: `--ros-args -r
  __ns:=/robot1` moves a component (and every relative name it uses) to a namespace, and
  `-r __node:=name` renames it; `<node>:__ns:=...` is for one node of a process.
- **Remapping** too: `--ros-args -r chatter:=/robot/chatter` points every topic, service or
  action the component calls `chatter` somewhere else, before it connects; `<node>:from:=to`
  for one node of a process. Relative, absolute and `~` names are resolved as ROS 2 resolves
  them, and the first rule that matches wins. A rule that cannot be read stops the program
  with what is wrong in it: it is never ignored.
- **Other flags of ROS 2** are accepted, so the same launch lines work: `--log-level`,
  `--log-config-file`, `--log-file-name`, `-e`/`--enclave` and their values are read and
  not used (the level of the messages is `CROM_LOG_LEVEL`; the security of CROM is `crom
  security`).
- **Parameters** are those of a ROS 2 node: `ros2 param list|get|set|describe|dump`.
- **Actions** work both ways: `ros2 action send_goal` drives a server written with CROM,
  and a CROM client asks a ROS 2 action server.

- **Recordings** are those of `ros2 bag` (MCAP): each side plays what the other recorded.

- **TF**: the transforms a component tells are seen by `tf2_echo`, RViz and every ROS 2
  node, and a component asks for transforms that ROS 2 nodes tell.

### When the link between machines is cut

Between machines, data goes router to router (an `rmw_zenohd` on each machine). When the link
between them is cut:

- **A short cut loses nothing.** Topics with history (`Options::history`) are sent by `cromd`
  waiting for the link instead of dropping (Zenoh's congestion control `Block`; latest-only
  topics send their newest value): what is held back while the link is down arrives once it
  heals. "Short" is shorter than the routers' `wait_before_close` (below).
- **A long cut closes the link, and it is made again by itself.** A router that cannot hand
  the link a message that must not be dropped (queries, replies, declarations, topics with
  history) within `wait_before_close` closes it (its log: "Unable to push non droppable network
  message ... Closing transport!"). Once the network is back, the router that connects (the one
  with `connect/endpoints`) makes it again within its retry period (1 s doubling to 4 s in
  `rmw_zenohd`), both routers declare again what their side has, and everything resumes:
  nothing in CROM has to be started again. Past the routers' lease (60 s) the link closes
  whatever the traffic, and is made again the same way.
- **A known limitation of the router.** With `rmw_zenohd` of Zenoh 1.10.1, a link that was closed
  is sometimes made again twice at once, and the router at the other end then drops what comes
  ("Unknown source ZID" in its log) until the link is closed and made again by the next cut. CROM
  cannot mend it from its side; the stress bench detects it (`two_machines`, full level).
- **What crosses is checked end to end** (D-185). Every message one CROM daemon sends to another
  (a sample, a request, a reply) carries a check of its bytes, its number and its stamp, made as
  it is read from shared memory; the receiving daemon verifies it before anything is written or
  answered. A message that changed on its way (a frame cut when a link closes, a fault of the
  network) is never handed to a reader: it is counted, said in the daemon's log, and told lost
  before the next message of its writer (a client is told `Error::Lost` with `OnLink`). What
  comes from a ROS 2 node carries no check and is taken as it comes, unless its topic is
  declared with `integrity`. It costs about 1 us per KiB of message between the two daemons.
- **What a long cut lost is counted where it is read, with its cause.** A drain says it before
  the next message of that writer (`lost`), the input counts it (`lost()`), `crom ps` shows it
  (`LOST`), and the log says that it never reached this machine (lost on the link between
  machines), not that it was overwritten here. A request whose answer was lost on the way is
  told to its client (`Error::Lost`) instead of waiting for its timeout.

**The routers' `wait_before_close`.** How long a router waits for a link that takes nothing
before it closes it: `transport/link/tx/queue/congestion_control/block/wait_before_close` in
the router's configuration, in microseconds, 5 s in `rmw_zenohd`. The trade-off:

- Longer: a cut up to that long loses nothing of the topics with history and keeps the calls in
  flight. Meanwhile the router waits on that link: whatever else it sends to the other machine
  waits too (ROS 2 nodes that publish reliably to it included), and the senders' histories in
  shared memory are what keeps the messages, so a cut longer than a history at its rate loses
  what was overwritten (counted). Memory is not the cost: the router's queues are fixed.
- Shorter: the link is closed and made again sooner after a cut, and each cut loses more
  (counted).

Recommended: `rmw_zenohd`'s 5 s unless the robot's network has longer cuts it should ride
through; then the length of those cuts, always under the lease (60 s), the same on both routers,
and only together with histories that hold that long at the topics' rates (rate × seconds:
200 Hz for 10 s is a history of 2000), since what a sender's history overwrote while the link
waited is lost all the same (counted):

```sh
export ZENOH_CONFIG_OVERRIDE='transport/link/tx/queue/congestion_control/block/wait_before_close=15000000'
ros2 run rmw_zenoh_cpp rmw_zenohd
```

Measured by the stress bench (`two_machines`, `crom-stress`, 200 Hz, histories of 256, 20 cuts
under netem): with 5 s, cuts of up to 3.8 s lost nothing, every longer one closed the link and
every channel was back within 9.3 s of each heal; with 15 s, the link closed 6 times instead
of 10 and came back as fast, but cuts of 12 to 13 s still lost some 2300 messages each: the
histories of 256 (1.3 s at 200 Hz) did not hold them.

## Changing connections at run time

An input or an output can be pointed to another topic of the same type while the component
runs: `remap()`. An input can also switch only once the new topic has data
(`remap_when_ready`), so it is never left without a value. The ROS 2 graph follows.

And from outside, without touching its code: `crom remap` (or `crom::remote`, in every
language, for a program such as a GUI that rewires a system while it runs).

```
$ crom remap /fusion
/fusion (pid 4242)
  in  /scan                                    sensor_msgs/msg/LaserScan
  out /fused                                   sensor_msgs/msg/LaserScan
  client /get_map                              nav_msgs/srv/GetMap
  action_server /navigate                      nav2_msgs/action/NavigateToPose
$ crom remap /fusion /scan:=/scan_back --when-ready 2
/fusion: in  /scan → /scan_back (was /scan)
$ crom remap /fusion --reset
```

- A port is named by the name it was declared with, wherever it points now.
- What a remap would do can be known first, without doing it: `crom remap ... --check`
  (`remote::check` in every language) makes the same checks where the component runs and
  changes nothing. Crom Manager checks before it asks you to confirm.
- A **service** or an **action** is one port, served or asked, and moves as one: its
  hidden topics (requests and replies; goals, results, news and status) all at once, so
  it is never half here and half there. What the library serves on behalf of a component
  (its parameters, its life cycle) is not a port. A server that moves no longer answers
  the requests it took and did not answer; a client that moves no longer gets what the
  old server still owed it, and a goal it followed ends saying so
  (`Error::Unanswered`, "the client was pointed elsewhere before the goal ended").
- Each port does what it is asked the next time it is read or written: between two cycles
  in a component that runs them, never in the middle of a step. Nothing is needed in the
  component for it.
- Several rules at once are all or nothing: if one cannot be done (another type, a port it
  does not have, a port not used in time), those that were done are undone, and the reason
  is said for each.
- `--when-ready S`: an input switches only once its new topic has data, within S seconds.
- A remapping lasts while the process does; when started again, it follows its command
  line or `crom.system.yaml`. A ROS 2 node cannot be rewired while it runs: it is said.
- **On every machine of the domain**: `crom remap` lists the components of all of them
  (`/listener on robot-b`), and rewires one of another machine the same way. The program
  asks its `cromd`, which asks the one of that machine, which does it there: all or
  nothing as at home. A component is looked for on this machine first; `--machine robot-b`
  (or `robot-b:/listener`, also in the API) names one of another machine, and a name on
  several other machines has to be named so. With security on, `rewire:` in `access:` says
  which components a restricted machine may rewire.

## Cycles with a contract

A component can hand its loop to CROM (`run`, in every language). The step then
runs at a fixed rate, without drift, on a picture of its inputs taken when the cycle
begins: two reads in one step never disagree. An input can declare how old its value may
be, and the step does not run while that does not hold, so it never works on stale data.
The same bounds how far apart in time the inputs of one step are: with `max_age` d on each,
they were all published within d of each other. Aligning sensors more finely, to a common
instant, is what `message_filters` of ROS 2 does: use it alongside.
Late and skipped cycles are counted, and SIGINT or SIGTERM end the loop in order. See the
API page of each language.

What an input holds is accepted whole, or not at all: its value, where it came from, until
when it is good and the topic it was read from always belong to one sample, decided once in
the core for every language. A message that cannot be decoded, or whose check does not match,
is refused and counted, and the input keeps what it had with its own expiry: a stale command
never comes back because a newer message was malformed. A stamp ahead of the clock of the
domain is not "brand new": the value is kept, never fresh, and holds a cycle that asks for
freshness. When the clock starts again (a reset, a jump back), every input takes what it has
as stale until something of the new time comes. And a duration given to CROM (a `max_age`, a
`valid_for`, a period) is checked by one rule in every language: a negative one, NaN, or one
so short it would round to zero is an error, never "no limit".

### When a cycle misses its deadline

With nothing declared, a cycle that misses its deadline is said on the console, at once
and then at most every ten seconds, and the component goes on. A schedule can ask for
more, after a number of misses in the last cycles (a single slow cycle need not be a
fault), or after a number of cycles in a row held by a stale input:

| reaction | what happens |
|---|---|
| warn | said, at most every ten seconds (the default for deadlines) |
| deactivate | the component goes to inactive: no step runs until something activates it |
| fault | the error processing of ROS 2: its code for the `error` transition runs; accepted, the component is unconfigured, refused, finalized |
| stop | the run ends, and says why (`DeadlineMissed`, `Stale`) |

The reaction is said as an error on the console, and `crom ps` shows its cause next to the
state, for instance `running (deactivated: deadline: 3 of the last 5 cycles over 10ms)`.
A managed node of ROS 2 sees the fault as the transitions 60 or 61 of `lifecycle_msgs`.
Deadlines only count on the clock of the system: a simulator or a recording that drives
the time says nothing of how late a cycle is. The `lifecycle_watchdog` example shows it in every
language.

### When the daemon is gone

The modes, the restarts, the network, and what cleans up after a process that died, are
kept by the daemon of the machine (`cromd`); the data between its components are not, and
go on without it. A cycle knows the daemon is there by its beat in shared memory, read
between cycles without a system call: once it saw it, a daemon silent for 3 s is said, once,
and said again when it is back. `on_daemon_lost` takes the reactions above instead (stop:
`DaemonLost`). A change of mode asked meanwhile fails at once, saying that there is no
daemon to take it, instead of waiting for an answer that never comes. Deployed, systemd
starts the daemon again when it dies, and when it stops answering
([deploy](deploy.md#the-description-cromsystemyaml)). The `lifecycle_watchdog daemon` example stops
when its daemon is killed.

## Events that are not lost

A topic holds its latest value, and that is all a topic of state needs. For events,
requests and messages for people, an output can keep its last messages
(`Options::history`): a reader that drains the topic then gets every one of them, in order,
and `cromd` forwards every one of them to ROS 2. A drain gives the messages of each writer in
the order it wrote them and merges writers by when they wrote; a message that expired is not
handed out. The writer never waits for a reader: when the history is full the oldest messages
go, and a loss is never silent: the next message of that writer says how many were lost before
it (`lost` in its information), the input counts them (`lost()`), and `crom ps` shows them
per component (`LOST`).
`get` still gives the latest value. It is another reading: what `get` read, a drain still
brings, once, inside a cycle too.

## Services without callbacks

A component serves a service by looking, in its step, at the requests that arrived and
answering them; a client sends a request and takes the answer when it is there. When each
request is served is decided by the schedule of the server, not by its clients. Every
request is served once, in order, and every client gets its own answers, on a topic of its
own: what one client asks never costs another its answer. A server does not
do what was asked before it started, and an answer is not lost because the server that
gave it has left. Nothing is lost in silence: a client that asks more than it takes, and so
loses answers, or whose requests its server lost because it called faster than the server
took them, is told by its next `take` (an error `Lost`, saying how many and whether they were
requests), and `lost()` counts them on both sides. In Rust, C++, Python, Ada, TypeScript and C
(the example `greedy_client`).

They are meant to be easy to write. A server is one line in its step (`serve`, with what
answers a request). A client is one call (`ask`): it waits for the server if it is not
there yet, sends the request and returns the answer, or says what was missing. Nothing to
spin, no futures, and no way to deadlock by asking from the wrong place.

**A step never waits for somebody else.** That holds for an input too: a step looks at
whether there is something new, it does not wait for it. A component that runs cycles has a pace to keep,
and a server that is slow to answer must not take it away. So inside a step the calls
that wait (`ask`, and waiting for a goal to end) are refused, by CROM and not by
convention, with an error that says what to use: the step asks in one cycle (`call`) and
looks at the answer in the ones that follow (`answer()`), like it reads any input. `ask`
is for what has no cycle: a tool, a script, the start of a program.

Between components of one machine the requests and the answers travel in shared memory,
without `cromd`. With `cromd`, the same service is one more service of ROS 2: nodes
outside call it, and a client whose service nobody serves on its machine is answered by
whoever serves it outside (a ROS 2 node, or a component on another machine). A server on
the same machine is always preferred. What a ROS 2 client asks while a server is being
replaced by another waits for the new one instead of being lost.

## Actions without callbacks

A goal that takes time, with news while it is pursued and a result at the end. The server
looks in its step at the goals that were asked for, accepts or rejects each, says how the
ones it pursues are going, and how they end; it learns in the same step that one was
asked to stop. Several goals are pursued side by side by one loop, at the pace the
schedule of the component sets, without a thread per goal. A client sends a goal and looks
later at what happened to it. An action is what it is in ROS 2 (three services and two
topics, with the same messages), so the two worlds ask each other. In Rust, C++, Python,
Ada, TypeScript and C.

The usual server pursues one goal at a time, and for it there is nothing to keep track
of: its step asks for the goal to work on (`goal()`), and says how it is going
(`feedback`) or how it ended (`succeed`, `abort`, `canceled`). A newer goal replaces the
one in progress, waits its turn or is rejected, as the server chooses. The usual client
is one call, `ask`, with what to do with each piece of news.

## Transforms between frames

The TF of ROS 2, on its topics (`/tf`, `/tf_static`), with lookups interpolated between
transforms as `tf2` does. A component that asks keeps its own picture of the frames, taken
in when each cycle begins and still during the step; no daemon and no other process takes
part. A lookup never waits: the transform is there, or the step is told why not. And
because a control loop asks "now", which is always a little ahead of the last transform
told, a lookup a little ahead (50 ms, or one and a half times the usual interval between
transforms when they come more slowly; it can be changed, or turned off) is answered by
going on at the speed the frames had, and says that it is a guess. A frame that another
writer starts telling (one localizer after another) has jumped, not moved: no speed is taken
across the two, and the latest is held until the new writer has a stretch of its own
(writers of CROM; what comes from ROS 2 arrives through the daemon as one writer).

The rest of `tf2` is there too: messages of `geometry_msgs` moved to another frame by the
transform at the instant of their header (points, vectors, orientations, poses, transforms,
wrenches, poses with covariance), the velocity of a frame (`lookup_velocity`, as `tf2`'s
`lookupVelocity`), and transforms composed with `*` where the language has operators, as in
`tf2` and PyKDL (`mul` in TypeScript). The results are checked against those of `tf2` itself.
With several activities, each sees the frames as they were when its own cycle began, without
copying the buffer (the example `tf_activities`). In Rust, C++, Python, Ada, TypeScript and C.

A reader that wants what was published before it arrived gets it from ROS 2 nodes too:
the daemon asks the publishers outside that keep their messages, as a ROS 2 subscriber
does, so a `/tf_static` told once by `robot_state_publisher` reaches a component that
starts later.

## One clock for the whole system

The time of the application is the clock of the domain, a page of shared memory that
every component reads. Usually it is the clock of the system. When a simulator or a
recording is the source of time, it is so for every component at once, with nothing to
set in each of them (no `use_sim_time` per node, no subscription to `/clock`, no thread):

- what is published is stamped with that time, and "now" (`cycle.now`) is that time;
- **cycles are instants of that time**: a component at 100 Hz runs a hundred times per
  second of simulation, slower if the simulation is slow, and not at all while it is
  paused;
- **freshness is judged by that time**: pausing a simulator makes no data stale;
- **deadlines are still measured on the wall**: computing takes what it takes;
- when time is reset (a simulator that starts again, a recording played from its start)
  everybody is told: cycles start afresh and transforms of the old time are forgotten.

Whoever gives the time is its source, with nothing to configure. `crom bag play --clock`
makes a recording the source of time; and while a ROS 2 node publishes `/clock` (a
simulator, `ros2 bag play --clock`) the daemon makes the clock follow it, as a ROS 2 node
with `use_sim_time` does, for CROM components and ROS 2 nodes alike. It does not matter
what starts first: when the source changes, time is reset and every component says so.
Between two messages the clock goes on at the pace of the simulator, so one that arrives
late delays no cycle; it stops when the simulator does, at most 50 ms of its time ahead.
The clock has one source at a time, and when its source goes it is the system's again.
For a robot that must never take another time (or a run that must wait for `/clock`),
`crom clock pin system|sim` fixes it for as long as the daemon lives. `crom clock` shows
who says what time it is. With `crom clock pin gazebo`, the daemon drives a world of Gazebo
in lockstep with the cycles instead of following it: simulated time never gets ahead of
them, however slow the machine ([CLI](cli.md#crom-clock)).

**One time for every machine of the domain.** Machines whose clocks the system keeps
synchronized (NTP, chrony, PTP) agree already. The others take the time of one of them, the
reference: the one whose daemon says so (`cromd --time-reference`, or `time_reference: true`
in `crom.system.yaml`), otherwise one that is synchronized, otherwise the machine with the
first name. Its daemon is asked what time it is once a second, as NTP does it (four
instants, the answers that travelled least believed, the drift measured over half a
minute), and the clock of the domain follows it by going a little faster or slower, at most
0.5 %: it never jumps and never goes back. A machine more than a second away (one that
started in 1970) is set at once, and its components are told time was reset. Nobody needs
to be root, and the clock of the system is not touched. A simulator (`/clock`) or a
recording still gives the time when there is one.

```
$ crom clock                       # on a machine that follows another
Source: common
Now:    1796765032.344290242
Pace:   1.000005237 times the clock on the wall
Resets: 1
Daemon: auto: the system's, until a node publishes /clock
Common: follows challenger: 0.0 ms apart, ±0.3 ms, drift 0 ppm
```

`±` is how far the truth may be: half the shortest travel of a question and its answer,
well under a millisecond on a wired network, a few milliseconds over wifi. It is no PTP:
to fuse sensors of different machines to the microsecond, PTP is still the way.

**A ROS 2 node with a clock of its own.** A ROS 2 node stamps what it publishes with the
clock of its machine, which CROM does not rule: a robot base whose clock is 1.5 s behind
gives scans that look 1.5 s old, and transforms TF cannot place. Every sample says when it
was sent by that clock, and arrives at a time of this one; the least difference over the
last seconds is how far that clock is (and the shortest delay of the network, as NTP
measures it). With it, the daemon:

- stamps what comes from outside with the time of this machine, so that ages, `max_age`
  and freshness mean what they say;
- moves the stamps of its headers (every `std_msgs/Header` of the message, those of a
  `TFMessage` too) to the clock of this machine, when that clock is off by more than 20 ms
  and the headers go by it. A stamp at zero ("the latest" for TF) is left as it is, and so
  are headers that go by another clock (simulated time, a recording).

**One offset for each clock, held.** The scans and the transforms of a base come from
different publishers, with different delays: measured apart, they would be moved by
amounts a few milliseconds apart, and a scan would no longer meet its transform. So the
publishers whose clocks measure the same (within 10 ms) are one clock, with one offset for
all of them; and that offset is held, changed only when the clock drifts or is set (by
more than 2 ms), and then for all of them at once. What was 3 ms after something else, of
any topic of that machine, is 3 ms after it here, to the nanosecond. When that machine's
clock is set, its topics see it one after the other: nothing changes until all of them
do, and then they change together; a publisher that stays apart for 3 s is of another
clock.

Nothing is set: `crom clock` lists how far each clock outside is, and the daemon says when
it starts or stops moving stamps:

```
$ crom clock
Source: system
Now:    1796764155.238813832
Daemon: auto: the system's, until a node publishes /clock
Clocks outside:
  a clock 1500 ms behind, the stamps of its headers are moved: /scan, /tf
```

The first messages of a publisher, until it is known which clock its headers go by (three
of them), arrive as they were sent.

**In lockstep, the same run gives the same results, bit by bit.** A source of time can
advance step by step, waiting for the components: the cycles due at an instant run one at
a time, in the order of the names of their components, and time goes on only when all of
them have ended. What a component computes then depends on what it is given and on
nothing else: not on the load of the machine, nor on which process woke up first.
`crom bag play --lockstep` plays a recording that way, as fast as the components can
follow or as slowly as they need, and every replay is the same replay. A component that
does not answer is named, and time does not go on without it. (Who takes part: the
components that hand their loop to CROM, on their own or several in a chain, which
takes one turn for all of them. A program with a loop of its own still goes by itself.)

## Recording and playing back

`crom bag record` writes what the topics carry to a file, and `crom bag play` publishes it
again with the pace it had; `crom bag info` says what a file holds. The recorder reads the
shared memory of the machine, with a thread per topic that sleeps until something is
published: nothing goes through the network, and no daemon takes part. It finds the
topics that appear while it records, and takes what their writers still keep from just
before it found them. Every message of a topic that keeps its last messages is recorded;
of one that only holds its latest value, the recorder says how many were gone before it
could read them, instead of leaving it to be guessed. A recording that was cut short (the
recorder was killed) is still read up to where it reaches.

The files are MCAP with the profile of ROS 2, what `ros2 bag` writes by default: ROS 2
plays and inspects what CROM records, and CROM plays what ROS 2 records. And `ros2 bag
record` records a CROM system like any other. Not there yet: recordings compressed by
`ros2 bag` (it says how to convert them).

## Parameters with a type and limits

A component declares its parameters with a default value, which fixes the type, and with
what they admit: a range for a number, or no change at all once it runs. A value can be
given when the component starts (`--ros-args -p name:=value`, or a parameter file of ROS 2
with `--ros-args --params-file file.yaml`) and changed while it runs,
with `crom param` or with the tools of ROS 2. Values are written as in YAML, infinity
too (`.inf`, `-.inf`); NaN is never the value of a parameter. A value that breaks what was declared is
refused before it reaches the component, at the start or later, and whoever asked is told
why: the component has no code to check values, and never sees one it did not ask for. A
change is applied between two cycles; inside a step a parameter is one value. In every
language.

A component reads its whole configuration at once, names and values, to save it, compare it
or sign it. It can also freeze it, with a reason: every later change is refused with that
reason, from outside or from its own code, until it is unfrozen.

## Messages for people

A component says things with a level (debug, info, warn, error, fatal). They go to the
console in the format of ROS 2 and to `/rosout`, where the tools of ROS 2 show them, none
of them lost. Logging never fails the component.

## A data path without allocations or system calls

In steady state, reading and writing a topic, taking the picture of a cycle, publishing
the status of the component and tracing its steps reserve no memory and make no system
call: two tests run thousands of cycles, one counting every allocation and the other every
system call of the thread (through seccomp), and fail on the first one. Waiting for the
next cycle is the only call a cycle makes, and a late cycle that is said on the console
writes that line. Messages with strings and sequences are read into what the value before
held, so in Rust and C++ they stop allocating once what is kept is large enough (Python and
Ada still allocate when they read them). The moment a writer of a topic appears or leaves
is not part of the steady state, and does.

How long each primitive takes at worst is measured by `crom_bench_wcet` (package
`crom_bench`): a component at 1 kHz that times, in every cycle, setting and getting a short
string and an image, and how late the cycle started. On a laptop (Intel Core Ultra 9 285H,
a generic kernel, real time with priority 80, 5 s, nothing else running), in microseconds:

| | p50 | p99 | p99.99 | max |
|---|---|---|---|---|
| set, 64-byte string | 0.1 | 1.1 | 6.5 | 18.8 |
| get, 64-byte string | 0.2 | 0.8 | 4.6 | 17.5 |
| set, 320x240 rgb8 image | 3.0 | 9.1 | 39.7 | 67.8 |
| get, 320x240 rgb8 image | 3.1 | 8.9 | 31.3 | 56.1 |
| late start of a cycle | 6.1 | 22.0 | 240.8 | 240.8 |

The same laptop with the `PREEMPT_RT` kernel of Ubuntu 26.04 (`linux-realtime` 7.0),
60 s at 1 kHz with priority 80, idle and with `stress-ng` on 15 of its 16 cores, next to
`cyclictest` (the latency of the machine itself, without CROM):

| | idle p99.99 | idle max | load p99.99 | load max |
|---|---|---|---|---|
| set, 64-byte string | 7.7 | 34.9 | 1.2 | 86.5 |
| get, 64-byte string | 12.5 | 21.1 | 1.0 | 38.6 |
| set, 320x240 rgb8 image | 33.4 | 64.4 | 10.2 | 60.6 |
| get, 320x240 rgb8 image | 21.4 | 52.5 | 6.8 | 124.5 |
| late start of a cycle | 470.1 | 523.2 | 332.8 | 553.5 |
| `cyclictest`, the machine alone | | 481 | | 597 |

The late start of a cycle is the latency of the machine: CROM adds nothing measurable to
it. Idle is worse than loaded because idle cores sleep deep and wake late; a robot that
needs less limits the sleep states of its processor (`intel_idle.max_cstate=1`, or
`/dev/cpu_dma_latency`) and keeps the cores of its real-time activities for them (`isolcpus`). What counts
in the end is the figure on the robot itself, with its own load: `crom_bench_wcet rt 60`
there.

A measure can be kept and checked. `--save DIR` writes it as a CSV file: the processor,
the kernel, whether it ran in real time, and a row per primitive in nanoseconds (with
`--note` to say what load it had). `--limits FILE` compares it with the most each
primitive may take, a row each (`"set, 64-byte string",20,50`: its 99th percentile and its
worst in microseconds, either may be empty), and ends with 2 saying what went past them.
A robot keeps its own limits next to its system. The measures above are kept in
`crom_bench/data/wcet`, and `crom_bench/limits/shared.csv` keeps limits for a shared machine
and a debug build, which catch a wait or a system call in the path of the data, not
microseconds. They are checked by hand, not in the CI, where the load of the runner would
decide.

Whether the writers of a topic are alive (`has_writer`, `writers`) is known without asking
the system either. Each process that writes has a word in shared memory that says it died,
marked by whoever finds out first: the daemon, told by the kernel the moment it happens,
or a reader that looks. With the daemon running, nobody else needs to look. Without it,
the cycles look while they wait for the next one, only if there is time; a step asks
without a system call, and a program outside cycles looks at most ten times a second.

## A life cycle for every component

Every component that hands its loop to CROM has the life cycle of a ROS 2 managed node
(unconfigured, inactive, active, finalized), without being a different kind of component
for it. One that says nothing is active from its first cycle. Its step only runs while it
is active, and that is enforced by CROM, not left to the component. `crom lifecycle` shows
the states and asks for transitions from outside; a component can have code of its own for
each transition, and refuse it, in every language.

Code for a transition answers in one of three ways: accept, refuse, or fail (an exception, a
panic, an error that is not a refusal). Refused, the component stays where it was and whoever
asked is told. Failed, the component goes through the error processing of ROS 2: its code for
`error` decides whether it is unconfigured again or finalized for good (it is then made anew),
the run that drives it ends with that error, recovered or not, and whoever asked from outside
is told it failed, not that it was refused. A program can also make its own transitions by
hand before its run, as ROS 2 programs do (configure, activate, then run): the run goes on from
where it was left and never undoes it. The names of the states and transitions are the core's
(`unconfigured`, `configure`...), the same in every language and tool.

A component written to be driven (one with code for its transitions, or one that does not
start active) is also a managed node for ROS 2: it offers the services and the topic of
`lifecycle_msgs`, so `ros2 lifecycle nodes|get|list|set` and the lifecycle managers of
ROS 2 work on it. They are answered between cycles, never inside a step.

The life cycle is exactly the one of ROS 2: there are no states of a component's own, which
the tools of ROS 2 would not understand. What they are usually wanted for is done with what
there is:

- **Paused** is inactive: `crom lifecycle set /pilot deactivate` (or `ros2 lifecycle set`, or
  a mode that leaves it out) and its step stops and its outputs stop publishing; `activate`
  resumes it. What it does on pausing, such as braking, goes in its code for `deactivate`.
- **Calibrating**, **docking** and the like are what the component does while it is active:
  its own state, kept in its code. If others must know it, it publishes it on a topic of its
  own (`/imu/status`); while it publishes no data, its readers' `max_age` and a rule of the
  modes (`{stale: /imu, for: 300ms, go: degraded}`) react on their own; a parameter or a
  service of its own asks it to start again.
- **Degraded** and **safe stop** are modes of the whole system (see below).

## Modes: what the whole system does when a part fails

A robot without its camera can go on slowly with its lidar; without its lidar, it must
stop. With CROM that is declared in the system file, not programmed in each component: a
few modes (`nominal`, `degraded`, `safe_stop`), each saying which components are active
and which parameters they take, and rules that go to a safer mode when a component is lost
or a topic goes stale. The daemon makes each change whole and in order (what leaves stops
first, what enters starts writer before reader) within a time limit; a change that fails
goes to its fallback (a safer mode that still does something useful) or to the safe mode,
saying why, and right after a change the rules wait for the system to settle. A rule whose
input cannot be read is unknown for that rule only: the others are still looked at, and by
default the mode is kept and that is said (`on_unknown`). `crom check` proves before anything runs that every
mode has what its components need; `crom mode set` asks for a change, `crom mode log`
says every change with its cause, and `/crom/mode` tells the components and ROS 2. The
components need nothing: they are taken through their life cycle and given parameters as
the mode says ([deploy](deploy.md#modes-of-the-system-modes)). A program can manage them too, in any language: see the modes, ask for one from inside its step without waiting, saying why, and follow how it went, including whether a transition that ran out of time will never be made or is still being made (`component.modes()`). Its steps are told when the system reached another mode (`mode_changed`), to drop what they computed for the mode before (a plan, a window of measures), and data that went stale during the change does not count against the new mode.

## What falls is put back to work

A component that falls (a reaction took it out of work, or its process died) can be put
back, a bounded number of times: `restart:` in the system file gives each component how
many restarts it may have in a window, and how long its process has to come back. The
daemon takes what fell through its life cycle again; systemd starts a dead process again,
limited by the same numbers (`crom deploy` writes them in its unit). Past its restarts, or
when its process does not come back, the component is lost: said as an incident, and the
rules of the modes take over. What somebody took out of work on purpose is left alone. `crom
restart` and `crom ps` say how many restarts each had in its window, and which are lost
([deploy](deploy.md#what-falls-is-put-back-restart)).

## Faults on purpose

The reactions above are only proven if the faults happen. `crom fault` makes them happen,
when wanted and the same way each time: a topic that loses a share of its messages (chosen
by a seed), stops, arrives late, corrupted or with a wrong stamp; a component whose steps
take longer, one that never ends, a transition refused, a process killed; the time that
starts again. Only the components that accept faults apply them (`CROM_FAULTS=1`, or a
seal that says `faults: allowed`): on a robot that did not declare it, there is no way to
inject one ([CLI](cli.md#crom-fault)).

## A black box

When a robot did something it should not have, the question is what happened in the
seconds before. With `blackbox:` in the system file (or `crom blackbox on`), CROM keeps it:
what its components and its daemon said about themselves (transitions, reactions, late
cycles, stuck steps, faults, modes, deaths of processes, warnings of loggers), with the
instant on the machine, the wall and the clock of the domain. Components only write to
shared memory, without system calls or waiting, at the cost of publishing a short string;
the daemon puts it on disk, at once when it is grave, and keeps a copy around each incident.
It is off unless declared ([deploy](deploy.md#a-black-box-blackbox), [CLI](cli.md#crom-blackbox)).

## Checked messages

Freshness says whether a value is recent, and its number whether one was lost; neither says
whether its bytes are the ones that were written. With integrity, each message of a topic
carries a CRC-32C of its topic, number, stamp, length and bytes, made by its writer, and a
reader refuses what does not match: a byte changed in memory by a faulty process, a message
of another topic, one damaged on the network, one whose writer adds no check, one whose number
goes back. Without integrity declared, the fields of a message's header that decide locally
how long it lives (when it was written, how long it is good for) are still checked, always: a
damaged header is refused and cannot make a value live longer. What is refused is as if it had not come: counted, said (at most every ten
seconds, never inside a step), kept in the black box; if it goes on, the freshness contract
and the modes react as they do to a topic that stops. It is declared per topic, in the code
(`Options::integrity()`) or in the system file (`integrity: [/cmd_vel]`), and off unless
declared: the CRC costs about a microsecond on a small message and 0.1 ms on an image of
230 KB, written and read. Between machines the gateway checks what it sends and what it
receives, and checks again what it brings; `crom check` says which writer would add no
check (a ROS 2 node cannot), and `crom topic info` what each reader refused
([deploy](deploy.md#checked-messages-integrity)).

## Messages that expire

A topic holds its latest value, also after its writer stopped: what freshness (`max_age`)
is for, on the side of the reader. But a speed command must not be acted on by a reader that
forgot to declare it. An output can say how long each of its messages is good for after it
is published, in the code (`Options::valid_for`) or in the system file
(`valid_for: {/cmd_vel: 300ms}`); with both, the shorter holds. Older, every reader of CROM
on this machine takes it as none, whatever it declared: `get` gives nothing, and a cycle that
reads it is held, as with a stale input, and counts for the reactions. Its writer may stop
publishing, block, or die: the message expires all the same, and a newer message that cannot
be read does not bring it back. `crom check` says it is an
error when a message expires before its writer writes the next one. Readers outside this
machine, and ROS 2 nodes, do not apply it (ROS 2 sees it as the lifespan of the topic; a
message already expired is not sent outside): a ROS 2 driver keeps its own timeout. The `rt_deadman`
example is a teleop whose operator lets go, and a driver that stops.

## More than one component in a process

One execution model runs everything (D-161). A **component** has names, ports, parameters
and one life cycle, and runs nothing by itself. An **activity** is a step and when it runs,
its schedule: by the clock, on new data of its inputs, on a request to a server it owns, on
a trigger another activity raises, or a mix of them. Each activity runs in a thread CROM
makes and follows the life cycle of its component. `run` runs every activity of the
components it is given, until Ctrl-C or until one of them ends, while the calling thread
drives the life cycles; one activity may ask to run in that thread instead (a graphics
toolkit). A component that runs in one way (one step, by its clock, on new data or on
requests) says so in its constructor, after its ports, with `schedule(...)`, and `run()` runs
it: the component's one cycle, `/name`, made by the core, which also takes it through its
life cycle. Several such components run in
one `crom::run`, each in its thread. A component with a schedule and other activities is an
error, which says to make the step one more activity: one way to say how a component runs.
In Rust, C++, Python, Ada, TypeScript and C (in TypeScript every step
runs in the thread of Node, handed over by the core; no chains).

Several components can share a process and run one after the other, in an order the
program gives, in every cycle: a **chain**, an activity with steps of several components in
one thread. A component takes the picture of its inputs right before its own step, so data
crosses the whole chain in one cycle, and the order of execution never depends on which
thread wakes up first. Each component keeps its own contracts, counters and traces. A
component of a chain can go at a rate of its own (thirty times per second in a chain at
fifty), kept without drift and shown as such, and can have code for the transitions of its
life cycle.

Activities of one component can wake one another: a *trigger* of the component, raised in
the step of one, wakes those that run on it at once, whatever thread they are in. A
component of a chain can also run because another one asks, besides its rate: a
*trigger* of the chain, which a stage raises in its step (a new reading arrived) and
which makes the stages after it that listen to it run in that same cycle, in their order.
Nothing else raises it: a stage that merely runs or publishes triggers nobody. A stage
says how often at most it runs for triggers; one that comes too soon waits for the first
cycle that is not, so a fast sensor never drags the whole chain to its rate. A cycle
run for a trigger puts the next one by the clock a whole period away. What cannot work is
said before anything runs (a stage that listens to what nobody before it raises, a trigger
nobody raises), and `crom trace` marks each cycle run for a trigger (`triggered`) and each
trigger that had to wait (`deferred`). A trigger by data on the inputs themselves, rather than
on their names, follows them when they move to another topic (`crom remap`, or the step), and
does not own them (the example `chain_on_ports`).
What a program declares about them is in its description (`--crom-describe`: `raises`, `on`
and `at_most` of each cycle), and `crom check` needs nothing more for its timing: a chain is
counted with every stage in every one of its cycles, which a stage run for a trigger never
exceeds.

Several components of a process can share one life cycle: one of them is taken through it
and runs the code for its transitions, and the others follow. A system made of components
is then configured, activated and shut down as one. Each member can have its own code for the
transitions: going up the leader goes first and the others in their order, all or none;
going down, in reverse order, once no step of the group is in progress, and whoever refuses
the group goes down. In every language.

A program configures itself again without ending its run: it asks for work to be done with no
step of the group in progress (`when_quiet`), and in it goes down, changes its parameters and
comes up, while its activities, chains and threads stay as they were. A rate that is part of the
configuration is given as a function and asked again each time the component becomes active.
What is asked from outside meanwhile waits, and is not lost. In Rust, C, C++, Python and Ada
(the example `run_reconfigure`).

That work is code of the transitions of the component: it reaches the guarded states its
activities use, active or inactive. A test, a supervisor or a tool reads a consistent large
state of a running system with `in_quiet`, which does such work and waits for it, giving back
what it returns; before and after the run it simply runs. In Rust, C, C++, Python and Ada.

A step knows how its cycles went so far: how many ended late and how many never started. A
program lowers its own load before the schedule has to stop it.

A component can have a fast part and a slow one: several activities, or a step in a chain
in cycles besides its main ones, each with a name, its rate, its thread and its line in
`crom ps` (`/controller:fast`). They follow the one life cycle of the component. A component
that runs in one way declares it (`schedule`): that is its one cycle and its one line,
`/controller`, which also takes it through its life cycle.

Activities share what they decide without locks: `Shared` for the latest value of
something, `Mailbox` for notices. In C++ and Python they hold values of any type, as they
are, with nothing encoded and no size to declare: the core says which value is the latest
and which ones are being looked at, and a reader looks at its value in place. Where they keep encoded messages (Rust,
Ada, C) their memory is fixed when they are made and bounded: all the buffers
of a `Shared`, or all the cells of a `Mailbox`, take 1 GiB at most (`MAX_EXCHANGE_BYTES`);
more, or memory the system refuses, is an error that says why, never a crash. State too large to copy in every cycle, that one activity
changes in parts and another looks at (a costmap, a particle filter), is `Guarded`: reached
only inside `with`, which holds it, by the activities of its component and the chains with
a step of it, or by those named when it is made, never one inside another (so two of them never lock each other). Its lock inherits priority: an
activity that waits for it raises the holder to its own priority until it lets go, so a
real-time step waits for the section of the other, never for whatever else runs. Free, it
costs one atomic operation and no system call. `crom ps` shows, for each activity, how often
it waited, the longest wait and hold; a cycle late for waiting says for what and who held it
(`it waited 1.8ms for 'costmap', held by map`). A panic (an exception, in C++ and Ada) inside
`with` poisons it: it may be half updated, so every later use is refused until its owner
calls `recover`, which gets the state as it was left. In Rust, C++, Ada and C; not in Python,
whose own lock already serializes everything.

A component can ask for real-time scheduling of its cycles (Rust, C++, Ada and C). The
priority is derived from its deadline, the shorter the higher, and is the same rule in
every process; the memory of the process is kept in RAM, and the cycles can be tied to a
processor. Where the system does not allow it, the error says what to change. New writers
and readers are found by one thread of each process, off the real-time thread: between its
cycles a real-time input only swaps a table that was prepared for it. A real-time input reads
wait-free from writers that help it (fixed ones), and others in at most 16 tries: a read
overtaken every time is busy, counted, and the input keeps its value; an input that asks for
wait-free reads (`wait_free`) refuses a writer that does not help it
([memory](memory.md#fixed-for-real-time)). The
threads that watch (the watch of stuck steps, the threads of activities, the modes of the
daemon) answer ready or failed before the program goes on: one that cannot start is an error
of the start, never a line in a log. A real-time
step must not allocate: with the allocator of CROM (Rust, one line) or `libcrom_watch`
(C, C++ and Ada), every allocation inside one is counted, said and shown by `crom ps`, and
the schedule may make it fault or stop the run (`on_alloc`).

Every step is traced without asking, in a ring of shared memory that costs the component
a few words per step and no system call; a step can mark stretches of its own with a name.
A chain of a run is traced as a whole besides its stages (`/system:chain.rt`): how long each
of its cycles takes from the first stage to the last, and how late it starts.
`crom trace` turns that into figures, a picture along time and histograms, and records it
in the format of YAETS or for Perfetto.

What the cycles of every component are doing (rate, steps, held, withheld, late and skipped cycles,
step times, or a step that does not return) is visible from outside while they run, with
`crom ps`. A program sees the same, in any language: another component's life cycle and
cycles, a topic's writers, rate and age without subscribing to it, and it asks another
component for a transition or parameters without waiting, following how it went
(`component.observe`, `topic_watch`, `manager`): what a supervisor or an adaptation manager
needs, without starting `crom` from code. The views of the system that `crom` prints (the
graph, the topics, the nodes) can be asked in a step and read in a later one, since seeing
other machines takes time (`manager.system_view`, the example `system_lookout`). The graph lists
every end it sees: its topic, node, type, and whether it writes.

## Knowing what is going on

The `crom` command shows the system without taking part in it: rates, ages, sizes, memory,
real connections, and how far behind each reader is. It also lists what exists outside the
machine (ROS 2 nodes, other CROM systems, their topics, services and actions), with less
detail. See [the `crom` command](cli.md).

## A program says what it declares

Any CROM program, in any language, describes itself without running: with
`CROM_DESCRIBE=1` (or `--crom-describe` on its command line) it writes, as YAML, the
components it makes, their cycles (rate, deadline, real time, the state they start in), the
topics they read and write with their types, hashes and freshness contracts, their services,
actions and parameters, and ends. `CROM_DESCRIBE=file.yaml` writes it to a file instead,
apart from whatever the program prints; a directory ending in `/`, one file per process
(`<pid>.yaml`), for a command that starts several.

```
$ CROM_DESCRIBE=1 ros2 run crom_examples relay_cpp
# What this program declares (crom --crom-describe).
crom__describe:
  version: 2
  crom: 0.0.1
  program: "relay_cpp"
/relay:
  crom:
    cycle:
      period: 500ms
      deadline: 500ms
      realtime: try
      priority: 53
      cpus: [1]
      budget: 5ms
      owns: ["input /chatter", "output /relay"]
    inputs:
      /chatter:
        type: example_interfaces/msg/String
        hash: RIHS01_5509d866a579951f2fc6c19577c32605ba16f308cae7b498341d79536d4eb06b
        max_age: 2500ms
    outputs:
      /relay:
        type: example_interfaces/msg/String
        hash: RIHS01_5509d866a579951f2fc6c19577c32605ba16f308cae7b498341d79536d4eb06b
        bytes: 1664
        bytes_realtime: 7168
    memory:
      bytes: 1664
```

(`program:` under `crom__describe` names the executable, `python3.12` for Python. The step
of a component that declares its schedule is the component's own cycle, `cycle:`, D-174.)

Each cycle is said as its execution contract (D-167): its period, or what wakes it
(`sources`) and the least gap between two steps (`min_gap`, from `at_most`), its deadline,
its real time (`try` or `required`) with its priority and processors, its budget, the guarded
states it may hold (`locks`) and the reactions that are not the default. `crom check` reads it
back into the same type, and gives each property a verdict: proven, failing, not proven (with
what is missing) or not applying; what a contract that declares rigor cannot prove is an
error.

An activity, or a stage of a chain, says under its cycle what is its own and where it
runs: `owns: ["output /wheels/command", "shared reader speed"]` and `chains: ["rt"]`. `crom
check` judges the freshness of an input by the cycle that owns the output it reads, not by
the fastest of its component.

The program runs as far as its cycles, in a domain of its own: nothing of the real domain is
touched and no daemon starts. No step runs. Once every cycle it made has started and nothing
was declared for half a second, it writes and ends at once (its exit code does not run). A
program without cycles, with a loop of its own or waiting for something, is described when
nothing was declared for three seconds; its loop runs meanwhile, in that domain of its own.
Parameters are written as a ROS 2 parameter file has them, under `ros__parameters`, with
their limits under `crom`. What ROS 2 gives every node by itself (the services of
parameters and of the life cycle, `/rosout`) is not part of it.

## Checked before it runs

`crom check` asks every process of `crom.system.yaml` what it declares, all at once and
each in a domain of its own, and says whether they fit together:

```
$ crom check
crom check: 4 components in 5 processes (not described: camera)
  ! /chatter has 2 writers (/talker, /talker2): add it to multi: if that is meant
  ! /controller reads /odom with max_age 50ms: /base writes it every 100ms, so it is often older
  ~ process lidar: ended with code 1 before saying what it declares: cannot open /dev/ttyUSB0
    chain scan_to_cmd (/scan → /controller → /cmd_vel): at most 15ms (limit 30ms)
2 errors, 1 warning
```

- Everything read has a writer, and everything called a server, or is said to come from
  outside (`external:`).
- One type, and one definition (hash), per name.
- One writer per topic, unless the topic is in `multi:` (`/tf` and `/tf_static` always
  are), and one server per service and action.
- Freshness that can be met: a `max_age` below the period of its writer is an error; below
  its period plus its deadline (the value of a writer that runs late), a warning.
- Loops of components without cycles, where each value may set off the next without end.
- Timing: whether the real-time activities of each machine fit in its processors, from their
  budgets, with the response time of each. Every property gets a verdict: proven (`PASS`),
  failing (`FAIL`), not proven (`UNKNOWN`, saying what is missing) or not applying (`NA`).
  What the model cannot prove is `UNKNOWN`, never a number: an activity woken by data with
  neither `at_most` nor a deadline, a guarded state shared across processors, a deadline
  longer than the period, an activity not tied to a processor. Without declared rigor a
  `FAIL` or `UNKNOWN` is a warning; of a contract that declares rigor (real time required, a
  deadline with a reaction, `chains:`, `closed: true`) it is an error, and `crom deploy` stops.
- Chains: a path of data with the longest it may take. Its bound is built from proven
  response times only. A stage whose response is not proven (a deadline only declared, a
  component without cycles, one in Python or TypeScript), or a crossing between machines
  without `network:`, makes it not proven: the output says on which hypotheses it would hold
  (`not proven: if ..., it is at most 25ms`), and since a chain declares rigor, that is an
  error.
- A real-time input that reads a writer that gives it no help (not fixed, or a node of ROS 2
  through the gateway): a warning with the bound of the read (16 tries), an error when the
  input asks for wait-free reads (it would refuse it).
- Guarded states: one shared by a real-time activity and one that is not (the real-time one
  waits as long as the other holds it), or by real-time ones with deadlines ten times apart,
  is a warning. The most each is held (`max_hold`, or `sections:` in the file, for any
  holder or for each holder: `nav_state*: {/system_node:goals: 100us, slow: 550us}`) is the
  blocking of the response times; without it, or with a holder nobody declared, the response
  of the activities that wait for it is `UNKNOWN`.
  States made while a program runs are declared as a family (`nav_state*`, D-150).

A program that is about to run can be checked with the rest of the system without being
started again: it describes itself and `crom check system.yaml <process>=<file>` takes that
description for its process.

```yaml
external: [/image_raw]               # written outside the system (a ROS 2 driver)
multi: [/diagnostics]                # several writers, on purpose
chains:
  scan_to_cmd:
    path: [/scan, /controller, /cmd_vel]
    max_latency: 30ms
machines:
  robot:
    processes:
      camera:
        run: ros2 run usb_cam usb_cam_node_exe
        describe: no                 # only runs on the robot: not asked
```

A process that is not a CROM program, fails or says nothing in 15 s (`--timeout`) is a
warning, never hidden; what it might write makes a missing writer a warning that names it.
`describe: <file>` reads a description written before instead (for a cross-compiled
program, or by hand). What runs to describe itself is kept off the network: ROS 2
discovery off, no Zenoh router. `crom check a.yaml b.yaml` checks descriptions alone;
`crom check --live` checks the running domain as it is (without ages, which are only in
descriptions), with what its system file (`--file F`) or the seal of the domain says around it;
with neither, it says so and what they would decide is a warning. `crom deploy` runs `crom check` first: what it finds is said, and stops the
deploy only in a system that declares rigor (`closed: true`, `chains:`). Simple by default,
strict when declared.

## A sealed system

`crom check --seal crom.sealed.yaml` writes what it checked, when it fits together: every
component, the machine it runs on, its ports with their types and definitions, and what is
outside, with a fingerprint (SHA-256). `crom seal crom.sealed.yaml` seals a domain with it
(`closed: true` in `crom.system.yaml`: `crom deploy` does it on every machine, through
`cromd --sealed`):

```
$ crom ps
sealed 3f2a91c4 as robot: complete
...
$ ros2 run crom_examples listener --ros-args -r chatter:=/chater
sealed system: /listener: input /chater (example_interfaces/msg/String) is not in the sealed
system (fingerprint 3f2a91c4)
```

- A component, a port, a type or a definition that is not in the seal is refused when it is
  made, with why, in every language; a component of the seal may start again and connect
  its ports again.
- The seal covers how each cycle runs, not only names and types: its execution contract
  (period or what wakes it, real time, deadline, budget, reactions) and the `max_age` of its
  inputs. A binary whose contract changed is refused when its cycle starts, saying what runs
  and what was checked.
- Nothing is rewired: its connections are the ones that were verified.
- `crom ps` says whether everything sealed for the machine runs (`complete`, or what is
  missing) and how many things were refused; `crom seal` lists the last ones.
- The seal stays in the domain until it is lifted (`crom seal --off`), also if `cromd`
  stops. One that cannot be read, or that was edited after it was sealed (its fingerprint no
  longer matches), refuses everything new: closed, never open by mistake.
- A deployed closed system is good only once everything sealed for the machine runs.

## Built the same everywhere, and signed

The same sources give the same binaries wherever they are built: the CI builds CROM twice,
in two places, and compares them. What a system is made of is said as an SPDX document (`crom
sbom`, and in every release). A release is signed by the authority of the user, whole: every
file of it as it is on the robot (what was built, the sources, the scripts, the units), and
checked by a verifier that lives outside the release before any of it runs, and each time its
daemon starts. Starting a release is a transaction kept in a journal on the robot: a cut
connection or a reboot never leaves it half done, and going back says whether the release
before was restored, failed, or is not known ([deploy](deploy.md#a-switch-is-a-transaction)). And versions do not mix by
accident: a domain runs one format of the store, what is kept on disk is read by every later
version, and what crosses the network only adds ([formats](formats.md),
[deploy](deploy.md#what-runs-is-what-was-built-signed-releases)).

## From the desk to the robot

`crom deploy` puts a described system on its machines from this computer: the environment
locked in the workspace, its packages built here for the robot (or on it), each process as a
service, a release that is checked as it comes up and gone back from when it does not.
`crom doctor` says first what the robot lacks ([deploy](deploy.md)).

A workspace starts from a **profile**: any directory that holds a `crom.system.yaml`.
`crom deploy init --list` shows those found under the directory of the command, the active
workspace and the directories the user names, and `--robot` copies one, setting only how
the robot is reached, its platform and its name; without it, an empty form. `crom` carries
no list of robots, and completion offers what is on disk
([deploy](deploy.md#starting-from-a-robot-crom-deploy-init)).

What is the user's to say for every workspace is one optional YAML file,
`~/.config/crom/crom.yaml`: the ROS 2 distribution and the channels of a new environment,
in their order, and where profiles are looked for. `crom config` says what is in force and
where each value comes from. It never changes what a described workspace deploys: that is
read from the workspace, whose `crom.system.yaml` may say its own distribution and
channels ([deploy](deploy.md#your-settings-configcromcromyaml)).

## Languages and platforms

- **Rust**, **C++**, **Python**, **Ada** and **TypeScript** APIs, with the same model in all of
  them, and a **C** interface as the stable boundary underneath. A component in one language talks to
  components in the others.
- **Linux**. macOS and Windows are planned, without real-time guarantees.
- ROS 2 **Rolling**, **Lyrical** and **Jazzy**, each built and tested in the CI. Not Humble: it
  has no type hashes, which the protocol of `rmw_zenoh` uses to tell types apart, and its
  support ends in May 2027.

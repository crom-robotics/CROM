# crom_stress

The bench that takes CROM to its limits and checks that it does not fail (D-164,
`docs/design.md` section 8.28). Each scenario starts processes in a domain of its own,
checks invariants from what they report and what the domain shows, and writes a report.
Every scenario is reproducible from its seed. It covers the dimensions **scale**,
**faults**, **dynamics**, **duration**, **real time under load** and **network**; the
dimension **concurrency and memory** is run by the tools listed at the end.

## Running it

```sh
cargo build -p crom-stress -p cromd
crom_stress list
crom_stress run <scenario|all> [--level quick|full] [--seed N] [--out DIR] [--cromd PATH] [--shm-mount DIR] [--duration SECS|Nm|Nh]
cargo test -p crom-stress          # every scenario at the quick level, seed 1 (CROM_STRESS_SEED=N for another)
```

- `--level quick` (default): seconds per scenario, no sudo; all of them in well under three
  minutes, a minute more for `soak` and another for the network and `shm_full`. `--level full`: every scenario at its limit;
  announced and launched by hand.
- `--seed N`: the seed of the run (random by default; always printed). Kill times, sizes and
  request values come from it.
- `--out DIR`: where logs and reports go (default `~/.cache/crom_stress/run-<time>`).
- `--cromd PATH`: the daemon, for the scenarios that run it (by default the `cromd` next to
  `crom_stress`, then `CROM_STRESS_CROMD`, then the `PATH`).
- `--shm-mount DIR`: a small dedicated tmpfs for `shm_full`, instead of the one it mounts in a
  mount namespace of its own (see below).
- `--duration SECS|Nm|Nh`: how long `soak` runs, at either level (30 s to 8 h; by default 60 s
  quick, 2 h full).

The exit code is 0 when every invariant held, 1 otherwise. Each scenario leaves in
`DIR/<scenario>/` its `report.txt` and `report.json` (the seed, every invariant with what was
seen, the measures), and the logs: one JSON lines file per process (`<name>.jsonl`, what it
did and saw), its stderr (`<name>.err`) and the log of each cromd started (`cromd-N.log`).
`DIR/summary.txt` lists the result of each scenario. A scenario that cannot run here (no
namespaces for the user, no ROS 2) says `UNTESTED` with why, and does not fail the run.

## How it works

The orchestrator (`crom_stress run`) creates a private domain directory in `/dev/shm`
(`CROM_SHM_DIR`, its own `ROS_DOMAIN_ID`, `CROM_AUTOSTART=0`) and starts workers, the same
binary as `crom_stress worker <role> <json>`, each in its own process group. It tells them
what to do through their stdin (`go`, `finish`, `status`, `exit`) and they answer through
their stdout (`ready`, `done`, ...). Every topic stays on the machine (`Options::local`),
except in the network scenarios, which run on several machines (below).

What travels is a `std_msgs/msg/UInt8MultiArray` written as bytes (`connect_out_bytes`): its
data carries the writer id, the topic id, flags (last message, expected to be refused), a
sequence number, a monotonic stamp, its length and a checksum of everything else, with a
fill that depends on writer and number. A reader finds torn or corrupt messages, messages
of another topic, repeated or backwards numbers and skipped ones, and measures latency.

The orchestrator also samples every process (`/proc/<pid>/status` and `/proc/<pid>/fd`)
every 200 ms, and keeps two watchdogs: one per wait (a process that does not answer in time
fails the scenario; one that does not end when told is killed with SIGKILL and counted as
hung) and one per scenario (past its budget and a minute of grace, every process is killed
and the bench ends with code 4).

Every scenario checks, at its end:

- every process ended cleanly when told (exit code 0, not hung, no signal), except those
  killed on purpose;
- RSS, descriptors and threads stopped growing after warm-up (the largest value of the
  second half of the steady window against the first: at most 16 MiB or 20 % more RSS, two
  more descriptors, one more thread; `soak` uses the finer rule of the resource watcher,
  below);
- nothing left in the domain directory but the files of the domain itself
  (`Domain::FILES`); where cromd runs, first that the daemon cleaned after the killed
  processes, then that it stopped when asked.

## Scenarios

| Scenario | Quick | Full |
|---|---|---|
| `many_topics` | 4 processes x 25 topics, 2 readers per topic, 3 s at 100 Hz | 32 x 200, 4 readers, 60 s at 50 Hz |
| `max_readers` | 64 readers (the default limit) in 4 processes, 1 round | the same, 20 rounds |
| `big_messages` | fixed output of 1 MiB, elastic up to 1 MiB | fixed 16 MiB, elastic up to 64 MiB |
| `many_services` | 4 servers x 16 clients x 50 requests, 8 in flight | 16 x 64 x 10000, 16 in flight |
| `high_rate` | flat out 2 s, then 10 kHz 2 s, 3 readers | 30 s each |
| `kill_writers` | 3 topics x 2 writers, 30 kills, 2 readers | 8 x 3, 1500 kills, 4 readers |
| `kill_readers` | 3 topics, 4 readers, 30 kills | 6 topics, 8 readers, 1500 kills |
| `kill_daemon` | 3 kills of cromd | 30 |
| `exhaustion` | 500 topics with 12, 64 and 256 descriptors | 5000 topics |
| `shm_full` | a tmpfs of 16 MiB, 4 racers | 64 MiB, 8 racers |
| `remap_storm` | 4 topics, 4 writers moving, 3 readers switching, 2 moved from outside, 4 s at 500 Hz | 6 topics, 8 writers, 6 + 3 readers, 10 min |
| `churn` | 40 processes born (4 at once, 1 in 4 killed), components made in a loop | 3000 processes, 8 at once |
| `lifecycle_100hz` | 3 phases of 300 transitions at 100 Hz | 3 phases of 30000 |
| `reconfigure` | 3 setters, 3 s, as fast as answered | 6 setters, 5 min |
| `mode_storm` | 4 components, 4 modes, 2 askers for 3 s | 6 components, 10 min |
| `soak` | 60 s | 2 h (`--duration`, at most 8 h) |
| `rt_under_load` | a real-time chain at 1 kHz, 7 s, and cyclictest 7 s, under load | 1, 2 and 5 kHz, 240 s each and cyclictest as long (`CROM_STRESS_RT_SECS`) |
| `nonrt_under_load` | ordinary cycles at 1 kHz, 500 Hz and 250 Hz, 6 s, under load | 120 s (`CROM_STRESS_RT_SECS`) |
| `rt_churn` | a real-time chain at 1 kHz, 10 s (cyclictest 5 s), under load, a kill every 150 to 600 ms | 2 kHz, 180 s (cyclictest 60 s) |
| `two_machines` | 100 Hz, 6 s of clean link then some 50 s of netem with 3 cuts: two shorter than the routers' `wait_before_close` (0.5 to 4 s), one longer (6 to 8 s) | 200 Hz, 60 s clean then 540 s or more, 20 cuts in turn shorter (0.5 to 4 s) and longer (6 to 15 s) than `wait_before_close`, one of them of 70 s (past the lease), netem changed every 60 s |
| `ros2_bridge_load` | 200 Hz and 64 KiB at 5 Hz both ways through ROS 2, services at 100 Hz both ways, 5 s clean and 8 s of netem | 500 Hz, 60 s clean and 300 s of netem changed every 60 s |

### Scale

- **`many_topics`**: P processes write T topics each and read the topics of the R processes
  that follow them, latest value only. Invariants: no torn or corrupt message, numbers
  strictly increasing per writer and topic (skips counted, allowed by latest-only reads), no
  message of another topic, every reader sees the last message of every topic it reads, every
  write succeeds.
- **`max_readers`**: one writer with the default options (64 readers); 64 readers in four
  processes all read; one more, in a process of its own, is refused with an error that says
  why and keeps running; when a reader process leaves, the refused one takes its place; the
  writer counts its readers right at each step and none once they all left. An output asking
  for more readers than a slot can have is refused.
- **`big_messages`**: a fixed output written in place (`set_with`) with sizes up to its
  capacity, the capacity itself included, and an elastic output (`set`) growing by four up
  to its largest size; then held at the largest size (the steady window). Invariants:
  checksums, the largest messages read whole, a message one byte larger than the fixed
  capacity refused (by `set` and by `set_with`) with nothing published (the next message
  takes the next number and no reader ever sees the refused one), bytes that are not CDR
  refused.
- **`many_services`**: S servers (`AddTwoInts`), each asked by C clients spread over S
  processes, each client with a window of requests in flight, up to R requests. Each client
  is answered on a reply topic of its own (D-171), whose history holds its own window several
  times over, whatever the other clients ask, so nothing may be lost. Invariants: every request answered exactly once with the right sum (the request
  carries the client and its number), none lost, every request served once, no error.
  Measures: requests per second and latency of the round trip.
- **`high_rate`**: one writer as fast as it can, then paced at 10 kHz, with three readers
  that wait on the topic. Invariants: checksums, numbers increasing, last message seen.
  Measures: the rate of each phase and the latency percentiles (p50 to max) of each reader
  in each phase.

### Faults

- **`kill_writers`** (runs cromd): writers of big messages (half fixed and written in place,
  half elastic), writing as fast as they can, killed with SIGKILL at random moments (seeded)
  and replaced by new ones; readers keep reading (one draining every writer, the others
  latest only). Invariants: no torn or corrupt message ever read, readers never crash or
  hang, the slots of the killed writers are taken back while their topics are still read,
  the last message of the writers alive at the end is seen, nothing left at the end.
- **`kill_readers`** (runs cromd): readers killed at random while a writer publishes as
  fast as it can on topics with few reader places (readers + 2), so that a place not taken
  back soon refuses new readers. Invariants: every new reader reads, the writer counts
  exactly the readers alive and no place is held by a dead process, writes never fail, the
  slowest write under 1 s.
- **`kill_daemon`** (runs cromd): cromd killed with SIGKILL while a writer and a reader run;
  in each round a victim writer and reader are killed while there is no daemon. Invariants:
  data flows without the daemon, cromd starts again, and once started it takes back the slot
  of the dead writer and the places of the dead reader; nothing left at the end.
- **`exhaustion`**: processes run under `prlimit --nofile` (12, 64 and 256 descriptors)
  open topics until the system refuses. Invariants: a clean error, never a crash; what was
  opened still works (writes and reads); after giving some back, as many can be opened
  again; a writer and a reader running beside them are not affected; nothing left (no half
  made slot).
- **`shm_full`**: `/dev/shm` full, **only on a small tmpfs of its own**: filling the real
  `/dev/shm` would hurt the whole machine. Without `--shm-mount` the bench runs the scenario
  again inside a user and mount namespace (`unshare --user --map-root-user --mount`), where it
  is root and mounts a tmpfs of 16 MiB (64 MiB full) over an empty directory of the run; the
  tmpfs goes with the namespace. With `--shm-mount DIR` it takes that one instead, and refuses
  a directory that is not the mount point of a tmpfs, `/dev/shm` itself, or a tmpfs larger
  than 1 GiB. A writer and a reader run throughout and an elastic output writes small
  messages; then racers (several processes at once, with files, `CROM_SEAL=0`) and a process
  with sealed memory open fixed topics until refused, and the last bytes are taken by a file,
  as any program could leave; the elastic output grows past what is left and goes back to
  small messages; a component of a domain first used now starts; then the racers leave and a
  last process opens half as many topics again. Invariants: every racer is told clearly that
  shared memory ran out ("no room in shared memory ...") and what it was admitted works
  (writes and reads); the elastic output is refused clearly and keeps writing what fits; the
  component of the new domain is refused clearly; no SIGBUS, nobody crashes or hangs; the
  writer and the reader beside them are not touched; once space comes back, as much is
  admitted again; nothing left. What it found is fixed, each a deterministic test in
  `tests/found.rs`: a component of a domain first used while shared memory was full died of
  SIGBUS (a file given its length before its memory, kept when that failed), and each output
  refused for want of memory left its registry file.

### Dynamics

Messages carry, in the upper bits of their flags, the visit of their writer (how many times
it moved) or the level of a parameter a component saw; their number counts within the visit.

- **`remap_storm`**: writers (half elastic, half fixed and written in place, all with a
  history of 256) move their output to another topic every 40 to 250 ms (`Out::remap`);
  readers that drain switch by themselves (`remap`, and every third switch
  `remap_when_ready`), and others are moved from outside by the bench (`crom::remote::remap`,
  as `crom remap`). Each writer logs its visits (topic, when it began and ended, how many it
  wrote) and each reader its stays on a topic (when they began and ended, the longest time
  without looking, what it read of each writer and visit). Invariants: no torn message;
  after a switch only messages of the new topic; numbers grow per writer and visit within a
  stay; nothing skipped within a visit while the reader looks in time; a visit that began
  after a reader came to its topic and ended before it left is read whole, from its first
  message to its last (a writer that appears while a reader is there gives it all it writes,
  with history); excused, and counted, a reader that did not look for longer than the visit
  lasted or the history covers; every remap asked from outside made, and seen by its reader
  in the order asked; every write and move succeeds; the last message of the writers on each
  reader's last topic is seen.
- **`churn`** (runs cromd): processes born and dying in a loop, a few at once, each writing a
  topic, reading another and asking a service for 100 to 400 ms, one in four killed; in a
  long-lived process, components made and dropped in a loop (ports, a client, a server). A
  writer, a reader, a server, a client asking without end and a reader switching between the
  topics of the processes that come and go keep working. Invariants: the processes not killed
  did all they tried without error; the long-lived ones never fail, never stall (a second
  without data, two without an answer) and every request is answered once, by a server with
  the default reply history (each client has a reply topic of its own, D-171); the reader
  places and the reply topics of the killed ones are taken back while the long-lived writer
  and server live; resources of the long-lived processes stop growing (the server's
  descriptors follow its live clients, a reply topic each); the daemon cleans after the
  killed ones and nothing is left.
- **`lifecycle_100hz`**: a managed component that refuses one activation in five, stepping
  every millisecond, driven at 100 Hz through its status page (`crom::manage::transition`, as
  `crom lifecycle set`), then through the services of ROS 2 (`change_state`, `get_state`),
  then both at once. Invariants: every transition is answered once, in time; with one
  requester the state seen after each answer is the one asked; the code of each transition
  ran once per transition answered done, and each refusal was told; no step ran while it was
  not active (the core's rule: a component that is not active publishes nothing), and every
  transition started where it was. Resources are steady from the last phase on, once every
  requester is there: each client of a service costs its server a reply topic while it lives.
- **`reconfigure`**: setters change parameters of a component that steps every millisecond,
  as fast as it answers (`crom::manage::set_parameters`, half of them through a `Manager`):
  `s<k>` alone and `a<k>` with `b<k>` in one request, always growing; the component changes
  one of its own every step meanwhile. Invariants: every change answered and taken; a value
  seen in a step never goes back; parameters set in one request are seen together; the last
  value set is the one the component has and the one read back.
- **`mode_storm`** (runs cromd): components with a life cycle and a parameter `level`, and a
  table of modes from all of them at work to one alone, each mode giving its own level; two
  processes ask for modes every 2 to 20 ms (`Modes::set` and `crom::modes::send`), then the
  bench asks for the last one. Invariants: the last mode asked is reached; every component is
  at work or not as it says, with its level; after it is reached no component writes as in
  another mode (a level that is not the mode's, or one that should be still); the epoch of
  the modes grew once per mode reached (by the history) and never went back; every request
  was reached or superseded, numbered in order.

### Duration

- **`soak`** (runs cromd): the workloads above mixed for a long time. For the whole run: a
  writer at 200 Hz of a topic with history (256) and of a fixed topic written in place, a
  reader that drains and one that takes the latest, and a server. Around them, in a loop at
  seeded random moments: writers of big messages (half fixed in place, half elastic with
  history, so they grow and move) killed with SIGKILL and replaced; readers killed and
  replaced on topics with few places; processes of clients born, asking a few hundred
  requests and leaving; and, early in the run, cromd killed while a writer and a reader die,
  then started again. Invariants: those of the workloads (no torn message, numbers
  increasing, last messages seen, every write succeeds, every request answered once and
  served once, the slots and places of the dead taken back, data flowing without the daemon
  and a new daemon cleaning after the dead), and the resources bounded (below); every
  process ends cleanly when told, the daemon cleans the domain and stops when asked, nothing
  is left in the domain directory nor in `/dev/shm`. The full level is 2 h, so the whole bench
  at the full level stays within 8 hours. Pending (its quick test is ignored until then): a
  reader that opens the memory of a writer killed but not yet collected now and then takes it
  for corrupt memory; `crom-shm` test
  `a_writer_that_ended_but_is_not_collected_yet_is_gone_not_corrupt`.

The resource watcher (`src/watch.rs`) is what judges the duration; any scenario can start
one (`Watcher::start`, `steady_from_now`, `steady_until_now`, `finish` once its processes
ended). It samples every process the bench started (found as its children: workers and
cromd) from `/proc` (RSS, anonymous and shared RSS, segments of shared memory mapped,
descriptors, threads) and what the scenario holds in its domain
directory (entries, KiB) and in `/dev/shm` outside it (entries named `crom-...-<pid>` after
one of its processes), about 3600 times a run (every 0.5 s to 4 s). It writes
`resources.csv` and `files.csv` as it goes. The rule: the steady part of each process's life
(after the scenario's warm-up, and after its own warm-up of the same length for one started
late, as cromd again) is cut into 8 equal windows, and the floor (the smallest sample) of
each window is taken. Allocator noise and transient buffers raise peaks, never every sample
of a window, so a floor moves only when something is kept. Memory is judged as the process's own (anonymous RSS:
where a leak of the heap shows) and the segments of shared memory it maps (where a leak of
mappings shows); the total RSS also counts the pages of mapped segments a reader happened to
touch, which go up and down with the slots alive (a reader that drains maps the history of
each slot), so it is in the series but not judged. It fails when the last floor is above the
first by more than a tolerance (anonymous RSS 8 MiB or 10 %, eight mappings, two
descriptors, one thread, domain entries 4 or 10 %, domain 16 MiB or 10 %, nothing more in
`/dev/shm`), which absorbs a one-off shift (an arena added, a slot not yet cleaned), or
when, for anonymous RSS and the bytes of the domain, the floor rises in every window by
1 MiB or 2 % in all: a slow leak under the tolerance, which unrelated noise does not produce
over seven windows in a row. A heap may also step once past the tolerance and then hold
(glibc keeps big blocks in the heap once the first ones are freed: a reader that drains
takes a scratch buffer as large as a message for each history it opens): anonymous RSS
fails past the tolerance only while it still rises in the second half of the steady part
by more than 1 MiB or 2 %.
Processes that live less than a quarter of the steady part (killed ones, clients) are not
judged one by one: what they leave is, in the domain, in `/dev/shm` and in the daemon. The
report gives, per kind of process, its floors at the start and the end of its steady life.
The writers of `soak` use few distinct sizes: the readers count each size they see, and that
count must not be what grows.

### Real time under load

Needs `stress-ng` (and `cyclictest`, package rt-tests, for the kernel baseline) in the
`PATH`, and real time for the user (`ulimit -r` 90 or more, `ulimit -l unlimited`); without
them a scenario says `skipped: ...` among its untested lines and passes. The real-time chain
runs on the fastest processor but the first; stress-ng saturates up to 8 others (its siblings
first, then those sharing its last cache, fastest first): `--cpu`, two `--vm` of 256 MiB
(512 MiB at the full level), `--cache` and `--hdd` writing in `~/.cache/crom_tmp` (never
`/tmp`, which is memory). It is killed whole (its process group) at the end.

The worker `rt_cycler` is a chain (`crom::run`) of two components: the first takes the input
from a writer, the second writes the output to a reader; together they work a twentieth of
the period. Real time is asked as CROM grants it (`Schedule::realtime(Required)` and
`cpu(n)`: `SCHED_FIFO` at the priority of the deadline, 80 at 1 kHz, the memory locked, the
thread pinned). Every cycle it stamps the start of its first step and the end of its last
one, and keeps what CROM told the step (its lateness, the late and skipped cycles so far),
in memory taken before the run. At its end it rebuilds CROM's drift-free schedule from its
own stamps (8.2: whole periods that went by are dropped) and compares cycle by cycle. In
real time the phase comes from its stamps alone; an ordinary thread never wakes on time (the
timer slack), so its phase is CROM's. A cycle ending within 30 us of its deadline may be
counted either way.

- **`rt_under_load`**: cyclictest under the load, on the same processor at the same priority
  and period, as long as the chain; then the chain with its writer and reader. Measures:
  start latency (p50 to worst), jitter, the work of a cycle, the time from CROM's start of
  the cycle to its step, the age of the input when read, the latency of the output to its
  reader, the busy share of the loaded processors. Invariants: real time granted (priority,
  processor); CROM's late cycles are those measured, cycle by cycle, and so are its skipped
  ones; CROM never says a cycle started later than its step did; **no late cycle**, unless
  the kernel alone (cyclictest's worst) went past the slack (period minus the p99 work):
  then the run is reported `KERNEL-LIMITED, not judged` with its numbers among the untested
  lines of the report; the data invariants (no torn message, numbers increasing, last message
  seen, every write succeeds); the load ran the whole time.
- **`nonrt_under_load`**: three ordinary chains (no real time) under the same load, beside
  the same cycles without CROM (`rt_bare`: a thread that sleeps until each instant and does
  the same work). Invariants: CROM's late cycles are those measured (outside real time CROM
  may end a cycle after our stamp, or start its step well after its own start: counted and
  said, its instant followed); late cycles at most 2 % plus twice the share of the same
  cycles without CROM; no gap between two cycles over 100 ms; the data invariants.
- **`rt_churn`** (runs cromd): the real-time chain under the same load while, at seeded
  moments, the writer of its input, a reader of its output and a bystander (writing and
  reading a topic of its own) are killed and started again, and two writers publish at
  10 kHz to a reader. Invariants: those of `rt_under_load`, and the 10 kHz topics whole.
  It found that finding a new writer of a real-time input, done between cycles, made the
  next cycle late in a crowded domain; since D-170 the discoverer does it on its own thread.
  The test `tests/rt_discovery.rs` keeps it: a 1 kHz real-time cycle (600 µs of work) while
  writers of its input are replaced among 2000 topics of another process, no late cycle.
  Its reference is the same cycle without CROM (`crom_stress bare <cpu> <priority>
  <period_us> <work_us> <cycles>`: real time on the same processor and priority, the same
  work), run right after in the same domain and churn when CROM had late cycles: if it
  misses deadlines too, the run says `PLATFORM-LIMITED, not judged` with both counts.

### Network

Machines without root (`src/ns.rs`): the bench makes a user namespace where it is root
(`unshare --user --map-root-user`), and in it one network and host name per machine, held by
a sleeping process each; programs run on a machine through `nsenter` into its namespaces. Two
machines are joined by a veth pair (`10.77.0.1` and `10.77.0.2`), netem is put on what each
side sends (`tc qdisc replace ... netem`), and a cut takes one side down and up again (`ip
link set`), which cuts both ways. Each machine has its own domain directory (the same domain
number), its own Zenoh router (`rmw_zenohd`, listening on 7447 of its machine; the first one
connects to the second, as routers of two machines do) and, where the scenario says, its own
cromd, a peer of its router (`CROM_ZENOH_ROUTER`). Everything goes with the namespaces at the
end. The routers are stopped with SIGTERM and their memory, descriptors and threads are
watched as the rest.

Netem profiles keep what TCP carries under loss (about MSS / RTT x 1.22 / sqrt(loss), some
350 KB/s at 0.3 % and 40 ms each way) above what the scenarios send: the first is 20 ms
+- 5 ms, 0.3 % loss, 1 % duplicated, 5 % reordered; later ones (full level) 1 to 40 ms with up
to a third of jitter, up to 0.3 % loss, 3 % duplicated and 10 % reordered. Over such a link a
reader is told what it lost and when (`timeline` on an input: the stamps around each skip,
silences over 150 ms and stale stretches, arrivals over 500 ms old: a backlog being drained),
and so are the clients (`asker` and `goal_client`: when each request given up was asked and
given up, and when answers were told lost).

- **`two_machines`**: two CROM machines, each with its cromd and router. a writes a topic with
  history (256), one latest-only and a big elastic one (16 to 48 KiB, history 64, 2 Hz: lent
  to Zenoh) to b; b writes one with history and one latest-only to a; a reader on a reads a's
  topic with history through shared memory; a server on each machine is asked from the other
  (50 Hz, 32 in flight, a request given up after 2 s, as an application would); an action
  server on a pursues Fibonacci goals asked from b (one every 100 ms, a goal of order 0
  refused, one more number every 20 ms, given up after 4 s). First the link is clean, then
  under netem with cuts at seeded moments, in turn shorter and longer than the routers'
  `wait_before_close` (5 s in `rmw_zenohd`; `CROM_STRESS_WAIT_BEFORE_CLOSE_MS` sets another on
  both routers), each followed by time to come back before the next, and the run goes on after
  the last one for as long as it may take to come back (the end stops asking). Invariants: no torn message; numbers never go back
  nor repeat per writer (netem's duplicates never show, nor does a's own data come back to a's
  reader through the network); every reader sees the last message of its writers; over the
  clean link topics with history lose nothing, every request is answered and every goal
  ends; always every request answered once and right, or given up or told lost (D-171), none
  untold, and every goal decided once and ended once, with its result, or given up, none open
  at the end; after each cut heals fresh communication resumes on every channel (each topic,
  the answers of each client, the ends of goals) within twice the cut plus 5 s, 10 s past the
  lease of the router link (60 s), which then closes and is made again (`resume_bound_ns`
  says why); no process crashes; resources bounded (routers included); both domains clean at
  the end; topics with history lose nothing away from a cut or a change of profile (the
  gateway publishes them with congestion control `Block`: it waits for the link, its writers
  never do, D-175), and nothing near a cut shorter than `wait_before_close` (the link holds);
  what they lose near a longer one is all counted where it is read: what each
  drain skipped is what the core counted lost and the drain said. Counted and reported, not
  judged: what topics with history lose near a cut or a change of profile, what
  latest-only topics skip, requests given up, late or told lost, the slowest channel to come
  back after each cut, how many times router a made the link again (`router_links_remade`, from
  its log; the routers' logs are kept in `router_a.out` and `router_b.out`, `CROM_STRESS_ROUTER_LOG`
  sets their `RUST_LOG`). Measured on a laptop (2026-12-25): fresh communication back 0.4 to
  7.5 s after cuts of 0.5 to 3 s (quick, 8 seeds; 14 of 16 cuts under 3.3 s), at worst 8.2 s
  after a cut of 2.8 s (full, 20 cuts of 1.2 to 12.6 s), 4.0 s after the cut of 70 s.
  Topics with history across machines (D-175), lost / counted: before, quick seeds 1 to 5
  lost 47 and counted none, full seed 1 lost 97 166 and counted none; after, quick seeds 1 to 5
  lose none, full seed 1 lost 100 776 to 107 198 in three runs, every one counted. A cut longer
  than 5 s closes the link between the routers (`rmw_zenohd`'s `block.wait_before_close`, with
  or without D-175), and they make it again by themselves. In two of four full runs (seed 1)
  communication seemed not to come back after the last cut: the bench's own fault, found
  2026-12-28 with the routers' logs. The cut of 70 s pushed the later ones back until the last
  healed 0.3 s before the end, which stops asking at once and waits 5 s for the last messages,
  while the link, closed during that cut, was made again 3.5 s after it healed; the plan now
  leaves time after every cut: full seed 1, every channel back within 9.3 s of each of its 20 cuts,
  the link made again 10 times, nothing lost near a shorter cut; quick seeds 1 to 5 pass. Left
  open: in 3 of 6 full runs one message was read whole but wrong (design 13.20).
  What it found is fixed, each a deterministic test in `tests/found.rs`: results of goals that
  end in another order than they were asked for never reached their client, on one machine as
  well (a client kept only the highest request number answered); and the gateway never sent
  the first message of a writer that came while a subscriber outside listened, nor the first
  one after an elastic output grew.
- **`ros2_bridge_load`**: CROM on a (cromd and router), ROS 2 on b (`rclpy` nodes with
  `rmw_zenoh`, `ros2/nodes.py`, written next to the logs): two relays republish what CROM
  writes (200 Hz small, 32 to 64 KiB at 5 Hz) back to CROM byte for byte, so every message
  crosses CROM to ROS 2 and ROS 2 to CROM and is checked whole by CROM's reader; a ROS 2
  server asked by a CROM client and a CROM server asked by a ROS 2 client (100 Hz each,
  given up after 3 s); beside them, the reference, a ROS 2 client on a asking the ROS 2 server
  across the same link. First over a clean link, then under netem. Invariants: `ros2 node
  list` shows the CROM components; no torn message, numbers never back, the last messages
  back; what is counted lost coming from ROS 2 (a jump in the numbers of a relay, D-175)
  did not come back; over the clean link every request answered once and right, both ways; under netem a
  request crossing the bridge is lost no more often than between two ROS 2 nodes (the
  reference) beyond chance (three standard deviations of the difference of the two shares and
  half a percent), none answered wrong; resources bounded; nothing left. Measured: round trip
  CROM to ROS 2 to CROM, the share of requests unanswered per path. `crom_dds_bridge` is not
  started: it is a colcon-built program (rclcpp on a DDS middleware) and the bench is one
  cargo crate; the report says so among its untested lines.

Needs `unshare`, `nsenter`, `ip` and `tc` (util-linux, iproute2), user namespaces allowed to
make network namespaces, `rmw_zenohd` (ROS 2 sourced, or `CROM_STRESS_ZENOHD`) and, for the
bridge, `python3` with `rclpy`, `std_msgs` and `example_interfaces`; otherwise the scenario
says `UNTESTED` with why (as in a CI container).

### Concurrency and memory

Not scenarios of this crate: tools that run beside it (8.28).

| Tool | What it checks | How to run it |
|---|---|---|
| loom (`crom/verify`) | every interleaving of the protocols: the store, the rings, requests, the black box, and since D-164 a writer that moves and a reader that inherits by lineage (D-165, `loom_reshape`), the two-phase acceptance against a writer (D-166, `loom_accept`), the stuck watch (D-168, `loom_watch`), the clock's seqlock and futex wait (D-168, `loom_clock`), a client's reply topic (D-171, `loom_reply`); each with broken variants its tests show it catches | `RUSTFLAGS="--cfg loom" LOOM_MAX_PREEMPTIONS=3 cargo test --manifest-path verify/Cargo.toml --release --test loom_reshape ...` (CI `verify`) |
| Miri | undefined behaviour in the lib tests of `crom-core`, `crom-idl`, `crom-shm`, `crom` and the tests of `crom-formats`; what Miri cannot run says why with `cfg_attr(miri, ignore)` | `tools/miri.sh [crate...]` (weekly `miri.yml`) |
| cargo fuzz (`crom/fuzz`) | `cdr` (several types), `msg`, `yaml`, `abi` (arguments of the C interface, interleavings of making and destroying), `system` (system file with modes, the description v1 and v2, the modes table), `recording` (MCAP, QoS, traces, black box frames); seeds in `crom/fuzz/seeds` | `tools/fuzz.sh [seconds] [target...]` (CI 20 s each, weekly `fuzz.yml` 600 s) |
| Sanitizers | libcrom_c with Rust's sanitizer, the C program of `crom-sys` and the gtests of `crom_cpp` with gcc's, the tests of `crom-sys`: AddressSanitizer with UBSan and LeakSanitizer, then ThreadSanitizer | `tools/sanitizers.sh [address\|thread]` (CI `sanitizers`) |

What they found is in `crom-sys/tests/fuzz_found.rs` (ignored until fixed).

## What needs sudo

Nothing. The network scenarios and `shm_full` are root only in a user namespace of their own.
`--shm-mount` still takes a tmpfs mounted by hand (with sudo) for whoever prefers it.

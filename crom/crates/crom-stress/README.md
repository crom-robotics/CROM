# crom_stress

The bench that takes CROM to its limits and checks that it does not fail (D-164,
`docs/design.md` section 8.28). Each scenario starts processes in a domain of its own,
checks invariants from what they report and what the domain shows, and writes a report.
Every scenario is reproducible from its seed. This first part covers two dimensions:
**scale** and **faults**.

## Running it

```sh
cargo build -p crom-stress -p cromd
crom_stress list
crom_stress run <scenario|all> [--level quick|full] [--seed N] [--out DIR] [--cromd PATH] [--shm-mount DIR]
cargo test -p crom-stress          # every scenario at the quick level, seed 1 (CROM_STRESS_SEED=N for another)
```

- `--level quick` (default): seconds per scenario, no sudo; all of them in well under three
  minutes. `--level full`: every scenario at its limit; announced and launched by hand.
- `--seed N`: the seed of the run (random by default; always printed). Kill times, sizes and
  request values come from it.
- `--out DIR`: where logs and reports go (default `~/.cache/crom_stress/run-<time>`).
- `--cromd PATH`: the daemon, for the scenarios that run it (by default the `cromd` next to
  `crom_stress`, then `CROM_STRESS_CROMD`, then the `PATH`).
- `--shm-mount DIR`: a small dedicated tmpfs for `shm_full` (see below).

The exit code is 0 when every invariant held, 1 otherwise. Each scenario leaves in
`DIR/<scenario>/` its `report.txt` and `report.json` (the seed, every invariant with what was
seen, the measures), and the logs: one JSON lines file per process (`<name>.jsonl`, what it
did and saw), its stderr (`<name>.err`) and the log of each cromd started (`cromd-N.log`).
`DIR/summary.txt` lists the result of each scenario.

## How it works

The orchestrator (`crom_stress run`) creates a private domain directory in `/dev/shm`
(`CROM_SHM_DIR`, its own `ROS_DOMAIN_ID`, `CROM_AUTOSTART=0`) and starts workers, the same
binary as `crom_stress worker <role> <json>`, each in its own process group. It tells them
what to do through their stdin (`go`, `finish`, `status`, `exit`) and they answer through
their stdout (`ready`, `done`, ...). Every topic stays on the machine (`Options::local`).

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
  more descriptors, one more thread);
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
| `shm_full` | not run | a small dedicated tmpfs filled (needs sudo to mount) |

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
  processes, each client with a window of requests in flight, up to R requests. The server
  history is large enough for every request in flight several times over, so nothing may be
  lost. Invariants: every request answered exactly once with the right sum (the request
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
- **`shm_full`**: `/dev/shm` full, **only at the full level and only on a small dedicated
  tmpfs** given with `--shm-mount`: filling the real `/dev/shm` would hurt the whole machine.
  The bench refuses a directory that is not the mount point of a tmpfs, `/dev/shm` itself,
  or a tmpfs larger than 1 GiB. Processes create fixed topics until the tmpfs is full (with
  files, `CROM_SEAL=0`, and with sealed memory) and an elastic output grows past what is
  free. Invariants: errors, never a crash (no SIGBUS), a writer and a reader beside them
  unaffected, nothing left. To run it:

  ```sh
  sudo mkdir -p /mnt/crom-stress-shm
  sudo mount -t tmpfs -o size=64m,mode=1777 tmpfs /mnt/crom-stress-shm
  crom_stress run shm_full --level full --shm-mount /mnt/crom-stress-shm
  sudo umount /mnt/crom-stress-shm
  ```

## What needs sudo

Only mounting the tmpfs of `shm_full`. Everything else runs as the user.

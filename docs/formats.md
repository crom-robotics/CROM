# Formats and their versions

What CROM writes has a format, and every format a version. Three rules say what happens
when versions meet.

## Shared memory: one version per domain

The store lives in shared memory and is made again when its processes start: it has no
past to keep. A domain is of one **format of the store**, `crom_shm::STORE_FORMAT`, which
sums up the formats of all its segments. The first process of a domain leaves it there
(`.format`); a process of another format does not join it, and says why, once:

```
this domain is used by processes of format 1 of the CROM store, and this program is of
format 2: a domain runs one version of CROM; stop its processes (and cromd) and start them again
```

A format left by processes that are all gone is taken over by the next one. A test of
`crom-shm` lists every segment with its version: changing one without raising
`STORE_FORMAT`, and without a line here, fails.

| Store format | Since | Segments |
|---|---|---|
| 1 | 0.0.1 | slot 4, history 2, status 5, control 1, mailbox 1, trace 1, black box ring 1, clock 1, lifeline 1, faults 1 |
| 2 | 0.0.1 | status 6: what guarded states did to the steps of each cycle (waits, longest wait, longest hold) |
| 3 | 0.0.1 | control 2: each rule of a remap has one fate (answered or given up), decided once, so a quick next request never undoes an answer |
| 4 | 0.0.1 | slot 5: the writer of a fixed topic helps its readers so that they never wait (a word per reader in its segment, and two in each reader's), and readers count their retries |
| 5 | 0.0.1 | slot 6: how long each message of its writer is good for (`valid_for`) |
| 6 | 0.0.1 | status 7: the processor the cycles are tied to, so that cromd sends what they write from it |
| 7 | 0.0.1 | status 8: what real-time steps allocated, and whether the process watches it |
| 8 | 0.0.1 | slot 7: a watcher in the table of readers (`ENTRY_WATCHING`), woken by the writer as a reader is, which reads nothing (D-156) |
| 9 | 0.0.1 | slot 8 and history 3: each message carries a local check of what decides its expiry (number, write time, `valid_for`, writer), and each message of a history its own write time (D-166) |
| 10 | 0.0.1 | service 2: each client answered on a reply topic of its own, `<service>/_crom_reply/<client>`, and only the request number (8 bytes) before each message (D-171) |
| 11 | 0.0.1 | slot 9: a reader pins only once its writer took it into the table its publications scan (an ack word per reader after the entries of the registry, and a bell in its header), the tokens of helped pins carry the reader's id, and a word of the counter of the domain moves when readers come and go (D-170) |
| 12 | 0.0.1 | slot 10 and service 3: each reader counts in its place the messages its writer's history overwrote before it read them (`lost`, the place is 72 bytes), and a server tells a client the requests it lost (an answer whose number has the top bit set and whose 8 bytes say how many, D-171); status 8 gains the losses of the inputs of the cycles in room the earlier versions left at zero, and then their busy reads (D-177) and the cycles given to the life cycle (`withheld`, with the state 4, D-182), the same way, and the cause of the worst late real-time cycle last said and for how long (`late_cause`, `late_cause_ns`, D-184) |
| 13 | 0.0.1 | history 4: each message says how many numbers its writer had left unused by then (a word after its write time, the record header is 56 bytes), so that a reader tells what never reached a relay (the gateway, lost on the link between machines) from what the history overwrote (D-175) |

## On disk: every version reads what came before

What is kept outlives the release that wrote it: the black box (`*.crombox`, kept across
releases on a robot), seals, descriptions (`--crom-describe`), recordings. Every version of
CROM reads every earlier version of each of them; a file of each version is kept in the
repository (`crom/crates/*/tests/formats/<format>/v<n>`) and read by the tests. A format that
could not be read any more would change its name, not its version.

| Format | Version | Kept for the tests |
|---|---|---|
| Black box on disk (`CRBX` records) | 1 | `crom/tests/formats/blackbox/v1.crombox` |
| Who did what on disk (`audit.kept` or `$XDG_STATE_HOME/crom/audit`): the black box's records, the fields of an entry separated by `\x1f` | 1 | `crom/tests/audit.rs` |
| Seal (`crom__sealed`) | 2: the execution contract of each cycle and the `max_age` of each input (D-167) | `crom/tests/formats/seal/v1.yaml`, `v2.yaml` |
| Description (`crom__describe`) | 3: each cycle as its execution contract since 2 (`period`, `min_gap`, `sources`, `realtime: try\|required`, `priority`, `cpus`, `chains`, `locks`, reactions; D-167); since 3 `transitions: {locks}`, what the thread that drives a life cycle may hold, and a hold of `0ns` (never held) | `crom-cli/tests/formats/describe/v1.yaml`, `v2.yaml`, `v3.yaml` |
| Recordings | MCAP, profile `ros2` | the standard: read by `ros2 bag` too |
| Answers of `--json` | 1 | their shapes (`crom-cli/src/shape.rs`): every answer is checked against its shape by the tests, and `@crom/types` has their TypeScript |

## Text between processes: one codec, a version each

The tables the tools give a domain and what its daemon says of itself are text in one form
(`crom_core::record`): a header `crom-<kind>\t<version>`, then lines of fields separated by
tabs, each field escaped (`\\` `\t` `\n` `\r`), so that any value goes through whole. A text
without a header is version 1 (what came before the headers); one of a version newer than
the program says so instead of being misread. They live as long as the domain (shared
memory), so a domain runs one version of them, as it runs one version of the store.

| Text | Kind | Version | Written by, read by |
|---|---|---|---|
| Modes (`.modes`) | `modes` | 3 (fallbacks, settle; `on_unknown`) | `crom mode load`, cromd |
| Restarts (`.restart`) | `restart` | 1 | `crom restart load`, cromd |
| Schedule (`.schedule`, `CROM_SCHEDULE`) | `schedule` | 1 | `crom schedule set` / a release, components |
| Checked topics (`.integrity`, `crom.integrity`) | `integrity` | 1 | `crom deploy` / cromd, components |
| Black box (`.blackbox`) | `blackbox` | 1 | `crom blackbox on` / cromd, components |
| Faults (shared memory page) | `faults` | 1 | `crom fault`, components |
| Mode asked (`.cromd.mode_request`) | `mode-request` | 1 | `crom mode set`, cromd |
| Mode said (`.cromd.mode`) | `mode-status` | 3 (how a change failed; the unknown rules) | cromd, `crom mode` |
| Restarts said (`.cromd.restart`) | `restart-said` | 1 | cromd, `crom ps`, `crom restart` |
| Network said (`.cromd.network`) | `daemon-network` | 1 | cromd, `crom daemon`, `crom why` |
| Clock said (`.cromd.clock`) | `daemon-clock` | 1 | cromd, `crom clock` |
| Graph (`.graph`) | `graph` | 1 | cromd, the tools |

The history of the modes (`.modes.log`) and the refusals of a seal (`sealed.refused`) are
journals of escaped lines without a header, of which the last ones are kept.

The manifest of a release (`release.manifest`, D-169) begins with its own header, `crom
release manifest 1`; it lists the whole release tree (`crom::release`). Releases made before
it carry `release.sha256` (`sha256sum` lines of the files the computer wrote), which is still
read and said to cover only the configuration. The journal of a switch (`releases/<N>/journal`)
is one line per step, read only by `crom-switch` and `crom deploy`.

The mailbox of the daemon (`.cromd.mailbox`) carries what the tools and the programs ask
of `cromd`, and what one `cromd` asks of another: `ports`, `pictures`, `trace`, `remap`,
`reset`, `modes`, `mode` and `audit`. It is internal to one installation, not an interface: a
program asks through the API that wraps it (`crom::remote`, the modes, the view of the
system, and their C functions). Each request starts with its version (`v1`); a `cromd` that
gets another one, or none, answers why it cannot read it (a `crom` and a `cromd` of
different installations) instead of misreading it.

## Between machines: only additions

What crosses the network is the protocol of `rmw_zenoh`, which ROS 2 nodes speak too. CROM
only adds to it what the others ignore: the check of a checked message after the attachment
(checked messages), its own liveliness tokens (`@crom/...`). A version of CROM reads what an older one
sends, and the other way round. What daemons tell each other beyond it (pictures of a
machine, traces, modes, rewiring) escapes its fields as the texts between processes do.

## The C interface

A program of C, C++, Python, Ada or TypeScript is built for one version of the interface
(`CROM_ABI_MAJOR`.`CROM_ABI_MINOR`), and refuses a library of another major, or of an older
minor, when it loads it. The newest
version always has its line here: a test of `crom-sys` compares it with the header.

| ABI | What changed |
|---|---|
| 1.1 | `crom_guarded_set_max_hold`, the most a guarded state is held, and `crom_guarded_stats_t.hold_overruns`, the holds longer than that; `crom_bridge_trace`, a stretch of a step made outside the threads of CROM in the trace of its cycle; what real-time steps allocate: `crom_alloc_note` (called by `libcrom_watch`), `crom_schedule_t.on_alloc`, `crom_run_report_t.allocations`, `CROM_STOP_ALLOCATED` |
| 1.2 | triggers of a chain (D-144): `crom_chain_trigger`, `crom_trigger_raise`, `crom_trigger_destroy`, and in `crom_stage_t` the triggers a stage may raise (`raises`, `raises_count`), those that make it run besides its own rate (`on`, `on_count`) and the least time between two of its cycles (`at_most_every_ns`); shared states and mailboxes whose values the program keeps, of any type (D-145): `crom_shared_begin`, `crom_shared_commit`, `crom_shared_pin`, `crom_mailbox_claim`, `crom_mailbox_commit`, `crom_mailbox_peek`, `crom_mailbox_release` |
| 1.3 | the whole configuration of a component and its freezing (D-146): `crom_component_parameter_names`, `crom_param_find`, `crom_component_freeze_parameters` |
| 1.4 | configuring again without ending the run (D-147): `crom_component_when_quiet`, and in `crom_stage_t` the rates asked with a function (`rate`, `at_most_rate`); in `crom_tick_t`, what the loop of a step counts so far (`deadline_misses`, `skipped`) |
| 1.5 | Crom Manager (D-149): `crom_remote_check` (what a remap would do, nothing done) and `crom_system_watch_graph` (the map of `crom graph --json`, with its rates between two looks); a view of the system asked without waiting (D-151): `crom_manager_system_view` |
| 1.6 | a tool that is not a component (D-149): `crom_manager_create` and `crom_modes_create` take a NULL component, the domain of the environment, asked in the name of its actor (`CROM_ACTOR`); no layout changes |
| 1.7 | what the system costs (D-154): `crom_system_watch_usage`, `crom usage --json` look after look; no layout changes |
| 1.8 | components written as classes (D-157): `lifecycle_services` at the end of `crom_schedule_t` (in its padding: the size stays 112 bytes) and `crom_lifecycle_services_t` |
| 1.9 | triggers by data (D-156): `crom_chain_trigger_on` (a trigger of a chain the core raises when new data comes on some topics), `crom_trigger_fired`, `crom_trigger_has_new`, and in `crom_stage_t` `on_new_data` (a field at the end) |
| 1.10 | one execution model (D-161): `crom_activity_create` keeps the activity in its component and takes a NULL stage, `crom_activity_set_step`; `crom_run` with no lists runs what the component keeps; `crom_run_components`, `crom_component_start_in`, `crom_component_on_transition`, `crom_component_trigger` (triggers between threads), `crom_component_guarded`; in `crom_schedule_t` `run_flags` (`crom_run_flag_t`: on new data, on request, without clock, in the calling thread) and `at_most_ns` (fields at the end: the size goes from 112 to 128 bytes); the shared triggers in `raises` and `on` of the stage of an activity; port kinds `CROM_PORT_SERVER`, `CROM_PORT_ACTION_SERVER` and `CROM_PORT_GOALS_SERVER`, for an activity on requests |
| 1.11 | no more "loop" (D-162): `crom_loop_*` and `crom_loop_t` are `crom_chain_*` and `crom_chain_t`, with no alias; triggers on inputs: `crom_chain_trigger_on_ports` (a trigger by data on what some inputs read, following them when they move) and `crom_trigger_watch` (other inputs for it, from any thread); no layout changes |
| 1.12 | turns (D-161), for a program whose code no thread of CROM may call (Node): `crom_turns_create`, `crom_activity_take_turns`, `crom_component_take_turns`, `crom_turns_next`, `crom_turns_done`, `crom_turns_fail`, `crom_turns_trace`, `crom_turns_run`, `crom_turns_end`, `crom_turns_destroy`; no layout changes |
| 1.13 | what the bindings did by themselves, in the core (D-163): `crom_server_serve` and `crom_reply_set`, `crom_action_server_accept`, `crom_schedule_at_most_hz`, `crom_trigger_has_new_topic`, `CROM_LIFECYCLE_SERVICES_BY_START`, `period_ns` 0 with `CROM_RUN_WITHOUT_CLOCK`, `crom_testing_domain_create`, `crom_testing_fake_daemon_create`/`_destroy`; `crom_out_set` and `crom_out_set_with` refuse bytes that are not a little-endian CDR message; no layout changes |
| 1.14 | a value is accepted whole, or not at all (D-166): `crom_in_settle` (end what `crom_in_take` or `crom_in_latest` handed out, refusing it if a decoder could not read it, and what the input holds), `crom_in_drain_each` with `crom_decode_fn` (a drain whose decoder accepts or refuses each sample), `crom_duration_ns` (the one conversion of a duration from seconds), `crom_sample_info_t.generation` (a field at the end: 32 to 40 bytes), and `crom_sample_info_t.lost` (40 to 48 bytes), `crom_in_lost`, `crom_server_lost`, `crom_client_lost`: losses are never silent (D-171); `crom_in_topic` follows a remap from outside; `crom_in_age`, `crom_in_fresh` and `crom_in_expired` speak of the accepted value, and a stamp ahead of the clock has no age; `crom_in_refused`, `crom_in_invalid_times`, `crom_in_max_age` (what the core counts and keeps for an input); `crom_guarded_poison`, `crom_guarded_recover` and `CROM_ERR_POISONED` (a poisoned guarded state, D-168); `CROM_ERR_LOST` (D-171); `crom_component_schedule` (a component says how it runs, D-174); `crom_state_name`, `crom_transition_name` (the words of the core for states and transitions); TF as `tf2` does it: `crom_tf_velocity`, `crom_tf_view_of`, `crom_transform_rotate`, `_quaternion`, `_wrench`, `_covariance`, `_pose_with_covariance`; what the matrix found missing (D-173): `crom_activity_on_new_data_of` and `crom_activity_on_topics` (an activity woken by inputs it does not own, or by topics by name, D-162), `crom_chain_add_on_request` (a step of a chain woken by requests), and `crom_cycle_create` refuses a schedule that wakes on data or requests; a real-time input of a writer that grows (D-177): `crom_in_busy`, `crom_options_t.wait_free` (a field at the end: 48 to 56 bytes), `crom_tf_broadcaster_create_with`; `crom_guarded_set_max_hold_of`, the most one holder holds a guarded state (added in 1.14); runs and waits of Node off the pool of libuv: `crom_turns_start`, `crom_turns_join`, `crom_turns_watch`, `crom_bridge_watch`, `CROM_ERR_CLOSED` for an answer to turns that are over, `crom_waits_create`, `crom_wait_start`, `crom_wait_take`, `crom_waits_running`, `crom_waits_destroy` with `crom_wait_kind_t`; event loops of a run (D-178): `crom_event_loop_create`, `crom_event_loop_destroy`, `crom_serve_fn`, `crom_stop_fn`; work in quiet waited for (D-180): `crom_component_in_quiet`; what the manual programs asked (D-179): `crom_schedule_t.priority` and `crom_schedule_t.offset_ns` (fields at the end: 128 to 144 bytes), `crom_run_report_t.name` with `CROM_RUN_REPORT_NAME_SIZE` (a field at the end: 88 to 344 bytes); cycles given to the life cycle apart from those a broken contract held (D-182): `crom_run_report_t.withheld` (a field at the end: 344 to 352 bytes) and `crom_cycle_view_t.withheld` (136 to 144 bytes) |
| 1.15 | what a publisher outside CROM sent with the clock of another machine (D-197): `crom_out_set_outside` (its stamps moved to the clock of the domain in the copy, as the gateway of `cromd` does; what was learnt of the clocks outside, said in text) |
| 1.0 | the C interface of CROM 1.0: the structs that may grow start with `size_t size` (`CROM_..._INIT`), and the library reads and writes no more of them than that; a list the library gives is stepped by the size of its first (`CROM_AT`); `crom_options_default` writes into a struct; versions are major.minor (`crom_abi_major`, `crom_abi_minor`): a program built for 1.N runs with any 1.M, M >= N; `crom_topic_view_t.message_size`; `crom_action_timeout`; flags of the options and schedules read as bytes, 0 or 1 |
| 30 | simpler services and shared values: `crom_server_wait`, a server that serves without a rate of its own; `crom_service_timeout`, the time of a call with none given; `crom_type_room`, the size of a shared value or a mailbox from its type |
| 29 | `crom_schedule_t.on_daemon_lost` and `daemon_lost_after_ns`: what the cycles do when the daemon of the domain is gone, and `CROM_STOP_DAEMON_LOST` |
| 28 | `crom_options_t.valid_for_ns`: how long each message of an output is good for after it is published, and `crom_in_expired`, whether a value a binding keeps is past it |
| 27 | starting and stopping a program: `crom_init`, `crom_ok`, `crom_shutdown`, `crom_why`; `crom_shutdown_requested`, `crom_shutdown_request` and `crom_shutdown_take_signals` are gone |
| 26 | the clock of the domain from outside: `crom_clock_pin`, `crom_clock_pinned`, `crom_clock_restart` |
| 25 | installed types: `crom_type_definition`, `crom_types_installed` |
| 24 | what `crom` says of a domain: `crom_system_view`, `crom_system_watch_create`, `_look`, `_destroy` |
| 23 | `char ** error` last in `crom_asked_wait` too |
| 22 | `char ** error` last in the calls that wait (`crom_client_ask`, `crom_action_client_ask`, `crom_mode_request_wait`, `crom_bridge_next`) |
| 17 | `crom_options_t.integrity` (checked messages) |
| 16 | the modes of the system |

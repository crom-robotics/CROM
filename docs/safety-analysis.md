# Safety analysis

<!-- Written by crom/crates/crom/tests/safety_trace.rs from safety/*.yaml and the tests:
     do not edit. CROM_SAFETY_WRITE=1 cargo test -p crom --test safety_trace writes it again. -->

The evidence that CROM gives for the certification of a system that uses it (D-137): the
hazards of the middleware, the unsafe control actions that lead to them (STPA), the failure
modes of its safety core (FMEA), the requirements that control them, with the code that
implements each one and the tests that verify it, and the assumptions of use that the
integrator must make true. Its reference is IEC 61508-3, with SIL 2 as the target of the
evidence; CROM is designed to be certifiable and does not claim a certificate.

Every row is checked in each test run: what can go wrong is controlled by a requirement
or an assumption of use, every requirement is verified by a test or an analysis, and
the code and tests cited exist.

## Control structure

### What is analysed

The **safety core** of CROM: the code that the data of a safety function goes through, and
the code that watches it.

- `crom-shm`, the store: slots, the pin/publish protocol, histories, sealed memory,
  lifelines, status pages and their requests, the clock of the domain, the locks.
- In `crom`, the cycle and its ports: snapshots, freshness, the writers seen alive,
  integrity, reactions and modes.
- `crom-sys`, the C interface that every language other than Rust goes through.

Outside the core, each for a reason:

- `cromd` is not in the data path (D-1). Components keep exchanging data without it, and its
  loss is seen by every cycle (Aud-9).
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

## Hazards

| Id | Hazard |
|---|---|
| H-1 | The robot acts on data that no longer says how things are: an old value taken as current. |
| H-2 | The robot acts on data that is wrong: damaged, half written, of another type or of a writer that should not write it. |
| H-3 | The loss of data or of a component goes unnoticed: the robot goes on as if they were there. |
| H-4 | A control loop misses its time, without anybody knowing. |
| H-5 | A fault of one component spreads to others: it blocks them, stops them or damages what they read. |

## Unsafe control actions

| Id | Action | Hazards |
|---|---|---|
| UCA-1 | The store gives a step a sample as valid after the time its writer said it is good for. | H-1 |
| UCA-2 | The store gives a step a sample whose bytes are not all of one publication. | H-2 |
| UCA-3 | The store gives a step a sample that is damaged, of another type or of another topic. | H-2 |
| UCA-4 | The store says a writer lives after it died, or says it too late. | H-3 |
| UCA-5 | A publication does not reach a reader that is there for it, or messages it keeps are lost without it being known. | H-3 |
| UCA-6 | A writer is made to wait for a reader, or a process that died holds others back. | H-4, H-5 |
| UCA-7 | A process changes or cuts short the memory another process writes. | H-2, H-5 |
| UCA-8 | The data path of a real-time step takes a time that depends on the rest of the machine: memory reserved, the kernel entered, a lock held by a thread of lower priority. | H-4 |

## Failure modes

| Id | Module | Failure | Effect | Detection | Leads to |
|---|---|---|---|---|---|
| FM-1 | `crom-shm/protocol` | The writer reuses a buffer that a reader has pinned. | The reader reads bytes of two publications as one sample. | None at run time if it happened: prevented by the protocol, shown by loom, the reference model and stress tests. | UCA-2 |
| FM-2 | `crom-shm/protocol` | The writer finds no free buffer: more readers hold samples than there are buffers. | The writer would have to wait, or to write over a pinned sample. | At once, when it publishes: the slot grows, or a fixed slot gives an error that says the sizes. | UCA-6, UCA-2 |
| FM-3 | `crom-shm/protocol` | A reader keeps retrying its pin while a fast writer keeps publishing. | The step does not get the newest sample in its time. | Counted (`retries`); prevented in fixed and real-time slots by the help of the writer (Aud-1). | UCA-1, H-4 |
| FM-4 | `crom-shm/writer` | The writer process dies halfway through writing a sample. | A half-written buffer could be taken as the newest sample. | None needed: a buffer is published only after it is written. | UCA-2 |
| FM-5 | `crom-shm/lifeline` | A writer process dies. | Its readers keep its last value and could take it as still coming. | The daemon, told by the kernel at once (pidfd), or a reader looking at /proc between cycles, marks its lifeline. | UCA-4 |
| FM-6 | `crom-shm/proc` | The kernel gives the number of a dead process to a new one. | A dead writer or reader is taken as alive. | A process is its number and its start time; a number with another start is another process. | UCA-4 |
| FM-7 | `crom-shm/registry` | A reader process dies holding a sample or a seat. | The writer runs short of buffers or of seats. | The writer, or the daemon, finds the dead reader and gives back what it held. | UCA-6 |
| FM-8 | `crom-shm/sealed` | Another process of the user writes or truncates the memory of a writer (a bug, a tool, a redirection). | Readers get damaged data, or die (SIGBUS) when the memory is truncated. | Prevented by the kernel: read-only mappings and sealed memory; a reader refuses memory without its seals. | UCA-7 |
| FM-9 | `crom-shm/registry` | A segment that several processes write (the reader registry, a hazard segment) is damaged. | The writer misses a reader and reuses its pinned buffer, or follows garbage. | Validated on every use: the writer stops with an error instead of publishing blind. | UCA-2, UCA-7 |
| FM-10 | `crom-shm/reader` | A segment is of another format, another version, another name or another type, or is cut short. | Its bytes are read with the wrong meaning. | Checked when opened: magic, format, name, type hash and geometry; a process of another store format does not join the domain. | UCA-3 |
| FM-11 | `crom-shm/integrity` | Bytes of a sample change in memory after their publication (memory fault, a stray write). | A damaged sample is read as good. | On the topics that declare integrity: a CRC-32C over the identity and the bytes, checked by the reader. | UCA-3 |
| FM-12 | `crom-shm/history` | The history of a writer fills up faster than a reader drains it. | Messages are lost. | A gap in the sequence numbers of that writer, counted. | UCA-5 |
| FM-13 | `crom-shm/writer` | The shared memory of the machine is full. | A process dies (SIGBUS) when it touches memory it was promised. | All the memory of a segment is reserved when it is made: an error then. | H-3 |
| FM-14 | `crom-shm/protocol` | A sequence number reaches its maximum, or starts again when a slot is made again. | A new sample looks old, or an old one new. | Numbers stop at their maximum and continue across a slot made again. | UCA-1 |
| FM-15 | `crom-shm/protocol` | A wake-up is lost between a reader going to sleep and a publication. | A reader sleeps through data until its time limit. | Prevented by the order of the announcements; shown by loom. | UCA-5 |
| FM-16 | `crom-shm/reader` | The writer is killed while readers sleep waiting for it. | The readers would sleep for ever. | A wait has a time limit; a writer that closes wakes them. | UCA-5 |
| FM-17 | `crom-shm/writer` | What a dead process left (slots, links to its sealed memory, its lifeline) stays, or is taken for something alive. | Readers take a dead writer for alive; memory and seats are never given back. | Recognised as leftovers by any process: a reader between cycles, an arriving writer, the daemon. A link to a process that no longer runs is dead whether the kernel says 'not found' or 'permission denied'. | UCA-4 |
| FM-18 | `crom-shm/status` | A status page is read while its component writes it. | The supervisor reads half an update, or takes a busy page for a gone component and restarts it. | Read under a counter that is odd while it changes; a busy page is read again for up to 20 ms. | H-3, H-5 |
| FM-19 | `crom-shm/request` | Whoever asks a component for a transition gives up while the component takes the request. | The transition is made twice, or made while the asker believes it was not. | A request is withdrawn before it is taken, or known to be under way; shown by loom. | H-5 |
| FM-20 | `crom-shm/clock` | The time source of the domain dies, or its page is read while it changes. | Time stops, so nothing goes stale; or a reader sees a time made of two. | A source that died is released; the page is read under a counter. | UCA-1 |
| FM-21 | `crom-shm/lock` | Two processes both take a role that only one may have (time source, gateway). | Two clocks, or two gateways, say different things. | A lock of the kernel, released when its holder dies however it dies. | UCA-1, H-5 |
| FM-22 | `crom-shm/writer` | Reading or writing a sample reserves memory or enters the kernel. | The time of a step depends on the rest of the machine. | Counted in tests: no reservation in pin, read, publish, wait and wake. | UCA-8 |
| FM-23 | `crom-shm/pilock` | A thread of high priority waits for a lock that a thread of low priority holds, while one of middle priority runs. | The high thread waits for as long as the middle one runs (priority inversion). | Priority inheritance: the holder runs at the priority of whoever waits. | UCA-8 |
| FM-24 | `crom-shm/rt` | A real-time thread does not get its priority, its processor, locked memory or its stack. | Its steps run late or fault pages in the middle. | Asked for before the first step: refused with what to change, nothing left half done. | H-4 |
| FM-25 | `crom-shm/topic` | A writer that comes or goes is not seen by the readers of its topic. | A reader misses a new writer, or keeps one that left. | The epoch of the domain moves with every slot made or closed; readers look at it on each read and sleep on it. | UCA-5 |

## Requirements

| Id | Requirement | Controls | From | Code | Verified by |
|---|---|---|---|---|---|
| SR-1 | A buffer that a reader has pinned is never written again until it is released: a sample is read whole, as it was published. | UCA-2, FM-1 | D-3, D-61 | `crom/crates/crom-shm/src/protocol.rs#pin`<br>`crom/crates/crom-shm/src/protocol.rs#pick_free`<br>`crom/crates/crom-shm/src/protocol.rs#publish` | `pick_free_skips_latest_and_hazards` (crom/crates/crom-shm/src/tests.rs)<br>`pinned_sample_survives_any_number_of_publications` (crom/crates/crom-shm/tests/api.rs)<br>`a_held_sample_stays_as_it_is_while_the_writer_goes_on` (crom/crates/crom-shm/tests/api.rs)<br>`cross_process_stress_has_no_torn_reads` (crom/crates/crom-shm/tests/process.rs)<br>`one_writer_many_readers_large_payload` (crom/crates/crom-shm/tests/stress.rs)<br>`one_reader_never_sees_a_rewritten_buffer` (crom/verify/tests/loom.rs)<br>`two_readers_never_see_a_rewritten_buffer` (crom/verify/tests/loom.rs)<br>`reader_registering_while_the_writer_publishes_is_honoured` (crom/verify/tests/loom.rs)<br>`broken_pin_without_validation_is_caught` (crom/verify/tests/loom.rs)<br>`broken_writer_ignoring_registrations_is_caught` (crom/verify/tests/loom.rs)<br>`store_matches_the_reference_model` (crom/verify/tests/model.rs) |
| SR-2 | A sample becomes visible only once it is written whole; a writer that stops or dies before leaves the previous sample as the newest. | UCA-2, FM-4 | D-3 | `crom/crates/crom-shm/src/writer.rs#loan`<br>`crom/crates/crom-shm/src/writer.rs#commit` | `loan_writes_in_place_and_commit_publishes` (crom/crates/crom-shm/tests/api.rs)<br>`dropped_loan_publishes_nothing` (crom/crates/crom-shm/tests/api.rs)<br>`killed_writer_is_detected_and_last_sample_stays_readable` (crom/crates/crom-shm/tests/process.rs) |
| SR-3 | A writer never waits for a reader: with as many buffers as wait-free readers plus two it always finds one free; without one free it grows its slot, or a fixed slot gives an error with its sizes, and it never writes over a pinned sample. | UCA-6, FM-2 | D-3, D-85 | `crom/crates/crom-shm/src/protocol.rs#pick_free`<br>`crom/crates/crom-shm/src/writer.rs#loan` | `stale_tentative_hazard_cannot_starve_the_writer` (crom/crates/crom-shm/src/tests.rs)<br>`writer_is_wait_free_with_all_readers_pinning_different_buffers` (crom/crates/crom-shm/tests/api.rs)<br>`too_few_buffers_fail_without_blocking_or_overwriting` (crom/crates/crom-shm/tests/api.rs)<br>`correct_writer_keeps_wait_freedom_where_the_rescanning_one_loses_it` (crom/verify/tests/loom.rs)<br>`broken_writer_rescanning_hazards_loses_wait_freedom` (crom/verify/tests/loom.rs) |
| SR-4 | A reader of a fixed or real-time slot pins in at most three attempts, whatever its writer does (the writer helps it); in other slots the attempts that had to be made again are counted. | UCA-1, FM-3 | D-47 | `crom/crates/crom-shm/src/protocol.rs#pin_helped`<br>`crom/crates/crom-shm/src/reader.rs#retries` | `a_reader_of_a_slot_with_help_reads_what_is_written` (crom/crates/crom-shm/src/tests.rs)<br>`a_new_reader_in_the_place_of_another_is_not_given_its_help` (crom/crates/crom-shm/src/tests.rs)<br>`helped_readers_of_a_writer_publishing_flat_out` (crom/crates/crom-shm/tests/stress.rs)<br>`a_helped_reader_never_sees_a_rewritten_buffer` (crom/verify/tests/loom.rs)<br>`a_helped_reader_pinning_once_across_a_fast_writer` (crom/verify/tests/loom.rs)<br>`two_helped_readers_pinning_twice` (crom/verify/tests/loom.rs)<br>`broken_writer_that_does_not_help_is_caught` (crom/verify/tests/loom.rs) |
| SR-5 | A sample is not given as valid after the time its writer said it is good for (valid_for), measured without a system call. | UCA-1 |  | `crom/crates/crom-shm/src/reader.rs#expired` | `a_message_is_good_for_what_its_writer_says_after_its_publication` (crom/crates/crom-shm/src/tests.rs) |
| SR-6 | The death of a writer is known to its readers: the daemon marks its lifeline as soon as the kernel tells it, or a reader does from /proc; connected readers keep the last value and see the writer gone. | UCA-4, FM-5 | D-47 | `crom/crates/crom-shm/src/lifeline.rs#mark_dead`<br>`crom/crates/crom-shm/src/lifeline.rs#check`<br>`crom/crates/crom-shm/src/reader.rs#writer_alive` | `without_the_daemon_a_dead_writer_is_seen_between_cycles` (crom/crates/crom/tests/liveness.rs)<br>`with_the_daemon_a_dead_writer_is_seen_at_once` (crom/crates/crom/tests/liveness.rs)<br>`whoever_finds_a_process_dead_marks_it_for_everybody` (crom/crates/crom-shm/src/lifeline.rs)<br>`the_watcher_marks_a_death_as_soon_as_it_happens_and_says_it_watches` (crom/crates/crom-shm/src/lifeline.rs)<br>`a_beat_that_stops_coming_is_not_believed` (crom/crates/crom-shm/src/lifeline.rs)<br>`what_a_watcher_had_in_hand_is_not_believed_of_the_next_one` (crom/crates/crom-shm/src/lifeline.rs)<br>`killed_writer_is_detected_and_last_sample_stays_readable` (crom/crates/crom-shm/tests/process.rs) |
| SR-7 | A process is known by its number and its start time: a number given again by the kernel is not the process that died. | FM-6 |  | `crom/crates/crom-shm/src/proc.rs#is_alive` | `a_link_names_its_process` (crom/crates/crom-shm/src/sealed.rs)<br>`proc_stat_parsing` (crom/crates/crom-shm/src/tests.rs)<br>`live_pid_with_another_start_time_is_a_dead_reader` (crom/crates/crom-shm/src/tests.rs)<br>`a_process_reads_its_own_start_as_the_others_do` (crom/crates/crom-shm/src/tests.rs) |
| SR-8 | A reader that dies never blocks its writer: the sample it held and its seat are given back by the writer or by the daemon. | UCA-6, FM-7 | D-3 | `crom/crates/crom-shm/src/registry.rs#reclaim_dead_readers` | `dead_reader_is_reclaimed_in_every_state` (crom/crates/crom-shm/src/tests.rs)<br>`reader_dropped_after_being_reclaimed_does_not_free_its_successor` (crom/crates/crom-shm/src/tests.rs)<br>`killed_reader_keeps_its_pin_until_reclaimed` (crom/crates/crom-shm/tests/process.rs)<br>`killed_reader_with_default_sizing_never_blocks_the_writer` (crom/crates/crom-shm/tests/process.rs)<br>`reader_killed_while_blocked_costs_wake_ups_only_until_reclaimed` (crom/crates/crom-shm/tests/process.rs) |
| SR-9 | Memory with a single writer is read-only for every other process and, where the kernel allows it, sealed: no other process can write it or change its size; a reader refuses memory without its seals, of another name or of another process. | UCA-7, FM-8 | D-3, D-113 | `crom/crates/crom-shm/src/sealed.rs#seal`<br>`crom/crates/crom-shm/src/sealed.rs#open`<br>`crom/crates/crom-shm/src/reader.rs#connect` | `sealed_memory_is_read_by_all_and_written_by_nobody_else` (crom/crates/crom-shm/src/sealed.rs)<br>`what_is_not_sealed_memory_is_refused` (crom/crates/crom-shm/src/sealed.rs)<br>`file_permissions_enforce_who_writes` (crom/crates/crom-shm/src/tests.rs)<br>`a_sealed_slot_cannot_be_written_from_outside_and_its_readers_keep_reading` (crom/crates/crom-shm/src/tests.rs)<br>`a_sealed_history_is_read_by_all_and_written_by_nobody_else` (crom/crates/crom-shm/tests/history.rs)<br>`reader_process_cannot_write_the_data_segment` (crom/crates/crom-shm/tests/process.rs)<br>`a_slot_whose_memory_is_of_another_process_than_its_writer_is_refused` (crom/crates/crom-shm/tests/process.rs) |
| SR-10 | Segments that several processes write are checked on every use: a writer whose reader registry or hazard segment is damaged stops with an error instead of publishing blind, and a damaged latest word or length is reported, not followed. | FM-9 | D-3 | `crom/crates/crom-shm/src/writer.rs#sync_readers`<br>`crom/crates/crom-shm/src/reader.rs#validate` | `a_slot_that_says_more_helped_readers_than_it_has_room_for_is_refused` (crom/crates/crom-shm/src/tests.rs)<br>`corrupt_latest_word_is_reported_not_followed` (crom/crates/crom-shm/src/tests.rs)<br>`buffer_length_beyond_capacity_is_reported` (crom/crates/crom-shm/src/tests.rs)<br>`corrupt_registry_is_rejected` (crom/crates/crom-shm/src/tests.rs)<br>`missing_or_bad_hazard_segment_stops_the_writer` (crom/crates/crom-shm/src/tests.rs)<br>`reclaim_refuses_a_damaged_data_file` (crom/crates/crom-shm/src/tests.rs) |
| SR-11 | A segment is used only if its magic, format, name, type hash and geometry are the ones expected; a process of another store format does not join the domain. | UCA-3, FM-10 | D-10, D-114 | `crom/crates/crom-shm/src/reader.rs#validate` | `geometry_rejects_out_of_range_values` (crom/crates/crom-shm/src/tests.rs)<br>`corrupt_magic_is_rejected` (crom/crates/crom-shm/src/tests.rs)<br>`other_versions_are_rejected` (crom/crates/crom-shm/src/tests.rs)<br>`truncated_files_are_rejected` (crom/crates/crom-shm/src/tests.rs)<br>`inconsistent_headers_are_rejected` (crom/crates/crom-shm/src/tests.rs)<br>`name_stored_in_the_segment_must_match` (crom/crates/crom-shm/src/tests.rs)<br>`type_hash_differing_in_any_byte_is_rejected` (crom/crates/crom-shm/src/tests.rs)<br>`the_format_of_the_store_follows_the_formats_of_its_segments` (crom/crates/crom-shm/src/tests.rs)<br>`type_hash_is_checked` (crom/crates/crom-shm/tests/api.rs)<br>`sizes_have_limits_and_bad_files_are_not_trusted` (crom/crates/crom-shm/tests/history.rs) |
| SR-12 | On a topic that declares integrity, each sample carries a CRC-32C of its identity and its bytes, and a reader refuses a sample whose check does not match. | UCA-3, FM-11 | D-110 | `crom/crates/crom-shm/src/integrity.rs#crc32c`<br>`crom/crates/crom-shm/src/integrity.rs#verify` | `known_values` (crom/crates/crom-shm/src/integrity.rs)<br>`a_check_finds_every_change` (crom/crates/crom-shm/src/integrity.rs)<br>`what_is_not_a_check_is_unsigned` (crom/crates/crom-shm/src/integrity.rs)<br>`a_signed_sample_carries_its_check_and_a_byte_changed_in_the_file_shows` (crom/crates/crom-shm/src/tests.rs)<br>`a_history_keeps_the_check_of_each_message` (crom/crates/crom-shm/src/tests.rs) |
| SR-13 | The writer of a history never waits; its readers get each message whole, in order and once, and a message lost because the history was full shows as a gap in the sequence numbers, counted. | UCA-5, FM-12 | D-51 | `crom/crates/crom-shm/src/history.rs#push`<br>`crom/crates/crom-shm/src/history.rs#read` | `messages_come_out_in_order_whole_and_once` (crom/crates/crom-shm/tests/history.rs)<br>`the_newest_are_kept_and_what_was_dropped_is_counted` (crom/crates/crom-shm/tests/history.rs)<br>`readers_follow_a_fast_writer_without_ever_seeing_half_a_message` (crom/crates/crom-shm/tests/history.rs)<br>`a_reader_that_finds_a_slot_finds_its_history` (crom/crates/crom-shm/tests/history.rs) |
| SR-14 | All the memory of a segment is reserved when the segment is made: a machine without memory gives an error then, never a fault later. | FM-13 |  | `crom/crates/crom-shm/src/writer.rs#create` | `a_full_shared_memory_is_an_error_not_a_crash` (crom/crates/crom-shm/tests/full.rs) |
| SR-15 | The sequence numbers of a writer never wrap and continue when its slot is made again; the write time of its samples never goes back. | UCA-1, FM-14 | D-85 | `crom/crates/crom-shm/src/writer.rs#continue_from` | `latest_word_packing_round_trips_at_the_edges` (crom/crates/crom-shm/src/tests.rs)<br>`a_writer_that_takes_over_continues_the_numbering` (crom/crates/crom-shm/src/tests.rs)<br>`sequence_counter_stops_at_its_maximum_instead_of_wrapping` (crom/crates/crom-shm/src/tests.rs)<br>`write_time_never_goes_back` (crom/crates/crom-shm/tests/api.rs) |
| SR-16 | No wake-up is lost: a sleeping reader wakes when its writer publishes or closes, and at its time limit if the writer was killed. | UCA-5, FM-15, FM-16 |  | `crom/crates/crom-shm/src/protocol.rs#prepare_wait`<br>`crom/crates/crom-shm/src/protocol.rs#notify_publish`<br>`crom/crates/crom-shm/src/reader.rs#wait` | `wait_handshake_steps` (crom/crates/crom-shm/src/tests.rs)<br>`closing_the_writer_wakes_a_reader_blocked_in_another_process` (crom/crates/crom-shm/tests/process.rs)<br>`killed_writer_leaves_blocked_readers_to_their_timeout` (crom/crates/crom-shm/tests/process.rs)<br>`many_waiters_on_many_slots_lose_no_wake_up` (crom/crates/crom-shm/tests/topic.rs)<br>`times_out_when_nothing_is_published` (crom/crates/crom-shm/tests/wait.rs)<br>`reader_registered_between_two_publications_is_not_missed` (crom/crates/crom-shm/tests/wait.rs)<br>`closing_the_writer_wakes_blocked_readers` (crom/crates/crom-shm/tests/wait.rs)<br>`slow_publisher_never_loses_the_waiter` (crom/crates/crom-shm/tests/wait.rs)<br>`one_waiter_never_misses_a_wake_up` (crom/verify/tests/loom.rs)<br>`two_waiters_never_miss_a_wake_up` (crom/verify/tests/loom.rs)<br>`broken_waiter_not_rechecking_after_announcing_is_caught` (crom/verify/tests/loom.rs)<br>`broken_writer_checking_waiters_before_publishing_is_caught` (crom/verify/tests/loom.rs) |
| SR-17 | What a dead process leaves is recognised and removed by a process other than the daemon (a reader between cycles, an arriving writer): a link to the memory of a process that no longer runs is dead whether the kernel says 'not found' or 'permission denied'. | UCA-4, FM-17 | D-113 | `crom/crates/crom-shm/src/writer.rs#remove_stale`<br>`crom/crates/crom-shm/src/writer.rs#writer_gone`<br>`crom/crates/crom-shm/src/sealed.rs#dangling` | `what_dead_processes_left_is_swept_when_a_process_makes_its_own` (crom/crates/crom-shm/src/lifeline.rs)<br>`a_writer_that_ended_after_the_opening_is_gone_not_corrupt` (crom/crates/crom-shm/src/sealed.rs)<br>`stale_writer_is_replaced_and_its_drop_spares_the_new_slot` (crom/crates/crom-shm/src/tests.rs)<br>`garbage_data_file_counts_as_stale` (crom/crates/crom-shm/src/tests.rs)<br>`a_link_that_cannot_be_opened_is_of_a_gone_writer_only_if_its_process_no_longer_runs` (crom/crates/crom-shm/src/tests.rs)<br>`a_dead_sealed_writer_leaves_a_link_that_is_cleaned_and_replaced` (crom/crates/crom-shm/src/tests.rs)<br>`killed_writer_leftovers_are_removed_by_remove_stale` (crom/crates/crom-shm/tests/process.rs) |
| SR-18 | A status page is read whole or not at all, never half; a page its writer is changing is read again for up to 20 ms before it is taken as gone; the page of a killed process says it is dead. | FM-18 | D-108 | `crom/crates/crom-shm/src/status.rs#read_status` | `a_page_whose_writer_is_halfway_through_an_update_is_still_watched` (crom/crates/crom-shm/tests/status.rs)<br>`a_page_whose_writer_gets_the_processor_back_soon_is_read_not_taken_for_gone` (crom/crates/crom-shm/tests/status.rs)<br>`readers_never_see_half_an_update` (crom/crates/crom-shm/tests/status.rs)<br>`the_status_of_a_killed_process_says_it_is_dead` (crom/crates/crom-shm/tests/status.rs) |
| SR-19 | A request to a component is either withdrawn before it is taken, and then never done, or taken and then answered; whoever asked knows which. | FM-19 | D-108 | `crom/crates/crom-shm/src/request.rs#take`<br>`crom/crates/crom-shm/src/request.rs#withdraw` | `withdrawn_before_it_was_taken_is_never_done` (crom/crates/crom-shm/src/request.rs)<br>`requests_reach_the_component_and_come_back_answered` (crom/crates/crom-shm/tests/status.rs)<br>`a_request_out_of_time_is_withdrawn_or_known_to_be_under_way` (crom/crates/crom-shm/tests/status.rs)<br>`a_withdrawn_request_is_never_done_and_a_taken_one_is_answered` (crom/verify/tests/loom_request.rs)<br>`a_second_request_never_goes_over_one_under_way` (crom/verify/tests/loom_request.rs) |
| SR-20 | The clock of the domain is read whole; a time source that died does not stop time for ever; only one source drives it at a time. | UCA-1, FM-20, FM-21 | D-59 | `crom/crates/crom-shm/src/clock.rs#now_ns`<br>`crom/crates/crom-shm/src/clock.rs#release_abandoned_clock`<br>`crom/crates/crom-shm/src/lock.rs#try_acquire` | `one_source_at_a_time` (crom/crates/crom-shm/tests/clock.rs)<br>`a_source_that_was_killed_does_not_stop_time_for_ever` (crom/crates/crom-shm/tests/clock.rs)<br>`readers_never_see_half_a_change` (crom/crates/crom-shm/tests/clock.rs)<br>`one_holder_at_a_time` (crom/crates/crom-shm/tests/lock.rs)<br>`many_threads_race_for_it_and_one_wins` (crom/crates/crom-shm/tests/lock.rs)<br>`the_lock_of_a_killed_process_is_free` (crom/crates/crom-shm/tests/lock.rs) |
| SR-21 | Pinning, reading, publishing, waiting and waking reserve no memory. | UCA-8, FM-22 | D-47 | `crom/crates/crom-shm/src/protocol.rs#pin`<br>`crom/crates/crom-shm/src/protocol.rs#publish` | `hot_path_does_not_allocate` (crom/crates/crom-shm/tests/no_alloc.rs)<br>`waiting_and_waking_do_not_allocate` (crom/crates/crom-shm/tests/no_alloc.rs) |
| SR-22 | A thread that waits for a lock of CROM waits only for the section of its holder, whatever runs at middle priority (priority inheritance). | UCA-8, FM-23 | D-98 | `crom/crates/crom-shm/src/pilock.rs#lock` | `threads_that_contend_take_it_one_at_a_time` (crom/crates/crom-shm/src/pilock.rs)<br>`the_high_thread_waits_only_for_the_section_of_the_low_one` (crom/crates/crom-shm/tests/pilock_inversion.rs) |
| SR-23 | A real-time thread gets its priority, its processor, locked memory and its stack before its first step, or is refused with what to change, and nothing is left half changed. | FM-24 |  | `crom/crates/crom-shm/src/rt.rs#enter`<br>`crom/crates/crom-shm/src/rt.rs#prefault_stack` | `what_makes_no_sense_is_refused_and_changes_nothing` (crom/crates/crom-shm/tests/rt.rs)<br>`where_it_is_not_allowed_the_error_says_what_to_do` (crom/crates/crom-shm/tests/rt.rs)<br>`a_limit_on_locked_memory_is_refused_before_it_hurts` (crom/crates/crom-shm/tests/rt.rs)<br>`the_stack_a_step_uses_is_there_before_it_runs` (crom/crates/crom-shm/tests/rt.rs) |
| SR-24 | Every slot made or closed moves the epoch of the domain, which readers look at on each read and sleep on: a writer that comes or goes is seen. | UCA-5, FM-25 | D-38 | `crom/crates/crom-shm/src/topic.rs#bump` | `the_epoch_moves_when_slots_come_and_go` (crom/crates/crom-shm/tests/topic.rs)<br>`wait_any_ends_when_the_epoch_moves` (crom/crates/crom-shm/tests/topic.rs)<br>`wait_any_ends_when_a_writer_closes_and_skips_closed_slots_afterwards` (crom/crates/crom-shm/tests/topic.rs) |

## Assumptions of use

| Id | Assumption | Controls |
|---|---|---|
| AoU-1 | Every process of a domain runs as one user, and no process that is not trusted runs as that user (see the threat model): CROM keeps other users out, not a process of the same user that means harm. | UCA-7, FM-8 |
| AoU-2 | The kernel is Linux 5.1 or newer, so that memory can be sealed; a system that declares rigour (closed: true) requires it, and kernel.yama.ptrace_scope is 1 or more. | FM-8 |
| AoU-3 | Topics that carry safety data declare integrity when a change of memory outside any bug of CROM is a concern (no ECC memory, radiation). | FM-11 |
| AoU-4 | Real-time cycles run on a kernel with PREEMPT_RT, as a user allowed to lock memory and to take real-time priorities. | FM-24 |

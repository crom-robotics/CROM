# C interface

`libcrom_c` and `<crom/crom.h>`: the stable boundary that other languages are built on.
At this level messages are encoded bytes (CDR, as ROS 2 sends them); the language on top
brings the message types. If you write application code, use a language API instead.

```cmake
find_package(crom REQUIRED)
target_link_libraries(my_program crom::c)
```

```c
#include <crom/crom.h>

crom_component_t * component = NULL;
if (crom_component_create("my_node", NULL, &component) != CROM_OK) {
  fprintf(stderr, "%s\n", crom_last_error());
  return 1;
}
crom_out_t * out = NULL;
crom_connect_out(component, "/chatter", "std_msgs/msg/String", NULL, &out);
crom_out_set(out, bytes, len, NULL);
```

## Rules that hold for every function

- It returns a `crom_status_t`. On failure, `crom_last_error()` describes it (per thread),
  and the output arguments are left untouched. The calls that wait (`crom_client_ask`,
  `crom_action_client_ask`, `crom_mode_request_wait`, `crom_asked_wait`, `crom_bridge_next`) also take
  `char ** error` last (may be `NULL`): the same text, to free with `crom_string_free()`,
  for a caller that waits in one thread and reads the failure in another (Node does).
- A null pointer where one is required, or text that is not UTF-8, is `CROM_ERR_ARGUMENT`:
  never a crash. Messages for people are the exception: their text is shown, not refused.
- A handle is used by one thread at a time; different handles may be used from different threads.
- Destroying a null handle does nothing. Inputs and outputs outlive their component.
- Callbacks must not throw or long-jump.

## Functions

| | |
|---|---|
| `crom_component_create`, `crom_component_create_in`, `crom_component_create_with`, `crom_component_destroy` | components: in the domain of the environment, in a given one, or with a command line of their own |
| `crom_component_name`, `crom_component_namespace` | what a component is called |
| `crom_component_follow`, `crom_component_state` | several components of a process with one life cycle: one leads, the others follow; where a component is in its life |
| `crom_component_follow_with`, `crom_component_transition` | a follower with its own code for the transitions of the group (in order, all or none going up, never during a step); a transition made by hand (with the given code, or the component's own from `crom_component_on_transition`): before a run, which then goes on from where it was left and never undoes it, for programs without cycles and for tests; `CROM_ERR_ARGUMENT` while a run drives the group (but inside `crom_component_when_quiet`) |
| `crom_state_name`, `crom_transition_name` (1.14) | the words of the core for a state (`"unconfigured"`, `"inactive"`, `"active"`, `"finalized"`) and a transition (`"configure"`... `"error"`): every language says them with these; static text, `NULL` for another number |
| `crom_connect_in`, `crom_connect_out`, `crom_in_destroy`, `crom_out_destroy` | topics |
| `crom_in_updated`, `crom_in_wait` | is there something new |
| `crom_in_take`, `crom_in_latest` | the newest sample, borrowed from shared memory until the next call on that input: a candidate (D-166), which the input does not hold yet |
| `crom_in_settle`, `crom_in_drain_each` (1.14) | a value is accepted whole, or not at all (D-166): `crom_in_settle(input, refuse, &info, &available)` ends what `crom_in_take` or `crom_in_latest` handed out, refused (the input keeps what it had, with its expiry, and counts the refusal) or accepted, and says what the input holds; any other call on the input accepts it, so a program that does not decode needs nothing. `crom_in_drain_each` is the drain of code that decodes: each sample is accepted only if its `crom_decode_fn` returns `CROM_OK`, and one refused is never offered again. `crom_sample_info_t.generation` changes when the input moves to another topic (its remap, one from outside): a decoded copy of another generation is not its value |
| `crom_in_refused`, `crom_in_invalid_times`, `crom_in_max_age` (1.14) | what the core counted for an input: messages refused (a check that did not match, a damaged header, a decoder that could not read them) and values stamped ahead of the clock of the domain (kept, never fresh: a cycle that asks for freshness is held, as by a stale input); its freshness contract (-1 for none) |
| `crom_in_drain` | the new sample of every writer, through a callback: one writer's in the order it wrote them, writers merged by when they wrote, and never one that expired; `crom_sample_info_t.lost` (1.14) says how many of that writer were lost just before it, and `crom_in_lost` counts them all (D-171) |
| `crom_in_remap`, `crom_out_remap` | change topic at run time |
| `CROM_ERR_CLOSED` | the system is sealed (`crom seal`) and this is not in the seal |
| `crom_remote_ports`, `crom_remote_remap`, `crom_remote_check` (1.5), `crom_remote_reset`, `crom_remote_free` | rewire other components while they run, from outside (what `crom remap` does): rules go in as `crom_remote_rule_t` pairs, answers come back as structures owned by one `crom_remote_t`; `check` says what a remap would do, without doing it |
| `crom_modes_create`, `crom_modes_destroy`, `crom_modes_status`, `crom_modes_history`, `crom_modes_answer_free`, `crom_modes_set`, `crom_mode_request_outcome`, `crom_mode_request_destroy`, `CROM_ERR_MODE` | the modes of the system from a program ([deploy](deploy.md#modes-of-the-system-modes)); a `NULL` component (1.6): those of the domain of the environment, for a tool, asked in the name of its actor (`CROM_ACTOR`): status and history come back as structures owned by one `crom_modes_answer_t`; `crom_modes_set` (with a `reason`, or NULL) and `crom_mode_request_outcome` never wait, also inside a step; a failure says `how` (`CROM_MODE_HOW_FAILED`, `_WITHDRAWN`, `_IN_PROGRESS`, `_SUPERSEDED`); `tick.mode_changed` in the first step after another mode was reached, `crom_component_mode_epoch` outside a cycle |
| `crom_in_has_writer`, `crom_in_writers`, `crom_in_topic`, `crom_out_topic`, `crom_out_capacity`, `crom_out_readers` | state |
| `crom_out_set` | publish a copy of some bytes |
| `crom_out_set_with` | publish what a callback writes straight into shared memory |
| `crom_type_description`, `crom_describe_type`, `crom_string_free` | the description of a message type, as JSON |
| `crom_in_set_max_age` | the freshness contract of an input |
| `crom_cycle_create` (of a component), `crom_cycle_begin`, `crom_cycle_end`, `crom_cycle_stop`, `crom_cycle_report`, `crom_cycle_destroy` | cycles at a fixed rate on a picture of the inputs |
| `crom_cycle_create_named`, `crom_tf_create_for` | other cycles of a component besides its main ones, with a name: a fast loop next to a slow one, each in its thread; they follow the life cycle the main ones drive |
| `crom_cycle_transition_done`, `crom_cycle_state` | the life cycle: accept or refuse a transition, and the state |
| `crom_transition_fail` | from code for a transition that failed instead of refusing (an exception), before it returns `false`: the transition is not made and the component goes through the error processing of ROS 2 (its code gets `CROM_TRANSITION_ERROR`: accepted, unconfigured; otherwise finalized for good, to be made anew); the run that drives it ends with this error, recovered or not, and whoever asked from outside is told it failed (`TRANSITION_ERROR`), not that it was refused |
| `crom_schedule_t.on_miss`, `.miss_after`, `.miss_within`, `.on_stale`, `.stale_after` | what the cycles do when they miss their deadline too often, or an input keeps being stale: a `crom_miss_t` (warn, deactivate, fault with `CROM_TRANSITION_ERROR`, stop with `CROM_STOP_DEADLINE_MISSED` or `CROM_STOP_STALE`) |
| `crom_schedule_t.on_daemon_lost`, `.daemon_lost_after_ns` | what the cycles do when the daemon of the domain is gone for that long (0: 3 s), once it was seen: a `crom_miss_t`, warn by default (said once, and once more when it is back), stop with `CROM_STOP_DAEMON_LOST` |
| `crom_schedule_t.stuck_after_ns`, `.on_stuck` | a step still running after `stuck_after_ns` (0: ten times the deadline, at least one second) is said, and `crom ps` shows it stuck; `CROM_STUCK_EXIT` ends the process with code 70 instead (it needs `stuck_after_ns`), `CROM_STUCK_WARN` only says it |
| `crom_schedule_t.lifecycle_services` | whether the component offers the services of a ROS 2 managed node (1.8, D-157): a `crom_lifecycle_services_t`, `CROM_LIFECYCLE_SERVICES_BY_RULE` (0: when `managed` or not starting active), `_OFFERED` or `_NOT_OFFERED`; `crom lifecycle` drives it either way |
| `crom_cycle_begin_within`, `crom_cycle_lead` | a cycle as one stage of another: several components in a fixed order, on the clock of their domain; a stage with a longer period goes at that rate of its own (`CROM_TICK_REST` in the cycles that are not its own), and one with a managed schedule is handed its transitions |
| `crom_component_schedule` (1.14) | how a component runs when it runs in one way (D-174): `crom_activity_create` with the component's name, kept as its declared schedule; a second one is refused at once (`CROM_ERR_ARGUMENT`), and a run refuses a component whose schedule comes with other activities, saying to make the step one more activity; its `lifecycle_services` says whether the component offers the services of a managed node, its `handle_signals` is not used |
| `crom_activity_create`, `crom_activity_set_step` (1.10), `crom_activity_destroy`, `crom_chain_create`, `crom_chain_add`, `crom_chain_run`, `crom_chain_destroy`, `crom_run` | activities and chains (D-161, [features](features.md#more-than-one-component-in-a-process)); a chain is a `crom_chain_t`: the core runs the work of a component in threads it makes and calls the program back for each step (`crom_step_fn`) and transition (`crom_transition_fn`); a `crom_stage_t` says whose it is and gives its ports as a list of `crom_port_t` (`CROM_PORT_IN`, `_OUT`, `_SHARED_READER`, `_SHARED_WRITER`, `_MAILBOX_RECEIVER`, `_MAILBOX_SENDER`, and since 1.10 `_SERVER`, `_ACTION_SERVER`, `_GOALS_SERVER`), which become its own while it runs (`CROM_ERR_ACTIVITY` from anywhere else); since 1.10 the component keeps every activity made for it, and one made with a `NULL` stage gets its step, ports and shared triggers later with `crom_activity_set_step`; `crom_run` runs them all until one ends (`CROM_STOP_TOGETHER` for the others) while the calling thread drives the life cycle, and with empty lists (1.10) runs every activity the component keeps (none: it stays alive, answering its services, until the run is ended); a run of one activity runs it in the calling thread; a step that returns anything but `CROM_OK` ends the run with that error |
| `crom_run_components`, `crom_component_start_in`, `crom_component_on_transition`, `crom_component_trigger`, `crom_component_guarded` (1.10) | several components in one run (D-161): every activity each keeps, then the activities and loops given, while the calling thread drives the life cycle of each, from the state and with the code it was given (a follower with its leader, which must be in the run); a trigger of a component wakes its activities and the steps of loops of it that name it in `on` when another one, in any thread, raises it (one named in `raises`); a guarded state of a component is shared by its activities and the loops with a step of it, with no list of users |
| `crom_schedule_t.run_flags`, `.at_most_ns` (1.10) | when an activity runs besides its clock, and where: `CROM_RUN_ON_NEW_DATA` (new data on its own inputs), `CROM_RUN_ON_REQUEST` (a server among its ports is asked), `CROM_RUN_WITHOUT_CLOCK` (only for those, or for the shared triggers in `on`), `CROM_RUN_IN_CALLING_THREAD` (in the thread that calls the run, which makes the transitions between its steps; at most one activity or loop of a run); `at_most_ns` is the least time between two runs for data, requests or triggers |
| `crom_component_when_quiet` (1.4) | work done between cycles, with no step of the group in progress: inside, `crom_component_transition` makes its transitions and parameters can be set, so a program configures itself again without ending its run. `crom_stage_t` can give its rates as functions (`rate`, `at_most_rate`), asked each time the component becomes active, and `crom_tick_t` says what the loop of a step has counted (`deadline_misses`, `skipped`) |
| `crom_chain_trigger`, `crom_trigger_raise`, `crom_trigger_destroy` (1.2) | triggers of a chain ([features](features.md#more-than-one-component-in-a-process)): a stage whose `crom_stage_t` names one in `raises` raises it in its step, and the stages after it that name it in `on` run in that same cycle whatever their own period, at most every `at_most_every_ns`; `crom_trigger_raise` anywhere else is `CROM_ERR_ARGUMENT` and raises nothing; what cannot work (a stage that listens to what none before it raises, a trigger nobody raises or listens to) is refused when the loop runs |
| `crom_chain_trigger_on`, `crom_trigger_fired`, `crom_trigger_has_new` (1.9) | triggers by data (D-156): a trigger of a chain the core raises when new data comes on its topics; the stages that name it in `on` run as soon as there is some, also between the cycles of the chain, which wakes up for them, and the others wait for the clock; `at_most_every_ns` bounds their runs for data, besides those of their own period; in the step, `crom_trigger_fired`, `crom_trigger_has_new` and `crom_trigger_has_new_topic` (by the name of the topic, 1.13) say whether, and on which topic of its list, there is data the stage has not had; `crom_stage_t.on_new_data` makes a stage run on the data of its own ports |
| `crom_chain_trigger_on_ports`, `crom_trigger_watch` (1.11) | triggers by data on inputs, not names (D-162): they follow the inputs when they move to another topic and do not own them; made with none and given them later, from any thread (`crom_trigger_watch`), for inputs made when a component configures |
| `crom_step_stop`, `crom_step_trace` | inside a step the core called: the last cycle of the run, and a stretch of it in the trace |
| `crom_type_room` | the room of a shared value or a mailbox: the size given, or the largest message of the type (a type without one needs it given) |
| `crom_shared_create`, `crom_shared_writer`, `crom_shared_reader`, `crom_shared_publish`, `crom_shared_get`, `crom_shared_*_destroy` | the latest value of something between activities, in bytes: one writer, up to 16 readers, nobody waits, a reader sees one value for a whole step; memory fixed when made (`CROM_ERR_TOO_LARGE` beyond it), 1 GiB at most for all its buffers (`CROM_ERR_ARGUMENT` beyond) |
| `crom_mailbox_create`, `crom_mailbox_sender`, `crom_mailbox_receiver`, `crom_mailbox_send`, `crom_mailbox_take`, `crom_mailbox_*_destroy` | notices between activities, in bytes: any sender (one may be used from several threads), one receiver that takes them in order, each once; sending never waits (`sent` false when full); its cells take 1 GiB at most (`CROM_ERR_ARGUMENT` beyond) |
| `crom_shared_begin`, `crom_shared_commit`, `crom_shared_pin`, `crom_mailbox_claim`, `crom_mailbox_commit`, `crom_mailbox_peek`, `crom_mailbox_release` | a shared state made with `capacity` 0, or a mailbox with `size` 0, keeps no bytes: the program keeps the values, of any type, one per buffer (18 at most) or cell, and these say which. The writer fills the buffer it is given, which no reader looks at, and commits it; a reader is told the buffer of the latest value, which the writer leaves alone until that reader asks again. A sender claims a cell, fills it and commits it; the receiver is told the cell of the next message and releases it |
| `crom_observe_component`, `crom_observed_free`, `crom_topic_watch_create`, `crom_topic_watch_look`, `crom_topic_watch_destroy`, `crom_manager_create`, `crom_manager_system_view` (1.5: a view of the system asked in a step and looked at in a later one), `crom_manager_transition`, `crom_manager_set_parameters`, `crom_asked_outcome`, `crom_asked_wait`, `crom_asked_destroy`, `crom_manager_destroy` | other components seen and asked: a component as its pages say it (`crom_component_view_t` with its `crom_cycle_view_t`, owned by the answer), a topic without subscribing (`crom_topic_view_t`: writers, rate since the look before, age, size), a transition or parameters asked without waiting (`CROM_ASKED_PENDING`, `_DONE`, `_NOT_DONE` with `how` and `why`); `crom_manager_create` with a `NULL` component (1.6): a tool that manages the domain of the environment without being a component, audited for its actor |
| `crom_guarded_create`, `crom_guarded_share`, `crom_guarded_with`, `crom_guarded_stats`, `crom_guarded_set_max_hold`, `crom_guarded_destroy`, `crom_guarded_poison`, `crom_guarded_recover`, `CROM_ERR_POISONED` (1.14) | large state shared by activities in place: the lock with priority inheritance, who uses it (`share`, before they run; again only while none of them runs) and its measures (`crom_guarded_stats_t`); the state is the caller's, reached inside `body` of `crom_guarded_with`, which `CROM_ERR_ACTIVITY` refuses (without calling it) from an activity not declared, from elsewhere while they run, and inside another one; `crom_guarded_set_max_hold` (1.1), before they run, the most `body` holds it: what `crom check` counts as blocking, a longer hold counted in `hold_overruns`; a `body` that did not finish (an exception caught by the binding) calls `crom_guarded_poison` before it returns, and every later use is `CROM_ERR_POISONED` until `crom_guarded_recover` calls its `body` with the state as it was left (D-168) |
| `crom_server_serve`, `crom_reply_set` | serve every request that arrived with a `crom_answer_fn`, in this thread: a request it could not read or failed on is not answered, the others are |
| `crom_serve`, `crom_server_take`, `crom_server_wait`, `crom_server_reply`, `crom_server_lost` (1.14), `crom_server_destroy` | the server of a service: the requests that arrived, waiting for them, and their answers; the requests it lost, overwritten in their clients' histories before it took them (each client is told, D-171) |
| `crom_client_create`, `crom_client_ask` (all in one; refused in a step), `crom_client_answer`, `crom_in_step`, `crom_client_ready`, `crom_client_call`, `crom_client_take`, `crom_client_wait`, `crom_client_lost` (1.14), `crom_client_destroy`, `crom_service_timeout` (the time of an ask when the program gives none: 5 s) | a client of a service: ask, and take the answers; `crom_client_take` is `CROM_ERR_LOST` once for each loss (answers overwritten before it took them, or requests its server lost), and `crom_client_lost` counts them |
| `crom_serve_action`, `crom_action_server_poll`, `_accept`, `_offer`, `_decide`, `_goal`, `_stop_requested`, `_feedback`, `_finish`, `_when_busy`, `_destroy` | the server of an action, one goal at a time |
| `crom_serve_action_goals`, `crom_goals_server_poll`, `_take_goal`, `_decide`, `_status`, `_take_cancel`, `_pursued`, `_feedback`, `_finish`, `_destroy` | the server of an action that pursues several goals at once, each named by a `crom_goal_id_t` |
| `crom_action_client_create`, `_ready`, `_send`, `_feedback`, `_result`, `_busy`, `_stop`, `_wait`, `_destroy` | a client of an action |
| `crom_param_declare`, `crom_param_get`, `crom_param_updated`, `crom_param_set`, `crom_param_given`, `crom_component_parameter_names` and `crom_param_find` (the whole configuration of a component: every name, and a handle of any of them whatever its type), `crom_component_freeze_parameters` (no parameter changes from then on, and a reason says why; null lets them change again), `crom_param_destroy` (the parameter stays: declared again the same way, it has the value it had), `crom_component_serve_parameters` | parameters: declared with a type and limits, read, and changed between cycles |
| `crom_tf_create`, `crom_tf_at`, `crom_tf_latest`, `crom_tf_at_through`, `crom_tf_update`, `crom_tf_set_future_extrapolation`, `crom_tf_set_extrapolation_window`, `crom_tf_set_cache`, `crom_tf_set`, `crom_tf_destroy` | TF: the transform between two frames at an instant (0: the latest), interpolated as `tf2` does; a lookup never waits (`CROM_ERR_TRANSFORM` when it is not known). Each cycle sees the frames as they were when it began: a buffer shared by several activities gives each one a view of its own, nothing copied |
| `crom_tf_velocity` (1.14) | `tf2`'s `lookupVelocity`: how fast a frame moves with respect to another at an instant, measured over a window, for a point of a frame and in a reference frame |
| `crom_tf_view_of` (1.14) | what this thread looks up is what the cycle of an activity took when it began: for a step made outside the threads of CROM (`crom_turns_next`) |
| `crom_tf_broadcaster_create`, `crom_tf_send`, `crom_tf_send_static`, `crom_tf_broadcaster_destroy` | TF: telling where frames are |
| `crom_transform_then`, `crom_transform_inverse`, `crom_transform_apply`, `crom_transform_from_xy_yaw`, `crom_transform_yaw` | composing transforms and moving points |
| `crom_transform_rotate`, `crom_transform_quaternion`, `crom_transform_wrench`, `crom_transform_covariance`, `crom_transform_pose_with_covariance` (1.14) | the values of `geometry_msgs` moved as `tf2`'s `doTransform` does: a vector turned, an orientation, a wrench, a covariance (R C R'), a pose with its covariance; structs by value, no pointers |
| `crom_now_ns` | the time of the domain: the system's, or what a simulator or a recording say |
| `crom_ns_add`, `crom_ns_sub`, `crom_ns_scale`, `crom_ns_from_seconds`, `crom_ns_to_msg`, `crom_ns_from_msg` | the rules of time every language uses: saturated arithmetic, seconds and factors rounded to the nanosecond (NaN refused), and the seconds and non-negative nanoseconds of `builtin_interfaces` |
| `crom_log`, `crom_log_n` (a text with its length), `crom_log_set_level` | messages for people: console and `/rosout`; below `CROM_LOG_INFO` left out unless `crom_log_set_level` or `CROM_LOG_LEVEL` (`debug`...`fatal`) says otherwise. One rule for every language: a NUL shows as a space and what is not UTF-8 as U+FFFD; logging never fails because of what it says |
| `crom_in_age` | the age of what an input took, by the clock of the domain (simulated or recorded time too) |
| `crom_in_expired` | whether what an input holds is past what its writer said it is good for (`valid_for_ns`): then it is not handed out |
| `crom_duration_ns` (1.14) | the one conversion of a duration from seconds, for `valid_for`, `max_age`, periods and deadlines in every language: rounded to the nanosecond; negative, NaN, infinite, more than 64 bits of nanoseconds, or a positive value that would round to zero is `CROM_ERR_ARGUMENT` naming what it was for |
| `crom_client_call_wait`, `crom_action_client_ask` (with a callback for the news) | ask and wait, in the core: the wait ends early on shutdown, and a goal that runs out of time is stopped |
| `crom_rate_create_hz`, `crom_rate_create`, `crom_rate_sleep`, `crom_rate_missed`, `crom_rate_period_ns`, `crom_rate_destroy` | a loop at a fixed rate outside the cycles, and the ticks it missed |
| `crom_throttle_create`, `crom_throttle_allow`, `crom_throttle_destroy` | at most once per period (for messages that repeat) |
| `crom_schedule_hz`, `crom_schedule_every`, `crom_schedule_at_most_hz` (1.13), `crom_schedule_check` | a schedule built and checked by the core: languages build one and ask, with no rules of their own |
| `crom_schedule_set` | gives a field whose zero means "not said" (`CROM_SCHEDULE_DEADLINE`, `_BUDGET`, `_MAX_CYCLES`, `_STUCK_WARN`, `_STUCK_EXIT`): more than zero, and the schedule must still hold together; otherwise it is left as it was |
| `crom_in_fresh` | whether what an input took is at most an age old and still good by what its writer said: `get_fresh` in every language |
| `crom_type_definition`, `crom_types_installed` | the text of an installed type and of the types it contains, as bags keep it; what is installed, as JSON |
| `crom_system_view`, `crom_system_watch_create`, `crom_system_watch_look`, `crom_system_watch_graph` (1.5), `crom_system_watch_usage` (1.7), `crom_system_watch_destroy` | what the commands of `crom` say of the domain, as their `--json` (`ps`, `graph`, `remap`, `topic list`, `topic info`, `clock`, `lifecycle list`, `lifecycle get`, `node list`, `service list`, `action list`, `mode`, `mode log`, `audit` and `blackbox` with how far back as the argument, `blackbox incidents`, `blackbox show` with an incident's name, `trace stats` and `trace spans` with how long to follow the traces (1 s if none, at most 30 s); `param describe` asks the node: only through `crom_manager_system_view`), the other machines asked too; and what changed between two looks, as `crom top --json`, or the map with its rates, as `crom graph --json`, or what each machine, process and cycle costs, as `crom usage --json` (D-154). Outside a step; the component may be `NULL` (a tool that is not one) |
| `crom_clock_pin`, `crom_clock_pinned`, `crom_clock_restart` | the clock of the domain, as `crom clock pin`/`unpin` and `crom fault clock reset`: pin it (`"system"`, `"sim"`, `"gazebo"`, `"gazebo <world>"`; `NULL` unpins), what it is pinned to, and its time started again |
| `crom_turns_create`, `crom_turns_next`, `crom_turns_done`, `crom_turns_fail`, `crom_turns_trace`, `crom_turns_run`, `crom_turns_end`, `crom_turns_destroy`, `crom_activity_take_turns`, `crom_component_take_turns` | a run of activities whose steps and transitions the program makes in a thread of its own, for a language that cannot be called from another thread (Node): `crom_turns_next` waits for the next turn of any of them (a step, a transition, the end) and `crom_turns_done` or `crom_turns_fail` (a failure, not a refusal: the error processing) answers it; a slow step keeps only its own activity waiting |
| `crom_bridge_start`, `crom_bridge_next`, `crom_bridge_done`, `crom_bridge_stop`, `crom_bridge_destroy` | a cycle run by a thread of the core whose steps are made by the caller, outside the threads of CROM: for a language that cannot be called from another thread (Node). `next` waits for the next turn (a step, a transition, the end), `done` answers it |
| `crom_action_timeout` | the time of an `ask` of an action when the program gives none: 60 s |
| `crom_cdr_text` | the one rule for the text of a CDR string, for the codecs of every language: UTF-8 without NUL, and its characters for bounds |
| `crom_alloc_note` | an allocation of this thread (1.1): counted by the cycle if a real-time step runs in it. `libcrom_watch`, an interposer of `malloc` (`crom_watch_allocations(<target>)` in CMake, or `LD_PRELOAD`), calls it; `crom_schedule_t.on_alloc` says what then, `crom_run_report_t.allocations` how many |
| `crom_monotonic_ns`, `crom_cycle_trace`, `crom_bridge_trace` | a stretch of a step with a name, in the execution trace (`crom_bridge_trace`, 1.1: of a step made through a bridge) |
| `crom_init`, `crom_ok`, `crom_shutdown`, `crom_why`, `crom_shutdown_clear` | starting and stopping a program as in ROS 2: `crom_init(argc, argv)` takes SIGINT and SIGTERM (a second one ends the process) and gives `argv` to the components; `while (crom_ok())`; `crom_shutdown(reason)` asks for the stop and every wait of the library wakes; `crom_why` says what stopped it (a signal and its number, or the reason given), the first cause kept. A language with its own signal handlers (Python, Node) calls `crom_init` when the program asks, or around a call that waits |
| `crom_testing_domain_create`, `crom_testing_fake_daemon_create`, `crom_testing_fake_daemon_destroy` (1.13) | for tests: a private domain of its own, and a pretend daemon that holds the daemon's lock so that what needs one finds it |
| `crom_options_default`, `crom_abi_major`, `crom_abi_minor`, `crom_last_error` | |

The header documents each one. A program built for `CROM_ABI_MAJOR`.`CROM_ABI_MINOR` runs with a
library of the same major and a minor no older (`crom_abi_major()`, `crom_abi_minor()`).

### Structs that may grow

A struct that may gain fields in 1.x starts with `size_t size`, the size the program was
built with; the library reads and writes no more of it than that. Start one with its
`CROM_..._INIT` macro (or set `size = sizeof(...)` yourself), and fill the options with
`crom_options_default(&options)`. A list the library gives (mode events, cycle views,
remote components) is stepped with `CROM_AT(list, i)`, by the size of its first element:

```c
crom_options_t options = CROM_OPTIONS_INIT;
crom_options_default(&options);
crom_schedule_t schedule = CROM_SCHEDULE_INIT;
```

## Who did what

Every change a program asks of a running system (rewiring, transitions, parameters, modes,
the clock, faults) is written where it is asked and where it is made, with the process
that asked: [`crom audit`](cli.md#crom-audit) shows it. A program that acts for somebody
says who with `CROM_ACTOR=crom-web:alice` in its environment.

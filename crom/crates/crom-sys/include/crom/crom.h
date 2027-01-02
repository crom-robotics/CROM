/* Copyright 2026 Intelligent Robotics Lab
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/** @file
 * CROM C interface.
 *
 * Components read and write topics as encoded messages (CDR, with its 4-byte
 * header): the language on top brings the message types. It is the boundary
 * the C++ and Python APIs are built on.
 *
 * Rules that hold for every function:
 *  - It returns a status. On failure, crom_last_error() describes it and the
 *    output arguments are left untouched (but `error` of the calls that wait).
 *  - A null pointer where one is required, or text that is not UTF-8, is
 *    CROM_ERR_ARGUMENT, never a crash.
 *  - A handle is used by one thread at a time. Different handles may be used
 *    from different threads.
 *  - Destroying a null handle does nothing.
 */

#ifndef CROM__CROM_H_
#define CROM__CROM_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Version of this interface (Aud-23); crom_abi_major() and crom_abi_minor() give those of
 * the library in use. A program built for 1.N runs with a library 1.M, M >= N: a minor version
 * only adds functions, and fields at the end of the structs that start with their size. */
#define CROM_ABI_MAJOR 1u
/** Minor version of this header. */
#define CROM_ABI_MINOR 15u

/** The structs that start with `size_t size` (Aud-23): the library reads no more of one than
 * its size says, and writes no more. Where the caller gives one, it sets its size:
 * `crom_schedule_t s = CROM_SCHEDULE_INIT;`, or zeroes and `s.size = sizeof s`. A struct
 * the library gives may be larger than the one a program was built with: in a list it
 * gives, go from one to the next with CROM_AT(list, i), which steps by the size of the
 * first. */
#ifdef __cplusplus
#define CROM_SIZED(type) ([] {type sized{}; sized.size = sizeof(type); return sized;}())
#else
#define CROM_SIZED(type) {.size = sizeof(type)}
#endif
/** Accesses element `i` of an ABI-sized array of structures returned by the library. */
#define CROM_AT(list, i) \
  ((__typeof__(&(list)[0]))((const char *)(list) + (size_t)(i) * (list)[0].size))

/** Each struct a caller gives, with its size set and the rest zero (the options are then
 * filled with crom_options_default(), a schedule with crom_schedule_hz() or _every()). */
#define CROM_OPTIONS_INIT CROM_SIZED(crom_options_t)
/** Initializes a caller-owned schedule with its ABI size. */
#define CROM_SCHEDULE_INIT CROM_SIZED(crom_schedule_t)
/** Initializes caller-owned parameter options with their ABI size. */
#define CROM_PARAM_OPTIONS_INIT CROM_SIZED(crom_param_options_t)
/** Initializes a caller-owned stage description with its ABI size. */
#define CROM_STAGE_INIT CROM_SIZED(crom_stage_t)
/** Initializes a caller-owned tick result with its ABI size. */
#define CROM_TICK_INIT CROM_SIZED(crom_tick_t)
/** Initializes a caller-owned run report with its ABI size. */
#define CROM_RUN_REPORT_INIT CROM_SIZED(crom_run_report_t)
/** Initializes caller-owned sample information with its ABI size. */
#define CROM_SAMPLE_INFO_INIT CROM_SIZED(crom_sample_info_t)
/** Initializes caller-owned guarded-state statistics with their ABI size. */
#define CROM_GUARDED_STATS_INIT CROM_SIZED(crom_guarded_stats_t)
/** Initializes a caller-owned topic view with its ABI size. */
#define CROM_TOPIC_VIEW_INIT CROM_SIZED(crom_topic_view_t)

/** Every wait of this interface (`timeout_ns`, `wait_ns`) is from 0 (do not wait) to
 * CROM_WAIT_FOREVER (no limit); a negative one is CROM_ERR_ARGUMENT, never "do not wait". */
#define CROM_WAIT_FOREVER INT64_MAX
/** crom_in_remap(): switch at once, without waiting for the new topic to have data. */
#define CROM_REMAP_AT_ONCE (-1)

/** Result of a CROM operation. Zero is success and failures have distinct status codes. */
typedef enum crom_status_t
{
  /** The operation completed successfully. */
  CROM_OK = 0,
  /** A null pointer, text that is not UTF-8, or a value out of range. */
  CROM_ERR_ARGUMENT = 1,
  /** A node, namespace or topic name breaks the ROS naming rules. */
  CROM_ERR_NAME = 2,
  /** Bad ROS_DOMAIN_ID or CROM_SHM_DIR. */
  CROM_ERR_DOMAIN = 3,
  /** The message type is not installed or its definition is invalid. */
  CROM_ERR_TYPE = 4,
  /** The topic exists with another type. */
  CROM_ERR_TYPE_MISMATCH = 5,
  /** The message does not fit in the buffers of the topic. */
  CROM_ERR_TOO_LARGE = 6,
  /** The message could not be encoded (the fill callback failed). */
  CROM_ERR_MESSAGE = 7,
  /** Shared memory failure (for example, no reader place left). */
  CROM_ERR_SHM = 8,
  /** File system failure. */
  CROM_ERR_IO = 9,
  /** A defect inside CROM was contained; the handle involved should be destroyed. */
  CROM_ERR_INTERNAL = 10,
  /** A request got no answer: nobody serves, or the answer did not come in time. */
  CROM_ERR_UNANSWERED = 11,
  /** A call that waits was made inside a step, which must not wait. Nothing was sent. */
  CROM_ERR_WOULD_BLOCK = 12,
  /** A transform between two frames is not known, or not at the instant asked for. */
  CROM_ERR_TRANSFORM = 13,
  /** The system is sealed (crom seal) and this is not in what was sealed: a component, a
   * port or a remapping. Nothing was made or changed. Also: the run it was for is over
   * (turns, crom_component_in_quiet). */
  CROM_ERR_CLOSED = 14,
  /** A port used outside the activity it belongs to: written from another thread while
   * its activity runs, or given to a second activity. Nothing was written. */
  CROM_ERR_ACTIVITY = 15,
  /** The modes of the system: there are none, there is no such mode, or nobody takes a
   * change (no daemon). */
  CROM_ERR_MODE = 16,
  /** A guarded state that code which did not finish left half updated (1.14, D-168):
   * refused until crom_guarded_recover(). */
  CROM_ERR_POISONED = 17,
  /** (1.14, D-171) Answers of a client were overwritten before it took them: it asked more
   * than its server keeps for it without looking. Said once by crom_client_take(); the
   * answers left are handed out after it. */
  CROM_ERR_LOST = 18
} crom_status_t;

/** A component: it appears on the ROS graph as a node. */
typedef struct crom_component_t crom_component_t;
/** A topic open for reading. */
typedef struct crom_in_t crom_in_t;
/** A topic open for writing. */
typedef struct crom_out_t crom_out_t;

/** Settings of one connection. Initialize the ABI size with `CROM_OPTIONS_INIT` and
 * call crom_options_default() for the default settings described below. An argument
 * of NULL to crom_connect_in() or crom_connect_out() selects those defaults directly. */
typedef struct crom_options_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  /** Largest message in bytes. Zero, the default: what its type says if it has a largest size, and
   * otherwise a small start that grows when a message does not fit. Declared, it is
   * where an elastic topic starts, and all there is in a fixed one. */
  size_t capacity;
  /** Maximum simultaneous readers per writer. Defaults to 64. */
  uint32_t max_readers;
  /** History depth announced on the ROS graph. Defaults to 10. */
  uint32_t depth;
  /** Reliable when true, best effort when false, as announced on the ROS graph. Defaults to true. */
  bool reliable;
  /** Transient local when true, volatile when false, as announced on the ROS graph. Defaults to false. */
  bool transient_local;
  /** Never leaves this machine: an output is not sent outside, an input is not fed from
   * outside, even when a node outside publishes the topic. Defaults to false. */
  bool local;
  /** For an output: how many of its last messages are kept besides the latest one, so
   * that a reader that drains the topic misses none. Zero, the default, keeps only the latest value. */
  uint32_t history;
  /** How many readers reading at once the writer never waits for. Zero, the default: a few to start
   * with, more if they are needed; in a fixed topic, eight. */
  uint32_t wait_free_readers;
  /** The memory of a written topic is reserved whole from the start and never made again:
   * what does not fit is an error. Defaults to false, allowing growth. */
  bool fixed;
  /** Its messages are checked: an output adds a check to each one, an input refuses what
   * does not match (damaged, of another topic, without a check) as if it had not come. Every
   * writer of the topic must add it. Defaults to false. */
  bool integrity;
  /** For an output: how long each message is good for after it is published, in
   * nanoseconds. Older, the readers of CROM take it as none: get gives nothing, and a
   * cycle that reads it is held, as with a stale input. 0 (the default): for ever. */
  uint64_t valid_for_ns;
  /** For an input of a real-time cycle: it reads only writers that help it, every read in a
   * counted number of steps (ABI 1.14, D-177). A writer that gives no help (an elastic one) is
   * then refused when the cycle starts. False (the default): such a writer is read in a bounded
   * number of tries, and a read overtaken at every try is busy (crom_in_busy). */
  bool wait_free;
} crom_options_t;

/** Where a sample comes from. */
typedef struct crom_sample_info_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  /** Sequence number given by its writer, starting at 1. */
  uint64_t seq;
  /** Source timestamp, nanoseconds since the Unix epoch. */
  int64_t stamp_ns;
  /** Which writer of the topic it comes from, among those this input has seen. */
  uint64_t writer;
  /** What the input was bound to when it gave it (ABI 1.14): changes when the input moves (its
   * remap, one from outside). A decoded copy of another generation is not its value. */
  uint64_t generation;
  /** Messages of the same writer lost just before it, overwritten in its history before they
   * were read (ABI 1.14, D-171): only a drain says it; 0 otherwise. */
  uint64_t lost;
} crom_sample_info_t;

/** Writes a message into `buffer` (of `capacity` bytes) and returns its size, or a
 * negative number to publish nothing. If the size is larger than `capacity`, an elastic
 * output grows to it and calls again with a larger buffer. It must not throw or
 * long-jump. */
typedef int64_t (* crom_fill_fn)(uint8_t * buffer, size_t capacity, void * user);

/** Receives one message, encoded; `data` is only valid during the call. It must not throw or
 * long-jump. */
typedef void (* crom_bytes_fn)(const uint8_t * data, size_t len, void * user);

/** Receives one sample; `data` is only valid during the call. It must not throw or long-jump. */
typedef void (* crom_sample_fn)(
  const uint8_t * data, size_t len, const crom_sample_info_t * info, void * user);

/** Version of the interface the library implements. */
uint32_t crom_abi_major(void);
/** Returns the minor version of the interface implemented by the loaded library. */
uint32_t crom_abi_minor(void);

/** Text of the last failure in this thread; an empty string if there was none.
 * Valid until the next failing call in this thread. Never null. */
const char * crom_last_error(void);

/** The calls that wait (crom_client_ask, crom_action_client_ask, crom_mode_request_wait,
 * crom_asked_wait, crom_bridge_next) take `char ** error` last, which may be NULL. If it is not, it gets the
 * text of the failure (free it with crom_string_free()), or NULL if the call went well: for a
 * caller that makes the call in another thread than the one that reads the failure (Node,
 * whose waiting calls run in a pool thread), where crom_last_error() would not see it. */

/** Fills a connection options struct with the core's defaults.
 * @param[in,out] options Writable struct with its ABI size initialized by `CROM_OPTIONS_INIT`.
 * @return `CROM_OK` on success or `CROM_ERR_ARGUMENT` if the struct pointer or its size is invalid. */
crom_status_t crom_options_default(crom_options_t * options);

/** Creates a component in the domain given by the environment (ROS_DOMAIN_ID,
 * CROM_SHM_DIR). `node_namespace` may be null for the root namespace. */
crom_status_t crom_component_create(
  const char * name, const char * node_namespace, crom_component_t ** component);

/** Creates a component in domain `domain_id`, with its shared memory in `shm_dir`
 * (null for the default directory of the domain). */
crom_status_t crom_component_create_in(
  const char * name, const char * node_namespace, uint32_t domain_id, const char * shm_dir,
  crom_component_t ** component);

/** Like crom_component_create(), for a component that takes its remappings and its
 * parameters from `arguments` (`count` of them, the first one the name of the program,
 * as in argv) instead of from the command line of the process. */
crom_status_t crom_component_create_with(
  const char * name, const char * node_namespace, const char * const * arguments, size_t count,
  crom_component_t ** component);

/** Makes the life cycle of `leader` the life cycle of `component` too: several components
 * of one process that are configured, activated and shut down as one. Every cycle of
 * `component` then follows where the main cycles of `leader` take it. Before `component`
 * has any cycle. */
crom_status_t crom_component_follow(crom_component_t * component, crom_component_t * leader);

/** Code of a component for a transition of its life cycle (a CROM_TRANSITION_ value):
 * whether it accepts it. */
typedef bool (*crom_on_transition_t)(void * context, int32_t transition);

/** Like crom_component_follow(), with code of `component` for the transitions of the
 * group, called with `context`. Going up (configure, activate) the leader makes it first
 * and then its followers, in the order they followed; if one refuses, those that made it
 * are taken back (cleanup, deactivate) in reverse order and nobody changes state. Going
 * down (deactivate, cleanup, shutdown) the group stops starting steps and waits for those
 * in progress, in every thread; then the followers make it in reverse order and the
 * leader last, and the group goes down whoever refuses. The code runs in the thread that
 * makes the transition, never during a step of the group; `on_transition` and `context`
 * must stay valid until `component` is destroyed, and must not follow nor destroy
 * components of the group. Before the leader makes any transition. */
crom_status_t crom_component_follow_with(
  crom_component_t * component, crom_component_t * leader, crom_on_transition_t on_transition,
  void * context);

/** Makes a transition (a CROM_TRANSITION_ value) of the life cycle of `component` by hand,
 * with its code `on_transition` (null: the component's own, crom_component_on_transition,
 * or none) and that of its followers, as its main cycles would: before a run (which then
 * goes on from where they left it, whatever its start state says), for programs without
 * cycles, and for tests. `made` says whether it was made: not if it does not start from the
 * state the group is in, nor if it is refused going up. CROM_ERR_ARGUMENT if `component`
 * follows another, or while a run drives its group (but inside crom_component_when_quiet
 * and crom_component_in_quiet).
 * The component is not held while the code runs: it may use it. */
crom_status_t crom_component_transition(
  crom_component_t * component, int32_t transition, crom_on_transition_t on_transition,
  void * context, bool * made);

/** Work to do with no step in progress. Left with crom_component_when_quiet(), a status other
 * than CROM_OK ends the run, which says why with the text given to crom_transition_fail()
 * before returning, if any; waited for with crom_component_in_quiet(), it is returned. */
typedef crom_status_t (*crom_quiet_fn)(void * context);
/** Releases the caller-owned context attached to a callback. */
typedef void (*crom_drop_fn)(void * context);

/** (1.4) Leaves `work` to be done between cycles, with no step in progress in any cycle of
 * the component or of its group (D-147). Never waits: it can be asked in a step. The thread
 * that drives the life cycle does it a moment later, in the order it was asked. Inside,
 * crom_component_transition() makes the transitions of the group and parameters can be set:
 * a program configures itself again without ending its run. What is asked from outside
 * meanwhile waits for it. `free_context` (null: none) is called once with `context`, when
 * the work is over or the run ends without doing it; not if this gives an error. */
crom_status_t crom_component_when_quiet(
  crom_component_t * component, crom_quiet_fn work, crom_drop_fn free_context, void * context);

/** (1.14) Does `work` as crom_component_when_quiet() does and waits for it (D-180): its
 * status, CROM_OK if it gave CROM_OK. The work is code of the transitions of `component`: it
 * uses every guarded state its cycles use, in every state of the run. While no run drives
 * the group it runs at once in this thread. CROM_ERR_CLOSED if the run ends before it ran;
 * CROM_ERR_UNANSWERED if it did not start within `timeout_ns` (positive), and then it never
 * runs (begun, it is waited for to its end). In code for the transitions of the group, which
 * holds it, it runs at once. CROM_ERR_ACTIVITY from a step of the group, CROM_ERR_WOULD_BLOCK
 * from another step or from the thread that does the work of the group, busy elsewhere (it
 * could never start). `work` is never
 * called after this returns, so `context` may be on the caller's stack; the component is
 * not held meanwhile, and the work may use it. */
crom_status_t crom_component_in_quiet(
  crom_component_t * component, crom_quiet_fn work, void * context, int64_t timeout_ns);

/** Where a component is in its life: a crom_state_t. What its main cycles last made of it
 * (or those of the component it follows); unconfigured before they start. */
crom_status_t crom_component_state(crom_component_t * component, int32_t * state);

/** Name and namespace of a component, as they are once its arguments are applied. Valid
 * while the component lives; an empty string for a null handle. */
const char * crom_component_name(const crom_component_t * component);
/** Namespace of a component; an empty string for a null handle. */
const char * crom_component_namespace(const crom_component_t * component);
/** How many times the system reached another mode (D-121), to compare with an earlier look
 * outside a cycle (a step reads tick.mode_changed); 0 for a null handle. */
uint32_t crom_component_mode_epoch(const crom_component_t * component);

/** Its inputs and outputs keep working and are destroyed on their own. */
void crom_component_destroy(crom_component_t * component);

/** The description of a type and of every type it uses, as JSON text. Free it with crom_string_free(). */
crom_status_t crom_type_description(crom_component_t * component, const char * ros_type, char ** json);

/** The fields, constants and default values of an installed type and of every type it
 * contains, as JSON text: what a language that builds its message classes at run time
 * needs. Free it with crom_string_free(). */
crom_status_t crom_describe_type(const char * ros_type, char ** json);

/** The text of an installed message type and of every type it contains, as ROS 2 bags keep
 * it (D-125). CROM_ERR_TYPE if it is not installed; CROM_ERR_ARGUMENT for a part of a
 * service or action, which has no text of its own. Free it with crom_string_free(). */
crom_status_t crom_type_definition(const char * ros_type, char ** text);

/** What is installed in the environment, as JSON: {"version":1,"interfaces":[...],
 * "types":[...]}, each sorted; types are the messages and the parts of services and
 * actions. Free it with crom_string_free(). */
crom_status_t crom_types_installed(char ** json);

/** The one rule for the text of a CDR string, for the codecs of every language: UTF-8
 * without NUL, else CROM_ERR_MESSAGE and crom_last_error() says which. `*characters` (when
 * not NULL) gets its code points, which is what bounds count. `data` may be NULL when
 * `size` is 0. Does not allocate unless it fails. */
crom_status_t crom_cdr_text(const char * data, size_t size, size_t * characters);

/** Frees text returned by this library. */
void crom_string_free(char * text);

/** Rewiring components while they run, from outside (crom remap). They are those of the
 * domain of ROS_DOMAIN_ID and CROM_SHM_DIR. Each port does what it is asked the next
 * time it is read or written (between cycles, in a component that runs them).
 *
 * The answers are structures: every text and array in them belongs to the answer
 * (`crom_remote_t`) and stays valid until crom_remote_free(). An empty list is a NULL
 * array with a count of 0. */
typedef struct crom_remote_t crom_remote_t;

/** A port of a component. `kind` is in, out (a topic it reads or writes), server, client
 * (a service), action_server or action_client (an action, moved with all its parts);
 * `declared` is the name it was declared with, which names it in a rule. */
typedef struct crom_remote_port_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  /** `in`, `out` (a topic it reads or writes), `server`, `client` (a service),
   * `action_server` or `action_client` (an action, moved with all its parts). */
  const char * kind;
  /** The name it was declared with: what names it in a rule. */
  const char * declared;
  /** Where it points now. */
  const char * current;
  /** ROS type name of the topic, service or action. */
  const char * ros_type;
} crom_remote_port_t;

/** A component that can be rewired; `machine:/node` names it from another machine. */
typedef struct crom_remote_component_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  /** Its full name. */
  const char * node;
  /** Its process. */
  uint32_t pid;
  /** The machine it runs on (`machine:/node` names it there). */
  const char * machine;
  /** Its ports. */
  const crom_remote_port_t * ports;
  /** How many. */
  size_t port_count;
} crom_remote_component_t;

/** What a rule did to a port (`kind` as in crom_remote_port_t). */
typedef struct crom_remote_change_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  /** What the port is, as `crom_remote_port_t::kind` says. */
  const char * kind;
  /** The port, by the name it was declared with. */
  const char * port;
  /** Where it pointed. */
  const char * before;
  /** Where it points now. */
  const char * now;
} crom_remote_change_t;

/** A rule: point `port` (by the name it was declared with) to `topic`. */
typedef struct crom_remote_rule_t
{
  /** The port. */
  const char * port;
  /** Its new topic (or service, or action). */
  const char * topic;
} crom_remote_rule_t;

/** The components that can be rewired, of every machine if this one has a daemon, and
 * their ports. */
crom_status_t crom_remote_ports(
  crom_remote_t ** answer, const crom_remote_component_t ** components, size_t * count);

/** Points ports of component `node` ("machine:/node" for one of another machine; one of
 * this machine first otherwise) elsewhere, by `rule_count` rules. Inputs switch only once
 * their new topic has data within `when_ready_ns`, if it is positive. Waits `timeout_ns`
 * at most; negative waits are CROM_ERR_ARGUMENT. All or nothing: on failure nothing
 * changed, and crom_last_error() says why for each rule. `changes` are the ports that
 * changed. */
crom_status_t crom_remote_remap(
  const char * node, const crom_remote_rule_t * rules, size_t rule_count, int64_t when_ready_ns,
  int64_t timeout_ns, crom_remote_t ** answer, const crom_remote_change_t ** changes, size_t * count);

/** (1.5) What crom_remote_remap() would do with these rules, without doing it: the same
 * checks (the port, the name, the type where it goes, a sealed system), where the
 * component runs, and nothing asked of it. On a problem, nothing would be done, and
 * crom_last_error() says why for each rule; otherwise `changes` say what would change. It
 * changes nothing (and is not in the audit); a later remap checks again. */
crom_status_t crom_remote_check(
  const char * node, const crom_remote_rule_t * rules, size_t rule_count, int64_t when_ready_ns,
  int64_t timeout_ns, crom_remote_t ** answer, const crom_remote_change_t ** changes, size_t * count);

/** Points every port of component `node` back where it was declared; what changed, as
 * crom_remote_remap() says it. */
crom_status_t crom_remote_reset(
  const char * node, int64_t timeout_ns, crom_remote_t ** answer, const crom_remote_change_t ** changes,
  size_t * count);

/** Frees an answer and everything it handed out. NULL does nothing. */
void crom_remote_free(crom_remote_t * answer);

/** The clock of the domain of ROS_DOMAIN_ID and CROM_SHM_DIR (D-125), as crom clock pin|unpin
 * and crom fault clock reset. A pin lasts while the daemon of the domain lives:
 * "system", "sim", "gazebo" or "gazebo <world>" (CROM_ERR_ARGUMENT otherwise); NULL takes it
 * away. CROM_ERR_UNANSWERED if no daemon serves the domain. */
crom_status_t crom_clock_pin(const char * pin);

/** The pin, as text to free with crom_string_free(), or NULL if there is none. */
crom_status_t crom_clock_pinned(char ** pin);

/** Starts the time of the domain again, as the system's, for a clock left behind: the epochs
 * of the clock before and after. CROM_ERR_ARGUMENT while a source holds it,
 * CROM_ERR_CLOSED in a domain sealed without faults: allowed. */
crom_status_t crom_clock_restart(uint32_t * before, uint32_t * after);

/** The modes of the system (D-105): see them, follow them, change them, from a program;
 * of this machine or of another, through the daemons. The calls that ask (status,
 * history) are for outside a step that must not wait; crom_modes_set() and
 * crom_mode_request_outcome() never wait, also inside a step: a thread of the handle,
 * made with it (before the component runs), sends the request and brings how it went. */
typedef struct crom_modes_t crom_modes_t;
/** A submitted mode-change request and its eventual outcome. */
typedef struct crom_mode_request_t crom_mode_request_t;
/** What an answer about the modes hands out belongs to it until crom_modes_answer_free(). */
typedef struct crom_modes_answer_t crom_modes_answer_t;

/** Where a change stands, or how it ended. */
#define CROM_MODE_CHANGING 0
/** The requested mode was reached. */
#define CROM_MODE_REACHED 1
/** The change ended without reaching the requested mode. */
#define CROM_MODE_FAILED 2
/** Why a change failed (D-121): a component refused, failed or was not there; a transition
 * was not taken in time and was withdrawn (it will never be made); one was taken and did
 * not finish in time (it is being made); or another change was asked meanwhile. */
#define CROM_MODE_HOW_FAILED 1
/** The transition was withdrawn before it was taken. */
#define CROM_MODE_HOW_WITHDRAWN 2
/** The transition was taken and is still in progress. */
#define CROM_MODE_HOW_IN_PROGRESS 3
/** Another mode request superseded this one. */
#define CROM_MODE_HOW_SUPERSEDED 4

/** What the daemon says of the modes. `reached` is NULL when no mode was reached; `names`
 * are the modes, from the most capable to the safest. */
typedef struct crom_mode_status_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  /** The number of the last request. */
  uint64_t number;
  /** The mode it asked for. */
  const char * asked;
  /** Null when no mode was reached. */
  const char * reached;
  /** Where the change stands (`CROM_MODE_*`). */
  int32_t phase;
  /** Reason recorded for the latest request outcome. */
  const char * cause;
  /** What is missing, line by line. */
  const char * const * missing;
  /** Number of entries in `missing`. */
  size_t missing_count;
  /** The modes, from the most capable to the safest. */
  const char * const * names;
  /** Number of entries in `names`. */
  size_t name_count;
} crom_mode_status_t;

/** A change in the history: when (on the wall and on the clock of the domain), from (NULL
 * for no mode) and to, why, how it ended, how long it took, and what failed. */
typedef struct crom_mode_event_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  /** Timestamp of the change in nanoseconds on the wall clock. */
  int64_t wall_ns;
  /** Timestamp of the change in nanoseconds on the domain clock. */
  int64_t domain_ns;
  /** Null when it was in no mode. */
  const char * from;
  /** The mode it went to. */
  const char * to;
  /** Reason recorded for the change outcome. */
  const char * cause;
  /** How it ended (`CROM_MODE_*`). */
  int32_t phase;
  /** Duration of the change in nanoseconds. */
  int64_t took_ns;
  /** What it said, line by line. */
  const char * const * detail;
  /** Number of entries in `detail`. */
  size_t detail_count;
} crom_mode_event_t;

/** The modes for `component`: of `machine` if not NULL, otherwise of this machine, or of the
 * only one that has them. A NULL `component` (1.6): the domain of the environment, asked in
 * the name of the program's actor (CROM_ACTOR), as a tool that is not a component. */
crom_status_t crom_modes_create(crom_component_t * component, const char * machine, crom_modes_t ** modes);
/** Destroys the handle; null does nothing. */
void crom_modes_destroy(crom_modes_t * modes);

/** The modes and what the daemon says of them (`status`: `number` 0 and `asked` empty while
 * it has said nothing). */
crom_status_t crom_modes_status(
  crom_modes_t * modes, crom_modes_answer_t ** answer, const crom_mode_status_t ** status);

/** The last `last` changes, oldest first. */
crom_status_t crom_modes_history(
  crom_modes_t * modes, size_t last, crom_modes_answer_t ** answer, const crom_mode_event_t ** events,
  size_t * count);

/** Frees an answer and everything it handed out. NULL does nothing. */
void crom_modes_answer_free(crom_modes_answer_t * answer);

/** Asks for `mode`, never waiting: the request, to follow. `reason` (NULL for none, at most
 * 256 bytes) goes into the cause of the change, `crom mode log` and the history (D-121). */
crom_status_t crom_modes_set(
  crom_modes_t * modes, const char * mode, const char * reason, crom_mode_request_t ** request);

/** How it ended, never waiting: `phase` CROM_MODE_CHANGING while it is made; REACHED; or
 * FAILED with `now` (the mode it is in, NULL for none: a fallback or the safe mode after
 * a failure), `why`, to free with crom_string_free(), and `how` (CROM_MODE_HOW_*; may be
 * NULL; 0 unless FAILED). CROM_ERR_MODE if it could not even be asked (no modes, no such
 * mode, no daemon), and crom_last_error() says why. */
crom_status_t crom_mode_request_outcome(
  crom_mode_request_t * request, int32_t * phase, char ** now, char ** why, int32_t * how);

/** Waits at most `timeout_ns` for how it ended (outside a step), and says it as
 * crom_mode_request_outcome() does; CROM_ERR_MODE if no answer came in time. `error` (may be
 * NULL): see "The calls that wait" above. */
crom_status_t crom_mode_request_wait(
  crom_mode_request_t * request, int64_t timeout_ns, int32_t * phase, char ** now, char ** why, int32_t * how,
  char ** error);

/** Destroys the request (the change goes on). NULL does nothing. */
void crom_mode_request_destroy(crom_mode_request_t * request);

/** Connects to a topic for reading. `options` may be null for the defaults.
 * The topic does not need to exist yet. */
crom_status_t crom_connect_in(
  crom_component_t * component, const char * topic, const char * ros_type,
  const crom_options_t * options, crom_in_t ** input);

/** Connects to a topic for writing. `options` may be null for the defaults. */
crom_status_t crom_connect_out(
  crom_component_t * component, const char * topic, const char * ros_type,
  const crom_options_t * options, crom_out_t ** output);

/** Destroys an input. */
void crom_in_destroy(crom_in_t * input);
/** Destroys an output. */
void crom_out_destroy(crom_out_t * output);

/** Fully qualified topic name, as it is now (also after a remap from outside). Valid until
 * the next call on the input, or until it is destroyed. */
const char * crom_in_topic(const crom_in_t * input);
/** Topic of an output; an empty string for a null handle. */
const char * crom_out_topic(const crom_out_t * output);

/** Whether a sample newer than the last one taken is available. */
crom_status_t crom_in_updated(crom_in_t * input, bool * updated);

/** Blocks until crom_in_updated() would be true, for at most `timeout_ns`. */
crom_status_t crom_in_wait(crom_in_t * input, int64_t timeout_ns, bool * updated);

/** How old the value the input holds (what it accepted last: crom_in_take, crom_in_latest,
 * crom_in_drain) is, by its source timestamp and the clock of the domain (a simulator's or a
 * recording's when they drive it). `available` is false before any value, for a value stamped
 * ahead of the clock (its time is invalid) and for one of before the clock started again. */
crom_status_t crom_in_age(const crom_in_t * input, int64_t * age_ns, bool * available);

/** Whether the value the input holds is at most `max_age_ns` old, as crom_in_age() counts,
 * and still good by what its writer said (valid_for_ns): false before any sample. What
 * `get_fresh` is in every language. Inside a cycle, as when it began. */
crom_status_t crom_in_fresh(const crom_in_t * input, int64_t max_age_ns, bool * fresh);

/** Whether the value the input holds is past what its writer said it is good for
 * (valid_for_ns): a value a binding keeps is not handed out by its `get` then. False before
 * any sample, and for a writer that said nothing. Inside a cycle, as when it began. */
crom_status_t crom_in_expired(const crom_in_t * input, bool * expired);

/** The newest sample, if it has not been taken yet: `*available` tells. `*data` points
 * into shared memory and stays valid and unchanged until the next call on this input.
 * A value is accepted whole or not at all (D-166): what is handed out becomes the value of
 * the input, unless crom_in_settle() refuses it before any other call on the input (a
 * decoder that could not read it); then the input keeps what it had. */
crom_status_t crom_in_take(
  crom_in_t * input, const uint8_t ** data, size_t * len, crom_sample_info_t * info,
  bool * available);

/** The newest sample the topic holds, taken before or not. Same validity as crom_in_take(). */
crom_status_t crom_in_latest(
  crom_in_t * input, const uint8_t ** data, size_t * len, crom_sample_info_t * info,
  bool * available);

/** Calls `receive` with the new sample of every writer of the topic: those of one writer in
 * the order it wrote them, writers merged by when they wrote; one past what its writer said
 * it is good for does not come. `count` (may be null) gets how many there were. */
crom_status_t crom_in_drain(
  crom_in_t * input, crom_sample_fn receive, void * user, size_t * count);

/** Decides on one sample of crom_in_drain_each(): CROM_OK accepts it (it becomes the value of
 * the input); anything else refuses it. `data` is only valid during the call. It must not
 * throw or long-jump. */
typedef crom_status_t (* crom_decode_fn)(
  const uint8_t * data, size_t len, const crom_sample_info_t * info, void * user);

/** crom_in_drain() for code that decodes (ABI 1.14, D-166): each sample is accepted only if
 * `decode` returns CROM_OK; one refused is counted, never offered again, and the input keeps
 * what it had. `count` (may be null) gets how many were accepted. */
crom_status_t crom_in_drain_each(
  crom_in_t * input, crom_decode_fn decode, void * user, size_t * count);

/** Ends the sample crom_in_take() or crom_in_latest() handed out (ABI 1.14, D-166): refused if
 * `refuse` (the input keeps what it had before, and the refusal is counted; an error if
 * nothing was handed out since the last call), accepted otherwise. Then gives what the input
 * holds: `*info` (with its generation, also when there is no value) and `*available`. */
crom_status_t crom_in_settle(
  crom_in_t * input, bool refuse, crom_sample_info_t * info, bool * available);

/** How long something lasts (valid_for, max_age, periods, deadlines) from seconds: the one
 * conversion of every language (ABI 1.14, D-166). Rounded to the nearest nanosecond; a
 * negative value, NaN, infinity, more than 64 bits of nanoseconds, or a positive value that
 * would round to zero is an error naming `what`. */
crom_status_t crom_duration_ns(double seconds, const char * what, int64_t * ns);

/** Points the input at another topic of the same type: at once with CROM_REMAP_AT_ONCE, or
 * only once the new topic has data, within `wait_ns`; `switched` (may be null) tells. */
crom_status_t crom_in_remap(crom_in_t * input, const char * topic, int64_t wait_ns, bool * switched);

/** Whether the topic has a live writer, and how many, as of the last read. */
bool crom_in_has_writer(const crom_in_t * input);
/** How many live writers the topic has. */
size_t crom_in_writers(const crom_in_t * input);

/** How many messages of its topic the input refused: a check that did not match, a damaged
 * header, or a decoder that could not read them (ABI 1.14, D-166). 0 for NULL. */
uint64_t crom_in_refused(const crom_in_t * input);
/** How many values it accepted stamped ahead of the clock of the domain: kept, never fresh
 * (ABI 1.14, D-166). 0 for NULL. */
uint64_t crom_in_invalid_times(const crom_in_t * input);
/** How many messages of its topic the input lost: overwritten in their writer's history before
 * a drain read them (ABI 1.14, D-171). A drain also says them in the info of the next message
 * of the same writer (`lost`). 0 for NULL. */
uint64_t crom_in_lost(const crom_in_t * input);
/** How many of its reads in a real-time cycle found nothing because a writer that gives it no
 * help (an elastic one) overtook every try (ABI 1.14, D-177): the input kept what it held, and
 * the cycle judged freshness as for a sample that did not come. 0 for NULL. */
uint64_t crom_in_busy(const crom_in_t * input);
/** The freshness contract set with crom_in_set_max_age(), in nanoseconds: -1 for none and
 * for NULL (ABI 1.14, D-166). */
int64_t crom_in_max_age(const crom_in_t * input);

/** Largest message the topic accepts. */
size_t crom_out_capacity(const crom_out_t * output);

/** How many inputs read the output right now: those of this machine, and one for the
 * gateway while somebody outside asks for the topic. No system call. 0 for a null handle. */
size_t crom_out_readers(const crom_out_t * output);

/** Publishes a copy of `data`. `seq` (may be null) gets its sequence number. */
crom_status_t crom_out_set(crom_out_t * output, const uint8_t * data, size_t len, uint64_t * seq);

/** Lends a shared memory buffer to `fill` and publishes what it wrote, without copying it. */
crom_status_t crom_out_set_with(crom_out_t * output, crom_fill_fn fill, void * user, uint64_t * seq);

/** Publishes a copy of `data`, which a publisher outside CROM (`gid`, 16 bytes) sent at
 * `sent_ns` by the clock of its machine: the stamps of its headers are moved to the clock of
 * the domain when that clock is off, as the gateway of cromd does (ABI 1.15, D-197). `seq`
 * (may be null) gets its sequence number; `said` (may be null) what was learnt of the clocks
 * outside, a line each, to free with crom_string_free() (null if nothing). */
crom_status_t crom_out_set_outside(
  crom_out_t * output, const uint8_t * data, size_t len, const uint8_t * gid, int64_t sent_ns,
  uint64_t * seq, char ** said);

/** Moves the output to another topic name. */
crom_status_t crom_out_remap(crom_out_t * output, const char * topic);

/* ---- Cycles: a step at a fixed rate, on a picture of its inputs ----
 *
 *   crom_cycle_create(component, &schedule, &cycle);
 *   for (;;) {
 *     crom_tick_t tick;
 *     if (crom_cycle_begin(cycle, inputs, count, &tick) != CROM_OK) { ... }
 *     if (tick.kind == CROM_TICK_STOP) { break; }
 *     if (tick.kind == CROM_TICK_HELD) { continue; }
 *     ... the step: crom_in_take() / crom_in_latest() on the inputs, crom_out_set() ...
 *     crom_cycle_end(cycle, inputs, count);
 *   }
 *
 * Between crom_cycle_begin() and crom_cycle_end() the inputs show what their topics held
 * when the cycle began: crom_in_latest() gives that sample, crom_in_take() gives it once
 * if it was new, and crom_in_updated() tells whether it was. Give the same inputs to both.
 */

/** The freshness contract of an input: a cycle only runs its step if the input has a
 * sample at most `max_age_ns` old by its source timestamp. Negative: no contract. */
crom_status_t crom_in_set_max_age(crom_in_t * input, int64_t max_age_ns);

/** Whether the cycles run under real-time scheduling. */
typedef enum crom_realtime_t
{
  /** Ordinary scheduling. */
  CROM_REALTIME_OFF = 0,
  /** Real time if the system allows it; the report tells. */
  CROM_REALTIME_IF_PERMITTED = 1,
  /** Real time, or crom_cycle_begin() fails and nothing runs. */
  CROM_REALTIME_REQUIRED = 2
} crom_realtime_t;

/** When the cycles run. All zeroes but the period is a plain schedule. */
typedef struct crom_schedule_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  /** Time between two cycles, in nanoseconds: more than zero, at most a day. */
  int64_t period_ns;
  /** How long a cycle may take, from its scheduled start, before it counts as late.
   * Zero: the period. */
  int64_t deadline_ns;
  /** Stop after this many cycles. Zero: no limit. */
  uint64_t max_cycles;
  /** Whether SIGINT and SIGTERM end the cycles in order instead of killing the process
   * (a signal given again later still does). */
  bool handle_signals;
  /** Whether the cycles are tied to processor `cpu`, with or without real time. */
  bool pin_cpu;
  /** A crom_realtime_t. In real time the thread that calls crom_cycle_begin() runs with a
   * priority that follows from the deadline (the shorter, the higher) and the memory of
   * the process is kept in RAM. The system has to allow it (`ulimit -r`, `ulimit -l`). */
  int32_t realtime;
  /** The processor the cycles are tied to, if `pin_cpu`. */
  uint32_t cpu;
  /** The state the component starts in: a crom_state_t, or zero for active. One that
   * starts unconfigured or inactive waits to be taken further (`crom lifecycle set`). */
  int32_t start_state;
  /** Whether the caller is told of every transition of the life cycle (CROM_TICK_TRANSITION),
   * to run code of its own and accept or refuse it. Otherwise they are simply made. */
  bool managed;
  /** What to do when the deadline is missed `miss_after` times in the last `miss_within`
   * cycles: a crom_miss_t (zero: warn, at most every ten seconds, and go on). Only on the
   * clock of the system. */
  int32_t on_miss;
  /** See on_miss: from 1 to miss_within. Zero in both, with on_miss warn: nothing declared;
   * any other zero is refused, never corrected. */
  uint32_t miss_after;
  /** See on_miss: from 1 to 64. */
  uint32_t miss_within;
  /** What to do when an input is stale `stale_after` cycles in a row: a crom_miss_t. Zero
   * here and in stale_after: nothing more than holding the cycles. */
  int32_t on_stale;
  /** See on_stale: at least 1; zero with CROM_MISS_WARN is nothing declared. */
  uint32_t stale_after;
  /** How long the step takes at most, in nanoseconds: what crom check counts on to say
   * whether the cycles of a machine fit in it; a step that takes longer is counted and
   * said. Zero: not said. More than zero, at most the deadline. */
  int64_t budget_ns;
  /** How long a step may go on before it is said stuck: its deadline is looked at when it
   * ends, and one that never does would say nothing. Zero: ten times the deadline, at least
   * a second. */
  int64_t stuck_after_ns;
  /** What a stuck step does: a crom_stuck_t (zero: say it, once). */
  int32_t on_stuck;
  /** What to do when the daemon of the domain is gone for daemon_lost_after_ns, once it was
   * seen: a crom_miss_t (CROM_MISS_WARN, the default, says it once; CROM_MISS_STOP ends with
   * CROM_STOP_DAEMON_LOST). */
  int32_t on_daemon_lost;
  /** See on_daemon_lost; zero: 3 s. At least 500 ms. */
  int64_t daemon_lost_after_ns;
  /** What to do when a real-time step allocates, if the process watches it (libcrom_watch):
   * a crom_miss_t (zero: count it and say it, at most every ten seconds; CROM_MISS_STOP ends
   * with CROM_STOP_ALLOCATED). 1.1. */
  int32_t on_alloc;
  /** Whether the component offers the services of a ROS 2 managed node (`change_state`,
   * `get_state`... of lifecycle_msgs, and `transition_event`): a crom_lifecycle_services_t.
   * Zero: when `managed` or when it does not start active. Only for the main cycles of a
   * component. 1.8 (D-157). */
  int32_t lifecycle_services;
  /** (1.10, D-161) When it runs besides its clock, and where: CROM_RUN_ flags. Zero: by its
   * clock, in a thread of its own. (1.13) With CROM_RUN_WITHOUT_CLOCK, `period_ns` may be
   * 0: the core then looks between wake-ups at a pace of its own. */
  uint32_t run_flags;
  /** (1.10) With CROM_RUN_ON_NEW_DATA, CROM_RUN_ON_REQUEST or shared triggers, the least time
   * between two runs for them, in nanoseconds; zero: none said. */
  int64_t at_most_ns;
  /** (1.14, D-179) The real-time priority of its thread, from 1 to 90, with real time; zero:
   * the one its deadline gives. */
  int32_t priority;
  /** (1.14, D-179) Where its cycles fall in their period, after the origin of the run, in
   * nanoseconds, less than the period; zero: on it. */
  int64_t offset_ns;
} crom_schedule_t;

/** (1.10, D-161) When an activity runs besides its clock, and where. */
typedef enum crom_run_flag_t
{
  /** It also runs as soon as one of its own inputs has new data. */
  CROM_RUN_ON_NEW_DATA = 1,
  /** It also runs as soon as a server among its own ports is asked. */
  CROM_RUN_ON_REQUEST = 2,
  /** It has no clock: it runs only for data, requests or shared triggers. */
  CROM_RUN_WITHOUT_CLOCK = 4,
  /** It runs in the thread that calls the run, which makes the transitions between its
   * steps; at most one activity or chain of a run. */
  CROM_RUN_IN_CALLING_THREAD = 8
} crom_run_flag_t;

/** Whether a component offers the services of a ROS 2 managed node (D-157). */
typedef enum crom_lifecycle_services_t
{
  /** When it takes part in its transitions (`managed`) or does not start active. */
  CROM_LIFECYCLE_SERVICES_BY_RULE = 0,
  /** Always. */
  CROM_LIFECYCLE_SERVICES_OFFERED = 1,
  /** Never: `crom lifecycle` still drives it. */
  CROM_LIFECYCLE_SERVICES_NOT_OFFERED = 2,
  /** (1.13, D-163) Offered unless it starts active, whatever `managed` says: a component
   * written as a class, managed because it may have code for its transitions. */
  CROM_LIFECYCLE_SERVICES_BY_START = 3
} crom_lifecycle_services_t;

/** What a step that does not end makes the process do. */
typedef enum crom_stuck_t
{
  /** Say it, once, with the cause in its page of status (crom ps). */
  CROM_STUCK_WARN = 0,
  /** Say it and end the process with code 70: the only thing that brings a stuck thread
   * back (deployed, systemd starts it again). */
  CROM_STUCK_EXIT = 1
} crom_stuck_t;

/** What the cycles do when they keep missing their deadline, or an input keeps being stale. */
typedef enum crom_miss_t
{
  /** Say it, at most every ten seconds, and go on. */
  CROM_MISS_WARN = 0,
  /** Go to inactive: the step does not run until something activates it again. */
  CROM_MISS_DEACTIVATE = 1,
  /** The error processing of ROS 2 (CROM_TRANSITION_ERROR). */
  CROM_MISS_FAULT = 2,
  /** End the cycles (CROM_STOP_DEADLINE_MISSED, CROM_STOP_STALE). */
  CROM_MISS_STOP = 3
} crom_miss_t;

/** Where a component is in its life: the states of a ROS 2 managed node, with the numbers
 * lifecycle_msgs gives them. The step only runs while the component is active. */
typedef enum crom_state_t
{
  /** The component is waiting to be configured. */
  CROM_STATE_UNCONFIGURED = 1,
  /** The component is configured and its steps are inactive. */
  CROM_STATE_INACTIVE = 2,
  /** The component is eligible to run its steps. */
  CROM_STATE_ACTIVE = 3,
  /** The component completed its lifecycle and cannot be reactivated. */
  CROM_STATE_FINALIZED = 4
} crom_state_t;

/** A change of state. */
typedef enum crom_transition_t
{
  /** From unconfigured to inactive. */
  CROM_TRANSITION_CONFIGURE = 1,
  /** From inactive to unconfigured. */
  CROM_TRANSITION_CLEANUP = 2,
  /** From inactive to active. */
  CROM_TRANSITION_ACTIVATE = 3,
  /** From active to inactive. */
  CROM_TRANSITION_DEACTIVATE = 4,
  /** From any state to finalized: the cycles end. */
  CROM_TRANSITION_SHUTDOWN = 5,
  /** Only made by the cycles, when a reaction asks for it (CROM_MISS_FAULT): the error
   * processing of ROS 2. Accepted (the component recovered): unconfigured; refused:
   * finalized. Never asked from outside. */
  CROM_TRANSITION_ERROR = 60
} crom_transition_t;

/** What the caller must do after a cycle begins or a bridge returns. */
typedef enum crom_tick_kind_t
{
  /** The step has to run now; then call crom_cycle_end(). */
  CROM_TICK_STEP = 0,
  /** An input broke its freshness contract: the cycle was held and is over. */
  CROM_TICK_HELD = 1,
  /** The cycles are over. */
  CROM_TICK_STOP = 2,
  /** Only with a managed schedule: the component is asked to make a transition (`stop`
   * holds which, a crom_transition_t). Run the code for it and call
   * crom_cycle_transition_done(). */
  CROM_TICK_TRANSITION = 3,
  /** Only from crom_cycle_begin_within(): this stage has nothing to do in this cycle of its
   * sequence. Its component is not active, or it goes at a rate of its own and this is not
   * one of its cycles. Go on with the next stage. */
  CROM_TICK_REST = 4
} crom_tick_kind_t;

/** The reason a run stopped. */
typedef enum crom_stop_t
{
  /** crom_cycle_stop() was called. */
  CROM_STOP_STEP = 0,
  /** SIGINT, SIGTERM or crom_shutdown(). */
  CROM_STOP_SHUTDOWN = 1,
  /** The cycles of the schedule were done. */
  CROM_STOP_MAX_CYCLES = 2,
  /** The component was shut down: its life cycle reached the final state. */
  CROM_STOP_FINALIZED = 3,
  /** The deadline kept being missed, and the schedule said to stop. */
  CROM_STOP_DEADLINE_MISSED = 4,
  /** An input kept being stale, and the schedule said to stop. */
  CROM_STOP_STALE = 5,
  /** Another activity of the same run ended, and the run ended with it. */
  CROM_STOP_TOGETHER = 6,
  /** The daemon of the domain was gone, and the schedule said to stop. */
  CROM_STOP_DAEMON_LOST = 7,
  /** A real-time step allocated, and the schedule said to stop (1.1). */
  CROM_STOP_ALLOCATED = 8
} crom_stop_t;

/** What crom_cycle_begin() found. */
typedef struct crom_tick_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  /** A crom_tick_kind_t. */
  int32_t kind;
  /** With CROM_TICK_STOP, a crom_stop_t; with CROM_TICK_TRANSITION, a crom_transition_t. */
  int32_t stop;
  /** Number of the cycle, starting at 1. Held cycles count. */
  uint64_t cycle;
  /** The time of the cycle, nanoseconds since the Unix epoch. */
  int64_t now_ns;
  /** How long after its scheduled time the cycle started, in nanoseconds. */
  int64_t late_ns;
  /** 1 if the time of the domain started again since the step before: another source (the
   * simulator's after the system's) or a jump back (a simulator that starts again, a
   * recording played from its start). What the step keeps with stamps of the time before
   * is of another time: forget it then. 0 otherwise. */
  int32_t time_reset;
  /** 1 if the system reached another mode since the step before (D-121): what the step
   * computed for the mode before (a plan, a window of measures) is of another mode. Never
   * after a change that failed back to the same mode. 0 otherwise. */
  int32_t mode_changed;
  /** (1.4) Cycles that ended after their deadline since the run started, before this one; and
   * those that never started because the ones before took too long. Of its chain, in a stage. */
  uint64_t deadline_misses;
  /** The same, for those that never started because the ones before took too long (1.4). */
  uint64_t skipped;
} crom_tick_t;

/** What happened during the cycles so far. */
/** The room for the name of a run report, its NUL included (1.14, D-179). */
#define CROM_RUN_REPORT_NAME_SIZE 256

typedef struct crom_run_report_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  /** Why they ended: a crom_stop_t. */
  int32_t stop;
  /** Cycles in which the step ran. */
  uint64_t steps;
  /** Cycles in which the step did not run because a contract broke: an input's freshness, a
   * mandatory input missing (D-182). */
  uint64_t held;
  /** Cycles that finished after their deadline. */
  uint64_t deadline_misses;
  /** Scheduled cycles that never started because the previous ones took too long. */
  uint64_t skipped;
  /** Longest step, in nanoseconds. */
  int64_t max_step_ns;
  /** Longest delay between the scheduled start of a cycle and its real start, in nanoseconds. */
  int64_t max_late_ns;
  /** Real-time priority the cycles ran with; zero under ordinary scheduling. */
  int32_t realtime_priority;
  /** Steps that took longer than the budget. */
  uint64_t budget_overruns;
  /** Allocations inside real-time steps, if the process watches them (1.1). */
  uint64_t allocations;
  /** What ran, NUL-terminated, cut at a character to fit (1.14, D-179): the activity,
   *  `/namespace/component:activity`; the schedule of a component, its one cycle, named as the component (`/talker`, 8.31); a chain,
   *  `/component:chain.name`. */
  char name[CROM_RUN_REPORT_NAME_SIZE];
  /** Cycles in which the step did not run because they were given to the life cycle: a
   * transition, a change of parameters or work in quiet under way (1.14, D-182). */
  uint64_t withheld;
} crom_run_report_t;

/** The cycles of a component. */
/** A schedule of `hz` cycles per second, or of one cycle every `period_ns`, the period as
 * the core computes it and the rest as a structure of zeroes asks (with the signals
 * handled). Then change what is needed, and crom_schedule_check() says whether the cycles
 * can run like that, as crom_cycle_create() would, without making one: a binding asks it
 * instead of checking the fields itself. */
crom_status_t crom_schedule_hz(double hz, crom_schedule_t * schedule);
/** (1.13, D-163) Sets `at_most_ns` of a schedule from a rate in cycles per second, checked
 * as crom_schedule_hz checks one. */
crom_status_t crom_schedule_at_most_hz(crom_schedule_t * schedule, double hz);
/** A schedule of one cycle every `period_ns`. */
crom_status_t crom_schedule_every(int64_t period_ns, crom_schedule_t * schedule);
/** Checks a schedule as a cycle would, without making one: CROM_OK, or what is wrong. */
crom_status_t crom_schedule_check(const crom_schedule_t * schedule);

/** Gives a field of `schedule` whose zero means "not said": more than zero, and the schedule
 * must still hold together (as crom_schedule_check() says); otherwise it is left as it was.
 * One rule for every language: a deadline, budget or limit of zero is never given. */
#define CROM_SCHEDULE_DEADLINE 1
/** Selects the execution budget in nanoseconds. */
#define CROM_SCHEDULE_BUDGET 2
/** Selects the maximum number of cycles. */
#define CROM_SCHEDULE_MAX_CYCLES 3
/** Selects the time in nanoseconds before a stuck-step warning. */
#define CROM_SCHEDULE_STUCK_WARN 4
/** Selects the time in nanoseconds before exiting on a stuck step. */
#define CROM_SCHEDULE_STUCK_EXIT 5
/** Gives a field of `schedule` whose zero means "not said" (D-118): the value must be more
 * than zero, and the schedule must still hold together; otherwise it is left as it was. */
crom_status_t crom_schedule_set(crom_schedule_t * schedule, int32_t what, int64_t value);

/** The cycles of a component or a sequence driven through the C interface. */
typedef struct crom_cycle_t crom_cycle_t;

/** Prepares the cycles of `component` with `schedule`. The first one starts at the first
 * crom_cycle_begin(). While they exist, `crom ps` shows what they are doing.
 * `component` may be null for cycles that only keep time: the ones of a sequence of
 * components (see crom_cycle_begin_within()). */
crom_status_t crom_cycle_create(
  crom_component_t * component, const crom_schedule_t * schedule, crom_cycle_t ** cycle);

/** Prepares cycles of `component` besides its main ones, with a name of their own (letters,
 * digits and '_'): a fast chain next to a slow one, each in its thread, with its rate and
 * its line in `crom ps` (/component:name). They follow the life cycle of the component,
 * which its main cycles drive: their step runs while the component is active. A component
 * has one cycle with each name at a time (and one main cycle).
 * A null `component` selects the process component. A null `name` selects its main cycles. */
crom_status_t crom_cycle_create_named(
  crom_component_t * component, const char * name, const crom_schedule_t * schedule,
  crom_cycle_t ** cycle);

/** The inputs are not touched. */
void crom_cycle_destroy(crom_cycle_t * cycle);

/** A cycle run by a thread of the core whose steps are made by the caller, outside the
 * threads of CROM (D-120): a program of Node, which makes its steps in its own thread.
 * crom_bridge_start takes `cycle` for good (it is not used nor destroyed apart) and the
 * inputs it takes a picture of (they outlive the bridge). crom_bridge_next waits for the
 * next turn (at most `timeout_ns`, CROM_WAIT_FOREVER for no limit): CROM_TICK_STEP (make the
 * step, using the inputs only then, and answer crom_bridge_done(bridge, goes_on, false)),
 * CROM_TICK_TRANSITION (answer crom_bridge_done(bridge, accepted, true); code that failed calls
 * crom_transition_fail first, in the same thread: the error processing follows), CROM_TICK_STOP
 * (the end, again and again), or CROM_TICK_REST if none came in time; never call it from a
 * thread of a cycle of CROM. crom_bridge_stop ends the run; crom_bridge_destroy, once no
 * crom_bridge_next waits on it, gives what the cycles did in `report` (may be NULL). */
typedef struct crom_bridge_t crom_bridge_t;
/** Runs `cycle` (and the `count` inputs it takes a picture of) in a thread of the core; the
 * steps are made by the caller: crom_bridge_next, then crom_bridge_done. The cycle is the
 * bridge's from now on: it is not used again, nor destroyed apart. */
crom_status_t crom_bridge_start(
  crom_cycle_t * cycle, crom_in_t * const * inputs, size_t count, crom_bridge_t ** bridge);
/** The next turn, waiting at most `timeout_ns` (CROM_WAIT_FOREVER: no limit): a step
 * (CROM_TICK_STEP: make it, then crom_bridge_done), a transition (CROM_TICK_TRANSITION:
 * accept it or not with crom_bridge_done), the end (CROM_TICK_STOP, again and again), or
 * CROM_TICK_REST if none came in time. Never call it from the thread of a cycle of CROM. */
crom_status_t crom_bridge_next(
  const crom_bridge_t * bridge, int64_t timeout_ns, crom_tick_t * tick, char ** error);
/** Answers the turn taken last, never waiting: for a step, whether the run goes on (false:
 * it was the last one, it failed or asked to stop); for a transition, whether it is accepted. */
crom_status_t crom_bridge_done(const crom_bridge_t * bridge, bool ok, bool transition);
/** (1.14) A non-blocking socket that becomes readable each time a turn is handed over and when the
 * run is over: for code that must never wait inside a call (Node), which reads it dry and
 * takes the turn with crom_bridge_next and a timeout of 0. Given once, to the caller, who
 * closes it after crom_bridge_destroy. */
crom_status_t crom_bridge_watch(const crom_bridge_t * bridge, int * fd);
/** An allocation was made in this thread (1.1, Aud-4): counted if a real-time step runs in
 * it. Called by the interposer of malloc, libcrom_watch; it neither allocates nor waits. */
void crom_alloc_note(void);
/** Names a stretch of the step in progress (between crom_bridge_next and crom_bridge_done)
 * in the trace of the bridged cycle, between two readings of `crom_monotonic_ns` (ABI 1.1):
 * recorded once the step is answered. Refused outside a step, with an empty name, or past
 * 64 stretches in one step. */
crom_status_t crom_bridge_trace(const crom_bridge_t * bridge, const char * name, uint64_t start_ns, uint64_t end_ns);
/** Ends the run: crom_bridge_next then gives its end. Never waits. */
crom_status_t crom_bridge_stop(const crom_bridge_t * bridge);
/** Destroys the bridge and its cycle, once no crom_bridge_next is waiting on it; what the
 * cycles did in `report` if not null. NULL does nothing. */
void crom_bridge_destroy(crom_bridge_t * bridge, crom_run_report_t * report);

/** Waits until the next cycle has to start and takes the picture of the `count` inputs
 * (`inputs` may be null if `count` is zero). On failure the cycle did not start. */
crom_status_t crom_cycle_begin(
  crom_cycle_t * cycle, crom_in_t * const * inputs, size_t count, crom_tick_t * tick);

/** For several components of one process that run one after the other in every cycle:
 * one cycle without a component keeps the time (`whole`), and each component has a cycle
 * of its own that is begun, inside the step of `whole`, with this function instead of
 * crom_cycle_begin(). It does not wait; its deadline counts from the moment the cycle of
 * `whole` had to start; and the picture of its inputs is taken now, so it shows what the
 * components before it published in this same cycle. Close it with crom_cycle_end().
 *
 * A stage whose schedule has a longer period than `whole` goes at that rate of its own: it
 * runs in the first cycle of `whole` at or after each of its instants, without drift, and
 * rests (CROM_TICK_REST) in the others. A shorter period is an error. Its deadline is the
 * one of `whole` unless its schedule has one. A stage with a managed schedule is handed
 * its transitions here (CROM_TICK_TRANSITION): answer with crom_cycle_transition_done()
 * and begin it again, in the same cycle of `whole`. */
crom_status_t crom_cycle_begin_within(
  crom_cycle_t * cycle, const crom_cycle_t * whole, crom_in_t * const * inputs, size_t count,
  crom_tick_t * tick);

/** Closes the cycle whose step just ran: the inputs follow their topics again. */
crom_status_t crom_cycle_end(crom_cycle_t * cycle, crom_in_t * const * inputs, size_t count);

/** Accepts or refuses the transition the last crom_cycle_begin() handed out. Refused, the
 * component stays in the state it was in, and whoever asked for the transition is told. */
crom_status_t crom_cycle_transition_done(crom_cycle_t * cycle, bool accepted);
/** The word of the core for a state (a crom_state_t: "unconfigured", "inactive", "active",
 * "finalized") or a transition (a crom_transition_t: "configure", "cleanup", "activate",
 * "deactivate", "shutdown", "error"); NULL for another number. Static text (ABI 1.14). */
const char * crom_state_name(int32_t state);
/** The word of the core for a transition (a CROM_TRANSITION_ value): `configure`, `cleanup`,
 * `activate`, `deactivate`, `shutdown` or `error`; NULL for another number. Static text
 * (ABI 1.14). */
const char * crom_transition_name(int32_t transition);
/** Called from code for a transition (of a cycle, a chain, a run or a follower) that
 * failed instead of refusing it, an exception for example, before it returns: the
 * transition is not made, the component goes through the error processing of ROS 2 (its
 * code is called with CROM_TRANSITION_ERROR: accepted, unconfigured; otherwise finalized,
 * to be made anew), and the run that drives it ends with this error (NULL: "an error").
 * Refusing is returning false; failing is a fault. */
crom_status_t crom_transition_fail(const char * reason);

/** The state of the life cycle of the component: a crom_state_t. */
crom_status_t crom_cycle_state(crom_cycle_t * cycle, int32_t * state);

/** Makes the cycle in progress the last one: the next crom_cycle_begin() says CROM_TICK_STOP. */
crom_status_t crom_cycle_stop(crom_cycle_t * cycle);

/** What happened so far. */
crom_status_t crom_cycle_report(crom_cycle_t * cycle, crom_run_report_t * report);

/* ---- Services: a request, and the answer to it ----
 *
 * No callbacks: a server looks at the requests that arrived when it wants to (in its
 * step) and answers them; a client sends a request and looks later for the answer.
 * Requests and answers are encoded messages (CDR, with its header) of the types
 * `<service type>_Request` and `<service type>_Response`.
 *
 *   crom_serve(component, "/add_two_ints", "example_interfaces/srv/AddTwoInts", NULL, &server);
 *   while (crom_server_take(server, &data, &len, &ticket, &available) == CROM_OK && available) {
 *     ... decode the request, encode the answer ...
 *     crom_server_reply(server, &ticket, answer, answer_len);
 *   }
 */

/** A handle for receiving service requests and sending responses. */
typedef struct crom_server_t crom_server_t;
/** A handle for sending service requests and collecting responses. */
typedef struct crom_client_t crom_client_t;

/** A request a server took: give it back with the answer. */
typedef struct crom_ticket_t
{
  /** Who asked. */
  uint64_t client;
  /** Which of its requests it is. */
  uint64_t seq;
} crom_ticket_t;

/** Serves service `name` of type `service_type` (`pkg/srv/Name`). `options` may be null;
 * its capacity is the largest request and the largest response. A server does not get
 * what was asked before it started. */
crom_status_t crom_serve(
  crom_component_t * component, const char * name, const char * service_type,
  const crom_options_t * options, crom_server_t ** server);
/** Destroys a server. */
void crom_server_destroy(crom_server_t * server);

/** The next request that was not taken yet, oldest first: `*available` tells. `*data`
 * stays valid until the next call on this server. */
crom_status_t crom_server_take(
  crom_server_t * server, const uint8_t ** data, size_t * len, crom_ticket_t * ticket,
  bool * available);

/** Sleeps until a request is there to be taken, for at most `timeout_ns`: `*pending` tells.
 * A server that serves without a rate of its own: wait, then take and reply what is there.
 * Refused inside a step, which keeps its pace. */
crom_status_t crom_server_wait(crom_server_t * server, int64_t timeout_ns, bool * pending);

/** Answers the request `ticket` came with. */
crom_status_t crom_server_reply(
  crom_server_t * server, const crom_ticket_t * ticket, const uint8_t * data, size_t len);

/** (1.13, D-163) Answers every request waiting, oldest first, with what `answer` sets with
 * crom_reply_set: `answer` returns CROM_OK with the response set, CROM_ERR_MESSAGE if it
 * could not read the request, another status if it failed. A request it could not read or
 * on which it failed is not answered, the others are, and the first of those is the status
 * returned (its reason in `error`, may be NULL); an error of the library ends it at once.
 * `served` (may be NULL) gets how many were answered. `answer` is called in this thread. */
typedef struct crom_reply_t crom_reply_t;
/** Decodes a request and writes its encoded answer into the buffer provided by the server. */
typedef crom_status_t (*crom_answer_fn)(void * user, const uint8_t * request, size_t len, crom_reply_t * reply);
/** Answers every request waiting, oldest first, with what `answer` sets (1.13, D-163): a
 * request it could not read or on which it failed is not answered, the others are, and the
 * first of those is the status returned (its reason in `error`); an error of the library
 * ends it at once. `served` (may be NULL) gets how many were answered. */
crom_status_t crom_server_serve(
  crom_server_t * server, crom_answer_fn answer, void * user, size_t * served, char ** error);
/** The response the code of crom_server_serve answers with: `len` bytes of the response type. */
crom_status_t crom_reply_set(crom_reply_t * reply, const uint8_t * data, size_t len);

/** How many requests the server lost: overwritten in their clients' histories before it took
 * them (ABI 1.14, D-171). Each client is told which: its take gives CROM_ERR_LOST. 0 for NULL. */
uint64_t crom_server_lost(const crom_server_t * server);

/** Makes requests to service `name`. The service does not need to be served yet. */
crom_status_t crom_client_create(
  crom_component_t * component, const char * name, const char * service_type,
  const crom_options_t * options, crom_client_t ** client);
/** Destroys a client. */
void crom_client_destroy(crom_client_t * client);

/** Whether a server of the service is there. A request sent while there is none is not
 * answered. */
crom_status_t crom_client_ready(crom_client_t * client, bool * ready);

/** Sends a request, without waiting. `seq` (may be null) gets its number, which its
 * answer will carry. */
crom_status_t crom_client_call(crom_client_t * client, const uint8_t * data, size_t len, uint64_t * seq);

/** The next answer that arrived, with the number of the request it answers: `*available`
 * tells. `*data` stays valid until the next call on this client. CROM_ERR_LOST once for each
 * loss: answers overwritten before they were taken, or requests its server lost (D-171). An
 * answer that came after a loss may be given before it is told. */
crom_status_t crom_client_take(
  crom_client_t * client, const uint8_t ** data, size_t * len, uint64_t * seq, bool * available);

/** The answer to the last request sent with crom_client_call, once, when it has arrived:
 * `*available` tells. Answers to older requests are dropped. For a step, which must not
 * wait: it asks in one cycle and looks here in the ones that follow. `*data` stays valid
 * until the next call on this client. */
crom_status_t crom_client_answer(
  crom_client_t * client, const uint8_t ** data, size_t * len, bool * available);

/** Whether the calling thread is running the step of a component right now (between a
 * crom_cycle_begin that gave a step and its crom_cycle_end). The calls that wait for
 * somebody else are refused there with CROM_ERR_WOULD_BLOCK: a step has a pace to keep. */
bool crom_in_step(void);

/** How long a call to a service waits when no time is given, in every language: the
 * nanoseconds of crom_client_ask's `timeout_ns` by default (5 s). */
int64_t crom_service_timeout(void);

/** How long an ask of an action waits when no time is given, in every language: the
 * nanoseconds of crom_action_client_ask's `timeout_ns` by default (60 s, a whole goal). */
int64_t crom_action_timeout(void);

/** Asks and waits for the answer, all in one: waits for a server if there is none yet,
 * sends the request and gives its answer, within `timeout_ns` in all. Otherwise it is
 * CROM_ERR_UNANSWERED, and crom_last_error() says what was missing. `*answer` stays valid
 * until the next call on this client. Refused inside a step (CROM_ERR_WOULD_BLOCK). */
crom_status_t crom_client_ask(
  crom_client_t * client, const uint8_t * data, size_t len, int64_t timeout_ns,
  const uint8_t ** answer, size_t * answer_len, char ** error);

/** Sends a request and waits for its answer, for at most `timeout_ns`: `*available` is false
 * if it did not arrive in time (it may still: crom_client_take() hands it out then). Ends
 * at once when the process is being shut down. Not for a step that must not block. */
crom_status_t crom_client_call_wait(
  crom_client_t * client, const uint8_t * data, size_t len, int64_t timeout_ns,
  const uint8_t ** answer, size_t * answer_len, bool * available);

/** Blocks until an answer may have arrived, for at most `timeout_ns`. Not for a step that
 * must not block. */
crom_status_t crom_client_wait(crom_client_t * client, int64_t timeout_ns, bool * arrived);

/** How many of its calls the client was told were lost (ABI 1.14, D-171): answers overwritten
 * before it took them, and requests its server lost. 0 for NULL. */
uint64_t crom_client_lost(const crom_client_t * client);

/* ---- Actions: a goal that takes time, news while it is pursued, and how it ends ----
 *
 * No callbacks, no thread per goal, and nothing to keep track of. A server pursues one
 * goal at a time; in each step it looks at what arrived, takes the next goal if it is
 * free, and says how the one it pursues is going or how it ended:
 *
 *   crom_action_server_poll(server);
 *   while (crom_action_server_offer(server, &data, &len, &any) == CROM_OK && any) {
 *     crom_action_server_decide(server, wanted(data, len));   // take it or not
 *   }
 *   crom_action_server_goal(server, &data, &len, &any, &started);
 *   if (any) { ... crom_action_server_feedback(...) or crom_action_server_finish(...) }
 *
 * A client sends a goal and looks in later steps at its news and at how it ended.
 * Goals, results and news are encoded messages (CDR) of `<action type>_Goal`, `_Result`
 * and `_Feedback`. An action is what it is in ROS 2: `ros2 action` works on it.
 */

/** A server that pursues at most one action goal at a time. */
typedef struct crom_action_server_t crom_action_server_t;
/** A handle for sending goals, requesting cancellation and collecting action updates. */
typedef struct crom_action_client_t crom_action_client_t;

/** What a single-goal action server does when a new goal arrives while busy. */
enum
{
  CROM_BUSY_REPLACE = 0,  /**< a newer goal comes next: the server is told to stop (default) */
  CROM_BUSY_QUEUE = 1,    /**< a newer goal waits its turn */
  CROM_BUSY_REJECT = 2    /**< a newer goal is rejected */
};

/** The terminal outcomes of an accepted action goal. */
enum
{
  CROM_GOAL_SUCCEEDED = 4,  /**< reached */
  CROM_GOAL_CANCELED = 5,   /**< given up because it was asked to stop */
  CROM_GOAL_ABORTED = 6     /**< given up by the server */
};

/** Serves action `name` of type `action_type` (`pkg/action/Name`), one goal at a time. */
crom_status_t crom_serve_action(
  crom_component_t * component, const char * name, const char * action_type,
  const crom_options_t * options, crom_action_server_t ** server);
/** Destroys the server of an action. */
void crom_action_server_destroy(crom_action_server_t * server);

/** What to do with a goal that arrives while another is pursued: one of CROM_BUSY_*. */
crom_status_t crom_action_server_when_busy(crom_action_server_t * server, int32_t busy);

/** Looks at what arrived: attends whoever asks for results or asks to stop. Once per
 * step, before the calls below. */
crom_status_t crom_action_server_poll(crom_action_server_t * server);

/** While no goal is pursued: the next goal that was asked for (`*available` tells), to
 * be taken or not with crom_action_server_decide. `*data` stays valid until then. */
crom_status_t crom_action_server_offer(
  crom_action_server_t * server, const uint8_t ** data, size_t * len, bool * available);
/** Takes the goal that was offered, or tells whoever asked that it is not taken. */
crom_status_t crom_action_server_decide(crom_action_server_t * server, bool accept);
/** (1.13, D-163) While no goal is pursued, decides on the goals asked for, oldest first,
 * until one is taken: `decide` returns CROM_OK with `take` set (true takes it),
 * CROM_ERR_MESSAGE if it could not read the goal, another status if it failed (refused
 * either way, and said at the end); with `decide` NULL the first is taken without being
 * read. `taken` gets whether one was. The first failure is the status returned, its reason
 * in `error` (may be NULL). `decide` is called in this thread. */
typedef crom_status_t (*crom_decide_fn)(void * user, const uint8_t * goal, size_t len, bool * take);
/** While no goal is pursued, decides on the goals asked for, oldest first, until one is taken
 * (1.13, D-163): with `decide` NULL the first is taken without being read. `taken` gets
 * whether one was. A goal `decide` failed on is refused and the next offered; the first
 * failure is the status returned, its reason in `error`. An error of the library ends it. */
crom_status_t crom_action_server_accept(
  crom_action_server_t * server, crom_decide_fn decide, void * user, bool * taken, char ** error);

/** The goal being pursued (`*available` tells), and whether it was taken in this step:
 * the moment to start from scratch. `*data` stays valid until the goal ends. */
crom_status_t crom_action_server_goal(
  crom_action_server_t * server, const uint8_t ** data, size_t * len, bool * available,
  bool * started);

/** Whether the goal being pursued was asked to stop: by whoever asked for it, or by a
 * newer goal (CROM_BUSY_REPLACE). */
crom_status_t crom_action_server_stop_requested(crom_action_server_t * server, bool * requested);

/** Says how the goal being pursued is going. */
crom_status_t crom_action_server_feedback(
  crom_action_server_t * server, const uint8_t * data, size_t len);

/** Says how the goal being pursued ended (one of CROM_GOAL_*), with its result. The
 * server is free for the next goal. */
crom_status_t crom_action_server_finish(
  crom_action_server_t * server, int32_t status, const uint8_t * data, size_t len);

/* ---- An action server that pursues several goals at once ----
 *
 * Each goal has a name. In each step the server looks at what arrived, decides on the
 * goals asked for, learns which ones were asked to stop, and says how each one it
 * pursues is going or how it ended:
 *
 *   crom_goals_server_poll(server);
 *   while (crom_goals_server_take_goal(server, &id, &data, &len, &any) == CROM_OK && any) {
 *     crom_goals_server_decide(server, &id, wanted(data, len));
 *   }
 *   while (crom_goals_server_take_cancel(server, &id, &any) == CROM_OK && any) { ... }
 *   crom_goals_server_feedback(server, &id, ...) or crom_goals_server_finish(server, &id, ...)
 */

/** A server that can pursue several action goals at once. */
typedef struct crom_goals_server_t crom_goals_server_t;

/** The name of a goal (unique_identifier_msgs/UUID). */
typedef struct crom_goal_id_t
{
  /** The sixteen bytes of the name. */
  uint8_t bytes[16];
} crom_goal_id_t;

/** States reported while an action goal is unknown or has not yet finished. */
enum
{
  CROM_GOAL_UNKNOWN = 0,    /**< not known to the server */
  CROM_GOAL_ACCEPTED = 1,   /**< accepted, not pursued yet */
  CROM_GOAL_EXECUTING = 2,  /**< being pursued */
  CROM_GOAL_CANCELING = 3   /**< being pursued, and asked to stop */
};

/** Serves action `name` of type `action_type`, several goals at once. */
crom_status_t crom_serve_action_goals(
  crom_component_t * component, const char * name, const char * action_type,
  const crom_options_t * options, crom_goals_server_t ** server);
/** Destroys the server. */
void crom_goals_server_destroy(crom_goals_server_t * server);

/** Looks at what arrived. Every other call does it too. */
crom_status_t crom_goals_server_poll(crom_goals_server_t * server);

/** The next goal asked for and not looked at yet (`*available` tells): its name and the
 * goal. It must be decided with crom_goals_server_decide; `*data` stays valid until then. */
crom_status_t crom_goals_server_take_goal(
  crom_goals_server_t * server, crom_goal_id_t * id, const uint8_t ** data, size_t * len,
  bool * available);
/** Accepts or rejects a goal taken with crom_goals_server_take_goal. */
crom_status_t crom_goals_server_decide(crom_goals_server_t * server, const crom_goal_id_t * id, bool accept);

/** Where a goal is: one of CROM_GOAL_*. */
crom_status_t crom_goals_server_status(crom_goals_server_t * server, const crom_goal_id_t * id, int32_t * status);

/** The next goal that was asked to stop and the component was not told about yet. The
 * server keeps pursuing it until the component says how it ended. */
crom_status_t crom_goals_server_take_cancel(crom_goals_server_t * server, crom_goal_id_t * id, bool * available);

/** The goals being pursued: up to `capacity` of them in `ids`, and how many there are. */
crom_status_t crom_goals_server_pursued(
  crom_goals_server_t * server, crom_goal_id_t * ids, size_t capacity, size_t * count);

/** Says how a goal is going. */
crom_status_t crom_goals_server_feedback(
  crom_goals_server_t * server, const crom_goal_id_t * id, const uint8_t * data, size_t len);

/** Says how a goal ended: CROM_GOAL_SUCCEEDED, _CANCELED or _ABORTED, with its result. */
crom_status_t crom_goals_server_finish(
  crom_goals_server_t * server, const crom_goal_id_t * id, int32_t status, const uint8_t * data,
  size_t len);

/** Asks action `name`. It does not need to be served yet. */
crom_status_t crom_action_client_create(
  crom_component_t * component, const char * name, const char * action_type,
  const crom_options_t * options, crom_action_client_t ** client);
/** Destroys a client of an action. */
void crom_action_client_destroy(crom_action_client_t * client);

/** Whether a server of the action is there. A goal sent while there is none is asked of nobody. */
crom_status_t crom_action_client_ready(crom_action_client_t * client, bool * ready);

/** Sends a goal, which becomes the one this client follows. It does not wait. */
crom_status_t crom_action_client_send(crom_action_client_t * client, const uint8_t * data, size_t len);

/** News of the goal this client follows, once (`*available` tells): the latest one, or
 * with `latest` false the next one in order. `*data` stays valid until the next call. */
crom_status_t crom_action_client_feedback(
  crom_action_client_t * client, bool latest, const uint8_t ** data, size_t * len,
  bool * available);

/** How the goal this client follows ended, once, when it has (`*available` tells): one of
 * CROM_GOAL_* and its result. A goal the server did not take is CROM_ERR_UNANSWERED. */
crom_status_t crom_action_client_result(
  crom_action_client_t * client, int32_t * status, const uint8_t ** data, size_t * len,
  bool * available);

/** Asks for a goal and waits until it ends, all in one: waits for a server if there is
 * none, sends the goal, gives each piece of news to `news` (may be null) in order, and
 * says how it ended: its status (one of CROM_GOAL_*) and its result, valid until the
 * next call on this client. Within `timeout_ns` in all; past it the server is asked to
 * stop and it is CROM_ERR_UNANSWERED, as it is if nobody serves, the goal is rejected, or
 * the process is being shut down. Not for a step that must not block. */
crom_status_t crom_action_client_ask(
  crom_action_client_t * client, const uint8_t * goal, size_t len, int64_t timeout_ns,
  crom_bytes_fn news, void * user, int32_t * status, const uint8_t ** result,
  size_t * result_len, char ** error);

/** Whether this client follows a goal that has not ended yet. */
crom_status_t crom_action_client_busy(crom_action_client_t * client, bool * busy);

/** Asks the server to stop pursuing the goal this client follows. */
crom_status_t crom_action_client_stop(crom_action_client_t * client);

/** Blocks until something may have happened to the goal, for at most `timeout_ns`.
 * Refused inside a step (CROM_ERR_WOULD_BLOCK). */
crom_status_t crom_action_client_wait(
  crom_action_client_t * client, int64_t timeout_ns, bool * happened);

/* ---- Parameters: values with a name, a type and limits ----
 *
 * A parameter is declared with its default value, which fixes its type, and with what
 * it admits. The component reads it when it wants to. A change asked from outside
 * (`ros2 param set`) is checked against what was declared and applied between cycles,
 * never inside a step; one that breaks what was declared is refused.
 *
 *   crom_param_value_t speed = {.type = CROM_PARAM_DOUBLE, .double_value = 1.0};
 *   crom_param_options_t limits = {.description = "m/s", .has_range = 1, .min = 0, .max = 2};
 *   crom_param_declare(component, "max_speed", &speed, &limits, &param);
 *   ...
 *   crom_param_get(param, &speed);     // in the step
 */

/** Value discriminants for `crom_param_value_t::type`. */
enum
{
  /** Boolean value in `bool_value`. */
  CROM_PARAM_BOOL = 1,
  /** Signed 64-bit integer in `integer_value`. */
  CROM_PARAM_INTEGER = 2,
  /** Floating-point value in `double_value`. */
  CROM_PARAM_DOUBLE = 3,
  /** UTF-8 string in `string_value`. */
  CROM_PARAM_STRING = 4,
  /** Array of bytes in `array`. */
  CROM_PARAM_BYTE_ARRAY = 5,
  /** Array of bytes representing booleans in `array`. */
  CROM_PARAM_BOOL_ARRAY = 6,
  /** Array of `int64_t` in `array`. */
  CROM_PARAM_INTEGER_ARRAY = 7,
  /** Array of `double` in `array`. */
  CROM_PARAM_DOUBLE_ARRAY = 8,
  /** Array of UTF-8 string pointers in `array`. */
  CROM_PARAM_STRING_ARRAY = 9
};

/** The value of a parameter: `type` says which of the other fields holds it. */
typedef struct crom_param_value_t
{
  uint8_t type;               /**< one of CROM_PARAM_* */
  uint8_t bool_value;         /**< 0 or 1 */
  /** A whole number. */
  int64_t integer_value;
  /** A number. */
  double double_value;
  const char * string_value;  /**< NUL-terminated UTF-8 */
  /** The items of an array: uint8_t (bytes, and 0 or 1 for true and false), int64_t,
   * double, or const char *. */
  const void * array;
  /** How many items. */
  size_t count;
} crom_param_value_t;

/** What a parameter admits. */
typedef struct crom_param_options_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  const char * description;  /**< what it is for; may be null */
  uint8_t read_only;         /**< 1: nobody changes it after it is declared */
  uint8_t has_range;         /**< 1: `min` and `max` are the limits of a number */
  uint8_t required;          /**< 1: no value of its own: one must be given from outside */
  /** The smallest value. */
  double min;
  /** The largest value. */
  double max;
} crom_param_options_t;

/** A handle for a parameter declared by a component. */
typedef struct crom_param_t crom_param_t;

/** Declares parameter `name` of the component. Its value is `default_value` unless one
 * was given on the command line (`--ros-args -p name:=value`); either must fit what
 * `options` (may be null) says. The first parameter of a component brings its parameter
 * services with it. */
crom_status_t crom_param_declare(
  crom_component_t * component, const char * name, const crom_param_value_t * default_value,
  const crom_param_options_t * options, crom_param_t ** param);
/** Destroys the handle. The parameter stays declared for as long as its component lives. */
void crom_param_destroy(crom_param_t * param);

/** The value of the parameter. What `value` points to stays valid until the next call on
 * this parameter. */
crom_status_t crom_param_get(crom_param_t * param, crom_param_value_t * value);

/** Whether the parameter changed since crom_param_get last read it. */
crom_status_t crom_param_updated(crom_param_t * param, bool * updated);

/** Whether a value for a parameter was given from outside when the program started
 *  (-p name:=value or a parameter file), declared or not. */
crom_status_t crom_param_given(crom_component_t * component, const char * name, bool * given);

/** Changes the parameter from inside the component: checked like a change from outside. */
crom_status_t crom_param_set(crom_param_t * param, const crom_param_value_t * value);

/** Answers what was asked about the parameters of the component from outside, and
 * applies the changes asked for. The cycles of a component do it between steps; a
 * component that runs a loop of its own calls it there. */
crom_status_t crom_component_serve_parameters(crom_component_t * component);

/** (1.3) The names of the parameters declared so far in the component, in order and one per
 * line (D-146). Free `names` with crom_string_free(). With crom_param_find(), what reads
 * the whole configuration of a component. */
crom_status_t crom_component_parameter_names(crom_component_t * component, char ** names);

/** A handle of a parameter declared before, whatever its type: crom_param_get() says it.
 * CROM_ERR_ARGUMENT if no such parameter was declared. Destroy it with
 * crom_param_destroy(). */
crom_status_t crom_param_find(crom_component_t * component, const char * name, crom_param_t ** param);

/** From now on no parameter of the component changes, from outside or from inside: every
 * change is refused, and `reason` says why. What a system whose configuration was checked
 * does before it moves (D-146). Parameters are still read, and new ones declared. With a
 * null `reason` they change again. */
crom_status_t crom_component_freeze_parameters(crom_component_t * component, const char * reason);

/* ---- Other components, seen and asked (D-123) ----
 *
 * Other components and topics, seen from a program (D-123): what `crom ps` and `crom top`
 * read, outside a step. And asked things without waiting: a transition, parameters. */
/** An owned observation that keeps a component view and its nested data alive. */
typedef struct crom_observed_t crom_observed_t;
/** A topic watcher that keeps a previous snapshot for rate measurements. */
typedef struct crom_topic_watch_t crom_topic_watch_t;
/** An asynchronous client for requests concerning components in a domain. */
typedef struct crom_manager_t crom_manager_t;
/** A pending or completed asynchronous request made by a manager. */
typedef struct crom_asked_t crom_asked_t;

/** One cycle of a component (its page in `crom ps`). */
typedef struct crom_cycle_view_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  const char * name;         /**< the component, or component:activity */
  const char * role;         /**< "chain rt", or empty */
  /** Time between two cycles. */
  int64_t period_ns;
  /** How long a cycle may take. */
  int64_t deadline_ns;
  /** Number of the last cycle. */
  uint64_t cycle;
  /** Cycles in which the step ran. */
  uint64_t steps;
  /** Cycles held by a contract that broke: an input's freshness, a mandatory input (D-182). */
  uint64_t held;
  /** Cycles that ended after their deadline. */
  uint64_t deadline_misses;
  /** Cycles that never started. */
  uint64_t skipped;
  /** Length of the last step. */
  int64_t last_step_ns;
  /** Longest step. */
  int64_t max_step_ns;
  /** Latest start of a cycle after its time. */
  int64_t max_late_ns;
  int32_t rt_priority;       /**< 0 under ordinary scheduling */
  uint64_t lock_waits;       /**< times a step waited for a guarded state (D-98) */
  /** The longest of those waits. */
  int64_t lock_max_wait_ns;
  /** The longest a step held a guarded state. */
  int64_t lock_max_hold_ns;
  /** Cycles given to the life cycle: a transition, a change of parameters, work in quiet
   * (1.14, D-182). */
  uint64_t withheld;
} crom_cycle_view_t;

/** A component as its pages say it. */
typedef struct crom_component_view_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  /** Its full name. */
  const char * node;
  int32_t state;             /**< 1 unconfigured, 2 inactive, 3 active, 4 finalized; 0 none */
  const char * cause;        /**< why a reaction took it out of work, or that it is stuck */
  int64_t stuck_ns;          /**< how long its stuck step had run; -1 if not stuck */
  /** The process it runs in. */
  uint32_t pid;
  /** Its cycles: the main one and those of its activities. */
  const crom_cycle_view_t * cycles;
  /** Number of entries in `cycles`. */
  size_t cycle_count;
} crom_component_view_t;

/** A topic as its slots say it on this machine. */
typedef struct crom_topic_view_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  uint32_t writers;          /**< live writers here (the daemon, for what comes from outside, apart) */
  double hz;                 /**< publications per second since the look before; -1 at the first */
  int64_t age_ns;            /**< since its newest message; -1 if none */
  int64_t message_size;      /**< of its newest message, in bytes; -1 if none */
  uint64_t memory;           /**< shared memory it takes, in bytes */
  int64_t lag;               /**< messages its slowest live reader is behind; -1 if none reads */
} crom_topic_view_t;

/** The live component `node` (its full name) of the domain of `component`: its life cycle
 * and its cycles, owned by `answer` until crom_observed_free(). CROM_ERR_ARGUMENT if no
 * such component runs here. */
crom_status_t crom_observe_component(
  const crom_component_t * component, const char * node, crom_observed_t ** answer,
  const crom_component_view_t ** view);
/** Frees what crom_observe_component() handed out. NULL does nothing. */
void crom_observed_free(crom_observed_t * answer);

/** What the commands of `crom` say of the domain of `component`, as their `--json` says it
 * (the same text, with its "version" and shape; their types in TypeScript are in
 * `@crom/types`): `what` is "ps", "graph", "topic list", "topic info", "clock",
 * "lifecycle list", "lifecycle get", "node list", "service list" or "action list" (each
 * node, service, action and topic with where it comes from: "crom" or "ros2"); `argument`
 * is the topic of "topic info" and the component of "lifecycle get", NULL for the others. `*json` is freed with
 * crom_string_free(). The other machines of the domain are asked: not inside a step
 * (CROM_ERR_WOULD_BLOCK). A `what` it does not know, or a wrong argument, is
 * CROM_ERR_ARGUMENT. `component` may be NULL: then the domain of ROS_DOMAIN_ID and
 * CROM_SHM_DIR, for a tool that looks without being a component. */
crom_status_t crom_system_view(
  const crom_component_t * component, const char * what, const char * argument, char ** json);

/** `crom top --json` (and, 1.5, `crom graph --json`): what changed in the domain between two looks. Create takes the first
 * picture; each look says what changed since the one before. Outside a step. `component`
 * may be NULL, as in crom_system_view(). */
typedef struct crom_system_watch_t crom_system_watch_t;
/** Takes the first snapshot of the component domain. A null component selects the
 * domain from the environment, as in crom_system_view(). */
crom_status_t crom_system_watch_create(const crom_component_t * component, crom_system_watch_t ** watch);
/** Returns the changes since the previous snapshot, in the shape of `crom top --json`.
 * Outside a step. Free `*json` with crom_string_free(). */
crom_status_t crom_system_watch_look(crom_system_watch_t * watch, char ** json);
/** (1.5) The map since the look before, as `crom graph --json` says it, with its rates (a
 * look of top and one of the map are looks alike: use a watch for each); `all` keeps the
 * topics and services every node has. */
crom_status_t crom_system_watch_graph(crom_system_watch_t * watch, bool all, char ** json);
/** (1.7) What each machine, process and cycle costs, as `crom usage --json` says it (D-154):
 * cores, memory, network, temperature, the CROM processes and their cycles, with the rates
 * since the look of usage before (null on the first). Read only when asked. */
crom_status_t crom_system_watch_usage(crom_system_watch_t * watch, char ** json);
/** Null is accepted. */
void crom_system_watch_destroy(crom_system_watch_t * watch);

/** Looks at `topic` again and again without subscribing: its rate is what was published
 * between two looks. */
crom_status_t crom_topic_watch_create(const crom_component_t * component, const char * topic, crom_topic_watch_t ** watch);
/** The topic now; its rate since the look before. Outside a step. */
crom_status_t crom_topic_watch_look(crom_topic_watch_t * watch, crom_topic_view_t * view);
/** Destroys the watch. NULL does nothing. */
void crom_topic_watch_destroy(crom_topic_watch_t * watch);

/** Asks other components of the domain of `component` (NULL, 1.6: of the environment)
 * without waiting, each to answer within `timeout_ns`; it has a thread of its own (made
 * outside a step). A transition (a
 * crom_transition_t) or parameters, judged by the component as when given any other way:
 * the request, to follow; asking and looking at it never wait, also inside a step. */
#define CROM_ASKED_PENDING 0
/** The request completed successfully. */
#define CROM_ASKED_DONE 1
/** The request completed without the requested result. */
#define CROM_ASKED_NOT_DONE 2
/** Something to ask other components of the domain of `component` without waiting, each
 * answering within `timeout_ns`. It has a thread of its own: made outside a step. */
crom_status_t crom_manager_create(const crom_component_t * component, int64_t timeout_ns, crom_manager_t ** manager);
/** Destroys the manager (requests still followed keep it working). NULL does nothing. */
void crom_manager_destroy(crom_manager_t * manager);
/** Takes `node` through `transition` (a crom_transition_t), never waiting: also inside a
 * step. The request, to follow. */
crom_status_t crom_manager_transition(
  const crom_manager_t * manager, const char * node, int32_t transition, crom_asked_t ** asked);
/** Gives `node` the `count` parameters `names`/`values` in one request, never waiting:
 * also inside a step. The request, to follow. */
crom_status_t crom_manager_set_parameters(
  const crom_manager_t * manager, const char * node, const char * const * names,
  const crom_param_value_t * values, size_t count, crom_asked_t ** asked);
/** (1.5) Asks what crom_system_view() gives (`what`, and its `argument` or NULL), without
 * waiting: a step that watches the system asks in one cycle and looks in another (D-151).
 * Once DONE, `why` is the JSON text. */
crom_status_t crom_manager_system_view(
  const crom_manager_t * manager, const char * what, const char * argument, crom_asked_t ** asked);
/** `phase` CROM_ASKED_PENDING, DONE, or NOT_DONE with `how` (CROM_MODE_HOW_*; may be NULL)
 * and `why`, to free with crom_string_free(). Waiting: outside a step; CROM_ERR_UNANSWERED
 * if no answer came in time. */
crom_status_t crom_asked_outcome(const crom_asked_t * asked, int32_t * phase, int32_t * how, char ** why);
/** Waits at most `timeout_ns` for how it went (outside a step), said as
 * crom_asked_outcome() does; CROM_ERR_UNANSWERED if no answer came in time. */
crom_status_t crom_asked_wait(
  const crom_asked_t * asked, int64_t timeout_ns, int32_t * phase, int32_t * how, char ** why, char ** error);
/** Destroys the request (it goes on; its answer is not kept). NULL does nothing. */
void crom_asked_destroy(crom_asked_t * asked);

/* ---- The component of the process (D-124) ----
 *
 * A program of ROS 2 takes from CROM activities with their schedule, deadlines, reactions,
 * real time and `crom ps` without making a component: crom_activity_create, crom_run,
 * crom_cycle_create_named and crom_now_ns take NULL as the component of the process. It is
 * made the first time it is needed, called as the program, in the domain of the environment,
 * without services of parameters or of a managed node (the program has its own nodes): in the
 * graph of ROS 2 it is a node of that name with its /rosout only (D-189); `crom ps`,
 * `crom lifecycle` and the traces see it as any component. One per process, kept until it ends. */

/* ---- Activities and chains (D-87) ----
 *
 * The core runs the work of a component in threads of its own and calls the code of the
 * program back for each step and each transition. An activity is one way a component
 * runs (its schedule, its ports, its step); a chain runs several components one after the
 * other in every cycle. crom_run() runs them all until one ends, the others with it,
 * while the thread that calls it drives the life cycle: no step of any of them is in
 * progress while a transition is made or parameters change (one that would start then is
 * held, never made to wait).
 *
 * The ports given to a stage or an activity become its own: while the run lasts its
 * outputs are written only from its step (CROM_ERR_ACTIVITY otherwise), its inputs show
 * during each step what their topics held when its cycle began, and one in real time has
 * them all ready before it starts. The handles given must outlive the run, and only the
 * threads of the run use them while it lasts. The code is called from those threads. */

/** A sequence of stages executed in a fixed order. */
typedef struct crom_chain_t crom_chain_t;
/** A trigger of a chain (1.2, D-144): see crom_chain_trigger. */
typedef struct crom_trigger_t crom_trigger_t;
/** An independently scheduled activity and its step. */
typedef struct crom_activity_t crom_activity_t;
/** What a step is given while it runs. */
typedef struct crom_step_t crom_step_t;
/** Shared storage for the latest value, with one writer and several readers. */
typedef struct crom_shared_t crom_shared_t;
/** The writing endpoint of a shared value. */
typedef struct crom_shared_writer_t crom_shared_writer_t;
/** A reading endpoint of a shared value. */
typedef struct crom_shared_reader_t crom_shared_reader_t;
/** A bounded queue from several senders to one receiver. */
typedef struct crom_mailbox_t crom_mailbox_t;
/** A sending endpoint of a mailbox. */
typedef struct crom_mailbox_sender_t crom_mailbox_sender_t;
/** The receiving endpoint of a mailbox. */
typedef struct crom_mailbox_receiver_t crom_mailbox_receiver_t;
/** A lock and its accounting for state stored by the caller. */
typedef struct crom_guarded_t crom_guarded_t;

/** The kind of a port given to a stage or an activity, and so of its handle. */
typedef enum crom_port_kind_t
{
  CROM_PORT_IN = 1,               /**< crom_in_t */
  CROM_PORT_OUT = 2,              /**< crom_out_t */
  CROM_PORT_SHARED_READER = 3,    /**< crom_shared_reader_t */
  CROM_PORT_SHARED_WRITER = 4,    /**< crom_shared_writer_t */
  CROM_PORT_MAILBOX_RECEIVER = 5, /**< crom_mailbox_receiver_t */
  CROM_PORT_MAILBOX_SENDER = 6,   /**< crom_mailbox_sender_t */
  /** (1.10, D-161) Servers: an activity whose schedule says CROM_RUN_ON_REQUEST wakes when
   * one of them is asked. */
  CROM_PORT_SERVER = 7,           /**< crom_server_t */
  CROM_PORT_ACTION_SERVER = 8,    /**< crom_action_server_t */
  CROM_PORT_GOALS_SERVER = 9      /**< crom_goals_server_t */
} crom_port_kind_t;

/** A tagged handle for a port used by an activity or a stage. */
typedef struct crom_port_t
{
  /** Discriminant identifying the concrete handle type. */
  int32_t kind;
  /** Handle corresponding to `kind`. It must outlive the run. */
  void * handle;
} crom_port_t;

/** The code of a step: CROM_OK, or a status that ends the run with an error. */
typedef crom_status_t (*crom_step_fn)(void * user, crom_step_t * step, const crom_tick_t * tick);
/** The code of a transition (a crom_transition_t): whether it accepts it. */
typedef bool (*crom_transition_fn)(void * user, int32_t transition);
/** (1.4) A rate, in cycles per second. */
typedef double (*crom_rate_fn)(void * user);

/** One component of a chain, or what an activity does. */
typedef struct crom_stage_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  /** Whose cycles they are (a chain; not used by an activity). */
  crom_component_t * component;
  /** Not its main cycles but others with this name (a chain); NULL for the main ones. */
  const char * cycle;
  /** Its own period (no shorter than the chain's); 0 for the chain's. */
  int64_t period_ns;
  /** Its own deadline; 0 for the chain's. */
  int64_t deadline_ns;
  /** The state it starts in (a crom_state_t); 0 for the chain's. */
  int32_t start_state;
  /** Its ports: they become the chain's or the activity's. */
  const crom_port_t * ports;
  /** How many. */
  size_t port_count;
  /** Its step. */
  crom_step_fn step;
  /** Its code for transitions (a chain); NULL: they are simply made. */
  crom_transition_fn transition;
  /** Given back to `step` and `transition`. */
  void * user;
  /** The triggers of its chain its step may raise with crom_trigger_raise (1.2); NULL: none. */
  crom_trigger_t * const * raises;
  /** How many. */
  size_t raises_count;
  /** The triggers of its chain that make it run besides its own rate, when a stage before it
   * raises one (1.2); NULL: none. It needs a period of its own. */
  crom_trigger_t * const * on;
  /** How many. */
  size_t on_count;
  /** With triggers, the least time between two of its cycles: one that comes sooner waits
   * for the first cycle that is not (1.2); 0: none. No longer than its period, no shorter
   * than the chain's. */
  int64_t at_most_every_ns;
  /** (1.4) Its rate, instead of `period_ns`, and the most often it runs, instead of
   * `at_most_every_ns`; NULL: none. Called with `user` each time the component becomes
   * active, with no transition in progress and before its first step, in the thread of the
   * chain (D-147): a rate that is part of the configuration. One that cannot be ends the run.
   * (1.10, D-161) Of an activity too: its schedule is then the most often it runs. */
  crom_rate_fn rate;
  /** The most often it runs, asked with `user` (1.4), instead of `at_most_every_ns`; NULL:
   * none. */
  crom_rate_fn at_most_rate;
  /** (1.9) It also runs as soon as one of its own inputs has new data, also between the
   * cycles of its chain (D-156): a trigger by data on the topics of its ports, at most as
   * often as `at_most_every_ns` (or `at_most_rate`) for data, besides its own rate; without
   * one, as many times for data as the chain has cycles. */
  bool on_new_data;
} crom_stage_t;

/** A chain called `name` with the rate, deadline and real time of `schedule`. */
crom_status_t crom_chain_create(const char * name, const crom_schedule_t * schedule, crom_chain_t ** chain);
/** Adds a component at the end of the chain; its cycle is made now. */
crom_status_t crom_chain_add(crom_chain_t * chain, const crom_stage_t * stage);
/** (1.14, D-173) As crom_chain_add, and the step also runs as soon as a server among its ports
 * (a service, an action) is asked (D-161), at most as often as its `at_most_every_ns` says. */
crom_status_t crom_chain_add_on_request(crom_chain_t * chain, const crom_stage_t * stage);
/** A trigger of the chain (1.2, D-144), called `name` in what is said about it. A stage that
 * names it in `raises` raises it in its step, and the stages after it that name it in `on`
 * run in that same cycle of the chain, in their order, whatever their own rate says; their
 * next cycle by the clock is then a whole period later. Nothing else raises it. Made before
 * the stages that name it are added; crom_run and crom_chain_run refuse what cannot work (a
 * stage that listens to what no stage before it raises, a trigger nobody raises or nobody
 * listens to). Destroyed after the chain has run. */
crom_status_t crom_chain_trigger(crom_chain_t * chain, const char * name, crom_trigger_t ** trigger);
/** (1.9) A trigger of the chain raised by the core when new data comes on `topics` (`count`
 * names, at most 64, each once, a relative one as the component of the first stage that
 * names it in `on` resolves it; D-156): the stages that name it in `on` run as soon as
 * there is some, also between the cycles of the chain, which wakes up for them; a cycle woken
 * by data runs only the stages that listen, and the clock of the chain keeps its place. For
 * them `at_most_every_ns` bounds the runs for data, besides those of their own rate. No step
 * raises it (crom_trigger_raise refuses), and no stage names it in `raises`. */
crom_status_t crom_chain_trigger_on(
  crom_chain_t * chain, const char * name, const char * const * topics, size_t count, crom_trigger_t ** trigger);
/** (1.11, D-162) The same, on what `inputs` read (`count` of them, at most 64, each once;
 * none yet is allowed, given later with crom_trigger_watch):
 * it follows them when they move to another topic (crom remap, crom_in_remap), and does not
 * own them, so they go on being read wherever they are. The places of crom_trigger_has_new
 * are those of `inputs`. */
crom_status_t crom_chain_trigger_on_ports(
  crom_chain_t * chain, const char * name, const crom_in_t * const * inputs, size_t count,
  crom_trigger_t ** trigger);
/** (1.11, D-162) Gives a trigger made by crom_chain_trigger_on_ports other inputs to watch
 * from now on (`count` of them, at most 64, each once; none wakes nothing), from any thread:
 * for inputs made later than the trigger, as a component that makes them when it
 * configures. Its chain takes their topics between its cycles; the places of
 * crom_trigger_has_new are those of the last list. Refused for another trigger. */
crom_status_t crom_trigger_watch(const crom_trigger_t * trigger, const crom_in_t * const * inputs, size_t count);
/** (1.9) In the step of a stage that listens to a trigger by data: whether one of its topics
 * has data the stage has not had since its last run (`fired`), and whether the topic at
 * `index` of its list has (`has_new`; false for a place it has not). False for a trigger that
 * is not by data. Never wait, nothing allocated. */
crom_status_t crom_trigger_fired(const crom_trigger_t * trigger, bool * fired);
/** Whether the topic at `index` of a trigger by data has data the stage whose step runs has
 * not had (D-156, 1.9); false for a place it has not. Never waits, nothing allocated. */
crom_status_t crom_trigger_has_new(const crom_trigger_t * trigger, size_t index, bool * has_new);
/** (1.13, D-163) The same, by the name of one of its topics, on the core's list: false for a
 * name it has not. */
crom_status_t crom_trigger_has_new_topic(const crom_trigger_t * trigger, const char * topic, bool * has_new);
/** Raises it for the cycle in progress: only in the step of a stage that declared it
 * (CROM_ERR_ARGUMENT anywhere else, and nothing is raised). One atomic write: never waits. */
crom_status_t crom_trigger_raise(const crom_trigger_t * trigger);
/** Destroys a trigger: after its chain has run, or was destroyed. */
void crom_trigger_destroy(crom_trigger_t * trigger);
/** Runs the chain in this thread until it is told to stop (a sequence on its own): its
 * report and one per stage, up to `stage_count`. The chain is used up. */
crom_status_t crom_chain_run(
  crom_chain_t * chain, crom_run_report_t * whole, crom_run_report_t * stages, size_t stage_count);
/** Destroys a chain (one that ran, or never did). */
void crom_chain_destroy(crom_chain_t * chain);

/** An activity of `component` called `name` (letters, digits and `_`), with its schedule,
 * its ports and its step (of `stage`, only `ports`, `port_count`, `step`, `user` and, since
 * 1.10, the shared triggers in `raises` and `on`). `component` NULL: of the component of the
 * process (see "The component of the process"). The component keeps it until a run takes
 * it (1.10, D-161): `crom_run` with no lists runs every activity a component keeps. `stage`
 * NULL (1.10): made now, given its step with `crom_activity_set_step` before it runs.
 * Destroyed before a run took it, it is no longer kept, and its step is never called. */
crom_status_t crom_activity_create(
  crom_component_t * component, const char * name, const crom_schedule_t * schedule,
  const crom_stage_t * stage, crom_activity_t ** activity);
/** (1.10, D-161) The step, ports and shared triggers of an activity made with a NULL stage:
 * once, before a run takes it. */
crom_status_t crom_activity_set_step(crom_activity_t * activity, const crom_stage_t * stage);
/** (1.14, D-162, D-173) An activity made with a NULL stage also runs as soon as one of `inputs`
 * (`count` of them, at most 64, each once), which it does not own, has new data: they go on
 * being read where the program keeps them, and it follows them when they move. Before its
 * step (crom_activity_set_step, crom_activity_take_turns). */
crom_status_t crom_activity_on_new_data_of(
  crom_activity_t * activity, const crom_in_t * const * inputs, size_t count);
/** (1.14, D-161, D-173) The same for `topics` (`count` names, at most 64, each once), by name,
 * without reading them. */
crom_status_t crom_activity_on_topics(crom_activity_t * activity, const char * const * topics, size_t count);
/** (1.14, D-174) How `component` runs when it runs in one way: an activity, kept by the
 * component, that is its one cycle (`/component` in crom ps, crom check and the trace) and in
 * a run drives its life cycle itself, between its steps, with the code of
 * crom_component_on_transition; crom_run with lists refuses such a component. A run refuses
 * a component that declares its schedule and also has activities (its step is then one more
 * activity); a second one is refused at once. Its
 * schedule's `lifecycle_services` says whether the component offers the services of a managed
 * node; `handle_signals` is not used (the run takes the signals, as any run). */
crom_status_t crom_component_schedule(
  crom_component_t * component, const crom_schedule_t * schedule, const crom_stage_t * stage,
  crom_activity_t ** activity);

/* ---- Turns (1.12, D-161) ----
 * For a program whose code no thread of CROM may call (Node): its activities and its life
 * cycle run in the core as any other, and when a step or a transition is due, the thread of
 * its activity (or the one that drives the life cycle) hands it over to the turns, under the
 * id the program gave, and waits for the answer. The program takes the turns of all of them,
 * one at a time, with crom_turns_next and answers each with crom_turns_done (which does not
 * wait). A program that must never wait inside a call (Node: nothing of CROM in the pool of
 * libuv) watches crom_turns_watch with its own loop, takes the turns with a timeout of 0,
 * and starts the run with crom_turns_start. A slow step keeps only its own activity
 * waiting. The ports of an activity are used by the program only between the turn of one of
 * its steps and its answer, when its thread waits: then its outputs are written by it. */
/** A worker that executes turns requested by the caller. */
typedef struct crom_turns_t crom_turns_t;
/** Makes turns, none handed over yet. */
crom_status_t crom_turns_create(crom_turns_t ** turns);
/** An activity made with a NULL stage gets its ports and shared triggers from `stage`, as with
 * crom_activity_set_step, and its steps are made by whoever takes `turns`, under `id`; the
 * stage's step is not used (it may be NULL). Each id hands over one turn at a time. */
crom_status_t crom_activity_take_turns(
  crom_activity_t * activity, const crom_stage_t * stage, const crom_turns_t * turns, uint64_t id);
/** The transitions of `component` are answered by whoever takes `turns`, under `id`. */
crom_status_t crom_component_take_turns(crom_component_t * component, const crom_turns_t * turns, uint64_t id);
/** The next turn, waiting at most `timeout_ns` (CROM_WAIT_FOREVER: no limit): whose (`id`) and
 * what (`tick`): CROM_TICK_STEP (make it, then crom_turns_done), CROM_TICK_TRANSITION (the
 * transition in `tick.stop`: accept it or not with crom_turns_done), CROM_TICK_STOP once the
 * turns ended, CROM_TICK_REST if none came in time. */
crom_status_t crom_turns_next(
  const crom_turns_t * turns, int64_t timeout_ns, uint64_t * id, crom_tick_t * tick, char ** error);
/** Answers the turn of `id`: the step was made (`ok`; false ends the run with an error) and
 * asks to stop the run (`stop`), or the transition is accepted (`ok`). Never waits.
 * CROM_ERR_ARGUMENT if `id` has no turn taken and not answered; CROM_ERR_CLOSED (1.14) once the
 * turns are over (an answer that came after the run ended). */
crom_status_t crom_turns_done(const crom_turns_t * turns, uint64_t id, bool ok, bool stop);
/** Answers the turn of `id` with a failure and its reason: a step that failed, or code for a
 * transition that failed (not a refusal: crom_turns_done with ok false refuses; a failed
 * transition goes through the error processing, as with crom_transition_fail). The run
 * ends with that error. Never waits. */
crom_status_t crom_turns_fail(const crom_turns_t * turns, uint64_t id, const char * reason);
/** Runs `components` as crom_run_components with no lists (what each keeps) and ends `turns`
 * when the run is over, whatever its end. `error` (may be NULL) gets why it failed: this
 * call waits, so it is made away from the thread that would read crom_last_error. */
crom_status_t crom_turns_run(
  const crom_turns_t * turns, crom_component_t * const * components, size_t count,
  crom_run_report_t * reports, size_t report_count, char ** error);
/** (1.14) crom_turns_run in two: starts the run in a thread of CROM and returns at once; the
 * turns end when it is over (crom_turns_next says CROM_TICK_STOP). `components` and
 * `reports` stay alive until crom_turns_join or crom_turns_destroy returns. One run per turns. */
crom_status_t crom_turns_start(
  const crom_turns_t * turns, crom_component_t * const * components, size_t count,
  crom_run_report_t * reports, size_t report_count);
/** (1.14) Waits for the run crom_turns_start started (at once after CROM_TICK_STOP) and gives how
 * it ended; `error` (may be NULL) gets why it failed. */
crom_status_t crom_turns_join(const crom_turns_t * turns, char ** error);
/** (1.14) A non-blocking socket that becomes readable each time a turn is handed over and when the
 * turns end: read it dry, then take turns with crom_turns_next and a timeout of 0 until
 * CROM_TICK_REST or CROM_TICK_STOP. Given once, to the caller, who closes it after
 * crom_turns_destroy (a ring on a closed socket is SIGPIPE where it is not ignored). */
crom_status_t crom_turns_watch(const crom_turns_t * turns, int * fd);
/** A stretch of the step of `id` in progress, between two readings of the monotonic clock: in
 * the trace of its cycle once it is answered (at most 64 per step). */
crom_status_t crom_turns_trace(
  const crom_turns_t * turns, uint64_t id, const char * name, uint64_t start_ns, uint64_t end_ns);
/** Ends the turns: what waits for an answer is refused (a step fails, a transition is refused),
 * and crom_turns_next gives CROM_TICK_STOP from then on. */
crom_status_t crom_turns_end(const crom_turns_t * turns);
/* ---- Waits off the caller's threads (1.14, D-168) ----
 * For a program that must never wait inside a call (Node): each wait runs in a thread of CROM
 * of its own, made when it starts, so none waits for another; a socket becomes readable when
 * one says something, and crom_wait_take gives it without waiting. Each wait has the deadline
 * it was given, or ends by its event (data, an answer) or when the process is asked to stop. */
typedef struct crom_waits_t crom_waits_t;
typedef enum crom_wait_kind_t
{
  CROM_WAIT_IN = 1,              /* crom_in_wait on a crom_in_t: `code` whether something came */
  CROM_WAIT_SERVER = 2,          /* crom_server_wait: `code` whether a request is pending */
  CROM_WAIT_CLIENT = 3,          /* crom_client_wait: `code` whether an answer arrived */
  CROM_WAIT_CLIENT_ASK = 4,      /* crom_client_ask, `data` the request: `data` the answer */
  CROM_WAIT_ACTION_CLIENT = 5,   /* crom_action_client_wait: `code` whether something happened */
  CROM_WAIT_ACTION_ASK = 6,      /* crom_action_client_ask, `data` the goal: news (`last` false,
                                  * `data` the feedback), then `code` the status, `data` the result */
  CROM_WAIT_RATE = 7,            /* crom_rate_sleep on a crom_rate_t (no timeout: its next tick) */
  CROM_WAIT_MODE_REQUEST = 8,    /* crom_mode_request_wait: `code` the phase, `how`, `now`, `why` */
  CROM_WAIT_ASKED = 9            /* crom_asked_wait: `code` the phase, `how`, `why` */
} crom_wait_kind_t;
/** Makes the waits of a program; `fd`, the socket rung when one of them says something, is the
 * caller's, closed after crom_waits_destroy. */
crom_status_t crom_waits_create(crom_waits_t ** waits, int * fd);
/** Starts a wait of `kind` on `handle` (of the type the kind says) with `timeout_ns`
 * (CROM_WAIT_FOREVER: until its event) and gives its `token` at once; `data` (`len` bytes,
 * copied) is the request of an ask. The handle is kept alive and not used otherwise until the
 * wait ended. */
crom_status_t crom_wait_start(
  const crom_waits_t * waits, int32_t kind, void * handle, int64_t timeout_ns, const uint8_t * data,
  size_t len, uint64_t * token);
/** What a wait said, oldest first, never waiting: `taken` false when nothing is left. `last`
 * false for news; its end otherwise: `status` of the wait, `code`, `how`, `data` (`len` bytes,
 * lent until the next take) and the texts `now`, `why`, `error` (the caller frees them with
 * crom_string_free). Every output but `taken` may be NULL. */
crom_status_t crom_wait_take(
  const crom_waits_t * waits, uint64_t * token, bool * last, int32_t * status, int32_t * code,
  int32_t * how, const uint8_t ** data, size_t * len, char ** now, char ** why, char ** error,
  bool * taken);
/** How many waits have not ended. */
crom_status_t crom_waits_running(const crom_waits_t * waits, size_t * running);
/** Destroys the waits once none is running. */
void crom_waits_destroy(crom_waits_t * waits);
/** Destroys turns once no crom_turns_next waits on them and the runs that use them ended. */
void crom_turns_destroy(crom_turns_t * turns);
/** Destroys an activity (one that ran, or never did). */
void crom_activity_destroy(crom_activity_t * activity);

/** (1.14, D-178) An event loop: a thread of a run for code that waits for events from outside
 * CROM (the executor of a ROS 2 client library), with no schedule and no life cycle. */
typedef struct crom_event_loop_t crom_event_loop_t;
/** The code of an event loop: waits for events until asked to stop; false if it failed. */
typedef bool (*crom_serve_fn)(void * user);
/** Asks an event loop to stop: may be called more than once, from another thread. */
typedef void (*crom_stop_fn)(void * user);
/** Makes an event loop of `component` (NULL: the component of the process) called `name`
 * (letters, digits and `_`), shown by `crom ps` as `serving` with `role`. The next run of the
 * component calls `serve(user)` in a thread of its own; when the run ends (after its
 * activities stopped), `stop(user)` is called, and again every 20 ms until `serve` returns.
 * `serve` returning ends the run, with an error if it returned false. Deactivating the
 * component does not stop it. `user` lives until that run ends. */
crom_status_t crom_event_loop_create(
  crom_component_t * component, const char * name, const char * role, crom_serve_fn serve, crom_stop_fn stop,
  void * user, crom_event_loop_t ** created);
/** Destroys an event loop: one a run did not take yet is never run. */
void crom_event_loop_destroy(crom_event_loop_t * event_loop);

/** From now on, what this thread looks up in the transforms of a component (crom_tf_*) is
 * what the cycle of `activity` took when it began: for a step of it made outside the threads
 * of CROM (crom_turns_next). NULL: what the cycles of this thread took (ABI 1.14). */
void crom_tf_view_of(const crom_activity_t * activity);

/** Runs activities and chains, each in a thread of its own, until one ends (the others end
 * with it: CROM_STOP_TOGETHER). This thread drives the life cycle of `component`: it
 * starts in `start_state` (0: active), and `transition` (NULL: they are simply made) is
 * called for each transition with no step of any of them in progress. SIGINT and SIGTERM
 * end the run. Reports: one per activity, then for each chain its whole and one per stage,
 * up to `report_count`. The activities and chains are used up; the first error of one is
 * returned. */
/** (`component` NULL: the component of the process.) With no activities and no chains (1.10,
 * D-161): every activity `component` keeps, which may be none (then the component stays
 * alive, answering its services, until the run is ended); a run of one activity runs it in
 * this thread. */
crom_status_t crom_run(
  crom_component_t * component, int32_t start_state, crom_transition_fn transition, void * user,
  crom_activity_t * const * activities, size_t activity_count, crom_chain_t * const * chains,
  size_t chain_count, crom_run_report_t * reports, size_t report_count);

/** (1.10, D-161) Runs several components: every activity each keeps, then the activities and
 * chains given, each in a thread of its own (or the one whose schedule says
 * CROM_RUN_IN_CALLING_THREAD in this thread), until one ends. This thread drives the life
 * cycle of each component, from the state and with the code it was given
 * (`crom_component_start_in`, `crom_component_on_transition`); a follower is driven with its
 * leader, which must be in the run. A component finalized ends the run. Reports as
 * `crom_run`. Each component is locked only while the run is made ready and when it ends. */
crom_status_t crom_run_components(
  crom_component_t * const * components, size_t component_count, crom_activity_t * const * activities,
  size_t activity_count, crom_chain_t * const * chains, size_t chain_count, crom_run_report_t * reports,
  size_t report_count);
/** (1.10, D-161) The state a run of components starts it in: a CROM_STATE_ value, 0 active. */
crom_status_t crom_component_start_in(crom_component_t * component, int32_t state);
/** (1.10, D-161) Its code for the transitions in a run of components, called with `user` in
 * the thread that drives the run with no step of its activities in progress: whether it
 * accepts each. NULL: they are simply made. */
crom_status_t crom_component_on_transition(crom_component_t * component, crom_transition_fn transition, void * user);
/** (1.10, D-161) A trigger of the component between its activities and the steps of chains of
 * it, each in its own thread: named in `raises` and `on` of their stages; a run refuses one
 * run on and raised by nobody, or raised and run on by nobody. Destroyed with
 * crom_trigger_destroy after the runs that use it. */
crom_status_t crom_component_trigger(crom_component_t * component, const char * name, crom_trigger_t ** trigger);
/** (1.10, D-161) A guarded state of the component: a run of components shares it among its
 * activities and the chains with a step of it, with no list of users. Destroyed with
 * crom_guarded_destroy. */
crom_status_t crom_component_guarded(crom_component_t * component, const char * name, crom_guarded_t ** guarded);
/** (1.14, D-167) This component uses `guarded` too, made by another component or by nobody: a
 * run shares it among the activities and the chains with a step of every component of the
 * run that uses it, so a state of several components is declared in full. */
crom_status_t crom_component_uses_guarded(crom_component_t * component, const crom_guarded_t * guarded);

/** In a step: makes this the last cycle of the run. */
crom_status_t crom_step_stop(crom_step_t * step);
/** In a step: records a stretch of it in the trace, between two crom_monotonic_ns(). */
crom_status_t crom_step_trace(crom_step_t * step, const char * name, uint64_t start_ns, uint64_t end_ns);

/** The room in bytes of `name`, a shared value or a mailbox of `ros_type`: `given` when it is
 * not 0, otherwise the largest message of the installed type. A type without one (a string or
 * a sequence without a bound) is CROM_ERR_ARGUMENT, and crom_last_error() says to give it. */
crom_status_t crom_type_room(const char * name, const char * ros_type, size_t given, size_t * room);

/** The latest value of something between activities: one writer, up to 16 readers, nobody
 * waits. Messages of `capacity` bytes at most (more is CROM_ERR_TOO_LARGE). Its 18 buffers
 * take 1 GiB at most: a larger `capacity`, or memory the system refuses, is CROM_ERR_ARGUMENT. */
crom_status_t crom_shared_create(const char * name, size_t capacity, crom_shared_t ** shared);
/** Its writer: there is one. */
crom_status_t crom_shared_writer(crom_shared_t * shared, crom_shared_writer_t ** writer);
/** One more reader (at most 16). */
crom_status_t crom_shared_reader(crom_shared_t * shared, crom_shared_reader_t ** reader);
/** Makes the message the latest; its number in `seq` (may be NULL). Never waits. */
crom_status_t crom_shared_publish(crom_shared_writer_t * writer, const uint8_t * data, size_t len, uint64_t * seq);
/** The latest message (`*available` false before the first), the one of the start of the
 * cycle inside a step. Valid until the next call on this reader. */
crom_status_t crom_shared_get(
  crom_shared_reader_t * reader, const uint8_t ** data, size_t * len, uint64_t * seq, bool * available);
/** A shared state made with `capacity` 0 keeps no bytes: the program keeps the values, of any
 * type, one per buffer (18 at most: 2 and one per reader), and these say which (ABI 1.2).
 * The writer fills the buffer `*idx` (the same one until it commits; no reader looks at it)
 * and makes it the latest with crom_shared_commit. A reader is told the buffer of the latest
 * value (`*available` false before the first), the one of the start of the cycle inside a
 * step; it stays pinned, the writer away from it, until the next call on this reader or its
 * destruction. Nobody waits. On a shared state of bytes they are CROM_ERR_ARGUMENT. */
crom_status_t crom_shared_begin(crom_shared_writer_t * writer, uint32_t * idx);
/** Makes the buffer of `crom_shared_begin` the latest; its number in `seq` (may be NULL). */
crom_status_t crom_shared_commit(crom_shared_writer_t * writer, uint64_t * seq);
/** The buffer of the latest value of a shared state whose values the program keeps, and
 * its number: `*available` false before the first. It stays pinned until the next call
 * on this reader. Inside a step it is the one there was when the cycle began. */
crom_status_t crom_shared_pin(crom_shared_reader_t * reader, uint32_t * idx, uint64_t * seq, bool * available);
/** Releases the shared state handle. */
void crom_shared_destroy(crom_shared_t * shared);
/** Releases the writer of a shared state. */
void crom_shared_writer_destroy(crom_shared_writer_t * writer);
/** Releases the reader of a shared state and its pinned buffer. */
void crom_shared_reader_destroy(crom_shared_reader_t * reader);

/** Notices between activities: any sends, the one that holds the receiver takes them in
 * order, each once; sending never waits (`*sent` false when full). One sender may be used
 * from several threads at once. Its `capacity` cells of `size` bytes take 1 GiB at most, and
 * are 65535 at most: more, or memory the system refuses, is CROM_ERR_ARGUMENT. */
crom_status_t crom_mailbox_create(const char * name, size_t capacity, size_t size, crom_mailbox_t ** mailbox);
/** A sender: as many as wanted. */
crom_status_t crom_mailbox_sender(crom_mailbox_t * mailbox, crom_mailbox_sender_t ** sender);
/** Its receiver: there is one. */
crom_status_t crom_mailbox_receiver(crom_mailbox_t * mailbox, crom_mailbox_receiver_t ** receiver);
/** Puts `len` bytes at `data` in the mailbox: `*sent` false if it is full. Never waits.
 * One sender may be used from several threads at once. */
crom_status_t crom_mailbox_send(crom_mailbox_sender_t * sender, const uint8_t * data, size_t len, bool * sent);
/** The next message (`*available` false when none). Valid until the next call. */
crom_status_t crom_mailbox_take(
  crom_mailbox_receiver_t * receiver, const uint8_t ** data, size_t * len, bool * available);
/** A mailbox made with `size` 0 keeps no bytes: the program keeps the messages, of any type,
 * one per cell (`capacity` of them), and these say which (ABI 1.2). A sender claims a cell
 * (`*claimed` false when full), puts its message there and commits `*pos`, which it must: the
 * receiver waits for it. The receiver is told the cell of the next message (`*available`
 * false when none; the same until released), takes it out and releases it (`*taken`, may be
 * NULL, false if there was none). On a mailbox of bytes they are CROM_ERR_ARGUMENT. */
crom_status_t crom_mailbox_claim(crom_mailbox_sender_t * sender, uint64_t * pos, uint32_t * cell, bool * claimed);
/** Sends the message put in the cell claimed for `pos`. */
crom_status_t crom_mailbox_commit(crom_mailbox_sender_t * sender, uint64_t pos);
/** The cell of the next message of a mailbox whose messages the program keeps: `*available`
 * false when there is none. The same until `crom_mailbox_release`. */
crom_status_t crom_mailbox_peek(crom_mailbox_receiver_t * receiver, uint32_t * cell, bool * available);
/** Takes the message of `crom_mailbox_peek`: its cell is free again. `*taken` (may be NULL)
 * false if there was none. */
crom_status_t crom_mailbox_release(crom_mailbox_receiver_t * receiver, bool * taken);
/** Releases the mailbox handle. */
void crom_mailbox_destroy(crom_mailbox_t * mailbox);
/** Releases a mailbox sender. */
void crom_mailbox_sender_destroy(crom_mailbox_sender_t * sender);
/** Releases the mailbox receiver. */
void crom_mailbox_receiver_destroy(crom_mailbox_receiver_t * receiver);

/** Large state shared by activities (D-98): the lock with priority inheritance, who may use
 * it and its measures; the state itself is the caller's, reached inside `body`. Any thread
 * and any activity may use it, at any time, until `crom_guarded_share` gives the activities
 * and chains that do, before they run; while they run, only them (said again only while none
 * of them runs). Before and after, any thread. `crom_guarded_with` calls `body(user)` holding it: CROM_ERR_ACTIVITY,
 * and `body` is not called, from an activity not declared, from another thread while they
 * run, or inside another `crom_guarded_with`. `body` must return: C++ catches inside. Code
 * of `body` that did not finish calls `crom_guarded_poison` before it returns (1.14, D-168):
 * from then on every use is CROM_ERR_POISONED until `crom_guarded_recover` calls its `body`
 * with the state as it was left, to check it or build it again. */
typedef struct crom_guarded_stats_t
{
  /** Its size in bytes (Aud-23): set by its CROM_..._INIT where the caller gives it; where
   * the library gives it, what it wrote of it. */
  size_t size;
  uint64_t uses;       /**< times it was used */
  uint64_t waits;      /**< how many of them found it held by another and waited */
  int64_t max_wait_ns; /**< the longest wait */
  int64_t max_hold_ns; /**< the longest it was held */
  uint64_t hold_overruns; /**< holds longer than its declared most (1.1) */
} crom_guarded_stats_t;
/** A guarded state called `name` (letters, digits and `_`), shared by nobody yet: any
 * thread may use it until `crom_guarded_share` says who. */
crom_status_t crom_guarded_create(const char * name, crom_guarded_t ** guarded);
/** The activities and chains that use it, before they run: from then on, while they run,
 * only them. Said again only while none of those it had runs. */
crom_status_t crom_guarded_share(
  const crom_guarded_t * guarded, crom_activity_t * const * activities, size_t activity_count,
  crom_chain_t * const * chains, size_t chain_count);
/** Calls `body(user)` holding the state: see `crom::Guarded::with`. `CROM_ERR_ACTIVITY`,
 * and `body` is not called, from an activity not declared, from another thread while they
 * run, or inside another `crom_guarded_with`. */
crom_status_t crom_guarded_with(const crom_guarded_t * guarded, void (*body)(void * user), void * user);
/** From inside `body` of `crom_guarded_with`, for code that did not finish (an exception
 * caught by the binding): the state is poisoned, `CROM_ERR_POISONED` for whoever uses it
 * until `crom_guarded_recover` (1.14, D-168). `CROM_ERR_ACTIVITY` from outside its `body`. */
crom_status_t crom_guarded_poison(const crom_guarded_t * guarded);
/** Calls `body(user)` holding the state, as it was left, to check it or build it again, and
 * then it is reached as before: see `crom::Guarded::recover` (1.14, D-168). */
crom_status_t crom_guarded_recover(const crom_guarded_t * guarded, void (*body)(void * user), void * user);
/** Copies measurements of lock use and contention to `stats`. */
crom_status_t crom_guarded_stats(const crom_guarded_t * guarded, crom_guarded_stats_t * stats);
/** The most any `crom_guarded_with` holds it (1.1, D-139), `most_ns` > 0, before its users
 * run: what `crom check` counts as blocking; a longer hold is counted (`hold_overruns`) and
 * said by the cycle of the step. */
crom_status_t crom_guarded_set_max_hold(const crom_guarded_t * guarded, int64_t most_ns);
/** The most `holder` holds it (1.14, D-139), `most_ns` >= 0 (0: it never holds it), over
 * `crom_guarded_set_max_hold` for that holder, before its users run: an activity
 * (`/component:activity`), a chain by its name, or a component (`/component`) for its own
 * thread (its cycle, or the one that makes its transitions). `CROM_ERR_ARGUMENT` for a holder
 * that is not one of its users, when they are known. */
crom_status_t crom_guarded_set_max_hold_of(const crom_guarded_t * guarded, const char * holder, int64_t most_ns);
/** Releases the guarded state handle. */
void crom_guarded_destroy(crom_guarded_t * guarded);

/* ---- Messages for people ----
 *
 * On the standard error of the program, in the format of ROS 2, and on /rosout. */

/** Severity of a CROM log message. */
typedef enum crom_log_level_t
{
  /** Diagnostic details for development. */
  CROM_LOG_DEBUG = 10,
  /** Information about normal operation. */
  CROM_LOG_INFO = 20,
  /** A condition that warrants attention. */
  CROM_LOG_WARN = 30,
  /** An operation failed. */
  CROM_LOG_ERROR = 40,
  /** A failure with the highest log severity. */
  CROM_LOG_FATAL = 50
} crom_log_level_t;

/** A message of the component. Logging does not fail for lack of /rosout: the console
 * still gets it, nor for what the text says: what is not UTF-8 shows as U+FFFD. In a step,
 * also a real-time one, it never waits, allocates nothing and makes no system call: the line
 * goes into the queue of the console, which a thread of CROM writes (D-186). In a step, say
 * things with it, never with printf or fprintf(stderr, ...), which wait for the console.
 * A null `component` says it as the component of the process (1.14, D-124): for the steps of
 * its activities, on the console, in the black box and on /rosout, as the node named after the
 * program (D-189). */
crom_status_t crom_log(crom_component_t * component, int32_t level, const char * message);

/** The same with a text of `length` bytes (it may be NULL when `length` is 0). The one rule
 * for every language: a NUL inside shows as a space, it does not cut the text short. */
crom_status_t crom_log_n(
  crom_component_t * component, int32_t level, const char * message, size_t length);

/** Leaves out the messages less serious than `level` (by default, CROM_LOG_INFO, or what
 * CROM_LOG_LEVEL says). A null `component`: those of the process. */
crom_status_t crom_log_set_level(crom_component_t * component, int32_t level);

/** Makes `cycle` keep time for `stage`, a cycle that starts with crom_cycle_begin_within()
 * it: a sequence of components. `cycle` then goes by the clock of the domain of the stage,
 * and answers for it to a source of time that runs the cycles in lockstep. To be called
 * for every stage before the first crom_cycle_begin() of `cycle`. */
crom_status_t crom_cycle_lead(crom_cycle_t * cycle, const crom_cycle_t * stage);

/* ---- Time ----
 *
 * The time of the application is the clock of the domain. Usually it is the clock of the
 * system; in simulation, or while a recording is played back with its clock, it is what
 * the simulator or the recording say, for every component at once. The stamps of what is
 * published, the instants of the cycles (tick.now_ns), the freshness of the inputs and
 * the transforms go by it. How long a step takes is measured with crom_monotonic_ns(). */

/** What time it is, nanoseconds since the Unix epoch, by the clock of the domain. Inside
 * a step, tick.now_ns is the one to use: it is the same for the whole step.
 * A null `component` selects the process component. */
crom_status_t crom_now_ns(crom_component_t * component, int64_t * now_ns);

/** Instants and spans of time, in nanoseconds (D-92): the rules every language uses.
 * Arithmetic saturates instead of overflowing; seconds and factors round to the nearest
 * nanosecond (NaN is CROM_ERR_ARGUMENT); messages (builtin_interfaces/Time and Duration)
 * have seconds and the nanoseconds within the second, never negative, the nearest that fits
 * beyond 32 bits of seconds. */
int64_t crom_ns_add(int64_t a, int64_t b);
/** `a - b` nanoseconds, saturated. */
int64_t crom_ns_sub(int64_t a, int64_t b);
/** `ns` times `factor`, rounded to the nanosecond and saturated; a NaN factor is an error. */
crom_status_t crom_ns_scale(int64_t ns, double factor, int64_t * scaled);
/** Seconds as nanoseconds, rounded and saturated; NaN is an error. */
crom_status_t crom_ns_from_seconds(double seconds, int64_t * ns);
/** Nanoseconds as `builtin_interfaces/Time` and `Duration` have them: seconds and the
 * nanoseconds within the second, never negative; the nearest that fits beyond 32 bits. */
crom_status_t crom_ns_to_msg(int64_t ns, int32_t * sec, uint32_t * nanosec);
/** The nanoseconds of what `builtin_interfaces/Time` or `Duration` say. */
int64_t crom_ns_from_msg(int32_t sec, uint32_t nanosec);

/** Converts a signed duration to milliseconds.
 * @param ns Duration in nanoseconds.
 * @return Signed milliseconds, including the fractional part. */
static inline double crom_ns_to_milliseconds(int64_t ns)
{
  return (double)ns / 1e6;
}

/* ---- Transforms between frames: TF ----
 *
 * The TF of ROS 2, on /tf and /tf_static. A component that asks keeps its own picture of
 * the frames; the cycles of the component take in what arrived when each cycle begins,
 * and the picture holds still during the step.
 *
 *   crom_tf_t * tf;
 *   crom_tf_create(component, &tf);
 *   ...
 *   crom_stamped_transform_t found;                       // in the step
 *   if (crom_tf_at(tf, "map", "laser", tick.now_ns, &found) == CROM_OK) { ... }
 *
 * A lookup never waits: the transform is there, or the status is CROM_ERR_TRANSFORM and
 * crom_last_error() says why. An instant of 0 asks for the latest, as in tf2. Between two
 * transforms the answer is interpolated. A little ahead of the latest one (50 ms, or 1.5
 * times the usual interval between the transforms of the slowest frame on the way if that
 * is further) it is where the frames would be by going on at the speed they had, and
 * `extrapolated` says so.
 *
 * Several cycles of a component (its activities) may share a buffer: each takes in what
 * arrived when it begins, and until it ends sees what was known then, whatever the others
 * take in meanwhile. */

/** A rigid transform: a rotation, then a translation. */
typedef struct crom_transform_t
{
  /** x, y, z. */
  double translation[3];
  /** A unit quaternion: x, y, z, w. */
  double rotation[4];
} crom_transform_t;

/** A transform between two frames at an instant. */
typedef struct crom_stamped_transform_t
{
  /** What takes data in the source frame to the target frame. */
  crom_transform_t transform;
  /** The instant it holds at, nanoseconds since the Unix epoch; 0 between frames that
   * never move with respect to each other. */
  int64_t stamp_ns;
  /** Whether it is a guess ahead of the latest transform known. */
  bool extrapolated;
} crom_stamped_transform_t;

/** A component-local store of transforms between frames. */
typedef struct crom_tf_t crom_tf_t;
/** A handle that publishes dynamic and static transforms. */
typedef struct crom_tf_broadcaster_t crom_tf_broadcaster_t;

/** The transforms between frames, read from /tf and /tf_static. On failure `*tf` is null. */
crom_status_t crom_tf_create(crom_component_t * component, crom_tf_t ** tf);

/** Like crom_tf_create(), for the cycles of the component with that name
 * (crom_cycle_create_named()): they keep this buffer up to date, and it holds still
 * during their steps. */
crom_status_t crom_tf_create_for(crom_component_t * component, const char * cycle, crom_tf_t ** tf);
/** Null is accepted. */
void crom_tf_destroy(crom_tf_t * tf);

/** Takes in the transforms that arrived. The cycles of the component do it when each
 * begins: this is for a program without cycles. */
crom_status_t crom_tf_update(crom_tf_t * tf);

/** What takes data in `source` to `target` at an instant (nanoseconds since the Unix epoch). */
crom_status_t crom_tf_at(
  crom_tf_t * tf, const char * target, const char * source, int64_t when_ns,
  crom_stamped_transform_t * found);
/** The latest transform there is between two frames. */
crom_status_t crom_tf_latest(
  crom_tf_t * tf, const char * target, const char * source, crom_stamped_transform_t * found);
/** `source` at one instant to `target` at another, through a frame that does not move
 * meanwhile: where something seen then is now. */
crom_status_t crom_tf_at_through(
  crom_tf_t * tf, const char * target, int64_t target_ns, const char * source,
  int64_t source_ns, const char * fixed, crom_stamped_transform_t * found);

/** Tells this buffer, and nobody else, where `child` is with respect to `parent` at an
 *  instant (`fixed`: at every instant). `taken` says whether it was kept: a transform that
 *  makes no sense, or older than what is kept, is not. */
crom_status_t crom_tf_set(
  crom_tf_t * tf, const char * parent, const char * child, int64_t stamp_ns,
  const crom_transform_t * transform, bool fixed, bool * taken);

/** How far ahead of the latest transform a lookup is still answered at least (50 ms); further
 * when the frames are told more slowly (1.5 usual intervals). 0 turns it off: a lookup
 * ahead of what is known is then an error, as in tf2. */
crom_status_t crom_tf_set_future_extrapolation(crom_tf_t * tf, int64_t ahead_ns);
/** The stretch of the past the speed of the frames is measured over (50 ms). */
crom_status_t crom_tf_set_extrapolation_window(crom_tf_t * tf, int64_t window_ns);
/** How long transforms are kept (10 s). */
crom_status_t crom_tf_set_cache(crom_tf_t * tf, int64_t cache_ns);

/** What tells where frames are. On failure `*broadcaster` is null. */
crom_status_t crom_tf_broadcaster_create(
  crom_component_t * component, crom_tf_broadcaster_t ** broadcaster);
/** The same, its outputs taking `options` (NULL: the defaults): capacity, fixed, readers, local,
 * integrity, valid_for; depth and durability are those of TF. Fixed, a real-time reader of /tf
 * reads it wait-free (ABI 1.14, D-177). */
crom_status_t crom_tf_broadcaster_create_with(
  crom_component_t * component, const crom_options_t * options,
  crom_tf_broadcaster_t ** broadcaster);
/** Null is accepted. */
void crom_tf_broadcaster_destroy(crom_tf_broadcaster_t * broadcaster);

/** Tells where `child` is with respect to `parent` at an instant. */
crom_status_t crom_tf_send(
  crom_tf_broadcaster_t * broadcaster, const char * parent, const char * child,
  int64_t stamp_ns, const crom_transform_t * transform);
/** Tells it for good: a transform that holds at every instant, and that whoever arrives
 * later still gets. */
crom_status_t crom_tf_send_static(
  crom_tf_broadcaster_t * broadcaster, const char * parent, const char * child,
  const crom_transform_t * transform);

/** `b` and then `a`: with `a` from frame B to frame A and `b` from C to B, from C to A. */
crom_status_t crom_transform_then(
  const crom_transform_t * a, const crom_transform_t * b, crom_transform_t * out);
/** The transform that undoes `transform`. */
crom_status_t crom_transform_inverse(const crom_transform_t * transform, crom_transform_t * out);
/** Where a point is after the transform: `point` (x, y, z) is read and written. */
crom_status_t crom_transform_apply(const crom_transform_t * transform, double * point);
/** A transform in the plane: a place and a heading, in radians. */
crom_status_t crom_transform_from_xy_yaw(double x, double y, double yaw, crom_transform_t * out);
/** The heading of a transform: its rotation about z, in radians. */
double crom_transform_yaw(const crom_transform_t * transform);

/** Values of geometry_msgs moved to the frame a transform goes to, as tf2's doTransform does
 * (ABI 1.14). A point is crom_transform_apply(); a pose or a transform, crom_transform_then()
 * (with the pose as a crom_transform_t). By value: nothing can fail. */
typedef struct crom_vector3_t
{
  /** Component on the x axis. */
  double x;
  /** Component on the y axis. */
  double y;
  /** Component on the z axis. */
  double z;
} crom_vector3_t;

/** A quaternion stored with its vector part first. */
typedef struct crom_quaternion_t
{
  /** X component of the vector part. */
  double x;
  /** Y component of the vector part. */
  double y;
  /** Z component of the vector part. */
  double z;
  /** Scalar part of the quaternion. */
  double w;
} crom_quaternion_t;

/** A force and a torque expressed in the same frame. */
typedef struct crom_wrench_t
{
  /** The force. */
  crom_vector3_t force;
  /** The torque. */
  crom_vector3_t torque;
} crom_wrench_t;

/** 6x6, row major: x, y, z, then the rotations about them. */
typedef struct crom_covariance_t
{
  /** The 36 covariance entries, in row-major order. */
  double values[36];
} crom_covariance_t;

/** A pose (position and orientation, as a transform) and its covariance. */
typedef struct crom_pose_with_covariance_t
{
  /** Position and orientation of the pose. */
  crom_transform_t pose;
  /** Covariance of the pose in its frame. */
  crom_covariance_t covariance;
} crom_pose_with_covariance_t;

/** A vector (a direction, a velocity, a force): turned, not moved. */
crom_vector3_t crom_transform_rotate(crom_transform_t transform, crom_vector3_t vector);
/** An orientation: the rotation of the transform after it (the product of the quaternions). */
crom_quaternion_t crom_transform_quaternion(crom_transform_t transform, crom_quaternion_t orientation);
/** A force and a torque: both turned. */
crom_wrench_t crom_transform_wrench(crom_transform_t transform, crom_wrench_t wrench);
/** A covariance of a pose: R C R' on each 3x3 block. */
crom_covariance_t crom_transform_covariance(crom_transform_t transform, crom_covariance_t covariance);
/** A pose and its covariance. */
crom_pose_with_covariance_t crom_transform_pose_with_covariance(
  crom_transform_t transform, crom_pose_with_covariance_t value);

/** How fast a frame moves (ABI 1.14). */
typedef struct crom_velocity_t
{
  /** Linear velocity, m/s, and angular velocity, rad/s. */
  crom_vector3_t linear;
  /** Angular velocity, rad/s. */
  crom_vector3_t angular;
  /** The middle of the stretch it was measured over. */
  int64_t stamp_ns;
} crom_velocity_t;

/** How fast `tracking` moves with respect to `observation` at `time_ns` (0: the latest),
 * measured over `averaging_ns` (> 0), as tf2's lookupVelocity: the velocity of the point
 * `point` of `point_frame` (NULL: the origin of `tracking`, with point 0) that moves with
 * `tracking`, and its angular velocity, in `reference` (NULL: `observation`) (ABI 1.14). */
crom_status_t crom_tf_velocity(
  crom_tf_t * tf, const char * tracking, const char * observation, const char * reference,
  crom_vector3_t point, const char * point_frame, int64_t time_ns, int64_t averaging_ns,
  crom_velocity_t * found);

/* ---- Execution traces ----
 *
 * The steps of every cycle are traced without asking: `crom trace` shows them. A step
 * can add stretches of its own, with a name:
 *
 *   uint64_t start = crom_monotonic_ns();
 *   ... plan ...
 *   crom_cycle_trace(cycle, "plan", start, crom_monotonic_ns());
 */

/** The clock of the traces: monotonic, in nanoseconds, the same for every process. */
uint64_t crom_monotonic_ns(void);

/** Records a stretch between two readings of crom_monotonic_ns() in the trace of the
 * component of `cycle`. Names longer than 63 bytes are cut; a trace holds 256 names. */
crom_status_t crom_cycle_trace(
  crom_cycle_t * cycle, const char * name, uint64_t start_ns, uint64_t end_ns);

/** A drift-free rate: crom_rate_sleep() waits until the next tick, not "what is left"; if
 * ticks already passed it does not sleep, counts them as missed and goes on from now. */
typedef struct crom_rate_t crom_rate_t;
/** Creates a rate from a frequency. The first tick is one period from now.
 * @param[in] hz Positive, finite number of cycles per second.
 * @param[out] rate Receives the owned handle on success. Release it with crom_rate_destroy().
 * @return `CROM_OK` on success, or a status describing the failure. */
crom_status_t crom_rate_create_hz(double hz, crom_rate_t ** rate);
/** Creates a rate from its tick interval.
 * @param[in] period_ns Positive interval between ticks, in nanoseconds.
 * @param[out] rate Receives the owned handle on success. Release it with crom_rate_destroy().
 * @return `CROM_OK` on success, or a status describing the failure. */
crom_status_t crom_rate_create(int64_t period_ns, crom_rate_t ** rate);
/** Waits for the next tick or shutdown. When behind schedule, counts the missed ticks
 * and sets the next tick one period from now.
 * @param[in,out] rate The live rate handle whose schedule and counters are updated.
 * @return `CROM_OK` when the wait ends, or `CROM_ERR_ARGUMENT` for a null handle. */
crom_status_t crom_rate_sleep(crom_rate_t * rate);
/** Returns the total missed ticks since creation, initially zero.
 * @param[in] rate The live rate handle. A null handle returns zero. */
uint64_t crom_rate_missed(const crom_rate_t * rate);
/** Returns the interval between ticks in nanoseconds.
 * @param[in] rate The live rate handle. A null handle returns zero. */
int64_t crom_rate_period_ns(const crom_rate_t * rate);
/** Releases the rate handle.
 * @param[in] rate The owned handle to destroy, or NULL for a no-op. */
void crom_rate_destroy(crom_rate_t * rate);

/** Lets something through at most once per period (a message that a loop would otherwise
 * repeat in every cycle), by the monotonic clock; from any thread, without reserving
 * memory. The first one goes through. */
typedef struct crom_throttle_t crom_throttle_t;
/** A throttle of period `period_ns`. */
crom_status_t crom_throttle_create(int64_t period_ns, crom_throttle_t ** throttle);
/** Whether this one goes through; false for a null throttle. */
bool crom_throttle_allow(const crom_throttle_t * throttle);
/** Destroys a throttle; null is nothing. */
void crom_throttle_destroy(crom_throttle_t * throttle);

/** Starting and stopping a program, as in ROS 2 (D-129):
 *
 *   crom_init(argc, argv);
 *   while (crom_ok()) { ... }
 *
 * crom_init takes SIGINT and SIGTERM: the first asks for an orderly stop, a second ends the
 * process at once. `argv` (`argc` texts; NULL: those of the process) is the command line of
 * the components made without one. Optional, and may be called again: crom_ok() takes the
 * signals on its first call. Every wait of the library wakes when a stop is asked. */
crom_status_t crom_init(int argc, const char * const * argv);
/** Whether to go on: no stop was asked. One atomic load. */
bool crom_ok(void);
/** Asks the program to stop, saying why (NULL: nothing said): every cycle of the process
 * ends and crom_ok() turns false. The first cause is kept. */
crom_status_t crom_shutdown(const char * reason);

#define CROM_WHY_NONE 0      /**< no stop asked */
#define CROM_WHY_SIGNAL 1    /**< a signal: `signal` is its number (2 SIGINT, 15 SIGTERM) */
#define CROM_WHY_REQUESTED 2 /**< crom_shutdown(): `text` is what it said */
/** What stopped the program, the first cause. `text` (NULL with CROM_WHY_NONE) says it; free
 * it with crom_string_free(). */
crom_status_t crom_why(int32_t * kind, int32_t * signal, char ** text);
/** Forgets a stop and its cause: for tests, and a program that handled it and goes on. */
void crom_shutdown_clear(void);

/* ---- For tests (1.13, D-163) ----
 * A domain of its own, as the core's tests make them: its directory, made private (`dir`,
 * to free with crom_string_free; the caller removes the directory), and its number. And a
 * daemon of pretend: it holds the lock of the daemon of a domain, as cromd does, so that
 * what needs a daemon finds one, without doing anything a daemon does. */
/** A test handle that holds the domain daemon lock. */
typedef struct crom_fake_daemon_t crom_fake_daemon_t;
/** A domain of its own for a test (1.13, D-163), as the core's tests make them: its directory
 * (made private; `dir` gets it, to free with crom_string_free, and the caller removes it)
 * and its number (`id`). */
crom_status_t crom_testing_domain_create(char ** dir, uint32_t * id);
/** Holds the lock of the daemon of the domain at `dir` (number `id`), as cromd does, so that
 * what needs a daemon finds one, without doing anything a daemon does (1.13, D-163). */
crom_status_t crom_testing_fake_daemon_create(const char * dir, uint32_t id, crom_fake_daemon_t ** daemon);
void crom_testing_fake_daemon_destroy(crom_fake_daemon_t * daemon);

#ifdef __cplusplus
}
#endif

#endif  /**< CROM__CROM_H_ */

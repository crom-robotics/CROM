// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Components, their topics and their cycles (D-120). A cycle is run by a thread of the core
// through a bridge (crom_bridge_*): no thread of CROM ever calls JavaScript. The step runs
// in the thread of Node; waiting for the next turn is done away from it, in the pool of
// libuv, so the event loop goes on meanwhile.

import {
  CromError,
  Status,
  Codec,
  type Draft,
  type FeedbackOf,
  type GoalOf,
  type Message,
  type MessageOf,
  type RequestOf,
  type ResponseOf,
  type ResultOf,
} from '@crom/types';
import { check, copied, decodeList, durationNs, koffi, lib, sized, stateWord, text, toldError, transitionWord, WAIT, waitNs, waitOff, Watched } from './lib.ts';
import { message } from './messages.ts';
import { Client, SERVICE_LAYOUT, Server, waitNanos } from './service.ts';
import { ACTION_LAYOUT, ActionClient, ActionServer, GoalsServer, type ActionCodecs, type ServeActionOptions } from './action.ts';
import {
  freezeParameters,
  Param,
  PARAM_LAYOUT,
  paramNames,
  paramValues,
  type ParamOptions,
  type ParamValue,
} from './param.ts';
import { Tf, TfBroadcaster, TF_LAYOUT, forgetWhy, stepOf } from './tf.ts';
import { REMOTE_LAYOUT } from './remote.ts';
import { takeSignals } from './lifetime.ts';
import { Modes, MODES_LAYOUT } from './modes.ts';
import {
  Manager,
  observe,
  OBSERVE_LAYOUT,
  systemViewOf,
  SystemWatch,
  TopicWatch,
  type ComponentView,
  type SystemAnswers,
} from './observe.ts';

const Schedule = koffi.struct('crom_schedule_t', {
  size: 'size_t',
  period_ns: 'int64_t',
  deadline_ns: 'int64_t',
  max_cycles: 'uint64_t',
  handle_signals: 'bool',
  pin_cpu: 'bool',
  realtime: 'int32_t',
  cpu: 'uint32_t',
  start_state: 'int32_t',
  managed: 'bool',
  on_miss: 'int32_t',
  miss_after: 'uint32_t',
  miss_within: 'uint32_t',
  on_stale: 'int32_t',
  stale_after: 'uint32_t',
  budget_ns: 'int64_t',
  stuck_after_ns: 'int64_t',
  on_stuck: 'int32_t',
  on_daemon_lost: 'int32_t',
  daemon_lost_after_ns: 'int64_t',
  on_alloc: 'int32_t',
  lifecycle_services: 'int32_t',
  run_flags: 'uint32_t',
  at_most_ns: 'int64_t',
  // Its real-time priority (1.14, D-179): Node is never real time, so always 0 here.
  priority: 'int32_t',
  // Where its cycles fall in their period, after the origin of the run (1.14, D-179).
  offset_ns: 'int64_t',
});
const Tick = koffi.struct('crom_tick_t', {
  size: 'size_t',
  kind: 'int32_t',
  stop: 'int32_t',
  cycle: 'uint64_t',
  now_ns: 'int64_t',
  late_ns: 'int64_t',
  time_reset: 'int32_t',
  mode_changed: 'int32_t',
  deadline_misses: 'uint64_t',
  skipped: 'uint64_t',
});
const Report = koffi.struct('crom_run_report_t', {
  size: 'size_t',
  stop: 'int32_t',
  steps: 'uint64_t',
  held: 'uint64_t',
  deadline_misses: 'uint64_t',
  skipped: 'uint64_t',
  max_step_ns: 'int64_t',
  max_late_ns: 'int64_t',
  realtime_priority: 'int32_t',
  budget_overruns: 'uint64_t',
  allocations: 'uint64_t',
  // What ran, NUL-terminated (1.14, D-179).
  name: koffi.array('char', 256, 'String'),
  // Cycles given to the life cycle (1.14, D-182).
  withheld: 'uint64_t',
});
const SampleInfo = koffi.struct('crom_sample_info_t', {
  size: 'size_t',
  seq: 'uint64_t',
  stamp_ns: 'int64_t',
  writer: 'uint64_t',
  // What the input was bound to when it gave it (1.14, D-166).
  generation: 'uint64_t',
  // Messages of the same writer lost just before it (1.14, D-171).
  lost: 'uint64_t',
});
const COptions = koffi.struct('crom_options_t', {
  size: 'size_t',
  capacity: 'size_t',
  max_readers: 'uint32_t',
  depth: 'uint32_t',
  reliable: 'bool',
  transient_local: 'bool',
  local: 'bool',
  history: 'uint32_t',
  wait_free_readers: 'uint32_t',
  fixed: 'bool',
  integrity: 'bool',
  valid_for_ns: 'uint64_t',
  // For an input of a real-time cycle: reads only writers that help it (1.14, D-177).
  wait_free: 'bool',
});

const Port = koffi.struct('crom_port_t', { kind: 'int32_t', handle: 'void *' });
// What an activity is given when its run starts: its ports and shared triggers (D-161).
const Stage = koffi.struct('crom_stage_t', {
  size: 'size_t',
  component: 'void *',
  cycle: 'const char *',
  period_ns: 'int64_t',
  deadline_ns: 'int64_t',
  start_state: 'int32_t',
  ports: 'void *',
  port_count: 'size_t',
  step: 'void *',
  transition: 'void *',
  user: 'void *',
  raises: 'void *',
  raises_count: 'size_t',
  on: 'void *',
  on_count: 'size_t',
  at_most_every_ns: 'int64_t',
  rate: 'void *',
  at_most_rate: 'void *',
  on_new_data: 'bool',
});

/** The layout of each struct this package hands to the library: checked against the header. */
export const LAYOUT: Record<string, unknown> = {
  crom_schedule_t: Schedule,
  crom_tick_t: Tick,
  crom_run_report_t: Report,
  crom_port_t: Port,
  crom_stage_t: Stage,
  crom_sample_info_t: SampleInfo,
  crom_options_t: COptions,
  ...SERVICE_LAYOUT,
  ...ACTION_LAYOUT,
  ...PARAM_LAYOUT,
  ...TF_LAYOUT,
  ...REMOTE_LAYOUT,
  ...OBSERVE_LAYOUT,
  ...MODES_LAYOUT,
};

const componentCreate = lib.func('int crom_component_create(const char *, const char *, _Out_ void **)');
const componentDestroy = lib.func('void crom_component_destroy(void *)');
const componentName = lib.func('const char * crom_component_name(void *)');
const componentModeEpoch = lib.func('uint32_t crom_component_mode_epoch(void *)');
const componentServeParameters = lib.func('int crom_component_serve_parameters(void *)');
const paramGiven = lib.func('int crom_param_given(void *, const char *, _Out_ bool *)');
const TransitionFn = koffi.proto('bool crom_on_transition_t(void *context, int32_t transition)');
const componentTransition = lib.func(
  'int crom_component_transition(void *, int32_t, crom_on_transition_t *, void *, _Out_ bool *)',
);
const componentState = lib.func('int crom_component_state(void *, _Out_ int32_t *)');
const componentFollow = lib.func('int crom_component_follow(void *, void *)');
const transitionFail = lib.func('int crom_transition_fail(const char *)');
const clientCreate = lib.func(
  'int crom_client_create(void *, const char *, const char *, const crom_options_t *, _Out_ void **)',
);
const connectIn = lib.func(
  'int crom_connect_in(void *, const char *, const char *, const crom_options_t *, _Out_ void **)',
);
const connectOut = lib.func(
  'int crom_connect_out(void *, const char *, const char *, const crom_options_t *, _Out_ void **)',
);
const optionsDefault = lib.func('int crom_options_default(_Inout_ crom_options_t *)');
const outCapacity = lib.func('size_t crom_out_capacity(void *)');
const outReaders = lib.func('size_t crom_out_readers(void *)');
const inTopic = lib.func('const char * crom_in_topic(void *)');
const outTopic = lib.func('const char * crom_out_topic(void *)');
const logN = lib.func('int crom_log_n(void *, int32_t, const uint8_t *, size_t)');
const LOG_LEVELS = { debug: 10, info: 20, warn: 30, error: 40, fatal: 50 } as const;
/** How serious a message of a component is. */
export type LogLevel = keyof typeof LOG_LEVELS;
const inAge = lib.func('int crom_in_age(void *, _Out_ int64_t *, _Out_ bool *)');
const inFresh = lib.func('int crom_in_fresh(void *, int64_t, _Out_ bool *)');
const inExpired = lib.func('int crom_in_expired(void *, _Out_ bool *)');
const inSetMaxAge = lib.func('int crom_in_set_max_age(void *, int64_t)');
const inHasWriter = lib.func('bool crom_in_has_writer(void *)');
const inWriters = lib.func('size_t crom_in_writers(void *)');
const inRefused = lib.func('uint64_t crom_in_refused(void *)');
const inInvalidTimes = lib.func('uint64_t crom_in_invalid_times(void *)');
const inLost = lib.func('uint64_t crom_in_lost(void *)');
const inBusy = lib.func('uint64_t crom_in_busy(void *)');
const broadcasterCreate = lib.func('int crom_tf_broadcaster_create_with(void *, const crom_options_t *, _Out_ void **)');
const inMaxAge = lib.func('int64_t crom_in_max_age(void *)');
const SampleFn = koffi.proto('void crom_sample_fn(const uint8_t *data, size_t len, const crom_sample_info_t *info, void *user)');
const inDrain = lib.func('int crom_in_drain(void *, crom_sample_fn *, void *, _Out_ size_t *)');
const DecodeFn = koffi.proto('int crom_decode_fn(const uint8_t *data, size_t len, const crom_sample_info_t *info, void *user)');
const inDrainEach = lib.func('int crom_in_drain_each(void *, crom_decode_fn *, void *, _Out_ size_t *)');
const inSettle = lib.func('int crom_in_settle(void *, bool, _Inout_ crom_sample_info_t *, _Out_ bool *)');
const inDestroy = lib.func('void crom_in_destroy(void *)');
const outDestroy = lib.func('void crom_out_destroy(void *)');
const inUpdated = lib.func('int crom_in_updated(void *, _Out_ bool *)');
const inLatest = lib.func('int crom_in_latest(void *, _Out_ void **, _Out_ size_t *, _Inout_ crom_sample_info_t *, _Out_ bool *)');
const inRemap = lib.func('int crom_in_remap(void *, const char *, int64_t, _Out_ bool *)');
const outRemap = lib.func('int crom_out_remap(void *, const char *)');
const REMAP_AT_ONCE = -1n;
const inTake = lib.func('int crom_in_take(void *, _Out_ void **, _Out_ size_t *, _Inout_ crom_sample_info_t *, _Out_ bool *)');
const outSet = lib.func('int crom_out_set(void *, const uint8_t *, size_t, void *)');
const scheduleHz = lib.func('int crom_schedule_hz(double, _Inout_ crom_schedule_t *)');
const scheduleAtMostHz = lib.func('int crom_schedule_at_most_hz(_Inout_ crom_schedule_t *, double)');
const scheduleSet = lib.func('int crom_schedule_set(_Inout_ crom_schedule_t *, int32_t, int64_t)');
const scheduleCheck = lib.func('int crom_schedule_check(const crom_schedule_t *)');
// What crom_schedule_set sets, the library judging it (D-118).
const SCHEDULE_DEADLINE = 1;
const SCHEDULE_BUDGET = 2;
const SCHEDULE_STUCK_WARN = 4;
const SCHEDULE_STUCK_EXIT = 5;
const SCHEDULE_MAX_CYCLES = 3;
/** What the cycles do when they miss their deadline, an input stays stale, or the daemon is gone. */
export type Miss = 'warn' | 'deactivate' | 'fault' | 'stop';
const MISSES: Record<Miss, number> = { warn: 0, deactivate: 1, fault: 2, stop: 3 };
const cycleCreate = lib.func('int crom_cycle_create(void *, const crom_schedule_t *, _Out_ void **)');
const cycleCreateNamed = lib.func('int crom_cycle_create_named(void *, const char *, const crom_schedule_t *, _Out_ void **)');
const bridgeStart = lib.func('int crom_bridge_start(void *, void **, size_t, _Out_ void **)');
const bridgeNext = lib.func('int crom_bridge_next(void *, int64_t, _Inout_ crom_tick_t *, _Out_ void **)');
const bridgeDone = lib.func('int crom_bridge_done(void *, bool, bool)');
const bridgeWatch = lib.func('int crom_bridge_watch(void *, _Out_ int *)');
const bridgeTrace = lib.func('int crom_bridge_trace(void *, const char *, uint64_t, uint64_t)');
const monotonicNs = lib.func('uint64_t crom_monotonic_ns(void)');
const bridgeDestroy = lib.func('void crom_bridge_destroy(void *, _Inout_ crom_run_report_t *)');
const scheduleEvery = lib.func('int crom_schedule_every(int64_t, _Inout_ crom_schedule_t *)');
const activityCreate = lib.func('int crom_activity_create(void *, const char *, const crom_schedule_t *, void *, _Out_ void **)');
const componentSchedule = lib.func('int crom_component_schedule(void *, const crom_schedule_t *, void *, _Out_ void **)');
const activityDestroy = lib.func('void crom_activity_destroy(void *)');
const activityOnNewDataOf = lib.func('int crom_activity_on_new_data_of(void *, void **, size_t)');
const activityOnTopics = lib.func('int crom_activity_on_topics(void *, const char **, size_t)');
const activityTakeTurns = lib.func('int crom_activity_take_turns(void *, const crom_stage_t *, void *, uint64_t)');
const componentTakeTurns = lib.func('int crom_component_take_turns(void *, void *, uint64_t)');
const componentOnTransition = lib.func('int crom_component_on_transition(void *, void *, void *)');
const componentStartIn = lib.func('int crom_component_start_in(void *, int32_t)');
const componentTrigger = lib.func('int crom_component_trigger(void *, const char *, _Out_ void **)');
const triggerRaise = lib.func('int crom_trigger_raise(void *)');
const triggerDestroy = lib.func('void crom_trigger_destroy(void *)');
const turnsCreate = lib.func('int crom_turns_create(_Out_ void **)');
const turnsNext = lib.func('int crom_turns_next(void *, int64_t, _Out_ uint64_t *, _Inout_ crom_tick_t *, _Out_ void **)');
const turnsDone = lib.func('int crom_turns_done(void *, uint64_t, bool, bool)');
const turnsTrace = lib.func('int crom_turns_trace(void *, uint64_t, const char *, uint64_t, uint64_t)');
const turnsEnd = lib.func('int crom_turns_end(void *)');
const turnsDestroy = lib.func('void crom_turns_destroy(void *)');
const turnsFail = lib.func('int crom_turns_fail(void *, uint64_t, const char *)');
const turnsStart = lib.func('int crom_turns_start(void *, void *, size_t, void *, size_t)');
const turnsJoin = lib.func('int crom_turns_join(void *, _Out_ void **)');
const turnsWatch = lib.func('int crom_turns_watch(void *, _Out_ int *)');
// The kinds of the ports of an activity (crom_port_kind_t) and when it runs (crom_run_flag_t).
const PORT_IN = 1;
const PORT_OUT = 2;
const PORT_SERVER = 7;
const PORT_ACTION_SERVER = 8;
const PORT_GOALS_SERVER = 9;
const RUN_ON_NEW_DATA = 1;
const RUN_ON_REQUEST = 2;
const RUN_WITHOUT_CLOCK = 4;

const TICK_STEP = 0;
const TICK_HELD = 1;
const TICK_STOP = 2;
const TICK_TRANSITION = 3;
const TICK_REST = 4;
const WAIT_FOREVER = 9223372036854775807n;
const STOPS = ['step', 'shutdown', 'max_cycles', 'finalized', 'deadline_missed', 'stale_input', 'together', 'daemon_lost', 'allocated'];
// The words of the core for the states and transitions of the life cycle, by their numbers.
const TRANSITIONS = Object.fromEntries([1, 2, 3, 4, 5, 60].map((n) => [n, transitionWord(n) ?? 'unknown'])) as Record<number, string>;
/** Where a component is in its life. */
export type State = 'unconfigured' | 'inactive' | 'active' | 'finalized';
const STATES = Object.fromEntries([1, 2, 3, 4].map((n) => [stateWord(n), n])) as Record<State, number>;
/** A transition asked from outside (`crom lifecycle set`) or by hand. */
export type Transition = 'configure' | 'cleanup' | 'activate' | 'deactivate' | 'shutdown';
const ASKED = Object.fromEntries([1, 2, 3, 4, 5].map((n) => [TRANSITIONS[n], n])) as Record<Transition, number>;

/** What a run did. */
export interface RunReport {
  /** What ran: an activity, `/namespace/component:activity`; the schedule of a component,
   * its name; a run of options and a step, its cycle. */
  name: string;
  /** The reason the run ended. */
  stop: string;
  /** Number of cycles in which the step ran. */
  steps: number;
  /** Number of cycles in which the step did not run because a contract broke: an input's
   * freshness, a mandatory input missing (D-182). A fault, never a cycle given to the life cycle. */
  held: number;
  /** Number of cycles in which the step did not run because they were given to the life
   * cycle: a transition, a change of parameters or work in quiet under way (D-182). */
  withheld: number;
  /** Number of cycles that ended after their deadline. */
  deadlineMisses: number;
  /** Number of cycles that never started. */
  skipped: number;
  /** Longest step duration in seconds. */
  maxStep: number;
  /** Largest delay before starting a cycle in seconds. */
  maxLate: number;
  /** Steps that took longer than the budget. */
  budgetOverruns: number;
  /** Allocations inside real-time steps: Node is never real time, so always 0 here. */
  allocations: number;
}

// What the bridge says of a turn (crom_tick_t).
interface Turn {
  kind: number;
  stop: number;
  cycle: number | bigint;
  now_ns: number | bigint;
  late_ns: number | bigint;
  time_reset: number;
  mode_changed: number;
  deadline_misses: number | bigint;
  skipped: number | bigint;
}

/** A cycle while its step runs: its number, its time, and how to end the run. */
export class Cycle {
  /** Sequence number of the current cycle. */
  readonly number: number;
  /** The time of the cycle, nanoseconds since the epoch, on the clock of the domain. */
  readonly nowNs: bigint;
  /** How long after its time it started, in seconds. */
  readonly late: number;
  /** The time of the domain started again since the step before. */
  readonly timeReset: boolean;
  /** The system reached another mode since the step before. */
  readonly modeChanged: boolean;
  /** Cycles of the run that ended after their deadline, before this one. */
  readonly deadlineMisses: number;
  /** Cycles that never started because the ones before took too long. */
  readonly skipped: number;
  /** Whether this step has requested the end of its run. */
  stopped = false;
  /** @internal Records a span of its step, while the step goes on; null after. */
  record: ((name: string, start: bigint | number, end: bigint | number) => void) | null;

  /** @internal Creates the cycle context from a turn received from CROM. */
  constructor(
    tick: Turn,
    record: ((name: string, start: bigint | number, end: bigint | number) => void) | null = null,
  ) {
    this.record = record;
    this.number = Number(tick.cycle);
    this.nowNs = BigInt(tick.now_ns);
    this.late = Number(tick.late_ns) / 1e9;
    this.timeReset = tick.time_reset !== 0;
    this.modeChanged = tick.mode_changed !== 0;
    this.deadlineMisses = Number(tick.deadline_misses);
    this.skipped = Number(tick.skipped);
  }

  // Whether its step still runs: a cycle kept after it is refused (D-179).
  private live = true;

  /** @internal Its step returned: from now on it says so. */
  end(): void {
    this.live = false;
    this.record = null;
  }

  // Refuses a cycle kept after its step, saying what to keep instead.
  private during(what: string): void {
    if (!this.live) {
      const keep = 'a cycle is valid during its step: keep its number, nowNs or late instead';
      throw new CromError(Status.Argument, `cycle ${this.number}: ${what} only inside a step; ${keep}`);
    }
  }

  /** Makes this cycle the last one. Only inside its step. */
  stop(): void {
    this.during('stop()');
    this.stopped = true;
  }

  /** Runs `work` as a stretch named `name` of the step in the execution trace (`crom trace`
   * shows it as `<component>:<name>`), and returns what it returns. If it returns a promise,
   * the stretch ends when that settles. Only inside the step; at most 64 per step. */
  span<T>(name: string, work: () => T): T {
    const named = text(name, 'the name of a span');
    if (named === '') throw new CromError(Status.Argument, 'the name of a span cannot be empty');
    if (typeof work !== 'function') throw new CromError(Status.Argument, 'the work of a span is not a function');
    this.during(`span '${named}'`);
    if (!this.record) throw new CromError(Status.Argument, `span '${named}': only inside a step`);
    const start = monotonicNs() as bigint | number;
    const record = (): void => {
      if (!this.record) throw new CromError(Status.Argument, `span '${named}': only inside a step`);
      this.record(named, start, monotonicNs() as bigint | number);
    };
    let result: T;
    try {
      result = work();
    } catch (e) {
      record();
      throw e;
    }
    if (result instanceof Promise) {
      return result.then(
        (value: unknown) => {
          record();
          return value;
        },
        (e: unknown) => {
          record();
          throw e;
        },
      ) as T;
    }
    record();
    return result;
  }
}

/** Settings of one connection. Omitted fields take their defaults from the CROM core. */
export interface Options {
  /** Largest message in bytes. Zero uses the type's maximum size when known, or starts small and allows growth.
   * @defaultValue `0`
   */
  capacity?: number;
  /** Maximum simultaneous readers per writer.
   * @defaultValue `64`
   */
  maxReaders?: number;
  /** History depth announced on the ROS graph.
   * @defaultValue `10`
   */
  depth?: number;
  /** Reliable when true, best effort when false, as announced on the ROS graph.
   * @defaultValue `true`
   */
  reliable?: boolean;
  /** Transient local when true, volatile when false, as announced on the ROS graph.
   * @defaultValue `false`
   */
  transientLocal?: boolean;
  /** For an output, the number of messages kept in addition to the latest one for readers that drain the topic.
   * @defaultValue `0`, keeping only the latest value.
   */
  history?: number;
  /** Restricts publication and reception to this machine when true.
   * @defaultValue `false`
   */
  local?: boolean;
  /** Number of concurrent readers the writer can serve without waiting.
   * @defaultValue `0`, selecting the core's initial count for an elastic topic or eight for a fixed topic.
   */
  waitFreeReaders?: number;
  /** Whether to reserve the entire topic capacity at open time. Oversize writes to a fixed topic fail.
   * @defaultValue `false`, allowing growth.
   */
  fixed?: boolean;
  /** Its messages are checked: an output adds a check, an input refuses what does not match.
   * Every writer of the topic must add it.
   * @defaultValue `false`
   */
  integrity?: boolean;
  /** For an output, the lifetime of each message after publication, in seconds. Zero gives an unlimited lifetime.
   * @defaultValue `undefined`, giving an unlimited lifetime.
   */
  validFor?: number;
  /** For an input of a real-time cycle: it reads only writers that help it, every read in a
   * counted number of steps; a writer that gives no help (an elastic one) is then refused
   * when the cycle starts.
   * @defaultValue `false`. Reading from an elastic writer uses a bounded number of tries.
   */
  waitFree?: boolean;
}

const OPTION_KEYS = new Set([
  'capacity', 'maxReaders', 'depth', 'reliable', 'transientLocal', 'history', 'local',
  'waitFreeReaders', 'fixed', 'integrity', 'validFor', 'waitFree',
]);

// How long something lasts, in nanoseconds: the core converts and judges it (D-166).
const nanos = durationNs;

/** @internal The C options of `options`, every value checked; `null` for none. */
export function cOptions(options: Options | undefined): Record<string, unknown> | null {
  if (options === undefined) return null;
  if (typeof options !== 'object' || options === null) throw new CromError(Status.Argument, 'options: not an object');
  for (const key of Object.keys(options)) {
    if (!OPTION_KEYS.has(key)) throw new CromError(Status.Argument, `options: unknown setting '${key}'`);
  }
  const c = sized(COptions);
  check(optionsDefault(c));
  const whole = (key: keyof Options, field: string, limit: number) => {
    const value = options[key];
    if (value === undefined) return;
    if (typeof value !== 'number' || !Number.isInteger(value) || value < 0 || value >= limit) {
      throw new CromError(Status.Argument, `options: ${key} must be a whole number, zero or more`);
    }
    c[field] = value;
  };
  const flag = (key: keyof Options, field: string) => {
    const value = options[key];
    if (value === undefined) return;
    if (typeof value !== 'boolean') throw new CromError(Status.Argument, `options: ${key} must be true or false`);
    c[field] = value;
  };
  whole('capacity', 'capacity', Number.MAX_SAFE_INTEGER);
  whole('maxReaders', 'max_readers', 2 ** 32);
  whole('depth', 'depth', 2 ** 32);
  whole('history', 'history', 2 ** 32);
  whole('waitFreeReaders', 'wait_free_readers', 2 ** 32);
  flag('reliable', 'reliable');
  flag('transientLocal', 'transient_local');
  flag('local', 'local');
  flag('fixed', 'fixed');
  flag('integrity', 'integrity');
  flag('waitFree', 'wait_free');
  if (options.validFor !== undefined) c['valid_for_ns'] = nanos(options.validFor, 'options: validFor');
  return c;
}

/** Where the value last read comes from. */
export interface SampleInfo {
  /** Given by its writer, from 1; each writer counts on its own. */
  seq: bigint;
  /** Source timestamp, in nanoseconds of the clock of the domain. */
  stampNs: bigint;
  /** Which writer wrote it. */
  writer: bigint;
  /** How many messages of the same writer were lost just before this one: overwritten in its
   * history before this input read them (D-171). Only a drain says it. */
  lost: bigint;
}

// The SampleInfo of a crom_sample_info_t, decoded.
function sampleInfo(i: Record<string, unknown>): SampleInfo {
  const n = (k: string) => BigInt(i[k] as number | bigint);
  return { seq: n('seq'), stampNs: n('stamp_ns'), writer: n('writer'), lost: n('lost') };
}

/** A topic input that decodes typed messages. During a run that samples this input,
 * the caller uses it from the steps of that run. */
export class In<T = Message> {
  /** Codec used to decode this input's messages. */
  readonly codec: Codec<T>;
  /** @internal */ handle: unknown;
  /** @internal */ runs = 0;
  /** @internal */ stepping = 0;
  // The decoded copy of what the core accepted (the core keeps the rest, D-166), and which
  // sample of which binding it is.
  private value: T | undefined;
  private key: string | undefined;
  private waiting = 0;

  // The name the core said last: what is shown once it is closed.
  private known: string;

  /** @internal Use Component.connectIn() to open an input. */
  constructor(handle: unknown, topic: string, codec: Codec<T>) {
    this.handle = handle;
    this.known = topic;
    this.codec = codec;
  }

  /** The fully qualified topic name, as the core says: after remaps (also from outside), and
   * the namespace and the remaps of the arguments applied. */
  get topic(): string {
    if (this.handle) this.known = inTopic(this.handle) as string;
    return this.known;
  }

  /** @internal Whether a wait uses its handle now. */
  inWait(): boolean {
    return this.waiting > 0;
  }

  private use(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, `${this.topic} is closed`);
    // The wait uses the handle in another thread: one call at a time.
    if (this.waiting > 0) throw new CromError(Status.WouldBlock, `${this.topic}: it waits for a message`);
    if (this.runs > 0 && this.stepping === 0) {
      throw new CromError(Status.WouldBlock, `${this.topic}: used outside the steps of the run that takes pictures of it`);
    }
    return this.handle;
  }

  /** Resolves when a message newer than the last one taken is there (true), or after
   * `seconds` (false), without holding up the event loop: a listener with no rate of its own
   * (D-136). Not while a run takes pictures of it: there `updated()` and `get()` keep its pace. */
  wait(seconds: number): Promise<boolean> {
    const ns = waitNanos(seconds);
    if (this.runs > 0) {
      throw new CromError(Status.WouldBlock, `${this.topic}: a run takes pictures of it; its step looks with updated()`);
    }
    const handle = this.use();
    this.waiting++;
    const waited = waitOff(WAIT.in, handle, ns).then((end) => end.code === 1);
    return waited.finally(() => {
      this.waiting--;
    });
  }

  /** Whether a message newer than the last one taken is there. */
  updated(): boolean {
    const out = [false];
    check(inUpdated(this.use(), out));
    return out[0] === true;
  }

  // What the core holds: its information (none if nothing) and which sample of which binding
  // it is; refusing what was handed out if `refuse`.
  private held(refuse = false): [SampleInfo | undefined, string] {
    const info = sized(SampleInfo);
    const available = [false];
    check(inSettle(this.use(), refuse, info, available));
    const generation = String(info['generation']);
    if (available[0] !== true) return [undefined, `${generation}:`];
    const sample = sampleInfo(info);
    return [sample, `${generation}:${sample.writer}:${sample.seq}`];
  }

  // A candidate (crom_in_take or crom_in_latest), decoded: refused through the core if it
  // cannot be, and the failure thrown; `undefined` if there is none.
  private candidate(fn: typeof inLatest): T | undefined {
    const data: unknown[] = [null];
    const len = [0];
    const info = sized(SampleInfo);
    const available = [false];
    check(fn(this.use(), data, len, info, available));
    if (!available[0]) return undefined;
    try {
      // A copy out of shared memory: valid after the next read too.
      return this.codec.decode(copied(data[0], len[0] as number));
    } catch (e) {
      this.held(true);
      throw e;
    }
  }

  // Whether the core says the value may be used: not past what its writer said.
  private usable(): boolean {
    const expired = [false];
    check(inExpired(this.use(), expired));
    return expired[0] !== true;
  }

  // Takes what is new into the decoded copy, and drops a copy that is not the core's value.
  private settle(): void {
    const taken = this.candidate(inTake);
    const [held, key] = this.held();
    if (taken !== undefined) {
      this.value = taken;
      this.key = key;
    } else if (held === undefined || key !== this.key) {
      this.value = this.key = undefined;
    }
  }

  /** The latest message the topic holds; in a step, the one of the start of its cycle. It
   * takes it, as in every language: `updated()` then says whether a newer one came. It stays
   * after its writer is gone, and is none once past what its writer said it is good for. A
   * message that cannot be decoded throws, and the input keeps the one it had (D-166). */
  get(): T | undefined {
    this.settle();
    return this.value !== undefined && this.usable() ? this.value : undefined;
  }

  /** The newest message if it was not taken yet; afterwards `get` gives it too. */
  take(): T | undefined {
    const taken = this.candidate(inTake);
    if (taken === undefined) return undefined;
    this.value = taken;
    this.key = this.held()[1];
    return this.usable() ? taken : undefined;
  }

  /** The new value of every writer of the topic (those of one writer in the order it wrote
   * them, writers merged by when they wrote), with where each comes from: none is lost when
   * several publish between two reads. Each is accepted when it is decoded; one that cannot
   * be is refused, the others are still taken, and the first failure is thrown at the end. */
  drain(): [T, SampleInfo][] {
    const handle = this.use();
    const taken: [T, SampleInfo][] = [];
    let failed: unknown = undefined;
    // Called before crom_in_drain_each returns, in this thread.
    const decode = koffi.register((data: unknown, len: number | bigint, info: unknown): number => {
      try {
        const sample = sampleInfo(koffi.decode(info, SampleInfo) as Record<string, unknown>);
        taken.push([this.codec.decode(copied(data, len as number)), sample]);
        return 0;
      } catch (e) {
        if (failed === undefined) failed = e ?? new Error('a value could not be taken');
        return Status.Message;
      }
    }, koffi.pointer(DecodeFn));
    try {
      check(inDrainEach(handle, decode, null, [0]));
    } finally {
      koffi.unregister(decode);
    }
    if (taken.length > 0) {
      this.value = taken[taken.length - 1]![0];
      this.key = this.held()[1];
    }
    if (failed !== undefined) throw failed;
    return taken;
  }

  /** Like `get`, but only if the value is at most `maxAge` seconds old (see `age`) and still
   * good by what its writer said. */
  getFresh(maxAge: number): T | undefined {
    const limit = nanos(maxAge, 'maxAge');
    const value = this.get();
    const fresh = [false];
    check(inFresh(this.use(), limit, fresh));
    return fresh[0] === true ? value : undefined;
  }

  /** Seconds the value the input holds is old, by its source timestamp and the clock of the
   * domain; `undefined` before any value, for one stamped ahead of the clock (its time is
   * invalid) and for one of before the clock started again. */
  age(): number | undefined {
    const ns = [0n];
    const available = [false];
    check(inAge(this.use(), ns, available));
    return available[0] === true ? Number(ns[0]) / 1e9 : undefined;
  }

  /** Where the value the input holds comes from (what the core accepted); `undefined` before
   * any value. */
  info(): SampleInfo | undefined {
    return this.held()[0];
  }

  /** The freshness contract, in seconds: a cycle runs its step only if this input has a
   * value at most this old. `undefined`: none. */
  get maxAge(): number | undefined {
    // As the core keeps it (D-166).
    const ns = BigInt(inMaxAge(this.use()) as number | bigint);
    return ns < 0n ? undefined : Number(ns) / 1e9;
  }

  set maxAge(seconds: number | undefined) {
    check(inSetMaxAge(this.use(), seconds === undefined ? -1n : nanos(seconds, 'maxAge')));
  }

  /** Whether the topic has a live writer now. */
  hasWriter(): boolean {
    return inHasWriter(this.use()) === true;
  }

  /** How many live writers the topic has, as of the last read. */
  writers(): number {
    return Number(inWriters(this.use()));
  }

  /** How many messages of its topic it refused: a check that did not match, a damaged
   * header, or bytes that could not be decoded (D-166). They were as if they had not come. */
  refused(): number {
    return Number(inRefused(this.use()));
  }

  /** How many values it accepted stamped ahead of the clock of the domain (D-166): kept,
   * never fresh, and holding a cycle whose input asks for freshness. */
  invalidTimes(): number {
    return Number(inInvalidTimes(this.use()));
  }

  /** How many messages of its topic were lost: overwritten in their writer's history before
   * a drain read them (D-171). A drain says them too, in the `lost` of the info of the next
   * message of the same writer. */
  lost(): number {
    return Number(inLost(this.use()));
  }

  /** How many of its reads in a real-time cycle found nothing because a writer that gives it
   * no help (an elastic one) overtook every try (D-177): the input kept what it held, and the
   * cycle judged freshness as for a sample that did not come. */
  busy(): number {
    return Number(inBusy(this.use()));
  }

  /** Points it at another topic of the same type, at once; or, with `whenReady` seconds,
   * only once the new topic has data, waiting for it at most that long (not in a step).
   * Whether it switched. */
  remap(topic: string, whenReady?: number): boolean {
    let wait = REMAP_AT_ONCE;
    if (whenReady !== undefined) {
      if (this.stepping > 0) throw new CromError(Status.WouldBlock, `${this.topic}: a step does not wait for a remap`);
      wait = waitNs(whenReady, 'whenReady');
    }
    const switched = [false];
    check(inRemap(this.use(), text(topic, 'the topic'), wait, switched));
    return switched[0] === true;
  }

  /** Refused while a run takes pictures of it. */
  close(): void {
    if (this.runs > 0) throw new CromError(Status.WouldBlock, `${this.topic}: closed while a run uses it`);
    if (this.waiting > 0) throw new CromError(Status.WouldBlock, `${this.topic}: closed while it waits`);
    if (this.handle) inDestroy(this.handle);
    this.handle = null;
  }
}

/** Writes a topic. */
export class Out<T = Message> {
  /** Codec used to encode this output's messages. */
  readonly codec: Codec<T>;
  /** @internal */ handle: unknown;
  // The name the core said last: what is shown once it is closed.
  private known: string;

  /** @internal Use Component.connectOut() to open an output. */
  constructor(handle: unknown, topic: string, codec: Codec<T>) {
    this.handle = handle;
    this.known = topic;
    this.codec = codec;
  }

  /** The fully qualified topic name, as the core says: after remaps, and the namespace and
   * the remaps of the arguments applied. */
  get topic(): string {
    if (this.handle) this.known = outTopic(this.handle) as string;
    return this.known;
  }

  /** How many inputs read it right now: those of this machine, and one for the gateway
   * while somebody outside (a ROS 2 node, another machine) asks for the topic. For work only
   * worth doing when somebody looks. */
  get readers(): number {
    return Number(outReaders(this.open()));
  }

  /** Publishes `value`: fields not given take their defaults. */
  set(value: Draft<T>): void {
    const bytes = this.codec.encode(value);
    check(outSet(this.open(), bytes, bytes.length, null));
  }

  /** Moves it to another topic name. */
  remap(topic: string): void {
    check(outRemap(this.open(), text(topic, 'the topic')));
  }

  /** How large a message fits now, in bytes: an elastic topic grows when one does not; a
   * fixed one refuses it (`Status.TooLarge`). */
  get capacity(): number {
    return Number(outCapacity(this.open()));
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, `${this.topic} is closed`);
    return this.handle;
  }

  /** Releases the output port. */
  close(): void {
    if (this.handle) outDestroy(this.handle);
    this.handle = null;
  }
}

/** How a component runs: its rate, how many cycles, and what to do with its transitions. */
export interface RunOptions {
  /** Cycles per second. */
  hz: number;
  /** End after this many cycles. */
  maxCycles?: number;
  /** The inputs the cycle takes a picture of: each step sees what they held when it began. */
  inputs?: AnyIn[];
  /** An activity: cycles of the component besides its main ones, with this name (letters,
   * digits and '_'), their own rate and their line in `crom ps` (/component:name). Several
   * run at once, each step in the thread of Node. They follow the life cycle the main run
   * (or the leader) drives, so `start` and `onTransition` are for the main run. */
  name?: string;
  /** The state it starts in (active if not given): one that starts unconfigured or
   * inactive waits to be taken further (`crom lifecycle set`). */
  start?: Exclude<State, 'finalized'>;
  /** Code for each transition of its life cycle: whether it is accepted. Without it, they
   * are simply made. */
  onTransition?: (transition: string) => boolean | Promise<boolean>;
  /** Whether SIGINT and SIGTERM end the run in order (true if not given): the core takes
   * them for the whole program, as init() does; a second one ends the process at once.
   * false for a program that listens to them itself. */
  handleSignals?: boolean;
  /** Seconds a cycle may take before it counts as late (the period if not given). */
  deadline?: number;
  /** Seconds the step takes at most: `crom check` counts on it, and a step that takes longer
   * is counted (`budgetOverruns`) and said. Node is never real time: a note for the check. */
  budget?: number;
  /** What to do when the deadline is missed: 'warn' (the default: said, at most every ten
   * seconds), 'deactivate', 'fault' (onTransition gets 'error') or 'stop' (the run ends with
   * 'deadline_missed'); [reaction, misses, within] reacts after that many misses in the last
   * `within` cycles (at most 64). */
  onMiss?: Miss | [Miss, number, number];
  /** The same when an input with a freshness contract keeps being stale: [reaction, cycles]
   * after that many held cycles in a row; 'stop' ends with 'stale_input'. */
  onStale?: Miss | [Miss, number];
  /** A step that goes on this many seconds is said stuck ('warn', once) or ends the process
   * ('exit'); without it, after ten times its deadline, at least a second. */
  onStuck?: [number, 'warn' | 'exit'];
  /** The same when the daemon of the domain is gone, once it was seen: [reaction, seconds];
   * 'stop' ends with 'daemon_lost'. By default 'warn' after 3 s. */
  onDaemonLost?: Miss | [Miss, number];
  /** Whether it offers the services of a ROS 2 managed node (`ros2 lifecycle`). By default,
   * when it has onTransition or does not start active. `crom lifecycle` drives it either way. */
  lifecycleServices?: boolean;
  /** Also runs as soon as one of these inputs has new data; they are its inputs too. The step
   * then runs as an activity of one step with the component's name, as in every language. */
  onNewData?: In[];
  /** Also runs as soon as one of these servers is asked (as onNewData). */
  onRequest?: (Server | ActionServer | GoalsServer)[];
  /** With onNewData or onRequest, the most runs per second for them, besides the clock. */
  atMost?: number;
}

// Seconds as nanoseconds for the schedule: how long something lasts, judged by the core (D-166).
function scheduleNanos(seconds: unknown, what: string): bigint {
  return durationNs(seconds, what);
}

// A reaction as given to run: its name, or its name and `counts` whole numbers; what is
// not given counts as 1. Whether the numbers make sense is the library's to say.
function reaction(value: unknown, what: string, counts: number): number[] {
  const parts = Array.isArray(value) ? value : [value];
  const usage =
    `${what} is 'warn', 'deactivate', 'fault' or 'stop', or [one of them, ` +
    (counts === 2 ? 'misses, within]' : 'cycles in a row]');
  const [name, ...numbers] = parts;
  if (typeof name !== 'string' || !(name in MISSES) || (numbers.length !== 0 && numbers.length !== counts)) {
    throw new CromError(Status.Argument, usage);
  }
  if (!numbers.every((n) => typeof n === 'number' && Number.isInteger(n) && n >= 0 && n < 2 ** 32)) {
    throw new CromError(Status.Argument, usage);
  }
  while (numbers.length < counts) numbers.push(1);
  return [MISSES[name as Miss], ...(numbers as number[])];
}

// What a run and an activity both say of their cycles: limits and reactions.
type Limits = Pick<RunOptions, 'maxCycles' | 'deadline' | 'budget' | 'onMiss' | 'onStale' | 'onStuck' | 'onDaemonLost'>;

// What a run takes: one rule with an activity, an option it does not know is an error.
const RUN_KEYS = new Set([
  'hz', 'maxCycles', 'inputs', 'name', 'start', 'onTransition', 'handleSignals', 'deadline', 'budget', 'onMiss',
  'onStale', 'onStuck', 'onDaemonLost', 'lifecycleServices', 'onNewData', 'onRequest', 'atMost',
]);

// Refuses an option `known` does not have, said for `what` (a run, an activity).
function knownOptions(options: unknown, known: Set<string>, what: string): void {
  if (typeof options !== 'object' || options === null) throw new CromError(Status.Argument, `${what}: options is not an object`);
  for (const key of Object.keys(options)) {
    if (!known.has(key)) throw new CromError(Status.Argument, `${what}: unknown option '${key}'`);
  }
}

// The schedule of a run: rate, limits and reactions, judged by the library.
function scheduleOf(options: RunOptions): Record<string, unknown> {
  knownOptions(options, RUN_KEYS, 'run');
  const schedule = sized(Schedule);
  check(scheduleHz(options.hz, schedule));
  limits(schedule, options);
  if (options.lifecycleServices !== undefined) {
    if (typeof options.lifecycleServices !== 'boolean') throw new CromError(Status.Argument, 'lifecycleServices is true or false');
    schedule['lifecycle_services'] = options.lifecycleServices ? LIFECYCLE_SERVICES_OFFERED : LIFECYCLE_SERVICES_NOT_OFFERED;
  }
  check(scheduleCheck(schedule));
  return schedule;
}

// Limits and reactions on a schedule with its rate; the core's signals stay off.
function limits(schedule: Record<string, unknown>, options: Limits): void {
  schedule['handle_signals'] = false;
  if (options.maxCycles !== undefined) {
    // Only the shape is TypeScript's: whether it makes sense (not 0) is the core's (D-118).
    const n = options.maxCycles as unknown;
    if (typeof n !== 'number' || !Number.isSafeInteger(n)) {
      throw new CromError(Status.Argument, `maxCycles: ${String(n)} is not a whole number`);
    }
    check(scheduleSet(schedule, SCHEDULE_MAX_CYCLES, BigInt(n)));
  }
  if (options.deadline !== undefined) check(scheduleSet(schedule, SCHEDULE_DEADLINE, scheduleNanos(options.deadline, 'deadline')));
  if (options.budget !== undefined) check(scheduleSet(schedule, SCHEDULE_BUDGET, scheduleNanos(options.budget, 'budget')));
  if (options.onStuck !== undefined) {
    const stuck = options.onStuck as unknown;
    if (!Array.isArray(stuck) || stuck.length !== 2 || (stuck[1] !== 'warn' && stuck[1] !== 'exit')) {
      throw new CromError(Status.Argument, "onStuck is [seconds, 'warn' or 'exit']");
    }
    const after = scheduleNanos(stuck[0], 'onStuck: the time a step may go on');
    check(scheduleSet(schedule, stuck[1] === 'exit' ? SCHEDULE_STUCK_EXIT : SCHEDULE_STUCK_WARN, after));
  }
  if (options.onMiss !== undefined) {
    [schedule['on_miss'], schedule['miss_after'], schedule['miss_within']] = reaction(options.onMiss, 'onMiss', 2);
  }
  if (options.onStale !== undefined) {
    [schedule['on_stale'], schedule['stale_after']] = reaction(options.onStale, 'onStale', 1);
  }
  if (options.onDaemonLost !== undefined) {
    const lost = options.onDaemonLost as unknown;
    const parts = Array.isArray(lost) ? lost : [lost];
    if (parts.length < 1 || parts.length > 2 || typeof parts[0] !== 'string' || !(parts[0] in MISSES)) {
      throw new CromError(Status.Argument, "onDaemonLost is 'warn', 'deactivate', 'fault' or 'stop', or [one of them, seconds]");
    }
    schedule['on_daemon_lost'] = MISSES[parts[0] as Miss];
    if (parts.length === 2) schedule['daemon_lost_after_ns'] = scheduleNanos(parts[1], 'onDaemonLost: the time the daemon may be gone');
  }
}

// What crom_lifecycle_services_t says (D-157).
const LIFECYCLE_SERVICES_OFFERED = 1;
const LIFECYCLE_SERVICES_NOT_OFFERED = 2;

// The turn of a bridge there is now, if any: never waits.
function turnOf(bridge: unknown): Turn | undefined {
  const tick = sized(Tick);
  const said: unknown[] = [null];
  const status = bridgeNext(bridge, 0n, tick, said) as number;
  if (status !== Status.Ok) throw toldError(status, said[0]);
  return (tick as unknown as Turn).kind === TICK_REST ? undefined : (tick as never);
}

function serviceCodecs<K extends string>(srvType: K): [Codec<RequestOf<K>>, Codec<ResponseOf<K>>] {
  const part = <P>(name: string) => message(`${srvType}_${name}`) as unknown as Codec<P>;
  return [part('Request'), part('Response')];
}

function actionCodecs<K extends string>(actionType: K): ActionCodecs<GoalOf<K>, ResultOf<K>, FeedbackOf<K>> {
  const part = <P>(name: string) => message(`${actionType}_${name}`) as unknown as Codec<P>;
  return { goal: part('Goal'), result: part('Result'), feedback: part('Feedback') };
}

/** An input of either kind: of a type (`connectIn`) or generic, of CDR bytes
 * (`connectInGeneric`). Both are ports as any other in a schedule. */
export type AnyIn = In<Message> | In<Uint8Array>;
/** An output of either kind (`connectOut`, `connectOutGeneric`). */
export type AnyOut = Out<Message> | Out<Uint8Array>;

/** The code of a step: it may be async. */
export type Step = (cycle: Cycle) => void | Promise<void>;

/** When an activity runs and how (D-161). By its clock (`hz` or `period`) and, besides, as
 * soon as one of `onNewData` has new data, one of `onRequest` is asked or one of `on` is
 * raised; with none of `hz` and `period`, only then. */
export interface ActivityOptions extends Limits {
  /** Runs per second by its clock. */
  hz?: number;
  /** Or seconds between two runs by its clock. */
  period?: number;
  /** Seconds after the instants its run shares (its origin, then every period) at which its
   * clock runs it, less than its period (D-179). Activities of one rate without it run
   * together; `offset` staggers one.
   * @defaultValue `0`, on those instants.
   */
  offset?: number;
  /** Inputs whose picture each step takes: `get()` gives what they held when it began. */
  inputs?: AnyIn[];
  /** Outputs written only by this activity, in its steps. */
  outputs?: AnyOut[];
  /** Runs as soon as one of these inputs has new data; they are its inputs too. */
  onNewData?: AnyIn[];
  /** Runs as soon as one of these servers is asked; they are its own. */
  onRequest?: (Server | ActionServer | GoalsServer)[];
  /** Runs as soon as one of these inputs has new data, without owning them (D-162): they go
   * on being read where the program keeps them, and it follows them when they move. */
  onNewDataOf?: AnyIn[];
  /** Runs as soon as one of these topics has new data, by name, without reading them. */
  onTopics?: string[];
  /** Runs as soon as one of these triggers of its component is raised. */
  on?: Trigger[];
  /** Triggers of its component its step may raise. */
  raises?: Trigger[];
  /** For data, requests and triggers, at most this many runs per second. */
  atMost?: number;
}

const ACTIVITY_KEYS = new Set([
  'hz', 'period', 'offset', 'inputs', 'outputs', 'onNewData', 'onRequest', 'onNewDataOf', 'onTopics', 'on', 'raises',
  'atMost', 'maxCycles', 'deadline', 'budget', 'onMiss', 'onStale', 'onStuck', 'onDaemonLost',
]);

/** How a component runs when it runs in one way (D-174): what an activity takes, and whether
 * it offers the services of a ROS 2 managed node. */
export interface ScheduleOptions extends ActivityOptions {
  /** Whether it offers them: by default, when it has code for its transitions or does not
   * start active. `crom lifecycle` drives it either way. */
  lifecycleServices?: boolean;
}

const SCHEDULE_KEYS = new Set([...ACTIVITY_KEYS, 'lifecycleServices']);

// A list of an activity: an array of `kind`, each once.
function listOf<T>(value: unknown, what: string, kind: (x: unknown) => x is T, of: string): T[] {
  if (value === undefined) return [];
  if (!Array.isArray(value)) throw new CromError(Status.Argument, `${what} is a list of ${of}`);
  for (const x of value) if (!kind(x)) throw new CromError(Status.Argument, `${what} is a list of ${of}`);
  if (new Set(value).size !== value.length) throw new CromError(Status.Argument, `${what}: one of them is given twice`);
  return value as T[];
}

/** A trigger of a component, between its activities (D-161): an activity whose `raises`
 * names it raises it in its step, and those whose `on` names it run at once. */
export class Trigger {
  /** Name of the trigger within its owner. */
  readonly name: string;
  /** @internal */ handle: unknown;
  /** @internal */ readonly component: Component;
  /** @internal */ runs = 0;

  /** @internal */
  constructor(component: Component, handle: unknown, name: string) {
    this.component = component;
    this.handle = handle;
    this.name = name;
  }

  /** Raises it: only in a step of an activity that names it in `raises`. Never waits. */
  raise(): void {
    if (!this.handle) throw new CromError(Status.Closed, `trigger ${this.name} is closed`);
    check(triggerRaise(this.handle));
  }

  /** Refused while a run uses it. */
  close(): void {
    if (this.runs > 0) throw new CromError(Status.WouldBlock, `trigger ${this.name}: closed while a run uses it`);
    if (this.handle) triggerDestroy(this.handle);
    this.handle = null;
  }
}

// What a port of an activity is, by its class.
type Ported = AnyIn | AnyOut | Server | ActionServer | GoalsServer;

/** One way a component runs (D-161): a step and when it runs, in a thread of CROM that
 * hands each step to the thread of Node. Made with `component.activity()`, which keeps it;
 * run with `run(component)`, which uses it up. */
export class Activity {
  /** Name of the scheduled activity. */
  readonly name: string;
  /** @internal */ handle: unknown;
  /** @internal */ readonly step: Step;
  /** @internal The inputs whose pictures its steps take. */
  readonly inputs: AnyIn[];
  /** @internal */ readonly ports: [number, Ported][];
  /** @internal */ readonly on: Trigger[];
  /** @internal */ readonly raises: Trigger[];
  /** @internal The inputs it is woken by without owning them (onNewDataOf). */
  readonly dataOf: AnyIn[];

  /** @internal */
  constructor(
    handle: unknown, name: string, step: Step, ports: [number, Ported][], on: Trigger[], raises: Trigger[], dataOf: AnyIn[] = [],
  ) {
    this.handle = handle;
    this.dataOf = dataOf;
    this.name = name;
    this.step = step;
    this.ports = ports;
    this.inputs = ports.filter(([kind]) => kind === PORT_IN).map(([, port]) => port as AnyIn);
    this.on = on;
    this.raises = raises;
  }

  /** @internal What it uses is still open and free, before a run of `component` gives it to
   * the core: its ports are found now, whatever the order they were made in (D-179). */
  ready(component: string): void {
    const whose =
      this.name === component ? `component ${component} (its schedule)` : `activity ${this.name} of component ${component}`;
    if (!this.handle) throw new CromError(Status.Closed, `${whose} is closed`);
    const closed = (what: string): CromError =>
      new CromError(Status.Closed, `${whose}: ${what} was closed before the run: what a run names stays open while it runs`);
    for (const [, port] of this.ports) {
      const name = port instanceof In || port instanceof Out ? port.topic : port.name;
      if (!port.handle) throw closed(`its port ${name}`);
      if ((port instanceof In || port instanceof Server) && port.inWait()) {
        throw new CromError(Status.WouldBlock, `${name}: it waits, and ${whose} takes it`);
      }
    }
    for (const i of this.dataOf) if (!i.handle) throw closed(`the input ${i.topic} it is woken by`);
    for (const t of [...this.on, ...this.raises]) {
      if (!t.handle) throw closed(`its trigger ${t.name}`);
    }
  }

  /** @internal Its ports and triggers for the core, in memory kept in `owned` until given. */
  stage(owned: unknown[]): Record<string, unknown> {
    const list = (type: unknown, items: unknown[]): unknown => {
      if (items.length === 0) return null;
      const memory = koffi.alloc(type as never, items.length);
      owned.push(memory);
      koffi.encode(memory, type as never, items, items.length);
      return memory;
    };
    const ports = this.ports.map(([kind, port]) => ({ kind, handle: port.handle }));
    return {
      ...sized(Stage),
      component: null,
      cycle: null,
      period_ns: 0,
      deadline_ns: 0,
      start_state: 0,
      ports: list(Port, ports),
      port_count: ports.length,
      step: null,
      transition: null,
      user: null,
      raises: list('void *', this.raises.map((t) => t.handle)),
      raises_count: this.raises.length,
      on: list('void *', this.on.map((t) => t.handle)),
      on_count: this.on.length,
      at_most_every_ns: 0,
      rate: null,
      at_most_rate: null,
      on_new_data: false,
    };
  }

  /** Lets go of it: it is no longer run. */
  close(): void {
    if (this.handle) {
      forgetWhy(this.handle);
      activityDestroy(this.handle);
    }
    this.handle = null;
  }
}

// The schedule of an activity: when it runs and its limits, judged by the library.
function activitySchedule(options: ActivityOptions, woken: boolean, flags: number): Record<string, unknown> {
  const schedule = sized(Schedule);
  let { hz, period } = options;
  if (hz !== undefined && period !== undefined) throw new CromError(Status.Argument, 'an activity takes hz or period, not both');
  const clockless = hz === undefined && period === undefined;
  if (clockless && !woken) {
    throw new CromError(Status.Argument, 'an activity runs by hz or period, or on onNewData, onRequest, onNewDataOf, onTopics or on');
  }
  if (hz !== undefined) {
    if (typeof hz !== 'number') throw new CromError(Status.Argument, `hz: ${String(hz)} is not a number`);
    check(scheduleHz(hz, schedule));
  } else if (period !== undefined) {
    check(scheduleEvery(scheduleNanos(period, 'period'), schedule));
  } else {
    // No clock: period 0, and the core looks between wake-ups at a pace of its own (D-163).
    check(scheduleHz(1, schedule));
    schedule['period_ns'] = 0;
  }
  // Its flags first: the core judges each limit on the whole schedule.
  schedule['run_flags'] = flags | (clockless ? RUN_WITHOUT_CLOCK : 0);
  limits(schedule, options);
  // Judged by the core: zero or more, less than the period, only with a clock.
  if (options.offset !== undefined) schedule['offset_ns'] = scheduleNanos(options.offset, 'offset');
  if (options.atMost !== undefined) {
    const most = options.atMost as unknown;
    if (typeof most !== 'number') throw new CromError(Status.Argument, `atMost: ${String(most)} is not a number of runs per second`);
    check(scheduleAtMostHz(schedule, most));
  }
  check(scheduleCheck(schedule));
  return schedule;
}

/** What one activity of a run did. */
export interface ActivityReport extends RunReport {
  /** The name of its component. */
  component: string;
  /** Its name. */
  activity: string;
}

/** How `run(...components)` runs them. */
export interface RunComponentsOptions {
  /** Whether SIGINT and SIGTERM end the run in order (true if not given), as in RunOptions. */
  handleSignals?: boolean;
}

// What a run report of the library says, in seconds.
function reportOf(report: Record<string, unknown>): RunReport {
  return {
    name: String(report['name'] ?? ''),
    stop: STOPS[Number(report['stop'] ?? 0)] ?? 'unknown',
    steps: Number(report['steps']),
    held: Number(report['held']),
    withheld: Number(report['withheld']),
    deadlineMisses: Number(report['deadline_misses']),
    skipped: Number(report['skipped']),
    maxStep: Number(report['max_step_ns']) / 1e9,
    maxLate: Number(report['max_late_ns']) / 1e9,
    budgetOverruns: Number(report['budget_overruns']),
    allocations: Number(report['allocations']),
  };
}

// The turn of a run there is now, whose and what, if any: never waits.
function turnOfRun(turns: unknown): [number, Turn] | undefined {
  const id = [0];
  const tick = sized(Tick);
  const said: unknown[] = [null];
  const status = turnsNext(turns, 0n, id, tick, said) as number;
  if (status !== Status.Ok) throw toldError(status, said[0]);
  return (tick as unknown as Turn).kind === TICK_REST ? undefined : [Number(id[0]), tick as never];
}

// A run of the activities of `components` (D-161). One set of turns for the whole run, run
// in a thread of CROM: its steps and transitions are taken as the core rings a socket the
// event loop watches, so a run holds no thread of the pool of libuv, whatever the program
// awaits meanwhile (D-168). Each step answers its own turn when it ends: an async one holds
// only its activity.
async function runTurns(components: Component[], options: RunComponentsOptions): Promise<ActivityReport[]> {
  const acts = components.flatMap((c) => c.pending().map((a): [Component, Activity] => [c, a]));
  for (const [c, a] of acts) a.ready(c.name);
  const codes = components.map((c) => c.transitionCode());
  const made: unknown[] = [null];
  check(turnsCreate(made));
  const turns = made[0];
  const owned: unknown[] = [];
  const usedUp = (): void => {
    for (const [c, a] of acts) c.usedUp(a);
  };
  try {
    acts.forEach(([, a], i) => check(activityTakeTurns(a.handle, a.stage(owned), turns, i + 1)));
    components.forEach((c, j) => {
      if (codes[j]) check(componentTakeTurns(c.handle, turns, acts.length + 1 + j));
      else check(componentOnTransition(c.handle, null, null));
    });
    if (options.handleSignals !== false) takeSignals();
  } catch (e) {
    turnsDestroy(turns);
    usedUp();
    throw e;
  } finally {
    for (const memory of owned.splice(0)) koffi.free(memory);
  }
  const inputs = acts.flatMap(([, a]) => a.inputs);
  const triggers = [...new Set(acts.flatMap(([, a]) => [...a.on, ...a.raises]))];
  for (const c of components) c.runs++;
  for (const i of inputs) i.runs++;
  for (const t of triggers) t.runs++;
  const room = Math.max(acts.length, 1);
  const reports = koffi.alloc(Report, room);
  koffi.encode(reports, Report, Array.from({ length: room }, () => sized(Report)), room);
  const handles = koffi.alloc('void *', components.length);
  koffi.encode(handles, 'void *', components.map((c) => c.handle), components.length);
  let thrown: unknown = undefined;
  const fail = (e: unknown): void => {
    if (thrown === undefined) thrown = e ?? new CromError(Status.Internal, 'a step failed with nothing thrown');
  };
  // The run ends the turns when it is over (what still waits is refused, next says STOP).
  const fd = [0];
  let watched: Watched | undefined;
  try {
    check(turnsWatch(turns, fd));
    watched = new Watched(fd[0]!);
    check(turnsStart(turns, handles, components.length, reports, room));
  } catch (e) {
    turnsDestroy(turns);
    watched?.close();
    for (const c of components) c.runs--;
    for (const i of inputs) i.runs--;
    for (const t of triggers) t.runs--;
    usedUp();
    koffi.free(handles);
    koffi.free(reports);
    throw e;
  }
  // What comes after the run is over is refused (Closed), and is no failure of it.
  const late = (e: unknown): boolean => e instanceof CromError && e.status === Status.Closed;
  // Answers a turn.
  const answer = (id: number, ok: boolean, stop: boolean): void => {
    try {
      check(turnsDone(turns, id, ok, stop));
    } catch (e) {
      if (!late(e)) fail(e);
    }
  };
  // A step or code for a transition that threw: the run ends, saying why.
  const failTurn = (id: number, e: unknown): void => {
    fail(e);
    const why = e instanceof Error ? e.message : String(e);
    try {
      check(turnsFail(turns, id, why === '' ? 'it threw' : why));
    } catch (again) {
      if (!late(again)) fail(again);
    }
  };
  const step = (id: number, a: Activity, tick: Turn): Promise<void> | undefined => {
    const cycle = new Cycle(tick, (name, start, end) => check(turnsTrace(turns, id, name, start, end)));
    for (const i of a.inputs) i.stepping++;
    const end = (ok: boolean): void => {
      cycle.end();
      for (const i of a.inputs) i.stepping--;
      answer(id, ok, cycle.stopped);
    };
    const threw = (e: unknown): void => {
      cycle.end();
      for (const i of a.inputs) i.stepping--;
      failTurn(id, e);
    };
    let result: unknown;
    try {
      // What it looks up in the transforms of its component is what its cycle took (8.25).
      result = stepOf.run(a.handle, () => a.step(cycle));
    } catch (e) {
      threw(e);
      return undefined;
    }
    if (!(result instanceof Promise)) {
      end(true);
      return undefined;
    }
    return result.then(() => end(true), threw);
  };
  const transition = (id: number, code: TransitionCode, tick: Turn): Promise<void> | undefined => {
    const failed = (e: unknown): void => failTurn(id, e);
    let result: unknown;
    try {
      result = code(TRANSITIONS[tick.stop] ?? 'unknown');
    } catch (e) {
      failed(e);
      return undefined;
    }
    if (!(result instanceof Promise)) {
      answer(id, result !== false, false);
      return undefined;
    }
    return result.then((accepted: unknown) => answer(id, accepted !== false, false), failed);
  };
  const inFlight = new Set<Promise<void>>();
  let refusal: unknown = undefined;
  try {
    try {
      for (;;) {
        const [id, tick] = await watched!.until(() => turnOfRun(turns));
        if (tick.kind === TICK_STOP) break;
        let job: Promise<void> | undefined;
        if (tick.kind === TICK_STEP && id >= 1 && id <= acts.length) job = step(id, acts[id - 1]![1], tick);
        else if (tick.kind === TICK_TRANSITION && codes[id - acts.length - 1]) {
          job = transition(id, codes[id - acts.length - 1]!, tick);
        } else if (tick.kind === TICK_STEP || tick.kind === TICK_TRANSITION) {
          answer(id, tick.kind === TICK_TRANSITION, false);
        }
        if (job) {
          inFlight.add(job);
          void job.then(() => inFlight.delete(job));
        }
      }
    } catch (e) {
      // A failure of the library: never silent, and the run ends with it.
      fail(e);
      turnsEnd(turns);
    }
    // Over: the thread of the run ended the turns as it returned, so this does not wait.
    const said: unknown[] = [null];
    const status = turnsJoin(turns, said) as number;
    if (status !== Status.Ok) refusal = toldError(status, said[0]);
    while (inFlight.size > 0) await Promise.all([...inFlight]);
  } finally {
    turnsDestroy(turns);
    // Only now: nothing rings it any more.
    watched!.close();
    for (const c of components) c.runs--;
    for (const i of inputs) i.runs--;
    for (const t of triggers) t.runs--;
    components.forEach((c, j) => {
      // The code of this run is not left to the next.
      if (codes[j] && c.handle) componentOnTransition(c.handle, null, null);
    });
    usedUp();
    koffi.free(handles);
  }
  const told = decodeList(reports, Report, acts.length);
  koffi.free(reports);
  if (thrown !== undefined) throw thrown;
  if (refusal !== undefined) throw refusal;
  return told.map((r, i) => ({ ...reportOf(r), component: acts[i]![0].name, activity: acts[i]![1].name }));
}

// The code of a component for its transitions: whether it accepts each.
type TransitionCode = (transition: string) => boolean | Promise<boolean>;

// Components not closed when the process ends: closed then, so that what they made in the
// domain (topics, services) goes with them, as it does in the other languages.
const open = new Set<Component>();
function closeAll(): void {
  // One still running (process.exit() in a step) is left: its cycle uses what it made.
  for (const component of [...open]) if (component.runs === 0) component.close();
}

/** A component of CROM: it connects to topics and runs cycles. What it makes is closed with
 * it, and it is closed when the process ends if it was not before. */
/** @internal What runs cycles: a component, or the process (handle null, D-124). */
interface RunOwner {
  handle: unknown;
  readonly name: string;
  runs: number;
}

// A run of `owner`: the body of Component.run and of run() for the process.
async function runOf(owner: RunOwner, process: boolean, options: RunOptions, step: Step): Promise<RunReport> {
  if (!process && !owner.handle) throw new CromError(Status.Closed, `${owner.name} is closed`);
  if (options.onNewData !== undefined || options.onRequest !== undefined) {
    throw new CromError(Status.Argument, 'onNewData and onRequest are of a run of a component, or of an activity');
  }
  const given = options.inputs ?? [];
  for (const i of given) if (!i.handle) throw new CromError(Status.Closed, `${i.topic} is closed`);
  for (const i of given) if (i.inWait()) throw new CromError(Status.WouldBlock, `${i.topic}: it waits for a message`);
  const schedule = scheduleOf(options);
  if (options.name !== undefined && (options.start !== undefined || options.onTransition !== undefined)) {
    throw new CromError(Status.Argument, `${options.name}: an activity follows the life cycle of the main run; start and onTransition are for it`);
  }
  if (options.start !== undefined) {
    if (!(options.start in STATES) || options.start === ('finalized' as string)) {
      throw new CromError(Status.Argument, `start: '${String(options.start)}' is unconfigured, inactive or active`);
    }
    schedule['start_state'] = STATES[options.start];
  }
  if (options.onTransition !== undefined && typeof options.onTransition !== 'function') {
    throw new CromError(Status.Argument, 'onTransition is not a function');
  }
  // Told of every transition only with code for them: otherwise the core makes them.
  schedule['managed'] = options.onTransition !== undefined;
  const cycleOut: unknown[] = [null];
  const named = options.name === undefined ? null : text(options.name, 'the name of the activity');
  // The process (D-124): its main cycles with no name, its activities with one.
  if (process) check(cycleCreateNamed(null, named, schedule, cycleOut));
  else if (named === null) check(cycleCreate(owner.handle, schedule, cycleOut));
  else check(cycleCreateNamed(owner.handle, named, schedule, cycleOut));
  const inputs = given.map((i) => i.handle);
  const bridgeOut: unknown[] = [null];
  check(bridgeStart(cycleOut[0], inputs.length ? inputs : null, inputs.length, bridgeOut));
  const bridge = bridgeOut[0];
  const fd = [0];
  let watched: Watched;
  try {
    check(bridgeWatch(bridge, fd));
    watched = new Watched(fd[0]!);
  } catch (e) {
    bridgeDestroy(bridge, null);
    throw e;
  }
  owner.runs++;
  for (const i of given) i.runs++;
  if (options.handleSignals !== false) takeSignals();
  let thrown: unknown = undefined;
  try {
    for (;;) {
      const tick = await watched.until(() => turnOf(bridge));
      if (tick.kind === TICK_STOP) break;
      if (tick.kind === TICK_REST || tick.kind === TICK_HELD) continue;
      if (tick.kind === TICK_TRANSITION) {
        let accepted = true;
        try {
          accepted = options.onTransition ? await options.onTransition(TRANSITIONS[tick.stop] ?? 'unknown') : true;
        } catch (e) {
          // A failure, not a refusal: the core runs the error processing, and the run ends
          // with it; the first one is thrown then.
          thrown = thrown ?? e;
          accepted = false;
          transitionFail(e instanceof Error ? `${e.name}: ${e.message}` : String(e));
        }
        check(bridgeDone(bridge, accepted, true));
        continue;
      }
      const cycle = new Cycle(tick, (name, start, end) => check(bridgeTrace(bridge, name, start, end)));
      for (const i of given) i.stepping++;
      try {
        await step(cycle);
        cycle.end();
        // A stop goes with the answer: no other step starts in between.
        check(bridgeDone(bridge, !cycle.stopped, false));
      } catch (e) {
        thrown = e;
        cycle.end();
        check(bridgeDone(bridge, false, false));
      } finally {
        cycle.end();
        for (const i of given) i.stepping--;
      }
    }
  } catch (e) {
    // What ends the run without being of its step (an error of the library): never silent.
    thrown = thrown ?? e;
  } finally {
    owner.runs--;
    for (const i of given) i.runs--;
    const report = sized(Report) as Record<string, number>;
    bridgeDestroy(bridge, report);
    watched!.close();
    if (thrown === undefined) {
      // eslint-disable-next-line no-unsafe-finally
      return reportOf(report);
    }
  }
  throw thrown;
}

// The messages of a type as CDR bytes, header included (D-94, D-125): what a bridge or a
// recorder moves without looking inside. The core checks the type and refuses bytes that do
// not start with a little-endian CDR header (D-163).
class Bytes extends Codec<Uint8Array> {
  constructor(type: string, hash: string) {
    super(type, hash, [], {});
  }

  override encode(message: Uint8Array): Uint8Array {
    if (!(message instanceof Uint8Array)) throw new CromError(Status.Argument, 'a generic output publishes bytes (Uint8Array)');
    return message;
  }

  override decode(data: Uint8Array): Uint8Array {
    return data;
  }
}

/** A CROM component, visible in the ROS graph as a node. */
export class Component {
  /** @internal */ handle: unknown;
  // The name the core said last: what is shown once it is closed.
  private known: string;
  private readonly made: { close(): void }[] = [];
  /** @internal */ runs = 0;
  // Its activities not run yet, in the order they were made (D-161).
  private readonly activities: Activity[] = [];
  // Its declared schedule (D-174), one of the above, until a run takes it.
  private declared: Activity | undefined;
  private onTransitionCode: TransitionCode | undefined;

  /** In the domain of the environment (ROS_DOMAIN_ID, CROM_SHM_DIR). */
  constructor(name: string, namespace?: string) {
    const out: unknown[] = [null];
    check(componentCreate(text(name, 'name'), namespace === undefined ? null : text(namespace, 'namespace'), out));
    this.handle = out[0];
    this.known = name;
    if (open.size === 0) process.once('exit', closeAll);
    open.add(this);
  }

  /** Its name, as the core says once its arguments are applied (`__node:=`). */
  get name(): string {
    if (this.handle) this.known = componentName(this.handle) as string;
    return this.known;
  }

  /** How many times the system reached another mode (D-121), to compare with an earlier look
   * outside a cycle; a step reads `cycle.modeChanged`. */
  get modeEpoch(): number {
    if (!this.handle) throw new CromError(Status.Closed, `${this.known} is closed`);
    return Number(componentModeEpoch(this.handle));
  }

  /** Answers what was asked about its parameters from outside, and applies the changes asked
   * for: its runs do it between steps; a program with a loop of its own calls it there. */
  serveParameters(): void {
    if (!this.handle) throw new CromError(Status.Closed, `${this.known} is closed`);
    check(componentServeParameters(this.handle));
  }

  /** Whether a value for parameter `name` was given from outside when the program started
   * (`-p name:=value` or a parameter file), declared or not. */
  paramGiven(name: string): boolean {
    if (!this.handle) throw new CromError(Status.Closed, `${this.known} is closed`);
    const given = [false];
    check(paramGiven(this.handle, text(name, 'the name of the parameter'), given));
    return given[0] === true;
  }

  private keep<T extends { close(): void }>(thing: T): T {
    this.made.push(thing);
    return thing;
  }

  /**
   * Connects to a typed topic for reading. The topic can be opened before a writer exists.
   *
   * @param topic - Topic name resolved in the component's namespace.
   * @param rosType - Installed ROS type name, such as `std_msgs/msg/String`.
   * @param options - Settings that override the core's connection defaults.
   * @returns The input owned by this component.
   * @throws {@link CromError} if the name or type is invalid or the topic type differs.
   */
  connectIn<K extends string>(topic: string, rosType: K, options?: Options): In<MessageOf<K>> {
    const codec = message(rosType);
    const out: unknown[] = [null];
    check(connectIn(this.handle, text(topic, 'topic'), text(rosType, 'type'), cOptions(options), out));
    return this.keep(new In(out[0], topic, codec));
  }

  /**
   * Connects to a typed topic for writing. Each writer on a topic has its own output.
   *
   * @param topic - Topic name resolved in the component's namespace.
   * @param rosType - Installed ROS type name for the values to publish.
   * @param options - Settings such as capacity, history and whether the topic can grow.
   * @returns The output owned by this component.
   * @throws {@link CromError} if the name or type is invalid or the topic type differs.
   */
  connectOut<K extends string>(topic: string, rosType: K, options?: Options): Out<MessageOf<K>> {
    const codec = message(rosType);
    const out: unknown[] = [null];
    check(connectOut(this.handle, text(topic, 'topic'), text(rosType, 'type'), cOptions(options), out));
    return this.keep(new Out(out[0], topic, codec));
  }

  /** Reads `topic` by the name of its type: its messages come as CDR bytes, header
   * included. What a bridge or a recorder needs; the type must be installed. */
  connectInGeneric(topic: string, rosType: string, options?: Options): In<Uint8Array> {
    const codec = new Bytes(rosType, message(rosType).hash);
    const out: unknown[] = [null];
    check(connectIn(this.handle, text(topic, 'topic'), text(rosType, 'type'), cOptions(options), out));
    return this.keep(new In(out[0], topic, codec));
  }

  /** Writes `topic` by the name of its type: it publishes CDR bytes, header included. */
  connectOutGeneric(topic: string, rosType: string, options?: Options): Out<Uint8Array> {
    const codec = new Bytes(rosType, message(rosType).hash);
    const out: unknown[] = [null];
    check(connectOut(this.handle, text(topic, 'topic'), text(rosType, 'type'), cOptions(options), out));
    return this.keep(new Out(out[0], topic, codec));
  }

  /** Serves service `name` of type `srvType` (`example_interfaces/srv/AddTwoInts`). */
  serve<K extends string>(name: string, srvType: K): Server<RequestOf<K>, ResponseOf<K>> {
    const [request, response] = serviceCodecs(srvType);
    return this.keep(new Server(this.handle, text(name, 'name'), text(srvType, 'type'), request, response));
  }

  /** Asks service `name` of type `srvType`; `options.history` is how many of its requests
   * wait for the server (its server loses the older ones, and tells it, D-171). */
  client<K extends string>(name: string, srvType: K, options?: Options): Client<RequestOf<K>, ResponseOf<K>> {
    const [request, response] = serviceCodecs(srvType);
    const out: unknown[] = [null];
    check(clientCreate(this.handle, text(name, 'name'), text(srvType, 'type'), cOptions(options), out));
    return this.keep(new Client(out[0], text(name, 'name'), request, response));
  }

  /** Declares parameter `name`; its value is `defaultValue` unless one was given from
   * outside (`--ros-args -p name:=value`). The default fixes its type: a boolean, a bigint
   * (integer), a number (double), a string, a Uint8Array, or an array of one of those. */
  param(name: string, defaultValue: unknown, options: ParamOptions = {}): Param {
    return this.keep(new Param(this.handle, text(name, 'the name of the parameter'), defaultValue, options));
  }

  /** The names of the parameters declared so far, in order (D-146). */
  paramNames(): string[] {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    return paramNames(this.handle);
  }

  /** Every parameter declared so far with its value now, by name: the whole configuration of
   * the component, to show it, save it or sign it. */
  paramValues(): Record<string, ParamValue> {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    return paramValues(this.handle);
  }

  /** Refuses from now on every change of a parameter, from outside or from inside, saying
   * `reason`: what a system whose configuration was checked does before it moves. They are
   * still read, and new ones declared. */
  freezeParameters(reason: string): void {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    freezeParameters(this.handle, text(reason, 'the reason'));
  }

  /** Lets the parameters change again. */
  unfreezeParameters(): void {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    freezeParameters(this.handle, null);
  }

  /** Says `message` as the component, at `level`: on the standard error in the format of
   * ROS 2, and on /rosout. Text is taken as it is (a NUL shows as a space). It never waits
   * for the console: the line goes into its queue, which a thread of CROM writes (D-186).
   * In a step, say things with it: never with `console.log` or `process.stderr`, which wait
   * for the console. */
  log(level: LogLevel, message: string): void {
    if (!(level in LOG_LEVELS)) throw new CromError(Status.Argument, `log: '${String(level)}' is not a level`);
    if (typeof message !== 'string') throw new CromError(Status.Argument, 'log: the message is not a string');
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    const bytes = new TextEncoder().encode(message);
    check(logN(this.handle, LOG_LEVELS[level], bytes, bytes.length));
  }

  /** Writes a log message at Debug severity. */
  debug(message: string): void {
    this.log('debug', message);
  }

  /** Writes an informational log message. */
  info(message: string): void {
    this.log('info', message);
  }

  /** Writes a warning log message. */
  warn(message: string): void {
    this.log('warn', message);
  }

  /** Writes an error log message. */
  error(message: string): void {
    this.log('error', message);
  }

  /** Writes a fatal-severity log message. */
  fatal(message: string): void {
    this.log('fatal', message);
  }

  /** The transforms between frames, kept up to date by the cycles of this component. */
  tf(): Tf {
    return this.keep(new Tf(this.handle));
  }

  /** What tells where frames are. Its outputs take `options`: capacity, fixed, readers, local,
   * integrity, validFor; depth and durability are those of TF. Fixed, a real-time reader of
   * /tf reads it wait-free (D-177). */
  tfBroadcaster(options?: Options): TfBroadcaster {
    const c = cOptions(options);
    const out: unknown[] = [null];
    check(broadcasterCreate(this.handle, c, out));
    return this.keep(new TfBroadcaster(out[0]));
  }

  /** The modes of the system (of `machine`, or of this one): made before it runs. */
  modes(machine?: string): Modes {
    return this.keep(new Modes(this.handle, machine));
  }

  /** The live component `node` (its full name) of its domain: its life cycle and its
   * cycles, as `crom ps` reads them. Outside a step. */
  observe(node: string): ComponentView {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    return observe(this.handle, node);
  }

  /** What `crom <what> --json` says of its domain, read (D-125): `'ps'`, `'graph'`, `'topic
   * list'`, `'topic info'` (of the topic `argument`), `'clock'`, `'lifecycle list'`,
   * `'lifecycle get'` (of the component `argument`), `'node list'`, `'service list'`, `'action list'`
   * (with where each comes from: crom or ros2), `'mode'`, `'mode log'`, `'audit'` and `'blackbox'`
   * (how far back in `argument`), `'blackbox incidents'`, `'blackbox show'` (an incident), `'trace stats'` and `'trace spans'` (how long to follow). `'param
   * describe'` asks the node: `Manager.systemView`. The other machines are asked: outside a step. */
  systemView<K extends keyof SystemAnswers>(what: K, argument?: string): SystemAnswers[K] {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    return systemViewOf(this.handle, what, argument);
  }

  /** `crom top --json` of its domain, look after look (D-125). */
  systemWatch(): SystemWatch {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    return this.keep(new SystemWatch(this.handle));
  }

  /** A topic looked at again and again without subscribing, as `crom top` does. */
  topicWatch(topic: string): TopicWatch {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    return this.keep(new TopicWatch(this.handle, topic));
  }

  /** Asks other components without waiting, each to answer within `timeout` seconds. Made
   * before it runs: it has a thread of its own. */
  manager(timeout = 5): Manager {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    return this.keep(new Manager(this.handle, timeout));
  }

  /** Serves action `name` of type `actionType` (`example_interfaces/action/Fibonacci`),
   * one goal at a time. */
  serveAction<K extends string>(
    name: string,
    actionType: K,
    options: ServeActionOptions<GoalOf<K>> = {},
  ): ActionServer<GoalOf<K>, ResultOf<K>, FeedbackOf<K>> {
    return this.keep(new ActionServer(this.handle, text(name, 'name'), text(actionType, 'type'), actionCodecs(actionType), options));
  }

  /** Serves action `name` of type `actionType`, several goals at once. */
  serveActionGoals<K extends string>(name: string, actionType: K): GoalsServer<GoalOf<K>, ResultOf<K>, FeedbackOf<K>> {
    return this.keep(new GoalsServer(this.handle, text(name, 'name'), text(actionType, 'type'), actionCodecs(actionType)));
  }

  /** Asks action `name` of type `actionType`. */
  actionClient<K extends string>(name: string, actionType: K): ActionClient<GoalOf<K>, ResultOf<K>, FeedbackOf<K>> {
    return this.keep(new ActionClient(this.handle, text(name, 'name'), text(actionType, 'type'), actionCodecs(actionType)));
  }

  /** Runs the schedule this component declared (`schedule()`, D-174) until it ends, and
   * resolves to its report: the run of `run(component)` with this component alone, whose
   * options it takes (`{ handleSignals: false }`).
   *
   * Given options and a step, runs `step` at `options.hz` until a step stops it
   * (`cycle.stop()`), the cycles given are done, or the component is shut down. The step runs
   * in the thread of Node; it may be `async`, and the next cycle waits for it. What it throws
   * ends the run and leaves here. */
  async run(options?: RunComponentsOptions): Promise<RunReport>;
  async run(options: RunOptions, step: (cycle: Cycle) => void | Promise<void>): Promise<RunReport>;
  async run(options?: RunOptions | RunComponentsOptions, step?: (cycle: Cycle) => void | Promise<void>): Promise<RunReport> {
    if (step !== undefined) {
      if (options === undefined || typeof step !== 'function') {
        throw new CromError(Status.Argument, 'run() takes options and a step, or nothing to run what schedule() declared');
      }
      const given = options as RunOptions;
      if (given.onNewData !== undefined || given.onRequest !== undefined) return this.runWoken(given, step);
      if (given.atMost !== undefined) {
        throw new CromError(Status.Argument, 'atMost is of what wakes a step besides its clock: onNewData or onRequest');
      }
      return runOf(this, false, given, step);
    }
    const given = (options ?? {}) as RunComponentsOptions;
    knownOptions(given, RUN_COMPONENTS_KEYS, 'run');
    if (given.handleSignals !== undefined && typeof given.handleSignals !== 'boolean') {
      throw new CromError(Status.Argument, 'handleSignals is true or false');
    }
    if (!this.declared || !this.declared.handle) {
      throw new CromError(Status.Argument, `component ${this.name} declares no schedule: schedule(...) in its constructor, or run(component) for its activities`);
    }
    const [report] = await runTurns([this], given);
    this.declared = undefined;
    return report!;
  }

  // A step given to run() that wakes on its inputs or servers too: an activity of one step
  // with the component's name, run alone (D-161, D-167), as in every language.
  private async runWoken(options: RunOptions, step: Step): Promise<RunReport> {
    knownOptions(options, RUN_KEYS, 'run');
    if (options.name !== undefined) {
      throw new CromError(Status.Argument, `${options.name}: an activity woken by data or requests is made with activity()`);
    }
    if (this.declared) throw new CromError(Status.Argument, `component ${this.name} already declares its schedule`);
    if (options.handleSignals !== undefined && typeof options.handleSignals !== 'boolean') {
      throw new CromError(Status.Argument, 'handleSignals is true or false');
    }
    const { name: _name, start, onTransition, handleSignals, ...schedule } = options;
    if (start !== undefined) this.startIn(start);
    const code = this.onTransitionCode;
    if (onTransition !== undefined) this.setOnTransition(onTransition);
    try {
      this.declared = this.makeActivity(null, schedule as ScheduleOptions, step, SCHEDULE_KEYS);
      const [report] = await runTurns([this], { handleSignals });
      return report!;
    } finally {
      this.declared = undefined;
      this.onTransitionCode = code;
    }
  }

  /** An activity of this component (D-161): `step(cycle)` and when it runs. `name` (letters,
   * digits and '_') is its line in `crom ps` (`/component:name`). The component keeps it, and
   * `run(component)` runs every activity it made, each in a thread of CROM that hands its steps
   * to the thread of Node. A step may be async: it holds only its own activity.
   *
   *     this.activity('count', { hz: 10 }, (c) => this.count(c));
   *     this.activity('listen', { onNewData: [chatter] }, () => this.listen());
   */
  activity(name: string, options: ActivityOptions, step: Step): Activity {
    return this.makeActivity(text(name, 'the name of the activity'), options, step, ACTIVITY_KEYS);
  }

  /** How this component runs when it runs in one way (D-174): when, with what an activity
   * takes, and its step, by default its method `step(cycle)`. Said in its constructor after
   * its ports. It is the component's one cycle, which also makes its transitions: `run()` runs it, and
   * `run(a, b, c)` runs several components, each with its schedule. A component that also has
   * activities is refused by the run: its step is then one more activity.
   *
   *     this.chatter = this.connectIn('std_msgs/msg/String', '/chatter');
   *     this.schedule({ onNewData: [this.chatter] });   // or { hz: 2 }, { onRequest: [this.sum] }
   */
  schedule(options: ScheduleOptions, step?: Step): Activity {
    const own = step ?? (this as { step?: unknown }).step;
    if (typeof own !== 'function') {
      throw new CromError(Status.Argument, `component ${this.name}: its schedule needs its step, a method step(cycle) or a function`);
    }
    const made = this.makeActivity(null, options, (cycle) => (own as Step).call(this, cycle), SCHEDULE_KEYS);
    this.declared = made;
    return made;
  }

  // An activity called `named`, or the schedule of the component (null, D-174).
  private makeActivity(named: string | null, options: ScheduleOptions, step: Step, keys: Set<string>): Activity {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    const what = named === null ? `the schedule of ${this.name}` : `activity ${named}`;
    knownOptions(options, keys, what);
    if (typeof step !== 'function') throw new CromError(Status.Argument, `${what}: the step is not a function`);
    const isIn = (x: unknown): x is AnyIn => x instanceof In;
    const isOut = (x: unknown): x is AnyOut => x instanceof Out;
    const isServer = (x: unknown): x is Server | ActionServer | GoalsServer =>
      x instanceof Server || x instanceof ActionServer || x instanceof GoalsServer;
    const isTrigger = (x: unknown): x is Trigger => x instanceof Trigger;
    const inputs = listOf(options.inputs, 'inputs', isIn, 'inputs (In)');
    const outputs = listOf(options.outputs, 'outputs', isOut, 'outputs (Out)');
    const onNewData = listOf(options.onNewData, 'onNewData', isIn, 'inputs (In)');
    const onRequest = listOf(options.onRequest, 'onRequest', isServer, 'servers (Server, ActionServer, GoalsServer)');
    const on = listOf(options.on, 'on', isTrigger, 'triggers (Component.trigger)');
    const raises = listOf(options.raises, 'raises', isTrigger, 'triggers (Component.trigger)');
    const dataOf = listOf(options.onNewDataOf, 'onNewDataOf', isIn, 'inputs (In)');
    const isText = (x: unknown): x is string => typeof x === 'string';
    const topics = listOf(options.onTopics, 'onTopics', isText, 'topics (names)').map((t) => text(t, 'a topic'));
    for (const i of dataOf) if (!i.handle) throw new CromError(Status.Closed, `${i.topic} is closed`);
    for (const t of [...on, ...raises]) {
      if (t.component !== this) throw new CromError(Status.Argument, `${what}: trigger ${t.name} is of another component`);
    }
    let flags = 0;
    if (onNewData.length) flags |= RUN_ON_NEW_DATA;
    if (onRequest.length) flags |= RUN_ON_REQUEST;
    const woken = flags !== 0 || on.length > 0 || dataOf.length > 0 || topics.length > 0;
    const schedule = activitySchedule(options, woken, flags);
    if (options.lifecycleServices !== undefined) {
      if (typeof options.lifecycleServices !== 'boolean') throw new CromError(Status.Argument, 'lifecycleServices is true or false');
      schedule['lifecycle_services'] = options.lifecycleServices ? LIFECYCLE_SERVICES_OFFERED : LIFECYCLE_SERVICES_NOT_OFFERED;
      check(scheduleCheck(schedule));
    }
    // What it is woken by is its own too: an input once, whatever list names it.
    const ports: [number, Ported][] = [
      ...[...new Set([...inputs, ...onNewData])].map((i): [number, Ported] => [PORT_IN, i]),
      ...outputs.map((o): [number, Ported] => [PORT_OUT, o]),
      ...onRequest.map((r): [number, Ported] => [
        r instanceof Server ? PORT_SERVER : r instanceof GoalsServer ? PORT_GOALS_SERVER : PORT_ACTION_SERVER,
        r,
      ]),
    ];
    const out: unknown[] = [null];
    if (named === null) check(componentSchedule(this.handle, schedule, null, out));
    else check(activityCreate(this.handle, named, schedule, null, out));
    // Told what else wakes it before its step (D-162); a refusal lets the activity go.
    try {
      if (dataOf.length) check(activityOnNewDataOf(out[0], dataOf.map((i) => i.handle), dataOf.length));
      if (topics.length) check(activityOnTopics(out[0], topics, topics.length));
    } catch (e) {
      activityDestroy(out[0]);
      throw e;
    }
    const made = this.keep(new Activity(out[0], named ?? this.name, step, ports, on, raises, dataOf));
    this.activities.push(made);
    return made;
  }

  /** A trigger of this component (D-161), called `name`: an activity whose `raises` names it
   * raises it in its step (`trigger.raise()`), and those whose `on` names it run at once. */
  trigger(name: string): Trigger {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    const named = text(name, 'the name of the trigger');
    const out: unknown[] = [null];
    check(componentTrigger(this.handle, named, out));
    return this.keep(new Trigger(this, out[0], named));
  }

  /** The state `run(component)` starts it in: 'active' unless said; one that starts
   * 'unconfigured' or 'inactive' waits to be taken further (`crom lifecycle set`). */
  startIn(state: Exclude<State, 'finalized'>): void {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    if (!(state in STATES) || state === ('finalized' as string)) {
      throw new CromError(Status.Argument, `startIn: '${String(state)}' is unconfigured, inactive or active`);
    }
    check(componentStartIn(this.handle, STATES[state]));
  }

  /** Its code for each transition in `run(component)`: whether it accepts it; it may be
   * async. `undefined` takes it away. Without it, a method `onTransition(transition)` of a
   * class that extends Component is used, if it has one; otherwise they are simply made. */
  setOnTransition(code: TransitionCode | undefined): void {
    if (code !== undefined && typeof code !== 'function') throw new CromError(Status.Argument, 'onTransition is not a function');
    this.onTransitionCode = code;
  }

  /** @internal Its code for the transitions of a run, if any. */
  transitionCode(): TransitionCode | undefined {
    if (this.onTransitionCode) return this.onTransitionCode;
    const own = (this as { onTransition?: unknown }).onTransition;
    return typeof own === 'function' ? (t: string) => own.call(this, t) as boolean | Promise<boolean> : undefined;
  }

  /** @internal Its activities a run takes: those not closed. */
  pending(): Activity[] {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    return this.activities.filter((a) => a.handle);
  }

  /** @internal An activity a run took: it does not run again. */
  usedUp(activity: Activity): void {
    const at = this.activities.indexOf(activity);
    if (at >= 0) this.activities.splice(at, 1);
    activity.close();
  }

  /** Makes the life cycle of `leader` its own too: components of one process configured,
   * activated and shut down as one. Its runs then follow where the main run of the leader
   * takes it. Before it runs. Its code for the transitions goes in the leader's
   * `onTransition` (no thread of CROM calls JavaScript, D-120). */
  follow(leader: Component): void {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    if (!(leader instanceof Component)) throw new CromError(Status.Argument, 'a component follows a Component');
    if (!leader.handle) throw new CromError(Status.Closed, `${leader.name} is closed`);
    check(componentFollow(this.handle, leader.handle));
  }

  /** Where it is in its life: what its cycles last made of it (unconfigured before they
   * start), or those of the component it follows. */
  get state(): State {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    const out = [0];
    check(componentState(this.handle, out));
    const found = (Object.keys(STATES) as State[]).find((s) => STATES[s] === out[0]);
    if (!found) throw new CromError(Status.Internal, `${this.name}: state ${out[0]} is not known`);
    return found;
  }

  /** Makes a transition of its life cycle by hand, with `onTransition` as its code; without it,
   * the component's own (setOnTransition, or the onTransition of its class). Before a run (which then goes on from where they left it), for programs without
   * cycles, and for tests. Whether it was made: not if it does not start from the state it is
   * in, nor if the code refuses it going up. The code runs at once, here: it cannot be async.
   * Refused while a run drives it. */
  transition(name: Transition, onTransition?: (transition: string) => boolean): boolean {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    if (!(name in ASKED)) throw new CromError(Status.Argument, `'${String(name)}' is not a transition`);
    if (onTransition !== undefined && typeof onTransition !== 'function') {
      throw new CromError(Status.Argument, 'onTransition is not a function');
    }
    let thrown: unknown = undefined;
    const given = onTransition ?? this.transitionCode();
    // Called back in this thread, while the call below lasts: no thread of CROM calls it.
    const code = given
      ? koffi.register((_context: unknown, transition: number) => {
          try {
            const accepted: unknown = given(TRANSITIONS[transition] ?? 'unknown');
            if (accepted instanceof Promise) throw new CromError(Status.Argument, 'onTransition of transition() cannot be async');
            return accepted !== false;
          } catch (e) {
            // A failure, not a refusal: said to the core, and thrown here after.
            if (thrown === undefined) thrown = e;
            transitionFail(e instanceof Error ? `${e.name}: ${e.message}` : String(e));
            return false;
          }
        }, koffi.pointer(TransitionFn))
      : null;
    // Its code for this call, given or its own (outside a run the core holds none of it).
    const made = [false];
    let status: number;
    try {
      status = componentTransition(this.handle, ASKED[name], code, null, made);
    } finally {
      if (code) koffi.unregister(code);
    }
    if (thrown !== undefined) throw thrown;
    check(status);
    return made[0] === true;
  }

  /** Closes what it made and lets go of it. */
  close(): void {
    if (this.runs > 0) throw new CromError(Status.WouldBlock, `${this.name}: closed while it runs`);
    for (const thing of this.made.splice(0).reverse()) thing.close();
    if (this.handle) componentDestroy(this.handle);
    this.handle = null;
    open.delete(this);
    if (open.size === 0) process.off('exit', closeAll);
  }
}

// The component of the process (D-124): what run() and now() use without a component.
const processOwner: RunOwner = { handle: null, name: 'the process', runs: 0 };
const nowNs = lib.func('int crom_now_ns(void *, _Out_ int64_t *)');

/** Runs `step` as `component.run()` does, but without a component: of the component of the
 * process (D-124), for a program that takes from CROM a schedule, a deadline, reactions and
 * `crom ps` and nothing else. That component is called as the program (its script) and ROS 2
 * does not see it; CROM does. Without `name` it is its main run, which drives its life cycle
 * (`start`, `onTransition`); with one, an activity that follows it. */
export function run(options: RunOptions, step: Step): Promise<RunReport>;
/** Runs every activity of `components` (D-161), each in a thread of CROM that hands its steps
 * to the thread of Node, until one of them ends (the others end with it), or until SIGINT or
 * SIGTERM. It drives the life cycle of each component, from `startIn` and with its code for
 * the transitions. Resolves to one report per activity, in the order they were made, the
 * components in the order given. What a step throws ends the run and rejects, once
 * everything stopped. The run uses the activities up. Options may come last. Arrays of
 * components may be given among them (D-179).
 *
 *     await run(node);
 *     await run(sensors, controller, { handleSignals: false });
 *     await run(loggers, controller);   // an array of components, and one more
 */
export function run(...components: (Component | Component[])[]): Promise<ActivityReport[]>;
export function run(...args: [...(Component | Component[])[], RunComponentsOptions]): Promise<ActivityReport[]>;
export function run(...args: unknown[]): Promise<RunReport | ActivityReport[]> {
  if (args[0] instanceof Component || Array.isArray(args[0])) return runComponents(args);
  if (args.length !== 2 || typeof args[1] !== 'function') {
    return Promise.reject(new CromError(Status.Argument, 'run() takes components (and options last), or options and a step'));
  }
  return runOf(processOwner, true, args[0] as RunOptions, args[1] as Step);
}

const RUN_COMPONENTS_KEYS = new Set(['handleSignals']);

// The arguments of run(...components), checked.
async function runComponents(args: unknown[]): Promise<ActivityReport[]> {
  // Arrays of components among them, mixed, as one list (D-179).
  const given = args.flatMap((each) => (Array.isArray(each) ? (each as unknown[]) : [each]));
  let options: RunComponentsOptions = {};
  const last = given[given.length - 1];
  if (!(last instanceof Component) && !Array.isArray(args[args.length - 1])) {
    if (typeof last !== 'object' || last === null) throw new CromError(Status.Argument, 'run() takes components, and options last');
    for (const key of Object.keys(last)) {
      if (!RUN_COMPONENTS_KEYS.has(key)) throw new CromError(Status.Argument, `run: unknown option '${key}'`);
    }
    options = given.pop() as RunComponentsOptions;
    if (options.handleSignals !== undefined && typeof options.handleSignals !== 'boolean') {
      throw new CromError(Status.Argument, 'handleSignals is true or false');
    }
  }
  for (const c of given) {
    if (!(c instanceof Component)) throw new CromError(Status.Argument, 'run() takes components or arrays of them, and options last');
  }
  if (given.length === 0) throw new CromError(Status.Argument, 'run() takes components: none was given');
  const components = given as Component[];
  if (new Set(components).size !== components.length) throw new CromError(Status.Argument, 'a component is given twice to one run');
  return runTurns(components, options);
}

/** What time it is by the clock of the domain, in nanoseconds since 1970, for a program
 * without a component (D-124). Inside a step, `cycle.nowNs`. */
export function now(): bigint {
  const out = [0n];
  check(nowNs(null, out));
  return BigInt(out[0] as number | bigint);
}

/** Says `message` at `level` as the component of the process (D-124), for a program without a
 * component of its own: a step of an activity of `run(options, step)`, a callback, the script.
 * On the standard error in the format of ROS 2 and in the black box (not on /rosout: the
 * component of the process is out of the graph of ROS 2). It never waits for the console
 * (D-186). */
export function log(level: LogLevel, message: string): void {
  if (!(level in LOG_LEVELS)) throw new CromError(Status.Argument, `log: '${String(level)}' is not a level`);
  if (typeof message !== 'string') throw new CromError(Status.Argument, 'log: the message is not a string');
  const bytes = new TextEncoder().encode(message);
  check(logN(null, LOG_LEVELS[level], bytes, bytes.length));
}

/** Says a debug message as the process; see `log`. */
export function debug(message: string): void {
  log('debug', message);
}

/** Says an informational message as the process; see `log`. */
export function info(message: string): void {
  log('info', message);
}

/** Says a warning as the process; see `log`. */
export function warn(message: string): void {
  log('warn', message);
}

/** Says an error as the process; see `log`. */
export function error(message: string): void {
  log('error', message);
}

/** Says a fatal-severity message as the process; see `log`. */
export function fatal(message: string): void {
  log('fatal', message);
}

export { CromError, Status };

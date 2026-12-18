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
  type Codec,
  type Draft,
  type FeedbackOf,
  type GoalOf,
  type Message,
  type MessageOf,
  type RequestOf,
  type ResponseOf,
  type ResultOf,
} from '@crom/types';
import { check, copied, koffi, lib, text, toldError } from './lib.ts';
import { message } from './messages.ts';
import { Client, SERVICE_LAYOUT, Server } from './service.ts';
import { ActionClient, ActionServer, type ActionCodecs, type ServeActionOptions } from './action.ts';
import { Param, PARAM_LAYOUT, type ParamOptions } from './param.ts';
import { Tf, TfBroadcaster, TF_LAYOUT } from './tf.ts';
import { REMOTE_LAYOUT } from './remote.ts';
import { Modes, MODES_LAYOUT } from './modes.ts';
import {
  Manager,
  observe,
  OBSERVE_LAYOUT,
  systemView,
  SystemWatch,
  TopicWatch,
  type ComponentView,
  type SystemAnswers,
} from './observe.ts';

const Schedule = koffi.struct('crom_schedule_t', {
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
});
const Tick = koffi.struct('crom_tick_t', {
  kind: 'int32_t',
  stop: 'int32_t',
  cycle: 'uint64_t',
  now_ns: 'int64_t',
  late_ns: 'int64_t',
  time_reset: 'int32_t',
  mode_changed: 'int32_t',
});
const Report = koffi.struct('crom_run_report_t', {
  stop: 'int32_t',
  steps: 'uint64_t',
  held: 'uint64_t',
  deadline_misses: 'uint64_t',
  skipped: 'uint64_t',
  max_step_ns: 'int64_t',
  max_late_ns: 'int64_t',
  realtime_priority: 'int32_t',
  budget_overruns: 'uint64_t',
});
const SampleInfo = koffi.struct('crom_sample_info_t', { seq: 'uint64_t', stamp_ns: 'int64_t', writer: 'uint64_t' });

/** The layout of each struct this package hands to the library: checked against the header. */
export const LAYOUT: Record<string, unknown> = {
  crom_schedule_t: Schedule,
  crom_tick_t: Tick,
  crom_run_report_t: Report,
  crom_sample_info_t: SampleInfo,
  ...SERVICE_LAYOUT,
  ...PARAM_LAYOUT,
  ...TF_LAYOUT,
  ...REMOTE_LAYOUT,
  ...OBSERVE_LAYOUT,
  ...MODES_LAYOUT,
};

const componentCreate = lib.func('int crom_component_create(const char *, const char *, _Out_ void **)');
const componentDestroy = lib.func('void crom_component_destroy(void *)');
const TransitionFn = koffi.proto('bool crom_on_transition_t(void *context, int32_t transition)');
const componentTransition = lib.func(
  'int crom_component_transition(void *, int32_t, crom_on_transition_t *, void *, _Out_ bool *)',
);
const componentState = lib.func('int crom_component_state(void *, _Out_ int32_t *)');
const componentFollow = lib.func('int crom_component_follow(void *, void *)');
const transitionFail = lib.func('int crom_transition_fail(const char *)');
const connectIn = lib.func('int crom_connect_in(void *, const char *, const char *, void *, _Out_ void **)');
const connectOut = lib.func('int crom_connect_out(void *, const char *, const char *, void *, _Out_ void **)');
const inDestroy = lib.func('void crom_in_destroy(void *)');
const outDestroy = lib.func('void crom_out_destroy(void *)');
const inUpdated = lib.func('int crom_in_updated(void *, _Out_ bool *)');
const inLatest = lib.func('int crom_in_latest(void *, _Out_ void **, _Out_ size_t *, _Out_ crom_sample_info_t *, _Out_ bool *)');
const inRemap = lib.func('int crom_in_remap(void *, const char *, int64_t, _Out_ bool *)');
const outRemap = lib.func('int crom_out_remap(void *, const char *)');
const REMAP_AT_ONCE = -1n;
const inTake = lib.func('int crom_in_take(void *, _Out_ void **, _Out_ size_t *, _Out_ crom_sample_info_t *, _Out_ bool *)');
const outSet = lib.func('int crom_out_set(void *, const uint8_t *, size_t, void *)');
const scheduleHz = lib.func('int crom_schedule_hz(double, _Out_ crom_schedule_t *)');
const cycleCreate = lib.func('int crom_cycle_create(void *, const crom_schedule_t *, _Out_ void **)');
const cycleCreateNamed = lib.func('int crom_cycle_create_named(void *, const char *, const crom_schedule_t *, _Out_ void **)');
const bridgeStart = lib.func('int crom_bridge_start(void *, void **, size_t, _Out_ void **)');
const bridgeNext = lib.func('int crom_bridge_next(void *, int64_t, _Out_ crom_tick_t *, _Out_ void **)');
const bridgeDone = lib.func('int crom_bridge_done(void *, bool, bool)');
const bridgeStop = lib.func('int crom_bridge_stop(void *)');
const bridgeDestroy = lib.func('void crom_bridge_destroy(void *, _Out_ crom_run_report_t *)');

const TICK_STEP = 0;
const TICK_HELD = 1;
const TICK_STOP = 2;
const TICK_TRANSITION = 3;
const TICK_REST = 4;
const WAIT_FOREVER = 9223372036854775807n;
const STOPS = ['step', 'shutdown', 'max_cycles', 'finalized', 'deadline_missed', 'stale_input', 'together', 'stuck'];
const TRANSITIONS: Record<number, string> = { 1: 'configure', 2: 'cleanup', 3: 'activate', 4: 'deactivate', 5: 'shutdown', 60: 'error' };
/** Where a component is in its life. */
export type State = 'unconfigured' | 'inactive' | 'active' | 'finalized';
const STATES: Record<State, number> = { unconfigured: 1, inactive: 2, active: 3, finalized: 4 };
/** A transition asked from outside (`crom lifecycle set`) or by hand. */
export type Transition = 'configure' | 'cleanup' | 'activate' | 'deactivate' | 'shutdown';
const ASKED: Record<Transition, number> = { configure: 1, cleanup: 2, activate: 3, deactivate: 4, shutdown: 5 };

/** What a run did. */
export interface RunReport {
  stop: string;
  steps: number;
  held: number;
  deadlineMisses: number;
  skipped: number;
  maxStep: number;
  maxLate: number;
}

/** A cycle while its step runs: its number, its time, and how to end the run. */
export class Cycle {
  readonly number: number;
  /** The time of the cycle, nanoseconds since the epoch, on the clock of the domain. */
  readonly nowNs: bigint;
  /** How long after its time it started, in seconds. */
  readonly late: number;
  /** The time of the domain started again since the step before. */
  readonly timeReset: boolean;
  /** The system reached another mode since the step before. */
  readonly modeChanged: boolean;
  stopped = false;

  constructor(tick: { cycle: number | bigint; now_ns: number | bigint; late_ns: number | bigint; time_reset: number; mode_changed: number }) {
    this.number = Number(tick.cycle);
    this.nowNs = BigInt(tick.now_ns);
    this.late = Number(tick.late_ns) / 1e9;
    this.timeReset = tick.time_reset !== 0;
    this.modeChanged = tick.mode_changed !== 0;
  }

  /** Makes this cycle the last one. */
  stop(): void {
    this.stopped = true;
  }
}

/** Reads a topic: the latest message, or the new one. While a run takes pictures of it, it
 * is used in the steps of that run only: the thread of the cycle uses it between them. */
export class Input<T = Message> {
  topic: string;
  readonly codec: Codec<T>;
  /** @internal */ handle: unknown;
  /** @internal */ runs = 0;
  /** @internal */ stepping = 0;

  constructor(handle: unknown, topic: string, codec: Codec<T>) {
    this.handle = handle;
    this.topic = topic;
    this.codec = codec;
  }

  private use(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, `${this.topic} is closed`);
    if (this.runs > 0 && this.stepping === 0) {
      throw new CromError(Status.WouldBlock, `${this.topic}: used outside the steps of the run that takes pictures of it`);
    }
    return this.handle;
  }

  /** Whether a message newer than the last one taken is there. */
  updated(): boolean {
    const out = [false];
    check(inUpdated(this.use(), out));
    return out[0] === true;
  }

  private read(fn: typeof inLatest): T | undefined {
    const data: unknown[] = [null];
    const len = [0];
    const info = {};
    const available = [false];
    check(fn(this.use(), data, len, info, available));
    if (!available[0]) return undefined;
    // A copy out of shared memory: valid after the next read too.
    return this.codec.decode(copied(data[0], len[0] as number));
  }

  /** The latest message the topic holds; in a step, the one of the start of its cycle. */
  get(): T | undefined {
    return this.read(inLatest);
  }

  /** The newest message if it was not taken yet. */
  take(): T | undefined {
    return this.read(inTake);
  }

  /** Points it at another topic of the same type, at once; or, with `whenReady` seconds,
   * only once the new topic has data, waiting for it at most that long (not in a step).
   * Whether it switched. */
  remap(topic: string, whenReady?: number): boolean {
    let wait = REMAP_AT_ONCE;
    if (whenReady !== undefined) {
      if (this.stepping > 0) throw new CromError(Status.WouldBlock, `${this.topic}: a step does not wait for a remap`);
      if (typeof whenReady !== 'number' || !(whenReady >= 0) || !Number.isFinite(whenReady)) {
        throw new CromError(Status.Argument, `whenReady: ${String(whenReady)} is not a number of seconds`);
      }
      wait = BigInt(Math.round(whenReady * 1e9));
    }
    const switched = [false];
    check(inRemap(this.use(), text(topic, 'the topic'), wait, switched));
    if (switched[0]) this.topic = topic;
    return switched[0] === true;
  }

  /** Refused while a run takes pictures of it. */
  close(): void {
    if (this.runs > 0) throw new CromError(Status.WouldBlock, `${this.topic}: closed while a run uses it`);
    if (this.handle) inDestroy(this.handle);
    this.handle = null;
  }
}

/** Writes a topic. */
export class Output<T = Message> {
  topic: string;
  readonly codec: Codec<T>;
  /** @internal */ handle: unknown;

  constructor(handle: unknown, topic: string, codec: Codec<T>) {
    this.handle = handle;
    this.topic = topic;
    this.codec = codec;
  }

  /** Publishes `value`: fields not given take their defaults. */
  set(value: Draft<T>): void {
    const bytes = this.codec.encode(value);
    check(outSet(this.open(), bytes, bytes.length, null));
  }

  /** Moves it to another topic name. */
  remap(topic: string): void {
    check(outRemap(this.open(), text(topic, 'the topic')));
    this.topic = topic;
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, `${this.topic} is closed`);
    return this.handle;
  }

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
  inputs?: Input[];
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
  /** Whether SIGINT and SIGTERM end the run in order (true if not given); a second one
   * ends the process as usual. */
  handleSignals?: boolean;
}

const shutdownRequest = lib.func('void crom_shutdown_request(void)');

// SIGINT and SIGTERM while runs that take them go on: heard in Node's thread, they ask
// the core to shut down, and every cycle ends in order. Only the first: the listeners
// go, so a second signal ends the process as it would.
let takingSignals = 0;
function onSignal(): void {
  process.off('SIGINT', onSignal);
  process.off('SIGTERM', onSignal);
  shutdownRequest();
}
function takeSignals(): () => void {
  if (takingSignals++ === 0) {
    process.on('SIGINT', onSignal);
    process.on('SIGTERM', onSignal);
  }
  return () => {
    if (--takingSignals === 0) {
      process.off('SIGINT', onSignal);
      process.off('SIGTERM', onSignal);
    }
  };
}

function nextTurn(bridge: unknown): Promise<{ kind: number; stop: number; cycle: number; now_ns: number; late_ns: number; time_reset: number; mode_changed: number }> {
  return new Promise((resolve, reject) => {
    const tick: Record<string, number> = {};
    const said: unknown[] = [null];
    bridgeNext.async(bridge, WAIT_FOREVER, tick, said, (error: unknown, status: number) => {
      if (error) return reject(error);
      if (status !== Status.Ok) return reject(toldError(status, said[0]));
      resolve(tick as never);
    });
  });
}

function serviceCodecs<K extends string>(srvType: K): [Codec<RequestOf<K>>, Codec<ResponseOf<K>>] {
  const part = <P>(name: string) => message(`${srvType}_${name}`) as unknown as Codec<P>;
  return [part('Request'), part('Response')];
}

function actionCodecs<K extends string>(actionType: K): ActionCodecs<GoalOf<K>, ResultOf<K>, FeedbackOf<K>> {
  const part = <P>(name: string) => message(`${actionType}_${name}`) as unknown as Codec<P>;
  return { goal: part('Goal'), result: part('Result'), feedback: part('Feedback') };
}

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
async function runOf(owner: RunOwner, process: boolean, options: RunOptions, step: (cycle: Cycle) => void | Promise<void>): Promise<RunReport> {
  if (!process && !owner.handle) throw new CromError(Status.Closed, `${owner.name} is closed`);
  const given = options.inputs ?? [];
  for (const i of given) if (!i.handle) throw new CromError(Status.Closed, `${i.topic} is closed`);
  const schedule: Record<string, unknown> = {};
  check(scheduleHz(options.hz, schedule));
  schedule['handle_signals'] = false;
  if (options.maxCycles !== undefined) schedule['max_cycles'] = options.maxCycles;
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
  owner.runs++;
  for (const i of given) i.runs++;
  const giveBack = options.handleSignals === false ? () => undefined : takeSignals();
  let thrown: unknown = undefined;
  try {
    for (;;) {
      const tick = await nextTurn(bridge);
      if (tick.kind === TICK_STOP) break;
      if (tick.kind === TICK_REST || tick.kind === TICK_HELD) continue;
      if (tick.kind === TICK_TRANSITION) {
        let accepted = true;
        try {
          accepted = options.onTransition ? await options.onTransition(TRANSITIONS[tick.stop] ?? 'unknown') : true;
        } catch (e) {
          thrown = e;
          accepted = false;
          bridgeStop(bridge);
        }
        check(bridgeDone(bridge, accepted, true));
        continue;
      }
      const cycle = new Cycle(tick);
      for (const i of given) i.stepping++;
      try {
        await step(cycle);
        check(bridgeDone(bridge, true, false));
        if (cycle.stopped) check(bridgeStop(bridge));
      } catch (e) {
        thrown = e;
        check(bridgeDone(bridge, false, false));
      } finally {
        for (const i of given) i.stepping--;
      }
    }
  } finally {
    giveBack();
    owner.runs--;
    for (const i of given) i.runs--;
    const report: Record<string, number> = {};
    bridgeDestroy(bridge, report);
    if (thrown === undefined) {
      // eslint-disable-next-line no-unsafe-finally
      return {
        stop: STOPS[report['stop'] ?? 0] ?? 'unknown',
        steps: Number(report['steps']),
        held: Number(report['held']),
        deadlineMisses: Number(report['deadline_misses']),
        skipped: Number(report['skipped']),
        maxStep: Number(report['max_step_ns']) / 1e9,
        maxLate: Number(report['max_late_ns']) / 1e9,
      };
    }
  }
  throw thrown;
}

export class Component {
  /** @internal */ handle: unknown;
  readonly name: string;
  private readonly made: { close(): void }[] = [];
  /** @internal */ runs = 0;

  /** In the domain of the environment (ROS_DOMAIN_ID, CROM_SHM_DIR). */
  constructor(name: string, namespace?: string) {
    const out: unknown[] = [null];
    check(componentCreate(text(name, 'name'), namespace === undefined ? null : text(namespace, 'namespace'), out));
    this.handle = out[0];
    this.name = name;
    if (open.size === 0) process.once('exit', closeAll);
    open.add(this);
  }

  private keep<T extends { close(): void }>(thing: T): T {
    this.made.push(thing);
    return thing;
  }

  /** Reads `topic`, of type `rosType` (`std_msgs/msg/String`). */
  connect<K extends string>(topic: string, rosType: K): Input<MessageOf<K>> {
    const codec = message(rosType);
    const out: unknown[] = [null];
    check(connectIn(this.handle, text(topic, 'topic'), text(rosType, 'type'), null, out));
    return this.keep(new Input(out[0], topic, codec));
  }

  /** Writes `topic`, of type `rosType`. */
  connectOut<K extends string>(topic: string, rosType: K): Output<MessageOf<K>> {
    const codec = message(rosType);
    const out: unknown[] = [null];
    check(connectOut(this.handle, text(topic, 'topic'), text(rosType, 'type'), null, out));
    return this.keep(new Output(out[0], topic, codec));
  }

  /** Serves service `name` of type `srvType` (`example_interfaces/srv/AddTwoInts`). */
  serve<K extends string>(name: string, srvType: K): Server<RequestOf<K>, ResponseOf<K>> {
    const [request, response] = serviceCodecs(srvType);
    return this.keep(new Server(this.handle, text(name, 'name'), text(srvType, 'type'), request, response));
  }

  /** Asks service `name` of type `srvType`. */
  client<K extends string>(name: string, srvType: K): Client<RequestOf<K>, ResponseOf<K>> {
    const [request, response] = serviceCodecs(srvType);
    return this.keep(new Client(this.handle, text(name, 'name'), text(srvType, 'type'), request, response));
  }

  /** Declares parameter `name`; its value is `defaultValue` unless one was given from
   * outside (`--ros-args -p name:=value`). The default fixes its type: a boolean, a bigint
   * (integer), a number (double), a string, a Uint8Array, or an array of one of those. */
  param(name: string, defaultValue: unknown, options: ParamOptions = {}): Param {
    return this.keep(new Param(this.handle, text(name, 'the name of the parameter'), defaultValue, options));
  }

  /** The transforms between frames, kept up to date by the cycles of this component. */
  tf(): Tf {
    return this.keep(new Tf(this.handle));
  }

  /** What tells where frames are. */
  tfBroadcaster(): TfBroadcaster {
    return this.keep(new TfBroadcaster(this.handle));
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
   * `'lifecycle get'` (of the component `argument`). The other machines are asked: outside a step. */
  systemView<K extends keyof SystemAnswers>(what: K, argument?: string): SystemAnswers[K] {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    return systemView(this.handle, what, argument);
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

  /** Asks action `name` of type `actionType`. */
  actionClient<K extends string>(name: string, actionType: K): ActionClient<GoalOf<K>, ResultOf<K>, FeedbackOf<K>> {
    return this.keep(new ActionClient(this.handle, text(name, 'name'), text(actionType, 'type'), actionCodecs(actionType)));
  }

  /** Runs `step` at `options.hz` until a step stops it (`cycle.stop()`), the cycles given
   * are done, or the component is shut down. The step runs in the thread of Node; it may be
   * `async`, and the next cycle waits for it. What it throws ends the run and leaves here. */
  async run(options: RunOptions, step: (cycle: Cycle) => void | Promise<void>): Promise<RunReport> {
    return runOf(this, false, options, step);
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

  /** Makes a transition of its life cycle by hand, with `onTransition` as its code: for
   * programs without cycles, and for tests. Whether it was made: not if it does not start
   * from the state it is in, nor if the code refuses it going up. The code runs at once,
   * here: it cannot be async. Refused while it runs. */
  transition(name: Transition, onTransition?: (transition: string) => boolean): boolean {
    if (!this.handle) throw new CromError(Status.Closed, `${this.name} is closed`);
    if (!(name in ASKED)) throw new CromError(Status.Argument, `'${String(name)}' is not a transition`);
    if (onTransition !== undefined && typeof onTransition !== 'function') {
      throw new CromError(Status.Argument, 'onTransition is not a function');
    }
    let thrown: unknown = undefined;
    // Called back in this thread, while the call below lasts: no thread of CROM calls it.
    const code = onTransition
      ? koffi.register((_context: unknown, transition: number) => {
          try {
            const accepted: unknown = onTransition(TRANSITIONS[transition] ?? 'unknown');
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
export function run(options: RunOptions, step: (cycle: Cycle) => void | Promise<void>): Promise<RunReport> {
  return runOf(processOwner, true, options, step);
}

/** What time it is by the clock of the domain, in nanoseconds since 1970, for a program
 * without a component (D-124). Inside a step, `cycle.nowNs`. */
export function now(): bigint {
  const out = [0n];
  check(nowNs(null, out));
  return BigInt(out[0] as number | bigint);
}

export { CromError, Status };

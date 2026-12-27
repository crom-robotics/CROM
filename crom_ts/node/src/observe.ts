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

// Other components and topics, seen and asked from a program (D-123, D-120): what `crom ps`
// and `crom top` read, outside a step; and requests that never wait, followed later or
// waited for away from the thread of Node.

import {
  CromError,
  Status,
  type ClockAnswer,
  type GraphAnswer,
  type UsageAnswer,
  type RemapPortsAnswer,
  type LifecycleGetAnswer,
  type LifecycleListAnswer,
  type PsAnswer,
  type TopAnswer,
  type TopicInfoAnswer,
  type TopicListAnswer,
  type NodeListAnswer,
  type ServiceListAnswer,
  type ActionListAnswer,
  type AuditAnswer,
  type BlackboxAnswer,
  type BlackboxIncidentsAnswer,
  type BlackboxShowAnswer,
  type ModeAnswer,
  type ParamDescribeAnswer,
  type TraceSpansAnswer,
  type TraceStatsAnswer,
} from '@crom/types';
import { check, decodeList, koffi, lib, sized, stateWord, taken, text, toldError, transitionWord, waitNs } from './lib.ts';
import { ask } from './pool.ts';
import { HOW } from './modes.ts';
import { CValue, typeOf, type ParamValue } from './param.ts';

const CCycleView = koffi.struct('crom_cycle_view_t', {
  size: 'size_t',
  name: 'const char *',
  role: 'const char *',
  period_ns: 'int64_t',
  deadline_ns: 'int64_t',
  cycle: 'uint64_t',
  steps: 'uint64_t',
  held: 'uint64_t',
  deadline_misses: 'uint64_t',
  skipped: 'uint64_t',
  last_step_ns: 'int64_t',
  max_step_ns: 'int64_t',
  max_late_ns: 'int64_t',
  rt_priority: 'int32_t',
  lock_waits: 'uint64_t',
  lock_max_wait_ns: 'int64_t',
  lock_max_hold_ns: 'int64_t',
});
const CComponentView = koffi.struct('crom_component_view_t', {
  size: 'size_t',
  node: 'const char *',
  state: 'int32_t',
  cause: 'const char *',
  stuck_ns: 'int64_t',
  pid: 'uint32_t',
  cycles: 'const void *',
  cycle_count: 'size_t',
});
const CTopicView = koffi.struct('crom_topic_view_t', {
  size: 'size_t',
  writers: 'uint32_t',
  hz: 'double',
  age_ns: 'int64_t',
  message_size: 'int64_t',
  memory: 'uint64_t',
  lag: 'int64_t',
});

/** @internal The structs of this module, for the check of their layout. */
export const OBSERVE_LAYOUT: Record<string, unknown> = {
  crom_cycle_view_t: CCycleView,
  crom_component_view_t: CComponentView,
  crom_topic_view_t: CTopicView,
};

const observeComponent = lib.func('int crom_observe_component(void *, const char *, _Out_ void **, _Out_ void **)');
const observedFree = lib.func('void crom_observed_free(void *)');
const watchCreate = lib.func('int crom_topic_watch_create(void *, const char *, _Out_ void **)');
const watchLook = lib.func('int crom_topic_watch_look(void *, _Inout_ crom_topic_view_t *)');
const watchDestroy = lib.func('void crom_topic_watch_destroy(void *)');
const viewSystem = lib.func('int crom_system_view(void *, const char *, const char *, _Out_ void **)');
const systemWatchCreate = lib.func('int crom_system_watch_create(void *, _Out_ void **)');
const systemWatchLook = lib.func('int crom_system_watch_look(void *, _Out_ void **)');
const systemWatchDestroy = lib.func('void crom_system_watch_destroy(void *)');
const systemWatchGraph = lib.func('int crom_system_watch_graph(void *, bool, _Out_ void **)');
const systemWatchUsage = lib.func('int crom_system_watch_usage(void *, _Out_ void **)');
const managerCreate = lib.func('int crom_manager_create(void *, int64_t, _Out_ void **)');
const managerDestroy = lib.func('void crom_manager_destroy(void *)');
const managerTransition = lib.func('int crom_manager_transition(void *, const char *, int32_t, _Out_ void **)');
const managerSetParameters = lib.func(
  'int crom_manager_set_parameters(void *, const char *, const char **, const crom_param_value_t *, size_t, _Out_ void **)',
);
const managerSystemView = lib.func('int crom_manager_system_view(void *, const char *, const char *, _Out_ void **)');
const askedOutcome = lib.func('int crom_asked_outcome(void *, _Out_ int32_t *, _Out_ int32_t *, _Out_ void **)');
const askedWait = lib.func(
  'int crom_asked_wait(void *, int64_t, _Out_ int32_t *, _Out_ int32_t *, _Out_ void **, _Out_ void **)',
);
const askedDestroy = lib.func('void crom_asked_destroy(void *)');

const PENDING = 0;
const DONE = 1;
const ASKED = Object.fromEntries([1, 2, 3, 4, 5].map((n) => [transitionWord(n), n])) as Record<string, number>;

/** One cycle of a component: its page in `crom ps`. Times in seconds. */
export interface CycleView {
  /** Component name, or component and activity name. */
  name: string;
  /** Role reported by the runtime, or an empty string when none is set. */
  role: string;
  /** Time between consecutive cycles in seconds. */
  period: number;
  /** Time allowed to finish a cycle in seconds. */
  deadline: number;
  /** Number of the latest cycle. */
  cycle: bigint;
  /** Number of cycles in which the step ran. */
  steps: bigint;
  /** Number of cycles held because an input was stale. */
  held: bigint;
  /** Number of cycles that ended after their deadline. */
  deadlineMisses: bigint;
  /** Number of cycles that never started. */
  skipped: bigint;
  /** Duration of the latest step in seconds. */
  lastStep: number;
  /** Longest step duration in seconds. */
  maxStep: number;
  /** Largest delay before starting a cycle in seconds. */
  maxLate: number;
  /** Real-time scheduling priority, or zero under ordinary scheduling. */
  rtPriority: number;
  /** Number of times the step waited for guarded state. */
  lockWaits: bigint;
  /** Longest wait for guarded state in seconds. */
  lockMaxWait: number;
  /** Longest time the step held guarded state in seconds. */
  lockMaxHold: number;
}

/** A component as its pages say it. */
export interface ComponentView {
  /** Fully qualified name of the observed component. */
  node: string;
  /** Its life cycle; undefined if it says none. */
  state: 'unconfigured' | 'inactive' | 'active' | 'finalized' | undefined;
  /** Why a reaction took it out of work, or that it is stuck; empty if nothing. */
  cause: string;
  /** How long its stuck step had run, in seconds; undefined if it is not stuck. */
  stuck: number | undefined;
  /** Process ID of the observed component. */
  pid: number;
  /** The component's main cycle and its activities. */
  cycles: CycleView[];
}

/** A topic as its slots say it on this machine. */
export interface TopicView {
  /** The number of live local writers. */
  writers: number;
  /** Publications per second since the look before; undefined at the first. */
  hz: number | undefined;
  /** Seconds since its newest message; undefined if none. */
  age: number | undefined;
  /** Bytes of its newest message; undefined if none. */
  size: number | undefined;
  /** Bytes of shared memory occupied by the topic. */
  memory: bigint;
  /** Messages its slowest reader is behind; undefined if none reads. */
  lag: number | undefined;
}

/** How a request went; `T` is what it tells once done (`Manager.systemView`). */
export interface AskedOutcome<T = undefined> {
  /** Whether the request completed successfully. */
  done: boolean;
  /** If not done: 'failed', 'withdrawn' (it will never be made) or 'in_progress'. */
  how?: (typeof HOW)[number];
  /** Diagnostic explaining the outcome, when available. */
  why?: string;
  /** What was asked to be told, once done; not there if it tells nothing. */
  told?: T;
}

const seconds = (ns: unknown) => Number(ns) / 1e9;
const big = (n: unknown) => BigInt(n as number | bigint);

/** @internal The live component `node` of the domain of `component`. */
export function observe(component: unknown, node: string): ComponentView {
  const answer: unknown[] = [null];
  const view: unknown[] = [null];
  check(observeComponent(component, text(node, 'node'), answer, view));
  try {
    const v = koffi.decode(view[0], CComponentView) as Record<string, unknown>;
    const count = Number(v['cycle_count']);
    const cycles = decodeList(v['cycles'], CCycleView, count);
    return {
      node: (v['node'] as string | null) ?? '',
      state: stateWord(Number(v['state'])) as ComponentView['state'],
      cause: (v['cause'] as string | null) ?? '',
      stuck: Number(v['stuck_ns']) < 0 ? undefined : seconds(v['stuck_ns']),
      pid: Number(v['pid']),
      cycles: cycles.map((c) => ({
        name: (c['name'] as string | null) ?? '',
        role: (c['role'] as string | null) ?? '',
        period: seconds(c['period_ns']),
        deadline: seconds(c['deadline_ns']),
        cycle: big(c['cycle']),
        steps: big(c['steps']),
        held: big(c['held']),
        deadlineMisses: big(c['deadline_misses']),
        skipped: big(c['skipped']),
        lastStep: seconds(c['last_step_ns']),
        maxStep: seconds(c['max_step_ns']),
        maxLate: seconds(c['max_late_ns']),
        rtPriority: Number(c['rt_priority']),
        lockWaits: big(c['lock_waits']),
        lockMaxWait: seconds(c['lock_max_wait_ns']),
        lockMaxHold: seconds(c['lock_max_hold_ns']),
      })),
    };
  } finally {
    observedFree(answer[0]);
  }
}

/** A topic looked at again and again without subscribing. */
export class TopicWatch {
  /** Name of the observed topic. */
  readonly topic: string;
  /** @internal */ handle: unknown;

  /** @internal */
  constructor(component: unknown, topic: string) {
    const out: unknown[] = [null];
    check(watchCreate(component, text(topic, 'topic'), out));
    this.handle = out[0];
    this.topic = topic;
  }

  /** The topic now; its rate is since the look before. */
  look(): TopicView {
    if (!this.handle) throw new CromError(Status.Closed, `the watch of ${this.topic} is closed`);
    const v = sized(CTopicView);
    check(watchLook(this.handle, v));
    const maybe = (n: unknown) => (Number(n) < 0 ? undefined : Number(n));
    return {
      writers: Number(v['writers']),
      hz: maybe(v['hz']),
      age: Number(v['age_ns']) < 0 ? undefined : seconds(v['age_ns']),
      size: maybe(v['message_size']),
      memory: big(v['memory']),
      lag: maybe(v['lag']),
    };
  }

  /** Releases the topic watcher. */
  close(): void {
    if (this.handle) watchDestroy(this.handle);
    this.handle = null;
  }
}

// What a request says: the text of `why` is the caller's, taken whatever the phase.
function outcomeOf<T>(phase: number, how: number, why: unknown): AskedOutcome<T> | undefined {
  const text = why ? taken(why) : undefined;
  if (phase === PENDING) return undefined;
  if (phase === DONE) return { done: true, ...(text ? { told: JSON.parse(text) as T } : {}) };
  return { done: false, how: HOW[how] ?? 'failed', ...(text !== undefined ? { why: text } : {}) };
}

// A request nobody closed goes when it is collected: it goes on regardless.
const forgotten = new FinalizationRegistry((handle: unknown) => askedDestroy(handle));

/** A request to another component, or for a view of the system (`T`): how it went, looked at
 * never waiting, or waited for. */
export class AskedRequest<T = undefined> {
  /** @internal */ handle: unknown;
  private waiting = false;

  /** @internal */
  constructor(handle: unknown) {
    this.handle = handle;
    forgotten.register(this, handle, this);
  }

  /** How it went, once it has; undefined while it is made. Never waits: also in a step. */
  outcome(): AskedOutcome<T> | undefined {
    const phase = [0];
    const how = [0];
    const why: unknown[] = [null];
    check(askedOutcome(this.free(), phase, how, why));
    return outcomeOf<T>(phase[0] as number, how[0] as number, why[0]);
  }

  /** Waits at most `timeout` seconds for how it went, away from the thread of Node; a
   * CromError with Status.Unanswered if no answer came in time. Not for a step. */
  wait(timeout = 10): Promise<AskedOutcome<T>> {
    let handle: unknown;
    let ns: bigint;
    try {
      ns = waitNs(timeout, 'timeout');
      handle = this.free();
    } catch (e) {
      return Promise.reject(e);
    }
    this.waiting = true;
    return new Promise((resolve, reject) => {
      const phase = [0];
      const how = [0];
      const why: unknown[] = [null];
      const said: unknown[] = [null];
      askedWait.async(handle, ns, phase, how, why, said, (error: unknown, code: number) => {
        this.waiting = false;
        if (error) return reject(error);
        if (code !== Status.Ok) return reject(toldError(code, said[0]));
        try {
          resolve(outcomeOf<T>(phase[0] as number, how[0] as number, why[0]) ?? { done: false, how: 'in_progress' });
        } catch (e) {
          reject(e);
        }
      });
    });
  }

  /** Lets go of it; the request goes on. Refused while a wait is in flight. */
  close(): void {
    if (this.waiting) throw new CromError(Status.WouldBlock, 'a wait for this request is in flight');
    if (this.handle) {
      forgotten.unregister(this);
      askedDestroy(this.handle);
    }
    this.handle = null;
  }

  private free(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, 'the request is closed');
    if (this.waiting) throw new CromError(Status.WouldBlock, 'a wait for this request is in flight');
    return this.handle;
  }
}

/** Asks without waiting: a transition or parameters of other components, a view of the
 * system, each to be answered within the time it was made with. */
export class Manager {
  /** @internal */ handle: unknown;

  /** @internal */
  constructor(component: unknown, timeout: number) {
    const out: unknown[] = [null];
    check(managerCreate(component, waitNs(timeout, 'timeout'), out));
    this.handle = out[0];
  }

  /** Takes `node` through `transition` ('configure', 'activate', 'deactivate', 'cleanup',
   * 'shutdown'), never waiting. */
  transition(node: string, transition: 'configure' | 'cleanup' | 'activate' | 'deactivate' | 'shutdown'): AskedRequest {
    const code = ASKED[transition];
    if (code === undefined) throw new CromError(Status.Argument, `'${String(transition)}' is not a transition`);
    const out: unknown[] = [null];
    check(managerTransition(this.open(), text(node, 'node'), code, out));
    return new AskedRequest(out[0]);
  }

  /** Asks what `Component.systemView` gives, never waiting (D-151): its outcome has it,
   * read, in `told`. A step asks in one cycle and looks in a later one. */
  systemView<K extends keyof SystemAnswers>(what: K, argument?: string): AskedRequest<SystemAnswers[K]> {
    const out: unknown[] = [null];
    const given = argument === undefined ? null : text(argument, 'argument');
    check(managerSystemView(this.open(), text(what, 'what'), given, out));
    return new AskedRequest(out[0]);
  }

  /** Gives `node` the parameters `values` in one request, never waiting: judged by it as
   * when given any other way. Integers are bigint, as in `param()`. */
  setParameters(node: string, values: Record<string, ParamValue>): AskedRequest {
    const entries = values && typeof values === 'object' ? Object.entries(values) : [];
    if (entries.length === 0) throw new CromError(Status.Argument, 'values: names and values, not empty');
    const made: CValue[] = [];
    try {
      for (const [name, value] of entries) {
        const kind = typeOf(value);
        if (kind === undefined) throw new CromError(Status.Argument, `${name}: ${String(value)} is not a value a parameter can have`);
        made.push(new CValue(value, kind, name));
      }
      const names = entries.map(([name]) => text(name, 'the name of a parameter'));
      const out: unknown[] = [null];
      check(managerSetParameters(this.open(), text(node, 'node'), names, made.map((c) => c.value), names.length, out));
      return new AskedRequest(out[0]);
    } finally {
      for (const c of made) c.free();
    }
  }

  /** Releases the manager handle. */
  close(): void {
    if (this.handle) managerDestroy(this.handle);
    this.handle = null;
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, 'the manager is closed');
    return this.handle;
  }
}

/** What `crom <what> --json` says, by `what` (D-125). */
export interface SystemAnswers {
  /** Processes and components visible in the domain. */
  ps: PsAnswer;
  /** Connections among components, topics, services and actions. */
  graph: GraphAnswer;
  /** Port bindings reported by the remote remapping API. */
  remap: RemapPortsAnswer;
  /** Topics and their available type names. */
  'topic list': TopicListAnswer;
  /** Details of the topic named by the argument. */
  'topic info': TopicInfoAnswer;
  /** Nodes visible in the domain. */
  'node list': NodeListAnswer;
  /** Services and their type names. */
  'service list': ServiceListAnswer;
  /** Actions and their type names. */
  'action list': ActionListAnswer;
  /** Domain clock source and state. */
  clock: ClockAnswer;
  /** Components and their lifecycle states. */
  'lifecycle list': LifecycleListAnswer;
  /** Lifecycle state of the component named by the argument. */
  'lifecycle get': LifecycleGetAnswer;
  /** Current modes and mode tables. */
  mode: ModeAnswer;
  /** Mode changes recorded by each machine. */
  'mode log': ModeAnswer;
  /** `argument`: how far back (`30s`, `5min`); all if none. */
  audit: AuditAnswer;
  /** `argument`: how far back; 30 s if none. */
  blackbox: BlackboxAnswer;
  /** Recorded black-box incidents and their event counts. */
  'blackbox incidents': BlackboxIncidentsAnswer;
  /** `argument`: an incident, by its name in `blackbox incidents`. */
  'blackbox show': BlackboxShowAnswer;
  /** `argument`: the node. It asks the node: only through `Manager.systemView`. */
  'param describe': ParamDescribeAnswer;
  /** `argument`: how long to follow the traces (1 s if none, at most 30 s). */
  'trace stats': TraceStatsAnswer;
  /** The spans themselves (the newest 20000), to draw; `argument` as for 'trace stats'. */
  'trace spans': TraceSpansAnswer;
}

/** Asks other components of the domain of the environment (ROS_DOMAIN_ID, CROM_SHM_DIR)
 * without waiting, each to answer within `timeout` seconds, without being a component: for a
 * tool, a console (D-149). What it changes is audited for its actor (CROM_ACTOR). */
export function systemManager(timeout = 5): Manager {
  return new Manager(null, timeout);
}

/** What `crom <what> --json` says of the domain of the environment (ROS_DOMAIN_ID,
 * CROM_SHM_DIR), without being a component: for a tool, as `crom` itself (D-125). The same
 * as Component.systemView. */
export function systemView<K extends keyof SystemAnswers>(what: K, argument?: string): SystemAnswers[K] {
  return systemViewOf(null, what, argument);
}

/** `crom top --json` of the domain of the environment, look after look, without being a
 * component. */
export function systemWatch(): SystemWatch {
  return new SystemWatch(null);
}

/** @internal What `crom <what> --json` says of the domain of `component`, read. */
export function systemViewOf<K extends keyof SystemAnswers>(
  component: unknown,
  what: K,
  argument?: string,
): SystemAnswers[K] {
  const out: unknown[] = [null];
  check(viewSystem(component, text(what, 'what'), argument === undefined ? null : text(argument, 'argument'), out));
  return JSON.parse(taken(out[0])) as SystemAnswers[K];
}

/** `crom top --json` of a domain, look after look (D-125). */
export class SystemWatch {
  /** @internal */ handle: unknown;

  /** @internal */
  constructor(component: unknown) {
    const out: unknown[] = [null];
    check(systemWatchCreate(component, out));
    this.handle = out[0];
  }

  /** What changed since the look before, as `crom top --json` says it. */
  look(): TopAnswer {
    if (!this.handle) throw new CromError(Status.Closed, 'the system watch is closed');
    const out: unknown[] = [null];
    check(systemWatchLook(this.handle, out));
    return JSON.parse(taken(out[0])) as TopAnswer;
  }

  /** The map since the look before, as `crom graph --json` says it, with its rates
   * (D-149); `all` keeps the topics and services every node has. A watch looks at one
   * thing: one for top, another for the map. */
  graph(all = false): GraphAnswer {
    if (!this.handle) throw new CromError(Status.Closed, 'the system watch is closed');
    const out: unknown[] = [null];
    check(systemWatchGraph(this.handle, Boolean(all), out));
    return JSON.parse(taken(out[0])) as GraphAnswer;
  }

  /** What each machine, process and cycle costs, as `crom usage --json` says it (D-154):
   * the rates since the look of usage before, null on the first. */
  usage(): UsageAnswer {
    if (!this.handle) throw new CromError(Status.Closed, 'the system watch is closed');
    const out: unknown[] = [null];
    check(systemWatchUsage(this.handle, out));
    return JSON.parse(taken(out[0])) as UsageAnswer;
  }

  /** Releases the system watcher. */
  close(): void {
    if (this.handle) systemWatchDestroy(this.handle);
    this.handle = null;
  }
}

/** systemView(), in a worker: the thread of Node goes on while other machines are asked
 * (D-149). */
export function systemViewAsync<K extends keyof SystemAnswers>(what: K, argument?: string): Promise<SystemAnswers[K]> {
  return ask({ op: 'view', what, argument });
}

/** A system watch of the domain of the environment that lives in a worker: each look is a
 * Promise, and the thread of Node goes on meanwhile (D-149). */
export class AsyncSystemWatch {
  private constructor(private id: number | null) {}

  /** @internal */
  static async create(): Promise<AsyncSystemWatch> {
    return new AsyncSystemWatch(await ask<number>({ op: 'watch.create' }));
  }

  private live(): number {
    if (this.id === null) throw new CromError(Status.Closed, 'the system watch is closed');
    return this.id;
  }

  /** What changed since the look before, as `crom top --json` says it. */
  async look(): Promise<TopAnswer> {
    return ask({ op: 'watch.look', watch: this.live() });
  }

  /** The map since the look before, as `crom graph --json` says it, with its rates. */
  async graph(all = false): Promise<GraphAnswer> {
    return ask({ op: 'watch.graph', watch: this.live(), all: Boolean(all) });
  }

  /** What each machine, process and cycle costs, as `crom usage --json` says it. */
  async usage(): Promise<UsageAnswer> {
    return ask({ op: 'watch.usage', watch: this.live() });
  }

  /** Releases the asynchronous system watcher. */
  async close(): Promise<void> {
    if (this.id === null) return;
    const id = this.id;
    this.id = null;
    await ask({ op: 'watch.close', watch: id });
  }
}

/** A system watch in a worker (see AsyncSystemWatch). */
export function systemWatchAsync(): Promise<AsyncSystemWatch> {
  return AsyncSystemWatch.create();
}

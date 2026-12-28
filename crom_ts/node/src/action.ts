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

// Actions (D-120): a server pursues one goal at a time in its step, never waiting; a
// client sends a goal and looks at it in its step, or asks and gets a Promise of the end.

import { CromError, Status, type Codec, type Draft, type Message } from '@crom/types';
import { check, copied, koffi, lib, toldError, waitNs } from './lib.ts';

const BytesFn = koffi.proto('void crom_bytes_fn(const uint8_t *data, size_t len, void *user)');

const serveAction = lib.func('int crom_serve_action(void *, const char *, const char *, void *, _Out_ void **)');
const serverDestroy = lib.func('void crom_action_server_destroy(void *)');
const whenBusy = lib.func('int crom_action_server_when_busy(void *, int32_t)');
const serverPoll = lib.func('int crom_action_server_poll(void *)');
const DecideFn = koffi.proto('int crom_decide_fn(void *user, const uint8_t *goal, size_t len, bool *take)');
const serverAccept = lib.func('int crom_action_server_accept(void *, crom_decide_fn *, void *, _Out_ bool *, _Out_ void **)');
const serverGoal = lib.func('int crom_action_server_goal(void *, _Out_ void **, _Out_ size_t *, _Out_ bool *, _Out_ bool *)');
const serverStopRequested = lib.func('int crom_action_server_stop_requested(void *, _Out_ bool *)');
const serverFeedback = lib.func('int crom_action_server_feedback(void *, const uint8_t *, size_t)');
const serverFinish = lib.func('int crom_action_server_finish(void *, int32_t, const uint8_t *, size_t)');
const clientCreate = lib.func('int crom_action_client_create(void *, const char *, const char *, void *, _Out_ void **)');
const clientDestroy = lib.func('void crom_action_client_destroy(void *)');
const clientReady = lib.func('int crom_action_client_ready(void *, _Out_ bool *)');
const clientSend = lib.func('int crom_action_client_send(void *, const uint8_t *, size_t)');
const clientFeedback = lib.func('int crom_action_client_feedback(void *, bool, _Out_ void **, _Out_ size_t *, _Out_ bool *)');
const clientResult = lib.func('int crom_action_client_result(void *, _Out_ int32_t *, _Out_ void **, _Out_ size_t *, _Out_ bool *)');
const clientBusy = lib.func('int crom_action_client_busy(void *, _Out_ bool *)');
const clientStop = lib.func('int crom_action_client_stop(void *)');
const clientWait = lib.func('int crom_action_client_wait(void *, int64_t, _Out_ bool *)');
const GoalId = koffi.struct('crom_goal_id_t', { bytes: koffi.array('uint8_t', 16) });
export const ACTION_LAYOUT: Record<string, unknown> = { crom_goal_id_t: GoalId };
const serveGoals = lib.func('int crom_serve_action_goals(void *, const char *, const char *, void *, _Out_ void **)');
const goalsDestroy = lib.func('void crom_goals_server_destroy(void *)');
const goalsPoll = lib.func('int crom_goals_server_poll(void *)');
const goalsTakeGoal = lib.func('int crom_goals_server_take_goal(void *, _Out_ crom_goal_id_t *, _Out_ void **, _Out_ size_t *, _Out_ bool *)');
const goalsDecide = lib.func('int crom_goals_server_decide(void *, const crom_goal_id_t *, bool)');
const goalsStatus = lib.func('int crom_goals_server_status(void *, const crom_goal_id_t *, _Out_ int32_t *)');
const goalsTakeCancel = lib.func('int crom_goals_server_take_cancel(void *, _Out_ crom_goal_id_t *, _Out_ bool *)');
const goalsPursued = lib.func('int crom_goals_server_pursued(void *, void *, size_t, _Out_ size_t *)');
const goalsFeedback = lib.func('int crom_goals_server_feedback(void *, const crom_goal_id_t *, const uint8_t *, size_t)');
const goalsFinish = lib.func('int crom_goals_server_finish(void *, const crom_goal_id_t *, int32_t, const uint8_t *, size_t)');
const actionTimeoutNs = lib.func('int64_t crom_action_timeout()');
const clientAsk = lib.func(
  'int crom_action_client_ask(void *, const uint8_t *, size_t, int64_t, crom_bytes_fn *, void *, _Out_ int32_t *, _Out_ void **, _Out_ size_t *, _Out_ void **)',
);


const BUSY = { replace: 0, queue: 1, reject: 2 } as const;
const ENDS = { succeeded: 4, canceled: 5, aborted: 6 } as const;
/** Seconds an ask of an action waits when no time is given, in every language (60). */
export function actionTimeout(): number {
  return Number(actionTimeoutNs()) / 1e9;
}

/** How a goal ended. */
export type GoalStatus = keyof typeof ENDS;
/** How a goal ended, and its result. */
export interface Outcome<R = Message> {
  /** How the goal ended. */
  status: GoalStatus;
  /** The result returned by the action server, if supplied. */
  result: R;
}

function endOf(code: number): GoalStatus {
  return code === ENDS.succeeded ? 'succeeded' : code === ENDS.canceled ? 'canceled' : 'aborted';
}

/** The codecs of an action: `<type>_Goal`, `_Result` and `_Feedback`. */
export interface ActionCodecs<G = Message, R = Message, F = Message> {
  goal: Codec<G>;
  result: Codec<R>;
  feedback: Codec<F>;
}

/** How a server takes goals. */
export interface ServeActionOptions<G = Message> {
  /** Which goals it takes: the others are rejected and never reach the step. */
  accept?: (goal: G) => boolean;
  /** A goal that arrives while another is pursued: it comes next and the server is told
   * to stop ('replace', the default), it waits its turn ('queue'), or it is rejected. */
  whenBusy?: keyof typeof BUSY;
}

/** Serves an action, one goal at a time: in each step goal() gives the goal to work on,
 * and feedback() or succeed(), abort(), canceled() say how it goes. */
export class ActionServer<G = Message, R = Message, F = Message> {
  /** The fully qualified action name. */
  readonly name: string;
  /** @internal */ handle: unknown;
  private readonly codecs: ActionCodecs<G, R, F>;
  private readonly accept: ((goal: G) => boolean) | undefined;
  private current: G | undefined;
  private fresh = false;

  /** @internal */
  constructor(component: unknown, name: string, type: string, codecs: ActionCodecs<G, R, F>, options: ServeActionOptions<G>) {
    const busy = options.whenBusy ?? 'replace';
    if (!(busy in BUSY)) throw new CromError(Status.Argument, `whenBusy is one of ${Object.keys(BUSY).join(', ')}`);
    if (options.accept !== undefined && typeof options.accept !== 'function') {
      throw new CromError(Status.Argument, 'accept is not a function');
    }
    const out: unknown[] = [null];
    check(serveAction(component, name, type, null, out));
    this.handle = out[0];
    this.name = name;
    this.codecs = codecs;
    this.accept = options.accept;
    try {
      check(whenBusy(this.handle, BUSY[busy]));
    } catch (e) {
      this.close();
      throw e;
    }
  }

  /** The goal to work on, or undefined: the one pursued, or the next one asked for, taken
   * here. Called in every step: it also attends who asks for results or to stop. */
  goal(): G | undefined {
    const handle = this.open();
    check(serverPoll(handle));
    this.take(handle);
    const data: unknown[] = [null];
    const len = [0];
    const available = [false];
    const started = [false];
    check(serverGoal(handle, data, len, available, started));
    this.fresh = started[0] === true;
    if (!available[0]) this.current = undefined;
    else if (this.fresh || this.current === undefined) {
      this.current = this.codecs.goal.decode(copied(data[0], len[0] as number));
    }
    return this.current;
  }

  // While no goal is pursued, the core offers the goals asked for until one is taken (D-163):
  // `accept` judges each here; what it cannot read is refused, and what it throws is thrown
  // once the core is done.
  private take(handle: unknown): void {
    const accept = this.accept;
    let thrown: unknown = undefined;
    // Called back in this thread, while crom_action_server_accept lasts.
    const decide = accept
      ? koffi.register((_user: unknown, data: unknown, len: number | bigint, take: unknown) => {
          let goal: G;
          try {
            goal = this.codecs.goal.decode(copied(data, len));
          } catch {
            return Status.Message;
          }
          try {
            koffi.encode(take, 'bool', accept(goal) === true);
            return Status.Ok;
          } catch (e) {
            if (thrown === undefined) thrown = e ?? new Error('accept threw');
            return Status.Argument;
          }
        }, koffi.pointer(DecideFn))
      : null;
    const taken = [false];
    const said: unknown[] = [null];
    let status: number;
    try {
      status = serverAccept(handle, decide, null, taken, said) as number;
    } finally {
      if (decide) koffi.unregister(decide);
    }
    const failed = status !== Status.Ok ? toldError(status, said[0]) : undefined;
    if (thrown !== undefined) throw thrown;
    // A goal that could not be read was refused: said, as the other failures.
    if (failed) throw failed;
  }

  /** Whether the goal goal() just gave is a new one: time to start from scratch. */
  get started(): boolean {
    return this.fresh;
  }

  /** Whether the goal pursued was asked to stop: by who asked for it, or by a newer goal. */
  stopRequested(): boolean {
    const out = [false];
    check(serverStopRequested(this.open(), out));
    return out[0] === true;
  }

  /** Says how the goal is going. */
  feedback(feedback: Draft<F>): void {
    const bytes = this.codecs.feedback.encode(feedback);
    check(serverFeedback(this.open(), bytes, bytes.length));
  }

  /** The goal was reached: the server is free for the next one. */
  succeed(result: Draft<R>): void {
    this.finish('succeeded', result);
  }

  /** The server gives the goal up. */
  abort(result: Draft<R>): void {
    this.finish('aborted', result);
  }

  /** The goal was given up because it was asked to stop. */
  canceled(result: Draft<R>): void {
    this.finish('canceled', result);
  }

  /** Releases the action server and its port. */
  close(): void {
    if (this.handle) serverDestroy(this.handle);
    this.handle = null;
  }

  private finish(how: GoalStatus, result: Draft<R>): void {
    const bytes = this.codecs.result.encode(result);
    check(serverFinish(this.open(), ENDS[how], bytes, bytes.length));
    this.current = undefined;
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, `action server of ${this.name} is closed`);
    return this.handle;
  }
}

/** Asks an action. A handle is used by one call at a time: asks wait in line for each
 * other, and the other calls are refused while one is in flight. */
export class ActionClient<G = Message, R = Message, F = Message> {
  /** The fully qualified action name. */
  readonly name: string;
  /** @internal */ handle: unknown;
  private readonly codecs: ActionCodecs<G, R, F>;
  private line: Promise<unknown> = Promise.resolve();
  private asking = 0;
  private closing = false;

  /** @internal */
  constructor(component: unknown, name: string, type: string, codecs: ActionCodecs<G, R, F>) {
    const out: unknown[] = [null];
    check(clientCreate(component, name, type, null, out));
    this.handle = out[0];
    this.name = name;
    this.codecs = codecs;
  }

  /** Whether a server of the action is there. */
  ready(): boolean {
    const out = [false];
    check(clientReady(this.free('ready'), out));
    return out[0] === true;
  }

  /** Sends a goal, which becomes the one this client follows. It does not wait. */
  send(goal: Draft<G>): void {
    const bytes = this.codecs.goal.encode(goal);
    check(clientSend(this.free('send'), bytes, bytes.length));
  }

  /** The latest news of the goal followed, once; or, with `latest` false, the next one. */
  feedback(latest = true): F | undefined {
    const data: unknown[] = [null];
    const len = [0];
    const available = [false];
    check(clientFeedback(this.free('feedback'), latest, data, len, available));
    return available[0] ? this.codecs.feedback.decode(copied(data[0], len[0] as number)) : undefined;
  }

  /** How the goal followed ended, once, when it has. A goal the server did not take is a
   * CromError with Status.Unanswered. */
  result(): Outcome<R> | undefined {
    const status = [0];
    const data: unknown[] = [null];
    const len = [0];
    const available = [false];
    check(clientResult(this.free('result'), status, data, len, available));
    if (!available[0]) return undefined;
    return { status: endOf(status[0] as number), result: this.codecs.result.decode(copied(data[0], len[0] as number)) };
  }

  /** Whether this client follows a goal that has not ended yet. */
  busy(): boolean {
    const out = [false];
    check(clientBusy(this.free('busy'), out));
    return out[0] === true;
  }

  /** Asks the server to stop pursuing the goal followed. */
  stop(): void {
    check(clientStop(this.free('stop')));
  }

  /** Resolves when something may have happened to the goal followed (true), or after
   * `seconds` (false; 0 does not wait, Infinity has no limit), away from the thread of Node:
   * feedback() and result() then. Not for a step. Other calls are refused meanwhile. */
  wait(seconds: number): Promise<boolean> {
    const ns = waitNs(seconds, 'wait');
    const handle = this.free('wait');
    this.asking++;
    const waited = new Promise<boolean>((resolve, reject) => {
      const happened = [false];
      clientWait.async(handle, ns, happened, (error: unknown, code: number) => {
        this.asking--;
        if (this.closing && this.asking === 0) this.destroy();
        if (error) return reject(error);
        try {
          check(code);
          resolve(happened[0] === true);
        } catch (e) {
          reject(e);
        }
      });
    });
    // An ask made meanwhile waits in line behind it: one call on the handle at a time.
    this.line = waited.catch(() => undefined);
    return waited;
  }

  /** Asks for a goal and resolves when it ends: waits for a server if there is none yet,
   * gives each piece of news to `news`, in order, in the thread of Node, and within
   * `timeout` seconds in all; past it the server is asked to stop and it is a CromError
   * with Status.Unanswered, as it is if nobody serves or the goal is not taken. The wait is
   * in a thread away from Node's; not for a step, which uses send(), feedback(), result(). */
  ask(goal: Draft<G>, options: { timeout?: number; news?: (feedback: F) => void } = {}): Promise<Outcome<R>> {
    const timeout = options.timeout ?? actionTimeout();
    const news = options.news;
    let ns: bigint;
    try {
      ns = waitNs(timeout, 'timeout');
    } catch (e) {
      return Promise.reject(e);
    }
    if (news !== undefined && typeof news !== 'function') {
      return Promise.reject(new CromError(Status.Argument, 'news is not a function'));
    }
    let bytes: Uint8Array;
    try {
      this.open();
      bytes = this.codecs.goal.encode(goal);
    } catch (e) {
      return Promise.reject(e);
    }
    this.asking++;
    // Settled once the handle is free again: the next call is not refused as in flight.
    const asked = this.line.then(() => this.once(bytes, ns, news)).finally(() => {
      this.asking--;
      if (this.closing && this.asking === 0) this.destroy();
    });
    this.line = asked.catch(() => undefined);
    return asked;
  }

  /** Lets go of the handle, once the asks in line have ended. */
  close(): void {
    this.closing = true;
    if (this.asking === 0) this.destroy();
  }

  private once(bytes: Uint8Array, ns: bigint, news?: (feedback: F) => void): Promise<Outcome<R>> {
    return new Promise((resolve, reject) => {
      let thrown: unknown = undefined;
      // The library calls it from the thread that waits; koffi runs it in Node's, and that
      // thread, which is not one of CROM's, waits for it. What it throws is kept for the end.
      const heard = koffi.register((data: unknown, len: number | bigint) => {
        if (thrown !== undefined || news === undefined) return;
        try {
          news(this.codecs.feedback.decode(copied(data, len)));
        } catch (e) {
          thrown = e ?? new Error('news threw');
        }
      }, koffi.pointer(BytesFn));
      const status = [0];
      const result: unknown[] = [null];
      const len = [0];
      const said: unknown[] = [null];
      clientAsk.async(this.handle, bytes, bytes.length, ns, heard, null, status, result, len, said, (error: unknown, code: number) => {
        koffi.unregister(heard);
        if (error) return reject(error);
        const failed = code !== Status.Ok ? toldError(code, said[0]) : undefined;
        if (thrown !== undefined) return reject(thrown);
        if (failed) return reject(failed);
        try {
          resolve({ status: endOf(status[0] as number), result: this.codecs.result.decode(copied(result[0], len[0] as number)) });
        } catch (e) {
          reject(e);
        }
      });
    });
  }

  private open(): void {
    if (this.closing || !this.handle) throw new CromError(Status.Closed, `action client of ${this.name} is closed`);
  }

  private free(what: string): unknown {
    this.open();
    if (this.asking > 0) throw new CromError(Status.WouldBlock, `${what}: an ask of ${this.name} is in flight`);
    return this.handle;
  }

  private destroy(): void {
    if (this.handle) clientDestroy(this.handle);
    this.handle = null;
  }
}

/** Where a goal of a GoalsServer is. */
export type GoalState = 'unknown' | 'accepted' | 'executing' | 'canceling';
const GOAL_STATES: Record<number, GoalState> = { 0: 'unknown', 1: 'accepted', 2: 'executing', 3: 'canceling' };

// The C name of a goal: the 16 bytes takeGoal() gave.
function goalId(id: unknown): Record<string, unknown> {
  if (!(id instanceof Uint8Array) || id.length !== 16) {
    throw new CromError(Status.Argument, 'a goal is named by the 16 bytes takeGoal() gave');
  }
  return { bytes: Array.from(id) };
}

function idOf(c: Record<string, unknown>): Uint8Array {
  return Uint8Array.from(c['bytes'] as ArrayLike<number>);
}

/** Serves an action, several goals at once. Each goal is named by 16 bytes; in each step the
 * server decides on the goals asked for, learns which ones were asked to stop, and says how
 * each one it pursues is going or how it ended:
 *
 *     for (let asked = fib.takeGoal(); asked; asked = fib.takeGoal()) {
 *       const [id, goal] = asked;
 *       if (goal.order >= 0) fib.accept(id); else fib.reject(id);
 *     }
 *     for (const id of fib.pursued()) fib.feedback(id, news);
 */
export class GoalsServer<G = Message, R = Message, F = Message> {
  /** The fully qualified action name. */
  readonly name: string;
  /** @internal */ handle: unknown;
  private readonly codecs: ActionCodecs<G, R, F>;

  /** @internal */
  constructor(component: unknown, name: string, type: string, codecs: ActionCodecs<G, R, F>) {
    const out: unknown[] = [null];
    check(serveGoals(component, name, type, null, out));
    this.handle = out[0];
    this.name = name;
    this.codecs = codecs;
  }

  /** Looks at what arrived; every other call does it too. */
  poll(): void {
    check(goalsPoll(this.open()));
  }

  /** The next goal asked for, as [id, goal], or undefined. It must be accepted or rejected;
   * one that cannot be decoded is rejected here, and thrown. */
  takeGoal(): [Uint8Array, G] | undefined {
    const handle = this.open();
    const c: Record<string, unknown> = {};
    const data: unknown[] = [null];
    const len = [0];
    const available = [false];
    check(goalsTakeGoal(handle, c, data, len, available));
    if (!available[0]) return undefined;
    const id = idOf(c);
    try {
      return [id, this.codecs.goal.decode(copied(data[0], len[0] as number))];
    } catch (e) {
      check(goalsDecide(handle, goalId(id), false));
      throw e;
    }
  }

  /** Accepts a goal: the server pursues it until it says how it ended. */
  accept(id: Uint8Array): void {
    check(goalsDecide(this.open(), goalId(id), true));
  }

  /** Rejects a goal: whoever asked is told. */
  reject(id: Uint8Array): void {
    check(goalsDecide(this.open(), goalId(id), false));
  }

  /** Where a goal is. */
  status(id: Uint8Array): GoalState {
    const out = [0];
    check(goalsStatus(this.open(), goalId(id), out));
    return GOAL_STATES[out[0] as number] ?? 'unknown';
  }

  /** The next goal asked to stop that the step was not told about, or undefined. The server
   * keeps pursuing it until the step says how it ended. */
  takeCancel(): Uint8Array | undefined {
    const c: Record<string, unknown> = {};
    const available = [false];
    check(goalsTakeCancel(this.open(), c, available));
    return available[0] ? idOf(c) : undefined;
  }

  /** The goals being pursued now. */
  pursued(): Uint8Array[] {
    const handle = this.open();
    const count = [0];
    check(goalsPursued(handle, null, 0, count));
    const room = Number(count[0]);
    if (room === 0) return [];
    const memory = koffi.alloc(GoalId, room);
    try {
      check(goalsPursued(handle, memory, room, count));
      const n = Math.min(Number(count[0]), room);
      const ids = koffi.decode(memory, GoalId, n) as Record<string, unknown>[];
      return ids.map(idOf);
    } finally {
      koffi.free(memory);
    }
  }

  /** Says how a goal is going. */
  feedback(id: Uint8Array, feedback: Draft<F>): void {
    const bytes = this.codecs.feedback.encode(feedback);
    check(goalsFeedback(this.open(), goalId(id), bytes, bytes.length));
  }

  /** The goal was reached. */
  succeed(id: Uint8Array, result: Draft<R>): void {
    this.finish(id, 'succeeded', result);
  }

  /** The server gives the goal up. */
  abort(id: Uint8Array, result: Draft<R>): void {
    this.finish(id, 'aborted', result);
  }

  /** The goal was given up because it was asked to stop. */
  canceled(id: Uint8Array, result: Draft<R>): void {
    this.finish(id, 'canceled', result);
  }

  /** Releases the action server and its port. */
  close(): void {
    if (this.handle) goalsDestroy(this.handle);
    this.handle = null;
  }

  private finish(id: Uint8Array, how: GoalStatus, result: Draft<R>): void {
    const bytes = this.codecs.result.encode(result);
    check(goalsFinish(this.open(), goalId(id), ENDS[how], bytes, bytes.length));
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, `action server of ${this.name} is closed`);
    return this.handle;
  }
}

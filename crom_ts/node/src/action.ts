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
import { check, copied, koffi, lib } from './lib.ts';

const BytesFn = koffi.proto('void crom_bytes_fn(const uint8_t *data, size_t len, void *user)');

const serveAction = lib.func('int crom_serve_action(void *, const char *, const char *, void *, _Out_ void **)');
const serverDestroy = lib.func('void crom_action_server_destroy(void *)');
const whenBusy = lib.func('int crom_action_server_when_busy(void *, int32_t)');
const serverPoll = lib.func('int crom_action_server_poll(void *)');
const serverOffer = lib.func('int crom_action_server_offer(void *, _Out_ void **, _Out_ size_t *, _Out_ bool *)');
const serverDecide = lib.func('int crom_action_server_decide(void *, bool)');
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
const clientAsk = lib.func(
  'int crom_action_client_ask(void *, const uint8_t *, size_t, int64_t, crom_bytes_fn *, void *, _Out_ int32_t *, _Out_ void **, _Out_ size_t *)',
);

const shutdownRequested = lib.func('bool crom_shutdown_requested(void)');

const BUSY = { replace: 0, queue: 1, reject: 2 } as const;
const ENDS = { succeeded: 4, canceled: 5, aborted: 6 } as const;
/** How a goal ended. */
export type End = keyof typeof ENDS;
/** How a goal ended, and its result. */
export interface Outcome<R = Message> {
  status: End;
  result: R;
}

function endOf(code: number): End {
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
    for (;;) {
      const data: unknown[] = [null];
      const len = [0];
      const available = [false];
      check(serverOffer(handle, data, len, available));
      if (!available[0]) break;
      let wanted = true;
      if (this.accept) {
        try {
          wanted = this.accept(this.codecs.goal.decode(copied(data[0], len[0] as number))) === true;
        } catch {
          // What cannot be judged is not taken.
          wanted = false;
        }
      }
      check(serverDecide(handle, wanted));
      if (wanted) break;
    }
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

  close(): void {
    if (this.handle) serverDestroy(this.handle);
    this.handle = null;
  }

  private finish(how: End, result: Draft<R>): void {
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

  /** Asks for a goal and resolves when it ends: waits for a server if there is none yet,
   * gives each piece of news to `news`, in order, in the thread of Node, and within
   * `timeout` seconds in all; past it the server is asked to stop and it is a CromError
   * with Status.Unanswered, as it is if nobody serves or the goal is not taken. The wait is
   * in a thread away from Node's; not for a step, which uses send(), feedback(), result(). */
  ask(goal: Draft<G>, options: { timeout?: number; news?: (feedback: F) => void } = {}): Promise<Outcome<R>> {
    const timeout = options.timeout ?? 60;
    const news = options.news;
    if (!(timeout > 0) || !Number.isFinite(timeout)) {
      return Promise.reject(new CromError(Status.Argument, `timeout: ${timeout} is not a number of seconds`));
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
    const ns = BigInt(Math.round(timeout * 1e9));
    this.asking++;
    const asked = this.line.then(() => this.once(bytes, ns, timeout, news));
    this.line = asked.catch(() => undefined).finally(() => {
      this.asking--;
      if (this.closing && this.asking === 0) this.destroy();
    });
    return asked;
  }

  /** Lets go of the handle, once the asks in line have ended. */
  close(): void {
    this.closing = true;
    if (this.asking === 0) this.destroy();
  }

  private once(bytes: Uint8Array, ns: bigint, timeout: number, news?: (feedback: F) => void): Promise<Outcome<R>> {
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
      const began = Date.now();
      clientAsk.async(this.handle, bytes, bytes.length, ns, heard, null, status, result, len, (error: unknown, code: number) => {
        koffi.unregister(heard);
        if (error) return reject(error);
        if (thrown !== undefined) return reject(thrown);
        if (code !== Status.Ok) return reject(new CromError(code as Status, this.why(code, timeout, Date.now() - began)));
        try {
          resolve({ status: endOf(status[0] as number), result: this.codecs.result.decode(copied(result[0], len[0] as number)) });
        } catch (e) {
          reject(e);
        }
      });
    });
  }

  // The library said why in the thread that waited, which Node cannot read (D-120): told
  // again from what can be seen here.
  private why(code: number, timeout: number, tookMs: number): string {
    if (code !== Status.Unanswered) return `asking ${this.name} failed`;
    if (shutdownRequested()) return `${this.name}: the process is being shut down`;
    const out = [false];
    if (clientReady(this.handle, out) === Status.Ok && !out[0]) return `${this.name}: nobody serves it`;
    if (tookMs < timeout * 1000 * 0.95) return `${this.name}: the server rejected the goal`;
    return `${this.name}: the goal did not end within ${timeout} s; the server was asked to stop`;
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

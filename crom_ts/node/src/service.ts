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

// Services (D-120): a server takes requests and answers them in its step, never waiting;
// a client asks and gets a Promise of the answer, waited for away from the thread of Node.

import { CromError, Status, type Codec, type Draft, type Message } from '@crom/types';
import { check, copied, koffi, lib, lastError, toldError, waitNs } from './lib.ts';

const Ticket = koffi.struct('crom_ticket_t', { client: 'uint64_t', seq: 'uint64_t' });
export const SERVICE_LAYOUT: Record<string, unknown> = { crom_ticket_t: Ticket };

const serve = lib.func('int crom_serve(void *, const char *, const char *, void *, _Out_ void **)');
const serverDestroy = lib.func('void crom_server_destroy(void *)');
const serverTake = lib.func('int crom_server_take(void *, _Out_ void **, _Out_ size_t *, _Out_ crom_ticket_t *, _Out_ bool *)');
const serverReply = lib.func('int crom_server_reply(void *, const crom_ticket_t *, const uint8_t *, size_t)');
const serverWait = lib.func('int crom_server_wait(void *, int64_t, _Out_ bool *)');
const serverLost = lib.func('uint64_t crom_server_lost(void *)');
const clientLost = lib.func('uint64_t crom_client_lost(void *)');
const AnswerFn = koffi.proto('int crom_answer_fn(void *user, const uint8_t *request, size_t len, void *reply)');
const serverServe = lib.func('int crom_server_serve(void *, crom_answer_fn *, void *, _Out_ size_t *, _Out_ void **)');
const replySet = lib.func('int crom_reply_set(void *, const uint8_t *, size_t)');
const clientDestroy = lib.func('void crom_client_destroy(void *)');
const clientReady = lib.func('int crom_client_ready(void *, _Out_ bool *)');
const clientCall = lib.func('int crom_client_call(void *, const uint8_t *, size_t, _Out_ uint64_t *)');
const clientTake = lib.func('int crom_client_take(void *, _Out_ void **, _Out_ size_t *, _Out_ uint64_t *, _Out_ bool *)');
const clientWait = lib.func('int crom_client_wait(void *, int64_t, _Out_ bool *)');
const clientAnswer = lib.func('int crom_client_answer(void *, _Out_ void **, _Out_ size_t *, _Out_ bool *)');
const serviceTimeoutNs = lib.func('int64_t crom_service_timeout()');
const clientAsk = lib.func('int crom_client_ask(void *, const uint8_t *, size_t, int64_t, _Out_ void **, _Out_ size_t *, _Out_ void **)');


/** Seconds a call to a service waits when no time is given, in every language (5). */
export function serviceTimeout(): number {
  return Number(serviceTimeoutNs()) / 1e9;
}

/** @internal Seconds of a wait (D-118): 0 does not wait, Infinity has no limit. */
export function waitNanos(seconds: unknown): bigint {
  return waitNs(seconds, 'wait');
}

/** A request a server took, and what its answer needs. */
export interface Request<Req = Message> {
  /** The decoded request sent by the client. */
  request: Req;
  /** @internal */ ticket: { client: number | bigint; seq: number | bigint };
}

/** Serves a service: requests taken and answered in the step, never waiting. */
export class Server<Req = Message, Res = Message> {
  /** The fully qualified service name. */
  readonly name: string;
  /** @internal */ handle: unknown;
  private readonly request: Codec<Req>;
  private readonly response: Codec<Res>;
  private waiting = 0;
  private serving = false;

  /** @internal */
  constructor(component: unknown, name: string, type: string, request: Codec<Req>, response: Codec<Res>) {
    const out: unknown[] = [null];
    check(serve(component, name, type, null, out));
    this.handle = out[0];
    this.name = name;
    this.request = request;
    this.response = response;
  }

  /** The next request not taken yet, oldest first. */
  take(): Request<Req> | undefined {
    const data: unknown[] = [null];
    const len = [0];
    const ticket: Record<string, number | bigint> = {};
    const available = [false];
    check(serverTake(this.open(), data, len, ticket, available));
    if (!available[0]) return undefined;
    return { request: this.request.decode(copied(data[0], len[0] as number)), ticket: ticket as Request['ticket'] };
  }

  /** Answers a request taken: fields not given take their defaults. */
  reply(taken: Request<Req>, response: Draft<Res>): void {
    const bytes = this.response.encode(response);
    check(serverReply(this.open(), taken.ticket, bytes, bytes.length));
  }

  /** Answers every request that arrived with `answer(request)`, and returns how many were
   * answered. A request that cannot be read, or for which `answer` throws, gets no answer:
   * the others are still answered (by the core, D-163) and the first error is thrown at the
   * end. `answer` runs here, before serve returns; it must not use this server. */
  serve(answer: (request: Req) => Draft<Res>): number {
    if (typeof answer !== 'function') throw new CromError(Status.Argument, 'answer is not a function');
    const handle = this.open();
    let thrown: unknown = undefined;
    // Called back in this thread, while crom_server_serve lasts: no other thread calls it.
    const code = koffi.register((_user: unknown, data: unknown, len: number | bigint, reply: unknown) => {
      let request: Req;
      try {
        request = this.request.decode(copied(data, len));
      } catch {
        return Status.Message;
      }
      try {
        const bytes = this.response.encode(answer(request));
        const set = replySet(reply, bytes, bytes.length) as number;
        if (set !== Status.Ok) throw new CromError(set as Status, lastError() ?? 'the response was refused');
        return Status.Ok;
      } catch (e) {
        if (thrown === undefined) thrown = e ?? new Error('answer threw');
        return Status.Argument;
      }
    }, koffi.pointer(AnswerFn));
    const served = [0];
    const said: unknown[] = [null];
    let status: number;
    this.serving = true;
    try {
      status = serverServe(handle, code, null, served, said) as number;
    } finally {
      this.serving = false;
      koffi.unregister(code);
    }
    const failed = status !== Status.Ok ? toldError(status, said[0]) : undefined;
    if (thrown !== undefined) throw thrown;
    if (failed) throw failed;
    return Number(served[0]);
  }

  /** Resolves when a request is there (true), or after `seconds` (false), without holding up
   * the event loop: a server that serves without a rate of its own (D-136).
   * `while (ok()) if (await add.wait(1)) add.serve(answer);` */
  wait(seconds: number): Promise<boolean> {
    const ns = waitNanos(seconds);
    const handle = this.open();
    this.waiting++;
    return new Promise((resolve, reject) => {
      const pending = [false];
      serverWait.async(handle, ns, pending, (error: unknown, code: number) => {
        this.waiting--;
        if (error) return reject(error);
        try {
          check(code);
          resolve(pending[0] === true);
        } catch (e) {
          reject(e);
        }
      });
    });
  }

  /** @internal Whether a wait uses its handle now. */
  inWait(): boolean {
    return this.waiting > 0;
  }

  /** How many requests it lost: overwritten in their clients' histories before it took them
   * (D-171). Each client is told which: its take() throws Status.Lost. */
  lost(): number {
    return Number(serverLost(this.open()));
  }

  /** Releases the service server and its port. */
  close(): void {
    if (this.waiting > 0) throw new CromError(Status.WouldBlock, `server of ${this.name}: closed while it waits`);
    if (this.handle) serverDestroy(this.handle);
    this.handle = null;
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, `server of ${this.name} is closed`);
    // The wait uses the handle in another thread: one call at a time.
    if (this.waiting > 0) throw new CromError(Status.WouldBlock, `server of ${this.name}: it waits for requests`);
    if (this.serving) throw new CromError(Status.WouldBlock, `server of ${this.name}: used by the answer of its own serve`);
    return this.handle;
  }
}

/** Asks a service. A handle is used by one call at a time: asks wait in line for each
 * other, and the other calls are refused while one is in flight. */
export class Client<Req = Message, Res = Message> {
  /** The fully qualified service name. */
  readonly name: string;
  /** @internal */ handle: unknown;
  private readonly request: Codec<Req>;
  private readonly response: Codec<Res>;
  private line: Promise<unknown> = Promise.resolve();
  private asking = 0;
  private closing = false;

  /** @internal */
  constructor(handle: unknown, name: string, request: Codec<Req>, response: Codec<Res>) {
    this.handle = handle;
    this.name = name;
    this.request = request;
    this.response = response;
  }

  /** Whether a server of the service is there. */
  ready(): boolean {
    const out = [false];
    check(clientReady(this.free('ready'), out));
    return out[0] === true;
  }

  /** Sends a request without waiting: for a step, which looks at answer() or take() in later
   * cycles. Its number, which take() gives with its answer. */
  call(request: Draft<Req>): bigint {
    const bytes = this.request.encode(request);
    const seq = [0n];
    check(clientCall(this.free('call'), bytes, bytes.length, seq));
    return BigInt(seq[0] as number | bigint);
  }

  /** How many of its calls it was told were lost (D-171): answers overwritten before it took
   * them, and requests its server lost. */
  lost(): number {
    return Number(clientLost(this.free('lost')));
  }

  /** The next answer that arrived, with the number of the request it answers (what call()
   * gave), or undefined: for several requests in flight. Throws Status.Lost once for each loss,
   * before the answers left: answers overwritten before they were taken, or requests its
   * server lost (D-171). */
  take(): [bigint, Res] | undefined {
    const data: unknown[] = [null];
    const len = [0];
    const seq = [0n];
    const available = [false];
    check(clientTake(this.free('take'), data, len, seq, available));
    if (!available[0]) return undefined;
    return [BigInt(seq[0] as number | bigint), this.response.decode(copied(data[0], len[0] as number))];
  }

  /** Resolves when an answer may have arrived (true), or after `seconds` (false; 0 does not
   * wait, Infinity has no limit), away from the thread of Node; take() or answer() then. Not
   * for a step. Other calls on the client are refused meanwhile. */
  wait(seconds: number): Promise<boolean> {
    const ns = waitNs(seconds, 'wait');
    const handle = this.free('wait');
    this.asking++;
    const waited = new Promise<boolean>((resolve, reject) => {
      const arrived = [false];
      clientWait.async(handle, ns, arrived, (error: unknown, code: number) => {
        this.asking--;
        if (this.closing && this.asking === 0) this.destroy();
        if (error) return reject(error);
        try {
          check(code);
          resolve(arrived[0] === true);
        } catch (e) {
          reject(e);
        }
      });
    });
    // An ask made meanwhile waits in line behind it: one call on the handle at a time.
    this.line = waited.catch(() => undefined);
    return waited;
  }

  /** The answer to the last request sent with call(), once, when it has arrived. */
  answer(): Res | undefined {
    const data: unknown[] = [null];
    const len = [0];
    const available = [false];
    check(clientAnswer(this.free('answer'), data, len, available));
    return available[0] ? this.response.decode(copied(data[0], len[0] as number)) : undefined;
  }

  /** Asks and gets the answer: waits for a server if there is none yet, and for at most
   * `timeout` seconds in all (serviceTimeout() if none is given; CromError with
   * Status.Unanswered after). The wait is in a thread away from Node's; not for a step,
   * which uses call() and answer(). */
  ask(request: Draft<Req>, timeout = serviceTimeout()): Promise<Res> {
    let bytes: Uint8Array;
    let ns: bigint;
    try {
      ns = waitNs(timeout, 'timeout');
      this.open();
      bytes = this.request.encode(request);
    } catch (e) {
      return Promise.reject(e);
    }
    this.asking++;
    // Settled once the handle is free again: the next call is not refused as in flight.
    const asked = this.line.then(() => this.once(bytes, ns)).finally(() => {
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

  private once(bytes: Uint8Array, ns: bigint): Promise<Res> {
    return new Promise((resolve, reject) => {
      const answer: unknown[] = [null];
      const len = [0];
      const said: unknown[] = [null];
      clientAsk.async(this.handle, bytes, bytes.length, ns, answer, len, said, (error: unknown, status: number) => {
        if (error) return reject(error);
        if (status !== Status.Ok) return reject(toldError(status, said[0]));
        try {
          // Copied at once: the library's buffer is only valid until the next call.
          resolve(this.response.decode(copied(answer[0], len[0] as number)));
        } catch (e) {
          reject(e);
        }
      });
    });
  }

  private open(): void {
    if (this.closing || !this.handle) throw new CromError(Status.Closed, `client of ${this.name} is closed`);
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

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
import { check, copied, koffi, lib, toldError } from './lib.ts';

const Ticket = koffi.struct('crom_ticket_t', { client: 'uint64_t', seq: 'uint64_t' });
export const SERVICE_LAYOUT: Record<string, unknown> = { crom_ticket_t: Ticket };

const serve = lib.func('int crom_serve(void *, const char *, const char *, void *, _Out_ void **)');
const serverDestroy = lib.func('void crom_server_destroy(void *)');
const serverTake = lib.func('int crom_server_take(void *, _Out_ void **, _Out_ size_t *, _Out_ crom_ticket_t *, _Out_ bool *)');
const serverReply = lib.func('int crom_server_reply(void *, const crom_ticket_t *, const uint8_t *, size_t)');
const serverWait = lib.func('int crom_server_wait(void *, int64_t, _Out_ bool *)');
const clientCreate = lib.func('int crom_client_create(void *, const char *, const char *, void *, _Out_ void **)');
const clientDestroy = lib.func('void crom_client_destroy(void *)');
const clientReady = lib.func('int crom_client_ready(void *, _Out_ bool *)');
const clientCall = lib.func('int crom_client_call(void *, const uint8_t *, size_t, void *)');
const clientAnswer = lib.func('int crom_client_answer(void *, _Out_ void **, _Out_ size_t *, _Out_ bool *)');
const serviceTimeoutNs = lib.func('int64_t crom_service_timeout()');
const clientAsk = lib.func('int crom_client_ask(void *, const uint8_t *, size_t, int64_t, _Out_ void **, _Out_ size_t *, _Out_ void **)');


// Seconds of a wait, as nanoseconds: a finite number, zero or more.
/** @internal */
/** Seconds a call to a service waits when no time is given, in every language (5). */
export function serviceTimeout(): number {
  return Number(serviceTimeoutNs()) / 1e9;
}

export function waitNanos(seconds: unknown): bigint {
  if (typeof seconds !== 'number' || !Number.isFinite(seconds) || seconds < 0 || seconds >= 2 ** 63 / 1e9) {
    throw new CromError(Status.Argument, `wait: ${String(seconds)} is not a number of seconds, zero or more`);
  }
  return BigInt(Math.round(seconds * 1e9));
}

/** A request a server took, and what its answer needs. */
export interface Request<Req = Message> {
  request: Req;
  /** @internal */ ticket: { client: number | bigint; seq: number | bigint };
}

/** Serves a service: requests taken and answered in the step, never waiting. */
export class Server<Req = Message, Res = Message> {
  readonly name: string;
  /** @internal */ handle: unknown;
  private readonly request: Codec<Req>;
  private readonly response: Codec<Res>;
  private waiting = 0;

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

  /** Answers every request that arrived with `answer(request)`, and returns how many there
   * were. A request for which `answer` throws gets no answer: the others are still answered
   * and the first error is thrown at the end. */
  serve(answer: (request: Req) => Draft<Res>): number {
    if (typeof answer !== 'function') throw new CromError(Status.Argument, 'answer is not a function');
    let count = 0;
    let failed: unknown = undefined;
    for (let taken = this.take(); taken !== undefined; taken = this.take()) {
      try {
        this.reply(taken, answer(taken.request));
        count++;
      } catch (e) {
        if (failed === undefined) failed = e;
      }
    }
    if (failed !== undefined) throw failed;
    return count;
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
  busy(): boolean {
    return this.waiting > 0;
  }

  close(): void {
    if (this.waiting > 0) throw new CromError(Status.WouldBlock, `server of ${this.name}: closed while it waits`);
    if (this.handle) serverDestroy(this.handle);
    this.handle = null;
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, `server of ${this.name} is closed`);
    // The wait uses the handle in another thread: one call at a time.
    if (this.waiting > 0) throw new CromError(Status.WouldBlock, `server of ${this.name}: it waits for requests`);
    return this.handle;
  }
}

/** Asks a service. A handle is used by one call at a time: asks wait in line for each
 * other, and the other calls are refused while one is in flight. */
export class Client<Req = Message, Res = Message> {
  readonly name: string;
  /** @internal */ handle: unknown;
  private readonly request: Codec<Req>;
  private readonly response: Codec<Res>;
  private line: Promise<unknown> = Promise.resolve();
  private asking = 0;
  private closing = false;

  /** @internal */
  constructor(component: unknown, name: string, type: string, request: Codec<Req>, response: Codec<Res>) {
    const out: unknown[] = [null];
    check(clientCreate(component, name, type, null, out));
    this.handle = out[0];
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

  /** Sends a request without waiting: for a step, which looks at answer() in later cycles. */
  call(request: Draft<Req>): void {
    const bytes = this.request.encode(request);
    check(clientCall(this.free('call'), bytes, bytes.length, null));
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
    if (!(timeout > 0) || !Number.isFinite(timeout)) {
      return Promise.reject(new CromError(Status.Argument, `timeout: ${timeout} is not a number of seconds`));
    }
    let bytes: Uint8Array;
    try {
      this.open();
      bytes = this.request.encode(request);
    } catch (e) {
      return Promise.reject(e);
    }
    const ns = BigInt(Math.round(timeout * 1e9));
    this.asking++;
    const asked = this.line.then(() => this.once(bytes, ns));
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

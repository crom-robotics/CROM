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

// libcrom_c, loaded with koffi: the only way to the core (D-88). Nothing of CROM waits on the
// thread of Node nor in the pool of libuv: the turns of runs (Watched) and the waits of the
// program (waitOff) are rung on sockets the event loop watches (D-120, D-168).

import { existsSync } from 'node:fs';
import { Socket } from 'node:net';
import { join } from 'node:path';
import { CromError, Status } from '@crom/types';

/** The version of the C interface this package was written for (Aud-23): it runs with a
 * library of the same major version and this minor or a later one. */
export const ABI_MAJOR = 1;
/** Minor version of the C ABI expected by this binding. */
export const ABI_MINOR = 14;

// koffi is built with this package, from its source, without the network (D-120).
const koffi = require('koffi') as typeof import('koffi');

// Where libcrom_c is: CROM_LIB, or the lib/ of a prefix of the environment.
function where(): string {
  const given = process.env['CROM_LIB'];
  if (given) return given;
  const prefixes = [process.env['AMENT_PREFIX_PATH'], process.env['CONDA_PREFIX']]
    .flatMap((v) => (v ?? '').split(':'))
    .filter((p) => p !== '');
  for (const prefix of prefixes) {
    const path = join(prefix, 'lib', 'libcrom_c.so');
    if (existsSync(path)) return path;
  }
  throw new CromError(Status.Io, 'libcrom_c.so not found: source the CROM install, or set CROM_LIB');
}

export const lib = koffi.load(where());

const abiMajor = lib.func('uint32_t crom_abi_major(void)');
const abiMinor = lib.func('uint32_t crom_abi_minor(void)');
export const lastError = lib.func('const char * crom_last_error(void)');
export const stringFree = lib.func('void crom_string_free(void *)');

{
  const [major, minor] = [abiMajor() as number, abiMinor() as number];
  if (major !== ABI_MAJOR || minor < ABI_MINOR) {
    throw new CromError(
      Status.Internal,
      `libcrom_c implements interface ${major}.${minor}, but this package was written for interface ${ABI_MAJOR}.${ABI_MINOR}`,
    );
  }
}

/** @internal A struct of the C interface that starts with its size (Aud-23), as this package
 * knows it: what it hands to the library, so that no more of it is read or written. */
export function sized(type: unknown): Record<string, unknown> {
  return { size: koffi.sizeof(type as never) };
}

/** @internal A list the library gives: stepped by the size of its first (Aud-23), which may
 * be larger than the struct this package knows. */
export function decodeList(pointer: unknown, type: unknown, count: number): Record<string, unknown>[] {
  if (count === 0 || !pointer) return [];
  const first = koffi.decode(pointer, type as never) as Record<string, unknown>;
  const step = Number(first['size']);
  const all = [first];
  for (let i = 1; i < count; i++) all.push(koffi.decode(pointer, i * step, type as never) as Record<string, unknown>);
  return all;
}

/** Turns a failed call of the C interface into a CromError. */
export function check(status: number): void {
  if (status !== 0) {
    throw new CromError(status as Status, lastError() ?? 'unknown failure');
  }
}

/** @internal No limit to a wait (CROM_WAIT_FOREVER). */
export const WAIT_FOREVER = 9223372036854775807n;

/** @internal Seconds of a wait as the core takes them (D-118): 0 does not wait, Infinity has
 * no limit; negative, NaN or not a number is refused. */
export function waitNs(seconds: unknown, what: string): bigint {
  if (typeof seconds !== 'number' || Number.isNaN(seconds) || seconds < 0) {
    throw new CromError(Status.Argument, `${what}: ${String(seconds)} is not a number of seconds, zero or more`);
  }
  const ns = Math.round(seconds * 1e9);
  return ns >= 2 ** 63 ? WAIT_FOREVER : BigInt(ns);
}

const durationNsC = lib.func('int crom_duration_ns(double, const char *, _Out_ int64_t *)');

/** @internal How long something lasts (validFor, maxAge, periods, deadlines), in seconds, as
 * the nanoseconds of the core: converted and judged by the core, as in every language (D-166):
 * negative, NaN, infinite, or under half a nanosecond but not zero is refused. */
export function durationNs(seconds: unknown, what: string): bigint {
  if (typeof seconds !== 'number') {
    throw new CromError(Status.Argument, `${what}: ${String(seconds)} is not a number of seconds`);
  }
  const out = [0n];
  check(durationNsC(seconds, text(what, 'what'), out));
  return BigInt(out[0] as bigint | number);
}

/** Text for the C interface: refused if it has a NUL in it. */
// The words of the core for the states and transitions of the life cycle, by their numbers.
const stateName = lib.func('const char * crom_state_name(int32_t)');
const transitionName = lib.func('const char * crom_transition_name(int32_t)');
/** The word of the core for the state `n` (a crom_state_t), or undefined. */
export const stateWord = (n: number): string | undefined => (stateName(n) as string | null) ?? undefined;
/** The word of the core for the transition `n` (a crom_transition_t), or undefined. */
export const transitionWord = (n: number): string | undefined => (transitionName(n) as string | null) ?? undefined;

export function text(value: string, what: string): string {
  if (typeof value !== 'string') throw new CromError(Status.Argument, `${what} is not a string`);
  if (value.includes('\0')) throw new CromError(Status.Argument, `${what} contains a NUL character`);
  return value;
}

/** A text the library made and the caller frees, as a string. */
export function taken(pointer: unknown): string {
  try {
    return koffi.decode(pointer, 'char', -1) as string;
  } finally {
    stringFree(pointer);
  }
}

/** The failure of a call that waited in a pool thread, with the text the library gave in its
 * `error` output (crom_last_error() of that thread is out of reach, D-120). */
export function toldError(status: number, error: unknown): CromError {
  return new CromError(status as Status, error ? taken(error) : 'it failed, and the library said nothing more');
}

/** Bytes the library lent, copied: they are only valid until its next call. */
export function copied(pointer: unknown, len: number | bigint): Uint8Array {
  if (Number(len) === 0) return new Uint8Array(0);
  return new Uint8Array(koffi.view(pointer, Number(len)) as ArrayBuffer).slice();
}

/** @internal What the core rings on a socket it gave (crom_turns_watch, crom_bridge_watch),
 * watched by the event loop of Node: a wait that holds no thread of the pool of libuv (D-168),
 * which the waits of the program use and could take up. One waiter at a time. */
export class Watched {
  private readonly socket: Socket;
  private wake: (() => void) | null = null;
  private failed: Error | null = null;

  constructor(fd: number) {
    this.socket = new Socket({ fd, readable: true, writable: false });
    // What it says is only "look": what changed is asked of the core.
    this.socket.on('data', () => this.ring());
    this.socket.on('error', (e: Error) => {
      this.failed = e;
      this.ring();
    });
  }

  private ring(): void {
    const wake = this.wake;
    this.wake = null;
    wake?.();
  }

  /** What `look` (which never waits) finds, as soon as it finds something. */
  async until<T>(look: () => T | undefined): Promise<T> {
    for (;;) {
      const found = look();
      if (found !== undefined) return found;
      if (this.failed) throw new CromError(Status.Io, `the socket the core rings failed: ${this.failed.message}`);
      // Nothing runs between the look and this: a ring that comes now wakes it.
      await new Promise<void>((resolve) => {
        this.wake = resolve;
      });
    }
  }

  /** Lets go of the socket: once the core rings it no more. */
  close(): void {
    this.socket.destroy();
  }
}

/** @internal The kinds of crom_wait_kind_t. */
export const WAIT = {
  in: 1, server: 2, client: 3, clientAsk: 4, actionClient: 5, actionAsk: 6, rate: 7, modeRequest: 8, asked: 9,
} as const;

/** @internal How a wait off the threads of Node ended: its `code`, `how`, `data` (copied),
 * and `now` and `why` as the library gave them (texts the caller takes). A failure rejects. */
export interface WaitEnd {
  code: number;
  how: number;
  data: Uint8Array;
  now: unknown;
  why: unknown;
}

const waitsCreate = lib.func('int crom_waits_create(_Out_ void **, _Out_ int *)');
const waitStart = lib.func('int crom_wait_start(void *, int32_t, void *, int64_t, const uint8_t *, size_t, _Out_ uint64_t *)');
const waitTake = lib.func(
  'int crom_wait_take(void *, _Out_ uint64_t *, _Out_ bool *, _Out_ int32_t *, _Out_ int32_t *, _Out_ int32_t *, _Out_ void **, _Out_ size_t *, _Out_ void **, _Out_ void **, _Out_ void **, _Out_ bool *)',
);

// The waits of the program (D-168): each in a thread of CROM of its own, rung on a socket the
// event loop watches, so no wait of CROM sits in the pool of libuv, where a fifth one would
// queue behind four that go on. Made at the first wait; the socket keeps the process alive
// only while a wait is in flight.
class Waiter {
  private readonly handle: unknown;
  private readonly socket: Socket;
  private readonly pending = new Map<bigint, { end: (e: WaitEnd) => void; fail: (e: unknown) => void; news?: (data: Uint8Array) => void }>();

  constructor() {
    const made: unknown[] = [null];
    const fd = [0];
    check(waitsCreate(made, fd));
    this.handle = made[0];
    this.socket = new Socket({ fd: fd[0]!, readable: true, writable: false });
    this.socket.on('data', () => this.drain());
    this.socket.on('error', (e: Error) => {
      for (const [, w] of this.pending) w.fail(new CromError(Status.Io, `the socket of the waits failed: ${e.message}`));
      this.pending.clear();
    });
    this.socket.unref();
  }

  start(kind: number, handle: unknown, ns: bigint, data: Uint8Array | null, news?: (data: Uint8Array) => void): Promise<WaitEnd> {
    return new Promise((end, fail) => {
      const token = [0n];
      check(waitStart(this.handle, kind, handle, ns, data, data ? data.length : 0, token));
      const key = BigInt(token[0] as bigint | number);
      this.pending.set(key, { end, fail, ...(news ? { news } : {}) });
      if (this.pending.size === 1) this.socket.ref();
    });
  }

  // Everything the waits said, never waiting.
  private drain(): void {
    for (;;) {
      const token = [0n];
      const last = [false];
      const status = [0];
      const code = [0];
      const how = [0];
      const data: unknown[] = [null];
      const len = [0];
      const now: unknown[] = [null];
      const why: unknown[] = [null];
      const error: unknown[] = [null];
      const took = [false];
      check(waitTake(this.handle, token, last, status, code, how, data, len, now, why, error, took));
      if (!took[0]) return;
      const key = BigInt(token[0] as bigint | number);
      const w = this.pending.get(key);
      const bytes = copied(data[0], len[0] as number);
      if (!last[0]) {
        w?.news?.(bytes);
        continue;
      }
      this.pending.delete(key);
      if (this.pending.size === 0) this.socket.unref();
      if (!w) {
        for (const t of [now[0], why[0], error[0]]) if (t) stringFree(t);
        continue;
      }
      if (status[0] !== Status.Ok) {
        for (const t of [now[0], why[0]]) if (t) stringFree(t);
        w.fail(toldError(status[0] as number, error[0]));
        continue;
      }
      if (error[0]) stringFree(error[0]);
      w.end({ code: code[0] as number, how: how[0] as number, data: bytes, now: now[0], why: why[0] });
    }
  }
}

let waiter: Waiter | undefined;

/** @internal Waits `kind` on `handle` (at most `ns`) in a thread of CROM, never in the pool of
 * libuv; `news` gets what an ask of an action tells while it waits. */
export function waitOff(kind: number, handle: unknown, ns: bigint, data: Uint8Array | null = null, news?: (data: Uint8Array) => void): Promise<WaitEnd> {
  try {
    waiter ??= new Waiter();
    return waiter.start(kind, handle, ns, data, news);
  } catch (e) {
    return Promise.reject(e);
  }
}

export { koffi };

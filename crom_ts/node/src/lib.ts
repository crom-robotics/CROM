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

// libcrom_c, loaded with koffi: the only way to the core (D-88). Nothing here waits on the
// thread of Node: the turns of runs are rung on a socket the event loop watches (Watched);
// the waits of the program are called asynchronously, in the pool of libuv (D-120).

import { existsSync } from 'node:fs';
import { Socket } from 'node:net';
import { join } from 'node:path';
import { CromError, Status } from '@crom/types';

/** The version of the C interface this package was written for (Aud-23): it runs with a
 * library of the same major version and this minor or a later one. */
export const ABI_MAJOR = 1;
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

export { koffi };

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

// Starting and stopping a program, as in ROS 2 (D-129):
//
//   init();
//   while (ok()) { ... }
//
// init() takes SIGINT and SIGTERM: the first asks for an orderly stop, a second ends the
// program at once. They are taken by the core, not by Node: a program that listens to them
// itself (process.on('SIGINT')) does not call init() and runs with handleSignals: false.

import { CromError, Status } from '@crom/types';
import { check, lib, taken, text } from './lib.ts';

const initLib = lib.func('int crom_init(int, const char **)');
const okLib = lib.func('bool crom_ok(void)');
const shutdownLib = lib.func('int crom_shutdown(const char *)');
const whyLib = lib.func('int crom_why(_Out_ int32_t *, _Out_ int32_t *, _Out_ void **)');
const clearLib = lib.func('void crom_shutdown_clear(void)');

/** What stopped the program: the first cause, kept. */
export interface Why {
  /** 'signal' (SIGINT, Ctrl-C, or SIGTERM) or 'requested' (shutdown()). */
  kind: 'signal' | 'requested';
  /** The number of the signal; 0 when the program asked. */
  signal: number;
  /** What it says, ready to print: 'SIGINT (Ctrl-C)', or the reason given. */
  text: string;
}

let hooked = false;

// The name of the program, as a terminal shows it: its script, without its extension.
function program(): string {
  const script = process.argv[1] ?? 'node';
  return script.slice(script.lastIndexOf('/') + 1).replace(/\.(c|m)?js$/, '');
}

/** Takes the signals for the whole program; what run() does unless handleSignals is false. */
export function takeSignals(args?: string[]): void {
  const given = args ?? process.argv.slice(1);
  given.forEach((a: string) => text(a, 'an argument'));
  check(initLib(given.length, given.length ? given : null));
}

/**
 * Starts a program as in ROS 2: SIGINT and SIGTERM ask for an orderly stop, the components
 * take their settings from `args` (the script and its arguments by default: `--ros-args ...`),
 * and a CromError nobody catches is said in one line, `program: what happened`, ending with
 * 1. A try of the program still gets its errors first; other errors are told as Node does.
 */
export function init(args?: string[]): void {
  takeSignals(args);
  if (hooked) return;
  hooked = true;
  process.on('uncaughtException', (error) => {
    if (error instanceof CromError) {
      process.stderr.write(`${program()}: ${error.message}\n`);
    } else {
      process.stderr.write(`${error instanceof Error && error.stack ? error.stack : String(error)}\n`);
    }
    process.exit(1);
  });
}

/** Whether to go on: no stop was asked (Ctrl-C, SIGTERM, shutdown()). The first call takes
 * the signals if init() did not. */
export function ok(): boolean {
  return okLib() as boolean;
}

/** Asks the program to stop, saying why: ok() turns false and every wait of CROM wakes. */
export function shutdown(reason = ''): void {
  check(shutdownLib(text(reason, 'the reason')));
}

/** What stopped the program, or null. */
export function why(): Why | null {
  const kind = [0];
  const signal = [0];
  const said: unknown[] = [null];
  check(whyLib(kind, signal, said));
  if (kind[0] === 0) return null;
  const words = said[0] === null ? '' : taken(said[0]);
  if (kind[0] !== 1 && kind[0] !== 2) throw new CromError(Status.Argument, `unknown cause ${kind[0]}`);
  return { kind: kind[0] === 1 ? 'signal' : 'requested', signal: signal[0]!, text: words };
}

/** Forgets a stop and its cause: for tests, and a program that handled it and goes on. */
export function clearShutdown(): void {
  clearLib();
}

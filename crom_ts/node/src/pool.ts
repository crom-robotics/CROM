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

// Management that waits, without stopping the thread of Node (D-149): calls of the C
// interface that wait (asking other machines, a component taking a rule) are made in worker
// threads, which read crom_last_error() in the thread that failed, so that every reason
// arrives whole. The answer is a Promise; the thread of Node goes on meanwhile. Two lanes,
// a worker each: looking (watches and views) and acting (rewiring, following traces), so that
// a change that waits for a component, or traces followed for seconds, never holds a look.

import { join } from 'node:path';
import { Worker } from 'node:worker_threads';
import { CromError, Status } from '@crom/types';

/** What the worker does: the name of a call and its arguments. */
export type Op =
  | { op: 'ports' }
  | { op: 'remap' | 'check'; node: string; rules: Record<string, string>; whenReady?: number; timeout?: number }
  | { op: 'reset'; node: string; timeout?: number }
  | { op: 'view'; what: string; argument?: string }
  | { op: 'watch.create' }
  | { op: 'watch.look' | 'watch.usage' | 'watch.close'; watch: number }
  | { op: 'watch.graph'; watch: number; all: boolean };

/** What the worker answers: a value, or the status and reason of a failure. */
export type Reply = { id: number; ok: true; value: unknown } | { id: number; ok: false; status: number; message: string };

type Flight = Map<number, { resolve: (v: unknown) => void; reject: (e: unknown) => void }>;

function fail(flight: Flight, why: string): void {
  for (const p of flight.values()) p.reject(new CromError(Status.Io, `the worker of @crom/node ended: ${why}`));
}

let next = 1;

// One worker and what it has not answered; a new one when the last ended.
class Lane {
  private worker: Worker | null = null;
  private pending: Flight = new Map();

  // The worker and what it had in flight are let go: the next request starts another.
  private release(): Flight {
    const flight = this.pending;
    this.worker = null;
    this.pending = new Map();
    return flight;
  }

  private started(): Worker {
    if (this.worker) return this.worker;
    const w = new Worker(join(__dirname, 'worker.js'), { env: process.env });
    w.on('message', (value) => {
      if (this.worker !== w) return;
      const r = value as Reply;
      const p = this.pending.get(r.id);
      if (!p) return;
      this.pending.delete(r.id);
      if (this.pending.size === 0) w.unref();
      if (r.ok) p.resolve(r.value);
      else p.reject(new CromError(r.status as Status, r.message));
    });
    w.on('error', (e) => {
      if (this.worker === w) fail(this.release(), e.message);
    });
    w.on('exit', (code) => {
      if (this.worker === w) fail(this.release(), `exit ${code}`);
    });
    // Idle, it does not keep the program alive.
    w.unref();
    this.worker = w;
    return w;
  }

  ask<T>(request: Op): Promise<T> {
    const w = this.started();
    const id = next++;
    return new Promise<T>((resolve, reject) => {
      this.pending.set(id, { resolve: resolve as (v: unknown) => void, reject });
      w.ref();
      w.postMessage({ id, ...request });
    });
  }

  // Lets the worker go: what it had in flight, and when it has ended; null if there is none.
  halt(): { flight: Flight; ended: Promise<number> } | null {
    const w = this.worker;
    if (!w) return null;
    const flight = this.release();
    // An answer that comes now is ignored: it would let the program end before the worker does.
    w.ref();
    return { flight, ended: w.terminate() };
  }
}

const looking = new Lane();
const acting = new Lane();

/** Whether `request` may wait long: a change (or its check), or traces followed for a while. */
export function acts(request: Op): boolean {
  if (request.op === 'view') return request.what.startsWith('trace ');
  return request.op === 'remap' || request.op === 'check' || request.op === 'reset';
}

/** Asks the worker of its lane; the answer comes as a Promise. */
export function ask<T>(request: Op): Promise<T> {
  return (acts(request) ? acting : looking).ask<T>(request);
}

/** Ends the workers (what is in flight fails); the next call starts others. */
export async function stopWorker(): Promise<void> {
  const halted = [looking.halt(), acting.halt()].filter((h) => h !== null);
  await Promise.all(halted.map((h) => h.ended));
  // Failed here, as the stop ends: whoever awaits the stop is told at once.
  for (const h of halted) fail(h.flight, 'stopped');
}

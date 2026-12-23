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
// interface that wait (asking other machines, a component taking a rule) are made in one
// worker thread, which reads crom_last_error() in the thread that failed, so that every
// reason arrives whole. The answer is a Promise; the thread of Node goes on meanwhile.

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
  | { op: 'watch.look' | 'watch.close'; watch: number }
  | { op: 'watch.graph'; watch: number; all: boolean };

/** What the worker answers: a value, or the status and reason of a failure. */
export type Reply = { id: number; ok: true; value: unknown } | { id: number; ok: false; status: number; message: string };

let worker: Worker | null = null;
let next = 1;
const pending = new Map<number, { resolve: (v: unknown) => void; reject: (e: unknown) => void }>();

// Every request in flight fails with the reason; the next one starts another worker.
function lost(why: string): void {
  worker = null;
  for (const p of pending.values()) p.reject(new CromError(Status.Io, `the worker of @crom/node ended: ${why}`));
  pending.clear();
}

function started(): Worker {
  if (worker) return worker;
  const w = new Worker(join(__dirname, 'worker.js'), { env: process.env });
  w.on('message', (value) => {
    const r = value as Reply;
    const p = pending.get(r.id);
    if (!p) return;
    pending.delete(r.id);
    if (pending.size === 0) w.unref();
    if (r.ok) p.resolve(r.value);
    else p.reject(new CromError(r.status as Status, r.message));
  });
  w.on('error', (e) => lost(e.message));
  w.on('exit', (code) => {
    if (worker === w) lost(`exit ${code}`);
  });
  // Idle, it does not keep the program alive.
  w.unref();
  worker = w;
  return w;
}

/** Asks the worker; the answer comes as a Promise. */
export function ask<T>(request: Op): Promise<T> {
  const w = started();
  const id = next++;
  return new Promise<T>((resolve, reject) => {
    pending.set(id, { resolve: resolve as (v: unknown) => void, reject });
    w.ref();
    w.postMessage({ id, ...request });
  });
}

/** Ends the worker (what is in flight fails); the next call starts another. */
export async function stopWorker(): Promise<void> {
  const w = worker;
  if (!w) return;
  worker = null;
  await w.terminate();
  lost('stopped');
}

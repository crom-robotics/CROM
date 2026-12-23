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

// The worker of pool.ts: it makes the calls that wait, one at a time, in its own thread.

import { parentPort } from 'node:worker_threads';
import { CromError, Status } from '@crom/types';
import { SystemWatch, systemView, systemWatch } from './observe.ts';
import type { Op } from './pool.ts';
import * as remote from './remote.ts';

const watches = new Map<number, SystemWatch>();
let nextWatch = 1;

function watchOf(id: number): SystemWatch {
  const w = watches.get(id);
  if (!w) throw new CromError(Status.Closed, 'the system watch is closed');
  return w;
}

function run(r: Op): unknown {
  switch (r.op) {
    case 'ports':
      return remote.ports();
    case 'remap':
      return remote.remap(r.node, r.rules, { whenReady: r.whenReady, timeout: r.timeout });
    case 'check':
      return remote.check(r.node, r.rules, { whenReady: r.whenReady, timeout: r.timeout });
    case 'reset':
      return remote.reset(r.node, { timeout: r.timeout });
    case 'view':
      return systemView(r.what as never, r.argument);
    case 'watch.create': {
      const id = nextWatch++;
      watches.set(id, systemWatch());
      return id;
    }
    case 'watch.look':
      return watchOf(r.watch).look();
    case 'watch.graph':
      return watchOf(r.watch).graph(r.all);
    case 'watch.usage':
      return watchOf(r.watch).usage();
    case 'watch.close':
      watches.get(r.watch)?.close();
      watches.delete(r.watch);
      return null;
  }
}

parentPort?.on('message', (value) => {
  const { id, ...request } = value as Op & { id: number };
  try {
    parentPort?.postMessage({ id, ok: true, value: run(request as Op) });
  } catch (e) {
    const status = e instanceof CromError ? e.status : Status.Io;
    parentPort?.postMessage({ id, ok: false, status, message: e instanceof Error ? e.message : String(e) });
  }
});

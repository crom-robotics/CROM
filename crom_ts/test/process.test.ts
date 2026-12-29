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

// Runs without a component (D-124): of the component of the process, its main run driving
// the life cycle and its activities following it. A file of its own: a process has one.

import { rmSync } from 'node:fs';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { Component, CromError, info, log, now, run, Status, warn } from '@crom/node';

const dir = `/dev/shm/crom-ts-process-${process.pid}`;
// Gone when the process ends: what closes after the tests does not make it again.
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '48';
process.env['CROM_AUTOSTART'] = '0';

test('a program runs cycles with no component: of the process, as one life cycle', async () => {
  assert(now() > 0n);
  let fast = 0;
  let slow = 0;
  let done = false;
  const seen: string[] = [];
  // The activity waits for the main run: before it, the process is not active.
  const activity = run({ hz: 200, name: 'fast' }, (cycle) => {
    fast++;
    if (done) cycle.stop();
  });
  await new Promise((resolve) => setTimeout(resolve, 100));
  assert.equal(fast, 0, 'no step before the main run takes the process to work');
  // Whoever reads /rosout, there before the process says anything (D-189).
  const watcher = new Component('watcher');
  const rosout = watcher.connectIn('/rosout', 'rcl_interfaces/msg/Log', { depth: 1000 });
  const main = run({ hz: 50, onTransition: (t) => (seen.push(t), true) }, (cycle) => {
    slow++;
    // Nothing in hand: it says things as the process.
    info(`a step of the process says ${slow}`);
    if (slow === 1) warn('and warns once');
    if (slow === 10) {
      done = true;
      cycle.stop();
    }
  });
  const [m, a] = await Promise.all([main, activity]);
  assert.equal(m.steps, 10);
  assert(a.steps > 10, `${a.steps} fast steps`);
  assert.deepEqual(seen, ['configure', 'activate']);
  // What the steps said reached /rosout, as the node called as the program (its script).
  const lines = rosout.drain().map(([m]) => m as unknown as { name: string; level: number; msg: string });
  assert.deepEqual(
    lines.map((l) => [l.name, l.level, l.msg]),
    [['process_test', 20, 'a step of the process says 1'], ['process_test', 30, 'and warns once']].concat(
      Array.from({ length: 9 }, (_, i) => ['process_test', 20, `a step of the process says ${i + 2}`]),
    ),
  );
  watcher.close();
  assert.throws(() => log('loud' as never, 'no such level'), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  // An activity has no life cycle of its own, and one name runs once at a time.
  await assert.rejects(
    run({ hz: 10, name: 'x', start: 'inactive' }, () => undefined),
    (e: unknown) => e instanceof CromError && e.status === Status.Argument,
  );
});

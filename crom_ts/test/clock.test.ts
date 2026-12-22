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

// The clock of the domain from outside (D-125), without a daemon.

import { rmSync } from 'node:fs';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { clock, Component, CromError, Status } from '@crom/node';

const dir = `/dev/shm/crom-ts-clock-${process.pid}`;
// Gone when the process ends: what closes after the tests does not make it again.
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '51';
process.env['CROM_AUTOSTART'] = '0';

const status = (f: () => unknown) => {
  try {
    f();
  } catch (e) {
    return e instanceof CromError ? e.status : undefined;
  }
  return undefined;
};

test('the clock is pinned only with a daemon, and starts again', () => {
  const node = new Component('ts_clock');
  assert.equal(status(() => clock.pin('sim')), Status.Unanswered);
  assert.equal(status(() => clock.pin('gazebo 2w')), Status.Argument);
  assert.equal(status(() => clock.unpin()), Status.Unanswered);
  assert.equal(clock.pinned(), null);
  const first = clock.restart();
  assert.ok(first.after > first.before, JSON.stringify(first));
  assert.equal(clock.restart().before, first.after);
  node.close();
});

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


// Modes from Node (D-120) without a daemon: asking never waits and says why it cannot.

import { rmSync } from 'node:fs';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { Component, CromError, Status } from '@crom/node';

const dir = `/dev/shm/crom-ts-modes-${process.pid}`;
// Gone when the process ends: what closes after the tests does not make it again.
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '50';
process.env['CROM_AUTOSTART'] = '0';

test('without a daemon, asking never waits and the outcome says why', async () => {
  const node = new Component('ts_modes');
  const modes = node.modes();
  const started = Date.now();
  const request = modes.set('nominal', 'a test');
  assert(Date.now() - started < 500, 'set waited');
  // Asked of nobody: the outcome, or waiting for it, says so; never a hang.
  let said = false;
  for (let i = 0; i < 100 && !said; i++) {
    try {
      const outcome = request.outcome();
      if (outcome) {
        assert.equal(outcome.reached, false);
        said = true;
      }
    } catch (e) {
      assert(e instanceof CromError && e.status === Status.Mode, String(e));
      said = true;
    }
    if (!said) await new Promise((r) => setTimeout(r, 20));
  }
  assert(said, 'the outcome never came');
  await assert.rejects(request.wait(-1), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  request.close();
  assert.throws(() => request.outcome(), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  assert.throws(() => modes.set('bad\0mode'), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  assert.throws(() => modes.history(-1), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  node.close();
  assert.throws(() => modes.set('nominal'), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
});

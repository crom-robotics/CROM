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

// The real source and rewirer: @crom/node, on a domain of the test's own.

import * as fs from 'node:fs';
import * as os from 'node:os';
import * as path from 'node:path';
import { after, test } from 'node:test';
import assert = require('node:assert/strict');
import { cromRewirer, httpStatus } from '../server/src/rewire';
import { accept, cromSource } from '../server/src/watch';

// Before @crom/node is first used: its worker takes the environment it starts with.
const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'crom-manager-real-'));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '65';
process.env['CROM_AUTOSTART'] = '0';
after(async () => {
  await (require('@crom/node') as typeof import('@crom/node')).stopWorker();
  fs.rmSync(dir, { recursive: true, force: true });
});

test('the source: ps, top and the map of a real domain, through @crom/node', async () => {
  const source = cromSource();
  assert.equal(accept('ps', await source.ps()).error, null);
  const watch = await source.watch();
  assert.equal(accept('top', await watch.look()).error, null);
  assert.equal(accept('graph', await watch.graph(false)).error, null);
  await watch.close();
});

test('the rewirer: ports of a real domain, and what CROM refuses, with the status the page gets', async () => {
  const rewirer = cromRewirer();
  assert(Array.isArray(await rewirer.ports()));
  for (const call of [
    () => rewirer.check('/ghost', { '/a': '/b' }),
    () => rewirer.remap('/ghost', { '/a': '/b' }, undefined, 1),
    () => rewirer.reset('/ghost', 1),
  ]) {
    await assert.rejects(call(), (e: unknown) => {
      assert.match((e as Error).message, /no component called \/ghost/);
      assert.equal(httpStatus(e), 422);
      return true;
    });
  }
  await assert.rejects(rewirer.check('/ghost', { '/a': '/b' }, -1), (e: unknown) => httpStatus(e) === 400);
});

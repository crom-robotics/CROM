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
import { cromSteward, NotDone } from '../server/src/manage';

// Before @crom/node is first used: its worker takes the environment it starts with.
const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'crom-manager-real-'));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '65';
process.env['CROM_AUTOSTART'] = '0';
process.env['CROM_ACTOR'] = 'crom-manager:test';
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

test('the steward: a real component described, configured and audited for the console', async () => {
  const { Component } = require('@crom/node') as typeof import('@crom/node');
  const pilot = new Component('manager_pilot');
  pilot.param('rate', 5.0, { range: [1, 50], description: 'how often it plans' });
  let stop = false;
  const running = pilot.run({ hz: 50 }, (cycle) => {
    if (stop) cycle.stop();
  });
  const steward = cromSteward();
  try {
    const described = await steward.describe('/manager_pilot');
    assert.deepEqual(described.parameters, [
      { name: 'rate', type: 'double', value: '5.0', description: 'how often it plans', read_only: false, range: [1, 50] },
    ]);
    await steward.setParameters('/manager_pilot', { rate: 10 });
    assert.equal((await steward.describe('/manager_pilot')).parameters[0]?.value, '10.0');
    // Refused by the component, with its reason: nothing changes.
    await assert.rejects(steward.setParameters('/manager_pilot', { rate: 90 }), (e: unknown) => e instanceof NotDone && /between 1 and 50/.test((e as Error).message));
    await steward.transition('/manager_pilot', 'deactivate');
    const states = (await steward.read('lifecycle list')) as { components: { node: string; state: string }[] };
    assert.equal(states.components.find((c) => c.node === '/manager_pilot')?.state, 'inactive');
    await steward.transition('/manager_pilot', 'activate');
    const audit = (await steward.read('audit', '1min')) as { entries: { op: string; target: string; actor: string | null }[] };
    const mine = audit.entries.filter((e) => e.target === '/manager_pilot' && e.actor === 'crom-manager:test').map((e) => e.op);
    assert(mine.includes('parameter') && mine.includes('transition'), JSON.stringify(audit));
    await assert.rejects(steward.describe('/ghost'), (e: unknown) => e instanceof NotDone && /\/ghost/.test((e as Error).message));
    // No modes in this domain: refused by CROM, as the page will be told.
    await assert.rejects(steward.setMode('safe', 'a test'), (e: unknown) => {
      assert.equal(httpStatus(e), 422, String(e));
      assert.match((e as Error).message, /mode/);
      return true;
    });
    assert.equal(((await steward.read('blackbox incidents')) as { version: number }).version, 1);
    // The traces of a second: its steps, with their rate, and the spans themselves.
    const stats = (await steward.read('trace stats', '1s')) as { spans: { span: string; count: number; hz: number | null }[] };
    const steps = stats.spans.find((x) => x.span === '/manager_pilot');
    assert(steps && steps.count > 20 && steps.hz !== null && steps.hz > 25 && steps.hz < 75, JSON.stringify(stats));
    const spans = (await steward.read('trace spans', '1s')) as { spans: { span: string; start_ns: number; end_ns: number }[] };
    assert(spans.spans.filter((x) => x.span === '/manager_pilot').length > 20);
  } finally {
    steward.close();
    stop = true;
    await running;
    pilot.close();
  }
});

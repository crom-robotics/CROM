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

// Rewiring from outside (D-120) and its calls that wait, in a worker (D-149): the thread of
// Node goes on while they wait, and every reason arrives whole.

import { rmSync } from 'node:fs';
import { after, test } from 'node:test';
import assert = require('node:assert/strict');
import { Component, CromError, remote, Status, stopWorker, systemViewAsync, systemWatch, systemWatchAsync } from '@crom/node';

const dir = `/dev/shm/crom-ts-remote-${process.pid}`;
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
// Before the first call: the worker takes the environment it is started with.
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '46';
process.env['CROM_AUTOSTART'] = '0';
after(() => stopWorker());

const pause = (ms: number) => new Promise((resolve) => setTimeout(resolve, ms));
const status = (code: Status) => (e: unknown) => e instanceof CromError && e.status === code;

// A listener that reads its input every few milliseconds, in the thread of Node.
function listener(): { node: Component; stop: () => void } {
  const node = new Component('ts_remote_listener');
  const input = node.connectIn('/ts_remote_a', 'std_msgs/msg/String');
  const timer = setInterval(() => input.get(), 2);
  return {
    node,
    stop: () => {
      clearInterval(timer);
      node.close();
    },
  };
}

test('ports, check, remap and reset, as they wait in the thread of Node', () => {
  const l = listener();
  try {
    const [found] = remote.ports().filter((c) => c.node === '/ts_remote_listener');
    assert.deepEqual(found?.ports, [{ kind: 'in', declared: '/ts_remote_a', current: '/ts_remote_a', rosType: 'std_msgs/msg/String' }]);
    // Checked: what would change, and nothing changed.
    assert.deepEqual(remote.check('/ts_remote_listener', { '/ts_remote_a': '/ts_remote_b' }), [
      { kind: 'in', port: '/ts_remote_a', before: '/ts_remote_a', now: '/ts_remote_b' },
    ]);
    assert.equal(remote.ports().find((c) => c.node === '/ts_remote_listener')?.ports[0]?.current, '/ts_remote_a');
    assert.throws(() => remote.check('/ts_remote_listener', { '/nothing': '/x' }), (e: unknown) => status(Status.Name)(e) && /it would not be done/.test((e as Error).message));
    assert.throws(() => remote.check('/ts_remote_listener', { '/ts_remote_a': '/b' }, { whenReady: -1 }), status(Status.Argument));
    assert.deepEqual(remote.check('/ts_remote_listener', {}), []);
    assert.deepEqual(remote.remap('/ts_remote_listener', {}), [], 'no rules: nothing done');
  } finally {
    l.stop();
  }
});

test('in a worker: the thread of Node reads the port while the remap waits for it', async () => {
  const l = listener();
  try {
    const ports = await remote.portsAsync();
    assert(ports.some((c) => c.node === '/ts_remote_listener'), JSON.stringify(ports));
    const would = await remote.checkAsync('/ts_remote_listener', { '/ts_remote_a': '/ts_remote_b' });
    assert.equal(would[0]?.now, '/ts_remote_b');
    // The port takes it when it is read: here, in this thread, while the worker waits.
    const done = await remote.remapAsync('/ts_remote_listener', { '/ts_remote_a': '/ts_remote_b' }, { timeout: 5 });
    assert.deepEqual(done, [{ kind: 'in', port: '/ts_remote_a', before: '/ts_remote_a', now: '/ts_remote_b' }]);
    const back = await remote.resetAsync('/ts_remote_listener');
    assert.equal(back[0]?.now, '/ts_remote_a');
    // The reason of a failure arrives whole, with its status, from the worker's thread.
    await assert.rejects(remote.remapAsync('/ghost', { '/a': '/b' }), (e: unknown) =>
      status(Status.Name)(e) && (e as Error).message === 'remapping: no component called /ghost runs here, and no cromd here looks on other machines');
    await assert.rejects(remote.checkAsync('/ts_remote_listener', { '/nothing': '/x' }), status(Status.Name));
    await assert.rejects(remote.resetAsync('/ts_remote_listener', { timeout: -1 }), status(Status.Argument));
  } finally {
    l.stop();
  }
});

test('a change that waits never holds a look: they go by two lanes', async () => {
  const reader = new Component('ts_lanes_reader');
  reader.connectIn('/ts_lanes_from', 'std_msgs/msg/String');
  try {
    // Nobody writes where it would go: the remap waits up to 2 s for data, then is refused.
    const started = Date.now();
    const waiting = remote.remapAsync('/ts_lanes_reader', { '/ts_lanes_from': '/ts_lanes_nobody' }, { whenReady: 2, timeout: 3 });
    const failed = waiting.then(
      () => null,
      (e: unknown) => e,
    );
    await pause(200);
    // Meanwhile a look, and a watch, answer at once.
    const looked = await systemViewAsync('ps');
    assert(looked.nodes.some((n) => n.node === '/ts_lanes_reader'));
    const watch = await systemWatchAsync();
    await watch.look();
    await watch.close();
    assert(Date.now() - started < 1500, `the looks waited for the change: ${Date.now() - started} ms`);
    assert((await failed) instanceof CromError, 'the change still ends on its own');
  } finally {
    reader.close();
  }
});

test('the answers of crom and the map, look after look, in a worker', async () => {
  const l = listener();
  try {
    const ps = await systemViewAsync('ps');
    assert(ps.nodes.some((n) => n.node === '/ts_remote_listener'), JSON.stringify(ps));
    const ports = await systemViewAsync('remap');
    assert(ports.components.some((c) => c.node === '/ts_remote_listener'));
    await assert.rejects(systemViewAsync('tops' as never), status(Status.Argument));
    const watch = await systemWatchAsync();
    const map = await systemWatchAsync();
    assert.equal((await watch.look()).version, 1);
    for (const all of [false, true]) {
      const g = await map.graph(all);
      assert(g.boxes.some((b) => b.id === '/ts_remote_listener' && b.kind === 'component'), JSON.stringify(g.boxes));
    }
    await watch.close();
    await watch.close();
    await assert.rejects(watch.look(), status(Status.Closed));
    await map.close();
    // What it costs, look after look (D-154): rates only from the second look.
    const used = await systemWatchAsync();
    assert.equal((await used.usage()).machines[0]?.interval, null);
    const machine = (await used.usage()).machines[0];
    assert(machine !== undefined);
    assert(machine.local && machine.cores.length > 0 && machine.interval !== null, JSON.stringify(machine));
    assert(machine.processes.some((p) => p.pid === process.pid), JSON.stringify(machine.processes));
    await used.close();
    // The same map, in the thread of Node.
    const here = systemWatch();
    assert(Array.isArray(here.graph().links));
    assert.equal(here.usage().version, 1);
    here.close();
    assert.throws(() => here.graph(), status(Status.Closed));
    assert.throws(() => here.usage(), status(Status.Closed));
  } finally {
    l.stop();
  }
});

test('a worker that is stopped fails what is in flight, and the next call starts another', async () => {
  const flight = remote.portsAsync();
  await stopWorker();
  await assert.rejects(flight, (e: unknown) => status(Status.Io)(e) && /the worker of @crom\/node ended/.test((e as Error).message));
  assert(Array.isArray(await remote.portsAsync()), 'a new worker');
  await stopWorker();
  await stopWorker();
});

// The answer and the stop cross, sooner or later; what is asked meanwhile is of a new worker.
test('a worker stopped at any moment of an answer lets the program go on', async () => {
  for (let i = 0; i < 30; i++) {
    const flight = remote.portsAsync().then(() => 'answered', () => 'stopped');
    await new Promise((done) => setTimeout(done, i % 6));
    const stopped = stopWorker();
    const asked = remote.portsAsync();
    await stopped;
    assert(['answered', 'stopped'].includes(await flight));
    assert(Array.isArray(await asked), 'the new worker is not stopped');
    await stopWorker();
  }
});

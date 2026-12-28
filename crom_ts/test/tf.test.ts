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


// Transforms from Node (D-120): the math of the core, a buffer that never waits, and the
// cycles keeping it up to date through the bridge.

import { rmSync } from 'node:fs';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { Component, CromError, run, Status, Transform } from '@crom/node';

const dir = `/dev/shm/crom-ts-tf-${process.pid}`;
// Gone when the process ends: what closes after the tests does not make it again.
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '49';
process.env['CROM_AUTOSTART'] = '0';

const near = (a: number, b: number, what: string) => assert(Math.abs(a - b) < 1e-9, `${what}: ${a} vs ${b}`);

test('the math of transforms is the one of the core', () => {
  const t = Transform.fromXyYaw(1, 2, Math.PI / 2);
  near(t.yaw, Math.PI / 2, 'yaw');
  const [x, y, z] = t.apply([1, 0, 0]);
  near(x, 1, 'x');
  near(y, 3, 'y');
  near(z, 0, 'z');
  const identity = t.then(t.inverse());
  identity.translation.forEach((v, i) => near(v, 0, `translation ${i}`));
  near(Math.abs(identity.rotation[3]), 1, 'w');
  // Edge values: a turn of pi and a negative one come back as the same heading.
  near(Math.abs(Transform.fromXyYaw(0, 0, Math.PI).yaw), Math.PI, 'pi');
  near(Transform.fromXyYaw(0, 0, -1).yaw, -1, '-1');
  const bad = (e: unknown) => e instanceof CromError && e.status === Status.Argument;
  assert.throws(() => new Transform([1, 2] as unknown as [number, number, number]), bad);
  assert.throws(() => new Transform([0, 0, 0], [0, 0, 0, Number.NaN]), bad);
  assert.throws(() => t.apply([1, 2, Number.POSITIVE_INFINITY]), bad);
});

test('a buffer answers what it was told, never waits, and says why it cannot', () => {
  const node = new Component('ts_tf_local');
  const tf = node.tf();
  const t0 = 1_000_000_000_000n;
  assert.equal(tf.at('world', 'robot', t0), undefined);
  assert(tf.why.length > 0, 'no reason');
  assert.equal(tf.set('world', 'robot', t0, Transform.fromTranslation(1, 0, 0)), true);
  assert.equal(tf.set('world', 'robot', t0 + 100_000_000n, Transform.fromTranslation(2, 0, 0)), true);
  // Older than what is kept, and a rotation that is no rotation: not taken.
  assert.equal(tf.set('robot', 'laser', 0n, new Transform([0, 0, 0], [0, 0, 0, 0]), true), false);
  const middle = tf.at('world', 'robot', t0 + 50_000_000n);
  assert(middle, tf.why);
  near(middle.transform.translation[0], 1.5, 'interpolated');
  assert.equal(middle.extrapolated, false);
  assert.equal(tf.why, '');
  const latest = tf.latest('world', 'robot');
  assert.equal(latest?.stampNs, t0 + 100_000_000n);
  const back = tf.at('robot', 'world', t0);
  near(back?.transform.translation[0] ?? 0, -1, 'inverse lookup');
  assert.throws(() => tf.at('world', 'robot', 5 as unknown as bigint), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  assert.throws(() => tf.at('wor\0ld', 'robot', t0), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  node.close();
  assert.throws(() => tf.latest('a', 'b'), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
});

test('what one component tells, the cycles of another take in', async () => {
  const teller = new Component('ts_tf_teller');
  const asker = new Component('ts_tf_asker');
  const broadcaster = teller.tfBroadcaster();
  const tf = asker.tf();
  broadcaster.sendStatic('planet', 'moon', Transform.fromTranslation(0.5, 0, 0));
  let found: number | undefined;
  let stable = true;
  const telling = teller.run({ hz: 100, maxCycles: 300 }, (cycle) => {
    broadcaster.send('world', 'planet', cycle.nowNs, Transform.fromTranslation(2, 0, 0));
    if (found !== undefined) cycle.stop();
  });
  await asker.run({ hz: 100, maxCycles: 300 }, (cycle) => {
    const a = tf.latest('world', 'moon');
    const b = tf.latest('world', 'moon');
    // The buffer holds still during a step.
    if (a?.stampNs !== b?.stampNs) stable = false;
    if (a) {
      found = a.transform.translation[0];
      cycle.stop();
    }
  });
  await telling;
  assert(stable, 'the buffer changed during a step');
  near(found ?? 0, 2.5, 'moon in world');
  teller.close();
  asker.close();
});

test('a Tf read in the step of an activity is up to date, with nothing by hand', async () => {
  const teller = new Component('ts_tf_teller_act');
  const asker = new Component('ts_tf_reader_act');
  const broadcaster = teller.tfBroadcaster();
  const tf = asker.tf();
  broadcaster.sendStatic('world', 'robot', Transform.fromTranslation(1, 0, 0));
  let found: number | undefined;
  asker.activity('read', { hz: 100, maxCycles: 300 }, (cycle) => {
    const f = tf.latest('world', 'robot');
    if (f) {
      found = f.transform.translation[0];
      cycle.stop();
    }
  });
  await run(asker, { handleSignals: false });
  near(found ?? 0, 1, 'robot in world, read in an activity');
  teller.close();
  asker.close();
});

// Tf.why is of the activity that looked up (the threads of C++ and Python): two activities
// that share a buffer never overwrite what the other was told.
test('why is of the activity that looked up, never overwritten by another', async () => {
  const node = new Component('ts_tf_why');
  const tf = node.tf();
  const t0 = 1_000_000_000_000n;
  tf.set('world', 'robot', t0, Transform.fromTranslation(1, 0, 0), true);
  const told: Record<string, string> = {};
  let found = 0;
  const done = (): boolean => Object.keys(told).length === 2 && found > 0;
  node.activity('lost', { period: 0.005 }, async (cycle) => {
    assert.equal(tf.at('world', 'moon', t0), undefined);
    await new Promise((resolve) => setTimeout(resolve, 15));
    told['lost'] = tf.why;
    if (done()) cycle.stop();
  });
  node.activity('found', { period: 0.003 }, (cycle) => {
    if (tf.at('world', 'robot', t0)) found++;
    told['found'] = tf.why;
    if (done()) cycle.stop();
  });
  await run(node, { handleSignals: false });
  assert(told['lost']!.includes('moon'), told['lost']);
  assert.equal(told['found'], '');
  assert.equal(tf.why, '', 'outside the steps: the program\'s own');
  node.close();
});

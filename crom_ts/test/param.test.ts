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


// Parameters from Node (D-120): declared with a default that fixes the type, read when
// the component wants, changed from inside or outside and checked against what was declared.

import { rmSync } from 'node:fs';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { Component, CromError, Status } from '@crom/node';

const dir = `/dev/shm/crom-ts-param-${process.pid}`;
// Gone when the process ends: what closes after the tests does not make it again.
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '48';
process.env['CROM_AUTOSTART'] = '0';

const argument = (e: unknown) => e instanceof CromError && e.status === Status.Argument;

test('every type comes back as it went, edge values included', () => {
  const node = new Component('ts_params');
  const cases: [string, unknown][] = [
    ['flag', true],
    ['count', 9223372036854775807n],
    ['low', -9223372036854775808n],
    ['ratio', -0.5],
    ['tiny', Number.MIN_VALUE],
    ['label', 'héllo ✓'],
    ['empty_text', ''],
    ['blob', Uint8Array.from([0, 255, 7])],
    ['flags', [true, false, true]],
    ['counts', [1n, -2n, 9223372036854775807n]],
    ['ratios', [0.25, 1e300]],
    ['names', ['a', '', 'ñandú']],
  ];
  for (const [name, value] of cases) {
    const p = node.param(name, value);
    assert.deepEqual(p.get(), value, name);
    assert.deepEqual(p.value, value, name);
  }
  // A type for what does not say it, and an integer written as a number.
  assert.deepEqual(node.param('none_yet', [], { type: 'double_array' }).get(), []);
  assert.equal(node.param('as_number', 3, { type: 'integer' }).get(), 3n);
  node.close();
});

test('changes are checked against what was declared, and updated tells', () => {
  const node = new Component('ts_params2');
  const speed = node.param('max_speed', 1.0, { range: [0, 2], description: 'm/s' });
  assert.equal(speed.updated(), false);
  // A change made through one handle: that handle knows it, another one is told.
  const same = node.param('max_speed', 1.0, { range: [0, 2] });
  speed.set(1.5);
  assert.equal(speed.updated(), false);
  assert.equal(same.updated(), true);
  assert.equal(same.get(), 1.5);
  assert.equal(same.updated(), false);
  // The edges of the range are in; beyond them, out.
  speed.set(0);
  speed.set(2);
  assert.throws(() => speed.set(2.0001), (e: unknown) => e instanceof CromError);
  assert.throws(() => speed.set(-1), (e: unknown) => e instanceof CromError);
  assert.equal(speed.get(), 2);
  // Another type is refused, and so is a number that is not an integer for an integer.
  assert.throws(() => speed.set('fast'), argument);
  const count = node.param('count', 1n);
  count.set(5);
  assert.equal(count.get(), 5n);
  assert.throws(() => count.set(2.5), argument);
  assert.throws(() => count.set(2n ** 63n), argument);
  const fixed = node.param('fixed', 'x', { readOnly: true });
  assert.throws(() => fixed.set('y'), (e: unknown) => e instanceof CromError);
  assert.equal(fixed.get(), 'x');
  const names = node.param('names', ['a']);
  assert.throws(() => names.set(['a', 'b\0c']), argument);
  names.set([]);
  assert.deepEqual(names.get(), []);
  node.close();
});

test('bad declarations are refused with the cause', () => {
  const node = new Component('ts_params3');
  assert.throws(() => node.param('nothing', []), argument);
  assert.throws(() => node.param('mixed', [1n, 2]), argument);
  assert.throws(() => node.param('object', { a: 1 }), argument);
  assert.throws(() => node.param('kind', 1, { type: 'complex' as 'double' }), argument);
  assert.throws(() => node.param('range', 1, { range: [0] as unknown as [number, number] }), argument);
  assert.throws(() => node.param('bad\0name', 1), argument);
  assert.throws(() => node.param('out_of_range', 5, { range: [0, 1] }), (e: unknown) => e instanceof CromError);
  node.param('twice', 1);
  assert.throws(() => node.param('twice', 'other type'), (e: unknown) => e instanceof CromError);
  const p = node.param('closed', 1);
  p.close();
  assert.throws(() => p.get(), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  node.close();
});

test('the whole configuration is read by name, whatever the type of each parameter', () => {
  const node = new Component('ts_params_all');
  assert.deepEqual(node.paramNames(), []);
  assert.deepEqual(node.paramValues(), {});
  const speed = node.param('speed', 1.0);
  node.param('count', -9223372036854775808n);
  node.param('flag', false);
  node.param('label', 'ñandú');
  node.param('blob', Uint8Array.from([0, 255]));
  node.param('flags', [true, false]);
  node.param('counts', [1n, -2n]);
  node.param('ratios', [0.5, -1.25]);
  node.param('names', ['a', '']);
  // Declared and let go of: it stays declared.
  node.param('none', [], { type: 'integer_array' }).close();
  const names = node.paramNames();
  assert.deepEqual(names, [...names].sort());
  assert.equal(names.length, 10);
  // Its value now, not its default; and reading them all takes nothing from a handle.
  const other = node.param('speed', 1.0);
  speed.set(1.5);
  assert.deepEqual(node.paramValues(), {
    speed: 1.5,
    count: -9223372036854775808n,
    flag: false,
    label: 'ñandú',
    blob: Uint8Array.from([0, 255]),
    flags: [true, false],
    counts: [1n, -2n],
    ratios: [0.5, -1.25],
    names: ['a', ''],
    none: [],
  });
  assert.equal(other.updated(), true);
  node.close();
  const closed = (e: unknown) => e instanceof CromError && e.status === Status.Closed;
  assert.throws(() => node.paramNames(), closed);
  assert.throws(() => node.paramValues(), closed);
});

test('frozen parameters are read and declared, never changed, from inside or outside', async () => {
  const node = new Component('ts_params_frozen');
  const speed = node.param('speed', 1.0);
  const boss = new Component('ts_params_boss');
  const manager = boss.manager(3);
  node.freezeParameters('it is signed');
  const refused = (e: unknown) => argument(e) && /speed/.test((e as Error).message) && /it is signed/.test((e as Error).message);
  assert.throws(() => speed.set(2.0), refused);
  const late = node.param('late', 7.0);
  assert.throws(() => late.set(8.0), argument);
  assert.deepEqual(node.paramValues(), { speed: 1.0, late: 7.0 });
  // From outside, while it runs: refused with the reason; then taken once they change again.
  let stop = false;
  const running = node.run({ hz: 100 }, (cycle) => {
    if (stop) cycle.stop();
  });
  try {
    const outside = await manager.setParameters('/ts_params_frozen', { speed: 0.5 }).wait(5);
    assert.equal(outside.done, false);
    assert(outside.why?.includes('it is signed'), outside.why);
    assert.equal(speed.get(), 1.0);
    node.unfreezeParameters();
    assert.deepEqual(await manager.setParameters('/ts_params_frozen', { speed: 0.5 }).wait(5), { done: true });
    assert.equal(speed.get(), 0.5);
  } finally {
    stop = true;
    await running;
  }
  // Twice is harmless; a reason that is not a text is refused, and freezes nothing.
  node.unfreezeParameters();
  assert.throws(() => node.freezeParameters('a\0b'), argument);
  assert.throws(() => node.freezeParameters(null as unknown as string), argument);
  speed.set(2.0);
  assert.equal(speed.get(), 2.0);
  boss.close();
  node.close();
  const closed = (e: unknown) => e instanceof CromError && e.status === Status.Closed;
  assert.throws(() => node.freezeParameters('late'), closed);
  assert.throws(() => node.unfreezeParameters(), closed);
});

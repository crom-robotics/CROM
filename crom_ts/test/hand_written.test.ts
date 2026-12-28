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

// Hand-written programs (D-179): named reports, offsets on the origin of a run, run() of
// arrays, ports found when the run starts, and cycles valid only during their step.

import { rmSync } from 'node:fs';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { Component, CromError, Cycle, run, Status } from '@crom/node';

const dir = `/dev/shm/crom-ts-hand-written-${process.pid}`;
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '52';
process.env['CROM_AUTOSTART'] = '0';

const isArgument = (e: unknown) => e instanceof CromError && e.status === Status.Argument;
// A CromError of `status` whose message says each of `words`.
const says = (status: Status, ...words: string[]) => (e: unknown) =>
  e instanceof CromError && e.status === status && words.every((w) => e.message.includes(w));

test('every report says what ran', async () => {
  const node = new Component('ts_hw_named', '/hw');
  node.activity('fast', { hz: 200, maxCycles: 3 }, () => {});
  node.activity('slow', { hz: 100, maxCycles: 10 }, () => {});
  const reports = await run(node, { handleSignals: false });
  assert.deepEqual(reports.map((r) => r.name), ['/hw/ts_hw_named:fast', '/hw/ts_hw_named:slow']);
  // The schedule of a component: its one cycle, named as the component (8.31).
  const declared = new Component('ts_hw_declared');
  declared.schedule({ hz: 200, maxCycles: 2 }, () => {});
  const [own] = await run(declared, { handleSignals: false });
  assert.equal(own!.name, '/ts_hw_declared');
  const alone = await declared.run({ hz: 200, maxCycles: 2 }, () => {});
  assert.equal(alone.name, '/ts_hw_declared');
  const named = await declared.run({ hz: 200, maxCycles: 2, name: 'extra' }, () => {});
  assert.equal(named.name, '/ts_hw_declared:extra');
  // The component of the process: named after the program.
  const program = await run({ hz: 200, maxCycles: 2, handleSignals: false }, () => {});
  assert.equal(program.name, '/hand_written_test');
  node.close();
  declared.close();
});

test('periodic activities of one run share its origin, and offset staggers one', async () => {
  const node = new Component('ts_hw_offset');
  // TypeScript is never real time: when a cycle starts is not promised (16.18), the instant
  // it was due is (its time less how late it began), as the core tells each step.
  const due = new Map<string, bigint[]>();
  const keep = (name: string) => (cycle: Cycle) => {
    due.set(name, [...(due.get(name) ?? []), cycle.nowNs - BigInt(Math.round(cycle.late * 1e9))]);
    if (cycle.number >= 4) cycle.stop();
  };
  node.activity('a', { hz: 10 }, keep('a'));
  node.activity('b', { hz: 10 }, keep('b'));
  node.activity('c', { period: 0.1, offset: 0.05 }, keep('c'));
  await run(node, { handleSignals: false });
  // Where x's instants fall after y's in the period of 100 ms, by phase (a thread that came
  // late begins a period later, on the same instants): the median of every pair.
  const ms = (x: string, y: string) => {
    const gaps = due.get(x)!.flatMap((p) => due.get(y)!.map((q) => Number((((p - q) % 100_000_000n) + 100_000_000n) % 100_000_000n) / 1e6));
    gaps.sort((m, n) => m - n);
    return gaps[Math.floor(gaps.length / 2)]!;
  };
  const near = (value: number, target: number) => Math.min(Math.abs(value - target), 100 - Math.abs(value - target)) < 2;
  // Same rate, no offset: together; with one, 50 ms after them.
  assert(near(ms('a', 'b'), 0), `a ${ms('a', 'b')} ms after b`);
  assert(near(ms('c', 'a'), 50), `c ${ms('c', 'a')} ms after a`);
  node.close();
});

test('the offset is checked by the core', () => {
  const node = new Component('ts_hw_offset_checked');
  const input = node.connectIn('/ts_hw_offset_checked', 'std_msgs/msg/String');
  const step = () => {};
  const bad: [string, object][] = [
    ['negative', { hz: 10, offset: -0.01 }],
    ['the whole period', { hz: 10, offset: 0.1 }],
    ['more than the period', { period: 0.05, offset: 0.2 }],
    ['not a number', { hz: 10, offset: '0.01' }],
    ['NaN', { hz: 10, offset: Number.NaN }],
    ['without a clock', { onNewData: [input], offset: 0.01 }],
  ];
  for (const [why, options] of bad) assert.throws(() => node.activity('x', options as never, step), isArgument, why);
  node.activity('fine', { hz: 10, offset: 0.099 }, step).close();
  node.schedule({ hz: 10, offset: 0 }, step).close();
  node.close();
});

test('run() takes arrays of components among them', async () => {
  const loggers = [0, 1, 2].map((i) => new Component(`ts_hw_logger_${i}`));
  const controller = new Component('ts_hw_controller');
  let steps = 0;
  for (const l of loggers) l.schedule({ hz: 100 }, () => {});
  controller.schedule({ hz: 100 }, (cycle) => {
    if (++steps === 5) cycle.stop();
  });
  const reports = await run(loggers, controller, { handleSignals: false });
  assert.deepEqual(reports.map((r) => r.component), ['ts_hw_logger_0', 'ts_hw_logger_1', 'ts_hw_logger_2', 'ts_hw_controller']);
  assert.equal(reports[3]!.stop, 'step');
  // Mixed the other way, and options after an array.
  for (const l of loggers) l.schedule({ hz: 100, maxCycles: 2 }, () => {});
  controller.schedule({ hz: 100, maxCycles: 2 }, () => {});
  assert.equal((await run(controller, loggers, { handleSignals: false })).length, 4);
  await assert.rejects(run([]), isArgument);
  await assert.rejects(run([controller, 5] as never), isArgument);
  await assert.rejects(run([controller], [controller]), isArgument);
  await assert.rejects(run([controller, controller]), isArgument);
  for (const c of [...loggers, controller]) c.close();
});

test('a port closed before the run is said, naming the activity and the port', async () => {
  const node = new Component('ts_hw_closed');
  const out = node.connectOut('/ts_hw_closed_out', 'std_msgs/msg/String');
  const talk = node.activity('talk', { hz: 10, outputs: [out] }, () => {});
  out.close();
  await assert.rejects(
    run(node, { handleSignals: false }),
    says(Status.Closed, 'activity talk', 'ts_hw_closed', '/ts_hw_closed_out', 'before the run'),
  );
  // Refused before the core took it: it stays the program's, which lets it go.
  talk.close();
  // The schedule of a component, woken by an input closed meanwhile.
  const input = node.connectIn('/ts_hw_closed_in', 'std_msgs/msg/String');
  const own = node.schedule({ onNewData: [input] }, () => {});
  input.close();
  await assert.rejects(node.run({ handleSignals: false }), says(Status.Closed, 'ts_hw_closed (its schedule)', '/ts_hw_closed_in'));
  own.close();
  // An input it is woken by without owning it.
  const other = node.connectIn('/ts_hw_closed_of', 'std_msgs/msg/String');
  const watch = node.activity('watch', { hz: 1, onNewDataOf: [other] }, () => {});
  other.close();
  await assert.rejects(run(node, { handleSignals: false }), says(Status.Closed, 'activity watch', '/ts_hw_closed_of'));
  watch.close();
  // A trigger closed meanwhile.
  const t = node.trigger('go');
  const raiser = node.activity('raiser', { hz: 10, raises: [t] }, () => {});
  const waiter = node.activity('waiter', { on: [t] }, () => {});
  t.close();
  await assert.rejects(run(node, { handleSignals: false }), says(Status.Closed, 'trigger go'));
  raiser.close();
  waiter.close();
  // The component still runs what is fine.
  node.activity('fine', { hz: 100, maxCycles: 2 }, () => {});
  assert.equal((await run(node, { handleSignals: false }))[0]!.steps, 2);
  node.close();
});

test('a cycle kept after its step is refused, not used', async () => {
  const valid = (e: unknown) => isArgument(e) && /only inside a step; a cycle is valid during its step/.test((e as Error).message);
  for (const how of ['activity', 'run'] as const) {
    const node = new Component(`ts_hw_kept_${how}`);
    let kept: Cycle | undefined;
    let later: Cycle | undefined;
    let stoppedLate = false;
    const step = async (cycle: Cycle) => {
      if (cycle.number === 1) {
        kept = cycle;
        return;
      }
      // Still its step after an await: valid.
      await new Promise((resolve) => setTimeout(resolve, 1));
      cycle.span('after_await', () => 1);
      later = cycle;
      cycle.stop();
      stoppedLate = true;
    };
    if (how === 'activity') {
      node.activity('keep', { hz: 100 }, step);
      await run(node, { handleSignals: false });
    } else {
      await node.run({ hz: 100 }, step);
    }
    assert(stoppedLate, how);
    for (const c of [kept!, later!]) {
      assert.throws(() => c.stop(), valid, `${how}: stop`);
      assert.throws(() => c.span('late', () => 1), valid, `${how}: span`);
      // What it was stays readable.
      assert(c.number >= 1);
    }
    node.close();
  }
});

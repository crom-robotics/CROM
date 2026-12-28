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

// Options of a connection and what an input knows of its value (Aud-11): the same as in
// every other language, through the core.

import { execFileSync } from 'node:child_process';
import { rmSync } from 'node:fs';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { Component, CromError, Status, Transform } from '@crom/node';
import type { Options } from '@crom/node';

const dir = `/dev/shm/crom-ts-options-${process.pid}`;
// Gone when the process ends: what closes after the tests does not make it again.
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '45';
process.env['CROM_AUTOSTART'] = '0';

const TEXT = 'std_msgs/msg/String';
const sleep = (ms: number) => new Promise((resolve) => setTimeout(resolve, ms));

function refused(f: () => unknown, words: string): void {
  assert.throws(f, (e: unknown) => e instanceof CromError && e.status === Status.Argument && e.message.includes(words));
}

test('options that cannot be are refused, each with its name', () => {
  const c = new Component('ts_options_refused');
  const bad: [unknown, string][] = [
    [{ depth: -1 }, 'depth'],
    [{ depth: 1.5 }, 'depth'],
    [{ depth: 2 ** 32 }, 'depth'],
    [{ capacity: '64' }, 'capacity'],
    [{ maxReaders: Number.NaN }, 'maxReaders'],
    [{ history: -3 }, 'history'],
    [{ waitFreeReaders: 2 ** 32 }, 'waitFreeReaders'],
    [{ reliable: 1 }, 'reliable'],
    [{ transientLocal: 'yes' }, 'transientLocal'],
    [{ local: null }, 'local'],
    [{ fixed: 0 }, 'fixed'],
    [{ integrity: 'true' }, 'integrity'],
    [{ waitFree: 1 }, 'waitFree'],
    [{ validFor: -0.1 }, 'validFor'],
    [{ validFor: Number.POSITIVE_INFINITY }, 'validFor'],
    [{ validFor: '1s' }, 'validFor'],
    [{ deadline: 1 }, "unknown setting 'deadline'"],
    [null, 'not an object'],
    [7, 'not an object'],
  ];
  for (const [options, words] of bad) {
    refused(() => c.connectOut('/ts_bad', TEXT, options as Options), words);
    refused(() => c.connectIn('/ts_bad', TEXT, options as Options), words);
  }
  // The edges that are good.
  c.connectOut('/ts_edges', TEXT, { depth: 0, history: 0, validFor: 0, capacity: 0, waitFreeReaders: 0 }).close();
  c.connectOut('/ts_edges_max', TEXT, { depth: 2 ** 32 - 1 }).close();
  c.close();
});

test('a message past what its writer said it is good for is none to its readers', async () => {
  const c = new Component('ts_valid_for');
  const out = c.connectOut('/ts_cmd', TEXT, { validFor: 0.1, depth: 1, reliable: false });
  const input = c.connectIn('/ts_cmd', TEXT);
  assert.equal(input.age(), undefined);
  assert.equal(input.info(), undefined);
  out.set({ data: 'go' });
  assert.equal(input.get()?.['data'], 'go');
  assert.equal(input.getFresh(10)?.['data'], 'go');
  await sleep(250);
  assert.equal(input.get(), undefined, 'expired, but read');
  assert.equal(input.getFresh(10), undefined);
  out.set({ data: 'again' });
  assert.equal(input.get()?.['data'], 'again');
  c.close();
});

test('an input tells how old its value is, where it comes from and who writes', async () => {
  const c = new Component('ts_info');
  const input = c.connectIn('/ts_info', TEXT);
  assert.equal(input.hasWriter(), false);
  assert.equal(input.writers(), 0);
  const a = c.connectOut('/ts_info', TEXT);
  const b = c.connectOut('/ts_info', TEXT);
  a.set({ data: 'one' });
  b.set({ data: 'two' });
  assert.equal(input.get()?.['data'], 'two');
  const info = input.info();
  assert(info !== undefined);
  assert.equal(info.seq, 1n);
  assert(info.stampNs > 0n);
  assert.equal(input.hasWriter(), true);
  assert.equal(input.writers(), 2);
  await sleep(120);
  const age = input.age();
  assert(age !== undefined && age >= 0.1 && age < 10, `age ${age}`);
  assert.equal(input.getFresh(0.05), undefined, 'older than asked');
  assert.equal(input.getFresh(5)?.['data'], 'two');
  refused(() => input.getFresh(-1), 'maxAge');
  // The next one, from the other writer: its own count.
  a.set({ data: 'three' });
  input.get();
  assert.equal(input.info()?.seq, 2n);
  assert.notEqual(input.info()?.writer, info.writer);
  c.close();
});

test('a freshness contract holds the cycles while the input is old, and is taken away', async () => {
  const writer = new Component('ts_fresh_writer');
  const reader = new Component('ts_fresh_reader');
  const out = writer.connectOut('/ts_fresh', TEXT);
  const input = reader.connectIn('/ts_fresh', TEXT);
  assert.equal(input.maxAge, undefined);
  input.maxAge = 0.05;
  assert.equal(input.maxAge, 0.05);
  refused(() => {
    input.maxAge = -1;
  }, 'maxAge');
  assert.equal(input.maxAge, 0.05, 'a refused contract leaves the one before');
  // Nothing written: every cycle held.
  let steps = 0;
  const held = await reader.run({ hz: 100, maxCycles: 10, inputs: [input] }, () => {
    steps++;
  });
  assert.equal(steps, 0);
  assert.equal(held.held, 10);
  // A broken contract is never a cycle given to the life cycle (D-182).
  assert.equal(held.withheld, 0);
  // Written now: a cycle runs while what it took is younger than the contract, and is held
  // once it is not. How many of the three run is the machine's (16.18): each step saw it fresh.
  out.set({ data: 'fresh' });
  const ages: bigint[] = [];
  const ran = await reader.run({ hz: 200, maxCycles: 3, inputs: [input] }, (cycle) => {
    input.get();
    ages.push(cycle.nowNs - input.info()!.stampNs);
  });
  assert.equal(ran.steps + ran.held, 3);
  assert.equal(ages.length, ran.steps);
  assert(ages.every((age) => age <= 50_000_000n), `ages ${ages}`);
  // Without the contract, an old value is good again.
  await sleep(100);
  input.maxAge = undefined;
  assert.equal(input.maxAge, undefined);
  const free = await reader.run({ hz: 200, maxCycles: 3, inputs: [input] }, () => {});
  assert.equal(free.steps, 3);
  writer.close();
  reader.close();
});

test('checked messages pass between a writer and a reader that both check', () => {
  const c = new Component('ts_integrity');
  const out = c.connectOut('/ts_checked', TEXT, { integrity: true });
  const checked = c.connectIn('/ts_checked', TEXT, { integrity: true });
  out.set({ data: 'whole' });
  assert.equal(checked.get()?.['data'], 'whole');
  // A writer that does not check: what it writes is refused where it is checked.
  const plain = c.connectOut('/ts_checked_plain', TEXT);
  const strict = c.connectIn('/ts_checked_plain', TEXT, { integrity: true });
  plain.set({ data: 'unchecked' });
  assert.equal(strict.get(), undefined);
  c.close();
});

test('a local topic, kept history and a fixed capacity work as in every language', () => {
  const c = new Component('ts_more_options');
  const out = c.connectOut('/ts_events', TEXT, { local: true, history: 4, capacity: 256, fixed: true });
  const input = c.connectIn('/ts_events', TEXT, { local: true });
  for (const word of ['a', 'b', 'c']) out.set({ data: word });
  assert.equal(input.get()?.['data'], 'c');
  // Larger than its fixed capacity: refused, not grown.
  assert.throws(() => out.set({ data: 'x'.repeat(1000) }), (e: unknown) => e instanceof CromError);
  c.close();
});

// A step that takes `ms` milliseconds, without leaving the thread.
function busy(ms: number): void {
  Atomics.wait(new Int32Array(new SharedArrayBuffer(4)), 0, 0, ms);
}

test('reactions and limits of a run that cannot be are refused, each with its name', async () => {
  const c = new Component('ts_reactions_refused');
  const bad: [Record<string, unknown>, string][] = [
    [{ deadline: -0.001 }, 'deadline'],
    [{ deadline: Number.NaN }, 'deadline'],
    [{ budget: '5ms' }, 'budget'],
    [{ onMiss: 'explode' }, 'onMiss'],
    [{ onMiss: ['stop', 2] }, 'onMiss'],
    [{ onMiss: ['stop', 2, 1.5] }, 'onMiss'],
    [{ onMiss: ['stop', -1, 5] }, 'onMiss'],
    [{ onStale: ['stop', 1, 2] }, 'onStale'],
    [{ onStale: 3 }, 'onStale'],
    [{ onStuck: [1, 'boom'] }, 'onStuck'],
    [{ onStuck: 1 }, 'onStuck'],
    [{ onStuck: [-1, 'warn'] }, 'onStuck'],
    [{ onDaemonLost: ['stop', 'soon'] }, 'onDaemonLost'],
    [{ onDaemonLost: [] }, 'onDaemonLost'],
  ];
  for (const [extra, words] of bad) {
    await assert.rejects(
      c.run({ hz: 100, maxCycles: 1, ...extra }, () => {}),
      (e: unknown) => e instanceof CromError && e.status === Status.Argument && e.message.includes(words),
      JSON.stringify(extra),
    );
  }
  // The library judges what holds together: more misses than cycles to count them in.
  await assert.rejects(c.run({ hz: 100, maxCycles: 1, onMiss: ['stop', 5, 2] }, () => {}), (e: unknown) => e instanceof CromError);
  // Every one of them, good, at once.
  const report = await c.run(
    {
      hz: 100,
      maxCycles: 2,
      deadline: 0.009,
      budget: 0.008,
      onMiss: ['warn', 2, 5],
      onStale: ['warn', 3],
      onStuck: [5, 'warn'],
      onDaemonLost: ['warn', 10],
    },
    () => {},
  );
  assert.equal(report.steps, 2);
  // Taken and counted; whether an empty step of a loaded machine goes over 8 ms is the
  // machine's (D-173): a step over its budget is counted, below.
  assert(report.budgetOverruns <= report.steps, `${report.budgetOverruns} overruns`);
  c.close();
});

test('a deadline missed twice in five cycles stops the run when it says so', async () => {
  const c = new Component('ts_misses');
  let steps = 0;
  const report = await c.run({ hz: 50, deadline: 0.005, onMiss: ['stop', 2, 5], maxCycles: 50 }, () => {
    steps++;
    busy(15);
  });
  assert.equal(report.stop, 'deadline_missed');
  assert.equal(steps, 2);
  assert(report.deadlineMisses >= 2, `${report.deadlineMisses} misses`);
  c.close();
});

test('a step sees what was counted so far', async () => {
  const c = new Component('ts_so_far');
  const seen: [number, number][] = [];
  const report = await c.run({ hz: 50, maxCycles: 4 }, (cycle) => {
    seen.push([cycle.deadlineMisses, cycle.skipped]);
    if (seen.length === 2) busy(65);
  });
  // What the late step (65 ms in cycles of 20 ms) added, whatever a loaded machine added before
  // it (D-173): one more miss, and the cycles it ran over skipped; never less afterwards.
  assert(seen.every((now, i) => i === 0 || (now[0] >= seen[i - 1]![0] && now[1] >= seen[i - 1]![1])), `${seen}`);
  assert(seen[2]![0] - seen[1]![0] >= 1, `${seen}: the late cycle is counted`);
  assert(seen[2]![1] - seen[1]![1] >= 2, `${seen}: skipped`);
  assert(report.skipped >= seen[3]![1], 'and the report says the same');
  c.close();
});

test('a step over its budget is counted', async () => {
  const c = new Component('ts_budget');
  const report = await c.run({ hz: 20, budget: 0.002, maxCycles: 3 }, () => busy(10));
  assert.equal(report.budgetOverruns, 3);
  assert.equal(report.stop, 'max_cycles');
  c.close();
});

test('an input that stays stale stops the run after the cycles it says', async () => {
  const c = new Component('ts_stale');
  const input = c.connectIn('/ts_never_written', TEXT);
  input.maxAge = 0.01;
  let steps = 0;
  const report = await c.run({ hz: 100, inputs: [input], onStale: ['stop', 3], maxCycles: 100 }, () => {
    steps++;
  });
  assert.equal(report.stop, 'stale_input');
  assert.equal(report.held, 3);
  assert.equal(steps, 0);
  c.close();
});

test('drain takes the new value of every writer, oldest first, and nothing twice', () => {
  const c = new Component('ts_drain');
  const input = c.connectIn('/ts_drained', TEXT);
  assert.deepEqual(input.drain(), []);
  const a = c.connectOut('/ts_drained', TEXT);
  const b = c.connectOut('/ts_drained', TEXT);
  a.set({ data: 'from a' });
  b.set({ data: 'from b' });
  const taken = input.drain();
  assert.deepEqual(taken.map(([m]) => m['data']), ['from a', 'from b']);
  assert.notEqual(taken[0]![1].writer, taken[1]![1].writer);
  assert(taken[0]![1].stampNs <= taken[1]![1].stampNs);
  assert.deepEqual(input.info(), taken[1]![1], 'info is that of the last one');
  assert.deepEqual(input.drain(), [], 'nothing twice');
  b.set({ data: 'again b' });
  assert.deepEqual(input.drain().map(([m]) => m['data']), ['again b']);
  c.close();
});

test('an elastic output grows when a message does not fit, a fixed one refuses it', () => {
  const c = new Component('ts_capacity');
  const elastic = c.connectOut('/ts_notes', TEXT);
  const fixed = c.connectOut('/ts_notes_fixed', TEXT, { capacity: 2048, fixed: true });
  const before = elastic.capacity;
  assert(before > 0);
  assert(fixed.capacity >= 2048);
  const note = { data: 'x'.repeat(20000) };
  elastic.set(note);
  assert(elastic.capacity >= 20000, `${before} -> ${elastic.capacity}`);
  assert.throws(
    () => fixed.set(note),
    (e: unknown) => e instanceof CromError && e.status === Status.TooLarge,
  );
  const fixedCapacity = fixed.capacity;
  assert(fixedCapacity < 20000, 'a fixed topic never grows');
  elastic.close();
  assert.throws(() => elastic.capacity, (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  c.close();
});

test('a component says what it has to say at its level, as a node of ROS 2 does', async () => {
  const { spawnSync } = await import('node:child_process');
  const script = `
    const { Component } = require('@crom/node');
    const c = new Component('ts_logger');
    c.debug('not shown'); c.info('hello'); c.warn('careful'); c.error('broken'); c.fatal('gone');
    c.log('info', 'a\\u0000b é');
    c.close();
  `;
  const run = spawnSync(process.execPath, ['-e', script], { env: process.env, encoding: 'utf8', timeout: 30000 });
  assert.equal(run.status, 0, run.stderr);
  const lines = run.stderr.split('\n').filter((l) => l.includes('[ts_logger]'));
  assert.deepEqual(
    lines.map((l) => l.replace(/^\[(\w+)\] \[[\d.]+\] \[ts_logger\]: /, '$1 ')),
    ['INFO hello', 'WARN careful', 'ERROR broken', 'FATAL gone', 'INFO a b é'],
  );
  const c = new Component('ts_logger_refused');
  refused(() => c.log('loud' as never, 'x'), "'loud' is not a level");
  refused(() => c.info(7 as never), 'not a string');
  c.close();
  assert.throws(() => c.info('closed'), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
});

// D-166: a value is accepted whole, or not at all; the core keeps what the input holds.
test('a value is accepted whole: a stale one never comes back, and take, drain and remap agree with get', async () => {
  const c = new Component('ts_accepted');
  const out = c.connectOut('/ts_acc', TEXT, { validFor: 0.1, history: 4 });
  const raw = c.connectOutGeneric('/ts_acc', TEXT);
  const input = c.connectIn('/ts_acc', TEXT);
  const garbage = new Uint8Array([0, 1, 0, 0, 0xff, 0xff, 0xff, 0x7f, 120]);
  out.set({ data: 'A' });
  assert.equal(input.get()?.['data'], 'A');
  const first = input.info()?.seq;
  raw.set(garbage);
  assert.throws(() => input.get(), (e: unknown) => e instanceof CromError && e.status === Status.Message);
  assert.equal(input.get()?.['data'], 'A', 'kept until its own expiry');
  assert.equal(input.info()?.seq, first);
  await sleep(160);
  assert.equal(input.get(), undefined);
  raw.set(garbage);
  assert.throws(() => input.get(), (e: unknown) => e instanceof CromError && e.status === Status.Message);
  assert.equal(input.get(), undefined, 'a stale value never comes back');
  // Counted by the core, which keeps the state of the input; the contract is its own too.
  assert.deepEqual([input.refused(), input.invalidTimes(), input.maxAge], [2, 0, undefined]);
  input.maxAge = 0.25;
  assert.equal(input.maxAge, 0.25);
  input.maxAge = 5e-10;
  assert.equal(input.maxAge, 1e-9, 'what the core rounded to');
  input.maxAge = undefined;
  assert.equal(input.maxAge, undefined);
  // TIME-01: a stamp 10 s ahead is invalid time, kept, never fresh, and counted.
  // In a domain of its own: whether a process takes faults is decided once per domain.
  const futureDir = `${dir}-future`;
  process.once('exit', () => rmSync(futureDir, { recursive: true, force: true }));
  process.env['CROM_SHM_DIR'] = futureDir;
  process.env['CROM_FAULTS'] = '1';
  const faulty = new Component('ts_future');
  const future = faulty.connectOut('/ts_future', TEXT);
  const ahead = faulty.connectIn('/ts_future', TEXT);
  execFileSync('crom', ['fault', '/ts_future', 'stamp', '+10s'], { stdio: 'ignore', timeout: 30000 });
  future.set({ data: 'future' });
  assert.equal(ahead.getFresh(1), undefined);
  assert.equal(ahead.get()?.['data'], 'future', 'kept, as a value');
  assert.equal(ahead.invalidTimes(), 1);
  faulty.close();
  delete process.env['CROM_FAULTS'];
  process.env['CROM_SHM_DIR'] = dir;
  // I18: take, drain and remap, then get.
  out.set({ data: 'B' });
  assert.equal(input.take()?.['data'], 'B');
  assert.equal(input.get()?.['data'], 'B');
  out.set({ data: 'C' });
  out.set({ data: 'D' });
  // Every message of the history once, A past its validity left out, the garbage never again.
  assert.deepEqual(input.drain().map(([m]) => m['data']), ['B', 'C', 'D']);
  assert.equal(input.get()?.['data'], 'D');
  assert.equal(input.remap('/ts_acc_empty'), true);
  assert.equal(input.get(), undefined);
  assert.equal(input.info(), undefined);
  assert.equal(input.topic, '/ts_acc_empty');
  // I20: what would round to nothing is refused, by the core.
  refused(() => c.connectOut('/ts_tiny', TEXT, { validFor: 1e-10 }), 'validFor');
  refused(() => input.getFresh(1e-10), 'maxAge');
  c.close();
});

test('an input asks for wait-free reads, and says its busy reads (D-177)', () => {
  const c = new Component('ts_wait_free');
  const out = c.connectOut('/ts_grows', TEXT);
  out.set({ data: 'grows' });
  const strict = c.connectIn('/ts_grows', TEXT, { waitFree: true });
  const plain = c.connectIn('/ts_grows', TEXT);
  assert.equal(strict.get()?.['data'], 'grows');
  // Outside a real-time cycle a read is never busy.
  assert.equal(strict.busy(), 0);
  assert.equal(plain.busy(), 0);
  c.close();
});

test('a TF broadcaster takes options: fixed, a message larger than its capacity is refused', () => {
  const c = new Component('ts_tf_fixed');
  const fixed = c.tfBroadcaster({ capacity: 2048, fixed: true });
  fixed.send('odom', 'base', 1n, Transform.fromTranslation(1, 0, 0));
  assert.throws(() => {
    for (let i = 0; i < 200; i++) fixed.sendStatic('base', `a_frame_with_a_long_name_${i}`, Transform.fromTranslation(0, 0, 0));
  }, (e: unknown) => e instanceof CromError);
  refused(() => c.tfBroadcaster({ deadline: 1 } as Options), "unknown setting 'deadline'");
  c.tfBroadcaster().send('map', 'odom', 1n, Transform.fromTranslation(0, 0, 0));
  c.close();
});

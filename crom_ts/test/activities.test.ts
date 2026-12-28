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

// Activities of components and run(...components) (D-161): each activity runs in a thread of
// CROM that hands its steps to the thread of Node through the turns of the run.

import { existsSync, readdirSync, rmSync } from 'node:fs';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { spawn, spawnSync } from 'node:child_process';
import { Component, CromError, Cycle, run, Status } from '@crom/node';

const dir = `/dev/shm/crom-ts-activities-${process.pid}`;
// Gone when the process ends: what closes after the tests does not make it again.
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '49';
process.env['CROM_AUTOSTART'] = '0';

const sleep = (ms: number) => new Promise((resolve) => setTimeout(resolve, ms));
const isArgument = (e: unknown) => e instanceof CromError && e.status === Status.Argument;

async function until(what: () => boolean, why: string): Promise<void> {
  for (let i = 0; i < 500 && !what(); i++) await sleep(10);
  assert(what(), why);
}

// `crom lifecycle set`, as a program that manages others asks it.
function lifecycleSet(node: string, transition: string): Promise<number | null> {
  const prefix = (process.env['AMENT_PREFIX_PATH'] ?? '').split(':').find((p) => p.endsWith('/crom'));
  assert(prefix, 'the crom package is not in AMENT_PREFIX_PATH');
  return new Promise((resolve) => {
    const child = spawn(`${prefix}/bin/crom`, ['lifecycle', 'set', node, transition], { env: process.env });
    child.on('exit', (code) => resolve(code));
  });
}

test('two activities of one component, each at its rate, until one stops the run', async () => {
  const node = new Component('ts_two_rates');
  let fast = 0;
  let slow = 0;
  let traced = false;
  let late: Cycle | undefined;
  node.activity('fast', { hz: 100 }, (cycle) => {
    fast++;
    assert.equal(cycle.number, fast);
    if (fast === 40) cycle.stop();
  });
  node.activity('slow', { period: 0.05 }, (cycle) => {
    slow++;
    traced = cycle.span('work', () => true);
    late = cycle;
  });
  let ticks = 0;
  const timer = setInterval(() => ticks++, 5);
  const reports = await run(node, { handleSignals: false });
  clearInterval(timer);
  assert.equal(reports.length, 2);
  assert.deepEqual(
    reports.map((r) => [r.component, r.activity, r.stop]),
    [
      ['ts_two_rates', 'fast', 'step'],
      ['ts_two_rates', 'slow', 'together'],
    ],
  );
  assert.equal(reports[0]!.steps, 40);
  assert.equal(fast, 40);
  // 40 steps at 100 Hz are about 0.4 s: some steps at 20 Hz, fewer than the fast ones.
  assert(slow >= 2 && slow < 40, `${slow} slow steps`);
  assert.equal(reports[1]!.steps, slow);
  assert(traced, 'a span returns what its work returns');
  // A span after its step is refused.
  assert.throws(() => late!.span('after', () => 1), isArgument);
  // The event loop went on between the steps; how often is the machine's (D-173).
  assert(ticks > 0, 'the event loop stood still');
  node.close();
});

test('a slow async step holds only its own activity', async () => {
  const node = new Component('ts_slow_async');
  let fast = 0;
  const during: number[] = [];
  let open = 0;
  let overlapped = false;
  node.activity('slow', { hz: 50 }, async () => {
    open++;
    if (open > 1) overlapped = true;
    const before = fast;
    await sleep(300);
    during.push(fast - before);
    open--;
  });
  node.activity('fast', { hz: 100 }, (cycle) => {
    fast++;
    if (during.length >= 2) cycle.stop();
  });
  const [slow, quick] = await run(node, { handleSignals: false });
  // About 30 fast steps went by while each slow step waited: a few at least. The last one
  // may end after the run did, and run waits for it.
  assert(during.slice(0, 2).every((n) => n >= 5), `fast steps during the slow ones: ${during.join(', ')}`);
  assert(!overlapped, 'two steps of one activity at once');
  assert.equal(quick!.stop, 'step');
  assert(slow!.steps >= 2, `${slow!.steps} slow steps`);
  // Each slow step overran its 20 ms deadline: the core counted them.
  assert(slow!.deadlineMisses >= 1 && slow!.maxStep >= 0.25, JSON.stringify(slow));
  node.close();
});

test('what a step throws rejects run once everything stopped, and the activities are used up', async () => {
  const node = new Component('ts_thrower');
  let other = 0;
  node.activity('bad', { hz: 100 }, (cycle) => {
    if (cycle.number === 3) throw new Error('on purpose');
  });
  node.activity('other', { hz: 100 }, () => {
    other++;
  });
  await assert.rejects(run(node, { handleSignals: false }), /on purpose/);
  const seen = other;
  await sleep(50);
  assert.equal(other, seen, 'no step after run left');
  // An async step that rejects, in a new run with new activities.
  let begun = 0;
  // It throws once the other one began (ordered by a counter, 16.18), from its second cycle.
  node.activity('async_bad', { hz: 100 }, async (cycle) => {
    await sleep(1);
    if (cycle.number >= 2 && begun >= 1) throw new RangeError('later');
  });
  node.activity('long', { hz: 100 }, async () => {
    begun++;
    await sleep(100);
  });
  await assert.rejects(run(node, { handleSignals: false }), (e: unknown) => e instanceof RangeError);
  assert(begun >= 1);
  // The component goes on: another run with an activity made now.
  node.activity('again', { hz: 200, maxCycles: 3 }, () => undefined);
  const [again] = await run(node, { handleSignals: false });
  assert.equal(again!.steps, 3);
  node.close();
});

test('a component as a class: it starts unconfigured, and its onTransition takes it to work', async () => {
  const seen: string[] = [];
  class Counter extends Component {
    count = 0;

    constructor() {
      super('ts_counter');
      this.startIn('unconfigured');
      this.activity('count', { hz: 100 }, (c) => this.step(c));
    }

    step(cycle: Cycle): void {
      this.count++;
      if (this.count === 5) cycle.stop();
    }

    async onTransition(transition: string): Promise<boolean> {
      seen.push(transition);
      await sleep(5);
      return transition !== 'cleanup';
    }
  }
  const node = new Counter();
  const running = run(node, { handleSignals: false });
  await until(() => node.state === 'unconfigured', 'unconfigured at the start');
  await sleep(100);
  assert.equal(node.count, 0, 'no step while it is not active');
  assert.equal(await lifecycleSet('/ts_counter', 'configure'), 0);
  assert.equal(node.state, 'inactive');
  // Refused by its code: crom says so, and it stays.
  assert.notEqual(await lifecycleSet('/ts_counter', 'cleanup'), 0);
  assert.equal(node.state, 'inactive');
  assert.equal(await lifecycleSet('/ts_counter', 'activate'), 0);
  const [report] = await running;
  assert.equal(report!.steps, 5);
  assert.deepEqual(seen.slice(0, 3), ['configure', 'cleanup', 'activate']);
  node.close();
});

// D-182: the cycles due while code for a transition runs are withheld, never held: no
// contract broke.
test('a transition withholds the cycles due meanwhile and holds none', async () => {
  const node = new Component('ts_withheld');
  const boss = new Component('ts_withheld_boss');
  const manager = boss.manager(2);
  let steps = 0;
  let stop = false;
  // Two activities: whichever does not drive the life cycle has cycles due during its code.
  for (const name of ['a', 'b']) {
    node.activity(name, { hz: 1000 }, (cycle) => {
      steps++;
      if (stop) cycle.stop();
    });
  }
  // Long enough for several cycles of the activities to be due meanwhile.
  node.setOnTransition(async () => {
    await sleep(20);
    return true;
  });
  const running = run(node, { handleSignals: false });
  await until(() => steps > 5, 'the steps');
  assert.deepEqual(await manager.transition('/ts_withheld', 'deactivate').wait(5), { done: true });
  assert.deepEqual(await manager.transition('/ts_withheld', 'activate').wait(5), { done: true });
  const now = steps;
  await until(() => steps > now, 'steps after activating');
  stop = true;
  const reports = await running;
  assert(reports.every((r) => r.held === 0), JSON.stringify(reports));
  assert(reports.reduce((sum, r) => sum + r.withheld, 0) > 0, JSON.stringify(reports));
  manager.close();
  boss.close();
  node.close();
});

test('code given for the transitions is called in order, and the code of a run is not kept', async () => {
  const node = new Component('ts_given_code');
  const seen: string[] = [];
  node.setOnTransition((t) => (seen.push(t), true));
  node.activity('once', { hz: 100, maxCycles: 2 }, () => undefined);
  await run(node, { handleSignals: false });
  assert.deepEqual(seen.slice(0, 2), ['configure', 'activate']);
  const before = seen.length;
  node.setOnTransition(undefined);
  node.activity('twice', { hz: 100, maxCycles: 2 }, () => undefined);
  const [r] = await run(node, { handleSignals: false });
  assert.equal(r!.steps, 2);
  assert.equal(seen.length, before, 'taken away: not called');
  node.close();
});

test('an activity writes the outputs it declares, from its steps', async () => {
  const node = new Component('ts_owned_out');
  const reader = new Component('ts_owned_reader');
  const out = node.connectOut('/ts_owned', 'std_msgs/msg/String');
  const input = reader.connectIn('/ts_owned', 'std_msgs/msg/String');
  node.activity('talk', { hz: 100, maxCycles: 5, outputs: [out] }, async (cycle) => {
    await sleep(1);
    out.set({ data: `said ${cycle.number}` });
  });
  const [report] = await run(node, { handleSignals: false });
  assert.equal(report!.steps, 5);
  assert.equal(input.get()?.data, 'said 5');
  node.close();
  reader.close();
});

test('code for a transition that throws ends the run with what it threw', async () => {
  const node = new Component('ts_failing_code');
  let steps = 0;
  node.setOnTransition((t) => {
    if (t === 'configure') throw new Error('no calibration file');
    return true;
  });
  node.activity('work', { hz: 100 }, () => {
    steps++;
  });
  await assert.rejects(run(node, { handleSignals: false }), /no calibration file/);
  assert.equal(steps, 0, 'never configured, never active');
  assert.equal(node.state, 'unconfigured', 'its error processing recovered it');
  node.close();
});

test('a shared trigger raised by one activity wakes another at once', async () => {
  const node = new Component('ts_triggers');
  const ready = node.trigger('path_ready');
  let plans = 0;
  let follows = 0;
  node.activity('plan', { hz: 20, raises: [ready] }, (cycle) => {
    plans++;
    ready.raise();
    if (plans === 10) cycle.stop();
  });
  // No clock: it runs only when the trigger is raised.
  node.activity('follow', { on: [ready] }, () => {
    follows++;
  });
  // Outside a step it is refused.
  assert.throws(() => ready.raise(), (e: unknown) => e instanceof CromError);
  const [plan, follow] = await run(node, { handleSignals: false });
  assert.equal(plan!.steps, 10);
  // Each plan woke it; the last may be cut by the end of the run.
  assert(follows >= 5 && follows <= 10, `${follows} follows for 10 plans`);
  assert.equal(follow!.steps, follows);
  // A trigger a run uses is not closed under it; after, it is.
  ready.close();
  assert.throws(() => ready.raise(), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  node.close();
});

test('onNewData wakes an activity when data is published, its picture in the step', async () => {
  const talker = new Component('ts_data_talker');
  const listener = new Component('ts_data_listener');
  const out = talker.connectOut('/ts_data', 'std_msgs/msg/String');
  const input = listener.connectIn('/ts_data', 'std_msgs/msg/String');
  const heard: string[] = [];
  listener.activity('listen', { onNewData: [input] }, (cycle) => {
    const m = input.get();
    if (m) heard.push(m['data'] as string);
    if (heard.length >= 5) cycle.stop();
  });
  let sent = 0;
  const timer = setInterval(() => out.set({ data: `m${++sent}` }), 20);
  // Its input is its own while the run lasts: not read outside its steps.
  const running = run(listener, { handleSignals: false });
  await sleep(10);
  assert.throws(() => input.get(), (e: unknown) => e instanceof CromError && e.status === Status.WouldBlock);
  const [report] = await running;
  clearInterval(timer);
  assert(heard.length >= 5, `heard ${heard.length}`);
  assert.equal(new Set(heard).size, heard.length, 'each step for new data');
  // Woken by data only: about one step per message, not ten per second of a clock.
  assert(report!.steps <= sent + 1, `${report!.steps} steps for ${sent} messages`);
  // After the run the input is the program's again.
  input.get();
  talker.close();
  listener.close();
});

test('onRequest wakes an activity when its server is asked', async () => {
  const server = new Component('ts_req_server');
  const asker = new Component('ts_req_client');
  const add = server.serve('/ts_req_add', 'example_interfaces/srv/AddTwoInts');
  const client = asker.client('/ts_req_add', 'example_interfaces/srv/AddTwoInts');
  let served = 0;
  server.activity('answer', { onRequest: [add] }, (cycle) => {
    served += add.serve((r) => ({ sum: (r['a'] as bigint) + (r['b'] as bigint) }));
    if (served >= 3) cycle.stop();
  });
  const running = run(server, { handleSignals: false });
  const sums: bigint[] = [];
  for (const n of [1n, 2n, 3n]) sums.push((await client.ask({ a: n, b: 10n }, 5))['sum'] as bigint);
  const [report] = await running;
  assert.deepEqual(sums, [11n, 12n, 13n]);
  assert(report!.steps >= 3 && report!.steps <= 10, `${report!.steps} steps for 3 requests, one after another`);
  server.close();
  asker.close();
});

// D-181: with a clock of 30 s and no atMost, each request as it comes (the old rule answered the
// second at the next tick). With atMost, on any load (16.18) its runs are its first, by the
// clock, and at most one per gap among the instants that passed (a run serves every request
// there, also those that come while it serves). Gives how many steps ran and how long the run
// took, in seconds.
async function serveThreeWithASlowClock(name: string, atMost?: number): Promise<[number, number]> {
  const server = new Component(`ts_${name}_server`);
  const asker = new Component(`ts_${name}_client`);
  const add = server.serve(`/ts_${name}_add`, 'example_interfaces/srv/AddTwoInts');
  const client = asker.client(`/ts_${name}_add`, 'example_interfaces/srv/AddTwoInts');
  let served = 0;
  let steps = 0;
  const options = atMost === undefined ? { period: 30, onRequest: [add] } : { period: 30, onRequest: [add], atMost };
  server.activity('answer', options, (cycle) => {
    steps += 1;
    served += add.serve((r) => ({ sum: (r['a'] as bigint) + (r['b'] as bigint) }));
    if (served >= 3) cycle.stop();
  });
  const start = Date.now();
  const running = run(server, { handleSignals: false });
  for (const n of [1n, 2n, 3n]) assert.equal((await client.ask({ a: n, b: 10n }, 10))['sum'], n + 10n);
  await running;
  const took = (Date.now() - start) / 1000;
  server.close();
  asker.close();
  return [steps, took];
}

test('onRequest with a clock of 30 s serves each request as it comes', async () => {
  const [, took] = await serveThreeWithASlowClock('slow');
  assert(took < 10, `${took} s`);
});

test('onRequest with atMost waits for its gap, never for its clock', async () => {
  const [steps, took] = await serveThreeWithASlowClock('limited', 5);
  assert(steps <= 2 + Math.floor(took / 0.2) && took < 10, `${steps} steps in ${took} s`);
});

test('several components in one run, each with its life cycle', async () => {
  const a = new Component('ts_many_a');
  const b = new Component('ts_many_b');
  const seen: string[] = [];
  b.setOnTransition((t) => (seen.push(t), true));
  let as = 0;
  a.activity('a', { hz: 100 }, (cycle) => {
    if (++as === 10) cycle.stop();
  });
  b.activity('b1', { hz: 50 }, () => undefined);
  b.activity('b2', { hz: 50 }, () => undefined);
  const reports = await run(a, b, { handleSignals: false });
  assert.deepEqual(
    reports.map((r) => `${r.component}:${r.activity}:${r.stop}`),
    ['ts_many_a:a:step', 'ts_many_b:b1:together', 'ts_many_b:b2:together'],
  );
  assert.deepEqual(seen.slice(0, 2), ['configure', 'activate']);
  a.close();
  b.close();
});

test('the arguments of an activity and of a run are checked', async () => {
  const node = new Component('ts_activity_args');
  const other = new Component('ts_activity_args_other');
  const input = node.connectIn('/ts_args_in', 'std_msgs/msg/String');
  const out = node.connectOut('/ts_args_out', 'std_msgs/msg/String');
  const theirs = other.trigger('theirs');
  const step = () => undefined;
  const bad: [string, unknown, unknown][] = [
    ['unknown option', { hz: 10, rate: 3 }, step],
    ['options not an object', 10, step],
    ['both clocks', { hz: 10, period: 0.1 }, step],
    ['no clock and nothing that wakes it', {}, step],
    ['hz not a number', { hz: '10' }, step],
    ['hz zero', { hz: 0 }, step],
    ['negative period', { period: -1 }, step],
    ['step not a function', { hz: 10 }, 'step'],
    ['inputs not a list', { hz: 10, inputs: input }, step],
    ['an output as an input', { hz: 10, inputs: [out] }, step],
    ['an input as an output', { hz: 10, outputs: [input] }, step],
    ['an input given twice', { hz: 10, inputs: [input, input] }, step],
    ['onNewData of outputs', { onNewData: [out] }, step],
    ['onRequest of inputs', { onRequest: [input] }, step],
    ['on not triggers', { on: ['t'] }, step],
    ['a trigger of another component', { hz: 10, raises: [theirs] }, step],
    ['atMost zero', { hz: 10, atMost: 0 }, step],
    ['atMost negative', { hz: 10, atMost: -5 }, step],
    ['atMost not a number', { hz: 10, atMost: Number.NaN }, step],
    ['atMost without limit', { hz: 10, atMost: Number.POSITIVE_INFINITY }, step],
    ['atMost not a number at all', { hz: 10, atMost: '5' }, step],
    ['maxCycles negative', { hz: 10, maxCycles: -1 }, step],
    ['maxCycles not whole', { hz: 10, maxCycles: 1.5 }, step],
    ['a deadline that cannot be', { hz: 10, deadline: -0.1 }, step],
    ['onMiss unknown', { hz: 10, onMiss: 'panic' }, step],
  ];
  for (const [why, options, code] of bad) {
    assert.throws(() => node.activity('x', options as never, code as never), isArgument, why);
  }
  assert.throws(() => node.activity('not a name', { hz: 10 }, step), (e: unknown) => e instanceof CromError, 'a name with spaces');
  assert.throws(() => node.activity('a\0b', { hz: 10 }, step), isArgument);
  assert.throws(() => node.trigger('t\0'), isArgument);
  assert.throws(() => node.startIn('finalized' as never), isArgument);
  assert.throws(() => node.startIn('asleep' as never), isArgument);
  assert.throws(() => node.setOnTransition(5 as never), isArgument);
  // Declared outputs are taken as outputs: the core checks the rest when the run starts.
  node.activity('talk', { hz: 10, outputs: [out], inputs: [input], maxCycles: 1 }, step).close();
  await assert.rejects(run(node, node), isArgument);
  await assert.rejects(run(node, { handleSignals: 'yes' } as never), isArgument);
  await assert.rejects(run(node, { signals: false } as never), isArgument);
  await assert.rejects(run(node, 5 as never), isArgument);
  await assert.rejects((run as (...a: unknown[]) => Promise<unknown>)(), isArgument);
  await assert.rejects((run as (...a: unknown[]) => Promise<unknown>)({ hz: 10 }), isArgument);
  // A trigger run on and raised by nobody: the core refuses the run.
  const lonely = node.trigger('lonely');
  node.activity('waits', { on: [lonely] }, step);
  await assert.rejects(run(node, { handleSignals: false }), (e: unknown) => e instanceof CromError);
  // What a run uses must be open.
  const closing = node.connectIn('/ts_args_closed', 'std_msgs/msg/String');
  node.activity('reads', { hz: 10, inputs: [closing] }, step);
  closing.close();
  await assert.rejects(run(node, { handleSignals: false }), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  other.close();
  node.close();
  assert.throws(() => node.activity('late', { hz: 10 }, step), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  assert.throws(() => node.trigger('late'), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  await assert.rejects(run(node), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
});

test('atMost limits the runs for data, by the core; a clockless activity is woken only by them', async () => {
  const talker = new Component('ts_most_talker');
  const listener = new Component('ts_most_listener');
  const out = talker.connectOut('/ts_most', 'std_msgs/msg/String');
  const input = listener.connectIn('/ts_most', 'std_msgs/msg/String');
  let steps = 0;
  const started = Date.now();
  listener.activity('listen', { onNewData: [input], atMost: 10 }, (cycle) => {
    input.get();
    if (++steps === 5) cycle.stop();
  });
  // Data every 2 ms, far more than 10 runs a second allow.
  const timer = setInterval(() => out.set({ data: 'x' }), 2);
  const [report] = await run(listener, { handleSignals: false });
  clearInterval(timer);
  const took = Date.now() - started;
  assert.equal(report!.steps, 5);
  // Five runs at most 100 ms apart: at least 400 ms.
  assert(took >= 380, `five runs took ${took} ms`);
  talker.close();
  listener.close();
});

test('onRequest wakes an activity when its server of several goals is asked', async () => {
  const server = new Component('ts_goals_req_server');
  const asker = new Component('ts_goals_req_client');
  const goals = server.serveActionGoals('/ts_goals_req', 'example_interfaces/action/Fibonacci');
  const client = asker.actionClient('/ts_goals_req', 'example_interfaces/action/Fibonacci');
  let done = false;
  // Woken by the goal, and by who asks for its result: each step looks at what arrived.
  server.activity('pursue', { onRequest: [goals] }, (cycle) => {
    goals.poll();
    for (let asked = goals.takeGoal(); asked; asked = goals.takeGoal()) {
      goals.accept(asked[0]);
      goals.succeed(asked[0], { sequence: [0, 1, 1] });
    }
    if (done) cycle.stop();
  });
  const running = run(server, { handleSignals: false });
  const outcome = await client.ask({ order: 2 }, { timeout: 10 });
  done = true;
  // One more request to wake it, so that it sees it is done.
  client.send({ order: 1 });
  const [report] = await running;
  assert.equal(outcome.status, 'succeeded');
  assert.deepEqual(outcome.result['sequence'], [0, 1, 1]);
  assert(report!.steps >= 1 && report!.steps <= 10, `${report!.steps} steps`);
  server.close();
  asker.close();
});

test('a class makes its transitions by hand before its run, with its own onTransition', async () => {
  class Blinker extends Component {
    seen: string[] = [];
    refuse = '';
    constructor() {
      super('ts_blinker');
      this.startIn('unconfigured');
    }

    onTransition(transition: string): boolean {
      this.seen.push(transition);
      return transition !== this.refuse;
    }
  }
  const node = new Blinker();
  assert.equal(node.transition('configure'), true);
  assert.equal(node.transition('activate'), true);
  let steps = 0;
  const report = await node.run({ hz: 1000, maxCycles: 3, handleSignals: false }, () => {
    steps++;
  });
  assert.equal(report.steps, 3);
  assert.equal(steps, 3);
  assert.deepEqual(node.seen, ['configure', 'activate']);
  // Its code refuses to activate again; code given by hand is used instead of its own.
  assert.equal(node.transition('deactivate'), true);
  node.refuse = 'activate';
  assert.equal(node.transition('activate'), false);
  assert.equal(node.transition('activate', () => true), true);
  assert.deepEqual(node.seen, ['configure', 'activate', 'deactivate', 'activate']);
  assert.equal(node.state, 'active');
  node.close();
});

// ---- A component says how it runs (D-174) ----

class TsTalker extends Component {
  readonly out;
  private said = 0;
  // Says the next only once the last was heard (`heard()`): ordered by a counter, not by a
  // rate a loaded machine may not keep (16.18).
  constructor(
    private readonly until: number,
    private readonly heard: () => number,
  ) {
    super('ts_declared_talker');
    this.out = this.connectOut('/ts_declared', 'std_msgs/msg/String');
    this.schedule({ period: 0.02 });
  }
  step(cycle: Cycle): void {
    if (this.heard() < this.said) return;
    if (this.said === this.until) {
      cycle.stop();
      return;
    }
    this.out.set({ data: String(++this.said) });
  }
}

class TsListener extends Component {
  readonly chatter;
  readonly heard: string[] = [];
  constructor() {
    super('ts_declared_listener');
    this.chatter = this.connectIn('/ts_declared', 'std_msgs/msg/String');
    this.schedule({ onNewData: [this.chatter] });
  }
  step(): void {
    const m = this.chatter.get();
    if (m) this.heard.push(m['data'] as string);
  }
}

test('a class declares its schedule and run() runs it', async () => {
  let steps = 0;
  const node = new Component('ts_declared_counter');
  const own = node.schedule({ period: 0.002, maxCycles: 5 }, () => void steps++);
  assert.equal(own.name, 'ts_declared_counter');
  const report = await node.run({ handleSignals: false });
  assert.equal(report.steps, 5);
  assert.equal(report.stop, 'max_cycles');
  assert.equal(steps, 5);
  // Used up by the run: run() again has nothing declared.
  await assert.rejects(node.run({ handleSignals: false }), (e: unknown) => isArgument(e) && String(e).includes('declares no schedule'));
  await assert.rejects(node.run({ hz: 1 } as never), isArgument);
  // Declared twice: said at once; with no step and no method step(), said too.
  node.schedule({ period: 0.002 }, () => undefined);
  assert.throws(() => node.schedule({ period: 0.003 }, () => undefined), isArgument);
  const bare = new Component('ts_declared_bare');
  assert.throws(() => bare.schedule({ hz: 10 }), isArgument);
  node.close();
  bare.close();
});

test('components with their own schedules run together, on data and by rate', async () => {
  const listener = new TsListener();
  const talker = new TsTalker(10, () => listener.heard.length);
  const reports = await run(talker, listener, { handleSignals: false });
  assert.deepEqual(
    reports.map((r) => `${r.component}:${r.activity}:${r.stop}`),
    ['ts_declared_talker:ts_declared_talker:step', 'ts_declared_listener:ts_declared_listener:together'],
  );
  // Each said once it was heard: the listener, woken by each, heard all ten in order.
  assert.deepEqual(listener.heard, Array.from({ length: 10 }, (_, i) => String(i + 1)));
  talker.close();
  listener.close();
});

test('several components with different rates, each at its own', async () => {
  const counts = [0, 0, 0];
  const nodes = ['ts_rate_fast', 'ts_rate_middle', 'ts_rate_slow'].map((n) => new Component(n));
  nodes[0]!.schedule({ period: 0.01 }, (cycle) => {
    if (++counts[0]! === 50) cycle.stop();
  });
  nodes[1]!.schedule({ period: 0.025 }, () => void counts[1]!++);
  nodes[2]!.schedule({ period: 0.1 }, () => void counts[2]!++);
  const started = Date.now();
  const reports = await run(nodes[0]!, nodes[1]!, nodes[2]!, { handleSignals: false });
  const took = Date.now() - started;
  assert.equal(reports[0]!.steps, 50);
  // Each at its own: never more often than its period, however late a loaded machine makes
  // it (how many fewer is the machine's, 16.18).
  assert(counts[1]! <= Math.floor(took / 25) + 1, `${counts[1]} at 40 Hz in ${took} ms`);
  assert(counts[2]! <= Math.floor(took / 100) + 1, `${counts[2]} at 10 Hz in ${took} ms`);
  assert.equal(reports[1]!.steps, counts[1]);
  assert.equal(reports[2]!.steps, counts[2]);
  for (const n of nodes) n.close();
});

test('a server declares its schedule on its requests; a schedule next to an activity is refused', async () => {
  const server = new Component('ts_declared_server');
  const asker = new Component('ts_declared_client');
  const add = server.serve('/ts_declared_add', 'example_interfaces/srv/AddTwoInts');
  const client = asker.client('/ts_declared_add', 'example_interfaces/srv/AddTwoInts');
  server.schedule({ onRequest: [add], maxCycles: 3 }, () => {
    add.serve((r) => ({ sum: (r['a'] as bigint) + (r['b'] as bigint) }));
  });
  const running = server.run({ handleSignals: false });
  const sums: bigint[] = [];
  for (const n of [1n, 2n, 3n]) sums.push((await client.ask({ a: n, b: 10n }, 5))['sum'] as bigint);
  const report = await running;
  assert.deepEqual(sums, [11n, 12n, 13n]);
  assert.equal(report.steps, 3);
  server.close();
  asker.close();
  // A schedule that raises a trigger, and an activity on it: one way too many.
  const planner = new Component('ts_declared_planner');
  const ready = planner.trigger('ready');
  planner.schedule({ period: 0.005, raises: [ready] }, (cycle) => {
    if (cycle.number % 2 === 0 && cycle.number <= 8) ready.raise();
    if (cycle.number >= 20) cycle.stop();
  });
  planner.activity('follow', { on: [ready] }, () => undefined);
  // Its schedule and an activity: the run refuses both.
  await assert.rejects(run(planner, { handleSignals: false }), (e: unknown) => isArgument(e) && String(e).includes('make its step one more activity'));
  ready.close();
  planner.close();
});

// The turns of a run are rung on a socket the event loop watches: no thread of the pool of
// libuv (4 threads) is held by a run, so waits of the program that fill the pool never hold
// its steps up (the stalls of 2026-12-25), in either form of run.
test('waits that fill the pool of libuv never hold a run up, in either form', async () => {
  const node = new Component('ts_pool_full');
  const silent = [1, 2, 3, 4, 5].map((i) => node.connectIn(`/ts_pool_silent${i}`, 'std_msgs/msg/String'));
  const waits = silent.map((i) => i.wait(2));
  let t0 = Date.now();
  const declared = new Component('ts_pool_declared');
  declared.schedule({ hz: 100, maxCycles: 5 }, () => undefined);
  const [report] = await run(declared, { handleSignals: false });
  assert.equal(report!.steps, 5);
  assert(Date.now() - t0 < 2000, `the declared schedule ran in ${Date.now() - t0} ms, held up by the waits`);
  t0 = Date.now();
  const given = await node.run({ hz: 100, maxCycles: 5, handleSignals: false }, () => undefined);
  assert.equal(given.steps, 5);
  assert(Date.now() - t0 < 2000, `run(options, step) ran in ${Date.now() - t0} ms, held up by the waits`);
  assert.deepEqual(await Promise.all(waits), [false, false, false, false, false]);
  declared.close();
  node.close();
});

// onStuck: [s, 'exit'] ends the process in both forms, by one rule of the core (D-168): at once,
// whatever the thread of Node is doing, and whatever waits on it.
test("onStuck 'exit' ends the process with a declared schedule and with run(options, step)", () => {
  const forms = {
    declared: `n.schedule({ hz: 50, onStuck: [0.3, 'exit'] }, (c) => { while (c.number === 3) busy(1000); }); n.run();`,
    given: `n.run({ hz: 50, onStuck: [0.3, 'exit'] }, (c) => { while (c.number === 3) busy(1000); });`,
  };
  for (const [form, code] of Object.entries(forms)) {
    const program = `
const crom = require('@crom/node');
const busy = (ms) => Atomics.wait(new Int32Array(new SharedArrayBuffer(4)), 0, 0, ms);
const n = new crom.Component('ts_stuck_${form}');
${code}
`;
    const t0 = Date.now();
    const done = spawnSync(process.execPath, ['-e', program], { env: process.env, encoding: 'utf8', timeout: 20000 });
    assert.equal(done.status, 70, `${form}: ${done.stderr}`);
    assert(Date.now() - t0 < 10000, `${form}: ended after ${Date.now() - t0} ms`);
    assert(done.stderr.includes("stuck in its step"), done.stderr);
  }
});

// D-162 "an activity too": woken by the data of inputs it does not own, generic ones too;
// generic ports are ports as any other in a schedule.
test('an activity wakes on inputs it does not own, and generic ports are first-class', async () => {
  const writer = new Component('ts_writer_of');
  const node = new Component('ts_watcher');
  const scan = node.connectIn('/ts_scan_of', 'std_msgs/msg/String');
  const raw = node.connectInGeneric('/ts_raw_of', 'std_msgs/msg/String');
  const sink = node.connectOutGeneric('/ts_raw_of_out', 'std_msgs/msg/String');
  const got: (string | number)[] = [];
  node.activity('sense', { onNewDataOf: [scan, raw], outputs: [sink] }, (cycle) => {
    for (const [m] of scan.drain()) got.push(String((m as { data: string }).data));
    for (const [bytes] of raw.drain()) {
      sink.set(bytes);
      got.push(bytes.length);
    }
    if (got.length >= 2) cycle.stop();
  });
  const outScan = writer.connectOut('/ts_scan_of', 'std_msgs/msg/String');
  const outRaw = writer.connectOut('/ts_raw_of', 'std_msgs/msg/String');
  const t0 = Date.now();
  setTimeout(() => outScan.set({ data: 'news' }), 150);
  setTimeout(() => outRaw.set({ data: 'raw' }), 250);
  const [report] = await run(node, { handleSignals: false });
  // No clock: only data runs it (a bound of seconds says it did not hang, 16.18).
  assert(Date.now() - t0 < 10000, `woken by data: ${Date.now() - t0} ms`);
  assert.equal(got[0], 'news');
  assert.equal(typeof got[1], 'number');
  assert(report!.steps >= 2);
  // A generic input owned by an activity, woken by its data.
  const relay = new Component('ts_relay_generic');
  const source = relay.connectInGeneric('/ts_raw_of', 'std_msgs/msg/String');
  relay.schedule({ onNewData: [source] }, (cycle) => {
    if (source.drain().length > 0) cycle.stop();
  });
  const again = setInterval(() => outRaw.set({ data: 'again' }), 20);
  await relay.run({ handleSignals: false });
  clearInterval(again);
  assert.throws(() => node.activity('x', { onNewDataOf: [sink as never] }, () => undefined), isArgument);
  relay.close();
  node.close();
  writer.close();
});

// maxCycles: the core's rule in every language; zero makes no sense (no limit: leave it out).
test('maxCycles 0 is refused by the core, as in every language', () => {
  const node = new Component('ts_zero_cycles');
  assert.throws(() => node.activity('x', { hz: 10, maxCycles: 0 }, () => undefined), isArgument);
  assert.throws(() => node.activity('y', { hz: 10, maxCycles: 1.5 }, () => undefined), isArgument);
  node.close();
});

test('onNewDataOf and onTopics wake an activity on inputs it does not own (D-162)', async () => {
  for (const by of ['ports', 'topics'] as const) {
    const talker = new Component(`ts_of_talker_${by}`);
    const listener = new Component(`ts_of_listener_${by}`);
    const topic = `/ts_of_${by}`;
    const out = talker.connectOut(topic, 'std_msgs/msg/String');
    const input = listener.connectIn(topic, 'std_msgs/msg/String');
    const heard: string[] = [];
    // A clock of one cycle in ten seconds: what runs sooner was woken by the data, at most
    // 100 times a second (without atMost, as often as its clock, 8.23 rule 5).
    const wake = by === 'ports' ? { onNewDataOf: [input] } : { onTopics: [topic] };
    const t0 = Date.now();
    listener.activity('listen', { period: 10, atMost: 100, ...wake }, (cycle) => {
      for (const [m] of input.drain()) heard.push(m['data'] as string);
      if (heard.length >= 5) cycle.stop();
    });
    let sent = 0;
    const timer = setInterval(() => out.set({ data: `m${++sent}` }), 20);
    const running = run(listener, { handleSignals: false });
    // Not its own: the program still reads it while the run lasts.
    await sleep(10);
    input.get();
    await running;
    clearInterval(timer);
    assert(heard.length >= 5, `${by}: heard ${heard.length}`);
    assert(Date.now() - t0 < 10000, `${by}: woken by data, not by the clock: ${Date.now() - t0} ms`);
    talker.close();
    listener.close();
  }
});

test('onNewDataOf and onTopics are checked', () => {
  const node = new Component('ts_of_checked');
  const input = node.connectIn('/ts_of_checked', 'std_msgs/msg/String');
  const step = () => {};
  assert.throws(() => node.activity('a', { hz: 1, onNewDataOf: [input, input] }, step), isArgument);
  assert.throws(() => node.activity('b', { hz: 1, onNewDataOf: ['/x'] as never }, step), isArgument);
  assert.throws(() => node.activity('c', { hz: 1, onTopics: [7] as never }, step), isArgument);
  // A name that is not a topic is said by the core.
  assert.throws(() => node.activity('d', { hz: 1, onTopics: ['not a topic'] }, step), isArgument);
  // Woken only by them, with no clock.
  node.activity('e', { onTopics: ['/ts_of_checked'] }, step).close();
  node.close();
});

test('a step given to run() wakes on its own inputs and servers, as an activity of one step', async () => {
  const talker = new Component('ts_run_woken_talker');
  const listener = new Component('ts_run_woken');
  const out = talker.connectOut('/ts_run_woken', 'std_msgs/msg/String');
  const input = listener.connectIn('/ts_run_woken', 'std_msgs/msg/String');
  const heard: string[] = [];
  let sent = 0;
  const timer = setInterval(() => out.set({ data: `m${++sent}` }), 20);
  const transitions: string[] = [];
  // A clock of one cycle in ten seconds: what runs sooner was woken by the data.
  const report = await listener.run({
    hz: 0.1, inputs: [input], onNewData: [input], handleSignals: false,
    onTransition: (t) => transitions.push(t) > 0,
  }, (cycle) => {
    const m = input.get();
    if (m) heard.push(m['data'] as string);
    if (heard.length >= 5) cycle.stop();
  });
  clearInterval(timer);
  assert(heard.length >= 5 && report.steps >= 5, `heard ${heard.length}`);
  assert.deepEqual(transitions.slice(0, 2), ['configure', 'activate']);
  // Its code for the transitions is of that run, not kept.
  assert.equal((listener as unknown as { onTransitionCode: unknown }).onTransitionCode, undefined);
  // With a name it is an activity, made with activity(); without a component, refused.
  await assert.rejects(listener.run({ hz: 1, name: 'x', onNewData: [input] }, () => {}), isArgument);
  talker.close();
  listener.close();
});

// ---- A declared schedule is one cycle, which drives its component (D-174) ----

test('a declared schedule is one cycle, its component\'s, which makes its transitions', async () => {
  const pages = () =>
    existsSync(`${dir}/status`) ? readdirSync(`${dir}/status`).filter((f) => f.endsWith('.status')).length : 0;
  const before = pages();
  const seen: number[] = [];
  const told: string[] = [];
  class Placed extends Component {
    constructor() {
      super('ts_placed');
      this.schedule({ period: 0.005, maxCycles: 10 });
    }
    step(): void {
      seen.push(pages());
    }
    onTransition(transition: string): boolean {
      told.push(transition);
      return true;
    }
  }
  const placed = new Placed();
  try {
    const report = await placed.run({ handleSignals: false });
    assert.equal(report.steps, 10);
    // One page more, made with its schedule: the component's, no cycle that only drives it.
    assert(seen.every((n) => n === before + 1), `${before}: ${seen}`);
    // Its transitions made by its own cycle, before its first step.
    assert.deepEqual(told, ['configure', 'activate']);
  } finally {
    placed.close();
  }
});

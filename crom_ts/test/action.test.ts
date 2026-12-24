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


// Actions from Node (D-120): a server pursues goals in its step; a client follows one in
// its step or asks and hears the news in the thread of Node.

import { rmSync } from 'node:fs';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { Component, CromError, Status, type Message } from '@crom/node';

const dir = `/dev/shm/crom-ts-act-${process.pid}`;
// Gone when the process ends: what closes after the tests does not make it again.
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '47';
process.env['CROM_AUTOSTART'] = '0';

const TYPE = 'example_interfaces/action/Fibonacci';

// A Fibonacci server, one number per cycle; orders above 45 are not taken.
function fibonacci(node: Component, name: string, whenBusy?: 'replace' | 'queue' | 'reject') {
  const server = node.serveAction(name, TYPE, { accept: (goal) => (goal['order'] as number) <= 45, ...(whenBusy ? { whenBusy } : {}) });
  let sequence: number[] = [];
  const log: string[] = [];
  const step = () => {
    const goal = server.goal();
    if (!goal) return;
    if (server.started) {
      sequence = [0, 1];
      log.push(`start ${goal['order']}`);
    }
    if (server.stopRequested()) {
      server.canceled({ sequence });
      log.push('canceled');
    } else if (sequence.length >= (goal['order'] as number) + 2) {
      server.succeed({ sequence });
      log.push('succeeded');
    } else {
      sequence.push((sequence.at(-1) as number) + (sequence.at(-2) as number));
      server.feedback({ sequence });
    }
  };
  return { server, step, log };
}

test('ask: news in order in the thread of Node, the result, and what news throws', async () => {
  const node = new Component('ts_fib_server');
  const asker = new Component('ts_fib_asker');
  const { step } = fibonacci(node, '/ts_fib');
  const client = asker.actionClient('/ts_fib', TYPE);
  let done = false;
  const serving = node.run({ hz: 200 }, (cycle) => {
    step();
    if (done) cycle.stop();
  });
  try {
    const heard: number[] = [];
    let ticks = 0;
    const timer = setInterval(() => ticks++, 2);
    const outcome = await client.ask({ order: 10 }, { news: (f: Message) => heard.push((f['sequence'] as number[]).length), timeout: 10 });
    clearInterval(timer);
    assert.equal(outcome.status, 'succeeded');
    assert.deepEqual(outcome.result['sequence'], [0, 1, 1, 2, 3, 5, 8, 13, 21, 34, 55, 89]);
    assert(heard.length > 0, 'no news');
    assert.deepEqual(heard, [...heard].sort((a, b) => a - b));
    assert(ticks > 0, 'the event loop stood still');
    // A goal the server does not take, and news that throws.
    // The text is the core's, from the thread that waited (D-120).
    await assert.rejects(
      client.ask({ order: 50 }, { timeout: 5 }),
      (e: unknown) => e instanceof CromError && e.status === Status.Unanswered && /the server rejected the goal/.test(e.message),
    );
    await assert.rejects(
      client.ask({ order: 5 }, { news: () => { throw new Error('on purpose'); } }),
      /on purpose/,
    );
    // Asks at once wait in line.
    const both = await Promise.all([client.ask({ order: 3 }), client.ask({ order: 4 })]);
    assert.deepEqual(both.map((o) => (o.result['sequence'] as number[]).length), [5, 6]);
  } finally {
    done = true;
    await serving;
    node.close();
    asker.close();
  }
});

test('a step sends, hears news, asks to stop, and sees it canceled', async () => {
  const node = new Component('ts_fib_server2');
  const asker = new Component('ts_fib_asker2');
  const { step, log } = fibonacci(node, '/ts_fib2');
  const client = asker.actionClient('/ts_fib2', TYPE);
  let outcome: { status: string; result: Message } | undefined;
  let sent = false;
  let news = 0;
  const serving = node.run({ hz: 100, maxCycles: 1000 }, (cycle) => {
    step();
    if (outcome) cycle.stop();
  });
  await asker.run({ hz: 100, maxCycles: 1000 }, (cycle) => {
    if (!sent) {
      if (client.ready()) {
        client.send({ order: 40 });
        sent = true;
      }
      return;
    }
    if (client.feedback() && ++news === 3) client.stop();
    const ended = client.result();
    if (ended) {
      outcome = ended;
      cycle.stop();
    }
  });
  await serving;
  assert.equal(outcome?.status, 'canceled');
  assert(news >= 3 && news < 40, `news ${news}`);
  assert(log.includes('canceled'), log.join(', '));
  assert.equal(client.busy(), false);
  node.close();
  asker.close();
});

test('bad uses are refused with the cause', async () => {
  const node = new Component('ts_fib_misuse');
  assert.throws(() => node.serveAction('/x', TYPE, { whenBusy: 'never' as 'queue' }), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  assert.throws(() => node.serveAction('/x', 'example_interfaces/action/Nope'), (e: unknown) => e instanceof CromError);
  const client = node.actionClient('/ts_nobody', TYPE);
  for (const timeout of [-2, Number.NaN]) {
    await assert.rejects(client.ask({ order: 1 }, { timeout }), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  }
  // @ts-expect-error a wrong goal: the types refuse it, and so does the codec at run time
  await assert.rejects(client.ask({ order: 'x' }), (e: unknown) => e instanceof CromError && e.status === Status.Message);
  const started = Date.now();
  const pending = client.ask({ order: 1 }, { timeout: 0.3 });
  assert.throws(() => client.send({ order: 1 }), (e: unknown) => e instanceof CromError && e.status === Status.WouldBlock);
  await assert.rejects(pending, (e: unknown) => e instanceof CromError && e.status === Status.Unanswered && /nobody serves/.test(e.message));
  assert(Date.now() - started < 3000);
  const server = node.serveAction('/ts_gone', TYPE);
  server.close();
  assert.throws(() => server.goal(), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  node.close();
  assert.throws(() => client.ready(), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
});

const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));
const statusIs = (s: Status) => (e: unknown) => e instanceof CromError && e.status === s;
const hex = (id: Uint8Array) => Array.from(id, (b) => b.toString(16).padStart(2, '0')).join('');

test('accept: the core offers goals until one is taken; what throws is refused, and said', async () => {
  const node = new Component('ts_accept_core');
  const judged: number[] = [];
  const server = node.serveAction('/ts_accept_core', TYPE, {
    whenBusy: 'queue',
    accept: (goal) => {
      const order = goal['order'] as number;
      judged.push(order);
      if (order === 7) throw new Error('seven');
      if (order === 8) throw 'eight';
      return order <= 45;
    },
  });
  const [thrower, second, refused, taken, later] = [0, 1, 2, 3, 4].map(() => node.actionClient('/ts_accept_core', TYPE));
  for (const [client, order] of [[thrower, 7], [second, 8], [refused, 50], [taken, 3], [later, 4]] as const) {
    client!.send({ order });
    await sleep(20);
  }
  // The first failure, the exception of accept, is thrown; the goal after them was taken.
  assert.throws(() => server.goal(), (e: unknown) => e instanceof Error && e.message === 'seven');
  assert.deepEqual(judged, [7, 8, 50, 3], 'it stops at the goal taken');
  assert.equal(server.goal()?.['order'], 3);
  // Each refused one hears it; the one taken and the one after are still on.
  for (const client of [thrower!, second!, refused!]) {
    let said: unknown = undefined;
    for (let deadline = Date.now() + 5000; said === undefined && Date.now() < deadline; ) {
      try {
        client.result();
        await sleep(10);
      } catch (e) {
        said = e;
      }
    }
    assert(statusIs(Status.Unanswered)(said), String(said));
  }
  server.succeed({ sequence: [0, 1, 1, 2, 3] });
  // The next goal is offered once the server is free, and taken without failures.
  assert.equal(server.goal()?.['order'], 4);
  assert.equal(server.started, true);
  assert.deepEqual(judged, [7, 8, 50, 3, 4]);
  node.close();
});

test('accept: without a filter the first goal is taken; a filter that refuses all takes none', async () => {
  const node = new Component('ts_accept_plain');
  const anyone = node.serveAction('/ts_accept_any', TYPE);
  const nobody = node.serveAction('/ts_accept_none', TYPE, { accept: () => false });
  const plain = node.actionClient('/ts_accept_any', TYPE);
  const turned = node.actionClient('/ts_accept_none', TYPE);
  plain.send({ order: 9 });
  turned.send({ order: 9 });
  let goal: Message | undefined;
  for (let deadline = Date.now() + 5000; !goal && Date.now() < deadline; await sleep(10)) goal = anyone.goal();
  assert.equal(goal?.['order'], 9);
  assert.equal(anyone.started, true);
  let refusal: unknown = undefined;
  for (let deadline = Date.now() + 5000; refusal === undefined && Date.now() < deadline; await sleep(10)) {
    assert.equal(nobody.goal(), undefined);
    try {
      turned.result();
    } catch (e) {
      refusal = e;
    }
  }
  assert(statusIs(Status.Unanswered)(refusal), String(refusal));
  node.close();
});

test('a server of several goals: take, accept or reject, news, stop and how each ended', async () => {
  const node = new Component('ts_goals');
  const asker = new Component('ts_goals_asker');
  const goals = node.serveActionGoals('/ts_goals', TYPE);
  const [a, b, c] = [0, 1, 2].map(() => asker.actionClient('/ts_goals', TYPE));
  const ids = new Map<number, Uint8Array>();
  a!.send({ order: 5 });
  b!.send({ order: 6 });
  c!.send({ order: -1 });
  for (let deadline = Date.now() + 5000; ids.size < 3 && Date.now() < deadline; await sleep(10)) {
    goals.poll();
    for (let asked = goals.takeGoal(); asked; asked = goals.takeGoal()) {
      const [id, goal] = asked;
      assert.equal(id.length, 16);
      ids.set(goal['order'] as number, id);
      if ((goal['order'] as number) >= 0) goals.accept(id);
      else goals.reject(id);
    }
  }
  assert.equal(ids.size, 3);
  assert.deepEqual(
    goals.pursued().map(hex).sort(),
    [ids.get(5)!, ids.get(6)!].map(hex).sort(),
  );
  assert(['accepted', 'executing'].includes(goals.status(ids.get(5)!)), goals.status(ids.get(5)!));
  assert.equal(goals.status(new Uint8Array(16)), 'unknown');
  // News reaches its client, which waits for it away from the thread of Node.
  goals.feedback(ids.get(5)!, { sequence: [0, 1] });
  assert.equal(await a!.wait(5), true);
  let news: Message | undefined;
  for (let deadline = Date.now() + 5000; !news && Date.now() < deadline; await a!.wait(0.05)) news = a!.feedback();
  assert.deepEqual(news?.['sequence'], [0, 1]);
  // The rejected one is told.
  let refusal: unknown = undefined;
  for (let deadline = Date.now() + 5000; refusal === undefined && Date.now() < deadline; await c!.wait(0.05)) {
    try {
      c!.result();
    } catch (e) {
      refusal = e;
    }
  }
  assert(statusIs(Status.Unanswered)(refusal), String(refusal));
  // One asked to stop is told once, and keeps being pursued until it is said how it ended.
  b!.stop();
  let stopped: Uint8Array | undefined;
  for (let deadline = Date.now() + 5000; !stopped && Date.now() < deadline; await sleep(10)) stopped = goals.takeCancel();
  assert.deepEqual(stopped, ids.get(6));
  assert.equal(goals.takeCancel(), undefined);
  assert.equal(goals.status(ids.get(6)!), 'canceling');
  goals.canceled(ids.get(6)!, { sequence: [0] });
  goals.succeed(ids.get(5)!, { sequence: [0, 1, 1, 2, 3, 5, 8] });
  // The server answers who asks for a result when it looks at what arrived.
  const ended = async (client: typeof a) => {
    for (let deadline = Date.now() + 5000; Date.now() < deadline; await client!.wait(0.05)) {
      goals.poll();
      const r = client!.result();
      if (r) return r;
    }
    return undefined;
  };
  assert.equal((await ended(a))?.status, 'succeeded');
  assert.equal((await ended(b))?.status, 'canceled');
  assert.deepEqual(goals.pursued(), []);
  // What makes no sense is refused; a goals server is a port of an activity on requests.
  for (const id of [new Uint8Array(15), 'id', undefined]) assert.throws(() => goals.accept(id as never), statusIs(Status.Argument));
  assert.throws(() => goals.succeed(ids.get(5)!, { sequence: [] }), (e: unknown) => e instanceof CromError);
  node.activity('serve', { onRequest: [goals] }, () => undefined).close();
  goals.close();
  assert.throws(() => goals.takeGoal(), statusIs(Status.Closed));
  goals.close();
  node.close();
  asker.close();
});

test('an action client waits: 0 does not wait, Infinity has no limit, bad times are refused', async () => {
  const node = new Component('ts_action_wait');
  const server = node.serveAction('/ts_action_wait', TYPE);
  const client = node.actionClient('/ts_action_wait', TYPE);
  assert.equal(await client.wait(0), false);
  for (const t of [-1, Number.NaN]) assert.throws(() => client.wait(t), statusIs(Status.Argument));
  client.send({ order: 2 });
  const waiting = client.wait(Number.POSITIVE_INFINITY);
  assert.throws(() => client.busy(), statusIs(Status.WouldBlock));
  let goal: Message | undefined;
  for (let deadline = Date.now() + 5000; !goal && Date.now() < deadline; await sleep(10)) goal = server.goal();
  assert.equal(goal?.['order'], 2);
  server.feedback({ sequence: [0] });
  assert.equal(await waiting, true);
  assert.deepEqual(client.feedback()?.['sequence'], [0]);
  // An ask of the same client made while it waits goes in line after it.
  const short = client.wait(0.1);
  const asked = client.ask({ order: 1 }, { timeout: 0 });
  assert.equal(typeof (await short), 'boolean');
  await assert.rejects(asked, statusIs(Status.Unanswered));
  client.close();
  assert.throws(() => client.wait(1), statusIs(Status.Closed));
  node.close();
});

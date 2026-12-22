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
  for (const timeout of [0, -2, Number.NaN]) {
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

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


// Services from Node (D-120): a server answers in its step, a client asks away from it.

import { rmSync } from 'node:fs';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { Component, CromError, Status, actionTimeout, serviceTimeout } from '@crom/node';

const dir = `/dev/shm/crom-ts-svc-${process.pid}`;
// Gone when the process ends: what closes after the tests does not make it again.
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '45';
process.env['CROM_AUTOSTART'] = '0';

const TYPE = 'example_interfaces/srv/AddTwoInts';

test('a client asks while the server answers in its step, and asks wait in line', async () => {
  const adder = new Component('ts_adder');
  const asker = new Component('ts_asker');
  const server = adder.serve('/ts_add', TYPE);
  const client = asker.client('/ts_add', TYPE);
  let served = 0;
  const running = adder.run({ hz: 200 }, (cycle) => {
    for (let r = server.take(); r; r = server.take()) {
      const a = r.request['a'] as bigint;
      const b = r.request['b'] as bigint;
      server.reply(r, { sum: a + b });
      served++;
    }
    if (served >= 4) cycle.stop();
  });
  // Three asks at once: one handle, so they go one after the other.
  const sums = await Promise.all([1n, 2n, 3n].map((n) => client.ask({ a: n, b: 10n })));
  assert.deepEqual(sums.map((m) => m['sum']), [11n, 12n, 13n]);
  // Edge values: the largest int64 and a negative one.
  const big = await client.ask({ a: 9223372036854775806n, b: 1n });
  assert.equal(big['sum'], 9223372036854775807n);
  await running;
  assert.equal(served, 4);
  client.close();
  server.close();
  adder.close();
  asker.close();
});

test('no server: ask ends unanswered in time, and the event loop goes on meanwhile', async () => {
  const node = new Component('ts_lonely');
  const client = node.client('/ts_nobody', TYPE);
  assert.equal(client.ready(), false);
  let ticks = 0;
  const timer = setInterval(() => ticks++, 5);
  const started = Date.now();
  await assert.rejects(
    client.ask({ a: 1n, b: 2n }, 0.3),
    (e: unknown) => e instanceof CromError && e.status === Status.Unanswered && /ts_nobody/.test(e.message),
  );
  clearInterval(timer);
  const took = Date.now() - started;
  assert(took >= 250 && took < 3000, `took ${took} ms`);
  // The event loop went on meanwhile; how often is the machine's (D-173).
  assert(ticks > 0, 'the event loop stood still');
  client.close();
  node.close();
});

test('bad uses are refused with the cause', async () => {
  const node = new Component('ts_misuse');
  const client = node.client('/ts_misuse', TYPE);
  // A wait is 0 (do not wait) to Infinity (no limit), as in the core: the rest is refused.
  for (const t of [-1, Number.NaN, '1' as unknown as number]) {
    await assert.rejects(client.ask({ a: 1n, b: 1n }, t), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  }
  await assert.rejects(client.ask({ a: 1n, b: 1n }, 0), (e: unknown) => e instanceof CromError && e.status === Status.Unanswered);
  // @ts-expect-error no such field: the types refuse it, and so does the codec at run time
  await assert.rejects(client.ask({ nope: 1 }), (e: unknown) => e instanceof CromError && e.status === Status.Message);
  // While an ask is in flight, the other calls on the handle are refused.
  const pending = client.ask({ a: 1n, b: 1n }, 0.2).catch(() => undefined);
  assert.throws(() => client.ready(), (e: unknown) => e instanceof CromError && e.status === Status.WouldBlock);
  assert.throws(() => client.call({ a: 1n, b: 1n }), (e: unknown) => e instanceof CromError && e.status === Status.WouldBlock);
  // Closed while asking: the handle goes once the ask ends; nothing more is accepted.
  client.close();
  await assert.rejects(client.ask({ a: 1n, b: 1n }), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  await pending;
  assert.throws(() => client.answer(), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  const server = node.serve('/ts_misuse', TYPE);
  server.close();
  assert.throws(() => server.take(), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  assert.throws(() => node.serve('/ts_x', 'example_interfaces/srv/Nope'), (e: unknown) => e instanceof CromError);
  assert.throws(() => node.serve('bad\0name', TYPE), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  node.close();
});

test('a step asks with call and looks at answer in later cycles', async () => {
  const adder = new Component('ts_adder2');
  const asker = new Component('ts_asker2');
  const server = adder.serve('/ts_add2', TYPE);
  const client = asker.client('/ts_add2', TYPE);
  let got: bigint | undefined;
  let calledAt = -1;
  const serving = adder.run({ hz: 200, maxCycles: 400 }, (cycle) => {
    for (let r = server.take(); r; r = server.take()) server.reply(r, { sum: (r.request['a'] as bigint) * 2n });
    if (got !== undefined) cycle.stop();
  });
  await asker.run({ hz: 200, maxCycles: 400 }, (cycle) => {
    if (calledAt < 0 && client.ready()) {
      client.call({ a: 21n, b: 0n });
      calledAt = cycle.number;
    } else if (calledAt >= 0) {
      const m = client.answer();
      if (m) {
        got = m['sum'] as bigint;
        cycle.stop();
      }
    }
  });
  await serving;
  assert.equal(got, 42n);
  client.close();
  server.close();
  adder.close();
  asker.close();
});

test('a server waits for requests without a rate of its own, and is not used meanwhile', async () => {
  const node = new Component('ts_waiter');
  const server = node.serve('/ts_waited', TYPE);
  const client = node.client('/ts_waited', TYPE);
  // Nothing asked: it waits its time, without holding up the event loop.
  let ticks = 0;
  const timer = setInterval(() => ticks++, 5);
  const started = Date.now();
  assert.equal(await server.wait(0.2), false);
  clearInterval(timer);
  assert(Date.now() - started >= 190, `took ${Date.now() - started} ms`);
  assert(ticks > 0, 'the event loop stood still');
  assert.equal(await server.wait(0), false);
  for (const t of [-1, Number.NaN]) {
    assert.throws(() => server.wait(t), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  }
  // While it waits the handle is the wait's: other calls are refused, and so is closing it.
  const waiting = server.wait(5);
  assert.throws(() => server.take(), (e: unknown) => e instanceof CromError && e.status === Status.WouldBlock);
  assert.throws(() => server.serve(() => ({ sum: 0n })), (e: unknown) => e instanceof CromError && e.status === Status.WouldBlock);
  assert.throws(() => server.close(), (e: unknown) => e instanceof CromError && e.status === Status.WouldBlock);
  // A request ends the wait; serve answers it, and the first error of an answer is thrown.
  client.call({ a: 2n, b: 3n });
  assert.equal(await waiting, true);
  assert.equal(await server.wait(0), true, 'pending until served');
  assert.equal(server.serve((r) => ({ sum: (r['a'] as bigint) + (r['b'] as bigint) })), 1);
  assert.equal(await server.wait(0.01), false);
  client.call({ a: 1n, b: 1n });
  client.call({ a: 2n, b: 2n });
  assert.equal(await server.wait(5), true);
  let answered = 0;
  assert.throws(
    () =>
      server.serve((r) => {
        if (r['a'] === 1n) throw new Error('unlucky');
        answered++;
        return { sum: 4n };
      }),
    (e: unknown) => e instanceof Error && /unlucky/.test(e.message),
  );
  assert.equal(answered, 1, 'the other request was still answered');
  assert.throws(() => server.serve(42 as never), (e: unknown) => e instanceof CromError && e.status === Status.Argument);
  client.close();
  server.close();
  assert.throws(() => server.wait(1), (e: unknown) => e instanceof CromError && e.status === Status.Closed);
  node.close();
});

test('a call without a time waits the one of every language', async () => {
  assert.equal(serviceTimeout(), 5);
  assert.equal(actionTimeout(), 60);
  const node = new Component('ts_default_time');
  const client = node.client('/ts_nobody_default', TYPE);
  const started = Date.now();
  await assert.rejects(client.ask({ a: 1n, b: 1n }), (e: unknown) => e instanceof CromError && e.status === Status.Unanswered);
  const took = Date.now() - started;
  assert(took >= 4900 && took < 10000, `took ${took} ms`);
  client.close();
  node.close();
});

const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));
const statusIs = (s: Status) => (e: unknown) => e instanceof CromError && e.status === s;

test('serve: an unreadable request is not answered, the others are, and the core says why', async () => {
  const node = new Component('ts_serve_core');
  const server = node.serve('/ts_serve_core', TYPE);
  const good = node.client('/ts_serve_core', TYPE);
  const bad = node.client('/ts_serve_core', TYPE);
  // A request that is a CDR header and nothing more: AddTwoInts cannot be read from it.
  (bad as unknown as { request: { encode(): Uint8Array } }).request = { encode: () => new Uint8Array([0, 1, 0, 0]) };
  bad.call({ a: 0n, b: 0n });
  const seq = good.call({ a: 20n, b: 22n });
  assert.equal(await server.wait(5), true);
  await sleep(50);
  // The loop goes on past the unreadable one; the failure is said at the end.
  assert.throws(() => server.serve((r) => ({ sum: (r['a'] as bigint) + (r['b'] as bigint) })), statusIs(Status.Message));
  assert.equal(await good.wait(5), true);
  const taken = good.take();
  assert.deepEqual(taken, [seq, { sum: 42n }]);
  await bad.wait(0.1);
  assert.equal(bad.take(), undefined, 'the unreadable request got no answer');
  assert.equal(bad.answer(), undefined);
  // Nothing left: nothing served, no failure.
  assert.equal(server.serve(() => ({ sum: 0n })), 0);
  good.close();
  bad.close();
  server.close();
  node.close();
});

test('serve: the first exception of the answer is thrown, a bad response is not sent, the server is not reentered', async () => {
  const node = new Component('ts_serve_throw');
  const server = node.serve('/ts_serve_throw', TYPE);
  const client = node.client('/ts_serve_throw', TYPE);
  const seqs = [1n, 2n, 3n, 4n].map((a) => client.call({ a, b: 0n }));
  assert.equal(seqs.length, new Set(seqs).size, 'each request has its own number');
  assert.equal(await server.wait(5), true);
  await sleep(50);
  const seen: bigint[] = [];
  assert.throws(
    () =>
      server.serve((r) => {
        const a = r['a'] as bigint;
        seen.push(a);
        if (a === 1n) throw 'first';
        if (a === 2n) throw new Error('second');
        // A response that cannot be encoded: a failure of the answer too.
        if (a === 3n) return { sum: 'x' } as never;
        return { sum: a };
      }),
    (e: unknown) => e === 'first',
  );
  assert.deepEqual(seen, [1n, 2n, 3n, 4n], 'every request was looked at');
  assert.equal(await client.wait(5), true);
  assert.deepEqual(client.take(), [seqs[3], { sum: 4n }]);
  assert.equal(client.take(), undefined);
  // The answer uses its own server: refused, and that refusal is what serve throws.
  client.call({ a: 5n, b: 0n });
  assert.equal(await server.wait(5), true);
  assert.throws(() => server.serve(() => (server.take(), { sum: 0n })), statusIs(Status.WouldBlock));
  client.close();
  server.close();
  node.close();
});

test('a client takes answers by number and waits for them: 0 does not wait, Infinity has no limit', async () => {
  const node = new Component('ts_take_wait');
  const server = node.serve('/ts_take_wait', TYPE);
  const client = node.client('/ts_take_wait', TYPE);
  assert.equal(await client.wait(0), false);
  for (const t of [-1, Number.NaN, '1' as unknown as number]) assert.throws(() => client.wait(t), statusIs(Status.Argument));
  const seqs = [10n, 20n, 30n].map((a) => client.call({ a, b: 1n }));
  assert(seqs[0]! < seqs[1]! && seqs[1]! < seqs[2]!, `numbers ${seqs.join(', ')}`);
  // No limit: it resolves when the answers come, the event loop going on meanwhile.
  const waiting = client.wait(Number.POSITIVE_INFINITY);
  assert.throws(() => client.take(), statusIs(Status.WouldBlock));
  assert.throws(() => client.call({ a: 1n, b: 1n }), statusIs(Status.WouldBlock));
  await sleep(20);
  assert.equal(server.serve((r) => ({ sum: (r['a'] as bigint) + (r['b'] as bigint) })), 3);
  assert.equal(await waiting, true);
  const got: [bigint, bigint][] = [];
  for (let deadline = Date.now() + 5000; got.length < 3 && Date.now() < deadline; ) {
    const answer = client.take();
    if (answer) got.push([answer[0], answer[1]['sum'] as bigint]);
    else await client.wait(0.05);
  }
  assert.deepEqual(got.sort((x, y) => Number(x[0] - y[0])), seqs.map((s, i) => [s, [11n, 21n, 31n][i]]));
  assert.equal(client.take(), undefined);
  // An ask made while it waits goes in line, after it.
  const short = client.wait(0.2);
  const asked = client.ask({ a: 7n, b: 7n }, 5);
  const serving = setInterval(() => server.serve((r) => ({ sum: (r['a'] as bigint) + (r['b'] as bigint) })), 5);
  assert.equal(await short, false);
  assert.equal((await asked)['sum'], 14n);
  clearInterval(serving);
  // Free again once the ask settled. Closed while it waits: the handle goes once the wait ends.
  assert.equal(client.ready(), true);
  const last = client.wait(0.05);
  client.close();
  assert.equal(await last, false);
  assert.throws(() => client.wait(1), statusIs(Status.Closed));
  assert.throws(() => client.take(), statusIs(Status.Closed));
  server.close();
  node.close();
});

test('a client that calls faster than its server takes is told which requests were lost (D-171)', () => {
  const node = new Component('ts_greedy');
  const server = node.serve('/ts_greedy', TYPE);
  const client = node.client('/ts_greedy', TYPE, { history: 4 });
  const add = (r: Record<string, unknown>) => ({ sum: (r['a'] as bigint) + (r['b'] as bigint) });
  assert.equal(server.serve(add), 0);
  assert(client.ready());
  for (let n = 1n; n <= 40n; n++) client.call({ a: n, b: 0n });
  const served = server.serve(add);
  const lost = server.lost();
  assert(lost > 0, 'its history keeps the newest ones');
  assert.equal(served + lost, 40);
  assert.throws(() => client.take(), (e: unknown) => e instanceof CromError && e.status === Status.Lost && /lost by the server/.test(e.message));
  const kept: bigint[] = [];
  for (let a = client.take(); a; a = client.take()) {
    assert.equal(a[1]['sum'], a[0]);
    kept.push(a[0]);
  }
  assert.equal(kept.length, served);
  assert.equal(kept[0], BigInt(lost + 1));
  assert.equal(client.lost(), lost);
  client.close();
  server.close();
  node.close();
});

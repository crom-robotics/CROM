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

import { after, test } from 'node:test';
import assert = require('node:assert/strict');
import { accept, Sample, Watcher } from '../server/src/watch';
import { FakeSource, GRAPH, USAGE, later, PS, scratch, sleep, TOP, until } from './helpers';

const s = scratch('watch');
after(s.done);

const of = (got: Sample[], command: string) => got.filter((x) => x.command === command);

test('accept: version 1 with its lists, and why anything else is not', () => {
  assert.equal(accept('ps', PS).error, null);
  assert.equal(accept('top', TOP).error, null);
  assert.equal(accept('graph', GRAPH).error, null);
  assert.equal(accept('ps', null).error, 'crom ps gave something that is not an answer');
  assert.equal(accept('ps', 'text').error, 'crom ps gave something that is not an answer');
  assert.equal(accept('ps', { nodes: [] }).error, 'crom ps gave something that is not an answer');
  assert.equal(accept('top', { version: 2 }).error, 'crom top answers in version 2; this console reads version 1');
  assert.equal(accept('ps', { version: 1, nodes: [] }).error, "crom ps gave an answer without 'silent'");
  assert.equal(accept('top', { version: 1, topics: {}, machines: [], silent: [] }).error, "crom top gave an answer without 'topics'");
  assert.equal(
    accept('graph', { version: 1, daemon: true, connections: [] }).error,
    "crom graph gave an answer without 'boxes': this crom is older than the map (D-149)",
  );
  assert.equal(accept('graph', { version: 1 }).error, "crom graph gave an answer without 'connections'");
  assert.equal(accept('top', PS).answer, null);
});

test('ps, top and the map: each every period, one look at a time, top and the map a period after their first picture', async () => {
  const f = new FakeSource();
  f.ps = async () => {
    await sleep(30);
    return PS;
  };
  const graphs: boolean[] = [];
  f.graph = async (all) => {
    graphs.push(all);
    return GRAPH;
  };
  const got: Sample[] = [];
  const w = new Watcher(f.asSource(), (x) => got.push(x), { periodMs: 10 });
  w.start();
  w.start();
  // At least three looks of each: however loaded the machine is.
  await until('three looks of each', () => ['ps', 'top', 'graph'].every((c) => of(got, c).length >= 3), 10000);
  w.stop();
  assert(of(got, 'ps').length >= 3, `${of(got, 'ps').length} looks of ps`);
  assert.equal(f.psMostBusy, 1, 'never two at a time');
  assert(of(got, 'top').length >= 3 && of(got, 'graph').length >= 3);
  assert(got.every((x) => x.version === 1 && x.error === null && x.answer !== null && x.taken_ms > 0));
  assert(graphs.every((all) => all === false), 'the map without the tools topics');
  assert.equal(f.watches, 2, 'one watch for top, one for the map, made once');
  await sleep(5);
  assert.equal(f.closed, 2, 'closed when it stops');
  const n = got.length;
  await sleep(60);
  assert.equal(got.length, n, 'nothing more once stopped');
  assert.equal(w.watching, false);
  assert.equal(w.last('ps')?.error, null, 'the last looks are kept');
});

test('a failed look is a sample with its reason, and the next one is still taken', async () => {
  const f = new FakeSource();
  let n = 0;
  f.ps = async () => {
    n++;
    if (n === 1) throw new Error('the daemon did not answer');
    if (n === 2) return { version: 3 };
    return PS;
  };
  f.look = async () => {
    throw 'not an Error';
  };
  const got: Sample[] = [];
  const w = new Watcher(f.asSource(), (x) => got.push(x), { periodMs: 5 });
  w.start();
  await sleep(60);
  w.stop();
  const ps = of(got, 'ps');
  assert.equal(ps[0]?.error, 'the daemon did not answer');
  assert.match(ps[1]?.error as string, /version 3/);
  assert.equal(ps[2]?.error, null);
  assert.equal(of(got, 'top')[0]?.error, 'not an Error');
});

test('a watch that cannot be made is said, and made again a period later', async () => {
  const f = new FakeSource();
  f.watchFails = 'cannot read the domain';
  const got: Sample[] = [];
  const w = new Watcher(f.asSource(), (x) => got.push(x), { periodMs: 10 });
  w.start();
  await sleep(25);
  assert(of(got, 'top').some((x) => x.error === 'cannot read the domain'));
  f.watchFails = null;
  await sleep(60);
  w.stop();
  assert(of(got, 'top').some((x) => x.error === null), 'made at last');
  assert.equal(f.watches, 2);
});

test('stopped while a look or a watch is in flight: what it answers is dropped, a watch made late is closed', async () => {
  const f = new FakeSource();
  const pending = later<unknown>();
  f.ps = () => pending.promise;
  const got: Sample[] = [];
  const w = new Watcher(f.asSource(), (x) => got.push(x), { periodMs: 5 });
  w.start();
  w.stop();
  pending.resolve(PS);
  await sleep(40);
  assert.deepEqual(got, []);
  assert.equal(f.closed, f.watches, 'the watches made after stopping were closed');
  // Started again: looks again, with watches of its own.
  f.ps = async () => PS;
  w.start();
  await sleep(30);
  w.stop();
  assert(got.length > 0);
});

test('the map with every topic: looked at only while asked for, with a watch of its own', async () => {
  const f = new FakeSource();
  const asked: boolean[] = [];
  f.graph = async (all) => {
    asked.push(all);
    return GRAPH;
  };
  const got: Sample[] = [];
  const w = new Watcher(f.asSource(), (x) => got.push(x), { periodMs: 10 });
  w.setAll(true);
  w.start();
  await sleep(60);
  assert(of(got, 'graph-all').length >= 2 && asked.includes(true));
  assert.equal(f.watches, 3, 'top, the map, and the map with every topic');
  w.setAll(true);
  w.setAll(false);
  await sleep(5);
  const n = of(got, 'graph-all').length;
  await sleep(40);
  assert.equal(of(got, 'graph-all').length, n, 'no more once nobody asks');
  assert.equal(f.closed, 1, 'its watch closed');
  // Asked again while looking: started at once; a failing look says why.
  f.graph = async (all) => {
    if (all) throw new Error('lost');
    return GRAPH;
  };
  w.setAll(true);
  await sleep(40);
  assert.equal(w.last('graph-all')?.error, 'lost');
  w.stop();
  await sleep(5);
  assert.equal(f.closed, f.watches, 'every watch closed');
  // Asked while not looking: it waits for the start.
  w.setAll(false);
  w.setAll(true);
  const watches = f.watches;
  await sleep(30);
  assert.equal(f.watches, watches, 'nothing made while not looking');
  f.watchFails = 'no domain';
  w.start();
  await sleep(30);
  w.stop();
  assert.equal(w.last('graph-all')?.error, 'no domain');
});

test('what the system costs: read only while a page shows it, the first look at once', async () => {
  const f = new FakeSource();
  let asked = 0;
  f.usage = async () => {
    asked++;
    return USAGE;
  };
  const got: Sample[] = [];
  const w = new Watcher(f.asSource(), (x) => got.push(x), { periodMs: 10 });
  w.start();
  await sleep(30);
  assert.equal(asked, 0, 'nothing read while no page shows it');
  w.setUsage(true);
  await sleep(5);
  assert(asked >= 1, 'the first look at once: the rates need one before them');
  await sleep(40);
  assert(of(got, 'usage').length >= 3);
  w.setUsage(false);
  await sleep(5);
  const n = asked;
  await sleep(40);
  assert.equal(asked, n, 'no more once nobody shows it');
  // A failing look says why; an answer of another shape is refused.
  f.usage = async () => {
    throw new Error('no daemon');
  };
  w.setUsage(true);
  await sleep(20);
  assert.equal(w.last('usage')?.error, 'no daemon');
  f.usage = async () => ({ version: 1, machines: 'many', silent: [] });
  await sleep(30);
  assert.match(w.last('usage')?.error ?? '', /without 'machines'/);
  w.stop();
  await sleep(5);
  assert.equal(f.closed, f.watches, 'every watch closed');
});

test('a watch of the map with every topic made after it was no longer wanted is closed', async () => {
  const f = new FakeSource();
  const source = f.asSource();
  const waiting: (() => void)[] = [];
  // Every watch held until the test lets it go.
  const slow = {
    ...source,
    watch: async () => {
      const w = await source.watch();
      await new Promise<void>((r) => waiting.push(r));
      return w;
    },
  };
  const w = new Watcher(slow, () => undefined, { periodMs: 10 });
  w.start();
  w.setAll(true);
  w.setAll(false);
  while (waiting.length < 3) await sleep(1);
  for (const r of waiting) r();
  await sleep(20);
  assert.equal(f.closed, 1, 'the one of every topic, made when no longer wanted, closed at once');
  w.stop();
  await sleep(10);
  assert.equal(f.closed, f.watches);
});

test('every look with a watch retries one way: a failed first watch of usage or of every topic is made again', async () => {
  const f = new FakeSource();
  const source = f.asSource();
  // The audit's probe: the first three watches fail (top, the map, and usage), then they work.
  let calls = 0;
  const flaky = {
    ...source,
    watch: async () => {
      calls++;
      if (calls <= 3) throw new Error('first open fails');
      return source.watch();
    },
  };
  const got: Sample[] = [];
  const w = new Watcher(flaky, (x) => got.push(x), { periodMs: 10 });
  w.setUsage(true);
  w.setAll(true);
  w.start();
  await until('an answer of each', () => ['top', 'graph', 'graph-all', 'usage'].every((c) => of(got, c).some((x) => x.error === null)), 10000);
  w.stop();
  const failed = ['top', 'graph', 'graph-all', 'usage'].filter((c) => of(got, c).some((x) => x.error === 'first open fails'));
  assert.equal(failed.length, 3, 'three said why they could not look');
  assert.equal(of(got, 'usage')[0]?.error, 'first open fails', 'usage failed first, then looked');
  await sleep(5);
  assert.equal(f.closed, f.watches, 'every watch closed');
});

test('a retry not yet fired is cancelled by no longer asking, or by asking anew', async () => {
  const f = new FakeSource();
  f.watchFails = 'no domain';
  const got: Sample[] = [];
  const w = new Watcher(f.asSource(), (x) => got.push(x), { periodMs: 200 });
  w.setUsage(true);
  w.start();
  await until('usage says why', () => of(got, 'usage').length === 1);
  // No longer asked for before its retry fires: it never fires.
  w.setUsage(false);
  await sleep(300);
  assert.equal(of(got, 'usage').length, 1, 'no retry of a look no longer asked for');
  assert(of(got, 'top').length >= 2, 'top, still asked for, tried again');
  // Asked anew while a retry waits: the old retry is void, the new demand tries at once.
  w.setUsage(true);
  await until('the new demand says why', () => of(got, 'usage').length === 2);
  await sleep(100);
  w.setUsage(false);
  w.setUsage(true);
  await until('the newest demand says why', () => of(got, 'usage').length === 3);
  // The second demand's retry was due now; the newest one's is not yet.
  await sleep(150);
  assert.equal(of(got, 'usage').length, 3, 'a retry of an older demand never fires');
  f.watchFails = null;
  await until('usage made', () => w.last('usage')?.error === null, 5000);
  w.stop();
  await sleep(5);
  assert.equal(f.closed, f.watches, 'every watch closed');
  // Stopped while retrying: nothing more is tried.
  f.watchFails = 'gone';
  w.start();
  await sleep(5);
  w.stop();
  const n = f.attempts;
  await sleep(300);
  assert.equal(f.attempts, n, 'nothing tried once stopped');
});

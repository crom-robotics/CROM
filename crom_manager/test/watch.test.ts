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

import * as fs from 'node:fs';
import * as path from 'node:path';
import { after, test } from 'node:test';
import assert = require('node:assert/strict');
import { cromRunner, MOST_BYTES, parse, Runner, Sample, Watcher } from '../server/src/watch';
import { FakeRunner, GRAPH, PS, scratch, sleep, TOP } from './helpers';

const s = scratch('watch');
after(s.done);

test('parse: version 1 with its lists, and why anything else is not', () => {
  assert.deepEqual(parse('ps', PS).error, null);
  assert.deepEqual(parse('top', TOP).error, null);
  assert.equal(parse('ps', 'nope').error, 'crom ps did not answer JSON');
  assert.equal(parse('ps', 'null').error, 'crom ps gave something that is not an answer');
  assert.equal(parse('ps', '[1]').error, 'crom ps gave something that is not an answer');
  assert.equal(parse('ps', '{"nodes":[]}').error, 'crom ps gave something that is not an answer');
  assert.equal(parse('top', '{"version":2}').error, 'crom top answers in version 2; this console reads version 1');
  assert.equal(parse('ps', '{"version":1,"nodes":[]}').error, "crom ps gave an answer without 'silent'");
  assert.equal(parse('top', '{"version":1,"topics":{},"machines":[],"silent":[]}').error, "crom top gave an answer without 'topics'");
  assert.equal(parse('top', PS).answer, null);
  assert.equal(parse('graph', GRAPH).error, null);
  assert.equal(
    parse('graph', '{"version":1,"daemon":true,"connections":[]}').error,
    "crom graph gave an answer without 'boxes': this crom is older than the map (D-149)",
  );
  assert.equal(parse('graph', '{"version":1}').error, "crom graph gave an answer without 'connections'");
});

test('ps: at once, then every period, never two at a time', async () => {
  const r = new FakeRunner();
  r.ps = async () => {
    await sleep(30);
    return PS;
  };
  const got: Sample[] = [];
  const w = new Watcher(r, (x) => got.push(x), { periodMs: 5 });
  w.start();
  await sleep(150);
  w.stop();
  const ps = got.filter((x) => x.command === 'ps');
  assert.ok(ps.length >= 3, `${ps.length} looks`);
  assert.equal(r.psMostBusy, 1);
  assert.ok(ps.every((x) => x.version === 1 && x.error === null && x.answer !== null && x.taken_ms > 0));
});

test('ps: a failed look is a sample with its reason, and the next one is still taken', async () => {
  const r = new FakeRunner();
  let n = 0;
  r.ps = async () => {
    if (n++ === 0) throw new Error('crom was not found');
    return n === 2 ? 'garbage' : PS;
  };
  const got: Sample[] = [];
  const w = new Watcher(r, (x) => got.push(x), { periodMs: 5 });
  w.start();
  await sleep(60);
  w.stop();
  const ps = got.filter((x) => x.command === 'ps');
  assert.equal(ps[0]?.error, 'crom was not found');
  assert.equal(ps[1]?.error, 'crom ps did not answer JSON');
  assert.equal(ps[2]?.error, null);
  assert.equal(w.last('ps')?.error, null, 'the last look is kept after stopping');
});

test('top and graph: one stream each with the period; each line a sample, a bad one its reason', () => {
  const r = new FakeRunner();
  const got: Sample[] = [];
  const w = new Watcher(r, (x) => got.push(x), { periodMs: 500 });
  w.start();
  w.start();
  assert.equal(r.streams.length, 2, 'started once');
  assert.deepEqual(r.top.args, ['top', '--json', '--period', '0.5']);
  assert.deepEqual(r.graph.args, ['graph', '--json', '--period', '0.5']);
  r.top.line(TOP);
  r.top.line('{"version":3}');
  r.graph.line(GRAPH);
  const top = got.filter((x) => x.command === 'top');
  assert.equal(top[0]?.error, null);
  assert.match(top[1]?.error as string, /version 3/);
  assert.equal(w.last('graph')?.error, null);
  assert.equal(w.watching, true);
  w.stop();
  assert.equal(r.top.stopped, true);
  assert.equal(r.graph.stopped, true);
  assert.equal(w.watching, false);
});

test('each stream is started again on its own: an end of top leaves graph running', async () => {
  const r = new FakeRunner();
  const w = new Watcher(r, () => undefined, { periodMs: 10 });
  w.start();
  const graph = r.graph;
  r.top.ended('gone');
  while (r.streams.length === 2) await sleep(2);
  assert.equal(r.of('top') !== r.streams[0], true, 'top started again');
  assert.equal(r.graph, graph, 'graph untouched');
  assert.equal(graph.stopped, false);
  w.stop();
});

test('top: started again when it ends, waiting longer each time up to the most; a good line resets it', async () => {
  const r = new FakeRunner();
  const got: Sample[] = [];
  const w = new Watcher(r, (x) => got.push(x), { periodMs: 20, mostBackoffMs: 50 });
  w.start();
  const waits: number[] = [];
  for (let i = 0; i < 4; i++) {
    const before = r.streams.length;
    const ended = Date.now();
    r.top.ended(`gone ${i}`);
    while (r.streams.length === before) await sleep(2);
    waits.push(Date.now() - ended);
  }
  // 20, 40, 50, 50 ms
  assert.ok(waits[0]! >= 18 && waits[0]! < 38, `${waits}`);
  assert.ok(waits[1]! >= 38 && waits[1]! < 48, `${waits}`);
  assert.ok(waits[2]! >= 48 && waits[3]! >= 48 && waits[3]! < 75, `${waits}`);
  assert.equal(got.filter((x) => x.command === 'top' && x.error === 'gone 0').length, 1);
  r.top.line(TOP);
  const before = r.streams.length;
  const t = Date.now();
  r.top.ended('again');
  while (r.streams.length === before) await sleep(2);
  assert.ok(Date.now() - t < 38, 'back to the first wait');
  w.stop();
});

test('stop: nothing more is said, nothing started again, a look in flight is dropped', async () => {
  const r = new FakeRunner();
  let release: () => void = () => undefined;
  r.ps = () => new Promise((res) => (release = () => res(PS)));
  const got: Sample[] = [];
  const w = new Watcher(r, (x) => got.push(x), { periodMs: 10 });
  w.start();
  r.top.ended('gone');
  w.stop();
  release();
  await sleep(40);
  assert.deepEqual(got.map((x) => x.error), ['gone']);
  assert.equal(r.streams.length, 2, 'not started again after stop');
  r.top.ended('late');
  assert.equal(got.length, 1, 'an end after stop is not a sample');
  assert.equal(w.last('ps'), null);
});

// A `crom` of the test's own, as CROM_CLI names it.
function fakeCrom(script: string): Runner {
  const file = path.join(s.dir, `crom-${Math.random().toString(16).slice(2)}`);
  fs.writeFileSync(file, `#!/bin/sh\n${script}\n`, { mode: 0o755 });
  return cromRunner({ ...process.env, CROM_CLI: file });
}

test('the real runner: what crom prints, or why it did not', async () => {
  assert.equal(await fakeCrom(`[ "$1 $2" = "ps --json" ] && echo '${PS}'`).once(['ps', '--json'], 5000), `${PS}\n`);
  await assert.rejects(fakeCrom('echo first >&2; echo "no such domain" >&2; exit 3').once(['ps', '--json'], 5000), /^Error: no such domain$/);
  await assert.rejects(fakeCrom('exit 3').once(['ps'], 5000), /Command failed/);
  await assert.rejects(fakeCrom('sleep 5').once(['ps'], 200), /did not answer in time/);
  await assert.rejects(cromRunner({ CROM_CLI: path.join(s.dir, 'none') }).once(['ps'], 1000), /was not found \(CROM_CLI, or crom on the PATH\)/);
  await assert.rejects(cromRunner({ PATH: s.dir }).once(['ps'], 1000), /^Error: crom was not found/);
});

function streamed(r: Runner, args: string[], stopAfter = Infinity): Promise<{ lines: string[]; why: string | null }> {
  return new Promise((resolve) => {
    const lines: string[] = [];
    let handle: { stop(): void } | null = null;
    handle = r.stream(
      args,
      (t) => {
        lines.push(t);
        if (lines.length >= stopAfter) {
          handle?.stop();
          setTimeout(() => resolve({ lines, why: null }), 100);
        }
      },
      (why) => resolve({ lines, why }),
    );
  });
}

test('the real stream: line by line, however the output is cut; stopped, it says nothing more', async () => {
  const r = fakeCrom(`printf '{"a":'; sleep 0.05; printf '1}\\n\\n   \\n{"b":2}\\n'; while true; do echo '{"c":3}'; sleep 0.02; done`);
  const got = await streamed(r, ['top', '--json'], 4);
  assert.deepEqual(got.lines.slice(0, 3), ['{"a":1}', '{"b":2}', '{"c":3}']);
  assert.equal(got.why, null, 'no end reported after stop');
});

test('the real stream: its end says why (its last error line, or its exit)', async () => {
  assert.deepEqual(await streamed(fakeCrom(`echo '{"x":1}'; echo "lost the domain" >&2; exit 2`), ['top']), { lines: ['{"x":1}'], why: 'lost the domain' });
  const quiet = await streamed(fakeCrom('exit 4'), ['top']);
  assert.match(quiet.why as string, /crom-\w+ top ended \(exit 4\)$/);
  assert.match((await streamed(cromRunner({ CROM_CLI: path.join(s.dir, 'none') }), ['top'])).why as string, /was not found/);
});

test('the real stream: a line longer than the most is cut off with its reason', async () => {
  const got = await streamed(fakeCrom(`head -c ${MOST_BYTES + 1024} /dev/zero | tr '\\0' a; echo`), ['top']);
  assert.equal(got.lines.length, 0);
  assert.match(got.why as string, /gave a line longer than 16777216 bytes/);
});

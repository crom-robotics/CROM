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

// Deploying from the console (M5): crom deploy run with fixed arguments for the system file
// given at start, its machines one after another, and what it says read as JSON.

import * as fs from 'node:fs';
import * as path from 'node:path';
import { after, test } from 'node:test';
import assert = require('node:assert/strict');
import { cromRunner, Deployer, deployRequest, Deployments, failure, judge, Lines, MOST_LINE, progressOf, Ran, Runner } from '../server/src/deploy';
import type { DeployJob } from '../server/src/protocol';
import { BadRequest } from '../server/src/rewire';
import { Manager } from '../server/src/server';
import { events, FakeRewirer, FakeSource, FakeSteward, later, request, scratch, sleep, until } from './helpers';
import { IDENTITY_HEADER, identityOf } from '../server/src/protocol';

const s = scratch('deploy');
after(s.done);
const FILE = path.join(s.dir, 'ws', 'crom.system.yaml');
fs.mkdirSync(path.dirname(FILE), { recursive: true });
fs.writeFileSync(FILE, 'system: nav\n');
const web = path.join(s.dir, 'web');
fs.mkdirSync(web, { recursive: true });
fs.writeFileSync(path.join(web, 'index.html'), '<!doctype html>');

const TARGETS = {
  version: 1,
  system: 'nav',
  file: FILE,
  build_on: 'here',
  machines: ['kobuki', 'arm'].map((name) => ({ name, ssh: `crom@${name}`, platform: 'linux-64', root: '~/crom', processes: ['driver'] })),
  checked: null,
};

const ok = (stdout: string): Ran => ({ code: 0, stdout, stderr: '', timedOut: false, cut: 0 });
const line = (o: Record<string, unknown>) => JSON.stringify({ version: 1, ...o });

/** A crom that answers what the test says, and remembers what it was asked. */
class FakeCrom {
  asked: string[] = [];
  /** How a deploy of each machine goes: its events, then its code. */
  plans = new Map<string, { events: Record<string, unknown>[]; code: number | null; wait?: Promise<void>; timedOut?: boolean; cut?: number }>();
  /** What `deploy status` answers of each machine (release 3 if not said), or how it fails. */
  found = new Map<string, Record<string, unknown> | Error>();
  runner: Runner = async (args, cwd, _ms, each) => {
    this.asked.push(args.join(' '));
    assert.equal(cwd, path.dirname(FILE), 'run where the system file is');
    assert.deepEqual(args.slice(-2), ['--file', FILE]);
    const [first, second] = args;
    if (first === 'deploy' && second === 'check') return ok(`${JSON.stringify(TARGETS)}\n`);
    const target = args[args.indexOf('--target') + 1] as string;
    if (first === 'doctor') {
      return { code: 1, stdout: `${line({ machine: target, ssh: 'x', ready: false, checks: [{ level: 'fail', text: 'no systemd' }] })}\n`, stderr: 'crom: not ready', timedOut: false, cut: 0 };
    }
    if (second === 'status') {
      const f = this.found.get(target) ?? { release: 3, active: 'active' };
      if (f instanceof Error) return { code: 1, stdout: '', stderr: `crom: ${f.message}`, timedOut: false, cut: 0 };
      return ok(`${line({ system: 'nav', machine: target, ...f })}\n`);
    }
    if (second === 'logs') return ok('a log line\n');
    const plan = this.plans.get(target) ?? { events: [{ event: 'start' }, { event: 'done', release: 4 }], code: 0 };
    await plan.wait;
    const said = plan.events.map((e) => line(e));
    for (const l of ['not json', ...said]) each?.(l);
    return { code: plan.code, stdout: said.join('\n'), stderr: plan.code ? 'crom: it broke' : '', timedOut: plan.timedOut ?? false, cut: plan.cut ?? 0 };
  };
}

test('what crom deploy says is read; what went wrong, its last line', async () => {
  const crom = new FakeCrom();
  const d = new Deployer(FILE, crom.runner);
  assert.deepEqual((await d.targets()).machines.map((m) => m.name), ['kobuki', 'arm']);
  assert.equal(await d.machine('arm'), 'arm');
  for (const [bad, part] of [
    ['robot', 'robot is not a machine of'],
    ['a b', 'a machine of the system file'],
    [7, 'a machine of the system file'],
    ['../x', 'a machine of the system file'],
  ] as const) {
    await assert.rejects(d.machine(bad), (e: unknown) => e instanceof BadRequest && (e as Error).message.includes(part));
  }
  assert.equal((await d.doctor('kobuki')).ready, false, 'not ready is an answer, not an error');
  assert.equal((await d.status('kobuki')).release, 3);
  assert.equal(await d.logs('kobuki', 50), 'a log line\n');
  assert(crom.asked.includes(`deploy logs -n 50 --target kobuki --file ${FILE}`));
  assert.equal(failure({ code: 1, stdout: '', stderr: 'warn\ncrom: no route to kobuki\n', timedOut: false, cut: 0 }, 'x').message, 'no route to kobuki');
  assert.equal(failure({ code: 3, stdout: '', stderr: '', timedOut: false, cut: 0 }, 'crom x').message, 'crom x failed (exit 3)');
  const two = { code: 1, stdout: '', stderr: 'crom: status failed on the machine:\n  ssh: Could not resolve hostname\n', timedOut: false, cut: 0 };
  assert.equal(failure(two, 'x').message, 'status failed on the machine:\nssh: Could not resolve hostname');
  assert.equal(failure({ code: 1, stdout: '', stderr: 'only this\n', timedOut: false, cut: 0 }, 'x').message, 'only this');
  assert.equal(failure({ code: null, stdout: '', stderr: '', timedOut: true, cut: 0 }, 'crom x').message, 'crom x: no answer in time');
  const broken = new Deployer(FILE, async () => ({ code: 1, stdout: '', stderr: 'crom: cannot read the file', timedOut: false, cut: 0 }));
  await assert.rejects(broken.targets(), /cannot read the file/);
  await assert.rejects(broken.status('kobuki'), /cannot read the file/);
  await assert.rejects(broken.logs('kobuki', 1), /cannot read the file/);
  await assert.rejects(new Deployer(FILE, async () => ok('nothing')).doctor('kobuki'), /failed/);
});

test('a progress event is read only when well formed', () => {
  const good = { event: 'progress', n: 1, done: 6, total: 33, unit: 'packages', what: 'x', quiet_s: 3, seconds: 12.5 };
  assert.deepEqual(progressOf(good), { done: 6, total: 33, unit: 'packages', what: 'x', quiet_s: 3, seconds: 12.5 });
  // Not known: absent; null as well.
  const { total: _t, what: _w, quiet_s: _q, seconds: _s, ...bare } = good;
  assert.deepEqual(progressOf(bare), { done: 6, total: null, unit: 'packages', what: null, quiet_s: 0, seconds: null });
  assert.deepEqual(progressOf({ ...good, total: null, what: null }), { done: 6, total: null, unit: 'packages', what: null, quiet_s: 3, seconds: 12.5 });
  assert.deepEqual(progressOf({ ...good, total: -1, what: 7, quiet_s: Infinity, seconds: -2 }), { done: 6, total: null, unit: 'packages', what: null, quiet_s: 0, seconds: null });
  for (const bad of [null, 3, { ...good, event: 'step' }, { ...good, done: '6' }, { ...good, done: NaN }, { ...good, done: -1 }, { ...good, unit: 'apples' }, { ...good, unit: 'seconds' }, { ...good, unit: undefined }]) {
    assert.equal(progressOf(bad), null, JSON.stringify(bad));
  }
});

test('a deploy goes machine after machine; after one that fails, none', async () => {
  const crom = new FakeCrom();
  crom.plans.set('kobuki', {
    events: [
      { event: 'start', total: 2 },
      { event: 'progress', n: 1, done: 1, total: 9, unit: 'packages', what: 'early', quiet_s: 0, seconds: 0 },
      { event: 'step', n: 1, total: 2, what: 'checking' },
      { event: 'progress', n: 1, done: 6, total: 33, unit: 'packages', what: 'crom_std_msgs', quiet_s: 3, seconds: 4 },
      { event: 'progress', n: 1, done: 7, unit: 'bytes', quiet_s: 4, seconds: 5 },
      { event: 'stepped', n: 1, said: 'ready', seconds: 0.2 },
      { event: 'line', text: 'warn low' },
      { event: 'failed', why: 'no room' },
    ],
    code: 1,
  });
  const seen: DeployJob[] = [];
  const jobs = new Deployments((j) => seen.push(JSON.parse(JSON.stringify(j)) as DeployJob));
  const d = new Deployer(FILE, crom.runner);
  const job = jobs.start(d, 'deploy', ['kobuki', 'arm']);
  assert.equal(job.id, 1);
  assert.throws(() => jobs.start(d, 'deploy', ['arm']), /a deploy is in progress/);
  await until('the job to end', () => !jobs.running);
  const [k, a] = jobs.current!.targets;
  assert.deepEqual([k!.state, k!.why, k!.total], ['failed', 'no room', 2]);
  assert.deepEqual([k!.found?.release, k!.found?.active, k!.found?.error], [3, 'active', null], 'what runs there, read back');
  assert(seen.some((j) => j.targets[0]!.step === 'reading what runs there' && j.targets[0]!.state === 'running'), 'said while it is read');
  assert.deepEqual(k!.lines, ['[1/2] checking', '  ready (0.2 s)', 'warn low']);
  assert.deepEqual([a!.state, a!.why, a!.found], ['skipped', 'not tried: kobuki, before it, ended failed', null]);
  assert(seen.some((j) => j.targets[0]!.step === 'checking' && j.targets[0]!.n === 1 && j.targets[0]!.step_started_ms !== null), 'the step is said while it runs');
  // Progress: only inside a step, its last value, not a line, gone once the step ends.
  const told = seen.map((j) => j.targets[0]!.progress).filter((p) => p !== null);
  assert.deepEqual(
    told.map((p) => [p.done, p.total, p.unit, p.what, p.quiet_s, p.seconds, typeof p.at_ms]),
    [[6, 33, 'packages', 'crom_std_msgs', 3, 4, 'number'], [7, null, 'bytes', null, 4, 5, 'number']],
  );
  assert.deepEqual([k!.progress, k!.step_started_ms], [null, null]);
  assert.equal(crom.asked.filter((x) => x.startsWith('deploy --target')).length, 1, 'arm never tried');
  // Again, both fine: the release of each; a rollback the same way.
  crom.plans.delete('kobuki');
  jobs.start(d, 'deploy', ['kobuki', 'arm']);
  await until('the second job', () => !jobs.running);
  assert.deepEqual(jobs.current!.targets.map((t) => [t.state, t.release, t.found]), [['done', 4, null], ['done', 4, null]], 'nothing read back after a clean done');
  jobs.start(d, 'rollback', ['arm']);
  await until('the rollback', () => !jobs.running);
  assert(crom.asked.includes(`deploy rollback --target arm --json --file ${FILE}`));
  // One that ends without saying how: what it said on the way out; one that throws: why.
  crom.plans.set('arm', { events: [{ event: 'start' }], code: 1 });
  jobs.start(d, 'deploy', ['arm']);
  await until('the third', () => !jobs.running);
  assert.deepEqual([jobs.current!.targets[0]!.state, jobs.current!.targets[0]!.why], ['failed', 'it broke']);
  const throwing = new Deployer(FILE, async () => {
    throw new Error('spawn failed');
  });
  jobs.start(throwing, 'deploy', ['arm']);
  await until('the fourth', () => !jobs.running);
  assert.equal(jobs.current!.targets[0]!.why, 'spawn failed');
  assert.equal(jobs.current!.targets[0]!.found?.error, 'spawn failed', 'what runs there: not known, and why');
  // Many lines: the last ones kept.
  crom.plans.set('arm', { events: [...Array.from({ length: 250 }, (_, i) => ({ event: 'line', text: `l${i}` })), { event: 'done', release: 5 }], code: 0 });
  jobs.start(d, 'deploy', ['arm']);
  await until('the fifth', () => !jobs.running);
  assert.equal(jobs.current!.targets[0]!.lines.length, 200);
  assert.equal(jobs.current!.targets[0]!.lines.at(-1), 'l249');
});

test('done only with a done event, exit code 0 and in time: every other mix is said as what it is', () => {
  const ran = (code: number | null, timedOut = false, stderr = ''): Ran => ({ code, stdout: '', stderr, timedOut, cut: 0 });
  const done = { version: 1, event: 'done', release: 4 } as const;
  const failed = { version: 1, event: 'failed', why: 'restored release 3' } as const;
  const cases: [string, Parameters<typeof judge>[0], Ran, string, number | null, RegExp | null][] = [
    ['done, 0', [done], ran(0), 'done', 4, null],
    ['failed, 1', [failed], ran(1), 'failed', null, /^restored release 3$/],
    ['failed without why, 1', [{ version: 1, event: 'failed' }], ran(1, false, 'crom: no route'), 'failed', null, /^no route$/],
    ['no event, 1', [], ran(1, false, 'crom: ssh refused'), 'failed', null, /^ssh refused$/],
    ['no event, spawn failed', [], ran(null, false, 'spawn crom ENOENT'), 'failed', null, /ENOENT/],
    ['done, 1', [done], ran(1), 'contradicted', null, /said done \(release 4\) but ended with exit code 1/],
    ['done, killed by a signal', [done], ran(null), 'contradicted', null, /said done \(release 4\) but ended with no exit code/],
    ['done without release, 2', [{ version: 1, event: 'done' }], ran(2), 'contradicted', null, /said done but ended with exit code 2/],
    ['failed, 0', [failed], ran(0), 'contradicted', null, /said it failed \(restored release 3\) but ended with exit code 0/],
    ['no event, 0', [], ran(0), 'contradicted', null, /exit code 0 without saying how it ended/],
    ['done and failed, 0', [done, failed], ran(0), 'contradicted', null, /said both done and failed/],
    ['done, timed out', [done], ran(0, true), 'timed_out', null, /no end within 60 s: stopped \(it had said done\)/],
    ['failed, timed out', [failed], ran(1, true), 'timed_out', null, /\(it had said failed\)/],
    ['no event, timed out', [], ran(null, true), 'timed_out', null, /no end within 60 s: stopped$/],
  ];
  for (const [name, ends, r, state, release, why] of cases) {
    const j = judge(ends, r, 'crom deploy', 60_000);
    assert.equal(j.state, state, name);
    assert.equal(j.release, release, name);
    if (why) assert.match(j.why ?? '', why, name);
    else assert.equal(j.why, null, name);
  }
});

test('a deploy that does not end done: what runs there is read back, or said not known', async () => {
  const crom = new FakeCrom();
  const jobs = new Deployments(() => undefined);
  const d = new Deployer(FILE, crom.runner);
  const run = async (plan: Parameters<typeof crom.plans.set>[1], found?: Record<string, unknown> | Error) => {
    crom.plans.set('kobuki', plan);
    if (found) crom.found.set('kobuki', found);
    else crom.found.delete('kobuki');
    jobs.start(d, 'deploy', ['kobuki', 'arm']);
    await until('the job', () => !jobs.running);
    return jobs.current!.targets;
  };
  // A done followed by an error exit: a contradiction, with what runs there.
  let [k, a] = await run({ events: [{ event: 'done', release: 4 }], code: 1 }, { release: 3, active: 'active' });
  assert.deepEqual([k!.state, k!.release, k!.found?.release, k!.found?.active], ['contradicted', null, 3, 'active']);
  assert.match(k!.why ?? '', /said done \(release 4\) but ended with exit code 1/);
  assert.deepEqual([a!.state, a!.why], ['skipped', 'not tried: kobuki, before it, ended contradicted']);
  // Exit 0 with no end said; failed with exit 0.
  [k] = await run({ events: [{ event: 'start' }], code: 0 });
  assert.equal(k!.state, 'contradicted');
  [k] = await run({ events: [{ event: 'failed', why: 'x' }], code: 0 });
  assert.equal(k!.state, 'contradicted');
  // Stopped at its deadline: the robot read back; unreachable, not known and why.
  [k, a] = await run({ events: [{ event: 'done', release: 4 }], code: null, timedOut: true }, { release: 4, active: 'activating' });
  assert.deepEqual([k!.state, k!.found?.release, k!.found?.active, k!.found?.error], ['timed_out', 4, 'activating', null]);
  assert.equal(a!.state, 'skipped');
  [k] = await run({ events: [], code: null, timedOut: true }, new Error('ssh: connect to host kobuki: timed out'));
  assert.deepEqual([k!.state, k!.found?.release, k!.found?.error], ['timed_out', null, 'ssh: connect to host kobuki: timed out']);
  assert(crom.asked.includes(`deploy status --target kobuki --json --file ${FILE}`));
  // Lines too long to read: said in its lines.
  [k] = await run({ events: [{ event: 'done', release: 5 }], code: 0, cut: 2 });
  assert.deepEqual([k!.state, k!.release, k!.lines.at(-1)], ['done', 5, '(2 lines longer than 64 KiB were not read)']);
});

test('lines read as they come: none longer than the limit, the next one read as any other', () => {
  const got: string[] = [];
  const l = new Lines((x) => got.push(x), 10);
  l.push('ab');
  l.push('c\nde');
  l.push('f\n');
  assert.deepEqual(got, ['abc', 'def']);
  // Too long: dropped up to its end, counted; the next line read.
  l.push('0123456');
  l.push('789ABC');
  l.push('DEF\n{"a":1}\n');
  assert.deepEqual(got.slice(2), ['{"a":1}']);
  assert.equal(l.cut, 1);
  // Exactly the limit is a line; one more is not.
  l.push('0123456789\n01234567890\nok\n');
  assert.deepEqual(got.slice(3), ['0123456789', 'ok']);
  assert.equal(l.cut, 2);
  // The last line without its end: said at the end, unless it was too long.
  l.push('tail');
  l.end();
  assert.equal(got.at(-1), 'tail');
  l.push('x'.repeat(11));
  l.end();
  assert.equal(got.at(-1), 'tail');
  assert.equal(l.cut, 3);
  // In pieces of 4 KiB, five million characters and then an event (the audit's case).
  const big: string[] = [];
  const b = new Lines((x) => big.push(x));
  const text = `${'x'.repeat(5_000_000)}\n{"version":1,"event":"done","release":4}\n`;
  for (let i = 0; i < text.length; i += 4096) b.push(text.slice(i, i + 4096));
  b.end();
  assert.deepEqual(big, ['{"version":1,"event":"done","release":4}']);
  assert.equal(b.cut, 1);
});

test('a deploy as a page asks it is checked first', () => {
  assert.deepEqual(deployRequest({ targets: ['a', 'b'] }), { targets: ['a', 'b'] });
  for (const [body, part] of [
    [null, 'at least one'],
    [[], 'at least one'],
    [{ targets: [] }, 'at least one'],
    [{ targets: 'a' }, 'at least one'],
    [{ targets: ['a', 'a'] }, 'each machine once'],
    [{ targets: Array.from({ length: 33 }, (_, i) => `m${i}`) }, 'at most 32'],
  ] as const) {
    assert.throws(() => deployRequest(body), (e: unknown) => e instanceof BadRequest && (e as Error).message.includes(part));
  }
});

test('the real runner: crom without a shell, each line as it comes, and a time limit', async () => {
  const fake = path.join(s.dir, 'crom');
  fs.writeFileSync(fake, '#!/bin/sh\nfor a in "$@"; do echo "$a"; done\necho "said: $(pwd)" >&2\n[ "$1" = slow ] && sleep 5\nprintf "no newline"\nexit 3\n');
  fs.chmodSync(fake, 0o755);
  const run = cromRunner(fake);
  const lines: string[] = [];
  const r = await run(['a b', '$HOME', ';ls'], s.dir, 5000, (l) => lines.push(l));
  assert.deepEqual(lines, ['a b', '$HOME', ';ls', 'no newline'], 'arguments as given: no shell');
  assert.deepEqual([r.code, r.timedOut], [3, false]);
  assert.match(r.stderr, new RegExp(`said: ${s.dir.replace(/[.*+?^${}()|[\]\\]/g, '\\$&')}`));
  const slow = await run(['slow'], s.dir, 200);
  assert.equal(slow.timedOut, true);
  const missing = await cromRunner(path.join(s.dir, 'nothing'))(['x'], s.dir, 1000);
  assert.equal(missing.code, null);
  assert.match(missing.stderr, /ENOENT/);
});

test('the real runner: an overlong line is not kept whole, and the event after it is read', async () => {
  const run = cromRunner(process.execPath);
  const lines: string[] = [];
  const r = await run(['-e', "process.stdout.write('x'.repeat(5000000)); process.stdout.write('\\n{\"a\":1}\\n')"], s.dir, 20_000, (l) => lines.push(l));
  assert.deepEqual([r.code, r.timedOut, r.cut], [0, false, 1]);
  assert.deepEqual(lines, ['{"a":1}']);
  assert(lines.every((l) => l.length <= MOST_LINE));
});

const alive = (pid: number) => {
  try {
    process.kill(pid, 0);
    return true;
  } catch {
    return false;
  }
};

// The processes whose arguments hold `token` (a sleep of this test): killed, wherever they went.
const killLeft = (token: string) => {
  for (const pid of fs.readdirSync('/proc').filter((d) => /^\d+$/.test(d))) {
    try {
      if (fs.readFileSync(`/proc/${pid}/cmdline`, 'utf8').split('\0').includes(token)) process.kill(Number(pid), 'SIGKILL');
    } catch {
      // Gone, or not ours.
    }
  }
};

// A sleep only this test starts: its argument is unique (GNU sleep takes fractions).
const sleepToken = () => `30.${process.pid}${Math.floor(Math.random() * 1e6)}`;

test('the real runner: a deadline that holds, whatever crom and what it started do', async () => {
  const graceMs = 200;
  const settleMs = 200;
  const run = cromRunner('/bin/sh', { graceMs, settleMs });
  // The deadline counts from the spawn (cromRunner): a child that said `ready` before it had
  // reached what the case is about when it came. A child slower to start than the deadline did
  // not: the case is tried again, with the same deadline, and every try holds the promise.
  const tries = async (what: string, script: (token: string) => string, ms: number, check: (r: Ran, ready: boolean, lines: string[]) => void | Promise<void>) => {
    for (let n = 0; n < 20; n++) {
      const token = sleepToken();
      const lines: string[] = [];
      let readyAt = Infinity;
      const t = Date.now();
      try {
        const r = await run(['-c', script(token)], s.dir, ms, (l) => {
          lines.push(l);
          if (l.startsWith('ready')) readyAt = Math.min(readyAt, Date.now());
        });
        const ready = readyAt - t < ms;
        await check(r, ready, lines);
        if (ready) return;
      } finally {
        killLeft(token);
      }
    }
    assert(false, `${what}: the child never started within ${ms} ms in 20 tries`);
  };
  const bound = (t: number, ms: number) => assert(Date.now() - t < ms + graceMs + settleMs + 1500, `settled after ${Date.now() - t} ms`);

  // It ignores SIGTERM and never ends, and its child too would outlive it: the group is killed.
  let t = 0;
  await tries(
    'stubborn',
    (token) => (t = Date.now(), `trap '' TERM; sleep ${token} & echo "ready $!"; while :; do sleep 1; done`),
    300,
    async (r, ready, lines) => {
      bound(t, 300);
      assert.equal(r.timedOut, true);
      if (ready) {
        const sleeper = Number((lines[0] as string).split(' ')[1]);
        assert(sleeper > 0, lines.join('\n'));
        await until('its child gone with the group', () => !alive(sleeper), 5000);
      }
    },
  );
  // Something it started in a session of its own keeps its output open: settled all the same.
  const token = sleepToken();
  try {
    let readyAt = 0;
    const held = await run(['-c', `setsid sleep ${token} & echo ready`], s.dir, 5000, () => (readyAt = Date.now()));
    // It ended right after saying it: settled a moment after, not when the sleep ends.
    const elapsed = Date.now() - readyAt;
    assert.deepEqual([held.code, held.timedOut], [0, false]);
    assert(readyAt > 0 && elapsed < settleMs + 1500, `settled ${elapsed} ms after it ended`);
  } finally {
    killLeft(token);
  }
  // The same, with the deadline before it ends: settled within it.
  await tries(
    'held past the deadline',
    (token) => (t = Date.now(), `trap '' TERM; setsid sleep ${token} & echo ready; while :; do sleep 1; done`),
    300,
    (r) => {
      bound(t, 300);
      assert.equal(r.timedOut, true);
    },
  );
  await sleep(1);
});

async function manager(name: string, deployer?: Deployer): Promise<Manager> {
  const dir = path.join(s.dir, name);
  fs.mkdirSync(dir);
  const m = new Manager({
    instance: 'ef'.repeat(16),
    host: '127.0.0.1',
    port: 0,
    strict: true,
    dir,
    webRoot: web,
    env: {},
    source: new FakeSource().asSource(),
    rewirer: new FakeRewirer(),
    steward: new FakeSteward(),
    deployer,
    watch: { periodMs: 20 },
  });
  await m.start();
  return m;
}

async function login(m: Manager): Promise<string> {
  const a = await request(m.port, `/?token=${m.token}`);
  return ((a.headers['set-cookie'] as string[])[0] as string).split(';')[0] as string;
}

const get = async (m: Manager, c: string, route: string) => {
  const a = await request(m.port, route, { Cookie: c });
  return { status: a.status, value: JSON.parse(a.body) as Record<string, unknown> };
};
const post = async (m: Manager, c: string, route: string, body: unknown) => {
  const a = await request(m.port, route, { Cookie: c, Origin: `http://127.0.0.1:${m.port}`, 'Content-Type': 'application/json', [IDENTITY_HEADER]: identityOf(m.info()) }, 'POST', JSON.stringify(body));
  return { status: a.status, value: JSON.parse(a.body) as Record<string, unknown> };
};

test('without a system file the console says how to give one', async () => {
  const m = await manager('none');
  try {
    const c = await login(m);
    const said = await get(m, c, '/api/v1/deploy');
    assert.equal(said.status, 404);
    assert.match(String(said.value['error']), /crom manager start --system <crom.system.yaml>/);
    assert.equal((await post(m, c, '/api/v1/deploy/apply', { targets: ['a'] })).status, 404);
    const none = (await get(m, c, '/api/v1/deploy/job')).value;
    assert.deepEqual([none['job'], typeof none['now_ms']], [null, 'number']);
    assert.equal((await get(m, c, '/api/v1/manager')).value['system'], null);
  } finally {
    await m.close();
  }
});

test('the pages read the machines and deploy them, told as it goes', async () => {
  const crom = new FakeCrom();
  const hold = later<void>();
  crom.plans.set('kobuki', { events: [{ event: 'start', total: 1 }, { event: 'done', release: 9 }], code: 0, wait: hold.promise });
  const m = await manager('deploys', new Deployer(FILE, crom.runner));
  try {
    const c = await login(m);
    assert.equal((await get(m, c, '/api/v1/manager')).value['system'], FILE);
    const sys = await get(m, c, '/api/v1/deploy');
    assert.equal(sys.value['file'], FILE);
    assert.equal(((sys.value['targets'] as { machines: unknown[] }).machines).length, 2);
    assert.equal((await get(m, c, '/api/v1/deploy/status?target=kobuki')).value['release'], 3);
    assert.equal((await get(m, c, '/api/v1/deploy/doctor?target=arm')).value['ready'], false);
    assert.equal((await get(m, c, '/api/v1/deploy/logs?target=arm&lines=20')).value['text'], 'a log line\n');
    for (const [route, status] of [
      ['/api/v1/deploy/status?target=robot', 400],
      ['/api/v1/deploy/status', 400],
      ['/api/v1/deploy/logs?target=arm&lines=0', 400],
      ['/api/v1/deploy/logs?target=arm&lines=5000', 400],
      ['/api/v1/deploy/other?target=arm', 404],
    ] as const) {
      assert.equal((await get(m, c, route)).status, status, route);
    }
    // A deploy: accepted at once, followed by events; another meanwhile, refused.
    const started = await post(m, c, '/api/v1/deploy/apply', { targets: ['kobuki', 'arm'] });
    assert.equal(started.status, 202);
    assert.deepEqual((started.value['targets'] as { name: string }[]).map((t) => t.name), ['kobuki', 'arm']);
    assert.equal((await post(m, c, '/api/v1/deploy/rollback', { target: 'arm' })).status, 409);
    assert.equal((await post(m, c, '/api/v1/deploy/apply', { targets: ['robot'] })).status, 400);
    const told = events(m.port, c, '"running":false');
    hold.resolve();
    const text = (await told).text;
    assert.match(text, /event: deploy\ndata: \{"version":1,"id":1,"kind":"deploy"/);
    const job = (await get(m, c, '/api/v1/deploy/job')).value['job'] as DeployJob;
    assert.deepEqual(job.targets.map((t) => [t.name, t.state, t.release]), [['kobuki', 'done', 9], ['arm', 'done', 4]]);
    // A page that comes later is told the last deploy at once.
    assert.match((await events(m.port, c, 'event: deploy')).text, /"running":false/);
    assert.equal((await post(m, c, '/api/v1/deploy/rollback', { target: 'arm' })).status, 202);
    await until('the rollback', () => !m.deployments.running);
    assert.equal((await post(m, c, '/api/v1/deploy/rollback', {})).status, 400);
  } finally {
    await m.close();
  }
});

test('a machine that cannot be reached is said with crom deploy\'s reason', async () => {
  const unreachable: Runner = async (args) =>
    args[1] === 'check' ? ok(`${JSON.stringify(TARGETS)}\n`) : { code: 1, stdout: '', stderr: 'crom: ssh: connect to host kobuki: refused', timedOut: false, cut: 0 };
  const m = await manager('unreachable', new Deployer(FILE, unreachable));
  try {
    const c = await login(m);
    assert.deepEqual(await get(m, c, '/api/v1/deploy/status?target=kobuki'), {
      status: 502,
      value: { version: 1, error: 'ssh: connect to host kobuki: refused' },
    });
  } finally {
    await m.close();
  }
});

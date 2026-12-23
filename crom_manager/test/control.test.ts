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

// start, stop and status as a user runs them: a real server in the background.

import * as child from 'node:child_process';
import * as fs from 'node:fs';
import * as http from 'node:http';
import * as path from 'node:path';
import { after, test } from 'node:test';
import assert = require('node:assert/strict');
import { probe, running, shellDomain, start, status, stop } from '../server/src/control';
import { main } from '../server/src/main';
import { listen } from '../server/src/server';
import { alive, readState, State, stateDir, stateFile, writeState } from '../server/src/state';
import { request, scratch, sleep } from './helpers';

const s = scratch('control');
// The server as installed (its pages beside it); the tests' own copy if not given.
const PROGRAM = process.env['CROM_MANAGER_PROGRAM'] ?? path.join(__dirname, '..', 'server', 'src', 'main.js');
// Each test with a runtime directory of its own: the server started finds the same one.
process.env['XDG_RUNTIME_DIR'] = s.dir;
const DIR = stateDir();
// The tests' own copy has no pages beside it: a page that says its title.
if (!process.env['CROM_MANAGER_PROGRAM']) {
  const web = path.join(path.dirname(PROGRAM), '..', 'web');
  fs.mkdirSync(web, { recursive: true });
  fs.writeFileSync(path.join(web, 'index.html'), '<!doctype html><title>Crom Manager</title>');
}
const ANY = { host: '127.0.0.1', port: 0, strict: true };
const spawned: number[] = [];
after(() => {
  for (const pid of spawned) if (alive(pid)) process.kill(pid, 'SIGKILL');
  s.done();
});

// A process that looks like a server of this instance and does what it is told on SIGTERM;
// ready once it says so (its handler in place), however long Node takes to start.
function impostor(instance: string, leaves: boolean): Promise<number> {
  const handler = leaves ? '' : "process.on('SIGTERM', () => {}); ";
  const code = `${handler}console.log('ready'); setInterval(() => {}, 1000)`;
  const p = child.spawn(process.execPath, ['-e', code, '--', '--instance', instance], { stdio: ['ignore', 'pipe', 'ignore'] });
  spawned.push(p.pid as number);
  return new Promise((resolve) => p.stdout?.on('data', () => resolve(p.pid as number)));
}

const state = (over: Partial<State>): State => ({
  version: 1, instance: 'cd'.repeat(16), pid: 1, host: '127.0.0.1', port: 1, url: 'http://127.0.0.1:1/', token: 't'.repeat(43), started_ms: 1, ...over,
});

test('start, start again, status, the page, stop', async () => {
  const started = await start(DIR, ANY, PROGRAM);
  assert.equal(started.code, 0, started.text);
  assert.match(
    started.text,
    /^Crom Manager is running: open this address in a browser\n {2}http:\/\/127\.0\.0\.1:\d+\/\?token=[\w-]{43}\nStop it with: crom manager stop\nIt looks at CROM domain \d+\.\n$/,
  );
  const st = readState(DIR) as State;
  spawned.push(st.pid);
  assert.notEqual(st.pid, process.pid);
  assert.ok(running(DIR));
  assert.equal(await probe(st), true);

  const again = await start(DIR, ANY, PROGRAM);
  assert.equal(again.code, 0);
  assert.match(again.text, /^Crom Manager is already running/);
  assert.ok(again.text.includes(`${st.url}?token=${st.token}`), 'the same address');

  const words = await status(DIR, false);
  assert.equal(words.code, 0);
  assert.match(words.text, new RegExp(`^Crom Manager is running \\(pid ${st.pid}\\)`));
  const json = JSON.parse((await status(DIR, true)).text);
  assert.deepEqual(json, { version: 1, running: true, answering: true, url: `${st.url}?token=${st.token}`, pid: st.pid, started_ms: st.started_ms, domain: shellDomain() });
  // From a shell on another domain: said, and how to get there.
  const saved = process.env['ROS_DOMAIN_ID'];
  process.env['ROS_DOMAIN_ID'] = String(shellDomain() + 1);
  try {
    assert.match((await status(DIR, false)).text, /This shell is on domain \d+: choose it at the top of the page/);
    assert.match((await start(DIR, ANY, PROGRAM)).text, /This shell is on domain/);
  } finally {
    if (saved === undefined) delete process.env['ROS_DOMAIN_ID'];
    else process.env['ROS_DOMAIN_ID'] = saved;
  }

  // The pages, as a browser gets them.
  const login = await request(st.port, `/?token=${st.token}`);
  const c = ((login.headers['set-cookie'] as string[])[0] as string).split(';')[0] as string;
  const page = await request(st.port, '/', { Cookie: c });
  assert.equal(page.status, 200);
  assert.match(page.body, /<title>Crom Manager<\/title>/);
  const script = /src="(\/static\/[^"]+\.js)"/.exec(page.body.replace('src="/static/theme.js"', ''));
  if (process.env['CROM_MANAGER_PROGRAM']) {
    assert.ok(script, 'the built page loads its script');
    assert.equal((await request(st.port, script[1] as string, { Cookie: c })).status, 200);
    assert.equal((await request(st.port, '/static/THIRD_PARTY_LICENSES.txt', { Cookie: c })).status, 200);
  }

  const stopped = await stop(DIR, 5000);
  assert.deepEqual(stopped, { text: 'Crom Manager stopped\n', code: 0 });
  assert.equal(alive(st.pid), false);
  assert.equal(fs.existsSync(stateFile(DIR)), false);
  assert.deepEqual(await stop(DIR, 5000), { text: 'Crom Manager is not running\n', code: 0 });
  assert.deepEqual(await status(DIR, false), { text: 'Crom Manager is not running (start it with: crom manager start)\n', code: 0 });
  assert.deepEqual(JSON.parse((await status(DIR, true)).text), { version: 1, running: false, answering: false, url: null, pid: null, started_ms: null, domain: null });
});

test('a state left by a server that is gone, or by a pid now of another program, is removed', async () => {
  writeState(DIR, state({ pid: 2 ** 22 + 12345 }));
  assert.equal(running(DIR), null);
  assert.equal(fs.existsSync(stateFile(DIR)), false);
  // The pid of this test runner: alive, not a server: never signalled.
  writeState(DIR, state({ pid: process.pid }));
  assert.deepEqual(await stop(DIR, 100), { text: 'Crom Manager is not running\n', code: 0 });
  assert.equal(fs.existsSync(stateFile(DIR)), false);
});

test('stop: one that does not leave on SIGTERM is killed', async () => {
  const instance = 'ef'.repeat(16);
  const pid = await impostor(instance, false);
  writeState(DIR, state({ instance, pid }));
  const out = await stop(DIR, 300);
  assert.equal(out.code, 0);
  assert.equal(out.text, 'Crom Manager stopped (it did not leave within 0.3 s: killed)\n');
  assert.equal(alive(pid), false);
  assert.equal(fs.existsSync(stateFile(DIR)), false);
});

test('status: one that runs but does not answer is said so', async () => {
  const instance = '12'.repeat(16);
  const pid = await impostor(instance, true);
  // Its port: one that nobody listens on.
  const free = http.createServer(() => undefined);
  const port = await listen(free, '127.0.0.1', 0, true);
  await new Promise((r) => free.close(r));
  writeState(DIR, state({ instance, pid, port, url: `http://127.0.0.1:${port}/` }));
  const out = await status(DIR, false);
  assert.equal(out.code, 1);
  assert.match(out.text, new RegExp(`runs \\(pid ${pid}\\) but does not answer at http://127.0.0.1:${port}/`));
  assert.equal(JSON.parse((await status(DIR, true)).text).answering, false);
  assert.equal((await stop(DIR, 2000)).code, 0);
});

test('start: a port asked and taken is said, with the server\'s reason', async () => {
  const taken = http.createServer(() => undefined);
  const port = await listen(taken, '127.0.0.1', 0, true);
  try {
    const out = await start(DIR, { host: '127.0.0.1', port, strict: true }, PROGRAM);
    assert.equal(out.code, 1);
    assert.match(out.text, /could not start \(exit 1\):\n.*EADDRINUSE/s);
    assert.equal(readState(DIR), null);
  } finally {
    await new Promise((r) => taken.close(r));
  }
});

test('start: a server that never listens is killed after the time', async () => {
  const program = path.join(s.dir, 'silent.js');
  fs.writeFileSync(program, "console.log('waiting'); setInterval(() => {}, 1000)");
  const out = await start(DIR, ANY, program, 400);
  assert.equal(out.code, 1);
  // What it wrote, if Node started in time to write it (a loaded machine may not).
  assert.match(out.text, /^crom manager: it could not start \(did not listen within 0\.4 s\)(:\nwaiting)?\n$/);
  // And killed: no process of it is left.
  const left = () =>
    fs.readdirSync('/proc').filter((d) => /^\d+$/.test(d)).filter((d) => {
      try {
        return fs.readFileSync(`/proc/${d}/cmdline`, 'utf8').includes(program);
      } catch {
        return false;
      }
    });
  for (let i = 0; i < 100 && left().length > 0; i++) await sleep(20);
  assert.deepEqual(left(), []);
  const missing = await start(DIR, ANY, path.join(s.dir, 'none.js'), 2000);
  assert.equal(missing.code, 1);
  assert.match(missing.text, /could not start \(exit 1\)/);
});

test('main: help, a wrong request, and the commands with their exit', async () => {
  const out: string[] = [];
  const err: string[] = [];
  const o = { write: (t: string) => out.push(t) };
  const e = { write: (t: string) => err.push(t) };
  assert.equal(await main(['--help'], o, e), 0);
  assert.match(out.join(''), /^Crom Manager: the console of CROM in a browser/);
  assert.equal(await main(['frobnicate'], o, e), 2);
  assert.equal(await main(['start', '--system', path.join(s.dir, 'no-such.yaml')], o, e), 2);
  assert.match(err.join(''), /--system .*no-such.yaml: no such file/);
  assert.match(err.join(''), /crom manager: unknown command: 'frobnicate'/);
  assert.equal(await main(['status'], o, e), 0);
  assert.match(out.join(''), /is not running/);
  assert.equal(await main(['stop'], o, e), 0);
  // A runtime directory that does not exist: said, exit 1 (never made, never a hang).
  const saved = process.env['XDG_RUNTIME_DIR'];
  for (const missing of ['/proc/no/such', path.join(s.dir, 'none', 'deeper')]) {
    process.env['XDG_RUNTIME_DIR'] = missing;
    assert.equal(await main(['status'], o, e), 1);
    assert.match(err.join(''), /crom manager: cannot make .*crom: ENOENT/);
  }
  process.env['XDG_RUNTIME_DIR'] = path.join(s.dir, 'silent.js');
  try {
    assert.equal(await main(['status'], o, e), 1);
    assert.match(err.join(''), /crom manager: cannot make .*silent\.js\/crom: ENOTDIR/);
  } finally {
    process.env['XDG_RUNTIME_DIR'] = saved;
  }
});

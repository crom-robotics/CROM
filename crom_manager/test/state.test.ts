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
import * as os from 'node:os';
import * as path from 'node:path';
import { after, test } from 'node:test';
import assert = require('node:assert/strict');
import { alive, isOurs, loginUrl, readState, removeState, State, stateDir, stateFile, writeState } from '../server/src/state';
import { scratch } from './helpers';

const s = scratch('state');
after(s.done);

const state = (over: Partial<State> = {}): State => ({
  version: 1,
  instance: 'ab'.repeat(16),
  pid: process.pid,
  host: '127.0.0.1',
  port: 7420,
  url: 'http://127.0.0.1:7420/',
  token: 't'.repeat(43),
  started_ms: 1,
  ...over,
});

test('the directory: in XDG_RUNTIME_DIR, made private, and only if it is the user\'s', () => {
  const runtime = path.join(s.dir, 'run');
  fs.mkdirSync(runtime);
  const dir = stateDir({ XDG_RUNTIME_DIR: runtime });
  assert.equal(dir, path.join(runtime, 'crom'));
  assert.equal(fs.statSync(dir).mode & 0o777, 0o700);
  // Opened up by someone: made private again.
  fs.chmodSync(dir, 0o755);
  stateDir({ XDG_RUNTIME_DIR: runtime });
  assert.equal(fs.statSync(dir).mode & 0o777, 0o700);
});

test('the directory: without XDG_RUNTIME_DIR, one of the user\'s in the temporary directory', () => {
  const dir = stateDir({});
  assert.equal(path.dirname(dir), os.tmpdir());
  assert.match(dir, /crom-\d+$/);
});

test('the directory: a file or a link in its place is refused', () => {
  const runtime = path.join(s.dir, 'file');
  fs.mkdirSync(runtime);
  fs.writeFileSync(path.join(runtime, 'crom'), 'x');
  assert.throws(() => stateDir({ XDG_RUNTIME_DIR: runtime }), /is not a directory/);
  fs.rmSync(path.join(runtime, 'crom'));
  fs.symlinkSync(s.dir, path.join(runtime, 'crom'));
  assert.throws(() => stateDir({ XDG_RUNTIME_DIR: runtime }), /is not a directory/, 'a link, even to a directory');
});

test('the state: written whole, private, and read back', () => {
  const dir = path.join(s.dir, 'rw');
  fs.mkdirSync(dir);
  assert.equal(readState(dir), null);
  writeState(dir, state());
  assert.deepEqual(readState(dir), state());
  assert.equal(fs.statSync(stateFile(dir)).mode & 0o777, 0o600);
  assert.deepEqual(fs.readdirSync(dir), ['manager.json']);
  assert.equal(loginUrl(state()), `http://127.0.0.1:7420/?token=${'t'.repeat(43)}`);
});

test('the state: anything that is not one is taken as none', () => {
  const dir = path.join(s.dir, 'bad');
  fs.mkdirSync(dir);
  const bad = (text: string) => {
    fs.writeFileSync(stateFile(dir), text);
    return readState(dir);
  };
  assert.equal(bad('not json'), null);
  assert.equal(bad('null'), null);
  assert.equal(bad('[]'), null);
  assert.equal(bad(JSON.stringify({ ...state(), version: 2 })), null);
  assert.equal(bad(JSON.stringify({ ...state(), instance: 'short' })), null);
  assert.equal(bad(JSON.stringify({ ...state(), pid: 0 })), null);
  assert.equal(bad(JSON.stringify({ ...state(), pid: 1.5 })), null);
  assert.equal(bad(JSON.stringify({ ...state(), port: 70000 })), null);
  assert.equal(bad(JSON.stringify({ ...state(), port: 0 })), null);
  assert.equal(bad(JSON.stringify({ ...state(), token: 'short' })), null);
  assert.equal(bad(JSON.stringify({ ...state(), host: 1 })), null);
  assert.equal(bad(JSON.stringify({ ...state(), url: null })), null);
  assert.equal(bad(JSON.stringify({ ...state(), started_ms: '1' })), null);
  assert.deepEqual(bad(JSON.stringify(state())), state());
});

test('the state: removed only by its own instance', () => {
  const dir = path.join(s.dir, 'rm');
  fs.mkdirSync(dir);
  writeState(dir, state());
  removeState(dir, 'cd'.repeat(16));
  assert.ok(readState(dir), 'another instance does not remove it');
  removeState(dir, state().instance);
  assert.equal(readState(dir), null);
  writeState(dir, state());
  removeState(dir, null);
  assert.equal(readState(dir), null);
  removeState(dir, null);
});

test('alive: this process is, a pid that does not exist is not', () => {
  assert.equal(alive(process.pid), true);
  assert.equal(alive(2 ** 22 + 12345), false);
  // pid 1 is another user's: it exists.
  assert.equal(alive(1), true);
});

test('ours: only a process with the instance in its command line', () => {
  const proc = path.join(s.dir, 'proc');
  const mine = state({ pid: process.pid });
  fs.mkdirSync(path.join(proc, String(process.pid)), { recursive: true });
  const cmdline = (args: string[]) => fs.writeFileSync(path.join(proc, String(process.pid), 'cmdline'), args.join('\0') + '\0');
  cmdline(['node', 'main.js', 'serve', '--instance', mine.instance]);
  assert.equal(isOurs(mine, proc), true);
  cmdline(['node', 'main.js', 'serve', '--instance', 'cd'.repeat(16)]);
  assert.equal(isOurs(mine, proc), false, 'a pid reused by another server');
  cmdline(['vim', mine.instance]);
  assert.equal(isOurs(mine, proc), false, 'the instance, but not after --instance');
  assert.equal(isOurs(state({ pid: 2 ** 22 + 12345 }), proc), false, 'not alive');
  assert.equal(isOurs(state({ pid: 1 }), proc), false, 'alive, without a cmdline in that /proc');
  // The real /proc: this test runner is not a server.
  assert.equal(isOurs(mine), false);
  // Without /proc at all (macOS), alive is what tells.
  assert.equal(isOurs(mine, path.join(s.dir, 'no-proc')), true);
});

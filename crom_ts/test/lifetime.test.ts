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

// Starting and stopping a program (D-129): init, ok, shutdown, why, and a CromError nobody
// catches. Each in a program of its own: the stop is of the whole process.

import { test } from 'node:test';
import assert = require('node:assert/strict');
import { spawnSync } from 'node:child_process';

function program(code: string): { status: number | null; stdout: string; stderr: string } {
  const done = spawnSync(process.execPath, ['-e', code], { env: process.env, encoding: 'utf8', timeout: 30000 });
  return { status: done.status, stdout: done.stdout, stderr: done.stderr };
}

test('a program goes on until asked, and says why', () => {
  const r = program(`
const crom = require('@crom/node');
crom.init();
console.log(crom.ok(), crom.why());
crom.shutdown('battery low');
crom.shutdown('another');
console.log(crom.ok(), JSON.stringify(crom.why()));
crom.clearShutdown();
console.log(crom.ok(), crom.why());
process.kill(process.pid, 'SIGINT');
const deadline = Date.now() + 5000;
while (crom.ok() && Date.now() < deadline) {}
console.log(JSON.stringify(crom.why()));
`);
  assert.equal(r.status, 0, r.stderr);
  assert.deepEqual(r.stdout.trim().split('\n'), [
    'true null',
    'false {"kind":"requested","signal":0,"text":"battery low"}',
    'true null',
    '{"kind":"signal","signal":2,"text":"SIGINT (Ctrl-C)"}',
  ]);
});

test('a CromError nobody catches is said in one line, and a try still gets it first', () => {
  const r = program(`
const crom = require('@crom/node');
crom.init();
try { crom.shutdown('a\\0b'); } catch (e) { console.log('caught first'); }
crom.shutdown('a\\0b');
`);
  assert.equal(r.status, 1);
  assert.equal(r.stdout, 'caught first\n');
  assert.equal(r.stderr, 'node: the reason contains a NUL character\n');
  const other = program(`require('@crom/node').init(); throw new TypeError('not ours');`);
  assert.equal(other.status, 1);
  assert(other.stderr.includes('TypeError: not ours'), other.stderr);
});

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

import * as path from 'node:path';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { DEFAULT_PORT, HELP, parse, parseDuration } from '../server/src/args';

const ID = '0123456789abcdef0123456789abcdef';

test('help: no command, help, --help and -h; its first line is the summary crom help shows', () => {
  for (const a of [[], ['help'], ['--help'], ['-h']]) assert.deepEqual(parse(a), { kind: 'help' });
  assert.throws(() => parse(['help', 'me']), /unknown argument: 'me'/);
  assert.match(HELP.split('\n')[0] as string, /^Crom Manager: /);
});

test('start: the default port is tried first, on this machine', () => {
  assert.deepEqual(parse(['start']), { kind: 'start', host: '127.0.0.1', port: DEFAULT_PORT, strict: false, system: null });
  assert.deepEqual(parse(['start', '--port', '8000']), { kind: 'start', host: '127.0.0.1', port: 8000, strict: true, system: null });
  assert.deepEqual(parse(['start', '--port', '0', '--host', '::1']), { kind: 'start', host: '::1', port: 0, strict: true, system: null });
  assert.deepEqual(parse(['start', '--host', 'localhost']), { kind: 'start', host: 'localhost', port: DEFAULT_PORT, strict: false, system: null });
});

test('start: refuses another machine, bad ports and wrong flags', () => {
  assert.throws(() => parse(['start', '--host', '0.0.0.0']), /only this machine.*ssh -L/);
  assert.throws(() => parse(['start', '--host', '192.168.1.2']), /only this machine/);
  assert.throws(() => parse(['start', '--port', '65536']), /not a port/);
  assert.throws(() => parse(['start', '--port', '-1']), /not a port/);
  assert.throws(() => parse(['start', '--port', '80a']), /not a port/);
  assert.throws(() => parse(['start', '--port']), /--port needs a value/);
  assert.throws(() => parse(['start', '--port', '1', '--port', '2']), /--port given twice/);
  assert.throws(() => parse(['start', '--open']), /unknown argument: '--open'/);
  assert.deepEqual(parse(['start', '--port', '65535']).kind, 'start');
});

test('start --system: the file it deploys, as a path from where it was typed', () => {
  const p = parse(['start', '--system', 'ws/crom.system.yaml']) as { system: string };
  assert.equal(p.system, path.resolve('ws/crom.system.yaml'));
  assert.equal((parse(['serve', '--instance', 'ab'.repeat(16), '--system', '/w/s.yaml']) as { system: string }).system, '/w/s.yaml');
  assert.throws(() => parse(['start', '--system', '']), /--system: a file/);
  assert.throws(() => parse(['start', '--system']), /--system needs a value/);
});

test('stop: 10 s by default, or the time given in any of its units', () => {
  assert.deepEqual(parse(['stop']), { kind: 'stop', timeoutMs: 10000 });
  assert.deepEqual(parse(['stop', '--timeout', '2.5']), { kind: 'stop', timeoutMs: 2500 });
  assert.deepEqual(parse(['stop', '--timeout', '300ms']), { kind: 'stop', timeoutMs: 300 });
  assert.deepEqual(parse(['stop', '--timeout', '1min']), { kind: 'stop', timeoutMs: 60000 });
  assert.throws(() => parse(['stop', '--timeout', 'soon']), /not a duration/);
  assert.throws(() => parse(['stop', '--timeout', '0']), /more than zero/);
  assert.throws(() => parse(['stop', '--json']), /unknown argument/);
});

test('durations', () => {
  assert.equal(parseDuration('3s'), 3000);
  assert.equal(parseDuration('0.5'), 500);
  assert.throws(() => parseDuration('1h'), /not a duration/);
  assert.throws(() => parseDuration(''), /not a duration/);
  assert.throws(() => parseDuration('0ms'), /more than zero/);
});

test('status: in words or as JSON', () => {
  assert.deepEqual(parse(['status']), { kind: 'status', json: false });
  assert.deepEqual(parse(['status', '--json']), { kind: 'status', json: true });
  assert.throws(() => parse(['status', '--json', '--json']), /given twice/);
  assert.throws(() => parse(['status', '--port', '1']), /unknown argument/);
});

test('serve: needs its instance; the port is strict only if start was given one', () => {
  assert.deepEqual(parse(['serve', '--instance', ID]), { kind: 'serve', instance: ID, host: '127.0.0.1', port: DEFAULT_PORT, strict: false, system: null });
  assert.deepEqual(parse(['serve', '--instance', ID, '--port', '9000']), { kind: 'serve', instance: ID, host: '127.0.0.1', port: 9000, strict: false, system: null });
  assert.deepEqual(parse(['serve', '--instance', ID, '--port', '9000', '--strict-port']).kind, 'serve');
  assert.equal((parse(['serve', '--instance', ID, '--strict-port']) as { strict: boolean }).strict, true);
  assert.throws(() => parse(['serve']), /needs --instance/);
  assert.throws(() => parse(['serve', '--instance', 'xyz']), /needs --instance/);
  assert.throws(() => parse(['serve', '--instance', ID.toUpperCase()]), /needs --instance/);
});

test('an unknown command says where the commands are', () => {
  assert.throws(() => parse(['restart']), /unknown command: 'restart' \(crom manager help says them\)/);
});

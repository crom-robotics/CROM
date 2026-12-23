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

import { test } from 'node:test';
import assert = require('node:assert/strict');
import { cookie, cookieName, hostAllowed, hosts, originAllowed, same, secret, Sessions } from '../server/src/auth';

test('a secret: 256 bits as base64url, never the same', () => {
  const a = secret();
  assert.match(a, /^[A-Za-z0-9_-]{43}$/);
  assert.notEqual(a, secret());
});

test('same: equal texts only, of any length', () => {
  assert.equal(same('abc', 'abc'), true);
  assert.equal(same('abc', 'abd'), false);
  assert.equal(same('abc', 'abcd'), false);
  assert.equal(same('', ''), true);
  assert.equal(same('ñ', 'n'), false);
});

test('Host: only the names of this machine with the port (no DNS rebinding)', () => {
  assert.deepEqual(hosts(7420), ['127.0.0.1:7420', 'localhost:7420', '[::1]:7420']);
  assert.equal(hostAllowed('127.0.0.1:7420', 7420), true);
  assert.equal(hostAllowed('LOCALHOST:7420', 7420), true);
  assert.equal(hostAllowed('[::1]:7420', 7420), true);
  assert.equal(hostAllowed('127.0.0.1:7421', 7420), false);
  assert.equal(hostAllowed('127.0.0.1', 7420), false);
  assert.equal(hostAllowed('evil.example:7420', 7420), false);
  assert.equal(hostAllowed(undefined, 7420), false);
});

test('Origin: a change only from a page of the server', () => {
  assert.equal(originAllowed('http://127.0.0.1:7420', 7420), true);
  assert.equal(originAllowed('http://localhost:7420', 7420), true);
  assert.equal(originAllowed('https://127.0.0.1:7420', 7420), false);
  assert.equal(originAllowed('http://127.0.0.1:7421', 7420), false);
  assert.equal(originAllowed('null', 7420), false);
  assert.equal(originAllowed(undefined, 7420), false);
});

test('cookies: the one named, among others', () => {
  assert.equal(cookieName(7420), 'crom_manager_7420');
  assert.equal(cookie('a=1; crom_manager_7420=xyz; b=2', 'crom_manager_7420'), 'xyz');
  assert.equal(cookie('crom_manager_7420=xyz', 'crom_manager_7421'), null);
  assert.equal(cookie('=x; broken; c=3', 'c'), '3');
  assert.equal(cookie(undefined, 'c'), null);
  assert.equal(cookie('c=a=b', 'c'), 'a=b');
});

test('sessions: opened, known, and the oldest dropped beyond the most', () => {
  const s = new Sessions(2);
  const a = s.create();
  const b = s.create();
  assert.equal(s.has(a), true);
  assert.equal(s.has(b), true);
  assert.equal(s.has('x'), false);
  assert.equal(s.has(null), false);
  const c = s.create();
  assert.equal(s.size, 2);
  assert.equal(s.has(a), false);
  assert.equal(s.has(c), true);
});

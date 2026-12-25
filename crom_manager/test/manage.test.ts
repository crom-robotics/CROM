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

// Managing from the pages (M4): what a page asks checked as data, the reads and the changes
// of the API, and what CROM refuses said with its reason.

import * as fs from 'node:fs';
import * as path from 'node:path';
import { after, test } from 'node:test';
import assert = require('node:assert/strict');
import { BadRequest } from '../server/src/rewire';
import { incidentOf, modeRequest, secondsOf, NotDone, paramsRequest, sinceOf, transitionRequest, typed, valueOf } from '../server/src/manage';
import { Manager } from '../server/src/server';
import { FakeRewirer, FakeSource, FakeSteward, later, request, scratch, until } from './helpers';
import { IDENTITY_HEADER, identityOf } from '../server/src/protocol';

const s = scratch('manage');
after(s.done);
const web = path.join(s.dir, 'web');
fs.mkdirSync(web, { recursive: true });
fs.writeFileSync(path.join(web, 'index.html'), '<!doctype html>');

async function manager(name: string, steward: FakeSteward): Promise<Manager> {
  const dir = path.join(s.dir, name);
  fs.mkdirSync(dir);
  const m = new Manager({
    instance: 'cd'.repeat(16),
    host: '127.0.0.1',
    port: 0,
    strict: true,
    dir,
    webRoot: web,
    env: {},
    source: new FakeSource().asSource(),
    rewirer: new FakeRewirer(),
    steward,
    switchDomain: async () => undefined,
    watch: { periodMs: 20 },
  });
  await m.start();
  return m;
}

async function login(m: Manager): Promise<string> {
  const a = await request(m.port, `/?token=${m.token}`);
  return ((a.headers['set-cookie'] as string[])[0] as string).split(';')[0] as string;
}

async function get(m: Manager, c: string, route: string) {
  const a = await request(m.port, route, { Cookie: c });
  return { status: a.status, value: JSON.parse(a.body) as Record<string, unknown> };
}

async function post(m: Manager, c: string, route: string, body: unknown) {
  const headers = { Cookie: c, Origin: `http://127.0.0.1:${m.port}`, 'Content-Type': 'application/json', [IDENTITY_HEADER]: identityOf(m.info()) };
  const a = await request(m.port, route, headers, 'POST', JSON.stringify(body));
  return { status: a.status, value: JSON.parse(a.body) as Record<string, unknown> };
}

const refused = (f: () => unknown, part: string) =>
  assert.throws(f, (e: unknown) => e instanceof BadRequest && e.message.includes(part), part);

test('a value is read as the type the node said, written as on a command line', () => {
  assert.equal(valueOf('true', 'bool', 'x'), true);
  assert.equal(valueOf(' false ', 'bool', 'x'), false);
  assert.equal(valueOf('-42', 'integer', 'x'), -42n);
  assert.equal(valueOf('12345678901234567890', 'integer', 'x'), 12345678901234567890n, 'beyond a double, exact');
  assert.equal(valueOf('2.5e3', 'double', 'x'), 2500);
  assert.equal(valueOf('.5', 'double', 'x'), 0.5);
  assert.equal(valueOf('3', 'double', 'x'), 3);
  assert.equal(valueOf(' with spaces ', 'string', 'x'), ' with spaces ', 'text as written');
  assert.deepEqual(valueOf('[1, 2,3]', 'integer_array', 'x'), [1n, 2n, 3n]);
  assert.deepEqual(valueOf('[0.5, 1]', 'double_array', 'x'), [0.5, 1]);
  assert.deepEqual(valueOf('[true,false]', 'bool_array', 'x'), [true, false]);
  assert.deepEqual(valueOf('[a, b]', 'string_array', 'x'), ['a', 'b']);
  assert.deepEqual(valueOf('[]', 'double_array', 'x'), []);
  for (const [raw, type, part] of [
    ['yes', 'bool', 'true or false'],
    ['1.5', 'integer', 'a whole number'],
    ['', 'integer', 'a whole number'],
    ['fast', 'double', 'a number'],
    ['NaN', 'double', 'a number'],
    ['1e', 'double', 'a number'],
    ['1, 2', 'double_array', 'a list'],
    ['[1, x]', 'integer_array', 'a whole number'],
    ['x', 'byte_array', 'not changed from here'],
    ['x', 'not set', 'not changed from here'],
    ['y'.repeat(1025), 'string', 'longer than 1024'],
  ] as const) {
    refused(() => valueOf(raw, type, 'p'), part);
  }
  refused(() => valueOf(5, 'double', 'p'), 'sent as text');
});

test('what a page asks is checked before CROM is asked', () => {
  assert.deepEqual(transitionRequest({ node: '/robot', transition: 'deactivate' }), { node: '/robot', transition: 'deactivate' });
  refused(() => transitionRequest({ node: '/robot', transition: 'explode' }), 'transition: one of configure');
  refused(() => transitionRequest({ node: '/a b', transition: 'activate' }), 'has a space');
  refused(() => transitionRequest([]), 'a JSON object');
  assert.deepEqual(modeRequest({ mode: 'safe', reason: 'the door is open' }), { mode: 'safe', reason: 'the door is open' });
  assert.deepEqual(modeRequest({ mode: 'safe' }), { mode: 'safe', reason: '' });
  refused(() => modeRequest({ mode: '' }), 'mode: a name');
  refused(() => modeRequest({ mode: 'safe', reason: 7 }), 'reason: a text');
  refused(() => modeRequest({ mode: 'safe', reason: 'a\u0000b' }), 'a control character');
  refused(() => modeRequest({ mode: 'safe', reason: 'r'.repeat(1025) }), 'longer than 1024');
  const r = paramsRequest({ node: '/robot', values: { rate: { type: 'double', value: '10' }, label: { type: 'string', value: 'hi' } } });
  assert.deepEqual(typed(r), { rate: 10, label: 'hi' });
  refused(() => paramsRequest({ node: '/robot', values: {} }), 'at least one');
  refused(() => paramsRequest({ node: '/robot', values: { rate: '10' } }), 'a JSON object');
  refused(() => paramsRequest({ node: '/robot', values: { rate: { value: '10' } } }), 'its type');
  refused(() => paramsRequest({ node: '/robot', values: { rate: { type: 'double', value: 'fast' } } }), 'rate: a number');
  const many = Object.fromEntries(Array.from({ length: 33 }, (_, i) => [`p${i}`, { type: 'string', value: '' }]));
  refused(() => paramsRequest({ node: '/robot', values: many }), 'at most 32');
  assert.equal(sinceOf(null), undefined);
  assert.equal(sinceOf(''), undefined);
  for (const ok of ['30s', '5min', '2h', '90', '1.5m', '500ms']) assert.equal(sinceOf(ok), ok);
  for (const bad of ['5x', '-1s', '1 h', 'soon', '9999999s']) refused(() => sinceOf(bad), 'since: a time back');
  assert.equal(secondsOf(null), '1s');
  assert.equal(secondsOf('30'), '30s');
  assert.equal(secondsOf('05'), '5s');
  for (const bad of ['0', '31', '1.5', '2s', '-1', '100']) refused(() => secondsOf(bad), 'seconds: a whole number from 1 to 30');
  assert.equal(incidentOf('20261223-101010-mark.crombox'), '20261223-101010-mark.crombox');
  for (const bad of [null, '', '../x', '/etc/passwd', '.hidden', 'a b', 'x'.repeat(129)]) refused(() => incidentOf(bad), 'name: an incident');
});

test('the pages read the life cycle, the parameters, the modes and what the domain kept', async () => {
  const steward = new FakeSteward();
  const m = await manager('reads', steward);
  try {
    const c = await login(m);
    for (const [route, asked] of [
      ['/api/v1/lifecycle', 'read lifecycle list undefined'],
      ['/api/v1/modes', 'read mode log undefined'],
      ['/api/v1/audit', 'read audit undefined'],
      ['/api/v1/audit?since=10min', 'read audit 10min'],
      ['/api/v1/blackbox?since=30s', 'read blackbox 30s'],
      ['/api/v1/blackbox/incidents', 'read blackbox incidents undefined'],
      ['/api/v1/blackbox/incident?name=a-mark.crombox', 'read blackbox show a-mark.crombox'],
      ['/api/v1/params?node=/robot', 'describe /robot'],
      ['/api/v1/traces/stats?seconds=2', 'read trace stats 2s'],
      ['/api/v1/traces/spans', 'read trace spans 1s'],
    ] as const) {
      const a = await get(m, c, route);
      assert.equal(a.status, 200, route);
      assert.equal(a.value['version'], 1);
      assert.equal(steward.asked.at(-1), asked);
    }
    // What is badly asked never reaches CROM.
    const before = steward.asked.length;
    for (const [route, part] of [
      ['/api/v1/audit?since=forever', 'since: a time back'],
      ['/api/v1/blackbox/incident?name=../../etc/passwd', 'name: an incident'],
      ['/api/v1/blackbox/incident', 'name: an incident'],
      ['/api/v1/params', 'node: a name'],
      ['/api/v1/traces/stats?seconds=60', 'seconds: a whole number'],
      ['/api/v1/params?node=a%20b', 'has a space'],
    ] as const) {
      const a = await get(m, c, route);
      assert.equal(a.status, 400, route);
      assert.match(String(a.value['error']), new RegExp(part.replace(/[.*+?^${}()|[\]\\]/g, '\\$&')));
    }
    assert.equal(steward.asked.length, before);
    // What CROM says it cannot read, said with its reason.
    steward.fail = new NotDone('/ghost has no parameters: nobody serves /ghost/list_parameters');
    assert.deepEqual(await get(m, c, '/api/v1/params?node=/ghost'), {
      status: 422,
      value: { version: 1, error: '/ghost has no parameters: nobody serves /ghost/list_parameters' },
    });
    steward.fail = Object.assign(new Error('no modes in this domain'), { status: 16 });
    assert.equal((await get(m, c, '/api/v1/modes')).status, 422, 'refused by CROM');
    // Without a session: nothing.
    assert.equal((await request(m.port, '/api/v1/audit')).status, 401);
  } finally {
    await m.close();
  }
  assert.equal(steward.closed, 1, 'what was made for the domain goes with the server');
});

test('the pages change the life cycle, the parameters and the mode, one at a time per component', async () => {
  const steward = new FakeSteward();
  const m = await manager('changes', steward);
  try {
    const c = await login(m);
    assert.deepEqual(await post(m, c, '/api/v1/lifecycle/transition', { node: '/robot', transition: 'deactivate' }), {
      status: 200,
      value: { version: 1, done: true },
    });
    const set = await post(m, c, '/api/v1/params/set', {
      node: '/robot',
      values: { rate: { type: 'double', value: '10' }, count: { type: 'integer', value: '3' } },
    });
    assert.equal(set.status, 200);
    assert.equal((await post(m, c, '/api/v1/mode/set', { mode: 'safe', reason: 'a test' })).status, 200);
    assert.deepEqual(steward.asked, ['transition /robot deactivate', 'set /robot {"rate":10,"count":"3n"}', 'mode safe a test']);
    // Badly asked: 400, and CROM never asked.
    assert.equal((await post(m, c, '/api/v1/lifecycle/transition', { node: '/robot', transition: 'fly' })).status, 400);
    assert.equal((await post(m, c, '/api/v1/params/set', { node: '/robot', values: { rate: { type: 'double', value: 'x' } } })).status, 400);
    assert.equal(steward.asked.length, 3);
    // Refused by CROM: 422 with its reason.
    steward.fail = new NotDone("/robot: parameter 'rate' must be between 1 and 50: 90 is not");
    const no = await post(m, c, '/api/v1/params/set', { node: '/robot', values: { rate: { type: 'double', value: '90' } } });
    assert.deepEqual(no, { status: 422, value: { version: 1, error: "/robot: parameter 'rate' must be between 1 and 50: 90 is not" } });
    steward.fail = null;
    // A change on a component while another runs: refused; on another component, made.
    const slow = later<void>();
    steward.transition = async (node, t) => {
      steward.asked.push(`transition ${node} ${t}`);
      if (node === '/robot') await slow.promise;
    };
    const first = post(m, c, '/api/v1/lifecycle/transition', { node: '/robot', transition: 'activate' });
    await until('the first one asked', () => steward.asked.at(-1) === 'transition /robot activate');
    const busy = await post(m, c, '/api/v1/params/set', { node: '/robot', values: { rate: { type: 'double', value: '5' } } });
    assert.deepEqual(busy, { status: 409, value: { version: 1, error: 'an operation on /robot is in progress: wait for it' } });
    assert.equal((await post(m, c, '/api/v1/lifecycle/transition', { node: '/arm', transition: 'activate' })).status, 200);
    slow.resolve();
    assert.equal((await first).status, 200);
    // A change only from the pages: without Origin, refused.
    const bare = await request(m.port, '/api/v1/mode/set', { Cookie: c, 'Content-Type': 'application/json' }, 'POST', '{"mode":"safe"}');
    assert.equal(bare.status, 403);
  } finally {
    await m.close();
  }
});

test('looking at another domain lets go of what was made for the one before', async () => {
  const steward = new FakeSteward();
  const m = await manager('domain', steward);
  try {
    const c = await login(m);
    assert.equal((await post(m, c, '/api/v1/domain', { domain: 9 })).status, 200);
    assert.equal(steward.closed, 1);
    assert.equal(m.domain, 9);
  } finally {
    await m.close();
  }
});

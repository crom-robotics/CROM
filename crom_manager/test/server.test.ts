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
import * as http from 'node:http';
import * as path from 'node:path';
import { after, test } from 'node:test';
import assert = require('node:assert/strict');
import { listen, Manager, MOST_CLIENTS, staticFile, version } from '../server/src/server';
import { readState } from '../server/src/state';
import { events, FakeRewirer, FakeSource, later, openEvents, PS, request, scratch, sleep, until } from './helpers';
import { IDENTITY_HEADER, identityOf } from '../server/src/protocol';

const s = scratch('server');
after(s.done);
const ID = 'ab'.repeat(16);

// Pages as Vite leaves them, and a secret beside them that must never be served.
const web = path.join(s.dir, 'web');
fs.mkdirSync(path.join(web, 'assets'), { recursive: true });
fs.writeFileSync(path.join(web, 'index.html'), '<!doctype html><title>Crom Manager</title>');
fs.writeFileSync(path.join(web, 'assets', 'index-1.js'), 'console.log(1)');
fs.writeFileSync(path.join(web, 'assets', 'index-1.css'), 'body{}');
fs.writeFileSync(path.join(web, 'icon.png'), 'png');
fs.writeFileSync(path.join(web, 'blob.bin'), 'bin');
fs.writeFileSync(path.join(s.dir, 'secret.txt'), 'TOP-SECRET-CONTENT');

// Never the real crom: a source and a rewirer the test drives.
async function manager(
  name: string,
  env: Record<string, string> = {},
  source = new FakeSource(),
  periodMs = 20,
  rewirer = new FakeRewirer(),
): Promise<Manager> {
  const dir = path.join(s.dir, name);
  fs.mkdirSync(dir);
  const m = new Manager({
    instance: ID,
    host: '127.0.0.1',
    port: 0,
    strict: true,
    dir,
    webRoot: web,
    env,
    source: source.asSource(),
    rewirer,
    watch: { periodMs },
  });
  await m.start();
  return m;
}

// A session as a browser gets it: the address with the token, then the cookie.
async function login(m: Manager): Promise<string> {
  const a = await request(m.port, `/?token=${m.token}`);
  assert.equal(a.status, 303);
  assert.equal(a.headers['location'], '/');
  const set = (a.headers['set-cookie'] as string[])[0] as string;
  assert.match(set, /HttpOnly; SameSite=Strict; Path=\//);
  return set.split(';')[0] as string;
}

test('the state is written on listening and removed on closing', async () => {
  const m = await manager('state');
  const st = readState(path.join(s.dir, 'state'));
  assert.ok(st);
  assert.equal(st.instance, ID);
  assert.equal(st.pid, process.pid);
  assert.equal(st.port, m.port);
  assert.equal(st.url, `http://127.0.0.1:${m.port}/`);
  assert.equal(st.token, m.token);
  await m.close();
  assert.equal(readState(path.join(s.dir, 'state')), null);
});

test('without the token or a session, nothing: not the page, not the API, not the files', async () => {
  const m = await manager('closed');
  try {
    for (const p of ['/', '/index.html', '/static/assets/index-1.js', '/api/v1/manager', '/api/v1/events', '/nothing']) {
      const a = await request(m.port, p);
      assert.equal(a.status, 401, p);
      assert.equal(a.headers['content-security-policy']?.toString().includes("default-src 'self'"), true);
    }
    const api = await request(m.port, '/api/v1/manager');
    assert.deepEqual(JSON.parse(api.body), { version: 1, error: 'open the address that crom manager start (or status) gives' });
    const page = await request(m.port, '/');
    assert.match(page.headers['content-type'] as string, /^text\/plain/);
    const wrong = await request(m.port, `/?token=${'x'.repeat(43)}`);
    assert.equal(wrong.status, 401);
    assert.match(wrong.body, /not the one of this Crom Manager/);
    const forged = await request(m.port, '/api/v1/manager', { Cookie: `crom_manager_${m.port}=made-up` });
    assert.equal(forged.status, 401);
    const bearer = await request(m.port, '/api/v1/manager', { Authorization: 'Bearer wrong' });
    assert.equal(bearer.status, 401);
  } finally {
    await m.close();
  }
});

test('the token opens a session, and the address is given again without it', async () => {
  const m = await manager('login');
  try {
    const c = await login(m);
    const kept = await request(m.port, `/?view=graph&token=${m.token}`);
    assert.equal(kept.headers['location'], '/?view=graph');
    const page = await request(m.port, '/', { Cookie: c });
    assert.equal(page.status, 200);
    assert.match(page.body, /<title>Crom Manager<\/title>/);
    assert.equal(page.headers['content-type'], 'text/html; charset=utf-8');
    assert.equal(page.headers['x-frame-options'], 'DENY');
    assert.equal(page.headers['referrer-policy'], 'no-referrer');
    assert.equal(page.headers['x-content-type-options'], 'nosniff');
    assert.equal((await request(m.port, '/index.html', { Cookie: c })).status, 200);
    // Another server's session (another port) is not one of this one.
    assert.equal((await request(m.port, '/', { Cookie: c.replace(`_${m.port}=`, '_1=') })).status, 401);
  } finally {
    await m.close();
  }
});

test('the files of the pages, with their types; nothing outside them', async () => {
  const m = await manager('files');
  try {
    const c = await login(m);
    const js = await request(m.port, '/static/assets/index-1.js', { Cookie: c });
    assert.equal(js.status, 200);
    assert.equal(js.body, 'console.log(1)');
    assert.equal(js.headers['content-type'], 'text/javascript; charset=utf-8');
    assert.equal((await request(m.port, '/static/assets/index-1.css', { Cookie: c })).headers['content-type'], 'text/css; charset=utf-8');
    assert.equal((await request(m.port, '/static/icon.png', { Cookie: c })).headers['content-type'], 'image/png');
    assert.equal((await request(m.port, '/static/blob.bin', { Cookie: c })).headers['content-type'], 'application/octet-stream');
    for (const p of ['/static/../secret.txt', '/static/%2e%2e/secret.txt', '/static/assets/../../secret.txt', '/static/', '/static/assets', '/static/none.js', '/static/%E0%A4%A', '/static//etc/passwd', '/static/a%00b']) {
      const a = await request(m.port, p, { Cookie: c });
      assert.equal(a.status, 404, p);
      assert.doesNotMatch(a.body, /TOP-SECRET/);
    }
    assert.equal((await request(m.port, '/api/v1/none', { Cookie: c })).status, 404);
  } finally {
    await m.close();
  }
});

test('staticFile: inside the pages only', () => {
  assert.equal(staticFile(web, '/static/icon.png'), path.join(web, 'icon.png'));
  assert.equal(staticFile(web, '/static/../secret.txt'), null);
  assert.equal(staticFile(web, '/static/%2e%2e%2fsecret.txt'), null);
  assert.equal(staticFile(web, '/static/assets'), null);
  assert.equal(staticFile(web, '/static/%zz'), null);
});

test('another name for the server (DNS rebinding) is refused, even with a session', async () => {
  const m = await manager('host');
  try {
    const c = await login(m);
    for (const host of ['evil.example', `evil.example:${m.port}`, '127.0.0.1:1']) {
      const a = await request(m.port, '/api/v1/manager', { Host: host, Cookie: c });
      assert.equal(a.status, 403, host);
    }
    assert.equal((await request(m.port, '/', { Host: `localhost:${m.port}`, Cookie: c })).status, 200);
    assert.equal((await request(m.port, '/', { Host: 'x' })).status, 403);
  } finally {
    await m.close();
  }
});

test('a change comes only from its own pages, with a session; nothing else is one', async () => {
  const m = await manager('change');
  try {
    const c = await login(m);
    const other = await request(m.port, '/api/v1/manager', { Cookie: c, Origin: 'http://evil.example' }, 'POST', '{}');
    assert.equal(other.status, 403);
    const none = await request(m.port, '/api/v1/manager', { Cookie: c }, 'POST', '{}');
    assert.equal(none.status, 403);
    const own = await request(m.port, '/api/v1/manager', { Cookie: c, Origin: `http://127.0.0.1:${m.port}` }, 'POST', '{}');
    assert.equal(own.status, 405);
    assert.equal(JSON.parse(own.body).error, 'POST /api/v1/manager: not a request of Crom Manager');
    // From its pages, but without a session: refused before anything is read.
    const origin = { Origin: `http://127.0.0.1:${m.port}`, 'Content-Type': 'application/json' };
    const nobody = await request(m.port, '/api/v1/remap/check', origin, 'POST', '{"node":"/x","rules":{"/a":"/b"}}');
    assert.equal(nobody.status, 401);
    assert.equal((await request(m.port, '/api/v1/ports')).status, 401);
  } finally {
    await m.close();
  }
});

// A POST of a page of this server: its session, its Origin, JSON.
async function post(m: Manager, c: string, route: string, body: unknown, extra: Record<string, string> = {}) {
  const headers = { Cookie: c, Origin: `http://127.0.0.1:${m.port}`, 'Content-Type': 'application/json', [IDENTITY_HEADER]: identityOf(m.info()), ...extra };
  const a = await request(m.port, route, headers, 'POST', typeof body === 'string' ? body : JSON.stringify(body));
  return { status: a.status, value: JSON.parse(a.body) as Record<string, unknown> };
}

test('rewiring from the pages: ports, check, apply and reset, as CROM answers them', async () => {
  const w = new FakeRewirer();
  const m = await manager('rewire', {}, new FakeSource(), 20, w);
  try {
    const c = await login(m);
    const ports = JSON.parse((await request(m.port, '/api/v1/ports', { Cookie: c })).body);
    assert.equal(ports.version, 1);
    assert.equal(ports.components[0].ports[0].declared, '/a');
    const checked = await post(m, c, '/api/v1/remap/check', { node: 'here:/listener', rules: { '/a': '/b' }, when_ready_s: 1.5 });
    assert.deepEqual(checked, {
      status: 200,
      value: { version: 1, node: 'here:/listener', done: false, rules: [{ kind: 'in', port: '/a', before: '/a', now: '/b' }] },
    });
    const applied = await post(m, c, '/api/v1/remap/apply', { node: '/listener', rules: { '/a': '/b' }, timeout_s: 2 });
    assert.equal(applied.value['done'], true);
    const reset = await post(m, c, '/api/v1/remap/reset', { node: '/listener' });
    assert.deepEqual((reset.value['rules'] as { now: string }[])[0]?.now, '/a');
    assert.deepEqual(w.asked, [
      'ports',
      'check here:/listener {"/a":"/b"} 1.5',
      'remap /listener {"/a":"/b"} undefined 2',
      'reset /listener undefined',
    ]);
  } finally {
    await m.close();
  }
});

test('what a page sends is checked as data before CROM is asked anything', async () => {
  const w = new FakeRewirer();
  const m = await manager('badly', {}, new FakeSource(), 20, w);
  try {
    const c = await login(m);
    const route = '/api/v1/remap/apply';
    const many = Object.fromEntries(Array.from({ length: 33 }, (_, i) => [`/p${i}`, '/t']));
    for (const [body, part] of [
      ['not json', 'the body is not JSON'],
      ['[1]', 'a JSON object is expected'],
      [{ rules: { '/a': '/b' } }, 'node: a name is expected'],
      [{ node: '', rules: { '/a': '/b' } }, 'node: a name is expected'],
      [{ node: 'x'.repeat(257), rules: { '/a': '/b' } }, 'longer than 256 characters'],
      [{ node: '/a b', rules: { '/a': '/b' } }, "node: '/a b' has a space or a control character"],
      [{ node: '/a\u0001', rules: { '/a': '/b' } }, 'a control character'],
      [{ node: '/l', rules: {} }, 'rules: at least one'],
      [{ node: '/l', rules: [] }, 'a JSON object is expected'],
      [{ node: '/l', rules: many }, 'rules: at most 32'],
      [{ node: '/l', rules: { '/a': 7 } }, 'the topic of /a: a name is expected'],
      [{ node: '/l', rules: { '/a': '/b' }, when_ready_s: 0 }, 'when_ready_s: a number of seconds'],
      [{ node: '/l', rules: { '/a': '/b' }, timeout_s: 61 }, 'timeout_s: a number of seconds'],
      [{ node: '/l', rules: { '/a': '/b' }, timeout_s: '2' }, 'timeout_s: a number of seconds'],
    ] as [unknown, string][]) {
      const a = await post(m, c, route, body);
      assert.equal(a.status, 400, JSON.stringify(body));
      assert.match(a.value['error'] as string, new RegExp(part.replace(/[()[\]]/g, '.')), JSON.stringify(body));
    }
    const reset = await post(m, c, '/api/v1/remap/reset', { node: 7 });
    assert.equal(reset.status, 400);
    const type = await post(m, c, route, { node: '/l', rules: { '/a': '/b' } }, { 'Content-Type': 'text/plain' });
    assert.equal(type.status, 415);
    const big = await post(m, c, route, { node: '/l', rules: { '/a': '/b' }, pad: 'x'.repeat(17 * 1024) });
    assert.equal(big.status, 413);
    assert.deepEqual(w.asked, [], 'CROM was asked nothing');
  } finally {
    await m.close();
  }
});

test('what CROM refuses is said with its reason, each kind with its status', async () => {
  const w = new FakeRewirer();
  const m = await manager('refused', {}, new FakeSource(), 20, w);
  try {
    const c = await login(m);
    for (const [status, http] of [[1, 400], [2, 422], [4, 422], [5, 422], [12, 409], [14, 409], [9, 502]]) {
      w.answer = async () => {
        throw Object.assign(new Error(`refused with ${status}`), { status });
      };
      const a = await post(m, c, '/api/v1/remap/check', { node: '/l', rules: { '/a': '/b' } });
      assert.deepEqual(a, { status: http, value: { version: 1, error: `refused with ${status}` } }, String(status));
    }
    w.answer = async () => {
      throw new Error('broken');
    };
    assert.equal((await post(m, c, '/api/v1/remap/reset', { node: '/l' })).status, 500);
    w.ports = async () => {
      throw Object.assign(new Error('no cromd'), { status: 9 });
    };
    const ports = await request(m.port, '/api/v1/ports', { Cookie: c });
    assert.deepEqual([ports.status, JSON.parse(ports.body)], [502, { version: 1, error: 'no cromd' }]);
  } finally {
    await m.close();
  }
});

test('one change at a time on a component, named with its machine or not; others go on', async () => {
  const w = new FakeRewirer();
  const pending = later<unknown>();
  w.answer = async (op, node) => (node.endsWith('/slow') && op !== 'check' ? pending.promise : []);
  const m = await manager('busy', {}, new FakeSource(), 20, w);
  try {
    const c = await login(m);
    const first = post(m, c, '/api/v1/remap/apply', { node: '/slow', rules: { '/a': '/b' } });
    await until('the first one asked', () => w.asked.length === 1);
    assert.equal(m.operations.inProgress, 1);
    const again = await post(m, c, '/api/v1/remap/reset', { node: 'robot:/slow' });
    assert.deepEqual(again, { status: 409, value: { version: 1, error: 'an operation on /slow is in progress: wait for it' } });
    // A check changes nothing: it goes on; another component too.
    assert.equal((await post(m, c, '/api/v1/remap/check', { node: '/slow', rules: { '/a': '/c' } })).status, 200);
    assert.equal((await post(m, c, '/api/v1/remap/apply', { node: '/other', rules: { '/a': '/c' } })).status, 200);
    pending.resolve([{ kind: 'in', port: '/a', before: '/a', now: '/b' }]);
    assert.equal((await first).status, 200);
    assert.equal(m.operations.inProgress, 0);
    assert.equal((await post(m, c, '/api/v1/remap/reset', { node: '/slow' })).status, 200, 'free again');
  } finally {
    await m.close();
  }
});

test('the API says what the server is, never its token; a bearer token also opens it', async () => {
  const m = await manager('api', { ROS_DOMAIN_ID: '7' });
  try {
    const c = await login(m);
    const a = await request(m.port, '/api/v1/manager', { Cookie: c });
    assert.equal(a.status, 200);
    assert.equal(a.headers['cache-control'], 'no-store');
    const info = JSON.parse(a.body);
    assert.deepEqual(Object.keys(info).sort(), ['domain', 'fixed_dir', 'instance', 'manager', 'node', 'pid', 'started_ms', 'system', 'version']);
    assert.equal(info.domain, 7);
    assert.equal(info.fixed_dir, null);
    assert.equal(info.instance, ID);
    assert.equal(info.node, process.version);
    assert.doesNotMatch(a.body, new RegExp(m.token));
    const b = await request(m.port, '/api/v1/manager', { Authorization: `Bearer ${m.token}` });
    assert.equal(b.status, 200);
    assert.equal(b.headers['set-cookie'], undefined, 'a program gets no session');
  } finally {
    await m.close();
  }
  const n = await manager('api-none');
  try {
    assert.equal(n.info().domain, 0, 'ROS_DOMAIN_ID not set: domain 0, as the core takes it');
  } finally {
    await n.close();
  }
});

test('the events: who the server is at once; at most a few pages; the heartbeat only while one listens', async () => {
  const m = await manager('events');
  try {
    const c = await login(m);
    assert.equal(m.heartbeatRunning, false);
    const e = await events(m.port, c, '\n\n');
    assert.equal(e.status, 200);
    assert.match(e.text, /^retry: 2000\nevent: manager\ndata: \{"version":1,/);
    // Closed by the page: no client left, nothing running.
    for (let i = 0; i < 50 && m.clientCount > 0; i++) await sleep(10);
    assert.equal(m.clientCount, 0);
    assert.equal(m.heartbeatRunning, false);
    // Pages kept open up to the most; one more is refused.
    const open: http.ServerResponse[] = [];
    const reqs: { destroy(): void }[] = [];
    for (let i = 0; i < MOST_CLIENTS; i++) {
      await new Promise<void>((resolve) => {
        const r = http.request({ host: '127.0.0.1', port: m.port, path: '/api/v1/events', headers: { Host: `127.0.0.1:${m.port}`, Cookie: c } }, (res) => {
          res.on('data', () => resolve());
          open.push(res as unknown as http.ServerResponse);
        });
        reqs.push(r);
        r.end();
      });
    }
    assert.equal(m.clientCount, MOST_CLIENTS);
    assert.equal(m.heartbeatRunning, true);
    const refused = await request(m.port, '/api/v1/events', { Cookie: c });
    assert.equal(refused.status, 503);
    assert.match(JSON.parse(refused.body).error, /already 16 pages open/);
    for (const r of reqs) r.destroy();
  } finally {
    await m.close();
  }
  assert.equal(m.clientCount, 0);
  assert.equal(m.heartbeatRunning, false);
});

test('listen: the port asked, another free one if taken, none if strict', async () => {
  const taken = http.createServer(() => undefined);
  const port = await listen(taken, '127.0.0.1', 0, true);
  try {
    const loose = http.createServer(() => undefined);
    const got = await listen(loose, 'localhost', port, false);
    assert.notEqual(got, port);
    await new Promise((r) => loose.close(r));
    const strict = http.createServer(() => undefined);
    await assert.rejects(listen(strict, '127.0.0.1', port, true), { code: 'EADDRINUSE' });
  } finally {
    await new Promise((r) => taken.close(r));
  }
});

test('the version: from version.json beside the server, or unknown', () => {
  const dir = path.join(s.dir, 'version');
  fs.mkdirSync(dir);
  assert.equal(version(dir), 'unknown');
  fs.writeFileSync(path.join(dir, 'version.json'), '"1.2.3"');
  assert.equal(version(dir), '1.2.3');
  fs.writeFileSync(path.join(dir, 'version.json'), '{"v":1}');
  assert.equal(version(dir), 'unknown');
});

test('the system is looked at only while a page listens; a new page gets what is known at once', async () => {
  const r = new FakeSource();
  const m = await manager('watch', {}, r, 50);
  try {
    const c = await login(m);
    const idle = JSON.parse((await request(m.port, '/api/v1/system', { Cookie: c })).body);
    assert.deepEqual(idle, { version: 1, watching: false, ps: null, top: null, graph: null, 'graph-all': null, usage: null });
    assert.equal(r.psCalls, 0, 'nothing looked at for nobody');
    const page = await openEvents(m.port, c);
    await until('a look of ps', () => page.text().includes('"command":"ps"'));
    assert.equal(m.watching, true);
    await until('a look of top', () => page.text().includes('"command":"top"'));
    await until('a look of graph', () => page.text().includes('"command":"graph"'));
    const now = JSON.parse((await request(m.port, '/api/v1/system', { Cookie: c })).body);
    assert.equal(now.watching, true);
    assert.equal(now.ps.answer.daemon, true);
    assert.deepEqual(now.top.answer.topics, []);
    assert.deepEqual(now.graph.answer.boxes, []);
    // A second page: the looks already taken, right after who the server is.
    const second = await events(m.port, c, '"command":"graph"');
    assert.match(
      second.text,
      /event: manager\n[^\n]*\n\nevent: sample\ndata: \{"version":1,"command":"ps"[^\n]*\n\nevent: sample\ndata: \{"version":1,"command":"top"[^\n]*\n\nevent: sample\ndata: \{"version":1,"command":"graph"/,
    );
    page.close();
    await until('nobody left', () => m.clientCount === 0);
    assert.equal(m.watching, false);
    await until('its watches closed', () => r.closed === 2);
    const after = JSON.parse((await request(m.port, '/api/v1/system', { Cookie: c })).body);
    assert.equal(after.watching, false);
    assert.ok(after.ps, 'the last looks are kept, with their time');
  } finally {
    await m.close();
  }
});

test('what the system costs goes only to the pages that show the Dashboard, while one does', async () => {
  const r = new FakeSource();
  let asked = 0;
  r.usage = async () => {
    asked++;
    return { version: 1, machines: [], silent: [] };
  };
  const m = await manager('usage', {}, r, 20);
  try {
    const c = await login(m);
    const plain = await openEvents(m.port, c);
    await sleep(60);
    assert.equal(asked, 0, 'nothing read for a page that does not show it');
    const shown = await openEvents(m.port, c, '?usage=1');
    await until('what the system costs', () => shown.text().includes('"command":"usage"'));
    assert(!plain.text().includes('"command":"usage"'), 'not to a page that did not ask');
    const late = await events(m.port, c, '"command":"usage"', '?usage=1');
    assert.match(late.text, /"command":"usage"/);
    shown.close();
    await until('no page shows it', () => m.clientCount === 1);
    await sleep(30);
    const n = asked;
    await sleep(60);
    assert.equal(asked, n, 'no more once nobody shows it');
    plain.close();
  } finally {
    await m.close();
  }
});

test('the map with every topic goes only to the pages that ask for it, while one does', async () => {
  const r = new FakeSource();
  const m = await manager('all', {}, r, 20);
  try {
    const c = await login(m);
    const plain = await openEvents(m.port, c);
    const all = await openEvents(m.port, c, '?all=1');
    await until('the map with every topic', () => all.text().includes('"command":"graph-all"'));
    await sleep(60);
    assert(!plain.text().includes('"command":"graph-all"'), 'not to a page that did not ask');
    // A new page that asks gets the last one at once.
    const late = await events(m.port, c, '"command":"graph-all"', '?all=1');
    assert.match(late.text, /"command":"graph-all"/);
    all.close();
    await until('no page asks', () => m.clientCount === 1);
    const closed = r.closed;
    await sleep(60);
    assert(r.closed >= closed);
    plain.close();
  } finally {
    await m.close();
  }
});

test('a page far behind in reading misses looks; the others do not wait for it', async () => {
  const r = new FakeSource();
  const big = { ...PS, pad: 'x'.repeat(512 * 1024) };
  r.ps = async () => big;
  const m = await manager('behind', {}, r, 1);
  try {
    const c = await login(m);
    const slow = await openEvents(m.port, c);
    slow.pause();
    await until('looks dropped for the slow page', () => m.dropped > 0, 10000);
    slow.close();
  } finally {
    await m.close();
  }
  assert.equal(m.watching, false);
});

test('a change acts only on the identity the page confirmed: none, another server or another domain is 409', async () => {
  const w = new FakeRewirer();
  const m = await manager('identity', {}, new FakeSource(), 20, w);
  try {
    const c = await login(m);
    const body = { node: 'here:/listener', rules: { '/a': '/b' } };
    const info = m.info();
    const wrong = [
      ['none', undefined],
      ['another server', identityOf({ ...info, pid: info.pid + 1 })],
      ['started again', identityOf({ ...info, started_ms: info.started_ms + 1 })],
      ['another domain', identityOf({ ...info, domain: info.domain + 1 })],
      ['another instance', identityOf({ ...info, instance: '0f'.repeat(16) })],
    ] as const;
    for (const [what, id] of wrong) {
      const headers: Record<string, string> = { Cookie: c, Origin: `http://127.0.0.1:${m.port}`, 'Content-Type': 'application/json' };
      if (id !== undefined) headers[IDENTITY_HEADER] = id;
      const a = await request(m.port, '/api/v1/remap/apply', headers, 'POST', JSON.stringify(body));
      assert.equal(a.status, 409, what);
      assert.match(JSON.parse(a.body).error, /the page confirmed another Crom Manager or domain/, what);
    }
    assert.equal(w.asked.length, 0, 'nothing was asked of CROM');
    // The one it serves: done.
    assert.equal((await post(m, c, '/api/v1/remap/check', body)).status, 200);
  } finally {
    await m.close();
  }
});

test('another domain from the pages: every page told, what was said forgotten, looked at again there', async () => {
  const r = new FakeSource();
  const env: Record<string, string | undefined> = { ROS_DOMAIN_ID: '3' };
  const switched: number[] = [];
  const dir = path.join(s.dir, 'domain');
  fs.mkdirSync(dir);
  const m = new Manager({
    instance: ID, host: '127.0.0.1', port: 0, strict: true, dir, webRoot: web, env,
    source: r.asSource(), rewirer: new FakeRewirer(), watch: { periodMs: 20 },
    switchDomain: async (d) => void switched.push(d),
  });
  await m.start();
  try {
    const c = await login(m);
    const page = await openEvents(m.port, c);
    await until('a look of ps', () => page.text().includes('"command":"ps"'));
    for (const bad of [{}, { domain: -1 }, { domain: 233 }, { domain: 1.5 }, { domain: '4' }]) {
      assert.equal((await post(m, c, '/api/v1/domain', bad)).status, 400, JSON.stringify(bad));
    }
    // The same one: nothing done.
    assert.equal((await post(m, c, '/api/v1/domain', { domain: 3 })).status, 200);
    assert.deepEqual(switched, []);
    const before = identityOf(m.info());
    const answer = await post(m, c, '/api/v1/domain', { domain: 63 });
    assert.equal(answer.status, 200);
    assert.equal(answer.value['domain'], 63);
    // A change sent for the identity confirmed before (domain 3) is refused: 409, nothing done.
    const stale = await post(m, c, '/api/v1/domain', { domain: 4 }, { [IDENTITY_HEADER]: before });
    assert.equal(stale.status, 409);
    assert.match(String(stale.value['error']), /the page confirmed another Crom Manager or domain .*domain 3.*domain 63/);
    assert.equal(env['ROS_DOMAIN_ID'], '63');
    assert.deepEqual(switched, [63]);
    assert.equal(env['ROS_DOMAIN_ID'], '63');
    await until('the page told', () => page.text().includes('"domain":63'));
    assert.equal(m.watching, true, 'looked at again');
    // While a change runs, or where CROM_SHM_DIR fixes it: refused.
    const busy = new FakeRewirer();
    const pending = later<unknown>();
    busy.answer = async () => pending.promise;
    page.close();
  } finally {
    await m.close();
  }
  const fixed = await manager('fixed', { ROS_DOMAIN_ID: '1', CROM_SHM_DIR: '/dev/shm/mine' });
  try {
    const c = await login(fixed);
    assert.equal(fixed.info().fixed_dir, '/dev/shm/mine');
    const refused = await post(fixed, c, '/api/v1/domain', { domain: 2 });
    assert.equal(refused.status, 409);
    assert.match(refused.value['error'] as string, /fixed by CROM_SHM_DIR=\/dev\/shm\/mine/);
  } finally {
    await fixed.close();
  }
  const w = new FakeRewirer();
  const pending = later<unknown>();
  w.answer = async () => pending.promise;
  const held = await manager('held', { ROS_DOMAIN_ID: '1' }, new FakeSource(), 20, w);
  try {
    const c = await login(held);
    const remap = post(held, c, '/api/v1/remap/apply', { node: '/l', rules: { '/a': '/b' } });
    await until('the remap asked', () => w.asked.length === 1);
    const refused = await post(held, c, '/api/v1/domain', { domain: 2 });
    assert.deepEqual(refused, { status: 409, value: { version: 1, error: 'a change is in progress: wait for it' } });
    pending.resolve([]);
    await remap;
  } finally {
    await held.close();
  }
});

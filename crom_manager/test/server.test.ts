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
import { events, FakeRunner, GRAPH, openEvents, PS, request, scratch, sleep, TOP, until } from './helpers';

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

// Never the real crom: a runner the test drives.
async function manager(name: string, env: Record<string, string> = {}, runner = new FakeRunner(), periodMs = 20): Promise<Manager> {
  const dir = path.join(s.dir, name);
  fs.mkdirSync(dir);
  const m = new Manager({ instance: ID, host: '127.0.0.1', port: 0, strict: true, dir, webRoot: web, env, runner, watch: { periodMs } });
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

test('a change comes only from its own pages, and there is none yet', async () => {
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
  } finally {
    await m.close();
  }
});

test('the API says what the server is, never its token; a bearer token also opens it', async () => {
  const m = await manager('api', { CROM_DOMAIN: '7' });
  try {
    const c = await login(m);
    const a = await request(m.port, '/api/v1/manager', { Cookie: c });
    assert.equal(a.status, 200);
    assert.equal(a.headers['cache-control'], 'no-store');
    const info = JSON.parse(a.body);
    assert.deepEqual(Object.keys(info).sort(), ['domain', 'instance', 'manager', 'node', 'pid', 'started_ms', 'version']);
    assert.equal(info.domain, '7');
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
    assert.equal(n.info().domain, null);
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
  const r = new FakeRunner();
  const m = await manager('watch', {}, r, 1000);
  try {
    const c = await login(m);
    const idle = JSON.parse((await request(m.port, '/api/v1/system', { Cookie: c })).body);
    assert.deepEqual(idle, { version: 1, watching: false, ps: null, top: null, graph: null });
    assert.equal(r.psCalls, 0, 'nothing looked at for nobody');
    const page = await openEvents(m.port, c);
    await until('a look of ps', () => page.text().includes('"command":"ps"'));
    assert.equal(m.watching, true);
    r.top.line(TOP);
    await until('a look of top', () => page.text().includes('"command":"top"'));
    r.graph.line(GRAPH);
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
    assert.equal(r.top.stopped, true);
    assert.equal(r.graph.stopped, true);
    const after = JSON.parse((await request(m.port, '/api/v1/system', { Cookie: c })).body);
    assert.equal(after.watching, false);
    assert.ok(after.ps, 'the last looks are kept, with their time');
  } finally {
    await m.close();
  }
});

test('a page far behind in reading misses looks; the others do not wait for it', async () => {
  const r = new FakeRunner();
  const big = PS.replace('"silent":[]', `"silent":[],"pad":"${'x'.repeat(512 * 1024)}"`);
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

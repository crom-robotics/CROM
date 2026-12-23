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

// The server of Crom Manager: the pages, the API and the events, only for its sessions.

import * as fs from 'node:fs';
import * as http from 'node:http';
import * as path from 'node:path';
import type { AddressInfo } from 'node:net';
import { cookie, cookieName, hostAllowed, originAllowed, same, secret, Sessions } from './auth';
import { removeState, State, writeState } from './state';
import type { Where } from './args';
import type { ManagerInfo, Sample, SystemAnswer } from './protocol';
import { cromRunner, Runner, WatchOptions, Watcher } from './watch';

/** The browsers kept informed at once; one more is refused. */
export const MOST_CLIENTS = 16;
/** A comment on the events every so often, so that a dead connection is noticed. */
export const HEARTBEAT_MS = 15000;
/** A page this far behind in reading misses looks (each one is whole: the next replaces it). */
export const MOST_BEHIND_BYTES = 1024 * 1024;

const TYPES: Record<string, string> = {
  '.html': 'text/html; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.png': 'image/png',
  '.svg': 'image/svg+xml',
};

// Every answer: nothing from elsewhere, not in a frame, the token never sent on as Referer.
const SECURITY: Record<string, string> = {
  'Content-Security-Policy':
    "default-src 'self'; img-src 'self' data:; style-src 'self'; script-src 'self'; connect-src 'self'; " +
    "frame-ancestors 'none'; base-uri 'none'; form-action 'self'",
  'X-Content-Type-Options': 'nosniff',
  'X-Frame-Options': 'DENY',
  'Referrer-Policy': 'no-referrer',
  'Cross-Origin-Opener-Policy': 'same-origin',
  'Cross-Origin-Resource-Policy': 'same-origin',
};

/** The version of the package, written by the build beside the server. */
export function version(dir = __dirname): string {
  try {
    const v: unknown = JSON.parse(fs.readFileSync(path.join(dir, 'version.json'), 'utf8'));
    return typeof v === 'string' ? v : 'unknown';
  } catch {
    return 'unknown';
  }
}

export type { ManagerInfo } from './protocol';

export interface Options extends Where {
  instance: string;
  /** Where its state is written (`stateDir`). */
  dir: string;
  /** The pages as Vite builds them: index.html, assets/, and what public/ has. */
  webRoot: string;
  env?: Record<string, string | undefined>;
  /** How the system is looked at (`crom` by default). */
  runner?: Runner;
  watch?: WatchOptions;
}

/** Listens on the port, or on a free one if it is taken and not strict; says the port. */
export function listen(server: http.Server, host: string, port: number, strict: boolean): Promise<number> {
  const bind = host === 'localhost' ? '127.0.0.1' : host;
  return new Promise((resolve, reject) => {
    const attempt = (p: number, fallback: boolean) => {
      const failed = (e: Error & { code?: string }) => {
        server.removeListener('listening', listening);
        if (e.code === 'EADDRINUSE' && fallback) attempt(0, false);
        else reject(e);
      };
      const listening = () => {
        server.removeListener('error', failed);
        resolve((server.address() as AddressInfo).port);
      };
      server.once('error', failed);
      server.once('listening', listening);
      server.listen(p, bind);
    };
    attempt(port, !strict && port !== 0);
  });
}

/** The file of the pages that /static/<file> names, or null (outside them, or not there). */
export function staticFile(root: string, urlPath: string): string | null {
  let relative: string;
  try {
    relative = decodeURIComponent(urlPath.slice('/static/'.length));
  } catch {
    return null;
  }
  if (relative.includes('\0') || relative.split('/').some((p) => p === '..' || p === '')) return null;
  const base = path.resolve(root);
  const file = path.resolve(base, relative);
  if (!file.startsWith(base + path.sep)) return null;
  try {
    return fs.statSync(file).isFile() ? file : null;
  } catch {
    return null;
  }
}

export class Manager {
  readonly sessions = new Sessions();
  readonly token = secret();
  readonly startedMs = Date.now();
  private readonly server: http.Server;
  private readonly clients = new Set<http.ServerResponse>();
  private heartbeat: { unref(): void } | null = null;
  private stateWritten = false;
  private readonly watcher: Watcher;
  /** Looks not sent to a page that was behind in reading. */
  dropped = 0;
  port = 0;

  constructor(private readonly options: Options) {
    this.server = http.createServer((req, res) => this.handle(req, res));
    // A failing connection is the client's: it never takes the server down.
    this.server.on('error', (e) => console.error(`crom manager: ${e.message}`));
    this.watcher = new Watcher(options.runner ?? cromRunner(options.env ?? process.env), (sample) => this.broadcast(sample), options.watch);
  }

  /** Listens and writes its state: from then on `status` finds it. */
  async start(): Promise<State> {
    const o = this.options;
    this.port = await listen(this.server, o.host, o.port, o.strict);
    const urlHost = o.host === '::1' ? '[::1]' : o.host === 'localhost' ? '127.0.0.1' : o.host;
    const state: State = {
      version: 1,
      instance: o.instance,
      pid: process.pid,
      host: o.host,
      port: this.port,
      url: `http://${urlHost}:${this.port}/`,
      token: this.token,
      started_ms: this.startedMs,
    };
    writeState(o.dir, state);
    this.stateWritten = true;
    return state;
  }

  /** Stops listening, closes the browsers' connections and removes its state. */
  close(): Promise<void> {
    if (this.stateWritten) removeState(this.options.dir, this.options.instance);
    this.watcher.stop();
    for (const c of this.clients) c.end();
    this.clients.clear();
    this.stopHeartbeat();
    return new Promise((resolve) => {
      this.server.close(() => resolve());
      this.server.closeAllConnections?.();
    });
  }

  info(): ManagerInfo {
    return {
      version: 1,
      manager: version(),
      instance: this.options.instance,
      pid: process.pid,
      started_ms: this.startedMs,
      node: process.version,
      domain: (this.options.env ?? process.env)['CROM_DOMAIN'] ?? null,
    };
  }

  /** What the system looked like last, and whether it is being looked at. */
  system(): SystemAnswer {
    const w = this.watcher;
    return { version: 1, watching: w.watching, ps: w.last('ps'), top: w.last('top'), graph: w.last('graph') };
  }

  get watching(): boolean {
    return this.watcher.watching;
  }

  // A look to every page; one far behind in reading skips it (the next one replaces it).
  private broadcast(sample: Sample) {
    const text = `event: sample\ndata: ${JSON.stringify(sample)}\n\n`;
    for (const c of this.clients) {
      if (c.writableLength > MOST_BEHIND_BYTES) this.dropped++;
      else c.write(text);
    }
  }

  get clientCount(): number {
    return this.clients.size;
  }

  private send(res: http.ServerResponse, status: number, type: string, body: string | Uint8Array, extra: Record<string, string> = {}) {
    res.writeHead(status, { ...SECURITY, 'Content-Type': type, 'Cache-Control': 'no-store', ...extra });
    res.end(body);
  }

  private json(res: http.ServerResponse, status: number, value: unknown) {
    this.send(res, status, TYPES['.json'] as string, JSON.stringify(value));
  }

  private refuse(res: http.ServerResponse, status: number, why: string, api: boolean) {
    if (api) this.json(res, status, { version: 1, error: why });
    else this.send(res, status, 'text/plain; charset=utf-8', `${why}\n`);
  }

  private handle(req: http.IncomingMessage, res: http.ServerResponse) {
    const url = new URL(req.url ?? '/', 'http://x');
    const api = url.pathname.startsWith('/api/');
    if (!hostAllowed(req.headers['host'] as string | undefined, this.port)) {
      return this.refuse(res, 403, 'Crom Manager answers only at its own address', api);
    }
    const method = req.method ?? 'GET';
    if (method !== 'GET' && method !== 'HEAD') {
      req.resume();
      if (!originAllowed(req.headers['origin'] as string | undefined, this.port)) {
        return this.refuse(res, 403, 'a change is only taken from the pages of Crom Manager', api);
      }
      return this.refuse(res, 405, `${method} ${url.pathname}: not a request of Crom Manager`, api);
    }
    // The token opens a session, and the address is given again without it.
    const token = url.searchParams.get('token');
    if (token !== null) {
      if (!same(token, this.token)) {
        return this.refuse(res, 401, 'that token is not the one of this Crom Manager: crom manager status gives it', api);
      }
      const name = cookieName(this.port);
      url.searchParams.delete('token');
      const rest = url.searchParams.toString();
      return this.send(res, 303, 'text/plain; charset=utf-8', '', {
        Location: url.pathname + (rest ? `?${rest}` : ''),
        'Set-Cookie': `${name}=${this.sessions.create()}; HttpOnly; SameSite=Strict; Path=/`,
      });
    }
    if (!this.authorized(req)) {
      return this.refuse(res, 401, 'open the address that crom manager start (or status) gives', api);
    }
    if (url.pathname === '/' || url.pathname === '/index.html') {
      return this.file(res, path.join(this.options.webRoot, 'index.html'));
    }
    if (url.pathname.startsWith('/static/')) {
      const file = staticFile(this.options.webRoot, url.pathname);
      return file ? this.file(res, file) : this.refuse(res, 404, 'not found', false);
    }
    if (url.pathname === '/api/v1/manager') return this.json(res, 200, this.info());
    if (url.pathname === '/api/v1/events') return this.events(req, res);
    if (url.pathname === '/api/v1/system') return this.json(res, 200, this.system());
    return this.refuse(res, 404, `${url.pathname}: not found`, api);
  }

  // A session of a page, or the token itself as a bearer (programs: `status`, later MCP).
  private authorized(req: http.IncomingMessage): boolean {
    const auth = req.headers['authorization'];
    if (typeof auth === 'string' && auth.startsWith('Bearer ')) return same(auth.slice(7), this.token);
    return this.sessions.has(cookie(req.headers['cookie'] as string | undefined, cookieName(this.port)));
  }

  private file(res: http.ServerResponse, file: string) {
    let body: Uint8Array;
    try {
      body = fs.readFileSync(file);
    } catch {
      return this.refuse(res, 404, 'not found', false);
    }
    this.send(res, 200, TYPES[path.extname(file)] ?? 'application/octet-stream', body, { 'Cache-Control': 'no-cache' });
  }

  // Server-sent events: what changes reaches the page without it asking.
  private events(req: http.IncomingMessage, res: http.ServerResponse) {
    if (this.clients.size >= MOST_CLIENTS) {
      return this.refuse(res, 503, `already ${MOST_CLIENTS} pages open: close one`, true);
    }
    res.writeHead(200, { ...SECURITY, 'Content-Type': 'text/event-stream', 'Cache-Control': 'no-store', Connection: 'keep-alive' });
    res.write(`retry: 2000\nevent: manager\ndata: ${JSON.stringify(this.info())}\n\n`);
    // What is known already, at once; then each new look.
    for (const command of ['ps', 'top', 'graph'] as const) {
      const last = this.watcher.last(command);
      if (last) res.write(`event: sample\ndata: ${JSON.stringify(last)}\n\n`);
    }
    this.clients.add(res);
    this.startHeartbeat();
    this.watcher.start();
    req.on('close', () => {
      this.clients.delete(res);
      if (this.clients.size === 0) {
        this.stopHeartbeat();
        this.watcher.stop();
      }
    });
  }

  // Only while a page listens: nothing runs for nobody.
  private startHeartbeat() {
    if (this.heartbeat) return;
    const t = setInterval(() => {
      for (const c of this.clients) c.write(': alive\n\n');
    }, HEARTBEAT_MS);
    t.unref();
    this.heartbeat = t;
  }

  private stopHeartbeat() {
    if (this.heartbeat) clearInterval(this.heartbeat);
    this.heartbeat = null;
  }

  get heartbeatRunning(): boolean {
    return this.heartbeat !== null;
  }
}

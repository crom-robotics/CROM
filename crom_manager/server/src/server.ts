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
import { IDENTITY_HEADER, identityOf } from './protocol';
import { answers, BadRequest, cromRewirer, domainRequest, httpStatus, Operations, remapRequest, resetRequest, Rewirer } from './rewire';
import { cromSource, Source, WatchOptions, Watcher } from './watch';
import { Deployer, deployRequest, Deployments, MOST_LOG_LINES } from './deploy';
import { cromSteward, incidentOf, modeRequest, nameOf, NotDone, paramsRequest, secondsOf, sinceOf, Steward, transitionRequest, typed } from './manage';

/** The browsers kept informed at once; one more is refused. */
export const MOST_CLIENTS = 16;
/** A comment on the events every so often, so that a dead connection is noticed. */
export const HEARTBEAT_MS = 15000;
// @crom/node takes the domain from the environment of its worker: a new worker, a new domain.
async function switchCrom(domain: number): Promise<void> {
  process.env['ROS_DOMAIN_ID'] = String(domain);
  await (require('@crom/node') as typeof import('@crom/node')).stopWorker();
}

/** The requests that change the system: POST only, from the pages, with a session. */
export const CHANGES = [
  '/api/v1/remap/check',
  '/api/v1/remap/apply',
  '/api/v1/remap/reset',
  '/api/v1/domain',
  '/api/v1/lifecycle/transition',
  '/api/v1/params/set',
  '/api/v1/mode/set',
  '/api/v1/deploy/apply',
  '/api/v1/deploy/rollback',
];

const DONE = { version: 1, done: true } as const;

const NO_SYSTEM = 'Crom Manager was started without a system to deploy: crom manager start --system <crom.system.yaml>';

// What the pages read of the domain (GET), each as one answer of the core.
const READINGS: Record<string, (s: Steward, q: URLSearchParams) => Promise<unknown>> = {
  '/api/v1/lifecycle': (s) => s.read('lifecycle list'),
  '/api/v1/modes': (s) => s.read('mode log'),
  '/api/v1/audit': (s, q) => s.read('audit', sinceOf(q.get('since'))),
  '/api/v1/blackbox': (s, q) => s.read('blackbox', sinceOf(q.get('since'))),
  '/api/v1/blackbox/incidents': (s) => s.read('blackbox incidents'),
  '/api/v1/blackbox/incident': (s, q) => s.read('blackbox show', incidentOf(q.get('name'))),
  '/api/v1/traces/stats': (s, q) => s.read('trace stats', secondsOf(q.get('seconds'))),
  '/api/v1/traces/spans': (s, q) => s.read('trace spans', secondsOf(q.get('seconds'))),
};

/** The largest body of a request a page sends (a remap is a few hundred bytes). */
export const MOST_BODY_BYTES = 16 * 1024;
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
  /** How the system is looked at and rewired (@crom/node by default). */
  source?: Source;
  rewirer?: Rewirer;
  /** How the life cycle, parameters and modes are changed and the journal read. */
  steward?: Steward;
  /** How the system file given at start is deployed (crom deploy by default). */
  deployer?: Deployer;
  watch?: WatchOptions;
  /** Makes @crom/node look at another domain (its worker takes the environment again). */
  switchDomain?: (domain: number) => Promise<void>;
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
  // The pages that asked for the map with every topic (`?all=1`).
  private readonly allClients = new Set<http.ServerResponse>();
  private readonly usageClients = new Set<http.ServerResponse>();
  private heartbeat: { unref(): void } | null = null;
  private stateWritten = false;
  private readonly watcher: Watcher;
  private readonly rewirer: Rewirer;
  private readonly steward: Steward;
  private readonly deployer: Deployer | null;
  readonly deployments: Deployments;
  readonly operations = new Operations();
  private switching = false;
  /** Looks not sent to a page that was behind in reading. */
  dropped = 0;
  port = 0;

  constructor(private readonly options: Options) {
    this.server = http.createServer((req, res) => this.handle(req, res));
    // A failing connection is the client's: it never takes the server down.
    this.server.on('error', (e) => console.error(`crom manager: ${e.message}`));
    this.watcher = new Watcher(options.source ?? cromSource(), (sample) => this.broadcast(sample), options.watch);
    this.rewirer = options.rewirer ?? cromRewirer();
    this.steward = options.steward ?? cromSteward();
    this.deployer = options.deployer ?? (options.system ? new Deployer(options.system) : null);
    this.deployments = new Deployments((job) => this.notify('deploy', job));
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
    this.steward.close();
    for (const c of this.clients) c.end();
    this.clients.clear();
    this.allClients.clear();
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
      domain: this.domain,
      fixed_dir: this.env['CROM_SHM_DIR'] || null,
      system: this.deployer?.file ?? null,
    };
  }

  private get env(): Record<string, string | undefined> {
    return this.options.env ?? process.env;
  }

  /** The domain looked at: ROS_DOMAIN_ID, 0 when not set (as the core takes it). */
  get domain(): number {
    const id = Number(this.env['ROS_DOMAIN_ID'] || '0');
    return Number.isInteger(id) ? id : 0;
  }

  /** Looks at another domain: what was said of this one is forgotten, every page told. */
  async lookAt(domain: number): Promise<void> {
    if (domain === this.domain) return;
    if (this.env['CROM_SHM_DIR']) {
      throw Object.assign(new Error(`the domain is fixed by CROM_SHM_DIR=${this.env['CROM_SHM_DIR']}: start Crom Manager without it`), { busyOperation: true });
    }
    if (this.switching || this.operations.inProgress > 0) {
      throw Object.assign(new Error('a change is in progress: wait for it'), { busyOperation: true });
    }
    this.switching = true;
    try {
      const watching = this.watcher.watching;
      this.watcher.stop();
      this.watcher.forget();
      this.steward.close();
      this.env['ROS_DOMAIN_ID'] = String(domain);
      await (this.options.switchDomain ?? switchCrom)(domain);
      const text = `event: manager\ndata: ${JSON.stringify(this.info())}\n\n`;
      for (const c of this.clients) c.write(text);
      if (watching && this.clients.size > 0) this.watcher.start();
    } finally {
      this.switching = false;
    }
  }

  /** What the system looked like last, and whether it is being looked at. */
  system(): SystemAnswer {
    const w = this.watcher;
    return {
      version: 1,
      watching: w.watching,
      ps: w.last('ps'),
      top: w.last('top'),
      graph: w.last('graph'),
      'graph-all': w.last('graph-all'),
      usage: w.last('usage'),
    };
  }

  get watching(): boolean {
    return this.watcher.watching;
  }

  // A look to every page; one far behind in reading skips it (the next one replaces it).
  private broadcast(sample: Sample) {
    const text = `event: sample\ndata: ${JSON.stringify(sample)}\n\n`;
    for (const c of this.clients) {
      // The map with every topic, and what the system costs, only to the pages that asked.
      if (sample.command === 'graph-all' && !this.allClients.has(c)) continue;
      if (sample.command === 'usage' && !this.usageClients.has(c)) continue;
      if (c.writableLength > MOST_BEHIND_BYTES) this.dropped++;
      else c.write(text);
    }
  }

  // Something every page is told at once (a deploy as it goes).
  private notify(event: string, value: unknown) {
    const text = `event: ${event}\ndata: ${JSON.stringify(value)}\n\n`;
    for (const c of this.clients) c.write(text);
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
      if (!originAllowed(req.headers['origin'] as string | undefined, this.port)) {
        req.resume();
        return this.refuse(res, 403, 'a change is only taken from the pages of Crom Manager', api);
      }
      if (!this.authorized(req)) {
        req.resume();
        return this.refuse(res, 401, 'open the address that crom manager start (or status) gives', api);
      }
      if (method === 'POST' && CHANGES.includes(url.pathname)) return void this.change(req, res, url.pathname);
      req.resume();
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
    if (url.pathname === '/api/v1/events') {
      return this.events(req, res, url.searchParams.get('all') === '1', url.searchParams.get('usage') === '1');
    }
    if (url.pathname === '/api/v1/system') return this.json(res, 200, this.system());
    if (url.pathname === '/api/v1/ports') return void this.ports(res);
    const read = READINGS[url.pathname];
    if (read) return void this.reading(res, () => read(this.steward, url.searchParams));
    if (url.pathname.startsWith('/api/v1/deploy')) return void this.deployRead(res, url);
    if (url.pathname === '/api/v1/params') {
      return void this.reading(res, () => this.steward.describe(nameOf(url.searchParams.get('node'), 'node')));
    }
    return this.refuse(res, 404, `${url.pathname}: not found`, api);
  }

  // The components that can be rewired, and their ports, of every machine.
  private async ports(res: http.ServerResponse): Promise<void> {
    try {
      this.json(res, 200, answers.ports(await this.rewirer.ports()));
    } catch (e) {
      this.json(res, httpStatus(e), { version: 1, error: (e as Error).message });
    }
  }

  // What a GET reads of the domain, as the core says it, or why not.
  private async reading(res: http.ServerResponse, f: () => Promise<unknown>): Promise<void> {
    try {
      this.json(res, 200, await f());
    } catch (e) {
      this.json(res, e instanceof NotDone ? 422 : httpStatus(e), { version: 1, error: (e as Error).message });
    }
  }

  // What the pages read of deploying: the system file and its machines, what runs on one,
  // whether one can take it, its logs, and the deploy of the console.
  private async deployRead(res: http.ServerResponse, url: URL): Promise<void> {
    const d = this.deployer;
    const route = url.pathname;
    if (route === '/api/v1/deploy/job') return this.json(res, 200, { version: 1, job: this.deployments.current, now_ms: Date.now() });
    if (!d) return this.json(res, 404, { version: 1, error: NO_SYSTEM });
    try {
      if (route === '/api/v1/deploy') return this.json(res, 200, { version: 1, file: d.file, targets: await d.targets() });
      const target = await d.machine(url.searchParams.get('target'));
      if (route === '/api/v1/deploy/status') return this.json(res, 200, await d.status(target));
      if (route === '/api/v1/deploy/doctor') return this.json(res, 200, await d.doctor(target));
      if (route === '/api/v1/deploy/logs') {
        const n = url.searchParams.get('lines') ?? '100';
        if (!/^\d{1,4}$/.test(n) || Number(n) < 1 || Number(n) > MOST_LOG_LINES) throw new BadRequest(`lines: 1 to ${MOST_LOG_LINES}`);
        return this.json(res, 200, { version: 1, target, text: await d.logs(target, Number(n)) });
      }
      return this.json(res, 404, { version: 1, error: `${route}: not found` });
    } catch (e) {
      return this.json(res, e instanceof BadRequest ? 400 : 502, { version: 1, error: (e as Error).message });
    }
  }

  // The body of a request, as JSON: at most MOST_BODY_BYTES.
  private body(req: http.IncomingMessage): Promise<unknown> {
    return new Promise((resolve, reject) => {
      const chunks: Uint8Array[] = [];
      let size = 0;
      let over = false;
      req.on('data', (c) => {
        size += c.length;
        if (size > MOST_BODY_BYTES) over = true;
        else chunks.push(c);
      });
      req.on('end', () => {
        if (over) return reject(Object.assign(new BadRequest(`a request of more than ${MOST_BODY_BYTES} bytes`), { tooLarge: true }));
        try {
          resolve(JSON.parse(new TextDecoder().decode(Buffer.concat(chunks))));
        } catch {
          reject(new BadRequest('the body is not JSON'));
        }
      });
      req.on('error', (e) => reject(e));
    });
  }

  // A check, a remap or a reset: the request checked as data, then CROM checks and does it.
  private async change(req: http.IncomingMessage, res: http.ServerResponse, route: string): Promise<void> {
    if (!String(req.headers['content-type'] ?? '').startsWith('application/json')) {
      req.resume();
      return this.json(res, 415, { version: 1, error: 'a change is sent as application/json' });
    }
    // Only on the identity the page confirmed: another server, or another domain, is refused.
    const asked = req.headers[IDENTITY_HEADER];
    const serving = identityOf(this.info());
    if (asked !== serving) {
      req.resume();
      const said = typeof asked === 'string' ? `'${asked}'` : 'none';
      return this.json(res, 409, {
        version: 1,
        error: `the page confirmed another Crom Manager or domain (${said}; this one is '${serving}'): it shows that one, look again`,
      });
    }
    try {
      const body = await this.body(req);
      if (route === '/api/v1/domain') {
        await this.lookAt(domainRequest(body));
        return this.json(res, 200, this.info());
      }
      if (route === '/api/v1/remap/check') {
        const r = remapRequest(body);
        return this.json(res, 200, answers.result(r.node, false, await this.rewirer.check(r.node, r.rules, r.when_ready_s)));
      }
      if (route === '/api/v1/remap/apply') {
        const r = remapRequest(body);
        const done = await this.operations.run(r.node, () => this.rewirer.remap(r.node, r.rules, r.when_ready_s, r.timeout_s));
        return this.json(res, 200, answers.result(r.node, true, done));
      }
      if (route === '/api/v1/lifecycle/transition') {
        const r = transitionRequest(body);
        await this.operations.run(r.node, () => this.steward.transition(r.node, r.transition));
        return this.json(res, 200, DONE);
      }
      if (route === '/api/v1/params/set') {
        const r = paramsRequest(body);
        await this.operations.run(r.node, () => this.steward.setParameters(r.node, typed(r)));
        return this.json(res, 200, DONE);
      }
      if (route === '/api/v1/deploy/apply' || route === '/api/v1/deploy/rollback') {
        const d = this.deployer;
        if (!d) return this.json(res, 404, { version: 1, error: NO_SYSTEM });
        const o = body as Record<string, unknown> | null;
        const asked = route.endsWith('apply') ? deployRequest(body).targets : [o && typeof o === 'object' ? o['target'] : undefined];
        const targets: string[] = [];
        for (const t of asked) targets.push(await d.machine(t));
        const job = this.deployments.start(d, route.endsWith('apply') ? 'deploy' : 'rollback', targets);
        return this.json(res, 202, job);
      }
      if (route === '/api/v1/mode/set') {
        const r = modeRequest(body);
        // One change of mode at a time, whatever the mode.
        await this.operations.run(' mode', () => this.steward.setMode(r.mode, r.reason));
        return this.json(res, 200, DONE);
      }
      const r = resetRequest(body);
      const done = await this.operations.run(r.node, () => this.rewirer.reset(r.node, r.timeout_s));
      return this.json(res, 200, answers.result(r.node, true, done));
    } catch (e) {
      const status = (e as { tooLarge?: boolean }).tooLarge
        ? 413
        : (e as { busyOperation?: boolean }).busyOperation
          ? 409
          : e instanceof NotDone
            ? 422
            : httpStatus(e);
      return this.json(res, status, { version: 1, error: (e as Error).message });
    }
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
  private events(req: http.IncomingMessage, res: http.ServerResponse, all = false, usage = false) {
    if (this.clients.size >= MOST_CLIENTS) {
      return this.refuse(res, 503, `already ${MOST_CLIENTS} pages open: close one`, true);
    }
    res.writeHead(200, { ...SECURITY, 'Content-Type': 'text/event-stream', 'Cache-Control': 'no-store', Connection: 'keep-alive' });
    res.write(`retry: 2000\nevent: manager\ndata: ${JSON.stringify(this.info())}\n\n`);
    // What is known already, at once; then each new look.
    for (const command of ['ps', 'top', 'graph', 'graph-all', 'usage'] as const) {
      if (command === 'graph-all' && !all) continue;
      if (command === 'usage' && !usage) continue;
      const last = this.watcher.last(command);
      if (last) res.write(`event: sample\ndata: ${JSON.stringify(last)}\n\n`);
    }
    const job = this.deployments.current;
    if (job) res.write(`event: deploy\ndata: ${JSON.stringify(job)}\n\n`);
    this.clients.add(res);
    if (all) this.allClients.add(res);
    if (usage) this.usageClients.add(res);
    this.startHeartbeat();
    this.watcher.start();
    this.watcher.setAll(this.allClients.size > 0);
    this.watcher.setUsage(this.usageClients.size > 0);
    req.on('close', () => {
      this.clients.delete(res);
      this.allClients.delete(res);
      this.usageClients.delete(res);
      this.watcher.setAll(this.allClients.size > 0);
      this.watcher.setUsage(this.usageClients.size > 0);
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

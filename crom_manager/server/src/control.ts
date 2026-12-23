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

// `crom manager start`, `stop` and `status`: a server in the background, one per user.

import * as child from 'node:child_process';
import * as crypto from 'node:crypto';
import * as fs from 'node:fs';
import * as http from 'node:http';
import type { Where } from './args';
import type { ManagerInfo } from './protocol';
import { alive, isOurs, logFile, loginUrl, readState, removeState, State } from './state';

/** How long `start` waits for the server to listen. */
export const START_TIMEOUT_MS = 10000;

const sleep = (ms: number) => new Promise<void>((r) => setTimeout(r, ms));

/** What a command says, and how it ends. */
export interface Outcome {
  text: string;
  code: number;
}

/** The state of the running server, or null; a state left by one that is gone is removed. */
export function running(dir: string): State | null {
  const s = readState(dir);
  if (s && isOurs(s)) return s;
  if (s) removeState(dir, s.instance);
  return null;
}

/** Whether the server answers at its address with its own instance (within the time). */
export async function probe(s: State, timeoutMs = 2000): Promise<boolean> {
  return (await ask(s, timeoutMs)) !== null;
}

/** What the server says of itself, if it answers at its address with its own instance. */
export function ask(s: State, timeoutMs = 2000): Promise<ManagerInfo | null> {
  return new Promise((resolve) => {
    const req = http.request(
      {
        host: s.host === 'localhost' ? '127.0.0.1' : s.host,
        port: s.port,
        path: '/api/v1/manager',
        headers: { Host: `127.0.0.1:${s.port}`, Authorization: `Bearer ${s.token}` },
        timeout: timeoutMs,
      },
      (res) => {
        const chunks: Uint8Array[] = [];
        res.on('data', (c) => chunks.push(c));
        res.on('end', () => {
          try {
            const info = JSON.parse(new TextDecoder().decode(Buffer.concat(chunks))) as ManagerInfo;
            resolve(res.statusCode === 200 && info.instance === s.instance ? info : null);
          } catch {
            resolve(null);
          }
        });
      },
    );
    req.on('timeout', () => req.destroy(new Error('timeout')));
    req.on('error', () => resolve(null));
    req.end();
  });
}

/** The domain of this shell (ROS_DOMAIN_ID), as the core takes it: 0 when not set. */
export function shellDomain(env: Record<string, string | undefined> = process.env): number {
  const id = Number(env['ROS_DOMAIN_ID'] || '0');
  return Number.isInteger(id) ? id : 0;
}

// Which domain it looks at, and a word if it is not the one of this shell.
function lookingAt(info: ManagerInfo | null): string {
  if (!info) return '';
  const mine = shellDomain();
  const other = info.domain === mine ? '' : `\nThis shell is on domain ${mine}: choose it at the top of the page (or crom manager stop, then start here)`;
  return `It looks at CROM domain ${info.domain}${info.fixed_dir ? ` (${info.fixed_dir})` : ''}.${other}\n`;
}

function said(s: State, first: string): string {
  return `${first}: open this address in a browser\n  ${loginUrl(s)}\nStop it with: crom manager stop\n`;
}

/**
 * Starts the server in the background and waits for it to listen; if one runs, says its
 * address. `program` is the server's main (this file's sibling main.js).
 */
export async function start(dir: string, where: Where, program: string, timeoutMs = START_TIMEOUT_MS): Promise<Outcome> {
  const now = running(dir);
  if (now) return { text: said(now, 'Crom Manager is already running') + lookingAt(await ask(now)), code: 0 };
  const instance = crypto.randomBytes(16).toString('hex');
  const log = logFile(dir);
  const fd = fs.openSync(log, 'w', 0o600);
  const args = [program, 'serve', '--instance', instance, '--host', where.host, '--port', String(where.port)];
  if (where.system) args.push('--system', where.system);
  if (where.strict) args.push('--strict-port');
  let ended: string | null = null;
  const server = child.spawn(process.execPath, args, { detached: true, stdio: ['ignore', fd, fd], env: process.env });
  fs.closeSync(fd);
  server.on('exit', (code, signal) => (ended = signal ? `killed by ${signal}` : `exit ${code}`));
  server.on('error', (e) => (ended = e.message));
  server.unref();
  const until = Date.now() + timeoutMs;
  while (Date.now() < until) {
    const s = readState(dir);
    if (s && s.instance === instance) return { text: said(s, 'Crom Manager is running') + lookingAt(await ask(s)), code: 0 };
    if (ended !== null) break;
    await sleep(25);
  }
  if (ended === null) server.kill('SIGKILL');
  let why = '';
  try {
    why = fs.readFileSync(log, 'utf8').trim();
  } catch {
    // Nothing written.
  }
  const reason = ended ?? `did not listen within ${timeoutMs / 1000} s`;
  return { text: `crom manager: it could not start (${reason})${why ? `:\n${why}` : ''}\n`, code: 1 };
}

/** Stops the server: SIGTERM, and SIGKILL if it is still there after the time. */
export async function stop(dir: string, timeoutMs: number): Promise<Outcome> {
  const s = running(dir);
  if (!s) return { text: 'Crom Manager is not running\n', code: 0 };
  try {
    process.kill(s.pid, 'SIGTERM');
  } catch {
    // Gone meanwhile.
  }
  const until = Date.now() + timeoutMs;
  while (alive(s.pid) && Date.now() < until) await sleep(25);
  let killed = false;
  if (alive(s.pid)) {
    try {
      process.kill(s.pid, 'SIGKILL');
      killed = true;
    } catch {
      // Gone meanwhile.
    }
    const last = Date.now() + 2000;
    while (alive(s.pid) && Date.now() < last) await sleep(25);
  }
  removeState(dir, s.instance);
  if (alive(s.pid)) return { text: `crom manager: pid ${s.pid} is still there after SIGKILL\n`, code: 1 };
  return {
    text: killed ? `Crom Manager stopped (it did not leave within ${timeoutMs / 1000} s: killed)\n` : 'Crom Manager stopped\n',
    code: 0,
  };
}

/** Whether it runs and where, in words or as JSON (version 1). */
export async function status(dir: string, json: boolean): Promise<Outcome> {
  const s = running(dir);
  const info = s ? await ask(s) : null;
  const answering = info !== null;
  if (json) {
    const answer = s
      ? { version: 1, running: true, answering, url: loginUrl(s), pid: s.pid, started_ms: s.started_ms, domain: info?.domain ?? null }
      : { version: 1, running: false, answering: false, url: null, pid: null, started_ms: null, domain: null };
    return { text: `${JSON.stringify(answer)}\n`, code: 0 };
  }
  if (!s) return { text: 'Crom Manager is not running (start it with: crom manager start)\n', code: 0 };
  if (!answering) {
    return { text: `Crom Manager runs (pid ${s.pid}) but does not answer at ${s.url}: crom manager stop, then start\n`, code: 1 };
  }
  return { text: said(s, `Crom Manager is running (pid ${s.pid})`) + lookingAt(info), code: 0 };
}

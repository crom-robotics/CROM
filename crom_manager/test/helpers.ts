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

// What the tests share: a private runtime directory, and plain HTTP requests.

import * as fs from 'node:fs';
import * as http from 'node:http';
import * as os from 'node:os';
import * as path from 'node:path';
import assert = require('node:assert/strict');
import type { Runner } from '../server/src/watch';

/** A directory of the test's own, removed at the end. */
export function scratch(name: string): { dir: string; done: () => void } {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), `crom-manager-${name}-`));
  return { dir, done: () => fs.rmSync(dir, { recursive: true, force: true }) };
}

export interface Answer {
  status: number;
  headers: Record<string, string | string[] | undefined>;
  body: string;
}

/** A request to 127.0.0.1:port, with the Host of the server unless another is given. */
export function request(port: number, urlPath: string, headers: Record<string, string> = {}, method = 'GET', body?: string): Promise<Answer> {
  return new Promise((resolve, reject) => {
    const req = http.request(
      { host: '127.0.0.1', port, path: urlPath, method, headers: { Host: `127.0.0.1:${port}`, ...headers }, timeout: 5000 },
      (res) => {
        const chunks: Uint8Array[] = [];
        res.on('data', (c) => chunks.push(c));
        res.on('end', () => resolve({ status: res.statusCode ?? 0, headers: res.headers, body: new TextDecoder().decode(Buffer.concat(chunks)) }));
      },
    );
    req.on('error', reject);
    req.on('timeout', () => req.destroy(new Error('timeout')));
    req.end(body);
  });
}

/** The first chunks of an event stream, until `until` is in them; then the connection is closed. */
export function events(port: number, cookie: string, until: string): Promise<{ status: number; text: string }> {
  return new Promise((resolve, reject) => {
    let text = '';
    const req = http.request(
      { host: '127.0.0.1', port, path: '/api/v1/events', headers: { Host: `127.0.0.1:${port}`, Cookie: cookie }, timeout: 5000 },
      (res) => {
        res.on('data', (c) => {
          text += new TextDecoder().decode(c);
          if (text.includes(until)) {
            req.destroy();
            resolve({ status: res.statusCode ?? 0, text });
          }
        });
        res.on('end', () => resolve({ status: res.statusCode ?? 0, text }));
      },
    );
    req.on('error', (e) => (text.includes(until) ? undefined : reject(e)));
    req.on('timeout', () => req.destroy(new Error('timeout')));
    req.end();
  });
}

export const sleep = (ms: number) => new Promise<void>((r) => setTimeout(r, ms));

export const PS = '{"version":1,"daemon":true,"nodes":[],"silent":[]}';
export const TOP = '{"version":1,"daemon":true,"topics":[],"machines":[],"silent":[]}';
export const GRAPH = '{"version":1,"daemon":true,"connections":[],"boxes":[],"links":[],"unreached":null,"silent":[]}';

/** A runner the test drives: what `ps` answers, and the `top` streams it started. */
export class FakeRunner implements Runner {
  ps: () => Promise<string> = async () => PS;
  psCalls = 0;
  psBusy = 0;
  psMostBusy = 0;
  streams: { args: string[]; at: number; line: (t: string) => void; ended: (w: string) => void; stopped: boolean }[] = [];
  async once(args: string[]): Promise<string> {
    assert.deepEqual(args, ['ps', '--json']);
    this.psCalls++;
    this.psBusy++;
    this.psMostBusy = Math.max(this.psMostBusy, this.psBusy);
    try {
      return await this.ps();
    } finally {
      this.psBusy--;
    }
  }
  stream(args: string[], line: (t: string) => void, ended: (w: string) => void) {
    const st = { args, at: Date.now(), line, ended, stopped: false };
    this.streams.push(st);
    return { stop: () => void (st.stopped = true) };
  }
  /** The last stream started of a command. */
  of(command: string) {
    return this.streams.filter((x) => x.args[0] === command).pop() as FakeRunner['streams'][number];
  }
  get top() {
    return this.of('top');
  }
  get graph() {
    return this.of('graph');
  }
}


/** An event stream kept open: what has arrived so far, until it is closed. */
export function openEvents(port: number, cookie: string): Promise<{ text: () => string; pause: () => void; close: () => void }> {
  return new Promise((resolve, reject) => {
    let text = '';
    const req = http.request({ host: '127.0.0.1', port, path: '/api/v1/events', headers: { Host: `127.0.0.1:${port}`, Cookie: cookie } }, (res) => {
      res.on('data', (c) => (text += new TextDecoder().decode(c)));
      resolve({ text: () => text, pause: () => res.pause(), close: () => req.destroy() });
    });
    req.on('error', (e) => (text ? undefined : reject(e)));
    req.end();
  });
}

/** Waits until the condition holds, or fails after the time. */
export async function until(what: string, f: () => boolean, ms = 3000): Promise<void> {
  const end = Date.now() + ms;
  while (!f()) {
    if (Date.now() > end) throw new Error(`not within ${ms} ms: ${what}`);
    await sleep(5);
  }
}

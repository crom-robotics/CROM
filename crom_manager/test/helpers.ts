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
import type { Rewirer } from '../server/src/rewire';
import type { Reading, Steward, Value } from '../server/src/manage';
import type { GraphAnswer, PsAnswer, TopAnswer, UsageAnswer } from '../server/src/protocol';
import type { Source, SourceWatch } from '../server/src/watch';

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
export function events(port: number, cookie: string, until: string, query = ''): Promise<{ status: number; text: string }> {
  return new Promise((resolve, reject) => {
    let text = '';
    const req = http.request(
      { host: '127.0.0.1', port, path: `/api/v1/events${query}`, headers: { Host: `127.0.0.1:${port}`, Cookie: cookie }, timeout: 5000 },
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

export const PS = { version: 1, daemon: true, nodes: [], silent: [] };
export const TOP = { version: 1, daemon: true, topics: [], machines: [], silent: [] };
export const GRAPH = { version: 1, daemon: true, connections: [], boxes: [], links: [], unreached: null, silent: [] };
export const USAGE = { version: 1, machines: [], silent: [] };

/** A promise the test settles when it wants. */
export function later<T>(): { promise: Promise<T>; resolve: (v: T) => void; reject: (e: unknown) => void } {
  let resolve: (v: T) => void = () => undefined;
  let reject: (e: unknown) => void = () => undefined;
  const promise = new Promise<T>((a, b) => {
    resolve = a;
    reject = b;
  });
  return { promise, resolve, reject };
}

/** A source the test drives: what ps, the looks and the watches answer, and how often. */
export class FakeSource {
  ps: () => Promise<unknown> = async () => PS;
  look: () => Promise<unknown> = async () => TOP;
  graph: (all: boolean) => Promise<unknown> = async () => GRAPH;
  usage: () => Promise<unknown> = async () => USAGE;
  watchFails: string | null = null;
  /** Every watch asked for, made or not. */
  attempts = 0;
  psCalls = 0;
  psBusy = 0;
  psMostBusy = 0;
  watches = 0;
  closed = 0;
  async psOf(): Promise<unknown> {
    this.psCalls++;
    this.psBusy++;
    this.psMostBusy = Math.max(this.psMostBusy, this.psBusy);
    try {
      return await this.ps();
    } finally {
      this.psBusy--;
    }
  }
  asSource(): Source {
    return {
      ps: () => this.psOf() as Promise<PsAnswer>,
      watch: async (): Promise<SourceWatch> => {
        this.attempts++;
        if (this.watchFails) throw new Error(this.watchFails);
        this.watches++;
        return {
          look: () => this.look() as Promise<TopAnswer>,
          graph: (all) => this.graph(all) as Promise<GraphAnswer>,
          usage: () => this.usage() as Promise<UsageAnswer>,
          close: async () => void this.closed++,
        };
      },
    };
  }
}

/** A rewirer the test drives: what each call answers, and what it was asked. */
export class FakeRewirer implements Rewirer {
  asked: string[] = [];
  answer: (op: string, node: string, rules?: Record<string, string>) => Promise<unknown> = async (op, node, rules) =>
    Object.entries(rules ?? { '/a': '/a' }).map(([port, topic]) => ({ kind: 'in', port, before: port, now: op === 'reset' ? port : topic }));
  ports = async () => {
    this.asked.push('ports');
    return [{ node: '/listener', pid: 7, machine: 'here', ports: [{ kind: 'in', declared: '/a', current: '/a', rosType: 'std_msgs/msg/String' }] }];
  };
  check = async (node: string, rules: Record<string, string>, whenReady?: number) => {
    this.asked.push(`check ${node} ${JSON.stringify(rules)} ${whenReady}`);
    return this.answer('check', node, rules) as never;
  };
  remap = async (node: string, rules: Record<string, string>, whenReady?: number, timeout?: number) => {
    this.asked.push(`remap ${node} ${JSON.stringify(rules)} ${whenReady} ${timeout}`);
    return this.answer('remap', node, rules) as never;
  };
  reset = async (node: string, timeout?: number) => {
    this.asked.push(`reset ${node} ${timeout}`);
    return this.answer('reset', node) as never;
  };
}

/** A steward the test drives: what each call answers, and what it was asked. */
export class FakeSteward implements Steward {
  asked: string[] = [];
  closed = 0;
  fail: Error | null = null;
  read = async (what: Reading, argument?: string) => {
    this.asked.push(`read ${what} ${argument}`);
    if (this.fail) throw this.fail;
    return { version: 1, what, argument: argument ?? null };
  };
  describe = async (node: string) => {
    this.asked.push(`describe ${node}`);
    if (this.fail) throw this.fail;
    return { version: 1 as const, node, parameters: [{ name: 'rate', type: 'double', value: '5.0', description: '', read_only: false, range: [1, 50] }] };
  };
  transition = async (node: string, t: string) => {
    this.asked.push(`transition ${node} ${t}`);
    if (this.fail) throw this.fail;
  };
  setParameters = async (node: string, values: Record<string, Value>) => {
    this.asked.push(`set ${node} ${JSON.stringify(values, (_, v) => (typeof v === 'bigint' ? `${v}n` : v))}`);
    if (this.fail) throw this.fail;
  };
  setMode = async (mode: string, reason: string) => {
    this.asked.push(`mode ${mode} ${reason}`);
    if (this.fail) throw this.fail;
  };
  close = () => {
    this.closed++;
  };
}

/** An event stream kept open: what has arrived so far, until it is closed. */
export function openEvents(port: number, cookie: string, query = ''): Promise<{ text: () => string; pause: () => void; close: () => void }> {
  return new Promise((resolve, reject) => {
    let text = '';
    const req = http.request({ host: '127.0.0.1', port, path: `/api/v1/events${query}`, headers: { Host: `127.0.0.1:${port}`, Cookie: cookie } }, (res) => {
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

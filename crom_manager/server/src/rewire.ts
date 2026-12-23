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

// Rewiring from the pages (D-149): what a page asks is checked here as data, then CROM
// checks and does it (@crom/node, in its worker), and says who asked (CROM_ACTOR).

import type { PortsAnswer, RemapRequest, RemapResult, RemoteChange, RemoteComponent, ResetRequest } from './protocol';

/** How rewiring is done: @crom/node, or what a test gives. */
export interface Rewirer {
  ports(): Promise<RemoteComponent[]>;
  check(node: string, rules: Record<string, string>, whenReady?: number): Promise<RemoteChange[]>;
  remap(node: string, rules: Record<string, string>, whenReady?: number, timeout?: number): Promise<RemoteChange[]>;
  reset(node: string, timeout?: number): Promise<RemoteChange[]>;
}

/** The real one: @crom/node, whose calls that wait go to its worker. */
export function cromRewirer(): Rewirer {
  const { remote } = require('@crom/node') as typeof import('@crom/node');
  return {
    ports: () => remote.portsAsync(),
    check: (node, rules, whenReady) => remote.checkAsync(node, rules, { whenReady }),
    remap: (node, rules, whenReady, timeout) => remote.remapAsync(node, rules, { whenReady, timeout }),
    reset: (node, timeout) => remote.resetAsync(node, { timeout }),
  };
}

/** A request the page made badly: never sent on. */
export class BadRequest extends Error {}

/** The most rules of one request, the longest name, the longest wait. */
export const MOST_RULES = 32;
export const MOST_NAME = 256;
export const MOST_SECONDS = 60;

function name(value: unknown, what: string): string {
  if (typeof value !== 'string' || value.length === 0) throw new BadRequest(`${what}: a name is expected`);
  if (value.length > MOST_NAME) throw new BadRequest(`${what}: longer than ${MOST_NAME} characters`);
  // eslint-disable-next-line no-control-regex
  if (/[\u0000-\u001f\u007f\s]/.test(value)) throw new BadRequest(`${what}: '${value}' has a space or a control character`);
  return value;
}

function seconds(value: unknown, what: string): number | undefined {
  if (value === undefined || value === null) return undefined;
  if (typeof value !== 'number' || !Number.isFinite(value) || value <= 0 || value > MOST_SECONDS) {
    throw new BadRequest(`${what}: a number of seconds, more than 0 and at most ${MOST_SECONDS}`);
  }
  return value;
}

function object(value: unknown): Record<string, unknown> {
  if (typeof value !== 'object' || value === null || Array.isArray(value)) throw new BadRequest('a JSON object is expected');
  return value as Record<string, unknown>;
}

/** A remap or check as the page asked it, or why it cannot be taken. */
export function remapRequest(body: unknown): RemapRequest {
  const o = object(body);
  const node = name(o['node'], 'node');
  const given = object(o['rules']);
  const entries = Object.entries(given);
  if (entries.length === 0) throw new BadRequest('rules: at least one { port: topic }');
  if (entries.length > MOST_RULES) throw new BadRequest(`rules: at most ${MOST_RULES}`);
  const rules: Record<string, string> = {};
  for (const [port, topic] of entries) rules[name(port, 'a port')] = name(topic, `the topic of ${port}`);
  return { node, rules, when_ready_s: seconds(o['when_ready_s'], 'when_ready_s'), timeout_s: seconds(o['timeout_s'], 'timeout_s') };
}

/** The highest ROS_DOMAIN_ID (crom_core::domain::MAX_DOMAIN_ID). */
export const MOST_DOMAIN = 232;

/** A domain as the page asked for it, or why it cannot be taken. */
export function domainRequest(body: unknown): number {
  const d = object(body)['domain'];
  if (typeof d !== 'number' || !Number.isInteger(d) || d < 0 || d > MOST_DOMAIN) {
    throw new BadRequest(`domain: a whole number from 0 to ${MOST_DOMAIN}`);
  }
  return d;
}

/** A reset as the page asked it, or why it cannot be taken. */
export function resetRequest(body: unknown): ResetRequest {
  const o = object(body);
  return { node: name(o['node'], 'node'), timeout_s: seconds(o['timeout_s'], 'timeout_s') };
}

/** The HTTP status of a failure of CROM: what it refused, what was busy, what failed. */
export function httpStatus(e: unknown): number {
  if (e instanceof BadRequest) return 400;
  const status = (e as { status?: unknown }).status;
  if (typeof status !== 'number') return 500;
  const { Status } = require('@crom/types') as typeof import('@crom/types');
  switch (status) {
    case Status.Argument:
      return 400;
    case Status.Name:
    case Status.Type:
    case Status.TypeMismatch:
    case Status.Mode:
      return 422;
    case Status.WouldBlock:
    case Status.Closed:
      return 409;
    default:
      return 502;
  }
}

/** One operation at a time on a component: a second one is refused while one runs. */
export class Operations {
  private readonly busy = new Set<string>();

  async run<T>(node: string, f: () => Promise<T>): Promise<T> {
    // The same component, named with its machine or without.
    const key = node.includes(':') ? node.slice(node.indexOf(':') + 1) : node;
    if (this.busy.has(key)) {
      throw Object.assign(new Error(`an operation on ${key} is in progress: wait for it`), { busyOperation: true });
    }
    this.busy.add(key);
    try {
      return await f();
    } finally {
      this.busy.delete(key);
    }
  }

  get inProgress(): number {
    return this.busy.size;
  }
}

/** The answers of the API. */
export const answers = {
  ports: (components: RemoteComponent[]): PortsAnswer => ({ version: 1, components }),
  result: (node: string, done: boolean, rules: RemoteChange[]): RemapResult => ({ version: 1, node, done, rules }),
};

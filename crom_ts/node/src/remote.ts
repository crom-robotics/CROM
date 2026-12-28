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

/** Inspect and remap ports of components in the domain.
 * @module */
// Rewiring components while they run, from outside (D-120), as `crom remap` does: their
// ports, a remap all or nothing, and back where they were declared.
//
// These calls wait (at most `timeout`) in the thread of Node, so that what went wrong is
// told in full: for programs that manage others, not for the step of a component.

import { CromError, Status } from '@crom/types';
import { check as ok, decodeList, koffi, lib, text, waitNs } from './lib.ts';
import { ask } from './pool.ts';

const CPort = koffi.struct('crom_remote_port_t', { size: 'size_t', kind: 'const char *', declared: 'const char *', current: 'const char *', ros_type: 'const char *' });
const CComponent = koffi.struct('crom_remote_component_t', {
  size: 'size_t',
  node: 'const char *',
  pid: 'uint32_t',
  machine: 'const char *',
  ports: 'const void *',
  port_count: 'size_t',
});
const CChange = koffi.struct('crom_remote_change_t', { size: 'size_t', kind: 'const char *', port: 'const char *', before: 'const char *', now: 'const char *' });
const CRule = koffi.struct('crom_remote_rule_t', { port: 'const char *', topic: 'const char *' });
/** @internal Native layouts used to read remote port information. */
export const REMOTE_LAYOUT: Record<string, unknown> = {
  crom_remote_port_t: CPort,
  crom_remote_component_t: CComponent,
  crom_remote_change_t: CChange,
  crom_remote_rule_t: CRule,
};

const remotePorts = lib.func('int crom_remote_ports(_Out_ void **, _Out_ void **, _Out_ size_t *)');
const remoteRemap = lib.func('int crom_remote_remap(const char *, const crom_remote_rule_t *, size_t, int64_t, int64_t, _Out_ void **, _Out_ void **, _Out_ size_t *)');
const remoteReset = lib.func('int crom_remote_reset(const char *, int64_t, _Out_ void **, _Out_ void **, _Out_ size_t *)');
const remoteCheck = lib.func('int crom_remote_check(const char *, const crom_remote_rule_t *, size_t, int64_t, int64_t, _Out_ void **, _Out_ void **, _Out_ size_t *)');
const remoteFree = lib.func('void crom_remote_free(void *)');

/** A port of a component: `kind` is in, out, server, client, action_server or action_client. */
export interface RemotePort {
  /** Kind of communication endpoint. */
  kind: string;
  /** Name declared by the component, which identifies the port in a remapping rule. */
  declared: string;
  /** Name to which the port is currently bound. */
  current: string;
  /** ROS type name of the port. */
  rosType: string;
}

/** A component that can be rewired; `machine:/node` names it from another machine. */
export interface RemoteComponent {
  /** Fully qualified component name. */
  node: string;
  /** Process ID of the component. */
  pid: number;
  /** Machine that runs the component. */
  machine: string;
  /** Ports reported by the component. */
  ports: RemotePort[];
}

/** What a rule did to a port. */
export interface RemoteChange {
  /** Kind of endpoint remapped. */
  kind: string;
  /** Declared name of the port that changed. */
  port: string;
  /** Binding before the remap. */
  before: string;
  /** Binding after the remap. */
  now: string;
}

function list<T>(pointer: unknown, type: unknown, count: number | bigint): T[] {
  // A list the library gives: stepped by the size of its first (Aud-23).
  return decodeList(pointer, type, Number(count)) as T[];
}

// 0 does not wait, Infinity has no limit (D-118).
function nanoseconds(seconds: number, what: string): bigint {
  return waitNs(seconds, what);
}

// Reads an answer and frees it, whatever happens.
function answered<T>(call: (answer: unknown[], items: unknown[], count: number[]) => number, read: (items: unknown, count: number) => T): T {
  const answer: unknown[] = [null];
  const items: unknown[] = [null];
  const count = [0];
  try {
    ok(call(answer, items, count));
    return read(items[0], count[0] as number);
  } finally {
    if (answer[0]) remoteFree(answer[0]);
  }
}

function changes(items: unknown, count: number): RemoteChange[] {
  return list<Record<string, string>>(items, CChange, count).map((c) => ({ kind: c['kind'] ?? '', port: c['port'] ?? '', before: c['before'] ?? '', now: c['now'] ?? '' }));
}

/** The components that can be rewired, of every machine if this one has a daemon, and
 * their ports. */
export function ports(): RemoteComponent[] {
  return answered(
    (answer, items, count) => remotePorts(answer, items, count),
    (items, count) =>
      list<Record<string, unknown>>(items, CComponent, count).map((c) => ({
        node: (c['node'] as string) ?? '',
        pid: Number(c['pid']),
        machine: (c['machine'] as string) ?? '',
        ports: list<Record<string, string>>(c['ports'], CPort, c['port_count'] as number).map((p) => ({
          kind: p['kind'] ?? '',
          declared: p['declared'] ?? '',
          current: p['current'] ?? '',
          rosType: p['ros_type'] ?? '',
        })),
      })),
  );
}

/** Points ports of component `node` elsewhere: `{ port: topic }`, by the names the ports
 * were declared with. All or nothing, between two cycles of the component. Inputs switch
 * only once their new topic has data within `whenReady` seconds, if given. */
export function remap(node: string, rules: Record<string, string>, options: { whenReady?: number; timeout?: number } = {}): RemoteChange[] {
  return ruled(remoteRemap, node, rules, options);
}

/** What remap would do with these rules, without doing it (D-149): the same checks, where
 * the component runs, and nothing changed. A problem throws a CromError with why for each
 * rule; a remap checks again. */
export function check(node: string, rules: Record<string, string>, options: { whenReady?: number; timeout?: number } = {}): RemoteChange[] {
  return ruled(remoteCheck, node, rules, options);
}

// The rules as the C interface takes them, for remap and check.
function ruled(call: (...args: unknown[]) => number, node: string, rules: Record<string, string>, options: { whenReady?: number; timeout?: number }): RemoteChange[] {
  if (typeof rules !== 'object' || rules === null) throw new CromError(Status.Argument, 'the rules are { port: topic }');
  const c = Object.entries(rules).map(([port, topic]) => ({ port: text(port, 'a port'), topic: text(topic, 'a topic') }));
  const ready = options.whenReady === undefined ? 0n : nanoseconds(options.whenReady, 'whenReady');
  const timeout = nanoseconds(options.timeout ?? 5, 'timeout');
  const rulesArray = c.length === 0 ? null : koffi.as(c, koffi.pointer(CRule) as never);
  return answered((answer, items, count) => call(text(node, 'the component'), rulesArray, c.length, ready, timeout, answer, items, count), changes);
}

/** Points every port of component `node` back where it was declared. */
export function reset(node: string, options: { timeout?: number } = {}): RemoteChange[] {
  const timeout = nanoseconds(options.timeout ?? 5, 'timeout');
  return answered((answer, items, count) => remoteReset(text(node, 'the component'), timeout, answer, items, count), changes);
}

/** ports(), in a worker: the thread of Node goes on while the daemons are asked (D-149). */
export function portsAsync(): Promise<RemoteComponent[]> {
  return ask({ op: 'ports' });
}

/** remap(), in a worker: the thread of Node goes on while the component takes the rules. */
export function remapAsync(node: string, rules: Record<string, string>, options: { whenReady?: number; timeout?: number } = {}): Promise<RemoteChange[]> {
  return ask({ op: 'remap', node, rules, ...options });
}

/** check(), in a worker. */
export function checkAsync(node: string, rules: Record<string, string>, options: { whenReady?: number; timeout?: number } = {}): Promise<RemoteChange[]> {
  return ask({ op: 'check', node, rules, ...options });
}

/** reset(), in a worker. */
export function resetAsync(node: string, options: { timeout?: number } = {}): Promise<RemoteChange[]> {
  return ask({ op: 'reset', node, ...options });
}

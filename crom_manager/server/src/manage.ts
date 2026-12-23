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

// Managing from the pages (D-149, M4): the life cycle, the parameters and the modes, and what
// the domain kept (audit trail, black box). What a page asks is checked here as data; CROM
// judges and does it (@crom/node, as a tool that is not a component, for CROM_ACTOR).

import type { ParamDescribeAnswer } from '@crom/types';
import { BadRequest } from './rewire';
import type { ModeChangeRequest, ParamsRequest, TransitionName, TransitionRequest } from './protocol';

/** What the domain kept, or is in, read as the core answers it. */
export type Reading =
  | 'lifecycle list'
  | 'mode log'
  | 'audit'
  | 'blackbox'
  | 'blackbox incidents'
  | 'blackbox show'
  | 'trace stats'
  | 'trace spans';

/** A value as a parameter takes it in @crom/node (integers are bigint). */
export type Value = boolean | bigint | number | string | boolean[] | bigint[] | number[] | string[];

/** How the system is managed: @crom/node, or what a test gives. */
export interface Steward {
  read(what: Reading, argument?: string): Promise<unknown>;
  describe(node: string): Promise<ParamDescribeAnswer>;
  transition(node: string, transition: TransitionName): Promise<void>;
  setParameters(node: string, values: Record<string, Value>): Promise<void>;
  /** The mode it ended in, if it was reached. */
  setMode(mode: string, reason: string): Promise<void>;
  /** Lets go of what was made for the domain looked at (another one is looked at next). */
  close(): void;
}

/** CROM was asked and did not do it: its reason. */
export class NotDone extends Error {}

/** How long a component has to answer a request of the pages. */
export const ANSWER_S = 5;
/** How long a change of mode is waited for. */
export const MODE_S = 15;

/** The real one: @crom/node; the manager and the modes of the domain of the environment. */
export function cromSteward(): Steward {
  // Loaded when first needed: a server that is never asked to manage never loads it.
  const crom = () => require('@crom/node') as typeof import('@crom/node');
  let manager: import('@crom/node').Manager | null = null;
  let modes: import('@crom/node').Modes | null = null;
  const asking = () => (manager ??= crom().systemManager(ANSWER_S));
  const done = async <T>(r: import('@crom/node').AskedRequest<T>): Promise<T | undefined> => {
    const o = await r.wait(ANSWER_S * 2);
    if (!o.done) throw new NotDone(o.why ?? 'not done');
    return o.told;
  };
  return {
    read: (what, argument) => crom().systemViewAsync(what, argument),
    describe: async (node) => (await done(asking().systemView('param describe', node))) as ParamDescribeAnswer,
    transition: async (node, t) => void (await done(asking().transition(node, t))),
    setParameters: async (node, values) => void (await done(asking().setParameters(node, values as never))),
    setMode: async (mode, reason) => {
      const o = await (modes ??= crom().systemModes()).set(mode, reason || undefined).wait(MODE_S);
      if (!o.reached) throw new NotDone(`${o.why ?? 'not reached'}${o.now ? `; in ${o.now}` : ''}`);
    },
    close: () => {
      manager?.close();
      modes?.close();
      manager = null;
      modes = null;
    },
  };
}

/** The most parameters of one request, the longest text of a value or a reason. */
export const MOST_VALUES = 32;
export const MOST_TEXT = 1024;
export const TRANSITIONS: readonly TransitionName[] = ['configure', 'activate', 'deactivate', 'cleanup', 'shutdown'];

function object(value: unknown): Record<string, unknown> {
  if (typeof value !== 'object' || value === null || Array.isArray(value)) throw new BadRequest('a JSON object is expected');
  return value as Record<string, unknown>;
}

/** A name of a component, a parameter or a mode: no spaces, no control characters. */
export function nameOf(value: unknown, what: string): string {
  if (typeof value !== 'string' || value.length === 0) throw new BadRequest(`${what}: a name is expected`);
  if (value.length > 256) throw new BadRequest(`${what}: longer than 256 characters`);
  // eslint-disable-next-line no-control-regex
  if (/[\u0000-\u001f\u007f\s]/.test(value)) throw new BadRequest(`${what}: '${value}' has a space or a control character`);
  return value;
}

function text(value: unknown, what: string): string {
  if (value === undefined || value === null) return '';
  if (typeof value !== 'string') throw new BadRequest(`${what}: a text is expected`);
  if (value.length > MOST_TEXT) throw new BadRequest(`${what}: longer than ${MOST_TEXT} characters`);
  // eslint-disable-next-line no-control-regex
  if (/[\u0000-\u0008\u000b-\u001f\u007f]/.test(value)) throw new BadRequest(`${what}: a control character`);
  return value;
}

/** A transition as the page asked it. */
export function transitionRequest(body: unknown): TransitionRequest {
  const o = object(body);
  const t = o['transition'];
  if (typeof t !== 'string' || !(TRANSITIONS as readonly string[]).includes(t)) {
    throw new BadRequest(`transition: one of ${TRANSITIONS.join(', ')}`);
  }
  return { node: nameOf(o['node'], 'node'), transition: t as TransitionName };
}

/** A change of mode as the page asked it: the mode, and why (for the log of the modes). */
export function modeRequest(body: unknown): ModeChangeRequest {
  const o = object(body);
  return { mode: nameOf(o['mode'], 'mode'), reason: text(o['reason'], 'reason') };
}

const INTEGER = /^[+-]?\d+$/;
const NUMBER = /^[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?$/;

// One value written as on a command line, read as the type the node said.
function scalar(raw: string, type: string, what: string): boolean | bigint | number | string {
  const t = raw.trim();
  switch (type) {
    case 'bool':
      if (t === 'true' || t === 'false') return t === 'true';
      throw new BadRequest(`${what}: true or false`);
    case 'integer':
      if (INTEGER.test(t)) return BigInt(t);
      throw new BadRequest(`${what}: a whole number`);
    case 'double':
      if (NUMBER.test(t)) return Number(t);
      throw new BadRequest(`${what}: a number`);
    default:
      return raw;
  }
}

/** A value of `type` (as `param describe` names it) from what the page wrote. */
export function valueOf(raw: unknown, type: string, what: string): Value {
  if (typeof raw !== 'string') throw new BadRequest(`${what}: the value is sent as text`);
  if (raw.length > MOST_TEXT) throw new BadRequest(`${what}: longer than ${MOST_TEXT} characters`);
  const array = type.match(/^(bool|integer|double|string)_array$/);
  if (!array) {
    if (!['bool', 'integer', 'double', 'string'].includes(type)) throw new BadRequest(`${what}: a ${type} is not changed from here`);
    return scalar(raw, type, what);
  }
  const t = raw.trim();
  if (!t.startsWith('[') || !t.endsWith(']')) throw new BadRequest(`${what}: a list, [a, b, c]`);
  const inner = t.slice(1, -1).trim();
  const items = inner === '' ? [] : inner.split(',').map((x) => x.trim());
  return items.map((x) => scalar(x, array[1] as string, what)) as Value;
}

/** Parameters as the page asked them: each with the type the node said and the text written. */
export function paramsRequest(body: unknown): ParamsRequest {
  const o = object(body);
  const node = nameOf(o['node'], 'node');
  const given = object(o['values']);
  const entries = Object.entries(given);
  if (entries.length === 0) throw new BadRequest('values: at least one { name: { type, value } }');
  if (entries.length > MOST_VALUES) throw new BadRequest(`values: at most ${MOST_VALUES}`);
  const values: ParamsRequest['values'] = {};
  for (const [name, v] of entries) {
    const e = object(v);
    const type = e['type'];
    if (typeof type !== 'string') throw new BadRequest(`${name}: its type, as param describe says it`);
    values[nameOf(name, 'a parameter')] = { type, value: String(e['value'] ?? '') };
    valueOf(e['value'], type, name);
  }
  return { node, values };
}

/** The values to give, read as their types. */
export function typed(r: ParamsRequest): Record<string, Value> {
  const out: Record<string, Value> = {};
  for (const [name, v] of Object.entries(r.values)) out[name] = valueOf(v.value, v.type, name);
  return out;
}

/** How far back, as the core takes it (`30s`, `5min`, `2h`); none: as it says. */
export function sinceOf(value: string | null): string | undefined {
  if (value === null || value === '') return undefined;
  if (!/^\d{1,6}(\.\d{1,3})?(ms|s|m|min|h)?$/.test(value)) throw new BadRequest(`since: a time back, as 30s, 5min or 2h`);
  return value;
}

/** The most seconds of traces followed at once (the core's MOST_TRACE). */
export const MOST_TRACE_S = 30;

/** How long to follow the traces: whole seconds, 1 to MOST_TRACE_S (1 if none). */
export function secondsOf(value: string | null): string {
  if (value === null || value === '') return '1s';
  if (!/^\d{1,2}$/.test(value) || Number(value) < 1 || Number(value) > MOST_TRACE_S) {
    throw new BadRequest(`seconds: a whole number from 1 to ${MOST_TRACE_S}`);
  }
  return `${Number(value)}s`;
}

/** The name of an incident, as blackbox incidents gives it: never a path. */
export function incidentOf(value: string | null): string {
  if (value === null || !/^[A-Za-z0-9._-]{1,128}$/.test(value) || value.startsWith('.')) {
    throw new BadRequest('name: an incident, as the list of incidents names it');
  }
  return value;
}

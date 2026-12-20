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

// The types of `crom generate ts` (D-120, T2): what the generator says each field is must be
// what the codec gives, for every type of the shared fixtures; and the compiler takes the
// right messages and refuses the wrong ones (the @ts-expect-error lines fail the build if a
// wrong one compiles).

import { test } from 'node:test';
import assert = require('node:assert/strict');
import { existsSync, readFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { Component, installedTypes, message, type MessageOf, type Message } from '@crom/node';
import type { CheckAnswer, ModeAnswer, PsAnswer } from '@crom/types';

const generated = readFileSync(process.env['CROM_TS_TEST_TYPES'] ?? '', 'utf8');

// `"name": { field: type; ... };` of one interface block of crom-types.d.ts.
function block(name: string): Map<string, Map<string, string>> {
  const start = generated.indexOf(`  interface ${name} {\n`);
  assert(start >= 0, `no interface ${name}`);
  const body = generated.slice(start, generated.indexOf('\n  }', start)).split('\n').slice(1);
  const out = new Map<string, Map<string, string>>();
  for (const line of body) {
    const m = /^ {4}"([^"]+)": \{(.*)\};$/.exec(line);
    assert(m, `not an entry: ${line}`);
    const members = new Map<string, string>();
    for (const member of m[2]!.split(';').map((s) => s.trim()).filter((s) => s !== '')) {
      const at = member.indexOf(': ');
      members.set(member.slice(0, at).replace(/^readonly /, ''), member.slice(at + 2));
    }
    out.set(m[1]!, members);
  }
  return out;
}

const messages = block('Messages');
const constants = block('MessageConstants');

// Whether `value` is of the generated type `type`; why not, if it is not.
function mismatch(value: unknown, type: string, where: string): string | undefined {
  if (type.endsWith('[]')) {
    if (!Array.isArray(value)) return `${where}: ${type}, got ${typeof value}`;
    for (const [i, item] of value.entries()) {
      const why = mismatch(item, type.slice(0, -2), `${where}[${i}]`);
      if (why) return why;
    }
    return undefined;
  }
  const nested = /^Messages\["([^"]+)"\]$/.exec(type);
  if (nested) {
    const fields = messages.get(nested[1]!);
    if (!fields) return `${where}: ${nested[1]} is not generated`;
    if (typeof value !== 'object' || value === null) return `${where}: ${type}, got ${typeof value}`;
    const keys = Object.keys(value);
    if (keys.join() !== [...fields.keys()].join()) return `${where}: fields ${keys.join()} vs ${[...fields.keys()].join()}`;
    for (const [field, t] of fields) {
      const why = mismatch((value as Message)[field], t, `${where}.${field}`);
      if (why) return why;
    }
    return undefined;
  }
  if (type === 'Uint8Array') return value instanceof Uint8Array ? undefined : `${where}: Uint8Array`;
  return typeof value === type ? undefined : `${where}: ${type}, got ${typeof value}`;
}

function fixtures(): string {
  for (const prefix of (process.env['AMENT_PREFIX_PATH'] ?? '').split(':').filter((p) => p !== '')) {
    const path = join(prefix, 'share', 'crom', 'test', 'cdr_fixtures.txt');
    if (existsSync(path)) return path;
  }
  throw new Error('cdr_fixtures.txt not found in AMENT_PREFIX_PATH');
}

test('what the generator says every field is, the codec gives, in every fixture', () => {
  // Only the types installed here (the fixtures were written on Rolling; messages.test.ts
  // says which are left out, and how many may be).
  const here = new Set(installedTypes().types);
  const recorded = new Map(
    readFileSync(join(dirname(fixtures()), 'cdr_fixture_hashes.txt'), 'utf8')
      .split('\n')
      .filter((l) => l.includes('\t') && !l.startsWith('#'))
      .map((l) => l.split('\t') as [string, string]),
  );
  const lines = readFileSync(fixtures(), 'utf8')
    .split('\n')
    .filter((l) => l.includes('\t'))
    .map((l) => l.split('\t') as [string, string])
    .filter(([type]) => here.has(type) && [undefined, message(type as string).hash].includes(recorded.get(type)));
  const types = new Set<string>();
  for (const [type, hex] of lines) {
    const codec = message(type as string);
    const decoded = codec.decode(Uint8Array.from(Buffer.from(hex, 'hex')));
    const why = mismatch(decoded, `Messages["${type}"]`, type);
    assert.equal(why, undefined, why);
    // And so are the defaults.
    assert.equal(mismatch(codec.create(), `Messages["${type}"]`, `${type} (defaults)`), undefined);
    types.add(type);
  }
  assert(types.size >= 245, `${types.size} types`);
});

test('the constants are the literal types the generator wrote', () => {
  let seen = 0;
  for (const [type, members] of constants) {
    if (members.size === 0) continue;
    const got = message(type as string).constants as Record<string, unknown>;
    assert.deepEqual(Object.keys(got).sort(), [...members.keys()].sort(), type);
    for (const [name, literal] of members) {
      const value = got[name];
      if (literal === 'number') assert.equal(typeof value, 'number', `${type}.${name}`);
      else if (literal.endsWith('n')) assert.equal(value, BigInt(literal.slice(0, -1)), `${type}.${name}`);
      else assert.deepEqual(value, JSON.parse(literal), `${type}.${name}`);
      seen++;
    }
  }
  assert(seen >= 50, `${seen} constants`);
});

test('services and actions are there whole, with their parts', () => {
  for (const name of ['Services', 'Actions']) assert(generated.includes(`  interface ${name} {\n`), name);
  assert(generated.includes('"example_interfaces/srv/AddTwoInts": { request: Messages["example_interfaces/srv/AddTwoInts_Request"]'));
  assert(generated.includes('"example_interfaces/action/Fibonacci": { goal: Messages["example_interfaces/action/Fibonacci_Goal"]'));
});

// Only compiled: what the types let through and what they refuse.
export function typed(c: Component): void {
  const twist = c.connectOut('/cmd_vel', 'geometry_msgs/msg/Twist');
  twist.set({ linear: { x: 0.5 }, angular: { z: 1 } });
  // @ts-expect-error a field that is not there
  twist.set({ linear: { w: 1 } });
  // @ts-expect-error a string for a float64
  twist.set({ linear: { x: '1' } });

  const header = c.connectIn('/header', 'std_msgs/msg/Header').get();
  if (header) {
    const frame: string = header.frame_id;
    const sec: number = header.stamp.sec;
    void [frame, sec];
    // @ts-expect-error read whole: no field may be missing, and none is invented
    void header.seq;
  }

  const add = c.client('/add_two_ints', 'example_interfaces/srv/AddTwoInts');
  add.call({ a: 1n, b: 2n });
  // @ts-expect-error int64 is bigint
  add.call({ a: 1 });
  void add.ask({ a: 1n }).then((r) => {
    const sum: bigint = r.sum;
    void sum;
  });
  const server = c.serve('/add_two_ints', 'example_interfaces/srv/AddTwoInts');
  const taken = server.take();
  if (taken) server.reply(taken, { sum: taken.request.a + taken.request.b });

  const fib = c.actionClient('/fibonacci', 'example_interfaces/action/Fibonacci');
  fib.send({ order: 5 });
  const sequence: number[] | undefined = fib.feedback()?.sequence;
  void sequence;
  const fibServer = c.serveAction('/fibonacci', 'example_interfaces/action/Fibonacci', { accept: (g) => g.order > 0 });
  // @ts-expect-error the result has a sequence, not an order
  fibServer.succeed({ order: 1 });

  const bytes = c.connectOut('/bytes', 'std_msgs/msg/UInt8MultiArray');
  bytes.set({ data: Uint8Array.from([1, 2]) });
  // @ts-expect-error bytes are a Uint8Array
  bytes.set({ data: [1, 2] });

  // A type not generated is a Message: anything goes, the codec checks it at run time.
  c.connectOut('/other', 'nobody_msgs/msg/Unknown').set({ anything: 1 });

  const status: 0 = message('sensor_msgs/msg/NavSatStatus').constants.STATUS_FIX;
  void status;
  const pose: MessageOf<'geometry_msgs/msg/Pose'> = { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } };
  void pose;
}

// Only compiled: the answers of --json, as crom-cli shapes them (answers.ts).
export function answers(ps: PsAnswer, mode: ModeAnswer, check: CheckAnswer): void {
  const version: 1 = ps.version;
  const period: number | undefined = ps.nodes[0]?.cycle?.period;
  const log = mode.machines[0]?.log ?? [];
  const level: 'error' | 'warning' | 'note' | undefined = check.findings[0]?.level;
  void [version, period, log, level];
  // @ts-expect-error a pid may be null: a ROS 2 node outside has none
  const pid: number = ps.nodes[0]!.pid;
  void pid;
}

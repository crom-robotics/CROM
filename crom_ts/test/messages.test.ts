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

// Messages in CDR (D-120): the codec of @crom/types, with the descriptions the core gives
// through @crom/node, against the fixtures every language shares (D-118).

import { test } from 'node:test';
import assert = require('node:assert/strict');
import { existsSync, readFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { CromError, Status, codecs } from '@crom/types';
import { describe, installedTypes, message, typeDefinition } from '@crom/node';

function fixtures(): string {
  const prefixes = (process.env['AMENT_PREFIX_PATH'] ?? '').split(':').filter((p) => p !== '');
  for (const prefix of prefixes) {
    const path = join(prefix, 'share', 'crom', 'test', 'cdr_fixtures.txt');
    if (existsSync(path)) return path;
  }
  throw new Error('cdr_fixtures.txt not found in AMENT_PREFIX_PATH');
}

// The fixtures were written on Rolling: a distribution without some of their types (a newer
// service of rosbag2 in Lyrical) checks the others, and says which were left out.
const all = readFileSync(fixtures(), 'utf8')
  .split('\n')
  .filter((l) => l.includes('\t'))
  .map((l) => l.split('\t') as [string, string]);
// And one with another definition of a type (another hash) is not of these fixtures.
const recorded = new Map(
  readFileSync(join(dirname(fixtures()), 'cdr_fixture_hashes.txt'), 'utf8')
    .split('\n')
    .filter((l) => l.includes('\t') && !l.startsWith('#'))
    .map((l) => l.split('\t') as [string, string]),
);
const { types: carried, interfaces } = installedTypes();
const installed = new Set(carried);
const actions = new Set(interfaces);
// The parts of the protocol of an action are not listed, but the core describes them as any other.
const PROTOCOL = ['_SendGoal_Request', '_SendGoal_Response', '_GetResult_Request', '_GetResult_Response', '_FeedbackMessage'];
const listed = (type: string) =>
  installed.has(type) || PROTOCOL.some((p) => type.endsWith(p) && actions.has(type.slice(0, -p.length)));
const sameHere = (type: string) => listed(type) && [undefined, describe(type).hash].includes(recorded.get(type));
// A type ROS 2 defines only in IDL (keyed types) is not read by CROM, by design.
const prefixes = (process.env['AMENT_PREFIX_PATH'] ?? '').split(':').filter((p) => p !== '');
const idlOnly = (type: string) => {
  const [pkg = '', kind = '', name = ''] = type.split('/');
  const base = (prefix: string) => join(prefix, 'share', pkg, kind, name);
  return !prefixes.some((p) => existsSync(`${base(p)}.msg`)) && prefixes.some((p) => existsSync(`${base(p)}.idl`));
};
const notHere = [...new Set(all.map(([type]) => type).filter((type) => !sameHere(type)))].sort();
const byDesign = notHere.filter(idlOnly);
const missing = notHere.filter((type) => !byDesign.includes(type));
const lines = all.filter(([type]) => !notHere.includes(type));

test('the fixtures are of types installed here', () => {
  const types = new Set(all.map(([type]) => type));
  // As in every language: at most one in twenty missing or defined otherwise (Jazzy lacks 11 of 302).
  assert(missing.length * 20 <= types.size, `${missing.length} of ${types.size} types missing or defined otherwise: ${missing}`);
  assert(byDesign.length <= 4, `defined only in IDL: ${byDesign}`);
});

const isMessageError = (e: unknown) => e instanceof CromError && e.status === Status.Message;

const SUFFIXES = ['_SendGoal_Request', '_SendGoal_Response', '_GetResult_Request', '_GetResult_Response',
  '_FeedbackMessage', '_Goal', '_Result', '_Feedback', '_Request', '_Response'];

// The hash ROS 2 generated for a type, from the JSON next to its definition.
function rosHash(type: string): string | undefined {
  const [pkg = '', kind = '', name = ''] = type.split('/');
  const suffix = kind === 'msg' ? undefined : SUFFIXES.find((s) => name.endsWith(s));
  const base = suffix ? name.slice(0, -suffix.length) : name;
  for (const prefix of (process.env['AMENT_PREFIX_PATH'] ?? '').split(':').filter((p) => p !== '')) {
    const path = join(prefix, 'share', pkg, kind, `${base}.json`);
    if (existsSync(path)) {
      const hashes = JSON.parse(readFileSync(path, 'utf8')).type_hashes as { type_name: string; hash_string: string }[];
      return hashes.find((h) => h.type_name === type)?.hash_string;
    }
  }
  return undefined;
}

// Verifies TL-1.
test('every type checked carries the hash ROS 2 generated for it', () => {
  const types = [...new Set(lines.map(([type]) => type))];
  let compared = 0;
  for (const type of types) {
    const expected = rosHash(type);
    if (expected === undefined) continue;
    assert.equal(message(type).hash, expected, type);
    compared += 1;
  }
  assert(compared * 2 >= types.length, `only ${compared} of ${types.length} with a hash of ROS 2`);
});

// Verifies TL-1.
test('every fixture survives the round trip, and every cut is an error', () => {
  const known = new Map();
  let checked = 0;
  let cuts = 0;
  const types = new Set<string>();
  lines.forEach(([type, hex], i) => {
    const codec = codecs(describe(type), known);
    const ros = Uint8Array.from(Buffer.from(hex, 'hex'));
    const ours = codec.encode(codec.decode(ros));
    const where = `line ${i + 1}: ${type}`;
    // Alignment padding aside (ROS does not zero it), what ROS wrote.
    assert(ours.length <= ros.length, where);
    for (let k = 0; k < ours.length; k++) assert(ours[k] === ros[k] || ours[k] === 0, `${where}, byte ${k}`);
    assert.deepEqual(codec.encode(codec.decode(ours)), ours, where);
    if (i % 4 === 0) {
      for (let size = 0; size < ours.length; size++) {
        assert.throws(() => codec.decode(ours.subarray(0, size)), isMessageError, `${where} cut to ${size}`);
        cuts++;
      }
    }
    types.add(type);
    checked++;
  });
  assert(
    checked >= 700 && types.size >= 250 - notHere.length && cuts >= 3000,
    `${checked} over ${types.size} types (${missing.length} not installed: ${missing}), ${cuts} cuts`,
  );
});

test('a message has its fields, its defaults and its constants, and refuses what is not one', () => {
  const Twist = message('geometry_msgs/msg/Twist');
  assert.equal(Twist, message('geometry_msgs/msg/Twist'), 'one codec per type');
  assert.equal(Twist.type, 'geometry_msgs/msg/Twist');
  assert(Twist.hash.startsWith('RIHS01_'), Twist.hash);
  const twist = Twist.create();
  assert.deepEqual(twist.linear, { x: 0, y: 0, z: 0 });
  // A misspelled field, a value of another type, a number that does not fit.
  // @ts-expect-error misspelled (the codec checks it too: a Message from elsewhere has no types)
  assert.throws(() => Twist.create({ linaer: 1 }), isMessageError);
  // @ts-expect-error a string for a float64
  assert.throws(() => Twist.encode({ ...twist, linear: { x: 'fast', y: 0, z: 0 } }), isMessageError);
  const Header = message('std_msgs/msg/Header');
  assert.throws(() => Header.encode({ stamp: { sec: 2 ** 31, nanosec: 0 }, frame_id: '' }), isMessageError);
  assert.throws(() => Header.encode({ stamp: { sec: 0, nanosec: 0 }, frame_id: 'a\0b' }), isMessageError);
  // 64-bit integers are bigint; bytes are Uint8Array.
  const Int64 = message('std_msgs/msg/Int64');
  const big = Int64.decode(Int64.encode({ data: -(2n ** 63n) }));
  assert.equal(big.data, -(2n ** 63n));
  // @ts-expect-error int64 is bigint (the codec checks it too)
  assert.throws(() => Int64.encode({ data: 1 }), isMessageError);
  const Bytes = message('std_msgs/msg/UInt8MultiArray');
  const back = Bytes.decode(Bytes.encode(Bytes.create({ data: Uint8Array.from([1, 2, 255]) })));
  assert.deepEqual(back.data, Uint8Array.from([1, 2, 255]));
  // Garbage: an error of its kind, never another exception.
  for (const junk of [new Uint8Array(0), Uint8Array.from([0, 1, 0]), Uint8Array.from([9, 9, 9, 9, 9])]) {
    assert.throws(() => Header.decode(junk), isMessageError);
  }
  assert.throws(() => message('nope/msg/Nope'), (e) => e instanceof CromError && e.status === Status.Type);
});

test('what is installed, and the text of a type as bags keep it', () => {
  const text = typeDefinition('std_msgs/msg/Header');
  assert.ok(text.includes('string frame_id') && text.includes('MSG: builtin_interfaces/Time'), text);
  const status = (t: string) => {
    try {
      typeDefinition(t);
    } catch (e) {
      return e instanceof CromError ? e.status : undefined;
    }
    return undefined;
  };
  assert.equal(status('std_msgs/msg/NoSuchType'), Status.Type);
  assert.equal(status('std_srvs/srv/SetBool_Request'), Status.Argument);
  assert.equal(status('a\0b'), Status.Argument);
  const installed = installedTypes();
  assert.equal(installed.version, 1);
  assert.ok(installed.interfaces.includes('std_srvs/srv/SetBool'));
  assert.ok(!installed.types.includes('std_srvs/srv/SetBool'), 'a whole service is no type');
  assert.ok(installed.types.includes('std_msgs/msg/Header') && installed.types.includes('std_srvs/srv/SetBool_Request'));
  assert.deepEqual(installed.types, [...installed.types].sort());
});

test('a string with a lone surrogate is refused, with and without isWellFormed (Node 18)', () => {
  const codec = message('std_msgs/msg/String');
  const check = () => {
    for (const good of ['', 'plain', 'año', '😀', 'a😀b']) {
      assert.equal(codec.decode(codec.encode({ data: good }))['data'], good, good);
    }
    for (const bad of ['\uD800', 'a\uDC00b', '\uDC00\uD800', 'x\uD83D', '\uDE00y']) {
      assert.throws(
        () => codec.encode({ data: bad }),
        (e: unknown) => e instanceof CromError && e.message.includes('cannot be encoded as UTF-8'),
        JSON.stringify(bad),
      );
    }
  };
  check();
  // As in Node 18, which has no String.prototype.isWellFormed.
  const proto = String.prototype as { isWellFormed?: unknown };
  const own = proto.isWellFormed;
  delete proto.isWellFormed;
  try {
    check();
  } finally {
    if (own !== undefined) proto.isWellFormed = own;
  }
});

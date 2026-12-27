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

// Messages in CDR, as ROS 2 sends them, from the description of their type that the core
// gives (crom_describe_type): no generation step, and nothing native, so it runs in a
// browser too. A message is a plain object; 64-bit integers are bigint, bytes Uint8Array.

import { CromError, Status } from './errors.ts';
import type { Draft } from './maps.ts';

/** The description of a type, as the core gives it. */
export interface TypeDescription {
  /** Name of the requested ROS type. */
  type: string;
  /** Type hash reported for the requested type. */
  hash: string;
  /** Definitions of the requested type and the types it depends on. */
  types: Record<string, { fields: FieldDescription[]; constants: ConstantDescription[] }>;
}

/** Description of one field in a ROS type. */
export interface FieldDescription {
  /** Field name. */
  name: string;
  /** ROS name of the field's scalar or element type. */
  base: string;
  /** Name of the nested message type, or null for a primitive. */
  nested: string | null;
  /** Whether the field is scalar, a fixed array, a bounded sequence or an unbounded sequence. */
  arity: 'single' | 'array' | 'bounded' | 'unbounded';
  /** Fixed array length or sequence bound, if applicable. */
  size: number | null;
  /** Maximum string length, when the field has one. */
  string_bound: number | null;
  /** Default value as text, or null if none is declared. */
  default: string | null;
}

/** Description of a named constant in a ROS type. */
export interface ConstantDescription {
  /** Constant name. */
  name: string;
  /** ROS type name of the constant. */
  base: string;
  /** Value of the constant. */
  value: unknown;
}

/** A message: its fields by name. */
export type Message = Record<string, unknown>;

const HEADER = [0x00, 0x01, 0x00, 0x00];

// keyword -> size, integer, 64 bits (bigint), lowest, highest
const NUMBERS: Record<string, { size: number; integer: boolean; big: boolean; low: number | bigint; high: number | bigint }> = {
  int8: { size: 1, integer: true, big: false, low: -(2 ** 7), high: 2 ** 7 - 1 },
  uint8: { size: 1, integer: true, big: false, low: 0, high: 2 ** 8 - 1 },
  byte: { size: 1, integer: true, big: false, low: 0, high: 2 ** 8 - 1 },
  char: { size: 1, integer: true, big: false, low: 0, high: 2 ** 8 - 1 },
  int16: { size: 2, integer: true, big: false, low: -(2 ** 15), high: 2 ** 15 - 1 },
  uint16: { size: 2, integer: true, big: false, low: 0, high: 2 ** 16 - 1 },
  int32: { size: 4, integer: true, big: false, low: -(2 ** 31), high: 2 ** 31 - 1 },
  uint32: { size: 4, integer: true, big: false, low: 0, high: 2 ** 32 - 1 },
  int64: { size: 8, integer: true, big: true, low: -(2n ** 63n), high: 2n ** 63n - 1n },
  uint64: { size: 8, integer: true, big: true, low: 0n, high: 2n ** 64n - 1n },
  float32: { size: 4, integer: false, big: false, low: 0, high: 0 },
  float64: { size: 8, integer: false, big: false, low: 0, high: 0 },
};
const BYTES = new Set(['uint8', 'byte', 'char']);

function fail(text: string): never {
  throw new CromError(Status.Message, text);
}

const utf8 = new TextEncoder();
const fromUtf8 = new TextDecoder('utf-8', { fatal: true });

class Field {
  readonly name: string;
  readonly base: string;
  readonly nested: string | null;
  readonly arity: FieldDescription['arity'];
  readonly size: number;
  readonly stringBound: number | null;
  readonly defaultText: string | null;
  codec: Codec | null = null;

  constructor(d: FieldDescription) {
    this.name = d.name;
    this.base = d.base;
    this.nested = d.nested;
    this.arity = d.arity;
    this.size = d.size ?? 0;
    this.stringBound = d.string_bound;
    this.defaultText = d.default;
  }

  elementDefault(): unknown {
    if (this.base === 'nested') return this.codec!.create();
    if (this.base === 'bool') return false;
    if (this.base === 'string' || this.base === 'wstring') return '';
    const n = NUMBERS[this.base]!;
    return n.big ? 0n : 0;
  }

  initial(): unknown {
    if (this.arity === 'single') {
      if (this.defaultText === null || this.base === 'nested') return this.elementDefault();
      return this.writtenDefault(this.defaultText);
    }
    if (BYTES.has(this.base)) return new Uint8Array(this.arity === 'array' ? this.size : 0);
    if (this.arity === 'array') return Array.from({ length: this.size }, () => this.elementDefault());
    return [];
  }

  private writtenDefault(text: string): unknown {
    if (this.base === 'bool') {
      if (['true', 'True', '1'].includes(text)) return true;
      if (['false', 'False', '0'].includes(text)) return false;
    } else if (this.base === 'string' || this.base === 'wstring') {
      const quoted = text.length >= 2 && text[0] === text[text.length - 1] && (text[0] === '"' || text[0] === "'");
      return quoted ? text.slice(1, -1) : text;
    } else {
      const n = NUMBERS[this.base]!;
      if (n.big && /^-?\d+$/.test(text)) return BigInt(text);
      const value = Number(text);
      if (text.trim() !== '' && !Number.isNaN(value) && (!n.integer || Number.isInteger(value))) return value;
    }
    throw new CromError(Status.Type, `field '${this.name}': cannot use the default value '${text}'`);
  }

  minSize(): number {
    const n = NUMBERS[this.base];
    if (n) return n.size;
    return this.base === 'string' || this.base === 'wstring' ? 4 : 1;
  }
}

// Builds a message; alignment counts from the end of the header.
class Writer {
  private buffer = new Uint8Array(64);
  private view = new DataView(this.buffer.buffer);
  length = 0;

  constructor() {
    this.bytes(Uint8Array.from(HEADER));
  }

  private room(more: number): void {
    if (this.length + more <= this.buffer.length) return;
    let size = this.buffer.length * 2;
    while (size < this.length + more) size *= 2;
    const grown = new Uint8Array(size);
    grown.set(this.buffer.subarray(0, this.length));
    this.buffer = grown;
    this.view = new DataView(grown.buffer);
  }

  align(size: number): void {
    const misplaced = (this.length - 4) % size;
    if (misplaced) this.zeros(size - misplaced);
  }

  zeros(count: number): void {
    this.room(count);
    this.buffer.fill(0, this.length, this.length + count);
    this.length += count;
  }

  byte(value: number): void {
    this.room(1);
    this.buffer[this.length++] = value;
  }

  bytes(data: Uint8Array): void {
    this.room(data.length);
    this.buffer.set(data, this.length);
    this.length += data.length;
  }

  count(n: number): void {
    if (n > 0xffffffff) fail('a sequence is too long for a message');
    this.align(4);
    this.number('uint32', n);
  }

  number(base: string, value: number | bigint): void {
    const n = NUMBERS[base]!;
    this.align(n.size);
    this.room(n.size);
    const at = this.length;
    const v = this.view;
    switch (base) {
      case 'int8': v.setInt8(at, value as number); break;
      case 'uint8': case 'byte': case 'char': v.setUint8(at, value as number); break;
      case 'int16': v.setInt16(at, value as number, true); break;
      case 'uint16': v.setUint16(at, value as number, true); break;
      case 'int32': v.setInt32(at, value as number, true); break;
      case 'uint32': v.setUint32(at, value as number, true); break;
      case 'int64': v.setBigInt64(at, value as bigint, true); break;
      case 'uint64': v.setBigUint64(at, value as bigint, true); break;
      case 'float32': v.setFloat32(at, value as number, true); break;
      case 'float64': v.setFloat64(at, value as number, true); break;
    }
    this.length += n.size;
  }

  done(): Uint8Array {
    return this.buffer.slice(0, this.length);
  }
}

class Reader {
  private readonly data: Uint8Array;
  private readonly view: DataView;
  position = 4;

  constructor(data: unknown) {
    if (!(data instanceof Uint8Array)) fail(`expected bytes (Uint8Array), got ${kind(data)}`);
    this.data = data;
    this.view = new DataView(data.buffer, data.byteOffset, data.byteLength);
    if (data.length < 4) fail('the message is shorter than its header');
    if (data[0] !== 0 || data[1] !== 1) fail('unsupported message encoding');
  }

  get left(): number {
    return this.data.length - this.position;
  }

  align(size: number): void {
    const misplaced = (this.position - 4) % size;
    if (misplaced) {
      this.position += size - misplaced;
      if (this.position > this.data.length) fail('the message is truncated');
    }
  }

  take(size: number): number {
    const start = this.position;
    if (size > this.data.length - start) fail('the message is truncated');
    this.position = start + size;
    return start;
  }

  bytes(count: number): Uint8Array {
    const start = this.take(count);
    return this.data.slice(start, start + count);
  }

  count(minSize: number): number {
    this.align(4);
    const n = this.view.getUint32(this.take(4), true);
    if (n > Math.floor(this.left / Math.max(minSize, 1))) fail('the message is truncated');
    return n;
  }

  number(base: string): number | bigint {
    const n = NUMBERS[base]!;
    this.align(n.size);
    const at = this.take(n.size);
    const v = this.view;
    switch (base) {
      case 'int8': return v.getInt8(at);
      case 'uint8': case 'byte': case 'char': return v.getUint8(at);
      case 'int16': return v.getInt16(at, true);
      case 'uint16': return v.getUint16(at, true);
      case 'int32': return v.getInt32(at, true);
      case 'uint32': return v.getUint32(at, true);
      case 'int64': return v.getBigInt64(at, true);
      case 'uint64': return v.getBigUint64(at, true);
      case 'float32': return v.getFloat32(at, true);
      default: return v.getFloat64(at, true);
    }
  }
}

function kind(value: unknown): string {
  if (value === null) return 'null';
  if (Array.isArray(value)) return 'array';
  if (value instanceof Uint8Array) return 'Uint8Array';
  return typeof value;
}

function putNumber(w: Writer, f: Field, value: unknown, where: string): void {
  const n = NUMBERS[f.base]!;
  if (n.big) {
    if (typeof value !== 'bigint') fail(`${where}: expected a bigint, got ${kind(value)}`);
    if (value < (n.low as bigint) || value > (n.high as bigint)) fail(`${where}: ${value} does not fit in ${f.base}`);
  } else {
    if (typeof value !== 'number') fail(`${where}: expected a number, got ${kind(value)}`);
    if (f.base === 'float32' && Number.isFinite(value) && Math.abs(value) > 3.4028234663852886e38) {
      fail(`${where}: ${value} does not fit in float32`);
    }
    if (n.integer) {
      if (!Number.isInteger(value)) fail(`${where}: expected an integer, got ${value}`);
      if (value < (n.low as number) || value > (n.high as number)) fail(`${where}: ${value} does not fit in ${f.base}`);
    }
  }
  w.number(f.base, value as number | bigint);
}

// A lone surrogate, which neither UTF-8 nor UTF-16 can carry.
const LONE_SURROGATE = /[\uD800-\uDBFF](?![\uDC00-\uDFFF])|(?<![\uD800-\uDBFF])[\uDC00-\uDFFF]/;

// `String.prototype.isWellFormed`, which Node 18 (Jazzy) does not have.
function wellFormed(value: string): boolean {
  const own = (value as { isWellFormed?: () => boolean }).isWellFormed;
  return own !== undefined ? own.call(value) : !LONE_SURROGATE.test(value);
}

function putString(w: Writer, f: Field, value: unknown, where: string): void {
  if (typeof value !== 'string') fail(`${where}: expected a string, got ${kind(value)}`);
  if (value.includes('\0')) fail(`${where}: a string cannot contain a NUL character`);
  if (!wellFormed(value)) fail(`${where}: the string cannot be encoded as UTF-8`);
  // The bound counts characters, as in Python and the core (code points).
  if (f.stringBound !== null && [...value].length > f.stringBound) {
    fail(`${where}: length ${[...value].length} exceeds the bound ${f.stringBound}`);
  }
  const encoded = utf8.encode(value);
  w.count(encoded.length + 1);
  w.bytes(encoded);
  w.byte(0);
}

// A wstring: the count of its UTF-16 units, then each one in four bytes (as ROS 2 puts it
// on the wire). A string of JavaScript is UTF-16 already; a bound counts its units.
function putWString(w: Writer, f: Field, value: unknown, where: string): void {
  if (typeof value !== 'string') fail(`${where}: expected a string, got ${kind(value)}`);
  if (value.includes('\0')) fail(`${where}: a string cannot contain a NUL character`);
  if (!wellFormed(value)) fail(`${where}: the string cannot be encoded as UTF-16`);
  if (f.stringBound !== null && value.length > f.stringBound) {
    fail(`${where}: length ${value.length} exceeds the bound ${f.stringBound}`);
  }
  w.count(value.length);
  for (let i = 0; i < value.length; i++) w.number('uint32', value.charCodeAt(i));
}

function putElement(w: Writer, f: Field, value: unknown, where: string): void {
  if (f.base === 'nested') {
    f.codec!.encodeInto(w, value, where);
  } else if (f.base === 'bool') {
    if (typeof value !== 'boolean') fail(`${where}: expected a boolean, got ${kind(value)}`);
    w.byte(value ? 1 : 0);
  } else if (f.base === 'string') {
    putString(w, f, value, where);
  } else if (f.base === 'wstring') {
    putWString(w, f, value, where);
  } else {
    putNumber(w, f, value, where);
  }
}

function getString(r: Reader, f: Field, where: string): string {
  const count = r.count(1);
  let raw = r.bytes(count);
  // The length counts a terminating NUL; zero means an empty string without one.
  if (count) {
    if (raw[count - 1] !== 0) fail('string without terminator');
    raw = raw.subarray(0, count - 1);
  }
  let value: string;
  try {
    value = fromUtf8.decode(raw);
  } catch {
    fail('string is not UTF-8');
  }
  if (value.includes('\0')) fail('a string cannot contain a NUL character');
  if (f.stringBound !== null && [...value].length > f.stringBound) {
    fail(`${where}: length ${[...value].length} exceeds the bound ${f.stringBound}`);
  }
  return value;
}

function getWString(r: Reader, f: Field, where: string): string {
  const units = r.count(4);
  if (f.stringBound !== null && units > f.stringBound) {
    fail(`${where}: length ${units} exceeds the bound ${f.stringBound}`);
  }
  const code = new Array<number>(units);
  for (let i = 0; i < units; i++) {
    const unit = r.number('uint32') as number;
    if (unit > 0xffff) fail('a wstring unit that is not UTF-16');
    code[i] = unit;
  }
  let value = '';
  for (let i = 0; i < units; i += 8192) value += String.fromCharCode(...code.slice(i, i + 8192));
  if (!wellFormed(value)) fail('a wstring that is not UTF-16');
  if (value.includes('\0')) fail('a string cannot contain a NUL character');
  return value;
}

function getElement(r: Reader, f: Field, where: string): unknown {
  if (f.base === 'nested') return f.codec!.decodeFrom(r);
  if (f.base === 'bool') {
    const byte = r.bytes(1)[0]!;
    if (byte > 1) fail('invalid boolean');
    return byte === 1;
  }
  if (f.base === 'string') return getString(r, f, where);
  if (f.base === 'wstring') return getWString(r, f, where);
  return r.number(f.base);
}

/** How the messages of one type are made, encoded and decoded; `T` is its static type
 * (generated by `crom generate ts`), `C` that of its constants. */
export class Codec<T = Message, C = Readonly<Record<string, unknown>>> {
  /** Name of the ROS message type. */
  readonly type: string;
  /** Type hash associated with the codec. */
  hash: string;
  /** Named constants associated with the ROS type. */
  readonly constants: C;
  private readonly fields: Field[];
  private readonly names: Set<string>;

  /** @internal Build codecs from a type description rather than constructing their fields by hand. */
  constructor(type: string, hash: string, fields: Field[], constants: Record<string, unknown>) {
    this.type = type;
    this.hash = hash;
    this.fields = fields;
    this.names = new Set(fields.map((f) => f.name));
    this.constants = Object.freeze(constants) as C;
  }

  /** A message with every field at its default, changed by `values`. */
  create(values: Draft<T> = {} as Draft<T>): T {
    const message: Message = {};
    for (const f of this.fields) message[f.name] = f.initial();
    for (const [name, value] of Object.entries(values as Message)) {
      // A misspelled field must not pass silently.
      if (!this.names.has(name)) throw new CromError(Status.Message, `${this.type} has no field '${name}'`);
      message[name] = value;
    }
    return message as T;
  }

  /** The message in CDR, as ROS 2 sends it. */
  encode(message: Draft<T>): Uint8Array {
    const w = new Writer();
    this.encodeInto(w, message, this.type);
    return w.done();
  }

  /** A message from CDR; CromError (Status.Message) if the bytes are not one. */
  decode(data: Uint8Array): T {
    return this.decodeFrom(new Reader(data)) as T;
  }

  /** @internal */
  encodeInto(w: Writer, message: unknown, where: string): void {
    if (typeof message !== 'object' || message === null || Array.isArray(message) || message instanceof Uint8Array) {
      fail(`${where}: expected ${this.type}, got ${kind(message)}`);
    }
    const m = message as Message;
    for (const name of Object.keys(m)) {
      if (!this.names.has(name)) fail(`${where}: ${this.type} has no field '${name}'`);
    }
    if (this.fields.length === 0) {
      // Placeholder member of an empty structure.
      w.byte(0);
      return;
    }
    for (const f of this.fields) {
      const at = `${this.type}.${f.name}`;
      const value = m[f.name] === undefined ? f.initial() : m[f.name];
      if (f.arity === 'single') {
        putElement(w, f, value, at);
        continue;
      }
      let count: number;
      if (BYTES.has(f.base)) {
        if (!(value instanceof Uint8Array)) fail(`${at}: expected bytes (Uint8Array), got ${kind(value)}`);
        count = value.length;
      } else {
        if (!Array.isArray(value)) fail(`${at}: expected an array, got ${kind(value)}`);
        count = value.length;
      }
      if (f.arity === 'array') {
        if (count !== f.size) fail(`${at}: length ${count}, expected ${f.size}`);
      } else {
        if (f.arity === 'bounded' && count > f.size) fail(`${at}: length ${count} exceeds the bound ${f.size}`);
        w.count(count);
      }
      if (BYTES.has(f.base)) {
        w.bytes(value as Uint8Array);
      } else {
        for (const item of value as unknown[]) putElement(w, f, item, at);
      }
    }
  }

  /** @internal */
  decodeFrom(r: Reader): Message {
    const message: Message = {};
    if (this.fields.length === 0) {
      r.take(1);
      return message;
    }
    for (const f of this.fields) {
      const at = `${this.type}.${f.name}`;
      if (f.arity === 'single') {
        message[f.name] = getElement(r, f, at);
        continue;
      }
      let count: number;
      if (f.arity === 'array') {
        count = f.size;
      } else {
        count = r.count(f.minSize());
        if (f.arity === 'bounded' && count > f.size) fail(`${at}: length ${count} exceeds the bound ${f.size}`);
      }
      if (BYTES.has(f.base)) {
        message[f.name] = r.bytes(count);
      } else {
        const items: unknown[] = [];
        for (let i = 0; i < count; i++) items.push(getElement(r, f, at));
        message[f.name] = items;
      }
    }
    return message;
  }
}

function constant(d: ConstantDescription): unknown {
  const n = NUMBERS[d.base];
  if (n?.big && (typeof d.value === 'number' || typeof d.value === 'string')) return BigInt(d.value);
  if ((d.base === 'float32' || d.base === 'float64') && typeof d.value === 'string') return Number(d.value);
  return d.value;
}

/** The codecs of a description: of its type and of every type inside it, by name. */
export function codecs(description: TypeDescription, known: Map<string, Codec> = new Map()): Codec {
  const build = (name: string, building: Set<string>): Codec => {
    const ready = known.get(name);
    if (ready) return ready;
    if (building.has(name)) throw new CromError(Status.Type, `${name} contains itself`);
    const entry = description.types[name];
    if (!entry) throw new CromError(Status.Type, `${name} is not in the description of ${description.type}`);
    building.add(name);
    const fields = entry.fields.map((d) => new Field(d));
    const constants: Record<string, unknown> = {};
    for (const c of entry.constants) {
      if (!fields.some((f) => f.name === c.name)) constants[c.name] = constant(c);
    }
    for (const f of fields) {
      if (f.base === 'nested') f.codec = build(f.nested!, building);
      else if (f.base !== 'bool' && f.base !== 'string' && f.base !== 'wstring' && !NUMBERS[f.base]) {
        throw new CromError(Status.Type, `${name}: field '${f.name}': unknown type ${f.base}`);
      }
    }
    building.delete(name);
    const codec = new Codec(name, name === description.type ? description.hash : '', fields, constants);
    known.set(name, codec);
    return codec;
  };
  const codec = build(description.type, new Set());
  // A codec first built inside another one learns its own hash here.
  if (!codec.hash) codec.hash = description.hash;
  return codec;
}

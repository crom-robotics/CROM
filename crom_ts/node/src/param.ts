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

// Parameters (D-120): a value with a name, a type and limits, read when the component
// wants and changed from outside (`ros2 param`) between cycles. No callback.

import { CromError, Status } from '@crom/types';
import { check, koffi, lib, taken, text } from './lib.ts';

const CParamValue = koffi.struct('crom_param_value_t', {
  type: 'uint8_t',
  bool_value: 'uint8_t',
  integer_value: 'int64_t',
  double_value: 'double',
  string_value: 'const char *',
  array: 'const void *',
  count: 'size_t',
});
const CParamOptions = koffi.struct('crom_param_options_t', {
  size: 'size_t',
  description: 'const char *',
  read_only: 'uint8_t',
  has_range: 'uint8_t',
  required: 'uint8_t',
  min: 'double',
  max: 'double',
});
export const PARAM_LAYOUT: Record<string, unknown> = { crom_param_value_t: CParamValue, crom_param_options_t: CParamOptions };

const declare = lib.func('int crom_param_declare(void *, const char *, const crom_param_value_t *, const crom_param_options_t *, _Out_ void **)');
const destroy = lib.func('void crom_param_destroy(void *)');
const get = lib.func('int crom_param_get(void *, _Out_ crom_param_value_t *)');
const updated = lib.func('int crom_param_updated(void *, _Out_ bool *)');
const namesOf = lib.func('int crom_component_parameter_names(void *, _Out_ void **)');
const find = lib.func('int crom_param_find(void *, const char *, _Out_ void **)');
const freeze = lib.func('int crom_component_freeze_parameters(void *, const char *)');
const set = lib.func('int crom_param_set(void *, const crom_param_value_t *)');
const given = lib.func('int crom_param_given(void *, const char *, _Out_ bool *)');

/** The types a parameter can have, with the numbers of rcl_interfaces/msg/ParameterType. */
export const PARAM_TYPES = {
  bool: 1,
  integer: 2,
  double: 3,
  string: 4,
  byte_array: 5,
  bool_array: 6,
  integer_array: 7,
  double_array: 8,
  string_array: 9,
} as const;
/** A supported parameter value kind. */
export type ParamType = keyof typeof PARAM_TYPES;
/** A value of a parameter: integers are bigint, as in messages; numbers are doubles. */
export type ParamValue = boolean | bigint | number | string | Uint8Array | boolean[] | bigint[] | number[] | string[];

const INT64_MIN = -(2n ** 63n);
const INT64_MAX = 2n ** 63n - 1n;
const isInt64 = (v: unknown): v is bigint => typeof v === 'bigint' && v >= INT64_MIN && v <= INT64_MAX;

/** The type of a value as a parameter; undefined if it cannot tell (an empty array). */
export function typeOf(value: unknown): number | undefined {
  if (typeof value === 'boolean') return PARAM_TYPES.bool;
  if (typeof value === 'bigint') return PARAM_TYPES.integer;
  if (typeof value === 'number') return PARAM_TYPES.double;
  if (typeof value === 'string') return PARAM_TYPES.string;
  if (value instanceof Uint8Array) return PARAM_TYPES.byte_array;
  if (Array.isArray(value) && value.length > 0) {
    if (value.every((v) => typeof v === 'boolean')) return PARAM_TYPES.bool_array;
    if (value.every((v) => typeof v === 'bigint')) return PARAM_TYPES.integer_array;
    if (value.every((v) => typeof v === 'number')) return PARAM_TYPES.double_array;
    if (value.every((v) => typeof v === 'string')) return PARAM_TYPES.string_array;
  }
  return undefined;
}

const encoder = new TextEncoder();

// The C value of `value` as a parameter of type `kind`, and the memory it points to, which
// is freed after the call.
/** @internal */
export class CValue {
  readonly value: Record<string, unknown>;
  private readonly owned: unknown[] = [];

  constructor(value: unknown, kind: number, what: string) {
    const wrong = () => new CromError(Status.Argument, `${what}: ${String(value)} is not a value of that type`);
    const v: Record<string, unknown> = { type: kind, bool_value: 0, integer_value: 0n, double_value: 0, string_value: null, array: null, count: 0 };
    this.value = v;
    const text = (s: unknown): string => {
      if (typeof s !== 'string') throw wrong();
      if (s.includes('\0')) throw new CromError(Status.Argument, `${what}: a text contains a NUL character`);
      return s;
    };
    const items = (type: string, list: unknown[]) => {
      const memory = koffi.alloc(type, Math.max(list.length, 1));
      this.owned.push(memory);
      if (list.length) koffi.encode(memory, type, list, list.length);
      v['array'] = memory;
      v['count'] = list.length;
    };
    try {
      switch (kind) {
        case PARAM_TYPES.bool:
          if (typeof value !== 'boolean') throw wrong();
          v['bool_value'] = value ? 1 : 0;
          break;
        case PARAM_TYPES.integer:
          if (!isInt64(value)) throw wrong();
          v['integer_value'] = value;
          break;
        case PARAM_TYPES.double:
          if (typeof value !== 'number') throw wrong();
          v['double_value'] = value;
          break;
        case PARAM_TYPES.string:
          v['string_value'] = text(value);
          break;
        case PARAM_TYPES.byte_array:
          if (!(value instanceof Uint8Array)) throw wrong();
          items('uint8_t', [...value]);
          break;
        default: {
          if (!Array.isArray(value)) throw wrong();
          if (kind === PARAM_TYPES.bool_array) {
            if (!value.every((x) => typeof x === 'boolean')) throw wrong();
            items('uint8_t', value.map((x) => (x ? 1 : 0)));
          } else if (kind === PARAM_TYPES.integer_array) {
            if (!value.every(isInt64)) throw wrong();
            items('int64_t', value);
          } else if (kind === PARAM_TYPES.double_array) {
            if (!value.every((x) => typeof x === 'number')) throw wrong();
            items('double', value);
          } else if (kind === PARAM_TYPES.string_array) {
            // Each text in memory of its own, NUL-terminated, and an array of pointers to them.
            const pointers = value.map((x) => {
              const bytes = encoder.encode(text(x));
              const memory = koffi.alloc('uint8_t', bytes.length + 1);
              this.owned.push(memory);
              koffi.encode(memory, 'uint8_t', [...bytes, 0], bytes.length + 1);
              return memory;
            });
            items('void *', pointers);
          } else {
            throw wrong();
          }
        }
      }
    } catch (e) {
      this.free();
      throw e;
    }
  }

  free(): void {
    for (const memory of this.owned.splice(0)) koffi.free(memory);
  }
}

function fromC(v: Record<string, unknown>): ParamValue {
  const count = Number(v['count']);
  const array = v['array'];
  const list = (type: string): unknown[] => (count === 0 || !array ? [] : Array.from(koffi.decode(array, type, count) as ArrayLike<unknown>));
  switch (Number(v['type'])) {
    case PARAM_TYPES.bool:
      return Number(v['bool_value']) !== 0;
    case PARAM_TYPES.integer:
      return BigInt(v['integer_value'] as number | bigint);
    case PARAM_TYPES.double:
      return Number(v['double_value']);
    case PARAM_TYPES.string:
      return (v['string_value'] as string | null) ?? '';
    case PARAM_TYPES.byte_array:
      return Uint8Array.from(list('uint8_t') as number[]);
    case PARAM_TYPES.bool_array:
      return (list('uint8_t') as number[]).map((x) => x !== 0);
    case PARAM_TYPES.integer_array:
      return (list('int64_t') as (number | bigint)[]).map((x) => BigInt(x));
    case PARAM_TYPES.double_array:
      return list('double') as number[];
    case PARAM_TYPES.string_array:
      return list('const char *') as string[];
    default:
      throw new CromError(Status.Internal, `a parameter of an unknown type ${String(v['type'])}`);
  }
}

/** @internal The names of the parameters declared so far in `component`, in order (D-146). */
export function paramNames(component: unknown): string[] {
  const out: unknown[] = [null];
  check(namesOf(component, out));
  const listed = taken(out[0]);
  return listed === '' ? [] : listed.split('\n');
}

/** @internal Every parameter declared so far in `component` with its value now, by name. */
export function paramValues(component: unknown): Record<string, ParamValue> {
  return Object.fromEntries(
    paramNames(component).map((name) => {
      const out: unknown[] = [null];
      check(find(component, name, out));
      try {
        const v: Record<string, unknown> = {};
        check(get(out[0], v));
        return [name, fromC(v)];
      } finally {
        destroy(out[0]);
      }
    }),
  );
}

/** @internal No parameter of `component` changes from now on, saying `reason`; null: they do. */
export function freezeParameters(component: unknown, reason: string | null): void {
  check(freeze(component, reason === null ? null : text(reason, 'the reason')));
}

/** What a parameter admits. */
export interface ParamOptions {
  /** What it is for. */
  description?: string;
  /** Nobody changes it after it is declared. */
  readOnly?: boolean;
  /** The limits of a number: [min, max]. */
  range?: [number, number];
  /** Its type, for a default that does not say it (an empty array), or an integer
   * given as a number. */
  type?: ParamType;
  /** No value of its own: one must be given from outside (the default says its type). */
  required?: boolean;
}

/** A parameter of a component: the component reads it when it wants; a change asked from
 * outside is checked against what was declared and applied between cycles. */
export class Param {
  /** Name of the declared parameter. */
  readonly name: string;
  /** Whether its value was given from outside when the program started (`-p name:=value` or
   * a parameter file), not taken from the default. */
  readonly given: boolean;
  /** @internal */ handle: unknown;
  private readonly kind: number;

  /** @internal */
  constructor(component: unknown, name: string, defaultValue: unknown, options: ParamOptions) {
    const what = `parameter '${name}'`;
    if (options.type !== undefined && !(options.type in PARAM_TYPES)) {
      throw new CromError(Status.Argument, `the type of a parameter is one of ${Object.keys(PARAM_TYPES).join(', ')}`);
    }
    let value = defaultValue;
    let kind = options.type !== undefined ? PARAM_TYPES[options.type] : typeOf(value);
    if (kind === undefined) throw new CromError(Status.Argument, `${what}: ${String(value)} does not say its type (see the type option)`);
    // An integer written as a number, when its type says so.
    if (kind === PARAM_TYPES.integer && typeof value === 'number' && Number.isSafeInteger(value)) value = BigInt(value);
    if (kind === PARAM_TYPES.integer_array && Array.isArray(value) && value.every((x) => typeof x === 'number' && Number.isSafeInteger(x))) {
      value = value.map((x) => BigInt(x as number));
    }
    const opts: Record<string, unknown> = {
      size: koffi.sizeof(CParamOptions),
      description: options.description ?? '',
      read_only: options.readOnly ? 1 : 0,
      required: options.required ? 1 : 0,
      has_range: 0,
      min: 0,
      max: 0,
    };
    if (typeof opts['description'] !== 'string' || (opts['description'] as string).includes('\0')) {
      throw new CromError(Status.Argument, `${what}: the description is not a text`);
    }
    if (options.range !== undefined) {
      const r = options.range;
      if (!Array.isArray(r) || r.length !== 2 || !r.every((x) => typeof x === 'number')) {
        throw new CromError(Status.Argument, 'range is two numbers: [min, max]');
      }
      opts['has_range'] = 1;
      opts['min'] = r[0];
      opts['max'] = r[1];
    }
    const c = new CValue(value, kind, what);
    try {
      const out: unknown[] = [null];
      check(declare(component, name, c.value, opts, out));
      this.handle = out[0];
    } finally {
      c.free();
    }
    this.name = name;
    this.kind = kind;
    // Said once, when the program started: it does not change.
    const told = [false];
    try {
      check(given(component, name, told));
    } catch (e) {
      this.close();
      throw e;
    }
    this.given = told[0] === true;
  }

  /** Its value. */
  get(): ParamValue {
    const v: Record<string, unknown> = {};
    check(get(this.open(), v));
    return fromC(v);
  }

  /** Its value: the same as get(). */
  get value(): ParamValue {
    return this.get();
  }

  /** Whether it changed since get() last read it. */
  updated(): boolean {
    const out = [false];
    check(updated(this.open(), out));
    return out[0] === true;
  }

  /** Changes it from inside the component: checked like a change from outside. */
  set(value: ParamValue): void {
    let given: unknown = value;
    if (this.kind === PARAM_TYPES.integer && typeof value === 'number' && Number.isSafeInteger(value)) given = BigInt(value);
    const c = new CValue(given, this.kind, `parameter '${this.name}'`);
    try {
      check(set(this.open(), c.value));
    } finally {
      c.free();
    }
  }

  /** Lets go of the handle; the parameter stays declared while its component lives. */
  close(): void {
    if (this.handle) destroy(this.handle);
    this.handle = null;
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, `parameter '${this.name}' is closed`);
    return this.handle;
  }
}

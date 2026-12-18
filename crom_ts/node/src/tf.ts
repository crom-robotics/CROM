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

// Transforms between frames (D-120): a buffer read from /tf and /tf_static that the cycles
// of the component keep up to date, and what tells where frames are. A lookup never waits.

import { CromError, Status } from '@crom/types';
import { check, koffi, lastError, lib } from './lib.ts';

const CTransform = koffi.struct('crom_transform_t', { translation: koffi.array('double', 3), rotation: koffi.array('double', 4) });
const CStamped = koffi.struct('crom_stamped_transform_t', { transform: CTransform, stamp_ns: 'int64_t', extrapolated: 'bool' });
export const TF_LAYOUT: Record<string, unknown> = { crom_transform_t: CTransform, crom_stamped_transform_t: CStamped };

const tfCreate = lib.func('int crom_tf_create(void *, _Out_ void **)');
const tfDestroy = lib.func('void crom_tf_destroy(void *)');
const tfUpdate = lib.func('int crom_tf_update(void *)');
const tfAt = lib.func('int crom_tf_at(void *, const char *, const char *, int64_t, _Out_ crom_stamped_transform_t *)');
const tfLatest = lib.func('int crom_tf_latest(void *, const char *, const char *, _Out_ crom_stamped_transform_t *)');
const tfAtThrough = lib.func('int crom_tf_at_through(void *, const char *, int64_t, const char *, int64_t, const char *, _Out_ crom_stamped_transform_t *)');
const tfSet = lib.func('int crom_tf_set(void *, const char *, const char *, int64_t, const crom_transform_t *, bool, _Out_ bool *)');
const broadcasterCreate = lib.func('int crom_tf_broadcaster_create(void *, _Out_ void **)');
const broadcasterDestroy = lib.func('void crom_tf_broadcaster_destroy(void *)');
const tfSend = lib.func('int crom_tf_send(void *, const char *, const char *, int64_t, const crom_transform_t *)');
const tfSendStatic = lib.func('int crom_tf_send_static(void *, const char *, const char *, const crom_transform_t *)');
const then = lib.func('int crom_transform_then(const crom_transform_t *, const crom_transform_t *, _Out_ crom_transform_t *)');
const inverse = lib.func('int crom_transform_inverse(const crom_transform_t *, _Out_ crom_transform_t *)');
const apply = lib.func('int crom_transform_apply(const crom_transform_t *, _Inout_ double *)');
const fromXyYaw = lib.func('int crom_transform_from_xy_yaw(double, double, double, _Out_ crom_transform_t *)');
const yaw = lib.func('double crom_transform_yaw(const crom_transform_t *)');


type Three = [number, number, number];
type Four = [number, number, number, number];

function numbers(values: unknown, count: number, what: string): number[] {
  if (!Array.isArray(values) || values.length !== count || !values.every((v) => typeof v === 'number' && Number.isFinite(v))) {
    throw new CromError(Status.Argument, `${what} must be ${count} numbers`);
  }
  return values as number[];
}

/** A rigid transform between two frames: a rotation, then a translation. The math is the
 * core's. */
export class Transform {
  /** x, y, z. */
  readonly translation: Three;
  /** A unit quaternion: x, y, z, w. */
  readonly rotation: Four;

  constructor(translation: Three = [0, 0, 0], rotation: Four = [0, 0, 0, 1]) {
    this.translation = [...numbers(translation, 3, 'a translation')] as Three;
    this.rotation = [...numbers(rotation, 4, 'a rotation')] as Four;
  }

  /** A translation without rotation. */
  static fromTranslation(x: number, y: number, z: number): Transform {
    return new Transform([x, y, z]);
  }

  /** A transform in the plane: a place and a heading, in radians. */
  static fromXyYaw(x: number, y: number, heading: number): Transform {
    const out: Record<string, unknown> = {};
    check(fromXyYaw(x, y, heading, out));
    return Transform.from(out);
  }

  /** @internal */
  static from(c: Record<string, unknown>): Transform {
    return new Transform(Array.from(c['translation'] as ArrayLike<number>) as Three, Array.from(c['rotation'] as ArrayLike<number>) as Four);
  }

  /** @internal */
  c(): Record<string, unknown> {
    return { translation: this.translation, rotation: this.rotation };
  }

  /** Its heading: its rotation about z, in radians. */
  get yaw(): number {
    return yaw(this.c()) as number;
  }

  /** `other` and then this one: with this from B to A and `other` from C to B, from C to A. */
  then(other: Transform): Transform {
    const out: Record<string, unknown> = {};
    check(then(this.c(), other.c(), out));
    return Transform.from(out);
  }

  /** The transform that undoes this one. */
  inverse(): Transform {
    const out: Record<string, unknown> = {};
    check(inverse(this.c(), out));
    return Transform.from(out);
  }

  /** Where a point is after the transform. */
  apply(point: Three): Three {
    const p = new Float64Array(numbers(point, 3, 'a point'));
    check(apply(this.c(), p));
    return [p[0], p[1], p[2]] as Three;
  }
}

/** A transform between two frames at an instant. */
export interface StampedTransform {
  transform: Transform;
  /** The instant it holds at, nanoseconds since the epoch; 0 between frames that never move. */
  stampNs: bigint;
  /** Whether it is a guess a little ahead of the latest transform known. */
  extrapolated: boolean;
}

function stamped(c: Record<string, unknown>): StampedTransform {
  return { transform: Transform.from(c['transform'] as Record<string, unknown>), stampNs: BigInt(c['stamp_ns'] as number | bigint), extrapolated: c['extrapolated'] === true };
}

function frame(name: unknown, what: string): string {
  if (typeof name !== 'string') throw new CromError(Status.Argument, `${what} is not a string`);
  if (name.includes('\0')) throw new CromError(Status.Argument, `${what} contains a NUL character`);
  return name;
}

function instant(ns: unknown, what: string): bigint {
  if (typeof ns !== 'bigint') throw new CromError(Status.Argument, `${what} is nanoseconds since the epoch, a bigint`);
  return ns;
}

/** The transforms between frames, read from /tf and /tf_static; the cycles of the component
 * take in what arrived when each begins, so it holds still during a step. A lookup never
 * waits: undefined when the transform is not there, and `why` says why. */
export class Tf {
  /** @internal */ handle: unknown;
  /** Why the last lookup found nothing. */
  why = '';

  /** @internal */
  constructor(component: unknown) {
    const out: unknown[] = [null];
    check(tfCreate(component, out));
    this.handle = out[0];
  }

  /** What takes data in `source` to `target` at an instant (nanoseconds since the epoch;
   * `cycle.nowNs` in a step). */
  at(target: string, source: string, whenNs: bigint): StampedTransform | undefined {
    const out: Record<string, unknown> = {};
    return this.looked(tfAt(this.open(), frame(target, 'target'), frame(source, 'source'), instant(whenNs, 'when'), out), out);
  }

  /** The latest transform there is between two frames. */
  latest(target: string, source: string): StampedTransform | undefined {
    const out: Record<string, unknown> = {};
    return this.looked(tfLatest(this.open(), frame(target, 'target'), frame(source, 'source'), out), out);
  }

  /** `source` at one instant to `target` at another, through a frame that does not move
   * meanwhile: where something seen then is now. */
  atThrough(target: string, targetNs: bigint, source: string, sourceNs: bigint, fixed: string): StampedTransform | undefined {
    const out: Record<string, unknown> = {};
    const status = tfAtThrough(
      this.open(), frame(target, 'target'), instant(targetNs, 'target time'), frame(source, 'source'), instant(sourceNs, 'source time'), frame(fixed, 'fixed'), out,
    );
    return this.looked(status, out);
  }

  /** Tells this buffer, and nobody else, where `child` is in `parent` at an instant
   * (`fixed`: at every instant). Whether it was kept: not if it makes no sense or is older
   * than what is kept. */
  set(parent: string, child: string, stampNs: bigint, transform: Transform, fixed = false): boolean {
    const taken = [false];
    check(tfSet(this.open(), frame(parent, 'parent'), frame(child, 'child'), instant(stampNs, 'stamp'), transform.c(), fixed, taken));
    return taken[0] === true;
  }

  /** Takes in what arrived: the cycles do it; this is for a program without cycles. */
  update(): void {
    check(tfUpdate(this.open()));
  }

  close(): void {
    if (this.handle) tfDestroy(this.handle);
    this.handle = null;
  }

  private looked(status: number, out: Record<string, unknown>): StampedTransform | undefined {
    if (status === Status.Transform) {
      this.why = lastError() ?? 'not known';
      return undefined;
    }
    check(status);
    this.why = '';
    return stamped(out);
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, 'the transform buffer is closed');
    return this.handle;
  }
}

/** Tells where frames are, on /tf and /tf_static. */
export class TfBroadcaster {
  /** @internal */ handle: unknown;

  /** @internal */
  constructor(component: unknown) {
    const out: unknown[] = [null];
    check(broadcasterCreate(component, out));
    this.handle = out[0];
  }

  /** Where `child` is with respect to `parent` at an instant. */
  send(parent: string, child: string, stampNs: bigint, transform: Transform): void {
    check(tfSend(this.open(), frame(parent, 'parent'), frame(child, 'child'), instant(stampNs, 'stamp'), transform.c()));
  }

  /** For good: it holds at every instant, and whoever arrives later still gets it. */
  sendStatic(parent: string, child: string, transform: Transform): void {
    check(tfSendStatic(this.open(), frame(parent, 'parent'), frame(child, 'child'), transform.c()));
  }

  close(): void {
    if (this.handle) broadcasterDestroy(this.handle);
    this.handle = null;
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, 'the transform broadcaster is closed');
    return this.handle;
  }
}

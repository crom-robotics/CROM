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

import { AsyncLocalStorage } from 'node:async_hooks';
import { CromError, Status } from '@crom/types';
import { check, durationNs, koffi, lastError, lib } from './lib.ts';

const CTransform = koffi.struct('crom_transform_t', { translation: koffi.array('double', 3), rotation: koffi.array('double', 4) });
const CStamped = koffi.struct('crom_stamped_transform_t', { transform: CTransform, stamp_ns: 'int64_t', extrapolated: 'bool' });
const CVector3 = koffi.struct('crom_vector3_t', { x: 'double', y: 'double', z: 'double' });
const CQuaternion = koffi.struct('crom_quaternion_t', { x: 'double', y: 'double', z: 'double', w: 'double' });
const CWrench = koffi.struct('crom_wrench_t', { force: CVector3, torque: CVector3 });
const CCovariance = koffi.struct('crom_covariance_t', { values: koffi.array('double', 36) });
const CPoseCovariance = koffi.struct('crom_pose_with_covariance_t', { pose: CTransform, covariance: CCovariance });
const CVelocity = koffi.struct('crom_velocity_t', { linear: CVector3, angular: CVector3, stamp_ns: 'int64_t' });
export const TF_LAYOUT: Record<string, unknown> = {
  crom_transform_t: CTransform,
  crom_stamped_transform_t: CStamped,
  crom_vector3_t: CVector3,
  crom_quaternion_t: CQuaternion,
  crom_wrench_t: CWrench,
  crom_covariance_t: CCovariance,
  crom_pose_with_covariance_t: CPoseCovariance,
  crom_velocity_t: CVelocity,
};

const tfCreate = lib.func('int crom_tf_create(void *, _Out_ void **)');
const tfDestroy = lib.func('void crom_tf_destroy(void *)');
const tfUpdate = lib.func('int crom_tf_update(void *)');
const tfAt = lib.func('int crom_tf_at(void *, const char *, const char *, int64_t, _Out_ crom_stamped_transform_t *)');
const tfLatest = lib.func('int crom_tf_latest(void *, const char *, const char *, _Out_ crom_stamped_transform_t *)');
const tfAtThrough = lib.func('int crom_tf_at_through(void *, const char *, int64_t, const char *, int64_t, const char *, _Out_ crom_stamped_transform_t *)');
const tfSet = lib.func('int crom_tf_set(void *, const char *, const char *, int64_t, const crom_transform_t *, bool, _Out_ bool *)');
const broadcasterDestroy = lib.func('void crom_tf_broadcaster_destroy(void *)');
const tfSend = lib.func('int crom_tf_send(void *, const char *, const char *, int64_t, const crom_transform_t *)');
const tfSendStatic = lib.func('int crom_tf_send_static(void *, const char *, const char *, const crom_transform_t *)');
const then = lib.func('int crom_transform_then(const crom_transform_t *, const crom_transform_t *, _Out_ crom_transform_t *)');
const inverse = lib.func('int crom_transform_inverse(const crom_transform_t *, _Out_ crom_transform_t *)');
const apply = lib.func('int crom_transform_apply(const crom_transform_t *, _Inout_ double *)');
const fromXyYaw = lib.func('int crom_transform_from_xy_yaw(double, double, double, _Out_ crom_transform_t *)');
const yaw = lib.func('double crom_transform_yaw(const crom_transform_t *)');
const rotate = lib.func('crom_vector3_t crom_transform_rotate(crom_transform_t, crom_vector3_t)');
const turnQuaternion = lib.func('crom_quaternion_t crom_transform_quaternion(crom_transform_t, crom_quaternion_t)');
const turnWrench = lib.func('crom_wrench_t crom_transform_wrench(crom_transform_t, crom_wrench_t)');
const movePoseCovariance = lib.func('crom_pose_with_covariance_t crom_transform_pose_with_covariance(crom_transform_t, crom_pose_with_covariance_t)');
const tfVelocity = lib.func(
  'int crom_tf_velocity(void *, const char *, const char *, const char *, crom_vector3_t, const char *, int64_t, int64_t, _Out_ crom_velocity_t *)',
);
const viewOf = lib.func('void crom_tf_view_of(void *)');

/** @internal The activity whose step runs now (D-161: steps are made in the thread of
 * Node), so that a lookup sees what that activity's cycle took when it began (8.25). Typed
 * here, so that the declarations of the package need nothing of Node. */
export const stepOf: { run<R>(step: unknown, f: () => R): R; getStore(): unknown } = new AsyncLocalStorage<unknown>();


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

  /** Creates a transform from an XYZ translation and a quaternion in XYZW order. */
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

  /** A vector (a direction, a velocity, a force) in the frame this transform goes to:
   * turned, not moved. */
  rotate(vector: Three): Three {
    const [x, y, z] = numbers(vector, 3, 'a vector');
    const v = rotate(this.c(), { x, y, z }) as Xyz;
    return [v.x, v.y, v.z];
  }

  /** `a * b` of tf2 (TypeScript has no operators): this transform after another one, or a
   * point moved. A message of geometry_msgs: `transform(type, value)`. */
  mul(other: Transform): Transform;
  mul(point: Three): Three;
  mul(other: Transform | Three): Transform | Three {
    return other instanceof Transform ? this.then(other) : this.apply(other);
  }

  /** A message of geometry_msgs (Point, Vector3, Quaternion, Pose, Transform, Wrench,
   * PoseWithCovariance), given by its type, in the frame this transform goes to: a copy, as
   * tf2's doTransform. A stamped one goes through `tf.transform`. */
  transform<T>(type: string, value: T): T {
    return moved(this, kindOf(type), value);
  }
}

interface Xyz {
  x: number;
  y: number;
  z: number;
}

interface Quat extends Xyz {
  w: number;
}

interface PoseMsg {
  position: Xyz;
  orientation: Quat;
}

// The type without its package: `Point` of `geometry_msgs/msg/Point`.
function kindOf(type: string): string {
  if (typeof type !== 'string' || !type.startsWith('geometry_msgs/msg/')) {
    throw new CromError(Status.Argument, `${String(type)} is not a type of geometry_msgs`);
  }
  return type.slice('geometry_msgs/msg/'.length);
}

function xyz(v: Xyz): Xyz {
  return { x: v.x, y: v.y, z: v.z };
}

function poseC(p: PoseMsg): Record<string, unknown> {
  return { translation: [p.position.x, p.position.y, p.position.z], rotation: [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w] };
}

function poseOf(c: Record<string, unknown>): PoseMsg {
  const t = Array.from(c['translation'] as ArrayLike<number>);
  const r = Array.from(c['rotation'] as ArrayLike<number>);
  return { position: { x: t[0]!, y: t[1]!, z: t[2]! }, orientation: { x: r[0]!, y: r[1]!, z: r[2]!, w: r[3]! } };
}

// A copy of `value`, a message of geometry_msgs of kind `kind` that is not stamped, moved by `t`.
function moved<T>(t: Transform, kind: string, value: T): T {
  const v = value as Record<string, unknown>;
  const out = structuredClone(value) as Record<string, unknown>;
  switch (kind) {
    case 'Point': {
      const p = v as unknown as Xyz;
      const [x, y, z] = t.apply([p.x, p.y, p.z]);
      Object.assign(out, { x, y, z });
      break;
    }
    case 'Vector3':
      Object.assign(out, rotate(t.c(), xyz(v as unknown as Xyz)) as Xyz);
      break;
    case 'Quaternion': {
      const q = v as unknown as Quat;
      Object.assign(out, turnQuaternion(t.c(), { x: q.x, y: q.y, z: q.z, w: q.w }) as Quat);
      break;
    }
    case 'Pose':
      Object.assign(out, poseOf(t.then(Transform.from(poseC(v as unknown as PoseMsg))).c()));
      break;
    case 'Transform': {
      const m = v as unknown as { translation: Xyz; rotation: Quat };
      const c = t.then(new Transform([m.translation.x, m.translation.y, m.translation.z], [m.rotation.x, m.rotation.y, m.rotation.z, m.rotation.w]));
      out['translation'] = { x: c.translation[0], y: c.translation[1], z: c.translation[2] };
      out['rotation'] = { x: c.rotation[0], y: c.rotation[1], z: c.rotation[2], w: c.rotation[3] };
      break;
    }
    case 'Wrench': {
      const w = v as unknown as { force: Xyz; torque: Xyz };
      const r = turnWrench(t.c(), { force: xyz(w.force), torque: xyz(w.torque) }) as { force: Xyz; torque: Xyz };
      out['force'] = xyz(r.force);
      out['torque'] = xyz(r.torque);
      break;
    }
    case 'PoseWithCovariance': {
      const p = v as unknown as { pose: PoseMsg; covariance: ArrayLike<number> };
      const values = numbers(Array.from(p.covariance), 36, 'a covariance');
      const r = movePoseCovariance(t.c(), { pose: poseC(p.pose), covariance: { values } }) as Record<string, unknown>;
      out['pose'] = poseOf(r['pose'] as Record<string, unknown>);
      const turned = Array.from((r['covariance'] as Record<string, unknown>)['values'] as ArrayLike<number>);
      out['covariance'] = p.covariance instanceof Float64Array ? Float64Array.from(turned) : turned;
      break;
    }
    default:
      throw new CromError(Status.Argument, `geometry_msgs/msg/${kind} is not moved by a transform (tf2 does not either)`);
  }
  return out as T;
}

// The field of each stamped type that moves, and its kind.
const STAMPED: Record<string, [string, string]> = {
  PointStamped: ['point', 'Point'],
  Vector3Stamped: ['vector', 'Vector3'],
  QuaternionStamped: ['quaternion', 'Quaternion'],
  PoseStamped: ['pose', 'Pose'],
  TransformStamped: ['transform', 'Transform'],
  WrenchStamped: ['wrench', 'Wrench'],
  PoseWithCovarianceStamped: ['pose', 'PoseWithCovariance'],
};

/** How fast a frame moves: see `Tf.lookupVelocity`. */
export interface Velocity {
  /** Linear velocity, m/s. */
  linear: Three;
  /** Angular velocity, rad/s. */
  angular: Three;
  /** The middle of the stretch it was measured over, nanoseconds since the epoch. */
  stampNs: bigint;
}

/** Of `Tf.lookupVelocity`: the point and the frames of tf2's full lookupVelocity. */
export interface VelocityOptions {
  /** The frame the velocity is said in; by default the observation frame. */
  reference?: string;
  /** The point of `pointFrame` whose velocity is asked; by default the origin. */
  point?: Three;
  /** The frame of `point`; by default the tracking frame. */
  pointFrame?: string;
}

/** A transform between two frames at an instant. */
export interface StampedTransform {
  /** The transform from the source frame to the target frame. */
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
// Why the last lookup of each activity found nothing, by the activity whose step runs (null:
// outside steps): as the threads of C++ and Python, two activities never overwrite it.
const whys = new Map<unknown, string>();

/** @internal An activity that is gone: what it was told goes with it. */
export function forgetWhy(activity: unknown): void {
  whys.delete(activity);
}

export class Tf {
  /** @internal */ handle: unknown;

  /** Why the last lookup of this activity (or of the program, outside steps) found nothing;
   * empty if it found a transform. */
  get why(): string {
    return whys.get(stepOf.getStore() ?? null) ?? '';
  }

  private say(why: string): void {
    whys.set(stepOf.getStore() ?? null, why);
  }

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
    this.view();
    return this.looked(tfAt(this.open(), frame(target, 'target'), frame(source, 'source'), instant(whenNs, 'when'), out), out);
  }

  /** The latest transform there is between two frames. */
  latest(target: string, source: string): StampedTransform | undefined {
    const out: Record<string, unknown> = {};
    this.view();
    return this.looked(tfLatest(this.open(), frame(target, 'target'), frame(source, 'source'), out), out);
  }

  /** `source` at one instant to `target` at another, through a frame that does not move
   * meanwhile: where something seen then is now. */
  atThrough(target: string, targetNs: bigint, source: string, sourceNs: bigint, fixed: string): StampedTransform | undefined {
    const out: Record<string, unknown> = {};
    this.view();
    const status = tfAtThrough(
      this.open(), frame(target, 'target'), instant(targetNs, 'target time'), frame(source, 'source'), instant(sourceNs, 'source time'), frame(fixed, 'fixed'), out,
    );
    return this.looked(status, out);
  }

  /** A stamped message of geometry_msgs, given by its type (PointStamped, Vector3Stamped,
   * QuaternionStamped, PoseStamped, TransformStamped, WrenchStamped,
   * PoseWithCovarianceStamped), in frame `target`, as tf2's Buffer.transform: by the
   * transform at the instant of its header (zero: the latest), never waiting. A copy that
   * says `target` and the instant of that transform; undefined if it is not known (`why`). */
  transform<T>(type: string, stamped: T, target: string): T | undefined {
    const kind = kindOf(type);
    const moves = STAMPED[kind];
    if (!moves) throw new CromError(Status.Argument, `tf.transform moves a stamped message (${Object.keys(STAMPED).join(', ')}), not ${type}`);
    const m = stamped as unknown as { header: { frame_id: string; stamp: { sec: number; nanosec: number } } };
    const stampNs = BigInt(m.header.stamp.sec) * 1_000_000_000n + BigInt(m.header.stamp.nanosec);
    const found = this.at(target, m.header.frame_id, stampNs);
    if (!found) return undefined;
    const [field, inner] = moves;
    const out = structuredClone(stamped) as unknown as Record<string, unknown> & typeof m;
    out[field] = moved(found.transform, inner, (stamped as unknown as Record<string, unknown>)[field]);
    out.header.frame_id = target;
    out.header.stamp = { sec: Number(found.stampNs / 1_000_000_000n), nanosec: Number(found.stampNs % 1_000_000_000n) };
    return out as unknown as T;
  }

  /** How fast `tracking` moves with respect to `observation` at an instant (zero: the latest),
   * measured over `averaging` seconds, as tf2's lookupVelocity: the velocity of the origin
   * of `tracking` (or of `options.point`), and its angular velocity, in `observation` (or
   * `options.reference`). undefined if it cannot be told: `why` says why. */
  lookupVelocity(tracking: string, observation: string, timeNs: bigint, averaging: number, options: VelocityOptions = {}): Velocity | undefined {
    const [x, y, z] = numbers(options.point ?? [0, 0, 0], 3, 'a point');
    const out: Record<string, unknown> = {};
    this.view();
    const status = tfVelocity(
      this.open(),
      frame(tracking, 'tracking'),
      frame(observation, 'observation'),
      options.reference === undefined ? null : frame(options.reference, 'reference'),
      { x, y, z },
      options.pointFrame === undefined ? null : frame(options.pointFrame, 'pointFrame'),
      instant(timeNs, 'time'),
      durationNs(averaging, 'averaging'),
      out,
    );
    if (status === Status.Transform) {
      this.say(lastError() ?? 'not known');
      return undefined;
    }
    check(status);
    this.say('');
    const linear = out['linear'] as Xyz;
    const angular = out['angular'] as Xyz;
    return { linear: [linear.x, linear.y, linear.z], angular: [angular.x, angular.y, angular.z], stampNs: BigInt(out['stamp_ns'] as number | bigint) };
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

  /** Releases the transform buffer. */
  close(): void {
    if (this.handle) tfDestroy(this.handle);
    this.handle = null;
  }

  private looked(status: number, out: Record<string, unknown>): StampedTransform | undefined {
    if (status === Status.Transform) {
      this.say(lastError() ?? 'not known');
      return undefined;
    }
    check(status);
    this.say('');
    return stamped(out);
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, 'the transform buffer is closed');
    return this.handle;
  }

  // The lookups that follow see what the cycle of the step that runs took (8.25, case 16).
  private view(): void {
    viewOf(stepOf.getStore() ?? null);
  }
}

/** Tells where frames are, on /tf and /tf_static. */
export class TfBroadcaster {
  /** @internal */ handle: unknown;

  /** @internal Made by `Component.tfBroadcaster`. */
  constructor(handle: unknown) {
    this.handle = handle;
  }

  /** Where `child` is with respect to `parent` at an instant. */
  send(parent: string, child: string, stampNs: bigint, transform: Transform): void {
    check(tfSend(this.open(), frame(parent, 'parent'), frame(child, 'child'), instant(stampNs, 'stamp'), transform.c()));
  }

  /** For good: it holds at every instant, and whoever arrives later still gets it. */
  sendStatic(parent: string, child: string, transform: Transform): void {
    check(tfSendStatic(this.open(), frame(parent, 'parent'), frame(child, 'child'), transform.c()));
  }

  /** Releases the broadcaster and its outputs. */
  close(): void {
    if (this.handle) broadcasterDestroy(this.handle);
    this.handle = null;
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, 'the transform broadcaster is closed');
    return this.handle;
  }
}

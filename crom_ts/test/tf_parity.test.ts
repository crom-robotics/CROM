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

// TF in TypeScript against what tf2 answers (the fixtures the crom package installs, made by
// tools/tf2_fixtures.py), and the view of each activity of the buffer of its component.

import { existsSync, readFileSync, rmSync } from 'node:fs';
import { join } from 'node:path';
import { test } from 'node:test';
import assert = require('node:assert/strict');
import { Component, CromError, run, Status, Transform } from '@crom/node';

const dir = `/dev/shm/crom-ts-tfp-${process.pid}`;
process.once('exit', () => rmSync(dir, { recursive: true, force: true }));
process.env['CROM_SHM_DIR'] = dir;
process.env['ROS_DOMAIN_ID'] = '51';
process.env['CROM_AUTOSTART'] = '0';
const MS = 1_000_000n;

function fixtures(): string[][] {
  for (const prefix of (process.env['AMENT_PREFIX_PATH'] ?? '').split(':').filter((p) => p !== '')) {
    const path = join(prefix, 'share', 'crom', 'test', 'tf2_parity.txt');
    if (existsSync(path)) {
      return readFileSync(path, 'utf8').split('\n').filter((l) => l !== '' && !l.startsWith('#')).map((l) => l.split(' '));
    }
  }
  throw new Error('tf2_parity.txt not found in AMENT_PREFIX_PATH');
}

const LINES = fixtures();
const nums = (w: string[], from: number, to?: number) => w.slice(from, to).map(Number);

function near(got: number[], want: number[], what: string): void {
  assert.equal(got.length, want.length, what);
  got.forEach((g, i) => assert(Math.abs(g - want[i]!) <= 1e-9 * Math.max(Math.abs(want[i]!), 1), `${what}: ${got} vs ${want}`));
}

// A rotation is the same as its opposite quaternion.
function nearRotation(got: number[], want: number[], what: string): void {
  near(Math.abs(got[3]! - want[3]!) < 1e-6 ? got : got.map((v) => -v), want, what);
}

const transform = (v: number[]) => new Transform([v[0]!, v[1]!, v[2]!], [v[3]!, v[4]!, v[5]!, v[6]!]);
const point = (v: number[]) => ({ x: v[0]!, y: v[1]!, z: v[2]! });
const pose = (v: number[]) => ({ position: point(v), orientation: { x: v[3]!, y: v[4]!, z: v[5]!, w: v[6]! } });
type P = ReturnType<typeof pose>;
const flat = (p: P) => [p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w];
const xyz = (p: { x: number; y: number; z: number }) => [p.x, p.y, p.z];

test('every kind of message moves as tf2 moves it', () => {
  let seen = 0;
  for (const w of LINES) {
    const kind = w[0]!;
    if (kind === 'set' || kind === 'velocity' || kind.startsWith('stamped_')) continue;
    const t = transform(nums(w, 1, 8));
    const v = nums(w, 8);
    if (kind === 'point') {
      near(xyz(t.transform('geometry_msgs/msg/Point', point(v))), v.slice(3), kind);
      near(t.mul([v[0]!, v[1]!, v[2]!]), v.slice(3), 'a point as numbers');
    } else if (kind === 'vector') {
      near(xyz(t.transform('geometry_msgs/msg/Vector3', point(v))), v.slice(3), kind);
      near(t.rotate([v[0]!, v[1]!, v[2]!]), v.slice(3), 'rotate');
    } else if (kind === 'quaternion') {
      const q = t.transform('geometry_msgs/msg/Quaternion', { x: v[0]!, y: v[1]!, z: v[2]!, w: v[3]! });
      near([q.x, q.y, q.z, q.w], v.slice(4), kind);
    } else if (kind === 'pose') {
      const got = flat(t.transform('geometry_msgs/msg/Pose', pose(v)));
      near(got.slice(0, 3), v.slice(7, 10), kind);
      nearRotation(got.slice(3), v.slice(10), kind);
    } else if (kind === 'transform' || kind === 'compose') {
      const got = t.mul(transform(v));
      near(got.translation, v.slice(7, 10), kind);
      nearRotation(got.rotation, v.slice(10), kind);
      const m = t.transform('geometry_msgs/msg/Transform', { translation: point(v), rotation: { x: v[3]!, y: v[4]!, z: v[5]!, w: v[6]! } });
      near(xyz(m.translation), v.slice(7, 10), kind);
    } else if (kind === 'inverse') {
      near(t.inverse().translation, v.slice(0, 3), kind);
      nearRotation(t.inverse().rotation, v.slice(3), kind);
    } else if (kind === 'wrench') {
      const got = t.transform('geometry_msgs/msg/Wrench', { force: point(v), torque: point(v.slice(3)) });
      near([...xyz(got.force), ...xyz(got.torque)], v.slice(6), kind);
    } else {
      assert.equal(kind, 'pose_cov');
      const given = { pose: pose(v), covariance: v.slice(7, 43) };
      const got = t.transform('geometry_msgs/msg/PoseWithCovariance', given);
      near(flat(got.pose).slice(0, 3), v.slice(43, 46), kind);
      nearRotation(flat(got.pose).slice(3), v.slice(46, 50), kind);
      near(Array.from(got.covariance), v.slice(50), 'covariance');
      near(given.covariance, v.slice(7, 43), 'the original is left alone');
    }
    seen++;
  }
  assert.equal(seen, 15 * 9);
  const bad = (e: unknown) => e instanceof CromError && e.status === Status.Argument;
  assert.throws(() => new Transform().transform('geometry_msgs/msg/Twist', {}), bad);
  assert.throws(() => new Transform().transform('std_msgs/msg/String', {}), bad);
  assert.throws(() => new Transform().rotate([1, 2] as unknown as [number, number, number]), bad);
});

function told(name: string) {
  const node = new Component(name);
  const tf = node.tf();
  for (const w of LINES.filter((l) => l[0] === 'set')) {
    const stamp = BigInt(w[3]!);
    assert(tf.set(w[1]!, w[2]!, stamp < 0n ? 0n : stamp, transform(nums(w, 4)), stamp < 0n));
  }
  return { node, tf };
}

const header = (frame: string, ns: bigint) => ({ frame_id: frame, stamp: { sec: Number(ns / 1_000_000_000n), nanosec: Number(ns % 1_000_000_000n) } });
const nsOf = (s: { sec: number; nanosec: number }) => BigInt(s.sec) * 1_000_000_000n + BigInt(s.nanosec);

test('stamped messages move by the transform at their header, velocities are those of tf2', () => {
  const { node, tf } = told('ts_tfp_stamped');
  let points = 0;
  let speeds = 0;
  for (const w of LINES) {
    if (w[0] === 'stamped_point' || w[0] === 'stamped_pose') {
      const v = nums(w, 4, w.length - 1);
      const outStamp = BigInt(w[w.length - 1]!);
      if (w[0] === 'stamped_point') {
        const got = tf.transform('geometry_msgs/msg/PointStamped', { header: header(w[2]!, BigInt(w[3]!)), point: point(v) }, w[1]!);
        assert(got, tf.why);
        near(xyz(got.point), v.slice(3), w.join(' '));
        assert.equal(got.header.frame_id, w[1]);
        assert.equal(nsOf(got.header.stamp), outStamp);
      } else {
        const got = tf.transform('geometry_msgs/msg/PoseStamped', { header: header(w[2]!, BigInt(w[3]!)), pose: pose(v) }, w[1]!);
        assert(got, tf.why);
        near(flat(got.pose).slice(0, 3), v.slice(7, 10), w.join(' '));
        nearRotation(flat(got.pose).slice(3), v.slice(10), w.join(' '));
        assert.equal(nsOf(got.header.stamp), outStamp);
      }
      points++;
    } else if (w[0] === 'velocity') {
      const got = tf.lookupVelocity(w[1]!, w[2]!, BigInt(w[3]!), Number(w[4]) / 1e9);
      assert(got, tf.why);
      [...got.linear, ...got.angular].forEach((g, i) => assert(Math.abs(g - Number(w[5 + i])) < 1e-7, w.join(' ')));
      assert(BigInt(w[11]!) < 0n || got.stampNs === BigInt(w[11]!), w.join(' '));
      speeds++;
    }
  }
  assert.equal(points, 12);
  assert.equal(speeds, 7);
  // Every stamped type, and a point of a frame in another frame; what cannot be told.
  const at = header('base', 1500n * MS);
  for (const type of ['Vector3Stamped', 'QuaternionStamped', 'WrenchStamped']) {
    const zero = { x: 0, y: 0, z: 0, w: 1 };
    const body = { vector: zero, quaternion: zero, wrench: { force: zero, torque: zero } };
    assert.equal(tf.transform(`geometry_msgs/msg/${type}`, { header: at, ...body }, 'odom')?.header.frame_id, 'odom', type);
  }
  const child = tf.transform(
    'geometry_msgs/msg/TransformStamped',
    { header: at, child_frame_id: 'tool', transform: { translation: { x: 0, y: 0, z: 0 }, rotation: { x: 0, y: 0, z: 0, w: 1 } } },
    'map',
  );
  assert.equal(child?.child_frame_id, 'tool');
  near([child!.transform.translation.x], [0.55], 'through the map');
  const withCov = tf.transform('geometry_msgs/msg/PoseWithCovarianceStamped', { header: at, pose: { pose: pose([0, 0, 0, 0, 0, 0, 1]), covariance: new Array(36).fill(0) } }, 'odom');
  near([withCov!.pose.pose.position.x], [0.5], 'pose with covariance');
  const spin = tf.lookupVelocity('spinner', 'odom', 1100n * MS, 0.1, { reference: 'map', point: [1, 0, 0], pointFrame: 'spinner' });
  near([spin!.angular[2], spin!.linear[1]], [0.8, 0.8 * Math.cos(0.08)], 'the velocity of a point');
  assert.equal(tf.lookupVelocity('base', 'nowhere', 1500n * MS, 0.1), undefined);
  assert(tf.why.includes('nowhere'), tf.why);
  assert.equal(tf.transform('geometry_msgs/msg/PointStamped', { header: header('nowhere', 0n), point: point([0, 0, 0]) }, 'map'), undefined);
  assert.throws(() => tf.lookupVelocity('base', 'odom', 1500n * MS, 0), (e: unknown) => e instanceof CromError);
  assert.throws(() => tf.transform('geometry_msgs/msg/Point', point([0, 0, 0]), 'map'), (e: unknown) => e instanceof CromError);
  node.close();
});

// Two activities share the buffer of their component (8.25, case 16): the steps are made in
// the thread of Node, and still each sees what its own cycle took when it began.
test('each activity sees the transforms its cycle took', async () => {
  const teller = new Component('ts_tfp_teller');
  const planner = new Component('ts_tfp_planner');
  const broadcaster = teller.tfBroadcaster();
  const tf = planner.tf();
  const t0 = 1_000_000_000_000n;
  broadcaster.sendStatic('world', 'odom', new Transform());
  broadcaster.send('odom', 'base', t0, new Transform());
  let fastSteps = 0;
  const seen: [bigint, bigint, number][] = [];
  const latest = () => tf.latest('odom', 'base')?.stampNs ?? 0n;
  planner.activity('fast', { hz: 1000 }, (cycle) => {
    fastSteps++;
    broadcaster.send('odom', 'base', t0 + BigInt(cycle.number) * MS, new Transform());
  });
  planner.activity('slow', { hz: 200 }, async (cycle) => {
    const before = latest();
    const from = fastSteps;
    const giveUp = Date.now() + 5000;
    // An async step: the fast one runs meanwhile, in this same thread of Node.
    while (fastSteps < from + 3 && Date.now() < giveUp) await new Promise((r) => setTimeout(r, 1));
    seen.push([before, latest(), fastSteps - from]);
    if (cycle.number >= 3) cycle.stop();
  });
  await run(planner, { handleSignals: false });
  assert(seen.length >= 3, `${seen}`);
  for (const [before, after, fast] of seen) {
    assert(fast >= 3, `the fast one ran meanwhile: ${seen}`);
    assert.equal(before, after, `still during the step: ${seen}`);
  }
  for (let i = 1; i < seen.length; i++) assert(seen[i]![0] > seen[i - 1]![0], `${seen}`);
  teller.close();
  planner.close();
});

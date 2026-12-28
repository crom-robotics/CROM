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

//! Transforms between frames: where everything is, with respect to everything else,
//! along time.
//!
//! It is the TF of ROS 2: the transforms travel on `/tf` and `/tf_static`, as
//! `tf2_msgs/msg/TFMessage`, and a buffer answers what the transform between two frames
//! was at an instant, interpolating between the two transforms that surround it, as
//! `tf2` does. A component that asks keeps its own buffer, fed from those topics:
//! nothing else has to be running.
//!
//! Two things differ from `tf2`. A lookup never waits: a transform is there or it is
//! not, and a step asks again in its next cycle. And a lookup a little ahead of the
//! latest transform can be answered by going on at the speed the frames were moving
//! at, which is what a control loop that asks "now" needs.

use crate::component::{Component, Options};
use crate::error::{Error, MessageError};
use crate::io::{BytesIn, BytesOut};
use crate::msg::cdr::{Reader, Writer};
use crate::run::{Port, PortState};
use crate::time::Time;
use crom_idl::Source;
use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Mutex, PoisonError, Weak};
use std::time::Duration;

/// How long transforms are kept, by default: the ten seconds of `tf2`.
pub const DEFAULT_TF_CACHE: Duration = Duration::from_secs(10);
/// How far ahead of the latest transform a lookup is answered at least, by default.
pub const DEFAULT_TF_FUTURE: Duration = Duration::from_millis(50);
/// How far ahead a lookup is answered, in usual intervals between the transforms of the
/// slowest frame it goes through, when that is further than [`DEFAULT_TF_FUTURE`]: "now"
/// falls anywhere between two transforms, and a little later than the last one.
pub const TF_FUTURE_INTERVALS: f64 = 1.5;
/// How many of the last intervals between transforms make the usual one (their mean).
const INTERVALS_MEASURED: usize = 8;
/// The stretch of the past the speed of the frames is measured over, by default.
pub const DEFAULT_TF_WINDOW: Duration = Duration::from_millis(50);
/// Transforms `/tf` keeps for a reader that looks now and then.
const TF_DEPTH: u32 = 100;
/// The longest chain of frames: beyond it the frames go in circles.
const MAX_CHAIN: usize = 1000;

/// A rigid transform: a rotation, then a translation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transform {
    /// Translation: x, y, z.
    pub translation: [f64; 3],
    /// Rotation, as a unit quaternion: x, y, z, w.
    pub rotation: [f64; 4],
}

type Vec3 = [f64; 3];
type Quat = [f64; 4];
type Mat3 = [[f64; 3]; 3];

fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(a: Vec3, k: f64) -> Vec3 {
    [a[0] * k, a[1] * k, a[2] * k]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn quat_mul(a: Quat, b: Quat) -> Quat {
    [
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ]
}

fn conjugate(q: Quat) -> Quat {
    [-q[0], -q[1], -q[2], q[3]]
}

fn normalized(q: Quat) -> Option<Quat> {
    let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    (norm.is_finite() && norm > 1e-12).then(|| [q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm])
}

fn rotate(q: Quat, v: Vec3) -> Vec3 {
    let r = quat_mul(quat_mul(q, [v[0], v[1], v[2], 0.0]), conjugate(q));
    [r[0], r[1], r[2]]
}

// From `a` to `b` along the shortest arc: 0 gives `a`, 1 gives `b`.
fn slerp(a: Quat, b: Quat, t: f64) -> Quat {
    let mut dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    let b = if dot < 0.0 {
        dot = -dot;
        [-b[0], -b[1], -b[2], -b[3]]
    } else {
        b
    };
    // Along the arc even when it is short, as `tf2` does: only the same rotation is a line.
    let theta = dot.clamp(-1.0, 1.0).acos();
    let s = theta.sin();
    let (ka, kb) = if s < 1e-12 { (1.0 - t, t) } else { (((1.0 - t) * theta).sin() / s, (t * theta).sin() / s) };
    let q = [ka * a[0] + kb * b[0], ka * a[1] + kb * b[1], ka * a[2] + kb * b[2], ka * a[3] + kb * b[3]];
    normalized(q).unwrap_or(a)
}

// The rotation matrix of a quaternion, made unit first (the identity for none), as `tf2`'s
// `Matrix3x3::setRotation` does.
fn mat_of(q: Quat) -> Mat3 {
    let [x, y, z, w] = normalized(q).unwrap_or([0.0, 0.0, 0.0, 1.0]);
    [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ]
}

fn mat_vec(m: &Mat3, v: Vec3) -> Vec3 {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

fn mat_mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for (i, row) in out.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    out
}

fn transpose(m: &Mat3) -> Mat3 {
    std::array::from_fn(|i| std::array::from_fn(|j| m[j][i]))
}

fn mat_inverse(m: &Mat3) -> Option<Mat3> {
    let c = |i: usize, j: usize| {
        let (a, b) = ((i + 1) % 3, (i + 2) % 3);
        let (p, q) = ((j + 1) % 3, (j + 2) % 3);
        m[a][p] * m[b][q] - m[a][q] * m[b][p]
    };
    let det = m[0][0] * c(0, 0) + m[0][1] * c(0, 1) + m[0][2] * c(0, 2);
    if !det.is_finite() || det.abs() < 1e-12 {
        return None;
    }
    let mut out = [[0.0; 3]; 3];
    for (i, row) in out.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = c(j, i) / det;
        }
    }
    Some(out)
}

// V(theta, axis) of the exponential of SE(3): the translation of exp is V times rho.
fn se3_v(axis: Vec3, theta: f64) -> Mat3 {
    let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    if theta.abs() < 1e-9 {
        return identity;
    }
    let k = [[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]];
    let k2 = mat_mul(&k, &k);
    // A series for small angles: 1 - cos and theta - sin lose their digits there.
    let t2 = theta * theta;
    let small = theta.abs() < 1e-3;
    let a = if small { theta / 2.0 - theta * t2 / 24.0 } else { (1.0 - theta.cos()) / theta };
    let b = if small { t2 / 6.0 - t2 * t2 / 120.0 } else { (theta - theta.sin()) / theta };
    let mut out = identity;
    for (i, row) in out.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell += a * k[i][j] + b * k2[i][j];
        }
    }
    out
}

impl Transform {
    /// The transform that changes nothing.
    pub const IDENTITY: Transform = Transform { translation: [0.0; 3], rotation: [0.0, 0.0, 0.0, 1.0] };

    /// A translation without rotation.
    pub fn from_translation(x: f64, y: f64, z: f64) -> Self {
        Transform { translation: [x, y, z], ..Self::IDENTITY }
    }

    /// A translation and a rotation of `yaw` radians around z.
    pub fn from_xy_yaw(x: f64, y: f64, yaw: f64) -> Self {
        Transform { translation: [x, y, 0.0], rotation: [0.0, 0.0, (yaw / 2.0).sin(), (yaw / 2.0).cos()] }
    }

    /// The rotation around z, in radians.
    pub fn yaw(&self) -> f64 {
        let [x, y, z, w] = self.rotation;
        (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
    }

    /// A transform from a translation and a rotation in roll, pitch and yaw (radians, about
    /// the fixed x, y and z axes, in that order), as `tf2` takes them.
    pub fn from_xyz_rpy(translation: [f64; 3], roll: f64, pitch: f64, yaw: f64) -> Self {
        let (sr, cr) = (roll / 2.0).sin_cos();
        let (sp, cp) = (pitch / 2.0).sin_cos();
        let (sy, cy) = (yaw / 2.0).sin_cos();
        let rotation = [
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        ];
        Transform { translation, rotation }
    }

    /// Its rotation in roll, pitch and yaw (radians), as [`Transform::from_xyz_rpy`] takes
    /// them; at a pitch of ±90° (gimbal lock) the roll is 0 and the yaw takes it all.
    pub fn rpy(&self) -> [f64; 3] {
        let [x, y, z, w] = normalized(self.rotation).unwrap_or(Self::IDENTITY.rotation);
        let sin_pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
        if sin_pitch.abs() > 1.0 - 1e-12 {
            let pitch = std::f64::consts::FRAC_PI_2.copysign(sin_pitch);
            return [0.0, pitch, -2.0 * sin_pitch.signum() * x.atan2(w)];
        }
        let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
        let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
        [roll, sin_pitch.asin(), yaw]
    }

    /// This transform after `other`: what takes a point through `other` and then
    /// through this one.
    pub fn then(&self, other: &Transform) -> Transform {
        Transform {
            translation: add(self.translation, rotate(self.rotation, other.translation)),
            rotation: normalized(quat_mul(self.rotation, other.rotation)).unwrap_or(self.rotation),
        }
    }

    /// The transform that undoes this one.
    pub fn inverse(&self) -> Transform {
        let rotation = conjugate(self.rotation);
        Transform { translation: scale(rotate(rotation, self.translation), -1.0), rotation }
    }

    /// Where this transform takes a point.
    pub fn apply(&self, point: [f64; 3]) -> [f64; 3] {
        add(rotate(self.rotation, point), self.translation)
    }

    /// A vector (a direction, a velocity, a force) in the frame this transform goes to:
    /// turned, not moved.
    pub fn rotate(&self, vector: [f64; 3]) -> [f64; 3] {
        mat_vec(&mat_of(self.rotation), vector)
    }

    /// An orientation in the frame this transform goes to: its rotation, then this one's
    /// (the product of the quaternions, as `tf2` does).
    pub fn rotate_quaternion(&self, orientation: [f64; 4]) -> [f64; 4] {
        quat_mul(self.rotation, orientation)
    }

    /// A covariance of a pose (6x6, row major: x, y, z, then the rotations about them) in
    /// the frame this transform goes to: each 3x3 block turned, R C R', as `tf2` does.
    pub fn rotate_covariance(&self, covariance: &[f64; 36]) -> [f64; 36] {
        let r = mat_of(self.rotation);
        let mut out = [0.0; 36];
        for (row, col) in [(0, 0), (0, 3), (3, 0), (3, 3)] {
            let block: Mat3 = std::array::from_fn(|i| std::array::from_fn(|j| covariance[(row + i) * 6 + col + j]));
            let turned = mat_mul(&mat_mul(&r, &block), &transpose(&r));
            for (i, line) in turned.iter().enumerate() {
                out[(row + i) * 6 + col..(row + i) * 6 + col + 3].copy_from_slice(line);
            }
        }
        out
    }

    /// `value` in the frame this transform goes to, as `tf2`'s `doTransform` gives it.
    pub fn transform<T: Transformable>(&self, value: &T) -> T {
        value.transformed_by(self)
    }

    // Between this transform and `other`: 0 gives this one, 1 the other. As `tf2`
    // interpolates: the translation in a straight line, the rotation along its arc.
    fn interpolated(&self, other: &Transform, ratio: f64) -> Transform {
        Transform {
            translation: add(scale(self.translation, 1.0 - ratio), scale(other.translation, ratio)),
            rotation: slerp(self.rotation, other.rotation, ratio),
        }
    }

    // This motion made `alpha` times: exp(alpha log(T)), the exact power in SE(3). What a
    // frame that keeps its speed does in `alpha` times the time this motion took.
    fn power(&self, alpha: f64) -> Transform {
        let mut q = normalized(self.rotation).unwrap_or(Self::IDENTITY.rotation);
        if q[3] < 0.0 {
            // The shortest arc.
            q = [-q[0], -q[1], -q[2], -q[3]];
        }
        // atan2 keeps tiny angles exact, which acos(w) does not.
        let s = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2]).sqrt();
        let (axis, theta) =
            if s > 1e-15 { ([q[0] / s, q[1] / s, q[2] / s], 2.0 * s.atan2(q[3])) } else { ([0.0, 0.0, 1.0], 0.0) };
        let rho = match mat_inverse(&se3_v(axis, theta)) {
            Some(inverse) => mat_vec(&inverse, self.translation),
            None => self.translation,
        };
        let turned = alpha * theta;
        let half = turned / 2.0;
        let rotation = if theta > 0.0 {
            [axis[0] * half.sin(), axis[1] * half.sin(), axis[2] * half.sin(), half.cos()]
        } else {
            Self::IDENTITY.rotation
        };
        Transform { translation: mat_vec(&se3_v(axis, turned), scale(rho, alpha)), rotation }
    }
}

/// This transform after `other` (see [`Transform::then`]), or `other` in the frame this
/// transform goes to (see [`Transform::transform`]): `a * b` as in `tf2`.
impl<T: Transformable> std::ops::Mul<T> for Transform {
    type Output = T;
    fn mul(self, value: T) -> T {
        value.transformed_by(&self)
    }
}

/// What a transform moves to another frame, as `tf2`'s `doTransform` does with each type of
/// `geometry_msgs`.
pub trait Transformable: Sized {
    /// This value in the frame `transform` goes to.
    fn transformed_by(&self, transform: &Transform) -> Self;
}

/// A point (`geometry_msgs/Point`): turned and moved.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Point(pub [f64; 3]);

/// A vector (`geometry_msgs/Vector3`): only turned.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vector3(pub [f64; 3]);

/// An orientation (`geometry_msgs/Quaternion`): x, y, z, w.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quaternion(pub [f64; 4]);

/// A position and an orientation (`geometry_msgs/Pose`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    /// x, y, z.
    pub position: [f64; 3],
    /// A unit quaternion: x, y, z, w.
    pub orientation: [f64; 4],
}

/// A force and a torque (`geometry_msgs/Wrench`): both only turned, as `tf2` does.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Wrench {
    /// The force.
    pub force: [f64; 3],
    /// The torque.
    pub torque: [f64; 3],
}

/// A pose and its covariance (`geometry_msgs/PoseWithCovariance`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseWithCovariance {
    /// The pose.
    pub pose: Pose,
    /// 6x6, row major: x, y, z, then the rotations about them.
    pub covariance: [f64; 36],
}

impl Transformable for Transform {
    fn transformed_by(&self, transform: &Transform) -> Self {
        transform.then(self)
    }
}

impl Transformable for Point {
    fn transformed_by(&self, transform: &Transform) -> Self {
        Point(transform.apply(self.0))
    }
}

impl Transformable for Vector3 {
    fn transformed_by(&self, transform: &Transform) -> Self {
        Vector3(transform.rotate(self.0))
    }
}

impl Transformable for Quaternion {
    fn transformed_by(&self, transform: &Transform) -> Self {
        Quaternion(transform.rotate_quaternion(self.0))
    }
}

impl Transformable for Pose {
    fn transformed_by(&self, transform: &Transform) -> Self {
        let moved = transform.then(&Transform { translation: self.position, rotation: self.orientation });
        Pose { position: moved.translation, orientation: moved.rotation }
    }
}

impl Transformable for Wrench {
    fn transformed_by(&self, transform: &Transform) -> Self {
        Wrench { force: transform.rotate(self.force), torque: transform.rotate(self.torque) }
    }
}

impl Transformable for PoseWithCovariance {
    fn transformed_by(&self, transform: &Transform) -> Self {
        PoseWithCovariance {
            pose: self.pose.transformed_by(transform),
            covariance: transform.rotate_covariance(&self.covariance),
        }
    }
}

/// How fast a frame moves (`geometry_msgs/VelocityStamped`): see [`TfView::lookup_velocity`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Velocity {
    /// Linear velocity, m/s.
    pub linear: [f64; 3],
    /// Angular velocity, rad/s.
    pub angular: [f64; 3],
    /// The middle of the stretch it was measured over.
    pub stamp: Time,
}

/// Why a transform could not be given.
#[derive(Debug, Clone, PartialEq)]
pub enum TfError {
    /// Nothing was ever said about this frame.
    UnknownFrame(String),
    /// The two frames are not part of one tree.
    NotConnected {
        /// The frame the transform goes to.
        target: String,
        /// The frame it comes from.
        source: String,
    },
    /// The instant asked for is outside what is known of a frame.
    Extrapolation {
        /// The frame whose transforms do not reach.
        frame: String,
        /// The instant asked for, nanoseconds since the Unix epoch.
        asked_ns: i64,
        /// The oldest and the newest instants known of that frame.
        known_ns: (i64, i64),
    },
    /// A velocity asked over a stretch of time too short to tell one.
    Interval {
        /// The stretch asked for, in nanoseconds.
        asked_ns: i64,
    },
    /// A message that is not a stamped message of geometry_msgs tf moves, or not one it can
    /// read, and why.
    Message(String),
}

impl std::fmt::Display for TfError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            TfError::UnknownFrame(frame) => write!(f, "frame '{frame}' does not exist"),
            TfError::NotConnected { target, source } => {
                write!(f, "frames '{target}' and '{source}' are not connected")
            }
            TfError::Extrapolation { frame, asked_ns, known_ns } => {
                let seconds = |ns: i64| ns as f64 / 1e9;
                let side = if *asked_ns > known_ns.1 { "the future" } else { "the past" };
                write!(
                    f,
                    "the transform of '{frame}' at {:.3} would be a guess into {side}: it is known from {:.3} to {:.3}",
                    seconds(*asked_ns),
                    seconds(known_ns.0),
                    seconds(known_ns.1)
                )
            }
            TfError::Interval { asked_ns } => {
                write!(f, "a velocity over {asked_ns} ns cannot be told: the averaging interval is too small")
            }
            TfError::Message(why) => write!(f, "{why}"),
        }
    }
}

impl std::error::Error for TfError {}

/// What is known of one frame: where it hangs, whether it moves, how often it is told.
#[derive(Debug, Clone, PartialEq)]
pub struct FrameInfo {
    /// Its name.
    pub name: String,
    /// The frame it hangs from; `None` for a root.
    pub parent: Option<String>,
    /// Never moves with respect to its parent (`/tf_static`).
    pub fixed: bool,
    /// Transforms per second, by their stamps (the last few); `None` if fixed, a root, or told once.
    pub hz: Option<f64>,
    /// The stamp of its newest transform; `None` if fixed or a root.
    pub newest: Option<Time>,
}

/// A transform between two frames at an instant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StampedTransform {
    /// What takes data in the source frame to the target frame.
    pub transform: Transform,
    /// The instant it holds at; zero for frames that never move with respect to each other.
    pub stamp: Time,
    /// Whether it is a guess ahead of the latest transform known, made by going on at
    /// the speed the frames had.
    pub extrapolated: bool,
}

// What a lookup sees: everything taken in (`LIVE`), or what was taken in up to the moment a
// cycle began (a view, 8.25 case 16). An entry is seen by a view `b` if `since <= b < until`.
const LIVE: u64 = u64::MAX - 1;
// An entry not replaced yet.
const NEVER: u64 = u64::MAX;

#[derive(Debug, Clone, Copy)]
struct Sample {
    stamp: i64,
    parent: usize,
    transform: Transform,
    // Who said it (the writer of `/tf` as its reader numbers them; 0 if not known).
    writer: u64,
    // When it was taken in, and when it was replaced or let go (generations of the tree).
    since: u64,
    until: u64,
}

impl Sample {
    fn seen(&self, bound: u64) -> bool {
        self.since <= bound && bound < self.until
    }
}

// A transform that holds at every instant, and when it was taken in and replaced.
#[derive(Debug, Clone, Copy)]
struct Fixed {
    parent: usize,
    transform: Transform,
    since: u64,
    until: u64,
}

#[derive(Debug, Default)]
struct Frame {
    name: String,
    // The generation it was first named at.
    born: u64,
    // Never moves with respect to its parent: the transform seen now, and the ones replaced
    // that a view still sees.
    fixed: Vec<Fixed>,
    // Its transforms along time, oldest first.
    samples: VecDeque<Sample>,
    // How many of its entries were replaced and are kept for a view.
    retired: usize,
}

// Why a frame has no transform at an instant. Made and dropped by a lookup that then answers
// ahead of what is known: it holds no text, so that costs no memory.
#[derive(Debug, Clone, Copy)]
enum Miss {
    Nothing,
    Outside { asked: i64, known: (i64, i64) },
}

// The frames from one on, towards the root: `count` of them.
#[derive(Debug, Clone, Copy)]
struct Path {
    from: usize,
    count: usize,
}

impl Frame {
    fn fixed_seen(&self, bound: u64) -> Option<&Fixed> {
        self.fixed.iter().rev().find(|f| f.since <= bound && bound < f.until)
    }

    fn last_seen(&self, bound: u64) -> Option<&Sample> {
        self.samples.iter().rev().find(|s| s.seen(bound))
    }

    fn parent(&self, bound: u64) -> Option<usize> {
        self.fixed_seen(bound).map(|f| f.parent).or_else(|| self.last_seen(bound).map(|s| s.parent))
    }

    // The usual time between two of its transforms: the mean of the last few intervals.
    fn interval(&self, bound: u64) -> Option<i64> {
        let mut seen = self.samples.iter().rev().filter(|s| s.seen(bound)).take(INTERVALS_MEASURED + 1);
        let last = seen.next()?.stamp;
        let (count, first) = seen.fold((0i64, last), |(n, _), s| (n + 1, s.stamp));
        (count > 0).then(|| last.saturating_sub(first) / count)
    }

    // Whether one writer said everything from `from` on, and the transform just before it
    // (what an instant from `from` on is made of): a speed between two writers is a jump.
    fn one_writer_since(&self, from: i64, bound: u64) -> bool {
        let start = self.samples.partition_point(|s| s.stamp < from);
        let before = self.samples.range(..start).rev().find(|s| s.seen(bound));
        let mut writers =
            before.into_iter().chain(self.samples.range(start..).filter(|s| s.seen(bound))).map(|s| s.writer);
        let first = writers.next();
        writers.all(|w| Some(w) == first)
    }

    // The transform to its parent at an instant; `None` asks for any (a fixed frame).
    fn at(&self, when: Option<i64>, bound: u64) -> Result<Transform, Miss> {
        if let Some(fixed) = self.fixed_seen(bound) {
            return Ok(fixed.transform);
        }
        let first = self.samples.iter().find(|s| s.seen(bound));
        let (Some(first), Some(last)) = (first, self.last_seen(bound)) else {
            return Err(Miss::Nothing);
        };
        let Some(when) = when else { return Ok(last.transform) };
        if when < first.stamp || when > last.stamp {
            return Err(Miss::Outside { asked: when, known: (first.stamp, last.stamp) });
        }
        // The first transform seen at or after the instant, and the one before it.
        let index = self.samples.partition_point(|s| s.stamp < when);
        let Some(after) = self.samples.range(index..).find(|s| s.seen(bound)) else {
            return Ok(last.transform);
        };
        let before = self.samples.range(..index).rev().find(|s| s.seen(bound));
        let Some(before) = before.filter(|_| after.stamp != when) else { return Ok(after.transform) };
        // A frame that changed parents in between is not half way between two parents.
        if before.parent != after.parent {
            return Ok(before.transform);
        }
        let ratio = (when - before.stamp) as f64 / (after.stamp - before.stamp) as f64;
        Ok(before.transform.interpolated(&after.transform, ratio))
    }
}

/// The transforms between frames, along time: what is known, and what is asked of it.
///
/// It does not read or write anything: [`Tf`] feeds one from `/tf` and
/// `/tf_static`. Useful on its own to work with transforms that come from elsewhere.
#[derive(Debug)]
pub struct TfTree {
    ids: BTreeMap<String, usize>,
    frames: Vec<Frame>,
    cache_ns: i64,
    future_ns: i64,
    window_ns: i64,
    // What is taken in from now on is of this generation; a view taken now sees what is older.
    generation: u64,
    // The oldest view still open: what it sees is kept until it closes.
    oldest_view: Option<u64>,
    // How many entries were replaced and are kept for a view.
    retired: usize,
}

impl Default for TfTree {
    fn default() -> Self {
        Self::new()
    }
}

fn nanos(duration: Duration) -> i64 {
    crom_shm::signed_ns_of(duration)
}

fn clean(frame: &str) -> &str {
    frame.strip_prefix('/').unwrap_or(frame)
}

impl TfTree {
    /// An empty tree, with the defaults: ten seconds of past, and lookups answered up
    /// to 50 ms ahead of the latest transform.
    pub fn new() -> Self {
        TfTree {
            ids: BTreeMap::new(),
            frames: Vec::new(),
            cache_ns: nanos(DEFAULT_TF_CACHE),
            future_ns: nanos(DEFAULT_TF_FUTURE),
            window_ns: nanos(DEFAULT_TF_WINDOW),
            generation: 0,
            oldest_view: None,
            retired: 0,
        }
    }

    /// Forgets where the frames that move were; what never moves is kept. For when
    /// time itself is reset, and instants of before say nothing about now.
    pub fn forget_moving(&mut self) {
        let (now, keep) = (self.generation, self.oldest_view.is_some());
        for frame in &mut self.frames {
            if keep {
                for sample in frame.samples.iter_mut().filter(|s| s.until == NEVER) {
                    sample.until = now;
                    frame.retired += 1;
                    self.retired += 1;
                }
            } else {
                frame.samples.clear();
            }
        }
    }

    /// How long transforms are kept.
    pub fn set_cache(&mut self, cache: Duration) {
        self.cache_ns = nanos(cache).max(1);
    }

    /// How far ahead of the latest transform a lookup is still answered at least, by going
    /// on at the speed the frames had. Further if the frames are told more slowly: up to
    /// [`TF_FUTURE_INTERVALS`] times the usual interval between the transforms of the
    /// slowest one. Zero turns it off: a lookup ahead of what is known is then an error,
    /// as in `tf2`.
    pub fn set_future_extrapolation(&mut self, ahead: Duration) {
        self.future_ns = nanos(ahead);
    }

    /// The stretch of the past the speed of the frames is measured over, to go ahead of
    /// the latest transform. Zero is ignored.
    pub fn set_extrapolation_window(&mut self, window: Duration) {
        if !window.is_zero() {
            self.window_ns = nanos(window);
        }
    }

    fn id(&mut self, name: &str) -> usize {
        if let Some(id) = self.ids.get(name) {
            return *id;
        }
        self.frames.push(Frame { name: name.to_string(), born: self.generation, ..Frame::default() });
        self.ids.insert(name.to_string(), self.frames.len() - 1);
        self.frames.len() - 1
    }

    /// Tells the tree where `child` is with respect to `parent` at an instant. A fixed
    /// transform holds at every instant. Returns whether it was taken: one that makes no
    /// sense (a frame that is its own parent, a rotation that is none, numbers that are
    /// not) or that is older than what is kept is not.
    pub fn set(&mut self, parent: &str, child: &str, stamp: Time, transform: Transform, fixed: bool) -> bool {
        self.set_from(parent, child, stamp, transform, fixed, 0)
    }

    /// The same, saying who told it (any number that tells the writers apart): a frame
    /// told by another writer has not moved at a speed, it jumped, and a lookup ahead does
    /// not go on at a speed between the two (D-122).
    pub fn set_from(
        &mut self,
        parent: &str,
        child: &str,
        stamp: Time,
        transform: Transform,
        fixed: bool,
        writer: u64,
    ) -> bool {
        let stamp_ns = stamp.nanoseconds();
        let (parent, child) = (clean(parent), clean(child));
        let Some(rotation) = normalized(transform.rotation) else { return false };
        if parent.is_empty()
            || child.is_empty()
            || parent == child
            || !transform.translation.iter().all(|v| v.is_finite())
        {
            return false;
        }
        let transform = Transform { rotation, ..transform };
        let (parent, child) = (self.id(parent), self.id(child));
        let (cache, now, keep) = (self.cache_ns, self.generation, self.oldest_view.is_some());
        let frame = &mut self.frames[child];
        // What a view sees is kept until it closes; without views it goes at once.
        let mut retired = 0;
        if fixed {
            if keep {
                for f in frame.fixed.iter_mut().filter(|f| f.until == NEVER) {
                    f.until = now;
                    retired += 1;
                }
                for s in frame.samples.iter_mut().filter(|s| s.until == NEVER) {
                    s.until = now;
                    retired += 1;
                }
            } else {
                frame.fixed.clear();
                frame.samples.clear();
            }
            frame.fixed.push(Fixed { parent, transform, since: now, until: NEVER });
            frame.retired += retired;
            self.retired += retired;
            return true;
        }
        // What moves is not fixed any more.
        if keep {
            for f in frame.fixed.iter_mut().filter(|f| f.until == NEVER) {
                f.until = now;
                retired += 1;
            }
        } else {
            frame.fixed.clear();
        }
        let newest = frame.samples.iter().rev().find(|s| s.until == NEVER).map_or(stamp_ns, |s| s.stamp.max(stamp_ns));
        let oldest_kept = newest.saturating_sub(cache);
        if stamp_ns < oldest_kept {
            frame.retired += retired;
            self.retired += retired;
            return false;
        }
        // After every entry of the same instant: among them, the last one counts.
        let mut index = frame.samples.partition_point(|s| s.stamp <= stamp_ns);
        let sample = Sample { stamp: stamp_ns, parent, transform, writer, since: now, until: NEVER };
        // Said twice for one instant: the last word counts.
        let same =
            frame.samples.range(..index).rev().take_while(|s| s.stamp == stamp_ns).position(|s| s.until == NEVER);
        if let Some(back) = same {
            let at = index - 1 - back;
            if keep {
                frame.samples[at].until = now;
                retired += 1;
            } else {
                frame.samples.remove(at);
                index -= 1;
            }
        }
        frame.samples.insert(index, sample);
        if keep {
            for s in frame.samples.iter_mut().take_while(|s| s.stamp < oldest_kept).filter(|s| s.until == NEVER) {
                s.until = now;
                retired += 1;
            }
        } else {
            while frame.samples.front().is_some_and(|s| s.stamp < oldest_kept) {
                frame.samples.pop_front();
            }
        }
        frame.retired += retired;
        self.retired += retired;
        true
    }

    // Room for what one update can bring, made between cycles so that a step never reserves
    // (§8.22): for each frame that moves, `moving` more transforms (and half what it holds,
    // as it grows to its cache); for each fixed one, `fixed` more.
    fn make_room(&mut self, moving: usize, fixed: usize) {
        for frame in &mut self.frames {
            if !frame.samples.is_empty() {
                let want = moving.max(frame.samples.len() / 2);
                if frame.samples.capacity() - frame.samples.len() < want {
                    frame.samples.reserve(want);
                }
            }
            if !frame.fixed.is_empty() && frame.fixed.capacity() - frame.fixed.len() < fixed {
                frame.fixed.reserve(fixed);
            }
        }
    }

    // A view of what is known now: what is taken in from here on, it does not see.
    fn pin(&mut self) -> u64 {
        let bound = self.generation;
        self.generation += 1;
        bound
    }

    // The oldest view still open; what no open view sees any more is let go.
    fn set_oldest_view(&mut self, oldest: Option<u64>) {
        self.oldest_view = oldest;
        if self.retired == 0 {
            return;
        }
        let floor = oldest.unwrap_or(LIVE);
        let mut retired = 0;
        for frame in self.frames.iter_mut().filter(|f| f.retired > 0) {
            frame.samples.retain(|s| s.until == NEVER || s.until > floor);
            frame.fixed.retain(|f| f.until == NEVER || f.until > floor);
            frame.retired = frame.samples.iter().filter(|s| s.until != NEVER).count()
                + frame.fixed.iter().filter(|f| f.until != NEVER).count();
            retired += frame.retired;
        }
        self.retired = retired;
    }

    /// What is known now, to ask of it.
    pub fn view(&self) -> TfView<'_> {
        TfView { tree: self, bound: LIVE }
    }

    /// Whether anything was ever said about a frame.
    pub fn has_frame(&self, frame: &str) -> bool {
        self.view().has_frame(frame)
    }

    /// The frames that are known, sorted.
    pub fn frames(&self) -> Vec<&str> {
        self.ids.keys().map(String::as_str).collect()
    }

    /// What is known of `frame`; `None` if nothing was ever said about it.
    pub fn frame_info(&self, frame: &str) -> Option<FrameInfo> {
        let f = &self.frames[*self.ids.get(clean(frame))?];
        let fixed = f.fixed_seen(LIVE).is_some();
        let hz = f.interval(LIVE).filter(|ns| *ns > 0).map(|ns| 1e9 / ns as f64).filter(|_| !fixed);
        Some(FrameInfo {
            name: f.name.clone(),
            parent: f.parent(LIVE).map(|p| self.frames[p].name.clone()),
            fixed,
            hz,
            newest: f.last_seen(LIVE).map(|s| Time::from_nanoseconds(s.stamp)).filter(|_| !fixed),
        })
    }

    /// The frame `frame` hangs from, if it is known to hang from one.
    pub fn parent(&self, frame: &str) -> Option<&str> {
        self.view().parent(frame)
    }

    /// The latest transform there is between two frames: what takes data in `source` to
    /// `target`, at the latest instant every frame in between has something about.
    pub fn latest(&self, target: &str, source: &str) -> Result<StampedTransform, TfError> {
        self.view().latest(target, source)
    }

    /// The transform between two frames at an instant: what takes data in `source` to
    /// `target`. Between two transforms it is interpolated. A little ahead of the latest one
    /// (see [`TfTree::set_future_extrapolation`]) it is what the frames would do by going on
    /// at the speed they had; further ahead, or before what is kept, it is an error. An
    /// instant of zero asks for the latest, as in `tf2`.
    pub fn at(&self, target: &str, source: &str, when: Time) -> Result<StampedTransform, TfError> {
        self.view().at(target, source, when)
    }

    /// The transform of `source` at one instant to `target` at another, through a frame
    /// that does not move meanwhile (`fixed`): where something seen then is now.
    pub fn at_through(
        &self,
        target: &str,
        target_at: Time,
        source: &str,
        source_at: Time,
        fixed: &str,
    ) -> Result<StampedTransform, TfError> {
        self.view().at_through(target, target_at, source, source_at, fixed)
    }
}

/// What a tree knew at a moment, to ask of it: [`TfTree::view`] sees what it knows now; a
/// [`SharedTf`] gives each cycle what was known when it began.
#[derive(Debug, Clone, Copy)]
pub struct TfView<'a> {
    tree: &'a TfTree,
    bound: u64,
}

impl<'a> TfView<'a> {
    fn frame(&self, id: usize) -> &'a Frame {
        &self.tree.frames[id]
    }

    fn known(&self, name: &str) -> Option<usize> {
        self.tree.ids.get(clean(name)).copied().filter(|id| self.frame(*id).born <= self.bound)
    }

    /// Whether anything was said about a frame.
    pub fn has_frame(&self, frame: &str) -> bool {
        self.known(frame).is_some()
    }

    /// The frame `frame` hangs from, if it is known to hang from one.
    pub fn parent(&self, frame: &str) -> Option<&'a str> {
        let id = self.known(frame)?;
        self.frame(id).parent(self.bound).map(|parent| self.frame(parent).name.as_str())
    }

    // The frames from `frame` on, each the parent of the one before. Without end if they
    // hang from each other in a ring.
    fn up(&self, frame: usize) -> impl Iterator<Item = usize> + 'a {
        let (tree, bound) = (self.tree, self.bound);
        std::iter::successors(Some(frame), move |f| tree.frames[*f].parent(bound))
    }

    fn along(&self, path: Path) -> impl Iterator<Item = usize> + 'a {
        self.up(path.from).take(path.count)
    }

    // From `frame` up to the root of its tree, each frame once.
    fn chain(&self, frame: usize) -> Path {
        let mut chain = Path { from: frame, count: 1 };
        for parent in self.up(frame).skip(1) {
            if chain.count >= MAX_CHAIN || self.along(chain).any(|f| f == parent) {
                break;
            }
            chain.count += 1;
        }
        chain
    }

    // The frames to go through from `source` and from `target` up to the first one they
    // share, that one left out.
    fn paths(&self, target: &str, source: &str) -> Result<[Path; 2], TfError> {
        let id = |name: &str| self.known(name).ok_or_else(|| TfError::UnknownFrame(name.to_string()));
        let (target_id, source_id) = (id(target)?, id(source)?);
        let (up_source, up_target) = (self.chain(source_id), self.chain(target_id));
        let shared = self
            .along(up_source)
            .enumerate()
            .find_map(|(i, frame)| self.along(up_target).position(|f| f == frame).map(|j| (i, j)));
        let Some((i, j)) = shared else {
            return Err(TfError::NotConnected { target: target.to_string(), source: source.to_string() });
        };
        Ok([Path { count: i, ..up_source }, Path { count: j, ..up_target }])
    }

    fn every(&self, paths: &[Path; 2]) -> impl Iterator<Item = &'a Frame> + 'a {
        let tree = self.tree;
        self.along(paths[0]).chain(self.along(paths[1])).map(move |f| &tree.frames[f])
    }

    // The latest instant every moving frame of the two paths has something about; `None`
    // if none of them moves.
    fn latest_common(&self, paths: &[Path; 2]) -> Option<i64> {
        let bound = self.bound;
        self.every(paths)
            .filter(|frame| frame.fixed_seen(bound).is_none())
            .filter_map(|frame| frame.last_seen(bound).map(|s| s.stamp))
            .min()
    }

    // How far ahead of the latest transform a lookup through these frames is answered.
    fn horizon(&self, paths: &[Path; 2]) -> i64 {
        if self.tree.future_ns == 0 {
            return 0;
        }
        let bound = self.bound;
        let slowest = self.every(paths).filter_map(|f| f.interval(bound)).max();
        let by_interval = slowest.map_or(0, |interval| (interval as f64 * TF_FUTURE_INTERVALS) as i64);
        self.tree.future_ns.max(by_interval)
    }

    fn evaluate(&self, paths: &[Path; 2], when: Option<i64>) -> Result<Transform, (usize, Miss)> {
        // From a frame up to the shared one: each transform takes data to the parent.
        let up = |path: Path| -> Result<Transform, (usize, Miss)> {
            let mut total = Transform::IDENTITY;
            for frame in self.along(path) {
                total = self.frame(frame).at(when, self.bound).map_err(|miss| (frame, miss))?.then(&total);
            }
            Ok(total)
        };
        Ok(up(paths[1])?.inverse().then(&up(paths[0])?))
    }

    // What a lookup that gives up says.
    fn why(&self, (frame, miss): (usize, Miss)) -> TfError {
        let frame = self.frame(frame).name.clone();
        match miss {
            Miss::Nothing => TfError::UnknownFrame(frame),
            Miss::Outside { asked, known } => TfError::Extrapolation { frame, asked_ns: asked, known_ns: known },
        }
    }

    /// The latest transform there is between two frames. See [`TfTree::latest`].
    pub fn latest(&self, target: &str, source: &str) -> Result<StampedTransform, TfError> {
        let paths = self.paths(target, source)?;
        let when = self.latest_common(&paths);
        Ok(StampedTransform {
            transform: self.evaluate(&paths, when).map_err(|e| self.why(e))?,
            stamp: Time::from_nanoseconds(when.unwrap_or(0)),
            extrapolated: false,
        })
    }

    /// The transform between two frames at an instant. See [`TfTree::at`].
    pub fn at(&self, target: &str, source: &str, when: Time) -> Result<StampedTransform, TfError> {
        if when == Time::ZERO {
            return self.latest(target, source);
        }
        let when_ns = when.nanoseconds();
        let paths = self.paths(target, source)?;
        let Some(latest) = self.latest_common(&paths) else {
            // Frames that never move with respect to each other: the same at any instant.
            let transform = self.evaluate(&paths, None).map_err(|e| self.why(e))?;
            return Ok(StampedTransform { transform, stamp: when, extrapolated: false });
        };
        match self.evaluate(&paths, Some(when_ns)) {
            Ok(transform) => Ok(StampedTransform { transform, stamp: when, extrapolated: false }),
            Err(error @ (_, Miss::Outside { .. })) => {
                let ahead = when_ns.saturating_sub(latest);
                if ahead <= 0 || ahead > self.horizon(&paths) {
                    return Err(self.why(error));
                }
                let window = self.tree.window_ns;
                // The speed of the whole chain over the last stretch, kept for a while
                // longer: T(latest + a w) = T(latest) (T(latest - w)^-1 T(latest))^a.
                let (Ok(last), Ok(before)) =
                    (self.evaluate(&paths, Some(latest)), self.evaluate(&paths, Some(latest - window)))
                else {
                    // Not enough past to know the speed.
                    return Err(self.why(error));
                };
                // A frame told by another writer in that stretch jumped: no speed, the latest
                // is held (D-122).
                let since = latest - window;
                let bound = self.bound;
                if !self.every(&paths).all(|frame| frame.one_writer_since(since, bound)) {
                    return Ok(StampedTransform { transform: last, stamp: when, extrapolated: true });
                }
                let step = before.inverse().then(&last);
                let transform = last.then(&step.power(ahead as f64 / window as f64));
                Ok(StampedTransform { transform, stamp: when, extrapolated: true })
            }
            Err(error) => Err(self.why(error)),
        }
    }

    /// The transform of `source` at one instant to `target` at another, through a frame
    /// that does not move meanwhile. See [`TfTree::at_through`].
    pub fn at_through(
        &self,
        target: &str,
        target_at: Time,
        source: &str,
        source_at: Time,
        fixed: &str,
    ) -> Result<StampedTransform, TfError> {
        let (to_target, from_source) = (self.at(target, fixed, target_at)?, self.at(fixed, source, source_at)?);
        Ok(StampedTransform {
            transform: to_target.transform.then(&from_source.transform),
            stamp: to_target.stamp,
            extrapolated: to_target.extrapolated || from_source.extrapolated,
        })
    }

    /// `value`, which is in frame `frame_id` at instant `stamp` (its header), in frame
    /// `target`, as `tf2`'s `Buffer::transform` gives it: by the transform at that instant
    /// (zero: the latest), never waiting. Also gives the transform used, whose stamp is the
    /// one of the result.
    pub fn transform<T: Transformable>(
        &self,
        value: &T,
        frame_id: &str,
        stamp: Time,
        target: &str,
    ) -> Result<(T, StampedTransform), TfError> {
        let used = self.at(target, frame_id, stamp)?;
        Ok((value.transformed_by(&used.transform), used))
    }

    /// `msg`, a stamped message of geometry_msgs (PointStamped, Vector3Stamped, only turned,
    /// QuaternionStamped, PoseStamped, TransformStamped, WrenchStamped,
    /// PoseWithCovarianceStamped, its covariance turned), in frame `target`, as `tf2`'s
    /// `Buffer::transform`: by the transform at the instant of its header (zero: the latest),
    /// never waiting. A copy that says `target` and the instant of that transform; any type
    /// generated for those messages.
    pub fn transform_message<M: crate::Message>(&self, msg: &M, target: &str) -> Result<M, TfError> {
        let wrong = |e: MessageError| TfError::Message(format!("{}: {}", M::TYPE, e.0));
        let mut bytes = Vec::new();
        msg.encode(&mut bytes).map_err(wrong)?;
        let moved = stamped::transform(self, M::TYPE, &bytes, target)?;
        M::decode(&moved).map_err(wrong)
    }

    /// How fast `tracking` moves with respect to `observation` at `time`, measured over
    /// `averaging`, as `tf2`'s `lookupVelocity`: the velocity of the origin of `tracking`,
    /// and its angular velocity, both in `observation`.
    pub fn lookup_velocity(
        &self,
        tracking: &str,
        observation: &str,
        time: Time,
        averaging: Duration,
    ) -> Result<Velocity, TfError> {
        self.lookup_velocity_full(tracking, observation, observation, [0.0; 3], tracking, time, averaging)
    }

    /// Like [`TfView::lookup_velocity`], of the point `point` of frame `point_frame` that
    /// moves with `tracking` (where it is at `time`), and in frame `reference`.
    ///
    /// The window is `tf2`'s: centred on `time`, ending at the latest transform at most, and
    /// the stamp is its middle. Unlike `tf2` (whose formula turns the velocity by the
    /// orientation of `tracking` and multiplies vectors element by element), the answer is
    /// what its documentation says; both agree for a frame that does not turn with respect
    /// to `reference` and for a turn about an axis through the point.
    #[allow(clippy::too_many_arguments)]
    pub fn lookup_velocity_full(
        &self,
        tracking: &str,
        observation: &str,
        reference: &str,
        point: [f64; 3],
        point_frame: &str,
        time: Time,
        averaging: Duration,
    ) -> Result<Velocity, TfError> {
        let averaging_ns = nanos(averaging);
        let paths = self.paths(observation, tracking)?;
        let Some(latest) = self.latest_common(&paths) else {
            // Frames that never move with respect to each other.
            self.paths(reference, observation)?;
            self.paths(observation, point_frame)?;
            return Ok(Velocity { linear: [0.0; 3], angular: [0.0; 3], stamp: time });
        };
        // Zero asks for the latest, as a lookup does.
        let time_ns = if time == Time::ZERO { latest } else { time.nanoseconds() };
        let end = time_ns.saturating_add(averaging_ns / 2).min(latest);
        // As tf2: no window that starts before the epoch (10 us after it at least).
        let start = (averaging_ns.saturating_add(10_000)).max(end) - averaging_ns;
        let span_ns = end - start;
        if span_ns <= 0 {
            return Err(TfError::Interval { asked_ns: averaging_ns });
        }
        let span = span_ns as f64 / 1e9;
        let at = |target: &str, source: &str, ns: i64| self.at(target, source, Time::from_nanoseconds(ns));
        let (first, last) = (at(observation, tracking, start)?.transform, at(observation, tracking, end)?.transform);
        // The turn between the two, about an axis seen in `observation`.
        let mut turn =
            normalized(quat_mul(conjugate(first.rotation), last.rotation)).unwrap_or(Transform::IDENTITY.rotation);
        if turn[3] < 0.0 {
            turn = [-turn[0], -turn[1], -turn[2], -turn[3]];
        }
        let sin_half = (turn[0] * turn[0] + turn[1] * turn[1] + turn[2] * turn[2]).sqrt();
        let angle = 2.0 * sin_half.atan2(turn[3]);
        let axis = if sin_half > 1e-15 { scale([turn[0], turn[1], turn[2]], 1.0 / sin_half) } else { [1.0, 0.0, 0.0] };
        let angular = scale(rotate(first.rotation, axis), angle / span);
        let moved = sub(last.translation, first.translation);
        let origin_speed = scale(moved, 1.0 / span);
        // The point, and the origin of `tracking`, in `observation` at `time`.
        let origin = at(observation, tracking, time_ns)?.transform.translation;
        let place = at(observation, point_frame, time_ns)?.transform.apply(point);
        let linear = add(origin_speed, cross(angular, sub(place, origin)));
        let turned = at(reference, observation, time_ns)?.transform;
        Ok(Velocity {
            linear: turned.rotate(linear),
            angular: turned.rotate(angular),
            stamp: Time::from_nanoseconds(start + averaging_ns / 2),
        })
    }
}

/// One transform of a `tf2_msgs/msg/TFMessage`.
#[derive(Debug, Clone, PartialEq)]
pub struct FrameTransform {
    /// The frame the child hangs from.
    pub parent: String,
    /// The frame placed.
    pub child: String,
    /// When it holds.
    pub stamp: Time,
    /// Where the child is with respect to its parent.
    pub transform: Transform,
}

/// Writes a `tf2_msgs/msg/TFMessage`.
pub fn encode_tf_message(transforms: &[FrameTransform], out: &mut Vec<u8>) -> Result<(), MessageError> {
    encode_all(transforms.iter().map(|t| (t.parent.as_str(), t.child.as_str(), t.stamp, t.transform)), out)
}

fn encode_all<'a>(
    transforms: impl ExactSizeIterator<Item = (&'a str, &'a str, Time, Transform)>,
    out: &mut Vec<u8>,
) -> Result<(), MessageError> {
    let mut w = Writer::new(out);
    w.len(transforms.len())?;
    for (parent, child, stamp, transform) in transforms {
        let (sec, nanosec) = crate::time::ns_to_msg(stamp.nanoseconds());
        w.i32(sec);
        w.u32(nanosec);
        w.string(parent)?;
        w.string(child)?;
        transform.translation.iter().chain(&transform.rotation).for_each(|v| w.f64(*v));
    }
    Ok(())
}

/// Reads a `tf2_msgs/msg/TFMessage`, calling `each` with every transform.
pub fn decode_tf_message(bytes: &[u8], mut each: impl FnMut(&str, &str, i64, Transform)) -> Result<(), MessageError> {
    let mut r = Reader::new(bytes)?;
    for _ in 0..r.count(72)? {
        let stamp = i64::from(r.i32()?) * 1_000_000_000 + i64::from(r.u32()?);
        let (parent, child) = (r.str()?, r.str()?);
        let translation = [r.f64()?, r.f64()?, r.f64()?];
        let rotation = [r.f64()?, r.f64()?, r.f64()?, r.f64()?];
        each(parent, child, stamp, Transform { translation, rotation });
    }
    Ok(())
}

/// The transforms between frames, as a component sees them: a [`TfTree`] fed from
/// `/tf` and `/tf_static`.
///
/// ```ignore
/// let mut tf = component.tf()?;
/// // In the step of the component (hand `tf` to `run` with its other inputs):
/// if let Ok(pose) = tf.at("map", "base_link", ctx.now()) {
///     // pose.transform, pose.extrapolated
/// }
/// ```
///
/// A lookup never waits. Handed to [`Component::run`], the buffer takes in what arrived
/// between cycles and when each cycle begins, and holds still during the step; otherwise
/// [`Tf::update`] does it.
#[derive(Debug)]
pub struct Tf {
    tree: TfTree,
    moving: BytesIn,
    fixed: BytesIn,
    // The clock of the domain, and its epoch when the transforms were last taken in.
    clock: crate::Clock,
    epoch: u32,
}

impl Tf {
    /// Takes in the transforms that arrived. Returns how many messages there were.
    pub fn update(&mut self) -> Result<usize, Error> {
        // Time was reset (a simulator that starts again, a recording played from its
        // start): where things were at instants of another time says nothing now.
        let epoch = self.clock.state().epoch;
        if epoch != self.epoch {
            self.epoch = epoch;
            self.tree.forget_moving();
        }
        let tree = &mut self.tree;
        let mut first_error = None;
        // What moves, written ahead of the clock, is of another time (D-166): a message left
        // from before the time was reset (a recording played again) would be taken as where
        // things will be, and lookups would interpolate towards it. What does not move has no
        // time.
        let now = self.clock.now().nanoseconds();
        let mut take = |input: &mut BytesIn, fixed: bool| {
            input.drain(|bytes, info| {
                if !fixed && info.stamp.nanoseconds() > now {
                    return;
                }
                // A message that is not one is the business of whoever sent it.
                let read = decode_tf_message(bytes, |parent, child, stamp, transform| {
                    tree.set_from(parent, child, Time::from_nanoseconds(stamp), transform, fixed, info.writer);
                });
                if let Err(e) = read {
                    first_error.get_or_insert(e);
                }
            })
        };
        let count = take(&mut self.fixed, true)? + take(&mut self.moving, false)?;
        match first_error {
            Some(e) => Err(Error::Message { topic: "/tf".to_string(), reason: e.0 }),
            None => Ok(count),
        }
    }

    /// What is known, to ask of it: see [`TfTree::at`], [`TfTree::latest`].
    pub fn tree(&self) -> &TfTree {
        &self.tree
    }

    /// What is known, to change how it answers: see [`TfTree::set_future_extrapolation`].
    pub fn tree_mut(&mut self) -> &mut TfTree {
        &mut self.tree
    }

    /// The transform between two frames at an instant. See [`TfTree::at`].
    pub fn at(&self, target: &str, source: &str, when: Time) -> Result<StampedTransform, TfError> {
        self.tree.at(target, source, when)
    }

    /// The latest transform there is between two frames. See [`TfTree::latest`].
    pub fn latest(&self, target: &str, source: &str) -> Result<StampedTransform, TfError> {
        self.tree.latest(target, source)
    }

    /// What is known, to ask of it: lookups, transforms of values, velocities.
    pub fn view(&self) -> TfView<'_> {
        self.tree.view()
    }

    /// A stamped message of geometry_msgs in frame `target`, as `tf2`'s `Buffer::transform`.
    /// See [`TfView::transform_message`].
    pub fn transform<M: crate::Message>(&self, msg: &M, target: &str) -> Result<M, TfError> {
        self.view().transform_message(msg, target)
    }

    /// How fast `tracking` moves with respect to `observation`, as `tf2`'s `lookupVelocity`.
    /// See [`TfView::lookup_velocity`].
    pub fn lookup_velocity(
        &self,
        tracking: &str,
        observation: &str,
        time: Time,
        averaging: Duration,
    ) -> Result<Velocity, TfError> {
        self.view().lookup_velocity(tracking, observation, time, averaging)
    }

    /// Makes it a buffer the cycles of a component share, each with its own view: see
    /// [`SharedTf`].
    pub fn share(self) -> SharedTf {
        SharedTf { inner: Arc::new(Mutex::new(Viewed { tf: self, views: Vec::new(), ports: 0 })) }
    }
}

impl Port for Tf {
    fn begin_cycle(&mut self, _now: Time) -> Result<PortState, Error> {
        // A transform that cannot be read does not stop the cycle: the others are in.
        match self.update() {
            Ok(_) | Err(Error::Message { .. }) => Ok(PortState::Ready),
            Err(e) => Err(e),
        }
    }

    fn end_cycle(&mut self) {}

    fn port_topic(&self) -> &str {
        "/tf"
    }

    fn between_cycles(&mut self) {
        self.moving.between_cycles();
        self.fixed.between_cycles();
        // What arrived meanwhile is taken in now, outside the step: a backlog (the first
        // cycle, or the first after activation) does not make the next cycle late. An error
        // is said by the picture of the cycle.
        let _ = self.update();
        self.make_room();
    }

    fn prepare_realtime(&mut self) -> Result<(), Error> {
        self.moving.prepare_realtime()?;
        self.fixed.prepare_realtime()?;
        let _ = self.update();
        self.make_room();
        Ok(())
    }
}

impl Tf {
    // What the next update can bring fits without reserving inside the step.
    fn make_room(&mut self) {
        self.tree.make_room(self.moving.most_per_drain(), self.fixed.most_per_drain());
    }
}

// The views of a shared buffer: who took each (`view_key`) and what it sees.
#[derive(Debug)]
struct Viewed {
    tf: Tf,
    views: Vec<(u64, u64)>,
    // How many of its ports were readied for real time.
    ports: usize,
}

impl Viewed {
    // What the caller sees: what its cycle took when it began, or everything.
    fn bound(&self) -> u64 {
        let key = view_key();
        self.views.iter().rev().find(|(k, _)| *k == key).map_or(LIVE, |(_, bound)| *bound)
    }

    fn opened(&mut self) {
        let oldest = self.views.iter().map(|(_, bound)| *bound).min();
        self.tf.tree.set_oldest_view(oldest);
    }
}

thread_local! {
    // The activity whose step this thread makes for it (a step handed over), 0 for none.
    static VIEWING: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

// Who is asking: the activity this thread runs, the one whose step it makes, or the thread.
fn view_key() -> u64 {
    match (crate::activity::current(), VIEWING.with(std::cell::Cell::get)) {
        (0, 0) => (1 << 63) | u64::from(crom_shm::PiLock::this_thread()),
        (0, lent) => lent,
        (activity, _) => activity,
    }
}

/// From now on, the lookups of this thread in a [`SharedTf`] see what the cycle of `owner`
/// took when it began: for the steps a binding makes outside the threads of CROM (`None`:
/// what this thread's own cycles took).
#[doc(hidden)]
pub fn view_as(owner: Option<&crate::Owner>) {
    VIEWING.with(|v| v.set(owner.map_or(0, crate::Owner::id)));
}

/// A buffer of transforms that several cycles of a component share (8.25, case 16): each
/// takes in what arrived when it begins, and until it ends sees what was known then,
/// whatever another cycle takes in meanwhile. Nothing is copied for that: what a view still
/// sees is kept until it ends.
///
/// ```ignore
/// let tf = component.tf()?.share();
/// // Hand a clone to each activity with its ports; in a step:
/// tf.view(|tf| tf.at("map", "base_link", ctx.now()));
/// ```
#[derive(Debug, Clone)]
pub struct SharedTf {
    inner: Arc<Mutex<Viewed>>,
}

/// A [`SharedTf`] that does not keep it alive.
#[derive(Debug, Clone)]
pub struct WeakTf(Weak<Mutex<Viewed>>);

impl WeakTf {
    /// The buffer, while somebody keeps it.
    pub fn upgrade(&self) -> Option<SharedTf> {
        self.0.upgrade().map(|inner| SharedTf { inner })
    }

    /// Whether nobody keeps it any more.
    pub fn is_gone(&self) -> bool {
        self.0.strong_count() == 0
    }
}

impl SharedTf {
    fn lock(&self) -> std::sync::MutexGuard<'_, Viewed> {
        self.inner.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Asks what the caller sees: inside a step, what its cycle took when it began.
    pub fn view<R>(&self, ask: impl FnOnce(TfView<'_>) -> R) -> R {
        let viewed = self.lock();
        let bound = viewed.bound();
        ask(TfView { tree: &viewed.tf.tree, bound })
    }

    /// A stamped message of geometry_msgs in frame `target`, by what the caller sees (see
    /// [`SharedTf::view`], [`TfView::transform_message`]).
    pub fn transform<M: crate::Message>(&self, msg: &M, target: &str) -> Result<M, TfError> {
        self.view(|v| v.transform_message(msg, target))
    }

    /// How fast `tracking` moves with respect to `observation`, by what the caller sees (see
    /// [`TfView::lookup_velocity`]).
    pub fn lookup_velocity(
        &self,
        tracking: &str,
        observation: &str,
        time: Time,
        averaging: Duration,
    ) -> Result<Velocity, TfError> {
        self.view(|v| v.lookup_velocity(tracking, observation, time, averaging))
    }

    /// Changes how it answers, or tells it transforms (see [`TfTree::set`]): seen by a cycle
    /// from its next one, or at once outside cycles.
    pub fn with_tree<R>(&self, change: impl FnOnce(&mut TfTree) -> R) -> R {
        change(&mut self.lock().tf.tree)
    }

    /// Takes in the transforms that arrived (see [`Tf::update`]); inside a step, its view
    /// sees them from now on.
    pub fn update(&self) -> Result<usize, Error> {
        let key = view_key();
        let mut viewed = self.lock();
        let taken = viewed.tf.update();
        if let Some(at) = viewed.views.iter().rposition(|(k, _)| *k == key) {
            let bound = viewed.tf.tree.pin();
            viewed.views[at].1 = bound;
            viewed.opened();
        }
        taken
    }

    /// The same buffer, not kept alive by this.
    pub fn downgrade(&self) -> WeakTf {
        WeakTf(Arc::downgrade(&self.inner))
    }
}

impl Port for SharedTf {
    fn begin_cycle(&mut self, now: Time) -> Result<PortState, Error> {
        let key = view_key();
        let mut viewed = self.lock();
        let taken = viewed.tf.begin_cycle(now);
        let bound = viewed.tf.tree.pin();
        viewed.views.push((key, bound));
        viewed.opened();
        taken
    }

    fn end_cycle(&mut self) {
        let key = view_key();
        let mut viewed = self.lock();
        if let Some(at) = viewed.views.iter().rposition(|(k, _)| *k == key) {
            viewed.views.remove(at);
            viewed.opened();
        }
    }

    fn port_topic(&self) -> &str {
        "/tf"
    }

    fn between_cycles(&mut self) {
        self.lock().tf.between_cycles();
    }

    fn prepare_realtime(&mut self) -> Result<(), Error> {
        let mut viewed = self.lock();
        // Each port of the buffer opens one view at a time: room for it, now.
        viewed.ports += 1;
        let more = viewed.ports.saturating_sub(viewed.views.len());
        viewed.views.reserve(more);
        viewed.tf.prepare_realtime()
    }
}

/// Tells where frames are: on `/tf` the ones that move, on `/tf_static` the ones that
/// do not.
#[derive(Debug)]
pub struct TfBroadcaster {
    moving: BytesOut,
    fixed: Option<BytesOut>,
    // Every fixed transform this broadcaster told: they are told together, so that
    // whoever arrives later gets all of them.
    told: Vec<FrameTransform>,
    buffer: Vec<u8>,
}

impl TfBroadcaster {
    fn tell<'a>(
        &mut self,
        transforms: impl ExactSizeIterator<Item = (&'a str, &'a str, Time, Transform)>,
    ) -> Result<(), Error> {
        self.buffer.clear();
        encode_all(transforms, &mut self.buffer).map_err(|e| Error::Message { topic: "/tf".into(), reason: e.0 })?;
        self.moving.set(&self.buffer).map(|_| ())
    }

    /// Tells where `child` is with respect to `parent` at an instant.
    pub fn send(&mut self, parent: &str, child: &str, stamp: Time, transform: Transform) -> Result<(), Error> {
        self.tell(std::iter::once((parent, child, stamp, transform)))
    }

    /// Tells several transforms at once, in one message.
    pub fn send_all(&mut self, transforms: &[FrameTransform]) -> Result<(), Error> {
        self.tell(transforms.iter().map(|t| (t.parent.as_str(), t.child.as_str(), t.stamp, t.transform)))
    }

    /// Tells where `child` is with respect to `parent`, for good: a transform that
    /// holds at every instant, and that whoever arrives later still gets.
    pub fn send_static(&mut self, parent: &str, child: &str, transform: Transform) -> Result<(), Error> {
        let Some(fixed) = self.fixed.as_mut() else {
            return Err(Error::Message {
                topic: "/tf_static".into(),
                reason: "this broadcaster has no /tf_static".into(),
            });
        };
        let told = FrameTransform { parent: parent.into(), child: child.into(), stamp: Time::ZERO, transform };
        match self.told.iter_mut().find(|t| t.child == told.child) {
            Some(same) => *same = told,
            None => self.told.push(told),
        }
        self.buffer.clear();
        encode_tf_message(&self.told, &mut self.buffer)
            .map_err(|e| Error::Message { topic: "/tf_static".into(), reason: e.0 })?;
        fixed.set(&self.buffer).map(|_| ())
    }
}

impl<S: Source> Component<S> {
    /// The transforms between frames, read from `/tf` and `/tf_static`.
    pub fn tf(&mut self) -> Result<Tf, Error> {
        let moving = Options { depth: TF_DEPTH, ..Options::default() };
        let fixed = Options { transient_local: true, ..moving };
        let clock = self.clock().clone();
        Ok(Tf {
            epoch: clock.state().epoch,
            clock,
            tree: TfTree::new(),
            moving: self.connect_in_bytes("/tf", "tf2_msgs/msg/TFMessage", moving)?,
            fixed: self.connect_in_bytes("/tf_static", "tf2_msgs/msg/TFMessage", fixed)?,
        })
    }

    /// Tells where frames are, on `/tf` and `/tf_static`.
    pub fn tf_broadcaster(&mut self) -> Result<TfBroadcaster, Error> {
        self.tf_broadcaster_with(Options::default())
    }

    /// [`Component::tf_broadcaster`] whose outputs take `options`: its `capacity`, `fixed`,
    /// `max_readers`, `wait_free_readers`, `local`, `integrity` and `valid_for` (the depth and
    /// durability are those of TF). Fixed, a real-time reader of `/tf` reads it wait-free
    /// (D-177); a message larger than `capacity` is then an error.
    pub fn tf_broadcaster_with(&mut self, options: Options) -> Result<TfBroadcaster, Error> {
        let moving = Options { depth: TF_DEPTH, transient_local: false, history: 0, ..options };
        let fixed = Options { transient_local: true, depth: 1, history: 0, valid_for: None, ..options };
        Ok(TfBroadcaster {
            moving: self.connect_out_bytes_as(
                "/tf",
                "tf2_msgs/msg/TFMessage",
                moving,
                crate::shape::Class::Transforms,
            )?,
            fixed: Some(self.connect_out_bytes("/tf_static", "tf2_msgs/msg/TFMessage", fixed)?),
            told: Vec::new(),
            buffer: Vec::new(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    const MS: i64 = 1_000_000;

    fn near(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    fn same(a: &Transform, b: &Transform) -> bool {
        let flipped = a.rotation.iter().zip(&b.rotation).all(|(x, y)| near(*x, -*y));
        a.translation.iter().zip(&b.translation).all(|(x, y)| near(*x, *y))
            && (a.rotation.iter().zip(&b.rotation).all(|(x, y)| near(*x, *y)) || flipped)
    }

    #[test]
    fn transforms_compose_invert_and_move_points() {
        let a = Transform::from_xy_yaw(1.0, 2.0, FRAC_PI_2);
        let b = Transform::from_translation(1.0, 0.0, 0.5);
        // A point one metre ahead of a robot at (1, 2) that looks along +y.
        let point = a.apply([1.0, 0.0, 0.0]);
        assert!(near(point[0], 1.0) && near(point[1], 3.0) && near(point[2], 0.0), "{point:?}");
        let both = a.then(&b);
        assert!(same(&both, &Transform { translation: [1.0, 3.0, 0.5], rotation: a.rotation }), "{both:?}");
        assert!(same(&a.then(&a.inverse()), &Transform::IDENTITY));
        assert!(same(&a.inverse().then(&a), &Transform::IDENTITY));
        assert!(near(a.yaw(), FRAC_PI_2) && near(Transform::IDENTITY.yaw(), 0.0));
        assert!(same(&both.inverse(), &b.inverse().then(&a.inverse())));
    }

    #[test]
    fn interpolation_is_a_line_and_an_arc() {
        let a = Transform::from_xy_yaw(0.0, 0.0, 0.0);
        let b = Transform::from_xy_yaw(2.0, 4.0, FRAC_PI_2);
        assert!(same(&a.interpolated(&b, 0.0), &a) && same(&a.interpolated(&b, 1.0), &b));
        let half = a.interpolated(&b, 0.5);
        assert!(same(&half, &Transform::from_xy_yaw(1.0, 2.0, FRAC_PI_2 / 2.0)), "{half:?}");
        // The short way round, also across the point where the sign of a quaternion flips.
        let c = Transform::from_xy_yaw(0.0, 0.0, PI - 0.1);
        let d = Transform::from_xy_yaw(0.0, 0.0, -PI + 0.1);
        assert!(near(c.interpolated(&d, 0.5).yaw().abs(), PI));
        // Two rotations that are the same one.
        assert!(same(&a.interpolated(&a, 0.3), &a));
    }

    #[test]
    fn the_power_of_a_motion_is_the_motion_kept_up() {
        // A robot that turns while it advances describes an arc: twice the motion is
        // twice the arc, not twice the chord.
        let step = Transform::from_xy_yaw(1.0, 0.0, 0.0);
        assert!(same(&step.power(2.5), &Transform::from_translation(2.5, 0.0, 0.0)));
        assert!(same(&step.power(0.0), &Transform::IDENTITY));
        let quarter = Transform::from_xy_yaw(1.0, 1.0, FRAC_PI_2);
        // A quarter of a circle of radius 1 around (0, 1); two of them, half a circle.
        assert!(same(&quarter.power(2.0), &Transform::from_xy_yaw(0.0, 2.0, PI)), "{:?}", quarter.power(2.0));
        assert!(same(&quarter.power(1.0), &quarter));
        let half = quarter.power(0.5);
        assert!(same(&half.then(&half), &quarter), "{half:?}");
        // The same as doing it step by step.
        let small = Transform::from_xy_yaw(0.01, 0.0, 0.002);
        let mut ten = Transform::IDENTITY;
        for _ in 0..10 {
            ten = ten.then(&small);
        }
        assert!(same(&small.power(10.0), &ten));
        // Turning in place, and a tiny turn.
        assert!(same(&Transform::from_xy_yaw(0.0, 0.0, 0.2).power(3.0), &Transform::from_xy_yaw(0.0, 0.0, 0.6)));
        let tiny = Transform::from_xy_yaw(1e-6, 0.0, 1e-9);
        assert!(same(&tiny.power(2.0), &tiny.then(&tiny)));
    }

    // map -> odom (moves slowly) -> base (moves) -> laser (fixed), and a frame apart.
    fn robot() -> TfTree {
        let mut tree = TfTree::new();
        assert!(tree.set("base", "laser", Time::ZERO, Transform::from_translation(0.2, 0.0, 0.3), true));
        for step in 0..=10i64 {
            let t = 1_000 * MS + step * 10 * MS;
            // One metre per second along x, a tenth of a radian per second.
            let moved = step as f64 * 0.01;
            assert!(tree.set(
                "odom",
                "base",
                Time::from_nanoseconds(t),
                Transform::from_xy_yaw(moved, 0.0, moved * 0.1),
                false
            ));
        }
        assert!(tree.set(
            "map",
            "odom",
            Time::from_nanoseconds(1_000 * MS),
            Transform::from_translation(10.0, 0.0, 0.0),
            false
        ));
        assert!(tree.set(
            "map",
            "odom",
            Time::from_nanoseconds(1_100 * MS),
            Transform::from_translation(10.0, 1.0, 0.0),
            false
        ));
        assert!(tree.set("elsewhere", "island", Time::from_nanoseconds(1_000 * MS), Transform::IDENTITY, false));
        tree
    }

    #[test]
    fn a_tree_answers_between_any_two_frames_of_it() {
        let tree = robot();
        assert_eq!(tree.frames(), ["base", "elsewhere", "island", "laser", "map", "odom"]);
        assert_eq!(
            (tree.parent("laser"), tree.parent("/base"), tree.parent("map")),
            (Some("base"), Some("odom"), None)
        );
        assert!(tree.has_frame("/laser") && !tree.has_frame("camera"));
        // At an instant that was told: exactly what was told.
        let t = 1_050 * MS;
        let base = tree.at("odom", "base", Time::from_nanoseconds(t)).unwrap();
        assert!(same(&base.transform, &Transform::from_xy_yaw(0.05, 0.0, 0.005)) && !base.extrapolated);
        assert_eq!(base.stamp.nanoseconds(), t);
        // Between two that were told: in between. The laser rides on the base, and the
        // map sees all of it through odom, which is half way of its own motion.
        let between = tree.at("odom", "base", Time::from_nanoseconds(1_055 * MS)).unwrap().transform;
        assert!(same(&between, &Transform::from_xy_yaw(0.055, 0.0, 0.0055)), "{between:?}");
        let laser = tree.at("map", "laser", Time::from_nanoseconds(t)).unwrap().transform;
        let expected = Transform::from_translation(10.0, 0.5, 0.0)
            .then(&Transform::from_xy_yaw(0.05, 0.0, 0.005))
            .then(&Transform::from_translation(0.2, 0.0, 0.3));
        assert!(same(&laser, &expected), "{laser:?}");
        // The other way round is the inverse, and a frame to itself is nothing.
        assert!(same(&tree.at("laser", "map", Time::from_nanoseconds(t)).unwrap().transform, &expected.inverse()));
        assert!(same(&tree.at("base", "base", Time::from_nanoseconds(t)).unwrap().transform, &Transform::IDENTITY));
        // Sideways, through the frame they share.
        let sideways = tree.at("laser", "odom", Time::from_nanoseconds(t)).unwrap().transform;
        let to_base = Transform::from_xy_yaw(0.05, 0.0, 0.005).then(&Transform::from_translation(0.2, 0.0, 0.3));
        assert!(same(&sideways, &to_base.inverse()));
        // Frames that never move with respect to each other: the same at any instant.
        let fixed = tree.at("base", "laser", Time::from_nanoseconds(5 * MS)).unwrap();
        assert!(same(&fixed.transform, &Transform::from_translation(0.2, 0.0, 0.3)));
        assert_eq!(tree.latest("base", "laser").unwrap().stamp.nanoseconds(), 0);
        // The latest there is: the latest instant every frame in between knows about.
        let latest = tree.latest("map", "base").unwrap();
        assert_eq!(latest.stamp.nanoseconds(), 1_100 * MS);
        assert!(same(
            &latest.transform,
            &Transform::from_translation(10.0, 1.0, 0.0).then(&Transform::from_xy_yaw(0.1, 0.0, 0.01))
        ));
    }

    #[test]
    fn what_is_not_known_is_said_and_never_guessed_far() {
        let mut tree = robot();
        assert_eq!(tree.at("map", "camera", Time::ZERO), Err(TfError::UnknownFrame("camera".into())));
        assert_eq!(tree.latest("nowhere", "map"), Err(TfError::UnknownFrame("nowhere".into())));
        let apart = tree.at("map", "island", Time::from_nanoseconds(1_000 * MS)).unwrap_err();
        assert_eq!(apart, TfError::NotConnected { target: "map".into(), source: "island".into() });
        assert!(apart.to_string().contains("not connected"));
        // Before what is kept: an error that says of which frame, and what is known.
        let past = tree.at("odom", "base", Time::from_nanoseconds(900 * MS)).unwrap_err();
        assert_eq!(
            past,
            TfError::Extrapolation { frame: "base".into(), asked_ns: 900 * MS, known_ns: (1_000 * MS, 1_100 * MS) }
        );
        assert!(past.to_string().contains("the past"));
        // A little ahead: the frames go on at the speed they had.
        let ahead = tree.at("odom", "base", Time::from_nanoseconds(1_120 * MS)).unwrap();
        assert!(ahead.extrapolated && ahead.stamp.nanoseconds() == 1_120 * MS);
        assert!((ahead.transform.translation[0] - 0.12).abs() < 1e-4, "{:?}", ahead.transform);
        assert!((ahead.transform.yaw() - 0.012).abs() < 1e-6);
        // Through the whole chain too: odom was moving sideways in the map.
        let whole = tree.at("map", "base", Time::from_nanoseconds(1_150 * MS)).unwrap();
        assert!(whole.extrapolated);
        assert!((whole.transform.translation[1] - 1.5).abs() < 0.01, "{:?}", whole.transform);
        // Too far ahead, or with guessing turned off: an error, as in tf2.
        let far = tree.at("odom", "base", Time::from_nanoseconds(1_151 * MS)).unwrap_err();
        assert!(
            matches!(&far, TfError::Extrapolation { frame, .. } if frame == "base")
                && far.to_string().contains("the future")
        );
        tree.set_future_extrapolation(Duration::ZERO);
        assert!(tree.at("odom", "base", Time::from_nanoseconds(1_101 * MS)).is_err());
        assert!(tree.at("odom", "base", Time::from_nanoseconds(1_100 * MS)).is_ok());
        // Further ahead if asked for, and over a longer stretch of the past.
        tree.set_future_extrapolation(Duration::from_millis(500));
        tree.set_extrapolation_window(Duration::from_millis(100));
        tree.set_extrapolation_window(Duration::ZERO);
        let long = tree.at("odom", "base", Time::from_nanoseconds(1_500 * MS)).unwrap();
        assert!((long.transform.translation[0] - 0.5).abs() < 2e-3, "{:?}", long.transform);
        // A frame with one transform only has no speed to go on at.
        let mut lonely = TfTree::new();
        lonely.set("a", "b", Time::from_nanoseconds(1_000 * MS), Transform::IDENTITY, false);
        assert!(lonely.at("a", "b", Time::from_nanoseconds(1_000 * MS)).is_ok());
        assert!(lonely.at("a", "b", Time::from_nanoseconds(1_010 * MS)).is_err());
        // Something seen a while ago, where is it now: through a frame that does not move.
        tree.set_future_extrapolation(Duration::ZERO);
        let then_to_now = tree
            .at_through("base", Time::from_nanoseconds(1_100 * MS), "base", Time::from_nanoseconds(1_000 * MS), "odom")
            .unwrap();
        assert!(same(&then_to_now.transform, &Transform::from_xy_yaw(0.1, 0.0, 0.01).inverse()));
    }

    // A frame told every `every` ns from `from`, moving one metre per second along x.
    // D-122: another localizer takes over map -> odom. Localizer A says the robot stands at
    // 0 until 1 s; localizer B, at 1.04 s, says 2 m. That is a jump, not a speed: going on
    // "at the speed of the last 50 ms" puts it far beyond where either says.
    #[test]
    fn a_new_writer_of_a_frame_is_a_jump_and_not_a_speed() {
        let told = |second: u64| {
            let mut tree = TfTree::new();
            for i in 0..=20 {
                let t = Time::from_nanoseconds(i * 50 * MS);
                assert!(tree.set_from("map", "odom", t, Transform::from_translation(0.0, 0.0, 0.0), false, 1));
            }
            let b = Time::from_nanoseconds(1_040 * MS);
            assert!(tree.set_from("map", "odom", b, Transform::from_translation(2.0, 0.0, 0.0), false, second));
            tree
        };
        let x_at = |tree: &TfTree, ms: i64| {
            let found = tree.at("map", "odom", Time::from_nanoseconds(ms * MS)).unwrap();
            assert!(found.extrapolated);
            found.transform.translation[0]
        };
        // Another writer: held where the new one says, not beyond.
        let other = told(2);
        assert!((x_at(&other, 1_080) - 2.0).abs() < 1e-9, "{}", x_at(&other, 1_080));
        // The same writer: a real move, gone on at its speed, as before.
        let same = told(1);
        assert!(x_at(&same, 1_080) > 3.0, "{}", x_at(&same, 1_080));
        // Once the new writer has the whole stretch to itself, speeds are back.
        let mut other = other;
        for (i, x) in [(1_060, 2.1), (1_080, 2.2), (1_100, 2.3)] {
            assert!(other.set_from(
                "map",
                "odom",
                Time::from_nanoseconds(i * MS),
                Transform::from_translation(x, 0.0, 0.0),
                false,
                2
            ));
        }
        assert!(x_at(&other, 1_120) > 2.35, "{}", x_at(&other, 1_120));
    }

    fn told_every(every: i64, from: i64, count: i64) -> TfTree {
        let mut tree = TfTree::new();
        for i in 0..count {
            let t = from + i * every;
            assert!(tree.set(
                "odom",
                "base",
                Time::from_nanoseconds(t),
                Transform::from_translation(t as f64 / 1e9, 0.0, 0.0),
                false
            ));
        }
        tree
    }

    #[test]
    fn how_far_ahead_follows_how_often_the_frames_are_told() {
        let latest = |tree: &TfTree| tree.latest("odom", "base").unwrap().stamp.nanoseconds();
        let answers = |tree: &TfTree, ahead: i64| {
            let when = latest(tree) + ahead;
            tree.at("odom", "base", Time::from_nanoseconds(when)).map(|found| {
                assert!(found.extrapolated && found.stamp.nanoseconds() == when);
                // Going on at one metre per second.
                assert!((found.transform.translation[0] - when as f64 / 1e9).abs() < 1e-6, "{found:?}");
            })
        };
        // Told at 20 Hz: "now" can be up to 50 ms after the last one, and a little more
        // when the next one is late. Answered up to one and a half intervals: 75 ms.
        let tree = told_every(50 * MS, 1_000 * MS, 20);
        for ahead in [1, 25 * MS, 50 * MS, 50 * MS + 500_000, 74 * MS, 75 * MS] {
            assert!(answers(&tree, ahead).is_ok(), "{ahead} ns ahead");
        }
        let far = answers(&tree, 75 * MS + 1).unwrap_err();
        assert!(far.to_string().contains("the future"), "{far}");

        // Told often: never less than the minimum, 50 ms.
        let fast = told_every(10 * MS, 1_000 * MS, 50);
        assert!(answers(&fast, 50 * MS).is_ok());
        assert!(answers(&fast, 50 * MS + 1).is_err());

        // The usual interval is the mean of the last eight: one late transform stretches
        // it a little, not to the whole gap. Seven of 50 ms and one of 100 ms: 56.25 ms,
        // so 84.375 ms ahead.
        let mut late = told_every(50 * MS, 1_000 * MS, 20);
        let after_gap = 1_000 * MS + 19 * 50 * MS + 100 * MS;
        assert!(late.set(
            "odom",
            "base",
            Time::from_nanoseconds(after_gap),
            Transform::from_translation(after_gap as f64 / 1e9, 0.0, 0.0),
            false
        ));
        assert!(answers(&late, 84 * MS).is_ok());
        assert!(answers(&late, 84_375_000).is_ok());
        assert!(answers(&late, 84_375_001).is_err());

        // Two transforms only: their interval.
        let two = told_every(100 * MS, 1_000 * MS, 2);
        assert!(answers(&two, 150 * MS).is_ok());
        assert!(answers(&two, 150 * MS + 1).is_err());

        // Told in any order, the same: what counts is their instants.
        let mut shuffled = TfTree::new();
        for i in [3i64, 0, 4, 1, 2] {
            let t = 1_000 * MS + i * 50 * MS;
            assert!(shuffled.set(
                "odom",
                "base",
                Time::from_nanoseconds(t),
                Transform::from_translation(t as f64 / 1e9, 0.0, 0.0),
                false
            ));
        }
        assert!(answers(&shuffled, 75 * MS).is_ok());
        assert!(answers(&shuffled, 75 * MS + 1).is_err());

        // Very slowly, once every four seconds: six seconds ahead. What is kept (ten
        // seconds) bounds the interval, and so how far ahead.
        let slow = told_every(4_000 * MS, 1_000 * MS, 3);
        assert!(answers(&slow, 6_000 * MS).is_ok());
        assert!(answers(&slow, 6_000 * MS + 1).is_err());

        // A minimum set higher counts when it is further.
        let mut raised = told_every(50 * MS, 1_000 * MS, 20);
        raised.set_future_extrapolation(Duration::from_millis(200));
        assert!(answers(&raised, 200 * MS).is_ok());
        assert!(answers(&raised, 200 * MS + 1).is_err());
        // And lower, the interval still does.
        raised.set_future_extrapolation(Duration::from_millis(1));
        assert!(answers(&raised, 75 * MS).is_ok());
        assert!(answers(&raised, 75 * MS + 1).is_err());
        // Zero turns it off, whatever the interval: an error, as in tf2.
        raised.set_future_extrapolation(Duration::ZERO);
        assert!(answers(&raised, 1).is_err());
        assert!(raised.at("odom", "base", Time::from_nanoseconds(latest(&raised))).is_ok());

        // Through a chain, the slowest frame sets it: odom in the map is told every
        // 100 ms, base in odom every 10 ms.
        let mut chain = told_every(10 * MS, 1_000 * MS, 31);
        for t in [1_000 * MS, 1_100 * MS, 1_200 * MS, 1_300 * MS] {
            assert!(chain.set("map", "odom", Time::from_nanoseconds(t), Transform::IDENTITY, false));
        }
        let base_latest = chain.latest("map", "base").unwrap().stamp.nanoseconds();
        assert_eq!(base_latest, 1_300 * MS);
        assert!(chain.at("map", "base", Time::from_nanoseconds(base_latest + 150 * MS)).is_ok());
        assert!(chain.at("map", "base", Time::from_nanoseconds(base_latest + 150 * MS + 1)).is_err());
        // Without the slow one, the fast one alone: the minimum.
        assert!(chain.at("odom", "base", Time::from_nanoseconds(base_latest + 50 * MS)).is_ok());
        assert!(chain.at("odom", "base", Time::from_nanoseconds(base_latest + 50 * MS + 1)).is_err());
        // A fixed frame on the way changes nothing.
        assert!(chain.set("base", "laser", Time::ZERO, Transform::IDENTITY, true));
        assert!(chain.at("map", "laser", Time::from_nanoseconds(base_latest + 150 * MS)).is_ok());
        assert!(chain.at("map", "laser", Time::from_nanoseconds(base_latest + 150 * MS + 1)).is_err());
        // When time is reset, what was learnt about the intervals goes with the rest.
        chain.forget_moving();
        assert!(chain.at("odom", "base", Time::from_nanoseconds(5_000 * MS)).is_err());
        for step in 0..=5i64 {
            assert!(chain.set(
                "odom",
                "base",
                Time::from_nanoseconds(5_000 * MS + step * 10 * MS),
                Transform::IDENTITY,
                false
            ));
        }
        assert!(chain.at("odom", "base", Time::from_nanoseconds(5_100 * MS)).is_ok());
        assert!(chain.at("odom", "base", Time::from_nanoseconds(5_100 * MS + 1)).is_err());
    }

    // Frames that hang from each other (two programs that do not agree) end every lookup.
    #[test]
    fn frames_in_a_ring_are_walked_once() {
        let mut tree = TfTree::new();
        let one = Transform::from_translation(1.0, 0.0, 0.0);
        for (parent, child) in [("a", "b"), ("b", "c"), ("c", "a"), ("c", "tool"), ("other", "alone")] {
            assert!(tree.set(parent, child, Time::from_nanoseconds(MS), one, false));
        }
        // They meet at `c`, the parent of both.
        let found = tree.latest("a", "tool").unwrap();
        assert!(same(&found.transform, &Transform::IDENTITY), "{found:?}");
        assert!(same(&tree.latest("a", "a").unwrap().transform, &Transform::IDENTITY));
        assert!(matches!(tree.latest("a", "alone"), Err(TfError::NotConnected { .. })));
    }

    #[test]
    fn what_makes_no_sense_is_not_taken_and_the_past_is_let_go() {
        let mut tree = TfTree::new();
        let good = Transform::IDENTITY;
        assert!(!tree.set("a", "a", Time::ZERO, good, false), "a frame is not its own parent");
        assert!(!tree.set("", "b", Time::ZERO, good, false) && !tree.set("a", "", Time::ZERO, good, true));
        assert!(!tree.set("a", "b", Time::ZERO, Transform { rotation: [0.0; 4], ..good }, false));
        assert!(!tree.set("a", "b", Time::ZERO, Transform { rotation: [f64::NAN, 0.0, 0.0, 1.0], ..good }, false));
        assert!(!tree.set("a", "b", Time::ZERO, Transform { translation: [f64::INFINITY, 0.0, 0.0], ..good }, false));
        assert!(tree.frames().is_empty());
        // A rotation that is not of length one is made so.
        assert!(tree.set("a", "b", Time::ZERO, Transform { rotation: [0.0, 0.0, 0.0, 2.0], ..good }, true));
        assert!(same(&tree.latest("a", "b").unwrap().transform, &good));
        // Out of order, and twice for one instant: sorted, and the last word counts.
        tree.set_cache(Duration::from_secs(1));
        for (t, x) in [(3_000, 3.0), (2_200, 1.0), (2_600, 2.0), (2_600, 2.5)] {
            assert!(tree.set(
                "a",
                "c",
                Time::from_nanoseconds(t * MS),
                Transform::from_translation(x, 0.0, 0.0),
                false
            ));
        }
        let x = |tree: &TfTree, t: i64| {
            tree.at("a", "c", Time::from_nanoseconds(t * MS)).map(|s| s.transform.translation[0])
        };
        assert_eq!((x(&tree, 2_600), x(&tree, 2_400), x(&tree, 2_200)), (Ok(2.5), Ok(1.75), Ok(1.0)));
        // Older than what is kept: not taken. And what was kept that long is let go
        // when something newer arrives.
        assert!(!tree.set("a", "c", Time::from_nanoseconds(1_900 * MS), good, false));
        assert!(tree.set(
            "a",
            "c",
            Time::from_nanoseconds(3_500 * MS),
            Transform::from_translation(3.5, 0.0, 0.0),
            false
        ));
        assert!(x(&tree, 2_200).is_err(), "more than a second before the newest");
        assert_eq!(x(&tree, 2_600), Ok(2.5));
        // What moved is not fixed any more, and the other way round.
        assert!(tree.set(
            "a",
            "b",
            Time::from_nanoseconds(5_000 * MS),
            Transform::from_translation(1.0, 0.0, 0.0),
            false
        ));
        assert!(tree.at("a", "b", Time::from_nanoseconds(4_000 * MS)).is_err());
        assert!(tree.set("a", "b", Time::ZERO, good, true));
        assert!(tree.at("a", "b", Time::from_nanoseconds(4_000 * MS)).is_ok());
        // Frames that go in circles do not hang a lookup.
        tree.set("x", "y", Time::ZERO, good, true);
        tree.set("y", "x", Time::ZERO, good, true);
        assert!(tree.latest("x", "y").is_ok());
    }

    #[test]
    fn messages_survive_the_trip() {
        let sent = vec![
            FrameTransform {
                parent: "map".into(),
                child: "odom".into(),
                stamp: Time::from_nanoseconds(1_765_112_345_123_456_789),
                transform: Transform::from_xy_yaw(1.0, -2.0, 0.5),
            },
            FrameTransform {
                parent: "odom".into(),
                child: "base_link".into(),
                stamp: Time::ZERO,
                transform: Transform::IDENTITY,
            },
        ];
        let mut bytes = Vec::new();
        encode_tf_message(&sent, &mut bytes).unwrap();
        let mut got = Vec::new();
        decode_tf_message(&bytes, |parent, child, stamp_ns, transform| {
            got.push(FrameTransform {
                parent: parent.into(),
                child: child.into(),
                stamp: Time::from_nanoseconds(stamp_ns),
                transform,
            });
        })
        .unwrap();
        assert_eq!(got, sent);
        assert!(decode_tf_message(&bytes[..bytes.len() - 3], |_, _, _, _| {}).is_err());
        assert!(decode_tf_message(&[0, 1, 0, 0, 255, 255, 255, 255], |_, _, _, _| {}).is_err());
        let mut empty = Vec::new();
        encode_tf_message(&[], &mut empty).unwrap();
        decode_tf_message(&empty, |_, _, _, _| panic!("no transforms")).unwrap();
    }

    #[test]
    fn roll_pitch_and_yaw_go_both_ways_and_agree_with_a_turn_about_z() {
        use std::f64::consts::{FRAC_PI_2, PI};
        let close = |a: f64, b: f64| (a - b).abs() < 1e-9;
        let angles = [-3.0, -FRAC_PI_2 + 0.01, -1.0, -0.1, 0.0, 0.1, 1.0, FRAC_PI_2 - 0.01, 3.0];
        for roll in angles {
            for pitch in angles.iter().map(|p| p.clamp(-FRAC_PI_2 + 0.01, FRAC_PI_2 - 0.01)) {
                for yaw in angles {
                    let t = Transform::from_xyz_rpy([1.0, -2.0, 3.0], roll, pitch, yaw);
                    let q = t.rotation;
                    assert!(close(q.iter().map(|v| v * v).sum::<f64>(), 1.0), "a unit quaternion");
                    let [r, p, y] = t.rpy();
                    assert!(close(r, roll) && close(p, pitch) && close(y, yaw), "{roll} {pitch} {yaw}: {r} {p} {y}");
                    assert_eq!(t.translation, [1.0, -2.0, 3.0]);
                }
            }
        }
        // A turn about z is a yaw, as from_xy_yaw says.
        let turned = Transform::from_xyz_rpy([0.5, 0.25, 0.0], 0.0, 0.0, 1.2);
        let same = Transform::from_xy_yaw(0.5, 0.25, 1.2);
        assert!(turned.rotation.iter().zip(same.rotation).all(|(a, b)| close(*a, b)));
        assert!(close(turned.yaw(), 1.2));
        // In order: roll about x first, then pitch about y, then yaw about z (fixed axes).
        let t = Transform::from_xyz_rpy([0.0; 3], FRAC_PI_2, 0.0, FRAC_PI_2);
        let p = t.apply([0.0, 1.0, 0.0]);
        assert!(close(p[0], 0.0) && close(p[1], 0.0) && close(p[2], 1.0), "{p:?}");
        // Pitched straight up or down: the roll goes into the yaw.
        for yaw in [-2.0, 0.0, 0.7] {
            for pitch in [FRAC_PI_2, -FRAC_PI_2] {
                let [r, p, y] = Transform::from_xyz_rpy([0.0; 3], 0.0, pitch, yaw).rpy();
                assert!(close(r, 0.0) && close(p, pitch) && close(y, yaw), "{pitch} {yaw}: {r} {p} {y}");
            }
        }
        // Not unit: read as the rotation it is.
        let big =
            Transform { translation: [0.0; 3], rotation: [0.0, 0.0, 2.0 * (PI / 4.0).sin(), 2.0 * (PI / 4.0).cos()] };
        assert!(close(big.rpy()[2], FRAC_PI_2));
        assert_eq!(Transform::IDENTITY.rpy(), [0.0, 0.0, 0.0]);
    }

    #[test]
    fn what_is_known_of_each_frame_is_its_parent_whether_it_moves_and_how_often() {
        let mut tree = TfTree::new();
        assert_eq!(tree.frame_info("map"), None);
        tree.set("map", "odom", Time::from_nanoseconds(0), Transform::IDENTITY, true);
        for i in 0..20 {
            tree.set(
                "odom",
                "base_link",
                Time::from_nanoseconds(1_000_000_000 + i * 50_000_000),
                Transform::IDENTITY,
                false,
            );
        }
        tree.set("base_link", "laser", Time::from_nanoseconds(2_000_000_000), Transform::IDENTITY, false);
        let map = tree.frame_info("map").unwrap();
        assert_eq!((map.parent, map.fixed, map.hz, map.newest), (None, false, None, None));
        let odom = tree.frame_info("/odom").unwrap();
        assert_eq!(
            (odom.name.as_str(), odom.parent.as_deref(), odom.fixed, odom.hz),
            ("odom", Some("map"), true, None)
        );
        assert_eq!(odom.newest, None);
        let base = tree.frame_info("base_link").unwrap();
        assert_eq!((base.parent.as_deref(), base.fixed), (Some("odom"), false));
        assert!((base.hz.unwrap() - 20.0).abs() < 1e-9, "{:?}", base.hz);
        assert_eq!(base.newest, Some(Time::from_nanoseconds(1_950_000_000)));
        // Told once: no rate yet.
        let laser = tree.frame_info("laser").unwrap();
        assert_eq!((laser.hz, laser.newest), (None, Some(Time::from_nanoseconds(2_000_000_000))));
        // A moving frame that becomes fixed says so.
        tree.set("odom", "base_link", Time::from_nanoseconds(0), Transform::IDENTITY, true);
        let base = tree.frame_info("base_link").unwrap();
        assert_eq!((base.fixed, base.hz, base.newest), (true, None, None));
    }

    // A view sees what was known when it was taken, whatever comes after (8.25, case 16).
    fn x_seen(view: TfView<'_>, at_ms: i64) -> Result<f64, TfError> {
        view.at("a", "b", Time::from_nanoseconds(at_ms * MS)).map(|s| s.transform.translation[0])
    }

    fn told_at(tree: &mut TfTree, ms: i64, x: f64) -> bool {
        tree.set("a", "b", Time::from_nanoseconds(ms * MS), Transform::from_translation(x, 0.0, 0.0), false)
    }

    #[test]
    fn a_view_holds_still_while_more_is_taken_in() {
        let mut tree = TfTree::new();
        tree.set_cache(Duration::from_secs(1));
        for (ms, x) in [(1_000, 1.0), (1_100, 2.0)] {
            assert!(told_at(&mut tree, ms, x));
        }
        let view = tree.pin();
        tree.set_oldest_view(Some(view));
        fn at_view(tree: &TfTree, bound: u64) -> TfView<'_> {
            TfView { tree, bound }
        }
        // Newer, the same instant said again, and what is now older than the cache.
        assert!(told_at(&mut tree, 1_200, 3.0));
        assert!(told_at(&mut tree, 1_100, 9.0));
        assert!(told_at(&mut tree, 2_050, 4.0));
        assert_eq!(at_view(&tree, view).latest("a", "b").unwrap().stamp.nanoseconds(), 1_100 * MS);
        assert_eq!((x_seen(at_view(&tree, view), 1_100), x_seen(at_view(&tree, view), 1_000)), (Ok(2.0), Ok(1.0)));
        assert_eq!(x_seen(at_view(&tree, view), 1_050), Ok(1.5));
        // Now: the last word for 1.1 s, and 1 s let go (more than a second before 2.05 s).
        assert_eq!(x_seen(tree.view(), 1_100), Ok(9.0));
        assert!(x_seen(tree.view(), 1_000).is_err());
        assert_eq!(tree.latest("a", "b").unwrap().stamp.nanoseconds(), 2_050 * MS);
        // A frame named after the view is not in it; a frame that changed parents keeps its old one.
        assert!(tree.set("b", "c", Time::from_nanoseconds(1_150 * MS), Transform::IDENTITY, false));
        assert!(tree.set("x", "b", Time::from_nanoseconds(2_060 * MS), Transform::IDENTITY, false));
        assert_eq!(at_view(&tree, view).latest("a", "c"), Err(TfError::UnknownFrame("c".into())));
        assert!(!at_view(&tree, view).has_frame("c") && tree.has_frame("c"));
        assert_eq!((at_view(&tree, view).parent("b"), tree.parent("b")), (Some("a"), Some("x")));
        // Kept for the view, let go when it ends.
        assert!(tree.retired > 0);
        tree.set_oldest_view(None);
        assert_eq!(tree.retired, 0);
        assert_eq!(tree.frames[tree.ids["b"]].samples.len(), 4, "1.1 (the last word), 1.2, 2.05, 2.06 s");
    }

    #[test]
    fn a_view_keeps_fixed_frames_and_what_a_reset_of_time_forgets() {
        let mut tree = TfTree::new();
        assert!(tree.set("a", "b", Time::ZERO, Transform::from_translation(1.0, 0.0, 0.0), true));
        assert!(told_at(&mut tree, 1_000, 5.0) && told_at(&mut tree, 1_010, 6.0));
        assert!(tree.set("a", "f", Time::ZERO, Transform::from_translation(7.0, 0.0, 0.0), true));
        let view = tree.pin();
        tree.set_oldest_view(Some(view));
        fn at_view(tree: &TfTree, bound: u64) -> TfView<'_> {
            TfView { tree, bound }
        }
        // b becomes fixed, f starts to move, and time is reset.
        assert!(tree.set("a", "b", Time::ZERO, Transform::from_translation(2.0, 0.0, 0.0), true));
        assert!(tree.set("a", "f", Time::from_nanoseconds(3_000 * MS), Transform::IDENTITY, false));
        assert_eq!(x_seen(at_view(&tree, view), 1_005), Ok(5.5));
        assert_eq!(x_seen(tree.view(), 1_005), Ok(2.0));
        let f =
            |view: TfView<'_>| view.at("a", "f", Time::from_nanoseconds(9 * MS)).map(|s| s.transform.translation[0]);
        assert_eq!(f(at_view(&tree, view)), Ok(7.0));
        assert!(f(tree.view()).is_err(), "it moves now, and 9 ms is before what is known");
        tree.forget_moving();
        assert!(tree.view().at("a", "f", Time::from_nanoseconds(3_000 * MS)).is_err());
        assert_eq!(x_seen(at_view(&tree, view), 1_010), Ok(6.0));
        // A second view, taken later, sees the reset; the first one still not.
        let later = tree.pin();
        tree.set_oldest_view(Some(view));
        assert!(TfView { tree: &tree, bound: later }.at("a", "f", Time::from_nanoseconds(3_000 * MS)).is_err());
        assert_eq!(x_seen(at_view(&tree, view), 1_000), Ok(5.0));
        // When the first one ends, only what the second one sees is kept.
        tree.set_oldest_view(Some(later));
        assert_eq!(x_seen(TfView { tree: &tree, bound: later }, 9), Ok(2.0));
        assert!(tree.frames[tree.ids["b"]].samples.is_empty() && tree.frames[tree.ids["b"]].fixed.len() == 1);
        tree.set_oldest_view(None);
        assert_eq!(tree.retired, 0);
    }

    // With views always open (two activities that overlap), what is kept stays bounded.
    #[test]
    fn views_that_always_overlap_keep_a_bounded_past() {
        let mut tree = TfTree::new();
        tree.set_cache(Duration::from_millis(100));
        let mut open = vec![tree.pin()];
        for step in 0..2_000i64 {
            assert!(told_at(&mut tree, 1_000 + step, step as f64));
            if step % 7 == 0 {
                // One view ends, another begins: there is always one.
                open.push(tree.pin());
                open.remove(0);
                tree.set_oldest_view(open.iter().min().copied());
            }
        }
        let kept = tree.frames[tree.ids["b"]].samples.len();
        assert!(kept <= 101 + 8, "{kept}");
        // The view still sees what it saw.
        let last = *open.last().unwrap();
        assert!(TfView { tree: &tree, bound: last }.latest("a", "b").is_ok());
    }

    #[test]
    fn an_instant_of_zero_asks_for_the_latest_as_in_tf2() {
        let tree = robot();
        let latest = tree.latest("map", "laser").unwrap();
        assert_eq!(tree.at("map", "laser", Time::ZERO).unwrap(), latest);
        assert_eq!(latest.stamp.nanoseconds(), 1_100 * MS);
        let through = tree.at_through("base", Time::ZERO, "base", Time::from_nanoseconds(1_000 * MS), "odom").unwrap();
        assert_eq!(through.stamp.nanoseconds(), 1_100 * MS);
    }

    #[test]
    fn values_move_to_another_frame_as_tf2_moves_them() {
        let t = Transform::from_xyz_rpy([1.0, 2.0, 3.0], 0.3, -0.2, 1.1);
        let p = [0.5, -1.0, 2.0];
        assert!(same(&Transform::from_translation(t.apply(p)[0], t.apply(p)[1], t.apply(p)[2]), &{
            let q = t * Point(p);
            Transform::from_translation(q.0[0], q.0[1], q.0[2])
        }));
        // A vector is turned, not moved; a wrench is two vectors.
        let v = t * Vector3(p);
        let turned = sub(t.apply(p), t.translation);
        assert!(v.0.iter().zip(turned).all(|(a, b)| near(*a, b)));
        let w = t * Wrench { force: p, torque: [0.0, 0.0, 1.0] };
        assert!(w.force.iter().zip(v.0).all(|(a, b)| near(*a, b)));
        // A pose is the transform after it; a quaternion, the rotation after it.
        let pose = Pose { position: p, orientation: Transform::from_xy_yaw(0.0, 0.0, 0.4).rotation };
        let moved = t * pose;
        let after = t * Transform { translation: pose.position, rotation: pose.orientation };
        assert!(same(&after, &Transform { translation: moved.position, rotation: moved.orientation }));
        let q = t * Quaternion(pose.orientation);
        assert!(q.0.iter().zip(after.rotation).all(|(a, b)| near(*a, b)));
        // A rotation that is not unit turns as the unit one; none turns nothing.
        let big = Transform { rotation: t.rotation.map(|v| v * 3.0), ..t };
        assert!(big.rotate(p).iter().zip(t.rotate(p)).all(|(a, b)| near(*a, b)));
        assert_eq!(Transform { rotation: [0.0; 4], ..t }.rotate(p), p);
        // A covariance turned by a turn about z: the variances of x and y swap at 90 degrees.
        let mut cov = [0.0; 36];
        (cov[0], cov[7], cov[14], cov[35]) = (4.0, 1.0, 2.0, 3.0);
        let quarter = Transform::from_xy_yaw(5.0, 5.0, FRAC_PI_2);
        let c = quarter.rotate_covariance(&cov);
        assert!(near(c[0], 1.0) && near(c[7], 4.0) && near(c[14], 2.0) && near(c[35], 3.0), "{c:?}");
        let pc = quarter * PoseWithCovariance { pose, covariance: cov };
        assert_eq!(pc.covariance, c);
    }

    // A frame that drives and turns: the velocity of its origin and of a point on it, in the
    // frame that observes it and in another one, as tf2 documents it.
    #[test]
    fn velocities_are_of_the_point_asked_in_the_frame_asked() {
        let mut tree = TfTree::new();
        // One metre per second along x of odom, turning 0.5 rad/s, already at 90 degrees.
        for step in 0..=20i64 {
            let s = step as f64 * 0.01;
            let t = Time::from_nanoseconds(1_000 * MS + step * 10 * MS);
            assert!(tree.set("odom", "base", t, Transform::from_xy_yaw(s, 0.0, FRAC_PI_2 + 0.5 * s), false));
        }
        assert!(tree.set("map", "odom", Time::ZERO, Transform::from_xy_yaw(3.0, 0.0, FRAC_PI_2), true));
        let at = Time::from_nanoseconds(1_100 * MS);
        let window = Duration::from_millis(40);
        let v = tree.view().lookup_velocity("base", "odom", at, window).unwrap();
        let close = |a: [f64; 3], b: [f64; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6);
        assert!(close(v.linear, [1.0, 0.0, 0.0]) && close(v.angular, [0.0, 0.0, 0.5]), "{v:?}");
        assert_eq!(v.stamp, at);
        // A point one metre ahead of base (along its x, which points along y of odom at
        // 1.1 s, nearly): it also goes round, at 0.5 m/s, towards -x of odom.
        let ahead =
            tree.view().lookup_velocity_full("base", "odom", "odom", [1.0, 0.0, 0.0], "base", at, window).unwrap();
        let heading = FRAC_PI_2 + 0.05;
        let expected = [1.0 - 0.5 * heading.sin(), 0.5 * heading.cos(), 0.0];
        assert!(close(ahead.linear, expected), "{ahead:?} {expected:?}");
        // In map, turned 90 degrees.
        let in_map = tree.view().lookup_velocity_full("base", "odom", "map", [0.0; 3], "base", at, window).unwrap();
        assert!(close(in_map.linear, [0.0, 1.0, 0.0]) && close(in_map.angular, [0.0, 0.0, 0.5]), "{in_map:?}");
        // At the edge, the window ends at the latest transform; zero is the latest.
        let edge = tree.view().lookup_velocity("base", "odom", Time::ZERO, window).unwrap();
        assert_eq!(edge.stamp.nanoseconds(), 1_200 * MS - 20 * MS);
        assert!(close(edge.linear, [1.0, 0.0, 0.0]));
        // Errors: no interval, unknown frames, outside what is known; fixed frames: still.
        assert_eq!(
            tree.view().lookup_velocity("base", "odom", at, Duration::ZERO),
            Err(TfError::Interval { asked_ns: 0 })
        );
        assert!(TfError::Interval { asked_ns: 0 }.to_string().contains("too small"));
        assert!(tree.view().lookup_velocity("base", "nowhere", at, window).is_err());
        assert!(tree.view().lookup_velocity("base", "odom", Time::from_nanoseconds(500 * MS), window).is_err());
        let still = tree.view().lookup_velocity("odom", "map", at, window).unwrap();
        assert_eq!((still.linear, still.angular, still.stamp), ([0.0; 3], [0.0; 3], at));
        assert!(tree.view().lookup_velocity_full("odom", "map", "nowhere", [0.0; 3], "odom", at, window).is_err());
    }
}

// The stamped messages of geometry_msgs tf moves, read and written as CDR: one rule for any
// type generated for them.
mod stamped {
    use super::{Pose, PoseWithCovariance, TfError, TfView, Time, Transform, Transformable, Wrench};
    use crate::error::MessageError;
    use crate::msg::cdr::{Reader, Writer};

    // What follows the header of each.
    #[derive(Clone, Copy)]
    enum Body {
        Point,
        Vector3,
        Quaternion,
        Pose,
        Transform,
        Wrench,
        PoseWithCovariance,
    }

    fn body_of(ty: &str) -> Option<Body> {
        Some(match ty {
            "geometry_msgs/msg/PointStamped" => Body::Point,
            "geometry_msgs/msg/Vector3Stamped" => Body::Vector3,
            "geometry_msgs/msg/QuaternionStamped" => Body::Quaternion,
            "geometry_msgs/msg/PoseStamped" => Body::Pose,
            "geometry_msgs/msg/TransformStamped" => Body::Transform,
            "geometry_msgs/msg/WrenchStamped" => Body::Wrench,
            "geometry_msgs/msg/PoseWithCovarianceStamped" => Body::PoseWithCovariance,
            _ => return None,
        })
    }

    fn f64s<const N: usize>(r: &mut Reader<'_>) -> Result<[f64; N], MessageError> {
        let mut out = [0.0; N];
        for v in &mut out {
            *v = r.f64()?;
        }
        Ok(out)
    }

    fn put(w: &mut Writer<'_, Vec<u8>>, values: &[f64]) {
        for v in values {
            w.f64(*v);
        }
    }

    /// `bytes`, a message of type `ty`, in frame `target`.
    pub(super) fn transform(view: &TfView<'_>, ty: &str, bytes: &[u8], target: &str) -> Result<Vec<u8>, TfError> {
        let Some(body) = body_of(ty) else {
            return Err(TfError::Message(format!(
                "tf moves a stamped message of geometry_msgs (PointStamped, Vector3Stamped, QuaternionStamped, \
                 PoseStamped, TransformStamped, WrenchStamped, PoseWithCovarianceStamped), not {ty}"
            )));
        };
        let wrong = |e: MessageError| TfError::Message(format!("{ty}: {}", e.0));
        let mut r = Reader::new(bytes).map_err(wrong)?;
        let (sec, nanosec) = (r.i32().map_err(wrong)?, r.u32().map_err(wrong)?);
        let frame = r.string().map_err(wrong)?;
        let child = match body {
            Body::Transform => Some(r.string().map_err(wrong)?),
            _ => None,
        };
        let stamp = Time::from_nanoseconds(i64::from(sec) * 1_000_000_000 + i64::from(nanosec));
        let used = view.at(target, &frame, stamp)?;
        let t = &used.transform;
        let mut out = Vec::with_capacity(bytes.len() + target.len());
        let mut w = Writer::new(&mut out);
        let ns = used.stamp.nanoseconds();
        let (s, n) = (ns.div_euclid(1_000_000_000), ns.rem_euclid(1_000_000_000));
        w.i32(i32::try_from(s).map_err(|_| TfError::Message(format!("{ty}: a stamp out of range")))?);
        w.u32(n as u32);
        w.string(target).map_err(wrong)?;
        if let Some(child) = &child {
            w.string(child).map_err(wrong)?;
        }
        match body {
            Body::Point => put(&mut w, &t.apply(f64s::<3>(&mut r).map_err(wrong)?)),
            Body::Vector3 => put(&mut w, &t.rotate(f64s::<3>(&mut r).map_err(wrong)?)),
            Body::Quaternion => put(&mut w, &t.rotate_quaternion(f64s::<4>(&mut r).map_err(wrong)?)),
            Body::Pose => {
                let pose = Pose { position: f64s(&mut r).map_err(wrong)?, orientation: f64s(&mut r).map_err(wrong)? };
                let moved = pose.transformed_by(t);
                put(&mut w, &moved.position);
                put(&mut w, &moved.orientation);
            }
            Body::Transform => {
                let given =
                    Transform { translation: f64s(&mut r).map_err(wrong)?, rotation: f64s(&mut r).map_err(wrong)? };
                let moved = given.transformed_by(t);
                put(&mut w, &moved.translation);
                put(&mut w, &moved.rotation);
            }
            Body::Wrench => {
                let given = Wrench { force: f64s(&mut r).map_err(wrong)?, torque: f64s(&mut r).map_err(wrong)? };
                let moved = given.transformed_by(t);
                put(&mut w, &moved.force);
                put(&mut w, &moved.torque);
            }
            Body::PoseWithCovariance => {
                let pose = Pose { position: f64s(&mut r).map_err(wrong)?, orientation: f64s(&mut r).map_err(wrong)? };
                let given = PoseWithCovariance { pose, covariance: f64s(&mut r).map_err(wrong)? };
                let moved = given.transformed_by(t);
                put(&mut w, &moved.pose.position);
                put(&mut w, &moved.pose.orientation);
                put(&mut w, &moved.covariance);
            }
        }
        if r.remaining() != 0 {
            return Err(TfError::Message(format!("{ty}: {} bytes more than the message holds", r.remaining())));
        }
        Ok(out)
    }
}

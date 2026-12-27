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

//! Instants and spans of time (D-92): what `now_ns()` was, with its units and its clock.
//!
//! A [`Time`] is an instant of the clock of the domain (the system's, a simulator's or a
//! recording's), in nanoseconds since the Unix epoch; a [`Duration`] is a span between two
//! of them, with a sign. Their arithmetic saturates instead of overflowing, and they convert
//! to and from `builtin_interfaces/Time` and `Duration` as ROS 2 writes them: whole seconds,
//! and the nanoseconds within the second, never negative. Every language uses these rules
//! through the C interface (`crom_ns_*`): none has its own.

use std::fmt;
use std::ops::{Add, AddAssign, Neg, Sub, SubAssign};

const NS_PER_S: i64 = 1_000_000_000;

/// Seconds and the nanoseconds within the second, as `builtin_interfaces` has them: the
/// nanoseconds are never negative (-1.5 s is -2 s and 500 000 000 ns). Beyond what 32 bits
/// of seconds hold, it is the nearest that fits.
pub fn ns_to_msg(ns: i64) -> (i32, u32) {
    let sec = ns.div_euclid(NS_PER_S);
    match i32::try_from(sec) {
        // `rem_euclid` of a positive divisor is in 0..1e9: it fits.
        Ok(sec) => (sec, ns.rem_euclid(NS_PER_S) as u32),
        Err(_) if sec < 0 => (i32::MIN, 0),
        Err(_) => (i32::MAX, 999_999_999),
    }
}

/// The nanoseconds of `sec` and `nanosec` as `builtin_interfaces` has them; nanoseconds of a
/// second or more count as whole seconds. Never overflows: 32 bits of seconds always fit.
pub fn ns_from_msg(sec: i32, nanosec: u32) -> i64 {
    i64::from(sec) * NS_PER_S + i64::from(nanosec)
}

/// Seconds as nanoseconds, rounded to the nearest; saturated beyond what 64 bits hold.
/// `None` for what is not a number of seconds (NaN).
pub fn ns_from_secs(seconds: f64) -> Option<i64> {
    if seconds.is_nan() {
        return None;
    }
    let ns = (seconds * 1e9).round();
    // The float closest to i64::MAX is 2^63, one past it: compared as floats.
    Some(if ns >= i64::MAX as f64 {
        i64::MAX
    } else if ns <= i64::MIN as f64 {
        i64::MIN
    } else {
        ns as i64
    })
}

/// How long something lasts, given in seconds where it crosses an API (`valid_for`,
/// `max_age`, periods, deadlines): the one conversion of every language (D-166). Rounded to
/// the nearest nanosecond. Zero is zero; the longest is what 64 bits of nanoseconds hold; a
/// negative value, NaN, infinity, more than that, or a positive value that would round to zero (under half a nanosecond)
/// is an error naming `what`.
pub fn lasting(seconds: f64, what: &str) -> Result<std::time::Duration, crate::Error> {
    let bad = |why: &str| Err(crate::Error::Argument(format!("{what}: {seconds} s {why}")));
    if !seconds.is_finite() {
        return bad("is not a duration (not a number, or infinite)");
    }
    if seconds < 0.0 {
        return bad("is negative");
    }
    // The longest is what 64 bits of nanoseconds hold (2^63 is the float nearest to it).
    if seconds * 1e9 > 9_223_372_036_854_775_808.0 {
        return bad("is too long (more than 64 bits of nanoseconds)");
    }
    match ns_from_secs(seconds) {
        Some(0) if seconds > 0.0 => bad("is shorter than a nanosecond: it would be none"),
        Some(ns) => Ok(std::time::Duration::from_nanos(ns.unsigned_abs())),
        None => bad("is not a number"),
    }
}

/// `ns` times `factor`, rounded to the nearest; saturated. `None` for a NaN factor.
pub fn ns_scale(ns: i64, factor: f64) -> Option<i64> {
    if factor.is_nan() {
        return None;
    }
    // Exact for whole factors (no detour through floats).
    if factor.fract() == 0.0 && factor.abs() < 9.0e18 {
        return Some(ns.saturating_mul(factor as i64));
    }
    ns_from_secs(ns as f64 * factor / 1e9)
}

/// An instant of the clock of the domain: nanoseconds since the Unix epoch. What a cycle
/// says with [`crate::Ctx::now`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Time(i64);

/// A span of time, with a sign: what is between two [`Time`]s.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Duration(i64);

impl Time {
    /// The epoch of the clock: zero.
    pub const ZERO: Time = Time(0);
    /// The latest instant.
    pub const MAX: Time = Time(i64::MAX);

    /// From nanoseconds since the Unix epoch.
    pub const fn from_nanoseconds(ns: i64) -> Self {
        Time(ns)
    }

    /// Nanoseconds since the Unix epoch.
    pub const fn nanoseconds(self) -> i64 {
        self.0
    }

    /// Seconds since the Unix epoch.
    pub fn seconds(self) -> f64 {
        self.0 as f64 / 1e9
    }

    /// As `builtin_interfaces/Time` has it: seconds and the nanoseconds within the second.
    pub fn to_msg(self) -> (i32, u32) {
        ns_to_msg(self.0)
    }

    /// From what `builtin_interfaces/Time` says.
    pub fn from_msg(sec: i32, nanosec: u32) -> Self {
        Time(ns_from_msg(sec, nanosec))
    }

    /// How long from `earlier` to this one: negative if `earlier` is later.
    pub fn since(self, earlier: Time) -> Duration {
        Duration(self.0.saturating_sub(earlier.0))
    }
}

impl Duration {
    /// No time.
    pub const ZERO: Duration = Duration(0);
    /// The longest span.
    pub const MAX: Duration = Duration(i64::MAX);
    /// The longest span backwards.
    pub const MIN: Duration = Duration(i64::MIN);

    /// From nanoseconds.
    pub const fn from_nanoseconds(ns: i64) -> Self {
        Duration(ns)
    }

    /// From milliseconds; saturated.
    pub const fn from_millis(ms: i64) -> Self {
        Duration(ms.saturating_mul(1_000_000))
    }

    /// From seconds, rounded to the nanosecond; saturated. `None` for NaN.
    pub fn from_seconds(seconds: f64) -> Option<Self> {
        ns_from_secs(seconds).map(Duration)
    }

    /// Nanoseconds.
    pub const fn nanoseconds(self) -> i64 {
        self.0
    }

    /// Seconds.
    pub fn seconds(self) -> f64 {
        self.0 as f64 / 1e9
    }

    /// Returns signed milliseconds, including the fractional part.
    pub fn milliseconds(self) -> f64 {
        self.0 as f64 / 1e6
    }

    /// Whether it goes backwards.
    pub const fn is_negative(self) -> bool {
        self.0 < 0
    }

    /// Its length, whatever its sign; saturated.
    pub const fn abs(self) -> Self {
        Duration(self.0.saturating_abs())
    }

    /// Times `factor`, rounded to the nanosecond; saturated. `None` for NaN.
    pub fn scaled(self, factor: f64) -> Option<Self> {
        ns_scale(self.0, factor).map(Duration)
    }

    /// As `builtin_interfaces/Duration` has it: seconds and the nanoseconds within the second.
    pub fn to_msg(self) -> (i32, u32) {
        ns_to_msg(self.0)
    }

    /// From what `builtin_interfaces/Duration` says.
    pub fn from_msg(sec: i32, nanosec: u32) -> Self {
        Duration(ns_from_msg(sec, nanosec))
    }

    /// As a span of the standard library, which has no sign: `None` if it goes backwards.
    pub fn to_std(self) -> Option<std::time::Duration> {
        u64::try_from(self.0).ok().map(std::time::Duration::from_nanos)
    }
}

impl From<std::time::Duration> for Duration {
    /// Saturated beyond what 64 bits of nanoseconds hold (292 years).
    fn from(d: std::time::Duration) -> Self {
        Duration(crom_shm::signed_ns_of(d))
    }
}

impl Add<Duration> for Time {
    type Output = Time;
    fn add(self, d: Duration) -> Time {
        Time(self.0.saturating_add(d.0))
    }
}

impl Sub<Duration> for Time {
    type Output = Time;
    fn sub(self, d: Duration) -> Time {
        Time(self.0.saturating_sub(d.0))
    }
}

impl Sub<Time> for Time {
    type Output = Duration;
    fn sub(self, earlier: Time) -> Duration {
        self.since(earlier)
    }
}

impl AddAssign<Duration> for Time {
    fn add_assign(&mut self, d: Duration) {
        *self = *self + d;
    }
}

impl SubAssign<Duration> for Time {
    fn sub_assign(&mut self, d: Duration) {
        *self = *self - d;
    }
}

impl Add for Duration {
    type Output = Duration;
    fn add(self, other: Duration) -> Duration {
        Duration(self.0.saturating_add(other.0))
    }
}

impl Sub for Duration {
    type Output = Duration;
    fn sub(self, other: Duration) -> Duration {
        Duration(self.0.saturating_sub(other.0))
    }
}

impl Neg for Duration {
    type Output = Duration;
    fn neg(self) -> Duration {
        Duration(self.0.saturating_neg())
    }
}

impl AddAssign for Duration {
    fn add_assign(&mut self, other: Duration) {
        *self = *self + other;
    }
}

impl SubAssign for Duration {
    fn sub_assign(&mut self, other: Duration) {
        *self = *self - other;
    }
}

impl fmt::Display for Time {
    /// Seconds since the epoch, to the nanosecond: `1700000000.000000001`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let magnitude = self.0.unsigned_abs();
        let sign = if self.0 < 0 { "-" } else { "" };
        write!(f, "{sign}{}.{:09}", magnitude / 1_000_000_000, magnitude % 1_000_000_000)
    }
}

impl fmt::Display for Duration {
    /// Seconds, to the nanosecond: `-1.500000000s`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let magnitude = self.0.unsigned_abs();
        let sign = if self.0 < 0 { "-" } else { "" };
        write!(f, "{sign}{}.{:09}s", magnitude / 1_000_000_000, magnitude % 1_000_000_000)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messages_have_seconds_and_nanoseconds_never_negative() {
        assert_eq!(ns_to_msg(0), (0, 0));
        assert_eq!(ns_to_msg(1_500_000_000), (1, 500_000_000));
        assert_eq!(ns_to_msg(-1_500_000_000), (-2, 500_000_000));
        assert_eq!(ns_to_msg(-1), (-1, 999_999_999));
        // Beyond 32 bits of seconds: the nearest that fits, nanoseconds included.
        assert_eq!(ns_to_msg(i64::MAX), (i32::MAX, 999_999_999));
        assert_eq!(ns_to_msg(i64::MIN), (i32::MIN, 0));
        assert_eq!(ns_to_msg(i64::from(i32::MAX) * NS_PER_S + 999_999_999), (i32::MAX, 999_999_999));
        assert_eq!(ns_to_msg((i64::from(i32::MAX) + 1) * NS_PER_S), (i32::MAX, 999_999_999));
        for ns in [0, 1, -1, 999_999_999, -999_999_999, 1_700_000_000_123_456_789, -7_000_000_001] {
            let (sec, nanosec) = ns_to_msg(ns);
            assert!(nanosec < 1_000_000_000);
            assert_eq!(ns_from_msg(sec, nanosec), ns, "{ns}");
        }
        // Nanoseconds of a second or more, as a sender may write them: whole seconds.
        assert_eq!(ns_from_msg(1, 1_500_000_000), 2_500_000_000);
        assert_eq!(ns_from_msg(i32::MIN, u32::MAX), i64::from(i32::MIN) * NS_PER_S + i64::from(u32::MAX));
    }

    #[test]
    fn seconds_round_to_the_nanosecond_and_saturate() {
        // How long something lasts: one conversion, strict (D-166).
        assert_eq!(lasting(0.0, "x").unwrap(), std::time::Duration::ZERO);
        assert_eq!(lasting(1e-9, "x").unwrap(), std::time::Duration::from_nanos(1));
        assert_eq!(lasting(5e-10, "x").unwrap(), std::time::Duration::from_nanos(1), "half rounds up");
        assert_eq!(lasting(0.3, "x").unwrap(), std::time::Duration::from_millis(300));
        // The longest: 2^63 ns as a float (the nearest to what 64 bits hold).
        assert_eq!(lasting(9_223_372_036.854_776, "x").unwrap(), std::time::Duration::from_nanos(i64::MAX as u64));
        for bad in [1e-10, 4e-10, -1e-9, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e300] {
            let e = lasting(bad, "valid_for").unwrap_err().to_string();
            assert!(e.contains("valid_for"), "{bad}: {e}");
        }
        assert_eq!(ns_from_secs(1.5), Some(1_500_000_000));
        assert_eq!(ns_from_secs(-0.25), Some(-250_000_000));
        assert_eq!(ns_from_secs(1e-10), Some(0));
        assert_eq!(ns_from_secs(6e-10), Some(1));
        assert_eq!(ns_from_secs(1e300), Some(i64::MAX));
        assert_eq!(ns_from_secs(f64::INFINITY), Some(i64::MAX));
        assert_eq!(ns_from_secs(f64::NEG_INFINITY), Some(i64::MIN));
        assert_eq!(ns_from_secs(f64::NAN), None);
        assert_eq!(ns_scale(1_000, 3.0), Some(3_000));
        assert_eq!(ns_scale(1_000, 0.5), Some(500));
        assert_eq!(ns_scale(i64::MAX, 2.0), Some(i64::MAX));
        assert_eq!(ns_scale(i64::MAX, -2.0), Some(i64::MIN));
        assert_eq!(ns_scale(1, f64::NAN), None);
        assert_eq!(ns_scale(3, f64::INFINITY), Some(i64::MAX));
    }

    #[test]
    fn instants_and_spans_saturate_instead_of_overflowing() {
        let t = Time::from_nanoseconds(10);
        assert_eq!(t + Duration::from_nanoseconds(5), Time::from_nanoseconds(15));
        assert_eq!(t - Duration::from_nanoseconds(15), Time::from_nanoseconds(-5));
        assert_eq!(Time::from_nanoseconds(3) - t, Duration::from_nanoseconds(-7));
        assert_eq!(Time::MAX + Duration::from_nanoseconds(1), Time::MAX);
        assert_eq!(Time::from_nanoseconds(i64::MIN) - Time::MAX, Duration::MIN);
        assert_eq!(-Duration::MIN, Duration::MAX);
        assert_eq!(Duration::MIN.abs(), Duration::MAX);
        assert_eq!(Duration::MAX + Duration::from_nanoseconds(1), Duration::MAX);
        assert_eq!(Duration::from_millis(i64::MAX), Duration::MAX);
        let mut d = Duration::from_millis(2);
        d -= Duration::from_millis(5);
        assert!(d.is_negative() && d.to_std().is_none());
        assert_eq!(Duration::from_millis(2).to_std(), Some(std::time::Duration::from_millis(2)));
        assert_eq!(Duration::from(std::time::Duration::from_secs(u64::MAX)), Duration::MAX);
        assert_eq!(Duration::from_seconds(0.5).unwrap().scaled(3.0), Some(Duration::from_millis(1500)));
    }

    #[test]
    fn milliseconds_preserve_the_sign_and_fraction() {
        assert_eq!(Duration::from_nanoseconds(2_500_000).milliseconds(), 2.5);
        assert_eq!(Duration::from_nanoseconds(-750_000).milliseconds(), -0.75);
        assert_eq!(Duration::ZERO.milliseconds(), 0.0);
    }

    #[test]
    fn they_print_in_seconds() {
        assert_eq!(Time::from_nanoseconds(1_700_000_000_000_000_001).to_string(), "1700000000.000000001");
        assert_eq!(Time::from_nanoseconds(-1).to_string(), "-0.000000001");
        assert_eq!(Duration::from_nanoseconds(-1_500_000_000).to_string(), "-1.500000000s");
        assert_eq!(Duration::MIN.to_string(), "-9223372036.854775808s");
    }
}

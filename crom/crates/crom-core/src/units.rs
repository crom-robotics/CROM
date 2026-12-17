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

//! What people write for durations, sizes and yes/no, read one way everywhere: the system
//! file, descriptions, the command line and the variables.
//!
//! - Durations: a number and `ns`, `us`, `ms`, `s`, `m`/`min` or `h` (`30ms`, `0.5s`, `5min`).
//! - Sizes: a number and `B`, `K`, `M`, `G`, `T` or `KiB`, `MiB`, `GiB`, `TiB` (always
//!   powers of 1024: `16M`, `1.5GiB`); a number alone is bytes.
//! - Yes/no: `true`/`false`, `on`/`off`, `yes`/`no`, `1`/`0`.
//!
//! Units do not care about case. The caller says the range: what it reports names it.

use std::time::Duration;

/// What a number without a unit is, as a duration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bare {
    /// Seconds (the command line: `--timeout 2`).
    Seconds,
    /// Not a duration: a unit must be said (files, where `10` would be a guess).
    Refused,
}

const DURATION_SHAPE: &str = "as 30ms, 2s, 5min";
const SIZE_SHAPE: &str = "as 512K, 16M, 2G";

// The number and the unit, split where the first letter starts.
fn split(text: &str) -> (&str, &str) {
    let text = text.trim();
    match text.find(|c: char| c.is_alphabetic()) {
        Some(at) => (text[..at].trim_end(), &text[at..]),
        None => (text, ""),
    }
}

// Only digits and one point: no signs, exponents, `inf` or `nan`.
enum Number {
    Whole(u128),
    Part(f64),
}

fn number(text: &str) -> Option<Number> {
    let ok = !text.is_empty()
        && text.chars().all(|c| c.is_ascii_digit() || c == '.')
        && text.chars().filter(|c| *c == '.').count() <= 1
        && text != ".";
    if !ok {
        return None;
    }
    // Whole numbers exactly: a value read back is the value written.
    match text.contains('.') {
        false => text.parse().ok().map(Number::Whole),
        true => text.parse().ok().map(Number::Part),
    }
}

// `n` times `unit`, whole, if it fits in a u64.
fn times(n: Number, unit: u64) -> Option<u64> {
    match n {
        Number::Whole(n) => n.checked_mul(unit as u128).and_then(|v| u64::try_from(v).ok()),
        Number::Part(n) => {
            let v = n * unit as f64;
            (v.fract() == 0.0 && v < u64::MAX as f64).then_some(v as u64)
        }
    }
}

/// A duration: `30ms`, `1500us`, `2s`, `0.5s`, `5min`, `2h`.
pub fn duration(text: &str, bare: Bare) -> Result<Duration, String> {
    let bad = || format!("'{}' is not a duration ({DURATION_SHAPE})", text.trim());
    let (n, unit) = split(text);
    let n = number(n).ok_or_else(bad)?;
    let ns: u64 = match unit.to_ascii_lowercase().as_str() {
        "" if bare == Bare::Seconds => 1_000_000_000,
        "ns" => 1,
        "us" | "µs" => 1_000,
        "ms" => 1_000_000,
        "s" => 1_000_000_000,
        "m" | "min" => 60_000_000_000,
        "h" => 3_600_000_000_000,
        _ => return Err(bad()),
    };
    // A part of a nanosecond is rounded: `0.5ns` is not worth refusing.
    let n = match n {
        Number::Part(x) => Number::Part((x * ns as f64).round() / ns as f64),
        whole => whole,
    };
    times(n, ns).map(Duration::from_nanos).ok_or_else(bad)
}

/// A duration from `min` to `max`, both included.
pub fn duration_in(text: &str, bare: Bare, min: Duration, max: Duration) -> Result<Duration, String> {
    let d = duration(text, bare)?;
    in_range(d, min, max).map_err(|_| {
        format!("'{}' is not a duration from {} to {}", text.trim(), duration_text(min), duration_text(max))
    })
}

/// Bytes of a size: `512K`, `16M`, `1.5GiB`, `4096`.
pub fn size(text: &str) -> Result<u64, String> {
    let bad = || format!("'{}' is not a size ({SIZE_SHAPE})", text.trim());
    let (n, unit) = split(text);
    let n = number(n).ok_or_else(bad)?;
    let scale: u64 = match unit.to_ascii_lowercase().as_str() {
        "" | "b" => 1,
        "k" | "kib" => 1 << 10,
        "m" | "mib" => 1 << 20,
        "g" | "gib" => 1 << 30,
        "t" | "tib" => 1 << 40,
        _ => return Err(bad()),
    };
    // Whole bytes only, and no more than fit.
    times(n, scale).ok_or_else(bad)
}

/// A size from `min` to `max` bytes, both included.
pub fn size_in(text: &str, min: u64, max: u64) -> Result<u64, String> {
    let n = size(text)?;
    in_range(n, min, max)
        .map_err(|_| format!("'{}' is not a size from {} to {}", text.trim(), size_text(min), size_text(max)))
}

/// Yes or no: `true`/`false`, `on`/`off`, `yes`/`no`, `1`/`0` (one vocabulary, in crom-shm).
pub use crom_shm::env::flag;

/// `value` if it is from `min` to `max`, both included.
pub fn in_range<T: PartialOrd>(value: T, min: T, max: T) -> Result<T, T> {
    if value >= min && value <= max {
        Ok(value)
    } else {
        Err(value)
    }
}

/// A duration as these rules read it back, in the largest unit that keeps it whole.
pub fn duration_text(d: Duration) -> String {
    DurationText(d).to_string()
}

/// A duration written as [`duration_text`] does, without allocating (usable in a step).
pub struct DurationText(pub Duration);

impl std::fmt::Display for DurationText {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let ns = self.0.as_nanos();
        for (unit, size) in [
            ("h", 3_600_000_000_000u128),
            ("min", 60_000_000_000),
            ("s", 1_000_000_000),
            ("ms", 1_000_000),
            ("us", 1_000),
        ] {
            if ns >= size && ns % size == 0 {
                return write!(f, "{}{unit}", ns / size);
            }
        }
        write!(f, "{ns}ns")
    }
}

// One decimal, none when it is zero: `1.5`, `3`.
fn rounded(value: f64, unit: &str) -> String {
    let text = format!("{value:.1}");
    format!("{} {unit}", text.strip_suffix(".0").unwrap_or(&text))
}

/// A duration for people, rounded: `850 ns`, `12.5 us`, `3.2 ms`, `1.5 s`, `2 min`, `1.1 h`.
pub fn human_duration(d: Duration) -> String {
    let ns = d.as_nanos() as f64;
    match ns {
        n if n < 1e3 => rounded(n, "ns"),
        n if n < 1e6 => rounded(n / 1e3, "us"),
        n if n < 1e9 => rounded(n / 1e6, "ms"),
        n if n < 60e9 => rounded(n / 1e9, "s"),
        n if n < 3600e9 => rounded(n / 60e9, "min"),
        n => rounded(n / 3600e9, "h"),
    }
}

/// A size for people, rounded: `512 B`, `1.5 KiB`, `412 MiB`, `2 GiB`.
pub fn human_bytes(bytes: u64) -> String {
    let b = bytes as f64;
    match bytes {
        n if n < 1 << 10 => format!("{n} B"),
        n if n < 1 << 20 => rounded(b / (1u64 << 10) as f64, "KiB"),
        n if n < 1 << 30 => rounded(b / (1u64 << 20) as f64, "MiB"),
        n if n < 1 << 40 => rounded(b / (1u64 << 30) as f64, "GiB"),
        _ => rounded(b / (1u64 << 40) as f64, "TiB"),
    }
}

/// A size as these rules read it back, in the largest unit that keeps it whole.
pub fn size_text(bytes: u64) -> String {
    for (unit, shift) in [("T", 40), ("G", 30), ("M", 20), ("K", 10)] {
        let size = 1u64 << shift;
        if bytes >= size && bytes % size == 0 {
            return format!("{}{unit}", bytes / size);
        }
    }
    bytes.to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: Duration = Duration::from_millis(1);

    #[test]
    fn durations_in_every_unit_and_case() {
        for (text, expected) in [
            ("30ms", 30 * MS),
            ("1500us", Duration::from_micros(1500)),
            ("1500µs", Duration::from_micros(1500)),
            ("100ns", Duration::from_nanos(100)),
            ("2s", Duration::from_secs(2)),
            ("0.5s", 500 * MS),
            (".5s", 500 * MS),
            ("5m", Duration::from_secs(300)),
            ("5min", Duration::from_secs(300)),
            ("2h", Duration::from_secs(7200)),
            ("2H", Duration::from_secs(7200)),
            ("30MS", 30 * MS),
            (" 30 ms ", 30 * MS),
            ("0s", Duration::ZERO),
        ] {
            assert_eq!(duration(text, Bare::Refused), Ok(expected), "{text}");
        }
        // A number alone: seconds where said, refused elsewhere.
        assert_eq!(duration("2", Bare::Seconds), Ok(Duration::from_secs(2)));
        assert_eq!(duration("0.25", Bare::Seconds), Ok(250 * MS));
        assert!(duration("2", Bare::Refused).unwrap_err().contains("'2' is not a duration (as 30ms, 2s, 5min)"));
    }

    #[test]
    fn what_is_not_a_duration_says_so() {
        for text in
            ["", "s", "ms", "-1s", "+1s", "1e3s", "infs", "nans", "1.2.3s", "1 2s", "1sec", "1d", "1x", ".s", "1s2"]
        {
            let e = duration(text, Bare::Seconds).unwrap_err();
            assert!(e.contains("is not a duration"), "{text}: {e}");
        }
        // Too long to be one.
        assert!(duration(&format!("{}h", "9".repeat(30)), Bare::Refused).is_err());
    }

    #[test]
    fn durations_in_a_range_say_the_range() {
        let (lo, hi) = (MS, Duration::from_secs(60));
        assert_eq!(duration_in("1ms", Bare::Refused, lo, hi), Ok(lo));
        assert_eq!(duration_in("1min", Bare::Refused, lo, hi), Ok(hi));
        let e = duration_in("61s", Bare::Refused, lo, hi).unwrap_err();
        assert_eq!(e, "'61s' is not a duration from 1ms to 1min");
        assert!(duration_in("999us", Bare::Refused, lo, hi).is_err());
        // The shape is said before the range.
        assert!(duration_in("fast", Bare::Refused, lo, hi).unwrap_err().contains("as 30ms"));
    }

    #[test]
    fn sizes_in_every_unit_and_case() {
        for (text, expected) in [
            ("4096", 4096),
            ("4096B", 4096),
            ("512K", 512 << 10),
            ("512k", 512 << 10),
            ("16M", 16 << 20),
            ("16MiB", 16 << 20),
            ("16mib", 16 << 20),
            ("2G", 2 << 30),
            ("1.5GiB", 3 << 29),
            ("1T", 1 << 40),
            ("0", 0),
            (" 64 M ", 64 << 20),
        ] {
            assert_eq!(size(text), Ok(expected), "{text}");
        }
        for text in ["", "M", "-1M", "1MB", "1KB", "1P", "1.5", "0.1K", "1e3", "1 2M", "99999999999T"] {
            assert!(size(text).unwrap_err().contains("is not a size (as 512K, 16M, 2G)"), "{text}");
        }
        assert_eq!(size_in("1M", 1 << 20, 64 << 30), Ok(1 << 20));
        assert_eq!(size_in("65G", 1 << 20, 64 << 30).unwrap_err(), "'65G' is not a size from 1M to 64G");
    }

    #[test]
    fn texts_read_back_as_the_same_value() {
        for d in [
            Duration::ZERO,
            Duration::from_nanos(1),
            Duration::from_micros(1500),
            30 * MS,
            Duration::from_secs(90),
            Duration::from_secs(300),
            Duration::from_secs(7200),
            Duration::from_nanos(1_000_000_001),
        ] {
            assert_eq!(duration(&duration_text(d), Bare::Refused), Ok(d), "{d:?}");
        }
        assert_eq!(duration_text(Duration::from_secs(90)), "90s");
        assert_eq!(duration_text(Duration::from_secs(120)), "2min");
        for n in [0, 1, 1023, 1024, 1536, 16 << 20, 3 << 29, 1 << 40, u64::MAX >> 1] {
            assert_eq!(size(&size_text(n)), Ok(n), "{n}");
        }
        assert_eq!(size_text(1536), "1536");
        assert_eq!(size_text(64 << 30), "64G");
    }

    #[test]
    fn for_people_rounded_in_the_unit_that_reads_best() {
        let d = Duration::from_nanos;
        assert_eq!(human_duration(d(850)), "850 ns");
        assert_eq!(human_duration(d(12_500)), "12.5 us");
        assert_eq!(human_duration(d(3_200_000)), "3.2 ms");
        assert_eq!(human_duration(d(1_500_000_000)), "1.5 s");
        assert_eq!(human_duration(Duration::from_secs(120)), "2 min");
        assert_eq!(human_duration(Duration::from_secs(4000)), "1.1 h");
        assert_eq!(human_duration(Duration::ZERO), "0 ns");
        assert_eq!(human_bytes(512), "512 B");
        assert_eq!(human_bytes(1536), "1.5 KiB");
        assert_eq!(human_bytes(412 << 20), "412 MiB");
        assert_eq!(human_bytes((1 << 20) - 1), "1024 KiB");
        assert_eq!(human_bytes(2 << 30), "2 GiB");
        assert_eq!(human_bytes(u64::MAX), "16777216 TiB");
    }

    #[test]
    fn ranges_include_both_ends() {
        assert_eq!(in_range(1, 1, 3), Ok(1));
        assert_eq!(in_range(3, 1, 3), Ok(3));
        assert_eq!(in_range(4, 1, 3), Err(4));
        assert_eq!(in_range(0.5, 1.0, 3.0), Err(0.5));
    }
}

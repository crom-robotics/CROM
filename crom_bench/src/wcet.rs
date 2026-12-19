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

//! The worst case of the primitives (D-47): how long setting and getting a topic take, and
//! how late a cycle starts, over many cycles of a component at 1 kHz.

use crom::msg::sensor::{Header, Image};
use crom::msg::StdString;
use crom::{Component, Options, Realtime, Schedule};
use std::time::{Duration, Instant};

/// Times of one primitive.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Row {
    /// What was measured.
    pub what: &'static str,
    /// How many times.
    pub samples: usize,
    /// Median.
    pub p50: Duration,
    /// 99th percentile.
    pub p99: Duration,
    /// 99.99th percentile.
    pub p9999: Duration,
    /// The worst.
    pub max: Duration,
}

/// What a measure gives: a row per primitive, and the real-time priority it ran with.
#[derive(Debug, Clone)]
pub struct Measure {
    /// One per primitive.
    pub rows: Vec<Row>,
    /// The priority of the cycles, if they ran in real time.
    pub realtime: Option<i32>,
    /// Cycles that finished after their deadline.
    pub late_cycles: u64,
}

/// Times of each primitive this many times per cycle.
pub const PER_CYCLE: usize = 10;
const WHAT: [&str; 10] = [
    "set, 64-byte string",
    "get, 64-byte string",
    "set, 320x240 rgb8 image",
    "get, 320x240 rgb8 image",
    "late start of a cycle",
    "set, 64-byte string, signed",
    "get, 64-byte string, signed",
    "set, 320x240 rgb8 image, signed",
    "get, 320x240 rgb8 image, signed",
    "black box event",
];
/// The rows timed once per cycle, not [`PER_CYCLE`] times: the late start, and the signed
/// ones (D-110), whose CRC of the image would not fit ten times in a cycle of 1 ms.
const ONCE: [usize; 5] = [4, 5, 6, 7, 8];

/// Runs a component at 1 kHz for `seconds`, in real time if `realtime` and the system
/// allows it, and times its primitives in every cycle. Nothing is allocated while it
/// measures: the samples go to vectors made beforehand.
pub fn measure(seconds: f64, realtime: bool) -> Result<Measure, crom::Error> {
    let cycles = ((seconds * 1000.0).round() as u64).max(1);
    let mut component = Component::new("crom_bench_wcet")?;
    let mut small_out = component.connect_out::<StdString>("/crom_bench/wcet/small")?;
    let mut small_in = component.connect_in::<StdString>("/crom_bench/wcet/small")?;
    // Room for the image, and a little more.
    let image_options = Options::with_capacity(256 * 1024);
    let mut image_out = component.connect_out_with::<Image>("/crom_bench/wcet/image", image_options)?;
    let mut image_in = component.connect_in_with::<Image>("/crom_bench/wcet/image", image_options)?;
    // The same, signed and checked (D-110).
    let signed = Options::default().integrity();
    let mut small_signed_out = component.connect_out_with::<StdString>("/crom_bench/wcet/small_signed", signed)?;
    let mut small_signed_in = component.connect_in_with::<StdString>("/crom_bench/wcet/small_signed", signed)?;
    let image_signed = Options { integrity: true, ..image_options };
    let mut image_signed_out = component.connect_out_with::<Image>("/crom_bench/wcet/image_signed", image_signed)?;
    let mut image_signed_in = component.connect_in_with::<Image>("/crom_bench/wcet/image_signed", image_signed)?;
    let small = StdString::new("x".repeat(64));
    let image = Image {
        header: Header { frame_id: "camera".into(), ..Header::default() },
        height: 240,
        width: 320,
        encoding: "rgb8".into(),
        is_bigendian: 0,
        step: 960,
        data: vec![7; 960 * 240],
    };
    let capacity = usize::try_from(cycles).unwrap_or(usize::MAX).saturating_mul(PER_CYCLE);
    // A black box event, only while it is on (CROM_BLACKBOX=1, D-109).
    let teller = crom::report::Teller::of(component.domain());
    let boxed = teller.keeps();
    let mut times: [Vec<u64>; 10] = std::array::from_fn(|i| {
        let many = if ONCE.contains(&i) { capacity / PER_CYCLE } else { capacity };
        Vec::with_capacity(if i < 9 || boxed { many } else { 0 })
    });
    let ns = |d: Duration| u64::try_from(d.as_nanos()).unwrap_or(u64::MAX);
    let schedule = Schedule::hz(1000.0)
        .ok_or_else(|| crom::Error::Io(std::io::Error::other("1000 Hz is a valid rate")))?
        .max_cycles(cycles)
        .realtime(if realtime { Realtime::IfPermitted } else { Realtime::Off });
    let report = component.run(schedule, (), |ctx, ()| {
        times[4].push(ns(ctx.late()));
        let at = Instant::now();
        small_signed_out.set(&small)?;
        times[5].push(ns(at.elapsed()));
        let at = Instant::now();
        let got = small_signed_in.get()?.is_some();
        times[6].push(ns(at.elapsed()));
        let at = Instant::now();
        image_signed_out.set(&image)?;
        times[7].push(ns(at.elapsed()));
        let at = Instant::now();
        let got = got && image_signed_in.get()?.is_some();
        times[8].push(ns(at.elapsed()));
        if !got {
            return Err(crom::Error::Io(std::io::Error::other("a signed value written was not read back")));
        }
        for _ in 0..PER_CYCLE {
            let at = Instant::now();
            small_out.set(&small)?;
            times[0].push(ns(at.elapsed()));
            let at = Instant::now();
            let got = small_in.get()?.is_some();
            times[1].push(ns(at.elapsed()));
            let at = Instant::now();
            image_out.set(&image)?;
            times[2].push(ns(at.elapsed()));
            let at = Instant::now();
            let got = got && image_in.get()?.is_some();
            times[3].push(ns(at.elapsed()));
            if !got {
                return Err(crom::Error::Io(std::io::Error::other("a value written was not read back")));
            }
            if boxed {
                let at = Instant::now();
                teller.keep(crom::blackbox::Kind::Late, crom::Level::Info, "crom_bench_wcet", "a short event");
                times[9].push(ns(at.elapsed()));
            }
        }
        Ok(())
    })?;
    let rows = times
        .iter_mut()
        .zip(WHAT)
        .filter(|(samples, _)| !samples.is_empty())
        .map(|(samples, what)| {
            samples.sort_unstable();
            let at = |q: f64| {
                let i = ((samples.len().saturating_sub(1)) as f64 * q).round() as usize;
                Duration::from_nanos(samples.get(i).copied().unwrap_or(0))
            };
            Row { what, samples: samples.len(), p50: at(0.5), p99: at(0.99), p9999: at(0.9999), max: at(1.0) }
        })
        .collect();
    Ok(Measure { rows, realtime: report.realtime, late_cycles: report.deadline_misses })
}

/// A duration as the report writes it: microseconds with one decimal.
#[must_use]
pub fn micros(d: Duration) -> String {
    format!("{:.1}", d.as_nanos() as f64 / 1000.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_short_measure_has_every_primitive_in_order() {
        let m = measure(0.2, false).unwrap();
        // Without the black box, its row is not there.
        assert_eq!(m.rows.iter().map(|r| r.what).collect::<Vec<_>>(), WHAT[..9]);
        for row in &m.rows {
            let once = row.what.starts_with("late") || row.what.ends_with("signed");
            let expected = if once { 200 } else { 200 * PER_CYCLE };
            assert_eq!(row.samples, expected, "{row:?}");
            assert!(row.p50 <= row.p99 && row.p99 <= row.p9999 && row.p9999 <= row.max, "{row:?}");
        }
        // Copying an image takes longer than a short string, even on a fast machine.
        assert!(m.rows[2].p50 > m.rows[0].p50, "{:?}", m.rows);
        // Signing an image costs: its CRC is of every byte, written and read.
        assert!(m.rows[7].p50 > m.rows[2].p50 && m.rows[8].p50 > m.rows[3].p50, "{:?}", m.rows);
        assert_eq!(micros(Duration::from_nanos(1260)), "1.3");
    }
}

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
    "set, 64-byte string, checked",
    "get, 64-byte string, checked",
    "set, 320x240 rgb8 image, checked",
    "get, 320x240 rgb8 image, checked",
    "black box event",
];
/// The rows timed once per cycle, not [`PER_CYCLE`] times: the late start, and the checked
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
    // The same, checked (D-110).
    let checked = Options::default().integrity();
    let mut small_checked_out = component.connect_out_with::<StdString>("/crom_bench/wcet/small_checked", checked)?;
    let mut small_checked_in = component.connect_in_with::<StdString>("/crom_bench/wcet/small_checked", checked)?;
    let image_checked = Options { integrity: true, ..image_options };
    let mut image_checked_out = component.connect_out_with::<Image>("/crom_bench/wcet/image_checked", image_checked)?;
    let mut image_checked_in = component.connect_in_with::<Image>("/crom_bench/wcet/image_checked", image_checked)?;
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
        small_checked_out.set(&small)?;
        times[5].push(ns(at.elapsed()));
        let at = Instant::now();
        let got = small_checked_in.get()?.is_some();
        times[6].push(ns(at.elapsed()));
        let at = Instant::now();
        image_checked_out.set(&image)?;
        times[7].push(ns(at.elapsed()));
        let at = Instant::now();
        let got = got && image_checked_in.get()?.is_some();
        times[8].push(ns(at.elapsed()));
        if !got {
            return Err(crom::Error::Io(std::io::Error::other("a checked value written was not read back")));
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

/// A measure as a CSV file, to keep (Aud-7): what machine and kernel, whether in real time,
/// for how long, then a row per primitive in nanoseconds. No name of the machine: the files
/// are kept in a public repository.
#[must_use]
pub fn to_csv(m: &Measure, seconds: f64, note: &str) -> String {
    let cpu = std::fs::read_to_string("/proc/cpuinfo")
        .ok()
        .and_then(|info| {
            info.lines().find_map(|l| {
                l.strip_prefix("model name").and_then(|r| r.split_once(':')).map(|(_, v)| v.trim().to_string())
            })
        })
        .unwrap_or_else(|| "unknown".into());
    let kernel = std::fs::read_to_string("/proc/sys/kernel/version")
        .ok()
        .zip(std::fs::read_to_string("/proc/sys/kernel/osrelease").ok())
        .map_or_else(|| "unknown".into(), |(v, r)| format!("{} {}", r.trim(), v.trim()));
    let mut out = format!("# cpu: {cpu}\n# kernel: {kernel}\n");
    out += &format!("# realtime: {}\n", m.realtime.map_or("no".into(), |p| format!("priority {p}")));
    out += &format!("# seconds: {seconds}\n# late_cycles: {}\n", m.late_cycles);
    if !note.is_empty() {
        out += &format!("# note: {}\n", note.replace('\n', " "));
    }
    out += "what,samples,p50_ns,p99_ns,p9999_ns,max_ns\n";
    let ns = |d: Duration| d.as_nanos();
    for r in &m.rows {
        out += &format!("\"{}\",{},{},{},{},{}\n", r.what, r.samples, ns(r.p50), ns(r.p99), ns(r.p9999), ns(r.max));
    }
    out
}

/// The most a primitive may take, in a limits file: `what,p99_us,max_us`, a row per
/// primitive (its name in quotes, as it has commas); an empty figure is not looked at.
#[derive(Debug, Clone, PartialEq)]
pub struct Limit {
    /// The primitive, as the measure names it.
    pub what: String,
    /// The most its 99th percentile may be.
    pub p99: Option<Duration>,
    /// The most its worst may be.
    pub max: Option<Duration>,
}

/// Reads a limits file; lines starting with `#` and empty ones are left. An error says the
/// line.
pub fn parse_limits(text: &str) -> Result<Vec<Limit>, String> {
    let mut limits = Vec::new();
    let mut header = false;
    for (n, line) in text.lines().enumerate().map(|(i, l)| (i + 1, l.trim())) {
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        if !header {
            if line != "what,p99_us,max_us" {
                return Err(format!("line {n}: the first row must be 'what,p99_us,max_us'"));
            }
            header = true;
            continue;
        }
        let bad = |why: &str| format!("line {n}: {why}: {line}");
        let rest = line.strip_prefix('"').ok_or_else(|| bad("the primitive goes in quotes"))?;
        let (what, rest) = rest.split_once('"').ok_or_else(|| bad("its quotes are not closed"))?;
        let figures: Vec<&str> =
            rest.strip_prefix(',').ok_or_else(|| bad("two figures follow it"))?.split(',').collect();
        let [p99, max] = figures.as_slice() else { return Err(bad("two figures follow it")) };
        let micros = |text: &str| -> Result<Option<Duration>, String> {
            match text.trim() {
                "" => Ok(None),
                t => t
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite() && *v > 0.0)
                    .map(|v| Some(Duration::from_nanos((v * 1000.0).round() as u64)))
                    .ok_or_else(|| bad("a figure is microseconds, more than zero")),
            }
        };
        limits.push(Limit { what: what.to_string(), p99: micros(p99)?, max: micros(max)? });
    }
    if !header {
        return Err("no 'what,p99_us,max_us' row: not a limits file".into());
    }
    Ok(limits)
}

/// What of a measure goes past its limits, a line each; empty if nothing. A limit for a
/// primitive the measure does not have is one too: a renamed primitive does not turn its
/// limit off without saying.
#[must_use]
pub fn over_limits(m: &Measure, limits: &[Limit]) -> Vec<String> {
    let mut over = Vec::new();
    for limit in limits {
        let Some(row) = m.rows.iter().find(|r| r.what == limit.what) else {
            over.push(format!("{}: not measured (renamed, or the black box is off?)", limit.what));
            continue;
        };
        for (name, got, most) in [("p99", row.p99, limit.p99), ("max", row.max, limit.max)] {
            if let Some(most) = most.filter(|most| got > *most) {
                over.push(format!("{}: {name} {} us, over its limit of {} us", row.what, micros(got), micros(most)));
            }
        }
    }
    over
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
            let once = row.what.starts_with("late") || row.what.ends_with("checked");
            let expected = if once { 200 } else { 200 * PER_CYCLE };
            assert_eq!(row.samples, expected, "{row:?}");
            assert!(row.p50 <= row.p99 && row.p99 <= row.p9999 && row.p9999 <= row.max, "{row:?}");
        }
        // Copying an image takes longer than a short string, even on a fast machine.
        assert!(m.rows[2].p50 > m.rows[0].p50, "{:?}", m.rows);
        // Signing an image costs: its CRC is of every byte, written and read.
        assert!(m.rows[7].p50 > m.rows[2].p50 && m.rows[8].p50 > m.rows[3].p50, "{:?}", m.rows);
        assert_eq!(micros(Duration::from_nanos(1260)), "1.3");
        // Within the limits kept for the CI: what would show is a system call, a look at
        // a file or a wait in the path of the data, not microseconds.
        let ci = parse_limits(include_str!("../limits/ci.csv")).unwrap();
        assert_eq!(over_limits(&m, &ci), Vec::<String>::new(), "{:?}", m.rows);
    }

    fn row(what: &'static str, p99_us: u64, max_us: u64) -> Row {
        let us = Duration::from_micros;
        Row { what, samples: 10, p50: us(1), p99: us(p99_us), p9999: us(max_us), max: us(max_us) }
    }

    fn measure_of(rows: Vec<Row>) -> Measure {
        Measure { rows, realtime: Some(80), late_cycles: 3 }
    }

    #[test]
    fn limits_say_what_goes_past_them_and_nothing_else() {
        let m = measure_of(vec![row("set, 64-byte string", 5, 40), row("late start of a cycle", 30, 600)]);
        let limits = parse_limits(
            "# the laptop\nwhat,p99_us,max_us\n\n\"set, 64-byte string\",10,30\n\"late start of a cycle\",50,\n",
        )
        .unwrap();
        assert_eq!(
            limits[1],
            Limit { what: "late start of a cycle".into(), p99: Some(Duration::from_micros(50)), max: None }
        );
        // The worst of the string is over; the empty limit of the late start is not looked at.
        assert_eq!(over_limits(&m, &limits), ["set, 64-byte string: max 40.0 us, over its limit of 30.0 us"]);
        // Exactly the limit is within it; fractions of a microsecond are kept.
        let at = parse_limits("what,p99_us,max_us\n\"set, 64-byte string\",5,40\n").unwrap();
        assert!(over_limits(&m, &at).is_empty());
        let half = parse_limits("what,p99_us,max_us\n\"set, 64-byte string\",4.5,\n").unwrap();
        assert_eq!(over_limits(&m, &half), ["set, 64-byte string: p99 5.0 us, over its limit of 4.5 us"]);
        // A limit for something not measured is said, not forgotten.
        let gone = parse_limits("what,p99_us,max_us\n\"get, a renamed thing\",1,\n").unwrap();
        assert!(over_limits(&m, &gone)[0].contains("not measured"));
    }

    #[test]
    fn a_limits_file_that_is_wrong_says_its_line() {
        for (text, says) in [
            ("", "not a limits file"),
            ("# only words\n", "not a limits file"),
            ("what,p99,max\n", "line 1"),
            ("what,p99_us,max_us\nset, 64-byte string,1,2\n", "line 2: the primitive goes in quotes"),
            ("what,p99_us,max_us\n\"set,1,2\n", "quotes are not closed"),
            ("what,p99_us,max_us\n\"set\",1\n", "two figures"),
            ("what,p99_us,max_us\n\"set\",1,2,3\n", "two figures"),
            ("what,p99_us,max_us\n\"set\",-1,\n", "more than zero"),
            ("what,p99_us,max_us\n\"set\",0,\n", "more than zero"),
            ("what,p99_us,max_us\n\"set\",inf,\n", "more than zero"),
            ("what,p99_us,max_us\n\"set\",ten,\n", "line 2"),
        ] {
            let e = parse_limits(text).unwrap_err();
            assert!(e.contains(says), "{text:?}: {e}");
        }
    }

    #[test]
    fn a_kept_measure_has_its_machine_and_a_row_per_primitive() {
        let m = measure_of(vec![row("set, 64-byte string", 5, 40)]);
        let csv = to_csv(&m, 60.0, "idle,\nno load");
        let lines: Vec<&str> = csv.lines().collect();
        assert!(lines[0].starts_with("# cpu: ") && lines[1].starts_with("# kernel: "), "{csv}");
        assert_eq!(
            lines[2..6],
            ["# realtime: priority 80", "# seconds: 60", "# late_cycles: 3", "# note: idle, no load"]
        );
        assert_eq!(lines[6], "what,samples,p50_ns,p99_ns,p9999_ns,max_ns");
        assert_eq!(lines[7], "\"set, 64-byte string\",10,1000,5000,40000,40000");
        assert_eq!(lines.len(), 8);
    }

    #[test]
    fn the_limits_kept_for_the_ci_are_read_and_name_what_is_measured() {
        let limits = parse_limits(include_str!("../limits/ci.csv")).unwrap();
        assert!(!limits.is_empty());
        for limit in &limits {
            assert!(WHAT.contains(&limit.what.as_str()), "{limit:?}");
        }
    }
}

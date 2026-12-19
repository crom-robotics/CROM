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

//! The worst case of the primitives of CROM: `ros2 run crom_bench crom_bench_wcet`.
//!
//! A component at 1 kHz times, in every cycle, setting and getting a short string and an
//! image, and how late the cycle started; then the median, the 99th and 99.99th
//! percentiles and the worst:
//!
//!     crom_bench_wcet            10 s, ordinary scheduling
//!     crom_bench_wcet rt 60      60 s, in real time if the system allows it
//!
//! Run it on the machine and kernel of the robot (PREEMPT_RT), with the load it will have.
//! `--save DIR` keeps the measure as a CSV file there (`--note TEXT` says what load it had);
//! `--limits FILE` checks it against the limits of that file (`what,p99_us,max_us`), and
//! ends with 2 when something goes past them.

use crom_bench::wcet::{measure, micros, over_limits, parse_limits, to_csv, PER_CYCLE};

// The value that follows `flag`, if it is there.
fn value_of(arguments: &[String], flag: &str) -> Option<String> {
    arguments.iter().position(|a| a == flag).and_then(|i| arguments.get(i + 1)).cloned()
}

// The day of `seconds` since 1970 (UTC), as YYYY-MM-DD-HHMMSS (H. Hinnant's days to civil).
fn date(seconds: u64) -> String {
    let days = (seconds / 86_400) as i64;
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    let s = seconds % 86_400;
    format!("{year:04}-{month:02}-{day:02}-{:02}{:02}{:02}", s / 3600, s / 60 % 60, s % 60)
}

fn fail(why: &str) -> ! {
    eprintln!("crom_bench_wcet: {why}");
    std::process::exit(1);
}

fn main() {
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let flags = ["--save", "--note", "--limits"];
    for flag in flags {
        if arguments.iter().any(|a| a == flag) && value_of(&arguments, flag).is_none() {
            fail(&format!("{flag} needs a value"));
        }
    }
    // What is not a flag or its value: `rt` and the seconds.
    let plain: Vec<&String> = arguments
        .iter()
        .enumerate()
        .filter(|(i, a)| !flags.contains(&a.as_str()) && (*i == 0 || !flags.contains(&arguments[i - 1].as_str())))
        .map(|(_, a)| a)
        .collect();
    let realtime = plain.iter().any(|a| *a == "rt");
    let seconds: f64 = plain.iter().find_map(|a| a.parse().ok()).unwrap_or(10.0);
    if !(seconds.is_finite() && seconds > 0.0) {
        fail("the seconds must be more than zero");
    }
    // Read before measuring: a wrong file is said at once, not after a minute.
    let limits = value_of(&arguments, "--limits").map(|path| {
        let text = std::fs::read_to_string(&path).unwrap_or_else(|e| fail(&format!("{path}: {e}")));
        parse_limits(&text).unwrap_or_else(|e| fail(&format!("{path}: {e}")))
    });
    println!("1000 Hz for {seconds} s, {PER_CYCLE} of each primitive per cycle...");
    let m = measure(seconds, realtime).unwrap_or_else(|e| fail(&e.to_string()));
    match m.realtime {
        Some(priority) => println!("Real time, priority {priority}"),
        None if realtime => println!("Real time is not allowed here (see `ulimit -r` and `ulimit -l`)"),
        None => println!("Ordinary scheduling"),
    }
    println!("{:<32} {:>9} {:>9} {:>9} {:>9} {:>9}", "us", "samples", "p50", "p99", "p99.99", "max");
    for row in &m.rows {
        println!(
            "{:<32} {:>9} {:>9} {:>9} {:>9} {:>9}",
            row.what,
            row.samples,
            micros(row.p50),
            micros(row.p99),
            micros(row.p9999),
            micros(row.max)
        );
    }
    println!("{} cycles over their deadline", m.late_cycles);
    if let Some(dir) = value_of(&arguments, "--save") {
        let note = value_of(&arguments, "--note").unwrap_or_default();
        let kernel = std::fs::read_to_string("/proc/sys/kernel/osrelease").unwrap_or_default();
        let stamp = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
        let name =
            format!("{}-{}-{}.csv", date(stamp), kernel.trim(), if m.realtime.is_some() { "rt" } else { "plain" });
        let path = std::path::Path::new(&dir).join(name.replace('/', "_"));
        std::fs::write(&path, to_csv(&m, seconds, &note)).unwrap_or_else(|e| fail(&format!("{}: {e}", path.display())));
        println!("kept in {}", path.display());
    }
    if let Some(limits) = limits {
        let over = over_limits(&m, &limits);
        for line in &over {
            println!("over: {line}");
        }
        if !over.is_empty() {
            std::process::exit(2);
        }
        println!("within its limits");
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn the_name_of_a_kept_measure_has_its_day() {
        assert_eq!(super::date(0), "1970-01-01-000000");
        assert_eq!(super::date(951_782_400), "2000-02-29-000000");
        assert_eq!(super::date(1_797_696_865), "2026-12-19-161425");
        assert_eq!(super::date(4_102_444_799), "2099-12-31-235959");
    }
}

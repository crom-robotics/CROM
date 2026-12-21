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

//! Reads a workload as a CROM component and reports latency and loss.
//!
//! `crom_bench_sub --workload image_vga --topic /bench --warmup 1 --timeout 20`
//!
//! Ends when no message has arrived for `--idle` seconds after the first one,
//! or after `--timeout` seconds in any case.

use crom::testing::msg::sensor::{Image, PointCloud2};
use crom::{Component, In, Options, Viewable};
use crom_bench::{get_seq, now_ns, process_usage, summarize, Args, Kind, Workload};
use std::time::{Duration, Instant};

struct Collected {
    latencies: Vec<i64>,
    first_seq: Option<u64>,
    last_seq: u64,
    out_of_order: u64,
    warmup_skipped: u64,
}

// What the benchmark needs from a message: its stamp and its sequence number,
// from an owned copy or from a view of shared memory.
trait Probe: Viewable {
    fn owned(&self) -> (i64, Option<u64>);
    fn viewed(view: &Self::View<'_>) -> (i64, Option<u64>);
}

impl Probe for Image {
    fn owned(&self) -> (i64, Option<u64>) {
        (self.header.stamp.as_nanos(), get_seq(&self.data))
    }
    fn viewed(view: &Self::View<'_>) -> (i64, Option<u64>) {
        (view.header.stamp.as_nanos(), get_seq(view.data))
    }
}

impl Probe for PointCloud2 {
    fn owned(&self) -> (i64, Option<u64>) {
        (self.header.stamp.as_nanos(), get_seq(&self.data))
    }
    fn viewed(view: &Self::View<'_>) -> (i64, Option<u64>) {
        (view.header.stamp.as_nanos(), get_seq(view.data))
    }
}

fn collect<T: Probe>(
    mut input: In<T>,
    zero_copy: bool,
    warmup: Duration,
    idle: Duration,
    timeout: Duration,
) -> Result<Collected, String> {
    let mut c = Collected {
        latencies: Vec::with_capacity(65536),
        first_seq: None,
        last_seq: 0,
        out_of_order: 0,
        warmup_skipped: 0,
    };
    let start = Instant::now();
    let mut first_stamp: Option<i64> = None;
    let mut last_arrival: Option<Instant> = None;
    let warmup_ns = warmup.as_nanos() as i64;
    let err = |e: crom::Error| e.to_string();
    while start.elapsed() < timeout {
        if !input.wait(Duration::from_millis(100)).map_err(err)? {
            if last_arrival.is_some_and(|t| t.elapsed() >= idle) {
                break;
            }
            continue;
        }
        let probed = if zero_copy {
            input.view().map_err(err)?.map(|v| T::viewed(&v))
        } else {
            input.get().map_err(err)?.map(T::owned)
        };
        let Some((stamp, seq)) = probed else { continue };
        let now = now_ns();
        last_arrival = Some(Instant::now());
        let seq = seq.ok_or("message too short to carry a sequence number")?;
        if stamp < *first_stamp.get_or_insert(stamp) + warmup_ns {
            c.warmup_skipped += 1;
            continue;
        }
        match c.first_seq {
            None => c.first_seq = Some(seq),
            Some(_) if seq <= c.last_seq => c.out_of_order += 1,
            Some(_) => {}
        }
        c.last_seq = c.last_seq.max(seq);
        c.latencies.push(now - stamp);
    }
    Ok(c)
}

fn run() -> Result<(), String> {
    let args = Args::parse(std::env::args().skip(1))?;
    let workload = Workload::parse(&args.text("workload", "blob:64"))?;
    let topic = args.text("topic", "/bench");
    let warmup = Duration::from_secs_f64(args.number("warmup", 1.0)?);
    let idle = Duration::from_secs_f64(args.number("idle", 2.0)?);
    let timeout = Duration::from_secs_f64(args.number("timeout", 30.0)?);
    // `view` reads in place from shared memory; `copy` decodes into an owned message.
    let read = args.text("read", "view");
    let zero_copy = match read.as_str() {
        "view" => true,
        "copy" => false,
        other => return Err(format!("--read: expected view or copy, got '{other}'")),
    };

    let mut component = Component::new(&args.text("node", "crom_bench_sub")).map_err(|e| e.to_string())?;
    let options = Options::with_capacity(workload.capacity());
    let err = |e: crom::Error| e.to_string();
    let started = Instant::now();
    let mut c = match workload.kind {
        Kind::Image => collect(
            component.connect_in_with::<Image>(&topic, options).map_err(err)?,
            zero_copy,
            warmup,
            idle,
            timeout,
        )?,
        Kind::Cloud => collect(
            component.connect_in_with::<PointCloud2>(&topic, options).map_err(err)?,
            zero_copy,
            warmup,
            idle,
            timeout,
        )?,
    };
    let s = summarize(&mut c.latencies);
    let expected = c.first_seq.map_or(0, |f| c.last_seq - f + 1);
    let (cpu, peak) = process_usage();
    println!(
        "{{\"role\":\"sub\",\"impl\":\"crom\",\"read\":\"{read}\",\"workload\":\"{}\",\"first_seq\":{},\"last_seq\":{},\"received\":{},\"expected\":{},\"lost\":{},\"out_of_order\":{},\"warmup_skipped\":{},\"min_us\":{:.1},\"mean_us\":{:.1},\"p50_us\":{:.1},\"p90_us\":{:.1},\"p99_us\":{:.1},\"p999_us\":{:.1},\"max_us\":{:.1},\"stddev_us\":{:.1},\"wall_s\":{:.3},\"cpu_s\":{:.3},\"peak_rss_kb\":{}}}",
        workload.name,
        c.first_seq.unwrap_or(0),
        c.last_seq,
        s.count,
        expected,
        expected.saturating_sub(s.count as u64),
        c.out_of_order,
        c.warmup_skipped,
        s.min,
        s.mean,
        s.p50,
        s.p90,
        s.p99,
        s.p999,
        s.max,
        s.stddev,
        started.elapsed().as_secs_f64(),
        cpu,
        peak
    );
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("crom_bench_sub: {e}");
        std::process::exit(1);
    }
}

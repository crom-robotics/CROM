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

//! Publishes a workload at a fixed rate as a CROM component and reports what it sent.
//!
//! `crom_bench_pub --workload image_vga --rate 30 --duration 10 --topic /bench --readers 3`
//!
//! `--cpu N` publishes from the cycles of the component, tied to processor N, instead of a
//! loop of its own: what a component with real time does (and what D-134 places cromd's
//! forwarder next to).

use crom::{Component, Options, Rate, Schedule};
use crom_bench::{now_ns, process_usage, put_seq, Args, Kind, Workload};
use std::time::{Duration, Instant};

fn run() -> Result<(), String> {
    let args = Args::parse(std::env::args().skip(1))?;
    let workload = Workload::parse(&args.text("workload", "blob:64"))?;
    let rate_hz = args.number("rate", 10.0)?;
    let duration = Duration::from_secs_f64(args.number("duration", 10.0)?);
    let topic = args.text("topic", "/bench");
    let readers = args.number("readers", 4.0)? as u32;

    let mut component = Component::new(&args.text("node", "crom_bench_pub")).map_err(|e| e.to_string())?;
    let options = Options { capacity: workload.capacity(), max_readers: readers, ..Options::default() };
    let err = |e: crom::Error| e.to_string();
    let start = Instant::now();
    let mut rate = Rate::new(rate_hz);
    let mut sent = 0u64;
    let cpu = args.text("cpu", "");
    // From cycles tied to a processor: the same messages, sent by the step.
    if !cpu.is_empty() {
        let cpu: usize = cpu.parse().map_err(|_| format!("--cpu: '{cpu}' is not a processor"))?;
        let cycles = (duration.as_secs_f64() * rate_hz).round() as u64;
        let schedule = Schedule::hz(rate_hz)
            .ok_or("--rate: not a rate of cycles")?
            .cpu(cpu)
            .max_cycles(cycles.max(1))
            .handle_signals(false);
        let report = match workload.kind {
            Kind::Image => {
                let mut out = component.connect_out_with(&topic, options).map_err(err)?;
                let mut message = workload.image();
                component
                    .run(schedule, &mut out, |_, out| {
                        put_seq(&mut message.data, sent);
                        message.header.stamp = crom::msg::sensor::Time::from_nanos(now_ns());
                        out.set(&message)?;
                        sent += 1;
                        Ok(())
                    })
                    .map_err(err)?
            }
            Kind::Cloud => {
                let mut out = component.connect_out_with(&topic, options).map_err(err)?;
                let mut message = workload.cloud();
                component
                    .run(schedule, &mut out, |_, out| {
                        put_seq(&mut message.data, sent);
                        message.header.stamp = crom::msg::sensor::Time::from_nanos(now_ns());
                        out.set(&message)?;
                        sent += 1;
                        Ok(())
                    })
                    .map_err(err)?
            }
        };
        let (cpu_s, peak) = process_usage();
        println!(
            "{{\"role\":\"pub\",\"impl\":\"crom\",\"workload\":\"{}\",\"rate\":{},\"sent\":{},\"missed_cycles\":{},\"wall_s\":{:.3},\"cpu_s\":{:.3},\"peak_rss_kb\":{}}}",
            workload.name,
            rate_hz,
            sent,
            report.skipped,
            start.elapsed().as_secs_f64(),
            cpu_s,
            peak
        );
        return Ok(());
    }
    match workload.kind {
        Kind::Image => {
            let mut out = component.connect_out_with(&topic, options).map_err(err)?;
            let mut message = workload.image();
            while start.elapsed() < duration {
                put_seq(&mut message.data, sent);
                message.header.stamp = crom::msg::sensor::Time::from_nanos(now_ns());
                out.set(&message).map_err(err)?;
                sent += 1;
                rate.sleep();
            }
        }
        Kind::Cloud => {
            let mut out = component.connect_out_with(&topic, options).map_err(err)?;
            let mut message = workload.cloud();
            while start.elapsed() < duration {
                put_seq(&mut message.data, sent);
                message.header.stamp = crom::msg::sensor::Time::from_nanos(now_ns());
                out.set(&message).map_err(err)?;
                sent += 1;
                rate.sleep();
            }
        }
    }
    let (cpu, peak) = process_usage();
    println!(
        "{{\"role\":\"pub\",\"impl\":\"crom\",\"workload\":\"{}\",\"rate\":{},\"sent\":{},\"missed_cycles\":{},\"wall_s\":{:.3},\"cpu_s\":{:.3},\"peak_rss_kb\":{}}}",
        workload.name,
        rate_hz,
        sent,
        rate.missed(),
        start.elapsed().as_secs_f64(),
        cpu,
        peak
    );
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("crom_bench_pub: {e}");
        std::process::exit(1);
    }
}

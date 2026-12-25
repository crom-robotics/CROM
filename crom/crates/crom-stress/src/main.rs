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

//! `crom_stress`: the bench that takes CROM to its limits (D-164). Each scenario starts
//! processes in a domain of its own, checks invariants from what they report and what the
//! domain shows, and writes a report. Every scenario is reproducible from its seed.

mod check;
mod dynamics;
mod faults;
mod fleet;
mod jsonl;
mod realtime;
mod roles;
mod scale;
mod soak;
mod watch;
mod wire;
mod worker;

use fleet::{Bench, Level, Scn};
use std::path::{Path, PathBuf};
use std::time::Duration;

/// Where a scenario's domain lives.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Base {
    DevShm,
    // The small tmpfs of `--shm-mount`, full level only.
    ShmMount,
}

struct Scenario {
    name: &'static str,
    dimension: &'static str,
    about: &'static str,
    // Budget in seconds, quick and full.
    budget: (u64, u64),
    base: Base,
    run: fn(&mut Scn) -> Result<(), String>,
}

const SCENARIOS: &[Scenario] = &[
    Scenario {
        name: "many_topics",
        dimension: "scale",
        about: "P processes of T topics, each topic read by R others",
        budget: (60, 1200),
        base: Base::DevShm,
        run: scale::many_topics,
    },
    Scenario {
        name: "max_readers",
        dimension: "scale",
        about: "one topic read up to the limit of its writer, one more refused, a place given back reused",
        budget: (60, 900),
        base: Base::DevShm,
        run: scale::max_readers,
    },
    Scenario {
        name: "big_messages",
        dimension: "scale",
        about: "messages up to a fixed capacity, an elastic output growing, too large refused",
        budget: (90, 1200),
        base: Base::DevShm,
        run: scale::big_messages,
    },
    Scenario {
        name: "many_services",
        dimension: "scale",
        about: "S servers, C clients each, many requests in flight",
        budget: (90, 2400),
        base: Base::DevShm,
        run: scale::many_services,
    },
    Scenario {
        name: "high_rate",
        dimension: "scale",
        about: "one writer flat out and at 10 kHz, several readers: rate and latency",
        budget: (60, 300),
        base: Base::DevShm,
        run: scale::high_rate,
    },
    Scenario {
        name: "kill_writers",
        dimension: "faults",
        about: "writers of big messages killed at random and replaced, readers go on",
        budget: (90, 3600),
        base: Base::DevShm,
        run: faults::kill_writers,
    },
    Scenario {
        name: "kill_readers",
        dimension: "faults",
        about: "readers killed at random, writers never block, places taken back",
        budget: (90, 3600),
        base: Base::DevShm,
        run: faults::kill_readers,
    },
    Scenario {
        name: "kill_daemon",
        dimension: "faults",
        about: "cromd killed and started again while components run",
        budget: (90, 1200),
        base: Base::DevShm,
        run: faults::kill_daemon,
    },
    Scenario {
        name: "exhaustion",
        dimension: "faults",
        about: "processes with few descriptors opening many topics",
        budget: (90, 600),
        base: Base::DevShm,
        run: faults::exhaustion,
    },
    Scenario {
        name: "shm_full",
        dimension: "faults",
        about: "a full /dev/shm (full level, on a small dedicated tmpfs: --shm-mount, sudo)",
        budget: (60, 600),
        base: Base::ShmMount,
        run: faults::shm_full,
    },
    Scenario {
        name: "remap_storm",
        dimension: "dynamics",
        about: "writers move and readers switch topics all the time, asked from inside and outside",
        budget: (90, 1800),
        base: Base::DevShm,
        run: dynamics::remap_storm,
    },
    Scenario {
        name: "churn",
        dimension: "dynamics",
        about: "processes and components born and dying in a loop while others work",
        budget: (90, 3600),
        base: Base::DevShm,
        run: dynamics::churn,
    },
    Scenario {
        name: "lifecycle_100hz",
        dimension: "dynamics",
        about: "life-cycle transitions at 100 Hz through the status page and the services",
        budget: (90, 2400),
        base: Base::DevShm,
        run: dynamics::lifecycle_100hz,
    },
    Scenario {
        name: "reconfigure",
        dimension: "dynamics",
        about: "parameters changed as fast as they are taken, from several processes",
        budget: (60, 1200),
        base: Base::DevShm,
        run: dynamics::reconfigure,
    },
    Scenario {
        name: "mode_storm",
        dimension: "dynamics",
        about: "modes asked faster than they are reached; every component converges",
        budget: (90, 1800),
        base: Base::DevShm,
        run: dynamics::mode_storm,
    },
    Scenario {
        name: "soak",
        dimension: "duration",
        about: "scale and fault workloads mixed for a long time, resources watched (--duration)",
        // Its budget follows its duration (soak::budget).
        budget: (0, 0),
        base: Base::DevShm,
        run: soak::soak,
    },
    Scenario {
        name: "rt_under_load",
        dimension: "real time",
        about: "a real-time chain while stress-ng saturates CPU, memory and I/O, against cyclictest",
        budget: (60, 2400),
        base: Base::DevShm,
        run: realtime::rt_under_load,
    },
    Scenario {
        name: "nonrt_under_load",
        dimension: "real time",
        about: "ordinary cycles under the same load: late cycles counted and bounded, data whole",
        budget: (45, 600),
        base: Base::DevShm,
        run: realtime::nonrt_under_load,
    },
    Scenario {
        name: "rt_churn",
        dimension: "real time",
        about: "a real-time chain under load while processes of its domain die, restart and flood",
        budget: (60, 900),
        base: Base::DevShm,
        run: realtime::rt_churn,
    },
];

const USAGE: &str = "usage:
  crom_stress list
  crom_stress run <scenario|all> [--level quick|full] [--seed N] [--out DIR] [--cromd PATH] [--shm-mount DIR] [--duration SECS|Nm|Nh]
  crom_stress worker <role> <json>   (started by the bench)";

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let code = match args.first().map(String::as_str) {
        Some("list") => {
            for s in SCENARIOS {
                println!("{:15} {:8} {}", s.name, s.dimension, s.about);
            }
            0
        }
        Some("worker") if args.len() == 3 && realtime::ROLES.contains(&args[1].as_str()) => {
            realtime::worker(&args[1], &args[2])
        }
        Some("worker") if args.len() == 3 => worker::main(&args[1], &args[2]),
        Some("run") if args.len() >= 2 => match run(&args[1], &args[2..]) {
            Ok(true) => 0,
            Ok(false) => 1,
            Err(e) => {
                eprintln!("crom_stress: {e}\n{USAGE}");
                2
            }
        },
        _ => {
            eprintln!("{USAGE}");
            2
        }
    };
    std::process::exit(code);
}

// The daemon: given, in the environment, next to this program, or in the PATH.
fn find_cromd(given: Option<PathBuf>) -> Option<PathBuf> {
    if given.is_some() {
        return given;
    }
    if let Some(p) = std::env::var_os("CROM_STRESS_CROMD") {
        return Some(PathBuf::from(p));
    }
    let exe = std::env::current_exe().ok()?;
    if let Some(found) = exe.ancestors().skip(1).map(|d| d.join("cromd")).find(|c| c.is_file()) {
        return Some(found);
    }
    std::env::var_os("PATH")
        .map(|p| std::env::split_paths(&p).map(|d| d.join("cromd")).collect::<Vec<_>>())
        .unwrap_or_default()
        .into_iter()
        .find(|c| c.is_file())
}

fn run(which: &str, rest: &[String]) -> Result<bool, String> {
    let mut level = Level::Quick;
    let mut seed = None;
    let mut out = None;
    let mut cromd = None;
    let mut shm_mount = None;
    let mut it = rest.iter();
    while let Some(flag) = it.next() {
        let mut value = || it.next().cloned().ok_or(format!("{flag} takes a value"));
        match flag.as_str() {
            "--level" => {
                level = match value()?.as_str() {
                    "quick" => Level::Quick,
                    "full" => Level::Full,
                    other => return Err(format!("unknown level {other}")),
                }
            }
            "--seed" => seed = Some(value()?.parse::<u64>().map_err(|e| format!("--seed: {e}"))?),
            "--out" => out = Some(PathBuf::from(value()?)),
            "--cromd" => cromd = Some(PathBuf::from(value()?)),
            "--shm-mount" => shm_mount = Some(PathBuf::from(value()?)),
            "--duration" => soak::set_duration(soak::parse_duration(&value()?)?),
            other => return Err(format!("unknown option {other}")),
        }
    }
    let chosen: Vec<&Scenario> = match which {
        "all" => SCENARIOS.iter().collect(),
        name => vec![SCENARIOS.iter().find(|s| s.name == name).ok_or(format!("no scenario {name}"))?],
    };
    let seed = seed.unwrap_or_else(|| {
        let t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default();
        wire::splitmix(t.as_nanos() as u64) >> 1
    }) & (u64::MAX >> 1);
    let out = match out {
        Some(o) => o,
        None => {
            let home = std::env::var_os("HOME").map(PathBuf::from).unwrap_or_else(|| PathBuf::from("."));
            let t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default();
            home.join(".cache/crom_stress").join(format!("run-{}", t.as_secs()))
        }
    };
    std::fs::create_dir_all(&out).map_err(|e| format!("{}: {e}", out.display()))?;
    let exe = std::env::current_exe().map_err(|e| e.to_string())?;
    let bench = Bench { exe, out: out.clone(), level, seed, cromd: find_cromd(cromd), shm_mount };
    println!("crom_stress: seed {seed}, out {}", out.display());
    let mut results = Vec::new();
    for s in chosen {
        results.push((s.name, run_one(&bench, s)?));
    }
    let mut summary = String::new();
    for (name, ok) in &results {
        let said = match ok {
            Some(true) => "PASS",
            Some(false) => "FAIL",
            None => "UNTESTED",
        };
        summary.push_str(&format!("{name:15} {said}\n"));
    }
    let _ = std::fs::write(out.join("summary.txt"), &summary);
    println!("{summary}seed {seed}; reports in {}", out.display());
    Ok(results.iter().all(|r| r.1 != Some(false)))
}

// Whether its invariants held; `None` when it could not be tried.
fn run_one(bench: &Bench, s: &Scenario) -> Result<Option<bool>, String> {
    let mut budget = Duration::from_secs(if bench.level == Level::Full { s.budget.1 } else { s.budget.0 });
    if s.name == "soak" {
        budget = soak::budget(bench.level);
    }
    let base = match s.base {
        Base::DevShm => PathBuf::from("/dev/shm"),
        Base::ShmMount => {
            // Only at the full level, and only on a small tmpfs of its own: filling the real
            // /dev/shm would hurt the whole machine.
            let why = match (&bench.shm_mount, bench.level) {
                (_, Level::Quick) => Some("full level only".to_string()),
                (None, _) => Some("needs --shm-mount DIR, a small dedicated tmpfs mounted with sudo".to_string()),
                (Some(m), _) => faults::dedicated_tmpfs(m).err(),
            };
            if let Some(why) = why {
                println!("scenario {} : UNTESTED ({why})", s.name);
                return Ok(None);
            }
            bench.shm_mount.clone().unwrap_or_default()
        }
    };
    let mut scn = Scn::new(bench, s.name, budget, Path::new(&base))?;
    let ran = (s.run)(&mut scn);
    Ok(Some(scn.finish(ran)))
}

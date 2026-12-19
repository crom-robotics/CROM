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

//! `cromd`: runs the gateway of a domain.
//!
//! Started by hand or by a service manager, it runs until killed, and takes the domain
//! from a daemon started on demand that came first (it asks it to leave). Started by a
//! component that found none (`--autostarted`), it waits for the router if it is not
//! there yet, and leaves by itself once the domain has had no component, and the tools of
//! `crom` have not looked through it, for a while.
//!
//! Environment: `ROS_DOMAIN_ID` (default 0), `CROM_SHM_DIR` (default
//! `/dev/shm/crom-<uid>-<domain>`), `CROM_ZENOH_ROUTER` (default `tcp/localhost:7447`,
//! where `rmw_zenohd` listens), `CROM_STATS_PERIOD` (seconds between counter reports on
//! stderr; off by default), `CROM_IDLE_EXIT` (seconds without components after which an
//! autostarted daemon leaves; 30 by default), `ZENOH_SESSION_CONFIG_URI` (the Zenoh
//! configuration to start from, as ROS 2 nodes do; by default the one of `crom security
//! enable` while security is on, CROM's own otherwise).

// No panic outside tests (Aud-13): what would be an invariant is written so that it cannot
// fail, or is an error; the few allowed say why (docs/api-rust.md, Panics).
#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::unreachable,
        clippy::todo,
        clippy::unimplemented
    )
)]
use crom::DomainTable as _;
use crom_core::domain::Domain;
use crom_zenoh::session::Config;
use cromd::{in_use, ClockPolicy, Gateway, GatewayConfig, GatewayError};
use std::time::{Duration, Instant};

/// The longest the main thread sleeps between looks at whether it is still used.
const LOOK_AT_MOST: Duration = Duration::from_secs(5);
/// How long a daemon started on purpose keeps taking the domain from those started on demand.
const TAKE_OVER: Duration = Duration::from_secs(20);

// A time in a variable (`30`, `500ms`, `5min`); one that cannot be read is said and not taken.
fn time_var(variable: &str) -> Option<Duration> {
    let text = std::env::var(variable).ok()?;
    let year = Duration::from_secs(365 * 86_400);
    crom_core::units::duration_in(&text, crom_core::units::Bare::Seconds, Duration::from_millis(1), year)
        .map_err(|e| eprintln!("cromd: {variable}: {e}; not taken"))
        .ok()
}

fn main() {
    let usage = "usage: cromd [--autostarted] [--clock auto|system|sim|gazebo[:<world>]] [--time-reference] \
                 [--pretend-clock-offset MS] [--export NAMES] [--import NAMES] [--sealed FILE [--machine M]] [--modes FILE] [--blackbox FILE] [--integrity FILE] [--valid-for FILE] [--restart FILE]";
    let (mut autostarted, mut clock, mut reference, mut pretend) = (false, ClockPolicy::Auto, false, 0i64);
    let mut policy = cromd::policy::Policy::default();
    let (mut sealed, mut machine) = (None, None);
    let mut modes: Option<String> = None;
    let mut blackbox: Option<String> = None;
    let mut integrity: Option<String> = None;
    let mut valid_for: Option<String> = None;
    let mut restart: Option<String> = None;
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut rest = args.iter();
    while let Some(arg) = rest.next() {
        match arg.as_str() {
            "--autostarted" => autostarted = true,
            // The machine the others take their time from (D-27).
            "--time-reference" => reference = true,
            // To try the common time on one computer: what this daemon tells the others its
            // clock says is this many milliseconds off.
            "--pretend-clock-offset" => match rest.next().and_then(|v| v.parse::<i64>().ok()) {
                Some(ms) if ms.abs() <= 10 * 365 * 24 * 3_600_000 => pretend = ms * 1_000_000,
                _ => {
                    eprintln!("cromd: --pretend-clock-offset takes milliseconds ({usage})");
                    std::process::exit(2);
                }
            },
            // What may leave and enter the machine: names separated by commas, with * where
            // anything goes; an empty list lets nothing through.
            which @ ("--export" | "--import") => {
                let list = rest.next().map(|v| cromd::policy::Policy::list(v));
                match list {
                    Some(Ok(names)) if which == "--export" => policy.export = Some(names),
                    Some(Ok(names)) => policy.import = Some(names),
                    Some(Err(e)) => {
                        eprintln!("cromd: {which}: {e}");
                        std::process::exit(2);
                    }
                    None => {
                        eprintln!("cromd: {which} takes names separated by commas ({usage})");
                        std::process::exit(2);
                    }
                }
            }
            // A sealed system (D-48): only what the file has may run in the domain.
            "--sealed" => match rest.next() {
                Some(file) => sealed = Some(file.clone()),
                None => {
                    eprintln!("cromd: --sealed takes the file of the seal ({usage})");
                    std::process::exit(2);
                }
            },
            // The black box of the system (D-109), on from the start.
            "--blackbox" => match rest.next() {
                Some(file) => blackbox = Some(file.clone()),
                None => {
                    eprintln!("cromd: --blackbox takes the file of its settings ({usage})");
                    std::process::exit(2);
                }
            },
            // The components it puts back to work (D-112), from the start.
            "--restart" => match rest.next() {
                Some(file) => restart = Some(file.clone()),
                None => {
                    eprintln!("cromd: --restart takes the file of its components ({usage})");
                    std::process::exit(2);
                }
            },
            // The checked topics of the system (D-110), from the start.
            "--integrity" => match rest.next() {
                Some(file) => integrity = Some(file.clone()),
                None => {
                    eprintln!("cromd: --integrity takes the file of its topics ({usage})");
                    std::process::exit(2);
                }
            },
            // How long the messages of its topics are good for (Aud-8), from the start.
            "--valid-for" => match rest.next() {
                Some(file) => valid_for = Some(file.clone()),
                None => {
                    eprintln!("cromd: --valid-for takes the file of its topics ({usage})");
                    std::process::exit(2);
                }
            },
            // The modes of the system (D-105), kept from the start.
            "--modes" => match rest.next() {
                Some(file) => modes = Some(file.clone()),
                None => {
                    eprintln!("cromd: --modes takes the file of the modes ({usage})");
                    std::process::exit(2);
                }
            },
            "--machine" => match rest.next() {
                Some(m) => machine = Some(m.clone()),
                None => {
                    eprintln!("cromd: --machine takes the name of this machine in the system ({usage})");
                    std::process::exit(2);
                }
            },
            // A robot that must keep its own time whatever publishes /clock (crom deploy).
            "--clock" => match rest.next().map(String::as_str) {
                Some("auto") => clock = ClockPolicy::Auto,
                Some(which) if ClockPolicy::from_pin(which).is_some() => {
                    clock = ClockPolicy::from_pin(which).unwrap_or(ClockPolicy::Auto)
                }
                other => {
                    let given = other.map_or("nothing".to_string(), |o| format!("'{o}'"));
                    eprintln!("cromd: --clock takes auto, system, sim or gazebo[:<world>], not {given} ({usage})");
                    std::process::exit(2);
                }
            },
            other => {
                eprintln!("cromd: unexpected argument '{other}' ({usage})");
                std::process::exit(2);
            }
        }
    }
    // SIGINT and SIGTERM (crom daemon stop, systemd) end it in order: what it announced is
    // withdrawn and what it wrote in the domain is removed. A second signal kills it.
    if let Err(e) = crom_shm::shutdown::install() {
        eprintln!("cromd: cannot handle signals ({e}): a signal will kill it without cleaning up");
    }
    // Zenoh's own warnings and errors (a refused handshake, a port in use) go to stdout.
    if let Err(e) = crom_zenoh::session::init_log() {
        eprintln!("cromd: {e}: Zenoh's warnings and errors will not be shown");
    }
    let domain = match Domain::from_env() {
        Ok(d) => d,
        Err(e) => {
            eprintln!("cromd: {e}");
            std::process::exit(2);
        }
    };
    // A domain of another format of the store, in use: not joined, said (D-114).
    if let Err(e) = domain.ensure_private().and_then(|()| crom::formats::join(&domain)) {
        eprintln!("cromd: {e}");
        std::process::exit(2);
    }
    // Sealed before anything runs; a seal that cannot be put is no reason to run open.
    if let Some(file) = &sealed {
        let put = std::fs::read_to_string(file)
            .map_err(|e| format!("cannot read {file}: {e}"))
            .and_then(|text| crom::sealed::Sealed::parse(&text).map_err(|e| format!("{file}: {e}")))
            .and_then(|s| {
                let m = crom::sealed::machine_for(&s, machine.as_deref()).map_err(|e| format!("{e} with --machine"))?;
                crom::sealed::seal(&domain, &s, &m).map(|()| (s, m))
            });
        match put {
            Ok((s, m)) => {
                eprintln!("cromd: domain sealed as {m} (fingerprint {})", crom::sealed::short(&s.fingerprint()))
            }
            Err(e) => {
                eprintln!("cromd: --sealed: {e}");
                std::process::exit(2);
            }
        }
    } else if machine.is_some() {
        eprintln!("cromd: --machine goes with --sealed ({usage})");
        std::process::exit(2);
    }
    // The black box into the domain before anything runs: on for every process it starts.
    if let Some(file) = &blackbox {
        let put = std::fs::read_to_string(file)
            .map_err(|e| format!("cannot read {file}: {e}"))
            .and_then(|text| crom::blackbox::Settings::decode(&text).map_err(|e| format!("{file}: {e}")))
            .and_then(|s| s.write(&domain).map_err(|e| format!("cannot give it to the domain: {e}")));
        if let Err(e) = put {
            eprintln!("cromd: --blackbox: {e}");
            std::process::exit(2);
        }
    }
    // The restarts into the domain before anything runs: looked after from the first look.
    if let Some(file) = &restart {
        let put = std::fs::read_to_string(file)
            .map_err(|e| format!("cannot read {file}: {e}"))
            .and_then(|text| crom::supervise::Table::decode(&text).map_err(|e| format!("{file}: {e}")))
            .and_then(|t| t.write(&domain).map_err(|e| format!("cannot give it to the domain: {e}")));
        if let Err(e) = put {
            eprintln!("cromd: --restart: {e}");
            std::process::exit(2);
        }
    }
    // The checked topics into the domain before anything runs: every process adds and verifies their check.
    if let Some(file) = &integrity {
        let put = std::fs::read_to_string(file)
            .map_err(|e| format!("cannot read {file}: {e}"))
            .and_then(|text| {
                <crom::integrity::Checked as crom::DomainTable>::decode(&text)
                    .map_err(|e| format!("{file}: integrity: {e}"))
            })
            .and_then(|t| t.write(&domain).map_err(|e| format!("cannot give them to the domain: {e}")));
        if let Err(e) = put {
            eprintln!("cromd: --integrity: {e}");
            std::process::exit(2);
        }
    }
    if let Some(file) = &valid_for {
        let put = std::fs::read_to_string(file)
            .map_err(|e| format!("cannot read {file}: {e}"))
            .and_then(|text| {
                <crom::validity::ValidFor as crom::DomainTable>::decode(&text)
                    .map_err(|e| format!("{file}: valid_for: {e}"))
            })
            .and_then(|t| t.write(&domain).map_err(|e| format!("cannot give them to the domain: {e}")));
        if let Err(e) = put {
            eprintln!("cromd: --valid-for: {e}");
            std::process::exit(2);
        }
    }
    // The modes into the domain before anything runs: kept from the first look.
    if let Some(file) = &modes {
        let put = std::fs::read_to_string(file)
            .map_err(|e| format!("cannot read {file}: {e}"))
            .and_then(|text| crom::modes::Table::decode(&text).map_err(|e| format!("{file}: {e}")))
            .and_then(|t| t.write(&domain).map(|()| t).map_err(|e| format!("cannot give them to the domain: {e}")));
        match put {
            Ok(t) => eprintln!("cromd: modes from {file}: {} of them, starting in {}", t.modes.len(), t.initial),
            Err(e) => {
                eprintln!("cromd: --modes: {e}");
                std::process::exit(2);
            }
        }
    }
    // The configuration file of the secured network, if any, with the router given here over it.
    let security = crom_core::security::session_source();
    let given_router = std::env::var("CROM_ZENOH_ROUTER").ok().filter(|r| !r.is_empty());
    // Not given: the router of this machine if one listens, else the one of the machine
    // this user deployed the domain to last (D-95), so that a robot is seen from the
    // computer it was deployed from without saying where it is.
    let mut written_down = None;
    let given_router = given_router.or_else(|| {
        if crom_core::routers::local_listens() {
            return None;
        }
        let known = crom_core::routers::known(domain.id()).into_iter().next()?;
        written_down = Some(known.machine.clone());
        Some(known.endpoint)
    });
    if let (Some(machine), Some(router)) = (&written_down, &given_router) {
        eprintln!("cromd: no router here: reaching the one of {machine} ({router}), where the domain was deployed");
    }
    let (zenoh, router) = match security.file() {
        None => {
            let router = given_router.unwrap_or_else(|| "tcp/localhost:7447".to_string());
            // A router of another machine (a laptop that watches a robot) is reached as a client.
            (Config::reaching(&router), router)
        }
        Some(file) => {
            let config = Config::new().with_file(&file.to_string_lossy());
            match given_router {
                Some(router) => (config.reaching_from(&router), router),
                None => (config, format!("as {} says", file.display())),
            }
        }
    };
    let mut config = GatewayConfig::new(domain.clone(), zenoh);
    config.router_at = router.clone();
    config.security = Some(security.clone());
    config.policy = policy.clone();
    config.verbose = true;
    config.clock = clock;
    config.time_reference = reference;
    config.pretend_clock_offset_ns = pretend;
    // The clock follows /clock by itself while a node publishes it (crom clock pin to fix it).
    if std::env::var_os("CROM_CLOCK").is_some() {
        eprintln!("cromd: CROM_CLOCK is not used any more: the clock follows /clock while a node publishes it");
    }
    let idle_limit = time_var("CROM_IDLE_EXIT").unwrap_or(Duration::from_secs(30));

    // Started on demand, the router may not be there yet: keep trying while the domain
    // has components. Started by hand, a failure is reported at once.
    let mut idle_since = Instant::now();
    // Started on purpose, it takes the domain from one started on demand (a component or a
    // tool that came first): within a limit, as more may come while it takes it.
    let take_until = Instant::now() + TAKE_OVER;
    let gateway = loop {
        if crom_shm::shutdown::requested() {
            return;
        }
        match Gateway::start(config.clone()) {
            Ok(g) => break g,
            Err(GatewayError::AlreadyRunning) if autostarted => return,
            Err(GatewayError::AlreadyRunning) if Instant::now() < take_until => {
                match crom::daemon::running(&domain, Duration::from_secs(3)) {
                    Ok(Some(other)) if other.autostarted => {
                        let how = crom::daemon::stop(&other, Duration::from_secs(5)).unwrap_or_else(|e| e);
                        eprintln!("cromd: one started on demand served the domain: {how}; taking it");
                    }
                    // Let go meanwhile: try again.
                    Ok(None) => {}
                    Ok(Some(other)) => {
                        eprintln!("cromd: another cromd (pid {}), started on purpose, serves this domain", other.pid);
                        std::process::exit(1);
                    }
                    Err(e) => {
                        eprintln!("cromd: {e}");
                        std::process::exit(1);
                    }
                }
            }
            Err(e) if autostarted => {
                if in_use(&domain, idle_limit) {
                    idle_since = Instant::now();
                } else if idle_since.elapsed() >= idle_limit {
                    return;
                }
                eprintln!("cromd: {e} (router expected at {router}); trying again");
                std::thread::sleep(Duration::from_secs(1));
            }
            Err(e) => {
                eprintln!("cromd: {e} (router expected at {router})");
                std::process::exit(1);
            }
        }
    };
    eprintln!("cromd: domain {} at {}, router {router}", domain.id(), domain.shm_dir().display());
    // Under systemd (Type=notify): it is up now; and, with a watchdog, it says it is alive only
    // while its essential threads answer (Aud-9).
    if let Err(e) = cromd::health::notify("READY=1") {
        eprintln!("cromd: cannot tell systemd it is ready: {e}");
    }
    let watchdog = cromd::health::watchdog();
    if let Some(period) = watchdog {
        eprintln!("cromd: watched by systemd every {period:?}: alive while its threads answer");
    }
    let mut said_stuck: Vec<&'static str> = Vec::new();
    if policy != cromd::policy::Policy::default() {
        eprintln!("cromd: what crosses: {}", policy.describe().trim_end().replace('\n', "; "));
    }
    if security != crom_core::security::SessionSource::Plain {
        eprintln!("cromd: security {}", security.describe());
    }

    // CROM_STATS_PERIOD=<seconds> prints the gateway counters periodically.
    let stats_period = time_var("CROM_STATS_PERIOD");
    let mut last_stats = Instant::now();
    let mut idle_since = Instant::now();
    // Zenoh withdraws our liveliness tokens when the process ends; nothing to clean up.
    // Asleep until asked to stop (D-96); awake only to see whether it is still used (when it
    // started on demand) and for the counters when asked.
    let look_every =
        if autostarted { (idle_limit / 4).clamp(Duration::from_millis(50), LOOK_AT_MOST) } else { LOOK_AT_MOST };
    let look_every = stats_period.map_or(look_every, |p| look_every.min(p));
    // A third of the watchdog: a thread silent for two rounds is still caught in time.
    let look_every = watchdog.map_or(look_every, |w| look_every.min(w / 3));
    loop {
        crom_shm::shutdown::wait(look_every);
        if crom_shm::shutdown::requested() {
            eprintln!("cromd: asked to stop: leaving");
            let _ = cromd::health::notify("STOPPING=1");
            drop(gateway);
            return;
        }
        if watchdog.is_some() {
            let mut stuck = cromd::health::of_process().round();
            // The thread of the lifelines beats in shared memory on its own.
            if crom_shm::lifeline::WatchView::open(domain.shm_dir()).is_some_and(|view| !view.fresh()) {
                stuck.push("lifelines");
            }
            if stuck.is_empty() {
                if let Err(e) = cromd::health::notify("WATCHDOG=1") {
                    eprintln!("cromd: cannot tell systemd it is alive: {e}");
                }
                said_stuck.clear();
            } else if stuck != said_stuck {
                eprintln!(
                    "cromd: its threads {} stopped answering: systemd is not told it is alive, and starts it again",
                    stuck.join(", ")
                );
                said_stuck = stuck;
            }
        }
        if stats_period.is_some_and(|p| last_stats.elapsed() >= p) {
            eprintln!("cromd: {:?}", gateway.stats());
            last_stats = Instant::now();
        }
        if autostarted {
            if in_use(&domain, idle_limit) {
                idle_since = Instant::now();
            } else if idle_since.elapsed() >= idle_limit {
                eprintln!("cromd: no components for {idle_limit:?}: leaving");
                // Dropping the gateway withdraws everything and releases the domain.
                drop(gateway);
                return;
            }
        }
    }
}

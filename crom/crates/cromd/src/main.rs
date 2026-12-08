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
//! Started by hand or by a service manager, it runs until killed. Started by a
//! component that found none (`--autostarted`), it waits for the router if it is not
//! there yet, and leaves by itself once the domain has had no component for a while.
//!
//! Environment: `ROS_DOMAIN_ID` (default 0), `CROM_SHM_DIR` (default
//! `/dev/shm/crom-<uid>-<domain>`), `CROM_ZENOH_ROUTER` (default `tcp/localhost:7447`,
//! where `rmw_zenohd` listens), `CROM_STATS_PERIOD` (seconds between counter reports on
//! stderr; off by default), `CROM_IDLE_EXIT` (seconds without components after which an
//! autostarted daemon leaves; 30 by default).

use crom_core::domain::Domain;
use crom_zenoh::session::Config;
use cromd::{live_endpoints, Gateway, GatewayConfig, GatewayError};
use std::time::{Duration, Instant};

const TICK: Duration = Duration::from_millis(250);

fn seconds(variable: &str) -> Option<f64> {
    std::env::var(variable).ok().and_then(|v| v.parse::<f64>().ok()).filter(|p| p.is_finite() && *p > 0.0)
}

fn main() {
    let autostarted = match std::env::args().skip(1).collect::<Vec<_>>().as_slice() {
        [] => false,
        [flag] if flag == "--autostarted" => true,
        other => {
            eprintln!("cromd: unexpected arguments {other:?} (usage: cromd [--autostarted])");
            std::process::exit(2);
        }
    };
    let domain = match Domain::from_env() {
        Ok(d) => d,
        Err(e) => {
            eprintln!("cromd: {e}");
            std::process::exit(2);
        }
    };
    let router = std::env::var("CROM_ZENOH_ROUTER").unwrap_or_else(|_| "tcp/localhost:7447".to_string());
    let mut config = GatewayConfig::new(domain.clone(), Config::ros_peer(&router));
    config.verbose = true;
    // CROM_CLOCK=sim: time is what /clock says, for every component of the domain.
    config.sim_time = match std::env::var("CROM_CLOCK").ok().as_deref() {
        None | Some("") | Some("system") => false,
        Some("sim") => true,
        Some(other) => {
            eprintln!("cromd: CROM_CLOCK is 'system' or 'sim', not '{other}'");
            std::process::exit(2);
        }
    };
    let idle_limit = Duration::from_secs_f64(seconds("CROM_IDLE_EXIT").unwrap_or(30.0));

    // Started on demand, the router may not be there yet: keep trying while the domain
    // has components. Started by hand, a failure is reported at once.
    let mut idle_since = Instant::now();
    let gateway = loop {
        match Gateway::start(config.clone()) {
            Ok(g) => break g,
            Err(GatewayError::AlreadyRunning) if autostarted => return,
            Err(e) if autostarted => {
                if live_endpoints(&domain) > 0 {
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
    let clock = if config.sim_time { "sim" } else { "system" };
    eprintln!("cromd: domain {} at {}, router {router}, clock {clock}", domain.id(), domain.shm_dir().display());
    // Said where the components look: one that asks for another clock is told (it joined late).
    if let Err(e) = std::fs::write(domain.daemon_clock(), format!("{clock}\n")) {
        eprintln!("cromd: cannot say which clock it keeps: {e}");
    }

    // CROM_STATS_PERIOD=<seconds> prints the gateway counters periodically.
    let stats_period = seconds("CROM_STATS_PERIOD").map(Duration::from_secs_f64);
    let mut last_stats = Instant::now();
    let mut idle_since = Instant::now();
    // Zenoh withdraws our liveliness tokens when the process ends; nothing to clean up.
    loop {
        std::thread::sleep(TICK);
        if stats_period.is_some_and(|p| last_stats.elapsed() >= p) {
            eprintln!("cromd: {:?}", gateway.stats());
            last_stats = Instant::now();
        }
        if autostarted {
            if live_endpoints(&domain) > 0 {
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

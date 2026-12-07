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

//! `cromd`: runs the gateway until killed.
//!
//! Environment: `ROS_DOMAIN_ID` (default 0), `CROM_SHM_DIR` (default
//! `/dev/shm/crom-<domain>`), `CROM_ZENOH_ROUTER` (default `tcp/localhost:7447`,
//! where `rmw_zenohd` listens), `CROM_STATS_PERIOD` (seconds between counter
//! reports on stderr; off by default).

use crom_core::domain::Domain;
use crom_zenoh::session::Config;
use cromd::{Gateway, GatewayConfig};

fn main() {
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
    let gateway = match Gateway::start(config) {
        Ok(g) => g,
        Err(e) => {
            eprintln!("cromd: {e} (router expected at {router})");
            std::process::exit(1);
        }
    };
    eprintln!("cromd: domain {} at {}, router {router}", domain.id(), domain.shm_dir().display());
    // CROM_STATS_PERIOD=<seconds> prints the gateway counters periodically.
    let period = std::env::var("CROM_STATS_PERIOD").ok().and_then(|v| v.parse::<f64>().ok()).filter(|p| *p > 0.0);
    // Zenoh withdraws our liveliness tokens when the process ends; nothing to clean up.
    loop {
        match period {
            Some(p) => {
                std::thread::sleep(std::time::Duration::from_secs_f64(p));
                eprintln!("cromd: {:?}", gateway.stats());
            }
            None => std::thread::park(),
        }
    }
}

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
//! there yet, and leaves by itself once, for a while, the domain has had no component, no
//! tool has looked through it (a lease of `crom` or Crom Manager) and no daemon of another
//! machine of the domain is there (D-191).
//!
//! Environment: `ROS_DOMAIN_ID` (default 0), `CROM_SHM_DIR` (default
//! `/dev/shm/crom-<uid>-<domain>`), `CROM_ZENOH_ROUTER` (default `tcp/localhost:7447`,
//! where `rmw_zenohd` listens), `CROM_STATS_PERIOD` (seconds between counter reports on
//! stderr; off by default), `CROM_IDLE_EXIT` (seconds without components, tools that look
//! outside or daemons of other machines after which an autostarted daemon leaves; 30 by
//! default), `ZENOH_SESSION_CONFIG_URI` (the Zenoh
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

const USAGE: &str = "usage: cromd [--autostarted] [--clock auto|system|sim|gazebo[:<world>]] [--time-reference] [--no-realtime] \
                     [--pretend-clock-offset MS] [--export NAMES] [--import NAMES] [--sealed FILE [--machine M]] [--modes FILE] [--blackbox FILE] [--integrity FILE] [--valid-for FILE] [--restart FILE]";

/// What cromd is asked to do, from its arguments.
#[derive(Debug, Default, PartialEq)]
struct Args {
    /// Started by a component that found none: it leaves when the domain is idle.
    autostarted: bool,
    /// A robot that must keep its own time whatever publishes /clock (crom deploy).
    clock: Option<ClockPolicy>,
    /// The machine the others take their time from (D-27).
    reference: bool,
    /// Its way in and out of ROS 2 with ordinary scheduling, not real time (D-193).
    no_realtime: bool,
    /// To try the common time on one computer: how far off it says its clock is, in ns.
    pretend_ns: i64,
    /// What may leave and enter the machine.
    policy: cromd::policy::Policy,
    /// A sealed system (D-48), and the machine of it this one is.
    sealed: Option<String>,
    machine: Option<String>,
    /// The tables it gives the domain before anything runs.
    blackbox: Option<String>,
    restart: Option<String>,
    integrity: Option<String>,
    valid_for: Option<String>,
    modes: Option<String>,
}

impl Args {
    // The value a flag takes, and what it is, for the error when it is missing.
    fn slot(&mut self, flag: &str) -> Option<(&mut Option<String>, &'static str)> {
        Some(match flag {
            "--sealed" => (&mut self.sealed, "the file of the seal"),
            "--machine" => (&mut self.machine, "the name of this machine in the system"),
            "--blackbox" => (&mut self.blackbox, "the file of its settings"),
            "--restart" => (&mut self.restart, "the file of its components"),
            "--integrity" => (&mut self.integrity, "the file of its topics"),
            "--valid-for" => (&mut self.valid_for, "the file of its topics"),
            "--modes" => (&mut self.modes, "the file of the modes"),
            _ => return None,
        })
    }
}

/// Its arguments read; why not, said as cromd says it.
fn parse(args: &[String]) -> Result<Args, String> {
    let mut a = Args::default();
    let mut rest = args.iter();
    while let Some(arg) = rest.next() {
        match arg.as_str() {
            "--autostarted" => a.autostarted = true,
            "--time-reference" => a.reference = true,
            "--no-realtime" => a.no_realtime = true,
            "--pretend-clock-offset" => match rest.next().and_then(|v| v.parse::<i64>().ok()) {
                Some(ms) if ms.abs() <= 10 * 365 * 24 * 3_600_000 => a.pretend_ns = ms * 1_000_000,
                _ => return Err(format!("--pretend-clock-offset takes milliseconds, ten years at most ({USAGE})")),
            },
            // Names separated by commas, with * where anything goes; an empty list lets nothing through.
            which @ ("--export" | "--import") => {
                let names = rest.next().ok_or_else(|| format!("{which} takes names separated by commas ({USAGE})"))?;
                let names = cromd::policy::Policy::list(names).map_err(|e| format!("{which}: {e}"))?;
                *(if which == "--export" { &mut a.policy.export } else { &mut a.policy.import }) = Some(names);
            }
            "--clock" => match rest.next().map(String::as_str) {
                Some("auto") => a.clock = Some(ClockPolicy::Auto),
                Some(which) if ClockPolicy::from_pin(which).is_some() => a.clock = ClockPolicy::from_pin(which),
                other => {
                    let given = other.map_or("nothing".to_string(), |o| format!("'{o}'"));
                    return Err(format!("--clock takes auto, system, sim or gazebo[:<world>], not {given} ({USAGE})"));
                }
            },
            flag => match a.slot(flag) {
                Some((slot, what)) => {
                    *slot = Some(rest.next().ok_or_else(|| format!("{flag} takes {what} ({USAGE})"))?.clone())
                }
                None => return Err(format!("unexpected argument '{flag}' ({USAGE})")),
            },
        }
    }
    if a.machine.is_some() && a.sealed.is_none() {
        return Err(format!("--machine goes with --sealed ({USAGE})"));
    }
    Ok(a)
}

// The table of `file` given to `domain`; why not, after its flag.
fn give<T: crom::DomainTable>(domain: &Domain, flag: &str, file: &Option<String>) -> Result<Option<T>, String> {
    let Some(file) = file else { return Ok(None) };
    let put = || {
        let text = std::fs::read_to_string(file).map_err(|e| format!("cannot read {file}: {e}"))?;
        let table = T::decode(&text).map_err(|e| format!("{file}: {}: {e}", T::KIND))?;
        table.write(domain).map_err(|e| format!("cannot give it to the domain: {e}"))?;
        Ok(table)
    };
    put().map(Some).map_err(|e: String| format!("{flag}: {e}"))
}

/// The tables of the arguments given to `domain`, before anything runs: on (the black
/// box), looked after (restarts, modes) and checked (integrity, valid_for) from the
/// first look. What it says of them; why not.
fn give_tables(domain: &Domain, a: &Args) -> Result<Vec<String>, String> {
    let mut said = Vec::new();
    give::<crom::blackbox::Settings>(domain, "--blackbox", &a.blackbox)?;
    give::<crom::supervise::Table>(domain, "--restart", &a.restart)?;
    give::<crom::integrity::Checked>(domain, "--integrity", &a.integrity)?;
    give::<crom::validity::ValidFor>(domain, "--valid-for", &a.valid_for)?;
    if let (Some(t), Some(file)) = (give::<crom::modes::Table>(domain, "--modes", &a.modes)?, &a.modes) {
        said.push(format!("modes from {file}: {} of them, starting in {}", t.modes.len(), t.initial));
    }
    Ok(said)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let args = parse(&args).unwrap_or_else(|e| {
        eprintln!("cromd: {e}");
        std::process::exit(2);
    });
    let (autostarted, reference, pretend) = (args.autostarted, args.reference, args.pretend_ns);
    let clock = args.clock.clone().unwrap_or(ClockPolicy::Auto);
    let policy = args.policy.clone();
    // SIGINT and SIGTERM (crom daemon stop, systemd) end it in order: what it announced is
    // withdrawn and what it wrote in the domain is removed. A signal given again later kills it.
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
    if let Some(file) = &args.sealed {
        let put = std::fs::read_to_string(file)
            .map_err(|e| format!("cannot read {file}: {e}"))
            .and_then(|text| crom::sealed::Sealed::parse(&text).map_err(|e| format!("{file}: {e}")))
            .and_then(|s| {
                let m = crom::sealed::machine_for(&s, args.machine.as_deref())
                    .map_err(|e| format!("{e} with --machine"))?;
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
    }
    match give_tables(&domain, &args) {
        Ok(said) => said.iter().for_each(|s| eprintln!("cromd: {s}")),
        Err(e) => {
            eprintln!("cromd: {e}");
            std::process::exit(2);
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
    config.observer = autostarted;
    config.realtime = !args.no_realtime;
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
            eprintln!("cromd: at {} ns: {:?}", crom_shm::system_now_ns(), gateway.stats());
            last_stats = Instant::now();
        }
        if autostarted {
            if in_use(&domain, idle_limit) || gateway.others_live() {
                idle_since = Instant::now();
            } else if idle_since.elapsed() >= idle_limit {
                eprintln!("cromd: no components, tools or other daemons for {idle_limit:?}: leaving");
                // Dropping the gateway withdraws everything and releases the domain.
                drop(gateway);
                return;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crom::DomainTable;
    use std::path::PathBuf;

    fn args(text: &str) -> Vec<String> {
        text.split_whitespace().map(str::to_string).collect()
    }

    fn refused(text: &str, why: &str) {
        match parse(&args(text)) {
            Err(e) => assert!(e.contains(why), "{text}: {e}"),
            Ok(a) => panic!("{text}: taken as {a:?}"),
        }
    }

    #[test]
    fn nothing_given_is_the_daemon_of_every_day() {
        let a = parse(&[]).unwrap();
        assert_eq!(a, Args::default());
        assert_eq!(a.clock, None, "auto unless said");
    }

    #[test]
    fn every_flag_is_taken() {
        let a = parse(&args(
            "--autostarted --time-reference --no-realtime --pretend-clock-offset -250 --export /odom,/map* --import , \
             --sealed s.seal --machine robot --blackbox b --restart r --integrity i --valid-for v --modes m \
             --clock gazebo:depot",
        ))
        .unwrap();
        assert!(a.autostarted && a.reference && a.no_realtime);
        assert_eq!(a.pretend_ns, -250_000_000);
        assert_eq!(a.policy.export, Some(vec!["/odom".to_string(), "/map*".to_string()]));
        assert_eq!(a.policy.import, Some(vec![]), "an empty list lets nothing in");
        assert_eq!(a.clock, Some(ClockPolicy::Gazebo("depot".into())));
        let files = [&a.sealed, &a.machine, &a.blackbox, &a.restart, &a.integrity, &a.valid_for, &a.modes];
        let files: Vec<_> = files.iter().map(|f| f.as_deref().unwrap()).collect();
        assert_eq!(files, ["s.seal", "robot", "b", "r", "i", "v", "m"]);
        // Every clock, the last said wins.
        for (given, clock) in [
            ("auto", ClockPolicy::Auto),
            ("system", ClockPolicy::System),
            ("sim", ClockPolicy::Sim),
            ("gazebo", ClockPolicy::Gazebo("default".into())),
        ] {
            let a = parse(&args(&format!("--clock sim --clock {given}"))).unwrap();
            assert_eq!(a.clock, Some(clock), "{given}");
        }
        // Ten years off, the most; on either side.
        let ten_years = 10 * 365 * 24 * 3_600_000i64;
        for ms in [ten_years, -ten_years, 0] {
            assert_eq!(parse(&args(&format!("--pretend-clock-offset {ms}"))).unwrap().pretend_ns, ms * 1_000_000);
        }
    }

    #[test]
    fn what_it_cannot_take_is_said_with_how_to_say_it() {
        for flag in ["--sealed", "--blackbox", "--restart", "--integrity", "--valid-for", "--modes"] {
            refused(flag, &format!("{flag} takes the file of"));
        }
        refused("--sealed s --machine", "--machine takes the name of this machine");
        refused("--machine robot", "--machine goes with --sealed");
        refused("--clock", "--clock takes auto, system, sim or gazebo[:<world>], not nothing");
        refused("--clock moon", "not 'moon'");
        refused("--clock gazebo:a/b", "not 'gazebo:a/b'");
        refused("--pretend-clock-offset", "--pretend-clock-offset takes milliseconds");
        refused("--pretend-clock-offset soon", "--pretend-clock-offset takes milliseconds");
        refused(&format!("--pretend-clock-offset {}", 10 * 365 * 24 * 3_600_000i64 + 1), "ten years at most");
        refused("--pretend-clock-offset 99999999999999999999", "takes milliseconds");
        refused("--export", "--export takes names separated by commas");
        refused("--import", "--import takes names separated by commas");
        refused("--export odom", "--export: 'odom' is not a name from the root");
        refused("--import /a,/b;c", "--import: '/b;c'");
        refused("--bogus", "unexpected argument '--bogus'");
        refused("--autostarted extra", "unexpected argument 'extra'");
        // A flag's value is never read as a flag: the next one is its value.
        assert_eq!(parse(&args("--modes --restart")).unwrap().modes.as_deref(), Some("--restart"));
    }

    struct Place {
        dir: PathBuf,
        domain: Domain,
    }

    impl Place {
        fn new(name: &str) -> Self {
            let dir = PathBuf::from(format!("/dev/shm/crom-cromd-args-{name}-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();
            let domain = Domain::with_dir(9, dir.join("domain")).unwrap();
            Place { dir, domain }
        }

        fn file(&self, name: &str, text: &str) -> Option<String> {
            let path = self.dir.join(name);
            std::fs::write(&path, text).unwrap();
            Some(path.display().to_string())
        }
    }

    impl Drop for Place {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.dir);
        }
    }

    const MODES: &str = "mode\tnominal\nmode\tsafe_stop\n";

    #[test]
    fn its_tables_go_to_the_domain_before_anything_runs() {
        let p = Place::new("given");
        // None given: none written, nothing said.
        assert!(give_tables(&p.domain, &Args::default()).unwrap().is_empty());
        assert_eq!(crom::modes::Table::read(&p.domain).unwrap(), None);
        let checked = crom::integrity::Checked(vec!["/odom".into()]);
        let valid = crom::validity::ValidFor([("/scan".to_string(), Duration::from_millis(200))].into());
        let a = Args {
            blackbox: p.file("b", &crom::blackbox::Settings::default().encode()),
            restart: p.file("r", &crom::supervise::Table::default().encode()),
            integrity: p.file("i", &checked.encode()),
            valid_for: p.file("v", &valid.encode()),
            modes: p.file("m", MODES),
            ..Args::default()
        };
        let said = give_tables(&p.domain, &a).unwrap();
        assert_eq!(said.len(), 1);
        assert!(said[0].contains("2 of them, starting in nominal"), "{said:?}");
        assert_eq!(crom::integrity::Checked::read(&p.domain).unwrap(), Some(checked));
        assert_eq!(crom::validity::ValidFor::read(&p.domain).unwrap(), Some(valid));
        assert_eq!(crom::modes::Table::read(&p.domain).unwrap().map(|t| t.initial), Some("nominal".into()));
        assert!(crom::supervise::Table::read(&p.domain).unwrap().is_some());
        assert!(crom::blackbox::Settings::read(&p.domain).unwrap().is_some());
    }

    #[test]
    fn a_table_that_cannot_be_given_is_said_with_its_flag_and_file() {
        let p = Place::new("refused");
        let missing = Some(p.dir.join("nowhere").display().to_string());
        let a = Args { modes: missing.clone(), ..Args::default() };
        let e = give_tables(&p.domain, &a).unwrap_err();
        assert!(e.starts_with("--modes: cannot read") && e.contains("nowhere"), "{e}");
        // One that does not read: its flag, its file and its kind; those before it are given.
        let a = Args {
            integrity: p.file("i", &crom::integrity::Checked(vec!["/odom".into()]).encode()),
            valid_for: p.file("v", "not a table"),
            modes: p.file("m", MODES),
            ..Args::default()
        };
        let e = give_tables(&p.domain, &a).unwrap_err();
        assert!(e.starts_with("--valid-for: ") && e.contains("/v: valid_for: "), "{e}");
        assert!(crom::integrity::Checked::read(&p.domain).unwrap().is_some());
        assert_eq!(crom::modes::Table::read(&p.domain).unwrap(), None, "nothing after it");
        // Each flag says its own name.
        for (flag, a) in [
            ("--blackbox", Args { blackbox: missing.clone(), ..Args::default() }),
            ("--restart", Args { restart: missing.clone(), ..Args::default() }),
            ("--integrity", Args { integrity: missing.clone(), ..Args::default() }),
            ("--modes", Args { modes: p.file("bad", "mode\n"), ..Args::default() }),
        ] {
            let e = give_tables(&p.domain, &a).unwrap_err();
            assert!(e.starts_with(&format!("{flag}: ")), "{e}");
        }
        // A domain it cannot write to: said, not taken as given.
        let blocked = Domain::with_dir(9, p.dir.join("b").join("domain")).unwrap();
        std::fs::write(p.dir.join("b"), "a file where its directory would be").unwrap();
        let a = Args { modes: p.file("m2", MODES), ..Args::default() };
        let e = give_tables(&blocked, &a).unwrap_err();
        assert!(e.starts_with("--modes: cannot give it to the domain"), "{e}");
    }
}

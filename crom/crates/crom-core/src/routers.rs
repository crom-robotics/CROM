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

//! The routers of the machines this user deployed to (D-95): `crom deploy` writes them
//! down, and a daemon of this computer with no router of its own reaches them, so that a
//! robot is seen from where it was deployed without saying where it is.
//!
//! One line per machine: `<domain> <endpoint> <machine>`, in
//! `$CROM_ROUTERS_FILE`, else `$XDG_CONFIG_HOME/crom/routers`, else `~/.config/crom/routers`.

use std::path::PathBuf;

/// A router written down: of which domain, where, and the machine it is on.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KnownRouter {
    /// ROS_DOMAIN_ID of the system deployed there.
    pub domain: u32,
    /// Zenoh endpoint: `tcp/<host>:7447`, or `tls/...` for a secured network.
    pub endpoint: String,
    /// The name of the machine in its `crom.system.yaml`.
    pub machine: String,
}

/// Where the routers are written down.
pub fn file() -> Option<PathBuf> {
    let var = |k: &str| std::env::var_os(k).filter(|v| !v.is_empty()).map(PathBuf::from);
    if let Some(f) = var("CROM_ROUTERS_FILE") {
        return Some(f);
    }
    let config = var("XDG_CONFIG_HOME").or_else(|| var("HOME").map(|h| h.join(".config")))?;
    Some(config.join("crom").join("routers"))
}

/// Reads what a file of routers says; lines that do not read are left out.
pub fn parse(text: &str) -> Vec<KnownRouter> {
    text.lines()
        .filter_map(|line| {
            let mut w = line.split_whitespace();
            let (domain, endpoint, machine) = (w.next()?.parse().ok()?, w.next()?, w.next()?);
            if w.next().is_some() || !endpoint.contains('/') {
                return None;
            }
            Some(KnownRouter { domain, endpoint: endpoint.to_string(), machine: machine.to_string() })
        })
        .collect()
}

/// The routers written down for `domain`, latest first.
pub fn known(domain: u32) -> Vec<KnownRouter> {
    let text = file().and_then(|f| std::fs::read_to_string(f).ok()).unwrap_or_default();
    let mut all: Vec<KnownRouter> = parse(&text).into_iter().filter(|r| r.domain == domain).collect();
    all.reverse();
    all
}

/// Writes down the router of `machine` (replacing what was said of it before).
pub fn remember(router: &KnownRouter) -> std::io::Result<()> {
    let path = file().ok_or_else(|| std::io::Error::other("no HOME to keep the routers in"))?;
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    // Read and written under one lock: two deploys at once never lose a router.
    crom_shm::files::update_atomic(&path, crom_shm::files::Durable::No, |old| {
        let text = old.map(String::from_utf8_lossy).unwrap_or_default();
        let mut lines: Vec<String> = parse(&text)
            .into_iter()
            .filter(|r| r.machine != router.machine)
            .map(|r| format!("{} {} {}", r.domain, r.endpoint, r.machine))
            .collect();
        lines.push(format!("{} {} {}", router.domain, router.endpoint, router.machine));
        (lines.join("\n") + "\n").into_bytes()
    })
}

/// Whether a router listens on this machine, where ROS 2 nodes look for it.
pub fn local_listens() -> bool {
    let at = std::net::SocketAddr::from(([127, 0, 0, 1], 7447));
    std::net::TcpStream::connect_timeout(&at, std::time::Duration::from_millis(300)).is_ok()
}

/// Every router written down, latest last.
pub fn all() -> Vec<KnownRouter> {
    parse(&file().and_then(|f| std::fs::read_to_string(f).ok()).unwrap_or_default())
}

/// What a terminal of this computer is pointed at (D-97).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Reach {
    /// The router of this computer, in `domain`.
    Local {
        /// Its ROS_DOMAIN_ID.
        domain: u32,
    },
    /// The router of a machine deployed to.
    Machine(KnownRouter),
}

/// Which router a terminal reaches: that of `machine` if given (written down by `crom
/// deploy`, of whichever domain), else the one of this computer if it listens (`local`),
/// else the last deployed to of `domain`; with nothing written down, this computer. The
/// rule of `cromd` (D-95). `known` is every router written down, latest last.
pub fn choose(machine: Option<&str>, domain: u32, local: bool, known: &[KnownRouter]) -> Result<Reach, String> {
    match machine {
        Some(name) => known.iter().rev().find(|r| r.machine == name).cloned().map(Reach::Machine).ok_or_else(|| {
            let mut names: Vec<&str> = known.iter().map(|r| r.machine.as_str()).collect();
            names.sort_unstable();
            names.dedup();
            if names.is_empty() {
                format!("no machine called {name}: none was deployed to from here (crom deploy writes them down)")
            } else {
                format!("no machine called {name} (deployed to from here: {})", names.join(", "))
            }
        }),
        None if local => Ok(Reach::Local { domain }),
        None => {
            Ok(known.iter().rev().find(|r| r.domain == domain).cloned().map_or(Reach::Local { domain }, Reach::Machine))
        }
    }
}

/// How far ahead of this machine's clock Zenoh takes the stamps of another one: uhlc rejects
/// (and stamps again, logging an error for each message) what is more than 500 ms ahead by
/// default, and it is read only from the environment. Machines of a domain may have any clock
/// (D-197): 100 years, below the most uhlc takes (2^32 s).
pub const CLOCK_DELTA_VARIABLE: &str = "UHLC_MAX_DELTA_MS";
/// See [`CLOCK_DELTA_VARIABLE`].
pub const CLOCK_DELTA_MS: &str = "3155760000000";

/// The value of [`CLOCK_DELTA_VARIABLE`] for a process: the one it was given, else CROM's.
pub fn clock_delta() -> String {
    std::env::var(CLOCK_DELTA_VARIABLE).unwrap_or_else(|_| CLOCK_DELTA_MS.to_string())
}

/// The variables a ROS 2 program needs to see what `reach` reaches, in order: a value, or
/// `None` to remove one the terminal may have. `session` is the secured session of this
/// computer (`crom security`), if any; `rust_log`, what the terminal says already.
pub fn environment(
    reach: &Reach,
    session: Option<&std::path::Path>,
    rust_log: Option<&str>,
) -> Result<Vec<(String, Option<String>)>, String> {
    let (domain, endpoint) = match reach {
        Reach::Local { domain } => (*domain, None),
        Reach::Machine(r) => (r.domain, Some(r.endpoint.as_str())),
    };
    let secured = endpoint.map_or(session.is_some(), |e| e.starts_with("tls/"));
    let mut out = vec![
        ("ROS_DOMAIN_ID".to_string(), Some(domain.to_string())),
        ("RMW_IMPLEMENTATION".to_string(), Some("rmw_zenoh_cpp".to_string())),
        ("ZENOH_CONFIG_OVERRIDE".to_string(), endpoint.map(|e| format!("connect/endpoints=[\"{e}\"];mode=\"client\""))),
        (CLOCK_DELTA_VARIABLE.to_string(), Some(clock_delta())),
    ];
    if secured {
        let Some(session) = session else {
            let (machine, at) = match reach {
                Reach::Machine(r) => (r.machine.as_str(), r.endpoint.as_str()),
                Reach::Local { .. } => ("this computer", "here"),
            };
            return Err(format!(
                "the router of {machine} is secured ({at}): this computer needs a certificate of the same \
                 authority (crom security enable)"
            ));
        };
        out.push((crate::security::SESSION_VARIABLE.to_string(), Some(session.display().to_string())));
        // Hides only the expected notice about TLS names (crom security says why).
        let log = rust_log.map_or("warn,zenoh_link_tls::utils=error".to_string(), str::to_string);
        out.push(("RUST_LOG".to_string(), Some(log)));
    } else {
        out.push((crate::security::SESSION_VARIABLE.to_string(), None));
    }
    Ok(out)
}

// What the command line of a ROS 2 daemon (`ros2 daemon`, of ros2cli) has.
const ROS2_DAEMON: &[u8] = b"ros2cli.daemon.daemonize";

/// The domain of a ROS 2 daemon, from its command line (`/proc/<pid>/cmdline`: words ended
/// by NUL); `None` for any other process.
#[must_use]
pub fn ros2_daemon_domain(cmdline: &[u8]) -> Option<u32> {
    let words: Vec<&[u8]> = cmdline.split(|b| *b == 0).collect();
    if !words.iter().any(|w| w.windows(ROS2_DAEMON.len()).any(|part| part == ROS2_DAEMON)) {
        return None;
    }
    let at = words.iter().position(|w| *w == b"--ros-domain-id")?;
    std::str::from_utf8(words.get(at + 1)?).ok()?.parse().ok()
}

// The value of `name` in an environment as `/proc/<pid>/environ` has it: `NAME=value` ended by NUL.
fn environ_value(environ: &[u8], name: &str) -> Option<String> {
    environ.split(|b| *b == 0).find_map(|entry| {
        entry.strip_prefix(name.as_bytes())?.strip_prefix(b"=").map(|v| String::from_utf8_lossy(v).into_owned())
    })
}

/// Whether a process with `environ` sees what `wanted` (the variables of [`environment`])
/// says: each variable that decides what a ROS 2 program sees has the same value, or is
/// missing where `wanted` removes it. `RUST_LOG` and the clock delta of Zenoh do not decide it:
/// they do not change what it reaches.
#[must_use]
pub fn sees_as(environ: &[u8], wanted: &[(String, Option<String>)]) -> bool {
    wanted
        .iter()
        .filter(|(name, _)| name != "RUST_LOG" && name != CLOCK_DELTA_VARIABLE)
        .all(|(name, value)| environ_value(environ, name).as_deref() == value.as_deref())
}

/// The variables of `wanted` as this process has them now: what a terminal goes back to.
#[must_use]
pub fn as_now(wanted: &[(String, Option<String>)]) -> Vec<(String, Option<String>)> {
    wanted.iter().map(|(name, _)| (name.clone(), std::env::var(name).ok())).collect()
}

/// Ends the ROS 2 daemons of this user in `domain` that see otherwise than `wanted`, and
/// says how many. `ros2 topic list` asks the daemon of its domain and RMW, so one started
/// from another terminal answers for another router; the next `ros2` command starts one
/// that sees as it does (D-97). Another user's daemon is left alone: its environment
/// cannot be read.
pub fn retire_ros2_daemons(domain: u32, wanted: &[(String, Option<String>)]) -> usize {
    let Ok(entries) = std::fs::read_dir("/proc") else { return 0 };
    let mut ended = 0;
    for entry in entries.flatten() {
        let Some(pid) = entry.file_name().to_str().and_then(|n| n.parse::<u32>().ok()) else { continue };
        let Ok(cmdline) = std::fs::read(format!("/proc/{pid}/cmdline")) else { continue };
        if ros2_daemon_domain(&cmdline) != Some(domain) {
            continue;
        }
        let Some(process) = crom_shm::Identity::of(pid) else { continue };
        let Ok(environ) = std::fs::read(format!("/proc/{pid}/environ")) else { continue };
        if sees_as(&environ, wanted) {
            continue;
        }
        if crom_shm::shutdown::end(process, std::time::Duration::from_secs(2)).is_ok_and(|gone| gone) {
            ended += 1;
        }
    }
    ended
}

/// The domain of what `reach` reaches.
#[must_use]
pub fn reach_domain(reach: &Reach) -> u32 {
    match reach {
        Reach::Local { domain } => *domain,
        Reach::Machine(r) => r.domain,
    }
}

/// How a terminal names what it reaches: the machine, or `local`.
pub fn reach_name(reach: &Reach) -> String {
    match reach {
        Reach::Local { .. } => "local".to_string(),
        Reach::Machine(r) => r.machine.clone(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_domain_of_a_ros2_daemon_is_read_from_its_command_line() {
        let daemon = b"/usr/bin/python3\0-c\0from ros2cli.daemon.daemonize import main; main()\0--name\0ros2-daemon\0\
                       --ros-domain-id\x0042\0--rmw-implementation\0rmw_zenoh_cpp\0";
        assert_eq!(ros2_daemon_domain(daemon), Some(42));
        assert_eq!(ros2_daemon_domain(b"/usr/bin/python3\0x.py\0--ros-domain-id\x0042\0"), None);
        assert_eq!(ros2_daemon_domain(b"ros2cli.daemon.daemonize\0--name\0d\0"), None);
        assert_eq!(ros2_daemon_domain(b"ros2cli.daemon.daemonize\0--ros-domain-id\0"), None);
        assert_eq!(ros2_daemon_domain(b"ros2cli.daemon.daemonize\0--ros-domain-id\0x\0"), None);
        assert_eq!(ros2_daemon_domain(b""), None);
    }

    #[test]
    fn a_process_sees_as_wanted_only_with_the_same_variables() {
        let wanted = vec![
            ("ROS_DOMAIN_ID".to_string(), Some("0".to_string())),
            ("ZENOH_CONFIG_OVERRIDE".to_string(), Some("connect/endpoints=[\"tls/r:7447\"]".to_string())),
            ("ZENOH_SESSION_CONFIG_URI".to_string(), None),
            ("RUST_LOG".to_string(), Some("warn".to_string())),
            (CLOCK_DELTA_VARIABLE.to_string(), Some(CLOCK_DELTA_MS.to_string())),
        ];
        let same = b"HOME=/h\0ROS_DOMAIN_ID=0\0ZENOH_CONFIG_OVERRIDE=connect/endpoints=[\"tls/r:7447\"]\0";
        assert!(sees_as(same, &wanted), "RUST_LOG and the clock delta do not decide it");
        // Another router, none, one where none is wanted, a name that only starts the same.
        assert!(!sees_as(b"ROS_DOMAIN_ID=0\0ZENOH_CONFIG_OVERRIDE=x\0", &wanted));
        assert!(!sees_as(b"ROS_DOMAIN_ID=0\0", &wanted));
        let extra =
            b"ROS_DOMAIN_ID=0\0ZENOH_CONFIG_OVERRIDE=connect/endpoints=[\"tls/r:7447\"]\0ZENOH_SESSION_CONFIG_URI=/c\0";
        assert!(!sees_as(extra, &wanted));
        assert!(!sees_as(b"ROS_DOMAIN_ID=0\0ZENOH_CONFIG_OVERRIDE2=connect/endpoints=[\"tls/r:7447\"]\0", &wanted));
        assert!(sees_as(b"", &[]));
    }

    #[test]
    fn as_now_takes_the_values_of_this_process() {
        std::env::set_var("CROM_ROUTERS_TEST_SET", "here");
        std::env::remove_var("CROM_ROUTERS_TEST_UNSET");
        let wanted = vec![
            ("CROM_ROUTERS_TEST_SET".to_string(), None),
            ("CROM_ROUTERS_TEST_UNSET".to_string(), Some("x".to_string())),
        ];
        assert_eq!(
            as_now(&wanted),
            [
                ("CROM_ROUTERS_TEST_SET".to_string(), Some("here".to_string())),
                ("CROM_ROUTERS_TEST_UNSET".to_string(), None)
            ]
        );
    }

    #[test]
    fn the_domain_of_a_reach() {
        assert_eq!(reach_domain(&Reach::Local { domain: 3 }), 3);
        let robot = KnownRouter { domain: 9, endpoint: "tls/r:7447".into(), machine: "r".into() };
        assert_eq!(reach_domain(&Reach::Machine(robot)), 9);
    }

    #[test]
    fn lines_that_do_not_read_are_left_out() {
        let text = "0 tcp/192.168.1.56:7447 icreate3\n\
                    7 tls/robot.local:7447 kobuki\n\
                    x tcp/a:1 bad\n\
                    0 nohost icreate3\n\
                    0 tcp/a:1\n\
                    0 tcp/a:1 b extra\n\
                    \n";
        assert_eq!(
            parse(text),
            [
                KnownRouter { domain: 0, endpoint: "tcp/192.168.1.56:7447".into(), machine: "icreate3".into() },
                KnownRouter { domain: 7, endpoint: "tls/robot.local:7447".into(), machine: "kobuki".into() },
            ]
        );
    }

    #[test]
    #[cfg_attr(miri, ignore = "locks a file with fcntl in a way Miri does not emulate")]
    fn a_machine_is_written_down_once_and_the_latest_comes_first() {
        let dir = std::env::temp_dir().join(format!("crom-routers-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let path = dir.join("crom").join("routers");
        std::env::set_var("CROM_ROUTERS_FILE", &path);
        assert!(known(0).is_empty());
        let r = |d: u32, e: &str, m: &str| KnownRouter { domain: d, endpoint: e.into(), machine: m.into() };
        remember(&r(0, "tcp/10.0.0.1:7447", "icreate3")).unwrap();
        remember(&r(0, "tcp/10.0.0.2:7447", "kobuki")).unwrap();
        remember(&r(5, "tcp/10.0.0.3:7447", "drone")).unwrap();
        // The same machine again (another address): replaced, not added.
        remember(&r(0, "tls/10.0.0.9:7447", "icreate3")).unwrap();
        assert_eq!(known(0), [r(0, "tls/10.0.0.9:7447", "icreate3"), r(0, "tcp/10.0.0.2:7447", "kobuki")]);
        assert_eq!(known(5), [r(5, "tcp/10.0.0.3:7447", "drone")]);
        let partials = std::fs::read_dir(path.parent().unwrap()).unwrap().flatten();
        assert!(!partials.into_iter().any(|e| e.file_name().to_string_lossy().ends_with(".partial")));
        std::env::remove_var("CROM_ROUTERS_FILE");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_terminal_reaches_the_machine_asked_for_or_the_one_cromd_would() {
        let r = |d: u32, e: &str, m: &str| KnownRouter { domain: d, endpoint: e.into(), machine: m.into() };
        let known = [
            r(0, "tcp/10.0.0.1:7447", "kobuki"),
            r(5, "tcp/10.0.0.3:7447", "drone"),
            r(0, "tls/10.0.0.9:7447", "icreate3"),
        ];
        // Asked for: its own domain, whatever the one of the terminal.
        assert_eq!(choose(Some("drone"), 0, true, &known), Ok(Reach::Machine(known[1].clone())));
        let e = choose(Some("tiago"), 0, false, &known).unwrap_err();
        assert!(e.contains("no machine called tiago (deployed to from here: drone, icreate3, kobuki)"), "{e}");
        assert!(choose(Some("x"), 0, false, &[]).unwrap_err().contains("none was deployed to from here"));
        // Not asked: this computer if its router listens, else the latest of the domain.
        assert_eq!(choose(None, 0, true, &known), Ok(Reach::Local { domain: 0 }));
        assert_eq!(choose(None, 0, false, &known), Ok(Reach::Machine(known[2].clone())));
        assert_eq!(choose(None, 5, false, &known), Ok(Reach::Machine(known[1].clone())));
        assert_eq!(choose(None, 9, false, &known), Ok(Reach::Local { domain: 9 }));
    }

    #[test]
    fn the_variables_of_a_terminal_follow_the_router_and_its_security() {
        let r = |e: &str| Reach::Machine(KnownRouter { domain: 3, endpoint: e.into(), machine: "icreate3".into() });
        let get =
            |vars: &[(String, Option<String>)], k: &str| vars.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone());
        let session = std::path::Path::new("/home/u/.config/crom/security/session.json5");
        // Secured robot: its tls router as a client, the certificate, the notice hidden.
        let v = environment(&r("tls/10.0.0.9:7447"), Some(session), None).unwrap();
        assert_eq!(get(&v, "ROS_DOMAIN_ID"), Some(Some("3".into())));
        assert_eq!(get(&v, "RMW_IMPLEMENTATION"), Some(Some("rmw_zenoh_cpp".into())));
        // Zenoh takes the stamps of a machine with any clock (D-197), unless the terminal said
        if std::env::var_os(CLOCK_DELTA_VARIABLE).is_none() {
            assert_eq!(get(&v, CLOCK_DELTA_VARIABLE), Some(Some(CLOCK_DELTA_MS.into())));
        }
        assert_eq!(
            get(&v, "ZENOH_CONFIG_OVERRIDE"),
            Some(Some("connect/endpoints=[\"tls/10.0.0.9:7447\"];mode=\"client\"".into()))
        );
        assert_eq!(get(&v, "ZENOH_SESSION_CONFIG_URI"), Some(Some(session.display().to_string())));
        assert_eq!(get(&v, "RUST_LOG"), Some(Some("warn,zenoh_link_tls::utils=error".into())));
        // What the terminal says of RUST_LOG is kept.
        let v = environment(&r("tls/10.0.0.9:7447"), Some(session), Some("debug")).unwrap();
        assert_eq!(get(&v, "RUST_LOG"), Some(Some("debug".into())));
        // Secured without a certificate here: said, with what to do.
        let e = environment(&r("tls/10.0.0.9:7447"), None, None).unwrap_err();
        assert!(
            e.contains("the router of icreate3 is secured (tls/10.0.0.9:7447)") && e.contains("crom security enable"),
            "{e}"
        );
        // Plain robot: no certificate, and one the terminal had is removed.
        for s in [None, Some(session)] {
            let v = environment(&r("tcp/10.0.0.1:7447"), s, None).unwrap();
            assert_eq!(get(&v, "ZENOH_SESSION_CONFIG_URI"), Some(None));
            assert_eq!(get(&v, "RUST_LOG"), None);
        }
        // This computer: no override (the local router), secured if it is.
        let v = environment(&Reach::Local { domain: 7 }, None, None).unwrap();
        assert_eq!(get(&v, "ZENOH_CONFIG_OVERRIDE"), Some(None));
        assert_eq!(get(&v, "ROS_DOMAIN_ID"), Some(Some("7".into())));
        let v = environment(&Reach::Local { domain: 7 }, Some(session), None).unwrap();
        assert_eq!(get(&v, "ZENOH_SESSION_CONFIG_URI"), Some(Some(session.display().to_string())));
        assert_eq!(reach_name(&Reach::Local { domain: 7 }), "local");
        assert_eq!(reach_name(&r("tcp/a:1")), "icreate3");
    }
}

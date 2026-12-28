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

//! A sealed system (D-48): only what was declared and verified may run.
//!
//! `crom check --seal` writes the description it verified, with its fingerprint (SHA-256 of
//! its canonical text). Sealing a domain (`crom seal`, `cromd --sealed`) leaves it in the
//! shared memory of the domain, where it stays until it is lifted on purpose. From then on
//! a component that is not in it, or a port that is not, is refused with the reason, and
//! nothing is rewired. A component of the description may start again and connect its
//! ports again. A seal that cannot be read, or whose fingerprint does not match what it
//! says, refuses everything: closed, never open by mistake.

use crate::contract::{ExecutionContract, Identity};
use crate::param_file::{parse, unquoted, Node};
use crom_core::domain::Domain;
use crom_core::endpoint::EndpointRecord;
use std::collections::BTreeMap;
use std::fmt::Write as _;

/// Version of the format. Version 2 adds the execution contracts of the cycles and the
/// freshness contracts of the inputs (D-167); a seal of version 1 is still read.
pub const VERSION: u32 = 2;

/// The machine of a component that may run on any (described without a system file).
pub const ANY_MACHINE: &str = "*";

/// A port of a sealed component: its type and, if known, its hash.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct SealedPort {
    /// `pkg/msg/Name`, `pkg/srv/Name` or `pkg/action/Name`.
    pub ros_type: String,
    /// `RIHS01_...`; empty when not known (actions).
    pub hash: String,
    /// The freshness contract of an input, if it has one (D-167).
    pub max_age: Option<std::time::Duration>,
}

/// A sealed component: where it runs and its ports by kind (`inputs`, `outputs`,
/// `services`, `clients`, `actions`, `action_clients`) and name.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct SealedComponent {
    /// The machine of `crom.system.yaml` it runs on, or [`ANY_MACHINE`].
    pub machine: String,
    /// Its ports.
    pub ports: BTreeMap<String, BTreeMap<String, SealedPort>>,
    /// The execution contract of each of its cycles, by its name (empty: the main one), as
    /// it was checked (D-167).
    pub contracts: BTreeMap<String, ExecutionContract>,
}

/// A sealed system.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Sealed {
    /// Its components by full name.
    pub components: BTreeMap<String, SealedComponent>,
    /// Names written or served outside it.
    pub external: Vec<String>,
    /// Topics with several writers on purpose.
    pub multi: Vec<String>,
    /// In a sealed domain: the machine it is.
    pub machine: Option<String>,
    /// Its components take the faults `crom fault` declares (D-106): only if the system
    /// says `faults: allowed`.
    pub faults: bool,
    /// Its black box is on, and cannot be turned off (D-109).
    pub blackbox: bool,
    /// Topics whose messages are checked (D-110).
    pub integrity: Vec<String>,
    /// How long the messages of some topics are good for after they are published (Aud-8).
    pub valid_for: BTreeMap<String, std::time::Duration>,
}

const KINDS: [&str; 6] = ["inputs", "outputs", "services", "clients", "actions", "action_clients"];

impl Sealed {
    /// The canonical text of what it allows: what the fingerprint is of.
    pub fn body(&self) -> String {
        let mut out = String::new();
        let list = |v: &[String]| {
            let mut v = v.to_vec();
            v.sort();
            v.dedup();
            format!("[{}]", v.join(", "))
        };
        let _ = writeln!(out, "crom__system:\n  external: {}\n  multi: {}", list(&self.external), list(&self.multi));
        // Only when allowed: a seal without it keeps its fingerprint.
        if self.faults {
            let _ = writeln!(out, "  faults: allowed");
        }
        if self.blackbox {
            let _ = writeln!(out, "  blackbox: on");
        }
        // Only when there are some: a seal without them keeps its fingerprint.
        if !self.integrity.is_empty() {
            let _ = writeln!(out, "  integrity: {}", list(&self.integrity));
        }
        if !self.valid_for.is_empty() {
            let _ = writeln!(out, "  valid_for:");
            for (topic, d) in &self.valid_for {
                let _ = writeln!(out, "    {topic}: {}", crom_core::units::duration_text(*d));
            }
        }
        for (node, c) in &self.components {
            let _ = writeln!(out, "{node}:\n  machine: {}", c.machine);
            for kind in KINDS {
                let Some(ports) = c.ports.get(kind).filter(|p| !p.is_empty()) else { continue };
                let _ = writeln!(out, "  {kind}:");
                for (name, p) in ports {
                    let hash = if p.hash.is_empty() { String::new() } else { format!(" {}", p.hash) };
                    let age =
                        p.max_age.map_or(String::new(), |d| format!(" max_age {}", crom_core::units::duration_text(d)));
                    let _ = writeln!(out, "    {name}: {}{hash}{age}", p.ros_type);
                }
            }
            // Only when there are some: a seal of version 1 keeps its fingerprint.
            if let Some(main) = c.contracts.get("") {
                let _ = writeln!(out, "  cycle:");
                main.write(&mut out, "    ");
            }
            if c.contracts.keys().any(|k| !k.is_empty()) {
                let _ = writeln!(out, "  cycles:");
                for (name, contract) in c.contracts.iter().filter(|(k, _)| !k.is_empty()) {
                    let _ = writeln!(out, "    {name}:");
                    contract.write(&mut out, "      ");
                }
            }
        }
        out
    }

    /// Its fingerprint: SHA-256 of [`Sealed::body`], in hexadecimal.
    pub fn fingerprint(&self) -> String {
        crom_idl::sha256::to_hex(&crom_idl::sha256::digest(self.body().as_bytes()))
    }

    /// The file of a sealed system: a head with its fingerprint (and its machine, in a
    /// domain), then [`Sealed::body`].
    pub fn text(&self) -> String {
        let machine = self.machine.as_ref().map_or(String::new(), |m| format!("  machine: {m}\n"));
        format!(
            "# A sealed CROM system (crom check --seal): only this may run.\ncrom__sealed:\n  version: {VERSION}\n  \
             fingerprint: {}\n{machine}{}",
            self.fingerprint(),
            self.body()
        )
    }

    /// What `text` seals; an error if it is not a sealed system or if its fingerprint is
    /// not the one of what it says (edited after it was sealed).
    pub fn parse(text: &str) -> Result<Sealed, String> {
        let root = parse(text)?;
        let Node::Map(entries) = root else { return Err("not a sealed system".into()) };
        let scalar = |n: &Node| match n {
            Node::Scalar(s) => unquoted(s).into_owned(),
            _ => String::new(),
        };
        let list = |n: &Node| match n {
            Node::List(items) => items.iter().map(|i| unquoted(i).into_owned()).collect(),
            Node::Scalar(s) if !s.is_empty() => vec![unquoted(s).into_owned()],
            _ => Vec::new(),
        };
        let mut sealed = Sealed::default();
        let mut fingerprint = None;
        for (key, node) in &entries {
            let Node::Map(fields) = node else { return Err(format!("{key}: expected names and values below it")) };
            match key.as_str() {
                "crom__sealed" => {
                    for (k, v) in fields {
                        match k.as_str() {
                            "version" if (1..=VERSION).any(|n| scalar(v) == n.to_string()) => {}
                            "version" => return Err(format!("version {} is not 1 to {VERSION}", scalar(v))),
                            "fingerprint" => fingerprint = Some(scalar(v)),
                            "machine" => sealed.machine = Some(scalar(v)),
                            other => return Err(format!("crom__sealed: unexpected '{other}'")),
                        }
                    }
                }
                "crom__system" => {
                    for (k, v) in fields {
                        match k.as_str() {
                            "external" => sealed.external = list(v),
                            "multi" => sealed.multi = list(v),
                            "integrity" => sealed.integrity = list(v),
                            "valid_for" => {
                                let Node::Map(topics) = v else {
                                    return Err("crom__system: valid_for: expected topics and durations".into());
                                };
                                for (topic, d) in topics {
                                    let d = crom_core::units::duration(&scalar(d), crom_core::units::Bare::Refused)
                                        .ok()
                                        .filter(|d| !d.is_zero())
                                        .ok_or_else(|| format!("crom__system: valid_for.{topic}: not a duration"))?;
                                    sealed.valid_for.insert(topic.clone(), d);
                                }
                            }
                            "faults" if scalar(v) == "allowed" => sealed.faults = true,
                            "blackbox" if scalar(v) == "on" => sealed.blackbox = true,
                            "faults" => {
                                return Err(format!("crom__system: faults is allowed or absent, not '{}'", scalar(v)))
                            }
                            other => return Err(format!("crom__system: unexpected '{other}'")),
                        }
                    }
                }
                node => {
                    let mut c = SealedComponent::default();
                    for (k, v) in fields {
                        match (k.as_str(), v) {
                            ("machine", v) => c.machine = scalar(v),
                            (kind, Node::Map(written)) if KINDS.contains(&kind) => {
                                let found = ports_of(kind, written)?;
                                c.ports.entry(kind.to_string()).or_default().extend(found);
                            }
                            ("cycle", v) => {
                                c.contracts.insert(String::new(), sealed_contract(node, None, v)?);
                            }
                            ("cycles", Node::Map(cycles)) => {
                                for (name, v) in cycles {
                                    c.contracts.insert(name.clone(), sealed_contract(node, Some(name), v)?);
                                }
                            }
                            (other, _) => return Err(format!("{node}: unexpected '{other}'")),
                        }
                    }
                    if c.machine.is_empty() {
                        return Err(format!("{node}: 'machine' is missing"));
                    }
                    sealed.components.insert(node.to_string(), c);
                }
            }
        }
        let fingerprint = fingerprint.ok_or("not a sealed system: no fingerprint")?;
        if fingerprint != sealed.fingerprint() {
            return Err(format!(
                "its fingerprint is {fingerprint}, and what it says is {}: it was edited after it was sealed",
                sealed.fingerprint()
            ));
        }
        Ok(sealed)
    }

    /// Whether component `node` may run on this machine.
    pub fn allows_component(&self, node: &str) -> Result<(), String> {
        let Some(c) = self.components.get(node) else {
            return Err(format!("{node} is not in the sealed system (fingerprint {})", short(&self.fingerprint())));
        };
        match &self.machine {
            Some(m) if c.machine != ANY_MACHINE && &c.machine != m => {
                Err(format!("{node} runs on {} in the sealed system, not on {m}", c.machine))
            }
            _ => Ok(()),
        }
    }

    /// Whether the endpoint `record` of component `node` is one it declared.
    pub fn allows(&self, node: &str, record: &EndpointRecord) -> Result<(), String> {
        // What ROS 2 gives every node, and the parts of services and actions: not ports.
        let Some((kind, name, ros_type)) = crate::describe::port(record, node) else { return Ok(()) };
        self.allows_component(node)?;
        let declared = self.components.get(node).and_then(|c| c.ports.get(kind)).and_then(|p| p.get(&name));
        let what = kind.trim_end_matches('s').replace('_', " ");
        match declared {
            None => Err(format!(
                "{node}: {what} {name} ({ros_type}) is not in the sealed system (fingerprint {})",
                short(&self.fingerprint())
            )),
            Some(p) if p.ros_type != ros_type => {
                Err(format!("{node}: {what} {name} is {} in the sealed system, not {ros_type}", p.ros_type))
            }
            Some(p) if !p.hash.is_empty() && !kind.starts_with("action") && p.hash != record.type_hash.to_string() => {
                Err(format!(
                    "{node}: {what} {name} has another definition of {ros_type} than the sealed one: built from other \
                     sources"
                ))
            }
            Some(_) => Ok(()),
        }
    }
}

// The contract of a cycle of `node` a seal says, read by the reader of descriptions.
fn sealed_contract(node: &str, activity: Option<&str>, v: &Node) -> Result<ExecutionContract, String> {
    let identity =
        Identity { component: node.to_string(), activity: activity.map(str::to_string), ..Identity::default() };
    let at = crom_core::names::Activity::name(node, activity);
    ExecutionContract::read(v, &at, crate::describe::VERSION, identity).map_err(|e| e.join("; "))
}

// What of a contract the runtime compares with its seal: everything it knows when its cycles
// start (the guarded states it holds are gathered by the description); of one whose rates are
// asked when it is activated (D-147), not its rates.
fn compared(contract: &ExecutionContract, asks_rates: bool) -> String {
    let mut c = contract.clone();
    c.locks.clear();
    if asks_rates {
        c.arrival = c.arrival.with_period(std::time::Duration::from_secs(1));
        c.set_min_gap(None);
    }
    c.canonical()
}

impl Sealed {
    /// Whether the cycle of `contract` runs as it was checked (D-167): its contract, and the
    /// freshness contract of each input it takes (`max_ages`). A seal of version 1, without
    /// contracts, says nothing of them.
    pub fn allows_contract(
        &self,
        contract: &ExecutionContract,
        asks_rates: bool,
        max_ages: &[(String, Option<std::time::Duration>)],
    ) -> Result<(), String> {
        let node = &contract.identity.component;
        self.allows_component(node)?;
        let Some(c) = self.components.get(node) else { return Ok(()) };
        if c.contracts.is_empty() {
            return Ok(());
        }
        let name = contract.identity.name();
        let key = contract.identity.activity.clone().unwrap_or_default();
        let Some(sealed) = c.contracts.get(&key) else {
            return Err(format!(
                "{name}: a cycle that is not in the sealed system (fingerprint {})",
                short(&self.fingerprint())
            ));
        };
        let (now, then) = (compared(contract, asks_rates), compared(sealed, asks_rates));
        if now != then {
            let only = |a: &str, b: &str| -> Vec<String> {
                a.lines().filter(|l| !b.lines().any(|m| m == *l)).map(|l| l.trim().to_string()).collect()
            };
            return Err(format!(
                "{name}: it does not run as it was checked: it runs with [{}], it was checked with [{}] (fingerprint {})",
                only(&now, &then).join("; "),
                only(&then, &now).join("; "),
                short(&self.fingerprint())
            ));
        }
        for (topic, age) in max_ages {
            let sealed_age = c.ports.get("inputs").and_then(|p| p.get(topic)).map(|p| p.max_age);
            if let Some(then) = sealed_age.filter(|then| then != age) {
                let say =
                    |d: Option<std::time::Duration>| d.map_or("none".to_string(), crom_core::units::duration_text);
                return Err(format!("{name}: input {topic} has max_age {} (sealed: {})", say(*age), say(then)));
            }
        }
        Ok(())
    }
}

fn ports_of(kind: &str, entries: &[(String, Node)]) -> Result<Vec<(String, SealedPort)>, String> {
    let mut out = Vec::new();
    for (name, node) in entries {
        let Node::Scalar(text) = node else { return Err(format!("{kind}.{name}: expected its type")) };
        let mut words = text.split_whitespace();
        let ros_type = words.next().ok_or_else(|| format!("{kind}.{name}: its type is missing"))?.to_string();
        let mut hash = String::new();
        let mut max_age = None;
        while let Some(word) = words.next() {
            match word {
                "max_age" => {
                    let d = words.next().ok_or_else(|| format!("{kind}.{name}: max_age without a duration"))?;
                    let d = crom_core::units::duration(d, crom_core::units::Bare::Refused)
                        .map_err(|e| format!("{kind}.{name}: max_age: {e}"))?;
                    max_age = Some(d);
                }
                h if hash.is_empty() && h.starts_with("RIHS01_") => hash = h.to_string(),
                other => return Err(format!("{kind}.{name}: unexpected '{other}'")),
            }
        }
        out.push((name.clone(), SealedPort { ros_type, hash, max_age }));
    }
    Ok(out)
}

/// The first characters of a fingerprint, as people say it.
pub fn short(fingerprint: &str) -> &str {
    &fingerprint[..fingerprint.len().min(8)]
}

fn path(domain: &Domain) -> std::path::PathBuf {
    domain.sealed_file()
}

/// The seal of `domain`: `None` if it is not sealed; an error (which refuses everything) if
/// it is and the seal cannot be read.
pub fn of_domain(domain: &Domain) -> Result<Option<Sealed>, String> {
    of_path(&path(domain))
}

pub(crate) fn of_path(path: &std::path::Path) -> Result<Option<Sealed>, String> {
    match std::fs::read_to_string(path) {
        Ok(text) => Sealed::parse(&text).map(Some).map_err(|e| format!("the seal of the domain cannot be used: {e}")),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(format!("the seal of the domain cannot be read: {e}")),
    }
}

/// The machine this one is for `sealed`: the one given, or the only one it names (this
/// machine's host name if it names none).
pub fn machine_for(sealed: &Sealed, given: Option<&str>) -> Result<String, String> {
    if let Some(m) = given {
        return Ok(m.to_string());
    }
    let mut named: Vec<&str> =
        sealed.components.values().map(|c| c.machine.as_str()).filter(|m| *m != ANY_MACHINE).collect();
    named.sort_unstable();
    named.dedup();
    match named.as_slice() {
        [] => Ok(crate::remote::machine_label(None)),
        [one] => Ok(one.to_string()),
        many => Err(format!("the system runs on several machines ({}): say which this is", many.join(", "))),
    }
}

/// Whether any component of `sealed` may run on `machine` (a machine with none refuses
/// every CROM component: right for one with only ROS 2 drivers, a mistake for a misspelt name).
pub fn runs_on(sealed: &Sealed, machine: &str) -> bool {
    sealed.components.values().any(|c| c.machine == machine || c.machine == ANY_MACHINE)
}

/// Seals `domain` with `sealed`, as machine `machine` of it. Whole or not at all.
pub fn seal(domain: &Domain, sealed: &Sealed, machine: &str) -> Result<(), String> {
    let mut here = sealed.clone();
    here.machine = Some(machine.to_string());
    domain.ensure_private().map_err(|e| e.to_string())?;
    let target = path(domain);
    crom_shm::files::write_atomic(&target, here.text().as_bytes(), crom_shm::files::Durable::No)
        .map_err(|e| format!("cannot seal the domain: {e}"))
}

/// Lifts the seal of `domain`: whether there was one.
pub fn unseal(domain: &Domain) -> Result<bool, String> {
    match std::fs::remove_file(path(domain)) {
        Ok(()) => Ok(true),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(false),
        Err(e) => Err(format!("cannot lift the seal: {e}")),
    }
}

/// Whether `domain` lets component `node` make `record` (or, with `None`, exist); refused
/// with the reason, which is also remembered for `crom ps`.
pub(crate) fn check(domain: &Domain, node: &str, record: Option<&EndpointRecord>) -> Result<(), crate::Error> {
    let verdict = match of_domain(domain) {
        Ok(None) => return Ok(()),
        Ok(Some(sealed)) => match record {
            Some(r) => sealed.allows(node, r),
            None => sealed.allows_component(node),
        },
        Err(e) => Err(e),
    };
    verdict.map_err(|reason| {
        refused(domain.shm_dir(), node, &reason);
        crate::report::Teller::of(domain).keep(crate::blackbox::Kind::Sealed, crate::log::Level::Error, node, &reason);
        crate::Error::Closed { reason: format!("sealed system: {reason}") }
    })
}

/// Whether `domain` lets the cycle of `contract` run as it runs (D-167); refused with the
/// reason, remembered for `crom ps`.
pub(crate) fn check_contract(
    domain: &Domain,
    contract: &ExecutionContract,
    asks_rates: bool,
    max_ages: &[(String, Option<std::time::Duration>)],
) -> Result<(), crate::Error> {
    let node = contract.identity.component.as_str();
    let verdict = match of_domain(domain) {
        Ok(None) => return Ok(()),
        Ok(Some(sealed)) => sealed.allows_contract(contract, asks_rates, max_ages),
        Err(e) => Err(e),
    };
    verdict.map_err(|reason| {
        refused(domain.shm_dir(), node, &reason);
        crate::report::Teller::of(domain).keep(crate::blackbox::Kind::Sealed, crate::log::Level::Error, node, &reason);
        crate::Error::Closed { reason: format!("sealed system: {reason}") }
    })
}

/// A sealed domain (or one whose seal cannot be read) is not rewired: its connections are
/// the ones verified.
pub(crate) fn check_remap(domain_dir: &std::path::Path, node: &str, to: &str) -> Result<(), crate::Error> {
    match of_path(&Domain::file_in(domain_dir, Domain::sealed_file)) {
        Ok(None) => Ok(()),
        Ok(Some(s)) => {
            let reason = format!(
                "{node}: not pointed at {to}: a sealed system keeps the connections it was verified with                  (fingerprint {})",
                short(&s.fingerprint())
            );
            refused(domain_dir, node, &reason);
            Err(crate::Error::Closed { reason: format!("sealed system: {reason}") })
        }
        Err(reason) => {
            refused(domain_dir, node, &reason);
            Err(crate::Error::Closed { reason: format!("sealed system: {reason}") })
        }
    }
}

/// Remembers what was refused, for `crom ps`: a line per refusal, a bounded file.
pub(crate) fn refused(domain_dir: &std::path::Path, node: &str, reason: &str) {
    let journal = crom_shm::files::Journal::new(Domain::file_in(domain_dir, Domain::sealed_refused), REFUSALS_KEPT);
    let fields = [crom_shm::monotonic_now_ns().to_string(), std::process::id().to_string(), node.into(), reason.into()];
    let escaped: Vec<String> = fields.iter().map(|f| crom_core::record::escape(f)).collect();
    let _ = journal.add(&escaped.join("\t"));
}

/// How many refusals a sealed domain remembers: the last ones.
pub const REFUSALS_KEPT: usize = 500;

/// What was refused in `domain` (oldest first): process, component, reason.
pub fn refusals(domain: &Domain) -> Vec<(u32, String, String)> {
    std::fs::read_to_string(domain.sealed_refused())
        .unwrap_or_default()
        .lines()
        .filter_map(|l| {
            let f: Vec<String> = l.split('\t').map(crom_core::record::unescape).collect::<Result<_, _>>().ok()?;
            let [_, pid, node, reason] = f.as_slice() else { return None };
            Some((pid.parse().ok()?, node.clone(), reason.clone()))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    pub(crate) fn sample() -> Sealed {
        let mut s = Sealed { external: vec!["/scan".into()], multi: vec!["/diag".into()], ..Sealed::default() };
        let mut c = SealedComponent { machine: "robot".into(), ..SealedComponent::default() };
        c.ports.entry("inputs".into()).or_default().insert(
            "/scan".into(),
            SealedPort { ros_type: "sensor_msgs/msg/LaserScan".into(), hash: "RIHS01_aa".into(), max_age: None },
        );
        c.ports
            .entry("actions".into())
            .or_default()
            .insert("/go".into(), SealedPort { ros_type: "t/action/Go".into(), hash: String::new(), max_age: None });
        s.components.insert("/controller".into(), c);
        s.components.insert("/viewer".into(), SealedComponent { machine: ANY_MACHINE.into(), ..Default::default() });
        s
    }

    #[test]
    fn a_seal_reads_back_as_it_was_and_its_fingerprint_follows_what_it_says() {
        let s = sample();
        let back = Sealed::parse(&s.text()).unwrap();
        assert_eq!(back, s);
        assert_eq!(s.fingerprint().len(), 64);
        // The machine of the domain is not part of what is sealed.
        let mut here = s.clone();
        here.machine = Some("robot".into());
        assert_eq!(here.fingerprint(), s.fingerprint());
        assert_eq!(Sealed::parse(&here.text()).unwrap(), here);
        // Order and repetition of the lists do not change it.
        let mut other = s.clone();
        other.external = vec!["/scan".into(), "/scan".into()];
        assert_eq!(other.fingerprint(), s.fingerprint());
        // Topics checked are part of it; none, a seal as before they existed.
        let mut checked = s.clone();
        checked.integrity = vec!["/scan".into(), "/cmd_vel".into()];
        checked.valid_for.insert("/cmd_vel".into(), std::time::Duration::from_millis(300));
        assert_ne!(checked.fingerprint(), s.fingerprint());
        assert!(checked.body().contains("  integrity: [/cmd_vel, /scan]\n"));
        assert!(checked.body().contains("  valid_for:\n    /cmd_vel: 300ms\n"));
        assert!(!s.body().contains("integrity") && !s.body().contains("valid_for"));
        let back = Sealed::parse(&checked.text()).unwrap();
        let mut sorted = back.integrity.clone();
        sorted.sort();
        assert_eq!(sorted, vec!["/cmd_vel".to_string(), "/scan".to_string()]);
        assert_eq!(back.fingerprint(), checked.fingerprint());
        // Anything else does.
        let mut other = s.clone();
        other.components.get_mut("/controller").unwrap().machine = "laptop".into();
        assert_ne!(other.fingerprint(), s.fingerprint());
    }

    #[test]
    fn a_seal_edited_or_broken_is_refused() {
        let text = sample().text();
        let edited = text.replace("LaserScan", "PointCloud2");
        assert!(Sealed::parse(&edited).unwrap_err().contains("edited after it was sealed"));
        let no_print = text.lines().filter(|l| !l.contains("fingerprint")).collect::<Vec<_>>().join("\n");
        assert!(Sealed::parse(&no_print).unwrap_err().contains("no fingerprint"));
        assert!(Sealed::parse(&text.replace("version: 2", "version: 9")).unwrap_err().contains("version 9"));
        assert!(Sealed::parse("a: [").is_err());
        assert!(Sealed::parse("/x:\n  inputs:\n    /a: t/msg/T\n").unwrap_err().contains("'machine' is missing"));
    }

    #[test]
    fn components_and_machines_are_checked() {
        let mut s = sample();
        s.machine = Some("robot".into());
        assert!(s.allows_component("/controller").is_ok());
        assert!(s.allows_component("/viewer").is_ok(), "any machine");
        assert!(s
            .allows_component("/ghost")
            .unwrap_err()
            .starts_with("/ghost is not in the sealed system (fingerprint "));
        s.machine = Some("laptop".into());
        assert_eq!(
            s.allows_component("/controller").unwrap_err(),
            "/controller runs on robot in the sealed system, not on laptop"
        );
        s.machine = None;
        assert!(s.allows_component("/controller").is_ok(), "not in a domain: any machine");
    }
}

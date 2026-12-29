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

//! The system as the commands of `crom` see it (D-125): what `crom ps`, `top`, `graph`,
//! `why` and the lists say, gathered by the core, so that a tool outside CROM sees and says
//! the same. [`View`] is one picture of the domain (this machine, what its daemon sees
//! outside, and the other machines when asked); [`monitor`] gathers what each command says
//! from it; [`answers`] says each as text for people and as JSON for programs, with the
//! versioned shapes of [`shape`].

pub mod answers;
pub mod journal;
pub mod json;
pub mod map;
pub mod monitor;
pub mod shape;
pub mod usage;

pub use crom_core::endpoint::{service_part, ServicePart, REPLY_PART, REQUEST_SUFFIX};
pub use crom_core::graph::{GraphEntry, GraphKind, GraphSnapshot};
pub use monitor::View;

use crate::picture::{Direction, EndpointRecord};
use crate::Domain;
use crom_core::endpoint::scan;
use std::collections::BTreeMap;

/// The valid endpoint records of `domain`: those that cannot be read are left out (cromd
/// reports them).
pub fn records(domain: &Domain) -> Result<Vec<EndpointRecord>, String> {
    let found =
        scan(&domain.endpoints_dir()).map_err(|e| format!("cannot read {}: {e}", domain.endpoints_dir().display()))?;
    Ok(found.into_iter().filter_map(|(_, r)| r.ok()).collect())
}

/// Only what is a topic: neither services nor the hidden topics they are made of.
pub fn topic_records(domain: &Domain) -> Result<Vec<EndpointRecord>, String> {
    let mut all = records(domain)?;
    all.retain(|r| {
        matches!(r.direction, Direction::Publisher | Direction::Subscription)
            && !crom_core::endpoint::is_internal(&r.topic)
    });
    Ok(all)
}

/// How many messages of `topic` each reading process refused because their check did not
/// match (D-110), by pid: what the readers count in their places in the slots.
pub fn refused_by(domain: &Domain, topic: &str) -> BTreeMap<u32, u64> {
    let mut by = BTreeMap::new();
    for (_, info) in crate::inspect::slots(domain, topic) {
        for r in info.readers.iter().filter(|r| r.rejected > 0) {
            *by.entry(r.pid).or_insert(0) += r.rejected;
        }
    }
    by
}

/// What an answer takes after its name.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Takes {
    /// Nothing.
    Nothing,
    /// One argument, always: the topic of `topic info`, a component, an incident.
    One,
    /// A time back, or nothing: `audit` (all), `blackbox` (30 s).
    Since,
}

/// The answers [`answer`] gives and what each takes: `topic info` its topic, `lifecycle get`
/// and `param describe` the component, `blackbox show` the incident (a name of `blackbox
/// incidents`), `audit` and `blackbox` how far back (`30s`, `5min`), `trace stats` and
/// `trace spans` how long to follow the traces, and so the last of them they give (1 s if
/// none, at most [`MOST_TRACE`]). `param describe` asks
/// the component itself: only through a [`crate::manage::Manager`] (D-149).
pub const ANSWERS: [(&str, Takes); 20] = [
    ("ps", Takes::Nothing),
    ("graph", Takes::Nothing),
    ("remap", Takes::Nothing),
    ("topic list", Takes::Nothing),
    ("topic info", Takes::One),
    ("node list", Takes::Nothing),
    ("service list", Takes::Nothing),
    ("action list", Takes::Nothing),
    ("clock", Takes::Nothing),
    ("lifecycle list", Takes::Nothing),
    ("lifecycle get", Takes::One),
    ("mode", Takes::Nothing),
    ("mode log", Takes::Nothing),
    ("audit", Takes::Since),
    ("blackbox", Takes::Since),
    ("blackbox incidents", Takes::Nothing),
    ("blackbox show", Takes::One),
    ("param describe", Takes::One),
    ("trace stats", Takes::Since),
    ("trace spans", Takes::Since),
];

/// The longest a `trace stats` or `trace spans` answer follows the traces.
pub const MOST_TRACE: std::time::Duration = std::time::Duration::from_secs(30);

// Those that ask a component, and so need one to ask with.
const ASKING: [&str; 1] = ["param describe"];

/// Whether the answer `what` asks a component (see [`answer_asking`]).
pub fn asks_component(what: &str) -> bool {
    ASKING.contains(&what)
}

/// Whether `what` names an answer and `argument` is what it takes; why not, if not.
pub fn asks_well(what: &str, argument: Option<&str>) -> Result<(), String> {
    let names = || ANSWERS.iter().map(|(n, _)| *n).collect::<Vec<_>>().join(", ");
    match ANSWERS.iter().find(|(n, _)| *n == what) {
        None => Err(format!("no answer called '{what}': {} (top: Watch)", names())),
        Some((_, Takes::One)) if argument.is_none() => Err(format!("'{what}' needs an argument")),
        Some((_, Takes::Nothing)) if argument.is_some() => Err(format!("'{what}' takes no argument")),
        Some((_, Takes::Since)) => argument.map_or(Ok(()), |a| since(what, a).map(|_| ())),
        Some(_) => Ok(()),
    }
}

// How far back `argument` says, for `what`.
fn since(what: &str, argument: &str) -> Result<std::time::Duration, String> {
    crom_core::units::duration(argument, crom_core::units::Bare::Seconds).map_err(|e| format!("'{what}': {e}"))
}

/// What `crom <what> --json` says of `domain`, as the same JSON text, with its version and
/// shape (see [`ANSWERS`]). The other machines of the domain are asked, as the commands do.
/// `top` compares two pictures: see [`Watch`]. One that asks a component (`param
/// describe`) is refused: [`answer_asking`] gives it.
pub fn answer(domain: &Domain, what: &str, argument: Option<&str>) -> Result<String, String> {
    use answers::Answer as _;
    asks_well(what, argument)?;
    if ASKING.contains(&what) {
        return Err(format!("'{what}' asks the component: through a Manager (system_view), not alone"));
    }
    // Looking outside keeps the daemon while it looks (D-191).
    let _observing = looks_outside(what).then(|| crate::daemon::Observing::looking(domain));
    let given = argument.unwrap_or_default();
    let back =
        |default: Option<std::time::Duration>| argument.map(|a| since(what, a)).transpose().map(|t| t.or(default));
    Ok(match what {
        "ps" => monitor::ps_json(&View::take_all(domain)?),
        "graph" => shape::say(&shape::GRAPH, &answers::graph(None, &View::take_all(domain)?, false)),
        "remap" => shape::say(&shape::REMAP_PORTS, &answers::remap_ports(&crate::remote::ports(domain))),
        "topic list" => answers::TopicList::take(domain, true)?.said(),
        "topic info" => answers::TopicInfo::take(domain, given)?.said(),
        "node list" => answers::NodeList::take(domain)?.said(),
        "service list" => answers::ServedList::services(domain, true)?.said(),
        "action list" => answers::ServedList::actions(domain, true)?.said(),
        "clock" => answers::ClockAnswer::take(domain)?.said(),
        "lifecycle list" => answers::LifecycleList::of(&View::take_all(domain)?).said(),
        "lifecycle get" => shape::say(&shape::LIFECYCLE_GET, &answers::lifecycle_get(&View::take_all(domain)?, given)?),
        "mode" => journal::ModesAnswer::take(domain, None, None)?.said(),
        "mode log" => journal::ModesAnswer::take(domain, None, Some(false))?.said(),
        "audit" => journal::AuditAnswer::take(domain, None, back(None)?)?.said(),
        "blackbox" => {
            journal::BoxAnswer::events(domain, back(Some(std::time::Duration::from_secs(30)))?.unwrap_or_default())
                .said()
        }
        "blackbox incidents" => journal::BoxAnswer::incidents(domain).said(),
        "trace stats" | "trace spans" => {
            let follow = back(Some(std::time::Duration::from_secs(1)))?.unwrap_or_default();
            if follow > MOST_TRACE {
                return Err(format!("'{what}': at most {} s of traces at once", MOST_TRACE.as_secs()));
            }
            // What started in the last `follow`: the rings also hold what came before.
            let (mut recs, lost) = crate::traces::collect(domain, follow, None)?;
            let from =
                crom_shm::monotonic_now_ns().saturating_sub(u64::try_from(follow.as_nanos()).unwrap_or(u64::MAX));
            recs.retain(|r| r.start >= from);
            match what {
                "trace stats" => crate::traces::stats_json(&recs),
                _ => crate::traces::spans_json(&recs, lost),
            }
        }
        _ => journal::BoxAnswer::incident(domain, given)?.said(),
    })
}

/// [`answer`], and also those that ask a component, as `component`, waiting at most
/// `timeout` for it to answer.
pub fn answer_asking<S: crate::types::Source>(
    component: &mut crate::Component<S>,
    what: &str,
    argument: Option<&str>,
    timeout: std::time::Duration,
) -> Result<String, String> {
    if !ASKING.contains(&what) {
        return answer(component.domain(), what, argument);
    }
    asks_well(what, argument)?;
    let node = crate::names::resolve("/", "crom", argument.unwrap_or_default()).map_err(|e| e.to_string())?;
    let names = crate::manage::list_parameters(component, &node, timeout)?;
    let named: Vec<&str> = names.iter().map(String::as_str).collect();
    let (described, values) = if named.is_empty() {
        (Vec::new(), Vec::new())
    } else {
        (
            crate::manage::describe_parameters(component, &node, &named, timeout)?,
            crate::manage::get_parameters(component, &node, &named, timeout)?,
        )
    };
    Ok(shape::say(&shape::PARAM_DESCRIBE, &answers::param_describe(&node, &names, &described, &values)))
}

/// Whether the answer to `what` looks outside this machine, through its daemon: then the
/// daemon is started if there is none, and kept while it is asked (D-191).
#[must_use]
pub fn looks_outside(what: &str) -> bool {
    matches!(
        what,
        "ps" | "graph"
            | "remap"
            | "topic list"
            | "topic info"
            | "node list"
            | "service list"
            | "action list"
            | "clock"
            | "lifecycle list"
            | "lifecycle get"
            | "mode"
    )
}

/// `crom top --json`: what changed in `domain` between two looks. It looks outside while it
/// lives: the daemon of the domain stays (D-191).
#[derive(Debug)]
pub struct Watch {
    domain: Domain,
    _observing: crate::daemon::Observing,
    before: View,
    // The readings of the look before, for `usage` (D-154).
    used: Vec<usage::Reading>,
    // What reads this machine for `usage`, made at its first look.
    reader: Option<usage::Reader>,
    // What reads the picture of this machine, look after look (D-158).
    pictures: crate::picture::Reader,
}

impl Watch {
    /// Takes the first picture of `domain`.
    pub fn new(domain: &Domain) -> Result<Watch, String> {
        let observing = crate::daemon::Observing::looking(domain);
        let mut pictures = crate::picture::Reader::new(domain);
        let before = View::read_all(domain, &mut pictures)?;
        Ok(Watch { domain: domain.clone(), _observing: observing, before, used: Vec::new(), reader: None, pictures })
    }

    /// What changed since the last look (or since [`Watch::new`]), as `crom top --json`
    /// says it; the picture taken now is the one the next look compares with.
    pub fn look(&mut self) -> Result<String, String> {
        let now = View::read_all(&self.domain, &mut self.pictures)?;
        let said = monitor::top_json(Some(&self.before), &now);
        self.before = now;
        Ok(said)
    }

    /// The map since the last look, as `crom graph --json` says it: with the rates between
    /// the two (D-149); `all` keeps the topics and services every node has.
    pub fn graph(&mut self, all: bool) -> Result<String, String> {
        let now = View::read_all(&self.domain, &mut self.pictures)?;
        let said = shape::say(&shape::GRAPH, &answers::graph(Some(&self.before), &now, all));
        self.before = now;
        Ok(said)
    }

    /// What each machine, process and cycle costs, as `crom usage --json` says it (D-154):
    /// rates since the last look of `usage`, `null` on the first.
    pub fn usage(&mut self) -> Result<String, String> {
        let reader = self.reader.get_or_insert_with(|| usage::Reader::new(&self.domain));
        let (here, daemon) = reader.read();
        let mut now = vec![here];
        // The other machines, each read by its own daemon (D-154).
        let silent = if daemon.is_some() {
            let (theirs, silent) = crate::remote::usages(&self.domain);
            now.extend(theirs);
            silent
        } else {
            Vec::new()
        };
        let said = shape::say(&shape::USAGE, &usage::answer(&self.used, &now, monitor::silent_json(&silent)));
        self.used = now;
        Ok(said)
    }
}

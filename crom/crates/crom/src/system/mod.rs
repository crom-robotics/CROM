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
pub mod json;
pub mod map;
pub mod monitor;
pub mod shape;

pub use crom_core::endpoint::{REPLY_SUFFIX, REQUEST_SUFFIX};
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

/// The answers [`answer`] gives, and whether each takes an argument: the topic of `topic
/// info`, the component of `lifecycle get`.
pub const ANSWERS: [(&str, bool); 11] = [
    ("ps", false),
    ("graph", false),
    ("remap", false),
    ("topic list", false),
    ("topic info", true),
    ("node list", false),
    ("service list", false),
    ("action list", false),
    ("clock", false),
    ("lifecycle list", false),
    ("lifecycle get", true),
];

/// Whether `what` names an answer and `argument` is what it takes; why not, if not.
pub fn asks_well(what: &str, argument: Option<&str>) -> Result<(), String> {
    let names = || ANSWERS.iter().map(|(n, _)| *n).collect::<Vec<_>>().join(", ");
    match ANSWERS.iter().find(|(n, _)| *n == what) {
        None => Err(format!("no answer called '{what}': {} (top: Watch)", names())),
        Some((_, true)) if argument.is_none() => Err(format!("'{what}' needs an argument")),
        Some((_, false)) if argument.is_some() => Err(format!("'{what}' takes no argument")),
        Some(_) => Ok(()),
    }
}

/// What `crom <what> --json` says of `domain`, as the same JSON text, with its version and
/// shape (see [`ANSWERS`]). The other machines of the domain are asked, as the commands do.
/// `top` compares two pictures: see [`Watch`].
pub fn answer(domain: &Domain, what: &str, argument: Option<&str>) -> Result<String, String> {
    use answers::Answer as _;
    asks_well(what, argument)?;
    let argument = argument.unwrap_or_default();
    Ok(match what {
        "ps" => monitor::ps_json(&View::take_all(domain)?),
        "graph" => shape::say(&shape::GRAPH, &answers::graph(None, &View::take_all(domain)?, false)),
        "remap" => shape::say(&shape::REMAP_PORTS, &answers::remap_ports(&crate::remote::ports(domain))),
        "topic list" => answers::TopicList::take(domain, true)?.said(),
        "topic info" => answers::TopicInfo::take(domain, argument)?.said(),
        "node list" => answers::NodeList::take(domain)?.said(),
        "service list" => answers::ServedList::services(domain, true)?.said(),
        "action list" => answers::ServedList::actions(domain, true)?.said(),
        "clock" => answers::ClockAnswer::take(domain)?.said(),
        "lifecycle list" => answers::LifecycleList::of(&View::take_all(domain)?).said(),
        _ => shape::say(&shape::LIFECYCLE_GET, &answers::lifecycle_get(&View::take_all(domain)?, argument)?),
    })
}

/// `crom top --json`: what changed in `domain` between two looks.
#[derive(Debug)]
pub struct Watch {
    domain: Domain,
    before: View,
}

impl Watch {
    /// Takes the first picture of `domain`.
    pub fn new(domain: &Domain) -> Result<Watch, String> {
        Ok(Watch { domain: domain.clone(), before: View::take_all(domain)? })
    }

    /// What changed since the last look (or since [`Watch::new`]), as `crom top --json`
    /// says it; the picture taken now is the one the next look compares with.
    pub fn look(&mut self) -> Result<String, String> {
        let now = View::take_all(&self.domain)?;
        let said = monitor::top_json(Some(&self.before), &now);
        self.before = now;
        Ok(said)
    }

    /// The map since the last look, as `crom graph --json` says it: with the rates between
    /// the two (D-149); `all` keeps the topics and services every node has.
    pub fn graph(&mut self, all: bool) -> Result<String, String> {
        let now = View::take_all(&self.domain)?;
        let said = shape::say(&shape::GRAPH, &answers::graph(Some(&self.before), &now, all));
        self.before = now;
        Ok(said)
    }
}

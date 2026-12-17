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

//! The integrity of what topics carry (D-110): which topics are signed, and what a reader
//! does with a message whose check does not match. The check itself is in
//! `crom_shm::integrity`.
//!
//! A topic is signed when the code of a port asks for it ([`crate::Options::integrity`]),
//! when its system declares it (`integrity:` in the system file, which deploy gives to the
//! domain), or when its seal does. A message that does not match is as if it had not come:
//! counted, said, kept in the black box; the freshness contract and the modes that already
//! exist react if it goes on.

use crate::blackbox::Kind;
use crate::log::Level;
use crate::report::{line, Teller};
use crom_core::domain::Domain;
use std::collections::{BTreeSet, HashMap};
use std::path::PathBuf;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

pub use crom_shm::integrity::{topic_id, Check, Verdict};

/// How often a reader says that it keeps refusing messages, at most.
const SAY_EVERY: Duration = Duration::from_secs(10);

/// The topics a system signs (its table in the domain, D-110), one per line.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Signed(pub Vec<String>);

impl crom_core::table::DomainTable for Signed {
    const KIND: &'static str = "integrity";

    fn path(domain: &Domain) -> std::path::PathBuf {
        domain.integrity_table()
    }

    fn encode(&self) -> String {
        let mut sorted = self.0.clone();
        sorted.sort();
        sorted.dedup();
        let mut w = crom_core::record::Writer::new("integrity", 1);
        for t in &sorted {
            w.line(&[t]);
        }
        w.finish()
    }

    fn decode(text: &str) -> Result<Self, String> {
        let (_, lines) = crom_core::record::read(text, "integrity", 1).map_err(|e| e.where_why())?;
        let mut topics = Vec::new();
        for t in lines.iter().filter_map(|l| l.fields.first()).map(|t| t.trim()).filter(|l| !l.is_empty()) {
            crom_core::names::validate_fqn(t).map_err(|e| format!("'{t}' is not a topic: {e}"))?;
            topics.push(t.to_string());
        }
        Ok(Signed(topics))
    }
}

// What `domain` declares now: its table and its seal. A table that does not read signs
// nothing more (one that is wrong was refused when it was written; one damaged since is
// said by `crom check`).
fn read(domain: &Domain) -> BTreeSet<String> {
    use crom_core::table::DomainTable as _;
    let mut topics: BTreeSet<String> = Signed::read(domain).ok().flatten().unwrap_or_default().0.into_iter().collect();
    if let Ok(Some(seal)) = crate::sealed::of_domain(domain) {
        topics.extend(seal.integrity);
    }
    topics
}

/// The topics `domain` signs by declaration, for this process: read once per domain.
pub fn declared(domain: &Domain) -> Arc<BTreeSet<String>> {
    type Read = Mutex<HashMap<PathBuf, Arc<BTreeSet<String>>>>;
    static READ: OnceLock<Read> = OnceLock::new();
    let read_ = READ.get_or_init(Read::default);
    let mut known = read_.lock().unwrap_or_else(|e| e.into_inner());
    known.entry(domain.shm_dir().to_path_buf()).or_insert_with(|| Arc::new(read(domain))).clone()
}

/// Why a reader refused a message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Refusal {
    /// Its check does not match: damaged, or of another topic.
    Wrong,
    /// It has no check: its writer does not sign.
    Unsigned,
    /// Its number goes back: a message of before, again.
    Back,
}

impl Refusal {
    fn text(self) -> &'static str {
        match self {
            Refusal::Wrong => "its check does not match: damaged, or of another topic",
            Refusal::Unsigned => "it is not signed: integrity must be declared where it is written too",
            Refusal::Back => "its number goes back: a message of before, again",
        }
    }
}

/// What a reader refused, and when it said so: counted always, said outside a step (D-47)
/// and at most every [`SAY_EVERY`].
#[derive(Debug)]
pub(crate) struct Refused {
    teller: Teller,
    // What its lines are stamped with: the clock of the domain.
    clock: Option<crate::Clock>,
    // Who reads, as the log names it, and what.
    who: String,
    topic: String,
    total: u64,
    unsaid: u64,
    last: Option<Refusal>,
    said: Option<Instant>,
}

impl Refused {
    pub(crate) fn new(teller: Teller, clock: Option<crate::Clock>, who: String, topic: &str) -> Self {
        Refused { teller, clock, who, topic: topic.to_string(), total: 0, unsaid: 0, last: None, said: None }
    }

    /// How many it refused.
    pub(crate) fn total(&self) -> u64 {
        self.total
    }

    /// Counts one; said now if it may be.
    pub(crate) fn note(&mut self, why: Refusal) {
        self.total += 1;
        self.unsaid += 1;
        self.last = Some(why);
        self.say();
    }

    /// Says what was refused and not said yet, if it may now: never inside a step, at most
    /// every [`SAY_EVERY`] (the first at once).
    pub(crate) fn say(&mut self) {
        let Some(why) = self.last else { return };
        if self.unsaid == 0 || crate::run::in_step() {
            return;
        }
        let now = Instant::now();
        if self.said.is_some_and(|at| now.saturating_duration_since(at) < SAY_EVERY) {
            return;
        }
        let text = line(format_args!(
            "refused {} message(s) of {}: {} (said at most every {} s)",
            self.unsaid,
            self.topic,
            why.text(),
            SAY_EVERY.as_secs()
        ));
        let stamp = self.clock.as_ref().map_or_else(crate::io::now_ns, |c| c.now().nanos());
        self.teller.tell(Kind::Integrity, Level::Error, &self.who, stamp, text.as_str());
        self.unsaid = 0;
        self.said = Some(now);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_list_reads_back_and_a_bad_name_is_refused() {
        use crom_core::table::DomainTable as T;
        let topics = Signed(vec!["/scan".to_string(), "/cmd_vel".to_string(), "/scan".to_string()]);
        assert_eq!(T::encode(&topics), "crom-integrity\t1\n/cmd_vel\n/scan\n");
        let back = <Signed as T>::decode(&T::encode(&topics)).unwrap();
        assert_eq!(back.0, vec!["/cmd_vel".to_string(), "/scan".to_string()]);
        assert_eq!(<Signed as T>::decode("\n  /a/b \n\n").unwrap().0, vec!["/a/b".to_string()]);
        assert!(<Signed as T>::decode("cmd_vel\n").unwrap_err().contains("'cmd_vel' is not a topic"));
        assert!(<Signed as T>::decode("/a b\n").is_err());
        assert_eq!(<Signed as T>::decode("").unwrap(), Signed::default());
    }

    #[test]
    fn what_is_refused_is_counted_and_said_at_most_every_ten_seconds() {
        let mut r = Refused::new(Teller::default(), None, "/me".into(), "/cmd_vel");
        r.note(Refusal::Wrong);
        assert_eq!((r.total(), r.unsaid), (1, 0), "the first, said at once");
        r.note(Refusal::Unsigned);
        r.note(Refusal::Back);
        assert_eq!((r.total(), r.unsaid, r.last), (3, 2, Some(Refusal::Back)), "the next ones wait");
        r.said = Some(Instant::now() - SAY_EVERY);
        r.say();
        assert_eq!((r.total(), r.unsaid), (3, 0));
        // Nothing new: nothing said.
        let said = Some(Instant::now() - SAY_EVERY);
        r.said = said;
        r.say();
        assert_eq!(r.said, said, "nothing to say");
    }
}

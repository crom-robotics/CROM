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

//! The integrity of what topics carry (D-110): which topics are checked, and what a reader
//! does with a message whose check does not match. The check itself is in
//! `crom_shm::integrity`.
//!
//! A topic is checked when the code of a port asks for it ([`crate::Options::integrity`]),
//! when its system declares it (`integrity:` in the system file, which deploy gives to the
//! domain), or when its seal does. A message that does not match is as if it had not come:
//! counted, said, kept in the black box; the freshness contract and the modes that already
//! exist react if it goes on.

use crate::blackbox::Kind;
use crate::log::Level;
use crate::report::{line, Rarely, Teller};
use crom_core::domain::Domain;
use std::collections::{BTreeSet, HashMap};
use std::path::PathBuf;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Duration;

pub use crom_shm::integrity::{topic_id, Check, Verdict};

/// How often a reader says that it keeps refusing messages, at most.
const SAY_EVERY: Duration = Duration::from_secs(10);

/// The topics a system checks (its table in the domain, D-110), one per line.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Checked(pub Vec<String>);

impl crom_core::table::DomainTable for Checked {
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
        Ok(Checked(topics))
    }
}

// What `domain` declares now: its table and its seal. Absent, valid or damaged: a damaged one
// is an error with its path, never "nothing checked" (D-166).
fn read(domain: &Domain) -> Result<BTreeSet<String>, String> {
    use crom_core::table::DomainTable as _;
    let mut topics: BTreeSet<String> = Checked::read(domain)?.unwrap_or_default().0.into_iter().collect();
    if let Some(seal) = crate::sealed::of_domain(domain)? {
        topics.extend(seal.integrity);
    }
    Ok(topics)
}

/// The topics `domain` checks by declaration, for this process: read once per domain, when
/// it reads; a failed read is not kept, and is the error of the port that needed it (D-166).
pub fn declared(domain: &Domain) -> Result<Arc<BTreeSet<String>>, String> {
    type Read = Mutex<HashMap<PathBuf, Arc<BTreeSet<String>>>>;
    static READ: OnceLock<Read> = OnceLock::new();
    let read_ = READ.get_or_init(Read::default);
    let mut known = read_.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(read) = known.get(domain.shm_dir()) {
        return Ok(read.clone());
    }
    let read = Arc::new(read(domain)?);
    known.insert(domain.shm_dir().to_path_buf(), read.clone());
    Ok(read)
}

/// Why a message was refused: by a reader, or by the daemon that carries it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refusal {
    /// Its check does not match: damaged, or of another topic.
    Wrong,
    /// It has no check: its writer adds no check.
    Unchecked,
    /// Its number goes back: a message of before, again.
    Back,
    /// Its header does not match its local check: damaged (D-166).
    Header,
    /// It could not be decoded as a message of its type (D-166).
    Malformed,
}

impl Refusal {
    /// What a check said, as a refusal: `None` if it was good.
    pub fn of(verdict: crom_shm::integrity::Verdict) -> Option<Refusal> {
        match verdict {
            crom_shm::integrity::Verdict::Good => None,
            crom_shm::integrity::Verdict::Unchecked => Some(Refusal::Unchecked),
            crom_shm::integrity::Verdict::Wrong => Some(Refusal::Wrong),
        }
    }

    /// Why, in words: the same for every reader and for the daemon.
    pub fn text(self) -> &'static str {
        match self {
            Refusal::Wrong => "its check does not match: damaged, or of another topic",
            Refusal::Unchecked => "it carries no check: integrity must be declared where it is written too",
            Refusal::Back => "its number goes back: a message of before, again",
            Refusal::Header => "its header does not match its check: damaged",
            Refusal::Malformed => "it could not be decoded as a message of its type",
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
    last: Option<Refusal>,
    rarely: Rarely,
    // Values accepted with a stamp ahead of the clock (D-166): not fresh, counted, said.
    ahead: Rarely,
    // Messages its writers' histories overwrote before it read them (D-171, rule 2), and
    // messages that never reached their writer: lost on the link between machines (D-175).
    lost: Rarely,
    lost_upstream: Rarely,
}

impl Refused {
    pub(crate) fn new(teller: Teller, clock: Option<crate::Clock>, who: String, topic: &str) -> Self {
        Self::every(teller, clock, who, topic, SAY_EVERY)
    }

    fn every(teller: Teller, clock: Option<crate::Clock>, who: String, topic: &str, every: Duration) -> Self {
        let (rarely, ahead, lost, lost_upstream) =
            (Rarely::new(every), Rarely::new(every), Rarely::new(every), Rarely::new(every));
        Refused { teller, clock, who, topic: topic.to_string(), last: None, rarely, ahead, lost, lost_upstream }
    }

    /// How many it refused.
    pub(crate) fn total(&self) -> u64 {
        self.rarely.total()
    }

    /// Counts one; said now if it may be.
    pub(crate) fn note(&mut self, why: Refusal) {
        self.rarely.count();
        self.last = Some(why);
        self.say();
    }

    /// Counts a value stamped ahead of the clock (D-166); said now if it may be.
    pub(crate) fn note_ahead(&mut self) {
        self.ahead.count();
        self.say();
    }

    /// How many values were stamped ahead of the clock.
    pub(crate) fn ahead(&self) -> u64 {
        self.ahead.total()
    }

    /// Counts `n` messages lost (D-171), of which `upstream` never reached their writer (lost
    /// on the link between machines, D-175) and the rest were overwritten in its history
    /// before they were read; said now if it may be, each with its cause.
    pub(crate) fn note_lost(&mut self, n: u64, upstream: u64) {
        let upstream = upstream.min(n);
        if n > upstream {
            self.lost.count_many(n - upstream);
        }
        if upstream > 0 {
            self.lost_upstream.count_many(upstream);
        }
        if n > 0 {
            self.say();
        }
    }

    /// How many messages were lost, whatever the cause.
    pub(crate) fn lost(&self) -> u64 {
        self.lost.total() + self.lost_upstream.total()
    }

    /// Of them, how many never reached their writer (lost on the link between machines).
    pub(crate) fn lost_upstream(&self) -> u64 {
        self.lost_upstream.total()
    }

    /// Says what was refused and not said yet, if it may now: never inside a step, at most
    /// every [`SAY_EVERY`] (the first at once).
    pub(crate) fn say(&mut self) {
        if crate::run::in_step() {
            return;
        }
        let stamp = || self.clock.as_ref().map_or_else(crate::io::now_ns, |c| c.now().nanoseconds());
        if let Some(n) = self.ahead.due() {
            let text = line(format_args!(
                "{n} message(s) of {} stamped ahead of the clock of the domain: invalid time, not fresh (said at most every {} s)",
                self.topic,
                SAY_EVERY.as_secs()
            ));
            self.teller.tell(Kind::Late, Level::Warn, &self.who, stamp(), text.as_str());
        }
        for (rarely, upstream) in [(&mut self.lost, false), (&mut self.lost_upstream, true)] {
            if let Some(n) = rarely.due() {
                let text = line(format_args!("{}", lost_words(n, &self.topic, upstream, SAY_EVERY)));
                self.teller.tell(Kind::Late, Level::Warn, &self.who, stamp(), text.as_str());
            }
        }
        let Some(why) = self.last else { return };
        let Some(n) = self.rarely.due() else { return };
        let text = line(format_args!("{}", refusal_words(n, &self.topic, "", why, SAY_EVERY)));
        self.teller.tell(Kind::Integrity, Level::Error, &self.who, stamp(), text.as_str());
    }
}

/// What losing says, by its cause: `lost <n> message(s) of <topic>: <cause> (said at most every
/// <s> s)`. Overwritten in their writer's history before they were read (D-171), or, with
/// `upstream`, lost before they reached this machine, on the link between machines (D-175).
/// Allocates nothing.
pub fn lost_words(n: u64, topic: &str, upstream: bool, every: std::time::Duration) -> impl std::fmt::Display + '_ {
    struct Words<'a>(u64, &'a str, bool, u64);
    impl std::fmt::Display for Words<'_> {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            let cause = if self.2 {
                "never reached this machine: lost on the link between machines (a link cut or congested; \
                 counted by the gateway)"
            } else {
                "overwritten in their writer's history before they were read (read more often, or a deeper history)"
            };
            write!(f, "lost {} message(s) of {}: {cause} (said at most every {} s)", self.0, self.1, self.3)
        }
    }
    Words(n, topic, upstream, every.as_secs())
}

/// What refusing says, for a reader and for the daemon alike: `refused <n> message(s) of
/// <topic>[ <way>]: <why> (said at most every <s> s)`. Allocates nothing.
pub fn refusal_words<'a>(
    n: u64,
    topic: &'a str,
    way: &'a str,
    why: Refusal,
    every: std::time::Duration,
) -> impl std::fmt::Display + 'a {
    struct Words<'a>(u64, &'a str, &'a str, Refusal, u64);
    impl std::fmt::Display for Words<'_> {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            let space = if self.2.is_empty() { "" } else { " " };
            write!(
                f,
                "refused {} message(s) of {}{space}{}: {} (said at most every {} s)",
                self.0,
                self.1,
                self.2,
                self.3.text(),
                self.4
            )
        }
    }
    Words(n, topic, way, why, every.as_secs())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_list_reads_back_and_a_bad_name_is_refused() {
        use crom_core::table::DomainTable as T;
        let topics = Checked(vec!["/scan".to_string(), "/cmd_vel".to_string(), "/scan".to_string()]);
        assert_eq!(T::encode(&topics), "crom-integrity\t1\n/cmd_vel\n/scan\n");
        let back = <Checked as T>::decode(&T::encode(&topics)).unwrap();
        assert_eq!(back.0, vec!["/cmd_vel".to_string(), "/scan".to_string()]);
        assert_eq!(<Checked as T>::decode("\n  /a/b \n\n").unwrap().0, vec!["/a/b".to_string()]);
        assert!(<Checked as T>::decode("cmd_vel\n").unwrap_err().contains("'cmd_vel' is not a topic"));
        assert!(<Checked as T>::decode("/a b\n").is_err());
        assert_eq!(<Checked as T>::decode("").unwrap(), Checked::default());
    }

    #[test]
    fn what_is_refused_is_counted_and_said_at_most_every_ten_seconds() {
        let every = Duration::from_millis(50);
        let mut r = Refused::every(Teller::default(), None, "/me".into(), "/cmd_vel", every);
        r.note(Refusal::Wrong);
        assert_eq!(r.total(), 1);
        assert_eq!(r.rarely.clone().due(), None, "the first, said at once");
        r.note(Refusal::Unchecked);
        r.note(Refusal::Back);
        assert_eq!((r.total(), r.last), (3, Some(Refusal::Back)), "the next ones wait");
        std::thread::sleep(every + Duration::from_millis(10));
        assert_eq!(r.rarely.clone().due(), Some(2), "two wait to be said");
        r.say();
        assert_eq!(r.rarely.clone().due(), None, "said");
        // Nothing new: nothing said, however long.
        std::thread::sleep(every + Duration::from_millis(10));
        r.say();
        assert_eq!(r.total(), 3);
        // The words, for a reader and for the daemon.
        let words = refusal_words(2, "/scan", "from outside", Refusal::Wrong, SAY_EVERY).to_string();
        assert_eq!(words, "refused 2 message(s) of /scan from outside: its check does not match: damaged, or of another topic (said at most every 10 s)");
        let words = refusal_words(1, "/scan", "", Refusal::Back, SAY_EVERY).to_string();
        assert!(words.starts_with("refused 1 message(s) of /scan: its number goes back"), "{words}");
    }

    #[test]
    fn what_is_lost_is_counted_and_said_by_its_cause() {
        let every = Duration::from_millis(50);
        let mut r = Refused::every(Teller::default(), None, "/me".into(), "/scan", every);
        r.note_lost(0, 0);
        assert_eq!(r.lost(), 0);
        // 5 lost, 2 of them on the link: each cause counted apart, the sum is what was lost.
        r.note_lost(5, 2);
        assert_eq!((r.lost(), r.lost.total(), r.lost_upstream.total()), (5, 3, 2));
        // A relay never says more than was lost.
        r.note_lost(1, 9);
        assert_eq!((r.lost(), r.lost.total(), r.lost_upstream.total()), (6, 3, 3));
        r.note_lost(4, 0);
        assert_eq!((r.lost(), r.lost.total(), r.lost_upstream.total()), (10, 7, 3));
        let here = lost_words(4, "/scan", false, SAY_EVERY).to_string();
        assert_eq!(here, "lost 4 message(s) of /scan: overwritten in their writer's history before they were read (read more often, or a deeper history) (said at most every 10 s)");
        let link = lost_words(2, "/scan", true, SAY_EVERY).to_string();
        assert!(
            link.starts_with(
                "lost 2 message(s) of /scan: never reached this machine: lost on the link between machines"
            ),
            "{link}"
        );
    }
}

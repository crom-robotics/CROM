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

//! How far a long step of a deploy is: what is measured, never a guess. A step tells it as
//! often as it likes; [`Track`] decides when it is worth saying.

use std::time::{Duration, Instant};

/// What a step counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unit {
    /// Packages built or installed.
    Packages,
    /// Bytes brought or sent.
    Bytes,
    /// Processes that run.
    Processes,
}

impl Unit {
    /// Its name in `crom deploy --json`.
    pub fn word(self) -> &'static str {
        match self {
            Unit::Packages => "packages",
            Unit::Bytes => "bytes",
            Unit::Processes => "processes",
        }
    }
}

/// How far a step is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Far<'a> {
    /// What is done, in `unit`.
    pub done: u64,
    /// Of how much, when it is known.
    pub total: Option<u64>,
    /// What is counted.
    pub unit: Unit,
    /// What it is at now; nothing if it does not say.
    pub what: &'a str,
    /// Whether what works underneath gave a sign of life since the last time.
    pub heard: bool,
}

/// Whoever wants to know how far a step is.
pub type Tell<'a> = &'a mut dyn FnMut(Far<'_>);

/// What is worth saying of a step that tells how far it is.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct News {
    /// Since the step began.
    pub elapsed: Duration,
    /// Since something moved or gave a sign of life.
    pub quiet: Duration,
}

/// Follows a step: what it told last, when it last moved, and when that was said.
#[derive(Debug)]
pub struct Track {
    began: Instant,
    moved: Instant,
    said: Option<Instant>,
    last: (u64, String),
    told: (u64, String),
}

impl Track {
    /// A step that begins `now`.
    pub fn new(now: Instant) -> Track {
        Track { began: now, moved: now, said: None, last: Default::default(), told: Default::default() }
    }

    /// The step is at `far`, `now`: what to say of it, if it is time. What changed is said
    /// at most once every `changed`; what did not, every `same`, so that it is seen alive.
    pub fn at(&mut self, far: Far<'_>, now: Instant, changed: Duration, same: Duration) -> Option<News> {
        let moved = self.last.0 != far.done || self.last.1 != far.what;
        if moved {
            self.last = (far.done, far.what.to_string());
        }
        if moved || far.heard {
            self.moved = now;
        }
        let wait = if self.last == self.told { same } else { changed };
        if now.duration_since(self.said.unwrap_or(self.began)) < wait {
            return None;
        }
        self.said = Some(now);
        self.told.clone_from(&self.last);
        Some(News { elapsed: now.duration_since(self.began), quiet: now.duration_since(self.moved) })
    }
}

/// Silence shorter than this is nothing to say to a person.
const QUIET: Duration = Duration::from_secs(30);

/// `far` for a person: `6 of 33 packages, crom_std_msgs (18 %, 1 min 40 s)`.
pub fn text(far: Far<'_>, news: &News) -> String {
    let mb = |b: u64| b as f64 / 1e6;
    let mut out = match (far.unit, far.total) {
        (Unit::Bytes, Some(t)) => format!("{:.0} of {:.0} MB", mb(far.done), mb(t)),
        (Unit::Bytes, None) => format!("{:.0} MB", mb(far.done)),
        (u, Some(t)) => format!("{} of {t} {}", far.done, u.word()),
        (u, None) => format!("{} {}", far.done, u.word()),
    };
    if !far.what.is_empty() {
        out.push_str(&format!(", {}", far.what));
    }
    out.push_str(" (");
    if let Some(p) = percent(far) {
        out.push_str(&format!("{p} %, "));
    }
    out.push_str(&seconds(news.elapsed));
    if news.quiet >= QUIET {
        out.push_str(&format!(", nothing new for {}", seconds(news.quiet)));
    }
    out.push(')');
    out
}

// The part done, never more than all of it; none when it is not known of how much.
fn percent(far: Far<'_>) -> Option<u64> {
    let total = far.total.filter(|t| *t > 0)?;
    Some((u128::from(far.done.min(total)) * 100 / u128::from(total)) as u64)
}

// `40 s`, `1 min 40 s`, `1 h 2 min`.
fn seconds(d: Duration) -> String {
    let s = d.as_secs();
    match (s / 3600, s / 60 % 60, s % 60) {
        (0, 0, s) => format!("{s} s"),
        (0, m, s) => format!("{m} min {s} s"),
        (h, m, _) => format!("{h} h {m} min"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn far(done: u64, what: &str, heard: bool) -> Far<'_> {
        Far { done, total: Some(33), unit: Unit::Packages, what, heard }
    }

    #[test]
    fn what_changed_is_said_soon_and_what_did_not_now_and_then() {
        let t0 = Instant::now();
        let s = |n: u64| t0 + Duration::from_secs(n);
        let (changed, same) = (Duration::from_secs(1), Duration::from_secs(5));
        let mut t = Track::new(t0);
        assert_eq!(t.at(far(0, "a", true), t0, changed, same), None, "a step that ends at once says nothing");
        let news = t.at(far(0, "a", true), s(1), changed, same).unwrap();
        assert_eq!((news.elapsed.as_secs(), news.quiet.as_secs()), (1, 0));
        // Nothing moves: said again after five seconds, with how long it has been quiet.
        assert_eq!(t.at(far(0, "a", false), s(3), changed, same), None);
        assert_eq!(t.at(far(0, "a", false), s(6), changed, same).unwrap().quiet.as_secs(), 5);
        // The tool said something: alive, not quiet, and nothing new to say yet.
        assert_eq!(t.at(far(0, "a", true), s(8), changed, same), None);
        assert_eq!(t.at(far(0, "a", false), s(11), changed, same).unwrap().quiet.as_secs(), 3);
        // A change too soon after is not lost: it is said at the next chance.
        assert!(t.at(far(1, "b", false), s(11), changed, same).is_none());
        assert!(t.at(far(1, "b", false), s(12), changed, same).is_some());
        // The same count with another name is a change.
        assert!(t.at(far(1, "c", false), s(13), changed, same).is_some());
    }

    #[test]
    fn a_person_reads_how_far_it_is() {
        let news = |e, q| News { elapsed: Duration::from_secs(e), quiet: Duration::from_secs(q) };
        assert_eq!(
            text(far(6, "crom_std_msgs", true), &news(100, 2)),
            "6 of 33 packages, crom_std_msgs (18 %, 1 min 40 s)"
        );
        assert_eq!(
            text(far(6, "x", true), &news(100, 45)),
            "6 of 33 packages, x (18 %, 1 min 40 s, nothing new for 45 s)"
        );
        let bytes = Far { done: 120_400_000, total: Some(690_000_000), unit: Unit::Bytes, what: "", heard: true };
        assert_eq!(text(bytes, &news(9, 0)), "120 of 690 MB (17 %, 9 s)");
        assert_eq!(text(Far { total: None, ..bytes }, &news(3725, 0)), "120 MB (1 h 2 min)");
        // More than it was said to be is all of it; nothing to do has no percentage.
        assert_eq!(percent(far(40, "", true)), Some(100));
        assert_eq!(percent(Far { total: Some(0), ..bytes }), None);
        assert_eq!(percent(Far { done: u64::MAX, total: Some(u64::MAX), ..bytes }), Some(100));
        let up = Far { done: 5, total: None, unit: Unit::Processes, what: "", heard: true };
        assert_eq!(text(up, &news(1, 0)), "5 processes (1 s)");
    }
}

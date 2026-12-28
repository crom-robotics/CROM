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

//! The order and the activation of the activities of a machine, as the system declares
//! them (D-49 (2)): a table in the domain that the core reads when a run starts, so that
//! whoever integrates the system decides without touching the code of any component.
//!
//! One line per activity, fields apart by tabs:
//! `order <name> <place> <activity> <period ns> <offset ns>`: in each period, after those
//! of lower place, starting `offset` after the start of the period on the monotonic clock
//! of the machine; `on <activity> <topic>`: when its input `topic` has new data.

use crom_core::domain::Domain;
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Duration;

/// The variable that names the table of a process, when it has its own (a release).
pub const VARIABLE: &str = "CROM_SCHEDULE";

/// How an activity is run, as the table says.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Entry {
    /// In an order: every `period`, `offset` after the start of the period.
    Order {
        /// The name of the order.
        name: String,
        /// Its place in it, from 0.
        place: usize,
        /// The activity: `/component` or `/component:activity`.
        activity: String,
        /// The period of the whole order.
        period: Duration,
        /// When it starts within the period.
        offset: Duration,
    },
    /// When its input `topic` has new data.
    On {
        /// The activity.
        activity: String,
        /// The topic that wakes it.
        topic: String,
        /// The least time between two activations (`at_most`): data that comes sooner waits.
        at_most: Option<Duration>,
    },
}

impl Entry {
    /// The activity it is of.
    pub fn activity(&self) -> &str {
        match self {
            Entry::Order { activity, .. } | Entry::On { activity, .. } => activity,
        }
    }

    /// As `crom ps` says it: `order control #2, +3 ms` or `on /goals`.
    pub fn describe(&self) -> String {
        match self {
            Entry::Order { name, place, offset, .. } => {
                let ms = offset.as_secs_f64() * 1e3;
                format!("order {name} #{}, +{ms:.3} ms", place + 1).replace(".000 ms", " ms")
            }
            Entry::On { topic, at_most: None, .. } => format!("on {topic}"),
            Entry::On { topic, at_most: Some(gap), .. } => {
                format!("on {topic}, at most every {}", crom_core::units::duration_text(*gap))
            }
        }
    }
}

/// The table of a machine.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Table {
    /// Its entries, at most one per activity.
    pub entries: Vec<Entry>,
}

impl Table {
    /// The table that rules the activities of `domain`: the file `CROM_SCHEDULE` names if it
    /// is set (what a release of `crom deploy` gives each of its processes, there before any
    /// of them starts), else the one in the domain (`crom schedule set`). Empty if there is
    /// none; one that does not read is an error, for the caller to say (each activity then
    /// runs as its code says, as without one).
    pub fn effective(domain: &Domain) -> Result<Table, String> {
        use crom_core::table::DomainTable as _;
        match std::env::var_os(VARIABLE).filter(|v| !v.is_empty()) {
            Some(file) => match std::fs::read_to_string(&file) {
                Ok(text) => {
                    Table::decode(&text).map_err(|e| format!("schedule: {}: {e}", PathBuf::from(&file).display()))
                }
                Err(e) => Err(format!("schedule: cannot read {}: {e}", PathBuf::from(&file).display())),
            },
            None => Table::read(domain).map(Option::unwrap_or_default),
        }
    }

    /// What it says of `activity`.
    pub fn of(&self, activity: &str) -> Option<&Entry> {
        self.entries.iter().find(|e| e.activity() == activity)
    }

    /// As text, one line per entry.
    pub fn encode(&self) -> String {
        let mut w = crom_core::record::Writer::new("schedule", 1);
        for e in &self.entries {
            match e {
                Entry::Order { name, place, activity, period, offset } => w.line(&[
                    "order".to_string(),
                    name.clone(),
                    place.to_string(),
                    activity.clone(),
                    period.as_nanos().to_string(),
                    offset.as_nanos().to_string(),
                ]),
                Entry::On { activity, topic, at_most: None } => w.line(&["on", activity, topic]),
                // The gap, when there is one: a reader of before says it does not read it.
                Entry::On { activity, topic, at_most: Some(gap) } => {
                    w.line(&["on".to_string(), activity.clone(), topic.clone(), gap.as_nanos().to_string()])
                }
            };
        }
        w.finish()
    }

    /// Reads what [`Table::encode`] wrote; a line that does not read is an error, with it.
    pub fn decode(text: &str) -> Result<Table, String> {
        let (_, lines) = crom_core::record::read(text, "schedule", 1).map_err(|e| e.where_why())?;
        let mut entries = Vec::new();
        for line in &lines {
            let n = line.number - 1;
            let f: Vec<&str> = line.fields.iter().map(String::as_str).collect();
            let bad = || format!("line {}: '{}' is not an entry of a schedule", n + 1, f.join(" "));
            let nanos = |s: &str| s.parse::<u64>().ok().map(Duration::from_nanos).ok_or_else(bad);
            let entry = match f.as_slice() {
                ["order", name, place, activity, period, offset] if activity.starts_with('/') => Entry::Order {
                    name: name.to_string(),
                    place: place.parse().map_err(|_| bad())?,
                    activity: activity.to_string(),
                    period: nanos(period)?.max(Duration::from_nanos(1)),
                    offset: nanos(offset)?,
                },
                ["on", activity, topic] if activity.starts_with('/') && topic.starts_with('/') => {
                    Entry::On { activity: activity.to_string(), topic: topic.to_string(), at_most: None }
                }
                ["on", activity, topic, gap] if activity.starts_with('/') && topic.starts_with('/') => Entry::On {
                    activity: activity.to_string(),
                    topic: topic.to_string(),
                    at_most: Some(nanos(gap).ok().filter(|g| !g.is_zero()).ok_or_else(bad)?),
                },
                _ => return Err(bad()),
            };
            if entries.iter().any(|e: &Entry| e.activity() == entry.activity()) {
                return Err(format!("line {}: {} has two entries", n + 1, entry.activity()));
            }
            entries.push(entry);
        }
        Ok(Table { entries })
    }
}

/// The instants `origin + offset + k·period` (`k` ≥ 0) of the activities that share an
/// origin (D-179): those of a run (its start), and those of an order of the system file (the
/// monotonic clock of the machine, origin 0, shared by its processes: D-49 (2)). An offset of
/// a period or more wraps. From `now` (monotonic nanoseconds, not before `origin`): how long
/// until the next one (now if on it), and how long since the last one (none before the first).
pub fn on_grid(now: u64, origin: u64, period: Duration, offset: Duration) -> (u64, Option<u64>) {
    let period = crom_shm::ns_of(period).max(1);
    let offset = u64::try_from(offset.as_nanos()).unwrap_or(0) % period;
    let first = origin.saturating_add(offset);
    if now <= first {
        return (first - now, (now == first).then_some(0));
    }
    let since = (now - first) % period;
    ((period - since) % period, Some(since))
}

/// One place of an order in this process (D-49 (2), relay): who runs it here, and the
/// last period it finished.
#[derive(Debug, Default)]
pub(crate) struct Place {
    pub(crate) relay: crom_shm::Relay,
    present: AtomicUsize,
}

impl Place {
    /// Whether some cycle of this process runs it.
    pub(crate) fn present(&self) -> bool {
        self.present.load(Ordering::Acquire) > 0
    }
}

// By domain (its status directory), order and place.
type Places = Mutex<HashMap<(PathBuf, String, usize), Arc<Place>>>;

fn place_of(domain: &Domain, order: &str, place: usize) -> Arc<Place> {
    static PLACES: OnceLock<Places> = OnceLock::new();
    let places = PLACES.get_or_init(Places::default);
    let mut places = places.lock().unwrap_or_else(|e| e.into_inner());
    places.entry((domain.status_dir(), order.to_string(), place)).or_default().clone()
}

/// A cycle's own place in an order and the place before it, in this process: it passes
/// its own when a step ends; it starts as soon as the one before passes, if it runs here.
#[derive(Debug)]
pub(crate) struct Relays {
    pub(crate) own: Arc<Place>,
    pub(crate) before: Option<Arc<Place>>,
}

impl Relays {
    /// The relays of place `place` of `order` in `domain`, which this process now runs.
    pub(crate) fn join(domain: &Domain, order: &str, place: usize) -> Self {
        let own = place_of(domain, order, place);
        own.present.fetch_add(1, Ordering::AcqRel);
        let before = place.checked_sub(1).map(|before| place_of(domain, order, before));
        Relays { own, before }
    }

    /// The place before, when this process runs it.
    pub(crate) fn before_here(&self) -> Option<&Place> {
        self.before.as_deref().filter(|before| before.present())
    }
}

impl Drop for Relays {
    fn drop(&mut self) {
        self.own.present.fetch_sub(1, Ordering::AcqRel);
    }
}

/// The number of the period whose start, plus `offset`, is `at` (monotonic ns), on the grid
/// of `period`: the same for every place of an order.
pub(crate) fn period_number(at: u64, period: Duration, offset: Duration) -> u64 {
    let period = crom_shm::ns_of(period).max(1);
    let offset = u64::try_from(offset.as_nanos()).unwrap_or(0) % period;
    // Rounded: an instant a little off the grid is still its period.
    at.saturating_sub(offset).saturating_add(period / 2) / period
}

impl crom_core::table::DomainTable for Table {
    const KIND: &'static str = "schedule";
    fn path(domain: &Domain) -> PathBuf {
        domain.schedule_table()
    }
    fn encode(&self) -> String {
        Table::encode(self)
    }
    fn decode(text: &str) -> Result<Self, String> {
        Table::decode(text)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_table_reads_back_and_what_does_not_read_is_said() {
        let t = Table {
            entries: vec![
                Entry::Order {
                    name: "control".into(),
                    place: 1,
                    activity: "/localizer:rt".into(),
                    period: Duration::from_millis(10),
                    offset: Duration::from_millis(3),
                },
                Entry::On { activity: "/planner".into(), topic: "/goals".into(), at_most: None },
                Entry::On {
                    activity: "/mapper".into(),
                    topic: "/scan".into(),
                    at_most: Some(Duration::from_millis(50)),
                },
            ],
        };
        assert_eq!(t.of("/mapper").map(Entry::describe), Some("on /scan, at most every 50ms".into()));
        assert_eq!(Table::decode(&t.encode()), Ok(t.clone()));
        assert_eq!(t.of("/planner").map(Entry::describe), Some("on /goals".into()));
        assert_eq!(t.of("/localizer:rt").map(Entry::describe), Some("order control #2, +3 ms".into()));
        assert_eq!(t.of("/nobody"), None);
        assert_eq!(Table::decode(""), Ok(Table::default()));
        for bad in [
            "order\tc\tx\t/a\t1\t0",
            "order\tc\t0\ta\t1\t0",
            "on\t/a\tgoals",
            "nonsense",
            "on\t/a",
            "on\t/a\t/b\t0",
            "on\t/a\t/b\tsoon",
        ] {
            assert!(Table::decode(bad).unwrap_err().contains("line 1"), "{bad}");
        }
        assert!(Table::decode("on\t/a\t/x\non\t/a\t/y\n").unwrap_err().contains("/a has two entries"));
    }

    #[test]
    fn the_first_start_is_the_next_period_of_the_machine_plus_the_offset() {
        let ms = |n: u64| n * 1_000_000;
        let p = Duration::from_millis(10);
        let next = |now, offset| on_grid(now, 0, p, Duration::from_millis(offset)).0;
        // Before the offset in this period: wait until it.
        assert_eq!(next(ms(101), 3), ms(2));
        // Past it: the next period.
        assert_eq!(next(ms(105), 3), ms(8));
        // On it exactly: now.
        assert_eq!(next(ms(103), 3), 0);
        // An offset longer than the period wraps.
        assert_eq!(next(ms(101), 13), ms(2));
        // Two processes that ask at different times start on the same grid.
        let a = ms(1234) + next(ms(1234), 2);
        let b = ms(5678) + next(ms(5678), 2);
        assert_eq!(a % ms(10), b % ms(10));
        assert_eq!(on_grid(7, 0, Duration::ZERO, Duration::ZERO).0, 0, "a period of zero is one nanosecond");
    }

    #[test]
    fn a_run_shares_its_origin_and_an_offset_shifts_from_it() {
        let ms = |n: u64| n * 1_000_000;
        let p = Duration::from_millis(200);
        let origin = ms(1_000);
        // At the origin: now, and it is the instant just reached.
        assert_eq!(on_grid(origin, origin, p, Duration::ZERO), (0, Some(0)));
        // A thread that comes a little after: the instant was 30 us ago, the next in a period.
        assert_eq!(on_grid(origin + 30_000, origin, p, Duration::ZERO), (ms(200) - 30_000, Some(30_000)));
        // With an offset: nothing before it, then its own grid.
        assert_eq!(on_grid(origin + ms(10), origin, p, Duration::from_millis(40)), (ms(30), None));
        assert_eq!(on_grid(origin + ms(250), origin, p, Duration::from_millis(40)), (ms(190), Some(ms(10))));
        // Two activities of the run that start at different times fall on the same instants.
        let a = ms(1_003) + on_grid(ms(1_003), origin, p, Duration::ZERO).0;
        let b = ms(1_777) + on_grid(ms(1_777), origin, p, Duration::ZERO).0;
        assert_eq!((a - origin) % ms(200), 0);
        assert_eq!((b - origin) % ms(200), 0);
    }
}

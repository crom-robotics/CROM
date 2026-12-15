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
use std::path::PathBuf;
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
            Entry::On { topic, .. } => format!("on {topic}"),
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
    /// Where the table of `domain` is.
    pub fn path(domain: &Domain) -> PathBuf {
        domain.shm_dir().join(".schedule")
    }

    /// The table of `domain`: the file `CROM_SCHEDULE` names if it is set (what a release of
    /// `crom deploy` gives each of its processes, there before any of them starts), else
    /// the one in the domain (`crom schedule set`). Empty if there is none or it does not
    /// read: then each activity runs as its code says, as without one.
    pub fn read(domain: &Domain) -> Table {
        let path =
            std::env::var_os(VARIABLE).filter(|v| !v.is_empty()).map_or_else(|| Self::path(domain), PathBuf::from);
        std::fs::read_to_string(path).ok().and_then(|t| Table::decode(&t).ok()).unwrap_or_default()
    }

    /// Writes it for `domain`, whole or not at all.
    pub fn write(&self, domain: &Domain) -> std::io::Result<()> {
        let path = Self::path(domain);
        std::fs::create_dir_all(domain.shm_dir())?;
        let tmp = path.with_extension("partial");
        std::fs::write(&tmp, self.encode())?;
        std::fs::rename(&tmp, &path)
    }

    /// Takes the table of `domain` away; nothing if there is none.
    pub fn remove(domain: &Domain) -> std::io::Result<()> {
        match std::fs::remove_file(Self::path(domain)) {
            Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(e),
            _ => Ok(()),
        }
    }

    /// What it says of `activity`.
    pub fn of(&self, activity: &str) -> Option<&Entry> {
        self.entries.iter().find(|e| e.activity() == activity)
    }

    /// As text, one line per entry.
    pub fn encode(&self) -> String {
        self.entries
            .iter()
            .map(|e| match e {
                Entry::Order { name, place, activity, period, offset } => {
                    format!("order\t{name}\t{place}\t{activity}\t{}\t{}\n", period.as_nanos(), offset.as_nanos())
                }
                Entry::On { activity, topic } => format!("on\t{activity}\t{topic}\n"),
            })
            .collect()
    }

    /// Reads what [`Table::encode`] wrote; a line that does not read is an error, with it.
    pub fn decode(text: &str) -> Result<Table, String> {
        let mut entries = Vec::new();
        for (n, line) in text.lines().enumerate().filter(|(_, l)| !l.trim().is_empty()) {
            let bad = || format!("line {}: '{line}' is not an entry of a schedule", n + 1);
            let f: Vec<&str> = line.split('\t').collect();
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
                    Entry::On { activity: activity.to_string(), topic: topic.to_string() }
                }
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

/// When the first cycle of an activity in an order starts: the next start of a period on
/// the monotonic clock of the machine (shared by its processes) plus its offset, from `now`
/// (monotonic nanoseconds). In nanoseconds from `now`.
pub fn first_start(now: u64, period: Duration, offset: Duration) -> u64 {
    let period = u64::try_from(period.as_nanos()).unwrap_or(u64::MAX).max(1);
    let offset = u64::try_from(offset.as_nanos()).unwrap_or(0) % period;
    // The start of this period with its offset, or of the next if it already passed.
    let base = now - now % period + offset;
    if base >= now {
        base - now
    } else {
        base + period - now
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
                Entry::On { activity: "/planner".into(), topic: "/goals".into() },
            ],
        };
        assert_eq!(Table::decode(&t.encode()), Ok(t.clone()));
        assert_eq!(t.of("/planner").map(Entry::describe), Some("on /goals".into()));
        assert_eq!(t.of("/localizer:rt").map(Entry::describe), Some("order control #2, +3 ms".into()));
        assert_eq!(t.of("/nobody"), None);
        assert_eq!(Table::decode(""), Ok(Table::default()));
        for bad in ["order\tc\tx\t/a\t1\t0", "order\tc\t0\ta\t1\t0", "on\t/a\tgoals", "nonsense", "on\t/a"] {
            assert!(Table::decode(bad).unwrap_err().contains("line 1"), "{bad}");
        }
        assert!(Table::decode("on\t/a\t/x\non\t/a\t/y\n").unwrap_err().contains("/a has two entries"));
    }

    #[test]
    fn the_first_start_is_the_next_period_of_the_machine_plus_the_offset() {
        let ms = |n: u64| n * 1_000_000;
        let p = Duration::from_millis(10);
        // Before the offset in this period: wait until it.
        assert_eq!(first_start(ms(101), p, Duration::from_millis(3)), ms(2));
        // Past it: the next period.
        assert_eq!(first_start(ms(105), p, Duration::from_millis(3)), ms(8));
        // On it exactly: now.
        assert_eq!(first_start(ms(103), p, Duration::from_millis(3)), 0);
        // An offset longer than the period wraps.
        assert_eq!(first_start(ms(101), p, Duration::from_millis(13)), ms(2));
        // Two processes that ask at different times start on the same grid.
        let a = ms(1234) + first_start(ms(1234), p, Duration::from_millis(2));
        let b = ms(5678) + first_start(ms(5678), p, Duration::from_millis(2));
        assert_eq!(a % ms(10), b % ms(10));
        assert_eq!(first_start(7, Duration::ZERO, Duration::ZERO), 0, "a period of zero is one nanosecond");
    }
}

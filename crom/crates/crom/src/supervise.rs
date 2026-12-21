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

//! Supervised restart (D-112): what falls is put back to work, a bounded number of times
//! in a window; past that, it is lost, and the modes of the system react.
//!
//! This module is the rule, pure: the table the system declares (`restart:`), how it is
//! kept in a domain, and what to do with a component given what is seen of it. The daemon
//! applies it (`cromd`), with the transitions of [`crate::manage`].

use crate::State;
use crom_core::domain::Domain;
use std::collections::{BTreeMap, VecDeque};
use std::path::PathBuf;
use std::time::{Duration, Instant};

/// How long a component whose process died may take to come back, if not said.
pub const GRACE: Duration = Duration::from_secs(5);

/// The limits of a declaration: restarts, and the windows of time.
pub const MAX_RESTARTS: u32 = 100;
/// The shortest window or grace.
pub const SHORTEST: Duration = Duration::from_secs(1);
/// The longest window or grace.
pub const LONGEST: Duration = Duration::from_secs(3600);

/// How a component is restarted: at most `max` times in `within`; its process has `grace`
/// to come back.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Policy {
    /// Restarts allowed in the window.
    pub max: u32,
    /// The window.
    pub within: Duration,
    /// How long its process may take to come back.
    pub grace: Duration,
}

impl Policy {
    /// What is wrong with it, if anything.
    pub fn check(&self) -> Result<(), String> {
        if !(1..=MAX_RESTARTS).contains(&self.max) {
            return Err(format!("max {} is not from 1 to {MAX_RESTARTS}", self.max));
        }
        for (what, d) in [("within", self.within), ("grace", self.grace)] {
            if !(SHORTEST..=LONGEST).contains(&d) {
                return Err(format!("{what} {} ms is not from 1 s to 1 h", d.as_millis()));
            }
        }
        Ok(())
    }
}

/// The components a system restarts, each with its policy.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Table {
    /// By full name.
    pub components: BTreeMap<String, Policy>,
}

impl Table {
    /// As text: one component per line, its restarts, window and grace (nanoseconds).
    pub fn encode(&self) -> String {
        let mut w = crom_core::record::Writer::new("restart", 1);
        for (c, p) in &self.components {
            w.line(&[c.clone(), p.max.to_string(), p.within.as_nanos().to_string(), p.grace.as_nanos().to_string()]);
        }
        w.finish()
    }

    /// Reads what [`Table::encode`] wrote, checking every line.
    pub fn decode(text: &str) -> Result<Table, String> {
        let (_, lines) = crom_core::record::read(text, "restart", 1).map_err(|e| e.where_why())?;
        let mut components = BTreeMap::new();
        for line in &lines {
            let bad = |why: String| format!("line {}: {why}", line.number);
            let f: Vec<&str> = line.fields.iter().map(String::as_str).collect();
            let [component, max, within, grace] = f.as_slice() else {
                return Err(bad(format!("'{}' is not a component and its restarts", f.join(" "))));
            };
            crom_core::names::validate_fqn(component).map_err(|e| bad(format!("'{component}': {e}")))?;
            let nanos = |s: &str| s.parse::<u64>().map(Duration::from_nanos).map_err(|_| bad(format!("'{s}'")));
            let policy = Policy {
                max: max.parse().map_err(|_| bad(format!("'{max}' is not a number")))?,
                within: nanos(within)?,
                grace: nanos(grace)?,
            };
            policy.check().map_err(|e| bad(format!("{component}: {e}")))?;
            if components.insert(component.to_string(), policy).is_some() {
                return Err(bad(format!("{component} twice")));
            }
        }
        Ok(Table { components })
    }
}

/// What the daemon says of each supervised component, for `crom ps` and `crom restart`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Said {
    /// Its full name.
    pub component: String,
    /// Restarts in its window now.
    pub restarts: usize,
    /// Its policy.
    pub policy: Policy,
    /// Why it is lost, if it is.
    pub lost: Option<String>,
}

impl Said {
    /// Where the daemon of `domain` says it.
    pub fn path(domain: &Domain) -> PathBuf {
        domain.daemon_restarts()
    }

    /// All of them, as text: one per line.
    pub fn encode(all: &[Said]) -> String {
        let mut w = crom_core::record::Writer::new("restart-said", 1);
        for s in all {
            let p = s.policy;
            w.line(&[
                s.component.clone(),
                s.restarts.to_string(),
                p.max.to_string(),
                p.within.as_nanos().to_string(),
                p.grace.as_nanos().to_string(),
                s.lost.clone().unwrap_or_default(),
            ]);
        }
        w.finish()
    }

    /// What [`Said::encode`] wrote; lines that do not read are left out.
    pub fn decode(text: &str) -> Vec<Said> {
        let Ok((_, lines)) = crom_core::record::read(text, "restart-said", 1) else { return Vec::new() };
        lines
            .iter()
            .filter_map(|line| {
                let [component, restarts, max, within, grace, lost] = line.fields.as_slice() else { return None };
                Some(Said {
                    component: component.to_string(),
                    restarts: restarts.parse().ok()?,
                    policy: Policy {
                        max: max.parse().ok()?,
                        within: Duration::from_nanos(within.parse().ok()?),
                        grace: Duration::from_nanos(grace.parse().ok()?),
                    },
                    lost: (!lost.is_empty()).then(|| lost.to_string()),
                })
            })
            .collect()
    }

    /// What the daemon of `domain` says now; nothing if it says nothing.
    pub fn read(domain: &Domain) -> Vec<Said> {
        std::fs::read_to_string(Self::path(domain)).map(|t| Self::decode(&t)).unwrap_or_default()
    }

    /// In words: `/pilot 1 of 3 in 60 s`, `/camera lost (why)`.
    pub fn text(&self) -> String {
        match &self.lost {
            Some(why) => format!("{} lost ({why})", self.component),
            None => format!(
                "{} {} of {} in {} s",
                self.component,
                self.restarts,
                self.policy.max,
                self.policy.within.as_secs()
            ),
        }
    }
}

/// What the daemon sees of a component.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Seen {
    /// Active.
    Working,
    /// Not active, with no cause: somebody took it there on purpose. Left as it is.
    Aside,
    /// Not active with a cause (a reaction took it out): it fell.
    Fell(String),
    /// Active, but stuck in a step (D-104): no transition gets it out. Left to its process
    /// (`on_stuck(Exit)` ends it, and what restarts processes brings it back) and to the modes.
    Stuck(String),
    /// Its process is not running.
    Down,
}

impl Seen {
    /// From what its page says ([`crate::manage::look`]): `None` when its process is not
    /// running. Stuck is what its page says it is (a word of its own), not a text.
    pub fn of(look: Option<&crate::manage::Look>) -> Seen {
        let Some(look) = look else { return Seen::Down };
        match (look.state, look.stuck) {
            (Some(State::Active), Some(took)) => Seen::Stuck(if look.cause.is_empty() {
                format!("stuck in its step for {} ms", took.as_millis())
            } else {
                look.cause.clone()
            }),
            (Some(State::Active) | None, _) => Seen::Working,
            (Some(_), _) if look.cause.is_empty() => Seen::Aside,
            (Some(_), _) => Seen::Fell(look.cause.clone()),
        }
    }
}

/// What to do with a component.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Action {
    /// Nothing.
    Nothing,
    /// Put it back to work: why it was out.
    Restore(String),
    /// Its process came back already at work: one restart, counted, nothing to do.
    CameBack,
    /// It is lost from now on: why.
    GiveUp(String),
}

/// What is known of one supervised component, over time.
#[derive(Debug, Clone)]
pub struct Watch {
    policy: Policy,
    // When each restart of the window was made, oldest first.
    restarts: VecDeque<Instant>,
    // Since when its process is not running, if it is not.
    down_since: Option<Instant>,
    // Why it is lost, once it is.
    lost: Option<String>,
    // Whether it was ever seen running: before, it has not started yet, which is no fall.
    seen: bool,
    // The process it was last seen in: another one is a restart, even if its death was not seen.
    pid: Option<u32>,
}

impl Watch {
    /// Nothing known yet.
    pub fn new(policy: Policy) -> Self {
        Watch { policy, restarts: VecDeque::new(), down_since: None, lost: None, seen: false, pid: None }
    }

    /// Whether it was ever seen running: only from then on is it looked after.
    pub fn seen(&self) -> bool {
        self.seen
    }

    /// Its policy.
    pub fn policy(&self) -> Policy {
        self.policy
    }

    /// Why it is lost, if it is.
    pub fn lost(&self) -> Option<&str> {
        self.lost.as_deref()
    }

    /// Restarts made in the window ending at `now`.
    pub fn restarts(&mut self, now: Instant) -> usize {
        self.forget(now);
        self.restarts.len()
    }

    // Forgets the restarts older than the window.
    fn forget(&mut self, now: Instant) {
        while self.restarts.front().is_some_and(|t| now.saturating_duration_since(*t) >= self.policy.within) {
            self.restarts.pop_front();
        }
    }

    // One more restart, if the window has room for it; otherwise why not.
    fn spend(&mut self, now: Instant, what: &str) -> Result<(), String> {
        self.forget(now);
        if self.restarts.len() >= self.policy.max as usize {
            return Err(format!(
                "{what} after {} restart(s) in {} s, all it may have",
                self.restarts.len(),
                self.policy.within.as_secs()
            ));
        }
        self.restarts.push_back(now);
        Ok(())
    }

    /// What to do, at `now`, with a component seen as `seen` in process `pid` (none while it
    /// is down); `wanted` says whether it should be at work (its mode has it active, or there
    /// are no modes).
    pub fn look(&mut self, seen: &Seen, pid: Option<u32>, wanted: bool, now: Instant) -> Action {
        // In another process than before: it died and was started again, seen or not.
        if let Some(pid) = pid {
            if self.pid.is_some_and(|before| before != pid) && self.down_since.is_none() {
                self.down_since = Some(now);
            }
            self.pid = Some(pid);
        }
        // Not started yet: nothing to put back, and nothing lost.
        if !self.seen {
            if *seen == Seen::Down {
                return Action::Nothing;
            }
            self.seen = true;
        }
        if self.lost.is_some() {
            // Nothing more is tried; one that somebody put back to work by hand is watched again.
            if *seen == Seen::Working {
                self.reset();
            }
            return Action::Nothing;
        }
        if *seen == Seen::Down {
            let since = *self.down_since.get_or_insert(now);
            if now.saturating_duration_since(since) >= self.policy.grace {
                return self.give_up(format!("its process did not come back in {} s", self.policy.grace.as_secs()));
            }
            return Action::Nothing;
        }
        // Its process came back: somebody restarted it (systemd), and that is one restart.
        let back = self.down_since.take().is_some();
        if back {
            if let Err(why) = self.spend(now, "its process came back") {
                return self.give_up(why);
            }
        }
        match seen {
            Seen::Fell(cause) if wanted => match self.spend(now, &format!("it fell ({cause})")) {
                Ok(()) => Action::Restore(cause.clone()),
                Err(why) => self.give_up(why),
            },
            // Back from a death in the state it starts in: where it should be, without counting
            // again what was counted.
            Seen::Aside if back && wanted => Action::Restore("its process came back".into()),
            _ if back => Action::CameBack,
            _ => Action::Nothing,
        }
    }

    /// Putting it back failed: it is lost.
    pub fn failed(&mut self, why: &str) -> Action {
        self.give_up(format!("it could not be put back to work: {why}"))
    }

    fn give_up(&mut self, why: String) -> Action {
        self.lost = Some(why.clone());
        Action::GiveUp(why)
    }

    /// Lifts the loss, by hand: it is watched again from nothing.
    pub fn reset(&mut self) {
        self.restarts.clear();
        self.down_since = None;
        self.lost = None;
    }

    /// How long until it would be lost for not coming back, if its process is down.
    pub fn next(&self, now: Instant) -> Option<Duration> {
        self.down_since.map(|since| self.policy.grace.saturating_sub(now.saturating_duration_since(since)))
    }
}

impl crom_core::table::DomainTable for Table {
    const KIND: &'static str = "restart";
    fn path(domain: &Domain) -> PathBuf {
        domain.restart_table()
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

    fn policy(max: u32) -> Policy {
        Policy { max, within: Duration::from_secs(60), grace: Duration::from_secs(5) }
    }

    #[test]
    fn a_table_reads_back_and_what_is_wrong_says_where() {
        let mut t = Table::default();
        t.components.insert("/pilot".into(), policy(3));
        t.components.insert(
            "/camera".into(),
            Policy { max: 5, within: Duration::from_secs(300), grace: Duration::from_secs(10) },
        );
        assert_eq!(Table::decode(&t.encode()).unwrap(), t);
        assert_eq!(Table::decode("").unwrap(), Table::default());
        for (text, said) in [
            ("/a\t3\t60000000000\n", "is not a component and its restarts"),
            ("a\t3\t60000000000\t5000000000\n", "'a'"),
            ("/a\tx\t60000000000\t5000000000\n", "'x' is not a number"),
            ("/a\t0\t60000000000\t5000000000\n", "max 0 is not from 1 to 100"),
            ("/a\t101\t60000000000\t5000000000\n", "max 101"),
            ("/a\t3\t500000000\t5000000000\n", "within 500 ms is not from 1 s to 1 h"),
            ("/a\t3\t60000000000\t7200000000000\n", "grace 7200000 ms"),
            ("/a\t3\t60000000000\t5000000000\n/a\t3\t60000000000\t5000000000\n", "line 2: /a twice"),
        ] {
            let e = Table::decode(text).unwrap_err();
            assert!(e.contains(said), "{text:?}: {e}");
        }
    }

    #[test]
    fn what_is_seen_of_a_page() {
        use crate::manage::Look;
        let look = |state, cause: &str, stuck| Look { state, cause: cause.to_string(), stuck, pid: 7 };
        assert_eq!(Seen::of(Some(&look(Some(State::Active), "", None))), Seen::Working);
        assert_eq!(Seen::of(None), Seen::Down);
        assert_eq!(Seen::of(Some(&look(None, "", None))), Seen::Working, "a component without a life cycle");
        assert_eq!(Seen::of(Some(&look(Some(State::Inactive), "", None))), Seen::Aside);
        assert_eq!(Seen::of(Some(&look(Some(State::Unconfigured), "", None))), Seen::Aside);
        let fault = "fault: deadline: 3 of the last 5 cycles over 10ms";
        assert_eq!(Seen::of(Some(&look(Some(State::Unconfigured), fault, None))), Seen::Fell(fault.to_string()));
        // Stuck is the word of its page, not a text: a cause that reads "stuck" is not.
        let stuck = "stuck in its step for 2s".to_string();
        let two = Some(Duration::from_secs(2));
        assert_eq!(Seen::of(Some(&look(Some(State::Active), &stuck, two))), Seen::Stuck(stuck.clone()));
        assert_eq!(Seen::of(Some(&look(Some(State::Active), &stuck, None))), Seen::Working);
        assert_eq!(
            Seen::of(Some(&look(Some(State::Active), "", two))),
            Seen::Stuck("stuck in its step for 2000 ms".into())
        );
        // Stuck: nothing a transition can do; it costs nothing and is not lost here.
        let mut w = Watch::new(policy(1));
        assert_eq!(w.look(&Seen::Stuck(stuck), Some(7), true, Instant::now()), Action::Nothing);
        assert!(w.lost().is_none());
    }

    // Verifies SR-37.
    #[test]
    fn what_falls_is_restored_until_the_window_is_spent_then_it_is_lost() {
        let mut w = Watch::new(policy(2));
        let t0 = Instant::now();
        let fell = Seen::Fell("fault: x".into());
        assert_eq!(w.look(&fell, Some(7), true, t0), Action::Restore("fault: x".into()));
        assert_eq!(w.look(&Seen::Working, Some(7), true, t0), Action::Nothing);
        assert_eq!(w.look(&fell, Some(7), true, t0 + Duration::from_secs(10)), Action::Restore("fault: x".into()));
        assert_eq!(w.restarts(t0 + Duration::from_secs(10)), 2);
        let Action::GiveUp(why) = w.look(&fell, Some(7), true, t0 + Duration::from_secs(20)) else {
            panic!("not lost")
        };
        assert!(why.contains("after 2 restart(s) in 60 s"), "{why}");
        assert!(w.lost().is_some());
        // Lost: nothing more is tried.
        assert_eq!(w.look(&fell, Some(7), true, t0 + Duration::from_secs(200)), Action::Nothing);
        assert!(w.lost().is_some());
        // Put back to work by hand (crom lifecycle set): watched again, from nothing.
        assert_eq!(w.look(&Seen::Working, Some(7), true, t0 + Duration::from_secs(201)), Action::Nothing);
        assert!(w.lost().is_none());
        assert_eq!(w.look(&fell, Some(7), true, t0 + Duration::from_secs(202)), Action::Restore("fault: x".into()));
    }

    // Verifies SR-37.
    #[test]
    fn restarts_older_than_the_window_do_not_count() {
        let mut w = Watch::new(policy(1));
        let t0 = Instant::now();
        let fell = Seen::Fell("fault".into());
        assert!(matches!(w.look(&fell, Some(7), true, t0), Action::Restore(_)));
        assert!(matches!(w.look(&Seen::Working, Some(7), true, t0 + Duration::from_secs(1)), Action::Nothing));
        // A minute later, the first is forgotten: one more fits.
        assert!(matches!(w.look(&fell, Some(7), true, t0 + Duration::from_secs(60)), Action::Restore(_)));
        assert!(matches!(w.look(&fell, Some(7), true, t0 + Duration::from_secs(61)), Action::GiveUp(_)));
    }

    // Verifies SR-37.
    #[test]
    fn what_is_taken_aside_on_purpose_or_not_wanted_is_left_alone() {
        let mut w = Watch::new(policy(1));
        let t0 = Instant::now();
        assert_eq!(w.look(&Seen::Aside, Some(7), true, t0), Action::Nothing);
        // Its mode does not want it at work: a fall is not repaired, and costs nothing.
        assert_eq!(w.look(&Seen::Fell("fault".into()), Some(7), false, t0), Action::Nothing);
        assert_eq!(w.restarts(t0), 0);
        assert!(w.lost().is_none());
    }

    // A process that died and came back, aside, while its mode does not want it: counted
    // and told, not put to work.
    // Verifies SR-37.
    #[test]
    fn one_that_comes_back_while_not_wanted_is_told_not_restored() {
        let mut w = Watch::new(policy(3));
        let t0 = Instant::now();
        assert_eq!(w.look(&Seen::Aside, Some(7), false, t0), Action::Nothing);
        assert_eq!(w.look(&Seen::Down, Some(7), false, t0), Action::Nothing);
        assert_eq!(w.look(&Seen::Aside, Some(8), false, t0), Action::CameBack);
        assert_eq!(w.restarts(t0), 1);
    }

    #[test]
    fn a_restart_too_quick_to_see_is_told_by_its_new_process() {
        let mut w = Watch::new(policy(1));
        let t0 = Instant::now();
        assert_eq!(w.look(&Seen::Aside, Some(7), true, t0), Action::Nothing);
        // Never seen down, but in another process: it came back.
        assert_eq!(w.look(&Seen::Aside, Some(8), true, t0), Action::Restore("its process came back".into()));
        assert_eq!(w.restarts(t0), 1);
        assert_eq!(w.look(&Seen::Working, Some(8), true, t0), Action::Nothing, "once");
        // Once more: no room left.
        assert!(matches!(w.look(&Seen::Working, Some(9), true, t0), Action::GiveUp(_)));
    }

    // Verifies SR-37.
    #[test]
    fn what_has_not_started_yet_has_not_fallen() {
        let mut w = Watch::new(policy(2));
        let t0 = Instant::now();
        // Down for longer than its grace before it ever ran: it only has not started.
        assert_eq!(w.look(&Seen::Down, None, true, t0), Action::Nothing);
        assert_eq!(w.look(&Seen::Down, None, true, t0 + Duration::from_secs(60)), Action::Nothing);
        assert!(!w.seen() && w.lost().is_none() && w.next(t0).is_none());
        // It starts inactive on purpose: left so, and nothing counted.
        assert_eq!(w.look(&Seen::Aside, Some(7), true, t0 + Duration::from_secs(61)), Action::Nothing);
        assert!(w.seen());
        assert_eq!(w.restarts(t0 + Duration::from_secs(61)), 0);
    }

    // Verifies SR-37.
    #[test]
    fn a_process_that_comes_back_counts_and_one_that_does_not_is_lost() {
        let mut w = Watch::new(policy(2));
        let t0 = Instant::now();
        assert_eq!(w.look(&Seen::Working, Some(7), true, t0), Action::Nothing);
        assert_eq!(w.look(&Seen::Down, None, true, t0), Action::Nothing);
        assert_eq!(w.next(t0 + Duration::from_secs(2)), Some(Duration::from_secs(3)));
        // Back, in the state it starts in: taken to work, one restart.
        assert_eq!(
            w.look(&Seen::Aside, Some(7), true, t0 + Duration::from_secs(2)),
            Action::Restore("its process came back".into())
        );
        assert_eq!(w.restarts(t0 + Duration::from_secs(2)), 1);
        assert_eq!(w.next(t0 + Duration::from_secs(2)), None);
        // Back already at work: counted, nothing to do.
        assert_eq!(w.look(&Seen::Down, None, true, t0 + Duration::from_secs(3)), Action::Nothing);
        assert_eq!(w.look(&Seen::Working, Some(7), true, t0 + Duration::from_secs(4)), Action::CameBack);
        assert_eq!(w.restarts(t0 + Duration::from_secs(4)), 2);
        // Once more: no room left.
        assert_eq!(w.look(&Seen::Down, None, true, t0 + Duration::from_secs(5)), Action::Nothing);
        assert!(matches!(w.look(&Seen::Working, Some(7), true, t0 + Duration::from_secs(6)), Action::GiveUp(_)));
        // Another that never comes back: lost once its grace is over.
        let mut w = Watch::new(policy(5));
        assert_eq!(w.look(&Seen::Working, Some(7), true, t0), Action::Nothing);
        assert_eq!(w.look(&Seen::Down, None, true, t0), Action::Nothing);
        assert_eq!(w.look(&Seen::Down, None, true, t0 + Duration::from_millis(4999)), Action::Nothing);
        let Action::GiveUp(why) = w.look(&Seen::Down, None, true, t0 + Duration::from_secs(5)) else { panic!() };
        assert_eq!(why, "its process did not come back in 5 s");
        // A restore that fails loses it.
        let mut w = Watch::new(policy(5));
        assert!(matches!(w.look(&Seen::Fell("f".into()), Some(7), true, t0), Action::Restore(_)));
        assert!(matches!(w.failed("activate refused"), Action::GiveUp(ref y) if y.contains("activate refused")));
        assert!(w.lost().is_some());
    }

    #[test]
    fn what_the_daemon_says_reads_back() {
        let all = vec![
            Said { component: "/pilot".into(), restarts: 1, policy: policy(3), lost: None },
            Said { component: "/camera".into(), restarts: 3, policy: policy(3), lost: Some("it fell\t(x)".into()) },
        ];
        let back = Said::decode(&Said::encode(&all));
        assert_eq!(back[0], all[0]);
        assert_eq!(back, all, "whole, tabs and all (D-118)");
        assert_eq!(back[0].text(), "/pilot 1 of 3 in 60 s");
        assert_eq!(back[1].text(), "/camera lost (it fell\t(x))");
        assert!(Said::decode("garbage\n/a\tx\t1\t1\t1\t\n").is_empty());
        // A text of another kind, or of a newer version: nothing is taken from it.
        assert!(Said::decode("crom-modes\t1\n/a\t1\t3\t60\t5\t\n").is_empty());
        assert!(Said::decode("crom-restart-said\t9\n").is_empty());
    }

    // Verifies CK-70.
    #[test]
    fn a_policy_out_of_its_limits_is_refused() {
        assert!(policy(3).check().is_ok());
        assert!(Policy { max: 0, ..policy(3) }.check().is_err());
        assert!(Policy { within: Duration::from_millis(999), ..policy(3) }.check().is_err());
        assert!(Policy { grace: Duration::from_secs(3601), ..policy(3) }.check().is_err());
    }
}

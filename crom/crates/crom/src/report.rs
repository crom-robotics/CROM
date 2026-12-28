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

//! The one place where the core says what happens to a component (D-109): a line on the
//! console, as the log of ROS 2 writes it, and an event in the black box when it is on.
//! Neither allocates; the box is memory only.

use crate::blackbox::{DomainBox, Kind};
use crate::log::Level;
use crom_core::domain::Domain;
use std::sync::Arc;
use std::time::{Duration, Instant};

// Room for a line: of the console, or of an event.
const LINE: usize = 1024;

/// Text in a buffer of its own, written without allocating. What does not fit is cut
/// where a character ends.
pub(crate) struct Line {
    buf: [u8; LINE],
    len: usize,
    // Something did not fit.
    cut: bool,
}

impl Line {
    pub(crate) fn new() -> Self {
        Line { buf: [0; LINE], len: 0, cut: false }
    }

    pub(crate) fn as_str(&self) -> &str {
        // Only whole characters are ever copied in.
        std::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }

    // Ends it with a newline; a line that did not fit says it was cut (D-186).
    pub(crate) fn end_line(&mut self) {
        const CUT: &[u8] = b" [cut]";
        if self.cut || self.len == LINE {
            let mut end = self.len.min(LINE - CUT.len() - 1);
            while std::str::from_utf8(&self.buf[..end]).is_err() {
                end -= 1;
            }
            self.buf[end..end + CUT.len()].copy_from_slice(CUT);
            self.len = end + CUT.len();
        }
        self.buf[self.len] = b'\n';
        self.len += 1;
    }
}

impl std::fmt::Write for Line {
    fn write_str(&mut self, s: &str) -> std::fmt::Result {
        let mut n = s.len().min(LINE - self.len);
        while !s.is_char_boundary(n) {
            n -= 1;
        }
        self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        self.cut |= n < s.len();
        Ok(())
    }
}

/// `args` written into a [`Line`].
pub(crate) fn line(args: std::fmt::Arguments<'_>) -> Line {
    let mut out = Line::new();
    let _ = std::fmt::Write::write_fmt(&mut out, args);
    out
}

/// A line on the console of the process, in the format of the log of ROS 2 (D-186): never
/// written by the caller, never allocating; cut, and said so, if it does not fit.
pub(crate) fn say(level: Level, stamp_ns: i64, who: &str, text: &str) {
    let mut out = Line::new();
    let _ = crate::log::write_console_line(&mut out, level, stamp_ns, who, text);
    out.end_line();
    crate::console::say(out.as_str().as_bytes());
}

/// Who tells what happens, for one domain: kept by whoever tells (a cycle, a logger, the
/// daemon), with the black box already open, so that telling never looks anything up.
#[derive(Clone)]
pub struct Teller {
    boxed: Option<Arc<DomainBox>>,
}

impl Default for Teller {
    fn default() -> Self {
        crate::console::ready();
        Teller { boxed: None }
    }
}

impl std::fmt::Debug for Teller {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Teller").field("blackbox", &self.boxed.is_some()).finish()
    }
}

impl Teller {
    /// The teller of `domain`: with its black box, if it is on.
    pub fn of(domain: &Domain) -> Teller {
        crate::console::ready();
        Teller { boxed: crate::blackbox::of(domain) }
    }

    /// The teller of `domain` as it is now: for the daemon, which follows the black box being
    /// turned on and off (a component decides once, with [`Teller::of`]).
    pub fn fresh(domain: &Domain) -> Teller {
        crate::console::ready();
        Teller { boxed: crate::blackbox::open(domain) }
    }

    /// Whether what is told is also kept in a black box.
    pub fn keeps(&self) -> bool {
        self.boxed.is_some()
    }

    /// Tells it: a line on the console, stamped `stamp_ns`, and an event in the box.
    pub(crate) fn tell(&self, kind: Kind, level: Level, who: &str, stamp_ns: i64, text: &str) {
        say(level, stamp_ns, who, text);
        self.keep(kind, level, who, text);
    }

    /// Only keeps it in the box, if there is one: for whoever writes its own console (the
    /// daemon, a logger with no console). Of a logger, only warnings and worse are kept.
    pub fn keep(&self, kind: Kind, level: Level, who: &str, text: &str) {
        let Some(boxed) = &self.boxed else { return };
        if kind == Kind::Log && level < Level::Warn {
            return;
        }
        let event = line(format_args!("{who}\t{text}"));
        boxed.note(kind, level, event.as_str().as_bytes(), crate::run::in_step());
    }

    /// After a step: wakes the daemon if an important event was kept inside it, and the
    /// console if a line was said in it.
    pub(crate) fn after_step(&self) {
        crate::console::after_step();
        if let Some(boxed) = &self.boxed {
            boxed.after_step();
        }
    }
}

/// Something that happens often, said rarely: counted always, said at once the first time
/// and then at most once per period, with how many came since it was last said. Allocates
/// nothing: usable in a step. One way for the components and the daemon.
#[derive(Debug, Clone)]
pub struct Rarely {
    every: Duration,
    said: Option<Instant>,
    unsaid: u64,
    total: u64,
}

impl Rarely {
    /// Said at most once per `every`.
    pub const fn new(every: Duration) -> Self {
        Rarely { every, said: None, unsaid: 0, total: 0 }
    }

    /// Counts one.
    pub fn count(&mut self) {
        self.count_many(1);
    }

    /// Counts `n` at once.
    pub fn count_many(&mut self, n: u64) {
        self.total = self.total.saturating_add(n);
        self.unsaid = self.unsaid.saturating_add(n);
    }

    /// How many to say now, if it may be said now: some came since it was last said, and
    /// the period went by (or it was never said). Then they count as said.
    pub fn due(&mut self) -> Option<u64> {
        let now = Instant::now();
        if self.unsaid == 0 || self.said.is_some_and(|at| now.saturating_duration_since(at) < self.every) {
            return None;
        }
        self.said = Some(now);
        Some(std::mem::take(&mut self.unsaid))
    }

    /// Counts one, and says how many to say now, as [`Rarely::due`].
    pub fn note(&mut self) -> Option<u64> {
        self.count();
        self.due()
    }

    /// How many were counted, said or not.
    pub fn total(&self) -> u64 {
        self.total
    }

    /// The period.
    pub fn every(&self) -> Duration {
        self.every
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rarely_says_the_first_at_once_then_how_many_came_once_per_period() {
        let mut r = Rarely::new(Duration::from_millis(60));
        assert_eq!(r.due(), None, "nothing counted: nothing to say");
        assert_eq!(r.note(), Some(1));
        assert_eq!(r.note(), None);
        assert_eq!(r.note(), None);
        std::thread::sleep(Duration::from_millis(70));
        assert_eq!(r.due(), Some(2), "the two that came since");
        assert_eq!(r.due(), None);
        std::thread::sleep(Duration::from_millis(70));
        assert_eq!(r.due(), None, "a period without any: nothing");
        assert_eq!(r.note(), Some(1), "and the next one at once");
        assert_eq!(r.total(), 4);
        assert_eq!(r.every(), Duration::from_millis(60));
    }
    use std::fmt::Write as _;

    #[test]
    fn a_line_is_cut_where_a_character_ends_and_says_so() {
        let mut l = Line::new();
        let _ = write!(l, "{}", "ñ".repeat(LINE));
        assert_eq!(l.as_str().len(), LINE);
        l.end_line();
        assert!(l.as_str().ends_with("ñ [cut]\n"), "cut inside a character, or not said");
        assert_eq!(l.as_str().len(), LINE - 1);
        // One that fits is whole.
        let mut whole = Line::new();
        let _ = write!(whole, "{}", "x".repeat(LINE - 1));
        whole.end_line();
        assert_eq!(whole.as_str(), format!("{}\n", "x".repeat(LINE - 1)));
    }

    #[test]
    fn a_teller_with_no_box_keeps_nothing_and_does_not_fail() {
        let t = Teller::default();
        assert!(!t.keeps());
        t.keep(Kind::Mark, Level::Error, "me", "nothing");
        t.after_step();
    }
}

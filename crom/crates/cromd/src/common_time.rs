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

//! One time for the machines of a domain whose clocks are not synchronized (D-27).
//!
//! One daemon is the reference; the others ask it what time it is, once a second, and
//! measure as NTP does: four instants (asked, received there, answered there, answered
//! here), the two of this machine by its monotonic clock, so that its own clock being set
//! changes nothing. The answers that took the least are the ones to believe; two of them,
//! far enough apart, say how fast the clocks drift. The clock of the domain then follows
//! the reference without ever jumping: it goes a little faster or slower until it agrees.
//! Only when it is more than a second away (a computer that started in 1970) is it set at
//! once, and the components are told time was reset.
//!
//! Who is the reference: the daemon that says it is; otherwise one whose clock the system
//! keeps synchronized (NTP, PTP); otherwise the machine with the first name. Machines whose
//! clocks the system keeps synchronized follow nobody: their clocks agree already.

use std::collections::VecDeque;

/// Answers kept.
pub const KEPT: usize = 64;
/// The best of the last this many answers is the one believed now.
pub const RECENT: usize = 8;
/// Nothing is believed before this many answers (D-117): one alone may have waited long.
pub const FIRST: usize = 4;
/// The drift is measured between answers at least this far apart.
pub const DRIFT_SPAN_NS: u64 = 20_000_000_000;
/// No clock drifts more than this (parts per one): more is a measurement gone wrong.
pub const MAX_DRIFT: f64 = 500e-6;
/// Further than this, the clock is set at once instead of followed.
pub const STEP_NS: i64 = 1_000_000_000;
/// A difference is made up within about this long...
pub const SLEW_SECONDS: f64 = 10.0;
/// ...going at most this much faster or slower (0.5 %).
pub const MAX_SLEW: f64 = 5e-3;
/// An answer that took longer than this says nothing.
pub const MAX_DELAY_NS: i64 = 1_000_000_000;

/// One question to the reference and its answer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Exchange {
    /// Asked, by the monotonic clock of this machine.
    pub asked_mono: u64,
    /// Received there, by its clock.
    pub received: i64,
    /// Answered there, by its clock.
    pub answered: i64,
    /// The answer arrived, by the monotonic clock of this machine.
    pub arrived_mono: u64,
}

impl Exchange {
    /// How long the question and the answer travelled.
    pub fn delay(&self) -> i64 {
        let here = self.arrived_mono as i64 - self.asked_mono as i64;
        here - (self.answered - self.received)
    }

    /// The reference's time minus the monotonic time of this machine.
    pub fn offset(&self) -> i64 {
        let out = self.received - self.asked_mono as i64;
        let back = self.answered - self.arrived_mono as i64;
        out / 2 + back / 2 + (out % 2 + back % 2) / 2
    }

    // The monotonic instant it stands for: half way.
    fn at(&self) -> u64 {
        self.asked_mono / 2 + self.arrived_mono / 2
    }
}

/// What is believed of the reference.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Estimate {
    /// A monotonic instant of this machine...
    pub mono: u64,
    /// ...and the reference's time minus it, then.
    pub offset: i64,
    /// How much faster the reference's clock goes (parts per one).
    pub drift: f64,
    /// How far the truth may be: half the shortest travel.
    pub uncertainty_ns: i64,
}

impl Estimate {
    /// The reference's time at a monotonic instant of this machine.
    pub fn at(&self, mono: u64) -> i64 {
        let since = mono as f64 - self.mono as f64;
        self.offset.saturating_add(mono as i64).saturating_add((since * self.drift) as i64)
    }
}

/// The answers of one reference, and what they say.
#[derive(Debug, Clone, Default)]
pub struct Estimator {
    answers: VecDeque<Exchange>,
}

impl Estimator {
    /// Takes an answer; one that went wrong (it took too long, or the times do not make
    /// sense) is let go. Says whether it was taken.
    pub fn add(&mut self, e: Exchange) -> bool {
        let delay = e.delay();
        if e.arrived_mono < e.asked_mono || !(0..=MAX_DELAY_NS).contains(&delay) || e.answered < e.received {
            return false;
        }
        self.answers.push_back(e);
        while self.answers.len() > KEPT {
            self.answers.pop_front();
        }
        true
    }

    /// Forgets every answer: another reference.
    pub fn clear(&mut self) {
        self.answers.clear();
    }

    /// Whether there are answers enough to believe them ([`FIRST`]).
    pub fn knows_enough(&self) -> bool {
        self.answers.len() >= FIRST
    }

    /// Whether each of the last [`FIRST`] answers says the reference is at least `apart`
    /// from a clock `showing` at monotonic `mono`, all on the same side (D-117): a jump is
    /// made for what they all say, not for one answer gone wrong.
    pub fn confirms(&self, mono: u64, showing: i64, apart: i64) -> bool {
        if !self.knows_enough() {
            return false;
        }
        let errors: Vec<i64> =
            self.answers.iter().rev().take(FIRST).map(|e| e.offset().saturating_add(mono as i64) - showing).collect();
        errors.iter().all(|e| *e >= apart) || errors.iter().all(|e| *e <= -apart)
    }

    /// What the answers say, once there are enough ([`FIRST`]).
    pub fn estimate(&self) -> Option<Estimate> {
        if !self.knows_enough() {
            return None;
        }
        let best = |it: &mut dyn Iterator<Item = &Exchange>| it.min_by_key(|e| e.delay()).copied();
        let recent = best(&mut self.answers.iter().rev().take(RECENT))?;
        // The best answer old enough to measure the drift against.
        let old = best(&mut self.answers.iter().filter(|e| recent.at().saturating_sub(e.at()) >= DRIFT_SPAN_NS));
        let drift = old.map_or(0.0, |o| {
            let d = (recent.offset() - o.offset()) as f64 / (recent.at() - o.at()) as f64;
            d.clamp(-MAX_DRIFT, MAX_DRIFT)
        });
        Some(Estimate { mono: recent.at(), offset: recent.offset(), drift, uncertainty_ns: recent.delay() / 2 })
    }
}

/// What to do with the clock of the domain.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Steer {
    /// Go on from where it is (`base` at the instant), at this pace.
    Pace {
        /// What it says now: kept, so that it never jumps.
        base: i64,
        /// How fast it goes from now on.
        pace: f64,
    },
    /// Set it at once to this, and say time was reset: it was too far.
    Reset(i64),
}

/// How to bring the clock (`showing` now) to the reference (`target` now) that drifts at
/// `drift`.
pub fn steer(showing: i64, target: i64, drift: f64) -> Steer {
    let error = target.saturating_sub(showing);
    if error.abs() > STEP_NS {
        return Steer::Reset(target);
    }
    let correction = (error as f64 / 1e9 / SLEW_SECONDS).clamp(-MAX_SLEW, MAX_SLEW);
    Steer::Pace { base: showing, pace: 1.0 + drift + correction }
}

/// A daemon of the domain as the others see it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Peer {
    /// Its session.
    pub zid: String,
    /// Its machine.
    pub host: String,
    /// It was told to be the reference.
    pub reference: bool,
    /// Started on demand to look (a tool, Crom Manager): never the reference of a system's
    /// machine unless it was told to be (D-197).
    pub observer: bool,
    /// The system keeps its clock synchronized.
    pub synchronized: bool,
}

impl Peer {
    /// The last words of its token: `ref|-|obs`, `sync|nosync`, and the host. An observer
    /// says `obs`, which a daemon from before D-197 does not read: it is never followed by one.
    pub fn token_tail(&self) -> String {
        format!(
            "{}/{}/{}",
            match (self.reference, self.observer) {
                (true, _) => "ref",
                (false, true) => "obs",
                (false, false) => "-",
            },
            if self.synchronized { "sync" } else { "nosync" },
            self.host
        )
    }

    /// The peer of `zid` with what follows it in its token.
    pub fn parse(zid: &str, tail: &str) -> Option<Peer> {
        let mut parts = tail.splitn(3, '/');
        let (reference, observer) = match parts.next()? {
            "ref" => (true, false),
            "-" => (false, false),
            "obs" => (false, true),
            _ => return None,
        };
        let synchronized = match parts.next()? {
            "sync" => true,
            "nosync" => false,
            _ => return None,
        };
        let host = parts.next()?.to_string();
        Some(Peer { zid: zid.to_string(), host, reference, observer, synchronized })
    }
}

/// The reference among the daemons there are (this one included): the one told to be, else
/// a system's machine before an observer, else one the system keeps synchronized, else the
/// first by name.
pub fn reference(peers: &[Peer]) -> Option<&Peer> {
    peers.iter().min_by(|a, b| {
        let rank = |p: &Peer| (!p.reference, p.observer, !p.synchronized);
        rank(a).cmp(&rank(b)).then_with(|| a.host.cmp(&b.host)).then_with(|| a.zid.cmp(&b.zid))
    })
}

/// Whether `me` follows `reference`: not itself, and not when the system keeps both
/// clocks synchronized already.
pub fn follows(me: &Peer, reference: &Peer) -> bool {
    me.zid != reference.zid && !(me.synchronized && reference.synchronized)
}

/// The answer of the reference: when the question was received and answered, by its clock.
pub fn encode_answer(received: i64, answered: i64) -> [u8; 16] {
    let mut out = [0u8; 16];
    out[..8].copy_from_slice(&received.to_le_bytes());
    out[8..].copy_from_slice(&answered.to_le_bytes());
    out
}

/// Reads an answer.
pub fn decode_answer(bytes: &[u8]) -> Option<(i64, i64)> {
    let received = i64::from_le_bytes(bytes.get(..8)?.try_into().ok()?);
    let answered = i64::from_le_bytes(bytes.get(8..16)?.try_into().ok()?);
    Some((received, answered))
}

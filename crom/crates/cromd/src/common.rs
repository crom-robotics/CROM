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

//! The common time of a domain, as one daemon takes part in it (see `common_time`): it
//! says who it is, answers what time it is, and, when another one is the reference, asks
//! it and makes the clock of its machine follow.

use crate::common_time::{self, decode_answer, encode_answer, steer, Estimator, Exchange, Peer, Steer, STEP_NS};
use crate::gateway::{GatewayConfig, DAEMON_PREFIX};
use crom_shm::{ClockReader, ClockSource, ClockWriter};
use crom_zenoh::session::{Queryable, SampleKind, Session, SessionError, Subscriber, Token};
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// How often the reference is asked.
const ASK_EVERY: Duration = Duration::from_secs(1);
/// How often while the first answers are not in yet (D-117).
const ASK_FIRST: Duration = Duration::from_millis(50);
/// Closer than this to the clock of the system, a clock that follows nobody is let go.
const LET_GO_NS: i64 = 500_000;

fn key_of(domain: u32) -> String {
    format!("{DAEMON_PREFIX}/time/{domain}")
}

fn ask_key(domain: u32, zid: &str) -> String {
    format!("{DAEMON_PREFIX}/clock/{domain}/{zid}")
}

pub(crate) struct Common {
    // What it says, in the log and the box.
    voice: crate::blackbox::Voice,
    me: Peer,
    domain: u32,
    base: PathBuf,
    clock: Arc<ClockReader>,
    peers: Arc<Mutex<BTreeMap<String, Peer>>>,
    _peers_sub: Subscriber,
    _token: Token,
    _queryable: Queryable,
    // Answers that came, with who gave them.
    answers: Arc<Mutex<Vec<(String, Exchange)>>>,
    estimator: Estimator,
    following: Option<Peer>,
    writer: Option<ClockWriter>,
    asked: Option<Instant>,
    status: String,
}

impl Common {
    /// Takes part in the common time of the domain of `config`; its
    /// `pretend_clock_offset_ns` makes what it answers be that far from its clock.
    pub(crate) fn start(
        session: &Session,
        config: &GatewayConfig,
        zid: &str,
        host: &str,
        clock: Arc<ClockReader>,
        voice: crate::blackbox::Voice,
    ) -> Result<Self, SessionError> {
        let (domain, base) = (config.domain.id(), config.domain.shm_dir().to_path_buf());
        let (reference, pretend_ns) = (config.time_reference, config.pretend_clock_offset_ns);
        let synchronized = crom_shm::system_clock_synchronized() == Some(true) && pretend_ns == 0;
        let observer = config.observer;
        let me = Peer { zid: zid.to_string(), host: host.to_string(), reference, observer, synchronized };
        let peers: Arc<Mutex<BTreeMap<String, Peer>>> = Arc::new(Mutex::new(BTreeMap::new()));
        let prefix = format!("{}/", key_of(domain));
        let (known, own) = (peers.clone(), zid.to_string());
        let peers_sub = session.declare_liveliness_subscriber(&format!("{prefix}**"), true, move |s| {
            let Some(rest) = s.key.strip_prefix(prefix.as_str()) else { return };
            let Some((zid, tail)) = rest.split_once('/') else { return };
            if zid == own {
                return;
            }
            let mut map = known.lock().unwrap_or_else(|e| e.into_inner());
            match (s.kind, Peer::parse(zid, tail)) {
                (SampleKind::Put, Some(peer)) => {
                    map.insert(zid.to_string(), peer);
                }
                _ => {
                    map.remove(zid);
                }
            }
        })?;
        let token = session.declare_token(&format!("{}/{zid}/{}", key_of(domain), me.token_tail()))?;
        // What time it is here: the clock of the domain (common already, if it follows
        // somebody, so that who comes after it as the reference goes on from there).
        let (answering, key) = (clock.clone(), ask_key(domain, zid));
        let queryable = session.declare_queryable(&key.clone(), move |query| {
            let received = answering.now_ns().saturating_add(pretend_ns);
            let state = answering.state();
            // A simulator or a recording is no time for other machines.
            if !matches!(state.source, ClockSource::System | ClockSource::Common) {
                return;
            }
            let Some(pending) = query.keep() else { return };
            let answered = answering.now_ns().saturating_add(pretend_ns);
            let _ = pending.reply(&key, &encode_answer(received, answered), None);
        })?;
        Ok(Common {
            voice,
            me,
            domain,
            base,
            clock,
            peers,
            _peers_sub: peers_sub,
            _token: token,
            _queryable: queryable,
            answers: Arc::new(Mutex::new(Vec::new())),
            estimator: Estimator::default(),
            following: None,
            writer: None,
            asked: None,
            status: String::new(),
        })
    }

    /// Whether it drives the clock of the domain now.
    pub(crate) fn drives(&self) -> bool {
        self.writer.is_some()
    }

    /// Lets the clock go: a simulator or a recording is to drive it.
    pub(crate) fn let_go(&mut self) {
        self.writer = None;
        self.following = None;
        self.estimator.clear();
    }

    // Quickly until the first answers are in, then now and then.
    fn ask_every(&self) -> Duration {
        if self.estimator.knows_enough() {
            ASK_EVERY
        } else {
            ASK_FIRST
        }
    }

    /// How soon it wants its next turn, if sooner than usual: while it asks for its first
    /// answers.
    pub(crate) fn wake_within(&self) -> Option<Duration> {
        (self.following.is_some() && !self.estimator.knows_enough()).then_some(ASK_FIRST)
    }

    /// What it says of the common time: one line, for `crom clock`.
    pub(crate) fn status(&self) -> &str {
        &self.status
    }

    /// One turn: who the reference is, a question to it now and then, and the clock
    /// steered with what the answers say. `free`: nobody else drives the clock.
    pub(crate) fn tick(&mut self, session: &Session, free: bool) {
        if !free {
            self.let_go();
            self.status = "not used: a simulator or a recording gives the time".to_string();
            return;
        }
        let mut everybody: Vec<Peer> = self.peers.lock().unwrap_or_else(|e| e.into_inner()).values().cloned().collect();
        everybody.push(self.me.clone());
        let Some(reference) = common_time::reference(&everybody).cloned() else { return };
        if !common_time::follows(&self.me, &reference) {
            self.following = None;
            self.estimator.clear();
            self.status = if reference.zid == self.me.zid && everybody.len() > 1 {
                "this machine is the reference of the others".to_string()
            } else if reference.zid == self.me.zid {
                "the clock of this machine: no other machine in the domain".to_string()
            } else {
                format!("the clock of this machine: the system keeps it and the one of {} synchronized", reference.host)
            };
            self.back_to_the_system();
            return;
        }
        if self.following.as_ref().map(|p| &p.zid) != Some(&reference.zid) {
            // Another reference: what was known of the last one says nothing.
            self.estimator.clear();
            self.answers.lock().unwrap_or_else(|e| e.into_inner()).clear();
            self.following = Some(reference.clone());
            self.status = format!("follows {}: asking it", reference.host);
        }
        if self.asked.map_or(true, |at| at.elapsed() >= self.ask_every()) {
            self.ask(session, &reference);
        }
        let answers: Vec<(String, Exchange)> =
            std::mem::take(&mut *self.answers.lock().unwrap_or_else(|e| e.into_inner()));
        let mut new = false;
        for (zid, exchange) in answers {
            new |= zid == reference.zid && self.estimator.add(exchange);
        }
        if new {
            self.steer(&reference);
        }
    }

    fn ask(&mut self, session: &Session, reference: &Peer) {
        self.asked = Some(Instant::now());
        let asked_mono = crom_shm::monotonic_now_ns();
        let (answers, zid) = (self.answers.clone(), reference.zid.clone());
        let _ = session.get(&ask_key(self.domain, &reference.zid), &[], None, Some(ASK_EVERY), move |reply| {
            let arrived_mono = crom_shm::monotonic_now_ns();
            let Some((received, answered)) = reply.ok.then(|| decode_answer(reply.payload)).flatten() else {
                return;
            };
            let exchange = Exchange { asked_mono, received, answered, arrived_mono };
            answers.lock().unwrap_or_else(|e| e.into_inner()).push((zid.clone(), exchange));
        });
    }

    // Brings the clock of the domain to the reference.
    fn steer(&mut self, reference: &Peer) {
        let Some(estimate) = self.estimator.estimate() else { return };
        let mono = crom_shm::monotonic_now_ns();
        let target = estimate.at(mono);
        let showing = self.clock.state().at(mono);
        let ms = |ns: i64| ns as f64 / 1e6;
        let how = steer(showing, target, estimate.drift);
        // Once it follows, a jump is made only if the last answers all say so (D-117).
        if matches!(how, Steer::Reset(_)) && self.writer.is_some() && !self.estimator.confirms(mono, showing, STEP_NS) {
            return;
        }
        // How far it is once steered: a clock set at once is where it should be.
        let apart = if matches!(how, Steer::Reset(_)) { 0 } else { target - showing };
        match (how, &self.writer) {
            (Steer::Pace { pace, .. }, Some(writer)) => writer.set_pace(pace),
            (Steer::Reset(at), Some(writer)) => {
                let text = format!(
                    "{:.0} ms from the one of {}: set at once, and time reset",
                    ms(target - showing),
                    reference.host
                );
                self.voice.say(crom::blackbox::Kind::Clock, crom::Level::Warn, &text);
                writer.reset(at, 1.0 + estimate.drift);
            }
            (how, None) => {
                // Claimed where it is (it was the system's), or where it should be.
                let (start, pace) = match how {
                    Steer::Pace { base, pace } => (base, pace),
                    Steer::Reset(at) => (at, 1.0 + estimate.drift),
                };
                match ClockWriter::claim(&self.base, ClockSource::Common, start, pace) {
                    Ok(Some(writer)) => {
                        let text =
                            format!("follows the one of {}, {:.1} ms away", reference.host, ms(target - showing));
                        self.voice.say(crom::blackbox::Kind::Clock, crom::Level::Info, &text);
                        self.writer = Some(writer);
                    }
                    // Another source took it meanwhile: next time.
                    _ => return,
                }
            }
        }
        self.status = format!(
            "follows {}: {:.1} ms apart, ±{:.1} ms, drift {:.0} ppm",
            reference.host,
            ms(apart),
            ms(estimate.uncertainty_ns),
            estimate.drift * 1e6
        );
    }

    // Following nobody, a clock that was steered goes back to the system's, without a
    // jump, and is then let go.
    fn back_to_the_system(&mut self) {
        let Some(writer) = &self.writer else { return };
        let mono = crom_shm::monotonic_now_ns();
        let showing = self.clock.state().at(mono);
        let error = crom_shm::system_now_ns().saturating_sub(showing);
        if error.abs() < LET_GO_NS {
            self.writer = None;
            return;
        }
        match steer(showing, crom_shm::system_now_ns(), 0.0) {
            Steer::Pace { pace, .. } => writer.set_pace(pace),
            Steer::Reset(_) => self.writer = None,
        }
    }
}

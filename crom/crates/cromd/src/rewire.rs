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

//! Rewiring components of other machines (`crom remap`, `crom::remote`): the programs of
//! this machine ask through a mailbox in shared memory; the daemon asks the others what
//! components they have (`@crom/<domain>/ports/<session>`, part of what exists) and has
//! the one of the component do it (`@crom_rewire/<domain>/<session>/<node>`, which access
//! control can deny: see `rewire:` in `crom.system.yaml`).

use crate::gateway::DAEMON_PREFIX;
use crom::remote::wire::{self, Request};
use crom::remote::{self, ComponentPorts};
use crom::DomainTable as _;
use crom_core::domain::Domain;
use crom_shm::mailbox::Mailbox;
use crom_zenoh::session::{PendingQuery, Queryable, Session, SessionError};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::time::{Duration, Instant};

/// The beginning of the keys of rewiring: apart from `@crom`, so that access control can
/// say who may.
pub use crom_core::keys::REWIRE_PREFIX;

/// How much longer than a request may take its answer can take to come back.
const MARGIN: Duration = Duration::from_secs(2);

fn ports_key(domain: u32, session: &str) -> String {
    format!("{DAEMON_PREFIX}/{domain}/ports/{session}")
}

fn picture_key(domain: u32, session: &str) -> String {
    format!("{DAEMON_PREFIX}/{domain}/picture/{session}")
}

// What a machine costs (D-154): read by its daemon when asked.
fn usage_key(domain: u32, session: &str) -> String {
    format!("{DAEMON_PREFIX}/{domain}/usage/{session}")
}

fn trace_key(domain: u32, session: &str) -> String {
    format!("{DAEMON_PREFIX}/{domain}/trace/{session}")
}

// Where the record of who did what of a machine is read (D-140): what only looks.
fn audit_key(domain: u32, session: &str) -> String {
    format!("{DAEMON_PREFIX}/{domain}/audit/{session}")
}

/// Where the modes of a machine are seen and changed (D-105): its daemon answers.
use crom_core::keys::modes_key;

// What a request for the modes of this machine does: `look` says them (`1`: with their
// history); `set` asks for a mode (`<mode>\t<who>`) and says its number.
fn modes_answer(domain: &Domain, host: &str, what: &str, payload: &str) -> String {
    match what {
        "look" => crom::modes::Look::here(domain, host, payload == "1").map(|l| l.encode()).unwrap_or_default(),
        _ => {
            let (mode, by) = payload.split_once('\t').unwrap_or((payload, "?"));
            let asked = match crom::modes::Table::read(domain) {
                Ok(Some(t)) if t.mode(mode).is_some() => crom::modes::ask(domain, mode, by),
                Ok(Some(t)) => {
                    let names: Vec<&str> = t.modes.iter().map(|m| m.name.as_str()).collect();
                    Err(format!("no mode '{mode}' on {host} (there are: {})", names.join(", ")))
                }
                Ok(None) => Err(format!("{host} has no modes")),
                Err(e) => Err(e),
            };
            // Who asked, as the request says it (D-140).
            crom::audit::note_for(domain, "mode", host, mode, &crom::audit::result_of(&asked), by, None);
            match asked {
                Ok(n) => format!("ok\t{n}"),
                Err(why) => format!("err\t{why}"),
            }
        }
    }
}

use crom_core::keys::rewire_key;

// What the daemon of a machine says of it: its session and name, then its components.
fn ports_answer(domain: &Domain, session: &str, host: &str) -> String {
    format!("@{session}\t{host}\n{}", wire::ports_text(&remote::ports_here(domain, host)))
}

fn parse_answer(text: &str) -> Option<(String, String, Vec<ComponentPorts>)> {
    let (head, rest) = text.split_once('\n').unwrap_or((text, ""));
    let (session, host) = head.strip_prefix('@')?.split_once('\t')?;
    Some((session.to_string(), host.to_string(), wire::parse_ports(rest)))
}

// The reason an error gives, without saying again that it is about remapping.
fn reason(e: &crom::Error) -> String {
    match e {
        crom::Error::Remap { rule, reason } if rule.is_empty() => reason.clone(),
        other => other.to_string(),
    }
}

// Every answer to a query of `key`, as they come, until there are no more or `timeout`.
fn ask_all(session: &Session, key: &str, payload: &[u8], timeout: Duration) -> Result<Vec<Vec<u8>>, SessionError> {
    let (tx, rx) = mpsc::channel::<Vec<u8>>();
    session.get(key, payload, None, Some(timeout), move |reply| {
        if reply.ok {
            let _ = tx.send(reply.payload.to_vec());
        }
    })?;
    let deadline = Instant::now() + timeout + Duration::from_millis(500);
    let mut found = Vec::new();
    // Until the callback is dropped (no more answers) or it is too late.
    while let Ok(answer) = rx.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
        found.push(answer);
    }
    Ok(found)
}

/// How long a machine whose daemon left is still told as silent: one switched off on
/// purpose does not stay for ever.
pub(crate) const FORGET: Duration = Duration::from_secs(600);

/// The other daemons of the domain (D-95): those that are there, by their liveliness, and
/// the machines whose daemon left, with when.
#[derive(Debug, Default)]
pub(crate) struct Daemons {
    /// Machine of each daemon there, by session.
    pub(crate) live: BTreeMap<String, String>,
    gone: BTreeMap<String, Instant>,
}

impl Daemons {
    /// A daemon came: its machine is back, whatever its session.
    pub(crate) fn arrived(&mut self, session: &str, host: &str) {
        self.live.insert(session.to_string(), host.to_string());
        self.gone.remove(host);
    }

    /// A daemon left: its machine is told as silent for a while, unless another of its
    /// daemons is still there.
    pub(crate) fn left(&mut self, session: &str, now: Instant) {
        if let Some(host) = self.live.remove(session) {
            if !self.live.values().any(|h| *h == host) {
                self.gone.insert(host, now);
            }
        }
    }

    /// The machines whose daemon left less than [`FORGET`] ago, and how long ago.
    pub(crate) fn gone(&mut self, now: Instant) -> Vec<(String, Duration)> {
        self.gone.retain(|_, since| now.saturating_duration_since(*since) < FORGET);
        self.gone.iter().map(|(h, since)| (h.clone(), now.saturating_duration_since(*since))).collect()
    }
}

struct Shared {
    session: Session,
    // The other daemons of the domain.
    hosts: Arc<Mutex<Daemons>>,
    domain: Domain,
    session_id: String,
    host: String,
}

impl Shared {
    // The other machines: their session, their name, their components.
    fn others(&self) -> Vec<(String, String, Vec<ComponentPorts>)> {
        // Each by its own key: a query of a pattern does not reach the queryables of other
        // peers, one of a key does.
        let sessions: Vec<String> = self.hosts.lock().unwrap_or_else(|e| e.into_inner()).live.keys().cloned().collect();
        let (tx, rx) = mpsc::channel::<Vec<u8>>();
        let mut asked = 0;
        for session in sessions.iter().filter(|s| **s != self.session_id) {
            let tx = tx.clone();
            let sent = self.session.get(
                &ports_key(self.domain.id(), session),
                &[],
                None,
                Some(remote::GATHER),
                move |reply| {
                    if reply.ok {
                        let _ = tx.send(reply.payload.to_vec());
                    }
                },
            );
            asked += usize::from(sent.is_ok());
        }
        drop(tx);
        let deadline = Instant::now() + remote::GATHER + Duration::from_millis(500);
        let mut found = Vec::new();
        if asked > 0 {
            // Until every answer came (the callbacks are dropped) or it is too late.
            while let Ok(answer) = rx.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
                found.extend(parse_answer(&String::from_utf8_lossy(&answer)));
            }
        }
        found.retain(|(session, _, _)| *session != self.session_id);
        found.sort_by(|a, b| a.1.cmp(&b.1));
        found
    }

    // What the other machines have, each from its daemon (D-95): asked only now. First a
    // `silent` line for each machine that did not answer in time or whose daemon left.
    fn other_pictures(&self) -> String {
        self.gather(picture_key)
    }

    // What every other machine says to the query of `key` (its pictures, what it costs), each
    // answer as it came, after a `silent` line for each that did not answer or left.
    fn gather(&self, key: fn(u32, &str) -> String) -> String {
        let (asking, gone) = {
            let mut daemons = self.hosts.lock().unwrap_or_else(|e| e.into_inner());
            let asking: Vec<(String, String)> = daemons
                .live
                .iter()
                .filter(|(s, _)| **s != self.session_id)
                .map(|(s, h)| (s.clone(), h.clone()))
                .collect();
            (asking, daemons.gone(Instant::now()))
        };
        let (tx, rx) = mpsc::channel::<(usize, Vec<u8>)>();
        let mut unanswered: BTreeMap<usize, String> = BTreeMap::new();
        for (index, (session, host)) in asking.iter().enumerate() {
            // One that cannot even be asked is silent too.
            let tx = tx.clone();
            let _ = self.session.get(&key(self.domain.id(), session), &[], None, Some(remote::GATHER), move |reply| {
                if reply.ok {
                    let _ = tx.send((index, reply.payload.to_vec()));
                }
            });
            unanswered.insert(index, host.clone());
        }
        drop(tx);
        let deadline = Instant::now() + remote::GATHER + Duration::from_millis(500);
        let mut pictures = String::new();
        while let Ok((index, answer)) = rx.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
            unanswered.remove(&index);
            pictures.push_str(&String::from_utf8_lossy(&answer));
        }
        let mut silent: Vec<remote::Silent> =
            unanswered.into_values().map(|host| remote::Silent { host, gone_for: None }).collect();
        silent.extend(gone.into_iter().map(|(host, ago)| remote::Silent { host, gone_for: Some(ago) }));
        let mut out = remote::silent_text(&silent);
        out.push_str(&pictures);
        out
    }

    // The trace of a machine (this one too), written to a file of the domain: it can be
    // larger than what the mailbox carries. Answers `file:<path>`.
    fn trace_of(&self, machine: &str, follow: Duration, stop: &crom_shm::Stop) -> Result<String, String> {
        let follow = follow.min(remote::TRACE_LIMIT);
        let text = if machine == self.host {
            let (recs, lost) = crom::traces::collect(&self.domain, follow, Some(stop))?;
            crom::traces::to_text(&recs, lost)
        } else {
            let hosts = self.hosts.lock().unwrap_or_else(|e| e.into_inner()).live.clone();
            let Some(session) = hosts.iter().find(|(_, h)| h.as_str() == machine).map(|(s, _)| s.clone()) else {
                let mut names: Vec<String> = hosts.into_values().collect();
                names.push(self.host.clone());
                names.sort();
                return Err(format!("no machine called {machine} in the domain (there are: {})", names.join(", ")));
            };
            let payload = crom_shm::ns_of(follow).to_string();
            let answers =
                ask_all(&self.session, &trace_key(self.domain.id(), &session), payload.as_bytes(), follow + MARGIN)
                    .map_err(|e| format!("cannot ask {machine}: {e}"))?;
            let answer = answers.into_iter().next().ok_or_else(|| format!("{machine} did not answer in time"))?;
            String::from_utf8_lossy(&answer).into_owned()
        };
        let path = self.domain.shm_dir().join(format!(".cromd.trace.{}", std::process::id() ^ rand_tag()));
        crom_shm::files::write_atomic(&path, text.as_bytes(), crom_shm::files::Durable::No)
            .map_err(|e| format!("cannot write the trace: {e}"))?;
        Ok(format!("file:{}", path.display()))
    }

    // The record of who did what of a machine (this one too), written to a file of the domain
    // as a trace is. Answers `file:<path>`.
    fn audit_of(&self, machine: &str) -> Result<String, String> {
        let text = if machine == self.host {
            crom::audit::to_text(&crom::audit::entries(&self.domain))
        } else {
            let hosts = self.hosts.lock().unwrap_or_else(|e| e.into_inner()).live.clone();
            let Some(session) = hosts.iter().find(|(_, h)| h.as_str() == machine).map(|(s, _)| s.clone()) else {
                let mut names: Vec<String> = hosts.into_values().collect();
                names.push(self.host.clone());
                names.sort();
                return Err(format!("no machine called {machine} in the domain (there are: {})", names.join(", ")));
            };
            let answers = ask_all(&self.session, &audit_key(self.domain.id(), &session), b"", remote::GATHER * 3)
                .map_err(|e| format!("cannot ask {machine}: {e}"))?;
            let answer = answers.into_iter().next().ok_or_else(|| format!("{machine} did not answer in time"))?;
            String::from_utf8_lossy(&answer).into_owned()
        };
        let path = self.domain.shm_dir().join(format!(".cromd.audit.{}", std::process::id() ^ rand_tag()));
        crom_shm::files::write_atomic(&path, text.as_bytes(), crom_shm::files::Durable::No)
            .map_err(|e| format!("cannot write the record: {e}"))?;
        Ok(format!("file:{}", path.display()))
    }

    // What a program of this machine asks.
    fn handle(&self, request: &str, stop: &crom_shm::Stop) -> Result<String, String> {
        let request = Request::parse(request).ok_or_else(|| wire::refusal(request))?;
        match &request {
            Request::Ports => {
                let mut all = remote::ports_here(&self.domain, &self.host);
                for (_, _, theirs) in self.others() {
                    all.extend(theirs);
                }
                Ok(wire::ports_text(&all))
            }
            Request::Pictures => Ok(self.other_pictures()),
            Request::Usage => Ok(self.gather(usage_key)),
            Request::Modes { machine, log } => self.modes(machine.as_deref(), *log),
            Request::ModeSet { machine, mode, by } => self.mode_set(machine.as_deref(), mode, by),
            Request::Trace { machine, follow } => self.trace_of(machine, *follow, stop),
            Request::Audit { machine } => self.audit_of(machine),
            Request::Remap { machine, node, .. }
            | Request::Reset { machine, node, .. }
            | Request::Check { machine, node, .. } => {
                let here = remote::ports_here(&self.domain, &self.host).iter().any(|c| &c.node == node);
                let mut places: Vec<(Option<String>, String)> = Vec::new();
                if here {
                    places.push((None, self.host.clone()));
                }
                let others = self.others();
                for (session, host, theirs) in &others {
                    if theirs.iter().any(|c| &c.node == node) {
                        places.push((Some(session.clone()), host.clone()));
                    }
                }
                if let Some(m) = machine {
                    let known = *m == self.host || others.iter().any(|(_, h, _)| h == m);
                    if !known {
                        let mut names: Vec<&str> = others.iter().map(|(_, h, _)| h.as_str()).collect();
                        names.push(&self.host);
                        names.sort_unstable();
                        return Err(format!("no machine called {m} in the domain (there are: {})", names.join(", ")));
                    }
                    places.retain(|(_, h)| h == m);
                }
                match places.as_slice() {
                    [] => Err(match machine {
                        Some(m) => format!("no component called {node} runs on {m}"),
                        None => format!("no component called {node} runs on any machine of the domain"),
                    }),
                    [(None, _)] => self.here(&request),
                    [(Some(session), host)] => self.there(&request, session, host),
                    many => {
                        let hosts: Vec<&str> = many.iter().map(|(_, h)| h.as_str()).collect();
                        Err(format!(
                            "{node} runs on several machines ({}): say which, as {}:{node}",
                            hosts.join(", "),
                            hosts[0]
                        ))
                    }
                }
            }
        }
    }

    // The other daemons of the domain: session and machine.
    fn other_daemons(&self) -> Vec<(String, String)> {
        let daemons = self.hosts.lock().unwrap_or_else(|e| e.into_inner());
        daemons.live.iter().filter(|(s, _)| **s != self.session_id).map(|(s, h)| (s.clone(), h.clone())).collect()
    }

    // The modes of every machine that has them, or of `machine`.
    fn looks(&self, machine: Option<&str>, log: bool) -> Result<Vec<crom::modes::Look>, String> {
        let others = self.other_daemons();
        if let Some(m) = machine {
            if m != self.host && !others.iter().any(|(_, h)| h == m) {
                let mut names: Vec<&str> = others.iter().map(|(_, h)| h.as_str()).collect();
                names.push(&self.host);
                names.sort_unstable();
                return Err(format!("no machine called {m} in the domain (there are: {})", names.join(", ")));
            }
        }
        let mut found: Vec<crom::modes::Look> = Vec::new();
        if machine.map_or(true, |m| m == self.host) {
            found.extend(crom::modes::Look::here(&self.domain, &self.host, log));
        }
        let (tx, rx) = mpsc::channel::<Vec<u8>>();
        for (session, host) in others.iter().filter(|(_, h)| machine.map_or(true, |m| m == h)) {
            let tx = tx.clone();
            let key = modes_key(self.domain.id(), session, host, "look");
            let _ = self.session.get(&key, if log { b"1" } else { b"0" }, None, Some(remote::GATHER), move |reply| {
                if reply.ok {
                    let _ = tx.send(reply.payload.to_vec());
                }
            });
        }
        drop(tx);
        let deadline = Instant::now() + remote::GATHER + Duration::from_millis(500);
        while let Ok(answer) = rx.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
            found.extend(crom::modes::Look::decode_all(&String::from_utf8_lossy(&answer)));
        }
        found.sort_by(|a, b| a.host.cmp(&b.host));
        Ok(found)
    }

    fn modes(&self, machine: Option<&str>, log: bool) -> Result<String, String> {
        Ok(self.looks(machine, log)?.iter().map(crom::modes::Look::encode).collect())
    }

    // A change of mode: here, or by the daemon of the machine that has the modes.
    fn mode_set(&self, machine: Option<&str>, mode: &str, by: &str) -> Result<String, String> {
        let host = match machine {
            Some(m) => m.to_string(),
            None => {
                let with: Vec<String> = self.looks(None, false)?.into_iter().map(|l| l.host).collect();
                match with.as_slice() {
                    [] => return Err("no machine of the domain has modes (crom mode load)".into()),
                    [one] => one.clone(),
                    many => {
                        return Err(format!(
                            "several machines have modes ({}): say which with --machine",
                            many.join(", ")
                        ))
                    }
                }
            }
        };
        let answer = if host == self.host {
            modes_answer(&self.domain, &self.host, "set", &format!("{mode}\t{by}"))
        } else {
            let others = self.other_daemons();
            let Some((session, _)) = others.iter().find(|(_, h)| *h == host) else {
                return Err(format!("no machine called {host} in the domain"));
            };
            let key = modes_key(self.domain.id(), session, &host, "set");
            let answers = ask_all(&self.session, &key, format!("{mode}\t{by}").as_bytes(), remote::GATHER)
                .map_err(|e| format!("cannot ask {host}: {e}"))?;
            let Some(answer) = answers.into_iter().next() else {
                return Err(format!(
                    "{host} did not answer: this machine may not change its modes (access), or {host} is gone"
                ));
            };
            String::from_utf8_lossy(&answer).into_owned()
        };
        match answer.split_once('\t') {
            Some(("ok", number)) => Ok(format!("{host}\t{number}")),
            Some(("err", why)) => Err(why.to_string()),
            _ => Err(format!("{host} answered something that is not an answer")),
        }
    }

    // Done on this machine.
    fn here(&self, request: &Request) -> Result<String, String> {
        let done = match request {
            Request::Remap { node, rules, when_ready, timeout, .. } => {
                let rules: Vec<(&str, &str)> = rules.iter().map(|(a, b)| (a.as_str(), b.as_str())).collect();
                remote::remap_here(&self.domain, node, &rules, *when_ready, *timeout)
            }
            Request::Reset { node, timeout, .. } => remote::reset_here(&self.domain, node, *timeout),
            Request::Check { node, rules, when_ready, .. } => {
                let rules: Vec<(&str, &str)> = rules.iter().map(|(a, b)| (a.as_str(), b.as_str())).collect();
                remote::check_here(&self.domain, node, &rules, *when_ready)
            }
            Request::Ports
            | Request::Pictures
            | Request::Usage
            | Request::Trace { .. }
            | Request::Audit { .. }
            | Request::Modes { .. }
            | Request::ModeSet { .. } => return Err("not a request for a component".into()),
        };
        done.map(|d| wire::remapped_text(&d)).map_err(|e| reason(&e))
    }

    // Done by the daemon of another machine.
    fn there(&self, request: &Request, session: &str, host: &str) -> Result<String, String> {
        let (node, timeout) = match request {
            Request::Remap { node, timeout, .. }
            | Request::Reset { node, timeout, .. }
            | Request::Check { node, timeout, .. } => (node, *timeout),
            Request::Ports
            | Request::Pictures
            | Request::Usage
            | Request::Trace { .. }
            | Request::Audit { .. }
            | Request::Modes { .. }
            | Request::ModeSet { .. } => return Err("not a request for a component".into()),
        };
        let key = rewire_key(self.domain.id(), session, node);
        let answers = ask_all(&self.session, &key, request.text().as_bytes(), timeout + MARGIN)
            .map_err(|e| format!("cannot ask {host}: {e}"))?;
        let Some(answer) = answers.first() else {
            return Err(format!(
                "{host} did not answer: this machine may not rewire {node} (access), or {host} is gone"
            ));
        };
        let text = String::from_utf8_lossy(answer);
        match text.split_once('\n') {
            Some(("ok", done)) => Ok(done.to_string()),
            Some(("err", why)) => Err(format!("on {host}: {why}")),
            _ => Err(format!("{host} answered something that is not an answer")),
        }
    }
}

// What another machine asks to look at.
enum Look {
    Picture,
    Usage,
}

/// How long the readers of what is looked at stay without questions (D-158).
const LOOKS_REST: Duration = Duration::from_secs(10);

// The readers of what is looked at, while they are asked.
#[derive(Default)]
struct Readers {
    picture: Option<crom::picture::Reader>,
    usage: Option<crom::system::usage::Reader>,
}

impl Readers {
    fn held(&self) -> bool {
        self.picture.is_some() || self.usage.is_some()
    }
}

// What a thread of rewiring is given: something to do, or to stop.
enum Job<T> {
    Do(T, PendingQuery),
    Stop,
}

/// Rewiring from and for other machines, while the daemon lives.
pub(crate) struct Rewire {
    stop: Arc<AtomicBool>,
    threads: Vec<crom_shm::Worker>,
    // What wakes each thread to stop it (D-96): a word in its channel, the bell of the mailbox.
    stop_rewire: mpsc::Sender<Job<String>>,
    stop_trace: mpsc::Sender<Job<Duration>>,
    stop_looks: mpsc::Sender<Job<Look>>,
    mailbox: Arc<Mailbox>,
    _ports: Queryable,
    _picture: Queryable,
    _usage: Queryable,
    _trace: Queryable,
    _audit: Queryable,
    _rewire: Queryable,
    _modes: Vec<Queryable>,
}

impl Rewire {
    /// Answers the other daemons and the programs of this machine.
    pub(crate) fn start(
        session: &Session,
        domain: &Domain,
        session_id: &str,
        host: &str,
        hosts: Arc<Mutex<Daemons>>,
    ) -> Result<Rewire, String> {
        let shared = Arc::new(Shared {
            session: session.clone(),
            hosts,
            domain: domain.clone(),
            session_id: session_id.to_string(),
            host: host.to_string(),
        });
        let stop = Arc::new(AtomicBool::new(false));
        let mailbox = Arc::new(
            Mailbox::create(&domain.daemon_mailbox()).map_err(|e| format!("cannot make the mailbox of cromd: {e}"))?,
        );

        // What this machine has: answered at once.
        let (s, key) = (shared.clone(), ports_key(domain.id(), session_id));
        let reply_key = key.clone();
        let ports = session
            .declare_queryable(&key, move |query| {
                if let Some(pending) = query.keep() {
                    let _ = pending.reply(&reply_key, ports_answer(&s.domain, &s.session_id, &s.host).as_bytes(), None);
                }
            })
            .map_err(|e| e.to_string())?;

        // What this machine has, in detail, and what it costs (D-154), for the tools of
        // another: read only when asked, by a thread of its own (never on Zenoh's).
        let (looks_tx, looks_rx) = mpsc::channel::<Job<Look>>();
        let stop_looks = looks_tx.clone();
        let picture_tx = looks_tx.clone();
        let picture = session
            .declare_queryable(&picture_key(domain.id(), session_id), move |query| {
                if let Some(pending) = query.keep() {
                    let _ = picture_tx.send(Job::Do(Look::Picture, pending));
                }
            })
            .map_err(|e| e.to_string())?;
        let usage = session
            .declare_queryable(&usage_key(domain.id(), session_id), move |query| {
                if let Some(pending) = query.keep() {
                    let _ = looks_tx.send(Job::Do(Look::Usage, pending));
                }
            })
            .map_err(|e| e.to_string())?;

        // Its trace, for the tools of another machine: read during the time asked, by a
        // thread of its own (never on Zenoh's), one at a time.
        let (trace_tx, trace_rx) = mpsc::channel::<Job<Duration>>();
        let stop_trace = trace_tx.clone();
        let trace_reply = trace_key(domain.id(), session_id);
        let trace = session
            .declare_queryable(&trace_reply.clone(), move |query| {
                let follow = String::from_utf8_lossy(query.payload).parse::<u64>().map(Duration::from_nanos);
                if let (Ok(follow), Some(pending)) = (follow, query.keep()) {
                    let _ = trace_tx.send(Job::Do(follow.min(remote::TRACE_LIMIT), pending));
                }
            })
            .map_err(|e| e.to_string())?;

        // Its record of who did what, for the tools of another machine: read when asked.
        let (s, audit_reply) = (shared.clone(), audit_key(domain.id(), session_id));
        let audit = session
            .declare_queryable(&audit_reply.clone(), move |query| {
                if let Some(pending) = query.keep() {
                    let text = crom::audit::to_text(&crom::audit::entries(&s.domain));
                    let _ = pending.reply(&audit_reply, text.as_bytes(), None);
                }
            })
            .map_err(|e| e.to_string())?;

        // Its modes, seen and changed from other machines: files read and written, at once.
        let mut modes = Vec::new();
        for what in ["look", "set"] {
            let key = modes_key(domain.id(), session_id, host, what);
            let (s, reply_key) = (shared.clone(), key.clone());
            let q = session
                .declare_queryable(&key, move |query| {
                    let payload = String::from_utf8_lossy(query.payload).into_owned();
                    if let Some(pending) = query.keep() {
                        let answer = modes_answer(&s.domain, &s.host, what, &payload);
                        let _ = pending.reply(&reply_key, answer.as_bytes(), None);
                    }
                })
                .map_err(|e| e.to_string())?;
            modes.push(q);
        }

        // Requests for its components: done by a thread of their own, never on Zenoh's.
        let (tx, rx) = mpsc::channel::<Job<String>>();
        let stop_rewire = tx.clone();
        let rewire = session
            .declare_queryable(&format!("{REWIRE_PREFIX}/{}/{session_id}/**", domain.id()), move |query| {
                let text = String::from_utf8_lossy(query.payload).into_owned();
                if let Some(pending) = query.keep() {
                    let _ = tx.send(Job::Do(text, pending));
                }
            })
            .map_err(|e| e.to_string())?;
        let mut threads = Vec::new();
        let s = shared.clone();
        let worker = |name: &str, body: Box<dyn FnOnce(&crom_shm::Stop) + Send>| {
            crom_shm::Worker::spawn(name, body).map_err(|e| format!("cannot start {name}: {e}"))
        };
        threads.push(worker(
            "cromd-rewire",
            Box::new(move |stop| {
                // Asleep until a request or the word to stop comes.
                while !stop.stopped() {
                    let Ok(Job::Do(text, pending)) = rx.recv() else { break };
                    let request = Request::parse(&text);
                    let node = match &request {
                        Some(
                            Request::Remap { node, .. } | Request::Reset { node, .. } | Request::Check { node, .. },
                        ) => node.clone(),
                        _ => continue,
                    };
                    let done = request.as_ref().map(|r| s.here(r));
                    // Asked by another machine: its own audit says who (D-140).
                    let detail = match &request {
                        Some(Request::Remap { rules, .. }) => {
                            rules.iter().map(|(a, b)| format!("{a}:={b}")).collect::<Vec<_>>().join(" ")
                        }
                        _ => "back where declared".to_string(),
                    };
                    // A check changes nothing: not noted.
                    let changes = !matches!(request, Some(Request::Check { .. }));
                    if let (Some(done), true) = (&done, changes) {
                        let result = crom::audit::result_of(done);
                        crom::audit::note_for(
                            &s.domain,
                            "remap",
                            &node,
                            &detail,
                            &result,
                            "another machine, through Zenoh",
                            None,
                        );
                    }
                    let answer = match done {
                        Some(Ok(done)) => format!("ok\n{done}"),
                        Some(Err(why)) => format!("err\n{why}"),
                        None => continue,
                    };
                    let _ = pending.reply(&rewire_key(s.domain.id(), &s.session_id, &node), answer.as_bytes(), None);
                }
            }),
        )?);

        let s = shared.clone();
        threads.push(worker(
            "cromd-looks",
            Box::new(move |stop| {
                // The readers stay while they are asked (D-158), and are let go after a rest
                // without questions: what they keep mapped of processes that ended goes with
                // them. Asleep until asked while it keeps none.
                let mut readers = Readers::default();
                while !stop.stopped() {
                    let job = if readers.held() {
                        looks_rx.recv_timeout(LOOKS_REST)
                    } else {
                        looks_rx.recv().map_err(Into::into)
                    };
                    let (look, pending) = match job {
                        Ok(Job::Do(look, pending)) => (look, pending),
                        Ok(Job::Stop) | Err(mpsc::RecvTimeoutError::Disconnected) => break,
                        Err(mpsc::RecvTimeoutError::Timeout) => {
                            readers = Readers::default();
                            continue;
                        }
                    };
                    let (key, text) = match look {
                        Look::Picture => {
                            let reader = readers.picture.get_or_insert_with(|| crom::picture::Reader::new(&s.domain));
                            let Ok(picture) = reader.take(&s.host) else { continue };
                            (picture_key(s.domain.id(), &s.session_id), picture.encode())
                        }
                        Look::Usage => {
                            let reader =
                                readers.usage.get_or_insert_with(|| crom::system::usage::Reader::new(&s.domain));
                            let (mut reading, _) = reader.read();
                            reading.machine = s.host.clone();
                            (usage_key(s.domain.id(), &s.session_id), crom::system::usage::encode(&reading))
                        }
                    };
                    let _ = pending.reply(&key, text.as_bytes(), None);
                }
            }),
        )?);

        let s = shared.clone();
        threads.push(worker(
            "cromd-traces",
            Box::new(move |stop| {
                while !stop.stopped() {
                    let Ok(Job::Do(follow, pending)) = trace_rx.recv() else { break };
                    let text = match crom::traces::collect(&s.domain, follow, Some(stop)) {
                        Ok((recs, lost)) => crom::traces::to_text(&recs, lost),
                        Err(why) => format!("lost\t0\n# {why}\n"),
                    };
                    let _ = pending.reply(&trace_reply, text.as_bytes(), None);
                }
            }),
        )?);

        // What the programs of this machine ask.
        let (s, mb) = (shared, mailbox.clone());
        threads.push(worker(
            "cromd-mailbox",
            Box::new(move |stop| {
                // Asleep until a request rings, or the bell rung to stop it; a program that
                // leaves a request without ringing (an old one) is heard within a second.
                while !stop.stopped() {
                    if let Some((seq, text)) = mb.wait(Duration::from_secs(1)) {
                        match s.handle(&text, stop) {
                            Ok(done) => mb.answer(seq, true, &done),
                            Err(why) => mb.answer(seq, false, &why),
                        }
                    }
                }
            }),
        )?);
        Ok(Rewire {
            stop,
            threads,
            stop_rewire,
            stop_trace,
            stop_looks,
            mailbox,
            _ports: ports,
            _picture: picture,
            _usage: usage,
            _trace: trace,
            _audit: audit,
            _rewire: rewire,
            _modes: modes,
        })
    }
}

impl Drop for Rewire {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        // Each woken at once, not at a next look.
        let _ = self.stop_rewire.send(Job::Stop);
        let _ = self.stop_trace.send(Job::Stop);
        let _ = self.stop_looks.send(Job::Stop);
        self.mailbox.wake();
        // Each stopped (a trace being followed ends at once) and joined.
        for worker in &self.threads {
            worker.stop_handle().stop();
        }
        self.threads.clear();
    }
}

// A tag that makes the name of a file of an answer not clash with another of now.
fn rand_tag() -> u32 {
    let mut b = [0u8; 4];
    crom_shm::random_bytes(&mut b);
    u32::from_le_bytes(b)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_daemon_that_leaves_makes_its_machine_silent_until_it_comes_back_or_is_forgotten() {
        let t0 = Instant::now();
        let mut d = Daemons::default();
        d.arrived("s1", "robot-b");
        d.arrived("s2", "robot-c");
        assert!(d.gone(t0).is_empty());
        d.left("s1", t0);
        assert_eq!(d.live.len(), 1);
        assert_eq!(d.gone(t0 + Duration::from_secs(5)), vec![("robot-b".to_string(), Duration::from_secs(5))]);
        // Unknown sessions leaving change nothing; a second leave does not reset the time.
        d.left("nobody", t0);
        d.left("s1", t0 + Duration::from_secs(9));
        assert_eq!(d.gone(t0 + Duration::from_secs(10))[0].1, Duration::from_secs(10));
        // Back with another session: not silent.
        d.arrived("s3", "robot-b");
        assert!(d.gone(t0 + Duration::from_secs(11)).is_empty());
        // Forgotten after FORGET.
        d.left("s2", t0);
        assert_eq!(d.gone(t0 + FORGET - Duration::from_millis(1)).len(), 1);
        assert!(d.gone(t0 + FORGET).is_empty());
        assert!(d.gone(t0).is_empty(), "forgotten for good");
        // Two daemons of one machine: silent only when the last goes.
        d.arrived("a1", "twin");
        d.arrived("a2", "twin");
        d.left("a1", t0);
        assert!(d.gone(t0).is_empty());
        d.left("a2", t0);
        assert_eq!(d.gone(t0).len(), 1);
    }

    #[test]
    fn what_a_daemon_says_of_its_machine_is_read_back() {
        let text = "@abc\trobot-b\n/x\t7\trobot-b\n\tin\t/a\t/b\tt/msg/T\n";
        let (session, host, ports) = parse_answer(text).unwrap();
        assert_eq!((session.as_str(), host.as_str()), ("abc", "robot-b"));
        assert_eq!(ports.len(), 1);
        assert_eq!(ports[0].ports[0].current, "/b");
        assert!(parse_answer("no head\n/x\t7\tm\n").is_none());
        assert_eq!(rewire_key(3, "zz", "/nav/planner"), "@crom_rewire/3/zz/nav/planner");
        assert_eq!(ports_key(3, "*"), "@crom/3/ports/*");
        let e = crom::Error::Remap { rule: String::new(), reason: "why".into() };
        assert_eq!(reason(&e), "why");
    }
}

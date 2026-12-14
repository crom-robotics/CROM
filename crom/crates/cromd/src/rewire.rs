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
use crom_core::domain::Domain;
use crom_shm::mailbox::Mailbox;
use crom_zenoh::session::{PendingQuery, Queryable, Session, SessionError};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// The beginning of the keys of rewiring: apart from `@crom`, so that access control can
/// say who may.
pub const REWIRE_PREFIX: &str = "@crom_rewire";

/// How much longer than a request may take its answer can take to come back.
const MARGIN: Duration = Duration::from_secs(2);

fn ports_key(domain: u32, session: &str) -> String {
    format!("{DAEMON_PREFIX}/{domain}/ports/{session}")
}

fn picture_key(domain: u32, session: &str) -> String {
    format!("{DAEMON_PREFIX}/{domain}/picture/{session}")
}

fn trace_key(domain: u32, session: &str) -> String {
    format!("{DAEMON_PREFIX}/{domain}/trace/{session}")
}

fn rewire_key(domain: u32, session: &str, node: &str) -> String {
    format!("{REWIRE_PREFIX}/{domain}/{session}{node}")
}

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

struct Shared {
    session: Session,
    // The other daemons of the domain, by session: their machine.
    hosts: Arc<Mutex<BTreeMap<String, String>>>,
    domain: Domain,
    session_id: String,
    host: String,
}

impl Shared {
    // The other machines: their session, their name, their components.
    fn others(&self) -> Vec<(String, String, Vec<ComponentPorts>)> {
        // Each by its own key: a query of a pattern does not reach the queryables of other
        // peers, one of a key does.
        let sessions: Vec<String> = self.hosts.lock().unwrap_or_else(|e| e.into_inner()).keys().cloned().collect();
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

    // What the other machines have, each from its daemon (D-95): asked only now.
    fn other_pictures(&self) -> String {
        let sessions: Vec<String> = self.hosts.lock().unwrap_or_else(|e| e.into_inner()).keys().cloned().collect();
        let (tx, rx) = mpsc::channel::<Vec<u8>>();
        let mut asked = 0;
        for session in sessions.iter().filter(|s| **s != self.session_id) {
            let tx = tx.clone();
            let sent = self.session.get(
                &picture_key(self.domain.id(), session),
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
        let mut out = String::new();
        if asked > 0 {
            while let Ok(answer) = rx.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
                out.push_str(&String::from_utf8_lossy(&answer));
            }
        }
        out
    }

    // The trace of a machine (this one too), written to a file of the domain: it can be
    // larger than what the mailbox carries. Answers `file:<path>`.
    fn trace_of(&self, machine: &str, follow: Duration) -> Result<String, String> {
        let follow = follow.min(remote::TRACE_LIMIT);
        let text = if machine == self.host {
            let (recs, lost) = crom::traces::collect(&self.domain, follow)?;
            crom::traces::to_text(&recs, lost)
        } else {
            let hosts = self.hosts.lock().unwrap_or_else(|e| e.into_inner()).clone();
            let Some(session) = hosts.iter().find(|(_, h)| h.as_str() == machine).map(|(s, _)| s.clone()) else {
                let mut names: Vec<String> = hosts.into_values().collect();
                names.push(self.host.clone());
                names.sort();
                return Err(format!("no machine called {machine} in the domain (there are: {})", names.join(", ")));
            };
            let payload = u64::try_from(follow.as_nanos()).unwrap_or(u64::MAX).to_string();
            let answers =
                ask_all(&self.session, &trace_key(self.domain.id(), &session), payload.as_bytes(), follow + MARGIN)
                    .map_err(|e| format!("cannot ask {machine}: {e}"))?;
            let answer = answers.into_iter().next().ok_or_else(|| format!("{machine} did not answer in time"))?;
            String::from_utf8_lossy(&answer).into_owned()
        };
        let path = self.domain.shm_dir().join(format!(".cromd.trace.{}", std::process::id() ^ rand_tag()));
        std::fs::write(&path, text).map_err(|e| format!("cannot write the trace: {e}"))?;
        Ok(format!("file:{}", path.display()))
    }

    // What a program of this machine asks.
    fn handle(&self, request: &str) -> Result<String, String> {
        let request = Request::parse(request).ok_or_else(|| format!("not a request: {request:?}"))?;
        match &request {
            Request::Ports => {
                let mut all = remote::ports_here(&self.domain, &self.host);
                for (_, _, theirs) in self.others() {
                    all.extend(theirs);
                }
                Ok(wire::ports_text(&all))
            }
            Request::Pictures => Ok(self.other_pictures()),
            Request::Trace { machine, follow } => self.trace_of(machine, *follow),
            Request::Remap { machine, node, .. } | Request::Reset { machine, node, .. } => {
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

    // Done on this machine.
    fn here(&self, request: &Request) -> Result<String, String> {
        let done = match request {
            Request::Remap { node, rules, when_ready, timeout, .. } => {
                let rules: Vec<(&str, &str)> = rules.iter().map(|(a, b)| (a.as_str(), b.as_str())).collect();
                remote::remap_here(&self.domain, node, &rules, *when_ready, *timeout)
            }
            Request::Reset { node, timeout, .. } => remote::reset_here(&self.domain, node, *timeout),
            Request::Ports | Request::Pictures | Request::Trace { .. } => {
                return Err("not a request for a component".into())
            }
        };
        done.map(|d| wire::remapped_text(&d)).map_err(|e| reason(&e))
    }

    // Done by the daemon of another machine.
    fn there(&self, request: &Request, session: &str, host: &str) -> Result<String, String> {
        let (node, timeout) = match request {
            Request::Remap { node, timeout, .. } | Request::Reset { node, timeout, .. } => (node, *timeout),
            Request::Ports | Request::Pictures | Request::Trace { .. } => {
                return Err("not a request for a component".into())
            }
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

/// Rewiring from and for other machines, while the daemon lives.
pub(crate) struct Rewire {
    stop: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
    _ports: Queryable,
    _picture: Queryable,
    _trace: Queryable,
    _rewire: Queryable,
}

impl Rewire {
    /// Answers the other daemons and the programs of this machine.
    pub(crate) fn start(
        session: &Session,
        domain: &Domain,
        session_id: &str,
        host: &str,
        hosts: Arc<Mutex<BTreeMap<String, String>>>,
    ) -> Result<Rewire, String> {
        let shared = Arc::new(Shared {
            session: session.clone(),
            hosts,
            domain: domain.clone(),
            session_id: session_id.to_string(),
            host: host.to_string(),
        });
        let stop = Arc::new(AtomicBool::new(false));
        let mailbox =
            Mailbox::create(&domain.daemon_mailbox()).map_err(|e| format!("cannot make the mailbox of cromd: {e}"))?;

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

        // What this machine has, in detail, for the tools of another: taken only when asked.
        let (s, key) = (shared.clone(), picture_key(domain.id(), session_id));
        let picture_reply = key.clone();
        let picture = session
            .declare_queryable(&key, move |query| {
                if let Some(pending) = query.keep() {
                    let taken = crom::picture::Picture::take(&s.domain, &s.host).map(|p| p.encode());
                    if let Ok(text) = taken {
                        let _ = pending.reply(&picture_reply, text.as_bytes(), None);
                    }
                }
            })
            .map_err(|e| e.to_string())?;

        // Its trace, for the tools of another machine: read during the time asked, by a
        // thread of its own (never on Zenoh's), one at a time.
        let (trace_tx, trace_rx) = mpsc::channel::<(Duration, PendingQuery)>();
        let trace_reply = trace_key(domain.id(), session_id);
        let trace = session
            .declare_queryable(&trace_reply.clone(), move |query| {
                let follow = String::from_utf8_lossy(query.payload).parse::<u64>().map(Duration::from_nanos);
                if let (Ok(follow), Some(pending)) = (follow, query.keep()) {
                    let _ = trace_tx.send((follow.min(remote::TRACE_LIMIT), pending));
                }
            })
            .map_err(|e| e.to_string())?;

        // Requests for its components: done by a thread of their own, never on Zenoh's.
        let (tx, rx) = mpsc::channel::<(String, PendingQuery)>();
        let rewire = session
            .declare_queryable(&format!("{REWIRE_PREFIX}/{}/{session_id}/**", domain.id()), move |query| {
                let text = String::from_utf8_lossy(query.payload).into_owned();
                if let Some(pending) = query.keep() {
                    let _ = tx.send((text, pending));
                }
            })
            .map_err(|e| e.to_string())?;
        let mut threads = Vec::new();
        let (s, st) = (shared.clone(), stop.clone());
        threads.push(std::thread::spawn(move || {
            while !st.load(Ordering::SeqCst) {
                let Ok((text, pending)) = rx.recv_timeout(Duration::from_millis(100)) else { continue };
                let request = Request::parse(&text);
                let node = match &request {
                    Some(Request::Remap { node, .. } | Request::Reset { node, .. }) => node.clone(),
                    _ => continue,
                };
                let answer = match request.as_ref().map(|r| s.here(r)) {
                    Some(Ok(done)) => format!("ok\n{done}"),
                    Some(Err(why)) => format!("err\n{why}"),
                    None => continue,
                };
                let _ = pending.reply(&rewire_key(s.domain.id(), &s.session_id, &node), answer.as_bytes(), None);
            }
        }));

        let (s, st) = (shared.clone(), stop.clone());
        threads.push(std::thread::spawn(move || {
            while !st.load(Ordering::SeqCst) {
                let Ok((follow, pending)) = trace_rx.recv_timeout(Duration::from_millis(100)) else { continue };
                let text = match crom::traces::collect(&s.domain, follow) {
                    Ok((recs, lost)) => crom::traces::to_text(&recs, lost),
                    Err(why) => format!("lost\t0\n# {why}\n"),
                };
                let _ = pending.reply(&trace_reply, text.as_bytes(), None);
            }
        }));

        // What the programs of this machine ask.
        let (s, st) = (shared, stop.clone());
        threads.push(std::thread::spawn(move || {
            // Asleep until a request rings; awake every 100 ms only to see whether to stop.
            while !st.load(Ordering::SeqCst) {
                if let Some((seq, text)) = mailbox.wait(Duration::from_millis(100)) {
                    match s.handle(&text) {
                        Ok(done) => mailbox.answer(seq, true, &done),
                        Err(why) => mailbox.answer(seq, false, &why),
                    }
                }
            }
        }));
        Ok(Rewire { stop, threads, _ports: ports, _picture: picture, _trace: trace, _rewire: rewire })
    }
}

impl Drop for Rewire {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

// A tag that makes the name of a file of an answer not clash with another of now.
fn rand_tag() -> u32 {
    let t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default();
    t.subsec_nanos()
}

#[cfg(test)]
mod tests {
    use super::*;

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

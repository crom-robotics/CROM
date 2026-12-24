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

//! The ports of a component in its control page, where somebody outside can ask to point
//! them elsewhere while it runs (`crom remap`). Each port looks at the page when it is
//! used, between cycles in a component that runs them.

use crate::Domain;
use crom_core::endpoint::EndpointRecord;
use crom_shm::control::{Asked, Control, PortKind};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock, Weak};

// The pages of this process, one per component: by directory and component.
type Pages = HashMap<(PathBuf, String), Weak<Control>>;

fn pages() -> std::sync::MutexGuard<'static, Pages> {
    static PAGES: OnceLock<Mutex<Pages>> = OnceLock::new();
    PAGES.get_or_init(Mutex::default).lock().unwrap_or_else(|e| e.into_inner())
}

// Whether a topic is one a component declares (not a part of a service or an action, nor
// what ROS 2 gives every node).
fn remappable(record: &EndpointRecord) -> bool {
    crom_core::names::kind_of(&record.topic).declared()
}

// While a cycle begins its ports: the request number each page had when the first of its
// ports looked, so that every port of the cycle sees the same request (a rule for two of
// them never lands one cycle apart). Fixed room: nothing is allocated.
const FROZEN_PAGES: usize = 8;

std::thread_local! {
    static FROZEN: std::cell::Cell<Option<[(usize, u64); FROZEN_PAGES]>> = const { std::cell::Cell::new(None) };
}

/// Held while a cycle begins its ports; see `FROZEN`.
pub(crate) struct Frozen(());

impl Frozen {
    pub(crate) fn begin() -> Frozen {
        FROZEN.with(|f| f.set(Some([(0, 0); FROZEN_PAGES])));
        Frozen(())
    }
}

impl Drop for Frozen {
    fn drop(&mut self) {
        FROZEN.with(|f| f.set(None));
    }
}

// The request number of `page` for this port: the live one, or the one the cycle took.
fn seq_of(page: &Arc<Control>) -> u64 {
    let key = Arc::as_ptr(page) as usize;
    FROZEN.with(|f| {
        let Some(mut pages) = f.get() else { return page.seq() };
        if let Some(&(_, seq)) = pages.iter().find(|(k, _)| *k == key) {
            return seq;
        }
        let seq = page.seq();
        // More pages than room: those are read live, as outside a cycle.
        if let Some(free) = pages.iter_mut().find(|(k, _)| *k == 0) {
            *free = (key, seq);
            f.set(Some(pages));
        }
        seq
    })
}

/// A request a port took and is still carrying out.
#[derive(Debug)]
pub(crate) struct Taken {
    pub(crate) seq: u64,
    pub(crate) rule: usize,
    pub(crate) target: String,
    pub(crate) wait: Option<std::time::Duration>,
}

/// A port in the control page of its component.
#[derive(Debug)]
pub(crate) struct ControlPort {
    page: Arc<Control>,
    index: usize,
    seen: u64,
}

/// The control page of component `node` in `dir`, shared by its ports; made if it is not
/// there. `None` if it cannot be made: the component works the same, and cannot be
/// rewired from outside.
pub(crate) fn page(dir: &Path, node: &str) -> Option<Arc<Control>> {
    let mut pages = pages();
    pages.retain(|_, page| page.strong_count() > 0);
    let key = (dir.to_path_buf(), node.to_string());
    if let Some(page) = pages.get(&key).and_then(Weak::upgrade) {
        return Some(page);
    }
    let page = Arc::new(Control::create(dir, node).ok()?);
    pages.insert(key, Arc::downgrade(&page));
    Some(page)
}

impl ControlPort {
    /// The port of `record` in the page of its component; `None` for what is not declared by
    /// it, or when the page cannot be made or is full (it then cannot be remapped from
    /// outside, and works the same: said once).
    pub(crate) fn attach(domain: &Domain, record: &EndpointRecord, kind: PortKind) -> Option<ControlPort> {
        if !remappable(record) {
            return None;
        }
        let node = crom_core::names::node_fqn(&record.namespace, &record.node).ok()?;
        let page = page(&domain.control_dir(), &node)?;
        let Some(index) = page.add_port(kind, &record.topic, &record.ros_type) else {
            if page.first_refusal() {
                let text = crate::report::line(format_args!(
                    "{} and what is declared after it cannot be pointed elsewhere while it runs, nor is listed by \
                     crom remap: a component has room for {} ports there",
                    record.topic,
                    crom_shm::control::MAX_CONTROL_PORTS
                ));
                let teller = crate::report::Teller::of(domain);
                teller.tell(crate::blackbox::Kind::Log, crate::Level::Warn, &node, crate::io::now_ns(), text.as_str());
            }
            return None;
        };
        // What was asked before it existed is not for it.
        let seen = page.seq();
        Some(ControlPort { page, index, seen })
    }

    /// It points at `topic` now.
    pub(crate) fn moved(&self, topic: &str) {
        self.page.set_current(self.index, topic);
    }

    /// Whether a request came that it has not looked at yet. One load, no allocation.
    pub(crate) fn news(&self) -> bool {
        seq_of(&self.page) != self.seen
    }

    /// A rule for it, if a new request has one. One load when there is nothing new.
    pub(crate) fn asked(&mut self) -> Option<Taken> {
        let expected = seq_of(&self.page);
        if expected == self.seen {
            return None;
        }
        match self.page.asked(self.index) {
            Asked::Later => None,
            // A newer request came while the cycle began: the next cycle takes it, for all.
            Asked::Nothing(seq) | Asked::Remap { seq, .. } if seq != expected => None,
            Asked::Nothing(seq) => {
                self.seen = seq;
                None
            }
            Asked::Remap { seq, rule, target, wait } => {
                self.seen = seq;
                Some(Taken { seq, rule, target, wait })
            }
        }
    }

    /// Answers what it was asked; `false` if whoever asked gave up meanwhile (what was
    /// done must be undone).
    pub(crate) fn answer(&self, taken: &Taken, code: u64, message: &str) -> bool {
        if code == crom_shm::control::REMAP_OK {
            MOVED.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        }
        self.page.answer(taken.seq, taken.rule, code, message)
    }
}

impl Drop for ControlPort {
    fn drop(&mut self) {
        self.page.remove_port(self.index);
    }
}

// How many ports of this process moved to another topic: what watches topics by name looks
// again when it changes (D-161). One load to know nothing moved.
static MOVED: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

pub(crate) fn moved() -> u64 {
    MOVED.load(std::sync::atomic::Ordering::SeqCst)
}

/// A port moved to another topic without being asked from outside (`remap` in the program):
/// what watches topics looks again too (D-162).
pub(crate) fn note_moved() {
    MOVED.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
}

/// The answer code for the outcome of a remap.
pub(crate) fn code_of(result: &Result<(), crate::Error>) -> (u64, String) {
    use crom_shm::control::{REMAP_FAILED, REMAP_NAME, REMAP_OK, REMAP_TYPE};
    match result {
        Ok(()) => (REMAP_OK, String::new()),
        Err(e @ crate::Error::TypeMismatch { .. }) => (REMAP_TYPE, e.to_string()),
        Err(e @ crate::Error::Name(_)) => (REMAP_NAME, e.to_string()),
        Err(e) => (REMAP_FAILED, e.to_string()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crom_shm::control::{ask, ControlRule, REMAP_OK};
    use std::time::Duration;

    fn port(page: &Arc<Control>, name: &str) -> ControlPort {
        let index = page.add_port(PortKind::Input, name, "t/msg/T").unwrap();
        ControlPort { page: page.clone(), index, seen: page.seq() }
    }

    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn a_request_that_comes_while_a_cycle_begins_its_ports_waits_for_the_next_cycle_for_all() {
        let dir = std::env::temp_dir().join(format!("crom-frozen-{}", std::process::id()));
        let page = Arc::new(Control::create(&dir, "/pair").unwrap());
        let (mut one, mut two) = (port(&page, "/a1"), port(&page, "/a2"));
        let path = page.path().to_path_buf();
        let rules = vec![
            ControlRule { port: one.index, target: "/b1".into(), wait: None },
            ControlRule { port: two.index, target: "/b2".into(), wait: None },
        ];

        // A cycle begins: the first port looks and finds nothing...
        let frozen = Frozen::begin();
        assert!(!one.news());
        assert!(one.asked().is_none());
        // ...the request comes now...
        let before = page.seq();
        let asker = std::thread::spawn(move || ask(&path, &rules, Duration::from_secs(5)).unwrap());
        while page.seq() == before || page.seq() % 2 == 1 {
            std::thread::yield_now();
        }
        // ...and the second port does not take it in this cycle either.
        assert!(!two.news());
        assert!(two.asked().is_none());
        drop(frozen);

        // The next cycle: both take it.
        let frozen = Frozen::begin();
        let (a, b) = (one.asked().unwrap(), two.asked().unwrap());
        assert_eq!((a.target.as_str(), b.target.as_str()), ("/b1", "/b2"));
        assert_eq!(a.seq, b.seq);
        assert!(one.answer(&a, REMAP_OK, "") && two.answer(&b, REMAP_OK, ""));
        drop(frozen);
        let answers = asker.join().unwrap();
        assert!(answers.iter().all(|a| matches!(a, Some((REMAP_OK, _)))));

        // Outside a cycle, the live number: a port sees a request at once.
        assert!(!one.news());
        drop((one, two));
        drop(page);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    #[cfg_attr(miri, ignore = "maps shared memory, which Miri does not emulate")]
    fn more_pages_than_room_in_one_cycle_are_read_live() {
        let dir = std::env::temp_dir().join(format!("crom-frozen-many-{}", std::process::id()));
        let pages: Vec<Arc<Control>> =
            (0..FROZEN_PAGES + 3).map(|i| Arc::new(Control::create(&dir, &format!("/n{i}")).unwrap())).collect();
        let _frozen = Frozen::begin();
        for p in &pages {
            assert_eq!(seq_of(p), p.seq());
        }
        let _ = std::fs::remove_dir_all(&dir);
    }
}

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

use crom_core::endpoint::{is_internal, EndpointRecord};
use crom_shm::control::{Asked, Control};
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
    !is_internal(&record.topic)
        && !record.topic.contains("/_action/")
        && !matches!(record.topic.as_str(), "/rosout" | "/parameter_events")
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
    /// The port of `record` in the page of its component in `dir`; `None` for what is not
    /// declared by it, or when the page cannot be made or is full (it then cannot be
    /// remapped from outside, and works the same).
    pub(crate) fn attach(dir: &Path, record: &EndpointRecord, output: bool) -> Option<ControlPort> {
        if !remappable(record) {
            return None;
        }
        let node = crom_core::names::node_fqn(&record.namespace, &record.node).ok()?;
        let page = page(dir, &node)?;
        let index = page.add_port(output, &record.topic, &record.ros_type)?;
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
        self.page.seq() != self.seen
    }

    /// A rule for it, if a new request has one. One load when there is nothing new.
    pub(crate) fn asked(&mut self) -> Option<Taken> {
        if self.page.seq() == self.seen {
            return None;
        }
        match self.page.asked(self.index) {
            Asked::Later => None,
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
        self.page.answer(taken.seq, taken.rule, code, message)
    }
}

impl Drop for ControlPort {
    fn drop(&mut self) {
        self.page.remove_port(self.index);
    }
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

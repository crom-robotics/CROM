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

//! A trigger of a sequence: what a stage raises in its step for the stages after it to run
//! in that same cycle, whatever their own rate says (D-144).

use crate::error::Error;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

#[derive(Debug)]
struct State {
    name: String,
    // Raised in the cycle of the sequence in progress.
    raised: AtomicBool,
    // The step of a stage that declared it is running: only then it can be raised.
    open: AtomicBool,
}

/// A trigger of a [`crate::Sequence`] or a [`crate::Loop`], made with their `trigger`.
///
/// A stage that declares it ([`crate::StageSetup::raises`]) raises it in its step, with
/// [`Trigger::raise`]; the stages after it that listen to it ([`crate::StageSetup::on`])
/// then run in that same cycle of the sequence, in their order, whether their own rate
/// says so or not. It lasts for that cycle. Copies are the same trigger.
///
/// Raising it costs one atomic write: no system call, nothing allocated, never waits.
#[derive(Debug, Clone)]
pub struct Trigger(Arc<State>);

impl Trigger {
    pub(crate) fn new(name: &str) -> Self {
        Trigger(Arc::new(State {
            name: name.to_string(),
            raised: AtomicBool::new(false),
            open: AtomicBool::new(false),
        }))
    }

    /// Its name, for what is said about it.
    pub fn name(&self) -> &str {
        &self.0.name
    }

    /// Raises it for the cycle in progress. Only in the step of a stage that declared it
    /// with `raises`: anywhere else it is an error and nothing is raised.
    pub fn raise(&self) -> Result<(), Error> {
        if !self.0.open.load(Ordering::Acquire) {
            return Err(Error::Cycle {
                name: self.0.name.clone(),
                reason: "a trigger is raised only in the step of a stage that declared it (raises)".into(),
            });
        }
        self.0.raised.store(true, Ordering::Release);
        Ok(())
    }

    /// Whether it was raised in the cycle in progress.
    pub fn raised(&self) -> bool {
        self.0.raised.load(Ordering::Acquire)
    }

    /// Whether `other` is this same trigger.
    pub fn same(&self, other: &Trigger) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }

    // A new cycle of its sequence begins: nothing is raised yet.
    pub(crate) fn lower(&self) {
        self.0.raised.store(false, Ordering::Release);
    }

    // The step of a stage that declared it begins (`true`) or ends.
    pub(crate) fn open(&self, open: bool) {
        self.0.open.store(open, Ordering::Release);
    }
}

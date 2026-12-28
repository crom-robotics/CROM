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

//! Event loops of a run (D-178): a thread CROM makes for code that waits for events from
//! outside CROM (the executor of a ROS 2 client library), with no schedule and no life
//! cycle. A run starts it with its activities, and when the run ends it asks it to stop
//! and waits for it; it ending ends the run, as an activity does. `crom ps` shows it as
//! `serving`, with its role.

use crate::component::Component;
use crate::error::Error;
use crom_idl::Source;
use crom_shm::{CycleStatus, StatusWriter, CYCLE_SERVING, CYCLE_STOPPED};
use std::collections::BTreeSet;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Duration;

/// How often a run asks again an event loop to stop while it has not ended: its code may
/// have been asked before it began to wait (an executor cancelled before it spins).
const ASK_AGAIN: Duration = Duration::from_millis(20);

type Serve = Box<dyn FnOnce() -> Result<(), Error> + Send>;
type StopCode = Arc<dyn Fn() + Send + Sync>;

/// A thread of a run for events from outside CROM (D-178): made with
/// [`Component::event_loop`], kept by its component until a run of it takes it.
pub struct EventLoop {
    // Its line in `crom ps`: `/component:name`.
    label: String,
    role: String,
    serve: Serve,
    stop: StopCode,
    status_dir: PathBuf,
    // Its name, given back to the component when it goes.
    held: NameHeld,
}

// The name of an event loop in its component, given back when it goes.
struct NameHeld(Arc<Mutex<BTreeSet<String>>>, String);

impl Drop for NameHeld {
    fn drop(&mut self) {
        self.0.lock().unwrap_or_else(PoisonError::into_inner).remove(&self.1);
    }
}

impl std::fmt::Debug for EventLoop {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("EventLoop").field("label", &self.label).field("role", &self.role).finish()
    }
}

/// An event loop a component keeps until a run takes it: emptied when it is taken, or when
/// whoever made it (the C interface) destroys it first.
#[doc(hidden)]
pub type KeptEventLoop = Arc<Mutex<Option<EventLoop>>>;

impl<S: Source> Component<S> {
    /// An event loop of this component (D-178), named with letters, digits and `_` (its line
    /// in `crom ps` is `/component:name`, with `role`): the next run of the component runs
    /// `serve` in a thread of its own, which waits for events from outside CROM until it is
    /// asked to stop. When the run ends, `stop` is called, and called again every 20 ms until
    /// `serve` returns: it must make `serve` return and may be called more than once. If
    /// `serve` returns first, the run ends, with its error if it gave one. It follows no
    /// life cycle: deactivating the component does not stop it.
    pub fn event_loop(
        &self,
        name: &str,
        role: &str,
        serve: impl FnOnce() -> Result<(), Error> + Send + 'static,
        stop: impl Fn() + Send + Sync + 'static,
    ) -> Result<KeptEventLoop, Error> {
        let fqn = crom_core::names::node_fqn(self.namespace(), self.name())?;
        if name.is_empty() || !name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_') {
            return Err(Error::Argument(format!("{name:?} is not a name for an event loop: letters, digits and '_'")));
        }
        if role.len() > crom_shm::MAX_ROLE {
            return Err(Error::Argument(format!(
                "the role of event loop {name} is longer than {} bytes",
                crom_shm::MAX_ROLE
            )));
        }
        // One name for each activity or event loop of a component.
        let names = self.cycles().clone();
        if !names.lock().unwrap_or_else(PoisonError::into_inner).insert(name.to_string()) {
            return Err(Error::Argument(format!("{fqn} already has an activity or event loop called '{name}'")));
        }
        let made = EventLoop {
            label: crom_core::names::Activity::name(&fqn, Some(name)),
            role: role.to_string(),
            serve: Box::new(serve),
            stop: Arc::new(stop),
            status_dir: self.domain().status_dir(),
            held: NameHeld(names, name.to_string()),
        };
        Ok(self.keep_event_loop(made))
    }
}

// The page of an event loop: serving, or stopped.
fn page(state: u64) -> CycleStatus {
    CycleStatus { updated_mono_ns: crom_shm::monotonic_now_ns(), state, ..CycleStatus::default() }
}

/// An event loop running in a thread of a run.
pub(crate) struct Started<'scope> {
    label: String,
    stop: StopCode,
    // Closed when its thread ends.
    ended: std::sync::mpsc::Receiver<()>,
    handle: std::thread::ScopedJoinHandle<'scope, Result<(), Error>>,
}

/// Starts `loops` in threads of `threads`; each one that ends sets `together`, ending the
/// run. A thread that cannot be made is an error, with those made already started.
pub(crate) fn start<'scope>(
    threads: &'scope std::thread::Scope<'scope, '_>,
    loops: Vec<EventLoop>,
    together: &Arc<AtomicBool>,
) -> (Vec<Started<'scope>>, Option<Error>) {
    let mut started = Vec::with_capacity(loops.len());
    for each in loops {
        let label = each.label.clone();
        let stop = each.stop.clone();
        let together = together.clone();
        let (ending, ended) = std::sync::mpsc::channel::<()>();
        let thread_name = label.rsplit(':').next().unwrap_or("events").to_string();
        let body = move || {
            // However it ends, the run ends with it.
            struct Ends(Arc<AtomicBool>);
            impl Drop for Ends {
                fn drop(&mut self) {
                    self.0.store(true, Ordering::SeqCst);
                }
            }
            let _ends = Ends(together);
            let _ending = ending;
            let EventLoop { label, role, serve, status_dir, held, .. } = each;
            let status = StatusWriter::create_with(&status_dir, &label, Some(&page(CYCLE_SERVING)));
            if let Ok(status) = &status {
                status.set_role(&role);
            }
            let served = std::panic::catch_unwind(std::panic::AssertUnwindSafe(serve))
                .unwrap_or_else(|panic| Err(Error::Argument(crate::group::panic_text(panic.as_ref()))));
            if let Ok(status) = &status {
                status.write(&page(CYCLE_STOPPED));
            }
            // The name is given back once it ended.
            drop(held);
            served.map_err(|e| Error::Cycle { name: label, reason: format!("its event loop failed: {e}") })
        };
        match crom_shm::Worker::scoped(threads, &thread_name, body) {
            Ok(handle) => started.push(Started { label, stop, ended, handle }),
            Err(e) => {
                return (
                    started,
                    Some(Error::Io(std::io::Error::new(e.kind(), format!("cannot make the thread of {label}: {e}")))),
                )
            }
        }
    }
    (started, None)
}

/// Asks each event loop to stop, again every 20 ms until it ended, and waits for it: the
/// first error of them, if any. A panic of its code was already turned into an error.
pub(crate) fn stop(started: Vec<Started<'_>>) -> Option<Error> {
    let mut first = None;
    for Started { label, stop, ended, handle } in started {
        loop {
            (stop)();
            match ended.recv_timeout(ASK_AGAIN) {
                Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {}
                _ => break,
            }
        }
        match handle.join() {
            Ok(Ok(())) => {}
            Ok(Err(e)) => {
                first.get_or_insert(e);
            }
            Err(_) => {
                first.get_or_insert(Error::Cycle { name: label, reason: "its event loop panicked".into() });
            }
        }
    }
    first
}

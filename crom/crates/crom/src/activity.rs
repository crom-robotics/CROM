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

//! Activities (D-87): the ways a component runs, each with its own schedule, its ports
//! and a thread CROM makes, runs and stops. One component, one life cycle: transitions
//! and changes of parameters are made with no step of any activity in progress, and an
//! activity that would start a step meanwhile holds that cycle instead of waiting.

use crate::component::Component;
use crate::error::Error;
use crate::run::{Begin, Ctx, Cycle, Ports, RunReport, Schedule, State, Transition};
use crom_idl::Source;
use std::cell::Cell;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;

thread_local! {
    // The activity this thread runs, 0 for none.
    static CURRENT: Cell<u64> = const { Cell::new(0) };
}

/// Who a port belongs to: an activity, by its number, and whether it runs now. What
/// [`crate::Port::adopt`] is given; only CROM makes one.
#[derive(Debug)]
pub struct Owner {
    id: u64,
    name: String,
    running: AtomicBool,
}

impl Owner {
    fn new(name: &str) -> Arc<Self> {
        static NEXT: AtomicU64 = AtomicU64::new(1);
        Arc::new(Owner {
            id: NEXT.fetch_add(1, Ordering::Relaxed),
            name: name.to_string(),
            running: AtomicBool::new(false),
        })
    }

    /// The name of the activity.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Whether this thread may write a port of this activity: its own thread, or anybody
    /// while it does not run (setting things up before, reading what is left after).
    pub fn check(&self, port: &str) -> Result<(), Error> {
        let here = CURRENT.with(Cell::get);
        if here == self.id || (here == 0 && !self.running.load(Ordering::Acquire)) {
            return Ok(());
        }
        Err(Error::Activity {
            port: port.to_string(),
            what: format!("it belongs to activity '{}' and is written only from its step while it runs", self.name),
        })
    }
}

// Marks this thread as the one of an activity while it lives.
struct Running(Arc<Owner>);

impl Running {
    fn enter(owner: &Arc<Owner>) -> Self {
        CURRENT.with(|c| c.set(owner.id));
        owner.running.store(true, Ordering::Release);
        Running(owner.clone())
    }
}

impl Drop for Running {
    fn drop(&mut self) {
        self.0.running.store(false, Ordering::Release);
        CURRENT.with(|c| c.set(0));
    }
}

type Steps<'a> = Box<dyn FnMut(&mut Cycle) -> Result<RunReport, Error> + Send + 'a>;

/// One way a component runs: a schedule of its own (rate, deadline, real time, processor),
/// its ports, and a step. Made with [`Component::activity`], given a step with
/// [`Activity::step`], and run with the others of its component by [`run`].
pub struct Activity<'a> {
    owner: Arc<Owner>,
    cycle: Cycle,
    steps: Option<Steps<'a>>,
}

impl std::fmt::Debug for Activity<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Activity").field("name", &self.owner.name).field("step", &self.steps.is_some()).finish()
    }
}

impl<'a> Activity<'a> {
    /// Its name, as `crom ps` shows it after the component (`/component:name`).
    pub fn name(&self) -> &str {
        &self.owner.name
    }

    /// The step of this activity and the ports it works with. The ports become the
    /// activity's: while it runs, its outputs are written from its step only
    /// ([`Error::Activity`] otherwise), and the inputs show, during each step, what their
    /// topics held when its cycle began.
    pub fn step<P, F>(&mut self, mut ports: P, mut step: F) -> Result<&mut Self, Error>
    where
        P: Ports + Send + 'a,
        F: FnMut(&Ctx<'_>, &mut P) -> Result<(), Error> + Send + 'a,
    {
        if self.steps.is_some() {
            return Err(Error::Cycle { name: self.cycle.label().to_string(), reason: "it already has a step".into() });
        }
        let mut failure = None;
        ports.each(&mut |port| {
            if let Err(e) = port.adopt(&self.owner) {
                failure.get_or_insert(e);
            }
        });
        if let Some(e) = failure {
            return Err(e);
        }
        self.steps = Some(Box::new(move |cycle: &mut Cycle| cycle.run_steps(&mut ports, &mut step)));
        Ok(self)
    }
}

impl<S: Source> Component<S> {
    /// An activity of this component, named with letters, digits and `_`: its line in
    /// `crom ps` is `/component:name`. It follows the life cycle of the component, which
    /// [`run`] drives: its step runs while the component is active.
    pub fn activity<'a>(&self, name: &str, schedule: Schedule) -> Result<Activity<'a>, Error> {
        let cycle = Cycle::for_component_as(self, name, schedule.managed(false).handle_signals(false))?;
        Ok(Activity { owner: Owner::new(name), cycle, steps: None })
    }
}

/// How often the thread that drives the life cycle looks at what is asked from outside.
const DRIVE_PERIOD: Duration = Duration::from_millis(10);

/// Runs the activities of `component`, each in a thread of its own, until one of them
/// ends: the others end with it ([`crate::Stop::Together`]), in order. The life cycle and
/// the parameters are looked after by the thread that calls it, which is not a real-time
/// one: the component starts active, and SIGINT or SIGTERM end the run. Returns the
/// report of each activity, in the order given, or the first error of one.
pub fn run<S: Source>(component: &Component<S>, activities: Vec<Activity<'_>>) -> Result<Vec<RunReport>, Error> {
    run_managed(component, State::Active, |_| Ok(()), activities)
}

/// Like [`run`], for a component with code of its own for its transitions: it starts in
/// `start`, and `on_transition` is called for each one, with no step of any activity in
/// progress; an error refuses it.
pub fn run_managed<S: Source>(
    component: &Component<S>,
    start: State,
    mut on_transition: impl FnMut(Transition) -> Result<(), Error>,
    activities: Vec<Activity<'_>>,
) -> Result<Vec<RunReport>, Error> {
    if activities.is_empty() {
        return Err(Error::Argument("a run needs at least one activity".into()));
    }
    if let Some(idle) = activities.iter().find(|a| a.steps.is_none()) {
        return Err(Error::Cycle { name: idle.cycle.label().to_string(), reason: "it has no step".into() });
    }
    let schedule = Schedule::every(DRIVE_PERIOD).expect("a valid period").managed(true).start_in(start);
    let mut driver = Cycle::for_component(component, schedule)?;
    let together = Arc::new(AtomicBool::new(false));
    driver.end_with(&together);
    std::thread::scope(|threads| {
        let handles: Vec<_> = activities
            .into_iter()
            .map(|activity| {
                let Activity { owner, mut cycle, steps } = activity;
                let mut steps = steps.expect("checked above");
                cycle.end_with(&together);
                let together = together.clone();
                threads.spawn(move || {
                    let result = {
                        let _running = Running::enter(&owner);
                        steps(&mut cycle)
                    };
                    together.store(true, Ordering::SeqCst);
                    result
                })
            })
            .collect();
        // This thread drives the life cycle: nothing else, so a transition never waits
        // for a step of its own.
        let driven = loop {
            match driver.begin(&mut ()) {
                Ok(Begin::Step(_)) => driver.end(&mut ()),
                Ok(Begin::Transition(transition)) => {
                    let accepted = on_transition(transition).is_ok();
                    driver.transition_done(accepted);
                }
                Ok(Begin::Held(_) | Begin::Rest) => {}
                Ok(Begin::Stop(_)) => break Ok(()),
                Err(e) => break Err(e),
            }
        };
        together.store(true, Ordering::SeqCst);
        let mut reports = Vec::with_capacity(handles.len());
        let mut first = driven.err();
        for handle in handles {
            match handle.join() {
                Ok(Ok(report)) => reports.push(report),
                Ok(Err(e)) => {
                    first.get_or_insert(e);
                }
                Err(panic) => std::panic::resume_unwind(panic),
            }
        }
        match first {
            Some(e) => Err(e),
            None => Ok(reports),
        }
    })
}

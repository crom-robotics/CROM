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
use crate::run::{
    stage_maker, Begin, Ctx, Cycle, Event, MakeSendStage, Ports, RunReport, Schedule, Sequence, SequenceReport, Stage,
    StageSetup, State, Transition,
};
use crom_idl::Source;
use std::cell::Cell;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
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
    // The thread that runs it, as a lock it takes says (`PiLock::holder`): 0 while none.
    thread: AtomicU32,
    // Where the description of the program says it (D-98: what it shares).
    described: Described,
}

/// Where an activity is in the description of the program (`--crom-describe`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Described {
    /// The cycle of an activity, by its number there.
    Cycle(Option<usize>),
    /// A loop: every stage of it.
    Loop(String),
}

impl Owner {
    fn new(name: &str, described: Described) -> Arc<Self> {
        static NEXT: AtomicU64 = AtomicU64::new(1);
        Arc::new(Owner {
            id: NEXT.fetch_add(1, Ordering::Relaxed),
            name: name.to_string(),
            running: AtomicBool::new(false),
            thread: AtomicU32::new(0),
            described,
        })
    }

    /// The thread that runs it now, as a lock it holds says; 0 while none does.
    pub(crate) fn thread(&self) -> u32 {
        self.thread.load(Ordering::Acquire)
    }

    // Where the description of the program says it.
    pub(crate) fn described(&self) -> &Described {
        &self.described
    }

    /// The name of the activity.
    pub fn name(&self) -> &str {
        &self.name
    }

    // Its number: what the thread that runs it says it runs.
    pub(crate) fn id(&self) -> u64 {
        self.id
    }

    // Whether it runs now.
    pub(crate) fn runs(&self) -> bool {
        self.running.load(Ordering::Acquire)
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

/// The activity this thread runs, 0 for none.
pub(crate) fn current() -> u64 {
    CURRENT.with(Cell::get)
}

// Marks this thread as the one of an activity while it lives.
struct Running(Arc<Owner>);

impl Running {
    fn enter(owner: &Arc<Owner>) -> Self {
        CURRENT.with(|c| c.set(owner.id));
        owner.thread.store(crom_shm::PiLock::this_thread(), Ordering::Release);
        owner.running.store(true, Ordering::Release);
        Running(owner.clone())
    }
}

impl Drop for Running {
    fn drop(&mut self) {
        self.0.running.store(false, Ordering::Release);
        self.0.thread.store(0, Ordering::Release);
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

    /// Who it is, for what it shares with other activities ([`crate::Guarded`]).
    pub fn owner(&self) -> &Arc<Owner> {
        &self.owner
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
        crate::describe::owns(self.cycle.described(), &mut ports);
        self.steps = Some(Box::new(move |cycle: &mut Cycle| cycle.run_steps(&mut ports, &mut step)));
        Ok(self)
    }
}

impl Activity<'_> {
    /// An activity made of `cycle`, which the caller made for its component with a name
    /// (the bindings to other languages, which hold their components behind a lock).
    #[doc(hidden)]
    pub fn from_cycle(name: &str, cycle: Cycle) -> Self {
        Activity { owner: Owner::new(name, Described::Cycle(cycle.described())), cycle, steps: None }
    }
}

impl<S: Source> Component<S> {
    /// An activity of this component, named with letters, digits and `_`: its line in
    /// `crom ps` is `/component:name`. It follows the life cycle of the component, which
    /// [`run`] drives: its step runs while the component is active.
    pub fn activity<'a>(&self, name: &str, schedule: Schedule) -> Result<Activity<'a>, Error> {
        let cycle = Cycle::for_component_as(self, name, schedule.managed(false).handle_signals(false))?;
        Ok(Activity { owner: Owner::new(name, Described::Cycle(cycle.described())), cycle, steps: None })
    }
}

/// Several components that run one after the other, in a fixed order, in every cycle, in
/// a thread CROM makes: a [`Sequence`] that [`run_all`] runs next to the activities, with
/// the same life cycle, barrier and end. What a loop is given becomes its own, as for an
/// activity.
pub struct Loop<'a> {
    owner: Arc<Owner>,
    schedule: Schedule,
    stages: Vec<(String, StageSetup, MakeSendStage<'a>)>,
    triggers: Vec<crate::Trigger>,
}

impl std::fmt::Debug for Loop<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Loop").field("name", &self.owner.name).field("stages", &self.stages.len()).finish()
    }
}

impl<'a> Loop<'a> {
    /// A loop called `name` (what errors say) with the rate, deadline and real time of
    /// `schedule`.
    pub fn new(name: &str, schedule: Schedule) -> Self {
        Loop {
            owner: Owner::new(name, Described::Loop(name.to_string())),
            schedule,
            stages: Vec::new(),
            triggers: Vec::new(),
        }
    }

    /// A trigger of this loop, as [`Sequence::trigger`]: a stage raises it in its step and
    /// the stages after it that listen to it run in that same cycle.
    pub fn trigger(&mut self, name: &str) -> crate::Trigger {
        let trigger = crate::Trigger::new(name);
        self.triggers.push(trigger.clone());
        trigger
    }

    /// A trigger of this loop raised by the core when new data comes on `topics`, as
    /// [`Sequence::trigger_on`]: the loop wakes up for the stages that listen to it (D-156).
    pub fn trigger_on(&mut self, name: &str, topics: &[&str]) -> Result<crate::DataTrigger, crate::Error> {
        let trigger = crate::trigger::on_topics(name, topics)?;
        self.triggers.push(trigger.clone());
        Ok(crate::DataTrigger::new(trigger))
    }

    /// Who it is, for what it shares with other activities ([`crate::Guarded`]).
    pub fn owner(&self) -> &Arc<Owner> {
        &self.owner
    }

    /// Its name.
    pub fn name(&self) -> &str {
        &self.owner.name
    }

    /// Its schedule.
    pub fn schedule(&self) -> Schedule {
        self.schedule
    }

    /// Runs it in this thread until it is told to stop, as [`Sequence::run`] does, with
    /// what it was given as its own.
    pub fn run_alone(self) -> Result<SequenceReport, Error> {
        let Loop { owner, schedule, stages, triggers } = self;
        let _running = Running::enter(&owner);
        // Alone, a loop is a sequence: it belongs to no run.
        Sequence::from_loop(stages, triggers).run_until(schedule, None, None)
    }

    /// Adds a component at the end of the loop, as [`Sequence::add`] does.
    pub fn add<S, P, F>(&mut self, component: &'a Component<S>, ports: P, mut step: F) -> Result<&mut StageSetup, Error>
    where
        S: Source + Send + Sync,
        P: Ports + Send + 'a,
        F: FnMut(&Ctx<'_>, &mut P) -> Result<(), Error> + Send + 'a,
    {
        self.push(component, ports, false, move |event, ports: &mut P| match event {
            Event::Step(ctx) => step(ctx, ports),
            Event::Transition(_) => Ok(()),
        })
    }

    /// Like [`Loop::add`], with code for the transitions, as [`Sequence::add_managed`].
    pub fn add_managed<S, P, F>(
        &mut self,
        component: &'a Component<S>,
        ports: P,
        on_event: F,
    ) -> Result<&mut StageSetup, Error>
    where
        S: Source + Send + Sync,
        P: Ports + Send + 'a,
        F: FnMut(Event<'_, '_>, &mut P) -> Result<(), Error> + Send + 'a,
    {
        self.push(component, ports, true, on_event)
    }

    /// Adds a stage made of `cycle`, which the caller made (the bindings to other
    /// languages), as [`Sequence::add_cycle`].
    #[doc(hidden)]
    pub fn add_cycle<P, F>(&mut self, name: &str, cycle: Cycle, mut ports: P, on_event: F) -> Result<(), Error>
    where
        P: Ports + Send + 'a,
        F: FnMut(Event<'_, '_>, &mut P) -> Result<(), Error> + Send + 'a,
    {
        self.adopt(&mut ports)?;
        let stage = crate::run::StageOf::new(cycle, ports, on_event);
        let make: MakeSendStage<'a> =
            Box::new(move |_: Schedule, _: &mut StageSetup| Ok(Box::new(stage) as Box<dyn Stage + Send + 'a>));
        self.stages.push((name.to_string(), StageSetup::default(), make));
        Ok(())
    }

    fn adopt<P: Ports>(&self, ports: &mut P) -> Result<(), Error> {
        let mut failure = None;
        ports.each(&mut |port| {
            if let Err(e) = port.adopt(&self.owner) {
                failure.get_or_insert(e);
            }
        });
        failure.map_or(Ok(()), Err)
    }

    fn push<S, P, F>(
        &mut self,
        component: &'a Component<S>,
        mut ports: P,
        managed: bool,
        on_event: F,
    ) -> Result<&mut StageSetup, Error>
    where
        S: Source + Send + Sync,
        P: Ports + Send + 'a,
        F: FnMut(Event<'_, '_>, &mut P) -> Result<(), Error> + Send + 'a,
    {
        self.adopt(&mut ports)?;
        let name = crom_core::names::node_fqn(component.namespace(), component.name())?;
        let make = stage_maker(component, name.clone(), ports, managed, on_event);
        let make: MakeSendStage<'a> =
            Box::new(move |schedule, setup| Ok(make(schedule, setup)? as Box<dyn Stage + Send + 'a>));
        self.stages.push((name, StageSetup::default(), make));
        let last = self.stages.len() - 1;
        Ok(&mut self.stages[last].1)
    }
}

/// What a run of activities and loops did: one report per activity and one per loop, in
/// the order they were given.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Reports {
    /// Each activity.
    pub activities: Vec<RunReport>,
    /// Each loop.
    pub loops: Vec<SequenceReport>,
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
    on_transition: impl FnMut(Transition) -> Result<(), Error>,
    activities: Vec<Activity<'_>>,
) -> Result<Vec<RunReport>, Error> {
    run_all(component, start, on_transition, activities, Vec::new()).map(|reports| reports.activities)
}

/// Like [`run_managed`], with loops too: each [`Loop`] runs in a thread of its own, its
/// stages following the life cycle of their components (which follow `component`).
pub fn run_all<S: Source>(
    component: &Component<S>,
    start: State,
    on_transition: impl FnMut(Transition) -> Result<(), Error>,
    activities: Vec<Activity<'_>>,
    loops: Vec<Loop<'_>>,
) -> Result<Reports, Error> {
    if activities.is_empty() && loops.is_empty() {
        return Err(Error::Argument("a run needs at least one activity or loop".into()));
    }
    drive(driver(component, start)?, on_transition, activities, loops)
}

/// The cycles that drive the life cycle of `component` in a run: what [`drive`] needs.
#[doc(hidden)]
pub fn driver<S: Source>(component: &Component<S>, start: State) -> Result<Cycle, Error> {
    let schedule = Schedule::every(DRIVE_PERIOD).managed(true).start_in(start);
    Cycle::for_component(component, schedule)
}

// What one thread of a run does: an activity, or a loop (each with the lifetime of what it
// was given: a loop does not let its own change).
enum Work<'a, 'l> {
    // Both move boxed: a cycle is large.
    Activity(Box<(Arc<Owner>, Cycle, Steps<'a>)>),
    Loop(Box<Loop<'l>>),
}

// What it did.
enum Done {
    Activity(RunReport),
    Loop(SequenceReport),
}

impl Work<'_, '_> {
    // Runs it in this thread until the run ends; `of` is the domain and the name of the
    // component that drives the run, under which a loop is traced as a whole.
    fn run(self, together: &Arc<AtomicBool>, of: Option<(&crom_core::domain::Domain, &str)>) -> Result<Done, Error> {
        match self {
            Work::Activity(activity) => {
                let (owner, mut cycle, mut steps) = *activity;
                cycle.end_with(together);
                let _running = Running::enter(&owner);
                steps(&mut cycle).map(Done::Activity)
            }
            Work::Loop(looped) => {
                let Loop { owner, schedule, stages, triggers } = *looped;
                let _running = Running::enter(&owner);
                // The signals are for the thread that drives the run.
                Sequence::from_loop(stages, triggers)
                    .run_until(
                        schedule.handle_signals(false),
                        Some(together),
                        Some(&crate::run::Looped { name: &owner.name, of }),
                    )
                    .map(Done::Loop)
            }
        }
    }
}

/// Runs activities and loops with `driver` looking after the life cycle in this thread:
/// what [`run_all`] does, for the bindings to other languages, which make the driver
/// themselves ([`driver`]).
#[doc(hidden)]
pub fn drive(
    mut driver: Cycle,
    mut on_transition: impl FnMut(Transition) -> Result<(), Error>,
    activities: Vec<Activity<'_>>,
    loops: Vec<Loop<'_>>,
) -> Result<Reports, Error> {
    // Each with its step: one without is an error, and the rest go on with theirs.
    let mut ready = Vec::with_capacity(activities.len());
    for Activity { owner, cycle, steps } in activities {
        let Some(steps) = steps else {
            return Err(Error::Cycle { name: cycle.label().to_string(), reason: "it has no step".into() });
        };
        ready.push((owner, cycle, steps));
    }
    if let Some(empty) = loops.iter().find(|l| l.stages.is_empty()) {
        return Err(Error::Cycle { name: empty.owner.name.clone(), reason: "a loop with no stages".into() });
    }
    // An activity runs with the component it was made of: another one would drive a life
    // cycle that is not its own (the component of the process included, D-124).
    let owner = driver.label().to_string();
    if let Some((_, stranger, _)) = ready.iter().find(|(_, cycle, _)| !cycle.label().starts_with(&format!("{owner}:")))
    {
        return Err(Error::Argument(format!(
            "activity {} is not of {owner}: it runs with the component it was made of",
            stranger.label()
        )));
    }
    // Ends the run of everybody when dropped: when an activity ends, however it ends.
    struct Together(Arc<AtomicBool>);
    impl Drop for Together {
        fn drop(&mut self) {
            self.0.store(true, Ordering::SeqCst);
        }
    }
    let together = Arc::new(AtomicBool::new(false));
    driver.end_with(&together);
    driver.set_role("drives the life cycle");
    // Each loop is traced as a whole under the component that runs it.
    let run_domain = driver.domain().cloned();
    let run_domain = run_domain.as_ref();
    let run_owner = owner.as_str();
    std::thread::scope(|threads| {
        // One thread per piece of work, activities first and then loops, in the order given.
        let work = ready
            .into_iter()
            .map(|a| Work::Activity(Box::new(a)))
            .chain(loops.into_iter().map(|l| Work::Loop(Box::new(l))));
        let handles: Vec<_> = work
            .map(|work| {
                let together = together.clone();
                threads.spawn(move || {
                    // However it ends, a panic included, the others are told (D-118).
                    let _together = Together(together.clone());
                    work.run(&together, run_domain.map(|domain| (domain, run_owner)))
                })
            })
            .collect();
        // This thread drives the life cycle: nothing else, so a transition never waits
        // for a step of its own.
        let driven = loop {
            match driver.begin(&mut ()) {
                Ok(Begin::Step(_)) => driver.end(&mut ()),
                Ok(Begin::Transition(transition)) => {
                    let accepted = crate::group::answer(on_transition(transition));
                    driver.transition_done(accepted);
                }
                Ok(Begin::Held(_) | Begin::Rest) => {}
                Ok(Begin::Stop(_)) => break Ok(()),
                Err(e) => break Err(e),
            }
        };
        together.store(true, Ordering::SeqCst);
        let mut first = driven.err();
        let mut reports = Reports { activities: Vec::new(), loops: Vec::new() };
        for handle in handles {
            match handle.join() {
                Ok(Ok(Done::Activity(report))) => reports.activities.push(report),
                Ok(Ok(Done::Loop(report))) => reports.loops.push(report),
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

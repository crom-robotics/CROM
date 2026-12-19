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

//! Supervised restart (D-112): a thread of the daemon puts back to work the components of
//! its machine that fell, as `crom::supervise` says, a bounded number of times; past that,
//! they are lost and the modes react. It sleeps until the daemon has news (a process died,
//! a page changed) or until a process that died runs out of time to come back.

use crate::modes::Wake;
use crom::blackbox::Kind;
use crom::manage::Unmanaged;
use crom::supervise::{Action, Said, Seen, Table, Watch};
use crom::Domain;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// What the restarts and the modes share: who may take components through transitions now,
/// what the mode wants at work, and which supervised components are lost.
#[derive(Default)]
pub(crate) struct Shared {
    acting: Mutex<()>,
    // Until when whoever acts now may take (monotonic ns; 0: nobody acts): what one that waits
    // for it says to the watchdog (Aud-9).
    acting_until: AtomicU64,
    // The components the mode reached wants active; `None` while there are no modes.
    wanted: Mutex<Option<Vec<String>>>,
    // Why each supervised component is lost (`None`: it is being looked after).
    lost: Mutex<BTreeMap<String, Option<String>>>,
    // Told when one is lost, so that the modes look at once.
    modes: Mutex<Option<Arc<Wake>>>,
}

/// The turn of whoever acts (see [`Shared::act`]).
pub(crate) struct Acting<'a> {
    _guard: MutexGuard<'a, ()>,
    shared: &'a Shared,
}

impl Drop for Acting<'_> {
    fn drop(&mut self) {
        self.shared.acting_until.store(0, Ordering::Release);
    }
}

impl Shared {
    /// One at a time: whoever holds it takes components through transitions, for at most
    /// `takes`. Its thread is busy for the watchdog meanwhile, and while it waits for the one
    /// before (Aud-9): until that one's deadline, and then its own.
    pub(crate) fn act(&self, takes: Duration, pulse: Option<&crate::health::Pulse>) -> Acting<'_> {
        if let Some(pulse) = pulse {
            let now = crom_shm::monotonic_now_ns();
            let before = Duration::from_nanos(self.acting_until.load(Ordering::Acquire).saturating_sub(now));
            pulse.busy_until(Instant::now() + before + takes);
        }
        let guard = self.acting.lock().unwrap_or_else(|e| e.into_inner());
        self.acting_until.store(crom_shm::monotonic_now_ns().saturating_add(crom_shm::ns_of(takes)), Ordering::Release);
        if let Some(pulse) = pulse {
            pulse.busy_until(Instant::now() + takes);
        }
        Acting { _guard: guard, shared: self }
    }

    /// The modes say which components the mode they reached wants at work (`None`: no modes).
    pub(crate) fn want(&self, active: Option<Vec<String>>) {
        *self.wanted.lock().unwrap_or_else(|e| e.into_inner()) = active;
    }

    /// For a supervised component, whether it is lost and why (`Some(None)`: it is being
    /// looked after, not lost yet); `None` for one that is not supervised.
    pub(crate) fn lost(&self, component: &str) -> Option<Option<String>> {
        self.lost.lock().unwrap_or_else(|e| e.into_inner()).get(component).cloned()
    }

    /// The modes, to be told when a component is lost.
    pub(crate) fn tell(&self, modes: Option<Arc<Wake>>) {
        *self.modes.lock().unwrap_or_else(|e| e.into_inner()) = modes;
    }

    fn wants(&self, component: &str) -> bool {
        self.wanted
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .as_ref()
            .map_or(true, |w| w.iter().any(|c| c == component))
    }
}

/// The restarts of the machine, kept by a thread of the daemon.
pub(crate) struct Supervisor {
    /// The table it keeps.
    pub(crate) table: Table,
    wake: Arc<Wake>,
    worker: Option<crom_shm::Worker>,
    // Whether, when it goes, what is known of the components goes too: not when another
    // table takes over (D-118: the modes never see a supervised component as unsupervised
    // in between).
    forget: Arc<AtomicBool>,
}

impl Supervisor {
    /// Starts looking after the components of `table` in `domain`.
    pub(crate) fn start(
        domain: Domain,
        table: Table,
        shared: Arc<Shared>,
        voice: crate::blackbox::Voice,
    ) -> Result<Self, String> {
        let wake = Arc::new(Wake::default());
        // What was known of those it keeps looking after stays until it says otherwise; one it
        // does not look after any more is treated as any other. (A new one is looked after once
        // seen running: until then, as if nobody looked after it.)
        shared.lost.lock().unwrap_or_else(|e| e.into_inner()).retain(|c, _| table.components.contains_key(c));
        let forget = Arc::new(AtomicBool::new(true));
        let (kept, woken, forgets) = (table.clone(), wake.clone(), forget.clone());
        let worker = crom_shm::Worker::spawn("cromd-restart", move |_| {
            // An essential thread: it answers the watchdog in its loop (Aud-9).
            let poked = woken.clone();
            let pulse = crate::health::register("restarts", move || poked.poke());
            Keeper { domain, shared, voice, wake: woken, watches: watches(&kept), forget: forgets, pulse: None }
                .run(&pulse);
        })
        .map_err(|e| format!("cannot start the thread of the restarts: {e}"))?;
        Ok(Supervisor { table, wake, worker: Some(worker), forget })
    }

    /// There is news: it looks.
    pub(crate) fn poke(&self) {
        self.wake.poke();
    }

    /// Why its thread ended, if a panic ended it: the restarts are kept no more.
    pub(crate) fn died(&self) -> Option<String> {
        self.worker.as_ref().and_then(crom_shm::Worker::died)
    }

    /// Stops it for another table to take over: what is known of the components stays.
    pub(crate) fn hand_over(self) {
        self.forget.store(false, Ordering::SeqCst);
    }
}

impl Drop for Supervisor {
    fn drop(&mut self) {
        self.wake.stop.store(true, Ordering::SeqCst);
        self.wake.poke();
        drop(self.worker.take());
    }
}

fn watches(table: &Table) -> BTreeMap<String, Watch> {
    table.components.iter().map(|(c, p)| (c.clone(), Watch::new(*p))).collect()
}

struct Keeper {
    domain: Domain,
    shared: Arc<Shared>,
    voice: crate::blackbox::Voice,
    wake: Arc<Wake>,
    watches: BTreeMap<String, Watch>,
    forget: Arc<AtomicBool>,
    // What it answers the watchdog with (Aud-9).
    pulse: Option<Arc<crate::health::Pulse>>,
}

impl Keeper {
    fn run(&mut self, pulse: &crate::health::Registered) {
        self.pulse = Some(pulse.pulse());
        while !self.wake.stop.load(Ordering::SeqCst) {
            pulse.answer();
            self.look();
            let now = Instant::now();
            let limit = self.watches.values().filter_map(|w| w.next(now)).min();
            self.wake.wait(limit);
        }
        // Nobody looks after them any more: the modes treat them as any other. (Handed over
        // to another table: it says from now on.)
        if self.forget.load(Ordering::SeqCst) {
            self.shared.lost.lock().unwrap_or_else(|e| e.into_inner()).clear();
            let _ = std::fs::remove_file(Said::path(&self.domain));
        }
    }

    // One look at every component it looks after.
    fn look(&mut self) {
        let components: Vec<String> = self.watches.keys().cloned().collect();
        // Every component as it is at one moment, read once (D-118); a page that cannot be
        // read: not now.
        let Ok(board) = crom::manage::Board::take(&self.domain) else { return };
        for component in components {
            let (seen, pid) = match board.look(&component) {
                Ok(look) => (Seen::of(Some(&look)), Some(look.pid)),
                Err(crom::manage::Refused::NotRunning(_)) => (Seen::of(None), None),
                // Two processes with its name, or a page that cannot be read: not now.
                Err(_) => continue,
            };
            let wanted = self.shared.wants(&component);
            let Some(watch) = self.watches.get_mut(&component) else { continue };
            let was_lost = watch.lost().is_some();
            let action = watch.look(&seen, pid, wanted, Instant::now());
            if was_lost && watch.lost().is_none() {
                self.voice.say(
                    Kind::Restart,
                    crom::Level::Info,
                    &format!("{component} is back at work: watched again"),
                );
            }
            match action {
                Action::Nothing => {}
                Action::CameBack => {
                    let (n, p) = (watch.restarts(Instant::now()), watch.policy());
                    let text = format!(
                        "{component} came back at work (its process was started again): {n} of {} restart(s) in {} s",
                        p.max,
                        p.within.as_secs()
                    );
                    self.voice.say(Kind::Restart, crom::Level::Warn, &text);
                }
                Action::Restore(why) => {
                    let grace = watch.policy().grace;
                    let restored = {
                        let _one_at_a_time = self.shared.act(grace, self.pulse.as_deref());
                        crom::manage::bring_up(&self.domain, &component, Instant::now() + grace, Unmanaged::IsUp)
                    };
                    if let Some(pulse) = &self.pulse {
                        pulse.done();
                    }
                    let watch = self.watches.get_mut(&component).expect("looked at above");
                    match restored {
                        Ok(()) => {
                            let (n, p) = (watch.restarts(Instant::now()), watch.policy());
                            let text = format!(
                                "{component} put back to work ({why}): {n} of {} restart(s) in {} s",
                                p.max,
                                p.within.as_secs()
                            );
                            self.voice.say(Kind::Restart, crom::Level::Warn, &text);
                        }
                        Err(e) => {
                            if let Action::GiveUp(why) = watch.failed(&e.to_string()) {
                                self.lost(&component, &why);
                            }
                        }
                    }
                }
                Action::GiveUp(why) => self.lost(&component, &why),
            }
        }
        self.publish();
    }

    // It is lost: said as an error (an incident), and the modes look at once.
    fn lost(&mut self, component: &str, why: &str) {
        self.voice.say(Kind::Restart, crom::Level::Error, &format!("{component} is lost: {why}"));
        self.publish();
        if let Some(modes) = self.shared.modes.lock().unwrap_or_else(|e| e.into_inner()).as_ref() {
            modes.poke();
        }
    }

    // What it knows, for the modes and for `crom ps`.
    fn publish(&mut self) {
        let now = Instant::now();
        let said: Vec<Said> = self
            .watches
            .iter_mut()
            .map(|(c, w)| Said {
                component: c.clone(),
                restarts: w.restarts(now),
                policy: w.policy(),
                lost: w.lost().map(str::to_string),
            })
            .collect();
        {
            let mut lost = self.shared.lost.lock().unwrap_or_else(|e| e.into_inner());
            for (s, w) in said.iter().zip(self.watches.values()) {
                if w.seen() {
                    lost.insert(s.component.clone(), s.lost.clone());
                }
            }
        }
        let path = Said::path(&self.domain);
        if let Err(e) =
            crom_shm::files::write_atomic(&path, Said::encode(&said).as_bytes(), crom_shm::files::Durable::No)
        {
            let text = format!("cannot say how the components are: {e}");
            self.voice.say(crom::blackbox::Kind::Restart, crom::Level::Error, &text);
        }
    }
}

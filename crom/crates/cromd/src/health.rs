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

//! Whether the threads of the daemon still work (Aud-9), for systemd's watchdog.
//!
//! Each essential thread holds a [`Pulse`] and answers it in its loop. Only while systemd
//! keeps a watchdog on the daemon, its main thread asks every pulse, every third of that
//! time, and pokes its thread to answer: a thread that answered neither of the last two
//! questions is stuck, unless it said it is busy until a deadline that has not passed (a
//! change of mode, which waits for its components). The daemon then stops telling systemd it
//! is alive, and systemd kills it and starts it again. Nothing is asked otherwise: no thread
//! wakes only for this.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

/// The answer of one thread.
pub struct Pulse {
    name: &'static str,
    // The question asked last, and the last one answered.
    asked: AtomicU64,
    answered: AtomicU64,
    // Its thread ended by panicking: it will never answer again.
    dead: AtomicBool,
    // Busy until this monotonic instant (ns), with something that has its own deadline; 0: not.
    busy_until: AtomicU64,
    poke: Box<dyn Fn() + Send + Sync>,
}

impl Pulse {
    /// Answers whatever was asked: called by its thread in every turn of its loop.
    pub fn answer(&self) {
        self.answered.store(self.asked.load(Ordering::Acquire), Ordering::Release);
    }

    /// Busy until `deadline`, with something bounded by it: not stuck until it passes. Its
    /// thread answers when it is done.
    pub fn busy_until(&self, deadline: std::time::Instant) {
        let left = crom_shm::ns_of(deadline.saturating_duration_since(std::time::Instant::now()));
        self.busy_until.store(crom_shm::monotonic_now_ns().saturating_add(left), Ordering::Release);
    }

    /// Done with what it was busy with.
    pub fn done(&self) {
        self.busy_until.store(0, Ordering::Release);
        self.answer();
    }
}

/// The essential threads of a daemon: [`of_process`] is the one of this process.
#[derive(Default)]
pub struct Health {
    pulses: Mutex<BTreeMap<u64, Arc<Pulse>>>,
    next: AtomicU64,
}

/// The essential threads of this process.
pub fn of_process() -> &'static Health {
    static HEALTH: OnceLock<Health> = OnceLock::new();
    HEALTH.get_or_init(Health::default)
}

/// The place of a thread among the essential ones: it leaves when its thread ends in order,
/// and stays, dead, when a panic ends it.
pub struct Registered {
    id: u64,
    pulse: Arc<Pulse>,
    of: &'static Health,
}

impl Registered {
    /// Its pulse, to answer.
    pub fn answer(&self) {
        self.pulse.answer();
    }

    /// Its pulse, for what answers deeper in its thread (see [`Pulse::busy_until`]).
    #[must_use]
    pub fn pulse(&self) -> Arc<Pulse> {
        self.pulse.clone()
    }
}

impl Drop for Registered {
    fn drop(&mut self) {
        if std::thread::panicking() {
            self.pulse.dead.store(true, Ordering::Release);
        } else {
            self.of.pulses.lock().unwrap_or_else(|e| e.into_inner()).remove(&self.id);
        }
    }
}

/// Registers the thread `name` of this process, which `poke` wakes to answer.
pub fn register(name: &'static str, poke: impl Fn() + Send + Sync + 'static) -> Registered {
    of_process().register(name, poke)
}

impl Health {
    /// Registers the thread `name`, which `poke` wakes to answer.
    pub fn register(&'static self, name: &'static str, poke: impl Fn() + Send + Sync + 'static) -> Registered {
        let id = self.next.fetch_add(1, Ordering::Relaxed);
        let pulse = Arc::new(Pulse {
            name,
            asked: AtomicU64::new(0),
            answered: AtomicU64::new(0),
            dead: AtomicBool::new(false),
            busy_until: AtomicU64::new(0),
            poke: Box::new(poke),
        });
        self.pulses.lock().unwrap_or_else(|e| e.into_inner()).insert(id, pulse.clone());
        Registered { id, pulse, of: self }
    }

    /// One round: the threads that answered neither of the last two questions and are not
    /// busy with something bounded (none in the first two rounds), then a new question for
    /// every thread, each poked to answer it.
    pub fn round(&self) -> Vec<&'static str> {
        let pulses: Vec<Arc<Pulse>> = self.pulses.lock().unwrap_or_else(|e| e.into_inner()).values().cloned().collect();
        let now = crom_shm::monotonic_now_ns();
        let mut stuck = Vec::new();
        for p in &pulses {
            let asked = p.asked.load(Ordering::Acquire);
            let silent = p.answered.load(Ordering::Acquire).saturating_add(1) < asked;
            let busy = p.busy_until.load(Ordering::Acquire) > now;
            if p.dead.load(Ordering::Acquire) || (silent && !busy) {
                stuck.push(p.name);
            }
            p.asked.store(asked + 1, Ordering::Release);
            (p.poke)();
        }
        stuck.sort_unstable();
        stuck.dedup();
        stuck
    }
}

/// What systemd asks of the daemon, from its environment: the watchdog period, if it keeps
/// one on this process.
#[must_use]
pub fn watchdog() -> Option<std::time::Duration> {
    let usec: u64 = std::env::var("WATCHDOG_USEC").ok()?.parse().ok().filter(|u| *u > 0)?;
    // WATCHDOG_PID, if said, must be this process (not a child that inherited it).
    if let Some(pid) = std::env::var("WATCHDOG_PID").ok().and_then(|p| p.parse::<u32>().ok()) {
        if pid != std::process::id() {
            return None;
        }
    }
    Some(std::time::Duration::from_micros(usec))
}

/// Tells systemd `what` (`READY=1`, `WATCHDOG=1`, `STOPPING=1`) through `$NOTIFY_SOCKET`;
/// nothing without it. An error is said once by whoever calls, not here.
pub fn notify(what: &str) -> std::io::Result<()> {
    let Some(path) = std::env::var_os("NOTIFY_SOCKET") else { return Ok(()) };
    let socket = std::os::unix::net::UnixDatagram::unbound()?;
    let bytes = path.as_encoded_bytes();
    if let Some(name) = bytes.strip_prefix(b"@") {
        use std::os::linux::net::SocketAddrExt;
        let addr = std::os::unix::net::SocketAddr::from_abstract_name(name)?;
        socket.send_to_addr(what.as_bytes(), &addr)?;
    } else {
        socket.send_to(what.as_bytes(), &path)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicU32;

    // The environment is of the process: the test that changes it runs alone.
    static ONE: Mutex<()> = Mutex::new(());

    fn own() -> &'static Health {
        Box::leak(Box::default())
    }

    #[test]
    fn a_thread_that_answers_is_well_and_one_that_does_not_is_stuck() {
        let h = own();
        let pokes = Arc::new(AtomicU32::new(0));
        let p = pokes.clone();
        let quick = h.register("quick", move || {
            p.fetch_add(1, Ordering::SeqCst);
        });
        let slow = h.register("slow", || {});
        assert!(h.round().is_empty(), "nothing was asked before the first round");
        assert_eq!(pokes.load(Ordering::SeqCst), 1, "poked to answer");
        quick.answer();
        // One question without an answer is a slow thread, not a stuck one.
        assert!(h.round().is_empty());
        quick.answer();
        assert_eq!(h.round(), ["slow"], "two questions without an answer");
        // Answering late is answering: the next round is well.
        quick.answer();
        slow.answer();
        assert!(h.round().is_empty());
        // Busy until a deadline: not stuck before it, stuck after it.
        let busy = slow.pulse();
        busy.busy_until(std::time::Instant::now() + std::time::Duration::from_millis(200));
        quick.answer();
        assert!(h.round().is_empty());
        quick.answer();
        assert!(h.round().is_empty(), "silent, but busy");
        std::thread::sleep(std::time::Duration::from_millis(250));
        quick.answer();
        assert_eq!(h.round(), ["slow"], "busy past its deadline");
        busy.done();
        quick.answer();
        assert!(h.round().is_empty());
        // One that leaves in order is not asked any more.
        drop(slow);
        quick.answer();
        assert!(h.round().is_empty());
        drop(quick);
    }

    #[test]
    fn a_thread_that_panicked_is_stuck_for_ever() {
        let h = own();
        let died = std::thread::spawn(move || {
            let me = h.register("doomed", || {});
            me.answer();
            panic!("it broke");
        });
        assert!(died.join().is_err());
        assert_eq!(h.round(), ["doomed"]);
        assert_eq!(h.round(), ["doomed"]);
    }

    #[test]
    fn systemd_is_told_through_its_socket_and_nothing_happens_without_one() {
        let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
        let dir = std::env::temp_dir().join(format!("cromd-notify-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("notify");
        let listener = std::os::unix::net::UnixDatagram::bind(&path).unwrap();
        // Only this test, holding ONE, touches these variables.
        std::env::set_var("NOTIFY_SOCKET", &path);
        notify("WATCHDOG=1").unwrap();
        let mut buffer = [0u8; 64];
        let n = listener.recv(&mut buffer).unwrap();
        assert_eq!(&buffer[..n], b"WATCHDOG=1");
        std::env::remove_var("NOTIFY_SOCKET");
        notify("READY=1").unwrap();
        // The watchdog period, only for this process.
        std::env::set_var("WATCHDOG_USEC", "15000000");
        assert_eq!(watchdog(), Some(std::time::Duration::from_secs(15)));
        std::env::set_var("WATCHDOG_PID", "1");
        assert_eq!(watchdog(), None, "a watchdog of another process");
        std::env::set_var("WATCHDOG_PID", std::process::id().to_string());
        assert!(watchdog().is_some());
        std::env::set_var("WATCHDOG_USEC", "0");
        assert_eq!(watchdog(), None);
        std::env::remove_var("WATCHDOG_USEC");
        std::env::remove_var("WATCHDOG_PID");
        let _ = std::fs::remove_dir_all(&dir);
    }
}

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

//! An input whose discoverer does not answer (D-170): it waits a bounded time for it, and
//! for the writers it connected to take it, and then goes on. The discoverer of a process is
//! one, so this binary has one test, which holds it with a job of its own.

use crom::{Component, Domain, Options, Value};
use crom_idl::MemorySource;
use crom_shm::discoverer::{Change, Job};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

const TEXT: &str = "t/msg/Text";

// Runs at once, blocks the discoverer when readers moved, or blocks it at its next run;
// until let go.
const PASS: u8 = 0;
const ON_READERS: u8 = 1;
const ALWAYS: u8 = 2;

#[derive(Default)]
struct Hold {
    mode: AtomicU8,
    inside: AtomicBool,
    lock: Mutex<()>,
    gone: Condvar,
}

impl Job for Hold {
    fn run(&self, change: &Change<'_>) -> Option<Duration> {
        let mode = self.mode.load(Ordering::SeqCst);
        if mode == ALWAYS || (mode == ON_READERS && change.readers()) {
            let mut held = self.lock.lock().unwrap();
            self.inside.store(true, Ordering::SeqCst);
            while self.mode.load(Ordering::SeqCst) != PASS {
                held = self.gone.wait(held).unwrap();
            }
            self.inside.store(false, Ordering::SeqCst);
        }
        None
    }
}

impl Hold {
    fn set(&self, mode: u8) {
        let _held = self.lock.lock().unwrap();
        self.mode.store(mode, Ordering::SeqCst);
        self.gone.notify_all();
    }

    fn wait_inside(&self) {
        let start = Instant::now();
        while !self.inside.load(Ordering::SeqCst) {
            assert!(start.elapsed() < Duration::from_secs(10), "the discoverer was never held");
            std::thread::sleep(Duration::from_millis(1));
        }
    }
}

// Lets the discoverer go on any way out of the test.
struct LetGo(Arc<Hold>);

impl Drop for LetGo {
    fn drop(&mut self) {
        self.0.set(PASS);
    }
}

fn component(dir: &Path, name: &str) -> Component<MemorySource> {
    let mut s = MemorySource::new();
    s.insert(TEXT, "string data");
    Component::builder(name).domain(Domain::with_dir(7, dir).unwrap()).interfaces(s).build().unwrap()
}

fn text(s: &str) -> Value {
    Value::Struct(vec![Value::String(s.into())])
}

struct Dir(PathBuf);

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

#[test]
fn an_input_whose_discoverer_does_not_answer_waits_a_bounded_time() {
    let dir = Dir(PathBuf::from(format!("/dev/shm/crom-held-discoverer-{}", std::process::id())));
    let _ = std::fs::remove_dir_all(&dir.0);
    std::fs::create_dir_all(&dir.0).unwrap();
    // Joined first: in a round it runs before the jobs of the writers made after it.
    let hold = Arc::new(Hold::default());
    let job: Arc<dyn Job> = hold.clone();
    crom_shm::discoverer::join(&dir.0, &job).unwrap();
    let _let_go = LetGo(hold.clone());
    let mut writers = Vec::new();
    for name in ["w1", "w2"] {
        let mut c = component(&dir.0, name);
        let mut out = c.connect_out_dyn("/t", TEXT, Options::default()).unwrap();
        out.set(&text(name)).unwrap();
        writers.push((c, out));
    }
    assert!(crom_shm::discoverer::settle(&dir.0, Duration::from_secs(5)));

    // The input's job connects both writers in one round; at the next, where they would take
    // it, the discoverer is held. The input waits its first look for them, and no more.
    hold.set(ON_READERS);
    let mut c = component(&dir.0, "reader");
    let start = Instant::now();
    let mut input = c.connect_in_dyn("/t", TEXT, Options::default()).unwrap();
    let took = start.elapsed();
    hold.wait_inside();
    assert!(took >= Duration::from_millis(1500) && took < Duration::from_secs(10), "{took:?}");

    // The domain changes while the discoverer is held: a read waits a second for it to catch
    // up, then reads what it has; the next read of that same domain does not wait again.
    let slot = crom_shm::slot_name("/other", "96-0").unwrap();
    let raw = crom_shm::Writer::create(&dir.0, &slot, &[1; 32], crom_shm::WriterConfig::new(64, 4)).unwrap();
    raw.announce();
    let start = Instant::now();
    assert!(input.get().unwrap().is_none(), "not taken by its writers: nothing read");
    let waited = start.elapsed();
    assert!(waited >= Duration::from_millis(900) && waited < Duration::from_secs(10), "{waited:?}");
    let start = Instant::now();
    assert!(input.get().unwrap().is_none());
    assert!(start.elapsed() < Duration::from_millis(500), "{:?}", start.elapsed());

    // Let go: the writers take it, and it reads.
    hold.set(PASS);
    let start = Instant::now();
    while input.get().unwrap().is_none() {
        assert!(start.elapsed() < Duration::from_secs(10), "never read once the discoverer went on");
        std::thread::sleep(Duration::from_millis(5));
    }

    // Held before an input connects: it looks for its writers two seconds, and goes on.
    hold.set(ALWAYS);
    crom_shm::discoverer::poke();
    hold.wait_inside();
    let mut late = component(&dir.0, "late");
    let start = Instant::now();
    let mut held_input = late.connect_in_dyn("/t", TEXT, Options::default()).unwrap();
    let took = start.elapsed();
    assert!(took >= Duration::from_millis(1500) && took < Duration::from_secs(10), "{took:?}");
    hold.set(PASS);
    let start = Instant::now();
    while held_input.get().unwrap().is_none() {
        assert!(start.elapsed() < Duration::from_secs(10), "never read once the discoverer went on");
        std::thread::sleep(Duration::from_millis(5));
    }
    drop(raw);
}

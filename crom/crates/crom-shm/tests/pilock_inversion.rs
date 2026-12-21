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

//! The classic priority inversion (D-98), on one processor with fixed priorities: a low
//! thread holds the lock, a middle one takes the processor, a high one waits for the lock.
//! With a lock that inherits priority the high one waits only for what is left of the
//! section of the low one; with an ordinary lock, for the middle one too. Needs real time
//! (`ulimit -r`): without it, it says so and checks nothing.

use crom_shm::rt::RealTime;
use crom_shm::PiLock;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

// Time this thread has run on a processor (not the time it waited for one).
fn ran() -> Duration {
    let text = std::fs::read_to_string("/proc/thread-self/schedstat").unwrap();
    Duration::from_nanos(text.split_whitespace().next().unwrap().parse().unwrap())
}

// Keeps the processor busy until this thread has run `work`.
fn work(work: Duration) {
    let start = ran();
    while ran() - start < work {
        std::hint::spin_loop();
    }
}

fn real_time_here() -> bool {
    let entered = std::thread::spawn(|| RealTime::enter(1, Some(0)).map(drop)).join().unwrap();
    let ok = entered.is_ok();
    // With CROM_REQUIRE_RT set (the CI), a machine without it is a failure, not a skip.
    assert!(
        ok || std::env::var_os("CROM_REQUIRE_RT").is_none(),
        "CROM_REQUIRE_RT: this machine does not allow real time: {entered:?}"
    );
    ok
}

// Sleeps until `flag` is up: a sleeping real-time thread leaves the processor to the others.
fn until(flag: &AtomicBool) {
    while !flag.load(Ordering::SeqCst) {
        std::thread::sleep(Duration::from_micros(200));
    }
}

// How long the high thread waited for the lock, taken and given back by `take`/`give`.
// The three threads enter real time on processor 0 first: one tied there afterwards, under
// ordinary scheduling, would wait for the processor and not for the lock.
fn inversion(take: impl Fn() + Send + Sync + 'static, give: impl Fn() + Send + Sync + 'static) -> Duration {
    let (take, give) = (Arc::new(take), Arc::new(give));
    let ready = Arc::new(AtomicUsize::new(0));
    let (held, crowded) = (Arc::new(AtomicBool::new(false)), Arc::new(AtomicBool::new(false)));
    let all_ready = |ready: &AtomicUsize| {
        ready.fetch_add(1, Ordering::SeqCst);
        while ready.load(Ordering::SeqCst) < 3 {
            std::thread::sleep(Duration::from_micros(200));
        }
    };
    let low = {
        let (take, give, ready, held) = (take.clone(), give.clone(), ready.clone(), held.clone());
        std::thread::spawn(move || {
            let _rt = RealTime::enter(10, Some(0)).unwrap();
            all_ready(&ready);
            take();
            held.store(true, Ordering::SeqCst);
            work(Duration::from_millis(100));
            give();
        })
    };
    let middle = {
        let (ready, held, crowded) = (ready.clone(), held.clone(), crowded.clone());
        std::thread::spawn(move || {
            let _rt = RealTime::enter(20, Some(0)).unwrap();
            all_ready(&ready);
            until(&held);
            crowded.store(true, Ordering::SeqCst);
            work(Duration::from_millis(400));
        })
    };
    let high = std::thread::spawn(move || {
        let _rt = RealTime::enter(30, Some(0)).unwrap();
        all_ready(&ready);
        until(&crowded);
        let asked = Instant::now();
        take();
        let waited = asked.elapsed();
        give();
        waited
    });
    let waited = high.join().unwrap();
    low.join().unwrap();
    middle.join().unwrap();
    waited
}

// Verifies SR-22.
#[test]
fn the_high_thread_waits_only_for_the_section_of_the_low_one() {
    if !real_time_here() {
        eprintln!("no real time here (ulimit -r): the inversion is not measured");
        return;
    }
    // With priority inheritance: the low one runs at the priority of the high one.
    let lock = Arc::new(PiLock::new());
    let (a, b) = (lock.clone(), lock.clone());
    let inherited = inversion(move || a.lock().unwrap(), move || b.unlock().unwrap());
    // Without: an ordinary lock that sleeps, as a program would write one (a flag behind a
    // mutex and a condition variable), with no inheritance.
    let plain = Arc::new((Mutex::new(false), Condvar::new()));
    let (a, b) = (plain.clone(), plain.clone());
    let ordinary = inversion(
        move || {
            let (busy, freed) = &*a;
            let mut busy = busy.lock().unwrap();
            while *busy {
                busy = freed.wait(busy).unwrap();
            }
            *busy = true;
        },
        move || {
            let (busy, freed) = &*b;
            *busy.lock().unwrap() = false;
            freed.notify_one();
        },
    );
    eprintln!("the high thread waited {inherited:?} with inheritance, {ordinary:?} without");
    assert!(inherited < Duration::from_millis(250), "with inheritance it waited {inherited:?}");
    assert!(ordinary > Duration::from_millis(350), "without it waited only {ordinary:?}: no inversion to see");
}

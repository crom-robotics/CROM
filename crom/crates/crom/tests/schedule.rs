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

//! The schedule of the system, applied by the core without touching the components
//! (D-49 (2)): an order on the clock of the machine, and activation by data.

use crom::msg::ExampleString;
use crom::schedule::{Entry, Table};
use crom::{Component, Domain, Schedule};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

struct TestDomain(PathBuf);

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-schedule-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain(dir)
    }
    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.0).unwrap()
    }
    fn component(&self, name: &str) -> Component<MemorySource> {
        let mut types = MemorySource::new();
        types.insert("example_interfaces/msg/String", "string data");
        Component::builder(name).domain(self.domain()).interfaces(types).build().unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

fn every(n: u64) -> Schedule {
    Schedule::every(ms(n)).unwrap().handle_signals(false)
}

fn now() -> u64 {
    crom_shm::monotonic_now_ns()
}

// What the second of an order saw: when it started, the first's count, its own count.
type Seen = (u64, Option<String>, u64);

#[test]
fn an_order_runs_on_the_clock_of_the_machine_one_after_the_other() {
    let t = TestDomain::new();
    let period = ms(20);
    let table = Table {
        entries: vec![
            Entry::Order { name: "c".into(), place: 0, activity: "/first".into(), period, offset: ms(0) },
            Entry::Order { name: "c".into(), place: 1, activity: "/second".into(), period, offset: ms(6) },
        ],
    };
    table.write(&t.domain()).unwrap();
    let cycles = 25;
    // (start on the monotonic clock, what it saw of the first's count, its own count).
    let seen: Arc<Mutex<Vec<Seen>>> = Arc::default();
    let starts: Arc<Mutex<Vec<u64>>> = Arc::default();
    let started = std::time::Instant::now();
    std::thread::scope(|scope| {
        let (td, st) = (&t, starts.clone());
        scope.spawn(move || {
            let mut first = td.component("first");
            let out = first.connect_out::<ExampleString>("/count").unwrap();
            // Its code says 50 ms: the order says 20.
            let report = first
                .run(every(50).max_cycles(cycles), out, |ctx, out| {
                    st.lock().unwrap().push(now());
                    out.set(&ExampleString::new(ctx.cycle().to_string())).map(|_| ())
                })
                .unwrap();
            assert_eq!(report.steps, cycles);
        });
        let (td, sn) = (&t, seen.clone());
        scope.spawn(move || {
            let mut second = td.component("second");
            let input = second.connect::<ExampleString>("/count").unwrap();
            second
                .run(every(50).max_cycles(cycles), input, |ctx, input| {
                    let got = input.get()?.map(|m| m.data.clone());
                    sn.lock().unwrap().push((now(), got, ctx.cycle()));
                    Ok(())
                })
                .unwrap();
        });
    });
    // At the period of the order, not the 50 ms of the code: 25 cycles in about half a second.
    assert!(started.elapsed() < ms(900), "{:?}", started.elapsed());
    let p = period.as_nanos() as u64;
    // Each at its place in the period of the machine, give or take the latency of waking.
    let late = |at: u64, offset: u64| (at + p - offset) % p;
    let starts = starts.lock().unwrap();
    let seen = seen.lock().unwrap();
    let on_time = |v: &[u64], offset: u64| v.iter().filter(|s| late(**s, offset) < ms(3).as_nanos() as u64).count();
    assert!(
        on_time(&starts, 0) * 10 >= starts.len() * 9,
        "first: {:?}",
        starts.iter().map(|s| late(*s, 0)).collect::<Vec<_>>()
    );
    let second: Vec<u64> = seen.iter().map(|(s, _, _)| *s).collect();
    let six = ms(6).as_nanos() as u64;
    assert!(
        on_time(&second, six) * 10 >= second.len() * 9,
        "second: {:?}",
        second.iter().map(|s| late(*s, six)).collect::<Vec<_>>()
    );
    // The second sees what the first wrote in the same period: the first's start in that
    // period is the one just before the second's.
    let fresh = seen
        .iter()
        .filter(|(at, got, _)| {
            let first_now = starts.iter().filter(|s| *s < at && at - *s < p).count();
            got.is_some() && first_now == 1
        })
        .count();
    assert!(fresh * 10 >= seen.len() * 8, "{fresh} of {}", seen.len());
}

#[test]
fn an_activity_on_data_runs_when_its_input_comes_and_at_its_period_without_it() {
    let t = TestDomain::new();
    Table { entries: vec![Entry::On { activity: "/listener".into(), topic: "/news".into() }] }
        .write(&t.domain())
        .unwrap();
    let delays: Arc<Mutex<Vec<u64>>> = Arc::default();
    std::thread::scope(|scope| {
        let td = &t;
        let d = delays.clone();
        let listener = scope.spawn(move || {
            let mut listener = td.component("listener");
            let input = listener.connect::<ExampleString>("/news").unwrap();
            // Its code says once a second: it runs at each message instead.
            listener
                .run(every(1000).max_cycles(10), input, |_, input| {
                    if let Some(m) = input.get()? {
                        let sent: u64 = m.data.parse().unwrap();
                        d.lock().unwrap().push(now() - sent);
                    }
                    Ok(())
                })
                .unwrap()
        });
        std::thread::sleep(ms(200));
        let mut talker = td.component("talker");
        let mut out = talker.connect_out::<ExampleString>("/news").unwrap();
        for _ in 0..12 {
            out.set(&ExampleString::new(now().to_string())).unwrap();
            std::thread::sleep(ms(30));
        }
        let report = listener.join().unwrap();
        assert_eq!(report.steps, 10);
    });
    let mut delays = delays.lock().unwrap().clone();
    delays.sort_unstable();
    assert!(delays.len() >= 8, "{delays:?}");
    // Woken by the data: a few milliseconds at most, not up to a second.
    let median = delays[delays.len() / 2];
    assert!(median < ms(10).as_nanos() as u64, "median {median} ns");
}

#[test]
fn an_activity_on_data_without_any_still_runs_at_its_period() {
    let t = TestDomain::new();
    Table { entries: vec![Entry::On { activity: "/waiting".into(), topic: "/never".into() }] }
        .write(&t.domain())
        .unwrap();
    let mut c = t.component("waiting");
    let input = c.connect::<ExampleString>("/never").unwrap();
    // What crom ps shows of it: how the schedule runs it.
    let cycle = crom::Cycle::for_component(&c, every(50)).unwrap();
    assert_eq!(cycle.planned().map(Entry::describe), Some("on /never".to_string()));
    let roles: Vec<String> =
        crom_shm::scan_status(&t.domain().status_dir()).unwrap().into_iter().map(|(_, i)| i.role).collect();
    assert!(roles.iter().any(|r| r == "on /never"), "{roles:?}");
    drop(cycle);
    let started = std::time::Instant::now();
    let report = c.run(every(50).max_cycles(4), input, |_, _| Ok(())).unwrap();
    assert_eq!(report.steps, 4);
    let took = started.elapsed();
    assert!(took >= ms(140) && took < ms(1000), "at its period: {took:?}");
}

#[test]
fn without_a_schedule_a_component_runs_as_its_code_says() {
    let t = TestDomain::new();
    let mut c = t.component("plain");
    let started = std::time::Instant::now();
    let report = c.run(every(20).max_cycles(5), (), |_, _| Ok(())).unwrap();
    assert_eq!(report.steps, 5);
    assert!(started.elapsed() < ms(500));
    // A table that does not read is as none.
    std::fs::write(Table::path(&t.domain()), "nonsense\n").unwrap();
    let mut c = t.component("plain2");
    assert_eq!(c.run(every(10).max_cycles(3), (), |_, _| Ok(())).unwrap().steps, 3);
}

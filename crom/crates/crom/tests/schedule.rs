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

use crom::schedule::{Entry, Table};
use crom::testing::msg::ExampleString;
use crom::DomainTable as _;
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

// Real time if this user may have it: where a step runs in the period, and that the next of an
// order starts as the one before ends, are promised to real-time cycles only (16.18).
fn every(n: u64) -> Schedule {
    Schedule::every(ms(n)).handle_signals(false).realtime(crom::Realtime::IfPermitted)
}

// A string of a known largest size: a real-time cycle takes all its memory first.
fn sized() -> crom::Options {
    crom::Options::with_capacity(256)
}

// Whether this user may run real time (priority 80 and locked memory): where it may not, a
// test asserts only what holds on any load (16.18).
fn rt() -> bool {
    let limits = std::fs::read_to_string("/proc/self/limits").unwrap_or_default();
    let soft = |name: &str| {
        limits
            .lines()
            .find(|l| l.starts_with(name))
            .and_then(|l| l[name.len()..].split_whitespace().next().map(String::from))
    };
    let rtprio = soft("Max realtime priority").unwrap_or_default();
    let memlock = soft("Max locked memory").unwrap_or_default();
    (rtprio == "unlimited" || rtprio.parse::<i32>().unwrap_or(0) >= 80) && memlock == "unlimited"
}

fn now() -> u64 {
    crom_shm::monotonic_now_ns()
}

// Two places of an order "c" at 20 ms: the first at 0, the second at +6 ms.
fn order_of_two(t: &TestDomain, first: &str, second: &str) -> Duration {
    let period = ms(20);
    Table {
        entries: vec![
            Entry::Order { name: "c".into(), place: 0, activity: first.into(), period, offset: ms(0) },
            Entry::Order { name: "c".into(), place: 1, activity: second.into(), period, offset: ms(6) },
        ],
    }
    .write(&t.domain())
    .unwrap();
    period
}

// How far past `offset` in its period of `period` an instant is.
fn past(at: u64, period: Duration, offset: Duration) -> u64 {
    let p = period.as_nanos() as u64;
    (at + p - offset.as_nanos() as u64 % p) % p
}

// The first of the order, in a process of its own: the test binary run again for this test,
// which does nothing unless it is told where.
#[test]
fn child_first_of_an_order() {
    let (Ok(dir), Ok(out)) = (std::env::var("CROM_TEST_ORDER_DIR"), std::env::var("CROM_TEST_ORDER_OUT")) else {
        return;
    };
    let domain = Domain::with_dir(7, std::path::Path::new(&dir)).unwrap();
    let mut types = MemorySource::new();
    types.insert("example_interfaces/msg/String", "string data");
    let mut first = Component::builder("first").domain(domain).interfaces(types).build().unwrap();
    let out_port = first.connect_out_with::<ExampleString>("/count", sized()).unwrap();
    let starts: Mutex<Vec<u64>> = Mutex::default();
    // Its code says 50 ms: the order says 20.
    let report = first
        .run(every(50).max_cycles(25), out_port, |ctx, out_port| {
            starts.lock().unwrap().push(now());
            out_port.set(&ExampleString::new(ctx.number().to_string())).map(|_| ())
        })
        .unwrap();
    assert_eq!(report.steps, 25);
    let text: Vec<String> = starts.lock().unwrap().iter().map(u64::to_string).collect();
    std::fs::write(out, text.join("\n")).unwrap();
}

#[test]
fn an_order_between_processes_runs_on_the_clock_of_the_machine_one_after_the_other() {
    let t = TestDomain::new();
    let period = order_of_two(&t, "/first", "/second");
    std::fs::create_dir_all(&t.0).unwrap();
    let out = t.0.join("first-starts");
    let child = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "child_first_of_an_order", "--test-threads=1", "-q"])
        .env("CROM_TEST_ORDER_DIR", &t.0)
        .env("CROM_TEST_ORDER_OUT", &out)
        .stdout(std::process::Stdio::null())
        .spawn()
        .unwrap();
    // The second runs until the first has ended, however late its process started on a busy
    // machine (16.18: ordered by what one says to the other, not by a count of cycles).
    let ended = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let waiter = {
        let ended = ended.clone();
        let mut child = child;
        std::thread::spawn(move || {
            let status = child.wait().unwrap();
            ended.store(true, Ordering::SeqCst);
            status
        })
    };
    // (start on the monotonic clock, what it saw of the first's count).
    let mut seen: Vec<(u64, Option<String>)> = Vec::new();
    let mut second = t.component("second");
    let input = second.connect_in_with::<ExampleString>("/count", sized()).unwrap();
    second
        .run(every(50).max_cycles(1500), input, |ctx, input| {
            seen.push((now(), input.get()?.map(|m| m.data.clone())));
            if ended.load(Ordering::SeqCst) {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    assert!(waiter.join().unwrap().success());
    let starts: Vec<u64> = std::fs::read_to_string(&out).unwrap().lines().map(|l| l.parse().unwrap()).collect();
    assert_eq!(starts.len(), 25);
    if !rt() {
        return;
    }
    // At the period of the order, not the 50 ms of the code.
    let mut periods: Vec<u64> = seen.windows(2).map(|w| w[1].0 - w[0].0).collect();
    periods.sort_unstable();
    assert!(periods[periods.len() / 2] < ms(30).as_nanos() as u64, "{periods:?}");
    // Each at its place in the period of the machine, give or take the latency of waking.
    let on_time = |v: &[u64], offset| v.iter().filter(|s| past(**s, period, offset) < ms(3).as_nanos() as u64).count();
    assert!(on_time(&starts, ms(0)) * 10 >= starts.len() * 9, "first: {starts:?}");
    let second_starts: Vec<u64> = seen.iter().map(|(s, _)| *s).collect();
    assert!(
        on_time(&second_starts, ms(6)) * 10 >= second_starts.len() * 9,
        "second: {:?}",
        second_starts.iter().map(|s| past(*s, period, ms(6))).collect::<Vec<_>>()
    );
    // While both ran, the second sees what the first wrote in the same period.
    let p = period.as_nanos() as u64;
    let (from, to) = (starts[0] + p, starts[starts.len() - 1] + p / 2);
    let during: Vec<_> = seen.iter().filter(|(at, _)| *at > from && *at < to).collect();
    let fresh = during
        .iter()
        .filter(|(at, got)| {
            let just_before = starts.iter().filter(|s| *s < at && at - *s < p).count();
            got.is_some() && just_before == 1
        })
        .count();
    assert!(during.len() >= 15, "{} cycles together", during.len());
    assert!(fresh * 10 >= during.len() * 8, "{fresh} of {}", during.len());
}

// One step: start, end, what it saw.
type Step = (u64, u64, Option<String>);
// What each place of a relayed order did.
type Steps = Arc<Mutex<Vec<Step>>>;
// The period, the steps of each place, and the roles in crom ps.
type Relayed = (Duration, Vec<Step>, Vec<Step>, Vec<String>);

// Runs an order of two components of this process; `work` is how long the first's step takes.
fn relayed_components(work: Duration) -> Relayed {
    let t = TestDomain::new();
    let period = order_of_two(&t, "/first", "/second");
    let (firsts, seconds): (Steps, Steps) = Default::default();
    let roles: Arc<Mutex<Vec<String>>> = Arc::default();
    std::thread::scope(|scope| {
        let (td, f) = (&t, firsts.clone());
        scope.spawn(move || {
            let mut first = td.component("first");
            let out = first.connect_out_with::<ExampleString>("/count", sized()).unwrap();
            first
                .run(every(50).max_cycles(30), out, |ctx, out| {
                    let start = now();
                    std::thread::sleep(work);
                    out.set(&ExampleString::new(ctx.number().to_string()))?;
                    f.lock().unwrap().push((start, now(), None));
                    Ok(())
                })
                .unwrap();
        });
        let (td, sc, r) = (&t, seconds.clone(), roles.clone());
        scope.spawn(move || {
            let mut second = td.component("second");
            let input = second.connect_in_with::<ExampleString>("/count", sized()).unwrap();
            second
                .run(every(50).max_cycles(30), input, |ctx, input| {
                    let start = now();
                    let got = input.get()?.map(|m| m.data.clone());
                    sc.lock().unwrap().push((start, now(), got));
                    if ctx.number() == 20 {
                        let all = crom_shm::scan_status(&td.domain().status_dir()).unwrap();
                        *r.lock().unwrap() = all.into_iter().map(|(_, i)| i.role).collect();
                    }
                    Ok(())
                })
                .unwrap();
        });
    });
    let (f, s, r) = (firsts.lock().unwrap().clone(), seconds.lock().unwrap().clone(), roles.lock().unwrap().clone());
    (period, f, s, r)
}

// For each start of the second, how long after the end of the first in its period.
fn after_first(
    firsts: &[(u64, u64, Option<String>)],
    seconds: &[(u64, u64, Option<String>)],
    period: Duration,
) -> Vec<u64> {
    let p = period.as_nanos() as u64;
    seconds
        .iter()
        .filter_map(|(start, _, _)| {
            firsts.iter().filter(|(s, e, _)| s < start && start - s < p && e <= start).map(|(_, e, _)| start - e).next()
        })
        .collect()
}

#[test]
fn in_one_process_the_next_of_an_order_starts_when_the_one_before_ends() {
    let (period, firsts, seconds, roles) = relayed_components(ms(2));
    assert!(roles.iter().any(|r| r == "order c #2, +6 ms, relayed"), "{roles:?}");
    assert!(roles.iter().any(|r| r == "order c #1, +0 ms"), "{roles:?}");
    if !rt() {
        return;
    }
    // The first stays on the grid of the machine.
    let on_grid = firsts.iter().filter(|(s, _, _)| past(*s, period, ms(0)) < ms(3).as_nanos() as u64).count();
    assert!(on_grid * 10 >= firsts.len() * 9, "first: {firsts:?}");
    // The second does not wait for its offset of 6 ms: it starts as the first ends, about
    // 2 ms into the period.
    let mut gaps = after_first(&firsts, &seconds, period);
    gaps.sort_unstable();
    assert!(gaps.len() >= 25, "{gaps:?}");
    let median = gaps[gaps.len() / 2];
    assert!(median < ms(1).as_nanos() as u64, "median gap {median} ns: {gaps:?}");
    let early = seconds.iter().filter(|(s, _, _)| past(*s, period, ms(0)) < ms(5).as_nanos() as u64).count();
    assert!(early * 10 >= seconds.len() * 8, "{early} of {} before the offset", seconds.len());
    // It sees what the first wrote in the same period.
    let p = period.as_nanos() as u64;
    let fresh = seconds
        .iter()
        .filter(|(start, _, got)| {
            let theirs = firsts.iter().position(|(s, e, _)| s < start && start - s < p && e <= start);
            matches!((theirs, got), (Some(i), Some(g)) if g == &(i + 1).to_string())
        })
        .count();
    assert!(fresh * 10 >= seconds.len() * 8, "{fresh} of {}", seconds.len());
}

#[test]
fn a_slow_one_before_does_not_hold_the_next_past_its_offset() {
    // The first takes 12 ms; the second's offset is 6: it starts at 6, as in the table.
    let (period, firsts, seconds, _) = relayed_components(ms(12));
    if !rt() {
        return;
    }
    let at_offset = seconds.iter().filter(|(s, _, _)| past(*s, period, ms(6)) < ms(3).as_nanos() as u64).count();
    assert!(
        at_offset * 10 >= seconds.len() * 8,
        "{:?}",
        seconds.iter().map(|(s, _, _)| past(*s, period, ms(6))).collect::<Vec<_>>()
    );
    // And the next period is on the grid again.
    let on_grid = firsts.iter().filter(|(s, _, _)| past(*s, period, ms(0)) < ms(3).as_nanos() as u64).count();
    assert!(on_grid * 10 >= firsts.len() * 8, "first: {firsts:?}");
}

#[test]
fn two_activities_of_one_component_relay_too() {
    let t = TestDomain::new();
    let period = order_of_two(&t, "/base:a", "/base:b");
    let (firsts, seconds): (Steps, Steps) = Default::default();
    let base = t.component("base");
    let mut a = base.activity("a", every(50).max_cycles(30)).unwrap();
    let f = firsts.clone();
    a.step((), move |_, _| {
        let start = now();
        std::thread::sleep(ms(2));
        f.lock().unwrap().push((start, now(), None));
        Ok(())
    })
    .unwrap();
    let mut b = base.activity("b", every(50)).unwrap();
    let s = seconds.clone();
    b.step((), move |_, _| {
        s.lock().unwrap().push((now(), now(), None));
        Ok(())
    })
    .unwrap();
    crom::run(&[&base], vec![a, b], vec![]).map(|r| r.activities).unwrap();
    let (firsts, seconds) = (firsts.lock().unwrap().clone(), seconds.lock().unwrap().clone());
    if !rt() {
        return;
    }
    let mut gaps = after_first(&firsts, &seconds, period);
    gaps.sort_unstable();
    assert!(gaps.len() >= 20, "{gaps:?}");
    let median = gaps[gaps.len() / 2];
    assert!(median < ms(1).as_nanos() as u64, "median gap {median} ns: {gaps:?}");
}

#[test]
fn an_activity_on_data_runs_when_its_input_comes_and_at_its_period_without_it() {
    let t = TestDomain::new();
    Table { entries: vec![Entry::On { activity: "/listener".into(), topic: "/news".into(), at_most: None }] }
        .write(&t.domain())
        .unwrap();
    let delays: Arc<Mutex<Vec<u64>>> = Arc::default();
    std::thread::scope(|scope| {
        let td = &t;
        let d = delays.clone();
        let listener = scope.spawn(move || {
            let mut listener = td.component("listener");
            let input = listener.connect_in_with::<ExampleString>("/news", sized()).unwrap();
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
        let mut out = talker.connect_out_with::<ExampleString>("/news", sized()).unwrap();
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

// With at_most in the system file, data that comes sooner than its least gap waits for it: what
// crom check analyses is what runs (D-167).
#[test]
fn an_activity_on_data_keeps_the_least_gap_of_the_file() {
    let t = TestDomain::new();
    Table { entries: vec![Entry::On { activity: "/listener".into(), topic: "/news".into(), at_most: Some(ms(100)) }] }
        .write(&t.domain())
        .unwrap();
    let starts: Arc<Mutex<Vec<std::time::Instant>>> = Arc::default();
    let done = std::sync::atomic::AtomicBool::new(false);
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| done.store(true, std::sync::atomic::Ordering::SeqCst));
        let td = &t;
        let (s, done) = (starts.clone(), &done);
        let listener = scope.spawn(move || {
            let mut listener = td.component("listener");
            let input = listener.connect_in_with::<ExampleString>("/news", sized()).unwrap();
            let report = listener
                .run(every(1000).max_cycles(5), input, |_, input| {
                    s.lock().unwrap().push(std::time::Instant::now());
                    let _ = input.get()?;
                    Ok(())
                })
                .unwrap();
            done.store(true, std::sync::atomic::Ordering::SeqCst);
            report
        });
        std::thread::sleep(ms(200));
        let mut talker = td.component("talker");
        let mut out = talker.connect_out_with::<ExampleString>("/news", sized()).unwrap();
        // Ten times more often than it may run.
        while !done.load(std::sync::atomic::Ordering::SeqCst) {
            out.set(&ExampleString::new(now().to_string())).unwrap();
            std::thread::sleep(ms(10));
        }
        assert_eq!(listener.join().unwrap().steps, 5);
    });
    let starts = starts.lock().unwrap().clone();
    // The first may be by the clock or the data; from then on, never closer than the gap.
    for pair in starts.windows(2).skip(1) {
        let gap = pair[1].duration_since(pair[0]);
        assert!(gap >= ms(95), "{gap:?} between two steps: {starts:?}");
    }
}

#[test]
fn an_activity_on_data_without_any_still_runs_at_its_period() {
    let t = TestDomain::new();
    Table { entries: vec![Entry::On { activity: "/waiting".into(), topic: "/never".into(), at_most: None }] }
        .write(&t.domain())
        .unwrap();
    let mut c = t.component("waiting");
    let input = c.connect_in_with::<ExampleString>("/never", sized()).unwrap();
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

// The one before in the order goes away: the next no longer says it is relayed, and keeps
// its own place.
// Verifies SR-27.
#[test]
fn when_the_one_before_in_the_order_goes_the_next_is_no_longer_relayed() {
    let t = TestDomain::new();
    let _period = order_of_two(&t, "/first", "/second");
    let roles: Arc<Mutex<Vec<(u64, String)>>> = Arc::default();
    std::thread::scope(|scope| {
        let td = &t;
        scope.spawn(move || {
            let mut first = td.component("first");
            let out = first.connect_out_with::<ExampleString>("/count", sized()).unwrap();
            first
                .run(every(50).max_cycles(10), out, |ctx, out| {
                    out.set(&ExampleString::new(ctx.number().to_string())).map(|_| ())
                })
                .unwrap();
        });
        let r = roles.clone();
        scope.spawn(move || {
            let mut second = td.component("second");
            let input = second.connect_in_with::<ExampleString>("/count", sized()).unwrap();
            second
                .run(every(50).max_cycles(40), input, |ctx, _| {
                    if ctx.number() == 5 || ctx.number() == 39 {
                        let all = crom_shm::scan_status(&td.domain().status_dir()).unwrap();
                        let mine =
                            all.into_iter().find(|(_, i)| i.name == "/second").map(|(_, i)| i.role).unwrap_or_default();
                        r.lock().unwrap().push((ctx.number(), mine));
                    }
                    Ok(())
                })
                .unwrap();
        });
    });
    let roles = roles.lock().unwrap().clone();
    assert_eq!(roles.len(), 2, "{roles:?}");
    assert!(roles[0].1.ends_with(", relayed"), "{roles:?}");
    assert_eq!(roles[1].1, "order c #2, +6 ms", "{roles:?}");
}

// An activity on the data of one of its inputs, not the first one: it runs as that one
// gets data, and the other input does not wake it.
// Verifies SR-27.
#[test]
fn an_activity_on_data_runs_on_the_input_it_names_among_others() {
    let t = TestDomain::new();
    Table { entries: vec![Entry::On { activity: "/listener".into(), topic: "/news".into(), at_most: None }] }
        .write(&t.domain())
        .unwrap();
    let steps = Arc::new(AtomicU32::new(0));
    std::thread::scope(|scope| {
        let (td, n) = (&t, steps.clone());
        let listener = scope.spawn(move || {
            let mut listener = td.component("listener");
            let other = listener.connect_in_with::<ExampleString>("/other", sized()).unwrap();
            let news = listener.connect_in_with::<ExampleString>("/news", sized()).unwrap();
            // A second input of that topic: the first one that has data wakes it.
            let again = listener.connect_in_with::<ExampleString>("/news", sized()).unwrap();
            // Once every ten seconds by its code: it runs at each message instead.
            let start = std::time::Instant::now();
            listener
                .run(every(10_000).max_cycles(4), (other, news, again), |_, _| {
                    n.fetch_add(1, Ordering::SeqCst);
                    Ok(())
                })
                .unwrap();
            start.elapsed()
        });
        std::thread::sleep(ms(200));
        let mut talker = td.component("talker");
        let mut out = talker.connect_out_with::<ExampleString>("/news", sized()).unwrap();
        for i in 0..20 {
            out.set(&ExampleString::new(i.to_string())).unwrap();
            std::thread::sleep(ms(20));
            if steps.load(Ordering::SeqCst) >= 4 {
                break;
            }
        }
        let took = listener.join().unwrap();
        assert!(took < Duration::from_secs(5), "it ran on the data, not at its period: {took:?}");
    });
}

// Sleeps until the clock of the machine is `at` past `offset` in its period of `period`.
fn sleep_until_past(period: Duration, offset: Duration, at: Duration) {
    let p = period.as_nanos() as u64;
    let wait = (at.as_nanos() as u64 + p - past(now(), period, offset)) % p;
    std::thread::sleep(Duration::from_nanos(wait));
}

// D-174: a declared schedule alone in its run (a step of a chain of one, in the calling thread)
// keeps its place in an order. Started half a period away from it, every step is due there:
// the instant each cycle was due (its start less its lateness) is at its offset, give or take
// the time between the start of the cycle and its step.
#[test]
fn a_declared_schedule_alone_in_its_run_starts_at_its_place_in_the_order() {
    let t = TestDomain::new();
    let period = order_of_two(&t, "/first", "/second");
    for wake in [every(50), every(50).on_new_data()] {
        let mut second = t.component("second");
        let input = second.connect_in_with::<ExampleString>("/count", sized()).unwrap();
        let due: Arc<Mutex<Vec<u64>>> = Arc::default();
        let mut own = second.schedule(wake.max_cycles(10).deadline(ms(5))).unwrap();
        let into = due.clone();
        own.step(input, move |ctx, _| {
            into.lock().unwrap().push(now() - ctx.late().as_nanos() as u64);
            Ok(())
        })
        .unwrap();
        sleep_until_past(period, ms(6), period / 2);
        let started = now();
        let reports = crom::run(&[&second], vec![own], vec![]).unwrap();
        assert_eq!(reports.activities[0].steps, 10, "{reports:?}");
        if !rt() {
            continue;
        }
        // Its place is waited for, not missed: no cycle over its deadline, none late.
        assert_eq!(reports.activities[0].deadline_misses, 0, "{wake:?}: {reports:?}");
        let off: Vec<u64> = due.lock().unwrap().iter().map(|d| past(*d, period, ms(6))).collect();
        let p = period.as_nanos() as u64;
        let near = |d: &u64| *d < ms(1).as_nanos() as u64 || *d > p - ms(1).as_nanos() as u64;
        assert!(off.iter().all(near), "{wake:?}: ns past the place of each cycle: {off:?}");
        // The first at the first place: it does not wait a period more once it is active.
        let first = due.lock().unwrap()[0] - started;
        assert!(first < period.as_nanos() as u64, "{wake:?}: first cycle {first} ns after the start");
    }
}

// Runs `first` then `second` as declared schedules of this process, each alone in its run
// (`alone`) or both in one run: what each place of the order did.
fn relayed_declared(alone: bool) -> Relayed {
    let t = TestDomain::new();
    let period = order_of_two(&t, "/first", "/second");
    let (firsts, seconds): (Steps, Steps) = Default::default();
    let roles: Arc<Mutex<Vec<String>>> = Arc::default();
    let first = t.component("first");
    let mut second = t.component("second");
    let input = second.connect_in_with::<ExampleString>("/count", sized()).unwrap();
    let mut out_of = t.component("first_out");
    let out = out_of.connect_out_with::<ExampleString>("/count", sized()).unwrap();
    let mut a = first.schedule(every(50).max_cycles(30)).unwrap();
    let f = firsts.clone();
    a.step(out, move |ctx, out| {
        let start = now();
        std::thread::sleep(ms(2));
        out.set(&ExampleString::new(ctx.number().to_string()))?;
        f.lock().unwrap().push((start, now(), None));
        Ok(())
    })
    .unwrap();
    let mut b = second.schedule(every(50).max_cycles(30)).unwrap();
    let (sc, r, dir) = (seconds.clone(), roles.clone(), t.domain().status_dir());
    b.step(input, move |ctx, input| {
        let start = now();
        let got = input.get()?.map(|m| m.data.clone());
        sc.lock().unwrap().push((start, now(), got));
        if ctx.number() == 20 {
            *r.lock().unwrap() = crom_shm::scan_status(&dir).unwrap().into_iter().map(|(_, i)| i.role).collect();
        }
        Ok(())
    })
    .unwrap();
    if alone {
        std::thread::scope(|s| {
            let (first, a) = (&first, a);
            s.spawn(move || crom::run(&[first], vec![a], vec![]).unwrap());
            crom::run(&[&second], vec![b], vec![]).unwrap();
        });
    } else {
        crom::run(&[&first, &second], vec![a, b], vec![]).unwrap();
    }
    let (f, s, r) = (firsts.lock().unwrap().clone(), seconds.lock().unwrap().clone(), roles.lock().unwrap().clone());
    (period, f, s, r)
}

#[test]
fn declared_schedules_of_one_process_relay_alone_or_in_one_run() {
    for alone in [true, false] {
        let (period, firsts, seconds, roles) = relayed_declared(alone);
        assert!(roles.iter().any(|r| r == "order c #2, +6 ms, relayed"), "alone {alone}: {roles:?}");
        assert!(roles.iter().any(|r| r == "order c #1, +0 ms"), "alone {alone}: {roles:?}");
        if !rt() {
            continue;
        }
        let on_grid = firsts.iter().filter(|(s, _, _)| past(*s, period, ms(0)) < ms(3).as_nanos() as u64).count();
        assert!(on_grid * 10 >= firsts.len() * 9, "alone {alone}, first: {firsts:?}");
        // The second starts as the first ends, not at its offset of 6 ms.
        let mut gaps = after_first(&firsts, &seconds, period);
        gaps.sort_unstable();
        assert!(gaps.len() >= 20, "alone {alone}: {gaps:?}");
        let median = gaps[gaps.len() / 2];
        assert!(median < ms(1).as_nanos() as u64, "alone {alone}: median gap {median} ns: {gaps:?}");
    }
}

// A process that joins an order after its place in the period (a camera whose program came up
// late) waits for its place in the next period: run with crom::run, whose first cycle counts
// from the run's origin, it ran at once, in the period it came late to (16.18).
#[test]
fn a_late_comer_to_an_order_waits_for_its_place_in_the_next_period() {
    let t = TestDomain::new();
    let period = ms(100);
    Table {
        entries: vec![Entry::Order { name: "o".into(), place: 0, activity: "/camera".into(), period, offset: ms(0) }],
    }
    .write(&t.domain())
    .unwrap();
    let p = period.as_nanos() as u64;
    for late in [ms(10), ms(30)] {
        // Wait until the place passed `late` ago (more if the machine is busy: still past it).
        while past(now(), period, ms(0)) < late.as_nanos() as u64
            || past(now(), period, ms(0)) > (late + ms(20)).as_nanos() as u64
        {
            std::thread::sleep(ms(1));
        }
        let camera = t.component("camera");
        let mut take = camera.schedule(every(100).max_cycles(1)).unwrap();
        let start = Arc::new(Mutex::new(0u64));
        let started = start.clone();
        take.step((), move |_, _| {
            *started.lock().unwrap() = now();
            Ok(())
        })
        .unwrap();
        let came = now();
        crom::run(&[&camera], vec![take], vec![]).unwrap();
        // Never in the period it came after its place: at the next place or later.
        let next_place = came - past(came, period, ms(0)) + p;
        let at = *start.lock().unwrap();
        assert!(at >= next_place, "late {late:?}: ran {} ms before its next place", (next_place - at) / 1_000_000);
    }
}

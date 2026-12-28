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

//! The clock of a domain when something other than the system drives it: stamps, cycles,
//! freshness and transforms go by it.

use crom::{
    Begin, ClockDriver, ClockSource, Component, Cycle, Domain, Error, Lockstep, Options, Schedule, State, Stop, Time,
    Transform,
};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::AtomicBool;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Barrier, Mutex};
use std::time::{Duration, Instant};

const TEXT: &str = "test_msgs/msg/Text";
const T0: i64 = 1_000_000_000_000_000_000;
const MS: i64 = 1_000_000;

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-clock-api-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        let mut s = MemorySource::new();
        s.insert(TEXT, "string data")
            .insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec")
            .insert("std_msgs/msg/Header", "builtin_interfaces/Time stamp\nstring frame_id")
            .insert("geometry_msgs/msg/Vector3", "float64 x\nfloat64 y\nfloat64 z")
            .insert("geometry_msgs/msg/Quaternion", "float64 x 0\nfloat64 y 0\nfloat64 z 0\nfloat64 w 1")
            .insert("geometry_msgs/msg/Transform", "Vector3 translation\nQuaternion rotation")
            .insert(
                "geometry_msgs/msg/TransformStamped",
                "std_msgs/Header header\nstring child_frame_id\nTransform transform",
            )
            .insert("tf2_msgs/msg/TFMessage", "geometry_msgs/TransformStamped[] transforms");
        Component::builder(name).domain(self.domain()).interfaces(s).build().unwrap()
    }

    fn simulator(&self, now_ns: i64) -> ClockDriver {
        ClockDriver::claim(&self.domain(), ClockSource::Simulation, Time::from_nanoseconds(now_ns), 0.0)
            .unwrap()
            .unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn schedule(period_ms: u64) -> Schedule {
    Schedule::every(Duration::from_millis(period_ms)).handle_signals(false)
}

// Runs cycles until told to stop, and says the instant of each step.
fn stepping(component: &Component<MemorySource>, period_ms: u64, steps: mpsc::Sender<i64>) -> crom::RunReport {
    stepping_as(component, period_ms, steps, false)
}

// The same, in real time where the machine permits it if `realtime`.
fn stepping_as(
    component: &Component<MemorySource>,
    period_ms: u64,
    steps: mpsc::Sender<i64>,
    realtime: bool,
) -> crom::RunReport {
    let schedule =
        if realtime { schedule(period_ms).realtime(crom::Realtime::IfPermitted) } else { schedule(period_ms) };
    let mut cycle = Cycle::for_component(component, schedule).unwrap();
    loop {
        match cycle.begin(&mut ()).unwrap() {
            Begin::Step(tick) => {
                if steps.send(tick.now.nanoseconds()).is_err() {
                    cycle.stop();
                }
                cycle.end(&mut ());
            }
            Begin::Held(_) | Begin::Transition(_) | Begin::Rest => {}
            Begin::Stop(_) => return cycle.report(),
        }
    }
}

// The steps that arrive within a while.
fn steps_within(rx: &mpsc::Receiver<i64>, wait: Duration) -> Vec<i64> {
    let until = Instant::now() + wait;
    let mut seen = Vec::new();
    while let Ok(step) = rx.recv_timeout(until.saturating_duration_since(Instant::now())) {
        seen.push(step);
    }
    seen
}

#[test]
fn the_clock_is_the_systems_until_somebody_drives_it() {
    let t = TestDomain::new();
    let component = t.component("node");
    let clock = component.clock().clone();
    assert_eq!(clock.source(), ClockSource::System);
    let wall = || std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos() as i64;
    assert!((clock.now().nanoseconds() - wall()).abs() < 1_000_000_000);

    // The system needs nobody, and a clock has one source.
    assert!(ClockDriver::claim(&t.domain(), ClockSource::System, Time::ZERO, 1.0).is_err());
    let simulator = t.simulator(T0);
    assert!(ClockDriver::claim(&t.domain(), ClockSource::Replay, Time::ZERO, 1.0).unwrap().is_none());
    // Every copy of the clock says the same, also the ones taken before.
    assert_eq!((clock.source(), clock.now().nanoseconds()), (ClockSource::Simulation, T0));
    assert_eq!(t.component("other").now().nanoseconds(), T0);
    drop(simulator);
    assert_eq!(clock.source(), ClockSource::System);
    assert!((clock.now().nanoseconds() - wall()).abs() < 1_000_000_000);
}

#[test]
fn what_is_published_is_stamped_with_the_clock_of_the_domain() {
    let t = TestDomain::new();
    let simulator = t.simulator(T0);
    let (mut writer, mut reader) = (t.component("writer"), t.component("reader"));
    let mut out = writer.connect_out_bytes("/data", TEXT, Options { history: 8, ..Options::default() }).unwrap();
    let mut input = reader.connect_in_bytes("/data", TEXT, Options::default()).unwrap();
    let message = [0u8, 1, 0, 0, 1, 0, 0, 0, 0];
    out.set(&message).unwrap();
    std::thread::sleep(Duration::from_millis(5));
    out.set(&message).unwrap();
    simulator.set(Time::from_nanoseconds(T0 + 7 * MS), 0.0);
    out.set(&message).unwrap();
    let mut stamps = Vec::new();
    input.drain(|_, info| stamps.push(info.stamp.nanoseconds())).unwrap();
    assert_eq!(stamps, [T0, T0, T0 + 7 * MS]);
    // Once nobody drives the clock, the stamps are those of the system again.
    drop(simulator);
    out.set(&message).unwrap();
    let mut stamps = Vec::new();
    input.drain(|_, info| stamps.push(info.stamp.nanoseconds())).unwrap();
    assert_eq!(stamps.len(), 1);
    assert!(stamps[0] > T0 / 2 && stamps[0] != T0 + 7 * MS, "{stamps:?}");
}

#[test]
fn cycles_are_instants_of_the_clock_that_is_driven() {
    let t = TestDomain::new();
    let simulator = t.simulator(T0);
    let component = t.component("node");
    let (tx, rx) = mpsc::channel();
    let report = std::thread::scope(|scope| {
        let running = scope.spawn(|| stepping(&component, 10, tx));
        // The first cycle starts at once; then time stands still, and so do the cycles.
        assert_eq!(steps_within(&rx, Duration::from_millis(150)), [T0]);
        // One cycle per 10 ms of that time, whatever the clock on the wall says.
        for tick in 1..=5 {
            simulator.set(Time::from_nanoseconds(T0 + tick * 10 * MS), 0.0);
            assert_eq!(steps_within(&rx, Duration::from_millis(60)), [T0 + tick * 10 * MS], "tick {tick}");
        }
        // Time that advances less than a period brings no cycle.
        simulator.set(Time::from_nanoseconds(T0 + 55 * MS), 0.0);
        assert_eq!(steps_within(&rx, Duration::from_millis(60)), [] as [i64; 0]);
        simulator.set(Time::from_nanoseconds(T0 + 60 * MS), 0.0);
        assert_eq!(steps_within(&rx, Duration::from_millis(60)), [T0 + 60 * MS]);
        // A simulator with coarser steps than the period: one cycle per step of its time,
        // and the instants in between are counted as skipped, not replayed.
        simulator.set(Time::from_nanoseconds(T0 + 100 * MS), 0.0);
        assert_eq!(steps_within(&rx, Duration::from_millis(60)), [T0 + 100 * MS]);
        simulator.set(Time::from_nanoseconds(T0 + 135 * MS), 0.0);
        assert_eq!(steps_within(&rx, Duration::from_millis(60)), [T0 + 135 * MS]);
        simulator.set(Time::from_nanoseconds(T0 + 140 * MS), 0.0);
        assert_eq!(steps_within(&rx, Duration::from_millis(60)), [T0 + 140 * MS]);

        // The simulator starts again: time goes back, and the cycles go on from there.
        simulator.set(Time::from_nanoseconds(T0 - 1000 * MS), 0.0);
        assert_eq!(steps_within(&rx, Duration::from_millis(60)), [T0 - 1000 * MS]);
        simulator.set(Time::from_nanoseconds(T0 - 990 * MS), 0.0);
        assert_eq!(steps_within(&rx, Duration::from_millis(60)), [T0 - 990 * MS]);

        // Done with the simulated time: the next step finds nobody listening, and stops.
        drop(rx);
        simulator.set(Time::from_nanoseconds(T0 - 980 * MS), 0.0);
        let report = running.join().unwrap();
        (report, simulator)
    });
    let (report, simulator) = report;
    assert_eq!(report.stop, Stop::Step);
    // From 60 to 100 one cycle ran for four instants, from 100 to 135 one for three.
    assert!(report.skipped >= 5, "{report:?}");
    assert_eq!(report.deadline_misses, 0, "a clock that stands still makes nobody late: {report:?}");

    // The simulator leaves: the same cycles, by the clock of the system (late or not, as the
    // machine allows: that is not what this test looks at).
    drop(simulator);
    let (tx, rx) = mpsc::channel();
    std::thread::scope(|scope| {
        let running = scope.spawn(|| stepping(&component, 10, tx));
        let wall = steps_within(&rx, Duration::from_millis(250));
        assert!((15..=27).contains(&wall.len()), "{} steps in 250 ms at 100 Hz", wall.len());
        assert!(wall.iter().all(|now| (now - T0).abs() > 1000 * MS && *now > T0 / 2), "{wall:?}");
        assert!(wall.windows(2).all(|w| w[1] > w[0]));
        drop(rx);
        running.join().unwrap()
    });
}

#[test]
fn a_clock_with_a_pace_brings_the_cycles_by_itself() {
    let t = TestDomain::new();
    // A recording played ten times faster than it was made.
    let player =
        ClockDriver::claim(&t.domain(), ClockSource::Replay, Time::from_nanoseconds(T0), 10.0).unwrap().unwrap();
    let component = t.component("node");
    let (tx, rx) = mpsc::channel();
    // Rates are promised to real-time cycles: the cycles, and this thread that counts what
    // they send, run real time where the machine permits it (16.18, the rule of time).
    let rt = crom_shm::rt::RealTime::enter(10, None).ok();
    std::thread::scope(|scope| {
        let asked = component.now().nanoseconds();
        let running = scope.spawn(|| stepping_as(&component, 10, tx, true));
        let begun = Instant::now();
        let steps = steps_within(&rx, Duration::from_millis(300));
        let took = begun.elapsed();
        let reached = component.now().nanoseconds();
        // 100 Hz of a time that goes ten times faster: about a thousand per second.
        let expected = took.as_millis() as usize;
        assert!(
            rt.is_none() || (steps.len() >= expected * 6 / 10 && steps.len() <= expected + 20),
            "{} steps in {took:?}",
            steps.len()
        );
        assert!(!steps.is_empty() && steps.len() <= expected + 20, "never more often than it says");
        // Each at its instant of that time, never more often than the schedule says. The
        // first, once its thread starts: not before it was asked, not beyond where the time
        // got (how soon after depends on how busy the machine is).
        assert!(steps[0] >= asked && steps[0] <= reached, "{} not in {asked}..{reached}", steps[0]);
        assert!(steps.windows(2).all(|w| w[1] > w[0]), "{steps:?}");
        let lasted = (steps[steps.len() - 1] - steps[0]) / MS;
        assert!(lasted >= 10 * (steps.len() as i64 - 2), "{} steps in {lasted} ms of that time", steps.len());
        // Paused: no cycles. Going on: cycles again, from where it was.
        let paused_at = component.now().nanoseconds();
        player.set(Time::from_nanoseconds(paused_at), 0.0);
        // What was sent before is still coming: none of a time after the pause.
        let during = steps_within(&rx, Duration::from_millis(150));
        assert!(during.iter().all(|&s| s <= paused_at), "{during:?} after {paused_at}");
        player.set(Time::from_nanoseconds(paused_at), 1.0);
        let after = steps_within(&rx, Duration::from_millis(200));
        assert!(after.first().is_some_and(|&s| s >= paused_at), "{after:?} after {paused_at}");
        if rt.is_some() {
            assert!((10..=22).contains(&after.len()), "{} steps in 200 ms at 100 Hz", after.len());
            assert!(after[0] < paused_at + 50 * MS, "{after:?} after {paused_at}");
        }
        drop(rx);
        running.join().unwrap();
    });
}

#[test]
fn freshness_is_judged_by_the_clock_of_the_domain() {
    let t = TestDomain::new();
    let simulator = t.simulator(T0);
    let (mut writer, mut reader) = (t.component("writer"), t.component("reader"));
    let mut out = writer.connect_out_bytes("/data", TEXT, Options::default()).unwrap();
    let mut input = reader.connect_in_bytes("/data", TEXT, Options::default()).unwrap();
    input.set_max_age(Some(Duration::from_millis(50)));
    out.set(&[0, 1, 0, 0, 1, 0, 0, 0, 0]).unwrap();
    let mut cycle = Cycle::for_component(&reader, schedule(10)).unwrap();
    let mut next = |simulator: &ClockDriver, now: i64| {
        simulator.set(Time::from_nanoseconds(now), 0.0);
        let begun = cycle.begin(&mut (&mut input,)).unwrap();
        cycle.end(&mut (&mut input,));
        match begun {
            Begin::Step(tick) => (true, tick.now.nanoseconds()),
            Begin::Held(tick) => (false, tick.now.nanoseconds()),
            other => panic!("{other:?}"),
        }
    };
    assert_eq!(next(&simulator, T0), (true, T0));
    // A long while on the wall with the simulator paused: the value is as fresh as it was.
    std::thread::sleep(Duration::from_millis(120));
    assert_eq!(next(&simulator, T0 + 10 * MS), (true, T0 + 10 * MS));
    assert_eq!(next(&simulator, T0 + 50 * MS), (true, T0 + 50 * MS));
    // 60 ms of simulated time without a new value: the contract does not hold.
    assert_eq!(next(&simulator, T0 + 60 * MS), (false, T0 + 60 * MS));
    out.set(&[0, 1, 0, 0, 1, 0, 0, 0, 0]).unwrap();
    assert_eq!(next(&simulator, T0 + 70 * MS), (true, T0 + 70 * MS));
    assert_eq!(cycle.report().held, 1);
}

#[test]
fn transforms_start_afresh_when_time_is_reset() {
    let t = TestDomain::new();
    let simulator = t.simulator(T0);
    let (mut teller, mut asker) = (t.component("teller"), t.component("asker"));
    let mut told = teller.tf_broadcaster().unwrap();
    let mut tf = asker.tf().unwrap();
    told.send_static("base", "laser", Transform::from_translation(0.5, 0.0, 0.0)).unwrap();
    for i in 0..=10 {
        told.send(
            "odom",
            "base",
            Time::from_nanoseconds(T0 + i * 10 * MS),
            Transform::from_translation(i as f64, 0.0, 0.0),
        )
        .unwrap();
    }
    tf.update().unwrap();
    simulator.set(Time::from_nanoseconds(T0 + 100 * MS), 0.0);
    // "Now" is the time of the simulator: the transforms told at its instants answer it.
    let now = asker.now().nanoseconds();
    assert_eq!(tf.at("odom", "laser", Time::from_nanoseconds(now)).unwrap().transform.translation[0], 10.5);

    // The simulation starts again, an hour before: what was known about the frames that
    // move belongs to a time that is gone. What never moves is still true.
    simulator.set(Time::from_nanoseconds(T0 - 3_600_000 * MS), 0.0);
    told.send("odom", "base", Time::from_nanoseconds(T0 - 3_600_000 * MS), Transform::from_translation(-7.0, 0.0, 0.0))
        .unwrap();
    tf.update().unwrap();
    let now = asker.now().nanoseconds();
    assert_eq!(tf.at("odom", "laser", Time::from_nanoseconds(now)).unwrap().transform.translation[0], -6.5);
    assert!(tf.at("odom", "base", Time::from_nanoseconds(T0 + 50 * MS)).is_err(), "the old time is not answered");
    assert_eq!(tf.latest("base", "laser").unwrap().transform.translation[0], 0.5);
    // Time that only passes forgets nothing.
    simulator.set(Time::from_nanoseconds(T0 - 3_600_000 * MS + 20 * MS), 0.0);
    tf.update().unwrap();
    assert!(tf.at("odom", "base", Time::from_nanoseconds(T0 - 3_600_000 * MS)).is_ok());
}

#[test]
fn a_step_is_told_once_when_the_time_starts_again() {
    let t = TestDomain::new();
    let component = t.component("node");
    let mut cycle = Cycle::for_component(&component, schedule(10)).unwrap();
    // One step: whether it was told the time started again.
    let mut step = || loop {
        match cycle.begin(&mut ()).unwrap() {
            Begin::Step(tick) => {
                cycle.end(&mut ());
                return tick.time_reset;
            }
            Begin::Held(_) | Begin::Rest | Begin::Transition(_) => {}
            Begin::Stop(stop) => panic!("{stop:?}"),
        }
    };
    // On the clock of the system: never, however many steps.
    assert_eq!([step(), step(), step()], [false; 3]);
    // A simulator takes over (ten times faster, so that cycles come): told once.
    let simulator =
        ClockDriver::claim(&t.domain(), ClockSource::Simulation, Time::from_nanoseconds(T0), 10.0).unwrap().unwrap();
    assert_eq!([step(), step(), step()], [true, false, false]);
    // Paused (a little ahead: an instant before the one the clock says would be a jump
    // back) and then going on, faster: time only passed, nothing to forget.
    let ahead = component.now() + crom::Duration::from_millis(50);
    simulator.set(ahead, 0.0);
    simulator.set(ahead, 20.0);
    assert_eq!([step(), step()], [false, false]);
    // Going on from a later instant (the simulator skipped ahead): time passed.
    simulator.set(component.now() + crom::Duration::from_millis(500), 10.0);
    assert!(!step());
    let epoch = component.time_epoch();
    // It starts again, an hour before: told once, and the epoch says it outside a step too.
    simulator.set(Time::from_nanoseconds(T0 - 3_600_000 * MS), 10.0);
    assert_eq!([step(), step()], [true, false]);
    assert_ne!(component.time_epoch(), epoch);
    // Nobody drives it any more: the system's again, told once.
    drop(simulator);
    assert_eq!([step(), step()], [true, false]);
}

#[test]
fn a_simulator_that_takes_over_makes_nobody_late() {
    // A simulator starts while the cycles run on the clock of the system, as Gazebo does when
    // its /clock appears (time from 0): the switch, there and back, is no late cycle.
    let t = TestDomain::new();
    let component = t.component("node");
    // Each step on the clock of the system starts at once: only a stall of a second is late.
    let mut cycle = Cycle::for_component(&component, schedule(1000)).unwrap();
    let mut step = || loop {
        match cycle.begin(&mut ()).unwrap() {
            Begin::Step(tick) => {
                cycle.end(&mut ());
                return (tick.now.nanoseconds(), tick.time_reset);
            }
            Begin::Held(_) | Begin::Rest | Begin::Transition(_) => {}
            Begin::Stop(stop) => panic!("{stop:?}"),
        }
    };
    let wall = step();
    assert!(wall.0 > T0 && !wall.1, "{wall:?}");
    // Its time stands still between the instants it gives: the machine makes nobody late.
    let simulator =
        ClockDriver::claim(&t.domain(), ClockSource::Simulation, Time::from_nanoseconds(0), 0.0).unwrap().unwrap();
    assert_eq!(step(), (0, true));
    for instant in 1..=3 {
        simulator.set(Time::from_nanoseconds(instant * 1000 * MS), 0.0);
        assert_eq!(step(), (instant * 1000 * MS, false));
    }
    drop(simulator);
    let back = step();
    assert!(back.0 > T0 && back.1, "{back:?}");
    let report = cycle.report();
    assert_eq!((report.steps, report.deadline_misses), (6, 0), "{report:?}");
}

#[test]
fn a_source_of_time_that_was_killed_is_not_obeyed_for_ever() {
    let t = TestDomain::new();
    // A page as a killed simulator leaves it: claimed, and nobody holding it.
    let simulator = t.simulator(T0);
    let page = std::fs::read(t.dir.join(".clock")).unwrap();
    drop(simulator);
    std::fs::write(t.dir.join(".clock"), page).unwrap();
    let clock = crom::Clock::of(&t.domain()).unwrap();
    assert_eq!((clock.source(), clock.now().nanoseconds()), (ClockSource::Simulation, T0));
    // The next component that starts gives the clock back to the system.
    let _component = t.component("node");
    assert_eq!(clock.source(), ClockSource::System);
    assert!(clock.now().nanoseconds() > T0 / 2 && clock.now().nanoseconds() != T0);
}

// What one run in lockstep leaves: who ran at which instant, in the order it happened,
// and what each published.
type Trace = Vec<(String, i64, u64)>;

// Three components in three threads, run in lockstep for `instants` steps of 5 ms. Each
// step reads what the others last published and publishes a number made from it, after
// pretending to work for a while that `jitter` makes different every time.
fn run_in_lockstep(instants: i64, jitter: u64) -> Trace {
    let t = TestDomain::new();
    let trace: Arc<Mutex<Trace>> = Arc::new(Mutex::new(Vec::new()));
    let done = Arc::new(AtomicBool::new(false));
    // Not in the order of their names, and with different periods.
    let parts = [("charlie", 10u64), ("alpha", 10), ("bravo", 20)];
    let ready = Arc::new(Barrier::new(parts.len() + 1));
    // The source of time is there before anybody runs: no cycle runs on its own.
    let mut lockstep = Lockstep::claim(&t.domain(), ClockSource::Replay, Time::from_nanoseconds(T0)).unwrap().unwrap();
    let threads: Vec<_> = parts
        .iter()
        .enumerate()
        .map(|(index, (name, period))| {
            let (name, period) = (name.to_string(), *period);
            let mut component = t.component(&name);
            let (trace, done, ready) = (trace.clone(), done.clone(), ready.clone());
            std::thread::spawn(move || {
                let options = Options { history: 16, ..Options::default() };
                let mut out = component.connect_out_bytes(&format!("/{name}"), TEXT, options).unwrap();
                let mut inputs: Vec<_> = ["alpha", "bravo", "charlie"]
                    .iter()
                    .filter(|other| **other != name)
                    .map(|other| component.connect_in_bytes(&format!("/{other}"), TEXT, Options::default()).unwrap())
                    .collect();
                let mut cycle = Cycle::for_component(&component, schedule(period)).unwrap();
                ready.wait();
                let mut state = index as u64 + 1;
                loop {
                    match cycle.begin(&mut ()).unwrap() {
                        Begin::Step(tick) => {
                            if done.load(Ordering::SeqCst) {
                                cycle.stop();
                                cycle.end(&mut ());
                                continue;
                            }
                            // What the others said last goes into what this one says.
                            for input in &mut inputs {
                                if let Some((bytes, info)) = input.latest().unwrap() {
                                    let said = u64::from_le_bytes(bytes[4..12].try_into().unwrap());
                                    state = state
                                        .wrapping_mul(31)
                                        .wrapping_add(said)
                                        .wrapping_add(info.stamp.nanoseconds() as u64);
                                }
                            }
                            std::thread::sleep(Duration::from_micros((state ^ jitter) % 700));
                            // A CDR message: its header, then the state (D-163).
                            out.set(&[&[0, 1, 0, 0][..], &state.to_le_bytes()].concat()).unwrap();
                            trace.lock().unwrap().push((name.clone(), tick.now.nanoseconds(), state));
                            cycle.end(&mut ());
                        }
                        Begin::Held(_) | Begin::Transition(_) | Begin::Rest => {}
                        Begin::Stop(_) => return cycle.report(),
                    }
                }
            })
        })
        .collect();
    ready.wait();
    let mut now = T0;
    for _ in 0..instants {
        lockstep.advance(Time::from_nanoseconds(now));
        let next = lockstep.run_due(&|| false).unwrap().map(Time::nanoseconds).expect("three components run cycles");
        assert!(next > now, "time only goes on");
        // Steps of 5 ms at most: instants at which nobody is due are instants too.
        now = next.min(now + 5 * MS);
    }
    done.store(true, Ordering::SeqCst);
    drop(lockstep);
    for thread in threads {
        thread.join().unwrap();
    }
    let trace = trace.lock().unwrap().clone();
    trace
}

#[test]
fn in_lockstep_the_same_run_gives_the_same_results_bit_by_bit() {
    let first = run_in_lockstep(60, 0x1234_5678);
    // The cycles of an instant run in the order of the names of their components,
    // whatever thread wakes first, and each at its own rate.
    let at = |instant: i64| {
        first.iter().filter(|(_, now, _)| *now == instant).map(|(n, _, _)| n.as_str()).collect::<Vec<_>>()
    };
    assert_eq!(at(T0), ["alpha", "bravo", "charlie"]);
    assert_eq!(at(T0 + 5 * MS), [] as [&str; 0]);
    assert_eq!(at(T0 + 10 * MS), ["alpha", "charlie"]);
    assert_eq!(at(T0 + 20 * MS), ["alpha", "bravo", "charlie"]);
    assert!(first.windows(2).all(|w| w[1].1 >= w[0].1), "time never goes back");
    let steps = |name: &str| first.iter().filter(|(n, _, _)| n == name).count();
    assert_eq!((steps("alpha"), steps("bravo"), steps("charlie")), (30, 15, 30));
    // Again, with the steps taking other times: what was computed is the same, to the bit.
    for jitter in [0u64, 0xdead_beef, 0x0f0f_0f0f_0f0f] {
        assert_eq!(run_in_lockstep(60, jitter), first, "with jitter {jitter:#x}");
    }
}

#[test]
fn lockstep_goes_on_without_who_is_not_there_and_gives_up_on_who_does_not_answer() {
    let t = TestDomain::new();
    // Nobody runs cycles: there is nobody to wait for.
    let mut lockstep = Lockstep::claim(&t.domain(), ClockSource::Replay, Time::from_nanoseconds(T0)).unwrap().unwrap();
    assert_eq!(lockstep.now().nanoseconds(), T0);
    assert_eq!(lockstep.run_due(&|| false).unwrap(), None);
    // One source at a time, and the system needs none.
    assert!(Lockstep::claim(&t.domain(), ClockSource::Simulation, Time::ZERO).unwrap().is_none());
    assert!(ClockDriver::claim(&t.domain(), ClockSource::Simulation, Time::ZERO, 0.0).unwrap().is_none());
    assert!(Lockstep::claim(&t.domain(), ClockSource::System, Time::ZERO).is_err());

    let (working, idle, slow) = (t.component("working"), t.component("idle"), t.component("slow"));
    let (tx, rx) = mpsc::channel();
    let block = Arc::new(AtomicBool::new(false));
    // The status page of the idle component, once its cycles exist.
    let idle_status = || {
        let found = crom_shm::scan_status(&t.domain().status_dir()).unwrap_or_default();
        found.into_iter().find(|(_, info)| info.name == "/idle").map(|(path, _)| path)
    };
    std::thread::scope(|scope| {
        // Whatever happens below, everybody is let go: a failure is a failure, not a
        // test that never ends. In the order they are dropped: last declared, first.
        let (mut lockstep, rx) = (lockstep, rx);
        let _free_everybody = crom::testing::defer(|| {
            block.store(true, Ordering::SeqCst);
            if let Some(path) = idle_status() {
                let _ = crom_shm::request(&path, crom::Transition::Shutdown as u64, Duration::from_secs(10));
            }
        });
        let running = scope.spawn(|| stepping(&working, 10, tx));
        // A component that is not active has no cycle due, and holds nobody back.
        let waiting = scope.spawn(|| {
            let mut cycle = Cycle::for_component(&idle, schedule(10).start_in(State::Inactive)).unwrap();
            // Asked for its next cycle, it waits: until it is told to shut down.
            let begun = cycle.begin(&mut ()).unwrap();
            assert!(matches!(begun, Begin::Stop(Stop::Finalized)), "{begun:?}");
        });
        let mut now = T0;
        let mut seen = Vec::new();
        while seen.len() < 5 {
            lockstep.advance(Time::from_nanoseconds(now));
            if let Some(next) = lockstep.run_due(&|| false).unwrap().map(Time::nanoseconds) {
                now = next;
            }
            seen.extend(rx.try_iter());
        }
        assert_eq!(seen[..5], [T0, T0 + 10 * MS, T0 + 20 * MS, T0 + 30 * MS, T0 + 40 * MS]);
        // (It may still be starting: its cycles are there when its status page is.)
        let begun = Instant::now();
        let path = loop {
            match idle_status() {
                Some(path) => break path,
                None => assert!(begun.elapsed() < Duration::from_secs(20), "the idle component never ran cycles"),
            }
            std::thread::sleep(Duration::from_millis(2));
        };
        crom_shm::request(&path, crom::Transition::Shutdown as u64, Duration::from_secs(20)).unwrap();
        waiting.join().unwrap();

        // A component whose step does not end: time cannot go on, and it is said who.
        lockstep.set_patience(Duration::from_millis(150));
        let stuck = scope.spawn(|| {
            let mut cycle = Cycle::for_component(&slow, schedule(10)).unwrap();
            let Begin::Step(_) = cycle.begin(&mut ()).unwrap() else { panic!("a step") };
            while !block.load(Ordering::SeqCst) {
                std::thread::sleep(Duration::from_millis(5));
            }
            cycle.end(&mut ());
        });
        lockstep.advance(Time::from_nanoseconds(now));
        let begun = Instant::now();
        let error = loop {
            match lockstep.run_due(&|| false) {
                Ok(_) => assert!(begun.elapsed() < Duration::from_secs(5), "the stuck component was never due"),
                Err(e) => break e,
            }
        };
        assert!(matches!(&error, Error::Unanswered { name, .. } if name == "/slow"), "{error}");
        assert!(error.to_string().contains("lockstep cannot go on"), "{error}");
        // Told to stop, the source does not wait for anybody.
        assert_eq!(lockstep.run_due(&|| true).unwrap(), None);
        // The source leaves: everybody goes on by the clock of the system.
        drop(lockstep);
        block.store(true, Ordering::SeqCst);
        stuck.join().unwrap();
        // (What was still to be read of the time in lockstep comes first.)
        let after = steps_within(&rx, Duration::from_millis(100));
        let wall: Vec<i64> = after.iter().copied().filter(|now| (now - T0).abs() > 1000 * MS).collect();
        assert!(wall.len() >= 3 && after.len() - wall.len() <= 2, "{after:?}");
        drop(rx);
        running.join().unwrap();
    });
}

#[test]
fn a_sequence_of_components_goes_by_the_clock_of_the_domain_and_takes_its_turn() {
    let t = TestDomain::new();
    let lockstep = Lockstep::claim(&t.domain(), ClockSource::Simulation, Time::from_nanoseconds(T0)).unwrap().unwrap();
    let (first, second, alone) = (t.component("first"), t.component("second"), t.component("alone"));
    let seen: Mutex<Vec<(&str, i64)>> = Mutex::new(Vec::new());
    let done = AtomicBool::new(false);
    std::thread::scope(|scope| {
        // Whatever happens below, everybody is let go: first told to end, then left to
        // run by the clock of the system, where they see it.
        let mut lockstep = lockstep;
        let _let_go = crom::testing::defer(|| done.store(true, Ordering::SeqCst));
        // Two components in one thread, one after the other, and another on its own.
        let sequence = scope.spawn(|| {
            let mut sequence = crom::Sequence::new();
            for (name, component) in [("first", &first), ("second", &second)] {
                let (seen, done) = (&seen, &done);
                sequence
                    .add(component, (), move |ctx, _| {
                        if done.load(Ordering::SeqCst) {
                            ctx.stop();
                        } else {
                            seen.lock().unwrap().push((name, ctx.now().nanoseconds()));
                        }
                        Ok(())
                    })
                    .unwrap();
            }
            sequence.run(schedule(10)).unwrap()
        });
        let single = scope.spawn(|| {
            let mut cycle = Cycle::for_component(&alone, schedule(20)).unwrap();
            loop {
                match cycle.begin(&mut ()).unwrap() {
                    Begin::Step(tick) => {
                        if done.load(Ordering::SeqCst) {
                            cycle.stop();
                        } else {
                            seen.lock().unwrap().push(("alone", tick.now.nanoseconds()));
                        }
                        cycle.end(&mut ());
                    }
                    Begin::Stop(_) => return,
                    _ => {}
                }
            }
        });
        // Until the three are there, nobody is asked to run.
        let begun = Instant::now();
        while crom_shm::scan_status(&t.domain().status_dir()).map_or(0, |found| found.len()) < 3 {
            assert!(begun.elapsed() < Duration::from_secs(20), "the components never ran cycles");
            std::thread::sleep(Duration::from_millis(2));
        }
        let mut now = T0;
        for _ in 0..5 {
            lockstep.advance(Time::from_nanoseconds(now));
            now = lockstep.run_due(&|| false).unwrap().map(Time::nanoseconds).expect("somebody runs cycles");
        }
        // Each instant: the component on its own (its name comes first), then the
        // sequence, whose two components run in their order; at the rate of each.
        let expected = [
            ("alone", T0),
            ("first", T0),
            ("second", T0),
            ("first", T0 + 10 * MS),
            ("second", T0 + 10 * MS),
            ("alone", T0 + 20 * MS),
            ("first", T0 + 20 * MS),
            ("second", T0 + 20 * MS),
            ("first", T0 + 30 * MS),
            ("second", T0 + 30 * MS),
            ("alone", T0 + 40 * MS),
            ("first", T0 + 40 * MS),
            ("second", T0 + 40 * MS),
        ];
        assert_eq!(*seen.lock().unwrap(), expected);
        done.store(true, Ordering::SeqCst);
        drop(lockstep);
        let report = sequence.join().unwrap();
        single.join().unwrap();
        assert_eq!(report.stages.len(), 2);
        assert!(report.stages.iter().all(|(_, stage)| stage.steps >= 5), "{report:?}");
    });
}

#[test]
fn a_stage_keeps_a_rate_of_its_own_on_the_clock_of_the_domain() {
    let t = TestDomain::new();
    let lockstep = Lockstep::claim(&t.domain(), ClockSource::Simulation, Time::from_nanoseconds(T0)).unwrap().unwrap();
    let (every_cycle, third, uneven) = (t.component("a_every"), t.component("b_third"), t.component("c_uneven"));
    let seen: Mutex<Vec<(&str, i64)>> = Mutex::new(Vec::new());
    let done = AtomicBool::new(false);
    std::thread::scope(|scope| {
        let mut lockstep = lockstep;
        let _let_go = crom::testing::defer(|| done.store(true, Ordering::SeqCst));
        let sequence = scope.spawn(|| {
            let mut sequence = crom::Sequence::new();
            let stages = [("every", &every_cycle, 10), ("third", &third, 30), ("uneven", &uneven, 25)];
            for (name, component, period_ms) in stages {
                let (seen, done) = (&seen, &done);
                sequence
                    .add(component, (), move |ctx, _| {
                        if done.load(Ordering::SeqCst) {
                            ctx.stop();
                        } else {
                            seen.lock().unwrap().push((name, ctx.now().nanoseconds()));
                        }
                        Ok(())
                    })
                    .unwrap()
                    .every(Duration::from_millis(period_ms));
            }
            sequence.run(schedule(10)).unwrap()
        });
        let begun = Instant::now();
        while crom_shm::scan_status(&t.domain().status_dir()).map_or(0, |found| found.len()) < 3 {
            assert!(begun.elapsed() < Duration::from_secs(20), "the components never ran cycles");
            std::thread::sleep(Duration::from_millis(2));
        }
        let mut now = T0;
        for _ in 0..8 {
            lockstep.advance(Time::from_nanoseconds(now));
            now = lockstep.run_due(&|| false).unwrap().map(Time::nanoseconds).expect("somebody runs cycles");
        }
        // Simulated time: the same instants every time, whatever the machine is doing.
        let of = |name: &str| -> Vec<i64> {
            seen.lock().unwrap().iter().filter(|(who, _)| *who == name).map(|(_, at)| (at - T0) / MS).collect()
        };
        assert_eq!(of("every"), [0, 10, 20, 30, 40, 50, 60, 70]);
        assert_eq!(of("third"), [0, 30, 60]);
        // Every 25 ms, in the first cycle at or after each instant: 0, 30 (for 25), 50, 80 (for 75).
        assert_eq!(of("uneven"), [0, 30, 50]);
        done.store(true, Ordering::SeqCst);
        drop(lockstep);
        let report = sequence.join().unwrap();
        assert_eq!(report.stages.len(), 3);
        assert!(report.stages.iter().all(|(_, stage)| stage.skipped == 0 && stage.held == 0), "{report:?}");
    });
}

#[test]
fn the_age_of_a_value_is_counted_by_the_clock_of_the_domain() {
    // A simulator holds time still at T0, far from the wall clock: what was written at T0
    // is that old by the simulator, whatever the system says (the bindings measured it with
    // the system's clock, which made get_fresh disagree with the freshness contracts).
    let t = TestDomain::new();
    let simulator = t.simulator(T0);
    let mut writer = t.component("writer");
    let mut reader = t.component("reader");
    let mut out = writer.connect_out_bytes("/data", TEXT, Options::default()).unwrap();
    let mut typed = reader.connect_in_bytes("/data", TEXT, Options::default()).unwrap();
    assert_eq!(typed.age(), None, "nothing taken yet");
    out.set(&[0, 1, 0, 0, 2, 0, 0, 0, b'a', 0]).unwrap();
    assert!(typed.take().unwrap().is_some());
    assert_eq!(typed.age(), Some(Duration::ZERO));
    simulator.set(Time::from_nanoseconds(T0 + 2_000 * MS), 0.0);
    assert_eq!(typed.age(), Some(Duration::from_secs(2)));
    // Back before the stamp: stamped ahead, its age cannot be told (D-166), never zero.
    simulator.set(Time::from_nanoseconds(T0 - MS), 0.0);
    assert_eq!(typed.age(), None);
    assert!(!typed.fresh(Duration::from_secs(10)));
}

#[test]
fn in_real_time_inputs_find_writers_that_come_later_whatever_drives_the_clock() {
    // A sequence in real time looks for new writers only between cycles. That must happen
    // also when a simulator or a recording drives the clock, whether there is room in the
    // wait (pace 1) or hardly any (pace 50: the cycles are back to back on the wall).
    for pace in [1.0, 50.0] {
        let t = TestDomain::new();
        let _simulator = ClockDriver::claim(&t.domain(), ClockSource::Simulation, Time::from_nanoseconds(T0), pace)
            .unwrap()
            .unwrap();
        let (mut writer, mut reader) = (t.component("writer"), t.component("reader"));
        let mut input = reader.connect_in_bytes("/data", TEXT, Options::default()).unwrap();
        input.set_max_age(Some(Duration::from_millis(500)));
        let fresh = AtomicU32::new(0);
        let done = AtomicBool::new(false);
        std::thread::scope(|scope| {
            // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
            let _stop_on_exit = crom_shm::guard::defer(|| done.store(true, Ordering::SeqCst));
            scope.spawn(|| {
                // After the sequence is running: a writer it has to find.
                std::thread::sleep(Duration::from_millis(300));
                let mut out = writer.connect_out_bytes("/data", TEXT, Options::default()).unwrap();
                while !done.load(Ordering::SeqCst) {
                    out.set(&[0, 1, 0, 0, 1, 0, 0, 0, 0]).unwrap();
                    std::thread::sleep(Duration::from_millis(2));
                }
            });
            let mut sequence = crom::Sequence::new();
            sequence
                .add(&reader, (&mut input,), |ctx, _| {
                    if fresh.fetch_add(1, Ordering::SeqCst) >= 20 {
                        ctx.stop();
                    }
                    Ok(())
                })
                .unwrap();
            let begun = Instant::now();
            // A bound on the wall, so a blind input fails here instead of running for ever.
            let cycles = (4.0 * 1000.0 / 10.0 * pace) as u64;
            let report = sequence.run(schedule(10).realtime(crom::Realtime::IfPermitted).max_cycles(cycles)).unwrap();
            done.store(true, Ordering::SeqCst);
            assert!(
                fresh.load(Ordering::SeqCst) > 20,
                "pace {pace}: blind input after {:?}: {report:?}",
                begun.elapsed()
            );
        });
    }
}

#[test]
fn a_pin_is_read_one_way_and_written_back_the_same() {
    use crom::clock::Pin;
    for (text, pin) in [
        ("system", Pin::System),
        ("sim\n", Pin::Sim),
        ("gazebo", Pin::Gazebo("default".into())),
        ("gazebo small_house\n", Pin::Gazebo("small_house".into())),
        ("gazebo:_w2", Pin::Gazebo("_w2".into())),
    ] {
        let read = Pin::parse(text).unwrap();
        assert_eq!(read, pin, "{text}");
        assert_eq!(Pin::parse(&read.to_string()).unwrap(), pin, "written back");
    }
    for bad in ["", "auto", "gazebos", "gazebo:", "gazebo 2w", "gazebo a/b", "gazebo a b", "System"] {
        assert!(matches!(Pin::parse(bad), Err(Error::Argument(_))), "{bad:?}");
    }
    assert!(Pin::valid_world("default") && !Pin::valid_world("") && !Pin::valid_world("2w"));
}

#[test]
fn a_pin_needs_the_daemon_and_lasts_in_its_file() {
    use crom::clock::{pin, pinned, unpin, Pin};
    let t = TestDomain::new();
    let domain = t.domain();
    domain.ensure_private().unwrap();
    let refused = pin(&domain, &Pin::Sim).unwrap_err();
    assert!(matches!(refused, Error::Unanswered { .. }) && refused.to_string().contains("no cromd"), "{refused}");
    assert_eq!(pinned(&domain), None);
    let lock = crom_shm::FileLock::try_acquire(&domain.daemon_lock()).unwrap().unwrap();
    pin(&domain, &Pin::Gazebo("warehouse".into())).unwrap();
    assert_eq!(pinned(&domain), Some(Pin::Gazebo("warehouse".into())));
    pin(&domain, &Pin::System).unwrap();
    assert_eq!(pinned(&domain), Some(Pin::System), "a pin replaces the one before");
    unpin(&domain).unwrap();
    assert_eq!(pinned(&domain), None);
    unpin(&domain).unwrap();
    // A file nobody can read as a pin is no pin.
    std::fs::write(domain.daemon_clock_pin(), "nonsense\n").unwrap();
    assert_eq!(pinned(&domain), None);
    drop(lock);
    let _ = std::fs::remove_dir_all(&t.dir);
}

#[test]
fn the_time_starts_again_unless_a_source_holds_it_or_a_seal_forbids_it() {
    let t = TestDomain::new();
    let domain = t.domain();
    domain.ensure_private().unwrap();
    let first = crom::clock::restart(&domain).unwrap();
    assert!(first.after > first.before, "{first:?}");
    let second = crom::clock::restart(&domain).unwrap();
    assert_eq!(second.before, first.after);
    // Held by a simulator: its time, not restarted here.
    let held = ClockDriver::claim(&domain, ClockSource::Simulation, Time::from_nanoseconds(T0), 0.0).unwrap().unwrap();
    let e = crom::clock::restart(&domain).unwrap_err();
    assert!(matches!(e, Error::Parameter { .. }) && e.to_string().contains("held by its source"), "{e}");
    drop(held);
    assert!(crom::clock::restart(&domain).is_ok(), "free again");
    // Sealed without faults: refused; with them: done.
    let mut seal = crom::sealed::Sealed::default();
    crom::sealed::seal(&domain, &seal, crom::sealed::ANY_MACHINE).unwrap();
    assert!(matches!(crom::clock::restart(&domain), Err(Error::Closed { .. })));
    seal.faults = true;
    crom::sealed::seal(&domain, &seal, crom::sealed::ANY_MACHINE).unwrap();
    assert!(crom::clock::restart(&domain).is_ok());
    let _ = std::fs::remove_dir_all(&t.dir);
}

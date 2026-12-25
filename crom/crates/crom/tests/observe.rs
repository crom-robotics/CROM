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

//! Other components and topics seen from a program, and asked things without waiting
//! (D-123).

use crom::manage::{AskedOutcome, Refused};
use crom::modes::ModeHow;
use crom::observe::{component, TopicWatch};
use crom::{Component, Domain, ParamValue, Schedule, State, Transition};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-observe-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.dir).unwrap()
    }

    // With the installed interfaces: parameters are served with those of rcl_interfaces.
    fn component(&self, name: &str) -> Component {
        Component::builder(name).domain(self.domain()).build().unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn eventually<R>(what: &str, mut f: impl FnMut() -> Option<R>) -> R {
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        if let Some(r) = f() {
            return r;
        }
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(10));
    }
}

#[test]
fn a_component_is_seen_with_its_cycles_and_a_missing_one_says_so() {
    let t = TestDomain::new();
    let stop = Arc::new(AtomicBool::new(false));
    let mut c = t.component("pilot");
    let stopping = stop.clone();
    let pilot = std::thread::spawn(move || {
        let _ = c.run(Schedule::hz(50.0).handle_signals(false), (), |ctx, _| {
            if stopping.load(Ordering::SeqCst) {
                ctx.stop();
            }
            Ok(())
        });
    });
    let domain = t.domain();
    let seen = eventually("the pilot", || component(&domain, "/pilot").ok().filter(|v| v.state == Some(State::Active)));
    assert_eq!((seen.node.as_str(), seen.pid), ("/pilot", std::process::id()));
    assert_eq!(seen.cycles.len(), 1, "{:?}", seen.cycles);
    assert_eq!(seen.cycles[0].name, "/pilot");
    assert_eq!(seen.cycles[0].status.period_ns, 20_000_000);
    assert!(seen.cause.is_empty() && seen.stuck.is_none());
    assert!(matches!(component(&domain, "/nobody"), Err(Refused::NotRunning(_))));
    stop.store(true, Ordering::SeqCst);
    pilot.join().unwrap();
}

#[test]
fn a_topic_is_measured_without_subscribing() {
    let t = TestDomain::new();
    let stop = Arc::new(AtomicBool::new(false));
    let mut c = t.component("talker");
    let mut out = c.connect_out::<crom::testing::msg::StdString>("/chatter").unwrap();
    let stopping = stop.clone();
    let talker = std::thread::spawn(move || {
        let _ = c.run(Schedule::hz(100.0).handle_signals(false), &mut out, |ctx, out| {
            out.set(&crom::testing::msg::StdString::new(format!("hello {}", ctx.number())))?;
            if stopping.load(Ordering::SeqCst) {
                ctx.stop();
            }
            Ok(())
        });
    });
    let mut waiting = TopicWatch::new(&t.domain(), "/chatter").unwrap();
    eventually("a message", || Some(waiting.look()).filter(|v| v.size.is_some()));
    // A new watch: at its first look, no rate yet.
    let mut watch = TopicWatch::new(&t.domain(), "/chatter").unwrap();
    let first = watch.look();
    assert_eq!((first.writers, first.hz), (1, None), "no rate at the first look");
    std::thread::sleep(Duration::from_millis(500));
    let second = watch.look();
    let hz = second.hz.unwrap();
    assert!((60.0..140.0).contains(&hz), "{hz}");
    assert!(second.age.unwrap() < Duration::from_millis(200), "{:?}", second.age);
    assert!(second.memory > 0);
    // A topic nobody writes: nothing, and no rate.
    let mut empty = TopicWatch::new(&t.domain(), "/silence").unwrap();
    empty.look();
    let quiet = empty.look();
    assert_eq!((quiet.writers, quiet.size, quiet.age), (0, None, None));
    assert!(TopicWatch::new(&t.domain(), "chatter").is_err(), "not a full name");
    stop.store(true, Ordering::SeqCst);
    talker.join().unwrap();
}

#[test]
fn other_components_are_asked_without_waiting() {
    let t = TestDomain::new();
    let speed = Arc::new(Mutex::new(0.0));
    let mut c = t.component("pilot");
    let seen = speed.clone();
    let pilot = std::thread::spawn(move || {
        let limits = crom::ParamOptions::new().range(0.0, 2.0);
        let mut max_speed = c.param_with("max_speed", 1.0, limits).unwrap();
        let _ = c.run(Schedule::hz(50.0).handle_signals(false), (), |_, _| {
            *seen.lock().unwrap() = *max_speed.get();
            Ok(())
        });
    });
    let domain = t.domain();
    eventually("the pilot", || component(&domain, "/pilot").ok().filter(|v| v.state == Some(State::Active)));
    let mut me = t.component("manager");
    let manager = crom::manage::Manager::new(&domain, Duration::from_secs(3)).unwrap();
    // Parameters, judged by the pilot: one it takes, one out of its range.
    let fine = manager.set_parameters("/pilot", &[("max_speed", ParamValue::Double(0.5))]);
    assert_eq!(fine.wait(Duration::from_secs(5)).unwrap(), AskedOutcome::Done);
    eventually("max_speed 0.5", || (*speed.lock().unwrap() == 0.5).then_some(()));
    let wrong = manager.set_parameters("/pilot", &[("max_speed", ParamValue::Double(9.0))]);
    match wrong.wait(Duration::from_secs(5)).unwrap() {
        AskedOutcome::NotDone { how: ModeHow::Failed, why } => assert!(why.contains("/pilot"), "{why}"),
        other => panic!("{other:?}"),
    }
    // A transition, then one it cannot make from there, then to nobody.
    let down = manager.transition("/pilot", Transition::Deactivate);
    assert_eq!(down.wait(Duration::from_secs(5)).unwrap(), AskedOutcome::Done);
    assert_eq!(component(&domain, "/pilot").unwrap().state, Some(State::Inactive));
    let again = manager.transition("/pilot", Transition::Deactivate);
    assert!(matches!(again.wait(Duration::from_secs(5)).unwrap(), AskedOutcome::NotDone { how: ModeHow::Failed, .. }));
    let nobody = manager.transition("/nobody", Transition::Activate);
    match nobody.wait(Duration::from_secs(5)).unwrap() {
        AskedOutcome::NotDone { how: ModeHow::Failed, why } => assert!(why.contains("/nobody"), "{why}"),
        other => panic!("{other:?}"),
    }
    // From a step: asked and looked at without waiting; waiting there is refused.
    let up = manager.transition("/pilot", Transition::Activate);
    let refused = me.run(Schedule::hz(50.0).handle_signals(false).max_cycles(1), (), |_, _| {
        assert!(matches!(up.wait(Duration::from_secs(1)), Err(crom::Error::WouldBlock { .. })));
        let _ = up.outcome();
        Ok(())
    });
    assert!(refused.is_ok(), "{refused:?}");
    assert_eq!(up.wait(Duration::from_secs(5)).unwrap(), AskedOutcome::Done);
    // A request dropped before its answer: nothing is kept for it.
    drop(manager.transition("/pilot", Transition::Deactivate));
    let _ = crom::manage::transition(&domain, "/pilot", Transition::Shutdown, Duration::from_secs(3));
    pilot.join().unwrap();
}

#[test]
fn the_parameters_of_a_follower_whose_cycles_are_all_stages_are_served_by_its_leader() {
    // A follower with no main cycle (all its cycles are stages of a loop, with a name) has
    // nobody of its own to answer: who leads its life cycle does, between cycles, and its
    // stages see the new value from their next step.
    let t = TestDomain::new();
    let speed = Arc::new(Mutex::new(0.0));
    let system = t.component("system");
    let mut motor = t.component("motor");
    motor.follow(&system).unwrap();
    let seen = speed.clone();
    let running = std::thread::spawn(move || {
        let limits = crom::ParamOptions::new().range(0.0, 2.0);
        let mut max_speed = motor.param_with("max_speed", 1.0, limits).unwrap();
        let mut rt = crom::Chain::new("rt", Schedule::hz(200.0).handle_signals(false));
        rt.add(&motor, (), move |_, ()| {
            *seen.lock().unwrap() = *max_speed.get();
            Ok(())
        })
        .unwrap()
        .cycle("rt");
        let _ = crom::run(&[&system], vec![], vec![rt]);
    });
    let domain = t.domain();
    eventually("the motor", || component(&domain, "/motor:rt").ok().filter(|v| v.state == Some(State::Active)));
    eventually("its speed", || (*speed.lock().unwrap() == 1.0).then_some(()));
    let manager = crom::manage::Manager::new(&domain, Duration::from_secs(3)).unwrap();
    let fine = manager.set_parameters("/motor", &[("max_speed", ParamValue::Double(0.5))]);
    assert_eq!(fine.wait(Duration::from_secs(5)).unwrap(), AskedOutcome::Done);
    eventually("max_speed 0.5", || (*speed.lock().unwrap() == 0.5).then_some(()));
    // Judged by the motor as always: out of its range, refused, and nothing changes.
    let wrong = manager.set_parameters("/motor", &[("max_speed", ParamValue::Double(9.0))]);
    match wrong.wait(Duration::from_secs(5)).unwrap() {
        AskedOutcome::NotDone { how: ModeHow::Failed, why } => assert!(why.contains("/motor"), "{why}"),
        other => panic!("{other:?}"),
    }
    assert_eq!(*speed.lock().unwrap(), 0.5);
    // Also while the group is not active: that is when a configuration is changed.
    let down = manager.transition("/system", Transition::Deactivate);
    assert_eq!(down.wait(Duration::from_secs(5)).unwrap(), AskedOutcome::Done);
    let inactive = manager.set_parameters("/motor", &[("max_speed", ParamValue::Double(0.7))]);
    assert_eq!(inactive.wait(Duration::from_secs(5)).unwrap(), AskedOutcome::Done);
    let up = manager.transition("/system", Transition::Activate);
    assert_eq!(up.wait(Duration::from_secs(5)).unwrap(), AskedOutcome::Done);
    eventually("max_speed 0.7", || (*speed.lock().unwrap() == 0.7).then_some(()));
    let _ = crom::manage::transition(&domain, "/system", Transition::Shutdown, Duration::from_secs(3));
    running.join().unwrap();
}

// A manager that is given no time, a request out of time, a server that never answers and
// one that answers less than it was asked: each is said, none is taken for done.
// Verifies SR-34, SR-35.
#[test]
fn what_does_not_answer_or_answers_less_is_said_not_taken_for_done() {
    let t = TestDomain::new();
    let domain = t.domain();
    assert!(matches!(crom::manage::Manager::new(&domain, Duration::ZERO), Err(crom::Error::Argument(_))));
    let past = Instant::now();
    match crom::manage::bring_up(&domain, "/nobody", past, crom::manage::Unmanaged::IsError) {
        Err(Refused::NotUp(_, why)) => assert_eq!(why, "was not at work in time"),
        other => panic!("{other:?}"),
    }
    // A live page that says nothing of a life cycle: up for whoever takes that as up, an
    // error for whoever needs to know.
    std::fs::create_dir_all(domain.status_dir()).unwrap();
    let page = crom_shm::StatusWriter::create(&domain.status_dir(), "/plain").unwrap();
    let later = Instant::now() + Duration::from_secs(2);
    assert_eq!(crom::manage::bring_up(&domain, "/plain", later, crom::manage::Unmanaged::IsUp), Ok(()));
    match crom::manage::bring_up(&domain, "/plain", later, crom::manage::Unmanaged::IsError) {
        Err(Refused::NotUp(_, why)) => assert_eq!(why, "does not say where it is in its life cycle"),
        other => panic!("{other:?}"),
    }
    drop(page);
    // Two servers of parameters: /mute looks at what it is asked and never answers, /liar
    // answers with no results.
    let stop = Arc::new(AtomicBool::new(false));
    let servers: Vec<_> = [("mute", "get_parameters", "GetParameters"), ("liar", "set_parameters", "SetParameters")]
        .into_iter()
        .map(|(node, name, kind)| {
            let mut c = t.component(node);
            let stop = stop.clone();
            std::thread::spawn(move || {
                let options = crom::Options::default();
                let mut server =
                    c.serve_bytes(&format!("/{node}/{name}"), &format!("rcl_interfaces/srv/{kind}"), options).unwrap();
                while !stop.load(Ordering::SeqCst) {
                    // Looking is what makes a server there for a client that comes (D-171).
                    if let Some((_, ticket)) = server.take().unwrap() {
                        if node == "liar" {
                            // An empty answer: a sequence of no results.
                            server.reply(ticket, &[0, 1, 0, 0, 0, 0, 0, 0]).unwrap();
                        }
                    }
                    std::thread::sleep(Duration::from_millis(5));
                }
            })
        })
        .collect();
    let mut me = t.component("asker");
    let quiet = crom::manage::get_parameter(&mut me, "/mute", "x", Duration::from_millis(300));
    assert!(quiet.as_ref().is_err_and(|e| e.contains("did not answer")), "{quiet:?}");
    let short =
        crom::manage::set_parameters(&mut me, "/liar", &[("x", ParamValue::Integer(1))], Duration::from_secs(5));
    assert_eq!(short, Err("/liar did not say whether it changed all of them".to_string()));
    // Asked through a manager, and waited for too little: not answered, and not done.
    let manager = crom::manage::Manager::new(&domain, Duration::from_secs(3)).unwrap();
    let asked = manager.set_parameters("/mute", &[("x", ParamValue::Integer(1))]);
    assert!(matches!(asked.wait(Duration::from_millis(50)), Err(crom::Error::Unanswered { .. })));
    stop.store(true, Ordering::SeqCst);
    for s in servers {
        s.join().unwrap();
    }
}

// A change of mode taken by a daemon that never answers, then goes: waiting gives up in
// its time, and what was asked is told that no daemon will take it.
// Verifies SR-33, SR-34.
#[test]
fn a_change_whose_daemon_does_not_answer_or_goes_is_told_so() {
    let t = TestDomain::new();
    let domain = t.domain();
    crom::DomainTable::write(&crom::modes::Table::decode("mode\tnormal\nmode\tsafe\n").unwrap(), &domain).unwrap();
    // A daemon as the others see it: it holds the lock of the domain, and answers nothing.
    std::fs::create_dir_all(domain.daemon_lock().parent().unwrap()).unwrap();
    let daemon = crom_shm::FileLock::try_acquire(&domain.daemon_lock()).unwrap().unwrap();
    let c = t.component("pilot");
    let modes = c.modes().unwrap();
    let asked = modes.set("safe");
    assert!(
        matches!(asked.wait(Duration::from_millis(50)), Err(crom::Error::Mode(why)) if why == "no answer in 50 ms")
    );
    // Another while the first is followed, and one let go at once: neither disturbs it.
    let second = modes.set("normal");
    drop(modes.set("safe"));
    assert!(second.outcome().unwrap().is_none());
    let quick = crom::modes::set_and_wait(&domain, None, "safe", "test", Some(Duration::from_millis(100)));
    assert_eq!(quick, Err("safe: not reached in 100 ms".to_string()));
    // The daemon goes while one waits, and while a request is followed.
    let gone = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(150));
        drop(daemon);
    });
    let waited = crom::modes::set_and_wait(&domain, None, "safe", "test", Some(Duration::from_secs(5)));
    assert!(waited.as_ref().is_err_and(|e| e.contains("no daemon to take it")), "{waited:?}");
    gone.join().unwrap();
    match asked.wait(Duration::from_secs(5)) {
        Err(crom::Error::Mode(why)) => assert!(why.contains("no daemon to take it"), "{why}"),
        other => panic!("{other:?}"),
    }
}

// D-151: a step that watches the system asks in one cycle and looks in another.
#[test]
fn a_view_of_the_system_is_asked_in_a_step_and_looked_at_in_a_later_one() {
    let t = TestDomain::new();
    let domain = t.domain();
    let mut me = t.component("watcher");
    let manager = crom::manage::Manager::new(&domain, Duration::from_secs(3)).unwrap();
    // What makes no sense is refused at once.
    for (what, argument) in [("nothing", None), ("graph", Some("/x")), ("topic info", None)] {
        assert!(matches!(manager.system_view(what, argument), Err(crom::Error::Argument(_))), "{what}");
    }
    let (mut asked, mut told, mut cycles) = (None, Vec::new(), 0u32);
    me.run(Schedule::hz(200.0).handle_signals(false).max_cycles(2000), (), |ctx, _| {
        cycles += 1;
        match &asked {
            None => asked = Some(manager.system_view("ps", None)?),
            Some(request) => {
                if let Some(outcome) = crom::manage::Asked::outcome(request) {
                    told.push(outcome);
                    asked = None;
                }
            }
        }
        if told.len() == 3 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    assert_eq!(told.len(), 3, "in {cycles} cycles");
    for outcome in told {
        match outcome {
            AskedOutcome::Told(json) => assert!(json.contains("/watcher"), "{json}"),
            other => panic!("{other:?}"),
        }
    }
    // One that fails says why.
    let failed = manager.system_view("lifecycle get", Some("/nobody")).unwrap();
    match failed.wait(Duration::from_secs(5)).unwrap() {
        AskedOutcome::NotDone { how: ModeHow::Failed, why } => assert!(why.contains("/nobody"), "{why}"),
        other => panic!("{other:?}"),
    }
}

// D-149: every parameter of a node with its value and what it says of it, asked by a
// manager (it needs a component to ask with); alone, refused with the way to ask.
#[test]
fn the_parameters_of_a_node_are_described_with_their_values_through_a_manager() {
    let t = TestDomain::new();
    let domain = t.domain();
    let stop = Arc::new(AtomicBool::new(false));
    let stopping = stop.clone();
    let mut motor = t.component("motor");
    let running = std::thread::spawn(move || {
        let limits = crom::ParamOptions::new().range(0.0, 2.0).description("how fast at most");
        let _speed = motor.param_with("max_speed", 1.5, limits).unwrap();
        let _name = motor.param("label", "left".to_string()).unwrap();
        let _ = motor.run(Schedule::hz(100.0).handle_signals(false), (), move |ctx, ()| {
            if stopping.load(Ordering::SeqCst) {
                ctx.stop();
            }
            Ok(())
        });
    });
    eventually("the motor", || component(&domain, "/motor").ok().filter(|v| v.state == Some(State::Active)));
    let alone = crom::system::answer(&domain, "param describe", Some("/motor")).unwrap_err();
    assert!(alone.contains("through a Manager"), "{alone}");
    assert!(crom::system::asks_component("param describe") && !crom::system::asks_component("ps"));
    let manager = crom::manage::Manager::new(&domain, Duration::from_secs(3)).unwrap();
    let asked = manager.system_view("param describe", Some("motor")).unwrap();
    let json = match asked.wait(Duration::from_secs(10)).unwrap() {
        AskedOutcome::Told(json) => json,
        other => panic!("{other:?}"),
    };
    let v = crom::system::json::parse(&json).unwrap();
    assert_eq!(v.get("node").and_then(|n| n.as_str()), Some("/motor"));
    let params = v.get("parameters").and_then(|p| p.as_list()).unwrap();
    let speed = params.iter().find(|p| p.get("name").and_then(|n| n.as_str()) == Some("max_speed")).unwrap();
    assert_eq!(speed.get("type").and_then(|n| n.as_str()), Some("double"), "{json}");
    assert_eq!(speed.get("value").and_then(|n| n.as_str()), Some("1.5"), "{json}");
    assert_eq!(speed.get("description").and_then(|n| n.as_str()), Some("how fast at most"), "{json}");
    assert_eq!(speed.get("read_only"), Some(&crom::system::json::Value::Bool(false)));
    let range: Vec<f64> =
        speed.get("range").and_then(|r| r.as_list()).unwrap().iter().filter_map(|x| x.as_f64()).collect();
    assert_eq!(range, vec![0.0, 2.0]);
    let label = params.iter().find(|p| p.get("name").and_then(|n| n.as_str()) == Some("label")).unwrap();
    assert_eq!(
        (label.get("type").and_then(|n| n.as_str()), label.get("value").and_then(|n| n.as_str())),
        (Some("string"), Some("left"))
    );
    assert_eq!(label.get("range"), Some(&crom::system::json::Value::Null));
    // Nobody there: said, not taken for an empty list.
    let nobody = manager.system_view("param describe", Some("/nobody")).unwrap();
    match nobody.wait(Duration::from_secs(10)).unwrap() {
        AskedOutcome::NotDone { how: ModeHow::Failed, why } => assert!(why.contains("/nobody"), "{why}"),
        other => panic!("{other:?}"),
    }
    stop.store(true, Ordering::SeqCst);
    running.join().unwrap();
}

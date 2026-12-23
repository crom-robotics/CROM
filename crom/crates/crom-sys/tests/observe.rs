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

//! Other components and topics from C, and asked things without waiting (D-123).

use crom_c::*;
use std::ffi::{CStr, CString};
use std::path::PathBuf;
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

struct TestDir(PathBuf);

impl TestDir {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-sys-observe-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDir(dir)
    }

    fn c_component(&self, name: &str) -> *mut crom_component_t {
        let (name, dir) = (c(name), c(self.0.to_str().unwrap()));
        let mut component = null_mut();
        let status = unsafe { crom_component_create_in(name.as_ptr(), null(), 5, dir.as_ptr(), &mut component) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        component
    }

    // A component of Rust run in a thread at 50 Hz with a parameter max_speed (0 to 2) and
    // an output /speed, until told to stop.
    fn pilot(&self, stop: Arc<AtomicBool>, speed: Arc<Mutex<f64>>) -> std::thread::JoinHandle<()> {
        let domain = crom::Domain::with_dir(5, &self.0).unwrap();
        let mut c = crom::Component::builder("pilot").domain(domain).build().unwrap();
        std::thread::spawn(move || {
            let limits = crom::ParamOptions::new().range(0.0, 2.0);
            let mut max_speed = c.param_with("max_speed", 1.0, limits).unwrap();
            let mut out = c.connect_out::<crom::testing::msg::StdString>("/speed").unwrap();
            let _ = c.run(crom::Schedule::hz(50.0).handle_signals(false), &mut out, |ctx, out| {
                *speed.lock().unwrap() = *max_speed.get();
                out.set(&crom::testing::msg::StdString::new("go"))?;
                if stop.load(Ordering::SeqCst) {
                    ctx.stop();
                }
                Ok(())
            });
        })
    }
}

impl Drop for TestDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn c(text: &str) -> CString {
    CString::new(text).unwrap()
}

fn last_error() -> String {
    unsafe { CStr::from_ptr(crom_last_error()) }.to_str().unwrap().to_string()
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

// What a request said: its phase, how and why.
fn waited(asked: *const crom_asked_t) -> (i32, i32, String) {
    let (mut phase, mut how, mut why) = (-1, -1, null_mut());
    let status = unsafe { crom_asked_wait(asked, 5_000_000_000, &mut phase, &mut how, &mut why, std::ptr::null_mut()) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    let text = if why.is_null() { String::new() } else { unsafe { CStr::from_ptr(why) }.to_str().unwrap().to_string() };
    unsafe { crom_string_free(why) };
    (phase, how, text)
}

#[test]
fn other_components_and_topics_are_seen_and_asked_from_c() {
    let t = TestDir::new();
    let (stop, speed) = (Arc::new(AtomicBool::new(false)), Arc::new(Mutex::new(0.0)));
    let pilot = t.pilot(stop.clone(), speed.clone());
    let me = t.c_component("manager");
    let node = c("/pilot");
    // The component, with its one cycle at 50 Hz.
    let view = eventually("the pilot", || {
        let (mut answer, mut view) = (null_mut(), null());
        let status = unsafe { crom_observe_component(me, node.as_ptr(), &mut answer, &mut view) };
        if status != CROM_OK {
            return None;
        }
        let v = unsafe { *view };
        let seen = (v.state, v.pid, v.stuck_ns, v.cycle_count, unsafe { (*v.cycles).period_ns });
        unsafe { crom_observed_free(answer) };
        (seen.0 == 3).then_some(seen)
    });
    assert_eq!(view, (3, std::process::id(), -1, 1, 20_000_000));
    let (mut answer, mut seen) = (null_mut(), null());
    let nobody = c("/nobody");
    assert_eq!(unsafe { crom_observe_component(me, nobody.as_ptr(), &mut answer, &mut seen) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("/nobody"), "{}", last_error());
    assert!(answer.is_null() && seen.is_null());
    unsafe { crom_observed_free(null_mut()) };
    // Its topic, without subscribing: no rate at the first look, about 50 Hz later.
    let (topic, mut watch) = (c("/speed"), null_mut());
    assert_eq!(unsafe { crom_topic_watch_create(me, topic.as_ptr(), &mut watch) }, CROM_OK, "{}", last_error());
    let mut v = crom_topic_view_t { size: std::mem::size_of::<crom_topic_view_t>(), ..Default::default() };
    assert_eq!(unsafe { crom_topic_watch_look(watch, &mut v) }, CROM_OK);
    assert_eq!((v.writers, v.hz), (1, -1.0));
    std::thread::sleep(Duration::from_millis(400));
    assert_eq!(unsafe { crom_topic_watch_look(watch, &mut v) }, CROM_OK);
    assert!((30.0..70.0).contains(&v.hz), "{}", v.hz);
    assert!(v.age_ns >= 0 && v.size > 0 && v.memory > 0, "{v:?}");
    unsafe { crom_topic_watch_destroy(watch) };
    let bad = c("speed");
    let mut none = null_mut();
    assert_eq!(unsafe { crom_topic_watch_create(me, bad.as_ptr(), &mut none) }, CROM_ERR_ARGUMENT);
    // Asked without waiting: parameters it takes and one it does not; transitions.
    let mut manager = null_mut();
    assert_eq!(unsafe { crom_manager_create(me, 3_000_000_000, &mut manager) }, CROM_OK, "{}", last_error());
    let name = c("max_speed");
    let names = [name.as_ptr()];
    let value = |x: f64| crom_param_value_t {
        type_: CROM_PARAM_DOUBLE,
        bool_value: 0,
        integer_value: 0,
        double_value: x,
        string_value: null(),
        array: null(),
        count: 0,
    };
    let mut asked = null_mut();
    let fine = [value(0.5)];
    assert_eq!(
        unsafe { crom_manager_set_parameters(manager, node.as_ptr(), names.as_ptr(), fine.as_ptr(), 1, &mut asked) },
        CROM_OK
    );
    assert_eq!(waited(asked), (CROM_ASKED_DONE, 0, String::new()));
    unsafe { crom_asked_destroy(asked) };
    eventually("max_speed 0.5", || (*speed.lock().unwrap() == 0.5).then_some(()));
    let wrong = [value(9.0)];
    unsafe { crom_manager_set_parameters(manager, node.as_ptr(), names.as_ptr(), wrong.as_ptr(), 1, &mut asked) };
    let (phase, how, why) = waited(asked);
    assert_eq!((phase, how), (CROM_ASKED_NOT_DONE, CROM_MODE_HOW_FAILED), "{why}");
    unsafe { crom_asked_destroy(asked) };
    unsafe { crom_manager_transition(manager, node.as_ptr(), 4, &mut asked) };
    assert_eq!(waited(asked).0, CROM_ASKED_DONE);
    unsafe { crom_asked_destroy(asked) };
    unsafe { crom_manager_transition(manager, node.as_ptr(), 4, &mut asked) };
    assert_eq!(waited(asked).0, CROM_ASKED_NOT_DONE, "deactivating what is inactive");
    // Looked at without waiting: pending at first or already said; never an error.
    let (mut phase, mut why) = (-1, null_mut());
    assert_eq!(unsafe { crom_asked_outcome(asked, &mut phase, null_mut(), &mut why) }, CROM_OK);
    assert!(phase == CROM_ASKED_NOT_DONE);
    unsafe { crom_string_free(why) };
    unsafe { crom_asked_destroy(asked) };
    // What makes no sense is refused at once.
    assert_eq!(unsafe { crom_manager_transition(manager, node.as_ptr(), 99, &mut asked) }, CROM_ERR_ARGUMENT);
    assert_eq!(
        unsafe { crom_manager_set_parameters(manager, node.as_ptr(), null(), null(), 0, &mut asked) },
        CROM_ERR_ARGUMENT
    );
    // A view of the system, asked the same way: its text once done (D-151).
    let (nodes, nothing) = (c("node list"), c("nothing"));
    assert_eq!(unsafe { crom_manager_system_view(manager, nodes.as_ptr(), null(), &mut asked) }, CROM_OK);
    let (phase, how, json) = waited(asked);
    assert_eq!((phase, how), (CROM_ASKED_DONE, 0));
    assert!(json.contains("/pilot"), "{json}");
    unsafe { crom_asked_destroy(asked) };
    for (m, what) in [(manager as *const _, nothing.as_ptr()), (manager as *const _, null()), (null(), nodes.as_ptr())]
    {
        assert_eq!(unsafe { crom_manager_system_view(m, what, null(), &mut asked) }, CROM_ERR_ARGUMENT);
        assert!(asked.is_null() || what.is_null() || m.is_null());
    }
    assert_eq!(unsafe { crom_manager_system_view(manager, nodes.as_ptr(), null(), null_mut()) }, CROM_ERR_ARGUMENT);
    let mut other = null_mut();
    assert_eq!(unsafe { crom_manager_create(me, 0, &mut other) }, CROM_ERR_ARGUMENT);
    unsafe { crom_manager_transition(manager, node.as_ptr(), 3, &mut asked) };
    assert_eq!(waited(asked).0, CROM_ASKED_DONE);
    unsafe {
        crom_asked_destroy(asked);
        crom_manager_destroy(manager);
        crom_component_destroy(me);
    }
    stop.store(true, Ordering::SeqCst);
    pilot.join().unwrap();
}

// D-125: what the commands of crom say, from C, as their --json says it, and what cannot be
// asked is said.
#[test]
fn the_answers_of_crom_are_given_to_c_as_their_json() {
    let dir = TestDir::new();
    let c_side = dir.c_component("asker");
    let domain = crom::Domain::with_dir(5, &dir.0).unwrap();
    let mut talker = crom::Component::builder("talker").domain(domain.clone()).build().unwrap();
    let mut out = talker.connect_out::<crom::testing::msg::StdString>("/chatter").unwrap();
    out.set(&crom::testing::msg::StdString::new("hi")).unwrap();
    let view = |what: &str, argument: Option<&str>| -> (crom_status_t, String) {
        let (what, argument) = (c(what), argument.map(c));
        let mut json = null_mut();
        let status = unsafe {
            crom_system_view(c_side, what.as_ptr(), argument.as_ref().map_or(null(), |a| a.as_ptr()), &mut json)
        };
        if status != CROM_OK {
            assert!(json.is_null());
            return (status, last_error());
        }
        let text = unsafe { CStr::from_ptr(json) }.to_str().unwrap().to_string();
        unsafe { crom_string_free(json) };
        (status, text)
    };
    // The same text the core gives the commands.
    let (status, topics) = view("topic list", None);
    assert_eq!(status, CROM_OK);
    assert_eq!(topics, crom::system::answer(&domain, "topic list", None).unwrap());
    assert!(topics.contains("\"/chatter\"") && topics.contains("\"version\""), "{topics}");
    let (status, info) = view("topic info", Some("/chatter"));
    assert_eq!(status, CROM_OK, "{info}");
    assert!(info.contains("std_msgs/msg/String"), "{info}");
    let (status, ps) = view("ps", None);
    assert!(status == CROM_OK && ps.contains("/talker"), "{ps}");
    // What cannot be asked.
    for (what, argument, why) in [
        ("tops", None, "no answer called 'tops'"),
        ("topic info", None, "needs an argument"),
        ("ps", Some("x"), "takes no argument"),
    ] {
        let (status, said) = view(what, argument);
        assert_eq!(status, CROM_ERR_ARGUMENT, "{what}");
        assert!(said.contains(why), "{said}");
    }
    let (status, said) = view("topic info", Some("/nobody"));
    assert_eq!(status, CROM_ERR_IO, "{said}");
    // Without a component it is the domain of the environment (D-125 Ext-8): tested in
    // tests/clock.rs, a process of its own, as it reads the variables of the process.
    // top, look after look.
    let mut watch = null_mut();
    assert_eq!(unsafe { crom_system_watch_create(c_side, &mut watch) }, CROM_OK, "{}", last_error());
    for _ in 0..2 {
        out.set(&crom::testing::msg::StdString::new("again")).unwrap();
        let mut json = null_mut();
        assert_eq!(unsafe { crom_system_watch_look(watch, &mut json) }, CROM_OK, "{}", last_error());
        let text = unsafe { CStr::from_ptr(json) }.to_str().unwrap().to_string();
        unsafe { crom_string_free(json) };
        assert!(text.contains("/chatter") && text.contains("\"version\""), "{text}");
    }
    unsafe { crom_system_watch_destroy(watch) };
    unsafe { crom_system_watch_destroy(null_mut()) };
    let mut json = null_mut();
    assert_eq!(unsafe { crom_system_watch_look(null_mut(), &mut json) }, CROM_ERR_ARGUMENT);
    // The map, look after look (1.5): with rates, once there were two looks.
    let mut watch = null_mut();
    assert_eq!(unsafe { crom_system_watch_create(c_side, &mut watch) }, CROM_OK, "{}", last_error());
    for all in [false, true] {
        let mut json = null_mut();
        assert_eq!(unsafe { crom_system_watch_graph(watch, all, &mut json) }, CROM_OK, "{}", last_error());
        let text = unsafe { CStr::from_ptr(json) }.to_str().unwrap().to_string();
        unsafe { crom_string_free(json) };
        assert!(text.contains("\"boxes\"") && text.contains("\"links\"") && text.contains("\"version\":1"), "{text}");
    }
    unsafe { crom_system_watch_destroy(watch) };
    assert_eq!(unsafe { crom_system_watch_graph(null_mut(), false, &mut json) }, CROM_ERR_ARGUMENT);
    // What it costs, look after look (1.7): rates only from the second.
    let mut watch = null_mut();
    assert_eq!(unsafe { crom_system_watch_create(c_side, &mut watch) }, CROM_OK, "{}", last_error());
    for first in [true, false] {
        let mut json = null_mut();
        assert_eq!(unsafe { crom_system_watch_usage(watch, &mut json) }, CROM_OK, "{}", last_error());
        let text = unsafe { CStr::from_ptr(json) }.to_str().unwrap().to_string();
        unsafe { crom_string_free(json) };
        assert!(text.contains("\"machines\"") && text.contains("\"version\":1"), "{text}");
        assert_eq!(text.contains("\"interval\":null"), first, "{text}");
    }
    unsafe { crom_system_watch_destroy(watch) };
    assert_eq!(unsafe { crom_system_watch_usage(null_mut(), &mut json) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_system_watch_usage(null_mut(), null_mut()) }, CROM_ERR_ARGUMENT);
    unsafe { crom_component_destroy(c_side) };
}

// What would wait for the other machines is refused inside a step; null handles are
// destroyed as nothing.
// Verifies SR-39.
#[test]
fn asking_the_system_from_a_step_is_refused_and_null_handles_are_nothing() {
    unsafe {
        crom_topic_watch_destroy(null_mut());
        crom_manager_destroy(null_mut());
        crom_asked_destroy(null_mut());
    }
    let dir = TestDir::new();
    let domain = crom::Domain::with_dir(5, &dir.0).unwrap();
    let mut stepper = crom::Component::builder("stepper").domain(domain).build().unwrap();
    let said = std::cell::Cell::new(CROM_OK);
    let map = std::cell::Cell::new(CROM_OK);
    let used = std::cell::Cell::new(CROM_OK);
    // A watch of this domain, made outside the step (no variable of the process is touched).
    let asker = dir.c_component("asker");
    let mut watch = null_mut();
    assert_eq!(unsafe { crom_system_watch_create(asker, &mut watch) }, CROM_OK, "{}", last_error());
    let schedule = crom::Schedule::every(std::time::Duration::from_millis(2)).handle_signals(false).max_cycles(1);
    let report = stepper
        .run(schedule, (), |_, ()| {
            let (what, mut json) = (c("topic list"), null_mut());
            said.set(unsafe { crom_system_view(null(), what.as_ptr(), null(), &mut json) });
            assert!(json.is_null());
            map.set(unsafe { crom_system_watch_graph(watch, false, &mut json) });
            assert!(json.is_null());
            used.set(unsafe { crom_system_watch_usage(watch, &mut json) });
            assert!(json.is_null());
            Ok(())
        })
        .unwrap();
    unsafe {
        crom_system_watch_destroy(watch);
        crom_component_destroy(asker);
    }
    assert_eq!(
        (report.steps, said.get(), map.get(), used.get()),
        (1, CROM_ERR_WOULD_BLOCK, CROM_ERR_WOULD_BLOCK, CROM_ERR_WOULD_BLOCK)
    );
    assert!(last_error().contains("not inside a step"), "{}", last_error());
}

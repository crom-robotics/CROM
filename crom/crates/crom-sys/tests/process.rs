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

//! The component of the process (D-124): activities, a run and the clock without a
//! component, called as the program, seen by CROM; by ROS 2 only through its `/rosout`
//! (D-189). A test binary of its own: a process has one.

use crom_c::*;
use std::ffi::{c_void, CStr, CString};
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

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

#[derive(Default)]
struct Book {
    steps: AtomicU64,
    transitions: Mutex<Vec<i32>>,
}

unsafe extern "C" fn step(user: *mut c_void, step: *mut crom_step_t, _tick: *const crom_tick_t) -> crom_status_t {
    let book = unsafe { &*(user as *const Book) };
    // A step of the process says things as the process: a null component.
    let text = b"a step of the process says this\0";
    assert_eq!(unsafe { crom_log(null_mut(), CROM_LOG_INFO, text.as_ptr().cast()) }, CROM_OK);
    if book.steps.fetch_add(1, Ordering::SeqCst) + 1 == 5 {
        assert_eq!(unsafe { crom_step_stop(step) }, CROM_OK);
    }
    CROM_OK
}

unsafe extern "C" fn transition(user: *mut c_void, transition: i32) -> bool {
    let book = unsafe { &*(user as *const Book) };
    book.transitions.lock().unwrap().push(transition);
    true
}

// What the records of the endpoints of the domain say about `node`.
fn offers(dir: &std::path::Path, node: &str) -> Vec<String> {
    let Ok(entries) = std::fs::read_dir(dir.join("endpoints")) else { return Vec::new() };
    entries.filter_map(|e| std::fs::read_to_string(e.ok()?.path()).ok()).filter(|text| text.contains(node)).collect()
}

// Waits for how a request to another component went: done or not.
fn done(asked: *mut crom_asked_t) -> bool {
    let (mut phase, mut how, mut why) = (-1, -1, null_mut());
    let status = unsafe { crom_asked_wait(asked, 5_000_000_000, &mut phase, &mut how, &mut why, null_mut()) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    unsafe {
        crom_string_free(why);
        crom_asked_destroy(asked);
    }
    phase == CROM_ASKED_DONE
}

#[test]
fn activities_run_and_the_clock_without_a_component_are_of_the_process() {
    let dir = std::path::PathBuf::from(format!("/dev/shm/crom-sys-process-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::env::set_var("CROM_SHM_DIR", &dir);
    std::env::set_var("ROS_DOMAIN_ID", "41");
    std::env::set_var("CROM_AUTOSTART", "0");
    let node = format!("/{}", crom::process::name());

    // The clock of the domain, with no component in sight.
    let mut now = 0;
    assert_eq!(unsafe { crom_now_ns(null_mut(), &mut now) }, CROM_OK, "{}", last_error());
    assert!(now > 0);

    // An activity of the process, run from another thread; it starts unconfigured.
    let book = Box::leak(Box::new(Book::default()));
    let stage = crom_stage_t {
        size: std::mem::size_of::<crom_stage_t>(),
        component: null_mut(),
        cycle: null(),
        period_ns: 0,
        deadline_ns: 0,
        start_state: 0,
        ports: null(),
        port_count: 0,
        step: Some(step),
        transition: None,
        user: book as *const Book as *mut c_void,
        raises: null(),
        raises_count: 0,
        on: null(),
        on_count: 0,
        at_most_every_ns: 0,
        rate: None,
        at_most_rate: None,
        on_new_data: false,
    };
    let mut schedule = crom_schedule_t { size: std::mem::size_of::<crom_schedule_t>(), ..Default::default() };
    assert_eq!(unsafe { crom_schedule_every(5_000_000, &mut schedule) }, CROM_OK);
    schedule.handle_signals = 0;
    let (name, mut activity) = (c("tick"), null_mut());
    let status = unsafe { crom_activity_create(null_mut(), name.as_ptr(), &schedule, &stage, &mut activity) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    let user = book as *const Book as usize;
    let given = activity as usize;
    let running = std::thread::spawn(move || {
        let mut report = crom_run_report_t { size: std::mem::size_of::<crom_run_report_t>(), ..Default::default() };
        let status = unsafe {
            crom_run(
                null_mut(),
                CROM_STATE_UNCONFIGURED,
                Some(transition),
                user as *mut c_void,
                [given as *mut crom_activity_t].as_ptr(),
                1,
                null(),
                0,
                &mut report,
                1,
            )
        };
        (status, report)
    });

    // Seen by CROM, as the program is called, with its activity...
    let observer_name = c("observer");
    let mut observer = null_mut();
    assert_eq!(unsafe { crom_component_create(observer_name.as_ptr(), null(), &mut observer) }, CROM_OK);
    let node_c = c(&node);
    let cycles = eventually("the component of the process to be seen", || {
        let (mut answer, mut view) = (null_mut(), null());
        if unsafe { crom_observe_component(observer, node_c.as_ptr(), &mut answer, &mut view) } != CROM_OK {
            return None;
        }
        let view = unsafe { &*view };
        let names: Vec<String> = (0..view.cycle_count)
            .map(|i| unsafe { CStr::from_ptr((*view.cycles.add(i)).name) }.to_string_lossy().into_owned())
            .collect();
        let state = view.state;
        unsafe { crom_observed_free(answer) };
        (state == CROM_STATE_UNCONFIGURED && !names.is_empty()).then_some(names)
    });
    // Its activity, and the page of the component itself, which drives the life cycle.
    let mut cycles = cycles;
    cycles.sort();
    assert_eq!(cycles, [node.clone(), format!("{node}:tick")]);
    // ...and by ROS 2 only as a node with its /rosout (D-189): a component that waits to be
    // configured offers the services of a managed node; this one offers none.
    let said = offers(&dir, &node);
    assert!(said.iter().all(|r| !r.contains("lifecycle_msgs")), "{said:?}");
    let records = offers(&dir, &format!("\nnode={}\n", crom::process::name()));
    assert!(records.len() == 1 && records[0].contains("\ntopic=/rosout\n"), "{records:?}");
    assert_eq!(book.steps.load(Ordering::SeqCst), 0, "no step before it is active");

    // Taken through its life from outside, as any component.
    let mut manager = null_mut();
    assert_eq!(unsafe { crom_manager_create(observer, 3_000_000_000, &mut manager) }, CROM_OK, "{}", last_error());
    for t in [CROM_TRANSITION_CONFIGURE, CROM_TRANSITION_ACTIVATE] {
        let mut asked = null_mut();
        assert_eq!(unsafe { crom_manager_transition(manager, node_c.as_ptr(), t, &mut asked) }, CROM_OK);
        assert!(done(asked), "transition {t}");
    }
    let (status, report) = running.join().unwrap();
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(report.steps, 5);
    assert_eq!(*book.transitions.lock().unwrap(), [CROM_TRANSITION_CONFIGURE, CROM_TRANSITION_ACTIVATE]);

    // What the process says with a null component reaches /rosout, named as the program (D-189).
    let mut watcher = crom::Component::builder("watcher").build().unwrap();
    let options = crom::Options { depth: 100, ..crom::Options::default() };
    let mut rosout = watcher.connect_in_with::<crom::msg::Log>("/rosout", options).unwrap();
    let line = c("said through C");
    assert_eq!(unsafe { crom_log(null_mut(), CROM_LOG_WARN, line.as_ptr()) }, CROM_OK, "{}", last_error());
    let mut lines = Vec::new();
    rosout.drain(|m, _| lines.push((m.name.clone(), m.level, m.msg.clone()))).unwrap();
    assert_eq!(lines, [(crom::process::name(), 30, "said through C".to_string())]);
    drop((rosout, watcher));

    // The level of the process, set with a null component: what is less serious is left out.
    assert_eq!(unsafe { crom_log_set_level(null_mut(), CROM_LOG_WARN) }, CROM_OK, "{}", last_error());
    assert!(!crom::process::log(crom::Level::Info, "left out"));
    assert!(crom::process::log(crom::Level::Warn, "said"));
    // A level that is none is refused, and the one it had stays.
    assert_eq!(unsafe { crom_log_set_level(null_mut(), 0) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("not a level"), "{}", last_error());
    assert!(!crom::process::log(crom::Level::Info, "still left out"));
    assert_eq!(unsafe { crom_log_set_level(null_mut(), CROM_LOG_INFO) }, CROM_OK);
    assert!(crom::process::log(crom::Level::Info, "said again"));

    // A second activity is of the same component: one per process.
    let (other, mut again) = (c("other"), null_mut());
    assert_eq!(unsafe { crom_activity_create(null_mut(), other.as_ptr(), &schedule, &stage, &mut again) }, CROM_OK);
    unsafe {
        crom_activity_destroy(again);
        // The run ended: its activity and what its code was given go too (LeakSanitizer).
        crom_activity_destroy(activity);
        drop(Box::from_raw(book as *mut Book));
        crom_manager_destroy(manager);
        crom_component_destroy(observer);
    }
    let _ = std::fs::remove_dir_all(&dir);
}

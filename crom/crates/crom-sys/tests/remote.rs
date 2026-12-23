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

//! Rewiring from outside through the C interface. One test: the domain comes from the
//! variables of the process.

use crom_c::*;
use std::ffi::{c_char, CStr, CString};
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

fn c(text: &str) -> CString {
    CString::new(text).unwrap()
}

fn last_error() -> String {
    unsafe { CStr::from_ptr(crom_last_error()) }.to_str().unwrap().to_string()
}

fn text_of(p: *const c_char) -> String {
    assert!(!p.is_null());
    unsafe { CStr::from_ptr(p) }.to_str().unwrap().to_string()
}

// The components and ports the library gives, as lines, and the answer freed.
fn ports() -> Vec<String> {
    let (mut answer, mut list, mut count) = (null_mut(), null(), usize::MAX);
    assert_eq!(unsafe { crom_remote_ports(&mut answer, &mut list, &mut count) }, CROM_OK, "{}", last_error());
    assert!(!answer.is_null() && (count == 0) == list.is_null());
    let mut out = Vec::new();
    for c in (0..count).map(|i| unsafe { *list.add(i) }) {
        out.push(format!("{} {} {}", text_of(c.node), c.pid, text_of(c.machine)));
        assert_eq!(c.port_count == 0, c.ports.is_null());
        for p in (0..c.port_count).map(|j| unsafe { *c.ports.add(j) }) {
            out.push(format!(
                "  {} {} {} {}",
                text_of(p.kind),
                text_of(p.declared),
                text_of(p.current),
                text_of(p.ros_type)
            ));
        }
    }
    unsafe { crom_remote_free(answer) };
    out
}

// What changed, as lines, and the answer freed.
fn changes(answer: *mut crom_remote_t, list: *const crom_remote_change_t, count: usize) -> Vec<String> {
    assert!(!answer.is_null() && (count == 0) == list.is_null());
    let out = (0..count)
        .map(|i| unsafe { *list.add(i) })
        .map(|c| format!("{} {} {} {}", text_of(c.kind), text_of(c.port), text_of(c.before), text_of(c.now)))
        .collect();
    unsafe { crom_remote_free(answer) };
    out
}

fn remap(node: &str, rules: &[(&str, &str)], ready: i64, timeout: i64) -> Result<Vec<String>, (i32, String)> {
    let node = c(node);
    let texts: Vec<(CString, CString)> = rules.iter().map(|(p, t)| (c(p), c(t))).collect();
    let rules: Vec<crom_remote_rule_t> =
        texts.iter().map(|(p, t)| crom_remote_rule_t { port: p.as_ptr(), topic: t.as_ptr() }).collect();
    let (mut answer, mut list, mut count) = (null_mut(), null(), 0usize);
    let status = unsafe {
        crom_remote_remap(
            node.as_ptr(),
            rules.as_ptr(),
            rules.len(),
            ready,
            timeout,
            &mut answer,
            &mut list,
            &mut count,
        )
    };
    if status != CROM_OK {
        assert!(answer.is_null(), "nothing handed out on failure");
        return Err((status, last_error()));
    }
    Ok(changes(answer, list, count))
}

// crom_remote_check (1.5): what remap would do, the same way.
fn check(node: &str, rules: &[(&str, &str)], ready: i64, timeout: i64) -> Result<Vec<String>, (i32, String)> {
    let node = c(node);
    let texts: Vec<(CString, CString)> = rules.iter().map(|(p, t)| (c(p), c(t))).collect();
    let rules: Vec<crom_remote_rule_t> =
        texts.iter().map(|(p, t)| crom_remote_rule_t { port: p.as_ptr(), topic: t.as_ptr() }).collect();
    let (mut answer, mut list, mut count) = (null_mut(), null(), 0usize);
    let status = unsafe {
        crom_remote_check(
            node.as_ptr(),
            rules.as_ptr(),
            rules.len(),
            ready,
            timeout,
            &mut answer,
            &mut list,
            &mut count,
        )
    };
    if status != CROM_OK {
        assert!(answer.is_null(), "nothing handed out on failure");
        return Err((status, last_error()));
    }
    Ok(changes(answer, list, count))
}

fn reset(node: &str, timeout: i64) -> Result<Vec<String>, (i32, String)> {
    let node = c(node);
    let (mut answer, mut list, mut count) = (null_mut(), null(), 0usize);
    let status = unsafe { crom_remote_reset(node.as_ptr(), timeout, &mut answer, &mut list, &mut count) };
    if status != CROM_OK {
        return Err((status, last_error()));
    }
    Ok(changes(answer, list, count))
}

struct Input(*mut crom_in_t);
// SAFETY: one thread uses it at a time.
unsafe impl Send for Input {}

#[test]
fn components_are_rewired_from_outside_through_the_c_interface() {
    let dir = format!("/dev/shm/crom-sys-remote-{}", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    std::env::set_var("CROM_SHM_DIR", &dir);
    std::env::set_var("ROS_DOMAIN_ID", "4");
    std::env::set_var("CROM_AUTOSTART", "0");
    let (name, ty, topic) = (c("listener"), c("std_msgs/msg/String"), c("/chatter"));
    let mut component = null_mut();
    assert_eq!(unsafe { crom_component_create(name.as_ptr(), null(), &mut component) }, CROM_OK, "{}", last_error());
    // Before it has a port: listed, with none.
    let bare = ports();
    assert!(bare.iter().any(|l| l.starts_with("/listener ")), "{bare:?}");
    assert!(!bare.iter().any(|l| l.starts_with("  ")), "no port yet: {bare:?}");
    let mut input = null_mut();
    assert_eq!(
        unsafe { crom_connect_in(component, topic.as_ptr(), ty.as_ptr(), null(), &mut input) },
        CROM_OK,
        "{}",
        last_error()
    );
    // The program reads it all the time, as a listener does.
    let stop = Arc::new(AtomicBool::new(false));
    let (s, port) = (stop.clone(), Input(input));
    let reader = std::thread::spawn(move || {
        let port = port;
        while !s.load(Ordering::SeqCst) {
            let (mut data, mut len, mut available) = (null(), 0usize, false);
            let mut info = crom_sample_info_t { size: std::mem::size_of::<crom_sample_info_t>(), ..Default::default() };
            unsafe { crom_in_take(port.0, &mut data, &mut len, &mut info, &mut available) };
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        port
    });
    let pid = std::process::id();
    let here = crom::remote::machine_label(None);
    assert_eq!(ports(), [format!("/listener {pid} {here}"), "  in /chatter /chatter std_msgs/msg/String".into()]);
    // Named with its machine, the same.
    let second = 1_000_000_000;
    let named = format!("{here}:/listener");
    assert_eq!(remap(&named, &[("/chatter", "/chatter")], 0, second), Ok(vec!["in /chatter /chatter /chatter".into()]));

    // Checked first: what would change, and nothing changed (D-149).
    assert_eq!(
        check("/listener", &[("/chatter", "/other")], 0, second),
        Ok(vec!["in /chatter /chatter /other".into()])
    );
    assert!(ports().contains(&"  in /chatter /chatter std_msgs/msg/String".into()), "a check changes nothing");
    let (status, why) = check("/listener", &[("/nothing", "/x")], 0, second).unwrap_err();
    assert!(status == CROM_ERR_NAME && why.contains("it would not be done: /nothing:=/x"), "{why}");
    let (status, why) = check("/listener", &[("/chatter", "/other")], -1, second).unwrap_err();
    assert!(status == CROM_ERR_ARGUMENT && why.starts_with("when_ready cannot be negative"), "{why}");
    assert_eq!(check("/listener", &[], 0, second), Ok(vec![]));

    assert_eq!(
        remap("/listener", &[("/chatter", "/other")], 0, 5 * second),
        Ok(vec!["in /chatter /chatter /other".into()])
    );
    assert!(ports().contains(&"  in /chatter /other std_msgs/msg/String".into()));
    assert_eq!(reset("/listener", 5 * second), Ok(vec!["in /chatter /other /chatter".into()]));
    // Nothing more to put back: nothing said; no rules, nothing done.
    assert_eq!(reset("/listener", 5 * second), Ok(vec![]));
    assert_eq!(remap("/listener", &[], 0, second), Ok(vec![]));
    // Names with spaces or ":=" are just names now: the core says what is wrong with them.
    let (status, why) = remap("/listener", &[("/chatter", "/a b")], 0, second).unwrap_err();
    assert!(status != CROM_OK && why.contains("'/a b' is not a name"), "{why}");

    // Failures: a status, and the reason in crom_last_error().
    assert_eq!(
        remap("/ghost", &[("/chatter", "/other")], 0, second),
        Err((
            CROM_ERR_NAME,
            "remapping: no component called /ghost runs here, and no cromd here looks on other machines".into()
        ))
    );
    let (status, why) = remap("/listener", &[("/nothing", "/x")], 0, second).unwrap_err();
    assert!(status == CROM_ERR_NAME && why.contains("/listener has no port /nothing"), "{why}");
    let (status, why) = remap("/listener", &[("", "/x")], 0, second).unwrap_err();
    assert!(status == CROM_ERR_NAME && why.contains("has no port"), "{why}");
    assert_eq!(reset("/ghost", second).unwrap_err().0, CROM_ERR_NAME);
    // Negative waits are mistakes, said by the core.
    for (ready, timeout, what) in [(-1, second, "when_ready"), (0, -1, "timeout")] {
        let (status, why) = remap("/listener", &[("/chatter", "/other")], ready, timeout).unwrap_err();
        assert!(status == CROM_ERR_ARGUMENT && why.starts_with(&format!("{what} cannot be negative")), "{why}");
    }
    let (status, why) = reset("/listener", -5).unwrap_err();
    assert!(status == CROM_ERR_ARGUMENT && why.starts_with("timeout cannot be negative"), "{why}");
    let (node, port) = (c("/listener"), c("/chatter"));
    let half = [crom_remote_rule_t { port: port.as_ptr(), topic: null() }];
    let (mut answer, mut list, mut count) = (null_mut(), null(), 0usize);
    let (mut components, mut found) = (null(), 0usize);
    for status in unsafe {
        [
            crom_remote_ports(null_mut(), &mut components, &mut found),
            crom_remote_ports(&mut answer, null_mut(), &mut found),
            crom_remote_ports(&mut answer, &mut components, null_mut()),
            crom_remote_remap(null(), half.as_ptr(), 0, 0, second, &mut answer, &mut list, &mut count),
            crom_remote_remap(node.as_ptr(), null(), 1, 0, second, &mut answer, &mut list, &mut count),
            crom_remote_remap(node.as_ptr(), half.as_ptr(), 1, 0, second, &mut answer, &mut list, &mut count),
            crom_remote_remap(node.as_ptr(), half.as_ptr(), 0, 0, second, null_mut(), &mut list, &mut count),
            crom_remote_remap(node.as_ptr(), half.as_ptr(), 0, 0, second, &mut answer, null_mut(), &mut count),
            crom_remote_remap(node.as_ptr(), half.as_ptr(), 0, 0, second, &mut answer, &mut list, null_mut()),
            crom_remote_check(null(), half.as_ptr(), 0, 0, second, &mut answer, &mut list, &mut count),
            crom_remote_check(node.as_ptr(), half.as_ptr(), 1, 0, second, &mut answer, &mut list, &mut count),
            crom_remote_check(node.as_ptr(), half.as_ptr(), 0, 0, second, null_mut(), &mut list, &mut count),
            crom_remote_reset(null(), second, &mut answer, &mut list, &mut count),
            crom_remote_reset(node.as_ptr(), second, null_mut(), &mut list, &mut count),
        ]
    } {
        assert_eq!(status, CROM_ERR_ARGUMENT);
        assert!(last_error().ends_with("is null"), "{}", last_error());
    }
    assert!(answer.is_null(), "nothing handed out on failure");
    unsafe { crom_remote_free(null_mut()) };

    stop.store(true, Ordering::SeqCst);
    let port = reader.join().unwrap();
    unsafe {
        crom_in_destroy(port.0);
        crom_component_destroy(component);
    }
    assert!(ports().is_empty());
    let _ = std::fs::remove_dir_all(&dir);
}

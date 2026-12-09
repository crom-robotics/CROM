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

// Takes the text the library gives, and frees it.
fn taken(text: *mut c_char) -> String {
    assert!(!text.is_null());
    let said = unsafe { CStr::from_ptr(text) }.to_str().unwrap().to_string();
    unsafe { crom_string_free(text) };
    said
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
            let mut info = crom_sample_info_t::default();
            unsafe { crom_in_take(port.0, &mut data, &mut len, &mut info, &mut available) };
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        port
    });
    let pid = std::process::id();
    let mut text = null_mut();
    assert_eq!(unsafe { crom_remote_ports(&mut text) }, CROM_OK, "{}", last_error());
    let here = crom::remote::machine_label(None);
    assert_eq!(taken(text), format!("/listener\t{pid}\t{here}\n\tin\t/chatter\t/chatter\tstd_msgs/msg/String\n"));
    // Named with its machine, the same.
    let (named, back) = (c(&format!("{here}:/listener")), c("/chatter:=/chatter"));
    assert_eq!(
        unsafe { crom_remote_remap(named.as_ptr(), back.as_ptr(), 0, 1_000_000_000, &mut text) },
        CROM_OK,
        "{}",
        last_error()
    );
    assert_eq!(taken(text), "in\t/chatter\t/chatter\t/chatter\n");

    let (node, rules) = (c("/listener"), c("/chatter:=/other"));
    let second = 1_000_000_000;
    assert_eq!(
        unsafe { crom_remote_remap(node.as_ptr(), rules.as_ptr(), 0, 5 * second, &mut text) },
        CROM_OK,
        "{}",
        last_error()
    );
    assert_eq!(taken(text), "in\t/chatter\t/chatter\t/other\n");
    assert_eq!(unsafe { crom_remote_ports(&mut text) }, CROM_OK);
    assert!(taken(text).contains("\tin\t/chatter\t/other\t"));
    assert_eq!(unsafe { crom_remote_reset(node.as_ptr(), 5 * second, &mut text) }, CROM_OK, "{}", last_error());
    assert_eq!(taken(text), "in\t/chatter\t/other\t/chatter\n");
    // Nothing more to put back: nothing said.
    assert_eq!(unsafe { crom_remote_reset(node.as_ptr(), 5 * second, &mut text) }, CROM_OK);
    assert_eq!(taken(text), "");

    // Failures: a status, and the reason in crom_last_error().
    let bad = c("/chatter");
    assert_eq!(unsafe { crom_remote_remap(node.as_ptr(), bad.as_ptr(), 0, second, &mut text) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("'/chatter' is not port:=topic"), "{}", last_error());
    let ghost = c("/ghost");
    assert_eq!(unsafe { crom_remote_remap(ghost.as_ptr(), rules.as_ptr(), 0, second, &mut text) }, CROM_ERR_NAME);
    assert_eq!(
        last_error(),
        "remapping: no component called /ghost runs here, and no cromd here looks on other machines"
    );
    let no_port = c("/nothing:=/x");
    assert_eq!(unsafe { crom_remote_remap(node.as_ptr(), no_port.as_ptr(), 0, second, &mut text) }, CROM_ERR_NAME);
    assert!(last_error().contains("/listener has no port /nothing"), "{}", last_error());
    assert_eq!(unsafe { crom_remote_reset(ghost.as_ptr(), second, &mut text) }, CROM_ERR_NAME);
    for status in [
        unsafe { crom_remote_ports(null_mut()) },
        unsafe { crom_remote_remap(null(), rules.as_ptr(), 0, second, &mut text) },
        unsafe { crom_remote_remap(node.as_ptr(), null(), 0, second, &mut text) },
        unsafe { crom_remote_remap(node.as_ptr(), rules.as_ptr(), 0, second, null_mut()) },
        unsafe { crom_remote_reset(null(), second, &mut text) },
        unsafe { crom_remote_reset(node.as_ptr(), second, null_mut()) },
    ] {
        assert_eq!(status, CROM_ERR_ARGUMENT);
        assert!(last_error().ends_with("is null"), "{}", last_error());
    }

    stop.store(true, Ordering::SeqCst);
    let port = reader.join().unwrap();
    unsafe {
        crom_in_destroy(port.0);
        crom_component_destroy(component);
    }
    assert_eq!(unsafe { crom_remote_ports(&mut text) }, CROM_OK);
    assert_eq!(taken(text), "");
    let _ = std::fs::remove_dir_all(&dir);
}

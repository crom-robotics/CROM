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

//! A tool that is not a component (a console, D-149): a manager and the modes of the domain
//! of the environment (ABI 1.6), and what the domain kept, from C. One test: it sets the
//! variables of the process.

use crom_c::*;
use std::ffi::{CStr, CString};
use std::path::PathBuf;
use std::ptr::{null, null_mut};

fn c(text: &str) -> CString {
    CString::new(text).unwrap()
}

fn last_error() -> String {
    unsafe { CStr::from_ptr(crom_last_error()) }.to_str().unwrap().to_string()
}

fn view(what: &str, argument: Option<&str>) -> Result<String, String> {
    let (what, argument, mut json) = (c(what), argument.map(c), null_mut());
    let given = argument.as_ref().map_or(null(), |a| a.as_ptr());
    match unsafe { crom_system_view(null(), what.as_ptr(), given, &mut json) } {
        CROM_OK => {
            let said = unsafe { CStr::from_ptr(json) }.to_str().unwrap().to_string();
            unsafe { crom_string_free(json) };
            Ok(said)
        }
        _ => Err(last_error()),
    }
}

// Waits for a request: (phase, what it told or why not).
fn waited(asked: *const crom_asked_t) -> (i32, String) {
    let (mut phase, mut how, mut why) = (-1, -1, null_mut());
    let status = unsafe { crom_asked_wait(asked, 10_000_000_000, &mut phase, &mut how, &mut why, null_mut()) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    let text = if why.is_null() { String::new() } else { unsafe { CStr::from_ptr(why) }.to_str().unwrap().to_string() };
    unsafe { crom_string_free(why) };
    (phase, text)
}

#[test]
fn a_tool_manages_the_domain_of_its_environment_without_being_a_component() {
    let dir = PathBuf::from(format!("/dev/shm/crom-sys-tool-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    std::env::set_var("CROM_SHM_DIR", &dir);
    std::env::set_var("ROS_DOMAIN_ID", "8");
    std::env::set_var("CROM_AUTOSTART", "0");
    std::env::set_var("CROM_ACTOR", "crom-manager:tester");

    assert_eq!((crom_abi_major(), crom_abi_minor() >= 6), (1, true));
    // A manager with no component: it asks as the tool, for its actor.
    let mut manager = null_mut();
    assert_eq!(unsafe { crom_manager_create(null(), 3_000_000_000, &mut manager) }, CROM_OK, "{}", last_error());
    let (what, mut asked) = (c("ps"), null_mut());
    assert_eq!(unsafe { crom_manager_system_view(manager, what.as_ptr(), null(), &mut asked) }, CROM_OK);
    let (phase, said) = waited(asked);
    assert_eq!(phase, CROM_ASKED_DONE, "{said}");
    unsafe { crom_asked_destroy(asked) };
    // A transition of nobody: refused, said, and audited for the actor.
    let nobody = c("/nobody");
    assert_eq!(unsafe { crom_manager_transition(manager, nobody.as_ptr(), 3, &mut asked) }, CROM_OK);
    let (phase, why) = waited(asked);
    assert_eq!(phase, CROM_ASKED_NOT_DONE);
    assert!(why.contains("/nobody"), "{why}");
    unsafe { crom_asked_destroy(asked) };
    let audit = view("audit", Some("1h")).unwrap();
    assert!(audit.contains("\"target\":\"/nobody\"") && audit.contains("\"actor\":\"crom-manager:tester\""), "{audit}");
    // What asks a component goes through the manager; alone it says how.
    let (describe, mut asked) = (c("param describe"), null_mut());
    assert_eq!(unsafe { crom_manager_system_view(manager, describe.as_ptr(), nobody.as_ptr(), &mut asked) }, CROM_OK);
    let (phase, why) = waited(asked);
    assert!(phase == CROM_ASKED_NOT_DONE && why.contains("/nobody"), "{why}");
    unsafe { crom_asked_destroy(asked) };
    assert!(view("param describe", Some("/nobody")).unwrap_err().contains("through a Manager"));
    unsafe { crom_manager_destroy(manager) };

    // The modes of the domain, with no component: none here, said; made and gone cleanly.
    let mut modes = null_mut();
    assert_eq!(unsafe { crom_modes_create(null_mut(), null(), &mut modes) }, CROM_OK, "{}", last_error());
    let (mut answer, mut s) = (null_mut(), null());
    assert_eq!(unsafe { crom_modes_status(modes, &mut answer, &mut s) }, CROM_ERR_MODE);
    unsafe { crom_modes_destroy(modes) };
    assert!(view("mode", None).unwrap_err().contains("no modes in this domain"));
    let _ = std::fs::remove_dir_all(&dir);
}

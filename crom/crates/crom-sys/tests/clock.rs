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

//! The clock of a domain, and what a tool sees of it, through the C interface (D-125): its
//! own process, because the domain is the one of the environment.

use crom_c::*;
use std::ffi::{c_char, CStr, CString};
use std::ptr::{null, null_mut};

fn last_error() -> String {
    unsafe { CStr::from_ptr(crom_last_error()) }.to_str().unwrap().to_string()
}

fn pinned() -> Option<String> {
    let mut pin: *mut c_char = 1 as *mut c_char;
    assert_eq!(unsafe { crom_clock_pinned(&mut pin) }, CROM_OK, "{}", last_error());
    (!pin.is_null()).then(|| {
        let text = unsafe { CStr::from_ptr(pin) }.to_str().unwrap().to_string();
        unsafe { crom_string_free(pin) };
        text
    })
}

fn pin(text: Option<&str>) -> crom_status_t {
    let text = text.map(|t| CString::new(t).unwrap());
    unsafe { crom_clock_pin(text.as_ref().map_or(null(), |t| t.as_ptr())) }
}

#[test]
fn the_clock_is_pinned_and_started_again_through_the_c_interface() {
    let dir = format!("/dev/shm/crom-sys-clock-{}", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    std::env::set_var("CROM_SHM_DIR", &dir);
    std::env::set_var("ROS_DOMAIN_ID", "5");
    let domain = crom::Domain::from_env().unwrap();
    domain.ensure_private().unwrap();

    // Without a daemon a pin has nobody to keep it.
    assert_eq!(pin(Some("sim")), CROM_ERR_UNANSWERED);
    assert!(last_error().contains("no cromd"), "{}", last_error());
    assert_eq!(pinned(), None);
    let lock = crom_shm::FileLock::try_acquire(&domain.daemon_lock()).unwrap().unwrap();
    assert_eq!(pin(Some("gazebo small_house")), CROM_OK, "{}", last_error());
    assert_eq!(pinned().as_deref(), Some("gazebo small_house"));
    assert_eq!(pin(Some("gazebo")), CROM_OK);
    assert_eq!(pinned().as_deref(), Some("gazebo default"));
    for bad in ["", "auto", "gazebo 2w", "gazebo:"] {
        assert_eq!(pin(Some(bad)), CROM_ERR_ARGUMENT, "{bad:?}");
    }
    assert_eq!(pinned().as_deref(), Some("gazebo default"), "a refused pin changes nothing");
    assert_eq!(pin(None), CROM_OK);
    assert_eq!(pinned(), None);
    drop(lock);

    // The time starts again: the epoch goes on.
    let (mut before, mut after) = (0u32, 0u32);
    assert_eq!(unsafe { crom_clock_restart(&mut before, &mut after) }, CROM_OK, "{}", last_error());
    assert!(after > before, "{before} -> {after}");
    let held =
        crom_shm::ClockWriter::claim(domain.shm_dir(), crom_shm::ClockSource::Simulation, 0, 1.0).unwrap().unwrap();
    assert_eq!(unsafe { crom_clock_restart(&mut before, &mut after) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("held by its source"), "{}", last_error());
    drop(held);
    unsafe {
        assert_eq!(crom_clock_restart(null_mut(), &mut after), CROM_ERR_ARGUMENT);
        assert_eq!(crom_clock_restart(&mut before, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_clock_pinned(null_mut()), CROM_ERR_ARGUMENT);
    }
    // A tool looks at the same domain without being a component (D-125 Ext-8).
    let what = CString::new("topic list").unwrap();
    let mut json: *mut c_char = null_mut();
    assert_eq!(unsafe { crom_system_view(null(), what.as_ptr(), null(), &mut json) }, CROM_OK, "{}", last_error());
    let said = unsafe { CStr::from_ptr(json) }.to_str().unwrap().to_string();
    unsafe { crom_string_free(json) };
    assert!(said.starts_with("{\"version\":1,\"topics\":"), "{said}");
    let mut watch = null_mut();
    assert_eq!(unsafe { crom_system_watch_create(null(), &mut watch) }, CROM_OK, "{}", last_error());
    unsafe { crom_system_watch_destroy(watch) };
    let _ = std::fs::remove_dir_all(&dir);
}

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

//! A component with arguments of its own, through the C interface. One test: it sets the
//! environment of the process.

use crom_c::*;
use std::ffi::{c_char, CStr, CString};
use std::ptr::{null, null_mut};

fn c(text: &str) -> CString {
    CString::new(text).unwrap()
}

fn last_error() -> String {
    unsafe { CStr::from_ptr(crom_last_error()) }.to_str().unwrap().to_string()
}

fn given(component: *mut crom_component_t, name: &str) -> bool {
    let (name, mut given) = (c(name), false);
    assert_eq!(unsafe { crom_param_given(component, name.as_ptr(), &mut given) }, CROM_OK, "{}", last_error());
    given
}

fn double(component: *mut crom_component_t, name: &str, default: f64) -> f64 {
    let name = c(name);
    let mut value: crom_param_value_t = unsafe { std::mem::zeroed() };
    value.type_ = CROM_PARAM_DOUBLE;
    value.double_value = default;
    let mut param = null_mut();
    let status = unsafe { crom_param_declare(component, name.as_ptr(), &value, null(), &mut param) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert_eq!(unsafe { crom_param_get(param, &mut value) }, CROM_OK);
    unsafe { crom_param_destroy(param) };
    value.double_value
}

#[test]
fn a_component_takes_its_parameters_from_the_arguments_it_is_given() {
    let dir = format!("/dev/shm/crom-sys-arguments-{}", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    std::env::set_var("CROM_SHM_DIR", &dir);
    std::env::set_var("ROS_DOMAIN_ID", "6");
    // A domain of the environment starts its daemon, which would outlive the test.
    std::env::set_var("CROM_AUTOSTART", "0");

    let create = |name: &str, arguments: &[&str]| {
        let texts: Vec<CString> = arguments.iter().map(|a| c(a)).collect();
        let pointers: Vec<*const c_char> = texts.iter().map(|t| t.as_ptr()).collect();
        let (name, mut made) = (c(name), null_mut());
        let status =
            unsafe { crom_component_create_with(name.as_ptr(), null(), pointers.as_ptr(), pointers.len(), &mut made) };
        (status, made)
    };

    // Two components of one process, each with its own values.
    let (status, fast) = create("fast", &["prog", "--ros-args", "-p", "max_speed:=2.5"]);
    assert_eq!(status, CROM_OK, "{}", last_error());
    let (status, slow) = create("slow", &["prog", "--ros-args", "-p", "max_speed:=0.25", "-p", "fast:label:=x"]);
    assert_eq!(status, CROM_OK, "{}", last_error());
    assert!(given(fast, "max_speed") && given(slow, "max_speed") && !given(slow, "label"));
    assert_eq!(double(fast, "max_speed", 1.0), 2.5);
    assert_eq!(double(slow, "max_speed", 1.0), 0.25);

    // No arguments at all: nothing was given.
    let mut bare = null_mut();
    let name = c("bare");
    assert_eq!(unsafe { crom_component_create_with(name.as_ptr(), null(), null(), 0, &mut bare) }, CROM_OK);

    // Each one knows its name and namespace; a null handle has none.
    let read = |text: *const c_char| unsafe { CStr::from_ptr(text) }.to_str().unwrap().to_string();
    unsafe {
        assert_eq!(read(crom_component_name(fast)), "fast");
        assert_eq!(read(crom_component_name(bare)), "bare");
        assert_eq!(read(crom_component_namespace(bare)), "/");
        assert_eq!(read(crom_component_name(null())), "");
        assert_eq!(read(crom_component_namespace(null())), "");
    }
    assert!(!given(bare, "max_speed"));
    assert_eq!(double(bare, "max_speed", 1.0), 1.0);

    // Misuse: a count without arguments, a null argument, arguments that cannot be read.
    let mut none = null_mut();
    unsafe {
        assert_eq!(crom_component_create_with(name.as_ptr(), null(), null(), 2, &mut none), CROM_ERR_ARGUMENT);
        let prog = c("prog");
        let holes = [prog.as_ptr(), null()];
        assert_eq!(crom_component_create_with(name.as_ptr(), null(), holes.as_ptr(), 2, &mut none), CROM_ERR_ARGUMENT);
        assert_eq!(crom_component_create_with(name.as_ptr(), null(), null(), 0, null_mut()), CROM_ERR_ARGUMENT);
    }
    let (status, broken) = create("broken", &["prog", "--ros-args", "--params-file", "/nonexistent/params.yaml"]);
    assert_ne!(status, CROM_OK);
    assert!(last_error().contains("params.yaml"), "{}", last_error());
    assert!(none.is_null() && broken.is_null());

    unsafe {
        crom_component_destroy(fast);
        crom_component_destroy(slow);
        crom_component_destroy(bare);
    }
    let _ = std::fs::remove_dir_all(&dir);
}

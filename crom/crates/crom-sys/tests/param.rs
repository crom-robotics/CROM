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

//! Parameters through the C interface: good use and misuse.

use crom_c::*;
use std::ffi::{c_char, c_void, CStr, CString};
use std::path::PathBuf;
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicU32, Ordering};

struct Test {
    dir: PathBuf,
    component: *mut crom_component_t,
}

impl Test {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-sys-param-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        let (name, c_dir) = (c("node"), c(dir.to_str().unwrap()));
        let mut component = null_mut();
        let status = unsafe { crom_component_create_in(name.as_ptr(), null(), 5, c_dir.as_ptr(), &mut component) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        Test { dir, component }
    }

    fn declare(
        &self,
        name: &str,
        value: &crom_param_value_t,
        options: *const crom_param_options_t,
    ) -> *mut crom_param_t {
        let (name, mut param) = (c(name), null_mut());
        let status = unsafe { crom_param_declare(self.component, name.as_ptr(), value, options, &mut param) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        param
    }

    fn refused(&self, name: &str, value: *const crom_param_value_t, options: *const crom_param_options_t) -> String {
        let (name, mut param) = (c(name), null_mut());
        let status = unsafe { crom_param_declare(self.component, name.as_ptr(), value, options, &mut param) };
        assert_eq!(status, CROM_ERR_ARGUMENT, "{}", last_error());
        assert!(param.is_null());
        last_error()
    }
}

impl Drop for Test {
    fn drop(&mut self) {
        unsafe { crom_component_destroy(self.component) };
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn c(text: &str) -> CString {
    CString::new(text).unwrap()
}

fn last_error() -> String {
    unsafe { CStr::from_ptr(crom_last_error()) }.to_str().unwrap().to_string()
}

fn value(type_: u8) -> crom_param_value_t {
    crom_param_value_t {
        type_,
        bool_value: 0,
        integer_value: 0,
        double_value: 0.0,
        string_value: null(),
        array: null(),
        count: 0,
    }
}

fn double(v: f64) -> crom_param_value_t {
    crom_param_value_t { double_value: v, ..value(CROM_PARAM_DOUBLE) }
}

fn integer(v: i64) -> crom_param_value_t {
    crom_param_value_t { integer_value: v, ..value(CROM_PARAM_INTEGER) }
}

fn array<T>(type_: u8, items: &[T]) -> crom_param_value_t {
    crom_param_value_t { array: items.as_ptr().cast::<c_void>(), count: items.len(), ..value(type_) }
}

fn get(param: *mut crom_param_t) -> crom_param_value_t {
    let mut out = value(0);
    assert_eq!(unsafe { crom_param_get(param, &mut out) }, CROM_OK, "{}", last_error());
    out
}

fn items<T: Copy>(v: &crom_param_value_t) -> Vec<T> {
    if v.count == 0 {
        Vec::new()
    } else {
        unsafe { std::slice::from_raw_parts(v.array.cast::<T>(), v.count) }.to_vec()
    }
}

fn updated(param: *mut crom_param_t) -> bool {
    let mut updated = true;
    assert_eq!(unsafe { crom_param_updated(param, &mut updated) }, CROM_OK, "{}", last_error());
    updated
}

#[test]
fn every_type_of_parameter_is_declared_read_and_changed() {
    let t = Test::new();
    let flag = t.declare("flag", &crom_param_value_t { bool_value: 1, ..value(CROM_PARAM_BOOL) }, null());
    let count = t.declare("count", &integer(-3), null());
    let speed = t.declare("speed", &double(1.5), null());
    let text = c("map");
    let frame =
        t.declare("frame", &crom_param_value_t { string_value: text.as_ptr(), ..value(CROM_PARAM_STRING) }, null());
    let bytes = t.declare("bytes", &array(CROM_PARAM_BYTE_ARRAY, &[0u8, 7, 255]), null());
    let flags = t.declare("flags", &array(CROM_PARAM_BOOL_ARRAY, &[1u8, 0, 1]), null());
    let counts = t.declare("counts", &array(CROM_PARAM_INTEGER_ARRAY, &[i64::MIN, 0, i64::MAX]), null());
    let gains = t.declare("gains", &array(CROM_PARAM_DOUBLE_ARRAY, &[0.5f64, -1.0]), null());
    let (a, b) = (c("one"), c("two words"));
    let names = t.declare("names", &array(CROM_PARAM_STRING_ARRAY, &[a.as_ptr(), b.as_ptr()]), null());
    let empty = t.declare("empty", &array::<f64>(CROM_PARAM_DOUBLE_ARRAY, &[]), null());

    let got = get(flag);
    assert_eq!((got.type_, got.bool_value), (CROM_PARAM_BOOL, 1));
    assert_eq!((get(count).type_, get(count).integer_value), (CROM_PARAM_INTEGER, -3));
    assert_eq!((get(speed).type_, get(speed).double_value), (CROM_PARAM_DOUBLE, 1.5));
    let got = get(frame);
    assert_eq!(got.type_, CROM_PARAM_STRING);
    assert_eq!(unsafe { CStr::from_ptr(got.string_value) }.to_str().unwrap(), "map");
    assert_eq!(items::<u8>(&get(bytes)), [0, 7, 255]);
    assert_eq!((get(flags).type_, items::<u8>(&get(flags))), (CROM_PARAM_BOOL_ARRAY, vec![1, 0, 1]));
    assert_eq!(items::<i64>(&get(counts)), [i64::MIN, 0, i64::MAX]);
    assert_eq!(items::<f64>(&get(gains)), [0.5, -1.0]);
    let texts: Vec<String> = items::<*const c_char>(&get(names))
        .into_iter()
        .map(|p| unsafe { CStr::from_ptr(p) }.to_str().unwrap().to_string())
        .collect();
    assert_eq!(texts, ["one", "two words"]);
    assert_eq!((get(empty).type_, get(empty).count), (CROM_PARAM_DOUBLE_ARRAY, 0));

    // Changed from inside; a whole number where a number is expected.
    assert!(!updated(speed));
    assert_eq!(unsafe { crom_param_set(speed, &integer(2)) }, CROM_OK, "{}", last_error());
    assert_eq!(get(speed).double_value, 2.0);
    assert_eq!(unsafe { crom_param_set(counts, &array::<i64>(CROM_PARAM_INTEGER_ARRAY, &[])) }, CROM_OK);
    assert_eq!(get(counts).count, 0);
    let other = c("odom");
    let new_frame = crom_param_value_t { string_value: other.as_ptr(), ..value(CROM_PARAM_STRING) };
    assert_eq!(unsafe { crom_param_set(frame, &new_frame) }, CROM_OK);
    assert_eq!(unsafe { CStr::from_ptr(get(frame).string_value) }.to_str().unwrap(), "odom");
    // Of another type: refused, and nothing changes.
    assert_eq!(unsafe { crom_param_set(speed, &new_frame) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("of type double, not string"), "{}", last_error());
    assert_eq!(get(speed).double_value, 2.0);
    assert_eq!(unsafe { crom_component_serve_parameters(t.component) }, CROM_OK, "{}", last_error());

    for param in [flag, count, speed, frame, bytes, flags, counts, gains, names, empty] {
        unsafe { crom_param_destroy(param) };
    }
    // The handle is gone, the parameter is not: declared again, it has the value it had,
    // and it cannot be declared as something else.
    let again = t.declare("speed", &double(1.0), null());
    assert_eq!(get(again).double_value, 2.0);
    unsafe { crom_param_destroy(again) };
    assert!(t.refused("speed", &integer(1), null()).contains("declared before as double"));
}

#[test]
fn a_parameter_nobody_gave_is_not_given() {
    let t = Test::new();
    let (name, mut given) = (c("speed"), true);
    assert_eq!(unsafe { crom_param_given(t.component, name.as_ptr(), &mut given) }, CROM_OK);
    assert!(!given);
    let speed = t.declare("speed", &double(1.5), null());
    given = true;
    assert_eq!(unsafe { crom_param_given(t.component, name.as_ptr(), &mut given) }, CROM_OK);
    assert!(!given, "a default is not a value that was given");
    unsafe {
        assert_eq!(crom_param_given(null_mut(), name.as_ptr(), &mut given), CROM_ERR_ARGUMENT);
        assert_eq!(crom_param_given(t.component, null(), &mut given), CROM_ERR_ARGUMENT);
        assert_eq!(crom_param_given(t.component, name.as_ptr(), null_mut()), CROM_ERR_ARGUMENT);
        crom_param_destroy(speed);
    }
}

#[test]
fn what_a_parameter_admits_is_enforced() {
    let t = Test::new();
    let description = c("how fast, in m/s");
    let limits = crom_param_options_t {
        size: std::mem::size_of::<crom_param_options_t>(),
        description: description.as_ptr(),
        read_only: 0,
        has_range: 1,
        required: 0,
        min: 0.0,
        max: 2.0,
    };
    let speed = t.declare("speed", &double(1.0), &limits);
    assert_eq!(unsafe { crom_param_set(speed, &double(2.0)) }, CROM_OK);
    assert_eq!(unsafe { crom_param_set(speed, &double(2.5)) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("between 0 and 2"), "{}", last_error());
    assert_eq!(unsafe { crom_param_set(speed, &double(f64::NAN)) }, CROM_ERR_ARGUMENT);
    assert_eq!(get(speed).double_value, 2.0);
    let fixed = crom_param_options_t {
        size: std::mem::size_of::<crom_param_options_t>(),
        description: null(),
        read_only: 1,
        has_range: 0,
        required: 0,
        min: 0.0,
        max: 0.0,
    };
    let wheels = t.declare("wheels", &integer(4), &fixed);
    assert_eq!(unsafe { crom_param_set(wheels, &integer(3)) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("read only"), "{}", last_error());
    assert_eq!(get(wheels).integer_value, 4);
    // A default outside its own limits, and limits that are none.
    assert!(t.refused("far", &double(9.0), &limits).contains("between 0 and 2"));
    let upside_down = crom_param_options_t { min: 2.0, max: 1.0, ..limits };
    assert!(t.refused("upside_down", &double(1.5), &upside_down).contains("empty"));
    unsafe {
        crom_param_destroy(speed);
        crom_param_destroy(wheels);
    }
}

#[test]
fn misuse_is_refused_and_harms_nobody() {
    let t = Test::new();
    let (name, mut param) = (c("speed"), null_mut());
    let good = double(1.0);
    unsafe {
        assert_eq!(crom_param_declare(null_mut(), name.as_ptr(), &good, null(), &mut param), CROM_ERR_ARGUMENT);
        assert_eq!(crom_param_declare(t.component, null(), &good, null(), &mut param), CROM_ERR_ARGUMENT);
        assert_eq!(crom_param_declare(t.component, name.as_ptr(), null(), null(), &mut param), CROM_ERR_ARGUMENT);
        assert_eq!(crom_param_declare(t.component, name.as_ptr(), &good, null(), null_mut()), CROM_ERR_ARGUMENT);
    }
    assert!(t.refused("two words", &good, null()).contains("not a name"));
    // Values that are none.
    assert!(t.refused("x", &value(0), null()).contains("not a type of parameter"));
    assert!(t.refused("x", &value(77), null()).contains("not a type of parameter"));
    assert!(t
        .refused("x", &crom_param_value_t { bool_value: 2, ..value(CROM_PARAM_BOOL) }, null())
        .contains("neither"));
    assert!(t.refused("x", &value(CROM_PARAM_STRING), null()).contains("null"));
    let dangling = crom_param_value_t { count: 3, ..value(CROM_PARAM_DOUBLE_ARRAY) };
    assert!(t.refused("x", &dangling, null()).contains("array is null"));
    let huge = crom_param_value_t { array: (&good as *const crom_param_value_t).cast(), count: usize::MAX, ..dangling };
    assert!(t.refused("x", &huge, null()).contains("too many"));
    assert!(t.refused("x", &array(CROM_PARAM_BOOL_ARRAY, &[1u8, 2]), null()).contains("neither true nor false"));
    let missing: [*const c_char; 2] = [name.as_ptr(), null()];
    assert!(t.refused("x", &array(CROM_PARAM_STRING_ARRAY, &missing), null()).contains("null"));
    let bad_flag = crom_param_options_t {
        size: std::mem::size_of::<crom_param_options_t>(),
        description: null(),
        read_only: 7,
        has_range: 0,
        required: 0,
        min: 0.0,
        max: 0.0,
    };
    assert!(t.refused("x", &good, &bad_flag).contains("neither true nor false"));
    for (has_range, required) in [(7, 0), (0, 7)] {
        let bad = crom_param_options_t { read_only: 0, has_range, required, ..bad_flag };
        assert!(t.refused("x", &good, &bad).contains("neither true nor false"));
    }
    // Required and given by nobody: refused, saying so.
    let needed = crom_param_options_t { read_only: 0, required: 1, ..bad_flag };
    let said = t.refused("needed", &good, &needed);
    assert!(said.contains("needed"), "{said}");
    // An empty array may come without a pointer.
    let empty = t.declare("empty", &value(CROM_PARAM_DOUBLE_ARRAY), null());
    unsafe { crom_param_destroy(empty) };
    // None of that declared anything.
    let x = t.declare("x", &good, null());

    let (mut out, mut flag) = (value(0), false);
    unsafe {
        assert_eq!(crom_param_get(null_mut(), &mut out), CROM_ERR_ARGUMENT);
        assert_eq!(crom_param_get(x, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_param_updated(null_mut(), &mut flag), CROM_ERR_ARGUMENT);
        assert_eq!(crom_param_updated(x, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_param_set(null_mut(), &good), CROM_ERR_ARGUMENT);
        assert_eq!(crom_param_set(x, null()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_param_set(x, &value(0)), CROM_ERR_ARGUMENT);
        assert_eq!(crom_component_serve_parameters(null_mut()), CROM_ERR_ARGUMENT);
        crom_param_destroy(null_mut());
        assert_eq!(get(x).double_value, 1.0);
        crom_param_destroy(x);
    }
}

#[test]
fn the_parameters_of_a_component_are_listed_and_found() {
    let t = Test::new();
    let mut names: *mut c_char = null_mut();
    assert_eq!(unsafe { crom_component_parameter_names(t.component, &mut names) }, CROM_OK);
    assert_eq!(unsafe { CStr::from_ptr(names) }.to_str().unwrap(), "");
    unsafe { crom_string_free(names) };
    let speed = t.declare("speed", &double(1.5), null());
    let count = t.declare("count", &integer(3), null());
    assert_eq!(unsafe { crom_component_parameter_names(t.component, &mut names) }, CROM_OK);
    assert_eq!(unsafe { CStr::from_ptr(names) }.to_str().unwrap(), "count\nspeed");
    unsafe { crom_string_free(names) };

    let (name, mut found) = (c("speed"), null_mut());
    assert_eq!(unsafe { crom_param_find(t.component, name.as_ptr(), &mut found) }, CROM_OK);
    let mut value = double(0.0);
    assert_eq!(unsafe { crom_param_get(found, &mut value) }, CROM_OK);
    assert_eq!((value.type_, value.double_value), (CROM_PARAM_DOUBLE, 1.5));
    // It is the same parameter: a change through one handle is seen through the other.
    assert_eq!(unsafe { crom_param_set(speed, &double(0.5)) }, CROM_OK);
    assert_eq!(unsafe { crom_param_get(found, &mut value) }, CROM_OK);
    assert_eq!(value.double_value, 0.5);

    let (missing, mut none) = (c("nothing"), null_mut());
    unsafe {
        assert_eq!(crom_param_find(t.component, missing.as_ptr(), &mut none), CROM_ERR_ARGUMENT);
        assert!(none.is_null() && last_error().contains("not declared"), "{}", last_error());
        assert_eq!(crom_param_find(null_mut(), name.as_ptr(), &mut none), CROM_ERR_ARGUMENT);
        assert_eq!(crom_param_find(t.component, null(), &mut none), CROM_ERR_ARGUMENT);
        assert_eq!(crom_param_find(t.component, name.as_ptr(), null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_component_parameter_names(null_mut(), &mut names), CROM_ERR_ARGUMENT);
        assert_eq!(crom_component_parameter_names(t.component, null_mut()), CROM_ERR_ARGUMENT);
        crom_param_destroy(found);
        crom_param_destroy(speed);
        crom_param_destroy(count);
    }
}

#[test]
fn frozen_parameters_refuse_every_change_until_they_are_let_go() {
    let t = Test::new();
    let speed = t.declare("speed", &double(1.5), null());
    let reason = c("the configuration is signed");
    assert_eq!(unsafe { crom_component_freeze_parameters(t.component, reason.as_ptr()) }, CROM_OK);
    assert_eq!(unsafe { crom_param_set(speed, &double(2.0)) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("cannot be changed: the configuration is signed"), "{}", last_error());
    let mut value = double(0.0);
    assert_eq!(unsafe { crom_param_get(speed, &mut value) }, CROM_OK);
    assert_eq!(value.double_value, 1.5);
    // New ones are declared, and do not change either.
    let late = t.declare("late", &integer(1), null());
    assert_eq!(unsafe { crom_param_set(late, &integer(2)) }, CROM_ERR_ARGUMENT);

    assert_eq!(unsafe { crom_component_freeze_parameters(t.component, null()) }, CROM_OK);
    assert_eq!(unsafe { crom_param_set(speed, &double(2.0)) }, CROM_OK);
    // Letting go what is not frozen is nothing.
    assert_eq!(unsafe { crom_component_freeze_parameters(t.component, null()) }, CROM_OK);
    unsafe {
        assert_eq!(crom_component_freeze_parameters(null_mut(), reason.as_ptr()), CROM_ERR_ARGUMENT);
        crom_param_destroy(speed);
        crom_param_destroy(late);
    }
}

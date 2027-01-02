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

//! The C interface, called the way foreign code calls it: good use, and every kind of misuse
//! that must end in an error code instead of a crash.

use crom_c::*;
use std::ffi::{c_char, c_void, CStr, CString};
use std::path::PathBuf;
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicU32, Ordering};

const TYPE: &str = "std_msgs/msg/String";
const DOMAIN: u32 = 4;

struct TestDir(PathBuf);

impl TestDir {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-sys-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDir(dir)
    }

    fn c(&self) -> CString {
        CString::new(self.0.to_str().unwrap()).unwrap()
    }

    fn component(&self, name: &str) -> *mut crom_component_t {
        let (name, dir) = (c(name), self.c());
        let mut component = null_mut();
        let status = unsafe { crom_component_create_in(name.as_ptr(), null(), DOMAIN, dir.as_ptr(), &mut component) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        assert!(!component.is_null());
        component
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

fn connect_out(component: *mut crom_component_t, topic: &str, options: Option<crom_options_t>) -> *mut crom_out_t {
    let (topic, ty) = (c(topic), c(TYPE));
    let mut out = null_mut();
    let options = options.as_ref().map_or(null(), |o| o as *const _);
    let status = unsafe { crom_connect_out(component, topic.as_ptr(), ty.as_ptr(), options, &mut out) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    out
}

fn connect_in(component: *mut crom_component_t, topic: &str) -> *mut crom_in_t {
    let (topic, ty) = (c(topic), c(TYPE));
    let mut input = null_mut();
    let status = unsafe { crom_connect_in(component, topic.as_ptr(), ty.as_ptr(), null(), &mut input) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    input
}

// What `take` or `latest` hands out, copied.
fn sample(
    f: unsafe extern "C" fn(*mut crom_in_t, *mut *const u8, *mut usize, *mut crom_sample_info_t, *mut bool) -> i32,
    input: *mut crom_in_t,
) -> Option<(Vec<u8>, crom_sample_info_t)> {
    let (mut data, mut len, mut info, mut available) = (
        null(),
        0usize,
        crom_sample_info_t { size: std::mem::size_of::<crom_sample_info_t>(), ..Default::default() },
        false,
    );
    assert_eq!(unsafe { f(input, &mut data, &mut len, &mut info, &mut available) }, CROM_OK, "{}", last_error());
    // Its payload: the CDR header `set` puts in front is taken away.
    available.then(|| (payload(unsafe { std::slice::from_raw_parts(data, len) }).to_vec(), info))
}

// The CDR header every message starts with (D-163: the core refuses bytes without it).
const HEADER: [u8; 4] = [0, 1, 0, 0];

fn payload(bytes: &[u8]) -> &[u8] {
    bytes.strip_prefix(&HEADER[..]).unwrap_or(bytes)
}

// Publishes `bytes` as the payload of a CDR message.
fn set(out: *mut crom_out_t, bytes: &[u8]) -> u64 {
    let mut seq = 0;
    let message = [&HEADER[..], bytes].concat();
    assert_eq!(unsafe { crom_out_set(out, message.as_ptr(), message.len(), &mut seq) }, CROM_OK, "{}", last_error());
    seq
}

// Verifies SR-43.
#[test]
fn versions_and_defaults() {
    assert_eq!((crom_abi_major(), crom_abi_minor()), (ABI_MAJOR, ABI_MINOR));
    let header = include_str!("../include/crom/crom.h");
    assert!(
        header.contains(&format!("#define CROM_ABI_MAJOR {ABI_MAJOR}u"))
            && header.contains(&format!("#define CROM_ABI_MINOR {ABI_MINOR}u")),
        "header and library disagree"
    );
    let o = options_default();
    assert_eq!((o.capacity, o.max_readers, o.depth, o.reliable, o.transient_local), (0, 64, 10, 1, 0));
    assert_eq!((o.wait_free_readers, o.fixed, o.history, o.local, o.integrity), (0, 0, 0, 0, 0));
    assert_eq!(o.valid_for_ns, 0, "a message is good for ever unless its writer says");
    assert_eq!(o.wait_free, 0, "an input reads elastic writers bounded unless it asks (D-177)");
}

// Verifies SR-43.
#[test]
fn the_header_declares_every_exported_function_and_status() {
    let header = include_str!("../include/crom/crom.h");
    let source = include_str!("../src/lib.rs");
    let mut exported = 0;
    for line in source.lines() {
        let Some(rest) = line.strip_prefix("pub unsafe extern \"C\" fn ").or(line.strip_prefix("pub extern \"C\" fn "))
        else {
            continue;
        };
        let name = rest.split('(').next().unwrap();
        assert!(header.contains(&format!("{name}(")), "{name} is exported but not in the header");
        exported += 1;
    }
    assert!(exported >= 20, "only {exported} functions found");
    for (name, value) in [
        ("CROM_OK", CROM_OK),
        ("CROM_ERR_ARGUMENT", CROM_ERR_ARGUMENT),
        ("CROM_ERR_NAME", CROM_ERR_NAME),
        ("CROM_ERR_DOMAIN", CROM_ERR_DOMAIN),
        ("CROM_ERR_TYPE", CROM_ERR_TYPE),
        ("CROM_ERR_TYPE_MISMATCH", CROM_ERR_TYPE_MISMATCH),
        ("CROM_ERR_TOO_LARGE", CROM_ERR_TOO_LARGE),
        ("CROM_ERR_MESSAGE", CROM_ERR_MESSAGE),
        ("CROM_ERR_SHM", CROM_ERR_SHM),
        ("CROM_ERR_IO", CROM_ERR_IO),
        ("CROM_ERR_INTERNAL", CROM_ERR_INTERNAL),
    ] {
        assert!(header.contains(&format!("{name} = {value}")), "{name} = {value} is not in the header");
    }
}

#[test]
fn set_take_latest_and_drain() {
    let t = TestDir::new();
    let component = t.component("node");
    let out = connect_out(component, "/t", None);
    let other = connect_out(component, "/t", None);
    let input = connect_in(component, "/t");
    unsafe {
        assert_eq!(CStr::from_ptr(crom_in_topic(input)).to_str(), Ok("/t"));
        assert_eq!(CStr::from_ptr(crom_out_topic(out)).to_str(), Ok("/t"));
        // A string has no largest size: a small start, which grows.
        assert_eq!(crom_out_capacity(out), 4096);
        // The input reads every writer of its topic.
        assert_eq!((crom_out_readers(out), crom_out_readers(other), crom_out_readers(null())), (1, 1, 0));
    }
    assert_eq!(sample(crom_in_take, input), None);
    assert_eq!(sample(crom_in_latest, input), None);

    assert_eq!(set(out, b"one"), 1);
    let mut updated = false;
    assert_eq!(unsafe { crom_in_updated(input, &mut updated) }, CROM_OK);
    assert!(updated);
    let (bytes, info) = sample(crom_in_take, input).unwrap();
    assert_eq!((bytes.as_slice(), info.seq), (&b"one"[..], 1));
    assert!(info.stamp_ns > 0);
    assert_eq!(sample(crom_in_take, input), None, "taken once");
    assert_eq!(sample(crom_in_latest, input).unwrap().0, b"one");
    assert_eq!(unsafe { (crom_in_has_writer(input), crom_in_writers(input)) }, (true, 2));

    // No bytes are no CDR message (D-163): refused, a null pointer included.
    let mut seq = 0;
    assert_eq!(unsafe { crom_out_set(out, null(), 0, &mut seq) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("CDR"), "{}", last_error());
    assert_eq!(unsafe { crom_out_set(out, b"one".as_ptr(), 3, &mut seq) }, CROM_ERR_ARGUMENT);
    assert_eq!((seq, sample(crom_in_take, input)), (0, None), "nothing published");
    // A header alone is a message with an empty payload.
    assert_eq!(set(out, b""), 2);
    assert_eq!(sample(crom_in_take, input).unwrap().0, b"");

    // Two writers publish: drain hands out one each, oldest first, with who wrote it.
    set(out, b"from out");
    set(other, b"from other");
    unsafe extern "C" fn collect(data: *const u8, len: usize, info: *const crom_sample_info_t, user: *mut c_void) {
        let seen = unsafe { &mut *user.cast::<Vec<(Vec<u8>, u64)>>() };
        seen.push((payload(unsafe { std::slice::from_raw_parts(data, len) }).to_vec(), unsafe { (*info).writer }));
    }
    let mut seen: Vec<(Vec<u8>, u64)> = Vec::new();
    let mut count = 99;
    let status = unsafe { crom_in_drain(input, Some(collect), (&mut seen as *mut Vec<_>).cast(), &mut count) };
    assert_eq!((status, count, seen.len()), (CROM_OK, 2, 2));
    assert_eq!((seen[0].0.as_slice(), seen[1].0.as_slice()), (&b"from out"[..], &b"from other"[..]));
    assert_ne!(seen[0].1, seen[1].1);
    // The count is optional.
    assert_eq!(unsafe { crom_in_drain(input, Some(collect), (&mut seen as *mut Vec<_>).cast(), null_mut()) }, CROM_OK);
    assert_eq!(seen.len(), 2, "nothing new");

    unsafe {
        crom_in_destroy(input);
        crom_out_destroy(out);
        crom_out_destroy(other);
        crom_component_destroy(component);
    }
}

#[test]
fn a_message_is_good_for_what_its_writer_says() {
    let t = TestDir::new();
    let component = t.component("node");
    let options = crom_options_t { valid_for_ns: 40_000_000, ..options_default() };
    let out = connect_out(component, "/cmd", Some(options));
    let input = connect_in(component, "/cmd");
    set(out, b"go");
    assert_eq!(sample(crom_in_latest, input).unwrap().0, b"go");
    std::thread::sleep(std::time::Duration::from_millis(70));
    assert_eq!(sample(crom_in_latest, input), None, "past its 40 ms");
    set(out, b"again");
    assert_eq!(sample(crom_in_take, input).unwrap().0, b"again");
    unsafe {
        crom_in_destroy(input);
        crom_out_destroy(out);
        crom_component_destroy(component);
    }
}

// Verifies SR-42.
#[test]
fn writing_in_place() {
    let t = TestDir::new();
    let component = t.component("node");
    let options = crom_options_t { capacity: 32, fixed: 1, ..options_default() };
    let out = connect_out(component, "/in_place", Some(options));
    let input = connect_in(component, "/in_place");

    unsafe extern "C" fn fill(buffer: *mut u8, capacity: usize, user: *mut c_void) -> i64 {
        let wanted = unsafe { *user.cast::<i64>() };
        // What the callback is told is the real size of the buffer.
        assert_eq!(capacity, 32);
        if wanted >= 0 {
            unsafe { std::ptr::write_bytes(buffer, 0x5a, (wanted as usize).min(capacity)) };
            // A CDR message: its header first, where it fits.
            if wanted >= 4 {
                unsafe { std::ptr::copy_nonoverlapping(HEADER.as_ptr(), buffer, 4) };
            }
        }
        wanted
    }
    let mut seq = 0;
    for (wanted, status, published) in [
        (10i64, CROM_OK, true),
        // Not even a header: no CDR message (D-163).
        (0, CROM_ERR_MESSAGE, false),
        (32, CROM_OK, true),
        (33, CROM_ERR_TOO_LARGE, false),
        (-1, CROM_ERR_MESSAGE, false),
        (i64::MIN, CROM_ERR_MESSAGE, false),
        (i64::MAX, CROM_ERR_TOO_LARGE, false),
        (5, CROM_OK, true),
    ] {
        let mut wanted = wanted;
        let before = seq;
        let got = unsafe { crom_out_set_with(out, Some(fill), (&mut wanted as *mut i64).cast(), &mut seq) };
        assert_eq!(got, status, "{wanted}: {}", last_error());
        if published {
            assert_eq!(seq, before + 1, "{wanted}");
            let (bytes, _) = sample(crom_in_take, input).expect("published");
            assert_eq!(bytes, vec![0x5a; wanted as usize - 4]);
        } else {
            assert_eq!(seq, before, "a failed call leaves its outputs untouched");
            assert_eq!(sample(crom_in_take, input), None, "nothing was published");
            assert!(!last_error().is_empty());
        }
    }
    unsafe {
        crom_in_destroy(input);
        crom_out_destroy(out);
        crom_component_destroy(component);
    }
}

#[test]
fn writing_in_place_into_an_elastic_output_grows_it() {
    let t = TestDir::new();
    let component = t.component("node");
    let options = crom_options_t { capacity: 32, ..options_default() };
    let out = connect_out(component, "/elastic", Some(options));
    let input = connect_in(component, "/elastic");
    // Says how much it needs; fills only when the buffer is large enough.
    unsafe extern "C" fn fill(buffer: *mut u8, capacity: usize, user: *mut c_void) -> i64 {
        let (wanted, calls) = unsafe { &mut *user.cast::<(i64, u32)>() };
        *calls += 1;
        if *wanted as usize <= capacity {
            unsafe { std::ptr::write_bytes(buffer, 0x6b, *wanted as usize) };
            unsafe { std::ptr::copy_nonoverlapping(HEADER.as_ptr(), buffer, 4) };
        }
        *wanted
    }
    let mut seq = 0;
    for (wanted, calls) in [(10i64, 1u32), (1000, 2), (900, 1), (5000, 2)] {
        let mut state = (wanted, 0u32);
        let got = unsafe { crom_out_set_with(out, Some(fill), (&mut state as *mut (i64, u32)).cast(), &mut seq) };
        assert_eq!(got, CROM_OK, "{wanted}: {}", last_error());
        assert_eq!(state.1, calls, "{wanted}: called again only to grow");
        let (bytes, _) = sample(crom_in_take, input).expect("published");
        assert_eq!(bytes, vec![0x6b; wanted as usize - 4]);
    }
    assert_eq!(seq, 4, "numbered with no gap across the growth");
    assert!(unsafe { crom_out_capacity(out) } >= 5000);
    // Past what the store takes: refused, as too large.
    let mut state = (i64::MAX, 0u32);
    let got = unsafe { crom_out_set_with(out, Some(fill), (&mut state as *mut (i64, u32)).cast(), &mut seq) };
    assert_eq!(got, CROM_ERR_TOO_LARGE, "{}", last_error());
    assert_eq!(seq, 4);
    unsafe {
        crom_in_destroy(input);
        crom_out_destroy(out);
        crom_component_destroy(component);
    }
}

#[test]
fn waiting_and_remapping() {
    let t = TestDir::new();
    let component = t.component("node");
    let out = connect_out(component, "/a", None);
    let input = connect_in(component, "/b");
    let mut flag = true;
    // Nothing comes: a zero and a short wait time out.
    for ns in [0i64, 2_000_000] {
        assert_eq!(unsafe { crom_in_wait(input, ns, &mut flag) }, CROM_OK);
        assert!(!flag, "{ns}");
    }
    // A negative wait is a mistake, never "do not wait" (D-118): said, and nothing changes.
    for ns in [-5i64, i64::MIN] {
        assert_eq!(unsafe { crom_in_wait(input, ns, &mut flag) }, CROM_ERR_ARGUMENT, "{ns}");
        assert!(last_error().contains("cannot be negative"), "{}", last_error());
    }
    let b = c("/b");
    assert_eq!(unsafe { crom_in_remap(input, b.as_ptr(), -2, &mut flag) }, CROM_ERR_ARGUMENT);
    // Waiting for data on a topic that has none does not switch, and changes nothing.
    flag = true;
    let a = c("/a");
    assert_eq!(unsafe { crom_in_remap(input, a.as_ptr(), 2_000_000, &mut flag) }, CROM_OK);
    assert!(!flag);
    assert_eq!(unsafe { CStr::from_ptr(crom_in_topic(input)) }.to_str(), Ok("/b"));
    // With data it switches; the flag is optional.
    set(out, b"x");
    assert_eq!(unsafe { crom_in_remap(input, a.as_ptr(), 5_000_000_000, null_mut()) }, CROM_OK);
    assert_eq!(unsafe { CStr::from_ptr(crom_in_topic(input)) }.to_str(), Ok("/a"));
    assert_eq!(unsafe { crom_in_wait(input, 5_000_000_000, &mut flag) }, CROM_OK);
    assert!(flag);
    assert_eq!(sample(crom_in_take, input).unwrap().0, b"x");
    // Fresh, by the one rule of the core: within a long age it is; a negative one is a mistake.
    let mut fresh = false;
    assert_eq!(unsafe { crom_in_fresh(input, 60_000_000_000, &mut fresh) }, CROM_OK);
    assert!(fresh);
    assert_eq!(unsafe { crom_in_fresh(input, -1, &mut fresh) }, CROM_ERR_ARGUMENT);

    // The output moves: the input follows it by name.
    let moved = c("moved");
    assert_eq!(unsafe { crom_out_remap(out, moved.as_ptr()) }, CROM_OK);
    assert_eq!(unsafe { CStr::from_ptr(crom_out_topic(out)) }.to_str(), Ok("/moved"));
    assert_eq!(unsafe { crom_in_remap(input, moved.as_ptr(), CROM_REMAP_AT_ONCE, &mut flag) }, CROM_OK);
    assert!(flag);
    assert_eq!(set(out, b"y"), 1);
    assert_eq!(sample(crom_in_take, input).unwrap().0, b"y");
    // A bad name is refused and nothing moves.
    let bad = c("bad name");
    assert_eq!(unsafe { crom_out_remap(out, bad.as_ptr()) }, CROM_ERR_NAME);
    assert_eq!(unsafe { crom_in_remap(input, bad.as_ptr(), CROM_REMAP_AT_ONCE, &mut flag) }, CROM_ERR_NAME);
    assert_eq!(unsafe { CStr::from_ptr(crom_out_topic(out)) }.to_str(), Ok("/moved"));
    assert_eq!(unsafe { CStr::from_ptr(crom_in_topic(input)) }.to_str(), Ok("/moved"));
    unsafe {
        crom_in_destroy(input);
        crom_out_destroy(out);
        crom_component_destroy(component);
    }
}

// Verifies SR-39.
#[test]
fn null_pointers_are_errors_not_crashes() {
    let t = TestDir::new();
    let component = t.component("node");
    let out = connect_out(component, "/t", None);
    let input = connect_in(component, "/t");
    let (name, ty, dir) = (c("x"), c(TYPE), t.c());
    let (mut flag, mut seq, mut len, mut data, mut info) = (
        true,
        77u64,
        5usize,
        null::<u8>(),
        crom_sample_info_t { size: std::mem::size_of::<crom_sample_info_t>(), ..Default::default() },
    );
    let mut comp_out: *mut crom_component_t = null_mut();
    let mut in_out: *mut crom_in_t = null_mut();
    let mut out_out: *mut crom_out_t = null_mut();
    let mut json: *mut c_char = null_mut();
    unsafe extern "C" fn fill(_: *mut u8, _: usize, _: *mut c_void) -> i64 {
        0
    }
    unsafe extern "C" fn receive(_: *const u8, _: usize, _: *const crom_sample_info_t, _: *mut c_void) {}

    let calls: Vec<(&str, i32)> = unsafe {
        vec![
            ("create: name", crom_component_create(null(), null(), &mut comp_out)),
            ("create: out", crom_component_create(name.as_ptr(), null(), null_mut())),
            ("create_in: name", crom_component_create_in(null(), null(), DOMAIN, dir.as_ptr(), &mut comp_out)),
            ("create_in: out", crom_component_create_in(name.as_ptr(), null(), DOMAIN, dir.as_ptr(), null_mut())),
            ("description: component", crom_type_description(null_mut(), ty.as_ptr(), &mut json)),
            ("description: type", crom_type_description(component, null(), &mut json)),
            ("description: out", crom_type_description(component, ty.as_ptr(), null_mut())),
            ("connect_in: component", crom_connect_in(null_mut(), name.as_ptr(), ty.as_ptr(), null(), &mut in_out)),
            ("connect_in: topic", crom_connect_in(component, null(), ty.as_ptr(), null(), &mut in_out)),
            ("connect_in: type", crom_connect_in(component, name.as_ptr(), null(), null(), &mut in_out)),
            ("connect_in: out", crom_connect_in(component, name.as_ptr(), ty.as_ptr(), null(), null_mut())),
            ("connect_out: component", crom_connect_out(null_mut(), name.as_ptr(), ty.as_ptr(), null(), &mut out_out)),
            ("connect_out: topic", crom_connect_out(component, null(), ty.as_ptr(), null(), &mut out_out)),
            ("connect_out: type", crom_connect_out(component, name.as_ptr(), null(), null(), &mut out_out)),
            ("connect_out: out", crom_connect_out(component, name.as_ptr(), ty.as_ptr(), null(), null_mut())),
            ("updated: input", crom_in_updated(null_mut(), &mut flag)),
            ("updated: out", crom_in_updated(input, null_mut())),
            ("wait: input", crom_in_wait(null_mut(), 0, &mut flag)),
            ("wait: out", crom_in_wait(input, 0, null_mut())),
            ("take: input", crom_in_take(null_mut(), &mut data, &mut len, &mut info, &mut flag)),
            ("take: data", crom_in_take(input, null_mut(), &mut len, &mut info, &mut flag)),
            ("take: len", crom_in_take(input, &mut data, null_mut(), &mut info, &mut flag)),
            ("take: info", crom_in_take(input, &mut data, &mut len, null_mut(), &mut flag)),
            ("take: available", crom_in_take(input, &mut data, &mut len, &mut info, null_mut())),
            ("latest: input", crom_in_latest(null_mut(), &mut data, &mut len, &mut info, &mut flag)),
            ("latest: data", crom_in_latest(input, null_mut(), &mut len, &mut info, &mut flag)),
            ("drain: input", crom_in_drain(null_mut(), Some(receive), null_mut(), null_mut())),
            ("drain: callback", crom_in_drain(input, None, null_mut(), null_mut())),
            ("in remap: input", crom_in_remap(null_mut(), name.as_ptr(), -1, null_mut())),
            ("in remap: topic", crom_in_remap(input, null(), -1, null_mut())),
            ("set: output", crom_out_set(null_mut(), b"x".as_ptr(), 1, &mut seq)),
            ("set: data", crom_out_set(out, null(), 1, &mut seq)),
            ("set: huge", crom_out_set(out, b"x".as_ptr(), usize::MAX, &mut seq)),
            ("set_with: output", crom_out_set_with(null_mut(), Some(fill), null_mut(), &mut seq)),
            ("set_with: callback", crom_out_set_with(out, None, null_mut(), &mut seq)),
            ("out remap: output", crom_out_remap(null_mut(), name.as_ptr())),
            ("out remap: topic", crom_out_remap(out, null())),
        ]
    };
    for (what, status) in calls {
        assert_eq!(status, CROM_ERR_ARGUMENT, "{what}");
    }
    assert!(last_error().contains("null"), "{}", last_error());
    // No output argument was written by a failed call.
    assert!(comp_out.is_null() && in_out.is_null() && out_out.is_null() && json.is_null());
    assert_eq!((flag, seq, len, data), (true, 77, 5, null()));

    // Calls that return a value answer something harmless for a null handle.
    unsafe {
        assert_eq!(CStr::from_ptr(crom_in_topic(null())).to_bytes(), b"");
        assert_eq!(CStr::from_ptr(crom_out_topic(null())).to_bytes(), b"");
        assert_eq!((crom_in_has_writer(null()), crom_in_writers(null()), crom_out_capacity(null())), (false, 0, 0));
        crom_in_destroy(null_mut());
        crom_out_destroy(null_mut());
        crom_component_destroy(null_mut());
        crom_string_free(null_mut());
    }
    // And everything still works afterwards.
    assert_eq!(set(out, b"still fine"), 1);
    assert_eq!(sample(crom_in_take, input).unwrap().0, b"still fine");
    unsafe {
        crom_in_destroy(input);
        crom_out_destroy(out);
        crom_component_destroy(component);
    }
}

// Verifies SR-39.
#[test]
fn bad_text_and_bad_values_are_refused() {
    let t = TestDir::new();
    let component = t.component("node");
    let (ty, dir, good) = (c(TYPE), t.c(), c("/good"));
    let not_utf8: &[u8] = b"/caf\xe9\0";
    let latin = not_utf8.as_ptr().cast::<c_char>();
    let mut comp_out: *mut crom_component_t = null_mut();
    let mut in_out: *mut crom_in_t = null_mut();
    let mut out_out: *mut crom_out_t = null_mut();
    let mut json: *mut c_char = null_mut();
    unsafe {
        // Text that is not UTF-8, wherever text is taken.
        assert_eq!(crom_component_create_in(latin, null(), DOMAIN, dir.as_ptr(), &mut comp_out), CROM_ERR_ARGUMENT);
        assert_eq!(
            crom_component_create_in(good.as_ptr(), latin, DOMAIN, dir.as_ptr(), &mut comp_out),
            CROM_ERR_ARGUMENT
        );
        assert_eq!(crom_component_create_in(good.as_ptr(), null(), DOMAIN, latin, &mut comp_out), CROM_ERR_ARGUMENT);
        assert_eq!(crom_connect_in(component, latin, ty.as_ptr(), null(), &mut in_out), CROM_ERR_ARGUMENT);
        assert_eq!(crom_connect_out(component, good.as_ptr(), latin, null(), &mut out_out), CROM_ERR_ARGUMENT);
        assert_eq!(crom_type_description(component, latin, &mut json), CROM_ERR_ARGUMENT);
        assert!(last_error().contains("UTF-8"), "{}", last_error());

        // Names against the ROS rules.
        for bad in ["", "a b", "/a//b", "9lives", "~", "a/"] {
            let bad_c = c(bad);
            assert_eq!(
                crom_component_create_in(bad_c.as_ptr(), null(), DOMAIN, dir.as_ptr(), &mut comp_out),
                CROM_ERR_NAME,
                "node {bad:?}"
            );
        }
        for bad in ["", "a b", "/a//b", "/"] {
            let bad_c = c(bad);
            assert_eq!(
                crom_connect_in(component, bad_c.as_ptr(), ty.as_ptr(), null(), &mut in_out),
                CROM_ERR_NAME,
                "topic {bad:?}"
            );
            assert_eq!(
                crom_connect_out(component, bad_c.as_ptr(), ty.as_ptr(), null(), &mut out_out),
                CROM_ERR_NAME,
                "topic {bad:?}"
            );
        }
        let (space, relative) = (c("not a namespace"), c("relative/dir"));
        assert_eq!(
            crom_component_create_in(good.as_ptr().add(1), space.as_ptr(), DOMAIN, dir.as_ptr(), &mut comp_out),
            CROM_ERR_NAME
        );
        // Domain out of range, and a directory that is not absolute.
        assert_eq!(
            crom_component_create_in(good.as_ptr().add(1), null(), 233, dir.as_ptr(), &mut comp_out),
            CROM_ERR_DOMAIN
        );
        assert_eq!(
            crom_component_create_in(good.as_ptr().add(1), null(), DOMAIN, relative.as_ptr(), &mut comp_out),
            CROM_ERR_DOMAIN
        );
        // Types that do not exist or are not type names.
        for bad in ["", "String", "std_msgs/msg/NoSuchType", "no_such_pkg/msg/String", "std_msgs/String/extra/more"] {
            let bad_c = c(bad);
            assert_eq!(
                crom_connect_in(component, good.as_ptr(), bad_c.as_ptr(), null(), &mut in_out),
                CROM_ERR_TYPE,
                "type {bad:?}"
            );
            assert_eq!(crom_type_description(component, bad_c.as_ptr(), &mut json), CROM_ERR_TYPE, "type {bad:?}");
        }
    }
    assert!(comp_out.is_null() && in_out.is_null() && out_out.is_null() && json.is_null());

    // Options whose flags hold garbage (a C caller can leave anything in a bool).
    let mut raw = [0u8; std::mem::size_of::<crom_options_t>()];
    let options = options_default();
    unsafe {
        std::ptr::copy_nonoverlapping((&options as *const crom_options_t).cast::<u8>(), raw.as_mut_ptr(), raw.len())
    };
    // After its size, the capacity, max_readers and depth.
    let flag_offset = 2 * std::mem::size_of::<usize>() + 8;
    for garbage in [2u8, 0x80, 0xff] {
        for which in 0..3 {
            let mut bytes = raw;
            bytes[flag_offset + which] = garbage;
            // Aligned storage for the struct.
            let mut holder = std::mem::MaybeUninit::<crom_options_t>::uninit();
            unsafe { std::ptr::copy_nonoverlapping(bytes.as_ptr(), holder.as_mut_ptr().cast::<u8>(), bytes.len()) };
            let status =
                unsafe { crom_connect_out(component, good.as_ptr(), ty.as_ptr(), holder.as_ptr(), &mut out_out) };
            assert_eq!(status, CROM_ERR_ARGUMENT, "flag {which} = {garbage}");
        }
        // And `fixed` and `integrity`, at the end.
        let probe = options_default();
        let at = |field: *const u8| field as usize - std::ptr::addr_of!(probe) as usize;
        for (name, offset) in [("fixed", at(&probe.fixed)), ("integrity", at(&probe.integrity))] {
            let mut bytes = raw;
            bytes[offset] = garbage;
            let mut holder = std::mem::MaybeUninit::<crom_options_t>::uninit();
            unsafe { std::ptr::copy_nonoverlapping(bytes.as_ptr(), holder.as_mut_ptr().cast::<u8>(), bytes.len()) };
            let status =
                unsafe { crom_connect_out(component, good.as_ptr(), ty.as_ptr(), holder.as_ptr(), &mut out_out) };
            assert_eq!(status, CROM_ERR_ARGUMENT, "{name} = {garbage}");
        }
    }
    // Options out of range for the store are its error, not a crash.
    let huge = crom_options_t { capacity: usize::MAX, ..options };
    let status = unsafe { crom_connect_out(component, good.as_ptr(), ty.as_ptr(), &huge, &mut out_out) };
    assert_eq!(status, CROM_ERR_SHM, "{}", last_error());
    assert!(out_out.is_null());
    // A topic that admits no reader is legal: it can be written, and nobody can connect to it.
    let closed = connect_out(component, "/closed", Some(crom_options_t { max_readers: 0, ..options }));
    assert_eq!(set(closed, b"x"), 1);
    let (topic, mut input) = (c("/closed"), null_mut());
    assert_eq!(unsafe { crom_connect_in(component, topic.as_ptr(), ty.as_ptr(), null(), &mut input) }, CROM_ERR_SHM);
    assert!(input.is_null());
    unsafe {
        crom_out_destroy(closed);
        crom_component_destroy(component);
    }
}

// Verifies SR-39.
#[test]
fn type_clashes_and_full_topics() {
    let t = TestDir::new();
    let component = t.component("node");
    let narrow = crom_options_t { max_readers: 1, capacity: 16, fixed: 1, ..options_default() };
    let out = connect_out(component, "/t", Some(narrow));
    let (topic, other_type) = (c("/t"), c("std_msgs/msg/Int32"));
    let mut input = null_mut();
    unsafe {
        assert_eq!(
            crom_connect_in(component, topic.as_ptr(), other_type.as_ptr(), null(), &mut input),
            CROM_ERR_TYPE_MISMATCH
        );
        assert!(input.is_null());
    }
    let first = connect_in(component, "/t");
    unsafe {
        let ty = c(TYPE);
        assert_eq!(crom_connect_in(component, topic.as_ptr(), ty.as_ptr(), null(), &mut input), CROM_ERR_SHM);
        assert!(last_error().contains("reader"), "{}", last_error());
        let mut seq = 9;
        let big = [&HEADER[..], &[0u8; 13]].concat();
        assert_eq!(crom_out_set(out, big.as_ptr(), 17, &mut seq), CROM_ERR_TOO_LARGE);
        assert_eq!(seq, 9);
        assert!(last_error().contains("17") && last_error().contains("16"), "{}", last_error());
        crom_in_destroy(first);
        crom_out_destroy(out);
        crom_component_destroy(component);
    }
}

// Verifies SR-42.
#[test]
fn the_error_text_belongs_to_the_thread_and_survives_until_the_next_failure() {
    let t = TestDir::new();
    let component = t.component("node") as usize;
    assert_eq!(unsafe { crom_out_remap(null_mut(), null()) }, CROM_ERR_ARGUMENT);
    let mine = last_error();
    assert!(!mine.is_empty());
    std::thread::spawn(move || {
        assert_eq!(last_error(), "", "another thread starts clean");
        let (topic, ty) = (c("bad name"), c(TYPE));
        let mut input = null_mut();
        let status = unsafe {
            crom_connect_in(component as *mut crom_component_t, topic.as_ptr(), ty.as_ptr(), null(), &mut input)
        };
        assert_eq!(status, CROM_ERR_NAME);
        assert!(last_error().contains("bad name"), "{}", last_error());
    })
    .join()
    .unwrap();
    assert_eq!(last_error(), mine, "the failure of another thread did not replace ours");
    // A success does not erase it.
    let out = connect_out(component as *mut crom_component_t, "/t", None);
    assert_eq!(last_error(), mine);
    unsafe {
        crom_out_destroy(out);
        crom_component_destroy(component as *mut crom_component_t);
    }
}

// Verifies SR-42.
#[test]
fn type_descriptions() {
    let t = TestDir::new();
    let component = t.component("node");
    let ty = c("std_msgs/msg/Header");
    let mut json: *mut c_char = null_mut();
    assert_eq!(unsafe { crom_type_description(component, ty.as_ptr(), &mut json) }, CROM_OK, "{}", last_error());
    let text = unsafe { CStr::from_ptr(json) }.to_str().unwrap().to_string();
    unsafe { crom_string_free(json) };
    assert!(text.starts_with("{\"type_description\": {\"type_name\": \"std_msgs/msg/Header\""), "{text}");
    assert!(text.contains("\"name\": \"frame_id\"") && text.contains("builtin_interfaces/msg/Time"), "{text}");
    unsafe { crom_component_destroy(component) };

    // The description for run-time bindings needs no component.
    let mut json: *mut c_char = null_mut();
    assert_eq!(unsafe { crom_describe_type(ty.as_ptr(), &mut json) }, CROM_OK, "{}", last_error());
    let text = unsafe { CStr::from_ptr(json) }.to_str().unwrap().to_string();
    unsafe { crom_string_free(json) };
    assert!(text.starts_with("{\"type\": \"std_msgs/msg/Header\", \"hash\": \"RIHS01_"), "{text}");
    assert!(text.contains("\"name\": \"frame_id\", \"base\": \"string\""), "{text}");
    assert!(text.contains("\"builtin_interfaces/msg/Time\": {\"fields\""), "{text}");
    let mut untouched: *mut c_char = null_mut();
    let missing = c("std_msgs/msg/NoSuchType");
    unsafe {
        assert_eq!(crom_describe_type(missing.as_ptr(), &mut untouched), CROM_ERR_TYPE);
        assert_eq!(crom_describe_type(null(), &mut untouched), CROM_ERR_ARGUMENT);
        assert_eq!(crom_describe_type(ty.as_ptr(), null_mut()), CROM_ERR_ARGUMENT);
    }
    assert!(untouched.is_null());
}

#[test]
fn the_newest_interface_has_its_line_in_the_formats_document() {
    // docs/formats.md says what changed in each version; a raise without its line is caught.
    let doc = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../docs/formats.md");
    let Ok(text) = std::fs::read_to_string(&doc) else {
        // Built from the installed sources, without the documents: nothing to compare.
        return;
    };
    let newest = text
        .lines()
        .skip_while(|l| !l.starts_with("| ABI |"))
        .take_while(|l| l.starts_with('|'))
        .filter_map(|l| {
            let version = l.strip_prefix("| ")?.split(' ').next()?;
            // The versions before 1.0 were one number.
            match version.split_once('.') {
                Some((major, minor)) => Some((major.parse::<u32>().ok()?, minor.parse::<u32>().ok()?)),
                None => Some((0, version.parse::<u32>().ok()?)),
            }
        })
        .max();
    assert_eq!(newest, Some((ABI_MAJOR, ABI_MINOR)), "docs/formats.md: the newest ABI is not {ABI_MAJOR}.{ABI_MINOR}");
}

#[test]
fn installed_types_and_their_definitions() {
    let text_of = |p: *mut c_char| {
        let t = unsafe { CStr::from_ptr(p) }.to_str().unwrap().to_string();
        unsafe { crom_string_free(p) };
        t
    };
    // The text of a message, with the types it contains after it, as bags keep it.
    let ty = c("std_msgs/msg/Header");
    let mut text: *mut c_char = null_mut();
    assert_eq!(unsafe { crom_type_definition(ty.as_ptr(), &mut text) }, CROM_OK, "{}", last_error());
    let text = text_of(text);
    assert!(text.contains("string frame_id"), "{text}");
    assert!(text.contains("MSG: builtin_interfaces/Time") && text.contains("int32 sec"), "{text}");
    // Not installed, a part of a service, bad arguments: an error and a null answer.
    let mut answer: *mut c_char = 1 as *mut c_char;
    for (ty, status) in [
        ("std_msgs/msg/NoSuchType", CROM_ERR_TYPE),
        ("not a type", CROM_ERR_TYPE),
        ("std_srvs/srv/SetBool_Request", CROM_ERR_ARGUMENT),
    ] {
        let ty = c(ty);
        assert_eq!(unsafe { crom_type_definition(ty.as_ptr(), &mut answer) }, status, "{}", last_error());
        assert!(answer.is_null());
    }
    unsafe {
        assert_eq!(crom_type_definition(null(), &mut answer), CROM_ERR_ARGUMENT);
        assert_eq!(crom_type_definition(ty.as_ptr(), null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_types_installed(null_mut()), CROM_ERR_ARGUMENT);
    }

    // The room of a shared value or a mailbox: given, or the largest message of the type.
    let (name, mut room) = (c("/target"), 0usize);
    for (ty, given, expected) in [("std_msgs/msg/ColorRGBA", 0, Some(20)), ("std_msgs/msg/String", 64, Some(64))] {
        let ty = c(ty);
        let status = unsafe { crom_type_room(name.as_ptr(), ty.as_ptr(), given, &mut room) };
        assert_eq!((status, Some(room)), (CROM_OK, expected), "{}", last_error());
    }
    for ty in ["std_msgs/msg/String", "std_msgs/msg/NoSuchType"] {
        let ty = c(ty);
        assert_eq!(unsafe { crom_type_room(name.as_ptr(), ty.as_ptr(), 0, &mut room) }, CROM_ERR_ARGUMENT);
        assert!(last_error().contains("give the size"), "{}", last_error());
    }
    unsafe {
        assert_eq!(crom_type_room(null(), ty.as_ptr(), 0, &mut room), CROM_ERR_ARGUMENT);
        assert_eq!(crom_type_room(name.as_ptr(), null(), 0, &mut room), CROM_ERR_ARGUMENT);
        assert_eq!(crom_type_room(name.as_ptr(), ty.as_ptr(), 0, null_mut()), CROM_ERR_ARGUMENT);
    }

    // What is installed: whole interfaces, and every message-like type, sorted.
    let mut json: *mut c_char = null_mut();
    assert_eq!(unsafe { crom_types_installed(&mut json) }, CROM_OK, "{}", last_error());
    let json = text_of(json);
    assert!(json.starts_with("{\"version\":1,\"interfaces\":["), "{json}");
    for name in ["\"std_msgs/msg/Header\"", "\"std_srvs/srv/SetBool\"", "\"std_srvs/srv/SetBool_Request\""] {
        assert!(json.contains(name), "{name} missing");
    }
    let types = &json[json.find("\"types\"").unwrap()..];
    assert!(!types.contains("\"std_srvs/srv/SetBool\""), "a whole service is not a type");
}

#[test]
fn handles_outlive_their_component_and_work_across_threads() {
    let t = TestDir::new();
    let component = t.component("node");
    let out = connect_out(component, "/t", None) as usize;
    let input = connect_in(component, "/t") as usize;
    unsafe { crom_component_destroy(component) };
    // One handle per thread: a writer thread and a reader thread.
    let writer = std::thread::spawn(move || {
        for i in 1..=2000u64 {
            assert_eq!(set(out as *mut crom_out_t, &i.to_le_bytes()), i);
        }
        std::thread::sleep(std::time::Duration::from_millis(200));
        unsafe { crom_out_destroy(out as *mut crom_out_t) };
    });
    let reader = std::thread::spawn(move || {
        let input = input as *mut crom_in_t;
        let mut last = 0u64;
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(20);
        while last < 2000 {
            assert!(std::time::Instant::now() < deadline, "stuck at {last}");
            let mut flag = false;
            assert_eq!(unsafe { crom_in_wait(input, 50_000_000, &mut flag) }, CROM_OK);
            if let Some((bytes, info)) = sample(crom_in_take, input) {
                let value = u64::from_le_bytes(bytes.try_into().unwrap());
                assert!(value > last && value == info.seq, "{value} after {last}");
                last = value;
            }
        }
        unsafe { crom_in_destroy(input) };
    });
    writer.join().unwrap();
    reader.join().unwrap();
    // Everything was released: the directory holds no slot any more.
    assert!(crom_c_slots(&t).is_empty());
}

fn crom_c_slots(t: &TestDir) -> Vec<String> {
    std::fs::read_dir(&t.0)
        .unwrap()
        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
        .filter(|n| n.ends_with(".data"))
        .collect()
}

// Verifies SR-44.
#[test]
fn the_age_of_what_was_taken_comes_from_the_core() {
    let t = TestDir::new();
    let component = t.component("node");
    let out = connect_out(component, "/aged", None);
    let input = connect_in(component, "/aged");
    let (mut age, mut available) = (-1i64, true);
    unsafe {
        assert_eq!(crom_in_age(input, &mut age, &mut available), CROM_OK);
        assert!(!available, "nothing taken yet");
        assert_eq!(set(out, b"x"), 1);
        assert!(sample(crom_in_take, input).is_some());
        assert_eq!(crom_in_age(input, &mut age, &mut available), CROM_OK);
        assert!(available && (0..5_000_000_000).contains(&age), "{age}");
        assert_eq!(crom_in_age(null(), &mut age, &mut available), CROM_ERR_ARGUMENT);
        assert_eq!(crom_in_age(input, null_mut(), &mut available), CROM_ERR_ARGUMENT);
        assert_eq!(crom_in_age(input, &mut age, null_mut()), CROM_ERR_ARGUMENT);
        crom_in_destroy(input);
        crom_out_destroy(out);
        crom_component_destroy(component);
    }
}

// Verifies SR-44.
#[test]
fn rates_and_throttles_are_the_cores() {
    unsafe {
        let mut rate = null_mut();
        assert_eq!(crom_rate_create_hz(200.0, &mut rate), CROM_OK);
        assert_eq!(crom_rate_period_ns(rate), 5_000_000);
        let started = std::time::Instant::now();
        for _ in 0..10 {
            assert_eq!(crom_rate_sleep(rate), CROM_OK);
        }
        let took = started.elapsed();
        assert!(
            took >= std::time::Duration::from_millis(45) && took < std::time::Duration::from_millis(500),
            "{took:?}"
        );
        // Late: the ticks that passed are counted, and it goes on from now.
        std::thread::sleep(std::time::Duration::from_millis(30));
        assert_eq!(crom_rate_sleep(rate), CROM_OK);
        assert!(crom_rate_missed(rate) >= 5, "{}", crom_rate_missed(rate));
        crom_rate_destroy(rate);
        // A rate of 0.1 Hz (a period of ten seconds) is one: no 32-bit arithmetic anywhere.
        assert_eq!(crom_rate_create_hz(0.1, &mut rate), CROM_OK);
        assert_eq!(crom_rate_period_ns(rate), 10_000_000_000);
        crom_rate_destroy(rate);
        assert_eq!(crom_rate_create(2_000_000, &mut rate), CROM_OK);
        assert_eq!(crom_rate_period_ns(rate), 2_000_000);
        crom_rate_destroy(rate);
        // What is not a rate is refused, and says why.
        for hz in [0.0, -1.0, f64::NAN, f64::INFINITY, 1e300] {
            let mut none = null_mut();
            assert_eq!(crom_rate_create_hz(hz, &mut none), CROM_ERR_ARGUMENT, "{hz}");
            assert!(none.is_null());
        }
        assert!(last_error().contains("rate"), "{}", last_error());
        for period in [0, -1] {
            assert_eq!(crom_rate_create(period, &mut rate), CROM_ERR_ARGUMENT, "{period}");
        }
        assert_eq!(crom_rate_create_hz(1.0, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_rate_sleep(null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!((crom_rate_missed(null()), crom_rate_period_ns(null())), (0, 0));
        crom_rate_destroy(null_mut());

        let mut throttle = null_mut();
        assert_eq!(crom_throttle_create(50_000_000, &mut throttle), CROM_OK);
        assert!(crom_throttle_allow(throttle) && !crom_throttle_allow(throttle));
        std::thread::sleep(std::time::Duration::from_millis(60));
        assert!(crom_throttle_allow(throttle) && !crom_throttle_allow(throttle));
        crom_throttle_destroy(throttle);
        for period in [0, -5] {
            assert_eq!(crom_throttle_create(period, &mut throttle), CROM_ERR_ARGUMENT, "{period}");
        }
        assert_eq!(crom_throttle_create(1, null_mut()), CROM_ERR_ARGUMENT);
        assert!(!crom_throttle_allow(null()));
        crom_throttle_destroy(null_mut());
    }
}

// Verifies SR-44.
#[test]
fn schedules_are_built_and_checked_by_the_core() {
    unsafe {
        let mut s = crom_schedule_t { size: std::mem::size_of::<crom_schedule_t>(), ..Default::default() };
        assert_eq!(crom_schedule_hz(200.0, &mut s), CROM_OK);
        assert_eq!((s.period_ns, s.deadline_ns, s.max_cycles, s.handle_signals), (5_000_000, 0, 0, 1));
        assert_eq!(crom_schedule_check(&s), CROM_OK);
        assert_eq!(crom_schedule_hz(1.0 / 86_400.0, &mut s), CROM_OK, "one cycle a day");
        assert_eq!(s.period_ns, 86_400_000_000_000);
        assert_eq!(crom_schedule_every(3_000_000, &mut s), CROM_OK);
        assert_eq!(s.period_ns, 3_000_000);
        // What is not a schedule.
        for hz in [0.0, -1.0, f64::NAN, f64::INFINITY, 2e9, 1.0 / 100_000.0] {
            assert_eq!(crom_schedule_hz(hz, &mut s), CROM_ERR_ARGUMENT, "{hz}");
        }
        for period in [0, -1, 86_400_000_000_001] {
            assert_eq!(crom_schedule_every(period, &mut s), CROM_ERR_ARGUMENT, "{period}");
        }
        assert_eq!(crom_schedule_hz(10.0, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_schedule_check(null()), CROM_ERR_ARGUMENT);
        // Checked as a cycle would: reactions, and zeroes that are not "nothing declared".
        let good = {
            let mut g = crom_schedule_t { size: std::mem::size_of::<crom_schedule_t>(), ..Default::default() };
            assert_eq!(crom_schedule_every(1_000_000, &mut g), CROM_OK);
            g
        };
        let checked = |change: &dyn Fn(&mut crom_schedule_t)| {
            let mut s = good;
            change(&mut s);
            crom_schedule_check(&s)
        };
        assert_eq!(checked(&|s| (s.on_miss, s.miss_after, s.miss_within) = (CROM_MISS_STOP, 2, 3)), CROM_OK);
        assert_eq!(checked(&|s| (s.on_stale, s.stale_after) = (CROM_MISS_STOP, 5)), CROM_OK);
        assert_eq!(checked(&|s| s.deadline_ns = 500_000), CROM_OK);
        assert_eq!(checked(&|s| s.max_cycles = 7), CROM_OK);
        // The daemon gone (Aud-9): zeroes are a warning after 3 s.
        assert_eq!((good.on_daemon_lost, good.daemon_lost_after_ns), (CROM_MISS_WARN, 0));
        assert_eq!(checked(&|s| (s.on_daemon_lost, s.daemon_lost_after_ns) = (CROM_MISS_STOP, 0)), CROM_OK);
        assert_eq!(checked(&|s| (s.on_daemon_lost, s.daemon_lost_after_ns) = (CROM_MISS_STOP, 2_000_000_000)), CROM_OK);
        for (what, code) in [
            ("daemon lost after 100 ms", checked(&|s| s.daemon_lost_after_ns = 100_000_000)),
            ("daemon lost after a negative time", checked(&|s| s.daemon_lost_after_ns = -1)),
            ("no such reaction to the daemon", checked(&|s| s.on_daemon_lost = 99)),
            ("on_miss 4 in 3", checked(&|s| (s.on_miss, s.miss_after, s.miss_within) = (CROM_MISS_STOP, 4, 3))),
            ("on_miss in 65", checked(&|s| (s.on_miss, s.miss_after, s.miss_within) = (CROM_MISS_STOP, 1, 65))),
            ("on_miss stop with zeroes", checked(&|s| s.on_miss = CROM_MISS_STOP)),
            ("on_miss after 0", checked(&|s| (s.miss_after, s.miss_within) = (0, 3))),
            ("on_stale stop after 0", checked(&|s| s.on_stale = CROM_MISS_STOP)),
            ("a negative deadline", checked(&|s| s.deadline_ns = -1)),
            ("no such reaction", checked(&|s| s.on_miss = 99)),
            ("no such realtime", checked(&|s| s.realtime = 7)),
        ] {
            assert_eq!(code, CROM_ERR_ARGUMENT, "{what}");
        }
    }
}

// Verifies SR-44.
#[test]
fn texts_of_messages_follow_one_rule_in_the_core() {
    let t = TestDir::new();
    let component = t.component("talker");
    let (topic, ty) = (c("/rosout"), c("rcl_interfaces/msg/Log"));
    let mut rosout = null_mut();
    let status = unsafe { crom_connect_in(component, topic.as_ptr(), ty.as_ptr(), null(), &mut rosout) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    let said = |rosout| sample(crom_in_take, rosout).map(|(bytes, _)| bytes).unwrap_or_default();
    let has = |all: &[u8], part: &[u8]| all.windows(part.len()).any(|w| w == part);
    unsafe {
        // With its length: a NUL shows as a space, what is not UTF-8 as U+FFFD.
        let text = b"a\0b\xffc";
        assert_eq!(crom_log_n(component, CROM_LOG_WARN, text.as_ptr().cast(), text.len()), CROM_OK);
        let got = said(rosout);
        // The text, not the stamp of the message (whose bytes may be anything).
        assert!(has(&got, b"a b\xef\xbf\xbdc\0") && !has(&got, b"b\xffc"), "{got:?}");
        // Ending at its NUL: the same rule for what is not UTF-8 (it used to be refused).
        let bad = b"x\xfey\0";
        assert_eq!(crom_log(component, CROM_LOG_INFO, bad.as_ptr().cast()), CROM_OK);
        assert!(has(&said(rosout), b"x\xef\xbf\xbdy"));
        // Nothing to say is fine, from nowhere too; a length from nowhere is not.
        assert_eq!(crom_log_n(component, CROM_LOG_INFO, null(), 0), CROM_OK);
        assert_eq!(crom_log_n(component, CROM_LOG_INFO, null(), 3), CROM_ERR_ARGUMENT);
        assert_eq!(crom_log(component, CROM_LOG_INFO, null()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_log_n(component, 0, b"x".as_ptr().cast(), 1), CROM_ERR_ARGUMENT);
        // A null component is the process's (tests/process.rs); a wrong level is still refused.
        assert_eq!(crom_log_n(null_mut(), 0, b"x".as_ptr().cast(), 1), CROM_ERR_ARGUMENT);
        // Its level leaves out what is less serious; a wrong level is refused, the one it had stays.
        assert_eq!(crom_log_set_level(component, CROM_LOG_WARN), CROM_OK);
        assert_eq!(crom_log_set_level(component, 101), CROM_ERR_ARGUMENT);
        let quiet = b"left out\0";
        assert_eq!(crom_log(component, CROM_LOG_INFO, quiet.as_ptr().cast()), CROM_OK);
        let got = said(rosout);
        assert!(!has(&got, b"left out"), "{got:?}");
        let loud = b"said loud\0";
        assert_eq!(crom_log(component, CROM_LOG_WARN, loud.as_ptr().cast()), CROM_OK);
        assert!(has(&said(rosout), b"said loud"));
        crom_in_destroy(rosout);
        crom_component_destroy(component);
    }
}

// Verifies SR-44.
#[test]
fn the_text_of_a_string_has_one_rule_for_every_language() {
    let cases = include_str!("../../crom-idl/tests/data/text_cases.txt");
    let mut checked = 0;
    for line in cases.lines().filter(|l| !l.starts_with('#') && !l.trim().is_empty()) {
        let fields: Vec<&str> = line.split_whitespace().collect();
        let bytes: Vec<u8> = if fields[0] == "-" {
            Vec::new()
        } else {
            (0..fields[0].len()).step_by(2).map(|i| u8::from_str_radix(&fields[0][i..i + 2], 16).unwrap()).collect()
        };
        let mut characters = usize::MAX;
        let status = unsafe { crom_cdr_text(bytes.as_ptr().cast(), bytes.len(), &mut characters) };
        match fields[1] {
            "ok" => assert_eq!((status, characters.to_string().as_str()), (CROM_OK, fields[2]), "{line}"),
            "nul" => assert!(status == CROM_ERR_MESSAGE && last_error().contains("NUL"), "{line}"),
            _ => assert!(status == CROM_ERR_MESSAGE && last_error().contains("UTF-8"), "{line}"),
        }
        checked += 1;
    }
    assert!(checked >= 30, "{checked}");
    unsafe {
        // Without asking for the characters; nothing from nowhere; a length from nowhere.
        assert_eq!(crom_cdr_text(b"ab".as_ptr().cast(), 2, null_mut()), CROM_OK);
        assert_eq!(crom_cdr_text(null(), 0, null_mut()), CROM_OK);
        assert_eq!(crom_cdr_text(null(), 1, null_mut()), CROM_ERR_ARGUMENT);
    }
}

// Verifies SR-44.
#[test]
fn time_has_one_set_of_rules_for_every_language() {
    // D-92: what C++, Python and Ada use for crom::Time and crom::Duration.
    assert_eq!(crom_ns_add(i64::MAX, 1), i64::MAX);
    assert_eq!(crom_ns_add(-5, 3), -2);
    assert_eq!(crom_ns_sub(i64::MIN, 1), i64::MIN);
    assert_eq!(crom_ns_sub(3, 10), -7);
    let (mut ns, mut sec, mut nanosec) = (0_i64, 0_i32, 0_u32);
    assert_eq!(unsafe { crom_ns_from_seconds(-1.5, &mut ns) }, CROM_OK);
    assert_eq!(ns, -1_500_000_000);
    assert_eq!(unsafe { crom_ns_to_msg(ns, &mut sec, &mut nanosec) }, CROM_OK);
    assert_eq!((sec, nanosec), (-2, 500_000_000));
    assert_eq!(crom_ns_from_msg(sec, nanosec), ns);
    assert_eq!(unsafe { crom_ns_to_msg(i64::MAX, &mut sec, &mut nanosec) }, CROM_OK);
    assert_eq!((sec, nanosec), (i32::MAX, 999_999_999));
    assert_eq!(unsafe { crom_ns_scale(1_000, 2.5, &mut ns) }, CROM_OK);
    assert_eq!(ns, 2_500);
    assert_eq!(unsafe { crom_ns_scale(i64::MAX, 4.0, &mut ns) }, CROM_OK);
    assert_eq!(ns, i64::MAX);
    // NaN is not a time; a null output is refused; nothing is written on failure.
    ns = 7;
    assert_eq!(unsafe { crom_ns_from_seconds(f64::NAN, &mut ns) }, CROM_ERR_ARGUMENT);
    assert!(last_error().contains("not a number"), "{}", last_error());
    assert_eq!(unsafe { crom_ns_scale(1, f64::NAN, &mut ns) }, CROM_ERR_ARGUMENT);
    assert_eq!(ns, 7);
    assert_eq!(unsafe { crom_ns_from_seconds(1.0, null_mut()) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_ns_to_msg(1, null_mut(), &mut nanosec) }, CROM_ERR_ARGUMENT);
}

#[test]
fn fields_whose_zero_means_not_said_are_given_through_the_library() {
    // SAFETY: a schedule of zeroes is a valid one (no flag set).
    let mut s = crom_schedule_t { size: std::mem::size_of::<crom_schedule_t>(), ..Default::default() };
    assert_eq!(unsafe { crom_schedule_every(10_000_000, &mut s) }, CROM_OK);
    // Each, more than zero, and the schedule still holds together.
    assert_eq!(unsafe { crom_schedule_set(&mut s, CROM_SCHEDULE_DEADLINE, 8_000_000) }, CROM_OK);
    assert_eq!(unsafe { crom_schedule_set(&mut s, CROM_SCHEDULE_BUDGET, 2_000_000) }, CROM_OK);
    assert_eq!(unsafe { crom_schedule_set(&mut s, CROM_SCHEDULE_MAX_CYCLES, 5) }, CROM_OK);
    assert_eq!(unsafe { crom_schedule_set(&mut s, CROM_SCHEDULE_STUCK_EXIT, 1_000_000_000) }, CROM_OK);
    assert_eq!(
        (s.deadline_ns, s.budget_ns, s.max_cycles, s.stuck_after_ns, s.on_stuck),
        (8_000_000, 2_000_000, 5, 1_000_000_000, CROM_STUCK_EXIT)
    );
    // Zero is "not said" in the struct: never given; negative neither.
    for (what, value) in [(CROM_SCHEDULE_DEADLINE, 0), (CROM_SCHEDULE_BUDGET, -1), (CROM_SCHEDULE_MAX_CYCLES, 0)] {
        assert_eq!(unsafe { crom_schedule_set(&mut s, what, value) }, CROM_ERR_ARGUMENT);
        assert!(last_error().contains("must be more than zero"), "{}", last_error());
    }
    // A budget over the deadline does not hold together: refused, and nothing changed.
    assert_eq!(unsafe { crom_schedule_set(&mut s, CROM_SCHEDULE_BUDGET, 9_000_000) }, CROM_ERR_ARGUMENT);
    assert_eq!(s.budget_ns, 2_000_000);
    assert_eq!(unsafe { crom_schedule_set(&mut s, 99, 1) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_schedule_set(null_mut(), CROM_SCHEDULE_DEADLINE, 1) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_schedule_check(&s) }, CROM_OK);
}

// Verifies SR-41.
#[test]
fn structs_are_read_and_written_no_further_than_their_size() {
    // Aud-23: a program built against a later 1.x passes a longer struct, one built against
    // an earlier one a shorter one; the library takes what it knows and writes no further.
    #[repr(C)]
    struct Longer {
        options: crom_options_t,
        later: [u64; 4],
    }
    let size = std::mem::size_of::<crom_options_t>();
    // Written: no further than the size it says, and that size stays.
    let mut longer =
        Longer { options: crom_options_t { size: size + 32, ..options_default() }, later: [0xAAAA_AAAA_AAAA_AAAA; 4] };
    assert_eq!(unsafe { crom_options_default(&mut longer.options) }, CROM_OK, "{}", last_error());
    assert_eq!(
        (longer.options.size, longer.options.max_readers, longer.later),
        (size + 32, 64, [0xAAAA_AAAA_AAAA_AAAA; 4])
    );
    // Read: the fields this side knows, whatever comes after.
    let dir = TestDir::new();
    let component = dir.component("sized");
    let (name, ty) = (c("/sized"), c(TYPE));
    let mut output = null_mut();
    longer.options.capacity = 256;
    let status = unsafe { crom_connect_out(component, name.as_ptr(), ty.as_ptr(), &longer.options, &mut output) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    unsafe { crom_out_destroy(output) };
    // Smaller than the struct of 1.0 (48 bytes: `wait_free` came in 1.14), or not set: refused,
    // saying why.
    for wrong in [0, 8, 47] {
        let mut short = options_default();
        short.size = wrong;
        let mut output = null_mut();
        let status = unsafe { crom_connect_out(component, name.as_ptr(), ty.as_ptr(), &short, &mut output) };
        assert_eq!(status, CROM_ERR_ARGUMENT, "{wrong}");
        assert!(last_error().contains("is its size set"), "{}", last_error());
        assert!(output.is_null());
        assert_eq!(unsafe { crom_options_default(&mut short) }, CROM_ERR_ARGUMENT);
        assert_eq!(short.size, wrong, "a refused struct is left as it was");
    }
    unsafe { crom_component_destroy(component) };
    // The versions: major.minor, as the header says.
    assert_eq!((crom_abi_major(), crom_abi_minor()), (ABI_MAJOR, ABI_MINOR));
}

#[test]
fn the_core_refuses_bytes_that_are_no_cdr_message_for_every_language() {
    // D-163: a generic output takes a CDR message of its type, header included.
    let t = TestDir::new();
    let component = t.component("writer");
    let out = connect_out(component, "/raw_bytes", None);
    let mut seq = 0;
    unsafe {
        assert_eq!(crom_out_set(out, b"hello".as_ptr(), 5, &mut seq), CROM_ERR_ARGUMENT);
        assert!(last_error().contains("not a little-endian CDR message"), "{}", last_error());
        assert_eq!(crom_out_set(out, [0u8, 1].as_ptr(), 2, &mut seq), CROM_ERR_ARGUMENT, "shorter than its header");
        assert_eq!(crom_out_set(out, [1u8, 0, 0, 0].as_ptr(), 4, &mut seq), CROM_ERR_ARGUMENT, "big-endian");
        let good = [0u8, 1, 0, 0, 1, 0, 0, 0, b'x', 0];
        assert_eq!(crom_out_set(out, good.as_ptr(), good.len(), &mut seq), CROM_OK, "{}", last_error());
        crom_out_destroy(out);
        crom_component_destroy(component);
    }
}

#[test]
fn at_most_in_hertz_no_period_without_a_clock_and_services_by_start_are_the_cores() {
    let mut schedule = crom_schedule_t { size: std::mem::size_of::<crom_schedule_t>(), ..Default::default() };
    unsafe {
        assert_eq!(crom_schedule_hz(10.0, &mut schedule), CROM_OK);
        assert_eq!(crom_schedule_at_most_hz(&mut schedule, 50.0), CROM_OK);
        assert_eq!(schedule.at_most_ns, 20_000_000);
        assert_eq!(crom_schedule_at_most_hz(&mut schedule, 0.0), CROM_ERR_ARGUMENT);
        assert_eq!(crom_schedule_at_most_hz(&mut schedule, 1e-30), CROM_ERR_ARGUMENT, "past a day");
        assert_eq!(crom_schedule_at_most_hz(null_mut(), 5.0), CROM_ERR_ARGUMENT);
        let mut old = crom_schedule_t { size: 64, ..Default::default() };
        assert_eq!(crom_schedule_at_most_hz(&mut old, 5.0), CROM_ERR_ARGUMENT, "before 1.10");
        // No period, no clock: valid; no period with a clock: not.
        schedule.period_ns = 0;
        assert_ne!(crom_schedule_check(&schedule), CROM_OK);
        schedule.run_flags = CROM_RUN_WITHOUT_CLOCK | CROM_RUN_ON_NEW_DATA;
        assert_eq!(crom_schedule_check(&schedule), CROM_OK, "{}", last_error());
        schedule.lifecycle_services = CROM_LIFECYCLE_SERVICES_BY_START;
        assert_eq!(crom_schedule_check(&schedule), CROM_OK);
        schedule.lifecycle_services = 9;
        assert_eq!(crom_schedule_check(&schedule), CROM_ERR_ARGUMENT);
    }
}

#[test]
fn a_test_domain_and_a_fake_daemon_come_from_the_core() {
    let (mut dir, mut id) = (null_mut(), 0u32);
    unsafe {
        assert_eq!(crom_testing_domain_create(&mut dir, &mut id), CROM_OK);
        let path = CStr::from_ptr(dir).to_string_lossy().into_owned();
        crom_string_free(dir);
        assert!(std::path::Path::new(&path).is_dir(), "{path}");
        let c_dir = c(&path);
        let mut daemon = null_mut();
        assert_eq!(crom_testing_fake_daemon_create(c_dir.as_ptr(), id, &mut daemon), CROM_OK, "{}", last_error());
        let mut second = null_mut();
        assert_ne!(crom_testing_fake_daemon_create(c_dir.as_ptr(), id, &mut second), CROM_OK, "held");
        crom_testing_fake_daemon_destroy(daemon);
        let mut third = null_mut();
        assert_eq!(crom_testing_fake_daemon_create(c_dir.as_ptr(), id, &mut third), CROM_OK);
        crom_testing_fake_daemon_destroy(third);
        crom_testing_fake_daemon_destroy(null_mut());
        assert_eq!(crom_testing_domain_create(null_mut(), &mut id), CROM_ERR_ARGUMENT);
        assert_eq!(crom_testing_fake_daemon_create(null(), id, &mut third), CROM_ERR_ARGUMENT);
        std::fs::remove_dir_all(&path).unwrap();
    }
}

// D-166: what crom_in_take hands out is the value unless crom_in_settle refuses it; the input
// then keeps what it had, with its information and its expiry.
#[test]
fn a_value_refused_by_its_decoder_leaves_the_input_as_it_was() {
    let t = TestDir::new();
    let component = t.component("node");
    let options = crom_options_t { valid_for_ns: 100_000_000, ..options_default_c() };
    let out = connect_out(component, "/cmd", Some(options));
    let input = connect_in(component, "/cmd");
    let mut info = crom_sample_info_t { size: std::mem::size_of::<crom_sample_info_t>(), ..Default::default() };
    let (mut available, mut expired) = (true, false);
    unsafe {
        assert_eq!(crom_in_settle(input, false, &mut info, &mut available), CROM_OK);
        assert!(!available, "nothing yet");
        let generation = info.generation;
        assert_eq!(crom_in_settle(input, true, &mut info, &mut available), CROM_ERR_ARGUMENT, "nothing to refuse");
        set(out, b"\x02\0\0\0A\0");
        let (_, a) = sample(crom_in_take, input).unwrap();
        assert_eq!((a.seq, a.generation), (1, generation));
        assert_eq!(crom_in_settle(input, false, &mut info, &mut available), CROM_OK);
        assert!(available && info.seq == 1);
        std::thread::sleep(std::time::Duration::from_millis(160));
        assert_eq!(crom_in_expired(input, &mut expired), CROM_OK);
        assert!(expired);
        // A sample its decoder cannot read: refused, the input as it was.
        set(out, b"");
        assert!(sample(crom_in_take, input).is_some());
        assert_eq!(crom_in_settle(input, true, &mut info, &mut available), CROM_OK);
        assert!(available && info.seq == 1);
        assert_eq!(crom_in_expired(input, &mut expired), CROM_OK);
        assert!(expired, "A keeps its own expiry");
        assert!(sample(crom_in_take, input).is_none(), "never offered again");
        assert!(sample(crom_in_latest, input).is_none(), "not even as the newest");
        // Counted, as the core counts it (D-166): no state of the bindings.
        assert_eq!((crom_in_refused(input), crom_in_invalid_times(input)), (1, 0));
        assert_eq!((crom_in_refused(null()), crom_in_invalid_times(null())), (0, 0));
        // Outside a real-time cycle no read is busy (D-177).
        assert_eq!((crom_in_busy(input), crom_in_busy(null())), (0, 0));
        // The freshness contract, from the core.
        assert_eq!(crom_in_max_age(input), -1);
        assert_eq!(crom_in_set_max_age(input, 250_000_000), CROM_OK);
        assert_eq!(crom_in_max_age(input), 250_000_000);
        assert_eq!(crom_in_set_max_age(input, -1), CROM_OK);
        assert_eq!((crom_in_max_age(input), crom_in_max_age(null())), (-1, -1));
        assert_eq!(crom_in_settle(null_mut(), false, &mut info, &mut available), CROM_ERR_ARGUMENT);
        assert_eq!(crom_in_settle(input, false, null_mut(), &mut available), CROM_ERR_ARGUMENT);
        assert_eq!(crom_in_settle(input, false, &mut info, null_mut()), CROM_ERR_ARGUMENT);
        // A remap: another generation, no value, and its topic as it is now.
        let empty = c("/empty");
        assert_eq!(crom_in_remap(input, empty.as_ptr(), CROM_REMAP_AT_ONCE, null_mut()), CROM_OK);
        assert_eq!(crom_in_settle(input, false, &mut info, &mut available), CROM_OK);
        assert!(!available && info.generation != generation);
        assert_eq!(CStr::from_ptr(crom_in_topic(input)).to_str(), Ok("/empty"));
        crom_in_destroy(input);
        crom_out_destroy(out);
        crom_component_destroy(component);
    }
}

fn options_default_c() -> crom_options_t {
    let mut o = crom_options_t { size: std::mem::size_of::<crom_options_t>(), ..unsafe { std::mem::zeroed() } };
    assert_eq!(unsafe { crom_options_default(&mut o) }, CROM_OK);
    o
}

// D-166: a drain whose decoder accepts or refuses each sample.
#[test]
fn a_drain_each_accepts_only_what_its_decoder_reads() {
    unsafe extern "C" fn decode(
        data: *const u8,
        len: usize,
        info: *const crom_sample_info_t,
        user: *mut c_void,
    ) -> i32 {
        // SAFETY: what the library gives for the call.
        let (bytes, info, seen) =
            unsafe { (std::slice::from_raw_parts(data, len), &*info, &mut *user.cast::<Vec<u64>>()) };
        seen.push(info.seq);
        if bytes.len() > 4 {
            CROM_OK
        } else {
            CROM_ERR_MESSAGE
        }
    }
    let t = TestDir::new();
    let component = t.component("node");
    let options = crom_options_t { history: 8, ..options_default_c() };
    let out = connect_out(component, "/h", Some(options));
    let input = connect_in(component, "/h");
    let mut seen: Vec<u64> = vec![];
    let mut count = 0usize;
    let mut info = crom_sample_info_t { size: std::mem::size_of::<crom_sample_info_t>(), ..Default::default() };
    let mut available = false;
    unsafe {
        set(out, b"\x02\0\0\0A\0");
        set(out, b"");
        let user = (&mut seen as *mut Vec<u64>).cast::<c_void>();
        assert_eq!(crom_in_drain_each(input, Some(decode), user, &mut count), CROM_OK, "{}", last_error());
        assert_eq!((seen.as_slice(), count), (&[1, 2][..], 1));
        assert_eq!(crom_in_refused(input), 1, "what its decoder refused");
        assert_eq!(crom_in_settle(input, false, &mut info, &mut available), CROM_OK);
        assert!(available && info.seq == 1, "the last one it accepted");
        // Without a count, it drains all the same.
        set(out, b"\x02\0\0\0B\0");
        assert_eq!(crom_in_drain_each(input, Some(decode), user, null_mut()), CROM_OK);
        assert_eq!(seen.last(), Some(&3));
        assert_eq!(crom_in_drain_each(input, None, null_mut(), &mut count), CROM_ERR_ARGUMENT);
        assert_eq!(crom_in_drain_each(null_mut(), Some(decode), user, &mut count), CROM_ERR_ARGUMENT);
        crom_in_destroy(input);
        crom_out_destroy(out);
        crom_component_destroy(component);
    }
}

// D-166 (I20): one conversion of a duration, strict, for every language.
#[test]
fn a_duration_is_converted_by_the_core() {
    let what = c("valid_for");
    let mut ns = -1i64;
    unsafe {
        assert_eq!(crom_duration_ns(0.3, what.as_ptr(), &mut ns), CROM_OK);
        assert_eq!(ns, 300_000_000);
        assert_eq!(crom_duration_ns(0.0, what.as_ptr(), &mut ns), CROM_OK);
        assert_eq!(ns, 0);
        assert_eq!(crom_duration_ns(5e-10, what.as_ptr(), &mut ns), CROM_OK);
        assert_eq!(ns, 1);
        for bad in [1e-10, -1e-9, f64::NAN, f64::INFINITY, -f64::INFINITY, 1e300] {
            assert_eq!(crom_duration_ns(bad, what.as_ptr(), &mut ns), CROM_ERR_ARGUMENT, "{bad}");
            assert!(last_error().contains("valid_for"), "{}", last_error());
        }
        assert_eq!(crom_duration_ns(1.0, null(), &mut ns), CROM_ERR_ARGUMENT);
        assert_eq!(crom_duration_ns(1.0, what.as_ptr(), null_mut()), CROM_ERR_ARGUMENT);
    }
}

// What a publisher outside CROM sent (ABI 1.15, D-197): published as it is, and what was learnt
// of its clock is text to free, null when nothing was.
#[test]
fn what_came_from_outside_is_published_and_what_its_clock_taught_is_said_once() {
    let dir = TestDir::new();
    let component = dir.component("bridge");
    let out = connect_out(component, "/outside", None);
    let input = connect_in(component, "/outside");
    let message = [&HEADER[..], b"\x05\0\0\0base\0"].concat();
    let wall = || std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos() as i64;
    let put = |out: *mut crom_out_t, message: &[u8], gid: u8, sent: i64| {
        let (mut seq, mut said) = (0u64, null_mut::<c_char>());
        let gid = [gid; 16];
        let status = unsafe {
            crom_out_set_outside(out, message.as_ptr(), message.len(), gid.as_ptr(), sent, &mut seq, &mut said)
        };
        assert_eq!(status, CROM_OK, "{}", last_error());
        let text = (!said.is_null()).then(|| unsafe { CStr::from_ptr(said) }.to_string_lossy().into_owned());
        unsafe { crom_string_free(said) };
        (seq, text)
    };
    // A publisher whose clock is this machine's: nothing to say.
    assert_eq!(put(out, &message, 7, wall()), (1, None));
    assert_eq!(sample(crom_in_take, input).map(|(bytes, _)| bytes), Some(message[4..].to_vec()));
    // One whose clock is 1.5 s behind, of a type with a header (where ROS 2 says it has one):
    // said when it is learnt, not with every message.
    let (topic, ty, mut stamped) = (c("/stamped"), c("std_msgs/msg/Header"), null_mut());
    if unsafe { crom_connect_out(component, topic.as_ptr(), ty.as_ptr(), null(), &mut stamped) } == CROM_OK {
        let said: Vec<String> = (0..40)
            .filter_map(|_| {
                std::thread::sleep(std::time::Duration::from_millis(40));
                let sent = wall() - 1_500_000_000;
                let stamp = sent - 10_000_000;
                let mut header = HEADER.to_vec();
                header.extend_from_slice(&((stamp / 1_000_000_000) as i32).to_le_bytes());
                header.extend_from_slice(&((stamp % 1_000_000_000) as u32).to_le_bytes());
                header.extend_from_slice(b"\x05\0\0\0base\0");
                put(stamped, &header, 8, sent).1
            })
            .collect();
        assert_eq!(said.len(), 1, "{said:?}");
        assert!(said[0].contains("a clock outside is") && said[0].ends_with('\n'), "{said:?}");
    } else {
        eprintln!("the ROS 2 messages are not installed here: a clock that is off is not tried");
    }
    // Every pointer is optional but the data and who sent it.
    let gid = [9u8; 16];
    unsafe {
        let data = message.as_ptr();
        assert_eq!(
            crom_out_set_outside(out, data, message.len(), gid.as_ptr(), wall(), null_mut(), null_mut()),
            CROM_OK
        );
        assert_eq!(
            crom_out_set_outside(out, data, message.len(), null(), wall(), null_mut(), null_mut()),
            CROM_ERR_ARGUMENT
        );
        assert_eq!(
            crom_out_set_outside(out, null(), 0, gid.as_ptr(), wall(), null_mut(), null_mut()),
            CROM_ERR_ARGUMENT
        );
        crom_in_destroy(input);
        crom_out_destroy(out);
        crom_out_destroy(stamped);
        crom_component_destroy(component);
    }
}

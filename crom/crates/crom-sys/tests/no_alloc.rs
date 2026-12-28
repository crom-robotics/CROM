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

//! A real-time cycle through the C interface (what the C++, Ada and TypeScript bindings call)
//! does not allocate in steady state: the transforms it takes in when it begins, lookups,
//! outputs set every cycle and drains of histories that lose messages, also by a decoder.

use crom_c::*;
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::ffi::{c_void, CStr, CString};
use std::ptr::{null, null_mut};

const MS: i64 = 1_000_000;
const T0: i64 = 1_000_000_000_000;
const TYPE: &str = "std_msgs/msg/String";

thread_local! {
    static TRACKING: Cell<bool> = const { Cell::new(false) };
    static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
}

struct Counting;

// CROM_ALLOC_BACKTRACE=1 prints where each counted allocation was made.
static BACKTRACES: std::sync::OnceLock<bool> = std::sync::OnceLock::new();

fn note() {
    if TRACKING.try_with(Cell::get).unwrap_or(false) {
        let _ = ALLOCATIONS.try_with(|n| n.set(n.get() + 1));
        if BACKTRACES.get() == Some(&true) {
            TRACKING.with(|t| t.set(false));
            eprintln!("allocation at:\n{}", std::backtrace::Backtrace::force_capture());
            TRACKING.with(|t| t.set(true));
        }
    }
}

// SAFETY: forwards every call to the system allocator unchanged.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        note();
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        note();
        unsafe { System.alloc_zeroed(layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        note();
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

fn allocations_in(body: impl FnOnce()) -> usize {
    BACKTRACES.get_or_init(|| std::env::var_os("CROM_ALLOC_BACKTRACE").is_some());
    let before = ALLOCATIONS.with(Cell::get);
    TRACKING.with(|t| t.set(true));
    body();
    TRACKING.with(|t| t.set(false));
    ALLOCATIONS.with(Cell::get) - before
}

fn c(text: &str) -> CString {
    CString::new(text).unwrap()
}

fn last_error() -> String {
    unsafe { CStr::from_ptr(crom_last_error()) }.to_str().unwrap().to_string()
}

fn planar(x: f64) -> crom_transform_t {
    let mut out = crom_transform_t { translation: [0.0; 3], rotation: [0.0; 4] };
    assert_eq!(unsafe { crom_transform_from_xy_yaw(x, 0.0, 0.0, &mut out) }, CROM_OK);
    out
}

// A std_msgs/msg/String of `text`, as CDR.
fn string(text: &str, out: &mut Vec<u8>) {
    out.clear();
    out.extend_from_slice(&[0, 1, 0, 0]);
    out.extend_from_slice(&(text.len() as u32 + 1).to_le_bytes());
    out.extend_from_slice(text.as_bytes());
    out.push(0);
}

unsafe extern "C" fn fill(buffer: *mut u8, capacity: usize, _user: *mut c_void) -> i64 {
    let message = [0u8, 1, 0, 0, 3, 0, 0, 0, b'o', b'k', 0];
    if capacity < message.len() {
        return message.len() as i64;
    }
    // SAFETY: the buffer has `capacity` writable bytes for the duration of the call.
    unsafe { std::ptr::copy_nonoverlapping(message.as_ptr(), buffer, message.len()) };
    message.len() as i64
}

unsafe extern "C" fn accept(
    _data: *const u8,
    _len: usize,
    _info: *const crom_sample_info_t,
    user: *mut c_void,
) -> crom_status_t {
    // SAFETY: `user` is the count of the test.
    unsafe { *(user as *mut usize) += 1 };
    CROM_OK
}

unsafe extern "C" fn received(_data: *const u8, _len: usize, info: *const crom_sample_info_t, user: *mut c_void) {
    // SAFETY: `user` is the (count, lost) pair of the test, `info` valid for the call.
    let (count, lost) = unsafe { &mut *(user as *mut (usize, u64)) };
    *count += 1;
    *lost += unsafe { (*info).lost };
}

// Two writers of transforms, a buffer the cycles take them into, an output set as a copy
// and one set in place every cycle, and a drain of two histories, one of which loses four
// messages a cycle; and a second input of the same topic drained by a decoder.
// Verifies SR-30.
#[test]
fn a_real_time_cycle_through_the_c_interface_does_not_allocate() {
    let dir = format!("/dev/shm/crom-sys-noalloc-{}", std::process::id());
    let _ = std::fs::remove_dir_all(&dir);
    let c_dir = c(&dir);
    let component = |name: &str| {
        let (name, mut made) = (c(name), null_mut());
        let status = unsafe { crom_component_create_in(name.as_ptr(), null(), 6, c_dir.as_ptr(), &mut made) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        made
    };
    let (nav, odom, localizer) = (component("nav"), component("odom"), component("localizer"));
    let (mut odom_tf, mut localizer_tf, mut tf) = (null_mut(), null_mut(), null_mut());
    unsafe {
        assert_eq!(crom_tf_broadcaster_create(odom, &mut odom_tf), CROM_OK, "{}", last_error());
        assert_eq!(crom_tf_broadcaster_create(localizer, &mut localizer_tf), CROM_OK, "{}", last_error());
        assert_eq!(crom_tf_create(nav, &mut tf), CROM_OK, "{}", last_error());
        // A short past: the buffer is at its steady size within the warm-up.
        assert_eq!(crom_tf_set_cache(tf, 200 * MS), CROM_OK);
    }
    let (ty, cmd_topic, raw_topic, data_topic) = (c(TYPE), c("/cmd"), c("/raw"), c("/data"));
    // SAFETY: plain numbers; crom_options_default fills them in.
    let mut opts = crom_options_t { size: std::mem::size_of::<crom_options_t>(), ..unsafe { std::mem::zeroed() } };
    assert_eq!(unsafe { crom_options_default(&mut opts) }, CROM_OK);
    let (mut cmd, mut raw, mut losing, mut keeping, mut input, mut decoded) =
        (null_mut(), null_mut(), null_mut(), null_mut(), null_mut(), null_mut());
    unsafe {
        assert_eq!(
            crom_connect_out(nav, cmd_topic.as_ptr(), ty.as_ptr(), null(), &mut cmd),
            CROM_OK,
            "{}",
            last_error()
        );
        assert_eq!(
            crom_connect_out(nav, raw_topic.as_ptr(), ty.as_ptr(), null(), &mut raw),
            CROM_OK,
            "{}",
            last_error()
        );
        // Room for eight of its messages: twelve a cycle lose four.
        (opts.capacity, opts.fixed, opts.history) = (32, 1, 8);
        assert_eq!(
            crom_connect_out(odom, data_topic.as_ptr(), ty.as_ptr(), &opts, &mut losing),
            CROM_OK,
            "{}",
            last_error()
        );
        opts.history = 64;
        let status = crom_connect_out(localizer, data_topic.as_ptr(), ty.as_ptr(), &opts, &mut keeping);
        assert_eq!(status, CROM_OK, "{}", last_error());
        assert_eq!(
            crom_connect_in(nav, data_topic.as_ptr(), ty.as_ptr(), null(), &mut input),
            CROM_OK,
            "{}",
            last_error()
        );
        assert_eq!(
            crom_connect_in(nav, data_topic.as_ptr(), ty.as_ptr(), null(), &mut decoded),
            CROM_OK,
            "{}",
            last_error()
        );
    }
    let schedule = crom_schedule_t {
        size: std::mem::size_of::<crom_schedule_t>(),
        period_ns: MS,
        realtime: CROM_REALTIME_IF_PERMITTED,
        ..Default::default()
    };
    let mut cycle = null_mut();
    assert_eq!(unsafe { crom_cycle_create(nav, &schedule, &mut cycle) }, CROM_OK, "{}", last_error());
    let (map, odom_frame, base, laser) = (c("map"), c("odom"), c("base_link"), c("laser"));
    unsafe { crom_tf_send_static(localizer_tf, base.as_ptr(), laser.as_ptr(), &planar(0.2)) };
    let (mut message, mut drained, mut accepted) = (Vec::with_capacity(64), (0usize, 0u64), 0usize);
    let mut round = |n: i64| {
        for k in 0..10 {
            let at = T0 + (n * 10 + k) * MS;
            unsafe {
                assert_eq!(
                    crom_tf_send(odom_tf, odom_frame.as_ptr(), base.as_ptr(), at, &planar(0.01 * k as f64)),
                    CROM_OK
                );
                assert_eq!(crom_tf_send(localizer_tf, map.as_ptr(), odom_frame.as_ptr(), at, &planar(1.0)), CROM_OK);
            }
        }
        string("twelve into eight", &mut message);
        for _ in 0..12 {
            assert_eq!(unsafe { crom_out_set(losing, message.as_ptr(), message.len(), null_mut()) }, CROM_OK);
        }
        for _ in 0..3 {
            assert_eq!(unsafe { crom_out_set(keeping, message.as_ptr(), message.len(), null_mut()) }, CROM_OK);
        }
        string("go", &mut message);
        allocations_in(|| {
            let mut tick = crom_tick_t { size: std::mem::size_of::<crom_tick_t>(), ..Default::default() };
            assert_eq!(unsafe { crom_cycle_begin(cycle, null(), 0, &mut tick) }, CROM_OK, "{}", last_error());
            assert_eq!(tick.kind, CROM_TICK_STEP);
            let mut found = crom_stamped_transform_t { transform: planar(0.0), stamp_ns: 0, extrapolated: false };
            let looked = unsafe { crom_tf_at(tf, map.as_ptr(), laser.as_ptr(), T0 + n * 10 * MS, &mut found) };
            assert!(n < 2 || looked == CROM_OK, "{}", last_error());
            unsafe {
                assert_eq!(crom_out_set(cmd, message.as_ptr(), message.len(), null_mut()), CROM_OK);
                assert_eq!(crom_out_set_with(raw, Some(fill), null_mut(), null_mut()), CROM_OK, "{}", last_error());
                let user = std::ptr::addr_of_mut!(drained).cast();
                assert_eq!(crom_in_drain(input, Some(received), user, null_mut()), CROM_OK, "{}", last_error());
                let (user, mut n) = (std::ptr::addr_of_mut!(accepted).cast(), 0usize);
                assert_eq!(crom_in_drain_each(decoded, Some(accept), user, &mut n), CROM_OK, "{}", last_error());
                assert!(n >= 11, "{n}");
                assert_eq!(crom_cycle_end(cycle, null(), 0), CROM_OK, "{}", last_error());
            }
        })
    };
    let warm: usize = (0..100).map(&mut round).sum();
    let counted: usize = (100..300).map(&mut round).sum();
    assert_eq!(counted, 0, "a real-time cycle through the C interface allocated (warm-up: {warm})");
    assert!(drained.0 >= 300 * 11 && drained.1 >= 200 * 4, "{drained:?}");
    assert!(accepted >= 300 * 11, "{accepted}");
    unsafe {
        crom_cycle_destroy(cycle);
        for output in [cmd, raw, losing, keeping] {
            crom_out_destroy(output);
        }
        crom_in_destroy(input);
        crom_in_destroy(decoded);
        crom_tf_destroy(tf);
        crom_tf_broadcaster_destroy(odom_tf);
        crom_tf_broadcaster_destroy(localizer_tf);
        for component in [nav, odom, localizer] {
            crom_component_destroy(component);
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}

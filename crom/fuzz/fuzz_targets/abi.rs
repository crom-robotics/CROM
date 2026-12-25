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

//! The arguments of the C interface (`crom-sys`, D-164): what a caller in C may give within
//! the contract of the header. NULL where a pointer is asked, text that is not UTF-8, sizes of
//! the sized structures (Aud-23) smaller than the library's, given in a block of exactly that
//! size (AddressSanitizer sees any read or write past it), byte buffers at odd addresses,
//! huge counts and lengths with NULL, and any interleaving of making, using and destroying
//! components, ports, shared values and mailboxes. Every call answers a status; never a crash,
//! never a read or write outside what was given. `cargo +nightly fuzz run abi`.
#![no_main]

use crom::MAX_EXCHANGE_BYTES;
use crom_c::*;
use libfuzzer_sys::arbitrary::{Arbitrary, Unstructured};
use libfuzzer_sys::fuzz_target;
use std::ffi::{c_char, CStr, CString};
use std::ptr::{null, null_mut};
use std::sync::OnceLock;

const TYPE: &CStr = c"std_msgs/msg/String";
const DOMAIN: u32 = 9;

// A store of its own, made once, removed at exit.
fn dir() -> &'static CString {
    static DIR: OnceLock<CString> = OnceLock::new();
    DIR.get_or_init(|| {
        let dir = std::env::temp_dir().join(format!("crom-fuzz-abi-{}", std::process::id()));
        let shm = format!("/dev/shm/crom-fuzz-abi-{}", std::process::id());
        let _ = std::fs::remove_dir_all(&shm);
        let _ = std::fs::remove_dir_all(&dir);
        std::env::set_var("CROM_AUTOSTART", "0");
        extern "C" fn clean() {
            let _ = std::fs::remove_dir_all(format!("/dev/shm/crom-fuzz-abi-{}", std::process::id()));
        }
        unsafe { libc_atexit(clean) };
        CString::new(shm).unwrap()
    })
}

extern "C" {
    #[link_name = "atexit"]
    fn libc_atexit(f: extern "C" fn()) -> i32;
}

// A text as C gives it: NULL, or any bytes up to the first NUL.
fn text(u: &mut Unstructured) -> Option<CString> {
    if u.ratio(1, 8).unwrap_or(false) {
        return None;
    }
    let bytes: Vec<u8> = Vec::arbitrary(u).unwrap_or_default();
    let cut = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    Some(CString::new(&bytes[..cut]).unwrap())
}

fn ptr(t: &Option<CString>) -> *const c_char {
    t.as_ref().map_or(null(), |t| t.as_ptr())
}

// A name CROM may take, or not.
fn name(u: &mut Unstructured, prefix: &str) -> CString {
    if u.ratio(1, 6).unwrap_or(false) {
        return text(u).unwrap_or_default();
    }
    CString::new(format!("{prefix}{}", u.int_in_range(0..=3u8).unwrap_or(0))).unwrap()
}

// A byte buffer at an address that is not aligned, holding `len` bytes.
struct Odd(Vec<u8>, usize);

impl Odd {
    fn new(u: &mut Unstructured) -> Self {
        let bytes: Vec<u8> = Vec::arbitrary(u).unwrap_or_default();
        let shift = usize::from(u.int_in_range(0..=7u8).unwrap_or(0));
        let mut v = vec![0u8; shift];
        v.extend_from_slice(&bytes);
        Odd(v, shift)
    }

    fn data(&self) -> *const u8 {
        self.0[self.1..].as_ptr()
    }

    fn len(&self) -> usize {
        self.0.len() - self.1
    }
}

// The capacity of a shared value: small, or any (usize::MAX, the bound and around it: whether
// it is any).
fn room(u: &mut Unstructured) -> (usize, bool) {
    match u.int_in_range(0..=5u8).unwrap_or(0) {
        0 => (usize::arbitrary(u).unwrap_or(usize::MAX), true),
        1 => (MAX_EXCHANGE_BYTES / 18 + usize::from(u8::arbitrary(u).unwrap_or(0)), true),
        _ => (usize::from(u16::arbitrary(u).unwrap_or(0)) << u.int_in_range(0..=4u8).unwrap_or(0), false),
    }
}

// Making an exchange never fails inside; more than its bound is an argument refused.
fn bounded(status: crom_status_t, over: bool) {
    assert_ne!(status, CROM_ERR_INTERNAL, "{:?}", unsafe { CStr::from_ptr(crom_last_error()) });
    if over {
        assert_eq!(status, CROM_ERR_ARGUMENT, "more than the bound is refused");
    }
}

// The last error is a NUL-terminated text that stays readable.
fn error_is_text() {
    let e = crom_last_error();
    assert!(!e.is_null());
    let _ = unsafe { CStr::from_ptr(e) }.to_bytes().len();
}

// Calls that need no domain: every one answers a status, whatever it is given.
fn alone(u: &mut Unstructured) {
    let what = text(u);
    let seconds = f64::from_bits(u64::arbitrary(u).unwrap_or(0));
    let mut ns = 0i64;
    let out = if u.ratio(1, 4).unwrap_or(false) { null_mut() } else { &mut ns as *mut i64 };
    let _ = unsafe { crom_duration_ns(seconds, ptr(&what), out) };
    let odd = Odd::new(u);
    let mut characters = 0usize;
    let (data, size) = match u.int_in_range(0..=2u8).unwrap_or(0) {
        0 => (odd.data().cast::<c_char>(), odd.len()),
        1 => (null(), 0),
        _ => (null(), usize::MAX),
    };
    let chars = if u.ratio(1, 4).unwrap_or(false) { null_mut() } else { &mut characters as *mut usize };
    let status = unsafe { crom_cdr_text(data, size, chars) };
    if !data.is_null() && status == CROM_OK && !chars.is_null() {
        let expected = std::str::from_utf8(&odd.0[odd.1..]).map(|t| t.chars().count());
        assert_eq!(Ok(characters), expected, "crom_cdr_text counts what it accepts");
    }
    let state = i32::arbitrary(u).unwrap_or(0);
    // NULL for a number that names none; otherwise a static text.
    for name in [crom_state_name(state), crom_transition_name(state)] {
        if !name.is_null() {
            assert!(!unsafe { CStr::from_ptr(name) }.to_bytes().is_empty());
        }
    }
    let ros_type = if u.ratio(1, 2).unwrap_or(false) { Some(TYPE.to_owned()) } else { text(u) };
    let mut room = 0usize;
    let given = usize::arbitrary(u).unwrap_or(0);
    let _ = unsafe { crom_type_room(ptr(&what), ptr(&ros_type), given, &mut room) };
    let _ = unsafe { crom_log_n(null_mut(), i32::arbitrary(u).unwrap_or(0), odd.data().cast(), odd.len()) };
    error_is_text();
}

// What may be alive in one run of the fuzzer, by the kind of handle.
#[derive(Default)]
struct Live {
    components: Vec<*mut crom_component_t>,
    outs: Vec<*mut crom_out_t>,
    ins: Vec<*mut crom_in_t>,
    shared: Vec<*mut crom_shared_t>,
    writers: Vec<*mut crom_shared_writer_t>,
    readers: Vec<*mut crom_shared_reader_t>,
    mailboxes: Vec<*mut crom_mailbox_t>,
    senders: Vec<*mut crom_mailbox_sender_t>,
    receivers: Vec<*mut crom_mailbox_receiver_t>,
}

fn pick<T: Copy>(u: &mut Unstructured, list: &[T]) -> Option<(usize, T)> {
    if list.is_empty() {
        return None;
    }
    let i = u.choose_index(list.len()).ok()?;
    Some((i, list[i]))
}

// Options of a size the caller says, in a block of exactly that size.
fn options(u: &mut Unstructured) -> Option<Vec<u8>> {
    if u.ratio(1, 3).unwrap_or(false) {
        return None;
    }
    let full = std::mem::size_of::<crom_options_t>();
    let size = usize::from(u.int_in_range(0..=full as u16).unwrap_or(full as u16));
    let mut block = vec![0u8; size.max(std::mem::size_of::<usize>())];
    let mut o: crom_options_t = unsafe { std::mem::zeroed() };
    unsafe { crom_options_default(&mut o) };
    o.size = size;
    o.capacity = usize::from(u.int_in_range(0..=4096u16).unwrap_or(0));
    o.history = u32::from(u.int_in_range(0..=4u8).unwrap_or(0));
    o.max_readers = u32::from(u.int_in_range(0..=4u8).unwrap_or(0));
    // Flags are bytes on this side: any value, not only 0 and 1.
    o.fixed = u8::arbitrary(u).unwrap_or(0);
    o.integrity = u8::arbitrary(u).unwrap_or(0);
    o.valid_for_ns = u64::arbitrary(u).unwrap_or(0);
    let bytes = unsafe { std::slice::from_raw_parts((&o as *const crom_options_t).cast::<u8>(), full) };
    let n = size.min(full);
    block[..n].copy_from_slice(&bytes[..n]);
    // The size itself is always there whole, whatever it says.
    block[..std::mem::size_of::<usize>()].copy_from_slice(&size.to_ne_bytes());
    Some(block)
}

// One step of a sequence of calls on the handles alive.
fn step(u: &mut Unstructured, live: &mut Live) -> bool {
    let Ok(op) = u.int_in_range(0..=17u8) else { return false };
    unsafe {
        match op {
            0 => {
                let (n, ns) = (name(u, "fz"), text(u));
                let mut c = null_mut();
                if crom_component_create_in(n.as_ptr(), ptr(&ns), DOMAIN, dir().as_ptr(), &mut c) == CROM_OK {
                    assert!(!c.is_null());
                    live.components.push(c);
                }
            }
            1 | 2 => {
                let Some((_, c)) = pick(u, &live.components) else { return true };
                let topic = name(u, "/fz_topic_");
                let ty = if u.ratio(1, 6).unwrap_or(false) { text(u) } else { Some(TYPE.to_owned()) };
                let o = options(u);
                let o_ptr = o.as_ref().map_or(null(), |b| b.as_ptr().cast::<crom_options_t>());
                if op == 1 {
                    let mut out = null_mut();
                    if crom_connect_out(c, topic.as_ptr(), ptr(&ty), o_ptr, &mut out) == CROM_OK {
                        live.outs.push(out);
                    }
                } else {
                    let mut input = null_mut();
                    if crom_connect_in(c, topic.as_ptr(), ptr(&ty), o_ptr, &mut input) == CROM_OK {
                        live.ins.push(input);
                    }
                }
            }
            3 => {
                let Some((_, out)) = pick(u, &live.outs) else { return true };
                let odd = Odd::new(u);
                let mut seq = 0u64;
                let (data, len) =
                    if u.ratio(1, 6).unwrap_or(false) { (null(), usize::MAX) } else { (odd.data(), odd.len()) };
                let _ = crom_out_set(out, data, len, &mut seq);
            }
            4 => {
                let Some((_, input)) = pick(u, &live.ins) else { return true };
                // A sample information of the size the caller knows, in a block of that size.
                let full = std::mem::size_of::<crom_sample_info_t>();
                let size = usize::from(u.int_in_range(8..=full as u16).unwrap_or(full as u16));
                let mut block = vec![0u8; size];
                block[..8].copy_from_slice(&size.to_ne_bytes());
                let (mut data, mut len, mut available) = (null(), 0usize, false);
                let info = if u.ratio(1, 4).unwrap_or(false) { null_mut() } else { block.as_mut_ptr().cast() };
                let status = if bool::arbitrary(u).unwrap_or(false) {
                    crom_in_take(input, &mut data, &mut len, info, &mut available)
                } else {
                    crom_in_latest(input, &mut data, &mut len, info, &mut available)
                };
                if status == CROM_OK && available {
                    // What it hands out is readable, whole.
                    let bytes = std::slice::from_raw_parts(data, len);
                    std::hint::black_box(bytes.iter().fold(0u8, |a, b| a ^ b));
                }
            }
            5 => {
                let Some((i, c)) = pick(u, &live.components) else { return true };
                live.components.swap_remove(i);
                // Its ports keep working and are destroyed on their own.
                crom_component_destroy(c);
            }
            6 => {
                let Some((i, out)) = pick(u, &live.outs) else { return true };
                live.outs.swap_remove(i);
                crom_out_destroy(out);
            }
            7 => {
                let Some((i, input)) = pick(u, &live.ins) else { return true };
                live.ins.swap_remove(i);
                crom_in_destroy(input);
            }
            8 => {
                let topic = text(u);
                if let Some((_, out)) = pick(u, &live.outs) {
                    let _ = crom_out_remap(out, ptr(&topic));
                }
                if let Some((_, input)) = pick(u, &live.ins) {
                    let mut switched = false;
                    let _ = crom_in_remap(input, ptr(&topic), 0, &mut switched);
                }
            }
            9 => {
                let n = text(u);
                let (capacity, any) = room(u);
                let mut s = null_mut();
                let status = crom_shared_create(ptr(&n), capacity, &mut s);
                bounded(status, capacity > MAX_EXCHANGE_BYTES);
                if status == CROM_OK {
                    // Any size is made and let go at once: the harness does not pile them up.
                    if any {
                        crom_shared_destroy(s)
                    } else {
                        live.shared.push(s)
                    }
                }
            }
            10 => {
                let Some((_, s)) = pick(u, &live.shared) else { return true };
                if bool::arbitrary(u).unwrap_or(false) {
                    let mut w = null_mut();
                    if crom_shared_writer(s, &mut w) == CROM_OK {
                        live.writers.push(w);
                    }
                } else {
                    let mut r = null_mut();
                    if crom_shared_reader(s, &mut r) == CROM_OK {
                        live.readers.push(r);
                    }
                }
            }
            11 => {
                if let Some((_, w)) = pick(u, &live.writers) {
                    let odd = Odd::new(u);
                    let mut seq = 0u64;
                    let (data, len) =
                        if u.ratio(1, 6).unwrap_or(false) { (null(), usize::MAX) } else { (odd.data(), odd.len()) };
                    let _ = crom_shared_publish(w, data, len, &mut seq);
                }
                if let Some((_, r)) = pick(u, &live.readers) {
                    let (mut data, mut len, mut seq, mut available) = (null(), 0usize, 0u64, false);
                    if crom_shared_get(r, &mut data, &mut len, &mut seq, &mut available) == CROM_OK && available {
                        std::hint::black_box(std::slice::from_raw_parts(data, len).iter().fold(0u8, |a, b| a ^ b));
                    }
                }
            }
            12 => {
                let n = text(u);
                let (capacity, size, any) = if u.ratio(1, 4).unwrap_or(false) {
                    (usize::arbitrary(u).unwrap_or(usize::MAX), usize::arbitrary(u).unwrap_or(usize::MAX), true)
                } else {
                    (
                        usize::from(u.int_in_range(0..=64u8).unwrap_or(0)),
                        usize::from(u.int_in_range(0..=512u16).unwrap_or(0)),
                        false,
                    )
                };
                let mut m = null_mut();
                let status = crom_mailbox_create(ptr(&n), capacity, size, &mut m);
                let over = capacity.checked_mul(size).map_or(true, |bytes| bytes > MAX_EXCHANGE_BYTES);
                bounded(status, over);
                if status == CROM_OK {
                    if any {
                        crom_mailbox_destroy(m)
                    } else {
                        live.mailboxes.push(m)
                    }
                }
            }
            13 => {
                let Some((_, m)) = pick(u, &live.mailboxes) else { return true };
                if bool::arbitrary(u).unwrap_or(false) {
                    let mut s = null_mut();
                    if crom_mailbox_sender(m, &mut s) == CROM_OK {
                        live.senders.push(s);
                    }
                } else {
                    let mut r = null_mut();
                    if crom_mailbox_receiver(m, &mut r) == CROM_OK {
                        live.receivers.push(r);
                    }
                }
            }
            14 => {
                if let Some((_, s)) = pick(u, &live.senders) {
                    let odd = Odd::new(u);
                    let mut sent = false;
                    let _ = crom_mailbox_send(s, odd.data(), odd.len(), &mut sent);
                }
                if let Some((_, r)) = pick(u, &live.receivers) {
                    let (mut data, mut len, mut available) = (null(), 0usize, false);
                    if crom_mailbox_take(r, &mut data, &mut len, &mut available) == CROM_OK && available {
                        std::hint::black_box(std::slice::from_raw_parts(data, len).iter().fold(0u8, |a, b| a ^ b));
                    }
                }
            }
            15 => {
                // The owners go first: what was made from them stays usable.
                if let Some((i, s)) = pick(u, &live.shared) {
                    live.shared.swap_remove(i);
                    crom_shared_destroy(s);
                }
                if let Some((i, m)) = pick(u, &live.mailboxes) {
                    live.mailboxes.swap_remove(i);
                    crom_mailbox_destroy(m);
                }
            }
            16 => {
                if let Some((i, w)) = pick(u, &live.writers) {
                    live.writers.swap_remove(i);
                    crom_shared_writer_destroy(w);
                }
                if let Some((i, r)) = pick(u, &live.receivers) {
                    live.receivers.swap_remove(i);
                    crom_mailbox_receiver_destroy(r);
                }
            }
            _ => alone(u),
        }
    }
    error_is_text();
    true
}

fn end(live: Live) {
    unsafe {
        live.outs.into_iter().for_each(|h| crom_out_destroy(h));
        live.ins.into_iter().for_each(|h| crom_in_destroy(h));
        live.components.into_iter().for_each(|h| crom_component_destroy(h));
        live.writers.into_iter().for_each(|h| crom_shared_writer_destroy(h));
        live.readers.into_iter().for_each(|h| crom_shared_reader_destroy(h));
        live.shared.into_iter().for_each(|h| crom_shared_destroy(h));
        live.senders.into_iter().for_each(|h| crom_mailbox_sender_destroy(h));
        live.receivers.into_iter().for_each(|h| crom_mailbox_receiver_destroy(h));
        live.mailboxes.into_iter().for_each(|h| crom_mailbox_destroy(h));
    }
}

fuzz_target!(|bytes: &[u8]| {
    let _ = dir();
    let mut u = Unstructured::new(bytes);
    let mut live = Live::default();
    let mut steps = 0;
    while steps < 32 && step(&mut u, &mut live) {
        steps += 1;
    }
    end(live);
});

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

//! Services through the C interface: good use and misuse.

use crom_c::*;
use std::ffi::{c_void, CStr, CString};
use std::path::PathBuf;
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicU32, Ordering};

const TYPE: &str = "example_interfaces/srv/AddTwoInts";
const SECOND: i64 = 1_000_000_000;

struct Test {
    dir: PathBuf,
    component: *mut crom_component_t,
}

impl Test {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-sys-service-{}-{}",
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

    fn server(&self, name: &str) -> *mut crom_server_t {
        let (name, ty) = (c(name), c(TYPE));
        let mut server = null_mut();
        let status = unsafe { crom_serve(self.component, name.as_ptr(), ty.as_ptr(), null(), &mut server) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        server
    }

    fn client(&self, name: &str) -> *mut crom_client_t {
        let (name, ty) = (c(name), c(TYPE));
        let mut client = null_mut();
        let status = unsafe { crom_client_create(self.component, name.as_ptr(), ty.as_ptr(), null(), &mut client) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        client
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

// A message of 64-bit numbers, in CDR.
fn encode(values: &[i64]) -> Vec<u8> {
    let mut out = vec![0, 1, 0, 0];
    for v in values {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out
}

fn decode(bytes: &[u8]) -> Vec<i64> {
    bytes[4..].chunks_exact(8).map(|b| i64::from_le_bytes(b.try_into().unwrap())).collect()
}

fn call(client: *mut crom_client_t, values: &[i64]) -> u64 {
    let (bytes, mut seq) = (encode(values), 0);
    let status = unsafe { crom_client_call(client, bytes.as_ptr(), bytes.len(), &mut seq) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    seq
}

fn take_request(server: *mut crom_server_t) -> Option<(Vec<i64>, crom_ticket_t)> {
    let (mut data, mut len, mut ticket, mut available) = (null(), 0, crom_ticket_t::default(), false);
    let status = unsafe { crom_server_take(server, &mut data, &mut len, &mut ticket, &mut available) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    available.then(|| (decode(unsafe { std::slice::from_raw_parts(data, len) }), ticket))
}

fn take_answer(client: *mut crom_client_t) -> Option<(u64, Vec<i64>)> {
    let (mut data, mut len, mut seq, mut available) = (null(), 0, 0, false);
    let status = unsafe { crom_client_take(client, &mut data, &mut len, &mut seq, &mut available) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    available.then(|| (seq, decode(unsafe { std::slice::from_raw_parts(data, len) })))
}

fn reply(server: *mut crom_server_t, ticket: &crom_ticket_t, values: &[i64]) {
    let bytes = encode(values);
    let status = unsafe { crom_server_reply(server, ticket, bytes.as_ptr(), bytes.len()) };
    assert_eq!(status, CROM_OK, "{}", last_error());
}

fn wait(server: *mut crom_server_t, timeout_ns: i64) -> bool {
    let mut pending = false;
    assert_eq!(unsafe { crom_server_wait(server, timeout_ns, &mut pending) }, CROM_OK, "{}", last_error());
    pending
}

#[test]
fn the_time_of_a_call_with_none_given_is_the_one_of_the_core() {
    assert_eq!(crom_service_timeout(), 5_000_000_000);
    assert_eq!(crom_service_timeout(), crom::SERVICE_TIMEOUT.as_nanos() as i64);
    assert_eq!(crom_action_timeout(), 60_000_000_000);
    assert_eq!(crom_action_timeout(), crom::ACTION_TIMEOUT.as_nanos() as i64);
}

#[test]
fn a_server_waits_for_a_request() {
    let t = Test::new();
    let (server, client) = (t.server("/add"), t.client("/add"));
    let started = std::time::Instant::now();
    assert!(!wait(server, 50_000_000));
    assert!(started.elapsed() >= std::time::Duration::from_millis(50));
    assert!(!wait(server, 0));
    call(client, &[2, 3]);
    assert!(wait(server, 5_000_000_000));
    assert!(wait(server, 0), "pending until taken");
    let (numbers, ticket) = take_request(server).unwrap();
    reply(server, &ticket, &[numbers[0] + numbers[1]]);
    assert!(!wait(server, 0));
    let mut pending = true;
    unsafe {
        assert_eq!(crom_server_wait(null_mut(), 0, &mut pending), CROM_ERR_ARGUMENT);
        assert_eq!(crom_server_wait(server, 0, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_server_wait(server, -1, &mut pending), CROM_ERR_ARGUMENT);
        assert!(last_error().contains("negative"), "{}", last_error());
        crom_server_destroy(server);
        crom_client_destroy(client);
    }
}

fn ready(client: *mut crom_client_t) -> bool {
    let mut ready = false;
    assert_eq!(unsafe { crom_client_ready(client, &mut ready) }, CROM_OK, "{}", last_error());
    ready
}

#[test]
fn requests_are_answered_in_order_and_each_client_gets_its_own() {
    let t = Test::new();
    let (one, other) = (t.client("/add"), t.client("/add"));
    assert!(!ready(one));
    assert!(take_answer(one).is_none());
    let server = t.server("/add");
    assert!(ready(one) && ready(other));
    assert!(take_request(server).is_none());

    let first = call(one, &[2, 3]);
    let second = call(one, &[10, 20]);
    let third = call(other, &[-4, 4]);
    assert_eq!((first, second, third), (1, 2, 1));
    let mut served = 0;
    while let Some((numbers, ticket)) = take_request(server) {
        reply(server, &ticket, &[numbers[0] + numbers[1]]);
        served += 1;
    }
    assert_eq!(served, 3);
    assert_eq!(take_answer(one), Some((1, vec![5])));
    assert_eq!(take_answer(one), Some((2, vec![30])));
    assert_eq!(take_answer(one), None);
    assert_eq!(take_answer(other), Some((1, vec![0])));
    assert_eq!(take_answer(other), None);

    // An empty request and an empty answer are a request and an answer.
    let mut seq = 0;
    assert_eq!(unsafe { crom_client_call(one, null(), 0, &mut seq) }, CROM_OK, "{}", last_error());
    let (mut data, mut len, mut ticket, mut available) = (null(), 7, crom_ticket_t::default(), false);
    assert_eq!(unsafe { crom_server_take(server, &mut data, &mut len, &mut ticket, &mut available) }, CROM_OK);
    assert!(available);
    assert_eq!((len, ticket.seq), (0, 3));
    assert_eq!(unsafe { crom_server_reply(server, &ticket, null(), 0) }, CROM_OK, "{}", last_error());
    let (mut answered, mut available) = (0, false);
    assert_eq!(unsafe { crom_client_take(one, &mut data, &mut len, &mut answered, &mut available) }, CROM_OK);
    assert!(available);
    assert_eq!((len, answered), (0, 3));
    // The number of a request may be left out.
    let bytes = encode(&[1, 1]);
    assert_eq!(unsafe { crom_client_call(one, bytes.as_ptr(), bytes.len(), null_mut()) }, CROM_OK);

    unsafe {
        crom_server_destroy(server);
        assert!(!ready(one));
        crom_client_destroy(one);
        crom_client_destroy(other);
    }
}

#[test]
fn waiting_for_an_answer_from_another_thread() {
    let t = Test::new();
    let client = t.client("/add");
    let mut arrived = true;
    // Nothing was asked: the wait ends by itself.
    assert_eq!(unsafe { crom_client_wait(client, 20_000_000, &mut arrived) }, CROM_OK, "{}", last_error());
    assert!(!arrived);
    // A negative wait is a mistake (D-118), not "do not wait".
    assert_eq!(unsafe { crom_client_wait(client, -5, &mut arrived) }, CROM_ERR_ARGUMENT);
    assert_eq!(unsafe { crom_client_wait(client, 0, &mut arrived) }, CROM_OK, "{}", last_error());
    assert!(!arrived);

    let server = t.server("/add") as usize;
    let number = call(client, &[20, 22]);
    let worker = std::thread::spawn(move || {
        let server = server as *mut crom_server_t;
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(20);
        loop {
            if let Some((numbers, ticket)) = take_request(server) {
                reply(server, &ticket, &[numbers.iter().sum()]);
                return true;
            }
            if std::time::Instant::now() > deadline {
                return false;
            }
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
    });
    let mut answer = None;
    for _ in 0..20 {
        assert_eq!(unsafe { crom_client_wait(client, SECOND, &mut arrived) }, CROM_OK, "{}", last_error());
        answer = take_answer(client);
        if answer.is_some() {
            break;
        }
    }
    assert!(worker.join().unwrap());
    assert_eq!(answer, Some((number, vec![42])));
    unsafe {
        crom_server_destroy(server as *mut crom_server_t);
        crom_client_destroy(client);
    }
}

#[test]
fn misuse_is_refused_and_harms_nobody() {
    let t = Test::new();
    let (name, ty) = (c("/add"), c(TYPE));
    let (mut server, mut client) = (null_mut(), null_mut());
    unsafe {
        // Missing arguments.
        assert_eq!(crom_serve(null_mut(), name.as_ptr(), ty.as_ptr(), null(), &mut server), CROM_ERR_ARGUMENT);
        assert_eq!(crom_serve(t.component, null(), ty.as_ptr(), null(), &mut server), CROM_ERR_ARGUMENT);
        assert_eq!(crom_serve(t.component, name.as_ptr(), null(), null(), &mut server), CROM_ERR_ARGUMENT);
        assert_eq!(crom_serve(t.component, name.as_ptr(), ty.as_ptr(), null(), null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_client_create(null_mut(), name.as_ptr(), ty.as_ptr(), null(), &mut client), CROM_ERR_ARGUMENT);
        assert_eq!(crom_client_create(t.component, name.as_ptr(), ty.as_ptr(), null(), null_mut()), CROM_ERR_ARGUMENT);
        // Names and types that are not.
        let (bad_name, bad_type, message_type) = (c("not a name"), c("nothing/srv/Nothing"), c("std_msgs/msg/String"));
        assert_ne!(crom_serve(t.component, bad_name.as_ptr(), ty.as_ptr(), null(), &mut server), CROM_OK);
        assert!(!last_error().is_empty());
        assert_ne!(crom_serve(t.component, name.as_ptr(), bad_type.as_ptr(), null(), &mut server), CROM_OK);
        assert_ne!(crom_client_create(t.component, name.as_ptr(), bad_type.as_ptr(), null(), &mut client), CROM_OK);
        assert_ne!(crom_serve(t.component, name.as_ptr(), message_type.as_ptr(), null(), &mut server), CROM_OK);
        assert!(server.is_null() && client.is_null());
    }

    let (server, client) = (t.server("/add"), t.client("/add"));
    let (mut data, mut len, mut ticket, mut available, mut seq) = (null(), 0, crom_ticket_t::default(), false, 0u64);
    let bytes = encode(&[1, 2]);
    unsafe {
        assert_eq!(crom_server_take(null_mut(), &mut data, &mut len, &mut ticket, &mut available), CROM_ERR_ARGUMENT);
        assert_eq!(crom_server_take(server, null_mut(), &mut len, &mut ticket, &mut available), CROM_ERR_ARGUMENT);
        assert_eq!(crom_server_take(server, &mut data, null_mut(), &mut ticket, &mut available), CROM_ERR_ARGUMENT);
        assert_eq!(crom_server_take(server, &mut data, &mut len, null_mut(), &mut available), CROM_ERR_ARGUMENT);
        assert_eq!(crom_server_take(server, &mut data, &mut len, &mut ticket, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_server_reply(null_mut(), &ticket, bytes.as_ptr(), bytes.len()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_server_reply(server, null(), bytes.as_ptr(), bytes.len()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_server_reply(server, &ticket, null(), 8), CROM_ERR_ARGUMENT);
        assert_eq!(crom_client_call(null_mut(), bytes.as_ptr(), bytes.len(), &mut seq), CROM_ERR_ARGUMENT);
        assert_eq!(crom_client_call(client, null(), 8, &mut seq), CROM_ERR_ARGUMENT);
        assert_eq!(crom_client_take(null_mut(), &mut data, &mut len, &mut seq, &mut available), CROM_ERR_ARGUMENT);
        assert_eq!(crom_client_take(client, null_mut(), &mut len, &mut seq, &mut available), CROM_ERR_ARGUMENT);
        assert_eq!(crom_client_take(client, &mut data, &mut len, null_mut(), &mut available), CROM_ERR_ARGUMENT);
        assert_eq!(crom_client_take(client, &mut data, &mut len, &mut seq, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_client_ready(null_mut(), &mut available), CROM_ERR_ARGUMENT);
        assert_eq!(crom_client_ready(client, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_client_wait(null_mut(), 0, &mut available), CROM_ERR_ARGUMENT);
        assert_eq!(crom_client_wait(client, 0, null_mut()), CROM_ERR_ARGUMENT);
        // Destroying nothing is harmless.
        crom_server_destroy(null_mut());
        crom_client_destroy(null_mut());
    }

    // A request larger than the service takes is refused, and the next one still goes.
    let huge = vec![0u8; 4 * 1024 * 1024];
    assert_eq!(unsafe { crom_client_call(client, huge.as_ptr(), huge.len(), &mut seq) }, CROM_ERR_TOO_LARGE);
    let number = call(client, &[1, 2]);
    assert_eq!(number, 1, "a refused request does not use a number");
    let (numbers, ticket) = take_request(server).expect("the request");
    assert_eq!(numbers, [1, 2]);
    assert_eq!(unsafe { crom_server_reply(server, &ticket, huge.as_ptr(), huge.len()) }, CROM_ERR_TOO_LARGE);
    // An answer to what nobody asked reaches nobody.
    reply(server, &crom_ticket_t { client: 99, seq: 1 }, &[7]);
    reply(server, &crom_ticket_t { client: ticket.client, seq: 50 }, &[8]);
    assert_eq!(take_answer(client), None);
    reply(server, &ticket, &[3]);
    // A second answer to one request is not handed out.
    reply(server, &ticket, &[4]);
    assert_eq!(take_answer(client), Some((1, vec![3])));
    assert_eq!(take_answer(client), None);

    // A server does not get what was asked before it started.
    call(client, &[5, 5]);
    unsafe { crom_server_destroy(server) };
    let again = t.server("/add");
    assert!(take_request(again).is_none());
    call(client, &[6, 6]);
    assert_eq!(take_request(again).map(|(numbers, _)| numbers), Some(vec![6, 6]));
    unsafe {
        crom_server_destroy(again);
        crom_client_destroy(client);
    }
}

struct Shared<T>(*mut T);
unsafe impl<T> Send for Shared<T> {}

#[test]
fn sending_and_waiting_for_the_answer_is_one_call_of_the_core() {
    let t = Test::new();
    let (server, client) = (t.server("/add"), t.client("/add"));
    let serving = Shared(server);
    // A server that answers the sum of what it is asked, once.
    let answerer = std::thread::spawn(move || {
        let server = serving;
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(10);
        while std::time::Instant::now() < deadline {
            if let Some((values, ticket)) = take_request(server.0) {
                reply(server.0, &ticket, &[values.iter().sum()]);
                return;
            }
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        panic!("no request came");
    });
    let request = encode(&[2, 3]);
    let (mut data, mut len, mut available) = (null(), 0, false);
    unsafe {
        let code = crom_client_call_wait(
            client,
            request.as_ptr(),
            request.len(),
            10_000_000_000,
            &mut data,
            &mut len,
            &mut available,
        );
        assert_eq!(code, CROM_OK, "{}", last_error());
        assert!(available);
        assert_eq!(decode(std::slice::from_raw_parts(data, len)), [5]);
    }
    answerer.join().unwrap();
    unsafe {
        // Nobody answers now: not available after the time given, and no error.
        let started = std::time::Instant::now();
        let code = crom_client_call_wait(
            client,
            request.as_ptr(),
            request.len(),
            50_000_000,
            &mut data,
            &mut len,
            &mut available,
        );
        assert_eq!(code, CROM_OK, "{}", last_error());
        assert!(!available && started.elapsed() >= std::time::Duration::from_millis(50));
        for code in [
            crom_client_call_wait(null_mut(), request.as_ptr(), request.len(), 0, &mut data, &mut len, &mut available),
            crom_client_call_wait(client, null(), 4, 0, &mut data, &mut len, &mut available),
            crom_client_call_wait(client, request.as_ptr(), request.len(), 0, null_mut(), &mut len, &mut available),
            crom_client_call_wait(client, request.as_ptr(), request.len(), 0, &mut data, null_mut(), &mut available),
            crom_client_call_wait(client, request.as_ptr(), request.len(), 0, &mut data, &mut len, null_mut()),
        ] {
            assert_eq!(code, CROM_ERR_ARGUMENT);
        }
        crom_client_destroy(client);
        crom_server_destroy(server);
    }
}

// D-163: the code of crom_server_serve. Adds the two numbers; refuses a request whose first
// number is 99 as unreadable, fails on 13, answers the rest.
unsafe extern "C" fn add_or_fail(
    _user: *mut c_void,
    request: *const u8,
    len: usize,
    reply: *mut crom_reply_t,
) -> crom_status_t {
    let values = decode(unsafe { std::slice::from_raw_parts(request, len) });
    match values.first() {
        Some(99) => CROM_ERR_MESSAGE,
        Some(13) => CROM_ERR_ARGUMENT,
        _ => {
            let sum = encode(&[values.iter().sum()]);
            unsafe { crom_reply_set(reply, sum.as_ptr(), sum.len()) }
        }
    }
}

#[test]
fn serve_answers_what_it_can_and_says_the_first_it_could_not() {
    let t = Test::new();
    let server = t.server("/serve_all");
    let client = t.client("/serve_all");
    let sent: Vec<u64> = [[1, 2], [99, 0], [13, 0], [3, 4]].iter().map(|v| call(client, v)).collect();
    // The requests arrive: wait for them all to be there.
    assert!(wait(server, SECOND));
    std::thread::sleep(std::time::Duration::from_millis(50));
    let (mut served, mut error) = (0usize, null_mut());
    let status = unsafe { crom_server_serve(server, Some(add_or_fail), null_mut(), &mut served, &mut error) };
    let said =
        if error.is_null() { String::new() } else { unsafe { CStr::from_ptr(error) }.to_string_lossy().into_owned() };
    unsafe { crom_string_free(error) };
    // Unreadable first: its status is the one returned; the two good ones answered.
    assert_eq!((status, served), (CROM_ERR_MESSAGE, 2), "{said}");
    assert!(said.contains("could not be read"), "{said}");
    let mut answers = Vec::new();
    for _ in 0..100 {
        while let Some(answer) = take_answer(client) {
            answers.push(answer);
        }
        if answers.len() == 2 {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    answers.sort();
    assert_eq!(answers, vec![(sent[0], vec![3]), (sent[3], vec![7])]);
    // Nothing waiting: nothing served, no failure; and what is refused.
    let status = unsafe { crom_server_serve(server, Some(add_or_fail), null_mut(), &mut served, null_mut()) };
    assert_eq!((status, served), (CROM_OK, 0));
    unsafe {
        assert_eq!(crom_server_serve(server, None, null_mut(), null_mut(), null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(
            crom_server_serve(null_mut(), Some(add_or_fail), null_mut(), null_mut(), null_mut()),
            CROM_ERR_ARGUMENT
        );
        assert_eq!(crom_reply_set(null_mut(), null(), 0), CROM_ERR_ARGUMENT);
        crom_client_destroy(client);
        crom_server_destroy(server);
    }
}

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

//! Actions through the C interface: good use and misuse.

use crom_c::*;
use std::ffi::{c_void, CStr, CString};
use std::path::PathBuf;
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicU32, Ordering};

const TYPE: &str = "example_interfaces/action/Fibonacci";

struct Test {
    dir: PathBuf,
    component: *mut crom_component_t,
}

impl Test {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-sys-action-{}-{}",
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

    fn server(&self, name: &str) -> *mut crom_action_server_t {
        let (name, ty, mut server) = (c(name), c(TYPE), null_mut());
        let status = unsafe { crom_serve_action(self.component, name.as_ptr(), ty.as_ptr(), null(), &mut server) };
        assert_eq!(status, CROM_OK, "{}", last_error());
        server
    }

    fn client(&self, name: &str) -> *mut crom_action_client_t {
        let (name, ty, mut client) = (c(name), c(TYPE), null_mut());
        let status =
            unsafe { crom_action_client_create(self.component, name.as_ptr(), ty.as_ptr(), null(), &mut client) };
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

// A goal: the order. A result, or news: the sequence.
fn goal(order: i32) -> Vec<u8> {
    let mut out = vec![0, 1, 0, 0];
    out.extend_from_slice(&order.to_le_bytes());
    out
}

fn sequence(numbers: &[i32]) -> Vec<u8> {
    let mut out = vec![0, 1, 0, 0];
    out.extend_from_slice(&(numbers.len() as u32).to_le_bytes());
    numbers.iter().for_each(|n| out.extend_from_slice(&n.to_le_bytes()));
    out
}

fn numbers(bytes: &[u8]) -> Vec<i32> {
    bytes[8..].chunks_exact(4).map(|b| i32::from_le_bytes(b.try_into().unwrap())).collect()
}

// The goal the server works on after looking at what arrived and taking what is offered.
fn step(server: *mut crom_action_server_t, accept: bool) -> Option<(i32, bool)> {
    let (mut data, mut len, mut any, mut started) = (null(), 0, false, false);
    unsafe {
        assert_eq!(crom_action_server_poll(server), CROM_OK, "{}", last_error());
        while crom_action_server_offer(server, &mut data, &mut len, &mut any) == CROM_OK && any {
            assert_eq!(crom_action_server_decide(server, accept), CROM_OK, "{}", last_error());
            if accept {
                break;
            }
        }
        assert_eq!(crom_action_server_goal(server, &mut data, &mut len, &mut any, &mut started), CROM_OK);
        any.then(|| (i32::from_le_bytes(std::slice::from_raw_parts(data, len)[4..8].try_into().unwrap()), started))
    }
}

fn result(client: *mut crom_action_client_t) -> Result<Option<(i32, Vec<i32>)>, crom_status_t> {
    let (mut status, mut data, mut len, mut any) = (0, null(), 0, false);
    match unsafe { crom_action_client_result(client, &mut status, &mut data, &mut len, &mut any) } {
        CROM_OK => Ok(any.then(|| (status, numbers(unsafe { std::slice::from_raw_parts(data, len) })))),
        other => Err(other),
    }
}

#[test]
fn a_goal_is_sent_pursued_and_ended_through_the_c_interface() {
    let t = Test::new();
    let (server, client) = (t.server("/fib"), t.client("/fib"));
    let (mut ready, mut busy, mut requested) = (false, true, true);
    unsafe {
        // The server is there for a client once it has looked (D-171).
        assert_eq!(crom_action_client_ready(client, &mut ready), CROM_OK);
        assert!(!ready);
        assert_eq!(step(server, true), None);
        assert_eq!(crom_action_client_ready(client, &mut ready), CROM_OK);
        assert_eq!(crom_action_client_busy(client, &mut busy), CROM_OK);
        assert!(ready && !busy);
        assert_eq!(crom_action_server_stop_requested(server, &mut requested), CROM_OK);
        assert!(!requested);

        let sent = goal(3);
        assert_eq!(crom_action_client_send(client, sent.as_ptr(), sent.len()), CROM_OK, "{}", last_error());
        assert_eq!(step(server, true), Some((3, true)));
        assert_eq!(step(server, true), Some((3, false)), "a goal starts once");
        for partial in [&[0, 1, 1][..], &[0, 1, 1, 2]] {
            let news = sequence(partial);
            assert_eq!(crom_action_server_feedback(server, news.as_ptr(), news.len()), CROM_OK, "{}", last_error());
        }
        // The news in order, or only the latest.
        let (mut data, mut len, mut any) = (null(), 0, false);
        assert_eq!(crom_action_client_feedback(client, false, &mut data, &mut len, &mut any), CROM_OK);
        assert!(any);
        assert_eq!(numbers(std::slice::from_raw_parts(data, len)), [0, 1, 1]);
        let news = sequence(&[0, 1, 1, 2, 3]);
        assert_eq!(crom_action_server_feedback(server, news.as_ptr(), news.len()), CROM_OK);
        assert_eq!(crom_action_client_feedback(client, true, &mut data, &mut len, &mut any), CROM_OK);
        assert_eq!(numbers(std::slice::from_raw_parts(data, len)), [0, 1, 1, 2, 3]);
        assert_eq!(crom_action_client_feedback(client, true, &mut data, &mut len, &mut any), CROM_OK);
        assert!(!any);
        assert_eq!(result(client), Ok(None));

        // Asked to stop, and ended as stopped.
        assert_eq!(crom_action_client_stop(client), CROM_OK);
        assert_eq!(step(server, true), Some((3, false)));
        assert_eq!(crom_action_server_stop_requested(server, &mut requested), CROM_OK);
        assert!(requested);
        let partial = sequence(&[0, 1, 1, 2, 3]);
        assert_eq!(crom_action_server_finish(server, CROM_GOAL_CANCELED, partial.as_ptr(), partial.len()), CROM_OK);
        assert_eq!(step(server, true), None);
        assert_eq!(result(client), Ok(Some((CROM_GOAL_CANCELED, vec![0, 1, 1, 2, 3]))));
        assert_eq!(result(client), Ok(None));

        // A goal that is not taken.
        assert_eq!(crom_action_client_send(client, sent.as_ptr(), sent.len()), CROM_OK);
        assert_eq!(step(server, false), None);
        assert_eq!(result(client), Err(CROM_ERR_UNANSWERED));
        assert!(last_error().contains("rejected"), "{}", last_error());

        crom_action_server_destroy(server);
        assert_eq!(crom_action_client_ready(client, &mut ready), CROM_OK);
        assert!(!ready);
        crom_action_client_destroy(client);
    }
}

#[test]
fn misuse_is_refused_and_harms_nobody() {
    let t = Test::new();
    let (name, ty, not_one) = (c("/fib"), c(TYPE), c("std_msgs/msg/String"));
    let (mut server, mut client) = (null_mut(), null_mut());
    unsafe {
        assert_eq!(crom_serve_action(null_mut(), name.as_ptr(), ty.as_ptr(), null(), &mut server), CROM_ERR_ARGUMENT);
        assert_eq!(crom_serve_action(t.component, null(), ty.as_ptr(), null(), &mut server), CROM_ERR_ARGUMENT);
        assert_eq!(crom_serve_action(t.component, name.as_ptr(), null(), null(), &mut server), CROM_ERR_ARGUMENT);
        assert_eq!(crom_serve_action(t.component, name.as_ptr(), ty.as_ptr(), null(), null_mut()), CROM_ERR_ARGUMENT);
        assert_ne!(crom_serve_action(t.component, name.as_ptr(), not_one.as_ptr(), null(), &mut server), CROM_OK);
        assert_eq!(
            crom_action_client_create(null_mut(), name.as_ptr(), ty.as_ptr(), null(), &mut client),
            CROM_ERR_ARGUMENT
        );
        assert_eq!(
            crom_action_client_create(t.component, name.as_ptr(), ty.as_ptr(), null(), null_mut()),
            CROM_ERR_ARGUMENT
        );
        assert_ne!(
            crom_action_client_create(t.component, name.as_ptr(), not_one.as_ptr(), null(), &mut client),
            CROM_OK
        );
        assert!(server.is_null() && client.is_null());
    }
    let (server, client) = (t.server("/fib"), t.client("/fib"));
    let (mut data, mut len, mut flag, mut status) = (null(), 0, false, 0);
    let bytes = sequence(&[1]);
    unsafe {
        assert_eq!(crom_action_server_poll(null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_server_when_busy(null_mut(), CROM_BUSY_QUEUE), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_server_when_busy(server, 7), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_server_when_busy(server, CROM_BUSY_REJECT), CROM_OK);
        assert_eq!(crom_action_server_offer(null_mut(), &mut data, &mut len, &mut flag), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_server_offer(server, null_mut(), &mut len, &mut flag), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_server_offer(server, &mut data, null_mut(), &mut flag), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_server_offer(server, &mut data, &mut len, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_server_decide(null_mut(), true), CROM_ERR_ARGUMENT);
        // Nothing waits to be decided on, and nothing is being pursued.
        assert_eq!(crom_action_server_decide(server, true), CROM_ERR_MESSAGE);
        assert_eq!(crom_action_server_feedback(server, bytes.as_ptr(), bytes.len()), CROM_ERR_MESSAGE);
        assert_eq!(
            crom_action_server_finish(server, CROM_GOAL_SUCCEEDED, bytes.as_ptr(), bytes.len()),
            CROM_ERR_MESSAGE
        );
        assert_eq!(crom_action_server_finish(server, 2, bytes.as_ptr(), bytes.len()), CROM_ERR_ARGUMENT);
        assert_eq!(
            crom_action_server_finish(null_mut(), CROM_GOAL_ABORTED, bytes.as_ptr(), bytes.len()),
            CROM_ERR_ARGUMENT
        );
        assert_eq!(crom_action_server_feedback(server, null(), 8), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_server_goal(server, &mut data, &mut len, &mut flag, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_server_goal(null_mut(), &mut data, &mut len, &mut flag, &mut flag), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_server_stop_requested(server, null_mut()), CROM_ERR_ARGUMENT);

        assert_eq!(crom_action_client_send(null_mut(), bytes.as_ptr(), bytes.len()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_client_send(client, null(), 4), CROM_ERR_ARGUMENT);
        // What is not a goal of this action is not sent.
        assert_eq!(crom_action_client_send(client, [0u8, 1].as_ptr(), 2), CROM_ERR_MESSAGE);
        assert_eq!(crom_action_client_feedback(client, true, null_mut(), &mut len, &mut flag), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_client_feedback(null_mut(), true, &mut data, &mut len, &mut flag), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_client_result(client, null_mut(), &mut data, &mut len, &mut flag), CROM_ERR_ARGUMENT);
        assert_eq!(
            crom_action_client_result(null_mut(), &mut status, &mut data, &mut len, &mut flag),
            CROM_ERR_ARGUMENT
        );
        assert_eq!(crom_action_client_ready(client, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_client_busy(client, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_client_stop(null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_client_wait(client, 0, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_client_wait(client, 1_000_000, &mut flag), CROM_OK);
        assert!(!flag && !crom_in_step());
        // With nothing sent, there is nothing to stop and nothing that ended.
        assert_eq!(crom_action_client_stop(client), CROM_OK);
        assert_eq!(result(client), Ok(None));
        // After all that, a goal still goes through.
        let sent = goal(1);
        assert_eq!(crom_action_client_send(client, sent.as_ptr(), sent.len()), CROM_OK);
        assert_eq!(step(server, true), Some((1, true)));
        let done = sequence(&[0, 1, 1]);
        assert_eq!(crom_action_server_finish(server, CROM_GOAL_SUCCEEDED, done.as_ptr(), done.len()), CROM_OK);
        // The client learns that its goal was taken and asks for the result, which the
        // server gives at its next look.
        assert_eq!(result(client), Ok(None));
        assert_eq!(crom_action_server_poll(server), CROM_OK);
        assert_eq!(result(client), Ok(Some((CROM_GOAL_SUCCEEDED, vec![0, 1, 1]))));
        crom_action_server_destroy(null_mut());
        crom_action_client_destroy(null_mut());
        crom_action_server_destroy(server);
        crom_action_client_destroy(client);
    }
}

fn goals_server(t: &Test, name: &str) -> *mut crom_goals_server_t {
    let (name, ty, mut server) = (c(name), c(TYPE), null_mut());
    let status = unsafe { crom_serve_action_goals(t.component, name.as_ptr(), ty.as_ptr(), null(), &mut server) };
    assert_eq!(status, CROM_OK, "{}", last_error());
    server
}

// The goals asked for, with their order, after looking at what arrived.
fn take_goals(server: *mut crom_goals_server_t) -> Vec<(crom_goal_id_t, i32)> {
    let mut taken = Vec::new();
    let (mut id, mut data, mut len, mut any) = (crom_goal_id_t::default(), null(), 0, false);
    unsafe {
        assert_eq!(crom_goals_server_poll(server), CROM_OK, "{}", last_error());
        while crom_goals_server_take_goal(server, &mut id, &mut data, &mut len, &mut any) == CROM_OK && any {
            let order = i32::from_le_bytes(std::slice::from_raw_parts(data, len)[4..8].try_into().unwrap());
            taken.push((id, order));
        }
    }
    taken
}

fn status_of(server: *mut crom_goals_server_t, id: &crom_goal_id_t) -> i32 {
    let mut status = -1;
    assert_eq!(unsafe { crom_goals_server_status(server, id, &mut status) }, CROM_OK, "{}", last_error());
    status
}

fn pursued(server: *mut crom_goals_server_t, capacity: usize) -> (Vec<crom_goal_id_t>, usize) {
    let mut ids = vec![crom_goal_id_t::default(); capacity];
    let mut count = 0;
    assert_eq!(unsafe { crom_goals_server_pursued(server, ids.as_mut_ptr(), capacity, &mut count) }, CROM_OK);
    ids.truncate(count.min(capacity));
    (ids, count)
}

#[test]
fn several_goals_are_pursued_at_once_through_the_c_interface() {
    let t = Test::new();
    let server = goals_server(&t, "/fib");
    let clients: Vec<_> = (0..3).map(|_| t.client("/fib")).collect();
    unsafe {
        for (client, order) in clients.iter().zip([3, 5, 0]) {
            let sent = goal(order);
            assert_eq!(crom_action_client_send(*client, sent.as_ptr(), sent.len()), CROM_OK, "{}", last_error());
        }
        // Three goals asked for: the ones with an order are taken, the other one is not.
        let taken = take_goals(server);
        assert_eq!(taken.iter().map(|(_, order)| *order).collect::<Vec<_>>(), [3, 5, 0]);
        for (id, order) in &taken {
            assert_eq!(crom_goals_server_decide(server, id, *order > 0), CROM_OK, "{}", last_error());
        }
        let (three, five, zero) = (taken[0].0, taken[1].0, taken[2].0);
        assert_eq!(status_of(server, &three), CROM_GOAL_EXECUTING);
        assert_eq!(status_of(server, &zero), CROM_GOAL_UNKNOWN);
        let (ids, count) = pursued(server, 8);
        assert_eq!(count, 2);
        assert!(ids.contains(&three) && ids.contains(&five));
        // A list shorter than the goals still says how many there are.
        assert_eq!(pursued(server, 1).1, 2);
        assert_eq!(take_goals(server), []);
        assert_eq!(result(clients[2]), Err(CROM_ERR_UNANSWERED));

        // News of one goal reach the client that asked for it.
        let news = sequence(&[0, 1, 1]);
        assert_eq!(crom_goals_server_feedback(server, &three, news.as_ptr(), news.len()), CROM_OK);
        let (mut data, mut len, mut any) = (null(), 0, false);
        assert_eq!(crom_action_client_feedback(clients[0], true, &mut data, &mut len, &mut any), CROM_OK);
        assert!(any);
        assert_eq!(numbers(std::slice::from_raw_parts(data, len)), [0, 1, 1]);
        assert_eq!(crom_action_client_feedback(clients[1], true, &mut data, &mut len, &mut any), CROM_OK);
        assert!(!any, "news of a goal are not for another client");

        // One is asked to stop: the server is told which, and says how it ended.
        assert_eq!(crom_action_client_stop(clients[1]), CROM_OK);
        let (mut id, mut asked) = (crom_goal_id_t::default(), false);
        assert_eq!(crom_goals_server_poll(server), CROM_OK);
        assert_eq!(crom_goals_server_take_cancel(server, &mut id, &mut asked), CROM_OK);
        assert!(asked && id == five);
        assert_eq!(status_of(server, &five), CROM_GOAL_CANCELING);
        assert_eq!(crom_goals_server_take_cancel(server, &mut id, &mut asked), CROM_OK);
        assert!(!asked);
        let partial = sequence(&[0, 1]);
        assert_eq!(
            crom_goals_server_finish(server, &five, CROM_GOAL_CANCELED, partial.as_ptr(), partial.len()),
            CROM_OK
        );
        let done = sequence(&[0, 1, 1, 2]);
        assert_eq!(crom_goals_server_finish(server, &three, CROM_GOAL_SUCCEEDED, done.as_ptr(), done.len()), CROM_OK);
        assert_eq!(crom_goals_server_poll(server), CROM_OK);
        assert_eq!(result(clients[0]), Ok(Some((CROM_GOAL_SUCCEEDED, vec![0, 1, 1, 2]))));
        assert_eq!(result(clients[1]), Ok(Some((CROM_GOAL_CANCELED, vec![0, 1]))));
        assert_eq!(pursued(server, 8).1, 0);
        assert_eq!(status_of(server, &three), CROM_GOAL_SUCCEEDED);

        // Misuse is refused and harms nobody.
        assert_eq!(crom_goals_server_decide(server, null(), true), CROM_ERR_ARGUMENT);
        assert_eq!(crom_goals_server_finish(server, &three, 2, null(), 0), CROM_ERR_ARGUMENT);
        assert!(last_error().contains("not a way for a goal to end"), "{}", last_error());
        assert_ne!(crom_goals_server_feedback(server, &zero, news.as_ptr(), news.len()), CROM_OK);
        assert_eq!(crom_goals_server_take_goal(server, null_mut(), &mut data, &mut len, &mut any), CROM_ERR_ARGUMENT);
        assert_eq!(crom_goals_server_pursued(server, null_mut(), 1, &mut len), CROM_ERR_ARGUMENT);
        // Room for none, and no room: how many there are, all the same.
        assert_eq!(crom_goals_server_pursued(server, null_mut(), 0, &mut len), CROM_OK);
        assert_eq!(crom_goals_server_poll(null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_goals_server_poll(server), CROM_OK);

        for client in clients {
            crom_action_client_destroy(client);
        }
        crom_goals_server_destroy(server);
        crom_goals_server_destroy(null_mut());
    }
}

// A pointer that may go to another thread: the component is usable from several (ABI 3).
struct Shared<T>(*mut T);
unsafe impl<T> Send for Shared<T> {}

#[test]
fn asking_for_a_goal_and_waiting_for_it_is_one_call_of_the_core() {
    let t = Test::new();
    let (server, client) = (t.server("/fib"), t.client("/fib"));
    let serving = Shared(server);
    let done = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let over = done.clone();
    // A server that pursues every goal: two pieces of news, and then the result; it goes
    // on serving until the client has it (the result is asked for after the goal ends).
    let pursuer = std::thread::spawn(move || {
        let server = serving;
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(10);
        let mut pursued = false;
        while std::time::Instant::now() < deadline && !over.load(Ordering::SeqCst) {
            if let Some((order, true)) = step(server.0, true) {
                unsafe {
                    for partial in [&[0, 1][..], &[0, 1, 1]] {
                        let news = sequence(partial);
                        assert_eq!(crom_action_server_feedback(server.0, news.as_ptr(), news.len()), CROM_OK);
                    }
                    let finished = sequence(&[0, 1, 1, order]);
                    let code =
                        crom_action_server_finish(server.0, CROM_GOAL_SUCCEEDED, finished.as_ptr(), finished.len());
                    assert_eq!(code, CROM_OK);
                }
                pursued = true;
            }
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        assert!(pursued, "no goal came");
    });
    unsafe extern "C" fn heard(data: *const u8, len: usize, user: *mut c_void) {
        let seen = unsafe { &mut *user.cast::<Vec<Vec<i32>>>() };
        seen.push(numbers(unsafe { std::slice::from_raw_parts(data, len) }));
    }
    let mut seen: Vec<Vec<i32>> = Vec::new();
    let (mut status, mut data, mut len) = (0, null(), 0);
    let asked = goal(7);
    unsafe {
        let code = crom_action_client_ask(
            client,
            asked.as_ptr(),
            asked.len(),
            20_000_000_000,
            Some(heard),
            (&mut seen as *mut Vec<Vec<i32>>).cast(),
            &mut status,
            &mut data,
            &mut len,
            null_mut(),
        );
        assert_eq!(code, CROM_OK, "{}", last_error());
        assert_eq!((status, numbers(std::slice::from_raw_parts(data, len))), (CROM_GOAL_SUCCEEDED, vec![0, 1, 1, 7]));
        // Asked again without wanting the news: they come, and are let go.
        let again = goal(5);
        let code = crom_action_client_ask(
            client,
            again.as_ptr(),
            again.len(),
            20_000_000_000,
            None,
            null_mut(),
            &mut status,
            &mut data,
            &mut len,
            null_mut(),
        );
        assert_eq!(code, CROM_OK, "{}", last_error());
        assert_eq!((status, numbers(std::slice::from_raw_parts(data, len))), (CROM_GOAL_SUCCEEDED, vec![0, 1, 1, 5]));
    }
    done.store(true, Ordering::SeqCst);
    pursuer.join().unwrap();
    assert_eq!(seen, [vec![0, 1], vec![0, 1, 1]], "every piece of news, in order");
    unsafe {
        // Nobody serves any more: said after the time given; the news may be null.
        crom_action_server_destroy(server);
        let mut error: *mut std::ffi::c_char = null_mut();
        let code = crom_action_client_ask(
            client,
            asked.as_ptr(),
            asked.len(),
            50_000_000,
            None,
            null_mut(),
            &mut status,
            &mut data,
            &mut len,
            &mut error,
        );
        assert_eq!(code, CROM_ERR_UNANSWERED);
        assert!(last_error().contains("nobody serves"), "{}", last_error());
        // The same text in `error`, for a caller that waited in another thread (D-120).
        assert_eq!(CStr::from_ptr(error).to_string_lossy(), last_error());
        crom_string_free(error);
        // What it needs, or it is refused.
        for code in [
            crom_action_client_ask(
                null_mut(),
                asked.as_ptr(),
                asked.len(),
                0,
                None,
                null_mut(),
                &mut status,
                &mut data,
                &mut len,
                null_mut(),
            ),
            crom_action_client_ask(
                client,
                null(),
                4,
                0,
                None,
                null_mut(),
                &mut status,
                &mut data,
                &mut len,
                null_mut(),
            ),
            crom_action_client_ask(
                client,
                asked.as_ptr(),
                asked.len(),
                0,
                None,
                null_mut(),
                null_mut(),
                &mut data,
                &mut len,
                null_mut(),
            ),
            crom_action_client_ask(
                client,
                asked.as_ptr(),
                asked.len(),
                0,
                None,
                null_mut(),
                &mut status,
                null_mut(),
                &mut len,
                null_mut(),
            ),
            crom_action_client_ask(
                client,
                asked.as_ptr(),
                asked.len(),
                0,
                None,
                null_mut(),
                &mut status,
                &mut data,
                null_mut(),
                null_mut(),
            ),
        ] {
            assert_eq!(code, CROM_ERR_ARGUMENT);
        }
        crom_action_client_destroy(client);
    }
}

// D-163: the code of crom_action_server_accept. Refuses order 7, fails on a negative order,
// takes the rest; it counts what it is asked.
unsafe extern "C" fn pick(user: *mut c_void, goal: *const u8, len: usize, take: *mut bool) -> crom_status_t {
    let asked = unsafe { &*(user as *const AtomicU32) };
    asked.fetch_add(1, Ordering::SeqCst);
    let order = i32::from_le_bytes(unsafe { std::slice::from_raw_parts(goal, len) }[4..8].try_into().unwrap());
    // -1 cannot be read; -2 makes the code fail.
    match order {
        -1 => return CROM_ERR_MESSAGE,
        o if o < 0 => return CROM_ERR_ARGUMENT,
        _ => {}
    }
    unsafe { *take = order != 7 };
    CROM_OK
}

#[test]
fn accept_decides_in_the_core_until_a_goal_is_taken_and_says_what_failed() {
    let t = Test::new();
    let server = t.server("/accepting");
    let clients: Vec<_> = (0..4).map(|_| t.client("/accepting")).collect();
    for (client, order) in clients.iter().zip([7, -1, -2, 5]) {
        let sent = goal(order);
        assert_eq!(unsafe { crom_action_client_send(*client, sent.as_ptr(), sent.len()) }, CROM_OK, "{}", last_error());
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
    let asked = AtomicU32::new(0);
    let user = &asked as *const AtomicU32 as *mut c_void;
    let (mut taken, mut error) = (false, null_mut());
    let mut status = CROM_OK;
    for _ in 0..200 {
        assert_eq!(unsafe { crom_action_server_poll(server) }, CROM_OK);
        status = unsafe { crom_action_server_accept(server, Some(pick), user, &mut taken, &mut error) };
        if taken {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    let said =
        if error.is_null() { String::new() } else { unsafe { CStr::from_ptr(error) }.to_string_lossy().into_owned() };
    unsafe { crom_string_free(error) };
    // Order 7 refused, -1 and -2 failed (the first said), 5 taken: the goal pursued.
    assert!(taken, "{said}");
    assert_eq!(status, CROM_ERR_MESSAGE, "{said}");
    assert!(said.contains("could not be read"), "{said}");
    assert_eq!(asked.load(Ordering::SeqCst), 4);
    assert_eq!(step(server, false).map(|(order, _)| order), Some(5));
    // Busy now: nothing is offered, nothing asked.
    let (mut again, before) = (true, asked.load(Ordering::SeqCst));
    assert_eq!(unsafe { crom_action_server_accept(server, Some(pick), user, &mut again, null_mut()) }, CROM_OK);
    assert!(!again && asked.load(Ordering::SeqCst) == before);
    unsafe {
        assert_eq!(crom_action_server_accept(null_mut(), None, null_mut(), &mut again, null_mut()), CROM_ERR_ARGUMENT);
        assert_eq!(crom_action_server_accept(server, None, null_mut(), null_mut(), null_mut()), CROM_ERR_ARGUMENT);
        for client in clients {
            crom_action_client_destroy(client);
        }
        crom_action_server_destroy(server);
    }
}

#[test]
fn accept_without_code_takes_the_first_goal_unread() {
    let t = Test::new();
    let server = t.server("/taking");
    let client = t.client("/taking");
    let sent = goal(4);
    assert_eq!(unsafe { crom_action_client_send(client, sent.as_ptr(), sent.len()) }, CROM_OK);
    let mut taken = false;
    for _ in 0..200 {
        assert_eq!(unsafe { crom_action_server_poll(server) }, CROM_OK);
        assert_eq!(unsafe { crom_action_server_accept(server, None, null_mut(), &mut taken, null_mut()) }, CROM_OK);
        if taken {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    assert!(taken);
    assert_eq!(step(server, false).map(|(order, _)| order), Some(4));
    unsafe {
        crom_action_client_destroy(client);
        crom_action_server_destroy(server);
    }
}

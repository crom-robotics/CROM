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

//! Every interleaving of the reply topic of one client (D-171, `crom/src/service.rs`).
//!
//! - **Opened when the client is seen.** The server opens a client's reply topic as soon
//!   as it sees the client's request writer; the client is ready when its reply topic has
//!   a writer, attaches to it and only then asks. The server answers and leaves at once.
//!   Whatever the order, the client gets its answer: it was attached before the answer
//!   existed, and an attached reader keeps what a writer that left had written (5.6).
//! - **Closed when the client goes.** The server follows the directory (its epoch loaded
//!   before the listing, as a round of the discoverer does, D-170) and closes the reply
//!   topic of a client whose request writer is gone. Whatever the order, after the client
//!   left and the server looked again, no reply topic is left open for it.
//!
//! The words are those of the directory and of the reply slot's life (open, attached,
//! closed); `service.rs` is not built here, its steps are copied.

#![cfg(loom)]

use loom::sync::atomic::{AtomicBool, AtomicU64};
use loom::sync::Arc;
use loom::thread;
use std::sync::atomic::Ordering::{AcqRel, Acquire, Release};

// The life of the reply slot.
const OPEN: u64 = 1;
const ATTACHED: u64 = 2;
const CLOSED: u64 = 4;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Open {
    // When the server sees the client's request writer; the client waits for it.
    WhenSeen,
    // At the first request (before D-171's fix); the client asks as soon as the server is there.
    AtFirstRequest,
}

struct Service {
    request_writer: AtomicBool,
    request: AtomicU64,
    reply: AtomicU64,
    answer: AtomicU64,
}

impl Service {
    // The reader attaches while a writer holds the slot; whether it could.
    fn attach(&self) -> bool {
        let mut state = self.reply.load(Acquire);
        loop {
            if state & OPEN == 0 || state & CLOSED != 0 {
                return false;
            }
            match self.reply.compare_exchange(state, state | ATTACHED, AcqRel, Acquire) {
                Ok(_) => return true,
                Err(now) => state = now,
            }
        }
    }

    // The writer leaves; a slot nobody attached to goes with what it held.
    fn close(&self) {
        if self.reply.fetch_or(CLOSED, AcqRel) & ATTACHED == 0 {
            self.answer.store(0, Release);
        }
    }
}

fn answered(open: Open) {
    loom::model(move || {
        let s = Arc::new(Service {
            request_writer: AtomicBool::new(false),
            request: AtomicU64::new(0),
            reply: AtomicU64::new(0),
            answer: AtomicU64::new(0),
        });
        let server = {
            let s = s.clone();
            thread::spawn(move || {
                loop {
                    // One look: `take`, `serve` or between cycles.
                    if open == Open::WhenSeen && s.request_writer.load(Acquire) && s.reply.load(Acquire) == 0 {
                        s.reply.store(OPEN, Release);
                    }
                    let request = s.request.load(Acquire);
                    if request != 0 {
                        if open == Open::AtFirstRequest {
                            s.reply.store(OPEN, Release);
                        }
                        s.answer.store(request + 100, Release);
                        break;
                    }
                    thread::yield_now();
                }
                // It answered and leaves at once.
                s.close();
            })
        };
        s.request_writer.store(true, Release);
        if open == Open::WhenSeen {
            // Ready: its reply topic has a writer; attached before any answer exists.
            while !s.attach() {
                thread::yield_now();
            }
        }
        s.request.store(7, Release);
        if open == Open::AtFirstRequest {
            while !s.attach() {
                assert_eq!(s.reply.load(Acquire) & CLOSED, 0, "the answer was lost with the server that gave it");
                thread::yield_now();
            }
        }
        loop {
            match s.answer.load(Acquire) {
                0 => thread::yield_now(),
                answer => {
                    assert_eq!(answer, 107);
                    break;
                }
            }
        }
        server.join().unwrap();
    });
}

#[test]
fn an_answer_outlives_the_server_that_gave_it() {
    answered(Open::WhenSeen);
}

#[test]
#[should_panic(expected = "lost")]
fn broken_reply_topic_opened_at_the_first_request_is_caught() {
    answered(Open::AtFirstRequest);
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Look {
    // The epoch before the listing.
    EpochFirst,
    // The listing before the epoch: a change in between is never looked at again.
    ListingFirst,
}

struct Directory {
    epoch: AtomicU64,
    client: AtomicBool,
}

#[derive(Default)]
struct Server {
    seen: Option<u64>,
    open: bool,
}

impl Server {
    fn look(&mut self, d: &Directory, look: Look) {
        let (epoch, present) = match look {
            Look::EpochFirst => {
                let epoch = d.epoch.load(Acquire);
                if self.seen == Some(epoch) {
                    return;
                }
                (epoch, d.client.load(Acquire))
            }
            Look::ListingFirst => {
                let present = d.client.load(Acquire);
                let epoch = d.epoch.load(Acquire);
                if self.seen == Some(epoch) {
                    return;
                }
                (epoch, present)
            }
        };
        // Opened when seen, closed when gone.
        self.open = present;
        self.seen = Some(epoch);
    }
}

fn closed(look: Look) {
    loom::model(move || {
        let d = Arc::new(Directory { epoch: AtomicU64::new(0), client: AtomicBool::new(false) });
        let client = {
            let d = d.clone();
            thread::spawn(move || {
                d.client.store(true, Release);
                d.epoch.fetch_add(1, AcqRel);
                d.client.store(false, Release);
                d.epoch.fetch_add(1, AcqRel);
            })
        };
        let mut server = Server::default();
        server.look(&d, look);
        server.look(&d, look);
        client.join().unwrap();
        server.look(&d, look);
        assert!(!server.open, "a reply topic outlives its client");
    });
}

#[test]
fn a_reply_topic_is_closed_when_its_client_goes() {
    closed(Look::EpochFirst);
}

#[test]
#[should_panic(expected = "outlives")]
fn broken_look_listing_before_the_epoch_is_caught() {
    closed(Look::ListingFirst);
}

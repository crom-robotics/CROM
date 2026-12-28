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

//! Services: requests that reach the server, answers that reach who asked, and nobody else.

use crom::{Component, Domain, Error, Message, MessageError, Options, Schedule, Service};
use crom_core::endpoint::{is_internal, scan, Direction};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

const LONG: Duration = Duration::from_secs(20);

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-service-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        let mut source = MemorySource::new();
        // What every service type is built on, as ROS 2 has it.
        source.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec").insert(
            "service_msgs/msg/ServiceEventInfo",
            "uint8 REQUEST_SENT=0\nuint8 REQUEST_RECEIVED=1\nuint8 RESPONSE_SENT=2\nuint8 RESPONSE_RECEIVED=3\n\
             uint8 event_type\nbuiltin_interfaces/Time stamp\nchar[16] client_gid\nint64 sequence_number",
        );
        source
            .insert("test_srvs/srv/Add", "int64 a\nint64 b\n---\nint64 sum")
            .insert("test_srvs/srv/Other", "int64 a\n---\nint64 sum\nint64 extra");
        Component::builder(name).domain(self.domain()).interfaces(source).build().unwrap()
    }

    fn data_files(&self) -> usize {
        std::fs::read_dir(&self.dir).map_or(0, |d| {
            d.filter(|e| {
                let name = e.as_ref().unwrap().file_name().to_string_lossy().into_owned();
                name.ends_with(".data") || name.ends_with(".hist")
            })
            .count()
        })
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn numbers(bytes: &[u8], count: usize) -> Result<Vec<i64>, MessageError> {
    (0..count)
        .map(|i| {
            bytes
                .get(4 + 8 * i..12 + 8 * i)
                .map(|b| i64::from_le_bytes(b.try_into().unwrap()))
                .ok_or(MessageError("truncated".into()))
        })
        .collect()
}

fn encode(values: &[i64], out: &mut Vec<u8>) {
    out.extend_from_slice(&crom::cdr::HEADER_LE);
    for value in values {
        out.extend_from_slice(&value.to_le_bytes());
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct AddRequest {
    a: i64,
    b: i64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct AddResponse {
    sum: i64,
}

impl Message for AddRequest {
    const TYPE: &'static str = "test_srvs/srv/Add_Request";
    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        encode(&[self.a, self.b], out);
        Ok(())
    }
    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let n = numbers(bytes, 2)?;
        Ok(AddRequest { a: n[0], b: n[1] })
    }
}

impl Message for AddResponse {
    const TYPE: &'static str = "test_srvs/srv/Add_Response";
    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        encode(&[self.sum], out);
        Ok(())
    }
    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        Ok(AddResponse { sum: numbers(bytes, 1)?[0] })
    }
}

struct Add;

impl Service for Add {
    const TYPE: &'static str = "test_srvs/srv/Add";
    type Request = AddRequest;
    type Response = AddResponse;
}

fn add(request: &AddRequest) -> AddResponse {
    AddResponse { sum: request.a + request.b }
}

#[test]
fn a_request_is_answered_and_the_answer_reaches_who_asked() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut client = client_side.client::<Add>("/add").unwrap();
    assert_eq!(client.name(), "/add");
    assert!(!client.server_ready());
    // Nobody serves yet: nothing to take. What is asked now is asked to nobody.
    assert_eq!(client.take().unwrap(), None);
    assert_eq!(client.call(&AddRequest { a: 100, b: 100 }).unwrap(), 1);

    let mut server = server_side.serve::<Add>("add").unwrap();
    assert_eq!(server.name(), "/add");
    assert!(client.server_ready());
    // A server does not do what was asked before it was there.
    assert_eq!(server.serve(add).unwrap(), 0);
    assert_eq!(client.call(&AddRequest { a: 2, b: 3 }).unwrap(), 2);
    assert_eq!(server.serve(add).unwrap(), 1);
    assert_eq!(server.serve(add).unwrap(), 0, "a request was served twice");
    assert_eq!(client.take().unwrap(), Some((2, AddResponse { sum: 5 })));
    assert_eq!(client.take().unwrap(), None, "an answer was handed out twice");

    // A client that arrives when the server is already there: the server is there for it
    // once it has looked (it opens the client's reply topic), and it asks at once.
    let mut late = client_side.client::<Add>("/add").unwrap();
    assert!(!late.server_ready());
    assert_eq!(server.serve(add).unwrap(), 0);
    assert!(late.server_ready());
    late.call(&AddRequest { a: 20, b: 22 }).unwrap();
    assert_eq!(server.serve(add).unwrap(), 1);
    assert_eq!(late.take().unwrap(), Some((1, AddResponse { sum: 42 })));
    assert_eq!(client.take().unwrap(), None, "the answer to another client");
    drop(late);

    // Several requests between two looks of the server: all answered, in order.
    let sent: Vec<u64> = (0..10).map(|n| client.call(&AddRequest { a: n, b: 100 }).unwrap()).collect();
    assert_eq!(sent, (3..=12).collect::<Vec<u64>>());
    assert_eq!(server.serve(add).unwrap(), 10);
    for n in 0..10 {
        assert_eq!(client.take().unwrap(), Some((n as u64 + 3, AddResponse { sum: n + 100 })));
    }
    assert_eq!(client.take().unwrap(), None);

    // One at a time, with the ticket: the server may answer later, and in another order.
    client.call(&AddRequest { a: 1, b: 1 }).unwrap();
    client.call(&AddRequest { a: 2, b: 2 }).unwrap();
    let (first_request, first_ticket) = server.take().unwrap().unwrap();
    let (second_request, second_ticket) = server.take().unwrap().unwrap();
    assert!(server.take().unwrap().is_none());
    server.reply(second_ticket, &add(&second_request)).unwrap();
    server.reply(first_ticket, &add(&first_request)).unwrap();
    assert_eq!(client.take().unwrap(), Some((14, AddResponse { sum: 4 })));
    // The older one still waited: handed out too, once.
    assert_eq!(client.take().unwrap(), Some((13, AddResponse { sum: 2 })));
    assert_eq!(client.take().unwrap(), None);

    // Everything goes away with them.
    drop((server, client));
    assert_eq!(t.data_files(), 0);
}

#[test]
fn a_server_waits_for_requests_without_a_rate_of_its_own() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve::<Add>("/add").unwrap();
    let mut client = client_side.client::<Add>("/add").unwrap();

    // Nothing asked: it waits its time, and zero does not wait.
    let started = Instant::now();
    assert!(!server.wait(Duration::from_millis(60)).unwrap());
    let took = started.elapsed();
    assert!(took >= Duration::from_millis(60) && took < Duration::from_millis(500), "{took:?}");
    assert!(!server.wait(Duration::ZERO).unwrap());

    // Something asked: at once, and it stays so until served.
    client.call(&AddRequest { a: 1, b: 2 }).unwrap();
    let started = Instant::now();
    assert!(server.wait(LONG).unwrap());
    assert!(server.wait(LONG).unwrap());
    assert!(started.elapsed() < Duration::from_millis(500));
    assert_eq!(server.serve(add).unwrap(), 1);
    assert!(!server.wait(Duration::from_millis(20)).unwrap(), "served: waits for the next one");
    assert_eq!(client.take().unwrap(), Some((1, AddResponse { sum: 3 })));

    // Taken but not answered yet: nothing more to wait for.
    client.call(&AddRequest { a: 5, b: 5 }).unwrap();
    assert!(server.wait(LONG).unwrap());
    let (request, ticket) = server.take().unwrap().unwrap();
    assert!(!server.wait(Duration::from_millis(20)).unwrap());
    server.reply(ticket, &add(&request)).unwrap();

    // Woken by every request a client asks from another thread.
    let asker = std::thread::spawn(move || {
        for n in 0..20 {
            std::thread::sleep(Duration::from_millis(3));
            client.call(&AddRequest { a: n, b: 1 }).unwrap();
        }
        client
    });
    let mut served = 0;
    while served < 20 {
        assert!(server.wait(LONG).unwrap(), "stuck after {served}");
        served += server.serve(add).unwrap();
    }
    assert_eq!(served, 20);
    let _client = asker.join().unwrap();
}

#[test]
fn a_step_does_not_wait_for_requests() {
    let t = TestDomain::new();
    let mut server_side = t.component("server");
    let mut server = server_side.serve::<Add>("/add").unwrap();
    let schedule = crom::Schedule::every(Duration::from_millis(2)).handle_signals(false).max_cycles(3);
    let mut refused = 0;
    server_side
        .run(schedule, &mut server, |_, server| {
            match server.wait(Duration::from_millis(5)) {
                Err(Error::WouldBlock { what, .. }) if what.contains("serve()") => refused += 1,
                other => panic!("a step waited: {other:?}"),
            }
            // Zero does not wait: a step may ask whether there is something.
            assert!(!server.wait(Duration::ZERO)?);
            Ok(())
        })
        .unwrap();
    assert_eq!(refused, 3);
}

#[test]
fn an_answer_outlives_the_server_that_gave_it() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut client = client_side.client::<Add>("/add").unwrap();
    // The client never looked for a server: it asks as soon as one is there, and the
    // server answers and leaves before the client looks for the answer.
    for round in 0..5 {
        let mut server = server_side.serve::<Add>("/add").unwrap();
        let number = client.call(&AddRequest { a: round, b: 1 }).unwrap();
        let more = client.call(&AddRequest { a: round, b: 2 }).unwrap();
        assert_eq!(server.serve(add).unwrap(), 2);
        drop(server);
        assert_eq!(client.take().unwrap(), Some((number, AddResponse { sum: round + 1 })), "round {round}");
        assert_eq!(client.take().unwrap(), Some((more, AddResponse { sum: round + 2 })), "round {round}");
        assert_eq!(client.take().unwrap(), None);
        assert!(!client.server_ready());
    }
    drop(client);
    assert_eq!(t.data_files(), 0);
}

#[test]
fn what_is_asked_as_soon_as_a_server_is_seen_is_answered() {
    // A client that waits for the server and asks at once, against servers that are
    // just starting: the request must not fall in the gap of the start of the server.
    let t = TestDomain::new();
    let mut client_side = t.component("client");
    let mut client = client_side.client::<Add>("/add").unwrap();
    for round in 0..200 {
        let stop = Arc::new(AtomicBool::new(false));
        let (domain, stopped) = (t.dir.clone(), stop.clone());
        let server = std::thread::spawn(move || {
            let t = TestDomain { dir: domain };
            let mut component = t.component("server");
            let mut server = component.serve::<Add>("/add").unwrap();
            let mut served = 0;
            while !stopped.load(Ordering::Relaxed) {
                served += server.serve(add).unwrap();
                std::thread::yield_now();
            }
            std::mem::forget(t);
            served
        });
        let deadline = Instant::now() + LONG;
        while !client.server_ready() {
            assert!(Instant::now() < deadline, "no server in round {round}");
            std::hint::spin_loop();
        }
        // Several at once: none may be lost between two looks of whoever reads them,
        // not even by a reader that found the slot of the other side this very instant.
        let numbers: Vec<u64> = (0..5).map(|n| client.call(&AddRequest { a: round, b: n }).unwrap()).collect();
        let mut answers = Vec::new();
        while answers.len() < numbers.len() {
            assert!(Instant::now() < deadline, "round {round}: only {answers:?}");
            match client.take().unwrap() {
                Some(answer) => answers.push(answer),
                None => std::thread::yield_now(),
            }
        }
        stop.store(true, Ordering::Relaxed);
        assert_eq!(server.join().unwrap(), 5, "round {round}");
        for (n, (number, answer)) in answers.iter().enumerate() {
            assert_eq!((*number, *answer), (numbers[n], AddResponse { sum: round + n as i64 }), "round {round}");
        }
        while client.server_ready() {
            assert!(Instant::now() < deadline, "the server of round {round} stays");
        }
    }
}

#[test]
fn asking_without_a_time_waits_the_one_of_every_language() {
    assert_eq!(crom::SERVICE_TIMEOUT, Duration::from_secs(5));
    let t = TestDomain::new();
    let mut client_side = t.component("client");
    let mut client = client_side.client::<Add>("/add").unwrap();
    let started = Instant::now();
    let nobody = client.ask(&AddRequest { a: 1, b: 1 });
    let took = started.elapsed();
    assert!(matches!(&nobody, Err(Error::Unanswered { reason, .. }) if reason.contains("5s")), "{nobody:?}");
    assert!(took >= crom::SERVICE_TIMEOUT && took < crom::SERVICE_TIMEOUT * 2, "{took:?}");
}

#[test]
fn asking_and_waiting_for_the_answer_all_in_one() {
    let t = TestDomain::new();
    let mut client_side = t.component("client");
    let mut client = client_side.client::<Add>("/add").unwrap();
    // Nobody serves: said after the time given, not for ever.
    let started = Instant::now();
    let nobody = client.ask_within(&AddRequest { a: 1, b: 1 }, Duration::from_millis(60));
    assert!(
        matches!(&nobody, Err(Error::Unanswered { name, reason }) if name == "/add" && reason.contains("nobody serves"))
    );
    assert!(started.elapsed() >= Duration::from_millis(60) && started.elapsed() < LONG);

    let stop = Arc::new(AtomicBool::new(false));
    let (domain, stopped) = (t.dir.clone(), stop.clone());
    let server = std::thread::spawn(move || {
        let t = TestDomain { dir: domain };
        // The server arrives while the client is already asking.
        std::thread::sleep(Duration::from_millis(30));
        let mut component = t.component("server");
        let mut server = component.serve::<Add>("/add").unwrap();
        while !stopped.load(Ordering::Relaxed) {
            // Slow to answer when asked to be.
            server
                .serve(|request| {
                    if request.a < 0 {
                        std::thread::sleep(Duration::from_millis(80));
                    }
                    add(request)
                })
                .unwrap();
            std::thread::yield_now();
        }
        std::mem::forget(t);
    });
    for n in 0..50 {
        assert_eq!(client.ask_within(&AddRequest { a: n, b: 1000 }, LONG).unwrap(), AddResponse { sum: n + 1000 });
    }
    // An answer that does not come in time is said too; the late answer bothers nobody.
    let late = client.ask_within(&AddRequest { a: -1, b: 0 }, Duration::from_millis(20));
    assert!(matches!(late, Err(Error::Unanswered { reason, .. }) if reason.contains("no answer")));
    assert_eq!(client.ask_within(&AddRequest { a: 2, b: 3 }, LONG).unwrap(), AddResponse { sum: 5 });
    // Without a time, the one of every language.
    assert_eq!(client.ask(&AddRequest { a: 4, b: 4 }).unwrap(), AddResponse { sum: 8 });

    // In a step: ask in one cycle, look for the answer in the next ones. Only the answer
    // to the last request counts.
    assert_eq!(client.answer().unwrap(), None);
    client.call(&AddRequest { a: 1, b: 1 }).unwrap();
    client.call(&AddRequest { a: 20, b: 22 }).unwrap();
    let deadline = Instant::now() + LONG;
    let answer = loop {
        if let Some(answer) = client.answer().unwrap() {
            break answer;
        }
        assert!(Instant::now() < deadline, "no answer");
        std::thread::yield_now();
    };
    assert_eq!(answer, AddResponse { sum: 42 });
    assert_eq!(client.answer().unwrap(), None, "an answer is given once");
    stop.store(true, Ordering::Relaxed);
    server.join().unwrap();
}

#[test]
fn a_step_does_not_wait_for_an_answer_it_asks_and_looks_later() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve::<Add>("/add").unwrap();
    let mut client = client_side.client::<Add>("/add").unwrap();
    assert!(!crom::in_step());
    let schedule = crom::Schedule::every(Duration::from_millis(2)).handle_signals(false).max_cycles(40);
    let mut refused = Vec::new();
    let mut answers = Vec::new();
    let report = client_side
        .run(schedule, &mut client, |ctx, client| {
            assert!(crom::in_step());
            if ctx.number() == 1 {
                // What waits is refused, with what to use instead, and sends nothing.
                for result in [
                    client.ask_within(&AddRequest { a: 1, b: 1 }, LONG).map(|_| ()),
                    client.call_wait(&AddRequest { a: 1, b: 1 }, LONG).map(|_| ()),
                ] {
                    match result {
                        Err(Error::WouldBlock { name, what }) => refused.push(format!("{name}: {what}")),
                        other => panic!("not refused: {other:?}"),
                    }
                }
                // The way of a step: ask now...
                assert_eq!(client.call(&AddRequest { a: 20, b: 22 })?, 1, "the refused calls sent nothing");
            }
            // ...and look in the cycles that follow, without waiting.
            if let Some(answer) = client.answer()? {
                answers.push((ctx.number(), answer.sum));
            }
            // The server of this test lives in the same thread: it serves between looks.
            server.serve(add)?;
            Ok(())
        })
        .unwrap();
    assert!(!crom::in_step());
    assert_eq!(refused.len(), 2);
    assert!(refused[0].contains("/add: ask() waits; in a step use call()"), "{refused:?}");
    assert!(refused[1].contains("call_wait() waits"), "{refused:?}");
    assert_eq!(answers.len(), 1, "{answers:?}");
    assert_eq!(answers[0].1, 42);
    assert!(answers[0].0 > 1, "the answer came in a later cycle");
    // The step never waited: none of them took anything like the time given to wait.
    assert_eq!(report.steps, 40);
    assert!(report.max_step < Duration::from_secs(1), "{:?}", report.max_step);
    // Outside a step, waiting is allowed again.
    let stop = AtomicBool::new(false);
    std::thread::scope(|scope| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| stop.store(true, Ordering::Relaxed));
        let stop = &stop;
        let server = &mut server;
        scope.spawn(move || {
            while !stop.load(Ordering::Relaxed) {
                server.serve(add).unwrap();
                std::thread::yield_now();
            }
        });
        let asked = client.ask_within(&AddRequest { a: 2, b: 3 }, LONG);
        stop.store(true, Ordering::Relaxed);
        assert_eq!(asked.unwrap(), AddResponse { sum: 5 });
    });
    // A cycle that goes away in the middle of a step leaves the thread out of it.
    let mut cycle = crom::Cycle::new(schedule).unwrap();
    assert!(matches!(cycle.begin(&mut ()).unwrap(), crom::Begin::Step(_)));
    assert!(crom::in_step());
    drop(cycle);
    assert!(!crom::in_step());
}

#[test]
fn every_client_gets_its_own_answers() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut server = c.serve::<Add>("/add").unwrap();
    let mut clients: Vec<_> = (0..4).map(|_| c.client::<Add>("/add").unwrap()).collect();
    for (who, client) in clients.iter_mut().enumerate() {
        for n in 0..5 {
            client.call(&AddRequest { a: who as i64 * 1000, b: n }).unwrap();
        }
    }
    assert_eq!(server.serve(add).unwrap(), 20);
    for (who, client) in clients.iter_mut().enumerate() {
        for n in 0..5 {
            assert_eq!(client.take().unwrap(), Some((n as u64 + 1, AddResponse { sum: who as i64 * 1000 + n })));
        }
        assert_eq!(client.take().unwrap(), None, "client {who} got an answer that was not its own");
    }
    // Two servers of one service: every request is answered by both, and a client takes one.
    let mut second = c.serve::<Add>("/add").unwrap();
    clients[0].call(&AddRequest { a: 7, b: 7 }).unwrap();
    assert_eq!((server.serve(add).unwrap(), second.serve(|_| AddResponse { sum: -1 }).unwrap()), (1, 1));
    let (number, answer) = clients[0].take().unwrap().unwrap();
    assert!(number == 6 && (answer.sum == 14 || answer.sum == -1));
    assert_eq!(clients[0].take().unwrap(), None);
}

#[test]
fn waiting_for_an_answer() {
    let t = TestDomain::new();
    let stop = Arc::new(AtomicBool::new(false));
    let mut client_side = t.component("client");
    let mut client = client_side.client::<Add>("/add").unwrap();
    // Nobody answers: the wait ends in time, and says so.
    let start = Instant::now();
    assert_eq!(client.call_wait(&AddRequest { a: 1, b: 1 }, Duration::from_millis(40)).unwrap(), None);
    assert!(start.elapsed() >= Duration::from_millis(40) && start.elapsed() < Duration::from_secs(5));

    let server = {
        let (mut c, stop) = (t.component("server"), stop.clone());
        std::thread::spawn(move || {
            let mut server = c.serve::<Add>("/add").unwrap();
            let mut served = 0;
            while !stop.load(Ordering::SeqCst) {
                served += server.serve(add).unwrap();
                std::thread::sleep(Duration::from_micros(200));
            }
            served
        })
    };
    // The request that timed out was asked to nobody: the server does not answer it, and
    // the next calls are not confused by it.
    let deadline = Instant::now() + LONG;
    while !client.server_ready() {
        assert!(Instant::now() < deadline, "the server never appeared");
        std::thread::sleep(Duration::from_millis(1));
    }
    for n in 0..50 {
        assert_eq!(client.call_wait(&AddRequest { a: n, b: n }, LONG).unwrap(), Some(AddResponse { sum: 2 * n }));
    }
    assert_eq!(client.take().unwrap(), None);
    stop.store(true, Ordering::SeqCst);
    assert_eq!(server.join().unwrap(), 50);
}

#[test]
fn what_is_wrong_is_reported_and_harms_nobody() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    let mut server = c.serve_with::<Add>("/add", Options::with_capacity(64)).unwrap();
    let mut client = c.client::<Add>("/add").unwrap();
    // The same name with another type: refused when it is asked for.
    struct Other;
    impl Service for Other {
        const TYPE: &'static str = "test_srvs/srv/Other";
        type Request = AddResponse;
        type Response = AddRequest;
    }
    assert!(matches!(c.client::<Other>("/add"), Err(Error::TypeMismatch { .. })));
    assert!(matches!(c.serve::<Other>("/add"), Err(Error::TypeMismatch { .. })));
    assert!(matches!(c.client_bytes("/add", "test_srvs/srv/Nothing", Options::default()), Err(Error::Type(_))));
    assert!(matches!(c.serve::<Add>("bad name!"), Err(Error::Name(_))));

    // Requests that are not what the service takes, among good ones.
    let mut raw = c.client_bytes("/add", Add::TYPE, Options::default()).unwrap();
    client.call(&AddRequest { a: 1, b: 2 }).unwrap();
    raw.call(&[0, 1, 0, 0, 9]).unwrap();
    raw.call(&[]).unwrap();
    client.call(&AddRequest { a: 3, b: 4 }).unwrap();
    assert!(matches!(server.serve(add), Err(Error::Message { .. })));
    // The good ones were answered, the bad ones were not, and none is seen again.
    assert_eq!(client.take().unwrap(), Some((1, AddResponse { sum: 3 })));
    assert_eq!(client.take().unwrap(), Some((2, AddResponse { sum: 7 })));
    assert_eq!((raw.take().unwrap(), server.serve(add).unwrap()), (None, 0));

    // A request or an answer larger than any of its type is refused, and nothing is sent.
    assert!(matches!(raw.call(&[0u8; 70_000]), Err(Error::TooLarge { .. })));
    let number = raw.call(&[0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0]).unwrap();
    // Fixed: what was declared is all there is. Elastic, it would make room.
    let fixed = Options { fixed: true, ..Options::with_capacity(8) };
    let mut raw_server = c.serve_bytes("/small", Add::TYPE, fixed).unwrap();
    assert_eq!(raw_server.capacity(), 8);
    let mut small = c.client_bytes("/small", Add::TYPE, fixed).unwrap();
    small.call(&[1, 2, 3]).unwrap();
    let (request, ticket) = raw_server.take().unwrap().unwrap();
    assert_eq!(request, [1, 2, 3]);
    assert!(matches!(raw_server.reply(ticket, &[0u8; 9]), Err(Error::TooLarge { .. })));
    raw_server.reply(ticket, &[9u8; 8]).unwrap();
    assert_eq!(small.take().unwrap(), Some((1, &[9u8; 8][..])));
    assert_eq!(server.serve(add).unwrap(), 1);
    assert_eq!(raw.take().unwrap().map(|(n, b)| (n, numbers(b, 1).unwrap()[0])), Some((number, 3)));
}

#[test]
fn a_service_is_recorded_as_one_and_its_topics_stay_hidden() {
    let t = TestDomain::new();
    let (mut a, mut b) = (t.component("server"), t.component("client"));
    let mut server = a.serve::<Add>("/add").unwrap();
    let _client = b.client::<Add>("/add").unwrap();
    assert_eq!(server.serve(add).unwrap(), 0, "it sees its client");
    let records: Vec<_> = scan(&t.domain().endpoints_dir()).unwrap().into_iter().map(|(_, r)| r.unwrap()).collect();
    let shown: Vec<_> = records.iter().filter(|r| !is_internal(&r.topic)).collect();
    assert_eq!(shown.len(), 2, "{records:?}");
    for (node, direction) in [("server", Direction::ServiceServer), ("client", Direction::ServiceClient)] {
        let record = shown.iter().find(|r| r.node == node).unwrap();
        assert_eq!(
            (record.direction, record.topic.as_str(), record.ros_type.as_str()),
            (direction, "/add", "test_srvs/srv/Add")
        );
    }
    // The hidden ones: requests and the replies to the client, written and read from each side.
    let hidden: Vec<_> = records.iter().filter(|r| is_internal(&r.topic)).collect();
    assert_eq!(hidden.len(), 4);
    let reply = hidden.iter().find(|r| r.topic != "/add/_crom_request").unwrap().topic.clone();
    assert!(reply.starts_with("/add/_crom_reply/c"), "{reply}");
    assert!(hidden.iter().all(|r| r.topic == "/add/_crom_request" || r.topic == reply), "{hidden:?}");
    assert!(!is_internal("/add") && !is_internal("/add/_crom_request/more") && is_internal("/x/_crom_reply/c1"));
}

// A thread that keeps using what it made until told to stop, as a program does.
struct Running {
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Running {
    fn start(dir: PathBuf, body: impl FnOnce(&TestDomain, &AtomicBool) + Send + 'static) -> Running {
        let stop = Arc::new(AtomicBool::new(false));
        let s = stop.clone();
        let thread = std::thread::spawn(move || {
            let t = TestDomain { dir };
            body(&t, &s);
            std::mem::forget(t);
        });
        Running { stop, thread: Some(thread) }
    }
}

impl Drop for Running {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

fn until(what: &str, mut f: impl FnMut() -> bool) {
    let start = Instant::now();
    while !f() {
        assert!(start.elapsed() < Duration::from_secs(10), "{what}");
        std::thread::sleep(Duration::from_millis(2));
    }
}

#[test]
fn servers_and_clients_are_pointed_elsewhere_from_outside_as_one() {
    use crom::remote::{self, PortKind};
    let t = TestDomain::new();
    // Two servers in one component: one adds, the other multiplies.
    let servers = Running::start(t.dir.clone(), |t, stop| {
        let mut c = t.component("servers");
        let mut adds = c.serve::<Add>("/add").unwrap();
        let mut times = c.serve::<Add>("/times").unwrap();
        while !stop.load(Ordering::SeqCst) {
            adds.serve(add).unwrap();
            times.serve(|r: &AddRequest| AddResponse { sum: r.a * r.b }).unwrap();
            std::thread::sleep(Duration::from_millis(1));
        }
    });
    // A client that keeps asking 3 and 4, and says what it heard last.
    let heard = Arc::new(std::sync::Mutex::new(None::<i64>));
    let h = heard.clone();
    let client = Running::start(t.dir.clone(), move |t, stop| {
        let mut c = t.component("client");
        let mut asker = c.client::<Add>("/add").unwrap();
        while !stop.load(Ordering::SeqCst) {
            asker.call(&AddRequest { a: 3, b: 4 }).unwrap();
            while let Some((_, answer)) = asker.take().unwrap() {
                *h.lock().unwrap() = Some(answer.sum);
            }
            std::thread::sleep(Duration::from_millis(2));
        }
    });
    let last = || *heard.lock().unwrap();
    until("the sum", || last() == Some(7));

    // Each one is a port of its own, with its kind and type; what the library serves for
    // the component (its parameters) is not.
    let ports = remote::ports(&t.domain());
    let kinds: Vec<(&str, PortKind, &str)> =
        ports.iter().flat_map(|c| c.ports.iter().map(|p| (p.declared.as_str(), p.kind, p.ros_type.as_str()))).collect();
    assert_eq!(
        kinds,
        [
            ("/add", PortKind::Client, "test_srvs/srv/Add"),
            ("/add", PortKind::Server, "test_srvs/srv/Add"),
            ("/times", PortKind::Server, "test_srvs/srv/Add")
        ]
    );

    // The client asks the other service: the product comes back.
    let wait = Duration::from_secs(5);
    let done = remote::remap(&t.domain(), "/client", &[("/add", "/times")], None, wait).unwrap();
    assert_eq!(
        done,
        [remote::Remapped { port: "/add".into(), kind: PortKind::Client, before: "/add".into(), now: "/times".into() }]
    );
    until("the product", || last() == Some(12));

    // The server that multiplies moves: nobody answers the client where it asks...
    remote::remap(&t.domain(), "/servers", &[("/times", "/product")], None, wait).unwrap();
    // What it answered before it left still arrives (nothing written is lost): let it.
    std::thread::sleep(Duration::from_millis(100));
    *heard.lock().unwrap() = None;
    std::thread::sleep(Duration::from_millis(100));
    assert_eq!(last(), None, "answered by a server that left");
    // ...until it goes there too.
    remote::remap(&t.domain(), "/client", &[("/add", "/product")], None, wait).unwrap();
    until("the product again", || last() == Some(12));
    let now: Vec<(&str, String)> = remote::ports(&t.domain())
        .iter()
        .flat_map(|c| c.ports.iter().map(|p| (p.declared.as_str(), p.current.clone())))
        .collect::<Vec<_>>()
        .into_iter()
        .map(|(d, c)| (if d == "/add" { "/add" } else { "/times" }, c))
        .collect();
    assert!(now.contains(&("/times", "/product".to_string())), "{now:?}");

    // A service of another type is refused, and nothing changes.
    let mut other_side = t.component("other");
    let _other = other_side.serve::<OtherSrv>("/other").unwrap();
    let e = remote::remap(&t.domain(), "/client", &[("/add", "/other")], None, wait).unwrap_err();
    assert!(e.to_string().contains("carries test_srvs/srv/Other"), "{e}");
    // Back where they were declared.
    remote::reset(&t.domain(), "/client", wait).unwrap();
    remote::reset(&t.domain(), "/servers", wait).unwrap();
    until("the sum again", || last() == Some(7));
    drop((client, servers));
}

struct OtherSrv;

impl Service for OtherSrv {
    const TYPE: &'static str = "test_srvs/srv/Other";
    type Request = AddRequest;
    type Response = AddResponse;
}

#[test]
fn a_server_handed_to_the_cycles_moves_when_a_cycle_begins() {
    use crom::remote;
    let t = TestDomain::new();
    let _servers = Running::start(t.dir.clone(), |t, stop| {
        let mut c = t.component("cycled");
        let mut server = c.serve::<Add>("/add").unwrap();
        let schedule = crom::Schedule::every(Duration::from_millis(2)).handle_signals(false);
        let _ = c.run(schedule, &mut server, |ctx, server| {
            server.serve(add)?;
            if stop.load(Ordering::SeqCst) {
                ctx.stop();
            }
            Ok(())
        });
    });
    let mut client_side = t.component("asker");
    let mut client = client_side.client::<Add>("/moved").unwrap();
    assert!(!client.server_ready());
    until("the server is there", || {
        remote::ports(&t.domain()).iter().any(|c| c.node == "/cycled" && !c.ports.is_empty())
    });
    remote::remap(&t.domain(), "/cycled", &[("/add", "/moved")], None, Duration::from_secs(5)).unwrap();
    until("the server where it went", || client.server_ready());
    client.call(&AddRequest { a: 20, b: 22 }).unwrap();
    let mut answer = None;
    until("the answer", || {
        answer = client.take().unwrap().map(|(_, r)| r.sum);
        answer.is_some()
    });
    assert_eq!(answer, Some(42));
}

#[test]
fn a_server_takes_every_client_that_comes_each_on_a_topic_of_its_own() {
    // No seat of a shared reply topic limits the clients (D-171): a server with room for
    // eight readers serves twelve, each answered on its own topic.
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("clients"));
    let eight = Options { max_readers: 8, ..Options::default() };
    let mut server = server_side.serve_with::<Add>("/add", eight).unwrap();
    let mut clients: Vec<_> = (0..12).map(|_| client_side.client::<Add>("/add").unwrap()).collect();
    assert_eq!(server.serve(add).unwrap(), 0);
    for (n, c) in clients.iter_mut().enumerate() {
        assert!(c.server_ready());
        c.call(&AddRequest { a: n as i64, b: 100 }).unwrap();
    }
    assert_eq!(server.serve(add).unwrap(), 12);
    for (n, c) in clients.iter_mut().enumerate() {
        assert_eq!(c.take().unwrap().map(|(_, r)| r.sum), Some(n as i64 + 100));
        assert_eq!(c.take().unwrap(), None);
    }
    assert_eq!(reply_topics(&t, "/add"), 12);
}

// The reply topics of `service` that have a writer now.
fn reply_topics(t: &TestDomain, service: &str) -> usize {
    let prefix = format!("{service}/_crom_reply/");
    let records: Vec<_> = scan(&t.domain().endpoints_dir()).unwrap().into_iter().filter_map(|(_, r)| r.ok()).collect();
    records.iter().filter(|r| r.direction == Direction::Publisher && r.topic.starts_with(&prefix)).count()
}

// Root cause of the churn failure: every reply of a server went through one bounded history
// shared by all its clients; a client that looked after `history` replies to others had
// lost its own, silently. Each client has its own reply topic now (D-171).
#[test]
fn an_answer_is_not_lost_when_other_clients_are_answered_before_it_is_looked_for() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve_with::<Add>("/busy", Options { history: 4, ..Options::default() }).unwrap();
    let mut slow = client_side.client::<Add>("/busy").unwrap();
    let mut busy = client_side.client::<Add>("/busy").unwrap();
    assert_eq!(server.serve(add).unwrap(), 0, "the server sees its clients");
    assert!(slow.server_ready() && busy.server_ready());
    let asked = slow.call(&AddRequest { a: 40, b: 2 }).unwrap();
    assert_eq!(server.serve(add).unwrap(), 1, "the server saw the request");
    // Before the slow client looks, the server answers another client a few times.
    for n in 0..16 {
        busy.call(&AddRequest { a: n, b: 0 }).unwrap();
        assert_eq!(server.serve(add).unwrap(), 1);
        assert_eq!(busy.take().unwrap(), Some((n as u64 + 1, AddResponse { sum: n })));
    }
    assert_eq!(slow.take().unwrap(), Some((asked, AddResponse { sum: 42 })), "the answer was overwritten");
    assert_eq!(slow.take().unwrap(), None);
}

#[test]
fn a_client_that_asks_more_than_its_server_keeps_without_looking_is_told_what_it_lost() {
    // Its own answers overwritten: `Lost` once, with how many, never a silent timeout; the
    // ones kept come after it, in order. Its server keeps 4 for it, its requests 16 (the
    // deeper is kept): it asks 40 times, answered as it goes, and never looks meanwhile.
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve_with::<Add>("/add", Options { history: 4, ..Options::default() }).unwrap();
    let mut client = client_side.client::<Add>("/add").unwrap();
    assert_eq!(server.serve(add).unwrap(), 0);
    for n in 1..=40 {
        client.call(&AddRequest { a: n, b: 0 }).unwrap();
        if n % 5 == 0 {
            assert_eq!(server.serve(add).unwrap(), 5);
        }
    }
    let lost = client.take().unwrap_err();
    let said = lost.to_string();
    assert!(matches!(lost, Error::Lost { count, .. } if count > 0), "{lost:?}");
    let Error::Lost { count, .. } = lost else { unreachable!() };
    assert!(said.starts_with("/add: ") && said.contains("history"), "{said}");
    let mut kept = Vec::new();
    while let Some((number, answer)) = client.take().unwrap() {
        assert_eq!(answer.sum, number as i64);
        kept.push(number);
    }
    // Every answer is either lost and counted, or handed out; the last ones are kept.
    assert_eq!(kept.len() as u64 + count, 40, "{kept:?}");
    assert_eq!(kept.last(), Some(&40));
    assert!(kept.windows(2).all(|w| w[1] == w[0] + 1), "{kept:?}");
    // Keeping up, nothing more is lost; and the one-call forms do not stumble on old losses.
    for n in 41..=50 {
        client.call(&AddRequest { a: n, b: 0 }).unwrap();
    }
    assert_eq!(server.serve(add).unwrap(), 10);
    let started = Instant::now();
    let asker = std::thread::spawn(move || {
        let answer = client.ask(&AddRequest { a: 1, b: 1 });
        (client, answer)
    });
    while !asker.is_finished() {
        server.serve(add).unwrap();
        assert!(started.elapsed() < LONG, "no answer");
        std::thread::sleep(Duration::from_millis(1));
    }
    let (mut client, answer) = asker.join().unwrap();
    assert_eq!(answer.unwrap(), AddResponse { sum: 2 });
    assert_eq!(client.take().unwrap(), None);
}

#[test]
fn a_client_that_calls_faster_than_its_server_takes_is_told_which_requests_were_lost() {
    // Its requests overwritten in its own history before the server took them: the server
    // counts them, and tells the client, whose take gives `Lost` (requests) once, before the
    // answers to the ones kept; never a silent timeout (D-171, rule 2).
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve::<Add>("/add").unwrap();
    let mut client = client_side.client_with::<Add>("/add", Options { history: 4, ..Options::default() }).unwrap();
    assert_eq!(server.serve(add).unwrap(), 0, "the server sees its client");
    assert!(client.server_ready());
    for n in 1..=40 {
        client.call(&AddRequest { a: n, b: 0 }).unwrap();
    }
    let served = server.serve(add).unwrap() as u64;
    let lost = server.lost();
    assert!(lost > 0, "its history keeps about four");
    assert_eq!(served + lost, 40);
    let told = client.take().unwrap_err();
    let said = told.to_string();
    assert!(matches!(told, Error::Lost { count, cause: crom::Loss::ByServer, .. } if count == lost), "{told:?}");
    assert!(said.starts_with("/add: ") && said.contains("lost by the server"), "{said}");
    let mut kept = Vec::new();
    while let Some((number, answer)) = client.take().unwrap() {
        assert_eq!(answer.sum, number as i64);
        kept.push(number);
    }
    let expected: Vec<u64> = (lost + 1..=40).collect();
    assert_eq!(kept, expected, "the ones kept, answered in order");
    assert_eq!(client.lost(), lost);
    // `crom ps` shows what the server lost.
    let ps = crom::system::answer(&t.domain(), "ps", None).unwrap();
    assert!(ps.contains(&format!("\"lost\": {lost}")) || ps.contains(&format!("\"lost\":{lost}")), "{ps}");
    // Keeping up, nothing more is lost, and the client is not told again.
    for n in 41..=43 {
        client.call(&AddRequest { a: n, b: 0 }).unwrap();
        assert_eq!(server.serve(add).unwrap(), 1);
        assert_eq!(client.take().unwrap().map(|(number, _)| number), Some(n as u64));
    }
    assert_eq!((server.lost(), client.lost(), client.take().unwrap()), (lost, lost, None));
}

#[test]
fn a_client_that_keeps_many_requests_is_kept_as_many_answers() {
    // Its reply topic keeps what its requests keep, when more than the server keeps: the
    // client decides how many it may have in flight (the gateway asks so).
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve::<Add>("/add").unwrap();
    let mut client = client_side.client_with::<Add>("/add", Options { history: 64, ..Options::default() }).unwrap();
    assert_eq!(server.serve(add).unwrap(), 0);
    for n in 1..=60 {
        client.call(&AddRequest { a: n, b: 0 }).unwrap();
    }
    assert_eq!(server.serve(add).unwrap(), 60);
    for n in 1..=60 {
        assert_eq!(client.take().unwrap(), Some((n as u64, AddResponse { sum: n })));
    }
    assert_eq!(client.take().unwrap(), None);
}

#[test]
fn a_reply_topic_lives_as_long_as_its_client() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve::<Add>("/add").unwrap();
    let mut first = client_side.client::<Add>("/add").unwrap();
    let second = client_side.client::<Add>("/add").unwrap();
    assert_eq!(reply_topics(&t, "/add"), 0, "the server did not look yet");
    // A server asleep in wait opens the topic of a client that comes.
    assert!(!server.wait(Duration::from_millis(50)).unwrap());
    assert_eq!(reply_topics(&t, "/add"), 2);
    first.call(&AddRequest { a: 1, b: 1 }).unwrap();
    drop(second);
    assert_eq!(server.serve(add).unwrap(), 1);
    assert_eq!(reply_topics(&t, "/add"), 1, "the topic of a client gone goes with it");
    assert_eq!(first.take().unwrap(), Some((1, AddResponse { sum: 2 })));
    drop(first);
    assert_eq!(server.serve(add).unwrap(), 0);
    assert_eq!(reply_topics(&t, "/add"), 0);
    drop(server);
    assert_eq!(t.data_files(), 0);
}

// A client in a thread of its own that asks `n` times, `gap` apart, and says how long each
// answer took to come back.
// Whether this machine lets a thread run real time: how soon an answer comes is promised only
// between real-time threads (16.18, the rule of time).
fn realtime() -> bool {
    std::thread::spawn(|| crom_shm::rt::RealTime::enter(1, None).is_ok()).join().unwrap()
}

fn ask_in_turn(t: &TestDomain, n: i64, gap: Duration) -> std::thread::JoinHandle<Vec<Duration>> {
    let mut asking = t.component("asking");
    std::thread::spawn(move || {
        // Real time where permitted: it asks when it says, and sees the answer when it comes.
        let _rt = crom_shm::rt::RealTime::enter(20, None).ok();
        let mut client = asking.client::<Add>("/add").unwrap();
        let deadline = Instant::now() + Duration::from_secs(20);
        while !client.server_ready() {
            assert!(Instant::now() < deadline, "the server never came");
            std::thread::sleep(Duration::from_millis(5));
        }
        std::thread::sleep(Duration::from_millis(100));
        let mut took = Vec::new();
        for a in 0..n {
            std::thread::sleep(gap);
            let asked = Instant::now();
            let id = client.call(&AddRequest { a, b: 1 }).unwrap();
            loop {
                if let Some((got, answer)) = client.take().unwrap() {
                    assert_eq!((got, answer.sum), (id, a + 1));
                    break;
                }
                assert!(Instant::now() < deadline, "no answer to {a}");
                std::thread::sleep(Duration::from_micros(200));
            }
            took.push(asked.elapsed());
        }
        took
    })
}

#[test]
fn an_activity_on_requests_runs_when_it_is_asked_and_never_by_a_clock() {
    // D-161: a request to a server of the activity wakes it, as data does.
    let t = TestDomain::new();
    let mut side = t.component("server");
    let server = side.serve::<Add>("/add").unwrap();
    let mut answer = side
        .activity(
            "answer",
            Schedule::on_requests().handle_signals(false).max_cycles(4).realtime(crom::Realtime::IfPermitted),
        )
        .unwrap();
    answer
        .step(server, |_, server| {
            assert_eq!(server.serve(add)?, 1, "each run has one request to answer");
            Ok(())
        })
        .unwrap();
    let asking = ask_in_turn(&t, 4, Duration::from_millis(80));
    let reports = crom::run(&[&side], vec![answer], vec![]).map(|r| r.activities).unwrap();
    let took = asking.join().unwrap();
    assert_eq!(reports[0].steps, 4, "{reports:?}");
    assert!(!realtime() || took.iter().all(|d| *d < Duration::from_millis(60)), "{took:?}");
}

// A step of a chain woken by the requests to its server (D-161): answered as they come,
// between the cycles of its chain, at most as often as it says (without at_most, as often as
// its chain has cycles).
#[test]
fn a_step_of_a_chain_on_requests_runs_when_it_is_asked() {
    let t = TestDomain::new();
    let mut side = t.component("server");
    let server = side.serve::<Add>("/add").unwrap();
    let side = side;
    let served = Arc::new(AtomicU32::new(0));
    let s = served.clone();
    let mut chain = crom::Chain::new(
        "serve",
        Schedule::every(Duration::from_secs(1)).handle_signals(false).realtime(crom::Realtime::IfPermitted),
    );
    chain
        .add(&side, server, move |ctx, server| {
            let n = u32::try_from(server.serve(add)?).unwrap_or(0);
            if s.fetch_add(n, Ordering::SeqCst) + n >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap()
        .cycle("serve")
        .on_request()
        .at_most(100.0);
    let asking = ask_in_turn(&t, 3, Duration::from_millis(80));
    crom::run(&[&side], vec![], vec![chain]).unwrap();
    let took = asking.join().unwrap();
    assert_eq!(served.load(Ordering::SeqCst), 3);
    assert!(!realtime() || took.iter().all(|d| *d < Duration::from_millis(60)), "{took:?}");
}

#[test]
fn a_run_on_requests_with_a_clock_runs_by_both_and_needs_a_server() {
    let t = TestDomain::new();
    let mut side = t.component("server");
    let server = side.serve::<Add>("/add").unwrap();
    let served = Arc::new(AtomicU32::new(0));
    let s = served.clone();
    let asking = ask_in_turn(&t, 3, Duration::from_millis(80));
    // A clock of a second, and its requests answered as they come.
    let schedule = Schedule::every(Duration::from_secs(1))
        .handle_signals(false)
        .on_request()
        .at_most(100.0)
        .realtime(crom::Realtime::IfPermitted);
    side.run(schedule, server, move |ctx, server| {
        let n = server.serve(add)?;
        if s.fetch_add(u32::try_from(n).unwrap_or(0), Ordering::SeqCst) + u32::try_from(n).unwrap_or(0) >= 3 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    let took = asking.join().unwrap();
    assert_eq!(served.load(Ordering::SeqCst), 3);
    assert!(!realtime() || took.iter().all(|d| *d < Duration::from_millis(60)), "{took:?}");
    // On requests with no server among its ports: said before anything runs.
    let lone = t.component("lone");
    let mut nothing = lone.activity("nothing", Schedule::on_requests().handle_signals(false)).unwrap();
    nothing.step((), |_, _| Ok(())).unwrap();
    let err = crom::run(&[&lone], vec![nothing], vec![]).map(|r| r.activities).unwrap_err();
    assert!(err.to_string().contains("no server"), "{err}");
}

// Shared memory the domain takes now: the pages written, not the length of the files.
fn memory(t: &TestDomain) -> u64 {
    std::fs::read_dir(&t.dir)
        .unwrap()
        .filter_map(Result::ok)
        .map(|e| std::os::unix::fs::MetadataExt::blocks(&e.metadata().unwrap()) * 512)
        .sum()
}

// A server with `n` clients that asked once and took their answer; how long `rounds` rounds
// of every client asking once and taking once took, in µs.
fn clients_cost(t: &TestDomain, n: usize, rounds: usize) -> (u64, u128) {
    let (mut server_side, mut client_side) = (t.component("server"), t.component("clients"));
    let mut server = server_side.serve::<Add>("/add").unwrap();
    let mut clients: Vec<_> = (0..n).map(|_| client_side.client::<Add>("/add").unwrap()).collect();
    server.serve(add).unwrap();
    for c in &mut clients {
        assert!(c.server_ready());
        c.call(&AddRequest { a: 1, b: 1 }).unwrap();
    }
    server.serve(add).unwrap();
    for c in &mut clients {
        assert!(c.take().unwrap().is_some());
    }
    let bytes = memory(t);
    let started = Instant::now();
    for _ in 0..rounds {
        for c in &mut clients {
            c.call(&AddRequest { a: 2, b: 2 }).unwrap();
        }
        assert_eq!(server.serve(add).unwrap(), n);
        for c in &mut clients {
            assert_eq!(c.take().unwrap().map(|(_, r)| r.sum), Some(4));
        }
    }
    (bytes, started.elapsed().as_micros())
}

#[test]
fn memory_per_client_is_one_small_reply_topic() {
    // What one more client costs, server and client together, in shared memory written; and
    // what it costs every client to take its answers when the others are answered too.
    let (one, many) = (TestDomain::new(), TestDomain::new());
    let (one_bytes, one_us) = clients_cost(&one, 1, 50);
    let (many_bytes, many_us) = clients_cost(&many, 17, 50);
    let per_client = (many_bytes - one_bytes) / 16;
    eprintln!(
        "memory: 1 client {one_bytes} B, 17 clients {many_bytes} B, {per_client} B per client; \
         50 rounds: 1 client {one_us} us, 17 clients {many_us} us ({} us per client)",
        many_us / 17
    );
    // A reply topic of its own (4 KiB to start, 16 answers) and its request topic.
    assert!(per_client < 160 << 10, "{per_client} B per client");
}

// D-174: a server that runs in one way declares its schedule on its requests.
#[test]
fn a_component_that_declares_its_schedule_on_requests_answers_when_it_is_asked() {
    let t = TestDomain::new();
    let mut side = t.component("server");
    let server = side.serve::<Add>("/add").unwrap();
    let mut own = side
        .schedule(Schedule::on_requests().handle_signals(false).max_cycles(3).realtime(crom::Realtime::IfPermitted))
        .unwrap();
    own.step(server, |_, server| {
        assert_eq!(server.serve(add)?, 1, "each run has one request to answer");
        Ok(())
    })
    .unwrap();
    let asking = ask_in_turn(&t, 3, Duration::from_millis(80));
    let reports = crom::run(&[&side], vec![own], vec![]).map(|r| r.activities).unwrap();
    let took = asking.join().unwrap();
    assert_eq!(reports[0].steps, 3, "{reports:?}");
    assert!(!realtime() || took.iter().all(|d| *d < Duration::from_millis(60)), "{took:?}");
}

// A client that comes after the server's step went to sleep on its requests, with a clock of
// half a minute: the server attends it (opens its reply topic) when it comes, not at its next
// cycle, or the client would wait for a server that is there (D-173, found by the matrix).
#[test]
#[ignore = "open (D-173): the client is attended now, but a request of a writer that came while the step slept does not wake it; it is answered at the clock"]
fn a_server_asleep_on_its_requests_attends_a_client_that_comes_later() {
    let t = TestDomain::new();
    let mut side = t.component("server");
    let server = side.serve::<Add>("/add").unwrap();
    // At most 100 runs a second for the requests, besides its clock.
    let schedule = Schedule::every(Duration::from_secs(30))
        .handle_signals(false)
        .on_request()
        .at_most(100.0)
        .realtime(crom::Realtime::IfPermitted);
    let mut answer = side.activity("answer", schedule).unwrap();
    let served = Arc::new(AtomicU32::new(0));
    let gave_up = Arc::new(AtomicBool::new(false));
    let (s, g) = (served.clone(), gave_up.clone());
    answer
        .step(server, move |ctx, server| {
            let n = u32::try_from(server.serve(add)?).unwrap_or(0);
            // Done, or the client gave up: then its next cycle by the clock ends it.
            if s.fetch_add(n, Ordering::SeqCst) + n >= 3 || g.load(Ordering::SeqCst) {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    let mut asking = t.component("asking");
    let client = std::thread::spawn(move || {
        // The run is asleep by now: its first cycle ran, the next is 30 s away.
        std::thread::sleep(Duration::from_millis(500));
        let mut client = asking.client::<Add>("/add").unwrap();
        let came = Instant::now();
        while !client.server_ready() && came.elapsed() < Duration::from_secs(10) {
            std::thread::sleep(Duration::from_millis(5));
        }
        let ready = came.elapsed();
        if !client.server_ready() {
            // The run ends at the next instant of its clock, and the test says why.
            gave_up.store(true, Ordering::SeqCst);
            return ready;
        }
        for a in 0..3 {
            assert_eq!(
                client.call_wait(&AddRequest { a, b: 1 }, Duration::from_secs(10)).unwrap().map(|r| r.sum),
                Some(a + 1)
            );
        }
        ready
    });
    // Run in a thread of its own, waited for with a deadline: one that never ends fails here.
    let (done, ended) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let _ = done.send(crom::run(&[&side], vec![answer], vec![]).map(|_| ()));
    });
    let ended = ended.recv_timeout(Duration::from_secs(45));
    let ready = client.join().unwrap();
    assert!(ready < Duration::from_secs(10), "the client waited {ready:?} for a server that was there");
    assert!(matches!(ended, Ok(Ok(()))), "the run did not end: {ended:?}");
    assert_eq!(served.load(Ordering::SeqCst), 3);
}

// A server owned by one of several activities of its component answers: the reply topic of
// each client, opened later, belongs to that activity too (D-173: every answer was refused).
#[test]
fn a_server_of_one_of_several_activities_answers_every_client() {
    let t = TestDomain::new();
    let mut side = t.component("server");
    let server = side.serve::<Add>("/add").unwrap();
    let mut answer = side.activity("answer", Schedule::every(Duration::from_millis(10)).handle_signals(false)).unwrap();
    let served = Arc::new(AtomicU32::new(0));
    let s = served.clone();
    answer
        .step(server, move |ctx, server| {
            let n = u32::try_from(server.serve(add)?).unwrap_or(0);
            if s.fetch_add(n, Ordering::SeqCst) + n >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    let mut beat = side.activity("beat", Schedule::every(Duration::from_millis(10)).handle_signals(false)).unwrap();
    beat.step((), |_, ()| Ok(())).unwrap();
    let asking = ask_in_turn(&t, 3, Duration::from_millis(20));
    crom::run(&[&side], vec![answer, beat], vec![]).unwrap();
    assert_eq!(asking.join().unwrap().len(), 3);
}

// The same with the component's own cycle as the step, a chain run alone and a slow clock:
// without at_most the step runs on each request as it comes, not once per cycle of its chain
// (D-181): three requests in turn, answered long before the clock (with the old rule the
// second waited for it, 30 s; not a latency, 16.18).
#[test]
fn the_main_step_of_a_chain_run_alone_runs_when_it_is_asked() {
    let (_, took) = serve_three_in_a_slow_chain(None);
    assert!(took < Duration::from_secs(10), "{took:?}");
}

// With at_most it waits for its gap, never for the clock: the chain wakes for it when the gap
// ends (D-173, D-181). On any load (16.18) its runs are its first, by the clock, and at most
// one per gap among the instants that passed; a run serves every request there, also those
// that come while it serves.
#[test]
fn with_at_most_a_step_on_requests_waits_for_its_gap_not_for_its_clock() {
    let (steps, took) = serve_three_in_a_slow_chain(Some(5.0));
    let most = 2 + took.as_millis() / 200;
    assert!(u128::from(steps) <= most && took < Duration::from_secs(10), "{steps} runs in {took:?}");
}

// A chain of 30 s run alone whose step serves /add on requests, at most `hz` if given, asked
// three times in turn: how many times its step ran, and how long the run took.
fn serve_three_in_a_slow_chain(hz: Option<f64>) -> (u32, Duration) {
    let t = TestDomain::new();
    let mut side = t.component("server");
    let server = side.serve::<Add>("/add").unwrap();
    let side = side;
    let (served, steps) = (Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)));
    let (s, r) = (served.clone(), steps.clone());
    let mut chain = crom::Chain::new("serve", Schedule::every(Duration::from_secs(30)).handle_signals(false));
    let step = chain
        .add(&side, server, move |ctx, server| {
            r.fetch_add(1, Ordering::SeqCst);
            let n = u32::try_from(server.serve(add)?).unwrap_or(0);
            if s.fetch_add(n, Ordering::SeqCst) + n >= 3 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    step.on_request();
    if let Some(hz) = hz {
        step.at_most(hz);
    }
    let asking = ask_in_turn(&t, 3, Duration::ZERO);
    let start = Instant::now();
    chain.run_alone().unwrap();
    let took = start.elapsed();
    asking.join().unwrap();
    assert_eq!(served.load(Ordering::SeqCst), 3);
    (steps.load(Ordering::SeqCst), took)
}

// D-171: what a client is told lost and what it takes add up to what it asked, exactly, also
// after it asked and waited once (`ask`, as the greedy client of the examples does first).
#[test]
fn lost_and_taken_answers_add_up_to_what_was_asked_after_an_ask() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve_with::<Add>("/add", Options { history: 4, ..Options::default() }).unwrap();
    let client = client_side.client::<Add>("/add").unwrap();
    assert_eq!(server.serve(add).unwrap(), 0);
    let started = Instant::now();
    let asker = std::thread::spawn(move || {
        let mut client = client;
        let answer = client.ask(&AddRequest { a: 1, b: 1 });
        (client, answer)
    });
    while !asker.is_finished() {
        server.serve(add).unwrap();
        assert!(started.elapsed() < LONG, "no answer");
        std::thread::sleep(Duration::from_millis(1));
    }
    let (mut client, answer) = asker.join().unwrap();
    assert_eq!(answer.unwrap(), AddResponse { sum: 2 });
    for n in 1..=40 {
        client.call(&AddRequest { a: n, b: 0 }).unwrap();
        if n % 5 == 0 {
            assert_eq!(server.serve(add).unwrap(), 5);
        }
    }
    let Error::Lost { count, .. } = client.take().unwrap_err() else { panic!("not told") };
    let mut kept = 0;
    while let Some((number, answer)) = client.take().unwrap() {
        assert_eq!(answer.sum, number as i64 - 1);
        kept += 1;
    }
    assert_eq!(count + kept, 40, "{count} lost and {kept} taken of 40");
    assert_eq!(client.lost(), count);
}

// The same while the server serves in a thread of its own, as fast as it can, and the client
// calls faster with a history of one: every call is answered or told lost, once (D-171).
#[test]
fn lost_and_answered_add_up_to_what_was_asked_with_a_server_that_runs_meanwhile() {
    for round in 0..20 {
        let t = TestDomain::new();
        let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
        let mut server = server_side.serve::<Add>("/add").unwrap();
        let mut client = client_side.client_with::<Add>("/add", Options { history: 1, ..Options::default() }).unwrap();
        assert_eq!(server.serve(add).unwrap(), 0);
        assert!(client.server_ready());
        let stop = Arc::new(AtomicBool::new(false));
        let serving = {
            let stop = stop.clone();
            std::thread::spawn(move || {
                while !stop.load(Ordering::SeqCst) {
                    server.serve(add).unwrap();
                    std::thread::yield_now();
                }
                server
            })
        };
        let many = 400u64;
        let (mut answered, mut last) = (0u64, 0u64);
        for n in 1..=many {
            client.call(&AddRequest { a: n as i64, b: 0 }).unwrap();
            take_all(&mut client, &mut answered, &mut last);
        }
        let deadline = Instant::now() + LONG;
        while answered + client.lost() < many && Instant::now() < deadline {
            client.wait(Duration::from_millis(20)).unwrap();
            take_all(&mut client, &mut answered, &mut last);
        }
        // What comes later, if anything: nothing should.
        std::thread::sleep(Duration::from_millis(100));
        take_all(&mut client, &mut answered, &mut last);
        stop.store(true, Ordering::SeqCst);
        let server = serving.join().unwrap();
        assert_eq!(answered + client.lost(), many, "round {round}: {answered} answered, {} told lost", client.lost());
        assert_eq!(last, many, "round {round}");
        drop(server);
    }
}

// Takes every answer there is, counting them and keeping the last number; losses are counted
// by the client.
fn take_all(client: &mut crom::Client<Add>, answered: &mut u64, last: &mut u64) {
    loop {
        match client.take() {
            Ok(Some((number, _))) => {
                *answered += 1;
                *last = (*last).max(number);
            }
            Ok(None) => return,
            Err(Error::Lost { .. }) => {}
            Err(e) => panic!("{e}"),
        }
    }
}
// D-171: a notice of lost requests that the client's reply topic overwrites still counts every
// request it told. A client of four requests asks eight ten times, its server takes them
// after each eight (some lost: a notice and the answers, as many as the reply topic keeps),
// and the client looks only at the end: what it is told adds up to 80, though the notices of
// the first rounds are gone. Before, each overwritten notice counted as one call.
#[test]
fn lost_and_answered_add_up_also_when_notices_of_lost_requests_are_overwritten() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve::<Add>("/add").unwrap();
    let mut client = client_side.client_with::<Add>("/add", Options { history: 4, ..Options::default() }).unwrap();
    assert_eq!(server.serve(add).unwrap(), 0);
    assert!(client.server_ready());
    for round in 0..10i64 {
        for n in 1..=8 {
            client.call(&AddRequest { a: round * 8 + n, b: 0 }).unwrap();
        }
        let served = server.serve(add).unwrap() as u64;
        assert!(served < 8 && server.lost() == (8 - served) * (round as u64 + 1), "round {round}: {served}");
    }
    let (mut answered, mut told) = (0u64, Vec::new());
    loop {
        match client.take() {
            Ok(Some((number, answer))) => {
                assert_eq!(answer.sum, number as i64);
                answered += 1;
            }
            Ok(None) => break,
            Err(Error::Lost { count, cause, .. }) => told.push((count, cause == crom::Loss::ByServer)),
            Err(e) => panic!("{e}"),
        }
    }
    // The notices of the first rounds are gone: fewer requests told by notices than lost.
    let requests: u64 = told.iter().filter(|t| t.1).map(|t| t.0).sum();
    assert!(requests < server.lost(), "{told:?}");
    assert_eq!(answered + client.lost(), 80, "{answered} answered, {told:?} told lost");
}

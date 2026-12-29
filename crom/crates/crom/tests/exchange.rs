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

//! What the activities of a component share without locks (D-87): the latest state
//! (`Shared`) and notices (`Mailbox`). Behaviour, limits, many threads at once, and who may
//! write them.

use crom::{Component, Domain, Error, Mailbox, Message, MessageError, Port, Schedule, Shared, MAX_READERS};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

// Two numbers that must always be seen together: a torn read shows them different.
#[derive(Debug, Clone, Default, PartialEq)]
struct Pair {
    a: u64,
    b: u64,
    // Text that grows: buffers have to grow with it, and nothing may tear.
    note: String,
}

impl Message for Pair {
    const TYPE: &'static str = "test_msgs/msg/Pair";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.extend_from_slice(&crom::cdr::HEADER_LE);
        out.extend_from_slice(&self.a.to_le_bytes());
        out.extend_from_slice(&self.b.to_le_bytes());
        out.extend_from_slice(self.note.as_bytes());
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let word = |at: usize| bytes.get(at..at + 8).map(|b| u64::from_le_bytes(b.try_into().unwrap()));
        match (word(4), word(12)) {
            (Some(a), Some(b)) => Ok(Pair {
                a,
                b,
                note: String::from_utf8(bytes[20..].to_vec()).map_err(|e| MessageError(e.to_string()))?,
            }),
            _ => Err(MessageError("short".into())),
        }
    }
}

fn pair(n: u64) -> Pair {
    Pair { a: n, b: n, note: "x".repeat((n % 97) as usize) }
}

#[test]
fn a_shared_state_gives_its_latest_value() {
    let shared = Shared::with_capacity("/target", Pair::default(), 20 + 100).unwrap();
    assert_eq!(shared.name(), "/target");
    let mut writer = shared.writer().unwrap();
    assert!(matches!(shared.writer(), Err(Error::Argument(_))), "one writer");
    let mut reader = shared.reader().unwrap();
    assert_eq!(reader.get().unwrap(), None, "nothing before the first");
    assert_eq!(reader.seq(), 0);
    // The writer's copy keeps what it last published.
    writer.write().a = 7;
    assert_eq!(reader.get().unwrap(), None, "not seen before it is published");
    assert_eq!(writer.publish().unwrap(), 1);
    writer.write().b = 9;
    assert_eq!(writer.publish().unwrap(), 2);
    assert_eq!(reader.get().unwrap().map(|p| (p.a, p.b)), Some((7, 9)));
    assert_eq!(reader.seq(), 2);
    // A reader that comes late sees the latest at once.
    let mut late = shared.reader().unwrap();
    assert_eq!(late.get().unwrap().map(|p| p.b), Some(9));
    // Up to MAX_READERS readers, then a clear error.
    let mut more: Vec<_> = (2..MAX_READERS).map(|_| shared.reader().unwrap()).collect();
    match shared.reader() {
        Err(Error::Argument(why)) => assert!(why.contains("readers already"), "{why}"),
        other => panic!("{other:?}"),
    }
    // All of them work, and the writer always finds a free buffer.
    for n in 0..50 {
        *writer.write() = pair(n);
        writer.publish().unwrap();
        for r in more.iter_mut() {
            assert_eq!(r.get().unwrap().map(|p| p.a), Some(n));
        }
    }
}

#[test]
fn memory_is_taken_when_made_and_what_does_not_fit_is_refused() {
    // As large as the room given.
    let shared = Shared::with_capacity("/small", pair(3), 23).unwrap();
    let (mut writer, mut reader) = (shared.writer().unwrap(), shared.reader().unwrap());
    *writer.write() = pair(3);
    assert_eq!(writer.publish().unwrap(), 1);
    *writer.write() = pair(4);
    match writer.publish() {
        Err(Error::TooLarge { topic, len, capacity }) => {
            assert_eq!((topic.as_str(), len, capacity), ("/small", 24, 23))
        }
        other => panic!("{other:?}"),
    }
    // Nothing changed: the last that fit is still the latest, and the next number follows it.
    assert_eq!(reader.get().unwrap().map(|p| p.a), Some(3));
    *writer.write() = pair(2);
    assert_eq!(writer.publish().unwrap(), 2);
    // A prototype larger than the room declared is refused when made.
    assert!(matches!(Shared::with_capacity("/x", pair(50), 10), Err(Error::TooLarge { .. })));
    let mailbox = Mailbox::with_size("/small", 2, pair(1), 21).unwrap();
    let mut sender = mailbox.sender();
    assert!(matches!(sender.send(&pair(2)), Err(Error::TooLarge { .. })));
    assert!(sender.send(&pair(0)).unwrap());
    let mut receiver = mailbox.receiver().unwrap();
    assert_eq!(receiver.drain(|p| assert_eq!(p.a, 0)).unwrap(), 1);
}

// A type of ROS 2 with a largest message, and one without (std_msgs is installed).
#[derive(Debug, Clone, Default, PartialEq)]
struct Color([f32; 4]);

impl Message for Color {
    const TYPE: &'static str = "std_msgs/msg/ColorRGBA";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.extend_from_slice(&crom::cdr::HEADER_LE);
        self.0.iter().for_each(|c| out.extend_from_slice(&c.to_le_bytes()));
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let at = |i: usize| bytes.get(4 + 4 * i..8 + 4 * i).map(|b| f32::from_le_bytes(b.try_into().unwrap()));
        match (at(0), at(1), at(2), at(3)) {
            (Some(r), Some(g), Some(b), Some(a)) => Ok(Color([r, g, b, a])),
            _ => Err(MessageError("short".into())),
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
struct Text(String);

impl Message for Text {
    const TYPE: &'static str = "std_msgs/msg/String";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.extend_from_slice(&crom::cdr::HEADER_LE);
        out.extend_from_slice(&(self.0.len() as u32 + 1).to_le_bytes());
        out.extend_from_slice(self.0.as_bytes());
        out.push(0);
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let text = bytes.get(8..bytes.len().saturating_sub(1)).ok_or(MessageError("short".into()))?;
        Ok(Text(String::from_utf8(text.to_vec()).map_err(|e| MessageError(e.to_string()))?))
    }
}

#[test]
fn the_room_is_the_largest_message_of_the_type_or_the_one_given() {
    // A type with a largest message: no size to give, every value fits.
    assert_eq!(crom::types::max_size("std_msgs/msg/ColorRGBA").unwrap(), Some(20));
    let shared = Shared::new("/color", Color::default()).unwrap();
    let mut writer = shared.writer().unwrap();
    *writer.write() = Color([1.0, 0.5, 0.25, 1.0]);
    assert_eq!(writer.publish().unwrap(), 1);
    assert_eq!(shared.reader().unwrap().get().unwrap(), Some(&Color([1.0, 0.5, 0.25, 1.0])));
    let mailbox = Mailbox::new("/colors", 2, Color::default()).unwrap();
    assert!(mailbox.sender().send(&Color([0.0, 0.0, 0.0, 1.0])).unwrap());
    // One without: the error says what to give, and why; given, it is that.
    assert_eq!(crom::types::max_size("std_msgs/msg/String").unwrap(), None);
    for refused in [Shared::new("/text", Text::default()).err(), Mailbox::new("/texts", 2, Text::default()).err()] {
        match refused {
            Some(Error::Argument(why)) => {
                assert!(why.contains("give the size") && why.contains("without a bound"), "{why}")
            }
            other => panic!("{other:?}"),
        }
    }
    let shared = Shared::with_capacity("/text", Text("hello".into()), 64).unwrap();
    let mut writer = shared.writer().unwrap();
    writer.write().0 = "a longer text than the prototype".into();
    assert_eq!(writer.publish().unwrap(), 1);
    // One that is not installed: its size is not known either.
    match Shared::new("/pair", Pair::default()) {
        Err(Error::Argument(why)) => assert!(why.contains("test_msgs/msg/Pair") && why.contains("not known"), "{why}"),
        other => panic!("{other:?}"),
    }
    assert!(crom::types::max_size("std_msgs/msg/NoSuchType").is_err());
    // The prototype must fit in the size given.
    assert!(matches!(Mailbox::with_size("/m", 2, Text("too long".into()), 6), Err(Error::TooLarge { .. })));
}

#[test]
fn a_mailbox_hands_its_messages_in_order_and_says_when_it_is_full() {
    assert!(matches!(Mailbox::with_size("/none", 0, Pair::default(), 20), Err(Error::Argument(_))));
    let mailbox = Mailbox::with_size("/events", 3, Pair::default(), 20 + 100).unwrap();
    assert_eq!(mailbox.name(), "/events");
    let mut sender = mailbox.sender();
    let mut receiver = mailbox.receiver().unwrap();
    assert!(matches!(mailbox.receiver(), Err(Error::Argument(_))), "one receiver");
    assert_eq!(receiver.drain(|_| panic!("nothing was sent")).unwrap(), 0);
    for n in 0..3 {
        assert!(sender.send(&pair(n)).unwrap());
    }
    assert!(!sender.send(&pair(3)).unwrap(), "full is said");
    let mut got = Vec::new();
    assert_eq!(receiver.drain(|p| got.push(p.a)).unwrap(), 3);
    assert_eq!(got, [0, 1, 2]);
    // Round and round: room again, and the order kept.
    let mut other = sender.clone();
    for round in 0..10u64 {
        assert!(sender.send(&pair(round * 2)).unwrap());
        assert!(other.send(&pair(round * 2 + 1)).unwrap());
        let mut got = Vec::new();
        receiver.drain(|p| got.push(p.a)).unwrap();
        assert_eq!(got, [round * 2, round * 2 + 1]);
    }
    // In bytes, for other languages: the same.
    let bytes = crom::MailboxBytes::new("/raw", 2, 4).unwrap();
    let (raw_sender, mut raw_receiver) = (bytes.sender(), bytes.receiver().unwrap());
    assert!(raw_sender.send(b"one").unwrap() && raw_sender.send(b"two").unwrap() && !raw_sender.send(b"six").unwrap());
    // Larger than its size: refused, said, and nothing taken.
    assert!(matches!(raw_sender.send(b"seven"), Err(Error::TooLarge { len: 5, capacity: 4, .. })));
    assert_eq!(raw_receiver.take().unwrap(), Some(&b"one"[..]));
    assert_eq!(raw_receiver.take().unwrap(), Some(&b"two"[..]));
    assert_eq!(raw_receiver.take().unwrap(), None);
}

// Memory no exchange may take is an argument refused saying why, never a panic nor memory
// taken at once (found by fuzzing the C interface, D-164): in bytes and typed.
#[test]
fn an_exchange_larger_than_its_bound_is_refused_before_taking_memory() {
    fn refused<T: std::fmt::Debug>(made: Result<T, Error>, name: &str) {
        match made {
            Err(Error::Argument(why)) => {
                assert!(why.contains(name) && why.contains(&crom::MAX_EXCHANGE_BYTES.to_string()), "{why}")
            }
            other => panic!("{name}: not refused: {other:?}"),
        }
    }
    let most = crom::MAX_EXCHANGE_BYTES;
    refused(crom::SharedBytes::new("/huge", usize::MAX), "'/huge'");
    // Counted with all the buffers its readers may add (16 + 2), not only the first two.
    refused(crom::SharedBytes::new("/readers", most / (MAX_READERS + 2) + 8), "'/readers'");
    refused(Shared::with_capacity("/typed", Pair::default(), most), "'/typed'");
    refused(crom::MailboxBytes::new("/huge", usize::MAX / 2, 3), "'/huge'");
    refused(crom::MailboxBytes::new("/product", 1 << 20, 1 << 20), "'/product'");
    // Messages of no bytes still take their cells.
    refused(crom::MailboxBytes::kept("/cells", most), "'/cells'");
    refused(Mailbox::with_size("/typed", usize::MAX, Pair::default(), 64), "'/typed'");
    // Made cell by cell: their number is bounded too, so making one takes a bounded time.
    let many = crom::MailboxBytes::kept("/many", crom::MAX_MESSAGES + 1);
    assert!(matches!(&many, Err(crom::Error::Argument(e)) if e.contains("at most 65535 messages")), "{many:?}");
    assert_eq!(crom::MailboxBytes::kept("/most", crom::MAX_MESSAGES).unwrap().capacity(), crom::MAX_MESSAGES);
    // Within it, made as before.
    let shared = crom::SharedBytes::new("/fits", 1 << 16).unwrap();
    assert_eq!(shared.capacity(), 1 << 16);
    assert_eq!(crom::MailboxBytes::new("/fits", 64, 1 << 12).unwrap().capacity(), 64);
}

#[test]
fn readers_never_see_a_value_half_written_nor_go_back() {
    let shared = Shared::with_capacity("/pair", Pair::default(), 20 + 100).unwrap();
    let mut writer = shared.writer().unwrap();
    let done = AtomicBool::new(false);
    std::thread::scope(|s| {
        // Told to stop on any way out, a failed assertion included: never a scope that waits for ever.
        let _stop_on_exit = crom_shm::guard::defer(|| done.store(true, Ordering::Relaxed));
        let readers: Vec<_> = (0..4)
            .map(|_| {
                let mut reader = shared.reader().unwrap();
                let done = &done;
                s.spawn(move || {
                    let (mut last, mut reads) = (0u64, 0u64);
                    while !done.load(Ordering::Relaxed) {
                        if let Some(p) = reader.get().unwrap() {
                            assert_eq!(p.a, p.b, "torn");
                            assert_eq!(p.note.len(), (p.a % 97) as usize, "torn");
                            assert!(p.a >= last, "went back from {last} to {}", p.a);
                            last = p.a;
                            reads += 1;
                        }
                    }
                    reads
                })
            })
            .collect();
        // Readers that come while it runs, too.
        let mut late = shared.reader().unwrap();
        for n in 1..=300_000 {
            *writer.write() = pair(n);
            writer.publish().unwrap();
            if n == 1000 {
                assert!(late.get().unwrap().is_some());
            }
        }
        done.store(true, Ordering::Relaxed);
        for r in readers {
            assert!(r.join().unwrap() > 0);
        }
    });
}

#[test]
fn many_senders_lose_nothing_and_keep_their_order() {
    const SENDERS: u64 = 4;
    const EACH: u64 = 100_000;
    let mailbox = Mailbox::with_size("/many", 64, Pair::default(), 20 + 100).unwrap();
    let mut receiver = mailbox.receiver().unwrap();
    let refused = AtomicU64::new(0);
    std::thread::scope(|s| {
        for id in 0..SENDERS {
            let (mut sender, refused) = (mailbox.sender(), &refused);
            s.spawn(move || {
                for n in 0..EACH {
                    // Full is said: whoever sends decides. Here, it tries again.
                    while !sender.send(&Pair { a: id, b: n, note: String::new() }).unwrap() {
                        refused.fetch_add(1, Ordering::Relaxed);
                        std::hint::spin_loop();
                    }
                }
            });
        }
        let mut next = [0u64; SENDERS as usize];
        let mut total = 0;
        let deadline = Instant::now() + Duration::from_secs(60);
        while total < SENDERS * EACH {
            receiver
                .drain(|p| {
                    assert_eq!(p.b, next[p.a as usize], "sender {} out of order", p.a);
                    next[p.a as usize] += 1;
                    total += 1;
                })
                .unwrap();
            assert!(Instant::now() < deadline, "{total} received");
        }
        assert!(next.iter().all(|n| *n == EACH));
    });
    // Everything was taken: nothing more comes.
    assert_eq!(receiver.drain(|_| panic!("a message twice")).unwrap(), 0);
}

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-exchange-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        let domain = Domain::with_dir(7, &self.dir).unwrap();
        Component::builder(name).domain(domain).interfaces(MemorySource::new()).build().unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn every(ms: u64) -> Schedule {
    Schedule::every(Duration::from_millis(ms)).handle_signals(false)
}

#[test]
fn activities_cooperate_through_a_shared_state_and_a_mailbox() {
    let t = TestDomain::new();
    let c = t.component("base");
    let target = Shared::with_capacity("target", Pair::default(), 20 + 100).unwrap();
    let events = Mailbox::with_size("events", 8, Pair::default(), 20 + 8).unwrap();
    let (stops, steady, changed_inside) =
        (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));

    let mut plan = c.activity("plan", every(3)).unwrap();
    // It counts its own steps: on a busy machine a cycle a slow step ran over is skipped.
    let planned = AtomicU64::new(0);
    plan.step((target.writer().unwrap(), events.sender()), move |ctx, (target, events)| {
        *target.write() = pair(ctx.number());
        target.publish()?;
        if ctx.number() % 10 == 0 {
            events.send(&Pair { a: ctx.number(), b: 0, note: "stop".into() })?;
        }
        if planned.fetch_add(1, Ordering::SeqCst) + 1 == 100 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();

    let mut control = c.activity("control", every(1)).unwrap();
    {
        let (stops, steady, changed_inside) = (stops.clone(), steady.clone(), changed_inside.clone());
        control
            .step((target.reader().unwrap(), events.receiver().unwrap()), move |_, (target, events)| {
                events.drain(|e| {
                    assert_eq!(e.note, "stop");
                    stops.fetch_add(1, Ordering::SeqCst);
                })?;
                // The value holds still for the whole step, whatever plan publishes.
                let first = target.get()?.cloned();
                std::thread::sleep(Duration::from_micros(500));
                if target.get()?.cloned() != first {
                    changed_inside.fetch_add(1, Ordering::SeqCst);
                }
                if let Some(p) = first {
                    assert_eq!(p.a, p.b);
                    steady.fetch_add(1, Ordering::SeqCst);
                }
                Ok(())
            })
            .unwrap();
    }
    let reports = crom::run(&[&c], vec![plan, control], vec![]).map(|r| r.activities).unwrap();
    assert_eq!(reports[0].steps, 100, "{:?}", reports[0]);
    assert_eq!(changed_inside.load(Ordering::SeqCst), 0, "a shared value changed inside a step");
    assert!(steady.load(Ordering::SeqCst) > 0);
    // Ten notices sent; the last may arrive after control ended.
    assert!((9..=10).contains(&stops.load(Ordering::SeqCst)), "{}", stops.load(Ordering::SeqCst));
}

// A writer or a receiver shared with code outside its step, to try using it from where it
// does not belong: what handles in other languages allow and Rust ownership does not.
struct Lent<P>(Arc<Mutex<P>>);

impl<P: Port> Port for Lent<P> {
    fn begin_cycle(&mut self, now: crom::Time) -> Result<crom::PortState, Error> {
        self.0.lock().unwrap().begin_cycle(now)
    }

    fn end_cycle(&mut self) {
        self.0.lock().unwrap().end_cycle();
    }

    fn port_topic(&self) -> &str {
        "lent"
    }

    fn adopt(&mut self, owner: &Arc<crom::Owner>) -> Result<(), Error> {
        self.0.lock().unwrap().adopt(owner)
    }
}

#[test]
fn a_writer_and_a_receiver_are_used_only_by_their_activity_while_it_runs() {
    let t = TestDomain::new();
    let c = t.component("base");
    let shared = Shared::with_capacity("target", Pair::default(), 20 + 100).unwrap();
    let mailbox = Mailbox::with_size("events", 4, Pair::default(), 20 + 100).unwrap();
    let writer = Arc::new(Mutex::new(shared.writer().unwrap()));
    let receiver = Arc::new(Mutex::new(mailbox.receiver().unwrap()));
    let mut owner = c.activity("owner", every(2)).unwrap();
    owner.step((Lent(writer.clone()), Lent(receiver.clone())), |_, _| Ok(())).unwrap();
    let results = Arc::new(Mutex::new(Vec::new()));
    let mut other = c.activity("other", every(2)).unwrap();
    {
        let (writer, receiver, results) = (writer.clone(), receiver.clone(), results.clone());
        other
            .step((), move |ctx, _| {
                let published = writer.lock().unwrap().publish().map(|_| ());
                let drained = receiver.lock().unwrap().drain(|_| {}).map(|_| ());
                results.lock().unwrap().push((published, drained));
                if ctx.number() >= 5 {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
    }
    crom::run(&[&c], vec![owner, other], vec![]).map(|r| r.activities).unwrap();
    let results = results.lock().unwrap();
    assert_eq!(results.len(), 5);
    for (published, drained) in results.iter() {
        assert!(matches!(published, Err(Error::Activity { .. })), "{published:?}");
        assert!(matches!(drained, Err(Error::Activity { .. })), "{drained:?}");
    }
    // A sender goes anywhere; and after the run, the writer is anybody's again.
    assert!(mailbox.sender().send(&Pair::default()).unwrap());
    writer.lock().unwrap().publish().unwrap();
}

// One byte: 255 does not encode, an odd one does not decode.
#[derive(Debug, Clone, Default, PartialEq)]
struct Odd(u8);

impl Message for Odd {
    const TYPE: &'static str = "test_msgs/msg/Odd";

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        if self.0 == 255 {
            return Err(MessageError("255 does not encode".into()));
        }
        out.extend_from_slice(&crom::cdr::HEADER_LE);
        out.push(self.0);
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        match bytes.get(4) {
            Some(n) if n % 2 == 0 => Ok(Odd(*n)),
            Some(n) => Err(MessageError(format!("{n} is odd"))),
            None => Err(MessageError("short".into())),
        }
    }
}

fn message_error<T: std::fmt::Debug>(what: Result<T, Error>, name: &str, why: &str) {
    match what {
        Err(Error::Message { topic, reason }) => assert!(topic == name && reason.contains(why), "{topic}: {reason}"),
        other => panic!("{other:?}"),
    }
}

#[test]
fn what_does_not_encode_or_decode_is_an_error_that_names_it() {
    // Made from a prototype that does not encode: refused at once.
    message_error(Shared::with_capacity("/s", Odd(255), 64), "/s", "255 does not encode");
    message_error(Mailbox::with_size("/m", 2, Odd(255), 64), "/m", "255 does not encode");
    // A value that does not encode is not published, and the last one stays.
    let shared = Shared::with_capacity("/s", Odd(2), 5).unwrap();
    let (mut writer, mut reader) = (shared.writer().unwrap(), shared.reader().unwrap());
    assert_eq!(writer.publish().unwrap(), 1);
    writer.write().0 = 255;
    message_error(writer.publish(), "/s", "255 does not encode");
    assert_eq!(reader.get().unwrap(), Some(&Odd(2)));
    // One that does not decode: the reader says so, and reads on once a good one comes.
    writer.write().0 = 3;
    assert_eq!(writer.publish().unwrap(), 2);
    message_error(reader.get(), "/s", "3 is odd");
    writer.write().0 = 4;
    writer.publish().unwrap();
    assert_eq!(reader.get().unwrap(), Some(&Odd(4)));
    assert_eq!(reader.seq(), 3);
    // The same for a mailbox: not sent, or said when taken, and the next ones follow.
    let mailbox = Mailbox::with_size("/m", 4, Odd(0), 5).unwrap();
    let (mut sender, mut receiver) = (mailbox.sender(), mailbox.receiver().unwrap());
    message_error(sender.send(&Odd(255)), "/m", "255 does not encode");
    assert!(sender.send(&Odd(1)).unwrap() && sender.send(&Odd(6)).unwrap());
    message_error(receiver.drain(|_| panic!("an odd one handed")), "/m", "1 is odd");
    let mut got = Vec::new();
    assert_eq!(receiver.drain(|o| got.push(o.0)).unwrap(), 1);
    assert_eq!(got, [6]);
}

#[test]
fn every_port_says_what_it_is_and_of_what() {
    let shared = Shared::with_capacity("/target", Pair::default(), 20).unwrap();
    let mailbox = Mailbox::with_size("/events", 2, Pair::default(), 20).unwrap();
    let shared_bytes = crom::SharedBytes::new("/speed", 16).unwrap();
    let mailbox_bytes = crom::MailboxBytes::new("/notes", 3, 8).unwrap();
    assert_eq!((shared_bytes.name(), shared_bytes.capacity()), ("/speed", 16));
    assert_eq!((mailbox_bytes.name(), mailbox_bytes.capacity(), mailbox_bytes.size()), ("/notes", 3, 8));
    let ports: Vec<(Box<dyn Port>, &str, &str)> = vec![
        (Box::new(shared.writer().unwrap()), "shared writer", "/target"),
        (Box::new(shared.reader().unwrap()), "shared reader", "/target"),
        (Box::new(mailbox.sender()), "mailbox sender", "/events"),
        (Box::new(mailbox.receiver().unwrap()), "mailbox receiver", "/events"),
        (Box::new(shared_bytes.writer().unwrap()), "shared writer", "/speed"),
        (Box::new(shared_bytes.reader().unwrap()), "shared reader", "/speed"),
        (Box::new(mailbox_bytes.sender()), "mailbox sender", "/notes"),
        (Box::new(mailbox_bytes.receiver().unwrap()), "mailbox receiver", "/notes"),
    ];
    for (mut port, kind, topic) in ports {
        assert_eq!((port.port_kind(), port.port_topic()), (kind, topic));
        // Always ready, outside an activity too.
        assert!(matches!(port.begin_cycle(crom::Time::default()).unwrap(), crom::PortState::Ready));
        port.end_cycle();
    }
    // What a debugger shows names them.
    for shown in [
        format!("{shared_bytes:?}"),
        format!("{mailbox_bytes:?}"),
        format!("{:?}", mailbox_bytes.sender()),
        format!("{:?}", crom::SharedBytes::new("/speed", 16).unwrap().writer().unwrap()),
        format!("{:?}", shared_bytes.reader().unwrap()),
    ] {
        assert!(shown.contains("/speed") || shown.contains("/notes"), "{shown}");
    }
    assert!(format!("{:?}", crom::MailboxBytes::new("/notes", 1, 1).unwrap().receiver().unwrap()).contains("head: 0"));
}

#[test]
fn a_writer_or_a_receiver_belongs_to_one_activity() {
    let t = TestDomain::new();
    let c = t.component("base");
    let shared = crom::SharedBytes::new("/target", 8).unwrap();
    let mailbox = crom::MailboxBytes::new("/events", 2, 8).unwrap();
    let writer = Arc::new(Mutex::new(shared.writer().unwrap()));
    let receiver = Arc::new(Mutex::new(mailbox.receiver().unwrap()));
    let mut first = c.activity("first", every(2)).unwrap();
    first.step((Lent(writer.clone()), Lent(receiver.clone())), |_, _| Ok(())).unwrap();
    let mut second = c.activity("second", every(2)).unwrap();
    let refused = |given: Result<&mut crom::Activity, Error>, what: &str| match given {
        Err(Error::Activity { port, what: why }) => assert!(why.contains(what), "{port}: {why}"),
        other => panic!("{:?}", other.map(|_| ())),
    };
    refused(
        second.step(Lent(writer.clone()), |_, _| Ok(())),
        "its writer belongs to activity 'first', not to 'second'",
    );
    refused(
        second.step(Lent(receiver.clone()), |_, _| Ok(())),
        "its receiver belongs to activity 'first', not to 'second'",
    );
    // Readers and senders go with any of them.
    second
        .step((shared.reader().unwrap(), mailbox.sender()), |ctx, _| {
            ctx.stop();
            Ok(())
        })
        .unwrap();
    // Giving it again to the one that has it is no change.
    let mut again = Lent(writer.clone());
    again.adopt(first.owner()).unwrap();
}

#[test]
fn in_bytes_they_take_part_in_the_cycles_as_the_typed_ones() {
    let t = TestDomain::new();
    let c = t.component("base");
    let shared = crom::SharedBytes::new("/target", 8).unwrap();
    let mailbox = crom::MailboxBytes::new("/events", 64, 8).unwrap();
    let mut plan = c.activity("plan", every(1)).unwrap();
    plan.step((shared.writer().unwrap(), mailbox.sender()), |ctx, (target, events)| {
        target.publish(&ctx.number().to_le_bytes())?;
        events.send(&ctx.number().to_le_bytes())?;
        if ctx.number() >= 60 {
            ctx.stop();
        }
        Ok(())
    })
    .unwrap();
    let (held, taken, changed_inside) =
        (Arc::new(AtomicU64::new(0)), Arc::new(Mutex::new(Vec::new())), Arc::new(AtomicBool::new(false)));
    let mut control = c.activity("control", every(5)).unwrap();
    {
        let (held, taken, changed_inside) = (held.clone(), taken.clone(), changed_inside.clone());
        control
            .step((shared.reader().unwrap(), mailbox.receiver().unwrap()), move |ctx, (target, events)| {
                // The value holds still for the whole step, whatever plan publishes.
                let first = target.get().map(<[u8]>::to_vec);
                std::thread::sleep(Duration::from_millis(3));
                if target.get().map(<[u8]>::to_vec) != first {
                    changed_inside.store(true, Ordering::SeqCst);
                }
                if first.is_some() {
                    held.fetch_add(1, Ordering::SeqCst);
                }
                while let Some(bytes) = events.take()? {
                    taken.lock().unwrap().push(u64::from_le_bytes(bytes.try_into().unwrap()));
                }
                if ctx.number() >= 20 {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
    }
    crom::run(&[&c], vec![plan, control], vec![]).map(|r| r.activities).unwrap();
    assert!(!changed_inside.load(Ordering::SeqCst), "a shared value changed inside a step");
    assert!(held.load(Ordering::SeqCst) > 0);
    let taken = taken.lock().unwrap();
    assert!(!taken.is_empty());
    assert!(taken.windows(2).all(|w| w[1] == w[0] + 1), "in order, each once: {taken:?}");
}

#[test]
fn those_whose_values_the_program_keeps_take_part_in_the_cycles_too() {
    // D-145: the reader keeps the buffer of the start of its cycle for the whole step, and
    // the writer of another activity never fills it meanwhile.
    let t = TestDomain::new();
    let c = t.component("base");
    let shared = crom::SharedBytes::kept("/target");
    let mailbox = crom::MailboxBytes::kept("/events", 64).unwrap();
    // What the program keeps: a number per buffer and per cell.
    let values: Arc<Vec<AtomicU64>> = Arc::new((0..MAX_READERS + 2).map(|_| AtomicU64::new(0)).collect());
    let cells: Arc<Vec<AtomicU64>> = Arc::new((0..64).map(|_| AtomicU64::new(0)).collect());
    let mut plan = c.activity("plan", every(1)).unwrap();
    {
        let (values, cells) = (values.clone(), cells.clone());
        // The number of each commit: the cycle number skips when a cycle is late (slow
        // machines, coverage builds), the sequence of the shared value does not.
        let mut committed = 0;
        plan.step((shared.writer().unwrap(), mailbox.sender()), move |ctx, (target, events)| {
            let idx = target.begin()?;
            committed += 1;
            values[idx as usize].store(committed, Ordering::SeqCst);
            target.commit()?;
            if let Some((pos, cell)) = events.claim()? {
                cells[cell].store(ctx.number(), Ordering::SeqCst);
                events.commit(pos);
            }
            if ctx.number() >= 60 {
                ctx.stop();
            }
            Ok(())
        })
        .unwrap();
    }
    let (held, taken, changed_inside) =
        (Arc::new(AtomicU64::new(0)), Arc::new(Mutex::new(Vec::new())), Arc::new(AtomicBool::new(false)));
    let mut control = c.activity("control", every(5)).unwrap();
    {
        let (held, taken, changed_inside) = (held.clone(), taken.clone(), changed_inside.clone());
        control
            .step((shared.reader().unwrap(), mailbox.receiver().unwrap()), move |ctx, (target, events)| {
                let first = target.pin()?;
                let value = first.map(|(idx, _)| values[idx as usize].load(Ordering::SeqCst));
                std::thread::sleep(Duration::from_millis(3));
                // The same buffer, with the same value in it, whatever plan published.
                let again = target.pin()?;
                if again != first || again.map(|(idx, _)| values[idx as usize].load(Ordering::SeqCst)) != value {
                    changed_inside.store(true, Ordering::SeqCst);
                }
                if let (Some((_, seq)), Some(value)) = (first, value) {
                    // What the writer put there for that number.
                    if value != seq {
                        changed_inside.store(true, Ordering::SeqCst);
                    }
                    held.fetch_add(1, Ordering::SeqCst);
                }
                while let Some(cell) = events.peek()? {
                    taken.lock().unwrap().push(cells[cell].load(Ordering::SeqCst));
                    events.release()?;
                }
                if ctx.number() >= 20 {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
    }
    crom::run(&[&c], vec![plan, control], vec![]).map(|r| r.activities).unwrap();
    assert!(!changed_inside.load(Ordering::SeqCst), "a value a reader held changed inside its step");
    assert!(held.load(Ordering::SeqCst) > 0);
    let taken = taken.lock().unwrap();
    assert!(!taken.is_empty());
    assert!(taken.windows(2).all(|w| w[1] == w[0] + 1), "in order, each once: {taken:?}");
}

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

//! Gateway tests against an "external" Zenoh peer in this process.
//! No router, no ROS, no multicast: the gateway listens on a private loopback port.

include!("support/gateway_fixture.rs");

fn find<'a>(entities: &'a [Entity], kind: EntityKind, name: &str) -> Option<&'a Entity> {
    entities.iter().find(|e| {
        e.kind == kind
            && match &e.endpoint {
                Some(ep) => ep.name == name,
                None => e.node_fqn() == name,
            }
    })
}

#[test]
fn the_daemon_is_told_and_does_not_wait_for_its_next_look() {
    // It looks only every 30 s: what it sees sooner, it was told (D-96).
    let f = Fixture::build(ClockPolicy::Auto, share_dir(), cromd::policy::Policy::default(), Duration::from_secs(30));
    // Past its first look.
    std::thread::sleep(Duration::from_millis(300));
    let started = Instant::now();
    let mut c = f.component("/", "told");
    let _out = c.connect_out::<Text>("/news").unwrap();
    eventually("the component on the graph", || {
        find(&f.gateway_entities(), EntityKind::Publisher, "/news").is_some().then_some(())
    });
    assert!(started.elapsed() < Duration::from_secs(5), "told, not seen at a look: {:?}", started.elapsed());
    // And it goes as soon as the component does.
    let started = Instant::now();
    drop(_out);
    drop(c);
    eventually("the component off the graph", || {
        find(&f.gateway_entities(), EntityKind::Publisher, "/news").is_none().then_some(())
    });
    assert!(started.elapsed() < Duration::from_secs(5), "{:?}", started.elapsed());
    // A forwarder waiting for data with no end stops at once with the gateway.
    let mut c = f.component("/", "talker");
    let _talker = c.connect_out::<Text>("/quiet").unwrap();
    let (_token, _sub, _rx) = f.external_subscriber("/quiet", TEXT);
    f.wait_stats("the forwarder to start", |s| s.outbound == 1);
    let mut f = f;
    let started = Instant::now();
    drop(f.gateway.take());
    assert!(started.elapsed() < Duration::from_secs(2), "stopped at once: {:?}", started.elapsed());
}

#[test]
fn components_appear_on_the_graph_and_leave_it() {
    let f = Fixture::new();
    let mut c = f.component("/robot1", "driver");
    let options = Options { depth: 3, reliable: false, transient_local: true, ..Options::default() };
    let out = c.connect_out_with::<Text>("status", options).unwrap();
    let input = c.connect_in::<Text>("/count").unwrap();

    let entities =
        eventually("node, publisher and subscription", || Some(f.gateway_entities()).filter(|e| e.len() == 3));
    let node = find(&entities, EntityKind::Node, "/robot1/driver").expect("node token");
    assert_eq!((node.domain_id, node.namespace.as_str(), node.node_name.as_str()), (DOMAIN, "/robot1", "driver"));
    assert_eq!(node.node_id, node.entity_id);

    let publisher = find(&entities, EntityKind::Publisher, "/robot1/status").expect("publisher token");
    let ep = publisher.endpoint.as_ref().unwrap();
    assert_eq!((ep.ros_type.as_str(), ep.type_hash), (TEXT, hash_of(TEXT)));
    assert_eq!(
        (ep.qos.reliability, ep.qos.durability, ep.qos.depth),
        (Reliability::BestEffort, Durability::TransientLocal, 3)
    );
    assert_eq!((publisher.node_id, publisher.node_name.as_str()), (node.node_id, "driver"));

    let subscription = find(&entities, EntityKind::Subscription, "/count").expect("subscription token");
    assert_eq!(subscription.endpoint.as_ref().unwrap().qos, Qos::default());
    let mut ids: Vec<u32> = entities.iter().map(|e| e.entity_id).collect();
    ids.sort_unstable();
    ids.dedup();
    assert_eq!(ids.len(), 3, "entity ids are unique");
    let s = f.stats();
    assert_eq!((s.nodes, s.endpoints, s.errors, s.bad_records), (1, 2, 0, 0));

    // The node stays while one of its endpoints does.
    drop(out);
    let entities = eventually("the publisher to leave", || Some(f.gateway_entities()).filter(|e| e.len() == 2));
    assert!(find(&entities, EntityKind::Node, "/robot1/driver").is_some());
    assert!(find(&entities, EntityKind::Publisher, "/robot1/status").is_none());
    drop(input);
    eventually("everything to leave", || f.gateway_entities().is_empty().then_some(()));
    // The counters are taken at the end of a scan, after what it withdrew is seen outside.
    f.wait_stats("nothing to be counted", |s| (s.nodes, s.endpoints) == (0, 0));
}

#[test]
fn two_components_are_two_nodes() {
    let f = Fixture::new();
    let mut a = f.component("/", "talker");
    let mut b = f.component("/", "listener");
    let _out = a.connect_out::<Text>("/chatter").unwrap();
    let _in = b.connect_in::<Text>("/chatter").unwrap();
    let entities = eventually("two nodes and two endpoints", || Some(f.gateway_entities()).filter(|e| e.len() == 4));
    assert!(find(&entities, EntityKind::Node, "/talker").is_some());
    assert!(find(&entities, EntityKind::Node, "/listener").is_some());
    // Nobody outside reads: nothing goes out. The reader also listens to external
    // publishers of its topic, which may join the local writer at any time.
    let s = f.wait_stats("the inbound bridge", |s| s.inbound == 1);
    assert_eq!((s.nodes, s.endpoints, s.outbound), (2, 2, 0));
    f.settle();
    let s = f.stats();
    assert_eq!((s.forwarded_out, s.forwarded_in, s.errors), (0, 0, 0));
    assert_eq!(crom_shm::writers(&f.dir, "/chatter").unwrap().len(), 1, "no slot until external data arrives");
}

#[test]
fn nothing_leaves_without_an_external_subscriber() {
    let f = Fixture::new();
    let mut c = f.component("/", "talker");
    let mut out = c.connect_out::<Text>("/chatter").unwrap();
    f.wait_stats("the publisher to be announced", |s| s.endpoints == 1);

    // A raw Zenoh subscriber that does not announce itself is not a ROS subscriber.
    let (tx, rx) = channel();
    let tx = Mutex::new(tx);
    let _spy = f
        .ext
        .declare_subscriber(&topic_key(DOMAIN, "/chatter", TEXT, &hash_of(TEXT), None).unwrap(), move |s| {
            let _ = tx.lock().unwrap().send(s.payload.to_vec());
        })
        .unwrap();
    for i in 0..20 {
        out.set(&Text(format!("unheard {i}"))).unwrap();
    }
    f.settle();
    assert_eq!(rx.recv_timeout(QUIET), Err(RecvTimeoutError::Timeout));
    let s = f.stats();
    assert_eq!((s.forwarded_out, s.outbound), (0, 0));
}

#[test]
fn every_message_of_a_writer_that_keeps_them_goes_out() {
    let f = Fixture::new();
    let mut c = f.component("/", "logger");
    let options = Options { history: 32, ..Options::default() };
    let mut events = c.connect_out_with::<Text>("/events", options).unwrap();
    let mut plain = c.connect_out::<Text>("/plain").unwrap();
    let (_t1, _s1, kept) = f.external_subscriber("/events", TEXT);
    let (_t2, _s2, latest) = f.external_subscriber("/plain", TEXT);
    f.wait_stats("both to be forwarded", |s| s.outbound == 2);
    f.settle();
    // Bursts with no pause in them: the daemon cannot be looking between two messages.
    for burst in 0..5 {
        for n in 0..10 {
            events.set(&Text(format!("event {}", burst * 10 + n))).unwrap();
            plain.set(&Text(format!("state {}", burst * 10 + n))).unwrap();
        }
        std::thread::sleep(Duration::from_millis(30));
    }
    // With a history, every one arrives, in order.
    for n in 0..50 {
        let (payload, _) = kept.recv_timeout(TIMEOUT).unwrap_or_else(|_| panic!("event {n} never arrived"));
        assert_eq!(payload, encode_text(&format!("event {n}")));
    }
    assert!(kept.recv_timeout(QUIET).is_err(), "something arrived twice");
    // Without one, the latest value of each look: the last one for sure, never out of order.
    let mut states = Vec::new();
    while let Ok((payload, _)) = latest.recv_timeout(QUIET) {
        states.push(payload);
    }
    assert_eq!(states.last(), Some(&encode_text("state 49")));
    assert!(states.len() <= 50 && states.windows(2).all(|w| w[0] != w[1]));
    assert_eq!(f.stats().errors, 0);
}

// Large messages go out lent from the store, uncopied (D-115): the same bytes, checked, each
// once, in order with a history and never out of order without one.
#[test]
fn large_messages_go_out_lent_each_once_and_signed() {
    let f = Fixture::new();
    let mut c = f.component("/", "camera");
    let big = Options::with_capacity(80_000).integrity();
    let mut kept_out = c.connect_out_with::<Text>("/frames", Options { history: 16, ..big }).unwrap();
    let mut latest_out = c.connect_out_with::<Text>("/image", big).unwrap();
    let (_t1, _s1, kept) = f.external_subscriber("/frames", TEXT);
    let (_t2, _s2, latest) = f.external_subscriber("/image", TEXT);
    f.wait_stats("both to be forwarded", |s| s.outbound == 2);
    f.settle();
    // Around the size from which it lends: below, at, and well above it.
    let text = |n: usize| -> String {
        let len = [100, 16 * 1024, 16 * 1024 + 1, 70_000][n % 4];
        let head = format!("frame {n} ");
        head.clone() + &"x".repeat(len - head.len())
    };
    for burst in 0..4 {
        for n in burst * 8..burst * 8 + 8 {
            kept_out.set(&Text(text(n))).unwrap();
            latest_out.set(&Text(text(n))).unwrap();
        }
        std::thread::sleep(Duration::from_millis(30));
    }
    let verify = |topic: &str, payload: &[u8], attachment: Option<Vec<u8>>| {
        let a = Attachment::decode(&attachment.expect("attachment")).unwrap();
        let id = crom::integrity::topic_id(topic, &hash_of(TEXT).0);
        let check = crom::integrity::Check::from_crc(a.check);
        assert_eq!(check.verify(id, a.sequence as u64, a.timestamp_ns, payload), crom::integrity::Verdict::Good);
    };
    // With a history every frame goes out once, in order; unless the way out falls more than
    // the history behind (a large frame lent to Zenoh is waited for before the slot is read
    // again: on a slow machine the writer may go 16 further). Then what is gone is counted,
    // never silent: what arrived and what was missed are the 32 written.
    let (first, attachment) = kept.recv_timeout(TIMEOUT).unwrap_or_else(|_| panic!("no frame arrived"));
    let frame_of =
        |payload: &[u8]| (0..32).find(|n| payload == encode_text(&text(*n))).expect("a frame that was written");
    verify("/frames", &first, attachment);
    let mut arrived = vec![frame_of(&first)];
    while arrived.last() != Some(&31) {
        let (payload, attachment) = kept.recv_timeout(TIMEOUT).unwrap_or_else(|_| panic!("after {arrived:?} nothing"));
        verify("/frames", &payload, attachment);
        arrived.push(frame_of(&payload));
    }
    assert!(kept.recv_timeout(QUIET).is_err(), "something arrived twice");
    assert!(arrived.windows(2).all(|w| w[0] < w[1]), "out of order or twice: {arrived:?}");
    let missed = f.stats().missed_out;
    assert_eq!(arrived.len() as u64 + missed, 32, "arrived {arrived:?}, counted missed {missed}");
    let mut seen = Vec::new();
    while let Ok((payload, attachment)) = latest.recv_timeout(QUIET) {
        verify("/image", &payload, attachment);
        let n = (0..32).find(|n| payload == encode_text(&text(*n))).expect("a frame that was written");
        seen.push(n);
    }
    assert_eq!(seen.last(), Some(&31));
    assert!(seen.windows(2).all(|w| w[0] < w[1]), "out of order or twice: {seen:?}");
    let s = f.stats();
    // Lent: the large ones of the slot itself; copied: the small ones and the history.
    assert!(s.lent_out > 0 && s.lent_out < s.forwarded_out, "{s:?}");
    assert_eq!(s.errors, 0);
}

#[test]
fn forwarding_starts_and_stops_with_external_subscribers() {
    let f = Fixture::new();
    let mut c = f.component("/", "talker");
    let mut out = c.connect_out::<Text>("/chatter").unwrap();
    out.set(&Text("before anyone listened".into())).unwrap();

    let (token, _sub, rx) = f.external_subscriber("/chatter", TEXT);
    f.wait_stats("the forwarder to start", |s| s.outbound == 1);
    // A volatile topic starts from now: the old value is not sent.
    assert_eq!(rx.recv_timeout(QUIET), Err(RecvTimeoutError::Timeout));

    let before = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos() as i64;
    let mut gid = None;
    for i in 1..=5i64 {
        out.set(&Text(format!("message {i}"))).unwrap();
        let (payload, attachment) = rx.recv_timeout(TIMEOUT).expect("forwarded sample");
        assert_eq!(payload, encode_text(&format!("message {i}")));
        let a = Attachment::decode(&attachment.expect("attachment")).unwrap();
        assert_eq!(a.sequence, i, "consecutive, starting at 1");
        assert!(a.timestamp_ns >= before, "the stamp is the time of writing");
        assert_eq!(*gid.get_or_insert(a.gid), a.gid, "one publisher, one gid");
    }
    // The counter is updated after the sample leaves: it may trail what already arrived.
    f.wait_stats("the five samples to be counted", |s| s.forwarded_out == 5);
    f.settle();
    assert_eq!(f.stats().forwarded_out, 5, "and no more than five");

    drop(token);
    f.wait_stats("the forwarder to stop", |s| s.outbound == 0);
    out.set(&Text("after they left".into())).unwrap();
    f.settle();
    assert_eq!(rx.recv_timeout(QUIET), Err(RecvTimeoutError::Timeout));
    assert_eq!(f.stats().forwarded_out, 5);
}

// The numbers a writer travels with on Zenoh are kept while it lives, whichever forwarder
// sends it (D-175): with a history, what was not sent while nobody listened is a jump, which
// a receiving gateway counts lost; of a latest value, skipping is no loss, the numbers go one
// by one.
#[test]
fn the_numbers_of_a_writer_say_what_it_published_and_was_not_sent() {
    let f = Fixture::new();
    let mut c = f.component("/", "talker");
    let mut kept = c.connect_out_with::<Text>("/kept", Options { history: 32, ..Options::default() }).unwrap();
    let mut latest = c.connect_out::<Text>("/latest").unwrap();
    let numbers = |rx: &Samples, n: usize| -> Vec<(i64, [u8; 16])> {
        (0..n)
            .map(|_| {
                let (_, attachment) = rx.recv_timeout(TIMEOUT).expect("forwarded sample");
                let a = Attachment::decode(&attachment.expect("attachment")).unwrap();
                (a.sequence, a.gid)
            })
            .collect()
    };
    let (t1, _s1, rx_kept) = f.external_subscriber("/kept", TEXT);
    let (t2, _s2, rx_latest) = f.external_subscriber("/latest", TEXT);
    f.wait_stats("both to be forwarded", |s| s.outbound == 2);
    f.settle();
    for i in 0..3 {
        kept.set(&Text(format!("k{i}"))).unwrap();
        latest.set(&Text(format!("l{i}"))).unwrap();
        std::thread::sleep(Duration::from_millis(30));
    }
    let first_kept = numbers(&rx_kept, 3);
    let first_latest = numbers(&rx_latest, 3);
    assert_eq!(first_kept.iter().map(|n| n.0).collect::<Vec<_>>(), [1, 2, 3]);
    assert_eq!(first_latest.iter().map(|n| n.0).collect::<Vec<_>>(), [1, 2, 3]);
    // Nobody listens: the forwarders go, the writers go on.
    drop((t1, t2));
    f.wait_stats("the forwarders to stop", |s| s.outbound == 0);
    for i in 3..8 {
        kept.set(&Text(format!("k{i}"))).unwrap();
        latest.set(&Text(format!("l{i}"))).unwrap();
    }
    let (_t3, _s3, rx_kept) = f.external_subscriber("/kept", TEXT);
    let (_t4, _s4, rx_latest) = f.external_subscriber("/latest", TEXT);
    f.wait_stats("both to be forwarded again", |s| s.outbound == 2);
    f.settle();
    kept.set(&Text("k8".into())).unwrap();
    latest.set(&Text("l8".into())).unwrap();
    let again_kept = numbers(&rx_kept, 1);
    let again_latest = numbers(&rx_latest, 1);
    // Five published and not sent: a jump of five; the same publisher.
    assert_eq!(again_kept[0], (9, first_kept[0].1));
    // Of a latest value, the next number.
    assert_eq!(again_latest[0], (4, first_latest[0].1));
    assert_eq!(f.stats().errors, 0);
}

// What never came of a writer outside, by the jumps of its numbers, is lost to the readers
// here: it reaches the drain, the port's count and the place of the reader in the slot, as
// what a history overwrote does (D-175, D-171 rule 2).
#[test]
fn what_never_came_of_a_writer_outside_is_lost_to_the_readers_here() {
    let f = Fixture::new();
    let mut c = f.component("/", "listener");
    let options = Options { depth: 32, ..Options::with_capacity(64) };
    let mut input = c.connect_in_with::<Text>("/numbered", options).unwrap();
    f.wait_stats("the inbound bridge", |s| s.inbound == 1);
    let publisher =
        f.ext.declare_publisher(&topic_key(DOMAIN, "/numbered", TEXT, &hash_of(TEXT), None).unwrap()).unwrap();
    let put = |gid: [u8; 16], sequence: i64, text: &str| {
        let a = Attachment { sequence, timestamp_ns: 1, gid, check: None };
        publisher.put(&encode_text(text), Some(&a.encode())).unwrap();
    };
    // The first of a writer counts nothing, whatever its number: repeated until one lands.
    eventually("an external sample", || {
        put([7; 16], 40, "probe");
        std::thread::sleep(Duration::from_millis(20));
        input.get().unwrap().cloned()
    });
    f.settle();
    input.drain(|_, _| {}).unwrap();
    assert_eq!(input.lost(), 0);
    put([7; 16], 41, "a");
    put([7; 16], 44, "b");
    // Another writer, its own numbers.
    put([8; 16], 10, "c");
    put([8; 16], 12, "d");
    // Twice, or older: nothing more.
    put([7; 16], 44, "b again");
    put([7; 16], 42, "older");
    put([7; 16], 45, "e");
    let mut got = Vec::new();
    eventually("every sample", || {
        input.drain(|t, info| got.push((t.0.clone(), info.lost))).unwrap();
        (got.last().map(|g| g.0.as_str()) == Some("e")).then_some(())
    });
    let lost: Vec<(&str, u64)> = got.iter().filter(|g| g.1 > 0).map(|g| (g.0.as_str(), g.1)).collect();
    assert_eq!(lost, [("b", 2), ("d", 1)], "{got:?}");
    assert_eq!(input.lost(), 3);
    f.wait_stats("what never came to be counted", |s| s.lost_in == 3);
    // The tools see it where they see what a history overwrote: in the reader's place.
    let writer = crom_shm::writers(&f.dir, "/numbered").unwrap().remove(0);
    let slot = crom_shm::slot_name("/numbered", &writer).unwrap();
    let info = crom_shm::inspect(&f.dir, &slot).unwrap();
    assert_eq!(info.readers.iter().map(|r| r.lost).sum::<u64>(), 3);
    assert_eq!(f.stats().errors, 0);
}

// What crosses machines is checked end to end (D-185): every message the gateway sends carries
// the check of what it read, and what comes with a check that does not match is never read,
// is counted and is told lost before the next message of its writer.
#[test]
fn a_message_changed_on_its_way_between_machines_is_refused_and_told_lost() {
    use crom_shm::integrity::{topic_id, Check};
    let f = Fixture::new();
    let id = topic_id("/checked_way", &hash_of(TEXT).0);
    // Sent: what a reader outside gets carries the check of its bytes, number and stamp.
    let mut c = f.component("/", "talker");
    let mut out = c.connect_out::<Text>("/checked_way").unwrap();
    let (_token, _sub, rx) = f.external_subscriber("/checked_way", TEXT);
    f.wait_stats("the forwarder", |s| s.outbound == 1);
    let (payload, attachment) = eventually("a sample sent", || {
        out.set(&Text("sent".into())).unwrap();
        rx.recv_timeout(Duration::from_millis(50)).ok()
    });
    let a = Attachment::decode(&attachment.unwrap()).unwrap();
    // Checked for the way (its writer declared no integrity: not its writer's check).
    assert!(a.check.is_some());
    assert_ne!(a.check, Check::of(id, a.sequence as u64, a.timestamp_ns, &payload).value());

    // Received: a writer of another CROM machine, as its gateway sends.
    let mut l = f.component("/", "listener");
    let options = Options { depth: 16, ..Options::with_capacity(64) };
    let mut input = l.connect_in_with::<Text>("/checked_in", options).unwrap();
    f.wait_stats("the inbound bridge", |s| s.inbound == 1);
    let id = topic_id("/checked_in", &hash_of(TEXT).0);
    let publisher =
        f.ext.declare_publisher(&topic_key(DOMAIN, "/checked_in", TEXT, &hash_of(TEXT), None).unwrap()).unwrap();
    let put = |sequence: i64, text: &str, changed: bool| {
        let mut bytes = encode_text(text);
        let crc = Check::of(id, sequence as u64, 1, &bytes).value();
        if changed {
            let last = bytes.len() - 2;
            bytes[last] ^= 0x20;
        }
        let a = Attachment { sequence, timestamp_ns: 1, gid: [5; 16], check: crc };
        publisher.put(&bytes, Some(&a.encode())).unwrap();
    };
    eventually("the first sample", || {
        put(1, "one", false);
        std::thread::sleep(Duration::from_millis(20));
        input.get().unwrap().cloned()
    });
    f.settle();
    input.drain(|_, _| {}).unwrap();
    let refused = f.stats().refused_in;
    put(2, "two", true);
    put(3, "three", false);
    let mut got = Vec::new();
    eventually("the third", || {
        input.drain(|t, info| got.push((t.0.clone(), info.lost))).unwrap();
        (got.last().map(|g| g.0.as_str()) == Some("three")).then_some(())
    });
    // The changed one was never read; it is the loss said before the next.
    assert_eq!(got, [("three".to_string(), 1)]);
    assert_eq!(f.stats().refused_in, refused + 1);
    assert_eq!(input.lost(), 1);
    // From outside CROM (a ROS 2 node): no check, taken as it comes.
    let plain = Attachment { sequence: 9, timestamp_ns: 1, gid: [6; 16], check: None };
    publisher.put(&encode_text("ros"), Some(&plain.encode())).unwrap();
    eventually("the plain one", || {
        input.drain(|t, _| got.push((t.0.clone(), 0))).unwrap();
        (got.last().map(|g| g.0.as_str()) == Some("ros")).then_some(())
    });
}

// Found by the stress bench (`two_machines`): a slot of the gateway that grew for a larger
// message from outside made its readers count lost the messages they had read in the slot
// before, a loss that never was.
#[test]
fn a_slot_of_the_gateway_that_grows_loses_nothing_to_its_readers() {
    let f = Fixture::new();
    let mut c = f.component("/", "listener");
    let options = Options { depth: 32, ..Options::with_capacity(64) };
    let mut input = c.connect_in_with::<Text>("/growing", options).unwrap();
    f.wait_stats("the inbound bridge", |s| s.inbound == 1);
    let publisher =
        f.ext.declare_publisher(&topic_key(DOMAIN, "/growing", TEXT, &hash_of(TEXT), None).unwrap()).unwrap();
    let put = |sequence: i64, text: &str| {
        let a = Attachment { sequence, timestamp_ns: 1, gid: [9; 16], check: None };
        publisher.put(&encode_text(text), Some(&a.encode())).unwrap();
    };
    eventually("an external sample", || {
        put(1, "small");
        std::thread::sleep(Duration::from_millis(20));
        input.get().unwrap().cloned()
    });
    f.settle();
    let mut got = Vec::new();
    input.drain(|t, info| got.push((t.0.len(), info.lost))).unwrap();
    for (n, len) in [(2, 5), (3, 5), (4, 300), (5, 5), (6, 3000), (7, 5)] {
        put(n, &"x".repeat(len));
        // Read between them: the slot grows under a reader that is up to date.
        eventually("the sample", || {
            let before = got.len();
            input.drain(|t, info| got.push((t.0.len(), info.lost))).unwrap();
            (got.len() > before).then_some(())
        });
    }
    assert_eq!(got.iter().map(|g| g.1).sum::<u64>(), 0, "{got:?}");
    // Not read before it grows: what the slot before kept goes on in the new one.
    got.clear();
    let written = f.stats().forwarded_in;
    put(8, "a");
    put(9, "b");
    put(10, &"y".repeat(30_000));
    f.wait_stats("the three written", |s| s.forwarded_in >= written + 3);
    // The reader found the new slot before it looks: it never read the one before.
    crom_shm::discoverer::settle(&f.dir, Duration::from_secs(2));
    eventually("the three", || {
        input.drain(|t, info| got.push((t.0.len(), info.lost))).unwrap();
        (got.len() >= 3).then_some(())
    });
    assert_eq!(got, [(1, 0), (1, 0), (30_000, 0)]);
    assert_eq!(input.lost(), 0);
}

#[test]
fn a_subscriber_of_another_type_does_not_start_forwarding() {
    let f = Fixture::new();
    let mut c = f.component("/", "talker");
    let mut out = c.connect_out::<Text>("/chatter").unwrap();
    let (_token, _sub, rx) = f.external_subscriber("/chatter", "test_msgs/msg/Other");
    let (_token2, _sub2, _rx2) = f.external_subscriber("/elsewhere", TEXT);
    f.wait_stats("the publisher to be announced", |s| s.endpoints == 1);
    out.set(&Text("x".into())).unwrap();
    f.settle();
    assert_eq!(f.stats().outbound, 0);
    assert_eq!(rx.recv_timeout(QUIET), Err(RecvTimeoutError::Timeout));
}

// The processors the threads of this process called `name` may run on (`Cpus_allowed_list`).
#[test]
fn a_latched_topic_sends_its_value_to_a_late_subscriber() {
    let f = Fixture::new();
    let mut c = f.component("/", "map_server");
    let options = Options { transient_local: true, depth: 1, ..Options::default() };
    let mut out = c.connect_out_with::<Text>("/map", options).unwrap();
    out.set(&Text("the map".into())).unwrap();

    let (_token, _sub, rx) = f.external_subscriber("/map", TEXT);
    let (payload, attachment) = rx.recv_timeout(TIMEOUT).expect("the latched value");
    assert_eq!(payload, encode_text("the map"));
    assert_eq!(Attachment::decode(&attachment.unwrap()).unwrap().sequence, 1);
    assert_eq!(rx.recv_timeout(QUIET), Err(RecvTimeoutError::Timeout), "sent once");
}

#[test]
fn a_value_past_what_it_is_good_for_does_not_go_out_and_its_lifespan_is_announced() {
    let f = Fixture::new();
    let mut c = f.component("/", "commander");
    let good_for = Duration::from_millis(100);
    let options = Options { transient_local: true, depth: 1, ..Options::default() }.valid_for(good_for);
    let mut out = c.connect_out_with::<Text>("/cmd", options).unwrap();
    // Announced as rmw_zenoh announces a lifespan (D-132).
    let entities = eventually("the publisher", || {
        Some(f.gateway_entities()).filter(|e| find(e, EntityKind::Publisher, "/cmd").is_some())
    });
    let ep = find(&entities, EntityKind::Publisher, "/cmd").unwrap().endpoint.clone().unwrap();
    assert_eq!(ep.qos.lifespan, Some(QosDuration { sec: 0, nsec: 100_000_000 }));
    assert_eq!(ep.qos.deadline, None);

    // Kept, but too old by the time someone outside asks: not sent.
    out.set(&Text("old".into())).unwrap();
    std::thread::sleep(good_for * 3);
    let (_token, _sub, rx) = f.external_subscriber("/cmd", TEXT);
    f.wait_stats("the forwarder", |s| s.outbound == 1);
    assert_eq!(rx.recv_timeout(QUIET), Err(RecvTimeoutError::Timeout), "an expired value went out");
    // A fresh one goes.
    out.set(&Text("fresh".into())).unwrap();
    let (payload, _) = rx.recv_timeout(TIMEOUT).expect("the fresh value");
    assert_eq!(payload, encode_text("fresh"));
}

// The attachment of a publisher outside CROM, as rmw_zenoh's: its next number, now.
fn attached() -> crom_zenoh::protocol::AttachmentBytes {
    static NEXT: std::sync::atomic::AtomicI64 = std::sync::atomic::AtomicI64::new(1);
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos();
    let sequence = NEXT.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
    Attachment { sequence, timestamp_ns: now as i64, gid: [8; 16], check: None }.encode()
}

#[test]
fn external_data_reaches_local_readers() {
    let f = Fixture::new();
    let mut c = f.component("/", "listener");
    let mut input = c.connect_in_with::<Text>("/chatter", Options::with_capacity(64)).unwrap();
    f.wait_stats("the inbound bridge", |s| s.inbound == 1);
    assert_eq!(input.get().unwrap(), None);

    let publisher =
        f.ext.declare_publisher(&topic_key(DOMAIN, "/chatter", TEXT, &hash_of(TEXT), None).unwrap()).unwrap();
    let stamped = Attachment { sequence: 41, timestamp_ns: 1_234_567_890_123, gid: [7; 16], check: None };
    // The first samples may leave before the peers are connected: repeat until one lands.
    let first = eventually("an external sample", || {
        publisher.put(&encode_text("from outside"), Some(&stamped.encode())).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        input.get().unwrap().cloned()
    });
    assert_eq!(first, Text("from outside".into()));
    // Sent, by the clock of whoever sent it, in 1970: stamped with the time of this machine.
    let stamp = input.info().unwrap().stamp.nanoseconds();
    assert!(stamp > 1_700_000_000_000_000_000 && input.age().unwrap() < Duration::from_secs(5), "{stamp}");
    assert!(input.has_writer());
    // Counted after the sample is in shared memory: the count may trail the reader.
    f.wait_stats("the sample to be counted", |s| s.forwarded_in >= 1);

    // Larger than the reader asked for: the slot grows for it (D-85), nothing is dropped.
    let long = "x".repeat(500);
    publisher.put(&encode_text(&long), Some(&stamped.encode())).unwrap();
    let got = eventually("the long sample", || input.get().unwrap().filter(|t| t.0 == long).cloned());
    assert_eq!(got.0, long);
    assert_eq!(f.stats().dropped_in, 0);

    // Without the attachment every publisher sends, or with one of another form, it is not
    // a message of the topic: refused and counted, never handed to a reader.
    let (refused, taken) = (f.stats().refused_in, f.stats().forwarded_in);
    publisher.put(&encode_text("no metadata"), None).unwrap();
    f.wait_stats("the sample without attachment to be refused", |s| s.refused_in == refused + 1);
    publisher.put(&encode_text("half metadata"), Some(&stamped.encode()[..20])).unwrap();
    f.wait_stats("the sample with a cut attachment to be refused", |s| s.refused_in == refused + 2);
    assert_eq!(input.get().unwrap().map(|t| t.0.clone()), Some(long.clone()));
    assert_eq!((f.stats().forwarded_in, f.stats().errors), (taken, 0));

    // When the last local reader goes, so does the bridge.
    drop(input);
    f.wait_stats("the bridge to stop", |s| s.inbound == 0);
    let quiet = f.stats().forwarded_in;
    publisher.put(&encode_text("nobody home"), Some(&attached())).unwrap();
    f.settle();
    assert_eq!(f.stats().forwarded_in, quiet);
}

#[test]
fn readers_of_one_external_topic_share_the_bridge_with_the_largest_size() {
    let f = Fixture::new();
    let mut c = f.component("/", "listener");
    let mut small = c.connect_in_with::<Text>("/chatter", Options::with_capacity(32)).unwrap();
    f.wait_stats("the bridge", |s| s.inbound == 1);
    let mut large = c.connect_in_with::<Text>("/chatter", Options::with_capacity(4096)).unwrap();
    f.settle();
    assert_eq!(f.stats().inbound, 1);

    let publisher =
        f.ext.declare_publisher(&topic_key(DOMAIN, "/chatter", TEXT, &hash_of(TEXT), None).unwrap()).unwrap();
    let long = "y".repeat(1000);
    let got = eventually("a sample only the larger size admits", || {
        publisher.put(&encode_text(&long), Some(&attached())).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        large.get().unwrap().cloned()
    });
    assert_eq!(got.0, long);
    let also = eventually("the other reader", || small.get().unwrap().cloned());
    assert_eq!(also.0, long);
}

#[test]
fn local_and_external_writers_share_a_topic() {
    let f = Fixture::new();
    let mut c = f.component("/", "node");
    let mut out = c.connect_out::<Text>("/chatter").unwrap();
    let mut input = c.connect_in::<Text>("/chatter").unwrap();
    f.wait_stats("both endpoints and the bridge", |s| s.endpoints == 2 && s.inbound == 1);
    out.set(&Text("local".into())).unwrap();
    assert_eq!(input.get().unwrap(), Some(&Text("local".into())));

    // An external publisher is one more writer of the topic: the gateway writes for it.
    let publisher =
        f.ext.declare_publisher(&topic_key(DOMAIN, "/chatter", TEXT, &hash_of(TEXT), None).unwrap()).unwrap();
    let got = eventually("an external sample next to the local ones", || {
        publisher.put(&encode_text("external"), Some(&attached())).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        input.get().unwrap().filter(|t| t.0 == "external").cloned()
    });
    assert_eq!(got.0, "external");
    assert_eq!(input.writers(), 2);
    assert_eq!(crom_shm::writers(&f.dir, "/chatter").unwrap().len(), 2);
    assert!(crom_shm::writers(&f.dir, "/chatter").unwrap().iter().any(|w| crom_core::endpoint::is_gateway(w)));

    // Both keep arriving, each from its writer.
    f.settle();
    let _ = input.drain(|_, _| ()).unwrap();
    out.set(&Text("local again".into())).unwrap();
    let before = f.stats().forwarded_in;
    publisher.put(&encode_text("external again"), Some(&attached())).unwrap();
    f.wait_stats("the external sample", |s| s.forwarded_in > before);
    let mut seen = Vec::new();
    assert_eq!(input.drain(|t, _| seen.push(t.0.clone())).unwrap(), 2);
    assert_eq!(seen, ["local again", "external again"]);
    let s = f.stats();
    assert_eq!((s.errors, s.dropped_in), (0, 0));

    // The local writer leaves: the external data still flows.
    drop(out);
    let got = eventually("external data alone", || {
        publisher.put(&encode_text("still external"), Some(&attached())).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        input.get().unwrap().filter(|t| t.0 == "still external").cloned()
    });
    assert_eq!(got.0, "still external");
    assert_eq!(input.writers(), 1);
}

#[test]
fn what_the_gateway_sends_out_does_not_come_back_in() {
    let f = Fixture::new();
    let mut c = f.component("/", "node");
    let mut out = c.connect_out::<Text>("/echo").unwrap();
    let mut input = c.connect_in::<Text>("/echo").unwrap();
    // Forwarded out for the external subscriber, and bridged in for the local reader.
    let (_token, _sub, rx) = f.external_subscriber("/echo", TEXT);
    f.wait_stats("both bridges", |s| s.outbound == 1 && s.inbound == 1);
    eventually("the forwarding to work", || {
        out.set(&Text("warm up".into())).unwrap();
        rx.recv_timeout(Duration::from_millis(50)).ok()
    });
    while rx.recv_timeout(QUIET).is_ok() {}
    let _ = input.drain(|_, _| ()).unwrap();

    let mut received = 0;
    for i in 0..20 {
        out.set(&Text(format!("message {i}"))).unwrap();
        let (payload, _) = rx.recv_timeout(TIMEOUT).expect("the sample outside");
        assert_eq!(payload, encode_text(&format!("message {i}")));
        // The local reader sees it once, from its writer, never again through the gateway.
        received += input.drain(|t, _| assert_eq!(t.0, format!("message {i}"))).unwrap();
    }
    f.settle();
    received += input.drain(|t, _| panic!("an echo came back: {}", t.0)).unwrap();
    assert_eq!(received, 20);
    let s = f.stats();
    assert_eq!((s.forwarded_in, s.dropped_in, s.errors), (0, 0, 0));
    assert_eq!(input.writers(), 1, "the gateway wrote nothing into the topic");
    assert!(!crom_shm::writers(&f.dir, "/echo").unwrap().iter().any(|w| crom_core::endpoint::is_gateway(w)));
}

#[test]
fn every_local_writer_of_a_topic_is_forwarded() {
    let f = Fixture::new();
    let mut a = f.component("/", "talker_a");
    let mut b = f.component("/", "talker_b");
    let (_token, _sub, rx) = f.external_subscriber("/chatter", TEXT);
    let mut out_a = a.connect_out::<Text>("/chatter").unwrap();
    let mut out_b = b.connect_out::<Text>("/chatter").unwrap();
    f.wait_stats("a forwarder per writer", |s| s.outbound == 2);
    // The graph shows two publishers of the topic, one per node (once the announcements,
    // which travel on their own, have reached the external peer).
    let is_publisher =
        |e: &Entity| e.kind == EntityKind::Publisher && e.endpoint.as_ref().is_some_and(|ep| ep.name == "/chatter");
    let entities = eventually("both publishers on the graph", || {
        Some(f.gateway_entities()).filter(|all| all.iter().filter(|e| is_publisher(e)).count() == 2)
    });
    let publishers: Vec<&Entity> = entities.iter().filter(|e| is_publisher(e)).collect();
    let mut nodes: Vec<&str> = publishers.iter().map(|e| e.node_name.as_str()).collect();
    nodes.sort_unstable();
    assert_eq!(nodes, ["talker_a", "talker_b"]);
    assert_ne!(publishers[0].entity_id, publishers[1].entity_id);

    // Samples of both arrive, each stream with its own identity and sequence.
    let mut streams: BTreeMap<[u8; 16], (Vec<u8>, Vec<i64>)> = BTreeMap::new();
    eventually("samples from both writers", || {
        out_a.set(&Text("from a".into())).unwrap();
        out_b.set(&Text("from b".into())).unwrap();
        while let Ok((payload, attachment)) = rx.recv_timeout(Duration::from_millis(30)) {
            let a = Attachment::decode(&attachment.expect("an attachment")).unwrap();
            let stream = streams.entry(a.gid).or_insert_with(|| (payload.clone(), Vec::new()));
            assert_eq!(stream.0, payload, "one writer, one identity");
            stream.1.push(a.sequence);
        }
        (streams.len() == 2 && streams.values().all(|(_, seqs)| seqs.len() >= 3)).then_some(())
    });
    let mut payloads: Vec<&Vec<u8>> = streams.values().map(|(p, _)| p).collect();
    payloads.sort();
    assert_eq!(payloads, [&encode_text("from a"), &encode_text("from b")]);
    for (_, seqs) in streams.values() {
        assert_eq!(seqs[0], 1);
        assert!(seqs.windows(2).all(|w| w[1] == w[0] + 1), "{seqs:?}");
    }

    // One writer leaves: its forwarder and its publisher go, the other stays.
    drop(out_a);
    f.wait_stats("one forwarder", |s| s.outbound == 1);
    while rx.recv_timeout(QUIET).is_ok() {}
    out_b.set(&Text("only b".into())).unwrap();
    assert_eq!(rx.recv_timeout(TIMEOUT).expect("data from the one left").0, encode_text("only b"));
    eventually("one publisher on the graph", || {
        let n = f
            .gateway_entities()
            .iter()
            .filter(|e| e.kind == EntityKind::Publisher && e.endpoint.as_ref().is_some_and(|ep| ep.name == "/chatter"))
            .count();
        (n == 1).then_some(())
    });
    assert_eq!(f.stats().errors, 0);
}

#[test]
fn records_of_dead_processes_are_removed() {
    let f = Fixture::new();
    let mut c = f.component("/", "alive");
    let _out = c.connect_out::<Text>("/chatter").unwrap();
    let dir = Domain::with_dir(DOMAIN, &f.dir).unwrap().endpoints_dir();
    let own = crom_core::endpoint::scan(&dir).unwrap().remove(0).1.unwrap();
    // The same record, claimed by a pid that cannot exist.
    let ghost =
        crom_core::endpoint::EndpointRecord { pid: 4_194_305, node: "ghost".into(), topic: "/haunted".into(), ..own };
    let ghost_path = dir.join("4194305-0.ep");
    std::fs::write(&ghost_path, ghost.to_text()).unwrap();

    eventually("the ghost record to be removed", || (!ghost_path.exists()).then_some(()));
    f.settle();
    let entities = f.gateway_entities();
    assert!(entities.iter().all(|e| e.node_name != "ghost"), "a dead process is never announced");
    assert_eq!(f.stats().endpoints, 1);
}

// Entry point of the helper process of the test below. Does nothing in a normal run.
#[test]
fn victim_component_entry() {
    let Ok(dir) = std::env::var("CROMD_TEST_VICTIM_DIR") else { return };
    let mut c = Component::builder("victim")
        .namespace("/doomed")
        .domain(Domain::with_dir(DOMAIN, &dir).unwrap())
        .interfaces(interfaces())
        .build()
        .unwrap();
    let mut out = c.connect_out::<Text>("/victim_out").unwrap();
    let mut input = c.connect_in::<Text>("/shared").unwrap();
    // Bounded even if the parent forgets about us. It runs cycles, so it also says what
    // they are doing in a file of its own.
    let schedule = crom::Schedule::every(Duration::from_millis(2)).max_cycles(15_000).handle_signals(false);
    c.run(schedule, (&mut out, &mut input), |ctx, (out, input)| {
        out.set(&Text(format!("alive {}", ctx.number())))?;
        // Holding the value keeps a buffer of /shared pinned.
        let _ = input.get()?;
        Ok(())
    })
    .unwrap();
    std::process::exit(3);
}

#[test]
fn a_killed_component_leaves_no_trace() {
    let f = Fixture::new();
    // A topic that admits a single reader: the victim will take that place.
    let mut owner = f.component("/", "owner");
    let mut shared =
        owner.connect_out_with::<Text>("/shared", Options { max_readers: 1, ..Options::default() }).unwrap();
    shared.set(&Text("pinned by the victim".into())).unwrap();

    let mut victim = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "victim_component_entry", "--nocapture", "--test-threads=1"])
        .env("CROMD_TEST_VICTIM_DIR", &f.dir)
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .spawn()
        .unwrap();

    // The victim is on the graph: node, publisher and subscription.
    let entities = eventually("the victim to be announced", || {
        Some(f.gateway_entities()).filter(|e| e.iter().filter(|x| x.node_name == "victim").count() == 3)
    });
    assert!(find(&entities, EntityKind::Node, "/doomed/victim").is_some());
    // Its topic is being forwarded to an external subscriber...
    let (_token, _sub, rx) = f.external_subscriber("/victim_out", TEXT);
    rx.recv_timeout(TIMEOUT).expect("data from the victim");
    // Counted at the end of the scan that started it, which may come after its first message.
    f.wait_stats("its forwarder to be counted", |s| s.outbound == 1);
    // ...and it holds the only reader place of /shared.
    assert!(matches!(owner.connect_in::<Text>("/shared"), Err(crom::Error::Shm(crom_shm::Error::TooManyReaders))));

    // ...and it says what its cycles are doing.
    let status_dir = Domain::with_dir(DOMAIN, &f.dir).unwrap().status_dir();
    let status = eventually("the status of the victim", || {
        crom_shm::scan_status(&status_dir).unwrap().into_iter().find(|(_, s)| s.name == "/doomed/victim")
    });
    assert!(status.1.alive && status.1.pid == victim.id());

    victim.kill().unwrap();
    victim.wait().unwrap();

    // What it said about its cycles is removed.
    eventually("the status of the victim to be removed", || (!status.0.exists()).then_some(()));
    // And so is the trace of what it executed.
    let trace_dir = Domain::with_dir(DOMAIN, &f.dir).unwrap().trace_dir();
    eventually("the trace of the victim to be removed", || {
        crom_shm::scan_traces(&trace_dir).unwrap().is_empty().then_some(())
    });
    // Graph: node, publisher and subscription are withdrawn.
    eventually("the victim to leave the graph", || {
        f.gateway_entities().iter().all(|e| e.node_name != "victim").then_some(())
    });
    let s = f.wait_stats("its forwarder to stop", |s| s.outbound == 0);
    assert_eq!((s.nodes, s.endpoints), (1, 1), "only the owner and its publisher remain");
    // Records: nothing of the dead process is left on disk.
    let dir = Domain::with_dir(DOMAIN, &f.dir).unwrap().endpoints_dir();
    let left = crom_core::endpoint::scan(&dir).unwrap();
    assert!(left.iter().all(|(_, r)| r.as_ref().unwrap().pid == std::process::id()), "{left:?}");
    // Shared memory: its reader place is free again...
    let mut reader = eventually("the reader place to be reclaimed", || owner.connect_in::<Text>("/shared").ok());
    assert_eq!(reader.get().unwrap(), Some(&Text("pinned by the victim".into())));
    // ...the writer of /shared was never disturbed...
    assert_eq!(shared.set(&Text("still publishing".into())).unwrap(), 2);
    assert_eq!(reader.get().unwrap(), Some(&Text("still publishing".into())));
    // ...and the topic it wrote, which nobody reads, is gone.
    eventually("the orphan topic to be removed", || {
        crom_shm::writers(&f.dir, "/victim_out").unwrap().is_empty().then_some(())
    });
    // The external subscriber simply stops receiving.
    while rx.recv_timeout(QUIET).is_ok() {}
    assert_eq!(f.stats().errors, 0);
}

#[test]
fn a_dead_writers_last_value_is_kept_while_someone_reads_it() {
    let f = Fixture::new();
    let mut c = f.component("/", "reader");
    let mut input = c.connect_in::<Text>("/victim_out").unwrap();
    let mut victim = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "victim_component_entry", "--nocapture", "--test-threads=1"])
        .env("CROMD_TEST_VICTIM_DIR", &f.dir)
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .spawn()
        .unwrap();
    eventually("data from the victim", || input.get().unwrap().cloned());
    victim.kill().unwrap();
    victim.wait().unwrap();
    eventually("the victim to leave the graph", || {
        f.gateway_entities().iter().all(|e| e.node_name != "victim").then_some(())
    });
    f.settle();
    // The reader still holds its value and sees that the writer is gone.
    assert!(input.get().unwrap().is_some_and(|t| t.0.starts_with("alive ")));
    assert!(!input.has_writer());
    assert_eq!(crom_shm::writers(&f.dir, "/victim_out").unwrap().len(), 1, "not removed under a live reader");
    // A reader that arrives now does not get what the dead writer left: for it, the
    // writer is gone, exactly as if it had left in order.
    let mut late = c.connect_in::<Text>("/victim_out").unwrap();
    assert_eq!(late.get().unwrap(), None);
    assert!(!late.has_writer());
    assert!(input.get().unwrap().is_some_and(|t| t.0.starts_with("alive ")), "the old reader keeps it");

    // Once nobody reads the topic, the gateway removes the slot it had spared.
    drop((input, late));
    eventually("the spared slot to be removed", || {
        crom_shm::writers(&f.dir, "/victim_out").unwrap().is_empty().then_some(())
    });
    assert_eq!(f.stats().errors, 0);
}

#[test]
fn a_restarted_gateway_announces_everything_again() {
    let mut f = Fixture::new();
    let mut c = f.component("/", "survivor");
    let mut out = c.connect_out::<Text>("/chatter").unwrap();
    let mut input = c.connect_in::<Text>("/chatter").unwrap();
    eventually("the announcements", || (f.gateway_entities().len() == 3).then_some(()));
    let first_zid = f.gateway.as_ref().unwrap().zid().to_string();

    // The gateway goes away: the graph forgets the component, local data keeps flowing.
    f.gateway = None;
    eventually("the tokens to disappear", || {
        f.graph.lock().unwrap().values().all(|e| e.zid != first_zid).then_some(())
    });
    out.set(&Text("no gateway needed".into())).unwrap();
    assert_eq!(input.get().unwrap(), Some(&Text("no gateway needed".into())));

    // A new gateway on the same domain finds the records and announces them again.
    // On a port another test may take first: another one then. The lock of the domain may
    // still be held a moment by a child another test forks (see a_domain_admits_one_gateway).
    let start = Instant::now();
    let (second, endpoint) = (0..)
        .take_while(|_| start.elapsed() < TIMEOUT)
        .find_map(|_| {
            let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
            let endpoint = format!("tcp/127.0.0.1:{port}");
            let mut config =
                GatewayConfig::new(Domain::with_dir(DOMAIN, &f.dir).unwrap(), Config::listening_peer(&endpoint));
            config.scan_period = Duration::from_millis(10);
            Gateway::start(config).ok().map(|g| (g, endpoint)).or_else(|| {
                std::thread::sleep(Duration::from_millis(5));
                None
            })
        })
        .expect("second gateway");
    let ext = Session::open(&Config::connecting_peer(&endpoint)).unwrap();
    let (tx, rx) = channel();
    let tx = Mutex::new(tx);
    let _sub = ext
        .declare_liveliness_subscriber(&format!("{LIVELINESS_PREFIX}/**"), true, move |s| {
            if s.kind == SampleKind::Put {
                let _ = tx.lock().unwrap().send(Entity::parse(s.key).unwrap());
            }
        })
        .unwrap();
    // Everything again: the node, its publisher, its subscription, and (where it is
    // answered) its get_type_description.
    let mut wanted = vec![EntityKind::Node, EntityKind::Publisher, EntityKind::Subscription];
    if described() {
        wanted.push(EntityKind::ServiceServer);
    }
    let mut seen = Vec::new();
    while !wanted.iter().all(|k| seen.contains(k)) {
        let e: Entity = rx.recv_timeout(TIMEOUT).expect("re-announced entity");
        assert_eq!(e.zid, second.zid());
        assert_eq!(e.node_name, "survivor");
        seen.push(e.kind);
    }
}

#[test]
fn remapping_moves_the_endpoints_on_the_graph_and_the_bridges() {
    let f = Fixture::new();
    let mut c = f.component("/", "mover");
    let mut out = c.connect_out::<Text>("/out_a").unwrap();
    let mut input = c.connect_in::<Text>("/in_a").unwrap();
    let topics = |f: &Fixture, kind: EntityKind| -> Vec<String> {
        let mut v: Vec<String> = f
            .gateway_entities()
            .into_iter()
            .filter(|e| e.kind == kind)
            .filter_map(|e| e.endpoint.map(|ep| ep.name))
            .collect();
        v.sort();
        v
    };
    eventually("the first announcements", || (f.gateway_entities().len() == 3).then_some(()));
    f.wait_stats("the inbound bridge of /in_a", |s| s.inbound == 1);

    // An external subscriber already waits on the name the output will move to.
    let (_token, _sub, rx) = f.external_subscriber("/out_b", TEXT);
    out.remap("/out_b").unwrap();
    input.remap("/in_b").unwrap();

    eventually("the graph to show the new names", || {
        (topics(&f, EntityKind::Publisher) == ["/out_b"] && topics(&f, EntityKind::Subscription) == ["/in_b"])
            .then_some(())
    });
    // Still one node: the component did not leave and come back.
    assert_eq!(f.gateway_entities().iter().filter(|e| e.kind == EntityKind::Node).count(), 1);

    // The output is forwarded under its new name...
    f.wait_stats("the forwarder of /out_b", |s| s.outbound == 1);
    let (payload, _) = eventually("a sample on the new name", || {
        out.set(&Text("moved".into())).unwrap();
        rx.recv_timeout(Duration::from_millis(50)).ok()
    });
    assert_eq!(payload, encode_text("moved"));

    // ...and the input is fed from the new external topic, not from the old one.
    let hash = hash_of(TEXT);
    let old = f.ext.declare_publisher(&topic_key(DOMAIN, "/in_a", TEXT, &hash, None).unwrap()).unwrap();
    let new = f.ext.declare_publisher(&topic_key(DOMAIN, "/in_b", TEXT, &hash, None).unwrap()).unwrap();
    let got = eventually("external data on the new name", || {
        old.put(&encode_text("stale route"), Some(&attached())).unwrap();
        new.put(&encode_text("new route"), Some(&attached())).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        input.get().unwrap().cloned()
    });
    assert_eq!(got.0, "new route");
    assert_eq!(f.stats().inbound, 1);
    assert_eq!(f.stats().errors, 0);
}

#[test]
fn malformed_records_are_counted_once_and_ignored() {
    let f = Fixture::new();
    let dir = Domain::with_dir(DOMAIN, &f.dir).unwrap().endpoints_dir();
    std::fs::write(dir.join("1-broken.ep"), "direction=pub\nnonsense\n").unwrap();
    std::fs::write(dir.join("ignored.txt"), "not a record").unwrap();
    let mut c = f.component("/", "fine");
    let _out = c.connect_out::<Text>("/chatter").unwrap();
    f.wait_stats("the good record", |s| s.endpoints == 1);
    for _ in 0..3 {
        f.settle();
    }
    let s = f.stats();
    assert_eq!((s.bad_records, s.endpoints, s.errors), (1, 1, 0));
    assert!(dir.join("1-broken.ep").exists(), "a file we do not understand is not ours to delete");
}

#[test]
fn forwarding_follows_a_writer_that_restarts() {
    let f = Fixture::new();
    let mut c = f.component("/", "talker");
    let (_token, _sub, rx) = f.external_subscriber("/chatter", TEXT);

    let mut first = c.connect_out::<Text>("/chatter").unwrap();
    f.wait_stats("the forwarder", |s| s.outbound == 1);
    let gid_first = eventually("a sample from the first writer", || {
        first.set(&Text("first".into())).unwrap();
        rx.recv_timeout(Duration::from_millis(50)).ok().map(|(_, a)| Attachment::decode(&a.unwrap()).unwrap().gid)
    });
    drop(first);
    f.wait_stats("the forwarder to stop", |s| s.outbound == 0);
    while rx.recv_timeout(QUIET).is_ok() {}

    let mut second = c.connect_out::<Text>("/chatter").unwrap();
    f.wait_stats("a new forwarder", |s| s.outbound == 1);
    let (payload, attachment) = eventually("a sample from the second writer", || {
        second.set(&Text("second".into())).unwrap();
        rx.recv_timeout(Duration::from_millis(50)).ok()
    });
    assert_eq!(payload, encode_text("second"));
    let a = Attachment::decode(&attachment.unwrap()).unwrap();
    assert_ne!(a.gid, gid_first, "a new publisher has a new identity");
    assert_eq!(f.stats().errors, 0);
}

#[test]
fn stopping_the_gateway_withdraws_everything() {
    let mut f = Fixture::new();
    let mut c = f.component("/", "talker");
    let _out = c.connect_out::<Text>("/chatter").unwrap();
    let _in = c.connect_in::<Text>("/other").unwrap();
    eventually("the announcements", || (f.gateway_entities().len() == 3).then_some(()));
    let zid = f.gateway.as_ref().unwrap().zid().to_string();
    assert!(!zid.is_empty());

    f.gateway = None;
    eventually("every token to disappear", || f.graph.lock().unwrap().values().all(|e| e.zid != zid).then_some(()));
}

#[test]
fn a_domain_admits_one_gateway() {
    let mut f = Fixture::new();
    let second = || {
        let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
        Gateway::start(GatewayConfig::new(domain, Config::connecting_peer(&f.endpoint)))
    };
    // While one runs, another is refused, and the first is not disturbed.
    let err = second().expect_err("a second gateway on the same domain");
    assert!(matches!(err, cromd::GatewayError::AlreadyRunning), "{err}");
    assert_eq!(err.to_string(), "another cromd already serves this domain");
    let mut c = f.component("/", "node");
    let _out = c.connect_out::<Text>("/t").unwrap();
    f.wait_stats("the first gateway still working", |s| s.endpoints == 1);
    // Once it stops, the domain is free again.
    f.gateway = None;
    // Free once nothing holds its lock: a child another test forks holds a copy of it until
    // it execs, a moment that a busy machine can stretch (cromd retries for that too).
    let replacement = eventually("the domain to be free", || second().ok());
    drop(replacement);
}

#[test]
fn starting_without_a_reachable_configuration_is_an_error() {
    let dir = PathBuf::from(format!("/dev/shm/cromd-test-{}-badcfg", std::process::id()));
    let config = GatewayConfig::new(Domain::with_dir(DOMAIN, &dir).unwrap(), Config::new().set("mode", "\"bogus\""));
    let err = Gateway::start(config).expect_err("invalid Zenoh configuration");
    assert!(err.to_string().contains("mode"), "{err}");
    let _ = std::fs::remove_dir_all(&dir);
}

// What the gateway has written about the outside, once it satisfies `f`.
fn outside(dir: &std::path::Path, what: &str, f: impl Fn(&GraphSnapshot) -> bool) -> GraphSnapshot {
    eventually(what, || GraphSnapshot::read(dir).unwrap().filter(|g| f(g)))
}

fn external_entity(f: &Fixture, kind: EntityKind, entity_id: u32, endpoint: Option<(&str, &str)>) -> Entity {
    Entity {
        domain_id: DOMAIN,
        zid: f.ext.zid(),
        node_id: 0,
        entity_id,
        kind,
        enclave: "/".into(),
        namespace: "/ros".into(),
        node_name: "outsider".into(),
        endpoint: endpoint.map(|(name, ros_type)| Endpoint {
            name: name.into(),
            ros_type: ros_type.into(),
            type_hash: TypeHash([3; 32]),
            qos: Qos::default(),
            backends: vec![],
        }),
    }
}

#[test]
fn what_exists_outside_is_kept_in_a_file_for_the_tools() {
    let mut f = Fixture::new();
    // The file is there from the start, even with nothing outside.
    let empty = outside(&f.dir, "the first snapshot", |_| true);
    assert_eq!((empty.daemon_pid, empty.host.as_str()), (std::process::id(), "machine_a"));
    assert!(empty.entries.is_empty(), "{empty:?}");

    // Local components are not "outside".
    let mut c = f.component("/", "local");
    let _out = c.connect_out::<Text>("/local_topic").unwrap();
    f.wait_stats("the local endpoint", |s| s.endpoints == 1);
    f.settle();
    assert!(GraphSnapshot::read(&f.dir).unwrap().unwrap().entries.is_empty());

    // A ROS 2 process appears: a node with a publisher, a subscription, a service and a client.
    let service = "example_interfaces/srv/AddTwoInts";
    let entities = [
        external_entity(&f, EntityKind::Node, 0, None),
        external_entity(&f, EntityKind::Publisher, 1, Some(("/from_ros", TEXT))),
        external_entity(&f, EntityKind::Subscription, 2, Some(("/local_topic", TEXT))),
        external_entity(&f, EntityKind::ServiceServer, 3, Some(("/ros/add", service))),
        external_entity(&f, EntityKind::ServiceClient, 4, Some(("/other/add", service))),
    ];
    let tokens: Vec<Token> = entities.iter().map(|e| f.ext.declare_token(&e.token().unwrap()).unwrap()).collect();
    let seen = outside(&f.dir, "the five entities", |g| g.entries.len() == 5);
    let mut expected: Vec<GraphEntry> = [
        (GraphKind::Node, "", ""),
        (GraphKind::Publisher, "/from_ros", TEXT),
        (GraphKind::Subscription, "/local_topic", TEXT),
        (GraphKind::ServiceServer, "/ros/add", service),
        (GraphKind::ServiceClient, "/other/add", service),
    ]
    .into_iter()
    .map(|(kind, name, ros_type)| GraphEntry {
        kind,
        // A ROS 2 node does not say which machine it is on.
        host: String::new(),
        session: f.ext.zid(),
        node: "/ros/outsider".into(),
        name: name.into(),
        ros_type: ros_type.into(),
    })
    .collect();
    expected.sort();
    assert_eq!(seen.entries, expected);
    assert!(seen.entries.iter().all(|e| !e.is_crom()));

    // What goes away outside goes away from the file.
    drop(tokens);
    outside(&f.dir, "the entities to leave", |g| g.entries.is_empty());
    assert_eq!(f.stats().errors, 0);

    // Without a gateway nobody keeps the file true: it is removed.
    f.gateway = None;
    assert_eq!(GraphSnapshot::read(&f.dir).unwrap(), None);
}

#[test]
fn gateways_tell_each_other_which_machine_they_are() {
    let a = Fixture::new();
    // A second CROM system, as on another machine: its own shared memory and its own gateway.
    let dir_b = PathBuf::from(format!("{}-b", a.dir.display()));
    let _ = std::fs::remove_dir_all(&dir_b);
    let domain_b = Domain::with_dir(DOMAIN, &dir_b).unwrap();
    let mut config = GatewayConfig::new(domain_b.clone(), Config::connecting_peer(&a.endpoint));
    config.scan_period = Duration::from_millis(10);
    config.host = Some("robot-b".into());
    let gateway_b = Gateway::start(config).unwrap();

    let mut on_a = a.component("/", "planner");
    let _plan = on_a.connect_out::<Text>("/plan").unwrap();
    let mut on_b =
        Component::builder("driver").namespace("/base").domain(domain_b).interfaces(interfaces()).build().unwrap();
    let mut plan_in = on_b.connect_in::<Text>("/plan").unwrap();
    let _odom = on_b.connect_out::<Text>("/odom").unwrap();

    // Machine A sees the component of B, and knows where it runs.
    let extra = usize::from(described());
    let seen_a = outside(&a.dir, "B's component from A", |g| g.entries.len() == 3 + extra);
    assert_eq!(seen_a.host, "machine_a");
    for e in &seen_a.entries {
        assert_eq!(
            (e.host.as_str(), e.node.as_str(), e.session.as_str()),
            ("robot-b", "/base/driver", gateway_b.zid())
        );
        assert!(e.is_crom());
    }
    let mut kinds: Vec<(GraphKind, &str)> = seen_a.entries.iter().map(|e| (e.kind, e.name.as_str())).collect();
    kinds.sort();
    let mut expected = vec![(GraphKind::Node, ""), (GraphKind::Publisher, "/odom"), (GraphKind::Subscription, "/plan")];
    if described() {
        expected.push((GraphKind::ServiceServer, "/base/driver/get_type_description"));
    }
    assert_eq!(kinds, expected);

    // And B sees the component of A.
    // The gateway of A knows only the types of the tests: it describes nothing, and offers
    // no get_type_description.
    let seen_b = outside(&dir_b, "A's component from B", |g| g.entries.len() == 2);
    assert_eq!(seen_b.host, "robot-b");
    assert!(seen_b.entries.iter().all(|e| e.host == "machine_a" && e.node == "/planner"), "{seen_b:?}");

    // The data crosses between the two systems too.
    let mut plan = _plan;
    let got = eventually("data from the other machine", || {
        plan.set(&Text("go".into())).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        plan_in.get().unwrap().cloned()
    });
    assert_eq!(got.0, "go");

    // B stops: A forgets its components, and B's file goes with its gateway.
    drop(gateway_b);
    outside(&a.dir, "B to leave A's view", |g| g.entries.is_empty());
    assert_eq!(GraphSnapshot::read(&dir_b).unwrap(), None);
    drop((plan_in, _odom, on_b));
    let _ = std::fs::remove_dir_all(&dir_b);
}

// What a ROS 2 publisher that keeps its messages does: announces itself as one, and
// answers with what it keeps to whoever asks under `<key>/@adv`.
fn latched_publisher(
    f: &Fixture,
    topic: &str,
    kept: Vec<(String, Attachment)>,
) -> (Token, crom_zenoh::session::Queryable, Arc<std::sync::atomic::AtomicUsize>) {
    let hash = hash_of(TEXT);
    let key = topic_key(DOMAIN, topic, TEXT, &hash, None).unwrap();
    let entity = Entity {
        domain_id: DOMAIN,
        zid: f.ext.zid(),
        node_id: 0,
        entity_id: 7,
        kind: EntityKind::Publisher,
        enclave: "/".into(),
        namespace: "/".into(),
        node_name: "external".into(),
        endpoint: Some(Endpoint {
            name: topic.into(),
            ros_type: TEXT.into(),
            type_hash: hash,
            qos: Qos { durability: Durability::TransientLocal, ..Qos::default() },
            backends: vec![],
        }),
    };
    let asked = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let (count, answer_on) = (asked.clone(), key.clone());
    let queryable = f
        .ext
        .declare_queryable(&format!("{key}/@adv/pub/{}/7/_", f.ext.zid()), move |query| {
            count.fetch_add(1, Ordering::SeqCst);
            if let Some(query) = query.keep() {
                for (text, attachment) in &kept {
                    let _ = query.reply(&answer_on, &encode_text(text), Some(&attachment.encode()));
                }
            }
        })
        .unwrap();
    let token = f.ext.declare_token(&entity.token().unwrap()).unwrap();
    (token, queryable, asked)
}

#[test]
fn a_reader_that_wants_the_past_gets_what_was_published_outside_before_it_arrived() {
    let f = Fixture::new();
    let stamp = |sequence| Attachment { sequence, timestamp_ns: 1_000 + sequence, gid: [9; 16], check: None };
    let kept = vec![("first".to_string(), stamp(1)), ("second".to_string(), stamp(2))];
    let (_token, _queryable, asked) = latched_publisher(&f, "/latched", kept);
    // The publisher was there, with its messages, long before anybody read here.
    eventually("the publisher to be seen", || {
        f.graph.lock().unwrap().values().any(|e| e.kind == EntityKind::Publisher).then_some(())
    });
    f.settle();
    assert_eq!(asked.load(Ordering::SeqCst), 0, "nobody reads: nothing is asked");

    // A reader that does not want the past: nothing is asked for it.
    let mut c = f.component("/", "listener");
    let mut plain = c.connect_in::<Text>("/latched").unwrap();
    f.wait_stats("the inbound bridge", |s| s.inbound == 1);
    f.settle();
    assert_eq!((asked.load(Ordering::SeqCst), plain.get().unwrap()), (0, None));

    // One that does: the publisher is asked, once, and every message it kept arrives, in order.
    let latched = Options { transient_local: true, depth: 5, ..Options::default() };
    let mut input = c.connect_in_with::<Text>("/latched", latched).unwrap();
    let mut got = Vec::new();
    eventually("the past", || {
        input.drain(|text, info| got.push((text.0.clone(), info.stamp.nanoseconds()))).unwrap();
        (got.len() >= 2).then_some(())
    });
    assert_eq!(got, [("first".to_string(), 1_001), ("second".to_string(), 1_002)]);
    f.settle();
    assert_eq!(asked.load(Ordering::SeqCst), 1, "asked once, not at every scan");
    assert_eq!(f.stats().errors, 0);

    // What it publishes from now on arrives as always; a message that comes twice (it
    // was in the past that was asked for, and is sent again) is written once.
    let key = topic_key(DOMAIN, "/latched", TEXT, &hash_of(TEXT), None).unwrap();
    let publisher = f.ext.declare_publisher(&key).unwrap();
    let before = f.stats().forwarded_in;
    publisher.put(&encode_text("second"), Some(&stamp(2).encode())).unwrap();
    publisher.put(&encode_text("third"), Some(&stamp(3).encode())).unwrap();
    let mut more = Vec::new();
    eventually("the new message", || {
        input.drain(|text, _| more.push(text.0.clone())).unwrap();
        (!more.is_empty()).then_some(())
    });
    assert_eq!(more, ["third"]);
    assert_eq!(f.stats().forwarded_in, before + 1);

    // A reader that arrives even later finds the past in shared memory.
    let mut late = c.connect_in_with::<Text>("/latched", latched).unwrap();
    let mut found = Vec::new();
    late.drain(|text, _| found.push(text.0.clone())).unwrap();
    assert_eq!(found, ["first", "second", "third"]);
}

// A `rosgraph_msgs/msg/Clock`, little endian.
fn clock_message(sec: i32, nanosec: u32) -> Vec<u8> {
    let mut message = vec![0, 1, 0, 0];
    message.extend_from_slice(&sec.to_le_bytes());
    message.extend_from_slice(&nanosec.to_le_bytes());
    message
}

#[test]
fn pinned_to_sim_the_clock_of_the_domain_is_what_clock_says() {
    use crom_shm::{ClockReader, ClockSource};
    let mut f = Fixture::with_clock(true);
    let clock = ClockReader::open(&f.dir).unwrap();
    // Until somebody says what time it is, it is zero and it stands still, as in ROS 2.
    assert_eq!((clock.state().source, clock.now_ns()), (ClockSource::Simulation, 0));
    let key = format!("{DOMAIN}/clock/rosgraph_msgs::msg::dds_::Clock_/RIHS01_00");
    let simulator = f.ext.declare_publisher(&key).unwrap();
    // The first samples may leave before the peers are connected: repeat until one lands.
    eventually("the first tick", || {
        simulator.put(&clock_message(100, 5), None).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        (clock.now_ns() == 100_000_000_005).then_some(())
    });
    let epoch = clock.state().epoch;
    std::thread::sleep(Duration::from_millis(30));
    assert_eq!(clock.now_ns(), 100_000_000_005, "between two ticks time does not advance");
    simulator.put(&clock_message(100, 20_000_000), None).unwrap();
    eventually("the second tick", || (clock.now_ns() == 100_020_000_000).then_some(()));
    assert_eq!(clock.state().epoch, epoch, "time that passes is not a reset");

    // What is not the time is not taken for it: a message cut short, nanoseconds that
    // are not, another topic under the same name, another type on the same topic.
    simulator.put(&clock_message(200, 0)[..9], None).unwrap();
    simulator.put(&clock_message(200, 1_000_000_000), None).unwrap();
    simulator.put(&[], None).unwrap();
    let other_topic = format!("{DOMAIN}/clock/skew/rosgraph_msgs::msg::dds_::Clock_/RIHS01_00");
    f.ext.declare_publisher(&other_topic).unwrap().put(&clock_message(300, 0), None).unwrap();
    let other_type = format!("{DOMAIN}/clock/std_msgs::msg::dds_::Header_/RIHS01_00");
    f.ext.declare_publisher(&other_type).unwrap().put(&clock_message(400, 0), None).unwrap();
    // Big endian is a way of saying it too.
    let mut big = vec![0, 0, 0, 0];
    big.extend_from_slice(&100i32.to_be_bytes());
    big.extend_from_slice(&30_000_000u32.to_be_bytes());
    simulator.put(&big, None).unwrap();
    eventually("the tick after the noise", || (clock.now_ns() == 100_030_000_000).then_some(()));
    assert_eq!(clock.state().epoch, epoch);

    // What arrives from outside is stamped with the time of the domain when it arrived:
    // the clock of whoever sent it is another one.
    let mut c = f.component("/", "listener");
    let mut input = c.connect_in_with::<Text>("/chatter", Options::with_capacity(64)).unwrap();
    f.wait_stats("the inbound bridge", |s| s.inbound == 1);
    let publisher =
        f.ext.declare_publisher(&topic_key(DOMAIN, "/chatter", TEXT, &hash_of(TEXT), None).unwrap()).unwrap();
    let stamped = Attachment { sequence: 1, timestamp_ns: 1_796_000_000_000_000_000, gid: [7; 16], check: None };
    eventually("an external sample", || {
        publisher.put(&encode_text("from outside"), Some(&stamped.encode())).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        input.get().unwrap().cloned()
    });
    assert_eq!(input.info().unwrap().stamp.nanoseconds(), 100_030_000_000);
    // And what a component publishes, with it too.
    let mut out = c.connect_out::<Text>("/said").unwrap();
    let mut back = c.connect_in::<Text>("/said").unwrap();
    out.set(&Text("now".into())).unwrap();
    back.get().unwrap();
    assert_eq!(back.info().unwrap().stamp.nanoseconds(), 100_030_000_000);

    // The simulator starts again: time goes back, and everybody is told it was reset.
    simulator.put(&clock_message(1, 0), None).unwrap();
    eventually("the reset", || (clock.now_ns() == 1_000_000_000).then_some(()));
    assert_eq!(clock.state().epoch, epoch + 1);

    // The gateway leaves: the clock is the one of the system again.
    f.gateway.take();
    assert_eq!(clock.state().source, ClockSource::System);
    assert!(clock.now_ns() > 1_700_000_000_000_000_000);
}

#[test]
fn between_two_messages_of_a_steady_clock_time_goes_on_and_a_pause_stops_it() {
    use crom_shm::{ClockReader, ClockSource};
    let f = Fixture::with_clock(true);
    let clock = ClockReader::open(&f.dir).unwrap();
    let key = format!("{DOMAIN}/clock/rosgraph_msgs::msg::dds_::Clock_/RIHS01_00");
    let simulator = f.ext.declare_publisher(&key).unwrap();
    // A steady stream is what the clock goes on between messages for (D-148): this thread,
    // the simulator, sends one in real time where permitted; a loaded machine makes the stream
    // of a thread without it uneven, and then time does not go on between ticks (16.18).
    let rt = crom_shm::rt::RealTime::enter(20, None).ok();
    // A simulator in real time from 50 s on, a message every 2 ms; from 400 ms on, only
    // one in sixteen arrives (the others are lost on the way).
    let started = Instant::now();
    let said = |elapsed: Duration| 50_000_000_000 + elapsed.as_nanos() as i64;
    let tick = |at: Duration| {
        simulator.put(&clock_message((said(at) / 1_000_000_000) as i32, (said(at) % 1_000_000_000) as u32), None)
    };
    let (mut sent, mut away, mut epoch) = (0u32, Vec::new(), None);
    while started.elapsed() < Duration::from_millis(1200) {
        let elapsed = started.elapsed();
        sent += 1;
        if elapsed < Duration::from_millis(400) || sent % 16 == 0 {
            tick(elapsed).unwrap();
        }
        std::thread::sleep(Duration::from_millis(2));
        if elapsed > Duration::from_millis(600) {
            // With 32 ms between messages, the clock is still where the simulator is.
            epoch.get_or_insert(clock.state().epoch);
            away.push((clock.now_ns() - said(started.elapsed())).abs());
        }
    }
    assert_eq!(clock.state().source, ClockSource::Simulation);
    if rt.is_some() {
        assert!(clock.state().pace > 0.5, "the clock does not go on by itself: pace {}", clock.state().pace);
        // Half of the looks, whatever a busy machine does to some: a clock that stood still
        // between messages would be 16 ms away.
        away.sort_unstable();
        let median = away[away.len() / 2];
        assert!(median < 5_000_000, "{median} ns away from the simulator between two messages");
    }

    // The simulator pauses: the clock stops within the horizon, a little ahead at most.
    let paused = said(started.elapsed());
    std::thread::sleep(Duration::from_millis(300));
    let stopped = clock.now_ns();
    assert_eq!(clock.state().pace, 0.0);
    assert!((0..=120_000_000).contains(&(stopped - paused)), "{} ns past the pause", stopped - paused);
    std::thread::sleep(Duration::from_millis(100));
    assert_eq!(clock.now_ns(), stopped, "a paused clock moved");

    // It goes on from where it paused: the clock is never taken back, and that is no reset.
    let resumed = Instant::now();
    let mut last = stopped;
    while resumed.elapsed() < Duration::from_millis(700) {
        let now = paused + resumed.elapsed().as_nanos() as i64;
        simulator.put(&clock_message((now / 1_000_000_000) as i32, (now % 1_000_000_000) as u32), None).unwrap();
        std::thread::sleep(Duration::from_millis(2));
        let shown = clock.now_ns();
        assert!(shown >= last, "time went back: {shown} after {last}");
        last = shown;
    }
    eventually("the clock to be with the simulator again", || {
        let now = paused + resumed.elapsed().as_nanos() as i64;
        simulator.put(&clock_message((now / 1_000_000_000) as i32, (now % 1_000_000_000) as u32), None).unwrap();
        std::thread::sleep(Duration::from_millis(2));
        let now = paused + resumed.elapsed().as_nanos() as i64;
        ((clock.now_ns() - now).abs() < 10_000_000).then_some(())
    });
    assert_eq!(Some(clock.state().epoch), epoch, "a pause was taken for a reset");
}

#[test]
fn a_clock_with_another_source_is_not_taken_over() {
    use crom_shm::{ClockReader, ClockSource, ClockWriter};
    let dir = PathBuf::from(format!("/dev/shm/cromd-test-{}-clock-taken", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let domain = Domain::with_dir(DOMAIN, &dir).unwrap();
    domain.ensure_private().unwrap();
    // A recording is being played with its clock.
    let player = ClockWriter::claim(&dir, ClockSource::Replay, 5_000, 1.0).unwrap().unwrap();
    // The port is free when we ask, but another test may take it before the gateway listens
    // on it: another one then.
    let gateway = (0..10)
        .find_map(|_| {
            let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
            let mut config =
                GatewayConfig::new(domain.clone(), Config::listening_peer(&format!("tcp/127.0.0.1:{port}")));
            config.clock = ClockPolicy::Sim;
            config.scan_period = Duration::from_millis(10);
            Gateway::start(config).ok()
        })
        .expect("the gateway starts all the same");
    let said = || std::fs::read_to_string(domain.daemon_clock()).unwrap_or_default();
    eventually("it says why", || said().contains("another source drives the clock").then_some(()));
    assert_eq!(ClockReader::open(&dir).unwrap().state().source, ClockSource::Replay, "it is left as it was");
    // Once the recording is over, the clock is free and it follows /clock.
    drop(player);
    eventually("the clock, once free", || {
        (ClockReader::open(&dir).unwrap().state().source == ClockSource::Simulation).then_some(())
    });
    drop(gateway);
    assert_eq!(ClockReader::open(&dir).unwrap().state().source, ClockSource::System);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn the_clock_follows_clock_while_a_node_publishes_it_unless_pinned() {
    use crom_shm::{ClockReader, ClockSource};
    let f = Fixture::new();
    let clock = ClockReader::open(&f.dir).unwrap();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    let said = || std::fs::read_to_string(domain.daemon_clock()).unwrap_or_default();
    // Nobody publishes /clock: the system's, and it says so.
    eventually("the first word", || said().contains("the system's, until a node publishes /clock").then_some(()));
    assert_eq!(clock.state().source, ClockSource::System);

    // A simulator appears: its /clock is the time of the domain, with nothing to configure.
    let simulator = external_entity(&f, EntityKind::Publisher, 7, Some(("/clock", "rosgraph_msgs/msg/Clock")));
    let token = f.ext.declare_token(&simulator.token().unwrap()).unwrap();
    eventually("following /clock", || (clock.state().source == ClockSource::Simulation).then_some(()));
    // The shared clock changes a moment before the daemon says why.
    eventually("auto: follows /clock, from /ros/outsider", || {
        said().contains("auto: follows /clock, from /ros/outsider").then_some(())
    });
    let key = format!("{DOMAIN}/clock/rosgraph_msgs::msg::dds_::Clock_/RIHS01_00");
    let ticks = f.ext.declare_publisher(&key).unwrap();
    eventually("its time", || {
        ticks.put(&clock_message(42, 0), None).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        (clock.now_ns() == 42_000_000_000).then_some(())
    });
    // Something else on /clock, or /clock of another type, is no simulator.
    let wrong = external_entity(&f, EntityKind::Publisher, 8, Some(("/clock", "std_msgs/msg/Header")));
    let _wrong = f.ext.declare_token(&wrong.token().unwrap()).unwrap();

    // Pinned to the system's while it still publishes: ignored, and said.
    std::fs::write(domain.daemon_clock_pin(), "system\n").unwrap();
    eventually("pinned", || (clock.state().source == ClockSource::System).then_some(()));
    // The shared clock changes a moment before the daemon says why.
    eventually("/clock, from /ros/outsider is ignored", || {
        said().contains("/clock, from /ros/outsider is ignored").then_some(())
    });
    std::fs::remove_file(domain.daemon_clock_pin()).unwrap();
    eventually("following again", || (clock.state().source == ClockSource::Simulation).then_some(()));

    // The simulator goes: a moment later (what comes and goes while the graph is
    // discovered is not a change), the system's again.
    drop(token);
    std::thread::sleep(Duration::from_millis(500));
    assert_eq!(clock.state().source, ClockSource::Simulation, "not at once");
    eventually("the system's again", || (clock.state().source == ClockSource::System).then_some(()));

    // Pinned to /clock with nobody publishing it: it stands still, waiting.
    std::fs::write(domain.daemon_clock_pin(), "sim\n").unwrap();
    eventually("waiting for /clock", || (clock.state().source == ClockSource::Simulation).then_some(()));
    // The shared clock changes a moment before the daemon says why.
    eventually("stands still until a node publishes it", || {
        said().contains("stands still until a node publishes it").then_some(())
    });
}

#[test]
fn a_pin_lasts_as_long_as_the_daemon() {
    let mut f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    std::fs::write(domain.daemon_clock_pin(), "system\n").unwrap();
    f.gateway.take();
    assert!(!domain.daemon_clock_pin().exists(), "gone with its daemon");
    assert!(!domain.daemon_clock().exists());
    // And a daemon that starts finds none left by another (that one wrote it before).
    std::fs::write(domain.daemon_clock_pin(), "sim\n").unwrap();
    let before = std::time::SystemTime::now() - Duration::from_secs(1);
    std::fs::File::options().write(true).open(domain.daemon_clock_pin()).unwrap().set_modified(before).unwrap();
    let mut config = GatewayConfig::new(domain.clone(), Config::listening_peer("tcp/127.0.0.1:0"));
    config.scan_period = Duration::from_millis(10);
    // Other tests of this process start processes: one may hold a copy of the lock of the
    // gateway just dropped for the moment between its fork and its exec.
    let _gateway = eventually("the domain free", || Gateway::start(config.clone()).ok());
    assert!(!domain.daemon_clock_pin().exists());
}

// A message with a header and a text.
#[derive(Debug, Clone, PartialEq)]
struct Stamped {
    sec: i32,
    nanosec: u32,
    data: String,
}

impl Message for Stamped {
    const TYPE: &'static str = STAMPED;

    fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
        out.extend_from_slice(&crom::cdr::HEADER_LE);
        out.extend_from_slice(&self.sec.to_le_bytes());
        out.extend_from_slice(&self.nanosec.to_le_bytes());
        out.extend_from_slice(&2u32.to_le_bytes());
        out.extend_from_slice(b"f\0\0\0");
        out.extend_from_slice(&(self.data.len() as u32 + 1).to_le_bytes());
        out.extend_from_slice(self.data.as_bytes());
        out.push(0);
        Ok(())
    }

    fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
        let word = |at: usize| bytes.get(at..at + 4).map(|b| [b[0], b[1], b[2], b[3]]);
        let (Some(sec), Some(nanosec), Some(len)) = (word(4), word(8), word(20)) else {
            return Err(MessageError("truncated".into()));
        };
        let len = u32::from_le_bytes(len) as usize;
        // After the frame ("f" and padding): the length of the text, then the text.
        let data = bytes.get(24..24 + len.saturating_sub(1)).ok_or(MessageError("truncated".into()))?;
        Ok(Stamped {
            sec: i32::from_le_bytes(sec),
            nanosec: u32::from_le_bytes(nanosec),
            data: String::from_utf8_lossy(data).into_owned(),
        })
    }
}

fn ns(stamp: &Stamped) -> i64 {
    i64::from(stamp.sec) * 1_000_000_000 + i64::from(stamp.nanosec)
}

fn wall() -> i64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos() as i64
}

#[test]
fn what_comes_from_a_clock_that_is_off_is_moved_to_the_clock_of_this_machine() {
    let f = Fixture::new();
    let mut c = f.component("/", "listener");
    // The scans and the transforms of one base, a node of a synchronized machine, and a node
    // of the base on simulated time.
    let topics = ["/scan", "/synced", "/simulated", "/scan_tf"];
    let mut inputs: Vec<_> =
        topics.iter().map(|t| c.connect_in_with::<Stamped>(t, Options::with_capacity(128)).unwrap()).collect();
    f.wait_stats("the four bridges", |s| s.inbound == 4);
    let key = |t: &str| topic_key(DOMAIN, t, STAMPED, &hash_of(STAMPED), None).unwrap();
    let publishers: Vec<_> = topics.iter().map(|t| f.ext.declare_publisher(&key(t)).unwrap()).collect();
    const BEHIND: i64 = 1_500_000_000;
    // The base of a robot whose clock is 1.5 s behind, stamping its scans 10 ms before
    // sending them; a node of a synchronized machine; a node on simulated time.
    let sent = |i: usize, now: i64| match i {
        1 => now,
        _ => now - BEHIND,
    };
    let header = |i: usize, k: i64, sent: i64| match i {
        2 => 100_000_000_000 + k * 50_000_000,
        3 => sent - 7_000_000,
        _ => sent - 10_000_000,
    };
    let mut last = [0i64; 4];
    for k in 0..40 {
        for (i, publisher) in publishers.iter().enumerate() {
            let now = wall();
            let s = sent(i, now);
            let h = header(i, k, s);
            last[i] = h;
            let msg =
                Stamped { sec: (h / 1_000_000_000) as i32, nanosec: (h % 1_000_000_000) as u32, data: format!("{k}") };
            let mut bytes = Vec::new();
            msg.encode(&mut bytes).unwrap();
            let attachment = Attachment { sequence: k + 1, timestamp_ns: s, gid: [i as u8 + 1; 16], check: None };
            publisher.put(&bytes, Some(&attachment.encode())).unwrap();
        }
        std::thread::sleep(Duration::from_millis(40));
    }
    let latest = |input: &mut crom::In<Stamped>| {
        eventually("the last one", || input.get().unwrap().filter(|m| m.data == "39").cloned())
    };
    let (scan, synced, simulated) = (latest(&mut inputs[0]), latest(&mut inputs[1]), latest(&mut inputs[2]));
    let transform = latest(&mut inputs[3]);
    let now = wall();
    // Behind: its header, and the time it is stamped with, are of this clock.
    assert!((now - ns(&scan)).abs() < 500_000_000, "moved to now: {} ms off", (now - ns(&scan)) / 1_000_000);
    assert!((ns(&scan) - (last[0] + BEHIND)).abs() < 50_000_000, "by how far the clock is");
    for input in &inputs {
        let age = input.age().unwrap();
        assert!(age < Duration::from_millis(500), "every sample stamped when it was sent, here: {age:?}");
    }
    // A scan and a transform of the same machine: moved by exactly the same, so that they are
    // as far apart here as they were there, to the nanosecond.
    assert_eq!(ns(&transform) - ns(&scan), last[3] - last[0]);
    // Synchronized, or on another clock: the headers as they were sent.
    assert_eq!(ns(&synced), last[1]);
    assert_eq!(ns(&simulated), last[2]);

    // A stamp at zero means "the latest": it stays so.
    let zero = Stamped { sec: 0, nanosec: 0, data: "zero".into() };
    let mut bytes = Vec::new();
    zero.encode(&mut bytes).unwrap();
    let attachment = Attachment { sequence: 100, timestamp_ns: wall() - BEHIND, gid: [1; 16], check: None };
    publishers[0].put(&bytes, Some(&attachment.encode())).unwrap();
    let got = eventually("the zero", || inputs[0].get().unwrap().filter(|m| m.data == "zero").cloned());
    assert_eq!((got.sec, got.nanosec), (0, 0));

    // What the daemon says of the clocks outside, for crom clock.
    let status = Domain::with_dir(DOMAIN, &f.dir).unwrap().daemon_clock();
    let report = eventually("the clocks outside said", || {
        let report = crom::daemon_state::ClockReport::decode(&std::fs::read_to_string(&status).ok()?)?;
        report.outside.iter().any(|o| o.starts_with("a clock 15")).then_some(report)
    });
    let said = format!("{report:?}");
    // Two clocks outside: the base's (its scans, its transforms, its node on simulated time)
    // and the synchronized machine's.
    let clocks: Vec<&str> = report.outside.iter().map(String::as_str).collect();
    assert_eq!(clocks.len(), 2, "{said}");
    let base = clocks.iter().find(|l| l.contains("/scan")).unwrap();
    assert!(base.contains("ms behind, the stamps of its headers are moved (not those on another clock)"), "{said}");
    assert!(base.ends_with(": /scan, /scan_tf, /simulated"), "{said}");
    let other = clocks.iter().find(|l| l.contains("/synced")).unwrap();
    assert!(!other.contains("moved") && other.ends_with(": /synced"), "{said}");
    assert_eq!(f.stats().errors, 0);
}

#[test]
fn a_definition_that_could_not_be_read_is_read_again_later() {
    // The definitions are not there when the first samples come: being installed.
    let share = std::env::temp_dir().join(format!("cromd-test-late-share-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&share);
    std::fs::create_dir_all(&share).unwrap();
    let f = Fixture::start(false, share.clone());
    let mut c = f.component("/", "listener");
    let mut input = c.connect_in_with::<Stamped>("/scan", Options::with_capacity(128)).unwrap();
    f.wait_stats("the bridge", |s| s.inbound == 1);
    let key = topic_key(DOMAIN, "/scan", STAMPED, &hash_of(STAMPED), None).unwrap();
    let publisher = f.ext.declare_publisher(&key).unwrap();
    const BEHIND: i64 = 1_500_000_000;
    let mut k = 0i64;
    // Sends from a clock 1.5 s behind, headers 10 ms before sending, for `seconds`; the last
    // sample as it arrived, and its header as it was sent.
    let mut send = |seconds: f64| {
        let until = Instant::now() + Duration::from_secs_f64(seconds);
        let mut header = 0;
        while Instant::now() < until {
            k += 1;
            let sent = wall() - BEHIND;
            header = sent - 10_000_000;
            let msg = Stamped {
                sec: (header / 1_000_000_000) as i32,
                nanosec: (header % 1_000_000_000) as u32,
                data: format!("{k}"),
            };
            let mut bytes = Vec::new();
            msg.encode(&mut bytes).unwrap();
            let attachment = Attachment { sequence: k, timestamp_ns: sent, gid: [9; 16], check: None };
            publisher.put(&bytes, Some(&attachment.encode())).unwrap();
            std::thread::sleep(Duration::from_millis(40));
        }
        let last = format!("{k}");
        (eventually("the last one", || input.get().unwrap().filter(|m| m.data == last).cloned()), header)
    };
    let (unmoved, header) = send(1.5);
    assert_eq!(ns(&unmoved), header, "without its definition, the header cannot be found: as sent");

    // Installed now: within the retry, the headers are moved.
    let at = share.join("test_msgs/msg");
    std::fs::create_dir_all(&at).unwrap();
    std::fs::create_dir_all(share.join("std_msgs/msg")).unwrap();
    std::fs::create_dir_all(share.join("builtin_interfaces/msg")).unwrap();
    for (name, text) in HEADER_TYPES {
        let mut parts = name.split('/');
        let (package, kind, file) = (parts.next().unwrap(), parts.next().unwrap(), parts.next().unwrap());
        std::fs::write(share.join(package).join(kind).join(format!("{file}.{kind}")), text).unwrap();
    }
    let (moved, header) = send(7.0);
    assert!(
        (ns(&moved) - (header + BEHIND)).abs() < 50_000_000,
        "moved to this clock: {} ms",
        (ns(&moved) - header) / 1_000_000
    );
    let _ = std::fs::remove_dir_all(&share);
}

#[test]
fn a_local_output_is_neither_announced_nor_sent() {
    let f = Fixture::new();
    let mut c = f.component("/", "controller");
    let mut kept = c.connect_out_with::<Text>("/cmd_vel", Options::default().local()).unwrap();
    let mut seen = c.connect_out::<Text>("/odom").unwrap();
    // The other one is announced: the local one is not, now or later.
    eventually("/odom on the graph", || find(&f.gateway_entities(), EntityKind::Publisher, "/odom").map(|_| ()));
    f.settle();
    assert!(find(&f.gateway_entities(), EntityKind::Publisher, "/cmd_vel").is_none());
    // A subscriber outside asks for it: nothing is sent.
    let (_token, _sub, rx) = f.external_subscriber("/cmd_vel", TEXT);
    for i in 0..20 {
        kept.set(&Text(format!("stop {i}"))).unwrap();
        seen.set(&Text(format!("odom {i}"))).unwrap();
    }
    f.settle();
    assert_eq!(rx.recv_timeout(QUIET), Err(RecvTimeoutError::Timeout));
    assert_eq!(f.stats().outbound, 0);
    // On this machine it is a topic like any other.
    let mut reader = c.connect_in::<Text>("/cmd_vel").unwrap();
    kept.set(&Text("here".into())).unwrap();
    assert_eq!(reader.get().unwrap(), Some(&Text("here".into())));
}

#[test]
fn a_local_input_is_not_fed_from_outside_even_beside_one_that_is() {
    let f = Fixture::new();
    let mut c = f.component("/", "base");
    let mut kept = c.connect_in_with::<Text>("/cmd_vel", Options::with_capacity(64).local()).unwrap();
    f.settle();
    assert_eq!(f.stats().inbound, 0, "only a local reader: nothing comes in");
    assert!(find(&f.gateway_entities(), EntityKind::Subscription, "/cmd_vel").is_none());
    // Another reader of the topic that is not local: the bridge comes, the local one ignores it.
    let mut open = c.connect_in_with::<Text>("/cmd_vel", Options::with_capacity(64)).unwrap();
    f.wait_stats("the inbound bridge", |s| s.inbound == 1);
    let publisher =
        f.ext.declare_publisher(&topic_key(DOMAIN, "/cmd_vel", TEXT, &hash_of(TEXT), None).unwrap()).unwrap();
    eventually("the open reader to get it", || {
        publisher.put(&encode_text("from outside"), Some(&attached())).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        open.get().unwrap().cloned()
    });
    assert_eq!(kept.get().unwrap(), None, "the local reader never sees what came from outside");
    assert!(!kept.has_writer());
    // What is written here reaches both.
    let mut writer = c.connect_out_with::<Text>("/cmd_vel", Options::default().local()).unwrap();
    writer.set(&Text("here".into())).unwrap();
    assert_eq!(kept.get().unwrap(), Some(&Text("here".into())));
}

#[test]
fn only_what_the_machine_exports_leaves_and_only_what_it_imports_enters() {
    let policy = cromd::policy::Policy {
        export: Some(vec!["/odom".into(), "/map*".into()]),
        import: Some(vec!["/goal_pose".into()]),
    };
    let f = Fixture::with_policy(false, share_dir(), policy);
    let mut c = f.component("/", "robot");
    let _odom = c.connect_out::<Text>("/odom").unwrap();
    let _map = c.connect_out::<Text>("/map_updates").unwrap();
    let _cmd = c.connect_out::<Text>("/cmd_vel").unwrap();
    let _goal = c.connect_in::<Text>("/goal_pose").unwrap();
    let _scan = c.connect_in::<Text>("/scan").unwrap();
    eventually("what is exported and imported, on the graph", || {
        let e = f.gateway_entities();
        (find(&e, EntityKind::Publisher, "/odom").is_some()
            && find(&e, EntityKind::Publisher, "/map_updates").is_some()
            && find(&e, EntityKind::Subscription, "/goal_pose").is_some())
        .then_some(())
    });
    f.settle();
    let e = f.gateway_entities();
    assert!(find(&e, EntityKind::Publisher, "/cmd_vel").is_none(), "not exported");
    assert!(find(&e, EntityKind::Subscription, "/scan").is_none(), "not imported");
    assert_eq!(f.stats().inbound, 1, "a bridge for /goal_pose only");
    let said = std::fs::read_to_string(Domain::with_dir(DOMAIN, &f.dir).unwrap().daemon_network()).unwrap_or_default();
    let n = crom::daemon_state::NetworkStatus::decode(&said).expect("what it says of the network");
    assert_eq!(n.policy.export, Some(vec!["/odom".to_string(), "/map*".to_string()]), "{said}");
    assert_eq!(n.policy.import, Some(vec!["/goal_pose".to_string()]), "{said}");
}

// A step of the physics of the worlds below.
const PHYSICS: i64 = 5_000_000;

// A world of Gazebo as the gateway sees it: the service that stops it and runs it, and its
// `/clock`, published all the time (also when it stands still, as Gazebo does). With
// `scan`, it publishes a `/scan` stamped at every 100 ms it goes through, 30 ms after it
// got there (as the bridge of ROS 2 does).
struct FakeWorld {
    time: Arc<std::sync::atomic::AtomicI64>,
    running: Arc<std::sync::atomic::AtomicBool>,
    asked: Arc<Mutex<Vec<String>>>,
    stop: Arc<std::sync::atomic::AtomicBool>,
    clock: Option<std::thread::JoinHandle<()>>,
    queryable: Option<crom_zenoh::session::Queryable>,
    scan: bool,
}

impl FakeWorld {
    fn start(f: &Fixture, at: i64, scan: bool) -> Self {
        let time = Arc::new(std::sync::atomic::AtomicI64::new(at));
        let running = Arc::new(std::sync::atomic::AtomicBool::new(true));
        let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let key = format!("{DOMAIN}/clock/rosgraph_msgs::msg::dds_::Clock_/RIHS01_00");
        let publisher = f.ext.declare_publisher(&key).unwrap();
        let (t, r, s) = (time.clone(), running.clone(), stop.clone());
        let clock = std::thread::spawn(move || {
            let mut last = Instant::now();
            while !s.load(Ordering::SeqCst) {
                // Running by itself: a step of physics every 5 ms of the wall.
                if r.load(Ordering::SeqCst) && last.elapsed() >= Duration::from_millis(5) {
                    t.fetch_add(PHYSICS, Ordering::SeqCst);
                    last = Instant::now();
                }
                let now = t.load(Ordering::SeqCst);
                let _ = publisher.put(&clock_message((now / 1_000_000_000) as i32, (now % 1_000_000_000) as u32), None);
                std::thread::sleep(Duration::from_millis(2));
            }
        });
        let mut world =
            FakeWorld { time, running, asked: Arc::default(), stop, clock: Some(clock), queryable: None, scan };
        world.serve(f);
        world
    }

    // Its control service, there again.
    fn serve(&mut self, f: &Fixture) {
        let key = format!("{DOMAIN}/world/default/control/ros_gz_interfaces::srv::dds_::ControlWorld_/RIHS01_11");
        let scan_key = topic_key(DOMAIN, "/scan", STAMPED, &hash_of(STAMPED), None).unwrap();
        let scan = self.scan.then(|| f.ext.declare_publisher(&scan_key).unwrap()).map(Arc::new);
        let (time, running, asked) = (self.time.clone(), self.running.clone(), self.asked.clone());
        let answer_key = key.clone();
        let queryable = f
            .ext
            .declare_queryable(&key, move |q| {
                let p = q.payload;
                let word = |at: usize| u32::from_le_bytes(p[at..at + 4].try_into().unwrap());
                let (pause, to) = (p[4] == 1, i64::from(word(20)) * 1_000_000_000 + i64::from(word(24)));
                let before = time.load(Ordering::SeqCst);
                let said = if to > 0 {
                    // To the first step of physics at or after it, and stopped there.
                    running.store(false, Ordering::SeqCst);
                    let reached = (to + PHYSICS - 1) / PHYSICS * PHYSICS;
                    time.store(reached.max(before), Ordering::SeqCst);
                    if let Some(scan) = scan.clone() {
                        std::thread::spawn(move || {
                            std::thread::sleep(Duration::from_millis(30));
                            let mut at = (before / 100_000_000 + 1) * 100_000_000;
                            while at <= reached {
                                let msg = Stamped {
                                    sec: (at / 1_000_000_000) as i32,
                                    nanosec: (at % 1_000_000_000) as u32,
                                    data: "scan".into(),
                                };
                                let mut bytes = Vec::new();
                                msg.encode(&mut bytes).unwrap();
                                scan.put(&bytes, Some(&attached())).unwrap();
                                at += 100_000_000;
                            }
                        });
                    }
                    format!("to {to}")
                } else if pause {
                    running.store(false, Ordering::SeqCst);
                    "pause".to_string()
                } else {
                    running.store(true, Ordering::SeqCst);
                    "run".to_string()
                };
                asked.lock().unwrap().push(said);
                if let Some(kept) = q.keep() {
                    let _ = kept.reply(&answer_key, &[0, 1, 0, 0, 1], None);
                }
            })
            .unwrap();
        self.queryable = Some(queryable);
    }

    // Its control service goes; its clock stays, and it runs by itself.
    fn unanswering(&mut self) {
        self.queryable = None;
        self.running.store(true, Ordering::SeqCst);
    }

    fn now(&self) -> i64 {
        self.time.load(Ordering::SeqCst)
    }

    // Its clock goes quiet; its control service stays.
    fn silent(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(clock) = self.clock.take() {
            let _ = clock.join();
        }
    }
}

impl Drop for FakeWorld {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(clock) = self.clock.take() {
            let _ = clock.join();
        }
    }
}

fn clock_said(f: &Fixture, what: &str) {
    let path = Domain::with_dir(DOMAIN, &f.dir).unwrap().daemon_clock();
    eventually(&format!("the daemon to say '{what}'"), || {
        std::fs::read_to_string(&path).ok().filter(|text| text.contains(what)).map(|_| ())
    });
}

#[test]
fn driving_gazebo_the_cycles_run_at_their_instants_and_the_world_waits_for_them() {
    use crom::{Begin, Cycle, Schedule};
    use crom_shm::{ClockReader, ClockSource};
    let mut f = Fixture::driving_gazebo(Duration::from_secs(2));
    let mut world = FakeWorld::start(&f, 7_000_000_000, false);
    clock_said(&f, "drives gazebo world 'default' in lockstep");
    let clock = ClockReader::open(&f.dir).unwrap();
    assert_eq!(clock.state().source, ClockSource::Simulation);
    assert!(clock.state().lockstep);
    assert_eq!(world.asked.lock().unwrap().first().map(String::as_str), Some("pause"));

    // Driving is time that passes: never a reset of it.
    let epoch = clock.state().epoch;
    // A controller at 20 Hz; its fourth step takes 300 ms of the wall.
    let c = f.component("/", "ctl");
    let steps: Arc<Mutex<Vec<(i64, i64, i64)>>> = Arc::default();
    let (seen, time) = (steps.clone(), world.time.clone());
    let controller = std::thread::spawn(move || {
        let mut cycle = Cycle::for_component(&c, Schedule::hz(20.0)).unwrap();
        loop {
            match cycle.begin(&mut ()).unwrap() {
                Begin::Step(tick) => {
                    let before = time.load(Ordering::SeqCst);
                    let n = seen.lock().unwrap().len();
                    if n == 3 {
                        std::thread::sleep(Duration::from_millis(300));
                    }
                    seen.lock().unwrap().push((tick.now.nanoseconds(), before, time.load(Ordering::SeqCst)));
                    if n == 9 {
                        cycle.stop();
                    }
                    cycle.end(&mut ());
                }
                Begin::Stop(_) => return,
                _ => {}
            }
        }
    });
    controller.join().unwrap();
    let steps = steps.lock().unwrap().clone();
    assert_eq!(steps.len(), 10, "{steps:?}");
    for (k, (tick, before, after)) in steps.iter().enumerate() {
        // Each at its instant of the world, which does not move while it computes.
        assert_eq!(before, tick, "step {k}: {steps:?}");
        assert_eq!(after, tick, "step {k}: the world moved while it computed: {steps:?}");
        if k > 0 {
            assert_eq!(tick - steps[k - 1].0, 50_000_000, "step {k}: {steps:?}");
        }
    }
    assert!(steps[0].0 >= 7_000_000_000);
    assert_eq!(clock.state().epoch, epoch, "time was reset while the world was driven");
    assert!(world.asked.lock().unwrap().iter().any(|a| a.starts_with("to ")));

    // The world stops answering: said, and its time is followed meanwhile.
    world.unanswering();
    clock_said(&f, "cannot drive gazebo world 'default'");
    clock_said(&f, "follows /clock");
    assert!(!clock.state().lockstep);
    let followed = clock.now_ns();
    eventually("the clock to follow the world", || (clock.now_ns() > followed + 50_000_000).then_some(()));
    assert!((clock.now_ns() - world.now()).abs() <= 50_000_000, "{} vs {}", clock.now_ns(), world.now());

    // It answers again: driven again, from where it is.
    world.serve(&f);
    clock_said(&f, "drives gazebo world 'default' in lockstep");
    assert!(clock.state().lockstep);

    // The daemon leaves: the world goes on by itself, never left stopped.
    f.gateway.take();
    assert_eq!(world.asked.lock().unwrap().last().map(String::as_str), Some("run"));
    assert_eq!(clock.state().source, ClockSource::System);
}

#[test]
fn driving_gazebo_and_no_longer_the_clock_follows_the_world_without_a_reset() {
    use crom_shm::{ClockReader, ClockSource};
    let f = Fixture::driving_gazebo(Duration::from_secs(2));
    let world = FakeWorld::start(&f, 4_000_000_000, false);
    clock_said(&f, "drives gazebo world 'default' in lockstep");
    let clock = ClockReader::open(&f.dir).unwrap();
    let epoch = clock.state().epoch;
    // Pinned to /clock instead: the world runs by itself, and its time goes on as it was.
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    std::fs::write(domain.daemon_clock_pin(), "sim\n").unwrap();
    clock_said(&f, "pinned to /clock");
    eventually("the world to run by itself", || {
        (world.asked.lock().unwrap().last().map(String::as_str) == Some("run")).then_some(())
    });
    let state = clock.state();
    assert!(!state.lockstep && state.source == ClockSource::Simulation);
    let followed = clock.now_ns();
    eventually("the clock to follow the world", || (clock.now_ns() > followed + 50_000_000).then_some(()));
    assert_eq!(clock.state().epoch, epoch, "time was reset when the world was let go");
    // And driven again: no reset either.
    std::fs::remove_file(domain.daemon_clock_pin()).unwrap();
    clock_said(&f, "drives gazebo world 'default' in lockstep");
    assert!(clock.state().lockstep);
    assert_eq!(clock.state().epoch, epoch, "time was reset when the world was driven again");
}

#[test]
fn driving_gazebo_a_daemon_that_leaves_does_not_wait_for_the_world() {
    // Patient: a world that is slow to answer or to move is waited for 10 s.
    let mut f = Fixture::driving_gazebo(Duration::from_secs(10));
    let mut world = FakeWorld::start(&f, 2_000_000_000, false);
    clock_said(&f, "drives gazebo world 'default' in lockstep");
    // Its /clock goes quiet: the daemon waits for the instant it asked for.
    world.silent();
    std::thread::sleep(Duration::from_millis(500));
    let last = world.asked.lock().unwrap().last().cloned().unwrap_or_default();
    assert!(last.starts_with("to "), "it does not wait for an instant: {:?}", world.asked.lock().unwrap());
    // It leaves at once, and the world is told to go on by itself.
    let leaving = Instant::now();
    f.gateway.take();
    assert!(leaving.elapsed() < Duration::from_secs(2), "it took {:?} to leave", leaving.elapsed());
    assert_eq!(world.asked.lock().unwrap().last().map(String::as_str), Some("run"));
}

#[test]
fn driving_gazebo_what_the_world_publishes_at_an_instant_is_there_for_the_cycles_of_that_instant() {
    use crom::{Begin, Cycle, Schedule};
    let f = Fixture::driving_gazebo(Duration::from_secs(2));
    let world = FakeWorld::start(&f, 3_000_000_000, true);
    let mut c = f.component("/", "ctl");
    let mut scan = c.connect_in_with::<Stamped>("/scan", Options::with_capacity(128)).unwrap();
    f.wait_stats("the inbound bridge", |s| s.inbound == 1);
    clock_said(&f, "drives gazebo world 'default' in lockstep");
    // At 20 Hz for 2 s of the world: what scan it sees at each instant.
    let mut cycle = Cycle::for_component(&c, Schedule::hz(20.0)).unwrap();
    let mut seen = Vec::new();
    while seen.len() < 60 {
        if let Begin::Step(tick) = cycle.begin(&mut ()).unwrap() {
            let latest = scan.get().unwrap().map(ns);
            seen.push((tick.now.nanoseconds(), latest));
            cycle.end(&mut ());
        }
    }
    // Once the scans came regularly (three in a row), the last one the world published by
    // an instant is there when the cycle of that instant runs, though it comes 30 ms of the
    // wall after the world got there.
    // From the first instant its own scan was there (the peers of Zenoh take a while to
    // meet, and what was published meanwhile comes late), and three scans later.
    let floor = |tick: i64| tick / 100_000_000 * 100_000_000;
    let flowing = seen.iter().find(|(tick, latest)| *latest == Some(floor(*tick))).map(|(tick, _)| *tick);
    let first = flowing.unwrap_or_else(|| panic!("the scans never came in time: {seen:?}"));
    let checked: Vec<_> = seen.iter().filter(|(tick, _)| *tick >= first + 300_000_000).collect();
    assert!(checked.len() >= 20, "{seen:?}");
    for (tick, latest) in &checked {
        assert_eq!(*latest, Some(floor(*tick)), "at {tick}: {seen:?}");
    }
    drop(world);
}

// A component of the test run at 50 Hz until it is shut down; what its parameter
// `max_speed` was at its last step.
fn runner(f: &Fixture, name: &str, speed: Arc<Mutex<f64>>) -> std::thread::JoinHandle<()> {
    // The installed interfaces: its parameters are served with those of rcl_interfaces.
    let mut c = Component::builder(name).domain(Domain::with_dir(DOMAIN, &f.dir).unwrap()).build().unwrap();
    std::thread::spawn(move || {
        let limits = crom::ParamOptions::new().range(0.0, 2.0);
        let mut max_speed = c.param_with("max_speed", 1.0, limits).unwrap();
        let _ = c.run(crom::Schedule::hz(50.0), (), |_, _| {
            *speed.lock().unwrap() = *max_speed.get();
            Ok(())
        });
    })
}

fn life(domain: &Domain, node: &str) -> Option<crom::State> {
    crom::manage::look(domain, node).ok().and_then(|l| l.state)
}

fn ask_mode(domain: &Domain, number: u64, mode: &str) {
    let request = crom::modes::Request { number, mode: mode.into(), by: "test".into() };
    std::fs::write(domain.daemon_mode_request(), request.encode()).unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();
}

fn mode_is(domain: &Domain, number: u64, mode: &str) -> crom::modes::ModeStatus {
    eventually(&format!("mode {mode} (request {number})"), || {
        crom::modes::ModeStatus::read(domain)
            .filter(|s| s.number >= number && s.asked == mode && s.phase == crom::modes::Phase::Reached)
    })
}

// A failed change goes to the fallback of the mode asked for, and down the chain of
// fallbacks to the safe mode (D-121).
// Verifies SR-34.
#[test]
fn a_failed_change_goes_down_the_chain_of_fallbacks() {
    use crom::State::Active;
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    let names = ["camera", "lidar", "pilot", "stopper"];
    let _threads: Vec<_> = names.iter().map(|n| runner(&f, n, Arc::new(Mutex::new(0.0)))).collect();
    for n in names {
        eventually(&format!("/{n} to run"), || life(&domain, &format!("/{n}")).filter(|s| *s == Active));
    }
    let table = crom::modes::Table::decode(
        "mode\tnominal\nactive\tnominal\t/lidar\nactive\tnominal\t/camera\nactive\tnominal\t/pilot\n\
         fallback\tnominal\tblind\n\
         mode\tblind\nactive\tblind\t/lidar\nactive\tblind\t/pilot\n\
         mode\tsafe_stop\nactive\tsafe_stop\t/lidar\nactive\tsafe_stop\t/stopper\n\
         within\t3000000000\n",
    )
    .unwrap();
    table.write(&domain).unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();
    mode_is(&domain, 0, "nominal");
    // The camera finalized: nominal cannot be reached, its fallback can.
    crom::manage::transition(&domain, "/camera", crom::Transition::Shutdown, Duration::from_secs(2)).unwrap();
    ask_mode(&domain, 1, "blind");
    mode_is(&domain, 1, "blind");
    // Who sees the mode finds it in the history already: it is written there first.
    let last = crom::modes::history(&domain).pop().expect("a history");
    assert_eq!((last.to.as_str(), last.phase), ("blind", crom::modes::Phase::Reached));
    ask_mode(&domain, 2, "nominal");
    let s = mode_is(&domain, 2, "blind");
    assert!(s.cause.starts_with("failed going to nominal: /camera"), "{}", s.cause);
    assert_eq!(life(&domain, "/pilot"), Some(Active));
    assert_eq!(life(&domain, "/stopper"), Some(crom::State::Inactive));
    // The pilot finalized too: nominal fails, blind fails, and the safe mode is reached.
    crom::manage::transition(&domain, "/pilot", crom::Transition::Shutdown, Duration::from_secs(2)).unwrap();
    ask_mode(&domain, 3, "nominal");
    let s = mode_is(&domain, 3, "safe_stop");
    assert!(s.cause.starts_with("failed going to blind: /pilot"), "{}", s.cause);
    assert_eq!(life(&domain, "/stopper"), Some(Active));
    // The history says each step down.
    use crom::modes::Phase::{Failed, Reached};
    let tail: Vec<(String, crom::modes::Phase)> =
        crom::modes::history(&domain).into_iter().rev().take(3).map(|e| (e.to, e.phase)).collect();
    assert_eq!(
        tail,
        [("safe_stop".to_string(), Reached), ("blind".to_string(), Failed), ("nominal".to_string(), Failed)]
    );
    // A request that says why: the reason is in the cause and in the history (D-121).
    let by = crom::modes::with_reason("test", "checking the reason");
    let (_, number) = crom::modes::send(&domain, None, "safe_stop", &by).unwrap();
    let s = mode_is(&domain, number, "safe_stop");
    assert_eq!(s.cause, "test: checking the reason");
    assert_eq!(crom::modes::history(&domain).last().unwrap().cause, "test: checking the reason");
}

// Right after a mode is reached its rules wait while the system settles, then act (D-121).
// Verifies SR-36.
#[test]
fn the_rules_wait_while_the_system_settles() {
    use crom::State::Active;
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    let names = ["camera", "pilot"];
    let _threads: Vec<_> = names.iter().map(|n| runner(&f, n, Arc::new(Mutex::new(0.0)))).collect();
    for n in names {
        eventually(&format!("/{n} to run"), || life(&domain, &format!("/{n}")).filter(|s| *s == Active));
    }
    crom::modes::Table::decode(
        "mode\tnominal\nactive\tnominal\t/camera\nactive\tnominal\t/pilot\n\
         mode\tdegraded\nactive\tdegraded\t/pilot\n\
         within\t2000000000\nsettle\t800000000\nlost\t/camera\tdegraded\n",
    )
    .unwrap()
    .write(&domain)
    .unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();
    mode_is(&domain, 0, "nominal");
    let reached = Instant::now();
    // Lost at once: the rule waits for the system to settle.
    crom::manage::transition(&domain, "/camera", crom::Transition::Deactivate, Duration::from_secs(2)).unwrap();
    std::thread::sleep(Duration::from_millis(300).saturating_sub(reached.elapsed()));
    if reached.elapsed() < Duration::from_millis(700) {
        assert_eq!(crom::modes::ModeStatus::read(&domain).unwrap().asked, "nominal", "acted while settling");
    }
    // Then it acts.
    let s = mode_is(&domain, 0, "degraded");
    // The daemon counts the 800 ms from when it reached nominal, a few milliseconds before
    // this test saw it (it looks every 5 ms): so at least about 800 ms here, never at once.
    assert!(reached.elapsed() >= Duration::from_millis(700), "{:?}", reached.elapsed());
    assert!(s.cause.starts_with("rule lost /camera"), "{}", s.cause);
}

// A step is told once that another mode was reached; never for the same mode again, nor
// for a failure that falls back to where it was; and data that went stale during a change
// does not count against the new mode (D-121).
#[test]
fn a_step_is_told_once_that_another_mode_was_reached() {
    use crom::State::Active;
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    let told = Arc::new(Mutex::new(Vec::<u64>::new()));
    let mut c = Component::builder("pilot").domain(domain.clone()).build().unwrap();
    let seen = told.clone();
    let pilot = std::thread::spawn(move || {
        let _ = c.run(crom::Schedule::hz(100.0), (), |ctx, _| {
            if ctx.mode_changed() {
                seen.lock().unwrap().push(ctx.number());
            }
            Ok(())
        });
    });
    let camera = runner(&f, "camera", Arc::new(Mutex::new(0.0)));
    for n in ["/pilot", "/camera"] {
        eventually(&format!("{n} to run"), || life(&domain, n).filter(|s| *s == Active));
    }
    crom::modes::Table::decode(
        "mode\tnominal\nactive\tnominal\t/pilot\nactive\tnominal\t/camera\n\
         mode\tdegraded\nactive\tdegraded\t/pilot\nwithin\t2000000000\n",
    )
    .unwrap()
    .write(&domain)
    .unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();
    mode_is(&domain, 0, "nominal");
    let count = |told: &Arc<Mutex<Vec<u64>>>| told.lock().unwrap().len();
    // Its first mode: told (it may have stepped before the daemon reached it).
    std::thread::sleep(Duration::from_millis(100));
    let start = count(&told);
    assert!(start <= 1, "{:?}", told.lock().unwrap());
    // Another mode: told once.
    ask_mode(&domain, 1, "degraded");
    mode_is(&domain, 1, "degraded");
    eventually("told of degraded", || (count(&told) == start + 1).then_some(()));
    // The same mode again: not told.
    ask_mode(&domain, 2, "degraded");
    mode_is(&domain, 2, "degraded");
    std::thread::sleep(Duration::from_millis(150));
    assert_eq!(count(&told), start + 1, "told of the same mode");
    // The camera finalized: nominal fails and falls back to degraded, where it was: not told.
    crom::manage::transition(&domain, "/camera", crom::Transition::Shutdown, Duration::from_secs(2)).unwrap();
    ask_mode(&domain, 3, "nominal");
    let s = mode_is(&domain, 3, "degraded");
    assert!(s.cause.starts_with("failed going to nominal"), "{}", s.cause);
    std::thread::sleep(Duration::from_millis(150));
    assert_eq!(count(&told), start + 1, "told of a failure back to the same mode");
    // Told at most once per step, never twice in a row.
    let steps = told.lock().unwrap().clone();
    assert!(steps.windows(2).all(|w| w[1] > w[0]), "{steps:?}");
    crom::modes::Table::remove(&domain).unwrap();
    let _ = crom::manage::transition(&domain, "/pilot", crom::Transition::Shutdown, Duration::from_secs(2));
    pilot.join().unwrap();
    camera.join().unwrap();
}

#[test]
fn the_daemon_keeps_the_modes_of_the_system() {
    use crom::State::{Active, Inactive};
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    let speed = Arc::new(Mutex::new(0.0));
    let names = ["camera", "lidar", "pilot", "stopper"];
    // Only the pilot's speed is looked at.
    let threads: Vec<_> = names
        .iter()
        .map(|n| runner(&f, n, if *n == "pilot" { speed.clone() } else { Arc::new(Mutex::new(0.0)) }))
        .collect();
    for n in names {
        eventually(&format!("/{n} to run"), || life(&domain, &format!("/{n}")).filter(|s| *s == Active));
    }
    let table = crom::modes::Table::decode(
        "mode\tnominal\nactive\tnominal\t/lidar\nactive\tnominal\t/camera\nactive\tnominal\t/pilot\n\
         param\tnominal\t/pilot\tmax_speed\t1.5\n\
         mode\tdegraded\nactive\tdegraded\t/lidar\nactive\tdegraded\t/pilot\nparam\tdegraded\t/pilot\tmax_speed\t0.3\n\
         mode\tsafe_stop\nactive\tsafe_stop\t/lidar\nactive\tsafe_stop\t/stopper\n\
         within\t3000000000\nlost\t/camera\tdegraded\n",
    )
    .unwrap();
    table.write(&domain).unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();

    // It starts in the initial mode: what it does not have active is not, its parameters given.
    let s = mode_is(&domain, 0, "nominal");
    assert_eq!(s.cause, "start");
    assert_eq!(life(&domain, "/stopper"), Some(Inactive));
    for n in ["/lidar", "/camera", "/pilot"] {
        assert_eq!(life(&domain, n), Some(Active), "{n}");
    }
    eventually("max_speed 1.5", || (*speed.lock().unwrap() == 1.5).then_some(()));
    // It says it on its topic, latched: whoever comes later reads it.
    let mut c = Component::builder("watcher").domain(domain.clone()).build().unwrap();
    let mut said = c.connect_in::<crom::testing::msg::StdString>("/crom/mode").unwrap();
    eventually("/crom/mode to say nominal", || said.get().unwrap().filter(|m| m.data == "nominal").map(|_| ()));

    // Asked for degraded: the camera stops, the pilot slows down.
    ask_mode(&domain, 1, "degraded");
    let s = mode_is(&domain, 1, "degraded");
    assert_eq!(s.cause, "test");
    assert_eq!(life(&domain, "/camera"), Some(Inactive));
    assert_eq!(life(&domain, "/pilot"), Some(Active));
    eventually("max_speed 0.3", || (*speed.lock().unwrap() == 0.3).then_some(()));
    eventually("/crom/mode to say degraded", || said.get().unwrap().filter(|m| m.data == "degraded").map(|_| ()));

    // Back up, by request only; then the camera is lost: down by its rule, by itself.
    ask_mode(&domain, 2, "nominal");
    mode_is(&domain, 2, "nominal");
    assert_eq!(life(&domain, "/camera"), Some(Active));
    crom::manage::transition(&domain, "/camera", crom::Transition::Deactivate, Duration::from_secs(2)).unwrap();
    let s = mode_is(&domain, 2, "degraded");
    assert!(s.cause.starts_with("rule lost /camera: it is inactive"), "{}", s.cause);
    // A rule never goes up: lost again in degraded, nothing changes.
    std::thread::sleep(Duration::from_millis(300));
    assert_eq!(crom::modes::ModeStatus::read(&domain).unwrap().asked, "degraded");

    // The camera finalized, nominal cannot be reached: to the safe mode, saying why.
    crom::manage::transition(&domain, "/camera", crom::Transition::Shutdown, Duration::from_secs(2)).unwrap();
    ask_mode(&domain, 3, "nominal");
    let s = mode_is(&domain, 3, "safe_stop");
    assert!(s.cause.starts_with("failed going to nominal: /camera"), "{}", s.cause);
    assert_eq!(life(&domain, "/stopper"), Some(Active));
    assert_eq!(life(&domain, "/pilot"), Some(Inactive));
    // A mode there is not: said, and nothing changes.
    ask_mode(&domain, 4, "flying");
    let s = eventually("request 4 refused", || crom::modes::ModeStatus::read(&domain).filter(|s| s.number == 4));
    assert_eq!(s.phase, crom::modes::Phase::Failed);
    assert_eq!(life(&domain, "/stopper"), Some(Active));

    // Its history, each change with its cause and how it ended.
    let h: Vec<(Option<String>, String, crom::modes::Phase)> =
        crom::modes::history(&domain).into_iter().map(|e| (e.from, e.to, e.phase)).collect();
    use crom::modes::Phase::{Failed, Reached};
    let m = |s: &str| Some(s.to_string());
    assert_eq!(
        h,
        [
            (None, "nominal".into(), Reached),
            (m("nominal"), "degraded".into(), Reached),
            (m("degraded"), "nominal".into(), Reached),
            (m("nominal"), "degraded".into(), Reached),
            (m("degraded"), "nominal".into(), Failed),
            (None, "safe_stop".into(), Reached),
        ]
    );
    // Each change in the trace too, beside the cycles: what was reached, what failed.
    let (spans, _) = crom::traces::collect(&domain, Duration::ZERO, None).unwrap();
    let rows: Vec<&str> = spans.iter().filter(|r| r.row.starts_with("/crom/modes:")).map(|r| r.row.as_str()).collect();
    assert_eq!(
        rows,
        [
            "/crom/modes:nominal reached",
            "/crom/modes:degraded reached",
            "/crom/modes:nominal reached",
            "/crom/modes:degraded reached",
            "/crom/modes:nominal failed",
            "/crom/modes:safe_stop reached",
        ]
    );
    let failed = &crom::modes::history(&domain)[4];
    // Its process ended with the shutdown.
    assert_eq!(failed.detail[0], "/camera is not running");
    assert!(failed.detail.iter().any(|d| d == "/camera: not running"), "{:?}", failed.detail);
    assert!(failed.detail.iter().any(|d| d == "/stopper: inactive"), "{:?}", failed.detail);

    // A program that manages the modes: asks from inside its step, never waiting, and
    // follows how it went; then asks from outside and waits.
    let manager = Component::builder("mode_manager").domain(domain.clone()).build().unwrap();
    let modes = manager.modes().unwrap();
    assert_eq!(modes.names().unwrap(), ["nominal", "degraded", "safe_stop"]);
    assert_eq!(modes.current().unwrap().as_deref(), Some("safe_stop"));
    let asked: Arc<Mutex<Option<crom::modes::ModeRequest>>> = Arc::default();
    let ended: Arc<Mutex<Option<crom::modes::ModeOutcome>>> = Arc::default();
    {
        let (asked, ended) = (asked.clone(), ended.clone());
        let mut manager = manager;
        let modes = modes.on(&crom::remote::machine_label(None));
        let mut longest = Duration::ZERO;
        let _ = manager.run(crom::Schedule::hz(100.0), (), |ctx, _| {
            let began = Instant::now();
            let mut asked = asked.lock().unwrap();
            if asked.is_none() {
                *asked = Some(modes.set("degraded"));
            } else if let Some(done) = asked.as_ref().unwrap().outcome()? {
                *ended.lock().unwrap() = Some(done);
                ctx.stop();
            }
            longest = longest.max(began.elapsed());
            Ok(())
        });
        // Inside the step, nothing waited.
        assert!(longest < Duration::from_millis(5), "a step waited {longest:?}");
    }
    // degraded needs the lidar and the pilot, both there: reached, asked by the manager.
    assert_eq!(ended.lock().unwrap().clone(), Some(crom::modes::ModeOutcome::Reached));
    assert_eq!(life(&domain, "/pilot"), Some(Active));
    assert_eq!(modes.current().unwrap().as_deref(), Some("degraded"));
    assert_eq!(modes.history(1).unwrap()[0].cause, "/mode_manager");
    // From outside a step, waiting: back to the safe mode.
    assert_eq!(modes.set("safe_stop").wait(Duration::from_secs(5)).unwrap(), crom::modes::ModeOutcome::Reached);
    assert_eq!(life(&domain, "/stopper"), Some(Active));
    // A mode there is not: said by the request, at once.
    let e = modes.set("flying").wait(Duration::from_secs(5)).unwrap_err().to_string();
    assert!(e.contains("no mode 'flying'"), "{e}");
    drop(modes);

    // The table taken away: the modes are kept no more, and the components left as they are.
    crom::modes::Table::remove(&domain).unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();
    eventually("what it said of the mode to go", || (!domain.daemon_mode().exists()).then_some(()));
    assert_eq!(life(&domain, "/stopper"), Some(Active));

    for n in names {
        let _ = crom::manage::transition(&domain, &format!("/{n}"), crom::Transition::Shutdown, Duration::from_secs(2));
    }
    for t in threads {
        t.join().unwrap();
    }
}

// The safe mode that cannot be reached is said as fatal, with where each component ended;
// and a rule about a component that the mode does not have at work never fires.
// Verifies SR-34, SR-36.
#[test]
fn a_safe_mode_that_cannot_be_reached_is_said_and_a_rule_on_what_is_not_at_work_waits() {
    use crom::modes::Phase;
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    let mut picky = Component::builder("picky").domain(domain.clone()).build().unwrap();
    let picky = std::thread::spawn(move || {
        picky.start_in(crom::State::Inactive);
        picky.on_transition(|transition| match transition {
            crom::Transition::Activate => Err(crom::refuse("not today")),
            _ => Ok(()),
        });
        let _ = picky.run(crom::Schedule::hz(50.0), (), |_, _| Ok(()));
    });
    eventually("/picky to wait", || life(&domain, "/picky").filter(|s| *s == crom::State::Inactive));
    // /camera is not at work in normal, and does not even run: its rule must wait.
    crom::modes::Table::decode(
        "mode\tnormal\nmode\tdegraded\nmode\tsafe_stop\nactive\tsafe_stop\t/picky\n\
         within\t1000000000\nlost\t/camera\tdegraded\n",
    )
    .unwrap()
    .write(&domain)
    .unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();
    mode_is(&domain, 0, "normal");
    std::thread::sleep(Duration::from_millis(600));
    assert_eq!(crom::modes::ModeStatus::read(&domain).unwrap().reached.as_deref(), Some("normal"));
    // The safe mode needs /picky at work, and it refuses: nowhere to go, said.
    ask_mode(&domain, 1, "safe_stop");
    let s = eventually("the change to fail", || {
        crom::modes::ModeStatus::read(&domain).filter(|s| s.number >= 1 && s.phase == Phase::Failed)
    });
    assert_eq!((s.asked.as_str(), s.reached.as_deref()), ("safe_stop", None), "{s:?}");
    assert!(s.missing.iter().any(|m| m.contains("/picky")), "{s:?}");
    let failed = crom::modes::history(&domain).into_iter().filter(|e| e.phase == Phase::Failed).count();
    assert_eq!(failed, 1, "no fallback below the safe mode");
    crom::modes::Table::remove(&domain).unwrap();
    let _ = crom::manage::transition(&domain, "/picky", crom::Transition::Shutdown, Duration::from_secs(3));
    picky.join().unwrap();
}

// A component whose putting back fails (its code refuses) is lost at once, not tried for
// ever (D-112).
// Verifies SR-37.
#[test]
fn a_component_that_cannot_be_put_back_is_lost_at_once() {
    use crom::State::{Active, Unconfigured};
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    let (falls, stubborn) =
        (Arc::new(std::sync::atomic::AtomicU32::new(0)), Arc::new(std::sync::atomic::AtomicBool::new(false)));
    let mut c = Component::builder("stubborn").domain(domain.clone()).build().unwrap();
    let (fall, refuse) = (falls.clone(), stubborn.clone());
    let worker = std::thread::spawn(move || {
        let schedule = crom::Schedule::hz(100.0)
            // Far beyond what a busy machine delays a step: only the slow one misses it.
            .deadline(Duration::from_millis(200))
            .on_miss(crom::Miss::Fault, 1, 1)
            .handle_signals(false);
        c.on_transition(move |transition| {
            if transition == crom::Transition::Configure && refuse.load(Ordering::SeqCst) {
                return Err(crom::refuse("not again"));
            }
            Ok(())
        });
        let _ = c.run(schedule, (), |_, _| {
            if fall.load(Ordering::SeqCst) > 0 {
                fall.fetch_sub(1, Ordering::SeqCst);
                std::thread::sleep(Duration::from_millis(400));
            }
            Ok(())
        });
    });
    eventually("/stubborn to run", || life(&domain, "/stubborn").filter(|s| *s == Active));
    supervise(&domain, "/stubborn", 3, Duration::from_secs(5));
    eventually("cromd to look after /stubborn", || said(&domain, "/stubborn").filter(|s| s.restarts == 0));
    stubborn.store(true, Ordering::SeqCst);
    falls.store(1, Ordering::SeqCst);
    let s = eventually("/stubborn lost", || said(&domain, "/stubborn").filter(|s| s.lost.is_some()));
    assert!(s.restarts <= 1, "lost at the first failed putting back: {s:?}");
    std::thread::sleep(Duration::from_millis(300));
    assert_eq!(life(&domain, "/stubborn"), Some(Unconfigured), "nothing more is tried");
    crom::supervise::Table::remove(&domain).unwrap();
    let _ = crom::manage::transition(&domain, "/stubborn", crom::Transition::Shutdown, Duration::from_secs(3));
    worker.join().unwrap();
}

// A topic that nobody writes, nor ever declared, is stale all the same: its rule fires.
// Verifies SR-36.
#[test]
fn a_rule_on_a_topic_nobody_writes_fires() {
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    crom::modes::Table::decode(
        "mode\tnormal\nmode\tsafe_stop\nwithin\t1000000000\nstale\t/nobody\t200000000\tsafe_stop\n",
    )
    .unwrap()
    .write(&domain)
    .unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();
    let s = mode_is(&domain, 0, "safe_stop");
    assert!(s.cause.starts_with("rule stale /nobody 200ms"), "{}", s.cause);
    crom::modes::Table::remove(&domain).unwrap();
}

// A rule never leads up: in a mode safer than where it goes, it does nothing (D-105).
// Verifies SR-36.
#[test]
fn a_rule_never_takes_the_system_from_a_safer_mode_to_its_own() {
    use std::sync::atomic::AtomicBool;
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    let publishing = Arc::new(AtomicBool::new(true));
    let mut lidar = Component::builder("lidar").domain(domain.clone()).build().unwrap();
    let on = publishing.clone();
    let lidar = std::thread::spawn(move || {
        let mut scan = lidar.connect_out::<crom::testing::msg::StdString>("/scan").unwrap();
        let _ = lidar.run(crom::Schedule::hz(50.0), &mut scan, |_, scan| {
            if on.load(Ordering::SeqCst) {
                scan.set(&crom::testing::msg::StdString::new("scan"))?;
            }
            Ok(())
        });
    });
    let stopper = runner(&f, "stopper", Arc::new(Mutex::new(0.0)));
    for n in ["/lidar", "/stopper"] {
        eventually(&format!("{n} to run"), || life(&domain, n).filter(|s| *s == crom::State::Active));
    }
    crom::modes::Table::decode(
        "mode\tnormal\nactive\tnormal\t/lidar\n\
         mode\tdegraded\nactive\tdegraded\t/lidar\n\
         mode\tsafe_stop\nactive\tsafe_stop\t/lidar\nactive\tsafe_stop\t/stopper\n\
         within\t2000000000\nstale\t/scan\t200000000\tdegraded\n",
    )
    .unwrap()
    .write(&domain)
    .unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();
    mode_is(&domain, 0, "normal");

    // From normal the rule goes down to degraded: it is there and it works.
    publishing.store(false, Ordering::SeqCst);
    let s = mode_is(&domain, 0, "degraded");
    assert!(s.cause.starts_with("rule stale /scan 200ms"), "{}", s.cause);
    // Asked to safe_stop, with /scan still stale: the rule would lead up, and it does not.
    ask_mode(&domain, 1, "safe_stop");
    mode_is(&domain, 1, "safe_stop");
    let changes = crom::modes::history(&domain).len();
    std::thread::sleep(Duration::from_millis(800));
    let s = crom::modes::ModeStatus::read(&domain).unwrap();
    assert_eq!((s.asked.as_str(), s.reached.as_deref()), ("safe_stop", Some("safe_stop")), "{s:?}");
    assert_eq!(crom::modes::history(&domain).len(), changes, "nothing moved after safe_stop");
    assert_eq!(life(&domain, "/stopper"), Some(crom::State::Active));

    crom::modes::Table::remove(&domain).unwrap();
    for n in ["/lidar", "/stopper"] {
        let _ = crom::manage::transition(&domain, n, crom::Transition::Shutdown, Duration::from_secs(3));
    }
    for t in [lidar, stopper] {
        t.join().unwrap();
    }
}

// Verifies SR-34, SR-36.
#[test]
fn a_mode_goes_safe_when_a_topic_turns_stale_or_a_change_is_refused() {
    use crom::modes::Phase;
    use std::sync::atomic::AtomicBool;
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    let installed = |name: &str| Component::builder(name).domain(domain.clone()).build().unwrap();
    // A lidar that publishes /scan at 50 Hz while it is told to.
    let publishing = Arc::new(AtomicBool::new(true));
    let mut lidar = installed("lidar");
    let on = publishing.clone();
    let lidar = std::thread::spawn(move || {
        let mut scan = lidar.connect_out::<crom::testing::msg::StdString>("/scan").unwrap();
        let _ = lidar.run(crom::Schedule::hz(50.0), &mut scan, |_, scan| {
            if on.load(Ordering::SeqCst) {
                scan.set(&crom::testing::msg::StdString::new("scan"))?;
            }
            Ok(())
        });
    });
    // One that refuses to be activated.
    let mut picky = installed("picky");
    let picky = std::thread::spawn(move || {
        picky.start_in(crom::State::Inactive);
        picky.on_transition(|transition| match transition {
            crom::Transition::Activate => Err(crom::refuse("not today")),
            _ => Ok(()),
        });
        let _ = picky.run(crom::Schedule::hz(50.0), (), |_, _| Ok(()));
    });
    let stopper = runner(&f, "stopper", Arc::new(Mutex::new(0.0)));
    for n in ["/lidar", "/stopper"] {
        eventually(&format!("{n} to run"), || life(&domain, n).filter(|s| *s == crom::State::Active));
    }
    eventually("/picky to wait", || life(&domain, "/picky").filter(|s| *s == crom::State::Inactive));
    crom::modes::Table::decode(
        "mode\tnormal\nactive\tnormal\t/lidar\n\
         mode\tpicky\nactive\tpicky\t/lidar\nactive\tpicky\t/picky\n\
         mode\tsafe_stop\nactive\tsafe_stop\t/lidar\nactive\tsafe_stop\t/stopper\n\
         within\t2000000000\nstale\t/scan\t200000000\tsafe_stop\n",
    )
    .unwrap()
    .write(&domain)
    .unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();
    mode_is(&domain, 0, "normal");
    assert_eq!(life(&domain, "/stopper"), Some(crom::State::Inactive));

    // /scan stops: 200 ms later, safe, by its rule.
    publishing.store(false, Ordering::SeqCst);
    let stopped = Instant::now();
    let s = mode_is(&domain, 0, "safe_stop");
    let took = stopped.elapsed();
    assert!(s.cause.starts_with("rule stale /scan 200ms: nothing new for "), "{}", s.cause);
    // The last scan may have gone out up to one period (20 ms) before it was stopped.
    assert!(took >= Duration::from_millis(180) && took < Duration::from_millis(1500), "{took:?}");
    let quiet: u64 =
        s.cause["rule stale /scan 200ms: nothing new for ".len()..].trim_end_matches(" ms").parse().unwrap();
    assert!(quiet >= 200, "{}", s.cause);
    assert_eq!(life(&domain, "/stopper"), Some(crom::State::Active));

    // Back, by request, with /scan coming again: it stays.
    publishing.store(true, Ordering::SeqCst);
    ask_mode(&domain, 1, "normal");
    mode_is(&domain, 1, "normal");
    std::thread::sleep(Duration::from_millis(600));
    assert_eq!(crom::modes::ModeStatus::read(&domain).unwrap().asked, "normal");

    // A change that takes longer than `within` goes safe too: tested with D-108 (a request
    // that times out is withdrawn or known to be under way).

    // The picky one refuses: safe, with its refusal.
    ask_mode(&domain, 3, "picky");
    let s = mode_is(&domain, 3, "safe_stop");
    assert!(s.cause.starts_with("failed going to picky: /picky refused to activate"), "{}", s.cause);
    let failed: Vec<_> = crom::modes::history(&domain).into_iter().filter(|e| e.phase == Phase::Failed).collect();
    assert_eq!(failed.len(), 1);
    assert!(failed[0].detail.iter().any(|d| d == "/picky: inactive"), "{:?}", failed[1].detail);

    crom::modes::Table::remove(&domain).unwrap();
    for n in ["/lidar", "/picky", "/stopper"] {
        let _ = crom::manage::transition(&domain, n, crom::Transition::Shutdown, Duration::from_secs(3));
    }
    for t in [lidar, picky, stopper] {
        t.join().unwrap();
    }
}

// Verifies SR-35.
#[test]
fn a_change_that_takes_longer_than_it_may_goes_safe_and_safe_stays_as_it_is() {
    use crom::State::{Active, Inactive};
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    // A component whose step takes 1 s: a transition asked of it waits for the step to end.
    let mut slow = Component::builder("slow").domain(domain.clone()).build().unwrap();
    let slow = std::thread::spawn(move || {
        let _ = slow.run(crom::Schedule::hz(1.0), (), |_, _| {
            std::thread::sleep(Duration::from_millis(1000));
            Ok(())
        });
    });
    let stopper = runner(&f, "stopper", Arc::new(Mutex::new(0.0)));
    for n in ["/slow", "/stopper"] {
        eventually(&format!("{n} to run"), || life(&domain, n).filter(|s| *s == Active));
    }
    // fast has /slow off; safe has it on again, with the stopper. 300 ms for a change.
    crom::modes::Table::decode(
        "mode\tnormal\nactive\tnormal\t/slow\n\
         mode\tfast\n\
         mode\tsafe_stop\nactive\tsafe_stop\t/slow\nactive\tsafe_stop\t/stopper\n\
         within\t300000000\n",
    )
    .unwrap()
    .write(&domain)
    .unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();
    mode_is(&domain, 0, "normal");
    assert_eq!(life(&domain, "/stopper"), Some(Inactive));

    // Deactivating /slow takes until its step ends: longer than 300 ms. The request is
    // withdrawn (D-108), the change goes safe, and nothing comes late.
    ask_mode(&domain, 1, "fast");
    let s = mode_is(&domain, 1, "safe_stop");
    assert!(s.cause.starts_with("failed going to fast: /slow"), "{}", s.cause);
    assert!(s.cause.contains("/slow did not take deactivate in time: withdrawn"), "{}", s.cause);
    // The request is told it will never happen, not only that it failed (D-121).
    assert_eq!(s.how, Some(crom::modes::ModeHow::Withdrawn));
    match crom::modes::outcome(Some(&s), "fast", 1) {
        Some(crom::modes::ModeOutcome::NotReached { now, how, .. }) => {
            assert_eq!((now.as_deref(), how), (Some("safe_stop"), crom::modes::ModeHow::Withdrawn));
        }
        other => panic!("{other:?}"),
    }
    assert_eq!(life(&domain, "/stopper"), Some(Active));
    // Past its step: the withdrawn deactivation never happens; safe stays as it is.
    std::thread::sleep(Duration::from_millis(2500));
    assert_eq!(life(&domain, "/slow"), Some(Active), "a withdrawn transition was made late");
    assert_eq!(crom::modes::ModeStatus::read(&domain).unwrap().asked, "safe_stop");

    crom::modes::Table::remove(&domain).unwrap();
    for n in ["/slow", "/stopper"] {
        let _ = crom::manage::transition(&domain, n, crom::Transition::Shutdown, Duration::from_secs(3));
    }
    slow.join().unwrap();
    stopper.join().unwrap();
}

// The black box (D-109): on when declared, an important event on disk at once, one incident
// frozen a while after, and nothing kept once it is turned off.
#[test]
fn the_daemon_keeps_the_black_box_on_disk() {
    use crom::blackbox::disk;
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    let kept = std::env::temp_dir().join(format!("crom-box-disk-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&kept);
    std::fs::write(
        crom::Domain::file_in(&f.dir, crom::Domain::blackbox_settings),
        format!("ring\t262144\ndir\t{}\nincidents\t3\n", kept.display()),
    )
    .unwrap();
    eventually("the archiver", || kept.join("incidents").is_dir().then_some(()));
    let mut c = Component::builder("talker").domain(domain.clone()).build().unwrap();
    let mut log = c.logger();
    log.set_console(false);
    let said = |text: &str| disk::read_all(&kept).iter().any(|r| crom::blackbox::Entry::of(r).text == text);
    // A warning: on disk (that the daemon is woken for it, not left to its routine, is the
    // bell's: `no_syscalls.rs`; how soon a daemon of no real time gets there is the machine's).
    log.warn("the map is old");
    eventually("the warning on disk", || said("the map is old").then_some(()));
    // Two fatal ones close together: one incident, frozen after them, holding both. Not
    // before its time: looked at while it is not yet, measured after the look.
    let fell = Instant::now();
    log.fatal("first fall");
    log.fatal("second fall");
    std::thread::sleep(disk::INCIDENT_AFTER - Duration::from_millis(500));
    let none = disk::incidents(&kept).is_empty();
    assert!(none || fell.elapsed() >= disk::INCIDENT_AFTER, "frozen before its time");
    let incident = eventually("the incident", || disk::incidents(&kept).pop());
    let name = incident.file_name().unwrap().to_string_lossy().into_owned();
    assert!(name.ends_with("-log.crombox"), "{name}");
    let texts: Vec<String> =
        disk::decode(&std::fs::read(&incident).unwrap()).iter().map(|r| crom::blackbox::Entry::of(r).text).collect();
    assert!(texts.iter().any(|t| t == "first fall") && texts.iter().any(|t| t == "second fall"), "{texts:?}");
    std::thread::sleep(Duration::from_millis(500));
    assert_eq!(disk::incidents(&kept).len(), 1);
    // Off: the configuration and the ring gone, nothing more is kept.
    std::fs::remove_file(crom::Domain::file_in(&f.dir, crom::Domain::blackbox_settings)).unwrap();
    crom_shm::blackbox::BoxRing::remove(&f.dir).unwrap();
    std::thread::sleep(Duration::from_millis(300));
    log.warn("after it was off");
    std::thread::sleep(Duration::from_millis(1500));
    assert!(!said("after it was off"));
    drop((log, c, f));
    let _ = std::fs::remove_dir_all(&kept);
}

// ---------- integrity (D-110) ----------

// The check a CROM writer outside puts in the attachment of `payload`.
fn signed_attachment(topic: &str, sequence: i64, timestamp_ns: i64, payload: &[u8]) -> Attachment {
    let id = crom::integrity::topic_id(topic, &hash_of(TEXT).0);
    let check = crom::integrity::Check::of(id, sequence as u64, timestamp_ns, payload).value();
    Attachment { sequence, timestamp_ns, gid: [7; 16], check }
}

#[test]
fn a_signed_topic_from_outside_is_checked_before_it_is_read() {
    let f = Fixture::new();
    let mut c = f.component("/", "driver");
    let mut input = c.connect_in_with::<Text>("/cmd", Options::with_capacity(64).integrity()).unwrap();
    // Another reader of the topic, without integrity: the bridge is one, and checks for both.
    let mut plain = c.connect_in_with::<Text>("/cmd", Options::with_capacity(64)).unwrap();
    f.wait_stats("the inbound bridge", |s| s.inbound == 1);
    let publisher = f.ext.declare_publisher(&topic_key(DOMAIN, "/cmd", TEXT, &hash_of(TEXT), None).unwrap()).unwrap();
    let mut sequence = 0;
    let mut send = |text: &str, attachment: &dyn Fn(i64, &[u8]) -> Option<Attachment>| {
        sequence += 1;
        let payload = encode_text(text);
        let a = attachment(sequence, &payload).map(|a| a.encode());
        publisher.put(&payload, a.as_deref()).unwrap();
    };
    // What its writer checked arrives, checked again here for the readers of this machine.
    let good = |n: i64, p: &[u8]| Some(signed_attachment("/cmd", n, 1_000 + n, p));
    let first = eventually("a checked sample", || {
        send("go", &good);
        std::thread::sleep(Duration::from_millis(20));
        input.get().unwrap().cloned()
    });
    assert_eq!(first.0, "go");
    assert_eq!(input.refused(), 0, "checked again here: it matches");
    let refused_before = f.stats().refused_in;
    // Damaged on its way: the check is of other bytes.
    send("stop", &|n, _| Some(signed_attachment("/cmd", n, 1_000 + n, &encode_text("st0p"))));
    // Of another topic of the same type.
    send("left", &|n, p| Some(signed_attachment("/cmd_other", n, 1_000 + n, p)));
    // Another number or time than what was checked.
    send("right", &|n, p| Some(Attachment { sequence: n + 1, ..signed_attachment("/cmd", n, 1_000 + n, p) }));
    // Not checked: a ROS 2 node, or a CROM writer without integrity.
    send("back", &|n, _| Some(Attachment { sequence: n, timestamp_ns: 1, gid: [7; 16], check: None }));
    send("up", &|_, _| None);
    let refused = f.wait_stats("five refused", |s| s.refused_in >= refused_before + 5).refused_in;
    assert_eq!(refused, refused_before + 5);
    // A good one after them: what was refused was never in shared memory.
    send("last", &good);
    let last = eventually("the last one", || input.get().unwrap().filter(|t| t.0 == "last").cloned());
    assert_eq!(last.0, "last");
    let mut seen = Vec::new();
    plain.drain(|t, _| seen.push(t.0.clone())).unwrap();
    assert!(seen.iter().all(|t| t == "go" || t == "last"), "{seen:?}");
    assert_eq!(input.refused(), 0);
    assert_eq!(f.stats().errors, 0);
}

#[test]
fn a_signed_topic_goes_out_signed_and_what_does_not_match_stays_here() {
    std::env::set_var(crom::faults::VARIABLE, "1");
    let f = Fixture::new();
    let mut c = f.component("/", "controller");
    let mut out = c.connect_out_with::<Text>("/cmd", Options::default().integrity()).unwrap();
    let mut unchecked = c.connect_out::<Text>("/plain").unwrap();
    let (_t, _s, rx) = f.external_subscriber("/cmd", TEXT);
    let (_t2, _s2, plain_rx) = f.external_subscriber("/plain", TEXT);
    f.wait_stats("both forwarded", |s| s.outbound == 2);
    f.settle();
    out.set(&Text("go".into())).unwrap();
    let (payload, attachment) = rx.recv_timeout(TIMEOUT).expect("the checked sample");
    let a = Attachment::decode(&attachment.unwrap()).unwrap();
    // Checked for the way: its number and stamp as it travels, its topic, its bytes.
    let id = crom::integrity::topic_id("/cmd", &hash_of(TEXT).0);
    let check = crom::integrity::Check::from_crc(a.check);
    assert_eq!(check.verify(id, a.sequence as u64, a.timestamp_ns, &payload), crom::integrity::Verdict::Good);
    // What its writer does not check is checked for the way only (D-185): a topic that
    // requires its writers' check does not take it for one.
    unchecked.set(&Text("plain".into())).unwrap();
    let (plain, attachment) = plain_rx.recv_timeout(TIMEOUT).expect("the plain sample");
    let attachment = Attachment::decode(&attachment.unwrap()).unwrap();
    let plain_id = crom::integrity::topic_id("/plain", &hash_of(TEXT).0);
    let check = crom::integrity::Check::from_crc(attachment.check);
    let verdict = check.verify(plain_id, attachment.sequence as u64, attachment.timestamp_ns, &plain);
    assert_eq!(verdict, crom::integrity::Verdict::Wrong, "not its writer's check");
    assert!(attachment.check.is_some());
    // Damaged here, it is not sent: it would be refused there.
    let now = crom_shm::monotonic_now_ns();
    let fault = crom::faults::Fault {
        target: "/cmd".into(),
        kind: crom::faults::Kind::Corrupt,
        seed: 0,
        declared_ns: now,
        until_ns: 0,
    };
    crom::faults::declare(&Domain::with_dir(DOMAIN, &f.dir).unwrap(), &[fault]).unwrap();
    out.set(&Text("damaged".into())).unwrap();
    f.wait_stats("one refused before it went out", |s| s.refused_out == 1);
    assert_eq!(rx.recv_timeout(QUIET), Err(RecvTimeoutError::Timeout), "nothing damaged went out");
    crom::faults::declare(&Domain::with_dir(DOMAIN, &f.dir).unwrap(), &[]).unwrap();
    out.set(&Text("healed".into())).unwrap();
    let (payload, _) = rx.recv_timeout(TIMEOUT).expect("the next one");
    assert_eq!(payload, encode_text("healed"));
    assert_eq!(f.stats().refused_out, 1);
}

#[test]
fn between_two_systems_a_signed_topic_is_checked_from_end_to_end() {
    let a = Fixture::new();
    let dir_b = PathBuf::from(format!("{}-b", a.dir.display()));
    let _ = std::fs::remove_dir_all(&dir_b);
    let domain_b = Domain::with_dir(DOMAIN, &dir_b).unwrap();
    let mut config = GatewayConfig::new(domain_b.clone(), Config::connecting_peer(&a.endpoint));
    config.scan_period = Duration::from_millis(10);
    config.host = Some("robot-b".into());
    let gateway_b = Gateway::start(config).unwrap();

    let mut on_a = a.component("/", "planner");
    let mut checked = on_a.connect_out_with::<Text>("/cmd", Options::default().integrity()).unwrap();
    let mut on_b = Component::builder("driver").domain(domain_b).interfaces(interfaces()).build().unwrap();
    let mut input = on_b.connect_in_with::<Text>("/cmd", Options::default().integrity()).unwrap();
    let got = eventually("checked data from the other machine", || {
        checked.set(&Text("go".into())).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        input.get().unwrap().cloned()
    });
    assert_eq!(got.0, "go");
    assert_eq!((input.refused(), gateway_b.stats().refused_in, a.stats().refused_out), (0, 0, 0));
    // A writer of the topic on A that adds no check: B refuses what it sends.
    let mut unchecked = on_a.connect_out::<Text>("/cmd").unwrap();
    eventually("B to refuse the unchecked writer", || {
        unchecked.set(&Text("rogue".into())).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        (gateway_b.stats().refused_in > 0).then_some(())
    });
    checked.set(&Text("still checked".into())).unwrap();
    let got = eventually("the checked one", || input.get().unwrap().filter(|t| t.0 == "still checked").cloned());
    assert_eq!(got.0, "still checked");
    let mut all = Vec::new();
    input.drain(|t, _| all.push(t.0.clone())).unwrap();
    assert!(!all.iter().any(|t| t == "rogue"), "{all:?}");
    drop((input, on_b, gateway_b));
    let _ = std::fs::remove_dir_all(&dir_b);
}

// ---------- supervised restart (D-112) ----------

// A component that runs at 100 Hz with a deadline of 5 ms, and falls (a fault) on a missed
// one: each unit of `falls` makes one step take 20 ms.
// Whether this machine lets a thread run real time; with CROM_REQUIRE_RT set (the CI), one
// that does not is a failure, not a skip.
fn real_time_permitted() -> bool {
    let entered = std::thread::spawn(|| crom_shm::rt::RealTime::enter(1, None).map(drop)).join().unwrap();
    assert!(
        entered.is_ok() || std::env::var_os("CROM_REQUIRE_RT").is_none(),
        "CROM_REQUIRE_RT: this machine does not allow real time: {entered:?}"
    );
    entered.is_ok()
}

// A component that falls when told, by a step past its deadline: in real time, so that it
// falls only then (a loaded machine makes a cycle of no real time late too, and that is a fall
// as real: 16.18). Its tests need real time, and say so without it.
fn faller(f: &Fixture, name: &str, falls: Arc<std::sync::atomic::AtomicU32>) -> std::thread::JoinHandle<()> {
    let mut c = Component::builder(name).domain(Domain::with_dir(DOMAIN, &f.dir).unwrap()).build().unwrap();
    std::thread::spawn(move || {
        let schedule = crom::Schedule::hz(100.0)
            .deadline(Duration::from_millis(5))
            .on_miss(crom::Miss::Fault, 1, 1)
            .realtime(crom::Realtime::Required)
            .handle_signals(false);
        let _ = c.run(schedule, (), |_, _| {
            if falls.load(Ordering::SeqCst) > 0 {
                falls.fetch_sub(1, Ordering::SeqCst);
                std::thread::sleep(Duration::from_millis(20));
            }
            Ok(())
        });
    })
}

fn supervise(domain: &Domain, component: &str, max: u32, grace: Duration) {
    let mut table = crom::supervise::Table::default();
    let policy = crom::supervise::Policy { max, within: Duration::from_secs(60), grace };
    table.components.insert(component.into(), policy);
    table.write(domain).unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();
}

fn said(domain: &Domain, component: &str) -> Option<crom::supervise::Said> {
    crom::supervise::Said::read(domain).into_iter().find(|s| s.component == component)
}

// Verifies SR-37.
#[test]
fn a_component_that_falls_is_put_back_to_work_until_its_restarts_run_out() {
    if !real_time_permitted() {
        eprintln!("no real-time scheduling allowed here: a component cannot be made to fall only when told");
        return;
    }
    use crom::State::{Active, Inactive, Unconfigured};
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    let falls = Arc::new(std::sync::atomic::AtomicU32::new(0));
    let pilot = faller(&f, "pilot", falls.clone());
    eventually("/pilot to run", || life(&domain, "/pilot").filter(|s| *s == Active));
    supervise(&domain, "/pilot", 2, Duration::from_secs(5));
    eventually("cromd to look after /pilot", || said(&domain, "/pilot").filter(|s| s.restarts == 0));
    // It falls twice: each time put back to work, and counted.
    for n in 1..=2 {
        falls.store(1, Ordering::SeqCst);
        // What it saw last, said if it never sees the restart (it failed once in a battery
        // and was never seen again: the next time, these say where it stopped).
        let deadline = Instant::now() + TIMEOUT;
        loop {
            let (s, l) = (said(&domain, "/pilot"), life(&domain, "/pilot"));
            if s.as_ref().is_some_and(|s| s.restarts == n && s.lost.is_none()) && l == Some(Active) {
                break;
            }
            let left = falls.load(Ordering::SeqCst);
            assert!(
                Instant::now() < deadline,
                "timed out waiting for restart {n}: last seen {s:?}, life {l:?}, falls left {left}"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
    }
    // A third time in the window: lost, and left down.
    falls.store(1, Ordering::SeqCst);
    let s = eventually("/pilot lost", || said(&domain, "/pilot").filter(|s| s.lost.is_some()));
    assert!(s.lost.as_deref().unwrap().contains("after 2 restart(s) in 60 s"), "{s:?}");
    std::thread::sleep(Duration::from_millis(300));
    assert_eq!(life(&domain, "/pilot"), Some(Unconfigured), "nothing more is tried");
    // Put back by hand: watched again, from nothing.
    for t in [crom::Transition::Configure, crom::Transition::Activate] {
        crom::manage::transition(&domain, "/pilot", t, Duration::from_secs(3)).unwrap();
    }
    eventually("/pilot watched again", || said(&domain, "/pilot").filter(|s| s.lost.is_none() && s.restarts == 0));
    // Taken aside on purpose: left there.
    crom::manage::transition(&domain, "/pilot", crom::Transition::Deactivate, Duration::from_secs(3)).unwrap();
    std::thread::sleep(Duration::from_millis(300));
    assert_eq!(life(&domain, "/pilot"), Some(Inactive));
    assert_eq!(said(&domain, "/pilot").unwrap().restarts, 0);
    // Without a table, nothing is looked after.
    crom::supervise::Table::remove(&domain).unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();
    eventually("the restarts to stop", || said(&domain, "/pilot").is_none().then_some(()));
    let _ = crom::manage::transition(&domain, "/pilot", crom::Transition::Shutdown, Duration::from_secs(3));
    pilot.join().unwrap();
}

// Verifies SR-36, SR-37.
#[test]
fn with_modes_a_fall_that_is_put_back_does_not_go_safe_and_one_that_is_lost_does() {
    if !real_time_permitted() {
        eprintln!("no real-time scheduling allowed here: a component cannot be made to fall only when told");
        return;
    }
    use crom::State::Active;
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    let falls = Arc::new(std::sync::atomic::AtomicU32::new(0));
    let pilot = faller(&f, "pilot", falls.clone());
    let stopper = runner(&f, "stopper", Arc::new(Mutex::new(0.0)));
    for n in ["/pilot", "/stopper"] {
        eventually(&format!("{n} to run"), || life(&domain, n).filter(|s| *s == Active));
    }
    supervise(&domain, "/pilot", 1, Duration::from_secs(5));
    crom::modes::Table::decode(
        "mode\tnominal\nactive\tnominal\t/pilot\nmode\tsafe_stop\nactive\tsafe_stop\t/stopper\n\
         within\t2000000000\nlost\t/pilot\tsafe_stop\n",
    )
    .unwrap()
    .write(&domain)
    .unwrap();
    crom_shm::Epoch::open(domain.shm_dir()).unwrap().ring_daemon();
    mode_is(&domain, 0, "nominal");
    // It falls once: put back, and the mode stays.
    falls.store(1, Ordering::SeqCst);
    eventually("the restart", || {
        said(&domain, "/pilot").filter(|s| s.restarts == 1 && life(&domain, "/pilot") == Some(Active))
    });
    std::thread::sleep(Duration::from_millis(300));
    let s = crom::modes::ModeStatus::read(&domain).unwrap();
    assert_eq!((s.asked.as_str(), s.phase), ("nominal", crom::modes::Phase::Reached), "{s:?}");
    // Once more: its restarts give up, and the rule takes the system to safe.
    falls.store(1, Ordering::SeqCst);
    let s = mode_is(&domain, 0, "safe_stop");
    assert!(s.cause.starts_with("rule lost /pilot: its restarts gave up: "), "{}", s.cause);
    assert_eq!(life(&domain, "/stopper"), Some(Active));
    crom::modes::Table::remove(&domain).unwrap();
    crom::supervise::Table::remove(&domain).unwrap();
    for n in ["/pilot", "/stopper"] {
        let _ = crom::manage::transition(&domain, n, crom::Transition::Shutdown, Duration::from_secs(3));
    }
    pilot.join().unwrap();
    stopper.join().unwrap();
}

// A component in a process of its own, that starts inactive: what systemd would restart.
#[test]
fn restart_worker_entry() {
    let Ok(dir) = std::env::var("CROMD_TEST_RESTART_DIR") else { return };
    let mut c = Component::builder("worker").domain(Domain::with_dir(DOMAIN, &dir).unwrap()).build().unwrap();
    c.start_in(crom::State::Inactive);
    c.on_transition(|_| Ok(()));
    let schedule = crom::Schedule::hz(100.0).max_cycles(60_000).handle_signals(false);
    let _ = c.run(schedule, (), |_, _| Ok(()));
    std::process::exit(3);
}

// Verifies SR-37.
#[test]
fn a_process_that_dies_and_comes_back_is_put_to_work_and_one_that_does_not_is_lost() {
    use crom::State::{Active, Inactive};
    let f = Fixture::new();
    let domain = Domain::with_dir(DOMAIN, &f.dir).unwrap();
    // Killed when dropped, whatever happens in the test: no process outlives it.
    struct Worker(std::process::Child);
    impl Drop for Worker {
        fn drop(&mut self) {
            let _ = self.0.kill();
            let _ = self.0.wait();
        }
    }
    let worker = || {
        Worker(
            std::process::Command::new(std::env::current_exe().unwrap())
                .args(["--exact", "restart_worker_entry", "--nocapture", "--test-threads=1"])
                .env("CROMD_TEST_RESTART_DIR", &f.dir)
                .stdout(std::process::Stdio::null())
                .stderr(std::process::Stdio::null())
                .spawn()
                .unwrap(),
        )
    };
    supervise(&domain, "/worker", 2, Duration::from_secs(1));
    let first = worker();
    eventually("/worker to wait", || life(&domain, "/worker").filter(|s| *s == Inactive));
    // Inactive from its start, on purpose: left as it is.
    std::thread::sleep(Duration::from_millis(300));
    assert_eq!(life(&domain, "/worker"), Some(Inactive));
    // Killed, and started again (as systemd would) within its grace: one restart, at work.
    drop(first);
    let second = worker();
    let s = eventually("/worker back at work", || {
        said(&domain, "/worker").filter(|s| s.restarts == 1 && life(&domain, "/worker") == Some(Active))
    });
    assert!(s.lost.is_none());
    // Killed, and nobody starts it again: lost once its grace is over.
    drop(second);
    let killed = Instant::now();
    let s = eventually("/worker lost", || said(&domain, "/worker").filter(|s| s.lost.is_some()));
    assert_eq!(s.lost.as_deref(), Some("its process did not come back in 1 s"));
    assert!(killed.elapsed() >= Duration::from_millis(900), "{:?}", killed.elapsed());
    crom::supervise::Table::remove(&domain).unwrap();
}

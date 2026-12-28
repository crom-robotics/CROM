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

//! Session tests between two peers in this process, over loopback TCP.
//! No router, no ROS, no multicast: nothing outside the test can interfere.

#![cfg(feature = "zenohc")]

use crom_zenoh::session::{Config, Congestion, Publisher, SampleKind, Session, SessionError};
use std::net::TcpListener;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError};
use std::sync::Arc;
use std::time::{Duration, Instant};

const TIMEOUT: Duration = Duration::from_secs(10);
const QUIET: Duration = Duration::from_millis(300);

#[derive(Debug, Clone, PartialEq)]
struct Got {
    key: String,
    payload: Vec<u8>,
    attachment: Option<Vec<u8>>,
    kind: SampleKind,
}

// A port nobody is listening on right now.
fn free_endpoint() -> String {
    let port = TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
    format!("tcp/127.0.0.1:{port}")
}

fn pair() -> (Session, Session) {
    // The port is free when we ask, but another test may take it first: try again.
    let (a, endpoint) = (0..10)
        .find_map(|_| {
            let endpoint = free_endpoint();
            Session::open(&Config::listening_peer(&endpoint)).ok().map(|s| (s, endpoint))
        })
        .expect("listening peer");
    let b = Session::open(&Config::connecting_peer(&endpoint)).expect("connecting peer");
    (a, b)
}

fn collect(session: &Session, key: &str) -> (crom_zenoh::session::Subscriber, Receiver<Got>) {
    let (tx, rx) = channel();
    let tx = std::sync::Mutex::new(tx);
    let sub = session
        .declare_subscriber(key, move |s| {
            let _ = tx.lock().unwrap().send(Got {
                key: s.key.to_string(),
                payload: s.payload.to_vec(),
                attachment: s.attachment.map(<[u8]>::to_vec),
                kind: s.kind,
            });
        })
        .unwrap();
    (sub, rx)
}

fn collect_liveliness(session: &Session, key: &str, history: bool) -> (crom_zenoh::session::Subscriber, Receiver<Got>) {
    let (tx, rx) = channel();
    let tx = std::sync::Mutex::new(tx);
    let sub = session
        .declare_liveliness_subscriber(key, history, move |s| {
            let _ = tx.lock().unwrap().send(Got {
                key: s.key.to_string(),
                payload: s.payload.to_vec(),
                attachment: s.attachment.map(<[u8]>::to_vec),
                kind: s.kind,
            });
        })
        .unwrap();
    (sub, rx)
}

// Publishes a probe until the subscriber sees it: the peers need a moment to connect.
fn wait_connected(publisher: &Publisher, rx: &Receiver<Got>) {
    let deadline = Instant::now() + TIMEOUT;
    loop {
        publisher.put(b"probe", None).unwrap();
        if rx.recv_timeout(Duration::from_millis(50)).is_ok() {
            break;
        }
        assert!(Instant::now() < deadline, "peers never connected");
    }
    // Drain probes still in flight.
    while rx.recv_timeout(QUIET).is_ok() {}
}

fn assert_silent(rx: &Receiver<Got>) {
    assert_eq!(rx.recv_timeout(QUIET), Err(RecvTimeoutError::Timeout));
}

#[test]
fn zid_is_hex_and_unique() {
    let (a, b) = pair();
    for z in [a.zid(), b.zid()] {
        assert!(!z.is_empty() && z.len() <= 32, "{z}");
        assert!(z.bytes().all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c)), "{z}");
    }
    assert_ne!(a.zid(), b.zid());
    assert_eq!(a.zid(), a.clone().zid());
}

#[test]
fn payload_and_attachment_arrive_intact() {
    let (a, b) = pair();
    let (_sub, rx) = collect(&b, "crom/test/data");
    let publisher = a.declare_publisher("crom/test/data").unwrap();
    wait_connected(&publisher, &rx);

    let big: Vec<u8> = (0..1_048_576u32).map(|i| (i % 251) as u8).collect();
    let cases: [(&[u8], Option<&[u8]>); 5] = [
        (b"hello", Some(b"meta")),
        (b"no attachment", None),
        (b"", Some(b"only attachment")),
        (b"empty attachment", Some(b"")),
        (&big, Some(&[0xff; 33])),
    ];
    for (payload, attachment) in cases {
        publisher.put(payload, attachment).unwrap();
        let got = rx.recv_timeout(TIMEOUT).expect("sample");
        assert_eq!(got.key, "crom/test/data");
        assert_eq!(got.kind, SampleKind::Put);
        assert_eq!(got.payload.len(), payload.len());
        assert!(got.payload == payload, "payload differs");
        // Zenoh does not distinguish an empty attachment from none.
        match attachment {
            Some(a) if !a.is_empty() => assert_eq!(got.attachment.as_deref(), Some(a)),
            _ => assert!(got.attachment.as_deref().map_or(true, <[u8]>::is_empty)),
        }
    }
    assert_silent(&rx);
}

// A lent value: counts its drops, so a double or missing free shows.
struct Lent {
    bytes: Vec<u8>,
    drops: Arc<AtomicUsize>,
}

impl AsRef<[u8]> for Lent {
    fn as_ref(&self) -> &[u8] {
        &self.bytes
    }
}

impl Drop for Lent {
    fn drop(&mut self) {
        self.drops.fetch_add(1, Ordering::SeqCst);
    }
}

fn dropped_once(drops: &AtomicUsize) {
    let deadline = Instant::now() + TIMEOUT;
    while drops.load(Ordering::SeqCst) == 0 {
        assert!(Instant::now() < deadline, "the lent value was never given back");
        std::thread::sleep(Duration::from_millis(1));
    }
    std::thread::sleep(QUIET);
    assert_eq!(drops.load(Ordering::SeqCst), 1, "given back more than once");
}

// A lent payload arrives as if copied, and is given back exactly once: to a remote peer,
// to a subscriber of the same session, and with nobody listening.
#[test]
fn a_lent_payload_arrives_intact_and_is_given_back_once() {
    let (a, b) = pair();
    let (_sub, rx) = collect(&b, "crom/test/lent");
    let (_local, local_rx) = collect(&a, "crom/test/lent");
    let publisher = a.declare_publisher("crom/test/lent").unwrap();
    wait_connected(&publisher, &rx);
    while local_rx.recv_timeout(QUIET).is_ok() {}
    for len in [0usize, 1, 16 * 1024, 1_048_576, 9_830_400] {
        let bytes: Vec<u8> = (0..len).map(|i| (i % 253) as u8).collect();
        let drops = Arc::new(AtomicUsize::new(0));
        publisher.put_owned(Lent { bytes: bytes.clone(), drops: drops.clone() }, Some(b"att")).unwrap();
        for (side, got) in [
            ("remote", rx.recv_timeout(TIMEOUT).expect("remote")),
            ("local", local_rx.recv_timeout(TIMEOUT).expect("local")),
        ] {
            // What came instead, if not this: a late or repeated message, or damaged bytes.
            let first = got.payload.iter().zip(&bytes).position(|(a, b)| a != b);
            assert!(
                got.payload == bytes,
                "{side}: payload of {len} bytes differs: {} bytes came, first different at {first:?}",
                got.payload.len()
            );
            assert_eq!(got.attachment.as_deref(), Some(&b"att"[..]));
        }
        dropped_once(&drops);
    }
    let nobody = a.declare_publisher("crom/test/nobody").unwrap();
    let drops = Arc::new(AtomicUsize::new(0));
    nobody.put_owned(Lent { bytes: vec![7; 100_000], drops: drops.clone() }, None).unwrap();
    dropped_once(&drops);
    assert_silent(&rx);
}

// Many lent puts from several threads: every one is given back, none twice.
#[test]
fn lent_payloads_from_many_threads_are_all_given_back() {
    let (a, b) = pair();
    let (_sub, rx) = collect(&b, "crom/test/lent_many");
    let publisher = a.declare_publisher("crom/test/lent_many").unwrap();
    wait_connected(&publisher, &rx);
    let drops = Arc::new(AtomicUsize::new(0));
    std::thread::scope(|s| {
        for t in 0..4u8 {
            let (publisher, drops) = (&publisher, drops.clone());
            s.spawn(move || {
                for _ in 0..250 {
                    publisher.put_owned(Lent { bytes: vec![t; 32 * 1024], drops: drops.clone() }, None).unwrap();
                }
            });
        }
    });
    let deadline = Instant::now() + TIMEOUT;
    while drops.load(Ordering::SeqCst) < 1000 {
        assert!(Instant::now() < deadline, "given back {} of 1000", drops.load(Ordering::SeqCst));
        std::thread::sleep(Duration::from_millis(5));
    }
    std::thread::sleep(QUIET);
    assert_eq!(drops.load(Ordering::SeqCst), 1000);
    let mut got = 0;
    while let Ok(g) = rx.recv_timeout(QUIET) {
        assert!(g.payload.len() == 32 * 1024 && g.payload.iter().all(|b| *b == g.payload[0]));
        got += 1;
    }
    assert!(got > 0);
}

// The raw subscriber hands over the payload uncopied; reading it gives the same bytes.
#[test]
fn raw_subscriber_reads_the_payload_itself() {
    let (a, b) = pair();
    let (tx, rx) = channel();
    let tx = std::sync::Mutex::new(tx);
    let _raw = b
        .declare_subscriber_raw("crom/test/raw", move |s| {
            // Whole, a prefix, and into a buffer larger than the payload.
            let whole = s.payload.to_vec();
            let mut prefix = [0xaau8; 4];
            let n_prefix = s.payload.read_into(&mut prefix);
            let mut big = vec![0xaau8; s.payload.len() + 8];
            let n_big = s.payload.read_into(&mut big);
            let report = (
                s.payload.len(),
                s.payload.is_empty(),
                whole,
                prefix,
                n_prefix,
                n_big,
                big,
                s.attachment.map(<[u8]>::to_vec),
            );
            let _ = tx.lock().unwrap().send(report);
        })
        .unwrap();
    let (_plain, plain_rx) = collect(&b, "crom/test/raw");
    let publisher = a.declare_publisher("crom/test/raw").unwrap();
    wait_connected(&publisher, &plain_rx);
    while rx.recv_timeout(QUIET).is_ok() {}

    let large: Vec<u8> = (0..3_000_000u32).map(|i| (i % 253) as u8).collect();
    for payload in [&b"hello raw"[..], &b""[..], &b"abc"[..], &large[..]] {
        publisher.put(payload, Some(b"meta")).unwrap();
        let (len, empty, whole, prefix, n_prefix, n_big, big, attachment) =
            rx.recv_timeout(TIMEOUT).expect("raw sample");
        assert_eq!((len, empty), (payload.len(), payload.is_empty()));
        assert!(whole == payload, "payload of {} bytes differs", payload.len());
        let expect_prefix = payload.len().min(4);
        assert_eq!(n_prefix, expect_prefix);
        assert_eq!(prefix[..expect_prefix], payload[..expect_prefix]);
        assert!(prefix[expect_prefix..].iter().all(|b| *b == 0xaa), "bytes past what was read are untouched");
        assert_eq!(n_big, payload.len());
        assert!(big[..n_big] == *payload && big[n_big..].iter().all(|b| *b == 0xaa));
        assert_eq!(attachment.as_deref(), Some(&b"meta"[..]));
        // The ordinary subscriber on the same key sees the same sample.
        assert!(plain_rx.recv_timeout(TIMEOUT).unwrap().payload == payload);
    }
    assert!(matches!(b.declare_subscriber_raw("a//b", |_| {}), Err(SessionError::DeclareFailed(_))));
}

#[test]
fn samples_keep_their_order() {
    let (a, b) = pair();
    let (_sub, rx) = collect(&b, "crom/test/order");
    let publisher = a.declare_publisher("crom/test/order").unwrap();
    wait_connected(&publisher, &rx);
    for i in 0..500u32 {
        publisher.put(&i.to_le_bytes(), None).unwrap();
    }
    for i in 0..500u32 {
        let got = rx.recv_timeout(TIMEOUT).unwrap_or_else(|_| panic!("sample {i} missing"));
        assert_eq!(got.payload, i.to_le_bytes());
    }
    assert_silent(&rx);
}

// Puts `n` samples of 64 KiB as fast as it can to a subscriber that takes 1 ms each, and
// returns how many arrived: the link is congested all along (D-175).
fn congested(congestion: Congestion, key: &str, n: u32) -> u32 {
    let (a, b) = pair();
    let (tx, rx) = channel();
    let tx = std::sync::Mutex::new(tx);
    let _sub = b
        .declare_subscriber(key, move |s| {
            if s.payload.len() > 8 {
                std::thread::sleep(Duration::from_millis(1));
            }
            let _ = tx.lock().unwrap().send(Got {
                key: s.key.to_string(),
                payload: s.payload.get(..4).map_or_else(Vec::new, <[u8]>::to_vec),
                attachment: None,
                kind: s.kind,
            });
        })
        .unwrap();
    let publisher = a.declare_publisher_with(key, congestion).unwrap();
    wait_connected(&publisher, &rx);
    let mut body = vec![0u8; 64 << 10];
    for i in 0..n {
        body[..4].copy_from_slice(&i.to_le_bytes());
        publisher.put(&body, None).unwrap();
    }
    let (mut got, mut last) = (0u32, None);
    while let Ok(sample) = rx.recv_timeout(Duration::from_secs(3)) {
        let i = u32::from_le_bytes(sample.payload[..4].try_into().unwrap());
        assert!(last.map_or(true, |l| i > l), "{i} after {last:?}: never out of order");
        last = Some(i);
        got += 1;
    }
    got
}

#[test]
fn a_blocking_publisher_loses_nothing_on_a_congested_link_and_a_dropping_one_does() {
    // Blocking: the put waits for room, every sample arrives, in order.
    assert_eq!(congested(Congestion::Block, "crom/test/block", 1500), 1500);
    // Dropping (Zenoh's default): what waits for room is dropped.
    let got = congested(Congestion::Drop, "crom/test/drop", 1500);
    assert!(got < 1500, "nothing was dropped: {got}");
}

#[test]
fn wildcard_subscription_and_key_isolation() {
    let (a, b) = pair();
    let (_all, rx_all) = collect(&b, "crom/wild/**");
    let (_one, rx_one) = collect(&b, "crom/wild/x");
    let px = a.declare_publisher("crom/wild/x").unwrap();
    let py = a.declare_publisher("crom/wild/deep/y").unwrap();
    let outside = a.declare_publisher("crom/other").unwrap();
    wait_connected(&px, &rx_all);
    while rx_one.recv_timeout(QUIET).is_ok() {}

    py.put(b"y", None).unwrap();
    outside.put(b"z", None).unwrap();
    px.put(b"x", None).unwrap();
    let first = rx_all.recv_timeout(TIMEOUT).unwrap();
    let second = rx_all.recv_timeout(TIMEOUT).unwrap();
    assert_eq!((first.key.as_str(), second.key.as_str()), ("crom/wild/deep/y", "crom/wild/x"));
    assert_silent(&rx_all);
    assert_eq!(rx_one.recv_timeout(TIMEOUT).unwrap().payload, b"x");
    assert_silent(&rx_one);
}

#[test]
fn same_session_delivers_to_its_own_subscriber() {
    let (a, _b) = pair();
    let (_sub, rx) = collect(&a, "crom/test/local");
    let publisher = a.declare_publisher("crom/test/local").unwrap();
    publisher.put(b"local", None).unwrap();
    assert_eq!(rx.recv_timeout(TIMEOUT).unwrap().payload, b"local");
}

#[test]
fn dropping_a_subscriber_stops_and_frees_its_callback() {
    let (a, b) = pair();
    let (_keep, rx_keep) = collect(&b, "crom/test/drop");
    let alive = Arc::new(());
    let calls = Arc::new(AtomicUsize::new(0));
    let (alive2, calls2) = (alive.clone(), calls.clone());
    let sub = b
        .declare_subscriber("crom/test/drop", move |_| {
            let _keep = &alive2;
            calls2.fetch_add(1, Ordering::SeqCst);
        })
        .unwrap();
    let publisher = a.declare_publisher("crom/test/drop").unwrap();
    wait_connected(&publisher, &rx_keep);
    assert!(calls.load(Ordering::SeqCst) >= 1);
    assert_eq!(Arc::strong_count(&alive), 2);

    drop(sub);
    assert_eq!(Arc::strong_count(&alive), 1, "the closure must be dropped with the subscriber");
    let before = calls.load(Ordering::SeqCst);
    publisher.put(b"after", None).unwrap();
    assert_eq!(rx_keep.recv_timeout(TIMEOUT).unwrap().payload, b"after");
    assert_eq!(calls.load(Ordering::SeqCst), before, "no call after drop");
}

#[test]
fn a_panicking_callback_does_not_take_the_process_down() {
    let (a, b) = pair();
    let (_sub, rx) = collect(&b, "crom/test/panic");
    let _bad = b
        .declare_subscriber("crom/test/panic", |s| {
            if s.payload == b"boom" {
                panic!("expected test panic");
            }
        })
        .unwrap();
    let publisher = a.declare_publisher("crom/test/panic").unwrap();
    wait_connected(&publisher, &rx);
    publisher.put(b"boom", None).unwrap();
    publisher.put(b"still alive", None).unwrap();
    assert_eq!(rx.recv_timeout(TIMEOUT).unwrap().payload, b"boom");
    assert_eq!(rx.recv_timeout(TIMEOUT).unwrap().payload, b"still alive");
}

#[test]
fn liveliness_tokens_appear_and_disappear() {
    let (a, b) = pair();
    let key = "@ros2_lv/0/abc/0/0/NN/%/%/crom_node";
    let (_sub, rx) = collect_liveliness(&b, "@ros2_lv/**", false);
    // Give the peers time to connect before the token exists.
    let (_s, probe_rx) = collect(&b, "crom/test/probe");
    wait_connected(&a.declare_publisher("crom/test/probe").unwrap(), &probe_rx);

    let token = a.declare_token(key).unwrap();
    let got = rx.recv_timeout(TIMEOUT).expect("token appearing");
    assert_eq!((got.key.as_str(), got.kind), (key, SampleKind::Put));
    assert_silent(&rx);

    drop(token);
    let got = rx.recv_timeout(TIMEOUT).expect("token disappearing");
    assert_eq!((got.key.as_str(), got.kind), (key, SampleKind::Delete));
    assert_silent(&rx);
}

#[test]
fn liveliness_history_reports_tokens_declared_before() {
    let (a, b) = pair();
    let (_s, probe_rx) = collect(&b, "crom/test/probe");
    wait_connected(&a.declare_publisher("crom/test/probe").unwrap(), &probe_rx);
    let _t1 = a.declare_token("@ros2_lv/0/abc/0/0/NN/%/%/one").unwrap();
    let _t2 = a.declare_token("@ros2_lv/0/abc/1/1/NN/%/%/two").unwrap();
    std::thread::sleep(QUIET);

    let (_with, rx_with) = collect_liveliness(&b, "@ros2_lv/**", true);
    let mut seen = vec![rx_with.recv_timeout(TIMEOUT).unwrap().key, rx_with.recv_timeout(TIMEOUT).unwrap().key];
    seen.sort();
    assert_eq!(seen, ["@ros2_lv/0/abc/0/0/NN/%/%/one", "@ros2_lv/0/abc/1/1/NN/%/%/two"]);
    assert_silent(&rx_with);

    let (_without, rx_without) = collect_liveliness(&b, "@ros2_lv/**", false);
    assert_silent(&rx_without);
}

#[test]
fn losing_the_session_withdraws_its_tokens() {
    let (a, b) = pair();
    let (_s, probe_rx) = collect(&a, "crom/test/probe");
    wait_connected(&b.declare_publisher("crom/test/probe").unwrap(), &probe_rx);
    let (_sub, rx) = collect_liveliness(&a, "@ros2_lv/**", false);
    let token = b.declare_token("@ros2_lv/0/abc/0/0/NN/%/%/gone").unwrap();
    assert_eq!(rx.recv_timeout(TIMEOUT).unwrap().kind, SampleKind::Put);
    // The token keeps the session alive; dropping both closes it.
    drop(token);
    assert_eq!(rx.recv_timeout(TIMEOUT).unwrap().kind, SampleKind::Delete);
    drop(b);
    assert_silent(&rx);
}

#[test]
fn handles_outlive_the_session_value() {
    let (a, b) = pair();
    let (sub, rx) = collect(&b, "crom/test/outlive");
    let publisher = a.declare_publisher("crom/test/outlive").unwrap();
    // The handles keep their sessions open.
    drop(a);
    drop(b);
    wait_connected(&publisher, &rx);
    publisher.put(b"still open", None).unwrap();
    assert_eq!(rx.recv_timeout(TIMEOUT).unwrap().payload, b"still open");
    drop(sub);
    drop(publisher);
}

#[test]
fn invalid_arguments_are_errors() {
    let (a, _b) = pair();
    for bad in ["", "a//b", "/a", "a/", "a b#", "a/**/**"] {
        match a.declare_publisher(bad) {
            Err(SessionError::DeclareFailed(k)) => assert_eq!(k, bad),
            Ok(_) => panic!("publisher on {bad:?} should fail"),
            Err(e) => panic!("{bad:?}: unexpected {e}"),
        }
        assert!(matches!(a.declare_token(bad), Err(SessionError::DeclareFailed(_))), "{bad:?}");
        assert!(matches!(a.declare_subscriber(bad, |_| {}), Err(SessionError::DeclareFailed(_))), "{bad:?}");
        assert!(
            matches!(a.declare_liveliness_subscriber(bad, true, |_| {}), Err(SessionError::DeclareFailed(_))),
            "{bad:?}"
        );
    }
    assert_eq!(a.declare_publisher("a\0b").err(), Some(SessionError::InteriorNul("a\0b".into())));
    assert!(matches!(a.declare_token("a\0"), Err(SessionError::InteriorNul(_))));
    assert!(matches!(a.declare_subscriber("\0", |_| {}), Err(SessionError::InteriorNul(_))));
}

// A failed declaration must still free the callback.
#[test]
fn failed_subscription_frees_its_callback() {
    let (a, _b) = pair();
    let alive = Arc::new(());
    let alive2 = alive.clone();
    let r = a.declare_subscriber("a//b", move |_| {
        let _keep = &alive2;
    });
    assert!(r.is_err());
    assert_eq!(Arc::strong_count(&alive), 1);
}

#[test]
fn invalid_configuration_names_the_entry() {
    let endpoint = free_endpoint();
    let bad_mode = Config::listening_peer(&endpoint).set("mode", "\"bogus\"");
    assert_eq!(Session::open(&bad_mode).err(), Some(SessionError::InvalidConfig("mode".into())));
    let bad_key = Config::listening_peer(&endpoint).set("no/such/key", "1");
    assert_eq!(Session::open(&bad_key).err(), Some(SessionError::InvalidConfig("no/such/key".into())));
    let bad_json = Config::new().set("listen/endpoints", "[not json");
    assert_eq!(Session::open(&bad_json).err(), Some(SessionError::InvalidConfig("listen/endpoints".into())));
    let nul = Config::new().set("mode", "\"peer\"\0");
    assert!(matches!(Session::open(&nul), Err(SessionError::InteriorNul(_))));
}

#[test]
fn publishing_from_several_threads() {
    let (a, b) = pair();
    let (_sub, rx) = collect(&b, "crom/test/threads");
    let publisher = Arc::new(a.declare_publisher("crom/test/threads").unwrap());
    wait_connected(&publisher, &rx);
    let threads: Vec<_> = (0..4u8)
        .map(|t| {
            let p = publisher.clone();
            std::thread::spawn(move || {
                for i in 0..100u8 {
                    p.put(&[t, i], None).unwrap();
                }
            })
        })
        .collect();
    for t in threads {
        t.join().unwrap();
    }
    let mut next = [0u8; 4];
    for _ in 0..400 {
        let got = rx.recv_timeout(TIMEOUT).expect("sample");
        let (t, i) = (got.payload[0] as usize, got.payload[1]);
        assert_eq!(i, next[t], "thread {t} out of order");
        next[t] += 1;
    }
    assert_eq!(next, [100; 4]);
    assert_silent(&rx);
}

#[derive(Debug, Clone, PartialEq)]
enum Answer {
    Got { ok: bool, payload: Vec<u8>, attachment: Option<Vec<u8>> },
    // No more answers will come.
    Done,
}

// Tells when the closure of a query is dropped.
struct TellDone(std::sync::Mutex<std::sync::mpsc::Sender<Answer>>);

impl Drop for TellDone {
    fn drop(&mut self) {
        let _ = self.0.lock().unwrap().send(Answer::Done);
    }
}

fn ask(session: &Session, key: &str, payload: &[u8], attachment: Option<&[u8]>) -> Receiver<Answer> {
    let (tx, rx) = channel();
    let done = TellDone(std::sync::Mutex::new(tx.clone()));
    let tx = std::sync::Mutex::new(tx);
    session
        .get(key, payload, attachment, Some(TIMEOUT), move |r| {
            let _keep = &done;
            let _ = tx.lock().unwrap().send(Answer::Got {
                ok: r.ok,
                payload: r.payload.to_vec(),
                attachment: r.attachment.map(<[u8]>::to_vec),
            });
        })
        .unwrap();
    rx
}

// Everything a query got until it was done.
fn answers(rx: &Receiver<Answer>) -> Vec<Answer> {
    let mut all = Vec::new();
    loop {
        match rx.recv_timeout(TIMEOUT * 2).expect("the query never finished") {
            Answer::Done => return all,
            got => all.push(got),
        }
    }
}

fn good(payload: &[u8], attachment: Option<&[u8]>) -> Answer {
    Answer::Got { ok: true, payload: payload.to_vec(), attachment: attachment.map(<[u8]>::to_vec) }
}

// Asks until the queryable of the other peer answers: the peers need a moment to connect.
fn wait_queryable(session: &Session, key: &str) {
    let deadline = Instant::now() + TIMEOUT;
    while !answers(&ask(session, key, b"probe", None)).iter().any(|a| matches!(a, Answer::Got { ok: true, .. })) {
        assert!(Instant::now() < deadline, "the queryable never answered");
        std::thread::sleep(Duration::from_millis(20));
    }
}

#[test]
fn a_query_is_answered_in_its_callback_with_payload_and_attachment() {
    let (a, b) = pair();
    let key = "crom/test/query/echo";
    let _queryable = b
        .declare_queryable(key, move |q| {
            let mut answer = b"echo:".to_vec();
            answer.extend_from_slice(q.payload);
            let kept = q.keep().expect("a query that can be kept");
            kept.reply("crom/test/query/echo", &answer, q.attachment).unwrap();
        })
        .unwrap();
    wait_queryable(&a, key);
    assert_eq!(answers(&ask(&a, key, b"hello", Some(b"meta"))), [good(b"echo:hello", Some(b"meta"))]);
    // Without attachment, and with nothing to say.
    assert_eq!(answers(&ask(&a, key, b"", None)), [good(b"echo:", None)]);
    // A large one travels whole.
    let large: Vec<u8> = (0..300_000u32).map(|i| i as u8).collect();
    let got = answers(&ask(&a, key, &large, None));
    assert_eq!(got.len(), 1);
    assert!(matches!(&got[0], Answer::Got { ok: true, payload, .. } if payload[5..] == large[..]));
}

#[test]
fn a_query_is_answered_later_from_another_thread() {
    let (a, b) = pair();
    let key = "crom/test/query/later";
    let (tx, pending) = channel();
    let tx = std::sync::Mutex::new(tx);
    let _queryable = b
        .declare_queryable(key, move |q| {
            let _ = tx.lock().unwrap().send((q.payload.to_vec(), q.keep()));
        })
        .unwrap();
    // The probes are answered at once, to know that the peers see each other.
    let worker = std::thread::spawn(move || {
        let mut held = Vec::new();
        while let Ok((payload, query)) = pending.recv_timeout(TIMEOUT) {
            let query = query.expect("a query that can be kept");
            match payload.as_slice() {
                b"probe" => query.reply("crom/test/query/later", b"ready", None).unwrap(),
                b"hold" => held.push(query),
                b"release" => {
                    // The ones that were waiting, oldest first, each with two answers.
                    for (n, waiting) in held.drain(..).enumerate() {
                        waiting.reply("crom/test/query/later", format!("first {n}").as_bytes(), None).unwrap();
                        waiting.reply("crom/test/query/later", format!("second {n}").as_bytes(), None).unwrap();
                    }
                    query.reply("crom/test/query/later", b"released", None).unwrap();
                }
                b"forget" => drop(query),
                _ => return,
            }
        }
    });
    wait_queryable(&a, key);
    let (one, two) = (ask(&a, key, b"hold", None), ask(&a, key, b"hold", None));
    // Nothing arrives while the queries are held.
    assert_eq!(one.recv_timeout(QUIET), Err(RecvTimeoutError::Timeout));
    assert_eq!(two.recv_timeout(QUIET), Err(RecvTimeoutError::Timeout));
    assert_eq!(answers(&ask(&a, key, b"release", None)), [good(b"released", None)]);
    let mut got = [answers(&one), answers(&two)];
    got.sort_by_key(|a| format!("{a:?}"));
    assert_eq!(got[0], [good(b"first 0", None), good(b"second 0", None)]);
    assert_eq!(got[1], [good(b"first 1", None), good(b"second 1", None)]);
    // A query that is let go without an answer ends with none: nobody waits for ever.
    assert_eq!(answers(&ask(&a, key, b"forget", None)), []);
    let _ = answers(&ask(&a, key, b"stop", None));
    worker.join().unwrap();
}

#[test]
fn every_queryable_of_a_key_answers_and_none_means_no_answer() {
    let (a, b) = pair();
    let key = "crom/test/query/many";
    // Nobody answers this key: the query ends by itself, with nothing that is an answer.
    let nobody = answers(&ask(&a, "crom/test/query/nobody", b"anyone?", None));
    assert!(nobody.iter().all(|a| matches!(a, Answer::Got { ok: false, .. })), "{nobody:?}");

    let first = b.declare_queryable(key, |q| {
        let _ = q.keep().map(|k| k.reply("crom/test/query/many", b"from b", None));
    });
    let second = a.declare_queryable(key, |q| {
        let _ = q.keep().map(|k| k.reply("crom/test/query/many", b"from a", None));
    });
    let (first, _second) = (first.unwrap(), second.unwrap());
    wait_queryable(&a, key);
    let deadline = Instant::now() + TIMEOUT;
    loop {
        let mut got = answers(&ask(&a, key, b"who?", None));
        got.sort_by_key(|a| format!("{a:?}"));
        if got == [good(b"from a", None), good(b"from b", None)] {
            break;
        }
        assert!(Instant::now() < deadline, "both queryables never answered: {got:?}");
    }
    // One of them leaves: only the other answers.
    drop(first);
    let deadline = Instant::now() + TIMEOUT;
    while answers(&ask(&a, key, b"who?", None)) != [good(b"from a", None)] {
        assert!(Instant::now() < deadline, "a queryable that is gone still answers");
    }
}

#[test]
fn dropping_a_queryable_frees_its_callback_and_a_panic_in_it_is_contained() {
    let (a, b) = pair();
    let key = "crom/test/query/drop";
    let alive = Arc::new(());
    let calls = Arc::new(AtomicUsize::new(0));
    let (alive2, calls2) = (alive.clone(), calls.clone());
    let queryable = b
        .declare_queryable(key, move |q| {
            let _keep = &alive2;
            calls2.fetch_add(1, Ordering::SeqCst);
            if q.payload == b"boom" {
                panic!("expected test panic");
            }
            let _ = q.keep().map(|k| k.reply("crom/test/query/drop", b"fine", None));
        })
        .unwrap();
    wait_queryable(&a, key);
    assert_eq!(Arc::strong_count(&alive), 2);
    // The query whose callback panics gets no answer, and ends; the next one is answered.
    assert_eq!(answers(&ask(&a, key, b"boom", None)), []);
    assert_eq!(answers(&ask(&a, key, b"again", None)), [good(b"fine", None)]);

    drop(queryable);
    assert_eq!(Arc::strong_count(&alive), 1, "the closure must be dropped with the queryable");
    let before = calls.load(Ordering::SeqCst);
    let after = answers(&ask(&a, key, b"anyone?", None));
    assert!(after.iter().all(|a| matches!(a, Answer::Got { ok: false, .. })), "{after:?}");
    assert_eq!(calls.load(Ordering::SeqCst), before, "no call after drop");
}

#[test]
fn queries_and_queryables_that_cannot_be_are_refused_and_free_their_callbacks() {
    let (a, _b) = pair();
    let alive = Arc::new(());
    for bad in ["", "a//b", "with\0nul"] {
        let keep = alive.clone();
        let refused = a.declare_queryable(bad, move |_| {
            let _keep = &keep;
        });
        assert!(refused.is_err(), "{bad:?}");
        let keep = alive.clone();
        let refused = a.get(bad, b"x", None, None, move |_| {
            let _keep = &keep;
        });
        assert!(refused.is_err(), "{bad:?}");
    }
    assert_eq!(Arc::strong_count(&alive), 1, "a refused declaration kept its closure");
    assert!(matches!(a.get("a//b", b"", None, None, |_| {}), Err(SessionError::QueryFailed(k)) if k == "a//b"));
}

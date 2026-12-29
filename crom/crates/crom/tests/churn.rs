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

//! Components made and dropped in a loop leave nothing behind (found by the stress bench,
//! D-164, `churn`).

use crom::testing::msg::{AddTwoInts, AddTwoIntsRequest};
use crom::{Component, Options};
use std::time::Duration;

const TYPE: &str = "std_msgs/msg/UInt8MultiArray";

// A message of the type: CDR header, no dims, offset 0, no data.
fn message() -> Vec<u8> {
    vec![0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
}

// What is in the records of the domain, by file name.
fn records(domain: &crom::Domain) -> Vec<String> {
    let mut found: Vec<String> = std::fs::read_dir(domain.endpoints_dir())
        .map(|d| d.flatten().map(|e| e.file_name().to_string_lossy().into_owned()).collect())
        .unwrap_or_default();
    found.sort();
    found
}

#[test]
fn a_component_dropped_leaves_no_record_behind() {
    let t = crom::testing::TestDomain::new();
    let domain = t.domain();
    let mut server = Component::builder("server").domain(domain.clone()).build().unwrap();
    let mut serving = server.serve::<AddTwoInts>("/sum").unwrap();
    let mut writer = Component::builder("writer").domain(domain.clone()).build().unwrap();
    let mut data = writer.connect_out_bytes("/data", TYPE, Options::default().local()).unwrap();
    data.set(&message()).unwrap();
    let before = records(&domain);
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let serve = {
        let stop = stop.clone();
        std::thread::spawn(move || {
            while !stop.load(std::sync::atomic::Ordering::SeqCst) {
                let _ =
                    serving.serve(|r: &AddTwoIntsRequest| crom::testing::msg::AddTwoIntsResponse { sum: r.a + r.b });
                std::thread::sleep(Duration::from_millis(1));
            }
        })
    };
    for i in 0..100 {
        let mut c = Component::builder(&format!("eph{}", i % 4)).domain(domain.clone()).build().unwrap();
        let o = Options { history: 4, ..Options::default().local() };
        let mut out = c.connect_out_bytes("/e", TYPE, o).unwrap();
        out.set(&message()).unwrap();
        let mut input = c.connect_in_bytes("/data", TYPE, Options::default().local()).unwrap();
        let _ = input.take().unwrap();
        let mut client = c.client::<AddTwoInts>("/sum").unwrap();
        assert_eq!(client.ask_within(&AddTwoIntsRequest { a: i, b: 1 }, Duration::from_secs(5)).unwrap().sum, i + 1);
        drop((out, input, client, c));
        // Dropped: every record of it is gone at once, not when a thread gets to it. What is
        // left is the server's reply topic for it (D-171), which goes when the server looks.
        let left: Vec<String> = records(&domain).into_iter().filter(|r| !before.contains(r)).collect();
        let theirs = crom_core::endpoint::scan(&domain.endpoints_dir()).unwrap();
        for name in &left {
            let record = theirs.iter().find(|(path, _)| path.ends_with(name)).and_then(|(_, r)| r.as_ref().ok());
            assert!(
                record.map_or(true, |r| r.node == "server" && r.topic.starts_with("/sum/_crom_reply/")),
                "after life {i}: {record:?}"
            );
        }
        let start = std::time::Instant::now();
        while records(&domain) != before {
            assert!(start.elapsed() < Duration::from_secs(5), "after life {i}: {:?}", records(&domain));
            std::thread::sleep(Duration::from_millis(1));
        }
    }
    stop.store(true, std::sync::atomic::Ordering::SeqCst);
    serve.join().unwrap();
}

// Clients born and dying in several threads at once, each asking once, while another asks
// without end: every request is answered.
#[test]
fn every_client_born_while_others_come_and_go_is_answered() {
    let t = crom::testing::TestDomain::new();
    let domain = t.domain();
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let server = {
        let (domain, stop) = (domain.clone(), stop.clone());
        std::thread::spawn(move || {
            let mut c = Component::builder("server").domain(domain).build().unwrap();
            let o = Options { history: 256, max_readers: 48, ..Options::default().local() };
            let mut serving = c.serve_with::<AddTwoInts>("/sum", o).unwrap();
            while !stop.load(std::sync::atomic::Ordering::SeqCst) {
                let n =
                    serving.serve(|r: &AddTwoIntsRequest| crom::testing::msg::AddTwoIntsResponse { sum: r.a + r.b });
                if n.unwrap() == 0 {
                    let _ = serving.wait(Duration::from_millis(5));
                }
            }
        })
    };
    let lives: Vec<_> = (0..6)
        .map(|k| {
            let domain = domain.clone();
            std::thread::spawn(move || {
                let mut lost = Vec::new();
                for i in 0..40 {
                    let mut c = Component::builder(&format!("c{k}_{}", i % 3)).domain(domain.clone()).build().unwrap();
                    let mut client = c.client::<AddTwoInts>("/sum").unwrap();
                    match client.ask_within(&AddTwoIntsRequest { a: i, b: k }, Duration::from_secs(3)) {
                        Ok(r) => assert_eq!(r.sum, i + k),
                        Err(e) => lost.push(format!("thread {k} life {i}: {e}")),
                    }
                }
                lost
            })
        })
        .collect();
    let lost: Vec<String> = lives.into_iter().flat_map(|h| h.join().unwrap()).collect();
    stop.store(true, std::sync::atomic::Ordering::SeqCst);
    server.join().unwrap();
    assert!(lost.is_empty(), "{} of 240 not answered: {lost:?}", lost.len());
}

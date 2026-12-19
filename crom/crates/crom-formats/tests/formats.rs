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

//! The formats as a tool outside `crom` uses them: only through `crom_formats` (D-125).

use crom_formats::{blackbox, mcap, trace};
use std::ops::ControlFlow;

fn file(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("crom-formats-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    dir.join(name)
}

fn channel(topic: &str, ros_type: &str) -> mcap::Channel {
    mcap::Channel {
        topic: topic.into(),
        ros_type: ros_type.into(),
        definition: "string data\n".into(),
        qos: mcap::Qos { depth: 3, reliable: true, transient_local: false },
        type_hash: "RIHS01_00".into(),
    }
}

#[test]
fn a_recording_is_written_read_and_told_and_a_cut_one_is_read_as_far_as_it_goes() {
    let path = file("two.mcap");
    let mut bag = mcap::BagWriter::new(std::fs::File::create(&path).unwrap(), "test").unwrap();
    let a = bag.add_channel(channel("/a", "t/msg/Text")).unwrap();
    let b = bag.add_channel(channel("/b", "t/msg/Other")).unwrap();
    for i in 0..5u32 {
        bag.write(a, i, 1_000 + u64::from(i), 1_000 + u64::from(i), &[i as u8; 8]).unwrap();
    }
    bag.write(b, 0, 2_000, 2_000, &[7; 100]).unwrap();
    bag.finish().unwrap();
    let path = path.to_str().unwrap();

    // What it holds, as `crom bag info` and `ros2 bag info` say it.
    let info = mcap::info(path).unwrap();
    assert!(info.complete);
    assert_eq!((info.messages, info.start_ns, info.end_ns), (6, 1_000, 2_000));
    let topics: Vec<_> = info.topics.iter().map(|t| (t.topic.as_str(), t.ros_type.as_str(), t.messages)).collect();
    assert_eq!(topics, [("/a", "t/msg/Text", 5), ("/b", "t/msg/Other", 1)]);
    assert_eq!(info.topics[1].largest, 100);
    assert_eq!(info.topics[0].qos, mcap::Qos { depth: 3, reliable: true, transient_local: false });

    // Record by record; a reader may stop when it has enough.
    let mut seen = Vec::new();
    let complete = mcap::read_file(path, |record| {
        if let mcap::Record::Message { channel, seq, data, .. } = record {
            seen.push((channel, seq, data.len()));
            if seen.len() == 3 {
                return Ok(ControlFlow::Break(()));
            }
        }
        Ok(ControlFlow::Continue(()))
    })
    .unwrap();
    assert!(complete);
    assert_eq!(seen, [(a, 0, 8), (a, 1, 8), (a, 2, 8)]);

    // Cut short (a recorder that died): what is there is read, and it says so.
    let whole = std::fs::read(path).unwrap();
    let cut = file("cut.mcap");
    std::fs::write(&cut, &whole[..whole.len() / 2]).unwrap();
    let info = mcap::info(cut.to_str().unwrap()).unwrap();
    assert!(!info.complete && info.messages < 6, "{info:?}");

    // Not a recording at all.
    let other = file("other.mcap");
    std::fs::write(&other, b"not an mcap file").unwrap();
    assert!(mcap::info(other.to_str().unwrap()).is_err());
    assert!(mcap::info(file("missing.mcap").to_str().unwrap()).is_err());
    let _ = std::fs::remove_dir_all(file("x").parent().unwrap());
}

fn rec(row: &str, start: u64, end: u64) -> crom::traces::Rec {
    crom::traces::Rec { row: row.into(), start, end, scheduled: None, pid: 0 }
}

#[test]
fn traces_go_out_as_yaets_and_perfetto_and_come_back() {
    let recs = vec![rec("/planner", 1_000, 3_000), rec("/planner:plan step", 1_500, 2_500), rec("/ctrl", 4_000, 4_100)];
    let yaets = trace::to_yaets(&recs);
    assert_eq!(yaets, "/planner 0 2000\n/planner:plan_step 500 1500\n/ctrl 3000 3100\n");
    let back = trace::from_yaets(&yaets).unwrap();
    assert_eq!(back.len(), 3);
    assert_eq!((back[0].row.as_str(), back[0].start, back[0].end), ("/planner", 0, 2000));
    // YAETS names may hold spaces: the last two fields are the times.
    assert_eq!(trace::from_yaets("a name with spaces 5 9\n").unwrap()[0].row, "a name with spaces");
    for bad in ["x 9 5\n", "only_a_name\n", "x a b\n"] {
        assert!(trace::from_yaets(bad).is_err(), "{bad:?}");
    }
    // Perfetto: a named row per component, a complete event per span, text escaped.
    let json = trace::to_perfetto(&[rec("/a\"b", 0, 1_000)]);
    assert!(json.contains("\"ph\":\"M\"") && json.contains("\"ph\":\"X\""), "{json}");
    assert!(json.contains("\"/a\\\"b\""), "{json}");
    // The last seconds only.
    let mut recent = recs.clone();
    trace::keep_last(&mut recent, 0.000_001);
    assert_eq!(recent.iter().map(|r| r.row.as_str()).collect::<Vec<_>>(), ["/ctrl"]);
}

#[test]
fn the_records_of_the_black_box_survive_the_disk_and_a_damaged_one_is_skipped() {
    let record = |kind: u16, text: &str| blackbox::Record {
        kind,
        level: 3,
        pid: 42,
        mono_ns: 7,
        wall_ns: 1_800_000_000_000_000_000,
        domain_ns: -5,
        bytes: text.as_bytes().to_vec(),
    };
    let (one, two) = (record(1, "first"), record(2, "second"));
    let mut bytes = blackbox::encode(&one);
    let second_at = bytes.len();
    bytes.extend(blackbox::encode(&two));
    assert_eq!(blackbox::decode(&bytes), [one.clone(), two.clone()]);
    // A flipped byte in the first: it is skipped, the second is still read.
    let mut damaged = bytes.clone();
    damaged[second_at - 1] ^= 0xff;
    assert_eq!(blackbox::decode(&damaged), [two]);
    // Cut in the middle of a record: what is whole is read.
    assert_eq!(blackbox::decode(&bytes[..second_at + 10]), [one]);
    assert!(blackbox::decode(&[]).is_empty());
}

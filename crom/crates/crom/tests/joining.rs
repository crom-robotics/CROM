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

//! A writer that comes is read right after, outside real time, whoever saw it first (D-170):
//! the discoverer of the reader's process, or the reader itself.

use crom::testing::TestDomain;
use crom::{Component, Options};
use std::io::{BufRead, BufReader, Read, Write};
use std::process::{Command, Stdio};
use std::time::Duration;

const TYPE: &str = "std_msgs/msg/UInt8MultiArray";

// A message of the type: CDR header, no dims, offset 0, no data.
const MESSAGE: [u8; 16] = [0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];

// The discoverer of this process has seen the writer and connected this reader before the
// read; the writer's process takes the reader only later. The read waits for it: what a
// program reads right after a writer comes is what it wrote (found under load: tf.rs).
#[test]
fn a_writer_taken_after_the_discoverer_caught_up_is_read_at_once() {
    let t = TestDomain::new();
    let domain = t.domain();
    let mut c = Component::builder("reader").domain(domain.clone()).build().unwrap();
    let mut input = c.connect_in_bytes("/joining", TYPE, Options::default()).unwrap();
    assert!(input.take().unwrap().is_none());
    let (mut child, pid, _said) = stopped_writer(&t);
    // The discoverer of this process connected this reader to it: caught up.
    crom_shm::discoverer::settle(domain.shm_dir(), Duration::from_secs(5));
    let go_on = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(100));
        // SAFETY: a signal to a child of this process, stopped and not reaped.
        assert_eq!(unsafe { libc::kill(pid, libc::SIGCONT) }, 0);
    });
    let read = input.take().unwrap();
    go_on.join().unwrap();
    assert_eq!(read.map(|(bytes, _)| bytes.to_vec()), Some(MESSAGE.to_vec()), "read once its writer took it");
    finish(&mut child);
}

// A writer that does not take the reader (its process stopped) is waited for a bounded time,
// once: a read made more than `Reader::TAKEN_WITHIN` after it joined reads nothing of it and
// waits no more; once it takes the reader, what it wrote is read.
#[test]
fn a_writer_that_never_takes_the_reader_is_not_waited_for_again() {
    let t = TestDomain::new();
    let domain = t.domain();
    let (mut child, pid, _said) = stopped_writer(&t);
    // Connected while its writer is stopped: connecting waits for it a bounded time, and then
    // a read past the most a joining writer is waited for does not wait, and reads nothing.
    let mut c = Component::builder("reader").domain(domain.clone()).build().unwrap();
    let mut input = c.connect_in_bytes("/joining", TYPE, Options::default()).unwrap();
    std::thread::sleep(crom_shm::Reader::TAKEN_WITHIN + Duration::from_millis(100));
    assert!(input.take().unwrap().is_none(), "not taken: nothing read");
    assert!(input.take().unwrap().is_none());
    // SAFETY: a signal to a child of this process, stopped and not reaped.
    assert_eq!(unsafe { libc::kill(pid, libc::SIGCONT) }, 0);
    let start = std::time::Instant::now();
    let read = loop {
        if let Some((bytes, _)) = input.take().unwrap() {
            break Some(bytes.to_vec());
        }
        if start.elapsed() > Duration::from_secs(10) {
            break None;
        }
        std::thread::sleep(Duration::from_millis(5));
    };
    assert_eq!(read, Some(MESSAGE.to_vec()), "read once it took the reader");
    finish(&mut child);
}

// A writer in a process of its own that wrote once and stopped itself; the end of its output
// is kept open (what it says later must not fail).
type Said = std::io::Lines<BufReader<std::process::ChildStdout>>;
fn stopped_writer(t: &TestDomain) -> (std::process::Child, libc::pid_t, Said) {
    let mut child = Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "program", "--nocapture", "--test-threads", "1", "--quiet"])
        .env("CROM_TEST_PROGRAM", "writer")
        .env("CROM_TEST_DIR", &t.dir)
        .env("CROM_TEST_DOMAIN", t.id.to_string())
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let pid = child.id() as libc::pid_t;
    // The test harness says things too: its line is looked for.
    let mut lines = BufReader::new(child.stdout.take().unwrap()).lines();
    assert!(lines.any(|l| l.is_ok_and(|l| l == "written")), "the writer never wrote");
    let mut status = 0;
    // SAFETY: waits for a child of this process to stop; reaps nothing.
    assert_eq!(unsafe { libc::waitpid(pid, &mut status, libc::WUNTRACED) }, pid);
    assert!(libc::WIFSTOPPED(status), "the writer stopped: {status}");
    (child, pid, lines)
}

// Lets the writer end and checks it ended well.
fn finish(child: &mut std::process::Child) {
    drop(child.stdin.take());
    let out = child.wait().unwrap();
    let mut err = String::new();
    child.stderr.take().unwrap().read_to_string(&mut err).unwrap();
    assert!(out.success(), "{err}");
}

// The programs the tests above run in a process of their own.
#[test]
fn program() {
    if std::env::var("CROM_TEST_PROGRAM").as_deref() == Ok("writer") {
        writer_program();
    }
}

// Writes once, says so, stops itself, and keeps its writer until its input closes.
fn writer_program() {
    let dir = std::env::var("CROM_TEST_DIR").unwrap();
    let id: u32 = std::env::var("CROM_TEST_DOMAIN").unwrap().parse().unwrap();
    let domain = crom::Domain::with_dir(id, std::path::Path::new(&dir)).unwrap();
    let mut c = Component::builder("writer").domain(domain).build().unwrap();
    let mut out = c.connect_out_bytes("/joining", TYPE, Options::default()).unwrap();
    out.set(&MESSAGE).unwrap();
    let mut stdout = std::io::stdout();
    stdout.write_all(b"written\n").unwrap();
    stdout.flush().unwrap();
    // SAFETY: stops this process until its parent sends SIGCONT.
    unsafe { libc::raise(libc::SIGSTOP) };
    let _ = std::io::stdin().read_to_end(&mut Vec::new());
    drop((out, c));
}

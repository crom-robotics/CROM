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

//! The waits of the clients (ask, call_wait) end at once when the process is being shut
//! down (Ctrl-C), whatever time they were given. In a binary of its own: the request to
//! shut down is the whole process's, and would stop the runs of other tests.

use crom::testing::msg::{Fibonacci, FibonacciGoal};
use crom::{Component, Domain, Error, Options};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::time::{Duration, Instant};

const LONG: Duration = Duration::from_secs(30);
const ADD: &str = "example_interfaces/srv/AddTwoInts";

fn component(dir: &PathBuf, name: &str) -> Component<MemorySource> {
    let mut s = MemorySource::new();
    s.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec")
        .insert(
            "service_msgs/msg/ServiceEventInfo",
            "uint8 event_type\nbuiltin_interfaces/Time stamp\nchar[16] client_gid\nint64 sequence_number",
        )
        .insert("unique_identifier_msgs/msg/UUID", "uint8[16] uuid")
        .insert("action_msgs/msg/GoalInfo", "unique_identifier_msgs/UUID goal_id\nbuiltin_interfaces/Time stamp")
        .insert("action_msgs/msg/GoalStatus", "int8 STATUS_UNKNOWN=0\nGoalInfo goal_info\nint8 status")
        .insert("action_msgs/msg/GoalStatusArray", "GoalStatus[] status_list")
        .insert("action_msgs/srv/CancelGoal", "GoalInfo goal_info\n---\nint8 return_code\nGoalInfo[] goals_canceling")
        .insert("example_interfaces/action/Fibonacci", "int32 order\n---\nint32[] sequence\n---\nint32[] sequence")
        .insert(ADD, "int64 a\nint64 b\n---\nint64 sum");
    let domain = Domain::with_dir(7, dir).unwrap();
    Component::builder(name).domain(domain).interfaces(s).build().unwrap()
}

// Asks for a shutdown after `after`, from another thread, as a signal would: when it asked.
fn shut_down_after(after: Duration) -> std::thread::JoinHandle<Instant> {
    std::thread::spawn(move || {
        std::thread::sleep(after);
        let asked = Instant::now();
        crom::shutdown("test");
        asked
    })
}

// Runs `wait`, asking to shut down meanwhile: it ends soon after, saying why. The shutdown is
// asked 150 ms after its thread starts, which may be before this one goes on: what is
// compared is the instant it was asked.
fn ends_at_once(what: &str, wait: impl FnOnce() -> Result<(), Error>) {
    crom::clear_shutdown();
    let asker = shut_down_after(Duration::from_millis(150));
    let result = wait();
    let ended = Instant::now();
    let asked = asker.join().unwrap();
    crom::clear_shutdown();
    match result {
        Err(Error::Unanswered { reason, .. }) => assert!(reason.contains("shutting down"), "{what}: {reason}"),
        other => panic!("{what}: expected a wait ended by the shutdown, got {other:?}"),
    }
    assert!(ended >= asked, "{what}: ended {:?} before the shutdown", asked.saturating_duration_since(ended));
    let after = ended.saturating_duration_since(asked);
    assert!(after < Duration::from_secs(2), "{what}: the shutdown did not end it ({after:?})");
}

#[test]
fn a_shutdown_ends_every_wait_of_a_client() {
    let dir = PathBuf::from(format!("/dev/shm/crom-interrupted-test-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let mut asker = component(&dir, "asker");

    // A service nobody serves: ask waits for a server.
    let mut client = asker.client_bytes("/add", ADD, Options::default()).unwrap();
    let request = [0u8, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0];
    ends_at_once("ask without a server", || client.ask_within(&request, LONG).map(|_| ()));

    // A server that never answers: ask and call_wait wait for the answer.
    let mut server_side = component(&dir, "server");
    let _silent = server_side.serve_bytes("/add", ADD, Options::default()).unwrap();
    ends_at_once("ask without an answer", || client.ask_within(&request, LONG).map(|_| ()));
    ends_at_once("call_wait without an answer", || client.call_wait(&request, LONG).map(|_| ()));

    // An action nobody serves, and one whose goal never ends (it is told to stop).
    let mut fibonacci = asker.action_client::<Fibonacci>("/fibonacci").unwrap();
    ends_at_once("action ask without a server", || {
        fibonacci.ask_within(&FibonacciGoal { order: 3 }, LONG, |_| {}).map(|_| ())
    });
    let mut action_side = component(&dir, "action_server");
    let mut never = action_side.serve_action::<Fibonacci>("/fibonacci").unwrap();
    let pursuer = std::thread::spawn(move || {
        // Takes the goal and keeps it, until told to stop.
        let until = Instant::now() + Duration::from_secs(5);
        let mut stopped = false;
        while Instant::now() < until && !stopped {
            let _ = never.goal();
            stopped = never.stop_requested().unwrap_or(false);
            std::thread::sleep(Duration::from_millis(2));
        }
        stopped
    });
    ends_at_once("action ask of a goal that never ends", || {
        fibonacci.ask_within(&FibonacciGoal { order: 3 }, LONG, |_| {}).map(|_| ())
    });
    assert!(pursuer.join().unwrap(), "the server was told to stop the goal nobody waits for");
    assert!(!fibonacci.busy(), "the client follows no goal any more");

    // Without a shutdown the same waits run their time: nothing is left asked.
    assert!(crom::ok());
    let started = Instant::now();
    assert_eq!(client.call_wait(&request, Duration::from_millis(100)).unwrap(), None);
    assert!(started.elapsed() >= Duration::from_millis(100));
    let _ = std::fs::remove_dir_all(&dir);
}

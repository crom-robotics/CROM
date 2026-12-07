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

//! Actions: goals that are accepted or not, news while they are pursued, and how they end.

use crom::msg::{Fibonacci, FibonacciFeedback, FibonacciGoal, FibonacciResult, FibonacciSequence};
use crom::{ActionClient, ActionEvent, ActionServer, Component, Domain, Error, GoalId, GoalStatus, Options, Value};
use crom_core::endpoint::{scan, Direction};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

const LONG: Duration = Duration::from_secs(20);
const FIBONACCI: &str = "example_interfaces/action/Fibonacci";

// What actions are made of, as ROS 2 defines it.
fn interfaces() -> MemorySource {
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
        .insert(FIBONACCI, "int32 order\n---\nint32[] sequence\n---\nint32[] sequence")
        .insert("test_actions/action/Other", "int32 order\n---\nstring text\n---\nfloat64 done");
    s
}

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-action-test-{}-{}",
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
        Component::builder(name).domain(self.domain()).interfaces(interfaces()).build().unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn numbers(sequence: &[i32]) -> FibonacciSequence {
    FibonacciSequence { sequence: sequence.to_vec() }
}

fn result(sequence: &[i32]) -> FibonacciResult {
    FibonacciResult(numbers(sequence))
}

fn news(sequence: &[i32]) -> FibonacciFeedback {
    FibonacciFeedback(numbers(sequence))
}

// Everything that happened to the goals of a client since the last look.
fn events(client: &mut ActionClient<Fibonacci>) -> Vec<ActionEvent<Fibonacci>> {
    let mut all = Vec::new();
    while let Some(event) = client.take().unwrap() {
        all.push(event);
    }
    all
}

fn reason(e: Error) -> String {
    match e {
        Error::Message { reason, .. } => reason,
        other => panic!("not an error about a message: {other}"),
    }
}

#[test]
fn a_goal_is_accepted_pursued_and_reached() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut client = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
    assert_eq!(client.name(), "/fibonacci");
    assert!(!client.server_ready());
    assert_eq!(events(&mut client), []);
    let mut server = server_side.serve_action::<Fibonacci>("fibonacci").unwrap();
    assert_eq!(server.name(), "/fibonacci");
    assert!(client.server_ready());
    assert!(server.take_goal().unwrap().is_none());
    assert_eq!(server.pursued().count(), 0);

    let id = client.send_goal(&FibonacciGoal { order: 3 }).unwrap();
    // Nothing happens until the server looks.
    assert_eq!(events(&mut client), []);
    let (offered, goal) = server.take_goal().unwrap().expect("the goal");
    assert_eq!((offered, goal), (id, FibonacciGoal { order: 3 }));
    assert!(server.take_goal().unwrap().is_none(), "a goal is offered once");
    assert_eq!(server.status(id), GoalStatus::Unknown, "not decided yet");
    assert_eq!(events(&mut client), []);
    server.accept(id).unwrap();
    assert_eq!(server.status(id), GoalStatus::Executing);
    assert_eq!(server.pursued().collect::<Vec<_>>(), [id]);
    assert_eq!(events(&mut client), [ActionEvent::Accepted(id)]);

    // News, as many as the server gives, in order.
    server.feedback(id, &news(&[0, 1, 1])).unwrap();
    server.feedback(id, &news(&[0, 1, 1, 2])).unwrap();
    assert_eq!(
        events(&mut client),
        [ActionEvent::Feedback(id, news(&[0, 1, 1])), ActionEvent::Feedback(id, news(&[0, 1, 1, 2]))]
    );
    assert!(!server.cancel_requested(id).unwrap());
    // The end: the client asked for the result when the goal was accepted, and gets it now.
    server.succeed(id, &result(&[0, 1, 1, 2, 3])).unwrap();
    assert_eq!(server.status(id), GoalStatus::Succeeded);
    assert_eq!(server.pursued().count(), 0);
    assert_eq!(events(&mut client), [ActionEvent::Finished(id, GoalStatus::Succeeded, result(&[0, 1, 1, 2, 3]))]);
    assert_eq!(events(&mut client), []);

    // A goal that ends in the very step it was accepted in: its result waits for whoever asks.
    let quick = client.send_goal(&FibonacciGoal { order: 0 }).unwrap();
    let (offered, _) = server.take_goal().unwrap().unwrap();
    assert_eq!(offered, quick);
    server.accept(quick).unwrap();
    server.succeed(quick, &result(&[0, 1])).unwrap();
    assert_eq!(events(&mut client), [ActionEvent::Accepted(quick)]);
    server.poll().unwrap();
    assert_eq!(events(&mut client), [ActionEvent::Finished(quick, GoalStatus::Succeeded, result(&[0, 1]))]);
    // And a result is asked for, and given, as many times as it is wanted while it is kept.
    assert_eq!(server.status(quick), GoalStatus::Succeeded);

    // What the server is made of is on record; with it gone, so is the action.
    let records = scan(&t.domain().endpoints_dir()).unwrap();
    let served: Vec<String> = records
        .iter()
        .filter_map(|(_, r)| r.as_ref().ok())
        .filter(|r| r.node == "server" && r.direction == Direction::ServiceServer)
        .map(|r| r.topic.clone())
        .collect();
    let mut expected = ["cancel_goal", "get_result", "send_goal"].map(|part| format!("/fibonacci/_action/{part}"));
    expected.sort();
    let mut served_sorted = served.clone();
    served_sorted.sort();
    assert_eq!(served_sorted, expected);
    drop(server);
    assert!(!client.server_ready());
}

#[test]
fn a_goal_can_be_rejected_given_up_or_stopped() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve_action::<Fibonacci>("/fibonacci").unwrap();
    let mut client = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
    let accepted = |client: &mut ActionClient<Fibonacci>, server: &mut ActionServer<Fibonacci>, order: i32| {
        let id = client.send_goal(&FibonacciGoal { order }).unwrap();
        assert_eq!(server.take_goal().unwrap().map(|(id, _)| id), Some(id));
        server.accept(id).unwrap();
        assert_eq!(events(client), [ActionEvent::Accepted(id)]);
        id
    };

    // Rejected: the client is told, and that is all.
    let no = client.send_goal(&FibonacciGoal { order: -1 }).unwrap();
    let (offered, goal) = server.take_goal().unwrap().unwrap();
    assert_eq!((offered, goal.order), (no, -1));
    server.reject(no).unwrap();
    assert_eq!(events(&mut client), [ActionEvent::Rejected(no)]);
    assert_eq!(server.status(no), GoalStatus::Unknown);
    assert!(reason(server.feedback(no, &news(&[1])).unwrap_err()).contains("not being pursued"));

    // Given up by the server.
    let lost = accepted(&mut client, &mut server, 5);
    server.abort(lost, &result(&[0, 1])).unwrap();
    assert_eq!(events(&mut client), [ActionEvent::Finished(lost, GoalStatus::Aborted, result(&[0, 1]))]);

    // Asked to stop: the server is told once, keeps pursuing it, and says how it ends.
    let stopped = accepted(&mut client, &mut server, 50);
    assert_eq!(server.take_cancel().unwrap(), None);
    assert!(reason(server.canceled(stopped, &result(&[])).unwrap_err()).contains("not asked to stop"));
    client.cancel(stopped).unwrap();
    assert_eq!(server.take_cancel().unwrap(), Some(stopped));
    assert_eq!(server.take_cancel().unwrap(), None, "told once");
    assert!(server.cancel_requested(stopped).unwrap());
    assert_eq!(server.status(stopped), GoalStatus::Canceling);
    assert_eq!(server.pursued().collect::<Vec<_>>(), [stopped], "still pursued until it says otherwise");
    server.feedback(stopped, &news(&[0, 1, 1])).unwrap();
    server.canceled(stopped, &result(&[0, 1, 1])).unwrap();
    assert_eq!(
        events(&mut client),
        [
            ActionEvent::Feedback(stopped, news(&[0, 1, 1])),
            ActionEvent::Finished(stopped, GoalStatus::Canceled, result(&[0, 1, 1]))
        ]
    );
    // A server may finish what it was asked to stop: reaching the goal is an end too.
    let finished = accepted(&mut client, &mut server, 2);
    client.cancel(finished).unwrap();
    assert!(server.cancel_requested(finished).unwrap());
    server.succeed(finished, &result(&[0, 1, 1])).unwrap();
    assert_eq!(events(&mut client), [ActionEvent::Finished(finished, GoalStatus::Succeeded, result(&[0, 1, 1]))]);

    // Asking to stop what ended, or what never was, harms nobody.
    client.cancel(finished).unwrap();
    client.cancel(GoalId([9; 16])).unwrap();
    server.poll().unwrap();
    assert_eq!(server.take_cancel().unwrap(), None);
    assert_eq!(events(&mut client), []);

    // What a server cannot do with a goal.
    assert!(reason(server.accept(GoalId([1; 16])).unwrap_err()).contains("not a goal to decide"));
    assert!(reason(server.reject(finished).unwrap_err()).contains("not a goal to decide"));
    assert!(reason(server.succeed(finished, &result(&[])).unwrap_err()).contains("not being pursued"));
    assert!(reason(server.abort(GoalId([1; 16]), &result(&[])).unwrap_err()).contains("not being pursued"));
    assert!(reason(server.feedback(finished, &news(&[])).unwrap_err()).contains("not being pursued"));
}

#[test]
fn every_client_follows_its_own_goals() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve_action::<Fibonacci>("/fibonacci").unwrap();
    let mut one = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
    let mut other = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
    // Several goals between two looks of the server: all offered, oldest first per client.
    let mine: Vec<GoalId> = (0..4).map(|n| one.send_goal(&FibonacciGoal { order: n }).unwrap()).collect();
    let theirs: Vec<GoalId> = (10..13).map(|n| other.send_goal(&FibonacciGoal { order: n }).unwrap()).collect();
    let mut offered = Vec::new();
    while let Some((id, goal)) = server.take_goal().unwrap() {
        offered.push((id, goal.order));
        server.accept(id).unwrap();
    }
    assert_eq!(offered.len(), 7);
    let of = |ids: &[GoalId]| -> Vec<i32> {
        offered.iter().filter(|(id, _)| ids.contains(id)).map(|(_, order)| *order).collect()
    };
    assert_eq!((of(&mine), of(&theirs)), (vec![0, 1, 2, 3], vec![10, 11, 12]));
    assert_eq!(server.pursued().count(), 7);
    for (id, order) in &offered {
        server.feedback(*id, &news(&[*order])).unwrap();
    }
    for (id, order) in offered.iter().rev() {
        server.succeed(*id, &result(&[*order, *order])).unwrap();
    }
    // The clients learn that their goals were accepted and ask for the results, which
    // the server gives at its next look.
    let mut first = [events(&mut one), events(&mut other)];
    server.poll().unwrap();
    for (client, ids, orders) in [(&mut one, &mine, [0, 1, 2, 3].as_slice()), (&mut other, &theirs, &[10, 11, 12])] {
        let mut seen = std::mem::take(&mut first[usize::from(orders[0] == 10)]);
        seen.extend(events(client));
        assert_eq!(seen.len(), 3 * ids.len(), "{seen:?}");
        for (id, order) in ids.iter().zip(orders) {
            let about: Vec<&ActionEvent<Fibonacci>> = seen
                .iter()
                .filter(|event| match event {
                    ActionEvent::Accepted(i) | ActionEvent::Rejected(i) => i == id,
                    ActionEvent::Feedback(i, _) | ActionEvent::Finished(i, _, _) => i == id,
                })
                .collect();
            assert_eq!(
                about,
                [
                    &ActionEvent::Accepted(*id),
                    &ActionEvent::Feedback(*id, news(&[*order])),
                    &ActionEvent::Finished(*id, GoalStatus::Succeeded, result(&[*order, *order]))
                ]
            );
        }
    }
}

#[test]
fn the_status_topic_tells_where_every_goal_is() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve_action::<Fibonacci>("/fibonacci").unwrap();
    let mut client = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
    let latched = Options { transient_local: true, ..Options::default() };
    let mut status =
        client_side.connect_dyn("/fibonacci/_action/status", "action_msgs/msg/GoalStatusArray", latched).unwrap();
    // (goal, status) of every goal the topic lists now.
    let mut listed = move || -> Vec<(GoalId, i8)> {
        let Some(Value::Struct(array)) = status.get().unwrap().cloned() else { panic!("no status yet") };
        let Value::List(list) = &array[0] else { panic!("not a list") };
        list.iter()
            .map(|entry| {
                let Value::Struct(entry) = entry else { panic!("not a status") };
                let (Value::Struct(info), Value::I8(code)) = (&entry[0], &entry[1]) else { panic!("not a status") };
                let Value::Struct(uuid) = &info[0] else { panic!("no goal id") };
                let Value::Bytes(bytes) = &uuid[0] else { panic!("no goal id") };
                (GoalId(bytes.as_slice().try_into().unwrap()), *code)
            })
            .collect()
    };
    assert_eq!(listed(), [], "nothing is pursued, and that is said from the start");
    let id = client.send_goal(&FibonacciGoal { order: 1 }).unwrap();
    server.take_goal().unwrap().unwrap();
    server.accept(id).unwrap();
    assert_eq!(listed(), [(id, 2)]);
    client.cancel(id).unwrap();
    server.poll().unwrap();
    assert_eq!(listed(), [(id, 3)]);
    server.canceled(id, &result(&[])).unwrap();
    assert_eq!(listed(), [(id, 5)]);
}

#[test]
fn what_is_wrong_is_reported_and_harms_nobody() {
    let t = TestDomain::new();
    let mut c = t.component("node");
    // Types that are not action types, and actions that are not installed.
    for bad in ["test_msgs/msg/Text", "example_interfaces/action/Fibonacci_Goal", "nothing"] {
        assert!(c.serve_action_bytes("/x", bad, Options::default()).is_err(), "{bad}");
        assert!(c.action_client_bytes("/x", bad, Options::default()).is_err(), "{bad}");
    }
    assert!(matches!(c.serve_action_bytes("/x", "nothing/action/Nothing", Options::default()), Err(Error::Type(_))));
    assert!(matches!(c.serve_action::<Fibonacci>("not a name"), Err(Error::Name(_))));
    assert!(matches!(c.action_client::<Fibonacci>("not a name"), Err(Error::Name(_))));
    // None of that left anything behind.
    assert!(scan(&t.domain().endpoints_dir()).unwrap().is_empty());

    let mut server = c.serve_action::<Fibonacci>("/fibonacci").unwrap();
    let mut client = c.action_client::<Fibonacci>("/fibonacci").unwrap();
    // Asked with the messages of another action: not a goal. It is ignored and reported,
    // and the next one is offered.
    let mut wrong = c.action_client_bytes("/fibonacci", "test_actions/action/Other", Options::default());
    assert!(matches!(wrong, Err(Error::TypeMismatch { .. })), "another type on the same name is refused");
    wrong = c.action_client_bytes("/elsewhere", "test_actions/action/Other", Options::default());
    assert!(wrong.is_ok());
    let mut raw = c.client_bytes(
        "/fibonacci/_action/send_goal",
        "example_interfaces/action/Fibonacci_SendGoal",
        Options::default(),
    );
    raw.as_mut().unwrap().call(&[0, 1, 0, 0, 1, 2, 3]).unwrap();
    let id = client.send_goal(&FibonacciGoal { order: 2 }).unwrap();
    assert!(reason(server.take_goal().unwrap_err()).contains("cannot be read"));
    assert_eq!(server.take_goal().unwrap().map(|(offered, goal)| (offered, goal.order)), Some((id, 2)));
    server.accept(id).unwrap();
    // A result that is not one of this action is refused, and the goal goes on.
    let mut bytes_server = c.serve_action_bytes("/raw", FIBONACCI, Options::default()).unwrap();
    let mut bytes_client = c.action_client_bytes("/raw", FIBONACCI, Options::default()).unwrap();
    assert!(bytes_client.send_goal(&[0, 1, 0, 0]).is_err(), "half a goal");
    let goal = [0u8, 1, 0, 0, 7, 0, 0, 0];
    let raw_id = bytes_client.send_goal(&goal).unwrap();
    let (offered, offered_goal) = bytes_server.take_goal().unwrap().map(|(id, goal)| (id, goal.to_vec())).unwrap();
    assert_eq!((offered, offered_goal.as_slice()), (raw_id, goal.as_slice()));
    bytes_server.accept(raw_id).unwrap();
    assert!(bytes_server.succeed(raw_id, &[0, 1, 0, 0, 9, 9]).is_err());
    assert!(bytes_server.feedback(raw_id, &[1, 2]).is_err());
    assert_eq!(bytes_server.status(raw_id), GoalStatus::Executing);
    bytes_server.succeed(raw_id, &[0, 1, 0, 0, 1, 0, 0, 0, 5, 0, 0, 0]).unwrap();
    assert_eq!(bytes_server.status(raw_id), GoalStatus::Succeeded);
    server.succeed(id, &result(&[1])).unwrap();
    assert_eq!(events(&mut client), [ActionEvent::Accepted(id)]);
    server.poll().unwrap();
    assert_eq!(events(&mut client), [ActionEvent::Finished(id, GoalStatus::Succeeded, result(&[1]))]);
}

#[test]
fn a_server_and_a_client_each_in_its_own_cycle() {
    // The server computes one number per cycle, as a component would; the client waits.
    let t = TestDomain::new();
    let stop = Arc::new(AtomicBool::new(false));
    let runner = {
        let (mut c, stop) = (t.component("server"), stop.clone());
        std::thread::spawn(move || {
            let mut server = c.serve_action::<Fibonacci>("/fibonacci").unwrap();
            let mut goals: Vec<(GoalId, i32, Vec<i32>)> = Vec::new();
            let schedule = crom::Schedule::every(Duration::from_millis(1)).unwrap().handle_signals(false);
            c.run(schedule, &mut server, |ctx, server| {
                while let Some((id, goal)) = server.take_goal()? {
                    if goal.order < 0 {
                        server.reject(id)?;
                    } else {
                        server.accept(id)?;
                        goals.push((id, goal.order, vec![0, 1]));
                    }
                }
                for (id, order, sequence) in &mut goals {
                    if server.cancel_requested(*id)? {
                        server.canceled(*id, &result(sequence))?;
                        *order = -1;
                    } else if sequence.len() as i32 >= *order + 2 {
                        server.succeed(*id, &result(sequence))?;
                        *order = -1;
                    } else {
                        sequence.push(sequence[sequence.len() - 1] + sequence[sequence.len() - 2]);
                        server.feedback(*id, &news(sequence))?;
                    }
                }
                goals.retain(|(_, order, _)| *order >= 0);
                if stop.load(Ordering::SeqCst) {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap()
        })
    };
    let mut c = t.component("client");
    let mut client = c.action_client::<Fibonacci>("/fibonacci").unwrap();
    let deadline = Instant::now() + LONG;
    while !client.server_ready() {
        assert!(Instant::now() < deadline, "no server");
        std::thread::sleep(Duration::from_millis(1));
    }
    // Everything that happens to one goal, until it ends.
    let follow = |client: &mut ActionClient<Fibonacci>, id: GoalId| {
        let mut seen = Vec::new();
        loop {
            assert!(Instant::now() < deadline, "the goal never ended: {seen:?}");
            client.wait(Duration::from_millis(100)).unwrap();
            while let Some(event) = client.take().unwrap() {
                let ended = matches!(&event, ActionEvent::Finished(i, ..) | ActionEvent::Rejected(i) if *i == id);
                seen.push(event);
                if ended {
                    return seen;
                }
            }
        }
    };
    let id = client.send_goal(&FibonacciGoal { order: 8 }).unwrap();
    let seen = follow(&mut client, id);
    assert_eq!(seen.first(), Some(&ActionEvent::Accepted(id)));
    let expected = [0, 1, 1, 2, 3, 5, 8, 13, 21, 34];
    assert_eq!(seen.last(), Some(&ActionEvent::Finished(id, GoalStatus::Succeeded, result(&expected))));
    // One piece of news per number, each one number longer than the one before.
    let lengths: Vec<usize> = seen
        .iter()
        .filter_map(|event| match event {
            ActionEvent::Feedback(_, news) => Some(news.0.sequence.len()),
            _ => None,
        })
        .collect();
    assert_eq!(lengths, (3..=10).collect::<Vec<_>>());

    let no = client.send_goal(&FibonacciGoal { order: -5 }).unwrap();
    assert_eq!(follow(&mut client, no), [ActionEvent::Rejected(no)]);

    // A long one, stopped on the way.
    let long = client.send_goal(&FibonacciGoal { order: 40 }).unwrap();
    client.wait(Duration::from_millis(100)).unwrap();
    client.cancel(long).unwrap();
    let seen = follow(&mut client, long);
    match seen.last() {
        Some(ActionEvent::Finished(_, GoalStatus::Canceled, partial)) => {
            assert!(partial.0.sequence.len() < 42, "{partial:?}");
            assert_eq!(partial.0.sequence[..2], [0, 1]);
        }
        other => panic!("not stopped: {other:?}"),
    }
    stop.store(true, Ordering::SeqCst);
    runner.join().unwrap();
}

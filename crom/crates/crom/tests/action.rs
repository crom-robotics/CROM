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

use crom::testing::msg::{Fibonacci, FibonacciFeedback, FibonacciGoal, FibonacciResult, FibonacciSequence};
use crom::{
    ActionClient, ActionEvent, Component, Domain, Error, GoalId, GoalStatus, GoalsServer, Options, Outcome, Schedule,
    Value, WhenBusy,
};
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
    let mut server = server_side.serve_action_goals::<Fibonacci>("fibonacci").unwrap();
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
    let mut server = server_side.serve_action_goals::<Fibonacci>("/fibonacci").unwrap();
    let mut client = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
    let accepted = |client: &mut ActionClient<Fibonacci>, server: &mut GoalsServer<Fibonacci>, order: i32| {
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
    let mut server = server_side.serve_action_goals::<Fibonacci>("/fibonacci").unwrap();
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
                    ActionEvent::Accepted(i) | ActionEvent::Rejected(i) | ActionEvent::Lost(i) => i == id,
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
    let mut server = server_side.serve_action_goals::<Fibonacci>("/fibonacci").unwrap();
    let mut client = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
    let latched = Options { transient_local: true, ..Options::default() };
    let mut status =
        client_side.connect_in_dyn("/fibonacci/_action/status", "action_msgs/msg/GoalStatusArray", latched).unwrap();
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
    assert!(matches!(c.serve_action_goals::<Fibonacci>("not a name"), Err(Error::Name(_))));
    assert!(matches!(c.action_client::<Fibonacci>("not a name"), Err(Error::Name(_))));
    // None of that left anything behind.
    assert!(scan(&t.domain().endpoints_dir()).unwrap().is_empty());

    let mut server = c.serve_action_goals::<Fibonacci>("/fibonacci").unwrap();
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
            let mut server = c.serve_action_goals::<Fibonacci>("/fibonacci").unwrap();
            let mut goals: Vec<(GoalId, i32, Vec<i32>)> = Vec::new();
            let schedule = crom::Schedule::every(Duration::from_millis(1)).handle_signals(false);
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

// One step of a server that pursues one goal at a time: a number per step.
fn simple_step(server: &mut crom::ActionServer<Fibonacci>, sequence: &mut Vec<i32>) -> Result<(), Error> {
    let Some(goal) = server.goal()? else { return Ok(()) };
    let length = goal.order as usize + 2;
    if server.started() {
        *sequence = vec![0, 1];
    }
    if server.stop_requested()? {
        server.canceled(&result(sequence))
    } else if sequence.len() >= length {
        server.succeed(&result(sequence))
    } else {
        sequence.push(sequence[sequence.len() - 1] + sequence[sequence.len() - 2]);
        server.feedback(&news(sequence))
    }
}

#[test]
fn the_simple_way_one_goal_at_a_time_and_nothing_to_keep_track_of() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve_action::<Fibonacci>("/fibonacci").unwrap();
    server.accept_if(|goal| goal.order >= 0);
    let mut client = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
    let mut sequence = Vec::new();
    // Nothing to do, and nothing that can be said about no goal.
    assert_eq!(server.goal().unwrap(), None);
    assert!(!server.started() && !server.stop_requested().unwrap());
    assert!(reason(server.feedback(&news(&[1])).unwrap_err()).contains("no goal"));
    assert!(reason(server.succeed(&result(&[1])).unwrap_err()).contains("no goal"));
    assert!(!client.busy());
    assert_eq!((client.feedback().unwrap(), client.result().unwrap()), (None, None));
    client.stop().unwrap();

    // A goal: sent, followed step by step, and reached.
    client.send(&FibonacciGoal { order: 3 }).unwrap();
    assert!(client.busy());
    let mut seen = Vec::new();
    let mut ended = None;
    for _ in 0..20 {
        simple_step(&mut server, &mut sequence).unwrap();
        if let Some(news) = client.feedback().unwrap() {
            seen.push(news.0.sequence.len());
        }
        if let Some(outcome) = client.result().unwrap() {
            ended = Some(outcome);
            break;
        }
    }
    assert_eq!(seen, [3, 4, 5]);
    assert_eq!(ended, Some(Outcome { status: GoalStatus::Succeeded, result: result(&[0, 1, 1, 2, 3]) }));
    assert!(!client.busy());
    assert_eq!(client.result().unwrap(), None, "the end of a goal is told once");

    // A goal the server does not take never reaches its step.
    client.send(&FibonacciGoal { order: -1 }).unwrap();
    simple_step(&mut server, &mut sequence).unwrap();
    assert_eq!(server.goal().unwrap(), None);
    assert!(matches!(client.result(), Err(Error::Unanswered { reason, .. }) if reason.contains("rejected")));
    assert!(!client.busy());

    // Stopped by whoever asked for it.
    client.send(&FibonacciGoal { order: 30 }).unwrap();
    simple_step(&mut server, &mut sequence).unwrap();
    simple_step(&mut server, &mut sequence).unwrap();
    client.stop().unwrap();
    simple_step(&mut server, &mut sequence).unwrap();
    let outcome = (0..5).find_map(|_| {
        server.goal().unwrap();
        client.result().unwrap()
    });
    assert_eq!(outcome, Some(Outcome { status: GoalStatus::Canceled, result: result(&[0, 1, 1, 2]) }));
    // Only the latest news is kept for a client that looks now and then.
    client.send(&FibonacciGoal { order: 30 }).unwrap();
    for _ in 0..6 {
        simple_step(&mut server, &mut sequence).unwrap();
    }
    assert_eq!(client.feedback().unwrap().map(|news| news.0.sequence.len()), Some(8));
    assert_eq!(client.feedback().unwrap(), None);
    server.abort(&result(&[])).unwrap();
    server.goal().unwrap();
    assert_eq!(client.result().unwrap().map(|o| o.status), Some(GoalStatus::Aborted));
}

#[test]
fn a_goal_that_arrives_while_the_server_is_busy() {
    for policy in [WhenBusy::Reject, WhenBusy::Queue, WhenBusy::Replace] {
        let t = TestDomain::new();
        let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
        let mut server = server_side.serve_action::<Fibonacci>("/fibonacci").unwrap();
        server.when_busy(policy);
        let mut first = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
        let mut second = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
        let mut sequence = Vec::new();
        first.send(&FibonacciGoal { order: 4 }).unwrap();
        simple_step(&mut server, &mut sequence).unwrap();
        second.send(&FibonacciGoal { order: 1 }).unwrap();
        let (mut one, mut other) = (None, None);
        for _ in 0..30 {
            simple_step(&mut server, &mut sequence).unwrap();
            one = one.or(first.result().unwrap().map(|o| (o.status, o.result.0.sequence.len())));
            other = other.or(match second.result() {
                Ok(ended) => ended.map(|o| Some((o.status, o.result.0.sequence.len()))),
                Err(Error::Unanswered { .. }) => Some(None),
                Err(e) => panic!("{e}"),
            });
        }
        let reached = |length| Some((GoalStatus::Succeeded, length));
        match policy {
            // Told no; the first one goes on to its end.
            WhenBusy::Reject => assert_eq!((one, other), (reached(6), Some(None)), "{policy:?}"),
            // Waits its turn.
            WhenBusy::Queue => assert_eq!((one, other), (reached(6), Some(reached(3))), "{policy:?}"),
            // The first one is told to stop, which is not what its client asked: given up.
            WhenBusy::Replace => {
                assert_eq!(one.map(|(status, _)| status), Some(GoalStatus::Aborted), "{policy:?}");
                assert_eq!(other, Some(reached(3)), "{policy:?}");
            }
        }
    }
}

#[test]
fn asking_for_a_goal_and_waiting_until_it_ends_all_in_one() {
    let t = TestDomain::new();
    let stop = Arc::new(AtomicBool::new(false));
    let mut client_side = t.component("client");
    let mut client = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
    // Nobody serves: said after the time given, not for ever.
    let started = Instant::now();
    let nobody = client.ask_within(&FibonacciGoal { order: 1 }, Duration::from_millis(100), |_| {});
    assert!(matches!(nobody, Err(Error::Unanswered { reason, .. }) if reason.contains("nobody serves")));
    assert!(started.elapsed() >= Duration::from_millis(100) && started.elapsed() < LONG);

    let runner = {
        let (mut c, stop) = (t.component("server"), stop.clone());
        std::thread::spawn(move || {
            let mut server = c.serve_action::<Fibonacci>("/fibonacci").unwrap();
            server.accept_if(|goal| goal.order >= 0);
            let mut sequence = Vec::new();
            let schedule = crom::Schedule::every(Duration::from_millis(2)).handle_signals(false);
            c.run(schedule, &mut server, |ctx, server| {
                if stop.load(Ordering::SeqCst) {
                    ctx.stop();
                }
                simple_step(server, &mut sequence)
            })
            .unwrap()
        })
    };
    // The server appears while the client waits for it: one call does it all.
    let mut lengths = Vec::new();
    let outcome =
        client.ask_within(&FibonacciGoal { order: 6 }, LONG, |news| lengths.push(news.0.sequence.len())).unwrap();
    assert_eq!(outcome, Outcome { status: GoalStatus::Succeeded, result: result(&[0, 1, 1, 2, 3, 5, 8, 13]) });
    assert!(!lengths.is_empty() && lengths.windows(2).all(|w| w[0] < w[1]), "{lengths:?}");
    assert_eq!(lengths.last(), Some(&8));
    // Rejected, and too slow for the time given: both said, and the slow one is stopped.
    let rejected = client.ask_within(&FibonacciGoal { order: -1 }, LONG, |_| {});
    assert!(matches!(rejected, Err(Error::Unanswered { reason, .. }) if reason.contains("rejected")));
    let slow = client.ask_within(&FibonacciGoal { order: 40 }, Duration::from_millis(30), |_| {});
    assert!(matches!(slow, Err(Error::Unanswered { reason, .. }) if reason.contains("did not end")));
    // The server is free again: it was told to stop.
    let again = client.ask_within(&FibonacciGoal { order: 0 }, LONG, |_| {}).unwrap();
    assert_eq!(again.result, result(&[0, 1]));
    stop.store(true, Ordering::SeqCst);
    runner.join().unwrap();
}

#[test]
fn a_step_does_not_wait_for_a_goal_it_sends_it_and_looks_later() {
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve_action::<Fibonacci>("/fibonacci").unwrap();
    let mut client = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
    let mut sequence = Vec::new();
    let schedule = crom::Schedule::every(Duration::from_millis(2)).handle_signals(false).max_cycles(60);
    let (mut news, mut ended) = (0, None);
    let report = client_side
        .run(schedule, &mut client, |ctx, client| {
            if ctx.number() == 1 {
                // Waiting for a goal to end is not for a step: refused, and nothing is sent.
                let refused = client.ask_within(&FibonacciGoal { order: 3 }, LONG, |_| {});
                assert!(matches!(refused, Err(Error::WouldBlock { what, .. }) if what.contains("send()")));
                assert!(matches!(client.wait(Duration::from_millis(5)), Err(Error::WouldBlock { .. })));
                assert!(!client.busy());
                // The way of a step: send it...
                client.send(&FibonacciGoal { order: 3 })?;
            }
            // ...and look in the cycles that follow.
            news += usize::from(client.feedback()?.is_some());
            if let Some(outcome) = client.result()? {
                ended = Some((ctx.number(), outcome));
            }
            simple_step(&mut server, &mut sequence)
        })
        .unwrap();
    let (cycle, outcome) = ended.expect("the goal ended");
    assert!(cycle > 1 && news >= 1);
    assert_eq!(outcome, Outcome { status: GoalStatus::Succeeded, result: result(&[0, 1, 1, 2, 3]) });
    // The step never waited: none of them took anything like the time a goal takes.
    assert_eq!(report.steps, 60);
    assert!(report.max_step < Duration::from_secs(1), "{:?}", report.max_step);
}

#[test]
fn news_that_are_read_before_the_acceptance_are_not_lost() {
    // The acceptance of a goal and its news come by different ways. A client that looks
    // between the two reads the news first: it must keep them for after the acceptance.
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve_action_goals::<Fibonacci>("/fibonacci").unwrap();
    let mut client = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
    for round in 0..4000 {
        let id = client.send_goal(&FibonacciGoal { order: round }).unwrap();
        std::thread::scope(|scope| {
            let server = &mut server;
            // The server accepts and tells its news at once, while the client is looking.
            let serving = scope.spawn(move || {
                let (offered, _) = loop {
                    if let Some(goal) = server.take_goal().unwrap() {
                        break goal;
                    }
                    std::hint::spin_loop();
                };
                server.accept(offered).unwrap();
                server.feedback(offered, &news(&[1])).unwrap();
                server.feedback(offered, &news(&[1, 2])).unwrap();
            });
            let mut seen = Vec::new();
            let deadline = Instant::now() + LONG;
            while seen.len() < 3 {
                assert!(Instant::now() < deadline, "round {round}: only {seen:?}");
                seen.extend(events(&mut client));
            }
            serving.join().unwrap();
            assert_eq!(
                seen,
                [
                    ActionEvent::Accepted(id),
                    ActionEvent::Feedback(id, news(&[1])),
                    ActionEvent::Feedback(id, news(&[1, 2]))
                ],
                "round {round}"
            );
        });
        server.succeed(id, &result(&[])).unwrap();
        while !events(&mut client).iter().any(|e| matches!(e, ActionEvent::Finished(..))) {
            server.poll().unwrap();
        }
    }
}

#[test]
fn news_read_before_the_acceptance_come_right_after_it() {
    // The same, with the order forced: the news is on its topic, and read by the client,
    // before the server has said that it takes the goal.
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let mut server = server_side.serve_action_goals::<Fibonacci>("/fibonacci").unwrap();
    let mut client = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
    // Another writer of the feedback topic stands for a server that is a step ahead.
    let mut ahead = server_side
        .connect_out_dyn(
            "/fibonacci/_action/feedback",
            "example_interfaces/action/Fibonacci_FeedbackMessage",
            Options { history: 8, ..Options::default() },
        )
        .unwrap();
    let message = |id: GoalId, numbers: &[i32]| {
        Value::Struct(vec![
            Value::Struct(vec![Value::Bytes(id.0.to_vec())]),
            Value::Struct(vec![Value::List(numbers.iter().map(|n| Value::I32(*n)).collect())]),
        ])
    };
    let id = client.send_goal(&FibonacciGoal { order: 2 }).unwrap();
    let other = client.send_goal(&FibonacciGoal { order: -1 }).unwrap();
    ahead.set(&message(id, &[1])).unwrap();
    ahead.set(&message(other, &[9])).unwrap();
    ahead.set(&message(GoalId([7; 16]), &[8])).unwrap();
    ahead.set(&message(id, &[1, 2])).unwrap();
    // Read, and kept: nothing is told about a goal that is not known to be taken.
    assert_eq!(events(&mut client), []);
    while let Some((offered, goal)) = server.take_goal().unwrap() {
        if goal.order >= 0 {
            server.accept(offered).unwrap();
        } else {
            server.reject(offered).unwrap();
        }
    }
    // The acceptance first, then the news that were waiting, in order. The news of the
    // goal that was not taken, and of a goal of somebody else, are dropped.
    assert_eq!(
        events(&mut client),
        [
            ActionEvent::Accepted(id),
            ActionEvent::Feedback(id, news(&[1])),
            ActionEvent::Feedback(id, news(&[1, 2])),
            ActionEvent::Rejected(other),
        ]
    );
    server.feedback(id, &news(&[1, 2, 3])).unwrap();
    assert_eq!(events(&mut client), [ActionEvent::Feedback(id, news(&[1, 2, 3]))]);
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

// A server that ends every goal at once with `numbers`.
fn quick_server(dir: PathBuf, component: &'static str, name: &'static str, numbers: &'static [i32]) -> Running {
    Running::start(dir, move |t, stop| {
        let mut c = t.component(component);
        let mut server = c.serve_action::<Fibonacci>(name).unwrap();
        while !stop.load(Ordering::SeqCst) {
            if server.goal().unwrap().is_some() {
                server.succeed(&result(numbers)).unwrap();
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    })
}

#[test]
fn servers_and_clients_of_actions_are_pointed_elsewhere_from_outside_with_all_their_parts() {
    use crom::remote::{self, PortKind};
    let t = TestDomain::new();
    let _a = quick_server(t.dir.clone(), "first", "/fib_a", &[1]);
    let _b = quick_server(t.dir.clone(), "second", "/fib_b", &[2]);
    // A client that keeps sending goals, and says how the last one ended.
    let ended = Arc::new(std::sync::Mutex::new(None::<FibonacciResult>));
    let e = ended.clone();
    let _client = Running::start(t.dir.clone(), move |t, stop| {
        let mut c = t.component("client");
        let mut client = c.action_client::<Fibonacci>("/fib_a").unwrap();
        while !stop.load(Ordering::SeqCst) {
            // A goal sent where nobody serves is lost: sent again once somebody does.
            if !client.busy() && client.server_ready() {
                client.send(&FibonacciGoal { order: 1 }).unwrap();
            }
            match client.result() {
                Ok(Some(outcome)) => *e.lock().unwrap() = Some(outcome.result),
                Ok(None) => {}
                // Not taken, or nobody there: the next goal will be.
                Err(_) => {}
            }
            std::thread::sleep(Duration::from_millis(2));
        }
    });
    let last = || ended.lock().unwrap().clone();
    let until = |what: &str, wanted: &[i32]| {
        let start = Instant::now();
        while last() != Some(result(wanted)) {
            assert!(start.elapsed() < LONG, "{what}: {:?}", last());
            std::thread::sleep(Duration::from_millis(2));
        }
    };
    until("the first server", &[1]);
    let start = Instant::now();
    while remote::ports(&t.domain()).iter().map(|c| c.ports.len()).sum::<usize>() < 3 {
        assert!(start.elapsed() < LONG, "the second server never came");
        std::thread::sleep(Duration::from_millis(2));
    }

    // An action is one port, with its type; its parts are not ports of their own.
    let kinds: Vec<(String, PortKind, String)> = remote::ports(&t.domain())
        .into_iter()
        .flat_map(|c| c.ports.into_iter().map(|p| (p.declared, p.kind, p.ros_type)))
        .collect();
    let fib = FIBONACCI.to_string();
    assert_eq!(
        kinds,
        [
            ("/fib_a".to_string(), PortKind::ActionClient, fib.clone()),
            ("/fib_a".to_string(), PortKind::ActionServer, fib.clone()),
            ("/fib_b".to_string(), PortKind::ActionServer, fib.clone())
        ]
    );

    // The client asks the other server.
    let wait = Duration::from_secs(5);
    let done = remote::remap(&t.domain(), "/client", &[("/fib_a", "/fib_b")], None, wait).unwrap();
    assert_eq!(
        done,
        [remote::Remapped {
            port: "/fib_a".into(),
            kind: PortKind::ActionClient,
            before: "/fib_a".into(),
            now: "/fib_b".into()
        }]
    );
    until("the second server", &[2]);

    // The second server moves, every part of it: nothing of it stays where it was.
    remote::remap(&t.domain(), "/second", &[("/fib_b", "/fib_c")], None, wait).unwrap();
    let topics: Vec<String> = scan(&t.domain().endpoints_dir())
        .unwrap()
        .into_iter()
        .filter_map(|(_, r)| r.ok())
        .filter(|r| r.node == "second")
        .map(|r| r.topic)
        .collect();
    assert!(!topics.is_empty() && topics.iter().all(|topic| topic.starts_with("/fib_c/")), "{topics:?}");
    // The client follows it there, and is answered again.
    *ended.lock().unwrap() = None;
    remote::remap(&t.domain(), "/client", &[("/fib_a", "/fib_c")], None, wait).unwrap();
    until("the second server where it went", &[2]);

    // An action of another type is refused, and nothing changes.
    let mut other_side = t.component("other");
    let _other = other_side.serve_action_bytes("/other", "test_actions/action/Other", Options::default()).unwrap();
    let e = remote::remap(&t.domain(), "/client", &[("/fib_a", "/other")], None, wait).unwrap_err();
    assert!(e.to_string().contains("/other is test_actions/action/Other"), "{e}");
    // Back where they were declared.
    remote::reset(&t.domain(), "/client", wait).unwrap();
    until("the first server again", &[1]);
}

#[test]
fn a_goal_followed_when_its_client_is_pointed_elsewhere_ends_saying_why() {
    use crom::remote;
    let t = TestDomain::new();
    // A server that takes goals and never ends them.
    let _slow = Running::start(t.dir.clone(), |t, stop| {
        let mut c = t.component("slow");
        let mut server = c.serve_action::<Fibonacci>("/slow").unwrap();
        while !stop.load(Ordering::SeqCst) {
            let _ = server.goal().unwrap();
            std::thread::sleep(Duration::from_millis(1));
        }
    });
    let said = Arc::new(std::sync::Mutex::new(None::<(bool, String)>));
    let s = said.clone();
    let sent = Arc::new(AtomicBool::new(false));
    let sent_flag = sent.clone();
    let _client = Running::start(t.dir.clone(), move |t, stop| {
        let mut c = t.component("client");
        let mut client = c.action_client::<Fibonacci>("/slow").unwrap();
        while !client.server_ready() {
            std::thread::sleep(Duration::from_millis(1));
        }
        client.send(&FibonacciGoal { order: 5 }).unwrap();
        sent_flag.store(true, Ordering::SeqCst);
        while !stop.load(Ordering::SeqCst) {
            match client.result() {
                Ok(None) => {}
                Ok(Some(_)) => *s.lock().unwrap() = Some((client.busy(), "ended".into())),
                Err(e) => *s.lock().unwrap() = Some((client.busy(), e.to_string())),
            }
            std::thread::sleep(Duration::from_millis(2));
        }
    });
    let start = Instant::now();
    while !sent.load(Ordering::SeqCst) {
        assert!(start.elapsed() < LONG, "never sent");
        std::thread::sleep(Duration::from_millis(2));
    }
    std::thread::sleep(Duration::from_millis(50));
    assert!(said.lock().unwrap().is_none(), "the goal ended by itself");
    remote::remap(&t.domain(), "/client", &[("/slow", "/elsewhere")], None, Duration::from_secs(5)).unwrap();
    let start = Instant::now();
    while said.lock().unwrap().is_none() {
        assert!(start.elapsed() < LONG, "the goal never ended");
        std::thread::sleep(Duration::from_millis(2));
    }
    let (busy, reason) = said.lock().unwrap().clone().unwrap();
    assert!(!busy, "still busy with a goal nobody will end");
    assert!(reason.contains("pointed elsewhere before the goal ended"), "{reason}");
}

// Until `f` gives something, or too long.
fn until<T>(what: &str, mut f: impl FnMut() -> Option<T>) -> T {
    let deadline = Instant::now() + LONG;
    loop {
        if let Some(found) = f() {
            return found;
        }
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

// Fibonacci in CDR: a goal of `order`, and a sequence (result or news).
fn goal_bytes(order: i32) -> Vec<u8> {
    [&[0u8, 1, 0, 0][..], &order.to_le_bytes()].concat()
}

fn sequence_bytes(sequence: &[i32]) -> Vec<u8> {
    let mut out = vec![0u8, 1, 0, 0];
    out.extend((sequence.len() as u32).to_le_bytes());
    sequence.iter().for_each(|n| out.extend(n.to_le_bytes()));
    out
}

#[test]
fn one_goal_at_a_time_in_bytes_as_other_languages_serve_it() {
    let t = TestDomain::new();
    let (mut s, mut c, mut d) = (t.component("server"), t.component("client"), t.component("other"));
    let mut server = s.serve_goal_bytes("/fib", FIBONACCI, Options::default()).unwrap();
    let mut client = c.action_client::<Fibonacci>("/fib").unwrap();
    let mut other = d.action_client::<Fibonacci>("/fib").unwrap();
    // Nothing to offer, decide, say or end.
    server.poll().unwrap();
    assert_eq!(server.offer().unwrap(), None);
    assert!(reason(server.decide(true).unwrap_err()).contains("no goal waits to be decided on"));
    assert!(reason(server.finish(GoalStatus::Succeeded, &sequence_bytes(&[])).unwrap_err()).contains("no goal"));
    assert!(reason(server.feedback(&sequence_bytes(&[])).unwrap_err()).contains("no goal"));
    assert!(!server.stop_requested().unwrap() && server.goal().is_none() && !server.started());

    // Offered as it came, and not taken: whoever asked is told.
    client.send(&FibonacciGoal { order: -1 }).unwrap();
    let offered = until("a goal", || {
        server.poll().unwrap();
        server.offer().unwrap().map(<[u8]>::to_vec)
    });
    assert_eq!(offered, goal_bytes(-1));
    server.decide(false).unwrap();
    let refused = until("the refusal", || {
        server.poll().unwrap();
        client.result().err()
    });
    assert!(matches!(refused, Error::Unanswered { ref reason, .. } if reason.contains("rejected")), "{refused}");

    // Taken: pursued, with news, ended only as a goal ends.
    client.send(&FibonacciGoal { order: 2 }).unwrap();
    until("a goal", || {
        server.poll().unwrap();
        server.offer().unwrap().map(|_| ())
    });
    server.decide(true).unwrap();
    assert!(server.started() && server.goal() == Some(goal_bytes(2).as_slice()));
    server.poll().unwrap();
    assert!(!server.started(), "started is of the step that took it");
    assert_eq!(server.offer().unwrap(), None, "busy: nothing offered");
    server.feedback(&sequence_bytes(&[0, 1])).unwrap();
    let said = until("news", || {
        server.poll().unwrap();
        client.feedback().unwrap()
    });
    assert_eq!(said, news(&[0, 1]));
    let e = server.finish(GoalStatus::Executing, &sequence_bytes(&[0])).unwrap_err();
    assert!(reason(e).contains("a goal ends as succeeded, canceled or aborted"));
    server.finish(GoalStatus::Succeeded, &sequence_bytes(&[0, 1, 1])).unwrap();
    let outcome = until("the end", || {
        server.poll().unwrap();
        client.result().unwrap()
    });
    assert_eq!(outcome, Outcome { status: GoalStatus::Succeeded, result: result(&[0, 1, 1]) });

    // Busy, three ways: say no to the newcomer, let it wait, or give up for it.
    for busy in [WhenBusy::Reject, WhenBusy::Queue, WhenBusy::Replace] {
        server.when_busy(busy);
        client.send(&FibonacciGoal { order: 5 }).unwrap();
        until("a goal", || {
            server.poll().unwrap();
            server.offer().unwrap().map(|_| ())
        });
        server.decide(true).unwrap();
        other.send(&FibonacciGoal { order: 7 }).unwrap();
        // The newcomer arrives while the first is pursued.
        let stop = until("the newcomer", || {
            server.poll().unwrap();
            match busy {
                WhenBusy::Reject => other.result().err().map(|_| false),
                WhenBusy::Replace => server.stop_requested().unwrap().then_some(true),
                WhenBusy::Queue => {
                    std::thread::sleep(Duration::from_millis(20));
                    Some(server.stop_requested().unwrap())
                }
            }
        });
        assert_eq!(stop, busy == WhenBusy::Replace, "{busy:?}");
        // Ended as asked: given up for another is aborted for whoever asked for it.
        server.finish(GoalStatus::Canceled, &sequence_bytes(&[])).unwrap();
        let first = until("the first", || {
            server.poll().unwrap();
            client.result().unwrap()
        });
        assert_eq!(first.status, GoalStatus::Aborted, "{busy:?}");
        if busy != WhenBusy::Reject {
            // The newcomer is next.
            let next = until("the newcomer offered", || {
                server.poll().unwrap();
                server.offer().unwrap().map(<[u8]>::to_vec)
            });
            assert_eq!(next, goal_bytes(7), "{busy:?}");
            server.decide(true).unwrap();
            server.finish(GoalStatus::Aborted, &sequence_bytes(&[])).unwrap();
            let theirs = until("the newcomer's end", || {
                server.poll().unwrap();
                other.result().unwrap()
            });
            assert_eq!(theirs.status, GoalStatus::Aborted);
        }
    }
    assert!(format!("{client:?}").contains("/fib"));
}

#[test]
fn servers_and_clients_of_actions_take_their_memory_before_a_real_time_cycle() {
    let t = TestDomain::new();
    let rt = || {
        Schedule::every(Duration::from_millis(2))
            .handle_signals(false)
            .realtime(crom::Realtime::IfPermitted)
            .max_cycles(3)
    };
    // Without a capacity, the parts whose types have no largest size are refused before the
    // first cycle, saying what to do.
    let mut c = t.component("unbounded");
    let server = c.serve_action::<Fibonacci>("/fibonacci").unwrap();
    match c.run(rt(), server, |_, server| server.goal().map(|_| ())) {
        Err(Error::Options { reason, .. }) => assert!(reason.contains("declare its capacity"), "{reason}"),
        other => panic!("{:?}", other.map(|r| r.steps)),
    }
    // Declared: every part of servers and clients ready first, and the cycles run.
    let mut c = t.component("rt");
    let options = Options { capacity: 4096, ..Options::default() };
    let server = c.serve_action_with::<Fibonacci>("/fibonacci", options).unwrap();
    let client = c.action_client_with::<Fibonacci>("/fibonacci", options).unwrap();
    let goals = c.serve_goal_bytes("/raw", FIBONACCI, options).unwrap();
    let raw = c.action_client_bytes("/raw", FIBONACCI, options).unwrap();
    let mut sent = false;
    let report = c
        .run(rt(), (server, client, goals, raw), |_, (server, client, goals, _)| {
            if !sent {
                client.send(&FibonacciGoal { order: 1 })?;
                sent = true;
            }
            server.goal()?;
            goals.poll()
        })
        .unwrap();
    assert_eq!(report.steps, 3);
}

#[test]
fn an_action_server_is_asked_on_its_goals_cancels_and_results_and_a_client_on_nothing() {
    // What a run on requests watches (D-161).
    use crom::Port;
    let t = TestDomain::new();
    let (mut server_side, mut client_side) = (t.component("server"), t.component("client"));
    let goals = server_side.serve_action_goals::<Fibonacci>("/fibonacci").unwrap();
    let mut topics = Vec::new();
    goals.request_topics(&mut topics);
    assert_eq!(topics.len(), 3, "{topics:?}");
    assert!(topics.iter().all(|topic| topic.starts_with("/fibonacci/_action/")), "{topics:?}");
    let client = client_side.action_client::<Fibonacci>("/fibonacci").unwrap();
    let mut none = Vec::new();
    client.request_topics(&mut none);
    assert!(none.is_empty(), "{none:?}");
}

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

//! Actions: a goal that takes time, with news while it is pursued and a result at the end.
//!
//! There are no callbacks here either. A server looks, in its step, at the goals that
//! were asked for, accepts or rejects each, says how the ones it pursues are going and
//! how they end. A client sends a goal and looks later at what happened to it: accepted
//! or not, the news, the result.
//!
//! An action is what it is in ROS 2: three services (`send_goal`, `cancel_goal`,
//! `get_result`) and two topics (`feedback`, `status`) under `<name>/_action`, with the
//! same messages. A ROS 2 action client drives a server written here, and the other way
//! round, through the daemon.

use crate::component::{Component, Options};
use crate::error::{Error, MessageError};
use crate::io::{now_ns, BytesIn, BytesOut, Message};
use crate::run::{Port, PortState};
use crate::service::{follow, BytesClient, BytesServer, Movable, Ticket};
use crom_core::endpoint::EndpointRecord;
use crom_idl::cdr::{CdrError, Codec, Value};
use crom_idl::Source;
use crom_shm::control::PortKind;
use std::collections::{BTreeMap, VecDeque};
use std::marker::PhantomData;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// How long the result of a goal is kept after it ended, for whoever asks late.
const RESULT_KEPT: Duration = Duration::from_secs(10);
/// Results of goals that ended kept at most: beyond it the oldest goes first.
const MAX_KEPT: usize = 256;
/// Goals asked for and not decided yet, at most; beyond it the oldest is rejected.
const MAX_OFFERED: usize = 64;

/// The name a goal has: 16 bytes chosen by whoever asks for it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct GoalId(pub [u8; 16]);

impl std::fmt::Display for GoalId {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.0.iter().try_for_each(|byte| write!(f, "{byte:02x}"))
    }
}

impl GoalId {
    // A name nobody else has: from the system, or from what only this process knows.
    fn new() -> Self {
        let mut id = [0u8; 16];
        crom_shm::random_bytes(&mut id);
        GoalId(id)
    }
}

/// Where a goal is, with the numbers of `action_msgs/msg/GoalStatus`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i8)]
pub enum GoalStatus {
    /// Nothing is known of it.
    Unknown = 0,
    /// Accepted, not pursued yet.
    Accepted = 1,
    /// Being pursued.
    Executing = 2,
    /// Being pursued, and asked to stop.
    Canceling = 3,
    /// Reached.
    Succeeded = 4,
    /// Given up because it was asked to stop.
    Canceled = 5,
    /// Given up by the server.
    Aborted = 6,
}

impl GoalStatus {
    /// The status a number stands for.
    pub fn from_code(code: i8) -> Self {
        match code {
            1 => GoalStatus::Accepted,
            2 => GoalStatus::Executing,
            3 => GoalStatus::Canceling,
            4 => GoalStatus::Succeeded,
            5 => GoalStatus::Canceled,
            6 => GoalStatus::Aborted,
            _ => GoalStatus::Unknown,
        }
    }

    /// Whether the goal ended, one way or another.
    pub fn ended(self) -> bool {
        matches!(self, GoalStatus::Succeeded | GoalStatus::Canceled | GoalStatus::Aborted)
    }
}

/// How long `ask` of an action waits when no time is given, in every language (D-136): for a
/// server, and for the whole goal. Longer than a call to a service: a goal takes its time.
pub const ACTION_TIMEOUT: Duration = Duration::from_secs(60);

/// An action type: what `pkg/action/Name` describes.
pub trait Action {
    /// ROS type name, `pkg/action/Name`.
    const TYPE: &'static str;
    /// What is asked for.
    type Goal: Message;
    /// What comes at the end.
    type Result: Message;
    /// The news while the goal is pursued.
    type Feedback: Message;
}

fn message_error(name: &str, reason: impl std::fmt::Display) -> Error {
    Error::Message { topic: name.to_string(), reason: reason.to_string() }
}

fn uuid(id: GoalId) -> Value {
    Value::Struct(vec![Value::Bytes(id.0.to_vec())])
}

fn time(ns: i64) -> Value {
    let (sec, nanosec) = crate::time::ns_to_msg(ns);
    Value::Struct(vec![Value::I32(sec), Value::U32(nanosec)])
}

fn goal_info(id: GoalId, accepted_ns: i64) -> Value {
    Value::Struct(vec![uuid(id), time(accepted_ns)])
}

// The fields of a structure, if the value is one with that many.
fn fields(value: Value, count: usize) -> Option<Vec<Value>> {
    match value {
        Value::Struct(fields) if fields.len() == count => Some(fields),
        _ => None,
    }
}

fn read_uuid(value: Value) -> Option<GoalId> {
    match fields(value, 1)?.pop()? {
        Value::Bytes(bytes) => Some(GoalId(bytes.try_into().ok()?)),
        _ => None,
    }
}

fn read_time(value: Value) -> Option<i64> {
    match fields(value, 2)?.as_slice() {
        [Value::I32(seconds), Value::U32(nanos)] => Some(i64::from(*seconds) * 1_000_000_000 + i64::from(*nanos)),
        _ => None,
    }
}

// The messages an action is made of, by the type of the action.
#[derive(Debug)]
struct Codecs {
    goal: Codec,
    result: Codec,
    feedback: Codec,
    send_goal_request: Codec,
    send_goal_response: Codec,
    get_result_request: Codec,
    get_result_response: Codec,
    feedback_message: Codec,
    cancel_request: Codec,
    cancel_response: Codec,
    status_array: Codec,
}

impl Codecs {
    fn new<S: Source>(component: &Component<S>, name: &str, action: &str) -> Result<Self, Error> {
        let codec = |ros_type: String| component.codec(name, &ros_type);
        Ok(Codecs {
            goal: codec(format!("{action}_Goal"))?,
            result: codec(format!("{action}_Result"))?,
            feedback: codec(format!("{action}_Feedback"))?,
            send_goal_request: codec(format!("{action}_SendGoal_Request"))?,
            send_goal_response: codec(format!("{action}_SendGoal_Response"))?,
            get_result_request: codec(format!("{action}_GetResult_Request"))?,
            get_result_response: codec(format!("{action}_GetResult_Response"))?,
            feedback_message: codec(format!("{action}_FeedbackMessage"))?,
            cancel_request: codec("action_msgs/srv/CancelGoal_Request".to_string())?,
            cancel_response: codec("action_msgs/srv/CancelGoal_Response".to_string())?,
            status_array: codec("action_msgs/msg/GoalStatusArray".to_string())?,
        })
    }
}

// The names of what an action is made of.
struct Parts {
    send_goal: (String, String),
    cancel_goal: (String, String),
    get_result: (String, String),
    feedback: (String, String),
    status: (String, String),
}

impl Parts {
    fn new(name: &str, action: &str) -> Self {
        let part = |what: &str, ros_type: String| (format!("{name}/_action/{what}"), ros_type);
        Parts {
            send_goal: part("send_goal", format!("{action}_SendGoal")),
            cancel_goal: part("cancel_goal", "action_msgs/srv/CancelGoal".to_string()),
            get_result: part("get_result", format!("{action}_GetResult")),
            feedback: part("feedback", format!("{action}_FeedbackMessage")),
            status: part("status", "action_msgs/msg/GoalStatusArray".to_string()),
        }
    }
}

fn check_action_type(name: &str, action: &str) -> Result<(), Error> {
    let parts: Vec<&str> = action.split('/').collect();
    if parts.len() == 3 && parts[1] == "action" && !parts[2].contains('_') {
        Ok(())
    } else {
        Err(message_error(name, format!("'{action}' is not an action type (package/action/Name)")))
    }
}

// A goal the server accepted.
#[derive(Debug)]
struct Pursued {
    status: GoalStatus,
    accepted_ns: i64,
    // The result, once it ended, and when that was.
    result: Option<(Vec<u8>, Instant)>,
    // Who asked for the result before there was one.
    waiting: Vec<Ticket>,
}

/// The server of an action, as encoded messages.
#[derive(Debug)]
pub struct BytesActionServer {
    name: String,
    send_goal: BytesServer,
    cancel_goal: BytesServer,
    get_result: BytesServer,
    feedback: BytesOut,
    status: BytesOut,
    codecs: Codecs,
    // Asked for and not looked at yet: the goal, as a message of its own.
    offered: VecDeque<(GoalId, Ticket, Vec<u8>)>,
    // Looked at and not decided yet.
    undecided: BTreeMap<GoalId, Ticket>,
    goals: BTreeMap<GoalId, Pursued>,
    // The goals asked to stop that the component was not told about yet.
    canceled: VecDeque<GoalId>,
    goal: Vec<u8>,
    movable: Movable,
}

// Why a goal that did not end with a result ended for its client.
const REJECTED: &str = "the server rejected the goal";
const LOST: &str = "the client was pointed elsewhere before the goal ended";

// The record an action is a port with: its name and type, in the component of its parts.
fn action_record(part: &EndpointRecord, name: &str, action_type: &str) -> EndpointRecord {
    EndpointRecord { topic: name.to_string(), ros_type: action_type.to_string(), ..part.clone() }
}

impl BytesActionServer {
    fn movable(&mut self) -> &mut Movable {
        &mut self.movable
    }

    // What was asked from outside: served under another name, all its parts at once.
    // Goals pursued go on, and their news and results go out under the new name.
    fn outside(&mut self) {
        follow(self, Self::movable, Self::move_to);
    }

    fn move_to(&mut self, topic: &str) -> Result<(), Error> {
        let old = self.name.clone();
        if topic == old {
            return Ok(());
        }
        let action_type = self.movable.record().ros_type.clone();
        let (new, back) = (Parts::new(topic, &action_type), Parts::new(&old, &action_type));
        let moved = (|| {
            self.feedback.remap(&new.feedback.0)?;
            self.status.remap(&new.status.0)?;
            self.get_result.move_to(&new.get_result.0)?;
            self.cancel_goal.move_to(&new.cancel_goal.0)?;
            self.send_goal.move_to(&new.send_goal.0)?;
            self.movable.moved(topic)
        })();
        if let Err(e) = moved {
            // As it was, every part.
            let _ = self.feedback.remap(&back.feedback.0);
            let _ = self.status.remap(&back.status.0);
            let _ = self.get_result.move_to(&back.get_result.0);
            let _ = self.cancel_goal.move_to(&back.cancel_goal.0);
            let _ = self.send_goal.move_to(&back.send_goal.0);
            return Err(e);
        }
        self.name = topic.to_string();
        // Who looks at the status there learns what this server pursues.
        self.tell_status()
    }

    /// Fully qualified name of the action.
    pub fn name(&self) -> &str {
        &self.name
    }

    fn cdr(&self, e: CdrError) -> Error {
        message_error(&self.name, e)
    }

    /// Looks at what arrived: goals, requests to stop, requests for results. Every
    /// other operation does it too; a server that has nothing else to do in a step
    /// calls it so that results and requests to stop are attended.
    pub fn poll(&mut self) -> Result<(), Error> {
        self.outside();
        let mut first_error = None;
        // Goals. One that cannot be read is not a goal: it gets no answer.
        while let Some((request, ticket)) = self.send_goal.take()? {
            let parsed = self.codecs.send_goal_request.decode(request).ok().and_then(|v| {
                let mut parts = fields(v, 2)?;
                let goal = parts.pop()?;
                Some((read_uuid(parts.pop()?)?, goal))
            });
            let Some((id, goal)) = parsed else {
                first_error.get_or_insert(message_error(&self.name, "a goal that cannot be read was ignored"));
                continue;
            };
            let known = self.goals.contains_key(&id)
                || self.undecided.contains_key(&id)
                || self.offered.iter().any(|(other, _, _)| *other == id);
            match self.codecs.goal.encode(&goal) {
                Ok(bytes) if !known => self.offered.push_back((id, ticket, bytes)),
                // A name that is taken, or a goal that is none: rejected.
                _ => self.answer_goal(ticket, false)?,
            }
            while self.offered.len() > MAX_OFFERED {
                if let Some((_, ticket, _)) = self.offered.pop_front() {
                    self.answer_goal(ticket, false)?;
                }
            }
        }
        // Requests to stop.
        let mut changed = false;
        while let Some((request, ticket)) = self.cancel_goal.take()? {
            let asked = self.codecs.cancel_request.decode(request).ok().and_then(|v| {
                let mut info = fields(fields(v, 1)?.pop()?, 2)?;
                let stamp = read_time(info.pop()?)?;
                Some((read_uuid(info.pop()?)?, stamp))
            });
            let Some((id, stamp)) = asked else { continue };
            let (code, stopping) = self.stop(id, stamp);
            changed |= !stopping.is_empty();
            let infos = stopping.iter().map(|(id, accepted)| goal_info(*id, *accepted)).collect();
            let response = Value::Struct(vec![Value::I8(code), Value::List(infos)]);
            let bytes = self.codecs.cancel_response.encode(&response).map_err(|e| self.cdr(e))?;
            self.cancel_goal.reply(ticket, &bytes)?;
        }
        // Requests for results: answered now if the goal ended, later otherwise.
        while let Some((request, ticket)) = self.get_result.take()? {
            let id = self.codecs.get_result_request.decode(request).ok().and_then(|v| read_uuid(fields(v, 1)?.pop()?));
            let Some(id) = id else { continue };
            match self.goals.get_mut(&id) {
                Some(goal) if goal.result.is_none() => goal.waiting.push(ticket),
                Some(goal) => {
                    let (status, result) = (goal.status, goal.result.as_ref().map(|(bytes, _)| bytes.clone()));
                    self.answer_result(ticket, status, result.as_deref())?;
                }
                None => self.answer_result(ticket, GoalStatus::Unknown, None)?,
            }
        }
        // What ended long ago is forgotten.
        let before = self.goals.len();
        self.goals.retain(|_, goal| goal.result.as_ref().map_or(true, |(_, when)| when.elapsed() < RESULT_KEPT));
        self.forget_the_oldest();
        if changed || self.goals.len() != before {
            self.tell_status()?;
        }
        first_error.map_or(Ok(()), Err)
    }

    // Marks as asked to stop the goals a request names, as ROS 2 reads it: one goal, the
    // ones accepted before an instant, or all of them. Returns the code of the answer
    // and the goals that are stopping, with when each was accepted.
    fn stop(&mut self, id: GoalId, stamp: i64) -> (i8, Vec<(GoalId, i64)>) {
        const NONE: i8 = 0;
        const REJECTED: i8 = 1;
        const UNKNOWN_GOAL: i8 = 2;
        const TERMINATED: i8 = 3;
        let (one, by_time) = (id.0 != [0; 16], stamp != 0);
        let mut stopping = Vec::new();
        for (other, goal) in &mut self.goals {
            let named = (one && *other == id) || (by_time && goal.accepted_ns <= stamp) || (!one && !by_time);
            if named && !goal.status.ended() {
                if goal.status != GoalStatus::Canceling {
                    goal.status = GoalStatus::Canceling;
                    self.canceled.push_back(*other);
                }
                stopping.push((*other, goal.accepted_ns));
            }
        }
        let code = match (stopping.is_empty(), one, self.goals.get(&id)) {
            (false, _, _) => NONE,
            (true, true, None) => UNKNOWN_GOAL,
            (true, true, Some(_)) => TERMINATED,
            (true, false, _) => REJECTED,
        };
        (code, stopping)
    }

    fn answer_goal(&mut self, ticket: Ticket, accepted: bool) -> Result<(), Error> {
        let response = Value::Struct(vec![Value::Bool(accepted), time(now_ns())]);
        let bytes = self.codecs.send_goal_response.encode(&response).map_err(|e| self.cdr(e))?;
        self.send_goal.reply(ticket, &bytes)
    }

    fn answer_result(&mut self, ticket: Ticket, status: GoalStatus, result: Option<&[u8]>) -> Result<(), Error> {
        let result = match result {
            Some(bytes) => self.codecs.result.decode(bytes).map_err(|e| self.cdr(e))?,
            None => self.codecs.result.zero(),
        };
        let response = Value::Struct(vec![Value::I8(status as i8), result]);
        let bytes = self.codecs.get_result_response.encode(&response).map_err(|e| self.cdr(e))?;
        self.get_result.reply(ticket, &bytes)
    }

    // A server that ends goals faster than their results expire keeps the newest ones.
    fn forget_the_oldest(&mut self) {
        let ended = self.goals.values().filter(|goal| goal.result.is_some()).count();
        if ended <= MAX_KEPT {
            return;
        }
        let mut when: Vec<Instant> = self.goals.values().filter_map(|goal| goal.result.as_ref().map(|r| r.1)).collect();
        when.sort_unstable();
        let limit = when[ended - MAX_KEPT];
        self.goals.retain(|_, goal| goal.result.as_ref().map_or(true, |(_, ended)| *ended >= limit));
    }

    fn tell_status(&mut self) -> Result<(), Error> {
        let list = self
            .goals
            .iter()
            .map(|(id, goal)| Value::Struct(vec![goal_info(*id, goal.accepted_ns), Value::I8(goal.status as i8)]))
            .collect();
        let bytes =
            self.codecs.status_array.encode(&Value::Struct(vec![Value::List(list)])).map_err(|e| self.cdr(e))?;
        match self.status.set(&bytes) {
            // So many goals at once that their status does not fit: the goals go on, and
            // the status is told again when it does.
            Ok(_) | Err(Error::TooLarge { .. }) => Ok(()),
            Err(e) => Err(e),
        }
    }

    /// The next goal that was asked for and not looked at yet, oldest first: its name
    /// and the goal, as a message. It must be accepted or rejected.
    pub fn take_goal(&mut self) -> Result<Option<(GoalId, &[u8])>, Error> {
        self.poll()?;
        let Some((id, ticket, goal)) = self.offered.pop_front() else { return Ok(None) };
        self.undecided.insert(id, ticket);
        self.goal = goal;
        Ok(Some((id, &self.goal)))
    }

    /// Accepts a goal: the server pursues it from now on, until it says how it ended.
    pub fn accept(&mut self, id: GoalId) -> Result<(), Error> {
        let ticket = self.undecided.remove(&id).ok_or_else(|| message_error(&self.name, "not a goal to decide on"))?;
        let accepted_ns = now_ns();
        self.goals
            .insert(id, Pursued { status: GoalStatus::Executing, accepted_ns, result: None, waiting: Vec::new() });
        self.answer_goal(ticket, true)?;
        self.tell_status()
    }

    /// Rejects a goal: whoever asked is told, and nothing else happens.
    pub fn reject(&mut self, id: GoalId) -> Result<(), Error> {
        let ticket = self.undecided.remove(&id).ok_or_else(|| message_error(&self.name, "not a goal to decide on"))?;
        self.answer_goal(ticket, false)
    }

    /// Where a goal is; [`GoalStatus::Unknown`] for one this server does not pursue.
    pub fn status(&self, id: GoalId) -> GoalStatus {
        self.goals.get(&id).map_or(GoalStatus::Unknown, |goal| goal.status)
    }

    /// Whether a goal that is being pursued was asked to stop.
    pub fn cancel_requested(&mut self, id: GoalId) -> Result<bool, Error> {
        self.poll()?;
        Ok(self.status(id) == GoalStatus::Canceling)
    }

    /// The next goal that was asked to stop and that the component was not told about
    /// yet. The server keeps pursuing it until the component says how it ended.
    pub fn take_cancel(&mut self) -> Result<Option<GoalId>, Error> {
        self.poll()?;
        while let Some(id) = self.canceled.pop_front() {
            if self.status(id) == GoalStatus::Canceling {
                return Ok(Some(id));
            }
        }
        Ok(None)
    }

    /// The goals being pursued right now.
    pub fn pursued(&self) -> impl Iterator<Item = GoalId> + '_ {
        self.goals.iter().filter(|(_, goal)| !goal.status.ended()).map(|(id, _)| *id)
    }

    /// How many goals were asked for and wait to be looked at.
    pub fn waiting(&self) -> usize {
        self.offered.len()
    }

    /// Says how a goal is going: `feedback` is a message of the feedback type of the action.
    pub fn feedback(&mut self, id: GoalId, feedback: &[u8]) -> Result<(), Error> {
        if self.goals.get(&id).map_or(true, |goal| goal.status.ended()) {
            return Err(message_error(&self.name, "news of a goal that is not being pursued"));
        }
        let news = self.codecs.feedback.decode(feedback).map_err(|e| self.cdr(e))?;
        let message = Value::Struct(vec![uuid(id), news]);
        let bytes = self.codecs.feedback_message.encode(&message).map_err(|e| self.cdr(e))?;
        self.feedback.set(&bytes).map(|_| ())
    }

    /// The goal was reached: `result` is a message of the result type of the action.
    pub fn succeed(&mut self, id: GoalId, result: &[u8]) -> Result<(), Error> {
        self.finish(id, GoalStatus::Succeeded, result)
    }

    /// The server gives the goal up.
    pub fn abort(&mut self, id: GoalId, result: &[u8]) -> Result<(), Error> {
        self.finish(id, GoalStatus::Aborted, result)
    }

    /// The goal was given up because it was asked to stop.
    pub fn canceled(&mut self, id: GoalId, result: &[u8]) -> Result<(), Error> {
        if self.status(id) != GoalStatus::Canceling {
            return Err(message_error(&self.name, "a goal that was not asked to stop cannot end as canceled"));
        }
        self.finish(id, GoalStatus::Canceled, result)
    }

    fn finish(&mut self, id: GoalId, status: GoalStatus, result: &[u8]) -> Result<(), Error> {
        // What is not a result of this action is not kept.
        self.codecs.result.decode(result).map_err(|e| self.cdr(e))?;
        // Whoever already asked for the result gets it now, not a look later. (A goal
        // that cannot be read is reported where goals are taken, not here.)
        match self.poll() {
            Ok(()) | Err(Error::Message { .. }) => {}
            Err(e) => return Err(e),
        }
        let goal = match self.goals.get_mut(&id) {
            Some(goal) if !goal.status.ended() => goal,
            _ => return Err(message_error(&self.name, "the end of a goal that is not being pursued")),
        };
        goal.status = status;
        goal.result = Some((result.to_vec(), Instant::now()));
        let waiting = std::mem::take(&mut goal.waiting);
        for ticket in waiting {
            self.answer_result(ticket, status, Some(result))?;
        }
        self.forget_the_oldest();
        self.tell_status()
    }
}

/// What happened to a goal a client sent, as encoded messages.
#[derive(Debug, Clone, PartialEq)]
pub enum BytesActionEvent {
    /// The server pursues it.
    Accepted(GoalId),
    /// The server will not pursue it.
    Rejected(GoalId),
    /// How it is going: a message of the feedback type.
    Feedback(GoalId, Vec<u8>),
    /// How it ended, and a message of the result type.
    Finished(GoalId, GoalStatus, Vec<u8>),
    /// The client was pointed elsewhere (`crom remap`) before it ended: nothing more of
    /// it will come.
    Lost(GoalId),
}

/// A client of an action, as encoded messages.
#[derive(Debug)]
pub struct BytesActionClient {
    name: String,
    send_goal: BytesClient,
    cancel_goal: BytesClient,
    get_result: BytesClient,
    feedback: BytesIn,
    _status: BytesIn,
    codecs: Codecs,
    // The goals sent, by the number of the request that carries each.
    sent: BTreeMap<u64, GoalId>,
    results: BTreeMap<u64, GoalId>,
    // The goals the server pursues for this client.
    pursued: Vec<GoalId>,
    events: VecDeque<BytesActionEvent>,
    // News of goals that were sent and whose acceptance has not been read yet: the two
    // come by different ways, and the news may be read first.
    early: Vec<(GoalId, Vec<u8>)>,
    // The simple way: the one goal this client follows, its news not handed out yet,
    // how it ended (`Err` for a goal the server did not take), and what was lent last.
    followed: Option<GoalId>,
    news: VecDeque<Vec<u8>>,
    outcome: Option<Result<(GoalStatus, Vec<u8>), String>>,
    lent: Vec<u8>,
    movable: Movable,
}

impl BytesActionClient {
    fn movable(&mut self) -> &mut Movable {
        &mut self.movable
    }

    // What was asked from outside: asks another action, all its parts at once. What is
    // still due from the old server does not come.
    fn outside(&mut self) {
        follow(self, Self::movable, Self::move_to);
    }

    fn move_to(&mut self, topic: &str) -> Result<(), Error> {
        let old = self.name.clone();
        if topic == old {
            return Ok(());
        }
        let action_type = self.movable.record().ros_type.clone();
        let (new, back) = (Parts::new(topic, &action_type), Parts::new(&old, &action_type));
        let moved = (|| {
            self.feedback.remap(&new.feedback.0)?;
            self._status.remap(&new.status.0)?;
            self.get_result.move_to(&new.get_result.0)?;
            self.cancel_goal.move_to(&new.cancel_goal.0)?;
            self.send_goal.move_to(&new.send_goal.0)?;
            self.movable.moved(topic)
        })();
        if let Err(e) = moved {
            let _ = self.feedback.remap(&back.feedback.0);
            let _ = self._status.remap(&back.status.0);
            let _ = self.get_result.move_to(&back.get_result.0);
            let _ = self.cancel_goal.move_to(&back.cancel_goal.0);
            let _ = self.send_goal.move_to(&back.send_goal.0);
            return Err(e);
        }
        self.name = topic.to_string();
        // What was asked of the old server will not come: said once for each goal, and
        // the client is free for the next one.
        let mut lost: Vec<GoalId> = self.sent.values().chain(self.results.values()).copied().collect();
        lost.append(&mut self.pursued);
        lost.extend(self.followed);
        lost.sort_unstable();
        lost.dedup();
        self.sent.clear();
        self.results.clear();
        self.early.clear();
        self.events.extend(lost.into_iter().map(BytesActionEvent::Lost));
        Ok(())
    }

    /// Asks for a goal and waits until it ends, all in one: waits for a server if there
    /// is none yet, sends the goal (a message of the goal type), calls `news` with each
    /// piece of news in order, and returns how it ended. Within `timeout` in all; past it
    /// the server is asked to stop, and it is an [`Error::Unanswered`], as it is if nobody
    /// serves, the goal is rejected, or the process is being shut down (Ctrl-C). Within
    /// [`ACTION_TIMEOUT`] (60 s), the same in every language.
    ///
    /// Not for a step that must not block: there, [`BytesActionClient::send`] and
    /// [`BytesActionClient::result`].
    pub fn ask(&mut self, goal: &[u8], news: impl FnMut(&[u8])) -> Result<(GoalStatus, &[u8]), Error> {
        self.ask_within(goal, ACTION_TIMEOUT, news)
    }

    /// [`BytesActionClient::ask`], within `timeout` instead of [`ACTION_TIMEOUT`].
    pub fn ask_within(
        &mut self,
        goal: &[u8],
        timeout: Duration,
        mut news: impl FnMut(&[u8]),
    ) -> Result<(GoalStatus, &[u8]), Error> {
        crate::run::may_wait(&self.name, "ask()", "send() and, in the cycles that follow, feedback() and result()")?;
        let deadline = Instant::now() + timeout;
        let base = self.send_goal.base().to_path_buf();
        let name = self.name.clone();
        if !crate::service::wait_for_server(&base, &name, deadline, || self.server_ready())? {
            return Err(Error::Unanswered {
                name: self.name.clone(),
                reason: format!("nobody serves it (waited {timeout:?})"),
            });
        }
        self.send(goal)?;
        loop {
            // Every piece of news, in order: whoever waits here has time for all of them.
            self.follow()?;
            while let Some(piece) = self.news.pop_front() {
                news(&piece);
            }
            if self.outcome.is_some() {
                let name = self.name.clone();
                return self
                    .result()?
                    .ok_or(Error::Unanswered { name, reason: "the goal ended without an outcome".to_string() });
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() || crom_shm::shutdown::requested() {
                // Nobody is waiting for it any more.
                self.stop()?;
                self.followed = None;
                let reason = if left.is_zero() {
                    format!("the goal did not end in {timeout:?}")
                } else {
                    "the process is shutting down".to_string()
                };
                return Err(Error::Unanswered { name: self.name.clone(), reason });
            }
            self.wait(left.min(crate::service::WAIT_SLICE))?;
        }
    }

    /// Sends a goal, which becomes the one this client follows: [`BytesActionClient::feedback`]
    /// and [`BytesActionClient::result`] speak of it. It does not wait.
    pub fn send(&mut self, goal: &[u8]) -> Result<(), Error> {
        let id = self.send_goal(goal)?;
        self.news.clear();
        (self.followed, self.outcome) = (Some(id), None);
        Ok(())
    }

    // Looks at what happened and keeps what is about the goal this client follows.
    fn follow(&mut self) -> Result<(), Error> {
        while let Some(event) = self.take()? {
            match event {
                BytesActionEvent::Feedback(id, news) if Some(id) == self.followed => self.news.push_back(news),
                BytesActionEvent::Rejected(id) if Some(id) == self.followed => {
                    self.outcome = Some(Err(REJECTED.to_string()));
                }
                BytesActionEvent::Lost(id) if Some(id) == self.followed => self.outcome = Some(Err(LOST.to_string())),
                BytesActionEvent::Finished(id, status, result) if Some(id) == self.followed => {
                    self.outcome = Some(Ok((status, result)));
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// News of the goal this client follows, once: the latest one (the older ones are
    /// dropped), or with `latest` false the next one in order. `None` when there is
    /// nothing that was not given yet.
    pub fn feedback(&mut self, latest: bool) -> Result<Option<&[u8]>, Error> {
        self.follow()?;
        let news = if latest { self.news.drain(..).next_back() } else { self.news.pop_front() };
        Ok(match news {
            Some(news) => {
                self.lent = news;
                Some(&self.lent)
            }
            None => None,
        })
    }

    /// How the goal this client follows ended, once, when it has: its status and its
    /// result. `None` until then, and afterwards. A goal the server did not take is an
    /// [`Error::Unanswered`].
    pub fn result(&mut self) -> Result<Option<(GoalStatus, &[u8])>, Error> {
        self.follow()?;
        match self.outcome.take() {
            None => Ok(None),
            Some(ended) => {
                self.followed = None;
                match ended {
                    Ok((status, result)) => {
                        self.lent = result;
                        Ok(Some((status, &self.lent)))
                    }
                    Err(reason) => Err(Error::Unanswered { name: self.name.clone(), reason }),
                }
            }
        }
    }

    /// Whether this client follows a goal that has not ended yet.
    pub fn busy(&self) -> bool {
        self.followed.is_some()
    }

    /// Asks the server to stop pursuing the goal this client follows.
    pub fn stop(&mut self) -> Result<(), Error> {
        match self.followed {
            Some(id) => self.cancel(id),
            None => Ok(()),
        }
    }

    /// Fully qualified name of the action.
    pub fn name(&self) -> &str {
        &self.name
    }

    fn cdr(&self, e: CdrError) -> Error {
        message_error(&self.name, e)
    }

    /// Whether a server of the action is there. A goal sent while there is none is
    /// asked of nobody.
    pub fn server_ready(&mut self) -> bool {
        self.outside();
        self.send_goal.server_ready() && self.get_result.server_ready() && self.cancel_goal.server_ready()
    }

    /// Sends a goal (a message of the goal type of the action) and returns the name it
    /// was given. It does not wait: [`BytesActionClient::take`] tells what happens to it.
    pub fn send_goal(&mut self, goal: &[u8]) -> Result<GoalId, Error> {
        self.outside();
        let id = GoalId::new();
        let goal = self.codecs.goal.decode(goal).map_err(|e| self.cdr(e))?;
        let request = Value::Struct(vec![uuid(id), goal]);
        let bytes = self.codecs.send_goal_request.encode(&request).map_err(|e| self.cdr(e))?;
        let number = self.send_goal.call(&bytes)?;
        self.sent.insert(number, id);
        Ok(id)
    }

    /// Asks the server to stop pursuing a goal. The goal still ends, as canceled or
    /// otherwise, and [`BytesActionClient::take`] tells.
    pub fn cancel(&mut self, id: GoalId) -> Result<(), Error> {
        let request = Value::Struct(vec![goal_info(id, 0)]);
        let bytes = self.codecs.cancel_request.encode(&request).map_err(|e| self.cdr(e))?;
        self.cancel_goal.call(&bytes).map(|_| ())
    }

    // Looks at what arrived and queues what it means.
    fn poll(&mut self) -> Result<(), Error> {
        self.outside();
        while let Some((number, answer)) = self.send_goal.take()? {
            let Some(id) = self.sent.remove(&number) else { continue };
            let accepted = self
                .codecs
                .send_goal_response
                .decode(answer)
                .ok()
                .and_then(|v| match fields(v, 2)?.first() {
                    Some(Value::Bool(accepted)) => Some(*accepted),
                    _ => None,
                })
                .unwrap_or(false);
            if !accepted {
                self.early.retain(|(other, _)| *other != id);
                self.events.push_back(BytesActionEvent::Rejected(id));
                continue;
            }
            // The result is asked for at once: it comes when the goal ends.
            let request = self.codecs.get_result_request.encode(&Value::Struct(vec![uuid(id)]));
            let request = request.map_err(|e| self.cdr(e))?;
            let asked = self.get_result.call(&request)?;
            self.results.insert(asked, id);
            self.pursued.push(id);
            self.events.push_back(BytesActionEvent::Accepted(id));
            // The news that were read before the acceptance come right after it.
            let mut index = 0;
            while index < self.early.len() {
                if self.early[index].0 == id {
                    let (_, news) = self.early.remove(index);
                    self.events.push_back(BytesActionEvent::Feedback(id, news));
                } else {
                    index += 1;
                }
            }
        }
        // The answers to requests to stop say nothing the end of the goal will not say.
        while self.cancel_goal.take()?.is_some() {}
        // The news of the goals of this client; the ones of other clients are theirs.
        let (codecs, pursued, events) = (&self.codecs, &self.pursued, &mut self.events);
        let (sent, early) = (&self.sent, &mut self.early);
        self.feedback.drain(|message, _| {
            let news = codecs.feedback_message.decode(message).ok().and_then(|v| {
                let mut parts = fields(v, 2)?;
                let news = parts.pop()?;
                Some((read_uuid(parts.pop()?)?, news))
            });
            if let Some((id, news)) = news {
                let (ours, waiting) = (pursued.contains(&id), sent.values().any(|other| *other == id));
                if ours || waiting {
                    if let Ok(bytes) = codecs.feedback.encode(&news) {
                        if ours {
                            events.push_back(BytesActionEvent::Feedback(id, bytes));
                        } else {
                            early.push((id, bytes));
                        }
                    }
                }
            }
        })?;
        while let Some((number, answer)) = self.get_result.take()? {
            let Some(id) = self.results.remove(&number) else { continue };
            self.pursued.retain(|other| *other != id);
            let ended = self.codecs.get_result_response.decode(answer).ok().and_then(|v| {
                let mut parts = fields(v, 2)?;
                let result = parts.pop()?;
                match parts.pop()? {
                    Value::I8(status) => Some((GoalStatus::from_code(status), result)),
                    _ => None,
                }
            });
            let (status, result) = ended.unwrap_or_else(|| (GoalStatus::Unknown, self.codecs.result.zero()));
            let bytes = self.codecs.result.encode(&result).map_err(|e| self.cdr(e))?;
            self.events.push_back(BytesActionEvent::Finished(id, status, bytes));
        }
        Ok(())
    }

    /// The next thing that happened to the goals of this client. `None` when nothing
    /// new did.
    pub fn take(&mut self) -> Result<Option<BytesActionEvent>, Error> {
        if self.events.is_empty() {
            self.poll()?;
        }
        Ok(self.events.pop_front())
    }

    /// Blocks until something may have happened, for at most `timeout`. Not for a step
    /// that must not block.
    pub fn wait(&mut self, timeout: Duration) -> Result<bool, Error> {
        if !self.events.is_empty() {
            return Ok(true);
        }
        if !timeout.is_zero() {
            crate::run::may_wait(&self.name, "wait()", "feedback() and result() in the cycles that follow")?;
        }
        // News and answers come by different ways: short waits on one, looking at all.
        let deadline = Instant::now() + timeout;
        loop {
            self.poll()?;
            let left = deadline.saturating_duration_since(Instant::now());
            // Asked to stop: every wait of CROM wakes, with nothing new.
            if !self.events.is_empty() || left.is_zero() || crom_shm::shutdown::requested() {
                return Ok(!self.events.is_empty());
            }
            self.get_result.wait(left.min(Duration::from_millis(5)))?;
        }
    }
}

impl<S: Source> Component<S> {
    /// Serves an action whose type is only known by name (`pkg/action/Name`), as
    /// encoded messages.
    pub fn serve_action_bytes(
        &mut self,
        name: &str,
        action_type: &str,
        options: Options,
    ) -> Result<BytesActionServer, Error> {
        let name = self.resolve(name)?;
        check_action_type(&name, action_type)?;
        let parts = Parts::new(&name, action_type);
        let codecs = Codecs::new(self, &name, action_type)?;
        // The topics first, the service that takes goals last: a client that finds the
        // server finds everything it is made of.
        let feedback =
            self.connect_out_bytes_as(&parts.feedback.0, &parts.feedback.1, options, crate::shape::Class::Feedback)?;
        let status =
            self.connect_out_bytes(&parts.status.0, &parts.status.1, Options { transient_local: true, ..options })?;
        let get_result = self.serve_bytes(&parts.get_result.0, &parts.get_result.1, options)?;
        let cancel_goal = self.serve_bytes(&parts.cancel_goal.0, &parts.cancel_goal.1, options)?;
        let send_goal = self.serve_bytes(&parts.send_goal.0, &parts.send_goal.1, options)?;
        let record = action_record(send_goal.record(), &name, action_type);
        let movable = Movable::new(self.domain(), record, None, Some(PortKind::ActionServer));
        let mut server = BytesActionServer {
            name,
            send_goal,
            cancel_goal,
            get_result,
            feedback,
            status,
            codecs,
            offered: VecDeque::new(),
            undecided: BTreeMap::new(),
            goals: BTreeMap::new(),
            canceled: VecDeque::new(),
            goal: Vec::new(),
            movable,
        };
        // Nobody is being pursued: said from the start, for whoever looks at the status.
        server.tell_status()?;
        Ok(server)
    }

    /// Asks an action whose type is only known by name, as encoded messages.
    pub fn action_client_bytes(
        &mut self,
        name: &str,
        action_type: &str,
        options: Options,
    ) -> Result<BytesActionClient, Error> {
        let name = self.resolve(name)?;
        check_action_type(&name, action_type)?;
        let parts = Parts::new(&name, action_type);
        let codecs = Codecs::new(self, &name, action_type)?;
        let feedback = self.connect_in_bytes(&parts.feedback.0, &parts.feedback.1, options)?;
        let status =
            self.connect_in_bytes(&parts.status.0, &parts.status.1, Options { transient_local: true, ..options })?;
        let send_goal = self.client_bytes(&parts.send_goal.0, &parts.send_goal.1, options)?;
        let cancel_goal = self.client_bytes(&parts.cancel_goal.0, &parts.cancel_goal.1, options)?;
        let get_result = self.client_bytes(&parts.get_result.0, &parts.get_result.1, options)?;
        let record = action_record(send_goal.record(), &name, action_type);
        let movable = Movable::new(self.domain(), record, None, Some(PortKind::ActionClient));
        Ok(BytesActionClient {
            name,
            send_goal,
            cancel_goal,
            get_result,
            feedback,
            _status: status,
            codecs,
            sent: BTreeMap::new(),
            results: BTreeMap::new(),
            pursued: Vec::new(),
            events: VecDeque::new(),
            early: Vec::new(),
            followed: None,
            news: VecDeque::new(),
            outcome: None,
            lent: Vec::new(),
            movable,
        })
    }

    /// Serves an action, one goal at a time: the simple way, and the usual one.
    pub fn serve_action<A: Action>(&mut self, name: &str) -> Result<ActionServer<A>, Error> {
        self.serve_action_with(name, Options::default())
    }

    /// Like [`Component::serve_action`], with options: `capacity` is the largest
    /// message of the action.
    pub fn serve_action_with<A: Action>(&mut self, name: &str, options: Options) -> Result<ActionServer<A>, Error> {
        let raw = self.serve_goal_bytes(name, A::TYPE, options)?;
        Ok(ActionServer { raw, buffer: Vec::new(), goal: None, accept: None })
    }

    /// Serves an action, one goal at a time, whose type is only known by name, as
    /// encoded messages.
    pub fn serve_goal_bytes(
        &mut self,
        name: &str,
        action_type: &str,
        options: Options,
    ) -> Result<BytesGoalServer, Error> {
        Ok(BytesGoalServer::new(self.serve_action_bytes(name, action_type, options)?))
    }

    /// Serves an action whose server pursues several goals at once, each with its name.
    pub fn serve_action_goals<A: Action>(&mut self, name: &str) -> Result<GoalsServer<A>, Error> {
        let raw = self.serve_action_bytes(name, A::TYPE, Options::default())?;
        Ok(GoalsServer { raw, buffer: Vec::new(), _action: PhantomData })
    }

    /// Asks an action. It does not need to be served yet.
    pub fn action_client<A: Action>(&mut self, name: &str) -> Result<ActionClient<A>, Error> {
        self.action_client_with(name, Options::default())
    }

    /// Like [`Component::action_client`], with options.
    pub fn action_client_with<A: Action>(&mut self, name: &str, options: Options) -> Result<ActionClient<A>, Error> {
        let raw = self.action_client_bytes(name, A::TYPE, options)?;
        Ok(ActionClient {
            raw,
            buffer: Vec::new(),
            current: None,
            news: VecDeque::new(),
            outcome: None,
            _action: PhantomData,
        })
    }
}

fn typed(name: &str, e: MessageError) -> Error {
    message_error(name, e.0)
}

/// The server of an action that pursues several goals at once: each goal has a name
/// ([`GoalId`]), and the server says of which one it speaks. For a server that pursues
/// one goal at a time, [`ActionServer`] is simpler.
///
/// ```ignore
/// let mut fibonacci = component.serve_action_goals::<Fibonacci>("/fibonacci")?;
/// // In the step of the component:
/// if let Some((id, goal)) = fibonacci.take_goal()? {
///     if goal.order >= 0 { fibonacci.accept(id)? } else { fibonacci.reject(id)? }
/// }
/// // ...and for a goal it pursues:
/// fibonacci.feedback(id, &news)?;
/// fibonacci.succeed(id, &result)?;
/// ```
#[derive(Debug)]
pub struct GoalsServer<A: Action> {
    raw: BytesActionServer,
    buffer: Vec<u8>,
    _action: PhantomData<A>,
}

impl<A: Action> GoalsServer<A> {
    /// Fully qualified name of the action.
    pub fn name(&self) -> &str {
        self.raw.name()
    }

    /// Looks at what arrived. See [`BytesActionServer::poll`].
    pub fn poll(&mut self) -> Result<(), Error> {
        self.raw.poll()
    }

    /// The next goal that was asked for and not looked at yet: it must be accepted or
    /// rejected. A goal that cannot be decoded is rejected here, and reported.
    pub fn take_goal(&mut self) -> Result<Option<(GoalId, A::Goal)>, Error> {
        let Some((id, goal)) = self.raw.take_goal()?.map(|(id, bytes)| (id, A::Goal::decode(bytes))) else {
            return Ok(None);
        };
        match goal {
            Ok(goal) => Ok(Some((id, goal))),
            Err(e) => {
                self.raw.reject(id)?;
                Err(typed(&self.raw.name, e))
            }
        }
    }

    /// Accepts a goal: the server pursues it until it says how it ended.
    pub fn accept(&mut self, id: GoalId) -> Result<(), Error> {
        self.raw.accept(id)
    }

    /// Rejects a goal.
    pub fn reject(&mut self, id: GoalId) -> Result<(), Error> {
        self.raw.reject(id)
    }

    /// Where a goal is.
    pub fn status(&self, id: GoalId) -> GoalStatus {
        self.raw.status(id)
    }

    /// Whether a goal that is being pursued was asked to stop.
    pub fn cancel_requested(&mut self, id: GoalId) -> Result<bool, Error> {
        self.raw.cancel_requested(id)
    }

    /// The next goal that was asked to stop and that the component was not told about yet.
    pub fn take_cancel(&mut self) -> Result<Option<GoalId>, Error> {
        self.raw.take_cancel()
    }

    /// The goals being pursued right now.
    pub fn pursued(&self) -> impl Iterator<Item = GoalId> + '_ {
        self.raw.pursued()
    }

    fn encoded<M: Message>(&mut self, message: &M) -> Result<(), Error> {
        self.buffer.clear();
        message.encode(&mut self.buffer).map_err(|e| typed(self.raw.name(), e))
    }

    /// Says how a goal is going.
    pub fn feedback(&mut self, id: GoalId, feedback: &A::Feedback) -> Result<(), Error> {
        self.encoded(feedback)?;
        self.raw.feedback(id, &self.buffer)
    }

    /// The goal was reached.
    pub fn succeed(&mut self, id: GoalId, result: &A::Result) -> Result<(), Error> {
        self.encoded(result)?;
        self.raw.succeed(id, &self.buffer)
    }

    /// The server gives the goal up.
    pub fn abort(&mut self, id: GoalId, result: &A::Result) -> Result<(), Error> {
        self.encoded(result)?;
        self.raw.abort(id, &self.buffer)
    }

    /// The goal was given up because it was asked to stop.
    pub fn canceled(&mut self, id: GoalId, result: &A::Result) -> Result<(), Error> {
        self.encoded(result)?;
        self.raw.canceled(id, &self.buffer)
    }
}

/// What a server that pursues one goal at a time does with a goal that arrives while
/// it is busy with another.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum WhenBusy {
    /// Is told to stop what it is doing ([`ActionServer::stop_requested`]), and the new
    /// goal comes next: the latest goal is the one that counts.
    #[default]
    Replace,
    /// Lets it wait its turn.
    Queue,
    /// Says no.
    Reject,
}

type Accept<A> = Box<dyn FnMut(&<A as Action>::Goal) -> bool + Send>;

/// What code deciding on a goal said ([`BytesGoalServer::accept_with`]).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Verdict {
    /// Take it: it becomes the goal pursued.
    Take,
    /// Refuse it.
    Refuse,
    /// The code failed (it could not read the goal, or it threw): refused, and why.
    Failed(String),
}

/// What [`BytesGoalServer::accept_with`] did.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Accepted {
    /// A goal was taken.
    pub taken: bool,
    /// The first goal the code failed on, and why.
    pub failed: Option<String>,
}

/// The server of an action, one goal at a time, as encoded messages. What
/// [`ActionServer`] is made of, and what the bindings to other languages use.
#[derive(Debug)]
pub struct BytesGoalServer {
    raw: BytesActionServer,
    current: Option<(GoalId, Vec<u8>)>,
    // Taken from the ones asked for, and waiting to be decided on.
    offered: Option<(GoalId, Vec<u8>)>,
    started: bool,
    busy: WhenBusy,
    // A newer goal waits for this one to stop.
    replaced: bool,
}

impl BytesGoalServer {
    fn new(raw: BytesActionServer) -> Self {
        BytesGoalServer {
            raw,
            current: None,
            offered: None,
            started: false,
            busy: WhenBusy::default(),
            replaced: false,
        }
    }

    /// Fully qualified name of the action.
    pub fn name(&self) -> &str {
        self.raw.name()
    }

    /// What to do with a goal that arrives while another is pursued.
    pub fn when_busy(&mut self, busy: WhenBusy) {
        self.busy = busy;
    }

    /// Looks at what arrived: attends whoever asks for results or asks to stop, and
    /// deals with the goals that arrive while another is pursued. Once per step, before
    /// anything else.
    pub fn poll(&mut self) -> Result<(), Error> {
        self.started = false;
        if self.current.is_none() {
            return self.raw.poll();
        }
        match self.busy {
            WhenBusy::Reject => {
                while let Some((id, _)) = self.raw.take_goal()? {
                    self.raw.reject(id)?;
                }
            }
            WhenBusy::Queue => self.raw.poll()?,
            WhenBusy::Replace => {
                self.raw.poll()?;
                self.replaced |= self.raw.waiting() > 0;
            }
        }
        Ok(())
    }

    /// While no goal is pursued: the next goal that was asked for, to be taken or not
    /// with [`BytesGoalServer::decide`]. `None` when there is none, or the server is busy.
    pub fn offer(&mut self) -> Result<Option<&[u8]>, Error> {
        if self.current.is_some() {
            return Ok(None);
        }
        if self.offered.is_none() {
            self.offered = self.raw.take_goal()?.map(|(id, goal)| (id, goal.to_vec()));
        }
        Ok(self.offered.as_ref().map(|(_, goal)| goal.as_slice()))
    }

    /// Takes the goal [`BytesGoalServer::offer`] gave, which becomes the one being
    /// pursued, or tells whoever asked that this server does not take it.
    pub fn decide(&mut self, accept: bool) -> Result<(), Error> {
        let (id, goal) =
            self.offered.take().ok_or_else(|| message_error(&self.raw.name, "no goal waits to be decided on"))?;
        if accept {
            self.raw.accept(id)?;
            self.current = Some((id, goal));
            self.started = true;
            self.replaced = false;
            Ok(())
        } else {
            self.raw.reject(id)
        }
    }

    /// While no goal is pursued: decides on the goals asked for, oldest first, with
    /// `decide`, until one is taken (D-163, for the bindings). A goal `decide` refuses, or on
    /// which it failed, is refused, and the next one is offered; the first failure is given
    /// back with whether a goal was taken. An error of the library ends it at once.
    pub fn accept_with(&mut self, mut decide: impl FnMut(&[u8]) -> Verdict) -> Result<Accepted, Error> {
        let mut accepted = Accepted::default();
        while let Some(goal) = self.offer()? {
            match decide(goal) {
                Verdict::Take => {
                    self.decide(true)?;
                    accepted.taken = true;
                    break;
                }
                Verdict::Refuse => self.decide(false)?,
                Verdict::Failed(why) => {
                    self.decide(false)?;
                    accepted.failed.get_or_insert(why);
                }
            }
        }
        Ok(accepted)
    }

    /// The goal being pursued, as a message.
    pub fn goal(&self) -> Option<&[u8]> {
        self.current.as_ref().map(|(_, goal)| goal.as_slice())
    }

    /// Whether the goal being pursued was taken in this step: the moment to start from scratch.
    pub fn started(&self) -> bool {
        self.started
    }

    /// Whether the goal being pursued was asked to stop: by whoever asked for it, or by
    /// a newer goal.
    pub fn stop_requested(&mut self) -> Result<bool, Error> {
        match &self.current {
            Some((id, _)) => Ok(self.replaced || self.raw.cancel_requested(*id)?),
            None => Ok(false),
        }
    }

    fn pursued(&self) -> Result<GoalId, Error> {
        self.current
            .as_ref()
            .map(|(id, _)| *id)
            .ok_or_else(|| message_error(&self.raw.name, "no goal is being pursued"))
    }

    /// Says how the goal is going: a message of the feedback type of the action.
    pub fn feedback(&mut self, feedback: &[u8]) -> Result<(), Error> {
        let id = self.pursued()?;
        self.raw.feedback(id, feedback)
    }

    /// Says how the goal ended ([`GoalStatus::Succeeded`], `Canceled` or `Aborted`), with
    /// a message of the result type of the action. The server is free for the next goal.
    pub fn finish(&mut self, status: GoalStatus, result: &[u8]) -> Result<(), Error> {
        let id = self.pursued()?;
        match status {
            GoalStatus::Succeeded => self.raw.succeed(id, result)?,
            // Stopped for a newer goal is not what whoever asked for it asked: given up.
            GoalStatus::Canceled if self.raw.status(id) == GoalStatus::Canceling => self.raw.canceled(id, result)?,
            GoalStatus::Canceled | GoalStatus::Aborted => self.raw.abort(id, result)?,
            _ => return Err(message_error(&self.raw.name, "a goal ends as succeeded, canceled or aborted")),
        }
        self.current = None;
        self.replaced = false;
        Ok(())
    }
}

/// The server of an action, one goal at a time.
///
/// There is nothing to keep track of: the step asks for the goal, works on it, and says
/// how it is going or how it ended.
///
/// ```ignore
/// let mut fibonacci = component.serve_action::<Fibonacci>("/fibonacci")?;
/// // In the step of the component:
/// if let Some(goal) = fibonacci.goal()? {
///     let order = goal.order;
///     if fibonacci.started() { /* a new goal: start from scratch */ }
///     if fibonacci.stop_requested()? {
///         fibonacci.canceled(&so_far)?;
///     } else if done {
///         fibonacci.succeed(&result)?;
///     } else {
///         fibonacci.feedback(&news)?;
///     }
/// }
/// ```
pub struct ActionServer<A: Action> {
    raw: BytesGoalServer,
    buffer: Vec<u8>,
    goal: Option<A::Goal>,
    accept: Option<Accept<A>>,
}

impl<A: Action> std::fmt::Debug for ActionServer<A> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ActionServer").field("name", &self.raw.name()).finish()
    }
}

impl<A: Action> ActionServer<A> {
    /// Fully qualified name of the action.
    pub fn name(&self) -> &str {
        self.raw.name()
    }

    /// Which goals this server takes: the others are rejected, and never reach the
    /// step. Without it, every goal is taken.
    pub fn accept_if(&mut self, accept: impl FnMut(&A::Goal) -> bool + Send + 'static) {
        self.accept = Some(Box::new(accept));
    }

    /// What to do with a goal that arrives while another is pursued. By default the
    /// newer one wins: the server is told to stop the one it has ([`WhenBusy::Replace`]).
    pub fn when_busy(&mut self, busy: WhenBusy) {
        self.raw.when_busy(busy);
    }

    /// The goal to work on, if there is one: the one being pursued, or the next one
    /// that was asked for, which is taken here. Call it in every step: it is also what
    /// attends whoever asks for results or asks to stop.
    pub fn goal(&mut self) -> Result<Option<&A::Goal>, Error> {
        self.raw.poll()?;
        // The next goal this server takes; the ones it does not take are told so.
        while let Some(bytes) = self.raw.offer()? {
            let goal = A::Goal::decode(bytes).ok().filter(|goal| self.accept.as_mut().map_or(true, |f| f(goal)));
            self.raw.decide(goal.is_some())?;
            if goal.is_some() {
                self.goal = goal;
                break;
            }
        }
        if self.raw.goal().is_none() {
            self.goal = None;
        }
        Ok(self.goal.as_ref())
    }

    /// Whether the goal [`ActionServer::goal`] just gave is a new one: the moment to
    /// start from scratch.
    pub fn started(&self) -> bool {
        self.raw.started()
    }

    /// Whether the goal being pursued was asked to stop: by whoever asked for it, or by
    /// a newer goal ([`WhenBusy::Replace`]).
    pub fn stop_requested(&mut self) -> Result<bool, Error> {
        self.raw.stop_requested()
    }

    fn encoded<M: Message>(&mut self, message: &M) -> Result<(), Error> {
        self.buffer.clear();
        message.encode(&mut self.buffer).map_err(|e| typed(self.raw.name(), e))
    }

    /// Says how the goal is going.
    pub fn feedback(&mut self, feedback: &A::Feedback) -> Result<(), Error> {
        self.encoded(feedback)?;
        self.raw.feedback(&self.buffer)
    }

    fn end(&mut self, status: GoalStatus, result: &A::Result) -> Result<(), Error> {
        self.encoded(result)?;
        self.raw.finish(status, &self.buffer)?;
        self.goal = None;
        Ok(())
    }

    /// The goal was reached: the server is free for the next one.
    pub fn succeed(&mut self, result: &A::Result) -> Result<(), Error> {
        self.end(GoalStatus::Succeeded, result)
    }

    /// The server gives the goal up.
    pub fn abort(&mut self, result: &A::Result) -> Result<(), Error> {
        self.end(GoalStatus::Aborted, result)
    }

    /// The goal was given up because it was asked to stop.
    pub fn canceled(&mut self, result: &A::Result) -> Result<(), Error> {
        self.end(GoalStatus::Canceled, result)
    }
}

/// How a goal ended, and what it left.
#[derive(Debug, Clone, PartialEq)]
pub struct Outcome<A: Action> {
    /// Reached, stopped or given up.
    pub status: GoalStatus,
    /// The result.
    pub result: A::Result,
}

/// What happened to a goal a client sent.
#[derive(Debug, Clone, PartialEq)]
pub enum ActionEvent<A: Action> {
    /// The server pursues it.
    Accepted(GoalId),
    /// The server will not pursue it.
    Rejected(GoalId),
    /// How it is going.
    Feedback(GoalId, A::Feedback),
    /// How it ended, and its result.
    Finished(GoalId, GoalStatus, A::Result),
    /// The client was pointed elsewhere (`crom remap`) before it ended: nothing more of
    /// it will come.
    Lost(GoalId),
}

/// A client of an action.
///
/// ```ignore
/// let mut fibonacci = component.action_client::<Fibonacci>("/fibonacci")?;
/// let id = fibonacci.send_goal(&FibonacciGoal { order: 10 })?;
/// // Later, in a step:
/// while let Some(event) = fibonacci.take()? {
///     match event {
///         ActionEvent::Feedback(_, news) => { /* ... */ }
///         ActionEvent::Finished(_, status, result) => { /* ... */ }
///         _ => {}
///     }
/// }
/// ```
pub struct ActionClient<A: Action> {
    raw: BytesActionClient,
    buffer: Vec<u8>,
    // The simple way: the one goal this client follows, its latest news and how it ended
    // (`Err` for a goal the server did not take).
    current: Option<GoalId>,
    news: VecDeque<A::Feedback>,
    outcome: Option<Result<Outcome<A>, String>>,
    _action: PhantomData<A>,
}

impl<A: Action> std::fmt::Debug for ActionClient<A> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ActionClient").field("name", &self.raw.name).field("goal", &self.current).finish()
    }
}

impl<A: Action> ActionClient<A> {
    /// Fully qualified name of the action.
    pub fn name(&self) -> &str {
        self.raw.name()
    }

    /// Whether a server of the action is there.
    pub fn server_ready(&mut self) -> bool {
        self.raw.server_ready()
    }

    /// Sends a goal and returns the name it was given. It does not wait.
    pub fn send_goal(&mut self, goal: &A::Goal) -> Result<GoalId, Error> {
        self.buffer.clear();
        goal.encode(&mut self.buffer).map_err(|e| typed(self.raw.name(), e))?;
        self.raw.send_goal(&self.buffer)
    }

    /// Asks the server to stop pursuing a goal.
    pub fn cancel(&mut self, id: GoalId) -> Result<(), Error> {
        self.raw.cancel(id)
    }

    /// The next thing that happened to the goals of this client.
    pub fn take(&mut self) -> Result<Option<ActionEvent<A>>, Error> {
        let event = self.raw.take()?;
        let name = &self.raw.name;
        Ok(match event {
            None => None,
            Some(BytesActionEvent::Accepted(id)) => Some(ActionEvent::Accepted(id)),
            Some(BytesActionEvent::Rejected(id)) => Some(ActionEvent::Rejected(id)),
            Some(BytesActionEvent::Lost(id)) => Some(ActionEvent::Lost(id)),
            Some(BytesActionEvent::Feedback(id, bytes)) => {
                Some(ActionEvent::Feedback(id, A::Feedback::decode(&bytes).map_err(|e| typed(name, e))?))
            }
            Some(BytesActionEvent::Finished(id, status, bytes)) => {
                Some(ActionEvent::Finished(id, status, A::Result::decode(&bytes).map_err(|e| typed(name, e))?))
            }
        })
    }

    /// Blocks until something may have happened, for at most `timeout`. Not for a step
    /// that must not block.
    pub fn wait(&mut self, timeout: Duration) -> Result<bool, Error> {
        self.raw.wait(timeout)
    }

    fn unanswered(&self, reason: String) -> Error {
        Error::Unanswered { name: self.raw.name.clone(), reason }
    }

    /// Asks for a goal and waits until it ends, all in one: waits for a server if there
    /// is none yet, sends the goal, calls `news` with each piece of news, and returns
    /// how it ended. Within `timeout` in all; past it the server is asked to stop, and
    /// it is an [`Error::Unanswered`], as it is if nobody serves or the goal is rejected.
    ///
    /// ```ignore
    /// let outcome = fibonacci.ask(&Fibonacci_Goal { order: 10 }, |news| println!("so far: {news:?}"))?;
    /// ```
    ///
    /// Within [`ACTION_TIMEOUT`] (60 s), the same in every language; [`ActionClient::ask_within`]
    /// for another. Not for a step that must not block: there, [`ActionClient::send`] and
    /// [`ActionClient::result`].
    pub fn ask(&mut self, goal: &A::Goal, news: impl FnMut(&A::Feedback)) -> Result<Outcome<A>, Error> {
        self.ask_within(goal, ACTION_TIMEOUT, news)
    }

    /// [`ActionClient::ask`], within `timeout` instead of [`ACTION_TIMEOUT`].
    pub fn ask_within(
        &mut self,
        goal: &A::Goal,
        timeout: Duration,
        mut news: impl FnMut(&A::Feedback),
    ) -> Result<Outcome<A>, Error> {
        // The core's ask, of the encoded messages: one implementation for every language.
        self.buffer.clear();
        goal.encode(&mut self.buffer).map_err(|e| typed(self.raw.name(), e))?;
        let name = self.raw.name().to_string();
        let mut wrong = None;
        let (status, result) =
            self.raw.ask_within(&self.buffer, timeout, |bytes| match A::Feedback::decode(bytes) {
                Ok(feedback) => news(&feedback),
                Err(e) => {
                    wrong.get_or_insert(e);
                }
            })?;
        let result = A::Result::decode(result).map_err(|e| typed(&name, e))?;
        // The goal it asked for is over: this client follows none.
        (self.current, self.outcome) = (None, None);
        self.news.clear();
        match wrong {
            Some(e) => Err(typed(&name, e)),
            None => Ok(Outcome { status, result }),
        }
    }

    /// Sends a goal, which becomes the one this client follows: [`ActionClient::feedback`]
    /// and [`ActionClient::result`] speak of it. It does not wait.
    pub fn send(&mut self, goal: &A::Goal) -> Result<(), Error> {
        let id = self.send_goal(goal)?;
        self.news.clear();
        (self.current, self.outcome) = (Some(id), None);
        Ok(())
    }

    // Looks at what happened and keeps what is about the goal this client follows.
    fn follow(&mut self) -> Result<(), Error> {
        while let Some(event) = self.take()? {
            match event {
                ActionEvent::Feedback(id, news) if Some(id) == self.current => self.news.push_back(news),
                ActionEvent::Rejected(id) if Some(id) == self.current => {
                    self.outcome = Some(Err(REJECTED.to_string()));
                }
                ActionEvent::Lost(id) if Some(id) == self.current => self.outcome = Some(Err(LOST.to_string())),
                ActionEvent::Finished(id, status, result) if Some(id) == self.current => {
                    self.outcome = Some(Ok(Outcome { status, result }));
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// The latest news of the goal this client follows, once: `None` when there is
    /// nothing newer than what was already given.
    pub fn feedback(&mut self) -> Result<Option<A::Feedback>, Error> {
        self.follow()?;
        let latest = self.news.pop_back();
        self.news.clear();
        Ok(latest)
    }

    /// How the goal this client follows ended, once, when it has: `None` until then,
    /// and afterwards. A goal the server did not take is an [`Error::Unanswered`].
    pub fn result(&mut self) -> Result<Option<Outcome<A>>, Error> {
        self.follow()?;
        match self.outcome.take() {
            None => Ok(None),
            Some(ended) => {
                self.current = None;
                ended.map(Some).map_err(|reason| self.unanswered(reason))
            }
        }
    }

    /// Whether this client follows a goal that has not ended yet.
    pub fn busy(&self) -> bool {
        self.current.is_some()
    }

    /// Asks the server to stop pursuing the goal this client follows. The goal still
    /// ends, and [`ActionClient::result`] tells how.
    pub fn stop(&mut self) -> Result<(), Error> {
        match self.current {
            Some(id) => self.cancel(id),
            None => Ok(()),
        }
    }
}

macro_rules! action_port {
    ($type:ty) => {
        // Servers and clients take part in a cycle so that they can be handed to it; what
        // is asked from outside is done when it begins, and not again until it ends.
        impl Port for $type {
            fn begin_cycle(&mut self, _now: crate::Time) -> Result<PortState, Error> {
                self.movable.begin_cycle();
                self.outside();
                self.movable.cycle_begun();
                Ok(PortState::Ready)
            }

            fn end_cycle(&mut self) {
                self.movable.end_cycle();
            }

            fn port_topic(&self) -> &str {
                self.name()
            }

            fn request_topics(&self, topics: &mut Vec<String>) {
                self.asked_on(topics);
            }

            // Every part it writes with belongs to the activity that owns it.
            fn adopt(&mut self, owner: &Arc<crate::Owner>) -> Result<(), Error> {
                let mut first = None;
                self.each_part(&mut |port| {
                    if let Err(e) = port.adopt(owner) {
                        first.get_or_insert(e);
                    }
                });
                first.map_or(Ok(()), Err)
            }

            fn between_cycles(&mut self) {
                self.each_part(&mut |port| port.between_cycles());
                // What is asked from outside is done between cycles too (D-161).
                self.outside();
            }

            fn prepare_realtime(&mut self) -> Result<(), Error> {
                let mut first = None;
                self.each_part(&mut |port| {
                    if let Err(e) = port.prepare_realtime() {
                        first.get_or_insert(e);
                    }
                });
                first.map_or(Ok(()), Err)
            }
        }
    };
}

macro_rules! wrapped_action_port {
    ($type:ty, $($generics:tt)*) => {
        impl<$($generics)*> Port for $type {
            fn begin_cycle(&mut self, now: crate::Time) -> Result<PortState, Error> {
                self.raw.begin_cycle(now)
            }

            fn end_cycle(&mut self) {
                self.raw.end_cycle();
            }

            fn port_topic(&self) -> &str {
                self.name()
            }

            fn request_topics(&self, topics: &mut Vec<String>) {
                self.raw.request_topics(topics);
            }

            fn adopt(&mut self, owner: &Arc<crate::Owner>) -> Result<(), Error> {
                self.raw.adopt(owner)
            }

            fn between_cycles(&mut self) {
                self.raw.between_cycles();
            }

            fn prepare_realtime(&mut self) -> Result<(), Error> {
                self.raw.prepare_realtime()
            }
        }
    };
}

impl BytesActionServer {
    // Where it is asked: its goals, its cancels and the requests of a result (D-161).
    fn asked_on(&self, topics: &mut Vec<String>) {
        self.send_goal.request_topics(topics);
        self.cancel_goal.request_topics(topics);
        self.get_result.request_topics(topics);
    }

    // The services and topics it is made of.
    fn each_part(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        f(&mut self.send_goal);
        f(&mut self.cancel_goal);
        f(&mut self.get_result);
        f(&mut self.feedback);
        f(&mut self.status);
    }
}

impl BytesActionClient {
    // A client is asked nothing: it asks.
    fn asked_on(&self, _topics: &mut Vec<String>) {}

    // The services and topics it is made of.
    fn each_part(&mut self, f: &mut dyn FnMut(&mut dyn Port)) {
        f(&mut self.send_goal);
        f(&mut self.cancel_goal);
        f(&mut self.get_result);
        f(&mut self.feedback);
        f(&mut self._status);
    }
}

action_port!(BytesActionServer);
action_port!(BytesActionClient);
wrapped_action_port!(BytesGoalServer,);
wrapped_action_port!(ActionServer<A>, A: Action);
wrapped_action_port!(GoalsServer<A>, A: Action);
wrapped_action_port!(ActionClient<A>, A: Action);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn goal_names_are_unique_and_print_as_hex() {
        let ids: Vec<GoalId> = (0..64).map(|_| GoalId::new()).collect();
        for (i, id) in ids.iter().enumerate() {
            assert!(ids[i + 1..].iter().all(|other| other != id));
            assert_ne!(id.0, [0; 16]);
        }
        let id = GoalId([0xab, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 0xff]);
        assert_eq!(id.to_string(), "ab0102030405060708090a0b0c0d0eff");
    }

    #[test]
    fn statuses_have_the_numbers_of_ros_2() {
        for code in 0..=6i8 {
            assert_eq!(GoalStatus::from_code(code) as i8, code);
        }
        assert_eq!(GoalStatus::from_code(7), GoalStatus::Unknown);
        assert_eq!(GoalStatus::from_code(-1), GoalStatus::Unknown);
        let ended: Vec<bool> = (0..=6).map(|c| GoalStatus::from_code(c).ended()).collect();
        assert_eq!(ended, [false, false, false, false, true, true, true]);
    }

    #[test]
    fn the_small_pieces_of_the_messages() {
        let id = GoalId([7; 16]);
        assert_eq!(read_uuid(uuid(id)), Some(id));
        assert_eq!(read_uuid(Value::Struct(vec![Value::Bytes(vec![1, 2, 3])])), None);
        assert_eq!(read_uuid(Value::Struct(vec![])), None);
        assert_eq!(read_uuid(Value::I8(1)), None);
        for ns in [0, 1, 999_999_999, 1_000_000_000, 1_765_112_345_123_456_789] {
            assert_eq!(read_time(time(ns)), Some(ns));
        }
        assert_eq!(read_time(Value::Struct(vec![Value::I32(1)])), None);
        assert!(check_action_type("/a", "pkg/action/Name").is_ok());
        for bad in ["pkg/srv/Name", "pkg/action/Name_Goal", "Name", "pkg/action/Name/x", ""] {
            assert!(check_action_type("/a", bad).is_err(), "{bad}");
        }
        let parts = Parts::new("/fib", "pkg/action/Fib");
        assert_eq!(parts.send_goal, ("/fib/_action/send_goal".to_string(), "pkg/action/Fib_SendGoal".to_string()));
        assert_eq!(parts.status.1, "action_msgs/msg/GoalStatusArray");
    }
}

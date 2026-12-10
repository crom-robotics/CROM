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

//! The life cycle of a component as ROS 2 asks about it: the services and the topic of
//! a managed node (`lifecycle_msgs`), served by the cycles of the component.
//!
//! `ros2 lifecycle nodes|get|list|set` work on a component through them, and so does any
//! lifecycle manager written for ROS 2. They are answered between cycles, never inside a
//! step, by the thread that runs the cycles.

use crate::component::{Component, Options};
use crate::io::BytesOut;
use crate::msg::cdr::{Reader, Writer};
use crate::run::{State, Transition};
use crate::service::{BytesServer, Ticket};
use crom_idl::Source;
use std::time::{Duration, Instant};

/// How often the services are looked at while cycles run: a fast cycle does not pay for
/// them every time.
const POLL: Duration = Duration::from_millis(10);
/// Largest request and answer of these services, and how many answers are kept.
const CAPACITY: usize = 2048;
/// Transitions kept on `transition_event` for whoever looks later.
const EVENTS: u32 = 16;

// The states a managed node of ROS 2 is in while a transition runs.
const CONFIGURING: u8 = 10;
const CLEANING_UP: u8 = 11;
const SHUTTING_DOWN: u8 = 12;
const ACTIVATING: u8 = 13;
const DEACTIVATING: u8 = 14;

// The transitions as `lifecycle_msgs/msg/Transition` numbers them: shutting down has a
// number for each state it starts from.
const TRANSITIONS: [(u8, Transition, State, u8); 7] = [
    (1, Transition::Configure, State::Unconfigured, CONFIGURING),
    (2, Transition::Cleanup, State::Inactive, CLEANING_UP),
    (3, Transition::Activate, State::Inactive, ACTIVATING),
    (4, Transition::Deactivate, State::Active, DEACTIVATING),
    (5, Transition::Shutdown, State::Unconfigured, SHUTTING_DOWN),
    (6, Transition::Shutdown, State::Inactive, SHUTTING_DOWN),
    (7, Transition::Shutdown, State::Active, SHUTTING_DOWN),
];

fn state_label(id: u8) -> &'static str {
    match id {
        1 => "unconfigured",
        2 => "inactive",
        3 => "active",
        4 => "finalized",
        CONFIGURING => "configuring",
        CLEANING_UP => "cleaningup",
        SHUTTING_DOWN => "shuttingdown",
        ACTIVATING => "activating",
        DEACTIVATING => "deactivating",
        _ => "unknown",
    }
}

// `lifecycle_msgs/Transition`: the error processing, recovered or not.
const ERROR_SUCCESS: u8 = 60;
const ERROR_FAILURE: u8 = 61;

// The number ROS 2 gives a transition that starts in `from`.
fn transition_id(transition: Transition, from: State) -> u8 {
    TRANSITIONS.iter().find(|(_, t, s, _)| *t == transition && *s == from).map_or(transition as u8, |t| t.0)
}

// The number of a transition made, in its event: the error processing is numbered by
// how it ended.
fn event_id(transition: Transition, from: State, to: State) -> u8 {
    match (transition, to) {
        (Transition::Error, State::Finalized) => ERROR_FAILURE,
        (Transition::Error, _) => ERROR_SUCCESS,
        _ => transition_id(transition, from),
    }
}

// The transition a request stands for: by its number, or by its name if the number is
// not one (`ros2 lifecycle set` gives both).
fn asked(id: u8, label: &str) -> Option<Transition> {
    TRANSITIONS.iter().find(|t| t.0 == id).map(|t| t.1).or_else(|| Transition::from_name(label))
}

fn put_state(w: &mut Writer<'_, Vec<u8>>, id: u8) {
    w.u8(id);
    // A label of ours: it always fits.
    let _ = w.string(state_label(id));
}

fn put_transition(w: &mut Writer<'_, Vec<u8>>, id: u8, transition: Transition) {
    w.u8(id);
    let _ = w.string(transition.name());
}

fn put_description(w: &mut Writer<'_, Vec<u8>>, entry: &(u8, Transition, State, u8)) {
    put_transition(w, entry.0, entry.1);
    put_state(w, entry.2 as u8);
    put_state(w, entry.3);
}

fn put_descriptions(out: &mut Vec<u8>, only_from: Option<State>) {
    let listed = || TRANSITIONS.iter().filter(|t| only_from.map_or(true, |from| t.2 == from));
    let mut w = Writer::new(out);
    w.u32(listed().count() as u32);
    for entry in listed() {
        put_description(&mut w, entry);
    }
}

/// The services of the life cycle of one component.
#[derive(Debug)]
pub(crate) struct LifecycleServices {
    change_state: BytesServer,
    get_state: BytesServer,
    available_states: BytesServer,
    available_transitions: BytesServer,
    transition_graph: BytesServer,
    events: BytesOut,
    buffer: Vec<u8>,
    polled: Option<Instant>,
}

impl LifecycleServices {
    /// The services of `component`, or `None` where they cannot be offered: the
    /// interfaces of `lifecycle_msgs` are not installed. A component works without them,
    /// and its life cycle is still driven with `crom lifecycle`.
    pub(crate) fn create<S: Source>(component: &Component<S>) -> Option<Self> {
        let node = crom_core::names::node_fqn(component.namespace(), component.name()).ok()?;
        // Room for the clients of the tools and the lifecycle managers of ROS 2 at once.
        let options = Options { capacity: CAPACITY, max_readers: 32, history: 8, ..Options::default() };
        let serve = |name: &str, service: &str| {
            let service = format!("lifecycle_msgs/srv/{service}");
            component.serve_bytes_shared(&format!("{node}/{name}"), &service, options).ok()
        };
        let change_state = serve("change_state", "ChangeState")?;
        let get_state = serve("get_state", "GetState")?;
        let available_states = serve("get_available_states", "GetAvailableStates")?;
        let available_transitions = serve("get_available_transitions", "GetAvailableTransitions")?;
        let transition_graph = serve("get_transition_graph", "GetAvailableTransitions")?;
        let events = component
            .connect_out_bytes_shared(
                &format!("{node}/transition_event"),
                "lifecycle_msgs/msg/TransitionEvent",
                Options { history: EVENTS, ..options },
            )
            .ok()?;
        Some(LifecycleServices {
            change_state,
            get_state,
            available_states,
            available_transitions,
            transition_graph,
            events,
            buffer: Vec::with_capacity(512),
            polled: None,
        })
    }

    /// Answers what was asked about the life cycle of a component in `state`, and returns
    /// the change of state that was asked for, if any: its ticket, to answer it once the
    /// transition is done ([`LifecycleServices::changed`]), and the transition, or `None`
    /// for a request that names none. With `often` false it only looks every [`POLL`].
    pub(crate) fn poll(&mut self, state: State, often: bool) -> Option<(Ticket, Option<Transition>)> {
        let now = Instant::now();
        if !often && self.polled.is_some_and(|last| now.duration_since(last) < POLL) {
            return None;
        }
        self.polled = Some(now);
        let buffer = &mut self.buffer;
        // A request that cannot be read, or an answer that cannot be sent, is the
        // business of whoever asked: the cycles go on.
        answer_all(&mut self.get_state, buffer, |out| put_state(&mut Writer::new(out), state as u8));
        answer_all(&mut self.available_states, buffer, |out| {
            let mut w = Writer::new(out);
            w.u32(4);
            for id in 1..=4 {
                put_state(&mut w, id);
            }
        });
        answer_all(&mut self.available_transitions, buffer, |out| put_descriptions(out, Some(state)));
        answer_all(&mut self.transition_graph, buffer, |out| put_descriptions(out, None));
        let (request, ticket) = self.change_state.take().ok()??;
        let transition = Reader::new(request).ok().and_then(|mut r| {
            let id = r.u8().ok()?;
            asked(id, r.str().unwrap_or(""))
        });
        Some((ticket, transition))
    }

    /// Answers the change of state `ticket` asked for: whether it was made.
    pub(crate) fn changed(&mut self, ticket: Ticket, success: bool) {
        self.buffer.clear();
        Writer::new(&mut self.buffer).bool(success);
        let _ = self.change_state.reply(ticket, &self.buffer);
    }

    /// Tells that the component went from `from` to `to` with `transition`.
    pub(crate) fn event(&mut self, transition: Transition, from: State, to: State, stamp_ns: i64) {
        self.buffer.clear();
        let mut w = Writer::new(&mut self.buffer);
        // Microseconds since the epoch, as a managed node of ROS 2 gives it.
        w.u64(u64::try_from(stamp_ns / 1000).unwrap_or(0));
        put_transition(&mut w, event_id(transition, from, to), transition);
        put_state(&mut w, from as u8);
        put_state(&mut w, to as u8);
        let _ = self.events.set(&self.buffer);
    }
}

// Answers every request of `server` with what `fill` writes.
fn answer_all(server: &mut BytesServer, buffer: &mut Vec<u8>, fill: impl Fn(&mut Vec<u8>)) {
    while let Ok(Some((_, ticket))) = server.take() {
        buffer.clear();
        fill(buffer);
        let _ = server.reply(ticket, buffer);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transitions_have_the_numbers_of_ros_2() {
        assert_eq!(transition_id(Transition::Configure, State::Unconfigured), 1);
        assert_eq!(transition_id(Transition::Cleanup, State::Inactive), 2);
        assert_eq!(transition_id(Transition::Activate, State::Inactive), 3);
        assert_eq!(transition_id(Transition::Deactivate, State::Active), 4);
        assert_eq!(transition_id(Transition::Shutdown, State::Unconfigured), 5);
        assert_eq!(transition_id(Transition::Shutdown, State::Inactive), 6);
        assert_eq!(transition_id(Transition::Shutdown, State::Active), 7);
        // One that does not start there keeps its own number.
        assert_eq!(transition_id(Transition::Activate, State::Active), 3);
        for (id, transition, _, _) in TRANSITIONS {
            assert_eq!(asked(id, ""), Some(transition));
            assert_eq!(asked(id, "something else"), Some(transition), "the number wins");
        }
        assert_eq!(asked(0, "shutdown"), Some(Transition::Shutdown));
        assert_eq!(asked(99, "activate"), Some(Transition::Activate));
        assert_eq!(asked(99, "fly"), None);
        assert_eq!(asked(0, ""), None);
        // The error processing is not asked for from outside: it comes from the cycles.
        assert_eq!(asked(60, ""), None);
        assert_eq!(asked(61, "error"), None);
        assert_eq!(event_id(Transition::Error, State::Active, State::Unconfigured), 60);
        assert_eq!(event_id(Transition::Error, State::Inactive, State::Finalized), 61);
        assert_eq!(event_id(Transition::Shutdown, State::Active, State::Finalized), 7);
    }

    #[test]
    fn answers_are_what_lifecycle_msgs_describes() {
        // GetState_Response: a State (uint8 id, string label).
        let mut out = Vec::new();
        put_state(&mut Writer::new(&mut out), State::Active as u8);
        let mut r = Reader::new(&out).unwrap();
        assert_eq!((r.u8().unwrap(), r.str().unwrap()), (3, "active"));
        assert_eq!(r.remaining(), 0);

        // GetAvailableTransitions_Response from inactive: cleanup, activate, shutdown.
        let mut out = Vec::new();
        put_descriptions(&mut out, Some(State::Inactive));
        let mut r = Reader::new(&out).unwrap();
        assert_eq!(r.u32().unwrap(), 3);
        let mut seen = Vec::new();
        for _ in 0..3 {
            let transition = (r.u8().unwrap(), r.string().unwrap());
            let start = (r.u8().unwrap(), r.string().unwrap());
            let goal = (r.u8().unwrap(), r.string().unwrap());
            assert_eq!(start, (2, "inactive".to_string()));
            seen.push((transition.0, transition.1, goal.0, goal.1));
        }
        assert_eq!(r.remaining(), 0);
        assert_eq!(
            seen,
            [
                (2, "cleanup".to_string(), 11, "cleaningup".to_string()),
                (3, "activate".to_string(), 13, "activating".to_string()),
                (6, "shutdown".to_string(), 12, "shuttingdown".to_string()),
            ]
        );
        // The whole graph has the seven of them; a finalized component can do nothing.
        let mut out = Vec::new();
        put_descriptions(&mut out, None);
        assert_eq!(Reader::new(&out).unwrap().u32().unwrap(), 7);
        let mut out = Vec::new();
        put_descriptions(&mut out, Some(State::Finalized));
        assert_eq!(Reader::new(&out).unwrap().u32().unwrap(), 0);
        for id in [0u8, 5, 9, 15, 200] {
            assert_eq!(state_label(id), "unknown");
        }
    }
}

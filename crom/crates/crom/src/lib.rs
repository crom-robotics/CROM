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

//! CROM user API for Rust.
//!
//! A component connects to topics by their ROS names and reads or writes them
//! through shared memory. There are no subscriptions and no callbacks: reading
//! is `get()`, writing is `set()`.
//!
//! ```no_run
//! use crom::{Component, Message, MessageError};
//!
//! struct Text(String);
//! impl Message for Text {
//!     const TYPE: &'static str = "std_msgs/msg/String";
//!     fn encode(&self, out: &mut Vec<u8>) -> Result<(), MessageError> {
//!         out.extend_from_slice(&crom::cdr::HEADER_LE);
//!         out.extend_from_slice(&(self.0.len() as u32 + 1).to_le_bytes());
//!         out.extend_from_slice(self.0.as_bytes());
//!         out.push(0);
//!         Ok(())
//!     }
//!     fn decode(bytes: &[u8]) -> Result<Self, MessageError> {
//!         let text = bytes.get(8..bytes.len().saturating_sub(1)).ok_or(MessageError("short".into()))?;
//!         Ok(Text(String::from_utf8_lossy(text).into_owned()))
//!     }
//! }
//!
//! let mut c = Component::new("example")?;
//! let mut out = c.connect_out::<Text>("/chatter")?;
//! let mut input = c.connect_in::<Text>("/chatter")?;
//! out.set(&Text("hello".into()))?;
//! if let Some(msg) = input.get()? {
//!     println!("{}", msg.0);
//! }
//! # Ok::<(), crom::Error>(())
//! ```
//!
//! In this first version messages travel as CDR bytes, encoded by the type's
//! [`Message`] implementation (hand-written for now; generated code will
//! replace it) or by the dynamic [`DynIn`] / [`DynOut`] pair.

// No panic outside tests (Aud-13): what would be an invariant is written so that it cannot
// fail, or is an error; the few allowed say why (docs/api-rust.md, Panics).
#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::unreachable,
        clippy::todo,
        clippy::unimplemented
    )
)]
#![forbid(unsafe_code)]

mod action;
mod activity;
pub mod bridge;
pub mod clock;
mod component;
pub mod console;
pub mod contract;
mod control;
mod directory;
mod error;
mod event_loop;
mod group;
mod guarded;
mod io;
mod lifecycle;
mod lifetime;
mod log;
mod mailbox;
pub mod msg;
pub mod notify;
mod outside;
pub mod param;
pub mod turns;
pub mod waits;
// The YAML of parameter files and systems lives with the other formats (crom-core).
use crom_core::yaml as param_file;
pub mod process;
// A kit for tests: its helpers fail as assertions do.
#[allow(clippy::expect_used, clippy::panic)]
pub mod testing;
#[doc(hidden)]
pub use lifetime::clear as clear_shutdown;
/// The part of YAML that parameter files and system descriptions are written in.
pub mod yaml {
    pub use crate::param_file::{parse, quoted, unquoted, Node as Yaml};
}
pub mod audit;
pub mod blackbox;
mod data_watch;
pub mod faults;
pub mod formats;
pub mod integrity;
pub mod manage;
pub mod modes;
pub mod observe;
mod rate;
mod record;
mod remap;
pub mod report;
mod run;
pub mod schedule;
mod service;
pub mod shape;
mod shared;
pub mod supervise;
pub mod sweep;
pub mod tf;
mod throttle;
mod time;
mod trigger;
pub mod users;
pub mod validity;
mod watch;
mod words;

pub mod daemon;
pub mod daemon_state;
pub mod describe;
pub mod inspect;
pub mod picture;
pub mod release;
pub mod remote;
pub mod sealed;
pub mod system;
pub mod traces;
pub mod types;

pub use action::{
    Accepted, Action, ActionClient, ActionEvent, ActionServer, BytesActionClient, BytesActionEvent, BytesActionServer,
    BytesGoalServer, GoalId, GoalStatus, GoalsServer, Outcome, Verdict, WhenBusy, ACTION_TIMEOUT,
};
/// A schedule of `hz` cycles per second (D-161): [`Schedule::hz`], said shortly.
pub fn hz(hz: f64) -> Schedule {
    Schedule::hz(hz)
}

/// A schedule of one cycle every `period` (D-161): [`Schedule::every`], said shortly.
pub fn every(period: std::time::Duration) -> Schedule {
    Schedule::every(period)
}

pub use activity::{drive, driver, plan_run, run, Activity, Chain, Owner, Planned, Reports};
pub use clock::{Clock, ClockDriver, ClockSource, ClockState, Lockstep, DEFAULT_LOCKSTEP_PATIENCE};
pub use component::{Component, ComponentBuilder, KeptActivity, Options, Transitions};
pub use crom_core::domain::Domain;
/// ROS name rules, activities and what a name is (one rule for every binding and tool).
pub use crom_core::names;
pub use crom_core::table::DomainTable;
pub use crom_idl::cdr::{self, Value};
pub use crom_shm::monotonic_now_ns;
pub use event_loop::{EventLoop, KeptEventLoop};
/// How many tries a real-time input makes to read a writer that gives it no help (an elastic
/// one) before the read is busy (D-177): see [`In::busy`] and [`Options::wait_free`].
pub const BOUNDED_READ_ATTEMPTS: u64 = crom_shm::protocol::BOUNDED_ATTEMPTS;
pub use crom_shm::rt;
/// A thread of CROM working in the background (for the C interface).
#[doc(hidden)]
pub use crom_shm::Worker;
pub use lifetime::{init, init_with, ok, shutdown, why, Why};
/// Signals to other processes: what a tool that starts programs needs to end them.
pub mod signals {
    pub use crom_shm::shutdown::{ask, group_gone, kill_group};
}
pub use error::{Error, Loss, MessageError};
pub use group::{fail_transition, refuse};
pub use guarded::{Guarded, GuardedStats};
pub use io::{BytesIn, BytesOut, DynIn, DynOut, In, Message, Out, SampleInfo, Viewable};
pub use log::{console_line, Level, Logger, MAX_LOG_TEXT};
pub use mailbox::{
    Mailbox, MailboxBytes, MailboxBytesReceiver, MailboxBytesSender, MailboxReceiver, MailboxSender, MAX_MESSAGES,
};
pub use param::{Param, ParamOptions, ParamType, ParamValue};
pub use rate::Rate;
pub use run::in_step;
pub use run::{
    Begin, ChainReport, Ctx, Cycle, Event, Miss, Port, PortState, Ports, RateFn, Realtime, RunReport, Schedule,
    Sequence, SpanGuard, StageSetup, State, Stop, Tick, Transition, DAEMON_LOST_AFTER, DAEMON_LOST_AT_LEAST,
    MAX_MISS_WINDOW, TRANSITION_ERROR, TRANSITION_FAILED, TRANSITION_INVALID, TRANSITION_OK, TRANSITION_UNKNOWN,
};
pub use service::{Answered, BytesClient, BytesServer, Client, Served, Server, Service, Ticket, SERVICE_TIMEOUT};
pub use shared::{Shared, SharedBytes, SharedBytesReader, SharedBytesWriter, SharedReader, SharedWriter, MAX_READERS};
pub use tf::{
    FrameInfo, Point, Pose, PoseWithCovariance, Quaternion, SharedTf, StampedTransform, Tf, TfBroadcaster, TfError,
    TfTree, TfView, Transform, Transformable, Vector3, Velocity, WeakTf, Wrench,
};
pub use throttle::Throttle;
pub use time::{lasting, ns_from_msg, ns_to_msg, Duration, Time};
pub use trigger::{DataTrigger, InputPort, TopicNow, Trigger, Which, MOST_TOPICS};
pub use watch::{Stuck, STUCK_EXIT};
pub use words::MAX_EXCHANGE_BYTES;

/// Describes an installed message type as JSON, without a component: fields, constants
/// and default values of the type and of every type it contains.
pub fn describe_type(ros_type: &str) -> Result<String, Error> {
    let mut registry = crom_idl::Registry::new(crom_idl::ShareDirs::from_env());
    Ok(crom_idl::describe::describe(&mut registry, ros_type)?)
}

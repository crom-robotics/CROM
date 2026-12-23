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

//! `crom audit`: who did what to the running system (Aud-36, D-140).

use crom::Domain;
use std::time::Duration;

pub use crom::system::journal::{audit_line as line, AuditAnswer};

/// What `crom audit` asks.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Request {
    /// How far back.
    pub since: Option<Duration>,
    /// Of another machine, read by its daemon.
    pub machine: Option<String>,
}

/// The request of a parsed command line.
pub fn from(p: &crate::grammar::Parsed<'_>) -> Result<Request, String> {
    Ok(Request { since: p.time("--since"), machine: p.text("--machine").map(str::to_string) })
}

/// The entries of the last `since` (all of them if `None`), oldest first.
pub fn answer(request: &Request, domain: &Domain) -> Result<AuditAnswer, String> {
    AuditAnswer::take(domain, request.machine.as_deref(), request.since)
}

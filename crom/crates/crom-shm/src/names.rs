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

//! Names of what the store keeps at the top of a domain directory (D-118). The table of
//! every name of a domain, these included, is `crom_core::domain::FILES`.

/// The bells of the domain: slots that change, the daemon, stops.
pub const EPOCH: &str = ".epoch";
/// The clock of the domain.
pub const CLOCK: &str = ".clock";
/// Held by whoever drives the clock of the domain.
pub const CLOCK_LOCK: &str = ".clock.lock";
/// The faults injected in the domain.
pub const FAULTS: &str = ".faults";
/// Held while the faults are changed.
pub const FAULTS_LOCK: &str = ".faults.lock";
/// The ring of the black box.
pub const BLACKBOX: &str = "blackbox";
/// The ring of who did what (D-140).
pub const AUDIT: &str = "audit";
/// The directory of the lifelines of the processes.
pub const LIFELINES: &str = "lifelines";
/// Who watches the lifelines, and since when.
pub const LIFELINES_WATCH: &str = ".lifelines.watch";

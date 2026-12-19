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

//! The black box (D-109): its records as they are kept on disk (`CRBX`: framed, each with
//! its CRC, so that one cut by a power loss is skipped), and everything a domain holds, on
//! disk and in its ring. Written only by CROM; read by anyone.

pub use crom::blackbox::disk::{decode, encode, read_all};
pub use crom::blackbox::{records, Entry, Kind, Record, Ring};

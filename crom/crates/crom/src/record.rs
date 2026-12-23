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

//! The record of an endpoint on disk, told to the daemon of the domain when it comes and
//! when it goes (D-96): the daemon sleeps until something changes instead of looking every
//! few milliseconds. Every record of the core is made here.

use crate::directory::Directory;
use crom_core::endpoint::{EndpointFile, EndpointRecord};
use std::path::Path;
use std::sync::Arc;

/// A record present on disk for as long as this value lives, the daemon told of both.
#[derive(Debug)]
pub(crate) struct Announced {
    file: Option<EndpointFile>,
    bell: Option<Arc<Directory>>,
}

impl Announced {
    /// Writes the record into `endpoints` (the records directory of a domain) and rings.
    pub(crate) fn publish(endpoints: &Path, record: &EndpointRecord) -> std::io::Result<Announced> {
        let file = EndpointFile::publish(endpoints, record)?;
        // The bell lives in the directory of the domain, the parent of its records.
        let bell = endpoints.parent().and_then(|base| Directory::of(base).ok());
        if let Some(bell) = &bell {
            bell.epoch().ring_daemon();
        }
        Ok(Announced { file: Some(file), bell })
    }
}

impl Drop for Announced {
    fn drop(&mut self) {
        // Gone first, then told.
        drop(self.file.take());
        if let Some(bell) = &self.bell {
            bell.epoch().ring_daemon();
        }
    }
}

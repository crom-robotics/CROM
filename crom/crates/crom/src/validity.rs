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

//! How long the messages of a topic are good for, declared by the system (Aud-8,
//! `valid_for:` of the system file): what `Options::valid_for` says in the code, for every
//! writer of the topic. With both, the shorter holds.

use crom_core::domain::Domain;
use std::collections::{BTreeMap, HashMap};
use std::path::PathBuf;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Duration;

/// The table of a domain: topics by full name and how long their messages are good for.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ValidFor(pub BTreeMap<String, Duration>);

impl crom_core::table::DomainTable for ValidFor {
    const KIND: &'static str = "valid_for";

    fn path(domain: &Domain) -> PathBuf {
        domain.valid_for_table()
    }

    fn encode(&self) -> String {
        let mut w = crom_core::record::Writer::new("valid_for", 1);
        for (topic, d) in &self.0 {
            w.line(&[topic, &d.as_nanos().to_string()]);
        }
        w.finish()
    }

    fn decode(text: &str) -> Result<Self, String> {
        let (_, lines) = crom_core::record::read(text, "valid_for", 1).map_err(|e| e.where_why())?;
        let mut topics = BTreeMap::new();
        for line in &lines {
            let [topic, ns] = line.fields.as_slice() else {
                return Err(format!("'{}': a topic and its nanoseconds", line.fields.join(" ")));
            };
            crom_core::names::validate_fqn(topic).map_err(|e| format!("'{topic}' is not a topic: {e}"))?;
            let ns: u64 = ns.parse().ok().filter(|n| *n > 0).ok_or_else(|| format!("{topic}: '{ns}' is not a time"))?;
            topics.insert(topic.clone(), Duration::from_nanos(ns));
        }
        Ok(ValidFor(topics))
    }
}

// What `domain` declares now: its table and its seal. Absent, valid or damaged: a damaged one
// is an error with its path, never "nothing declared" (D-166).
fn read(domain: &Domain) -> Result<BTreeMap<String, Duration>, String> {
    use crom_core::table::DomainTable as _;
    let mut topics = ValidFor::read(domain)?.unwrap_or_default().0;
    if let Some(seal) = crate::sealed::of_domain(domain)? {
        for (topic, d) in seal.valid_for {
            let shorter = topics.get(&topic).map_or(d, |had| (*had).min(d));
            topics.insert(topic, shorter);
        }
    }
    Ok(topics)
}

/// What `domain` declares, for this process: read once per domain, when it reads; a failed
/// read is not kept, and is the error of the port that needed it (D-166).
pub fn declared(domain: &Domain) -> Result<Arc<BTreeMap<String, Duration>>, String> {
    type Read = Mutex<HashMap<PathBuf, Arc<BTreeMap<String, Duration>>>>;
    static READ: OnceLock<Read> = OnceLock::new();
    let read_ = READ.get_or_init(Read::default);
    let mut known = read_.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(read) = known.get(domain.shm_dir()) {
        return Ok(read.clone());
    }
    let read = Arc::new(read(domain)?);
    known.insert(domain.shm_dir().to_path_buf(), read.clone());
    Ok(read)
}

/// What an output of `topic` is good for: what its code says and what the system declares,
/// the shorter.
#[must_use]
pub fn of(code: Option<Duration>, declared: Option<Duration>) -> Option<Duration> {
    match (code.filter(|d| !d.is_zero()), declared) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (a, b) => a.or(b),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crom_core::table::DomainTable as T;

    #[test]
    fn the_table_reads_back_and_refuses_what_is_not_a_time() {
        let ms = Duration::from_millis;
        let table = ValidFor([("/cmd_vel".to_string(), ms(300)), ("/b".to_string(), ms(1))].into());
        assert_eq!(<ValidFor as T>::decode(&table.encode()).unwrap(), table);
        assert_eq!(<ValidFor as T>::decode("").unwrap(), ValidFor::default());
        for bad in ["/cmd_vel 0", "/cmd_vel soon", "cmd_vel 5", "/cmd_vel", "/a 1 2"] {
            let text = format!("{}{bad}\n", ValidFor::default().encode());
            assert!(<ValidFor as T>::decode(&text).is_err(), "{bad}");
        }
    }

    // Verifies SR-5.
    #[test]
    fn the_shorter_of_the_code_and_the_system_holds() {
        let ms = Duration::from_millis;
        assert_eq!(of(None, None), None);
        assert_eq!(of(Some(ms(50)), None), Some(ms(50)));
        assert_eq!(of(None, Some(ms(300))), Some(ms(300)));
        assert_eq!(of(Some(ms(50)), Some(ms(300))), Some(ms(50)));
        assert_eq!(of(Some(ms(500)), Some(ms(300))), Some(ms(300)));
        assert_eq!(of(Some(Duration::ZERO), Some(ms(300))), Some(ms(300)), "zero is none");
    }
}

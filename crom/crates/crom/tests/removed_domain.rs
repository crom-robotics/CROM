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

//! A component that leaves after its domain was removed (by a test, a tool, a person) does
//! not make the domain again just to tell that it left.

use crom::testing::msg::ExampleString;
use crom::{Component, Domain, Schedule};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::time::Duration;

#[test]
fn leaving_a_removed_domain_does_not_make_it_again() {
    let dir = PathBuf::from(format!("/dev/shm/crom-removed-test-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let domain = Domain::with_dir(7, &dir).unwrap();
    let mut source = MemorySource::new();
    source.insert("example_interfaces/msg/String", "string data");
    let mut c = Component::builder("leaver").domain(domain.clone()).interfaces(source).build().unwrap();
    let mut out = c.connect_out::<ExampleString>("/said").unwrap();
    let mut input = c.connect_in::<ExampleString>("/said").unwrap();
    out.set(&ExampleString { data: "hello".into() }).unwrap();
    c.run(Schedule::every(Duration::from_millis(2)).handle_signals(false).max_cycles(3), &mut input, |_, input| {
        assert_eq!(input.get()?.map(|m| m.data.clone()), Some("hello".into()));
        Ok(())
    })
    .unwrap();
    // Somebody removes the domain while the component lives; then it leaves.
    std::fs::remove_dir_all(&dir).unwrap();
    crom::daemon::tell(&domain);
    drop((out, input, c));
    assert!(!dir.exists(), "made again: {:?}", std::fs::read_dir(&dir).map(|d| d.count()));
}

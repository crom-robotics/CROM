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

//! Every wait of CROM wakes when the process is asked to stop (D-163). Alone in its binary:
//! asking to stop is for the whole process.

use crom::testing::TestDomain;
use crom::Component;
use std::time::{Duration, Instant};

#[test]
fn waits_end_as_soon_as_the_process_is_asked_to_stop() {
    let t = TestDomain::new();
    let mut c = Component::builder("waiter").domain(t.domain()).build().unwrap();
    let mut input = c.connect_in_bytes("/never", "std_msgs/msg/String", crom::Options::default()).unwrap();
    let mut server =
        c.serve_bytes("/never_asked", "example_interfaces/srv/AddTwoInts", crom::Options::default()).unwrap();
    let asker = std::thread::spawn(|| {
        std::thread::sleep(Duration::from_millis(200));
        crom::shutdown("the test asks");
    });
    let started = Instant::now();
    assert!(!input.wait(Duration::from_secs(10)).unwrap(), "nothing new");
    assert!(started.elapsed() < Duration::from_secs(2), "{:?}", started.elapsed());
    asker.join().unwrap();
    // Still asked to stop: a server's wait ends at once too.
    let again = Instant::now();
    assert!(!server.wait(Duration::from_secs(10)).unwrap());
    assert!(again.elapsed() < Duration::from_secs(1), "{:?}", again.elapsed());
    crom::clear_shutdown();
}

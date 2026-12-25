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

//! What the network and `/dev/shm` full scenarios of the stress bench found (D-164), each
//! made a deterministic test. Ignored while the cause, named in each, is not fixed.

use crom::testing::msg::{AddTwoInts, AddTwoIntsRequest, AddTwoIntsResponse};
use crom::testing::TestDomain;
use crom::Component;
use std::path::PathBuf;
use std::process::Command;
use std::time::{Duration, Instant};

// Found by `two_machines` (results of actions that end in another order than they were
// asked for never arrive), on one machine. A client keeps only the highest request number
// answered (`crom/src/service.rs`, `BytesClient::take`: `seq <= self.answered` is dropped as
// answered already), so a server that answers its tickets in another order than they came
// loses the older ones in silence. An action server does it by design: each `get_result` is
// answered when its goal ends.
#[ignore = "pending: crom/src/service.rs BytesClient::take drops an answer older than the last one taken"]
#[test]
fn answers_given_in_another_order_than_asked_all_reach_the_client() {
    let t = TestDomain::new();
    let build = |name: &str| Component::builder(name).domain(t.domain()).build().unwrap();
    let (mut s, mut c) = (build("server"), build("client"));
    let mut server = s.serve::<AddTwoInts>("/found/add").unwrap();
    let mut client = c.client::<AddTwoInts>("/found/add").unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    while !client.server_ready() {
        let _ = server.take();
        assert!(Instant::now() < deadline, "the client never saw its server");
        std::thread::sleep(Duration::from_millis(5));
    }
    let first = client.call(&AddTwoIntsRequest { a: 1, b: 1 }).unwrap();
    let second = client.call(&AddTwoIntsRequest { a: 2, b: 2 }).unwrap();
    let mut tickets = Vec::new();
    let deadline = Instant::now() + Duration::from_secs(5);
    while tickets.len() < 2 {
        if let Some((request, ticket)) = server.take().unwrap() {
            tickets.push((request.a + request.b, ticket));
        }
        assert!(Instant::now() < deadline, "the server never got both requests");
    }
    // The second request answered first, then the first one.
    for (sum, ticket) in tickets.into_iter().rev() {
        server.reply(ticket, &AddTwoIntsResponse { sum }).unwrap();
    }
    let mut got = Vec::new();
    let deadline = Instant::now() + Duration::from_secs(2);
    while got.len() < 2 && Instant::now() < deadline {
        match client.take().unwrap() {
            Some((number, answer)) => got.push((number, answer.sum)),
            None => std::thread::sleep(Duration::from_millis(5)),
        }
    }
    got.sort_unstable();
    assert_eq!(got, vec![(first, 2), (second, 4)], "every answer reaches its client, in whatever order it was given");
}

// Runs `script` in a mount namespace of its own where a tmpfs of 1 MiB is mounted at `$M`,
// with the bench at `$EXE`; its output, or `None` (said) where such namespaces cannot be made.
fn in_small_tmpfs(script: &str) -> Option<String> {
    let probe = Command::new("unshare").args(["--user", "--map-root-user", "--mount", "true"]).status();
    if !probe.is_ok_and(|s| s.success()) {
        println!("skipped: no mount namespaces for the user here (unshare -rm)");
        return None;
    }
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("found-tmpfs-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let full = format!("mount -t tmpfs -o size=1m,mode=1777 crom-found \"$M\" && {script}");
    let out = Command::new("timeout")
        .args(["-s", "KILL", "60", "unshare", "--user", "--map-root-user", "--mount", "--", "sh", "-c", &full])
        .env("M", &dir)
        .env("EXE", env!("CARGO_BIN_EXE_crom_stress"))
        .env("ROS_DOMAIN_ID", "199")
        .env("CROM_AUTOSTART", "0")
        .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:9")
        .env("CROM_SEAL", "0")
        .output()
        .unwrap();
    let _ = std::fs::remove_dir(&dir);
    Some(format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr)))
}

// A hog of one topic as the bench starts it, in domain `$M/<domain>`, its log in `$M/log`.
fn hog(domain: &str) -> String {
    let args = r#"{"most":1,"readers":true,"port":{"size":1024,"capacity":1024,"fixed":true},"name":"h","log":"/dev/null","life":20}"#;
    format!("echo exit | CROM_SHM_DIR=\"$M/{domain}\" \"$EXE\" worker hog '{args}' >/dev/null 2>&1; echo \"status $?\"")
}

// Found by `shm_full`: a component of a domain first used while shared memory is full dies
// of SIGBUS. `crom_shm::map::reserve` (crom-shm/src/map.rs) gives the file its length before
// reserving its memory and keeps it when the reservation fails; the clock page made so by
// `release_abandoned_clock` (whose error `ComponentBuilder::build` ignores) is then taken as
// made by `clock::open` (its length is right) and read by `ClockReader::open`: SIGBUS.
#[ignore = "pending: crom-shm/src/map.rs reserve leaves a file with its length and no memory when shared memory is full"]
#[test]
fn a_component_made_while_shared_memory_is_full_is_refused_not_killed() {
    let script = format!("cat /dev/zero > \"$M/rest\" 2>/dev/null; {}", hog("new"));
    let Some(out) = in_small_tmpfs(&script) else { return };
    // 135: killed by SIGBUS (128 + 7).
    assert!(out.contains("status 0"), "the component must be refused with an error, not killed: {out}");
}

// Found by `shm_full`: each output refused for want of shared memory leaves its registry file
// behind. `Registry::create` (crom-shm/src/registry.rs) makes the file and returns at once
// when reserving its memory fails, and `Writer::create` (crom-shm/src/writer.rs) removes it
// only when what comes after fails; an elastic output that keeps trying to grow on a full
// `/dev/shm` leaves one file per try, until the file system runs out of entries.
#[ignore = "pending: crom-shm/src/registry.rs Registry::create leaves its file when shared memory is full"]
#[test]
fn an_output_refused_for_want_of_shared_memory_leaves_no_file() {
    // The domain made while there is room; then full; then an output refused.
    let script = format!(
        "{} && cat /dev/zero > \"$M/rest\" 2>/dev/null; {}; ls -A \"$M/d\" | grep -c '\\.reg$' | sed 's/^/left /'",
        hog("d"),
        hog("d")
    );
    let Some(out) = in_small_tmpfs(&script) else { return };
    assert!(out.contains("left 0"), "nothing of a refused output may be left: {out}");
}

// The sub of the test below: what a ROS 2 node receives of `/found/big`, as numbers of the bench.
const PROBE_SUB: &str = r#"
import rclpy, struct, sys, time
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import UInt8MultiArray
rclpy.init()
n = rclpy.create_node('found_probe')
got = []
qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(UInt8MultiArray, '/found/big', lambda m: got.append(struct.unpack_from('<Q', bytes(m.data), 16)[0]), qos)
end = time.time() + float(sys.argv[1])
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.05)
print('got', ' '.join(map(str, got)), flush=True)
"#;

// Found by `two_machines` (a topic with history loses a message over a clean link): the
// gateway's forwarder starts from what its writer's slot holds when it connects
// (`cromd/src/gateway.rs`, `Forwarder::run` connects with `SlotReader::connect(..., false)`,
// whose `taken` is the slot's last number, `cromd/src/services.rs`), and, as seen here, it
// connects only once the slot holds its first message: the first message of a writer that
// comes while a subscriber outside listens (even seconds later), and the first one after an
// elastic output grows (a new slot), are never sent. In a network namespace of its own: its router, its cromd, a ROS 2 subscriber.
#[ignore = "pending: cromd/src/gateway.rs Forwarder::run skips what the slot holds when it connects"]
#[test]
fn the_gateway_sends_the_first_message_of_a_writer_and_the_first_after_it_grows() {
    let zenohd = std::env::var_os("AMENT_PREFIX_PATH")
        .map(|p| std::env::split_paths(&p).map(|d| d.join("lib/rmw_zenoh_cpp/rmw_zenohd")).find(|f| f.is_file()))
        .unwrap_or_default();
    let net = Command::new("unshare").args(["--user", "--map-root-user", "--net", "true"]).status();
    let rclpy = Command::new("python3").args(["-c", "import rclpy, std_msgs.msg"]).status();
    let cromd = PathBuf::from(env!("CARGO_BIN_EXE_crom_stress")).with_file_name("cromd");
    let (Some(zenohd), true, true, true) =
        (zenohd, net.is_ok_and(|s| s.success()), rclpy.is_ok_and(|s| s.success()), cromd.is_file())
    else {
        println!("skipped: needs network namespaces for the user, rmw_zenohd, rclpy and cromd built");
        return;
    };
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("found-gateway-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("sub.py"), PROBE_SUB).unwrap();
    // Three messages of 16 KiB, then five of 48 KiB (the output grows at the fourth), 5 Hz.
    let k = 1024;
    let sizes = format!("{},{},{},{},{},{},{},{}", 16 * k, 16 * k, 16 * k, 48 * k, 48 * k, 48 * k, 48 * k, 48 * k);
    let writer = format!(
        r#"{{"id":1,"rate":5,"outs":[{{"topic":"/found/big","tid":3,"network":true,"history":64,"sizes":[{sizes}],"repeat":1}}],"name":"w","log":"/dev/null","life":30}}"#
    );
    let script = format!(
        "ip link set lo up; \"$ZENOHD\" >\"$D/router.log\" 2>&1 & R=$!; sleep 1; \"$CROMD\" >\"$D/cromd.log\" 2>&1 & C=$!; sleep 1; \
         python3 -u \"$D/sub.py\" 9 >\"$D/sub.out\" 2>&1 & P=$!; sleep 3; \
         (sleep 1; echo go; sleep 3; echo exit) | \"$EXE\" worker pubsub '{writer}' >/dev/null; wait $P; cat \"$D/sub.out\"; \
         kill $C $R; wait $C $R; rm -rf \"$CROM_SHM_DIR\""
    );
    let out = Command::new("timeout")
        .args(["-s", "KILL", "60", "unshare", "--user", "--map-root-user", "--net", "--", "sh", "-c", &script])
        .env("D", &dir)
        .env("ZENOHD", &zenohd)
        .env("CROMD", &cromd)
        .env("EXE", env!("CARGO_BIN_EXE_crom_stress"))
        .env("CROM_SHM_DIR", format!("/dev/shm/crom-found-gateway-{}", std::process::id()))
        .env("ROS_DOMAIN_ID", "198")
        .env("CROM_AUTOSTART", "0")
        .env("CROM_ZENOH_ROUTER", "tcp/127.0.0.1:7447")
        .env("CROM_SECURITY_DIR", dir.join("no-security"))
        .env("RMW_IMPLEMENTATION", "rmw_zenoh_cpp")
        .env("ROS_LOG_DIR", dir.join("ros_log"))
        .env_remove("ZENOH_CONFIG_OVERRIDE")
        .output()
        .unwrap();
    let text = String::from_utf8_lossy(&out.stdout).into_owned();
    let _ = std::fs::remove_dir_all(&dir);
    let got = text.lines().find_map(|l| l.strip_prefix("got ")).unwrap_or_default().to_string();
    assert_eq!(got, "1 2 3 4 5 6 7 8", "every message of the writer reaches the subscriber outside: {text}");
}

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

//! `crom param`: listing, reading, changing and describing the parameters of components.

use crom::{Component, Domain, ParamOptions, Schedule};
use crom_cli::{param, parse, Command, ParamAction, View};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::Duration;

const LONG: Duration = Duration::from_secs(20);
const SHORT: Duration = Duration::from_millis(200);

// The parameter interfaces of rcl_interfaces, as ROS 2 defines them.
fn interfaces() -> MemorySource {
    let mut s = MemorySource::new();
    s.insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec").insert(
        "service_msgs/msg/ServiceEventInfo",
        "uint8 event_type\nbuiltin_interfaces/Time stamp\nchar[16] client_gid\nint64 sequence_number",
    );
    s.insert(
        "rcl_interfaces/msg/ParameterValue",
        "uint8 type\nbool bool_value\nint64 integer_value\nfloat64 double_value\nstring string_value\n\
         byte[] byte_array_value\nbool[] bool_array_value\nint64[] integer_array_value\n\
         float64[] double_array_value\nstring[] string_array_value",
    )
    .insert("rcl_interfaces/msg/Parameter", "string name\nParameterValue value")
    .insert("rcl_interfaces/msg/FloatingPointRange", "float64 from_value\nfloat64 to_value\nfloat64 step")
    .insert("rcl_interfaces/msg/IntegerRange", "int64 from_value\nint64 to_value\nuint64 step")
    .insert(
        "rcl_interfaces/msg/ParameterDescriptor",
        "string name\nuint8 type\nstring description\nstring additional_constraints\nbool read_only false\n\
         bool dynamic_typing false\nFloatingPointRange[<=1] floating_point_range\nIntegerRange[<=1] integer_range",
    )
    .insert("rcl_interfaces/msg/SetParametersResult", "bool successful\nstring reason")
    .insert("rcl_interfaces/msg/ListParametersResult", "string[] names\nstring[] prefixes")
    .insert(
        "rcl_interfaces/msg/ParameterEvent",
        "builtin_interfaces/Time stamp\nstring node\nParameter[] new_parameters\n\
         Parameter[] changed_parameters\nParameter[] deleted_parameters",
    )
    .insert("rcl_interfaces/srv/GetParameters", "string[] names\n---\nParameterValue[] values")
    .insert("rcl_interfaces/srv/GetParameterTypes", "string[] names\n---\nuint8[] types")
    .insert("rcl_interfaces/srv/SetParameters", "Parameter[] parameters\n---\nSetParametersResult[] results")
    .insert("rcl_interfaces/srv/SetParametersAtomically", "Parameter[] parameters\n---\nSetParametersResult result")
    .insert("rcl_interfaces/srv/DescribeParameters", "string[] names\n---\nParameterDescriptor[] descriptors")
    .insert(
        "rcl_interfaces/srv/ListParameters",
        "uint64 DEPTH_RECURSIVE=0\nstring[] prefixes\nuint64 depth\n---\nListParametersResult result",
    );
    s
}

struct TestDomain {
    dir: PathBuf,
}

impl TestDomain {
    fn new() -> Self {
        static N: AtomicU32 = AtomicU32::new(0);
        let dir = PathBuf::from(format!(
            "/dev/shm/crom-cli-param-test-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        TestDomain { dir }
    }

    fn domain(&self) -> Domain {
        Domain::with_dir(7, &self.dir).unwrap()
    }

    fn component(&self, name: &str) -> Component<MemorySource> {
        Component::builder(name).domain(self.domain()).interfaces(interfaces()).arguments(["test"]).build().unwrap()
    }

    // What the command prints, or what it complains about.
    fn crom(
        &self,
        tool: &mut Component<MemorySource>,
        action: ParamAction,
        timeout: Duration,
    ) -> Result<String, String> {
        param::run(tool, &View::take(&self.domain()).unwrap(), &action, timeout)
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn get(node: &str, name: &str) -> ParamAction {
    ParamAction::Get { node: node.into(), name: name.into() }
}

fn set(node: &str, name: &str, value: &str) -> ParamAction {
    ParamAction::Set { node: node.into(), name: name.into(), value: value.into() }
}

#[test]
fn the_parameters_of_running_components_are_listed_read_changed_and_described() {
    let t = TestDomain::new();
    let stop = Arc::new(AtomicBool::new(false));
    let runner = {
        let (mut robot, mut arm, stop) = (t.component("robot"), t.component("arm"), stop.clone());
        std::thread::spawn(move || {
            let limits = ParamOptions::new().range(0.0, 2.0).description("How fast, in m/s");
            let mut speed = robot.param_with("max_speed", 1.0, limits).unwrap();
            let _wheels = robot.param_with("wheels", 4i64, ParamOptions::new().read_only()).unwrap();
            let _gains = robot.param("controller.gains", vec![1.0, 0.5]).unwrap();
            let _label = robot.param("label", String::from("Cruising")).unwrap();
            let _joints = arm.param("joints", 6i64).unwrap();
            let schedule = Schedule::every(Duration::from_millis(2)).handle_signals(false);
            let mut seen = Vec::new();
            robot
                .run(schedule, (), |ctx, _| {
                    // The other component runs no cycles: it answers when it is told to.
                    arm.serve_parameters();
                    if speed.updated() {
                        seen.push(*speed.get());
                    }
                    if stop.load(Ordering::SeqCst) {
                        ctx.stop();
                    }
                    Ok(())
                })
                .unwrap();
            seen
        })
    };
    let mut tool = t.component("crom_cli_test");
    // Until the components are there.
    let deadline = std::time::Instant::now() + LONG;
    while t.crom(&mut tool, get("/arm", "joints"), SHORT).is_err()
        || t.crom(&mut tool, get("/robot", "label"), SHORT).is_err()
    {
        assert!(std::time::Instant::now() < deadline, "the components never answered");
    }

    assert_eq!(
        t.crom(&mut tool, ParamAction::List { node: None }, LONG).unwrap(),
        "/arm:\n  joints\n/robot:\n  controller.gains\n  label\n  max_speed\n  wheels\n"
    );
    // The same as JSON (D-107): every node and its parameters; one value with its type.
    let view = View::take(&t.domain()).unwrap();
    let listed = param::run_json(&mut tool, &view, &ParamAction::List { node: None }, LONG).unwrap();
    let listed = crom_cli::json::parse(&listed).unwrap();
    let nodes = listed.get("nodes").unwrap().as_list().unwrap();
    assert_eq!(nodes[0].get("node").unwrap().as_str(), Some("/arm"));
    let names: Vec<&str> =
        nodes[1].get("parameters").unwrap().as_list().unwrap().iter().map(|n| n.as_str().unwrap()).collect();
    assert_eq!(names, ["controller.gains", "label", "max_speed", "wheels"]);
    let got =
        crom_cli::json::parse(&param::run_json(&mut tool, &view, &get("/robot", "wheels"), LONG).unwrap()).unwrap();
    assert_eq!(got.get("type").unwrap().as_str(), Some("integer"));
    assert_eq!(got.get("value").unwrap().as_str(), Some("4"));
    assert!(param::run_json(&mut tool, &view, &set("/robot", "label", "x"), LONG)
        .unwrap_err()
        .contains("list, get and describe"));
    // A node may be named without its slash.
    assert_eq!(t.crom(&mut tool, ParamAction::List { node: Some("arm".into()) }, LONG).unwrap(), "joints\n");
    assert_eq!(t.crom(&mut tool, get("/robot", "max_speed"), LONG).unwrap(), "1.0\n");
    assert_eq!(t.crom(&mut tool, get("robot", "wheels"), LONG).unwrap(), "4\n");
    assert_eq!(t.crom(&mut tool, get("/robot", "controller.gains"), LONG).unwrap(), "[1.0, 0.5]\n");
    assert_eq!(t.crom(&mut tool, get("/robot", "label"), LONG).unwrap(), "Cruising\n");
    let missing = t.crom(&mut tool, get("/robot", "nothing"), LONG).unwrap_err();
    assert_eq!(missing, "/robot has no parameter called 'nothing'");

    assert_eq!(t.crom(&mut tool, set("/robot", "max_speed", "1.5"), LONG).unwrap(), "/robot: max_speed = 1.5\n");
    assert_eq!(t.crom(&mut tool, get("/robot", "max_speed"), LONG).unwrap(), "1.5\n");
    // A whole number where a number is expected; text with spaces; a list.
    assert_eq!(t.crom(&mut tool, set("/robot", "max_speed", "2"), LONG).unwrap(), "/robot: max_speed = 2\n");
    assert_eq!(t.crom(&mut tool, get("/robot", "max_speed"), LONG).unwrap(), "2.0\n");
    t.crom(&mut tool, set("/robot", "label", "Rolling along"), LONG).unwrap();
    assert_eq!(t.crom(&mut tool, get("/robot", "label"), LONG).unwrap(), "Rolling along\n");
    t.crom(&mut tool, set("/robot", "controller.gains", "[2, 0.25, 1e1]"), LONG).unwrap();
    assert_eq!(t.crom(&mut tool, get("/robot", "controller.gains"), LONG).unwrap(), "[2.0, 0.25, 10.0]\n");
    // What breaks what was declared is refused, with the reason the component gives.
    let refused = |tool: &mut Component<MemorySource>, name: &str, value: &str| {
        t.crom(tool, set("/robot", name, value), LONG).unwrap_err()
    };
    assert_eq!(refused(&mut tool, "max_speed", "9"), "/robot: parameter 'max_speed' must be between 0 and 2: 9 is not");
    assert_eq!(refused(&mut tool, "max_speed", "fast"), "/robot: parameter 'max_speed' is of type double, not string");
    assert_eq!(refused(&mut tool, "wheels", "3"), "/robot: parameter 'wheels' cannot be changed: it is read only");
    assert_eq!(refused(&mut tool, "nothing", "1"), "/robot: parameter 'nothing' was not declared");
    assert_eq!(t.crom(&mut tool, get("/robot", "max_speed"), LONG).unwrap(), "2.0\n");

    let described = ParamAction::Describe {
        node: "/robot".into(),
        names: ["max_speed", "wheels", "label", "nothing"].map(String::from).to_vec(),
    };
    assert_eq!(
        t.crom(&mut tool, described, LONG).unwrap(),
        "max_speed: double, 0 to 2\n  How fast, in m/s\nwheels: integer, read only\nlabel: string\n\
         nothing: not a parameter of /robot\n"
    );
    // None named: every one. As JSON, every one with its value (what the core says, D-149).
    let all = |names: &[&str]| ParamAction::Describe {
        node: "robot".into(),
        names: names.iter().map(|n| n.to_string()).collect(),
    };
    let text = t.crom(&mut tool, all(&[]), LONG).unwrap();
    assert!(text.starts_with("controller.gains: double_array\nlabel: string\nmax_speed: double, 0 to 2\n"), "{text}");
    let view = View::take(&t.domain()).unwrap();
    let json = crom_cli::json::parse(&param::run_json(&mut tool, &view, &all(&[]), LONG).unwrap()).unwrap();
    assert_eq!(json.get("node").unwrap().as_str(), Some("/robot"));
    let params = json.get("parameters").unwrap().as_list().unwrap();
    let wheels = params.iter().find(|p| p.get("name").unwrap().as_str() == Some("wheels")).unwrap();
    assert_eq!(wheels.get("value").unwrap().as_str(), Some("4"));
    assert_eq!(wheels.get("read_only"), Some(&crom_cli::json::Value::Bool(true)));
    let speed = params.iter().find(|p| p.get("name").unwrap().as_str() == Some("max_speed")).unwrap();
    assert_eq!(
        (speed.get("value").unwrap().as_str(), speed.get("description").unwrap().as_str()),
        (Some("2.0"), Some("How fast, in m/s"))
    );
    let named = param::run_json(&mut tool, &view, &all(&["wheels"]), LONG).unwrap_err();
    assert!(named.contains("says every parameter"), "{named}");

    // A node that is not there, or that has no parameters: said, after the time given.
    let started = std::time::Instant::now();
    let nobody = t.crom(&mut tool, get("/nobody", "x"), SHORT).unwrap_err();
    assert_eq!(nobody, "/nobody has no parameters: nobody serves /nobody/get_parameters");
    assert!(started.elapsed() >= SHORT && started.elapsed() < LONG);
    assert!(t.crom(&mut tool, get("not a name", "x"), SHORT).is_err());

    stop.store(true, Ordering::SeqCst);
    // The component saw each change that was made, and none of the refused ones.
    assert_eq!(runner.join().unwrap(), [1.5, 2.0]);
    assert_eq!(t.crom(&mut tool, ParamAction::List { node: None }, SHORT).unwrap(), "");
}

#[test]
fn the_command_line_of_crom_param() {
    let words = |text: &str| text.split(' ').map(str::to_string).collect::<Vec<_>>();
    let parsed = |text: &str| parse(&words(text));
    let five = Duration::from_secs(5);
    assert_eq!(parsed("param list"), Ok(Command::Param { action: ParamAction::List { node: None }, timeout: five }));
    assert_eq!(
        parsed("param list /robot --timeout 0.5"),
        Ok(Command::Param {
            action: ParamAction::List { node: Some("/robot".into()) },
            timeout: Duration::from_millis(500)
        })
    );
    assert_eq!(
        parsed("param get /robot max_speed"),
        Ok(Command::Param { action: get("/robot", "max_speed"), timeout: five })
    );
    assert_eq!(
        parsed("param set /robot max_speed -1.5"),
        Ok(Command::Param { action: set("/robot", "max_speed", "-1.5"), timeout: five })
    );
    assert_eq!(
        parsed("param describe /robot a b"),
        Ok(Command::Param {
            action: ParamAction::Describe { node: "/robot".into(), names: vec!["a".into(), "b".into()] },
            timeout: five
        })
    );
    assert_eq!(
        parsed("param describe /robot"),
        Ok(Command::Param { action: ParamAction::Describe { node: "/robot".into(), names: vec![] }, timeout: five })
    );
    for bad in [
        "param",
        "param get /robot",
        "param get /robot a b",
        "param set /robot a",
        "param list a b",
        "param fly /robot",
        "param list --timeout",
        "param list --timeout soon",
        "param get --timeout 1",
    ] {
        assert!(parsed(bad).is_err(), "{bad}");
    }
}

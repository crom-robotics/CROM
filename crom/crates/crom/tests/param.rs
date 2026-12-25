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

//! Parameters: declared with a type and limits, read by the component when it wants
//! to, changed from outside between cycles, through the services of ROS 2.

use crom::msg::cdr::{Reader, Writer};
use crom::param::wire;
use crom::{BytesClient, BytesIn, Component, Domain, Error, MessageError, Options, ParamOptions, ParamValue, Schedule};
use crom_idl::MemorySource;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const LONG: Duration = Duration::from_secs(20);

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
            "/dev/shm/crom-param-test-{}-{}",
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
        self.component_with(name, &[])
    }

    fn component_with(&self, name: &str, arguments: &[&str]) -> Component<MemorySource> {
        Component::builder(name)
            .domain(self.domain())
            .interfaces(interfaces())
            .arguments(arguments.iter().copied())
            .build()
            .unwrap()
    }
}

impl Drop for TestDomain {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn every(ms: u64) -> Schedule {
    Schedule::every(Duration::from_millis(ms)).handle_signals(false)
}

fn reason(e: Error) -> String {
    match e {
        Error::Parameter { reason, .. } => reason,
        other => panic!("not an error about a parameter: {other}"),
    }
}

// What `ros2 param` does: clients of the parameter services of a node.
struct Tool {
    get: BytesClient,
    types: BytesClient,
    set: BytesClient,
    set_atomically: BytesClient,
    describe: BytesClient,
    list: BytesClient,
    events: BytesIn,
}

type Named = Vec<(String, Option<ParamValue>)>;

impl Tool {
    fn new(component: &mut Component<MemorySource>, node: &str) -> Self {
        let mut client = |name: &str, service: &str| {
            component
                .client_bytes(&format!("{node}/{name}"), &format!("rcl_interfaces/srv/{service}"), Options::default())
                .unwrap()
        };
        let get = client("get_parameters", "GetParameters");
        let types = client("get_parameter_types", "GetParameterTypes");
        let set = client("set_parameters", "SetParameters");
        let set_atomically = client("set_parameters_atomically", "SetParametersAtomically");
        let describe = client("describe_parameters", "DescribeParameters");
        let list = client("list_parameters", "ListParameters");
        let options = Options { transient_local: true, ..Options::default() };
        let events =
            component.connect_in_bytes("/parameter_events", "rcl_interfaces/msg/ParameterEvent", options).unwrap();
        Tool { get, types, set, set_atomically, describe, list, events }
    }

    fn ready(&mut self) -> bool {
        self.get.server_ready() && self.list.server_ready() && self.set_atomically.server_ready()
    }

    // Sends a request and waits for its answer while `serve` is called: a component
    // that runs no cycles answers when it is told to.
    fn ask(client: &mut BytesClient, request: &[u8], serve: &dyn Fn()) -> Vec<u8> {
        let number = client.call(request).unwrap();
        let deadline = Instant::now() + LONG;
        loop {
            serve();
            while let Some((answered, bytes)) = client.take().unwrap() {
                if answered == number {
                    return bytes.to_vec();
                }
            }
            assert!(Instant::now() < deadline, "no answer from {}", client.name());
            client.wait(Duration::from_millis(2)).unwrap();
        }
    }

    fn names(names: &[&str]) -> Vec<u8> {
        let mut out = Vec::new();
        let mut w = Writer::new(&mut out);
        w.len(names.len()).unwrap();
        names.iter().for_each(|name| w.string(name).unwrap());
        out
    }

    fn get(&mut self, names: &[&str], serve: &dyn Fn()) -> Vec<Option<ParamValue>> {
        let answer = Self::ask(&mut self.get, &Self::names(names), serve);
        let mut r = Reader::new(&answer).unwrap();
        (0..r.u32().unwrap()).map(|_| wire::read_value(&mut r).unwrap()).collect()
    }

    fn types(&mut self, names: &[&str], serve: &dyn Fn()) -> Vec<u8> {
        let answer = Self::ask(&mut self.types, &Self::names(names), serve);
        let mut r = Reader::new(&answer).unwrap();
        (0..r.u32().unwrap()).map(|_| r.u8().unwrap()).collect()
    }

    fn describe(&mut self, names: &[&str], serve: &dyn Fn()) -> Vec<wire::Described> {
        let answer = Self::ask(&mut self.describe, &Self::names(names), serve);
        let mut r = Reader::new(&answer).unwrap();
        (0..r.u32().unwrap()).map(|_| wire::read_descriptor(&mut r).unwrap()).collect()
    }

    fn list(&mut self, prefixes: &[&str], depth: u64, serve: &dyn Fn()) -> (Vec<String>, Vec<String>) {
        // The depth goes after the prefixes, aligned as the encoding asks.
        let mut request = Vec::new();
        {
            let mut w = Writer::new(&mut request);
            w.len(prefixes.len()).unwrap();
            prefixes.iter().for_each(|p| w.string(p).unwrap());
            w.u64(depth);
        }
        let answer = Self::ask(&mut self.list, &request, serve);
        let mut r = Reader::new(&answer).unwrap();
        let strings =
            |r: &mut Reader<'_>| -> Result<Vec<String>, MessageError> { (0..r.u32()?).map(|_| r.string()).collect() };
        (strings(&mut r).unwrap(), strings(&mut r).unwrap())
    }

    fn parameters(values: &[(&str, Option<ParamValue>)]) -> Vec<u8> {
        let mut out = Vec::new();
        let mut w = Writer::new(&mut out);
        w.len(values.len()).unwrap();
        for (name, value) in values {
            w.string(name).unwrap();
            wire::put_value(&mut w, value.as_ref()).unwrap();
        }
        out
    }

    // Each change on its own: done, or why not.
    fn set(&mut self, values: &[(&str, Option<ParamValue>)], serve: &dyn Fn()) -> Vec<Result<(), String>> {
        let answer = Self::ask(&mut self.set, &Self::parameters(values), serve);
        let mut r = Reader::new(&answer).unwrap();
        (0..r.u32().unwrap()).map(|_| wire::read_result(&mut r).unwrap()).collect()
    }

    // All of them or none.
    fn set_all(&mut self, values: &[(&str, Option<ParamValue>)], serve: &dyn Fn()) -> Result<(), String> {
        let answer = Self::ask(&mut self.set_atomically, &Self::parameters(values), serve);
        wire::read_result(&mut Reader::new(&answer).unwrap()).unwrap()
    }

    // What was told on /parameter_events since the last look: (node, new, changed).
    fn events(&mut self) -> Vec<(String, Named, Named)> {
        let mut seen = Vec::new();
        self.events
            .drain(|bytes, _| {
                let mut r = Reader::new(bytes).unwrap();
                let (seconds, _nanos) = (r.i32().unwrap(), r.u32().unwrap());
                assert!(seconds > 1_600_000_000, "a time of now");
                let node = r.string().unwrap();
                let new = wire::read_parameters(&mut r).unwrap();
                let changed = wire::read_parameters(&mut r).unwrap();
                assert!(wire::read_parameters(&mut r).unwrap().is_empty(), "nothing is ever deleted");
                seen.push((node, new, changed));
            })
            .unwrap();
        seen
    }
}

fn named(name: &str, value: ParamValue) -> (String, Option<ParamValue>) {
    (name.to_string(), Some(value))
}

#[test]
fn a_parameter_is_declared_read_and_changed_by_its_component() {
    let t = TestDomain::new();
    let mut c = t.component("robot");
    let mut speed = c.param("max_speed", 1.0).unwrap();
    let mut count = c.param_with("count", 3i64, ParamOptions::new().range(1.0, 5.0)).unwrap();
    let mut frame = c.param_with("frame", String::from("map"), ParamOptions::new().read_only()).unwrap();
    let mut gains = c.param("controller.gains", vec![1.0, 0.5]).unwrap();
    let mut flags = c.param("flags", vec![true, false]).unwrap();
    assert_eq!(speed.name(), "max_speed");
    assert_eq!((*speed.get(), *count.get(), frame.get().as_str()), (1.0, 3, "map"));
    assert_eq!((gains.get().clone(), flags.get().clone()), (vec![1.0, 0.5], vec![true, false]));
    assert!(!speed.updated() && !count.updated());

    // Changed from inside: checked like a change from outside.
    speed.set(1.5).unwrap();
    assert_eq!(*speed.get(), 1.5);
    assert!(!speed.updated(), "its own change is not news to the one who made it");
    count.set(5).unwrap();
    assert!(reason(count.set(6).unwrap_err()).contains("between 1 and 5"));
    assert!(reason(speed.set(f64::NAN).unwrap_err()).contains("not a number"));
    assert!(reason(frame.set("odom".into()).unwrap_err()).contains("read only"));
    assert_eq!((*count.get(), frame.get().as_str(), *speed.get()), (5, "map", 1.5));
    gains.set(vec![]).unwrap();
    assert!(gains.get().is_empty());

    // Declared again the same way: another handle of the same parameter, with the value
    // it has now, not the default it is given this time.
    speed.set(1.75).unwrap();
    let mut again = c.param("max_speed", 2.0).unwrap();
    assert_eq!(*again.get(), 1.75);
    again.set(0.5).unwrap();
    assert!(speed.updated());
    assert_eq!(*speed.get(), 0.5);
    speed.set(1.5).unwrap();
    let mut counted = c.param_with("count", 1i64, ParamOptions::new().range(1.0, 5.0)).unwrap();
    assert_eq!(*counted.get(), 5);
    // What cannot be declared: again as something else.
    assert!(reason(c.param("max_speed", 2i64).unwrap_err()).contains("declared before as double, not integer"));
    assert!(reason(c.param("count", 3i64).unwrap_err()).contains("declared before with other limits"));
    let narrower = ParamOptions::new().range(1.0, 4.0);
    assert!(reason(c.param_with("count", 3i64, narrower).unwrap_err()).contains("other limits"));
    assert!(reason(c.param("frame", String::from("odom")).unwrap_err()).contains("other limits"));
    for bad in ["", "two words", ".x", "x.", "a/b"] {
        assert!(reason(c.param(bad, 1.0).unwrap_err()).contains("not a name"), "{bad:?}");
    }
    let outside = ParamOptions::new().range(0.0, 1.0);
    assert!(reason(c.param_with("too_big", 2.0, outside).unwrap_err()).contains("between 0 and 1"));
    assert!(
        reason(c.param_with("upside_down", 1.0, ParamOptions::new().range(2.0, 1.0)).unwrap_err()).contains("empty")
    );
    let nan = ParamOptions::new().range(f64::NAN, 1.0);
    assert!(reason(c.param_with("no_limits", 1.0, nan).unwrap_err()).contains("empty"));
    // None of them was left half declared.
    assert!(c.param("too_big", 0.5).is_ok());
}

#[test]
fn values_come_from_the_command_line_if_they_fit_what_is_declared() {
    let t = TestDomain::new();
    let arguments = [
        "prog",
        "--ros-args",
        "-p",
        "max_speed:=0.5",
        "-p",
        "count:=4",
        "-p",
        "frame:=odom",
        "-p",
        "whole:=2",
        "-p",
        "gains:=[1, 2.5]",
        "-p",
        "robot:label:=mine",
        "-p",
        "other:label:=theirs",
        "-p",
        "max_speed:=0.75",
        "-p",
        "bad:=fast",
        "-p",
        "far:=9",
    ];
    let mut c = t.component_with("robot", &arguments);
    // The last one given wins.
    assert_eq!(*c.param("max_speed", 1.0).unwrap().get(), 0.75);
    assert_eq!(*c.param("count", 1i64).unwrap().get(), 4);
    // Given when it starts, a parameter that nobody changes afterwards takes it too.
    let fixed = ParamOptions::new().read_only();
    assert_eq!(c.param_with("frame", String::from("map"), fixed).unwrap().get(), "odom");
    // A whole number where a number is expected.
    assert_eq!(*c.param("whole", 1.0).unwrap().get(), 2.0);
    assert_eq!(*c.param("gains", vec![0.0]).unwrap().get(), vec![1.0, 2.5]);
    assert_eq!(c.param("label", String::from("none")).unwrap().get(), "mine");
    assert_eq!(*c.param("not_given", 7i64).unwrap().get(), 7);
    // One that does not fit is an error where the parameter is declared, not a surprise later.
    assert!(reason(c.param("bad", 1.0).unwrap_err()).contains("of type double, not string"));
    let limited = ParamOptions::new().range(0.0, 2.0);
    assert!(reason(c.param_with("far", 1.0, limited).unwrap_err()).contains("between 0 and 2"));
}

#[test]
fn values_come_from_a_parameter_file_as_ros_2_writes_them() {
    let t = TestDomain::new();
    std::fs::create_dir_all(&t.dir).unwrap();
    let file = t.dir.join("robot.params.yaml");
    std::fs::write(
        &file,
        "\
# The parameters of a navigation stack
/**:
  ros__parameters:
    use_sim_time: true
    frame: map
robot:
  ros__parameters:
    max_speed: 0.5          # metres per second
    robot_limits:
      max_linear_acc: 2.0
      max_angular_acc: 4
    sensors: [laser1, camera]
    gains:
      - 1.0
      - 2.5
    label: \"front: left\"
    far: 9
    min_height: -.inf
    limits_xy: [.inf, 2.0]
    rpp:
      plugin: pkg/Controller
other:
  ros__parameters:
    max_speed: 7.0
",
    )
    .unwrap();
    let path = file.to_str().unwrap();
    let mut c = t.component_with("robot", &["prog", "--ros-args", "--params-file", path, "-p", "frame:=odom"]);
    assert_eq!(*c.param("max_speed", 1.0).unwrap().get(), 0.5);
    // What is inside a mapping is named with dots, as in ROS 2.
    assert_eq!(*c.param("robot_limits.max_linear_acc", 1.0).unwrap().get(), 2.0);
    assert_eq!(*c.param("robot_limits.max_angular_acc", 1.0).unwrap().get(), 4.0);
    assert_eq!(c.param("rpp.plugin", String::new()).unwrap().get(), "pkg/Controller");
    assert_eq!(
        *c.param("sensors", vec![String::new()]).unwrap().get(),
        vec!["laser1".to_string(), "camera".to_string()]
    );
    assert_eq!(*c.param("gains", vec![0.0]).unwrap().get(), vec![1.0, 2.5]);
    assert_eq!(c.param("label", String::new()).unwrap().get(), "front: left");
    // Not finite, as YAML writes it; also on the command line.
    assert_eq!(*c.param("min_height", 0.0).unwrap().get(), f64::NEG_INFINITY);
    assert_eq!(*c.param("limits_xy", vec![0.0]).unwrap().get(), vec![f64::INFINITY, 2.0]);
    let mut given = t.component_with("given", &["prog", "--ros-args", "-p", "top:=.inf", "-p", "gap:=.nan"]);
    assert_eq!(*given.param("top", 0.0).unwrap().get(), f64::INFINITY);
    // NaN is read as a double, and refused as the value of a parameter, as anywhere else
    assert!(reason(given.param("gap", 0.0).unwrap_err()).contains("not a number"));
    // What is for every node, and then what the command line says after the file.
    assert_eq!(c.param("frame", String::from("base")).unwrap().get(), "odom");
    assert_eq!(*c.param("not_given", 7i64).unwrap().get(), 7);
    // What does not fit what is declared is refused, wherever it was written.
    let limited = ParamOptions::new().range(0.0, 2.0);
    assert!(reason(c.param_with("far", 1.0, limited).unwrap_err()).contains("between 0 and 2"));
    // Another node of the same file takes its own.
    let mut other = t.component_with("other", &["prog", "--ros-args", "--params-file", path]);
    assert_eq!(*other.param("max_speed", 1.0).unwrap().get(), 7.0);
    assert_eq!(other.param("frame", String::from("base")).unwrap().get(), "map");

    // A component told where its parameters are does not start without them.
    let build = |arguments: &[&str]| {
        Component::builder("robot")
            .domain(t.domain())
            .interfaces(interfaces())
            .arguments(arguments.iter().copied())
            .build()
            .map(|_| ())
    };
    let missing = t.dir.join("missing.yaml");
    let error = build(&["prog", "--ros-args", "--params-file", missing.to_str().unwrap()]).unwrap_err();
    assert!(
        error.to_string().contains("missing.yaml") && error.to_string().contains("cannot read the file"),
        "{error}"
    );
    let broken = t.dir.join("broken.yaml");
    std::fs::write(&broken, "robot:\n  ros__parameters:\n    a: [1, 2\n").unwrap();
    let error = build(&["prog", "--ros-args", "--params-file", broken.to_str().unwrap()]).unwrap_err();
    assert!(error.to_string().contains("line 3: a list or mapping that is never closed"), "{error}");
    // Nothing of a component that did not start is left in the domain.
    assert!(build(&["prog"]).is_ok());
}

#[test]
fn the_parameters_of_a_component_are_those_of_a_ros_2_node() {
    let t = TestDomain::new();
    let mut c = t.component("robot");
    let mut asker = t.component("tool");
    let mut tool = Tool::new(&mut asker, "/robot");
    assert!(!tool.ready(), "a component without parameters offers no parameter services");
    let limits = ParamOptions::new().range(0.0, 2.0).description("how fast");
    let mut speed = c.param_with("max_speed", 1.0, limits).unwrap();
    let mut count = c.param_with("count", 3i64, ParamOptions::new().range(1.0, 5.0)).unwrap();
    let mut frame = c.param_with("frame", String::from("map"), ParamOptions::new().read_only()).unwrap();
    let mut gains = c.param("controller.gains", vec![1.0, 0.5]).unwrap();
    let _deep = c.param("controller.limits.top", 9i64).unwrap();
    assert!(tool.ready());
    // No cycles here: the component answers when it is told to.
    let serve = || c.serve_parameters();

    let all = ["max_speed", "count", "frame", "controller.gains", "nothing"];
    assert_eq!(
        tool.get(&all, &serve),
        [
            Some(ParamValue::Double(1.0)),
            Some(ParamValue::Integer(3)),
            Some(ParamValue::String("map".into())),
            Some(ParamValue::Doubles(vec![1.0, 0.5])),
            None,
        ]
    );
    assert_eq!(tool.get(&[], &serve), []);
    assert_eq!(tool.types(&all, &serve), [3, 2, 4, 8, 0]);
    let described = tool.describe(&["max_speed", "count", "frame", "nothing"], &serve);
    assert_eq!((described[0].type_code, described[0].description.as_str()), (3, "how fast"));
    assert_eq!((described[0].range, described[0].read_only), (Some((0.0, 2.0)), false));
    assert_eq!((described[1].type_code, described[1].range), (2, Some((1.0, 5.0))));
    assert_eq!((described[2].read_only, described[2].range), (true, None));
    assert_eq!((described[3].name.as_str(), described[3].type_code), ("nothing", 0));
    assert_eq!(
        tool.list(&[], 0, &serve),
        (
            ["controller.gains", "controller.limits.top", "count", "frame", "max_speed"].map(String::from).to_vec(),
            ["controller", "controller.limits"].map(String::from).to_vec()
        )
    );
    assert_eq!(tool.list(&[], 1, &serve).0, ["count", "frame", "max_speed"]);
    assert_eq!(tool.list(&["controller"], 1, &serve).0, ["controller.gains"]);
    // Every declaration was told, with the node it belongs to.
    let told = tool.events();
    assert_eq!(told.len(), 5);
    assert!(told.iter().all(|(node, new, changed)| node == "/robot" && new.len() == 1 && changed.is_empty()));
    assert_eq!(told[0].1, [named("max_speed", ParamValue::Double(1.0))]);

    // Changes, each on its own: the ones that fit are made, the others say why not.
    let results = tool.set(
        &[
            ("max_speed", Some(ParamValue::Double(1.5))),
            ("count", Some(ParamValue::Integer(9))),
            ("frame", Some(ParamValue::String("odom".into()))),
            ("nothing", Some(ParamValue::Bool(true))),
            ("count", Some(ParamValue::String("many".into()))),
            ("count", None),
            ("controller.gains", Some(ParamValue::Integers(vec![2, 3]))),
            ("max_speed", Some(ParamValue::Integer(2))),
        ],
        &serve,
    );
    let refused: Vec<&str> = results.iter().map(|r| r.as_ref().err().map_or("", String::as_str)).collect();
    assert_eq!(refused[0], "");
    assert!(refused[1].contains("between 1 and 5"), "{refused:?}");
    assert!(refused[2].contains("read only"), "{refused:?}");
    assert!(refused[3].contains("not declared"), "{refused:?}");
    assert!(refused[4].contains("of type integer, not string"), "{refused:?}");
    assert!(refused[5].contains("cannot be undeclared"), "{refused:?}");
    assert_eq!((refused[6], refused[7]), ("", ""));
    // The component sees them at its next look, and only the ones that were made.
    assert!(speed.updated() && gains.updated() && !count.updated() && !frame.updated());
    assert_eq!((*speed.get(), *count.get(), frame.get().as_str()), (2.0, 3, "map"));
    assert_eq!(*gains.get(), vec![2.0, 3.0]);
    assert!(!speed.updated());
    // One event for the request, with what changed: the last value of each.
    let told = tool.events();
    assert_eq!(told.len(), 1);
    assert_eq!(
        told[0].2,
        [
            named("max_speed", ParamValue::Double(1.5)),
            named("controller.gains", ParamValue::Doubles(vec![2.0, 3.0])),
            named("max_speed", ParamValue::Double(2.0)),
        ]
    );
    // Setting what it already is is done, and is not a change.
    assert_eq!(tool.set(&[("max_speed", Some(ParamValue::Double(2.0)))], &serve), [Ok(())]);
    assert!(!speed.updated());
    assert_eq!(tool.events().len(), 0);

    // All or none.
    let refused = tool
        .set_all(&[("max_speed", Some(ParamValue::Double(0.5))), ("count", Some(ParamValue::Integer(0)))], &serve)
        .unwrap_err();
    assert!(refused.contains("between 1 and 5"), "{refused}");
    assert_eq!((*speed.get(), *count.get()), (2.0, 3), "one of them was refused: none was made");
    let both = [("max_speed", Some(ParamValue::Double(0.5))), ("count", Some(ParamValue::Integer(1)))];
    assert_eq!(tool.set_all(&both, &serve), Ok(()));
    assert_eq!((*speed.get(), *count.get()), (0.5, 1));
    assert!(tool.set_all(&[("nothing", Some(ParamValue::Bool(true)))], &serve).unwrap_err().contains("not declared"));
    assert!(tool.set_all(&[("count", None)], &serve).unwrap_err().contains("cannot be undeclared"));
    assert_eq!(tool.set_all(&[], &serve), Ok(()));

    // A change made from inside is told too.
    speed.set(1.0).unwrap();
    let told = tool.events();
    assert_eq!(told.last().unwrap().2, [named("max_speed", ParamValue::Double(1.0))]);
    assert_eq!(tool.get(&["max_speed"], &serve), [Some(ParamValue::Double(1.0))]);

    // What is not a request is not answered, and the next one is.
    tool.get.call(&[1, 2, 3]).unwrap();
    tool.set.call(&[0, 1, 0, 0, 255, 255, 255, 255]).unwrap();
    assert_eq!(tool.get(&["count"], &serve), [Some(ParamValue::Integer(1))]);
    assert_eq!(tool.set(&[("count", Some(ParamValue::Integer(2)))], &serve), [Ok(())]);

    // Gone with the component.
    drop((speed, count, frame, gains, _deep, c));
    assert!(!tool.ready());
}

#[test]
fn a_change_from_outside_is_applied_between_two_steps_never_inside_one() {
    let t = TestDomain::new();
    let seen = Arc::new(Mutex::new(Vec::<(u64, f64, f64, bool)>::new()));
    let stop = Arc::new(AtomicBool::new(false));
    let runner = {
        let (mut c, seen, stop) = (t.component("robot"), seen.clone(), stop.clone());
        std::thread::spawn(move || {
            let mut speed = c.param("max_speed", 1.0).unwrap();
            c.run(every(5), (), |ctx, _| {
                let news = speed.updated();
                let before = *speed.get();
                // Long enough for a change to be asked for while the step runs.
                std::thread::sleep(Duration::from_millis(3));
                let after = *speed.get();
                seen.lock().unwrap().push((ctx.number(), before, after, news));
                if stop.load(Ordering::SeqCst) {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap()
        })
    };
    let mut asker = t.component("tool");
    let mut tool = Tool::new(&mut asker, "/robot");
    let deadline = Instant::now() + LONG;
    while !tool.ready() {
        assert!(Instant::now() < deadline, "the parameters never appeared");
        std::thread::sleep(Duration::from_millis(1));
    }
    // The cycles of the component answer by themselves.
    for n in 1..=40 {
        let value = 1.0 + f64::from(n);
        assert_eq!(tool.set(&[("max_speed", Some(ParamValue::Double(value)))], &|| {}), [Ok(())]);
        assert_eq!(tool.get(&["max_speed"], &|| {}), [Some(ParamValue::Double(value))]);
    }
    stop.store(true, Ordering::SeqCst);
    let report = runner.join().unwrap();
    let seen = seen.lock().unwrap();
    assert_eq!(report.steps as usize, seen.len());
    // Inside a step the parameter is one value; a change shows at the start of a step,
    // and is news there exactly once.
    let mut previous = 1.0;
    let mut changes = 0;
    for (cycle, before, after, news) in seen.iter() {
        assert_eq!(before, after, "cycle {cycle}: the parameter changed inside a step");
        assert_eq!(*news, *before != previous, "cycle {cycle}: {previous} -> {before}");
        assert!(*before >= previous, "cycle {cycle}: an old value came back");
        changes += usize::from(*news);
        previous = *before;
    }
    assert_eq!(previous, 41.0);
    assert!((1..=40).contains(&changes), "{changes} changes seen");
}

#[test]
fn a_change_from_outside_never_lands_inside_a_step_of_any_activity() {
    let t = TestDomain::new();
    let mut c = t.component("robot");
    let seen = Arc::new(Mutex::new(Vec::<(String, f64, f64)>::new()));
    let stop = Arc::new(AtomicBool::new(false));
    let mut activities = Vec::new();
    for (name, ms) in [("fast", 1), ("slow", 4)] {
        // Each activity reads the parameter with a handle of its own.
        let mut speed = c.param("max_speed", 1.0).unwrap();
        let mut activity = c.activity(name, every(ms)).unwrap();
        let (seen, stop) = (seen.clone(), stop.clone());
        activity
            .step((), move |ctx, _| {
                let before = *speed.get();
                std::thread::sleep(Duration::from_micros(700));
                let after = *speed.get();
                seen.lock().unwrap().push((name.to_string(), before, after));
                if stop.load(Ordering::SeqCst) {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap();
        activities.push(activity);
    }
    let mut asker = t.component("tool");
    let mut tool = Tool::new(&mut asker, "/robot");
    std::thread::scope(|s| {
        let c = &c;
        let run = s.spawn(move || crom::run(&[c], activities, vec![]).map(|r| r.activities));
        let deadline = Instant::now() + LONG;
        while !tool.ready() {
            assert!(Instant::now() < deadline, "the parameters never appeared");
            std::thread::sleep(Duration::from_millis(1));
        }
        for n in 1..=40 {
            let value = 1.0 + f64::from(n);
            assert_eq!(tool.set(&[("max_speed", Some(ParamValue::Double(value)))], &|| {}), [Ok(())]);
            assert_eq!(tool.get(&["max_speed"], &|| {}), [Some(ParamValue::Double(value))]);
        }
        stop.store(true, Ordering::SeqCst);
        run.join().unwrap().unwrap();
    });
    let seen = seen.lock().unwrap();
    for name in ["fast", "slow"] {
        let mut previous = 1.0;
        for (_, before, after) in seen.iter().filter(|(n, _, _)| n == name) {
            assert_eq!(before, after, "{name}: the parameter changed inside a step");
            assert!(*before >= previous, "{name}: an old value came back");
            previous = *before;
        }
        assert_eq!(previous, 41.0, "{name} saw the last value");
    }
}

#[test]
fn an_empty_list_given_from_outside_fits_a_list_of_any_type() {
    let t = TestDomain::new();
    let mut c = t.component_with(
        "robot",
        &["prog", "--ros-args", "-p", "gains:=[]", "-p", "counts:=[]", "-p", "flags:=[]", "-p", "names:=[]"],
    );
    assert!(c.param("gains", vec![1.0, 2.0]).unwrap().get().is_empty());
    assert!(c.param("counts", vec![1i64]).unwrap().get().is_empty());
    assert!(c.param("flags", vec![true]).unwrap().get().is_empty());
    assert!(c.param("names", vec!["a".to_string()]).unwrap().get().is_empty());
    // It is still a list: not a value for a number or a text.
    let mut d = t.component_with("other", &["prog", "--ros-args", "-p", "speed:=[]"]);
    assert!(d.param("speed", 1.0).is_err());
}

#[test]
fn a_component_knows_which_parameters_were_given() {
    let t = TestDomain::new();
    let mut c = t.component_with("robot", &["prog", "--ros-args", "-p", "max_speed:=0.25", "-p", "legacy.radius:=0.3"]);
    // Given, declared or not; a default is not a value that was given.
    assert!(c.param_given("max_speed"));
    assert!(c.param_given("legacy.radius"));
    assert!(!c.param_given("label"));
    let mut speed = c.param("max_speed", 1.0).unwrap();
    let mut label = c.param("label", "Cruising".to_string()).unwrap();
    assert_eq!(*speed.get(), 0.25);
    assert_eq!(label.get(), "Cruising");
    assert!(c.param_given("max_speed"));
    assert!(!c.param_given("label"));
    // Changing a parameter later does not make it one that was given.
    label.set("Fast".to_string()).unwrap();
    assert!(!c.param_given("label"));
    // Another component of the process, another set of values.
    let other = t.component_with("other", &["prog", "--ros-args", "-p", "robot:max_speed:=0.25"]);
    assert!(!other.param_given("max_speed"));
    assert!(!c.param_given(""));
}

#[test]
fn without_the_interfaces_parameters_still_work_inside_the_component() {
    let t = TestDomain::new();
    let mut c = Component::builder("bare")
        .domain(t.domain())
        .interfaces(MemorySource::new())
        .arguments(["prog", "--ros-args", "-p", "max_speed:=0.25"])
        .build()
        .unwrap();
    let mut speed = c.param_with("max_speed", 1.0, ParamOptions::new().range(0.0, 2.0)).unwrap();
    assert_eq!(*speed.get(), 0.25);
    speed.set(2.0).unwrap();
    assert!(speed.set(3.0).is_err());
    c.serve_parameters();
    let report = c.run(every(1).max_cycles(3), (), |_, _| Ok(())).unwrap();
    assert_eq!((report.steps, *speed.get()), (3, 2.0));
    // Nothing of it is on record: no services, no topic.
    let records = crom_core::endpoint::scan(&t.domain().endpoints_dir()).unwrap();
    assert!(records.is_empty(), "{records:?}");
}

// What the parameter services of `node` take in shared memory, in bytes: their answers
// (the requests are written, and paid for, by the clients).
fn parameter_memory(dir: &std::path::Path, node: &str) -> u64 {
    let prefix = format!("%2F{node}%2F");
    std::fs::read_dir(dir)
        .unwrap()
        .filter_map(Result::ok)
        .filter(|e| {
            let name = e.file_name().to_string_lossy().into_owned();
            name.starts_with(&prefix) && name.contains("_crom_reply")
        })
        // What is really taken: the pages written, not the length of the files.
        .map(|e| std::os::unix::fs::MetadataExt::blocks(&e.metadata().unwrap()) * 512)
        .sum()
}

#[test]
fn long_answers_of_the_parameters_grow_their_room_and_small_ones_take_little() {
    let t = TestDomain::new();
    let mut c = t.component("big");
    let mut asker = t.component("tool");
    let mut tool = Tool::new(&mut asker, "/big");
    // Many parameters with long names and descriptions, and a long text.
    let names: Vec<String> = (0..300).map(|i| format!("group_{}.a_rather_long_parameter_name_{i}", i % 7)).collect();
    let mut params: Vec<_> = names
        .iter()
        .map(|name| {
            c.param_with(name, 1i64, ParamOptions::new().description(&"what it is for, said at length ".repeat(4)))
                .unwrap()
        })
        .collect();
    let long = "x".repeat(20_000);
    let mut text = c.param("text", long.clone()).unwrap();
    assert!(tool.ready());
    // Small until something long is asked: a few hundred kilobytes for every service.
    let before = parameter_memory(&t.dir, "big");
    assert!(before < 2 * 1024 * 1024, "{before} bytes before anything long was asked");
    let serve = || c.serve_parameters();

    // Every answer comes whole, however long.
    let (listed, _) = tool.list(&[], 0, &serve);
    assert_eq!(listed.len(), 301);
    let refs: Vec<&str> = names.iter().map(String::as_str).collect();
    let described = tool.describe(&refs, &serve);
    assert_eq!(described.len(), 300);
    assert!(described.iter().all(|d| d.description.starts_with("what it is for")));
    assert_eq!(tool.get(&["text"], &serve), [Some(ParamValue::String(long.clone()))]);
    // And so does the change of a long one, told on /parameter_events.
    tool.events();
    let other = "y".repeat(30_000);
    assert_eq!(tool.set(&[("text", Some(ParamValue::String(other.clone())))], &serve), [Ok(())]);
    let told = tool.events();
    assert!(
        told.iter().any(|(_, _, changed)| changed == &[named("text", ParamValue::String(other.clone()))]),
        "{}",
        told.len()
    );
    // Only what grew takes more.
    let after = parameter_memory(&t.dir, "big");
    assert!(after < 8 * 1024 * 1024, "{after} bytes after the long answers");
    assert_eq!(text.get(), &other);
    params.clear();
}

#[test]
fn a_required_parameter_must_be_given_from_outside() {
    let t = TestDomain::new();
    // Nothing given: the component cannot have it, and says how to give it.
    let mut alone = t.component("alone");
    let refused = alone.param_required::<f64>("max_speed").err().map(reason).unwrap_or_default();
    assert!(refused.contains("max_speed") && refused.contains("-p max_speed:=<value>"), "{refused}");
    // Given on the command line: its value, of the type asked.
    let mut given = t.component_with("given", &["--ros-args", "-p", "max_speed:=2.5"]);
    let mut speed = given.param_required::<f64>("max_speed").unwrap();
    assert_eq!(*speed.get(), 2.5);
    // Given but of another type: refused as any value that does not fit.
    let mut wrong = t.component_with("wrong", &["--ros-args", "-p", "max_speed:=fast"]);
    assert!(wrong.param_required::<f64>("max_speed").is_err());
    // With options, through param_with: the limits hold for what is given too.
    let mut limited = t.component_with("limited", &["--ros-args", "-p", "gain:=20.0"]);
    let options = crom::ParamOptions::new().range(0.0, 10.0).required();
    assert!(limited.param_with("gain", 0.0, options).is_err());
}

#[test]
fn what_crom_check_asks_of_a_value_and_a_file() {
    use crom::param::{file_node_names, file_nodes, file_parameters, refusal};
    let number = ParamValue::Double(1.0);
    assert_eq!(refusal("max_speed", &number, Some((0.0, 5.0)), "2.0"), None);
    assert!(refusal("max_speed", &number, Some((0.0, 5.0)), "7.0").unwrap().contains("between 0 and 5"));
    assert!(refusal("max_speed", &number, None, "fast").unwrap().contains("of type double"));
    // A whole number fits a double; a double does not fit a whole number.
    assert_eq!(refusal("max_speed", &number, None, "3"), None);
    assert!(refusal("count", &ParamValue::Integer(1), None, "2.5").is_some());
    let file =
        "/controller:\n  ros__parameters:\n    max_speed: 2.0\n/**:\n  ros__parameters:\n    use_sim_time: true\n";
    assert_eq!(file_nodes(file).unwrap(), ["/controller", "/**"]);
    assert!(file_node_names("/**", "/anything") && file_node_names("/controller", "/controller"));
    assert!(!file_node_names("/controler", "/controller"));
    assert_eq!(
        file_parameters(file, "/controller").unwrap(),
        [("max_speed".to_string(), "2.0".to_string()), ("use_sim_time".to_string(), "true".to_string())]
    );
}

#[test]
fn the_whole_configuration_of_a_component_can_be_read() {
    let t = TestDomain::new();
    let mut c = t.component("robot");
    assert!(c.param_names().is_empty());
    assert!(reason(c.param_declared("max_speed").unwrap_err()).contains("not declared"));
    let mut speed = c.param("max_speed", 1.0).unwrap();
    let _frame = c.param_with("frame", String::from("map"), ParamOptions::new().read_only()).unwrap();
    let _gains = c.param("controller.gains", vec![1.0, 0.5]).unwrap();
    let _names = c.param("names", vec![String::from("a"), String::from("b")]).unwrap();
    // In order, whatever the order they were declared in.
    assert_eq!(c.param_names(), ["controller.gains", "frame", "max_speed", "names"]);
    let values: Vec<ParamValue> =
        c.param_names().iter().map(|name| c.param_declared(name).unwrap().get().clone()).collect();
    assert_eq!(
        values,
        [
            ParamValue::Doubles(vec![1.0, 0.5]),
            ParamValue::String("map".into()),
            ParamValue::Double(1.0),
            ParamValue::Strings(vec!["a".into(), "b".into()]),
        ]
    );
    // A handle of any type follows the parameter like the one that declared it.
    let mut any = c.param_declared("max_speed").unwrap();
    speed.set(1.5).unwrap();
    assert!(any.updated());
    assert_eq!(*any.get(), ParamValue::Double(1.5));
    // And changes it under the same rules.
    any.set(ParamValue::Double(0.5)).unwrap();
    assert_eq!(*speed.get(), 0.5);
    assert!(reason(any.set(ParamValue::String("fast".into())).unwrap_err()).contains("of type double"));
    assert!(c.param_declared("frame").unwrap().set(ParamValue::String("odom".into())).is_err());
    assert!(c.param_declared("").is_err());
}

#[test]
fn frozen_parameters_do_not_change_from_inside_or_outside() {
    let t = TestDomain::new();
    let mut c = t.component("robot");
    let mut asker = t.component("tool");
    let mut tool = Tool::new(&mut asker, "/robot");
    let mut speed = c.param("max_speed", 1.0).unwrap();
    let mut count = c.param("count", 3i64).unwrap();
    assert!(!c.parameters_frozen());
    // Unfreezing what is not frozen is nothing.
    c.unfreeze_parameters();
    speed.set(1.25).unwrap();

    c.freeze_parameters("the configuration is signed");
    assert!(c.parameters_frozen());
    let why = reason(speed.set(2.0).unwrap_err());
    assert_eq!(why, "parameter 'max_speed' cannot be changed: the configuration is signed");
    let results = tool.set(
        &[
            ("max_speed", Some(ParamValue::Double(1.5))),
            ("count", Some(ParamValue::Integer(4))),
            // The same value is a change asked for all the same.
            ("count", Some(ParamValue::Integer(3))),
            ("nothing", Some(ParamValue::Bool(true))),
        ],
        &|| c.serve_parameters(),
    );
    for result in &results[..3] {
        assert!(result.as_ref().unwrap_err().contains("the configuration is signed"), "{results:?}");
    }
    assert!(results[3].as_ref().unwrap_err().contains("the configuration is signed"), "{results:?}");
    let atomic = tool
        .set_all(&[("max_speed", Some(ParamValue::Double(1.5))), ("count", Some(ParamValue::Integer(4)))], &|| {
            c.serve_parameters()
        });
    assert!(atomic.unwrap_err().contains("'max_speed' cannot be changed: the configuration is signed"));
    assert_eq!((*speed.get(), *count.get()), (1.25, 3));
    assert!(!speed.updated() && !count.updated());
    // They are still read, and new ones are declared.
    assert_eq!(
        tool.get(&["max_speed", "count"], &|| c.serve_parameters()),
        [Some(ParamValue::Double(1.25)), Some(ParamValue::Integer(3))]
    );
    let mut late = c.param("late", true).unwrap();
    assert!(late.set(false).is_err());
    // Frozen again, the last reason is the one said.
    c.freeze_parameters("moving");
    assert!(reason(speed.set(2.0).unwrap_err()).ends_with(": moving"));

    c.unfreeze_parameters();
    assert!(!c.parameters_frozen());
    speed.set(2.0).unwrap();
    let results = tool.set(&[("count", Some(ParamValue::Integer(4)))], &|| c.serve_parameters());
    assert_eq!(results, [Ok(())]);
    assert_eq!((*speed.get(), *count.get(), *late.get()), (2.0, 4, true));
}

// Whoever is told a change is done reads the new value at once, from any thread: the count of
// changes moves before the answer is given (a TypeScript test saw the old value, 1 in 30
// runs under load, 2026-12-25).
#[test]
fn a_change_told_done_is_read_at_once() {
    let t = TestDomain::new();
    let mut c = t.component("robot_done");
    let mut watched = c.param("max_speed", 1.0).unwrap();
    let stop = Arc::new(AtomicBool::new(false));
    let runner = {
        let stop = stop.clone();
        std::thread::spawn(move || {
            let _speed = c.param("max_speed", 1.0).unwrap();
            c.run(every(1), (), |ctx, _| {
                if stop.load(Ordering::SeqCst) {
                    ctx.stop();
                }
                Ok(())
            })
            .unwrap()
        })
    };
    let mut asker = t.component("tool_done");
    let mut tool = Tool::new(&mut asker, "/robot_done");
    let deadline = Instant::now() + LONG;
    while !tool.ready() {
        assert!(Instant::now() < deadline, "the parameters never appeared");
        std::thread::sleep(Duration::from_millis(1));
    }
    for n in 1..=200 {
        let value = 1.0 + f64::from(n);
        if n % 2 == 0 {
            assert_eq!(tool.set(&[("max_speed", Some(ParamValue::Double(value)))], &|| {}), [Ok(())]);
        } else {
            assert_eq!(tool.set_all(&[("max_speed", Some(ParamValue::Double(value)))], &|| {}), Ok(()));
        }
        assert_eq!(*watched.get(), value, "change {n}: told done, read before");
    }
    stop.store(true, Ordering::SeqCst);
    runner.join().unwrap();
}

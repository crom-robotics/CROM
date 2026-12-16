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

//! Parameters and memory before anything runs (D-102).

use crom::ParamValue;
use crom_cli::check::resources::{memory, parameters, size_text, ProcessFacts, Resources};
use crom_cli::check::{read, Component, Cycle, Declared, Finding, Level, Port};
use crom_cli::deploy::system::{size_bytes, System};
use std::path::PathBuf;
use std::time::Duration;

struct Dir(PathBuf);

impl Dir {
    fn new(name: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("crom-resources-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        Dir(dir)
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn texts(f: &[Finding], level: Level) -> Vec<String> {
    f.iter().filter(|f| f.level == level).map(|f| f.text.clone()).collect()
}

fn declared(value: ParamValue) -> Declared {
    Declared { value: Some(value), range: None, read_only: false, required: false }
}

// A controller with max_speed (0 to 5), a required robot_radius and a name, in process p.
fn controller() -> Component {
    let mut c = Component {
        fqn: "/controller".into(),
        from: "process p".into(),
        machine: Some("robot".into()),
        ..Component::default()
    };
    c.params.insert("max_speed".into(), Declared { range: Some((0.0, 5.0)), ..declared(ParamValue::Double(1.0)) });
    c.params.insert("robot_radius".into(), Declared { required: true, ..declared(ParamValue::Double(0.0)) });
    c.params.insert("frame".into(), declared(ParamValue::String("base".into())));
    c
}

fn with_run(dir: &Dir, run: &str) -> Resources {
    let mut r = Resources { root: dir.0.clone(), ..Resources::default() };
    r.processes.insert(("robot".into(), "p".into()), ProcessFacts { run: run.into(), memory: None });
    r
}

#[test]
fn what_a_command_line_and_its_files_give_is_judged_as_the_component_would() {
    let d = Dir::new("given");
    std::fs::write(
        d.0.join("nav.yaml"),
        "/controller:\n  ros__parameters:\n    max_speed: 7.0\n    max_sped: 2.0\n/controler:\n  ros__parameters:\n    \
         frame: odom\n/**:\n  ros__parameters:\n    use_sim_time: true\n",
    )
    .unwrap();
    let r = with_run(&d, "prog --ros-args --params-file nav.yaml -p robot_radius:=0.3 -p frame:=\"map frame\"");
    let f = parameters(&[controller()], &r);
    let errors = texts(&f, Level::Error);
    let warnings = texts(&f, Level::Warning);
    // Out of range, with where it was given.
    assert!(
        errors.iter().any(|t| t.starts_with("/controller: parameter 'max_speed' must be between 0 and 5: 7 is not")
            && t.contains("nav.yaml")),
        "{errors:#?}"
    );
    // A mistake in a name: said, with the one meant.
    assert!(
        warnings.iter().any(|t| t.contains("max_sped is given to /controller") && t.contains("(max_speed?)")),
        "{warnings:#?}"
    );
    // A node of the file that is none of the process.
    assert!(
        warnings.iter().any(|t| t.contains("gives parameters to /controler") && t.contains("(/controller?)")),
        "{warnings:#?}"
    );
    // The required one was given; use_sim_time (/**) is not a mistake; quotes are a shell's.
    assert!(
        !errors.iter().any(|t| t.contains("robot_radius")) && !warnings.iter().any(|t| t.contains("use_sim_time")),
        "{f:#?}"
    );
    assert_eq!(errors.len(), 1, "{errors:#?}");
}

#[test]
fn a_required_parameter_nobody_gives_and_a_value_of_another_type_are_errors() {
    let d = Dir::new("required");
    let f = parameters(&[controller()], &with_run(&d, "prog --ros-args -p max_speed:=fast -p controller:frame:=x"));
    let errors = texts(&f, Level::Error);
    assert!(
        errors
            .iter()
            .any(|t| t.contains("/controller needs parameter robot_radius: give it with -p robot_radius:=<value>")),
        "{errors:#?}"
    );
    assert!(
        errors.iter().any(|t| t.contains("'max_speed' is of type double, not string") && t.contains("given in -p")),
        "{errors:#?}"
    );
    // For another node: not this one's.
    let f = parameters(&[controller()], &with_run(&d, "prog --ros-args -p robot_radius:=1 -p controler:frame:=x"));
    let warnings = texts(&f, Level::Warning);
    assert!(
        warnings.iter().any(|t| t.contains("-p controler:frame is for controler") && t.contains("(controller?)")),
        "{warnings:#?}"
    );
    // A file that is not there.
    let f = parameters(&[controller()], &with_run(&d, "prog --ros-args --params-file missing.yaml -p robot_radius:=1"));
    assert!(
        texts(&f, Level::Error).iter().any(|t| t.contains("cannot read its parameter file missing.yaml")),
        "{f:#?}"
    );
    // Later wins: the last value given is the one judged.
    let f = parameters(
        &[controller()],
        &with_run(&d, "prog --ros-args -p robot_radius:=1 -p max_speed:=9 -p max_speed:=2"),
    );
    assert!(texts(&f, Level::Error).is_empty(), "{f:#?}");
}

#[test]
fn a_description_says_parameters_with_their_limits_and_memory() {
    let text =
        "crom__describe:\n  version: 1\n/c:\n  crom:\n    outputs:\n      /scan:\n        type: t/msg/T\n        \
                bytes: 4096\n        bytes_most: 8192\n    memory:\n      bytes: 9000\n      bytes_most: 20000\n    \
                parameters:\n      gain:\n        range: [0.0, 10.0]\n      radius:\n        required: true\n  \
                ros__parameters:\n    gain: 2.0\n    radius: 0.0\n    names: [a, b]\n";
    let c = &read(text, "d.yaml").unwrap()[0];
    assert_eq!(c.memory, Some((9000, Some(20000))));
    let scan = &c.ports["outputs"]["/scan"];
    assert_eq!((scan.bytes, scan.bytes_most, scan.bytes_realtime), (Some(4096), Some(8192), None));
    assert_eq!(c.params["gain"].range, Some((0.0, 10.0)));
    assert_eq!(c.params["gain"].value, Some(ParamValue::Double(2.0)));
    assert!(c.params["radius"].required);
    assert_eq!(c.params["names"].value, Some(ParamValue::Strings(vec!["a".into(), "b".into()])));
}

fn sized(fqn: &str, process: &str, now: u64, most: Option<u64>) -> Component {
    Component {
        fqn: fqn.into(),
        from: format!("process {process}"),
        machine: Some("robot".into()),
        memory: Some((now, most)),
        ..Component::default()
    }
}

#[test]
fn memory_is_judged_by_process_and_by_machine() {
    let mib = 1u64 << 20;
    let mut camera = sized("/camera", "camera", 100 * mib, Some(300 * mib));
    camera.ports.entry("outputs".into()).or_default().insert(
        "/image".into(),
        Port { ros_type: "t/msg/I".into(), bytes: Some(100 * mib), bytes_most: Some(300 * mib), ..Port::default() },
    );
    let nav = sized("/nav", "nav", 10 * mib, None);
    let mut r = Resources::default();
    r.processes.insert(("robot".into(), "camera".into()), ProcessFacts { run: String::new(), memory: Some(256 * mib) });
    r.processes.insert(("robot".into(), "nav".into()), ProcessFacts { run: String::new(), memory: Some(512 * mib) });
    r.shm.insert("robot".into(), 360 * mib);
    let f = memory(&[camera.clone(), nav.clone()], &r);
    let errors = texts(&f, Level::Error);
    let warnings = texts(&f, Level::Warning);
    assert!(
        errors
            .iter()
            .any(|t| t.contains("process camera of robot: its slots take 300 MiB") && t.contains("memory of 256 MiB")),
        "{errors:#?}"
    );
    assert!(
        warnings.iter().any(|t| t.contains("process nav of robot") && t.contains("grow with nothing that bounds them")),
        "{warnings:#?}"
    );
    // 310 of 360: over 80 %.
    assert!(
        warnings.iter().any(|t| t
            == "memory of robot: 310 MiB+ of 360 MiB of /dev/shm (86%) (if it cannot seal its memory: crom doctor); \
                largest: /image 300 MiB: little room left"),
        "{warnings:#?}"
    );
    // A small /dev/shm (a container's 64 MiB): it does not fit.
    r.shm.insert("robot".into(), 64 * mib);
    let errors = texts(&memory(&[camera.clone(), nav.clone()], &r), Level::Error);
    assert!(
        errors
            .iter()
            .any(|t| t.contains("of 64 MiB of /dev/shm") && t.contains("does not fit") && t.contains("/image 300 MiB")),
        "{errors:#?}"
    );
    // Room enough: a note with the largest.
    r.shm.insert("robot".into(), 4096 * mib);
    let notes = texts(&memory(&[camera.clone()], &r), Level::Note);
    assert!(
        notes.iter().any(|t| t
            == "memory of robot: 300 MiB of 4.0 GiB of /dev/shm (7%) (if it cannot seal its memory: crom doctor); \
                largest: /image 300 MiB"),
        "{notes:#?}"
    );
    // A machine that seals (D-113): in the memory of its processes, not in /dev/shm, even a small one.
    r.shm.insert("robot".into(), 64 * mib);
    r.sealed.insert("robot".into(), true);
    let f = memory(&[camera], &r);
    assert!(texts(&f, Level::Error).iter().all(|t| !t.contains("/dev/shm")), "{f:#?}");
    assert!(
        texts(&f, Level::Note).iter().any(|t| t
            == "memory of robot: 300 MiB in the memory of its processes (sealed, not in /dev/shm); largest: /image 300 MiB"),
        "{f:#?}"
    );
}

#[test]
fn an_output_of_a_real_time_activity_that_cannot_be_fixed_is_said_before() {
    let mut c = sized("/ctrl", "p", 4096, None);
    c.cycles.push(Cycle {
        name: Some("rt".into()),
        period: Duration::from_millis(10),
        deadline: Duration::from_millis(10),
        realtime: true,
        owns: vec!["output /cmd".into(), "output /pose".into()],
        ..Cycle::default()
    });
    let outputs = c.ports.entry("outputs".into()).or_default();
    outputs.insert("/cmd".into(), Port { ros_type: "t/msg/S".into(), bytes: Some(4096), ..Port::default() });
    outputs.insert(
        "/pose".into(),
        Port { ros_type: "t/msg/P".into(), bytes: Some(4096), bytes_realtime: Some(8192), ..Port::default() },
    );
    let errors = texts(&memory(&[c], &Resources::default()), Level::Error);
    assert_eq!(
        errors,
        ["/ctrl:rt writes /cmd in real time, and its type has no largest size: declare its capacity (Options::capacity), \
          or make it fixed"]
    );
}

#[test]
fn sizes_read_and_written() {
    assert_eq!(size_bytes("512M"), Some(512 << 20));
    assert_eq!(size_bytes("2G"), Some(2 << 30));
    assert_eq!(size_bytes("4096"), Some(4096));
    for bad in ["", "0", "1X", "M", "-1M"] {
        assert_eq!(size_bytes(bad), None, "{bad}");
    }
    assert_eq!(size_text(412 << 20), "412 MiB");
    assert_eq!(size_text(2 << 30), "2.0 GiB");
    // The file says the /dev/shm of a machine.
    let base = "system: a\nmachines:\n  robot:\n    ssh: h\n    shm: 1G\n    processes:\n      p:\n        run: x\n";
    assert_eq!(System::parse(base).unwrap().machines[0].shm, Some(1 << 30));
    assert!(System::parse(&base.replace("shm: 1G", "shm: big")).is_err());
}

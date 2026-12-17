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

//! The `crom` command.

use crom::{Component, Domain};
use crom_cli::{
    monitor, node_list, parse, topic_echo, topic_hz, topic_info, topic_list, Command, GraphMode, TraceAction, View,
    USAGE,
};
use crom_idl::{Registry, ShareDirs};
use std::io::Write;
use std::time::Duration;

fn run() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    // What the shells ask while one types: never an error, at worst nothing.
    if args.first().map(String::as_str) == Some("__complete") {
        print!("{}", crom_cli::complete::run(&args[1..]));
        return Ok(());
    }
    if args.first().map(String::as_str) == Some("completion") {
        let script = match &args[1..] {
            [shell] => crom_cli::complete::script(shell),
            _ => None,
        };
        print!("{}", script.ok_or("completion: say the shell: crom completion bash, zsh or fish")?);
        return Ok(());
    }
    // Not a command of crom: an extension, if there is one (D-107).
    if let Some(path) = args.first().and_then(|name| crom_cli::extension::find(name)) {
        return Err(crom_cli::extension::run(&path, &args[1..]));
    }
    // `--json` on the commands that look at the system (D-107; `ps` and `top` take their own).
    let json = args.iter().any(|a| a == "--json") && takes_json(&args)?;
    let args: Vec<String> = if json { args.into_iter().filter(|a| a != "--json").collect() } else { args };
    let command = parse(&args)?;
    if command == Command::Help {
        print!("{USAGE}{}", crom_cli::extension::help());
        return Ok(());
    }
    // Deploying reads files and talks to machines: no domain here.
    if let Command::Deploy(request) = &command {
        return crom_cli::deploy::run(request, &mut std::io::stdout());
    }
    // Checking reads files and runs processes on their own; --live looks at the domain.
    if let (true, Command::Check(request)) = (json, &command) {
        let (answer, errors) = crom_cli::views::check(request)?;
        print!("{}", answer.line());
        return if errors == 0 { Ok(()) } else { Err("check: the system does not fit together".to_string()) };
    }
    if let Command::Check(request) = &command {
        let domain = if request.live { Some(Domain::from_env().map_err(|e| e.to_string())?) } else { None };
        let (text, errors) = crom_cli::check::run(request, domain.as_ref())?;
        print!("{text}");
        return if errors == 0 { Ok(()) } else { Err("check: the system does not fit together".to_string()) };
    }
    // A terminal that sees a robot: of this computer, no domain of its own (D-97).
    match &command {
        Command::Shell(machine) => std::process::exit(crom_cli::shell::shell(machine.as_deref())?),
        Command::Run(machine, args) => std::process::exit(crom_cli::shell::run(machine.as_deref(), args)?),
        Command::Env(machine) => {
            let vars = crom_cli::shell::variables(&crom_cli::shell::reach(machine.as_deref())?)?;
            print!("{}", crom_cli::shell::env_text(&vars));
            return Ok(());
        }
        _ => {}
    }
    // Security is of the user, not of a domain; its status says what the domain's cromd does.
    if let Command::Security(request) = &command {
        let domain = Domain::from_env().ok();
        print!("{}", crom_cli::security::run(request, domain.as_ref())?);
        return Ok(());
    }
    let domain = Domain::from_env().map_err(|e| e.to_string())?;
    // What looks outside goes through cromd: started if missing and kept while it is used
    // (D-95), so that watching a robot needs nothing but the command.
    let _using = crom_cli::observe::looks_outside(&command).then(|| {
        crom_cli::observe::observe(&domain, std::time::Duration::from_secs(5));
        crom_cli::observe::Using::new(&domain)
    });
    // Subcommands that read data join the domain under a name of their own.
    let component = || {
        Component::builder(&format!("crom_cli_{}", std::process::id()))
            .domain(domain.clone())
            // What ROS 2 nodes and other machines publish comes through cromd: started if
            // it is not there, as for any component (CROM_AUTOSTART=0 still says no).
            .autostart(true)
            .build()
            .map_err(|e| e.to_string())
    };
    if json {
        let answer = match &command {
            Command::TopicList { .. } => crom_cli::views::topic_list(&domain)?,
            Command::TopicInfo { topic } => crom_cli::views::topic_info(&domain, topic)?,
            Command::Graph { .. } => crom_cli::views::graph(&View::take_all(&domain)?),
            Command::Clock => crom_cli::views::clock(&domain)?,
            Command::LifecycleList => crom_cli::views::lifecycle_list(&View::take(&domain)?),
            Command::LifecycleGet { node } => {
                let node = crom_core::names::resolve("/", "crom", node).map_err(|e| e.to_string())?;
                crom_cli::views::lifecycle_get(&View::take(&domain)?, &node)?
            }
            Command::Param { action, timeout } => {
                crom_cli::param::run_json(&mut component()?, &View::take(&domain)?, action, *timeout)?
            }
            Command::Mode(crom_cli::mode::Request::Show { machine }) => {
                crom_cli::views::modes(&domain, machine.as_deref(), false)?
            }
            Command::Mode(crom_cli::mode::Request::Log { machine, .. }) => {
                crom_cli::views::modes(&domain, machine.as_deref(), true)?
            }
            Command::Blackbox(request) => crom_cli::blackbox::json(request, &domain)?,
            _ => return Err("--json is not offered by this command".into()),
        };
        print!("{}", answer.line());
        return Ok(());
    }
    match command {
        Command::Help
        | Command::Deploy(_)
        | Command::Security(_)
        | Command::Check(_)
        | Command::Shell(_)
        | Command::Env(_)
        | Command::Run(..) => {}
        Command::Daemon(request) => print!("{}", crom_cli::daemon::run(&request, &domain)?),
        Command::Schedule(request) => print!("{}", crom_cli::check::schedule::run(&request, &domain)?),
        Command::Mode(request) => print!("{}", crom_cli::mode::run(&request, &domain)?),
        Command::Fault(request) => print!("{}", crom_cli::fault::run(&request, &domain)?),
        Command::Blackbox(request) => print!("{}", crom_cli::blackbox::run(&request, &domain)?),
        Command::Seal(request) => print!("{}", crom_cli::seal::run(&request, &domain)?),
        Command::Restart(request) => print!("{}", crom_cli::restart::run(&request, &domain)?),
        Command::Sbom(request) => print!("{}", crom_cli::sbom::run(&request)?),
        Command::Ps { json } => {
            let view = View::take_all(&domain)?;
            if !json {
                // A sealed domain says so first: what runs is what was verified, or not all.
                if let Some(line) = crom_cli::seal::ps_line(&domain) {
                    print!("{line}");
                }
                // And the mode it is in, when it has modes (D-105).
                if let Some(line) = crom_cli::mode::ps_line(&domain) {
                    print!("{line}");
                }
                // And the restarts, when the daemon looks after some (D-112).
                if let Some(line) = crom_cli::restart::ps_line(&domain) {
                    print!("{line}");
                }
            }
            print!("{}", if json { monitor::ps_json(&view) } else { monitor::ps(&view) });
        }
        Command::Top { once, period, json } => {
            let mut before = View::take_all(&domain)?;
            loop {
                std::thread::sleep(period);
                let now = View::take_all(&domain)?;
                let text =
                    if json { monitor::top_json(Some(&before), &now) } else { monitor::top(Some(&before), &now) };
                if once || json {
                    print!("{text}");
                } else {
                    // Clear the screen and start at the top, like `top`.
                    print!("\x1b[2J\x1b[H{text}");
                }
                let _ = std::io::stdout().flush();
                if once {
                    break;
                }
                before = now;
            }
        }
        Command::Graph { mode, all } => {
            use std::io::IsTerminal;
            let terminal = std::io::stdout().is_terminal();
            match mode {
                GraphMode::Live if terminal => crom_cli::livegraph::run(&domain, all)?,
                GraphMode::Live | GraphMode::Table => print!("{}", monitor::graph(&View::take_all(&domain)?, false)),
                GraphMode::Dot => print!("{}", monitor::graph(&View::take_all(&domain)?, true)),
                GraphMode::Once => {
                    // Rates need two looks.
                    let before = View::take_all(&domain)?;
                    std::thread::sleep(Duration::from_millis(500));
                    let colors = terminal && std::env::var_os("NO_COLOR").is_none();
                    print!("{}", crom_cli::livegraph::picture(Some(&before), &View::take_all(&domain)?, all, colors));
                }
            }
        }
        Command::Remap { node, machine, rules, when_ready, timeout, reset } => {
            match (&node, rules.is_empty() && !reset) {
                (Some(n), false) => {
                    let n = crom_cli::on_machine(n, machine.as_deref())?;
                    print!("{}", crom_cli::remap_run(&domain, &n, &rules, when_ready, timeout, reset)?)
                }
                _ => print!("{}", crom_cli::remap_list(&domain, node.as_deref(), machine.as_deref())?),
            }
        }
        Command::Why { topic } => {
            let topic = crom_core::names::resolve("/", "crom", &topic).map_err(|e| e.to_string())?;
            print!("{}", monitor::why(&View::take_all(&domain)?, &topic));
        }
        Command::ServiceList { with_types } => print!("{}", monitor::service_list(&View::take(&domain)?, with_types)),
        Command::ActionList { with_types } => print!("{}", monitor::action_list(&View::take(&domain)?, with_types)),
        Command::GenerateCpp { out, types, all } => {
            let dirs = ShareDirs::from_env();
            let installed = crom_cli::installed_types(&dirs);
            let done = crom_cli::generate_cpp(dirs, &installed, std::path::Path::new(&out), &types, all, |why| {
                eprintln!("crom: skipped {why}")
            })?;
            print!("{done}");
        }
        Command::GeneratePackage { out, package, quiet } => {
            let dirs = ShareDirs::from_env();
            let installed = crom_cli::installed_interfaces(&dirs);
            let depends =
                crom_cli::generate_cpp_package(dirs, &installed, std::path::Path::new(&out), &package, |why| {
                    if !quiet {
                        eprintln!("crom: skipped {why}");
                    }
                })?;
            println!("{}", depends.join(" "));
        }
        Command::GenerateAda { out, types, all } => {
            let dirs = ShareDirs::from_env();
            let installed = crom_cli::installed_types(&dirs);
            let done = crom_cli::generate_ada(dirs, &installed, std::path::Path::new(&out), &types, all, |why| {
                eprintln!("crom: skipped {why}")
            })?;
            print!("{done}");
        }
        Command::Trace { action, seconds, file, machine } => {
            use crom_cli::trace;
            let recording = matches!(action, TraceAction::Record { .. });
            let (mut recs, lost) = match &file {
                Some(path) => {
                    let text = std::fs::read_to_string(path).map_err(|e| format!("cannot read {path}: {e}"))?;
                    (trace::from_yaets(&text)?, 0)
                }
                // Recording follows the system; the rest look at what it kept. Another machine
                // is read there by its daemon (D-95).
                None => {
                    let follow =
                        Duration::from_secs_f64(if recording { seconds.unwrap_or(5.0) } else { 0.0 }.min(86_400.0));
                    match &machine {
                        Some(m) => crom::remote::trace(&domain, m, follow)?,
                        None => trace::collect(&domain, follow, None)?,
                    }
                }
            };
            if let (Some(seconds), false) = (seconds, recording) {
                trace::keep_last(&mut recs, seconds);
            }
            if lost > 0 {
                eprintln!("crom: {lost} spans were overwritten before they could be read");
            }
            match action {
                TraceAction::Stats { json: false } => print!("{}", trace::stats(&recs)),
                TraceAction::Stats { json: true } => print!("{}", trace::stats_json(&recs)),
                TraceAction::Gantt { width } => print!("{}", trace::gantt(&recs, width)),
                TraceAction::Hist { name, elapsed } => print!("{}", trace::hist(&recs, &name, elapsed)?),
                TraceAction::Record { out, perfetto } => {
                    let text = if perfetto { trace::to_perfetto(&recs) } else { trace::to_yaets(&recs) };
                    std::fs::write(&out, text).map_err(|e| format!("cannot write {out}: {e}"))?;
                    println!("{} spans written to {out}", recs.len());
                }
            }
        }
        Command::Param { action, timeout } => {
            let view = View::take(&domain)?;
            print!("{}", crom_cli::param::run(&mut component()?, &view, &action, timeout)?);
        }
        Command::Clock => print!("{}", crom_cli::clock_report(&domain)?),
        Command::ClockPin(pin) => print!("{}", crom_cli::clock_pin(&domain, pin.as_deref())?),
        Command::BagInfo { file } => print!("{}", crom_cli::bag::info(&file)?.report(&file)),
        Command::BagRecord { out, topics, all, duration } => {
            use crom_cli::bag;
            let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_nanos());
            let out = out.unwrap_or_else(|| bag::default_name(u64::try_from(now).unwrap_or(0)));
            // Ctrl-C ends the recording in order: the file is closed.
            crom::shutdown::install().map_err(|e| e.to_string())?;
            let mut registry = Registry::new(ShareDirs::from_env());
            let options = bag::RecordOptions { out, topics, all, duration };
            println!("Recording to {} (Ctrl-C to stop)", options.out);
            let done = bag::record(&mut component()?, &mut registry, &options, &crom::shutdown::requested, |line| {
                println!("{line}");
            })?;
            print!("{}", done.report());
        }
        Command::BagPlay(options) => {
            crom::shutdown::install().map_err(|e| e.to_string())?;
            let done = crom_cli::bag::play(&mut component()?, &options, &crom::shutdown::requested, |line| {
                println!("{line}");
            })?;
            println!("{} messages of {} topics played", done.messages, done.topics);
        }
        Command::LifecycleList => print!("{}", monitor::lifecycle_list(&View::take(&domain)?)),
        Command::LifecycleGet { node } => {
            let node = crom_core::names::resolve("/", "crom", &node).map_err(|e| e.to_string())?;
            println!("{}", monitor::lifecycle_get(&View::take(&domain)?, &node)?);
        }
        Command::LifecycleSet { node, transition, timeout } => {
            print!("{}", crom_cli::lifecycle_set(&domain, &node, transition, timeout)?);
        }
        Command::NodeList => print!("{}", node_list(&domain)?),
        Command::TopicList { with_types } => print!("{}", topic_list(&domain, with_types)?),
        Command::TopicInfo { topic } => print!("{}", topic_info(&domain, &topic)?),
        Command::TopicEcho { topic, ros_type, limits } => {
            let mut registry = Registry::new(ShareDirs::from_env());
            let printed = topic_echo(&mut component()?, &mut registry, &topic, ros_type.as_deref(), limits, |text| {
                print!("{text}");
                let _ = std::io::stdout().flush();
            })?;
            if printed == 0 {
                return Err(crom_cli::nothing_arrived(&domain, &topic, limits.timeout));
            }
        }
        Command::TopicHz { topic, ros_type, limits } => {
            print!("{}", topic_hz(&mut component()?, &topic, ros_type.as_deref(), limits)?.report());
        }
    }
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("crom: {e}");
        std::process::exit(1);
    }
}

// Whether the command of `args` says what it says as JSON with `--json` (D-107): the commands
// that look at the system. `ps` and `top` take the flag themselves; any other is told.
fn takes_json(args: &[String]) -> Result<bool, String> {
    let words: Vec<&str> = args.iter().map(String::as_str).filter(|a| *a != "--json").collect();
    match words.as_slice() {
        ["ps", ..] | ["top", ..] => Ok(false),
        ["topic", "list", ..] | ["topic", "info", ..] | ["graph", ..] | ["clock"] | ["check", ..] => Ok(true),
        ["lifecycle", "list"] | ["lifecycle", "get", ..] | ["param", "list", ..] | ["param", "get", ..] => Ok(true),
        ["mode"] | ["mode", "--machine", _] | ["mode", "log", ..] | ["mode", "--machine", _, "log", ..] => Ok(true),
        ["blackbox"] | ["blackbox", "--since", ..] | ["blackbox", "incidents"] | ["blackbox", "show", _] => Ok(true),
        _ => Err(format!(
            "--json is offered by the commands that look at the system (ps, top, topic list|info, graph, clock, \
             mode, mode log, blackbox, blackbox incidents|show, lifecycle list|get, param list|get, check), not by '{}'",
            words.join(" ")
        )),
    }
}

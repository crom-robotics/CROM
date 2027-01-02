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

// No panic outside tests (Aud-13): what would be an invariant is written so that it cannot
// fail, or is an error; the few allowed say why (docs/api-rust.md, Panics).
#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::unreachable,
        clippy::todo,
        clippy::unimplemented
    )
)]
use crom::types::{Registry, ShareDirs};
use crom::{Component, Domain};
use crom_cli::views::Answer as _;
use crom_cli::{
    monitor, node_list, parse, topic_echo, topic_hz, topic_info, topic_list, Command, GraphMode, TraceAction, View,
};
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
    let words: Vec<&str> = args.iter().map(String::as_str).collect();
    // `crom <command> --help`: its forms, from the grammar.
    let asked_help = words.iter().take_while(|w| **w != "--").any(|w| matches!(*w, "--help" | "-h"));
    if asked_help && words.len() > 1 {
        let wanted: Vec<&str> = words.iter().copied().filter(|w| !matches!(*w, "--help" | "-h")).collect();
        if let Some(help) = crom_cli::grammar::help_for(&wanted) {
            print!("{help}");
            return Ok(());
        }
    }
    // `--json` where the grammar offers it (D-107; `ps`, `top`, `usage` and `trace` take it themselves).
    let json =
        crom_cli::grammar::takes_json(&words) && !matches!(words.first(), Some(&("ps" | "top" | "usage" | "trace")));
    let command = parse(&args)?;
    if command == Command::Help {
        print!("{}{}", crom_cli::usage(), crom_cli::extension::help());
        return Ok(());
    }
    // Deploying reads files and talks to machines: no domain here.
    if let Command::Deploy(request) = &command {
        return crom_cli::deploy::run(request, &mut std::io::stdout());
    }
    // Checking reads files and runs processes on their own; --live looks at the domain.
    if let Command::Check(request) = &command {
        let domain = if request.live { Some(Domain::from_env().map_err(|e| e.to_string())?) } else { None };
        let answer = crom_cli::check::answer(request, domain.as_ref())?;
        print!("{}", if json { answer.said() } else { answer.text() });
        return if answer.errors() == 0 { Ok(()) } else { Err("check: the system does not fit together".to_string()) };
    }
    // A terminal that sees a robot: of this computer, no domain of its own (D-97).
    match &command {
        Command::Shell(machine) => std::process::exit(crom_cli::shell::shell(machine.as_deref())?),
        Command::Run(machine, args) => std::process::exit(crom_cli::shell::run(machine.as_deref(), args)?),
        Command::Env(machine) => {
            let reach = crom_cli::shell::reach(machine.as_deref())?;
            let vars = crom_cli::shell::variables(&reach)?;
            // The terminal takes them now: a daemon that sees otherwise would answer it.
            crom_cli::shell::retire_daemons(&reach, &vars);
            print!("{}", crom_cli::shell::env_text(&vars));
            return Ok(());
        }
        _ => {}
    }
    // The settings are of the user, not of a domain.
    if let Command::Config { init } = &command {
        print!("{}", crom_cli::config::run(*init)?);
        return Ok(());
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
    let _observing = crom_cli::observe::looks_outside(&command)
        .then(|| crom_cli::observe::observe(&domain, std::time::Duration::from_secs(5)));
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
        let said = match &command {
            // What the core says, as any tool gets it (D-125).
            Command::TopicList { .. } => crom::system::answer(&domain, "topic list", None)?,
            Command::TopicInfo { topic } => crom::system::answer(&domain, "topic info", Some(topic))?,
            Command::NodeList => crom::system::answer(&domain, "node list", None)?,
            Command::ServiceList { .. } => crom::system::answer(&domain, "service list", None)?,
            Command::ActionList { .. } => crom::system::answer(&domain, "action list", None)?,
            Command::Graph { all, period, .. } => {
                // Rates need two looks (D-149): half a second apart, as --once, or one answer
                // every period, as top.
                let mut watch = crom::system::Watch::new(&domain)?;
                match period {
                    None => {
                        std::thread::sleep(Duration::from_millis(500));
                        watch.graph(*all)?
                    }
                    Some(period) => loop {
                        std::thread::sleep(*period);
                        print!("{}", watch.graph(*all)?);
                        let _ = std::io::stdout().flush();
                    },
                }
            }
            Command::Clock => crom::system::answer(&domain, "clock", None)?,
            Command::Remap { node, machine, rules, when_ready, timeout, reset, check } => {
                match (node, rules.is_empty() && !reset) {
                    (Some(n), false) => {
                        let n = crom_cli::on_machine(n, machine.as_deref())?;
                        crom_cli::remap_json(&domain, &n, rules, *when_ready, *timeout, *reset, *check)?
                    }
                    _ => crom_cli::remap_list_json(&domain, node.as_deref(), machine.as_deref())?,
                }
            }
            Command::LifecycleList => crom::system::answer(&domain, "lifecycle list", None)?,
            Command::LifecycleGet { node } => crom::system::answer(&domain, "lifecycle get", Some(node))?,
            Command::Param { action, timeout } => {
                crom_cli::param::run_json(&mut component()?, &View::take(&domain)?, action, *timeout)?
            }
            Command::Mode(crom_cli::mode::Request::Show { machine }) => {
                crom_cli::mode::answer(&domain, machine.as_deref(), None)?.said()
            }
            Command::Mode(crom_cli::mode::Request::Log { machine, all, .. }) => {
                crom_cli::mode::answer(&domain, machine.as_deref(), Some(*all))?.said()
            }
            Command::Blackbox(request) => crom_cli::blackbox::json(request, &domain)?,
            Command::Audit(request) => {
                use crom_cli::views::Answer as _;
                crom_cli::audit::answer(request, &domain)?.said()
            }
            Command::TfFrames { wait, .. } => {
                let mut c = component()?;
                let tf = crom_cli::tf::listen(&mut c, *wait)?;
                crom_cli::tf::frames_json(&crom_cli::tf::frames(tf.tree()), c.now())
            }
            Command::TfEcho { source, target, every, limits } => {
                let mut c = component()?;
                let said = crom_cli::tf::echo(
                    &mut c,
                    source,
                    target,
                    *every,
                    *limits,
                    |found, now| {
                        print!("{}", crom_cli::tf::echo_json(source, target, found, now));
                        let _ = std::io::stdout().flush();
                    },
                    |why| eprintln!("crom: waiting for {target} in {source}: {why}"),
                )?;
                if said == 0 {
                    return Err(format!("no transform from {source} to {target}"));
                }
                String::new()
            }
            _ => return Err("--json is not offered by this command".into()),
        };
        print!("{said}");
        return Ok(());
    }
    match command {
        Command::Help
        | Command::Deploy(_)
        | Command::Security(_)
        | Command::Config { .. }
        | Command::Check(_)
        | Command::Shell(_)
        | Command::Env(_)
        | Command::Run(..) => {}
        Command::Daemon(request) => print!("{}", crom_cli::daemon::run(&request, &domain)?),
        Command::Schedule(request) => print!("{}", crom_cli::check::schedule::run(&request, &domain)?),
        Command::Mode(request) => print!("{}", crom_cli::mode::run(&request, &domain)?),
        Command::Fault(request) => print!("{}", crom_cli::fault::run(&request, &domain)?),
        Command::Blackbox(request) => print!("{}", crom_cli::blackbox::run(&request, &domain)?),
        Command::Audit(request) => {
            use crom_cli::views::Answer as _;
            print!("{}", crom_cli::audit::answer(&request, &domain)?.text());
        }
        Command::Seal(request) => print!("{}", crom_cli::seal::run(&request, &domain)?),
        Command::Restart(request) => print!("{}", crom_cli::restart::run(&request, &domain)?),
        Command::Sbom(request) => print!("{}", crom_cli::sbom::run(&request)?),
        Command::Ps { json: true } => print!("{}", crom::system::answer(&domain, "ps", None)?),
        Command::Ps { json: false } => {
            let view = View::take_all(&domain)?;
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
            print!("{}", monitor::ps(&view));
        }
        Command::Top { once, period, json } => {
            let mut pictures = crom::picture::Reader::new(&domain);
            let mut before = View::read_all(&domain, &mut pictures)?;
            loop {
                std::thread::sleep(period);
                let now = View::read_all(&domain, &mut pictures)?;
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
        Command::Usage { once, period, machine, json } => {
            // Rates need two looks: the first is taken a period before the first answer.
            let mut watch = crom::system::Watch::new(&domain)?;
            watch.usage()?;
            loop {
                std::thread::sleep(period);
                let mut said = crom::system::json::parse(&watch.usage()?)?;
                if let Some(m) = &machine {
                    said = crom::system::usage::only(said, m)?;
                }
                let text = if json { said.line() } else { crom::system::usage::text(&said) };
                if once || json {
                    print!("{text}");
                } else {
                    print!("\x1b[2J\x1b[H{text}");
                }
                let _ = std::io::stdout().flush();
                if once {
                    break;
                }
            }
        }
        Command::Graph { mode, all, .. } => {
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
        Command::Remap { node, machine, rules, when_ready, timeout, reset, check } => {
            match (&node, rules.is_empty() && !reset) {
                (Some(n), false) if check => {
                    let n = crom_cli::on_machine(n, machine.as_deref())?;
                    print!("{}", crom_cli::remap_check(&domain, &n, &rules, when_ready, timeout)?)
                }
                (Some(n), false) => {
                    let n = crom_cli::on_machine(n, machine.as_deref())?;
                    print!("{}", crom_cli::remap_run(&domain, &n, &rules, when_ready, timeout, reset)?)
                }
                _ => print!("{}", crom_cli::remap_list(&domain, node.as_deref(), machine.as_deref())?),
            }
        }
        Command::Why { topic } => {
            let topic = crom::names::resolve("/", "crom", &topic).map_err(|e| e.to_string())?;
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
        Command::GeneratePackage { out, package, rust, quiet } => {
            let dirs = ShareDirs::from_env();
            let installed = crom_cli::installed_interfaces(&dirs);
            let report = |why: &str| {
                if !quiet {
                    eprintln!("crom: skipped {why}");
                }
            };
            let out = std::path::Path::new(&out);
            let depends = if rust {
                crom_cli::generate_rust_package(dirs, &installed, out, &package, report)?
            } else {
                crom_cli::generate_cpp_package(dirs, &installed, out, &package, report)?
            };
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
        Command::GenerateTsAnswers { out } => {
            let path =
                crom_idl::ts::write_to_dir(std::path::Path::new(&out), "answers.ts", &crom_cli::shape::typescript())
                    .map_err(|e| format!("cannot write into {out}: {e}"))?;
            println!("{}", path.display());
        }
        Command::GenerateTs { out, types, all } => {
            let dirs = ShareDirs::from_env();
            let installed = crom_cli::installed_interfaces(&dirs);
            let done = crom_cli::generate_ts(dirs, &installed, std::path::Path::new(&out), &types, all, |why| {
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
        Command::BagInfo { file } => print!("{}", crom_cli::bag::report(&crom_cli::bag::info(&file)?, &file)),
        Command::BagRecord { out, topics, all, duration } => {
            use crom_cli::bag;
            let now = crom_shm::system_now_ns();
            let out = out.unwrap_or_else(|| bag::default_name(now));
            // Ctrl-C ends the recording in order: the file is closed.
            crom::init();
            let mut registry = Registry::new(ShareDirs::from_env());
            let options = bag::RecordOptions { out, topics, all, duration };
            println!("Recording to {} (Ctrl-C to stop)", options.out);
            let done = bag::record(&mut component()?, &mut registry, &options, &|| !crom::ok(), |line| {
                println!("{line}");
            })?;
            print!("{}", done.report());
        }
        Command::BagPlay(options) => {
            crom::init();
            let done = crom_cli::bag::play(&mut component()?, &options, &|| !crom::ok(), |line| {
                println!("{line}");
            })?;
            println!("{} messages of {} topics played", done.messages, done.topics);
        }
        Command::LifecycleList => print!("{}", monitor::lifecycle_list(&View::take_all(&domain)?)),
        Command::LifecycleGet { node } => println!("{}", monitor::lifecycle_get(&View::take_all(&domain)?, &node)?),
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
        Command::TfFrames { wait, tree, horizontal, root } => {
            let mut c = component()?;
            let tf = crom_cli::tf::listen(&mut c, wait)?;
            let frames = crom_cli::tf::frames(tf.tree());
            let text = if tree {
                crom_cli::tf::tree_text(&frames, root.as_deref(), horizontal, c.now())?
            } else {
                crom_cli::tf::list_text(&frames, c.now())?
            };
            print!("{text}");
        }
        Command::TfEcho { source, target, every, limits } => {
            let mut c = component()?;
            let said = crom_cli::tf::echo(
                &mut c,
                &source,
                &target,
                every,
                limits,
                |found, now| {
                    print!("{}", crom_cli::tf::echo_text(&source, &target, found, now));
                    let _ = std::io::stdout().flush();
                },
                |why| eprintln!("crom: waiting for {target} in {source}: {why}"),
            )?;
            if said == 0 {
                return Err(format!("no transform from {source} to {target}"));
            }
        }
        Command::TfStatic { parent, child, transform, timeout } => {
            let mut c = component()?;
            println!("telling {child} in {parent}, for good; Ctrl-C to stop");
            let _ = std::io::stdout().flush();
            crom_cli::tf::static_set(&mut c, &parent, &child, transform, timeout)?;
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

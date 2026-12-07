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
use crom_cli::{node_list, parse, topic_echo, topic_hz, topic_info, topic_list, Command, USAGE};
use crom_idl::{Registry, ShareDirs};
use std::io::Write;

fn run() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let command = parse(&args)?;
    if command == Command::Help {
        print!("{USAGE}");
        return Ok(());
    }
    let domain = Domain::from_env().map_err(|e| e.to_string())?;
    // Subcommands that read data join the domain under a name of their own.
    let component = || {
        Component::builder(&format!("crom_cli_{}", std::process::id()))
            .domain(domain.clone())
            .build()
            .map_err(|e| e.to_string())
    };
    match command {
        Command::Help => {}
        Command::NodeList => print!("{}", node_list(&domain)?),
        Command::TopicList { with_types } => print!("{}", topic_list(&domain, with_types)?),
        Command::TopicInfo { topic } => print!("{}", topic_info(&domain, &topic)?),
        Command::TopicEcho { topic, ros_type, limits } => {
            let mut registry = Registry::new(ShareDirs::from_env());
            topic_echo(&mut component()?, &mut registry, &topic, ros_type.as_deref(), limits, |text| {
                print!("{text}");
                let _ = std::io::stdout().flush();
            })?;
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

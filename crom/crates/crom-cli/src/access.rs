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

//! Who may do what on a secured network (D-77): `access:` in `crom.system.yaml`, by machine,
//! made into the access control of Zenoh.
//!
//! A machine is known by the common name of its certificate (`crom security`). A machine
//! named in `access:` may only publish, subscribe, call and serve what is listed for it;
//! the others members may do everything, as without `access:`. What exists (the graph of
//! ROS 2 and what CROM daemons tell each other) always passes, so the tools can say what
//! is there and why its data does not flow.
//!
//! Zenoh lets an explicit denial win over any permission, so "only this" is said the other
//! way round: nothing is allowed by default, each restricted machine is allowed its list,
//! and every other member (they are known: the authority issued them) everything.

use std::collections::BTreeMap;
use std::fmt::Write as _;

/// What one machine may do: names from the root, with `*` where anything goes.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Rights {
    /// Topics it may write.
    pub publish: Vec<String>,
    /// Topics it may read.
    pub subscribe: Vec<String>,
    /// Services and actions it may call.
    pub call: Vec<String>,
    /// Services and actions it may serve.
    pub serve: Vec<String>,
    /// Components (of any machine) whose ports it may point elsewhere (`crom remap`).
    pub rewire: Vec<String>,
    /// Machines whose mode it may change (`crom mode set --machine`, D-105). Seeing the
    /// modes of any is for every member.
    pub modes: Vec<String>,
    /// It may call the services that only look, of any node: what `role: viewer` gives
    /// (D-140) when its `call:` is not given.
    pub look: bool,
}

/// The services that only look, which `role: viewer` may call on every node (D-140).
pub const LOOKING_SERVICES: [&str; 8] = [
    "get_parameters",
    "list_parameters",
    "describe_parameters",
    "get_parameter_types",
    "get_state",
    "get_available_states",
    "get_available_transitions",
    "get_type_description",
];

/// The rights of the restricted machines, by name.
pub type Access = BTreeMap<String, Rights>;

/// The key expressions of the data of a name of ROS 2 under `rmw_zenoh`:
/// `<domain>/<name>/<dds type>/<hash>[/...]`. The chunk of the type (it always has `dds_`)
/// anchors it: allowing `/odom` does not allow `/odom/raw`. A `*` stays within one level of
/// the name, but a trailing one also covers the levels below (`/map*`, `/robot/*`).
pub fn keys(pattern: &str) -> String {
    crom_core::keys::data_pattern(pattern)
}

const ALL_MESSAGES: &str = "\"put\", \"delete\", \"declare_subscriber\", \"query\", \"reply\", \"declare_queryable\", \
                            \"liveliness_token\", \"liveliness_query\", \"declare_liveliness_subscriber\"";

fn rule(out: &mut String, id: &str, messages: &str, flows: &str, keys: &[String]) {
    let keys: Vec<String> = keys.iter().map(|k| format!("\"{k}\"")).collect();
    let _ = writeln!(
        out,
        "      {{ id: \"{id}\", permission: \"allow\", messages: [{messages}], flows: [{flows}], key_exprs: [{}] }},",
        keys.join(", ")
    );
}

// The keys of a service or action name: the service itself, and the services of the action.
fn service_keys(names: &[String]) -> Vec<String> {
    names.iter().flat_map(|n| [keys(n), keys(&crom_core::keys::action_pattern(n))]).collect()
}

// The topics of an action (its feedback and status), which its client reads.
fn action_topics(names: &[String]) -> Vec<String> {
    names.iter().map(|n| keys(&crom_core::keys::action_pattern(n))).collect()
}

/// The key expressions of rewiring the components of a pattern of names (see
/// `cromd::rewire`): `@crom_rewire/<domain>/<session>/<node>`. A `*` stays within one
/// level, a trailing one also covers the levels below (`/nav/*`).
pub fn rewire_keys(pattern: &str) -> String {
    crom_core::keys::rewire_pattern(pattern)
}

/// The key expressions of changing the mode of the machines of a pattern (see
/// `cromd::rewire`): `@crom_modes/<domain>/<session>/<machine>/set`.
pub fn modes_keys(pattern: &str) -> String {
    crom_core::keys::modes_pattern(pattern, "set")
}

/// The `access_control` entry of a Zenoh configuration: `restricted` may do what it lists,
/// `others` (the names of the other members) everything.
pub fn control(restricted: &Access, others: &[String]) -> String {
    let mut rules = String::new();
    let mut subjects = String::new();
    let mut policies = String::new();
    // What exists: everybody, always.
    rule(&mut rules, "graph", ALL_MESSAGES, "\"ingress\", \"egress\"", &["@ros2_lv/**".into(), "@crom/**".into()]);
    rule(&mut rules, "everything", ALL_MESSAGES, "\"ingress\", \"egress\"", &["**".into()]);
    // Rewiring: every daemon answers for its own components; who may ask is by machine
    // (`**` does not cover a key that starts with `@`).
    rule(
        &mut rules,
        "rewire_answer",
        "\"declare_queryable\", \"reply\"",
        "\"ingress\"",
        &[crom_core::keys::all_of(crom_core::keys::REWIRE_PREFIX)],
    );
    rule(
        &mut rules,
        "rewire_asked",
        "\"query\"",
        "\"egress\"",
        &[crom_core::keys::all_of(crom_core::keys::REWIRE_PREFIX)],
    );
    rule(
        &mut rules,
        "rewire_all",
        ALL_MESSAGES,
        "\"ingress\", \"egress\"",
        &[crom_core::keys::all_of(crom_core::keys::REWIRE_PREFIX)],
    );
    // Modes: every daemon answers for its own; every member may see them; who may change
    // them is by machine.
    rule(
        &mut rules,
        "modes_answer",
        "\"declare_queryable\", \"reply\"",
        "\"ingress\"",
        &[crom_core::keys::all_of(crom_core::keys::MODES_PREFIX)],
    );
    rule(
        &mut rules,
        "modes_asked",
        "\"query\"",
        "\"egress\"",
        &[crom_core::keys::all_of(crom_core::keys::MODES_PREFIX)],
    );
    rule(&mut rules, "modes_look", "\"query\"", "\"ingress\"", &[crom_core::keys::modes_pattern("*", "look")]);
    rule(
        &mut rules,
        "modes_seen",
        "\"reply\", \"declare_queryable\"",
        "\"egress\"",
        &[crom_core::keys::modes_pattern("*", "look")],
    );
    rule(
        &mut rules,
        "modes_all",
        ALL_MESSAGES,
        "\"ingress\", \"egress\"",
        &[crom_core::keys::all_of(crom_core::keys::MODES_PREFIX)],
    );
    // Every member by name: Zenoh does not match names any more beside a subject for anybody.
    let everybody: Vec<String> = others.iter().chain(restricted.keys()).map(|n| format!("\"{n}\"")).collect();
    let _ = writeln!(subjects, "      {{ id: \"members\", cert_common_names: [{}] }},", everybody.join(", "));
    let _ = writeln!(
        policies,
        "      {{ id: \"graph\", rules: [\"graph\", \"rewire_answer\", \"rewire_asked\", \"modes_answer\", \"modes_asked\", \
         \"modes_look\", \"modes_seen\"], subjects: [\"members\"] }},"
    );
    if !others.is_empty() {
        let names: Vec<String> = others.iter().map(|n| format!("\"{n}\"")).collect();
        let _ = writeln!(subjects, "      {{ id: \"unrestricted\", cert_common_names: [{}] }},", names.join(", "));
        let _ = writeln!(
            policies,
            "      {{ id: \"unrestricted\", rules: [\"everything\", \"rewire_all\", \"modes_all\"], subjects: [\"unrestricted\"] }},"
        );
    }
    for (i, (machine, r)) in restricted.iter().enumerate() {
        let mut ids = Vec::new();
        let mut add = |rules: &mut String, what: &str, messages: &str, flows: &str, keys: Vec<String>| {
            if !keys.is_empty() {
                let id = format!("m{i}_{what}");
                rule(rules, &id, messages, flows, &keys);
                ids.push(format!("\"{id}\""));
            }
        };
        // Who reads what it may write, so that it sends it; and what it writes.
        let publish: Vec<String> = r.publish.iter().map(|n| keys(n)).chain(action_topics(&r.serve)).collect();
        add(&mut rules, "publish_in", "\"put\", \"delete\"", "\"ingress\"", publish.clone());
        add(&mut rules, "publish_out", "\"declare_subscriber\"", "\"egress\"", publish);
        let mut subscribe: Vec<String> = r.subscribe.iter().map(|n| keys(n)).collect();
        subscribe.extend(action_topics(&r.call));
        add(&mut rules, "subscribe_in", "\"declare_subscriber\"", "\"ingress\"", subscribe.clone());
        add(&mut rules, "subscribe_out", "\"put\", \"delete\"", "\"egress\"", subscribe);
        let mut called = service_keys(&r.call);
        if r.look {
            called.extend(LOOKING_SERVICES.iter().map(|s| crom_core::keys::service_anywhere(s)));
        }
        add(&mut rules, "call_in", "\"query\"", "\"ingress\"", called.clone());
        add(&mut rules, "call_out", "\"reply\", \"declare_queryable\"", "\"egress\"", called);
        let mut served = service_keys(&r.serve);
        add(&mut rules, "serve_in", "\"declare_queryable\", \"reply\"", "\"ingress\"", served.clone());
        add(&mut rules, "serve_out", "\"query\"", "\"egress\"", std::mem::take(&mut served));
        // Asking to rewire the components it is allowed, and their answers.
        let rewire: Vec<String> = r.rewire.iter().map(|n| rewire_keys(n)).collect();
        add(&mut rules, "rewire_in", "\"query\"", "\"ingress\"", rewire.clone());
        add(&mut rules, "rewire_out", "\"reply\", \"declare_queryable\"", "\"egress\"", rewire);
        // Changing the mode of the machines it is allowed, and their answers.
        let modes: Vec<String> = r.modes.iter().map(|m| modes_keys(m)).collect();
        add(&mut rules, "modes_in", "\"query\"", "\"ingress\"", modes.clone());
        // The daemons that answer are announced to it, as for rewiring.
        add(&mut rules, "modes_out", "\"reply\", \"declare_queryable\"", "\"egress\"", modes);
        let _ = writeln!(subjects, "      {{ id: \"m{i}\", cert_common_names: [\"{machine}\"] }},");
        if !ids.is_empty() {
            let _ = writeln!(policies, "      {{ id: \"m{i}\", rules: [{}], subjects: [\"m{i}\"] }},", ids.join(", "));
        }
    }
    format!(
        "access_control: {{\n    enabled: true,\n    default_permission: \"deny\",\n    rules: [\n{rules}    ],\n    \
         subjects: [\n{subjects}    ],\n    policies: [\n{policies}    ],\n  }},\n"
    )
}

/// `config` (a JSON5 configuration whose last `}` closes it) with `fragment` as one more entry.
pub fn inject(config: &str, fragment: &str) -> Result<String, String> {
    let end = config.rfind('}').ok_or("not a configuration: no closing brace")?;
    let before = config[..end].trim_end();
    let comma = if before.ends_with(',') || before.ends_with('{') { "" } else { "," };
    Ok(format!("{before}{comma}\n  {fragment}}}\n"))
}

/// The rights as lines for people (and `crom why`): `<machine> publish /a, /b`.
pub fn describe(restricted: &Access) -> String {
    let mut out = String::new();
    for (machine, r) in restricted {
        for (what, names) in [
            ("publish", &r.publish),
            ("subscribe", &r.subscribe),
            ("call", &r.call),
            ("serve", &r.serve),
            ("rewire", &r.rewire),
            ("modes", &r.modes),
        ] {
            let mut list = if names.is_empty() { "nothing".to_string() } else { names.join(", ") };
            if what == "call" && r.look {
                list = if names.is_empty() { String::new() } else { format!("{list}, ") };
                list.push_str("the services that only look, of every node");
            }
            let _ = writeln!(out, "{machine} {what} {list}");
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn components_become_the_keys_of_their_rewiring() {
        assert_eq!(rewire_keys("/listener"), "@crom_rewire/*/*/listener");
        assert_eq!(rewire_keys("/nav/planner"), "@crom_rewire/*/*/nav/planner");
        assert_eq!(rewire_keys("/nav/*"), "@crom_rewire/*/*/nav/*/**");
        assert_eq!(rewire_keys("/cam*"), "@crom_rewire/*/*/cam$*/**");
        assert_eq!(rewire_keys("/*"), "@crom_rewire/*/*/*/**");
    }

    #[test]
    fn machines_become_the_keys_of_changing_their_mode() {
        assert_eq!(modes_keys("robot"), "@crom_modes/*/*/robot/set");
        assert_eq!(modes_keys("*"), "@crom_modes/*/*/*/set");
        assert_eq!(modes_keys("robot*"), "@crom_modes/*/*/robot$*/set");
    }

    #[test]
    fn names_become_the_keys_of_their_data() {
        assert_eq!(keys("/odom"), "*/odom/$*dds_$*/*/**");
        assert_eq!(keys("/robot/cmd_vel"), "*/robot/cmd_vel/$*dds_$*/*/**");
        assert_eq!(keys("/map*"), "*/map$*/**/$*dds_$*/*/**");
        // A chunk that is only `*` is `*`: Zenoh refuses a lone `$*`.
        assert_eq!(keys("/robot/*"), "*/robot/*/**/$*dds_$*/*/**");
        assert_eq!(keys("/*"), "*/*/**/$*dds_$*/*/**");
    }

    #[test]
    fn a_restricted_machine_gets_its_list_and_the_others_everything() {
        let mut access = Access::new();
        access.insert(
            "laptop".into(),
            Rights {
                publish: vec!["/goal_pose".into()],
                subscribe: vec!["/odom".into(), "/map*".into()],
                call: vec!["/navigate".into()],
                serve: vec![],
                rewire: vec!["/nav/*".into(), "/listener".into()],
                modes: vec!["robot".into()],
                look: false,
            },
        );
        let text = control(&access, &["robot".into(), "base".into()]);
        assert!(text.contains("default_permission: \"deny\""));
        assert!(text.contains("{ id: \"unrestricted\", cert_common_names: [\"robot\", \"base\"] }"), "{text}");
        assert!(text.contains("{ id: \"m0\", cert_common_names: [\"laptop\"] }"));
        assert!(text.contains("id: \"m0_publish_in\", permission: \"allow\", messages: [\"put\", \"delete\"], flows: [\"ingress\"], key_exprs: [\"*/goal_pose/$*dds_$*/*/**\"]"), "{text}");
        // Reading an action it calls: its feedback and status.
        assert!(text.contains("\"*/navigate/_action/*/**/$*dds_$*/*/**\""), "{text}");
        assert!(!text.contains("m0_serve"), "nothing to serve: no rule");
        // Rewiring: what it may ask, every daemon answering for its own, everything for the others.
        assert!(text.contains("id: \"m0_rewire_in\", permission: \"allow\", messages: [\"query\"], flows: [\"ingress\"], key_exprs: [\"@crom_rewire/*/*/nav/*/**\", \"@crom_rewire/*/*/listener\"]"), "{text}");
        assert!(text.contains("id: \"m0_rewire_out\""), "{text}");
        assert!(
            text.contains(
                "rules: [\"graph\", \"rewire_answer\", \"rewire_asked\", \"modes_answer\", \"modes_asked\", \
                 \"modes_look\", \"modes_seen\"], subjects: [\"members\"]"
            ),
            "{text}"
        );
        assert!(
            text.contains("rules: [\"everything\", \"rewire_all\", \"modes_all\"], subjects: [\"unrestricted\"]"),
            "{text}"
        );
        // Modes: everybody sees them; changing them is for the machines named.
        assert!(text.contains("id: \"modes_look\", permission: \"allow\", messages: [\"query\"], flows: [\"ingress\"], key_exprs: [\"@crom_modes/*/*/*/look\"]"), "{text}");
        assert!(text.contains("id: \"m0_modes_in\", permission: \"allow\", messages: [\"query\"], flows: [\"ingress\"], key_exprs: [\"@crom_modes/*/*/robot/set\"]"), "{text}");
        assert!(text.contains("id: \"m0_modes_out\""), "{text}");

        assert!(text.contains("{ id: \"members\", cert_common_names: [\"robot\", \"base\", \"laptop\"] }"), "{text}");
        // Nobody else: nothing but the graph for the restricted, and no unrestricted subject.
        let alone = control(&access, &[]);
        assert!(!alone.contains("unrestricted"));
    }

    #[test]
    fn the_entry_goes_inside_the_configuration() {
        let frag = "access_control: { enabled: true },\n";
        assert_eq!(
            inject("{\n  mode: \"peer\",\n}\n", frag).unwrap(),
            "{\n  mode: \"peer\",\n  access_control: { enabled: true },\n}\n"
        );
        assert_eq!(
            inject("{ mode: \"peer\" }", frag).unwrap(),
            "{ mode: \"peer\",\n  access_control: { enabled: true },\n}\n"
        );
        assert_eq!(inject("{}", frag).unwrap(), "{\n  access_control: { enabled: true },\n}\n");
        assert!(inject("nothing", frag).is_err());
    }

    #[test]
    fn rights_in_words() {
        let mut access = Access::new();
        access.insert(
            "laptop".into(),
            Rights { publish: vec!["/a".into(), "/b".into()], rewire: vec!["/nav/*".into()], ..Rights::default() },
        );
        assert_eq!(
            describe(&access),
            "laptop publish /a, /b\nlaptop subscribe nothing\nlaptop call nothing\nlaptop serve nothing\nlaptop rewire /nav/*\nlaptop modes nothing\n"
        );
    }
}

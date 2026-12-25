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

//! The safety evidence of CROM (D-137): the hazards, unsafe control actions, failure modes,
//! requirements and assumptions of use in `safety/`, the tests that say which requirement
//! they verify, and `docs/safety-analysis.md`, written from all of them. Nothing is left
//! uncovered, nothing cited is missing, and the document says what the data says.

use crom_core::yaml::{self, Node};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

// The files of `safety/`, the kinds each one holds and the fields of each kind
// (required, optional).
const FILES: [(&str, &[&str]); 6] = [
    ("hazards.yaml", &["H", "UCA"]),
    ("fmea.yaml", &["FM"]),
    ("requirements.yaml", &["SR"]),
    ("assumptions.yaml", &["AoU"]),
    ("coverage_exceptions.yaml", &["CE"]),
    ("tools.yaml", &["TL", "CK"]),
];

// What a test may say it verifies: requirements, tools and the rules of a tool (D-138).
const VERIFIED: [&str; 3] = ["SR", "TL", "CK"];

// How an assumption of use is covered (D-172): before it runs, when it is deployed, while it
// runs, or by the integrator alone.
const COVERED: [&str; 4] = ["check", "deploy", "runtime", "integrator"];

// Why a branch of the safety core may stay without a test that takes it (CE-n).
const EXCEPTION_KINDS: [&str; 4] = ["interleaving", "system", "defensive", "outside"];

fn fields(kind: &str) -> (&'static [&'static str], &'static [&'static str]) {
    match kind {
        "H" => (&["text"], &[]),
        "UCA" => (&["text", "hazards"], &[]),
        "FM" => (&["module", "failure", "effect", "detection"], &["hazards"]),
        "SR" => (&["text", "controls", "code"], &["from", "analysis"]),
        "AoU" => (&["text", "covered", "method", "consequence"], &["controls", "evidence"]),
        "CE" => (&["file", "condition", "never", "kind", "reason"], &["shown_by"]),
        "TL" => (&["name", "class", "trust"], &["code", "analysis"]),
        "CK" => (&["tool", "finding", "text", "code"], &[]),
        _ => unreachable!("{kind}"),
    }
}

// What each list field may cite.
fn may_cite(kind: &str, field: &str) -> &'static [&'static str] {
    match (kind, field) {
        ("UCA", "hazards") => &["H"],
        ("FM", "hazards") => &["H", "UCA"],
        ("SR" | "AoU", "controls") => &["H", "UCA", "FM"],
        ("CK", "tool") => &["TL"],
        _ => &[],
    }
}

#[derive(Debug, Clone)]
enum Value {
    Text(String),
    List(Vec<String>),
}

#[derive(Debug)]
struct Item {
    kind: &'static str,
    fields: BTreeMap<String, Value>,
}

impl Item {
    fn text(&self, field: &str) -> &str {
        match self.fields.get(field) {
            Some(Value::Text(t)) => t,
            _ => "",
        }
    }

    fn list(&self, field: &str) -> &[String] {
        match self.fields.get(field) {
            Some(Value::List(l)) => l,
            _ => &[],
        }
    }
}

// A test that says it verifies requirements: where it is and its name.
#[derive(Debug, Clone, PartialEq)]
struct Tag {
    file: String,
    line: usize,
    test: String,
    ids: Vec<String>,
}

// Everything, by identifier (in their numeric order), and the tests that verify.
#[derive(Debug, Default)]
struct Evidence {
    items: BTreeMap<(String, u32), Item>,
    tags: Vec<Tag>,
    // The control structure the analysis starts from, as written in `safety/`.
    structure: String,
}

// `SR-12` as ("SR", 12), if it is an identifier of a kind in `kinds`.
fn id_of<'k>(text: &str, kinds: &[&'k str]) -> Option<(&'k str, u32)> {
    let (prefix, number) = text.split_once('-')?;
    let kind = kinds.iter().find(|k| **k == prefix)?;
    let n: u32 = number.parse().ok().filter(|n| *n > 0 && !number.starts_with('0'))?;
    Some((kind, n))
}

fn id_text(key: &(String, u32)) -> String {
    format!("{}-{}", key.0, key.1)
}

impl Evidence {
    // Reads one file of `safety/` into the evidence.
    fn read(&mut self, file: &str, kinds: &'static [&'static str], text: &str) -> Result<(), String> {
        let root = yaml::parse(text).map_err(|e| format!("{file}: {e}"))?;
        let Node::Map(entries) = root else { return Err(format!("{file}: expected names, not a list")) };
        for (key, node) in entries {
            let Some((kind, n)) = id_of(&key, kinds) else {
                return Err(format!("{file}: '{key}' is not an identifier this file holds ({})", kinds.join(", ")));
            };
            let Node::Map(given) = node else { return Err(format!("{file}: {key} has no fields")) };
            let (required, optional) = fields(kind);
            let mut item = Item { kind, fields: BTreeMap::new() };
            for (name, value) in given {
                if !required.contains(&name.as_str()) && !optional.contains(&name.as_str()) {
                    return Err(format!("{file}: {key} has a field '{name}' that a {kind} does not have"));
                }
                let value = match value {
                    Node::Scalar(t) => Value::Text(yaml::unquoted(&t).trim().to_string()),
                    Node::List(l) => Value::List(l.iter().map(|i| yaml::unquoted(i).trim().to_string()).collect()),
                    Node::Map(_) => return Err(format!("{file}: {key}.{name} cannot hold names")),
                };
                let is_list = !may_cite(kind, &name).is_empty()
                    || ["from", "code", "shown_by", "covered", "evidence"].contains(&name.as_str());
                match (&value, is_list) {
                    (Value::Text(t), false) if !t.is_empty() => {}
                    (Value::List(l), true) if !l.is_empty() && l.iter().all(|i| !i.is_empty()) => {}
                    (_, true) => return Err(format!("{file}: {key}.{name} must be a list, not empty")),
                    (_, false) => return Err(format!("{file}: {key}.{name} must be a text, not empty")),
                }
                item.fields.insert(name, value);
            }
            if let Some(missing) = required.iter().find(|f| !item.fields.contains_key(**f)) {
                return Err(format!("{file}: {key} has no '{missing}'"));
            }
            self.items.insert((kind.to_string(), n), item);
        }
        Ok(())
    }

    fn has(&self, id: &str, kinds: &[&str]) -> bool {
        id_of(id, kinds).is_some_and(|(k, n)| self.items.contains_key(&(k.to_string(), n)))
    }

    // Every citation names something that is there, of a kind that field may cite; what can
    // go wrong is controlled; every requirement is verified; its code is where it says.
    fn check(&self, root: &Path) -> Vec<String> {
        let mut errors = Vec::new();
        let mut controlled = BTreeSet::new();
        let mut cited = BTreeSet::new();
        for (key, item) in &self.items {
            let id = id_text(key);
            for (field, value) in &item.fields {
                let allowed = may_cite(item.kind, field);
                let Value::List(list) = value else { continue };
                for cite in list.iter().filter(|_| !allowed.is_empty()) {
                    if !self.has(cite, allowed) {
                        errors.push(format!(
                            "{id}.{field} cites {cite}, which is not a {} there is",
                            allowed.join(" or ")
                        ));
                    }
                    if field == "controls" {
                        controlled.insert(cite.clone());
                    } else {
                        cited.insert(cite.clone());
                    }
                }
            }
            if item.kind == "CE" {
                errors.extend(exception_errors(root, &id, item));
            }
            if item.kind == "AoU" {
                errors.extend(self.assumption_errors(root, &id, item));
            }
            if VERIFIED.contains(&item.kind) {
                for code in item.list("code") {
                    if let Err(e) = code_is_there(root, code) {
                        errors.push(format!("{id}.code: {e}"));
                    }
                }
                let tested = self.tags.iter().any(|t| t.ids.contains(&id));
                // A rule of a tool is shown by a test that makes its error happen, never argued.
                if !tested && item.kind == "CK" {
                    errors.push(format!("{id} is shown by no test that makes its error happen (`// Verifies {id}.`)"));
                } else if !tested && item.text("analysis").is_empty() {
                    errors.push(format!("{id} is verified by no test (`// Verifies {id}.`) and has no analysis"));
                }
            }
            if item.kind == "TL" && !["T1", "T2", "T3"].contains(&item.text("class")) {
                errors.push(format!("{id}.class is T1, T2 or T3 (IEC 61508-3), not '{}'", item.text("class")));
            }
            if item.kind == "CK" && !["error", "warning"].contains(&item.text("finding")) {
                errors.push(format!("{id}.finding is error or warning, not '{}'", item.text("finding")));
            }
        }
        for (key, item) in &self.items {
            let id = id_text(key);
            let reached = controlled.contains(&id) || (item.kind == "H" && cited.contains(&id));
            if matches!(item.kind, "H" | "UCA" | "FM") && !reached {
                errors.push(match item.kind {
                    "H" => format!("{id} is controlled by nothing, and no UCA or FM leads to it"),
                    _ => format!("{id} is controlled by no requirement and no assumption of use"),
                });
            }
        }
        for tag in &self.tags {
            for id in tag.ids.iter().filter(|id| !self.has(id, &VERIFIED)) {
                errors.push(format!(
                    "{}:{} says it verifies {id}, which is not a requirement, tool or rule",
                    tag.file, tag.line
                ));
            }
        }
        errors
    }

    // An assumption of use says how it is covered, and its evidence is there: a requirement,
    // tool or rule of the analysis, or a test (`path::name`).
    fn assumption_errors(&self, root: &Path, id: &str, item: &Item) -> Vec<String> {
        let mut errors = Vec::new();
        for how in item.list("covered").iter().filter(|h| !COVERED.contains(&h.as_str())) {
            errors.push(format!("{id}.covered: '{how}' is not one of {}", COVERED.join(", ")));
        }
        for cite in item.list("evidence") {
            if id_of(cite, &VERIFIED).is_some() {
                if !self.has(cite, &VERIFIED) {
                    errors
                        .push(format!("{id}.evidence cites {cite}, which is not a requirement, tool or rule there is"));
                }
            } else if !test_is_there(root, cite) {
                errors.push(format!("{id}.evidence: '{cite}' is neither SR-n, TL-n, CK-n nor a test (path::name)"));
            }
        }
        errors
    }

    // `docs/safety-analysis.md`: what the data says, in tables.
    fn document(&self) -> String {
        let mut d = String::from(
            "# Safety analysis\n\n\
             <!-- Written by crom/crates/crom/tests/safety_trace.rs from safety/*.yaml and the tests:\n     \
             do not edit. CROM_SAFETY_WRITE=1 cargo test -p crom --test safety_trace writes it again. -->\n\n\
             The evidence that CROM gives for the certification of a system that uses it (D-137): the\n\
             hazards of the middleware, the unsafe control actions that lead to them (STPA), the failure\n\
             modes of its safety core (FMEA), the requirements that control them, with the code that\n\
             implements each one and the tests that verify it, and the assumptions of use that the\n\
             integrator must make true. Its reference is IEC 61508-3, with SIL 2 as the target of the\n\
             evidence; CROM is designed to be certifiable and does not claim a certificate. How to\n\
             meet the assumptions of use is in the [safety manual](safety-manual.md).\n\n\
             Every row is checked in each test run: what can go wrong is controlled by a requirement\n\
             or an assumption of use, every requirement is verified by a test or an analysis, and\n\
             the code and tests cited exist.\n",
        );
        if !self.structure.trim().is_empty() {
            let _ = write!(d, "\n## Control structure\n\n{}\n", self.structure.trim());
        }
        let cell = |s: &str| s.replace('|', "\\|");
        let ids = |l: &[String]| l.join(", ");
        let table =
            |d: &mut String, title: &str, kind: &str, head: &[&str], row: &dyn Fn(&str, &Item) -> Vec<String>| {
                let _ = write!(d, "\n## {title}\n\n");
                let rows: Vec<_> = self.items.iter().filter(|(k, _)| k.0 == kind).collect();
                if rows.is_empty() {
                    d.push_str("None yet.\n");
                    return;
                }
                let _ = writeln!(d, "| {} |", head.join(" | "));
                let _ = writeln!(d, "|{}", "---|".repeat(head.len()));
                for (key, item) in rows {
                    let cells: Vec<String> = row(&id_text(key), item).iter().map(|c| cell(c)).collect();
                    let _ = writeln!(d, "| {} |", cells.join(" | "));
                }
            };
        table(&mut d, "Hazards", "H", &["Id", "Hazard"], &|id, i| vec![id.into(), i.text("text").into()]);
        table(&mut d, "Unsafe control actions", "UCA", &["Id", "Action", "Hazards"], &|id, i| {
            vec![id.into(), i.text("text").into(), ids(i.list("hazards"))]
        });
        table(
            &mut d,
            "Failure modes",
            "FM",
            &["Id", "Module", "Failure", "Effect", "Detection", "Leads to"],
            &|id, i| {
                vec![
                    id.into(),
                    format!("`{}`", i.text("module")),
                    i.text("failure").into(),
                    i.text("effect").into(),
                    i.text("detection").into(),
                    ids(i.list("hazards")),
                ]
            },
        );
        table(
            &mut d,
            "Requirements",
            "SR",
            &["Id", "Requirement", "Controls", "From", "Code", "Verified by"],
            &|id, i| {
                let mut verified: Vec<String> = self
                    .tags
                    .iter()
                    .filter(|t| t.ids.iter().any(|x| x == id))
                    .map(|t| format!("`{}` ({})", t.test, t.file))
                    .collect();
                if !i.text("analysis").is_empty() {
                    verified.push(format!("Analysis: {}", i.text("analysis")));
                }
                let code: Vec<String> = i.list("code").iter().map(|c| format!("`{c}`")).collect();
                vec![
                    id.into(),
                    i.text("text").into(),
                    ids(i.list("controls")),
                    ids(i.list("from")),
                    code.join("<br>"),
                    verified.join("<br>"),
                ]
            },
        );
        table(
            &mut d,
            "Assumptions of use",
            "AoU",
            &["Id", "Assumption", "Controls", "Covered by", "How", "Evidence", "When it does not hold"],
            &|id, i| {
                let evidence: Vec<String> = i
                    .list("evidence")
                    .iter()
                    .map(|e| if id_of(e, &VERIFIED).is_some() { e.clone() } else { format!("`{e}`") })
                    .collect();
                vec![
                    id.into(),
                    i.text("text").into(),
                    ids(i.list("controls")),
                    ids(i.list("covered")),
                    i.text("method").into(),
                    evidence.join("<br>"),
                    i.text("consequence").into(),
                ]
            },
        );
        table(
            &mut d,
            "Coverage exceptions",
            "CE",
            &["Id", "File", "Condition", "Never", "Why", "Shown by"],
            &|id, i| {
                let shown: Vec<String> = i.list("shown_by").iter().map(|t| format!("`{t}`")).collect();
                vec![
                    id.into(),
                    format!("`{}`", i.text("file")),
                    format!("`{}`", i.text("condition")),
                    i.text("never").into(),
                    format!("{}: {}", i.text("kind"), i.text("reason")),
                    shown.join("<br>"),
                ]
            },
        );
        let verified = |id: &str, i: &Item| {
            let mut v: Vec<String> = self
                .tags
                .iter()
                .filter(|t| t.ids.iter().any(|x| x == id))
                .map(|t| format!("`{}` ({})", t.test, t.file))
                .collect();
            if !i.text("analysis").is_empty() {
                v.push(format!("Analysis: {}", i.text("analysis")));
            }
            v.join("<br>")
        };
        table(&mut d, "Tools", "TL", &["Id", "Tool", "Class", "How it is trusted", "Shown by"], &|id, i| {
            vec![
                id.into(),
                format!("`{}`", i.text("name")),
                i.text("class").into(),
                i.text("trust").into(),
                verified(id, i),
            ]
        });
        table(
            &mut d,
            "Rules of crom check",
            "CK",
            &["Id", "Finding", "What it finds", "Code", "Shown by"],
            &|id, i| {
                let code: Vec<String> = i.list("code").iter().map(|c| format!("`{c}`")).collect();
                vec![id.into(), i.text("finding").into(), i.text("text").into(), code.join("<br>"), verified(id, i)]
            },
        );
        d
    }
}

// A coverage exception names a condition that is in its file, says which way it is never
// taken, and why; one reached only by an interleaving names the tests that show it.
fn exception_errors(root: &Path, id: &str, item: &Item) -> Vec<String> {
    let mut errors = Vec::new();
    match std::fs::read_to_string(root.join(item.text("file"))) {
        Ok(text) if text.contains(item.text("condition")) => {}
        Ok(_) => errors.push(format!("{id}: {} has no '{}'", item.text("file"), item.text("condition"))),
        Err(e) => errors.push(format!("{id}: {}: {e}", item.text("file"))),
    }
    if !["true", "false"].contains(&item.text("never")) {
        errors.push(format!("{id}.never is 'true' or 'false', not '{}'", item.text("never")));
    }
    if !EXCEPTION_KINDS.contains(&item.text("kind")) {
        errors.push(format!("{id}.kind is one of {}, not '{}'", EXCEPTION_KINDS.join(", "), item.text("kind")));
    }
    if ["interleaving", "outside"].contains(&item.text("kind")) && item.list("shown_by").is_empty() {
        errors.push(format!("{id} is an {}: say which tests show it (shown_by)", item.text("kind")));
    }
    for test in item.list("shown_by") {
        if !test_is_there(root, test) {
            errors.push(format!("{id}.shown_by: no test '{test}' (path::name)"));
        }
    }
    errors
}

// `path::name`: a test `name` in the file `path`, from the root of the repository.
fn test_is_there(root: &Path, test: &str) -> bool {
    test.split_once("::").is_some_and(|(path, name)| {
        std::fs::read_to_string(root.join(path)).is_ok_and(|t| t.lines().any(|l| test_name(l).as_deref() == Some(name)))
    })
}

// `path#name`: the file is there, from the root of the repository, and defines `name`.
fn code_is_there(root: &Path, code: &str) -> Result<(), String> {
    let Some((path, name)) = code.split_once('#') else {
        return Err(format!("'{code}' is not 'path#function'"));
    };
    let text = std::fs::read_to_string(root.join(path)).map_err(|e| format!("{path}: {e}"))?;
    let defines = |line: &str| {
        let line = line.trim_start();
        ["fn ", "def ", "function "].iter().any(|start| {
            line.split(start)
                .nth(1)
                .is_some_and(|rest| rest.strip_prefix(name).is_some_and(|after| after.starts_with(['(', '<', ' '])))
                && !line.starts_with("//")
        }) || line.split_once(&format!(" {name}(")).is_some_and(|(before, _)| !before.contains(['=', ';', '/']))
    };
    if text.lines().any(defines) {
        Ok(())
    } else {
        Err(format!("{path} defines no '{name}'"))
    }
}

// The tests under `root` that say what they verify, in every language: `// Verifies SR-1.`,
// `# Verifies SR-1, SR-2.`, then the test within the next lines.
fn tags_in(file: &str, text: &str) -> Result<Vec<Tag>, String> {
    let lines: Vec<&str> = text.lines().collect();
    let mut found = Vec::new();
    for (at, line) in lines.iter().enumerate() {
        let line = line.trim();
        let Some(rest) = ["// ", "# ", "-- "].iter().find_map(|c| line.strip_prefix(c)) else { continue };
        let Some(list) = rest.strip_prefix("Verifies ") else { continue };
        let Some(list) = list.strip_suffix('.') else {
            return Err(format!("{file}:{}: write 'Verifies SR-1, SR-2.'", at + 1));
        };
        let ids: Vec<String> = list.split(", ").map(str::to_string).collect();
        if ids.iter().any(|id| id_of(id, &VERIFIED).is_none()) {
            return Err(format!(
                "{file}:{}: '{list}' is not a list of requirements (SR-n), tools (TL-n) or rules (CK-n)",
                at + 1
            ));
        }
        let test = lines[at + 1..].iter().take(6).find_map(|l| test_name(l));
        let Some(test) = test else {
            return Err(format!("{file}:{}: 'Verifies' is not right above a test", at + 1));
        };
        found.push(Tag { file: file.to_string(), line: at + 1, test, ids });
    }
    Ok(found)
}

// The name of the test a line starts, in Rust, Python, C++ (GoogleTest) or TypeScript.
fn test_name(line: &str) -> Option<String> {
    let line = line.trim();
    let word = |s: &str| s.chars().take_while(|c| c.is_alphanumeric() || *c == '_').collect::<String>();
    for start in ["fn ", "def ", "async fn ", "pub fn "] {
        if let Some(rest) = line.strip_prefix(start) {
            return Some(word(rest)).filter(|w| !w.is_empty());
        }
    }
    for start in ["TEST(", "TEST_F("] {
        if let Some(rest) = line.strip_prefix(start) {
            let (suite, name) = rest.split_once(',')?;
            return Some(format!("{}.{}", suite.trim(), word(name.trim())));
        }
    }
    for start in ["test('", "it('", "test(\"", "it(\""] {
        if let Some(rest) = line.strip_prefix(start) {
            return rest.split_once(['\'', '"']).map(|(name, _)| name.to_string());
        }
    }
    None
}

// What is not the code of CROM: built things, vendored code, the history.
const SKIPPED: [&str; 10] =
    ["target", "target-loom", "vendor", "build", "install", "log", "node_modules", ".git", "media", ".pixi"];
const SOURCES: [&str; 11] = ["rs", "py", "c", "h", "cpp", "hpp", "ts", "adb", "ads", "cc", "js"];

fn sources(dir: &Path, into: &mut Vec<PathBuf>) {
    let Ok(entries) = std::fs::read_dir(dir) else { return };
    let mut entries: Vec<_> = entries.flatten().map(|e| e.path()).collect();
    entries.sort();
    for path in entries {
        let name = path.file_name().and_then(|n| n.to_str()).unwrap_or_default();
        if path.is_dir() {
            if !SKIPPED.contains(&name) && !name.starts_with('.') {
                sources(&path, into);
            }
        } else if path.extension().and_then(|e| e.to_str()).is_some_and(|e| SOURCES.contains(&e)) {
            into.push(path);
        }
    }
}

fn repository() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../..").canonicalize().unwrap()
}

fn evidence_of(root: &Path) -> Evidence {
    let mut evidence = Evidence::default();
    for (file, kinds) in FILES {
        let text =
            std::fs::read_to_string(root.join("safety").join(file)).unwrap_or_else(|e| panic!("safety/{file}: {e}"));
        evidence.read(file, kinds, &text).unwrap_or_else(|e| panic!("safety/{e}"));
    }
    evidence.structure = std::fs::read_to_string(root.join("safety/control-structure.md"))
        .unwrap_or_else(|e| panic!("safety/control-structure.md: {e}"));
    assert!(
        !evidence.structure.lines().any(|l| l.starts_with("# ") || l.starts_with("## ")),
        "safety/control-structure.md goes under a heading of the document: its own start at ###"
    );
    let mut files = Vec::new();
    sources(root, &mut files);
    for path in files {
        let Ok(text) = std::fs::read_to_string(&path) else { continue };
        if !text.contains("Verifies ") {
            continue;
        }
        let file = path.strip_prefix(root).unwrap().display().to_string();
        evidence.tags.extend(tags_in(&file, &text).unwrap_or_else(|e| panic!("{e}")));
    }
    evidence
}

// The safety manual explains every assumption of use, and only those there are.
fn manual_gaps(evidence: &Evidence, manual: &str) -> Vec<String> {
    let mut cited = BTreeSet::new();
    for (at, _) in manual.match_indices("AoU-") {
        let digits: String = manual[at + 4..].chars().take_while(char::is_ascii_digit).collect();
        cited.insert(format!("AoU-{digits}"));
    }
    let there: BTreeSet<String> = evidence.items.keys().filter(|k| k.0 == "AoU").map(id_text).collect();
    let mut gaps: Vec<String> =
        there.difference(&cited).map(|id| format!("the manual does not explain {id}")).collect();
    gaps.extend(cited.difference(&there).map(|id| format!("the manual cites {id}, which is not an assumption of use")));
    gaps
}

#[test]
fn the_safety_evidence_is_complete_and_its_document_says_it() {
    let root = repository();
    // A package built alone (the buildfarm) has only its own directory: the evidence is
    // that of the repository.
    if !root.join("safety").is_dir() {
        eprintln!("no safety/ in {}: not the repository, nothing to check", root.display());
        return;
    }
    let evidence = evidence_of(&root);
    let errors = evidence.check(&root);
    assert!(errors.is_empty(), "the safety evidence has gaps:\n  {}", errors.join("\n  "));
    let manual = std::fs::read_to_string(root.join("docs/safety-manual.md")).unwrap();
    assert_eq!(
        manual_gaps(&evidence, &manual),
        Vec::<String>::new(),
        "docs/safety-manual.md and safety/assumptions.yaml disagree"
    );
    let document = evidence.document();
    let kept = root.join("docs/safety-analysis.md");
    if std::env::var_os("CROM_SAFETY_WRITE").is_some() {
        std::fs::write(&kept, &document).unwrap();
    }
    let was = std::fs::read_to_string(&kept).unwrap_or_default();
    assert!(
        was == document,
        "docs/safety-analysis.md does not say what safety/ and the tests say: write it again with \
         CROM_SAFETY_WRITE=1 cargo test -p crom --test safety_trace"
    );
}

// The checker itself, on evidence made up here.

fn made_up(files: &[(&str, &str)]) -> Result<Evidence, String> {
    let mut evidence = Evidence::default();
    for (file, text) in files {
        let kinds = FILES.iter().find(|(f, _)| f == file).unwrap().1;
        evidence.read(file, kinds, text)?;
    }
    Ok(evidence)
}

const HAZARDS: &str = "H-1:\n  text: \"the robot moves on old data\"\nUCA-1:\n  text: \"a stale value is given as fresh\"\n  hazards: [H-1]\n";
const FMEA: &str = "FM-1:\n  module: crom-shm/reader\n  failure: \"a torn read\"\n  effect: \"a value never written\"\n  detection: \"the sequence changes\"\n  hazards: [UCA-1]\n";
const REQUIREMENTS: &str = "SR-1:\n  text: \"a read is whole or retried\"\n  controls: [UCA-1, FM-1]\n  from: [D-3]\n  code: [\"crom/crates/crom/tests/safety_trace.rs#code_is_there\"]\n";

fn complete() -> Evidence {
    let mut e =
        made_up(&[("hazards.yaml", HAZARDS), ("fmea.yaml", FMEA), ("requirements.yaml", REQUIREMENTS)]).unwrap();
    e.tags = tags_in("t.rs", "// Verifies SR-1.\n#[test]\nfn a_read_is_whole() {}\n").unwrap();
    e
}

#[test]
fn complete_evidence_has_no_gaps_and_is_written_in_tables() {
    let e = complete();
    assert_eq!(e.check(&repository()), Vec::<String>::new());
    let d = e.document();
    assert!(d.contains("| H-1 | the robot moves on old data |"), "{d}");
    assert!(d.contains("| UCA-1 | a stale value is given as fresh | H-1 |"), "{d}");
    assert!(d.contains("| FM-1 | `crom-shm/reader` | a torn read |"), "{d}");
    assert!(d.contains("| SR-1 | a read is whole or retried | UCA-1, FM-1 | D-3 |"), "{d}");
    assert!(d.contains("`a_read_is_whole` (t.rs)"), "{d}");
    assert!(d.contains("## Assumptions of use\n\nNone yet."), "{d}");
}

#[test]
fn what_goes_wrong_and_is_controlled_by_nothing_is_a_gap() {
    let mut e = complete();
    e.items.remove(&("SR".to_string(), 1));
    let errors = e.check(&repository());
    assert!(errors.iter().any(|x| x == "UCA-1 is controlled by no requirement and no assumption of use"), "{errors:?}");
    assert!(errors.iter().any(|x| x == "FM-1 is controlled by no requirement and no assumption of use"), "{errors:?}");
    assert!(
        errors.iter().any(|x| x.contains("says it verifies SR-1, which is not a requirement, tool or rule")),
        "{errors:?}"
    );
    // An assumption of use controls as a requirement does.
    let aou = "AoU-1:\n  text: \"the integrator declares freshness\"\n  controls: [UCA-1, FM-1]\n  covered: [integrator]\n  method: m\n  consequence: c\n";
    e.read("assumptions.yaml", &["AoU"], aou).unwrap();
    e.tags.clear();
    assert_eq!(e.check(&repository()), Vec::<String>::new());
    // A hazard nothing leads to and nothing controls is a gap.
    e.read("hazards.yaml", &["H", "UCA"], "H-2:\n  text: \"alone\"\n").unwrap();
    assert_eq!(e.check(&repository()), vec!["H-2 is controlled by nothing, and no UCA or FM leads to it"]);
}

#[test]
fn a_requirement_without_a_test_or_an_analysis_is_a_gap() {
    let mut e = complete();
    e.tags.clear();
    assert_eq!(e.check(&repository()), vec!["SR-1 is verified by no test (`// Verifies SR-1.`) and has no analysis"]);
    let analysed = format!("{REQUIREMENTS}  analysis: \"the model checker shows it\"\n");
    e.read("requirements.yaml", &["SR"], &analysed).unwrap();
    assert_eq!(e.check(&repository()), Vec::<String>::new());
    assert!(e.document().contains("Analysis: the model checker shows it"));
}

#[test]
fn a_citation_of_what_is_not_there_or_of_the_wrong_kind_is_an_error() {
    let mut e = complete();
    let wrong = "SR-1:\n  text: t\n  controls: [UCA-9, SR-1, AoU-1]\n  code: [\"crom/nothing.rs#x\", \"crom/crates/crom/tests/safety_trace.rs#nothing_by_this_name\", \"no_hash\"]\n";
    e.read("requirements.yaml", &["SR"], wrong).unwrap();
    let errors = e.check(&repository());
    for expected in [
        "SR-1.controls cites UCA-9, which is not a H or UCA or FM there is",
        "SR-1.controls cites SR-1, which is not a H or UCA or FM there is",
        "SR-1.controls cites AoU-1, which is not a H or UCA or FM there is",
        "SR-1.code: crom/nothing.rs: No such file or directory (os error 2)",
        "SR-1.code: crom/crates/crom/tests/safety_trace.rs defines no 'nothing_by_this_name'",
        "SR-1.code: 'no_hash' is not 'path#function'",
    ] {
        assert!(errors.iter().any(|x| x == expected), "missing '{expected}' in {errors:?}");
    }
    let wrong_hazard = "UCA-1:\n  text: t\n  hazards: [FM-1]\n";
    e.read("hazards.yaml", &["H", "UCA"], wrong_hazard).unwrap();
    assert!(e.check(&repository()).iter().any(|x| x == "UCA-1.hazards cites FM-1, which is not a H there is"));
}

#[test]
fn a_file_that_is_not_as_its_kind_says_is_refused_naming_where() {
    let refused = |file: &str, text: &str| made_up(&[(file, text)]).unwrap_err();
    assert_eq!(
        refused("fmea.yaml", "SR-1:\n  text: t\n"),
        "fmea.yaml: 'SR-1' is not an identifier this file holds (FM)"
    );
    assert_eq!(
        refused("hazards.yaml", "H-01:\n  text: t\n"),
        "hazards.yaml: 'H-01' is not an identifier this file holds (H, UCA)"
    );
    assert_eq!(
        refused("hazards.yaml", "H-0:\n  text: t\n"),
        "hazards.yaml: 'H-0' is not an identifier this file holds (H, UCA)"
    );
    assert_eq!(refused("hazards.yaml", "H-1: plain\n"), "hazards.yaml: H-1 has no fields");
    assert_eq!(
        refused("hazards.yaml", "H-1:\n  text: t\n  txt: typo\n"),
        "hazards.yaml: H-1 has a field 'txt' that a H does not have"
    );
    assert_eq!(refused("hazards.yaml", "UCA-1:\n  text: t\n"), "hazards.yaml: UCA-1 has no 'hazards'");
    assert_eq!(
        refused("hazards.yaml", "UCA-1:\n  text: t\n  hazards: H-1\n"),
        "hazards.yaml: UCA-1.hazards must be a list, not empty"
    );
    assert_eq!(
        refused("hazards.yaml", "UCA-1:\n  text: t\n  hazards: []\n"),
        "hazards.yaml: UCA-1.hazards must be a list, not empty"
    );
    assert_eq!(refused("hazards.yaml", "H-1:\n  text: [a]\n"), "hazards.yaml: H-1.text must be a text, not empty");
    assert_eq!(refused("hazards.yaml", "H-1:\n  text: \"\"\n"), "hazards.yaml: H-1.text must be a text, not empty");
    assert_eq!(
        refused("hazards.yaml", "H-1:\n  text: t\nH-1:\n  text: u\n"),
        "hazards.yaml: line 3: 'H-1' is there twice"
    );
    assert_eq!(refused("hazards.yaml", "- H-1\n"), "hazards.yaml: expected names, not a list");
    // Only comments: nothing yet, which is not an error.
    assert!(made_up(&[("hazards.yaml", "# nothing yet\n")]).unwrap().items.is_empty());
}

#[test]
fn tests_say_what_they_verify_in_every_language() {
    let tags =
        |text: &str| tags_in("f", text).map(|t| t.into_iter().map(|t| (t.test, t.ids, t.line)).collect::<Vec<_>>());
    let ids = |l: &[&str]| l.iter().map(|s| (*s).to_string()).collect::<Vec<_>>();
    assert_eq!(
        tags("// Verifies SR-1.\n#[test]\nfn rust_one() {}\n"),
        Ok(vec![("rust_one".into(), ids(&["SR-1"]), 1)])
    );
    assert_eq!(
        tags("x\n    # Verifies SR-2, SR-10.\n    def test_python(self):\n"),
        Ok(vec![("test_python".into(), ids(&["SR-2", "SR-10"]), 2)])
    );
    assert_eq!(
        tags("// Verifies SR-3.\nTEST(Store, cpp_one)\n"),
        Ok(vec![("Store.cpp_one".into(), ids(&["SR-3"]), 1)])
    );
    assert_eq!(tags("// Verifies SR-4.\ntest('a ts one', () => {\n"), Ok(vec![("a ts one".into(), ids(&["SR-4"]), 1)]));
    assert_eq!(
        tags("-- Verifies SR-5.\n   procedure Ada_One is\n"),
        Err("f:1: 'Verifies' is not right above a test".into())
    );
    assert_eq!(tags("// Verifies SR-1\nfn x() {}\n"), Err("f:1: write 'Verifies SR-1, SR-2.'".into()));
    assert_eq!(
        tags("// Verifies SR-1,SR-2.\nfn x() {}\n"),
        Err("f:1: 'SR-1,SR-2' is not a list of requirements (SR-n), tools (TL-n) or rules (CK-n)".into())
    );
    assert_eq!(
        tags("// Verifies H-1.\nfn x() {}\n"),
        Err("f:1: 'H-1' is not a list of requirements (SR-n), tools (TL-n) or rules (CK-n)".into())
    );
    assert_eq!(
        tags("// Verifies SR-1.\n\n\n\n\n\n\nfn too_far() {}\n"),
        Err("f:1: 'Verifies' is not right above a test".into())
    );
    // Words in a sentence are not a tag.
    assert_eq!(tags("// It verifies SR-1 too.\nfn x() {}\n"), Ok(vec![]));
}

#[test]
fn the_manual_explains_every_assumption_of_use_and_no_other() {
    let mut e = complete();
    let aou = "AoU-1:\n  text: t\n  covered: [runtime]\n  method: m\n  consequence: c\nAoU-2:\n  text: u\n  covered: [integrator]\n  method: m\n  consequence: c\n";
    e.read("assumptions.yaml", &["AoU"], aou).unwrap();
    assert_eq!(manual_gaps(&e, "| AoU-1 | a |\n| AoU-2 | b |\n"), Vec::<String>::new());
    assert_eq!(
        manual_gaps(&e, "| AoU-1 | a |\nsee AoU-7.\n"),
        vec!["the manual does not explain AoU-2", "the manual cites AoU-7, which is not an assumption of use"]
    );
}

#[test]
fn a_coverage_exception_names_what_is_there_and_why() {
    let root = repository();
    let me = "crom/crates/crom/tests/safety_trace.rs";
    let mut e = complete();
    let good = format!(
        "CE-1:\n  file: \"{me}\"\n  condition: \"fn exception_errors\"\n  never: \"true\"\n  kind: interleaving\n  reason: r\n  shown_by: [\"{me}::a_coverage_exception_names_what_is_there_and_why\"]\n"
    );
    e.read("coverage_exceptions.yaml", &["CE"], &good).unwrap();
    assert_eq!(e.check(&root), Vec::<String>::new());
    assert!(e.document().contains(
        "| CE-1 | `crom/crates/crom/tests/safety_trace.rs` | `fn exception_errors` | true | interleaving: r |"
    ));
    // Made here, so that the text is not in this file.
    let absent = ["absent", "condition", "text"].join("-");
    let bad = format!(
        "CE-1:\n  file: \"{me}\"\n  condition: \"{absent}\"\n  never: maybe\n  kind: luck\n  reason: r\n\
         CE-2:\n  file: nowhere.rs\n  condition: c\n  never: \"false\"\n  kind: interleaving\n  reason: r\n\
         CE-3:\n  file: \"{me}\"\n  condition: \"fn exception_errors\"\n  never: \"false\"\n  kind: system\n  reason: r\n  shown_by: [\"{me}::not_a_test\"]\n"
    );
    e.read("coverage_exceptions.yaml", &["CE"], &bad).unwrap();
    let errors = e.check(&root);
    for expected in [
        format!("CE-1: {me} has no '{absent}'"),
        "CE-1.never is 'true' or 'false', not 'maybe'".to_string(),
        "CE-1.kind is one of interleaving, system, defensive, outside, not 'luck'".to_string(),
        "CE-2: nowhere.rs: No such file or directory (os error 2)".to_string(),
        "CE-2 is an interleaving: say which tests show it (shown_by)".to_string(),
        format!("CE-3.shown_by: no test '{me}::not_a_test' (path::name)"),
    ] {
        assert!(errors.contains(&expected), "missing '{expected}' in {errors:?}");
    }
}

#[test]
fn a_tool_and_its_rules_are_of_a_class_and_shown_by_tests() {
    let me = "crom/crates/crom/tests/safety_trace.rs";
    let mut e = complete();
    let tools = format!(
        "TL-1:\n  name: crom check\n  class: T2\n  trust: \"each rule shown\"\n  analysis: \"a\"\n\
         CK-1:\n  tool: [TL-1]\n  finding: error\n  text: \"two writers\"\n  code: [\"{me}#tags_in\"]\n"
    );
    e.read("tools.yaml", &["TL", "CK"], &tools).unwrap();
    // A rule is never argued: without a test that makes its error happen, a gap.
    assert_eq!(
        e.check(&repository()),
        vec!["CK-1 is shown by no test that makes its error happen (`// Verifies CK-1.`)"]
    );
    e.tags.extend(tags_in("c.rs", "// Verifies CK-1.\n#[test]\nfn two_writers_are_found() {}\n").unwrap());
    assert_eq!(e.check(&repository()), Vec::<String>::new());
    let d = e.document();
    assert!(d.contains("| TL-1 | `crom check` | T2 | each rule shown | Analysis: a |"), "{d}");
    assert!(d.contains("| CK-1 | error | two writers |"), "{d}");
    let wrong = "TL-1:\n  name: x\n  class: T4\n  trust: t\n  analysis: a\nCK-1:\n  tool: [TL-9]\n  finding: maybe\n  text: t\n  code: [\"nowhere.rs#x\"]\n";
    e.read("tools.yaml", &["TL", "CK"], wrong).unwrap();
    let errors = e.check(&repository());
    for expected in [
        "TL-1.class is T1, T2 or T3 (IEC 61508-3), not 'T4'",
        "CK-1.finding is error or warning, not 'maybe'",
        "CK-1.tool cites TL-9, which is not a TL there is",
        "CK-1.code: nowhere.rs: No such file or directory (os error 2)",
    ] {
        assert!(errors.iter().any(|x| x == expected), "missing '{expected}' in {errors:?}");
    }
}

#[test]
fn code_is_found_by_its_definition_not_by_a_mention() {
    let root = repository();
    let me = "crom/crates/crom/tests/safety_trace.rs";
    assert_eq!(code_is_there(&root, &format!("{me}#tags_in")), Ok(()));
    assert_eq!(code_is_there(&root, &format!("{me}#evidence_of")), Ok(()));
    // `test_name` is defined; `test_nam` is only the start of a name.
    assert_eq!(code_is_there(&root, &format!("{me}#test_name")), Ok(()));
    assert!(code_is_there(&root, &format!("{me}#test_nam")).is_err());
    // Python and C: by their definitions.
    let py = "crom_py/crom/__init__.py";
    if root.join(py).exists() {
        let text = std::fs::read_to_string(root.join(py)).unwrap();
        let def = text.lines().find_map(|l| l.strip_prefix("def ")).and_then(|r| r.split('(').next());
        if let Some(def) = def {
            assert_eq!(code_is_there(&root, &format!("{py}#{def}")), Ok(()));
        }
    }
    assert_eq!(code_is_there(&root, "crom/crates/crom-sys/include/crom/crom.h#crom_options_default"), Ok(()));
}

#[test]
fn an_assumption_of_use_says_how_it_is_covered_and_its_evidence_is_there() {
    let root = repository();
    let me = "crom/crates/crom/tests/safety_trace.rs";
    let mut e = complete();
    let good = format!(
        "AoU-1:\n  text: t\n  controls: [UCA-1]\n  covered: [check, runtime, integrator]\n  method: \"how\"\n  \
         evidence: [SR-1, \"{me}::an_assumption_of_use_says_how_it_is_covered_and_its_evidence_is_there\"]\n  \
         consequence: \"what then\"\n"
    );
    e.read("assumptions.yaml", &["AoU"], &good).unwrap();
    assert_eq!(e.check(&root), Vec::<String>::new());
    let d = e.document();
    assert!(d.contains("| Id | Assumption | Controls | Covered by | How | Evidence | When it does not hold |"), "{d}");
    assert!(d.contains("| AoU-1 | t | UCA-1 | check, runtime, integrator | how | SR-1<br>`crom/crates/crom/tests/safety_trace.rs::an_assumption"), "{d}");
    assert!(d.contains("| what then |"), "{d}");
    // Each of what it must say is required.
    for missing in ["covered", "method", "consequence"] {
        let text: String =
            good.lines().filter(|l| !l.trim_start().starts_with(missing)).map(|l| format!("{l}\n")).collect();
        assert_eq!(
            made_up(&[("assumptions.yaml", &text)]).unwrap_err(),
            format!("assumptions.yaml: AoU-1 has no '{missing}'")
        );
    }
    assert_eq!(
        made_up(&[("assumptions.yaml", "AoU-1:\n  text: t\n  covered: runtime\n  method: m\n  consequence: c\n")])
            .unwrap_err(),
        "assumptions.yaml: AoU-1.covered must be a list, not empty"
    );
    // A way of covering that is not one, and evidence that is not there.
    let bad = format!(
        "AoU-1:\n  text: t\n  controls: [UCA-1]\n  covered: [hope, runtime]\n  method: m\n  \
         evidence: [SR-9, CK-1, \"{me}::not_a_test\", \"nowhere.rs::x\", H-1]\n  consequence: c\n"
    );
    e.read("assumptions.yaml", &["AoU"], &bad).unwrap();
    let errors = e.check(&root);
    for expected in [
        "AoU-1.covered: 'hope' is not one of check, deploy, runtime, integrator".to_string(),
        "AoU-1.evidence cites SR-9, which is not a requirement, tool or rule there is".to_string(),
        "AoU-1.evidence cites CK-1, which is not a requirement, tool or rule there is".to_string(),
        format!("AoU-1.evidence: '{me}::not_a_test' is neither SR-n, TL-n, CK-n nor a test (path::name)"),
        "AoU-1.evidence: 'nowhere.rs::x' is neither SR-n, TL-n, CK-n nor a test (path::name)".to_string(),
        "AoU-1.evidence: 'H-1' is neither SR-n, TL-n, CK-n nor a test (path::name)".to_string(),
    ] {
        assert!(errors.contains(&expected), "missing '{expected}' in {errors:?}");
    }
}

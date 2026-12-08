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

//! Finds interface files and resolves types across packages.

use crate::{
    parse_action, parse_msg, parse_srv, BaseType, Error, IndividualTypeDescription, InterfaceKind, MessageSpec,
    TypeDescription, TypeHash, TypeName,
};
use std::collections::BTreeMap;
use std::path::PathBuf;

/// Where interface files come from.
pub trait Source {
    /// Text of `<package>/<kind>/<name>.<kind>`, or `None` if it does not exist.
    fn read(&self, package: &str, kind: InterfaceKind, name: &str) -> Option<String>;
}

/// Interface files installed under `<prefix>/share/<package>/<kind>/`.
#[derive(Debug, Clone, Default)]
pub struct ShareDirs {
    dirs: Vec<PathBuf>,
}

impl ShareDirs {
    /// Uses the given `share` directories, searched in order.
    pub fn new(dirs: impl IntoIterator<Item = PathBuf>) -> Self {
        ShareDirs { dirs: dirs.into_iter().collect() }
    }

    /// `share` directories of `AMENT_PREFIX_PATH` and `CONDA_PREFIX` that exist.
    pub fn from_env() -> Self {
        let ament = std::env::var("AMENT_PREFIX_PATH").unwrap_or_default();
        let conda = std::env::var("CONDA_PREFIX").unwrap_or_default();
        Self::from_prefixes(&ament, &conda)
    }

    // Split out so tests do not have to touch the process environment.
    fn from_prefixes(ament_prefix_path: &str, conda_prefix: &str) -> Self {
        let mut dirs: Vec<PathBuf> = Vec::new();
        for prefix in ament_prefix_path.split(':').chain(std::iter::once(conda_prefix)) {
            if prefix.is_empty() {
                continue;
            }
            let share = PathBuf::from(prefix).join("share");
            if share.is_dir() && !dirs.contains(&share) {
                dirs.push(share);
            }
        }
        ShareDirs { dirs }
    }

    /// The directories searched.
    pub fn dirs(&self) -> &[PathBuf] {
        &self.dirs
    }

    /// Every interface file found, sorted, without duplicates.
    pub fn list(&self) -> Vec<TypeName> {
        let mut out = Vec::new();
        for share in &self.dirs {
            let Ok(pkgs) = std::fs::read_dir(share) else { continue };
            for pkg in pkgs.flatten() {
                let Some(pkg_name) = pkg.file_name().to_str().map(str::to_string) else { continue };
                for kind in [InterfaceKind::Msg, InterfaceKind::Srv, InterfaceKind::Action] {
                    let Ok(files) = std::fs::read_dir(pkg.path().join(kind.as_str())) else { continue };
                    for file in files.flatten() {
                        let path = file.path();
                        if path.extension().and_then(|e| e.to_str()) != Some(kind.as_str()) {
                            continue;
                        }
                        let Some(stem) = path.file_stem().and_then(|s| s.to_str()) else { continue };
                        if let Ok(t) = TypeName::parse(&format!("{}/{}/{}", pkg_name, kind.as_str(), stem)) {
                            out.push(t);
                        }
                    }
                }
            }
        }
        out.sort();
        out.dedup();
        out
    }
}

impl Source for ShareDirs {
    fn read(&self, package: &str, kind: InterfaceKind, name: &str) -> Option<String> {
        self.dirs.iter().find_map(|share| {
            let path = share.join(package).join(kind.as_str()).join(format!("{}.{}", name, kind.as_str()));
            std::fs::read_to_string(path).ok()
        })
    }
}

/// Interface texts held in memory, keyed by `pkg/kind/Name`.
#[derive(Debug, Clone, Default)]
pub struct MemorySource {
    files: BTreeMap<String, String>,
}

impl MemorySource {
    /// Empty source.
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds or replaces an interface file.
    pub fn insert(&mut self, full_name: &str, text: &str) -> &mut Self {
        self.files.insert(full_name.to_string(), text.to_string());
        self
    }
}

impl Source for MemorySource {
    fn read(&self, package: &str, kind: InterfaceKind, name: &str) -> Option<String> {
        self.files.get(&format!("{}/{}/{}", package, kind.as_str(), name)).cloned()
    }
}

/// Loads, caches and resolves interfaces from a [`Source`].
#[derive(Debug)]
pub struct Registry<S> {
    source: S,
    specs: BTreeMap<String, MessageSpec>,
}

impl<S: Source> Registry<S> {
    /// Empty registry over a source.
    pub fn new(source: S) -> Self {
        Registry { source, specs: BTreeMap::new() }
    }

    /// The underlying source.
    pub fn source(&self) -> &S {
        &self.source
    }

    /// Structure of a type; derived names such as `pkg/srv/Name_Request` are accepted.
    pub fn spec(&mut self, full_name: &str) -> Result<&MessageSpec, Error> {
        if !self.specs.contains_key(full_name) {
            self.load(full_name)?;
        }
        self.specs.get(full_name).ok_or_else(|| Error::NotFound(full_name.to_string()))
    }

    // Parses the file that defines `full_name` and caches everything it defines.
    fn load(&mut self, full_name: &str) -> Result<(), Error> {
        let t = TypeName::parse(full_name)?;
        let base = t.base_name();
        if t.kind == InterfaceKind::Msg && base != t.name {
            return Err(Error::InvalidTypeName(full_name.to_string()));
        }
        let text = self.source.read(&t.package, t.kind, base).ok_or_else(|| Error::NotFound(full_name.to_string()))?;
        let specs = match t.kind {
            InterfaceKind::Msg => vec![parse_msg(&t.package, base, &text)?],
            InterfaceKind::Srv => parse_srv(&t.package, base, &text)?.into_specs(),
            InterfaceKind::Action => parse_action(&t.package, base, &text)?.into_specs(),
        };
        for s in specs {
            self.specs.insert(s.name.clone(), s);
        }
        Ok(())
    }

    /// Type description with all referenced types, as ROS 2 builds it.
    pub fn description(&mut self, full_name: &str) -> Result<TypeDescription, Error> {
        let main = IndividualTypeDescription::from_spec(self.spec(full_name)?);
        let mut referenced = BTreeMap::new();
        let mut stack = vec![full_name.to_string()];
        self.collect(&main, &mut referenced, &mut stack)?;
        Ok(TypeDescription { type_description: main, referenced_type_descriptions: referenced.into_values().collect() })
    }

    // Depth-first walk; `stack` is the current path, used to detect cycles.
    fn collect(
        &mut self,
        of: &IndividualTypeDescription,
        referenced: &mut BTreeMap<String, IndividualTypeDescription>,
        stack: &mut Vec<String>,
    ) -> Result<(), Error> {
        for field in &of.fields {
            let BaseType::Nested(name) = &field.ty.base else { continue };
            if stack.contains(name) {
                return Err(Error::Cycle(name.clone()));
            }
            if referenced.contains_key(name) {
                continue;
            }
            let nested = IndividualTypeDescription::from_spec(self.spec(name)?);
            referenced.insert(name.clone(), nested.clone());
            stack.push(name.clone());
            self.collect(&nested, referenced, stack)?;
            stack.pop();
        }
        Ok(())
    }

    /// `RIHS01` hash of a type.
    pub fn hash(&mut self, full_name: &str) -> Result<TypeHash, Error> {
        Ok(self.description(full_name)?.hash())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn source() -> MemorySource {
        let mut s = MemorySource::new();
        s.insert("a/msg/Leaf", "int32 x")
            .insert("a/msg/Mid", "Leaf leaf\nb/Other other")
            .insert("b/msg/Other", "a/Leaf[] leaves\nstring name")
            .insert("a/msg/Top", "Mid m\nLeaf l\nb/Other o")
            .insert("a/msg/Empty", "")
            .insert("a/srv/Do", "Leaf in\n---\nb/Other out")
            .insert("a/action/Go", "Leaf goal\n---\n---\nint8 pct")
            .insert("service_msgs/msg/ServiceEventInfo", "uint8 event_type")
            .insert("unique_identifier_msgs/msg/UUID", "uint8[16] uuid")
            .insert("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec");
        s
    }

    fn names(td: &TypeDescription) -> Vec<&str> {
        td.referenced_type_descriptions.iter().map(|t| t.type_name.as_str()).collect()
    }

    #[test]
    fn leaf_has_no_references() {
        let mut r = Registry::new(source());
        let td = r.description("a/msg/Leaf").unwrap();
        assert_eq!(td.type_description.type_name, "a/msg/Leaf");
        assert!(td.referenced_type_descriptions.is_empty());
    }

    #[test]
    fn references_are_transitive_sorted_and_unique() {
        let mut r = Registry::new(source());
        let td = r.description("a/msg/Top").unwrap();
        assert_eq!(names(&td), ["a/msg/Leaf", "a/msg/Mid", "b/msg/Other"]);
        // A diamond (Leaf reached three ways) is not a cycle.
        assert_eq!(names(&r.description("a/msg/Mid").unwrap()), ["a/msg/Leaf", "b/msg/Other"]);
    }

    #[test]
    fn description_is_deterministic_and_cached() {
        let mut r = Registry::new(source());
        let h1 = r.hash("a/msg/Top").unwrap();
        let h2 = r.hash("a/msg/Top").unwrap();
        let h3 = Registry::new(source()).hash("a/msg/Top").unwrap();
        assert_eq!(h1, h2);
        assert_eq!(h1, h3);
        assert_ne!(h1, r.hash("a/msg/Mid").unwrap());
    }

    #[test]
    fn nested_change_propagates_to_parents() {
        let mut changed = source();
        changed.insert("a/msg/Leaf", "int64 x");
        for t in ["a/msg/Leaf", "a/msg/Mid", "a/msg/Top", "b/msg/Other", "a/srv/Do", "a/action/Go"] {
            assert_ne!(
                Registry::new(source()).hash(t).unwrap(),
                Registry::new(changed.clone()).hash(t).unwrap(),
                "{t}"
            );
        }
        // An unrelated type keeps its hash.
        assert_eq!(
            Registry::new(source()).hash("a/msg/Empty").unwrap(),
            Registry::new(changed).hash("a/msg/Empty").unwrap()
        );
    }

    #[test]
    fn empty_message_resolves() {
        let mut r = Registry::new(source());
        let td = r.description("a/msg/Empty").unwrap();
        assert_eq!(td.type_description.fields.len(), 1);
        assert!(r.spec("a/msg/Empty").unwrap().fields.is_empty());
    }

    #[test]
    fn service_types() {
        let mut r = Registry::new(source());
        assert_eq!(
            names(&r.description("a/srv/Do").unwrap()),
            [
                "a/msg/Leaf",
                "a/srv/Do_Event",
                "a/srv/Do_Request",
                "a/srv/Do_Response",
                "b/msg/Other",
                "service_msgs/msg/ServiceEventInfo",
            ]
        );
        assert_eq!(names(&r.description("a/srv/Do_Request").unwrap()), ["a/msg/Leaf"]);
        // Derived types can be asked for first, on a fresh registry.
        let mut fresh = Registry::new(source());
        assert_eq!(fresh.spec("a/srv/Do_Response").unwrap().fields[0].name, "out");
        assert_eq!(fresh.spec("a/srv/Do_Event").unwrap().fields.len(), 3);
    }

    #[test]
    fn action_types() {
        let mut r = Registry::new(source());
        let td = r.description("a/action/Go").unwrap();
        // 12 derived structures + Leaf, UUID, Time and ServiceEventInfo.
        assert_eq!(names(&td).len(), 16);
        assert!(names(&td).contains(&"unique_identifier_msgs/msg/UUID"));
        assert!(names(&td).contains(&"a/action/Go_SendGoal_Event"));
        let mut fresh = Registry::new(source());
        assert_eq!(fresh.spec("a/action/Go_GetResult_Response").unwrap().fields[0].name, "status");
        // Empty result section gets the placeholder in its description.
        assert_eq!(fresh.description("a/action/Go_Result").unwrap().type_description.fields.len(), 1);
    }

    #[test]
    fn not_found_names_the_missing_type() {
        let mut s = source();
        s.insert("a/msg/Broken", "c/Missing m");
        let mut r = Registry::new(s);
        assert_eq!(r.description("a/msg/Nope"), Err(Error::NotFound("a/msg/Nope".into())));
        assert_eq!(r.description("a/msg/Broken"), Err(Error::NotFound("c/msg/Missing".into())));
        assert_eq!(r.spec("a/srv/Nope_Request").unwrap_err(), Error::NotFound("a/srv/Nope_Request".into()));
        // The file exists but does not define that derived type.
        assert_eq!(r.spec("a/srv/Do_Bogus").unwrap_err(), Error::NotFound("a/srv/Do_Bogus".into()));
        assert_eq!(r.spec("a/action/Go_Request").unwrap_err(), Error::NotFound("a/action/Go_Request".into()));
    }

    #[test]
    fn invalid_names() {
        let mut r = Registry::new(source());
        for bad in ["", "a/Leaf", "a/msg/leaf", "a/msg/Leaf_Request", "a/xyz/Leaf"] {
            assert_eq!(r.spec(bad).unwrap_err(), Error::InvalidTypeName(bad.into()), "{bad:?}");
        }
    }

    #[test]
    fn cycles_are_detected() {
        let mut s = MemorySource::new();
        s.insert("a/msg/Selfie", "Selfie[] again")
            .insert("a/msg/Ping", "Pong p")
            .insert("a/msg/Pong", "int8 x\nPing p")
            .insert("a/msg/Outer", "Ping p");
        let mut r = Registry::new(s);
        assert_eq!(r.description("a/msg/Selfie"), Err(Error::Cycle("a/msg/Selfie".into())));
        assert_eq!(r.description("a/msg/Ping"), Err(Error::Cycle("a/msg/Ping".into())));
        assert_eq!(r.description("a/msg/Outer"), Err(Error::Cycle("a/msg/Ping".into())));
    }

    #[test]
    fn parse_errors_surface_through_the_registry() {
        let mut s = source();
        s.insert("a/msg/Bad", "int8 Bad").insert("a/msg/UsesBad", "Bad b");
        let mut r = Registry::new(s);
        assert!(matches!(r.spec("a/msg/Bad"), Err(Error::Parse { line: 1, .. })));
        assert!(matches!(r.description("a/msg/UsesBad"), Err(Error::Parse { .. })));
        // A failed load leaves nothing cached and other types still work.
        assert!(r.spec("a/msg/Bad").is_err());
        assert!(r.spec("a/msg/Leaf").is_ok());
    }

    fn temp_share(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("crom-idl-{}-{}", tag, std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    #[test]
    fn share_dirs_read_list_and_precedence() {
        let root = temp_share("share");
        let first = root.join("first/share");
        let second = root.join("second/share");
        for (base, pkg, kind, file, text) in [
            (&first, "p", "msg", "A.msg", "int8 from_first"),
            (&second, "p", "msg", "A.msg", "int8 from_second"),
            (&second, "p", "msg", "B.msg", "A a"),
            (&second, "p", "msg", "B.json", "{}"),
            (&second, "p", "msg", "lower.msg", "int8 x"),
            (&second, "p", "srv", "S.srv", "---"),
            (&second, "q", "action", "G.action", "---\n---"),
            (&second, "Bad-pkg", "msg", "C.msg", "int8 x"),
        ] {
            let d = base.join(pkg).join(kind);
            std::fs::create_dir_all(&d).unwrap();
            std::fs::write(d.join(file), text).unwrap();
        }
        std::fs::write(second.join("a_file"), "x").unwrap();

        let dirs = ShareDirs::new([first.clone(), second.clone(), root.join("missing/share")]);
        let listed: Vec<String> = dirs.list().iter().map(|t| t.to_string()).collect();
        assert_eq!(listed, ["p/msg/A", "p/msg/B", "p/srv/S", "q/action/G"]);
        assert_eq!(dirs.read("p", InterfaceKind::Msg, "A").as_deref(), Some("int8 from_first"));
        assert_eq!(dirs.read("p", InterfaceKind::Msg, "Z"), None);
        assert_eq!(dirs.read("p", InterfaceKind::Srv, "A"), None);

        let mut r = Registry::new(dirs);
        assert_eq!(r.spec("p/msg/B").unwrap().fields[0].ty.nested_type_name(), "p/msg/A");
        assert_eq!(r.description("p/msg/B").unwrap().referenced_type_descriptions[0].fields[0].name, "from_first");
        assert!(r.hash("q/action/G").is_err(), "needs UUID and friends, which are absent");
        assert_eq!(r.source().dirs().len(), 3);

        // Environment-style discovery: skips empty and missing entries, removes duplicates.
        let ament = format!(
            ":{}::{}:{}",
            root.join("first").display(),
            root.join("nope").display(),
            root.join("first").display()
        );
        let found = ShareDirs::from_prefixes(&ament, &root.join("second").display().to_string());
        assert_eq!(found.dirs(), [first, second]);
        assert!(ShareDirs::from_prefixes("", "").dirs().is_empty());
        assert!(ShareDirs::default().list().is_empty());
        let _ = ShareDirs::from_env();

        std::fs::remove_dir_all(&root).unwrap();
    }
}

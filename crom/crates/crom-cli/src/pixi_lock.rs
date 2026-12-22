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

//! A `pixi.lock` (versions 6 and 7), read by lines: what an environment installs on a
//! platform, and what the lock says of each package. One reader for the SBOM and for deploy.

/// One package of the lock (an item of `packages:`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Entry {
    /// Where it comes from, as the lock writes it.
    pub url: String,
    /// Whether it is a PyPI package (`- pypi:`) rather than a conda one.
    pub pypi: bool,
    /// Its fields at the first level (`sha256`, `size`, `license`...), as written.
    pub fields: Vec<(String, String)>,
    /// Its lines after the first, as written.
    pub lines: Vec<String>,
}

impl Entry {
    /// The value of field `key`, if it has it.
    pub fn get(&self, key: &str) -> Option<&str> {
        self.fields.iter().find(|(k, _)| k == key).map(|(_, v)| v.as_str())
    }
}

/// The version of the lock format.
pub fn version(lock: &str) -> Option<u32> {
    lock.lines().find_map(|l| l.strip_prefix("version: ")).and_then(|v| v.trim().parse().ok())
}

/// The URLs environment `environment` installs on `platform`, with whether each is PyPI.
pub fn wanted(lock: &str, environment: &str, platform: &str) -> Result<Vec<(String, bool)>, String> {
    let mut out = Vec::new();
    let (mut in_envs, mut in_env, mut in_platform) = (false, false, false);
    for line in lock.lines() {
        if line == "packages:" {
            break;
        }
        if !line.starts_with(' ') {
            in_envs = line == "environments:";
            continue;
        }
        if !in_envs {
            continue;
        }
        let indent = line.len() - line.trim_start().len();
        let text = line.trim();
        match indent {
            2 => in_env = text == format!("{environment}:"),
            // A platform heads its list, at the same indentation as its items.
            6 if in_env && !text.starts_with("- ") => in_platform = text == format!("{platform}:"),
            4 if in_env => in_platform = false,
            _ => {}
        }
        if in_env && in_platform {
            if let Some(url) = text.strip_prefix("- conda: ") {
                out.push((url.to_string(), false));
            } else if let Some(url) = text.strip_prefix("- pypi: ") {
                out.push((url.to_string(), true));
            }
        }
    }
    if out.is_empty() {
        return Err(format!("the lock has no environment '{environment}' for {platform}"));
    }
    Ok(out)
}

/// Every package the lock describes (`packages:`), in its order.
pub fn entries(lock: &str) -> Vec<Entry> {
    let mut out = Vec::new();
    let mut lines = lock.lines().skip_while(|l| *l != "packages:").skip(1).peekable();
    while let Some(line) = lines.next() {
        let (url, pypi) = match (line.strip_prefix("- conda: "), line.strip_prefix("- pypi: ")) {
            (Some(u), _) => (u, false),
            (_, Some(u)) => (u, true),
            _ => continue,
        };
        let mut entry = Entry { url: url.to_string(), pypi, fields: Vec::new(), lines: Vec::new() };
        while let Some(next) = lines.peek() {
            if !next.starts_with(' ') {
                break;
            }
            if let Some((k, v)) = next.strip_prefix("  ").and_then(|l| l.split_once(':')) {
                if !k.starts_with(' ') && !k.starts_with('-') {
                    entry.fields.push((k.to_string(), v.trim().to_string()));
                }
            }
            entry.lines.push(next.to_string());
            lines.next();
        }
        out.push(entry);
    }
    out
}

/// The lines of the item of `platforms:` (version 7) that describes `platform`.
pub fn platform_block(lock: &str, platform: &str) -> Vec<String> {
    let mut out = Vec::new();
    let (mut in_platforms, mut keep) = (false, false);
    for line in lock.lines() {
        if !line.starts_with(' ') && !line.starts_with('-') {
            in_platforms = line == "platforms:";
            continue;
        }
        if !in_platforms {
            continue;
        }
        if let Some(name) = line.strip_prefix("- name: ") {
            keep = name.trim() == platform;
        }
        if keep {
            out.push(line.to_string());
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const LOCK: &str = "version: 7
platforms:
- name: linux-64
  virtual-packages:
  - __glibc=2.28
- name: linux-aarch64
  virtual-packages:
  - __glibc=2.17
environments:
  default:
    channels:
    - url: https://conda.anaconda.org/conda-forge/
    packages:
      linux-64:
      - conda: https://x/linux-64/a-1-h0.conda
      - pypi: https://files/b-2-py3-none-any.whl
      linux-aarch64:
      - conda: https://x/linux-aarch64/a-1-h0.conda
  robot:
    channels:
    - url: https://conda.anaconda.org/conda-forge/
    packages:
      linux-64:
      - conda: https://x/noarch/c-3-0.tar.bz2
packages:
- conda: https://x/linux-64/a-1-h0.conda
  sha256: aa
  depends:
  - c >=3
  size: 10
- pypi: https://files/b-2-py3-none-any.whl
  name: b
- conda: https://x/noarch/c-3-0.tar.bz2
  sha256: cc
";

    #[test]
    fn an_environment_says_what_it_installs_on_each_platform() {
        assert_eq!(version(LOCK), Some(7));
        assert_eq!(
            wanted(LOCK, "default", "linux-64").unwrap(),
            vec![
                ("https://x/linux-64/a-1-h0.conda".to_string(), false),
                ("https://files/b-2-py3-none-any.whl".to_string(), true)
            ]
        );
        assert_eq!(wanted(LOCK, "robot", "linux-64").unwrap().len(), 1);
        assert!(wanted(LOCK, "robot", "linux-aarch64").unwrap_err().contains("no environment 'robot'"));
        assert!(wanted(LOCK, "nope", "linux-64").is_err());
    }

    #[test]
    fn each_package_keeps_its_fields_and_its_lines() {
        let e = entries(LOCK);
        assert_eq!(e.len(), 3);
        assert_eq!((e[0].get("sha256"), e[0].get("size"), e[0].get("depends")), (Some("aa"), Some("10"), Some("")));
        assert_eq!(e[0].lines, vec!["  sha256: aa", "  depends:", "  - c >=3", "  size: 10"]);
        assert!(e[1].pypi && e[1].get("name") == Some("b"));
        assert_eq!(e[2].get("sha256"), Some("cc"));
    }

    #[test]
    fn a_platform_has_its_own_block() {
        assert_eq!(
            platform_block(LOCK, "linux-aarch64"),
            vec!["- name: linux-aarch64", "  virtual-packages:", "  - __glibc=2.17"]
        );
        assert!(platform_block(LOCK, "osx-64").is_empty());
        assert!(platform_block("version: 6\nenvironments:\n", "linux-64").is_empty());
    }
}

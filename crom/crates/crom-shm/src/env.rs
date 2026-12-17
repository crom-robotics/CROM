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

//! Yes or no, read one way everywhere: files, the command line and the variables. Here, the
//! lowest crate, because this one reads a variable too; `crom_core::units::flag` is this.

/// Yes or no: `true`/`false`, `on`/`off`, `yes`/`no`, `1`/`0`, whatever the case.
pub fn flag(text: &str) -> Result<bool, String> {
    match text.trim().to_ascii_lowercase().as_str() {
        "true" | "on" | "yes" | "1" => Ok(true),
        "false" | "off" | "no" | "0" => Ok(false),
        _ => Err(format!("'{}' is not on or off (true/false, yes/no, 1/0)", text.trim())),
    }
}

/// The variable `name` as yes or no, or `default` when it is not set. A value that is
/// neither is said once, on the standard error, and taken as not set.
pub fn var_flag(name: &str, default: bool) -> bool {
    match std::env::var(name) {
        Err(_) => default,
        Ok(text) => flag(&text).unwrap_or_else(|e| {
            eprintln!("crom: {name}: {e}; taken as not set");
            default
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn yes_and_no_in_one_vocabulary() {
        for text in ["true", "on", "yes", "1", "TRUE", "On", " yes "] {
            assert_eq!(flag(text), Ok(true), "{text}");
        }
        for text in ["false", "off", "no", "0", "False", "OFF"] {
            assert_eq!(flag(text), Ok(false), "{text}");
        }
        for text in ["", "y", "n", "2", "enabled", "si"] {
            assert!(flag(text).unwrap_err().contains("is not on or off"), "{text}");
        }
    }

    #[test]
    fn a_variable_not_set_or_not_understood_is_the_default() {
        let name = format!("CROM_TEST_FLAG_{}", std::process::id());
        assert!(var_flag(&name, true) && !var_flag(&name, false));
        std::env::set_var(&name, "off");
        assert!(!var_flag(&name, true));
        std::env::set_var(&name, "maybe");
        assert!(var_flag(&name, true) && !var_flag(&name, false));
        std::env::remove_var(&name);
    }
}

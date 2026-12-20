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

//! Executables the tests write and then run. Written from this process, a test that runs in
//! parallel may fork while the file is still open for writing: its child holds the open file
//! until it execs, and running the script then fails with "Text file busy" (ETXTBSY). Written
//! by a child process, the file is never open for writing here, and no fork inherits it.

use std::io::Write;
use std::path::Path;
use std::process::{Command, Stdio};

/// Writes `contents` to `path` as an executable (0755), from a child process.
pub fn write_executable(path: &Path, contents: &str) {
    let mut child = Command::new("sh")
        .args(["-c", "cat > \"$1\" && chmod 755 \"$1\"", "sh"])
        .arg(path)
        .stdin(Stdio::piped())
        .spawn()
        .expect("sh to write an executable");
    child.stdin.take().unwrap().write_all(contents.as_bytes()).unwrap();
    let status = child.wait().unwrap();
    assert!(status.success(), "cannot write {}", path.display());
}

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

//! What the fuzzing of the C interface found (D-164, `crom/fuzz/fuzz_targets/abi.rs`), minimised:
//! each failed before its fix.

use crom_c::*;
use std::ffi::{CStr, CString};
use std::ptr::null_mut;

fn last_error() -> String {
    unsafe { CStr::from_ptr(crom_last_error()) }.to_string_lossy().into_owned()
}

// A capacity no memory can hold is an argument refused, not a panic caught at the boundary
// ("internal error: capacity overflow", crom/src/words.rs, Words::new) nor memory taken at once.
#[test]
fn a_shared_value_of_a_capacity_no_memory_holds_is_refused() {
    let (name, mut shared) = (CString::new("s").unwrap(), null_mut());
    let status = unsafe { crom_shared_create(name.as_ptr(), usize::MAX, &mut shared) };
    assert_eq!(status, CROM_ERR_ARGUMENT, "{}", last_error());
    assert!(last_error().contains("1073741824 bytes"), "{}", last_error());
    assert!(shared.is_null());
}

// The same for a mailbox: room for capacity * size bytes, which overflows here
// (crom/src/mailbox.rs, MailboxBytes::new).
#[test]
fn a_mailbox_of_a_capacity_no_memory_holds_is_refused() {
    let (name, mut mailbox) = (CString::new("m").unwrap(), null_mut());
    let status = unsafe { crom_mailbox_create(name.as_ptr(), usize::MAX / 2, 3, &mut mailbox) };
    assert_eq!(status, CROM_ERR_ARGUMENT, "{}", last_error());
    assert!(last_error().contains("1073741824 bytes"), "{}", last_error());
    assert!(mailbox.is_null());
}

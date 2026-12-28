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

//! The allocations made inside real-time steps (Aud-4, D-139). The cycles mark the thread
//! while a real-time step runs; whoever sees an allocation ([`Watching`] in Rust, the
//! interposer of `malloc` for C, C++ and Ada through `crom_alloc_note`) calls [`note`],
//! which counts it only under the mark. Nothing here allocates, locks or calls the system:
//! a load and an add per allocation.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::sync::atomic::{AtomicBool, Ordering};

thread_local! {
    // How many real-time steps this thread is inside of (a stage of a chain is inside two).
    static MARK: Cell<u32> = const { Cell::new(0) };
    // Allocations seen under the mark, ever, in this thread.
    static SEEN: Cell<u64> = const { Cell::new(0) };
}

// Whether something in the process watches its allocations.
static INSTALLED: AtomicBool = AtomicBool::new(false);

/// An allocation was made in this thread: counted if a real-time step runs in it.
#[inline]
pub fn note() {
    if !INSTALLED.load(Ordering::Relaxed) {
        INSTALLED.store(true, Ordering::Relaxed);
    }
    // During the end of a thread its locals may be gone: then nothing runs in it.
    let _ = MARK.try_with(|m| {
        if m.get() > 0 {
            let _ = SEEN.try_with(|n| n.set(n.get().wrapping_add(1)));
        }
    });
}

/// Whether the allocations of this process are watched: something called [`note`].
#[must_use]
pub fn watched() -> bool {
    INSTALLED.load(Ordering::Relaxed)
}

/// A real-time step starts in this thread: from now on its allocations count.
pub fn enter() {
    let _ = MARK.try_with(|m| m.set(m.get().saturating_add(1)));
}

/// The real-time step of [`enter`] ended.
pub fn leave() {
    let _ = MARK.try_with(|m| m.set(m.get().saturating_sub(1)));
}

/// Work of the core starts in this thread, inside a real-time step of another cycle (a stage
/// of a sequence begins or ends in the step of its whole): its allocations are not of that
/// step. Returns what [`resume`] gives back.
#[must_use]
pub fn suspend() -> u32 {
    MARK.try_with(|m| m.replace(0)).unwrap_or(0)
}

/// That work of the core ended: the steps it suspended count again, with any it entered.
pub fn resume(suspended: u32) {
    let _ = MARK.try_with(|m| m.set(m.get().saturating_add(suspended)));
}

/// Whether a real-time step runs in this thread.
#[must_use]
pub fn marked() -> bool {
    MARK.try_with(Cell::get).unwrap_or(0) > 0
}

/// Allocations seen in real-time steps of this thread so far: the difference of two
/// readings is what came between them.
#[must_use]
pub fn seen() -> u64 {
    SEEN.try_with(Cell::get).unwrap_or(0)
}

/// The allocator of the system, watched: an allocation inside a real-time step is counted
/// by its cycle, said and reported (D-139). One line in the program:
///
/// ```ignore
/// #[global_allocator]
/// static ALLOCATOR: crom::rt::Watching = crom::rt::Watching;
/// ```
#[derive(Debug, Clone, Copy, Default)]
pub struct Watching;

// SAFETY: every call goes to the allocator of the system unchanged; `note` neither
// allocates nor unwinds.
unsafe impl GlobalAlloc for Watching {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        note();
        // SAFETY: forwarded: the caller's contract is that of `System`.
        unsafe { System.alloc(layout) }
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        note();
        // SAFETY: forwarded: the caller's contract is that of `System`.
        unsafe { System.alloc_zeroed(layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        note();
        // SAFETY: forwarded: `ptr` was given by this allocator, that is by `System`.
        unsafe { System.realloc(ptr, layout, new_size) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        // Freeing is bounded: not counted.
        // SAFETY: forwarded: `ptr` was given by this allocator, that is by `System`.
        unsafe { System.dealloc(ptr, layout) }
    }
}

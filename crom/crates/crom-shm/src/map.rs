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

//! Memory mappings of segment files, and the only way crom-shm looks into them (D-89).
//!
//! Everything goes through safe, checked accessors: a word, a header, a copy of a plain
//! header, the payload bytes of a buffer, or a text. Each checks that what it asks for is
//! inside the mapping and aligned (a mistake stops the program, it never reads outside),
//! and only types marked [`Shared`] can be seen there. The unsafe code of the mappings is
//! here and in those marks.
//!
//! What the processes of a domain write to each other is kept apart by the protocols
//! (`protocol`, `ring`, the seqlocks of the pages): the payload a reader borrows
//! ([`Map::bytes`]) is not written while it is pinned. That is the trust this module rests
//! on, documented where each protocol is, and kept for reading without a copy.

use std::fs::File;
use std::io;
use std::os::unix::io::AsRawFd;
use std::ptr::NonNull;
use std::sync::atomic::{AtomicU32, AtomicU64, AtomicU8, Ordering::Relaxed};

/// Types that may be seen in shared memory.
///
/// # Safety
/// The type is `#[repr(C)]` (or a primitive), every bit pattern of its size is a valid
/// value, and every field that another process may change while it is seen is atomic.
pub(crate) unsafe trait Shared: Sized {}

// SAFETY: atomics of plain integers: every bit pattern is valid, and they are atomic.
unsafe impl Shared for AtomicU8 {}
// SAFETY: as above.
unsafe impl Shared for AtomicU32 {}
// SAFETY: as above.
unsafe impl Shared for AtomicU64 {}

/// A shared mapping of a whole file, unmapped on drop.
pub(crate) struct Map {
    ptr: NonNull<u8>,
    len: usize,
}

// SAFETY: the mapping is plain shared memory; it is not tied to a thread.
unsafe impl Send for Map {}
// SAFETY: through a shared reference the mapping is only seen as `Shared` types (whose
// changing fields are atomic), read by copy, read as bytes kept apart by the protocols, or
// written byte by byte with atomics; plain writes need `&mut Map`.
unsafe impl Sync for Map {}

impl Map {
    /// Maps the first `len` bytes of `file`, read-only unless `writable`.
    pub fn new(file: &File, len: usize, writable: bool) -> io::Result<Self> {
        if len == 0 {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "empty mapping"));
        }
        let prot = if writable { libc::PROT_READ | libc::PROT_WRITE } else { libc::PROT_READ };
        // SAFETY: plain mmap of a valid fd; the kernel picks the address.
        let addr = unsafe { libc::mmap(std::ptr::null_mut(), len, prot, libc::MAP_SHARED, file.as_raw_fd(), 0) };
        if addr == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        let ptr = NonNull::new(addr.cast::<u8>()).ok_or_else(|| io::Error::other("mmap returned null"))?;
        Ok(Self { ptr, len })
    }

    /// The address of `offset` in this process (to check alignments; nothing is read).
    #[cfg(test)]
    pub fn address(&self, offset: usize) -> usize {
        self.ptr.as_ptr() as usize + offset
    }

    /// Length of the mapping in bytes.
    pub fn len(&self) -> usize {
        self.len
    }

    // The address of `size` bytes at `offset`, aligned to `align`, or a stop: asking for
    // something outside the mapping is a mistake of crom-shm, never a reason to read there.
    fn place(&self, offset: usize, size: usize, align: usize) -> *mut u8 {
        let inside = offset.checked_add(size).is_some_and(|end| end <= self.len);
        assert!(inside, "crom-shm: {size} bytes at {offset} are outside a mapping of {}", self.len);
        let address = self.ptr.as_ptr().wrapping_add(offset);
        assert!(address as usize % align == 0, "crom-shm: offset {offset} is not aligned to {align}");
        address
    }

    /// The `T` at `offset`.
    pub fn view<T: Shared>(&self, offset: usize) -> &T {
        let place = self.place(offset, std::mem::size_of::<T>(), std::mem::align_of::<T>());
        // SAFETY: inside the mapping and aligned (checked), any bits are a valid `T`, and
        // what may change while it is seen is atomic (`Shared`).
        unsafe { &*place.cast::<T>() }
    }

    /// The 32-bit word at `offset`.
    pub fn word32(&self, offset: usize) -> &AtomicU32 {
        self.view(offset)
    }

    /// The 64-bit word at `offset`.
    pub fn word64(&self, offset: usize) -> &AtomicU64 {
        self.view(offset)
    }

    /// A copy of the `T` at `offset`, as it is now: one another process may be writing
    /// comes out torn, never undefined; the protocol that reads it tells.
    pub fn read<T: Shared + Copy>(&self, offset: usize) -> T {
        let place = self.place(offset, std::mem::size_of::<T>(), std::mem::align_of::<T>());
        // SAFETY: inside the mapping and aligned (checked), and any bits are a valid `T`.
        unsafe { place.cast::<T>().read_volatile() }
    }

    /// Writes `value` at `offset`. Needs the mapping for itself in this process (`&mut`):
    /// nothing here sees those bytes meanwhile; other processes are kept away by the
    /// protocol (a file nobody else opened yet, a buffer nobody has pinned).
    pub fn write<T: Shared>(&mut self, offset: usize, value: T) {
        let place = self.place(offset, std::mem::size_of::<T>(), std::mem::align_of::<T>());
        // SAFETY: inside the mapping and aligned (checked), and no reference into it lives
        // in this process (`&mut self`).
        unsafe { place.cast::<T>().write_volatile(value) }
    }

    /// The `len` bytes at `offset`, borrowed: read without a copy. The protocol keeps
    /// writers away from them while they are borrowed (a pinned buffer).
    pub fn bytes(&self, offset: usize, len: usize) -> &[u8] {
        let place = self.place(offset, len, 1);
        // SAFETY: inside the mapping (checked); nothing writes there while it is borrowed:
        // `&mut self` here, the protocol in other processes.
        unsafe { std::slice::from_raw_parts(place, len) }
    }

    /// The `len` bytes at `offset`, to write. Needs the mapping for itself (`&mut`); the
    /// protocol keeps readers away from them (a buffer that is neither latest nor pinned).
    pub fn bytes_mut(&mut self, offset: usize, len: usize) -> &mut [u8] {
        let place = self.place(offset, len, 1);
        // SAFETY: inside the mapping (checked), and no other reference into it lives in this
        // process (`&mut self`).
        unsafe { std::slice::from_raw_parts_mut(place, len) }
    }

    /// Writes `text` at `offset` byte by byte, atomically: what may be read at the same
    /// time by another process (a name, published after it is written).
    pub fn put_text(&self, offset: usize, text: &[u8]) {
        self.place(offset, text.len(), 1);
        for (i, byte) in text.iter().enumerate() {
            self.view::<AtomicU8>(offset + i).store(*byte, Relaxed);
        }
    }

    /// Reads `out.len()` bytes at `offset`, byte by byte, atomically.
    pub fn get_text(&self, offset: usize, out: &mut [u8]) {
        self.place(offset, out.len(), 1);
        for (i, byte) in out.iter_mut().enumerate() {
            *byte = self.view::<AtomicU8>(offset + i).load(Relaxed);
        }
    }
}

impl Drop for Map {
    fn drop(&mut self) {
        // SAFETY: ptr/len come from a successful mmap and are unmapped once, when nothing
        // borrowed from the mapping lives any more (they borrow `self`).
        unsafe { libc::munmap(self.ptr.as_ptr().cast(), self.len) };
    }
}

/// Gives a new segment file its size and the memory behind it at once, all or nothing. A file
/// system that is full (a `/dev/shm` too small for the system) says so here, with what was
/// needed and what is left, instead of killing the process with SIGBUS the first time a page
/// of the mapping is touched; the file keeps the length it had.
pub(crate) fn reserve(file: &File, len: u64) -> io::Result<()> {
    let Ok(size) = libc::off_t::try_from(len) else {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "segment too large"));
    };
    let before = file.metadata()?.len();
    // The memory first, then the length: whoever sees the length finds the memory behind it.
    let reserved = match crate::sys::fallocate(file, size) {
        0 => Ok(()),
        libc::ENOSPC => {
            let mib = |b: u64| b as f64 / (1024.0 * 1024.0);
            let free = crate::sys::free_bytes(file).map_or(String::new(), |f| format!(", {:.1} MiB left", mib(f)));
            Err(io::Error::other(format!(
                "no room in shared memory for a segment of {:.1} MiB{free}: give /dev/shm more space \
                     (it is half of the memory by default; in a container, --shm-size)",
                mib(len)
            )))
        }
        // A file system that cannot reserve: the pages come when they are written.
        libc::EOPNOTSUPP | libc::EINVAL => Ok(()),
        e => Err(io::Error::from_raw_os_error(e)),
    };
    let done = reserved.and_then(|()| file.set_len(len));
    if done.is_err() && file.metadata().is_ok_and(|m| m.len() != before) {
        // A length without memory behind it is a SIGBUS for whoever maps it: undone.
        let _ = file.set_len(before);
    }
    done
}

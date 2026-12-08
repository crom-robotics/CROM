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

//! Memory mappings of segment files.

use std::fs::File;
use std::io;
use std::os::unix::io::AsRawFd;
use std::ptr::NonNull;

/// A shared mapping of a whole file, unmapped on drop.
pub(crate) struct Map {
    ptr: NonNull<u8>,
    len: usize,
}

// SAFETY: the mapping is plain shared memory; it is not tied to a thread.
unsafe impl Send for Map {}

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

    /// Start of the mapping (page aligned).
    pub fn ptr(&self) -> *mut u8 {
        self.ptr.as_ptr()
    }

    /// Length of the mapping in bytes.
    pub fn len(&self) -> usize {
        self.len
    }

    /// Reference to a `T` at `offset`.
    ///
    /// # Safety
    /// `offset + size_of::<T>()` must be inside the mapping, `offset` aligned
    /// for `T`, and any bit pattern must be valid for the fields read. `T` may
    /// only be mutated through atomics while the reference lives.
    pub unsafe fn at<T>(&self, offset: usize) -> &T {
        debug_assert!(offset + std::mem::size_of::<T>() <= self.len);
        debug_assert!(offset % std::mem::align_of::<T>() == 0);
        // SAFETY: guaranteed by the caller.
        unsafe { &*self.ptr.as_ptr().add(offset).cast::<T>() }
    }
}

impl Drop for Map {
    fn drop(&mut self) {
        // SAFETY: ptr/len come from a successful mmap and are unmapped once.
        unsafe {
            libc::munmap(self.ptr.as_ptr().cast(), self.len);
        }
    }
}

/// Gives a new segment file its size and the memory behind it at once. A file system that
/// is full (a `/dev/shm` too small for the system) says so here, with what was needed and
/// what is left, instead of killing the process with SIGBUS the first time a page of the
/// mapping is written.
pub(crate) fn reserve(file: &File, len: u64) -> io::Result<()> {
    file.set_len(len)?;
    let Ok(size) = libc::off_t::try_from(len) else {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "segment too large"));
    };
    // SAFETY: a valid descriptor, and a range within the file just sized.
    let r = unsafe { libc::posix_fallocate(file.as_raw_fd(), 0, size) };
    match r {
        0 => Ok(()),
        libc::ENOSPC => {
            let mib = |b: u64| b as f64 / (1024.0 * 1024.0);
            let free = free_bytes(file).map_or(String::new(), |f| format!(", {:.1} MiB left", mib(f)));
            Err(io::Error::other(format!(
                "no room in shared memory for a segment of {:.1} MiB{free}: give /dev/shm more space \
                     (it is half of the memory by default; in a container, --shm-size)",
                mib(len)
            )))
        }
        // A file system that cannot reserve: the pages come when they are written.
        libc::EOPNOTSUPP | libc::EINVAL => Ok(()),
        e => Err(io::Error::from_raw_os_error(e)),
    }
}

fn free_bytes(file: &File) -> Option<u64> {
    // SAFETY: zeroed statvfs filled by the kernel for a valid descriptor.
    let mut s: libc::statvfs = unsafe { std::mem::zeroed() };
    // SAFETY: as above.
    if unsafe { libc::fstatvfs(file.as_raw_fd(), &mut s) } != 0 {
        return None;
    }
    Some(s.f_bavail as u64 * s.f_frsize as u64)
}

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

//! The console of the process (D-186): every line the core says goes into a bounded queue,
//! with no lock, allocation nor system call, and a thread of CROM writes them on the standard
//! error, in order. A slow or stuck console holds only that thread, never a step. A line that
//! finds the queue full is lost, counted, and said by that thread when it can.

use crate::log::Level;
use crate::report::Line;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering::SeqCst};
use std::sync::{Condvar, Mutex, OnceLock};
use std::time::{Duration, Instant};

/// Lines the queue holds.
pub(crate) const LINES: usize = 256;
/// Bytes of a line, its end included.
pub(crate) const LINE: usize = 1024;
const WORDS: usize = LINE / 8;
// How long the end of a run or of a component waits for the lines said before to be written.
const FLUSH_WITHIN: Duration = Duration::from_secs(1);

// A line of the queue: its bytes in words, so that it is written and read without a lock.
struct Slot {
    // Whose turn it is (a bounded queue of Vyukov): the producer that claims it, or the writer.
    turn: AtomicUsize,
    len: AtomicUsize,
    words: [AtomicU64; WORDS],
}

struct Console {
    slots: Box<[Slot]>,
    // The next place a producer claims, and the next the writer takes.
    head: AtomicUsize,
    tail: AtomicUsize,
    accepted: AtomicU64,
    written: AtomicU64,
    lost: AtomicU64,
    // Lost and not said yet.
    unsaid: AtomicU64,
    // A line came in a step: the writer is woken after it.
    pending: AtomicBool,
    // The writer did not finish a flush in time: later flushes do not wait for it.
    stuck: AtomicBool,
    // The thread that writes, as it says itself once running, and its worker.
    writer: OnceLock<std::thread::Thread>,
    worker: OnceLock<crom_shm::Worker>,
    file: Option<std::fs::File>,
    progress: (Mutex<()>, Condvar),
}

fn console() -> &'static Console {
    static CONSOLE: OnceLock<Console> = OnceLock::new();
    let mut made = false;
    let made_now = CONSOLE.get_or_init(|| {
        made = true;
        Console::new()
    });
    if made {
        // Its thread for good (never dropped). Without it a line is written by whoever says it.
        if let Ok(worker) = crom_shm::Worker::spawn("crom-console", |_| console().serve()) {
            let _ = made_now.worker.set(worker);
        }
    }
    made_now
}

impl Console {
    fn new() -> Console {
        use std::os::fd::AsFd;
        let slots = (0..LINES)
            .map(|i| Slot {
                turn: AtomicUsize::new(i),
                len: AtomicUsize::new(0),
                words: std::array::from_fn(|_| AtomicU64::new(0)),
            })
            .collect();
        // Its standard error, as a file of its own: one write per line, under no lock.
        let file = std::io::stderr().as_fd().try_clone_to_owned().ok().map(std::fs::File::from);
        Console {
            slots,
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
            accepted: AtomicU64::new(0),
            written: AtomicU64::new(0),
            lost: AtomicU64::new(0),
            unsaid: AtomicU64::new(0),
            pending: AtomicBool::new(false),
            stuck: AtomicBool::new(false),
            writer: OnceLock::new(),
            worker: OnceLock::new(),
            file,
            progress: (Mutex::new(()), Condvar::new()),
        }
    }

    // Puts a line in the queue: its place; none, counted, if it is full.
    fn push(&self, bytes: &[u8]) -> Option<usize> {
        let bytes = &bytes[..bytes.len().min(LINE)];
        let mut at = self.head.load(SeqCst);
        loop {
            let slot = &self.slots[at % LINES];
            let turn = slot.turn.load(SeqCst);
            if turn == at {
                match self.head.compare_exchange_weak(at, at + 1, SeqCst, SeqCst) {
                    Ok(_) => {
                        for (word, chunk) in slot.words.iter().zip(bytes.chunks(8)) {
                            let mut eight = [0u8; 8];
                            eight[..chunk.len()].copy_from_slice(chunk);
                            word.store(u64::from_le_bytes(eight), SeqCst);
                        }
                        slot.len.store(bytes.len(), SeqCst);
                        slot.turn.store(at + 1, SeqCst);
                        self.accepted.fetch_add(1, SeqCst);
                        return Some(at);
                    }
                    Err(now) => at = now,
                }
            } else if turn < at {
                // A whole round behind: the writer has not taken it yet.
                self.lost.fetch_add(1, SeqCst);
                self.unsaid.fetch_add(1, SeqCst);
                return None;
            } else {
                at = self.head.load(SeqCst);
            }
        }
    }

    // Takes the next whole line into `out`; its length, or none.
    fn pop(&self, out: &mut [u8; LINE]) -> Option<usize> {
        let at = self.tail.load(SeqCst);
        let slot = &self.slots[at % LINES];
        if slot.turn.load(SeqCst) != at + 1 {
            return None;
        }
        let len = slot.len.load(SeqCst).min(LINE);
        for (word, chunk) in slot.words.iter().zip(out.chunks_mut(8)) {
            chunk.copy_from_slice(&word.load(SeqCst).to_le_bytes());
        }
        slot.turn.store(at + LINES, SeqCst);
        self.tail.store(at + 1, SeqCst);
        Some(len)
    }

    // Wakes the writer; one not running yet drains as soon as it says itself.
    fn wake(&self) {
        if let Some(writer) = self.writer.get() {
            writer.unpark();
        }
    }

    // The thread of the console: writes what comes, sleeps while nothing does.
    fn serve(&self) {
        let _ = self.writer.set(std::thread::current());
        loop {
            self.drain();
            std::thread::park();
        }
    }

    // Writes every line there is, then says how many were lost meanwhile.
    fn drain(&self) {
        let mut buf = [0u8; LINE];
        while let Some(len) = self.pop(&mut buf) {
            self.write(&buf[..len]);
            self.written.fetch_add(1, SeqCst);
            self.stuck.store(false, SeqCst);
            self.progressed();
        }
        let lost = self.unsaid.swap(0, SeqCst);
        if lost > 0 {
            let text = crate::report::line(format_args!(
                "{lost} console line(s) lost: the console was slower than the program (D-186)"
            ));
            let mut out = Line::new();
            let _ = crate::log::write_console_line(&mut out, Level::Warn, crate::io::now_ns(), "crom", text.as_str());
            out.end_line();
            self.write(out.as_str().as_bytes());
        }
        self.progressed();
    }

    fn write(&self, bytes: &[u8]) {
        // A console that is gone is no reason to fail.
        match &self.file {
            Some(file) => {
                let _ = std::io::Write::write_all(&mut &*file, bytes);
            }
            None => {
                let _ = std::io::Write::write_all(&mut std::io::stderr().lock(), bytes);
            }
        }
    }

    fn progressed(&self) {
        let _held = self.progress.0.lock().unwrap_or_else(|e| e.into_inner());
        self.progress.1.notify_all();
    }

    // Waits, a bounded while, for the lines accepted so far to be written.
    fn flush(&self) {
        self.wait_written(self.accepted.load(SeqCst));
    }

    // Waits, a bounded while, for `target` lines to be written.
    fn wait_written(&self, target: u64) {
        if self.worker.get().is_none() || self.stuck.load(SeqCst) {
            return;
        }
        self.wake();
        let until = Instant::now() + FLUSH_WITHIN;
        let mut held = self.progress.0.lock().unwrap_or_else(|e| e.into_inner());
        while self.written.load(SeqCst) < target {
            let left = until.saturating_duration_since(Instant::now());
            if left.is_zero() {
                self.stuck.store(true, SeqCst);
                return;
            }
            held = self.progress.1.wait_timeout(held, left).unwrap_or_else(|e| e.into_inner()).0;
        }
    }
}

/// Makes the console of the process ready (its queue and its thread), off any step.
pub(crate) fn ready() {
    let _ = console();
}

/// Says a whole line (its end included). In a step it only goes into the queue: the writer is
/// woken after the step ([`after_step`]). A thread of CROM or of cycles wakes it and goes on,
/// never waiting; any other thread (the program's own) waits, a bounded while, for its line,
/// as it did when it wrote it itself: what it says next comes after it, and it is not lost
/// to an exit.
pub(crate) fn say(bytes: &[u8]) {
    let console = console();
    if console.worker.get().is_none() {
        // No thread could be made: written here, as before (never expected).
        console.write(bytes);
        return;
    }
    let placed = console.push(bytes);
    if crate::run::in_step() {
        // Said, or lost and to be said, once the step is over.
        console.pending.store(true, SeqCst);
        return;
    }
    console.wake();
    if let Some(at) = placed.filter(|_| !crom_shm::of_crom() && !crate::run::runs_cycles()) {
        console.wait_written(at as u64 + 1);
    }
}

/// After a step: wakes the writer if a line came inside it.
pub(crate) fn after_step() {
    let console = console();
    if console.pending.swap(false, SeqCst) {
        console.wake();
    }
}

/// Waits, at most a second, for the lines said so far to reach the console: at the end of a
/// run, of a component and of the process. Not again for a console that did not take them.
pub(crate) fn flush() {
    console().flush();
}

/// Console lines this process lost so far (D-186): its queue was full.
pub fn lost() -> u64 {
    console().lost.load(SeqCst)
}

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

//! What a thread of CROM tells code that must never wait inside a call (the event loop of
//! Node, D-120): a byte on a local socket, whose other end that code watches with its own
//! loop, and then asks what changed without waiting. Ringing never waits and never fails: a
//! full socket already says that something changed.

use std::io::Write;
use std::os::fd::OwnedFd;
use std::os::unix::net::UnixStream;
use std::sync::{Mutex, PoisonError};

/// A notifier: [`Notifier::ring`] on one side, a readable socket on the other.
#[derive(Debug)]
pub struct Notifier {
    ring: UnixStream,
    // The end that is watched, until it is handed over.
    heard: Mutex<Option<UnixStream>>,
}

impl Notifier {
    /// A notifier whose watched end is not handed over yet.
    pub fn new() -> Result<Notifier, crate::Error> {
        let (ring, heard) = UnixStream::pair().map_err(crate::Error::Io)?;
        ring.set_nonblocking(true).map_err(crate::Error::Io)?;
        heard.set_nonblocking(true).map_err(crate::Error::Io)?;
        Ok(Notifier { ring, heard: Mutex::new(Some(heard)) })
    }

    /// Says that something changed. Never waits.
    pub fn ring(&self) {
        // Full: a byte is already there to be read. Closed: nobody watches any more.
        let _ = (&self.ring).write(&[1]);
    }

    /// The end to watch, non-blocking, once: whoever takes it reads it dry when it is
    /// readable, asks what changed, and closes it only once nothing rings any more (the
    /// notifier is gone): a ring on a closed socket is SIGPIPE where it is not ignored.
    pub fn take(&self) -> Result<OwnedFd, crate::Error> {
        let mut heard = self.heard.lock().unwrap_or_else(PoisonError::into_inner);
        heard
            .take()
            .map(OwnedFd::from)
            .ok_or_else(|| crate::Error::Argument("the end of the notifier to watch was already taken".to_string()))
    }
}

/// A notifier made when someone first watches: until then ringing costs one atomic load.
#[derive(Debug, Default)]
pub(crate) struct OnDemand(std::sync::OnceLock<Notifier>);

impl OnDemand {
    /// Rings it, if someone watches.
    pub(crate) fn ring(&self) {
        if let Some(notifier) = self.0.get() {
            notifier.ring();
        }
    }

    /// The end to watch, once, rung right away for what came before.
    pub(crate) fn watch(&self) -> Result<OwnedFd, crate::Error> {
        let notifier = match self.0.get() {
            Some(n) => n,
            None => {
                let new = Notifier::new()?;
                self.0.get_or_init(|| new)
            }
        };
        let end = notifier.take()?;
        notifier.ring();
        Ok(end)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;

    #[test]
    fn a_ring_is_heard_never_waits_and_the_end_is_given_once() {
        let notifier = Notifier::new().unwrap();
        let mut heard = UnixStream::from(notifier.take().unwrap());
        assert!(notifier.take().is_err(), "given once");
        let mut buf = [0u8; 64];
        assert_eq!(heard.read(&mut buf).unwrap_err().kind(), std::io::ErrorKind::WouldBlock, "nothing yet");
        notifier.ring();
        assert_eq!(heard.read(&mut buf).unwrap(), 1);
        // Many rings nobody reads never block the one that rings.
        for _ in 0..1_000_000 {
            notifier.ring();
        }
        assert!(heard.read(&mut buf).unwrap() > 0);
    }
}

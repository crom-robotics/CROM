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

//! A Zenoh session over `libzenohc`, through the C shim in `shim/`.
//!
//! This is the only module of the crate with `unsafe`: the FFI calls. Zenoh
//! runs its own threads; callbacks are invoked from them.

#![allow(unsafe_code)]

use std::ffi::{c_char, c_int, c_void, CString};
use std::fmt;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Arc;

#[repr(C)]
struct RawSession {
    _private: [u8; 0],
}
#[repr(C)]
struct RawPublisher {
    _private: [u8; 0],
}
#[repr(C)]
struct RawSubscriber {
    _private: [u8; 0],
}
#[repr(C)]
struct RawToken {
    _private: [u8; 0],
}
#[repr(C)]
struct RawQueryable {
    _private: [u8; 0],
}
#[repr(C)]
struct RawQuery {
    _private: [u8; 0],
}

type SampleFn = unsafe extern "C" fn(*mut c_void, *const c_char, usize, *const u8, usize, *const u8, usize, c_int);
type RawFn = unsafe extern "C" fn(*mut c_void, *const c_char, usize, *const c_void, usize, *const u8, usize, c_int);
type DropFn = unsafe extern "C" fn(*mut c_void);
type QueryFn = unsafe extern "C" fn(*mut c_void, *const c_void, *const u8, usize, *const u8, usize);
type ReplyFn = unsafe extern "C" fn(*mut c_void, c_int, *const u8, usize, *const u8, usize);

extern "C" {
    fn crom_z_init_log(filter: *const c_char) -> c_int;
    fn crom_z_open(
        file: *const c_char,
        keys: *const *const c_char,
        values: *const *const c_char,
        n: usize,
        bad_entry: *mut c_int,
    ) -> *mut RawSession;
    fn crom_z_close(s: *mut RawSession);
    fn crom_z_zid(s: *const RawSession, out: *mut c_char, out_len: usize) -> c_int;
    fn crom_z_routers(s: *const RawSession) -> c_int;
    fn crom_z_declare_publisher(s: *mut RawSession, key: *const c_char, block: c_int) -> *mut RawPublisher;
    fn crom_z_put(p: *mut RawPublisher, payload: *const u8, len: usize, att: *const u8, att_len: usize) -> c_int;
    fn crom_z_put_lent(
        p: *mut RawPublisher,
        payload: *const u8,
        len: usize,
        att: *const u8,
        att_len: usize,
        released: extern "C" fn(*mut c_void, *mut c_void),
        context: *mut c_void,
    ) -> c_int;
    fn crom_z_undeclare_publisher(p: *mut RawPublisher);
    fn crom_z_declare_subscriber(
        s: *mut RawSession,
        key: *const c_char,
        call: SampleFn,
        drop: DropFn,
        ctx: *mut c_void,
    ) -> *mut RawSubscriber;
    fn crom_z_declare_subscriber_raw(
        s: *mut RawSession,
        key: *const c_char,
        call: RawFn,
        drop: DropFn,
        ctx: *mut c_void,
    ) -> *mut RawSubscriber;
    fn crom_z_payload_read(payload: *const c_void, dst: *mut u8, len: usize) -> usize;
    fn crom_z_declare_liveliness_subscriber(
        s: *mut RawSession,
        key: *const c_char,
        history: c_int,
        call: SampleFn,
        drop: DropFn,
        ctx: *mut c_void,
    ) -> *mut RawSubscriber;
    fn crom_z_undeclare_subscriber(sub: *mut RawSubscriber);
    fn crom_z_declare_token(s: *mut RawSession, key: *const c_char) -> *mut RawToken;
    fn crom_z_undeclare_token(t: *mut RawToken);
    fn crom_z_declare_queryable(
        s: *mut RawSession,
        key: *const c_char,
        call: QueryFn,
        drop: DropFn,
        ctx: *mut c_void,
    ) -> *mut RawQueryable;
    fn crom_z_undeclare_queryable(q: *mut RawQueryable);
    fn crom_z_query_keep(query: *const c_void) -> *mut RawQuery;
    fn crom_z_query_reply(
        q: *mut RawQuery,
        key: *const c_char,
        payload: *const u8,
        len: usize,
        att: *const u8,
        att_len: usize,
    ) -> c_int;
    fn crom_z_query_drop(q: *mut RawQuery);
    fn crom_z_ask(
        s: *mut RawSession,
        key: *const c_char,
        parameters: *const c_char,
        payload: *const u8,
        len: usize,
        att: *const u8,
        att_len: usize,
        timeout_ms: u64,
        all: c_int,
        any_key: c_int,
        call: ReplyFn,
        drop: DropFn,
        ctx: *mut c_void,
    ) -> c_int;
}

/// Session errors.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SessionError {
    /// A configuration entry was rejected by Zenoh.
    InvalidConfig(String),
    /// The configuration file cannot be read, or is not a configuration.
    ConfigFile(String),
    /// The session could not be opened (for example, no router to connect to).
    OpenFailed,
    /// A key expression is not valid or the declaration was refused.
    DeclareFailed(String),
    /// A sample could not be sent.
    PutFailed,
    /// A string contains a NUL byte and cannot cross to C.
    InteriorNul(String),
    /// A query could not be sent.
    QueryFailed(String),
    /// Zenoh's log could not be set up.
    Log,
}

impl fmt::Display for SessionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SessionError::InvalidConfig(k) => write!(f, "Zenoh rejected the configuration entry '{k}'"),
            SessionError::ConfigFile(p) => {
                write!(f, "Zenoh cannot read the configuration file {p} (is it there, and valid JSON5?)")
            }
            SessionError::OpenFailed => write!(f, "cannot open the Zenoh session"),
            SessionError::DeclareFailed(k) => write!(f, "cannot declare on key expression '{k}'"),
            SessionError::PutFailed => write!(f, "cannot send the sample"),
            SessionError::InteriorNul(s) => write!(f, "string with a NUL byte: {s:?}"),
            SessionError::QueryFailed(k) => write!(f, "cannot query key expression '{k}'"),
            SessionError::Log => write!(f, "cannot set up Zenoh's log"),
        }
    }
}

impl std::error::Error for SessionError {}

fn cstring(s: &str) -> Result<CString, SessionError> {
    CString::new(s).map_err(|_| SessionError::InteriorNul(s.to_string()))
}

/// Session configuration: JSON5 entries applied over Zenoh's defaults, or over a
/// configuration file (TLS, authentication, access control).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Config {
    file: Option<String>,
    entries: Vec<(String, String)>,
}

impl Config {
    /// Zenoh defaults.
    pub fn new() -> Self {
        Self::default()
    }

    /// A client of the router at `endpoint` (e.g. `tcp/localhost:7447`), the
    /// way ROS 2 nodes connect to `rmw_zenohd`. Multicast scouting is disabled.
    pub fn client(endpoint: &str) -> Self {
        Self::new()
            .set("mode", "\"client\"")
            .set("connect/endpoints", &format!("[{}]", json_string(endpoint)))
            .set("scouting/multicast/enabled", "false")
    }

    /// A peer set up like a ROS 2 node under `rmw_zenoh`: it reaches the router at
    /// `router` to discover the others, listens on a free local port, and then
    /// exchanges data with each peer directly instead of through the router.
    pub fn ros_peer(router: &str) -> Self {
        Self::new()
            .set("mode", "\"peer\"")
            .set("connect/endpoints", &format!("[{}]", json_string(router)))
            .set("listen/endpoints", "[\"tcp/localhost:0\"]")
            .set("scouting/multicast/enabled", "false")
    }

    /// How a daemon reaches the router at `router`: as a ROS 2 node does ([`Config::ros_peer`])
    /// when the router is on this machine, and as a client of it when it is on another. A
    /// peer listens on this machine only, so the peers of the other machine could never
    /// reach it, and it would hear nothing of them: not their tokens, not their data.
    pub fn reaching(router: &str) -> Self {
        if is_local_endpoint(router) {
            Self::ros_peer(router)
        } else {
            Self::client(router)
        }
    }

    /// This configuration, made a client of `router` when the router is on another machine
    /// (see [`Config::reaching`]); as it is otherwise.
    pub fn reaching_from(self, router: &str) -> Self {
        if is_local_endpoint(router) {
            self.connecting_to(router)
        } else {
            self.connecting_to(router).set("mode", "\"client\"").set("listen/endpoints", "[]")
        }
    }

    /// A peer that listens on `endpoint` and finds nobody by itself.
    pub fn listening_peer(endpoint: &str) -> Self {
        Self::new()
            .set("mode", "\"peer\"")
            .set("listen/endpoints", &format!("[{}]", json_string(endpoint)))
            .set("scouting/multicast/enabled", "false")
    }

    /// A peer that connects to `endpoint` and finds nobody else by itself.
    pub fn connecting_peer(endpoint: &str) -> Self {
        Self::new()
            .set("mode", "\"peer\"")
            .set("connect/endpoints", &format!("[{}]", json_string(endpoint)))
            .set("scouting/multicast/enabled", "false")
    }

    /// Connects to `endpoint` instead of what the configuration says.
    pub fn connecting_to(self, endpoint: &str) -> Self {
        self.set("connect/endpoints", &format!("[{}]", json_string(endpoint)))
    }

    /// Starts from the configuration in `file` (JSON5, as `ZENOH_SESSION_CONFIG_URI` names
    /// for ROS 2 nodes); the entries are applied over it.
    pub fn with_file(mut self, file: &str) -> Self {
        self.file = Some(file.to_string());
        self
    }

    /// The configuration file it starts from, if any.
    pub fn file(&self) -> Option<&str> {
        self.file.as_deref()
    }

    /// Sets a configuration entry; `value` is JSON5 text.
    pub fn set(mut self, key: &str, value: &str) -> Self {
        self.entries.retain(|(k, _)| k != key);
        self.entries.push((key.to_string(), value.to_string()));
        self
    }

    /// The entries, in the order they will be applied.
    pub fn entries(&self) -> &[(String, String)] {
        &self.entries
    }
}

// JSON string literal for text without control characters.
fn json_string(s: &str) -> String {
    format!("\"{}\"", s.replace('\\', "\\\\").replace('"', "\\\""))
}

struct SessionInner {
    raw: *mut RawSession,
}

// SAFETY: zenoh-c sessions are thread-safe; the pointer is only freed in Drop.
unsafe impl Send for SessionInner {}
// SAFETY: as above; every shim call takes the session by shared reference in zenoh-c.
unsafe impl Sync for SessionInner {}

impl Drop for SessionInner {
    fn drop(&mut self) {
        // SAFETY: `raw` came from crom_z_open and is dropped once; every handle
        // that uses it holds an Arc to this value, so none is alive.
        unsafe { crom_z_close(self.raw) }
    }
}

/// An open Zenoh session. Cheap to clone; closed when the last clone and the
/// last publisher, subscriber and token are dropped.
#[derive(Clone)]
pub struct Session {
    inner: Arc<SessionInner>,
}

/// Zenoh's log level when `RUST_LOG` is not set: every warning and error, except the
/// notice that the name of a TLS server is not checked. CROM trusts members by their
/// certificate from the authority, not by name, so that notice is expected, not a problem.
pub const LOG_FILTER: &str = "warn,zenoh_link_tls::utils=error";

/// Sends Zenoh's log to stdout, filtered by `RUST_LOG`, or by [`LOG_FILTER`] if unset.
/// Once per process: later calls change nothing. A `RUST_LOG` Zenoh cannot read is
/// replaced by [`LOG_FILTER`].
pub fn init_log() -> Result<(), SessionError> {
    let filter = cstring(LOG_FILTER)?;
    // SAFETY: a valid NUL-terminated string that outlives the call.
    if unsafe { crom_z_init_log(filter.as_ptr()) } < 0 {
        return Err(SessionError::Log);
    }
    Ok(())
}

impl Session {
    /// Opens a session.
    pub fn open(config: &Config) -> Result<Self, SessionError> {
        let keys: Vec<CString> = config.entries.iter().map(|(k, _)| cstring(k)).collect::<Result<_, _>>()?;
        let values: Vec<CString> = config.entries.iter().map(|(_, v)| cstring(v)).collect::<Result<_, _>>()?;
        let key_ptrs: Vec<*const c_char> = keys.iter().map(|k| k.as_ptr()).collect();
        let value_ptrs: Vec<*const c_char> = values.iter().map(|v| v.as_ptr()).collect();
        let file = config.file.as_deref().map(cstring).transpose()?;
        let file_ptr = file.as_ref().map_or(std::ptr::null(), |f| f.as_ptr());
        let mut bad: c_int = -1;
        // SAFETY: both arrays hold `len` valid NUL-terminated strings that outlive the call,
        // and the file name is a valid C string or null.
        let raw = unsafe { crom_z_open(file_ptr, key_ptrs.as_ptr(), value_ptrs.as_ptr(), key_ptrs.len(), &mut bad) };
        if raw.is_null() {
            if bad == -2 {
                return Err(SessionError::ConfigFile(config.file.clone().unwrap_or_default()));
            }
            return Err(match usize::try_from(bad).ok().and_then(|i| config.entries.get(i)) {
                Some((k, _)) => SessionError::InvalidConfig(k.clone()),
                None => SessionError::OpenFailed,
            });
        }
        Ok(Session { inner: Arc::new(SessionInner { raw }) })
    }

    /// Session id as lowercase hex, as used in liveliness tokens.
    pub fn zid(&self) -> String {
        let mut buf = [0 as c_char; 64];
        // SAFETY: the session is alive and the buffer length is passed.
        let n = unsafe { crom_z_zid(self.inner.raw, buf.as_mut_ptr(), buf.len()) };
        let n = usize::try_from(n).unwrap_or(0);
        buf[..n].iter().map(|c| *c as u8 as char).collect()
    }

    /// How many routers the session is connected to now.
    pub fn routers(&self) -> usize {
        // SAFETY: the session is alive.
        let n = unsafe { crom_z_routers(self.inner.raw) };
        usize::try_from(n).unwrap_or(0)
    }

    /// Declares a publisher on a key expression, whose puts Zenoh drops on a congested link
    /// (its default, as `rmw_zenoh` for `KEEP_LAST`).
    pub fn declare_publisher(&self, key: &str) -> Result<Publisher, SessionError> {
        self.declare_publisher_with(key, Congestion::Drop)
    }

    /// Declares a publisher on a key expression with what its puts do on a congested link.
    pub fn declare_publisher_with(&self, key: &str, congestion: Congestion) -> Result<Publisher, SessionError> {
        let ckey = cstring(key)?;
        let block = c_int::from(congestion == Congestion::Block);
        // SAFETY: the session is alive; the key is a valid C string for the call.
        let raw = unsafe { crom_z_declare_publisher(self.inner.raw, ckey.as_ptr(), block) };
        if raw.is_null() {
            return Err(SessionError::DeclareFailed(key.to_string()));
        }
        Ok(Publisher { raw, _session: self.inner.clone() })
    }

    /// Declares a subscriber. `callback` runs on Zenoh threads, possibly concurrently.
    pub fn declare_subscriber<F>(&self, key: &str, callback: F) -> Result<Subscriber, SessionError>
    where
        F: Fn(Sample<'_>) + Send + Sync + 'static,
    {
        self.subscribe(key, None, callback)
    }

    /// Declares a subscriber whose callback reads the payload itself, so it can go
    /// straight into its destination (for example shared memory) with a single copy.
    pub fn declare_subscriber_raw<F>(&self, key: &str, callback: F) -> Result<Subscriber, SessionError>
    where
        F: Fn(RawSample<'_>) + Send + Sync + 'static,
    {
        let ckey = cstring(key)?;
        let ctx = Box::into_raw(Box::new(callback)) as *mut c_void;
        // SAFETY: `ctx` is a leaked Box<F>; the shim calls `drop_closure::<F>` on it
        // exactly once (also when the declaration fails), which frees it.
        let raw = unsafe {
            crom_z_declare_subscriber_raw(self.inner.raw, ckey.as_ptr(), call_raw_closure::<F>, drop_closure::<F>, ctx)
        };
        if raw.is_null() {
            return Err(SessionError::DeclareFailed(key.to_string()));
        }
        Ok(Subscriber { raw, _session: self.inner.clone() })
    }

    /// Declares a liveliness subscriber: tokens appearing are `Put`, disappearing `Delete`.
    /// With `history`, tokens already alive are reported first.
    pub fn declare_liveliness_subscriber<F>(
        &self,
        key: &str,
        history: bool,
        callback: F,
    ) -> Result<Subscriber, SessionError>
    where
        F: Fn(Sample<'_>) + Send + Sync + 'static,
    {
        self.subscribe(key, Some(history), callback)
    }

    fn subscribe<F>(&self, key: &str, liveliness: Option<bool>, callback: F) -> Result<Subscriber, SessionError>
    where
        F: Fn(Sample<'_>) + Send + Sync + 'static,
    {
        let ckey = cstring(key)?;
        let ctx = Box::into_raw(Box::new(callback)) as *mut c_void;
        // SAFETY: `ctx` is a leaked Box<F>; the shim calls `drop_closure::<F>` on it
        // exactly once (also when the declaration fails), which frees it.
        let raw = unsafe {
            match liveliness {
                None => {
                    crom_z_declare_subscriber(self.inner.raw, ckey.as_ptr(), call_closure::<F>, drop_closure::<F>, ctx)
                }
                Some(history) => crom_z_declare_liveliness_subscriber(
                    self.inner.raw,
                    ckey.as_ptr(),
                    history as c_int,
                    call_closure::<F>,
                    drop_closure::<F>,
                    ctx,
                ),
            }
        };
        if raw.is_null() {
            return Err(SessionError::DeclareFailed(key.to_string()));
        }
        Ok(Subscriber { raw, _session: self.inner.clone() })
    }

    /// Declares a liveliness token; it disappears when the returned value is dropped
    /// or the session is lost.
    pub fn declare_token(&self, key: &str) -> Result<Token, SessionError> {
        let ckey = cstring(key)?;
        // SAFETY: the session is alive; the key is a valid C string for the call.
        let raw = unsafe { crom_z_declare_token(self.inner.raw, ckey.as_ptr()) };
        if raw.is_null() {
            return Err(SessionError::DeclareFailed(key.to_string()));
        }
        Ok(Token { raw, _session: self.inner.clone() })
    }
}

impl Session {
    /// Declares a complete queryable: `callback` gets every query on `key`. It runs on
    /// Zenoh threads, possibly concurrently. A query is answered during the callback or
    /// later, by keeping it ([`Query::keep`]).
    pub fn declare_queryable<F>(&self, key: &str, callback: F) -> Result<Queryable, SessionError>
    where
        F: Fn(Query<'_>) + Send + Sync + 'static,
    {
        let ckey = cstring(key)?;
        let ctx = Box::into_raw(Box::new(callback)) as *mut c_void;
        // SAFETY: `ctx` is a leaked Box<F>; the shim calls `drop_closure::<F>` on it
        // exactly once (also when the declaration fails), which frees it.
        let raw = unsafe {
            crom_z_declare_queryable(self.inner.raw, ckey.as_ptr(), call_query_closure::<F>, drop_closure::<F>, ctx)
        };
        if raw.is_null() {
            return Err(SessionError::DeclareFailed(key.to_string()));
        }
        Ok(Queryable { raw, _session: self.inner.clone() })
    }

    /// Queries every complete queryable of `key`. `callback` gets each answer, on Zenoh
    /// threads, and is dropped when no more answers will come: an owner that wants to
    /// know that keeps something in it whose drop tells. `timeout` of `None` is the
    /// default of the session.
    pub fn get<F>(
        &self,
        key: &str,
        payload: &[u8],
        attachment: Option<&[u8]>,
        timeout: Option<std::time::Duration>,
        callback: F,
    ) -> Result<(), SessionError>
    where
        F: Fn(Reply<'_>) + Send + Sync + 'static,
    {
        self.query(key, None, payload, attachment, timeout, false, callback)
    }

    /// Like [`Session::get`], to every queryable whose key meets `key`, complete or not: a
    /// service of ROS 2 whose type is known and its hash is not (`.../<type>/*`).
    pub fn get_any<F>(
        &self,
        key: &str,
        payload: &[u8],
        attachment: Option<&[u8]>,
        timeout: Option<std::time::Duration>,
        callback: F,
    ) -> Result<(), SessionError>
    where
        F: Fn(Reply<'_>) + Send + Sync + 'static,
    {
        self.query(key, None, payload, attachment, timeout, true, callback)
    }

    /// Asks every queryable of `key`, complete or not, for what it keeps, with the
    /// `parameters` of a selector (the text after its `?`), and takes answers on any
    /// key: what a subscriber does to get what was published before it arrived.
    pub fn get_kept<F>(
        &self,
        key: &str,
        parameters: &str,
        timeout: Option<std::time::Duration>,
        callback: F,
    ) -> Result<(), SessionError>
    where
        F: Fn(Reply<'_>) + Send + Sync + 'static,
    {
        self.query(key, Some(parameters), &[], None, timeout, true, callback)
    }

    #[allow(clippy::too_many_arguments)]
    fn query<F>(
        &self,
        key: &str,
        parameters: Option<&str>,
        payload: &[u8],
        attachment: Option<&[u8]>,
        timeout: Option<std::time::Duration>,
        everything: bool,
        callback: F,
    ) -> Result<(), SessionError>
    where
        F: Fn(Reply<'_>) + Send + Sync + 'static,
    {
        let ckey = cstring(key)?;
        let cparameters = parameters.map(cstring).transpose()?;
        let (att, att_len) = match attachment {
            Some(a) => (a.as_ptr(), a.len()),
            None => (std::ptr::null(), 0),
        };
        // Zero asks for the default: a timeout that rounds to nothing still waits a little.
        let timeout_ms = timeout.map_or(0, |t| u64::try_from(t.as_millis()).unwrap_or(u64::MAX).max(1));
        let ctx = Box::into_raw(Box::new(callback)) as *mut c_void;
        // SAFETY: the session is alive; buffers are valid for their lengths and copied by
        // the shim. `ctx` is a leaked Box<F> that the shim drops exactly once through
        // `drop_closure::<F>`, also when the query cannot be sent.
        let r = unsafe {
            crom_z_ask(
                self.inner.raw,
                ckey.as_ptr(),
                cparameters.as_ref().map_or(std::ptr::null(), |p| p.as_ptr()),
                payload.as_ptr(),
                payload.len(),
                att,
                att_len,
                timeout_ms,
                c_int::from(everything),
                c_int::from(everything),
                call_reply_closure::<F>,
                drop_closure::<F>,
                ctx,
            )
        };
        if r == 0 {
            Ok(())
        } else {
            Err(SessionError::QueryFailed(key.to_string()))
        }
    }
}

/// A query, as its queryable receives it.
pub struct Query<'a> {
    raw: *const c_void,
    /// What is asked.
    pub payload: &'a [u8],
    /// Attachment bytes, if whoever asked sent one.
    pub attachment: Option<&'a [u8]>,
}

impl Query<'_> {
    /// Keeps the query to answer it later, from any thread. `None` if it cannot be kept.
    pub fn keep(&self) -> Option<PendingQuery> {
        // SAFETY: `raw` is the query of the callback in progress.
        let raw = unsafe { crom_z_query_keep(self.raw) };
        (!raw.is_null()).then_some(PendingQuery { raw })
    }
}

/// A query kept to be answered later. Whoever asked is told that no more answers come
/// when it is dropped.
pub struct PendingQuery {
    raw: *mut RawQuery,
}

// SAFETY: zenoh-c queries can be answered and dropped from any thread.
unsafe impl Send for PendingQuery {}

impl PendingQuery {
    /// Sends an answer on `key`, with an optional attachment.
    pub fn reply(&self, key: &str, payload: &[u8], attachment: Option<&[u8]>) -> Result<(), SessionError> {
        let ckey = cstring(key)?;
        let (att, att_len) = match attachment {
            Some(a) => (a.as_ptr(), a.len()),
            None => (std::ptr::null(), 0),
        };
        // SAFETY: the query is alive; buffers are valid for their lengths and copied by the shim.
        let r = unsafe { crom_z_query_reply(self.raw, ckey.as_ptr(), payload.as_ptr(), payload.len(), att, att_len) };
        if r == 0 {
            Ok(())
        } else {
            Err(SessionError::PutFailed)
        }
    }
}

impl Drop for PendingQuery {
    fn drop(&mut self) {
        // SAFETY: `raw` came from crom_z_query_keep and is released once.
        unsafe { crom_z_query_drop(self.raw) }
    }
}

/// An answer to a query.
#[derive(Debug, Clone, Copy)]
pub struct Reply<'a> {
    /// Whether it is an answer; otherwise the queryable (or Zenoh) reported an error
    /// and the payload is its text.
    pub ok: bool,
    /// The answer.
    pub payload: &'a [u8],
    /// Attachment bytes, if the answer has one.
    pub attachment: Option<&'a [u8]>,
}

unsafe extern "C" fn call_query_closure<F: Fn(Query<'_>)>(
    ctx: *mut c_void,
    query: *const c_void,
    payload: *const u8,
    payload_len: usize,
    att: *const u8,
    att_len: usize,
) {
    // SAFETY: the shim passes pointers valid for the given lengths during this call.
    let (payload, attachment) = unsafe { (slice(payload, payload_len), (!att.is_null()).then(|| slice(att, att_len))) };
    // SAFETY: `ctx` is the Box<F> leaked in `declare_queryable`, alive until `drop_closure`.
    let callback = unsafe { &*(ctx as *const F) };
    // A panic must not unwind into C.
    let _ = catch_unwind(AssertUnwindSafe(|| callback(Query { raw: query, payload, attachment })));
}

unsafe extern "C" fn call_reply_closure<F: Fn(Reply<'_>)>(
    ctx: *mut c_void,
    ok: c_int,
    payload: *const u8,
    payload_len: usize,
    att: *const u8,
    att_len: usize,
) {
    // SAFETY: the shim passes pointers valid for the given lengths during this call.
    let (payload, attachment) = unsafe { (slice(payload, payload_len), (!att.is_null()).then(|| slice(att, att_len))) };
    // SAFETY: `ctx` is the Box<F> leaked in `get`, alive until `drop_closure`.
    let callback = unsafe { &*(ctx as *const F) };
    // A panic must not unwind into C.
    let _ = catch_unwind(AssertUnwindSafe(|| callback(Reply { ok: ok != 0, payload, attachment })));
}

/// A declared queryable; undeclared on drop, after which the callback is never called again.
pub struct Queryable {
    raw: *mut RawQueryable,
    _session: Arc<SessionInner>,
}

// SAFETY: the handle only undeclares; zenoh-c allows that from any thread.
unsafe impl Send for Queryable {}
// SAFETY: it has no methods taking `&self`.
unsafe impl Sync for Queryable {}

impl Drop for Queryable {
    fn drop(&mut self) {
        // SAFETY: `raw` came from crom_z_declare_queryable and is released once; the session is still alive.
        unsafe { crom_z_undeclare_queryable(self.raw) }
    }
}

/// Whether a sample adds or removes a value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SampleKind {
    /// A value was published, or a liveliness token appeared.
    Put,
    /// A value was deleted, or a liveliness token disappeared.
    Delete,
}

/// A received sample; borrows Zenoh's buffers for the duration of the callback.
#[derive(Debug, Clone, Copy)]
pub struct Sample<'a> {
    /// Key expression the sample was published on.
    pub key: &'a str,
    /// Payload bytes.
    pub payload: &'a [u8],
    /// Attachment bytes, if the publisher sent one.
    pub attachment: Option<&'a [u8]>,
    /// Put or delete.
    pub kind: SampleKind,
}

/// The payload of a sample still inside Zenoh, possibly in several fragments.
/// Valid only during the callback that received it.
#[derive(Debug, Clone, Copy)]
pub struct Payload<'a> {
    raw: *const c_void,
    len: usize,
    _borrow: std::marker::PhantomData<&'a ()>,
}

impl Payload<'_> {
    /// Size in bytes.
    pub fn len(&self) -> usize {
        self.len
    }

    /// True for an empty payload.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Copies the first `dst.len()` bytes into `dst`. Returns how many were copied
    /// (fewer than `dst.len()` when the payload is shorter).
    pub fn read_into(&self, dst: &mut [u8]) -> usize {
        // SAFETY: `raw` is the loaned payload of the sample being delivered, alive for
        // the lifetime 'a of this value; `dst` is valid for `dst.len()` bytes.
        unsafe { crom_z_payload_read(self.raw, dst.as_mut_ptr(), dst.len()) }
    }

    /// Copies the whole payload into a new vector.
    pub fn to_vec(&self) -> Vec<u8> {
        let mut out = vec![0u8; self.len];
        let n = self.read_into(&mut out);
        out.truncate(n);
        out
    }
}

/// A received sample whose payload has not been copied out of Zenoh yet.
#[derive(Debug, Clone, Copy)]
pub struct RawSample<'a> {
    /// Key expression the sample was published on.
    pub key: &'a str,
    /// Payload, to be read by the callback.
    pub payload: Payload<'a>,
    /// Attachment bytes, if the publisher sent one.
    pub attachment: Option<&'a [u8]>,
    /// Put or delete.
    pub kind: SampleKind,
}

unsafe extern "C" fn call_raw_closure<F: Fn(RawSample<'_>)>(
    ctx: *mut c_void,
    key: *const c_char,
    key_len: usize,
    payload: *const c_void,
    payload_len: usize,
    att: *const u8,
    att_len: usize,
    kind: c_int,
) {
    // SAFETY: the shim passes pointers valid for the given lengths during this call.
    let (key, attachment) =
        unsafe { (slice(key as *const u8, key_len), (!att.is_null()).then(|| slice(att, att_len))) };
    let Ok(key) = std::str::from_utf8(key) else { return };
    let kind = if kind == 0 { SampleKind::Put } else { SampleKind::Delete };
    let payload = Payload { raw: payload, len: payload_len, _borrow: std::marker::PhantomData };
    // SAFETY: `ctx` is the Box<F> leaked in `declare_subscriber_raw`, alive until `drop_closure`.
    let callback = unsafe { &*(ctx as *const F) };
    // A panic must not unwind into C.
    let _ = catch_unwind(AssertUnwindSafe(|| callback(RawSample { key, payload, attachment, kind })));
}

unsafe extern "C" fn call_closure<F: Fn(Sample<'_>)>(
    ctx: *mut c_void,
    key: *const c_char,
    key_len: usize,
    payload: *const u8,
    payload_len: usize,
    att: *const u8,
    att_len: usize,
    kind: c_int,
) {
    // SAFETY: the shim passes pointers valid for the given lengths during this call;
    // empty buffers may come as NULL, which `slice` maps to an empty slice.
    let (key, payload, attachment) = unsafe {
        (slice(key as *const u8, key_len), slice(payload, payload_len), (!att.is_null()).then(|| slice(att, att_len)))
    };
    let Ok(key) = std::str::from_utf8(key) else { return };
    let kind = if kind == 0 { SampleKind::Put } else { SampleKind::Delete };
    // SAFETY: `ctx` is the Box<F> leaked in `subscribe`, alive until `drop_closure`.
    let callback = unsafe { &*(ctx as *const F) };
    // A panic must not unwind into C.
    let _ = catch_unwind(AssertUnwindSafe(|| callback(Sample { key, payload, attachment, kind })));
}

unsafe extern "C" fn drop_closure<F>(ctx: *mut c_void) {
    // SAFETY: called once by the shim with the pointer leaked in `subscribe`.
    drop(unsafe { Box::from_raw(ctx as *mut F) });
}

// SAFETY (caller): `ptr` is valid for `len` bytes, or `len` is 0.
unsafe fn slice<'a>(ptr: *const u8, len: usize) -> &'a [u8] {
    if ptr.is_null() || len == 0 {
        &[]
    } else {
        // SAFETY: guaranteed by the caller.
        unsafe { std::slice::from_raw_parts(ptr, len) }
    }
}

/// What a put does when the link it goes on is congested (D-175).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Congestion {
    /// It waits for room: the thread that puts blocks, nothing is dropped.
    Block,
    /// Zenoh drops it after a moment.
    Drop,
}

/// A declared publisher; undeclared on drop.
pub struct Publisher {
    raw: *mut RawPublisher,
    _session: Arc<SessionInner>,
}

// SAFETY: zenoh-c publishers can be used from any thread; freed once in Drop.
unsafe impl Send for Publisher {}
// SAFETY: `put` takes the zenoh-c publisher by shared reference.
unsafe impl Sync for Publisher {}

impl Publisher {
    /// Sends a sample, with an optional attachment.
    pub fn put(&self, payload: &[u8], attachment: Option<&[u8]>) -> Result<(), SessionError> {
        let (att, att_len) = match attachment {
            Some(a) => (a.as_ptr(), a.len()),
            None => (std::ptr::null(), 0),
        };
        // SAFETY: the publisher is alive; buffers are valid for their lengths and copied by the shim.
        let r = unsafe { crom_z_put(self.raw, payload.as_ptr(), payload.len(), att, att_len) };
        if r == 0 {
            Ok(())
        } else {
            Err(SessionError::PutFailed)
        }
    }
}

impl Publisher {
    /// Puts what `value` holds without copying it (D-115): Zenoh reads it from where it is,
    /// and drops `value` once it is done with it, also when the put fails. For memory that is
    /// not Zenoh's (a sample of the store, kept by `value`).
    pub fn put_owned<T: AsRef<[u8]> + Send + 'static>(
        &self,
        value: T,
        attachment: Option<&[u8]>,
    ) -> Result<(), SessionError> {
        let (att, att_len) = match attachment {
            Some(a) => (a.as_ptr(), a.len()),
            None => (std::ptr::null(), 0),
        };
        let owned: Box<dyn AsRef<[u8]> + Send> = Box::new(value);
        let (ptr, len) = {
            let bytes = (*owned).as_ref();
            (bytes.as_ptr(), bytes.len())
        };
        // The box is the context: dropped by `drop_owned`, exactly once, when Zenoh lets go.
        let context = Box::into_raw(Box::new(owned)) as *mut c_void;
        // SAFETY: the publisher is alive; the attachment is copied by the shim; `ptr` and `len`
        // are the bytes of the value in `context`, which lives until the shim calls
        // `drop_owned` (exactly once, also on failure), and a box does not move what it holds.
        let r = unsafe { crom_z_put_lent(self.raw, ptr, len, att, att_len, drop_owned, context) };
        if r == 0 {
            Ok(())
        } else {
            Err(SessionError::PutFailed)
        }
    }
}

// Called by Zenoh (through the shim) once it lets go of owned bytes, exactly once.
extern "C" fn drop_owned(_data: *mut c_void, context: *mut c_void) {
    // SAFETY: `context` is the box made by `put_owned`, taken back here exactly once.
    drop(unsafe { Box::from_raw(context as *mut Box<dyn AsRef<[u8]> + Send>) });
}

impl Drop for Publisher {
    fn drop(&mut self) {
        // SAFETY: `raw` came from crom_z_declare_publisher and is released once; the session is still alive.
        unsafe { crom_z_undeclare_publisher(self.raw) }
    }
}

/// A declared subscriber; undeclared on drop, after which the callback is never called again.
pub struct Subscriber {
    raw: *mut RawSubscriber,
    _session: Arc<SessionInner>,
}

// SAFETY: the handle only undeclares; zenoh-c allows that from any thread.
unsafe impl Send for Subscriber {}
// SAFETY: it has no methods taking `&self`.
unsafe impl Sync for Subscriber {}

impl Drop for Subscriber {
    fn drop(&mut self) {
        // SAFETY: `raw` came from a declare call and is released once; the session is still alive.
        unsafe { crom_z_undeclare_subscriber(self.raw) }
    }
}

/// A liveliness token; withdrawn on drop.
pub struct Token {
    raw: *mut RawToken,
    _session: Arc<SessionInner>,
}

// SAFETY: the handle only undeclares; zenoh-c allows that from any thread.
unsafe impl Send for Token {}
// SAFETY: it has no methods taking `&self`.
unsafe impl Sync for Token {}

impl Drop for Token {
    fn drop(&mut self) {
        // SAFETY: `raw` came from crom_z_declare_token and is released once; the session is still alive.
        unsafe { crom_z_undeclare_token(self.raw) }
    }
}

/// Whether a Zenoh endpoint (`tcp/localhost:7447`, `tls/[::1]:7447`) is on this machine by
/// its address: `localhost`, `127.*` or `::1`.
pub fn is_local_endpoint(endpoint: &str) -> bool {
    let address = endpoint.split_once('/').map_or(endpoint, |(_, a)| a);
    // The host, without the port and without the brackets of IPv6.
    let host = match address.strip_prefix('[') {
        Some(rest) => rest.split_once(']').map_or(rest, |(h, _)| h),
        None => address.rsplit_once(':').map_or(address, |(h, _)| h),
    };
    let host = host.split('#').next().unwrap_or(host).to_ascii_lowercase();
    host == "localhost" || host == "::1" || host.starts_with("127.")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_presets() {
        let c = Config::client("tcp/localhost:7447");
        assert_eq!(
            c.entries(),
            [
                ("mode".to_string(), "\"client\"".to_string()),
                ("connect/endpoints".to_string(), "[\"tcp/localhost:7447\"]".to_string()),
                ("scouting/multicast/enabled".to_string(), "false".to_string()),
            ]
        );
        assert_eq!(Config::listening_peer("tcp/127.0.0.1:1").entries()[1].0, "listen/endpoints");
        assert_eq!(Config::connecting_peer("tcp/127.0.0.1:1").entries()[0].1, "\"peer\"");
        assert!(Config::new().entries().is_empty());
        let ros = Config::ros_peer("tcp/localhost:7447");
        let get = |k: &str| ros.entries().iter().find(|(key, _)| key == k).map(|(_, v)| v.as_str());
        assert_eq!(get("mode"), Some("\"peer\""));
        assert_eq!(get("connect/endpoints"), Some("[\"tcp/localhost:7447\"]"));
        assert_eq!(get("listen/endpoints"), Some("[\"tcp/localhost:0\"]"));
        assert_eq!(get("scouting/multicast/enabled"), Some("false"));
    }

    #[test]
    fn a_router_of_another_machine_is_reached_as_a_client() {
        for local in
            ["tcp/localhost:7447", "tcp/127.0.0.1:7447", "tcp/[::1]:7447", "tls/LOCALHOST:7447", "localhost:7447"]
        {
            assert!(is_local_endpoint(local), "{local}");
            let c = Config::reaching(local);
            let get = |k: &str| c.entries().iter().find(|(key, _)| key == k).map(|(_, v)| v.clone());
            assert_eq!(get("mode").as_deref(), Some("\"peer\""), "{local}");
        }
        for remote in ["tcp/192.168.1.56:7447", "tls/robot.local:7447", "tcp/[fd9c::1]:7447", "tcp/10.0.0.127:7447"] {
            assert!(!is_local_endpoint(remote), "{remote}");
            let c = Config::reaching(remote);
            let get = |k: &str| c.entries().iter().find(|(key, _)| key == k).map(|(_, v)| v.clone());
            assert_eq!(get("mode").as_deref(), Some("\"client\""), "{remote}");
            assert_eq!(get("listen/endpoints"), None, "{remote}");
        }
        // Over the configuration of a secured network, likewise.
        let secured = Config::new().set("mode", "\"peer\"").set("listen/endpoints", "[\"tls/localhost:0\"]");
        let far = secured.clone().reaching_from("tls/192.168.1.56:7447");
        let get = |c: &Config, k: &str| c.entries().iter().find(|(key, _)| key == k).map(|(_, v)| v.clone());
        assert_eq!(get(&far, "mode").as_deref(), Some("\"client\""));
        assert_eq!(get(&far, "listen/endpoints").as_deref(), Some("[]"));
        assert_eq!(get(&far, "connect/endpoints").as_deref(), Some("[\"tls/192.168.1.56:7447\"]"));
        let near = secured.reaching_from("tls/localhost:7447");
        assert_eq!(get(&near, "mode").as_deref(), Some("\"peer\""));
        assert_eq!(get(&near, "listen/endpoints").as_deref(), Some("[\"tls/localhost:0\"]"));
    }

    #[test]
    fn config_set_replaces_and_keeps_order() {
        let c = Config::new().set("a", "1").set("b", "2").set("a", "3");
        assert_eq!(c.entries(), [("b".to_string(), "2".to_string()), ("a".to_string(), "3".to_string())]);
    }

    #[test]
    fn json_strings_are_escaped() {
        assert_eq!(json_string("tcp/x:1"), "\"tcp/x:1\"");
        assert_eq!(json_string("a\"b\\c"), "\"a\\\"b\\\\c\"");
    }

    #[test]
    fn error_texts() {
        let all = [
            SessionError::InvalidConfig("k".into()),
            SessionError::OpenFailed,
            SessionError::DeclareFailed("k".into()),
            SessionError::PutFailed,
            SessionError::InteriorNul("a\0".into()),
            SessionError::QueryFailed("k".into()),
        ];
        let mut texts: Vec<String> = all.iter().map(|e| e.to_string()).collect();
        texts.sort();
        texts.dedup();
        assert_eq!(texts.len(), all.len());
    }
}

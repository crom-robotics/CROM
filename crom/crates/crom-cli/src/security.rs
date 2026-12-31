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

//! `crom security`: the network of ROS 2 nodes and CROM machines with mutual TLS, in one step.
//!
//! Off by default: a secured router does not let in a node without a certificate, and nobody
//! sees it. `enable` makes a certificate authority of this user and a certificate for this
//! machine, writes the Zenoh configurations of the router and of the sessions (those of
//! `rmw_zenoh`, with TLS) and marks security as on, so `cromd` takes it. `disable` removes the
//! mark and keeps the certificates. Every member trusts the authority, not a host name: the
//! same certificates work whatever address a machine is reached at.

use crom_core::security::{self as paths, LOG_FILTER, ROUTER_VARIABLE, SESSION_VARIABLE};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

/// Days the authority and the certificates are valid from now.
const DAYS: i64 = 3650;
/// When they start to be valid: 1970, so that a machine whose clock is not set (it boots in
/// 1970) takes them (D-197). An authority of its own is not trusted for its dates: a member
/// leaves by removing it.
const VALID_FROM: &str = "700101000000Z";
/// How long one openssl call may take.
const OPENSSL_LIMIT: Duration = Duration::from_secs(60);

/// What `crom security` was asked.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Request {
    /// `crom security`: whether it is on and what is missing.
    Status,
    /// `crom security enable`
    Enable,
    /// `crom security disable`
    Disable,
}

/// Reads the arguments after `security`.
pub fn parse(args: &[&str]) -> Result<Request, String> {
    from(&crate::grammar::read(&[&["security"], args].concat())?)
}

/// What `crom security` asks for, from what the grammar read.
pub fn from(p: &crate::grammar::Parsed<'_>) -> Result<Request, String> {
    Ok(match p.path.get(1).copied() {
        Some("enable") => Request::Enable,
        Some("disable") => Request::Disable,
        _ => Request::Status,
    })
}

/// The files of a secured network, in `dir`.
#[derive(Debug, Clone)]
pub struct Files {
    /// Their directory.
    pub dir: PathBuf,
}

impl Files {
    /// Of the user (see [`crom_core::security::dir`]).
    pub fn of_user() -> Result<Self, String> {
        let dir = paths::dir().ok_or("security: no home directory: set CROM_SECURITY_DIR")?;
        Ok(Files { dir })
    }

    /// The certificate of the authority, which every member trusts.
    pub fn authority(&self) -> PathBuf {
        self.dir.join("ca.pem")
    }

    /// Its key: whoever has it can let new members in.
    pub fn authority_key(&self) -> PathBuf {
        self.dir.join("ca.key")
    }

    /// The certificate of a member.
    pub fn certificate(&self, member: &str) -> PathBuf {
        self.dir.join(format!("{member}.pem"))
    }

    /// Its key.
    pub fn key(&self, member: &str) -> PathBuf {
        self.dir.join(format!("{member}.key"))
    }

    /// Who may do what (the `access_control` of Zenoh), when there are rules.
    pub fn access(&self) -> PathBuf {
        self.dir.join("access.json5")
    }

    /// The same rules, in words.
    pub fn access_text(&self) -> PathBuf {
        self.dir.join("access.txt")
    }
}

/// The member this machine is in its own directory.
pub const THIS_MACHINE: &str = "machine";

// Runs openssl in `dir`, with a time limit; its error output when it fails.
fn openssl(dir: &Path, args: &[&str]) -> Result<(), String> {
    let mut child = Command::new("openssl")
        .current_dir(dir)
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| {
            format!("cannot run openssl ({e}): it makes the certificates; install it (apt install openssl)")
        })?;
    let start = Instant::now();
    loop {
        match child.try_wait() {
            Ok(Some(status)) if status.success() => return Ok(()),
            Ok(Some(_)) => {
                let mut text = String::new();
                if let Some(mut e) = child.stderr.take() {
                    use std::io::Read;
                    let _ = e.read_to_string(&mut text);
                }
                let first = text.lines().find(|l| !l.trim().is_empty()).unwrap_or("no reason given");
                return Err(format!("openssl {} failed: {first}", args.first().unwrap_or(&"")));
            }
            Ok(None) if start.elapsed() < OPENSSL_LIMIT => std::thread::sleep(Duration::from_millis(20)),
            Ok(None) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!("openssl did not finish in {OPENSSL_LIMIT:?}"));
            }
            Err(e) => return Err(format!("openssl: {e}")),
        }
    }
}

fn private(path: &Path) -> Result<(), String> {
    use std::os::unix::fs::PermissionsExt;
    std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600))
        .map_err(|e| format!("cannot make {} private: {e}", path.display()))
}

/// The host name of this machine.
pub fn host_name() -> String {
    crom_core::host::machine_label(None)
}

// A name that is safe in a certificate subject and a file name.
pub(crate) fn valid_member(name: &str) -> Result<(), String> {
    let ok = !name.is_empty()
        && name.len() <= 63
        && name.chars().all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_' || c == '.')
        && !name.starts_with('.');
    if ok {
        Ok(())
    } else {
        Err(format!("'{name}' cannot name a member: letters, digits, '-', '_' and '.' only, up to 63"))
    }
}

/// Signs `file` with the key of the authority of `files` (D-114), into `signature`; the
/// authority is made if there is none.
pub fn sign(files: &Files, file: &Path, signature: &Path) -> Result<(), String> {
    ready(files)?;
    let (key, file, sig) = (files.authority_key(), file.to_string_lossy(), signature.to_string_lossy());
    openssl(&files.dir, &["dgst", "-sha256", "-sign", &key.to_string_lossy(), "-out", &sig, &file])
}

/// The authority of the user, made the first time (its directory only for this user).
pub fn ready(files: &Files) -> Result<(), String> {
    // Its directory, only for this user, if this is the first thing it makes.
    if !files.dir.is_dir() {
        use std::os::unix::fs::DirBuilderExt;
        std::fs::DirBuilder::new()
            .recursive(true)
            .mode(0o700)
            .create(&files.dir)
            .map_err(|e| format!("cannot make {}: {e}", files.dir.display()))?;
    }
    ensure_authority(files).map(|_| ())
}

/// Where `crom deploy` installs [`verifier`] on a machine, under its root: outside the
/// releases, next to the authority it trusts (`trust/ca.pem`).
pub const VERIFIER: &str = "tools/crom-verify";

/// The verifier of releases (D-114, D-169), a program for the machine that uses only the
/// tools of its system (find, sha256sum, openssl), never code of the release it checks:
///
/// - `crom-verify list <release>` prints the manifest of the release as it is
///   ([`crom::release`]);
/// - `crom-verify check <authority> <release>` checks its signature and that the release is
///   its manifest, nothing changed, missing or added; it says `covers=all` (or
///   `covers=configuration` for a release made before D-169), and on a mismatch what differs;
/// - `crom-verify start <root> <process> [--required]` is what every unit runs: it checks the
///   release `current` points to before anything of it runs (all of it when the daemon
///   starts, with the units installed; for a process, that the daemon checked this release
///   and nothing in it changed size, time or inode since, else all of it again),
///   and then hands over to the script of the process. Without `--required` (no rigor) a
///   mismatch is said and the release runs.
pub fn verifier() -> String {
    let (manifest, signature) = (crom::release::MANIFEST, crom::release::SIGNATURE);
    let mut prune: Vec<String> = crom::release::UNSIGNED.iter().map(|f| format!("-path './{f}'")).collect();
    prune.extend(crom::release::UNSIGNED_ANYWHERE.iter().map(|d| format!("-name '{d}'")));
    VERIFIER_TEMPLATE
        .replace("{manifest}", manifest)
        .replace("{signature}", signature)
        .replace("{legacy}", crom::release::LEGACY_MANIFEST)
        .replace("{legacy_signature}", crom::release::LEGACY_SIGNATURE)
        .replace("{header}", crom::release::HEADER)
        .replace("{prune}", &prune.join(" -o "))
}

const VERIFIER_TEMPLATE: &str = r#"#!/bin/bash
# Checks a release against the manifest its authority signed, with the tools of the system,
# before anything of the release runs (D-114, D-169). Written by crom deploy, outside the
# releases.
export LC_ALL=C
manifest={manifest}
units_dir="${XDG_CONFIG_HOME:-$HOME/.config}/systemd/user"

# The manifest of the release in $1 as it is: every file with its mode and SHA-256, links as
# links, directories; but what a running release writes.
list() (
  cd "$1" || exit 1
  odd=$(find . -mindepth 1 \( {prune} \) -prune -o -name '*[[:cntrl:]\\]*' -print -quit)
  if [ -n "$odd" ]; then echo "$odd: a name with a control character or a backslash cannot be signed" >&2; exit 1; fi
  echo "{header}"
  if [ -f env/pixi.lock ]; then echo "environment $(sha256sum < env/pixi.lock | cut -c1-64)"; else echo "environment none"; fi
  {
    find . -mindepth 1 \( {prune} \) -prune -o -type f -printf '%P\0' | xargs -0 -r sha256sum | sed 's/^/h /'
    find . -mindepth 1 \( {prune} \) -prune -o -printf 'e %y\t%m\t%l\t%P\n'
  } | awk -F'\t' '
    /^h / { hash[substr($0, 69)] = substr($0, 3, 64); next }
    { kind = substr($1, 3) }
    kind == "f" { h = ($4 in hash) ? hash[$4] : "?"; print "f\t" $2 "\t" h "\t" $4; next }
    kind == "l" { print "l\t-\t" $3 "\t" $4; next }
    { print kind "\t" $2 "\t-\t" $4 }' | sort -t "$(printf '\t')" -k 4
)

# The shape of the release in $1, cheap to read: every entry with its size, time, inode, mode
# and link; a file changed since the daemon checked the release changes it.
shape() (
  cd "$1" 2>/dev/null || exit 0
  find . -mindepth 1 \( {prune} \) -prune -o -printf '%P\t%s\t%T@\t%i\t%m\t%l\n' | sort | sha256sum | cut -c1-64
)

# Says what differs between the manifest signed ($1) and the release as it is ($2).
differences() {
  awk -F'\t' '
    FNR == 1 { file++ }
    NF < 4 { if (file == 1) head[FNR] = $0; else if (head[FNR] != $0) print "the environment of the release changed"; next }
    file == 1 { signed[$4] = $0; next }
    !($4 in signed) { print $4 " is not in the manifest"; next }
    signed[$4] != $0 { print $4 " changed" }
    { seen[$4] = 1 }
    END { for (p in signed) if (!(p in seen)) print p " is missing" }' "$1" "$2" | sort
}

# Checks the release in $2 against the authority in $1.
check() (
  anchor=$1 d=$2
  tmp=$(mktemp -d) || exit 1
  trap 'rm -rf "$tmp"' EXIT
  if ! openssl x509 -in "$anchor" -noout -pubkey > "$tmp/authority.pem" 2>/dev/null; then
    echo "cannot read the authority $anchor" >&2; exit 1
  fi
  if [ ! -f "$d/$manifest" ] && [ -f "$d/{legacy}" ]; then
    # A release made before D-169: only the files written by the computer were listed.
    openssl dgst -sha256 -verify "$tmp/authority.pem" -signature "$d/{legacy_signature}" "$d/{legacy}" >/dev/null 2>&1 \
      || { echo "the release is not signed by the authority this machine trusts" >&2; exit 1; }
    (cd "$d" && sha256sum -c --quiet --strict {legacy} >&2) || exit 1
    echo covers=configuration; exit 0
  fi
  if ! openssl dgst -sha256 -verify "$tmp/authority.pem" -signature "$d/{signature}" "$d/$manifest" >/dev/null 2>&1; then
    echo "the release is not signed by the authority this machine trusts" >&2; exit 1
  fi
  list "$d" > "$tmp/found" || exit 1
  if ! cmp -s "$d/$manifest" "$tmp/found"; then differences "$d/$manifest" "$tmp/found" >&2; exit 1; fi
  echo covers=all
)

# The units installed are those of the release in $1.
installed() {
  local u
  for u in "$1"/units/*; do
    [ -e "$u" ] || continue
    cmp -s "$u" "$units_dir/$(basename "$u")" || { echo "the unit $(basename "$u") installed is not the one of the release"; return 1; }
  done
}

# What every unit runs: the release is checked, then the process starts.
start() {
  local root=$1 process=$2 required=$3 release anchor stamp digest problem="" why
  release=$(cd "$root/current" 2>/dev/null && pwd -P) || { echo "crom: nothing is deployed in $root" >&2; exit 1; }
  anchor="$root/trust/ca.pem"
  stamp="$root/.verified"
  digest="$release $(sha256sum < "$release/$manifest" 2>/dev/null | cut -c1-64) $(shape "$release")"
  if [ ! -f "$anchor" ]; then
    problem="no authority to check the release against ($anchor)"
  elif [ "$process" != cromd ] && [ "$(cat "$stamp" 2>/dev/null)" = "$digest" ] \
       && openssl x509 -in "$anchor" -noout -pubkey 2>/dev/null \
          | openssl dgst -sha256 -verify /dev/stdin -signature "$release/{signature}" "$release/$manifest" >/dev/null 2>&1; then
    # The daemon checked this release whole when it started; nothing in it moved since, and
    # its manifest is still the one signed.
    :
  elif why=$(check "$anchor" "$release" 2>&1 >/dev/null) && why=$(installed "$release"); then
    if [ "$process" = cromd ]; then echo "$digest" > "$stamp.new" && mv -f "$stamp.new" "$stamp"; fi
  else
    rm -f "$stamp"
    problem="release $release is not what was signed: $(echo "$why" | head -n 20 | tr '\n' ';')"
  fi
  if [ -n "$problem" ]; then
    echo "crom: $problem" >&2
    [ "$required" = --required ] && exit 1
  fi
  exec "$release/bin/$process"
}

case "$1" in
  list) list "$2" ;;
  check) check "$2" "$3" ;;
  start) start "$2" "$3" "$4" ;;
  *) echo "crom-verify list <release> | check <authority> <release> | start <root> <process> [--required]" >&2; exit 2 ;;
esac
"#;

/// Makes the authority if there is none. True if it was made now.
pub fn ensure_authority(files: &Files) -> Result<bool, String> {
    let (cert, key) = (files.authority(), files.authority_key());
    match (cert.exists(), key.exists()) {
        (true, true) if valid_from_1970(&cert) => return Ok(false),
        // Made before D-197: signed again with its own key and name, so that what it signed
        // stays valid and machines with any clock take it.
        (true, true) => {
            renew_authority(files)?;
            return Ok(false);
        }
        (false, false) => {}
        (true, false) => {
            return Err(format!(
                "{} has the certificate of an authority but not its key, and no certificate for this machine: \
                 the machine that has the key gives them (crom deploy does, with security: on)",
                files.dir.display()
            ))
        }
        _ => {
            return Err(format!(
                "{} has half an authority ({} without {}): remove what is left, or put back what is missing",
                files.dir.display(),
                if cert.exists() { "ca.pem" } else { "ca.key" },
                if cert.exists() { "ca.key" } else { "ca.pem" }
            ))
        }
    }
    let subject = format!("/CN=CROM authority of {}", host_name());
    let made = openssl(
        &files.dir,
        &[
            "req",
            "-new",
            "-newkey",
            "ec",
            "-pkeyopt",
            "ec_paramgen_curve:P-256",
            "-nodes",
            "-keyout",
            "ca.key.new",
            "-out",
            "ca.csr.new",
            "-subj",
            &subject,
        ],
    )
    .and_then(|()| issue(&files.dir, "ca.csr.new", "ca.pem.new", AUTHORITY_EXTENSIONS, Signer::Itself("ca.key.new")));
    let _ = std::fs::remove_file(files.dir.join("ca.csr.new"));
    let new = |n: &str| files.dir.join(format!("{n}.new"));
    if let Err(e) = made {
        let _ = std::fs::remove_file(new("ca.key"));
        let _ = std::fs::remove_file(new("ca.pem"));
        return Err(e);
    }
    private(&new("ca.key"))?;
    // The key last: an authority is there once both are.
    std::fs::rename(new("ca.pem"), &cert).map_err(|e| format!("cannot write {}: {e}", cert.display()))?;
    std::fs::rename(new("ca.key"), &key).map_err(|e| format!("cannot write {}: {e}", key.display()))?;
    Ok(true)
}

/// Issues a certificate for `member`, signed by the authority, if it has none that the
/// authority signed. True if it was made now.
pub fn ensure_member(files: &Files, member: &str) -> Result<bool, String> {
    valid_member(member)?;
    ensure_certificate(files, &files.certificate(member), &files.key(member), member)
}

/// The certificate and key of a machine `crom deploy` installs, issued by this authority.
pub fn machine_files(files: &Files, machine: &str) -> (PathBuf, PathBuf) {
    let dir = files.dir.join("machines");
    (dir.join(format!("{machine}.pem")), dir.join(format!("{machine}.key")))
}

/// Issues the certificate of a machine `crom deploy` installs, if it has none the authority
/// signed. True if it was made now.
pub fn ensure_machine(files: &Files, machine: &str) -> Result<bool, String> {
    valid_member(machine)?;
    let (cert, key) = machine_files(files, machine);
    if let Some(dir) = cert.parent() {
        use std::os::unix::fs::DirBuilderExt;
        std::fs::DirBuilder::new()
            .recursive(true)
            .mode(0o700)
            .create(dir)
            .map_err(|e| format!("cannot make {}: {e}", dir.display()))?;
    }
    ensure_certificate(files, &cert, &key, machine)
}

/// The common name of a certificate: how the others know the machine that has it.
pub fn common_name(cert: &Path) -> Option<String> {
    let out = Command::new("openssl")
        .args(["x509", "-noout", "-subject", "-nameopt", "RFC2253", "-in"])
        .arg(cert)
        .stderr(Stdio::null())
        .output()
        .ok()?;
    let text = String::from_utf8(out.stdout).ok()?;
    let subject = text.trim().strip_prefix("subject=")?;
    subject.split(',').find_map(|part| part.trim().strip_prefix("CN=")).map(str::to_string)
}

/// Issues this machine's certificate, known to the others by its host name.
pub fn ensure_this_machine(files: &Files) -> Result<bool, String> {
    ensure_certificate(files, &files.certificate(THIS_MACHINE), &files.key(THIS_MACHINE), &host_name())
}

/// The names of the members this authority issued: this machine and those deploy installs.
pub fn members(files: &Files) -> Vec<String> {
    let mut out: Vec<String> = common_name(&files.certificate(THIS_MACHINE)).into_iter().collect();
    if let Ok(entries) = std::fs::read_dir(files.dir.join("machines")) {
        for e in entries.flatten() {
            let name = e.file_name().to_string_lossy().into_owned();
            if let Some(machine) = name.strip_suffix(".pem") {
                out.push(machine.to_string());
            }
        }
    }
    out.sort();
    out.dedup();
    out
}

fn ensure_certificate(files: &Files, cert: &Path, key: &Path, name: &str) -> Result<bool, String> {
    valid_member(name)?;
    let pem = |p: &Path| p.to_string_lossy().into_owned();
    // Kept if the authority signed it and it still names the machine.
    if cert.exists()
        && key.exists()
        && openssl(&files.dir, &["verify", "-CAfile", &pem(&files.authority()), &pem(cert)]).is_ok()
        && common_name(cert).as_deref() == Some(name)
        && valid_from_1970(cert)
    {
        return Ok(false);
    }
    let tmp = |ext: &str| PathBuf::from(format!("{}.{ext}.new", cert.with_extension("").display()));
    let (tmp_key, tmp_csr, tmp_pem, tmp_ext) = (tmp("key"), tmp("csr"), tmp("pem"), tmp("ext"));
    std::fs::write(
        &tmp_ext,
        format!(
            "subjectAltName=DNS:{name},DNS:localhost,IP:127.0.0.1,IP:::1\n\
             basicConstraints=critical,CA:FALSE\n\
             keyUsage=critical,digitalSignature,keyEncipherment\n\
             extendedKeyUsage=serverAuth,clientAuth\n"
        ),
    )
    .map_err(|e| format!("cannot write {}: {e}", tmp_ext.display()))?;
    let subject = format!("/CN={name}");
    let made = openssl(
        &files.dir,
        &[
            "req",
            "-newkey",
            "ec",
            "-pkeyopt",
            "ec_paramgen_curve:P-256",
            "-nodes",
            "-keyout",
            &pem(&tmp_key),
            "-out",
            &pem(&tmp_csr),
            "-subj",
            &subject,
        ],
    )
    .and_then(|()| {
        issue(
            &files.dir,
            &pem(&tmp_csr),
            &pem(&tmp_pem),
            &std::fs::read_to_string(&tmp_ext).unwrap_or_default(),
            Signer::Authority,
        )
    });
    let _ = std::fs::remove_file(&tmp_ext);
    let _ = std::fs::remove_file(&tmp_csr);
    if let Err(e) = made {
        let _ = std::fs::remove_file(&tmp_key);
        let _ = std::fs::remove_file(&tmp_pem);
        return Err(e);
    }
    private(&tmp_key)?;
    for (from, to) in [(&tmp_key, key), (&tmp_pem, cert)] {
        std::fs::rename(from, to).map_err(|e| format!("cannot write {}: {e}", to.display()))?;
    }
    Ok(true)
}

// A serial number nobody else used: time and process, in hex.
// Hex digits, an even number of them, as the serial file of `openssl ca` takes it.
fn serial() -> String {
    let nanos = crom_shm::system_now_ns();
    let hex = format!("{:x}{:04x}", nanos, std::process::id() & 0xffff);
    if hex.len() % 2 == 1 {
        format!("0{hex}")
    } else {
        hex
    }
}

/// What an authority's certificate says it may do.
const AUTHORITY_EXTENSIONS: &str = "basicConstraints=critical,CA:TRUE\n\
                                    keyUsage=critical,keyCertSign,cRLSign\n\
                                    subjectKeyIdentifier=hash\n";

/// Who signs a certificate.
enum Signer<'a> {
    /// The authority (`ca.pem`, `ca.key` in the directory).
    Authority,
    /// The request's own key: an authority's certificate.
    Itself(&'a str),
}

/// The end of the validity: `DAYS` from now, as openssl takes it (UTCTime until 2049).
fn valid_until() -> String {
    let c = crom_core::time::civil(crom_shm::system_now_ns() + DAYS * 86_400 * 1_000_000_000);
    let date = format!("{:02}{:02}{:02}{:02}{:02}Z", c.month, c.day, c.hour, c.minute, c.second);
    if c.year < 2050 {
        format!("{:02}{date}", c.year % 100)
    } else {
        format!("{:04}{date}", c.year)
    }
}

/// Issues `csr` as `out` with `extensions`, valid from 1970: `openssl ca`, which takes a
/// start date in every version (1.1 of a Jetson, 3.0 of Ubuntu 24.04), with a database of its
/// own that lives only for this call.
fn issue(dir: &Path, csr: &str, out: &str, extensions: &str, signer: Signer) -> Result<(), String> {
    let work = dir.join(format!(".sign-{}-{}", std::process::id(), crom_shm::system_now_ns()));
    std::fs::create_dir(&work).map_err(|e| format!("cannot make {}: {e}", work.display()))?;
    let result = (|| {
        let file = |name: &str, text: &str| {
            let path = work.join(name);
            std::fs::write(&path, text).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
            Ok::<String, String>(path.to_string_lossy().into_owned())
        };
        file("index.txt", "")?;
        file("serial", &format!("{}\n", serial()))?;
        let config = file(
            "ca.cnf",
            &format!(
                "[ca]\ndefault_ca = crom\n[crom]\ndatabase = {db}/index.txt\nnew_certs_dir = {db}\n\
                 serial = {db}/serial\ndefault_md = sha256\npolicy = any\nunique_subject = no\n\
                 email_in_dn = no\ncopy_extensions = none\n[any]\ncommonName = supplied\n",
                db = work.display()
            ),
        )?;
        let ext = file("ext.cnf", extensions)?;
        let end = valid_until();
        let mut args = vec![
            "ca",
            "-batch",
            "-notext",
            "-config",
            &config,
            "-in",
            csr,
            "-out",
            out,
            "-startdate",
            VALID_FROM,
            "-enddate",
            &end,
            "-extfile",
            &ext,
        ];
        match signer {
            Signer::Authority => args.extend(["-cert", "ca.pem", "-keyfile", "ca.key"]),
            Signer::Itself(key) => args.extend(["-selfsign", "-keyfile", key]),
        }
        openssl(dir, &args)
    })();
    let _ = std::fs::remove_dir_all(&work);
    result
}

/// Whether `cert` is valid from 1970 (D-197): one made before is made again.
fn valid_from_1970(cert: &Path) -> bool {
    Command::new("openssl")
        .args(["x509", "-noout", "-startdate", "-in"])
        .arg(cert)
        .stderr(Stdio::null())
        .output()
        .ok()
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .is_some_and(|t| t.trim().ends_with("1970 GMT"))
}

/// Signs the authority again with its own key and name, valid from 1970: what it signed
/// stays valid (same key, same name).
fn renew_authority(files: &Files) -> Result<(), String> {
    let name = common_name(&files.authority())
        .ok_or_else(|| format!("cannot read the name of {}", files.authority().display()))?;
    let subject = format!("/CN={name}");
    let key = files.authority_key().to_string_lossy().into_owned();
    let made = openssl(&files.dir, &["req", "-new", "-key", &key, "-out", "ca.csr.new", "-subj", &subject])
        .and_then(|()| issue(&files.dir, "ca.csr.new", "ca.pem.new", AUTHORITY_EXTENSIONS, Signer::Itself(&key)));
    let _ = std::fs::remove_file(files.dir.join("ca.csr.new"));
    if let Err(e) = made {
        let _ = std::fs::remove_file(files.dir.join("ca.pem.new"));
        return Err(e);
    }
    let cert = files.authority();
    std::fs::rename(files.dir.join("ca.pem.new"), &cert).map_err(|e| format!("cannot write {}: {e}", cert.display()))
}

/// The installed default configuration of `rmw_zenoh` of a side (`SESSION` or `ROUTER`).
pub fn installed_template(side: &str) -> Option<PathBuf> {
    let mut prefixes = Vec::new();
    for var in ["AMENT_PREFIX_PATH", "CONDA_PREFIX"] {
        if let Some(v) = std::env::var_os(var) {
            prefixes.extend(std::env::split_paths(&v));
        }
    }
    prefixes
        .into_iter()
        .map(|p| p.join(format!("share/rmw_zenoh_cpp/config/DEFAULT_RMW_ZENOH_{side}_CONFIG.json5")))
        .find(|p| p.is_file())
}

// JSON5 string of a path.
fn quoted(p: &Path) -> String {
    format!("\"{}\"", p.to_string_lossy().replace('\\', "\\\\").replace('"', "\\\""))
}

// The TLS settings of a member: it presents its certificate on both sides and asks the
// same of the other side; the name is not checked, the authority is.
fn tls_entries(files: &Files, member: &str) -> Vec<(&'static str, String)> {
    let (cert, key) = (quoted(&files.certificate(member)), quoted(&files.key(member)));
    vec![
        ("root_ca_certificate", quoted(&files.authority())),
        ("listen_private_key", key.clone()),
        ("listen_certificate", cert.clone()),
        ("enable_mtls", "true".to_string()),
        ("connect_private_key", key),
        ("connect_certificate", cert),
        ("verify_name_on_connect", "false".to_string()),
    ]
}

/// The configuration `template` (a default one of `rmw_zenoh`) with TLS: its endpoints
/// `tcp/<x>` named in `endpoints` become `tls/<x>`, and its TLS settings those of `member`.
/// Every one of them must be found exactly once, outside comments.
pub fn secure_template(template: &str, endpoints: &[&str], tls: &[(&str, String)]) -> Result<String, String> {
    let mut found = vec![0usize; endpoints.len() + tls.len()];
    let mut out = String::with_capacity(template.len() + 512);
    for line in template.lines() {
        let trimmed = line.trim();
        let mut new = line.to_string();
        if !trimmed.starts_with("//") {
            let bare = trimmed.trim_end_matches(',');
            for (i, e) in endpoints.iter().enumerate() {
                if bare == format!("\"tcp/{e}\"") {
                    new = line.replacen("\"tcp/", "\"tls/", 1);
                    found[i] += 1;
                }
            }
            for (i, (key, value)) in tls.iter().enumerate() {
                if trimmed.starts_with(&format!("{key}:")) {
                    let indent = &line[..line.len() - line.trim_start().len()];
                    new = format!("{indent}{key}: {value},");
                    found[endpoints.len() + i] += 1;
                }
            }
        }
        out.push_str(&new);
        out.push('\n');
    }
    let names: Vec<String> =
        endpoints.iter().map(|e| format!("endpoint tcp/{e}")).chain(tls.iter().map(|(k, _)| k.to_string())).collect();
    let wrong: Vec<String> =
        found.iter().zip(&names).filter(|(n, _)| **n != 1).map(|(n, what)| format!("{what} ({n} times)")).collect();
    if wrong.is_empty() {
        Ok(out)
    } else {
        Err(format!("not the configuration expected: {}", wrong.join(", ")))
    }
}

// The settings of rmw_zenoh that matter, when its own file cannot be used.
fn minimal(router: bool, files: &Files, member: &str) -> String {
    let mut tls = String::new();
    for (k, v) in tls_entries(files, member) {
        let _ = writeln!(tls, "        {k}: {v},");
    }
    let (mode, endpoints) = if router {
        ("router", "  listen: { endpoints: [\"tls/[::]:7447\"] },\n".to_string())
    } else {
        (
            "peer",
            "  connect: { endpoints: [\"tls/localhost:7447\"] },\n  listen: { endpoints: [\"tls/localhost:0\"] },\n"
                .to_string(),
        )
    };
    format!(
        "// Made by crom security: rmw_zenoh's own configuration was not found.\n{{\n  mode: \"{mode}\",\n{endpoints}  \
         scouting: {{ multicast: {{ enabled: false }}, gossip: {{ enabled: true }} }},\n  \
         timestamping: {{ enabled: {{ router: true, peer: true, client: true }} }},\n  \
         queries_default_timeout: 600000,\n  transport: {{\n    link: {{\n      tls: {{\n{tls}      }},\n    }},\n  }},\n}}\n"
    )
}

/// The configuration of a side (`router` or a session) of `member`, and a warning when it
/// could not be made from the one `rmw_zenoh` installed.
pub fn configuration(router: bool, files: &Files, member: &str, template: Option<&Path>) -> (String, Option<String>) {
    let endpoints: &[&str] = if router { &["[::]:7447"] } else { &["localhost:7447", "localhost:0"] };
    let Some(path) = template else {
        return (
            minimal(router, files, member),
            Some("rmw_zenoh's default configuration was not found: written with only the settings that matter".into()),
        );
    };
    let made = std::fs::read_to_string(path)
        .map_err(|e| e.to_string())
        .and_then(|t| secure_template(&t, endpoints, &tls_entries(files, member)));
    match made {
        Ok(text) => (format!("// Made by crom security from {}\n{text}", path.display()), None),
        Err(e) => (
            minimal(router, files, member),
            Some(format!("{}: {e}; written with only the settings that matter", path.display())),
        ),
    }
}

fn write(path: &Path, text: &str) -> Result<(), String> {
    // Its own temporary each time: access.json5 and access.txt once shared `access.new`.
    crom_shm::files::write_atomic(path, text.as_bytes(), crom_shm::files::Durable::No)
        .map_err(|e| format!("cannot write {}: {e}", path.display()))
}

/// Turns security on for this user: certificates if missing, configurations, the mark.
pub fn enable(files: &Files) -> Result<String, String> {
    use std::os::unix::fs::DirBuilderExt;
    std::fs::DirBuilder::new()
        .recursive(true)
        .mode(0o700)
        .create(&files.dir)
        .map_err(|e| format!("cannot make {}: {e}", files.dir.display()))?;
    // A member: the authority gave it its certificate and kept its key (crom deploy).
    let member_only = files.authority().exists()
        && !files.authority_key().exists()
        && files.certificate(THIS_MACHINE).exists()
        && files.key(THIS_MACHINE).exists();
    let (made_authority, made_member) =
        if member_only { (false, false) } else { (ensure_authority(files)?, ensure_this_machine(files)?) };
    let mut warnings = Vec::new();
    // Who may do what, when deploy brought it (`access:` in crom.system.yaml).
    let access = std::fs::read_to_string(files.access()).ok();
    for router in [false, true] {
        let side = if router { "ROUTER" } else { "SESSION" };
        let (text, warning) = configuration(router, files, THIS_MACHINE, installed_template(side).as_deref());
        let text = match &access {
            Some(fragment) => crate::access::inject(&text, fragment)?,
            None => text,
        };
        let path = if router { paths::router_file(&files.dir) } else { paths::session_file(&files.dir) };
        write(&path, &text)?;
        warnings.extend(warning);
    }
    write(&paths::enabled_mark(&files.dir), "")?;
    let mut out = String::from("security is on\n");
    let _ = writeln!(
        out,
        "  certificates in {}: {}",
        files.dir.display(),
        match (made_authority, made_member) {
            (true, _) => "a new authority and this machine's",
            (false, true) => "the authority kept, a new one for this machine",
            (false, false) if member_only => "given by the authority",
            (false, false) => "kept",
        }
    );
    for w in warnings {
        let _ = writeln!(out, "  ! {w}");
    }
    out.push_str(&how_to_join(files));
    Ok(out)
}

fn how_to_join(files: &Files) -> String {
    let (router, session) = (paths::router_file(&files.dir), paths::session_file(&files.dir));
    format!(
        "Everything has to use it, or it is not seen:\n  \
         the router:   {ROUTER_VARIABLE}={} {clock}={delta} ros2 run rmw_zenoh_cpp rmw_zenohd\n  \
         ROS 2 nodes:  export {SESSION_VARIABLE}={}   (each shell, or ~/.bashrc)\n  \
         \x20             export {clock}={delta}   (machines with any clock, D-197)\n  \
         \x20             export RUST_LOG={LOG_FILTER}   (optional: hides \"Skipping name\n  \
         \x20             verification of TLS server\", expected: members are checked by certificate)\n  \
         cromd:        takes it when it starts (crom daemon restart)\n\
         crom security disable turns it off.\n",
        router.display(),
        session.display(),
        clock = crom_core::routers::CLOCK_DELTA_VARIABLE,
        delta = crom_core::routers::CLOCK_DELTA_MS,
    )
}

/// Turns security off: the mark goes, the certificates stay.
pub fn disable(files: &Files) -> Result<String, String> {
    let mark = paths::enabled_mark(&files.dir);
    if !mark.exists() {
        return Ok("security is off already\n".to_string());
    }
    std::fs::remove_file(&mark).map_err(|e| format!("cannot remove {}: {e}", mark.display()))?;
    Ok(format!(
        "security is off (the certificates stay in {})\n  \
         the router:   start it without {ROUTER_VARIABLE}\n  \
         ROS 2 nodes:  unset {SESSION_VARIABLE}\n  \
         cromd:        plain when it starts again (crom daemon restart)\n",
        files.dir.display()
    ))
}

/// What the daemon says of the network (the one type cromd writes and the tools read).
pub use crom::daemon_state::NetworkStatus as DaemonNetwork;

/// Whether security is on, and what is missing for everything to be seen.
pub fn status(files: &Files, daemon: Option<&DaemonNetwork>, shell_variable: Option<&str>) -> String {
    let on = paths::enabled_mark(&files.dir).exists();
    let mut out = format!("security is {}\n", if on { "on" } else { "off" });
    if files.authority().exists() {
        let until = |p: &Path| {
            Command::new("openssl")
                .args(["x509", "-noout", "-enddate", "-in"])
                .arg(p)
                .stderr(Stdio::null())
                .output()
                .ok()
                .and_then(|o| String::from_utf8(o.stdout).ok())
                .and_then(|t| t.trim().strip_prefix("notAfter=").map(str::to_string))
                .unwrap_or_else(|| "unknown".to_string())
        };
        let _ = writeln!(out, "  certificates in {}", files.dir.display());
        let _ = writeln!(out, "    authority valid until {}", until(&files.authority()));
        let machine = files.certificate(THIS_MACHINE);
        if machine.exists() {
            let name = common_name(&machine).unwrap_or_else(|| "?".to_string());
            let _ = writeln!(out, "    this machine, known to the others as {name}, valid until {}", until(&machine));
        }
        if let Ok(rights) = std::fs::read_to_string(files.access_text()) {
            out.push_str(
                "  access: only these machines are restricted, the others may do everything
",
            );
            for line in rights.lines() {
                let _ = writeln!(out, "    {line}");
            }
        }
    } else if on {
        let _ = writeln!(out, "  ! no certificates in {}: run crom security enable", files.dir.display());
    }
    let session = paths::session_file(&files.dir);
    match shell_variable {
        Some(v) if Path::new(v.strip_prefix("file://").unwrap_or(v)) == session => {
            let _ = writeln!(out, "  this shell: {SESSION_VARIABLE} is set: ROS 2 nodes started here join");
        }
        Some(v) => {
            let _ = writeln!(out, "  this shell: {SESSION_VARIABLE}={v}: ROS 2 nodes and cromd started here use that");
        }
        None if on => {
            let _ = writeln!(
                out,
                "  ! this shell: {SESSION_VARIABLE} is not set: ROS 2 nodes started here do not reach the router \
                 (export {SESSION_VARIABLE}={})",
                session.display()
            );
        }
        None => {}
    }
    match daemon {
        None => out.push_str("  cromd: not running\n"),
        Some(d) => {
            let _ = writeln!(
                out,
                "  cromd: {} the router ({}), security {}",
                if d.reached { "reaches" } else { "does not reach" },
                d.at,
                d.security
            );
            if let Some(r) = &d.restart {
                let _ = writeln!(out, "  ! cromd started before the change: crom daemon restart takes security {r}");
            }
            if !d.reached {
                let hint = if d.security.starts_with("off") {
                    "if the router was started with a secured configuration, cromd cannot join it".to_string()
                } else {
                    format!(
                        "is the router started with {ROUTER_VARIABLE}={}?",
                        paths::router_file(&files.dir).display()
                    )
                };
                let _ = writeln!(out, "  ! {hint}");
            }
        }
    }
    if on {
        out.push_str(&how_to_join(files));
    }
    out
}

/// Puts in `into` what a machine `crom deploy` installs needs to be a member: the
/// certificate of the authority of this user (made if there is none, without turning
/// security on here) and one of its own. The key of the authority stays here.
pub fn stage_machine(machine: &str, into: &Path) -> Result<(), String> {
    let files = Files::of_user()?;
    use std::os::unix::fs::DirBuilderExt;
    for dir in [&files.dir, into] {
        std::fs::DirBuilder::new()
            .recursive(true)
            .mode(0o700)
            .create(dir)
            .map_err(|e| format!("cannot make {}: {e}", dir.display()))?;
    }
    ensure_authority(&files)?;
    ensure_machine(&files, machine)?;
    let (cert, key) = machine_files(&files, machine);
    let copies = [(files.authority(), "ca.pem"), (cert, "machine.pem"), (key, "machine.key")];
    for (from, name) in copies {
        let to = into.join(name);
        std::fs::copy(&from, &to).map_err(|e| format!("cannot copy {} to {}: {e}", from.display(), to.display()))?;
    }
    private(&into.join("machine.key"))
}

/// Puts in `into` who may do what (`access:` of the system): the rules of Zenoh, and the
/// same in words. The unrestricted are every member this authority issued, and every machine
/// of the system (it gets its certificate when it is deployed), but the restricted ones.
pub fn stage_access(system: &crate::deploy::system::System, into: &Path) -> Result<(), String> {
    let files = Files::of_user()?;
    use std::os::unix::fs::DirBuilderExt;
    std::fs::DirBuilder::new()
        .recursive(true)
        .mode(0o700)
        .create(into)
        .map_err(|e| format!("cannot make {}: {e}", into.display()))?;
    let mut others = members(&files);
    others.extend(system.machines.iter().map(|m| m.name.clone()));
    others.sort();
    others.dedup();
    others.retain(|n| !system.access.contains_key(n));
    write(&into.join("access.json5"), &crate::access::control(&system.access, &others))?;
    write(&into.join("access.txt"), &crate::access::describe(&system.access))
}

/// Runs a request for this user.
pub fn run(request: &Request, domain: Option<&crom::Domain>) -> Result<String, String> {
    let files = Files::of_user()?;
    match request {
        Request::Enable => enable(&files),
        Request::Disable => disable(&files),
        Request::Status => {
            let daemon = domain.and_then(DaemonNetwork::read);
            let variable = std::env::var(SESSION_VARIABLE).ok().filter(|v| !v.is_empty());
            Ok(status(&files, daemon.as_ref(), variable.as_deref()))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TEMPLATE: &str = r#"{
  mode: "peer",
  connect: {
    /// E.g. tcp/localhost:7447.
    endpoints: [
      "tcp/localhost:7447"
    ],
  },
  listen: {
    endpoints: [
      "tcp/localhost:0"
    ],
  },
  transport: {
    link: {
      tls: {
        /// Path to the certificate
        root_ca_certificate: null,
        listen_private_key: null,
        listen_certificate: null,
        enable_mtls: false,
        connect_private_key: null,
        connect_certificate: null,
        // verify_name_on_connect: true,
        verify_name_on_connect: true
      },
    },
  },
}
"#;

    fn files() -> Files {
        Files { dir: PathBuf::from("/s e/c\"x") }
    }

    #[test]
    fn a_template_gets_tls_where_it_says_tcp() {
        let out =
            secure_template(TEMPLATE, &["localhost:7447", "localhost:0"], &tls_entries(&files(), "machine")).unwrap();
        assert!(out.contains("\"tls/localhost:7447\""));
        assert!(out.contains("\"tls/localhost:0\""));
        assert!(out.contains("/// E.g. tcp/localhost:7447."), "comments stay as they were");
        assert!(out.contains("root_ca_certificate: \"/s e/c\\\"x/ca.pem\","), "{out}");
        assert!(out.contains("enable_mtls: true,"));
        assert!(out.contains("        verify_name_on_connect: false,"), "indentation kept");
        assert!(out.contains("// verify_name_on_connect: true,"), "commented lines untouched");
        assert!(!out.contains("null"));
    }

    #[test]
    fn a_template_not_as_expected_is_refused_with_what_is_wrong() {
        let tls = tls_entries(&files(), "machine");
        let missing = TEMPLATE.replace("\"tcp/localhost:0\"", "\"tcp/[::]:0\"");
        let e = secure_template(&missing, &["localhost:7447", "localhost:0"], &tls).unwrap_err();
        assert!(e.contains("endpoint tcp/localhost:0 (0 times)"), "{e}");
        let twice = TEMPLATE.replace("enable_mtls: false,", "enable_mtls: false,\n enable_mtls: false,");
        let e = secure_template(&twice, &["localhost:7447", "localhost:0"], &tls).unwrap_err();
        assert!(e.contains("enable_mtls (2 times)"), "{e}");
    }

    #[test]
    fn without_a_template_the_settings_that_matter_are_written() {
        let (text, warning) = configuration(false, &files(), "machine", None);
        assert!(warning.is_some());
        assert!(text.contains("mode: \"peer\""));
        assert!(text.contains("tls/localhost:7447") && text.contains("tls/localhost:0"));
        assert!(text.contains("queries_default_timeout: 600000"));
        let (text, _) = configuration(true, &files(), "machine", None);
        assert!(text.contains("mode: \"router\"") && text.contains("tls/[::]:7447"));
        let (_, warning) = configuration(true, &files(), "machine", Some(Path::new("/nonexistent/x.json5")));
        assert!(warning.unwrap().contains("/nonexistent/x.json5"));
    }

    #[test]
    fn arguments() {
        assert_eq!(parse(&[]), Ok(Request::Status));
        assert_eq!(parse(&["status"]), Ok(Request::Status));
        assert_eq!(parse(&["enable"]), Ok(Request::Enable));
        assert_eq!(parse(&["disable"]), Ok(Request::Disable));
        assert!(parse(&["on"]).unwrap_err().contains("'on'"));
        assert!(parse(&["enable", "x"]).is_err());
    }

    #[test]
    fn member_names() {
        for good in ["machine", "kobuki-1", "robot.local", "a_b"] {
            assert!(valid_member(good).is_ok(), "{good}");
        }
        for bad in ["", ".hidden", "a/b", "a b", "x\"", &"a".repeat(64)] {
            assert!(valid_member(bad).is_err(), "{bad}");
        }
    }
}

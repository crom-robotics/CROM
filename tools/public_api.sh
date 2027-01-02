#!/usr/bin/env bash
# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Every command of `crom` could have been written by a contributor (D-125): the CLI uses the
# public API of crom, not the layers under it. Counts, in the sources of crom-cli (not their
# tests, not comments), what they take from crom_core, crom_shm, crom_zenoh and crom_idl,
# by module. What stays inside for a reason is named below with it; what is left to move
# to the public API is listed in public_api.txt: it may only go down, as the unsafe budget.
#
#   tools/public_api.sh             check (fails if the CLI reaches inside again)
#   tools/public_api.sh --update    lower the list to what there is now
#   tools/public_api.sh --init      make the list, once
set -euo pipefail
cd "$(dirname "$0")/.."
exec python3 -I - "$@" <<'EOF'
import collections, pathlib, re, sys

# What the CLI keeps from inside, and why: what only the tools of CROM do.
KEEP = {
    "crom_core::keys": "the keys of the daemons on Zenoh: crom security manages them",
    "crom_core::security": "the security of a machine: crom security and crom deploy manage it",
    "crom_core::routers": "the routers a machine reaches: crom deploy and crom shell set them",
    "crom_core::settings": "the settings of the user: crom config shows them, crom deploy init uses them",
    "crom_core::policy": "the policy of the topics of a domain: crom check and crom deploy write it",
    "crom_core::ros_args": "the command line of a program, as crom check reads it before it runs",
    "crom_core::host": "the machine and its operator, as crom says them",
    "crom_core::units": "the words for durations and sizes of the command line (docs/cli.md)",
    "crom_core::time": "the dates crom prints",
    "crom_shm::terminal": "drawing on a terminal (crom graph)",
    "crom_shm::files": "writing a file whole (the security, the seal, the pin of the clock)",
    "crom_shm::system_now_ns": "the time of the system, for what crom prints",
    "crom_shm::ns_of": "instants as crom prints them",
    "crom_shm::signed_ns_of": "instants as crom prints them",
    "crom_idl::cpp": "code generation (crom generate)",
    "crom_idl::ada": "code generation (crom generate)",
    "crom_idl::ts": "code generation (crom generate)",
    "crom_idl::rust": "code generation (crom generate)",
    "crom_idl::sha": "hashes of what is released (crom sbom)",
    "crom_idl::sha256": "hashes of what is released (crom sbom)",
    "crom_shm::Worker": "the one home of a thread of its own (D-118, tools/one_way.sh)",
}
LIST = pathlib.Path("tools/public_api.txt")
INSIDE = r"\b(crom_core|crom_shm|crom_zenoh|crom_idl)::"

def sources():
    for path in sorted(pathlib.Path("crom/crates/crom-cli/src").glob("**/*.rs")):
        lines = []
        for line in path.read_text(errors="replace").splitlines():
            if line.strip().startswith("#[cfg(test)]"):
                break
            if line.strip().startswith("//"):
                continue
            lines.append(line)
        yield str(path.relative_to("crom/crates/crom-cli/src")), "\n".join(lines)

def uses(text):
    """The modules (or items at the root of a crate) taken from inside, one per use."""
    for m in re.finditer(INSIDE + r"(\{[^}]*\}|[A-Za-z_][A-Za-z0-9_]*)", text):
        crate, what = m.group(1), m.group(2)
        items = what.strip("{}").split(",") if what.startswith("{") else [what]
        for item in items:
            name = item.strip().split("::")[0].split(" ")[0]
            if name:
                yield f"{crate}::{name}"

found = collections.Counter()
for name, text in sources():
    for module in uses(text):
        if module not in KEEP:
            found[(module, name)] += 1

allowed = collections.Counter()
if LIST.exists():
    for line in LIST.read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            module, name, n = line.rsplit("\t", 2)
            allowed[(module, name)] = int(n)

def write(counts):
    out = ["# What crom-cli still takes from inside crom (tools/public_api.sh, D-125): it may only go down."]
    out += [f"{module}\t{name}\t{n}" for (module, name), n in sorted(counts.items())]
    LIST.write_text("\n".join(out) + "\n")

over = [(k, n) for k, n in found.items() if n > allowed.get(k, 0)]
if "--init" in sys.argv:
    if LIST.exists():
        sys.exit("public api: the list exists: it only goes down (--update)")
    write(found)
    print(f"public api: {sum(found.values())} uses from inside listed")
    sys.exit(0)
if "--update" in sys.argv:
    if over:
        for (module, name), n in over:
            print(f"public api: {name}: {module}: {n} (allowed {allowed.get((module, name), 0)})")
        sys.exit("public api: not lowered: the CLI reaches inside again")
    write(found)
    print(f"public api: {sum(found.values())} uses from inside left")
    sys.exit(0)
for (module, name), n in over:
    print(f"public api: {name}: {module}: {n} (allowed {allowed.get((module, name), 0)}): use the public API of crom")
lower = [(k, n) for k, n in allowed.items() if found.get(k, 0) < n]
for (module, name), n in lower:
    print(f"public api: {name}: {module}: {found.get((module, name), 0)} now, {n} listed: lower it (--update)")
if over:
    sys.exit(1)
print(f"public api: {sum(found.values())} uses from inside left, none new")
EOF

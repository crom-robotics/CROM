#!/usr/bin/env python3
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

"""Branch and condition coverage of the safety core (C-1, D-137 (7)).

Reads what `llvm-cov show --show-branches=count` says of the files of the core, joins every
instantiation of each branch, and fails if a branch is not taken one way and no coverage
exception (safety/coverage_exceptions.yaml) says why, or if an exception excuses nothing.

Usage: coverage_core.py <llvm-cov show output> <repository root>
"""

import collections
import re
import sys
from pathlib import Path

# The files of the safety core, from the repository root (safety/control-structure.md).
CORE = [
    f'crom/crates/crom-shm/src/{m}.rs'
    for m in ['protocol', 'reader', 'writer', 'registry', 'history', 'lifeline', 'sealed', 'status',
              'clock', 'sys', 'proc', 'pilock', 'rt', 'topic', 'map', 'request', 'integrity', 'lock']
] + [
    f'crom/crates/crom/src/{m}.rs' for m in ['run', 'io', 'modes', 'supervise', 'watch', 'manage', 'validity']
] + [
    f'crom/crates/crom-sys/src/{m}.rs' for m in ['lib', 'activities', 'modes', 'observe']
] + [
    f'crom/crates/cromd/src/{m}.rs' for m in ['modes', 'supervise']
]


# The tools (D-138), measured for information only: their output is verified, not their code.
INFORM = [
    f'crom/crates/crom-cli/src/check/{m}.rs' for m in ['mod', 'collect', 'live', 'modes', 'resources', 'schedule', 'timing']
] + [
    f'crom/crates/crom-idl/src/{m}.rs'
    for m in ['ada', 'cdr', 'cpp', 'describe', 'lib', 'parse', 'registry', 'rust', 'spec', 'ts', 'typedesc']
]


def exceptions(path):
    """The coverage exceptions: id -> fields, as the safety files write them."""
    found, current = {}, None
    for line in Path(path).read_text().splitlines():
        if not line.strip() or line.lstrip().startswith('#'):
            continue
        if not line.startswith(' ') and line.rstrip().endswith(':'):
            current = found.setdefault(line.rstrip()[:-1], {})
        elif current is not None and ':' in line:
            key, value = line.strip().split(':', 1)
            value = value.strip()
            if len(value) > 1 and value[0] == value[-1] == '"':
                value = value[1:-1].replace('\\"', '"').replace('\\\\', '\\')
            current[key.strip()] = value
    return found


def test_lines(lines):
    """Lines of the test modules of a file (`#[cfg(test)]` then `mod ... {`): not the core."""
    inside, depth, found = False, 0, set()
    for n, line in enumerate(lines, 1):
        if not inside and line.strip() == '#[cfg(test)]' and n < len(lines) and lines[n].lstrip().startswith('mod '):
            inside, depth = True, 0
        if inside:
            found.add(n)
            depth += line.count('{') - line.count('}')
            if depth == 0 and '}' in line:
                inside = False
    return found


def taken_of(show, root, files):
    """Every branch of `files`, joined over every instantiation: (taken true, taken false)."""
    taken = collections.defaultdict(lambda: [False, False])
    current = None
    for line in Path(show).read_text(errors='replace').splitlines():
        m = re.match(r'^(/\S+\.rs):$', line.strip())
        if m:
            current = m.group(1)
            continue
        m = re.search(r'Branch \((\d+):(\d+)\): \[True: ([^,]+), False: ([^\]]+)\]', line)
        if m and current:
            rel = str(Path(current).resolve().relative_to(root.resolve()))
            if rel in files:
                key = (rel, int(m.group(1)), int(m.group(2)))
                taken[key][0] |= m.group(3).strip() != '0'
                taken[key][1] |= m.group(4).strip() != '0'
    return taken


def gaps(show, root):
    """(file, line, way never taken) of every branch of the core not taken one way."""
    taken = collections.defaultdict(lambda: [False, False])
    current = None
    for line in Path(show).read_text(errors='replace').splitlines():
        m = re.match(r'^(/\S+\.rs):$', line.strip())
        if m:
            current = m.group(1)
            continue
        m = re.search(r'Branch \((\d+):(\d+)\): \[True: ([^,]+), False: ([^\]]+)\]', line)
        if m and current:
            rel = str(Path(current).resolve().relative_to(root.resolve()))
            if rel in CORE:
                key = (rel, int(m.group(1)), int(m.group(2)))
                taken[key][0] |= m.group(3).strip() != '0'
                taken[key][1] |= m.group(4).strip() != '0'
    return sorted((f, l, c, 'true' if not t else 'false') for (f, l, c), (t, fa) in taken.items() if not (t and fa))


def main():
    show, root = sys.argv[1], Path(sys.argv[2])
    known = exceptions(root / 'safety/coverage_exceptions.yaml')
    used, unexcused = set(), []
    sources = {}
    tests = {}
    for f, l, c, never in gaps(show, root):
        lines = sources.setdefault(f, (root / f).read_text().splitlines())
        if l in tests.setdefault(f, test_lines(lines)):
            continue
        text = lines[l - 1]
        why = [i for i, e in known.items()
               if e.get('file') == f and e.get('condition', '\0') in text and e.get('never') == never]
        if why:
            used.update(why)
        else:
            unexcused.append(f'{f}:{l}:{c} never {never}: {text.strip()}')
    # Only a defensive exception that excuses nothing is wrong: an interleaving is taken in
    # some runs, and what the system or a machine allows depends on where it runs (the CI
    # gives real time, a laptop may not).
    unused = sorted(set(known) - used)
    stale = [i for i in unused if known[i].get('kind') == 'defensive']
    for u in unexcused:
        print(f'not covered, and no exception says why: {u}')
    for s in stale:
        print(f'{s} excuses no branch any more: remove it')
    for i in sorted(set(unused) - set(stale)):
        print(f'{i} ({known[i].get("kind")}) was taken this time')
    print(f'{len(unexcused)} branches of the core not covered; {len(used)} exceptions used, {len(stale)} stale')
    tools = taken_of(show, root, INFORM)
    if tools:
        both = sum(1 for t, f in tools.values() if t and f)
        print(f'tools, for information: {both} of {len(tools)} branches taken both ways '
              f'({100 * both / len(tools):.1f} %)')
    return 1 if unexcused or stale else 0


if __name__ == '__main__':
    sys.exit(main())

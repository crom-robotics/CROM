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

# One way to do each thing (D-118): what has a home of its own is done nowhere else. Counts,
# in the sources of the crates (not their tests, not comments), the ways that were replaced
# by one mechanism, outside its home. What is still left is listed in one_way.txt: it may
# only go down, as the unsafe budget does.
#
#   tools/one_way.sh             check (fails if something is done another way again)
#   tools/one_way.sh --update    lower the list to what there is now
#   tools/one_way.sh --init      make the list, once
set -euo pipefail
cd "$(dirname "$0")/.."
exec python3 -I - "$@" <<'EOF'
import collections, pathlib, re, sys

# What has a home, and where its home is: (name, what is looked for, files allowed).
COMPANION = (r'(<\w*depend>|find_package\()crom_(action_msgs|builtin_interfaces|composition_interfaces|'
             r'diagnostic_msgs|example_interfaces|geometry_msgs|lifecycle_msgs|nav_msgs|rcl_interfaces|'
             r'rosgraph_msgs|sensor_msgs|service_msgs|shape_msgs|statistics_msgs|std_msgs|std_srvs|'
             r'stereo_msgs|tf2_msgs|trajectory_msgs|type_description_interfaces|unique_identifier_msgs|'
             r'visualization_msgs)\b')

RULES = [
    ("temporary next to a file", r'with_extension\("(partial|new|tmp)"\)', ["crom-shm/src/files.rs"]),
    ("is a process alive", r'Path::new\("/proc"\)\.join\(', ["crom-shm/src/proc.rs"]),
    ("the name of the machine", r'/proc/sys/kernel/hostname', ["crom-core/src/host.rs"]),
    ("keys of the daemons on Zenoh", r'"@crom_(rewire|modes)', ["crom-core/src/keys.rs"]),
    ("a domain made without its checks", r'create_dir_all\((self\.)?(config\.)?domain\.shm_dir\(\)\)', []),
    ("a file of a domain named by hand", r'shm_dir\(\)\.join\("', []),
    ("a thread of its own", r'\bthread::(Builder::new\(\)|spawn\()|\.spawn_scoped\(', ["crom-shm/src/worker.rs"]),
    ("the state of a component, by its text", r'starts_with\("stuck', []),
    # D-198: the types of an interface package are made where they are used, from the ROS 2
    # package itself: no companion, no package of types, no macro that installs them.
    ("a companion package of ROS 2 interfaces", COMPANION, []),
    # D-199: a robot is a directory with a crom.system.yaml, found on disk; the sources of
    # crom name no robot, driver or application.
    ("a robot, a driver or an application named in the sources", r'(?i)easynav|kobuki|icreate|turtlebot|irobot', []),
    ("a package of CROM types", r'(<\w*depend>|find_package\()\s*(crom_ros_interfaces|crom_idl)\b|crom_interface_package\(', []),
]
LIST = pathlib.Path("tools/one_way.txt")

def sources():
    for path in sorted(pathlib.Path("crom/crates").glob("*/src/**/*.rs")):
        if path.name == "tests.rs":
            continue
        lines, skip, depth, after_cfg = [], False, 0, False
        for line in path.read_text(errors="replace").splitlines():
            stripped = line.strip()
            # Only the test modules are left out (`#[cfg(test)] mod x { ... }` or `mod x;`):
            # code under `#[cfg(test)]` elsewhere in a function is still read.
            if skip:
                depth += line.count("{") - line.count("}")
                if depth <= 0:
                    skip = False
                continue
            if stripped.startswith("#[cfg(test)]"):
                after_cfg = True
                continue
            if after_cfg and stripped.startswith("#["):
                continue
            if after_cfg and re.match(r'(pub(\([^)]*\))? )?mod \w+', stripped):
                after_cfg = False
                if stripped.endswith(";"):
                    continue
                depth = line.count("{") - line.count("}")
                skip = depth > 0
                continue
            after_cfg = False
            code = line.split("//")[0] if "//" in line and '"' not in line.split("//")[0] else line
            if code.strip().startswith("//"):
                continue
            lines.append(code)
        yield str(path.relative_to("crom/crates")), "\n".join(lines)

# What packages declare: their package.xml and CMakeLists.txt, outside what is not ours.
def manifests():
    skip = ("vendor", "node_modules", ".pixi", "target", "build", "install")
    for path in sorted(pathlib.Path(".").rglob("*")):
        if path.name in ("package.xml", "CMakeLists.txt") and not any(p in skip for p in path.parts):
            yield str(path), path.read_text(errors="replace")

found = collections.Counter()
for name, text in list(sources()) + list(manifests()):
    for rule, pattern, homes in RULES:
        if name in homes:
            continue
        n = len(re.findall(pattern, text))
        if n:
            found[(rule, name)] = n

allowed = collections.Counter()
if LIST.exists():
    for line in LIST.read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            rule, name, n = line.rsplit("\t", 2)
            allowed[(rule, name)] = int(n)

def write(counts):
    out = ["# What is still done another way (tools/one_way.sh, D-118): it may only go down."]
    out += [f"{rule}\t{name}\t{n}" for (rule, name), n in sorted(counts.items())]
    LIST.write_text("\n".join(out) + "\n")

over = [(k, n) for k, n in found.items() if n > allowed.get(k, 0)]
if "--init" in sys.argv:
    if LIST.exists():
        sys.exit("one way: the list exists: it only goes down (--update)")
    write(found)
    print(f"one way: {sum(found.values())} listed")
    sys.exit(0)
if "--update" in sys.argv:
    if over:
        for (rule, name), n in over:
            print(f"one way: {name}: {rule}: {n} (allowed {allowed.get((rule, name), 0)})")
        sys.exit("one way: not lowered: something is done another way again")
    write(found)
    print(f"one way: {sum(found.values())} left")
    sys.exit(0)
for (rule, name), n in over:
    print(f"one way: {name}: {rule}: {n} (allowed {allowed.get((rule, name), 0)}): use its home")
lower = [(k, n) for k, n in allowed.items() if found.get(k, 0) < n]
for (rule, name), n in lower:
    print(f"one way: {name}: {rule}: {found.get((rule, name), 0)} now, {n} listed: lower it (--update)")
if over:
    sys.exit(1)
print(f"one way: {sum(found.values())} left, none new")
EOF

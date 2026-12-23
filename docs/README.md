# CROM documentation

CROM is in its first steps: these pages describe what works today, and they change with it.

| Page | What it covers |
|---|---|
| [Getting started](getting-started.md) | Install, run a talker and a listener, mix them with ROS 2 nodes, look at the system |
| [From ROS 2 to CROM](ros2-to-crom.md) | The words of ROS 2 and their names in CROM, and what changes |
| [Features](features.md) | What CROM does and how it behaves: topics, writers and readers, ROS 2 graph, failures |
| [Memory of a topic](memory.md) | How much shared memory a topic takes, how it grows, and fixed topics for real time |
| [Threat model](threat-model.md) | What CROM protects, who it trusts, and what it does not protect against |
| [Safety analysis](safety-analysis.md) | The evidence for certification: hazards, failure modes, requirements, the code and tests of each, assumptions of use (written from `safety/`) |
| [Safety manual](safety-manual.md) | For whoever builds a safety system with CROM: what it guarantees, the assumptions of use, what it detects and how soon, and how to configure for safety |
| [The `crom` command](cli.md) | Monitoring, inspection, checking and the rest of the tools, from the terminal; the environment variables |
| [Crom Manager](manager.md) | The console in a browser: `crom manager start`, `status`, `stop`, and who can open it |
| [Deployment](deploy.md) | The system file, `crom deploy` to a robot, `crom doctor`, security and access, hardware that speaks only DDS |
| [Formats and versions](formats.md) | The formats of the store and on disk, the versions of the C interface, and what changed in each |
| [C++ API](api-cpp.md) | Components, inputs and outputs, generated messages |
| [Python API](api-python.md) | Components, inputs and outputs, messages built at run time |
| [Ada API](api-ada.md) | Components, inputs and outputs, generated messages |
| [TypeScript API](api-typescript.md) | Components, topics and cycles from Node; messages in CDR for Node and browsers |
| [Rust API](api-rust.md) | Components, inputs and outputs, messages |
| [C interface](api-c.md) | The boundary other languages are built on |
| [Design](design.md) | Why CROM is the way it is: every decision with its reasons, what was rejected, and the rules a change must respect. Give it to your AI assistant before contributing |
| [Extending `crom`](extending.md) | Commands of your own: what they get, which API to use, how to test them, a template |

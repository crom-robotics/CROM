# Extending crom: commands of your own

Every command of `crom` could have been written by someone outside CROM: it uses the public
API of the core, which every language reaches. This document is the contract for writing
one, and the tools to test it the way CROM tests its own.

## What an extension is

`crom foo args...`, when `foo` is not a command of `crom`, runs `crom-foo args...`. The
program is found on the `PATH`, or in `lib/<package>/` of an installed package (colcon or
pixi: `AMENT_PREFIX_PATH`, `CONDA_PREFIX`). A command of `crom` is never replaced by one
(`crom-ps` does not change `crom ps`). Its exit is the exit of `crom`.

- **Its name:** the program `crom-<name>`; the package, by convention, `crom_ext_<name>`.
- **Its help:** `crom-<name> --help` prints one line first, which `crom help` lists next to
  the name. The completion of the shell knows the extensions.
- **Its language:** any. Python and the other bindings reach the same core as `crom`.

`crom_examples` installs two: `crom-hello` (reads `crom ps --json` by calling `crom` back)
and `crom-topics` (`crom topic list` written again with the API only; a test checks that the
two always say the same).

## What it is given

`crom` runs it with the context it works in:

| Variable | What it is |
|---|---|
| `CROM_DOMAIN` | the number of the domain |
| `CROM_DOMAIN_DIR` | the directory of the domain (its shared memory) |
| `CROM_ZENOH_ROUTER`, `CROM_SECURITY_DIR` | the router and the security, as `crom` takes them, if set |
| `CROM_CLI` | the path of `crom`, to call it back |

`ROS_DOMAIN_ID` and `CROM_SHM_DIR` are those of the user, as for `crom`: the API finds the
same domain from them.

## What it uses

The public API, in the language of the extension. A tool looks at a domain **without being a
component**: what it reads does not make it appear in `crom ps`.

| To | Rust | C++ | Python | TypeScript | Ada |
|---|---|---|---|---|---|
| see what `crom <cmd> --json` says | `crom::system::answer` | `crom::system_view` | `crom.system_view` | `systemView` | `Crom.Manage.System_View` |
| follow it (`crom top`, `crom usage`) | `crom::system::Watch` | `crom::system_watch` | `crom.system_watch` | `systemWatch` | `Crom.Manage.System_Watch` |
| change components (`crom lifecycle set`, `param set`), describe their parameters | `crom::manage::Manager` | `crom::system_manager` | `crom.system_manager` | `systemManager` | `Crom.Manage.Create (Manager)` |
| change the mode (`crom mode set`) | `crom::modes::Modes::of_domain` | `crom::system_modes` | `crom.system_modes` | `systemModes` | `Crom.Modes.Create (Modes)` |
| rewire components (`crom remap`) | `crom::remote` | `crom::remote` | `crom.remote` | `remote` | `Crom.Remote` |
| the clock (`crom clock pin`) | `crom::clock` | `crom::clock` | `crom.clock` | `clock` | `Crom.Clock` |
| installed types and their text | `crom::types` | `crom::type_definition` | `crom.type_definition` | `typeDefinition` | `Crom.Generic_Topics` |
| topics as CDR bytes, any type | `connect_in_bytes` | `connect_in_generic` | `connect_in_generic` | `connectInGeneric` | `Crom.Generic_Topics` |
| recordings, traces, black box | `crom-formats` | | | | |
| stop in order, say why | `crom::init`, `ok`, `why` | the same | the same | the same | `Crom.Init`, `Ok`, `Why` |

What the answers say is in their `--json` shapes, the same for every language (in
TypeScript, typed by `@crom/types`). Nothing under the API (the files and pages of a domain,
the mailbox of its daemon) is an interface: it changes between versions without notice.

## Versions it can rely on

- **The C interface:** a binding refuses a library of another version when it loads it
  (`crom_abi_major()`/`crom_abi_minor()` against the `CROM_ABI_MAJOR`/`CROM_ABI_MINOR` it was
  built for: the same major, a minor no older), and says which.
  An extension in C checks the same.
- **The answers:** every JSON answer has `"version"`, the version of its format (1). Read it,
  and refuse one you do not know instead of guessing: fields are only added within a
  version.
- **Calling `crom` back:** `CROM_CLI` with `--json`, and the same `"version"` rule.

## In a sealed system and in `crom check`

An extension that only looks is no component, and a sealed system lets it look. One that
makes a component is a component like any other: in a sealed system it runs only if it is in
the seal (declared in the system file, `crom check --seal`), and `crom check` reads what it
declares (`--crom-describe`) as it does for any program.

## Testing it

The tests of an extension run against a domain of its own, as those of CROM do: never the
domain of the user, never one shared with another test.

- **Python:** `crom.testing`:

  ```python
  from crom import testing

  with testing.Domain() as domain:           # its own directory and domain, removed after
      talker = domain.run('talker')          # a program with the environment of the domain
      testing.wait_until(lambda: '/chatter' in domain.crom('topic', 'list').stdout,
                         'the talker publishes')
      with testing.FakeDaemon(domain):       # what needs a daemon (clock pin) finds one
          ...
  ```

- **Rust:** `crom::testing::{TestDomain, wait_until, FakeDaemon}`, the same three.

A test that waits says what it waited for when it gives up, and never waits without a
limit.

## A template

`templates/crom_ext_python` in the CROM repository is a whole package: `package.xml`,
`CMakeLists.txt` that installs `crom-<name>`, the program, and a test with `crom.testing`.
Copy it, rename `example` everywhere, and `colcon build`.

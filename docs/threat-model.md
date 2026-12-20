# Threat model

What CROM protects, who it trusts, and what it does not protect against. Each answer is a
mechanism described elsewhere in these documents: this page puts them together.

## What is protected

- **The commands that move the robot and the data they are computed from** (topics,
  services, actions): that they come from the component that should send them, unchanged,
  and in time.
- **What runs on the robot**: that the release running is the one that was built and
  signed, and, in a sealed system, that only the components, ports and types that were
  verified run.
- **The robot's availability**: that a fault in one component or in the daemon is seen and
  acted on (modes, reactions, restarts), not silently lost.

## Who CROM trusts

| Boundary | Trusted | Not trusted |
|---|---|---|
| A process on the machine | Every process of the **same user** that runs the domain | Other users of the machine |
| The network | Machines with a certificate of the user's authority (`security: on`) | Everything else on the network |
| A release | What the user's authority signed | Files changed after signing |
| The developer computer | The user and their authority key | — |

The **same-user boundary** is the one that matters most to understand. The store of a domain
lives in `/dev/shm/crom-<uid>-<domain>`, in directories only that user can open (0700): other
users can neither read nor write it. But any process of that user can, with or without the
CROM library. CROM's per-process checks (the seal, `integrity:`, activity ownership,
`fixed` slots) catch **mistakes** in components written with CROM. They are not a sandbox
against a hostile process of the same user. Untrusted code goes in another user or another
machine.

## Threats and what answers them

| Threat | Answer | What remains |
|---|---|---|
| Another user of the machine reads or writes topics | Private directories (0700) of the domain | Root can do anything |
| A component writes a topic, port or type it should not (a mistake, a stale binary) | Sealed system (`closed: true`): refused when made, said in `crom ps` | A hostile same-user process can bypass the library |
| A message damaged, mixed with another topic, or old (a bug, bad memory) | `integrity:` (CRC-32C and a sequence number), `valid_for:`, `max_age` | A CRC is not a signature: it does not stop forgery |
| A machine on the network joins the system, listens or publishes | `security: on`: mutual TLS (rmw_zenoh's), a certificate per machine from the user's authority | Off by default, as in ROS 2 (on, a node without a certificate would stop seeing the topics); one step turns it on: `security: on`, or `crom security enable` |
| A machine with a certificate does more than it should | `access:` rules per machine, enforced in the router and the nodes of the robot | Machines not named in `access:` may do everything |
| Names leave or enter the machine that should not | `network: export/import` in `cromd` | — |
| The release on the robot is changed (in transit, on its disk) | Signed manifest; checked by the robot before it starts and every time `cromd` starts; the environment's hash checked before unpacking | A binary changed inside an environment already unpacked (that needs dm-verity or IMA) |
| A compromised dependency or build | Reproducible builds (compared in CI), SBOM per release, `cargo-deny` advisories in CI, vendored crates, an `unsafe` budget that only goes down | A compromise upstream of the lock files |
| Faults injected on purpose (`crom fault`) reach a real robot | Only components that accept faults (`CROM_FAULTS=1`, or a seal that allows them) apply them | — |
| A component hangs, dies or the daemon goes away | Deadlines, `on_stuck`, the watchdog of `cromd` (systemd), `on_daemon_lost`, restarts, modes | — |

## What CROM does not protect against

- **Root, the kernel, or physical access to the robot.** Nothing in user space can.
- **A hostile process of the same user.** See the same-user boundary above.
- **Denial of service.** A same-user process can fill `/dev/shm`; anybody on the network can
  flood the router. CROM sees and says what stops (deadlines, freshness, modes), but it does
  not prevent it.
- **The developer computer.** The authority key (`~/.config/crom/security/ca.key`) signs
  both TLS certificates and releases: whoever has it can join the network and sign a
  release. It is a single key, without rotation or revocation yet.
- **The first ssh connection.** `crom deploy` accepts a new host key the first time
  (trust on first use); after that, a changed key is refused by ssh.
- **Remote operation tools.** There is no MCP server or web interface yet. Before there is
  one: authorization per operation and a record of who did what.

## Not yet

- **Separate authorities.** One key signs both the TLS certificates and the releases; a
  passphrase or a hardware token for it, rotation and revocation are planned.
- **Signed messages.** `integrity:` checks that a message is whole and in order; it does not
  prove who sent it. Systems that need that today put the machines that send in `access:`,
  with `security: on`.

## Where each mechanism is described

- A secured network and who may do what: [deploy](deploy.md#a-secured-network-security-on),
  [access](deploy.md#who-may-do-what-access), and [`crom security`](cli.md#crom-security).
- Signed releases: [deploy](deploy.md#what-runs-is-what-was-built-signed-releases).
- Checked messages: [deploy](deploy.md#checked-messages-integrity).
- A sealed system: [features](features.md#a-sealed-system-only-what-was-verified-runs).
- Reproducible builds and the SBOM: [features](features.md#built-the-same-everywhere-and-signed).

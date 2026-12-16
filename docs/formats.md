# Formats and their versions

What CROM writes has a format, and every format a version. Three rules say what happens
when versions meet.

## Shared memory: one version per domain

The store lives in shared memory and is made again when its processes start: it has no
past to keep. A domain is of one **format of the store**, `crom_shm::STORE_FORMAT`, which
sums up the formats of all its segments. The first process of a domain leaves it there
(`.format`); a process of another format does not join it, and says why, once:

```
this domain is used by processes of format 1 of the CROM store, and this program is of
format 2: a domain runs one version of CROM; stop its processes (and cromd) and start them again
```

A format left by processes that are all gone is taken over by the next one. A test of
`crom-shm` lists every segment with its version: changing one without raising
`STORE_FORMAT`, and without a line here, fails.

| Store format | Since | Segments |
|---|---|---|
| 1 | 0.0.1 | slot 4, history 2, status 5, control 1, mailbox 1, trace 1, black box ring 1, clock 1, lifeline 1, faults 1 |

## On disk: every version reads what came before

What is kept outlives the release that wrote it: the black box (`*.crombox`, kept across
releases on a robot), seals, descriptions (`--crom-describe`), recordings. Every version of
CROM reads every earlier version of each of them; a file of each version is kept in the
repository (`crom/crates/*/tests/formats/<format>/v<n>`) and read by the tests. A format that
could not be read any more would change its name, not its version.

| Format | Version | Kept for the tests |
|---|---|---|
| Black box on disk (`CRBX` records) | 1 | `crom/tests/formats/blackbox/v1.crombox` |
| Seal (`crom__sealed`) | 1 | `crom/tests/formats/seal/v1.yaml` |
| Description (`crom__describe`) | 1 | `crom-cli/tests/formats/describe/v1.yaml` |
| Recordings | MCAP, profile `ros2` | the standard: read by `ros2 bag` too |
| Answers of `--json` | 1 | (`"version"` in each answer) |

## Between machines: only additions

What crosses the network is the protocol of `rmw_zenoh`, which ROS 2 nodes speak too. CROM
only adds to it what the others ignore: the check of a signed message after the attachment
(D-110), its own liveliness tokens (`@crom/...`). A version of CROM reads what an older one
sends, and the other way round.

## The C interface

A program of C, C++, Python or Ada is built for one version of the interface
(`CROM_ABI_VERSION`), and refuses a library of another one when it loads it.

| ABI | What changed |
|---|---|
| 17 | `crom_options_t.integrity` (D-110) |
| 16 | the modes of the system (D-105) |

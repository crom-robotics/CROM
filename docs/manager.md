# Crom Manager

Crom Manager is the console of CROM in a browser. It is off until you start it, runs on your
own computer, and is reached only from it.

Today it shows the system of this machine's CROM domain as `crom ps`, `crom top` and
`crom graph` see it: an overview, the graph, the components and the topics. Rewiring, life
cycles, parameters, timings and deployments come in the next versions.

## Start, look, stop

```
$ crom manager start
Crom Manager is running: open this address in a browser
  http://127.0.0.1:7420/?token=bTqvC1wHrzt6LmnbUS6Boud3WeCkakyN7GRBoSmTkzE
Stop it with: crom manager stop
```

`start` returns as soon as the server listens; the server goes on in the background. Open
the address in any browser. If Crom Manager is already running, `start` prints the address
it already has.

| Command | What it does |
|---|---|
| `crom manager start [--port N] [--host H]` | Starts it and prints the address. It tries port 7420, or a free one if that one is taken; `--port N` asks for that port only (0: any free one). `--host`: `127.0.0.1` (default), `::1` or `localhost` |
| `crom manager status [--json]` | Says whether it runs, and its address. `--json`: `{"version": 1, "running", "answering", "url", "pid", "started_ms"}` |
| `crom manager stop [--timeout T]` | Stops it. If it has not left after `T` (10 s by default; `2.5`, `500ms`, `1min`), it is killed |

There is one Crom Manager per user. It writes down where it runs in
`$XDG_RUNTIME_DIR/crom/manager.json`; if the server is gone, `status` and `start` notice it
and clean up. What the server writes goes to `manager.log`, next to that file.

## Who can open it

- **Only from this computer.** It listens on `127.0.0.1` (or `::1`). To use it from another
  computer, forward the port over ssh, and open the address there:
  `ssh -L 7420:127.0.0.1:7420 operator-pc`.
- **Only with the token.** The address carries a secret token. Opening it starts a session
  in that browser (a cookie), and the token is removed from the address bar. Without the
  token, the pages and the API answer 401. Only you can read the token:
  `crom manager status` prints it again. Each start makes a new token.
- **Only under its own name.** Requests whose `Host` is not the server's own address are
  refused. That stops a web page from reaching it under another name (DNS rebinding).
  Changes are accepted only from the console's own pages (`Origin`).
- **Nothing from elsewhere.** The pages load nothing from the network and cannot be shown
  inside another site.
- **Programs.** A program can use the token as `Authorization: Bearer <token>`.

## What it shows

The system is looked at only while a page is open. The console runs `crom ps --json` every
second, and one `crom top --json` and one `crom graph --json` that report every second. It
shows what they say, and nothing worked out on top of it. Each view says when its look was taken, or why there is
none (for example, `crom` was not found). A value that is not known is shown as a dash,
never as zero. **Pause** freezes what is shown, while the connection goes on underneath;
**Resume** follows the system again.

| View | What it shows |
|---|---|
| **Overview** | How many CROM components run here, ROS 2 nodes, components on other machines, topics, topics with data flowing. **Needs a look**: components that are dead, stalled or held, with their cause; silent machines; topics that are read but that nobody writes; `cromd` not running; a look that failed. The CROM components by state, and the shared memory of the topics. |
| **Graph** | The map `crom graph` draws in the terminal, in the browser: a box for each CROM component, ROS 2 node and component of another machine, and a line for each topic (solid), service (dashed) and action (dotted), from who writes to who reads, moving while data flows. The colour of each is the health the core judges, the same as the terminal's, and the legend says it in words. Click a box or a line to read what the core says of it. Zoom, pan, a minimap, a search that dims the rest; a box moved by hand stays where it is left until boxes come or go. |
| **Components** | Every component and node with where it runs, its state, rate, last step, deadline, and late, held and skipped cycles. Filter by name or state, and by place. Click one to see all its figures, with their units: life cycle, real-time priority, longest step and start delay (observed: not a proven worst case), lock waits, allocations in steps, cause. |
| **Topics** | Every topic on this machine with writers and readers (here + outside), rate, age, size, shared memory and the lag of its slowest reader; the topics of other machines below. Filter by name or type. |

The colour of a state always comes with its word: `dead` and `stalled` in red, `held`,
`unconfigured` and `inactive` in amber, `finalized` in grey, the rest in green.

The cost, measured on a PC with a small system while a page is open: about 1 % of one CPU
and 62 MB of memory for the console, and 4 MB for each of `crom top` and `crom graph`, whose
CPU did not show. With no page open, it does nothing.

A `crom` older than the map (without `boxes` in `crom graph --json`) is said so in the Graph
view; the other views work with it.

## Light and dark

The console follows the system's theme. The button at the top right cycles through system,
light and dark, and the browser remembers the choice.

## API

| Request | Answer |
|---|---|
| `GET /api/v1/manager` | `{"version": 1, "manager", "instance", "pid", "started_ms", "node", "domain"}`: the server itself (never its token) |
| `GET /api/v1/system` | `{"version": 1, "watching", "ps", "top", "graph"}`: the last look of each command (or `null`), and whether the system is being looked at |
| `GET /api/v1/events` | Server-Sent Events: `manager` (the same object) on connecting, then the last looks already taken, then each new one as `sample`: `{"version": 1, "command": "ps" \| "top" \| "graph", "taken_ms", "answer", "error"}`, where `answer` is what `crom <command> --json` said (version 1, see `formats.md`) and `error` why there is none. At most 16 pages at once. A page that falls far behind in reading misses looks (each one is whole: the next one replaces it) |

Errors are `{"version": 1, "error": "<why>"}`, with the HTTP status.

## Packaging

The package is `crom_manager`, and it needs Node 18 or later. It runs the `crom` that ran it
(`CROM_CLI`), or the one on the `PATH`. The server uses nothing but Node itself. The pages
are built with React and Vite from `crom_manager/web`
(`npm ci && npm run build`), and the result, `web/dist`, is kept in the repository: building
the package never fetches anything. CI checks that `web/dist` is what the lockfile builds.
The licences of the bundled packages are in `THIRD_PARTY_LICENSES.txt`, installed with the
pages.

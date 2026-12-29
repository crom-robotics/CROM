# Crom Manager

Crom Manager is the console of CROM in a browser. It is off until you start it, runs on your
own computer, and is reached only from it.

It shows the system of a CROM domain as `crom ps`, `crom top` and `crom graph` see it (an
overview, its machines, the graph, the components and the topics), draws what each machine,
CROM and each component cost as live charts (the Dashboard, from `crom usage`), points the ports of running
components elsewhere (checked first, also by dragging a connection on the graph), takes a
component through its life cycle, changes its parameters and the mode of the system, records
traces, reads the audit trail and the black box, and deploys a system file with `crom deploy`.
Everything it does goes through CROM itself: it judges nothing on its own, and every change it
makes is in the audit trail with the user it was made for.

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
| `crom manager start [--port N] [--host H] [--system F]` | Starts it and prints the address. It tries port 7420, or a free one if that one is taken; `--port N` asks for that port only (0: any free one). `--host`: `127.0.0.1` (default), `::1` or `localhost`. `--system F`: the system file it deploys (see Deploying) |
| `crom manager status [--json]` | Says whether it runs, and its address. `--json`: `{"version": 1, "running", "answering", "url", "pid", "started_ms"}` |
| `crom manager stop [--timeout T]` | Stops it. If it has not left after `T` (10 s by default; `2.5`, `500ms`, `1min`), it is killed |

It looks at the CROM domain of the shell it was started from (`ROS_DOMAIN_ID`), and the bar
on top says which: click it to look at another domain of this machine (0 to 232). What it
knew of the domain before is forgotten. `start` and `status` say the domain, and say so when
your shell is on another one. With `CROM_SHM_DIR` set, the domain is fixed and is not
changed from the page.

What is on other machines (ROS 2 nodes, the components of a robot) comes through the `cromd`
of the domain. Crom Manager starts it if there is none, as a component does, and keeps it for
as long as it runs: a `cromd` started on demand does not leave while Crom Manager looks
through it (D-191). It
finds a robot without being told: the router of this computer if one listens, else the robot
deployed to last in the domain (see `crom daemon`).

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

The system is looked at only while a page is open. Every second, the console takes what
`crom ps`, `crom top` and `crom graph` say, through `@crom/node` (its calls that wait run in
a worker thread, so the console never stops meanwhile). It shows what they say, and nothing
worked out on top of it. Each view says when its look was taken, or why there is
none (for example, `crom` was not found). A value that is not known is shown as a dash,
never as zero. **Pause** freezes what is shown, while the connection goes on underneath;
**Resume** follows the system again.

It shows only what it knows (D-169). Every view says how old its evidence is: none, failed,
old (from before a reconnection), stale (older than 5 s) or current. Without current
evidence a component's health is `unknown`, never healthy. After the connection comes back,
what was shown before stays visible, marked old, and a change (a remap, a transition, a
parameter, a mode, a deploy) waits until the page has confirmed whom it talks to: every change
carries that identity, and the server refuses one meant for another (a server started again,
another domain). A look that fails is tried again once, and a newer look replaces one that
is still pending.

| View | What it shows |
|---|---|
| **Overview** | How many CROM components run here, ROS 2 nodes, components on other machines, topics, topics with data flowing. **Needs a look**: components that are dead, stalled or held, with their cause; silent machines; topics that are read but that nobody writes; `cromd` not running; a look that failed. The CROM components by state, and the shared memory of the topics. |
| **Dashboard** | What the system costs, live, as charts rather than numbers (D-154, `crom usage`): each machine (its CPU, a chart per core or a strip above 16, isolated and real-time cores marked; memory with what CROM takes; network in and out; temperature), CROM as a whole (messages and bytes per second, cycles running and not, what the daemons cost) and a card per component, the worst first (its CPU, memory and how late each of its cycles starts against its period, with a mark for every missed deadline, skipped cycle or allocation in a real-time step; its border says its health, also by its line). Every chart is a card with its title, one figure and its window (1, 5 or 10 minutes), a line over a light area and no axes; a gap where nothing is known. Pointing at a chart shows the same instant in all of them, each with its value; the changes of the audit trail are marks across them. **Open** on a component draws its CPU, memory, switches and faults large, and for each of its cycles its steps (average and largest, from its traces each second, read only while it is open) and how late it starts, with its deadline and period across when they are near. Machines that do not answer are named, not drawn. Read while a page is open; the page keeps the last ten minutes, also while another view is shown, so coming back shows what happened meanwhile; nothing else keeps anything. |
| **Machines** | Every machine of the domain CROM sees: this one, and the others through their daemons. For each, its components, how many are dead, the worst health the map gives any of them, its topics, and whether it answers (a silent one says for how long and why). The ROS 2 nodes, counted apart. |
| **Graph** | The map `crom graph` draws in the terminal, in the browser, with the same judgement of health: a box for each CROM component, ROS 2 node and component of another machine, and a line for each topic (solid), service (dashed) and action (dotted), from who writes to who reads. Marks run along the lines as in the terminal while something flows: `*` on a topic, `?` and `!` on a service, `>` and `<` on an action, faster the higher the rate. Green fine, yellow to look at, red wrong, grey quiet, cyan seen and not measured; the legend says it in words. Click a box or a line (or Tab, Shift-Tab) to read what the core says of it. **All topics** (`a`) adds the topics and services every node has. The machines that told nothing are named. Zoom, pan, a minimap, a search (`/`) that dims the rest, pause (`p`); a box moved by hand stays where it is left until boxes come or go. |
| **Components** | Every component and node with where it runs, its state, rate, last step, deadline, and late, held and skipped cycles. Filter by name or state, and by place. Click one to see all its figures, with their units: life cycle, real-time priority, longest step and start delay (observed: not a proven worst case), lock waits, allocations in steps, cause. |
| **Topics** | Every topic on this machine with writers and readers (here + outside), rate, age, size, shared memory and the lag of its slowest reader; the topics of other machines below. Filter by name or type. |

The colour of a state always comes with its word: `dead` and `stalled` in red, `held`,
`unconfigured` and `inactive` in amber, `finalized` in grey, the rest in green.

The cost, measured on a PC with a small system while a page is open: about 1 % of one CPU
and 62 MB of memory for the console, and 4 MB for each of `crom top` and `crom graph`, whose
CPU did not show. With no page open, it does nothing.

A `crom` older than the map (without `boxes` in `crom graph --json`) is said so in the Graph
view; the other views work with it.

## Pointing ports elsewhere

**In the graph**, *Rewire* (`r`) lets you drag the ends of a connection: its start (who
writes) dropped on another box makes the reader read a topic of the same type that box
writes; its end (who reads) dropped on another box makes the writer write where that box
reads. Only the ends that move a CROM component can be dragged. The change is drawn dashed
in orange, and goes through the same steps as below; the old line goes when the map shows
the new one.

In **Components**, the details of a CROM component (here or on another machine) list its
ports: what each one reads, writes, serves or asks, where it was declared and where it
points now. From the graph, the details of a box lead there. A change goes in four steps:

1. **Prepare.** *Point elsewhere* on a port, and the topic it should go to: the topics of
   the same type are offered; a service or an action takes a name. An input can wait until
   its new topic has data (two seconds by default), so it is never left without a value.
2. **Check.** CROM checks it where the component runs, as `crom remap --check` does: the
   port, the name, the type, a sealed system. Nothing changes. The page says what would
   change, and who already writes and reads where it would go (an input where nobody
   writes; an output where somebody writes already).
3. **Confirm and apply.** *Apply…* asks you to confirm, then CROM does it, all or nothing,
   between two cycles of the component. CROM checks again: what was fine a moment ago may
   not be now.
4. **Verify.** The console looks at the ports again until the port points where it was
   asked (*Verified*), or says it does not see it yet.

*Reset to declared…* points every port of the component back where it was declared. One
change at a time on a component; a refusal says why, as CROM says it. ROS 2 nodes are
shown, not rewired. A change made here lasts while the components run: it is not saved in
`crom.system.yaml`.

Every change is in the record of who did what (`crom audit`), made by the console on behalf
of the user who started it: `... for crom-manager:<user>`. A check changes nothing and is
not there.

## Life cycle, parameters and modes

The inspector of a component (Components) also has:

- **Life cycle**: its state and the transitions it allows from there (configure, activate,
  deactivate, clean up, shut down). A step of a chain follows its component and is not taken
  through one alone.
- **Parameters**: every parameter it has, with its type, value, limits and what it is for
  (`crom param describe --json`). **Change** asks for the new value, written as on a command
  line (`true`, `3`, `1.5`, `[1, 2]`, text), and sets it after a confirmation; the component
  judges it as any other value given to it, and a refusal says its reason.

**Modes** shows the modes of the system on each machine (`crom mode`): the components that
run in each, the one it is in, a change in progress and what is missing, its rules and every
change so far. **Change to…** asks for another mode, with a reason that goes into its log.

Each change is made once, after a confirmation; one change at a time on a component, and one
change of mode at a time. The console is no component itself: it asks as a tool, and every
change is in the audit trail on behalf of the user who started it (`for crom-manager:<user>`).

## What the domain kept

- **Audit trail**: who changed what in the running system (`crom audit`), newest first,
  filtered by text and by how far back. A change appears where it was asked (with the user
  it was asked for) and where it was made.
- **Black box**: whether it is on and where it keeps, what it kept lately (`crom
  blackbox`), and its incidents, each opened by its name (never a path).

These views read again every three seconds while they are shown, and not otherwise.

**Traces** records the traces of a few seconds when asked (`crom trace`): **Record the
figures** gives, for every span, how often it ran, how long it took (average, longest, 99 in
100) and how regular it was, as the core says it; **Record a timeline** draws the spans of
that time on a line, a row each (the newest 20000; what was left out or overwritten is said).
The live views go on meanwhile: what waits long goes by a worker of its own.

## Deploying

Started with a system file, the console deploys it with `crom deploy`, as you would from a
terminal, with your own ssh credentials (they never reach a page):

```bash
crom manager start --system ~/ws/crom.system.yaml
```

**Deployments** lists the machines of that file, each with what runs there (`crom deploy
status`: the release, whether it runs, its signature, the good releases kept). To deploy,
choose the machines (their order is the order of the deploy), **Check the machines** runs
`crom doctor` on each (one that is not ready blocks the deploy, with what to fix), and the
plan says what happens: one machine after another, the first alone first, and none after one
that fails. Typing the name of the system confirms it. Each machine then goes through the
steps of `crom deploy` (it checks, builds, signs and starts its release, and goes back by
itself if it does not come up), shown as they go, with what it said. A long step has a bar:
how many packages, bytes or processes of how many (a percentage only when `crom deploy` knows
the total), what it is at, and how long the step and the whole deploy have taken. A step may
count two things one after the other (bytes sent, then packages installed): the bar starts
again for the second. When the tool below has said nothing for 20 s, the page says so: it
may be working on a long piece, or stuck.

A deploy has a deadline: past it, its process group is ended (SIGTERM, then SIGKILL after
5 s) and the result is what the machine says it runs, read back with `crom deploy status`, or
"not known". A deploy is done only when `crom deploy` said so, ended with code 0 and in time;
anything else (failed, timed out, or "done" said by a run that then failed) is shown as such,
with the release found on the machine. Deployments shows what the signature of each release
covers and the last step of its switch. **Rollback…** goes back
to the good release before on one machine, after a confirmation, and **Logs** shows what its
processes said lately. One deploy or rollback at a time.

The page never runs a command nor names a file: only the file given at start, only its
machines, and `crom deploy` with fixed arguments.

## Light and dark

The console follows the system's theme. The button at the top right cycles through system,
light and dark, and the browser remembers the choice.

## API

| Request | Answer |
|---|---|
| `GET /api/v1/manager` | `{"version": 1, "manager", "instance", "pid", "started_ms", "node", "domain", "fixed_dir"}`: the server itself (never its token) |
| `GET /api/v1/system` | `{"version": 1, "watching", "ps", "top", "graph"}`: the last look of each command (or `null`), and whether the system is being looked at |
| `POST /api/v1/domain` | `{"domain"}` → the server itself, now looking at that domain (409 while a change runs, or if `CROM_SHM_DIR` fixes it) |
| `GET /api/v1/ports` | `{"version": 1, "components": [{"node", "pid", "machine", "ports": [{"kind", "declared", "current", "rosType"}]}]}`: what can be rewired, on every machine |
| `POST /api/v1/remap/check` | `{"node", "rules": {port: topic}, "when_ready_s"?}` → `{"version": 1, "node", "done": false, "rules": [{"kind", "port", "before", "now"}]}`: what it would do |
| `POST /api/v1/remap/apply` | the same, with `"timeout_s"?` → `"done": true`: what it did |
| `POST /api/v1/remap/reset` | `{"node", "timeout_s"?}` → what it did |
| `GET /api/v1/lifecycle` | `crom lifecycle list --json` |
| `POST /api/v1/lifecycle/transition` | `{"node", "transition"}` (configure, activate, deactivate, cleanup, shutdown) → `{"version": 1, "done": true}` |
| `GET /api/v1/params?node=N` | `crom param describe N --json`: every parameter with `name`, `type`, `value`, `description`, `read_only`, `range` |
| `POST /api/v1/params/set` | `{"node", "values": {name: {"type", "value"}}}`, each value as text, read as the type `describe` gave → `{"version": 1, "done": true}` |
| `GET /api/v1/modes` | `crom mode log --json`: each machine, its modes, its status and its changes |
| `POST /api/v1/mode/set` | `{"mode", "reason"?}` → `{"version": 1, "done": true}` once reached |
| `GET /api/v1/audit[?since=T]` | `crom audit --json`, of the last `T` (`30s`, `5min`, `2h`) or all |
| `GET /api/v1/blackbox[?since=T]` | `crom blackbox --json`: on, where, and the events of the last `T` (30 s if none) |
| `GET /api/v1/blackbox/incidents` | `crom blackbox incidents --json` |
| `GET /api/v1/blackbox/incident?name=X` | `crom blackbox show X --json`: `X` a name of the list, never a path |
| `GET /api/v1/traces/stats?seconds=N` | `crom trace stats --json` of the next `N` seconds (1 to 30) |
| `GET /api/v1/traces/spans?seconds=N` | the spans of the next `N` seconds: `{"version": 1, "lost", "left_out", "spans": [{"span", "start_ns", "end_ns", "scheduled_ns", "pid"}]}` |
| `GET /api/v1/deploy` | `{"version": 1, "file", "targets"}`: the system file given at start and `crom deploy check --json` of it (404 if none was given) |
| `GET /api/v1/deploy/status?target=M` | `crom deploy status --json` of machine `M` of that file |
| `GET /api/v1/deploy/doctor?target=M` | `crom doctor --json`: each check, and whether it is ready |
| `GET /api/v1/deploy/logs?target=M&lines=N` | `{"version": 1, "target", "text"}`: the last `N` lines (1 to 1000) of `crom deploy logs` |
| `POST /api/v1/deploy/apply` | `{"targets": [M, ...]}` → 202 and the job: each machine in order, the first alone first, none after one that fails |
| `POST /api/v1/deploy/rollback` | `{"target": M}` → 202 and the job |
| `GET /api/v1/deploy/job` | `{"version": 1, "job"}`: the last deploy or rollback, running or ended, each machine with its state (pending, running, done, failed, skipped), step, release, why and last lines; also the event `deploy` as it changes |
| `GET /api/v1/events[?all=1][&usage=1]` | Server-Sent Events: `manager` (the same object) on connecting, then the last looks already taken, then each new one as `sample`: `{"version": 1, "command": "ps" \| "top" \| "graph" \| "graph-all" \| "usage", "taken_ms", "answer", "error"}` (`graph-all`, the map with every topic, only with `?all=1`; `usage`, what the system costs, only with `usage=1`, and read only while a page asks for it), where `answer` is what `crom <command> --json` said (version 1, see `formats.md`) and `error` why there is none. At most 16 pages at once. A page that falls far behind in reading misses looks (each one is whole: the next one replaces it) |

`node` is `machine:/node`, as `crom remap` names a component of any machine. A change is a
POST from the console's own pages (`Origin`), with a session or the token, as
`application/json` of at most 16 KiB, with the header `x-crom-identity` saying the Crom Manager
and domain the page confirmed (its `manager` event: `<instance> <pid> <started_ms> domain
<domain>`); names of at most 256 characters without spaces, at
most 32 rules, waits of at most 60 s. Errors are `{"version": 1, "error": "<why>"}`, with
the HTTP status: 400 a request badly made, 401 no session, 403 another origin, 409 a change
on that component in progress (or CROM busy), or sent for another identity than the one it
serves (none, a server started again, another domain: the page looks again), 413 too large, 415 not JSON, 422 refused by
CROM (no such component or port, another type, a value out of range, a transition not from
its state, a mode not reached), 502 CROM could not do it. A value or a reason is at most 1024
characters; at most 32 parameters at once.

## Packaging

The package is `crom_manager`, and it needs Node 18 or later. The server uses Node and
`@crom/node` and `@crom/types` (package `crom_ts`), nothing from npm. The pages
are built with React and Vite from `crom_manager/web`
(`npm ci && npm run build`), and the result, `web/dist`, is kept in the repository: building
the package never fetches anything. CI checks that `web/dist` is what the lockfile builds.
The licences of the bundled packages are in `THIRD_PARTY_LICENSES.txt`, installed with the
pages.

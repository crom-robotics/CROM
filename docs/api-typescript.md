# TypeScript API

The `crom_ts` package: two packages of Node, found through `NODE_PATH` once the workspace is
sourced. `@crom/types` has the messages in CDR and nothing native, so a browser can use it
too; `@crom/node` is CROM for programs of Node, through the C interface. Every failure is a
`CromError` with a `status` (`Status`) that says what kind it is.

TypeScript is optional, as Ada: without Node (a robot, often) `crom_ts` is not built and the
rest of the workspace builds as before; `CROM_REQUIRE_TS=1` makes that an error. A package
with programs in TypeScript checks `crom_ts_AVAILABLE` (see below).

## A talker and a listener

```ts
import { Component, init } from '@crom/node';

init();
const component = new Component('talker');
const chatter = component.connectOut('/chatter', 'example_interfaces/msg/String');
await component.run({ hz: 1 }, (cycle) => {
  chatter.set({ data: `Hello World: ${cycle.number}` });
});
```

```ts
import { Component, init } from '@crom/node';

init();
const component = new Component('listener');
const chatter = component.connectIn('/chatter', 'example_interfaces/msg/String');
await component.run({ hz: 100 }, () => {
  const message = chatter.take();
  if (message) component.info(`I heard: [${message['data']}]`);
});
```

These are `talker_ts` and `listener_ts` in `crom_examples`. They talk to the programs of
every other language and to ROS 2 nodes.

## Topics

`connectIn(topic, rosType, options?)` gives an `In`, `connectOut(topic, rosType,
options?)` an `Out`. The options are those of every language, each one checked (a wrong
one is a `CromError` with `Status.Argument` that names it): `capacity` (largest message: by
default what its type allows, or a small start that grows), `maxReaders` (64), `fixed`
(memory reserved whole and never grown, for real time), `waitFreeReaders`, `history` (for
an output: how many of its last messages are kept for readers that drain it), and the QoS
announced to ROS 2 (`depth`, `reliable`, `transientLocal`). `{ local: true }` keeps a topic
on this machine; `{ integrity: true }` checks what passes ([features](features.md#checked-messages));
`{ validFor: 0.3 }` makes each message of an output good for 0.3 s after it is published:
older, every reader of CROM takes it as none ([features](features.md#messages-that-expire)).
An input of a real-time cycle reads a writer that gives it no help (an elastic one, the gateway's included) in at most 16 tries: a read overtaken at every try is *busy*, counted, and the input keeps what it held (D-177). `{ waitFree: true }` asks such an input for wait-free reads only: an elastic writer is
then refused when its cycle starts, and `crom check` says it as an error.

| `In` | |
|---|---|
| `get()` | the latest value, or `undefined` if nothing was ever written (or it expired) |
| `take()` | the newest value if it was not taken yet |
| `drain()` | the new value of every writer, as `[message, info]` pairs (each writer in its order, writers merged by when they wrote; none that expired, none that cannot be decoded): none lost when several publish between two reads, and a loss of the writer's history is said in `info.lost` |
| `updated()` | whether a value newer than the last one read is there |
| `getFresh(maxAge)` | the value only if it is at most that many seconds old |
| `age()` | how many seconds old the last value read is, by the clock of the domain |
| `info()` | where the last value read comes from: `seq`, `stampNs`, `writer` |
| `maxAge` | the freshness contract, in seconds: a cycle runs its step only if the input is at most that old (else it is held); `undefined` for none |
| `hasWriter()`, `writers()` | whether the topic has a live writer, and how many |
| `refused()`, `invalidTimes()` | how many messages it refused and how many values it took stamped ahead of the clock (D-166); `maxAge` is the contract the core keeps |
| `lost()` | how many messages were lost: overwritten in their writer's history before a drain read them (D-171); a drain says them too, in the `lost` of the info of the next message of that writer |
| `busy()` | how many of its real-time reads found nothing because a writer without help overtook every try (D-177); the cycle judges freshness as for a sample that did not come |
| `remap(topic, whenReady?)` | points it at another topic of the same type |

**A value is accepted whole, or not at all** (D-166). The value, its `info()`, its expiry and
the topic it came from always belong to one sample, decided by the core: the binding keeps
only its decoded copy. A sample that cannot be decoded, or whose check or header does not
match, is refused: the input keeps what it had, with its own expiry, and `refused()` counts
it. A value stamped ahead of the clock of the domain is kept but never fresh
(`invalidTimes()`): a cycle that asks for freshness is held by it. Durations in seconds
(`maxAge`, `validFor`, periods, deadlines) go through the one conversion of the core: a
negative one, `NaN`, `Infinity`, or a positive one that would round to zero nanoseconds is an
error saying what it was for.

An `Out` has `set(value)` (fields not given take their defaults), `remap(topic)`,
`capacity`: how large a message fits now (an elastic topic grows when one does not; a fixed
one refuses it with `Status.TooLarge`, `rt_memory_ts` in the examples), and `readers`: how many
inputs read it right now, one for the gateway while somebody outside asks for it, for work
only worth doing when somebody looks.

`topic` of an `In` or an `Out` and `name` of a component are what the core says: the fully
qualified name, after the namespace, the remaps of the arguments (`-r chatter:=/talk`,
`-r __node:=pilot`) and `remap()`; once closed, the last one it said.

`connectInGeneric(topic, rosType, options?)` and `connectOutGeneric(topic, rosType,
options?)` read and write a topic by the name of its type, its messages as CDR bytes with
their header (`Uint8Array`): what a bridge or a recorder needs, for any installed type,
without its codec. The core checks the type against the topic, and refuses bytes that do
not start with a little-endian CDR header with `Status.Argument`, as in every language
(`ros2_raw_relay_ts` in the examples).

A component says what it has to say as a node of ROS 2 does: `component.info(text)`, and
`debug`, `warn`, `error`, `fatal`, or `log(level, text)`; on the standard error in the format
of ROS 2, and on `/rosout`. Below `info` they are left out unless the environment says
otherwise (`CROM_LOG_LEVEL=debug`).

`info('...')` from `@crom/node` (and `debug`, `warn`, `error`, `fatal`, `log(level, text)`),
functions of the package, say it as the component of the process (D-124), for a program without a component of its own: a
step of an activity of the process, a callback, main. The same line with the name of the
program, on the console, in the black box and on `/rosout`, as the node named after the
program (D-189).

## Starting, stopping and errors

A program starts and ends as in ROS 2: `init()` first, then work while `ok()` (or in a
`run`, which ends by itself).

- **`init(args?)`** takes SIGINT (Ctrl-C) and SIGTERM (what systemd, `crom deploy stop`
  and `kill` send) for an orderly stop, for the whole program, and gives `args` (the
  script and its arguments by default) to the components, which take their settings from
  them (`--ros-args -r __node:=other`, `-p name:=value`). It is optional and may be called
  again: without it, the first `ok()` or `run` takes the signals.
- **The signals belong to the core, not to Node.** A program that listens to them itself
  (`process.on('SIGINT', ...)`) does not call `init()` and runs with `handleSignals: false`:
  both cannot have them.
- **`ok()`** is true until something asks the program to stop.
- **What asks for a stop.** The first SIGINT or SIGTERM: `ok()` turns false, every run ends
  in order (the cycle in progress finishes) and every wait of CROM wakes. A **second**
  signal ends the process at once. And `shutdown('reason')` from the program itself.
- **`why()`** says what stopped it: `null`, or `{ kind: 'signal' | 'requested', signal,
  text }`, with `text` ready to print: `'SIGINT (Ctrl-C)'`, `'SIGTERM'`, or the reason
  given. The first cause stays.

```ts
init();
const robot = new Component('robot');
await robot.run({ hz: 10 }, () => {
  if (batteryLow()) shutdown('battery low');
});
console.log(`stopped: ${why()?.text}`);   // SIGINT (Ctrl-C), battery low
```

**Errors.** Every failure is a `CromError` (with `status` and `message`). After `init()`,
one that nobody catches, thrown or rejected, is said in one line, `program: what happened`,
and the program ends with 1, instead of a stack trace:

```
$ listener_ts
listener: topic '/chatter' exists with type std_msgs/msg/String, not example_interfaces/msg/String
```

A `try`/`catch` (or `.catch`) of the program still gets its errors first: catch them where
you want to do something about them. Any other error is told as Node tells it, with its
stack, and also ends the program with 1.

## Messages

`message('package/msg/Name')` gives the codec of an installed type, from its definition, as
in Python: no generation step. A message is a plain object: `create(values)` makes one with
every field at its default, `encode` and `decode` turn it into CDR and back. 64-bit integers
are `bigint`, byte arrays `Uint8Array`; a misspelled field, a value of another type or a
number that does not fit is a `CromError` with `Status.Message`. `describe('package/msg/Name')`
gives the description itself, as JSON: what a browser is sent to make the same codec with
`codecs()` from `@crom/types`. `typeDefinition('package/msg/Name')` is its text with the types
it contains, as ROS 2 bags keep it, and `installedTypes()` what is installed
(`{version, interfaces, types}`). Example: `system_type_info_ts`.

### Static types

Without anything else, a message is a `Message` (any field goes; the codec checks it when it
is encoded). `crom generate ts` gives TypeScript the types of the messages too, so that the
compiler refuses a misspelled field or a value of another type before anything runs. It
only writes types (`crom-types.d.ts`): the codecs still come from the installed definitions,
so they are never out of date. In a package, `TYPES` does it:

```cmake
crom_ts_add_program(listener_ts ts/listener.ts TYPES example_interfaces/msg/String)
```

and the same code is now typed, with nothing to change:

```typescript
const chatter = component.connectIn('/chatter', 'example_interfaces/msg/String');
const message = chatter.get(); // { data: string } | undefined
const add = component.client('/add_two_ints', 'example_interfaces/srv/AddTwoInts');
add.call({ a: 1n, b: 2n }); // int64 is bigint: { a: 1 } does not compile
```

`TYPES` takes messages and whole services and actions, and the types they contain come
along. What is written (`set`, `reply`, `feedback`, `succeed`...) may leave fields out, inside
too: they take their defaults. What is read has every field. `MessageOf<'pkg/msg/Name'>`,
`RequestOf`, `ResponseOf`, `GoalOf`, `ResultOf` and `FeedbackOf` name the types, and the
constants of `message(type).constants` are literal types. A `wstring` is a `string`, as a `string` of ROS 2 is; on the wire it is UTF-16, as ROS 2 sends it, and its bound counts UTF-16 units.

## The answers of the tools

What the commands of `crom` say with `--json` has its types in `@crom/types` (`PsAnswer`,
`TopAnswer`, `GraphAnswer`, `ModeAnswer`, `CheckAnswer`...), with nothing native: a page in a
browser that is sent `crom ps --json` reads it typed. They are written from the shapes the
commands themselves are checked against, so they say what the commands say. Times in
nanoseconds since 1970 (`now_ns`, `wall_ns`) are larger than the integers a JavaScript number
keeps exact: read them as approximate, or parse the text yourself if every nanosecond counts.

## Cycles

`component.run({ hz, maxCycles, inputs, start, onTransition, ... }, step)` runs `step(cycle)` at its rate
until a step calls `cycle.stop()`, the cycles given are done, or the component is shut down,
and resolves to what the run did. A thread of CROM keeps the rate, the deadline and the life
cycle of the component; the step runs in the thread of Node, and may be `async` (the next
cycle waits for it). No thread of CROM ever calls JavaScript: each cycle waits for the step
through a bridge (`crom_bridge_*`), and waiting for the next turn is done away from the
thread of Node, so the event loop goes on meanwhile. A slow step only delays its own cycle,
whose deadline counts it. The inputs given take a picture when the cycle begins: `get()`
gives what they held then for the whole step. What a step throws ends the run and leaves
`run`. There is no real time in TypeScript: it has one thread of JavaScript, like Python.

The contract of the cycles is that of every language:

- **`deadline`** (seconds, by default the period): how long a cycle may take before it counts
  as late. **`budget`**: how long the step takes at most; `crom check` counts on it, and a step
  that takes longer is counted (`budgetOverruns` in the report) and said. The report's `held`
  counts cycles a broken contract held, `withheld` those given to the life cycle (a
  transition, a change of parameters, D-182).
- **`onMiss`**: what a missed deadline does: `'warn'` (the default: said, at most every ten
  seconds), `'deactivate'`, `'fault'` (`onTransition` gets `'error'`) or `'stop'` (the run
  ends with `'deadline_missed'`); `['stop', 2, 5]` reacts after 2 misses in the last 5 cycles.
- **`onStale`**: the same when an input with `maxAge` keeps being stale: `['stop', 3]` after
  3 held cycles in a row (`'stale_input'`).
- **`onStuck`**: `[seconds, 'warn' | 'exit']`, a step that goes on that long is said stuck,
  or ends the process. **`onDaemonLost`**: `['stop', 5]` ends the run (`'daemon_lost'`) when
  the daemon it saw is gone 5 s; by default `'warn'` after 3 s.

A value that cannot be is a `CromError` with `Status.Argument` that names it; whether the
values hold together (more misses than cycles to count them in) the core says.

`onNewData: [inputs]` and `onRequest: [servers]` make the step also run as soon as one of its
inputs has new data or one of its servers is asked, besides its clock: it then runs as an
activity of one step with the component's name, as in every language (D-161), with the same
`start` and `onTransition`. Waking on what it does not own (`onNewDataOf`, `onTopics`) is of
an activity; without a component, a run takes neither.

`cycle.span(name, work)` runs `work` as a stretch of the step with a name in the execution
trace (`crom trace` shows it as `/relay:work`) and returns what it returns; if that is a
promise, the stretch ends when it settles. The bridge records it once the step is answered
(`crom_bridge_trace`): only inside the step, at most 64 in one step.

### The life cycle

Every component has the life cycle of a ROS 2 managed node, and its step only runs while it
is active. `start: 'unconfigured'` (or `'inactive'`) makes it wait until it is taken further
from outside (`crom lifecycle set`, or a manager). `onTransition(transition)` is its code for
each transition (`'configure'`, `'activate'`...): it returns whether it is accepted, and may
be `async`; what it throws is a failure: the transition is not made, the error processing of
ROS 2 follows (`onTransition` gets `'error'`: `true`, unconfigured; otherwise finalized for
good) and the run ends. Without it, transitions are
simply made. `lifecycleServices: true` (or `false`) says whether it offers the services of a
ROS 2 managed node; by default, when it has `onTransition` or does not start active. An option a run does not know (`realtime`: Node is never real time) is an error, as it is for an activity.
A class that extends `Component` gives its methods to `run` (`run_timer_ts`,
`lifecycle_heater_ts`, `run_activities_ts` in `crom_examples`).
`component.state` says where it is. `component.transition(name, code)` makes
one by hand while no run drives it, and `transition(name)` with its own code (`setOnTransition`,
or the `onTransition` of its class): the code runs at once there, so it cannot be `async`.
Made before a run, the run goes on from where they left it, never back down (design 9.11). A
`Tf` read in an activity is taken in when its cycle begins (`tf_activities_ts`).

### Without a component

`run({ hz }, step)` and `run({ hz, name: 'fast' }, step)`, imported from `@crom/node` with no
component, are of the component of the process: the first, its main run, which drives its
life cycle (`start`, `onTransition`); the others, its activities, which follow it. That
component is one per process, called as the script; CROM sees it, ROS 2 does not. `now()`
is the clock of the domain, in nanoseconds. Pass a duration in signed `bigint` nanoseconds
to `milliseconds()` from `@crom/node` or `@crom/types` to get fractional milliseconds as a
`number`. For example, `milliseconds(now() - start)` converts the elapsed time since `start`.

### Activities and `run(...components)`

A component keeps its activities, each a step and when it runs, and `run(...components)`
runs every activity of the components it is given (D-161), as `crom::run` does in C++ and
`crom.run` in Python:

```ts
import { Component, Cycle, run } from '@crom/node';

class Planner extends Component {
  private readonly scan = this.connectIn('/scan', 'sensor_msgs/msg/LaserScan');
  private readonly pathReady = this.trigger('path_ready');

  constructor() {
    super('planner');
    this.activity('plan', { hz: 2, raises: [this.pathReady] }, (c) => this.plan(c));
    this.activity('follow', { hz: 20, on: [this.pathReady], atMost: 50 }, (c) => this.follow(c));
    this.activity('watch', { onNewData: [this.scan] }, () => this.watch());
  }

  plan(cycle: Cycle): void { /* ... */ this.pathReady.raise(); }
  follow(cycle: Cycle): void { /* ... */ }
  watch(): void { const scan = this.scan.get(); /* ... */ }
}

const reports = await run(new Planner());   // until Ctrl-C, or until one activity ends
```

`component.activity(name, options, step)` makes an activity; `name` (letters, digits and
`_`) is its line in `crom ps` (`/planner:plan`). When it runs:

- **`hz`** or **`period`** (seconds): by its clock.
- **`onNewData: [inputs]`**: as soon as one of them has new data; they are its inputs too.
- **`onRequest: [servers]`**: as soon as one of them (a `Server`, an `ActionServer` or a
  `GoalsServer`) is asked; they are its own.
- **`onNewDataOf: [inputs]`**: as soon as one of them has new data, without owning them
  (D-162): they go on being read where the program keeps them (`drain`), and the activity
  follows them when they move to another topic.
- **`onTopics: [names]`**: as soon as one of these topics has new data, by name, without
  reading them.

Generic inputs and outputs (`connectInGeneric`, `connectOutGeneric`: `AnyIn`, `AnyOut`) are
ports as any other in `inputs`, `outputs`, `onNewData` and `onNewDataOf`.
- **`on: [triggers]`**: as soon as another activity raises one of them.
- **`atMost`**: for data, requests and triggers, at most this many runs per second (checked
  by the core, as `hz`); without it, each request is served as it comes (D-181), and
  `crom check` cannot bound the activity (unknown).

With none of `hz` and `period` it has no clock and runs only for what wakes it (the core
looks between wake-ups at a pace of its own); with neither
a clock nor something that wakes it, it is refused. **`inputs`** are inputs whose picture
each step takes (`get()` gives what they held when the step began); while the run lasts they
are used only in the steps of their activity. **`outputs`** are outputs written only by this
activity's steps: no thread of CROM writes them while the run lasts, and in its
description they are its own. With a single activity, nothing is named: every input and output of its component is its own; with several, each names the outputs it writes. A mailbox or a shared value is not of a component: the activity that uses it names it. Between activities of the same program the core cannot tell
them apart (all their steps run in the one thread of Node, never two at once), so that
part is the program's to keep. `maxCycles` (more than zero, as the core says in every
language: leave it out for no limit), `deadline`,
`budget`, `onMiss`, `onStale`, `onStuck` and `onDaemonLost` are those of `run` (see Cycles).
A value that cannot be is a `CromError` with `Status.Argument`.

`component.trigger(name)` is a trigger of the component between its activities: one whose
`raises` names it calls `trigger.raise()` in its step, and those whose `on` names it run at
once. Raising it anywhere else is refused, and the core refuses a run with a trigger nobody
raises or nobody runs on.

The life cycle: `component.startIn('unconfigured')` (or `'inactive'`) makes the run wait
until it is taken further from outside (`crom lifecycle set`); `'active'` is the default.
`component.setOnTransition(code)` gives its code for each transition (`'configure'`,
`'activate'`...): it returns whether it is accepted, and may be `async`. Without it, a
class that extends `Component` may have a method `onTransition(transition)`; otherwise they
are simply made. A transition whose code throws is a failure (the error processing follows),
and what it threw leaves `run` when the run ends.

`run(a, b)` runs the activities of several components in one run, each component with its
own life cycle; options go last: `run(node, { handleSignals: false })` leaves SIGINT and
SIGTERM to the program. It resolves, when one activity ends (the others end with it,
`'together'`), to one report per activity, in the order they were made and the components
in the order given: a `RunReport` with `component` and `activity`. A run uses the activities
up: the component makes others for another run.

Every activity runs in a thread of CROM, which keeps its schedule and hands each step to the
thread of Node through the turns of the run (`crom_turns_*`): one wait for the next turn,
away from the thread of Node, whatever the number of activities. A step may be `async`: it
holds only its own activity, whose next step waits for it, while the other activities go on.
So two async steps may be in progress at once, though their code never runs at the same
instant. What a step throws ends the run, and `run` rejects with it once everything stopped.

**A component that runs in one way** says so in its constructor, after its ports, with
`schedule` (D-174): the options of an activity and `lifecycleServices`, and its step, by
default its method `step(cycle)`. It is the component's one cycle, named as it (`/listener`),
which also makes its transitions (`onTransition`); `crom ps`, `crom lifecycle list`, `crom check`
and an order of the system file see one cycle, `/listener`. `await this.run()` runs it alone, and `run(a, b, c)` runs several, each with its schedule:

```ts
class Listener extends Component {
  readonly chatter;
  constructor() {
    super('listener');
    this.chatter = this.connectIn('/chatter', 'std_msgs/msg/String');
    this.schedule({ onNewData: [this.chatter] });   // or { hz: 2 }, { onRequest: [this.sum] }
  }
  step(): void {
    const m = this.chatter.get();
    if (m) this.info(`I heard: ${m['data']}`);
  }
}

await run(new Talker(), new Listener());
```

A second `schedule` is refused at once, and a run refuses a component with its schedule and
activities, saying to make the step one more activity. `run()` with nothing declared rejects
and says so.

### Named runs and groups

A component may also run several ways at once with `run`: `run({ hz, name: 'plan' }, step)`
is cycles of the component besides its main ones, with their own rate and their line in
`crom ps` (`/base:plan`). They follow the life cycle the main run drives, so `start` and
`onTransition` go to the main run. Their steps, like every step, run in the thread of Node,
one after another: what one decides and another uses is a plain variable, with no lock and
no mailbox. `run_process_ts` in `crom_examples` runs two on the component of the process; a
component that executes in several ways says them with activities (`run_activities_ts`).

`component.follow(leader)` makes the life cycle of `leader` its own too: components of one
process configured, activated and shut down as one. The code of the members goes in the
`onTransition` of the leader (no thread of CROM calls JavaScript, so there is no code of a
follower to call from it); `lifecycle_group_ts` in `crom_examples` does it in order, and takes back
the ones that went up when one refuses.

SIGINT and SIGTERM end every run in order (`handleSignals: false` leaves them alone); a
second one ends the process as usual (see Starting, stopping and errors). A component closes what it made with it, and the
components still open are closed when the process ends, so what they had in the domain
goes with them. Closing a component, or an input, while a run uses it is refused.

`cycle.timeReset` is true in the first step after the time of the domain started again
(another source, or a jump back: a simulator that restarts, a recording played from its
start): what the step keeps with stamps of the time before is of another time.
`cycle.deadlineMisses` and `cycle.skipped` are the cycles of the run that ended late, and
those that never started, before this one.

## Reports and offsets (D-179)

`RunReport.name` says what ran; `offset` (seconds) places an activity after the origin every
periodic activity of the run shares; `run(list, ...)` takes arrays of components; a port
closed before the run is an error that names it; a `Cycle` kept after its step refuses
`stop()` and `span()`. TypeScript has no real time, so no priority.

## Services

```ts
const service = component.serve('/add_two_ints', 'example_interfaces/srv/AddTwoInts');
await component.run({ hz: 100 }, () => {
  for (let taken = service.take(); taken; taken = service.take()) {
    const { a, b } = taken.request as { a: bigint; b: bigint };
    service.reply(taken, { sum: BigInt.asIntN(64, a + b) });
  }
});
```

```ts
const service = component.client('/add_two_ints', 'example_interfaces/srv/AddTwoInts');
const response = await service.ask({ a: 2n, b: 3n }); // serviceTimeout() (5 s) by default
```

A server takes the requests in its step and answers them, without a callback and without
waiting; `serve(answer)` answers all that arrived and says how many. The loop is the core's
(D-163): a request that cannot be read, or for which `answer` throws, gets no answer, the
others still do, and at the end the first exception of `answer` is thrown, or else the
failure the core said (`Status.Message` for a request it could not read). A server with no rate
of its own waits for them instead, without holding up the event loop:
`while (ok()) if (await service.wait(1)) service.serve(add);`. An input waits the same way
(`await input.wait(1)`, not while a run takes pictures of it). While a wait is in flight the
other calls on its handle are refused (`Status.WouldBlock`). A client's `ask(request, timeout)` (5 s when none is given, as in every language) waits for a server if there is none yet, asks,
and resolves to the answer; the wait is in a thread away from the one of Node, and after
`timeout` seconds it is a `CromError` with `Status.Unanswered`. A step does not wait: it
sends with `call(request)` and looks at `answer()` in the cycles that follow. With several
requests in flight, `call()` returns the number of each (a `bigint`) and `take()` gives the
next answer that arrived as `[number, response]`; `await client.wait(seconds)` resolves when
one may have arrived, away from the thread of Node. A client is used by one call at a time:
asks and waits go in line, and while one is in flight the other calls are refused
(`Status.WouldBlock`). A loss is never silent (D-171): answers overwritten before the client
took them, or requests its server lost because it called faster than the server took them,
make `take()` throw `Status.Lost` once for each loss (an answer that came
after it may be given first);
`server.lost()` and `client.lost()` count them.

Every wait in TypeScript takes seconds as the core does (D-118): `0` does not wait,
`Infinity` has no limit, and a negative number or `NaN` is a `CromError` with
`Status.Argument`. These are `add_two_ints_server_ts` and
`add_two_ints_client_ts` in `crom_examples`; they serve and ask the programs of every other
language and ROS 2 nodes.

## Actions

```ts
const fibonacci = component.serveAction('/fibonacci', 'example_interfaces/action/Fibonacci', {
  accept: (goal) => (goal['order'] as number) <= 45,
});
let sequence: number[] = [];
await component.run({ hz: 5 }, () => {
  const goal = fibonacci.goal();
  if (!goal) return;
  if (fibonacci.started) sequence = [0, 1];
  if (fibonacci.stopRequested()) fibonacci.canceled({ sequence });
  else if (sequence.length >= (goal['order'] as number) + 2) fibonacci.succeed({ sequence });
  else {
    sequence.push(sequence.at(-1)! + sequence.at(-2)!);
    fibonacci.feedback({ sequence });
  }
});
```

```ts
const fibonacci = component.actionClient('/fibonacci', 'example_interfaces/action/Fibonacci');
const outcome = await fibonacci.ask({ order: 10 }, { news: (news) => console.log(news['sequence']) });
// outcome.status: 'succeeded', 'canceled' or 'aborted'; outcome.result: the result.
```

A server pursues one goal at a time: in each step `goal()` gives the goal to work on (and
attends who asks for results or to stop), `started` says whether it is new, and
`feedback()`, `succeed()`, `abort()` or `canceled()` say how it goes. `accept` says which
goals it takes: the core offers them oldest first until one is taken (D-163); one that cannot
be read or for which `accept` throws is rejected, and once the core is done `goal()` throws
the first exception of `accept`, or the failure the core said. `whenBusy` what happens to a goal that arrives while another is pursued
(`'replace'`, the default, `'queue'` or `'reject'`). A client's `ask(goal, { timeout, news })`
waits for a server, sends the goal, gives each piece of news to `news` in the thread of
Node, and resolves to how it ended; past `timeout` seconds (60 if not given) the server is
asked to stop and it is a `CromError` with `Status.Unanswered`, as it is if nobody serves or
the goal is rejected. A step uses `send()`, `feedback()`, `result()` and `stop()` instead; a
program with a loop of its own waits for news with `await fibonacci.wait(seconds)`.
These are `fibonacci_action_server_ts` and `fibonacci_action_client_ts` in `crom_examples`.

```ts
const fibonacci = component.serveActionGoals('/fibonacci', 'example_interfaces/action/Fibonacci');
// In each step:
for (let asked = fibonacci.takeGoal(); asked; asked = fibonacci.takeGoal()) {
  const [id, goal] = asked;
  if ((goal['order'] as number) >= 0) fibonacci.accept(id); else fibonacci.reject(id);
}
for (let id = fibonacci.takeCancel(); id; id = fibonacci.takeCancel()) fibonacci.canceled(id, { sequence: [] });
for (const id of fibonacci.pursued()) fibonacci.feedback(id, { sequence: [0, 1] });
```

`serveActionGoals` pursues several goals at once, each named by 16 bytes (a `Uint8Array`):
`takeGoal()` gives the next one asked for, to `accept` or `reject` (one that cannot be decoded
is rejected and thrown); `takeCancel()` the next one asked to stop, which is still pursued
until the step says how it ended; `pursued()` those being pursued; `status(id)` where one is
(`'unknown'`, `'accepted'`, `'executing'`, `'canceling'`); `feedback(id, news)`, and
`succeed`, `abort` or `canceled(id, result)`. Every call looks at what arrived, answering who
asks for a result; `poll()` only looks.

## Parameters

```ts
const maxSpeed = component.param('max_speed', 1.0, { description: 'm/s', range: [0, 2] });
const wheels = component.param('wheels', 4n, { readOnly: true });
await component.run({ hz: 2 }, () => {
  if (maxSpeed.updated()) component.info(`max_speed is now ${maxSpeed.get()}`);
});
```

`component.param(name, default, { description, readOnly, range, type, required })` declares
a parameter; its value is the default unless one was given from outside
(`--ros-args -p max_speed:=0.5`). The default fixes its type: a `boolean`, a `bigint`
(integer, as in messages), a `number` (double), a `string`, a `Uint8Array`, or an array of
one of those; `type` says it for a default that cannot (an empty array), and makes a
`number` an integer (`{ type: 'integer' }`). `get()` reads it, `updated()` says whether
another handle or somebody from outside changed it since, and `set(value)` changes it from
inside. A change from outside (`ros2 param set`, `crom param set`) is checked against what
was declared and applied between cycles; one that breaks it is refused. This is
`params_ts` in `crom_examples`.

`param.given` says whether its value was given from outside when the program started
(`-p name:=value` or a parameter file), and `component.paramGiven(name)` the same for a name
not declared. A program with a loop of its own, and no run, calls
`component.serveParameters()` there: what a run does between steps, answering what is asked
from outside about its parameters and applying the changes.

`component.paramNames()` lists what was declared and `component.paramValues()` gives every
parameter with its value now, by name: the whole configuration of a component, to show it,
save it or sign it. `component.freezeParameters(reason)` refuses from then on every change,
from outside or from inside, saying `reason` (parameters are still read, and new ones
declared), until `component.unfreezeParameters()`: what a system whose configuration was
checked does before it moves.

A program with a loop of its own keeps its pace with a `Rate`, the core's drift-free one:

```ts
const rate = new Rate(10);                 // or new Rate({ period: 0.1 })
while (ok()) {
  component.serveParameters();
  work();
  await rate.sleep();                      // away from the thread of Node
}
```

`sleep()` resolves at the next tick, not after "what is left"; if ticks already passed it
does not sleep, counts them in `missed` and goes on from now. `period` is in seconds.

## Transforms

```ts
const tf = component.tf();
await component.run({ hz: 2 }, (cycle) => {
  const found = tf.at('world', 'moon', cycle.nowNs);
  if (!found) component.info(`not known yet: ${tf.why}`);
  else component.info(`${JSON.stringify(found.transform.translation)} ${found.transform.yaw} ${found.extrapolated}`);
});
```

```ts
const tf = component.tfBroadcaster();
// Fixed, for real-time readers of /tf (D-177): its messages must fit.
const fixed = component.tfBroadcaster({ capacity: 4096, fixed: true });
tf.sendStatic('planet', 'moon', Transform.fromTranslation(0.5, 0, 0));
tf.send('world', 'planet', cycle.nowNs, Transform.fromXyYaw(x, y, heading));
```

`component.tf()` is a buffer of /tf and /tf_static that the cycles of the component keep up
to date: it takes in what arrived when each cycle begins, and holds still during the step.
A lookup (`at`, `latest`, `atThrough`) never waits: it gives a `StampedTransform` or
`undefined`, and then `why` says why: what the last lookup of the activity whose step runs
was told (of the program outside steps), so two activities never overwrite it. Instants are nanoseconds since the epoch, as `bigint`
(`cycle.nowNs`); zero asks for the latest, as in `tf2`. `set` tells the buffer alone; `update`
takes in what arrived, for a program without cycles. `Transform` (a translation and a unit
quaternion) has the core's math: `fromXyYaw`, `yaw`, `then`, `inverse`, `apply` (a point),
`rotate` (a vector: turned, not moved). With two activities, each sees what its cycle took
when it began, whatever the other takes in meanwhile, async steps included: the steps are
made in the thread of Node, and the buffer knows whose step runs.

What `tf2` writes with `*` is written with `mul`, and the messages of `geometry_msgs` are moved
by their type (TypeScript has no operators, and its messages do not carry their type):

```ts
const toWorld = robot.transform.mul(laserInRobot);              // a after b
const ahead = robot.transform.mul([1, 0, 0]);                    // a point
const goal = robot.transform.transform('geometry_msgs/msg/Pose', goalInRobot);  // a copy
const seen = tf.transform('geometry_msgs/msg/PointStamped', pointStamped, 'map'); // by its header
const v = tf.lookupVelocity('base_link', 'odom', cycle.nowNs, 0.1);  // linear, angular, stampNs
```

`transform(type, value)` takes Point, Vector3 (only turned), Quaternion, Pose, Transform,
Wrench and PoseWithCovariance (its covariance turned); `tf.transform(type, msg, target)` their
stamped kinds, by the transform at the instant of the header (zero: the latest), never
waiting: a copy that says `target` and that instant, or `undefined` with `why`.
`lookupVelocity(tracking, observation, timeNs, averaging, { reference, point, pointFrame })`
is `tf2`'s `lookupVelocity`, giving what `tf2` documents (design 14.9). These are
`tf_broadcaster_ts` and `tf_listener_ts` in `crom_examples`.

## Rewiring

An input or an output is pointed elsewhere while it runs: `output.remap('/other')`,
`input.remap('/other')` at once, or `input.remap('/other', 0.5)` only once the new topic has
data, waiting at most half a second (not in a step). From outside, as `crom remap` does,
`remote.ports()` lists the components that can be rewired and their ports,
`remote.remap('/listener', { '/chatter': '/chatter2' })` points ports elsewhere (all or
nothing, between two cycles of the component) and `remote.reset('/listener')` takes every
port back where it was declared. `remote.check('/listener', { '/chatter': '/chatter2' })`
says what a remap would do, without doing it: the same checks, where the component runs
(`it would not be done: ...` if one fails); a remap checks again. These wait, at most
`timeout` seconds, in the thread of Node, so that what went wrong is said in full.

A program that must not stop meanwhile (a server, a console) uses `remote.portsAsync()`,
`remote.checkAsync()`, `remote.remapAsync()` and `remote.resetAsync()`: the same calls, made
in a worker thread of `@crom/node`, each a Promise with every reason whole. One worker is
started when first needed; idle, it does not keep the program alive; `stopWorker()` ends it.
`system_switchboard_ts` in `crom_examples` uses them, and checks its whole plan before it changes
anything.

An input that a run takes pictures of is used in the steps of that run only: the thread of
the cycle uses it between them, and a use from elsewhere meanwhile is refused
(`Status.WouldBlock`).

## The clock of the domain from outside: `clock`

```ts
import { clock } from '@crom/node';
clock.pin('sim');                            // what crom clock pin does
clock.pinned();                              // 'sim', or null
clock.unpin();
const { before, after } = clock.restart();   // crom fault clock reset
```

A pin lasts while the daemon of the domain lives (an error without one): `system`, `sim`, `gazebo` or `gazebo <world>`. Restarting the time is for a clock left behind: refused while a source holds it, and in a domain sealed without `faults: allowed`. The domain is the one of `ROS_DOMAIN_ID` and `CROM_SHM_DIR`. Example: `system_clock_pin_ts`.

## Modes

```ts
const modes = component.modes();          // before it runs
const asked = modes.set('nominal', 'three cycles in safe_stop');
// In a later step:
const outcome = asked.outcome();          // undefined while it is made
if (outcome && !outcome.reached) component.info(`${outcome.now} ${outcome.why} ${outcome.how}`);
```

`modes.set(mode, reason)` asks for a mode and never waits, also in a step; the request's
`outcome()` says how it ended once it has (`reached`, or the mode it is in after a failure,
why, and how: `'failed'`, `'withdrawn'`, `'in_progress'` or `'superseded'`), and `wait(timeout)`
waits for it away from the thread of Node. `status()` and `history(last)` ask the daemon:
not for a step. `component.modeEpoch` counts the times the system reached another mode, to
compare with an earlier look outside a cycle (a step reads `cycle.modeChanged`). This is
`system_mode_manager_ts` in `crom_examples`.

## The system as `crom` sees it

```ts
const topics = component.systemView('topic list');           // typed: TopicListAnswer
const info = component.systemView('topic info', '/scan');
const top = component.systemWatch();                         // `crom top --json`
const changed = top.look();                                  // TopAnswer
const map = component.systemWatch();                         // a watch for the map
const graph = map.graph();                                   // GraphAnswer, with rates
const costs = component.systemWatch();                       // a watch for usage
const used = costs.usage();                                  // UsageAnswer, with rates
```

What `crom ps`, `crom graph`, `crom topic list`, `crom topic info`, `crom node list`, `crom service list`, `crom action list`, `crom clock` and `crom lifecycle list|get` say, as their `--json` says it (the same text, with its "version"; its types in TypeScript are in `@crom/types`), comes from the core, so that a tool written in any language sees the system as `crom` does. The other machines of the domain are asked: outside a step. `system_look_around` in `crom_examples` is a complete program. What each machine, process and cycle costs comes the same way, look after look (`crom usage --json`, D-154): rates from the second look, `null` on the first; `system_usage_watch` in `crom_examples` is a complete program.

A tool that looks without being a component uses `systemView('topic list')` and `systemWatch()` from `@crom/node`: the domain of the environment; one that also changes things, `systemManager()` (transitions, parameters, `systemView('param describe', node)`) and `systemModes()`, audited for its actor (`CROM_ACTOR`) (see [Extending crom](extending.md)). In a worker, so that the thread of Node goes on while other machines are asked: `await systemViewAsync('ps')`, and `await systemWatchAsync()`, whose `look()`, `graph(all)` and `usage()` are Promises. The calls that may wait long (a remap, its check or reset, traces followed for a while) go by a worker of their own, so that they never hold a look.

## Other components, seen and asked

`component.observe('/pilot')` gives what `crom ps` reads of another component: its life
cycle (`state`), the `cause` if a reaction took it out of work, how long a stuck step has run
(`stuck`), its process and its `cycles` (rate, steps, held, deadline misses, lateness...).
`component.topicWatch('/scan')` looks at a topic again and again without subscribing, as
`crom top` does: `look()` gives its writers, rate since the look before, age, size, memory
and lag. Both outside a step.

`component.manager(timeout)`, made before the component runs, asks without waiting:
`transition('/pilot', 'deactivate')` or `setParameters('/pilot', { max_speed: 0.3 })`
(integers as `bigint`) give an `AskedRequest`, whose `outcome()` is undefined while it is
made and then `{ done }` or `{ done: false, how, why }`; it never waits, also in a step.
`wait(timeout)` waits away from the thread of Node, and ends with the text of the core if no
answer came in time. This is `system_supervisor_ts` in `crom_examples`.

`manager.systemView('graph')` asks what `component.systemView` says without waiting either
(D-151): a step that watches the system asks in one cycle and looks in a later one, where
`outcome()?.told` has the answer, read and typed as there (`GraphAnswer`).

## What TypeScript does not have

Every step runs in the one thread of JavaScript, and no thread of CROM calls JavaScript.
What needs either is not offered, by design:

- **Real time**: no `realtime` or `cpu` in a schedule, as in Python. `crom check` says so
  of a TypeScript component in a critical chain.
- **`Guarded`, `Shared`, `Mailbox`**: activities of one component share plain variables;
  their steps all run in the thread of Node, so the code of two steps never runs at the same
  instant.
- **Chains** (`crom::Activity` with steps in C++, `Chain` in Rust and Python): their steps are called one after another
  by a thread of CROM. In TypeScript each activity has its own step, and an order between
  components is declared in the system file (`system_ordered_ts`). The `chain_pipeline` example has no
  TypeScript version. So neither are the triggers of a chain (those of a component between
  its activities are: `component.trigger`), nor the rates given as a function (`hz`,
  `at_most`), nor `in_calling_thread`, which adds nothing when every step runs in the
  thread of Node.
- **Work with no step in progress** (`when_quiet`): the core does it in the thread that drives
  the life cycle, and only there takes the transitions it makes. In TypeScript that is a
  thread of CROM, which cannot call JavaScript. A component that configures itself again ends
  its run, does it (`transition()`, `set()`) and runs again. Nor, for the same reason, work in
  quiet waited for (`in_quiet`, D-180).
- **`follow` with code** (`follow_with`): the code of a follower would be called by the
  thread of its leader; it goes in the `onTransition` of the leader.
- **A node of ROS 2 in the same process**: `ros2_with_crom` puts an executor of ROS 2 and a
  real-time loop of CROM in one program (`crom_ros2`, for `rclcpp` and `rclpy`), which
  needs the threads above and a client library of ROS 2 for the language. A program of Node
  talks to ROS 2 through the topics of CROM, as every component does.

Not offered yet, though nothing stands in the way: the settings of a TF buffer (how far
ahead it extrapolates, how long it keeps: `Tf` has `at`, `latest`, `atThrough`, `set` and
`update`, with the defaults of the core), `Throttle`, setting the level of the messages
from the program (`CROM_LOG_LEVEL` does it from outside), and the report of a run while it
goes on (`crom_cycle_report`): a run gives its `RunReport` when it ends.

The examples in TypeScript (`crom_examples/ts`) are the others, as classes with their schedule
(D-174) or their activities: talker and listener, services and actions, cycles (`relay_ts`,
`run_timer_ts`, `system_lockstep_ts`, `rt_metronome_ts`, `ros2_camera_ts`), activities, groups
and life cycle (`run_activities_ts`, `run_components_ts`, `lifecycle_group_ts`,
`lifecycle_heater_ts`), modes and their parts (`system_rover_ts`, `system_mode_manager_ts`,
`system_switchboard_ts`), an order declared outside (`system_ordered_ts`), contracts
(`rt_deadman_ts`, `rt_safe_actuator_ts`, `data_checked_talker_ts`, `data_guarded_listener_ts`,
`lifecycle_watchdog_ts`, `data_local_talker_ts`, `rt_memory_ts`), transforms (`tf_activities_ts`:
two activities, each with a still view of TF), parameters, the clock, other components
(`system_supervisor_ts`, `system_type_info_ts`) and bytes (`ros2_raw_relay_ts`). Each runs in
the tests of every language.

## Programs in a package

A package with programs in TypeScript depends on `crom_ts` and compiles them with the
compiler it keeps (nothing comes from the network):

```cmake
find_package(crom_ts QUIET)
if(crom_ts_AVAILABLE)
  crom_ts_add_program(talker_ts ts/talker.ts TYPES example_interfaces/msg/String)
  install(PROGRAMS ${talker_ts_PROGRAM} DESTINATION lib/${PROJECT_NAME})
endif()
```

The program is compiled to CommonJS, because `NODE_PATH` is what finds the packages of
`crom_ts` in a workspace of colcon, and the `import` of ESM does not look at it. A program
written as ESM loads `@crom/node` with `createRequire(import.meta.url)('@crom/node')`.

## Who did what

Every change a program asks of a running system (rewiring, transitions, parameters, modes,
the clock, faults) is written where it is asked and where it is made, with the process
that asked: [`crom audit`](cli.md#crom-audit) shows it. A program that acts for somebody
says who with `CROM_ACTOR=crom-web:alice` in its environment.

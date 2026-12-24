// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// What the system costs, live, on every machine (D-154): each machine, CROM as a whole and
// each component, drawn as charts that share one time axis. The page asks for it while it is
// open and keeps the last ten minutes, also while another view is shown; nothing else keeps it.

import { useEffect, useMemo, useState } from 'react';
import type { AuditAnswer, TraceStatsAnswer } from '../../server/src/protocol';
import type { Mark, Point } from './charts';
import { Card, Chart, known, latest, mean, Strip, valueAt } from './charts';
import type { Sample, TopAnswer, TopTopic, UsageAnswer, UsageCycle, UsageMachine, UsageProcess } from './live';
import { useRead } from './manage';
import { bytes, seconds, timeOfDay } from './units';

/** How long the page keeps what it was told. */
export const KEEP_MS = 10 * 60 * 1000;
/** The windows to show. */
export const WINDOWS = [
  { label: '1 min', ms: 60 * 1000 },
  { label: '5 min', ms: 5 * 60 * 1000 },
  { label: '10 min', ms: 10 * 60 * 1000 },
] as const;
/** Above this many cores, one strip instead of a chart each. */
export const MOST_CORE_CHARTS = 16;

/** The looks of a command, the newest last, ten minutes at most; another `of` (a domain)
 * starts again. */
export function useHistory(sample: Sample | null, of: unknown = null): Sample[] {
  const [kept, setKept] = useState<{ of: unknown; looks: Sample[] }>({ of, looks: [] });
  useEffect(() => {
    if (!sample || sample.answer === null) return;
    setKept((k) => {
      const h = k.of === of ? k.looks : [];
      if (h.length > 0 && (h[h.length - 1] as Sample).taken_ms >= sample.taken_ms) return k;
      const since = sample.taken_ms - KEEP_MS;
      return { of, looks: [...h.filter((s) => s.taken_ms >= since), sample] };
    });
  }, [sample, of]);
  return kept.of === of ? kept.looks : [];
}

// A series of the history: what `of` says of each look (null: not known then).
function series<A>(history: Sample[], of: (answer: A) => number | null | undefined): Point[] {
  return history.map((s) => ({ t: s.taken_ms, v: s.answer ? (of(s.answer as unknown as A) ?? null) : null }));
}

const machineOf = (a: UsageAnswer, name: string) => a.machines.find((m) => m.machine === name);
const percent = (v: number | null) => (v === null ? 'not known' : `${(v * 100).toFixed(v < 0.1 ? 1 : 0)} %`);
const rate = (v: number | null) => (v === null ? 'not known' : `${bytes(Math.round(v))}/s`);
const celsius = (v: number | null) => (v === null ? 'not known' : `${v.toFixed(0)} °C`);

// What a chart shows at the cursor, or `summary` when it is not on it.
const at = (points: Point[], cursor: number | null, show: (v: number | null) => string, summary: string) =>
  cursor === null ? summary : `${show(valueAt(points, cursor))} at ${timeOfDay(cursor)}`;

// Every topic of a look of top, of this machine and of the others.
const topicsOf = (a: TopAnswer): TopTopic[] => [...a.topics, ...a.machines.flatMap((m) => m.topics)];

/** How a component is doing over the window: trouble (a missed deadline, a skipped cycle, a
 * cycle that is not running) first, then held, then well. */
export function healthOf(cycles: UsageCycle[][]): 'bad' | 'warn' | 'ok' {
  const flat = cycles.flat();
  if (flat.some((c) => (c.deadline_misses ?? 0) > 0 || (c.skipped ?? 0) > 0 || ['stalled', 'stopped', 'dead'].includes(c.state))) {
    return 'bad';
  }
  if (flat.some((c) => (c.held ?? 0) > 0 || c.state === 'held')) return 'warn';
  return 'ok';
}

interface Shared {
  from: number;
  to: number;
  cursor: number | null;
  onCursor: (t: number | null) => void;
  marks: Mark[];
  windowLabel: string;
}

function MachineCharts({ name, history, shared }: { name: string; history: Sample[]; shared: Shared }) {
  const { cursor } = shared;
  const of = (f: (m: UsageMachine) => number | null | undefined) => series<UsageAnswer>(history, (a) => f(machineOf(a, name) as UsageMachine));
  const newest = machineOf(history[history.length - 1]?.answer as UsageAnswer, name);
  const cpu = of((m) => m?.cpu);
  const cores = newest?.cores ?? [];
  const total = latest(of((m) => m?.memory.total));
  const used = of((m) => (m && m.memory.total !== null && m.memory.available !== null ? m.memory.total - m.memory.available : null));
  const crom = of((m) => m?.memory.crom);
  const netIn = of((m) => m?.network.in);
  const netOut = of((m) => m?.network.out);
  const temperature = of((m) => m?.temperature);
  const usedNow = latest(used);
  const memoryFigure =
    usedNow !== null && total !== null ? `${bytes(usedNow)} / ${bytes(total)} (${percent(usedNow / total)})` : 'not known';
  const coreSeries = cores.map((c) => ({
    core: c,
    points: of((m) => m?.cores.find((x) => x.core === c.core)?.busy),
  }));
  const coreNote = (c: { isolated: boolean; rt: boolean }) => [c.isolated ? 'isolated' : '', c.rt ? 'real time' : ''].filter(Boolean).join(', ');
  return (
    <section className="dash-machine" aria-label={`Machine ${name}`}>
      <h3>
        {name}
        {newest?.local ? ' (this machine)' : ''}
      </h3>
      <div className="dash-row">
        <Card title={`CPU (${cores.length} cores)`} note={shared.windowLabel} figure={at(cpu, cursor, percent, `${percent(mean(known(cpu)))} avg`)}>
          <Chart points={cpu} max={1} {...shared} label={`CPU of ${name}`} />
        </Card>
        <Card title="Memory" note="used; dashed: CROM's shared memory" figure={at(used, cursor, (v) => (v === null ? 'not known' : bytes(v)), memoryFigure)}>
          <Chart points={used} second={crom} max={total ?? undefined} {...shared} label={`Memory of ${name}, and what CROM takes`} />
        </Card>
        <Card
          title="Network"
          note="line: in; dashed: out"
          figure={at(netIn, cursor, rate, `in ${rate(latest(netIn))} · out ${rate(latest(netOut))}`)}
        >
          <Chart points={netIn} second={netOut} floor={1024} {...shared} label={`Network of ${name}`} />
        </Card>
        {known(temperature).length > 0 && (
          <Card title="Temperature" figure={at(temperature, cursor, celsius, celsius(latest(temperature)))}>
            <Chart points={temperature} floor={100} {...shared} label={`Temperature of ${name}`} />
          </Card>
        )}
      </div>
      {cores.length > MOST_CORE_CHARTS ? (
        <Card title="Cores" note="a row each; marked: isolated or real time" figure={`${cores.length} cores`}>
          <Strip
            rows={coreSeries.map(({ core, points }) => ({ label: `core ${core.core}`, points, marked: core.isolated || core.rt }))}
            from={shared.from}
            to={shared.to}
            cursor={cursor}
            onCursor={shared.onCursor}
            label={`The ${cores.length} cores of ${name}`}
          />
        </Card>
      ) : (
        <div className="dash-cores">
          {coreSeries.map(({ core, points }) => (
            <Card
              key={core.core}
              className={core.isolated || core.rt ? 'marked' : undefined}
              title={`Core ${core.core}`}
              note={coreNote(core) || undefined}
              figure={at(points, cursor, percent, percent(latest(points)))}
            >
              <Chart points={points} max={1} height={28} {...shared} label={`Core ${core.core} of ${name}`} />
            </Card>
          ))}
        </div>
      )}
    </section>
  );
}

function CromCharts({ usage, top, shared }: { usage: Sample[]; top: Sample[]; shared: Shared }) {
  const { cursor } = shared;
  const messages = series<TopAnswer>(top, (a) => {
    const rates = topicsOf(a).map((t) => t.hz);
    return rates.every((r) => r === null) ? null : rates.reduce<number>((s, r) => s + (r ?? 0), 0);
  });
  const traffic = series<TopAnswer>(top, (a) => {
    const known = topicsOf(a).filter((t) => t.hz !== null && t.size !== null);
    return known.length ? known.reduce((s, t) => s + (t.hz as number) * (t.size as number), 0) : null;
  });
  const cyclesOf = (a: UsageAnswer) => a.machines.flatMap((m) => m.cycles);
  const running = series<UsageAnswer>(usage, (a) => cyclesOf(a).filter((c) => c.state === 'running').length);
  const trouble = series<UsageAnswer>(usage, (a) => cyclesOf(a).filter((c) => c.state !== 'running').length);
  const totalCycles = latest(series<UsageAnswer>(usage, (a) => cyclesOf(a).length));
  const daemon = series<UsageAnswer>(usage, (a) => {
    const costs = a.machines.flatMap((m) => m.processes.filter((p) => p.daemon).map((p) => p.cpu));
    return costs.every((c) => c === null) ? null : costs.reduce<number>((s, c) => s + (c ?? 0), 0);
  });
  const troubleNow = latest(trouble);
  const cycleFigure =
    totalCycles === null ? 'not known' : troubleNow ? `${troubleNow} of ${totalCycles} not running` : `${totalCycles}, all running`;
  const perSecond = (v: number | null) => (v === null ? 'not known' : `${v.toFixed(0)}/s`);
  return (
    <section className="dash-crom" aria-label="CROM">
      <h3>CROM</h3>
      <div className="dash-row">
        <Card title="Messages" note="per second" figure={at(messages, cursor, perSecond, perSecond(latest(messages)))}>
          <Chart points={messages} {...shared} label="Messages per second of the domain" />
        </Card>
        <Card title="Bytes" note="per second" figure={at(traffic, cursor, rate, rate(latest(traffic)))}>
          <Chart points={traffic} floor={1024} {...shared} label="Bytes per second of the domain" />
        </Card>
        <Card title="Cycles" note="line: running; dashed: not running" figure={at(trouble, cursor, (v) => (v === null ? 'not known' : `${v} not running`), cycleFigure)}>
          <Chart points={running} second={trouble} max={totalCycles ?? undefined} {...shared} label="Cycles running and not running" />
        </Card>
        <Card title="cromd" note="CPU of the daemons" figure={at(daemon, cursor, percent, percent(latest(daemon)))}>
          <Chart points={daemon} floor={0.05} {...shared} label="What the daemons of CROM cost" />
        </Card>
      </div>
    </section>
  );
}

interface ProcessKey {
  machine: string;
  pid: number;
  start: number;
}

function ComponentCard({ who: k, history, shared, onOpen }: { who: ProcessKey; history: Sample[]; shared: Shared; onOpen: () => void }) {
  const { cursor } = shared;
  const processIn = (a: UsageAnswer): UsageProcess | undefined =>
    machineOf(a, k.machine)?.processes.find((p) => p.pid === k.pid && p.start === k.start);
  const cyclesIn = (a: UsageAnswer): UsageCycle[] => machineOf(a, k.machine)?.cycles.filter((c) => c.pid === k.pid) ?? [];
  const newest = processIn(history[history.length - 1]?.answer as UsageAnswer);
  const cpu = series<UsageAnswer>(history, (a) => processIn(a)?.cpu);
  const memory = series<UsageAnswer>(history, (a) => processIn(a)?.memory);
  const inWindow = history.filter((s) => s.taken_ms >= shared.from);
  const health = healthOf(inWindow.map((s) => cyclesIn(s.answer as UsageAnswer)));
  const names = newest?.nodes ?? [];
  const title = names.length > 1 ? `${names[0]} +${names.length - 1}` : (names[0] ?? `pid ${k.pid}`);
  const cycleNames = [...new Set(inWindow.flatMap((s) => cyclesIn(s.answer as UsageAnswer).map((c) => `${c.node}${c.role ? ` (${c.role})` : ''}`)))];
  return (
    <article className={`dash-component ${health}`} aria-label={`Component ${title}`}>
      <header>
        <span className="dash-component-name" title={names.join(' ')}>
          {title}
        </span>
        <span className="small">
          {k.machine} · pid {k.pid}
        </span>
        <button type="button" className="open" onClick={onOpen} aria-label={`Open ${title}`}>
          Open
        </button>
      </header>
      <Card title="CPU" figure={at(cpu, cursor, percent, percent(latest(cpu)))}>
        <Chart points={cpu} floor={0.05} height={28} {...shared} label={`CPU of ${title}`} />
      </Card>
      <Card title="Memory" figure={at(memory, cursor, (v) => (v === null ? 'not known' : bytes(v)), latest(memory) === null ? 'not known' : bytes(latest(memory) as number))}>
        <Chart points={memory} height={28} {...shared} label={`Memory of ${title}`} />
      </Card>
      {cycleNames.map((name) => {
        const cycleIn = (a: UsageAnswer) => cyclesIn(a).find((c) => `${c.node}${c.role ? ` (${c.role})` : ''}` === name);
        const late = series<UsageAnswer>(history, (a) => cycleIn(a)?.last_late);
        const period = latest(series<UsageAnswer>(history, (a) => cycleIn(a)?.period));
        // Each look with a missed deadline, a skipped cycle or an allocation in a real-time step.
        const trouble: Mark[] = history.flatMap((s) => {
          const c = cycleIn(s.answer as UsageAnswer);
          const what = [
            c?.deadline_misses ? 'a deadline missed' : '',
            c?.skipped ? 'a cycle skipped' : '',
            c?.allocations ? 'memory allocated in a real-time step' : '',
          ].filter(Boolean);
          return what.length ? [{ t: s.taken_ms, label: `${name}: ${what.join(', ')}`, bad: true }] : [];
        });
        return (
          <Card
            key={name}
            title={name}
            note={period ? `late, of ${seconds(period)}` : 'late'}
            figure={at(late, cursor, (v) => (v === null ? 'not known' : seconds(v)), latest(late) === null ? 'not known' : seconds(latest(late) as number))}
          >
            <Chart points={late} max={period ?? undefined} height={28} {...shared} marks={[...shared.marks, ...trouble]} label={`How late ${name} starts`} />
          </Card>
        );
      })}
    </article>
  );
}

/** The figures of the traces of one second, as they came. */
export interface TraceLook {
  t: number;
  spans: TraceStatsAnswer['spans'];
}

/** The figures of the traces while a component is opened (U4): read each second, kept ten minutes. */
export function useTraces(open: boolean): TraceLook[] {
  const read = useRead<TraceStatsAnswer>(open ? '/api/v1/traces/stats?seconds=1' : null, 1000);
  const [looks, setLooks] = useState<TraceLook[]>([]);
  useEffect(() => {
    if (!open) setLooks([]);
  }, [open]);
  useEffect(() => {
    if (!read.value) return;
    const t = Date.now();
    const spans = read.value.spans;
    setLooks((l) => [...l.filter((x) => x.t >= t - KEEP_MS), { t, spans }]);
  }, [read.value]);
  return looks;
}

// A figure of the span of a cycle in each look of the traces, in seconds.
const traced = (looks: TraceLook[], span: string, of: (s: TraceStatsAnswer['spans'][number]) => number | null): Point[] =>
  looks.map((l) => {
    const found = l.spans.find((s) => s.span === span);
    const ns = found ? of(found) : null;
    return { t: l.t, v: ns === null ? null : ns / 1e9 };
  });

/** One component opened: large charts of what it costs, and how each of its cycles keeps time. */
function ComponentDetail({
  who: k,
  history,
  traces,
  shared,
  onClose,
}: {
  who: ProcessKey;
  history: Sample[];
  traces: TraceLook[];
  shared: Shared;
  onClose: () => void;
}) {
  const { cursor } = shared;
  const processIn = (a: UsageAnswer): UsageProcess | undefined =>
    machineOf(a, k.machine)?.processes.find((p) => p.pid === k.pid && p.start === k.start);
  const cyclesIn = (a: UsageAnswer): UsageCycle[] => machineOf(a, k.machine)?.cycles.filter((c) => c.pid === k.pid) ?? [];
  const newest = history[history.length - 1]?.answer as UsageAnswer | undefined;
  const names = (newest && processIn(newest)?.nodes) ?? [];
  const of = (f: (p: UsageProcess) => number | null) => series<UsageAnswer>(history, (a) => {
    const p = processIn(a);
    return p ? f(p) : null;
  });
  const cpu = of((p) => p.cpu);
  const memory = of((p) => p.memory);
  const switches = of((p) => p.switches);
  const faults = of((p) => p.faults);
  const perSecond = (v: number | null) => (v === null ? 'not known' : `${v.toFixed(0)}/s`);
  const cycles = newest ? cyclesIn(newest) : [];
  return (
    <section className="dash-detail" aria-label={`Opened: ${names.join(' ') || `pid ${k.pid}`}`}>
      <header>
        <strong>{names.join(' ') || `pid ${k.pid}`}</strong>
        <span className="small">
          {k.machine} · pid {k.pid} · the traces of each cycle are read each second while this is open
        </span>
        <button type="button" className="open" onClick={onClose}>
          Close
        </button>
      </header>
      <div className="dash-row">
        <Card title="CPU" note="of one core" figure={at(cpu, cursor, percent, percent(latest(cpu)))}>
          <Chart points={cpu} floor={0.05} height={80} {...shared} label="CPU of the opened component" />
        </Card>
        <Card title="Memory" figure={at(memory, cursor, (v) => (v === null ? 'not known' : bytes(v)), latest(memory) === null ? 'not known' : bytes(latest(memory) as number))}>
          <Chart points={memory} height={80} {...shared} label="Memory of the opened component" />
        </Card>
        <Card title="Switches" note="not asked for, per second" figure={at(switches, cursor, perSecond, perSecond(latest(switches)))}>
          <Chart points={switches} floor={10} height={80} {...shared} label="Switches of the opened component" />
        </Card>
        <Card title="Faults" note="from disk, per second" figure={at(faults, cursor, perSecond, perSecond(latest(faults)))}>
          <Chart points={faults} floor={10} height={80} {...shared} label="Faults of the opened component" />
        </Card>
      </div>
      {cycles.map((c) => {
        const span = c.node;
        const average = traced(traces, span, (x) => x.time_avg_ns);
        const p99 = traced(traces, span, (x) => x.time_p99_ns);
        const worst = traced(traces, span, (x) => x.time_max_ns);
        const late = traced(traces, span, (x) => x.late_max_ns);
        const figure = (v: number | null) => (v === null ? 'not known' : seconds(v));
        const spread =
          traces.length === 0 ? 'reading the traces…' : `line: average; dashed: largest · p99 ${figure(latest(p99))} · max ${figure(latest(worst))}`;
        return (
          <div className="dash-row" key={`${c.node} ${c.role ?? ''}`}>
            <Card title={`${c.node}${c.role ? ` (${c.role})` : ''}: step`} note={spread} figure={at(average, cursor, figure, `avg ${figure(latest(average))}`)}>
              <Chart points={average} second={worst} references={[c.deadline].filter((d) => d > 0)} height={80} {...shared} label={`Steps of ${c.node}`} />
            </Card>
            <Card title={`${c.node}: late`} note={c.period > 0 ? `largest, of ${seconds(c.period)}` : 'largest'} figure={at(late, cursor, figure, figure(latest(late)))}>
              <Chart points={late} references={[c.period].filter((d) => d > 0)} height={80} {...shared} label={`How late ${c.node} starts`} />
            </Card>
          </div>
        );
      })}
    </section>
  );
}

const RANK = { bad: 0, warn: 1, ok: 2 } as const;

/** `usage` and `top`: what was kept of each (useHistory); `error`: why the last look of usage
 * has no answer. */
export function Dashboard({ usage: history, top: topHistory, error, paused }: { usage: Sample[]; top: Sample[]; error: string | null; paused: boolean }) {
  const [span, setSpan] = useState<number>(WINDOWS[0].ms);
  const [cursor, setCursor] = useState<number | null>(null);
  const [onMachine, setOnMachine] = useState<string>('');
  const [opened, setOpened] = useState<ProcessKey | null>(null);
  const traces = useTraces(opened !== null);
  // What changed the system, across every chart: read while the view is shown.
  const audit = useRead<AuditAnswer>('/api/v1/audit?since=10min', 5000);
  const marks: Mark[] = useMemo(
    () =>
      (audit.value?.entries ?? []).map((e) => ({
        t: e.wall_ns / 1e6,
        label: `${timeOfDay(e.wall_ns / 1e6)} ${e.op} ${e.target} ${e.detail} (${e.result}) by ${e.actor ?? e.by}`,
      })),
    [audit.value],
  );
  const to = history.length ? (history[history.length - 1] as Sample).taken_ms : 0;
  const shared: Shared = {
    from: to - span,
    to,
    cursor,
    onCursor: setCursor,
    marks,
    windowLabel: `Last ${WINDOWS.find((w) => w.ms === span)?.label ?? ''}`,
  };
  const newest = history.length ? ((history[history.length - 1] as Sample).answer as UsageAnswer) : null;
  const machines = newest?.machines.map((m) => m.machine) ?? [];
  const silent = newest?.silent ?? [];
  // Every process seen in the window, with how it is doing: the worst first, then by name,
  // so that a card does not move from one look to the next.
  const processes = useMemo(() => {
    const seen = new Map<string, { key: ProcessKey; health: 'bad' | 'warn' | 'ok'; name: string }>();
    for (const s of history) {
      if (s.taken_ms < to - span) continue;
      for (const m of (s.answer as UsageAnswer).machines) {
        if (onMachine && m.machine !== onMachine) continue;
        for (const p of m.processes.filter((x) => !x.daemon)) {
          seen.set(`${m.machine} ${p.pid} ${p.start}`, {
            key: { machine: m.machine, pid: p.pid, start: p.start },
            health: healthOf([m.cycles.filter((c) => c.pid === p.pid)]),
            name: `${p.nodes[0] ?? ''} ${m.machine} ${p.pid}`,
          });
        }
      }
    }
    return [...seen.values()].sort((a, b) => RANK[a.health] - RANK[b.health] || a.name.localeCompare(b.name));
  }, [history, to, span, onMachine]);
  return (
    <section aria-labelledby="dashboard-title" className="dashboard">
      <h1 id="dashboard-title">Dashboard</h1>
      <p className="small">
        What each machine, CROM and each component cost, live (crom usage). Read while this page is open; it keeps the
        last ten minutes, also while another view is shown.
      </p>
      <div className="dash-controls">
        <span role="group" aria-label="Window">
          {WINDOWS.map((w) => (
            <button key={w.ms} type="button" aria-pressed={w.ms === span} className={w.ms === span ? 'on' : undefined} onClick={() => setSpan(w.ms)}>
              {w.label}
            </button>
          ))}
        </span>
        {machines.length > 1 && (
          <label>
            Components of{' '}
            <select value={onMachine} onChange={(e) => setOnMachine(e.target.value)}>
              <option value="">every machine</option>
              {machines.map((m) => (
                <option key={m} value={m}>
                  {m}
                </option>
              ))}
            </select>
          </label>
        )}
        {paused && <span className="small">Paused: the charts do not move.</span>}
      </div>
      {error && <p className="error">Not known: {error}</p>}
      {!newest && !error && <p className="small">Reading what the system costs…</p>}
      {silent.map((s) => (
        <p key={s.host} className="warn-note">
          crom@{s.host}: no answer ({s.why}); not measured.
        </p>
      ))}
      {newest && (
        <>
          <h2>Machines</h2>
          {machines.map((m) => (
            <MachineCharts key={m} name={m} history={history} shared={shared} />
          ))}
          <CromCharts usage={history} top={topHistory} shared={shared} />
          <h2>Components</h2>
          {processes.length === 0 && <p className="small">No CROM process.</p>}
          {opened && <ComponentDetail who={opened} history={history} traces={traces} shared={shared} onClose={() => setOpened(null)} />}
          <div className="dash-components">
            {processes
              .filter((p) => !(opened && p.key.machine === opened.machine && p.key.pid === opened.pid && p.key.start === opened.start))
              .map((p) => (
              <ComponentCard
                key={`${p.key.machine} ${p.key.pid} ${p.key.start}`}
                who={p.key}
                history={history}
                shared={shared}
                onOpen={() => setOpened(p.key)}
              />
            ))}
          </div>
        </>
      )}
    </section>
  );
}

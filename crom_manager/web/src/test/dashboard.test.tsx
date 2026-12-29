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

// The Dashboard (D-154): charts of what the system costs, one time axis, gaps for what is not
// known, the worst component first.

import { act, cleanup, fireEvent, render, renderHook, screen } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { Card, Chart, known, latest, mean, Strip, valueAt } from '../charts';
import { Dashboard, healthOf, KEEP_MS, useHistory } from '../Dashboard';
import type { Sample, Seen, UsageAnswer, UsageCycle, UsageMachine, UsageProcess } from '../live';
import { FRESH_MS, SeenContext } from '../live';
import { sample, TOP } from './fixtures';

const T0 = Date.UTC(2026, 11, 24, 10);

function cycleOf(over: Partial<UsageCycle> = {}): UsageCycle {
  return {
    node: '/lidar', role: 'chain rt', pid: 10, state: 'running', period: 0.1, deadline: 0.1, core: 1, rt_priority: 80,
    steps: 10, held: 0, withheld: 0, deadline_misses: 0, skipped: 0, lock_waits: 0, allocations: 0, last_step: 2e-5, last_late: 4e-4,
    max_step: 3e-5, max_late: 5e-4, ...over,
  };
}

function processOf(over: Partial<UsageProcess> = {}): UsageProcess {
  return { pid: 10, start: 1, nodes: ['/lidar'], daemon: false, cpu: 0.05, memory: 4_000_000, threads: 2, switches: 0, faults: 0, ...over };
}

function machineOf(name: string, over: Partial<UsageMachine> = {}, cores = 4): UsageMachine {
  return {
    machine: name, local: name === 'lab', interval: 1, cpu: 0.25,
    cores: Array.from({ length: cores }, (_, i) => ({ core: i, busy: 0.1 * (i + 1), isolated: i === 1, rt: i === 1 })),
    memory: { total: 8e9, available: 6e9, shm: 2e6, crom: 5e7 },
    network: { in: 1000, out: 2000 }, temperature: 55,
    processes: [processOf(), processOf({ pid: 99, nodes: [], daemon: true, cpu: 0.01 })],
    cycles: [cycleOf()],
    ...over,
  };
}

const usageAt = (t: number, answer: UsageAnswer | null, error: string | null = null): Sample =>
  ({ version: 1, command: 'usage', taken_ms: t, answer, error }) as Sample;

// The Dashboard as App feeds it: what was kept of each look, and why the last has no answer.
function Fed({ usage, top, paused }: { usage: Sample | null; top: Sample | null; paused: boolean }) {
  const kept = { usage: useHistory(usage), top: useHistory(top) };
  const error = usage && usage.answer === null ? usage.error : null;
  return <Dashboard usage={kept.usage} top={kept.top} error={error} paused={paused} />;
}

const answer = (machines: UsageMachine[], silent: UsageAnswer['silent'] = []): UsageAnswer => ({ version: 1, machines, silent });

beforeEach(() => {
  // The audit trail: one change, a minute ago.
  vi.stubGlobal('fetch', (url: string) =>
    Promise.resolve(
      new Response(
        JSON.stringify(
          url.startsWith('/api/v1/traces/stats')
            ? {
                version: 1,
                spans: [
                  { span: '/lidar', count: 10, hz: 10, time_avg_ns: 20000, time_max_ns: 40000, time_p99_ns: 35000, period_avg_ns: 1e8, period_min_ns: 1e8, period_max_ns: 1e8, late_max_ns: 500000 },
                ],
              }
            : url.startsWith('/api/v1/audit')
            ? { version: 1, entries: [{ wall_ns: (T0 + 500) * 1e6, domain_ns: 0, pid: 1, op: 'mode', target: 'lab', detail: 'safe_stop', result: 'done', by: 'a', actor: null }] }
            : {},
        ),
        { status: 200 },
      ),
    ),
  );
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
});

describe('what a chart sums up', () => {
  const points = [
    { t: 1000, v: 1 },
    { t: 2000, v: null },
    { t: 3000, v: 3 },
  ];
  it('known values, their mean and the newest', () => {
    expect(known(points)).toEqual([1, 3]);
    expect(mean([1, 3])).toBe(2);
    expect(mean([])).toBeNull();
    expect(latest(points)).toBe(3);
    expect(latest([{ t: 1, v: null }])).toBeNull();
  });
  it('the value at an instant: the newest before it, if recent; not known otherwise', () => {
    expect(valueAt(points, 1500)).toBe(1);
    expect(valueAt(points, 2500)).toBeNull();
    expect(valueAt(points, 3500)).toBe(3);
    expect(valueAt(points, 9000)).toBeNull();
    expect(valueAt(points, 500)).toBeNull();
  });
});

describe('the pieces', () => {
  it('a line broken where nothing is known, the area under it, marks and the cursor', () => {
    const onCursor = vi.fn();
    const points = [
      { t: 0, v: 1 },
      { t: 10, v: 2 },
      { t: 20, v: null },
      { t: 30, v: 4 },
      { t: 40, v: 5 },
      { t: 99, v: 9 },
    ];
    const { container } = render(
      <Chart
        points={points}
        second={[{ t: 0, v: 1 }]}
        from={0}
        to={50}
        cursor={25}
        onCursor={onCursor}
        marks={[{ t: 30, label: 'a change' }, { t: 99, label: 'outside' }, { t: 40, label: 'trouble', bad: true }]}
        label="what it shows"
      />,
    );
    const line = container.querySelector('path.line') as SVGPathElement;
    // Two runs: the gap starts a new one; the point outside the window is left out.
    expect((line.getAttribute('d') ?? '').match(/M/g)).toHaveLength(2);
    expect(container.querySelector('path.second')).not.toBeNull();
    expect(container.querySelectorAll('line.mark')).toHaveLength(2);
    expect(container.querySelector('line.mark.bad title')?.textContent).toBe('trouble');
    expect(container.querySelector('line.cursor')).not.toBeNull();
    const svg = screen.getByRole('img', { name: 'what it shows' });
    vi.spyOn(svg, 'getBoundingClientRect').mockReturnValue({ left: 0, width: 100, top: 0, height: 48, right: 100, bottom: 48, x: 0, y: 0, toJSON: () => ({}) });
    fireEvent.mouseMove(svg, { clientX: 50 });
    expect(onCursor).toHaveBeenLastCalledWith(25);
    fireEvent.mouseLeave(svg);
    expect(onCursor).toHaveBeenLastCalledWith(null);
  });

  it('a chart of nothing known draws nothing, and a box of no width moves no cursor', () => {
    const onCursor = vi.fn();
    const { container } = render(<Chart points={[{ t: 5, v: null }]} from={0} to={10} cursor={null} onCursor={onCursor} label="empty" />);
    expect(container.querySelector('path.line')?.getAttribute('d')).toBe('');
    expect(container.querySelector('line.cursor')).toBeNull();
    fireEvent.mouseMove(screen.getByRole('img', { name: 'empty' }), { clientX: 3 });
    expect(onCursor).not.toHaveBeenCalled();
  });

  it('a strip: a row each, its shade how busy, the marked ones apart', () => {
    const onCursor = vi.fn();
    const { container } = render(
      <Strip
        rows={[
          { label: 'core 0', points: [{ t: 0, v: 0.5 }, { t: 5, v: null }, { t: 8, v: 1 }] },
          { label: 'core 1', points: [{ t: 0, v: 0.2 }], marked: true },
        ]}
        from={0}
        to={10}
        cursor={4}
        onCursor={onCursor}
        label="cores"
      />,
    );
    expect(container.querySelectorAll('rect.cell')).toHaveLength(3);
    expect(container.querySelectorAll('rect.cell.marked')).toHaveLength(1);
    const svg = screen.getByRole('img', { name: 'cores' });
    fireEvent.mouseMove(svg, { clientX: 1 });
    expect(onCursor).not.toHaveBeenCalled();
    vi.spyOn(svg, 'getBoundingClientRect').mockReturnValue({ left: 0, width: 10, top: 0, height: 12, right: 10, bottom: 12, x: 0, y: 0, toJSON: () => ({}) });
    fireEvent.mouseMove(svg, { clientX: 5 });
    expect(onCursor).toHaveBeenLastCalledWith(5);
    fireEvent.mouseLeave(svg);
    expect(onCursor).toHaveBeenLastCalledWith(null);
  });

  it('a card: its title, its note, its figure', () => {
    render(
      <Card title="CPU" note="Last 1 min" figure="25 % avg" className="marked">
        <span>inside</span>
      </Card>,
    );
    expect(screen.getByText('CPU')).toBeTruthy();
    expect(screen.getByText('Last 1 min')).toBeTruthy();
    expect(screen.getByText('25 % avg').closest('section')?.className).toContain('marked');
  });
});

describe('the history and the health', () => {
  it('keeps the looks in order, ten minutes at most, none twice, a failed one as a gap', () => {
    const { result, rerender } = renderHook(({ s }: { s: Sample | null }) => useHistory(s), {
      initialProps: { s: null as Sample | null },
    });
    expect(result.current).toEqual([]);
    rerender({ s: usageAt(T0, answer([])) });
    rerender({ s: usageAt(T0, answer([])) });
    rerender({ s: usageAt(T0 + 1000, null, 'lost') });
    expect(result.current.map((s) => [s.taken_ms, s.error])).toEqual([[T0, null], [T0 + 1000, 'lost']]);
    rerender({ s: usageAt(T0 + KEEP_MS + 1001, answer([])) });
    expect(result.current.map((s) => s.taken_ms)).toEqual([T0 + KEEP_MS + 1001]);
  });

  it('another domain starts again, even before its first look', () => {
    const { result, rerender } = renderHook(({ s, of }: { s: Sample | null; of: number }) => useHistory(s, of), {
      initialProps: { s: usageAt(T0, answer([])) as Sample | null, of: 1 },
    });
    rerender({ s: usageAt(T0 + 1000, answer([])), of: 1 });
    expect(result.current).toHaveLength(2);
    rerender({ s: null, of: 2 });
    expect(result.current).toEqual([]);
    rerender({ s: usageAt(T0 + 500, answer([])), of: 2 });
    expect(result.current.map((s) => s.taken_ms)).toEqual([T0 + 500]);
  });

  it('trouble, held or well', () => {
    expect(healthOf([[cycleOf()]])).toBe('ok');
    expect(healthOf([[cycleOf({ held: 2 })]])).toBe('warn');
    expect(healthOf([[cycleOf({ state: 'held' })]])).toBe('warn');
    expect(healthOf([[cycleOf({ deadline_misses: 1 })]])).toBe('bad');
    expect(healthOf([[cycleOf({ skipped: 1 })]])).toBe('bad');
    expect(healthOf([[cycleOf({ state: 'dead' })]])).toBe('bad');
    // No evidence is not health: no look, a look without cycles, counters not known (N06).
    expect(healthOf([])).toBe('unknown');
    expect(healthOf([[]])).toBe('unknown');
    expect(healthOf([[cycleOf({ held: null, deadline_misses: null, skipped: null })]])).toBe('unknown');
    expect(healthOf([[cycleOf({ deadline_misses: null })]])).toBe('unknown');
    // The newest look decides well or not known; trouble anywhere in the window is trouble.
    expect(healthOf([[cycleOf({ deadline_misses: null })], [cycleOf()]])).toBe('ok');
    expect(healthOf([[cycleOf()], []])).toBe('unknown');
    expect(healthOf([[cycleOf({ skipped: 2 })], [cycleOf({ skipped: null })]])).toBe('bad');
  });
});

describe('Dashboard', () => {
  it('before the first look, and when it cannot be known', () => {
    const { rerender } = render(<Fed usage={null} top={null} paused={false} />);
    expect(screen.getByText('Reading what the system costs…')).toBeTruthy();
    rerender(<Fed usage={usageAt(T0, null, 'no daemon')} top={null} paused={true} />);
    expect(screen.getByText('Not known: no daemon')).toBeTruthy();
    expect(screen.getByText('Paused: the charts do not move.')).toBeTruthy();
  });

  it('machines, CROM and components, the worst first; the window and the cursor shared', async () => {
    const lab = (t: number, over: Partial<UsageMachine> = {}) => machineOf('lab', over);
    const robot = machineOf(
      'robot',
      {
        temperature: null,
        network: { in: null, out: null },
        memory: { total: null, available: null, shm: null, crom: 0 },
        processes: [
          processOf({ pid: 20, nodes: ['/a', '/b'], cpu: null, memory: null }),
          processOf({ pid: 30, nodes: [], cpu: 0.5 }),
        ],
        cycles: [
          cycleOf({ pid: 20, node: '/a', role: null, deadline_misses: 1, allocations: 2 }),
          cycleOf({ pid: 30, node: '/c', state: 'held', held: 3, period: 0 }),
        ],
      },
      20,
    );
    const looks = [
      usageAt(T0, answer([lab(T0, { cpu: null }), robot])),
      usageAt(T0 + 1000, answer([lab(T0 + 1000), robot], [{ host: 'arm', gone_for: null, why: 'did not answer' }])),
    ];
    const top = { ...sample('top', TOP), taken_ms: T0 + 1000 };
    const noRates = { ...sample('top', { ...TOP, topics: TOP.topics.map((t) => ({ ...t, hz: null })), machines: [] }), taken_ms: T0 };
    const { rerender, container } = render(<Fed usage={looks[0] as Sample} top={noRates} paused={false} />);
    rerender(<Fed usage={looks[1] as Sample} top={top} paused={false} />);
    await act(async () => {
      await new Promise((r) => setTimeout(r, 10));
    });
    // Each machine, its cores: a chart each, or a strip above 16.
    expect(screen.getByRole('region', { name: 'Machine lab' })).toBeTruthy();
    expect(screen.getByText('lab (this machine)')).toBeTruthy();
    expect(screen.getByText('Core 1')).toBeTruthy();
    expect(screen.getByRole('img', { name: 'The 20 cores of robot' })).toBeTruthy();
    expect(screen.getByText('crom@arm: no answer (did not answer); not measured.')).toBeTruthy();
    // What is not known is said so, never a zero.
    expect(screen.queryByRole('img', { name: 'Temperature of robot' })).toBeNull();
    expect(screen.getAllByText('not known').length).toBeGreaterThan(0);
    // CROM: its messages, its cycles, what its daemons cost.
    expect(screen.getByText('1 of 3 not running')).toBeTruthy();
    // The components, the worst first: one that missed a deadline, then one held, then well.
    const cards = [...container.querySelectorAll('article.dash-component')];
    expect(cards.map((c) => c.className.split(' ')[1])).toEqual(['bad', 'warn', 'ok']);
    expect(screen.getAllByText('/a +1').length).toBe(1);
    expect(container.querySelector('article.dash-component line.mark.bad')).not.toBeNull();
    // The audit trail, as marks on the charts.
    const titles = [...container.querySelectorAll('line.mark title')].map((t) => t.textContent ?? '');
    expect(titles.some((t) => t.includes('mode lab safe_stop'))).toBe(true);
    // The cursor: every chart says its value there.
    const cpu = screen.getByRole('img', { name: 'CPU of lab' });
    vi.spyOn(cpu, 'getBoundingClientRect').mockReturnValue({ left: 0, width: 600, top: 0, height: 48, right: 600, bottom: 48, x: 0, y: 0, toJSON: () => ({}) });
    fireEvent.mouseMove(cpu, { clientX: 600 });
    expect(screen.getAllByText(/ at \d\d:\d\d:\d\d$/).length).toBeGreaterThan(3);
    fireEvent.mouseLeave(cpu);
    expect(screen.queryAllByText(/ at \d\d:\d\d:\d\d$/)).toHaveLength(0);
    // Another window; only the components of one machine.
    fireEvent.click(screen.getByRole('button', { name: '10 min' }));
    expect(screen.getByRole('button', { name: '10 min' }).getAttribute('aria-pressed')).toBe('true');
    expect(screen.getAllByText('Last 10 min').length).toBeGreaterThan(0);
    fireEvent.change(screen.getByRole('combobox'), { target: { value: 'lab' } });
    expect(container.querySelectorAll('article.dash-component')).toHaveLength(1);
  });

  it('no fresh evidence is not health: stale, old or failed looks make every component not known (N06)', () => {
    const lab = machineOf('lab');
    const seen = (over: Partial<Seen>): Seen => ({ now: T0 + 1000, old: [], waiting: null, ...over });
    const view = (s: Seen, usage: Sample) => (
      <SeenContext.Provider value={s}>
        <Fed usage={usage} top={null} paused={false} />
      </SeenContext.Provider>
    );
    const health = (c: HTMLElement) => [...c.querySelectorAll('article.dash-component')].map((a) => a.className.split(' ')[1]);
    const { container, rerender } = render(view(seen({}), usageAt(T0, answer([lab]))));
    expect(health(container)).toEqual(['ok']);
    expect(screen.queryByText(/^Not current/)).toBeNull();
    // The measure stopped coming: the window goes on to now, the health is not known.
    rerender(view(seen({ now: T0 + FRESH_MS + 2000 }), usageAt(T0, answer([lab]))));
    expect(health(container)).toEqual(['unknown']);
    expect(screen.getByRole('status').textContent).toMatch(/^Not current: the last measure is from .* \(7 s ago\); the health of each component is not known\.$/);
    expect(screen.getByText(/health not known/)).toBeTruthy();
    // From before the connection was lost.
    rerender(view(seen({ old: ['usage'] }), usageAt(T0, answer([lab]))));
    expect(health(container)).toEqual(['unknown']);
    expect(screen.getByRole('status').textContent).toMatch(/before the connection was lost/);
    // The last look failed: a gap, and not known.
    rerender(view(seen({ now: T0 + 1500 }), usageAt(T0 + 1000, null, 'no daemon')));
    expect(health(container)).toEqual(['unknown']);
    expect(screen.getByRole('status').textContent).toMatch(/and the last look failed/);
    // A look of now again: well.
    rerender(view(seen({ now: T0 + 2500 }), usageAt(T0 + 2000, answer([lab]))));
    expect(health(container)).toEqual(['ok']);
  });

  it('a sum of rates not known is not known, never a zero', () => {
    const noDaemonCpu = machineOf('lab', { processes: [processOf(), processOf({ pid: 99, nodes: [], daemon: true, cpu: null })] });
    const someRates = { ...sample('top', { ...TOP, topics: TOP.topics.map((t, i) => ({ ...t, hz: i === 0 ? null : 10 })) }), taken_ms: T0 };
    render(<Fed usage={usageAt(T0, answer([noDaemonCpu]))} top={someRates} paused={false} />);
    const card = (title: string) => screen.getByText(title).closest('.chart-card')?.textContent ?? '';
    expect(card('Messages')).toMatch(/not known/);
    expect(card('cromd')).toMatch(/not known/);
  });

  it('a component opened: large charts, and its cycles from their traces, read while it is open', async () => {
    const lab = machineOf('lab');
    render(<Fed usage={usageAt(Date.now(), answer([lab]))} top={null} paused={false} />);
    expect(screen.queryByRole('region', { name: /^Opened/ })).toBeNull();
    fireEvent.click(screen.getByRole('button', { name: 'Open /lidar' }));
    expect(screen.getByRole('region', { name: 'Opened: /lidar' })).toBeTruthy();
    expect(screen.getByText('reading the traces…')).toBeTruthy();
    await act(async () => {
      await new Promise((r) => setTimeout(r, 50));
    });
    expect(screen.getByText('avg 20 µs')).toBeTruthy();
    expect(screen.getByText(/p99 35 µs · max 40 µs/)).toBeTruthy();
    // The opened one is not in the grid twice.
    expect(screen.queryByRole('button', { name: 'Open /lidar' })).toBeNull();
    expect(screen.getByText('500 µs')).toBeTruthy();
    // A deadline far above the steps would flatten them: not drawn; one near is.
    const steps = screen.getByRole('img', { name: 'Steps of /lidar' });
    expect(steps.querySelector('line.reference')).toBeNull();
    const { container } = render(
      <Chart points={[{ t: 1, v: 1 }]} references={[3, 100]} from={0} to={2} cursor={null} onCursor={() => undefined} label="near" />,
    );
    expect(container.querySelectorAll('line.reference')).toHaveLength(1);
    fireEvent.click(screen.getByRole('button', { name: 'Close' }));
    expect(screen.queryByRole('region', { name: /^Opened/ })).toBeNull();
  });

  it('an opened component that has no names, a cycle the traces do not have, figures not known', async () => {
    const odd = machineOf('lab', {
      processes: [processOf({ pid: 77, nodes: [], cpu: null, memory: null, switches: null })],
      cycles: [cycleOf({ pid: 77, node: '/quiet', role: 'drives the life cycle', period: 0, deadline: 0 })],
    });
    const { rerender } = render(<Fed usage={usageAt(Date.now(), answer([odd]))} top={null} paused={false} />);
    fireEvent.click(screen.getByRole('button', { name: 'Open pid 77' }));
    expect(screen.getByRole('region', { name: 'Opened: pid 77' })).toBeTruthy();
    await act(async () => {
      await new Promise((r) => setTimeout(r, 50));
    });
    // Not in the traces: not known, never a zero; no period, no line across.
    expect(screen.getByText('/quiet (drives the life cycle): step')).toBeTruthy();
    expect(screen.getByText('avg not known')).toBeTruthy();
    expect(screen.getByText(/p99 not known · max not known/)).toBeTruthy();
    expect(screen.getByRole('img', { name: 'How late /quiet starts' }).querySelector('line.reference')).toBeNull();
    // The process is gone in the next look: what it was is not known any more.
    rerender(<Fed usage={usageAt(Date.now() + 1000, answer([machineOf('lab', { processes: [], cycles: [] })]))} top={null} paused={false} />);
    expect(screen.getByRole('region', { name: 'Opened: pid 77' })).toBeTruthy();
  });

  it('with no CROM process, says so', () => {
    const bare = machineOf('lab', { processes: [], cycles: [], temperature: null });
    render(<Fed usage={usageAt(T0, answer([bare]))} top={null} paused={false} />);
    expect(screen.getByText('No CROM process.')).toBeTruthy();
    expect(screen.getByText('0, all running')).toBeTruthy();
  });
});

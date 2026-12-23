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

// Traces recorded on request: the figures of each span as the core gives them, and the
// spans on a line of time.

import { cleanup, fireEvent, render, screen } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { ns, rowsOf, Timeline, Traces } from '../Traces';

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
});

const SPAN = (span: string, start: number, end: number, scheduled: number | null = null) => ({ span, start_ns: start, end_ns: end, scheduled_ns: scheduled, pid: 7 });

function serve(routes: Record<string, { status: number; body: unknown }>): string[] {
  const asked: string[] = [];
  vi.stubGlobal('fetch', (url: string) => {
    asked.push(url);
    const a = routes[url] ?? { status: 404, body: { version: 1, error: 'not found' } };
    return Promise.resolve({ ok: a.status === 200, status: a.status, statusText: 'x', json: () => Promise.resolve(a.body) });
  });
  return asked;
}

describe('traces', () => {
  it('times for a person, and the spans by row', () => {
    expect([ns(2.5e9), ns(1.25e6), ns(800)]).toEqual(['2.50 s', '1.25 ms', '0.8 µs']);
    const r = rowsOf([SPAN('/b', 10, 20), SPAN('/a', 5, 6), SPAN('/b', 30, 40)]);
    expect(r.rows).toEqual(['/a', '/b']);
    expect([r.from, r.to]).toEqual([5, 40]);
    expect(r.by.get('/b')).toHaveLength(2);
    expect(rowsOf([])).toMatchObject({ rows: [], from: 0, to: 1 });
  });

  it('the figures of a recording of the time chosen', async () => {
    const asked = serve({
      '/api/v1/traces/stats?seconds=5': {
        status: 200,
        body: {
          version: 1,
          spans: [{ span: '/robot', count: 100, hz: 20, time_avg_ns: 1500, time_max_ns: 9000, time_p99_ns: 8000, period_avg_ns: 5e7, period_min_ns: 4.9e7, period_max_ns: 5.1e7, late_max_ns: null }],
        },
      },
    });
    render(<Traces />);
    fireEvent.change(screen.getByLabelText('How long to record'), { target: { value: '5' } });
    fireEvent.click(screen.getByRole('button', { name: 'Record the figures' }));
    expect(screen.getByRole('button', { name: 'Recording 5 s…' })).toBeTruthy();
    await screen.findByText('20.0 Hz');
    expect(screen.getByText('50.00 ms')).toBeTruthy();
    expect(asked).toEqual(['/api/v1/traces/stats?seconds=5']);
  });

  it('a timeline, what was left out, nothing traced, and a refusal', async () => {
    serve({
      '/api/v1/traces/spans?seconds=2': { status: 200, body: { version: 1, lost: 3, left_out: 10, spans: [SPAN('/robot', 0, 1000, 0), SPAN('/robot:plan', 2000, 2500)] } },
      '/api/v1/traces/stats?seconds=2': { status: 200, body: { version: 1, spans: [] } },
    });
    render(<Traces />);
    fireEvent.click(screen.getByRole('button', { name: 'Record a timeline' }));
    await screen.findByRole('img', { name: 'The spans on a line of time' });
    expect(screen.getByText('/robot:plan')).toBeTruthy();
    expect(screen.getByText(/10 older spans left out/).textContent).toContain('3 spans overwritten');
    fireEvent.click(screen.getByRole('button', { name: 'Record the figures' }));
    await screen.findByText('No spans: nothing traced in that time.');
    cleanup();
    serve({ '/api/v1/traces/stats?seconds=2': { status: 400, body: { version: 1, error: 'seconds: a whole number from 1 to 30' } } });
    render(<Traces />);
    fireEvent.click(screen.getByRole('button', { name: 'Record the figures' }));
    expect((await screen.findByRole('alert')).textContent).toBe('seconds: a whole number from 1 to 30');
  });

  it('an empty timeline says so', () => {
    render(<Timeline answer={{ version: 1, lost: 0, left_out: 0, spans: [] }} />);
    expect(screen.getByText('No spans: nothing traced in that time.')).toBeTruthy();
  });
});

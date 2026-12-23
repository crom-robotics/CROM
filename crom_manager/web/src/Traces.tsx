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

// Traces: what the components executed and when, recorded for a few seconds on request (crom
// trace): the figures of each span, as the core gives them, and the spans on a line of time.

import { useState } from 'react';
import type { TraceSpan, TraceSpansAnswer, TraceStatsAnswer } from '../../server/src/protocol';
import { read, why } from './manage';
import { Known } from './parts';

const SECONDS = [1, 2, 5, 10];

/** A time in nanoseconds, for a person. */
export function ns(value: number): string {
  if (value >= 1e9) return `${(value / 1e9).toFixed(2)} s`;
  if (value >= 1e6) return `${(value / 1e6).toFixed(2)} ms`;
  return `${(value / 1e3).toFixed(1)} µs`;
}

/** The spans by row, the rows in order, and the time they cover. */
export function rowsOf(spans: TraceSpan[]): { rows: string[]; from: number; to: number; by: Map<string, TraceSpan[]> } {
  const by = new Map<string, TraceSpan[]>();
  let from = Infinity;
  let to = -Infinity;
  for (const s of spans) {
    (by.get(s.span) ?? by.set(s.span, []).get(s.span)!).push(s);
    from = Math.min(from, s.start_ns);
    to = Math.max(to, s.end_ns);
  }
  return { rows: [...by.keys()].sort(), from: Number.isFinite(from) ? from : 0, to: Number.isFinite(to) ? Math.max(to, from + 1) : 1, by };
}

const ROW = 22;
const LABEL = 220;
const WIDTH = 1100;

/** The spans on a line of time: a row each, a mark for each time it ran. */
export function Timeline({ answer }: { answer: TraceSpansAnswer }) {
  const { rows, from, to, by } = rowsOf(answer.spans);
  if (rows.length === 0) return <p className="small">No spans: nothing traced in that time.</p>;
  const scale = (WIDTH - LABEL - 10) / (to - from);
  const x = (t: number) => LABEL + (t - from) * scale;
  return (
    <div className="timeline">
      <svg width={WIDTH} height={rows.length * ROW + 24} role="img" aria-label="The spans on a line of time">
        {rows.map((row, i) => (
          <g key={row} transform={`translate(0, ${i * ROW})`}>
            <text x={4} y={15} className="timeline-label">
              {row}
            </text>
            <line x1={LABEL} x2={WIDTH - 10} y1={ROW - 2} y2={ROW - 2} className="timeline-axis" />
            {by.get(row)!.map((s, k) => (
              <rect key={k} x={x(s.start_ns)} y={4} width={Math.max(1, (s.end_ns - s.start_ns) * scale)} height={ROW - 8} className="timeline-span">
                <title>{`${row}: ${ns(s.end_ns - s.start_ns)}${s.scheduled_ns !== null ? `, ${ns(Math.max(0, s.start_ns - s.scheduled_ns))} after it had to start` : ''}`}</title>
              </rect>
            ))}
          </g>
        ))}
        <text x={LABEL} y={rows.length * ROW + 16} className="timeline-label">
          0
        </text>
        <text x={WIDTH - 10} y={rows.length * ROW + 16} textAnchor="end" className="timeline-label">
          {ns(to - from)}
        </text>
      </svg>
      {(answer.left_out > 0 || answer.lost > 0) && (
        <p className="warning small">
          {answer.left_out > 0 && `${answer.left_out} older spans left out. `}
          {answer.lost > 0 && `${answer.lost} spans overwritten before they could be read.`}
        </p>
      )}
    </div>
  );
}

export function Traces() {
  const [seconds, setSeconds] = useState(2);
  const [busy, setBusy] = useState<'stats' | 'spans' | null>(null);
  const [stats, setStats] = useState<TraceStatsAnswer | null>(null);
  const [spans, setSpans] = useState<TraceSpansAnswer | null>(null);
  const [error, setError] = useState<string | null>(null);
  const record = async (what: 'stats' | 'spans') => {
    setBusy(what);
    setError(null);
    try {
      if (what === 'stats') setStats(await read<TraceStatsAnswer>(`/api/v1/traces/stats?seconds=${seconds}`));
      else setSpans(await read<TraceSpansAnswer>(`/api/v1/traces/spans?seconds=${seconds}`));
    } catch (e) {
      setError(why(e));
    }
    setBusy(null);
  };
  return (
    <section aria-labelledby="traces-title">
      <h1 id="traces-title">Traces</h1>
      <p className="small">
        What the components executed and when (crom trace), recorded for a few seconds when you ask: how often each span ran, how long it took and how
        regular it was.
      </p>
      <div className="filters">
        <select aria-label="How long to record" value={seconds} onChange={(e) => setSeconds(Number(e.target.value))} disabled={busy !== null}>
          {SECONDS.map((s) => (
            <option key={s} value={s}>
              {s} s
            </option>
          ))}
        </select>
        <button type="button" className="primary" disabled={busy !== null} onClick={() => void record('stats')}>
          {busy === 'stats' ? `Recording ${seconds} s…` : 'Record the figures'}
        </button>
        <button type="button" disabled={busy !== null} onClick={() => void record('spans')}>
          {busy === 'spans' ? `Recording ${seconds} s…` : 'Record a timeline'}
        </button>
      </div>
      {error && <p className="bad" role="alert">{error}</p>}
      {stats && (
        <div className="table-wrap">
          {stats.spans.length === 0 ? (
            <p className="small">No spans: nothing traced in that time.</p>
          ) : (
            <table>
              <thead>
                <tr>
                  <th>Span</th>
                  <th className="num">Count</th>
                  <th className="num">Rate</th>
                  <th className="num">Time avg</th>
                  <th className="num">max</th>
                  <th className="num">p99</th>
                  <th className="num">Period avg</th>
                  <th className="num">min</th>
                  <th className="num">max</th>
                  <th className="num">Late max</th>
                </tr>
              </thead>
              <tbody>
                {stats.spans.map((s) => (
                  <tr key={s.span}>
                    <td>{s.span}</td>
                    <td className="num">{s.count}</td>
                    <td className="num"><Known value={s.hz} show={(v) => `${v.toFixed(1)} Hz`} /></td>
                    <td className="num"><Known value={s.time_avg_ns} show={ns} /></td>
                    <td className="num">{ns(s.time_max_ns)}</td>
                    <td className="num">{ns(s.time_p99_ns)}</td>
                    <td className="num"><Known value={s.period_avg_ns} show={ns} /></td>
                    <td className="num"><Known value={s.period_min_ns} show={ns} /></td>
                    <td className="num"><Known value={s.period_max_ns} show={ns} /></td>
                    <td className="num"><Known value={s.late_max_ns} show={ns} /></td>
                  </tr>
                ))}
              </tbody>
            </table>
          )}
          <p className="small">Times observed in this recording, not proven worst cases.</p>
        </div>
      )}
      {spans && <Timeline answer={spans} />}
    </section>
  );
}

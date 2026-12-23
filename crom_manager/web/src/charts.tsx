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

// The charts of the Dashboard (D-154), drawn here in SVG: a card with its title, one figure
// that sums it up and its window, and inside a line over a lightly filled area, three faint
// grid lines and no axes, as the original design of the console drew them. A value not known
// is a gap, never a zero.

import type { MouseEvent, ReactNode } from 'react';

/** A value at an instant (wall-clock ms); null: not known then. */
export interface Point {
  t: number;
  v: number | null;
}

/** Something that happened at an instant, drawn across every chart. */
export interface Mark {
  t: number;
  label: string;
  /** Drawn in the colour of trouble. */
  bad?: boolean;
}

const W = 300;

/** The value at `t`: the newest point at or before it, within two seconds. */
export function valueAt(points: Point[], t: number): number | null {
  let found: Point | null = null;
  for (const p of points) {
    if (p.t > t) break;
    found = p;
  }
  return found && t - found.t <= 2000 ? found.v : null;
}

/** The values known, for what sums a chart up. */
export const known = (points: Point[]): number[] => points.map((p) => p.v).filter((v): v is number => v !== null);

export const mean = (values: number[]): number | null =>
  values.length ? values.reduce((a, b) => a + b, 0) / values.length : null;

export const latest = (points: Point[]): number | null => {
  for (let i = points.length - 1; i >= 0; i--) {
    const v = points[i]?.v;
    if (v !== null && v !== undefined) return v;
  }
  return null;
};

// The path of a line, broken where a value is not known; and the area under it.
function paths(points: Point[], from: number, to: number, top: number, h: number): { line: string; area: string } {
  const span = Math.max(1, to - from);
  const x = (t: number) => ((t - from) / span) * W;
  const y = (v: number) => h - (Math.min(Math.max(v, 0), top) / top) * h;
  let line = '';
  let area = '';
  let run: [number, number][] = [];
  const close = () => {
    if (run.length > 0) {
      const first = run[0] as [number, number];
      const last = run[run.length - 1] as [number, number];
      const d = run.map(([px, py], i) => `${i === 0 ? 'M' : 'L'}${px.toFixed(1)},${py.toFixed(1)}`).join('');
      line += d;
      area += `${d}L${last[0].toFixed(1)},${h}L${first[0].toFixed(1)},${h}Z`;
    }
    run = [];
  };
  for (const p of points) {
    if (p.t < from || p.t > to || p.v === null) {
      if (p.v === null) close();
      continue;
    }
    run.push([x(p.t), y(p.v)]);
  }
  close();
  return { line, area };
}

export interface ChartProps {
  points: Point[];
  /** A second line (what goes out, the cycles in trouble), in its own colour. */
  second?: Point[];
  from: number;
  to: number;
  /** The top of the scale; by default the largest value, and at least `floor`. */
  max?: number;
  floor?: number;
  height?: number;
  cursor: number | null;
  onCursor: (t: number | null) => void;
  marks?: Mark[];
  /** Values drawn across as dashed lines (a period, a deadline), when they are near what is
   * drawn (within four times its largest value): one far above would flatten it. */
  references?: number[];
  /** What it shows, for those who cannot see it. */
  label: string;
}

/** A line over a lightly filled area, with the cursor and the marks every chart shares. */
export function Chart({
  points,
  second,
  from,
  to,
  max,
  floor = 1e-9,
  height = 48,
  cursor,
  onCursor,
  marks = [],
  references = [],
  label,
}: ChartProps) {
  const data = [...known(points), ...known(second ?? [])];
  const largest = Math.max(0, ...data);
  const near = references.filter((r) => largest === 0 || r <= 4 * largest);
  const top = max ?? Math.max(floor, ...data, ...near);
  const main = paths(points, from, to, top, height);
  const other = second ? paths(second, from, to, top, height) : null;
  const span = Math.max(1, to - from);
  const x = (t: number) => ((t - from) / span) * W;
  const move = (e: MouseEvent<SVGSVGElement>) => {
    const box = e.currentTarget.getBoundingClientRect();
    if (box.width > 0) onCursor(from + ((e.clientX - box.left) / box.width) * span);
  };
  return (
    <svg
      className="chart"
      viewBox={`0 0 ${W} ${height}`}
      preserveAspectRatio="none"
      role="img"
      aria-label={label}
      onMouseMove={move}
      onMouseLeave={() => onCursor(null)}
    >
      {[0.25, 0.5, 0.75].map((f) => (
        <line key={f} className="grid" x1={0} x2={W} y1={height * f} y2={height * f} />
      ))}
      <path className="area" d={main.area} />
      <path className="line" d={main.line} />
      {other && <path className="line second" d={other.line} />}
      {near.map((r) => (
        <line key={r} className="reference" x1={0} x2={W} y1={height - (Math.min(r, top) / top) * height} y2={height - (Math.min(r, top) / top) * height} />
      ))}
      {marks
        .filter((m) => m.t >= from && m.t <= to)
        .map((m) => (
          <line key={`${m.t}-${m.label}`} className={`mark${m.bad ? ' bad' : ''}`} x1={x(m.t)} x2={x(m.t)} y1={0} y2={height}>
            <title>{m.label}</title>
          </line>
        ))}
      {cursor !== null && cursor >= from && cursor <= to && <line className="cursor" x1={x(cursor)} x2={x(cursor)} y1={0} y2={height} />}
    </svg>
  );
}

export interface StripProps {
  /** One row each (a core), its share of busy time from 0 to 1. */
  rows: { label: string; points: Point[]; marked?: boolean }[];
  from: number;
  to: number;
  cursor: number | null;
  onCursor: (t: number | null) => void;
  label: string;
}

/** Many rows at once (the cores of a large machine): a row each, its shade how busy. */
export function Strip({ rows, from, to, cursor, onCursor, label }: StripProps) {
  const rowHeight = 6;
  const height = Math.max(rowHeight, rows.length * rowHeight);
  const span = Math.max(1, to - from);
  const x = (t: number) => ((t - from) / span) * W;
  const move = (e: MouseEvent<SVGSVGElement>) => {
    const box = e.currentTarget.getBoundingClientRect();
    if (box.width > 0) onCursor(from + ((e.clientX - box.left) / box.width) * span);
  };
  return (
    <svg
      className="chart strip"
      viewBox={`0 0 ${W} ${height}`}
      preserveAspectRatio="none"
      role="img"
      aria-label={label}
      onMouseMove={move}
      onMouseLeave={() => onCursor(null)}
    >
      {rows.map((row, r) => {
        const inside = row.points.filter((p) => p.t >= from && p.t <= to);
        return inside.map((p, i) => {
          const next = inside[i + 1];
          const width = Math.max(0.5, (next ? x(next.t) : x(p.t) + W / 120) - x(p.t));
          return p.v === null ? null : (
            <rect
              key={`${r}-${p.t}`}
              className={row.marked ? 'cell marked' : 'cell'}
              x={x(p.t)}
              y={r * rowHeight}
              width={width}
              height={rowHeight - 1}
              opacity={Math.max(0.06, Math.min(1, p.v))}
            />
          );
        });
      })}
      {cursor !== null && cursor >= from && cursor <= to && <line className="cursor" x1={x(cursor)} x2={x(cursor)} y1={0} y2={height} />}
    </svg>
  );
}

export interface CardProps {
  title: string;
  /** The one figure that sums it up (or its value at the cursor). */
  figure: string;
  /** The window, or a word on what it shows. */
  note?: string;
  className?: string;
  children: ReactNode;
}

/** A chart with its title, its figure and its window. */
export function Card({ title, figure, note, className, children }: CardProps) {
  return (
    <section className={`chart-card${className ? ` ${className}` : ''}`}>
      <header>
        <span className="chart-title">{title}</span>
        {note && <span className="chart-note">{note}</span>}
        <span className="chart-figure">{figure}</span>
      </header>
      {children}
    </section>
  );
}

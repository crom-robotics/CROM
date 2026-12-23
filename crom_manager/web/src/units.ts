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

// How times, rates and sizes look on the pages: always with their unit.

/** A wall-clock time, local, to the second. */
export function clock(ms: number): string {
  const d = new Date(ms);
  const two = (n: number) => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${two(d.getMonth() + 1)}-${two(d.getDate())} ${two(d.getHours())}:${two(d.getMinutes())}:${two(d.getSeconds())}`;
}

/** The time of day only, to the second. */
export const timeOfDay = (ms: number) => clock(ms).slice(11);

/** How long ago or how long, in the largest two units: 45 s, 3 min 20 s, 2 h 5 min, 3 d 4 h. */
export function duration(ms: number): string {
  let rest = Math.max(0, Math.floor(ms / 1000));
  const parts: string[] = [];
  for (const [size, name] of [[86400, 'd'], [3600, 'h'], [60, 'min'], [1, 's']] as const) {
    const n = Math.floor(rest / size);
    rest -= n * size;
    if (n > 0 || (parts.length === 0 && size === 1)) parts.push(`${n} ${name}`);
    if (parts.length === 2 || (parts.length === 1 && n === 0)) break;
  }
  return parts.join(' ');
}

// Three significant digits at most, without a trailing zero.
const short = (x: number) => String(Number(x.toPrecision(3)));

/** A short time given in seconds: 24 µs, 3.2 ms, 1.2 s. */
export function seconds(s: number): string {
  const a = Math.abs(s);
  if (a === 0) return '0 s';
  if (a < 1e-6) return `${short(s * 1e9)} ns`;
  if (a < 1e-3) return `${short(s * 1e6)} µs`;
  if (a < 1) return `${short(s * 1e3)} ms`;
  return `${short(s)} s`;
}

/** A rate: 30 Hz, 0.5 Hz, 1.2 kHz. */
export const hz = (f: number) => (Math.abs(f) >= 1000 ? `${short(f / 1000)} kHz` : `${short(f)} Hz`);

/** A size in bytes: 24 B, 9.4 KiB, 38 MiB. */
export function bytes(n: number): string {
  const units = ['B', 'KiB', 'MiB', 'GiB', 'TiB'];
  let x = n;
  let u = 0;
  while (Math.abs(x) >= 1024 && u < units.length - 1) {
    x /= 1024;
    u++;
  }
  return u === 0 ? `${n} B` : `${short(x)} ${units[u]}`;
}

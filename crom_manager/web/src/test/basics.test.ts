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

import { describe, expect, it } from 'vitest';
import { KEY, next, readChoice, resolve, saveChoice } from '../theme';
import { bytes, clock, duration, hz, seconds, timeOfDay } from '../units';

describe('theme', () => {
  it('reads only the choices it knows, and auto otherwise', () => {
    const s = (v: string | null) => ({ getItem: () => v });
    expect(readChoice(s('dark'))).toBe('dark');
    expect(readChoice(s('light'))).toBe('light');
    expect(readChoice(s('purple'))).toBe('auto');
    expect(readChoice(s(null))).toBe('auto');
    expect(readChoice(null)).toBe('auto');
    expect(readChoice({ getItem: () => { throw new Error('off'); } })).toBe('auto');
  });

  it('keeps a choice, forgets auto, and survives storage that is off', () => {
    localStorage.clear();
    saveChoice(localStorage, 'dark');
    expect(localStorage.getItem(KEY)).toBe('dark');
    saveChoice(localStorage, 'auto');
    expect(localStorage.getItem(KEY)).toBeNull();
    const off = { setItem: () => { throw new Error('off'); }, removeItem: () => { throw new Error('off'); } };
    expect(() => saveChoice(off, 'light')).not.toThrow();
    expect(() => saveChoice(null, 'light')).not.toThrow();
  });

  it('follows the system only when auto, and cycles auto, light, dark', () => {
    expect(resolve('auto', true)).toBe('dark');
    expect(resolve('auto', false)).toBe('light');
    expect(resolve('light', true)).toBe('light');
    expect(resolve('dark', false)).toBe('dark');
    expect([next('auto'), next('light'), next('dark')]).toEqual(['light', 'dark', 'auto']);
  });
});

describe('units', () => {
  it('says durations in their two largest units', () => {
    expect(duration(0)).toBe('0 s');
    expect(duration(-5000)).toBe('0 s');
    expect(duration(45_000)).toBe('45 s');
    expect(duration(200_000)).toBe('3 min 20 s');
    expect(duration(120_000)).toBe('2 min');
    expect(duration(3_605_000)).toBe('1 h');
    expect(duration(7_500_000)).toBe('2 h 5 min');
    expect(duration(3 * 86_400_000 + 4 * 3_600_000 + 59_000)).toBe('3 d 4 h');
  });

  it('says a time to the second, local', () => {
    const t = new Date(2026, 0, 2, 3, 4, 5).getTime();
    expect(clock(t)).toBe('2026-01-02 03:04:05');
    expect(timeOfDay(t)).toBe('03:04:05');
  });

  it('says short times in the unit that fits, three digits at most', () => {
    expect(seconds(0)).toBe('0 s');
    expect(seconds(5e-10)).toBe('0.5 ns');
    expect(seconds(24e-6)).toBe('24 µs');
    expect(seconds(0.0032)).toBe('3.2 ms');
    expect(seconds(0.769)).toBe('769 ms');
    expect(seconds(1.2)).toBe('1.2 s');
    expect(seconds(123.456)).toBe('123 s');
    expect(seconds(-0.002)).toBe('-2 ms');
  });

  it('says rates and sizes with their unit', () => {
    expect(hz(30)).toBe('30 Hz');
    expect(hz(0.5)).toBe('0.5 Hz');
    expect(hz(1234)).toBe('1.23 kHz');
    expect(bytes(0)).toBe('0 B');
    expect(bytes(1023)).toBe('1023 B');
    expect(bytes(9600)).toBe('9.38 KiB');
    expect(bytes(39845888)).toBe('38 MiB');
    expect(bytes(5 * 1024 ** 5)).toBe('5120 TiB');
  });
});

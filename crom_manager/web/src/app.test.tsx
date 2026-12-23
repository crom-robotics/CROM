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

import { act, cleanup, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { App } from './App';
import { parseInfo, type ManagerInfo } from './api';
import { clock, duration } from './format';
import { Overview } from './Overview';
import { KEY, next, readChoice, resolve, saveChoice } from './theme';

// A browser's EventSource, driven by the test.
class FakeSource {
  static last: FakeSource | null = null;
  closed = false;
  private readonly handlers = new Map<string, ((e: { data?: string }) => void)[]>();
  constructor(readonly url: string) {
    FakeSource.last = this;
  }
  addEventListener(type: string, f: (e: { data?: string }) => void) {
    this.handlers.set(type, [...(this.handlers.get(type) ?? []), f]);
  }
  emit(type: string, data?: string) {
    for (const f of this.handlers.get(type) ?? []) f({ data });
  }
  close() {
    this.closed = true;
  }
}

// matchMedia of a system in dark or light, whose change the test makes.
function media(dark: boolean) {
  const listeners: ((e: { matches: boolean }) => void)[] = [];
  const list = {
    matches: dark,
    addEventListener: (_: string, f: (e: { matches: boolean }) => void) => listeners.push(f),
    removeEventListener: (_: string, f: (e: { matches: boolean }) => void) => listeners.splice(listeners.indexOf(f), 1),
  };
  vi.stubGlobal('matchMedia', () => list);
  return {
    flip(to: boolean) {
      list.matches = to;
      for (const f of [...listeners]) f({ matches: to });
    },
    get listening() {
      return listeners.length;
    },
  };
}

const INFO: ManagerInfo = { version: 1, manager: '0.0.1', instance: 'a'.repeat(32), pid: 42, started_ms: Date.UTC(2026, 11, 23, 10), node: 'v18.19.1', domain: '0' };

beforeEach(() => {
  localStorage.clear();
  vi.stubGlobal('EventSource', FakeSource);
});
afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  FakeSource.last = null;
});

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

describe('format', () => {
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
  });
});

describe('events', () => {
  it('takes only an answer of version 1 with its instance', () => {
    expect(parseInfo(JSON.stringify(INFO))).toEqual(INFO);
    expect(parseInfo('{"version":2,"instance":"x"}')).toBeNull();
    expect(parseInfo('{"version":1}')).toBeNull();
    expect(parseInfo('not json')).toBeNull();
  });
});

describe('Overview', () => {
  it('says not known until the server has said, never a made-up value', () => {
    render(<Overview connection="connecting" info={null} />);
    expect(screen.getAllByText('not known')).toHaveLength(4);
    expect(screen.queryByRole('alert')).toBeNull();
  });

  it('shows what the server said, and warns when it is no longer live', () => {
    const { rerender } = render(<Overview connection="live" info={INFO} now={INFO.started_ms + 200_000} />);
    expect(screen.getByText('0.0.1')).toBeTruthy();
    expect(screen.getByText(/\(3 min 20 s\)$/)).toBeTruthy();
    expect(screen.getByText('pid 42, Node v18.19.1')).toBeTruthy();
    expect(screen.getByText('0')).toBeTruthy();
    rerender(<Overview connection="lost" info={{ ...INFO, domain: null }} now={INFO.started_ms} />);
    expect(screen.getByRole('alert').textContent).toMatch(/does not answer/);
    expect(screen.getByText('not known')).toBeTruthy();
  });
});

describe('App', () => {
  it('goes live with the first event, and says when the connection is lost', () => {
    media(false);
    render(<App />);
    const source = FakeSource.last as FakeSource;
    expect(source.url).toBe('/api/v1/events');
    expect(screen.getByRole('status').textContent).toBe('Connecting');
    act(() => source.emit('manager', JSON.stringify(INFO)));
    expect(screen.getByRole('status').textContent).toBe('Live');
    expect(screen.getByText('0.0.1')).toBeTruthy();
    act(() => source.emit('error'));
    expect(screen.getByRole('status').textContent).toBe('Not connected');
    act(() => source.emit('open'));
    expect(screen.getByRole('status').textContent).toBe('Live');
    act(() => source.emit('manager', 'garbage'));
    expect(screen.getByText('0.0.1')).toBeTruthy();
    cleanup();
    expect(source.closed).toBe(true);
  });

  it('cycles the theme, keeps it, and follows the system when auto', () => {
    const system = media(false);
    render(<App />);
    const button = screen.getByRole('button');
    const html = document.documentElement;
    expect(button.getAttribute('aria-label')).toBe('Theme: as the system');
    expect(html.dataset['theme']).toBe('light');
    act(() => system.flip(true));
    expect(html.dataset['theme']).toBe('dark');
    expect((document.querySelector('.brand-icon') as HTMLImageElement).src).toMatch(/crom_icon_dark\.png$/);
    act(() => button.click());
    expect(button.getAttribute('aria-label')).toBe('Theme: light');
    expect(html.dataset['theme']).toBe('light');
    expect(localStorage.getItem(KEY)).toBe('light');
    act(() => button.click());
    expect(html.dataset['theme']).toBe('dark');
    expect(localStorage.getItem(KEY)).toBe('dark');
    act(() => system.flip(false));
    expect(html.dataset['theme']).toBe('dark');
    act(() => button.click());
    expect(localStorage.getItem(KEY)).toBeNull();
    expect(html.dataset['theme']).toBe('light');
    cleanup();
    expect(system.listening).toBe(0);
  });

  it('starts with the theme kept in the browser', () => {
    media(false);
    localStorage.setItem(KEY, 'dark');
    render(<App />);
    expect(document.documentElement.dataset['theme']).toBe('dark');
  });
});

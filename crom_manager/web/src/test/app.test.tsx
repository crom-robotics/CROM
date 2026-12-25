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
import { App } from '../App';
import { KEY } from '../theme';
import { FakeSource, GRAPH, INFO, media, PS, sample, TOP } from './fixtures';

beforeEach(() => {
  localStorage.clear();
  window.location.hash = '';
  vi.stubGlobal('EventSource', FakeSource);
});
afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  FakeSource.last = null;
});

const figure = (label: string) => screen.getByText(label).previousSibling?.textContent;

describe('App', () => {
  it('goes live with the first event, takes each look, and says when the connection is lost', () => {
    media(false);
    render(<App />);
    const source = FakeSource.last as FakeSource;
    expect(source.url).toBe('/api/v1/events?usage=1');
    expect(screen.getByRole('status').textContent).toBe('Connecting');
    act(() => source.emit('manager', INFO));
    expect(screen.getByRole('status').textContent).toBe('Live');
    expect(screen.getByText('0.0.1')).toBeTruthy();
    act(() => source.emit('sample', sample('ps', PS)));
    expect(figure('CROM components here')).toBe('5');
    act(() => source.emit('sample', sample('top', TOP)));
    expect(figure('topics here')).toBe('3');
    act(() => source.emit('error'));
    expect(screen.getByRole('status').textContent).toBe('Not connected');
    // Connected again: not live until the server says who it is; garbage confirms nothing.
    act(() => source.emit('open'));
    expect(screen.getByRole('status').textContent).toBe('Connected, not confirmed');
    act(() => source.emit('manager', 'garbage'));
    act(() => source.emit('sample', 'garbage'));
    expect(screen.getByRole('status').textContent).toBe('Connected, not confirmed');
    expect(screen.getByText('0.0.1')).toBeTruthy();
    expect(figure('topics here')).toBe('3');
    act(() => source.emit('manager', INFO));
    expect(screen.getByRole('status').textContent).toBe('Live');
    cleanup();
    expect(source.closed).toBe(true);
  });

  it('paused, what is shown stays as it was; resumed, it follows again', () => {
    media(false);
    render(<App />);
    const source = FakeSource.last as FakeSource;
    act(() => source.emit('sample', sample('ps', PS)));
    const pause = screen.getByRole('button', { name: 'Pause' });
    act(() => pause.click());
    expect(pause.getAttribute('aria-pressed')).toBe('true');
    expect(screen.getByRole('note').textContent).toMatch(/^Paused at \d\d:\d\d:\d\d: what is shown does not change/);
    act(() => source.emit('sample', sample('ps', { ...PS, nodes: [] })));
    expect(figure('CROM components here')).toBe('5');
    act(() => screen.getByRole('button', { name: 'Resume' }).click());
    expect(figure('CROM components here')).toBe('0');
    expect(screen.queryByRole('note')).toBeNull();
  });

  it('the sections: in the side bar and in the address', () => {
    media(false);
    render(<App />);
    const source = FakeSource.last as FakeSource;
    act(() => source.emit('sample', sample('ps', PS)));
    act(() => source.emit('sample', sample('top', TOP)));
    const link = (name: string) => screen.getByRole('link', { name });
    expect(link('Overview').getAttribute('aria-current')).toBe('page');
    act(() => {
      window.location.hash = '#components';
      window.dispatchEvent(new HashChangeEvent('hashchange'));
    });
    expect(screen.getByRole('heading', { level: 1 }).textContent).toBe('Components');
    expect(link('Components').getAttribute('aria-current')).toBe('page');
    expect(link('Overview').getAttribute('aria-current')).toBeNull();
    act(() => {
      window.location.hash = '#topics';
      window.dispatchEvent(new HashChangeEvent('hashchange'));
    });
    expect(screen.getByRole('heading', { level: 1 }).textContent).toBe('Topics');
    expect(document.querySelectorAll('tbody tr')).toHaveLength(3 + 1);
  });

  it('the Dashboard goes on while another view is shown, and a pause or another domain is honoured', () => {
    media(false);
    vi.stubGlobal('fetch', () => new Promise(() => {}));
    render(<App />);
    const source = FakeSource.last as FakeSource;
    act(() => source.emit('manager', INFO));
    const go = (view: string) =>
      act(() => {
        window.location.hash = `#${view}`;
        window.dispatchEvent(new HashChangeEvent('hashchange'));
      });
    const t0 = Date.UTC(2026, 11, 24, 10);
    const lab = (cpu: number) => ({
      machine: 'lab', local: true, interval: 1, cpu, cores: [], processes: [], cycles: [], temperature: null,
      memory: { total: null, available: null, shm: null, crom: null }, network: { in: null, out: null },
    });
    const usage = (t: number, cpu: number) =>
      source.emit('sample', { version: 1, command: 'usage', taken_ms: t, answer: { version: 1, machines: [lab(cpu)], silent: [] }, error: null });
    act(() => usage(t0, 0.2));
    act(() => usage(t0 + 1000, 0.4));
    go('dashboard');
    expect(screen.getByText('30 % avg')).toBeTruthy();
    go('overview');
    act(() => usage(t0 + 2000, 0.6));
    go('dashboard');
    expect(screen.getByText('40 % avg')).toBeTruthy();
    act(() => screen.getByRole('button', { name: 'Pause' }).click());
    act(() => usage(t0 + 3000, 1));
    expect(screen.getByText('40 % avg')).toBeTruthy();
    act(() => screen.getByRole('button', { name: 'Resume' }).click());
    expect(screen.getByText('55 % avg')).toBeTruthy();
    act(() => source.emit('manager', { ...INFO, domain: 7 }));
    expect(screen.getByText('Reading what the system costs…')).toBeTruthy();
    go('overview');
  });

  it('the address can choose a component: its details open, with its ports', async () => {
    media(false);
    vi.stubGlobal('fetch', () => Promise.resolve({ ok: true, status: 200, json: () => Promise.resolve({ version: 1, components: [] }) }));
    window.location.hash = '#components?select=local%20%2Fcontroller';
    render(<App />);
    act(() => (FakeSource.last as FakeSource).emit('sample', sample('ps', PS)));
    expect(screen.getByRole('complementary', { name: 'Details of /controller' })).toBeTruthy();
    expect(await screen.findByText(/It takes no rules from outside/)).toBeTruthy();
  });

  it('starts in the section of the address', () => {
    media(false);
    window.location.hash = '#topics';
    render(<App />);
    expect(screen.getByRole('heading', { level: 1 }).textContent).toBe('Topics');
  });

  it('cycles the theme, keeps it, and follows the system when auto', () => {
    const system = media(false);
    render(<App />);
    const button = screen.getByRole('button', { name: /^Theme/ });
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

describe('App, with React Flow itself', () => {
  it('the graph section draws the map in the browser\'s React Flow', () => {
    media(false);
    // What jsdom does not have and React Flow asks for.
    vi.stubGlobal(
      'ResizeObserver',
      class {
        observe() {}
        unobserve() {}
        disconnect() {}
      },
    );
    window.location.hash = '#graph';
    render(<App />);
    act(() => (FakeSource.last as FakeSource).emit('sample', sample('graph', GRAPH)));
    expect(screen.getByRole('heading', { level: 1 }).textContent).toBe('Graph');
    expect(document.querySelector('.react-flow')).toBeTruthy();
    expect(document.querySelector('.react-flow')?.classList.contains('light')).toBe(true);
  });
});

describe('App, the map with every topic', () => {
  it('asks the server for it only while it is shown, and shows it; paused, nothing runs', () => {
    media(false);
    vi.stubGlobal('ResizeObserver', class {
      observe() {}
      unobserve() {}
      disconnect() {}
    });
    window.location.hash = '#graph';
    render(<App />);
    const first = FakeSource.last as FakeSource;
    expect(first.url).toBe('/api/v1/events?usage=1');
    act(() => screen.getByRole('button', { name: 'All topics' }).click());
    const second = FakeSource.last as FakeSource;
    expect(second.url).toBe('/api/v1/events?all=1&usage=1');
    expect(first.closed).toBe(true);
    act(() => second.emit('sample', { ...sample('graph', GRAPH), command: 'graph-all' }));
    expect(document.querySelector('.react-flow')).toBeTruthy();
    act(() => screen.getByRole('button', { name: 'Pause' }).click());
    expect(screen.getByRole('button', { name: 'Resume' })).toBeTruthy();
    act(() => screen.getByRole('button', { name: 'All topics' }).click());
    expect((FakeSource.last as FakeSource).url).toBe('/api/v1/events?usage=1');
  });
});

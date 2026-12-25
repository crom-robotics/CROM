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

// What the pages know and how much it says of now (D-169): the transport, the identity of the
// server on it, and the looks of this connection; old or stale looks shown as such, and changes
// waiting until the identity is confirmed.

import { act, cleanup, fireEvent, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { App } from '../App';
import type { Live, Seen } from '../live';
import { evidenceOf, FRESH_MS, NOTHING, SeenContext, told, waiting } from '../live';
import { Confirm, Source } from '../parts';
import { FakeSource, INFO, media, PS, sample, TOP } from './fixtures';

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

const NOW = Date.UTC(2026, 11, 25, 10);
const ps = sample('ps', PS, null, NOW);
const top = sample('top', TOP, null, NOW);
// Connected, confirmed, with a look of ps and of top.
const looking = (): Live => [{ kind: 'open' } as const, { kind: 'manager', info: INFO } as const, { kind: 'sample', sample: ps } as const, { kind: 'sample', sample: top } as const].reduce(told, NOTHING);

describe('the connection, the identity and the looks', () => {
  it('a reconnection without looks: the old ones kept, labelled old; changes wait for the identity', () => {
    let l = looking();
    expect([l.connection, l.confirmed, l.old, waiting(l)]).toEqual(['live', true, [], null]);
    l = told(l, { kind: 'lost' });
    expect([l.connection, l.confirmed]).toEqual(['lost', false]);
    expect(waiting(l)).toMatch(/^Not connected/);
    l = told(l, { kind: 'open' });
    expect([l.connection, l.confirmed, l.old]).toEqual(['live', false, ['ps', 'top']]);
    expect(l.ps).toBe(ps);
    expect(waiting(l)).toMatch(/^Waiting for Crom Manager to say which domain/);
    // Something that is not who it is confirms nothing.
    expect(told(l, { kind: 'manager', info: null })).toBe(l);
    // Confirmed, the same domain: still old until a look of this connection comes.
    l = told(l, { kind: 'manager', info: INFO });
    expect([l.confirmed, l.old, waiting(l)]).toEqual([true, ['ps', 'top'], null]);
    l = told(l, { kind: 'sample', sample: { ...ps, taken_ms: NOW + 1000 } });
    expect(l.old).toEqual(['top']);
  });

  it('a reconnection to another domain: the looks of the one before are dropped', () => {
    let l = told(told(looking(), { kind: 'lost' }), { kind: 'open' });
    l = told(l, { kind: 'manager', info: { ...INFO, domain: 7 } });
    expect([l.confirmed, l.ps, l.top, l.old, l.info?.domain]).toEqual([true, null, null, [], 7]);
    // The same on a live connection (the domain chosen in the pages).
    l = told(looking(), { kind: 'manager', info: { ...INFO, domain: 3 } });
    expect([l.ps, l.top]).toEqual([null, null]);
  });

  it('a reconnection to the same domain, restarted: the looks kept, old until new ones come', () => {
    let l = told(told(looking(), { kind: 'lost' }), { kind: 'open' });
    l = told(l, { kind: 'manager', info: { ...INFO, instance: 'b'.repeat(32), pid: 43 } });
    expect([l.confirmed, l.info?.pid, l.ps, l.old]).toEqual([true, 43, ps, ['ps', 'top']]);
    l = told(l, { kind: 'sample', sample: { ...top, taken_ms: NOW + 2000 } });
    l = told(l, { kind: 'sample', sample: { ...ps, taken_ms: NOW + 2000 } });
    expect(l.old).toEqual([]);
  });

  it('how much a look says of now', () => {
    const seen = (over: Partial<Seen> = {}): Seen => ({ now: NOW, old: [], waiting: null, ...over });
    expect(evidenceOf(null, seen())).toBe('none');
    expect(evidenceOf(sample('ps', null, 'no daemon', NOW), seen())).toBe('failed');
    expect(evidenceOf(ps, seen({ old: ['ps'] }))).toBe('old');
    expect(evidenceOf(ps, seen({ now: NOW + FRESH_MS }))).toBe('current');
    expect(evidenceOf(ps, seen({ now: NOW + FRESH_MS + 1 }))).toBe('stale');
    expect(evidenceOf(ps, seen({ now: null }))).toBe('current');
  });
});

describe('the pieces that show it', () => {
  const at = (seen: Partial<Seen>, child: React.ReactNode) =>
    render(<SeenContext.Provider value={{ now: NOW, old: [], waiting: null, ...seen }}>{child}</SeenContext.Provider>);

  it('a look says when it was taken, and whether it is old or stale', () => {
    at({}, <Source sample={ps} label="crom ps" />);
    expect(screen.getByText(/^crom ps at \d\d:\d\d:\d\d$/).className).toBe('source');
    cleanup();
    at({ old: ['ps'] }, <Source sample={ps} label="crom ps" />);
    expect(screen.getByText(/from before the connection was lost, not current$/).className).toBe('source old');
    cleanup();
    at({ now: NOW + 65_000 }, <Source sample={ps} label="crom ps" />);
    expect(screen.getByText(/: 1 min 5 s old, not current$/)).toBeTruthy();
  });

  it('a change waits, with the reason, while the identity is not confirmed', () => {
    const act1 = vi.fn();
    const cancel = vi.fn();
    const { rerender } = at(
      { waiting: 'Waiting for Crom Manager to say which domain it looks at: changes wait until then.' },
      <Confirm label="Confirm it" act="Do it" onAct={act1} onCancel={cancel}>
        <p>Do it?</p>
      </Confirm>,
    );
    const button = screen.getByRole('button', { name: 'Do it' }) as HTMLButtonElement;
    expect(button.disabled).toBe(true);
    expect(screen.getByRole('status').textContent).toMatch(/changes wait until then/);
    fireEvent.click(screen.getByRole('button', { name: 'Cancel' }));
    expect(cancel).toHaveBeenCalled();
    rerender(
      <SeenContext.Provider value={{ now: NOW, old: [], waiting: null }}>
        <Confirm label="Confirm it" act="Do it" onAct={act1} onCancel={cancel}>
          <p>Do it?</p>
        </Confirm>
      </SeenContext.Provider>,
    );
    expect(screen.queryByRole('status')).toBeNull();
    fireEvent.click(screen.getByRole('button', { name: 'Do it' }));
    expect(act1).toHaveBeenCalledTimes(1);
  });
});

describe('the pages after a reconnection', () => {
  const figure = (label: string) => screen.getByText(label).previousSibling?.textContent;

  it('old looks stay, labelled old, and say nothing of now; a new look is of now again', () => {
    media(false);
    render(<App />);
    const source = FakeSource.last as FakeSource;
    const now = Date.now();
    act(() => source.emit('open'));
    act(() => source.emit('manager', INFO));
    act(() => source.emit('sample', sample('ps', { ...PS, nodes: [], silent: [], daemon: true }, null, now)));
    act(() => source.emit('sample', sample('top', { ...TOP, topics: [] }, null, now)));
    expect(screen.getByText('Nothing that crom ps and crom top report.')).toBeTruthy();
    act(() => source.emit('error'));
    act(() => source.emit('open'));
    expect(screen.getByRole('status').textContent).toBe('Connected, not confirmed');
    expect(screen.getByText(/^Components at .*: from before the connection was lost, not current$/)).toBeTruthy();
    expect(screen.getByText('Not known now: the last looks are not current.')).toBeTruthy();
    expect(figure('CROM components here')).toBe('0');
    act(() => source.emit('manager', INFO));
    expect(screen.getByRole('status').textContent).toBe('Live');
    expect(screen.getByText('Not known now: the last looks are not current.')).toBeTruthy();
    act(() => source.emit('sample', sample('ps', { ...PS, nodes: [], silent: [], daemon: true }, null, Date.now())));
    act(() => source.emit('sample', sample('top', { ...TOP, topics: [] }, null, Date.now())));
    expect(screen.getByText('Nothing that crom ps and crom top report.')).toBeTruthy();
  });

  it('a look that stopped coming ages: stale after a while, with no event at all', () => {
    vi.useFakeTimers({ toFake: ['setInterval', 'Date'] });
    try {
      vi.setSystemTime(NOW);
      media(false);
      render(<App />);
      const source = FakeSource.last as FakeSource;
      act(() => source.emit('manager', INFO));
      act(() => source.emit('sample', ps));
      act(() => source.emit('sample', top));
      expect(screen.queryByText(/not current/)).toBeNull();
      act(() => vi.advanceTimersByTime(FRESH_MS + 1000));
      expect(screen.getByText(/^Components at .*: 6 s old, not current$/)).toBeTruthy();
      expect(document.querySelector('section.stale')).not.toBeNull();
    } finally {
      vi.useRealTimers();
    }
  });
});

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

// Every change carries the identity the page confirmed (D-169): the server refuses another one.

import { act, cleanup, render } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { IDENTITY_HEADER, identityOf } from '../../../server/src/protocol';
import { App } from '../App';
import { confirmIdentity, post } from '../live';
import { ask } from '../manage';
import { change } from '../rewire';
import { FakeSource, INFO, media } from './fixtures';

// What fetch was asked: the route and the headers of each change.
let sent: { url: string; headers: Record<string, string> }[] = [];

beforeEach(() => {
  sent = [];
  localStorage.clear();
  window.location.hash = '';
  vi.stubGlobal('EventSource', FakeSource);
  vi.stubGlobal('fetch', (url: string, init?: { headers?: Record<string, string> }) => {
    sent.push({ url, headers: { ...(init?.headers ?? {}) } });
    return Promise.resolve({ ok: true, status: 200, statusText: 'OK', json: () => Promise.resolve({ version: 1, done: true }) });
  });
});
afterEach(() => {
  cleanup();
  confirmIdentity(null);
  vi.unstubAllGlobals();
  FakeSource.last = null;
});

describe('the identity of a change', () => {
  it('is none before it is confirmed, and the one confirmed after', async () => {
    await post('/api/v1/mode/set', { mode: 'safe' });
    expect(sent[0]?.headers[IDENTITY_HEADER]).toBeUndefined();
    confirmIdentity(INFO);
    await post('/api/v1/mode/set', { mode: 'safe' });
    expect(sent[1]?.headers[IDENTITY_HEADER]).toBe(identityOf(INFO));
    expect(sent[1]?.headers['Content-Type']).toBe('application/json');
  });

  it('goes with every kind of change: the life cycle, a remap, a domain', async () => {
    confirmIdentity(INFO);
    await ask('/api/v1/lifecycle/transition', { node: '/robot', transition: 'activate' });
    await change('check', { node: 'here:/a', rules: {} });
    expect(sent.map((s) => s.headers[IDENTITY_HEADER])).toEqual([identityOf(INFO), identityOf(INFO)]);
  });

  it('follows the connection: confirmed by the server, dropped when it is lost, another after another domain', async () => {
    media(false);
    render(<App />);
    const source = FakeSource.last as FakeSource;
    act(() => source.emit('open'));
    await post('/x', {});
    expect(sent.at(-1)?.headers[IDENTITY_HEADER]).toBeUndefined();
    act(() => source.emit('manager', INFO));
    await post('/x', {});
    expect(sent.at(-1)?.headers[IDENTITY_HEADER]).toBe(identityOf(INFO));
    act(() => source.emit('error'));
    await post('/x', {});
    expect(sent.at(-1)?.headers[IDENTITY_HEADER]).toBeUndefined();
    act(() => source.emit('open'));
    act(() => source.emit('manager', { ...INFO, domain: 7 }));
    await post('/x', {});
    expect(sent.at(-1)?.headers[IDENTITY_HEADER]).toBe(identityOf({ ...INFO, domain: 7 }));
  });
});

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

import { act, cleanup, fireEvent, render, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { App } from '../App';
import { Domain } from '../Domain';
import { FakeSource, INFO, media, PS, sample } from './fixtures';

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  FakeSource.last = null;
  window.location.hash = '';
});

describe('the domain looked at', () => {
  it('said on top; another chosen there, a number from 0 to 232; refused with the reason', async () => {
    const asked: unknown[] = [];
    let answer: { ok: boolean; status: number; json: () => Promise<unknown> } = { ok: true, status: 200, json: async () => INFO };
    vi.stubGlobal('fetch', (_: string, init: { body: string }) => {
      asked.push(JSON.parse(init.body));
      return Promise.resolve(answer);
    });
    const { rerender } = render(<Domain info={null} />);
    expect(screen.queryByRole('button')).toBeNull();
    rerender(<Domain info={INFO} />);
    const button = screen.getByRole('button', { name: 'Domain 0' });
    fireEvent.click(button);
    const input = screen.getByLabelText('Domain (ROS_DOMAIN_ID)') as HTMLInputElement;
    expect(input.value).toBe('0');
    const go = screen.getByRole('button', { name: 'Look at it' }) as HTMLButtonElement;
    expect(go.disabled).toBe(true);
    for (const bad of ['233', '-1', '1.5', '']) {
      fireEvent.change(input, { target: { value: bad } });
      expect(go.disabled).toBe(true);
    }
    fireEvent.change(input, { target: { value: '63' } });
    answer = { ok: false, status: 409, json: async () => ({ version: 1, error: 'a change is in progress: wait for it' }) };
    fireEvent.click(go);
    expect((await screen.findByRole('alert')).textContent).toBe('a change is in progress: wait for it');
    answer = { ok: false, status: 502, json: async () => Promise.reject(new Error('no JSON')) };
    fireEvent.keyDown(input, { key: 'Enter' });
    await waitFor(() => expect(screen.getByRole('alert').textContent).toMatch(/^502/));
    answer = { ok: true, status: 200, json: async () => INFO };
    fireEvent.keyDown(input, { key: 'Enter' });
    await waitFor(() => expect(screen.queryByRole('dialog')).toBeNull());
    expect(asked.at(-1)).toEqual({ domain: 63 });
    fireEvent.click(button);
    fireEvent.keyDown(screen.getByLabelText('Domain (ROS_DOMAIN_ID)'), { key: 'Escape' });
    expect(screen.queryByRole('dialog')).toBeNull();
    vi.stubGlobal('fetch', () => Promise.reject(new TypeError('down')));
    fireEvent.click(button);
    fireEvent.change(screen.getByLabelText('Domain (ROS_DOMAIN_ID)'), { target: { value: '5' } });
    fireEvent.click(screen.getByRole('button', { name: 'Look at it' }));
    expect((await screen.findByRole('alert')).textContent).toBe('Crom Manager does not answer');
  });

  it('fixed by CROM_SHM_DIR: said, and not chosen here', () => {
    render(<Domain info={{ ...INFO, domain: 4, fixed_dir: '/dev/shm/mine' }} />);
    const button = screen.getByRole('button', { name: 'Domain 4' }) as HTMLButtonElement;
    expect(button.disabled).toBe(true);
    expect(button.title).toBe('Fixed by CROM_SHM_DIR=/dev/shm/mine');
  });

  it('when the server looks at another domain, what the page knew of the one before is forgotten', () => {
    media(false);
    vi.stubGlobal('EventSource', FakeSource);
    render(<App />);
    const source = FakeSource.last as FakeSource;
    act(() => source.emit('manager', INFO));
    act(() => source.emit('sample', sample('ps', PS)));
    const figure = () => screen.getByText('CROM components here').previousSibling?.textContent;
    expect(figure()).toBe('5');
    act(() => source.emit('manager', INFO));
    expect(figure()).toBe('5'); // the same domain: kept
    act(() => source.emit('manager', { ...INFO, domain: 63 }));
    expect(figure()).toBe('—');
    expect(screen.getByRole('button', { name: 'Domain 63' })).toBeTruthy();
    expect(screen.getByText('63')).toBeTruthy();
  });
});

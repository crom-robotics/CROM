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

// Managing from the pages (M4): the life cycle and the parameters of a component, the modes,
// the audit trail and the black box; every change confirmed, and what CROM said, said.

import { act, cleanup, fireEvent, render, screen, waitFor } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { Audit, Blackbox, Modes } from '../Journal';
import { LifeCycle, Parameters } from '../Managed';
import type { AuditAnswer, ModeAnswer, ParamDescribeAnswer } from '../manage';
import { ask, read, stamp, transitionsFrom, useRead } from '../manage';
import { Refused } from '../rewire';
import { cycle, node } from './fixtures';

type Answer = { status: number; body: unknown };

/** The API as fetch sees it: each route answers what the test says; what was asked is kept. */
class Api {
  asked: { url: string; body: Record<string, unknown> | null }[] = [];
  routes = new Map<string, (body: Record<string, unknown> | null) => Answer>();
  down = false;

  on(url: string, f: (body: Record<string, unknown> | null) => Answer | unknown): this {
    this.routes.set(url, (b) => {
      const a = f(b);
      return a && typeof a === 'object' && 'status' in (a as object) ? (a as Answer) : { status: 200, body: a };
    });
    return this;
  }

  install(): void {
    vi.stubGlobal('fetch', (url: string, init?: { body?: string }) => {
      if (this.down) return Promise.reject(new TypeError('failed to fetch'));
      const body = init?.body ? (JSON.parse(init.body) as Record<string, unknown>) : null;
      this.asked.push({ url, body });
      const f = this.routes.get(url);
      const a = f ? f(body) : { status: 404, body: { version: 1, error: `${url}: not found` } };
      return Promise.resolve({
        ok: a.status >= 200 && a.status < 300,
        status: a.status,
        statusText: a.status === 200 ? 'OK' : 'Refused',
        json: () => (a.body === null ? Promise.reject(new Error('not JSON')) : Promise.resolve(a.body)),
      });
    });
  }
}

const DONE = { version: 1, done: true };
let api: Api;

beforeEach(() => {
  api = new Api();
  api.install();
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  vi.useRealTimers();
});

describe('what the pages know of managing', () => {
  it('the transitions a state allows', () => {
    expect(transitionsFrom('unconfigured')).toEqual(['configure', 'shutdown']);
    expect(transitionsFrom('inactive')).toEqual(['activate', 'cleanup', 'shutdown']);
    expect(transitionsFrom('active')).toEqual(['deactivate', 'shutdown']);
    expect(transitionsFrom('finalized')).toEqual([]);
    expect(transitionsFrom(null)).toEqual([]);
    expect(transitionsFrom(undefined)).toEqual([]);
  });

  it('a time of the wall, to the millisecond', () => {
    const at = new Date(2026, 11, 23, 9, 5, 7, 42).getTime() * 1e6;
    expect(stamp(at)).toBe('2026-12-23 09:05:07.042');
  });

  it('a read and a change say what the server refused, and a server that is gone', async () => {
    api.on('/api/v1/audit', () => ({ status: 400, body: { version: 1, error: 'since: a time back' } }));
    await expect(read('/api/v1/audit')).rejects.toEqual(new Refused(400, 'since: a time back'));
    api.on('/api/v1/mode/set', () => ({ status: 502, body: null }));
    await expect(ask('/api/v1/mode/set', { mode: 'x' })).rejects.toThrow('502 Refused');
    api.down = true;
    await expect(read('/api/v1/modes')).rejects.toThrow('Crom Manager does not answer');
  });

  it('a view reads again every few seconds while shown, and not after', async () => {
    vi.useFakeTimers();
    let n = 0;
    api.on('/api/v1/audit', () => ({ version: 1, n: ++n }));
    function Shown() {
      const { value } = useRead<{ n: number }>('/api/v1/audit', 1000);
      return <p>read {value?.n ?? 0}</p>;
    }
    const { unmount } = render(<Shown />);
    await act(async () => {
      await vi.advanceTimersByTimeAsync(10);
    });
    expect(screen.getByText('read 1')).toBeTruthy();
    await act(async () => {
      await vi.advanceTimersByTimeAsync(2000);
    });
    expect(screen.getByText('read 3')).toBeTruthy();
    unmount();
    await vi.advanceTimersByTimeAsync(5000);
    expect(n).toBe(3);
  });
});

describe('the life cycle of a component', () => {
  const ROBOT = node('/robot', { cycle: cycle({ lifecycle: 'active', role: 'drives the life cycle' }) });

  it('offers the transitions of its state, confirms, and says what CROM did', async () => {
    api.on('/api/v1/lifecycle/transition', () => DONE);
    render(<LifeCycle node={ROBOT} />);
    expect(screen.queryByRole('button', { name: 'Activate…' })).toBeNull();
    fireEvent.click(screen.getByRole('button', { name: 'Deactivate…' }));
    expect(screen.getByRole('alertdialog').textContent).toContain('Deactivate /robot?');
    fireEvent.click(screen.getByRole('button', { name: 'Deactivate' }));
    await screen.findByText(/Deactivate: done/);
    expect(api.asked).toEqual([{ url: '/api/v1/lifecycle/transition', body: { node: '/robot', transition: 'deactivate' } }]);
  });

  it('a shutdown is said to be for good; a cancel asks nothing; a refusal says why', async () => {
    api.on('/api/v1/lifecycle/transition', () => ({ status: 422, body: { version: 1, error: '/robot is shutting down' } }));
    render(<LifeCycle node={ROBOT} />);
    fireEvent.click(screen.getByRole('button', { name: 'Shut down…' }));
    expect(screen.getByRole('alertdialog').textContent).toContain('will not run again');
    fireEvent.click(screen.getByRole('button', { name: 'Cancel' }));
    expect(api.asked).toEqual([]);
    fireEvent.click(screen.getByRole('button', { name: 'Shut down…' }));
    fireEvent.click(screen.getByRole('button', { name: 'Shut down' }));
    expect((await screen.findByRole('alert')).textContent).toBe('Shut down: refused: /robot is shutting down');
  });

  it('a stage of a loop, a node of ROS 2 and one without a cycle are not taken through it', () => {
    const { rerender } = render(<LifeCycle node={node('/robot:plan', { cycle: cycle() })} />);
    expect(screen.getByText('It has no life cycle of its own here.')).toBeTruthy();
    rerender(<LifeCycle node={node('/rviz', { where: 'ros2', cycle: cycle() })} />);
    expect(screen.getByText(/A ROS 2 node/)).toBeTruthy();
    rerender(<LifeCycle node={node('/listener')} />);
    expect(screen.getByText('It has no life cycle of its own here.')).toBeTruthy();
  });
});

describe('the parameters of a component', () => {
  const PARAMS: ParamDescribeAnswer = {
    version: 1,
    node: '/robot',
    parameters: [
      { name: 'rate', type: 'double', value: '5.0', description: 'how often it plans', read_only: false, range: [1, 50] },
      { name: 'wheels', type: 'integer', value: '4', description: '', read_only: true, range: null },
    ],
  };

  it('every one with its value and limits; one changed after a confirmation, then read again', async () => {
    let rate = '5.0';
    api.on('/api/v1/params?node=%2Frobot', () => ({ ...PARAMS, parameters: [{ ...PARAMS.parameters[0]!, value: rate }, PARAMS.parameters[1]] }));
    api.on('/api/v1/params/set', (b) => {
      rate = String((b?.['values'] as Record<string, { value: string }>)['rate']!.value) + '.0';
      return DONE;
    });
    render(<Parameters node={node('/robot')} />);
    await screen.findByText('how often it plans');
    expect(screen.getByText('1 to 50')).toBeTruthy();
    expect(screen.getByText('read only')).toBeTruthy();
    expect(screen.getAllByRole('button', { name: 'Change' })).toHaveLength(1);
    fireEvent.click(screen.getByRole('button', { name: 'Change' }));
    fireEvent.change(screen.getByLabelText('New value of rate'), { target: { value: '10' } });
    fireEvent.click(screen.getByRole('button', { name: 'Set…' }));
    expect(screen.getByRole('alertdialog').textContent).toContain('Give /robot rate = 10?');
    fireEvent.click(screen.getByRole('button', { name: 'Set' }));
    await screen.findByText('rate = 10: done');
    await screen.findByText('10.0');
    expect(api.asked.filter((a) => a.body)).toEqual([
      { url: '/api/v1/params/set', body: { node: '/robot', values: { rate: { type: 'double', value: '10' } } } },
    ]);
  });

  it('a value refused says why and stays to be corrected; going back asks nothing', async () => {
    api.on('/api/v1/params?node=%2Frobot', () => PARAMS);
    api.on('/api/v1/params/set', () => ({ status: 422, body: { version: 1, error: "parameter 'rate' must be between 1 and 50: 90 is not" } }));
    render(<Parameters node={node('/robot')} />);
    fireEvent.click(await screen.findByRole('button', { name: 'Change' }));
    fireEvent.change(screen.getByLabelText('New value of rate'), { target: { value: '90' } });
    fireEvent.submit(screen.getByLabelText('New value of rate'));
    fireEvent.click(screen.getByRole('button', { name: 'Back' }));
    expect(api.asked.filter((a) => a.body)).toEqual([]);
    fireEvent.click(screen.getByRole('button', { name: 'Set…' }));
    fireEvent.click(screen.getByRole('button', { name: 'Set' }));
    expect((await screen.findByRole('alert')).textContent).toContain('90 is not');
    expect((screen.getByLabelText('New value of rate') as HTMLInputElement).value).toBe('90');
    fireEvent.click(screen.getByRole('button', { name: 'Cancel' }));
    expect(screen.queryByLabelText('New value of rate')).toBeNull();
  });

  it('none, not asked, or not seen: each said', async () => {
    api.on('/api/v1/params?node=%2Fquiet', () => ({ ...PARAMS, node: '/quiet', parameters: [] }));
    const { unmount } = render(<Parameters node={node('/quiet')} />);
    await screen.findByText('It has no parameters.');
    unmount();
    render(<Parameters node={node('/ghost')} />);
    expect(screen.getByText('Asking for its parameters…')).toBeTruthy();
    await screen.findByText(/No parameters seen: \/api\/v1\/params\?node=%2Fghost: not found/);
    cleanup();
    render(<Parameters node={node('/robot:plan')} />);
    expect(screen.getByText('Its parameters are those of its component.')).toBeTruthy();
  });
});

const MODES: ModeAnswer = {
  version: 1,
  machines: [
    {
      machine: 'robot',
      table: {
        modes: [
          { name: 'nominal', active: ['/pilot', '/camera'], parameters: [{ component: '/pilot', name: 'speed', value: '1.0' }], fallback: 'safe' },
          { name: 'safe', active: [], parameters: [], fallback: '' },
        ],
        initial: 'nominal',
        safe: 'safe',
        within_ms: 2000,
        settle_ms: 0,
        rules: [{ when: '/battery low', go: 'safe' }],
      },
      status: { number: 3, asked: 'nominal', reached: 'nominal', phase: 'reached', cause: 'started', missing: [] },
      log: [{ wall_ns: 1.7e18, domain_ns: 1.7e18, from: null, to: 'nominal', cause: 'started', phase: 'reached', took_ms: 12, detail: ['/pilot up'] }],
    },
  ],
};

describe('the modes', () => {
  it('each mode, the one it is in, and a change asked with its reason', async () => {
    api.on('/api/v1/modes', () => MODES);
    api.on('/api/v1/mode/set', () => DONE);
    render(<Modes />);
    await screen.findByText('/pilot, /camera');
    expect(screen.getByText('/pilot speed=1.0')).toBeTruthy();
    expect(screen.getByText('Rules: when /battery low → safe')).toBeTruthy();
    expect(screen.getByText('/pilot up')).toBeTruthy();
    expect(screen.getAllByRole('button', { name: 'Change to…' })).toHaveLength(1);
    fireEvent.click(screen.getByRole('button', { name: 'Change to…' }));
    fireEvent.change(screen.getByLabelText(/Why/), { target: { value: 'the door is open' } });
    fireEvent.click(screen.getByRole('button', { name: 'Change' }));
    await screen.findByText('safe: reached');
    expect(api.asked.find((a) => a.body)).toEqual({ url: '/api/v1/mode/set', body: { mode: 'safe', reason: 'the door is open' } });
  });

  it('a change not reached says why; a domain without modes says so', async () => {
    api.on('/api/v1/modes', () => MODES);
    api.on('/api/v1/mode/set', () => ({ status: 422, body: { version: 1, error: '/camera did not start; in safe' } }));
    const { unmount } = render(<Modes />);
    fireEvent.click(await screen.findByRole('button', { name: 'Change to…' }));
    fireEvent.click(screen.getByRole('button', { name: 'Change' }));
    expect((await screen.findByRole('alert')).textContent).toBe('safe: /camera did not start; in safe');
    unmount();
    api.on('/api/v1/modes', () => ({ status: 422, body: { version: 1, error: 'no modes in this domain, here or on another machine (crom mode load)' } }));
    render(<Modes />);
    await screen.findByText(/no modes in this domain/);
  });

  it('a change in progress and what is missing are said', async () => {
    const changing = structuredClone(MODES);
    changing.machines[0]!.status = { number: 4, asked: 'safe', reached: 'nominal', phase: 'changing', cause: 'battery low', missing: ['/camera has not stopped'] };
    changing.machines[0]!.log = undefined;
    api.on('/api/v1/modes', () => changing);
    render(<Modes />);
    await screen.findByText(/changing to safe: battery low/);
    expect(screen.getByText('/camera has not stopped')).toBeTruthy();
    expect(screen.getByText('No changes of mode yet.')).toBeTruthy();
  });
});

describe('the audit trail and the black box', () => {
  const AUDIT: AuditAnswer = {
    version: 1,
    entries: [
      { wall_ns: 1.7e18, domain_ns: 1.7e18, pid: 1, op: 'remap', target: '/listener', detail: '/chatter:=/x', result: 'made', by: 'crom (pid 1) on a', actor: null },
      { wall_ns: 1.8e18, domain_ns: 1.8e18, pid: 2, op: 'parameter', target: '/robot', detail: 'rate:=90', result: 'refused: out of range', by: 'node (pid 2) on a', actor: 'crom-manager:ana' },
    ],
  };

  it('newest first, filtered, and how far back', async () => {
    api.on('/api/v1/audit?since=1h', () => AUDIT);
    api.on('/api/v1/audit', () => ({ version: 1, entries: [] }));
    render(<Audit />);
    await screen.findByText('crom-manager:ana');
    const rows = screen.getAllByRole('row');
    expect(rows[1]!.textContent).toContain('parameter');
    expect(screen.getByText('refused: out of range').className).toBe('bad');
    fireEvent.change(screen.getByLabelText('Filter the audit trail'), { target: { value: 'REMAP' } });
    expect(screen.queryByText('crom-manager:ana')).toBeNull();
    fireEvent.change(screen.getByLabelText('Filter the audit trail'), { target: { value: 'nothing like it' } });
    expect(screen.getByText('Nothing matches.')).toBeTruthy();
    fireEvent.change(screen.getByLabelText('How far back'), { target: { value: '' } });
    fireEvent.change(screen.getByLabelText('Filter the audit trail'), { target: { value: '' } });
    await screen.findByText('Nothing was changed in this time.');
    api.on('/api/v1/audit', () => ({ status: 502, body: { version: 1, error: 'cannot read the trail' } }));
    fireEvent.change(screen.getByLabelText('How far back'), { target: { value: '5min' } });
    await screen.findByText(/not found|cannot read/);
  });

  it('the black box: on or off, what it kept, and an incident opened', async () => {
    const event = { wall_ns: 1.7e18, domain_ns: 1.7e18, mono_ns: 5, kind: 'deadline', level: 'WARN', pid: 3, source: '/pilot', text: 'late by 3 ms' };
    api.on('/api/v1/blackbox?since=5min', () => ({ version: 1, on: true, dir: '/var/box', events: [event] }));
    api.on('/api/v1/blackbox?since=1h', () => ({ version: 1, on: false, dir: '/var/box', events: [] }));
    api.on('/api/v1/blackbox/incidents', () => ({ version: 1, incidents: [{ name: '20261223-mark.crombox', path: '/var/box/incidents/x', events: 4 }] }));
    api.on('/api/v1/blackbox/incident?name=20261223-mark.crombox', () => ({ version: 1, events: [{ ...event, text: 'the door' }] }));
    render(<Blackbox />);
    await screen.findByText('late by 3 ms');
    expect(screen.getByText('On')).toBeTruthy();
    fireEvent.click(await screen.findByRole('button', { name: '20261223-mark.crombox' }));
    await screen.findByText('the door');
    fireEvent.change(screen.getByLabelText('How far back'), { target: { value: '1h' } });
    await screen.findByText(/Off \(crom blackbox on/);
    expect(screen.getByText('Nothing in this time.')).toBeTruthy();
  });

  it('a box with no incidents says so', async () => {
    api.on('/api/v1/blackbox?since=5min', () => ({ version: 1, on: true, dir: '/b', events: [] }));
    api.on('/api/v1/blackbox/incidents', () => ({ version: 1, incidents: [] }));
    render(<Blackbox />);
    await screen.findByText('No incidents kept.');
  });
});

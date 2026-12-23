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

import { cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import type { RemoteComponent, TopAnswer } from '../live';
import { Ports } from '../Ports';
import { address, change, compatible, componentOf, effects, fetchPorts, Refused, takesTopics } from '../rewire';
import { node, topic, TOP } from './fixtures';
import { FakeServer } from './server';

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
});

const CONTROLLER: RemoteComponent = {
  node: '/controller',
  pid: 1000,
  machine: 'here',
  ports: [
    { kind: 'in', declared: '/scan', current: '/scan', rosType: 'sensor_msgs/msg/LaserScan' },
    { kind: 'out', declared: '/cmd', current: '/cmd', rosType: 'geometry_msgs/msg/Twist' },
    { kind: 'client', declared: '/get_map', current: '/get_map', rosType: 'nav_msgs/srv/GetMap' },
  ],
};
const DRIVER: RemoteComponent = { node: '/driver', pid: 7, machine: 'robot-b', ports: [] };
const SEEN: TopAnswer = {
  ...TOP,
  topics: [
    topic('/scan', { type: 'sensor_msgs/msg/LaserScan' }),
    topic('/scan_rear', { type: 'sensor_msgs/msg/LaserScan', writers: 1, outside_writers: 1, readers: 0, outside_readers: 2 }),
    topic('/scan_dead', { type: 'sensor_msgs/msg/LaserScan', writers: 0, outside_writers: 0 }),
    topic('/cmd2', { type: 'geometry_msgs/msg/Twist', writers: 1 }),
    topic('/chatter'),
  ],
};
const HERE = node('/controller', { pid: 1000 });

describe('what the pages know of rewiring', () => {
  it('the component of a node of crom ps: by pid here, by machine there, none for ROS 2', () => {
    const all = [CONTROLLER, { ...CONTROLLER, pid: 2000, machine: 'robot-c' }, DRIVER];
    expect(componentOf(all, HERE)).toBe(all[0]);
    expect(componentOf(all, node('/controller', { pid: 5 }))).toBeNull();
    expect(componentOf(all, node('/driver', { where: 'crom@robot-b' }))).toBe(DRIVER);
    expect(componentOf(all, node('/controller', { where: 'crom@robot-c' }))?.pid).toBe(2000);
    expect(componentOf(all, node('/rviz', { where: 'ros2' }))).toBeNull();
    expect(address(DRIVER)).toBe('robot-b:/driver');
  });

  it('the topics a port may point to: its type, not where it is now; nothing for a service', () => {
    const [scan, cmd, client] = CONTROLLER.ports as [never, never, never];
    expect(compatible(SEEN, scan)).toEqual(['/scan_dead', '/scan_rear']);
    expect(compatible(SEEN, cmd)).toEqual(['/cmd2']);
    expect(compatible(SEEN, client)).toEqual([]);
    expect(compatible(null, scan)).toEqual([]);
    expect([takesTopics(scan), takesTopics(client)]).toEqual([true, false]);
  });

  it('what would happen where it goes: who writes and reads, an input without data, an output that would share', () => {
    const [scan, cmd, client] = CONTROLLER.ports as [never, never, never];
    expect(effects(SEEN, scan, '/scan_rear')).toEqual(['/scan_rear is written by 1 here and 1 outside, read by 0 here and 2 outside']);
    expect(effects(SEEN, scan, '/scan_dead')[1]).toMatch(/^nobody writes it: the input would have no data/);
    expect(effects(SEEN, cmd, '/cmd2')[1]).toBe('it has writers already: its readers would get both');
    expect(effects(SEEN, scan, '/nowhere')).toEqual(['/nowhere is not seen on this machine yet: nobody writes or reads it here']);
    expect(effects(null, scan, '/scan_rear')).toEqual(['/scan_rear is not seen on this machine yet: nobody writes or reads it here']);
    expect(effects(SEEN, client, '/other_map')).toEqual([]);
  });

  it('asking the server: the answer, or the refusal with its status and reason', async () => {
    const server = new FakeServer([CONTROLLER]);
    server.install();
    expect((await fetchPorts()).components[0]?.node).toBe('/controller');
    const r = await change('check', { node: 'here:/controller', rules: { '/scan': '/scan_rear' } });
    expect(r.rules[0]).toEqual({ kind: 'in', port: '/scan', before: '/scan', now: '/scan_rear' });
    await expect(change('apply', { node: 'here:/ghost', rules: {} })).rejects.toEqual(new Refused(422, 'no component called /ghost'));
    server.refuse.set('/api/v1/ports', { status: 502, body: null });
    await expect(fetchPorts()).rejects.toMatchObject({ status: 502, message: '502 Refused' });
    server.down = true;
    await expect(fetchPorts()).rejects.toMatchObject({ status: 0, message: 'Crom Manager does not answer' });
  });
});

describe('Ports', () => {
  it('ROS 2 nodes, ports not known, and a component that takes no rules: said', async () => {
    const server = new FakeServer([CONTROLLER]);
    server.install();
    const { rerender } = render(<Ports node={node('/rviz', { where: 'ros2' })} top={SEEN} />);
    expect(screen.getByText('A ROS 2 node: seen, not rewired from here.')).toBeTruthy();
    rerender(<Ports node={node('/listener', { pid: 1 })} top={SEEN} />);
    expect(await screen.findByText(/It takes no rules from outside/)).toBeTruthy();
    server.refuse.set('/api/v1/ports', { status: 502, body: { version: 1, error: 'no cromd' } });
    rerender(<Ports node={node('/other', { pid: 1 })} top={SEEN} />);
    expect(await screen.findByText('The ports are not known: no cromd')).toBeTruthy();
  });

  it('point an input elsewhere: prepared, checked, confirmed, applied and verified', async () => {
    const server = new FakeServer([CONTROLLER]);
    server.install();
    render(<Ports node={HERE} top={SEEN} verifyMs={200} />);
    const scan = (await screen.findByText('/scan', { exact: false })).closest('li') as HTMLElement;
    expect(within(scan).getByText('in').className).toBe('tag');
    fireEvent.click(within(scan).getByRole('button', { name: 'Point elsewhere' }));
    const editor = screen.getByLabelText('Point /scan elsewhere');
    // Only one change at a time.
    expect(screen.getAllByRole('button', { name: 'Point elsewhere' }).every((b) => (b as HTMLButtonElement).disabled)).toBe(true);
    const check = within(editor).getByRole('button', { name: 'Check' }) as HTMLButtonElement;
    expect(check.disabled).toBe(true);
    const options = [...editor.querySelectorAll('datalist option')].map((o) => (o as HTMLOptionElement).value);
    expect(options).toEqual(['/scan_dead', '/scan_rear']);
    fireEvent.change(within(editor).getByPlaceholderText('a topic of the same type'), { target: { value: ' /scan_rear ' } });
    fireEvent.change(within(editor).getByLabelText('Seconds to wait for data'), { target: { value: '3' } });
    fireEvent.click(within(editor).getByRole('button', { name: 'Check' }));
    expect(await within(editor).findByText(/CROM checked it/)).toBeTruthy();
    expect(within(editor).getByText(/written by 1 here and 1 outside/)).toBeTruthy();
    expect(server.asked.at(-1)).toEqual({
      url: '/api/v1/remap/check',
      body: { node: 'here:/controller', rules: { '/scan': '/scan_rear' }, when_ready_s: 3 },
    });
    fireEvent.click(within(editor).getByRole('button', { name: 'Apply…' }));
    const confirm = within(editor).getByRole('alertdialog', { name: 'Confirm the change' });
    expect(confirm.textContent).toMatch(/not saved in crom.system.yaml/);
    fireEvent.click(within(confirm).getByRole('button', { name: 'Cancel' }));
    expect(within(editor).queryByRole('alertdialog')).toBeNull();
    fireEvent.click(within(editor).getByRole('button', { name: 'Apply…' }));
    fireEvent.click(within(editor).getByRole('button', { name: 'Apply' }));
    expect(await within(editor).findByText('Verified: /scan points to /scan_rear.')).toBeTruthy();
    const applied = server.asked.find((a) => a.url === '/api/v1/remap/apply');
    expect(applied?.body).toEqual({ node: 'here:/controller', rules: { '/scan': '/scan_rear' }, when_ready_s: 3, timeout_s: 8 });
    await waitFor(() => expect(screen.getByText('→ /scan_rear', { exact: false })).toBeTruthy());
    fireEvent.click(within(editor).getByRole('button', { name: 'Close' }));
    expect(screen.queryByLabelText('Point /scan elsewhere')).toBeNull();
  });

  it('an output and a service: no wait for data; a name typed by hand; no wait asked', async () => {
    const server = new FakeServer([CONTROLLER]);
    server.install();
    render(<Ports node={HERE} top={SEEN} verifyMs={200} />);
    const client = (await screen.findByText('/get_map', { exact: false })).closest('li') as HTMLElement;
    fireEvent.click(within(client).getByRole('button', { name: 'Point elsewhere' }));
    const editor = screen.getByLabelText('Point /get_map elsewhere');
    expect(within(editor).queryByLabelText('Seconds to wait for data')).toBeNull();
    fireEvent.change(within(editor).getByPlaceholderText('a client name'), { target: { value: '/other_map' } });
    fireEvent.click(within(editor).getByRole('button', { name: 'Check' }));
    await within(editor).findByText(/CROM checked it/);
    expect(server.asked.at(-1)?.body).toEqual({ node: 'here:/controller', rules: { '/get_map': '/other_map' } });
    fireEvent.click(within(editor).getByRole('button', { name: 'Cancel' }));
    const out = screen.getByText('/cmd', { exact: false }).closest('li') as HTMLElement;
    fireEvent.click(within(out).getByRole('button', { name: 'Point elsewhere' }));
    expect(within(screen.getByLabelText('Point /cmd elsewhere')).queryByRole('checkbox')).toBeNull();
  });

  it('refused when checked or applied: the reason, and nothing done; a change not seen in time is said', async () => {
    const server = new FakeServer([CONTROLLER]);
    server.install();
    render(<Ports node={HERE} top={SEEN} verifyMs={100} />);
    const scan = (await screen.findByText('/scan', { exact: false })).closest('li') as HTMLElement;
    fireEvent.click(within(scan).getByRole('button', { name: 'Point elsewhere' }));
    const editor = screen.getByLabelText('Point /scan elsewhere');
    fireEvent.click(within(editor).getByRole('checkbox'));
    fireEvent.change(within(editor).getByPlaceholderText('a topic of the same type'), { target: { value: '/chatter' } });
    server.refuse.set('/api/v1/remap/check', { status: 422, body: { version: 1, error: 'it would not be done: /chatter carries std_msgs/msg/String' } });
    fireEvent.click(within(editor).getByRole('button', { name: 'Check' }));
    expect((await within(editor).findByRole('alert')).textContent).toBe('Refused: it would not be done: /chatter carries std_msgs/msg/String');
    server.refuse.clear();
    fireEvent.change(within(editor).getByPlaceholderText('a topic of the same type'), { target: { value: '/scan_rear' } });
    fireEvent.click(within(editor).getByRole('button', { name: 'Check' }));
    await within(editor).findByText(/CROM checked it/);
    expect(server.asked.at(-1)?.body?.['when_ready_s']).toBeUndefined();
    server.refuse.set('/api/v1/remap/apply', { status: 409, body: { version: 1, error: 'an operation on /controller is in progress: wait for it' } });
    fireEvent.click(within(editor).getByRole('button', { name: 'Apply…' }));
    fireEvent.click(within(editor).getByRole('button', { name: 'Apply' }));
    expect((await within(editor).findByRole('alert')).textContent).toMatch(/in progress/);
    server.refuse.clear();
    server.unseen = true;
    fireEvent.click(within(editor).getByRole('button', { name: 'Check' }));
    await within(editor).findByText(/CROM checked it/);
    fireEvent.click(within(editor).getByRole('button', { name: 'Apply…' }));
    fireEvent.click(within(editor).getByRole('button', { name: 'Apply' }));
    expect(await within(editor).findByText(/the ports do not show it yet/, {}, { timeout: 2000 })).toBeTruthy();
  });

  it('reset to declared: only when a port was moved; confirmed, then verified, refused or not seen', async () => {
    const moved = { ...CONTROLLER, ports: CONTROLLER.ports.map((p, i) => (i === 0 ? { ...p, current: '/scan_rear' } : p)) };
    const server = new FakeServer([moved]);
    server.install();
    render(<Ports node={HERE} top={SEEN} verifyMs={100} />);
    fireEvent.click(await screen.findByRole('button', { name: 'Reset to declared…' }));
    fireEvent.click(within(screen.getByRole('alertdialog', { name: 'Confirm the reset' })).getByRole('button', { name: 'Cancel' }));
    fireEvent.click(screen.getByRole('button', { name: 'Reset to declared…' }));
    server.refuse.set('/api/v1/remap/reset', { status: 502, body: { version: 1, error: 'cromd is gone' } });
    fireEvent.click(screen.getByRole('button', { name: 'Reset' }));
    expect((await screen.findByRole('alert')).textContent).toBe('Refused: cromd is gone');
    cleanup();
    server.refuse.clear();
    server.unseen = true;
    render(<Ports node={HERE} top={SEEN} verifyMs={100} />);
    fireEvent.click(await screen.findByRole('button', { name: 'Reset to declared…' }));
    fireEvent.click(screen.getByRole('button', { name: 'Reset' }));
    expect(await screen.findByText(/CROM said it was done, but the ports do not show it yet/, {}, { timeout: 2000 })).toBeTruthy();
    cleanup();
    server.unseen = false;
    render(<Ports node={HERE} top={SEEN} verifyMs={100} />);
    fireEvent.click(await screen.findByRole('button', { name: 'Reset to declared…' }));
    fireEvent.click(screen.getByRole('button', { name: 'Reset' }));
    expect(await screen.findByText('Verified: every port where it was declared.')).toBeTruthy();
    await waitFor(() => expect(screen.queryByRole('button', { name: 'Reset to declared…' })).toBeNull());
    expect(server.asked.filter((a) => a.url === '/api/v1/remap/reset').map((a) => a.body)).toEqual([
      { node: 'here:/controller' },
      { node: 'here:/controller' },
      { node: 'here:/controller' },
    ]);
  });

  it('a new look of ps, every second, leaves the change being prepared as it was', async () => {
    const server = new FakeServer([CONTROLLER]);
    server.install();
    const { rerender } = render(<Ports node={HERE} top={SEEN} />);
    const scan = (await screen.findByText('/scan', { exact: false })).closest('li') as HTMLElement;
    fireEvent.click(within(scan).getByRole('button', { name: 'Point elsewhere' }));
    fireEvent.change(screen.getByPlaceholderText('a topic of the same type'), { target: { value: '/scan_rear' } });
    const asked = server.asked.length;
    // The same component in a new look: a new object, the same name, place and pid.
    rerender(<Ports node={{ ...HERE, retries: 3 }} top={{ ...SEEN }} />);
    rerender(<Ports node={node('/controller', { pid: 1000 })} top={SEEN} />);
    expect((screen.getByPlaceholderText('a topic of the same type') as HTMLInputElement).value).toBe('/scan_rear');
    expect(server.asked.length).toBe(asked); // its ports not asked again
    // Another component: what was prepared for the first one goes.
    rerender(<Ports node={node('/controller', { pid: 2 })} top={SEEN} />);
    await waitFor(() => expect(screen.queryByPlaceholderText('a topic of the same type')).toBeNull());
  });

  it('a component with no ports says so', async () => {
    new FakeServer([{ ...CONTROLLER, ports: [] }]).install();
    render(<Ports node={HERE} top={SEEN} />);
    expect(await screen.findByText('No ports.')).toBeTruthy();
  });
});

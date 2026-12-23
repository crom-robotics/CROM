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

// The section shown, kept in the address (#components): the back button and a bookmark work.

import { useEffect, useState } from 'react';

export const VIEWS = ['overview', 'dashboard', 'machines', 'graph', 'components', 'topics', 'modes', 'traces', 'audit', 'blackbox', 'deployments'] as const;
export type View = (typeof VIEWS)[number];

export const TITLES: Record<View, string> = {
  overview: 'Overview',
  dashboard: 'Dashboard',
  machines: 'Machines',
  graph: 'Graph',
  components: 'Components',
  topics: 'Topics',
  modes: 'Modes',
  traces: 'Traces',
  audit: 'Audit trail',
  blackbox: 'Black box',
  deployments: 'Deployments',
};

export function viewOf(hash: string): View {
  const v = hash.replace(/^#/, '').split('?')[0] ?? '';
  return (VIEWS as readonly string[]).includes(v) ? (v as View) : 'overview';
}

/** What the address chooses in its view (`#components?select=local%20%2Fplanner`), or null. */
export function selectOf(hash: string): string | null {
  const at = hash.indexOf('?');
  return at < 0 ? null : new URLSearchParams(hash.slice(at + 1)).get('select');
}

/** The address of a component of crom ps in Components, chosen: `where node`. */
export const componentsLink = (where: string, node: string) => `#components?select=${encodeURIComponent(`${where} ${node}`)}`;

export function useView(): { view: View; select: string | null } {
  const read = () => ({ view: viewOf(window.location.hash), select: selectOf(window.location.hash) });
  const [state, setState] = useState(read);
  useEffect(() => {
    const changed = () => setState(read());
    window.addEventListener('hashchange', changed);
    return () => window.removeEventListener('hashchange', changed);
  }, []);
  return state;
}

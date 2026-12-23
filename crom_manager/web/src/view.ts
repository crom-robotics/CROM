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

export const VIEWS = ['overview', 'graph', 'components', 'topics'] as const;
export type View = (typeof VIEWS)[number];

export const TITLES: Record<View, string> = { overview: 'Overview', graph: 'Graph', components: 'Components', topics: 'Topics' };

export function viewOf(hash: string): View {
  const v = hash.replace(/^#/, '');
  return (VIEWS as readonly string[]).includes(v) ? (v as View) : 'overview';
}

export function useView(): View {
  const [view, setView] = useState<View>(() => viewOf(window.location.hash));
  useEffect(() => {
    const changed = () => setView(viewOf(window.location.hash));
    window.addEventListener('hashchange', changed);
    return () => window.removeEventListener('hashchange', changed);
  }, []);
  return view;
}
